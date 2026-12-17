"""The parts of an LS1046A that an Arm core sees around the FMan, configured by a `BoardProfile`.

`Ls1046a(profile)` puts the FMan model (hw.Fman), the BMan model (bman.Bman), the board's
devices (board.Board) and DDR at their CPU-physical addresses and gives byte-level CPU access
(`read(address, n)`, `write(address, data)`): what a load or store of n bytes would see.  Device
registers are big-endian 32-bit words, as on the SoC: a little-endian 32-bit load of one returns
the byte-swapped register value, exactly as on the board (the probe runner's `F_BE` swaps it
back).  Memory (DDR, MURAM, the BMan portal CE area) is plain bytes.

Time is virtual and counted in ticks of the Arm generic timer (CNTFRQ 25 MHz, as the
board's runner reports).  The FMan runs between CPU accesses: `advance(ticks)` moves the
clock (FMFP_TSP at 600 MHz while FMFP_TSC1 enables it, which also fires the request-line
timers) and lets the controllers execute what fits in that time, one instruction per FMan
clock each (less when they go quiescent first).  Each device access costs ACCESS_TICKS.
Both rates are assumptions: values compare with the board; durations and the number of
passes a polling task makes do not.

Sources: fman_emu.hw (FMan) and fman_emu.bman (BMan) for their registers; LOADER =
mono-switch-firmware loader/README.md (the host load sequence and its provenance);
FHW-007 = qe-isa-research docs/evidence-ledger.md.  What no source gives is ASSUMED.
"""
from .bman import Bman, PORTAL_STRIDE, PORTALS, PORTAL_CE_SIZE, PORTAL_CI_SIZE
from .bus import ExternalBus, EmuError
from .core import IRAM_WORDS
from .hw import Fman
from .keygen import TPC as KG_TPC
from .policer import (FLMC as PLCR_FLMC, PAR as PLCR_PAR, RPC as PLCR_RPC, RRPC as PLCR_RRPC,
                      RYPC as PLCR_RYPC, TPC as PLCR_TPC, YPC as PLCR_YPC)
from .board import Board, FMAN_CCSR
from .profiles import get_profile

CNTFRQ = 25_000_000
FMAN_HZ = 600_000_000                      # FMFP_TSP (board, N-set 2026-11-17)
FMAN, FMAN_SIZE = 0x01A00000, 0x100000
BMAN, BMAN_SIZE = 0x01890000, 0x10000
BMAN_CE, BMAN_CI = 0x5_0800_0000, 0x5_0C00_0000
MURAM_SIZE = 0x60000
IRAM_IADD, IRAM_IDATA, IRAM_IREADY, IADD_AIE = 0xC4000, 0xC4004, 0xC400C, 0x80000000
FM_RSTC, FPM_TSC1 = 0xC30CC, 0xC3060
ACCESS_TICKS = 4                           # ASSUMED: one device access costs 160 ns of CPU time
INSNS_PER_TICK = 4 * FMAN_HZ // CNTFRQ     # ASSUMED: each controller runs one instruction per FMan clock


class SocError(EmuError):
    """A CPU access the model has no behaviour for (nothing mapped, or the wrong width)."""


class Ls1046a:
    def __init__(self, profile, *, seed=None, fman_options=None, board=None):
        self.profile = get_profile(profile)
        self.external = ExternalBus()
        for base, size in self.profile.ddr_banks:
            self.external.add_ram(base, size, f"DDR@{base:#x}")
        self.bman = Bman(seed=seed)
        self.seed = seed
        self.fman_options = dict(fman_options or {})
        # The board devices around the FMan (fman_emu.board), in the profile's boot state,
        # on the CPU path and the controllers' paths.
        self.board = board or Board(self.profile)
        self.board.attach(self.external)
        self.board_ccsr = [(b, n, d) for b, n, d in self.board.ccsr_regions() if not FMAN_CCSR <= b < FMAN_CCSR + FMAN_SIZE]
        self.fman = self._new_fman()
        self.iadd = 0
        # At the U-Boot prompt U-Boot has loaded its FMan microcode and set IREADY.  The model starts
        # in that state, but with no microcode running (ASSUMED stand-in): the first IREADY write
        # of a load sequence before its FM_RSTC (LOADER 2b) then finds IREADY already set.
        self.iready = True
        self.ticks = 0
        self.stage_budget = 20000
        self.quiescent = True                  # the last settle() ended with the FMan quiescent

    def _new_fman(self):
        options = {"ports": self.profile.soc_ports, "scramble": True, **self.fman_options}
        fman = Fman(seed=self.seed, external=self.external, bman=self.bman, **options)
        self.board.attach_fman(fman.cpu.local)
        return fman

    # ---- time -------------------------------------------------------------------------------
    def advance(self, ticks):
        """Let `ticks` of CPU time pass: the FMan clock moves on (when enabled) and the FMan runs.
        Each request-line timer tick that would wake a parked task in that time is delivered on
        its own, with the FMan run after it (the clock setter merges edges within one step)."""
        end = self.ticks + ticks
        while True:
            tick = self.next_tick()
            if tick is None or self.ticks + tick >= end:
                break
            self._move(tick)
            self.settle(tick)
        rest = end - self.ticks
        self._move(rest)
        self.settle(rest)

    def _move(self, ticks):
        self.ticks += ticks
        if self.tsp_enabled():
            self.fman.clock += ticks * (FMAN_HZ // CNTFRQ)

    def settle(self, ticks=0):
        """Run the FMan for the instructions that fit in `ticks` of CPU time (at least one tick's
        worth), or until it is quiescent.  `quiescent` tells which of the two ended it."""
        self.quiescent = True
        if not self.iready:
            return
        limit = self.fman.time + max(ticks, 1) * INSNS_PER_TICK
        spent = []

        def until():
            if self.fman.time >= limit:
                spent.append(True)
            return bool(spent)
        count = self.fman.run(max_stages=self.stage_budget, until=until, strict=False)
        self.quiescent = not spent and count < self.stage_budget

    def tsp_enabled(self):
        return bool(self.fman.fpm.get(FPM_TSC1 - 0xC3000, 0) & 0x80000000)

    def next_tick(self):
        """CPU ticks until the next request-line timer tick that would wake a parked task, or None."""
        edge = self.fman.timer_next() if self.tsp_enabled() else None
        if edge is None:
            return None
        return max(1, -(-(edge - self.fman.clock) // (FMAN_HZ // CNTFRQ)))

    # ---- the wire -----------------------------------------------------------------------------
    def wire_in(self, port, frame):
        """A frame (no FCS) arrives on a logical wire port named in the board profile.  Returns
        whether BMI took it; the FMan then runs as time passes (advance)."""
        if port not in self.profile.lab_ports:
            raise SocError(f"wire port {port!r} is not defined in profile {self.profile.name!r}")
        name, mac, cage = self.profile.lab_ports[port]
        if cage is not None and not self.board.serdes.lane_powered(cage):   # ASSUMED: no lane, no frame (the link is not modelled)
            return False
        raw = bytes(frame)
        memac = self.board.memacs.get(name)
        if memac is not None and (memac.regs.get(memac.COMMAND_CONFIG, 0) & memac.RX_EN):
            oversized = len(raw) + 4 > memac.regs.get(memac.MAXFRM, 0)
            memac.count_rx(raw, oversized=oversized)  # board 2026-12-12: counts wire frames (even addr-filtered/oversized)
        return self.fman.mac_receive(mac, raw)

    # ---- CPU access -------------------------------------------------------------------------
    def read(self, address, n):
        data = self._access(address, n, None)
        self.advance(ACCESS_TICKS if self._is_device(address) else 0)
        return data

    def write(self, address, data):
        self._access(address, len(data), bytes(data))
        self.advance(ACCESS_TICKS if self._is_device(address) else 0)

    def _is_device(self, address):
        return not any(base <= address < base + size for base, size in self.profile.ddr_banks)

    def _access(self, address, n, data):
        for base, size in self.profile.ddr_banks:
            if base <= address and address + n <= base + size:
                if data is None:
                    return self.external.dma_read(address, n)
                self.external.dma_write(address, data)
                return None
        if FMAN <= address < FMAN + FMAN_SIZE:
            return self._fman(address - FMAN, n, data)
        if BMAN <= address < BMAN + BMAN_SIZE:
            return self._word(address, n, data, lambda: self.bman.read32(address - BMAN),
                              lambda v: self.bman.write32(address - BMAN, v))
        for area, size in ((BMAN_CE, PORTAL_CE_SIZE), (BMAN_CI, PORTAL_CI_SIZE)):
            if area <= address < area + PORTALS * PORTAL_STRIDE:
                index, offset = divmod(address - area, PORTAL_STRIDE)
                if offset + n > size:
                    break
                portal = self.bman.portals[index]
                if area == BMAN_CE:
                    if data is None:
                        return portal.ce_read(offset, n)
                    portal.ce_write(offset, data)
                    return None
                return self._word(address, n, data, lambda: portal.ci_read32(offset),
                                  lambda v: portal.ci_write32(offset, v))
        for base, size, device in self.board_ccsr:
            if base <= address < base + size:
                if data is None:
                    return device.read(address - base, n).to_bytes(n, "big")
                device.write(address - base, n, int.from_bytes(data, "big"))
                return None
        raise SocError(f"CPU access of {n} byte(s) at {address:#x}: nothing mapped in the model")

    @staticmethod
    def _word(address, n, data, get, put):
        if n != 4 or address & 3:
            raise SocError(f"{n}-byte access at {address:#x}: device registers are 32-bit words")
        if data is None:
            return get().to_bytes(4, "big")
        put(int.from_bytes(data, "big"))
        return None

    def _fman(self, offset, n, data):
        if offset + n <= MURAM_SIZE:
            if data is None:
                return self.fman.muram.read(offset, n)
            self.fman.muram.write(offset, data)
            return None
        return self._word(offset, n, data, lambda: self._fman_read32(offset),
                          lambda v: self._fman_write32(offset, v))

    def _fman_read32(self, offset):
        if offset == IRAM_IADD:
            return self.iadd
        if offset == IRAM_IDATA:
            word = self.fman.cpu.iram[(self.iadd & 0xFFFF) >> 2 & (IRAM_WORDS - 1)]
            self._iadd_step()                  # ASSUMED: reads auto-increment too
            return word
        if offset == IRAM_IREADY:
            return 0x80000000 if self.iready else 0
        if offset == FM_RSTC:
            return 0                           # ASSUMED: the reset completes at once
        return self.fman.host_read32(offset)

    def _fman_write32(self, offset, value):
        if offset == IRAM_IADD:
            self.iadd = value                  # board: IADD reads back what was written (LOADER step 3)
            return
        if offset == IRAM_IDATA:
            self.fman.cpu.write_iram((self.iadd & 0xFFFF) >> 2, value)
            self._iadd_step()
            return
        if offset == IRAM_IREADY:
            if value & 0x80000000 and not self.iready:
                self.iready = True             # board: IREADY (re)starts the controllers at the reset entry
                self.fman.reset()              # (FHW-007; LOADER step 5)
            return
        if offset == FM_RSTC:
            if value & 0x80000000:
                self._fman_reset()
            elif value:
                pass                           # 0x00010000 resumes QMI (LOADER 2b): nothing to model
            return
        self.fman.host_write32(offset, value)

    def _iadd_step(self):
        if self.iadd & IADD_AIE:
            self.iadd = IADD_AIE | ((self.iadd & ~IADD_AIE) + 4) & 0xFFFF

    def _fman_reset(self):
        """FM_RSTC: clears IREADY and all task state (board, FHW-007).  ASSUMED: I-RAM and MURAM
        keep their contents, and BMI/FPM registers return to the model's reset values; FMPL_PAR
        and the KeyGen/Policer global counters (FMKG_TPC, FMPL_RPC..FLMC) survive an FMan reset
        (board 2026-12-12)."""
        iram, muram = list(self.fman.cpu.iram), self.fman.muram.read(0, MURAM_SIZE)
        plcr_keep = {r: self.fman.plcr.regs[r] for r in (
            PLCR_PAR, PLCR_RPC, PLCR_YPC, PLCR_RRPC, PLCR_RYPC, PLCR_TPC, PLCR_FLMC)
            if r in self.fman.plcr.regs}
        kg_tpc = self.fman.kg.regs.get(KG_TPC)
        for mac in self.board.memacs.values():
            mac.reset()                                 # board 2026-12-12: FM_RSTC resets mEMAC registers
        self.fman = self._new_fman()
        self.fman.cpu.load(0, iram)
        self.fman.muram.write(0, muram)
        self.fman.plcr.regs.update(plcr_keep)
        if kg_tpc is not None:
            self.fman.kg.regs[KG_TPC] = kg_tpc
        self.iready = False
