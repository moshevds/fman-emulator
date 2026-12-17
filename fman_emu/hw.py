"""Behavioural model of the FMan hardware around the controllers.

BMI receive, transmit and offline ports creating tasks (independent mode, and
normal mode with prepare-to-enqueue, enqueue to QMan, transmit from QMan and
QMI dequeue + BMI fetch on offline ports),
the internal 256-byte buffers, the port registers the controller uses through
unit 12, the controllers' BMan command window, a frame-queue model of QMan,
order restoration, the FPM request lines and their timers, controller events,
the hard parser (fman_emu.parser), KeyGen (fman_emu.keygen) and the Policer
(fman_emu.policer) as NIA steps, and a scheduler for the four controllers.
Register names and offsets follow the LS1046A DPAA reference manual (BMI,
QMI, FPM).  Behaviour known only from
how existing microcode uses the hardware, or simply assumed, is marked ASSUMED
or GUESS; microcode tested here must not be considered proven on those points
until real hardware agrees.

Sources of the board measurements cited below (probe-set names such as r3, v7,
gt1 or tq are the names those documents use):

* SURF:  qe-isa-research docs/fman-v210-hardware-surface.md (inventory, section numbers);
* LIFE:  qe-isa-research docs/fman-task-lifecycle.md;
* HC:    mono-switch-firmware docs/hardware-contract.md ("contract n" = its section n);
* ZC:    mono-switch-firmware docs/dpaa-zero-copy.md, section 7 (DPAA probes);
* EXTC:  mono-switch-firmware docs/fman-extc.md (request lines);
* TIMER: mono-switch-firmware docs/fman-timer.md (request-line timers);
* CAGE:  mono-switch-firmware docs/cage-forwarding-experiment.md (QMan transmit, S/G, checksums).

Hardware facts the model relies on:

* Reset: each of the four controllers runs I-RAM word 0 once, as its own
  context (TNUMs 0..3 stand for them here; one that parks keeps its TNUM).  Its task.info reads 0
  on every controller (board).
* TNUMs: one FPM pool of 128.  BMI dispatch takes the first free one (board: TNUM 0 when the reset
  contexts ended, 4 under v210 whose four reset contexts park); tnum.alloc starts at 5 (board).  `regpair.init` on r26/r28 has a
  contextual effect that is not observable; it is ignored.
* Concurrency: up to four stages run at once, one per controller.  A
  constrained PortID (FMFP_PRC) has at most one executing stage at a time,
  on whichever controller; an unconstrained one (CPA 3) has no such limit.
"""
import random
import struct
import zlib
from collections import deque

from .bman import Bman
from .bus import BusError, Memory, Window, EmuError
from .core import Cpu, FCA_DEAS, FCA_MA
from .parser import ParserUnmodelled, parse_array, SoftParser, SSA_EN, DCL4C, CTPID_RESET
from .keygen import KeyGen, KeyGenUnmodelled
from .policer import Policer, PolicerUnmodelled
from .profiles import get_profile
from .task import Task, WAIT, PARK, HANDOFF, REDISPATCH, BOUNDARY, COMPLETE, SM_RETRY, STEPS

BMI, FPM = 0x80000, 0xC3000
FPM_TNC, FPM_PRC, FPM_FCEV, FPM_CEE, FPM_TSP = 0x00, 0x04, 0x20, 0x40, 0x68
FPM_EXTC, FPM_EXT1, FPM_EXT2, FPM_CEV = 0x74, 0x78, 0x7C, 0xE0
FPM_TIMER0, FPM_TIMER1 = 0x58, 0x5C         # request-line timers, lines 0..3 and 4..7 (TIMER)
NIA_RELEASE, NIA_DISCARD, NIA_TX, NIA_TX_STOP = 0x5000C0, 0x5000C1, 0x5000D0, 0x500274
NIA_PREPARE, NIA_RETURN = 0x500002, 0x5000E0
NIA_ENQUEUE, NIA_ENQUEUE_ORR, NIA_DEQUEUE, NIA_TX_RELEASE = 0x540000, 0xD40000, 0x580000, 0x500274
A2_EBAD, A2_FWD, A2_NL, A2_CWD, A2_NENQ = 0x40, 0x20, 0x10, 0x08, 0x04   # ICAD A2 operational bits (RM Table 5-24)
OH_FSDM, OH_FSEM, OH_EFQID, OH_FDOVR, OH_FD_DIS = 0x068, 0x06C, 0x064, 0x01000000, 0x00020000   # RM 5.5.4.7
RX_FDOVR = 0x02000000                                       # FMBM_RCFG bit 6 (board 2026-12-12)
NIA_FETCH, NIA_FETCH_ALL = 0x500208, 0x50020C  # BMI: fetch frame header / whole frame and execute (RM Table 5-45)
TNUM_ALLOC_FIRST = 5                            # lowest TNUM tnum.alloc hands out (board; see _tnum_alloc)
# offline port page (RM 5.5.4.7; FMD fsl_fman_port.h): FMBM_OFDNE, OFNE, OFPNE, OPP, OCCB, OIM, OPRAI, OFQID
OH_FDNE, OH_FNE, OH_FPNE, OH_PP, OH_CCB, OH_IM, OH_PRAI, OH_FQID = 0x010, 0x014, 0x01C, 0x024, 0x028, 0x02C, 0x040, 0x060
QMI_PNC, QMI_PNEN, QMI_PNDN, QMI_PNDC = 0x400, 0x41C, 0x42C, 0x430   # QMI registers in a port's page
RX_FCA_ORDER = 0x80000000                      # FMBM_RFCA OR: order definition per PortID
# FMBM_RFCA / TFCA / OFCA and their values after an FMan reset (board 2026-11-23, every Rx/Tx/OH port read).
# MR bits (FMD BMI_CMD_MR_*): MA 0x00080000 = byte-exact controller MURAM accesses (cleared: aligned down;
# conformance mem_alignment), DEAS 0x00040000 = 40-bit pair DMA addresses (cleared: the first register alone,
# 32 bits; conformance dma_address_width / dma_deas).  FMD writes OP_MR_DEF = DEAS|MA on O/H ports, LEAC|SLEAC|MA|DEAS
# on Rx and 0 on Tx (IM Tx: DEAS).
FCA_REG = {"rx": 0x024, "tx": 0x01C, "oh": 0x018}
FCA_RESET = {"rx": 0x803C0000, "tx": 0x8C000000, "oh": 0x803C0000}
EN, IM = 0x80000000, 0x01000000
VSP, VSP_SIZE = 0xDC000, 0x40                  # FMan_v3 storage profiles: 64 of 0x40 bytes
KG = 0xC1000                                  # KeyGen block (RM Table 5-360; fman_emu.keygen)
PLCR = 0xC0000                                # Policer block (RM Table 5-405; fman_emu.policer)
POLICER_CHAIN = 64                            # policer steps one frame may take (profile concatenation)
PRS, PRS_RPCLIM, PRS_RPIMAC, PRS_PEN = 0xC7000, 0x840, 0x844, 1  # parser block; FMPR_RPCLIM, FMPR_RPIMAC PEN
SP_CODE_BYTES, PRS_SXPAW = 0x800, 0x800      # soft parser code RAM 0xC7000..0xC77FF; FMPR_SXPAW0..15 (RM)
PRS_PORT_MEM, PRS_PCAC, PRS_PSTOP, PRS_CTPID = 0x800, 0xBF8, 1, 0xBFC   # in a port's BMI page (RM 5.9.3.1)
MEMAC, MEMAC_STRIDE = 0xE0000, 0x2000          # mEMAC n (1..10) at MEMAC + (n - 1) * MEMAC_STRIDE
MAC_CMD, MAC_MAXFRM = 0x008, 0x014             # COMMAND_CONFIG, MAXFRM
MAC_RX_EN = 0x2                                # COMMAND_CONFIG RX_EN
BMI_SPICID = 0x304                             # FMBM_SPICID_1, + 4 * (PortID - 1)
R1_GATE, R1_CMD, R1_HI, R1_LO = 0x60, 0x64, 0x70, 0x74


class ModelError(EmuError):
    """The microcode did something the hardware model has no behaviour for."""


class Port:
    def __init__(self, pid, kind):
        self.id, self.kind = pid, kind            # kind: "rx", "tx", "oh"
        self.regs = {FCA_REG[kind]: FCA_RESET[kind]} if kind in FCA_REG else {}   # BMI block offset -> word
        self.tasks = set()                        # live TNUMs
        self.wire = []                            # tx: transmitted frames; rx: not used
        self.rx_dropped = 0                       # frames BMI could not stage
        self.cursor = None                        # +0x38c protocol latch
        self.stopped = False
        self.held = False                         # tx: the MAC cannot send (a slow or paused link)
        self.waiting = False                      # tx: BMI owes the controller a task once it can
        self.seq = 0                              # rx: dispatch order of the port's tasks (FPM order restoration)
        self.orr_waiting = []                     # rx: tasks whose order-restoring enqueue waits for earlier ones

    @property
    def enabled(self):
        return bool(self.regs.get(0, 0) & EN)

    def nia_reg(self):
        return {"rx": 0x20, "tx": 0x18, "oh": 0x10}[self.kind]

    def page_reg(self):
        return {"rx": 0x60, "tx": 0x20, "oh": 0x60}[self.kind]


def gross_sum(data):
    """Folded, not complemented, one's-complement sum of `data` as big-endian 16-bit words
    (an odd last byte is the high half of a word)."""
    if len(data) & 1:
        data = bytes(data) + b"\0"
    total = sum(int.from_bytes(data[n:n + 2], "big") for n in range(0, len(data), 2))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return total


# FMBM_PPn (MXT << 24 | MXD << 8) as the board reads them after an FMan reset (conformance task_sequence,
# 2026-11-22; whether these are hardware reset values or survive the reset as the policer's PAR does is not known).
# The offline port 3 the probes use has MXT 0: one task per enable, and none after it ends (board, 6 runs).
FMBM_PP_RESET = {**{pid: 0x00000100 for pid in (0x02, 0x03)}, **{pid: 0x05000300 for pid in range(0x04, 0x08)},
                 **{pid: 0x03000100 for pid in range(0x08, 0x0E)}, 0x10: 0x0D000700, 0x11: 0x0D000700,
                 **{pid: 0x03000200 for pid in range(0x28, 0x2E)}, 0x30: 0x0D000B00, 0x31: 0x0D000B00}


class Fman:
    """FMan with `cpu` (emu.core.Cpu) inside.

    slice=(lo, hi) with a seed interleaves the controllers at instruction
    granularity (random slices of lo..hi instructions) to expose races;
    without it every stage runs to its boundary.
    """

    def __init__(self, *, profile=None, seed=None, slice=None, fifo=(0x1000, 0x20000), ddr=(0x80000000, 32 << 20),
                 scramble=True, trace=None, ports=None, external=None, bman=None, open_dma_at_handover="complete"):
        """`profile` (a `BoardProfile` or built-in profile name) or explicit `ports` is required.
        `external` (an ExternalBus) and `bman` (a bman.Bman) are shared with the rest of a
        modelled SoC (soc.Ls1046a); without them the FMan gets its own DDR at `ddr` and its own BMan.
        `open_dma_at_handover`: what a hand-over to BMI/QMI with DMA requests still open does:
        "complete" them first (ASSUMED: NXP v210 ends every host command with a DMA write right
        before its enqueue hand-over, so the board must allow it; hardware contract question 9) or
        "refuse" (ModelError)."""
        if ports is None:
            resolved = get_profile(profile)
            ports = resolved.ports
            self.profile = resolved
        else:
            self.profile = get_profile(profile) if profile is not None else None
        self.open_dma_at_handover = open_dma_at_handover
        self.cpu = Cpu(scramble=scramble, trace=trace, external=external)
        self.muram = self.cpu.muram
        self.ddr_base = ddr[0]
        self.ddr = self.cpu.external.add_ram(ddr[0], ddr[1], "DDR") if external is None else None
        self.rng = random.Random(seed)
        self.slice = slice
        self.free_buffers = deque(range(fifo[0], fifo[1], 0x100))
        self.fifo_bounds = tuple(fifo)
        self.buffer_owner = {}                    # buffer address -> tnum
        self.links = {}                           # buffer -> next buffer (internal frame chains)
        self.free_tnums = deque(range(128))     # FPM pool; dispatch takes the first, freed TNUMs go last
        self.allocated = set()                    # TNUMs tnum.alloc gave out that are no task yet
        self.orphaned = set()                     # TNUMs a task left by becoming another (park.cont after set_low8)
        self.tasks = {}                           # tnum -> Task
        self.ports = {}
        self.ready = deque()
        self.parked = {}                          # tnum -> Task
        self.last_run = None
        self.running = [None] * 4
        self._sm_blocked = set()                  # controllers currently yielded on SM_RETRY
        self.current = None
        self.unconstrained = set()                # PortIDs written unconstrained to FMFP_PRC
        self.fpm = {FPM_EXTC: 0, FPM_EXT1: 0, FPM_EXT2: 0, FPM_PRC: 0, FPM_TNC: 0, FPM_TIMER0: 0, FPM_TIMER1: 0}
        self.fcev, self.cee = [0] * 4, [0] * 4
        self.time = 0                             # instructions executed
        self._clock = 0                           # FMFP_TSP; advanced by the test, so runs are repeatable
        self.last_idle = False
        self.quiet_exclude = []                   # (address, length) in MURAM that run() ignores when it looks for
                                                  # quiescence: counters a polling pass may keep changing
        self.stats = {"stages": 0, "idle_waits": 0, "rx_released": 0, "tx_sent": 0, "wakes": 0,
                      "timer_wakes": 0, "timer_dropped": 0, "timer_latched": 0, "retriggers": 0,
                      "retriggers_deferred": 0, "parsed": 0}
        self.common = {0x04: 0x01FF0010, 0x08: 0x007B0000,
                       **{0x104 + 4 * (pid - 1): pp for pid, pp in FMBM_PP_RESET.items()}}
        # BMan and normal-mode receive.  What the board showed is cited from ZC; everything else
        # is marked GUESS.
        self.bman = bman if bman is not None else Bman()   # pools: lists of buffer addresses (stacks)
        self.bman_log = []                        # ("release" | "acquire" | "bmi", bpid, address) in order
        self.bman_random = seed is not None       # GUESS: which buffer a pool gives is not ours to know
        self.gate = 0                             # BMI common +0x60: 0 or the holder's (controller + 1) << 28
        self.index = None                         # controller executing now
        self.r1_busy = 0                          # reads of the command that still show it busy
        self.r1_status = 0
        self.vsp = _Registers()
        self.cpu.local.map(VSP, 0x1000, self.vsp)
        self.stats.update(rx_returned=0, rx_filled=0, r1_release=0, r1_acquire=0, r1_empty=0, gate_denied=0)
        # QMan: frame queues the host initialised (fq_init), served by the normal-mode transmit port
        # whose FMQM_PnDC sub-portal is the queue's channel (board, 2026-11-19: CAGE).
        self.qman = {}                            # FQID -> {"channel", "frames", "bytes", "threshold"}
        self.stats.update(qm_enqueued=0, qm_rejected=0, orr_held=0, tx_fd=0, tx_dtc=0)
        self.cpu.local.map(BMI, 0x40000, _Bmi(self))
        self.cpu.local.map(FPM, 0x200, _Fpm(self))
        self.prs = self.cpu.local.map(PRS, 0x1000, _Registers())
        self.kg = self.cpu.local.map(KG, 0x1000, KeyGen())
        self.plcr = self.cpu.local.map(PLCR, 0x1000, Policer())
        hooks = self.cpu.hooks
        for name in ("unit0.startup2", "unit0.startup3", "unit0.startup4"):
            hooks[name] = lambda cpu, c, i: None
        hooks["tnum.alloc"] = self._tnum_alloc
        self.cpu.foreign_task_op = self._foreign_task_op
        self.cpu.resolve_task = self.tasks.get
        hooks["regpair.init"] = self._regpair_init
        hooks["frame.base.set"] = self._frame_base_set
        hooks["frame.base.merge_lo8"] = self._frame_base_set
        hooks["frame.base.merge_hi8"] = self._frame_base_set
        hooks["frame.icad_spid.read"] = self._icad_spid_read
        hooks["task.boundary"] = self._boundary
        for name in ("frame.icad_spid.set", "frame.error_rspid.set"):
            hooks[name] = self._icad_spid_set
        for pid, kind in ports.items():
            self.ports[pid] = Port(pid, kind)

    # ---- clock and request-line timers ----------------------------------------
    # Measured on the board (TIMER, probe sets r6x z1, r7x, r8x; SURF 1.2.1):
    #   * FPM 0x58 holds a byte per line 0..3, 0x5c per line 4..7: bit 7 enable, bits 6..2
    #     selector k, bits 1..0 not stored;
    #   * an enabled line ticks at each rising edge of FMFP_TSP bit 31 - k (free-running: the
    #     phase is the counter's, not the enable's); enabling while that bit is 1 ticks at once;
    #   * a tick re-admits the line's TNUM if it is parked at that moment; otherwise (running,
    #     polling, waiting for a DMA) the tick is dropped, not kept for the next park;
    #   * a latched line (its FMFP_EXTC bit set) gets no ticks until it is cleared;
    #   * a whole-word rewrite does not disturb a line whose byte is unchanged.
    # The clock is set by the test.  A step that crosses several edges of one line delivers one
    # tick: with the task parked the further ones would have found nothing new.
    @property
    def clock(self):
        return self._clock

    @clock.setter
    def clock(self, value):
        old, self._clock = self._clock, value
        for line in range(8):
            byte = self._timer_byte(line)
            if byte & 0x80:
                bit = 31 - (byte >> 2 & 0x1F)
                if ((value >> bit) + 1) // 2 > ((old >> bit) + 1) // 2:    # the bit rose in (old, value]
                    self._tick(line)

    def _timer_byte(self, line):
        word = self.fpm[FPM_TIMER0] if line < 4 else self.fpm[FPM_TIMER1]
        return (word >> (24 - 8 * (line & 3))) & 0xFF

    def _tick(self, line):
        if self.fpm[FPM_EXTC] & (0x80000000 >> line):
            self.stats["timer_latched"] += 1
            return False
        task = self.parked.pop(self._line_tnum(line), None)
        if task is None:
            self.stats["timer_dropped"] += 1
            return False
        self.stats["timer_wakes"] += 1
        self.ready.append(task)
        return True

    def _timer_write(self, offset, value):
        value &= 0xFCFCFCFC
        old, self.fpm[offset] = self.fpm[offset], value
        for n in range(4):
            shift = 24 - 8 * n
            was, now = (old >> shift) & 0xFF, (value >> shift) & 0xFF
            if now & 0x80 and now != was and self._clock >> (31 - (now >> 2 & 0x1F)) & 1:
                self._tick(n + (0 if offset == FPM_TIMER0 else 4))

    def timer_next(self):
        """Clock value of the next tick that would wake a parked task (a line that is enabled,
        not latched and mapped to a parked TNUM), or None."""
        best = None
        for line in range(8):
            byte = self._timer_byte(line)
            if not byte & 0x80 or self.fpm[FPM_EXTC] & (0x80000000 >> line) or self._line_tnum(line) not in self.parked:
                continue
            bit = 31 - (byte >> 2 & 0x1F)
            half = 1 << bit
            edge = ((self._clock >> bit) + 1) // 2 * 2 * half + half       # next clock value with the bit just risen
            best = edge if best is None else min(best, edge)
        return best

    def timer_kick(self):
        """Deliver the tick `timer_next` names without moving the clock: for tests that keep the
        clock still (the emulator has no time of its own) and only need the parked task to make
        the passes it would make as time goes by.  True if a task was woken."""
        woken = False
        for line in range(8):
            if self._timer_byte(line) & 0x80:
                woken = self._tick(line) or woken
        return woken

    def _extc_write(self, value):
        """FMFP_EXTC: bits 31..24 raise lines, bits 23..16 clear them.  Board (EXTC, SURF
        1.2.1): a raise is an edge.  It re-admits the line's TNUM if that task is parked at
        that moment, and latches the line until it is cleared; a latched line ignores raises."""
        for line in range(8):
            bit = 0x80000000 >> line
            if value & bit and not self.fpm[FPM_EXTC] & bit:
                self.fpm[FPM_EXTC] |= bit
                task = self.parked.pop(self._line_tnum(line), None)
                if task is not None:
                    self.stats["wakes"] += 1
                    self.ready.append(task)
        self.fpm[FPM_EXTC] &= ~((value & 0x00FF0000) << 8)

    # ---- host view ------------------------------------------------------------
    def host_read32(self, address):
        return self.cpu.local.read32(address)

    def host_write32(self, address, value):
        if address == FPM + FPM_PRC:              # PortID << 24 | CPA << 16 | ...: CPA 3 = unconstrained
            port_id, cpa = value >> 24 & 0xFF, value >> 16 & 3
            (self.unconstrained.add if cpa == 3 else self.unconstrained.discard)(port_id)
            self.fpm[FPM_PRC] = value
            return
        if BMI <= address < BMI + 0x40000 and (address & 0xFFF) == 0 and address >> 12 != BMI >> 12:
            pid = (address - BMI) >> 12
            port = self.ports.get(pid)
            if port is None:
                raise ModelError(f"BMI port {pid:#x} does not exist on this board")
            was = port.enabled
            port.regs[0] = value
            if port.enabled and not was:
                self._enable(port)
            return
        if address == FPM + FPM_EXTC:             # the host raises or clears request lines
            self._extc_write(value)
            return
        if address in (FPM + FPM_TIMER0, FPM + FPM_TIMER1):
            self._timer_write(address - FPM, value)
            return
        if FPM + FPM_CEE <= address < FPM + FPM_CEE + 16:
            self.cee[(address - FPM - FPM_CEE) >> 2] = value
            return
        if FPM + FPM_CEV <= address < FPM + FPM_CEV + 16:   # acknowledge events
            self.fcev[(address - FPM - FPM_CEV) >> 2] &= ~value
            return
        self.cpu.local.write32(address, value)

    def irq(self):
        """Level of the FMan interrupt line as far as controller events go."""
        return any(e & m for e, m in zip(self.fcev, self.cee))

    def load_image(self, words, origin=0):
        self.cpu.load(origin, words)

    def reset(self):
        """Run the reset entry (I-RAM word 0) on each controller (HC contract 2)."""
        for index in range(4):
            task = Task(index, 0, entry=0)        # TNUMs 0..3 stand for the reset contexts, held while parked
            task.info_tnum = 0                    # board (boot probe): task.info reads 0 on every controller
            task.fca = 0                          # board 2026-12-12: reset context uses DEAS=0 (32-bit DMA)
            if index in self.free_tnums:
                self.free_tnums.remove(index)
            task.windows[28] = task.windows[29] = None
            while True:
                self.current = task
                self.index = index
                event = self.cpu.run_stage(index, task)
                self.current = self.index = None
                if event.kind == WAIT:
                    if event.dma_pending:
                        self.cpu.complete_dma(task)
                    continue
                break
            if event.kind == PARK:
                self.parked[task.tnum] = self.tasks[task.tnum] = task      # (its own TNUM or the one it became)
            elif event.kind != HANDOFF:
                raise ModelError(f"reset stage of controller {index} ended with {event.kind}")
        held = set(self.tasks) | self.allocated | self.orphaned
        front = [t for t in range(4) if t not in held and t not in self.free_tnums]
        self.free_tnums.extendleft(reversed(front))   # board: with the reset contexts ended, the first task is TNUM 0

    # ---- task creation ----------------------------------------------------------
    def _alloc_buffer(self, tnum):
        if not self.free_buffers:
            return None
        address = self.free_buffers.popleft()
        self.buffer_owner[address] = tnum
        self.muram.write(address, bytes(0x100))
        return address

    def _foreign_unit(self, address):
        """A 256-byte MURAM unit outside BMI's internal-buffer pool (FMBM_CFG1 FBPS/FBPO)."""
        return self.fifo_bounds[1] <= address < len(self.muram.data) or 0 <= address < self.fifo_bounds[0]

    def _free_buffer(self, address):
        if self.buffer_owner.pop(address, None) is None:
            raise ModelError(f"internal buffer {address:#x} freed twice or never allocated")
        self.links.pop(address, None)
        self.free_buffers.append(address)

    def _new_task(self, port):
        if not self.free_tnums:
            return None
        tnum = self.free_tnums.popleft()
        ic = self._alloc_buffer(tnum)
        if ic is None:
            self.free_tnums.appendleft(tnum)
            return None
        task = Task(tnum, port.id, entry=port.regs.get(port.nia_reg(), 0) & 0x3FFF)
        task.info_flag = 1                        # task.info bit 31 on a dispatched task (board, Task.info)
        task.fca = port.regs.get(FCA_REG[port.kind], 0)   # sampled at dispatch (ASSUMED)
        task.ic_address = ic
        task.windows = {26: Window(self.muram, ic), 28: None, 29: None}
        self.muram.w32(ic + 0x10, port.regs.get(port.page_reg(), 0))
        task.boundary_nia = None
        self.tasks[tnum] = task
        port.tasks.add(tnum)
        return task

    def _enable(self, port):
        port.stopped = False
        nia = port.regs.get(port.nia_reg(), 0)
        if port.kind == "rx":
            if not port.regs.get(0, 0) & IM:      # normal mode
                if port.regs.get(0x14, 0):
                    raise ModelError(f"port {port.id:#x}: FMBM_RICP must be 0 in normal mode (probed so only)")
                vector = port.regs.get(0x70, 0) & 0xFFFFFF
                if vector not in (NIA_ENQUEUE, NIA_ENQUEUE_ORR) and (not vector or vector & 0xFF0000):
                    raise ModelError(f"port {port.id:#x}: FMBM_RFENE {vector:#x} is neither a controller action nor "
                                     "the QMI enqueue")
            return
        if port.kind == "tx" and not port.regs.get(0, 0) & IM:   # normal mode: QMI dequeues, no task
            if nia != NIA_DEQUEUE:
                raise ModelError(f"port {port.id:#x}: normal-mode transmit with FMBM_TFDNE {nia:#x} (only QMI dequeue modelled)")
            self._serve_port(port)
            return
        if port.kind == "oh" and nia == NIA_DEQUEUE:   # normal-mode offline port: QMI dequeues, then BMI fetches
            self._serve_oh(port)
            return
        if nia & 0xFF0000:
            raise ModelError(f"port {port.id:#x}: dequeue NIA {nia:#x} is not a controller action or QMI dequeue")
        pp = self.common.get(0x104 + (port.id - 1) * 4, 0)
        count = ((pp >> 24) & 0x3F) + 1 if port.kind == "oh" else ((port.regs.get(0x0C, 0) >> 12) & 0xF) + 1
        for _ in range(count):
            task = self._new_task(port)
            if task is None:
                raise ModelError("out of TNUMs or internal buffers while enabling a port")
            self.ready.append(task)

    def hold(self, pid, held):
        """Test hook: a transmit port whose link cannot take frames (held) gets no new
        transmit task after its current one; released, it gets one again."""
        port = self.ports[pid]
        port.held = held
        if not held and port.kind == "tx" and not port.regs.get(0, 0) & IM:
            self._serve_port(port)
            return
        if not held and port.waiting:
            port.waiting = False
            if port.enabled and not port.stopped:
                fresh = self._new_task(port)
                if fresh is None:
                    raise ModelError("no TNUM or buffer for the next transmit task")
                self.ready.append(fresh)

    def receive(self, pid, frame, status=0):
        """A frame arrives on Rx port `pid`.  Returns False if BMI had to drop it."""
        port = self.ports[pid]
        if not port.enabled:
            return False
        fof = ((port.regs.get(0x018, 0) >> 28) & 0xF) * 16
        payload = bytes(fof) + bytes(frame)
        need = (len(payload) + 255) // 256 + 1
        if len(self.free_buffers) < need:
            port.rx_dropped += 1
            return False
        task = self._new_task(port)
        if task is None:
            port.rx_dropped += 1
            return False
        buffers = [self._alloc_buffer(task.tnum) for _ in range(need - 1)]
        for index, address in enumerate(buffers):
            self.muram.write(address, payload[index * 256:index * 256 + 256])
            if index:
                self.links[buffers[index - 1]] = address
        im = bool(port.regs.get(0, 0) & IM)
        page = port.regs.get(0x60, 0)
        if not im:                                 # normal mode: the frame has no buffer yet (board:
            self.muram.w32(task.ic_address + 0x00, 0x00FF0000)   # BPID 255, address 0, offset 0; r3)
        rfne = port.regs.get(port.nia_reg(), 0)
        self.muram.w32(task.ic_address + 0x08, len(frame))
        # FDCS (bits 31..24) shows in the FD status (board 2026-12-12: all 8 bits copied); so does
        # FMBM_RFCA[COLOR] as the FCL pre-colour (RM 5.5.4.5.10; reset value green)
        color = port.regs.get(0x24, 0) >> 26 & 3
        task.pre_colour = color
        self.muram.w32(task.ic_address + 0x0C, status & ~0xC00 | (rfne & 0xFF000000) | color << 10)
        # Coarse-classification base: BMI copies FMBM_RCCB to IC+0x18 (board, independent mode: qe-isa-research
        # hardware/captures/fman-cc-dispatch-round1-20260822, ic-ccbase = rccb; normal mode ASSUMED the same).
        self.muram.w32(task.ic_address + 0x18, port.regs.get(0x34, 0))
        if not im:
            # ICAD (RM Table 5-32): B0 + FQID from FMBM_RFQID, A2 + PNUM from FMBM_RPP; the enqueue FQID
            # starts as that FQID (ASSUMED: one value with task.set_fqid's).  KS 0 and HPNIA = FMBM_RFPNE
            # (RM Table 5-19; board N8: IC+0x1c = 0x0d480100 after KeyGen with RFPNE 0x480100).
            rfqid, rpp = port.regs.get(0x60, 0), port.regs.get(0x30, 0)
            self.muram.w32(task.ic_address + 0x10, rfqid)
            self.muram.w32(task.ic_address + 0x14, (rpp >> 24) << 24 | (rpp & 0xFF) << 16)
            self.muram.w32(task.ic_address + 0x1C, port.regs.get(0x28, 0) & 0xFFFFFF)
            task.fqid = rfqid & 0xFFFFFF
            task.spid_default = (rpp >> 24 & 1) << 8 | (rfqid >> 24) & 0x3F     # VSPE, relative profile (SURF P2:p3.3)
        # Parse result: BMI's initial values from FMBM_RPRI_1..8 (RM 5.5.4.5.14; reset: logical port =
        # PortID, offsets 0xff; board FHW-219 saw them in the IC without the parser), and the running sum
        # (board, FHW-223): the folded one's-complement sum of the frame as 16-bit big-endian words from
        # its first byte (FCS not forwarded, CSI 0).
        for n in range(8):
            default = (pid & 0x3F) << 24 if n == 0 else 0xFFFFFFFF if n >= 4 else 0
            self.muram.w32(task.ic_address + 0x20 + 4 * n, port.regs.get(0x40 + 4 * n, default))
        self.muram.write(task.ic_address + 0x2A, gross_sum(frame).to_bytes(2, "big"))
        task.windows[28] = Window(self.muram, buffers[0] + fof, scalar=(fof << 24 | buffers[0]) if fof else buffers[0])
        task.frame_buffers = buffers
        if im:                                     # independent mode: 0x60 is the parameter page (normal mode: FMBM_RFQID)
            task.windows[29] = Window(self.muram, page)
            task.entry_r27 = self.muram.r32(page)  # hardware loads r27 from the page's first word
        task.seq, port.seq = port.seq, port.seq + 1
        self._nia(task, rfne & 0xFFFFFF)
        return True

    def mac_receive(self, mac, frame):
        """A frame (without FCS) arrives at mEMAC `mac` (1..10), whose registers a board model maps on
        the local bus (fman_emu.board.Board.attach_fman).  Passes to its Rx port when RX_EN is set and
        (PROMIS is set, frame is broadcast, or unicast DMAC matches MAC_ADDR_0/MAC_ADDR_1; multicast is
        dropped under PROMIS=0 with empty hash table).  Oversized frames (len+4 > MAXFRM) are truncated
        to min(len-4, MAXFRM & ~3) and delivered with FD status LGE (0x40000); with CRC_FWD (0x40),
        non-oversized frames append the 4-byte Ethernet FCS (board 2026-12-12)."""
        base = MEMAC + (mac - 1) * MEMAC_STRIDE
        try:
            command, maxfrm = self.cpu.local.read32(base + MAC_CMD), self.cpu.local.read32(base + MAC_MAXFRM)
        except BusError:
            raise ModelError(f"MAC{mac}: no mEMAC model is attached") from None
        if not command & MAC_RX_EN:
            return False
        if len(frame) >= 6 and not (command & 0x10):                           # PROMIS=0 address filter
            if frame[:6] == b"\xff\xff\xff\xff\xff\xff":
                pass                                                           # broadcast accepted
            elif frame[0] & 1:
                dev, _ = self.cpu.local._find(base)
                dev = getattr(dev, "device", dev)
                if not (dev is not None and getattr(dev, "mcast_allows", lambda _: False)(frame)):
                    return False                                               # multicast dropped unless hash matches
            else:
                mac0 = self.cpu.local.read32(base + 0x00C)
                mac1 = self.cpu.local.read32(base + 0x010)
                if bytes(frame[:6]) != mac0.to_bytes(4, "little") + (mac1 & 0xFFFF).to_bytes(2, "little"):
                    return False
        status = 0
        if len(frame) + 4 > maxfrm:                                            # board 2026-12-12: truncate + LGE (0x40000)
            status = 0x00040000
            frame = bytes(frame)[:min(max(0, len(frame) - 4), maxfrm & ~3)]
        elif command & 0x40:                                                   # CRC_FWD: forward 4-byte FCS
            frame = bytes(frame) + (zlib.crc32(frame) & 0xFFFFFFFF).to_bytes(4, "little")
        return self.receive(0x08 + mac - 1 if mac <= 8 else 0x10 + mac - 9, frame, status=status)

    def _parse(self, task, port, hxs):
        """Hard parser (fman_emu.parser) over the task's frame; then the frame window and frame.base
        point at the parse end (board, N7/N8).  The frame starts at offset 0 of its first internal
        buffer, so Parse Result offsets are frame offsets."""
        if port.kind not in ("rx", "oh") or not getattr(task, "frame_buffers", None):
            raise ModelError(f"{task!r}: parser NIA on a {port.kind} port task without a received or fetched frame")
        if not self.prs.read32(PRS_RPIMAC) & PRS_PEN:
            raise ModelError(f"{task!r}: parser NIA while FMPR_RPIMAC[PEN] is clear (not modelled)")
        if port.regs.get(PRS_PCAC, 0) & PRS_PSTOP:
            raise ModelError(f"{task!r}: parser NIA while the port's FMPR_PxCAC[PSTOP] is set (not modelled)")
        fof = (((port.regs.get(0x018, 0) >> 28) & 0xF) * 16) if port.kind == "rx" else 0
        config = [port.regs.get(PRS_PORT_MEM + 4 * n, 0) for n in range(32)]
        ic = task.ic_address
        start, frame = self._frame_bytes(task)
        pr = bytearray(self.muram.read(ic + 0x20, 32))
        context = bytearray(self.muram.read(ic, 0x20))
        nia = port.regs.get(OH_FPNE if port.kind == "oh" else 0x28, 0) & 0xFFFFFF    # FMBM_OFPNE / RFPNE (RM)
        soft = None
        if any(config[2 * n] & SSA_EN for n in range(16)):
            code = b"".join(self.prs.read32(4 * n).to_bytes(4, "big") for n in range(SP_CODE_BYTES // 4))
            params = b"".join(self.prs.read32(PRS_SXPAW + 4 * n).to_bytes(4, "big") for n in range(16))
            soft = SoftParser(code, params, cycle_limit=self.prs.read32(PRS_RPCLIM) & 0xFFFF)
        fd_len = self.muram.r32(ic + 0x08) & 0xFFFFF
        parse_len = max(0, fd_len - fof) if fof else fd_len         # board 2026-12-12: FMBM_RIM[FOF] shifts start & trims parse len
        parse_frame = frame[:parse_len] if fof else frame
        try:
            status, end, nia = parse_array(parse_frame, pr, self.muram.r32(ic + 0x0C), hxs, config,
                                           port.regs.get(PRS_CTPID, CTPID_RESET), context, nia, soft,
                                           length=parse_len)
        except ParserUnmodelled as error:
            raise ModelError(f"{task!r}: {error}") from None
        self.muram.write(ic + 0x20, bytes(pr))
        self.muram.write(ic, bytes(context))
        self.muram.w32(ic + 0x0C, status)
        if fof:                                                     # board 2026-12-12: r28 = fof<<24 | (buf + end)
            base = task.frame_buffers[0] + end
            task.windows[28] = Window(self.muram, base, scalar=fof << 24 | base)
        else:
            base = task.frame_buffers[0] + start + end
            task.windows[28] = Window(self.muram, base, scalar=start << 24 | base if start else base)
        self.stats["parsed"] += 1
        return nia

    def _frame_bytes(self, task):
        """(start, bytes) of the frame the parser and KeyGen see: from offset `start` of the first internal buffer,
        the top byte of the frame coordinate (r28), as far as the buffers hold it.  The start is 0 for a received or
        fetched frame; NXP v106's IP reassembly builds the reassembled frame's headers at buffer + 8, sets r28's top
        byte to 8 (frame.base.merge_hi8) and hands the task to the parser (board 2026-11-23: the reassembled frame
        was classified as an ordinary IPv6/UDP frame).  ASSUMED: the parser and KeyGen start at that offset."""
        window = task.windows.get(28)
        start = window.scalar >> 24 & 0xFF if window is not None else 0
        if start and (window.base & ~0xFF) != task.frame_buffers[0]:
            raise ModelError(f"{task!r}: frame coordinate with start offset {start} outside the first frame buffer")
        length = self._frame_length(task)
        data = b"".join(self.muram.read(b, 0x100) for b in self._chain(task.frame_buffers[0]))
        return start, data[start:start + length]

    def _frame_length(self, task):
        """The frame bytes the internal buffers hold: IC+8's length; on an offline port only what BMI
        fetched (0x500208 fetches the header, up to 256 bytes)."""
        length = self.muram.r32(task.ic_address + 0x08) & 0xFFFFF
        fetched = getattr(task, "fetched", None)
        return length if fetched is None else min(length, fetched)

    def _keygen(self, task, port, nia):
        """KeyGen (fman_emu.keygen) over the task's frame and IC; returns the next NIA."""
        if port is None or port.kind not in ("rx", "oh") or not getattr(task, "frame_buffers", None):
            raise ModelError(f"{task!r}: KeyGen NIA on a task without a received or fetched frame")
        ic = task.ic_address
        _, frame = self._frame_bytes(task)
        context = bytearray(self.muram.read(ic, 0x88))
        try:
            nxt, fqid, spid, scheme = self.kg.process(nia, port.id, context, frame)
        except KeyGenUnmodelled as error:
            raise ModelError(f"{task!r}: {error}") from None
        self.muram.write(ic, bytes(context))
        if fqid is not None:
            task.fqid = fqid
        if spid is not None:
            task.spid = spid
        self.stats["keygen"] = self.stats.get("keygen", 0) + 1
        return nxt

    def _policer(self, task, nia):
        """Policer (fman_emu.policer) on the task's IC; returns the next NIA.  The timestamp is FMFP_TSP
        (fman_emu.policer: ASSUMED)."""
        task.policer_steps = getattr(task, "policer_steps", 0) + 1
        if task.policer_steps > POLICER_CHAIN:
            raise ModelError(f"{task!r}: more than {POLICER_CHAIN} policer steps (a profile concatenation loop)")
        ic = task.ic_address
        context = bytearray(self.muram.read(ic, 0x40))
        try:
            nxt, _, colour = self.plcr.process(nia, task.port_id, context, self.clock,
                                               pre_colour=getattr(task, "pre_colour", None))
        except PolicerUnmodelled as error:
            raise ModelError(f"{task!r}: {error}") from None
        task.pre_colour = colour
        self.muram.write(ic + 0x0C, bytes(context[0x0C:0x10]))
        self.stats["policed"] = self.stats.get("policed", 0) + 1
        return nxt

    def _chain(self, buffer):
        while True:
            yield buffer
            following = self.links.get(buffer, buffer)
            if following == buffer:
                return
            buffer = following

    # ---- controller hooks ---------------------------------------------------------
    def _tnum_alloc(self, cpu, c, i):
        # board: the first tnum.alloc gives 5 whether the live task is TNUM 0 (service_task) or 4 (v210), and
        # an exhaustion run gave 123 = TNUMs 5..127; ASSUMED: tnum.alloc never hands out 0..4
        tnum = next((t for t in self.free_tnums if t >= TNUM_ALLOC_FIRST), None)
        if tnum is not None:
            self.free_tnums.remove(tnum)
            self.allocated.add(tnum)
            c.set(i.a if hasattr(i, "a") else 0, 0x80000000 | tnum)
        else:
            c.set(i.a, 0)

    # ---- task operations on another TNUM (task.info.set_low8) ------------------------
    # Board (dynamic-sfp-ports docs/fman-extc.md §3 and z4; qe-isa-research fman-task-lifecycle.md):
    #   * tnum.alloc + set_low8 + task.set_cont + set_low8 back builds a parked service TNUM that a
    #     request line or a timer wakes at that continuation (x4);
    #   * set_low8 to a fresh TNUM + park.cont: the running task parks as that TNUM (N9 A);
    #   * set_low8 + task.retrigger re-admits another parked TNUM at its stored continuation and the
    #     caller goes on; armed while the target runs, it is delivered when the target parks (one trial);
    #   * set_low8 + task.retrigger.default_cont did not run the target and left a port task's INEX
    #     set (z4): not modelled.
    # ASSUMED: a service TNUM gets an internal buffer for r26 and PortID 0 (it has no port); a set_cont
    # for a parked TNUM replaces its continuation; the TNUM a task left by becoming another is not freed.
    def _foreign_task_op(self, cpu, c, i, target):
        m = i.m
        other = self.tasks.get(target)
        parked = other is not None and self.parked.get(target) is other
        if m in ("task.set_cont", "task.set_cont.reg"):
            cont = (i.target if m == "task.set_cont" else c.reg(i.b)) & 0x3FFF
            if other is None:
                other = self._service_task(target)
            elif not parked:
                raise ModelError(f"{m} for TNUM {target}, which is not parked (untested)")
            other.continuation = cont
            other.drd[0] = cont << 6
            return None
        if m == "task.retrigger":
            if other is None:
                raise ModelError(f"task.retrigger for TNUM {target}, which is no task")
            if parked:
                del self.parked[target]
                self.ready.append(other)
                self.stats["retriggers"] += 1
            else:
                other.retrigger_pending = True
            return None
        if m == "task.retrigger.default_cont":
            return cpu._unimplemented(c, i, f"for another TNUM ({target}): on the board it did not run the target "
                                            "and left a port task's INEX set (r6x z4)")
        if m == "park.cont":
            if other is not None:
                raise ModelError(f"park.cont as TNUM {target}, which is already a task (untested)")
            self._take_allocated(target)
            self._become(c.task, target)
            return Cpu._task(cpu, c, i)
        raise ModelError(f"{m}: no model for another TNUM")

    def _take_allocated(self, tnum):
        if tnum not in self.allocated:
            raise ModelError(f"TNUM {tnum} was not allocated with tnum.alloc")
        self.allocated.discard(tnum)

    def _service_task(self, tnum):
        self._take_allocated(tnum)
        ic = self._alloc_buffer(tnum)
        if ic is None:
            raise ModelError(f"no internal buffer for service TNUM {tnum}")
        task = Task(tnum, 0)
        task.fca = FCA_MA | FCA_DEAS              # board 2026-12-12: service tasks run with MA=1, DEAS=1 (even if spawner OFCA=0)
        task.info_context = (0x10, 0)             # board: a service task's task.info is 0x10TT00TT
        task.ic_address = ic
        task.windows = {26: Window(self.muram, ic), 28: None, 29: None}
        task.boundary_nia = None
        self.tasks[tnum] = self.parked[tnum] = task
        return task

    def _become(self, task, tnum):
        old = task.tnum
        self.tasks.pop(old, None)
        # The port keeps the old TNUM as one of its tasks: board 2026-11-23 (v210 under FMD's IPR set-up, an
        # offline frame task sent to action 0, whose reset entry parks it as a tnum.alloc TNUM): the port
        # dequeued nothing more with FMBM_PP MXT = 1.
        for address, owner in self.buffer_owner.items():
            if owner == old:
                self.buffer_owner[address] = tnum
        for n, region in enumerate(self.cpu.dma_regions):
            if region is not None and region[2] == old:
                self.cpu.dma_regions[n] = (region[0], region[1], tnum)
        task.adopt(tnum)
        task.info_context = (0x10, 0)             # a tnum.alloc TNUM runs with service context (ASSUMED as _service_task)
        self.tasks[tnum] = task
        self.orphaned.add(old)

    def _own_task_op(self, c, i):
        if Cpu._foreign(c.task):
            self.cpu._unimplemented(c, i, f"task.info names TNUM {c.task.target()}: which task's state this writes is untested")

    def _regpair_init(self, cpu, c, i):
        # On r26/r28 the effect is contextual and not observable (HC contract 2.2): ignored here.
        if i.a in (26, 28):
            return
        c.set(i.a, c.id)
        if i.a + 1 < 31:
            c.set(i.a + 1, 0x41)

    def _frame_base_set(self, cpu, c, i):
        """frame.base.set / merge_lo8 / merge_hi8 (board, fman-task-and-unit-state.md "Frame base"):
        the base, its low byte from low8(source), its high byte from source & 0xff000000."""
        self._own_task_op(c, i)
        value = c.reg(i.a)
        old = 0 if c.task.windows[28] is None else c.task.windows[28].scalar
        if i.m == "frame.base.merge_lo8":
            value = (old & 0xFFFFFF00) | (value & 0xFF)
        elif i.m == "frame.base.merge_hi8":
            value = (old & 0x00FFFFFF) | (value & 0xFF000000)
        was = c.task.windows[28]
        c.task.windows[28] = Window(self.muram, value & 0x00FFFFFF, scalar=value,   # as Controller.set_frame
                                    origin=None if was is None else was.origin)
        cpu.bind(c, c.task)

    def _boundary(self, cpu, c, i):
        c.task.boundary_nia = c.reg(i.b)
        return Cpu._task(cpu, c, i)

    def _icad_spid_set(self, cpu, c, i):
        """The frame's storage-profile select (board, ZC v6/v7; SURF 1.4): bit 8 VSPE, bits 5..0 the relative
        profile; it lasts for the frame (also over a yield) and 0 means the port's own profile."""
        self._own_task_op(c, i)
        c.task.spid = c.reg((i.word >> 16) & 31) & 0x1FF

    def _icad_spid_read(self, cpu, c, i):
        """0x80000000 | the value frame.icad_spid.set (or KeyGen) loaded (board).  Before any set, on a normal-mode
        receive task: the port's default FMBM_RPP VSPE << 8 | FMBM_RFQID B0 with bit 31 CLEAR (board 2026-12-11:
        r28_alignment_spid); otherwise not modelled."""
        spid = getattr(c.task, "spid", None)
        if spid is not None:
            c.set(i.a, 0x80000000 | spid)
            return
        default = getattr(c.task, "spid_default", 0)
        c.set(i.a, default)                                    # board 2026-12-12: O/H task before set reads 0

    # ---- BMan through the BMI ------------------------------------------------------
    def pool(self, bpid):
        if not 0 <= bpid < len(self.bman.pools):
            raise ModelError(f"BMan pool {bpid} does not exist ({len(self.bman.pools)} pools; a normal-mode receive "
                             "frame's descriptor names BPID 255 until it is prepared)")
        return self.bman.pools[bpid]

    def _pool_take(self, bpid):
        pool = self.pool(bpid)
        if not pool:
            return None
        return pool.pop(self.rng.randrange(len(pool)) if self.bman_random else -1)

    def _prepare(self, task, port, discard=False):
        """Prepare to enqueue (or Discard Frame 0x5000c1) on a normal-mode receive port (board, ZC r3..v7;
        Pass 38/42 2026-12-12): Discard sets FD status DIS (0x20000); FMBM_RFSEM / FMBM_RFSDM / RCFG[FDOVR]
        decide error-queue routing vs drop; otherwise BMI takes a buffer from the first fitting valid pool
        (RMPD0..3 or VSP pools 0..3), writes the frame at buffer + BSM, puts the FD into the IC and goes on
        at FMBM_RFENE."""
        if port.regs.get(0, 0) & IM:
            raise ModelError(f"{task!r}: prepare to enqueue on an independent-mode port (not probed)")
        status = self.muram.r32(task.ic_address + 0x0C)
        if discard:
            status |= OH_FD_DIS
            self.muram.w32(task.ic_address + 0x0C, status)
        error, dropped = status & port.regs.get(OH_FSEM, 0), status & port.regs.get(OH_FSDM, 0)
        if error or dropped and port.regs.get(0x000, 0) & RX_FDOVR:
            task.fqid = port.regs.get(OH_EFQID, 0) & 0xFFFFFF   # board 2026-12-12: updates task.fqid, leaves IC+0x10 unchanged
        elif dropped:                                           # board 2026-12-12: drops before buffer allocation & RFENE
            self.stats["rx_discarded"] = self.stats.get("rx_discarded", 0) + 1
            self._retire(task, port)
            return
        if getattr(task, "fd_buffer", None) is not None:
            raise ModelError(f"{task!r}: second prepare to enqueue of one frame (board: the port stays stuck)")
        select = getattr(task, "spid", None)
        if select is None:
            select = getattr(task, "spid_default", 0)
        if select & 0x100:
            if self.common.get(BMI_SPICID + 4 * (port.id - 1), 0) != 0x60000000:
                raise ModelError(f"port {port.id:#x}: FMBM_SPICID is not 0x60000000 (the only value probed)")
            base = (select & 0x3F) * VSP_SIZE
            pool_regs = [self.vsp.regs.get(base + 4 * k, 0) for k in range(4)]
            margins = self.vsp.regs.get(base + 0x24, 0)
            others = [self.vsp.regs.get(base + r, 0) for r in (0x28, 0x2C, 0x30, 0x3C)]
        else:                                       # select 0, or VSPE clear: the port's own profile
            pool_regs = [port.regs.get(0x100 + 4 * k, 0) for k in range(4)]
            margins = port.regs.get(0x1C, 0)
            others = []
        valid_pools = [((w >> 16) & 0xFF, w & 0xFFFF) for w in pool_regs if w & 0x80000000]
        if not valid_pools:
            raise ModelError(f"{task!r}: storage profile (select {select:#x}) has no valid pool")
        if any(others):
            raise ModelError(f"{task!r}: storage profile (select {select:#x}) uses fields that were not probed")
        margin = (margins >> 16) & 0x1FF
        length = self.muram.r32(task.ic_address + 0x08) & 0xFFFFF
        if length == 0:
            raise ModelError(f"{task!r}: frame of length 0 handed to BMI")
        # board 2026-12-12: first-fit in pool-index order 0..3, falling back to subsequent fitting pools if empty
        fitting = [(bpid, size) for bpid, size in valid_pools if length + margin <= size]
        if not fitting:
            raise ModelError(f"{task!r}: {length} bytes at margin {margin} do not fit any configured buffer pool "
                             "(scatter/gather or discard: not modelled)")
        address = None
        for bpid, size in fitting:
            address = self._pool_take(bpid)
            if address is not None:
                break
        if address is None:
            raise ModelError(f"{task!r}: BMI found all fitting pools {[b for b, _ in fitting]} empty "
                             "(the frame is lost on the board: never let it happen)")
        data, buffer = b"", task.windows[28].base & ~0xFF      # ASSUMED: BMI takes the frame from its buffer
        while len(data) < length:
            data += self.muram.read(buffer, 0x100)
            following = self.links.get(buffer, buffer)
            if following == buffer and len(data) < length:
                raise ModelError(f"{task!r}: frame chain ends after {len(data)} of {length} bytes")
            buffer = following
        self.cpu.external.dma_write(address + margin, data[:length])   # nothing outside the frame (WOPT off; p35)
        self.muram.w32(task.ic_address + 0x00, bpid << 16 | (address >> 32) & 0xFF)
        self.muram.w32(task.ic_address + 0x04, address & 0xFFFFFFFF)
        self.muram.w32(task.ic_address + 0x08, margin << 20 | length)
        task.fd_buffer = (bpid, address)
        self.bman_log.append(("bmi", bpid, address))
        self.stats["rx_filled"] += 1
        fene = port.regs.get(0x70, 0) & 0xFFFFFF
        if fene in (NIA_ENQUEUE, NIA_ENQUEUE_ORR):
            return self._nia(task, fene)
        task.continuation = fene & 0x3FFF
        self.ready.append(task)

    def _prepare_oh(self, task, port, discard=False):
        """Offline 'Prepare to Enqueue Frame' or 'Discard Frame' (0x5000c1) without buffer allocation (RM
        5.5.5.7.4: allocation needs VSPE = 1 and EBAD = 0; _nia refuses that case), through the enqueue or
        discard decision (RM 5.5.6.8, Table 5-190): 'Discard Frame' sets FD status bit 14 (DIS); a status bit
        also set in FMBM_OFSEM, or in FMBM_OFSDM with FMBM_OCFG[FDOVR], selects the error queue
        FMBM_OEFQID; a bit in FMBM_OFSDM alone discards the frame; otherwise the frame keeps its queue.  A
        frame that is not discarded keeps the FD in the IC as dequeued (nothing is written to external memory)
        and goes on at FMBM_OFENE, or with ICAD NENQ skips the enqueue and releases the task's internal resources
        (NXP v106's IP reassembly keeps a fragment so).  Board (v210 ASK discard path, both masks 0): the frame reaches its queue
        with DIS set; with DIS in FMBM_OFSDM the frame is dropped, its buffer is returned to no pool and the
        port goes on with the next frame; with it in FMBM_OFSEM, or FMBM_OFSDM and FDOVR, it reaches
        FMBM_OEFQID (board, 2026-11-23, scratch board_reasm.py).  ASSUMED: other status bits act alike."""
        ic = task.ic_address
        status = self.muram.r32(ic + 0x0C)
        if discard:
            status |= OH_FD_DIS
            self.muram.w32(ic + 0x0C, status)
        regs = port.regs
        error, dropped = status & regs.get(OH_FSEM, 0), status & regs.get(OH_FSDM, 0)
        if error or dropped and regs.get(0x000, 0) & OH_FDOVR:
            task.fqid = regs.get(OH_EFQID, 0) & 0xFFFFFF
            self.muram.w32(ic + 0x10, self.muram.r32(ic + 0x10) & 0xFF000000 | task.fqid)
            self.stats["oh_error_queue"] = self.stats.get("oh_error_queue", 0) + 1
        elif dropped:                               # board: the FD's buffer goes to no BMan pool
            self.stats["oh_discarded"] = self.stats.get("oh_discarded", 0) + 1
            self._retire(task, port)
            return
        if task.no_enqueue:                         # NENQ: the enqueue step is skipped, BMI goes on with 'Release
            task.no_enqueue = False                 # Internal Resources' (RM 5.5.2 step 10; FMan_v3). The FD's
            self.stats["oh_no_enqueue"] = self.stats.get("oh_no_enqueue", 0) + 1     # buffer stays where it is.
            if task.not_last:
                return self._continuous(task, port)
            return self._retire(task, port)
        fene = port.regs.get(0x070, 0) & 0xFFFFFF
        if fene & 0x7F0000 and fene not in (NIA_ENQUEUE, NIA_ENQUEUE_ORR):
            raise ModelError(f"{task!r}: FMBM_OFENE {fene:#x} is not modelled")
        self._nia(task, fene)

    # ---- scheduling -----------------------------------------------------------------
    def _port_busy(self, task):
        """Constrained PortID: one executing stage per port at a time (HC contract 4).  An
        unconstrained one (FMFP_PRC CPA = 3, board 2026-11-19) runs its stages on any controller at once."""
        if task.port_id in self.unconstrained:
            return False
        return any(other is not None and other is not task and other.port_id == task.port_id and task.port_id
                   for other in self.running)

    def step(self):
        """Advance one controller by one stage (or one slice).  False when nothing can run."""
        order = list(range(4))
        if self.slice:
            self.rng.shuffle(order)
        elif self._sm_blocked:
            order = [k for k in order if k not in self._sm_blocked] + [k for k in order if k in self._sm_blocked]
        for index in order:
            task = self.running[index]
            resume = task is not None
            if not resume:
                for candidate in self.ready:        # first admissible task; the others keep their order
                    if not self._port_busy(candidate):
                        task = candidate
                        break
                if task is not None:
                    self.ready.remove(task)
                if task is None:
                    continue
            budget = self.rng.randint(*self.slice) if self.slice else None
            controller = self.cpu.controllers[index]
            if not resume and getattr(task, "entry_r27", None) is not None and task.dispatches == 0:
                controller.r[27] = task.entry_r27
            before = controller.steps if resume else 0
            self.current = task
            self.index = index
            event = self.cpu.run_stage(index, task, resume=resume, max_steps=budget)
            self.current = self.index = None
            self.last_run = task.tnum             # the scheduler's TNUM of the last stage (tests)
            self.time += controller.steps - before
            if event.kind in (STEPS, SM_RETRY):
                self.running[index] = task
                if event.kind == SM_RETRY:
                    self._sm_blocked.add(index)
                    if not self.slice:
                        # Nobody else can release it if no unblocked controller or runnable ready task exists.
                        has_free = any(t is None for t in self.running)
                        has_ready = has_free and any(not self._port_busy(t) for t in self.ready)
                        has_other = any(t is not None and k not in self._sm_blocked for k, t in enumerate(self.running))
                        if not has_other and not has_ready:
                            raise ModelError(f"{task!r} waits for a semaphore nobody will release (pc {event.pc:#x})")
                else:
                    self._sm_blocked.discard(index)
                return True
            self.running[index] = None
            self._sm_blocked.clear()
            self.stats["stages"] += 1
            self._boundary_event(task, event)
            return True
        return False

    def run(self, max_stages=400000, until=None, strict=True):
        """Run until nothing is ready (or `until()` is true).  Returns stages run.  With
        strict=False, reaching `max_stages` simply returns (the caller bounds time itself).

        A task that waits with nothing outstanding is a poller and never leaves
        the ready queue.  The model is quiescent when only such tasks are left,
        each of them last stopped at such a wait (not at one with DMA
        outstanding or another boundary), and a full round of them changed
        nothing in MURAM or the FPM state.
        """
        import zlib
        count = streak = 0
        mark = None
        while count < max_stages:
            if until is not None and until():
                break
            if not self.step():
                break
            count += 1
            if any(self.running):
                continue
            if not self.last_idle:
                streak, mark = 0, None
                continue
            if not all(getattr(task, "idle_wait", False) for task in self.ready):
                streak, mark = 0, None      # a task in the middle of a sequence is waiting for its turn
                continue
            streak += 1
            if streak >= len(self.ready) + 1:
                state = (zlib.crc32(self.quiet_image()), tuple(self.fcev), self.fpm[FPM_EXTC])
                if state == mark:
                    break
                streak, mark = 0, state
        else:
            if not strict:
                return count
            raise ModelError(f"still busy after {max_stages} stages (a task polling without parking?)")
        return count

    def quiet_image(self):
        data = self.muram.read(0, self.muram.size)
        if self.quiet_exclude:
            data = bytearray(data)
            for address, length in self.quiet_exclude:
                data[address:address + length] = bytes(length)
        return data

    def _boundary_event(self, task, event):
        kind = event.kind
        self.last_idle = kind == WAIT and not event.dma_pending
        task.idle_wait = self.last_idle
        if kind == WAIT:
            if event.dma_pending:
                self.cpu.complete_dma(task)
            else:
                self.stats["idle_waits"] += 1       # board: resumes at once, a busy poll
            self.ready.append(task)
        elif kind == PARK:
            if task.open_dma:
                self.cpu.complete_dma(task)         # board 2026-12-12: DMA completes asynchronously without wait.cont
            self._park(task)                        # a raise or a tick that came earlier is not kept (board)
        elif kind == HANDOFF:
            if task.open_dma:
                self.cpu.complete_dma(task)
            if event.retrigger:
                self.ready.append(task)
            else:
                self._park(task)                    # dormant: only an external request brings it back
        elif kind in (BOUNDARY, REDISPATCH):
            if task.pram_staged and kind == BOUNDARY:
                raise ModelError(f"{task!r}: task.boundary after task.pram_stage.set (board: stranded the frame, "
                                 "FMan reset needed)")
            nia = (task.boundary_nia if kind == BOUNDARY else event.nia) & 0xFFFFFF    # bit 23: ORR
            if nia != NIA_ENQUEUE_ORR:      # order restoration is modelled for the enqueue only; elsewhere
                nia &= 0x7FFFFF             # (the transmit hand-over 0xd000d0) the action without it
            self._nia(task, nia)
        elif kind == COMPLETE:
            if task.open_dma:
                self.cpu.complete_dma(task)
            self.parked[task.tnum] = task
        else:
            raise ModelError(f"unexpected stage end {kind}")

    def _park(self, task):
        if task.retrigger_pending:                  # another task's retrigger, armed while this one ran
            task.retrigger_pending = False
            self.stats["retriggers_deferred"] += 1
            self.ready.append(task)
            return
        self.parked[task.tnum] = task

    def _nia(self, task, nia):
        if not nia & 0x7F0000:                      # controller action: same task continues there
            if task.open_dma:
                self.cpu.complete_dma(task)         # board 2026-12-12: DMA completes across task.redispatch
            task.continuation = nia & 0x3FFF        # action 0 runs the reset entry, as for any other action
            self.ready.append(task)
            return
        if nia & 0x7F0000 == 0x440000:              # parser, HXS in the low bits; then FMBM_RFPNE/OFPNE (RM)
            return self._nia(task, self._parse(task, self.ports.get(task.port_id), nia & 0xFFFF))
        if nia & 0x7F0000 == 0x480000:              # KeyGen; then the scheme's NIA or FMKG_GCR[DEFNIA] (RM)
            return self._nia(task, self._keygen(task, self.ports.get(task.port_id), nia & 0xFFFF))
        if nia & 0x7F0000 == 0x4C0000:              # Policer; then the profile's colour NIA or FMPL_GCR[DEFNIA]
            return self._nia(task, self._policer(task, nia & 0xFFFF))
        if task.open_dma:
            if self.open_dma_at_handover == "refuse":
                raise ModelError(f"{task!r} handed to BMI with {task.open_dma} DMA request(s) open")
            self.cpu.complete_dma(task)
            self.stats["handover_dma"] = self.stats.get("handover_dma", 0) + 1
        a2 = task.icad_a2
        if a2 is None and hasattr(task, "spid_default"):     # normal mode: the IC's A2 (FMBM_RPP/OPP, KeyGen, context A)
            a2 = self.muram.read(task.ic_address + 0x14, 1)[0] & 0xFE
            if nia == NIA_FETCH_ALL or getattr(task, "ebd_done", False):
                a2 &= ~0x80                         # EBD: acted on by the whole-frame fetch (RM 5.5.5.7.3)
        port = self.ports.get(task.port_id)
        if port is None:
            raise ModelError(f"{task!r} has no port to hand NIA {nia:#x} to")
        # Operational bits a stage does not act on are ignored (RM Table 5-24, 5.5.5.3.3, 5.5.5.7.4; ASSUMED, not
        # board-probed): EBAD/FWD/CWD act only where a prepare to enqueue allocates buffers (an offline port's
        # does only with VSPE = 1 and EBAD = 0), so they are inert at an offline prepare without allocation, at
        # the QMI enqueue and at the release stage. NL (not last, continuous mode; RM 5.5.5.3.4, Table 5-87):
        # the release stage keeps the internal buffers, IC and TNUM and invokes FMBM_RCMNE/OCMNE instead.
        inert = 0
        if a2 and (nia in (NIA_ENQUEUE, NIA_ENQUEUE_ORR, NIA_RELEASE) and port.kind in ("rx", "oh")
                   or nia in (NIA_PREPARE, NIA_DISCARD) and port.kind == "oh" and getattr(task, "oh_fd", None) is not None):
            inert = A2_NL | A2_FWD | A2_EBAD | A2_CWD | (A2_NENQ if nia == NIA_RELEASE else 0)
            if nia in (NIA_PREPARE, NIA_DISCARD) and not a2 & A2_EBAD and self.muram.read(task.ic_address + 0x14, 1)[0] & 1:
                inert &= ~(A2_FWD | A2_EBAD | A2_CWD)   # VSPE = 1, EBAD = 0: allocation, not modelled
            if nia in (NIA_PREPARE, NIA_DISCARD):
                inert |= A2_NENQ                    # acted on by _prepare_oh
        task.not_last = bool(a2 and a2 & inert & A2_NL)
        task.no_enqueue = bool(a2 and a2 & inert & A2_NENQ)
        a2 = a2 and a2 & ~inert
        if a2:                                      # EBD, EBAD, FWD, NL, CWD, NENQ (RM Table 5-24)
            raise ModelError(f"{task!r} handed to BMI with ICAD A2 operational bits {a2:#04x} "
                             "(their effect is not modelled here)")
        if nia == NIA_RELEASE and task.not_last:
            self._continuous(task, port)
        elif nia == NIA_DISCARD and port.kind == "rx":
            self._prepare(task, port, discard=True)
        elif nia == NIA_DISCARD and port.kind == "oh" and getattr(task, "oh_fd", None) is not None:
            self._prepare_oh(task, port, discard=True)
        elif nia in (NIA_RELEASE, NIA_DISCARD):
            if port.kind == "rx":                   # (a buffer BMI allocated for the frame is not
                self.stats["rx_released"] += 1      # returned to its pool by release: board, r3)
            self._retire(task, port)
        elif nia == NIA_PREPARE and port.kind == "rx":
            self._prepare(task, port)
        elif nia == NIA_PREPARE and port.kind == "oh" and getattr(task, "oh_fd", None) is not None:
            self._prepare_oh(task, port)
        elif nia in (NIA_FETCH, NIA_FETCH_ALL) and port.kind == "oh" and getattr(task, "oh_fd", None) is not None:
            self._fetch(task, port, nia == NIA_FETCH_ALL)
        elif nia == NIA_RETURN and port.kind == "rx":       # board, session 8 (r6): ends the frame; a buffer
            buffer = getattr(task, "fd_buffer", None)       # BMI allocated for it goes back to its pool
            if buffer is None:                              # (7.13: without one BMI most likely releases
                raise ModelError(f"{task!r}: 0x5000e0 on a frame without an allocated buffer")   # whatever the FD holds)
            self.pool(buffer[0]).append(buffer[1])
            self.bman_log.append(("return", *buffer))
            self.stats["rx_returned"] += 1
            self.stats["rx_released"] += 1
            self._retire(task, port)
        elif nia in (NIA_ENQUEUE, NIA_ENQUEUE_ORR) and port.kind in ("rx", "oh"):
            self._enqueue(task, port, nia)
        elif nia == NIA_TX and port.kind == "tx":
            self._transmit(task, port)
        elif nia == NIA_TX_STOP and port.kind == "tx":
            port.stopped = True
            self._retire(task, port)
        else:
            raise ModelError(f"{task!r}: NIA {nia:#x} is not modelled for a {port.kind} port")

    def _continuous(self, task, port):
        """Release stage with ICAD[NL] = 1: nothing is released, FMBM_RCMNE (Rx) / FMBM_OCMNE (O/H) names the
        next stage (RM 5.5.5.3.4, Table 5-87; board 2026-12-12: keeps IC and TNUM and invokes FMBM_RCMNE)."""
        task.not_last = False
        after = port.regs.get(0x07C, 0) & 0xFFFFFF
        if not after or after & 0x7F0000:
            raise ModelError(f"{task!r}: continuous mode with FMBM_xCMNE {after:#x} (only a controller action is modelled)")
        self.stats["continuous"] = self.stats.get("continuous", 0) + 1
        task.continuation = after & 0x3FFF
        self.ready.append(task)

    def _retire(self, task, port):
        for address in [a for a, owner in self.buffer_owner.items() if owner == task.tnum]:
            self._free_buffer(address)
        if task.sm_held:
            raise ModelError(f"{task!r} ended holding a semaphore")
        port.tasks.discard(task.tnum)
        del self.tasks[task.tnum]
        self.free_tnums.append(task.tnum)
        if port.orr_waiting:
            self._orr_release(port)
        if port.kind == "oh" and port.regs.get(OH_FDNE) == NIA_DEQUEUE:
            self._serve_oh(port)

    def _transmit(self, task, port):
        """ASSUMED (NXP-code evidence): frame = chain from the frame base, length at IC+8."""
        window = task.windows[28]
        if window is None:
            raise ModelError(f"{task!r} transmits without a frame base")
        length = self.muram.r32(task.ic_address + 0x08)
        if self.muram.r32(task.ic_address + 0x0C):
            raise ModelError("transmit command word at IC+0x0c is not zero (other values are untested on hardware)")
        data, address = b"", window.base & ~0xFF
        while len(data) < length:
            if self.buffer_owner.get(address) != task.tnum:
                raise ModelError(f"{task!r}: transmit chain reaches buffer {address:#x} it does not own")
            data += self.muram.read(address, 0x100)
            following = self.links.get(address, address)
            if following == address and len(data) < length:
                raise ModelError(f"{task!r}: transmit chain ends after {len(data)} of {length} bytes")
            address = following
        if not 14 <= length <= 9600:
            raise ModelError(f"{task!r}: transmit length {length}")
        port.wire.append(data[:length])
        self._count_mac_tx(port.id, data[:length])
        self.stats["tx_sent"] += 1
        self._retire(task, port)
        if port.held:                                # its FIFO is full: no next task until it drains
            port.waiting = True
        elif port.enabled and not port.stopped:      # BMI asks the controller for the next frame
            fresh = self._new_task(port)
            if fresh is None:
                raise ModelError("no TNUM or buffer for the next transmit task")
            self.ready.append(fresh)

    # ---- QMan and normal-mode transmit -------------------------------------------------------
    # Board (CAGE; ZC probe sets v3 tq, r3 prx/pqx; SURF 5.1): the enqueue takes the
    # frame descriptor from IC 0x00..0x0f and the FQID from task.set_fqid; afterwards the flow goes
    # on at the port's FMQM_PnEN (0x5000c0 on a receive port: the task ends; a controller action on an
    # offline port: the same task continues there, tq).  A rejected enqueue (FQID 0, a queue never
    # initialised, tail drop) returns the frame's buffer to its pool (prx, pqx: receive port; on an
    # offline port GUESS: the same).  Order restoration (0xd40000 with FMBM_RFCA OR) holds a task
    # until the tasks the port dispatched before it have passed (ended, or enqueued).
    def fq_init(self, fqid, channel, threshold=1 << 18, context_a=0, context_b=0):
        """The host's Init FQ (scheduled): `channel` 0x800 + sub-portal for an FMan port (other channels are
        the host's), tail drop at `threshold` bytes, the FQD's 64-bit context A and 32-bit context B."""
        self.qman[fqid] = {"channel": channel, "frames": deque(), "bytes": 0, "threshold": threshold,
                           "context_a": context_a, "context_b": context_b}

    def host_enqueue(self, fqid, fd):
        """The host enqueues frame descriptor `fd` (four words) on an initialised FQ; FMan ports serving its
        channel take it.  Returns False on rejection (no such FQ, tail drop)."""
        fq = self.qman.get(fqid)
        length = fd[2] & 0xFFFFF
        if fq is None or fq["bytes"] + length > fq["threshold"]:
            return False
        fq["frames"].append(tuple(w & 0xFFFFFFFF for w in fd))
        fq["bytes"] += length
        self._serve_queue(fq)
        return True

    def host_dequeue(self, fqid):
        """The host dequeues the oldest frame descriptor of an FQ, or None."""
        fq = self.qman.get(fqid)
        if not fq or not fq["frames"]:
            return None
        fd = fq["frames"].popleft()
        fq["bytes"] -= fd[2] & 0xFFFFF
        return fd

    def _serve_queue(self, fq):
        for port in self.ports.values():
            if self._serves(port, fq):
                self._serve_port(port)
            elif self._serves_oh(port, fq):
                self._serve_oh(port)

    # ---- normal-mode offline port: QMI dequeue, BMI fetch (RM 5.5.5.7, 5.5.5.8, 5.4.3.1) ------------------
    # Not board-checked.  An offline port whose FMBM_OFDNE is QMI dequeue (0x580000) is served from the FQs of
    # its channel (0x800 + FMQM_PnDC sub-portal, as a transmit port), one frame per task, up to the port's task
    # budget (FMBM_PP MXT + 1; FMD's host-command port has one).  Per frame: IC+0x00 = the FD; ICAD from
    # FMBM_OFQID (B0, FQID) and FMBM_OPP (A2 = bits 0-7, A0 = PNUM bits 24-31 as in the register figure;
    # RM Table 5-32 says bits 8-15, which are reserved there) with the FQD context A overrides (A0V, A1V, A2V with OVOM,
    # B0V with context B's B0 and A2's VSPE); the enqueue FQID is context B's with OVFQ, else FMBM_OFQID (the
    # same for a host-command port, RM Figure 5-175, as FD[FCO] is refused); IC+0x18 = FMBM_OCCB, IC+0x1c =
    # KS 0 + HPNIA FMBM_OFPNE, Parse Result defaults from FMBM_OPRAI; then FMQM_PnDN (fetch).  ASSUMED: FQs of
    # one channel are served in the order they were initialised (no work-queue priorities).
    def _serves_oh(self, port, fq):
        regs = port.regs
        return (port.kind == "oh" and port.enabled and regs.get(OH_FDNE) == NIA_DEQUEUE
                and regs.get(QMI_PNC, 0) & 0x80000000 and fq["channel"] >> 4 == 0x80 and (regs.get(QMI_PNDC, 0) >> 20) & 0xF == fq["channel"] & 0xF)

    def _serve_oh(self, port):
        if not port.enabled or port.regs.get(OH_FDNE) != NIA_DEQUEUE:
            return
        pp = self.common.get(0x104 + (port.id - 1) * 4, 0)
        budget = ((pp >> 24) & 0x3F) + 1
        while len(port.tasks) < budget:
            fq = next((q for q in self.qman.values() if q["frames"] and self._serves_oh(port, q)), None)
            if fq is None:
                return
            task = self._new_task(port)
            if task is None:
                return                                   # a TNUM or buffer frees up later: _retire serves again
            fd = fq["frames"].popleft()
            fq["bytes"] -= fd[2] & 0xFFFFF
            self._oh_dequeued(task, port, fd, fq)
            self.stats["oh_dequeued"] = self.stats.get("oh_dequeued", 0) + 1
            after = port.regs.get(QMI_PNDN, 0) & 0xFFFFFF
            self._nia(task, after)

    def _oh_dequeued(self, task, port, fd, fq):
        ic, regs = task.ic_address, port.regs
        context_a, context_b = fq["context_a"], fq["context_b"]
        a_hi, a2_ctx = context_a >> 32 & 0xFFFFFFFF, context_a >> 24 & 0xFF
        ovfq, icmd, a1v, a2v, a0v, b0v, ovom = ((a_hi >> (31 - n)) & 1 for n in range(7))
        command = fd[3]
        if not icmd and command & 0xC0000000:
            raise ModelError(f"{task!r}: offline FD command bits {command & 0xC0000000:#x} (bit 0 / RPD) are not modelled")
        # board 2026-12-12: icmd=1 ignores command execution but leaves fd[3] verbatim in IC+0x0C
        for n, word in enumerate((fd[0], fd[1], fd[2], command)):
            self.muram.w32(ic + 4 * n, word)
        ofqid, opp = regs.get(OH_FQID, 0), regs.get(OH_PP, 0)
        b0, a2, a0, a1 = ofqid >> 24, opp >> 24, opp & 0xFF, 0
        if a2v:
            ops = a2_ctx & 0xFE
            a2 = (ops if ovom else (a2 & 0xFE) | ops) | (a2 & 1)
        if a0v:
            a0 = a_hi >> 16 & 0xFF
        if a1v:
            a1 = a_hi & 0xFFFF
        if b0v:
            b0, a2 = context_b >> 24, (a2 & 0xFE) | (a2_ctx & 1)
        fqid = context_b & 0xFFFFFF if ovfq else ofqid & 0xFFFFFF
        self.muram.w32(ic + 0x10, b0 << 24 | fqid)
        self.muram.w32(ic + 0x14, a2 << 24 | a0 << 16 | a1)
        self.muram.w32(ic + 0x18, regs.get(OH_CCB, 0))
        self.muram.w32(ic + 0x1C, regs.get(OH_FPNE, 0) & 0xFFFFFF)
        for n in range(8):
            default = (port.id & 0x3F) << 24 if n == 0 else 0xFFFFFFFF if n >= 4 else 0
            self.muram.w32(ic + 0x20 + 4 * n, regs.get(OH_PRAI + 4 * n, default))
        task.fqid = fqid
        task.spid_default = (a2 & 1) << 8 | b0 & 0x3F
        task.oh_fd = fd
        task.seq, port.seq = port.seq, port.seq + 1      # ASSUMED: order restoration in dequeue order

    def _fetch(self, task, port, whole):
        """BMI frame fetch (RM 5.5.5.7.3): the frame header (up to 256 bytes) or the whole frame from the
        external buffer into internal buffers, r28's window at its first byte; with ICAD EBD and the whole
        frame, the external buffer goes back to its pool.  Then FMBM_OFNE.  Single-buffer FDs only."""
        fd = task.oh_fd
        fmt, offset, length = fd[2] >> 29, (fd[2] >> 20) & 0x1FF, fd[2] & 0xFFFFF
        bpid, address = (fd[0] >> 16) & 0xFF, (fd[0] & 0xFF) << 32 | fd[1]
        if fmt != 0:
            raise ModelError(f"{task!r}: offline fetch of FD format {fmt} (only a single buffer is modelled)")
        if port.regs.get(OH_IM, 0):
            raise ModelError(f"{task!r}: FMBM_OIM {port.regs.get(OH_IM, 0):#x} (internal margin not modelled)")
        if not length:
            raise ModelError(f"{task!r}: offline fetch of a zero-length frame")
        data = self.cpu.external.dma_read(address + offset, length if whole else min(length, 0x100))
        buffers = []
        for n in range(0, len(data), 0x100):
            buffer = self._alloc_buffer(task.tnum)
            if buffer is None:
                raise ModelError(f"{task!r}: out of internal buffers fetching a {len(data)}-byte frame")
            self.muram.write(buffer, data[n:n + 0x100])
            if buffers:
                self.links[buffers[-1]] = buffer
            buffers.append(buffer)
        task.windows[28] = Window(self.muram, buffers[0])
        task.frame_buffers = buffers
        task.fetched = len(data)
        if whole and self.muram.read(task.ic_address + 0x14, 1)[0] & 0x80:      # EBD (RM Table 5-24)
            self.pool(bpid).append(address)
            self.bman_log.append(("fetched", bpid, address))
            task.ebd_done = True
        self.stats["oh_fetched"] = self.stats.get("oh_fetched", 0) + 1
        self._nia(task, port.regs.get(OH_FNE, 0) & 0xFFFFFF)

    def _enqueue(self, task, port, nia):
        # The QMI enqueues the FD in the IC. On a receive port that FD names BPID 255 until a prepare to
        # enqueue (board, r3); a controller may also build the FD itself (v210's IP fragmentation does,
        # in a buffer it acquired). ASSUMED: QMI does not check where the buffer came from.
        if port.kind == "rx" and getattr(task, "fd_buffer", None) is None and self.muram.r32(task.ic_address) >> 16 & 0xFF == 0xFF:
            raise ModelError(f"{task!r}: enqueue of a received frame without a buffer (no prepare to enqueue)")
        if nia == NIA_ENQUEUE_ORR:
            fca = {"rx": 0x024, "oh": 0x018}.get(port.kind)          # FMBM_RFCA / FMBM_OFCA (FMD sets OR on O/H ports)
            if fca is None or not port.regs.get(fca, 0) & RX_FCA_ORDER:
                raise ModelError(f"{task!r}: order-restoring enqueue without FMBM_RFCA/OFCA OR on its port")
            if self._orr_blocked(task, port):
                self.stats["orr_held"] += 1
                port.orr_waiting.append(task)
                return
        self._enqueue_now(task, port)

    def _orr_blocked(self, task, port):
        return any(self.tasks[t].seq < task.seq and not getattr(self.tasks[t], "passed", False)
                   for t in port.tasks if t != task.tnum and t in self.tasks)

    def _orr_release(self, port):
        port.orr_waiting.sort(key=lambda t: t.seq)
        while port.orr_waiting and not self._orr_blocked(port.orr_waiting[0], port):
            self._enqueue_now(port.orr_waiting.pop(0), port)

    def _enqueue_now(self, task, port):
        ic = task.ic_address
        fd = tuple(self.muram.r32(ic + 4 * n) for n in range(4))
        bpid, address, length = (fd[0] >> 16) & 0xFF, (fd[0] & 0xFF) << 32 | fd[1], fd[2] & 0xFFFFF
        if address & 0xF:
            raise ModelError(f"{task!r}: frame descriptor address {address:#x} is not 16-byte aligned")
        if not task.fqid:
            raise ModelError(f"{task!r}: enqueue to FQID 0 (illegal, RM 5.5.6.11)")
        fq = self.qman.get(task.fqid)
        task.passed = True
        if fq is None or fq["bytes"] + length > fq["threshold"]:
            self.pool(bpid).append(address)
            self.bman_log.append(("rejected", bpid, address))
            self.stats["qm_rejected"] += 1
        else:
            fq["frames"].append(fd)
            fq["bytes"] += length
            self.stats["qm_enqueued"] += 1
        after = port.regs.get(QMI_PNEN, 0)
        if after == NIA_RELEASE and getattr(task, "not_last", False):
            self._continuous(task, port)
        elif after == NIA_RELEASE and port.kind == "rx":
            self.stats["rx_released"] += 1
            self._retire(task, port)
        elif after and not after & 0x7F0000 and port.kind == "oh":
            task.continuation = after & 0x3FFF
            self.ready.append(task)
        elif after == NIA_RELEASE and port.kind == "oh":     # FMD's offline and host-command ports
            self._retire(task, port)
        else:
            raise ModelError(f"{task!r}: FMQM_PnEN {after:#x} is not modelled for a {port.kind} port")
        if fq is not None:
            self._serve_queue(fq)
        if port.orr_waiting:
            self._orr_release(port)

    def _serves(self, port, fq):
        regs = port.regs
        return (port.kind == "tx" and port.enabled and not regs.get(0, 0) & IM and regs.get(0x18) == NIA_DEQUEUE
                and regs.get(QMI_PNC, 0) & 0x80000000 and fq["channel"] >> 4 == 0x80
                and (regs.get(QMI_PNDC, 0) >> 20) & 0xF == fq["channel"] & 0xF)

    def _serve_port(self, port):
        """A normal-mode transmit port with link sends what its queues hold: BMI fetches each frame
        (FMQM_PnDN 0x500274), and with FMBM_TFNE EBD returns its buffer to the descriptor's pool."""
        if port.held:
            return
        for fq in self.qman.values():
            if not self._serves(port, fq):
                continue
            if port.regs.get(QMI_PNDN) != NIA_TX_RELEASE:
                raise ModelError(f"port {port.id:#x}: FMQM_PnDN {port.regs.get(QMI_PNDN, 0):#x} (only 0x500274 modelled)")
            while fq["frames"]:
                fd = fq["frames"].popleft()
                bpid, address = (fd[0] >> 16) & 0xFF, (fd[0] & 0xFF) << 32 | fd[1]
                offset, length = (fd[2] >> 20) & 0x1FF, fd[2] & 0xFFFFF
                fq["bytes"] -= length
                if not 14 <= length <= 9604:
                    raise ModelError(f"port {port.id:#x}: transmit length {length}")
                buffers = [(bpid, address)]
                if fd[2] >> 29 == 4:
                    frame = self._sg_gather(port, address + offset, length, buffers)
                elif fd[2] >> 29 == 0:
                    frame = self.cpu.external.dma_read(address + offset, length)
                else:
                    raise ModelError(f"frame descriptor format {fd[2] >> 29} (single buffer and S/G modelled)")
                if fd[3]:
                    frame = self._tx_command(port, fd[3], address, frame)
                port.wire.append(bytes(frame))
                self._count_mac_tx(port.id, frame)
                self.stats["tx_sent"] += 1
                self.stats["tx_fd"] += 1
                if port.regs.get(0x070, 0) & 0x80000000:
                    for b, a in buffers:
                        self.pool(b).append(a)
                        self.bman_log.append(("sent", b, a))

    def _count_mac_tx(self, pid, frame):
        mac = (pid - 0x28 + 1) if 0x28 <= pid <= 0x2F else (pid - 0x30 + 9) if 0x30 <= pid <= 0x31 else None
        if mac is not None:
            dev, _ = self.cpu.local._find(MEMAC + (mac - 1) * MEMAC_STRIDE)
            dev = getattr(dev, "device", dev)
            if dev is not None and hasattr(dev, "count_tx"):
                dev.count_tx(frame)

    def _sg_gather(self, port, table, length, buffers):
        """An S/G frame (board, probe gt1): 16-byte entries from `table` (address 64-bit, E bit 31 / F
        bit 30 / length, BPID, 13-bit offset) up to the one with F; at most 16 (board, pqx).  Each
        entry's buffer is released to its own pool (EBD), the table's to the descriptor's."""
        frame = bytearray()
        for n in range(17):
            if n == 16:
                raise ModelError(f"port {port.id:#x}: S/G table with more than 16 entries")
            entry = self.cpu.external.dma_read(table + 16 * n, 16)
            address = int.from_bytes(entry[0:8], "big")
            cfg = int.from_bytes(entry[8:12], "big")
            ebpid, eoff = entry[13], int.from_bytes(entry[14:16], "big") & 0x1FFF
            if cfg >> 31:
                raise ModelError(f"port {port.id:#x}: S/G extension entry (not supported, board pqx)")
            frame += self.cpu.external.dma_read(address + eoff, cfg & 0x3FFFFFFF)
            buffers.append((ebpid, address))
            if cfg >> 30 & 1:
                break
        if len(frame) != length:
            raise ModelError(f"port {port.id:#x}: S/G entries hold {len(frame)} bytes, the descriptor says {length}")
        return frame

    def _tx_command(self, port, cmd, address, frame):
        """FD command RPD | DTC (board, probe gt2): with FMBM_TICP 0x202 the first 32 bytes of the
        descriptor's buffer are the parse result (IC 0x20); the BMI fills the IPv4 header sum and the
        TCP/UDP sum whatever the fields held.  Only that combination is modelled."""
        if cmd != 0x50000000:
            raise ModelError(f"port {port.id:#x}: frame descriptor command word {cmd:#x} (0 or RPD|DTC modelled)")
        if port.regs.get(0x014, 0) != 0x202:
            raise ModelError(f"port {port.id:#x}: RPD with FMBM_TICP {port.regs.get(0x014, 0):#x} (0x202 modelled)")
        pr = self.cpu.external.dma_read(address, 32)
        l3r, l4r, l3, l4 = int.from_bytes(pr[4:6], "big"), pr[6], pr[0x1B], pr[0x1E]
        frame = bytearray(frame)
        if not l3r & 0xC000 or l4r not in (0x20, 0x40):
            return frame                                     # board gt2 n4: nothing changed
        if l4 >= 0xF0 or (l4 - l3) & 1:
            raise ModelError(f"port {port.id:#x}: DTC with L3 {l3} L4 {l4} (outside the RM's conditions)")
        tcp = l4r == 0x20
        if l3r & 0x8000:
            frame[l3 + 10:l3 + 12] = b"\0\0"
            frame[l3 + 10:l3 + 12] = (~_sum16(frame[l3:l4]) & 0xFFFF).to_bytes(2, "big")
            pseudo = bytes(frame[l3 + 12:l3 + 20]) + bytes([0, 6 if tcp else 17]) + (len(frame) - l4).to_bytes(2, "big")
        else:
            pseudo = bytes(frame[l3 + 8:l3 + 40]) + (len(frame) - l4).to_bytes(4, "big") + bytes([0, 0, 0, 6 if tcp else 17])
        field = l4 + (16 if tcp else 6)
        frame[field:field + 2] = b"\0\0"
        value = ~_sum16(pseudo + bytes(frame[l4:])) & 0xFFFF
        if value == 0:
            value = 0xFFFF                                   # board 2026-12-12: 0xFFFF for both UDP and TCP when ~sum16 == 0
        frame[field:field + 2] = value.to_bytes(2, "big")
        self.stats["tx_dtc"] += 1
        return frame

    # ---- external requests ---------------------------------------------------------------
    def _line_tnum(self, line):
        word = self.fpm[FPM_EXT1] if line < 4 else self.fpm[FPM_EXT2]
        return (word >> (24 - 8 * (line & 3))) & 0xFF


def _sum16(data):
    data = bytes(data) + (b"\0" if len(data) & 1 else b"")
    total = sum(int.from_bytes(data[i:i + 2], "big") for i in range(0, len(data), 2))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return total


class _Bmi:
    """BMI register space as unit 12 sees it."""

    def __init__(self, fman):
        self.fman = fman

    def read32(self, offset):
        fman = self.fman
        pid, reg = offset >> 12, offset & 0xFFF
        if pid == 0:
            if reg == R1_GATE:
                return fman.gate
            if reg in (R1_CMD, R1_HI) and fman.r1_busy:      # GUESS: how many reads see it busy (board:
                fman.r1_busy -= 1                            # a command takes 87..172 ticks)
                return fman.common.get(reg, 0) | 0x80000000
            if reg == R1_HI:
                return fman.common.get(reg, 0) & 0xFFFF | fman.r1_status << 24
            return fman.common.get(reg, 0)
        port = fman.ports.get(pid)
        if port is None:
            raise ModelError(f"BMI port {pid:#x} does not exist on this board")
        if reg == 0x380:                              # ASSUMED: a free internal buffer, bit 31 = none
            address = fman._alloc_buffer(self._current().tnum)
            return 0x80000000 if address is None else address
        if reg == 0x38C:                              # ASSUMED: next buffer of the chain
            current = port.cursor
            if current is None:
                raise ModelError(f"BMI port {pid:#x}: next-buffer read before setting the cursor")
            following = fman.links.get(current, current)
            return ((current >> 8) << 16) | (following >> 8)
        if reg == 0x004:
            return (0x80000000 if port.tasks else 0) | (pid << 16)
        return port.regs.get(reg, 0)

    def write32(self, offset, value):
        fman = self.fman
        pid, reg = offset >> 12, offset & 0xFFF
        if pid == 0:
            if reg in (R1_GATE, R1_CMD, R1_HI, R1_LO) and fman.index is not None:
                self._r1(reg, value)
                return
            fman.common[reg] = value
            return
        port = fman.ports.get(pid)
        if port is None:
            raise ModelError(f"BMI port {pid:#x} does not exist on this board")
        if reg == 0x388:                              # ASSUMED: link buffer A -> B (A == B ends the chain)
            first, second = (value >> 16) << 8, (value & 0xFFFF) << 8
            tnum = self._current().tnum
            for address in (first, second):
                # A MURAM unit outside BMI's internal-buffer pool belongs to no task: NXP v106's IP reassembly links
                # the IC buffer to a unit of FMD's reassembly buffer pool and unlinks it again before the task ends
                # (board 2026-11-23: frames reassembled).  ASSUMED: BMI follows such a link like any other.
                if fman.buffer_owner.get(address) != tnum and not fman._foreign_unit(address):
                    raise ModelError(f"link of buffer {address:#x} the task does not own")
            if first == second:
                fman.links.pop(first, None)
            else:
                fman.links[first] = second
        elif reg == 0x38C:
            if value & 0xFF or value >> 8 not in fman.buffer_owner:
                raise ModelError(f"next-buffer cursor {value:#x} is not an internal buffer (a margin top byte hangs the board)")
            port.cursor = value >> 8
        elif reg == 0:
            raise ModelError("the controller must not write a port's configuration register")
        else:
            port.regs[reg] = value

    def _current(self):
        if self.fman.current is None:
            raise ModelError("BMI access outside a stage")
        return self.fman.current

    def _r1(self, reg, value):
        """The controllers' BMan command registers behind the gate (board, ZC v7/v8 and SURF 1.1: gate taken by
        writing (controller + 1) << 28 and reading it back, released by writing 0; release =
        address high, address low, then 2 << 24 | BPID << 16; acquire = 1 << 24 | BPID << 16,
        then the address with the status in bits 25..24 of the high word, 2 = a buffer, 1 = none)."""
        fman = self.fman
        mine = (fman.index + 1) << 28
        if reg == R1_GATE:
            if value == 0:
                if fman.gate not in (0, mine):
                    raise ModelError(f"controller {fman.index} opened the BMI gate that {fman.gate:#x} holds")
                fman.gate = 0
            elif value != mine:
                raise ModelError(f"controller {fman.index} wrote {value:#x} to the BMI gate")
            elif fman.gate == 0:
                fman.gate = mine
            elif fman.gate != mine:
                fman.stats["gate_denied"] += 1
            return
        if fman.gate != mine:
            raise ModelError(f"controller {fman.index} wrote BMan register {reg:#x} without holding the BMI gate")
        if reg != R1_CMD:
            fman.common[reg] = value
            return
        verb, bpid = value >> 24, (value >> 16) & 0xFF
        if value & 0xFFFF or fman.r1_busy:
            raise ModelError(f"BMan command {value:#x} (or one still busy)")
        fman.common[R1_CMD] = value
        if verb == 2:
            address = (fman.common.get(R1_HI, 0) & 0xFFFF) << 32 | fman.common.get(R1_LO, 0)
            if address & 0xF or address == 0:
                raise ModelError(f"release of buffer {address:#x}: not 16-byte aligned")
            fman.pool(bpid).append(address)             # (BMan does not detect a double release: board)
            fman.bman_log.append(("release", bpid, address))
            fman.stats["r1_release"] += 1
        elif verb == 1:
            address = fman._pool_take(bpid)
            fman.r1_status = 1 if address is None else 2
            if address is None:
                fman.stats["r1_empty"] += 1
            else:
                fman.common[R1_HI], fman.common[R1_LO] = address >> 32, address & 0xFFFFFFFF
                fman.bman_log.append(("acquire", bpid, address))
                fman.stats["r1_acquire"] += 1
        else:
            raise ModelError(f"BMan command {value:#x} is not release or acquire")
        fman.r1_busy = 1


class _Registers:
    """Plain host-written registers (the storage profiles)."""

    def __init__(self):
        self.regs = {}

    def read32(self, offset):
        return self.regs.get(offset, 0)

    def write32(self, offset, value):
        self.regs[offset] = value


class _Fpm:
    def __init__(self, fman):
        self.fman = fman

    def read32(self, offset):
        fman = self.fman
        if FPM_FCEV <= offset < FPM_FCEV + 16:
            return fman.fcev[(offset - FPM_FCEV) >> 2]
        if FPM_CEE <= offset < FPM_CEE + 16:
            return fman.cee[(offset - FPM_CEE) >> 2]
        if offset == FPM_TSP:
            return fman.clock & 0xFFFFFFFF
        return fman.fpm.get(offset, 0)

    def write32(self, offset, value):
        fman = self.fman
        if FPM_FCEV <= offset < FPM_FCEV + 16:        # the controller raises events
            fman.fcev[(offset - FPM_FCEV) >> 2] |= value
        elif offset == FPM_EXTC:                      # raise (bits 31..24) or clear (bits 23..16) lines
            fman._extc_write(value)
        elif offset in (FPM_TIMER0, FPM_TIMER1):
            fman._timer_write(offset, value)
        else:
            fman.fpm[offset] = value
