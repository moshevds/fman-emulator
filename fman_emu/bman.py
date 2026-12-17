"""Behavioural model of the LS1046A Buffer Manager (BMan) as the CPU and the FMan see it.

64 buffer pools of 48-bit addresses, the CCSR registers a host uses to bring BMan up,
and the CPU software portals (cache-enabled area CE, cache-inhibited area CI) with the
release command ring (RCR) in valid-bit mode and the management command / response
registers (CR, RR0/RR1).  The FMan side (the controllers' command window in the BMI and
the BMI's own allocations and releases) calls `take` and `give`.

Register offsets and the portal layout follow the DPAA reference manual (BMan chapter)
and Linux drivers/soc/fsl/qbman/bman.c.  Values measured on the board are marked
"board" with their source (mono-switch-firmware docs/dpaa-zero-copy.md section 7, "ZC";
the probe runner's fman.py, which the board ran).  Behaviour no source gives is marked
ASSUMED.  Registers the model does not know raise BmanError: on the board they would
answer, but the emulator cannot say what.

Byte order: CCSR and portal CI registers are big-endian 32-bit words (`read32` /
`write32` take and give the register value).  The CE area is memory the CPU writes
byte-wise (`ce_read` / `ce_write` with bytes); BMan reacts to the verb byte, which a
correct producer writes last.
"""
import random
from collections import deque

from .bus import EmuError

POOLS = 64
IP_REV_1 = 0x0A020201                 # board: BMAN_IP_REV_1 (fman.py bman_init requires it)
FBPR_RECORD = 64                      # bytes per free-buffer proxy record (DPAA RM)
BUFFERS_PER_RECORD = 8                # board (2026-12-12): 8 buffers per 64-byte FBPR record
STOCKPILE = 48                        # board (2026-12-12): 64->2, 80->4, 144->12 FBPR records used (48 on-chip)

# CCSR offsets (DPAA RM BMan memory map; the ones fman.py and the loaders use)
POOL_SWDET, POOL_HWDET, POOL_SWDXT, POOL_HWDXT, POOL_CONTENT = 0x000, 0x100, 0x200, 0x300, 0x600
FBPR_FPC, STATE_IDLE, ECSR, ECIR, IP_REV_1_OFF, IP_REV_2_OFF = 0x800, 0x960, 0xA00, 0xA04, 0xBF8, 0xBFC
FBPR_BARE, FBPR_BAR, FBPR_AR, SRCIDR, LIODNR, ICIDR = 0xC00, 0xC04, 0xC10, 0xD04, 0xD08, 0xD08
ERR_ISR, ERR_IER, ERR_ISDR, ERR_IIR = 0xE00, 0xE04, 0xE08, 0xE0C

# Software portal layout (Linux bman.c)
CE_CR, CE_RR0, CE_RR1, CE_RCR = 0x0000, 0x0100, 0x0140, 0x1000
CI_RCR_PI, CI_RCR_CI, CI_RCR_ITR, CI_CFG, CI_SCN0, CI_SCN1 = 0x3000, 0x3100, 0x3200, 0x3300, 0x3400, 0x3440
CI_ISR, CI_IER, CI_ISDR, CI_IIR = 0x3E00, 0x3E40, 0x3E80, 0x3EC0
RCR_SIZE = 8
VERB_RELEASE, VERB_ACQUIRE, VBIT = 0x20, 0x10, 0x80
PORTAL_CE_SIZE, PORTAL_CI_SIZE, PORTAL_STRIDE, PORTALS = 0x4000, 0x4000, 0x10000, 10   # LS1046A DT


class BmanError(EmuError):
    """A BMan access the model has no behaviour for."""


class Bman:
    """BMan state shared by the CPU portals and the FMan.

    `seed` (not None) makes `take` return a random buffer of the pool instead of the most
    recently released one: which buffer BMan hands out is not specified."""

    def __init__(self, seed=None):
        self.pools = [[] for _ in range(POOLS)]
        # (source, verb, bpid, address) of the portals' releases and acquires ("release", "acquire",
        # "empty"), the latest ones.  hw.Fman works on `pools` directly and keeps its own bman_log.
        self.log = deque(maxlen=65536)
        self.rng = random.Random(seed) if seed is not None else None
        self.fbpr = None                      # (base, size) once FBPR_AR is programmed
        self.regs = {FBPR_BARE: 0, FBPR_BAR: 0, FBPR_AR: 0, ICIDR: 0, ERR_ISR: 0, ERR_IER: 0, ERR_ISDR: 0,
                     ERR_IIR: 0, ECSR: 0, ECIR: 0, SRCIDR: 0}
        for n in range(POOLS):
            for base in (POOL_SWDET, POOL_HWDET, POOL_SWDXT, POOL_HWDXT):
                self.regs[base + 4 * n] = 0
        self.portals = [Portal(self, n) for n in range(PORTALS)]

    # ---- pools ---------------------------------------------------------------------------
    def give(self, bpid, address, source="fman"):
        """Release one buffer.  BMan does not detect a double release (board, ZC)."""
        self._check(bpid, address)
        self.pools[bpid].append(address)
        self.log.append((source, "release", bpid, address))

    def take(self, bpid, source="fman"):
        """Acquire one buffer, or None when the pool is empty."""
        if not 0 <= bpid < POOLS:
            raise BmanError(f"BPID {bpid} out of range")
        pool = self.pools[bpid]
        if not pool:
            self.log.append((source, "empty", bpid, None))
            return None
        address = pool.pop(self.rng.randrange(len(pool)) if self.rng else -1)
        self.log.append((source, "acquire", bpid, address))
        return address

    def _check(self, bpid, address):
        if not 0 <= bpid < POOLS:
            raise BmanError(f"BPID {bpid} out of range")
        if not 0 <= address < 1 << 48:
            raise BmanError(f"buffer address {address:#x} is not 48-bit")

    def free_records(self):
        if self.fbpr is None:
            return 0
        used = sum((max(0, len(p) - STOCKPILE) + BUFFERS_PER_RECORD - 1) // BUFFERS_PER_RECORD for p in self.pools)
        return self.fbpr[1] // FBPR_RECORD - 1 - used        # board: 64 KiB fresh -> 1023 (ZC 7.3 p1)

    # ---- CCSR -----------------------------------------------------------------------------
    def read32(self, offset):
        if POOL_CONTENT <= offset < POOL_CONTENT + 4 * POOLS:
            return len(self.pools[(offset - POOL_CONTENT) >> 2])
        if offset == FBPR_FPC:
            return self.free_records()
        if offset == STATE_IDLE:
            return 3 if self.fbpr is not None else 0        # board: 3 once initialised and idle; ASSUMED before
        if offset == IP_REV_1_OFF:
            return IP_REV_1
        if offset == IP_REV_2_OFF:
            return 0                                         # ASSUMED
        if offset in self.regs:
            return self.regs[offset]
        raise BmanError(f"BMan CCSR read of {offset:#x}: not modelled")

    def write32(self, offset, value):
        if offset in (FBPR_BARE, FBPR_BAR, FBPR_AR):
            if self.fbpr is not None:                        # board: write-once per SoC reset (fman.py)
                return
            self.regs[offset] = value & (0xFF if offset == FBPR_BARE else 0xFFFFFFFF)
            if offset == FBPR_AR and value:
                size = 2 << (value & 0x3F)                   # AR = log2(size) - 1 (ZC 6)
                base = self.regs[FBPR_BARE] << 32 | self.regs[FBPR_BAR]
                if base % size:
                    raise BmanError(f"FBPR base {base:#x} is not aligned to its size {size:#x}")
                self.fbpr = (base, size)
            return
        if offset == ERR_ISR:                                # write 1 to clear
            self.regs[ERR_ISR] &= ~value
            return
        if offset in self.regs:
            self.regs[offset] = value & 0xFFFFFFFF
            return
        raise BmanError(f"BMan CCSR write of {offset:#x}: not modelled")


class Portal:
    """One CPU software portal.  RCR in valid-bit mode (CFG RPM 2); management commands
    through CR with the response in RR0/RR1 alternately (Linux bman.c bm_mc_*)."""

    def __init__(self, bman, index):
        self.bman, self.index = bman, index
        self.ce = bytearray(PORTAL_CE_SIZE)
        self.cfg = 0
        # Next RCR entry BMan consumes and the valid bit it expects there.  After reset RCR_PI_CINH
        # reads 8 (wrap bit 1 -> valid bit 0x80, board 2026-12-12 on untouched Portal 4).
        self.rcr_ci, self.rcr_vb = 0, VBIT
        self.mc_vb, self.rr = VBIT, 1          # BMan's view, matching Linux: CR verb 0 -> RR1, vbit 0x80 first
        self.regs = {CI_RCR_ITR: 0, CI_SCN0: 0, CI_SCN1: 0, CI_ISR: 0, CI_IER: 0, CI_ISDR: 0, CI_IIR: 0}

    # CI area: 32-bit big-endian registers
    def ci_read32(self, offset):
        if offset in (CI_RCR_PI, CI_RCR_CI):
            # index | wrap bit (8 while the expected valid bit is set), the encoding Linux and the
            # runner use.  BMan consumes at once here, so the producer index it saw equals CI.
            return self.rcr_ci | (8 if self.rcr_vb == VBIT else 0)
        if offset == CI_CFG:
            return self.cfg
        if offset in self.regs:
            return self.regs[offset]
        raise BmanError(f"BMan portal {self.index} CI read of {offset:#x}: not modelled")

    def ci_write32(self, offset, value):
        if offset == CI_CFG:
            if value & 3 not in (0, 2):
                raise BmanError(f"BMan portal {self.index}: RCR production mode {value & 3} (modes 0/2 modelled)")
            self.cfg = value
            if value & 3 == 2 and self.bman.fbpr is not None:  # board 2026-12-12: enabling valid-bit mode consumes pending RCR entries
                self._consume()
            return
        if offset == CI_ISR:
            self.regs[CI_ISR] &= ~value
            return
        if offset in self.regs:
            self.regs[offset] = value & 0xFFFFFFFF
            return
        raise BmanError(f"BMan portal {self.index} CI write of {offset:#x}: not modelled")

    # CE area: memory written byte-wise
    def ce_read(self, offset, n):
        if offset + n > PORTAL_CE_SIZE:
            raise BmanError(f"BMan portal {self.index} CE access at {offset:#x} outside the area")
        return bytes(self.ce[offset:offset + n])

    def ce_write(self, offset, data):
        if offset + len(data) > PORTAL_CE_SIZE:
            raise BmanError(f"BMan portal {self.index} CE access at {offset:#x} outside the area")
        self.ce[offset:offset + len(data)] = data
        if offset <= CE_CR < offset + len(data):
            self._command()
        for n in range(RCR_SIZE):
            entry = CE_RCR + 64 * n
            if offset <= entry < offset + len(data):
                self._consume()

    def _command(self):
        verb = self.ce[CE_CR]
        if not verb or verb & VBIT != self.mc_vb:
            return                              # not (yet) a new command
        command, bpid = verb & 0x70, self.ce[CE_CR + 1]
        rr = CE_RR1 if self.rr else CE_RR0
        if command != VERB_ACQUIRE:
            raise BmanError(f"BMan portal {self.index}: management command verb {verb:#04x} (acquire modelled)")
        count = verb & 0x0F
        if not 1 <= count <= 8:
            raise BmanError(f"BMan portal {self.index}: acquire of {count} buffers")
        if not 0 <= bpid < POOLS:
            raise BmanError(f"BPID {bpid} out of range")
        if len(self.bman.pools[bpid]) < count:  # board (2026-12-12): all or nothing (verb 0x90, pool untouched)
            self.bman.log.append((f"portal{self.index}", "empty", bpid, None))
            got = []
        else:
            got = [self.bman.take(bpid, source=f"portal{self.index}") for _ in range(count)]
        response = bytearray(64)
        for n, address in enumerate(got):
            response[8 * n + 2:8 * n + 8] = address.to_bytes(6, "big")
        # verb last: the command's valid bit | acquire | buffers acquired (board: 0x11, 0x91, ... 0x90)
        response[0] = (verb & VBIT) | VERB_ACQUIRE | len(got)
        response[1] = bpid
        self.ce[rr:rr + 64] = response
        self.rr ^= 1
        self.mc_vb ^= VBIT

    def _consume(self):
        if self.cfg & 3 != 2:
            return                              # ASSUMED: nothing is consumed before valid-bit mode is set
        if self.bman.fbpr is None:
            raise BmanError(f"BMan portal {self.index}: release before FBPR is programmed (BMan not initialised)")
        while True:
            entry = CE_RCR + 64 * self.rcr_ci
            verb = self.ce[entry]
            if not verb or verb & VBIT != self.rcr_vb:
                return
            if verb & 0x70 != VERB_RELEASE:
                raise BmanError(f"BMan portal {self.index}: RCR verb {verb:#04x}")
            raw_count = verb & 0x0F
            if raw_count > 8:
                raise BmanError(f"BMan portal {self.index}: RCR release of {raw_count} buffers")
            count, bpid = raw_count, self.ce[entry + 1]   # board 2026-12-12: raw_count=0 releases 0 buffers (advances CI)
            for n in range(count):
                address = int.from_bytes(self.ce[entry + 8 * n + 2:entry + 8 * n + 8], "big")
                self.bman.give(bpid, address, source=f"portal{self.index}")
            self.rcr_ci += 1
            if self.rcr_ci == RCR_SIZE:
                self.rcr_ci, self.rcr_vb = 0, self.rcr_vb ^ VBIT
