"""Instruction-level core of the LS1046A FMan controller RISC.

Doc references ("explainer", "confirmed-isa", ...) are files under
qe-isa-research/docs; yaml names are files under qe-isa-research/isa.
"""
import sys

from . import qe
from .bus import BusError, EmuError, ExternalBus, LocalBus, Memory, Window
from .task import (BOUNDARY, COMPLETE, HANDOFF, PARK, REDISPATCH, SM_RETRY, STEPS, WAIT, BoundaryEvent,
                   DmaRequest)

M32 = 0xFFFFFFFF
PCMASK = 0x3FFF                # 14-bit word PC ring (explainer, "Program and instruction representation")
IRAM_WORDS = 0x4000
MURAM_SIZE = 0x60000
FCA_MA, FCA_DEAS = 0x00080000, 0x00040000   # FMBM_xFCA MR bits (fman_emu.hw FCA_RESET)
SM_REGION_SHIFT = 5            # semaphore key is effective_address >> 5 (confirmed-isa, suboperation 4)


class Unimplemented(EmuError):
    """An instruction (or one of its forms) with no faithful model here."""

    def __init__(self, word, pc, mnemonic, why=""):
        self.word, self.pc, self.mnemonic, self.why = word, pc, mnemonic, why
        super().__init__(f"unimplemented {mnemonic} (word {word:#010x} at pc {pc:#06x})" + (f": {why}" if why else ""))


class Runaway(EmuError):
    pass


def sx32(v): return v - (1 << 32) if v & 0x80000000 else v
def sx11(w): return (w & 0x7FF) - 0x800 if w & 0x400 else w & 0x7FF
def rol32(v, n): return ((v << n) | (v >> (32 - n))) & M32 if n else v
def clz32(v): return 32 - v.bit_length()


def circular_mask(low, high):
    """Inclusive circular bit interval; low > high wraps through bits 31 and 0
    (confirmed-isa "C8-CF value transforms", qeisa/fman_circular_geometry.py)."""
    if low <= high:
        return (((1 << (high - low + 1)) - 1) << low) & M32
    return (((1 << (high + 1)) - 1) | (M32 ^ ((1 << low) - 1))) & M32


def _bitrev8(v):
    return int.from_bytes(bytes(int(f"{b:08b}"[::-1], 2) for b in v.to_bytes(4, "big")), "big")


# Result transforms of the D-family, selector bits 5..3 (addition-family.yaml "transforms").
TRANSFORMS = {
    "bitrev8": _bitrev8,
    "swap8": lambda v: ((v & 0x00FF00FF) << 8) | ((v >> 8) & 0x00FF00FF),
    "rol16": lambda v: rol32(v, 16),
    "lsr8": lambda v: v >> 8,
    "lsr1": lambda v: v >> 1,
    "low16": lambda v: v & 0xFFFF,
    "bswap": lambda v: int.from_bytes(v.to_bytes(4, "big"), "little"),
}
LOGIC = {
    "and": lambda l, r: l & r, "or": lambda l, r: l | r, "xor": lambda l, r: l ^ r,
    "andn": lambda l, r: l & ~r, "orn": lambda l, r: l | ~r, "xnor": lambda l, r: ~(l ^ r),
    "load": lambda l, r: r, "loadn": lambda l, r: ~r,
}


class Controller:
    """One of the four controller RISCs: registers, predicates and unit state.

    r[1..25], r[27], r[30] and r[0] are plain controller-local storage.  r[31]
    always reads zero.  r[26], r[28] and r[29] hold the scalar view of the
    current task's context windows (None when nothing is bound).  A write to r28
    moves the frame window (see `set`); writes to r26 and r29 are refused.
    """

    def __init__(self, index):
        self.id = index
        self.r = [0] * 32
        self.p = [False] * 32          # hidden predicate bank, p[n] = r31 selector n
        self.p[25] = False             # board 2026-12-12 (alu_shifts_rol_p25): p25 is 0, !p25 is 1
        self.pc = self.npc = 0
        self.comp = None               # target pending while a companion executes
        self.task = None               # task of the current or most recent stage
        self.in_stage = False          # between stage entry and its hardware boundary
        self.steps = 0                 # instructions in the current stage
        self.stage = 0                 # serial of the current stage (Cpu-wide counter)
        self.csum = self.crc = 0       # Internet-checksum and CRC-16 state, controller-local
        self.csum_armed = False
        self.csum_descending = False   # csum.setup {descending} (exact 6fe0fc06) for the next contribution
        self.unit12 = 0                # unit12.result latch
        self.arg1 = None               # unit.arg1 latch: checksum-copy destination (MURAM byte address)
        self.arg1_stage = None         # stage serial of the unit.arg1 that set it
        # Match unit (match.set_adbase/set_gmask, ccmatch.lookup = keycmp.run, keycmp.status, and the
        # 2e5f transfer that publishes the selected action descriptor in r0); see Cpu._lookup.
        self.match_base = None         # Action Descriptor Base latch; None: never set since reset
        self.match_gmask = 0xFFFFFFFF  # GMASK latch (all ones at reset and after one lookup; board 2026-12-11)
        self.match_index = 0           # entry the last lookup selected (keycmp.status)
        self.match_pending = False     # a set_adbase or lookup awaits publication by a 2e5f transfer

    def reg(self, n):
        v = self.r[n]
        if v is None:
            raise EmuError(f"r{n} used at pc {self.pc:#06x} but the task has no context bound to it")
        return v

    def set(self, n, value):
        if n == 31:                    # constructing r31 reads back as zero (explainer, "Registers")
            return
        if n in (26, 28, 29):
            self.set_window(n, value)
            return
        self.r[n] = value & M32

    def set_window(self, n, value):
        """Write a contextual window register (r26/r28/r29).  Its low 24 bits are the MURAM address
        the window accesses; the top byte is preserved in the scalar value without moving the window
        (board: r28 after parser; r26 via ALU or memd.write.upd update, 2026-12-13)."""
        window = self.task.windows.get(n) if self.task is not None else None
        if window is None:
            raise EmuError(f"write to r{n} at pc {self.pc:#06x} but the task has no window bound to it")
        value &= M32
        self.task.windows[n] = Window(window.space, value & 0x00FFFFFF, scalar=value, origin=window.origin)
        self.r[n] = value

    def set_frame(self, value):
        self.set_window(28, value)

    def predicates(self):
        return sum(1 << n for n in range(32) if self.p[n])

    def status_word(self):
        """Packed 32-bit view of r31: bit (31 - k) is predicate p[k], bit 0 (p[31]) reads as 1
        (board 2026-12-13)."""
        return sum(1 << (31 - k) for k in range(31) if self.p[k]) | 1

    def write_status(self, value, *, publish=False):
        """Write the 32-bit status/predicate register r31 (bits 31..1 -> p[0..30]).  When
        `publish` is also active, predicate publication drives p[0..15] while the scalar result
        writes p[16..30] (board 2026-12-13)."""
        for k in range(16 if publish else 0, 31):
            self.p[k] = bool((value >> (31 - k)) & 1)

    # Predicate publication.  Bit layout and equations: explainer "Conditions",
    # encodings.yaml `condition_models`, alu-predicate-effects.yaml `selectors`.
    def _reduce(self, res, raw=None):
        p = self.p
        z = res == 0
        p[1], p[2], p[3] = z, bool(res >> 31), z or bool(res >> 31)
        p[4] = (res >> 16) == 0 or (res & 0xFFFF) == 0
        p[5], p[6], p[7] = (res & 0xFFFF) == 0, bool(res & 0x8000), (res & 0xFF) == 0
        p[12] = not (res & 0xFF and res & 0xFF00 and res & 0xFF0000 and res & 0xFF000000)
        p[13], p[14], p[15] = bool(res & 1), False, (res if raw is None else raw) == 0x80000000

    def publish_logic(self, res, p0=False, raw=None):
        p = self.p                     # p9 (sticky overflow) is retained
        p[0], p[8], p[10], p[11] = bool(p0), False, False, False
        self._reduce(res, raw)

    def publish_arith(self, res, carry, overflow, le=False, lt=False, raw=None):
        p = self.p
        p[0], p[8], p[9], p[10], p[11] = bool(carry), overflow, p[9] or overflow, le, lt
        self._reduce(res, raw)


class TraceRecord:
    __slots__ = ("controller", "tnum", "pc", "word", "text", "changes", "predicates")

    def __str__(self):
        changed = " ".join(f"{k}={v:#x}" for k, v in self.changes.items())
        return f"c{self.controller} t{self.tnum} {self.pc:04x}: {self.word:08x}  {self.text:<44} {changed}"


class Cpu:
    """Four controllers sharing one I-RAM, MURAM, the semaphore table and the buses."""

    def __init__(self, muram=None, external=None, local=None, *, dma_immediate=False, scramble=False,
                 stage_limit=100000, trace=None, yield_on_sm_retry=True, dma_write_sample="issue"):
        self.iram = [0xFFFFFFFF] * IRAM_WORDS
        self._decoded = [None] * IRAM_WORDS
        self.muram = muram or Memory(MURAM_SIZE, 0, "MURAM")
        self.external = external or ExternalBus()
        self.local = local or LocalBus(self.muram)
        self.controllers = [Controller(n) for n in range(4)]
        self.semaphores = {}           # (space id, address >> 5) -> (task, invocation epoch)
        self.hooks = {}                # mnemonic -> fn(cpu, controller, ins) -> None | BoundaryEvent
        self.dma_immediate = dma_immediate
        self.dma_write_sample = dma_write_sample     # "issue" or "complete"
        self.scramble = scramble
        self.stage_limit = stage_limit
        self.trace = trace             # None, True (print to stderr) or a callable(TraceRecord)
        self.yield_on_sm_retry = yield_on_sm_retry
        self.boundary_hook = None      # callable(BoundaryEvent), called at every hardware boundary
        # callable(cpu, controller, ins, target) for task.set_cont / task.retrigger / park.cont while
        # task.info's low byte names another TNUM; those need the scheduler (hw.Fman installs one).
        self.foreign_task_op = None
        self.resolve_task = None
        self.warnings = []
        self.total_steps = 0
        self._serial = 0
        self.dma_regions = []          # dma.status source regions: (external start, length) or None (free),
                                       # handle = 0x40 * index; freed by 0x5d2 dma.write (board 2026-12-11)

    # ---- program -----------------------------------------------------------
    def load(self, origin, words):
        for n, word in enumerate(words):
            self.write_iram(origin + n, word)

    def write_iram(self, pc, word):
        self.iram[pc & PCMASK] = word & M32
        self._decoded[pc & PCMASK] = None

    def assemble(self, source, org=None):
        origin, words = qe.assemble(source, org)
        self.load(origin, words)
        return origin, words

    def _fetch(self, pc):
        ins = qe.decode(self.iram[pc], pc)
        ins.fn = self._bind(ins)
        self._decoded[pc] = ins
        return ins

    def _bind(self, ins):
        if ins.m in self.hooks:
            hook = self.hooks[ins.m]
            return lambda cpu, c, i: hook(cpu, c, i)
        major = ins.word >> 26
        if 0x28 <= major <= 0x2F:                      # A0..BF: one register-bit transfer family
            return Cpu._ab
        if major in (0x21, 0x22, 0x23):                # 84..8F rotate-mask-combine
            return Cpu._rotcombine
        if major in (0x3E, 0x3F) and ins.m in ("bfins32", "bfinsn32", "bset32", "bclr32"):
            return Cpu._bfins
        fn = OPS.get(ins.m)
        if fn is None and ins.m.startswith("jmptbl"):
            fn = Cpu._jmptbl
        if fn is None:
            return Cpu._unimplemented
        ins.x = next((TRANSFORMS[k] for k in ins.decs if k in TRANSFORMS), None)
        return fn

    def _unimplemented(self, c, i, why=""):
        raise Unimplemented(i.word, i.pc, i.m, why)

    # ---- stages ------------------------------------------------------------
    def run_stage(self, controller, task, entry=None, resume=False, max_steps=None):
        """Run `task` on `controller` until a boundary and return the BoundaryEvent.

        A fresh stage starts at `entry` or else at `task.continuation`.  With
        resume=True execution continues where an SM_RETRY/STEPS stop left it.
        """
        c = controller if isinstance(controller, Controller) else self.controllers[controller]
        if resume:
            if c.task is not task or not c.in_stage:
                raise EmuError("resume: the controller is not in a stage of this task")
        else:
            self._enter(c, task, entry)
        return self._run(c, max_steps)

    def _enter(self, c, task, entry):
        pc = task.continuation if entry is None else entry
        if pc is None:
            raise EmuError(f"{task!r} has neither an entry nor a continuation")
        self._serial += 1
        c.task, c.in_stage, task.controller = task, True, c.id
        c.stage = self._serial
        task.dispatches += 1
        c.pc, c.comp, c.steps = pc & PCMASK, None, 0
        c.match_pending = False          # board 2026-12-11: a publication does not outlive its stage
        for n in (*range(16), 30):       # explainer: readmission starts with selectors 0-13, 15 and 30 clear
            c.p[n] = False
        if self.scramble:                # registers belong to the controller, not the TNUM
            for n in range(1, 26):
                c.r[n] = 0xBAD00000 | ((self._serial & 0xFF) << 8) | n
        # r0 = controller ID at dispatch/handoff/boundary/redispatch; zero after wait.cont (explainer).
        c.r[0] = 0 if task.last_event == WAIT else c.id
        if task.zero_r30:
            c.r[30], task.zero_r30 = 0, False
        task.dma_count = 1               # board 2026-12-11: 1 byte at initial entry and after every stage boundary
        if task.f17 is not None:         # board 2026-12-11: unit4.f17 bit 31 clears at every stage boundary
            task.f17 &= ~0x80000000
        self.bind(c, task)

    def bind(self, c, task):
        """(Re)load the scalar views of r26/r28/r29 from the task's windows."""
        for n in (26, 28, 29):
            window = task.windows.get(n)
            c.r[n] = None if window is None else window.scalar & M32

    def _run(self, c, max_steps):
        decoded, trace, limit = self._decoded, self.trace, self.stage_limit
        budget = max_steps
        while True:
            pc = c.pc
            i = decoded[pc] or self._fetch(pc)
            if c.steps >= limit:
                raise Runaway(f"stage of {c.task!r} on controller {c.id} exceeded {limit} instructions at pc {pc:#06x}")
            if budget is not None:
                if budget == 0:
                    return self._event(STEPS, c, i, resumable=True)
                budget -= 1
            c.steps += 1
            self.total_steps += 1
            comp, c.comp = c.comp, None
            c.npc = (pc + 1) & PCMASK
            if trace:
                before, flags = c.r[:], c.predicates()
            event = i.fn(self, c, i)
            if trace:
                self._trace(c, i, before, flags)
            if comp is not None:         # that was the companion of the preceding transfer
                if event is not None or c.comp is not None or c.npc != (pc + 1) & PCMASK:
                    raise EmuError(f"control transfer or boundary in a companion position at pc {pc:#06x}")
                c.pc = comp
            else:
                c.pc = c.npc
            if event is not None:
                return event

    def _trace(self, c, i, before, flags):
        record = TraceRecord()
        record.controller, record.tnum, record.pc, record.word, record.text = c.id, c.task.tnum, i.pc, i.word, i.text
        record.changes = {f"r{n}": c.r[n] for n in range(32) if c.r[n] != before[n] and c.r[n] is not None}
        record.predicates = c.predicates()
        if record.predicates != flags:
            record.changes["p"] = record.predicates
        if self.trace is True:
            print(record, file=sys.stderr)
        else:
            self.trace(record)

    def _event(self, kind, c, i, resumable=False, **fields):
        task = c.task
        event = BoundaryEvent(kind, task, c.id, i.pc, c.steps, resumable=resumable, **fields)
        if not resumable:
            task.last_event = kind
            c.in_stage = False
            if self.boundary_hook:
                self.boundary_hook(event)
        return event

    # ---- register-bit / predicate tests -----------------------------------
    def _pred(self, c, n, i):
        return True if n == 31 else c.p[n]

    def _selected(self, c, i):
        """True when a `select=pN` / `select=!pN` decorator lets the operation through."""
        s = i.decs.get("select")
        if s is None:
            return True
        return self._pred(c, int(s.lstrip("!p")), i) != s.startswith("!")

    def _bit_test(self, c, i):
        """A/B and 98-9F condition: bit (31 - code) of a register, or predicate `code` of r31.
        Both selectors 31 bypass the condition (explainer, "Control flow")."""
        reg, code = i.a, (i.word >> 21) & 31
        if reg == 31:
            return None if code == 31 else self._pred(c, code, i)
        return bool((c.reg(reg) >> (31 - code)) & 1)

    # ---- control flow ------------------------------------------------------
    def _go(self, c, target, direct):
        if direct:
            c.npc = target & PCMASK
        else:                           # companion form: execute PC+1 once, then transfer
            c.comp = target & PCMASK

    def _ab(self, c, i):
        """A0-BF.  bit 28: 0 = A (writes r30 = PC+2 whenever executed), 1 = B; bit 27: branch on
        clear; bit 26: 0 = companion, 1 = direct.  target = (PC + raw[13:0]) mod 0x4000."""
        w = i.word
        state = self._bit_test(c, i)    # captured before the link write and the companion
        taken = state is None or state != bool(w & 0x08000000)
        if not w & 0x10000000:
            c.set(30, i.pc + 2)         # not reduced to 14 bits: 0x3fff stores 0x4001
        if taken:
            self._go(c, i.pc + (w & PCMASK), w & 0x04000000)
            if self.yield_on_sm_retry and w & 0x04000000 and i.a == 31 and (w >> 21) & 31 == 30 and state:
                return self._event(SM_RETRY, c, i, resumable=True)

    def _xfer_2e5f(self, c, i):
        """2e5f: unconditional companion transfer.  It is also where the match unit publishes: in v210
        all 50 of these words follow a match.set_adbase + lookup pair, and on the board r0 still held
        its old value just before the lookup (FHW-219) but held the selected action descriptor at the
        transfer's target (FHW-218, also with the lookup omitted).  r0 = (match_base + 16 * index) &
        0x7FFFF here, before the companion slot executes (board 2026-12-12: companion sees new r0;
        before any set_adbase since reset match_base is 0 so r0 becomes 0; set_adbase masks to 19
        bits, 0x7FFFF)."""
        if i.word >> 16 != 0x2E5F:
            return self._unimplemented(c, i)
        c.set(0, ((c.match_base or 0) + 16 * c.match_index) & 0x7FFFF)
        c.match_pending = False
        self._go(c, i.pc + (i.word & PCMASK), False)

    # ---- match unit ----------------------------------------------------------
    ENTRY_SIZES = (1, 2, 4, 8, 16, 24, 32, 40, 48, 56)   # RM 5.12.5.1 matching-table entry sizes

    def _match(self, c, i):
        m = i.m
        if m == "match.set_adbase":     # latch low19(r[bits 15..11]) (board 2026-12-12: 0xFFFFFFFF -> 0x7FFFF)
            c.match_base, c.match_pending = c.reg(i.b) & 0x7FFFF, True
        elif m == "match.set_gmask":    # GMASK from r[bits 15..11]; bits 20..16 had no effect
            c.match_gmask = c.reg(i.b)
        else:                           # keycmp.status: 0 equal, 1 mismatch = the selected entry
            c.set(i.a, c.match_index)

    def _lookup(self, c, i):
        """ccmatch.lookup (4800c800/f800ffff) and keycmp.run (48000000/ffe007ff), one operation:
        compare a key against a matching table and select an entry (RM 5.12.5.1).

        Key, from r[L] (bits 20..16) and the shape S (bits 26..21): S = 0 takes a span, r[L] =
        (length - 1) << 24 | MURAM byte address (the 16-byte IPv6 handlers; keycmp's left operand);
        otherwise the key is the leading n bytes of r[L], r[L+1], with (S + 4L - 2n) mod 64 = 0x3e
        (30 of 30 v210 handlers; board: 1/2/4/6/8 bytes, FHW-219).
        Table, from r[R] (bits 15..11): entries << 24 | LM << 23 | MURAM pointer, the table
        descriptor's word 1 (v210 has it in r25 for every ccmatch.lookup).  keycmp.run's right
        operand is the same thing with one entry: its "address space" byte 1 is the entry count, so
        equal selects entry 0 (base) and mismatch entry 1 (base + 0x10), as measured.
        Entries are the smallest valid size holding the key, key at the most significant end; with
        LM a mask of the same size follows each entry.  The GMASK latch masks the first four key
        bytes, most significant first (RM; board: on an 8-byte keycmp with GMASK 1 a change in byte 0
        was ignored and one in byte 7 counted).  First matching entry wins (ASSUMED); none selects
        entry `entries` (the mismatch descriptor).
        The 1-byte r4 form (shape 0x30, v210 operation 0x09) masks its key byte, r4's top byte, and
        the entries with r5's top byte and with GMASK (board 2026-11-22, probes match_r4_mask and
        match_one_byte, match_frame_r4, match_r4_load, match_r4_arming, match_r4_timing, about 120
        cases): r5 top 0 selects entry 0 for every key, 0xff compares the whole byte, key 0x22 under
        0x45 selects 0x22 past 0x11 and 0x45, GMASK 0x01 with r5 0xff selects entry 0 for key 0x45;
        r5's low bytes play no part.  (An earlier "armed by 32-bit ALU operations" rule only
        followed r5's history in those probes.)  The 1-byte r8 form is not masked by r9.  The
        1-byte forms of r3 (shape 0x34) and r6 (0x28) are no 1-byte compares on the board (key 0x45
        in every byte missed entry 1 = 0x45; match_one_byte_regs): they are refused.
        """
        w = i.word
        left, right, shape = (w >> 16) & 31, (w >> 11) & 31, (w >> 21) & 63
        if w & 0x7FF:
            return self._unimplemented(c, i, "nonzero low bits")
        if c.match_base is None and i.m != "keycmp.run":
            # keycmp.run read back with keycmp.status needs no base: board 2026-11-23, NXP v106's IP reassembly
            # (keycmp.run at word 0xf85 on the first frame after a SoC reset) reassembled correctly.
            return self._unimplemented(c, i, "no match.set_adbase since reset (the board stalled)")
        if shape == 0:
            span = c.reg(left)
            size = (span >> 24) + 1
            if size > 56:
                return self._unimplemented(c, i, f"{size}-byte key")
            key = self.muram.read(span & 0xFFFFFF, size)
        else:
            n = (shape + 4 * left - 0x3E) % 64
            size = n // 2
            if n & 1 or size not in (1, 2, 4, 6, 8) or left + (size + 3) // 4 > 31:
                return self._unimplemented(c, i, f"shape {shape:#x} with source r{left}")
            if size == 1 and left not in (4, 8):
                return self._unimplemented(c, i, f"1-byte form with source r{left} (board, match_one_byte_regs: "
                                           "r3 and r6 do not compare one byte; behaviour not known)")
            key = b"".join(c.reg(left + k).to_bytes(4, "big") for k in range((size + 3) // 4))[:size]
        table = c.reg(right)
        entries, local, pointer = (table >> 24) or 256, bool(table & 0x800000), table & 0x7FFFFF
        entry_size = next(e for e in self.ENTRY_SIZES if e >= size)
        stride = entry_size * (2 if local else 1)
        gmask = c.match_gmask.to_bytes(4, "big")[:size] + bytes([0xFF]) * max(0, size - 4)
        if shape and left == 4 and size == 1:           # the r4 form: r5's top byte masks the key (board)
            gmask = bytes([gmask[0] & c.reg(5) >> 24])
        c.match_gmask = 0xFFFFFFFF
        index = entries
        for k in range(entries):
            entry = self.muram.read(pointer + k * stride, size)
            mask = self.muram.read(pointer + k * stride + entry_size, size) if local else gmask
            if all((a ^ b) & g & l == 0 for a, b, g, l in zip(key, entry, gmask, mask)):
                index = k
                break
        c.match_index, c.match_pending = index & 0xFF, True

    def _jmptbl(self, c, i):
        """93 (companion) / 97 (direct): table + 2 * (index & (entries - 1)), entries = 2 << mode."""
        w = i.word
        if w >> 26 not in (0x24, 0x25) or (w >> 24) & 3 != 3:
            return self._unimplemented(c, i)
        index = c.reg(i.a) & ((2 << ((w >> 21) & 7)) - 1)
        self._go(c, i.pc + (w & PCMASK) + 2 * index, w & 0x04000000)

    def _indirect(self, c, i):
        """98-9F register-indirect forms: 9B/98 companion, 9F/9C direct; low bit 10 clear links
        (callind), low bit 0 selects branch-on-clear.  PC = r[target] & 0x3fff."""
        w, low = i.word, i.word & 0x7FF
        if low & ~0x501 or i.b == 31:
            return self._unimplemented(c, i)
        state = self._bit_test(c, i)
        if not low & 0x400:
            if state is not None:
                return self._unimplemented(c, i, "conditional linking indirect")
        taken = state is None or state != bool(low & 1)
        target = c.reg(i.b)
        if not low & 0x400:
            c.set(30, i.pc + 2)
        if taken:
            self._go(c, target, w & 0x04000000)

    # ---- ALU ---------------------------------------------------------------
    def _binop(self, c, kind, l, r, cin, i):
        """One scalar operation with optional result transform and publication.
        Arithmetic predicates (carry/borrow, overflow, signed relations) come from the
        untransformed operation, the result predicates from the transformed value
        (addition-family.yaml / subtraction-family.yaml `predicate_publication`)."""
        publish = "publish" in i.decs
        if kind == "add":
            raw = l + r + cin
            res = raw & M32
            if publish:
                s = sx32(l) + sx32(r) + cin
        elif kind == "sub":
            raw = l - r - cin
            res = raw & M32
            if publish:
                s = sx32(l) - sx32(r) - cin
        else:
            res = LOGIC[kind](l, r) & M32
        raw32 = res
        if i.x:
            res = i.x(res) & M32
        if publish:
            if kind == "add":
                c.publish_arith(res, raw > M32, not -0x80000000 <= s <= 0x7FFFFFFF, raw=raw32)
            elif kind == "sub":
                c.publish_arith(res, raw < 0, not -0x80000000 <= s <= 0x7FFFFFFF, s <= 0, s < 0, raw=raw32)
            else:
                c.publish_logic(res, raw=raw32)
        return res

    def _alu3(self, c, i):
        """D0-DF three-register forms: left bits 20..16, right 15..11, destination 10..6.
        Bitwise forms with a == 31 and c == 31 read the packed 32-bit status register r31 on
        port A (port B and add32/sub32 still read 0); non-discard writes to c == 31 update r31
        with the untransformed ALU result (board 2026-12-13)."""
        d, kind = i.decs, i.m[:-2]
        l = c.status_word() if i.a == 31 and i.c == 31 and kind not in ("add", "sub") else c.reg(i.a)
        r = c.reg(i.b)
        cin = 0
        if kind == "add":
            cin = int(c.p[0]) if "carry" in d else int("increment" in d)
        elif kind == "sub":
            cin = int(c.p[0]) if "borrow" in d else int("decrement" in d)
        if not self._selected(c, i):   # pass the left input through (board 2026-12-13: sub32 false path publishes logical flags)
            kind, r, cin = "load", l, 0
        res = self._binop(c, kind, l, r, cin, i)
        if "discard" not in d:
            if i.c == 31:
                raw = (l + r + cin if kind == "add" else l - r - cin if kind == "sub" else LOGIC[kind](l, r)) & M32
                c.write_status(raw, publish="publish" in d)
            else:
                c.set(i.c, res)

    def _not32(self, c, i):
        top = i.word >> 24
        if top == 0xD7:                 # D78 conditional: ~right when selected, else left (a==31,c==31 reads status_word; board 2026-12-13)
            taken = self._selected(c, i)
            src = c.reg(i.b) if taken else (c.status_word() if i.a == 31 and i.c == 31 else c.reg(i.a))
            res, dest = self._binop(c, "loadn" if taken else "load", 0, src, 0, i), i.c
        elif top == 0xDD:               # DDDF: orn32 c, r31, b (when c == 31, port A reads packed status_word; board 2026-12-13)
            l = c.status_word() if i.c == 31 else 0
            res, dest = self._binop(c, "orn", l, c.reg(i.b), 0, i), i.c
        elif top == 0xF6:               # F64: destination 15..11 = ~source 20..16
            res, dest = self._binop(c, "loadn", 0, c.reg(i.a), 0, i), i.b
        elif top == 0xEE:               # EE4: in place (when a == 31, reads packed status_word; board 2026-12-13)
            src = c.status_word() if i.a == 31 else c.reg(i.a)
            res, dest = self._binop(c, "loadn", 0, src, 0, i), i.a
        else:
            return self._unimplemented(c, i)
        if "discard" not in i.decs:
            if dest == 31 and top != 0xF6:
                c.write_status(res, publish="publish" in i.decs)
            else:
                c.set(dest, res)

    def _select32(self, c, i):
        src = c.reg(i.b) if self._selected(c, i) else (c.status_word() if i.a == 31 and i.c == 31 else c.reg(i.a))
        res = self._binop(c, "load", 0, src, 0, i)
        if "discard" not in i.decs:
            if i.c == 31:
                c.write_status(res, publish="publish" in i.decs)
            else:
                c.set(i.c, res)

    def _imm16(self, c, i):
        """E0-EF immediate forms (alu-matrix-families.yaml, docs/hardware-immediate-survey.md)."""
        kind, high = IMM16[i.m]
        d = i.decs
        if kind in ("load", "loadn"):
            l = 0
        elif i.a == 31 and kind not in ("add", "sub"):
            l = c.status_word()
        else:
            l = c.reg(i.a)
        cin = int(c.p[0]) if "carry" in d or "borrow" in d else 0
        res = self._binop(c, kind, l, i.imm << 16 if high else i.imm, cin, i)
        if "discard" not in d:
            if i.a == 31:
                c.write_status(res, publish="publish" in d)
            else:
                c.set(i.a, res)

    def _lane8(self, c, i):
        """F0-F5 byte-lane immediates: constant = imm8 << (8 * (3 - lane)); lane 0 is bits 31..24."""
        d, w = i.decs, i.word
        cin = int(c.p[0]) if "carry" in d or "borrow" in d else 0
        res = self._binop(c, i.m[:-5], c.reg(i.a), (w & 0xFF) << (8 * (3 - ((w >> 8) & 3))), cin, i)
        if "discard" not in d:
            c.set(i.b, res)

    def _shift(self, c, i):
        """DB/DF shifts and rotates (shift-rotate-families.yaml).  Bit 0: immediate count in
        bits 15..11, else the low five bits of that register.  Shifts publish the last
        shifted-out bit in p0 (clear for count 0); plain rotates publish p0 clear."""
        d, m, v = i.decs, i.m, c.reg(i.a)
        n = i.b if i.word & 1 else c.reg(i.b) & 31
        if "reverse" in d:
            n = 31 - n
        if "increment_count" in d:
            n = (n + 1) & 31
        out = False
        if m == "lsl32":
            res, out = (v << n) & M32, bool(n and (v >> (32 - n)) & 1)
        elif m == "lsr32":
            res, out = v >> n, bool(n and (v >> (n - 1)) & 1)
        elif m == "asr32":
            res, out = (sx32(v) >> n) & M32, bool(n and (v >> (n - 1)) & 1)
        elif m == "rol32":              # board 2026-12-12: publishes last rotated bit in p0 (0 for count 0)
            res, out = rol32(v, n), bool(n and (v >> (32 - n)) & 1)
        elif "carry" in d:              # ror33: rotate the 33-bit {p0, source} pair right; n=0 clears p0 (board 2026-12-12)
            x = (int(c.p[0]) << 32) | v
            x = ((x >> n) | (x << (33 - n))) & 0x1FFFFFFFF
            res, out = x & M32, bool(n and (x >> 32))
        else:
            # board 2026-12-12: plain ror32 publishes bit n-1 (0 for n=0); with {increment_count} it publishes bit n (res & 1, 0 for n=0)
            res = rol32(v, (32 - n) & 31)
            out = bool(n and (v >> (n if "increment_count" in d else n - 1)) & 1)
        if "publish" in d:
            c.publish_logic(res, out)
        if "discard" not in d:
            if i.c == 31:
                c.write_status(res, publish="publish" in d)
            else:
                c.set(i.c, res)

    def _bit(self, c, i):
        """bset32/bclr32 (bit-update-families.yaml; D68 conditional form in scalar-matrix-families.yaml)."""
        d, w = i.decs, i.word
        v = c.status_word() if i.a == 31 and i.c == 31 else c.reg(i.a)
        if (w >> 23) == 0x1AD:          # D68: MSB-first immediate index under a predicate
            bit = 0x80000000 >> i.b
        elif w & 0x3F == 0x3E:          # D28/D30: numerically indexed immediate
            bit = 1 << i.b
        else:
            n = c.reg(i.b) & 31
            bit = 0x80000000 >> n if "reverse" in d else 1 << n
        res = v if not self._selected(c, i) else v | bit if i.m == "bset32" else v & ~bit
        if "publish" in d:
            c.publish_logic(res)
        if "discard" not in d:
            if i.c == 31:
                c.write_status(res, publish="publish" in d)
            else:
                c.set(i.c, res)

    def _clz(self, c, i):
        if "publish" in i.decs:
            return self._unimplemented(c, i, "count-form predicate publication")
        v = c.reg(i.b)
        m = i.m
        if m == "clz32":                # unscaled, field 20..16 fixed to 31 (docs/hardware-alu-special.md)
            res = clz32(v)
        elif m == "clzclear32":         # 128 * clz (<< 7), and clear the source's most significant set bit (board 2026-12-13)
            res = 128 * clz32(v)
        else:                           # board 2026-12-11/13: clz128/clz128.low16/clz128.low8/clz128.high8/clznot128 scale by << 7 (* 128)
            res = 128 * clz32({"clz128": v, "clznot128": ~v & M32, "clz128.low16": v & 0xFFFF,
                               "clz128.low8": v & 0xFF, "clz128.high8": v & 0xFF000000}[m])
        if "discard" not in i.decs:
            if i.c == 31:
                c.write_status(res)
            else:
                c.set(i.c, res)
        if m == "clzclear32":           # cleared source write wins when i.b == i.c (board 2026-12-13)
            c.set(i.b, v & ~(1 << (v.bit_length() - 1)) if v else 0)

    def _merge32(self, c, i):
        """C8-CB: interval from bits 20..16's register, complement from bits 15..11's register."""
        w = i.word
        mask = circular_mask((w >> 1) & 31, 31 - ((w >> 21) & 31))
        res = (c.reg(i.a) & mask) | (c.reg(i.b) & ~mask)
        c.write_status(res) if i.c == 31 else c.set(i.c, res)

    def _rotmask32(self, c, i):
        """CC-CF: destination = rol32(source, count) & circular_mask(low_bound, 31 - high_trim);
        bit 0 = 1 selects the immediate count."""
        w = i.word
        count = i.b if w & 1 else c.reg(i.b) & 31
        res = rol32(c.reg(i.a), count) & circular_mask((w >> 1) & 31, 31 - ((w >> 21) & 31))
        c.write_status(res) if i.c == 31 else c.set(i.c, res)

    def _bfins(self, c, i):
        """F8-FB bfins32 and FC-FF bfinsn32 (qeisa/fman_bfins.py, docs/hardware-unused-opcode-families.md)."""
        w = i.word
        mask = circular_mask((w >> 1) & 31, 31 - ((w >> 21) & 31))
        source = i.a if w & 1 else c.reg(i.a)
        old = c.reg(i.b)
        if w >> 26 == 0x3F:
            old = ~old
        c.set(i.b, (old & ~mask) | (rol32(source, i.c) & mask))

    def _rotcombine(self, c, i):
        """84-8F (docs/hardware-unused-opcode-families.md): value = (bit0 ? rotated : ~rotated) & mask."""
        w = i.word
        value = rol32(c.reg(i.a), i.c)
        value = (value if w & 1 else ~value) & circular_mask((w >> 1) & 31, 31 - ((w >> 21) & 31))
        old = c.reg(i.b)
        c.set(i.b, {0x21: old ^ value, 0x22: old & ~value, 0x23: old | value}[w >> 26])

    def _lea(self, c, i):
        m, pc, w = i.m, i.pc, i.word
        offset = w & 0xFFFF
        signed = offset - 0x10000 if offset & 0x8000 else offset
        if m == "li24":
            c.set(30, w & 0xFFFFFF)
        elif m == "lea16.lo":
            c.set(i.a, (c.reg(i.a) & 0xFFFF0000) | ((pc + offset) & 0xFFFF))
        elif m == "lea24":
            c.set(i.a, (pc + signed) & 0xFFFFFF)
        elif m == "lea24.c5":
            total = (pc + signed) & 0xFFFFFF
            c.set(i.a, total & 0xFF7FFF if signed >= 0 else total)
        elif m == "lea16.lo.c1":        # board 2026-12-11 (core_isa_deep): 16-bit PC-rel into low 16 bits, keeps upper 16
            if i.a == 31:
                return self._unimplemented(c, i, "destination r31")
            c.set(i.a, (c.reg(i.a) & 0xFFFF0000) | ((pc + offset) & 0xFFFF))
        else:                           # C2: signed 24-bit reference into r30; only the coordinate is confirmed
            c.set(30, (pc + (offset if m == "pcrel24.c2pos" else offset - 0x10000)) & 0xFFFFFF)

    # ---- direct memory -----------------------------------------------------
    def _space(self, c, reg):
        if reg in (26, 28, 29):
            window = c.task.windows.get(reg)
            if window is None:
                raise EmuError(f"memory access through r{reg} at pc {c.pc:#06x} but the task has no window bound to it")
            return window.space, window.base
        return self.muram, c.reg(reg)

    def _mem(self, c, i):
        """00-17 direct memory.  effective = align_down(r[base] + sign_extend(disp11), width)
        (confirmed-isa "Direct-memory reads"); big-endian; narrow loads zero-extend.
        With the dispatching port's FCA MA bit set (Rx/O/H reset and FMD values) plain accesses through
        all bases — ordinary registers, r26, r28 and r29 — use the exact byte address (board
        mem_alignment 2026-11-23; board r28_alignment_spid 2026-12-11).  With MA clear, accesses align
        down to the access width on the physical MURAM address (including r28, even when r28 is
        unaligned after the parser).  Through an ordinary register the coordinate is the low 24 bits
        (board, memw_high_bits 2026-11-22: tags 0x01/0x40/0x80/0xc0/0xff in the top byte read the same
        MURAM word; v210's CC host commands rely on it with FMD's 0xc0000000 | offset).
        ASSUMED: the mask applies to base + displacement."""
        width, store, flavor = MEM[i.m]
        if width is None:               # ld.sm / st.sm: shape code in bits 26..25
            width = 1 << ((i.word >> 25) & 3)
        ma = bool((c.task.fca or 0) & FCA_MA)
        if flavor == "24":
            # board 2026-12-11 (alu_bitfield_mem24): with FCA[MA] set, mem24 is a byte-exact 3-byte
            # big-endian access at [ea:ea+3]; with MA clear, it aligns down to 4 bytes and reads/writes
            # the low 3 bytes of the 32-bit word (preserving the leading byte).
            align, width = (1, 3) if ma else (4, 4)
        else:
            align = 8 if flavor == "h4" else width
            if ma and flavor in (None, "pub", "s8", "h4", "upd"):
                align = 1                   # FCA MA: byte-exact (board: ordinary, r26, r28, memh4.read, memd.write.upd)
        space, base = self._space(c, i.b)
        if i.b in (26, 28, 29):
            ea = ((base + sx11(i.word)) & ~(align - 1)) & M32
        else:
            ea = ((base + sx11(i.word)) & 0xFFFFFF) & ~(align - 1)
        if store:
            if width == 8:
                # doubleword pairs use (i.a, i.a | 1), so odd i.a duplicates r[i.a] (and 0x1f stores 8 zero bytes,
                # board 2026-11-23 / 2026-12-13)
                data = c.reg(i.a).to_bytes(4, "big") + c.reg(i.a | 1).to_bytes(4, "big")
            elif flavor == "sm24" or (flavor == "24" and not ma):     # keep the leading byte of the word
                data = space.read(ea, 1) + (c.reg(i.a) & 0xFFFFFF).to_bytes(3, "big")
            else:
                data = (c.reg(i.a) & ((1 << (8 * width)) - 1)).to_bytes(width, "big")
            space.write(ea, data)
            if flavor == "upd":
                # memd.write.upd pre-increment base update: r[b] = (r[b] + sx11(disp)) & 0xFFFFFFFF (board 2026-12-13)
                c.set(i.b, (c.reg(i.b) + sx11(i.word)) & M32)
            if flavor in ("sm", "sm24") and c.task.sm_held:
                # board 2026-12-12: a task may hold multiple semaphore regions; st.sm releases the
                # matching region if held, else the most recent acquisition (for stores outside it).
                key = (id(space), ea >> SM_REGION_SHIFT)
                if key in c.task.sm_held:
                    c.task.sm_held.remove(key)
                    del self.semaphores[key]
                else:
                    del self.semaphores[c.task.sm_held.pop()]
            return
        if flavor == "h4":              # four zero-extended halfwords into four registers; does not wrap past r31 (board 2026-12-12)
            data = space.read(ea, 8)
            for n in range(4):
                if i.a + n < 31:
                    c.set(i.a + n, int.from_bytes(data[2 * n:2 * n + 2], "big"))
            return
        data = space.read(ea, width)
        if width == 8:
            c.set(i.a, int.from_bytes(data[:4], "big"))
            if not (i.a & 1):               # odd i.a loads only the first word into r[i.a], leaving r[i.a + 1] untouched (board 2026-12-13)
                c.set(i.a | 1, int.from_bytes(data[4:], "big"))
            value = None
        else:
            value = int.from_bytes(data, "big")
            if flavor == "24":
                value &= 0xFFFFFF
            elif flavor == "s8":
                value = (value - 0x100 if value & 0x80 else value) & M32
            c.set(i.a, value)
        if flavor in ("pub", "s8", "sm5"):
            c.publish_logic(value, raw=0)       # board 2026-12-13: mem*.readz / ld.sm.readz always clear p15 even for 0x80000000
        if flavor in ("sm", "sm5"):     # acquire; selector 30 = acquisition pending
            key, me = (id(space), ea >> SM_REGION_SHIFT), (c.task, c.task.sm_epoch)
            owner = self.semaphores.setdefault(key, me)
            c.p[30] = owner != me
            if owner == me and key not in c.task.sm_held:
                c.task.sm_held.append(key)

    # ---- DMA ---------------------------------------------------------------
    def _external(self, c, i):
        """The external address of a dma.read/write/status.  With the dispatching port's FCA DEAS set (the reset
        value and FMD's on Rx and O/H ports) the pair r[a]:r[a+1] forms 40 bits; with DEAS clear the first
        register alone is a 32-bit address and r[a+1] is ignored (board, conformance dma_deas 2026-11-23: OFCA 0
        or MA alone reads at r[a], DEAS reads at the pair).  A task without a port (reset contexts, service tasks):
        the pair (ASSUMED)."""
        if c.task.fca is not None and not c.task.fca & FCA_DEAS:
            return c.reg(i.a)
        return (c.reg(i.a) & 0xFF) << 32 | c.reg((i.a + 1) & 31)

    def _dma(self, c, i):
        """5x: bits 20..16 = first register of the external address pair, bits 15..11 =
        MURAM byte-address register.  Exact unaligned byte addresses on both sides.  The address is
        40 bits: the high register's low byte, then the low register; the high register's bits 31..8
        are ignored (board, conformance dma_address_width 2026-11-22: bits 8, 12, 16, 24, 31 and
        0x8d2000xx as v210's external-hash lookup leaves them all read the same DDR bytes)."""
        size = i.ops[2]
        length = c.task.dma_count if size == "configured" else int(size, 0)
        external = self._external(c, i)
        muram = (c.reg(i.b) + (i.word & 0x7FF)) & 0xFFFFFF  # 11-bit MURAM displacement (board 2026-12-12: 0x53200104 adds 0x104)
        release = i.m == "dma.write" and (i.word & 0xFFE007FF) == 0x5D200000
        request = DmaRequest("read" if i.m == "dma.read" else "write", external, muram, length, release=release)
        if request.kind == "write" and self.dma_write_sample == "issue":
            request.data = self.muram.read(muram, length)
        if self.dma_immediate:
            self._apply_dma(request)
        else:
            c.task.dma_queue.append(request)
            c.task.open_dma += 1

    def _dma_status(self, c, i):
        """5d0 (`dma.status pair, base, displacement`): acquire the external source region at the pair's
        40-bit address, `dma.count` bytes, into MURAM at its handle, and write the result word to
        MURAM[base + displacement]: 0x20000000 | handle for a new region, the handle of a region that
        already holds the address, 0x50000000 when all 64 are taken (board: qe-isa-research
        docs/hardware-dma-status-acquisition.md; conformance dma_region 2026-11-22: the region's bytes are
        at MURAM[handle], handles 0x000, 0x040, ...).  Regions persist across plain 0x552 dma.write and
        task end (0x5000c0), and are released by 0x5d2 (`dma.write ..., configured {encoding=5d2}`), with
        the lowest free handle reused (board 2026-12-11: conformance dma_region_release)."""
        length = c.task.dma_count
        if length <= 0:
            return self._unimplemented(c, i, f"region of {length} bytes")
        length = min(length, 0x40)      # board 2026-12-12: dma.status slots are 64B (dma.count=128 copies 64B, takes 1 slot)
        external = self._external(c, i)
        request = DmaRequest("status", external, (c.reg(i.b) + (i.word & 0x7FF)) & 0xFFFFFF, length)
        if self.dma_immediate:
            self._apply_dma(request)
        else:
            c.task.dma_queue.append(request)
            c.task.open_dma += 1

    def _acquire_region(self, request):
        for n, region in enumerate(self.dma_regions):
            if region is not None and region[0] <= request.external < region[0] + region[1]:
                return n * 0x40
        free = next((n for n, region in enumerate(self.dma_regions) if region is None), len(self.dma_regions))
        if free >= 64:
            return 0x50000000
        handle = 0x40 * free
        region = (request.external, request.length)
        if free == len(self.dma_regions):
            self.dma_regions.append(region)
        else:
            self.dma_regions[free] = region
        self.muram.write(handle, self.external.dma_read(request.external, request.length))
        return 0x20000000 | handle

    def _release_region(self, muram):
        """Release the dma.status region slot at MURAM handle `muram` (0x5d2 dma.write; board 2026-12-11)."""
        idx = muram // 0x40
        if muram % 0x40 == 0 and 0 <= idx < len(self.dma_regions):
            self.dma_regions[idx] = None

    def _apply_dma(self, request):
        if request.kind == "status":
            self.muram.w32(request.muram, self._acquire_region(request))
            return
        if request.kind == "read":
            data = self.external.dma_read(request.external, request.length)
            if len(data) != request.length:
                raise BusError("dma_read returned the wrong number of bytes")
            self.muram.write(request.muram, data)
        else:
            data = request.data if request.data is not None else self.muram.read(request.muram, request.length)
            self.external.dma_write(request.external, data)
            if request.release:
                self._release_region(request.muram)

    def complete_dma(self, task, count=None):
        """Apply the oldest `count` (default: all) queued DMA requests of `task`."""
        done = 0
        while task.dma_queue and (count is None or done < count):
            self._apply_dma(task.dma_queue.pop(0))
            task.open_dma -= 1
            done += 1
        return done

    def _dma_count(self, c, i):
        """Immediate 6bNNfd00: NN + 1 bytes; register form: (r[count] & 0xff) + 1."""
        c.task.dma_count = i.f["byte_count"] if "byte_count" in i.f else (c.reg(i.b) & 0xFF) + 1

    # ---- 70-7F units -------------------------------------------------------
    def _unit(self, c, i):
        m, task = i.m, c.task
        if m == "controller.id":
            c.set(i.a, c.id)
        elif m == "regpair.init":       # (controller_id, 0x41) into an adjacent pair
            c.set(i.a, c.id)
            c.set((i.a + 1) & 31, 0x41)
        elif m == "task.info":
            c.set(i.a, task.info())
        elif m == "task.info.set_low8":     # bits 20..16 the source; bits 15..11 no visible effect
            task.write_info(0xFF, c.reg(i.a))
        elif m in ("task.info.set_context.alt", "task.info.set_context"):  # bits 15, 13..0 from source, bit 14 clear (board 2026-12-13)
            task.write_info(0xFFFF, c.reg(i.a) & 0xBFFF)
        elif m == "unit4.f17.submit1":  # 0x80000000 | bit 0 of r[bits 20..16] on own task; bit 0 (no marker) on foreign task (board 2026-12-12)
            if self._foreign(task):
                dst = self.resolve_task(task.target()) if self.resolve_task else None
                if dst is None:
                    return self._unimplemented(c, i, f"task.info names TNUM {task.target()}: which task's state this writes is untested")
                dst.f17 = c.reg(i.a) & 1
            else:
                task.f17 = 0x80000000 | (c.reg(i.a) & 1)
        elif m == "unit4.f17.read32":
            c.set(i.a, task.f17 or 0)   # fresh value is 0 (board 2026-12-11)
        elif m == "frame.port_id":
            c.set(i.a, task.port_id)
        elif m == "frame.base":         # equals scalar r28; zero without a frame
            c.set(i.a, 0 if task.windows.get(28) is None else task.windows[28].scalar)
        elif m == "task.pram_base.read":
            if task.windows.get(29) is None:
                return self._unimplemented(c, i, "no parameter page bound to r29")
            c.set(i.a, task.windows[29].scalar)
        elif m == "unit0.f8.result":    # zero in every tested context
            c.set(i.a, 0)
        elif m == "unit12.load32":      # bits 20..16 select the address; word-aligned
            c.unit12 = self.local.read32(c.reg(i.a) & ~3) & M32
        elif m == "unit12.store32":     # data bits 20..16, address bits 15..11; publishes the stored value
            c.unit12 = c.reg(i.a)
            self.local.write32(c.reg(i.b) & ~3, c.unit12)
        elif m == "unit12.result":
            c.set(i.a, c.unit12)
        elif m in ("task.set_end_nia", "task.set_fqid", "task.order.mode",
                   "task.pram_stage.set") and self._foreign(task):
            return self._unimplemented(c, i, f"task.info names TNUM {task.target()}: which task's state this writes is untested")
        elif m == "task.set_end_nia":   # low 24 bits of the bits-15..11 register
            task.end_nia = c.reg(i.b) & 0xFFFFFF
        elif m == "task.set_fqid":
            task.fqid = c.reg(i.a) & 0xFFFFFF
        elif m == "task.order.set":     # retains the source's low two bits; bit 0 is ORD
            if self._foreign(task):
                dst = self.resolve_task(task.target()) if self.resolve_task else None
                if dst is None:
                    return self._unimplemented(c, i, f"task.info names TNUM {task.target()}: which task's state this writes is untested")
                dst.order = 0           # board 2026-12-12: foreign task reads 0 after retrigger
                dst.ord = 0
            else:
                task.order = c.reg(i.b) & 3
                task.ord = task.order & 1
        elif m == "task.order.mode":    # 6b NN f901: the channel = NN & 3; ORD unchanged (board)
            task.order = (i.word >> 16) & 3
        elif m == "task.order.read":
            c.set(i.a, task.order)
        elif m == "frame.icad_a2_ops.read":     # function-7 read-0: the IC's A2 byte (IC + 0x14) or the set value
            if task.icad_a2 is None:
                ic = task.windows.get(26)
                if ic is None:
                    return self._unimplemented(c, i, "no internal context bound to r26")
                c.set(i.a, ic.space.read(ic.base + 0x14, 1)[0])
            else:
                c.set(i.a, task.icad_a2_marker | task.icad_a2)
        elif m == "frame.icad_a2_ops.set":      # source bits 15..11 (i.b, board 2026-12-12); VSPE (bit 0) is not writable
            if self._foreign(task):
                dst = self.resolve_task(task.target()) if self.resolve_task else None
                if dst is None:
                    return self._unimplemented(c, i, f"task.info names TNUM {task.target()}: which task's state this writes is untested")
                dst.icad_a2 = c.reg(i.b) & 0xFE
                dst.icad_a2_marker = 0  # board 2026-12-12: foreign write clears pending marker on target
            else:
                task.icad_a2 = c.reg(i.b) & 0xFE
                task.icad_a2_marker = 0x80000000
        elif m == "task.pram_stage.set":    # source bits 15..11 (board: fman-task-and-unit-state.md)
            task.pram_stage = 0x80000000 | (c.reg(i.b) & 0x00FFFF00)
            task.pram_staged = True
        elif m == "task.pram_stage.read":
            c.set(i.a, (getattr(task, "ic_address", 0) or 0) if task.pram_stage is None else task.pram_stage)
        elif m == "csum.init":
            c.csum = 0
        elif m == "crc16.init":
            c.crc = 0
        elif m == "csum.setup":
            c.csum_armed, c.csum_descending = True, "descending" in i.decs
        elif m == "unit.arg1":          # source bits 20..16; bits 15..11 a mirror with no visible effect
            c.arg1, c.arg1_stage = c.reg(i.a), c.stage
        elif m == "csum.result":        # folded, not complemented
            c.set(i.a, c.csum)
        elif m == "crc16.result":
            c.set(i.a, c.crc)

    CSUM_FIXED = ((2, 1), (2, 2), (4, 4), (8, 8), (16, 16), (32, 32), (48, 48), (64, 64))   # (Internet, CRC/copy) bytes; board 2026-12-13

    def _csum_accum(self, c, i):
        """Checksum contributions (fman-checksum-lifecycle.md, hardware-unit16-copy.md; board):
        csum.accum (mode 0) and csumcopy.accum (mode 24): Internet sum over (range | 1) + 1 bytes at
        r[address] + sx11(offset) as big-endian words; CRC-16 (reflected, 0x8408, no final XOR)
        over range + 1 bytes.  csumcopy.accum.fixed (mode 56): bits 18..16 select 2/2/4/8/16/32/48/64
        bytes for the Internet sum and 1/2/4/8/16/32/48/64 for CRC and copy (board 2026-12-13).  Modes 24 and 56 also copy the
        CRC's bytes to the unit.arg1 destination (a MURAM byte address); without a latch they only
        add.  {descending} (mode 24): source and destination are high endpoints, dst[-k] = src[-k],
        and both sums take the bytes in that order.
        ASSUMED: the latch persists on its controller (one board case copied through a latch of an
        earlier task, two did not: cpu.warnings notes such a use); the fixed form copies its CRC
        length (only 8 bytes measured); overlapping ranges copy as if the source were read first
        (noted in cpu.warnings); a descending contribution pairs the bytes in walk order."""
        m = i.m
        be, descending = c.csum_armed, c.csum_descending  # csum.setup selects big-endian; without it, hardware uses LE word byte order (addr^3, board 2026-12-12)
        c.csum_armed = c.csum_descending = False
        if m == "csumcopy.accum.fixed":
            sum_len, crc_len = self.CSUM_FIXED[(i.word >> 16) & 7]
        else:
            crc_len = (c.reg(i.a) & 0xFF) + 1       # 8-bit length range 0..255 -> 1..256 bytes (board 2026-12-13)
            sum_len = ((crc_len - 1) | 1) + 1
        space, base = self._space(c, i.b)
        start = (base + sx11(i.word)) & M32         # signed 11-bit displacement (board 2026-12-13)
        if i.b not in (26, 28, 29):     # an ordinary register: the low 24 bits, as for plain accesses (ASSUMED;
            start &= 0xFFFFFF           # NXP v106's IP reassembly sums the IPv6 header through r28 | 8 with r28's
        if descending:                  # top byte 0x08 left in place)
            data = space.read(start - sum_len + 1, sum_len)[::-1] if be else bytes(
                space.read((start - k) ^ 3, 1)[0] for k in range(sum_len))
        else:
            data = space.read(start, sum_len) if be else bytes(
                space.read((start + k) ^ 3, 1)[0] for k in range(sum_len))
        total = c.csum + sum(int.from_bytes(data[n:n + 2], "big") for n in range(0, len(data), 2))
        while total >> 16:
            total = (total & 0xFFFF) + (total >> 16)
        c.csum = total
        crc = c.crc
        for byte in data[:crc_len]:
            crc ^= byte
            for _ in range(8):
                crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
        c.crc = crc
        if m == "csum.accum":
            return
        if c.arg1 is None:
            self.warnings.append(f"{m} without a unit.arg1 destination at pc {i.pc:#06x}: no copy")
            return
        if c.arg1_stage != c.stage:
            self.warnings.append(f"{m} at pc {i.pc:#06x} copies through a unit.arg1 latched in an earlier stage")
        copy = data[:crc_len]
        arg1 = c.arg1 & 0x7FFFF         # 19-bit MURAM coordinate (board 2026-12-12: bits 19/20 wrap)
        low = (arg1 - crc_len + 1) if descending else arg1
        source_low = (start - crc_len + 1) if descending else start
        if space is self.muram and low < source_low + crc_len and source_low < low + crc_len:
            self.warnings.append(f"{m} at pc {i.pc:#06x}: overlapping source and destination (order untested)")
        if be:
            self.muram.write(low & 0xFFFFFF, copy[::-1] if descending else copy)
        else:
            for k, byte in enumerate(copy):
                addr = ((arg1 - k) if descending else (arg1 + k)) ^ 3
                self.muram.write(addr & 0xFFFFFF, bytes((byte,)))

    # ---- task control ------------------------------------------------------
    def _end_invocation(self, task):
        """Completion ends the live acquisition context; semaphores it held stay owned."""
        task.sm_held, task.sm_epoch = [], task.sm_epoch + 1

    @staticmethod
    def _foreign(task):
        return task.target() != task.ident()

    def _task(self, c, i):
        m, task = i.m, c.task
        if m in FOREIGN_TASK_OPS and self._foreign(task):
            if self.foreign_task_op is None:
                return self._unimplemented(c, i, f"task.info names TNUM {task.target()}: needs the scheduler model (hw.Fman)")
            return self.foreign_task_op(self, c, i, task.target())
        if m == "task.set_cont":        # 261f: install (PC + disp) mod 0x4000, fall through
            task.installed_cont = i.target & PCMASK
        elif m == "task.set_cont.reg":  # 241f: install code_coordinate(rN)
            task.installed_cont = c.reg(i.b) & PCMASK
        elif m == "task.retrigger":     # 203ff800: arm readmission at the next handoff
            task.retrigger = True
        elif m == "task.retrigger.default_cont":   # 263f003d: also replace the continuation with word one
            task.retrigger, task.installed_cont = True, 1
        elif m == "wait.cont":          # 2e3f: resume at target once the open-DMA count is zero
            task.continuation = i.target & PCMASK
            task.info_flag = 0          # board: r1_window's task.info after wait.cont passes (see Task.info)
            return self._event(WAIT, c, i, continuation=task.continuation, dma_pending=task.open_dma > 0)
        elif m == "park.cont":          # 2e1f: DRD0 = target << 6, park
            task.continuation = i.target & PCMASK
            task.drd[0] = task.continuation << 6
            return self._event(PARK, c, i, continuation=task.continuation)
        elif m == "task.handoff":       # 281ff800: publish the installed continuation in DRD0[31:6]
            if task.installed_cont is not None:
                task.continuation = task.installed_cont
                task.drd[0] = task.continuation << 6
            retrigger, task.retrigger = task.retrigger, False
            if retrigger:
                task.info_flag = 1      # task.info bit 31 (Task.info)
            if not retrigger:
                self._end_invocation(task)
            return self._event(HANDOFF, c, i, continuation=task.continuation, retrigger=retrigger)
        elif m == "task.redispatch":    # 283ff800: live task goes to FPM through its End NIA
            task.info_flag = 1          # task.info bit 31 (Task.info)
            return self._event(REDISPATCH, c, i, nia=task.end_nia)
        elif m == "task.boundary":      # 2c2: payload bits 20..16 (31 = preserve), continuation bits 15..11
            payload = None
            if i.a != 31:
                payload = c.reg(i.a) & 0xFFFF
                task.drd[2] = (task.drd[2] & ~3) | (payload >> 14)
                task.drd[3] = (task.drd[3] & 0x3FFFF) | ((payload & 0x3FFF) << 18)
            task.drd[0] = (c.reg(i.b) << 6) & M32
            task.continuation = (task.drd[0] >> 6) & PCMASK
            task.zero_r30 = True        # r30 is zero at the continuation on every controller
            c.r[30] = 0
            if task.f17 is not None:    # the boundary consumes unit4.f17's pending marker (board)
                task.f17 &= 1
            task.info_flag = 1          # task.info bit 31 (Task.info)
            return self._event(BOUNDARY, c, i, continuation=task.continuation, nia=task.end_nia, payload=payload)
        elif m == "task.complete_cont":  # 2c1f: DRD0 = code_coordinate(rN) << 6, complete the task
            task.continuation = c.reg(i.b) & PCMASK
            task.drd[0] = task.continuation << 6
            self._end_invocation(task)
            return self._event(COMPLETE, c, i, continuation=task.continuation)

    def _nop(self, c, i):
        pass


# Task operations that act on the TNUM task.info's low byte names (board: r6x z4, N9).  The
# other boundaries end the stage as the executing TNUM (board: "the running task still completed
# as its original TNUM", qe-isa-research fman-task-and-unit-state.md; handoff ASSUMED the same).
FOREIGN_TASK_OPS = ("task.set_cont", "task.set_cont.reg", "task.retrigger", "task.retrigger.default_cont", "park.cont")

IMM16 = {  # mnemonic: (operation, immediate in the high half)
    "addhi16": ("add", True), "andhi16": ("and", True), "orhi16": ("or", True), "subhi16": ("sub", True),
    "andnhi16": ("andn", True), "ornhi16": ("orn", True), "andnlo16": ("andn", False), "ornlo16": ("orn", False),
    "addi16": ("add", False), "andi16": ("and", False), "ori16": ("or", False), "xori16": ("xor", False),
    "subi16": ("sub", False), "li16": ("load", False), "lihi16": ("load", True), "linv16": ("loadn", False),
    "linvhi16": ("loadn", True), "xnori16": ("xnor", False),
}
MEM = {  # mnemonic: (bytes, store, flavour)
    "memb.read.s0": (1, False, None), "memh.read.s0": (2, False, None), "memw.read.s0": (4, False, None),
    "memd.read.s0": (8, False, None), "memb.write.s0": (1, True, None), "memh.write.s0": (2, True, None),
    "memw.write.s0": (4, True, None), "memd.write.s0": (8, True, None), "memd.write.upd": (8, True, "upd"),
    "membu.readz": (1, False, "pub"), "memhu.readz": (2, False, "pub"), "memw.readz": (4, False, "pub"),
    "membs.readz": (1, False, "s8"), "mem24.read": (3, False, "24"), "mem24.write": (3, True, "24"),
    "memh4.read": (8, False, "h4"), "ld.sm": (None, False, "sm"), "st.sm": (None, True, "sm"),
    "ld.sm.readz": (4, False, "sm5"), "st.sm.low24": (4, True, "sm24"),
}
OPS = {m: Cpu._mem for m in MEM}
OPS.update({m: Cpu._imm16 for m in IMM16})
OPS.update({m: Cpu._alu3 for m in ("add32", "sub32", "and32", "or32", "xor32", "andn32", "orn32", "xnor32")})
OPS.update({m: Cpu._lane8 for m in ("addlane8", "sublane8", "andlane8", "orlane8", "andnlane8", "ornlane8", "xnorlane8")})
OPS.update({m: Cpu._shift for m in ("lsl32", "lsr32", "asr32", "rol32", "ror32")})
OPS.update({m: Cpu._clz for m in ("clz32", "clz128", "clznot128", "clz128.low16", "clz128.low8", "clz128.high8", "clzclear32")})
OPS.update({m: Cpu._lea for m in ("li24", "lea16.lo", "lea24", "lea24.c5", "lea16.lo.c1", "pcrel24.c2pos", "pcrel24.c2neg")})
OPS.update({m: Cpu._indirect for m in ("ret", "indirect", "callind", "brbitset.ind", "brbitclr.ind")})
OPS.update({m: Cpu._unit for m in (
    "controller.id", "regpair.init", "task.info", "task.info.set_low8", "task.info.set_context.alt",
    "task.info.set_context", "unit4.f17.submit1", "unit4.f17.read32", "frame.icad_a2_ops.read", "frame.icad_a2_ops.set", "task.order.mode", "task.order.read", "task.pram_stage.set", "task.pram_stage.read",
    "frame.port_id", "frame.base", "task.pram_base.read",
    "unit0.f8.result", "unit12.load32", "unit12.store32", "unit12.result", "task.set_end_nia", "task.set_fqid",
    "task.order.set", "csum.init", "crc16.init", "csum.setup", "csum.result", "crc16.result", "unit.arg1")})
OPS.update({m: Cpu._task for m in (
    "task.set_cont", "task.set_cont.reg", "task.retrigger", "task.retrigger.default_cont", "wait.cont",
    "park.cont", "task.handoff", "task.redispatch", "task.boundary", "task.complete_cont")})
OPS.update({
    "not32": Cpu._not32, "select32": Cpu._select32, "bset32": Cpu._bit, "bclr32": Cpu._bit,
    "merge32": Cpu._merge32, "rotmask32": Cpu._rotmask32, "bfins32": Cpu._bfins,
    "bfinsn32": Cpu._bfins, "xfer14": Cpu._xfer_2e5f, "dma.read": Cpu._dma, "dma.write": Cpu._dma,
    "dma.status": Cpu._dma_status,
    "dma.count": Cpu._dma_count, "csum.accum": Cpu._csum_accum,
    "csumcopy.accum": Cpu._csum_accum, "csumcopy.accum.fixed": Cpu._csum_accum, "fill.ff": Cpu._nop,
    "match.set_adbase": Cpu._match, "match.set_gmask": Cpu._match, "keycmp.status": Cpu._match,
    "ccmatch.lookup": Cpu._lookup, "keycmp.run": Cpu._lookup,
})
IMPLEMENTED = sorted(OPS) + ["jmptbl", "(all A0-BF transfers: xfer14, call, cbrz14, cbrnz14, cbrnn14, brbitset14, "
                             "brbitclr14, callbitset14, callbitclr14, retry.sm, brctrl0, brnotctrl0)",
                             "rotxor32/rotxorn32/rotbic32/rotand32/rotor32/rotorn32"]
