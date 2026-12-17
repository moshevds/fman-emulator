"""Per-TNUM task state and the events a controller stage ends with."""
from dataclasses import dataclass, field

from .bus import Memory, Window

# BoundaryEvent.kind values.  The first seven are hardware boundaries; the
# last two are emulator stops after which the same stage can be resumed with
# run_stage(..., resume=True).
WAIT, PARK, HANDOFF, REDISPATCH, BOUNDARY, COMPLETE = "wait", "park", "handoff", "redispatch", "boundary", "complete"
SM_RETRY, STEPS = "sm_retry", "steps"


@dataclass
class DmaRequest:
    kind: str                 # "read": external -> MURAM, "write": MURAM -> external
    external: int             # 64-bit external byte address
    muram: int                # MURAM byte address
    length: int
    data: bytes = None        # write payload when sampled at issue time
    release: bool = False     # 0x5d2 dma.write: release the dma.status region slot at muram


class Task:
    """State that follows a TNUM across controllers (qe-isa-research: docs/fman-task-lifecycle.md).

    General registers are *not* here: they belong to the controller.
    """

    def __init__(self, tnum, port_id=0, entry=None, ic_size=0x100):
        self.tnum, self.port_id = tnum, port_id
        self.continuation = entry          # word PC the next stage starts at (DRD0 >> 6 after a boundary)
        self.installed_cont = None         # hidden continuation of task.set_cont, published by task.handoff
        self.drd = [0, 0, 0, 0]            # FMFP_DRD0..3
        self.open_dma = 0                  # FMFP_TSn[ODC]
        self.dma_queue = []                # DmaRequest, issue order
        self.dma_count = 1                 # length of `configured` transfers (board: 1 byte at stage start)
        self.end_nia = 0
        self.fqid = 0
        self.order = 0                     # task-order channel (task.order.set / .mode, read by task.order.read)
        self.ord = 0                       # FPM_TSn.ORD: bit 0 of task.order.set only (task.order.mode leaves it)
        self.pram_stage = None             # task.pram_stage.set's staged page (None: the FPM-derived value, unmodelled)
        self.icad_a2 = None                # frame.icad_a2_ops.set value (None: read the IC's A2 byte at 0x14)
        self.icad_a2_marker = 0            # bit 31 of frame.icad_a2_ops.read once a set was made (board)
        self.pram_staged = False           # set by task.pram_stage.set; its commit is not modelled
        self.f17 = None                    # unit4.f17: bit 31 pending marker | bit 0 payload (None: never submitted)
        self.retrigger = False             # hidden latch of task.retrigger
        self.ic = Memory(ic_size, 0, f"tnum {tnum} internal context")
        # r26: internal context; r28: frame window; r29: RX controller parameter page.
        self.windows = {26: Window(self.ic, 0), 28: None, 29: None}
        self.info_context = None           # (bits 30..24, bits 15..8) of task.info; default: port id in both
        self.info_flag = 0                 # task.info bit 31: mutable source context (see info())
        self.fca = None                    # FMBM_xFCA of the dispatching port (None: no port; see Cpu._mem/_dma)
        self.info_tnum = None              # TNUM task.info reports if not `tnum` (reset contexts: 0, board)
        self.info_mask = 0                 # bits of task.info replaced by task.info.set_low8/_low14/_context
        self.info_bits = 0
        self.retrigger_pending = False     # another task's task.retrigger, armed while this one was not parked
        self.sm_held = []                  # semaphore regions held by the live invocation
        self.sm_epoch = 0                  # identity of the live invocation
        self.last_event = None             # kind of the boundary that ended the previous stage
        self.zero_r30 = False              # task.boundary: r30 reads zero at the continuation
        self.controller = None             # index of the controller that ran the last stage
        self.dispatches = 0

    def info(self):
        """task.info: TNUM in bits 23..16 and 7..0, source context in the other bytes, with the
        bits a task.info.set_* wrote replacing their originals.  Bit 31 is `info_flag` (board: set on
        a BMI-dispatched task's first stage, 0x83000300 / 0x8c5f0c5f; clear after wait.cont, 0x03000300;
        0 -> 1 across task.boundary, task.redispatch and retrigger + task.handoff, qe-isa-research
        fman-task-and-unit-state.md, which also saw wait.cont set it: when is unknown, ASSUMED never)."""
        high, low = (self.port_id, self.port_id) if self.info_context is None else self.info_context
        tnum = self.ident()
        word = (self.info_flag & 1) << 31 | (high & 0x7F) << 24 | (tnum << 16) | ((low & 0xFF) << 8) | tnum
        return (word & ~self.info_mask) | (self.info_bits & self.info_mask)

    def ident(self):
        """The TNUM task.info reports for this task (its own unless info_tnum says otherwise)."""
        return (self.tnum if self.info_tnum is None else self.info_tnum) & 0xFF

    def write_info(self, mask, value):
        """task.info.after = (before & ~mask) | (value & mask) (board 2026-12-13: set_low8 mask
        0xff; set_low14 and set_context mask 0xffff with value & 0xbfff)."""
        self.info_mask |= mask
        self.info_bits = (self.info_bits & ~mask) | (value & mask)

    def target(self):
        """The TNUM task.set_cont, task.retrigger and park.cont act on: the low byte of
        task.info (board: r6x z4; the docs' "task identity used by later task ops")."""
        return self.info() & 0xFF

    def adopt(self, tnum):
        """Become TNUM `tnum` (park.cont after task.info.set_low8 to a fresh TNUM)."""
        self.tnum, self.info_mask, self.info_bits, self.info_tnum = tnum, 0, 0, None

    def __repr__(self):
        return f"<Task tnum={self.tnum} port={self.port_id:#x} cont={self.continuation} odc={self.open_dma}>"


@dataclass
class BoundaryEvent:
    kind: str
    task: Task
    controller: int
    pc: int                     # word PC of the instruction that ended the stage
    steps: int                  # instructions executed in this stage
    continuation: int = None    # where the task resumes, when the boundary defines it
    nia: int = None             # End NIA handed to FPM (redispatch, boundary)
    retrigger: bool = False     # handoff: the same TNUM is to be readmitted at `continuation`
    dma_pending: bool = False   # wait: False means the task simply stays parked
    payload: int = None         # boundary: the 16-bit DRD2/DRD3 payload, None for `preserve`
    resumable: bool = field(default=False)
