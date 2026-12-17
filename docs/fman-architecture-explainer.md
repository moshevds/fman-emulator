# The FMan Controller RISC and Its Instruction Set

This document gives the best current description of the controller RISC in the
LS1046A Frame Manager (FMan). It is reconstructed from NXP manuals, firmware,
and experiments on an LS1046A rather than from an NXP instruction-set manual.
The instruction names are project names because the original assembler manual
has not been recovered. A trailing `?` marks such a name; it does not by itself
mean that the stated operation is uncertain.

## Fixed hardware overview

FMan is a hardware processing subsystem beside the LS1046A Arm cores. The Arm
cores configure it through memory-mapped registers; they do not execute FMan
Controller instructions. FMan contains the following engines and shared
resources:

| Block | Fixed hardware function | Interface to a controller task |
|---|---|---|
| **FPM** | Allocates TNUMs, dispatches engine stages, tracks readiness, orders and synchronizes tasks, records outstanding DMA, and aggregates events | Starts a controller stage at an action entry and consumes controller boundary operations |
| **BMI** | Manages FMan buffers, internal contexts, port FIFOs, BMan interaction, and frame staging | Creates and consumes frame state in FMan memory |
| **QMI** | Performs queue transactions between FMan and QMan | Introduces dequeue tasks and removes enqueue results |
| **DMA** | Copies data between FMan internal memory and external system memory | Accepts transactions from BMI and from controller DMA operations |
| **Parser** | Executes the hard parse engine and writes the Parse Result | Supplies header types, offsets, checks, and parse state |
| **KeyGen** | Extracts fields, assembles keys, hashes, and calculates FQID, profile, and classifier values | Supplies calculated task and classifier state |
| **Policer** | Executes token-bucket algorithms and maintains profile state and counters | Consumes a selected profile and returns a color-dependent NIA |
| **FMan Controller** | Executes the 32-bit controller ISA and accesses task state, frame context, MURAM, DMA, and special units | Runs one controller stage for a dispatched TNUM |
| **MURAM** | Shared on-chip storage used by all FMan modules | Holds frame buffers, contexts, tables, and controller-visible data |

Parser soft code is a separate instruction engine and does not use the FMan
Controller ISA. KeyGen schemes, Policer profiles, NIAs, and descriptors are
data consumed by fixed hardware; they are not controller instructions.

The LS1046A implements FMan v3 with four controller RISCs, numbered 0 through
3. They share one 64 KiB I-RAM image and have separate execution and register
state. Each RISC executes one controller task stage at a time. The four RISCs
can execute four controller stages in parallel, independently of the four Arm
cores.

## Hardware task graph

The unit scheduled by FPM is a **task**. Each live task has a hardware task
number, or **TNUM**; LS1046A implements 128 TNUM slots. A task may originate at
a BMI port, a QMI dequeue, a hardware event, or an external request. FPM moves
the TNUM between hardware engines.

Each completed engine stage returns a Next Invoked Action (NIA). The NIA names
the next engine and an action within that engine. This forms a directed graph:
there is no fixed Parser-KeyGen-Policer-Controller sequence. Any configured
edge can omit an engine, revisit one, or end the task.

When an NIA selects the FMan Controller, FPM chooses an eligible controller and
starts the action's I-RAM entry. Execution continues on that controller until a
controller boundary operation. Ordinary ALU, memory, and DMA instructions do
not cause a hidden task switch. A boundary may terminate the stage, leave the
TNUM live for redispatch, or select another task action. Exact `0x283ff800` is
a live redispatch boundary: an unconstrained task moved from controller 0 to
controller 1 there when controller 0 was disabled. This is an explicit
instruction boundary, not evidence of arbitrary instruction preemption.

The fixed action interface includes action codes `0x06`, `0x08`, `0x0a`, and
`0x0c`, plus pre/post-BMI, post-transmit, parser-assist, and response actions.
These numbers select controller entry points; their procedures come from the
loaded I-RAM image.

### Example: the v210 program

NXP program 210.10.1 implements controller procedures for custom
classification, host commands, independent mode, header manipulation,
fragmentation, reassembly, and silicon workarounds. This is an example program,
not part of the fixed datapath definition. All 12,851 declared words in the
LS1043 r1.0 package match the I-RAM read from the LS1046A test device.

## Task state and controller state

Every TNUM has hardware state containing:

* execution, pending, parked, stalled, end, error, and dispatch-count fields;
* ordering, order-restoration, and synchronization fields;
* a seven-bit open-DMA count;
* four 32-bit task-data words;
* references to frame internal context, buffers, port, queue, and NIA state.

`FMFP_TSn[INEX]` means that the task is in an execution stage in an engine;
`EXEC` requests an engine execution. FPM dispatches only when the destination
engine reports ready. `FMFP_DRD0` through `FMFP_DRD3` expose the four task-data
words. Controller state instructions can update them. Two confirmed continuation
paths use `DRD0[31:6]`: `park.cont` writes its signed-relative coordinate while
parking, and `task.set_cont` installs a continuation which a later
`task.handoff` publishes in DRD0. DRD0 is not a raw byte PC or a public NIA.

Task status records a Controller-association class. FPM may dispatch an
unconstrained task to any enabled controller. The same external-request TNUM
ran on controllers 0, 1, 2, and 3 when each was the only enabled controller.
For a PortID-derived task, `CTA=00` tells FPM to consult the PortID table; it
does not itself mean constrained. `FMFP_PRC[CPA]=01` and `10` set constrained
PortID status, while `11` sets unconstrained status.

Constrained does not mean physical-Controller pinning on LS1046A. At an
explicit handoff, a constrained PortID task resumed successfully on each of
Controllers 0 through 3 when only that Controller was enabled. It also does
not mean one allocated task per PortID: two receive tasks for PortID 12 can
simultaneously have `INEX=1`, `CTA=00`, and `ORD=0`.

Constraint controls parallel Controller execution. With the first receive task
held in a Controller self-loop, a second constrained task was allocated but did
not begin Controller instructions on another Controller. In five constrained
runs, only one Controller-specific MURAM marker changed. In three unconstrained
runs, both tasks reached markers on two distinct Controllers. The constrained
association is therefore dynamic same-PortID execution affinity; it serializes
Controller execution without fixing which numbered Controller owns the PortID.
Whenever two stages are assigned to one Controller they cannot execute
Controller instructions in parallel because that Controller has one
instruction stream. Other Controllers and fixed engines can run concurrently.

`FMFP_PRC` controls PortID association. The LS1046A experiment changed all 50
PortID states and restored them exactly. The EXTC oracle task remained
unconstrained because EXTC does not carry PortID association. A physical MAC is
not required to create a PortID-bearing task: fixed O/H PortID `0x02` is the
Host Command port, and `0x03` through `0x05` are Offline ports. Those sources
enter through QMI and BMI. The present experiment instead uses an
independent-mode receive PortID and needs no external traffic.

The general registers belong to a controller, not a TNUM. Sentinels in r1
through r25 stayed on controller 0 after task completion and were absent when
the same TNUM ran on controller 1. A direct boundary test likewise preserved
r5=`0x1234` on Controller 0 but exposed Controller 1's local r5 after
migration. Code that can cross redispatch must save live values in task data,
frame context, MURAM, or another shared store.

`wait.cont` releases the Controller without saving the ordinary register file
for the waiting TNUM. In forced same-Controller tests, task 4 overwrote r24
while a receive task waited, and the resumed receive task observed task 4's
exact value. Runs without a forced writer show the native path's register
setup: r4-r7/r10-r15/r20-r23/r30 retain their prior values;
r1/r2/r8/r9/r16/r25 contain entry values; r17 contains updated context;
r0/r3 are zero; and DMA completion clears the live low address in r19.
Unmodified r26-r29 retain their task-visible values. These observations explain
the native path but are not a task-save ABI.

The other selectors are contextual in at least some instruction families. r0
does not retain an arbitrary E3/E9 assignment in the tested path and is zero
after the tested wait/readmission path; r26/r27
do not accept that particular assignment sequence as ordinary destinations.
However, an ordinary three-register add does write r27, after which r27 works
as a MURAM address base. r26 and r28 select frame-related address contexts,
r29 selects the RX Controller parameter page, r30 carries code coordinates,
and r31 selects condition state.

## Synchronization, ordering, and DMA

FPM supplies three independent pieces of hardware state:

* a synchronization queue that holds a sync-requesting task behind older
  syncable tasks;
* per-PortID order definition and later order restoration;
* an open-DMA count in each TNUM, incremented when a DMA transaction opens and
  decremented when it completes.

The Controller accesses task ordering through `task.order.set` and
`task.order.read`. The two register-source forms retain the source register's
low two bits; source bit 0 directly
sets or clears the `ORD` bit in that TNUM's `FMFP_TSn` status word. Native
ordering-barrier paths use `encoding=op7` before
`wait.cont`. The retained second bit and the hardware distinction between the
operation-7 and operation-31 forms are not yet identified. An immediate form
sets the two-bit channel without directly changing `ORD`.

The open-DMA count lets FPM qualify an engine transition or task termination
against outstanding transfers. It does not imply that issuing a DMA operation
automatically unschedules the controller. In the hardware DMA probes, the DMA
operation completed and later sequential PC witnesses executed in the same
test path. No ordinary DMA instruction has demonstrated an implicit controller
switch. A switch has been observed at the explicit `0x283ff800` redispatch
boundary.

### Software DMA Semaphore

NXP release notes name controller instructions `ld.sm` and `st.sm` and call the
feature Software DMA Semaphore. Their v210
encodings are the direct-memory suboperation-4 family. The program contains 285
semaphore loads and 306 semaphore stores; every load is paired with a B7DF
retry branch. LS1046A hardware establishes the full 32-bit MURAM mechanism:
`ld.sm` loads and acquires hidden semaphore ownership, `st.sm` stores and
releases it, and B7DF retries an acquisition that has not completed. Replacing
only `st.sm` with an ordinary store preserves the visible write but leaves the
next `ld.sm` retrying. Ownership survives exact `281ff800` task completion: a
semaphore acquired by TNUM 5 still blocks TNUM 4 at the same address. The lock
address is resolved at 32-byte granularity in MURAM: scalar addresses in the
same aligned region contend for one semaphore, while the next region can be
acquired independently. Owner representation, other key attributes, capacity,
and arbitration remain to be decoded.

Semaphore synchronization is shared by the controller execution units. TNUM 5
acquired on controller 0 while synchronized TNUM 6 was admitted for controller
1. TNUM 6 remained live but did not reach its `ld.sm` until TNUM 5 exited. The
experiment did not monitor its two-word prologue, so it does not place the gate
more precisely than that. With `st.sm`, TNUM 6 then acquired in one load on
controller 1. With the ordinary-store encoding, it ran on controller 1 but
remained in the retry loop. This distinguishes shared synchronization state
from controller-local register state and shows that task completion alone does
not unlock the semaphore.

The store address is not the release key. In one live critical section,
acquiring at MURAM `0x200` and executing `st.sm` at adjacent `0x204` writes
only `0x204` but still releases the ownership needed to reacquire `0x200`.
`st.sm` is thus an addressed scalar store plus release of the live context's
current semaphore. A later invocation with the same TNUM cannot reproduce that
release after the acquiring task has already completed.

The load and store addresses therefore serve different purposes. `ld.sm`
selects a semaphore by the containing 32-byte MURAM region and performs its
scalar load. `st.sm` performs its scalar store at the encoded address and
releases the live context's current acquisition; its address need not be in the
acquired region.

The ISA also contains alternate word encodings `ld.sm.readz` (formerly `ld.sm.s5`) and `st.sm.low24`.
Cross-Controller tests show that `ld.sm.readz` acquires and blocks in the same
ownership domain as `ld.sm`, while `st.sm.low24` releases that ownership and
admits the blocked task like `st.sm`. The alternate load publishes ordinary
value predicates where `ld.sm` preserves them, so the load encodings are not
semantic aliases. `st.sm.low24` retains the old memory high byte while
replacing only the low 24 bits; ordinary `st.sm` replaces the whole word.

The distinct suboperation-2 doubleword store does not release `.sm` ownership
and preserves p0/p1/p2/p3/p10/p11. Its separate encoding is not explained by
those observable effects.

FPM also exposes global synchronization to host software. On LS1046A, an Arm
core sets `FMFP_EXTC[INV0]` and waits for FMan to clear it. NXP specifies this
flow for synchronized custom-classifier table replacement. It is distinct from
the Controller `.sm` primitive: hardware completed INV0 while TNUM 5 held an
`.sm` semaphore, and TNUM 4 remained unable to acquire that semaphore
afterward. The host request orders or quiesces work; it does not release
firmware semaphore ownership.

Arm does not participate directly in the known `.sm` ownership protocol. No
Arm acquire, release, or DMA-CAM ownership operation has been identified or
confirmed. An Arm core can coordinate indirectly by writing request data,
triggering a mapped external-request task, and waiting for acknowledgement.
That FMan task can acquire and release `.sm` ownership during its own live
invocation. The request delegates the critical section to FMan; it does not
make the Arm core a semaphore owner.

The backing implementation changed with the hardware generation. NXP labels
FMan-v2 firmware families according to whether they include Software DMA
Semaphore support, and documents a MURAM-backed table for the P4080 version.
On LS1046A FMan-v3, the DMA block reports 32 CAM entries and a zero legacy
backing-table base. The controller instructions remain the firmware-visible
interface; the table/CAM implementation is fixed hardware and platform setup.

The same release history names `MTSPR`, which reads a special register called
`TSR` for timeout decisions. Its encoding has not been isolated.

## Program and instruction representation

The controller uses fixed-width, big-endian 32-bit instruction words. There is
one instruction per executable word. The firmware contains no 16-bit
instructions, variable-length instructions, or literal-extension words.

The host loader addresses instruction RAM in bytes and advances by four bytes
per word. The controller PC addresses instruction words. On the LS1046A the PC
is a 14-bit ring:

```text
word PC range:   0x0000 .. 0x3fff
byte address:    load_base + 4 * word_PC
PC arithmetic:  modulo 0x4000
```

The live program occupies words 0 through 12,850. Words 12,851 through 16,383
contain `0xffffffff`. In the tested instruction positions, `0xffffffff`
executes sequentially and has no visible register or memory result. The
disassembler calls it `fill.ff`.

Control instructions divide into ordinary direct transfers and **companion**
transfers. A companion transfer executes `PC+1` once and then jumps. Its
non-companion sibling jumps without executing `PC+1`. This is an instruction
property, not a general delay slot.

The high byte provides a useful first division of the encoding space:

| Region | Main contents |
|---|---|
| `00`-`17` | direct loads and stores |
| `20`-`2f` | task and scheduler control |
| `40`-`7f` | DMA, pipeline, peripheral, and task-state operations |
| `90`-`bf` | direct, conditional, and indirect control |
| `c0`-`cf` | code-address construction and bitfield transforms |
| `d0`-`ff` | integer ALU, tests, immediates, shifts, and bitfields |

These are regions, not a single uniform major-opcode format. Field roles vary
between instruction families.

## Registers

Instruction formats contain five-bit selector fields with values 0 through 31.
This document writes those values as `r0` through `r31` because the original
NXP names are not known. Hardware establishes r1 through r25 as 32-bit,
controller-local general registers. The remaining selectors name contextual or
special state in at least some instruction families; they are not a uniform
extension of the GPR file.

The mapped special cases are:

* **r0** is initialized to the executing Controller ID at fresh independent-
  mode receive dispatch, explicit-handoff readmission, `task.boundary`, and
  tested Controller-action redispatch. Each transition discards an incoming
  scalar even when execution stays on the same Controller. After dispatch,
  ordinary ALU instructions can overwrite r0 and memory operations can use it
  as a MURAM byte-address base.
* **r1-r25** can all hold ordinary MURAM byte addresses. A single LS1046A
  campaign loaded the same address into every register in this range and all
  25 direct word loads reached the staged MURAM word.
* **r25** in the classifier-lookup encoding selects the classifier special
  context. It does not name ordinary visible r25 storage in that use.
* **r26** in the address-register field selects the current frame's internal
  context. Offset `0x0c` is AD and offset `0x18` is CCBASE.
* **r27** is writable through the ordinary three-register ALU path and can hold
  a MURAM byte address. A fresh independent-mode receive task loads r27 from
  offset zero of its current Controller parameter page, the documented
  Independent Mode Register. With GBL enabled this is `0x20000000`; clearing
  GBL makes entry r27 zero. After assigning `0xc0`, direct word reads through
  r27 return the staged MURAM word.
  Bit 29 of the live r27 value also acts on DMA: `dma.read`/`dma.write` to
  DRAM were coherent with the CPU's data cache only when r27 was `0x20000000`
  at the request (FHW-393; that this is a snoop attribute is inferred).
  It is Controller-local live state: assigned values survive same-Controller
  handoff but do not migrate with the TNUM.
* **r28** in the address-register field selects the current frame/header
  window after a frame-window setup instruction. In a live frame it is also
  readable as a 256-byte-aligned scalar base. `merge32 rD, rS, r28, 24, 0` (formerly `merge8 rD, r28, rS`) replaces
  that base's low byte with `rS & 0xff`, producing an ordinary address that
  accesses the same current-frame bytes.
* **r29** is the current RX Controller parameter-page base. Direct spills
  followed a configured page move from `0x21a00` to `0x21c00` in two nine-task
  live-frame campaigns. Ordinary `read32` through r29 then returned three exact
  parameter-page words at displacements `0`, `4`, and `0x0c`. Its task-visible
  value continues across same- and cross-Controller handoff.
* **r30** is the main code-coordinate and continuation register. Calls and C2
  write it, indirect control consumes it, and ordinary operations can save,
  restore, and overwrite it. When selected by a direct-memory instruction it
  is also an ordinary scalar MURAM byte-address base.
* **r31** is the 32-bit packed status/predicate register (`p[k]` at bit `31 - k`,
  with bit 0 / `p[31]` hardwired to `1` on read). In conditional transfers,
  register-bit fields select its predicates. In ordinary ALU instructions with
  a non-`r31` destination (as well as port B of 3-register ops, `add32`/`sub32`,
  `cmp32`, and direct-memory bases `[r31 + displacement]`), `r31` supplies
  scalar zero. When a non-arithmetic D-family ALU instruction targets `r31`
  (`c == 31`, including `and32`/`or32`/`xor32`/`xnor32`/`andn32`/`orn32`,
  `not32` `D7`/`DD`, `select32`, `bset32`/`bclr32`, plus bitwise 16-bit
  immediates and `not32` `EE4` with `a == 31`), port A reads the packed 32-bit
  status word. Non-`discard` writes
  whose destination is in bits `10..6` (3-register ALU, `not32` `D7`/`DD`,
  `select32`, shifts/rotates, `bset32`/`bclr32`, `clz*`, `merge*`, `rotmask32`)
  or `imm16`/`not32` `EE4` (`a == 31`) update `p[0..30]` (pre-transform on
  3-register ops; `p[16..30]` when `{publish}` drives `p[0..15]`), whereas
  bits-`15..11` destination forms (`lane8`, `bfins*`, `rotcombine`,
  `not32` `F64`, memory loads) drop writes to `r31`.

E3 assignment attempts with selectors 26 and 27 also leave the ordinary value
path and affect external-request state. r26 and r28 retain their task-visible
internal-context and frame-base coordinates across Controller migration, but
that does not reveal whether FPM stores them or reconstructs them at admission.
r30 and r31 retain their distinct link and predicate/zero roles; those roles
coexist with the address behavior rather than defining separate registers.

D8C0 demonstrates why selector fields must be described separately. In its
bits20..16 input field, selectors 0, 26, 27, 28, and 29 all return the executing
Controller ID at the raw receive vector and at an intercepted Controller action
entry. The same numeric values have different established roles in D8C0's
second-source/result fields and in memory-address fields. The architecture has
five-bit operand namespaces, not one homogeneous 32-entry GPR file.

Three-operand ALU instructions normally use this layout:

```text
31              21 20    16 15    11 10     6 5       0
+-----------------+--------+--------+--------+---------+
| operation       | input  | source | result | variant |
+-----------------+--------+--------+--------+---------+
```

Two-operand and in-place forms reuse the same five-bit field positions. Memory
instructions use bits 20..16 for the value register and bits 15..11 for the
address register or context register.

## Integer and bitfield operations

Integer arithmetic is scalar and 32 bit. Arithmetic results wrap modulo
`2^32`. The instruction set provides:

* add and subtract, with register and immediate forms;
* AND, OR, XOR, AND-NOT, and complemented forms;
* logical left and right shifts;
* arithmetic right shifts;
* variable shifts using the low five bits of a register;
* selected-bit set and clear;
* compare, equality, and non-storing logical tests;
* count-leading-zero in a form that returns `4 * clz32(value)`;
* contiguous and circular bitfield extract, merge, and insert.

The main immediate-building operations are:

```text
E3:  register = imm16 << 16
E9C: register = register | imm16
E94: register = register & imm16
E04: register = register + (imm16 << 16)
E1C: register = register | (imm16 << 16)
```

The E8-EB major-0x3a table supplies 16-bit add, add-with-carry, AND, OR, XOR,
load, test, and equality operations. Its selector uses neighboring spellings
for condition-only, value-only, and value-plus-condition forms. Confirmed
examples are `tstaddi16`/`addi16`, `tstadci16`/`adci16`/`adci16c`,
`tstandi16`/`andi16`, `tstori16`/`ori16`/`ori16c`, and
`cmpeqi16`/`xori16`/`xori16c`. The condition forms publish carry, zero, and
result sign as appropriate; the tested OR/XOR forms clear carry. `tstimm16`
ignores the register and publishes conditions from the zero-extended
immediate. Every selector from `00` through `1e` has a scoped LS1046A value or
operation-class result. The 21-selector completion campaign also classified
C/Z/N for every selector it covered.
Selectors `00`, `04`, `08`, `0c`, `10`, and `14..1c` preserve the measured
register and conditions and are treated as reserved, not as general no-ops.
E4-E7 supplies `subhi16` high-half subtraction and `andnhi16` high-half
AND-NOT. Both preserve the six established arithmetic predicates.

F0-F3 instructions apply an 8-bit immediate to one byte lane of a 32-bit
register. Lane zero is bits 31..24 and lane three is bits 7..0:

```text
constant = imm8 << (8 * (3 - lane))
result   = source OP constant
```

The known operations are add, AND, and OR. These are scalar lane operations,
not SIMD.

C8-CF, F4-F7, F8-FA, and FB contain the denser extraction and insertion
machinery used for packet fields. F8-FB is one complete rotate-and-circular-
insert format with register and five-bit immediate source modes. It preserves
the six established predicates. Several C8 selector details
remain to be named. F4 is the complete `sublane8` matrix: bit 23 optionally
subtracts incoming p0 as borrow, while bits 22 and 21 independently select
scalar write and predicate publication. F0 is the symmetric `addlane8`
matrix, with bit 23 adding incoming p0 as carry. F4
selector 0A is `andnlane8`, which clears an immediate mask placed in one byte
lane. Arithmetic bit 10 is an ignored encoding alias in both F0 and F4; it is
not an increment, decrement, or byte-order transform control. Selector 12 is a two-register 32-bit complement. All three preserve the
six established predicates, and every acquired F4-F7 word now has an explicit
value equation. C8 selector `0x18` with a
zero raw low field is exact: `merge32 destination, low8_source, high24_source, 24, 0` (formerly `merge8`)
copies bits 31..8 from one register and bits 7..0 from another. The FE
external-hash path uses it to turn a parser-result byte offset into a
current-frame address. The general C8-CB `merge32` form selects an inclusive
circular interval from one source and the complementary bits from another.
All 1,024 even-bit endpoint pairs match this equation on LS1046A; `r31`
supplies scalar zero in either tested source field. CC-CF rotates a source
register and retains an interval using the same endpoint encoding.
`rotmask32` embeds the rotate count; the register-count `rotmask32` form reads
it from the low five bits of another register.
The entire immediate-form field domain and representative register counts and
mask geometries, including wrapped and full-width masks, have been executed on
LS1046A.

The same interval encoding drives two groups that no acquired firmware uses
beyond one word. `84`-`8F` rotate a source, keep the interval (complemented
when bit 0 is clear) and XOR it into (`rotxor32`), clear it from (`rotbic32`)
or OR it into (`rotor32`) the destination. `FC`-`FF` (`bfinsn32`) is `bfins32`
applied to the complemented destination. Both have complete hardware field
domains. No multiply instruction exists in any of these blocks.

Other acquired FMan firmware adds ten bounded FB transform shapes. Hardware
tests identify four contiguous register-sourced bit-field inserts and six
one-bit Boolean inserts. Bits 20..16 are a source register in the four
multi-bit forms. Each one-bit form consumes one fixed bit of that source slot
and canonical encodings zero the other four; bits 15..11 select the destination
in both groups. Two adjacent controls
absent from acquired firmware also execute on LS1046A. Across the complete
eight-control immediate sequence, destination byte bits 7..0 receive
`i4 i4 i4 i3 i2 i1 i0 0`. These are bit-field operations, not instances of a
generic frame-window operation.

## Conditions

Conditions live in the 32-bit packed status/predicate register **r31**, where
bit `31 - k` holds predicate `p[k]` and bit 0 (`p[31]`) reads as `1` (the
unconditional predicate). In ordinary ALU instructions targeting another
register (`c != 31`), port B (`b == 31`), `add32`/`sub32`, `cmp32`, and
direct-memory operations, `r31` supplies scalar zero. However, bitwise ALU
instructions targeting `r31` (`a == 31` and `c == 31` on `and32`/`or32`/`xor32`/
`xnor32`/`andn32`/`orn32` and `bset32`/`bclr32`, even with `{discard}`, as well
as bitwise 16-bit immediates on `r31`) read the packed 32-bit status word on
port A, and non-`discard` scalar writes to `r31` (including `add32`/`sub32`,
using the untransformed ALU result) write bits `31..1` into `p[0..30]`. When
`{publish}` is also set on a write to `r31`, predicate publication drives
`p[0..15]` while the scalar result writes `p[16..30]`. In a conditional-transfer
word, the normal register-bit fields select one of its predicates.

In `cmp32`, register index 31 instead supplies constant zero as a scalar source.
This is confirmed with the index in both source positions. It accounts for 126
v210 branch producers and allows them to be read normally as compare-to-zero
operations. The rule is local to `cmp32`; the same index selects hidden
predicate state in a branch word and has other special behavior in other
instruction families.

Exact `cmp32` publishes this predicate set:

| r31 bit | comparison predicate |
|---:|---|
| 31 | unsigned less-than, equivalently subtraction borrow |
| 30 | equal |
| 29 | raw subtraction result bit 31 |
| 28 | equal or raw subtraction result bit 31 |
| 21 | signed less-than-or-equal |
| 20 | signed less-than |

It also publishes a zero-in-either-halfword predicate at bit 27, low-16 zero at
bit 26, result bit 15 at bit 25, low-8 zero at bit 24, current signed overflow
at bit 23, sticky signed overflow at bit 22, a zero-in-any-byte predicate at
bit 19, result bit 0 at bit 18, and exact-result-`0x80000000` at bit 16. Sticky
overflow retains earlier overflow across following compares and logical
publications, and can be cleared directly via status-register RMW on `r31`
(e.g. `andn32 r31, r31, mask` with `mask = 0x00400000` without `{publish}`).

This layout is the general condition-result interface, not a `cmp32`-only
layout. A 2,208-execution ALU campaign finds 21 condition-publishing families.
For 19 of them, independently known input and operation equations predict all
201 observed predicate values exactly. Addition uses bit 31 for carry,
subtraction uses it for borrow, and shifts use it for the last shifted-out bit.
Logical operations clear that predicate.
Subtraction and comparison use bits 21 and 20 for signed less-than-or-equal and
less-than, while logical, addition, and false-path conditional `sub32` forms
clear them. The result-reduction predicates at bits 27 through 24, 19, and 18
use the transformed result across register, immediate, lane, shift, and
non-storing test forms, while bit 16 (`p15`, exact-result-`0x80000000`) is
evaluated on the untransformed 32-bit ALU result before any result transform
(`bitrev8`, `bswap`, `lsr1`, etc.), and is always cleared by memory
read-and-publish forms (`mem*.readz`, `ld.sm.readz`).

Equality-immediate comparison uses XOR as its internal result. In other words,
`cmpeqi16 r, imm` still tests equality because `r ^ imm` is zero exactly when
the values are equal, but branches on sign, bit 15, bit 0, or zero bytes see
properties of the XOR value. Non-storing AND, OR, and XOR tests behave the same
way: they publish conditions from the logical result without storing it.

Current overflow and sticky overflow are distinct. A condition-producing
logical operation clears current overflow but leaves sticky overflow intact.
An overflowing subtraction sets both. Selector 14 is reserved or
constant-clear for scalar result publication: it remained clear after all 88
tested scalar ALU families and across a focused 48-result comparison search.
No independent set source is known, so a fixed-function unit may still use it
as a non-scalar status condition.

LS1046A also implements the selector-16 set/clear branch pair used by older
FMan startup firmware. Selector 16 is set at the native reset startup decision,
including when the later state-read/zero-test replacement is removed. It is
clear in ordinary external-request task contexts. A pre-prologue trace shows
that it is set on controller 0 and clear on controllers 1-3. `controller.id`
returns those exact indices, and the later explicit zero test reproduces the
same split. The predicate lets one controller perform primary initialization
while all four execute the common reset entry.

The signed predicates remain correct when subtraction overflows; they are not
aliases of raw result sign. D860 addition publishes carry, zero, result sign,
and zero-or-sign through bits 31, 30, 29, and 28 respectively. A predicate
bit's interpretation therefore belongs to its producer class. Logical tests,
immediate tests, and lane operations also publish selected predicates, while
other arithmetic variants preserve the previous condition state.

## Memory model

Controller code works with five distinct storage domains:

1. the 64 KiB controller instruction/configuration memory;
2. shared FMan MURAM;
3. the current frame's internal context and buffered header data;
4. per-TNUM task data and pipeline state;
5. external system memory reached through FMan DMA.

Peripheral registers and classifier-key state are additional special address
contexts.

The direct-memory format contains direction, an access shape, a semantic
suboperation, a value register, an address register, and an 11-bit byte offset:

```text
31  29 28 27 26 25 24  21 20    16 15    11 10          0
+-----+--+--+-----+------+--------+--------+--------------+
| 000 |D |0 |shape|subop | value  |address | byte offset  |
+-----+--+--+-----+------+--------+--------+--------------+
```

`D=0` loads and `D=1` stores in every acquired executable form. For the basic
and software-semaphore suboperations, shape codes select 1, 2, 4, or 8 bytes.
Shape is not a universal width: another suboperation uses shape 3 to load two
zero-extended halfwords. Memory order is big-endian.

* Byte and halfword loads zero-extend.
* Signed-byte and unsigned-halfword-pair suboperations are also available.
* Byte and halfword stores use the low 8 or 16 bits of the source register.
* An 8-byte load writes two consecutive 32-bit registers.
* An 8-byte store reads two consecutive 32-bit registers.
* Frame-context addresses align down to the access width.
* One store form replaces the low 24 bits while preserving the leading byte.
* Additional suboperations provide an 8-byte store, a word load, and a word
  store whose visible behavior matches the basic forms but whose hidden effects
  remain unresolved. Exact instances from older FMan firmware execute on the
  LS1046A.

The address field selects a register. For r1-r25 and assigned r27, the effective address is the
natural-width alignment of the register's MURAM byte address plus a signed
11-bit displacement (`-1024..+1023`); all 25 registers have been checked on
LS1046A, with displacement boundaries and alignment ordering checked through
r3 and store symmetry checked through the 8-byte paired form. r27 has a scoped
word-read check at address `0xc0`; r0 also forwards a computed MURAM byte
address in a same-task chain. Some
registers contain implicit task context
rather than an ordinary MURAM address: r26 is the current-task internal-context
base, r28 is the current-frame window, and r29 is the RX Controller parameter-page base.
`merge32` (`high_trim=24, low_bound=0`, formerly `merge8`) bridges implicit frame addressing and ordinary register addressing by
turning the aligned scalar r28 frame base and a register byte offset into an
ordinary register-held frame address.

Current-frame loads and stores access bytes already staged in FMan memory.
They do not themselves receive a packet or start a DMA transaction.

## DMA, peripheral, and classifier operations

The controller has explicit instructions for copying between external memory
and MURAM. In ordinary 0x5x forms, bits 20..16 select the first register of a
64-bit external byte-address pair and bits 15..11 select a scalar MURAM byte-
address register:

```text
external_address = (uint64_t(rN) << 32) | rN+1
```

Acquired firmware uses even pair bases. The LS1046A campaign exercised r4:r5,
r10:r11, r18:r19, and r24:r25. Odd bases did not behave as ordinary adjacent
address pairs.

| Project spelling | Direction | Bytes |
|---|---|---:|
| `dma.status pair, base, displacement` | look up or acquire an external source region; publish a four-byte result to MURAM | 4 |
| `dma.read pair, muram, 1` | external to MURAM | 1 |
| `dma.write pair, muram, 1` | MURAM to external | 1 |
| `dma.write pair, muram, 2` | MURAM to external | 2 |
| `dma.write pair, muram, 4` | MURAM to external | 4 |
| `dma.read pair, muram, 8` | external to MURAM | 8 |
| `dma.write pair, muram, 32` | MURAM to external | 32 |
| `dma.write pair, muram, 64` | MURAM to external | 64 |
| `dma.read pair, muram, configured` | external to MURAM | configured |
| `dma.write pair, muram, configured` | MURAM to external | configured |
| `dma.read pair, muram, 256` | external to MURAM | 256 |
| `dma.write pair, muram, 256` | MURAM to external | 256 |
| `dma.read pair, muram, 8, displacement` | external address pair to MURAM base plus displacement | 8 |

`dma.count count {raw20_16=aux}` sets the configured length to
`(r[count] & 0xff) + 1` bytes. `dma.count byte_count` is the immediate form;
acquired code uses it for 64- and 256-byte transfers. The setting remains active
for consecutive configured transfers before a wait. In the tested same-task
continuation after `wait.cont`, configured writes used 16 bytes regardless of
the preceding count. Reprogram it after a wait when a different length is
required. It does not alter the fixed-width forms.

The DMA instructions use byte addresses. Reads and writes operate at exact
unaligned addresses on both sides and can cross natural boundaries. Controlled
tests cover fixed reads of 1, 8, and 256 bytes; fixed writes of 1, 2, 4, 32,
64, and 256 bytes; and configured transfers of 2, 8, 16, and 64 bytes. A
controlled `dma.write pair, muram, 256` copies exactly the selected
256 MURAM bytes and preserves both MURAM and every external byte after the
range. The address-pair high half was zero in these tests. BMI submits its own
transfers to the same fixed DMA engine.

`wait.cont` is the controller's asynchronous execution boundary. It suspends
forward execution and records a signed word-relative continuation. A pending
DMA resumes at that continuation only after the destination bytes are visible
and the task's open-DMA count has reached zero. The suspended task releases
its Controller: with only Controller 0 enabled, another task entered execution
while the waiting receive task still had ODC 84. Completion ordering was
measured on all four Controllers. If no completion is pending, the task stays
parked. The instruction does not encode the DMA channel or event; preceding
task and special-unit state supplies that context. The resumed continuation
begins with comparison-predicate selectors 0-13 and 15 clear. Code therefore
publishes a new comparison result
after the wait before branching on those predicates. At least three requests
can be submitted before one `wait.cont`; all three destination effects are
visible at the continuation. `dma.status` is the historical name for a
source-region lookup/acquisition operation. It writes one four-byte result at
its MURAM base plus the encoded displacement. A new acquisition sets bit 29
and returns a `0x40`-spaced handle; a hit returns that handle without bit 29.
Explicit `dma.count` changes the source-region grouping. In the isolated
clean-boot receive context, 64 handles (`0x000` through `0xfc0`) were issued;
further new sources returned `0x50000000`. `wait.cont` and tested reads or
writes did not release capacity. Older native-context results include
`0x900000c0`; the additional high flags and any descriptor-dependent effects
remain unresolved. The instruction's only direct MURAM write in the isolated
tests is its four-byte result. The earlier 16-byte low-MURAM change was
receive-frame staging before the controlled stop, not this instruction's
side effect.

C6 is a compact address constructor with a fixed destination:

```text
li24.r30 immediate        r30 = zero_extend(immediate[23:0])
```

Unit 12 uses ordinary scalar byte addresses to load or store words in the
FMan-local space. That space includes MURAM and the internal FPM, DMA, IRAM,
Parser, and BMI register regions visible to the Arm cores. The raw word
`7362f300` is `unit12.store32 r2, r30`; in the external-request service it
writes r2 to the FMFP_EXTC address loaded by the preceding C6 instruction.
The load has one visible address field and a duplicated `address_mirror`
field. An owned coherent DDR bus address returned zero rather than the value at
that address, falsifying a general system-bus-load interpretation. External
memory transfers use another mechanism or a separately configured aperture.

The classifier uses a specialized instruction pipeline:

1. an FB instruction selects and aligns a frame-header window;
2. typed loads extract protocol fields;
3. `match.set_adbase` loads the descriptor's 24-bit Action Descriptor Base;
4. `ccmatch.lookup shape, source` compares the shaped source key;
5. the common classifier continuation publishes the matching or final mismatch
   action descriptor through r0;
6. the selected action descriptor determines the next result or NIA.

For the confirmed native forms, prepared key widths are 1, 2, 4, 6, 8, and 16
bytes. Exact and changed-key LS1046A tests select the expected table entry in
14/14 cases. For the eight-byte form, the key is the direct big-endian r8:r9
byte sequence. Separate omission tests isolate the initializer and lookup
dependency, while pre-lookup checkpoints separate initialization from later
action-address publication.

This machinery explains why some register selectors refer to special-unit
contexts rather than ordinary integer storage.

## Control flow

### Direct transfers

B7FF is the basic unconditional direct transfer:

```text
target = (PC + raw[13:0]) mod 0x4000
```

It skips `PC+1`. Positive, negative, long-distance, and wraparound transfers
all use this equation. Raw bits 15..14 do not contribute to the target.
Default instruction syntax omits them: the assembler stores signed 16-bit
`target - PC`, and the execution unit masks this to 14 bits. All four high-bit
values are hardware-tested aliases with the same forward and backward
targets, preserved `r3`–`r25`, and preserved carry, zero, and negative branch
conditions. Alternate encodings disassemble as `xfer14.alias raw15_14,
target`, retaining the known operation while exposing the ignored bits needed
to preserve their exact words.

Related direct forms differ in companion execution:

| Form | `PC+1` behavior | Transfer |
|---|---|---|
| `B7FF`, `BFFF` | skipped | direct |
| `A7FF`, `AFFF` | skipped | unconditional call with `r30=PC+2` |
| mode-0 `97` / `jmptbl index, table, 2` | skipped | `table + 2 * (index & 1)` |
| mode-1 `97` / `jmptbl index, table, 4` | skipped | `table + 2 * (index & 3)` |
| mode-2 `97` / `jmptbl index, table, 8` | skipped | `table + 2 * (index & 7)` |
| mode-3 `97` / `jmptbl index, table, 16` | skipped | `table + 2 * (index & 15)` |
| mode-4 `97` / `jmptbl index, table, 32` | skipped | `table + 2 * (index & 31)` |
| mode-5 `97` / `jmptbl index, table, 64` | skipped | `table + 2 * (index & 63)` |
| mode-6 `97` / `jmptbl index, table, 128` | skipped | `table + 2 * (index & 127)` |
| mode-7 `97` / `jmptbl index, table, 256` | skipped | `table + 2 * (index & 255)` |
| modes 0–7 `93` / corresponding `jmptbl ... {next}` | executed once | `table + 2 * (index & (entries-1))` |
| `B3FF`, `BBFF`, `2E5F` | executed once | after companion |
| `A3FF`, `ABFF` | executed once | unconditional call with `r30=PC+2` after companion |

The `97` family provides two- through 256-entry computed jumps.
Bits 20..16 name the index register. Mode `m` uses its low `m+1` bits, giving
table sizes from two entries in mode 0 through 256 entries in mode 7. Entries
are two instruction words apart and can contain ordinary instructions. The
acquired reference firmware uses modes 1 through 4.
At word 1813, `jmptbl r18, table, 4` selects one of four direct miss-action stubs.

The `93` family uses the same mode, register, index-mask, and table-stride
fields, but executes the word at `PC+1` exactly once before entering the
selected table entry. Modes 0 through 7 provide companion tables of 2 through
256 entries.

Exact `2E5F` is an unconditional companion transfer, not a predicate branch.
It uses the low-14 source-relative target equation and ignores encoded bits
15..14. Its companion applies once before the selected target.

The A/B region is one register-bit transfer family. Mapped forms consume
ordinary register bits or hidden predicates representing compare relations,
zero/nonzero, carry/borrow, result sign, and zero-or-sign. They use the same
14-bit PC ring:

```text
target = (PC + sign_extend(raw[13:0])) mod 0x4000
```

Bits 15..14 are ignored. B0/B8 execute `PC+1` as an explicit companion on
both paths; B4/BC skip its architectural effect when the branch is taken.
A0/A8 and A4/AC use the same behavior and additionally write `r30=PC+2`
whenever the instruction executes, including a false condition. The remaining
fields select the register or hidden predicate and tested bit. The assembler
uses `brbitset14`/`brbitclr14` for B and `callbitset14`/`callbitclr14` for A.
When both selector fields are 31, the condition is bypassed: A3/AB and B3/BB
always transfer with a companion; A7/AF and B7/BF always transfer directly.

With r31 and raw selector field 30, the branch consumes `ld.sm` acquisition
status. Pending acquisition sets selector 30 and successful acquisition clears
it. v210 uses B7DF, the direct branch-on-set form, as `retry.sm`; B3DF, BBDF,
and BFDF follow the same companion/direct and set/clear equations in hardware.

Arithmetic instructions publish and consume part of this condition state.
D860 addition publishes unsigned carry, zero, and negative. E8C is the paired
add-immediate-with-carry operation and consumes the incoming carry, which lets
microcode implement multiword address and counter additions. Exact E96 in the
external-hash compare path stores `r0 & 0x10` and publishes zero from the
stored result. These conditions are hidden controller state rather than a
normal packed status register: attempts to read r31 as an ordinary register do
not expose them.

Predication is also available inside the ALU. The acquired D0-D3 operations
can add a register only when predicate 0, 1, or 7 is clear, or select between
two registers according to predicate 1. This permits small conditional value
updates without a control transfer. The predicate-1 conditional add publishes
conditions for its computed result; the other acquired predicated operations
preserve the tested condition state.

Eight A/B major forms test one bit in an ordinary register and use the same
modulo-low-14 source-relative word target:

```text
31          26 25        21 20        16 15                 0
+--------------+------------+------------+-------------------+
| A0-AF / B0-BF| bit code   | register   | -- | delta14    |
+--------------+------------+------------+-------------------+
bit = 31 - bit_code
```

`B0` branches when the bit is set and executes `PC+1` as a companion on both
paths. `B4` branches directly when the bit is set. `B8` is the companion form
for bit clear, and `BC` is the direct bit-clear form. A0/A4/A8/AC apply the
same respective operations while writing the PC+2 call link to r30. The branch
decision of a companion form is captured before its companion executes.

LS1046A tests cover all four A and B modes, ordinary registers r3-r9 and
r16-r24, bit indices 0, 7, 15, and 31, both selected-bit states, and the
r31/raw-selector-31 unconditional aliases. On a taken direct form, the trace unit can still
report `PC+1` once although that instruction's register effect is absent.
Trace-PC visibility therefore records fetch or issue activity and must not be
used as proof of instruction retirement.

B7DF is the ordinary direct branch-on-set through r31 predicate selector 30,
which `ld.sm` sets while acquisition is pending. It either falls through or
transfers back to the associated load. v210 primarily uses a self-retry loop;
the three extended cases execute one value operation between load and retry.

### Indirect transfers and continuations

Code addresses are 14-bit word coordinates carried in registers:

* C1 constructs a PC-relative coordinate in a selected register; C0, C4 and
  C5 are its 16-bit-low-half and 24-bit siblings (`lea16.lo`, `lea24`,
  `lea24.c5`), unused by the acquired firmware;
* C2 constructs a PC-relative coordinate in r30;
* EB6 and EB7 construct absolute coordinates;
* `9FFF` loads the PC from a selected register.

Constructor plus `9FFF` sequences work with r0, r1, r4, r15, r16, r30, and
r31. They provide computed jumps, dispatch tables, continuations, and return
paths.

The unconditional relative calls are the selector-31 A-family aliases:
A3FF/ABFF execute PC+1 once as a companion, while A7FF/AFFF suppress it. All
write `PC+2` to r30 and transfer to a low-14 relative target. Conditional A
forms provide the same link around ordinary register-bit tests. The call
encoding has no selectable link-register field. Exact
`9FFFF400` is the `indirect r30` specialization named `ret`; exact `9BFFF400`
is the `indirect.comp r30` specialization named `ret.comp`. Both load the PC
through `code_coordinate(r30)`, the same low-14 instruction-word conversion as
the general indirect family. v210 contains 115 such calls to 21 targets,
19 direct returns, and three companion r30 indirects. This is a stackless link-
register mechanism; nested code must save r30 explicitly. A conservative
control-flow walk finds 17 returning leaf-helper targets and four task-
terminating targets. The groups do not overlap or reach one another and contain
no nested A3/A7 call.

The stored link is not reduced to a 14-bit code coordinate. A direct call at
word `0x3fff` stores `0x4001` in r30 while its relative target wraps within the
`0x0000..0x3fff` I-RAM coordinate space. A return works because `ret` applies
`code_coordinate(r30)`, selecting the low 14 bits only when loading the PC.

`callind.comp target` and `callind target` supply the register-target
counterparts. Both write `PC+2` to r30 and load the PC from the low-14-bit code
coordinate in the selected register. The companion form executes PC+1 once;
the direct form suppresses it. Encoding bit 10 separates each call from its
non-linking indirect counterpart.

Other reusable code uses explicit continuation passing. C1/EB constructors,
B3 transfers, task-relative memory cells, and distinct continuation registers
form computed-control and task-suspension conventions alongside the ordinary
A3/A7 calls. Task suspension saves a code coordinate and task state, returns
the task to the scheduler, and later resumes through the stored coordinate.

`9BFF` contains companion indirect transfers: bit-10-clear `callind.comp`
writes r30, while bit-10-set `indirect.comp` does not. `9FFF` contains the
matching direct pair: bit-10-clear `callind` links and bit-10-set `indirect`
does not.

## Task-control instructions

Task control is separate from ordinary branching:

* `261fhhhh` installs `(PC + sign_extend(hhhh)) mod 0x4000` as the current
  task's continuation and then falls through;
* `241f` with bits 15..11 selecting rN installs `code_coordinate(rN)` as the
  continuation and then falls through;
* `281ff800` publishes that continuation in `DRD0[31:6]`, hands the current
  task back, and leaves it inactive;
* `283ff800` leaves the current task live and redispatches it;
* the 0x2C form saves selected task data and continuation values, then ends a
  controller phase;
* `203ff800` arms task retrigger while retaining the stored continuation;
* `263f003d` arms retrigger and replaces the continuation with word one;
* `2c1f` with bits 15..11 selecting rN publishes
  `code_coordinate(rN) << 6` in DRD0 and completes the current task without
  entering that continuation immediately;
* `9c09f401` tests r9 bit 31 and, when that bit is clear, returns through the
  code coordinate in r30. It is ordinary conditional register-indirect
  control, not a task-completion instruction.

`task.complete_cont` is the dedicated Controller-phase completion mechanism.
The fixed-task status transition once assigned to `9c09f401` still occurs in
code reached through that conditional return. Normal frame-resource release
and TNUM return remain distinct BMI End-NIA actions.

`task.set_cont` does not transfer immediately, and an ordinary `task.handoff`
only publishes and yields. When `task.retrigger` has armed the task, the same
handoff readmits the TNUM at the installed continuation.

`task.retrigger` does not implement this latch through the documented
`FMFP_TSn[NIG]` bit. On a live PortID-associated receive task, `NIG`, the whole
status word, and DRD0-3 are unchanged immediately after the instruction.
`task.handoff` nevertheless readmits the same TNUM at an explicitly installed
continuation and increments its dispatch count. The retrigger latch is internal
task state which the sampled FPM status/debug registers do not expose.

Readmission is a scheduling point between Controller RISCs. In two guarded
runs, `controller.id` reported controller 1 before and after `task.retrigger`.
After `task.handoff`, the preserved TNUM resumed on controller 0 in one run and
controller 1 in the other. PortID association selected the initial execution
unit but did not pin the continuation phase, and migration was permitted rather
than mandatory. Controller-local r1-r25 values therefore cannot be used as
persistent task state across this boundary.

The same boundary separates contextual register lifetimes. r26, r28, and r29
retain the same task-visible values across migration. r27 does not: a seeded
value remains exact on the same Controller, while migrated code sees the
destination Controller's live r27 value. Code that can migrate must therefore
treat writable r27 like r1-r25, not as persistent task storage.

r0 follows a separate dispatch rule. At fresh independent-mode receive entry,
at an explicit handoff continuation, after `task.boundary`, and after tested
Controller-action redispatch, r0 equals the executing Controller ID. The
handoff, boundary, and redispatch matrices measured all four Controllers.
Each transition discards a deliberately written r0 value even when the same
Controller resumes, so dispatch actively initializes it. After entry, r0 is
an ordinary writable scalar and can serve as a MURAM address base until the
next such boundary.

DMA-backed `wait.cont` has no general ordinary-register save ABI. Distinct
nonzero r0 and r3 seeds become zero even without another task. More
decisively, when task 4 is deliberately interleaved on the sole enabled
Controller and assigns r24=`0x74247424`, the receive continuation reads that
exact sentinel instead of its own pre-wait value. Controllers 0 and 1 produce
the same result. The wider r1-r30 survey remains useful as a description of
the native no-forced-interleave path, but its retained, entry-value, updated,
zero, and DMA-cleared groups are not architectural save classes.

`281ff800` does not carry the tested comparison-predicate bank into a later INV0
task. After the host acknowledges the completed request, the next task begins
with selectors 0 through 13 and 15 clear. For the 0x2C boundary, direct tests
establish that Z is clear after both same-Controller and migrated admission;
the remaining predicate selectors have not been measured across that boundary.

The 0x70-0x7F space is the Controller interface to FPM task context and fixed
function units. The 70-73 form configures an operation, 74-77 submits operands,
and 78-7F retrieves results or task resources. Unit selectors are interface
endpoints, not hidden general-purpose registers. The adjacent 0x68-0x6F
instructions prepare selected pipelines, while selected 0x40-0x47 instructions
perform current-frame checksum contributions or other configured operations.

Several operations have narrower meanings. Unit 12 performs word-aligned
32-bit memory access: `unit12.load32` supplies an address, `unit12.store32`
supplies data and address, and `unit12.result` transfers the complete word.
Raw addresses access MURAM and internal FMan module registers. A test at one
owned coherent DDR address returned zero, so this is not a general system-bus
load. Tagged or configured unit-12 spaces remain unmapped.

These same stores can program IADD, IDATA, and IREADY. The Controller can use
DMA to stage an instruction from DDR in MURAM, write it into I-RAM, publish the
new contents by writing IREADY, and transfer into the new code. Writing IDATA
without IREADY changes the programming readback but leaves instruction fetch
on the old word. This makes runtime overlays possible; it does not by itself
provide atomic multiword replacement or a cache-coherence guarantee between
Controllers.

`crc16.result` retrieves the raw controller-local reflected CRC-16/CCITT state.
The checksum contribution instructions advance it with polynomial `0x8408`,
using a right-shifting, least-significant-bit-first recurrence and no final XOR.
`crc16.init` independently resets this state to zero without changing the
Internet-checksum accumulator. Both CRC operations preserve the established
comparison predicates.
Code commonly sends this result to destination 31. The nearby
`unit.arg1` instruction latches a raw fixed-unit argument from its bits20..16
register. Checksum modes 24 and 56 interpret it as a current-frame copy
destination, while `scan32` interprets it as a comparison value.
Mode 0 only updates the checksum states. The setup itself changes neither
accumulator. Crossed register tests establish the first field as the value
selector; the duplicated second field has no observed selection effect.

Other result forms expose the executing controller, allocate a free TNUM,
initialize an adjacent register pair, return packed current-task information,
or obtain the current frame base. `regpair.init d` writes
`(controller_id,0x41)` to the selected pair. The startup path applies it to all
16 even pair starts. It is Controller initialization, not restoration of a
TNUM-owned register image.

The allocator operates on the global FPM pool. In the bounded exhaustion run,
123 allocations succeeded while external-request TNUM 4 was live. The DPAA
manual specifies 128 total TNUMs and documents that the Controller package
parks service tasks. This is firmware use of the hardware allocation and
parking machinery, not a fixed four-slot hardware reservation. The program
contains an explicit allocation-and-park startup sequence at word `0x261` and
another allocator use in the IP-reassembly path at word `0xb2c`. The number of
parked tasks depends on enabled services: the manual assigns one to synchronized
classifier-table updates and one per active IP-reassembly timeout task.

The measured accounting leaves exactly four pre-existing unavailable slots.
Initial allocations 5 and 6 support TNUMs 0 through 3 as the parked set, but the
campaign counted allocations without logging every returned TNUM. The four
identities and their individual service assignments therefore remain inferred.

`task.info` duplicates TNUM in two 16-bit halves. The manual separately retains
start and end/current task attributes for Controller debug matching, supporting
a source/start and current/end interpretation of those halves. Exact ordering
and context-byte subfields remain unresolved.

Two function-4 reads expose parameter-page-related task state.
`task.pram_base.read` returns the current task's 256-byte-aligned Controller
parameter-page base. `task.pram_stage.read` returns a separate value stored in
the TNUM's FPM debug data as `(FMFP_DRD1 & 0xfff00000) >> 12`; its matching
writer sets `0x80000000 | (source & 0x00ffff00)`. Both values follow the same
TNUM through forced admission on each of the four Controllers. The staging
value is distinct from the active frame base and is used while constructing an
IP-reassembly timeout task. Its full installation sequence remains unknown.

Task state uses the same broad encoding space. `task.set_end_nia` copies the
outbound NIA used at the next task boundary and leaves its source register
unchanged. v210 passes it Parser, Policer, BMI, and FMan Controller NIAs. The
value can remain live across at least 62 intervening instructions before
`task.redispatch` submits the task to FPM. LS1046A tests dispatched two
documented Controller NIAs to their exact I-RAM entries. Crossed encodings show
that bits 15..11 select the NIA source register. Bits 20..16 are neither the
NIA selector nor an ordinary writeback destination. Auxiliary values 0, 1, 3,
4, 9, 26, 27, 28, 29, and 31 do not change the tested Controller-engine
dispatch outcome; another hidden effect or another NIA engine remains open.
Every v210 site duplicates the source register number there, so the field is
encoded rather than reserved. The operation is a task-state copy: overwriting the source register
does not change it, a later publication replaces it, and no action is invoked
until `task.redispatch` executes. A crossed spill also excludes bits 20..16 as
an ordinary writeback destination. `task.set_fqid` writes the active task's
enqueue FQID. Its two register fields are duplicated in
all acquired firmware, and its external-hash uses lead directly to
Prepare-to-Enqueue. Four crossed LS1046A QMan captures establish
`active_task.fqid = low24(bits20..16 register)`; changing bits 15..11 between
r18 and r19 does not change the FQID. Both registers, `task.info`, and all four
FPM debug data words are preserved. Debug changes previously attributed to
this instruction came from another concurrently executing task.
These are Controller instructions for hardware task context, not memory
accesses and not evidence for a software stack.

For ordinary `task.boundary` data selectors, bits 20..16 save a 16-bit task
payload as `DRD2[1:0] = source[15:14]` and
`DRD3[31:18] = source[13:0]`; selector 31 preserves DRD3, while DRD2
preservation is untested. Bits 15..11 select the
continuation source and save `DRD0 = source << 6` before yielding. A `call14`
link in r30 publishes correctly through continuation selector 30, and FPM
resumes at `DRD0 >> 6` on any of the four Controllers. The resumed scalar r30
is zero. The older word-one result was a late sample taken after the resumed
path had already executed another boundary.

The only native non-preserve data selector is r24 in the Type-00 Custom
Classifier path. There it publishes the numeric low 16 bits of the descriptor
FQID. DPAA Table 5-465 places `NextActionDescriptorIndex` in the following r25
word, so it is not the boundary value. This identifies the demonstrated
payload as classification-result state without proving that every legal use
has the same meaning.

The resumed path starts with tested Z clear on both same-Controller and
migrated boundaries. The complete instruction-by-instruction state machine is documented in
[`fman-task-lifecycle.md`](fman-task-lifecycle.md).

Redispatch begins with the branch-visible predicate bank clear. LS1046A tests
set each understood `cmp32` selector from 0 through 13 and selector 15 before
redispatch. A separate case sets software-semaphore acquisition-pending
selector 30 with `ld.sm`. Each selector is consumed immediately after
same-controller re-entry and is clear. Predicate state therefore belongs to
an uninterrupted controller execution interval; firmware must publish a new
comparison, test, or acquisition result after redispatch before using a
predicate branch.

The external-hash key comparator uses the shared match-engine configuration.
`match.set_adbase` selects the 24-bit result base and `match.set_gmask`
selects significant key bits. `keycmp.run left, right` then consumes two
packed register descriptors: the left high byte is an
inclusive byte endpoint, the right high byte is an address-space tag, and both
low 24-bit fields are byte addresses. Endpoints through 15 bytes have been
measured. `keycmp.status` returns zero for equality and one for mismatch;
`r0` receives the configured base for equality and `base | 0x10` for mismatch.
GMASK bit zero selects bit zero of the final compared byte. Code can then turn
the status into a normal predicate with ordinary ALU operations.

The controller also has an Internet-checksum running-sum datapath. `csum.init`
starts a running sum, `csum.setup` prepares each contribution, `csum.accum`
submits a current-frame range at `address + unsigned11(offset)`, and `csum.result` retrieves the folded sum. The range
register encodes complete 16-bit words with
`byte_count = (range | 1) + 1`; its low bit has no effect. The address is a
byte coordinate and may be odd. The result is not complemented, so an IPv4
header-checksum routine clears the checksum field, accumulates range 19 over
the 20-byte header, complements the result, and stores it back. Repeating
`csum.setup` before a second contribution preserves and extends the running
sum; omitting setup produces an invalid contribution. Mode 24 has the same
explicit range and address equation as mode 0. Mode 56 uses an encoded
fixed length in bits 18..16: selectors 0 through 7 contribute 2, 2, 4, 8,
16, 32, 48, and 64 bytes at the frame address. Bits 20..19 do not change
checksum arithmetic. Bits 15..11 select the frame-address
register and the low 11 bits add an unsigned byte displacement.
Each contribution also advances a reflected CRC-16/CCITT state. In scalar
modes 0 and 24 it consumes exactly `range+1` bytes, so an even range includes
an odd final byte that the Internet-checksum side rounds up to a complete
halfword. The fixed form uses CRC lengths 1, 1, 4, 8, 16, 32, 48, and 64.
`unit.arg1` precedes both modes and supplies their copy destination in this
context; it does not submit the checksum operation. Ordinary DMA does not feed the
accumulator. The running sum is one state per controller and persists across
tasks on that controller; checksum instructions preserve comparison predicates.
The same contributions advance a second controller-local state implementing
reflected CRC-16/CCITT with polynomial `0x8408`. `crc16.init` resets this state
to zero without changing the Internet sum, and `crc16.result` retrieves it.
The CRC initializer and result transfer also preserve comparison predicates.
Non-frame direct address spaces remain untested. See
[`fman-checksum-lifecycle.md`](fman-checksum-lifecycle.md) for
the separate fixed BMI, hard-Parser, Controller, and Tx checksum paths.

Runtime dispatch enters through the action table and FPM task machinery.
Disabling every controller while exact `0x283ff800` repeated left `INEX` set
because the live task had no eligible controller. When controller 1 remained
available, disabling controller 0 moved the repeating path to controller 1
without clearing `INEX`. This establishes an explicit redispatch point. No
ordinary ALU, memory, or DMA instruction has produced such a switch.

## Disassembler and assembler status

The authenticated v210 image contains 12,851 words:

* 12,850 words decode into instruction families whose primary operation class
  has LS1046A hardware support;
* one word is typed embedded revision data rather than an instruction;
* no word remains as an unclassified `.word`.

This is 99.992219% machine-checked-family coverage and 0% static-only or unknown
instruction coverage. Operation-family coverage is broader than complete
semantic coverage: it establishes that a decoder family and its main operation
class are real, not that every selector, contextual side effect, or predicate
effect is understood. Neutral names such as `unit.config?` preserve a valid
instruction and its fields while the selected unit operation remains unnamed.

The assembler and disassembler are lossless. They use word-addressed labels,
preserve every raw field, and round-trip the full v210 instruction stream. A
source file begins with:

```asm
.arch ls1046a-fman
.risc 0
.org 0x0
```

The current ISA model is sufficient for a lossless assembler and disassembler,
register dataflow through the ordinary ALU and memory instructions, basic-block
recovery, and partial decompilation. The remaining work for a compiler and
high-quality decompiler is concentrated in:

* assigning exact equations to the remaining special-operation selectors;
* identifying the state that controls r24 across `wait.cont`, sampling the
  remaining register classes on other Controllers and task types, mapping r0
  at other scheduling boundaries, and testing r27 initialization in other
  task classes;
* completing special-unit predicate effects and predicate lifetime at the
  remaining task boundaries;
* mapping DMA completion, faults, and ordering at instruction level;
* recovering the compiler's register and continuation convention;
* mapping exceptions and traps;
* recovering the original mnemonics, object format, relocations, and debug
  information.

See [`assembly-language.md`](assembly-language.md) for the lossless assembler
syntax, [`fman-task-and-unit-state.md`](fman-task-and-unit-state.md) for the
fixed-unit and task-state interface, [`fman-task-lifecycle.md`](fman-task-lifecycle.md)
for the task scheduling state machine, and
[`fman-checksum-lifecycle.md`](fman-checksum-lifecycle.md) for the checksum paths.
