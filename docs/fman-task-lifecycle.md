# FMan Controller task lifecycle

This is a reconstructed description of the LS1046A FMan Controller. It is not
an NXP ISA manual. Hardware claims below come from guarded execution on an
LS1046A with authenticated FMan microcode.

## Execution model

The FPM scheduler owns 128 task slots, identified by seven-bit TNUMs. Four
Controller RISCs execute Controller instructions. Each enabled Controller runs
one instruction stream at a time, so up to four task phases can execute in
parallel. A task can be readmitted on a different Controller after a scheduler
boundary.

A task is not a saved scalar register file. State is divided as follows:

| Domain | Lifetime |
|---|---|
| FPM task state | follows the TNUM across Controller changes |
| scalar registers | Controller-local live state; scheduling instructions define explicit clobber boundaries |
| branch predicates | Controller execution state; mapped predicates are clear after tested redispatch, wait, and handoff paths; Z is also clear after `task.boundary` on same-Controller and migrated paths |
| checksum, CRC, and fixed-unit state | Controller or selected-unit state, depending on the operation |
| Arm request state | remains in FMFP_EXTC until Arm acknowledges it |

The distinction is directly measured. A caller placed `0x1234` in r5 and a
return coordinate in r30. After a same-Controller task boundary, r5 remained
`0x1234`; after migration to Controller 1, r5 was Controller 1's value instead.
In both cases the task resumed at the same FPM-owned continuation.
This persistence is specific to the tested `task.boundary` path. DMA-backed
`wait.cont` releases the Controller without a general ordinary-register save
ABI. Its no-forced-interleave survey has distinct retained, entry-value,
updated-context, zero, and DMA-cleared outcomes, but a forced task-4 writer
proves that ordinary r24 can be overwritten while the task waits. The detailed
measurements appear below.

## Arm-visible task state

`FMFP_TSn` exposes one status word per TNUM. The important numeric masks are:

| Field | Mask | Meaning |
|---|---:|---|
| CTA | `0xc0000000` | Controller association class |
| STL | `0x02000000` | stalled |
| PRK | `0x01000000` | parked |
| INEX | `0x00800000` | executing in an engine |
| EXEC | `0x00400000` | requested to execute |
| EOT | `0x00200000` | requested to end |
| SYNC | `0x00100000` | synchronized request state |
| ORD | `0x00080000` | ordered task |
| NIG | `0x00040000` | trigger after termination |
| DER | `0x00020000` | data error |
| ORR | `0x00010000` | order restoration required |
| ODC | `0x00007f00` | open DMA count |
| DISPC | `0x0000001f` | dispatch count modulo 32 |

FPM also exposes four 32-bit task-data words through `FMFP_DRA` and
`FMFP_DRD0..3`. DRD0 carries a Controller code continuation as
`code_word << 6`. The first source of `task.boundary` stores a 16-bit payload
across DRD2 and DRD3:

```text
DRD2[1:0]   = source[15:14]
DRD3[31:18] = source[13:0]
source16    = ((DRD2 & 3) << 14) | (DRD3 >> 18)
```

Values `0`, `1`, `0x1234`, `0x3fff`, `0x4000`, and `0xffff` establish the
split. The field is not an automatic reflection of the active task FQID:
`task.set_fqid` leaves all four DRD words unchanged. Firmware must publish it
explicitly.

The sole acquired non-preserving firmware use identifies its native purpose.
The Custom Classifier handler loads the first eight bytes of an Action
Descriptor into r24:r25, tests r24 bits 31 and 30 to select descriptor Type 00,
and eventually executes `task.boundary r24, r4`. DPAA Reference Manual Table
5-465 defines r24 as the descriptor's first 32-bit word: Type and RSPID in its
high byte and the 24-bit FQID in its remaining bits. The boundary therefore
publishes r24 bits 15..0, which are `FQID[8..23]` in the manual's MSB-first
numbering, or the numeric low 16 bits of the FQID. The
`NextActionDescriptorIndex` is in r25 bits 15..0 and is not the value supplied
to this instruction.

This is strong evidence that the payload carries persistent classification
result or continuation state, with the demonstrated value being the low FQID
fragment. It does not establish that the field can only carry an FQID. These
128 DRD bits are compact task metadata, not a 32-register context image.

DRD1 also exposes a task-carried function-4 staging value. In twelve snapshots
taken before, while armed, and after redispatch, the instruction result and
the same TNUM's debug word obeyed:

```text
task.pram_stage = (FMFP_DRD1 & 0xfff00000) >> 12
```

This is a separate field from the DRD2/DRD3 boundary payload described above.

`task.info d` reads task identity and source context into a scalar register.
Bits 23..16 and 7..0 both contain TNUM. Bits 15..8 contain PortID `0x0c` in
the tested receive path and zero in the synthetic external-request path.
Bits 31..24 carry additional task-source context.

Bit 31 is part of that context, not a continuation-phase flag. Ten valid
receive-task runs observed every possible transition across `wait.cont`:
`0->0`, `0->1`, `1->0`, and `1->1`. It changed in both directions while a
task remained on one Controller, and an unconstrained Controller-0 to
Controller-1 migration left it clear. Three earlier synthetic TNUM-4 paths
all changed it from zero to one; those observations remain valid, but the
broader hardware result disproves the phase interpretation drawn from them.

The manual supplies a useful layout hypothesis for the two duplicated TNUM
bytes. Controller debug matching retains separate start and end/current
PortID, FQID, color, and NIA attributes. A receive task returned
`0x0c3d0c3d`, which reads naturally as two `(PortID 0x0c, TNUM 0x3d)` halves.
Synthetic external-request tasks instead returned `0x10040004` and
`0x90040004`. The leading model is therefore two source/current task-identity
halves rather than accidental TNUM duplication. The ordering and subfields of
the two context bytes remain unproved; a task whose current context changes
while its original source remains fixed can distinguish them.

## Parameter-page task state

Unit-4 function 4 has two read channels:

```text
task.pram_stage.read: r[destination] = task.pram_stage
task.pram_base.read:  r[destination] = current Controller parameter-page base
task.pram_stage.set:  task.pram_stage =
                          0x80000000 | (r[source] & 0x00ffff00)
```

Changing the receive task's configured parameter page from `0x21a00` to
`0x21e00` moved `task.pram_base.read` by exactly `0x400`. The staging read
instead returned task-specific aligned values. Eight guarded redispatch cases
constrained the same TNUM to every possible destination Controller; six
migrated and two stayed on the same Controller. Both function-4 results were
unchanged in every case, establishing task carriage rather than
executing-Controller-local storage.

The staging value is not the current frame address. Four paired live-task reads
returned a different value from `frame.base` in every case. Native code writes
the staging channel while allocating and initializing an IP-reassembly timeout
task, alongside separate frame-base and continuation setup. Executing only the
staging write and an ordinary `task.boundary` strands the frame. The write is
therefore one step of a task-construction transaction; its commit consumer and
the precise identity of the staged coordinate remain open.

## Controller initialization

`regpair.init d` writes:

```text
r[d]   = executing_controller_id
r[d+1] = 0x00000041
```

Controllers 0 through 3 produced first values 0 through 3, with `0x41` as the
second value in every scalar-observable case. The startup path executes all 16
even destination forms. Pair start 30 writes r30 as expected; its second result
targets special selector 31 and cannot be read back as an ordinary scalar.
This operation was formerly misidentified as `taskctx.load2`; hardware rules
out task-register restoration.

## Register selectors at a task boundary

The five-bit fields are not one uniform 32-register task context. Their
lifecycle-relevant behavior is:

| Selector | Established role |
|---|---|
| r1-r25 | 32-bit Controller-local scalar registers. All 25 were tested across a Controller change and none followed the TNUM. Individual instruction families can still assign contextual meanings to a selector. |
| r0 | Dispatch-initialized writable scalar and MURAM address base. Fresh independent-mode receive dispatch, explicit-handoff readmission, `task.boundary`, and tested Controller-action redispatch set it to the executing Controller ID. Nontrivial scalar seeds are discarded even on same-Controller paths. Controller-0 `wait.cont` also resumes with zero. |
| r26 | Current-frame internal-context coordinate. Direct live-task spills produced three changing aligned values, and memory operations use it as the IC base. Its task-visible value continues across explicit handoff and Controller migration. |
| r27 | Independent Mode Register at fresh independent-mode receive-task entry: `r27 = be32[current_parameter_page + 0]`. Clearing the documented GBL bit changed both the page word and entry r27 from `0x20000000` to zero in 9/9 paired tasks. After entry it is an ALU-writable Controller-local scalar/address register; same-Controller handoff retains an assigned value, while migration exposes destination-Controller state instead of carrying the source value. |
| r28 | Current-frame coordinate. Direct spills equaled an independent `frame.base` read in 9/9 live tasks, and the task-visible value continues across explicit handoff and Controller migration. |
| r29 | Current RX Controller parameter-page base. Direct spills followed a causal configuration change from `0x21a00` to `0x21c00`, and mode-0 reads returned exact page words. Its task-visible value continues across explicit handoff and Controller migration. |
| r30 | Synchronous call link. Calls write `PC+2`; returns transfer through it; every tested `task.boundary` clears it after capturing the selected continuation source. |
| r31 | 32-bit packed status/predicate register (`p[k]` at bit `31 - k`, bit 0 hardwired `1`). Reads as zero in `cmp32`, `add32`/`sub32`, port B, memory bases, and ALU ops targeting other registers (`c != 31`); bitwise ALU ops with `a == 31, c == 31` (or bitwise `imm16` on `r31`) read the packed status word on port A, and non-`discard` ALU writes to `r31` update `p[0..30]` (`p[16..30]` when `{publish}` drives `p[0..15]`). Selects predicates in conditional transfers. |

`regpair.init` accepts every even selector, including high contextual selectors.
That does not turn those selectors into general-purpose registers. It only
establishes the visible pair results described above.

## Synchronous calls and task boundaries

`call14` writes the code-word coordinate after its companion position to r30.
`ret14` transfers through r30 within the same Controller phase. This is the
ordinary synchronous call/return mechanism.

The same link can cross an FPM boundary:

```text
call14 callee              // r30 = return_word
...
callee:
    task.boundary preserve, r30
return_word:
    ...
```

The boundary publishes `DRD0 = r30 << 6`, yields to FPM, and resumes the TNUM
at `DRD0 >> 6`. Hardware resumed word `0x403` on each Controller 0 through 3.
The resumed scalar r30 was zero, including on Controller 0.

The continuation source is not restricted to r30. With r5=`0x404` and an
independent call link r30=`0x403`, `task.boundary preserve,r5` publishes
`DRD0=0x404<<6` and resumes word `0x404`. r5 remains `0x404` on Controller 0
and becomes Controller 1's local value after migration. The source is captured
before scheduling but is not saved as task scalar state. r30 is zero after
both runs even though it was not selected; crossing this boundary invalidates
the call-link register unconditionally.

The first boundary field supplies the 16-bit DRD2/DRD3 payload above. Selector
31 preserves DRD3; a seeded value `0x13579bdc` remained bit-exact across that
form. DRD2 preservation under selector 31 was not separately seeded. The earlier shorthand
`DRD3 = r[source] << 18` omitted the two source high bits carried in DRD2.

`task.boundary` starts resumed code with Z clear. This is true when the task
returns to the same Controller and when it migrates to Controller 1, regardless
of whether Z was set or clear before the boundary. The `immhi16`/`ori16`
instructions used to construct the continuation between the comparison and the
boundary are independently hardware-checked as predicate-preserving, and none
of these four accepted cases used the fallback external-request retrigger.
Other predicates and configured special-unit state have not yet been isolated
across this boundary.

## Parking and asynchronous resumption

### Task ordering state

`task.order.set source {encoding=op7, raw20_16=aux}` and the corresponding
`encoding=op31` spelling write a two-bit task-order channel.
`task.order.read destination` reads it back. The low bit
is the documented per-task `FPM_TSn.ORD` bit:

```text
task_order_state = r[source] & 3
FPM_TSn.ORD = (r[source] & 1) != 0
```

Six guarded live-task executions cover source values 0, 1, 2, and 3 for
operation 7 and values 1 and 2 for operation 31. Every case stopped in the
mutated task, exposed the expected `ORD` value through `FMFP_TSn`, recovered
the frame, and restored I-RAM. Source bit 1 remains in the readback channel but
did not change the complete status word in the operation-7 zero-versus-two
comparison.

The separate immediate `task.order.mode state` operation writes `state & 3` into the
readback channel. Controlled values zero through three leave a previously
cleared `ORD` bit clear, so this form does not directly apply the low-bit-to-ORD
equation of the register-source forms. Acquired code uses immediate state two
immediately before `wait.cont` on the post-transmission path.

The operation-7 spelling with source value one immediately precedes
`wait.cont` in the package's external-request-0 synchronization service and in
host-command synchronization loops. This establishes its native use as the
ordering-barrier setup. Operation 31 is used in independent-mode transmit
code, usually with zero to clear ordered state. The architectural difference
between the two spellings is not yet visible.

`park.cont target` records `(PC + signed_disp16) << 6` in DRD0 and parks the
task. It does not execute the target immediately. For the fixed external-
request task, Arm first acknowledges the completed INV0 request. A later INV0
assertion readmits the same TNUM at the stored continuation instead of the
INV0 entry vector. The same later-request mechanism resumes a continuation
published by deferred `task.handoff`.

### External request lines and their timers

Measured on the LS1046A (dynamic-sfp-ports probe sets r4, r5x, r6x, r7x,
2026-11-17; summary with evidence in `docs/fman-v210-hardware-surface.md`
section 1.2.1). `FMFP_EXTC` bit 31-n raises request line n and bit 23-n clears
it. The line names a TNUM through byte lane n of `FMFP_EXT1` (lines 0..3) or
`FMFP_EXT2` (lines 4..7). A raise re-admits the named task at its stored
continuation only if the task is parked at that moment. Otherwise nothing is
delivered, then or later. The raise bit stays latched until it is cleared,
and a latched line ignores further raises. A notifier that publishes its
work, clears the line and then raises it loses no wake-up, provided the task
never writes `FMFP_EXTC` and has no wait between its last look at the work
and `park.cont`.

The undocumented registers `0xc3058` (lines 0..3) and `0xc305c` (lines 4..7)
hold one byte per line: bit 7 enables, bits 6..2 select k. An enabled line
ticks on each rising edge of `FMFP_TSP` bit 31-k, that is every 2^(32-k)
time-stamp counts (measured for k = 0..24; 7.16 s to 0.43 us at 600 MHz). A
tick re-admits the line's task if it is parked and is dropped if the task is
running, polling with `wait.cont`, or waiting for its DMA (the wait is not
ended early). A tick latches nothing and needs no
acknowledgement; a latched line gets no ticks. The period follows
`FMFP_TSC1`/`FMFP_TSC2`, because the timer counts the time stamp. The
registers are written as whole words only: unit-12 loads and stores align the
address down, a byte-wide host write zeroes the other three bytes, and a
whole-word rewrite does not disturb lines whose byte is unchanged.

`wait.cont target` stops forward execution while outstanding work is pending.
The task resumes at the encoded target after completion. In ten valid-frame
tests, repeated `dma.read8` operations raised the selected task's
`FMFP_TSn[ODC]` to values from 85 through 88. At the continuation stop ODC was
zero and all eight result bytes were visible. Single-enabled-Controller tests
established this behavior independently on Controllers 0, 1, 2, and 3. With
no pending operation, the task remained parked. The instruction does not
encode the awaited unit; earlier instructions create the outstanding state.

`wait.cont` releases the Controller while it waits. In a guarded run,
Controllers 1-3 were disabled, leaving only Controller 0. A receive task entered
exact `wait.cont` with outstanding DMA, after which Arm requested persistent
task 4. Task 4 entered INEX while the receive task still reported ODC 84.
Those task phases could not have occupied different Controller RISCs. Task 4
then used `park.cont` to return to its native wait loop, Arm acknowledged the
request separately, and the receive continuation ran after ODC reached zero.
All modified I-RAM, MURAM, and registers restored exactly.

The wait boundary does not save the ordinary register file. Task A stored
`r0=0xa0a00010` and `r3=0xa3a30030` before entering `wait.cont`; both were zero
at its continuation even in a control with no external request. A broader
Controller-0 campaign then tested r1-r2 and r4-r30; combined with the earlier
r0/r3 controls, the evidence samples every scalar-assignable register. Arbitrary
seeds survive in r4-r7, r10-r15, r20-r23, and r30. r1/r2/r8/r9/r16/r25 return
to their entry values, and r17 returns an updated context value. The live DMA
low address in r19 changes from `0x83602200` to zero after completion. r18 is
zero before and after the normal path. Unmodified r26-r29 remain continuous;
they were not seeded because they carry task/frame/Controller context. r31 is
outside the tested scalar assignment interface. Representative r4/r8 tests
repeat their seed-retained/entry-value outcomes on Controllers 0 through 3.
r24 initially appeared path-dependent: it cleared or retained its seed in
different runs, including both outcomes on sole Controller 1. A forced
same-Controller interleave identifies the mechanism. Task 4 writes
r24=`0x74247424` while the receive task waits; the resumed receive task reads
that exact value instead of its own pre-wait r24=`0x5a245a24`. Controllers 0
and 1 agree. The listed groups are therefore observations of the sampled
DMA-backed receive path, not save/restore classes. They do not establish a
compiler ABI or a preservation guarantee for any ordinary register.

`park.cont` is an explicit scheduler boundary. `wait.cont` is an asynchronous
execution and scheduling boundary.
No instruction-level asynchronous preemption of arbitrary Controller code has
been established.

## Handoff and retrigger

`task.set_cont target` installs a hidden task continuation and falls through.
`task.handoff` publishes that continuation in DRD0 and yields to FPM.

`task.retrigger` arms hidden task state. At a later handoff it causes the same
TNUM to be readmitted and increments DISPC. The visible `FMFP_TSn[NIG]` bit
remains clear, so NIG is not the retrigger latch. Readmission has occurred on
the same Controller and on a different Controller.

`task.retrigger.default_cont` also replaces the stored continuation with the
word-one sentinel. A later `task.set_cont` overrides that value. The scheduler
meaning of word one remains unknown.

`task.retrigger` acts on the TNUM that `task.info` names at that moment. A
task that first writes another TNUM with `task.info.set_low8` and then
executes `task.retrigger` re-admits that other task if it is parked, at its
stored continuation; after switching `task.info` back the caller continues.
Measured on the LS1046A for a parked service TNUM and a parked port task,
once each (dynamic-sfp-ports probe set r6x, z4, 2026-11-17). Armed while the
target was running, the re-admission was delivered when the target parked
(one trial, not swept). The same pair with `task.retrigger.default_cont` did
not run the target and left a port task's `INEX` set, so the default-
continuation form is not a wake of another task by itself; v210 uses it
inside a longer sequence (words 0x0a13-0x0a19) that was not reproduced.
A caller that hands off immediately after arming another TNUM did not come
back.

### Contextual registers across handoff

A guarded lifecycle campaign sampled r26-r29 before retrigger, after retrigger,
and after `task.handoff`. r26, r28, and r29 each passed one unconstrained and
three forced-destination cases. Their values were identical at all three
stops after removing a deliberate low-two-bit Controller tag. These registers
therefore present continuous task-visible values even when the TNUM migrates.
The observation does not distinguish physical save/restore from hardware
reconstructing the values from frame and task metadata.

r27 was tested with distinct per-case sentinels. Fresh receive tasks on all
four Controllers entered with `0x20000000`. All four same-Controller handoffs
retained the exact seeded sentinel. Forced migrations from Controllers 1, 2,
and 3 to Controller 0 retained none of the source sentinels; resumed code saw
Controller 0's current r27 value, which native work could overwrite between
cases. This establishes r27 as Controller-local live register state.

## End NIA and redispatch

`task.set_end_nia aux, source` copies `r[source][23:0]` into hidden task End
NIA state and continues. A later write replaces the value. `task.redispatch`
yields the live task through this End NIA, allowing FPM to send it to the
Controller, Parser, Policer, BMI, QMI, or another valid engine/action.

Controller-action tests for actions `0x1a` and `0x1e` prove the split between
publication and submission. Redispatch may change Controllers. The mapped
`cmp32` predicates and the `ld.sm` pending predicate are clear when Controller
code begins again. A six-case matrix additionally proves that r0 is initialized
to the destination Controller ID. Varying End-NIA bits20..16 over 0, 1, 26,
27, 28, 29, and 31 while holding r9=`0x1a` does not change this Controller
dispatch; prior crossed cases cover values 3 and 4, and the main matrix covers
value 9. This does not exclude an effect in unobserved state or other engines.

## Controller completion and frame termination

`task.complete_cont source` is the dedicated Controller-phase completion
operation. It publishes `code_coordinate(r[source]) << 6` in DRD0, skips the
sequential successor, and completes the current task without entering the
published continuation in that invocation. Exact `0x9c09f401`, previously
assigned that role, is instead a direct conditional register-indirect
transfer: it tests r9 bit 31 and transfers through `code_coordinate(r30)` when
clear. In its native context this is a conditional return through the live
call link, spelled `brbitclr.ind r9, 31, r30` by the provisional assembler.

The earlier fixed-INV0 experiment still records a real downstream lifecycle
transition: status changed from `0x81900004` to `0x81000005`, INEX and SYNC
cleared, PRK remained set, and DISPC advanced, while FMFP_EXTC.INV0 remained
asserted. The experiment observed code reached through the return, not an
instruction-local effect of `0x9c09f401`. Arm then acknowledged the request
with a separate FMFP_EXTC write; this did not change the resulting task status.
That experiment did not isolate `task.complete_cont`; its attribution to the
return remains rejected.

For normal frames, the documented terminal operation is a BMI End NIA. BMI
action `0x0c0` releases all internal resources and returns the TNUM to FPM;
action `0x2c0` is the corresponding Tx-normal release form. The FPM then
returns a terminated frame's TNUM to its free pool automatically. Thus a
Controller phase can end while the task remains live for another engine, and
only the terminal BMI action ends the frame lifecycle.

## TNUM allocation and exhaustion

`tnum.alloc d` returns `(valid << 31) | tnum`. Consecutive initial allocations
returned `0x80000005` and `0x80000006`. A bounded exhaustion run from the
normal recovery state produced 123 valid results, followed by two zero results
with the valid bit clear. The run counted successes but did not retain every
intermediate TNUM, so it does not prove allocation order or uniqueness.

The count accounts for the complete documented FPM pool. The manual specifies
128 total TNUMs and says that the Controller package parks TNUMs for services:
one for synchronized classifier-table updates and one for each active
IP-reassembly timeout task. This is package behavior using the FPM's hardware
pool and parked-task state, not a hardcoded four-TNUM hardware reservation.
The program itself contains `tnum.alloc` at word `0x261` in an
allocation/configuration/park startup sequence and at word `0xb2c` in the
IP-reassembly path.

TNUM 4 was the live external-request task during the allocator run. Thus 123
newly allocated TNUMs plus that live TNUM leave four pre-existing unavailable
task slots under the tested package configuration. The first results, 5 and 6,
are consistent with TNUMs 0 through 3 being the package's parked service tasks
and TNUM 4 being the caller. Because the campaign counted rather than logged
every allocation, the identities and service assignments of the four parked
slots remain a strong inference rather than a direct enumeration.

This accounting also establishes that `tnum.alloc` draws from the global FPM
free-TNUM pool; it is not a small Controller-private allocator.

The exhausted synthetic invocation remained in execution when the helper
executed what was then treated as a completion word; a verified FMan reset
restored the native path. Because `0x9c09f401` is now known to be conditional
control flow through r30, this result says nothing direct about a completion
instruction. Normal frame termination returning a TNUM to the pool is
documented but still needs a direct allocate/terminate/reallocate hardware
witness.

## Remaining work

The lifecycle itself is now structurally defined. Remaining field-level work
is the generic architectural name and downstream consumer of the DRD2/DRD3
payload beyond its demonstrated low-FQID use, the ordering and subfields of
the two apparent `task.info` identity halves, the `0x41` initialization
constant, End-NIA auxiliary bits, retrigger storage and word-one meaning,
Controller selection policy, r0 behavior at boundaries other than initial
receive dispatch, explicit handoff, task.boundary, tested Controller-action
redispatch, and the tested wait, direct normal-frame TNUM
recycling, enumeration of the four inferred parked task slots,
non-Controller End-NIA execution, and nonzero special-unit state across
`task.boundary`. Function-4 task carriage, DRD1 storage, and separation from
the active frame base are resolved; only its staging transaction remains open.
r27's fresh independent-mode receive-task source is resolved as parameter-page
offset zero, the Independent Mode Register. Its initialization behavior for
non-independent-mode task classes remains untested. The measured `wait.cont`
partition should still be sampled on other Controllers and task types.
