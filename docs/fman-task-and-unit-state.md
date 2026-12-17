# FMan Controller state and fixed-unit interface

This is a reconstructed description, not an NXP-authored ISA reference. Exact
claims below are tied to LS1046A hardware captures and machine-readable
encoding records from the `qe-isa-research` project.

## What "state" means

Earlier project revisions used `state` as a neutral name for several unknown
instruction populations. That name combined four different architectural
things:

1. **Controller register state.** Each of the four FMan Controller RISCs has
   its own ordinary register file. Values in r1-r25 survive work performed by
   that controller but do not follow a task to another controller.
2. **Task context and task status.** FPM owns 128 task slots identified by TNUM.
   A task carries the information required to stop on one controller and later
   continue on another. Its documented status includes controller association,
   stalled, parked, in-execution, execute, end-of-task, synchronization,
   ordering, error, open-DMA-count, and dispatch-count fields.
3. **Fixed-unit transaction state.** Instructions configure units, submit
   operands, and retrieve results. Checksum, DMA/buffer, classifier-key, frame,
   and task-control operations use this mechanism. A selector identifies an
   interface endpoint or operation; it is not a general-purpose register
   number.
4. **Comparison predicates.** ALU, test, compare, and selected load operations
   publish branch predicates. These predicates are valid within one
   uninterrupted controller execution interval and are cleared across tested
   task redispatch. They are separate from task context and fixed-unit results.

There is no evidence for a single architectural `state` register, nor for a
software stack hidden behind these instructions. The assembler therefore no
longer presents `state.*` as an instruction family.

## Task model

FPM dynamically allocates a TNUM when processing begins and returns it to a
free pool when processing ends. The LS1046A can have multiple tasks active at
once. FPM dispatches an executable task to one of four Controller RISCs,
subject to the task's controller association.

The Controller's ordinary registers are not the persistent task context. This
was measured by completing a task on controller 0 and redispatching its TNUM
on controller 1: controller 0 retained its r1-r25 sentinels and controller 1
inherited none. A separate live PortID-task experiment observed the same TNUM
execute on controller 1 before `task.handoff` and controller 0 after it.
Firmware must explicitly load task context, or read particular task
properties, when it admits or resumes a task.

The documented `FMFP_TSn` status word is an Arm-visible debug view of each
TNUM, not an ordinary Controller register. It contains:

| Field | Meaning |
|---|---|
| `CTA` | controller association: PortID-derived, constrained, or unconstrained |
| `STL`, `PRK` | stalled and parked state |
| `INEX`, `EXEC`, `EOT` | currently in an engine, requested to execute, requested to end |
| `SYNC`, `ORD`, `NIG` | synchronization, ordering, and retrigger state |
| `DER`, `ORR` | data-error and order-restoration state |
| `ODC` | number of open DMA operations |
| `DISPC` | dispatch count |

These names describe FPM's task lifecycle. They must not be assigned to an ISA
bit field unless an instruction experiment establishes that mapping.

### Controller continuation

`task.set_cont target` (`261Fhhhh`) installs a 14-bit I-RAM word coordinate in
the current task and falls through:

```text
task.continuation_word = (PC + sign_extend(hhhh)) mod 0x4000
PC = PC + 1
```

Exact `task.handoff` consumes that state, leaves the task out of execution, and
publishes `task.continuation_word << 6` in `FMFP_DRD0`. LS1046A cases for
targets `0x403`, `0x420`, and `0x380` produced `0x100c0`, `0x10800`, and
`0xe000` respectively. No target PC executed during the handoff. The control
without `task.set_cont` published the normal entry coordinate `0x275 << 6`.
This is task continuation state, not the 24-bit inter-engine End NIA described
below and not a general-purpose register.

## The 70-7F interface

Three encoding formats move information between ordinary registers, task
context, and fixed-function units. The authenticated reference stream contains
243 configuration words, 153 submission words, and 239 result words.

### Configure format: 70-73

```text
31       26 25      21 20      16 15      11 10       6 5        0
+-----------+----------+----------+----------+----------+----------+
|  011100   | operation| registerA| registerB| unit     | function |
+-----------+----------+----------+----------+----------+----------+
```

The lossless fallback syntax is:

```asm
unit.config? operation, register_a, register_b, unit, function
```

This format supplies configuration or persistent input to a selected task or
unit operation. Known members include checksum initialization/setup,
`task.set_end_nia`, and classifier-key preparation. The source registers are
preserved in the tested forms.

### Submit format: 74-77

```text
31       26 25      21 20      16 15      11 10       6 5        0
+-----------+----------+----------+----------+----------+----------+
|  011101   | operation| registerA| registerB| unit     | function |
+-----------+----------+----------+----------+----------+----------+
```

The lossless fallback syntax is:

```asm
unit.submit? operation, register_a, register_b, unit, function
```

This format submits an operation or value to task state or a fixed unit. Every
reference-firmware occurrence uses the same register number in both fields.
The assembler preserves both fields because some members use the second field
as an operand while others retain it only as an encoding mirror. Known members
include `task.set_fqid`, `unit12.load32`, and `unit.arg1`.

### Result formats: 78-7F

```text
31    27 26      21 20      16 15      11 10       6 5        0
+--------+----------+----------+----------+----------+----------+
| 01111  | operation| dest     |  11111   | unit     | function |
+--------+----------+----------+----------+----------+----------+
```

Bits 20..16 are an ordinary destination-register field. Operation 0 and
operation 32 use the generic forms:

```asm
unit.read0  destination, unit, function
unit.read32 destination, unit, function
```

`32` is an operation selector, not an operand width. Result forms are reads or
allocations, not ALU operations. Destination 31 routes a result to special
condition/pipeline state rather than to a normal scalar register.

## Identified operations

| Mnemonic | Encoding | Operation |
|---|---|---|
| `controller.id d` | `7800f800`, destination variable | `r[d] = executing_controller`, measured as 0, 1, 2, or 3 |
| `tnum.alloc d` | `7800f900`, destination variable | allocate a free TNUM; bit 31 is valid and the low byte is the TNUM |
| `regpair.init d` | `7900f800`, destination variable | initialize `r[d]` with Controller ID and `r[d+1]` with `0x41` |
| `task.info d` | `7c00f801`, destination variable | read duplicated TNUM identity and task-source context; bit 31 is contextual, not a universal resumption flag |
| `task.info.set_low8 src, aux` | mask/value `ffe007ff/77000001` | replace the low byte returned by `task.info` with `low8(r[src])`; this does not change the executing TNUM |
| `task.info.set_context.alt src, aux` (formerly `task.info.set_low14`) | mask/value `ffe007ff/73600001` | replace bits 15..0 returned by `task.info` with `r[src] & 0xbfff` (bits 15 and 13..0, reserved bit 14 clear); `aux` has no observed task-info effect |
| `task.info.set_context src {raw15_11=aux}` | mask/value `ffe007ff/77600001` | replace task-info bits 15 and 13..0 with `r[src] & 0xbfff`, force reserved bit 14 clear, and select the encoded task context; `aux` has no visible effect |
| `frame.base d` | `7c00f903`, destination variable | read the current frame base used by frame-relative operations |
| `frame.next_nia d` | `7800f906`, destination variable | read the Frame Next Engine NIA latched when the current frame task was admitted |
| `frame.base.merge_lo8 src, aux` | mask/value `ffe007ff/77000103` | replace the low byte of the current frame base with `low8(r[src])` |
| `frame.base.set src, aux` | mask/value `ffe007ff/77600103` | replace the current frame base with `r[src]` |
| `frame.base.merge_hi8 src, aux` | mask/value `ffe007ff/77800103` | replace the high byte of the current frame base with `r[src] & 0xff000000` |
| `task.order.set src {encoding=op7, raw20_16=aux}` | mask/value `ffe007ff/70e00101` | set the task-order channel to `low2(r[src])`; bit 0 directly controls `FPM_TSn.ORD`; native ordering barriers use this spelling |
| `task.order.set src {encoding=op31, raw20_16=aux}` | mask/value `ffe007ff/73e00101` | set the same task-order channel; bit 0 directly controls `FPM_TSn.ORD` |
| `task.order.mode state` | mask/value `ff00ffff/6b00f901` | set the readback channel to `state & 3` without directly changing `FPM_TSn.ORD` |
| `task.order.read d` | `ffe0ffff/7800f901` | read the two-bit task-order channel |
| `task.pram_stage.set src, aux` | mask/value `ffe007ff/73e00104` | publish `0x80000000 OR (r[src] AND 0x00ffff00)` into the function-4 staging channel |
| `task.pram_stage.read d` | `ffe0ffff/7800f904` | read the function-4 staging channel |
| `task.pram_base.read d` | `ffe0ffff/7c00f904` | read the current task's Controller parameter-page base through function-4 read-32 |
| `task.set_end_nia aux, src` | mask/value `ffe007ff/73e00106` | copy `low24(r[src])` into the task's outbound End-NIA |
| `task.set_fqid src, aux` | mask/value `ffe007ff/77400104` | copy `low24(r[src])` into the active task's enqueue FQID; `aux` has no observed FQID effect |
| `unit0.f8.result d` | `7c00f808`, destination variable | transfer unit-0 function-8 result to `r[d]`; all sampled contexts returned zero |
| `frame.icad_a2_ops.set src, aux` | mask/value `ffe007ff/73e00107` | load the ICAD A2 operational-mode bits from `r[src] & 0xfe`; `.read` returns the cached value |
| `frame.icad_spid.set src, aux` (formerly `frame.error_rspid.set`) | mask/value `ffe007ff/77600107` | load VSPE bit 8 and relative SPID bits 5..0; `.read` exposes `0x80000000 | low9(r[src])` |
| `unit4.f17.submit1 src, aux` | mask/value `ffe007ff/77600111` | submit bit 0 of `r[src]`; read-32 exposes `0x80000000 | (r[src] & 1)` |
| `unit12.store32 src, address` | mask/value `ffe007ff/73600300` | store a word through unit 12; raw MURAM uses a word-aligned byte address |
| `unit12.load32 address, address_mirror` | mask/value `ffe007ff/77600300` | load a word through unit 12; the reference firmware mirrors `address` in the second field, which has no visible effect in crossed tests |
| `unit12.result d` | `7800fb00`, destination variable | retrieve the complete unit-12 load/store result |
| `unit.arg1 source, encoding_mirror` | mask/value `ffe007ff/77600401` | latch a raw shared fixed-unit argument; checksum-copy consumes it as a frame destination and `scan32` as a comparison value |
| `scan32.set_mask source, encoding_mirror` | mask/value `ffe007ff/77600402` | latch the mask for a 32-bit-entry MURAM scan; only bits 20..16 select the visible mask source |
| `unit16.f2.op31? source, auxiliary` | mask/value `ffe007ff/73e00402` | execute a retained unit-16 function-2 operation; it is not required by `scan32` and has no identified scalar, scan, checksum, or function-2 result-channel effect |
| `scan32 set_end, set_base` | mask/value `ffe007ff/41800000` | scan four-byte MURAM entries from `r[set_base]` for `r[set_end]+1` bytes using `(entry & mask) == (unit.arg1 & mask)` |
| `scan32.get_result destination` | mask/value `ffe0ffff/7800fc04` | return the first matching byte offset, or `0x80000000 | max(8, align_up(size, 8))` on a miss |
| `crc16.result d` | `7800fc00`, destination variable | retrieve raw reflected CRC-16/CCITT running state |
| `csum.init` | exact `73fffc01` | begin a new Internet-checksum running sum |
| `csum.setup` | exact `6f60fc06` | prepare the next checksum contribution without resetting the sum |
| `csum.setup.rev` | exact `6fe0fc06` | prepare the next mode-24 contribution with descending source and destination traversal |
| `csum.accum range, address, offset` | mask/value `ffe00000/40000000` | add `(range\|1)+1` current-frame bytes at `address+offset` as complete big-endian halfwords |
| `csumcopy.accum range, address, offset` | mask/value `ffe00000/43000000` | copy `range+1` source bytes to the latched destination while applying the scalar checksum/CRC equations |
| `csumcopy.accum.fixed encoded_length, address, offset` | mask/value `ffe00000/47000000` | apply fixed checksum/CRC lengths and copy to the latched destination; the eight-byte selector-3 copy is directly checked |
| `csum.result d` | `7800fc01`, destination variable | retrieve the folded, non-complemented Internet-checksum running sum |
| `match.set_gmask mirror, src` | mask/value `ffe007ff/73e00414` | load the shared match-engine bit mask from bits15..11's source; bits20..16 are an encoding mirror in native forms |
| `match.set_adbase aux, src` | mask/value `ffe007ff/73e00420` | latch `low24(r[src])` as the match result's Action Descriptor Base; source index 31 supplies zero |
| `keycmp.run left, right` | mask/value `ffe007ff/48000000` | compare `(r[left] >> 24) + 1` bytes at the two low-24-bit addresses; `r[right] >> 24` selects the right address space |
| `keycmp.status destination` | mask/value `ffe0ffff/7800fc10` | read zero for equality or one for mismatch from the most recent comparison |
| `unit0.startup2/3/4` | exact `777ff802`, `777ff803`, `777ff804` | ordered Controller-startup operations; the individual initialized resources are not externally identified |

### Free-TNUM allocation

Two consecutive `tnum.alloc` operations returned `0x80000005` and
`0x80000006`. This agrees with the manual: FPM owns the free-TNUM pool and can
prefetch a TNUM for Controller use. A bounded exhaustion run returned 123 valid
allocations and then two zero invalid results, establishing bit 31 as validity
and the low byte as TNUM. With caller TNUM 4 live, this accounts for the entire
128-entry pool plus four pre-existing package-created service tasks. The package
contains explicit allocator sites at words `0x261` and `0xb2c`; the four-slot
count is configuration-dependent rather than hardwired.

### Controller register-pair initialization

`regpair.init r6` changed primed values `r6=0x11223344` and
`r7=0xaabbccdd` to `r6=0` and `r7=0x41` on Controller 0. A complete migration
matrix then produced `(0,0x41)`, `(1,0x41)`, `(2,0x41)`, and `(3,0x41)` for
the same destination pair on Controllers 0 through 3. All sixteen canonical
even starts produce the same pair on Controller 1. The instruction therefore
initializes a register pair; it does not restore a TNUM-owned register image.

The startup path uses all even starts 2, 4, ..., 30, 0. Destination 31 is a
special sink, so only the r30 half of the final pair is scalar-observable. Odd
starts, the selector-31 result, and the architectural reason for constant
`0x41` remain unassigned.

### Current-task information

`task.info` returns

```text
bits 31:24 high task-source context
bits 23:16 TNUM
bits 15:8  PortID or source-specific context
bits 7:0   TNUM
```

Synthetic tasks 4, 5, and 6 returned `0x10040004`, `0x10050005`, and
`0x10060006`. A live receive task with PortID `0x0c` and TNUM `0x5f` returned
`0x8c5f0c5f`. The TNUM byte is duplicated. The context bytes are not generally
duplicates: synthetic requests have high context `0x10` and low context zero.

DPAA Reference Manual Table 5-255 shows that Controller task state retains
distinct start and end/current PortID, FQID, color, and NIA attributes for
debug matching. This supports a two-half interpretation of `task.info`: each
16-bit half contains a context identity byte and the TNUM, representing
source/start and current/end views. The receive value `0x8c5f0c5f` has PortID
`0x0c` in both context bytes after separating the mutable high flag, while
external requests distinguish the context bytes.
The ordering and exact context-byte subfields remain a strong hypothesis until
a task is observed while its current context differs from its original source.

Three fixed-TNUM synthetic-request experiments changed bit 31 from zero to one
after call-linked `task.boundary`, End-NIA `task.redispatch`, and retrigger plus
`task.handoff`. A broader valid-frame campaign then observed all four bit-31
transitions across `wait.cont`, including same-Controller changes in both
directions and a Controller migration with no change. Bit 31 is therefore
mutable task-source context. It is not a universal continuation phase,
Controller identity, or migration flag.

`task.info.set_low8` is the matching write-side operation for the low metadata
byte. Ten guarded executions produced

```text
task.info.after = (task.info.before & 0xffffff00) | (r[source] & 0xff)
```

for inputs `0`, `0x12`, `0x80`, `0xff`, and `0x12345678`. Crossed source
fields establish bits 20..16 as the source. Bits 15..11 did not alter the
visible result. The running task still completed as its original TNUM, so the
low byte is writable task metadata even though `task.info` normally duplicates
the TNUM there.

The alternate encoding `task.info.set_context.alt` (formerly `task.info.set_low14`)
replaces bits 15 and 13..0 while clearing reserved bit 14, matching `task.info.set_context`:

```text
task.info.after = (task.info.before & 0xffff0000) | (r[source] & 0xbfff)
```

Crossing r5 and r7 between bits 20..16 and bits 15..11 proves that bits 20..16
select the visible source. The auxiliary field does not alter `task.info` in
the two crossed cases; a hidden effect is not excluded.

`frame.next_nia` reads admission-time frame routing state rather than the live
port register. Pre-admission RFNE values `0x06`, `0x08`, `0x0a`, and `0x1a`
were returned exactly in four restored LS1046A tasks.

### End-NIA and redispatch

`task.set_end_nia` copies an outbound NIA into persistent task state. Changing
the source register afterward does not change the stored value; another
`task.set_end_nia` replaces it. The instruction does not invoke the action.
`task.redispatch` is the separate boundary that returns the live task to FPM,
which then dispatches its stored NIA.

Bits 15..11 select the NIA source. Bits 20..16 are printed as `aux`: they do
not select the dispatched NIA and are not an ordinary destination. Native code
duplicates the source number into `aux`, so the field cannot be declared
reserved. Values 0, 1, 3, 4, 9, 26, 27, 28, 29, and 31 have no observed effect
on tested Controller-engine dispatches. This bounded negative does not exclude
unobserved task state or another NIA engine.

### Active-task FQID update

The contextual name `task.set_fqid` comes from 39 sites in eight distinct FMan
streams. Every native site duplicates the two register fields. The two
external-hash sites take their value from the documented descriptor FQID or a
firmware-private enqueue result and immediately select Controller action
Prepare-to-Enqueue.

LS1046A hardware establishes the value equation. Four normal-Rx cases execute
`77529104`, `77539904`, `77529904`, and `77539104`, then send the active task
through BMI enqueue to QMI. QMan captures FQIDs `0x123456`, `0x654321`,
`0x123456`, and `0x654321`. Thus bits 20..16 select the register whose low 24
bits become the active task's enqueue FQID. Changing bits 15..11 between r18
and r19 does not affect that FQID. Both registers are preserved.

The older same-task campaign remains useful negative evidence: `task.info` and
FPM `DRD0` through `DRD3` do not expose the FQID. Its purported r19/r18 word
`77539004` was malformed because fixed selector bit 8 was clear; the corrected
word is `77539104`. Earlier DRD changes came from another concurrently
executing task and are retracted.

## Scheduler-boundary task operations

The task-control instructions below operate on FPM scheduling state rather
than the scalar register file:

| Mnemonic | Encoding | Effect |
|---|---|---|
| `task.set_cont target` | `261fhhhh` | install a signed-PC-relative word continuation |
| `task.handoff` | `281ff800` | publish the installed continuation in `DRD0` as `word << 6`, then yield |
| `task.redispatch` | `283ff800` | submit the live task through its stored End NIA |
| `task.boundary data, cont` | `2c2.....` with low 11 bits zero | save task data and continuation sources, then yield |
| `task.retrigger` | `203ff800` | arm retrigger for the next scheduler boundary |
| `task.retrigger.default_cont` | `263f003d` | arm retrigger and replace the continuation with the word-one sentinel |
| `task.complete_cont src` | mask/value `ffff07ff/2c1f0000` | publish `code_coordinate(r[src]) << 6` in DRD0 and complete the current task without entering that continuation in the same invocation |

Exact `9c09f401`, formerly listed here as `task.complete`, belongs to the `98-9F`
conditional register-indirect family: it tests r9 bit 31 and directly returns
through r30 when that bit is clear. Its functional mnemonic is
`brbitclr.ind r9, 31, r30`.

For ordinary `task.boundary` selectors, bits 20..16 select the source stored as
`DRD2[1:0] = source[15:14]` and `DRD3[31:18] = source[13:0]`, and bits 15..11 select the continuation stored as
`DRD0 = continuation << 6`. Continuation selector 30 reads the call-link register normally: after
`call14` places word `0x403` in r30, the boundary publishes `DRD0=0x100c0`
and FPM resumes at word `0x403`. The resumed scalar r30 is zero.

With no pair initializer, r5=`0x1234` survives a same-Controller boundary but
does not follow the task to another Controller. The task continuation in DRD0
does follow the TNUM. This separates Controller-local scalar state from
FPM-owned task continuation state.

`wait.cont` has no general ordinary-register save contract. Two
Controller-0-only DMA-backed runs establish r0=r3=0 after the wait whether or
not Arm admits external-request task 4. A follow-up bank pass over r1-r2 and
r4-r30 records the native path's retained, entry-value, updated-context, zero,
and DMA-cleared outcomes. A forced interleave resolves their interpretation:
on sole Controllers 0 and 1, task 4 assigns r24=`0x74247424` while the receive
task waits, and the receive continuation observes that exact value instead of
its own pre-wait r24=`0x5a245a24`. `wait.cont` therefore releases a Controller
whose ordinary register file remains live for the next task. Code must save
needed values in task-carried or shared state before waiting. The experiment
does not claim special treatment for or against every other register.

A separate explicit-handoff matrix resolves r0 at that boundary. Initial
receive-task entry returns `controller.id` through r0 for all four Controllers.
After a verified nontrivial scalar write, handoff replaces r0 with the resumed
Controller ID before the continuation's first instruction. This happens for
both same-Controller and migrating readmission. r0 is therefore writable
within a phase but explicitly initialized by these dispatch paths. Two
six-case matrices establish the identical rule for `task.boundary`, with and
without `task.retrigger`. A third six-case matrix establishes the same rule for
`task.redispatch` through intercepted Controller action `0x1a`.

That combined campaign also shows that D8C0 bits20..16 input selectors 0 and
26-31 expose Controller ID at raw receive/action entry. The selector-30 and
selector-31 forms retain selector 31 in bits15..11 as scalar zero, so the
hardware itself demonstrates that the first- and second-input namespaces are
not interchangeable. The result must not be generalized to result or
memory-address fields.

Only one acquired site uses an ordinary task-data selector. At word `0x2c8`,
the Type-00 Custom Classifier Action Descriptor path executes
`task.boundary r24, r4`. Its preceding type tests establish that r24 is the
descriptor's first word. Table 5-465 places the 24-bit FQID in its low 24 bits,
so the 16-bit published value is the numeric low FQID half. The following r25
word holds `NextActionDescriptorIndex`; that interpretation is therefore
excluded. This is strong evidence for classification-result state, but does
not make DRD2/DRD3 an automatic view of active-task FQID: isolated
`task.set_fqid` operations leave the DRDs unchanged.

`task.retrigger` falls through normally when isolated. Its effect becomes
visible at `task.handoff`, which repeatedly readmits the task while preserving
an explicitly installed continuation. `task.retrigger.default_cont` has the
same retrigger effect but overwrites a prior continuation with word one; a
later `task.set_cont` replaces that sentinel. The terminal state observed after
exact `9c09f401` belongs to the downstream return path. The old test had primed
r30 before native word `0xc60c3074`, which overwrote the intended coordinate;
it therefore did not test r30 as the instruction's target. A corrected
same-invocation construction confirms r30 as an ordinary target register.

The direct `FMFP_TSn` correlation experiment follows one PortID-associated
receive TNUM through `task.retrigger`, `task.set_cont`, and `task.handoff`.
Exact `task.retrigger` preserves the complete status word `0x00800001` and all
four DRDs: in particular, `NIG` remains clear. Handoff then readmits the same
TNUM with `DISPC` advanced from 1 to 2. In two runs, the initial and armed
phases both executed on controller 1; readmission used controller 0 once and
controller 1 once. The retrigger latch is hidden task state, not
`FMFP_TSn[NIG]`, and handoff permits but does not require Controller migration.

### Frame base

`frame.base` is the current-frame coordinate consumed by frame-relative memory
operations. Live PortID-12 tasks provide a nonzero base, allowing the write
forms to be checked directly. Crossed-field cases establish bits 20..16 as the
source and the following equations:

```text
frame.base.merge_lo8: frame_base = (frame_base & 0xffffff00) | low8(r[source])
frame.base.set:       frame_base = r[source]
frame.base.merge_hi8: frame_base = (frame_base & 0x00ffffff) | (r[source] & 0xff000000)
```

The auxiliary bits 15..11 had no visible contribution in these native forms.
The campaign restored the original frame base before releasing each task.

### Classifier setup

The two unit-16 setup operations map directly onto fields in the documented
Custom Classification Action Descriptor and also configure `keycmp.run`.
`match.set_adbase` takes the low
24 bits of the bits15..11 source register. Crossed-field readback proves the
source field, and all 44 Action Descriptor Base sites use `r24`, loaded from
descriptor offset zero where the manual defines the 24-bit Action Descriptor
Base. For `keycmp.run`, equality publishes the base in `r0` and mismatch
publishes `base | 0x10`. Hardware checks cover bases zero, one, and `0xe420`.
Source index 31 is the architectural zero source, so exact `0x73fffc20`
decodes as `match.set_adbase r31, zero`. It is not a separate key-comparator
preparation operation. A reset-clean comparison with no match configuration
stalls before frame consumption, while ordinary function-32 configurations
using sources 1 and 16 complete normally.

`keycmp.run` is a register-parameterized operation. Bits 20..16 select the
left descriptor and bits 15..11 select the right descriptor. In the left
descriptor, bits 31..24 are the inclusive final-byte index and bits 23..0 are
the byte address. In the right descriptor, bits 31..24 select the tested
address space and bits 23..0 are the byte address. Hardware tests cover
endpoints 0, 1, 3, 7, and 15. Mismatches at each endpoint return status one;
mismatches one byte beyond endpoints 0, 1, 3, and 7 are ignored. Omitting the
operation preserves the preceding status, proving that `keycmp.run` publishes
the value consumed by `keycmp.status`.

`match.set_gmask` occurs in handlers for classifier operations `0x25`,
`0x26`, `0x28`, and `0x2b`. In each handler, `r5` comes from descriptor offset
`0x0c`, documented as GMASK for all four operations. A crossed-field
operation-`0x28` campaign establishes bits15..11 as
the source: r6=`0xffffffff` makes an altered key suffix mismatch in `r5,r6`
order, while r5=`0xffff0000` masks that suffix and matches in `r6,r5` order.
Bits20..16 make no observed contribution.

The same mask applies to `keycmp.run`. With GMASK equal to one, changing bit
zero of the first byte of an eight-byte key is ignored, while changing bit
zero of the final byte reports mismatch. GMASK bit zero therefore selects bit
zero of the final compared byte. The remaining bit ordering follows the
documented classifier convention but has not been exhaustively swept in the
byte comparator.

AGE handling is the distinct descriptor operation `0x2d`. Its handler contains
no `match.set_gmask`. With four valid keys and the mismatch entry selected,
exact `ccmatch.lookup` changes descriptor word C from `0xffffffff` to
`0xf7ffffff`, clearing bit 27 for table position 4. Checkpoints before handler
words `0x0488..0x048b` and immediately before lookup at `0x048c` all retain
`0xffffffff`. The lookup therefore performs action selection and the atomic
AGE update as one classifier operation.

### Other bounded unit channels

Function 1 is task ordering state. Both register-source forms of
`task.order.set` retain `low2(r[src])`, and `task.order.read` returns those
two bits. In six guarded live-task cases, source values 0, 1, 2, and 3 caused
the documented `FPM_TSn.ORD` bit to be clear, set, clear, and set. The exact
operation-7 zero-versus-two pair produced the same complete task-status word,
so retained bit 1 has no visible task-status effect in that comparison.

Native operation-7 sites load one and immediately execute `wait.cont` in the
external-request-0 and host-command synchronization paths. It is therefore
the spelling used to establish an ordering barrier. Operation 31 appears in
independent-mode transmit paths and commonly receives zero, clearing `ORD`.
The hidden distinction between the two write spellings and the purpose of
channel bit 1 remain unresolved.

The immediate form uses `6b NN f901`. Values 0, 1, 2, 3, 15, and 255 read
back as `NN & 3`; values zero through three all preserve a cleared scheduler
`ORD` bit. The acquired state-two form immediately precedes `wait.cont`.

### Controller parameter-page channels

`task.pram_base.read` is the function-4 read-32 form. It returns the
256-byte-aligned base of the current task's FMan Controller parameter page.
This identity is causal rather than a static name match: changing the RX
task's configured parameter page from `0x21a00` to `0x21e00` changed read-32
by exactly `0x400`, while a paired `frame.base` read returned a separate frame
coordinate.

Function-4 read-0 is a different channel. It is named `task.pram_stage.read`,
and its writer is `task.pram_stage.set`:

```text
task.pram_stage.set: stage = 0x80000000 | (r[source] & 0x00ffff00)
task.pram_stage.read: r[destination] = stage
task.pram_base.read:  r[destination] = current Controller parameter-page base
```

Six read-only live-task cases returned `0x8d00`, `0xcc00`, or `0xe400` from
read-0 while read-32 consistently returned the current `0x21a00` page. Four
cases crossed `task.boundary`; both values survived unchanged and the task
remained on the same Controller. A second campaign then redispatched the same
TNUM while disabling three Controllers at a time. It covered all four possible
destination Controllers: six cases changed Controller and two were
same-Controller controls. Both values remained exact across every redispatch.
They are task-carried state, not Controller-local latches. Read-0 is neither an
alias of the current base nor automatically consumed by an ordinary boundary.
At the before, armed, and resumed stops of all four read-0 migration cases, its
value also matched the same TNUM's host-visible debug state exactly:

```text
task.pram_stage = (FMFP_DRD1 & 0xfff00000) >> 12
```

This locates the channel in FPM-owned task data. Four further paired reads
compared it with the function-3 active `frame.base`; every pair differed, so it
is not merely a second spelling for the active frame-base register.

The native IP-reassembly timeout path uses the staging writer while constructing
a new task: it allocates a 256-byte page, stages that page here, and separately
sets the new task's frame base and continuation. An isolated staging write
followed only by `task.boundary` stranded the frame and required an FMan reset.
The writer is therefore one element of a larger task-construction transaction,
not a standalone update of the current task's base. The commit consumer and
the staged coordinate's complete semantic identity remain unresolved.

Function 7 is the current-frame action interface. `frame.icad_a2_ops.set`
loads exact IC offset `0x14`, the documented ICAD A2 byte. Native bit tests and
updates map one-for-one to `EBD`, `EBAD`, `FWD`, `NL`, `CWD`, and `NENQ`;
`VSPE` is excluded by the instruction's `& 0xfe` equation.
`frame.icad_spid.set` (formerly `frame.error_rspid.set`) consumes the low nine bits of the documented per-port
parameter word at offset `0x40`: bit 8 is the required firmware marker and
bits 5..0 are `ErrorRSPID`. Its consumers test bit 8 before applying the
documented error/discard workaround.
Board probe p3c (2026-11-17) showed the same state selects the BMI
allocation profile for an ordinary Rx frame (`(1<<8)|2` -> pool 8, offset 12),
so it is the frame's general ICAD storage-profile select; v210 only happens to
use it for ErrorRSPID.

`unit4.f17.submit1` installs a one-bit payload and raises a separate pending
marker in bit 31. Before a task boundary, read-32 returns
`0x80000000 | payload`. After `task.boundary`, read-32 returns the same payload
with bit 31 clear. A sequential control preserves both fields. Four boundary
cases and two controls establish this independently for payload zero and one.
The payload's task-versus-Controller scope remains unresolved because the
resumed-task detector did not identify the resumed task in this campaign.

The static distribution gives the payload a narrower likely role. Exact
read/modify/submit pairs occur in all acquired FMan-v3 IPACC and CAPWAP
streams, but not in any acquired FMan-v2-era stream. Two sites explicitly
clear and set the low bit in the IP-acceleration body. The IPACC release note
separately records that FMan v3 enabled IP-fragment interleaving, and the DPAA
manual describes the corresponding last-fragment ordering rule. This makes
fragment-interleaving/order state the leading interpretation, but it remains
a static correlation until controlled fragment traffic changes with the bit.
`unit0.f8.result` is an ordinary destination-writing read, but the sampled live
and synthetic contexts all returned zero, so its producer is not yet known.
It is not a required `task.boundary` resume acknowledgement: four guarded
programs covered read/read, omit/read, read/omit, and omit/omit around two
consecutive boundaries. Every program completed both resumptions and recovered
the frame, and the omit/read case still returned zero from its second read.
The native post-dispatch placement therefore reflects a different result or
side effect than boundary acknowledgement.

The same read was placed directly after `wait.cont` in the existing guarded
eight-byte DMA probe. Both the aligned and byte-unaligned DMA copied the exact
expected data, then `unit0.f8.result` returned zero. This excludes the normal
successful-DMA completion value as its result. An exceptional completion
status, or a result produced by some other fixed-unit operation, remains
possible.

The native independent-receive entry at word `0x095a` was also run with the
read replaced by `nop`. Three consecutive frames completed byte-for-byte and
the original I-RAM word was restored. Function 8 is therefore not a mandatory
entry acknowledgement or cleanup operation for this action. Its static use is
nevertheless universal: 244 sites across all eight deduplicated acquired FMan
streams use r25, and all 34 sites in the reference stream are action or
resumption block entries. The emitted program treats the scalar result as a
discarded entry result.

The exact unit-0 operations `unit0.startup2`, `unit0.startup3`, and
`unit0.startup4` occur once, in that order, in every examined FMan and legacy
QE stream. An incomplete subset publishes no ordinary scalar and leaves
selector 16 clear. The complete triplet also leaves selector 16 clear. Each
operation alone, every native-order two-operation subset, and the complete
triplet execute safely without publishing an ordinary scalar. Their
cross-generation placement identifies them as Controller-startup operations,
but no completion predicate or initialized resource has been identified.
Re-executing each operation, or the complete triplet, between two controlled
`scan32` operations preserves the comparison argument, mask, completed result,
and following hit or miss. The triplet therefore does not initialize or reset
the visible scan state. Whether startup order is enforced remains unresolved.

### Unit 12 and unit 16

These selectors are fixed-unit interfaces, not hidden scalar registers.
Unit 12 is the 32-bit FMan-local memory interface. `unit12.load32` reads a
word-aligned address into the unit result and `unit12.result` transfers it to
an ordinary register. Raw MURAM addresses `0x21c00`, `+1`, `+4`, and `+8` returned words
`0x11223344`, `0x11223344`, `0xa5b6c7d8`, and `0x01020304` from a controlled
sentinel array. Crossed fields prove that bits 20..16 select the load address;
bits 15..11 have no visible load-result effect and preserve their selected
register. All 72 reference-firmware loads duplicate the address register in
both fields, so the second is retained as `address_mirror` for exact assembly.
`unit12.store32` uses bits 20..16 for data and bits 15..11 for the address,
stores the complete word, and publishes that word as the result. It does not
require a preceding load. The same scalar-address path reaches the host-visible
internal module map: nine reads spanning FPM, DMA, IRAM control, Parser, and
BMI agree exactly with ARM MMIO. C6 loads a zero-extended 24-bit immediate into
r30; constructing the same address in r3 gives the same unit-12 result, so C6
has no hidden transaction-state effect. A plain coherent DDR bus address does
not belong to this direct space: three reads of owned address `0x83602200`
returned zero rather than its preserved `0x5a12c0de` sentinel, while that same
allocation supported the native-frame baseline. Exact `7362f300` is
`unit12.store32 r2, r30`, which explains the established FPM EXTC write.
Prefixes `0x80000000` and `0xc0000000` do not alias raw MURAM; their meanings,
and any separately configured external aperture, remain unresolved.

In checksum-copy paths, `unit.arg1` latches a current-frame destination coordinate from the
bits20..16 register. Modes 24 and 56 then copy their source range to that
coordinate while updating checksum state. Crossed r5/r6 tests prove that
bits15..11 do not select the destination. All 19 native instructions duplicate
the destination register there, so the field remains explicit as
`encoding_mirror` for exact round-trip assembly. The setup instruction itself
neither copies bytes nor changes either checksum accumulator.

Mode 24 copied exact 1-, 4-, 8-, and 16-byte source ranges. Fixed selector 3
copied eight bytes. Mode 0 performed identical checksum arithmetic without a
copy, establishing that copying belongs to modes 24/56 rather than destination
setup alone. One no-submit execution reused a prior destination, supporting a
persistent Controller-local latch; identified-Controller lifetime tests remain
open.

`crc16.result` transfers a controller-local reflected CRC-16/CCITT running
state. Checksum contributions advance it with the right-shifting polynomial
`0x8408`, prior result as state, and no final XOR; 558/558 controlled
transitions match. In modes 0 and 24, the Internet checksum consumes
`(range|1)+1` bytes while CRC consumes exactly `range+1` bytes.
The fixed form feeds 1/1/4/8/16/32/48/64 bytes to CRC while feeding
2/2/4/8/16/32/48/64 bytes to the Internet checksum. `csum.init` resets only
the Internet-checksum state. `crc16.init` resets CRC to zero without changing
the Internet sum, and the next contribution starts from zero. Destination
setup leaves both arithmetic states unchanged; it configures only the copy
side of modes 24/56.

## Predicate state is separate

The branch-visible predicates are C, Z, N, V, sticky overflow, ordered
relations, zero-in-lane tests, and instruction-specific acquisition state.
Ordinary condition-producing instructions publish them; non-producing forms
preserve them. Tests that set the known predicates before `task.redispatch`
found them clear when the task re-entered, even on the same controller.

Destination 31 on a unit-result instruction can publish a result into this
special namespace, and bitwise ALU operations targeting `r31` (`a == 31, c == 31`
on 3-register bitwise ops and `bset32`/`bclr32`, or bitwise 16-bit immediates on
`r31`) read the packed 32-bit status word (`p[k]` at bit `31 - k`, bit 0 = `1`)
on port A, while non-`discard` ALU writes to `r31` write bits `31..1` directly
into `p[0..30]` (clearing sticky overflow `p[9]` via `andn32 r31, r31, 0x00400000`,
etc.; when `{publish}` is also set, publication drives `p[0..15]` and the scalar
result writes `p[16..30]`). Ordinary `cmp32`, `add32`/`sub32`, port B, and ALU
instructions targeting other registers (`c != 31`) still read source index 31 as
scalar zero.

## Retired placeholder names

The exact words formerly named `special.241f?` and `special.9bff?` are not
members of the 70-7F interface. Hardware follow-up identifies them as
`task.set_cont.reg r5` and `callind.comp r7`, respectively. Their former
`state` names recorded missing semantics rather than a common unit.

Historical generated reports retain old `state.*` text where it records the
terminology used at the time of an experiment. Canonical disassembly, assembly
syntax, and the instruction table use the taxonomy above.

## Remaining questions

The highest-value unresolved items are:

* ordering and exact source-specific meanings of the two apparent `task.info`
  identity halves;
* direct QMI confirmation and the two source-field roles of `task.set_fqid`;
* the generic task-data field name and consumer represented by the DRD2/DRD3
  payload beyond its demonstrated low-FQID use;
* the hidden task-state location for retrigger;
* the scheduler policy for Controller selection at continuation readmission;
* an observable role, if any, for `task.set_end_nia` bits 20..16 outside the
  tested Controller-engine dispatch path;
* unit-12 input/result bit meanings under owned native inputs;
* the producer and nonzero result states for `unit0.f8.result` (ordinary
  successful DMA and mandatory boundary acknowledgement are excluded);
* the architectural consumers of unit-4 functions 7 and 17 and the meaning of
  their read-32 validity envelope;
* the complete transaction that commits `task.pram_stage.set`, including the
  consumer of its bit-31 marker and the exact identity of its DRD1 pointer;
* the individual resources initialized by `unit0.startup2/3/4`;
* the positive effect, if any, of retained `unit16.f2.op31?`; scalar operands,
  both function-2 result channels, checksum state, MURAM, and complete
  `scan32` state are excluded, and all established scalar predicates p0-p15
  are preserved;
* the allocation-failure result of `tnum.alloc`;
* odd pair indices and the architectural reason for `regpair.init` constant `0x41`.
