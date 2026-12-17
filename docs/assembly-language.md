# Assembly language

The semantic syntax is the default frontend for `qe-disasm` and `qe-asm`.
An instruction has a base mnemonic, positional data operands, and at most one
decorator block:

```asm
    add32 r7, r5, r6
    add32 r7, r5, r6 {publish}
    add32 r5, r6 {discard, publish, raw10_6=0x7}
    add32 r7, r5, r6 {select=p12}
    add32 r7, r5, r6 {select=!p12}
    call subroutine {next}
```

The base mnemonic names the architectural operation. Positional operands carry
ordinary data, registers, widths, and table sizes. Decorators are reserved for
orthogonal behavior that changes how the same operation executes:

| Decorator | Meaning |
|---|---|
| `discard` | Compute the value without writing a scalar destination. |
| `publish` | Apply the operation's documented result-predicate update. |
| `carry` | Include predicate `p0` as the arithmetic carry input. Rotate-through-carry forms also replace `p0` with the shifted-out bit when they publish. |
| `borrow` | Subtract predicate `p0` as an incoming borrow without implying a predicate update. |
| `increment` | Select constant one as the arithmetic carry input. In the D8 addition family this is mutually exclusive with `carry`. |
| `decrement` | Select constant one as the arithmetic borrow input. In the DC subtraction family this is mutually exclusive with `borrow`. |
| `reverse` | Complement a five-bit index or count, using `(31 - value) & 31`; the affected operation defines whether that value is a bit index or a shift count. |
| `swap8`, `bswap`, `bitrev8` | Apply the named byte-pair swap, byte-order reversal, or per-byte bit reversal to the computed result. |
| `rol16`, `lsr8`, `lsr1`, `low16` | Apply the named fixed result transform after the base ALU operation. |
| `increment_count` | Add one modulo 32 to a register-supplied rotate count. |
| `descending` | Traverse a configured source and destination range from its endpoints toward lower addresses. |
| `select=pN` | Use the operation result when predicate `pN` is set; otherwise pass through the left/false source defined for that operation. |
| `select=!pN` | Use the operation result when predicate `pN` is clear. |
| `next` | Execute the following instruction before completing the transfer. This replaces the former `.comp` mnemonic suffix. |

Two controls exist only for lossless binary reproduction. They do not describe
additional behavior:

| Encoding control | Meaning |
|---|---|
| `encoding=name` | Select a behaviorally equivalent or not-yet-distinguished machine encoding. |
| `rawH_L=value` | Preserve a field whose positive architectural purpose is unresolved or absent. |

Canonical output orders decorators as `discard`, `publish`, `carry`, `borrow`,
`increment`, or `decrement`, then `reverse`, result transforms, `select`, `next`,
`encoding`, and raw fields. The
assembler accepts them in any order. A combination is legal only when
`isa/semantic-syntax.yaml` maps it to an evidence-backed encoding; unsupported
combinations are errors.

For the scalar D-family, the four ordinary combinations are explicit:

```asm
    add32 r5, r6 {discard, increment, raw10_6=0x7}          ; no visible result
    add32 r5, r6 {discard, publish, increment, raw10_6=0x7} ; predicates only
    add32 r7, r5, r6 {increment}                            ; scalar result only
    add32 r7, r5, r6 {publish, increment}                   ; scalar and predicates
```

Encoding bit 22 distinguishes discard from store, and bit 21 distinguishes
predicate preservation from publication. Bits 10..6 are labeled
conditionally where necessary: they select the destination when bit 22 writes
a result and remain a preserved raw field when bit 22 discards it.

An operation is one behavioral family even when its register and immediate forms,
or its decorated forms, use substantially different encodings. Such a merge is
made only when both encodings have been characterized and their equations
differ exactly by the displayed operand source or decorator. When encodings
differ only in an established decorator-selector bit, the family relationship
is presumed unless a measured counterexample disproves it.

Established one-bit behavior relationships:

| Bit | Decorator axis | Zero | One |
|---:|---|---|---|
| 22 | result write | discard the scalar result | write the scalar result |
| 21 | `publish` | preserve predicate state | publish result predicates |
| 23 | D8 carry source | use encoded bit 0 (`0` or `1`) | use incoming predicate `p0`; bit 0 is ignored |
| 23 | DC borrow source | use encoded bit 0 (`0` or `1`) | use incoming predicate `p0`; bit 0 is ignored |
| 0 | D8 constant carry | add zero | add one when bit 23 is clear; ignored when bit 23 is set |
| 0 | DC constant borrow | subtract zero | subtract one when bit 23 is clear; ignored when bit 23 is set |
| 26 | `reverse` | use the low-five-bit index/count | use `31 - low_five_bits` |
| 26 | `next` | execute the next instruction once before transfer | transfer immediately |
| 0 | `select` polarity | test selected predicate set | test selected predicate clear |

These bit meanings are local to a demonstrated encoding component; they are
not global meanings for those word bits. In the D8 addition component,
`0xd8c00038` is the destination-writing `add32 {carry}` form: it computes
`left + right + p0` and preserves predicate state.

The high-half immediate subtraction component is likewise complete: the
writing-and-publishing `E460` quadrant computes `rD - (imm16 << 16)` modulo
32 bits as `subhi16 rD, imm16 {publish}`.

The D8 addition family does not have separate `add1` and carry-add datapaths.
Bit 23 selects whether carry-in comes from encoded bit 0 or predicate `p0`.
Thus low bit 1 means `{increment}` only when bit 23 is clear; it is an ignored
encoding bit when bit 23 is set. The assembler emits bit 0 clear for `{carry}`
and uses `{encoding=constant-one-bit}` only to reproduce a noncanonical alias.
There is no separate `add1` mnemonic; source must use `add32 {increment}`.
The DC subtraction family uses the same source-multiplexer structure:
`borrow_in = bit23 ? p0 : bit0`. Source uses `sub32 {decrement}` for constant
one and `sub32 {borrow}` for incoming p0; these decorators cannot be combined.
The assembler clears bit 0 for `{borrow}`, while lossless disassembly of a
bit-23-plus-bit-0 alias adds `{encoding=constant-one-bit}`. There is no
separate `sub1` mnemonic. The non-writing immediate-ALU
forms have no visible architectural result: they discard the computed value
and preserve predicates.

High-half, low-half, and byte-lane immediate ALU operations use the same
`discard` and `publish` controls:

```asm
    addhi16 r5, 0x1234
    subhi16 r5, 0x1234 {borrow, publish}
    ornlo16 r5, 0x00ff {publish}
    addlane8 r7, r5, 2, 0x35
    andlane8 r5, 3, 0xff {discard, raw15_11=0}
```

`subhi16 {borrow}` subtracts incoming predicate `p0` in addition to the
shifted immediate. For byte-lane operations, lane zero denotes bits 31..24
and lane three denotes bits 7..0. Discarded lane forms retain the encoded
destination field as `raw15_11` for lossless reproduction.

D0 conditional addition and D3 conditional selection use `select=pN` or
`select=!pN` with the same result controls:

```asm
    add32 r7, r5, r6 {select=p25}
    add32 r5, r6 {discard, publish, select=!p30, raw10_6=0}
    select32 r7, r5, r6 {publish, select=p16}
```

Conditional ADD passes through the left input when its condition is false.
Conditional SELECT chooses its false-source input when its condition is false.
Both accept p0 through p31.

The same eight-value result-transform selector is accepted on `and32`,
`orn32`, `or32`, `andn32`, `xor32`, `xnor32`, `add32`, and `sub32`:

```asm
    xor32 r7, r5, r6 {bitrev8}
    add32 r7, r5, r6 {publish, low16}
    sub32 r7, r5, r6 {publish, bswap}
```

The transform is applied after the base operation. For transformed addition
and subtraction, published `p0` is respectively carry or unsigned borrow from
the untransformed arithmetic operation; `p15` (bit 16, exact `0x80000000`) is
likewise evaluated on the untransformed 32-bit ALU result across both
arithmetic and logical transformed operations, while predicates describing zero,
sign, and halfword/byte zero classes use the transformed value.

Predicate-selected D6 forms use the existing `select` decorator. The lower
half performs XNOR. The upper half sets an immediate bit using MSB-first index
numbering, expressed by `reverse`:

```asm
    xnor32 r7, r5, r6 {publish, select=!p10}
    bset32 r7, r5, 6 {reverse, select=p3}
```

On the false path these operations return the unchanged left input. The
semantic assembler admits selectors p0 through p15; p16 through p31 remain
outside the established D6 field.

The assembler accepts only exact forms present in `isa/semantic-syntax.yaml`.

Carry is part of the `add32` family rather than a separate `adc32` operation:

```asm
    add32 left, right {discard, carry, raw10_6=0}
    add32 destination, left, right {publish, carry}
```

All four combinations of scalar-result write and predicate publication are
hardware-confirmed with carry disabled and enabled.

Register and immediate count/source forms use the same operation name when the
measured operation is otherwise the same. Thus `asr32`, `lsl32`, `lsr32`,
`rol32`, `ror32`, `bfins32`, and `rotmask32` select their concrete
encoding from operand types. `ror32 {carry}` denotes the characterized
33-bit rotate through `p0`; `lsl32 {reverse}` uses the complemented register
count; `ror32 {increment_count}` uses `(r[count] + 1) & 31`. Exact result
transforms are decorators as well. `and32`, `or32`, `andn32`, and `orn32`
admit the complete `{bitrev8}`, `{swap8}`, `{rol16}`, `{lsr8}`, `{lsr1}`,
`{low16}`, `{bswap}`, or undecorated transform choice, independently of
`{discard}` and `{publish}`. These eight choices exhaust the three-bit transform
selector in word bits 5..3; there are no additional transform-enum values. For
example:

```asm
andn32 r7, r5, r6 {publish, low16}
orn32  r5, r6 {discard, lsr8, raw10_6=7}
```

The syntax follows four grouping rules:

1. Different arithmetic, transfer, or state effects use different base
   mnemonics.
2. A normal variable such as a DMA width or jump-table size is a positional
   operand, not a decorator.
3. An orthogonal execution mode such as predicate publication or execution of
   the next word is a decorator.
4. A family merge across non-selector encodings requires complete equations for
   both sides and evidence that the displayed operand source or decorator is
   their only behavioral difference.

Absence of `publish` does not assert that every hidden predicate is preserved.
It means that the encoding is not one of the characterized result-publishing
forms. Several otherwise understood retained encodings still need a complete
predicate test.

For example, `sub32 r7, r5, r6 {select=p12}` is not an instruction that
sometimes does nothing. If `p12` is clear it writes `r5` unchanged to
`r7`. The same pass-through equation applies to the confirmed conditional
`and32`, `or32`, `andn32`, `orn32`, and `not32` grids. With `{publish}`, the
false path publishes logical (`load`) conditions from `r5` (clearing `p0`, `p8`,
`p10`, and `p11` even on `sub32`); it does not preserve the incoming predicate
state. This behavior matters when translating code to a higher-level IR.

Targeting `r31` (`c == 31`) in non-arithmetic D-family ALU operations (`and32`,
`or32`, `xor32`, `xnor32`, `andn32`, `orn32`, `not32` `D7`/`DD`, `select32`,
`bset32`, `bclr32`, plus bitwise 16-bit immediates and `not32` `EE4` on `r31`)
accesses the 32-bit packed status/predicate register (`p[k]` at bit `31 - k`,
bit 0 hardwired `1`):
when `a == 31` and `c == 31` (even with `{discard}`), port A reads the packed
status word instead of zero (port B and `add32`/`sub32` still read zero).
Non-`discard` writes whose destination is in bits `10..6` (3-register ALU,
`not32` `D7`/`DD`, `select32`, shifts/rotates, `bset32`/`bclr32`, `clz*`,
`merge*`, `rotmask32`) or `imm16`/`not32` `EE4` (`a == 31`) update `p[0..30]`
directly (using the pre-transform result on 3-register forms; when `{publish}`
is also set, publication drives `p[0..15]` while the scalar result writes
`p[16..30]`), whereas bits-`15..11` destination forms (`lane8`,
`bfins*`, `rotcombine`, `not32` `F64`, memory loads) drop writes to `r31`. For
example, `andn32 r31, r31, mask` without `{publish}` clears selected status
bits including sticky overflow `p9` (`0x00400000`).

Encoding-specific mnemonics from `isa/encodings.yaml` remain accepted as a
lossless research interface.

Representative normalized families are:

```asm
    jmptbl r4, table, 32
    jmptbl r4, table, 32 {next}

    dma.read  r18, r8, 8
    dma.read  r18, r8, configured
    dma.write r12, r3, 2

    mov32 r7, r5 {encoding=d4a, raw15_11=0}
    csum.crc32.accum r1, r2, 0
```

Here `32`, `8`, `configured`, and `2` select ordinary operation parameters.
`next` changes control-flow behavior. `encoding=d4a` and `raw15_11=0` merely
retain one exact copy encoding and its behaviorally unused field.

A dot inside a base mnemonic is part of the operation name, usually a namespace
or a materially different interface: `task.order.read`, `memw.read`, and
`ld.sm.readz` are examples. It is not a decorator. Braces are the only decorator
syntax. Memory width remains conventional mnemonic syntax (`memb`, `memh`,
`memw`, `memd`) because it changes the value and register shape, whereas DMA
width is an ordinary operand of the same transfer operation. A trailing `?`
marks a project name whose full effect is still incomplete.

The default architecture profile is `ls1046a-fman`; `legacy-qe` is available
for demonstrated older incompatible forms. The permanent lossless core supports
`.arch`, labels, `.risc`, `.org`, `.word`, integer expressions, and symbol
references:

```asm
.arch ls1046a-fman
.risc 0
.org 0x0

risc0_base:
    .word 0x12345678
```

The encoding-level research syntax includes neutral provisional forms:

```asm
    li24.r30        0xc3074
    unit12.store32 r2, r30
    fill.ff
    park.cont       target
    wait.cont       target
    xfer14.2e5f.comp target
    xfer14.2e5f.comp.alias 0x1, target
    pcrel16.ab?     0x13ff, target
    brbitset14      r0, 28, target
    brbitclr14.comp r2, 29, target
    brbitclr14      r3, 29, target
    xfer14.a3ff.comp? 0x0, target
    xfer14.a7ff?    0x0, target
    xfer14.b3ff.comp target
    xfer14.b7ff?    target
    pcrel16.93?     0x7d, target
    pcrel16.97pos?  0x1, 0x12, target
    jmptbl2.97?     index, table
    jmptbl2.97.alias? index, raw15_14, table
    jmptbl4.97?     index, table
    jmptbl4.97.alias? index, raw15_14, table
    jmptbl8.97?     index, table
    jmptbl8.97.alias? index, raw15_14, table
    jmptbl16.97?    index, table
    jmptbl16.97.alias? index, raw15_14, table
    jmptbl32.97?    index, table
    jmptbl32.97.alias? index, raw15_14, table
    jmptbl64.97?    index, table
    jmptbl64.97.alias? index, raw15_14, table
    jmptbl128.97?   index, table
    jmptbl128.97.alias? index, raw15_14, table
    jmptbl256.97?   index, table
    jmptbl256.97.alias? index, raw15_14, table
    jmptbl2.93.comp?   index, table
    jmptbl4.93.comp?   index, table
    jmptbl8.93.comp?   index, table
    jmptbl16.93.comp?  index, table
    jmptbl32.93.comp?  index, table
    jmptbl64.93.comp?  index, table
    jmptbl128.93.comp? index, table
    jmptbl256.93.comp? index, table
    pcrel16.ab37ff? 0x1, 0x0, target
    pcrel16.bx3f?   0x2, target
    pcrel24.c2pos  target
    pcrel24.c2neg  backward_target
    pcrel16.2e1a3a? 0x1, target  ; legacy-qe
    immhi16.e3c?    0x0, 0xb100
    addhi16.e04?    0x3, 0x0008
    orhi16.e1c?     0x6, 0x000f
    subhi16.e44?    0x5, 0x0040
    andnhi16.e54?   0x7, 0xfff0
    addlane8.f02?   0x6, 0x3, 0x3, 0x01
    addlane8c.f03?  0x3, 0x5, 0x2, 0x01
    andlane8.f0a?   0x4, 0x3, 0x0, 0xff
    andlane8c.f0b?  0x5, 0x4, 0x2, 0xff
    orlane8.f0e?    0x5, 0x3, 0x0, 0x40
    ori16.e9c?      0x0, 0xb290
    andi16.e94?     0x3, 0x3f
    aluimm16.3a?    0x2, 0x3, 0xff
    add32.d84038?   0x6, 0x7, 0x6
    and32.d94038?   0x4, 0x5, 0x3
    lsr32i.dbc1d?   0x5, 0x8, 0x4
    lsl32.dbc3c?    0x5, 0x6, 0x4
    bclr32.db4038?  0x5, 0x6, 0x5
    testxor32.da2038? 0x9, 0xd, 0x9
    cbrz14           target
    cbrc14.b0b4?    0x0, target
    cbrnc14.b8bc?   0x1, target
    cbrz14.comp      target
    cbrnz14.comp     target
    cbrn14.b45f?    target
    cbrnn14.comp     target
    cbrnp14.b47f?   target
    memb.read.s0  0x13, 0x1a, 0xc5
    memb.write.s0 0x13, 0x1a, 0xc5
    memh.read.s0  0x18, 0x1a, 0x90
    memh.write.s0 0x18, 0x1a, 0x90
    memw.read.s0  0x1d, 0x0, 0x18
    memw.readz         0x1e, 0x1, 0x34
    memw.write.s0 0x1d, 0x0, 0x18
    dma.read8.offset  r18, r8, 0x0
    dma.readn.550?    r6, r10
    dma.writen.552?   r8, r3
    dma.read256.558?  r18, r8
    dma.write256      r2, r7
    dma.write2.522?   r12, r3
    dma.status        r10, r8  ; source-region lookup/acquisition (older raw spelling)
    dma.writen.5d2?  r10, r8
    brbitset.ind.comp r9, 0, r30
    brbitclr.ind      r9, 31, r30
    brbitset.ind.alias r9, 15, r30
    task.retrigger
    task.retrigger.default_cont
    task.handoff
    task.redispatch
    task.boundary 0x1f, r0
    task.set_cont.reg r5
    callind.comp      r7
    bitfield.wrap10.fb18? 0x4, 0xb
    bitfield.ins3.fb1d?   0x12, 0xb
    bitfield.ins6.fb18?   0x0, 0x2
    bitfield.ins2.fb1e?   0x0, 0x2
    bfii8.shl1.d0.fb18?   0x1c, r1
    bitfield.ins4.fb008?  r4, r11
    bitfield.ins1i.fb0cf? 1, r0
    bitfield.ins4.fb108?  r2, r3
    bitfield.ins5.fb084?  r2, r1
    bitfield.ins1i.fb08d? 1, r1
    bitfield.ins1i.fb04b? 1, r0
    bitfield.ins1i.fb049? 1, r2
    bitfield.ins1i.fb047? 1, r5
    bitfield.ins1i.fb045? 1, r5
    bitfield.ins4.fb700?  r0, r2
    bitfield.ins1i.fb043? 1, r2
    bclr32.0.fb041?       r2
    indirect.cf?      0x1e
    lea16.lo.c1       0x1e, 0x0, continuation
    li16.ebc?         0x4, continuation
    li16              r30, continuation {publish}
    indirect.comp     0x4
    indirect.m5.comp  0x1e
    indirect.m5       0x1e
    pcrel24.c3       target
    unit.config?     0x7, 0x0, 0x0, 0x4, 0x1
    unit.submit?     0x18, 0x2, 0x2, 0x0, 0x1
    task.info        r2
target:
    .word           0x12345678
```

The human-readable `nop` spelling is accepted by the assembler as an exact
alias for the FMan all-ones word `fill.ff`. This preserves byte-exact round
trips for listings generated with `--fill-as-nop`; it does not claim that
every architecture profile assigns universal no-op semantics to
`0xffffffff`.

The assembler exposes only condition spellings used by authenticated firmware
or backed by a complete encoding equation. LS1046A hardware also exposes
`cmp32` predicates at selectors 4-9 and 12-15, but current firmware does not
use those comparisons and their complete direct/companion spelling set is not
yet emitted as named assembly. Older FMan startup code uses
`brctrl0.comp target`; its selector-16 predicate is set for controller 0 and
clear for controllers 1-3 at reset entry. `controller.id rN` reads the exact
controller index. Raw words remain available through `.word` without loss.

The four multi-bit `bitfield.ins*` forms use explicit source and
destination registers. The seven `bitfield.ins1i*` forms instead take a
Boolean immediate followed by the destination register. Each form stores that
Boolean in one fixed bit of the standard bits-20..16 source slot and
canonically zeros the other four slot bits. `bclr32.0.fb041?` has only a
destination operand and clears destination bit 0. Hardware words that set an
unused source-slot bit retain their raw spelling through `fb.raw?`; they are
not canonical aliases of the named instructions. Predicate effects remain
unmeasured.

`.org` and labels use instruction-word coordinates. JSON disassembly also emits
the corresponding I-RAM byte address; for QEF input the byte base is the
container's `iram_offset`, and `byte_address = base + 4*word_offset`.

The raw selector/mode operands are part of the encoding and must be present. They
have no named semantic meaning. For `pcrel16.*`, legacy `xfer16.*`, and
`pcrel24.*`, the last operand is an absolute label/expression in canonical word
coordinates. The assembler calculates the signed 16- or 24-bit displacement
relative to the encoding word. Out-of-range operands are rejected.

The register-bit branches use a signed low-14 source-relative word
coordinate modulo `0x4000`. Bits 20..16 select the register, bits 25..21 encode
the displayed bit number as `31 - field`, and raw bits 15..14 are ignored.
`brbitset14` branches directly when the selected bit is set. `brbitclr14`
branches directly when it is clear. `brbitclr14.comp`
captures the clear test, executes the following companion word, then applies
the captured decision; when the branch is not taken, execution continues after
that companion. `brbitset14.comp` uses the same companion ordering with set
polarity. LS1046A hardware confirms all four modes, registers spread across
r1-r25, and selector boundaries addressing bits 0 through 31. Separate exact
ehash cases cover r0/r2/r3. Normal syntax stores the signed-16
linear `target - source` spelling. A non-linear high-bit spelling disassembles
as `.alias register, bit, ignored15_14, target` and round-trips exactly.

Exact high half `B7DF` decodes as `retry.sm target`, the contextual spelling of
`brbitset14 r31, 1, target` after `ld.sm`. The raw selector field is 30, and
`ld.sm` sets that predicate while acquisition is pending and clears it on
success. B3DF/B7DF/BBDF/BFDF hardware cases prove that this is the ordinary
B-family set/clear companion/direct equation, not a separate transfer format.

`retry.sm` uses the same modulo-low-14 source-relative target as the rest of the
B family. Hardware reaches -22 and +128 and proves bits 15..14 ignored with
`0004`/`4004`/`8004`/`c004`. Normal syntax uses the linear signed-16 spelling
when available, which reproduces all v210 `ffff` and `fffe` words exactly. A
non-linear spelling disassembles as `retry.sm.alias ignored15_14, target` so
assembly remains byte-exact without assigning meaning to the ignored bits.

The task forms are scheduler operations rather than ordinary relative
branches. `task.handoff` and `task.redispatch` are exact encodings with no
displayed operands. `task.boundary data_source, continuation_source` exposes
the two five-bit selectors; its low 11 bits are fixed at zero. Ordinary sources
publish the low 16 source bits as
`DRD2[1:0] = data_source[15:14]` and
`DRD3[31:18] = data_source[13:0]`; they publish
`DRD0 = continuation_source << 6` before the scheduler boundary. Data selector
31 preserves DRD3, while its effect on DRD2 has not been tested. Continuation
selector 30 reads the call-link register. The assembler accepts both numeric
spellings because the register namespace remains contextual.

Six older selector-26 lifecycle forms are retained by LS1046A when followed
by exact companion `task.lifecycle.comp` (`0x791cfa00`). Their current
lossless spellings are `task.handoff.s26`, `task.redispatch.s26`,
`task.state.s26`, `task.state_hi.s26`, `task.defer_cont.s26`, and
`task.wait_cont.s26`. These are exact no-operand encodings; source must spell
the companion explicitly on the following line. The assembler does not yet
enforce that adjacency. The names describe the observed DRD/task-state class,
not a recovered vendor syntax, and standalone companion behavior is undefined.

The primary FMan `xfer14.*` and `lea16.lo.c1` (formerly `lea14.c1?`) forms instead use a modulo-`0x4000`
word-coordinate ring. Their final operand is also an absolute label/expression.
For B7FF, the assembler stores signed 16-bit `target - source`; execution uses
only the low 14 bits. Because FMan code addresses lie in `0x0000..0x3fff`, the
linear displacement always fits. Hardware also
accepts other values of bits 15–14. Such a word disassembles as
`xfer14.b7ff.alias? ignored15_14, target`, exposing the ignored bits solely for
exact reproduction while retaining the same confirmed transfer behavior.
Other `xfer14` families encode `(target - source) mod 0x4000` and retain raw
fields until separately tested.
`li16.ebc?` accepts a full unsigned 16-bit value. When its result feeds an
indirect control transfer, the downstream PC consumer applies the modulo-low-14
coordinate rule. `li16 {publish}` (`0xebe00000`, formerly `imm14.eb7?`) loads a full 16-bit immediate and publishes predicates.

The D8-DB provisional forms use hardware-backed 32-bit ADD, AND, OR, XOR,
immediate/variable shifts, and selected-bit set/clear semantics. Three no-result
forms set a tested zero condition consumed by exact B43F/BC3F. A trailing `?`
marks unrecovered vendor spelling and side effects; it does not weaken the
listed value result. Immediate shifts encode the count in bits 15..11;
variable shifts and bit operations encode a count/index operand there. Test
forms require the raw bits-10..6 operand because its architectural role is not
known. The formerly residual forms now have short spellings:

```asm
    mov32 destination, source {encoding=d4a, raw15_11=unused}
    mov32 destination, source {encoding=d4b, raw15_11=unused}
    add32 destination, left, right {increment}
    sub32 destination, left, right {decrement}
    andn32 destination, left, right
    bclr32 destination, source, index_register {reverse}
```

The two `mov32` encoding controls preserve their unused middle field for
byte-exact assembly; they do not name different copy behavior. All six forms
above, plus `clz32` and `not32`, preserve the six
established branch predicates. The five-bit operands in `immhi16.e3c?`, `addhi16.e04?`,
`orhi16.e1c?`, `ori16.e9c?`, `andi16.e94?`, and D8-DB value forms are numeric architectural operand selectors,
not established GPR names. C6 is the fixed-destination exception:
`li24.r30 immediate` writes the complete zero-extended 24-bit immediate into
r30. Raw `7362f300` uses the ordinary `unit12.store32 source, address` syntax
as `unit12.store32 r2, r30`.

The DC/EC forms add provisional register and immediate comparison/subtraction:

```asm
    cmp32.dc2038? lhs_20_16, rhs_15_11, auxiliary_10_6
    sub32.dc4038? lhs_20_16, rhs_15_11, result_10_6
    sub32.dc6038? lhs_20_16, rhs_15_11, result_10_6
    cmpi16.ec20?  operand_20_16, immediate_u16
    subi16.ec40?  operand_20_16, immediate_u16
    subi16.ec60?  operand_20_16, immediate_u16
```

The tested `dc20` member preserves its aliased left/result operand, while
source index 31 supplies scalar constant zero in either position. A readable
assembler may spell that source as `zero`; the raw numeric selector remains
available for lossless reproduction. `ec20` preserves its selected operand.
Both publish zero on equality. The `dc60` and `ec60` forms publish conditions
from the subtraction result. `ec40` preserves p0-p15. DCC is a distinct
borrow-consuming form:

```asm
sub32 rD, rA, rB {borrow}    ; rD = rA - rB - p0; predicates preserved
```

`andnlo16 rD, imm16` clears selected low-half bits, `linv16 rD, imm16`
loads `~zero_extend(imm16)`, and exact-zero `not32.ee4000?` complements its
selected register. The former ED40 high-half-AND and EFC high-half-load names
were rejected by nontrivial immediate vectors. DC special-operand and
low-six-`0x39` variants remain `.word`.

`addhi16.e04?` adds `imm16 << 16` modulo 32 bits; `orhi16.e1c?`
ORs the same shifted value into the selected operand. `subhi16.e44?` subtracts
`imm16 << 16` modulo 32 bits, and `andnhi16.e54?` clears the high-half bits
selected by `imm16`. E04, E44, and E54 preserve branch-visible predicates 0,
1, 2, 3, 10, and 11. The trailing `?` retains unknown vendor spellings.

The completed residual forms use these semantic spellings:

```asm
clzclear32  source_remainder, scaled_count {raw20_16=N}
asr32       destination, source, count {publish}
ornlane8    destination, source, lane, immediate
xnorlane8   destination, source, lane, immediate [{publish}]
```

`clzclear32` writes 128 times (`<< 7`) the leading-zero count (matching `clz128`,
`clznot128`, `clz128.low16`, `clz128.low8`, and `clz128.high8` — formerly `clz4*`/`clznot4` — on LS1046A)
and clears the source's most-significant set bit (when both operands name the same
register, the cleared source value wins). `ornlane8` (formerly `li32ones` for the
`lane=3, imm8=0` all-ones case) computes `r[source] | ~(imm8 << (8 * (3 - lane)))`.
`xnorlane8` (`0xF64`/`0xF66`) computes `r[source] ^ ~(imm8 << (8 * (3 - lane)))`,
publishing logical predicates when `{publish}` is set (`0xF66`).

Six rotate-mask-combine forms (`84`-`8F`) and the complemented insert
(`FC`-`FF`) use the `rotmask32`/`bfins32` operand order and circular mask:

```asm
rotxor32    destination, source, rotate, high_trim, low_bound   ; d ^= rol(s) & mask
rotxorn32   destination, source, rotate, high_trim, low_bound   ; d ^= ~rol(s) & mask
rotbic32    destination, source, rotate, high_trim, low_bound   ; d &= ~(rol(s) & mask)
rotand32    destination, source, rotate, high_trim, low_bound   ; d &= rol(s) | ~mask
rotor32     destination, source, rotate, high_trim, low_bound   ; d |= rol(s) & mask
rotorn32    destination, source, rotate, high_trim, low_bound   ; d |= ~rol(s) & mask
bfinsn32    destination, source,     rotate, high_trim, low_bound   ; d = (~d & ~mask) | (rol(s) & mask)
bfinsn32    destination, immediate5, rotate, high_trim, low_bound
```

`mask` is `circular_mask(low_bound, 31 - high_trim)`. As with `bfins32`, the
operand type of `bfinsn32` selects the register or immediate encoding. All
seven preserve p0-p13.

Three PC-relative loads complete the `C0`/`C1`/`C4`/`C5` LEA group; none transfers
control:

```asm
lea16.lo    destination, offset {raw23_21=N}    ; low half = (pc + offset) & 0xffff, high half kept
lea24       destination, offset {raw23_21=N}    ; (pc + signed offset) & 0xffffff
lea24.c5    destination, offset {raw23_21=N}    ; as lea24; bit 15 is clear for a non-negative offset
```

Each is written with `{raw23_21=N}`, which carries the three ignored bits so
that every word round-trips; `lea24 r30, 0x12 {raw23_21=0}` is `0xc41e0012`. `60`-`67`
(`unit.config.imm8?`, `unit.submit.imm8?`) keep encoding-level syntax like
their `70`-`77` register forms.

The other sub-operations of the `40`-`47` accumulate engine and the unit 16
registers they fill are written with their selector fields as leading
operands:

```asm
csum.accum.sel        crc_select, bit_reverse, range, address, offset
csum.accum24.sel      crc_select, bit_reverse, range, frame_address, byte_offset
csum.fixed.sel        crc_select, bit_reverse, encoded_length, address, offset
csum.accum.fixed.sel  crc_select, bit_reverse, encoded_length, frame_address, byte_offset
search.eq             width_select, exact, end, base        ; first element equal to the key under the mask
search.minmax         width_select, maximum, end, base      ; unsigned minimum (0) or maximum (1)
search.eq.fixed       width_select, exact, encoded_length, base
search.minmax.fixed   width_select, maximum, encoded_length, base
xor16.result          destination     ; bit 31 CRC status, bits 15..0 running exclusive-OR
xor16.set             source          ; r31 clears it
cmpflags.result       destination
search.value          destination
```

`crc_select` is 0 or 3 for CRC-16/CCITT, 1 for CRC-10 and 2 for CRC-32;
`width_select` is 0, 1, 2 for 8-, 16- and 32-bit elements. `csum.accum`,
`csum.crc32.accum`, `csumcopy.accum`, `csumcopy.accum.fixed` and `scan32` are
the named special cases and keep precedence.

Predicate-selected scalar operations take two source registers, a destination,
and a five-bit predicate selector:

```asm
add32 rD, rA, rB {select=pN}
add32 rD, rA, rB {select=!pN}
add32 rD, rA, rB {publish, select=pN}
add32 rD, rA, rB {publish, select=!pN}
select32 rD, rTrue, rFalse {select=pN}
select32 rD, rTrue, rFalse {select=!pN}
sub32  rD, rA, rB {publish, select=!pN}
andn32 rD, rA, rB {select=pN}
orn32  rA, rB {discard, publish, select=!pN, raw10_6=0}
not32  rD, rFallback, rSource {select=pN}
```

The `select=pN` operations pass through their left source when the predicate
is clear and select the ALU result when it is set; `select=!pN` reverses that
condition. This equation is hardware-confirmed for addition, subtraction,
AND-NOT, OR-NOT, and NOT. The `publish` forms publish conditions from the
selected value, including from the pass-through left source on a false
condition. The select forms choose their correspondingly named source and
preserve sampled predicates.
The predicate operand encodes bits 5..1 directly. Established `add32` and
`select32` forms accept p0 through p31. For the generalized `sub32`,
`andn32`, `orn32`, and `not32` forms, the semantic assembler admits p0 through
p15. Higher selector encodings remain losslessly available through the
canonical encoding-level spelling but are not accepted as decorated syntax.

The F0-F3 forms take `source_20_16, destination_15_11, byte_lane_9_8,
immediate_u8`. They expand the byte as `immediate_u8 << (8 * (3 - lane))`,
then perform scalar 32-bit ADD, AND, or OR. Lane zero selects bits 31..24 and
lane three selects bits 7..0. The `c` in the selector-03/0b project names marks
a probable condition-producing counterpart; it does not promise a particular
flag result. Bit 10 is zero throughout the authenticated family. For ADD it is
the ignored alias documented below; bit-10-set AND/OR words remain `.word`.

F4 selector 1 has the semantic spelling:

```asm
    cmpi8.lane.f4? source, auxiliary, byte_lane, immediate_u8
```

It uses the same lane expansion and performs a non-storing full 32-bit
comparison. It publishes the complete `cmp32` predicate set. The auxiliary
field is retained because one native word differs from the source field,
although distinct-field hardware cases show no visible auxiliary write. Raw
bit 10 is fixed to zero by this definition and by all 134 native v210 members.

F4 uses the corresponding lane-scaled subtraction spelling:

```asm
sublane8 destination, source, lane, immediate
sublane8 destination, source, lane, immediate {borrow}
```

It subtracts `immediate << (8 * (3-lane))` modulo 32 bits. `{borrow}` consumes
incoming p0 as an additional one-bit subtrahend. `{discard}` and `{publish}`
select the same independent result modes as other ALU families. F0 supplies
the symmetric `addlane8 ... {carry}` form, which adds incoming p0.

For `addlane8` and `sublane8`, raw bit 10 is a hardware-confirmed ignored
encoding alias. Canonical assembly always clears it. A noncanonical word can
be reproduced exactly with `{encoding=bit10-alias}`; the decorator changes no
semantic behavior. This result does not assign the same meaning to adjacent
`andlane8`, `orlane8`, `andnlane8`, or `cmpi8.lane` encodings.

F4 selector 0A uses the corresponding lane-scaled AND-NOT spelling:

```asm
andnlane8 source, destination, lane, immediate
```

It clears the bits selected by `immediate << (8 * (3-lane))` and preserves
the six established predicates. The lossless provisional spelling is
`andnlane8.f54?`.

The acquired F4 selector-12 complement form is:

```asm
not32 source, destination
```

It computes a 32-bit bitwise complement and preserves the six established
predicates. Its exact lossless spelling is `not32.f64?`; only the acquired
low-field value `0x300` is accepted.

F8-FB has two parameterized circular-mask forms:

```asm
bfins32 destination, source,     rotate, high_trim, low_bound
bfins32 destination, immediate5, rotate, high_trim, low_bound
```

Both compute an inclusive circular mask from `low_bound` through
`31-high_trim`, rotate the source left, and replace only the destination bits
inside that mask. The second operand is either a register or a zero-extended
five-bit immediate. Word bit 0 is the source-mode enum (`0=register`,
`1=immediate5`); it changes the type of bits 20..16, not the scalar equation.
Every geometry-field value and both source modes have
been executed on LS1046A. All 32 instruction bits are assigned: high trim,
source/immediate, destination, rotate, low bound, and source mode. There is no
remaining unallocated bit in this encoding on which to infer a discard,
publish, or predicate-selection decorator.

The encoding fields convert to conventional field geometry as follows:

```text
high_bound      = 31 - high_trim
destination_lsb = low_bound
source_lsb      = (low_bound - rotate) & 31
width           = ((high_bound - low_bound) & 31) + 1
```

The width expression is circular: a low bound greater than the high bound
describes an interval that crosses bit 31 and continues at bit 0.

All geometries use the general syntax:

```asm
bfins32 destination, source,     rotate, high_trim, low_bound
bfins32 destination, immediate5, rotate, high_trim, low_bound
```

`bfins32` describes the encoding directly: rotate the register or zero-extended
five-bit immediate left, then copy the bits selected by the inclusive circular
destination mask. This also expresses wrapping masks for which a single linear
BFI spelling would not be unique. The complete F8-FB family preserves p0, p1,
p2, p3, p10, and p11.

The former fixed-geometry spelling
`bfi32 destination, source, source_lsb, destination_lsb, width` remains an
input-only compatibility alias for the exact geometries previously emitted by
the tools. The assembler warns for every `bfi32` use. The disassembler never
emits it, and new source should use `bfins32`.

The hardware-backed E0 selector-09/0b forms use provisional semantic names:

```asm
    tstandhi16.e09? operand_20_16, immediate_u16
    andhi16c.e0b?  operand_20_16, immediate_u16
```

The first form preserves the register and tests its AND against
`immediate_u16 << 16`. The second stores that AND result. Both publish
clear/Z/N/Z-or-N/clear/clear in predicates 0/1/2/3/10/11. The suffix remains
because the vendor names are unknown.

Exact D860 addition publishes branch-visible zero, unsigned carry, result sign,
and zero-or-sign predicates. Exact `cmp32` publishes unsigned less-than,
equality, raw subtraction sign, raw sign-or-equality, signed less-than-or-equal,
and signed less-than; the last two remain correct across subtraction overflow.
These names describe producer-specific predicates selected through r31, not a
readable conventional flags register. Operand 31 reads as zero through the
tested ordinary value path, so no flag operand or `pushf`-like form is offered.

The major modes encode two independent choices. `B0`/`B4` test for set and
`B8`/`BC` test for clear. `B0`/`B8` execute `PC+1` as a companion on both paths;
`B4`/`BC` are direct and skip its effect when taken. The `.comp` suffix records
that architectural distinction. Conditional targets are
`(source_word + sign_extend(raw[13:0])) mod 0x4000`; hardware alias matrices
prove that bits 15..14 do not affect either forward or backward targets.
For direct-memory forms, the second raw operand is the five-bit
address/base operand at bits 15..11.

The older selector-26 forms use the encoding word as the coordinate origin.
LS1046A execution of all six lead families supports task-lifecycle mnemonics
rather than a generic relative-branch name. Source still spells the exact
companion explicitly as `task.lifecycle.comp`; round-trip behavior does not
depend on inferring it from the preceding word.

The C2 forms are explicit canonical halves of a signed 24-bit reference:
`pcrel24.c2pos` accepts displacements `0..65535`, while
`pcrel24.c2neg` (formerly `coord24.c2neg?`) accepts `-65536..-1`. Hardware confirms that a relocated
negative form can materialize a coordinate consumed through operand 30 by
`9FFF`. This is intentionally not automatic
relaxation; choosing the source spelling also preserves high bits exactly.

In the hardware-tested positive C2 composition, C2 writes the coordinate to
implicit raw operand 30; broader C2 contexts remain provisional. The assembler
still requires the neutral C2 spelling and following operations explicitly:

```asm
    pcrel24.c2pos  continuation
    memw.write.s0 0x1e, 0xd, 0xac
    xfer14.b3ff.comp callee
    .word           0x1400684c       ; explicit B3FF companion slot
continuation:
```

`memw.readz` is a word load that publishes Z from the loaded result. The exact
r30 member of the register-indirect family is `ret14`.

The minimal hardware-confirmed constructed jump is expressible without a new
alias:

```asm
.org 0x275
    lea16.lo.c1      0x1e, 0x0, target
    indirect.cf?     0x1e
    unit12.store32 r2, r30         ; skipped in the exact trial
    park.cont        0x271
    fill.ff
target:
```

Replacing the C1 line with `pcrel24.c2pos target` produces the same observed
target through implicit operand 30.

Hardware also confirms a matching-operand relative form and an absolute form:

```asm
    lea16.lo.c1      0x4, 0x0, relative_target
    indirect.cf?     0x4

    li16             r30, absolute_target {publish}
    indirect.cf?     0x1e
```

In both trials the constructor and `indirect.cf?` execute, the intervening
fallthrough word does not, and the chosen target executes. EB suboperations 6
and 7 therefore provide verified absolute low-14 word-PC constructors in the
tested compositions. EB7 is confirmed with operands 0, 4, and 30; EB6 is
confirmed with operand 4. Operand 31 is a counterexample to treating EB7 as a
uniform constructor over all five-bit destinations.

`indirect.cf?` accepts the raw five-bit field in bits 15..11. Hardware confirms
that field as the PC-coordinate source for matching C1 operands 0, 1, 4, 15,
16, 30, and 31. The assembler performs no target relocation for this form
because the target value is supplied through the selected operand.

`lea16.lo.c1` (formerly `lea14.c1?`) takes a raw five-bit destination operand, raw bits 15–14, and an
absolute label/expression. The assembler encodes the source-relative low-14
coordinate modulo `0x4000`. Matching C1/9FFF transfers are hardware-confirmed
for operands 0, 1, 4, 15, 16, 30, and 31.

`li16.ebc?` takes a raw five-bit operand and unsigned 16-bit immediate.
`li16 dest, imm16 {publish}` (`0xebe00000`, formerly `imm14.eb7?`) loads an unsigned 16-bit immediate and publishes logical predicates.
low-14 absolute word coordinate. Labels are accepted as ordinary numeric
expressions rather than PC-relative relocations.

`indirect.comp` takes a five-bit source-register field in bits 15..11. It
executes the following opcode once as a companion and then transfers to the
low-14 code coordinate held in that register. The following opcode remains
explicit in source:

```asm
    lea16.lo.c1        0x1e, 0x0, continuation
    indirect.comp     0x4
    memw.write.s0  0x1e, 0x9, 0x20
continuation:
```

`indirect.m5.comp` exposes mode-5 companion indirect control, and `indirect.m5`
exposes its direct sibling. A 144-case hardware differential found no visible
distinction between the selector-4 and selector-5 spellings; `.m5` preserves
the selector-5 encoding without naming a distinct execution semantic.

The `98-9F` conditional register-target family uses
`brbitset.ind.comp`, `brbitclr.ind.comp`, `brbitset.ind`, and
`brbitclr.ind`. Their operands are the tested register, bit number, and target
register. The `.comp` forms execute the following instruction once before a
taken transfer; the direct forms suppress it when taken. Bits 10..8 encode low
mode 4 or 5; mode-5 aliases append `.alias` to preserve that encoding. Exact `0x9c09f401` therefore
disassembles as `brbitclr.ind r9, 31, r30` and acts as a conditional return in
its native call-link context. No `task.complete` mnemonic is defined.

`call14.comp target` and `call14 target` encode exact A3FF and A7FF. Both
write `PC+2` to r30 and transfer to the modulo-low-14 target. `call14.comp`
executes the following source instruction once; `call14` suppresses it. The
`.alias` spellings expose ignored bits 15..14 only for exact reproduction.
The corresponding exact return forms are:

```asm
    ret14              ; PC = code_coordinate(r30)
    ret14.comp         ; execute PC+1, then PC = code_coordinate(r30)
```

Here `code_coordinate(value)` means the low-14 instruction-word coordinate,
equivalent to `value & 0x3fff` on LS1046A. Exact `ret14` is the readable return
specialization of `indirect.cf? r30`; exact `ret14.comp` similarly specializes
`indirect.comp r30`.

The companion after `call14.comp` or `ret14.comp` is always written explicitly.
These are exact instruction aliases, not assembler-generated multiword
sequences. A3FF/A7FF always write their link to r30 and contain no selectable
link-register field. Code using another link register constructs its return
coordinate explicitly, transfers with an ordinary direct/companion transfer,
and returns through the general `indirect.cf? register` or
`indirect.comp register` form.

`xfer14.b3ff.comp` and `xfer14.b7ff?` are the primary FMan unconditional
transfer forms. B3FF executes exactly one following companion before reaching
the target. The assembler does not schedule or fill the companion
automatically; source must retain it explicitly. B7FF skips `pc+1` and reaches
offsets across the 14-bit ring.

In the `legacy-qe` profile, `pcrel16.93?` preserves all eight selector bits at
23..16 and encodes a signed low-16 source-relative word target. On LS1046A,
`jmptbl index, table, entries {next}` for 2 through 256 entries replaces this
neutral form and encodes the confirmed register-indexed companion transfers.

The `imm*16.*?` forms accept one unsigned 16-bit value. `aluimm16.3a?` takes a
raw five-bit suboperation, raw five-bit operand, and unsigned low-16 value.

Hardware-resolved selector forms use narrower reversible spellings. In
particular, `tstandi16.e92? operand, immediate` preserves the operand and sets
the observed zero condition from `operand & zero_extend(immediate)`, while
`cmpeqi16.ea2? operand, immediate` preserves it and sets zero on equality.
The latter publishes its complete tested condition vector from the non-stored
expression `operand ^ zero_extend(immediate)`.

Two FE/external-hash forms have exact LS1046A semantics:

```asm
    adci16.e8c?  operand, immediate
    andi16z.e960? immediate
```

`adci16.e8c?` performs
`operand = operand + zero_extend(immediate) + C_in` modulo 32 bits.
It consumes incoming carry while preserving all six established branch
predicates. `andi16z.e960?` stores `r0 & zero_extend(immediate)` in r0 and
publishes zero from the stored result; r0 is implicit and fixed by the opcode.

The nine `memb.*?`, `memh.*?`, `memw.*?`, and `memd.*?` forms take a raw five-bit value
operand, a raw five-bit address operand, and an 11-bit byte coordinate.
Address operand 28 is a confirmed scoped current-frame context: word and
halfword byte coordinates align down to their natural widths.
`bfins32 r28, source, 0/8/16/24, 24, 0` (`0xfb000000`, formerly `framewin.fb`) sets its low byte from source byte `3/0/1/2`
for selector `0/1/2/3`.

`memd.read.s0 first, address, coordinate`,
`memd.write.s0 first, address, coordinate`, and
`memd.write.upd first, address, coordinate` (formerly `memd.write.s2`) expose the hardware-confirmed
64-bit forms. Hardware pairs `(first, first | 1)`: an even `first` uses the
consecutive pair `r[first]:r[first+1]`, while an odd `first` duplicates
`r[first]` on doubleword stores (including `0x1f`, which stores eight zero
bytes) and loads only the first word into `r[first]` on doubleword loads
(leaving `r[first+1]` untouched). `memd.write.upd` is the pre-increment
base-updating store: after writing the eight bytes at `base + sx11(disp)`, it
updates `r[address] = (r[address] + sx11(disp)) & 0xffffffff` (preserving any
high byte and unaligned low bits in `r[address]`, storing the pre-update value
if `address == first`, and also updating special base registers such as `r26`).

`match.set_adbase aux, source` encodes the `0x73e00420/0xffe007ff` family. It
latches `r[source] & 0x00ffffff` as the classifier Action Descriptor Base.
`ccmatch.lookup shape, source` encodes the bounded `0x4800c800/0xf800ffff`
field-25 family. In the documented handler table, key sizes one through eight
can be derived by `(shape + 4*source - 0x3e) mod 64 / 2`.

`memw.readz` is a word load that publishes `0/Z/N/(Z|N)/0/0` (mode 1) where
ordinary `memw.read.s0` (mode 0) preserves predicates.

Additional suboperations in the major-00/01 direct-memory family:

- `membu.readz` and `memhu.readz` for unsigned loads that publish logical-result predicates from the zero-extended result,
- `membs.readz` for the signed suboperation-9 byte load with the same predicate publication after sign extension,
- `mem24.read` for the zero-extended low 24 bits of an aligned word,
- `memh4.read` for four consecutive unsigned halfwords loaded into four consecutive registers,
- `mem24.write` for the aligned suboperation-8 low-24-bit write.

These are project mnemonics, not recovered vendor names. The load-and-test
forms publish the complete logical-result p0-p15 vector; the other ordinary
and suboperation-8 memory forms preserve p0-p15. Ordinary address registers
are not updated. Suboperation 4 is the `ld.sm`/`st.sm` semaphore family. The
32-bit MURAM form has hardware-confirmed acquire and release behavior; all
widths have confirmed scalar effects. The field order remains width,
value/result register, address register, and signed eleven-bit displacement:

```asm
retry:
    ld.sm       0x2, 0x1, 0x0, 0xc  ; word load and semaphore acquisition
    retry.sm    retry                ; retry while acquisition is pending
    addi16.e84? 0x1, 0x1            ; add one
    st.sm       0x2, 0x1, 0x0, 0xc  ; word store and semaphore release
```

Two additional FMan encodings share the semaphore domain but have distinct
data or predicate behavior:

```asm
    ld.sm.readz destination, address, displacement
    st.sm.low24 source, address, displacement
```

`ld.sm.readz` (formerly `ld.sm.s5`) participates in the same ownership domain as `ld.sm`: acquisition
by either encoding scheduler-blocks the other across Controllers until a
release. `st.sm.low24` releases the current task's live ownership like `st.sm`,
but replaces only the addressed word's low 24 bits; its high byte remains from
memory. The `.s5` suffix remains because the load's distinct predicate effect
has no more descriptive established name.

The `st.sm` address selects only the scalar store destination. Hardware permits
`ld.sm` at address A followed by `st.sm` at address B to release the live
context's current ownership and reacquire A. The assembler therefore does not
require matching load/store address expressions; such equality is a source
convention, not an encoding constraint.

For the confirmed 32-bit MURAM form, `ld.sm` selects the semaphore by the
effective address with bits 4:0 removed. Scalar accesses anywhere within one
aligned 32-byte region contend for the same acquisition. This is an execution
semantic, not an address-alignment requirement: an `ld.sm` at unaligned
address `0x54c` executes and shares ownership with `0x55c`.

All three mnemonics execute in the FMan Controller domain. They do not encode
an Arm instruction, MMIO semaphore command, or host-visible lock operation.
No direct Arm acquire/release interface for the same ownership state has been
identified.

The revision word `0x00d20a01` is embedded image metadata. Its exact neutral
mnemonic round-trips it losslessly but must not be treated as an executable
instruction.

The hardware-supported C8-CF forms are:

```asm
    merge32 destination, source_a, source_b, high_trim, low_bound
    rotmask32 destination, source, rotate,          high_trim, low_bound
    rotmask32 destination, source, rotate_register, high_trim, low_bound
```

`merge32` copies a circular bit interval from source A and its complement
from source B. `high_bound = 31 - high_trim`; the inclusive interval runs from
`low_bound` to `high_bound`, wrapping through bit 31 when needed. All 1,024
even-bit endpoint pairs have a direct LS1046A scalar trial and are admitted
by the assembler. Source `r31` supplies scalar zero in both source fields for
the tested native geometries. Bit 0 is fixed to zero in this canonical form;
odd-bit words retain the raw `bitfield.merge.c8cb?` spelling because their
hidden-state effects are not resolved. The endpoint encoding is shared with
`rotmask32` and `bfins32`, not their operation or bit-0 mode.
The exact `high_trim=24, low_bound=0` byte merge also has the short spelling:

```asm
    merge32 destination, low8_source, high24_source, 24, 0
```

and computes:

```text
destination = (high24_source & 0xffffff00) |
              (low8_source & 0x000000ff)
```

The FE external-hash miss path uses `merge32 r17, r18, r28, 24, 0` (formerly `merge8 r17, r28, r18`) to combine the
current-frame base in r28 with a byte offset in r18. The other selector-`0x18`
low-field spellings use `merge32` with their actual bounds.

For both rotate-mask forms, bits 20..16 select the source, bits 10..6 select
the destination, bits 25..21 encode `high_trim`, and bits 5..1 encode
`low_bound`. In `rotmask32`, bit 0 is one and bits 15..11 encode an immediate
rotate count. In the register-count form, bit 0 is zero and bits 15..11 name a
register; only that register's low five bits supply the rotate count. They
compute:

```text
high_bound = 31 - high_trim
count = immediate_count
count = registers[rotate_register] & 31
destination = rol32(source, count) &
              circular_mask(low_bound, high_bound)
```

The mask interval is inclusive and wraps through bits 31 and 0 when
`low_bound > high_bound`. Thus adjacent reversed endpoints select all 32 bits.
All immediate-form five-bit field values and both wrapping boundaries have
been checked on LS1046A. Twelve register-form cases cover ten effective counts
and the principal mask geometries; two counts with nonzero upper register bits
confirm low-five-bit masking. Representative acquired immediate forms preserve
C and Z. Register-form predicate effects have not been measured.

The r31 CLZ and NOT forms use general source/destination spellings; the
constant producer remains exact:

```asm
    not32 source, destination   ; destination = ~source
    clz32 source, destination   ; destination = clz32(source)
    const00400000.d2df.r1?      ; exact 0xd2dfb07e, r1 = 0x00400000
```

The D28-D2E and D30-D36 low-`3e` forms use ordinary semantic syntax with an
immediate bit index:

```asm
    bset32 destination, source, bit_index
    bset32 source, bit_index {discard, publish, raw10_6=0}
    bclr32 destination, source, bit_index {publish}
    bclr32 source, bit_index {discard, raw10_6=0}
```

Bit 22 selects destination write versus discard and bit 21 independently
selects predicate preservation versus publication. All four combinations were
executed for indices 0, 7, and 31; earlier cases cover indices 1, 11, 24, and
29. Higher-precedence exact special words inside the broad mask retain their
separate meanings.

The 70-7F task and fixed-unit interface forms are:

```asm
    unit.config? operation, register_a, register_b, unit, function
    unit.submit? operation, register_a, register_b, unit, function
    unit.read0   destination, unit, function
    unit.read32  destination, unit, function
```

All fields needed for lossless assembly are explicit. The result formats fix
bits 15..11 to 31 and use bits 20..16 as a confirmed ordinary destination.
Operation 32 is an interface discriminator, not a width. The primary stream
uses narrower semantic definitions for every config, submit, and read32
word, including `task.info.set_low8`, `frame.base.set`,
`match.set_adbase`, `match.set_gmask`, and the startup-only unit-0 forms.
The generic forms remain available for newly acquired encodings. Unit
selectors name heterogeneous task and fixed-function interfaces, not a hidden
register bank.

The checksum and task/unit spellings have higher-precedence semantic forms:

```asm
    csum.init
    crc16.init
    csum.setup
    csum.setup {descending}
    csum.accum         range, frame_address, byte_offset
    csum.result        destination
    task.set_end_nia   aux, nia_source
    task.set_fqid      fqid_source, aux
    unit12.store32     source, address
    unit12.load32      address, address_mirror
    unit12.result      destination
    unit.arg1          source, encoding_mirror
    crc16.result       destination
    csumcopy.accum     range, frame_address, byte_offset
    csumcopy.accum.fixed encoded_length, frame_address, byte_offset
    tnum.alloc         destination
    regpair.init       pair_start
    task.info          destination
    frame.base         destination
    task.pram_stage.set source, aux
    task.pram_stage.read destination
    task.pram_base.read destination
```

The unit-12 address is the host-visible FMan-local byte address. It can name
the I-RAM control registers as well as MURAM and other internal modules. A
Controller-side dynamic loader uses ordinary instructions:

```asm
    dma.read           r18, r8, 8    ; r18:r19 external, r8 MURAM stage
    wait.cont          loaded
loaded:
    unit12.load32      r8, r8
    unit12.result      r4
    unit12.store32     r3, r2        ; r2 = IADD, r3 = target byte address
    unit12.result      r6
    unit12.store32     r4, r2        ; r2 = IDATA
    unit12.result      r6
    unit12.store32     r5, r2        ; r2 = IREADY, r5 = 0x80000000
    unit12.result      r6
    xfer14             target
```

The address-register assignments between the three stores are omitted from
the sketch. IREADY publication is required in the hardware-tested path: IDATA
readback changes before it, but instruction fetch continues to see the
previous word.

For the fixed-unit result transfers, bits 20..16 are a confirmed
destination-register field. `csum.accum` uses bits 20..16 for the range
register, bits 15..11 for the byte-addressed current-frame coordinate, and
bits 10..0 for an unsigned byte displacement added to that coordinate. It
consumes `(range | 1) + 1` bytes as complete big-endian 16-bit words.
`csum.setup` must precede each checksum contribution and does not
reset the running sum established by `csum.init`. `csum.result` returns the
folded non-complemented sum. Mode 24 has the same range, frame-coordinate, and
offset equation as `csum.accum`, and additionally copies `range+1` source
bytes to the destination previously latched by `unit.arg1`.
`csum.setup {descending}` changes that mode-24 contribution to descending traversal:
for range `n`, source and destination are endpoints and the copy performs
`dst[-i] = src[-i]` for `i = 0..n`. The Internet checksum and CRC-16 consume
the same descending source order; the checksum retains its complete-word
rounding rule.
`csumcopy.accum.fixed` selects a fixed byte count
with bits 18..16: values 0 through 7 mean 2, 2, 4, 8, 16, 32, 48, and 64 bytes.
Bits 20..19 are preserved as part of `encoded_length` for lossless assembly but
do not affect Internet-checksum arithmetic. The same contribution instructions
advance a reflected CRC-16/CCITT state. `crc16.result` returns that raw 16-bit
state zero-extended; its right-shifting recurrence uses polynomial `0x8408`
and no final XOR. In modes 0 and 24, CRC consumes `range+1` bytes while the
Internet checksum consumes `(range|1)+1`. The fixed
form uses CRC lengths 1, 1, 4, 8, 16, 32, 48, and 64 bytes; all four values of
bits 20..19 alias for CRC arithmetic as well. `crc16.init` resets CRC to zero
without changing the Internet sum; `csum.init` resets only the Internet sum.
Both initializers and result transfers preserve the established predicates.
`unit.arg1` takes its source register from bits 20..16. Bits 15..11 are
duplicated in every acquired instance and are retained as `encoding_mirror`
for lossless assembly; crossed r5/r6 tests show that they do not select the
visible value. Checksum-copy operations interpret the latch as a frame
destination coordinate, while `scan32` interprets it as a raw comparison
value. The setup instruction itself changes neither checksum
accumulator and copies no bytes. For `task.set_end_nia`,
bits 15..11 select the register containing the outbound NIA; crossed LS1046A
tests establish this independently. Bits 20..16
are printed as `aux`: all 26 v210 sites set `aux == nia_source`, but crossed
tests show that `aux` neither selects the NIA nor names an ordinary writeback
destination. It is not marked reserved because its hidden task-state role has
not been excluded. The instruction copies the NIA into persistent task state;
a later copy replaces it. `task.redispatch` is the separate zero-operand task
submission instruction. Other producer forms still expose both fields without
assigning unsupported meanings. `r31` prints as `r31/*cond*/` because it names
the special condition/pipeline destination in the current register profile.
The semantic forms round-trip exactly, while generic `unit.*` forms preserve
other selectors. See [`fman-task-and-unit-state.md`](fman-task-and-unit-state.md)
for the state-domain model.

For `task.set_fqid`, bits 20..16 select `fqid_source` and the active task's
enqueue FQID becomes the register's low 24 bits. Crossed r18/r19 hardware cases
show that `aux` does not select or alter the FQID. It remains explicit so the
assembler can reproduce both native duplicated fields and noncanonical raw
encodings losslessly.

`task.pram_stage.set` takes its value source from bits 15..11 and retains bits
20..16 as `aux` because their hidden effect is not excluded. Its visible result
is `0x80000000 | (r[source] & 0x00ffff00)`. `task.pram_stage.read` transfers
that task-carried value to the bits20..16 destination; the value is also exposed
through the TNUM's `FMFP_DRD1` high field. `task.pram_base.read` uses the same
destination field but returns the task's current 256-byte-aligned Controller
parameter-page base. Neither read is an alias for `frame.base`.

Three additional external-hash operations have semantic syntax:

```asm
    match.set_adbase r31, zero
    match.set_gmask r17, r17
    keycmp.run left_descriptor, right_descriptor
    dma.status external_address_pair, muram_base, displacement
    wait.cont continuation
```

For `keycmp.run`, bits 20..16 and 15..11 select packed descriptor registers.
The left register's high byte is the inclusive final-byte index and its low 24
bits are the left byte address. The right register's high byte selects the
address space and its low 24 bits are the right byte address. A subsequent
`keycmp.status` reads zero for equality or one for mismatch. The comparator
uses the shared match-engine configuration: `match.set_adbase` supplies the
24-bit result base and `match.set_gmask` selects compared bits. Exact
`match.set_adbase r31, zero` is the zero-base form used by the native byte
comparison sites; it is not a separate preparation instruction. At least one
match configuration operation is required before reset-clean first use.
The ordinary first operand names a 64-bit register pair, with rN holding the
high word and rN+1 the low word of the external byte address. In semantic
syntax, `dma.read pair, destination, configured` and
`dma.write pair, source, configured` use the sticky length established by
`dma.count`; numeric width operands select fixed-width forms. Both external and
MURAM addresses may be unaligned.

The eight-byte selector-00 read also accepts a positive MURAM displacement:
`dma.read pair, base, 8, displacement` copies to
`MURAM[r[base] + displacement]`. Tested displacements are 0, 1, and `0xd0`;
the active encoding excludes the untested high displacement bit. Native
`0x5402d0d0` is disassembled as `dma.read r2, r26, 8, 0xd0`, not as a
separate task-context-source instruction.

The `0x5d2` write uses the same configured byte count in the tested context.
Its distinct encoding remains explicit as
`dma.write pair, source, configured {encoding=5d2}` because its possible
pipeline or completion distinction from the ordinary `0x552` write has not
been resolved.

The semantic frontend uses one operation name for both count sources:

```asm
    dma.count r5 {raw20_16=0x5}
    dma.count 0x40
```

The register form sets the byte count to `(r5 & 0xff) + 1`; the immediate form
sets it directly to the displayed value. The raw register-form auxiliary field
is retained because no visible length effect has been found for it. The exact
bit-25 alias is available as `encoding=alias` for binary reproduction. In the
tested same-task continuation, `wait.cont` replaces the effective configured
length with 16 bytes; program `dma.count` again after a wait when a different
length is required.

Task-order register writes and immediate mode writes are distinct operations:

```asm
    task.order.set r5 {encoding=op7, raw20_16=0x5}
    task.order.set r5 {encoding=op31, raw20_16=0x5}
    task.order.mode 0x2
```

The register forms copy `r5 & 3` and set `FPM_TSn.ORD` from bit zero. The
immediate form copies its low two bits but does not directly modify `ORD`.
The exact scheduler meaning of state bit one and the hidden distinction between
the operation-7 and operation-31 register forms remain unresolved.

`dma.status` is the retained mnemonic for source-region lookup/acquisition.
It uses the external-address register pair and the current `dma.count`, then
writes one four-byte handle/flag result at
`MURAM[r[muram_base] + displacement]`. A new acquisition sets bit 29; a hit
returns the same `0x40`-spaced handle without bit 29. The tested clean-boot
context accepts 64 handles before new sources return `0x50000000`. The
result width remains four bytes regardless of `dma.count`, but the count
changes which addresses share a region. Exact overlap, release, and the older
`0x900000c0` high flags remain open. `wait.cont` suspends
the current task, releases its Controller, and resumes it at the signed-low-16
word-relative continuation after the pending operation completes. Another task
can execute on that Controller while the waiter still owns pending DMA.
The resumed path begins with selectors 0-13 and 15 clear; code must publish a
new comparison result before using those predicates. `wait.cont` provides no
general ordinary-register save ABI. In forced same-Controller tests, an
intervening task's r24 assignment became the waiting task's resumed r24 on
Controllers 0 and 1. Sampled runs without that forced writer retained seeds in
r4-r7/r10-r15/r20-r23/r30, returned entry values in
r1/r2/r8/r9/r16/r25, updated r17, initialized r0/r3 zero, and cleared the live
DMA-low r19 after completion. These are path observations, not preservation
classes; code that waits must externalize every ordinary live value it needs.
`park.cont` records the same coordinate in `DRD0[31:6]` and parks without
immediately executing it. Neither form has a mode operand; its exact high half
selects the behavior.

`pcrel24.c3` exposes a signed 24-bit source-relative coordinate with no encoded
destination field. Hardware shows that positive and negative C3 representatives
neither change visible r6 nor override a following operand-6 store.

For every acquired stream:

```text
assemble(disassemble(stream)) == stream
```

Object files, external relocations, named registers, macros, sections, stack or
ABI directives remain unsupported. Semantic mnemonics will not be introduced
until operation behavior is independently supported.

The disassembler emits exact `0x791cfa00` independently as
`task.lifecycle.comp?`. It is a non-entry member of the tested two-word
lifecycle idioms; the syntax does not call it a delay slot or hide it inside
the preceding mnemonic.

Corpus-derived forms absent from the reference image have narrow assembly
definitions: `tstandnhi16.e52?` is a non-storing high-half AND-NOT test, while
`andnhi16.e56?`, `xnor32.de4038?`, `bset32r.dec038?`, and `lsr32.revcount`
expose their measured value equations. The semantic form of the latter is
`lsr32 destination, source, count {reverse}` and computes a logical shift by
the one's-complement of the low five count bits. `asr32 destination, source,
immediate {publish}` is the condition-publishing arithmetic-right immediate
form. `ornlane8` covers the F5C byte-lane OR-NOT family (`lane=3, imm8=0` is the all-ones load); raw selectors 5, 6, 7, 8,
10, 15, 20, 25, and 31 are hardware-confirmed, while untested raw selectors
remain explicit for lossless assembly.

The direct-memory raw operands remain numeric:

```asm
memw.read.s0 0, 26, 0x18
memw.read.s0 8, 0, 0
```

The first word loads current-frame CCBASE into value operand 0 in the tested
action-`0x06` task; the second uses address operand 0 as that MURAM byte base.
Index 0 is architectural r0: initial independent-mode receive dispatch,
explicit handoff, `task.boundary`, and tested Controller-action redispatch
initialize it to Controller ID. Ordinary ALU and memory forms can subsequently
overwrite and consume it as a scalar or MURAM address. The direct-memory syntax
prints raw numeric fields because r26/r28/r29 are contextual bases and the
historical vendor operand syntax remains unknown. The assembler does not invent
`sp`, `fp`, or `ic` aliases.

Do not infer a flat register namespace from the spelling alone. In D8C0's
bits20..16 input field, selectors 26-31 return Controller ID at raw entry. In
the same tested words, selector 31 in bits15..11 is scalar zero. The same
numeric values retain their separately established contextual meanings in
other operand fields.
