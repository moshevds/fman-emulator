> [!WARNING]
> **Note:** This repository consists of LLM-generated code. We make no claims about its
> correctness, completeness or fitness for any purpose. Treat all behaviour of the emulator,
> and every hardware fact it encodes, as unverified unless you have checked it yourself.

# fman-emu: LS1046A FMan controller emulator

An instruction-level emulator of the four RISC controllers inside the Frame Manager (FMan) of
the NXP LS1046A, together with behavioural models of the surrounding FMan engines (BMI, QMI,
FPM, Parser, KeyGen, Policer), BMan, the LS1046A SoC address map, and pluggable board profiles.
Written in pure Python 3 to develop and test FMan microcode without hardware; the only
third-party dependency is PyYAML.

This repository contains no vendor microcode, firmware images, or binaries. The tests and
conformance probes use only short instruction sequences written for them.

## Documentation

The reconstructed LS1046A FMan Controller ISA and assembly guides are included in
[`docs/`](docs/README.md):

* [`docs/fman-architecture-explainer.md`](docs/fman-architecture-explainer.md) — architecture overview, register namespaces, memory model, DMA, control flow, and predicates
* [`docs/assembly-language.md`](docs/assembly-language.md) — `qe-asm` / `qe-disasm` semantic and lossless encoding syntax
* [`docs/fman-task-and-unit-state.md`](docs/fman-task-and-unit-state.md) — task context, `0x70`-`0x7f` fixed-unit interface, and scheduler boundaries
* [`docs/fman-task-lifecycle.md`](docs/fman-task-lifecycle.md) — hardware task lifecycle state machine
* [`docs/fman-checksum-lifecycle.md`](docs/fman-checksum-lifecycle.md) — BMI, hard-Parser, Controller, and Tx checksum paths

## Installation

Requires Python 3.10+ and PyYAML:

```bash
pip install .
```

Installing the package provides the `fman_emu` library and the `qe-asm` command-line assembler
(also runnable without installation via `python3 -m fman_emu._vendor.qe_asm SOURCE -o OUTPUT`).

## Architecture overview

The core executes raw 32-bit words from an I-RAM image; it never sees assembler source.

| Module | What it is |
| --- | --- |
| `fman_emu.core`, `bus`, `task` | The four controllers, MURAM, the external (DMA) and FMan-local (unit 12) buses, task state and stage boundaries |
| `fman_emu.qe` | Decoder, disassembler and assembler front end over the bundled `qeisa` |
| `fman_emu.profiles` | `BoardProfile` definition and registry (`list_profiles()`, `get_profile()`, `MONO_GATEWAY_DK`) |
| `fman_emu.hw` | Behavioural model of the FMan around the controllers: BMI Rx/Tx/offline ports (independent and normal mode), internal buffers, BMan command window, normal-mode receive and storage profiles, QMan frame queues with order restoration, normal-mode transmit (S/G, checksum fill), normal-mode offline ports, FPM request lines and timers, controller events, and a four-controller scheduler |
| `fman_emu.parser` | Hard parser (Ethernet, VLAN, IPv4, IPv6 with extension headers, TCP, UDP) into the 32-byte Parse Result and FD status, plus running-sum checksum transform and soft-parser integration (`fman_emu.softparser`) |
| `fman_emu.keygen` | KeyGen: indirect scheme / classification-plan / port-partition memory (`FMKG_AR`), direct and indirect scheme selection, known-field and generic extraction with defaults and bit masks, CRC-64-ECMA-182 hash, FQID / policer / storage-profile generation, CC offset and next NIA |
| `fman_emu.policer` | Policer: 256-entry profile RAM behind `FMPL_PAR`/`FMPL_PE*`, port-ID mapping (`FMPL_DPMR`/`FMPL_PMRn`), pass-through, RFC-2698 and RFC-4115 metering in packet or byte units, colour, next action, and counters |
| `fman_emu.bman` | BMan: 64 pools, bring-up CCSR registers (FBPR, pool counts, free-proxy-record count with 64-buffer per-pool stockpile) and CPU software portals |
| `fman_emu.board` | Profile-driven behavioural models of board-level devices reachable by an FMan program: I2C controllers and muxes, SFP module EEPROMs, retimer, GPIO, SerDes1 cage lanes, mEMACs, PCS and PHY MDIO |
| `fman_emu.soc` | Profile-driven LS1046A as an Arm core sees it (`Ls1046a`): DDR banks, FMan CCSR, BMan CCSR and portals, board devices, big-endian MMIO, virtual generic-timer ticks, and lab-port wire injection |
| `fman_emu.probe_runner` | Stream-format-2 bare-metal probe runner (`EmuBoard`) executing op streams against `Ls1046a` |

## Board profiles

Board-level wiring (DDR banks, populated MACs/ports, SFP cages, SerDes lanes, I2C muxes,
GPIO boot/reset defaults, PHY addresses, and lab-port names) is not hardcoded in the emulator.
`Board`, `Ls1046a`, `EmuBoard` (unless given an existing `soc`), and `Fman` (unless given
explicit `ports`) require a board profile: either a registered profile name or a `BoardProfile`
instance.

Currently one built-in profile is shipped in-repo:

* `"mono-gateway-dk"` (`fman_emu.MONO_GATEWAY_DK`) — Mono Gateway DK (LS1046A)

```python
from fman_emu import BoardProfile, Ls1046a, Board, Fman, list_profiles

print(list_profiles())               # ('mono-gateway-dk',)
soc = Ls1046a("mono-gateway-dk")     # full SoC + board devices + FMan
fman = Fman(profile="mono-gateway-dk")
board = Board("mono-gateway-dk")
```

To emulate another LS1046A board, construct a custom `BoardProfile(...)` instance and pass it
directly to `Board(profile)`, `Ls1046a(profile)`, `Fman(profile=profile)`, or `EmuBoard(profile)`.

## Quickstart & API

### Core RISC (`fman_emu.core`)

```python
from fman_emu import Cpu, Task, Window, WAIT, HANDOFF

cpu = Cpu(scramble=True)                    # Cpu(muram=None, external=None, local=None, *, dma_immediate=False,
                                            #     scramble=False, stage_limit=100000, trace=None,
                                            #     yield_on_sm_retry=True, dma_write_sample="issue")
cpu.load(0x3600, words)                     # or cpu.assemble(source, org=0x3600), cpu.write_iram(pc, word)
ram = cpu.external.add_ram(0x8000_0000, 0x1000)
task = Task(tnum=4, port_id=0x10)
task.windows[28] = Window(cpu.muram, 0x4500)        # frame window; 29 = parameter page; 26 = task.ic (preset)
event = cpu.run_stage(0, task, entry=0x3600)        # -> BoundaryEvent
while event.kind == WAIT:
    cpu.complete_dma(task)                          # apply queued DMA, open count -> 0
    event = cpu.run_stage(1, task)                  # continue at task.continuation, any controller
```

* `Cpu.controllers[0..3]`: `Controller` with `r` (32 registers), `p` (predicate bank), `pc`, `steps`,
  `csum`, `crc`, `unit12`; `reg(n)`, `set(n, v)`, `predicates()` (bit mask).
* `Cpu.muram` (`Memory`, 0x60000 bytes), `Cpu.external` (`ExternalBus`), `Cpu.local` (`LocalBus`, unit 12),
  `Cpu.iram`, `Cpu.semaphores`, `Cpu.warnings`, `Cpu.total_steps`.
* `run_stage(controller, task, entry=None, resume=False, max_steps=None)`. A fresh stage starts at `entry`
  or `task.continuation`. `max_steps` ends the stage with a resumable `STEPS` event; `resume=True` continues it.
* `complete_dma(task, count=None)`: apply the oldest `count` (default all) queued requests; returns how many.
* `Task`: `tnum`, `port_id`, `continuation`, `drd[0..3]`, `open_dma`, `dma_queue` (`DmaRequest`), `dma_count`,
  `end_nia`, `fqid`, `order`, `retrigger`, `ic` (internal context memory), `windows`, `info_context`, `dispatches`.
* `BoundaryEvent`: `kind` (`WAIT`, `PARK`, `HANDOFF`, `REDISPATCH`, `BOUNDARY`, `COMPLETE`, and the emulator
  stops `SM_RETRY`, `STEPS`), `task`, `controller`, `pc`, `steps`, `continuation`, `nia`, `retrigger`,
  `dma_pending`, `payload`, `resumable`.
* `Cpu.hooks[mnemonic] = fn(cpu, controller, ins)` replaces or supplies an instruction (for example
  `tnum.alloc`); `Cpu.boundary_hook = fn(event)` sees every hardware boundary. Install hooks before the
  affected words first execute: decoded instructions are cached per I-RAM word until it is rewritten.
* `trace=True` prints one line per instruction to stderr; `trace=callable` receives `TraceRecord`
  (`controller`, `tnum`, `pc`, `word`, `text`, `changes` (registers, `p`), `predicates`).
* Errors: `Unimplemented(word, pc, mnemonic)`, `Runaway` (more than `stage_limit` instructions in a stage),
  `BusError`, all subclasses of `EmuError`.
* `fman_emu.qe`: `decode(word, pc)`, `disassemble(word, pc)`, `assemble(source, org=None)`, `assemble_cli(path, out)`.

Bus interfaces. An external bus is anything with `dma_read(address, n) -> bytes` and
`dma_write(address, data)`. `ExternalBus` maps devices (`read(offset, n)`, `write(offset, data)`) at 64-bit
addresses. The board finding that a DMA read touches more of a device than it delivers is a bus property:
`ExternalBus(read_span=lambda address, n: (address2, n2))` names the span really read; the core still gets
exactly `n` bytes. `LocalBus` gives unit 12 MURAM plus registers (`register(address, value)` or `map`).

### Hardware model (`fman_emu.hw`)

`fman_emu.hw.Fman(*, profile=None, ports=None, seed=None, slice=None, ...)` wraps a `Cpu` (pass either
a `profile` or an explicit `ports` list). Load an image with `load_image(words)`, run the reset entry with
`reset()`, configure and enable ports through `host_write32`, deliver frames with `receive(port_id, frame)`,
and run with `run()`; transmitted frames appear in `fman.ports[port_id].wire`. `slice=(lo, hi)` with a seed
interleaves the controllers at instruction granularity to expose races. Behaviour known only from how
existing microcode uses the hardware, or assumed, is marked `ASSUMED` or `GUESS` in the source.

* Request lines (`FMFP_EXTC`, `EXT1`, `EXT2`): a raise is an edge and a latch. It re-admits the line's
  TNUM only if that task is parked at that moment; a latched line ignores raises until cleared.
* Line timers (`FPM` 0x58/0x5c): `fman.clock` is `FMFP_TSP`, set by the test; each rising edge of the
  selected bit wakes the line's parked task (several edges in one step give one tick). `timer_next()`
  and `timer_kick()` let a test deliver ticks without moving the clock.
* BMan: `fman.pool(bpid)` is a pool (a list of addresses the host fills; a seed randomises which one a
  pool gives); `fman.bman_log` records every release, acquire, BMI allocation and return. The
  controllers reach BMan through the gated command window at BMI common 0x60/0x64/0x70/0x74.
* Normal-mode receive: `0x500002` takes a buffer from the port's pool or the storage profile
  selected with `frame.icad_spid.set` (block at 0xdc000), writes the frame at the margin, puts the frame
  descriptor into the IC and continues at `FMBM_RFENE`: a controller action or the QMI
  enqueue `0x540000`/`0xd40000` (not board-checked); `0x5000e0` returns the buffer.
* QMan: `fman.fq_init(fqid, channel, threshold)` stands for the host's Init FQ. `0x540000` enqueues the
  IC's frame descriptor to `task.set_fqid`'s queue (rejected: the buffer goes back to its pool), then
  the flow goes on at `FMQM_PnEN`; `0xd40000` with `FMBM_RFCA` OR holds a task until the port's earlier
  tasks have passed. A normal-mode transmit port whose `FMQM_PnDC` sub-portal is the queue's channel
  sends the frames (single buffer or S/G, at most 16 entries; FD command RPD | DTC fills IPv4 and
  TCP/UDP checksums) and with EBD returns their buffers. `fman.host_enqueue(fqid, fd)` and
  `fman.host_dequeue(fqid)` are the host's side; `fq_init` also takes the FQD's `context_a`/`context_b`.
* Normal-mode offline port (not board-checked; RM 5.4.3.1, 5.5.5.7, 5.5.6.11):
  with `FMBM_OFDNE` = QMI dequeue (`0x580000`) the port takes FDs from the FQs of its `FMQM_PnDC` channel, one per
  task up to `FMBM_PP` MXT + 1 tasks. `FMBM_PPn` start at the values observed on LS1046A after an FMan reset
  (offline ports 2-3 MXT 0, 4-7 MXT 5, 1G Rx 3, 10G Rx 13). With a controller `FMBM_OFDNE` an enable starts MXT + 1
  tasks and none follows when one ends. The IC gets the FD, the ICAD from `FMBM_OFQID` and `FMBM_OPP` (A0 = PNUM, bits
  24-31, as the register figure; RM Table 5-32 says 8-15) with context A's A0V/A1V/A2V(+OVOM)/B0V overrides and ICMD,
  `FMBM_OCCB`, KS 0 + `FMBM_OFPNE` and Parse Result defaults from `FMBM_OPRAI`; the enqueue FQID is context B's with
  OVFQ, else `FMBM_OFQID`. `FMQM_PnDN` `0x500208`/`0x50020c` fetches the frame header or the whole frame (single
  buffer; EBD returns it at the whole-frame fetch) into internal buffers with the frame window at its first byte,
  then the task continues at `FMBM_OFNE`. The parser and KeyGen run on the fetched bytes (after the parser,
  `FMBM_OFPNE`). Prepare to enqueue `0x500002` without allocation (RM 5.5.5.7.4: an offline port allocates only
  with VSPE = 1 and EBAD = 0, which is refused) keeps the dequeued FD and goes on at `FMBM_OFENE`. Prepare to enqueue and Discard Frame
  `0x5000c1` go through the enqueue or discard decision (RM 5.5.6.8, Table 5-190):
  Discard Frame sets FD status DIS (bit 14); a status bit in `FMBM_OFSEM`, or in `FMBM_OFSDM` with
  `FMBM_OCFG[FDOVR]`, sends the frame to `FMBM_OEFQID`; a bit in `FMBM_OFSDM` alone drops it (its buffer goes to no
  BMan pool and the port goes on); with neither the frame keeps its queue, DIS included. With ICAD A2 NENQ (RM
  Table 5-24, FMan_v3) a frame that is not dropped skips the enqueue and the task's internal resources are released;
  its FD's buffer stays where it is. `0xd40000` needs `FMBM_OFCA` OR and restores dequeue order (ASSUMED).
  `FMQM_PnEN` `0x5000c0` ends the task after its enqueue and the port takes the next FD. Refused: S/G FDs,
  `FMBM_OIM` margins, FD command bits other than DCL4C without ICMD, enqueue FQID 0.
* Continuous mode (RM Table 5-24 NL, 5.5.5.3.4, Table 5-87; ASSUMED, not board-probed): with ICAD A2 NL the
  release stage after a QMI enqueue keeps the task, its IC and internal buffers and goes on at `FMBM_RCMNE`/
  `FMBM_OCMNE`. The QMI enqueues whatever FD the IC holds, also one the controller built in a buffer it acquired
  without a prepare to enqueue (ASSUMED); the BPID-255 FD of an unprepared receive frame is refused. A2 EBAD/FWD/CWD
  are ignored where nothing is allocated; other A2 bits stay refused. BMan pool numbers above 63 are refused.
* A hand-over to controller action 0 runs the reset entry as that task. A task that becomes another TNUM (`park.cont`
  after `task.info.set_low8`) keeps its old TNUM as one of its port's tasks.
* DMA requests still open when a task hands over to BMI/QMI are completed first (ASSUMED;
  `Fman(profile=..., open_dma_at_handover="refuse")` makes it an error).
* `FMFP_PRC` CPA 3 makes a PortID unconstrained: its stages may run on several controllers at once.
* Parse Result and parser: at receive BMI writes IC+0x20..0x3f from `FMBM_RPRI_1..8` (RM reset values when the host
  wrote none: logical port = PortID, offsets 0xff) and the gross frame sum at IC+0x2a; all 8 bits of
  `FMBM_RFNE[FDCS]` (`[31:24]`, including DCL4C) show in the FD status, and `FMBM_RIM[FOF]` shifts the internal buffer
  start by `16 * FOF` bytes while trimming the parser's visible length. An NIA for the parser (`0x440000`, from
  `FMBM_RFNE` or a controller hand-over) runs `fman_emu.parser` and continues at `FMBM_RFPNE`; afterwards the frame
  window and `frame.base` point at the parse end. Prior parser errors (`fd_status & 0xf8`) or pre-populated nonzero
  `L2R`/`L3R`/`L4R` bypass parsing. Supported hard-parser encapsulations include Ethernet, 802.3 LLC/LLC+SNAP, VLAN
  (0x8100, 0x88a8, and two configured `FMPR_PxCTPID` values), PPPoE, MPLS, IPv4, IPv6 (with hop-by-hop, routing,
  fragment, and destination options), GRE, IP-in-IP, TCP, UDP (with short-packet padding removal), IPsec ESP/AH,
  SCTP, and Other L3/L4 shells, plus non-Ethernet start HXSs (`IPV4`/`IPV6`/`OTHER_L3`/`OTHER_L4`). Soft-parser
  sequences configured in parser RAM (including `CASE1_DJ`/`CASE2_DC`/`CASE2_DJ`, `FMPR_RPCLIM` cycle limit, and
  zero-padded negative-start `FW`/`RA`/`PA` loads) are executed by `SoftParser`. Unmodelled encapsulations (MinEnc,
  DCCP, nested tunnels, IPv6 routing-header option) and disabled parser (`FMPR_RPIMAC[PEN]` clear or
  `FMPR_PxCAC[PSTOP]` set) raise `ModelError`.
* MAC receive: `Fman.mac_receive(mac, frame)` reads the mEMAC that a board model maps (`fman_emu.board`):
  requires `COMMAND_CONFIG[RX_EN]`, enforces `PROMIS = 0` unicast (`MAC_ADDR_0`/`1`), broadcast, and 64-entry
  `HASHTABLE_CTRL` (`0x02C`, 6-bit per-byte parity hash) multicast filtering, truncates oversized frames
  (`len + 4 > MAXFRM`) to `min(len - 4, MAXFRM & ~3)` with FD status `LGE` (`0x40000`), appends 4-byte FCS when
  `CRC_FWD` (`0x40`) is set on non-oversized frames, and updates mEMAC Rx (`0x100`–`0x1A8`) and Tx (`0x200`–`0x2A0`)
  statistics counters. The SoC's `wire_in` also requires the cage's SerDes lane to be powered.

### Board & SoC models (`fman_emu.board`, `fman_emu.soc`)

`fman_emu.board.Board(profile).attach(cpu.external)` maps the CCSR devices and the FMan MAC/MDIO
blocks for controller DMA; `attach_fman(cpu.local)` also maps the FMan blocks for unit 12. Test controls:
`insert_module(cage, a0)`, `remove_module`, `set_los`, `set_phy_link`, `set_pcs_link`, and queries such as
`mac_enabled("MAC9")`. MACs are named by hardware identity (MAC name or Rx PortID).

`fman_emu.soc.Ls1046a(profile)` combines DDR banks, FMan CCSR, BMan CCSR and portals, and `Board(profile)`
at their LS1046A physical addresses, with big-endian MMIO accessors (`read32`/`write32`), virtual generic-timer
ticks, and `wire_in(lab_port, frame)` for lab-port frame injection.

## Running the tests

```bash
python3 -m pip install PyYAML        # or your distribution's package (python3-pyyaml)
python3 -m tests                     # from the repository root: all suites
```

Or one suite at a time, from anywhere:

```bash
python3 tests/selftest.py [-v] [-k name] [--quick]    # core: 45 tests
python3 tests/test_board_model.py                     # board devices & profiles: 21 tests
python3 tests/test_hw_model.py [-k name]              # FMan hardware model: 33 tests
python3 tests/test_keygen.py [-k name]                # KeyGen through the hardware model: 10 tests
python3 tests/test_policer.py [-k name]               # Policer through the hardware model: 10 tests
python3 tests/test_offline.py [-k name]               # normal-mode offline port: 15 tests
python3 tests/test_soc.py [-k name]                   # SoC model and probe runner: 10 tests
python3 tests/test_softparser.py [-k name]            # soft parser: 4 tests
```

## Conformance probes

`conformance/` holds 60 end-to-end probes written against the stream-format-2 probe runner
(`fman_emu.probe_runner.EmuBoard` and `conformance/runner2/`): each probe builds op streams,
executes them against `Ls1046a(profile)`, checks invariants, and records the raw values it read.

```bash
python3 -m conformance --list
python3 -m conformance --profile mono-gateway-dk [probe ...] --record emu.json
python3 -m conformance.compare baseline.json emu.json
```

`--profile` is required when running probes. Record keys starting with `t_` (virtual times) or
`x_` (instance-specific values such as internal buffer addresses) are skipped by `conformance.compare`.
(Real-hardware `--board` probe runner support is intentionally out of scope on this branch.)

Probes included:

* `boot`, `bman_portal`, `r1_window`, `request_line`, `service_task`, `task_sequence`, `core_features`, `match_csum_f17_edges`
* `unit_ops`, `checksum_copy`
* `classifier_match`, `match_one_byte`, `match_r4_load`, `match_r4_arming`, `match_r4_timing`, `match_r4_mask`, `match_frame_r4`
* `dma_address_width`, `dma_deas`, `mem_alignment`, `dma_region`, `dma_region_release`, `memw_high_bits`, `dma_count_boundaries`, `r28_alignment_spid`
* `parser_result`, `parser_edges`, `soft_parser`, `soft_parser_edges`, `keygen_result`, `keygen_edges`, `policer_result`, `rx_prepare_return`

## What is modelled faithfully

The instruction-level model follows the LS1046A ISA documentation in [`docs/`](docs/README.md) and
the bundled `isa/*.yaml` definitions in `fman_emu/_vendor/isa/`:

* Four controllers, each with its own r0..r31 and 32-bit packed status/predicate register r31 (`p[k]` at bit
  `31 - k`, bit 0 = `p[31]` hardwired `1`). In ordinary ALU ops targeting other registers (`c != 31`), port B,
  `add32`/`sub32`, `cmp32`, and memory bases, r31 reads zero; in non-arithmetic D-family ops targeting r31
  (`a == 31, c == 31` on 3-reg logical ops, `not32` `D7`/`DD`, `select32`, and `bset32`/`bclr32`, even with
  `{discard}`, plus bitwise `imm16` and `not32` `EE4` on r31), port A reads the packed status word. Non-`discard` writes with destination in bits
  `10..6` (3-reg ALU, `not32` `D7`/`DD`, `select32`, shifts/rotates, `bset32`/`bclr32`, `clz*`, `merge*`,
  `rotmask32`) or `imm16`/`not32` `EE4` update `p[0..30]` (pre-transform on 3-reg ops; `p[16..30]` when
  `{publish}` drives `p[0..15]`), while bits-`15..11` destination forms (`lane8`, `bfins*`,
  `rotcombine`, `not32` `F64`, memory loads) drop writes to r31. Registers stay with the controller, not the
  task. `scramble=True` overwrites r1..r25 with `0xBAD0ssnn` at every stage start so that reliance on a register
  across a boundary fails visibly even on one controller.
* Predicates p0..p15 (carry/borrow/last shifted-out, zero, sign, halfword/byte-zero
  classes, overflow, sticky overflow, signed relations), p25 always true, p30 pending semaphore.
  Logical publication clears p0/p8/p10/p11 and keeps sticky p9 (conditional `sub32 {publish, select=...}` also
  publishes logical flags on its false path). Arithmetic flags and p15 (`0x80000000`) come from the
  untransformed ALU operation (memory `mem*.readz`/`ld.sm.readz` always clear p15), other result flags from the
  transformed value. Branch condition: register bit `31 - code`, or
  predicate `code` when the register is r31; both selectors 31 are unconditional.
* 14-bit PC over 0x4000 words; targets wrap; links (`r30 = PC + 2`) are not reduced (0x3fff links 0x4001).
  A-family writes the link whether or not it transfers; companion forms (bit 26 clear, `2e5f`, `93`, `9b/98`)
  capture the decision, execute PC+1 once, then transfer. `jmptbl`, `ret`, `indirect`, `callind`,
  `brbitset.ind`/`brbitclr.ind`, `retry.sm`.
* ALU: 16-bit immediates (low/high, and/or/xor/andn/orn, carry/borrow, discard, publish), three-register
  matrix with result transforms (bswap, swap8, rol16, lsr8, lsr1, low16, bitrev8), increment/decrement,
  carry/borrow, predicate-selected forms, `select32`, `not32`, shifts and rotates (register count mod 32,
  reverse, rotate through carry), `bset32`/`bclr32`, `clz*`, byte-lane immediates (`add`/`sub`/`and`/`or`/`andn`/`orn`/`xnor`), `merge32`,
  `rotmask32`, `bfins32`/`bfinsn32`, `rot{xor,and,bic,or,orn,xorn}32`, `xnori16` (`0xEE4`/`0xEE6`),
  publishing the result predicates; bit 10 set raises `Unimplemented`). Bitwise ALU ops targeting `r31`
  (`a == 31, c == 31` on 3-reg logical ops and `bset32`/`bclr32`, or bitwise `imm16` on `r31`) read the packed
  32-bit status word on port A and write `p[0..30]` directly when `{publish}` is clear (including clearing sticky
  overflow `p9` via `andn32 r31, r31, 0x00400000`; board 2026-12-13). Bitfield forms
  are cross-checked against the bundled `qeisa.fman_bfins` / `qeisa.fman_circular_geometry` reference models in the self-test.
* Memory: 1/2/3/4/8-byte loads and stores, r31 base is address zero, r26/r28/r29 select per-task windows.
  Through an ordinary register the MURAM coordinate is the low 24 bits.
  Alignment follows the dispatching port's frame command attributes (`FMBM_RFCA`/`TFCA`/`OFCA` MR bit MA,
  `0x00080000`): with MA set plain loads and stores through all bases (ordinary registers, r26, r28, r29)
  use the exact byte address (while `ld.sm`/`st.sm` remain width-aligned); with MA clear the address is
  `align_down(base + disp11, width)` on the physical MURAM address (including r28, even when unaligned after the
  parser; board 2026-12-11). A task without a port aligns (ASSUMED). MA and DEAS are sampled when BMI dispatches
  the task. `ld.sm`/`st.sm` semaphores per 32-byte region, shared by all controllers, owned by the invocation that
  acquired them.
* DMA: `dma.read`/`dma.write` (fixed sizes and `configured`), `dma.count`, external address in
  `r[n]:r[n+1]` of 40 bits (high register's low byte + low register) when the port's FCA MR bit DEAS
  (`0x00040000`) is set; with DEAS clear `r[n]` alone is a 32-bit address and `r[n+1]` is ignored.
  The MURAM side is a 24-bit coordinate as for `memw`.
  `dma.status pair, base, displacement` acquires a `dma.count`-byte source region into MURAM at its handle
  and writes `0x20000000 | handle` (new), the handle (known) or `0x50000000` (64 taken) to `MURAM[base + displacement]`;
  handles `0x000`, `0x040`, ... Regions persist across plain `0x552` `dma.write` and task end (`0x5000c0`),
  and are released by `0x5d2` (`dma.write ..., configured {encoding=5d2}`), with the lowest free handle
  reused (board 2026-12-11, conformance `dma_region_release`).
  Requests are queued on the task and applied by `complete_dma` (or at once with `dma_immediate=True`).
  `wait.cont` resumes with p0..p15 and p30 clear and r0 = 0.
* Task primitives: `task.set_cont[.reg]`, `task.retrigger[.default_cont]`, `task.handoff`, `park.cont`,
  `wait.cont`, `task.redispatch`, `task.boundary` (DRD0 = source << 6, payload in DRD2/DRD3, r30 zero at the
  continuation), `task.complete_cont`, `task.set_end_nia`, `task.set_fqid`, `task.order.set` (bit 0 is `ORD`),
  `task.order.mode` (channel only), `task.order.read`, `task.pram_stage.set/read` (before a write, `.read` returns
  the task's IC MURAM address; a `task.boundary` after a staging write raises `ModelError`).
* Task identity: `task.info.set_low8`/`set_low14`/`set_context` replace bits of the visible `task.info`
  word; the low byte names the TNUM that `task.set_cont[.reg]`, `task.retrigger[.default_cont]`, `park.cont`,
  `frame.icad_a2_ops.set`, `unit4.f17.submit1`, and `task.order.set` act on (via `Cpu.foreign_task_op` /
  `Cpu.resolve_task` when naming another live TNUM).
* Units: `controller.id`, `regpair.init`, `task.info`, `frame.port_id`, `frame.base`, `task.pram_base.read`,
  unit 12 (`unit12.load32/store32/result`), Internet checksum and CRC-16 (`csum.init/setup/accum/result`,
  `crc16.init/result`; mode 0, mode 24 `csumcopy.accum` with `{descending}`, mode 56 `csumcopy.accum.fixed`),
  `unit.arg1`, `frame.icad_a2_ops.set/read`, `or32 r2, r31, r2 {publish}` (`d9ff10b8`, formerly `test32 r2`), `bset32 r1, r31, 0x16` (`d2dfb07e`, formerly `li32 r1, 0x00400000`),
  and `unit4.f17.submit1`/`read32`.
* Frame coordinate: scalar r28 (`frame.base`) is writable by ordinary instructions; its low 24 bits are the MURAM
  address the frame window reads at, while the top byte (Rx margin) does not move it. `bfins32 r28, rA, 0/8/16/24, 24, 0` (formerly `framewin.fb`) replaces the
  low byte of its target with byte `[3,0,1,2][selector]` of the source.
* Match unit (per controller): `match.set_adbase` latches `low24(source)`, `match.set_gmask` the GMASK;
  `ccmatch.lookup` and `keycmp.run` share one engine. Key from `r[L]` (bits 20..16), table from `r[R]` (bits 15..11),
  entries MS-aligned with optional local mask (LM) and GMASK on the first four key bytes. The selected entry (or
  `entries` for no match) is `keycmp.status`; the next `2e5f` transfer publishes `r0 = base + 16 * entry`.
* Receive IC, KeyGen (`fman_emu.keygen`, RM 5.10), and Policer (`fman_emu.policer`, RM 5.11): see each module's
  docstring for the exact register maps, hardware facts, and documented assumptions.

## Approximations and unknowns

Anything not listed as implemented raises `Unimplemented`; nothing is a silent no-op except `nop`/`fill.ff`
and `unit0.f8.result` (writes zero).

Choices made where hardware behaviour is not fully specified:

* A blocked `ld.sm` still performs its load and sets p30; the value is the current memory content.
  `yield_on_sm_retry=True` returns a resumable `SM_RETRY` event when `retry.sm` loops on a blocked semaphore,
  so the outer model can run the owner; with `False` the stage spins into `Runaway`.
* `st.sm` releases the most recently acquired region of the invocation, whatever address it stores to.
  Release order with several held regions is unknown. Ownership survives the end of the invocation
  (a later invocation of the same TNUM is not the owner).
* `task.dma_count` is reset to 1 byte at initial task entry and at every stage boundary (`wait.cont`,
  `task.redispatch`, `task.retrigger` + `task.handoff`, `park.cont`; board 2026-12-11).
* DMA write data is sampled from MURAM when the request is issued (`dma_write_sample="complete"` samples at
  completion instead). Requests complete in issue order and never fail.
* r0 is the controller index at every stage start except after `wait.cont`, where it is zero.
* `task.handoff` without an installed continuation leaves DRD0 and `task.continuation` unchanged.
* `task.info` returns `flag << 31 | high << 24 | tnum << 16 | low << 8 | tnum`; the two context bytes default to
  the port id and can be set with `task.info_context`. Bits written by `task.info.set_*` stay for the task's life
  (ASSUMED) until it becomes another TNUM.
* TNUMs: one pool of 128. BMI dispatch takes the first free one; `tnum.alloc` starts at 5 (ASSUMED: it never hands
  out 0..4).
* A service TNUM built by `task.set_cont` for another TNUM has PortID 0 and an internal buffer for r26 (ASSUMED).
  The TNUM a task leaves by parking as another one is not freed (ASSUMED; `Fman.orphaned`).
* p16 (controller-0 startup flag used by `brctrl0`) is plain state set by the outer model. Predicates 17..24,
  26..29 and 31 have no documented producer and raise `Unimplemented` when consumed.
* Writes to r26/r28/r29 update the task's bound window (low 24 bits) while preserving any top byte in the scalar
  value (or raise `EmuError` when no window is bound); immediate writes to r27 are ordinary writes.
* `csum.accum` without a preceding `csum.setup` runs in little-endian word byte order (`addr ^ 3`, board-verified).
  Through an ordinary register its start address is the low 24 bits.
* Doubleword register pairs (`memd.write.s0`, `memd.write.upd`, `memd.read.s0`, 8-byte `ld.sm`/`st.sm`) use `(n, n | 1)`:
  odd `n` duplicates `r[n]` on stores (including `0x1f`, which stores eight zero bytes) and writes only `r[n]` on loads.
  `memd.write.upd` (formerly `memd.write.s2`) also updates `r[base] = (r[base] + sx11(disp)) & 0xffffffff`.
* BMI internal-buffer links (port register 0x388, ASSUMED layout: `buffer_a << 16 | buffer_b`, units of 256 bytes,
  `A == B` ends the chain) accept buffers the task owns or MURAM units outside BMI's buffer pool.
* Match unit (ASSUMED where hardware left room): first matching entry wins; GMASK applies to one lookup and is
  all ones otherwise; `ccmatch.lookup` with no `set_adbase` since reset raises `Unimplemented`, while `keycmp.run`
  read back with `keycmp.status` needs none; the 1-byte r4 form (shape 0x30) compares r4's top byte under a mask
  of r5's top byte and GMASK; the 1-byte r3 (0x34) and r6 (0x28) forms are refused.
* Checksum copy (ASSUMED where hardware left room): the `unit.arg1` latch persists on its controller (cross-stage
  reuse or missing latch is noted in `cpu.warnings`); the fixed form copies its CRC length; overlapping ranges
  copy as if the source were read first (noted); a descending contribution pairs bytes in walk order for the
  Internet sum.
* A control transfer or boundary in a companion position raises `EmuError` rather than guessing.
* `clz32` is unscaled; `clz128`, `clz128.low16`, `clz128.low8`, `clz128.high8`, `clznot128` (formerly
  `clz4*`/`clznot4`), and `clzclear32` all scale by 128 (`<< 7`) on hardware.

Not implemented (raise `Unimplemented`): `tnum.alloc`, `unit0.startup2/3/4`, `unit4.f3.write0`, the `s26` lifecycle forms, `task.set_cont.retrigger.*`,
`frame.base.set`/`merge_*`, `frame.icad_spid.*`, `frame.next_nia`,
checksum 24-bit/CRC-32 modes, descending mode 0, `search.*`, `scan32.*`,
`popcnt*`, publication from count forms, `xor16.*`, `cmpflags.result`,
`imm16.eblink`, `pcrel24.c3`, `pcrel16.*`, `lea14` to r31, conditional linking indirect forms, units other than
those listed, `noeffect.30/80`, all `*.raw`/`special*` words and undecodable words. `fman_emu.hw.Fman`
supplies `tnum.alloc`, `unit0.startup2/3/4`, `regpair.init`, `frame.base.set`/`merge_lo8`/`merge_hi8` and
`frame.icad_spid.set/read` through hooks (`read` before a `set` gives the port default `FMBM_RPP` VSPE << 8 |
`FMBM_RFQID` B0 with bit 31 clear on a normal-mode receive task, and with bit 31 set after `set`, board
2026-12-11; raises `Unimplemented` otherwise).

## Layout

```text
docs/                  LS1046A FMan ISA, assembly language, task & checksum documentation
fman_emu/              the emulator (core, hw, parser, keygen, policer, bman, board, soc, profiles, probe_runner)
fman_emu/_vendor/      bundled qeisa code and data (see its README.md)
tests/                 unit & integration test suites (run via `python3 -m tests`)
conformance/           60 end-to-end conformance probes, driver, compare.py, and runner2/ stream library
```

## Bundled code

`fman_emu/_vendor/` holds a minimal subset of the `qeisa` package from the `qe-isa-research` project
(decoder, disassembler, assembler, and two bitfield reference models used by the self-test), its
command-line assembler, and the instruction-set data those read, reduced to the fields the loaders use.
[`fman_emu/_vendor/README.md`](fman_emu/_vendor/README.md) records the upstream commit and every change made.

## Licence

No licence has been chosen yet for this repository, including the bundled code in
`fman_emu/_vendor/`. Until one is added, no permission to use, copy, modify or distribute it is
granted beyond what applicable law allows.
