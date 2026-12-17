"""Conformance probes: each runs unchanged on the board (probe runner) and on the emulator.

A probe is `fn(board, lib) -> record`.  `lib` holds the probe-runner host library modules
(`lib.runner`, `lib.fman`); `board` is the library's Board or fman_emu.probe_runner.EmuBoard.
The probe builds streams, runs them, makes its checks with `lib.runner.check` (what our model
assumes) and returns a record: a dict of the raw values it read, in a JSON-able form.  Two
records of one probe, from the board and the emulator, must be equal (`python3 -m
conformance.compare`), except for keys that start with "t_" (times; the emulator's are virtual) or
"x_" (values that differ by nature, such as internal buffer addresses).

Every FMan image here is written for these probes (test-only code, assembled from the source
below with the bundled assembler); none is copied from other microcode.

Board safety, as for the firmware tree's DPAA probe sets: run from the U-Boot prompt with no
OS and no `monosw start`; the probes reset FMan and program the write-once BMan FBPR base
(fman.FBPR_BASE, the value those sets use); nothing is written to eMMC or SPI; SoC reset
before booting an OS.
"""
import struct

from fman_emu.qe import assemble

DATA = 0x30000              # MURAM the images use (fman.fman_reset zeroes 0x30000..0x32000)
MAGIC = 0x43465230          # "CFR0"
BPID = 40                   # a pool the firmware tree's probes do not use
BUFFERS = 0x9_4000_0000     # buffer addresses for BMan (BMan never touches the memory)


def words_of(source):
    origin, words = assemble(source, 0)
    if origin != 0:
        raise ValueError("image must start at I-RAM word 0")
    return words


REGPAIRS = "\n".join(f"    regpair.init r{n}" for n in range(0, 32, 2))

# Each controller runs I-RAM word 0 once after IREADY.  The reset context writes MAGIC at
# DATA + 0x10 + 4 * controller.id and its task.info at DATA + 0x20 + 4 * controller.id,
# then hands the controller back.
BOOT = f"""
reset:
{REGPAIRS}
    unit0.startup2
    unit0.startup3
    unit0.startup4
    lihi16 r24, 0x{DATA >> 16:x}
    lihi16 r3, 0x{MAGIC >> 16:04x}
    ori16 r3, 0x{MAGIC & 0xFFFF:04x}
    controller.id r1
    lsl32 r2, r1, 2
    add32 r2, r2, r24
    memw.write.s0 0x3, r2, 0x10
    task.info r4
    memw.write.s0 0x4, r2, 0x20
    task.handoff
"""


def boot(board, lib):
    """I-RAM load (auto-increment write, select readback), IREADY, and the reset entry on
    each controller."""
    runner, fman = lib.runner, lib.fman
    image = words_of(BOOT)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    before = s.r32(fman.fm(fman.IRAM_IREADY), be=True)
    back = fman.iram_load(s, image)
    ready = s.r32(fman.fm(fman.IRAM_IREADY), be=True)
    seen = s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True)
    slots = s.rblock(fman.fm(DATA + 0x10), 8, be=True)
    iadd = s.r32(fman.fm(fman.IRAM_IADD), be=True)
    h = board.run(s)
    runner.expect_ok(h, "boot")
    runner.check("boot: I-RAM readback CRC", back.value is not None and back.value["crc"] == runner.Stream.crc_words(image))
    runner.check("boot: IREADY clear after FM_RSTC", before.value == 0, f"{before.value!r}")
    runner.check("boot: IREADY set", ready.value == 0x80000000, f"{ready.value!r}")
    runner.check("boot: every controller ran the reset entry", slots.value is not None and slots.value[:4] == [MAGIC] * 4,
                 f"{[hex(v) for v in slots.value or []]}")
    return {"status": h["status_name"], "ireadys": [before.value, ready.value], "iadd": iadd.value,
            "readback": back.value, "slots": slots.value, "seen": seen.value and seen.value["ok"]}


def bman_portal(board, lib):
    """BMan bring-up and the CPU software portal: releases, pool counts, acquires (order),
    an acquire from an empty pool, and the free-proxy-record count."""
    runner, fman = lib.runner, lib.fman
    content = fman.BMAN + fman.B_POOL_CONTENT + 4 * BPID
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    ip, ar, fpc0, ecsr, isr = fman.bman_init(s)
    left = s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    n0 = s.r32(content, be=True)
    fpc1 = s.r32(fman.BMAN + fman.B_FBPR_FPC, be=True)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, BUFFERS, 0x1000, 20)
    n1 = s.r32(content, be=True)
    fpc2 = s.r32(fman.BMAN + fman.B_FBPR_FPC, be=True)
    got = [s.bm_acquire(fman.BP_CE, fman.BP_CI, BPID) for _ in range(3)]
    n2 = s.r32(content, be=True)
    rest = s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    empty = s.bm_acquire(fman.BP_CE, fman.BP_CI, BPID)
    n3 = s.r32(content, be=True)
    fpc3 = s.r32(fman.BMAN + fman.B_FBPR_FPC, be=True)
    h = board.run(s)
    runner.expect_ok(h, "bman_portal")
    addresses = [g.value and g.value["addr"] for g in got]
    released = [BUFFERS + 0x1000 * n for n in range(20)]
    runner.check("bman_portal: IP_REV_1", ip.value == 0x0A020201, f"{ip.value!r}")
    runner.check("bman_portal: pool counts", [n0.value, n1.value, n2.value, n3.value] == [0, 20, 17, 0],
                 f"{[n0.value, n1.value, n2.value, n3.value]}")
    runner.check("bman_portal: acquired buffers were released", all(a in released for a in addresses), f"{addresses}")
    runner.check("bman_portal: drain took the rest", rest.value == 17, f"{rest.value!r}")
    runner.check("bman_portal: empty pool acquire reports 0 buffers",
                 empty.value is not None and empty.value["ok"] and empty.value["verb"] & 0x0F == 0, f"{empty.value!r}")
    # FBPR_AR before bman_init and ERR_ISR depend on earlier runs since the SoC reset (FBPR is write-once)
    return {"status": h["status_name"], "ip_rev": ip.value, "x_fbpr_ar": ar.value, "ecsr": ecsr.value,
            "x_err_isr": isr.value, "left_over": left.value, "counts": [n0.value, n1.value, n2.value, n3.value],
            "fpc": [fpc1.value, fpc2.value, fpc3.value], "acquired": [g.value for g in got],
            "drained": rest.value, "empty": empty.value}


# The controllers' BMan command window in BMI common (0x80060 gate, 0x80064 command, 0x80070/74
# address).  The reset entry is BOOT's; an offline-port task (NIA 1) serves a mailbox at DATA + 0x40:
#   +0x40 ALIVE (passes)  +0x44 CMD (1 release, 2 acquire; the task clears it when done)
#   +0x48 A0 BPID  +0x4c A1 address high  +0x50 A2 address low
#   +0x54 R0 0x80070 after the command  +0x58 R1 0x80074  +0x5c R2 reads of 0x80064 until bit 31
#   was clear  +0x60 R3 gate attempts  +0x64 DONE (commands)  +0x68 task.info of the offline task
MB = DATA + 0x40
R1_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 oh_entry {{encoding=b7}}
{BOOT}
oh_entry:
    lihi16 r24, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r24, 0x40
    addi16 r1, 1
    memw.write.s0 0x1, r24, 0x40
    task.info r2
    memw.write.s0 0x2, r24, 0x68
    memw.read.s0 0x1, r24, 0x44
    addi16 r1, 0 {{publish}}
    cbrz14 oh_idle
    subi16 r1, 1 {{discard, publish}}
    cbrz14 cmd_r1
    subi16 r1, 2 {{discard, publish}}
    cbrz14 cmd_r1
    li16 r2, 0xbad0
    memw.write.s0 0x2, r24, 0x54
    xfer14 cmd_done {{encoding=b7}}
oh_idle:
    wait.cont oh_entry
cmd_r1:
    controller.id r10
    addi16 r10, 1
    lsl32 r10, r10, 28
    lihi16 r11, 0x8
    ori16 r11, 0x60
    li16 r13, 0
gate:
    addi16 r13, 1
    unit12.store32 r10, r11
    unit12.load32 r11, r11
    unit12.result r12
    xor32 r12, r12, r10
    addi16 r12, 0 {{publish}}
    cbrnz14 gate
    memw.write.s0 0xd, r24, 0x60
    memw.read.s0 0x2, r24, 0x48
    lsl32 r2, r2, 16
    subi16 r1, 1 {{discard, publish}}
    cbrnz14 do_acquire
    memw.read.s0 0x3, r24, 0x4c
    lihi16 r11, 0x8
    ori16 r11, 0x70
    unit12.store32 r3, r11
    memw.read.s0 0x3, r24, 0x50
    ori16 r11, 0x74
    unit12.store32 r3, r11
    lihi16 r3, 0x200
    xfer14 issue {{encoding=b7}}
do_acquire:
    lihi16 r3, 0x100
issue:
    or32 r3, r3, r2
    lihi16 r11, 0x8
    ori16 r11, 0x64
    unit12.store32 r3, r11
    li16 r14, 0
busy:
    addi16 r14, 1
    unit12.load32 r11, r11
    unit12.result r12
    brbitset14 r12, 31, busy
    memw.write.s0 0xe, r24, 0x5c
    lihi16 r11, 0x8
    ori16 r11, 0x70
    unit12.load32 r11, r11
    unit12.result r12
    memw.write.s0 0xc, r24, 0x54
    ori16 r11, 0x74
    unit12.load32 r11, r11
    unit12.result r12
    memw.write.s0 0xc, r24, 0x58
    lihi16 r11, 0x8
    ori16 r11, 0x60
    li16 r12, 0
    unit12.store32 r12, r11
cmd_done:
    lihi16 r24, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r24, 0x64
    addi16 r1, 1
    memw.write.s0 0x1, r24, 0x64
    li16 r1, 0
    memw.write.s0 0x1, r24, 0x44
    xfer14 oh_entry {{encoding=b7}}
"""


def _r1_command(s, fman, n, bpid=0, address=0):
    s.wblock(fman.fm(MB + 0x08), [bpid, address >> 32, address & 0xFFFFFFFF], be=True)
    s.w32(fman.fm(MB + 0x04), n, be=True)
    done = s.poll32(fman.fm(MB + 0x04), 0xFFFFFFFF, 0, timeout_s=0.1, be=True, fatal=True)
    return done, s.rblock(fman.fm(MB + 0x14), 4, be=True)


def r1_window(board, lib):
    """The controllers' BMan command window: a release and acquires by an offline-port task,
    against pool counts read through BMan CCSR and a buffer released through the CPU portal."""
    runner, fman = lib.runner, lib.fman
    content = fman.BMAN + fman.B_POOL_CONTENT + 4 * BPID
    image = words_of(R1_IMAGE)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.bman_init(s)
    left = s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    fman.fman_reset(s)
    fman.iram_load(s, image)
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    alive = s.poll32(fman.fm(MB), 0xFFFFFFFF, 1, cmp="ge", timeout_s=0.1, be=True, fatal=True)
    out = {}
    _, out["release"] = _r1_command(s, fman, 1, BPID, BUFFERS + 0x5000)
    n1 = s.r32(content, be=True)
    _, out["acquire"] = _r1_command(s, fman, 2, BPID)
    n2 = s.r32(content, be=True)
    _, out["empty"] = _r1_command(s, fman, 2, BPID)
    s.bm_release(fman.BP_CE, fman.BP_CI, BPID, BUFFERS + 0x7000)
    _, out["from_portal"] = _r1_command(s, fman, 2, BPID)
    n3 = s.r32(content, be=True)
    tinfo = s.r32(fman.fm(MB + 0x28), be=True)
    done = s.r32(fman.fm(MB + 0x24), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "r1_window")
    v = {k: r.value for k, r in out.items()}
    named = {k: None if r is None else {"hi_status": r[0], "lo": r[1], "t_busy_reads": r[2], "gate_attempts": r[3]}
             for k, r in v.items()}
    hi = lambda a: a >> 32 & 0xFFFF
    runner.check("r1_window: pool counts", [n1.value, n2.value, n3.value] == [1, 0, 0], f"{[n1.value, n2.value, n3.value]}")
    runner.check("r1_window: acquire returns the released buffer, status 2",
                 v["acquire"] and v["acquire"][1] == (BUFFERS + 0x5000) & 0xFFFFFFFF
                 and v["acquire"][0] >> 24 & 3 == 2 and v["acquire"][0] & 0xFFFF == hi(BUFFERS), f"{v['acquire']}")
    runner.check("r1_window: empty pool, status 1", v["empty"] and v["empty"][0] >> 24 & 3 == 1, f"{v['empty']}")
    runner.check("r1_window: the controller acquires a portal release",
                 v["from_portal"] and v["from_portal"][1] == (BUFFERS + 0x7000) & 0xFFFFFFFF, f"{v['from_portal']}")
    return {"status": h["status_name"], "left_over": left.value, "alive": alive.value and alive.value["ok"],
            "results": named, "counts": [n1.value, n2.value, n3.value],
            # task.info bit 31 after wait.cont: 0 on a fresh SoC, 1 in a later run (board 2026-11-22)
            "oh_task_info": None if tinfo.value is None else tinfo.value & 0x7FFFFFFF, "x_oh_task_info": tinfo.value,
            "done": done.value}


# Request line 0 and its timer.  The offline-port task (NIA 1) counts its passes at DATA + 0x40,
# stores its task.info at DATA + 0x68, points FMFP_EXT1 line 0 at its own TNUM (task.info bits
# 6..0: ASSUMED to be the TNUM) and parks; a raise or a timer tick of line 0 wakes it again.
LINE_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 oh_entry {{encoding=b7}}
{BOOT}
oh_entry:
    lihi16 r24, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r24, 0x40
    addi16 r1, 1
    memw.write.s0 0x1, r24, 0x40
    task.info r2
    memw.write.s0 0x2, r24, 0x68
    lsl32 r2, r2, 25
    lsr32 r2, r2, 1
    lihi16 r11, 0xc
    ori16 r11, 0x3078
    unit12.store32 r2, r11
    park.cont oh_entry
"""
EXTC, EXT1, TIMER0 = 0xC3074, 0xC3078, 0xC3058
TIMER_K = 20                # a tick every 2^(32 - 20) = 4096 FMFP_TSP counts (6.83 us at 600 MHz)


def request_line(board, lib):
    """FMFP_EXTC raise (an edge that wakes the parked task once and latches), a raise of a
    latched line, clear and raise again; then line 0's timer over 1 ms."""
    runner, fman = lib.runner, lib.fman
    passes = fman.fm(DATA + 0x40)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(LINE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(EXTC), 0x00FF0000, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(passes, 0xFFFFFFFF, 1, cmp="ge", timeout_s=0.1, be=True, fatal=True)
    s.delay(0.001)
    n = {"enabled": s.r32(passes, be=True)}
    ext1 = s.r32(fman.fm(EXT1), be=True)
    info = s.r32(fman.fm(DATA + 0x68), be=True)
    s.w32(fman.fm(EXTC), 0x80000000, be=True)
    s.delay(0.001)
    n["raised"] = s.r32(passes, be=True)
    latched = s.r32(fman.fm(EXTC), be=True)
    s.w32(fman.fm(EXTC), 0x80000000, be=True)
    s.delay(0.001)
    n["raised_latched"] = s.r32(passes, be=True)
    s.w32(fman.fm(EXTC), 0x00800000, be=True)
    cleared = s.r32(fman.fm(EXTC), be=True)
    s.w32(fman.fm(EXTC), 0x80000000, be=True)
    s.delay(0.001)
    n["cleared_raised"] = s.r32(passes, be=True)
    s.w32(fman.fm(EXTC), 0x00800000, be=True)
    s.delay(0.001)
    before = s.r32(passes, be=True)
    s.w32(fman.fm(TIMER0), (0x80 | TIMER_K << 2) << 24, be=True)
    s.delay(0.001)
    s.w32(fman.fm(TIMER0), 0, be=True)
    after = s.r32(passes, be=True)
    timer = s.r32(fman.fm(TIMER0), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "request_line")
    v = {k: r.value for k, r in n.items()}
    base = v["enabled"]
    ticks = None if after.value is None or before.value is None else after.value - before.value
    want_600 = 600_000_000 // 1000 / (1 << (32 - TIMER_K))
    want_700 = 700_000_000 // 1000 / (1 << (32 - TIMER_K))
    runner.check("request_line: EXT1 line 0 holds what the task wrote",
                 ext1.value is not None and info.value is not None and ext1.value >> 24 == info.value & 0x7F,
                 f"EXT1 {ext1.value!r}, task.info {info.value!r}")
    runner.check("request_line: a raise wakes once and latches",
                 base is not None and v["raised"] == base + 1 and latched.value >> 24 == 0x80, f"{v}, EXTC {latched.value!r}")
    runner.check("request_line: a raise of a latched line does nothing", v["raised_latched"] == v["raised"], f"{v}")
    runner.check("request_line: cleared, a raise wakes again",
                 cleared.value is not None and cleared.value >> 24 == 0 and v["cleared_raised"] == v["raised"] + 1, f"{v}")
    runner.check("request_line: timer ticks over 1 ms",
                 ticks is not None and (abs(ticks - want_600) <= 2 or abs(ticks - want_700) <= 2),
                 f"{ticks!r}, {want_600:.1f} (600 MHz) or {want_700:.1f} (700 MHz) expected")
    return {"status": h["status_name"], "passes": v, "ext1": ext1.value, "task_info": info.value,
            "extc_latched": latched.value, "extc_cleared": cleared.value, "timer_reg": timer.value,
            "t_timer_wakes": ticks}


# A service TNUM built by an offline-port task (fman-extc.md §3, x4) and woken by a request line,
# then re-admitted by the port task with task.info.set_low8 + task.retrigger (z4).  DATA + 0x80:
#   +0x80 tnum.alloc result T  +0x84 the builder's task.info  +0x88 its task.info after set_low8 T
#   +0x8c after set_low8 back  +0x90 service runs  +0x94 the service's task.info  +0x98 kicks
#   +0x9c builder passes
# The builder maps line 0 to T and line 1 to itself (FMFP_EXT1), parks at `kick`; a wake there
# re-admits T and parks again.
SVC = DATA + 0x80
SERVICE_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 oh_entry {{encoding=b7}}
{BOOT}
oh_entry:
    lihi16 r24, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r24, 0x9c
    addi16 r1, 1
    memw.write.s0 0x1, r24, 0x9c
    tnum.alloc r2
    memw.write.s0 0x2, r24, 0x80
    brbitclr14 r2, 31, no_tnum
    task.info r5
    memw.write.s0 0x5, r24, 0x84
    task.info.set_low8 r2, r2
    task.info r6
    memw.write.s0 0x6, r24, 0x88
    task.set_cont svc
    task.info.set_low8 r5, r5
    task.info r6
    memw.write.s0 0x6, r24, 0x8c
    lsl32 r7, r2, 24
    lsl32 r8, r5, 25
    lsr32 r8, r8, 9
    or32 r7, r7, r8
    lihi16 r11, 0xc
    ori16 r11, 0x3078
    unit12.store32 r7, r11
    park.cont kick
no_tnum:
    park.cont no_tnum
kick:
    lihi16 r24, 0x{DATA >> 16:x}
    memw.read.s0 0x2, r24, 0x80
    task.info r5
    task.info.set_low8 r2, r2
    task.retrigger
    task.info.set_low8 r5, r5
    memw.read.s0 0x1, r24, 0x98
    addi16 r1, 1
    memw.write.s0 0x1, r24, 0x98
    park.cont kick
svc:
    lihi16 r24, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r24, 0x90
    addi16 r1, 1
    memw.write.s0 0x1, r24, 0x90
    task.info r2
    memw.write.s0 0x2, r24, 0x94
    park.cont svc
"""


def service_task(board, lib):
    """A service TNUM built with tnum.alloc + task.info.set_low8 + task.set_cont, woken by a
    request line; then re-admitted by its builder with set_low8 + task.retrigger."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(SERVICE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(EXTC), 0x00FF0000, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(SVC + 0x1C), 0xFFFFFFFF, 1, cmp="ge", timeout_s=0.1, be=True, fatal=True)
    s.delay(0.001)
    built = s.rblock(fman.fm(SVC), 8, be=True)
    ext1 = s.r32(fman.fm(EXT1), be=True)
    s.w32(fman.fm(EXTC), 0x00800000, be=True)
    s.w32(fman.fm(EXTC), 0x80000000, be=True)
    s.poll32(fman.fm(SVC + 0x10), 0xFFFFFFFF, 1, cmp="ge", timeout_s=0.01, be=True)
    s.delay(0.001)
    woken = s.rblock(fman.fm(SVC), 8, be=True)
    s.w32(fman.fm(EXTC), 0x00400000, be=True)
    s.w32(fman.fm(EXTC), 0x40000000, be=True)
    s.poll32(fman.fm(SVC + 0x18), 0xFFFFFFFF, 1, cmp="ge", timeout_s=0.01, be=True)
    s.delay(0.001)
    kicked = s.rblock(fman.fm(SVC), 8, be=True)
    s.w32(fman.fm(EXTC), 0x00FF0000, be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "service_task")
    b, w, k = (r.value or [None] * 8 for r in (built, woken, kicked))
    t = None if b[0] is None else b[0] & 0x7F
    own = b[1]
    ok = t is not None and own is not None and b[0] >> 31 == 1
    runner.check("service_task: tnum.alloc gave a TNUM", ok, f"{b[0]!r}")
    runner.check("service_task: set_low8 replaces task.info's low byte, set_low8 back restores it",
                 ok and b[2] == (own & ~0xFF) | t and b[3] == own, f"{b}")
    runner.check("service_task: EXT1 holds T and the builder", ok and ext1.value == (t << 24 | (own & 0x7F) << 16),
                 f"{ext1.value!r}")
    runner.check("service_task: built, not run", b[4] == 0 and b[6] == 0, f"{b}")
    svc_info = w[5]
    runner.check("service_task: a raise of line 0 runs T once, as T",
                 ok and w[4] == 1 and svc_info is not None and svc_info >> 16 & 0xFF == t and svc_info & 0xFF == t, f"{w}")
    runner.check("service_task: the builder's set_low8 T + task.retrigger runs T again", k[4] == 2 and k[6] == 1, f"{k}")
    return {"status": h["status_name"], "alloc_valid": None if b[0] is None else b[0] >> 31,
            "builder_context": None if own is None else own & 0xFF00FF00,
            "builder_tnum_fields_equal": None if own is None else own >> 16 & 0xFF == own & 0xFF,
            "info_with_t_is_merge": ok and b[2] == (own & ~0xFF) | t, "info_back_is_own": ok and b[3] == own,
            "ext1_is_t_and_builder": ok and ext1.value == (t << 24 | (own & 0x7F) << 16),
            # bits 15..8 of the service task's task.info: 0x00 on a fresh SoC, 0x10 after Rx port 0x10 runs had
            # used the TNUM (board 2026-11-22; an FMan reset keeps it)
            "service_context": None if svc_info is None else svc_info & 0xFF000000, "x_service_info": svc_info,
            "service_tnum_fields": None if svc_info is None or t is None else [svc_info >> 16 & 0xFF == t, svc_info & 0xFF == t],
            "counts": {"built": [b[4], b[6], b[7]], "woken": [w[4], w[6], w[7]], "kicked": [k[4], k[6], k[7]]}}


# Unit operations with board equations, run once by an offline-port task (NIA 1) that then parks.
# DATA + 0xa0: +0xa0/+0xa4 test32 r2 with r2 = 0 / 5 (1 = Z set, 2 = clear)  +0xa8 li32 r1
#   +0xac andni8 result  +0xb0 its Z  +0xb4 task.order.read after mode 6  +0xb8/+0xbc after
#   task.order.set 1 / 0  +0xc0 frame.icad_a2_ops.read  +0xc4 after a set of 0x5b  +0xc8 after
#   restoring  +0xcc task.info  +0xd0 after set_low14 0x1234  +0xd4 after restoring  +0xd8 done
UNIT_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 oh_entry {{encoding=b7}}
{BOOT}
oh_entry:
    lihi16 r24, 0x{DATA >> 16:x}
    li16 r2, 0
    li16 r5, 1
    or32 r2, r31, r2 {{publish}}
    cbrz14 z1
    li16 r5, 2
z1:
    memw.write.s0 0x5, r24, 0xa0
    li16 r2, 5
    li16 r5, 1
    or32 r2, r31, r2 {{publish}}
    cbrz14 z2
    li16 r5, 2
z2:
    memw.write.s0 0x5, r24, 0xa4
    bset32 r1, r31, 0x16
    memw.write.s0 0x1, r24, 0xa8
    lihi16 r6, 0x8000
    ori16 r6, 0x0aff
    li16 r5, 1
    andnlane8 r7, r6, 3, 0xff {{publish}}
    cbrz14 z3
    li16 r5, 2
z3:
    memw.write.s0 0x7, r24, 0xac
    memw.write.s0 0x5, r24, 0xb0
    task.order.mode 0x6
    task.order.read r8
    memw.write.s0 0x8, r24, 0xb4
    li16 r4, 1
    task.order.set r4 {{encoding=op31, raw20_16=0}}
    task.order.read r8
    memw.write.s0 0x8, r24, 0xb8
    li16 r4, 0
    task.order.set r4 {{encoding=op31, raw20_16=0}}
    task.order.read r8
    memw.write.s0 0x8, r24, 0xbc
    frame.icad_a2_ops.read r11
    memw.write.s0 0xb, r24, 0xc0
    li16 r12, 0x5b
    frame.icad_a2_ops.set r12, r12
    frame.icad_a2_ops.read r13
    memw.write.s0 0xd, r24, 0xc4
    frame.icad_a2_ops.set r11, r11
    frame.icad_a2_ops.read r13
    memw.write.s0 0xd, r24, 0xc8
    task.info r2
    memw.write.s0 0x2, r24, 0xcc
    li16 r3, 0x1234
    task.info.set_context.alt r3, r3
    task.info r4
    memw.write.s0 0x4, r24, 0xd0
    task.info.set_context.alt r2, r2
    task.info r4
    memw.write.s0 0x4, r24, 0xd4
    li16 r1, 1
    memw.write.s0 0x1, r24, 0xd8
oh_park:
    park.cont oh_park
"""


def unit_ops(board, lib):
    """Exact test32 r2 and li32 r1 words, andni8, task.order.mode/set/read, frame.icad_a2_ops
    read/set/read/restore and task.info.set_context.alt, on an offline-port task."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(UNIT_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0xD8), 0xFFFFFFFF, 1, timeout_s=0.1, be=True, fatal=True)
    out = s.rblock(fman.fm(DATA + 0xA0), 14, be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "unit_ops")
    v = out.value or [None] * 14
    names = ("test32_zero", "test32_five", "li32", "andni8", "andni8_z", "order_mode6", "order_set1", "order_set0",
             "a2_initial", "a2_set_5b", "a2_restored", "info", "info_low14", "info_restored")
    r = dict(zip(names, v))
    info = r["info"]
    runner.check("unit_ops: test32 r2 sets Z for 0, clears it for 5", (r["test32_zero"], r["test32_five"]) == (1, 2), f"{r}")
    runner.check("unit_ops: li32 r1", r["li32"] == 0x00400000, f"{r['li32']!r}")
    runner.check("unit_ops: andni8 clears the low byte, Z clear", (r["andni8"], r["andni8_z"]) == (0x80000A00, 2), f"{r}")
    runner.check("unit_ops: task.order.read after mode 6, set 1, set 0",
                 (r["order_mode6"], r["order_set1"], r["order_set0"]) == (2, 1, 0), f"{r}")
    runner.check("unit_ops: frame.icad_a2_ops set keeps source & 0xfe and raises bit 31 (board), restore",
                 r["a2_set_5b"] == 0x8000005A and r["a2_restored"] == 0x80000000 | (r["a2_initial"] or 0) & 0xFE, f"{r}")
    runner.check("unit_ops: task.info.set_context.alt replaces bits 15,13..0, restore",
                 info is not None and r["info_low14"] == (info & ~0x3FFF) | 0x1234 and r["info_restored"] == info, f"{r}")
    if info is not None:                # the TNUM may differ between runs: record the rest
        r.update(info_context=info & 0xFF00FF00, info_tnum_fields_equal=info >> 16 & 0xFF == info & 0xFF,
                 info_low14=None if r["info_low14"] is None else r["info_low14"] ^ info,
                 info_restored=None if r["info_restored"] is None else r["info_restored"] ^ info)
    del r["info"]
    return {"status": h["status_name"], **r}


# Checksum copy between MURAM areas by an offline-port task, with ordinary registers holding MURAM
# byte addresses (the emulator's assumption for a coordinate outside r26/r28/r29).  Source pattern at
# DATA + 0x200 (32 bytes, host-written); results at DATA + 0xe0: +0xe0/+0xe4 mode-24 sum/CRC (range
# 15, to DATA + 0x300)  +0xe8/+0xec mode 56 selector 3 (DATA + 0x210 -> DATA + 0x340)  +0xf0/+0xf4
# descending range 7 (end DATA + 0x21f -> end DATA + 0x38f)  +0xf8/+0xfc mode 0 range 15 (no copy)
# +0x100 done.
CSUM_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 oh_entry {{encoding=b7}}
{BOOT}
oh_entry:
    lihi16 r24, 0x{DATA >> 16:x}
    lihi16 r3, 0x{DATA >> 16:x}
    ori16 r3, 0x200
    lihi16 r1, 0x{DATA >> 16:x}
    ori16 r1, 0x300
    li16 r2, 15
    csum.init
    crc16.init
    unit.arg1 r1, r1
    csum.setup
    csumcopy.accum r2, r3, 0x0
    csum.result r5
    crc16.result r6
    memw.write.s0 0x5, r24, 0xe0
    memw.write.s0 0x6, r24, 0xe4
    ori16 r1, 0x340
    csum.init
    crc16.init
    unit.arg1 r1, r1
    csum.setup
    csumcopy.accum.fixed 0x3, r3, 0x10
    csum.result r5
    crc16.result r6
    memw.write.s0 0x5, r24, 0xe8
    memw.write.s0 0x6, r24, 0xec
    lihi16 r1, 0x{DATA >> 16:x}
    ori16 r1, 0x38f
    li16 r2, 7
    csum.init
    crc16.init
    unit.arg1 r1, r1
    csum.setup {{descending}}
    csumcopy.accum r2, r3, 0x1f
    csum.result r5
    crc16.result r6
    memw.write.s0 0x5, r24, 0xf0
    memw.write.s0 0x6, r24, 0xf4
    li16 r2, 15
    csum.init
    crc16.init
    csum.setup
    csum.accum r2, r3, 0x0
    csum.result r5
    crc16.result r6
    memw.write.s0 0x5, r24, 0xf8
    memw.write.s0 0x6, r24, 0xfc
    li16 r1, 1
    memw.write.s0 0x1, r24, 0x100
oh_park:
    park.cont oh_park
"""
CSUM_SOURCE = bytes((0x3C + 7 * n) & 0xFF for n in range(32))


def _sum16(data):
    total = sum(int.from_bytes(data[n:n + 2], "big") for n in range(0, len(data), 2))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return total


def _crc16(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc


def checksum_copy(board, lib):
    """unit.arg1 + csumcopy.accum (ascending and descending), csumcopy.accum.fixed and csum.accum
    between MURAM areas addressed by ordinary registers."""
    runner, fman = lib.runner, lib.fman
    words = [int.from_bytes(CSUM_SOURCE[n:n + 4], "big") for n in range(0, 32, 4)]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CSUM_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.wblock(fman.fm(DATA + 0x200), words, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x100), 0xFFFFFFFF, 1, timeout_s=0.1, be=True, fatal=True)
    sums = s.rblock(fman.fm(DATA + 0xE0), 8, be=True)
    copies = {"ascending": s.rblock(fman.fm(DATA + 0x300), 5, be=True),
              "fixed": s.rblock(fman.fm(DATA + 0x340), 3, be=True),
              "descending": s.rblock(fman.fm(DATA + 0x384), 4, be=True)}
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "checksum_copy")
    src = CSUM_SOURCE
    raw = {k: b"".join(w.to_bytes(4, "big") for w in r.value or []) for k, r in copies.items()}
    v = sums.value or [None] * 8
    walk = src[0x1F:0x17:-1]
    runner.check("checksum_copy: mode 24 sums", v[0:2] == [_sum16(src[:16]), _crc16(src[:16])], f"{v}")
    runner.check("checksum_copy: mode 24 copies 16 bytes, nothing after", raw["ascending"] == src[:16] + bytes(4),
                 raw["ascending"].hex())
    runner.check("checksum_copy: fixed selector 3 sums and 8-byte copy",
                 v[2:4] == [_sum16(src[0x10:0x18]), _crc16(src[0x10:0x18])] and raw["fixed"] == src[0x10:0x18] + bytes(4),
                 f"{v[2:4]} {raw['fixed'].hex()}")
    runner.check("checksum_copy: descending copy dst[-k] = src[-k], nothing around it",
                 raw["descending"] == bytes(4) + src[0x18:0x20] + bytes(4), raw["descending"].hex())
    runner.check("checksum_copy: descending sums in walk order", v[4:6] == [_sum16(walk), _crc16(walk)], f"{v[4:6]}")
    runner.check("checksum_copy: mode 0 sums equal mode 24's", v[6:8] == v[0:2], f"{v}")
    return {"status": h["status_name"], "sums": v, "copies": {k: b.hex() for k, b in raw.items()}}


# Match unit: matching tables written by the host at DATA + 0x400 (MATCH_TABLES), an offline-port
# task runs eleven cases.  Each loads r0 = 0x5a5a, runs match.set_adbase + a lookup, keeps r0 in
# r10, takes a 2e5f transfer and records r10, r0 at its target and keycmp.status at DATA + 0x110 +
# 12 * case.  Then unit4.f17 (DATA + 0x1a0: read before any submit, after submit 3, after submit 2)
# and framewin.fb into an ordinary register (DATA + 0x1b0: selectors 0..3 on 0x12345678 with source
# 0x0004080c); DATA + 0x1f0 = 1.  The last case looks up without a set_adbase after the previous
# publication used the base up; DATA + 0x1f4 = 1 once it has finished (the board may stall there).
MT8, MT6, MT1, MT4, MTLM, KEYS = (DATA + 0x400, DATA + 0x440, DATA + 0x480, DATA + 0x490, DATA + 0x4B0,
                                  DATA + 0x4D0)
ADBASE = DATA + 0x500
MATCH_TABLES = {
    MT8: bytes.fromhex("5ad7102132435465 5ad7102132445466 5ad7102132455467 5ad7102132465468"),
    MT6: bytes.fromhex("0102030405a0eeee 0102030405a1eeee 0102030405a2eeee 0102030405a3eeee"),
    MT1: bytes.fromhex("11452233"),
    MT4: bytes.fromhex("0a000001 c0a80101 0a000002 0a0000ff"),
    MTLM: bytes.fromhex("c0a80000 ffff0000 0a000000 ff000000"),
    KEYS: bytes(range(0x80, 0x88)) + bytes(8) + bytes(range(0x80, 0x88)) + bytes(8) + bytes(range(0x80, 0x87)) + b"\x86",
}
MATCH_CASES = ("match8_entry2", "mismatch8", "match6", "match1_r4", "gmask", "gmask_used_up", "local_mask",
               "keycmp_equal", "keycmp_last_byte", "plain_2e5f", "no_set_adbase")


def _const(r, value):
    return f"    lihi16 r{r}, 0x{value >> 16:04x}\n    ori16 r{r}, 0x{value & 0xFFFF:04x}\n"


# The 1-byte r4 lookup form masks its key with r5's top byte (match_r4_mask); a task starts with undefined
# registers, so images with r4-form cases clear r5 at entry (li16 r5, 0x0) and the cases carry it on (board: the records before
# 2026-11-22 are consistent with r5's top byte 0 at entry).


def _match_case(n, body):
    return f"""    li16 r0, 0x5a5a
{body}    or32 r10, r31, r0
    xfer14.2e5f.comp published{n}
    fill.ff
published{n}:
    or32 r12, r31, r0
    keycmp.status r13
    memw.write.s0 0xa, r23, {0x110 + 12 * n:#x}
    memw.write.s0 0xc, r23, {0x114 + 12 * n:#x}
    memw.write.s0 0xd, r23, {0x118 + 12 * n:#x}
"""


def _ccmatch(shape, source, table):
    return _const(25, table) + _const(24, 0x40000000 | ADBASE) + \
        f"    match.set_adbase r24, r24\n    ccmatch.lookup {shape:#x}, {source:#x}\n"


_KEYCMP = _const(16, 7 << 24 | KEYS) + "    match.set_adbase r2, r2\n    keycmp.run r16, r18\n"
MATCH_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 oh_entry {{encoding=b7}}
{BOOT}
oh_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r5, 0x0
""" + _match_case(0, _const(8, 0x5AD71021) + _const(9, 0x32455467) + _ccmatch(0x2E, 8, 4 << 24 | MT8)) + \
    _match_case(1, _const(8, 0x5AD71021) + _const(9, 0x32455567) + _ccmatch(0x2E, 8, 4 << 24 | MT8)) + \
    _match_case(2, _const(8, 0x01020304) + _const(9, 0x05A21122) + _ccmatch(0x2A, 8, 4 << 24 | MT6)) + \
    _match_case(3, _const(4, 0x45123456) + _ccmatch(0x30, 4, 4 << 24 | MT1)) + \
    _match_case(4, _const(6, 0xFFFF0000) + "    match.set_gmask r6, r6\n" + _const(8, 0xC0A8FFFF) +
                _ccmatch(0x26, 8, 4 << 24 | MT4)) + \
    _match_case(5, _const(8, 0xC0A8FFFF) + _ccmatch(0x26, 8, 4 << 24 | MT4)) + \
    _match_case(6, _const(8, 0x0A123456) + _ccmatch(0x26, 8, 2 << 24 | 0x800000 | MTLM)) + \
    _match_case(7, "    li16 r2, 0\n" + _const(18, 1 << 24 | KEYS + 0x10) + _KEYCMP) + \
    _match_case(8, "    li16 r2, 0xe420\n" + _const(18, 1 << 24 | KEYS + 0x20) + _KEYCMP) + \
    _match_case(9, "    li16 r0, 0x77\n") + f"""
    unit4.f17.read32 r1
    memw.write.s0 0x1, r23, 0x1a0
    li16 r5, 3
    unit4.f17.submit1 r5, r5
    unit4.f17.read32 r1
    memw.write.s0 0x1, r23, 0x1a4
    li16 r5, 2
    unit4.f17.submit1 r5, r5
    unit4.f17.read32 r1
    memw.write.s0 0x1, r23, 0x1a8
""" + _const(20, 0x0004080C) + "".join(
        _const(11, 0x12345678) + f"    bfins32 r11, r20, {sel * 8:#x}, 24, 0\n    memw.write.s0 0xb, r23, {0x1b0 + 4 * sel:#x}\n"
        for sel in range(4)) + """    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
""" + _match_case(10, _const(16, 7 << 24 | KEYS) + _const(18, 1 << 24 | KEYS + 0x20) + "    keycmp.run r16, r18\n") + """    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f4
oh_park:
    park.cont oh_park
"""


def classifier_match(board, lib):
    """match.set_adbase / set_gmask, ccmatch.lookup on 8/6/1/4-byte keys (GMASK, local masks) and
    keycmp.run/status against host-written MURAM tables; r0 before and after the 2e5f transfer;
    unit4.f17 submit/read; framewin.fb on an ordinary register."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(MATCH_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    for address, data in MATCH_TABLES.items():
        s.wblock(fman.fm(address), [int.from_bytes(data[n:n + 4], "big") for n in range(0, len(data), 4)], be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.1, be=True, fatal=True)
    last = s.poll32(fman.fm(DATA + 0x1F4), 0xFFFFFFFF, 1, timeout_s=0.1, be=True)
    out = s.rblock(fman.fm(DATA + 0x110), 3 * len(MATCH_CASES), be=True)
    extra = s.rblock(fman.fm(DATA + 0x1A0), 8, be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "classifier_match")
    v = out.value or [None] * (3 * len(MATCH_CASES))
    r = {name: {"r0_before": v[3 * n], "r0_after": v[3 * n + 1], "status": v[3 * n + 2]}
         for n, name in enumerate(MATCH_CASES)}
    sel = lambda name: (r[name]["r0_after"], r[name]["status"])
    show = lambda *names: str({name: r[name] for name in names})
    runner.check("classifier_match: r0 unchanged until the 2e5f transfer",
                 all(r[name]["r0_before"] == 0x5A5A for name in MATCH_CASES[:9]), show(*MATCH_CASES[:9]))
    runner.check("classifier_match: 8-byte key selects entry 2, a mismatch entry 4 (base + 16 * entry)",
                 (sel("match8_entry2"), sel("mismatch8")) == ((ADBASE + 0x20, 2), (ADBASE + 0x40, 4)),
                 show("match8_entry2", "mismatch8"))
    runner.check("classifier_match: 6-byte key ignores the entries' last two bytes", sel("match6") == (ADBASE + 0x20, 2),
                 f"{r['match6']}")
    runner.check("classifier_match: 1-byte r4 form in a task without a frame selects entry 0 (board; see match_one_byte)",
                 sel("match1_r4") == (ADBASE, 0), f"{r['match1_r4']}")
    runner.check("classifier_match: GMASK 0xffff0000 masks the low half; the next lookup is unmasked (ASSUMED)",
                 (sel("gmask"), sel("gmask_used_up")) == ((ADBASE + 0x10, 1), (ADBASE + 0x40, 4)),
                 show("gmask", "gmask_used_up"))
    runner.check("classifier_match: local masks (LM)", sel("local_mask") == (ADBASE + 0x10, 1), f"{r['local_mask']}")
    runner.check("classifier_match: keycmp equal 0 / last byte differs 0xe430, status 1",
                 (sel("keycmp_equal"), sel("keycmp_last_byte")) == ((0, 0), (0xE430, 1)),
                 show("keycmp_equal", "keycmp_last_byte"))
    runner.check("classifier_match: a 2e5f transfer with no new lookup republishes the last result (board)",
                 sel("plain_2e5f") == (0xE430, 1), f"{r['plain_2e5f']}")
    runner.check("classifier_match: a lookup without set_adbase uses the earlier base (board)",
                 last.value is not None and last.value["ok"] and sel("no_set_adbase") == (0xE430, 1), f"{r['no_set_adbase']}")
    e = extra.value or [None] * 8
    runner.check("classifier_match: unit4.f17 submit 3 / 2 reads 0x80000001 / 0x80000000", e[1:3] == [0x80000001, 0x80000000],
                 f"{e}")
    runner.check("classifier_match: framewin.fb selectors 0..3 replace the low byte with 0x0c/0x00/0x04/0x08",
                 e[4:8] == [0x1234560C, 0x12345600, 0x12345604, 0x12345608], f"{e}")
    return {"status": h["status_name"], "cases": r, "last_case_finished": bool(last.value and last.value["ok"]),
            "f17_fresh": e[0], "f17": e[1:3], "framewin": e[4:8]}


# One-byte keys against MT1 (entries 11 45 22 33): which byte of the source register is the key and how
# GMASK applies to it.  classifier_match's match1_r4 (r4 = 0x45123456, after 8- and 6-byte lookups) selected
# entry 0 on the board (2026-11-22), where the top byte 0x45 is entry 1.  Cases: (name, setup, register, value).
ONE_BYTE_CASES = (
    ("fresh_r4_45", "", 4, 0x45123456),
    ("gmask_ones_r4_45", "ones", 4, 0x45123456),
    ("r4_11", "", 4, 0x11000000),
    ("r4_22", "", 4, 0x22ABCDEF),
    ("r4_99", "", 4, 0x99000000),
    ("r4_low_45", "", 4, 0x12345645),
    ("r8_45", "", 8, 0x45123456),
    ("gmask_0_r4_45", 0, 4, 0x45123456),
    ("gmask_ff_r4_45", 0xFF, 4, 0x45123456),
    ("gmask_ff000000_r4_45", 0xFF000000, 4, 0x45123456),
    ("after6_r4_45", "after6", 4, 0x45123456),
)


def _one_byte_body(setup, register, value):
    body = ""
    if setup == "ones":
        setup = 0xFFFFFFFF
    if setup == "after6":                               # classifier_match's case 2, then the 1-byte lookup
        body += _const(8, 0x01020304) + _const(9, 0x05A21122) + _ccmatch(0x2A, 8, 4 << 24 | MT6)
    elif setup != "":
        body += _const(6, setup) + "    match.set_gmask r6, r6\n"
    shape = (0x3E + 2 - 4 * register) % 64
    return body + _const(register, value) + _ccmatch(shape, register, 4 << 24 | MT1)


ONE_BYTE_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 oh_entry {{encoding=b7}}
{BOOT}
oh_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r5, 0x0
""" + "".join(_match_case(n, _one_byte_body(*case[1:])) for n, case in enumerate(ONE_BYTE_CASES)) + """    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
oh_park:
    park.cont oh_park
"""


def match_one_byte(board, lib):
    """ccmatch.lookup with 1-byte keys: source byte, register form and GMASK (see ONE_BYTE_CASES); the
    record is (r0 after the 2e5f transfer - ADBASE) / 16 = the selected entry, and keycmp.status."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(ONE_BYTE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    for address in (MT1, MT6):
        data = MATCH_TABLES[address]
        s.wblock(fman.fm(address), [int.from_bytes(data[n:n + 4], "big") for n in range(0, len(data), 4)], be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    done = s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.1, be=True)
    out = s.rblock(fman.fm(DATA + 0x110), 3 * len(ONE_BYTE_CASES), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "match_one_byte")
    v = out.value or [None] * (3 * len(ONE_BYTE_CASES))
    entry = lambda r0: None if r0 is None else (r0 - ADBASE) / 16 if (r0 - ADBASE) % 16 else (r0 - ADBASE) // 16
    r = {case[0]: {"entry": entry(v[3 * n + 1]), "status": v[3 * n + 2]} for n, case in enumerate(ONE_BYTE_CASES)}
    runner.check("match_one_byte: every case finished", bool(done.value and done.value["ok"]), f"{done.value!r}")
    r4_cases = [k for k, *_ in ONE_BYTE_CASES if k != "r8_45"]
    runner.check("match_one_byte: the r4 form (shape 0x30) selects entry 0 for every key and GMASK without a frame "
                 "(board 2026-11-22)", all(r[k] == {"entry": 0, "status": 0} for k in r4_cases), str(r))
    runner.check("match_one_byte: the r8 form (shape 0x20) takes r8's top byte: 0x45 selects entry 1",
                 r["r8_45"] == {"entry": 1, "status": 1}, str(r["r8_45"]))
    return {"status": h["status_name"], "cases": r}

# Hard parser on MAC9 (lab "lan"): the rig of the firmware tree's N7 probe (n_probe.py rx_rig: register
# values only), with an image written here.  Rx port 0x10 in normal mode: FMBM_RFNE = parser 0x440000, then
# FMBM_RFPNE = controller action 1, which records the frame and releases it (0x5000c0).  Record n (arrival
# order, counter at DATA + 0x100) at PR_RECORDS + 0x80 * n: IC 0x00..0x3f, frame.base, the four words at the
# frame window (r28, word aligned).
RX_PARSE, MAC9, PR_POOL_BASE, PR_RECORDS, PR_MAX = 0x10, 0xF0000, 0x9_1000_0000, DATA + 0x400, 48
PR_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_parsed {{encoding=b7}}
    xfer14 rx_parsed {{encoding=b7}}
{BOOT}
rx_parsed:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r23, 0x100
    memw.read.s0 0x2, r23, 0x100
    addi16 r1, 0x1
    memw.write.s0 0x1, r23, 0x100
    lsl32 r2, r2, 7
""" + _const(24, PR_RECORDS) + "    add32 r2, r2, r24\n" + "".join(
    f"    memw.read.s0 0x4, r26, {4 * n:#x}\n    memw.write.s0 0x4, r2, {4 * n:#x}\n" for n in range(16)) + """    frame.base r4
    memw.write.s0 0x4, r2, 0x40
""" + "".join(f"    memw.read.s0 0x4, r28, {4 * n:#x}\n    memw.write.s0 0x4, r2, {0x44 + 4 * n:#x}\n" for n in range(4)) + """    lihi16 r5, 0x50
    ori16 r5, 0xc0
    task.boundary preserve, r5
"""


def _pr_csum(data):
    return ~_sum16(data + bytes(len(data) & 1)) & 0xFFFF


def _pr_eth(etype, payload, dst=bytes.fromhex("024d540002f0"), tags=(), pad_to=0):
    head = dst + bytes.fromhex("024d540002f1")
    for tpid, tci in tags:
        head += tpid.to_bytes(2, "big") + tci.to_bytes(2, "big")
    frame = head + etype.to_bytes(2, "big") + payload
    return frame + bytes((0xA5 + k) & 0xFF for k in range(max(0, pad_to - len(frame))))   # nonzero padding


PR_A, PR_B = bytes([10, 0, 0, 1]), bytes([10, 0, 0, 2])
PR_A6, PR_B6 = bytes.fromhex("20010db8000000000000000000000001"), bytes.fromhex("20010db8000000000000000000000002")


def _pr_ipv4(proto, payload, ident, dst=PR_B, opts=b"", bad=False, frag=0):
    ihl = 5 + len(opts) // 4
    head = bytearray((0x40 | ihl, 0) + tuple((4 * ihl + len(payload)).to_bytes(2, "big")) + tuple(ident.to_bytes(2, "big"))
                     + tuple(frag.to_bytes(2, "big")) + (64, proto, 0, 0)) + PR_A + dst + opts
    head[10:12] = (_pr_csum(bytes(head)) ^ (0x5A5A if bad else 0)).to_bytes(2, "big")
    return bytes(head) + payload


def _pr_ipv6(nh, payload, first_nh=None):
    return (0x60000000).to_bytes(4, "big") + len(payload).to_bytes(2, "big") + bytes([first_nh if first_nh is not None
                                                                                       else nh, 64]) + PR_A6 + PR_B6 + payload


def _pr_l4(proto, segment, at, src, dst, v6, mode="good", length=None):
    segment = bytearray(segment)
    n = len(segment) if length is None else length
    pseudo = src + dst + ((n.to_bytes(4, "big") + bytes([0, 0, 0, proto])) if v6 else bytes([0, proto]) + n.to_bytes(2, "big"))
    value = 0 if mode == "zero" else _pr_csum(pseudo + bytes(segment))
    if mode == "bad":
        value ^= 0x5A5A
    if value == 0 and mode != "zero" and proto == 17:
        value = 0xFFFF
    segment[at:at + 2] = value.to_bytes(2, "big")
    return bytes(segment)


def _pr_udp(n, data, src=PR_A, dst=PR_B, v6=False, mode="good", claim=None):
    length = 8 + len(data) if claim is None else claim
    head = (1000 + n).to_bytes(2, "big") + (2000 + n).to_bytes(2, "big") + length.to_bytes(2, "big") + bytes(2)
    return _pr_l4(17, head + data, 6, src, dst, v6, mode, length=None if claim is None else claim)


def _pr_tcp(n, data, src=PR_A, dst=PR_B, v6=False, flags=0x18, opts=b""):
    head = ((1000 + n).to_bytes(2, "big") + (2000 + n).to_bytes(2, "big") + (1).to_bytes(4, "big") + bytes(4)
            + bytes([(5 + len(opts) // 4) << 4, flags]) + (0x1000).to_bytes(2, "big") + bytes(4) + opts)
    return _pr_l4(6, head + data, 16, src, dst, v6)


def parser_frames():
    """The lab frame set: (name, frame without FCS).  Every payload starts with b"PR" + index (records are matched
    to frames by the bytes at the frame window)."""
    def body(n, size=18):
        return b"PR" + bytes([n]) + bytes((n * 7 + k) & 0xFF for k in range(size - 3))
    hop = bytes([6, 0, 1, 4, 0, 0, 0, 0])
    return [
        ("ipv4-udp", _pr_eth(0x0800, _pr_ipv4(17, _pr_udp(0, body(0)), 0x5000))),
        ("ipv4-udp-csum0", _pr_eth(0x0800, _pr_ipv4(17, _pr_udp(1, body(1, 20), mode="zero"), 0x5001))),
        ("ipv4-udp-badl4", _pr_eth(0x0800, _pr_ipv4(17, _pr_udp(2, body(2, 22), mode="bad"), 0x5002))),
        ("vlan-ipv4-tcp", _pr_eth(0x0800, _pr_ipv4(6, _pr_tcp(3, body(3, 24)), 0x5003), tags=((0x8100, 100),))),
        ("qinq-ipv4-udp", _pr_eth(0x0800, _pr_ipv4(17, _pr_udp(4, body(4, 26)), 0x5004), tags=((0x88A8, 200), (0x8100, 100)))),
        ("ipv4opt-udp", _pr_eth(0x0800, _pr_ipv4(17, _pr_udp(5, body(5, 28)), 0x5005, opts=bytes([1, 1, 1, 0])))),
        ("ipv6-udp", _pr_eth(0x86DD, _pr_ipv6(17, _pr_udp(6, body(6, 30), PR_A6, PR_B6, v6=True)))),
        ("ipv6-udp-csum0", _pr_eth(0x86DD, _pr_ipv6(17, _pr_udp(7, body(7, 32), PR_A6, PR_B6, v6=True, mode="zero")))),
        ("ipv6-hop-tcp", _pr_eth(0x86DD, _pr_ipv6(0, hop + _pr_tcp(8, body(8, 34), PR_A6, PR_B6, v6=True)))),
        ("ipv4-badcsum", _pr_eth(0x0800, _pr_ipv4(17, _pr_udp(9, body(9, 36)), 0x5009, bad=True))),
        ("ipv4-frag-udp", _pr_eth(0x0800, _pr_ipv4(17, _pr_udp(10, body(10, 38), claim=8 + 38 + 200), 0x500A,
                                                     frag=0x2000))),
        ("ipv4-udp-padded", _pr_eth(0x0800, _pr_ipv4(17, _pr_udp(11, body(11, 4)), 0x500B), pad_to=64)),
        ("ipv4-udp-pad60-badl4", _pr_eth(0x0800, _pr_ipv4(17, _pr_udp(12, body(12, 6), mode="bad"), 0x500C), pad_to=60)),
        ("ipv4-udp-pad60-good", _pr_eth(0x0800, _pr_ipv4(17, _pr_udp(17, body(17, 8)), 0x5011), pad_to=60)),
        ("arp", _pr_eth(0x0806, bytes.fromhex("0001080006040001 024d540002f1") + PR_A + bytes(6) + PR_B,
                        dst=b"\xff" * 6, pad_to=62)),
        ("ipv4-mcast-udp", _pr_eth(0x0800, _pr_ipv4(17, _pr_udp(14, body(14, 40), dst=bytes([224, 0, 0, 251])), 0x500E,
                                                      dst=bytes([224, 0, 0, 251])), dst=bytes.fromhex("01005e0000fb"))),
        ("ipv4-tcp-syn-mss", _pr_eth(0x0800, _pr_ipv4(6, _pr_tcp(15, body(15, 42), flags=0x02,
                                                                opts=bytes.fromhex("020405b4")), 0x500F))),
        ("ipv4-tcp-noflags", _pr_eth(0x0800, _pr_ipv4(6, _pr_tcp(16, body(16, 44), flags=0), 0x5010))),
    ]


def _pr_link_up(s, fman):
    """MAC9 receive on, as n_probe.py link_up(tx=False): SerDes lane D, the left cage gate, mEMAC."""
    gcr0, gpdat, gate = 0x01EA08C0, 0x02320008, 0x00020000
    s.r32(gcr0, be=True)
    s.skip_if(0x00180000, 0, 3)
    s.rmw32(gcr0, clear=0x00180000, be=True)
    s.delay(0.05)
    s.rmw32(gcr0, set_=0x00600000, be=True)
    s.rmw32(gpdat, set_=gate, be=True)
    m = fman.fm(MAC9)
    s.w32(m + 0x008, 0x1000, be=True)
    s.poll32(m + 0x008, 0x1000, 0, timeout_s=0.1, be=True, fatal=True)
    s.w32(m + 0x014, 1536, be=True)
    s.w32(m + 0x020, 0x00400019, be=True)
    s.w32(m + 0x044, 12, be=True)
    s.w32(m + 0x054, 0, be=True)
    s.w32(m + 0x300, 0, be=True)
    s.w32(m + 0x008, 0x00020910 | 0x2, be=True)


def _pr_rx_port(s, fman):
    """Rx port 0x10, normal mode, as n_probe.py rx_port (RFPNE = action 1, RFENE = action 2)."""
    w = lambda off, val: s.w32(fman.fm(0x80000 + RX_PARSE * 0x1000 + off), val, be=True)   # noqa: E731
    s.w32(fman.fm(0xC3004), fman.prc(RX_PARSE), be=True)
    w(0x000, 0)
    w(0x008, 0)
    w(0x00C, 0x5F << 16 | 0x3FF)
    for off in (0x010, 0x014, 0x018, 0x01C, 0x02C, 0x030):
        w(off, 0)
    w(0x020, 0x00440000)
    w(0x024, 0x803C0000)
    w(0x028, 1)
    w(0x034, 0x21C00)                           # FMBM_RCCB: shows in IC+0x18 (board, independent mode)
    w(0x060, 0x000BAD)
    w(0x064, 0x000BAE)
    w(0x070, 2)
    w(0x07C, 2)
    w(0x100, 0x80000000 | BPID << 16 | 2048)
    for i in range(1, 4):
        w(0x100 + 4 * i, 0)
    s.w32(fman.fm(0x80304 + 4 * (RX_PARSE - 1)), 0x60000000, be=True)
    w(0x200, 0x80000000)
    w(0x280, 0x80000000)
    w(0x000, 0x80000000)


def _pr_down(s, fman):
    s.w32(fman.fm(MAC9 + 0x008), 0, be=True)
    s.w32(fman.fm(0x80000 + RX_PARSE * 0x1000), 0, be=True)
    s.rmw32(0x02320008, clear=0x00020000, be=True)
    s.w32(fman.fm(0xC7844), 0, be=True)


def parser_result(board, lib):
    """Hard parser: the lab frame set on MAC9 through Rx port 0x10 with FMBM_RFNE = parser; per frame the
    Parse Result (IC 0x20..0x3f), the FD status (IC 0x0c), the length word, the frame window."""
    runner, fman = lib.runner, lib.fman
    frames = parser_frames()
    content = fman.BMAN + fman.B_POOL_CONTENT + 4 * BPID
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    seeded = s.r32(content, be=True)
    port_mem = fman.fm(0x80000 + RX_PARSE * 0x1000 + 0x800)
    pcac = fman.fm(0x80000 + RX_PARSE * 0x1000 + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)                       # FMPR_RPIMAC: PEN
    s.w32(pcac, 1, be=True)                                   # PSTOP
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_result rig")
    if not h.get("dry"):                                     # a listing run sends nothing
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", frame) for _, frame in frames], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    count = s.r32(fman.fm(DATA + 0x100), be=True)
    raw = s.rblock(fman.fm(PR_RECORDS), PR_MAX * 0x20, be=True)
    _pr_down(s, fman)
    left = s.r32(content, be=True)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h = board.run(s)
    runner.expect_ok(h, "parser_result read")
    n = min(count.value or 0, PR_MAX)
    words = raw.value or [0] * (PR_MAX * 0x20)
    records = [words[0x20 * k:0x20 * k + 0x20] for k in range(n)]
    out, statuses = {}, {}
    for name, frame in frames:
        hit = None
        for rec in records:                                   # by the window bytes: payloads differ per frame
            window = b"".join(w.to_bytes(4, "big") for w in rec[17:21])
            at = (rec[16] & 0xFF)
            k = max(0, min(16, len(frame) - at))
            if k and window[:k] == frame[at:at + k]:
                hit = rec
                break
        if hit is None:
            out[name] = None
            continue
        statuses[name] = hit[3]
        out[name] = {"parse_result": hit[8:16], "status": hit[3], "length_word": hit[2], "ic_ccbase": hit[6],
                     "icad_ks_hpnia": [hit[4], hit[5], hit[7]], "base_offset": hit[16] & 0xFF,
                     "nxt_hdr_offset": hit[15] & 0xFF, "x_ic_head": hit[0:8], "x_base": hit[16]}
    runner.check("parser_result: every frame produced a record", all(out.values()),
                 f"{sum(1 for v in out.values() if v)} of {len(frames)} ({count.value} records in all)")
    # board 2026-11-22 (and N7 for the error cases): L4CV 0x04 on every validated L4 checksum, PHE 0x20 on an error
    want = {"ipv4-udp-badl4": 0x24, "ipv6-udp-csum0": 0x24, "ipv4-badcsum": 0x20, "ipv4-udp-pad60-badl4": 0x24,
            "ipv4-tcp-noflags": 0x24, "ipv4-udp-pad60-good": 0x24, "ipv4-udp": 0x04, "vlan-ipv4-tcp": 0x04,
            "qinq-ipv4-udp": 0x04, "ipv4opt-udp": 0x04, "ipv6-udp": 0x04, "ipv6-hop-tcp": 0x04, "ipv4-mcast-udp": 0x04,
            "ipv4-tcp-syn-mss": 0x04}
    runner.check("parser_result: FD status 0x04 (L4CV) for a validated L4 checksum, 0x24 for a bad one (also IPv6/UDP "
                 "with checksum 0, the 60-byte padded frame, TCP without flags), 0x20 for a bad IPv4 header "
                 "checksum, 0 when nothing was validated (board 2026-11-22, N7)",
                 all(statuses.get(name) == want.get(name, 0) for name, _ in frames),
                 str({k: hex(v) for k, v in statuses.items()}))
    good = [v for v in out.values() if v]
    runner.check("parser_result: logical port 0x10 in Parse Result byte 0 (FMBM_RPRI reset value; FHW-224)",
                 good and all(v["parse_result"][0] >> 24 == RX_PARSE for v in good))
    runner.check("parser_result: IC+0x18 = FMBM_RCCB in normal mode too (ASSUMED; board: independent mode)",
                 good and all(v["ic_ccbase"] == 0x21C00 for v in good), str({k: v["ic_ccbase"] for k, v in out.items() if v}))
    runner.check("parser_result: ICAD = FMBM_RFQID / FMBM_RPP, IC+0x1c = KS 0 + HPNIA FMBM_RFPNE (RM Tables 5-19, "
                 "5-32; HPNIA: N8)", good and all(v["icad_ks_hpnia"] == [0x000BAD, 0, 1] for v in good),
                 str({k: [hex(w) for w in v["icad_ks_hpnia"]] for k, v in out.items() if v}))
    runner.check("parser_result: frame window at the parse end (N7/N8)",
                 good and all(v["base_offset"] == v["nxt_hdr_offset"] for v in good),
                 str({k: (v["base_offset"], v["nxt_hdr_offset"]) for k, v in out.items() if v}))
    from fman_emu.parser import parse
    from fman_emu.hw import gross_sum
    model = {}
    for name, frame in frames:
        pr = bytearray((RX_PARSE << 24).to_bytes(4, "big") + bytes(12) + b"\xff" * 16)
        pr[0x0A:0x0C] = gross_sum(frame).to_bytes(2, "big")
        st, _ = parse(frame, pr)
        model[name] = ([int.from_bytes(pr[k:k + 4], "big") for k in range(0, 32, 4)], st)
    differ = {name: (out[name]["parse_result"], out[name]["status"]) for name, _ in frames
              if out[name] and (out[name]["parse_result"], out[name]["status"]) != model[name]}
    runner.check("parser_result: each Parse Result and status equals fman_emu.parser's", not differ,
                 str({k: [hex(w) for w in v[0]] + [hex(v[1])] for k, v in differ.items()}))
    return {"status": h["status_name"], "frames": out, "pool": [seeded.value, left.value]}



# KeyGen after the hard parser (probe N8's rig, extended): Rx port 0x10 as in parser_result, FMBM_RFPNE = a KeyGen
# NIA; the scheme NIA is controller action 1 (record tag 1), FMKG_GCR[DEFNIA] action 2 (tag 2).  Record n at
# KG_RECORDS + 0x100 * n: IC 0x00..0x87, tag, frame.base, the four words at the frame window.  The KeyGen registers
# are written by the host through FMKG_AR; the same writes configure fman_emu.keygen for the prediction.
KG, KG_RECORDS, KG_MAX, KG_RFQID = 0xC1000, DATA + 0x400, 24, 0x000BAD


# The 1-byte r4 lookup form in a frame task (match_one_byte ran it on an offline task without a frame):
# Rx port 0x10 as in parser_result, one lab frame; the action after the parser runs the cases below with r4
# (or r8) set to constants, records the frame window word and frame.base, and releases the frame.
FRAME_R4_CASES = (("r4_45", 4, 0x45123456), ("r4_11", 4, 0x11000000), ("r4_22", 4, 0x22ABCDEF),
                  ("r4_99", 4, 0x99000000), ("r8_45", 8, 0x45123456))
# Frame-window loads and framewin.fb (v210's TOS site: framewin.fb r28, memw.read r4 via r28, lookup, and the
# board compared the key).  MTF = 99 50 22 33: the frame word at the parse end starts with 0x50 (board).
MTF = DATA + 0x4F8
_DISARM = "    memw.read.s0 0x1, r23, 0x100\n"
FRAME_R4_EXTRA = (
    ("r28_load", _DISARM + "    memw.read.s0 0x4, r28, 0x0\n", MTF),
    ("lsr_r26_load_r5_alu45", "    lsr32 r4, r4, 0x0\n    memw.read.s0 0x5, r26, 0x0\n" + _const(4, 0x45123456), MT1),
    ("lsr_r28_load_r5_alu45", "    lsr32 r4, r4, 0x0\n    memw.read.s0 0x5, r28, 0x0\n" + _const(4, 0x45123456), MT1),
    ("lsr_r23_load_r5_alu45", "    lsr32 r4, r4, 0x0\n    memw.read.s0 0x5, r23, 0x100\n" + _const(4, 0x45123456), MT1),
    ("fb_alu45", _DISARM + "    bfins32 r28, r22, 0x0, 24, 0\n" + _const(4, 0x45123456), MT1),
)
FRAME_R4_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_case {{encoding=b7}}
    xfer14 rx_case {{encoding=b7}}
{BOOT}
rx_case:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r5, 0x0
    memw.read.s0 0x1, r23, 0x100
    addi16 r1, 0x1
    memw.write.s0 0x1, r23, 0x100
""" + "".join(_match_case(n, _one_byte_body("", reg, value)) for n, (_, reg, value) in enumerate(FRAME_R4_CASES)) + \
    "".join(_match_case(len(FRAME_R4_CASES) + n, body + _ccmatch(0x30, 4, 4 << 24 | table))
            for n, (_, body, table) in enumerate(FRAME_R4_EXTRA)) + """    memw.read.s0 0x4, r28, 0x0
    memw.write.s0 0x4, r23, 0x1e0
    frame.base r4
    memw.write.s0 0x4, r23, 0x1e4
    lihi16 r5, 0x50
    ori16 r5, 0xc0
    task.boundary preserve, r5
"""


def match_frame_r4(board, lib):
    """match_one_byte's r4 form (shape 0x30) in a frame task: does r4's top byte select the entry there
    (FHW-219's v210 context) while it selected entry 0 on an offline task without a frame?"""
    runner, fman = lib.runner, lib.fman
    frame = dict(parser_frames())["ipv4-udp"]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(FRAME_R4_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    for address, data in ((MT1, MATCH_TABLES[MT1]), (MTF, bytes.fromhex("99502233"))):
        s.wblock(fman.fm(address), [int.from_bytes(data[n:n + 4], "big") for n in range(0, len(data), 4)], be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem = fman.fm(0x80000 + RX_PARSE * 0x1000 + 0x800)
    pcac = fman.fm(0x80000 + RX_PARSE * 0x1000 + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)                       # FMPR_RPIMAC: PEN
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "match_frame_r4 rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", frame)], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    count = s.r32(fman.fm(DATA + 0x100), be=True)
    names = [name for name, *_ in FRAME_R4_CASES + FRAME_R4_EXTRA]
    out = s.rblock(fman.fm(DATA + 0x110), 3 * len(names), be=True)
    seen = s.rblock(fman.fm(DATA + 0x1E0), 2, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h = board.run(s)
    runner.expect_ok(h, "match_frame_r4 read")
    v = out.value or [None] * (3 * len(names))
    entry = lambda r0: None if r0 is None else (r0 - ADBASE) // 16 if (r0 - ADBASE) % 16 == 0 else (r0 - ADBASE) / 16
    r = {name: {"entry": entry(v[3 * n + 1]), "status": v[3 * n + 2]} for n, name in enumerate(names)}
    runner.check("match_frame_r4: a frame arrived and ran the cases", (count.value or 0) >= 1, f"{count.value!r}")
    runner.check("match_frame_r4: in a frame task too the r4 form selects entry 0 when no 32-bit ALU operation ran "
                 "since the last memory access; the r8 form selects by r8 (board 2026-11-22)",
                 all(r[k] == {"entry": 0, "status": 0} for k in ("r4_45", "r4_11", "r4_22", "r4_99"))
                 and r["r8_45"] == {"entry": 1, "status": 1}, str(r))
    runner.check("match_frame_r4: a load through r28 neither arms nor disarms the r4 form, one through r26 or r23 "
                 "disarms it, framewin.fb does not arm it (board 2026-11-22)",
                 [r[k]["entry"] for k in ("r28_load", "lsr_r26_load_r5_alu45", "lsr_r28_load_r5_alu45",
                                          "lsr_r23_load_r5_alu45", "fb_alu45")] == [0, 0, 1, 0, 0], str(r))
    window, base = (seen.value or [None, None])
    return {"status": h["status_name"], "frames": count.value, "cases": r, "x_window_word": window,
            "x_frame_base": base}

# Does the r4 form take its key from a memory load?  v210 loads r4 from the frame (memw.read.s0 0x4, r28, 0x1)
# just before it; match_one_byte / match_frame_r4 set r4 with ALU words and always got entry 0.  Words at
# DATA + 0x1d0: 0x45123456, 0x22abcdef, 0x99000000.  Offline task, MT1 (11 45 22 33).
LOAD_WORDS = (0x45123456, 0x22ABCDEF, 0x99000000)
LOAD_R4_CASES = (
    ("load_45", "    memw.read.s0 0x4, r23, 0x1d0\n"),
    ("load_22", "    memw.read.s0 0x4, r23, 0x1d4\n"),
    ("load_45_then_alu_22", "    memw.read.s0 0x4, r23, 0x1d0\n" + _const(4, 0x22ABCDEF)),
    ("alu_45_then_load_r5_22", _const(4, 0x45123456) + "    memw.read.s0 0x5, r23, 0x1d4\n"),
    ("load_22_lsr0", "    memw.read.s0 0x4, r23, 0x1d4\n    lsr32 r4, r4, 0x0\n"),
    ("load_99_disp1", "    memw.read.s0 0x4, r23, 0x1d9\n"),
    ("load_22_or32", "    memw.read.s0 0x4, r23, 0x1d4\n    or32 r4, r4, r31\n"),
    ("load_22_add32", "    memw.read.s0 0x4, r23, 0x1d4\n    add32 r4, r4, r31\n"),
    ("load_22_lsl0", "    memw.read.s0 0x4, r23, 0x1d4\n    lsl32 r4, r4, 0x0\n"),
    ("alu_22_lsr0", _const(4, 0x22ABCDEF) + "    lsr32 r4, r4, 0x0\n"),
    ("lsr0_then_ori16", _const(4, 0x22ABCDEF) + "    lsr32 r4, r4, 0x0\n    ori16 r4, 0x1234\n"),
    ("lsr0_then_load_45", _const(4, 0x22ABCDEF) + "    lsr32 r4, r4, 0x0\n    memw.read.s0 0x4, r23, 0x1d0\n"),
    ("alu_45_lsr0_r5", _const(4, 0x45123456) + "    lsr32 r5, r4, 0x0\n"),
    ("lsr0_r4_99_alu_45", "    memw.read.s0 0x4, r23, 0x1d8\n    lsr32 r4, r4, 0x0\n" + _const(4, 0x45123456)),
)
LOAD_R8_CASE = ("r8_load_22", "    memw.read.s0 0x8, r23, 0x1d4\n")
LOAD_R4_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 oh_entry {{encoding=b7}}
{BOOT}
oh_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r5, 0x0
""" + "".join(_match_case(n, body + _ccmatch(0x30, 4, 4 << 24 | MT1))
             for n, (_, body) in enumerate(LOAD_R4_CASES)) + \
    _match_case(len(LOAD_R4_CASES), LOAD_R8_CASE[1] + _ccmatch(0x20, 8, 4 << 24 | MT1)) + """    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
oh_park:
    park.cont oh_park
"""


def match_r4_load(board, lib):
    """The r4 lookup form (shape 0x30) after r4 is loaded from MURAM, overwritten, or another register is loaded
    (LOAD_R4_CASES): which value is the key."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(LOAD_R4_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    data = MATCH_TABLES[MT1]
    s.wblock(fman.fm(MT1), [int.from_bytes(data[n:n + 4], "big") for n in range(0, len(data), 4)], be=True)
    s.wblock(fman.fm(DATA + 0x1D0), list(LOAD_WORDS), be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    done = s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.1, be=True)
    names = [name for name, _ in LOAD_R4_CASES] + [LOAD_R8_CASE[0]]
    out = s.rblock(fman.fm(DATA + 0x110), 3 * len(names), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "match_r4_load")
    v = out.value or [None] * (3 * len(names))
    entry = lambda r0: None if r0 is None else (r0 - ADBASE) // 16 if (r0 - ADBASE) % 16 == 0 else (r0 - ADBASE) / 16
    r = {name: {"entry": entry(v[3 * n + 1]), "status": v[3 * n + 2]} for n, name in enumerate(names)}
    runner.check("match_r4_load: every case finished", bool(done.value and done.value["ok"]), f"{done.value!r}")
    # board 2026-11-22: the r4 form compares r4's top byte only after a 32-bit ALU operation since the last
    # memory access, else it selects entry 0 (fman_emu.core Cpu._lookup)
    want = {"load_45": 0, "load_22": 0, "load_45_then_alu_22": 0, "alu_45_then_load_r5_22": 0, "load_22_lsr0": 2,
            "load_99_disp1": 0, "load_22_or32": 2, "load_22_add32": 2, "load_22_lsl0": 2, "alu_22_lsr0": 2,
            "lsr0_then_ori16": 2, "lsr0_then_load_45": 0, "alu_45_lsr0_r5": 1, "lsr0_r4_99_alu_45": 1, "r8_load_22": 2}
    runner.check("match_r4_load: the board's selections (arming by 32-bit ALU operations, disarming by memory "
                 "accesses)", {k: v["entry"] for k, v in r.items()} == want, str(r))
    return {"status": h["status_name"], "cases": r}

# memw through an ordinary register whose top byte is not zero: v210's CC host commands (FMD sets 0xc0000000 in
# HCAR with a MURAM offset) address MURAM that way.  Words at DATA + 0x1d0; each tag's read is stored at once.
HIGH_TAGS = (0x00000000, 0x01000000, 0x40000000, 0x80000000, 0xC0000000, 0xFF000000)
HIGH_WORDS = (0x13579BDF, 0x2468ACE0)
HIGH_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 oh_entry {{encoding=b7}}
{BOOT}
oh_entry:
    lihi16 r23, 0x{DATA >> 16:x}
""" + "".join(_const(5, tag | (DATA + 0x1D4)) + f"    memw.read.s0 0x6, r5, 0x0\n    memw.write.s0 0x6, r23, {0x110 + 4 * n:#x}\n"
              for n, tag in enumerate(HIGH_TAGS)) + """    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
oh_park:
    park.cont oh_park
"""


def memw_high_bits(board, lib):
    """memw.read through an ordinary register = tag | MURAM byte address, for the tags in HIGH_TAGS: which
    address bits a controller decodes."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(HIGH_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.wblock(fman.fm(DATA + 0x110), [0xDEAD0000 | n for n in range(len(HIGH_TAGS))], be=True)
    s.wblock(fman.fm(DATA + 0x1D0), list(HIGH_WORDS), be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    done = s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.1, be=True)
    out = s.rblock(fman.fm(DATA + 0x110), len(HIGH_TAGS), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "memw_high_bits")
    v = out.value or [None] * len(HIGH_TAGS)
    r = {f"{tag:#010x}": v[n] for n, tag in enumerate(HIGH_TAGS)}
    runner.check("memw_high_bits: every read finished", bool(done.value and done.value["ok"]), f"{done.value!r}")
    runner.check("memw_high_bits: the top byte is not decoded: every tag reads the word (board 2026-11-22)",
                 all(value == HIGH_WORDS[1] for value in r.values()), str(r))
    return {"status": h["status_name"], "reads": r}

# Which operations arm / disarm the 1-byte r4 lookup form, and whether its key is r4.  Every case disarms
# (memw.read via r23), sets r4 = 0x22abcdef and r5 = 0x45123456 with 16-bit immediates (which do not arm), then
# runs the operation under test and looks up MT1 (11 45 22 33): entry 2 = armed with r4 as the key, 1 = key r5,
# 0 = not armed.  r1 = r2 = 0x33cccccc, so a key taken from an or/and result would select entry 3.
# Disarm cases arm with or32 r7 first.  Data at DATA + 0x3c0, done flag at DATA + 0x3f0.
_ARM_PRE = "    memw.read.s0 0x9, r23, 0x3c0\n" + _const(4, 0x22ABCDEF) + _const(5, 0x45123456) + \
    _const(1, 0x33CCCCCC) + _const(2, 0x33CCCCCC)
ARMING_CASES = tuple((m, f"    {m} {args}\n") for m, args in (
    ("or32", "r7, r1, r2"), ("and32", "r7, r1, r2"), ("sub32", "r7, r1, r2"), ("xor32", "r7, r1, r2"),
    ("not32", "r7, r1"), ("asr32", "r7, r1, 4"), ("rol32", "r7, r1, 8"), ("ror32", "r7, r1, 8"),
    ("rotmask32", "r7, r1, 8, 16, 8"), ("bclr32", "r7, r2, 4"), ("bset32", "r7, r1, 31"),
    ("bfins32", "r7, r6, 4, 24, 4"), ("clz32", "r7, r12"), ("merge32", "r7, r1, r2, 16, 8"),
    ("orn32", "r7, r1, r2"), ("andn32", "r7, r1, r2"), ("xnor32", "r7, r1, r2"), ("clzclear32", "r7, r12 {raw20_16=0}"),
    ("addi16", "r7, 0x1"), ("subi16", "r7, 1"), ("bset32", "r1, r31, 0x16"), ("or32", "r2, r31, r2 {publish}"),
    ("andnlane8", "r13, r6, 3, 0xff {publish}"), ("controller.id", "r8"), ("task.info", "r8"))) + (
    ("memb.read", "    or32 r7, r1, r2\n    memb.read.s0 0x8, r23, 0x3c0\n"),
    ("memh.read", "    or32 r7, r1, r2\n    memh.read.s0 0x8, r23, 0x3c0\n"),
    ("memd.read", "    or32 r7, r1, r2\n    memd.read.s0 0x8, r23, 0x3c0\n"),
    ("mem24.read", "    or32 r7, r1, r2\n    mem24.read 0x8, r23, 0x3c0\n"),
    ("memb.write", "    or32 r7, r1, r2\n    memb.write.s0 0x8, r23, 0x3c8\n"),
    ("unit12.load32", "    or32 r7, r1, r2\n" + _const(11, 0x80060) + "    unit12.load32 r11, r11\n"),
    ("lookup_then_lookup", "    or32 r7, r1, r2\n" + _ccmatch(0x30, 4, 4 << 24 | MT1) + _const(4, 0x33000000)),
)
ARMING_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 oh_entry {{encoding=b7}}
{BOOT}
oh_entry:
    lihi16 r23, 0x{DATA >> 16:x}
""" + "".join(_match_case(n, _ARM_PRE + body + _ccmatch(0x30, 4, 4 << 24 | MT1))
              for n, (_, body) in enumerate(ARMING_CASES)) + """    li16 r1, 1
    memw.write.s0 0x1, r23, 0x3f0
oh_park:
    park.cont oh_park
"""


def match_r4_arming(board, lib):
    """The 1-byte r4 lookup form after each operation in ARMING_CASES (see there): which operations arm it,
    which memory accesses disarm it, whether a lookup disarms it, and whether its key is r4."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(ARMING_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    data = MATCH_TABLES[MT1]
    s.wblock(fman.fm(MT1), [int.from_bytes(data[n:n + 4], "big") for n in range(0, len(data), 4)], be=True)
    s.wblock(fman.fm(DATA + 0x3C0), [0x01020304, 0x05060708, 0], be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    done = s.poll32(fman.fm(DATA + 0x3F0), 0xFFFFFFFF, 1, timeout_s=0.1, be=True)
    out = s.rblock(fman.fm(DATA + 0x110), 3 * len(ARMING_CASES), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "match_r4_arming")
    v = out.value or [None] * (3 * len(ARMING_CASES))
    entry = lambda r0: None if r0 is None else (r0 - ADBASE) // 16 if (r0 - ADBASE) % 16 == 0 else (r0 - ADBASE) / 16
    r = {name: entry(v[3 * n + 1]) for n, (name, _) in enumerate(ARMING_CASES)}
    runner.check("match_r4_arming: every case finished", bool(done.value and done.value["ok"]), f"{done.value!r}")
    return {"status": h["status_name"], "entries": r}


# Is the r4 form's behaviour a matter of distance from an event?  Each case presets r4 = 0x22abcdef, r8 =
# 0x45123456, r24/r25, then runs the event, k filler words, set_adbase and the r4 lookup on MT1: entry 2 = compared,
# 0 = not.  Events: a MURAM write, a MURAM read, an r8-form lookup; fillers addi16 r20, 0 (or or32 r20, r20, r31).
TIMING_KS = (0, 2, 4, 6, 8, 12, 16, 24)
_TIMING_EVENTS = {"write": "    memw.write.s0 0x14, r23, 0x3e0\n", "read": "    memw.read.s0 0x14, r23, 0x3c0\n",
                  "lookup8": "    match.set_adbase r24, r24\n    ccmatch.lookup 0x20, 0x8\n"}
TIMING_CASES = tuple((f"{event}_{filler}_{k}", event, filler, k) for event, filler in
                     (("write", "addi16"), ("read", "addi16"), ("lookup8", "addi16"), ("read", "or32")) for k in TIMING_KS)


def _timing_case(n, event, filler, k):
    word = "    addi16 r20, 0x0\n" if filler == "addi16" else "    or32 r20, r20, r31\n"
    return (_const(4, 0x22ABCDEF) + _const(8, 0x45123456) + _const(25, 4 << 24 | MT1) + _const(24, 0x40000000 | ADBASE)
            + f"    li16 r0, 0x5a5a\n" + _TIMING_EVENTS[event] + word * k + "    match.set_adbase r24, r24\n"
            + "    ccmatch.lookup 0x30, 0x4\n" + f"""    or32 r10, r31, r0
    xfer14.2e5f.comp timed{n}
    fill.ff
timed{n}:
    or32 r12, r31, r0
    memw.write.s0 0xc, r23, {0x110 + 4 * n:#x}
""")


TIMING_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 oh_entry {{encoding=b7}}
{BOOT}
oh_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r5, 0x0
""" + "".join(_timing_case(n, *case[1:]) for n, case in enumerate(TIMING_CASES)) + """    li16 r1, 1
    memw.write.s0 0x1, r23, 0x3f0
oh_park:
    park.cont oh_park
"""


def match_r4_timing(board, lib):
    """The r4 lookup form k words after an event (TIMING_CASES): selected entry per case."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(TIMING_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    data = MATCH_TABLES[MT1]
    s.wblock(fman.fm(MT1), [int.from_bytes(data[n:n + 4], "big") for n in range(0, len(data), 4)], be=True)
    s.wblock(fman.fm(DATA + 0x3C0), [0x01020304], be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    done = s.poll32(fman.fm(DATA + 0x3F0), 0xFFFFFFFF, 1, timeout_s=0.1, be=True)
    out = s.rblock(fman.fm(DATA + 0x110), len(TIMING_CASES), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "match_r4_timing")
    v = out.value or [None] * len(TIMING_CASES)
    entry = lambda r0: None if r0 is None else (r0 - ADBASE) // 16 if (r0 - ADBASE) % 16 == 0 else (r0 - ADBASE) / 16
    r = {}
    for n, (name, event, filler, k) in enumerate(TIMING_CASES):
        r.setdefault(f"{event}_{filler}", {})[str(k)] = entry(v[n])
    runner.check("match_r4_timing: every case finished", bool(done.value and done.value["ok"]), f"{done.value!r}")
    return {"status": h["status_name"], "entries": r}

# The r4 form's mask: r5 (the register after the key), GMASK, r8/r9 for comparison; MT1 = 11 45 22 33 (miss = 4).
# (name, key register, key, next register value, GMASK or None)
MASK_CASES = (("r4_45_r5_ff", 4, 0x45123456, 0xFF000000, None), ("r4_45_r5_0", 4, 0x45123456, 0, None),
              ("r4_45_r5_50", 4, 0x45123456, 0x50000000, None), ("r4_22_r5_45", 4, 0x22ABCDEF, 0x45000000, None),
              ("r4_33_r5_ff", 4, 0x33000000, 0xFF000000, None), ("r4_99_r5_ff", 4, 0x99000000, 0xFF000000, None),
              ("r4_45_r5_low", 4, 0x45123456, 0x00FFFFFF, None), ("r4_45_r5_ff_gm01", 4, 0x45123456, 0xFF000000, 0x01000000),
              ("r4_45_r5_ff_gm0f", 4, 0x45123456, 0xFF000000, 0x0F000000), ("r8_45_r9_0", 8, 0x45123456, 0, None),
              ("r8_45_r9_ff", 8, 0x45123456, 0xFF000000, None), ("r4_45_r5_ff_r6_0", 4, 0x45123456, 0xFF000000, "r6"))
# (board 2026-11-22 also: r3 / r6 with 0x45123456 and the next register 0 or 0xff: entry 4; see match_one_byte_regs)


def _mask_body(register, key, following, gmask):
    body = ""
    if gmask == "r6":                       # r6 (two after the key) 0: does a further register take part?
        body += "    li16 r6, 0x0\n"
    elif gmask is not None:
        body += _const(6, gmask) + "    match.set_gmask r6, r6\n"
    body += _const(register + 1, following) + _const(register, key)
    return body + _ccmatch((0x3E + 2 - 4 * register) % 64, register, 4 << 24 | MT1)


MASK_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 oh_entry {{encoding=b7}}
{BOOT}
oh_entry:
    lihi16 r23, 0x{DATA >> 16:x}
""" + "".join(_match_case(n, _mask_body(*case[1:])) for n, case in enumerate(MASK_CASES)) + """    li16 r1, 1
    memw.write.s0 0x1, r23, 0x3f0
oh_park:
    park.cont oh_park
"""


def match_r4_mask(board, lib):
    """MASK_CASES: the 1-byte r4 lookup's key masked by r5's top byte and GMASK; r8/r9 for comparison."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(MASK_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    data = MATCH_TABLES[MT1]
    s.wblock(fman.fm(MT1), [int.from_bytes(data[n:n + 4], "big") for n in range(0, len(data), 4)], be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    done = s.poll32(fman.fm(DATA + 0x3F0), 0xFFFFFFFF, 1, timeout_s=0.1, be=True)
    out = s.rblock(fman.fm(DATA + 0x110), 3 * len(MASK_CASES), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "match_r4_mask")
    v = out.value or [None] * (3 * len(MASK_CASES))
    entry = lambda r0: None if r0 is None else (r0 - ADBASE) // 16 if (r0 - ADBASE) % 16 == 0 else (r0 - ADBASE) / 16
    runner.check("match_r4_mask: every case finished", bool(done.value and done.value["ok"]), f"{done.value!r}")
    return {"status": h["status_name"], "entries": {name: entry(v[3 * n + 1]) for n, (name, *_) in enumerate(MASK_CASES)}}

# Where the 1-byte forms of other key registers take the key from (match_r4_mask: r3 and r6 with 0x45123456
# missed whatever r4 / r7 held).  Each case presets r[L-1], r[L], r[L+1] and looks up MT1 with the shape
# (0x3e + 2 - 4L) mod 64: (name, L, (r[L-1], r[L], r[L+1])).
REG_CASES = tuple(case for L in (3, 6) for case in (
    (f"r{L}_prev22_key33", L, (0x22000000, 0x33000000, 0xFFFFFFFF)),
    (f"r{L}_byte1", L, (0, 0x00450000, 0xFFFFFFFF)), (f"r{L}_byte2", L, (0, 0x00004500, 0xFFFFFFFF)),
    (f"r{L}_byte3", L, (0, 0x00000045, 0xFFFFFFFF)), (f"r{L}_all45", L, (0x45454545, 0x45454545, 0xFFFFFFFF)),
    (f"r{L}_next11", L, (0x99999999, 0x99999999, 0x11000000)), (f"r{L}_next_low11", L, (0x99999999, 0x99999999, 0x00000011))))


def _reg_body(L, values):
    return "".join(_const(L + k - 1, v) for k, v in enumerate(values)) + _ccmatch((0x3E + 2 - 4 * L) % 64, L, 4 << 24 | MT1)


REG_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 oh_entry {{encoding=b7}}
{BOOT}
oh_entry:
    lihi16 r23, 0x{DATA >> 16:x}
""" + "".join(_match_case(n, _reg_body(*case[1:])) for n, case in enumerate(REG_CASES)) + """    li16 r1, 1
    memw.write.s0 0x1, r23, 0x3f0
oh_park:
    park.cont oh_park
"""


def match_one_byte_regs(board, lib):
    """REG_CASES: the 1-byte lookup forms with key registers r3 and r6."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(REG_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    data = MATCH_TABLES[MT1]
    s.wblock(fman.fm(MT1), [int.from_bytes(data[n:n + 4], "big") for n in range(0, len(data), 4)], be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    done = s.poll32(fman.fm(DATA + 0x3F0), 0xFFFFFFFF, 1, timeout_s=0.1, be=True)
    out = s.rblock(fman.fm(DATA + 0x110), 3 * len(REG_CASES), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "match_one_byte_regs")
    v = out.value or [None] * (3 * len(REG_CASES))
    entry = lambda r0: None if r0 is None else (r0 - ADBASE) // 16 if (r0 - ADBASE) % 16 == 0 else (r0 - ADBASE) / 16
    runner.check("match_one_byte_regs: every case finished", bool(done.value and done.value["ok"]), f"{done.value!r}")
    return {"status": h["status_name"],
            "cases": {name: {"entry": entry(v[3 * n + 1]), "status": v[3 * n + 2]} for n, (name, *_) in enumerate(REG_CASES)}}

# How wide is a controller DMA address?  dma.read takes the address from a register pair (high, low); v210's
# external-hash lookup leaves descriptor control bits above bit 7 of the high register (ASK en_exthash_node: an
# 8-bit table_base_hi).  An offline task reads 8 bytes of a DDR pattern at DMA_PATTERN through high-register
# values with extra bits, least risky first; progress at DATA + 0x1f0, data at DATA + 0x200 + 8n.  Board
# 2026-11-22: 40-bit addresses (high register bits 31..8 ignored); a read of low DDR equals the CPU's view.  The
# host reads the results 1 ms later: straight after the task's progress store the first run still saw the fill.
DMA_PATTERN, DMA_LOW = PR_POOL_BASE + 0x10000, 0x8000_0000        # the probe pattern; low DDR (read only)
GBL = 0x20000000
# (name, high-register extra bits, address, r27)
DMA_HIGH_CASES = (("plain_gbl", 0, DMA_PATTERN, GBL), ("plain", 0, DMA_PATTERN, 0), ("low_gbl", 0, DMA_LOW, GBL),
                  ("low", 0, DMA_LOW, 0), ("v210_ehash_gbl", 0x8D200000, DMA_PATTERN, GBL),
                  ("bit24_gbl", 1 << 24, DMA_PATTERN, GBL), ("bit31_gbl", 1 << 31, DMA_PATTERN, GBL),
                  ("bit16_gbl", 1 << 16, DMA_PATTERN, GBL), ("bit12_gbl", 1 << 12, DMA_PATTERN, GBL),
                  ("bit8_gbl", 1 << 8, DMA_PATTERN, GBL))


def _dma_case(n, extra, address, r27):
    return (_const(18, extra | address >> 32) + _const(19, address & 0xFFFFFFFF) + _const(8, DATA + 0x200 + 8 * n)
            + _const(27, r27) + f"""    dma.read r18, r8, 8, 0x0
    wait.cont dma_done{n}
dma_done{n}:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, {n + 1}
    memw.write.s0 0x1, r23, 0x1f0
""")


DMA_WIDTH_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 oh_entry {{encoding=b7}}
{BOOT}
oh_entry:
""" + "".join(_dma_case(n, *case[1:]) for n, case in enumerate(DMA_HIGH_CASES)) + """oh_park:
    park.cont oh_park
"""
DMA_WORDS = (0x13579BDF, 0x2468ACE0)


def dma_address_width(board, lib):
    """DMA_HIGH_CASES: which high-register bits a dma.read's address uses (DMA_WIDTH_IMAGE)."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(DMA_WIDTH_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.wblock(DMA_PATTERN, list(DMA_WORDS), be=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.wblock(fman.fm(DATA + 0x200), [0xDEADBEEF] * (2 * len(DMA_HIGH_CASES)), be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, len(DMA_HIGH_CASES), timeout_s=0.1, be=True)
    s.delay(0.001)
    progress = s.r32(fman.fm(DATA + 0x1F0), be=True)
    low = s.rblock(DMA_LOW, 2, be=True)
    out = s.rblock(fman.fm(DATA + 0x200), 2 * len(DMA_HIGH_CASES), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "dma_address_width")
    v = out.value or [None] * (2 * len(DMA_HIGH_CASES))
    done = progress.value or 0
    r = {name: (None if n >= done else [v[2 * n], v[2 * n + 1]]) for n, (name, *_) in enumerate(DMA_HIGH_CASES)}
    runner.check("dma_address_width: the plain read with GBL returns the pattern", r["plain_gbl"] == list(DMA_WORDS),
                 str(r))
    cpu_low = low.value or []
    runner.check("dma_address_width: a DMA read of low DDR returns what the CPU reads there",
                 r["low"] == cpu_low and r["low_gbl"] == cpu_low, f"{r} cpu {cpu_low}")
    reads = {("x_plain" if k == "plain" else k): None if w is None else [hex(x) for x in w]
             for k, w in r.items() if not k.startswith("low")}
    return {"status": h["status_name"], "completed": done, "reads": reads,
            "x_low": {"cpu": [hex(w) for w in cpu_low], "dma": r["low"], "dma_gbl": r["low_gbl"]}}

# dma.status (0x5d0, qe-isa-research docs/hardware-dma-status-acquisition.md: source-region acquisition, result
# word at MURAM[base + 8]).  v210's external-hash statistics use the result as a MURAM pointer to the region's
# 64 bytes.  An offline task acquires a 64-byte DDR pattern twice and a second region once (dma.count 0x40, r27
# GBL); the host then reads MURAM at each result's low 24 bits.
REGION_PATTERN = DMA_PATTERN + 0x100
_REGION_CASES = ((0, 0x300), (0, 0x310), (0x40, 0x320))       # (pattern offset, result base)


def _region_case(n, offset, base):
    address = REGION_PATTERN + offset
    return ("    dma.count 0x40\n" + _const(27, GBL) + _const(10, address >> 32) + _const(11, address & 0xFFFFFFFF)
            + _const(8, DATA + base) + f"""    dma.status r10, r8, 0x8
    wait.cont region_done{n}
region_done{n}:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, {n + 1}
    memw.write.s0 0x1, r23, 0x1f0
""")


# Then v210's write-back: the first result word (0x20000000 | handle) as the MURAM side of a 64-byte dma.write
# to REGION_COPY, after the task changed the region's first word to 0x5a5a5a5a.
REGION_COPY = REGION_PATTERN + 0x100
_REGION_WRITEBACK = f"""    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x8, r23, 0x308
    li16 r1, 0x5a5a
    orhi16 r1, 0x5a5a
    memw.write.s0 0x1, r8, 0x0
""" + _const(27, GBL) + _const(10, REGION_COPY >> 32) + _const(11, REGION_COPY & 0xFFFFFFFF) + """    dma.count 0x40
    dma.write r10, r8, configured
    wait.cont region_written
region_written:
    lihi16 r23, 0x{hi:x}
    li16 r1, 0x99
    memw.write.s0 0x1, r23, 0x1f4
""".format(hi=DATA >> 16)
REGION_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 oh_entry {{encoding=b7}}
{BOOT}
oh_entry:
""" + "".join(_region_case(n, *case) for n, case in enumerate(_REGION_CASES)) + _REGION_WRITEBACK + """oh_park:
    park.cont oh_park
"""
REGION_WORDS = tuple((0x11000000 * (k + 1) + 0x010203 * k) & 0xFFFFFFFF for k in range(32))


def dma_region(board, lib):
    """REGION_IMAGE: dma.status result words and the MURAM contents they point at."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(REGION_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.wblock(REGION_PATTERN, list(REGION_WORDS), be=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.wblock(fman.fm(DATA + 0x300), [0xDEADBEEF] * 12, be=True)
    s.wblock(REGION_COPY, [0] * 16, be=True)
    s.w32(fman.fm(DATA + 0x1F4), 0, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F4), 0xFFFFFFFF, 0x99, timeout_s=0.1, be=True)
    s.delay(0.001)
    copy = s.rblock(REGION_COPY, 16, be=True)
    progress = s.r32(fman.fm(DATA + 0x1F0), be=True)
    results = s.rblock(fman.fm(DATA + 0x300), 12, be=True)
    h = board.run(s)
    runner.expect_ok(h, "dma_region")
    v = results.value or [0] * 12
    words = [v[4 * n + 2] for n in range(len(_REGION_CASES))]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    views = [s.rblock(fman.fm(w & 0xFFFFC0), 16, be=True) for w in words]
    fman.stop_offline(s, pid=0x03)
    h2 = board.run(s)
    runner.expect_ok(h2, "dma_region read-back")
    pattern = [list(REGION_WORDS[0:16]), list(REGION_WORDS[16:32])]
    seen = [view.value or [] for view in views]
    runner.check("dma_region: three results", progress.value == len(_REGION_CASES), f"{progress.value!r}")
    return {"status": h["status_name"], "results": [hex(w) for w in words],
            "muram_holds_region": [seen[0] == pattern[0], seen[1] == pattern[0], seen[2] == pattern[1]],
            "writeback": [hex(w) for w in (copy.value or [])[:4]],
            "x_views": [[hex(w) for w in view] for view in seen]}

# Task identity over a sequence of offline-port tasks.  Every task logs an event at entry and after one
# wait.cont: log[n] = task.info at DATA + 0x200 + 4n, kind[n] (1 entry, 2 after wait.cont) at DATA + 0x280 + 4n,
# n from the counter at DATA + 0x100; then it ends through the BMI release (0x5000c0).  FMBM_OFDNE = 1 sends any
# further task to oh_entry.  Board 2026-11-22: one task (TNUM 0; task.info 0x83000300 at entry, 0x03000300 after
# wait.cont), no redispatch after it ends.  Right after an Rx frame rig (match_frame_r4, parser/keygen/policer)
# the same enable ran two further tasks, one after the other (TNUMs 1, 2), whose IC held FD-like words
# (00ff0000 00012012 0000003c 00000004) and frame bytes; the run after that ran one again.  Not understood: kept
# as x_further_tasks / x_ic.
SEQ_EVENTS = 32
_SEQ_LOG = """    lihi16 r23, 0x{hi:x}
    memw.read.s0 0x1, r23, 0x100
    subi16 r1, {max} {{discard, publish}}
    cbrz14 seq_park
    lsl32 r2, r1, 2
    add32 r2, r2, r23
    addi16 r1, 1
    memw.write.s0 0x1, r23, 0x100
    task.info r3
    memw.write.s0 0x3, r2, 0x200
    li16 r3, {kind}
    memw.write.s0 0x3, r2, 0x280
{ic}"""
_SEQ_IC = "    lsl32 r2, r2, 2\n    sub32 r2, r2, r23\n    sub32 r2, r2, r23\n    sub32 r2, r2, r23\n" + "".join(
    f"    memw.read.s0 0x4, r26, {4 * k:#x}\n    memw.write.s0 0x4, r2, {0x300 + 4 * k:#x}\n" for k in range(4))
SEQ_IMAGE = f"""
    xfer14 reset {{{{encoding=b7}}}}
    xfer14 oh_entry {{{{encoding=b7}}}}
{BOOT}
oh_entry:
{_SEQ_LOG.format(hi=DATA >> 16, max=SEQ_EVENTS, kind=1, ic=_SEQ_IC)}    wait.cont seq_after
seq_after:
{_SEQ_LOG.format(hi=DATA >> 16, max=SEQ_EVENTS, kind=2, ic="")}    lihi16 r5, 0x50
    ori16 r5, 0xc0
    task.boundary preserve, r5
seq_park:
    park.cont seq_park
""".replace("{{", "{").replace("}}", "}")


def task_sequence(board, lib):
    """SEQ_IMAGE: the event log of the offline-port tasks one enable starts, and FMBM_PP after the reset."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(SEQ_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.wblock(fman.fm(DATA + 0x200), [0] * (2 * SEQ_EVENTS), be=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    pp = s.rblock(fman.fm(0x80104), 0x3F, be=True)          # FMBM_PP1..63 after the reset
    port = fman.fm(0x80000 + 0x03 * 0x1000)
    before = s.rblock(port + 0x200, 16, be=True), s.rblock(port + 0x400, 16, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.delay(0.01)
    count = s.r32(fman.fm(DATA + 0x100), be=True)
    out = s.rblock(fman.fm(DATA + 0x200), 2 * SEQ_EVENTS, be=True)
    ic = s.rblock(fman.fm(DATA + 0x300), 4 * SEQ_EVENTS, be=True)
    after = s.rblock(port + 0x200, 16, be=True), s.rblock(port + 0x400, 16, be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "task_sequence")
    n = min(count.value or 0, SEQ_EVENTS)
    v = out.value or [0] * (2 * SEQ_EVENTS)
    runner.check("task_sequence: a task ran", n > 0, f"{count.value!r}")
    events = [("entry" if v[SEQ_EVENTS + k] == 1 else "after_wait" if v[SEQ_EVENTS + k] == 2 else v[SEQ_EVENTS + k],
               v[k] & 0xFF, v[k] & 0xFF00FF00) for k in range(n)]
    words = lambda r: [None if w is None else hex(w) for w in (r.value or [])]
    icw = ic.value or [0] * (4 * SEQ_EVENTS)
    first = [e for e in events if e[1] == (events[0][1] if events else None)]
    return {"status": h["status_name"], "first_task": first, "x_further_tasks": events[len(first):],
            "x_ic": [[hex(w) for w in icw[4 * k:4 * k + 4]] for k in range(n) if events[k][0] == "entry"],
            "x_bmi_stats": [words(before[0]), words(after[0])], "x_qmi_port": [words(before[1]), words(after[1])],
            "pp_reset": {f"{k + 1:#x}": w for k, w in enumerate(pp.value or []) if w}}


def _kg_record(tag):
    return f"""    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r23, 0x100
    memw.read.s0 0x2, r23, 0x100
    addi16 r1, 0x1
    memw.write.s0 0x1, r23, 0x100
    lsl32 r2, r2, 8
""" + _const(24, KG_RECORDS) + "    add32 r2, r2, r24\n" + "".join(
        f"    memw.read.s0 0x4, r26, {4 * n:#x}\n    memw.write.s0 0x4, r2, {4 * n:#x}\n" for n in range(34)) + f"""\
    li16 r4, {tag:#x}
    memw.write.s0 0x4, r2, 0x88
    frame.base r4
    memw.write.s0 0x4, r2, 0x8c
""" + "".join(f"    memw.read.s0 0x4, r28, {4 * n:#x}\n    memw.write.s0 0x4, r2, {0x90 + 4 * n:#x}\n" for n in range(4)) + """\
    lihi16 r5, 0x50
    ori16 r5, 0xc0
    task.boundary preserve, r5
"""


KG_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_scheme {{encoding=b7}}
    xfer14 rx_default {{encoding=b7}}
{BOOT}
rx_scheme:
{_kg_record(1)}
rx_default:
{_kg_record(2)}
"""
KG_SCHEME_WORDS = ("mode", "ekfc", "ekdv", "bmch", "bmcl", "fqb", "hc", "ppc") + tuple(f"gec{n}" for n in range(8)) + (
    "spc", "dv0", "dv1", "ccbs", "mv", "om", "vsp")
KG_FIVE_TUPLE = 0x001C0006                      # IPSRC_1, IPDST_1, PTYPE_1, L4PSRC, L4PDST (N8)
KG_LCV = {0: 0x80000000, 5: 0x20000000, 6: 0x10000000, 10: 0x08000000, 11: 0x04000000}   # HXS -> line-up mask


def _kg_scheme(n, **fields):
    words = dict.fromkeys(KG_SCHEME_WORDS, 0)
    words.update(bmcl=0xFFFFFFFF, mode=0x80000001, ppc=0x10000000, vsp=0x80000000)
    words.update(fields)
    return [(0x100 + 4 * k, words[name]) for k, name in enumerate(KG_SCHEME_WORDS)] + [(0x1FC, 1 << 31 | n << 16 | 0x80 << 8)]


def _kg_partition(sp, cpp=0):
    return [(0x100, sp), (0x104, cpp), (0x1FC, 1 << 31 | 2 << 24 | 0xC0 << 8 | RX_PARSE)]


def _kg_plans(group, entries):
    return [(0x100 + 4 * k, w) for k, w in enumerate(entries)] + [(0x1FC, 1 << 31 | 1 << 24 | group << 16 | 0xFF << 8)]


def keygen_variants():
    """(name, FMBM_RFPNE, KeyGen register writes after FMKG_GCR).  The first three are N8's schemes (N8 wrote
    BMCL = 0 and VSP = 0); the others exercise distribution values, generic extracts and indirect selection."""
    n8 = dict(bmcl=0, hc=0x80FFFFFF, vsp=0)
    distribution = dict(
        ekfc=KG_FIVE_TUPLE, ekdv=2 << 18 | 3 << 16 | 1 << 8, dv0=0xCAFEF00D, dv1=0xAABBCCDD, fqb=0x4000,
        hc=8 << 24 | 0x0003FC, ppc=0x0F << 16 | 2 << 12 | 0x40, vsp=3 << 24 | 0x07 << 12 | 0x08,
        gec0=1 << 31 | 16 << 24 | 0xFF << 16 | 1 << 15 | 0x40 << 8,            # OR: frame byte 0, rotate 16
        gec1=1 << 31 | 5 << 24 | 0xF0 << 16 | 0x40 << 8 | 6,                    # MAC SA, last byte & 0xf0
        gec2=1 << 31 | 7 << 24 | 0xFF << 16 | 0x0B << 8 | 12,                   # IPv4 src + dst, validated
        gec3=1 << 31 | 2 << 29 | 1 << 24 | 0xFF << 16 | 0x40 << 8 | 60,          # 2 bytes at 60 (EOF unless parsed)
        bmch=0x22 << 26 | 1 << 16 | 0x3F << 20 | 0x3F << 10 | 0x3F << 4, bmcl=0x0FFFFFFF)   # GEC2 byte 1 & 0x0f
    indirect = [(n, dict(mode=0x88000001, mv=mv, fqb=fqb, ccbs=0x24000000, hc=0))
                for n, mv, fqb in ((1, 0x24000000, 0x111), (2, 0x18000000, 0x222), (3, 0x80000000, 0x333))]
    return [
        ("five-tuple", 0x480100, _kg_partition(0x80000000) + _kg_scheme(0, ekfc=KG_FIVE_TUPLE, **n8)),
        ("five-tuple-sym", 0x480100, _kg_partition(0x80000000) + _kg_scheme(0, ekfc=KG_FIVE_TUPLE, **dict(n8, hc=0xC0FFFFFF))),
        ("port-mac-type", 0x480100, _kg_partition(0x80000000) + _kg_scheme(0, ekfc=0xE4000000, **n8)),
        ("distribution", 0x480100, [(0x048, 0x55667788)] + _kg_partition(0x80000000) + _kg_scheme(0, **distribution)),
        ("indirect-ccen", 0x480200, _kg_partition(0x70000000) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + sum((_kg_scheme(n, **kw) for n, kw in indirect), [])),
        ("no-match", 0x480000, _kg_partition(0x40000000) + _kg_plans(0, [0xFFFFFFFF] * 8) + _kg_scheme(1, **indirect[0][1])),
    ]


def _kg_predict(rfpne, writes, frame):
    """fman_emu.parser + fman_emu.keygen on one frame with the probe's configuration: (IC bytes, tag)."""
    from fman_emu.parser import parse, CTPID_RESET
    from fman_emu.hw import gross_sum
    from fman_emu.keygen import KeyGen
    kg = KeyGen()
    kg.write32(0x000, 0x80000002)
    for off, val in writes:
        kg.write32(off, val)
    config = [0] * 32
    for hxs, mask in KG_LCV.items():
        config[2 * hxs + 1] = mask
    pr = bytearray((RX_PARSE << 24).to_bytes(4, "big") + bytes(12) + b"\xff" * 16)
    pr[0x0A:0x0C] = gross_sum(frame).to_bytes(2, "big")
    st, _ = parse(frame, pr, 0, 0, config, CTPID_RESET)
    ic = bytearray(0x88)
    ic[0x08:0x0C] = len(frame).to_bytes(4, "big")
    ic[0x0C:0x10] = st.to_bytes(4, "big")
    ic[0x10:0x14] = KG_RFQID.to_bytes(4, "big")
    ic[0x18:0x1C] = (0x21C00).to_bytes(4, "big")
    ic[0x1C:0x20] = (rfpne & 0xFFFFFF).to_bytes(4, "big")
    ic[0x20:0x40] = pr
    nxt, _, _, _ = kg.process(rfpne & 0xFFFF, RX_PARSE, ic, frame)
    return bytes(ic), 1 if nxt == 1 else 2 if nxt == 2 else nxt


def _kg_fields(ic, tag):
    """What KeyGen writes, from an IC image: FD status, ICAD, CCBASE, KS + HPNIA, and hash + key when KS > 0."""
    ks = ic[0x1C]
    return {"tag": tag, "status_icad_ccbase_ks": ic[0x0C:0x20].hex(),
            "hash": ic[0x48:0x50].hex() if ks else None, "key": ic[0x50:0x50 + ks].hex() if ks else None}


def keygen_result(board, lib):
    """KeyGen: per variant (keygen_variants) the lab frame set through the parser and KeyGen on Rx port 0x10; per
    frame the IC fields KeyGen writes and which NIA (scheme or default) the frame reached."""
    runner, fman = lib.runner, lib.fman
    frames = parser_frames()
    content = fman.BMAN + fman.B_POOL_CONTENT + 4 * BPID
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(KG_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    seeded = s.r32(content, be=True)
    port_mem = fman.fm(0x80000 + RX_PARSE * 0x1000 + 0x800)
    pcac = fman.fm(0x80000 + RX_PARSE * 0x1000 + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)                       # FMPR_RPIMAC: PEN
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    config = [0] * 32
    for hxs, mask in KG_LCV.items():
        config[2 * hxs + 1] = mask
    s.wblock(port_mem, config, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "keygen_result rig")
    out, predicted, raw_hash_ok = {}, {}, {}
    for name, rfpne, writes in keygen_variants():
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        s.w32(fman.fm(KG), 0x80000002, be=True)              # FMKG_GCR: EN, DEFNIA = action 2
        for off, val in writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 1 << 31, 0, timeout_s=0.01, be=True, fatal=True)
        ar = s.r32(fman.fm(KG + 0x1FC), be=True)
        s.w32(fman.fm(0x80000 + RX_PARSE * 0x1000 + 0x028), rfpne, be=True)   # FMBM_RFPNE
        h = board.run(s)
        runner.expect_ok(h, f"keygen_result {name} setup")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame) for _, frame in frames], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        count = s.r32(fman.fm(DATA + 0x100), be=True)
        raw = s.rblock(fman.fm(KG_RECORDS), KG_MAX * 0x40, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_result {name} read")
        n = min(count.value or 0, KG_MAX)
        words = raw.value or [0] * (KG_MAX * 0x40)
        records = [words[0x40 * k:0x40 * k + 0x40] for k in range(n)]
        got = {}
        for fname, frame in frames:
            hit = None
            for rec in records:
                window = b"".join(w.to_bytes(4, "big") for w in rec[0x24:0x28])
                at = (rec[0x23] & 0xFF)
                k = max(0, min(16, len(frame) - at))
                if k and window[:k] == frame[at:at + k]:
                    hit = rec
                    break
            if hit is None:
                got[fname] = None
                continue
            ic = b"".join(w.to_bytes(4, "big") for w in hit[:0x22])
            got[fname] = dict(_kg_fields(ic, hit[0x22]), x_head=ic[0:0x0C].hex(), x_timestamp=ic[0x40:0x48].hex())
            if got[fname]["key"]:
                raw_hash_ok[(name, fname)] = int(got[fname]["hash"], 16) == _kg_fmd_crc(bytes.fromhex(got[fname]["key"]))
        out[name] = {"frames": got, "ar_after": ar.value}
        predicted[name] = {fname: _kg_fields(*_kg_predict(rfpne, writes, frame)) for fname, frame in frames}
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    s.w32(fman.fm(KG), 0, be=True)
    _pr_down(s, fman)
    left = s.r32(content, be=True)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h = board.run(s)
    runner.expect_ok(h, "keygen_result teardown")
    missing = [(v, f) for v, rec in out.items() for f, r in rec["frames"].items() if r is None]
    runner.check("keygen_result: every frame of every variant produced a record", not missing, str(missing[:6]))
    five = out["five-tuple"]["frames"]
    runner.check("keygen_result: N8 five-tuple: scheme NIA for every frame, IC+0x1c = 0x0d480100 for IPv4/UDP",
                 all(r and r["tag"] == 1 for r in five.values()) and five["ipv4-udp"]
                 and five["ipv4-udp"]["status_icad_ccbase_ks"][32:40] == "0d480100", str(five.get("ipv4-udp")))
    pmt = out["port-mac-type"]["frames"]
    runner.check("keygen_result: N8 port+MAC+type with BMCL = 0: PORTID key byte 0x00",
                 all(r and r["key"] and r["key"][:2] == "00" for r in pmt.values()))
    symmetric = {(v, f) for v, f in raw_hash_ok if v != "five-tuple-sym"}
    runner.check("keygen_result: hash = FMD CRC-64 (reflected ECMA-182, init all ones) of the recorded key",
                 symmetric and all(raw_hash_ok[k] for k in symmetric),
                 str([k for k in symmetric if not raw_hash_ok[k]][:6]))
    differ = {(v, f): (r, predicted[v][f]) for v, rec in out.items() for f, r in rec["frames"].items()
              if r and {k: r[k] for k in predicted[v][f]} != predicted[v][f]}
    runner.check("keygen_result: KeyGen's IC fields and next action equal fman_emu.keygen's", not differ,
                 str(list(differ.items())[:3]))
    return {"status": h["status_name"], "variants": out, "pool": [seeded.value, left.value]}


def _kg_fmd_crc(data):
    """Bit-by-bit FMD crc64_compute (fman-dkms sdk_fman Pcd/crc64.h), written separately from fman_emu.keygen."""
    crc = (1 << 64) - 1
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xC96C5795D7870F42 if crc & 1 else 0)
    return crc


# Policer after the hard parser: Rx port 0x10 as in parser_result, FMBM_RFPNE = a Policer NIA; profile actions GREEN,
# YELLOW, RED = controller actions 1, 2, 3 (record tags), FMPL_GCR[DEFNIA] = action 4.  Record n at PL_RECORDS +
# 0x80 * n: IC 0x00..0x3f, tag, frame.base, the four words at the frame window.  The host writes the Policer through
# FMPL_PE* / FMPL_PAR; the same writes configure fman_emu.policer for the prediction.
PL, PL_RECORDS, PL_MAX = 0xC0000, DATA + 0x400, 24
PL_GCR = 0xE0000004                             # EN, STEN, DAR (no auto refresh: bucket words stay as written), DEFNIA 4
PL_WORDS = ("mode", "gnia", "ynia", "rnia", "cir", "cbs", "pir", "pbs", "lts", "cts", "pts", "gpc", "ypc", "rpc",
            "rypc", "rrpc")
PL_REGS = (0x020, 0x024, 0x028, 0x02C, 0x030, 0x034, 0x008, 0x014, 0x104)   # RPC YPC RRPC RYPC TPC FLMC EVR EEVR UPCR
PL_RESET_REGS = (0x000, 0x004, 0x008, 0x014, 0x08C, 0x104, 0x200)


def _pl_record(tag):
    return f"""    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r23, 0x100
    memw.read.s0 0x2, r23, 0x100
    addi16 r1, 0x1
    memw.write.s0 0x1, r23, 0x100
    lsl32 r2, r2, 7
""" + _const(24, PL_RECORDS) + "    add32 r2, r2, r24\n" + "".join(
        f"    memw.read.s0 0x4, r26, {4 * n:#x}\n    memw.write.s0 0x4, r2, {4 * n:#x}\n" for n in range(16)) + f"""\
    li16 r4, {tag:#x}
    memw.write.s0 0x4, r2, 0x40
    frame.base r4
    memw.write.s0 0x4, r2, 0x44
""" + "".join(f"    memw.read.s0 0x4, r28, {4 * n:#x}\n    memw.write.s0 0x4, r2, {0x48 + 4 * n:#x}\n" for n in range(4)) + """\
    lihi16 r5, 0x50
    ori16 r5, 0xc0
    task.boundary preserve, r5
"""


PL_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_green {{encoding=b7}}
    xfer14 rx_yellow {{encoding=b7}}
    xfer14 rx_red {{encoding=b7}}
    xfer14 rx_default {{encoding=b7}}
{BOOT}
rx_green:
{_pl_record(1)}
rx_yellow:
{_pl_record(2)}
rx_red:
{_pl_record(3)}
rx_default:
{_pl_record(4)}
"""


def _pl_profile(n, **fields):
    """FMPL_PE* writes and an atomic write of every word of profile n; actions 1/2/3 unless given."""
    words = dict.fromkeys(PL_WORDS, 0)
    words.update(gnia=0x80000001, ynia=0x80000002, rnia=0x80000003)
    words.update(fields)
    return [(0x090 + 4 * k, words[name]) for k, name in enumerate(PL_WORDS)] + [(0x08C, 1 << 31 | n << 16 | 0xFFFF)]


def policer_variants():
    """(name, FMBM_RFCA COLOR, FMBM_RFPNE, profiles read back, Policer writes after the per-variant clears).
    Rates are 0 except in "refill", so colours do not depend on when frames arrive."""
    pi, blind, pkt, r2698, r4115 = 1 << 31, 1 << 30, 1 << 23, 1 << 28, 2 << 28
    full = dict(cts=0xFFFFFFFF, pts=0xFFFFFFFF)
    pmr16 = 0x200 + 4 * RX_PARSE
    absolute = [(0x200, 0), (pmr16, 0)]
    return [
        ("uninit", 0, 0x4C8005, [5], absolute),
        ("mapped-aware-yellow", 1, 0x4C0003, [0x43],
         [(0x200, 0), (pmr16, 1 << 31 | 2 << 16 | 0x40)] + _pl_profile(0x43, mode=pi)),
        ("dpmr-blind-red", 0, 0x4C0003, [0x77], [(0x200, 0x77), (pmr16, 2 << 16 | 0x40)]
         + _pl_profile(0x77, mode=pi | blind | 2 << 26)),
        ("override-kept", 3, 0x4C8010, [0x10], absolute + _pl_profile(0x10, mode=pi | 3 << 24)),
        ("rfc2698-packet", 0, 0x4C8020, [0x20], absolute + _pl_profile(0x20, mode=pi | blind | r2698 | pkt, cbs=3, pbs=8,
                                                                       **full)),
        ("rfc4115-packet", 0, 0x4C8021, [0x21], absolute + _pl_profile(0x21, mode=pi | blind | r4115 | pkt, cbs=3, pbs=4,
                                                                       **full)),
        ("rfc2698-aware-byte-l3", 0, 0x4C8022, [0x22],
         absolute + _pl_profile(0x22, mode=pi | r2698 | 0xB << 12 | 1 << 10, cbs=300, pbs=1200, **full)),
        ("refill", 0, 0x4C8023, [0x23], absolute + _pl_profile(0x23, mode=pi | blind | r2698 | pkt | 0x10 << 16,
                                                               cir=0xFFFFFFFF, pir=0xFFFFFFFF, cbs=1, pbs=1, **full)),
        ("concat", 0, 0x4C8030, [0x30, 0x31], absolute
         + _pl_profile(0x30, mode=pi | blind | 1 << 26, ynia=0x80000000 | 0x4C8031)
         + _pl_profile(0x31, mode=pi | r2698 | pkt, cbs=2, pbs=6, **full)),
    ]


PL_CLEARS = [(off, 0) for off in PL_REGS[:6]] + [(0x008, 0xFFFFFFFF), (0x014, 0xFFFFFFFF), (0x104, 1 << 31)]


def _pl_predict(color, rfpne, profiles, writes, frames, state):
    """fman_emu.parser + fman_emu.policer over the frame set in order: per frame (tag, FD status), then the
    registers PL_REGS and the profiles as the probe reads them (LTS separately: it holds a timestamp).
    `state` carries FMPL_UPCR from variant to variant, as the hardware keeps it (writing CAP clears only CAP)."""
    from fman_emu.parser import parse
    from fman_emu.hw import gross_sum
    from fman_emu.policer import Policer
    pl = Policer()
    pl.regs[0x104] = state.get("upcr", 0)
    pl.write32(0x000, PL_GCR)
    for off, val in PL_CLEARS + writes:
        pl.write32(off, val)
    out = {}
    for k, (name, frame) in enumerate(frames):
        pr = bytearray((RX_PARSE << 24).to_bytes(4, "big") + bytes(12) + b"\xff" * 16)
        pr[0x0A:0x0C] = gross_sum(frame).to_bytes(2, "big")
        st, _ = parse(frame, pr)
        ic = bytearray(0x40)
        ic[0x08:0x0C] = len(frame).to_bytes(4, "big")
        ic[0x0C:0x10] = (st | color << 10).to_bytes(4, "big")
        ic[0x20:0x40] = pr
        nia, steps = rfpne & 0xFFFF, 0
        while True:                               # profile concatenation (fman_emu.hw._nia's loop)
            nxt, _, _ = pl.process(nia, RX_PARSE, ic, (k + 1) << 20)
            steps += 1
            if nxt & 0x7F0000 != 0x4C0000 or steps > 8:
                break
            nia = nxt & 0xFFFF
        out[name] = [nxt, int.from_bytes(ic[0x0C:0x10], "big")]
    regs = [pl.read32(off) for off in PL_REGS]
    state["upcr"] = pl.regs.get(0x104, 0)
    entries = {}
    for n in profiles:
        pl.write32(0x08C, 1 << 31 | 1 << 30 | n << 16)
        entries[n] = [pl.read32(0x090 + 4 * k) for k in range(16)]
    return out, regs, entries


def policer_result(board, lib):
    """Policer: per variant (policer_variants) the lab frame set through the parser and the Policer on Rx port 0x10,
    in send order; per frame the profile action reached and the FD status (FCL, IPP, FLM); then the global counters,
    event and capture registers and the profiles' words (FMPL_PAR atomic read).  Also the register values after
    the FMan reset and the writable FMPL_DPMR/FMPL_PMRn bits."""
    from fman_emu.policer import Policer
    runner, fman = lib.runner, lib.fman
    frames = parser_frames()
    names = [name for name, _ in frames]
    content = fman.BMAN + fman.B_POOL_CONTENT + 4 * BPID
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    reset_regs = [s.r32(fman.fm(PL + off), be=True) for off in PL_RESET_REGS]
    upcr_start = s.r32(fman.fm(PL + 0x104), be=True)      # FMPL_UPCR after the FMan reset (board: 0); seeds the prediction
    fman.iram_load(s, words_of(PL_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(PL), 0, be=True)                                         # disabled while it is set up
    s.wblock(fman.fm(PL + 0x200), [0xFFFFFFFF] * 64, be=True)             # FMPL_DPMR, FMPL_PMR1..63
    mapping = s.rblock(fman.fm(PL + 0x200), 64, be=True)
    s.wblock(fman.fm(PL + 0x200), [0] * 64, be=True)
    s.wblock(fman.fm(PL + 0x090), [0] * 16, be=True)                       # PSI: every profile all zeros
    s.w32(fman.fm(PL + 0x08C), 0xA000FFFF, be=True)
    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.01, be=True, fatal=True)
    s.w32(fman.fm(PL), PL_GCR, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    seeded = s.r32(content, be=True)
    pcac = fman.fm(0x80000 + RX_PARSE * 0x1000 + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)                                    # FMPR_RPIMAC: PEN
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(fman.fm(0x80000 + RX_PARSE * 0x1000 + 0x800), [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "policer_result rig")
    model = Policer()
    model_reset = [model.read32(off) for off in PL_RESET_REGS]
    for k in range(64):
        model.write32(0x200 + 4 * k, 0xFFFFFFFF)
    model_mapping = [model.read32(0x200 + 4 * k) for k in range(64)]
    out, predicted = {}, {}
    start = upcr_start.value or 0
    predict_state = {"upcr": start}
    for name, color, rfpne, profiles, writes in policer_variants():
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        for off, val in PL_CLEARS + writes:
            s.w32(fman.fm(PL + off), val, be=True)
            if off == 0x08C:
                s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.01, be=True, fatal=True)
        s.w32(fman.fm(0x80000 + RX_PARSE * 0x1000 + 0x024), 0x803C0000 | color << 26, be=True)   # FMBM_RFCA COLOR
        s.w32(fman.fm(0x80000 + RX_PARSE * 0x1000 + 0x028), rfpne, be=True)                    # FMBM_RFPNE
        h = board.run(s)
        runner.expect_ok(h, f"policer_result {name} setup")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame) for _, frame in frames], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        count = s.r32(fman.fm(DATA + 0x100), be=True)
        raw = s.rblock(fman.fm(PL_RECORDS), PL_MAX * 0x20, be=True)
        regs = [s.r32(fman.fm(PL + off), be=True) for off in PL_REGS]
        entries = {}
        for n in profiles:
            s.w32(fman.fm(PL + 0x08C), 1 << 31 | 1 << 30 | n << 16, be=True)
            s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.01, be=True, fatal=True)
            entries[n] = s.rblock(fman.fm(PL + 0x090), 16, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_result {name} read")
        n = min(count.value or 0, PL_MAX)
        words = raw.value or [0] * (PL_MAX * 0x20)
        records = [words[0x20 * k:0x20 * k + 0x20] for k in range(n)]
        got, order = {}, []
        for rec in records:
            window = b"".join(w.to_bytes(4, "big") for w in rec[18:22])
            at = (rec[17] & 0xFF)
            hit = None
            for fname, frame in frames:
                k = max(0, min(16, len(frame) - at))
                if k and window[:k] == frame[at:at + k] and fname not in got:
                    hit = fname
                    break
            order.append(hit)
            if hit:
                got[hit] = [rec[16], rec[3]]
        profile_words = {f"{p:#04x}": [w for i, w in enumerate(entries[p].value or [0] * 16) if i != 8] for p in profiles}
        out[name] = {"frames": {f: got.get(f) for f in names}, "order": order, "regs": [r.value for r in regs],
                     "profiles": profile_words,
                     "x_lts": {f"{p:#04x}": (entries[p].value or [0] * 16)[8] for p in profiles}}
        frames_p, regs_p, entries_p = _pl_predict(color, rfpne, profiles, writes, frames, predict_state)
        predicted[name] = {"frames": frames_p, "regs": regs_p,
                           "profiles": {f"{p:#04x}": [w for i, w in enumerate(e) if i != 8] for p, e in entries_p.items()}}
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    s.w32(fman.fm(PL), 0, be=True)
    _pr_down(s, fman)
    left = s.r32(content, be=True)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h = board.run(s)
    runner.expect_ok(h, "policer_result teardown")
    par = PL_RESET_REGS.index(0x08C)                 # board: an FMan reset leaves FMPL_PAR (0x2000ffff after a SoC reset)
    runner.check("policer_result: register values after the FMan reset equal fman_emu.policer's (FMPL_PAR not compared)",
                 [r.value for i, r in enumerate(reset_regs) if i != par] == [v for i, v in enumerate(model_reset) if i != par],
                 str([hex(r.value or 0) for r in reset_regs]))
    runner.check("policer_result: writable FMPL_DPMR/FMPL_PMRn bits (board: PMR2..0xd, 0x10, 0x11)",
                 mapping.value == model_mapping, str([hex(w) for w in (mapping.value or [])]))
    disorder = {v: rec["order"] for v, rec in out.items() if rec["order"] != names}
    runner.check("policer_result: every variant recorded exactly the frame set, in send order (metering depends on it)",
                 not disorder, str(list(disorder.items())[:2]))
    uninit = out["uninit"]
    runner.check("policer_result: uninitialised profile: DEFNIA, FD status IPP, EEVR[IEE], UPCR = CAP | PoID | PMO | 5 "
                 "(RM 5.11.4.33.1)",
                 all(r and r[0] == 4 and r[1] & 0x200 for r in uninit["frames"].values())
                 and uninit["regs"][7] & 1 << 30 and uninit["regs"][8] == 1 << 31 | RX_PARSE << 16 | 0x8000 | 5,
                 str(uninit["regs"]))
    yellow = out["mapped-aware-yellow"]["frames"]
    runner.check("policer_result: FMBM_RFCA[COLOR] is the pre-colour (RM 5.5.4.5.10) and FMPL_PMR16 maps profile 3 to 0x43",
                 all(r and r[0] == 2 and r[1] >> 10 & 3 == 1 for r in yellow.values()), str(yellow.get("ipv4-udp")))
    differ = {v: (out[v][k], predicted[v][k]) for v in out for k in ("frames", "regs", "profiles")
              if out[v][k] != predicted[v][k]}
    runner.check("policer_result: actions, FD status, counters and profile words equal fman_emu.policer's", not differ,
                 str(list(differ.items())[:2]))
    return {"status": h["status_name"], "reset_regs": [r.value for i, r in enumerate(reset_regs) if i != par],
            "x_par_after_fman_reset": reset_regs[par].value, "x_upcr_start": upcr_start.value, "mapping": mapping.value,
            "variants": out, "pool": [seeded.value, left.value]}

# Unaligned direct-memory accesses.  Ordinary register r23 = DATA: stores at odd / 2-mod-4 / 4-mod-8 /
# 2-mod-8 addresses into a host byte pattern at DATA + 0x200, loads from DATA + 0x280 at the same misalignments
# (results stored aligned at DATA + 0x300).  Then the IC window (r26): the task copies the pattern at
# DATA + 0x280 to IC + 0x80 with aligned word moves, does a misaligned word and double store there and two
# misaligned loads (results at DATA + 0x320), and copies IC + 0x80..0xbf back to DATA + 0x340.
_ALIGN_STORES = (("memh", 0x201, 0xA1A2, None), ("memw", 0x212, 0xB1B2B3B4, None), ("memw", 0x221, 0xC1C2C3C4, None),
                 ("memd", 0x234, 0xD1D2D3D4, 0xD5D6D7D8), ("memd", 0x242, 0xE1E2E3E4, 0xE5E6E7E8),
                 ("memb", 0x253, 0xF1, None))
_ALIGN_LOADS = (("memh", 0x281, 0x300), ("memw", 0x292, 0x304), ("memw", 0x2A1, 0x308), ("memd", 0x2B4, 0x310),
                ("memd", 0x2C2, 0x318))


def _align_body():
    out = ""
    for m, at, hi, lo in _ALIGN_STORES:
        out += _const(2, hi) + (_const(3, lo) if lo is not None else "") + f"    {m}.write.s0 0x2, r23, {at:#x}\n"
    for m, at, to in _ALIGN_LOADS:
        out += f"    {m}.read.s0 0x4, r23, {at:#x}\n" + (
            f"    memd.write.s0 0x4, r23, {to:#x}\n" if m == "memd" else f"    memw.write.s0 0x4, r23, {to:#x}\n")
    out += "".join(f"    memw.read.s0 0x4, r23, {0x280 + 4 * n:#x}\n    memw.write.s0 0x4, r26, {0x80 + 4 * n:#x}\n"
                   for n in range(16))
    out += _const(2, 0x91929394) + "    memw.write.s0 0x2, r26, 0x92\n"
    out += _const(2, 0xA1A2A3A4) + _const(3, 0xA5A6A7A8) + "    memd.write.s0 0x2, r26, 0xa4\n"
    out += "    memw.read.s0 0x4, r26, 0x86\n    memw.write.s0 0x4, r23, 0x320\n"
    out += "    memd.read.s0 0x4, r26, 0xb4\n    memd.write.s0 0x4, r23, 0x328\n"
    out += "".join(f"    memw.read.s0 0x4, r26, {0x80 + 4 * n:#x}\n    memw.write.s0 0x4, r23, {0x340 + 4 * n:#x}\n"
                   for n in range(16))
    return out


ALIGN_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 oh_entry {{encoding=b7}}
{BOOT}
oh_entry:
    lihi16 r23, 0x{DATA >> 16:x}
{_align_body()}    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
oh_park:
    park.cont oh_park
"""


def _align_run(board, lib, ofca):
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(ALIGN_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.wblock(fman.fm(DATA + 0x200), [int.from_bytes(bytes(range(4 * n, 4 * n + 4)), "big") for n in range(64)],
             be=True)
    s.wblock(fman.fm(DATA + 0x300), [0xDEADBEEF] * 48, be=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    if ofca is not None:
        s.w32(fman.fm(0x83000 + 0x018), ofca, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    done = s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.1, be=True)
    out = s.rblock(fman.fm(DATA + 0x200), 0x60, be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    name = f"mem_alignment[OFCA {'reset' if ofca is None else hex(ofca)}]"
    runner.expect_ok(h, name)
    runner.check(f"{name}: the task finished", bool(done.value and done.value["ok"]), f"{done.value!r}")
    raw = b"".join(w.to_bytes(4, "big") for w in (out.value or [0] * 0x60))
    pattern = bytes(range(0x100))
    stores = {}
    for m, at, hi, lo in _ALIGN_STORES:
        row = (at - 0x200) & ~0xF
        stores[f"{m}@{at:#x}"] = [f"{row + k:#x}:{raw[row + k]:02x}" for k in range(16)
                                  if raw[row + k] != pattern[row + k]]
    loads = {f"{m}@{at:#x}": raw[to - 0x200:to - 0x200 + (8 if m == "memd" else 4)].hex() for m, at, to in _ALIGN_LOADS}
    ic = raw[0x140:0x180]
    loads["ic_memw@0x86"], loads["ic_memd@0xb4"] = raw[0x120:0x124].hex(), raw[0x128:0x130].hex()
    return {"status": h["status_name"], "stores": stores,
            "ic_stores": [f"{0x80 + k:#x}:{ic[k]:02x}" for k in range(0x40) if ic[k] != pattern[0x80 + k]],
            "loads": loads}


ALIGN_FCA = (None, 0x00080000, 0x00000000, 0x80340000)     # reset (0x803c0000), MA alone, none, reset less MA


def mem_alignment(board, lib):
    """Misaligned memh/memw/memd stores and loads through an ordinary register and through r26 (ALIGN_IMAGE)
    under FMBM_OFCA values ALIGN_FCA: which bytes a store changes and which bytes a load returns."""
    runner = lib.runner
    out = {("reset" if f is None else f"{f:#010x}"): _align_run(board, lib, f) for f in ALIGN_FCA}
    exact = out["reset"]["stores"]["memw@0x212"] == ["0x12:b1", "0x13:b2", "0x14:b3", "0x15:b4"]
    aligned = out["0x00000000"]["stores"]["memw@0x212"] == ["0x10:b1", "0x11:b2", "0x12:b3", "0x13:b4"]
    runner.check("mem_alignment: OFCA MA set: a word store at 2 mod 4 lands there (board 2026-11-23)", exact,
                 str(out["reset"]["stores"]))
    runner.check("mem_alignment: OFCA MA clear: the store aligns down (board 2026-11-23)", aligned,
                 str(out["0x00000000"]["stores"]))
    return out

# FMBM_OFCA DEAS and the external address of a dma.read: r18 = DEAS_B, r19 = DEAS_A (r18's low byte is 0).  With
# the 40-bit pair the read returns the words at DEAS_A, with the first register alone those at DEAS_B.  Both are
# low DDR, so neither reading touches non-memory (a controller DMA to non-memory hangs the FMan DMA until a SoC
# reset: board 2026-11-23).
DEAS_A, DEAS_B = 0xA040_0000, 0xA040_0100
DEAS_WORDS = {DEAS_A: (0x13579BDF, 0x2468ACE0), DEAS_B: (0x0BADF00D, 0x5EEDFACE)}
DEAS_FCA = (None, 0x00080000, 0x00040000, 0x00000000)
DEAS_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 oh_entry {{encoding=b7}}
{BOOT}
oh_entry:
""" + _const(18, DEAS_B) + _const(19, DEAS_A) + _const(8, DATA + 0x200) + _const(27, GBL) + f"""    dma.read r18, r8, 8, 0x0
    wait.cont deas_done
deas_done:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
oh_park:
    park.cont oh_park
"""


def dma_deas(board, lib):
    """A dma.read with r18:r19 = DEAS_B:DEAS_A under FMBM_OFCA values DEAS_FCA: which address the controller reads."""
    runner, fman = lib.runner, lib.fman
    out = {}
    for ofca in DEAS_FCA:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(DEAS_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        for address, words in DEAS_WORDS.items():
            s.wblock(address, list(words), be=True)
        s.wblock(fman.fm(DATA + 0x200), [0xDEADBEEF] * 2, be=True)
        s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
        if ofca is not None:
            s.w32(fman.fm(0x83000 + 0x018), ofca, be=True)
        fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
        done = s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.1, be=True)
        got = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
        fman.stop_offline(s, pid=0x03)
        h = board.run(s)
        key = "reset" if ofca is None else f"{ofca:#010x}"
        runner.expect_ok(h, f"dma_deas[{key}]")
        runner.check(f"dma_deas[{key}]: the read finished", bool(done.value and done.value["ok"]), f"{done.value!r}")
        words = tuple(got.value or ())
        out[key] = next((f"{a:#x}" for a, w in DEAS_WORDS.items() if w == words), [hex(w) for w in words])
    runner.check("dma_deas: DEAS set reads the pair's address, DEAS clear the first register's (board 2026-11-23)",
                 out == {"reset": f"{DEAS_A:#x}", "0x00080000": f"{DEAS_B:#x}", "0x00040000": f"{DEAS_A:#x}",
                         "0x00000000": f"{DEAS_B:#x}"}, str(out))
    return out


# ---- dma_count_boundaries & r28_alignment_spid (board 2026-12-11) -------------------------------------
def _dma_cfg_step(dst_off, label):
    return (
        _const(27, GBL) + _const(10, DMA_PATTERN >> 32) + _const(11, DMA_PATTERN & 0xFFFFFFFF)
        + _const(8, DATA + dst_off)
        + f"    dma.read r10, r8, configured\n    wait.cont {label}\n{label}:\n"
    )


DMA_COUNT_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
    xfer14 act2 {{encoding=b7}}
{BOOT}
act1:
{_dma_cfg_step(0x180, "dc_s0")}
    dma.count 0x4
{_dma_cfg_step(0x1C0, "dc_s1")}
{_dma_cfg_step(0x200, "dc_s2")}
    dma.count 0x4
{_const(1, 0x00000002)}    task.set_end_nia 0x9, r1
    task.redispatch

act2:
{_dma_cfg_step(0x220, "dc_s3")}
    dma.count 0x4
    task.set_cont dc_retrig
    task.retrigger
    task.handoff

dc_retrig:
{_dma_cfg_step(0x240, "dc_s4")}
    task.info r2
    lsl32 r2, r2, 25
    lsr32 r2, r2, 1
    lihi16 r11, 0xc
    ori16 r11, 0x3078
    unit12.store32 r2, r11
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
    dma.count 0x4
    park.cont dc_parked

dc_parked:
{_dma_cfg_step(0x260, "dc_done")}
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 2
    memw.write.s0 0x1, r23, 0x1f0
dc_end:
    park.cont dc_end
"""


def dma_count_boundaries(board, lib):
    """Configured DMA length at initial task entry and after wait.cont, task.redispatch,
    task.retrigger+task.handoff, and park.cont (board 2026-12-11: resets to 1 byte at every stage start)."""
    runner, fman = lib.runner, lib.fman
    pat = [0x11223344, 0x55667788, 0x99AABBCC, 0xDDEEFF00]
    slots = [("at_entry", 0x180), ("explicit_4", 0x1C0), ("after_wait", 0x200),
             ("after_redispatch", 0x220), ("after_retrigger", 0x240), ("after_park", 0x260)]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(DMA_COUNT_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(EXTC), 0x00FF0000, be=True)
    s.wblock(DMA_PATTERN, pat, be=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    for _, off in slots:
        s.wblock(fman.fm(DATA + off), [0xAAAAAAAA] * 4, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    s.w32(fman.fm(EXTC), 0x80000000, be=True)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 2, timeout_s=0.2, be=True, fatal=True)
    reads = {name: s.rblock(fman.fm(DATA + off), 4, be=True) for name, off in slots}
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "dma_count_boundaries")
    out = {name: [hex(w) for w in (r.value or [])] for name, r in reads.items()}
    want_1 = ["0x11aaaaaa", "0xaaaaaaaa", "0xaaaaaaaa", "0xaaaaaaaa"]
    want_4 = ["0x11223344", "0xaaaaaaaa", "0xaaaaaaaa", "0xaaaaaaaa"]
    runner.check("dma_count_boundaries: explicit dma.count 4 transfers 4 bytes", out["explicit_4"] == want_4, str(out))
    runner.check("dma_count_boundaries: configured length resets to 1 byte at entry and every boundary (board 2026-12-11)",
                 all(out[k] == want_1 for k in ("at_entry", "after_wait", "after_redispatch", "after_retrigger", "after_park")),
                 str(out))
    return {"status": h["status_name"], "slots": out}


R28_SPID_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_entry {{encoding=b7}}
{BOOT}
rx_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r23, 0x100
    addi16 r1, 1
    memw.write.s0 0x1, r23, 0x100
    frame.icad_spid.read r1
    memw.write.s0 0x1, r23, 0x110
    li16 r2, 0x105
    frame.icad_spid.set r2, r2
    frame.icad_spid.read r1
    memw.write.s0 0x1, r23, 0x114
    li16 r1, 0
""" + "".join(f"    memw.write.s0 0x1, r28, {4 * n:#x}\n" for n in range(12)) + f"""\
{_const(1, 0x0000A1A2)}    memh.write.s0 0x1, r28, 0x01
{_const(1, 0xB1B2B3B4)}    memw.write.s0 0x1, r28, 0x12
{_const(4, 0xD1D2D3D4)}{_const(5, 0xD5D6D7D8)}    memd.write.s0 0x4, r28, 0x24
""" + "".join(f"    memw.read.s0 0x1, r28, {4 * n:#x}\n    memw.write.s0 0x1, r23, {0x140 + 4 * n:#x}\n" for n in range(12)) + f"""\
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def r28_alignment_spid(board, lib):
    """r28 (frame window) alignment under RFCA MA set vs clear (after parser, base % 8 == 2),
    and frame.icad_spid.read before and after frame.icad_spid.set (board 2026-12-11)."""
    runner, fman = lib.runner, lib.fman
    frame = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}
    for label, rfca, rfqid in [("MA_set", 0x803C0000, 0x00000BAD), ("MA_clear", 0x80340000, 0x2A000BAD)]:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(R28_SPID_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        port_mem = fman.fm(base + 0x800)
        pcac = fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x024), rfca, be=True)
        s.w32(fman.fm(base + 0x060), rfqid, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"r28_alignment_spid[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        cnt = s.r32(fman.fm(DATA + 0x100), be=True)
        spid_before = s.r32(fman.fm(DATA + 0x110), be=True)
        spid_after = s.r32(fman.fm(DATA + 0x114), be=True)
        wr = s.rblock(fman.fm(DATA + 0x140), 12, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"r28_alignment_spid[{label}] read")
        raw = b"".join(w.to_bytes(4, "big") for w in (wr.value or []))
        nz = [f"0x{i:02x}:{b:02x}" for i, b in enumerate(raw) if b != 0]
        out[label] = {
            "count": cnt.value,
            "spid_before": None if spid_before.value is None else hex(spid_before.value),
            "spid_after": None if spid_after.value is None else hex(spid_after.value),
            "writes_nz": nz,
        }
    runner.check("r28_alignment_spid: spid before set has bit 31 clear, after set has bit 31 set (board 2026-12-11)",
                 out["MA_set"]["spid_before"] == "0x0" and out["MA_clear"]["spid_before"] == "0x2a"
                 and out["MA_set"]["spid_after"] == "0x80000105" and out["MA_clear"]["spid_after"] == "0x80000105",
                 str(out))
    runner.check("r28_alignment_spid: MA set is byte-exact on r28 (board 2026-12-11)",
                 out["MA_set"]["writes_nz"][:6] == ["0x01:a1", "0x02:a2", "0x12:b1", "0x13:b2", "0x14:b3", "0x15:b4"],
                 str(out["MA_set"]["writes_nz"]))
    runner.check("r28_alignment_spid: MA clear aligns down physical MURAM address on r28 (board 2026-12-11)",
                 out["MA_clear"]["writes_nz"][:6] == ["0x02:a1", "0x03:a2", "0x14:b1", "0x15:b2", "0x16:b3", "0x17:b4"],
                 str(out["MA_clear"]["writes_nz"]))
    return out


# ---- dma_region_release, core_features, rx_prepare_return, soft_parser (board 2026-12-11) --------------
def _reg_acq(addr, out_off, label):
    return (
        _const(10, addr >> 32) + _const(11, addr & 0xFFFFFFFF)
        + _const(8, DATA + out_off) + _const(27, GBL)
        + f"    dma.count 0x40\n    dma.status r10, r8, 0x0\n    wait.cont {label}\n{label}:\n"
    )


def _reg_wb(addr, handle_off, enc, label):
    tail = f" {{{enc}}}" if enc else ""
    return (
        f"    lihi16 r23, 0x{DATA >> 16:x}\n    memw.read.s0 0x8, r23, {handle_off:#x}\n"
        + _const(10, addr >> 32) + _const(11, addr & 0xFFFFFFFF) + _const(27, GBL)
        + f"    dma.count 0x40\n    dma.write r10, r8, configured{tail}\n    wait.cont {label}\n{label}:\n"
    )


_RR_A0, _RR_A1, _RR_A2, _RR_A3 = (DMA_PATTERN + 0x100 * k for k in range(4))
DMA_REGION_RELEASE_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
{_reg_acq(_RR_A0, 0x200, "rr_a0")}
{_reg_acq(_RR_A1, 0x204, "rr_a1")}
{_reg_acq(_RR_A2, 0x208, "rr_a2")}
{_reg_wb(_RR_A0, 0x200, "", "rr_w0")}
{_reg_wb(_RR_A1, 0x204, "encoding=5d2", "rr_w1")}
{_reg_acq(_RR_A0, 0x20C, "rr_r0")}
{_reg_acq(_RR_A1, 0x210, "rr_r1")}
{_reg_acq(_RR_A2, 0x214, "rr_r2")}
{_reg_acq(_RR_A3, 0x218, "rr_r3")}
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
rr_end:
    park.cont rr_end
"""


def dma_region_release(board, lib):
    """dma.status regions persist across plain 0x552 dma.write, and are released and reused lowest-first
    by 0x5d2 dma.write {encoding=5d2} (board 2026-12-11)."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(DMA_REGION_RELEASE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.wblock(fman.fm(DATA + 0x200), [0xAAAAAAAA] * 7, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    out = s.rblock(fman.fm(DATA + 0x200), 7, be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "dma_region_release")
    v = [hex(w) for w in (out.value or [])]
    want = ["0x20000000", "0x20000040", "0x20000080", "0x0", "0x20000040", "0x80", "0x200000c0"]
    runner.check("dma_region_release: 0x5d2 releases handle 0x40 while plain 0x552 keeps 0x0 (board 2026-12-11)",
                 v == want, f"{v} != {want}")
    return {"status": h["status_name"], "handles": v}


CORE_FEATURES_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
    xfer14 act2 {{encoding=b7}}
    xfer14 act3 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
    tnum.alloc r1
    memw.write.s0 0x1, r23, 0x200
    tnum.alloc r1
    memw.write.s0 0x1, r23, 0x204
    tnum.alloc r1
    memw.write.s0 0x1, r23, 0x208
    tnum.alloc r1
    memw.write.s0 0x1, r23, 0x20c
{_const(5, 0x12345678)}    task.pram_stage.set r5, r5
    task.pram_stage.read r6
    memw.write.s0 0x6, r23, 0x210
    ld.sm 0x2, 0x2, r23, 0x220
    memw.write.s0 0x2, r23, 0x214
{_const(4, 0x55345678)}    st.sm.low24 r4, r23, 0x224
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
cf_p1:
    park.cont cf_p1

act2:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 1
    unit4.f17.submit1 r1, r1
    unit4.f17.read32 r2
    memw.write.s0 0x2, r23, 0x230
{_const(5, 0x00000003)}    task.boundary preserve, r5

act3:
    lihi16 r23, 0x{DATA >> 16:x}
    unit4.f17.read32 r2
    memw.write.s0 0x2, r23, 0x234
    memw.write.s0 0x1e, r23, 0x238
    li16 r1, 2
    memw.write.s0 0x1, r23, 0x1f4
cf_p2:
    park.cont cf_p2
"""


def core_features(board, lib):
    """tnum.alloc sequence, task.pram_stage.set/read, ld.sm/st.sm.low24?, unit4.f17 and task.boundary (board 2026-12-11)."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_FEATURES_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.w32(fman.fm(DATA + 0x1F4), 0, be=True)
    s.w32(fman.fm(DATA + 0x220), 0x11223344, be=True)
    s.w32(fman.fm(DATA + 0x224), 0xAA000000, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    fman.stop_offline(s, pid=0x03)
    fman.start_offline(s, pid=0x04, ofdne=2, ofne=2, ofene=2)
    s.poll32(fman.fm(DATA + 0x1F4), 0xFFFFFFFF, 2, timeout_s=0.2, be=True, fatal=True)
    fman.stop_offline(s, pid=0x04)
    tnums = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
    pram_sm = s.rblock(fman.fm(DATA + 0x210), 2, be=True)
    sm_mem = s.rblock(fman.fm(DATA + 0x220), 2, be=True)
    bnd = s.rblock(fman.fm(DATA + 0x230), 3, be=True)
    h = board.run(s)
    runner.expect_ok(h, "core_features")
    res = {
        "status": h["status_name"],
        "tnums": [hex(w) for w in (tnums.value or [])],
        "pram_stage": hex(pram_sm.value[0]) if pram_sm.value else None,
        "ld_sm_val": hex(pram_sm.value[1]) if pram_sm.value else None,
        "sm_mem_after": [hex(w) for w in (sm_mem.value or [])],
        "f17_before": hex(bnd.value[0]) if bnd.value else None,
        "f17_after": hex(bnd.value[1]) if bnd.value else None,
        "r30_after_boundary": hex(bnd.value[2]) if bnd.value else None,
    }
    runner.check("core_features: tnum.alloc hands out 5..8", res["tnums"] == ["0x80000005", "0x80000006", "0x80000007", "0x80000008"], str(res))
    runner.check("core_features: pram_stage, st.sm.low24?, unit4.f17, task.boundary match board",
                 res["pram_stage"] == "0x80345600" and res["sm_mem_after"] == ["0x11223344", "0xaa345678"]
                 and res["f17_before"] == "0x80000001" and res["f17_after"] == "0x1" and res["r30_after_boundary"] == "0x0",
                 str(res))
    return res


RX_PREP_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_entry {{encoding=b7}}
    xfer14 rx_filled {{encoding=b7}}
{BOOT}
rx_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x2, r23, 0x100
    or32 r2, r31, r2 {{publish}}
    cbrz14 f0_prep
    li16 r5, 0x103
    frame.icad_spid.set r5, r5
f0_prep:
{_const(1, 0x00500002)}    task.set_end_nia 0x9, r1
    task.redispatch

rx_filled:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x2, r23, 0x100
    lsl32 r3, r2, 4
    add32 r3, r3, r23
    memw.read.s0 0x4, r26, 0x00
    memw.write.s0 0x4, r3, 0x200
    memw.read.s0 0x4, r26, 0x04
    memw.write.s0 0x4, r3, 0x204
    memw.read.s0 0x4, r26, 0x08
    memw.write.s0 0x4, r3, 0x208
    memw.read.s0 0x4, r26, 0x0c
    memw.write.s0 0x4, r3, 0x20c
    addi16 r2, 1
    memw.write.s0 0x2, r23, 0x100
    li16 r6, 1
    xor32 r2, r2, r6
    or32 r2, r31, r2 {{publish}}
    cbrz14 do_return
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
do_return:
{_const(1, 0x005000E0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def rx_prepare_return(board, lib):
    """Normal-mode Rx prepare (0x500002), FMBM_REBM margin, VSP storage profile selection, FMBM_RFENE,
    and buffer return (0x5000E0) (board 2026-12-11)."""
    runner, fman = lib.runner, lib.fman
    vsp_bpid, vsp_base, margin = 10, PR_POOL_BASE + 0x20000, 0x40
    frame = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(RX_PREP_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    s.wblock(fman.fm(DATA + 0x200), [0] * 8, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_drain(fman.BP_CE, fman.BP_CI, vsp_bpid, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 8)
    s.bm_fill(fman.BP_CE, fman.BP_CI, vsp_bpid, vsp_base, 2048, 8)
    vsp3 = 0xDC000 + 3 * 0x40
    s.wblock(fman.fm(vsp3), [0] * 16, be=True)
    s.w32(fman.fm(vsp3 + 0x00), 0x80000000 | vsp_bpid << 16 | 2048, be=True)
    port_mem = fman.fm(base + 0x800)
    pcac = fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    s.w32(fman.fm(base + 0x000), 0, be=True)
    s.w32(fman.fm(base + 0x01C), 0x80000000 | margin << 16, be=True)
    s.w32(fman.fm(base + 0x070), 2, be=True)
    s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
    h = board.run(s)
    runner.expect_ok(h, "rx_prepare_return rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", frame), ("lan", frame)], listen_ms=250, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    fds = s.rblock(fman.fm(DATA + 0x200), 8, be=True)
    p_def = s.r32(fman.BMAN + fman.B_POOL_CONTENT + 4 * BPID, be=True)
    p_vsp = s.r32(fman.BMAN + fman.B_POOL_CONTENT + 4 * vsp_bpid, be=True)
    _pr_down(s, fman)
    h2 = board.run(s)
    runner.expect_ok(h2, "rx_prepare_return read")
    fd0 = fds.value[:4] if fds.value else []
    fd1 = fds.value[4:8] if fds.value else []
    ddr_head = None
    if len(fd1) == 4:
        addr1 = ((fd1[0] & 0xFF) << 32) | fd1[1]
        off1 = (fd1[2] >> 20) & 0x1FF
        s3 = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        head = s3.rblock(addr1 + off1, 4, be=True)
        s3.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        s3.bm_drain(fman.BP_CE, fman.BP_CI, vsp_bpid, max_count=64)
        board.run(s3)
        ddr_head = [hex(w) for w in (head.value or [])]
    want_head = [hex(int.from_bytes(frame[4 * i:4 * i + 4], "big")) for i in range(4)]
    res = {
        "count": cnt.value,
        "pool_def_after_return": p_def.value,
        "pool_vsp_after_keep": p_vsp.value,
        "fd0_bpid": (fd0[0] >> 16) & 0xFF if fd0 else None,
        "fd0_offset": (fd0[2] >> 20) & 0x1FF if fd0 else None,
        "fd0_len": fd0[2] & 0xFFFFF if fd0 else None,
        "fd0_status": hex(fd0[3]) if fd0 else None,
        "fd1_bpid": (fd1[0] >> 16) & 0xFF if fd1 else None,
        "fd1_offset": (fd1[2] >> 20) & 0x1FF if fd1 else None,
        "fd1_len": fd1[2] & 0xFFFFF if fd1 else None,
        "fd1_status": hex(fd1[3]) if fd1 else None,
        "ddr_head": ddr_head,
    }
    runner.check("rx_prepare_return: 0x5000E0 returns default buffer, VSP 3 allocates pool 10 and copies frame",
                 res["count"] == 2 and res["pool_def_after_return"] == 8 and res["pool_vsp_after_keep"] == 7
                 and res["fd0_bpid"] == BPID and res["fd0_offset"] == margin and res["fd1_bpid"] == vsp_bpid
                 and res["ddr_head"] == want_head, str(res))
    return res


SP_RX_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
    xfer14 act2 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
    xfer14 sp_dump {{encoding=b7}}

act2:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 2
    memw.write.s0 0x1, r23, 0x100

sp_dump:
    frame.base r1
    memw.write.s0 0x1, r23, 0x104
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x108
""" + "".join(
    f"    memw.read.s0 0x1, r26, {0x20 + 4 * n:#x}\n    memw.write.s0 0x1, r23, {0x120 + 4 * n:#x}\n"
    for n in range(8)
) + f"""\
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def soft_parser(board, lib):
    """Soft Parser RAM (0xC7000) attached after IPV6_HXS: END_PARSE (frame-window load & compare)
    and RETURN_HXS (continues into UDP HXS) with post-parse NIA override (board 2026-12-11)."""
    from fman_emu.parser import IPV6_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    seq = 0x20
    nia_store = 0x0800 | 2 << 7 | 0x5F
    end_op, ret_op = 0x1800 | 0x3FF, 0x1800 | 0x3FE
    load_ver, cmp_eq = 0x8000 | 7 << 7 | 7 << 1, 0x4000
    iv = lambda val, n: [val >> 16 * k & 0xFFFF for k in range(n)]
    def sp32(hw):
        buf = bytearray(0x100)
        for k, w in enumerate(hw):
            buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
        return [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]
    frame = dict(parser_frames())["ipv6-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("end_parse_cmp_eq", [load_ver, cmp_eq | (seq + 7), 0x0060,
                              nia_store, *iv(1, 2), end_op,
                              nia_store, *iv(2, 2), end_op]),
        ("return_hxs_nia2", [nia_store, *iv(2, 2), ret_op]),
    ]
    out = {}
    for label, hw in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(SP_RX_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.wblock(fman.fm(0xC7000), sp32(hw), be=True)
        port_mem = fman.fm(base + 0x800)
        pcac = fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        cfg[2 * IPV6_HXS] = SSA_EN | seq
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        h = board.run(s)
        runner.expect_ok(h, f"soft_parser[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        which = s.r32(fman.fm(DATA + 0x100), be=True)
        fbase = s.r32(fman.fm(DATA + 0x104), be=True)
        status = s.r32(fman.fm(DATA + 0x108), be=True)
        pr = s.rblock(fman.fm(DATA + 0x120), 8, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"soft_parser[{label}] read")
        out[label] = {
            "which_action": which.value,
            "fbase_off": (fbase.value & 0xFF) if fbase.value is not None else None,
            "fd_status": hex(status.value) if status.value is not None else None,
            "pr": [hex(w) for w in (pr.value or [])],
        }
    runner.check("soft_parser: END_PARSE redirects to action 2 at IPv6 end (offset 54, nxt_hdr 0x11)",
                 out["end_parse_cmp_eq"]["which_action"] == 2 and out["end_parse_cmp_eq"]["fbase_off"] == 54
                 and out["end_parse_cmp_eq"]["pr"][1] == "0x40000000", str(out["end_parse_cmp_eq"]))
    runner.check("soft_parser: RETURN_HXS continues into UDP HXS (offset 62, L4CV) and redirects to action 2",
                 out["return_hxs_nia2"]["which_action"] == 2 and out["return_hxs_nia2"]["fbase_off"] == 62
                 and out["return_hxs_nia2"]["fd_status"] == "0x4", str(out["return_hxs_nia2"]))
    return out


# ---- match_csum_f17_edges, parser_edges, soft_parser_edges, keygen_edges (board 2026-12-11) ------------
_ED_DUP, _ED_GM, _ED_SRC, _ED_DST = DATA + 0x400, DATA + 0x420, DATA + 0x440, DATA + 0x460
MATCH_CSUM_F17_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
    xfer14 act2 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
    unit4.f17.read32 r1
    memw.write.s0 0x1, r23, 0x200
    li16 r1, 1
    unit4.f17.submit1 r1, r1
{_const(24, ADBASE)}    match.set_adbase r24, r24
{_const(8, 0x22222222)}{_const(25, 4 << 24 | _ED_DUP)}    ccmatch.lookup 0x26, 0x8
    keycmp.status r2
    memw.write.s0 0x2, r23, 0x204
{_const(3, 0x00FF0000)}    match.set_gmask r3, r3
{_const(8, 0x99220000)}{_const(25, 4 << 24 | _ED_GM)}    ccmatch.lookup 0x26, 0x8
    keycmp.status r2
    memw.write.s0 0x2, r23, 0x208
    ccmatch.lookup 0x26, 0x8
    keycmp.status r2
    memw.write.s0 0x2, r23, 0x20c
    csum.init
    li16 r2, 8
    csum.setup
{_const(6, 0xC0000000 | _ED_SRC)}    csum.accum r2, r6, 0x0
    csum.result r5
    memw.write.s0 0x5, r23, 0x210
    csum.init
    li16 r2, 8
{_const(7, 0xC0000000 | _ED_DST)}    unit.arg1 r7, r7
    csum.setup
    csumcopy.accum r2, r6, 0x0
    csum.result r5
    memw.write.s0 0x5, r23, 0x214
{_const(24, ADBASE)}    match.set_adbase r24, r24
{_const(8, 0x22222222)}{_const(25, 4 << 24 | _ED_DUP)}    ccmatch.lookup 0x26, 0x8
{_const(10, DMA_PATTERN >> 32)}{_const(11, DMA_PATTERN & 0xFFFFFFFF)}{_const(8, DATA + 0x280)}{_const(27, GBL)}    dma.read r10, r8, 8, 0x0
    wait.cont ed_after_wait

ed_after_wait:
    lihi16 r23, 0x{DATA >> 16:x}
    unit4.f17.read32 r1
    memw.write.s0 0x1, r23, 0x218
{_const(0, 0xDEAD0000)}    xfer14 ed_after_xfer {{encoding=b7}}
    nop
ed_after_xfer:
    memw.write.s0 0x0, r23, 0x21c
    li16 r1, 1
    unit4.f17.submit1 r1, r1
{_const(1, 0x00000002)}    task.set_end_nia 0x9, r1
    task.redispatch

act2:
    lihi16 r23, 0x{DATA >> 16:x}
    unit4.f17.read32 r1
    memw.write.s0 0x1, r23, 0x220
    li16 r1, 1
    unit4.f17.submit1 r1, r1
    task.set_cont ed_retrig
    task.retrigger
    task.handoff

ed_retrig:
    lihi16 r23, 0x{DATA >> 16:x}
    unit4.f17.read32 r1
    memw.write.s0 0x1, r23, 0x224
    li16 r1, 1
    unit4.f17.submit1 r1, r1
    task.info r4
    lsl32 r4, r4, 25
    lsr32 r4, r4, 1
    lihi16 r11, 0xc
    ori16 r11, 0x3078
    unit12.store32 r4, r11
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
    park.cont ed_park

ed_park:
    lihi16 r23, 0x{DATA >> 16:x}
    unit4.f17.read32 r1
    memw.write.s0 0x1, r23, 0x228
    li16 r1, 2
    memw.write.s0 0x1, r23, 0x1f0
ed_end:
    park.cont ed_end
"""


def match_csum_f17_edges(board, lib):
    """match.set_gmask single-lookup reset, duplicate-entry first-match priority, match_pending cleared
    across wait.cont, tagged 24-bit csum/csumcopy coords, and unit4.f17 bit 31 cleared across all stage
    boundaries (board 2026-12-11)."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(MATCH_CSUM_F17_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(EXTC), 0x00FF0000, be=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.wblock(fman.fm(_ED_DUP), [0x11111111, 0x22222222, 0x22222222, 0x33333333], be=True)
    s.wblock(fman.fm(_ED_GM), [0x11220000, 0xAA220000, 0xBB330000, 0xCC440000], be=True)
    s.wblock(fman.fm(_ED_SRC), [0x01020304, 0x05060708], be=True)
    s.wblock(fman.fm(_ED_DST), [0, 0], be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    s.w32(fman.fm(EXTC), 0x80000000, be=True)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 2, timeout_s=0.2, be=True, fatal=True)
    out = s.rblock(fman.fm(DATA + 0x200), 11, be=True)
    dst = s.rblock(fman.fm(_ED_DST), 2, be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "match_csum_f17_edges")
    v = [hex(w) for w in (out.value or [])]
    res = {
        "f17_before": v[0], "match_dup": v[1], "gmask_1": v[2], "gmask_2": v[3],
        "csum_tagged": v[4], "csumcopy_sum": v[5], "csumcopy_dst": [hex(w) for w in (dst.value or [])],
        "f17_wait": v[6], "r0_after_wait": v[7],
        "f17_redispatch": v[8], "f17_retrigger": v[9], "f17_park": v[10],
    }
    runner.check("match_csum_f17_edges: match gmask/dup/pending, tagged csum, and f17 across all boundaries",
                 res["f17_before"] == "0x0" and res["match_dup"] == "0x1"
                 and res["gmask_1"] == "0x0" and res["gmask_2"] == "0x4"
                 and res["csum_tagged"] == "0x1014" and res["csumcopy_sum"] == "0x1014"
                 and res["csumcopy_dst"] == ["0x1020304", "0x5060708"]
                 and res["r0_after_wait"] == "0xdead0000"
                 and all(res[k] == "0x1" for k in ("f17_wait", "f17_redispatch", "f17_retrigger", "f17_park")),
                 str(res))
    return res


def _ip4_hdr_csum(hdr):
    s = sum(int.from_bytes(hdr[i:i + 2], "big") for i in range(0, len(hdr), 2))
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return ~s & 0xFFFF


PR_EDGE_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_entry {{encoding=b7}}
{BOOT}
rx_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x2, r23, 0x100
    lsl32 r3, r2, 6
    add32 r3, r3, r23
    frame.base r1
    memw.write.s0 0x1, r3, 0x200
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r3, 0x204
""" + "".join(
    f"    memw.read.s0 0x1, r26, {0x20 + 4 * n:#x}\n    memw.write.s0 0x1, r3, {0x208 + 4 * n:#x}\n"
    for n in range(8)
) + f"""\
    addi16 r2, 1
    memw.write.s0 0x2, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def parser_edges(board, lib):
    """Hard parser edge cases: TCP SYN|FIN + bad checksum (0x34 wins over 0x35), Other L4 shell,
    Other L3 shell, and SSA_ERROR_MASK keeping L4CV while suppressing PHE (board 2026-12-11)."""
    import struct
    from fman_emu.parser import SSA_ERROR_MASK, UDP_HXS
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    tcp = struct.pack(">HHIIBBHHH", 1234, 5678, 1, 0, 0x50, 0x03, 1024, 0x1234, 0) + b"abcd" * 5
    ip = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(tcp), 1, 0, 64, 6, 0,
                               bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip[10:12] = _ip4_hdr_csum(ip).to_bytes(2, "big")
    pay = bytes(range(1, 27))
    ip2 = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(pay), 2, 0, 64, 99, 0,
                                bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip2[10:12] = _ip4_hdr_csum(ip2).to_bytes(2, "big")
    frames = [
        ("tcp_synfin_bad", eth + b"\x08\x00" + bytes(ip) + tcp),
        ("other_l4", eth + b"\x08\x00" + bytes(ip2) + pay),
        ("other_l3", eth + b"\x88\xb5" + bytes(range(1, 47))),
        ("udp_bad_masked", dict(parser_frames())["ipv4-udp-badl4"]),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * UDP_HXS] = SSA_ERROR_MASK
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_edges rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=250, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_edges read")
    out = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out[name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
    runner.check("parser_edges: TCP bad csum (0x34) wins over SYN|FIN (0x35), SSA_ERROR_MASK keeps L4CV",
                 out["count"] == 4 and out["tcp_synfin_bad"]["pr"][1] == "0x80003400"
                 and out["udp_bad_masked"]["fd_status"] == "0x4", str(out))
    return out


SP_EDGE_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_entry {{encoding=b7}}
{BOOT}
rx_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x2, r23, 0x100
    lsl32 r3, r2, 2
    add32 r3, r3, r23
    memw.read.s0 0x4, r26, 0x18
    memw.write.s0 0x4, r3, 0x200
    addi16 r2, 1
    memw.write.s0 0x2, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def soft_parser_edges(board, lib):
    """Soft parser WR0 resets to 0 on every frame and Parse Array RA 0x30..0x4f writes back to IC (board 2026-12-11)."""
    from fman_emu.parser import IPV6_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    seq = 0x20
    hw = [0x2800 | (1 << 8) | (0x49 << 1), 0x0800 | (1 << 7) | 0x4B, 0xCAFE,
          0x8000 | (7 << 7) | (7 << 1), 0x1800 | 0x3FE]
    buf = bytearray(0x100)
    for k, w in enumerate(hw):
        buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
    sp32 = [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]
    frame = dict(parser_frames())["ipv6-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(SP_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    s.wblock(fman.fm(0xC7000), sp32, be=True)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * IPV6_HXS] = SSA_EN | seq
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "soft_parser_edges rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", frame), ("lan", frame)], listen_ms=250, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    ic18 = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "soft_parser_edges read")
    res = {"count": cnt.value, "ic18": [hex(w) for w in (ic18.value or [])]}
    runner.check("soft_parser_edges: WR0 starts at 0 each frame and writes back to IC+0x18",
                 res["count"] == 2 and res["ic18"] == ["0xcafe", "0xcafe"], str(res))
    return res


KG_EDGE_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_entry {{encoding=b7}}
{BOOT}
rx_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x4, r26, 0x10
    memw.write.s0 0x4, r23, 0x200
    memw.read.s0 0x4, r26, 0x14
    memw.write.s0 0x4, r23, 0x204
    memw.read.s0 0x4, r26, 0x18
    memw.write.s0 0x4, r23, 0x208
    memw.read.s0 0x4, r26, 0x1c
    memw.write.s0 0x4, r23, 0x20c
    memw.read.s0 0x4, r26, 0x2c
    memw.write.s0 0x4, r23, 0x210
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def keygen_edges(board, lib):
    """KeyGen direct scheme with CCEN (0x480300) and empty hash key (ekfc = 0) (board 2026-12-11)."""
    runner, fman = lib.runner, lib.fman
    frame = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    variants = [
        ("direct_ccen", 0x480300,
         _kg_partition(0x80000000) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x88000001, ekfc=KG_FIVE_TUPLE, fqb=0x2000, ccbs=0x24000000, hc=0x000000FF)),
        ("empty_key", 0x480100,
         _kg_partition(0x80000000) + _kg_scheme(0, mode=0x80000001, ekfc=0, fqb=0x3000, hc=0x000000FF)),
    ]
    out = {}
    for label, rfpne, kg_writes in variants:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_EDGE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000000, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), rfpne, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_edges[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        cnt = s.r32(fman.fm(DATA + 0x100), be=True)
        vals = s.rblock(fman.fm(DATA + 0x200), 5, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_edges[{label}] read")
        out[label] = {"count": cnt.value, "ic": [hex(w) for w in (vals.value or [])]}
    runner.check("keygen_edges: direct_ccen and empty_key match board",
                 out["direct_ccen"]["ic"] == ["0x208c", "0x0", "0x21c80", "0xd480300", "0x0"]
                 and out["empty_key"]["ic"] == ["0x30ff", "0x0", "0x21c00", "0x480100", "0x0"], str(out))
    return out


# ----------------------------------------------------------------------------
# Adversarial Run 2 probes (board 2026-12-11)
# ----------------------------------------------------------------------------
ALU_BF_MEM24_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(12, 0x00012345)}    clz32 r11, r12
    clz128 r13, r12 {{raw20_16=0}}
    li16 r1, 0
    clz32 r14, r1
{_const(17, 0xABCD0100)}    clz128.low16 r16, r17 {{raw20_16=0}}
{_const(18, 0xFFFF0000)}    clznot128 r19, r18 {{raw20_16=0}}
{_const(20, 0xFFFFFFFF)}    clznot128 r21, r20 {{raw20_16=0}}
    memw.write.s0 0xb, r23, 0x200
    memw.write.s0 0xd, r23, 0x204
    memw.write.s0 0xe, r23, 0x208
    memw.write.s0 0x10, r23, 0x20c
    memw.write.s0 0x13, r23, 0x210
    memw.write.s0 0x15, r23, 0x214
{_const(1, 0x12345678)}{_const(2, 0xAABBCC01)}    merge32 r3, r2, r1, 24, 0
    merge32 r4, r1, r2, 16, 8
    merge32 r5, r1, r2, 8, 24
    li16 r12, 40
    rotmask32 r6, r1, 8, 16, 8
    rotmask32 r7, r1, r12, 16, 8
{_const(8, 0x11223344)}{_const(9, 0x55667788)}    bfins32 r8, r9, 4, 24, 4
    memw.write.s0 0x3, r23, 0x218
    memw.write.s0 0x4, r23, 0x21c
    memw.write.s0 0x5, r23, 0x220
    memw.write.s0 0x6, r23, 0x224
    memw.write.s0 0x7, r23, 0x228
    memw.write.s0 0x8, r23, 0x22c
{_const(1, 0x7FFFFFFF)}    li16 r2, 1
    add32 r3, r1, r2 {{publish}}
    li16 r5, 1
    li16 r6, 0
    select32 r10, r5, r6 {{select=p8}}
    select32 r11, r5, r6 {{select=p9}}
    memw.write.s0 0xa, r23, 0x230
    memw.write.s0 0xb, r23, 0x234
    and32 r3, r1, r2 {{publish}}
    select32 r10, r5, r6 {{select=p8}}
    select32 r11, r5, r6 {{select=p9}}
    memw.write.s0 0xa, r23, 0x238
    memw.write.s0 0xb, r23, 0x23c
{_const(0, 0x5A5A5A5A)}    memd.read.s0 0x1f, r23, 0x200
    memw.write.s0 0x0, r23, 0x240
    mem24.read 0x2, r23, 0x280
    memw.write.s0 0x2, r23, 0x244
{_const(3, 0xFF445566)}    mem24.write 0x3, r23, 0x280
    memw.read.s0 0x4, r23, 0x280
    memw.write.s0 0x4, r23, 0x248
    mem24.read 0x2, r23, 0x285
    memw.write.s0 0x2, r23, 0x24c
{_const(3, 0xFF998877)}    mem24.write 0x3, r23, 0x289
    memw.read.s0 0x4, r23, 0x288
    memw.write.s0 0x4, r23, 0x250
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
abm_end:
    park.cont abm_end
"""


def alu_bitfield_mem24(board, lib):
    """clz4/clz4.low16/clznot4 (<< 7), merge/rotmask/bfins32, sticky p9, memd r31, and byte-exact mem24 (MA=1/0)."""
    runner, fman = lib.runner, lib.fman
    keys = ["clz32", "clz4", "clz32_0", "clz4_low16", "clznot4_ffff0000", "clznot4_ffffffff",
            "merge8", "merge32_norm", "merge32_wrap", "rotmask_imm", "rotmask_reg40", "bfins32",
            "p8_after_add", "p9_after_add", "p8_after_and", "p9_after_and",
            "r0_after_memd_r31", "mem24_read_0", "mem24_write_0", "mem24_read_1", "mem24_write_1"]
    out = {}
    for label, ofca in [("MA_set", 0x00080000), ("MA_clear", 0x00000000)]:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(ALU_BF_MEM24_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
        s.wblock(fman.fm(DATA + 0x280), [0xAA112233, 0xDD445566, 0xAABBCCDD], be=True)
        s.w32(fman.fm(0x83000 + 0x018), ofca, be=True)
        fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
        s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
        r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
        fman.stop_offline(s, pid=0x03)
        h = board.run(s)
        runner.expect_ok(h, f"alu_bitfield_mem24[{label}]")
        out[label] = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("alu_bitfield_mem24: clz4/clznot4 << 7 and mem24 byte-exact (MA=1) vs aligned-low24 (MA=0)",
                 out["MA_set"]["clz4"] == "0x780"
                 and out["MA_set"]["clznot4_ffff0000"] == "0x800"
                 and out["MA_set"]["mem24_read_0"] == "0xaa1122"
                 and out["MA_set"]["mem24_write_0"] == "0x44556633"
                 and out["MA_set"]["mem24_read_1"] == "0x445566"
                 and out["MA_set"]["mem24_write_1"] == "0xaa998877"
                 and out["MA_clear"]["mem24_read_0"] == "0x112233"
                 and out["MA_clear"]["mem24_write_0"] == "0xaa445566"
                 and out["MA_clear"]["mem24_read_1"] == "0x445566"
                 and out["MA_clear"]["mem24_write_1"] == "0xaa998877", str(out))
    return out


DMA_REG_5D2_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    li16 r7, 0x103
    dma.count r7 {{raw20_16=0}}
{_const(27, GBL)}{_const(10, DMA_PATTERN >> 32)}{_const(11, DMA_PATTERN & 0xFFFFFFFF)}{_const(8, DATA + 0x200)}    dma.read r10, r8, configured
    wait.cont dr_s1
dr_s1:
    li16 r7, 0xFF
    dma.count r7 {{raw20_16=0}}
{_const(27, GBL)}{_const(10, DMA_PATTERN >> 32)}{_const(11, DMA_PATTERN & 0xFFFFFFFF)}{_const(8, DATA + 0x300)}    dma.read r10, r8, configured
    wait.cont dr_s2
dr_s2:
{_const(27, GBL)}{_const(10, DMA_PATTERN >> 32)}{_const(11, DMA_PATTERN & 0xFFFFFFFF)}{_const(8, DATA + 0x220)}    dma.count 0x40
    dma.status r10, r8, 0x0
    wait.cont dr_s3
dr_s3:
{_const(27, GBL)}{_const(10, DMA_PATTERN >> 32)}{_const(11, (DMA_PATTERN + 0x100) & 0xFFFFFFFF)}{_const(8, DATA + 0x224)}    dma.count 0x40
    dma.status r10, r8, 0x0
    wait.cont dr_s4
dr_s4:
{_const(27, GBL)}{_const(10, DMA_PATTERN >> 32)}{_const(11, (DMA_PATTERN + 0x100) & 0xFFFFFFFF)}{_const(8, 0x00000040)}    dma.count 0x40
    dma.write r10, r8, configured {{encoding=5d2}}
    wait.cont dr_s5
dr_s5:
{_const(27, GBL)}{_const(10, DMA_PATTERN >> 32)}{_const(11, (DMA_PATTERN + 0x100) & 0xFFFFFFFF)}{_const(8, DATA + 0x228)}    dma.count 0x40
    dma.status r10, r8, 0x0
    wait.cont dr_done
dr_done:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
dr_end:
    park.cont dr_end
"""


def dma_count_reg_5d2(board, lib):
    """dma.count register form (0x103 -> 4B, 0xFF -> 256B) and 0x5d2 release without bit 29 (board 2026-12-11)."""
    runner, fman = lib.runner, lib.fman
    pat = [0x11000000 + i for i in range(64)]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(DMA_REG_5D2_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.wblock(DMA_PATTERN, pat, be=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.wblock(fman.fm(DATA + 0x200), [0xAAAAAAAA] * 4, be=True)
    s.wblock(fman.fm(DATA + 0x300), [0xAAAAAAAA] * 65, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r4 = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
    r256_head = s.rblock(fman.fm(DATA + 0x300), 2, be=True)
    r256_tail = s.rblock(fman.fm(DATA + 0x3FC), 2, be=True)
    handles = s.rblock(fman.fm(DATA + 0x220), 3, be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "dma_count_reg_5d2")
    out = {
        "reg_count_0x103": [hex(w) for w in (r4.value or [])],
        "reg_count_0xff_head": [hex(w) for w in (r256_head.value or [])],
        "reg_count_0xff_tail_and_guard": [hex(w) for w in (r256_tail.value or [])],
        "handles_5d2_no_bit29": [hex(w) for w in (handles.value or [])],
    }
    runner.check("dma_count_reg_5d2: register counts and 0x5d2 release without bit 29",
                 out["reg_count_0x103"] == ["0x11000000", "0xaaaaaaaa", "0xaaaaaaaa", "0xaaaaaaaa"]
                 and out["reg_count_0xff_tail_and_guard"] == ["0x1100003f", "0xaaaaaaaa"]
                 and out["handles_5d2_no_bit29"] == ["0x20000000", "0x20000040", "0x20000040"], str(out))
    return out


def _ones_sum(data, init=0):
    s = init
    for i in range(0, len(data) - 1, 2):
        s += (data[i] << 8) | data[i + 1]
    if len(data) & 1:
        s += data[-1] << 8
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return s


def _ip4_csum(hdr):
    return ~_ones_sum(hdr) & 0xFFFF


def _parser_deep_frames():
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")
    hop = bytes([44, 0, 1, 4, 0, 0, 0, 0])
    frag1 = struct.pack(">BBHI", 17, 0, 0x0001, 0x12345678)
    udp1 = struct.pack(">HHHH", 1000, 2000, 16, 0x1234) + b"12345678"
    pay1 = hop + frag1 + udp1
    ip6_1 = struct.pack(">IHBB", 0x60000000, len(pay1), 0, 64) + src6 + dst6 + pay1
    frag2 = struct.pack(">BBHI", 17, 0, 0x0008, 0x12345678)
    pay2 = hop + frag2 + b"abcdefgh12345678"
    ip6_2 = struct.pack(">IHBB", 0x60000000, len(pay2), 0, 64) + src6 + dst6 + pay2
    ip4_opt = bytearray(struct.pack(">BBHHHBBH4s4s", 0x46, 0, 24 + 24, 3, 0, 64, 17, 0,
                                    bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))) + b"\x01\x01\x01\x01")
    ip4_opt[10:12] = ((_ip4_csum(ip4_opt) ^ 0x0100)).to_bytes(2, "big")
    tcp_short = struct.pack(">HHIIBBHHH", 1234, 5678, 1, 0, 0x40, 0x02, 1024, 0, 0) + b"x" * 20
    ip4_t1 = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(tcp_short), 4, 0, 64, 6, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip4_t1[10:12] = _ip4_csum(ip4_t1).to_bytes(2, "big")
    tcp_big = struct.pack(">HHIIBBHHH", 1234, 5678, 1, 0, 0xF0, 0x02, 1024, 0, 0) + b"y" * 20
    ip4_t2 = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(tcp_big), 5, 0, 64, 6, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip4_t2[10:12] = _ip4_csum(ip4_t2).to_bytes(2, "big")
    tcp_f0 = bytearray(struct.pack(">HHIIBBHHH", 1234, 5678, 1, 0, 0x50, 0x00, 1024, 0, 0) + b"abcd" * 5)
    pseudo = bytes((10, 0, 0, 1, 10, 0, 0, 2, 0, 6)) + len(tcp_f0).to_bytes(2, "big")
    tcp_f0[16:18] = (~_ones_sum(pseudo + bytes(tcp_f0)) & 0xFFFF).to_bytes(2, "big")
    ip4_t3 = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(tcp_f0), 6, 0, 64, 6, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip4_t3[10:12] = _ip4_csum(ip4_t3).to_bytes(2, "big")
    udp_s = struct.pack(">HHHH", 1234, 5678, 4, 0) + b"z" * 20
    ip4_u1 = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp_s), 7, 0, 64, 17, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip4_u1[10:12] = _ip4_csum(ip4_u1).to_bytes(2, "big")
    udp_b = struct.pack(">HHHH", 1234, 5678, 100, 0) + b"w" * 20
    ip4_u2 = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp_b), 8, 0, 64, 17, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip4_u2[10:12] = _ip4_csum(ip4_u2).to_bytes(2, "big")
    f_ctpid = eth + b"\x92\x00\x00\x64" + dict(parser_frames())["ipv4-udp"][12:]
    return [
        ("v6_hop_frag1", eth + b"\x86\xdd" + ip6_1),
        ("v6_hop_frag2", eth + b"\x86\xdd" + ip6_2),
        ("v4_opt_bad", eth + b"\x08\x00" + bytes(ip4_opt) + bytes(24)),
        ("tcp_doff16", eth + b"\x08\x00" + bytes(ip4_t1) + tcp_short),
        ("tcp_doff_gt_ip", eth + b"\x08\x00" + bytes(ip4_t2) + tcp_big),
        ("tcp_flags0_good", eth + b"\x08\x00" + bytes(ip4_t3) + bytes(tcp_f0)),
        ("udp_len4", eth + b"\x08\x00" + bytes(ip4_u1) + udp_s),
        ("udp_len_gt_ip", eth + b"\x08\x00" + bytes(ip4_u2) + udp_b),
        ("ctpid_9200", f_ctpid),
    ]


def parser_deep(board, lib):
    """Hard parser deep edges: IPv6 ext+frag, IPv4 zero-rsum=0xffff, TCP/UDP length errors, custom CTPID."""
    runner, fman = lib.runner, lib.fman
    frames = _parser_deep_frames()
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(fman.fm(base + 0xBFC), 0x92009100, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_deep rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=350, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_deep read")
    out = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out[name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
    runner.check("parser_deep: all 9 deep parser edge frames captured and match hardware rules",
                 out["count"] == 9
                 and out["v4_opt_bad"]["pr"][2] == "0x11ffff"
                 and out["tcp_doff16"]["fbase_off"] == 50
                 and out["tcp_doff_gt_ip"]["pr"][1] == "0x80003100"
                 and out["udp_len4"]["fbase_off"] == 42
                 and out["ctpid_9200"]["pr"][0] == "0x1000c000", str(out))
    return out


PL_EDGE_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act_g {{encoding=b7}}
    xfer14 act_y {{encoding=b7}}
    xfer14 act_r {{encoding=b7}}
{BOOT}
act_g:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x104
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
act_y:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 2
    memw.write.s0 0x1, r23, 0x100
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x104
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
act_r:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 3
    memw.write.s0 0x1, r23, 0x100
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x104
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def policer_edges(board, lib):
    """Policer L3-absent (ARP) rollback to L2 with FLM/FLMC, and STEN=0 gating global FLMC (board 2026-12-11)."""
    runner, fman = lib.runner, lib.fman
    f_arp = dict(parser_frames())["arp"]
    base = 0x80000 + RX_PARSE * 0x1000
    mode_l3 = 0x9000B000
    out = {}
    for label, gcr, pnum, cbs in [
        ("arp_l3_cbs50_sten1", 0xE0000000, 0x10, 50),
        ("arp_l3_cbs100_sten1", 0xE0000000, 0x11, 100),
        ("arp_l3_cbs50_sten0", 0xA0000000, 0x12, 50),
    ]:
        ts = cbs << (32 - cbs.bit_length())
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PL_EDGE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        s.w32(fman.fm(DATA + 0x104), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(PL + 0x000), gcr, be=True)
        for off in range(0x020, 0x038, 4):
            s.w32(fman.fm(PL + off), 0, be=True)
        for off, val in _pl_profile(pnum, mode=mode_l3, cbs=cbs, pbs=cbs, cts=ts, pts=ts):
            s.w32(fman.fm(PL + off), val, be=True)
            if off == 0x08C:
                s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x004C8000 | pnum, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_edges[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_arp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        color = s.r32(fman.fm(DATA + 0x100), be=True)
        fd_st = s.r32(fman.fm(DATA + 0x104), be=True)
        gctrs = s.rblock(fman.fm(PL + 0x020), 6, be=True)
        s.w32(fman.fm(PL + 0x08C), (3 << 30) | (pnum << 16) | 0xFFFF, be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        pctrs = s.rblock(fman.fm(PL + 0x0BC), 5, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_edges[{label}] read")
        out[label] = {
            "color": color.value,
            "fd_status": hex(fd_st.value or 0),
            "global_ctrs": gctrs.value,
            "profile_ctrs": pctrs.value,
        }
    runner.check("policer_edges: FLM rollback and STEN=0 gating FLMC",
                 out["arp_l3_cbs50_sten1"]["color"] == 3 and out["arp_l3_cbs50_sten1"]["global_ctrs"][5] == 1
                 and out["arp_l3_cbs100_sten1"]["color"] == 1 and out["arp_l3_cbs100_sten1"]["global_ctrs"][5] == 1
                 and out["arp_l3_cbs50_sten0"]["global_ctrs"] == [0, 0, 0, 0, 0, 0], str(out))
    return out


def soft_parser_alu(board, lib):
    """Soft parser ones-complement add (0x0006, preserving WR0[16:63]) and WO 8-bit wrap (board 2026-12-11)."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    seq = [
        0x021E, 0x1234,
        0x027F, 0x0003, 0x0002, 0x0001, 0xFFFF,
        0x0006,
        0x2B46,
        0x023E, 0x5678, 0x1234,
        0x021F, 0x0001,
        0x0006,
        0x2B4E,
        0x06FE,
        0x0704,
        0x0000, 0x0000,
        0x879E,
        0x2952,
        0x1FFF,
    ]
    code = [0] * 32 + seq + ([0] if len(seq) & 1 else [])
    words = [(code[i] << 16) | code[i + 1] for i in range(0, len(code), 2)]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    s.wblock(fman.fm(0xC7000), words, be=True)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * 5] = (1 << 10) | 0x20
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "soft_parser_alu rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_udp)], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    rec = s.rblock(fman.fm(DATA + 0x200), 10, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "soft_parser_alu read")
    v = rec.value or [0] * 10
    out = {"count": cnt.value, "fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
    runner.check("soft_parser_alu: 0x0006 preserves WR0[16:63] and WO wraps 8-bit",
                 out["count"] == 1
                 and out["pr"][4] == "0x123a"
                 and out["pr"][5] == "0x12345679"
                 and out["pr"][6] == "0x2eff0e", str(out))
    return out


# ----------------------------------------------------------------------------
# Adversarial Run 3 probes (board 2026-12-11)
# ----------------------------------------------------------------------------
CORE_ISA_DEEP_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(1, 0xABCDEF10)}    clz128.low8 r2, r1 {{raw20_16=0}}
    memw.write.s0 0x2, r23, 0x200
{_const(6, 0x0000000A)}{_const(7, 0x11111111)}    bfinsn32 r7, r6, 4, 24, 4
    memw.write.s0 0x7, r23, 0x204
    li16 r8, 0xFF
    rotxor32 r8, r6, 4, 24, 4
    memw.write.s0 0x8, r23, 0x208
    li16 r9, 0xFF
    rotand32 r9, r6, 4, 24, 4
    memw.write.s0 0x9, r23, 0x20c
    li16 r11, 0x00
    rotor32 r11, r6, 4, 24, 4
    memw.write.s0 0xb, r23, 0x210
{_const(1, 0x10203040)}{_const(2, 0xFFFFFFFF)}    addlane8 r3, r1, 0, 0x01
    addlane8 r4, r1, 3, 0xff
    sublane8 r5, r1, 2, 0x01
    andlane8 r6, r2, 1, 0xf0
    orlane8 r7, r1, 0, 0x81
    andnlane8 r8, r2, 3, 0x0f
    addlane8 r9, r2, 3, 0x01 {{publish}}
    addlane8 r10, r1, 2, 0x00 {{carry}}
    memw.write.s0 0x3, r23, 0x214
    memw.write.s0 0x4, r23, 0x218
    memw.write.s0 0x5, r23, 0x21c
    memw.write.s0 0x6, r23, 0x220
    memw.write.s0 0x7, r23, 0x224
    memw.write.s0 0x8, r23, 0x228
    memw.write.s0 0x9, r23, 0x22c
    memw.write.s0 0xa, r23, 0x230
    li16 r1, 0
{_const(2, 0xFFFFFFFF)}    li16 r10, 0x45
    bset32 r3, r1, r10
    bset32 r4, r1, r10 {{reverse}}
    bclr32 r5, r2, r10 {{reverse}}
    memw.write.s0 0x3, r23, 0x234
    memw.write.s0 0x4, r23, 0x238
    memw.write.s0 0x5, r23, 0x23c
    lihi16 r6, 0xABCD
{_const(12, 0x91203040)}lea_d_back:
    lea24 r5, 0x12 {{raw23_21=0}}
    lea16.lo r6, 0x12 {{raw23_21=0}}
    lea16.lo.c1 0xc, 0x0, lea_d_fwd
    memw.write.s0 0xc, r23, 0x248
{_const(12, 0x91203040)}    lea16.lo.c1 0xc, 0x0, lea_d_back
    memw.write.s0 0xc, r23, 0x270
{_const(12, 0x91203040)}    lea16.lo.c1 0xc, 0x3, lea_d_back
    memw.write.s0 0xc, r23, 0x274
lea_d_fwd:
    li24 r30, 0x123456
    memw.write.s0 0x5, r23, 0x240
    memw.write.s0 0x6, r23, 0x244
    memw.write.s0 0x1e, r23, 0x24c
    membs.readz 0x2, r23, 0x290
    memw.write.s0 0x2, r23, 0x250
    membs.readz 0x2, r23, 0x291
    memw.write.s0 0x2, r23, 0x254
    memh4.read 0x10, r23, 0x283
    memw.write.s0 0x10, r23, 0x258
    memw.write.s0 0x11, r23, 0x25c
    memw.write.s0 0x12, r23, 0x260
    memw.write.s0 0x13, r23, 0x264
{_const(5, 0x12345678)}    unit4.f17.submit1 r5, r5
    unit4.f17.read32 r6
    memw.write.s0 0x6, r23, 0x268
{_const(5, 0x12345679)}    unit4.f17.submit1 r5, r5
    unit4.f17.read32 r6
    memw.write.s0 0x6, r23, 0x26c
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
cid_end:
    park.cont cid_end
"""


def core_isa_deep(board, lib):
    """clz4.low8, bfinsn32/rotcombine, byte-lane ops, reverse bit ops, lea14.c1?, memh4 (MA=1/0), unit4.f17."""
    runner, fman = lib.runner, lib.fman
    keys = [
        "clz4_low8",
        "bfinsn32", "rotxor32", "rotand32", "rotor32",
        "addlane8_0", "addlane8_3", "sublane8_2", "andlane8_1", "orlane8_0", "andnlane8_3",
        "addlane8_pub", "addlane8_carry",
        "bset32_reg", "bset32_rev", "bclr32_rev",
        "lea24", "lea16_lo", "lea14_fwd_r0", "li24",
        "membs_80", "membs_7f", "memh4_0", "memh4_1", "memh4_2", "memh4_3",
        "f17_sub1_even", "f17_sub1_odd", "lea14_back_r0", "lea14_back_r3",
    ]
    out = {}
    for label, ofca in [("MA_set", 0x00080000), ("MA_clear", 0x00000000)]:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(CORE_ISA_DEEP_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
        s.wblock(fman.fm(DATA + 0x280), [0x10111213, 0x14151617, 0x18191A1B, 0x1C1D1E1F, 0x807F0000], be=True)
        s.w32(fman.fm(0x83000 + 0x018), ofca, be=True)
        fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
        s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
        r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
        fman.stop_offline(s, pid=0x03)
        h = board.run(s)
        runner.expect_ok(h, f"core_isa_deep[{label}]")
        out[label] = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_isa_deep: memh4 obeys MA and lea14.c1? keeps upper 16 bits",
                 out["MA_set"]["memh4_0"] == "0x1314" and out["MA_clear"]["memh4_0"] == "0x1011"
                 and out["MA_set"]["lea14_back_r0"].startswith("0x912040")
                 and out["MA_set"]["lea14_back_r3"].startswith("0x912000"), str(out))
    return out


PL_OVR_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 pre_ovr {{encoding=b7}}
    xfer14 act_g {{encoding=b7}}
    xfer14 act_y {{encoding=b7}}
    xfer14 act_r {{encoding=b7}}
{BOOT}
pre_ovr:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r26, 0x0c
    ori16 r1, 0x0c00
    memw.write.s0 0x1, r26, 0x0c
    memw.read.s0 0x2, r23, 0x108
    task.set_end_nia 0x9, r2
    task.redispatch
act_g:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x104
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
act_y:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 2
    memw.write.s0 0x1, r23, 0x100
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x104
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
act_r:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 3
    memw.write.s0 0x1, r23, 0x100
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x104
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def policer_override_pmr(board, lib):
    """Policer keep_override (OVCLR=3, pre=3) in RFC-2698/4115 and PMR PBNUM > 0xFF (board 2026-12-11)."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}
    for label, mode, nia, pmr in [
        ("rfc2698_keep_ovr", 0x93800000, 0x004C8010, None),
        ("rfc4115_keep_ovr", 0xA3800000, 0x004C8010, None),
        ("pmr_pbnum_0x110", 0x93800000, 0x004C0001, 0x80020110),
    ]:
        pnum = 0x11 if pmr is not None else 0x10
        cbs, pbs = 10, 10
        ts = cbs << (32 - cbs.bit_length())
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PL_OVR_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        s.w32(fman.fm(DATA + 0x104), 0, be=True)
        s.w32(fman.fm(DATA + 0x108), nia, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(PL + 0x000), 0xE0000000, be=True)
        if pmr is not None:
            s.w32(fman.fm(PL + 0x200 + 4 * RX_PARSE), pmr, be=True)
        for off, val in _pl_profile(pnum, mode=mode, gnia=0x80000002, ynia=0x80000003, rnia=0x80000004,
                                    cbs=cbs, pbs=pbs, cts=ts, pts=ts):
            s.w32(fman.fm(PL + off), val, be=True)
            if off == 0x08C:
                s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00000001, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_override_pmr[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        act = s.r32(fman.fm(DATA + 0x100), be=True)
        fd_st = s.r32(fman.fm(DATA + 0x104), be=True)
        s.w32(fman.fm(PL + 0x08C), (3 << 30) | (pnum << 16) | 0xFFFF, be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        cts_pts = s.rblock(fman.fm(PL + 0x0B4), 2, be=True)
        pctrs = s.rblock(fman.fm(PL + 0x0BC), 5, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_override_pmr[{label}] read")
        out[label] = {
            "act": act.value,
            "fd_status": hex(fd_st.value or 0),
            "cts_pts": [hex(w) for w in (cts_pts.value or [])],
            "profile_ctrs": pctrs.value,
        }
    runner.check("policer_override_pmr: RFC-2698/4115 bucket deduction and PMR low-8 mapping",
                 out["rfc2698_keep_ovr"]["cts_pts"] == ["0x90000000", "0x90000000"]
                 and out["rfc4115_keep_ovr"]["cts_pts"] == ["0x90000000", "0xa0000000"]
                 and out["pmr_pbnum_0x110"]["act"] == 1, str(out))
    return out


def keygen_single_ip_n(board, lib):
    """KeyGen *_N absent on single-IP frame, OR-extract missing DV, and FMKG_AR readback (board 2026-12-11)."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    variants = [
        ("single_ip_n", _kg_partition(0x80000000) + _kg_scheme(
            0, mode=0x80000001, ekfc=0x00038000, fqb=0x2000, hc=0x000000FF)),
        ("or_missing_dv", _kg_partition(0x80000000) + _kg_scheme(
            0, mode=0x80000001, ekfc=0x00000006, ekdv=2 << 22, dv0=0x11223344, fqb=0x3000, hc=0x000000FF,
            gec0=(1 << 31) | (0xFF << 16) | (1 << 15) | (0x0D << 8))),
    ]
    out = {}
    for label, kg_writes in variants:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_EDGE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000000, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        ar_rb = s.r32(fman.fm(KG + 0x1FC), be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480100, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_single_ip_n[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        cnt = s.r32(fman.fm(DATA + 0x100), be=True)
        vals = s.rblock(fman.fm(DATA + 0x200), 5, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_single_ip_n[{label}] read")
        out[label] = {"ar_rb": hex(ar_rb.value or 0), "count": cnt.value, "ic": [hex(w) for w in (vals.value or [])]}
    runner.check("keygen_single_ip_n: *_N uses DV on single-IP and OR missing DV matches board",
                 out["single_ip_n"]["ic"][0] == "0x203f" and out["or_missing_dv"]["ic"][0] == "0x30d6"
                 and out["single_ip_n"]["ar_rb"] == "0x8000", str(out))
    return out


PR_IC_CAPTURE_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_entry {{encoding=b7}}
{BOOT}
rx_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x2, r23, 0x100
    lsl32 r3, r2, 6
    add32 r3, r3, r23
    memw.read.s0 0x1, r26, 0x00
    memw.write.s0 0x1, r3, 0x200
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r3, 0x204
""" + "".join(
    f"    memw.read.s0 0x1, r26, {0x20 + 4 * n:#x}\n    memw.write.s0 0x1, r3, {0x208 + 4 * n:#x}\n"
    for n in range(8)
) + f"""\
    addi16 r2, 1
    memw.write.s0 0x2, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def _run_pr_ic_case(board, lib, cfg, frames, sp_words=None):
    runner, fman = lib.runner, lib.fman
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_IC_CAPTURE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    if sp_words is not None:
        s.wblock(fman.fm(0xC7000), sp_words, be=True)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "pr_ic rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=250, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "pr_ic read")
    out = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out[name] = {"ic0": hex(v[0]), "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
    return out


def parser_cplan_pad_removal(board, lib):
    """Hard parser cplan accumulation/wrap, UDP SSA_ERROR_MASK, and TCP/UDP PAD_REMOVAL inverted rsum."""
    runner = lib.runner
    eth_bm = b"\xff\xff\xff\xff\xff\xff" + bytes.fromhex("024d540002f10800")
    udp_bm = bytearray(struct.pack(">HHHH", 1000, 2000, 12, 0) + b"abcd")
    pseudo_bm = bytes((10, 0, 0, 1, 224, 0, 0, 1, 0, 17)) + len(udp_bm).to_bytes(2, "big")
    udp_bm[6:8] = (~_ones_sum(pseudo_bm + bytes(udp_bm)) & 0xFFFF).to_bytes(2, "big")
    ip4_bm = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp_bm), 1, 0, 64, 17, 0,
                                   bytes((10, 0, 0, 1)), bytes((224, 0, 0, 1))))
    ip4_bm[10:12] = _ip4_csum(ip4_bm).to_bytes(2, "big")
    f_bm = eth_bm + bytes(ip4_bm) + bytes(udp_bm)

    eth_u = bytes.fromhex("024d540002f0024d540002f10800")
    def mk_pad_udp(xor_val):
        u = bytearray(struct.pack(">HHHH", 1000, 2000, 12, 0) + b"abcd")
        ps = bytes((10, 0, 0, 1, 10, 0, 0, 2, 0, 17)) + len(u).to_bytes(2, "big")
        u[6:8] = ((~_ones_sum(ps + bytes(u)) & 0xFFFF) ^ xor_val).to_bytes(2, "big")
        ip = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(u), 2, 0, 64, 17, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
        ip[10:12] = _ip4_csum(ip).to_bytes(2, "big")
        return eth_u + bytes(ip) + bytes(u) + b"\x55" * 14

    tcp_b = bytearray(struct.pack(">HHIIBBHHH", 1234, 5678, 1, 0, 0x50, 0x02, 1024, 0, 0))
    ps_t = bytes((10, 0, 0, 1, 10, 0, 0, 2, 0, 6)) + len(tcp_b).to_bytes(2, "big")
    tcp_b[16:18] = ((~_ones_sum(ps_t + bytes(tcp_b)) & 0xFFFF) ^ 0x1234).to_bytes(2, "big")
    ip_t = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(tcp_b), 3, 0, 64, 6, 0,
                                 bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip_t[10:12] = _ip4_csum(ip_t).to_bytes(2, "big")
    f_tcp_pad_bad = eth_u + bytes(ip_t) + bytes(tcp_b) + b"\x55" * 6

    cfg1 = [0] * 32
    cfg1[2 * 0] = 1 << 28
    cfg1[2 * 5] = 2 << 24
    cfg2 = [0] * 32
    cfg2[2 * 0] = 8 << 28
    cfg2[2 * 5] = 8 << 24
    cfg2[2 * 10] = 1 << 31
    cfg2[2 * 11] = (1 << 31) | (1 << 11)
    out = {
        "cplan_3_pad0": _run_pr_ic_case(board, lib, cfg1, [("bm", f_bm), ("pad_ok", mk_pad_udp(0))]),
        "cplan_wrap_pad1": _run_pr_ic_case(board, lib, cfg2, [
            ("bm", f_bm), ("udp_pad_ok", mk_pad_udp(0)), ("udp_pad_bad", mk_pad_udp(0x0100)), ("tcp_pad_bad", f_tcp_pad_bad),
        ]),
    }
    runner.check("parser_cplan_pad_removal: cplan wrap and inverted PAD_REMOVAL rsum on UDP & TCP",
                 out["cplan_3_pad0"]["bm"]["pr"][1] == "0x80204903"
                 and out["cplan_wrap_pad1"]["bm"]["pr"][1] == "0x80204900"
                 and out["cplan_wrap_pad1"]["udp_pad_ok"]["pr"][2] == "0x7d0ffff"
                 and out["cplan_wrap_pad1"]["udp_pad_bad"]["pr"][2] == "0x7d00100"
                 and out["cplan_wrap_pad1"]["tcp_pad_bad"]["pr"][2] == "0x162e0df4", str(out))
    return out


def soft_parser_ic_ops(board, lib):
    """Soft parser IC writeback (RA 0x30..0x33), 0x0006(0,0), 0x0002 (HB+=WO), WR0-WR1, SHL, OR_IV_LCV."""
    runner = lib.runner
    f_udp = dict(parser_frames())["ipv4-udp"]
    seq = [
        0x0004, 0x0005, 0x0006, 0x2942,
        0x021E, 0x1000, 0x021F, 0x0023, 0x004A, 0x0106, 0x2946,
        0x0602, 0x0002, 0x0000, 0x0000, 0x879E, 0x294A,
        0x0003, 0x5678, 0x1234,
        0x09B3, 0xBABE, 0xCAFE,
        0x1FFF,
    ]
    code = [0] * 32 + seq + ([0] if len(seq) & 1 else [])
    words = [(code[i] << 16) | code[i + 1] for i in range(0, len(code), 2)]
    cfg = [0] * 32
    cfg[2 * 5] = (1 << 10) | 0x20
    out = _run_pr_ic_case(board, lib, cfg, [("udp", f_udp)], sp_words=words)
    runner.check("soft_parser_ic_ops: IC writeback, 0x0006(0,0), HB+=WO, ALU, OR_IV_LCV",
                 out["udp"]["ic0"] == "0xcafebabe"
                 and out["udp"]["pr"][3] == "0x12345678"
                 and out["udp"]["pr"][4] == "0xfdd0"
                 and out["udp"]["pr"][5] == "0x2eff0c", str(out))
    return out


# ----------------------------------------------------------------------------
# Adversarial Run 4 probes (board 2026-12-12)
# ----------------------------------------------------------------------------
ALU_SHIFTS_P25_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(1, 0x01020304)}{_const(2, 0x10203040)}    add32 r3, r1, r2 {{bswap}}
    add32 r4, r1, r2 {{swap8}}
    add32 r5, r1, r2 {{rol16}}
    add32 r6, r1, r2 {{lsr8}}
    add32 r7, r1, r2 {{lsr1}}
    add32 r8, r1, r2 {{low16}}
    add32 r9, r1, r2 {{bitrev8}}
    memw.write.s0 0x3, r23, 0x200
    memw.write.s0 0x4, r23, 0x204
    memw.write.s0 0x5, r23, 0x208
    memw.write.s0 0x6, r23, 0x20c
    memw.write.s0 0x7, r23, 0x210
    memw.write.s0 0x8, r23, 0x214
    memw.write.s0 0x9, r23, 0x218
{_const(1, 0x00FF0000)}{_const(2, 0xFF00FF00)}    add32 r3, r1, r2 {{publish, bswap}}
    li16 r5, 1
    li16 r6, 0
    select32 r4, r5, r6 {{select=p2}}
    memw.write.s0 0x3, r23, 0x21c
    memw.write.s0 0x4, r23, 0x220
    li16 r2, 1
{_const(3, 0xFFFFFFF0)}    li16 r4, 2
    li16 r5, 0x20
    add32 r3, r3, r5 {{publish}}
    add32 r2, r2, r4 {{carry}}
    li16 r6, 5
    li16 r7, 1
    li16 r8, 1
    li16 r9, 2
    sub32 r7, r7, r9 {{publish}}
    sub32 r6, r6, r8 {{borrow}}
    memw.write.s0 0x2, r23, 0x224
    memw.write.s0 0x3, r23, 0x228
    memw.write.s0 0x6, r23, 0x22c
    memw.write.s0 0x7, r23, 0x230
    li16 r3, 7
    li16 r4, 7
    li16 r5, 0x100
    li16 r6, 0x0F
    sub32 r3, r4 {{discard, publish, raw10_6=0}}
    add32 r7, r5, r6 {{select=p1}}
    add32 r8, r5, r6 {{select=!p1}}
    not32 r9, r5, r6 {{select=p1}}
    add32 r10, r5, r6 {{select=p25}}
    add32 r11, r5, r6 {{select=!p25}}
    memw.write.s0 0x7, r23, 0x234
    memw.write.s0 0x8, r23, 0x238
    memw.write.s0 0x9, r23, 0x23c
    memw.write.s0 0xa, r23, 0x240
    memw.write.s0 0xb, r23, 0x244
{_const(1, 0x80000F01)}{_const(2, 0xFFFFFF29)}    lsr32 r3, r1, r2 {{reverse}}
    lsl32 r4, r1, r2 {{reverse}}
    ror32 r5, r1, r2 {{increment_count}}
    asr32 r6, r1, 4
    memw.write.s0 0x3, r23, 0x248
    memw.write.s0 0x4, r23, 0x24c
    memw.write.s0 0x5, r23, 0x250
    memw.write.s0 0x6, r23, 0x254
    li16 r5, 1
    li16 r6, 0
    li16 r9, 0
    subi16 r9, 1 {{publish}}
    li16 r1, 0x0003
    ror32 r3, r1, 1 {{publish, carry}}
    select32 r4, r5, r6 {{select=p0}}
    li16 r9, 1
    subi16 r9, 1 {{publish}}
    li16 r1, 0x001F
    ror32 r7, r1, 4 {{carry}}
    memw.write.s0 0x3, r23, 0x258
    memw.write.s0 0x4, r23, 0x25c
    memw.write.s0 0x7, r23, 0x260
    ; rol32/ror32 {{publish}} p0: count 1 bit=1, count 1 bit=0, count 0
    li16 r9, 1
    subi16 r9, 1 {{publish}}
{_const(1, 0x80000000)}    li16 r2, 1
    rol32 r3, r1, r2 {{publish}}
    select32 r4, r5, r6 {{select=p0}}
    memw.write.s0 0x4, r23, 0x264
    li16 r1, 1
    li16 r2, 1
    ror32 r3, r1, r2 {{publish}}
    select32 r4, r5, r6 {{select=p0}}
    memw.write.s0 0x4, r23, 0x268
{_const(1, 0xFFFFFFFF)}    li16 r2, 0
    rol32 r3, r1, r2 {{publish}}
    select32 r4, r5, r6 {{select=p0}}
    memw.write.s0 0x4, r23, 0x26c
    pcrel24.c2pos c2p_tgt
    nop
c2p_tgt:
    memw.write.s0 0x1e, r23, 0x270
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
asp_end:
    park.cont asp_end
"""


def alu_shifts_rol_p25(board, lib):
    """ALU transforms, carry/borrow, select p25/!p25, shifts/ror33, rol32/ror32 publish p0, pcrel24.c2pos?."""
    runner, fman = lib.runner, lib.fman
    keys = [
        "bswap", "swap8", "rol16", "lsr8", "lsr1", "low16", "bitrev8",
        "add_bswap", "add_bswap_p2", "adc_hi", "adc_lo", "sbb_hi", "sbb_lo",
        "sel_p1", "sel_np1", "not_sel_p1", "sel_p25", "sel_np25",
        "lsr_rev", "lsl_rev", "ror_inc", "asr4",
        "ror33_1", "ror33_1_p0", "ror33_4",
        "rol_pub_p0_b1", "ror_pub_p0_b1", "rol_pub_n0_p0", "pcrel24_c2pos",
    ]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(ALU_SHIFTS_P25_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "alu_shifts_rol_p25")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("alu_shifts_rol_p25: p25=0, !p25=1, rol/ror publish rotated bit in p0",
                 out["sel_p25"] == "0x100" and out["sel_np25"] == "0x10f"
                 and out["rol_pub_p0_b1"] == "0x1" and out["ror_pub_p0_b1"] == "0x1"
                 and out["rol_pub_n0_p0"] == "0x0", str(out))
    return out


MATCH_DUP_WINNER_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r0, 0x5a5a
{_const(8, 0x11223344)}{_const(25, (3 << 24) | (DATA + 0x300))}{_const(24, 0x40000000 | (DATA + 0x400))}    match.set_adbase r24, r24
    ccmatch.lookup 0x26, 0x8
    xfer14.2e5f.comp mdw_pub
    fill.ff
mdw_pub:
    memw.write.s0 0x0, r23, 0x200
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
mdw_end:
    park.cont mdw_end
"""


def match_dup_winner(board, lib):
    """ccmatch.lookup with duplicate matching entries: first matching entry wins (board 2026-12-12)."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(MATCH_DUP_WINNER_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.wblock(fman.fm(DATA + 0x300), [0x11223344, 0x11223344, 0x99999999, 0x00000000], be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x200), 1, be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "match_dup_winner")
    out = {"dup_winner": hex((r.value or [0])[0])}
    runner.check("match_dup_winner: first matching entry wins", out["dup_winner"] == hex(DATA + 0x400), str(out))
    return out


def _parser_l234_frames():
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")
    base_udp = dict(parser_frames())["ipv4-udp"]
    f_qinq = eth + b"\x88\xa8\x00\x64\x81\x00\x00\xc8" + base_udp[12:]
    rth = bytes([60, 0, 0, 0, 0, 0, 0, 0])
    dstopt = bytes([17, 0, 1, 4, 0, 0, 0, 0])
    udp6 = bytearray(struct.pack(">HHHH", 1000, 2000, 16, 0) + b"12345678")
    p6 = src6 + dst6 + len(udp6).to_bytes(4, "big") + bytes((0, 0, 0, 17))
    udp6[6:8] = (~_ones_sum(p6 + bytes(udp6)) & 0xFFFF).to_bytes(2, "big")
    pay_rt = rth + dstopt + bytes(udp6)
    f_v6_rt_dst = eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(pay_rt), 43, 64) + src6 + dst6 + pay_rt
    afrag = struct.pack(">BBHI", 17, 0, 0x0000, 0x12345678)
    pay_af = afrag + bytes(udp6)
    f_v6_afrag = eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(pay_af), 44, 64) + src6 + dst6 + pay_af
    def mk_v4(ver_ihl, totlen, ident, flags=0, proto=17, pay=bytes(26)):
        ip = bytearray(struct.pack(">BBHHHBBH4s4s", ver_ihl, 0, totlen, ident, flags, 64, proto, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
        ip[10:12] = _ip4_csum(ip).to_bytes(2, "big")
        return eth + b"\x08\x00" + bytes(ip) + pay
    f_v4_frag1 = mk_v4(0x45, 40, 5, 0x2000, 17, struct.pack(">HHHH", 1000, 2000, 20, 0x1234) + b"abcdefgh1234" + bytes(6))
    f_v4_frag2 = mk_v4(0x45, 40, 5, 0x0001, 17, b"0123456789abcdef0123" + bytes(6))
    tcp_opt = bytearray(struct.pack(">HHIIBBHHH", 1234, 5678, 1, 0, 0x71, 0xC2, 1024, 0, 0) + b"\x01" * 8 + b"abcd")
    ps_t1 = bytes((10, 0, 0, 1, 10, 0, 0, 2, 0, 6)) + len(tcp_opt).to_bytes(2, "big")
    tcp_opt[16:18] = (~_ones_sum(ps_t1 + bytes(tcp_opt)) & 0xFFFF).to_bytes(2, "big")
    tcp_sf = bytearray(struct.pack(">HHIIBBHHH", 1234, 5678, 1, 0, 0x50, 0x03, 1024, 0, 0) + b"abcd" * 2)
    ps_t2 = bytes((10, 0, 0, 1, 10, 0, 0, 2, 0, 6)) + len(tcp_sf).to_bytes(2, "big")
    tcp_sf[16:18] = (~_ones_sum(ps_t2 + bytes(tcp_sf)) & 0xFFFF).to_bytes(2, "big")
    return [
        ("qinq", f_qinq),
        ("v6_rt_dst", f_v6_rt_dst),
        ("v6_afrag", f_v6_afrag),
        ("v4_ihl16", mk_v4(0x44, 40, 1)),
        ("v4_ver5", mk_v4(0x55, 40, 2)),
        ("v4_tl16", mk_v4(0x45, 16, 3)),
        ("v4_tl100", mk_v4(0x45, 100, 4)),
        ("v4_frag1", f_v4_frag1),
        ("v4_frag2", f_v4_frag2),
        ("tcp_opt_ecn", mk_v4(0x45, 20 + len(tcp_opt), 6, 0, 6, bytes(tcp_opt))),
        ("tcp_synfin", mk_v4(0x45, 20 + len(tcp_sf), 7, 0, 6, bytes(tcp_sf))),
    ]


def parser_l234_deep(board, lib):
    """Hard parser QinQ, IPv6 routing+destopt & atomic frag, IPv4 errors (ihl/ver/totlen) & frags, TCP opt/ECN."""
    runner, fman = lib.runner, lib.fman
    frames = _parser_l234_frames()
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_l234_deep rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=400, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_l234_deep read")
    out = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out[name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
    runner.check("parser_l234_deep: atomic frag non-fragment, IPv4 error advance, totlen<ihl -> UDP error",
                 out["count"] == 11
                 and out["v6_afrag"]["pr"][1] == "0x40004900"
                 and out["v4_ihl16"]["fbase_off"] == 34
                 and out["v4_tl16"]["pr"][1] == "0x80005200"
                 and out["qinq"]["pr"][0] == "0x1000c100", str(out))
    return out


def parser_v6_errs_tcp_e3(board, lib):
    """Hard parser IPv6 errors (ver5/pay0/pay200/duphop) and padded TCP error 3 (o+doff > ip_end <= frame)."""
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")
    hop1, hop2 = bytes([0, 0, 1, 4, 0, 0, 0, 0]), bytes([17, 0, 1, 4, 0, 0, 0, 0])
    pay_dh = hop1 + hop2 + bytes(16)
    tcp_e3 = struct.pack(">HHIIBBHHH", 1234, 5678, 1, 0, 0x60, 0x02, 1024, 0, 0) + b"\x00" * 6
    ip4_e3 = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 40, 1, 0, 64, 6, 0, bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip4_e3[10:12] = _ip4_csum(ip4_e3).to_bytes(2, "big")
    frames = [
        ("v6_ver5", eth + b"\x86\xdd" + struct.pack(">IHBB", 0x50000000, 16, 17, 64) + src6 + dst6 + bytes(16)),
        ("v6_pay0", eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, 0, 17, 64) + src6 + dst6 + bytes(16)),
        ("v6_pay200", eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, 200, 17, 64) + src6 + dst6 + bytes(16)),
        ("v6_duphop", eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(pay_dh), 0, 64) + src6 + dst6 + pay_dh),
        ("tcp_e3_padded", eth + b"\x08\x00" + bytes(ip4_e3) + tcp_e3),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_v6_errs_tcp_e3 rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=300, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_v6_errs_tcp_e3 read")
    out = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out[name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
    runner.check("parser_v6_errs_tcp_e3: IPv6 error NxtHdr/rsum/IPPID and TCP error 0x33",
                 out["count"] == 5
                 and out["v6_ver5"]["pr"][2] == "0x11ffff" and out["v6_ver5"]["fbase_off"] == 14
                 and out["v6_duphop"]["fbase_off"] == 62 and out["v6_duphop"]["pr"][2] == "0x1204"
                 and out["tcp_e3_padded"]["pr"][1] == "0x80003300", str(out))
    return out


KG_PL_CONC_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_kg {{encoding=b7}}
    xfer14 rx_pl_g {{encoding=b7}}
    xfer14 rx_pl_r {{encoding=b7}}
{BOOT}
rx_kg:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r26, 0x10
    memw.write.s0 0x1, r23, 0x200
    memw.read.s0 0x1, r26, 0x1c
    memw.write.s0 0x1, r23, 0x204
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
rx_pl_g:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 10
    memw.write.s0 0x1, r23, 0x100
    memw.read.s0 0x1, r26, 0x10
    memw.write.s0 0x1, r23, 0x200
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x204
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
rx_pl_r:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 20
    memw.write.s0 0x1, r23, 0x100
    memw.read.s0 0x1, r26, 0x10
    memw.write.s0 0x1, r23, 0x200
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x204
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def keygen_vlan_pl(board, lib):
    """KeyGen VLAN1/VLANN (single & double VLAN), L4 error fallback, and KeyGen -> Policer concatenation."""
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    eth = bytes.fromhex("024d540002f0024d540002f1")
    f_1vlan = eth + b"\x81\x00\x00\x64" + pf["ipv4-udp"][12:]
    f_2vlan = eth + b"\x88\xa8\x00\x64\x81\x00\x00\xc8" + pf["ipv4-udp"][12:]
    f_badl4, f_udp = pf["ipv4-udp-badl4"], pf["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("single_vlan_n", f_1vlan, _kg_partition(0x80000000) + _kg_scheme(
            0, mode=0x80000001, ekfc=1 << 27, fqb=0x2000, hc=0x000000FF), None),
        ("double_vlan_1n", f_2vlan, _kg_partition(0x80000000) + _kg_scheme(
            0, mode=0x80000001, ekfc=(1 << 28) | (1 << 27), fqb=0x2000, hc=0x000000FF), None),
        ("l4_bad_csum", f_badl4, _kg_partition(0x80000000) + _kg_scheme(
            0, mode=0x80000001, ekfc=0x00000006, fqb=0x3000, hc=0x000000FF), None),
        ("kg_to_pl", f_udp, _kg_partition(0x80000000) + _kg_scheme(
            0, mode=0xC04C8000, ekfc=0x00000006, fqb=0x4000, hc=0x000000FF, ppc=0x00000015), 0x15),
    ]
    out = {}
    for label, frame, kg_writes, pl_pnum in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_PL_CONC_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000000, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        if pl_pnum is not None:
            s.w32(fman.fm(PL + 0x000), 0xE0000000, be=True)
            for off, val in _pl_profile(pl_pnum, mode=0xC8000000, gnia=0x80000002, ynia=0x80000002, rnia=0x80000003):
                s.w32(fman.fm(PL + off), val, be=True)
                if off == 0x08C:
                    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480100, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_vlan_pl[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        tag = s.r32(fman.fm(DATA + 0x100), be=True)
        vals = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_vlan_pl[{label}] read")
        out[label] = {"tag": tag.value, "vals": [hex(w) for w in (vals.value or [])]}
    runner.check("keygen_vlan_pl: single/double VLAN, bad-L4 DV, and KeyGen -> Policer",
                 out["single_vlan_n"]["vals"][0] == "0x2078"
                 and out["double_vlan_1n"]["vals"][0] == "0x200e"
                 and out["l4_bad_csum"]["vals"][0] == "0x30b4"
                 and out["kg_to_pl"]["tag"] == 20 and out["kg_to_pl"]["vals"] == ["0x40d6", "0x804"], str(out))
    return out


# ----------------------------------------------------------------------------
# Adversarial Run 5 probes (board 2026-12-12)
# ----------------------------------------------------------------------------
def _capture_p0_15(dst_off, tag):
    lines = ["    li16 r20, 0\n"]
    for n in range(16):
        lines.append(
            f"    brbitset14 r31, {31 - n}, {tag}_s{n}\n"
            f"    xfer14 {tag}_n{n} {{encoding=b7}}\n"
            f"{tag}_s{n}:\n"
            f"    ori16 r20, {1 << n:#x}\n"
            f"{tag}_n{n}:\n"
        )
    lines.append(f"    memw.write.s0 0x14, r23, {dst_off:#x}\n")
    return "".join(lines)


CORE_PRED_CRC_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(3, 0x80000003)}{_const(4, 0x00008009)}    sub32 r3, r4 {{discard, publish, raw10_6=0}}
{_capture_p0_15(0x200, "p5c0")}
{_const(3, 0x7FFFFFFF)}{_const(4, 0xFFFFFFFF)}    sub32 r3, r4 {{discard, publish, raw10_6=0}}
{_capture_p0_15(0x204, "p5c1")}
    li16 r3, 5
    li16 r4, 5
    sub32 r3, r4 {{discard, publish, raw10_6=0}}
{_capture_p0_15(0x208, "p5c2")}
    li16 r3, 0x8000
    li16 0x8000 {{discard, publish, raw20_16=3}}
{_capture_p0_15(0x20c, "p5c3")}
{_const(3, 0x0000FFFF)}    addi16 r3, 1 {{publish}}
    memw.write.s0 0x3, r23, 0x210
{_capture_p0_15(0x214, "p5c4")}
{_const(1, 0x12345678)}{_const(2, 0x00000010)}    add32 r3, r1, r2 {{increment}}
    sub32 r4, r1, r2 {{decrement}}
    not32 r5, r1 {{encoding=f64}}
    li16 r17, 0x55
    add32 r1, r2 {{discard, raw10_6=17}}
    memw.write.s0 0x3, r23, 0x218
    memw.write.s0 0x4, r23, 0x21c
    memw.write.s0 0x5, r23, 0x220
    memw.write.s0 0x11, r23, 0x224
    membu.readz 0x2, r23, 0x280
    memw.write.s0 0x2, r23, 0x228
{_capture_p0_15(0x22c, "p5c5")}
    memw.readz 0x2, r23, 0x284
    memw.write.s0 0x2, r23, 0x230
{_capture_p0_15(0x234, "p5c6")}
{_const(10, DATA + 0x290)}    li16 r12, 8
    crc16.init
    csum.setup
    csum.accum r12, r10, 0x0
    crc16.result r6
    memw.write.s0 0x6, r23, 0x238
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p5c_end:
    park.cont p5c_end
"""


def core_predicates_crc16(board, lib):
    """Full 16-bit cmp32 predicate bank, testi16, addi16 {publish}, readz predicates, and CRC-16/KERMIT."""
    runner, fman = lib.runner, lib.fman
    keys = [
        "cmp_ovf_slt", "cmp_ovf_ult", "cmp_eq", "testi16_p",
        "addi16_val", "addi16_p", "add_inc", "sub_dec", "not_f64", "add_discard_r17",
        "membu_val", "membu_p", "memw_zero_val", "memw_zero_p", "crc16_123456789",
    ]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_PRED_CRC_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.wblock(fman.fm(DATA + 0x280), [0x80112233, 0x00000000], be=True)
    s.wblock(fman.fm(DATA + 0x290), [0x31323334, 0x35363738, 0x39000000], be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_predicates_crc16")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_predicates_crc16: full predicate bank and CRC-16/KERMIT match board",
                 out["cmp_ovf_slt"] == "0xf00" and out["cmp_ovf_ult"] == "0x93bd"
                 and out["crc16_123456789"] == "0x2189", str(out))
    return out


PL_PRE_TEST_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 pre_col {{encoding=b7}}
    xfer14 act_g {{encoding=b7}}
    xfer14 act_y {{encoding=b7}}
    xfer14 act_r {{encoding=b7}}
{BOOT}
pre_col:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r26, 0x0c
    memw.read.s0 0x3, r23, 0x10c
    or32 r1, r1, r3
    memw.write.s0 0x1, r26, 0x0c
    memw.read.s0 0x2, r23, 0x108
    task.set_end_nia 0x9, r2
    task.redispatch
act_g:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x104
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
act_y:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 2
    memw.write.s0 0x1, r23, 0x100
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x104
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
act_r:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 3
    memw.write.s0 0x1, r23, 0x100
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x104
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def policer_fls_precolour(board, lib):
    """Policer FLS_L4/L2+FCS/RBFLS, DPMR, FMBM_RFCA pre-colour vs IC+0x0c write (board 2026-12-12)."""
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    f_udp, f_arp = pf["ipv4-udp"], pf["arp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        # (label, frame, rfca_color, use_pre_col, pre_or, nia, dpmr, pnum, mode, cbs, pbs)
        ("fls_l4_26_green", f_udp, 0, False, 0, 0x004C8010, None, 0x10, 0x9000E000, 26, 26),
        ("fls_l4_25_red", f_udp, 0, False, 0, 0x004C8010, None, 0x10, 0x9000E000, 25, 25),
        ("fls_l2_fcs_64_green", f_udp, 0, False, 0, 0x004C8010, None, 0x10, 0x90003400, 64, 64),
        ("fls_l2_fcs_63_red", f_udp, 0, False, 0, 0x004C8010, None, 0x10, 0x90003400, 63, 63),
        ("fls_l3_rbfls1_arp", f_arp, 0, False, 0, 0x004C8010, None, 0x10, 0x9000BC00, 64, 64),
        ("dpmr_brn2_p23", f_udp, 0, False, 0, 0x004C0003, 0x00020020, 0x23, 0x90800000, 10, 10),
        ("rfca_yellow_4115", f_udp, 1, False, 0, 0x004C8010, None, 0x10, 0xA0800000, 10, 10),
        ("rfca_ovr_2698", f_udp, 3, False, 0, 0x004C8010, None, 0x10, 0x93800000, 10, 10),
        ("rfca_ovr_4115", f_udp, 3, False, 0, 0x004C8010, None, 0x10, 0xA3800000, 10, 10),
        ("ic_yellow_ignored_by_pl", f_udp, 0, True, 0x0400, 0x004C8010, None, 0x10, 0xA0800000, 10, 10),
        ("ic_red_overwritten_by_blind_y", f_udp, 0, True, 0x0800, 0x004C8010, None, 0x10, 0xC4000000, 10, 10),
    ]
    out = {}
    for label, frame, color, use_pre, pre_or, nia, dpmr, pnum, mode, cbs, pbs in cases:
        cts = cbs << (32 - cbs.bit_length())
        pts = pbs << (32 - pbs.bit_length())
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PL_PRE_TEST_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        s.w32(fman.fm(DATA + 0x104), 0, be=True)
        s.w32(fman.fm(DATA + 0x108), nia, be=True)
        s.w32(fman.fm(DATA + 0x10C), pre_or, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(PL + 0x000), 0xE0000000, be=True)
        if dpmr is not None:
            s.w32(fman.fm(PL + 0x200), dpmr, be=True)
            s.w32(fman.fm(PL + 0x200 + 4 * RX_PARSE), 0, be=True)
        for off, val in _pl_profile(pnum, mode=mode, gnia=0x80000002, ynia=0x80000003, rnia=0x80000004,
                                    cbs=cbs, pbs=pbs, cts=cts, pts=pts):
            s.w32(fman.fm(PL + off), val, be=True)
            if off == 0x08C:
                s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x024), 0x803C0000 | (color << 26), be=True)
        s.w32(fman.fm(base + 0x028), 0x00000001 if use_pre else nia, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_fls_precolour[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        act = s.r32(fman.fm(DATA + 0x100), be=True)
        fd_st = s.r32(fman.fm(DATA + 0x104), be=True)
        s.w32(fman.fm(PL + 0x08C), (3 << 30) | (pnum << 16) | 0xFFFF, be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        cts_pts = s.rblock(fman.fm(PL + 0x0B4), 2, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_fls_precolour[{label}] read")
        out[label] = {
            "act": act.value,
            "fd_status": hex(fd_st.value or 0),
            "cts_pts": [hex(w) for w in (cts_pts.value or [])],
        }
    runner.check("policer_fls_precolour: FLS, DPMR, RFCA pre-colour, and IC+0x0c writeback rules",
                 out["fls_l4_26_green"]["act"] == 1 and out["fls_l4_25_red"]["act"] == 3
                 and out["rfca_yellow_4115"]["act"] == 2 and out["rfca_yellow_4115"]["cts_pts"] == ["0xa0000000", "0x90000000"]
                 and out["ic_yellow_ignored_by_pl"]["act"] == 1 and out["ic_yellow_ignored_by_pl"]["fd_status"] == "0x404"
                 and out["ic_red_overwritten_by_blind_y"]["act"] == 2 and out["ic_red_overwritten_by_blind_y"]["fd_status"] == "0x404",
                 str(out))
    return out


KG_KOMV_PROBE_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_kg {{encoding=b7}}
{BOOT}
rx_kg:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r26, 0x10
    memw.write.s0 0x1, r23, 0x200
    memw.read.s0 0x1, r26, 0x14
    memw.write.s0 0x1, r23, 0x204
    li16 r1, 0
    memw.write.s0 0x1, r26, 0x14
    memw.read.s0 0x1, r26, 0x48
    memw.write.s0 0x1, r23, 0x208
    memw.read.s0 0x1, r26, 0x4c
    memw.write.s0 0x1, r23, 0x20c
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def keygen_komv_sym(board, lib):
    """KeyGen KOMV + VSP (IC[0x10]/IC[0x14]) and symmetric hash (XOR) with GEC0/GEC1 (board 2026-12-12)."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("komv_vsp", _kg_partition(0x80000000) + _kg_scheme(
            0, mode=0x80000001, ekfc=0x001C0006, fqb=0x2000, hc=0x000000FF,
            vsp=(4 << 24) | (0x0F << 12) | 0x10, om=0xC0000055)),
        ("sym_with_gec", _kg_partition(0x80000000) + _kg_scheme(
            0, mode=0x80000001, ekfc=0x00180006, fqb=0x2000, hc=0xC00000FF,
            gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x0B << 8) | 12,
            gec1=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x0B << 8) | 16)),
    ]
    out = {}
    for label, kg_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_KOMV_PROBE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000000, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480100, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_komv_sym[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        cnt = s.r32(fman.fm(DATA + 0x100), be=True)
        vals = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_komv_sym[{label}] read")
        out[label] = {"count": cnt.value, "vals": [hex(w) for w in (vals.value or [])]}
    runner.check("keygen_komv_sym: KOMV/VSP and symmetric GEC hash match board",
                 out["komv_vsp"]["vals"] == ["0x1800208c", "0x55000000", "0x54f08f1e", "0xd20798c"]
                 and out["sym_with_gec"]["vals"][2:] == ["0xb8dc5ec8", "0x10103538"], str(out))
    return out


def parser_mcast_sp_full(board, lib):
    """Hard parser Eth mcast / IPv4 bcast / IPv6 mcast / OTHER_L4, plus Soft Parser full ALU/concat/CLM/CMP."""
    runner = lib.runner
    f_udp = dict(parser_frames())["ipv4-udp"]
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6_mc = bytes.fromhex("ff020000000000000000000000000001")
    eth_mc = bytes.fromhex("01005e000001024d540002f10800")
    ip4_bc = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 46, 1, 0, 64, 99, 0,
                                   bytes((10, 0, 0, 1)), bytes((255, 255, 255, 255))))
    ip4_bc[10:12] = _ip4_csum(ip4_bc).to_bytes(2, "big")
    f_mc_bc_99 = eth_mc + bytes(ip4_bc) + b"\xaa\xbb" * 13
    f_v6_mc_99 = bytes.fromhex("024d540002f0024d540002f186dd") + struct.pack(">IHBB", 0x60000000, 16, 99, 64) + src6 + dst6_mc + b"\x11\x22" * 8
    cfg1 = [0] * 32
    cfg1[2 * 0], cfg1[2 * 5], cfg1[2 * 6] = 1 << 24, 2 << 28, 3 << 24
    seq = [
        0x021E, 0xF0F0, 0x021F, 0x0FF0, 0x0074, 0x0186, 0x0050, 0x0010,
        0x00C0, 0x0005, 0x2942, 0x8796, 0xC186, 0x2946, 0x0001, 0x0040,
        0x00C0, 0x00FF, 0x0042, 0x007A, 0x0037, 0x021E, 0xDEAD, 0x2942, 0x1FFF,
    ]
    code = [0] * 32 + seq + ([0] if len(seq) & 1 else [])
    words = [(code[i] << 16) | code[i + 1] for i in range(0, len(code), 2)]
    cfg2 = [0] * 32
    cfg2[2 * 5], cfg2[2 * 5 + 1] = (1 << 10) | 0x20, 0xA5000000
    out = {
        "mcast_bcast_99": _run_pr_ic_case(board, lib, cfg1, [("v4_mc_bc_99", f_mc_bc_99), ("v6_mc_99", f_v6_mc_99)]),
        "sp_full_isa": _run_pr_ic_case(board, lib, cfg2, [("udp", f_udp)], sp_words=words),
    }
    runner.check("parser_mcast_sp_full: mcast/bcast/OTHER_L4 and Soft Parser full ISA match board",
                 out["mcast_bcast_99"]["v4_mc_bc_99"]["pr"][1] == "0x80b00003"
                 and out["mcast_bcast_99"]["v6_mc_99"]["pr"][1] == "0x40a00004"
                 and out["sp_full_isa"]["udp"]["pr"][3] == "0xa50000ff"
                 and out["sp_full_isa"]["udp"]["pr"][4] == "0xff5004", str(out))
    return out


# ----------------------------------------------------------------------------
# Adversarial Pass 6 probes (board 2026-12-12, clean pass #1)
# ----------------------------------------------------------------------------
CALLS_JMPTBL_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 0
    li16 r3, 0
    li16 r4, 0
    li16 r6, 0
    lea16.lo.c1 0x4, 0x0, c6_sub
    callind r4
    ori16 r1, 0x1
    ori16 r1, 0x2
    lea16.lo.c1 0x6, 0x0, c6_hop
    indirect r6 {{next}}
    ori16 r1, 0x4
    ori16 r1, 0x8
c6_hop:
    li16 r9, 0
    brbitclr.ind r9, 31, r4
    ori16 r1, 0x10
    xfer14 c6_after {{encoding=b7}}
c6_sub:
    add32 r2, r30, r31
    add32 r3, r3, r4 {{increment}}
    brbitset.ind r3, 0, r30
    ori16 r1, 0x20
c6_after:
    memw.write.s0 0x1, r23, 0x200
    memw.write.s0 0x2, r23, 0x204
    li16 r1, 0
    li16 r5, 0x47
    jmptbl r5, jt6_1, 4
    ori16 r1, 0x100
jt6_1:
    ori16 r1, 1
    xfer14 jt6_1d {{encoding=b7}}
    ori16 r1, 2
    xfer14 jt6_1d {{encoding=b7}}
    ori16 r1, 4
    xfer14 jt6_1d {{encoding=b7}}
    ori16 r1, 8
jt6_1d:
    memw.write.s0 0x1, r23, 0x208
    li16 r1, 0
    li16 r5, 3
    jmptbl r5, jt6_2, 2 {{next}}
    ori16 r1, 0x100
jt6_2:
    ori16 r1, 1
    xfer14 jt6_2d {{encoding=b7}}
    ori16 r1, 2
jt6_2d:
    memw.write.s0 0x1, r23, 0x20c
{_const(0, 0x12345678)}    memd.write.s0 0x1f, r23, 0x280
    memw.read.s0 0x1, r23, 0x280
    memw.read.s0 0x2, r23, 0x284
    memw.write.s0 0x1, r23, 0x210
    memw.write.s0 0x2, r23, 0x214
{_const(1, 0x12345678)}    andnhi16 r1, 0x0F0F
    orhi16 r1, 0xA000
    ornhi16 r1, 0xFFF0
    andhi16 r1, 0xFF0F
    addhi16 r1, 0x0001
    subhi16 r1, 0x0002
    memw.write.s0 0x1, r23, 0x218
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
c6_end:
    park.cont c6_end
"""


def core_calls_jmptbl_hi(board, lib):
    """callind, indirect {next}, brbitclr/set.ind, jmptbl, memd.write.s0 0x1f, hi16 immediate ops."""
    runner, fman = lib.runner, lib.fman
    keys = ["call_path", "call_link", "jmptbl_47", "jmptbl_next", "memd_r31_w0", "memd_r31_w1", "hi16_ops"]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CALLS_JMPTBL_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.wblock(fman.fm(DATA + 0x280), [0xEEEEEEEE, 0xEEEEEEEE], be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_calls_jmptbl_hi")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_calls_jmptbl_hi: indirect calls, jmptbl, memd r31 zeros, hi16 ops",
                 out["call_path"] == "0x26" and out["jmptbl_47"] == "0x8" and out["jmptbl_next"] == "0x102"
                 and out["memd_r31_w0"] == "0x0" and out["memd_r31_w1"] == "0x0"
                 and out["hi16_ops"] == "0xb00e0000", str(out))
    return out


VSP_PROBE_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_stage1 {{encoding=b7}}
    xfer14 rx_stage2 {{encoding=b7}}
{BOOT}
rx_stage1:
    lihi16 r23, 0x{DATA >> 16:x}
    frame.icad_spid.read r1
    memw.write.s0 0x1, r23, 0x200
{_const(1, 0x00500002)}    task.set_end_nia 0x9, r1
    task.redispatch
rx_stage2:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r26, 0x00
    memw.write.s0 0x1, r23, 0x204
    memw.read.s0 0x1, r26, 0x04
    memw.write.s0 0x1, r23, 0x208
    memw.read.s0 0x1, r26, 0x08
    memw.write.s0 0x1, r23, 0x20c
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000E0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def vsp_storage_profile(board, lib):
    """VSP entry 3 (BPID 41, start margin 0x20) via FMBM_RPP[VSPE]+FMBM_RFQID[B0], NIA_PREPARE & NIA_RETURN."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    vsp_bpid, vsp_buf = BPID + 1, PR_POOL_BASE + 0x10000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(VSP_PROBE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_drain(fman.BP_CE, fman.BP_CI, vsp_bpid, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 4)
    s.bm_fill(fman.BP_CE, fman.BP_CI, vsp_bpid, vsp_buf, 2048, 4)
    s.wblock(vsp_buf + 3 * 2048, [0] * 32, be=True)
    vsp3 = 0xDC000 + 3 * 0x40
    s.wblock(fman.fm(vsp3), [0] * 16, be=True)
    s.w32(fman.fm(vsp3 + 0x00), (1 << 31) | (vsp_bpid << 16) | 2048, be=True)
    s.w32(fman.fm(vsp3 + 0x24), 0x80200000, be=True)
    s.w32(fman.fm(0x80304 + 4 * (RX_PARSE - 1)), 0x60000000, be=True)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    s.w32(fman.fm(base + 0x000), 0, be=True)
    s.w32(fman.fm(base + 0x030), 0x01000000, be=True)
    s.w32(fman.fm(base + 0x060), 0x03000100, be=True)
    s.w32(fman.fm(base + 0x074), 0x00000002, be=True)
    s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
    h = board.run(s)
    runner.expect_ok(h, "vsp_storage_profile rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_udp)], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    fd = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
    ddr_w = s.rblock(vsp_buf + 3 * 2048 + 0x20, 4, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    s.bm_drain(fman.BP_CE, fman.BP_CI, vsp_bpid, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "vsp_storage_profile read")
    out = {
        "count": cnt.value,
        "spid_and_fd": [hex(w) for w in (fd.value or [])],
        "ddr_at_margin_0x20": [hex(w) for w in (ddr_w.value or [])],
    }
    runner.check("vsp_storage_profile: VSP pool 41 & start margin 0x20 match board",
                 out["count"] == 1 and out["spid_and_fd"] == ["0x103", "0x290009", "0x10011800", "0x200003c"]
                 and out["ddr_at_margin_0x20"] == ["0x24d5400", "0x2f0024d", "0x540002f1", "0x8004500"], str(out))
    return out


PL_CAT_PROBE_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act_g {{encoding=b7}}
    xfer14 act_y {{encoding=b7}}
    xfer14 act_r {{encoding=b7}}
    xfer14 act_d {{encoding=b7}}
{BOOT}
act_g:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x104
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
act_y:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 2
    memw.write.s0 0x1, r23, 0x100
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x104
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
act_r:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 3
    memw.write.s0 0x1, r23, 0x100
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x104
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
act_d:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 4
    memw.write.s0 0x1, r23, 0x100
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x104
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def policer_concat_and_pre(board, lib):
    """Policer profile concatenation (0x10 -> 0x11), RFC-2698 pre=Y/R, RFC-4115 pre=R, uninit pre=Y."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    ts10 = 10 << (32 - (10).bit_length())
    cases = [
        ("concat_10_to_11", 0, [
            _pl_profile(0x10, mode=0x90800000, gnia=0x804C8011, ynia=0x80000002, rnia=0x80000003, cbs=10, pbs=10, cts=ts10, pts=ts10),
            _pl_profile(0x11, mode=0x90800000, gnia=0x80000001, ynia=0x80000002, rnia=0x80000003, cbs=10, pbs=10, cts=0, pts=0),
        ]),
        ("rfc2698_pre_yellow", 1, [
            _pl_profile(0x10, mode=0x90800000, gnia=0x80000001, ynia=0x80000002, rnia=0x80000003, cbs=10, pbs=10, cts=ts10, pts=ts10),
        ]),
        ("rfc2698_pre_red", 2, [
            _pl_profile(0x10, mode=0x90800000, gnia=0x80000001, ynia=0x80000002, rnia=0x80000003, cbs=10, pbs=10, cts=ts10, pts=ts10),
        ]),
        ("rfc4115_pre_red", 2, [
            _pl_profile(0x10, mode=0xA0800000, gnia=0x80000001, ynia=0x80000002, rnia=0x80000003, cbs=10, pbs=10, cts=ts10, pts=ts10),
        ]),
        ("uninit_pre_yellow", 1, [_pl_profile(0x10, mode=0x00000000)]),
    ]
    out = {}
    for label, color, profs in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PL_CAT_PROBE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        s.w32(fman.fm(DATA + 0x104), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(PL + 0x000), 0xE0000004, be=True)
        for prof in profs:
            for off, val in prof:
                s.w32(fman.fm(PL + off), val, be=True)
                if off == 0x08C:
                    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x024), 0x803C0000 | (color << 26), be=True)
        s.w32(fman.fm(base + 0x028), 0x004C8010, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_concat_and_pre[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        act = s.r32(fman.fm(DATA + 0x100), be=True)
        fd_st = s.r32(fman.fm(DATA + 0x104), be=True)
        s.w32(fman.fm(PL + 0x08C), (3 << 30) | (0x10 << 16) | 0xFFFF, be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        cts_pts = s.rblock(fman.fm(PL + 0x0B4), 2, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_concat_and_pre[{label}] read")
        out[label] = {"act": act.value, "fd_status": hex(fd_st.value or 0),
                      "cts_pts": [hex(w) for w in (cts_pts.value or [])]}
    runner.check("policer_concat_and_pre: concatenation, pre-Y/R, uninit pre-Y",
                 out["concat_10_to_11"]["act"] == 3 and out["rfc2698_pre_yellow"]["act"] == 2
                 and out["uninit_pre_yellow"]["act"] == 4 and out["uninit_pre_yellow"]["fd_status"] == "0x604", str(out))
    return out


def soft_parser_pa_wo_cmp(board, lib):
    """Soft parser FMPR_SXPAW (LD_PA_WR concat=0/1), LD_RA_WR concat=1, CMP WR0 vs IV, WO=WR0 / WO+=WR1."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    seq = [
        0x1012, 0x1432, 0x2B46, 0x3212, 0x3A32, 0x442A, 0x3344, 0x1122,
        0x021E, 0xBAD0, 0x021E, 0x0001, 0x0080, 0x021F, 0x0001, 0x0083,
        0x0000, 0x0000, 0x879E, 0x294A, 0x1FFF,
    ]
    code = [0] * 32 + seq + ([0] if len(seq) & 1 else [])
    words = [(code[i] << 16) | code[i + 1] for i in range(0, len(code), 2)]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_IC_CAPTURE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    s.wblock(fman.fm(0xC7000), words, be=True)
    s.w32(fman.fm(0xC7800), 0x11223344, be=True)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * 5] = (1 << 10) | 0x20
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "soft_parser_pa_wo_cmp rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_udp)], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    rec = s.rblock(fman.fm(DATA + 0x200), 10, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "soft_parser_pa_wo_cmp read")
    v = rec.value or [0] * 10
    out = {"count": cnt.value, "pr": [hex(w) for w in v[2:10]]}
    runner.check("soft_parser_pa_wo_cmp: PA load, RA concat, CMP IV, WO=WR/WO+=WR",
                 out["count"] == 1 and out["pr"][4] == "0x11223344" and out["pr"][5] == "0x2eff0c", str(out))
    return out


# ----------------------------------------------------------------------------
# Adversarial Pass 7 probes (board 2026-12-12, clean pass #2)
# ----------------------------------------------------------------------------
IMM_CARRY_CSUM_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r4, 5
    li16 r5, 0
    subi16 r5, 1 {{publish}}
    subhi16 r4, 0 {{borrow}}
    memw.write.s0 0x4, r23, 0x200
    memw.write.s0 0x5, r23, 0x204
    linv16 r6, 0x00FF
    linvhi16 r7, 0x00FF
{_const(8, 0x1234FFFF)}    andnlo16 r8, 0x00F0
    li16 r9, 0
    ornlo16 r9, 0xFFFE
    li16 r10, 0x00FF
    xori16 r10, 0x0F0F
    andi16 r10, 0x0FF0
    memw.write.s0 0x6, r23, 0x208
    memw.write.s0 0x7, r23, 0x20c
    memw.write.s0 0x8, r23, 0x210
    memw.write.s0 0x9, r23, 0x214
    memw.write.s0 0xa, r23, 0x218
{_const(6, 0x80000000)}    bclr32 r5, r6, 31 {{publish}}
    li16 r1, 1
    li16 r2, 0
    select32 r3, r1, r2 {{select=p1}}
    bset32 r4, r5, 0
    memw.write.s0 0x5, r23, 0x21c
    memw.write.s0 0x3, r23, 0x220
    memw.write.s0 0x4, r23, 0x224
{_const(10, 0x08000000 | (DATA + 0x281))}    li16 r12, 19
    csum.init
    csum.setup
    csum.accum r12, r10, 0x0
    csum.result r11
    memw.write.s0 0xb, r23, 0x228
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
ic7_end:
    park.cont ic7_end
"""


def core_imm_carry_csum(board, lib):
    """subi16+subhi16 {borrow}, linv/andnlo/ornlo/xori/andi16, bclr32 {publish}, odd tagged csum.accum."""
    runner, fman = lib.runner, lib.fman
    keys = [
        "subhi_borrow_hi", "subhi_borrow_lo", "linv16", "linvhi16", "andnlo16",
        "ornlo16", "xori_andi", "bclr_res", "bclr_p1", "bset_0", "csum_tagged_odd",
    ]
    hdr = bytes.fromhex("00450000730000400040110000c0a80001c0a800c7000000")
    words = [int.from_bytes(hdr[i:i + 4], "big") for i in range(0, len(hdr), 4)]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(IMM_CARRY_CSUM_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.wblock(fman.fm(DATA + 0x280), words, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_imm_carry_csum")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_imm_carry_csum: borrow chain, imm16 ops, bclr32 publish, odd tagged csum",
                 out["subhi_borrow_hi"] == "0x4" and out["subhi_borrow_lo"] == "0xffffffff"
                 and out["bclr_p1"] == "0x1" and out["csum_tagged_odd"] == "0x479e", str(out))
    return out


def parser_dcl4c_3vlan_zero_csum(board, lib):
    """Hard parser DCL4C on bad TCP/UDP, IPv4 vs IPv6 UDP checksum=0, VLAN+ARP, and Triple-VLAN."""
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")
    udp0 = struct.pack(">HHHH", 1000, 2000, 26, 0) + b"a" * 18
    ip4_u0 = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp0), 1, 0, 64, 17, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip4_u0[10:12] = _ip4_csum(ip4_u0).to_bytes(2, "big")
    f_v4_udp0 = eth + b"\x08\x00" + bytes(ip4_u0) + udp0
    f_v6_udp0 = eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(udp0), 17, 64) + src6 + dst6 + udp0
    f_vlan_arp = eth + b"\x81\x00\x00\x64" + pf["arp"][12:]
    f_3vlan = eth + b"\x88\xa8\x00\x0a\x81\x00\x00\x14\x81\x00\x00\x1e" + pf["ipv4-udp"][12:]
    tcp_bad = struct.pack(">HHIIBBHHH", 1234, 5678, 1, 0, 0x50, 0x02, 1024, 0x1234, 0) + b"x" * 12
    ip4_tb = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(tcp_bad), 2, 0, 64, 6, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip4_tb[10:12] = _ip4_csum(ip4_tb).to_bytes(2, "big")
    f_tcp_bad = eth + b"\x08\x00" + bytes(ip4_tb) + tcp_bad
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}
    for label, rfne_hi, frames in [
        ("normal", 0x00000000, [("v4_udp0", f_v4_udp0), ("v6_udp0", f_v6_udp0), ("vlan_arp", f_vlan_arp), ("triple_vlan", f_3vlan)]),
        ("dcl4c", 0x10000000, [("bad_udp_dcl4c", pf["ipv4-udp-badl4"]), ("bad_tcp_dcl4c", f_tcp_bad)]),
    ]:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PR_EDGE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        if rfne_hi:
            s.w32(fman.fm(base + 0x000), 0, be=True)
            s.w32(fman.fm(base + 0x020), rfne_hi | 0x00440000, be=True)
            s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"parser_dcl4c_3vlan_zero_csum[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f) for _, f in frames], listen_ms=250, gap_ms=30)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        cnt = s.r32(fman.fm(DATA + 0x100), be=True)
        recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"parser_dcl4c_3vlan_zero_csum[{label}] read")
        sub = {"count": cnt.value}
        for (name, _), r in zip(frames, recs):
            v = r.value or [0] * 10
            sub[name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
        out[label] = sub
    runner.check("parser_dcl4c_3vlan_zero_csum: DCL4C, UDP csum=0, VLAN+ARP, Triple-VLAN",
                 out["normal"]["v4_udp0"]["fd_status"] == "0x0" and out["normal"]["v6_udp0"]["fd_status"] == "0x24"
                 and out["normal"]["triple_vlan"]["fbase_off"] == 54
                 and out["dcl4c"]["bad_udp_dcl4c"]["fd_status"] == "0x10000000"
                 and out["dcl4c"]["bad_tcp_dcl4c"]["fd_status"] == "0x10000000", str(out))
    return out


def keygen_cplan_bmch_shift(board, lib):
    """KeyGen indirect selection with CPLAN=3 -> CPP group 1 -> plan entry 11 + BMCL + HC shift/mask."""
    runner, fman = lib.runner, lib.fman
    eth_bm = b"\xff\xff\xff\xff\xff\xff" + bytes.fromhex("024d540002f10800")
    udp_bm = bytearray(struct.pack(">HHHH", 1000, 2000, 12, 0) + b"abcd")
    ps_bm = bytes((10, 0, 0, 1, 224, 0, 0, 1, 0, 17)) + len(udp_bm).to_bytes(2, "big")
    udp_bm[6:8] = (~_ones_sum(ps_bm + bytes(udp_bm)) & 0xFFFF).to_bytes(2, "big")
    ip4_bm = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp_bm), 1, 0, 64, 17, 0,
                                   bytes((10, 0, 0, 1)), bytes((224, 0, 0, 1))))
    ip4_bm[10:12] = _ip4_csum(ip4_bm).to_bytes(2, "big")
    f_bm = eth_bm + bytes(ip4_bm) + bytes(udp_bm)
    base = 0x80000 + RX_PARSE * 0x1000
    kg_writes = (
        _kg_partition(0x60000000, cpp=1)
        + _kg_plans(1, [0x0, 0x0, 0x0, 0x24000000, 0x0, 0x0, 0x0, 0x0])
        + _kg_scheme(1, mode=0x80000001, mv=0x80000000, ekfc=KG_FIVE_TUPLE, fqb=0x1000, hc=0x000000FF)
        + _kg_scheme(2, mode=0x80000001, mv=0x24000000, ekfc=KG_FIVE_TUPLE, fqb=0x2000,
                     hc=(8 << 24) | 0x0003FC, bmcl=0xF0FFFFFF)
    )
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(KG_KOMV_PROBE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    s.w32(fman.fm(KG + 0x000), 0x80000000, be=True)
    for off, val in kg_writes:
        s.w32(fman.fm(KG + off), val, be=True)
        if off == 0x1FC:
            s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * 0], cfg[2 * 5] = 1 << 28, 2 << 24
    for hxs, mask in KG_LCV.items():
        cfg[2 * hxs + 1] = mask
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    s.w32(fman.fm(base + 0x000), 0, be=True)
    s.w32(fman.fm(base + 0x028), 0x00480200, be=True)
    s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
    h = board.run(s)
    runner.expect_ok(h, "keygen_cplan_bmch_shift rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_bm)], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    vals = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "keygen_cplan_bmch_shift read")
    out = {"count": cnt.value, "vals": [hex(w) for w in (vals.value or [])]}
    runner.check("keygen_cplan_bmch_shift: CPLAN/CPP indirect selection, BMCL, HC shift",
                 out["count"] == 1 and out["vals"][0] == "0x2078"
                 and out["vals"][2:] == ["0x78d613e5", "0x87f07958"], str(out))
    return out


def bman_multipool_ring_wrap(board, lib):
    """BMan 3-pool isolation (BPID 40/41/42) and >8 consecutive portal acquires (ring wrap)."""
    runner, fman = lib.runner, lib.fman
    p0, p1, p2 = BPID, BPID + 1, BPID + 2
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.bman_init(s)
    for p in (p0, p1, p2):
        s.bm_drain(fman.BP_CE, fman.BP_CI, p, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, p0, BUFFERS, 0x1000, 12)
    s.bm_fill(fman.BP_CE, fman.BP_CI, p1, BUFFERS + 0x100000, 0x1000, 4)
    s.bm_fill(fman.BP_CE, fman.BP_CI, p2, BUFFERS + 0x200000, 0x1000, 2)
    c_init = [s.r32(fman.BMAN + fman.B_POOL_CONTENT + 4 * p, be=True) for p in (p0, p1, p2)]
    acqs_p0 = [s.bm_acquire(fman.BP_CE, fman.BP_CI, p0) for _ in range(10)]
    acq_p1 = s.bm_acquire(fman.BP_CE, fman.BP_CI, p1)
    acq_p2 = s.bm_acquire(fman.BP_CE, fman.BP_CI, p2)
    c_mid = [s.r32(fman.BMAN + fman.B_POOL_CONTENT + 4 * p, be=True) for p in (p0, p1, p2)]
    drains = [s.bm_drain(fman.BP_CE, fman.BP_CI, p, max_count=64) for p in (p0, p1, p2)]
    c_end = [s.r32(fman.BMAN + fman.B_POOL_CONTENT + 4 * p, be=True) for p in (p0, p1, p2)]
    h = board.run(s)
    runner.expect_ok(h, "bman_multipool_ring_wrap")
    out = {
        "counts_init": [r.value for r in c_init],
        "counts_mid": [r.value for r in c_mid],
        "counts_end": [r.value for r in c_end],
        "drains": [r.value for r in drains],
        "p0_addrs": [hex(r.value["addr"]) for r in acqs_p0],
        "p1_addr": hex(acq_p1.value["addr"]),
        "p2_addr": hex(acq_p2.value["addr"]),
    }
    runner.check("bman_multipool_ring_wrap: pool isolation and 12-acquire ring wrap",
                 out["counts_init"] == [12, 4, 2] and out["counts_mid"] == [2, 3, 1]
                 and out["counts_end"] == [0, 0, 0] and out["p1_addr"] == "0x940103000"
                 and out["p2_addr"] == "0x940201000", str(out))
    return out


# ---------------------------------------------------------------------------
# Pass 8: Parser truncation/UDP pad, KeyGen bad-IP/EOF, Policer PSI/bounds, Core wrap/ALU
# ---------------------------------------------------------------------------
def parser_trunc_and_udp_pad(board, lib):
    """Hard parser truncated TCP/UDP, IPv4 IHL>len, IPv6 ext overrun & late Hop-by-Hop, UDP len<ip_end."""
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")
    ip_t = bytearray(struct.pack(">BBHHHBBH4s4s", 0x4B, 0, 46, 1, 0, 64, 6, 0,
                                 bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))) + b"\x01" * 24)
    ip_t[10:12] = _ip4_csum(ip_t).to_bytes(2, "big")
    ip_u = bytearray(struct.pack(">BBHHHBBH4s4s", 0x4B, 0, 46, 2, 0, 64, 17, 0,
                                 bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))) + b"\x01" * 24)
    ip_u[10:12] = _ip4_csum(ip_u).to_bytes(2, "big")
    ip_big = bytearray(struct.pack(">BBHHHBBH4s4s", 0x4F, 0, 46, 3, 0, 64, 17, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))) + b"\x01" * 26)
    hop_big = bytes([17, 10, 1, 4, 0, 0, 0, 0]) + bytes(16)
    rth = bytes([0, 0, 0, 0, 0, 0, 0, 0])
    hop_late = bytes([17, 0, 1, 4, 0, 0, 0, 0])
    pay_rh = rth + hop_late + bytes(16)
    udp_short = struct.pack(">HHHH", 1000, 2000, 12, 0x1234) + b"abcd" + b"\xaa" * 16
    ip_us = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp_short), 4, 0, 64, 17, 0,
                                  bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip_us[10:12] = _ip4_csum(ip_us).to_bytes(2, "big")
    frames = [
        ("tcp_trunc", eth + b"\x08\x00" + bytes(ip_t) + b"\x12\x34"),
        ("udp_trunc", eth + b"\x08\x00" + bytes(ip_u) + b"\x56\x78"),
        ("v4_ihl60", eth + b"\x08\x00" + bytes(ip_big)),
        ("v6_ext_trunc", eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(hop_big), 0, 64) + src6 + dst6 + hop_big),
        ("v6_rt_hop", eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(pay_rh), 43, 64) + src6 + dst6 + pay_rh),
        ("udp_lt_ip_bad", eth + b"\x08\x00" + bytes(ip_us) + udp_short),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_trunc_and_udp_pad rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=300, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_trunc_and_udp_pad read")
    out = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out[name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
    runner.check("parser_trunc_and_udp_pad: truncated TCP/UDP/IPv4/IPv6-ext and UDP len<ip_end",
                 out["count"] == 6
                 and out["tcp_trunc"]["pr"][1:3] == ["0x81003100", "0x263f"]
                 and out["udp_trunc"]["pr"][1:3] == ["0x81005100", "0x6a8c"]
                 and out["v4_ihl60"]["pr"][1:3] == ["0x82200000", "0x11ffff"]
                 and out["v6_ext_trunc"]["pr"][1:3] == ["0x42200000", "0x11ffff"]
                 and out["v6_rt_hop"]["pr"][1] == "0x42400000"
                 and out["udp_lt_ip_bad"]["pr"][1] == "0x80004800", str(out))
    return out


def keygen_bad_ip_and_eof(board, lib):
    """KeyGen known-field and GEC extraction on bad-IPv4-checksum frame and GEC EOF default value."""
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    f_bad_ip, f_udp = pf["ipv4-badcsum"], pf["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("bad_ip_known", f_bad_ip, _kg_partition(0x80000000) + _kg_scheme(
            0, mode=0x80000001, ekfc=1 << 20, ekdv=2 << 18, dv0=0x11223344, fqb=0x2000, hc=0x000000FF)),
        ("bad_ip_gec", f_bad_ip, _kg_partition(0x80000000) + _kg_scheme(
            0, mode=0x80000001, ekfc=0, ekdv=2 << 22, dv0=0x11223344, fqb=0x2000, hc=0x000000FF,
            gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x0B << 8) | 12)),
        ("gec_eof", f_udp, _kg_partition(0x80000000) + _kg_scheme(
            0, mode=0x80000001, ekfc=0, ekdv=2 << 22, dv0=0xAABBCCDD, fqb=0x3000, hc=0x000000FF,
            gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x40 << 8) | 100)),
    ]
    out = {}
    for label, frame, kg_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_KOMV_PROBE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000000, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480100, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_bad_ip_and_eof {label} rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        cnt = s.r32(fman.fm(DATA + 0x100), be=True)
        vals = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_bad_ip_and_eof {label} read")
        out[label] = {"count": cnt.value, "vals": [hex(w) for w in (vals.value or [])]}
    runner.check("keygen_bad_ip_and_eof: bad IPv4 csum extracts real field, GEC EOF uses DV",
                 out["bad_ip_known"]["vals"][0] == "0x209d"
                 and out["bad_ip_gec"]["vals"][0] == "0x20b4"
                 and out["gec_eof"]["vals"][0] == "0x30b4", str(out))
    return out


def policer_psi_and_boundaries(board, lib):
    """Policer FMPL_PAR[PSI] bulk init, CBS/PBS=0, RFC-2698 B==PTS boundary, FLS_FULL FCS=0/1."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    s.w32(fman.fm(PL + 0x008), 0xFFFFFFFF, be=True)
    s.w32(fman.fm(PL + 0x090), 0x80000000, be=True)
    s.w32(fman.fm(PL + 0x094), 0x80000001, be=True)
    s.w32(fman.fm(PL + 0x08C), (1 << 31) | (1 << 29) | 0xC000, be=True)
    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
    evr_psi = s.r32(fman.fm(PL + 0x008), be=True)
    s.w32(fman.fm(PL + 0x08C), (3 << 30) | (0x7F << 16) | 0xFFFF, be=True)
    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
    p7f = s.rblock(fman.fm(PL + 0x090), 2, be=True)
    s.w32(fman.fm(PL + 0x08C), (3 << 30) | (0xFF << 16) | 0xFFFF, be=True)
    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
    pff = s.rblock(fman.fm(PL + 0x090), 2, be=True)
    h_psi = board.run(s)
    runner.expect_ok(h_psi, "policer_psi_and_boundaries psi")
    out = {"psi": {"evr": hex(evr_psi.value or 0),
                   "p7f": [hex(w) for w in (p7f.value or [])], "pff": [hex(w) for w in (pff.value or [])]}}
    cases = [
        ("r2698_cbs0_pbs0", 0x90800000, 0, 0, 0, 0),
        ("r4115_cbs0_pbs0", 0xA0800000, 0, 0, 0, 0),
        ("r2698_b_eq_pts", 0x90800000, 1, 2, 0, 1 << 30),
        ("fls_full_fcs0_60", 0x9000F000, 60, 60, 60 << 26, 60 << 26),
        ("fls_full_fcs1_60", 0x9000F400, 60, 60, 60 << 26, 60 << 26),
    ]
    for label, mode, cbs, pbs, cts, pts in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PL_CAT_PROBE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        s.w32(fman.fm(DATA + 0x104), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(PL + 0x000), 0xE0000004, be=True)
        for off, val in _pl_profile(0x10, mode=mode, cbs=cbs, pbs=pbs, cts=cts, pts=pts):
            s.w32(fman.fm(PL + off), val, be=True)
            if off == 0x08C:
                s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x004C8010, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_psi_and_boundaries {label} rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        act = s.r32(fman.fm(DATA + 0x100), be=True)
        fd_st = s.r32(fman.fm(DATA + 0x104), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_psi_and_boundaries {label} read")
        out[label] = {"act": act.value, "fd_status": hex(fd_st.value or 0)}
    runner.check("policer_psi_and_boundaries: PSI init, CBS/PBS=0, B==PTS yellow, FLS_FULL FCS",
                 out["psi"]["evr"] == "0x80000000" and out["psi"]["pff"] == ["0x80000000", "0x80000001"]
                 and out["r2698_cbs0_pbs0"]["act"] == 3 and out["r4115_cbs0_pbs0"]["act"] == 3
                 and out["r2698_b_eq_pts"]["act"] == 2 and out["fls_full_fcs0_60"]["act"] == 1
                 and out["fls_full_fcs1_60"]["act"] == 3, str(out))
    return out


CORE_WRAP_EDGE_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(6, 0x12345678)}{_const(7, 0xAABBCCDD)}    bfins32 r7, r6, 4, 27, 24
    memw.write.s0 0x7, r23, 0x200
{_const(7, 0xAABBCCDD)}    bfinsn32 r7, r6, 4, 27, 24
    memw.write.s0 0x7, r23, 0x204
{_const(7, 0xAABBCCDD)}    rotxor32 r7, r6, 4, 27, 24
    memw.write.s0 0x7, r23, 0x208
{_const(7, 0xAABBCCDD)}    rotand32 r7, r6, 4, 27, 24
    memw.write.s0 0x7, r23, 0x20c
{_const(7, 0xAABBCCDD)}    rotor32 r7, r6, 4, 27, 24
    memw.write.s0 0x7, r23, 0x210
{_const(2, 0xFFFFFFFF)}    addlane8 r9, r2, 3, 0x01 {{publish}}
    memw.write.s0 0x9, r23, 0x214
{_capture_p0_15(0x218, "p8al")}
    li16 r2, 0
    sublane8 r9, r2, 0, 0x01 {{publish}}
    memw.write.s0 0x9, r23, 0x21c
{_capture_p0_15(0x220, "p8sl")}
    li16 r9, 0
    subi16 r9, 1 {{publish}}
{_const(1, 0xFFFFFFFF)}    li16 r2, 0
    add32 r3, r1, r2 {{carry, publish}}
    memw.write.s0 0x3, r23, 0x224
{_capture_p0_15(0x228, "p8adc")}
    li16 r9, 0
    subi16 r9, 1 {{publish}}
    li16 r1, 0
    li16 r2, 0
    sub32 r3, r1, r2 {{borrow, publish}}
    memw.write.s0 0x3, r23, 0x22c
{_capture_p0_15(0x230, "p8sbb")}
    li16 r0, 0x9999
    li16 r1, 0x8888
    memh4.read 0x1e, r23, 0x280
    memw.write.s0 0x1e, r23, 0x234
    memw.write.s0 0x0, r23, 0x238
    memw.write.s0 0x1, r23, 0x23c
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p8c_end:
    park.cont p8c_end
"""


def core_wrap_and_edge_alu(board, lib):
    """Core ISA: circular-wrap bfins/rotcombine, addlane8/sublane8/adc/sbb p0..p15, memh4.read stop at r31."""
    runner, fman = lib.runner, lib.fman
    keys = [
        "bfins_wrap", "bfinsn_wrap", "rotxor_wrap", "rotand_wrap", "rotor_wrap",
        "addlane_val", "addlane_p", "sublane_val", "sublane_p",
        "adc_val", "adc_p", "sbb_val", "sbb_p",
        "memh4_r30", "memh4_r0", "memh4_r1",
    ]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_WRAP_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.wblock(fman.fm(DATA + 0x280), [0x11223344, 0x55667788], be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_wrap_and_edge_alu")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_wrap_and_edge_alu: circular wrap, lane/carry predicates, memh4.read r31 stop",
                 out["bfins_wrap"] == "0x23bbccc1" and out["rotxor_wrap"] == "0x89bbccdc"
                 and out["addlane_p"] == "0x10bb" and out["sbb_p"] == "0x2c4d"
                 and out["memh4_r30"] == "0x1122" and out["memh4_r0"] == "0x9999"
                 and out["memh4_r1"] == "0x8888", str(out))
    return out


# ---------------------------------------------------------------------------
# Pass 9: KeyGen L4-err/NSS/PL, Policer override/FLMC/refill, Parser v6-trunc/SP-32b-ALU, Core shifts/D68
# ---------------------------------------------------------------------------
KG_P9_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_a1 {{encoding=b7}}
    xfer14 rx_a2 {{encoding=b7}}
{BOOT}
rx_a1:
    li16 r5, 1
    xfer14 common {{encoding=b7}}
rx_a2:
    li16 r5, 2
common:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.write.s0 0x5, r23, 0x100
    memw.read.s0 0x4, r26, 0x0c
    memw.write.s0 0x4, r23, 0x200
    memw.read.s0 0x4, r26, 0x10
    memw.write.s0 0x4, r23, 0x204
    memw.read.s0 0x4, r26, 0x14
    memw.write.s0 0x4, r23, 0x208
    memw.read.s0 0x4, r26, 0x48
    memw.write.s0 0x4, r23, 0x20c
    memw.read.s0 0x4, r26, 0x4c
    memw.write.s0 0x4, r23, 0x210
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def keygen_l4err_nss_pl(board, lib):
    """KeyGen L4-error default-value extraction, NSS on no-match/direct SI=0, and MODE[PL] Policer chaining."""
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    f_badl4, f_udp = pf["ipv4-udp-badl4"], pf["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("l4_bad_known", f_badl4, 0x00480100, 0x80000002, 5,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=(1 << 15) | (1 << 14), ekdv=(2 << 12) | (2 << 10),
             dv0=0x11223344, fqb=0x2000, hc=0x000000FF), None),
        ("l4_bad_gec", f_badl4, 0x00480100, 0x80000002, 5,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, ekdv=2 << 22, dv0=0x11223344, fqb=0x2000, hc=0x000000FF,
             gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x1E << 8) | 0), None),
        ("nss_nomatch", f_udp, 0x00480200, 0x80000002, 3,
         _kg_partition(0x80000000) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, mv=0xFFFFFFFF, ekfc=0, fqb=0x2000, hc=0x000000FF), None),
        ("direct_si0", f_udp, 0x00480100, 0x80000002, 3,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x00000001, ekfc=0, fqb=0x2000, hc=0x000000FF), None),
        ("kg_to_pl_chain", f_udp, 0x00480100, 0x80000001, 3,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0xC04C8000, ekfc=0, fqb=0x2000, hc=0x000000FF, ppc=0x00000015),
         _pl_profile(0x15, mode=0x80800000, gnia=0x80000002, ynia=0x80000001, rnia=0x80000001)),
    ]
    out = {}
    for label, frame, rfpne, gcr, nwords, kg_writes, pl_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P9_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), gcr, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        if pl_writes is not None:
            s.w32(fman.fm(PL + 0x000), 0xE0000001, be=True)
            for off, val in pl_writes:
                s.w32(fman.fm(PL + off), val, be=True)
                if off == 0x08C:
                    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), rfpne, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_l4err_nss_pl {label} rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        act = s.r32(fman.fm(DATA + 0x100), be=True)
        vals = s.rblock(fman.fm(DATA + 0x200), nwords, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_l4err_nss_pl {label} read")
        out[label] = {"act": act.value, "vals": [hex(w) for w in (vals.value or [])]}
    runner.check("keygen_l4err_nss_pl: L4-error DV, NSS on no-match/SI=0, MODE[PL] Policer chain",
                 out["l4_bad_known"]["vals"][1] == "0x203f" and out["l4_bad_gec"]["vals"][1] == "0x20b4"
                 and out["nss_nomatch"]["act"] == 2 and out["nss_nomatch"]["vals"][0] == "0x4004"
                 and out["direct_si0"]["act"] == 2 and out["direct_si0"]["vals"][0] == "0x4004"
                 and out["kg_to_pl_chain"]["act"] == 2 and out["kg_to_pl_chain"]["vals"][2] == "0x150000", str(out))
    return out


def policer_override_flmc_refill(board, lib):
    """Policer keep-override bucket decrement, FLMC gated by STEN, CBS=64 shift, and FMFP_TSP refill saturation."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    eth = bytes.fromhex("024d540002f0024d540002f1")
    f_other_l3 = eth + b"\x88\xb5" + bytes(range(1, 47))
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("keep_override", f_udp, 0xE0000004, 3, False,
         _pl_profile(0x10, mode=0x90800003, cir=0, pir=0, cbs=10, pbs=10, cts=10 << 28, pts=10 << 28)),
        ("flmc_sten0", f_other_l3, 0xA0000004, 0, False,
         _pl_profile(0x10, mode=0x9000E000, cir=0, pir=0, cbs=100, pbs=100, cts=100 << 25, pts=100 << 25)),
        ("cbs_pow2_64", f_udp, 0xE0000004, 0, False,
         _pl_profile(0x10, mode=0x9000F000, cir=0, pir=0, cbs=64, pbs=64, cts=60 << 25, pts=60 << 25)),
        ("refill_sat", f_udp, 0xE0000004, 0, True,
         _pl_profile(0x10, mode=0x90800000, cir=0xFFFFFFFF, pir=0xFFFFFFFF, cbs=10, pbs=10, cts=0, pts=0)),
    ]
    out = {}
    for label, frame, gcr, rfca_color, enable_ts, pl_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PL_CAT_PROBE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        s.w32(fman.fm(DATA + 0x104), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        if enable_ts:
            s.w32(fman.fm(0xC3060), 0x80000000, be=True)
        s.w32(fman.fm(PL + 0x030), 0, be=True)
        s.w32(fman.fm(PL + 0x034), 0, be=True)
        s.w32(fman.fm(PL + 0x000), gcr, be=True)
        for off, val in pl_writes:
            s.w32(fman.fm(PL + off), val, be=True)
            if off == 0x08C:
                s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        if rfca_color:
            s.w32(fman.fm(base + 0x024), (rfca_color << 26) | 0x00080000, be=True)
        s.w32(fman.fm(base + 0x028), 0x004C8010, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_override_flmc_refill {label} rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=50)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        act = s.r32(fman.fm(DATA + 0x100), be=True)
        fd_st = s.r32(fman.fm(DATA + 0x104), be=True)
        flmc = s.r32(fman.fm(PL + 0x034), be=True)
        tpc = s.r32(fman.fm(PL + 0x030), be=True)
        s.w32(fman.fm(PL + 0x08C), (3 << 30) | (0x10 << 16) | 0xFFFF, be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        pe_cts = s.r32(fman.fm(PL + 0x090 + 9 * 4), be=True)
        pe_pts = s.r32(fman.fm(PL + 0x090 + 10 * 4), be=True)
        pe_gpc = s.r32(fman.fm(PL + 0x090 + 11 * 4), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_override_flmc_refill {label} read")
        out[label] = {
            "act": act.value, "fd_status": hex(fd_st.value or 0),
            "flmc": flmc.value, "tpc": tpc.value,
            "cts": hex(pe_cts.value or 0), "pts": hex(pe_pts.value or 0), "gpc": pe_gpc.value,
        }
    runner.check("policer_override_flmc_refill: override decrement, FLMC STEN=0, CBS=64, refill sat",
                 out["keep_override"]["cts"] == "0x90000000" and out["flmc_sten0"]["flmc"] == 0
                 and out["flmc_sten0"]["fd_status"] == "0x100" and out["cbs_pow2_64"]["cts"] == "0x0"
                 and out["refill_sat"]["cts"] == "0x90000000", str(out))
    return out


SP_P9_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_entry {{encoding=b7}}
{BOOT}
rx_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x200
    memw.read.s0 0x1, r26, 0x18
    memw.write.s0 0x1, r23, 0x204
    memw.read.s0 0x1, r26, 0x1c
    memw.write.s0 0x1, r23, 0x208
    memw.read.s0 0x1, r26, 0x24
    memw.write.s0 0x1, r23, 0x20c
    memw.read.s0 0x1, r26, 0x2c
    memw.write.s0 0x1, r23, 0x210
    memw.read.s0 0x4, r28, 0x0
    orhi16 r28, 0x0400
    memw.read.s0 0x5, r28, 0x0
    xor32 r4, r4, r5
    memw.write.s0 0x4, r23, 0x214
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def parser_v6_trunc_opts_sp(board, lib):
    """Hard parser IPv6 <40B & ext-vs-frame-len, IPv4 options+UDP, and Soft Parser 32-bit ADD/SUB/0x0006/CMP/CLM."""
    from fman_emu.parser import IPV6_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")
    vlans3 = b"\x81\x00\x00\x01\x81\x00\x00\x02\x81\x00\x00\x03"
    v6_34 = struct.pack(">IHBB", 0x60000000, 12, 17, 64) + src6 + dst6[:10]
    udp_opt = bytearray(struct.pack(">HHHH", 1234, 5678, 12, 0) + b"TEST")
    ps_opt = bytes((10, 0, 0, 1, 10, 0, 0, 2, 0, 17)) + len(udp_opt).to_bytes(2, "big")
    udp_opt[6:8] = (~_ones_sum(ps_opt + bytes(udp_opt)) & 0xFFFF).to_bytes(2, "big")
    ip_opt = bytearray(struct.pack(">BBHHHBBH4s4s", 0x46, 0, 24 + len(udp_opt), 5, 0, 64, 17, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))) + b"\x01\x01\x01\x01")
    ip_opt[10:12] = _ip4_csum(ip_opt).to_bytes(2, "big")
    frames = [
        ("v6_hdr_trunc", eth + vlans3 + b"\x86\xdd" + v6_34),
        ("v6_ext_4b", eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, 4, 0, 64) + src6 + dst6 + bytes([17, 0, 1, 4, 0, 0, 0, 0])),
        ("v4_opts_udp", eth + b"\x08\x00" + bytes(ip_opt) + bytes(udp_opt) + bytes(10)),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_v6_trunc_opts_sp rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=250, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_v6_trunc_opts_sp read")
    out = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out[name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}

    seq = 0x20
    hw = [
        # 1) 0x0006 double-carry (0xFFFF + 0xFFFFFFFFFFFFFFFF -> 0xFFFF) & 0 + 0 -> 0x0000
        0x0200 | (15 << 1) | 0, 0xFFFF,
        0x0200 | (63 << 1) | 1, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
        0x0006,
        0x2800 | (1 << 8) | (0x49 << 1) | 0,
        0x0004, 0x0005, 0x0006,
        0x2800 | (1 << 8) | (0x4B << 1) | 0,
        # 2) 32-bit WR0 + WR1 -> WR1 (preserves WR1[63:32]=0x22222222, wraps low32 to 0!)
        0x0200 | (63 << 1) | 0, 0xFFFF, 0xFFFF, 0x1111, 0x1111,
        0x0200 | (63 << 1) | 1, 0x0001, 0x0000, 0x2222, 0x2222,
        0x004C,  # WR1 = (WR1 & ~M32) | ((WR0 + WR1) & M32) -> 0x22222222_00000000
        # 3) CMP WR0(=0x11111111_FFFFFFFF) vs WR1(=0x22222222_00000000): WR0 < WR1!
        0x0078 | 3, seq + 29,  # if WR0 < WR1 jump to ok
        0x0800 | (1 << 7) | 0x4F, 0xBAD0,
        0x1800 | 0x3FE,
        # ok (at seq + 29): store low 2B of WR1 (0x0000) to RA[0x4C..0x4D], 0x5A5A to RA[0x4E..0x4F], CLM, RETURN_HXS
        0x2800 | (1 << 8) | (0x4D << 1) | 1,
        0x0800 | (1 << 7) | 0x4F, 0x5A5A,
        0x0001,
        0x1800 | 0x3FE,
    ]
    buf = bytearray(0x200)
    for k, w in enumerate(hw):
        buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
    sp32 = [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(SP_P9_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    s.wblock(fman.fm(0xC7000), sp32, be=True)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * IPV6_HXS] = SSA_EN | seq
    cfg[2 * IPV6_HXS + 1] = 0x12345678
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_v6_trunc_opts_sp sp rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", dict(parser_frames())["ipv6-udp"])], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    sp_cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    sp_vals = s.rblock(fman.fm(DATA + 0x200), 6, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h3 = board.run(s)
    runner.expect_ok(h3, "parser_v6_trunc_opts_sp sp read")
    out["sp_v6"] = {"count": sp_cnt.value, "vals": [hex(w) for w in (sp_vals.value or [])]}
    runner.check("parser_v6_trunc_opts_sp: IPv6 <40B, ext vs frame len, IPv4 opts, SP 32-bit ADD",
                 out["count"] == 3 and out["v6_hdr_trunc"]["pr"][2] == "0x11ffff"
                 and out["v6_hdr_trunc"]["pr"][4] == "0xffff2000"
                 and out["v6_ext_4b"]["pr"][1] == "0x41105100"
                 and out["v4_opts_udp"]["pr"][1] == "0x81004900"
                 and out["sp_v6"]["vals"] == ["0x4", "0xffff0000", "0x5a5a", "0x40004900", "0x12345678", "0x0"],
                 str(out))
    return out


CORE_SHIFTS_D68_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(1, 0x80000001)}    li16 r2, 0
    lsr32 r3, r1, r2 {{reverse, publish}}
    memw.write.s0 0x3, r23, 0x200
{_capture_p0_15(0x204, "p9lsr")}
    lsl32 r3, r1, r2 {{reverse, publish}}
    memw.write.s0 0x3, r23, 0x208
{_capture_p0_15(0x20c, "p9lsl")}
    asr32 r3, r1, 31 {{publish}}
    memw.write.s0 0x3, r23, 0x210
{_capture_p0_15(0x214, "p9asr")}
    li16 r9, 0
    subi16 r9, 1 {{publish}}
{_const(1, 0x12345678)}    ror32 r3, r1, 0 {{carry, publish}}
    memw.write.s0 0x3, r23, 0x218
{_capture_p0_15(0x21c, "p9rc0")}
    li16 r9, 0
    subi16 r9, 1 {{publish}}
    ror32 r3, r1, 31 {{carry, publish}}
    memw.write.s0 0x3, r23, 0x220
{_capture_p0_15(0x224, "p9rc31")}
    li16 r9, 0
    addi16 r9, 0 {{publish}}
    li16 r4, 0
    bset32 r4, r4, 0 {{reverse, select=p1}}
    memw.write.s0 0x4, r23, 0x228
    bset32 r4, r4, 31 {{reverse, select=!p1}}
    memw.write.s0 0x4, r23, 0x22c
    bset32 r4, r4, 31 {{reverse, select=p1}}
    memw.write.s0 0x4, r23, 0x230
{_const(6, 0x11223344)}{_const(7, 0xAABBCC00)}    bfins32 r7, r6, 0x0, 24, 0
    memw.write.s0 0x7, r23, 0x234
{_const(7, 0xAABBCC00)}    bfins32 r7, r6, 0x8, 24, 0
    memw.write.s0 0x7, r23, 0x238
{_const(7, 0xAABBCC00)}    bfins32 r7, r6, 0x10, 24, 0
    memw.write.s0 0x7, r23, 0x23c
{_const(7, 0xAABBCC00)}    bfins32 r7, r6, 0x18, 24, 0
    memw.write.s0 0x7, r23, 0x240
{_const(8, 0xAB000000 | (DATA + 0x280))}    memw.read.s0 0x9, r8, 0x0
    memw.write.s0 0x9, r23, 0x244
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p9c_end:
    park.cont p9c_end
"""


def core_shifts_bset_fb(board, lib):
    """Core ISA: reverse shifts at count=0, ror32 {carry} n=0/31, D68 bset32, framewin.fb, 24-bit base."""
    runner, fman = lib.runner, lib.fman
    keys = [
        "lsr_rev0_v", "lsr_rev0_p", "lsl_rev0_v", "lsl_rev0_p", "asr_rev0_v", "asr_rev0_p",
        "rorc0_v", "rorc0_p", "rorc31_v", "rorc31_p",
        "bset_p1", "bset_np1", "bset_p1_b31",
        "fb0", "fb1", "fb2", "fb3", "base24",
    ]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_SHIFTS_D68_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.w32(fman.fm(DATA + 0x280), 0xCAFEBABE, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_shifts_bset_fb")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_shifts_bset_fb: reverse shifts, ror32 {carry} n=0 clears p0, D68 bset32, framewin.fb",
                 out["rorc0_v"] == "0x12345678" and out["rorc0_p"] == "0x0"
                 and out["rorc31_v"] == "0x48d159e2" and out["bset_p1"] == "0x80000000"
                 and out["bset_np1"] == "0x80000000" and out["bset_p1_b31"] == "0x80000001"
                 and out["fb0"] == "0xaabbcc44" and out["fb1"] == "0xaabbcc11"
                 and out["base24"] == "0xcafebabe", str(out))
    return out


# ---------------------------------------------------------------------------
# Pass 10: KeyGen OR/IPPID/FDOR/PR, Soft Parser bitwise/shift/WO wrap, Policer PMR/4115/FLS3, Core DEAS=0/csumcopy
# ---------------------------------------------------------------------------
def keygen_or_ippid_fdor_pr(board, lib):
    """KeyGen IPPID on bad-IPv4, GEC OR-extract (present & absent DV), FMKG_FDOR limit, and Parse Result GEC."""
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    f_bad_ip, f_udp = pf["ipv4-badcsum"], pf["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("ippid_bad_ip", f_bad_ip, 0,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=1 << 18, ekdv=2 << 16, dv0=0x11223344, fqb=0x2000, hc=0x000000FF)),
        ("gec_or_present", f_udp, 0,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, dv0=0x55667788, fqb=0x2000, hc=0x00000000,
             gec0=(1 << 31) | (2 << 29) | (2 << 24) | (0xFF << 16) | (1 << 15) | (0x0B << 8) | 9)),
        ("gec_or_absent", f_udp, 0,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, dv0=0x55667788, fqb=0x2000, hc=0x00000000,
             gec0=(1 << 31) | (2 << 29) | (2 << 24) | (0xFF << 16) | (1 << 15) | (0x1B << 8) | 6)),
        ("gec_fdor_0", f_udp, 0,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, dv0=0xAABBCCDD, fqb=0x3000, hc=0x000000FF,
             gec0=(1 << 31) | (2 << 29) | (3 << 24) | (0xFF << 16) | (0x40 << 8) | 42)),
        ("gec_fdor_16", f_udp, 16,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, dv0=0xAABBCCDD, fqb=0x3000, hc=0x000000FF,
             gec0=(1 << 31) | (2 << 29) | (3 << 24) | (0xFF << 16) | (0x40 << 8) | 42)),
        ("gec_pr_extract", f_udp, 0,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, fqb=0x4000, hc=0x000000FF,
             gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x20 << 8) | 4)),
    ]
    out = {}
    for label, frame, fdor, kg_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P9_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x040), fdor, be=True)
        s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480100, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_or_ippid_fdor_pr {label} rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        act = s.r32(fman.fm(DATA + 0x100), be=True)
        vals = s.rblock(fman.fm(DATA + 0x200), 3, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_or_ippid_fdor_pr {label} read")
        out[label] = {"act": act.value, "vals": [hex(w) for w in (vals.value or [])]}
    runner.check("keygen_or_ippid_fdor_pr: IPPID bad-IP, GEC OR present/absent, FDOR, PR extract",
                 out["gec_or_present"]["vals"][1] == "0x46000" and out["gec_or_absent"]["vals"][1] == "0x156000"
                 and out["gec_fdor_0"]["vals"][0] == "0x8004" and out["gec_fdor_16"]["vals"][0] == "0x4"
                 and out["gec_fdor_0"]["vals"][1] != out["gec_fdor_16"]["vals"][1], str(out))
    return out


SP_P10_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_entry {{encoding=b7}}
{BOOT}
rx_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r26, 0x18
    memw.write.s0 0x1, r23, 0x200
    memw.read.s0 0x1, r26, 0x1c
    memw.write.s0 0x1, r23, 0x204
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def soft_parser_bitwise_shift_wo(board, lib):
    """Soft parser 0x00C0 bitwise IV, 0x0070 bitwise WR0/WR1, 0x0100 64-bit shifts, and 0x0700 WO 8-bit wrap."""
    from fman_emu.parser import IPV6_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    f_v6 = dict(parser_frames())["ipv6-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    seq = 0x20
    st8 = 0x2800 | (7 << 8) | (0x4F << 1) | 0

    def ld64(r, hi, lo):
        return [0x0200 | (63 << 1) | r, lo & 0xFFFF, lo >> 16, hi & 0xFFFF, hi >> 16]

    cases = [
        ("and_iv16", ld64(0, 0x11223344, 0x55667788) + [0x00C2, 0x00FF, st8, 0x1800 | 0x3FE]),
        ("or_iv16", ld64(0, 0x11223344, 0x55667788) + [0x00C0, 0xA000, st8, 0x1800 | 0x3FE]),
        ("xor_iv16", ld64(0, 0x11223344, 0x55667788) + [0x00C4, 0xFFFF, st8, 0x1800 | 0x3FE]),
        ("and_wr", ld64(0, 0x11223344, 0x55667788) + ld64(1, 0xF0F0F0F0, 0x0F0F0F0F) + [0x0072, st8, 0x1800 | 0x3FE]),
        ("xor_wr", ld64(0, 0x11223344, 0x55667788) + ld64(1, 0xF0F0F0F0, 0x0F0F0F0F) + [0x0074, st8, 0x1800 | 0x3FE]),
        ("shl16", ld64(0, 0x11223344, 0x55667788) + [0x0100 | (15 << 1), st8, 0x1800 | 0x3FE]),
        ("shr16", ld64(0, 0x11223344, 0x55667788) + [0x0180 | (15 << 1), st8, 0x1800 | 0x3FE]),
        ("wo_wrap", [0x06F0, 0x0720, 0x8000 | (15 << 7) | (15 << 1) | 0, st8, 0x1800 | 0x3FE]),
    ]
    out = {}
    for label, hw in cases:
        buf = bytearray(0x200)
        for k, w in enumerate(hw):
            buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
        sp32 = [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(SP_P10_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.wblock(fman.fm(0xC7000), sp32, be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        cfg[2 * IPV6_HXS] = SSA_EN | seq
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        h = board.run(s)
        runner.expect_ok(h, f"soft_parser_bitwise_shift_wo {label} rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_v6)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"soft_parser_bitwise_shift_wo {label} read")
        out[label] = [hex(w) for w in (vals.value or [])]
    runner.check("soft_parser_bitwise_shift_wo: 0x00C0/0x0070/0x0100 64-bit ops and 0x0700 WO wrap",
                 out["and_iv16"] == ["0x0", "0x88"] and out["or_iv16"] == ["0x11223344", "0x5566f788"]
                 and out["shl16"] == ["0x33445566", "0x77880000"] and out["shr16"] == ["0x1122", "0x33445566"],
                 str(out))
    return out


def policer_pmr_4115_fls3(board, lib):
    """Policer FMPL_PMRn base/BRN mapping, RFC-4115 color-aware pre=YELLOW/RED, and FLS_L3 with FCS=1."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("pmr_base_0x20", 0x004C0005, 0, 0x80040020, 0x25,
         _pl_profile(0x25, mode=0x80800000, gnia=0x80000002, ynia=0x80000001, rnia=0x80000003)),
        ("r4115_pre_yellow", 0x004C8010, 1, 0, 0x10,
         _pl_profile(0x10, mode=0xA0800000, cir=0, pir=0, cbs=10, pbs=10, cts=10 << 28, pts=10 << 28)),
        ("r4115_pre_red", 0x004C8010, 2, 0, 0x10,
         _pl_profile(0x10, mode=0xA0800000, cir=0, pir=0, cbs=10, pbs=10, cts=10 << 28, pts=10 << 28)),
        ("fls_l3_fcs1", 0x004C8010, 0, 0, 0x10,
         _pl_profile(0x10, mode=0x9000B400, cir=0, pir=0, cbs=46, pbs=46, cts=46 << 26, pts=46 << 26)),
    ]
    out = {}
    for label, rfpne, rfca_color, pmr_val, prof, pl_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PL_CAT_PROBE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        s.w32(fman.fm(DATA + 0x104), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        if pmr_val:
            s.w32(fman.fm(PL + 0x200 + 4 * RX_PARSE), pmr_val, be=True)
        s.w32(fman.fm(PL + 0x000), 0xE0000004, be=True)
        for off, val in pl_writes:
            s.w32(fman.fm(PL + off), val, be=True)
            if off == 0x08C:
                s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        if rfca_color:
            s.w32(fman.fm(base + 0x024), (rfca_color << 26) | 0x00080000, be=True)
        s.w32(fman.fm(base + 0x028), rfpne, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_pmr_4115_fls3 {label} rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        act = s.r32(fman.fm(DATA + 0x100), be=True)
        fd_st = s.r32(fman.fm(DATA + 0x104), be=True)
        s.w32(fman.fm(PL + 0x08C), (3 << 30) | (prof << 16) | 0xFFFF, be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        pe_cts = s.r32(fman.fm(PL + 0x090 + 9 * 4), be=True)
        pe_pts = s.r32(fman.fm(PL + 0x090 + 10 * 4), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_pmr_4115_fls3 {label} read")
        out[label] = {
            "act": act.value, "fd_status": hex(fd_st.value or 0),
            "cts": hex(pe_cts.value or 0), "pts": hex(pe_pts.value or 0),
        }
    runner.check("policer_pmr_4115_fls3: PMR base 0x20, RFC-4115 pre=YELLOW/RED, FLS_L3 FCS=1",
                 out["pmr_base_0x20"]["act"] == 2
                 and out["r4115_pre_yellow"]["cts"] == "0xa0000000" and out["r4115_pre_yellow"]["pts"] == "0x90000000"
                 and out["r4115_pre_red"]["cts"] == "0xa0000000" and out["r4115_pre_red"]["pts"] == "0xa0000000"
                 and out["fls_l3_fcs1"]["act"] == 1 and out["fls_l3_fcs1"]["cts"] == "0x0", str(out))
    return out


DDR_P10 = 0x94030000
CORE_DEAS0_CSUM_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
    dma.count 0x4
{_const(10, DDR_P10)}{_const(11, 0xDEADBEEF)}    dma.status 0xa, r23, 0x200
{_const(11, 0x11223344)}    dma.status 0xa, r23, 0x204
    wait.cont after_dma
after_dma:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x4, r23, 0x200
    andi16 r4, 0x0fff
    dma.count 0x4
{_const(10, DDR_P10)}    dma.write r10, r4, configured {{encoding=5d2}}
    wait.cont after_rel
after_rel:
    lihi16 r23, 0x{DATA >> 16:x}
    csum.init
{_const(2, 0xAB000000 | (DATA + 0x293))}{_const(3, 0xAB000000 | (DATA + 0x280))}    unit.arg1 r2, r2
    li16 r1, 3
    csum.setup {{descending}}
    csumcopy.accum r1, r3, 0x3
    csum.result r6
    memw.write.s0 0x6, r23, 0x208
    memw.read.s0 0x7, r23, 0x290
    memw.write.s0 0x7, r23, 0x20c
{_const(1, 0x11223344)}    andnlane8 r3, r1, 2, 0xff {{publish}}
    memw.write.s0 0x3, r23, 0x210
{_capture_p0_15(0x214, "p10an")}
{_const(1, 0x11223344)}{_const(2, 0xAABBCCDD)}    merge32 r3, r2, r1, 24, 0
    memw.write.s0 0x3, r23, 0x218
    merge32 r3, r1, r2, 24, 16
    memw.write.s0 0x3, r23, 0x21c
    rotmask32 r3, r1, 4, 24, 16
    memw.write.s0 0x3, r23, 0x220
{_const(1, DATA + 0x2a0)}    match.set_adbase r1, r1
{_const(1, 0xFFFFFFFF)}    match.set_gmask r1, r1
{_const(8, 0x12345678)}{_const(9, 0x12345678)}{_const(25, (4 << 24) | (DATA + 0x2a0))}    ccmatch.lookup 0x20, 0x8
    keycmp.status r5
    memw.write.s0 0x5, r23, 0x224
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p10c_end:
    park.cont p10c_end
"""


def core_deas0_csumcopy_andni8(board, lib):
    """Core ISA: dma.status with OFCA[DEAS]=0, descending csumcopy 24-bit addr, andni8/merge/rotmask, ccmatch miss."""
    runner, fman = lib.runner, lib.fman
    keys = [
        "dma_status1", "dma_status2", "csum_desc", "copy_desc",
        "andni8_v", "andni8_p", "merge8", "merge32", "rotmask32", "keycmp_miss",
    ]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_DEAS0_CSUM_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.w32(fman.fm(DATA + 0x280), 0x01020304, be=True)
    s.w32(fman.fm(DATA + 0x290), 0x0, be=True)
    s.wblock(fman.fm(DATA + 0x2A0), [0xAAAAAAAA, 0xBBBBBBBB, 0xCCCCCCCC, 0xDDDDDDDD], be=True)
    s.w32(fman.fm(0x80000 + 0x03 * 0x1000 + 0x018), 0x00080000, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_deas0_csumcopy_andni8")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_deas0_csumcopy_andni8: DEAS=0 dma.status, descending csumcopy, andni8, ccmatch miss",
                 out["dma_status1"] == "0x20000000" and out["dma_status2"] == "0x0"
                 and out["csum_desc"] == "0x604" and out["copy_desc"] == "0x1020304"
                 and out["andni8_v"] == "0x11220044" and out["andni8_p"] == "0x1000"
                 and out["keycmp_miss"] == "0x4", str(out))
    return out


# ---------------------------------------------------------------------------
# Pass 11: Parser bcast/mcast/non-first frag, KeyGen IC/GDV/NO_FQID/AR, Core ALU transforms & ld.sm/ctx/f17
# ---------------------------------------------------------------------------
def parser_bcast_mcast_nonfirst_frag(board, lib):
    """Hard parser L2/L3 broadcast/multicast + CPLAN accumulation and IPv6/IPv4 non-first fragment handling."""
    from fman_emu.parser import ETH_HXS, IPV4_HXS, IPV6_HXS
    runner, fman = lib.runner, lib.fman
    eth_u = bytes.fromhex("024d540002f0024d540002f1")
    eth_b = b"\xff\xff\xff\xff\xff\xff" + bytes.fromhex("024d540002f1")
    eth_m = bytes.fromhex("333300000001024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")
    dst6_m = bytes.fromhex("ff020000000000000000000000000001")
    udp1 = bytearray(struct.pack(">HHHH", 1000, 2000, 12, 0) + b"BCST")
    ps1 = bytes((10, 0, 0, 1, 255, 255, 255, 255, 0, 17)) + len(udp1).to_bytes(2, "big")
    udp1[6:8] = (~_ones_sum(ps1 + bytes(udp1)) & 0xFFFF).to_bytes(2, "big")
    ip1 = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp1), 1, 0, 64, 17, 0,
                                bytes((10, 0, 0, 1)), bytes((255, 255, 255, 255))))
    ip1[10:12] = _ip4_csum(ip1).to_bytes(2, "big")
    udp2 = bytearray(struct.pack(">HHHH", 1000, 2000, 12, 0) + b"MCST")
    ps2 = src6 + dst6_m + struct.pack(">II", len(udp2), 17)
    udp2[6:8] = (~_ones_sum(ps2 + bytes(udp2)) & 0xFFFF).to_bytes(2, "big")
    dstopt = bytes([44, 0, 1, 4, 0, 0, 0, 0])
    frag_nf = struct.pack(">BBHI", 17, 0, 8 << 3, 0x12345678)
    pay3 = dstopt + frag_nf + bytes(range(1, 17))
    pay4 = bytes(range(1, 27))
    ip4 = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(pay4), 9, 0x0001, 64, 17, 0,
                                bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip4[10:12] = _ip4_csum(ip4).to_bytes(2, "big")
    frames = [
        ("eth_bcast_v4_bcast", eth_b + b"\x08\x00" + bytes(ip1) + bytes(udp1) + bytes(14)),
        ("eth_mcast_v6_mcast", eth_m + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(udp2), 17, 64) + src6 + dst6_m + bytes(udp2)),
        ("v6_dstopt_nonfirst_frag", eth_u + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(pay3), 60, 64) + src6 + dst6 + pay3),
        ("v4_nonfirst_frag", eth_u + b"\x08\x00" + bytes(ip4) + pay4),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * ETH_HXS] = (1 << 28) | (2 << 24)
    cfg[2 * IPV4_HXS] = 4 << 28
    cfg[2 * IPV6_HXS] = 3 << 24
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_bcast_mcast_nonfirst_frag rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=300, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_bcast_mcast_nonfirst_frag read")
    out = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out[name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
    runner.check("parser_bcast_mcast_nonfirst_frag: L2/L3 bcast/mcast CPLAN and non-first frag skip L4",
                 out["count"] == 4 and out["eth_bcast_v4_bcast"]["pr"][1] == "0x80304909"
                 and out["eth_mcast_v6_mcast"]["pr"][1] == "0x40204906"
                 and out["v6_dstopt_nonfirst_frag"]["pr"][1] == "0x41400000"
                 and out["v4_nonfirst_frag"]["pr"][1] == "0x80400000", str(out))
    return out


def keygen_ic_gdv_nofqid_ar(board, lib):
    """KeyGen HT=0x30 IC extract, GDV0R/GDV1R defaults, NO_FQID_GEN/NO_PNUM_GEN, and FMKG_AR readback."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("gec_ic_extract",
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, fqb=0x2000, hc=0x000000FF,
             gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x30 << 8) | 0)),
        ("gdv0_absent",
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, fqb=0x3000, hc=0x000000FF,
             gec0=(1 << 31) | (0 << 29) | (3 << 24) | (0xFF << 16) | (0x1B << 8) | 8)),
        ("gdv1_absent",
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, fqb=0x3000, hc=0x000000FF,
             gec0=(1 << 31) | (1 << 29) | (3 << 24) | (0xFF << 16) | (0x1B << 8) | 8)),
        ("no_fqid_no_pnum",
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, fqb=0x9999, hc=0x800000FF, ppc=0x10000077)),
    ]
    out = {}
    for label, kg_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P9_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x044), 0x11223344, be=True)
        s.w32(fman.fm(KG + 0x048), 0x55667788, be=True)
        s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
        ar_rd = None
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
                ar_rd = s.r32(fman.fm(KG + 0x1FC), be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480100, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_ic_gdv_nofqid_ar {label} rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        act = s.r32(fman.fm(DATA + 0x100), be=True)
        vals = s.rblock(fman.fm(DATA + 0x200), 3, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_ic_gdv_nofqid_ar {label} read")
        out[label] = {"act": act.value, "ar": hex(ar_rd.value or 0), "vals": [hex(w) for w in (vals.value or [])]}
    runner.check("keygen_ic_gdv_nofqid_ar: IC GEC, GDV0R/1R, NO_FQID_GEN/NO_PNUM_GEN, AR readback",
                 out["gec_ic_extract"]["vals"][1] == "0x2010" and out["gdv0_absent"]["vals"][1] == "0x309d"
                 and out["gdv1_absent"]["vals"][1] == "0x308d" and out["no_fqid_no_pnum"]["vals"][1] == "0xbad"
                 and out["no_fqid_no_pnum"]["ar"] == "0x8000", str(out))
    return out


CORE_ALU_XFORM_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(1, 0x7FFF0080)}{_const(2, 0x00010080)}    add32 r3, r1, r2 {{publish, bswap}}
    memw.write.s0 0x3, r23, 0x200
{_capture_p0_15(0x204, "t_bsw")}
    add32 r3, r1, r2 {{publish, swap8}}
    memw.write.s0 0x3, r23, 0x208
{_capture_p0_15(0x20c, "t_sw8")}
    add32 r3, r1, r2 {{publish, rol16}}
    memw.write.s0 0x3, r23, 0x210
{_capture_p0_15(0x214, "t_r16")}
    add32 r3, r1, r2 {{publish, lsr8}}
    memw.write.s0 0x3, r23, 0x218
{_capture_p0_15(0x21c, "t_ls8")}
    add32 r3, r1, r2 {{publish, lsr1}}
    memw.write.s0 0x3, r23, 0x220
{_capture_p0_15(0x224, "t_ls1")}
    add32 r3, r1, r2 {{publish, low16}}
    memw.write.s0 0x3, r23, 0x228
{_capture_p0_15(0x22c, "t_l16")}
    add32 r3, r1, r2 {{publish, bitrev8}}
    memw.write.s0 0x3, r23, 0x230
{_capture_p0_15(0x234, "t_br8")}
    li16 r9, 0
    addi16 r9, 0 {{publish}}
{_const(5, 0x12345678)}{_const(6, 0xAABBCCDD)}    select32 r3, r5, r6 {{select=p1}}
    memw.write.s0 0x3, r23, 0x238
    select32 r3, r5, r6 {{select=!p1}}
    memw.write.s0 0x3, r23, 0x23c
    not32 r3, r5, r6 {{select=p1}}
    memw.write.s0 0x3, r23, 0x240
    andn32 r3, r5, r6 {{select=p1}}
    memw.write.s0 0x3, r23, 0x244
    li16 r9, 0
    subi16 r9, 1 {{publish}}
{_const(3, 0xFFFFFFFF)}    addi16 r3, 0 {{carry, publish}}
    memw.write.s0 0x3, r23, 0x248
{_capture_p0_15(0x24c, "t_adci")}
    li16 r3, 0x7FFF
    addi16 r3, 0x8000 {{publish}}
    memw.write.s0 0x3, r23, 0x250
{_capture_p0_15(0x254, "t_sbbi")}
    li16 r1, 0
{_const(2, 0xFFFFFFFF)}    clz128 r3, r1 {{raw20_16=0}}
    memw.write.s0 0x3, r23, 0x258
    clz128 r3, r2 {{raw20_16=0}}
    memw.write.s0 0x3, r23, 0x25c
    clznot128 r3, r1 {{raw20_16=0}}
    memw.write.s0 0x3, r23, 0x260
    clznot128 r3, r2 {{raw20_16=0}}
    memw.write.s0 0x3, r23, 0x264
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p11a_end:
    park.cont p11a_end
"""


def core_alu_transforms_select(board, lib):
    """Core ISA: 7 ALU result transforms + publish, predicate-select ops, addi16 {carry}, clz4/clznot4 boundaries."""
    runner, fman = lib.runner, lib.fman
    keys = [
        "bswap_v", "bswap_p", "swap8_v", "swap8_p", "rol16_v", "rol16_p",
        "lsr8_v", "lsr8_p", "lsr1_v", "lsr1_p", "low16_v", "low16_p", "bitrev8_v", "bitrev8_p",
        "sel_p1", "sel_np1", "not_p1", "andn_p1",
        "adci_v", "adci_p", "sbbi_v", "sbbi_p",
        "clz_0", "clz_ff", "clznot_0", "clznot_ff",
    ]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_ALU_XFORM_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_alu_transforms_select")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_alu_transforms_select: 7 transforms + publish, select32/not32/andn32, clz4/clznot4",
                 out["bswap_v"] == "0x10080" and out["bswap_p"] == "0x1300"
                 and out["bitrev8_v"] == "0x1008000" and out["sel_p1"] == "0x12345678"
                 and out["sel_np1"] == "0xaabbccdd" and out["clz_0"] == "0x1000"
                 and out["clznot_ff"] == "0x1000", str(out))
    return out


CORE_SM_CTX_F17_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
    ld.sm 0x0, 0x4, r23, 0x280
    memw.write.s0 0x4, r23, 0x200
    st.sm 0x0, 0x4, r23, 0x280
    ld.sm 0x1, 0x4, r23, 0x280
    memw.write.s0 0x4, r23, 0x204
    st.sm 0x1, 0x4, r23, 0x280
    ld.sm 0x3, 0x4, r23, 0x280
    memw.write.s0 0x4, r23, 0x208
    memw.write.s0 0x5, r23, 0x20c
    st.sm 0x3, 0x4, r23, 0x280
    li16 r9, 1
    addi16 r9, 0 {{publish}}
    ld.sm.readz r6, r23, 0x2a0
    memw.write.s0 0x6, r23, 0x210
{_capture_p0_15(0x214, "p11s5")}
    st.sm 0x2, 0x6, r23, 0x2a0
    task.info r8
    memw.write.s0 0x8, r23, 0x218
    li16 r9, 0xFFFF
    task.info.set_context r9 {{raw15_11=3}}
    task.info r10
    memw.write.s0 0xa, r23, 0x21c
    task.info.set_context r8 {{raw15_11=3}}
    li16 r1, 1
    unit4.f17.submit1 r1, r1
    unit4.f17.read32 r11
    memw.write.s0 0xb, r23, 0x220
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p11t_end:
    park.cont p11t_end
"""


def core_sm_ctx_f17(board, lib):
    """Core ISA: ld.sm 1/2/8-byte shapes, ld.sm.readz predicate publish, task.info.set_context, unit4.f17."""
    runner, fman = lib.runner, lib.fman
    keys = ["sm_1b", "sm_2b", "sm_8b_hi", "sm_8b_lo", "sm_s5_v", "sm_s5_p", "tinfo_orig", "tinfo_ctx", "f17_val"]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_SM_CTX_F17_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.wblock(fman.fm(DATA + 0x280), [0x11223344, 0x55667788], be=True)
    s.w32(fman.fm(DATA + 0x2A0), 0x0, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_sm_ctx_f17")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_sm_ctx_f17: ld.sm 1/2/8B, ld.sm.readz publish, set_context bit 14 clear, unit4.f17",
                 out["sm_1b"] == "0x11" and out["sm_2b"] == "0x1122"
                 and out["sm_8b_hi"] == "0x11223344" and out["sm_8b_lo"] == "0x55667788"
                 and out["sm_s5_p"] == "0x10ba" and out["tinfo_ctx"] == "0x8300bfff"
                 and out["f17_val"] == "0x80000001", str(out))
    return out


# ---------------------------------------------------------------------------
# Pass 12: Parser TCP flags/pad/v6-frag, Soft Parser IV32/HB/WO/concat, KeyGen CCBS/mask/sym6, Core companions/memd
# ---------------------------------------------------------------------------
def parser_tcp_flags_pad_v6frag(board, lib):
    """Hard parser TCP NULL/CWR+ECE/SYN+RST/opts+ECN, >60B padded UDP skip, and IPv6 first-frag UDP."""
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")

    def tcp_v4(flags, doff_ns=0x50, opts=b""):
        tcp = bytearray(struct.pack(">HHIIBBHHH", 1234, 5678, 1, 2, doff_ns, flags, 1024, 0, 0) + opts + b"ABCD")
        ps = bytes((10, 0, 0, 1, 10, 0, 0, 2, 0, 6)) + len(tcp).to_bytes(2, "big")
        tcp[16:18] = (~_ones_sum(ps + bytes(tcp)) & 0xFFFF).to_bytes(2, "big")
        ip = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(tcp), 1, 0, 64, 6, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
        ip[10:12] = _ip4_csum(ip).to_bytes(2, "big")
        frame = eth + b"\x08\x00" + bytes(ip) + bytes(tcp)
        return frame + bytes(max(0, 60 - len(frame)))

    udp_bad = struct.pack(">HHHH", 1000, 2000, 12, 0x1234) + b"ABCD"
    ip_pad = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp_bad), 2, 0, 64, 17, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip_pad[10:12] = _ip4_csum(ip_pad).to_bytes(2, "big")
    pay6 = struct.pack(">BBHI", 17, 0, 0x0001, 0xAABBCCDD) + struct.pack(">HHHH", 1000, 2000, 100, 0x1234) + b"EFGH"
    frames = [
        ("tcp_null", tcp_v4(0x00)),
        ("tcp_cwr_ece_only", tcp_v4(0xC0)),
        ("tcp_syn_rst", tcp_v4(0x06)),
        ("tcp_opts_ecn", tcp_v4(0xD0, doff_ns=0x61, opts=b"\x01\x01\x01\x01")),
        ("udp_padded_64_bad", eth + b"\x08\x00" + bytes(ip_pad) + udp_bad + b"\x00" * 18),
        ("v6_first_frag_udp", eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(pay6), 44, 64) + src6 + dst6 + pay6),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_tcp_flags_pad_v6frag rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=300, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_tcp_flags_pad_v6frag read")
    out = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out[name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
    runner.check("parser_tcp_flags_pad_v6frag: TCP flags errors/ECN, 64B padded UDP, IPv6 first-frag UDP",
                 out["count"] == 6 and out["tcp_null"]["pr"][1] == "0x80003500"
                 and out["tcp_cwr_ece_only"]["pr"][1] == "0x80003500"
                 and out["tcp_opts_ecn"]["pr"][1] == "0x80002f00"
                 and out["udp_padded_64_bad"]["pr"][1] == "0x80004800"
                 and out["v6_first_frag_udp"]["pr"][1] == "0x40404800", str(out))
    return out


SP_P12_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_entry {{encoding=b7}}
{BOOT}
rx_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r26, 0x18
    memw.write.s0 0x1, r23, 0x200
    memw.read.s0 0x1, r26, 0x1c
    memw.write.s0 0x1, r23, 0x204
    memw.read.s0 0x1, r26, 0x2c
    memw.write.s0 0x1, r23, 0x208
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def soft_parser_iv_order_hb_wo(board, lib):
    """Soft parser 0x0003/0x0800/0x4000 32-bit IV word order, 0x0080 WO=WR0 wrap, 0x0002 HB+=WO, 0x3000 concat."""
    from fman_emu.parser import IPV6_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    f_v6 = dict(parser_frames())["ipv6-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    seq = 0x20
    st8 = 0x2800 | (7 << 8) | (0x4F << 1) | 0
    cases = [
        ("sp_0003_lcv", [0x0003, 0x1122, 0x3344, 0x0040, st8, 0x1800 | 0x3FE]),
        ("sp_0800_iv32", [0x0800 | (3 << 7) | 0x4B, 0x1122, 0x3344, 0x1800 | 0x3FE]),
        ("sp_4000_cmp32", [
            0x0200 | (31 << 1) | 0, 0x1122, 0x3344,
            0x4400 | (seq + 9), 0x1122, 0x3344,
            0x0800 | (1 << 7) | 0x4F, 0xBAD0, 0x1800 | 0x3FE,
            0x0800 | (1 << 7) | 0x4F, 0x5A5A, 0x1800 | 0x3FE,
        ]),
        ("sp_0002_hb_wo_concat", [
            0x0200 | (15 << 1) | 0, 0x0108, 0x0080, 0x0002,
            0x8000 | (31 << 7) | (31 << 1) | 0,
            0x3800 | (0x11 << 4) | (1 << 1) | 0,
            st8, 0x1800 | 0x3FE,
        ]),
    ]
    out = {}
    for label, hw in cases:
        buf = bytearray(0x200)
        for k, w in enumerate(hw):
            buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
        sp32 = [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(SP_P12_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.wblock(fman.fm(0xC7000), sp32, be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        cfg[2 * IPV6_HXS] = SSA_EN | seq
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        h = board.run(s)
        runner.expect_ok(h, f"soft_parser_iv_order_hb_wo {label} rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_v6)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 3, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"soft_parser_iv_order_hb_wo {label} read")
        out[label] = [hex(w) for w in (vals.value or [])]
    runner.check("soft_parser_iv_order_hb_wo: 0x0003/0x0800/0x4000 IV32 order, HB+=WO, concat",
                 out["sp_0003_lcv"] == ["0x0", "0x33441122", "0x33441122"]
                 and out["sp_0800_iv32"][0] == "0x33441122"
                 and out["sp_4000_cmp32"][1] == "0x5a5a"
                 and out["sp_0002_hb_wo_concat"][:2] == ["0x2001", "0xdb81000"], str(out))
    return out


KG_P12_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_a1 {{encoding=b7}}
{BOOT}
rx_a1:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x4, r26, 0x10
    memw.write.s0 0x4, r23, 0x200
    memw.read.s0 0x4, r26, 0x18
    memw.write.s0 0x4, r23, 0x204
    memw.read.s0 0x4, r26, 0x48
    memw.write.s0 0x4, r23, 0x208
    memw.read.s0 0x4, r26, 0x4c
    memw.write.s0 0x4, r23, 0x20c
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def keygen_ccbs_gecmask_sym6_ht10(board, lib):
    """KeyGen CCBS/CCOBASE bit order, 4-byte GEC trailing mask, HT=0x10 constant extract, and symmetric IPv6."""
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    f_udp, f_v6 = pf["ipv4-udp"], pf["ipv6-udp"]
    f_v6_rev = bytearray(f_v6)
    f_v6_rev[22:38], f_v6_rev[38:54] = f_v6[38:54], f_v6[22:38]
    f_v6_rev[54:56], f_v6_rev[56:58] = f_v6[56:58], f_v6[54:56]
    f_v6_rev = bytes(f_v6_rev)
    base = 0x80000 + RX_PARSE * 0x1000
    five = (1 << 20) | (1 << 19) | (1 << 18) | (1 << 15) | (1 << 14)
    cases = [
        ("ccbs_cco", f_udp, 0x00480300, 0x80000100,
         _kg_partition(0x80000000) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x85000001, ekfc=five, fqb=0x2000, ccbs=0x80010101, hc=0x000000FF)),
        ("gec_mask_4b", f_udp, 0x00480100, 0,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, fqb=0x2000, hc=0x000000FF,
             gec0=(1 << 31) | (3 << 24) | (0x0F << 16) | (0x0B << 8) | 12)),
        ("gec_ht10_const", f_udp, 0x00480100, 0,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, dv0=0x12345678, fqb=0x2000, hc=0x000000FF,
             gec0=(1 << 31) | (2 << 29) | (3 << 24) | (0xF0 << 16) | (0x10 << 8) | 0)),
        ("sym_ipv6_fwd", f_v6, 0x00480100, 0,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=five, fqb=0x2000, hc=0x400000FF)),
        ("sym_ipv6_rev", f_v6_rev, 0x00480100, 0,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=five, fqb=0x2000, hc=0x400000FF)),
    ]
    out = {}
    for label, frame, rfpne, eth_lcv, kg_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P12_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        if eth_lcv:
            cfg[1] = eth_lcv
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), rfpne, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_ccbs_gecmask_sym6_ht10 {label} rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_ccbs_gecmask_sym6_ht10 {label} read")
        out[label] = [hex(w) for w in (vals.value or [])]
    runner.check("keygen_ccbs_gecmask_sym6_ht10: CCBS/CCOBASE, GEC mask, HT=0x10, symmetric IPv6",
                 out["ccbs_cco"][1] == "0x21cf0" and out["gec_mask_4b"][0] == "0x2083"
                 and out["gec_ht10_const"][0] == "0x2009"
                 and out["sym_ipv6_fwd"] == out["sym_ipv6_rev"], str(out))
    return out


CORE_COMP_MEMD_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 0
    li16 r2, 0
    brbitclr14 r1, 0, cbrz_tgt {{next}}
    addi16 r2, 0x11
    addi16 r2, 0x22
cbrz_tgt:
    memw.write.s0 0x2, r23, 0x200
    li16 r1, 1
    li16 r2, 0
    brbitset14 r1, 0, cbrnz_tgt {{next}}
    li16 r1, 0
    addi16 r2, 0x44
cbrnz_tgt:
    addi16 r2, 0x33
    memw.write.s0 0x2, r23, 0x204
    li16 r1, 0
    li16 r30, 0x9999
    callbitset14 r1, 0, call_never
    memw.write.s0 0x1e, r23, 0x208
    xfer14 after_call {{encoding=b7}}
call_never:
    li16 r30, 0xbad0
    memw.write.s0 0x1e, r23, 0x208
after_call:
    memd.read.s0 0x4, r23, 0x283
    memw.write.s0 0x4, r23, 0x20c
    memw.write.s0 0x5, r23, 0x210
{_const(6, 0xDEADBEEF)}{_const(7, 0xCAFEBABE)}    memd.write.s0 0x6, r23, 0x295
    memw.read.s0 0x8, r23, 0x290
    memw.read.s0 0x9, r23, 0x294
    memw.write.s0 0x8, r23, 0x214
    memw.write.s0 0x9, r23, 0x218
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p12c_end:
    park.cont p12c_end
"""


def core_branches_companions_memd(board, lib):
    """Core ISA: companion-slot brbit*14 decision capture, callbitset14 link when not taken, memd under MA=0."""
    runner, fman = lib.runner, lib.fman
    keys = ["cbrz_comp", "cbrnz_comp", "call_nt_r30", "memd_rd_hi", "memd_rd_lo", "memd_wr_hi", "memd_wr_lo"]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_COMP_MEMD_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.wblock(fman.fm(DATA + 0x280), [0x11223344, 0x55667788], be=True)
    s.wblock(fman.fm(DATA + 0x290), [0, 0], be=True)
    s.w32(fman.fm(0x80000 + 0x03 * 0x1000 + 0x018), 0x00000000, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_branches_companions_memd")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_branches_companions_memd: companion decision capture, call link, memd MA=0",
                 out["cbrz_comp"] == "0x11" and out["cbrnz_comp"] == "0x33"
                 and out["call_nt_r30"] == "0x31" and out["memd_rd_hi"] == "0x11223344"
                 and out["memd_wr_hi"] == "0xdeadbeef" and out["memd_wr_lo"] == "0xcafebabe", str(out))
    return out


# ---------------------------------------------------------------------------
# Pass 13: Policer DPMR/FLS2&4/counters, KeyGen BMCH/VSP/symMAC, Parser CTPID/SP-IV32, Core DMA-disp/CRC16-LE
# ---------------------------------------------------------------------------
def policer_dpmr_fls24_counters(board, lib):
    """Policer FMPL_DPMR BRN mapping, FLS_L2/L4 with FCS/RBFLS, and global + per-profile G/Y/R counters."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    eth = bytes.fromhex("024d540002f0024d540002f1")
    f_other_l3 = eth + b"\x88\xb5" + bytes(range(1, 47))
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("dpmr_brn2", [f_udp], 0x004C0007, 0x00020030, 0x33,
         _pl_profile(0x33, mode=0x80800000, gnia=0x80000002, ynia=0x80000001, rnia=0x80000003)),
        ("fls_l2_fcs0", [f_udp], 0x004C8010, 0, 0x10,
         _pl_profile(0x10, mode=0x90003000, cir=0, pir=0, cbs=60, pbs=60, cts=60 << 26, pts=60 << 26)),
        ("fls_l2_fcs1", [f_udp], 0x004C8010, 0, 0x10,
         _pl_profile(0x10, mode=0x90003400, cir=0, pir=0, cbs=60, pbs=60, cts=60 << 26, pts=60 << 26)),
        ("fls_l4_ok", [f_udp], 0x004C8010, 0, 0x10,
         _pl_profile(0x10, mode=0x9000E000, cir=0, pir=0, cbs=26, pbs=26, cts=26 << 27, pts=26 << 27)),
        ("fls_l4_rbfls1_fcs1", [f_other_l3], 0x004C8010, 0, 0x10,
         _pl_profile(0x10, mode=0x9000EC00, cir=0, pir=0, cbs=64, pbs=64, cts=64 << 25, pts=64 << 25)),
        ("counters_gyr", [f_udp, f_udp, f_udp], 0x004C8010, 0, 0x10,
         _pl_profile(0x10, mode=0x90800000, cir=0, pir=0, cbs=1, pbs=2, cts=1 << 31, pts=2 << 30)),
    ]
    out = {}
    for label, frames, rfpne, dpmr_val, prof, pl_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PL_CAT_PROBE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        s.w32(fman.fm(DATA + 0x104), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        for off in (0x20, 0x24, 0x28, 0x2C, 0x30, 0x34):
            s.w32(fman.fm(PL + off), 0, be=True)
        if dpmr_val:
            s.w32(fman.fm(PL + 0x200), dpmr_val, be=True)
        s.w32(fman.fm(PL + 0x000), 0xE0000004, be=True)
        for off, val in pl_writes:
            s.w32(fman.fm(PL + off), val, be=True)
            if off == 0x08C:
                s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), rfpne, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_dpmr_fls24_counters {label} rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f) for f in frames], listen_ms=250, gap_ms=30)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        act = s.r32(fman.fm(DATA + 0x100), be=True)
        fd_st = s.r32(fman.fm(DATA + 0x104), be=True)
        gcnt = s.rblock(fman.fm(PL + 0x020), 6, be=True)
        s.w32(fman.fm(PL + 0x08C), (3 << 30) | (prof << 16) | 0xFFFF, be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        pe = s.rblock(fman.fm(PL + 0x090 + 9 * 4), 7, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_dpmr_fls24_counters {label} read")
        pv = pe.value or [0] * 7
        out[label] = {
            "act": act.value, "fd_status": hex(fd_st.value or 0),
            "gcnt": gcnt.value, "cts": hex(pv[0]), "pts": hex(pv[1]), "pcnt": pv[2:],
        }
    runner.check("policer_dpmr_fls24_counters: DPMR BRN=2, FLS_L2/L4, RBFLS=1+FCS=1, G/Y/R counters",
                 out["dpmr_brn2"]["act"] == 2 and out["fls_l2_fcs0"]["act"] == 1
                 and out["fls_l2_fcs1"]["act"] == 3 and out["fls_l4_ok"]["cts"] == "0x0"
                 and out["fls_l4_rbfls1_fcs1"]["fd_status"] == "0x100"
                 and out["counters_gyr"]["gcnt"] == [1, 1, 1, 1, 3, 0]
                 and out["counters_gyr"]["pcnt"] == [1, 1, 1, 1, 1], str(out))
    return out


def keygen_bmch_vsp_symmac(board, lib):
    """KeyGen BMCH multi-command byte masks, VSP KSPS/VSPE generation, and symmetric MAC hash."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    f_udp_swapmac = f_udp[6:12] + f_udp[0:6] + f_udp[12:]
    base = 0x80000 + RX_PARSE * 0x1000
    bmch = (11 << 26) | (12 << 20) | (3 << 16) | (0x20 << 10) | (0 << 4) | 3
    bmcl = (0x00 << 24) | (0xF0 << 16) | (0x0F << 8) | 0xFF
    fqb = (1 << 28) | 0x002000
    cases = [
        ("bmch_multi", f_udp,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=(1 << 20) | (1 << 19), fqb=fqb, hc=0x000000FF,
             bmch=bmch, bmcl=bmcl,
             gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x0B << 8) | 0)),
        ("vsp_ksps_vspe", f_udp,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=(1 << 20) | (1 << 19), fqb=0x2000, hc=0x00000FFF,
             vsp=(4 << 24) | (0x1F << 12) | 0x10, om=0x00000001)),
        ("sym_mac_fwd", f_udp,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=(1 << 30) | (1 << 29), fqb=0x2000, hc=0x400000FF)),
        ("sym_mac_rev", f_udp_swapmac,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=(1 << 30) | (1 << 29), fqb=0x2000, hc=0x400000FF)),
    ]
    out = {}
    for label, frame, kg_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P12_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480100, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_bmch_vsp_symmac {label} rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_bmch_vsp_symmac {label} read")
        out[label] = [hex(w) for w in (vals.value or [])]
    runner.check("keygen_bmch_vsp_symmac: BMCH multi-mask, VSP KSPS/VSPE, symmetric MAC",
                 out["sym_mac_fwd"] == out["sym_mac_rev"] and int(out["vsp_ksps_vspe"][0], 16) >> 24 >= 0x10,
                 str(out))
    return out


SP_P13_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_entry {{encoding=b7}}
{BOOT}
rx_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r26, 0x18
    memw.write.s0 0x1, r23, 0x200
    memw.read.s0 0x1, r26, 0x1c
    memw.write.s0 0x1, r23, 0x204
    memw.read.s0 0x1, r26, 0x24
    memw.write.s0 0x1, r23, 0x208
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def parser_ctpid_sp_endparse_iv32(board, lib):
    """Hard parser PRS_CTPID custom TPID (0x9100), Soft Parser END_PARSE on IPv4, IV32 add/sub/and, PA concat."""
    from fman_emu.parser import IPV4_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    f_ctpid = f_udp[:12] + b"\x91\x00\x01\x23" + f_udp[12:]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(fman.fm(base + 0xBFC), 0x910088A8, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_ctpid_sp_endparse_iv32 ctpid rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_ctpid)], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    rec = s.rblock(fman.fm(DATA + 0x200), 10, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_ctpid_sp_endparse_iv32 ctpid read")
    v = rec.value or [0] * 10
    out = {"ctpid_9100": {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}}

    seq = 0x20
    st8_0 = 0x2800 | (7 << 8) | (0x4F << 1) | 0
    st8_1 = 0x2800 | (7 << 8) | (0x4F << 1) | 1

    def ld64(r, hi, lo):
        return [0x0200 | (63 << 1) | r, lo & 0xFFFF, lo >> 16, hi & 0xFFFF, hi >> 16]

    sp_cases = [
        ("sp_v4_endparse", [0x0800 | (1 << 7) | 0x4F, 0x1234, 0x1800 | 0x3FF]),
        ("sp_add_iv32", ld64(0, 0x11111111, 0xFFFFFFFF) + [0x0058, 0x0002, 0x0001, st8_0, 0x1800 | 0x3FE]),
        ("sp_sub_iv32_t1", ld64(0, 0x11111111, 5) + ld64(1, 0x22222222, 0x33333333) + [0x005E, 0x0010, 0x0000, st8_1, 0x1800 | 0x3FE]),
        ("sp_and_iv32_t1", ld64(0, 0x11223344, 0x55667788) + [0x00EA, 0x0FF0, 0xF00F, st8_1, 0x1800 | 0x3FE]),
        ("sp_pa_concat", [0x1000 | (1 << 4) | (1 << 1) | 0, 0x1400 | (3 << 4) | (1 << 1) | 0, st8_0, 0x1800 | 0x3FE]),
    ]
    for label, hw in sp_cases:
        buf = bytearray(0x200)
        for k, w in enumerate(hw):
            buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
        sp32 = [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(SP_P13_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.wblock(fman.fm(0xC7000), sp32, be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        cfg[2 * IPV4_HXS] = SSA_EN | seq
        s.wblock(port_mem, cfg, be=True)
        s.w32(fman.fm(0xC7800), 0xAABBCCDD, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        h = board.run(s)
        runner.expect_ok(h, f"parser_ctpid_sp_endparse_iv32 {label} rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 3, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h3 = board.run(s)
        runner.expect_ok(h3, f"parser_ctpid_sp_endparse_iv32 {label} read")
        out[label] = [hex(w) for w in (vals.value or [])]
    runner.check("parser_ctpid_sp_endparse_iv32: CTPID 0x9100 VLAN, END_PARSE skips UDP, SP IV32 & PA concat",
                 out["ctpid_9100"]["pr"][0] == "0x1000c000" and out["sp_v4_endparse"][2] == "0x80000000"
                 and out["sp_add_iv32"][:2] == ["0x11111111", "0x10001"]
                 and out["sp_sub_iv32_t1"][:2] == ["0x22222222", "0xfffffff5"]
                 and out["sp_pa_concat"][:2] == ["0x0", "0xaabbccdd"], str(out))
    return out


DDR_P13 = 0x94031000
CORE_DMA_CRC_LE_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(10, DDR_P13)}{_const(6, DATA + 0x280)}{_const(7, DATA + 0x2c0)}    dma.write r10, r6, 32
    wait.cont d1
d1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(10, DDR_P13)}{_const(7, DATA + 0x2c0)}    dma.read r10, r7, 8, 0x0
    wait.cont d2
d2:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(10, DDR_P13)}{_const(6, DATA + 0x2a0)}    dma.write r10, r6, 1
    addi16 r10, 2
    addi16 r6, 2
    dma.write r10, r6, 2
    addi16 r10, 2
    addi16 r6, 2
    dma.write r10, r6, 4
    addi16 r10, 4
    addi16 r6, 4
    dma.count 0x8
    dma.write r10, r6, configured
    wait.cont d3
d3:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(10, DDR_P13)}{_const(7, DATA + 0x2d0)}    dma.read r10, r7, 1
    addi16 r10, 2
    addi16 r7, 2
    dma.count 0x2
    dma.read r10, r7, configured
    addi16 r10, 2
    addi16 r7, 2
    dma.count 0x4
    dma.read r10, r7, configured
    addi16 r10, 4
    addi16 r7, 4
    dma.read r10, r7, 8, 0x0
    wait.cont d4
d4:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x4, r23, 0x2c0
    memw.write.s0 0x4, r23, 0x200
    memw.read.s0 0x4, r23, 0x2d0
    memw.write.s0 0x4, r23, 0x204
    memw.read.s0 0x4, r23, 0x2d4
    memw.write.s0 0x4, r23, 0x208
    memw.read.s0 0x4, r23, 0x2d8
    memw.write.s0 0x4, r23, 0x20c
    memw.read.s0 0x4, r23, 0x2dc
    memw.write.s0 0x4, r23, 0x210
    memh.read.s0 0x4, r23, 0x281
    memw.write.s0 0x4, r23, 0x214
{_const(0, 0x12345678)}    memd.read.s0 0x1f, r23, 0x280
    memw.write.s0 0x0, r23, 0x218
    memd.write.s0 0x1f, r23, 0x2e0
    memw.read.s0 0x4, r23, 0x2e0
    memw.read.s0 0x5, r23, 0x2e4
    memw.write.s0 0x4, r23, 0x21c
    memw.write.s0 0x5, r23, 0x220
    crc16.init
    csum.setup
{_const(3, DATA + 0x280)}    li16 r2, 2
    csum.accum r2, r3, 0x0
    addi16 r3, 3
    li16 r2, 4
    csum.accum r2, r3, 0x0
    crc16.result r6
    memw.write.s0 0x6, r23, 0x224
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p13c_end:
    park.cont p13c_end
"""


def core_dma_fixed_mem_crc16(board, lib):
    """Core ISA: dma.write 4 (+0x104 disp), fixed DMA sizes, memh MA=0, memd r31, csum.accum LE (addr^3) without setup."""
    runner, fman = lib.runner, lib.fman
    keys = [
        "dma16_w0", "dma_mix_w0", "dma_mix_w1", "dma_mix_w2", "dma_mix_w3",
        "memh_ma0", "memd_r31_r0", "memd_wr31_hi", "memd_wr31_lo", "crc16_odd_le",
    ]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_DMA_CRC_LE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.wblock(fman.fm(DATA + 0x280), [0x11223344, 0x55667788, 0x99AABBCC, 0xDDEEFF00], be=True)
    s.wblock(fman.fm(DATA + 0x2A0), [0xAA00BBCC, 0x12345678, 0xCAFEBABE, 0xDEADBEEF], be=True)
    s.w32(fman.fm(DATA + 0x2A4 + 0x104), 0xABCD1234, be=True)
    s.wblock(fman.fm(DATA + 0x2D0), [0x0, 0x0, 0x0, 0x0], be=True)
    s.wblock(fman.fm(DATA + 0x2E0), [0xFFFFFFFF, 0xFFFFFFFF], be=True)
    s.w32(fman.fm(0x80000 + 0x03 * 0x1000 + 0x018), 0x00000000, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_dma_fixed_mem_crc16")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_dma_fixed_mem_crc16: dma.write 4 (+0x104), memh MA=0, memd r31, csum.accum LE",
                 out["dma16_w0"] == "0x11223344" and out["dma_mix_w0"] == "0xaa00bbcc"
                 and out["dma_mix_w1"] == "0xabcd1234" and out["dma_mix_w2"] == "0xcafebabe"
                 and out["memh_ma0"] == "0x1122" and out["memd_r31_r0"] == "0x12345678"
                 and out["memd_wr31_hi"] == "0x0" and out["crc16_odd_le"] == "0xa90", str(out))
    return out


# ---------------------------------------------------------------------------
# Pass 14: Core csumcopy.fixed/disp11, Parser total<ihl 16-bit wrap & v6 3-ext, KeyGen multi-GEC/SPC, Policer IFR/2698
# ---------------------------------------------------------------------------
def _p14_fixed(sel, off_csum, off_crc):
    return f"""    csum.init
    crc16.init
    unit.arg1 r1, r1
    csum.setup
    csumcopy.accum.fixed {sel:#x}, r3, 0x0
    csum.result r5
    crc16.result r6
    memw.write.s0 0x5, r23, {off_csum:#x}
    memw.write.s0 0x6, r23, {off_crc:#x}
"""


CORE_CSUM_FIXED_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(3, DATA + 0x280)}{_const(1, DATA + 0x300)}""" + (
    _p14_fixed(1, 0x200, 0x204)
    + _p14_fixed(2, 0x208, 0x20c)
    + _p14_fixed(4, 0x210, 0x214)
    + _p14_fixed(5, 0x218, 0x21c)
    + _p14_fixed(6, 0x220, 0x224)
    + _p14_fixed(7, 0x228, 0x22c)
) + f"""    csum.init
    crc16.init
    unit.arg1 r1, r1
    csumcopy.accum.fixed 0x2, r3, 0x0
    csum.result r5
    crc16.result r6
    memw.write.s0 0x5, r23, 0x230
    memw.write.s0 0x6, r23, 0x234
    csum.init
    crc16.init
    csum.setup
    li16 r2, 3
    csum.accum r2, r3, 0x4
    csum.result r5
    crc16.result r6
    memw.write.s0 0x5, r23, 0x238
    memw.write.s0 0x6, r23, 0x23c
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p14c_end:
    park.cont p14c_end
"""


def core_csum_fixed_disp_le(board, lib):
    """Core ISA: csumcopy.accum.fixed selectors 1,2,4,5,6,7, LE fixed without setup, and csum.accum disp11."""
    runner, fman = lib.runner, lib.fman
    keys = [
        "s1_csum", "s1_crc", "s2_csum", "s2_crc", "s4_csum", "s4_crc",
        "s5_csum", "s5_crc", "s6_csum", "s6_crc", "s7_csum", "s7_crc",
        "s2le_csum", "s2le_crc", "disp4_csum", "disp4_crc",
    ]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_CSUM_FIXED_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    pat = [((4 * i + 1) << 24) | ((4 * i + 2) << 16) | ((4 * i + 3) << 8) | (4 * i + 4) for i in range(16)]
    s.wblock(fman.fm(DATA + 0x280), pat, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_csum_fixed_disp_le")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_csum_fixed_disp_le: fixed selectors 1..7, LE fixed, disp11=4",
                 out["s1_csum"] == "0x102" and out["disp4_csum"] == "0xc0e" and out["disp4_crc"] == "0x79ce", str(out))
    return out


def parser_v4_short_totlen_v6_chain(board, lib):
    """Hard parser IPv4 total=20/16 (16-bit unsigned wrap) with UDP/TCP, IPv6 NH=59, and 3-ext-hdr chain."""
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")

    def mk_v4(totlen, proto, l4):
        ip = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, totlen, 1, 0, 64, proto, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
        ip[10:12] = _ip4_csum(ip).to_bytes(2, "big")
        f = eth + b"\x08\x00" + bytes(ip) + l4
        return f + bytes(max(0, 60 - len(f)))

    udp_ok = struct.pack(">HHHH", 1000, 2000, 12, 0x1234) + b"ABCD"
    tcp_ok = struct.pack(">HHIIBBHHH", 1000, 2000, 1, 2, 0x50, 0x10, 1024, 0x1234, 0) + b"ABCD"
    f_v6_nh59 = eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, 8, 59, 64) + src6 + dst6 + b"\xde\xad\xbe\xef\x11\x22\x33\x44"
    udp6 = bytearray(struct.pack(">HHHH", 1234, 5678, 12, 0) + b"3EXT")
    ps6 = src6 + dst6 + struct.pack(">II", len(udp6), 17)
    udp6[6:8] = (~_ones_sum(ps6 + bytes(udp6)) & 0xFFFF).to_bytes(2, "big")
    pay_3ext = (
        bytes([43, 0, 1, 4, 0, 0, 0, 0])
        + bytes([60, 0, 0, 0, 0, 0, 0, 0])
        + bytes([17, 0, 1, 4, 0, 0, 0, 0])
        + bytes(udp6)
    )
    frames = [
        ("v4_tot20_udp", mk_v4(20, 17, udp_ok)),
        ("v4_tot20_tcp", mk_v4(20, 6, tcp_ok)),
        ("v4_tot16_udp", mk_v4(16, 17, udp_ok)),
        ("v6_nh59", f_v6_nh59),
        ("v6_hop_rt_dst_udp", eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(pay_3ext), 0, 64) + src6 + dst6 + pay_3ext),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_v4_short_totlen_v6_chain rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=300, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_v4_short_totlen_v6_chain read")
    out = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out[name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
    runner.check("parser_v4_short_totlen_v6_chain: total=20/16 wrap, IPv6 NH=59, 3-ext chain",
                 out["count"] == 5 and out["v4_tot20_udp"]["pr"][1] == "0x80005200"
                 and out["v4_tot20_tcp"]["pr"][1] == "0x80003300"
                 and out["v4_tot16_udp"]["pr"][1] == "0x80004800"
                 and out["v6_nh59"]["pr"][1] == "0x40800000"
                 and out["v6_hop_rt_dst_udp"]["pr"][1] == "0x41104900", str(out))
    return out


def keygen_multi_gec_tcp_spc(board, lib):
    """KeyGen GEC0..3 simultaneously, VLAN1/TCP GEC + EKFC, IPv6 GEC 0x1B, and SPC counter readback."""
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    f_udp, f_v6, f_vtcp = pf["ipv4-udp"], pf["ipv6-udp"], pf["vlan-ipv4-tcp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("multi_gec_0123", [f_udp],
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, fqb=0x2000, hc=0x000000FF,
             gec0=(1 << 31) | (1 << 24) | (0xFF << 16) | (0x03 << 8) | 0,
             gec1=(1 << 31) | (1 << 24) | (0xFF << 16) | (0x0B << 8) | 12,
             gec2=(1 << 31) | (1 << 24) | (0xFF << 16) | (0x1E << 8) | 0,
             gec3=(1 << 31) | (1 << 24) | (0xFF << 16) | (0x20 << 8) | 4)),
        ("gec_vlan1_tcp", [f_vtcp],
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=(1 << 30) | (1 << 29) | (1 << 28) | (1 << 15) | (1 << 14),
             fqb=0x3000, hc=0x000000FF,
             gec0=(1 << 31) | (1 << 24) | (0xFF << 16) | (0x04 << 8) | 2,
             gec1=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x0E << 8) | 0)),
        ("gec_v6_1b_spc", [f_v6, f_v6],
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, fqb=0x4000, hc=0x000000FF,
             gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x1B << 8) | 8)),
    ]
    out = {}
    for label, frames, kg_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P12_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480100, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_multi_gec_tcp_spc {label} rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f) for f in frames], listen_ms=250, gap_ms=30)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
        s.w32(fman.fm(KG + 0x1FC), 0xC0000000, be=True)
        s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        spc = s.r32(fman.fm(KG + 0x140), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_multi_gec_tcp_spc {label} read")
        out[label] = {"spc": spc.value, "vals": [hex(w) for w in (vals.value or [])]}
    runner.check("keygen_multi_gec_tcp_spc: GEC0..3, VLAN1/TCP GEC, IPv6 GEC, SPC=2",
                 out["multi_gec_0123"]["spc"] == 1 and out["gec_vlan1_tcp"]["spc"] == 1
                 and out["gec_v6_1b_spc"]["spc"] == 2, str(out))
    return out


def policer_ifr_upcr_2698_4115(board, lib):
    """Policer FMPL_IFR/EVR W1C, color-aware RFC-2698 pre=YELLOW/RED, and RFC-4115 exact B==ETS."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    s.w32(fman.fm(PL + 0x008), 0xFFFFFFFF, be=True)
    s.w32(fman.fm(PL + 0x010), 0xC0000000, be=True)
    evr1 = s.r32(fman.fm(PL + 0x008), be=True)
    s.w32(fman.fm(PL + 0x008), 0x80000000, be=True)
    evr2 = s.r32(fman.fm(PL + 0x008), be=True)
    h_ifr = board.run(s)
    runner.expect_ok(h_ifr, "policer_ifr_upcr_2698_4115 ifr")
    out = {"ifr": {"evr1": hex(evr1.value or 0), "evr2": hex(evr2.value or 0)}}
    cases = [
        ("r2698_pre_yellow", 1,
         _pl_profile(0x10, mode=0x90800000, cir=0, pir=0, cbs=10, pbs=10, cts=10 << 28, pts=10 << 28)),
        ("r2698_pre_red", 2,
         _pl_profile(0x10, mode=0x90800000, cir=0, pir=0, cbs=10, pbs=10, cts=10 << 28, pts=10 << 28)),
        ("r4115_b_eq_ets", 0,
         _pl_profile(0x10, mode=0xA0800000, cir=0, pir=0, cbs=1, pbs=2, cts=0, pts=1 << 30)),
    ]
    for label, rfca_color, pl_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PL_CAT_PROBE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        s.w32(fman.fm(DATA + 0x104), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(PL + 0x000), 0xE0000004, be=True)
        for off, val in pl_writes:
            s.w32(fman.fm(PL + off), val, be=True)
            if off == 0x08C:
                s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        if rfca_color:
            s.w32(fman.fm(base + 0x024), (rfca_color << 26) | 0x00080000, be=True)
        s.w32(fman.fm(base + 0x028), 0x004C8010, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_ifr_upcr_2698_4115 {label} rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        act = s.r32(fman.fm(DATA + 0x100), be=True)
        fd_st = s.r32(fman.fm(DATA + 0x104), be=True)
        s.w32(fman.fm(PL + 0x08C), (3 << 30) | (0x10 << 16) | 0xFFFF, be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        pe_cts = s.r32(fman.fm(PL + 0x090 + 9 * 4), be=True)
        pe_pts = s.r32(fman.fm(PL + 0x090 + 10 * 4), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_ifr_upcr_2698_4115 {label} read")
        out[label] = {
            "act": act.value, "fd_status": hex(fd_st.value or 0),
            "cts": hex(pe_cts.value or 0), "pts": hex(pe_pts.value or 0),
        }
    runner.check("policer_ifr_upcr_2698_4115: IFR/EVR W1C, RFC-2698 pre=Y/R, RFC-4115 B==ETS",
                 out["ifr"] == {"evr1": "0xc0000000", "evr2": "0x40000000"}
                 and out["r2698_pre_yellow"]["cts"] == "0xa0000000" and out["r2698_pre_yellow"]["pts"] == "0x90000000"
                 and out["r2698_pre_red"]["cts"] == "0xa0000000" and out["r2698_pre_red"]["pts"] == "0xa0000000"
                 and out["r4115_b_eq_ets"]["act"] == 2 and out["r4115_b_eq_ets"]["pts"] == "0x0", str(out))
    return out


# ---------------------------------------------------------------------------
# Pass 15: Parser v4-frag/QinQ/TCP-PAD, KeyGen IP_FL-DV/V6TC/PPS31, SP 64b-IV/shift63/CMP64, Core indirect/readz
# ---------------------------------------------------------------------------
def parser_v4_frag_qinq_tcp_pad(board, lib):
    """Hard parser IPv4 total<ihl TCP PAD_REMOVAL, first-frag UDP/TCP (no PAD_REMOVAL), QinQ 0x88A8+0x8100."""
    from fman_emu.parser import PAD_REMOVAL, TCP_HXS
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")

    def mk_v4(totlen, flags, proto, l4, vlans=b""):
        ip = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, totlen, 1, flags, 64, proto, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
        ip[10:12] = _ip4_csum(ip).to_bytes(2, "big")
        f = eth + vlans + b"\x08\x00" + bytes(ip) + l4
        return f + bytes(max(0, 60 - len(f)))

    tcp_bad = struct.pack(">HHIIBBHHH", 1000, 2000, 1, 2, 0x50, 0x10, 1024, 0x1234, 0)
    udp_big_bad = struct.pack(">HHHH", 1000, 2000, 100, 0x1234) + b"ABCD"
    udp_ok = bytearray(struct.pack(">HHHH", 1000, 2000, 12, 0) + b"QINQ")
    ps_u = bytes((10, 0, 0, 1, 10, 0, 0, 2, 0, 17)) + len(udp_ok).to_bytes(2, "big")
    udp_ok[6:8] = (~_ones_sum(ps_u + bytes(udp_ok)) & 0xFFFF).to_bytes(2, "big")
    tcp_ok = bytearray(struct.pack(">HHIIBBHHH", 1000, 2000, 1, 2, 0x50, 0x10, 1024, 0, 0))
    ps_t = bytes((10, 0, 0, 1, 10, 0, 0, 2, 0, 6)) + len(tcp_ok).to_bytes(2, "big")
    tcp_ok[16:18] = (~_ones_sum(ps_t + bytes(tcp_ok)) & 0xFFFF).to_bytes(2, "big")
    ip_tp = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 40, 2, 0, 64, 6, 0,
                                  bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip_tp[10:12] = _ip4_csum(ip_tp).to_bytes(2, "big")
    frames = [
        ("v4_tot16_tcp", mk_v4(16, 0, 6, tcp_bad)),
        ("v4_first_frag_udp", mk_v4(32, 0x2000, 17, udp_big_bad)),
        ("v4_first_frag_tcp", mk_v4(40, 0x2000, 6, tcp_bad)),
        ("qinq_88a8_8100", mk_v4(32, 0, 17, bytes(udp_ok), vlans=b"\x88\xa8\x00\x64\x81\x00\x00\xc8")),
        ("tcp_pad_removal", eth + b"\x08\x00" + bytes(ip_tp) + bytes(tcp_ok) + b"\xaa" * 6),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * TCP_HXS] = PAD_REMOVAL
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_v4_frag_qinq_tcp_pad rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=300, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_v4_frag_qinq_tcp_pad read")
    out = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out[name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
    runner.check("parser_v4_frag_qinq_tcp_pad: tot16 TCP PAD, first-frag no-PAD, QinQ, TCP PAD",
                 out["count"] == 5 and out["v4_tot16_tcp"]["pr"][2] == "0x7d0ebfb"
                 and out["v4_first_frag_tcp"]["pr"][2] == "0x7d0861c"
                 and out["qinq_88a8_8100"]["pr"][0] == "0x1000c100"
                 and out["tcp_pad_removal"]["pr"][2] == "0x7d0ffff", str(out))
    return out


def keygen_ekfc_v6tc_fl_tcpf_pps31(board, lib):
    """KeyGen EKFC LPID/IPv6 TC & FL/IPv4 FL DV ({4'b0,DV[4:23]})/VLAN/TCPFLAGS and PPC PPS bit 31."""
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")
    udp6 = bytearray(struct.pack(">HHHH", 1234, 5678, 12, 0) + b"V6FL")
    ps6 = src6 + dst6 + struct.pack(">II", len(udp6), 17)
    udp6[6:8] = (~_ones_sum(ps6 + bytes(udp6)) & 0xFFFF).to_bytes(2, "big")
    f_v6_fl = eth + b"\x86\xdd" + struct.pack(">IHBB", 0x6AB54321, len(udp6), 17, 64) + src6 + dst6 + bytes(udp6)
    tcp4 = bytearray(struct.pack(">HHIIBBHHH", 1234, 5678, 1, 2, 0x50, 0x18, 1024, 0, 0))
    ps4 = bytes((10, 0, 0, 1, 10, 0, 0, 2, 0, 6)) + len(tcp4).to_bytes(2, "big")
    tcp4[16:18] = (~_ones_sum(ps4 + bytes(tcp4)) & 0xFFFF).to_bytes(2, "big")
    ip4 = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0x28, 40, 1, 0, 64, 6, 0,
                                bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip4[10:12] = _ip4_csum(ip4).to_bytes(2, "big")
    f_2vlan_tcp = eth + b"\x81\x00\x00\x11\x81\x00\x00\x22\x08\x00" + bytes(ip4) + bytes(tcp4)
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("ekfc_v6_tc_fl_lpid", f_v6_fl,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=(1 << 31) | (1 << 17) | (1 << 16) | (1 << 7),
             fqb=0x2000, hc=0x000000FF)),
        ("ekfc_v4_fl_dv_vlan_tcpf", f_2vlan_tcp,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=(1 << 28) | (1 << 27) | (1 << 17) | (1 << 16) | 1,
             ekdv=2 << 12, dv0=0xABCDE123, fqb=0x3000, hc=0x000000FF)),
        ("ppc_pps_bit31_komv", f_v6_fl,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=(1 << 17) | (1 << 16), fqb=0x0, hc=0x00FFFFFF,
             ppc=0x80FF0000, om=0xC0000020)),
    ]
    out = {}
    for label, frame, kg_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P12_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480100, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_ekfc_v6tc_fl_tcpf_pps31 {label} rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_ekfc_v6tc_fl_tcpf_pps31 {label} read")
        out[label] = [hex(w) for w in (vals.value or [])]
    runner.check("keygen_ekfc_v6tc_fl_tcpf_pps31: IPv6 TC/FL, IPv4 FL DV, PPC PPS bit 31",
                 out["ekfc_v4_fl_dv_vlan_tcpf"][0] == "0x30eb"
                 and out["ekfc_v4_fl_dv_vlan_tcpf"][2:] == ["0xbc304074", "0xcc3f03eb"], str(out))
    return out


def soft_parser_64b_iv_shifts_cmp(board, lib):
    """Soft parser 64-bit IV XOR (0x00DC), <<63/>>63 shifts, and 64-bit CMP > on bit 63."""
    from fman_emu.parser import IPV4_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    seq = 0x20
    st8 = 0x2800 | (7 << 8) | (0x4F << 1) | 0

    def ld64(r, hi, lo):
        return [0x0200 | (63 << 1) | r, lo & 0xFFFF, lo >> 16, hi & 0xFFFF, hi >> 16]

    cases = [
        ("sp_iv64_xor", ld64(0, 0x11223344, 0x55667788) + [0x00DC, 0x00FF, 0x00FF, 0xFF00, 0xFF00, st8, 0x1800 | 0x3FE]),
        ("sp_shl63_shr63", [
            0x0200 | (15 << 1) | 0, 1, 0x0100 | (62 << 1),
            0x2800 | (3 << 8) | (0x4F << 1) | 0,
            0x0180 | (62 << 1), 0x2800 | (3 << 8) | (0x4B << 1) | 0, 0x1800 | 0x3FE,
        ]),
        ("sp_cmp64_gt", ld64(0, 0x80000000, 0x00000000) + [
            0x6C00 | (seq + 13), 0xFFFF, 0xFFFF, 0xFFFF, 0x7FFF,
            0x0800 | (1 << 7) | 0x4F, 0xBAD0, 0x1800 | 0x3FE,
            0x0800 | (1 << 7) | 0x4F, 0x5A5A, 0x1800 | 0x3FE,
        ]),
    ]
    out = {}
    for label, hw in cases:
        buf = bytearray(0x200)
        for k, w in enumerate(hw):
            buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
        sp32 = [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(SP_P13_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.wblock(fman.fm(0xC7000), sp32, be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        cfg[2 * IPV4_HXS] = SSA_EN | seq
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        h = board.run(s)
        runner.expect_ok(h, f"soft_parser_64b_iv_shifts_cmp {label} rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"soft_parser_64b_iv_shifts_cmp {label} read")
        out[label] = [hex(w) for w in (vals.value or [])]
    runner.check("soft_parser_64b_iv_shifts_cmp: 64-bit IV XOR, <<63/>>63, 64-bit CMP >",
                 out["sp_iv64_xor"] == ["0xee22cc44", "0x55997777"]
                 and out["sp_shl63_shr63"] == ["0x1", "0x0"]
                 and out["sp_cmp64_gt"][1] == "0x5a5a", str(out))
    return out


CORE_IND_READZ_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
    membs.readz 0x4, r23, 0x280
    memw.write.s0 0x4, r23, 0x200
{_capture_p0_15(0x204, "mbs80")}
    membs.readz 0x4, r23, 0x281
    memw.write.s0 0x4, r23, 0x208
{_capture_p0_15(0x20c, "mbs7f")}
    membs.readz 0x4, r23, 0x282
    memw.write.s0 0x4, r23, 0x210
{_capture_p0_15(0x214, "mbs00")}
    membu.readz 0x4, r23, 0x280
    memw.write.s0 0x4, r23, 0x218
{_capture_p0_15(0x21c, "mbu80")}
    memhu.readz 0x4, r23, 0x280
    memw.write.s0 0x4, r23, 0x220
{_capture_p0_15(0x224, "mhu80")}
    memw.readz 0x4, r23, 0x280
    memw.write.s0 0x4, r23, 0x228
{_capture_p0_15(0x22c, "mw80")}
    li16 r5, 0
    li16 r4, sub_fn
    callind r4
    addi16 r5, 0x100
    li16 r6, ind_tgt
    indirect r6 {{next}}
    addi16 r5, 0x20
    addi16 r5, 0x400
ind_tgt:
    memw.write.s0 0x5, r23, 0x230
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p15c_end:
    park.cont p15c_end
sub_fn:
    addi16 r5, 0x5
    ret
"""


def core_indirect_mem_readz(board, lib):
    """Core ISA: membs/membu/memhu/memw.readz sign/zero extension + p0..p15, callind, ret, indirect {next}."""
    runner, fman = lib.runner, lib.fman
    keys = [
        "mbs80_v", "mbs80_p", "mbs7f_v", "mbs7f_p", "mbs00_v", "mbs00_p",
        "mbu80_v", "mbu80_p", "mhu80_v", "mhu80_p", "mw80_v", "mw80_p", "ind_acc",
    ]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_IND_READZ_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.w32(fman.fm(DATA + 0x280), 0x807F00AA, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_indirect_mem_readz")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_indirect_mem_readz: membs/membu/memhu/memw.readz and callind/ret/indirect",
                 out["mbs80_v"] == "0xffffff80" and out["mbs7f_v"] == "0x7f"
                 and out["mbs00_v"] == "0x0" and out["mbu80_v"] == "0x80"
                 and out["mhu80_v"] == "0x807f" and out["ind_acc"] == "0x25", str(out))
    return out


def parser_udp_pad_v6zero_tcp_doff(board, lib):
    """UDP PAD_REMOVAL gated on validation (tot16, first-frag, IPv4 zero csum), IPv6 zero UDP csum, TCP FIN|RST & doff=12."""
    from fman_emu.parser import PAD_REMOVAL, UDP_HXS
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")

    def mk_v4(totlen, flags, proto, l4):
        ip = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, totlen, 1, flags, 64, proto, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
        ip[10:12] = _ip4_csum(ip).to_bytes(2, "big")
        f = eth + b"\x08\x00" + bytes(ip) + l4
        return f + bytes(max(0, 60 - len(f)))

    udp_bad = struct.pack(">HHHH", 1000, 2000, 12, 0x1234) + b"ABCD"
    udp_zero = struct.pack(">HHHH", 1000, 2000, 12, 0x0000) + b"ZERO"
    tcp_fr = bytearray(struct.pack(">HHIIBBHHH", 1000, 2000, 1, 2, 0x50, 0x05, 1024, 0, 0))
    ps_t = bytes((10, 0, 0, 1, 10, 0, 0, 2, 0, 6)) + len(tcp_fr).to_bytes(2, "big")
    tcp_fr[16:18] = (~_ones_sum(ps_t + bytes(tcp_fr)) & 0xFFFF).to_bytes(2, "big")
    tcp_d12 = struct.pack(">HHIIBBHHH", 1000, 2000, 1, 2, 0x30, 0x10, 1024, 0x1234, 0)

    frames = [
        ("v4_tot16_udp_pad", mk_v4(16, 0, 17, udp_bad)),
        ("v4_first_frag_udp_pad", mk_v4(32, 0x2000, 17, udp_bad)),
        ("v6_udp_zero_csum", eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(udp_zero), 17, 64) + src6 + dst6 + udp_zero),
        ("v4_udp_zero_csum", mk_v4(32, 0, 17, udp_zero)),
        ("tcp_fin_rst", mk_v4(40, 0, 6, bytes(tcp_fr))),
        ("tcp_doff12", mk_v4(40, 0, 6, tcp_d12)),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(port_mem + UDP_HXS * 4, PAD_REMOVAL, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_udp_pad_v6zero_tcp_doff rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=300, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_udp_pad_v6zero_tcp_doff read")
    out = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out[name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
    runner.check("parser_udp_pad_v6zero_tcp_doff: UDP PAD_REMOVAL gated on validate, IPv6 zero csum, TCP FIN|RST & doff=12",
                 out["count"] == 6
                 and out["v4_tot16_udp_pad"]["pr"][2] == "0x7d0b69e"
                 and out["v4_udp_zero_csum"]["pr"][2] == "0x7d0cc78"
                 and out["v6_udp_zero_csum"]["pr"][1] == "0x40005400"
                 and out["tcp_fin_rst"]["pr"][1] == "0x80003500"
                 and out["tcp_doff12"]["pr"][1] == "0x80003200", str(out))
    return out


def keygen_ekfc_absent_gec_l2(board, lib):
    """KeyGen EKFC TCPFLAGS absent on UDP (DV), GEC HT=0x05/0x06/0x07 (VLAN1/VLANN/LastEType) and 0x20/0x30 (PR/IC)."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    f_2vlan = f_udp[:12] + b"\x81\x00\x00\x11\x81\x00\x00\x22" + f_udp[12:]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("tcpflags_on_udp", f_udp,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=1, ekdv=2 << 6, dv0=0xAB123456, fqb=0x2000, hc=0x000000FF)),
        ("gec_vlan1_vlann_etype", f_2vlan,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, fqb=0x3000, hc=0x000000FF,
             gec0=(1 << 31) | (1 << 24) | (0xFF << 16) | (0x05 << 8) | 0,
             gec1=(1 << 31) | (1 << 24) | (0xFF << 16) | (0x06 << 8) | 0,
             gec2=(1 << 31) | (1 << 24) | (0xFF << 16) | (0x07 << 8) | 0)),
        ("gec_pr_off_ic_off", f_udp,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, fqb=0x4000, hc=0x000000FF,
             gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x20 << 8) | 0x10,
             gec1=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x30 << 8) | 0x0C)),
    ]
    out = {}
    for label, frame, kg_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P12_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480100, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_ekfc_absent_gec_l2[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_ekfc_absent_gec_l2[{label}] read")
        out[label] = [hex(w) for w in (vals.value or [])]
    runner.check("keygen_ekfc_absent_gec_l2: absent TCPFLAGS DV and GEC VLAN1/VLANN/LastEType/PR/IC",
                 out["tcpflags_on_udp"][0] == "0x2024" and out["gec_vlan1_vlann_etype"][0] == "0x30e1"
                 and out["gec_pr_off_ic_off"][0] == "0x405d", str(out))
    return out


def soft_parser_lcv_wr1_wo1(board, lib):
    """Soft Parser LCV OR IV32 -> WR1 -> WR0|WR1 -> LCV, and WO = WR1 / WO += WR1."""
    from fman_emu.parser import IPV4_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    seq = 0x20
    st8_0 = 0x2800 | (7 << 8) | (0x4F << 1) | 0
    st8_1 = 0x2800 | (7 << 8) | (0x4F << 1) | 1
    cases = [
        ("sp_lcv_or_and_set", [
            0x0003, 0x0020, 0x0200,
            0x0041,
            0x0200 | (15 << 1) | 0, 0x0300,
            0x0071,
            0x0043,
            st8_1, 0x1800 | 0x3FE,
        ]),
        ("sp_wo_wr1", [
            0x0200 | (15 << 1) | 1, 4,
            0x0081,
            0x0200 | (15 << 1) | 1, 8,
            0x0083,
            0x8000 | (31 << 7) | (31 << 1) | 0,
            st8_0, 0x1800 | 0x3FE,
        ]),
    ]
    out = {}
    for label, hw in cases:
        buf = bytearray(0x200)
        for k, w in enumerate(hw):
            buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
        sp32 = [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(SP_P12_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.wblock(fman.fm(0xC7000), sp32, be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        cfg[1] = 0x10000001
        cfg[2 * IPV4_HXS] = SSA_EN | seq
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        h = board.run(s)
        runner.expect_ok(h, f"soft_parser_lcv_wr1_wo1[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 3, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"soft_parser_lcv_wr1_wo1[{label}] read")
        out[label] = [hex(w) for w in (vals.value or [])]
    runner.check("soft_parser_lcv_wr1_wo1: LCV OR/WR1/set and WO=WR1/WO+=WR1",
                 out["sp_lcv_or_and_set"][1] == "0x12000321"
                 and out["sp_lcv_or_and_set"][2] == "0x12000321"
                 and out["sp_wo_wr1"][1] == "0xa000001", str(out))
    return out


CORE_P16_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(4, 0xAABBCCDD)}    mem24.write 0x4, r23, 0x281
    memw.read.s0 0x5, r23, 0x280
    memw.write.s0 0x5, r23, 0x200
{_const(4, 0x11223344)}    memh.write.s0 0x4, r23, 0x291
    memw.read.s0 0x5, r23, 0x290
    memw.write.s0 0x5, r23, 0x204
{_const(5, 0x99887766)}{_const(6, 0x12345678)}    task.pram_stage.set r5, r6
    task.pram_stage.read r7
    memw.write.s0 0x7, r23, 0x208
    li16 r8, 0
    li16 r10, 0xAA
    frame.icad_a2_ops.set r8, r10
    frame.icad_a2_ops.read r9
    memw.write.s0 0x9, r23, 0x20c
    li16 r8, 0xFF
    li16 r10, 0x13
    frame.icad_a2_ops.set r8, r10
    frame.icad_a2_ops.read r9
    memw.write.s0 0x9, r23, 0x210
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p16c_end:
    park.cont p16c_end
"""


def core_task_order_pram_mem24w(board, lib):
    """mem24.write & memh.write at odd offset under MA=0 vs MA=1, task.pram_stage, frame.icad_a2_ops source=i.b."""
    runner, fman = lib.runner, lib.fman
    keys = ["mem24w", "memhw", "pram_stage", "a2_zero", "a2_ff"]
    out = {}
    for label, ofca in [("ma0", 0x00000000), ("ma1", 0x00080000)]:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(CORE_P16_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
        s.w32(fman.fm(DATA + 0x280), 0x55555555, be=True)
        s.w32(fman.fm(DATA + 0x290), 0x55555555, be=True)
        s.w32(fman.fm(0x80000 + 0x03 * 0x1000 + 0x018), ofca, be=True)
        fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
        s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
        r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
        fman.stop_offline(s, pid=0x03)
        h = board.run(s)
        runner.expect_ok(h, f"core_task_order_pram_mem24w[{label}]")
        out[label] = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_task_order_pram_mem24w: mem24.write/memh.write MA=0/1, pram_stage, icad_a2_ops i.b & 0xFE",
                 out["ma0"]["mem24w"] == "0x55bbccdd" and out["ma0"]["memhw"] == "0x33445555"
                 and out["ma1"]["memhw"] == "0x55334455" and out["ma0"]["pram_stage"] == "0x80345600"
                 and out["ma0"]["a2_zero"] == "0x800000aa" and out["ma0"]["a2_ff"] == "0x80000012", str(out))
    return out


def parser_sp_wo_wrap_cplan_v4err(board, lib):
    """Soft Parser WO 8-bit wrap, Hard Parser cplan mod-256 wrap, UDP SSA_ERROR_MASK L4CV, IPv4 ver5+ihl3."""
    from fman_emu.parser import ETH_HXS, IPV4_HXS, SSA_EN, SSA_ERROR_MASK, UDP_HXS
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")
    f_udp = dict(parser_frames())["ipv4-udp"]
    udp_zero = struct.pack(">HHHH", 1000, 2000, 12, 0x0000) + b"ZERO"
    f_v6_z = eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(udp_zero), 17, 64) + src6 + dst6 + udp_zero
    ip_53 = bytearray(struct.pack(">BBHHHBBH4s4s", 0x53, 0, 40, 1, 0, 64, 17, 0,
                                  bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip_53[10:12] = _ip4_csum(ip_53).to_bytes(2, "big")
    f_v4_53 = eth + b"\x08\x00" + bytes(ip_53) + udp_zero
    f_v4_53 += bytes(max(0, 60 - len(f_v4_53)))
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}

    frames = [("v4_cplan_wrap", f_udp), ("v6_udp_zero_masked", f_v6_z), ("v4_ver5_ihl3", f_v4_53)]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * ETH_HXS] = 8 << 24
    cfg[2 * IPV4_HXS] = 8 << 24
    cfg[2 * UDP_HXS] = SSA_ERROR_MASK
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_sp_wo_wrap_cplan_v4err hard rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=300, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_sp_wo_wrap_cplan_v4err hard read")
    out["hard"] = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out["hard"][name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}

    seq = 0x20
    st8_0 = 0x2800 | (7 << 8) | (0x4F << 1) | 0
    hw = [
        0x0200 | (15 << 1) | 0, 0x00F0,
        0x0080,
        0x0200 | (15 << 1) | 0, 0x001C,
        0x0082,
        0x8000 | (31 << 7) | (31 << 1) | 0,
        st8_0,
        0x1800 | 0x3FE,
    ]
    buf = bytearray(0x200)
    for k, w in enumerate(hw):
        buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
    sp32 = [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(SP_P12_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    s.wblock(fman.fm(0xC7000), sp32, be=True)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * IPV4_HXS] = SSA_EN | seq
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_sp_wo_wrap_cplan_v4err sp rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_udp)], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    vals = s.rblock(fman.fm(DATA + 0x200), 3, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_sp_wo_wrap_cplan_v4err sp read")
    out["sp_wo_wrap"] = [hex(w) for w in (vals.value or [])]
    runner.check("parser_sp_wo_wrap_cplan_v4err: WO 8-bit wrap, cplan mod-256, UDP masked L4CV, IPv4 0x53",
                 out["hard"]["count"] == 3
                 and out["hard"]["v4_cplan_wrap"]["pr"][5] == "0xffffff0c"
                 and out["hard"]["v6_udp_zero_masked"]["fd_status"] == "0x4"
                 and out["hard"]["v4_ver5_ihl3"]["pr"][1] == "0x82500000"
                 and out["sp_wo_wrap"][1] == "0xa000001", str(out))
    return out


def keygen_empty_key_or_absent_ar(board, lib):
    """KeyGen empty hash key, GEC OR on absent header (DV[0]), FMKG_AR readback, FMKG_TPC across FM_RSTC, NSS SI."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("empty_key", f_udp,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, fqb=0x2000, hc=0x000000FF)),
        ("gec_or_absent", f_udp,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, dv0=0xAB123456, fqb=0x3000, hc=0x00000000,
             gec0=(1 << 31) | (2 << 29) | (16 << 24) | (0xFF << 16) | (1 << 15) | (0x05 << 8) | 0)),
        ("nss_si", f_udp,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x00000001, ekfc=0, fqb=0x4000, hc=0x000000FF)),
    ]
    out = {}
    for label, frame, kg_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        tpc_pre_rst = s.r32(fman.fm(KG + 0x028), be=True)
        fman.fman_reset(s)
        tpc_post_rst = s.r32(fman.fm(KG + 0x028), be=True)
        fman.iram_load(s, words_of(KG_P12_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        ar_rd = s.r32(fman.fm(KG + 0x1FC), be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480100, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_empty_key_or_absent_ar[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
        tpc_after = s.r32(fman.fm(KG + 0x028), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_empty_key_or_absent_ar[{label}] read")
        out[label] = {
            "ar": hex(ar_rd.value or 0),
            "tpc_kept_on_reset": (tpc_post_rst.value == tpc_pre_rst.value),
            "tpc_delta": ((tpc_after.value or 0) - (tpc_post_rst.value or 0)) & 0xFFFFFFFF,
            "vals": [hex(w) for w in (vals.value or [])],
        }
    runner.check("keygen_empty_key_or_absent_ar: empty key, GEC OR absent DV, TPC survives FM_RSTC, NSS SI",
                 out["empty_key"]["vals"][0] == "0x20ff" and out["empty_key"]["tpc_delta"] == 1
                 and out["empty_key"]["tpc_kept_on_reset"]
                 and out["gec_or_absent"]["vals"][0] == "0x30ab"
                 and out["nss_si"]["vals"][0] == "0x0" and out["nss_si"]["tpc_delta"] == 1, str(out))
    return out


def policer_flmc_sten0_keep_override(board, lib):
    """Policer FLMC with STEN=0 vs STEN=1 on L4-absent FLS_L4, keep_override in 2698 & 4115, counters survive FM_RSTC."""
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    f_nonip = eth + b"\x88\xb5" + bytes(46)
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("sten0_flm", f_nonip, 0x80000000, [
            _pl_profile(0, mode=0x9000E000, cbs=0x1000, pbs=0x1000, cts=0x80000000, pts=0x80000000,
                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ], 0),
        ("sten1_flm", f_nonip, 0xC0000000, [
            _pl_profile(0, mode=0x9000E000, cbs=0x1000, pbs=0x1000, cts=0x80000000, pts=0x80000000,
                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ], 0),
        ("keep_ov_2698", f_udp, 0xC0000000, [
            _pl_profile(0, mode=0x86000000, gnia=0x804C8001, ynia=0x804C8001, rnia=0x804C8001),
            _pl_profile(1, mode=0x96800000, cbs=4, pbs=4, cts=0xC0000000, pts=0xC0000000,
                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ], 1),
        ("keep_ov_4115", f_udp, 0xC0000000, [
            _pl_profile(0, mode=0x86000000, gnia=0x804C8001, ynia=0x804C8001, rnia=0x804C8001),
            _pl_profile(1, mode=0xA6800000, cbs=4, pbs=4, cts=0xC0000000, pts=0xC0000000,
                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ], 1),
    ]
    out = {}
    # Verify FMPL_RPC..FLMC survive FM_RSTC while FMPL_DPMR resets
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=5)
    s.w32(fman.fm(PL + 0x030), 0x5678, be=True)
    s.w32(fman.fm(PL + 0x034), 0x9ABC, be=True)
    s.w32(fman.fm(PL + 0x200), 0x00010203, be=True)
    fman.fman_reset(s)
    rst_tpc = s.r32(fman.fm(PL + 0x030), be=True)
    rst_flmc = s.r32(fman.fm(PL + 0x034), be=True)
    rst_dpmr = s.r32(fman.fm(PL + 0x200), be=True)
    hr = board.run(s)
    runner.expect_ok(hr, "policer_flmc_sten0_keep_override reset check")
    out["reset_keep"] = {
        "tpc": hex(rst_tpc.value or 0),
        "flmc": hex(rst_flmc.value or 0),
        "dpmr": hex(rst_dpmr.value or 0),
    }
    for label, frame, gcr, profs, read_pnum in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PL_EDGE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(PL + 0x000), gcr, be=True)
        s.w32(fman.fm(PL + 0x030), 0, be=True)
        s.w32(fman.fm(PL + 0x034), 0, be=True)
        for pw in profs:
            for off, val in pw:
                s.w32(fman.fm(PL + off), val, be=True)
                if off == 0x08C:
                    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x004C8000, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_flmc_sten0_keep_override[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        tag = s.r32(fman.fm(DATA + 0x100), be=True)
        fd_st = s.r32(fman.fm(DATA + 0x104), be=True)
        tpc = s.r32(fman.fm(PL + 0x030), be=True)
        flmc = s.r32(fman.fm(PL + 0x034), be=True)
        s.w32(fman.fm(PL + 0x08C), (1 << 31) | (1 << 30) | (read_pnum << 16), be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        cts = s.r32(fman.fm(PL + 0x0B4), be=True)
        pts = s.r32(fman.fm(PL + 0x0B8), be=True)
        gpc = s.r32(fman.fm(PL + 0x0BC), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_flmc_sten0_keep_override[{label}] read")
        out[label] = {
            "tag": tag.value,
            "fd_status": hex(fd_st.value or 0),
            "tpc": tpc.value,
            "flmc": flmc.value,
            "cts": hex(cts.value or 0),
            "pts": hex(pts.value or 0),
            "gpc": gpc.value,
        }
    runner.check("policer_flmc_sten0_keep_override: FLMC STEN=0/1, keep_override 2698/4115, counters survive FM_RSTC",
                 out["reset_keep"] == {"tpc": "0x5678", "flmc": "0x9abc", "dpmr": "0x0"}
                 and out["sten0_flm"]["flmc"] == 0 and out["sten0_flm"]["fd_status"] == "0x100"
                 and out["sten1_flm"]["flmc"] == 1
                 and out["keep_ov_2698"]["cts"] == "0x60000000" and out["keep_ov_2698"]["pts"] == "0x60000000"
                 and out["keep_ov_4115"]["cts"] == "0x60000000" and out["keep_ov_4115"]["pts"] == "0x80000000",
                 str(out))
    return out


CORE_P17_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
    csum.init
    li16 r6, 0x280
    add32 r6, r23, r6
    li16 r7, 0x290
    add32 r7, r23, r7
    unit.arg1 r7, r7
    li16 r8, 3
    csumcopy.accum r8, r6, 0x0
    csum.result r9
    memw.write.s0 0x9, r23, 0x200
    memw.read.s0 0x10, r23, 0x290
    memw.write.s0 0x10, r23, 0x204
    memw.read.s0 0x10, r23, 0x294
    memw.write.s0 0x10, r23, 0x208
    li16 r11, 0
    li16 r12, 0x0001
    li16 r13, target_set
    brbitset.ind r12, 0, r13
    ori16 r11, 0x100
target_set:
    ori16 r11, 0x001
    li16 r13, target_clr
    brbitclr.ind r12, 31, r13
    ori16 r11, 0x200
target_clr:
    ori16 r11, 0x002
    li16 r13, target_not_taken
    brbitset.ind r12, 31, r13
    ori16 r11, 0x004
target_not_taken:
    memw.write.s0 0xb, r23, 0x20c
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p17c_end:
    park.cont p17c_end
"""


def core_csumcopy_desc_le_iadd_brbitind(board, lib):
    """csumcopy.accum without csum.setup (LE), FM_IADD read auto-increment, brbitset.ind / brbitclr.ind."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P17_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(0xC4000), 0x80000000, be=True)
    id0 = s.r32(fman.fm(0xC4004), be=True)
    id1 = s.r32(fman.fm(0xC4004), be=True)
    iadd_after = s.r32(fman.fm(0xC4000), be=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.w32(fman.fm(DATA + 0x280), 0x11223344, be=True)
    s.w32(fman.fm(DATA + 0x284), 0x55667788, be=True)
    s.w32(fman.fm(DATA + 0x290), 0xAAAAAAAA, be=True)
    s.w32(fman.fm(DATA + 0x294), 0xBBBBBBBB, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_csumcopy_desc_le_iadd_brbitind")
    keys = ["csum_desc_le", "dst0", "dst1", "brbit_ind"]
    out = {
        "iadd_id0": hex(id0.value or 0),
        "iadd_id1": hex(id1.value or 0),
        "iadd_after": hex(iadd_after.value or 0),
        **dict(zip(keys, [hex(w) for w in (r.value or [])])),
    }
    runner.check("core_csumcopy_desc_le_iadd_brbitind: LE csumcopy, IADD read auto-inc, brbitset/clr.ind",
                 out["iadd_after"] == "0x80000008" and out["csum_desc_le"] == "0x6644"
                 and out["dst0"] == "0x11223344" and out["brbit_ind"] == "0x7", str(out))
    return out


def parser_dcl4c_pad_and_4vlan(board, lib):
    """DCL4C + PAD_REMOVAL on padded TCP/UDP, 4 VLAN tags, and IPv4 tot20 + UDP under PAD_REMOVAL."""
    from fman_emu.parser import PAD_REMOVAL, TCP_HXS, UDP_HXS
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    f_udp_base = dict(parser_frames())["ipv4-udp"]

    def mk_v4_pad(totlen, proto, l4, pad_byte=0xAA):
        ip = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, totlen, 1, 0, 64, proto, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
        ip[10:12] = _ip4_csum(ip).to_bytes(2, "big")
        f = eth + b"\x08\x00" + bytes(ip) + l4
        return f + bytes([pad_byte]) * max(0, 60 - len(f))

    udp_ok = bytearray(struct.pack(">HHHH", 1000, 2000, 12, 0) + b"ABCD")
    ps_u = bytes((10, 0, 0, 1, 10, 0, 0, 2, 0, 17)) + len(udp_ok).to_bytes(2, "big")
    udp_ok[6:8] = (~_ones_sum(ps_u + bytes(udp_ok)) & 0xFFFF).to_bytes(2, "big")
    f_udp_pad = mk_v4_pad(32, 17, bytes(udp_ok), 0xAA)

    tcp_ok = bytearray(struct.pack(">HHIIBBHHH", 1000, 2000, 1, 2, 0x50, 0x10, 1024, 0, 0))
    ps_t = bytes((10, 0, 0, 1, 10, 0, 0, 2, 0, 6)) + len(tcp_ok).to_bytes(2, "big")
    tcp_ok[16:18] = (~_ones_sum(ps_t + bytes(tcp_ok)) & 0xFFFF).to_bytes(2, "big")
    f_tcp_pad = mk_v4_pad(40, 6, bytes(tcp_ok), 0x55)

    f_v4_tot20_udp = mk_v4_pad(20, 17, bytes(udp_ok), 0xAA)
    f_4vlan = eth + b"\x81\x00\x00\x0a\x81\x00\x00\x14\x81\x00\x00\x1e\x81\x00\x00\x28" + f_udp_base[12:]

    base = 0x80000 + RX_PARSE * 0x1000
    out = {}
    for label, rfne_hi, frames in [
        ("normal_pad", 0x00000000, [("udp_pad", f_udp_pad), ("tcp_pad", f_tcp_pad), ("v4_tot20_udp", f_v4_tot20_udp), ("four_vlan", f_4vlan)]),
        ("dcl4c_pad", 0x10000000, [("udp_pad_dcl4c", f_udp_pad), ("tcp_pad_dcl4c", f_tcp_pad)]),
    ]:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PR_EDGE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        cfg[2 * TCP_HXS] = PAD_REMOVAL
        cfg[2 * UDP_HXS] = PAD_REMOVAL
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        if rfne_hi:
            s.w32(fman.fm(base + 0x000), 0, be=True)
            s.w32(fman.fm(base + 0x020), rfne_hi | 0x00440000, be=True)
            s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"parser_dcl4c_pad_and_4vlan[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f) for _, f in frames], listen_ms=300, gap_ms=30)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        cnt = s.r32(fman.fm(DATA + 0x100), be=True)
        recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"parser_dcl4c_pad_and_4vlan[{label}] read")
        out[label] = {"count": cnt.value}
        for (name, _), r in zip(frames, recs):
            v = r.value or [0] * 10
            out[label][name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
    runner.check("parser_dcl4c_pad_and_4vlan: DCL4C skips PAD_REMOVAL, 4 VLANs, IPv4 tot20 UDP error 2",
                 out["normal_pad"]["udp_pad"]["pr"][2] == "0x7d0ffff"
                 and out["dcl4c_pad"]["udp_pad_dcl4c"]["pr"][2] == "0x7d0aaaa"
                 and out["normal_pad"]["v4_tot20_udp"]["pr"][1] == "0x80005200"
                 and out["normal_pad"]["four_vlan"]["pr"][5] == "0xff0e1a1c", str(out))
    return out


def keygen_ar_err_wsel_sym_gec10(board, lib):
    """KeyGen FMKG_AR ER bit, WSEL[0] SPC preserve/overwrite, symmetric SA|DA|PROTO, GEC HT=0x10 + mask."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}

    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
    for off, val in _kg_partition(0x80000000):
        s.w32(fman.fm(KG + off), val, be=True)
        if off == 0x1FC:
            s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(KG + 0x1FC), 0x80050000 | RX_PARSE, be=True)
    s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    ar_err = s.r32(fman.fm(KG + 0x1FC), be=True)
    s.w32(fman.fm(KG + 0x100 + 16 * 4), 0x12345678, be=True)
    s.w32(fman.fm(KG + 0x1FC), 0x80008000, be=True)
    s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(KG + 0x100 + 16 * 4), 0x99999999, be=True)
    s.w32(fman.fm(KG + 0x1FC), 0x80000000, be=True)
    s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(KG + 0x1FC), 0xC0000000, be=True)
    s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    spc_kept = s.r32(fman.fm(KG + 0x100 + 16 * 4), be=True)
    h = board.run(s)
    runner.expect_ok(h, "keygen_ar_err_wsel_sym_gec10 ar_wsel")
    out["ar_wsel"] = {"ar_err": hex(ar_err.value or 0), "spc_kept": hex(spc_kept.value or 0)}

    cases = [
        ("sym_sa_da_proto", f_udp,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0x00000700, fqb=0x2000, hc=0x400000FF)),
        ("gec_ht10_mask", f_udp,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, dv0=0x12345678, fqb=0x3000, hc=0x000000FF,
             gec0=(1 << 31) | (2 << 29) | (3 << 24) | (0x0F << 16) | (0x10 << 8) | 0)),
    ]
    for label, frame, kg_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P12_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480100, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_ar_err_wsel_sym_gec10[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_ar_err_wsel_sym_gec10[{label}] read")
        out[label] = [hex(w) for w in (vals.value or [])]
    runner.check("keygen_ar_err_wsel_sym_gec10: AR ER bit, WSEL SPC preserve, SYM SA|DA|PROTO, GEC HT=0x10",
                 out["ar_wsel"]["ar_err"] == "0x20050010" and out["ar_wsel"]["spc_kept"] == "0x12345678"
                 and out["sym_sa_da_proto"][0] == "0x20a4" and out["gec_ht10_mask"][0] == "0x3015", str(out))
    return out


def policer_rbfls_fcs_ovclr_yr(board, lib):
    """Policer RBFLS=0/1 + FCS=1 on L4-absent & L3/L4, pre=OVERRIDE with OVCLR=YELLOW/RED in 2698/4115."""
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    f_nonip = eth + b"\x88\xb5" + bytes(46)
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("rbfls0_fcs1_nonip", f_nonip, [
            _pl_profile(0, mode=0x9000E400, cbs=0x1000, pbs=0x1000, cts=0x80000000, pts=0x80000000,
                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ], 0),
        ("rbfls1_fcs1_nonip", f_nonip, [
            _pl_profile(0, mode=0x9000EC00, cbs=0x1000, pbs=0x1000, cts=0x80000000, pts=0x80000000,
                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ], 0),
        ("fls_l3_fcs1_udp", f_udp, [
            _pl_profile(0, mode=0x9000B400, cbs=0x1000, pbs=0x1000, cts=0x80000000, pts=0x80000000,
                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ], 0),
        ("pre_ov_to_y_2698", f_udp, [
            _pl_profile(0, mode=0x86000000, gnia=0x804C8001, ynia=0x804C8001, rnia=0x804C8001),
            _pl_profile(1, mode=0x92800000, cbs=4, pbs=4, cts=0xC0000000, pts=0xC0000000,
                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ], 1),
        ("pre_ov_to_r_4115", f_udp, [
            _pl_profile(0, mode=0x86000000, gnia=0x804C8001, ynia=0x804C8001, rnia=0x804C8001),
            _pl_profile(1, mode=0xA4800000, cbs=4, pbs=4, cts=0xC0000000, pts=0xC0000000,
                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ], 1),
    ]
    out = {}
    for label, frame, profs, read_pnum in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PL_EDGE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(PL + 0x000), 0xC0000000, be=True)
        for off in (0x20, 0x24, 0x28, 0x2C, 0x30, 0x34):
            s.w32(fman.fm(PL + off), 0, be=True)
        for pw in profs:
            for off, val in pw:
                s.w32(fman.fm(PL + off), val, be=True)
                if off == 0x08C:
                    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x004C8000, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_rbfls_fcs_ovclr_yr[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        tag = s.r32(fman.fm(DATA + 0x100), be=True)
        fd_st = s.r32(fman.fm(DATA + 0x104), be=True)
        rypc = s.r32(fman.fm(PL + 0x02C), be=True)
        rrpc = s.r32(fman.fm(PL + 0x028), be=True)
        s.w32(fman.fm(PL + 0x08C), (1 << 31) | (1 << 30) | (read_pnum << 16), be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        cts = s.r32(fman.fm(PL + 0x0B4), be=True)
        pts = s.r32(fman.fm(PL + 0x0B8), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_rbfls_fcs_ovclr_yr[{label}] read")
        out[label] = {
            "tag": tag.value,
            "fd_status": hex(fd_st.value or 0),
            "rypc": rypc.value,
            "rrpc": rrpc.value,
            "cts": hex(cts.value or 0),
            "pts": hex(pts.value or 0),
        }
    runner.check("policer_rbfls_fcs_ovclr_yr: RBFLS/FCS lengths and pre=OVERRIDE OVCLR=Y/R",
                 out["rbfls0_fcs1_nonip"]["cts"] == "0x7e000000"
                 and out["rbfls1_fcs1_nonip"]["cts"] == "0x7e000000"
                 and out["fls_l3_fcs1_udp"]["cts"] == "0x7e900000"
                 and out["pre_ov_to_y_2698"]["cts"] == "0x60000000"
                 and out["pre_ov_to_r_4115"]["pts"] == "0x80000000", str(out))
    return out


CORE_P18_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
    csum.init
    li16 r6, 0x280
    add32 r6, r23, r6
    li16 r7, 0x290
    add32 r7, r23, r7
    unit.arg1 r7, r7
    li16 r8, 0
    csumcopy.accum r8, r6, 0x0
    csum.result r9
    memw.write.s0 0x9, r23, 0x200
    memw.read.s0 0x10, r23, 0x290
    memw.write.s0 0x10, r23, 0x204
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p18c_end:
    park.cont p18c_end
"""


def core_csum1_le_iadd0_sp_ocadd(board, lib):
    """csumcopy.accum count=0 LE (1-byte), FM_IADD AIE=0, Soft Parser 0x0006 16-bit ones-complement add."""
    from fman_emu.parser import IPV4_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    out = {}

    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P18_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(0xC4000), 0x00000000, be=True)
    id0 = s.r32(fman.fm(0xC4004), be=True)
    id1 = s.r32(fman.fm(0xC4004), be=True)
    iadd_after = s.r32(fman.fm(0xC4000), be=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.w32(fman.fm(DATA + 0x280), 0x11223344, be=True)
    s.w32(fman.fm(DATA + 0x290), 0xAAAAAAAA, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_csum1_le_iadd0_sp_ocadd core")
    out["core"] = {
        "iadd_id0": hex(id0.value or 0),
        "iadd_id1": hex(id1.value or 0),
        "iadd_after": hex(iadd_after.value or 0),
        "csum_1b_le": hex((r.value or [0, 0])[0]),
        "dst0": hex((r.value or [0, 0])[1]),
    }

    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    seq = 0x20
    st8_0 = 0x2800 | (7 << 8) | (0x4F << 1) | 0
    for label, a, b in [("oc_ffff_1", 0xFFFF, 0x0001), ("oc_8000_8000", 0x8000, 0x8000)]:
        hw = [
            0x0200 | (15 << 1) | 0, a,
            0x0200 | (15 << 1) | 1, b,
            0x0006,
            st8_0,
            0x1800 | 0x3FE,
        ]
        buf = bytearray(0x200)
        for k, w in enumerate(hw):
            buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
        sp32 = [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(SP_P12_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.wblock(fman.fm(0xC7000), sp32, be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        cfg[2 * IPV4_HXS] = SSA_EN | seq
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        h = board.run(s)
        runner.expect_ok(h, f"core_csum1_le_iadd0_sp_ocadd[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 3, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"core_csum1_le_iadd0_sp_ocadd[{label}] read")
        out[label] = [hex(w) for w in (vals.value or [])]
    runner.check("core_csum1_le_iadd0_sp_ocadd: 1B LE csumcopy, IADD AIE=0, SP 0x0006 carry wrap",
                 out["core"]["iadd_id0"] == out["core"]["iadd_id1"] and out["core"]["iadd_after"] == "0x0"
                 and out["core"]["csum_1b_le"] == "0x4433" and out["core"]["dst0"] == "0xaaaaaa44"
                 and out["oc_ffff_1"][1] == "0x1" and out["oc_8000_8000"][1] == "0x1", str(out))
    return out


def parser_v4_opts_df_v6_dest_sp_cmp(board, lib):
    """IPv4 IHL=28 & DF=1 under PAD_REMOVAL, IPv6 DestOpts+Routing+TCP, SP 0x06/0x07/0x007C/0x3000 concat."""
    from fman_emu.parser import IPV4_HXS, PAD_REMOVAL, SSA_EN, UDP_HXS
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")
    f_udp = dict(parser_frames())["ipv4-udp"]

    udp_ok = bytearray(struct.pack(">HHHH", 1000, 2000, 12, 0) + b"OPTS")
    ps_u = bytes((10, 0, 0, 1, 10, 0, 0, 2, 0, 17)) + len(udp_ok).to_bytes(2, "big")
    udp_ok[6:8] = (~_ones_sum(ps_u + bytes(udp_ok)) & 0xFFFF).to_bytes(2, "big")

    ip_opt = bytearray(struct.pack(">BBHHHBBH4s4s", 0x47, 0, 28 + len(udp_ok), 1, 0, 64, 17, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))) + b"\x01" * 8)
    ip_opt[10:12] = _ip4_csum(ip_opt).to_bytes(2, "big")
    f_v4_opts = eth + b"\x08\x00" + bytes(ip_opt) + bytes(udp_ok)
    f_v4_opts += b"\xAA" * (60 - len(f_v4_opts))

    ip_df = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp_ok), 2, 0x4000, 64, 17, 0,
                                  bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip_df[10:12] = _ip4_csum(ip_df).to_bytes(2, "big")
    f_v4_df = eth + b"\x08\x00" + bytes(ip_df) + bytes(udp_ok)
    f_v4_df += b"\xBB" * (60 - len(f_v4_df))

    tcp_v6 = bytearray(struct.pack(">HHIIBBHHH", 1234, 5678, 1, 2, 0x50, 0x10, 1024, 0, 0))
    ps_6 = src6 + dst6 + len(tcp_v6).to_bytes(4, "big") + bytes((0, 0, 0, 6))
    tcp_v6[16:18] = (~_ones_sum(ps_6 + bytes(tcp_v6)) & 0xFFFF).to_bytes(2, "big")
    pay6 = bytes((43, 0, 1, 4, 0, 0, 0, 0)) + bytes((6, 0, 0, 0, 0, 0, 0, 0)) + bytes(tcp_v6)
    f_v6_chain = eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(pay6), 60, 64) + src6 + dst6 + pay6

    base = 0x80000 + RX_PARSE * 0x1000
    out = {}
    frames = [("v4_opts_pad", f_v4_opts), ("v4_df_pad", f_v4_df), ("v6_dest_rtg_tcp", f_v6_chain)]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * UDP_HXS] = PAD_REMOVAL
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_v4_opts_df_v6_dest_sp_cmp hard rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=300, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_v4_opts_df_v6_dest_sp_cmp hard read")
    out["hard"] = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out["hard"][name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}

    seq = 0x20
    st8_0 = 0x2800 | (7 << 8) | (0x4F << 1) | 0
    hw = [
        0x06F0,
        0x071C,
        0x8000 | (31 << 7) | (31 << 1) | 0,
        0x0200 | (15 << 1) | 1, 0x0001,
        0x007C, seq + 9,
        0x0200 | (15 << 1) | 0, 0xDEAD,
        0x3800 | (0x01 << 4) | (1 << 1) | 0,
        st8_0,
        0x1800 | 0x3FE,
    ]
    buf = bytearray(0x200)
    for k, w in enumerate(hw):
        buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
    sp32 = [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(SP_P12_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    s.wblock(fman.fm(0xC7000), sp32, be=True)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * IPV4_HXS] = SSA_EN | seq
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_v4_opts_df_v6_dest_sp_cmp sp rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_udp)], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    vals = s.rblock(fman.fm(DATA + 0x200), 3, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_v4_opts_df_v6_dest_sp_cmp sp read")
    out["sp_imm_wo_cmp"] = [hex(w) for w in (vals.value or [])]
    runner.check("parser_v4_opts_df_v6_dest_sp_cmp: IPv4 opts/DF PAD_REMOVAL, IPv6 DestOpts+Rtg, SP 0x06/0x07/0x007C",
                 out["hard"]["v4_opts_pad"]["pr"][1] == "0x81004900"
                 and out["hard"]["v4_df_pad"]["pr"][1] == "0x80004900"
                 and out["hard"]["v6_dest_rtg_tcp"]["pr"][1] == "0x41002500"
                 and out["sp_imm_wo_cmp"][0] == "0xa00" and out["sp_imm_wo_cmp"][1] == "0x10000", str(out))
    return out


def keygen_feer_cpg_bmcl0_gec_ipn(board, lib):
    """KeyGen FMKG_FEER/EER W1C, SEL=1 CPG default 0xFFFFFFFF & no ER, BMCL=0 on IP_SA, GEC HT=0x0C/0x1C."""
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    f_udp, f_v6 = pf["ipv4-udp"], pf["ipv6-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}

    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
    s.w32(fman.fm(KG + 0x064), 0xC0000000, be=True)
    eer_set = s.r32(fman.fm(KG + 0x00C), be=True)
    s.w32(fman.fm(KG + 0x00C), 0x40000000, be=True)
    eer_half = s.r32(fman.fm(KG + 0x00C), be=True)
    s.w32(fman.fm(KG + 0x00C), 0x80000000, be=True)
    eer_clr = s.r32(fman.fm(KG + 0x00C), be=True)
    for off, val in _kg_partition(0x80000000):
        s.w32(fman.fm(KG + off), val, be=True)
        if off == 0x1FC:
            s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(KG + 0x100), 0x11223344, be=True)
    s.w32(fman.fm(KG + 0x1FC), 0x81000000, be=True)
    s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(KG + 0x100), 0, be=True)
    s.w32(fman.fm(KG + 0x1FC), 0xC1000000, be=True)
    s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    cpg_rd = s.r32(fman.fm(KG + 0x100), be=True)
    s.w32(fman.fm(KG + 0x1FC), 0x81030000 | RX_PARSE, be=True)
    s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    cpg_err = s.r32(fman.fm(KG + 0x1FC), be=True)
    h = board.run(s)
    runner.expect_ok(h, "keygen_feer_cpg_bmcl0_gec_ipn regs")
    out["regs"] = {
        "eer_set": hex(eer_set.value or 0),
        "eer_half": hex(eer_half.value or 0),
        "eer_clr": hex(eer_clr.value or 0),
        "cpg_rd": hex(cpg_rd.value or 0),
        "cpg_err": hex(cpg_err.value or 0),
    }

    cases = [
        ("bmcl0_ipsa", f_udp,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0x00000400, fqb=0x2000, hc=0x000000FF,
             bmch=(0x15 << 26), bmcl=0x00FFFFFF)),
        ("gec_ipv4_n", f_udp,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, fqb=0x3000, hc=0x000000FF,
             gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x0C << 8) | 12)),
        ("gec_ipv6_n", f_v6,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, fqb=0x4000, hc=0x000000FF,
             gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x1C << 8) | 8)),
    ]
    for label, frame, kg_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P12_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480100, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_feer_cpg_bmcl0_gec_ipn[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_feer_cpg_bmcl0_gec_ipn[{label}] read")
        out[label] = [hex(w) for w in (vals.value or [])]
    runner.check("keygen_feer_cpg_bmcl0_gec_ipn: FEER/EER, CPG default 0xFFFFFFFF & no ER, BMCL=0, GEC 0x0C/0x1C",
                 out["regs"]["eer_set"] == "0xc0000000" and out["regs"]["eer_half"] == "0x80000000"
                 and out["regs"]["cpg_rd"] == "0xffffffff" and out["regs"]["cpg_err"] == "0x1030010"
                 and out["bmcl0_ipsa"][0] == "0x2078" and out["gec_ipv4_n"][0] == "0x30b4", str(out))
    return out


def policer_upcr_w1c_pass_aware_evr(board, lib):
    """Policer UPCR/EEVR/EVR W1C and ALG_PASS blind vs colour-aware pre=OVERRIDE."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("uninit_upcr_w1c", [_pl_profile(0, mode=0x00000000)]),
        ("pass_blind_y", [_pl_profile(0, mode=0xC4000000, gnia=0x80000001, ynia=0x80000002, rnia=0x80000003)]),
        ("pass_blind_r", [_pl_profile(0, mode=0xC8000000, gnia=0x80000001, ynia=0x80000002, rnia=0x80000003)]),
        ("pass_aware_ov_y", [
            _pl_profile(0, mode=0xCC000000, gnia=0x804C8001, ynia=0x804C8001, rnia=0x804C8001),
            _pl_profile(1, mode=0x81000000, gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ]),
        ("pass_aware_ov_r", [
            _pl_profile(0, mode=0xCC000000, gnia=0x804C8001, ynia=0x804C8001, rnia=0x804C8001),
            _pl_profile(1, mode=0x82000000, gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ]),
    ]
    out = {}
    for label, profs in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PL_EDGE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(PL + 0x000), 0xC0000001, be=True)
        for off in (0x20, 0x24, 0x28, 0x2C, 0x30, 0x34):
            s.w32(fman.fm(PL + off), 0, be=True)
        for pw in profs:
            for off, val in pw:
                s.w32(fman.fm(PL + off), val, be=True)
                if off == 0x08C:
                    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        evr_pre = s.r32(fman.fm(PL + 0x008), be=True)
        s.w32(fman.fm(PL + 0x008), 0xC0000000, be=True)
        evr_post = s.r32(fman.fm(PL + 0x008), be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x004C8000, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_upcr_w1c_pass_aware_evr[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        tag = s.r32(fman.fm(DATA + 0x100), be=True)
        fd_st = s.r32(fman.fm(DATA + 0x104), be=True)
        rypc = s.r32(fman.fm(PL + 0x02C), be=True)
        rrpc = s.r32(fman.fm(PL + 0x028), be=True)
        upcr_pre = s.r32(fman.fm(PL + 0x104), be=True)
        eevr_pre = s.r32(fman.fm(PL + 0x014), be=True)
        s.w32(fman.fm(PL + 0x104), 0x80000000, be=True)
        s.w32(fman.fm(PL + 0x014), 0x40000000, be=True)
        upcr_post = s.r32(fman.fm(PL + 0x104), be=True)
        eevr_post = s.r32(fman.fm(PL + 0x014), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_upcr_w1c_pass_aware_evr[{label}] read")
        out[label] = {
            "evr_pre": hex(evr_pre.value or 0),
            "evr_post": hex(evr_post.value or 0),
            "tag": tag.value,
            "fd_status": hex(fd_st.value or 0),
            "rypc": rypc.value,
            "rrpc": rrpc.value,
            "upcr_pre": hex(upcr_pre.value or 0),
            "upcr_post": hex(upcr_post.value or 0),
            "eevr_pre": hex(eevr_pre.value or 0),
            "eevr_post": hex(eevr_post.value or 0),
        }
    runner.check("policer_upcr_w1c_pass_aware_evr: UPCR/EEVR/EVR W1C and ALG_PASS blind/aware",
                 out["uninit_upcr_w1c"]["upcr_pre"] == "0x80108000"
                 and out["uninit_upcr_w1c"]["upcr_post"] == "0x108000"
                 and out["pass_blind_y"]["rypc"] == 1 and out["pass_blind_r"]["rrpc"] == 1
                 and out["pass_aware_ov_y"]["tag"] == 2 and out["pass_aware_ov_r"]["tag"] == 3, str(out))
    return out


CORE_P19_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    li16 r7, 0xFF
    dma.count r7 {{raw20_16=0}}
{_const(27, GBL)}{_const(10, DMA_PATTERN >> 32)}{_const(11, DMA_PATTERN & 0xFFFFFFFF)}{_const(8, DATA + 0x500)}    dma.write r10, r8, configured
    wait.cont p19_s1
p19_s1:
    li16 r7, 0xFF
    dma.count r7 {{raw20_16=0}}
{_const(27, GBL)}{_const(10, DMA_PATTERN >> 32)}{_const(11, DMA_PATTERN & 0xFFFFFFFF)}{_const(8, DATA + 0x300)}    dma.read r10, r8, configured
    wait.cont p19_s2
p19_s2:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x8, r23, 0x300
    memw.write.s0 0x8, r23, 0x200
    memw.read.s0 0x8, r23, 0x3fc
    memw.write.s0 0x8, r23, 0x204
{_const(10, 0x80000001)}    li16 r11, 30
    lsl32 r12, r10, r11 {{reverse, publish}}
    memw.write.s0 0xc, r23, 0x208
    add32 r13, r31, r31 {{carry}}
    memw.write.s0 0xd, r23, 0x20c
    li16 r11, 0
    ror32 r12, r10, r11 {{increment_count, publish}}
    memw.write.s0 0xc, r23, 0x210
    add32 r13, r31, r31 {{carry}}
    memw.write.s0 0xd, r23, 0x214
{_const(10, 0x00000004)}    li16 r11, 1
    ror32 r12, r10, r11 {{increment_count, publish}}
    add32 r13, r31, r31 {{carry}}
    memw.write.s0 0xd, r23, 0x218
    memd.write.s0 0x1f, r23, 0x280
    memw.read.s0 0x8, r23, 0x280
    memw.write.s0 0x8, r23, 0x21c
    memw.read.s0 0x8, r23, 0x284
    memw.write.s0 0x8, r23, 0x220
    memd.read.s0 0x1e, r23, 0x288
    memw.write.s0 0x1e, r23, 0x224
    memw.write.s0 0x1f, r23, 0x228
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p19c_end:
    park.cont p19c_end
"""


def core_dma256_shifts_rev_memd31(board, lib):
    """dma.count=0xFF (256B) write+read, lsl32 {reverse}, ror32 {increment_count} p0=bit n, memd.write 0x1f / memd.read 0x1e."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P19_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.w32(fman.fm(DATA + 0x500), 0xCAFEBABE, be=True)
    s.w32(fman.fm(DATA + 0x5FC), 0xDEADBEEF, be=True)
    s.w32(fman.fm(DATA + 0x300), 0x11111111, be=True)
    s.w32(fman.fm(DATA + 0x3FC), 0x22222222, be=True)
    s.w32(fman.fm(DATA + 0x280), 0x55555555, be=True)
    s.w32(fman.fm(DATA + 0x284), 0x66666666, be=True)
    s.w32(fman.fm(DATA + 0x288), 0x12345678, be=True)
    s.w32(fman.fm(DATA + 0x28C), 0x9ABCDEF0, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    keys = ["dma_w0", "dma_w63", "lsl_rev", "lsl_rev_p0", "ror_inc", "ror_inc_p0",
            "ror_inc_p0_1", "mdw31_hi", "mdw31_lo", "mdr30", "mdr31"]
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_dma256_shifts_rev_memd31")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_dma256_shifts_rev_memd31: 256B DMA, lsl32 reverse, ror32 increment_count p0, memd r31",
                 out["dma_w0"] == "0xcafebabe" and out["dma_w63"] == "0xdeadbeef"
                 and out["lsl_rev"] == "0x2" and out["lsl_rev_p0"] == "0x1"
                 and out["ror_inc"] == "0xc0000000" and out["ror_inc_p0"] == "0x0"
                 and out["ror_inc_p0_1"] == "0x1" and out["mdw31_hi"] == "0x0"
                 and out["mdw31_lo"] == "0x0" and out["mdr30"] == "0x12345678" and out["mdr31"] == "0x0", str(out))
    return out


CORE_P20_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(10, 0x80000001)}    li16 r11, 31
    lsl32 r12, r10, r11 {{reverse, publish}}
    memw.write.s0 0xc, r23, 0x200
    add32 r13, r31, r31 {{carry}}
    memw.write.s0 0xd, r23, 0x204
    li16 r11, 0
    lsr32 r12, r10, r11 {{reverse, publish}}
    memw.write.s0 0xc, r23, 0x208
    add32 r13, r31, r31 {{carry}}
    memw.write.s0 0xd, r23, 0x20c
    asr32 r12, r10, 31 {{publish}}
    memw.write.s0 0xc, r23, 0x210
    add32 r13, r31, r31 {{carry}}
    memw.write.s0 0xd, r23, 0x214
{_const(10, 0x80000000)}    lsl32 r12, r10, 1 {{publish}}
{_const(10, 0x00000002)}    ror32 r12, r10, 1 {{carry, publish}}
    memw.write.s0 0xc, r23, 0x218
    add32 r13, r31, r31 {{carry}}
    memw.write.s0 0xd, r23, 0x21c
{_const(10, 0x80000000)}    lsl32 r12, r10, 1 {{publish}}
{_const(10, 0x00000001)}    ror32 r12, r10, 31 {{carry, publish}}
    memw.write.s0 0xc, r23, 0x220
    add32 r13, r31, r31 {{carry}}
    memw.write.s0 0xd, r23, 0x224
    li16 r10, 0
    li16 r11, 3
    bset32 r12, r10, r11
    memw.write.s0 0xc, r23, 0x228
    bset32 r12, r10, r11 {{reverse}}
    memw.write.s0 0xc, r23, 0x22c
{_const(10, 0xFFFFFFFF)}    bclr32 r12, r10, r11
    memw.write.s0 0xc, r23, 0x230
    bclr32 r12, r10, r11 {{reverse}}
    memw.write.s0 0xc, r23, 0x234
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p20c_end:
    park.cont p20c_end
"""


def core_shift_rev_ror33_bset_rev(board, lib):
    """lsl32/lsr32 {reverse} edge counts, asr32 31, ror33 n=1/31, bset32/bclr32 register & {reverse}."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P20_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    keys = ["lsl_rev31", "lsl_rev31_p0", "lsr_rev0", "lsr_rev0_p0", "asr_rev0", "asr_rev0_p0",
            "ror33_1", "ror33_1_p0", "ror33_31", "ror33_31_p0",
            "bset_r3", "bset_rev3", "bclr_r3", "bclr_rev3"]
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_shift_rev_ror33_bset_rev")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_shift_rev_ror33_bset_rev: reverse shifts, ror33 n=1/31, bset/bclr reg & reverse",
                 out["lsl_rev31"] == "0x80000001" and out["lsr_rev0"] == "0x1"
                 and out["ror33_1"] == "0x80000001" and out["ror33_31"] == "0x6"
                 and out["bset_rev3"] == "0x10000000" and out["bclr_rev3"] == "0xefffffff", str(out))
    return out


def parser_v4_csum_totlen_sp_concat(board, lib):
    """IPv4 bad header checksum (normal & masked), IPv4 totlen>frame, SP PA/FW concat non-byte-aligned."""
    from fman_emu.parser import IPV4_HXS, SSA_EN, SSA_ERROR_MASK
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    f_udp = dict(parser_frames())["ipv4-udp"]
    udp_ok = struct.pack(">HHHH", 1000, 2000, 12, 0x1234) + b"ABCD"

    ip_badc = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 32, 1, 0, 64, 17, 0,
                                    bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip_badc[10:12] = ((_ip4_csum(ip_badc) ^ 1) & 0xFFFF).to_bytes(2, "big")
    f_badc = eth + b"\x08\x00" + bytes(ip_badc) + udp_ok
    f_badc += bytes(max(0, 60 - len(f_badc)))

    ip_big = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 200, 2, 0, 64, 17, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip_big[10:12] = _ip4_csum(ip_big).to_bytes(2, "big")
    f_big = eth + b"\x08\x00" + bytes(ip_big) + udp_ok
    f_big += bytes(max(0, 60 - len(f_big)))

    base = 0x80000 + RX_PARSE * 0x1000
    out = {}
    for label, ssa_v4, frames in [
        ("v4_errs", 0, [("bad_hdr_csum", f_badc), ("totlen_gt_frame", f_big)]),
        ("v4_masked", SSA_ERROR_MASK, [("bad_hdr_csum_masked", f_badc)]),
    ]:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PR_EDGE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        cfg[2 * IPV4_HXS] = ssa_v4
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        h = board.run(s)
        runner.expect_ok(h, f"parser_v4_csum_totlen_sp_concat[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f) for _, f in frames], listen_ms=300, gap_ms=30)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        cnt = s.r32(fman.fm(DATA + 0x100), be=True)
        recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"parser_v4_csum_totlen_sp_concat[{label}] read")
        out[label] = {"count": cnt.value}
        for (name, _), r in zip(frames, recs):
            v = r.value or [0] * 10
            out[label][name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}

    seq = 0x20
    st8_0 = 0x2800 | (7 << 8) | (0x4F << 1) | 0
    hw = [
        0x0200 | (15 << 1) | 0, 0x1234,
        0x1400 | (1 << 4) | (1 << 1) | 0,
        0xC000 | (12 << 7) | (9 << 1) | 0,
        st8_0,
        0x1800 | 0x3FE,
    ]
    buf = bytearray(0x200)
    for k, w in enumerate(hw):
        buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
    sp32 = [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(SP_P12_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    s.wblock(fman.fm(0xC7000), sp32, be=True)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * IPV4_HXS] = SSA_EN | seq
    s.wblock(port_mem, cfg, be=True)
    s.w32(port_mem + 0xC0, 0xAABBCCDD, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_v4_csum_totlen_sp_concat sp rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_udp)], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    vals = s.rblock(fman.fm(DATA + 0x200), 3, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_v4_csum_totlen_sp_concat sp read")
    out["sp_concat"] = [hex(w) for w in (vals.value or [])]
    runner.check("parser_v4_csum_totlen_sp_concat: IPv4 0x8240/0x8230, masked, SP PA/FW concat",
                 out["v4_errs"]["bad_hdr_csum"]["pr"][1] == "0x82400000"
                 and out["v4_errs"]["totlen_gt_frame"]["pr"][1] == "0x82300000"
                 and out["v4_masked"]["bad_hdr_csum_masked"]["fd_status"] == "0x0"
                 and out["sp_concat"][0] == "0x48" and out["sp_concat"][1] == "0xd00000a0", str(out))
    return out


KG_P20_VSP_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_kg {{encoding=b7}}
{BOOT}
rx_kg:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r26, 0x10
    memw.write.s0 0x1, r23, 0x200
    memw.read.s0 0x1, r26, 0x14
    memw.write.s0 0x1, r23, 0x204
    memw.read.s0 0x1, r26, 0x48
    memw.write.s0 0x1, r23, 0x208
    memw.read.s0 0x1, r26, 0x4c
    memw.write.s0 0x1, r23, 0x20c
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def keygen_sel2_read_sym5_vsp_ksps(board, lib):
    """FMKG_AR SEL=2 partition readback, symmetric 5-tuple hash (fwd==rev), VSP KSPS=8 + VSPE=1."""
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}

    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
    for off, val in _kg_partition(0x8000000F, 0x00070003):
        s.w32(fman.fm(KG + off), val, be=True)
        if off == 0x1FC:
            s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(KG + 0x100), 0, be=True)
    s.w32(fman.fm(KG + 0x104), 0, be=True)
    s.w32(fman.fm(KG + 0x1FC), 0xC2000000 | RX_PARSE, be=True)
    s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    p0 = s.r32(fman.fm(KG + 0x100), be=True)
    p1 = s.r32(fman.fm(KG + 0x104), be=True)
    h = board.run(s)
    runner.expect_ok(h, "keygen_sel2_read_sym5_vsp_ksps sel2")
    out["sel2_rd"] = {"sp": hex(p0.value or 0), "cpp": hex(p1.value or 0)}

    def mk_5t(sa, da, sp, dp):
        udp = bytearray(struct.pack(">HHHH", sp, dp, 12, 0) + b"SYM5")
        ps = sa + da + bytes((0, 17, 0, len(udp)))
        udp[6:8] = (~_ones_sum(ps + bytes(udp)) & 0xFFFF).to_bytes(2, "big")
        ip = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp), 1, 0, 64, 17, 0, sa, da))
        ip[10:12] = _ip4_csum(ip).to_bytes(2, "big")
        f = eth + b"\x08\x00" + bytes(ip) + bytes(udp)
        return f + bytes(max(0, 60 - len(f)))

    f_fwd = mk_5t(bytes((10, 1, 2, 3)), bytes((10, 4, 5, 6)), 1111, 2222)
    f_rev = mk_5t(bytes((10, 4, 5, 6)), bytes((10, 1, 2, 3)), 2222, 1111)
    sch_sym5 = _kg_partition(0x80000000) + _kg_scheme(
        0, mode=0x80000001, ekfc=0x00000706, fqb=0x2000, hc=0x400000FF)
    sch_vsp = _kg_partition(0x80000000) + _kg_scheme(
        0, mode=0x80000001, ekfc=0x00000706, fqb=0x2000, hc=0x00FFFFFF,
        om=0x00000001, vsp=(8 << 24) | (0x3F << 12) | 0x10)

    for label, frame, kg_writes in [
        ("sym5_fwd", f_fwd, sch_sym5),
        ("sym5_rev", f_rev, sch_sym5),
        ("vsp_ksps8", f_fwd, sch_vsp),
    ]:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P20_VSP_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480100, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_sel2_read_sym5_vsp_ksps[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_sel2_read_sym5_vsp_ksps[{label}] read")
        out[label] = [hex(w) for w in (vals.value or [])]
    runner.check("keygen_sel2_read_sym5_vsp_ksps: SEL=2 readback, symmetric 5-tuple, VSP KSPS=8 + VSPE=1",
                 out["sel2_rd"] == {"sp": "0x8000000f", "cpp": "0x70003"}
                 and out["sym5_fwd"] == out["sym5_rev"]
                 and out["vsp_ksps8"][0] == "0x320a6294" and out["vsp_ksps8"][1] == "0x1000000", str(out))
    return out


def policer_pmr_port_4115_pre_y_concat(board, lib):
    """FMPL_PMRn (V=1) vs DPMR (V=0), RFC-4115 pre=YELLOW stay/red, and RFC-4115 profile concatenation."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("pmr_v1_port", 0x00000010, 0x80000020, 0x004C0000, [
            _pl_profile(0x10, mode=0xC0000000, gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
            _pl_profile(0x20, mode=0xC8000000, gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ], 0x20),
        ("pmr_v0_dpmr", 0x00000010, 0x00000020, 0x004C0000, [
            _pl_profile(0x10, mode=0xC0000000, gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
            _pl_profile(0x20, mode=0xC8000000, gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ], 0x10),
        ("r4115_pre_y_stay", 0, 0, 0x004C8000, [
            _pl_profile(0, mode=0xC4000000, gnia=0x804C8001, ynia=0x804C8001, rnia=0x804C8001),
            _pl_profile(1, mode=0xA0800000, cbs=4, pbs=4, cts=0x80000000, pts=0x80000000,
                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ], 1),
        ("r4115_pre_y_red", 0, 0, 0x004C8000, [
            _pl_profile(0, mode=0xC4000000, gnia=0x804C8001, ynia=0x804C8001, rnia=0x804C8001),
            _pl_profile(1, mode=0xA0800000, cbs=4, pbs=4, cts=0x80000000, pts=0x00000000,
                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ], 1),
    ]
    out = {}
    for label, dpmr, pmrn, nia, profs, read_pnum in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PL_EDGE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(PL + 0x000), 0xC0000000, be=True)
        s.w32(fman.fm(PL + 0x200), dpmr, be=True)
        s.w32(fman.fm(PL + 0x200 + 4 * RX_PARSE), pmrn, be=True)
        for off in (0x20, 0x24, 0x28, 0x2C, 0x30, 0x34):
            s.w32(fman.fm(PL + off), 0, be=True)
        for pw in profs:
            for off, val in pw:
                s.w32(fman.fm(PL + off), val, be=True)
                if off == 0x08C:
                    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), nia, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_pmr_port_4115_pre_y_concat[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        tag = s.r32(fman.fm(DATA + 0x100), be=True)
        fd_st = s.r32(fman.fm(DATA + 0x104), be=True)
        rypc = s.r32(fman.fm(PL + 0x02C), be=True)
        rrpc = s.r32(fman.fm(PL + 0x028), be=True)
        s.w32(fman.fm(PL + 0x08C), (1 << 31) | (1 << 30) | (read_pnum << 16), be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        cts = s.r32(fman.fm(PL + 0x0B4), be=True)
        pts = s.r32(fman.fm(PL + 0x0B8), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_pmr_port_4115_pre_y_concat[{label}] read")
        out[label] = {
            "tag": tag.value,
            "fd_status": hex(fd_st.value or 0),
            "rypc": rypc.value,
            "rrpc": rrpc.value,
            "cts": hex(cts.value or 0),
            "pts": hex(pts.value or 0),
        }
    runner.check("policer_pmr_port_4115_pre_y_concat: PMRn V=1/0, RFC-4115 pre=YELLOW stay/red",
                 out["pmr_v1_port"]["tag"] == 3 and out["pmr_v0_dpmr"]["tag"] == 1
                 and out["r4115_pre_y_stay"]["tag"] == 2 and out["r4115_pre_y_stay"]["pts"] == "0x60000000"
                 and out["r4115_pre_y_red"]["tag"] == 3 and out["r4115_pre_y_red"]["rrpc"] == 1, str(out))
    return out


CORE_P21_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(1, 0x10203040)}{_const(2, 0xFFFFFFFF)}    addlane8 r3, r1, 0, 0x01
    memw.write.s0 0x3, r23, 0x200
    addlane8 r4, r1, 3, 0xff
    memw.write.s0 0x4, r23, 0x204
    sublane8 r5, r1, 2, 0x01
    memw.write.s0 0x5, r23, 0x208
    andlane8 r6, r2, 1, 0xf0
    memw.write.s0 0x6, r23, 0x20c
    orlane8  r7, r1, 0, 0x81
    memw.write.s0 0x7, r23, 0x210
    andnlane8 r8, r2, 3, 0x0f
    memw.write.s0 0x8, r23, 0x214
    addlane8 r9, r2, 3, 0x01 {{publish}}
    memw.write.s0 0x9, r23, 0x218
    addlane8 r10, r1, 2, 0x00 {{carry}}
    memw.write.s0 0xa, r23, 0x21c
    sublane8 r11, r1, 3, 0x00 {{borrow}}
    memw.write.s0 0xb, r23, 0x220
{_const(1, 0x12345678)}{_const(2, 0xABCDEF01)}{_const(12, 0xDEADBE08)}    merge32 r3, r2, r1, 24, 0
    memw.write.s0 0x3, r23, 0x224
    merge32 r4, r1, r2, 16, 8
    memw.write.s0 0x4, r23, 0x228
    merge32 r5, r1, r2, 28, 28
    memw.write.s0 0x5, r23, 0x22c
    merge32 r6, r1, r2, 0, 0
    memw.write.s0 0x6, r23, 0x230
    merge32 r7, r1, r2, 8, 24
    memw.write.s0 0x7, r23, 0x234
    rotmask32 r8, r1, 8, 16, 8
    memw.write.s0 0x8, r23, 0x238
    rotmask32 r9, r1, r12, 16, 8
    memw.write.s0 0x9, r23, 0x23c
    rotmask32 r10, r1, 0, 28, 3
    memw.write.s0 0xa, r23, 0x240
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p21c_end:
    park.cont p21c_end
"""


def core_lanes_merge_rotmask(board, lib):
    """Byte-lane ALU immediates with carry/borrow/publish, merge8/merge32 wraparound, rotmask32 imm/reg."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P21_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    keys = ["addl0", "addl3", "subl2", "andl1", "orl0", "andnl3", "addl3_wrap", "addl2_c", "subl3_b",
            "merge8", "m32_16_8", "m32_28_28", "m32_0_0", "m32_8_24", "rm_imm", "rm_reg", "rm_wrap"]
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_lanes_merge_rotmask")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_lanes_merge_rotmask: byte-lane ALU, merge8/merge32, rotmask32",
                 out["addl2_c"] == "0x10203041" and out["subl3_b"] == "0x1020303f"
                 and out["m32_28_28"] == "0x1bcdef08" and out["rm_imm"] == "0x7800"
                 and out["rm_wrap"] == "0x8", str(out))
    return out


def parser_v6_mcast_v4_bcast_sp_sub(board, lib):
    """IPv6 mcast vs unicast cplan, IPv4 bcast/mcast cplan, Soft Parser 32-bit SUB underflow."""
    from fman_emu.parser import IPV4_HXS, IPV6_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6_uc = bytes.fromhex("20010db8000000000000000000000002")
    dst6_mc = bytes.fromhex("ff020000000000000000000000000001")
    f_udp = dict(parser_frames())["ipv4-udp"]

    def mk_v6(dst):
        udp = bytearray(struct.pack(">HHHH", 1000, 2000, 12, 0) + b"MCV6")
        ps = src6 + dst + len(udp).to_bytes(4, "big") + bytes((0, 0, 0, 17))
        udp[6:8] = (~_ones_sum(ps + bytes(udp)) & 0xFFFF).to_bytes(2, "big")
        return eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(udp), 17, 64) + src6 + dst + bytes(udp)

    def mk_v4(dst):
        udp = bytearray(struct.pack(">HHHH", 1000, 2000, 12, 0) + b"MCV4")
        ps = bytes((10, 0, 0, 1)) + dst + bytes((0, 17, 0, len(udp)))
        udp[6:8] = (~_ones_sum(ps + bytes(udp)) & 0xFFFF).to_bytes(2, "big")
        ip = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp), 1, 0, 64, 17, 0,
                                   bytes((10, 0, 0, 1)), dst))
        ip[10:12] = _ip4_csum(ip).to_bytes(2, "big")
        f = eth + b"\x08\x00" + bytes(ip) + bytes(udp)
        return f + bytes(max(0, 60 - len(f)))

    frames = [
        ("v6_unicast", mk_v6(dst6_uc)),
        ("v6_mcast", mk_v6(dst6_mc)),
        ("v4_mcast", mk_v4(bytes((224, 0, 0, 1)))),
        ("v4_bcast", mk_v4(bytes((255, 255, 255, 255)))),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}

    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * IPV4_HXS] = 2 << 24
    cfg[2 * IPV6_HXS] = 3 << 24
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_v6_mcast_v4_bcast_sp_sub hard rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=300, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_v6_mcast_v4_bcast_sp_sub hard read")
    out["hard"] = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out["hard"][name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}

    seq = 0x20
    st8_0 = 0x2800 | (7 << 8) | (0x4F << 1) | 0
    hw = [
        0x0200 | (63 << 1) | 0, 0x0002, 0x0000, 0x3344, 0x1122,
        0x0200 | (63 << 1) | 1, 0x0005, 0x0000, 0xCCDD, 0xAABB,
        0x004A,
        0x005A, 0x0003,
        st8_0,
        0x1800 | 0x3FE,
    ]
    buf = bytearray(0x200)
    for k, w in enumerate(hw):
        buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
    sp32 = [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(SP_P12_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    s.wblock(fman.fm(0xC7000), sp32, be=True)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * IPV4_HXS] = SSA_EN | seq
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_v6_mcast_v4_bcast_sp_sub sp rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_udp)], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    vals = s.rblock(fman.fm(DATA + 0x200), 3, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_v6_mcast_v4_bcast_sp_sub sp read")
    out["sp_sub32"] = [hex(w) for w in (vals.value or [])]
    runner.check("parser_v6_mcast_v4_bcast_sp_sub: IPv6 mcast cplan, IPv4 mcast/bcast, SP sub32",
                 out["hard"]["v6_unicast"]["pr"][1] == "0x40004900"
                 and out["hard"]["v6_mcast"]["pr"][1] == "0x40204904"
                 and out["hard"]["v4_mcast"]["pr"][1] == "0x80204902"
                 and out["hard"]["v4_bcast"]["pr"][1] == "0x80304900", str(out))
    return out


KG_P21_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_kg {{encoding=b7}}
{BOOT}
rx_kg:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r26, 0x10
    memw.write.s0 0x1, r23, 0x200
    memw.read.s0 0x1, r26, 0x14
    memw.write.s0 0x1, r23, 0x204
    memw.read.s0 0x1, r26, 0x48
    memw.write.s0 0x1, r23, 0x208
    memw.read.s0 0x1, r26, 0x4c
    memw.write.s0 0x1, r23, 0x20c
    memb.write.s0 0x1f, r26, 0x14
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def keygen_komv_nopnum_gec_l4(board, lib):
    """KeyGen KOMV bit 30=0/1, NO_PNUM_GEN=1, GEC HT=0x0E (TCP), 0x1E (UDP), 0x2E (TCP options)."""
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    f_udp = dict(parser_frames())["ipv4-udp"]

    def mk_tcp(opts=b""):
        doff = (20 + len(opts)) // 4
        tcp = bytearray(struct.pack(">HHIIBBHHH", 1234, 5678, 1, 2, doff << 4, 0x10, 1024, 0, 0) + opts)
        ps = bytes((10, 0, 0, 1, 10, 0, 0, 2, 0, 6)) + len(tcp).to_bytes(2, "big")
        tcp[16:18] = (~_ones_sum(ps + bytes(tcp)) & 0xFFFF).to_bytes(2, "big")
        ip = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(tcp), 1, 0, 64, 6, 0,
                                   bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
        ip[10:12] = _ip4_csum(ip).to_bytes(2, "big")
        f = eth + b"\x08\x00" + bytes(ip) + bytes(tcp)
        return f + bytes(max(0, 60 - len(f)))

    f_tcp_plain = mk_tcp(b"")
    f_tcp_opts = mk_tcp(b"\x02\x04\x05\xb4")
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("komv_or_nopnum", f_udp,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0x00000006, fqb=0x2000, hc=0x000000FF,
             ppc=0x10000055, om=0x80000025, vsp=0x00000003)),
        ("komv_replace", f_udp,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0x00000006, fqb=0x2000, hc=0x000000FF,
             ppc=0x00000033, om=0xC0000041, vsp=0x00000005)),
        ("gec_tcp_plain", f_tcp_plain,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, dv0=0xAABBCCDD, fqb=0x3000, hc=0x000000FF,
             gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x0E << 8) | 0,
             gec1=(1 << 31) | (2 << 29) | (3 << 24) | (0xFF << 16) | (0x2E << 8) | 20)),
        ("gec_tcp_opts", f_tcp_opts,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, dv0=0xAABBCCDD, fqb=0x3000, hc=0x000000FF,
             gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x0E << 8) | 0,
             gec1=(1 << 31) | (2 << 29) | (3 << 24) | (0xFF << 16) | (0x2E << 8) | 20)),
        ("gec_udp", f_udp,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, fqb=0x4000, hc=0x000000FF,
             gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x1E << 8) | 0)),
    ]
    out = {}
    for label, frame, kg_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P21_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480100, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_komv_nopnum_gec_l4[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_komv_nopnum_gec_l4[{label}] read")
        out[label] = [hex(w) for w in (vals.value or [])]
    runner.check("keygen_komv_nopnum_gec_l4: KOMV bit30=0/1, NO_PNUM_GEN, GEC 0x0E/0x1E/0x2E",
                 out["komv_or_nopnum"][1] == "0x25000000" and out["komv_replace"][1] == "0x41330000"
                 and out["gec_udp"][0] == "0x40d6", str(out))
    return out


def policer_2698_pre_y_and_prof_cnts(board, lib):
    """RFC-2698 pre=YELLOW stay/red and per-profile counters (GPC..RRPC_E) after 3-pkt G->Y->R in 2698 & 4115."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("r2698_pre_y_stay", 1, [
            _pl_profile(0, mode=0xC4000000, gnia=0x804C8001, ynia=0x804C8001, rnia=0x804C8001),
            _pl_profile(1, mode=0x90800000, cbs=4, pbs=4, cts=0x80000000, pts=0x80000000,
                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ], 1),
        ("r2698_pre_y_red", 1, [
            _pl_profile(0, mode=0xC4000000, gnia=0x804C8001, ynia=0x804C8001, rnia=0x804C8001),
            _pl_profile(1, mode=0x90800000, cbs=4, pbs=4, cts=0x80000000, pts=0x00000000,
                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ], 1),
        ("r2698_3pkt_gyr", 3, [
            _pl_profile(0, mode=0xD0800000, cbs=1, pbs=2, cts=0x80000000, pts=0x80000000,
                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ], 0),
        ("r4115_3pkt_gyr", 3, [
            _pl_profile(0, mode=0xE0800000, cbs=1, pbs=1, cts=0x80000000, pts=0x80000000,
                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003),
        ], 0),
    ]
    out = {}
    for label, npkts, profs, read_pnum in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PL_EDGE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(PL + 0x000), 0xC0000000, be=True)
        for off in (0x20, 0x24, 0x28, 0x2C, 0x30, 0x34):
            s.w32(fman.fm(PL + off), 0, be=True)
        for pw in profs:
            for off, val in pw:
                s.w32(fman.fm(PL + off), val, be=True)
                if off == 0x08C:
                    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x004C8000, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_2698_pre_y_and_prof_cnts[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)] * npkts, listen_ms=250, gap_ms=25)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        tag = s.r32(fman.fm(DATA + 0x100), be=True)
        fd_st = s.r32(fman.fm(DATA + 0x104), be=True)
        s.w32(fman.fm(PL + 0x08C), (1 << 31) | (1 << 30) | (read_pnum << 16), be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        cts = s.r32(fman.fm(PL + 0x0B4), be=True)
        pts = s.r32(fman.fm(PL + 0x0B8), be=True)
        cnts = s.rblock(fman.fm(PL + 0x0BC), 5, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_2698_pre_y_and_prof_cnts[{label}] read")
        out[label] = {
            "tag": tag.value,
            "fd_status": hex(fd_st.value or 0),
            "cts": hex(cts.value or 0),
            "pts": hex(pts.value or 0),
            "cnts": list(cnts.value or []),
        }
    runner.check("policer_2698_pre_y_and_prof_cnts: RFC-2698 pre=Y and G->Y->R profile counters",
                 out["r2698_pre_y_stay"]["cnts"] == [0, 1, 0, 0, 0]
                 and out["r2698_pre_y_red"]["cnts"] == [0, 0, 1, 0, 1]
                 and out["r2698_3pkt_gyr"]["cnts"] == [1, 1, 1, 1, 1]
                 and out["r4115_3pkt_gyr"]["cnts"] == [1, 1, 1, 1, 1], str(out))
    return out


def _pack_preds_p22(reg_out):
    lines = [f"    li16 r{reg_out}, 0"]
    for p in range(6):
        lines.append(f"    li16 r15, {1 << p}")
        lines.append(f"    or32 r{reg_out}, r{reg_out}, r15 {{select=p{p}}}")
    return "\n".join(lines) + "\n"


CORE_P22_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(3, 0x80000000)}{_const(4, 0x7FFFFFFF)}    sub32 r3, r4 {{discard, publish, raw10_6=0}}
{_pack_preds_p22(5)}    memw.write.s0 0x5, r23, 0x200
{_const(3, 0xFFFFFFFF)}{_const(4, 0x00000000)}    sub32 r3, r4 {{discard, publish, raw10_6=0}}
{_pack_preds_p22(5)}    memw.write.s0 0x5, r23, 0x204
    li16 r3, 5
    li16 r4, 5
    sub32 r3, r4 {{discard, publish, raw10_6=0}}
{_pack_preds_p22(5)}    memw.write.s0 0x5, r23, 0x208
    li16 r6, 0x280
    add32 r6, r23, r6
    ld.sm.readz r7, r6, 0x0
{_pack_preds_p22(8)}    memw.write.s0 0x7, r23, 0x20c
    memw.write.s0 0x8, r23, 0x210
{_const(9, 0x12345678)}    st.sm.low24 r9, r6, 0x4
    memw.read.s0 0xa, r23, 0x284
    memw.write.s0 0xa, r23, 0x214
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p22c_end:
    park.cont p22c_end
"""


def core_cmp32_preds_and_sm24(board, lib):
    """cmp32 predicate bank (p0..p5) on signed/unsigned/equal edges, ld.sm.readz, st.sm.low24?."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P22_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.w32(fman.fm(DATA + 0x280), 0x00000000, be=True)
    s.w32(fman.fm(DATA + 0x284), 0xAA000000, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    keys = ["cmp_min_max", "cmp_ff_0", "cmp_eq", "ldsm_val", "ldsm_preds", "stsm24_res"]
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_cmp32_preds_and_sm24")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_cmp32_preds_and_sm24: cmp32 p0..p5, ld.sm.readz, st.sm.low24?",
                 out["cmp_min_max"] == "0x10" and out["cmp_ff_0"] == "0xc"
                 and out["cmp_eq"] == "0x3a" and out["stsm24_res"] == "0xaa345678", str(out))
    return out


def parser_sp_ocadd64_v6_atomic_8023(board, lib):
    """Soft Parser 0x0006 4-lane ones-complement add, IPv6 Hop+AtomicFrag+UDP, IPv4 tot19 odd TCP pad, Eth 0x0600."""
    from fman_emu.parser import IPV4_HXS, PAD_REMOVAL, SSA_EN, TCP_HXS, UDP_HXS
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")
    f_udp = dict(parser_frames())["ipv4-udp"]

    udp_v6 = bytearray(struct.pack(">HHHH", 1000, 2000, 12, 0) + b"ATOM")
    ps_6 = src6 + dst6 + len(udp_v6).to_bytes(4, "big") + bytes((0, 0, 0, 17))
    udp_v6[6:8] = (~_ones_sum(ps_6 + bytes(udp_v6)) & 0xFFFF).to_bytes(2, "big")
    pay6 = bytes((44, 0, 1, 4, 0, 0, 0, 0)) + struct.pack(">BBHI", 17, 0, 0x0000, 0x12345678) + bytes(udp_v6)
    f_v6_atom = eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(pay6), 0, 64) + src6 + dst6 + pay6

    tcp_ok = bytearray(struct.pack(">HHIIBBHHH", 1000, 2000, 1, 2, 0x50, 0x10, 1024, 0, 0))
    ps_t = bytes((10, 0, 0, 1, 10, 0, 0, 2, 0, 6)) + len(tcp_ok).to_bytes(2, "big")
    tcp_ok[16:18] = (~_ones_sum(ps_t + bytes(tcp_ok)) & 0xFFFF).to_bytes(2, "big")
    ip19 = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 19, 1, 0, 64, 6, 0,
                                 bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip19[10:12] = _ip4_csum(ip19).to_bytes(2, "big")
    f_v4_19 = eth + b"\x08\x00" + bytes(ip19) + bytes(tcp_ok) + b"\xAA" * 6
    f_eth_0600 = eth + b"\x06\x00" + bytes(46)

    base = 0x80000 + RX_PARSE * 0x1000
    out = {}
    frames = [("v6_hop_atomic_udp", f_v6_atom), ("v4_tot19_tcp_pad", f_v4_19), ("eth_0600", f_eth_0600)]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * TCP_HXS] = PAD_REMOVAL
    cfg[2 * UDP_HXS] = PAD_REMOVAL
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_sp_ocadd64_v6_atomic_8023 hard rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=300, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_sp_ocadd64_v6_atomic_8023 hard read")
    out["hard"] = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out["hard"][name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}

    seq = 0x20
    st8_0 = 0x2800 | (7 << 8) | (0x4F << 1) | 0
    hw = [
        0x0200 | (63 << 1) | 0, 0x0001, 0xEEFF, 0xCCDD, 0xAABB,
        0x0200 | (63 << 1) | 1, 0x4444, 0x3333, 0x2222, 0x1111,
        0x0006,
        st8_0,
        0x1800 | 0x3FE,
    ]
    buf = bytearray(0x200)
    for k, w in enumerate(hw):
        buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
    sp32 = [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(SP_P12_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    s.wblock(fman.fm(0xC7000), sp32, be=True)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * IPV4_HXS] = SSA_EN | seq
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_sp_ocadd64_v6_atomic_8023 sp rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_udp)], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    vals = s.rblock(fman.fm(DATA + 0x200), 3, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_sp_ocadd64_v6_atomic_8023 sp read")
    out["sp_ocadd64"] = [hex(w) for w in (vals.value or [])]
    runner.check("parser_sp_ocadd64_v6_atomic_8023: SP 4-lane 0x0006, IPv6 atomic frag, IPv4 tot19, Eth 0x0600",
                 out["hard"]["v6_hop_atomic_udp"]["pr"][1] == "0x41104900"
                 and out["hard"]["v4_tot19_tcp_pad"]["pr"][2] == "0x7d0ebf8"
                 and out["sp_ocadd64"][0] == "0xaabbccdd" and out["sp_ocadd64"][1] == "0xeeffaaab", str(out))
    return out


def keygen_cplan_indirect_and_fdor_ht0(board, lib):
    """KeyGen Classification Plan indirect scheme selection and FMKG_FDOR=4 with GEC HT=0x40 vs HT=0x03."""
    from fman_emu.parser import ETH_HXS
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("cplan_sel_sch1", 1 << 24, 0, 0x00480000,
         _kg_partition(0xC0000000, 0x00000000)
         + _kg_plans(0, [0xFFFFFFFF, 0x40000000, 0xFFFFFFFF, 0xFFFFFFFF,
                         0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF])
         + _kg_scheme(0, mode=0x80000001, ekfc=0x00000006, fqb=0x2000, hc=0x000000FF)
         + _kg_scheme(1, mode=0x80000001, ekfc=0x00000006, fqb=0x5000, hc=0x000000FF)),
        ("fdor4_ht40", 0, 4, 0x00480100,
         _kg_partition(0x80000000)
         + _kg_scheme(0, mode=0x80000001, ekfc=0, fqb=0x3000, hc=0x000000FF,
                      gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x40 << 8) | 0)),
        ("fdor4_ht03", 0, 4, 0x00480100,
         _kg_partition(0x80000000)
         + _kg_scheme(0, mode=0x80000001, ekfc=0, fqb=0x3000, hc=0x000000FF,
                      gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x03 << 8) | 0)),
    ]
    out = {}
    for label, eth_ssa, fdor, nia, kg_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P12_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
        s.w32(fman.fm(KG + 0x040), fdor, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        cfg[2 * ETH_HXS] = eth_ssa
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), nia, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_cplan_indirect_and_fdor_ht0[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_cplan_indirect_and_fdor_ht0[{label}] read")
        out[label] = [hex(w) for w in (vals.value or [])]
    runner.check("keygen_cplan_indirect_and_fdor_ht0: CPG indirect selection and FDOR=4 HT=0x40/0x03",
                 out["cplan_sel_sch1"][0] == "0x20d6" and out["fdor4_ht40"][0] == "0x3093"
                 and out["fdor4_ht03"][0] == "0x3093", str(out))
    return out


def policer_zero_buckets_and_ifr_ier(board, lib):
    """Policer CBS=0/PBS=0 zero buckets in RFC-2698 & RFC-4115 and FMPL_IFR/IER/EIER."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}

    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    s.w32(fman.fm(PL + 0x00C), 0xFFFFFFFF, be=True)
    ier_rd = s.r32(fman.fm(PL + 0x00C), be=True)
    s.w32(fman.fm(PL + 0x018), 0xFFFFFFFF, be=True)
    eier_rd = s.r32(fman.fm(PL + 0x018), be=True)
    s.w32(fman.fm(PL + 0x010), 0xFFFFFFFF, be=True)
    evr_ifr = s.r32(fman.fm(PL + 0x008), be=True)
    ifr_rd = s.r32(fman.fm(PL + 0x010), be=True)
    s.w32(fman.fm(PL + 0x008), 0xC0000000, be=True)
    evr_clr = s.r32(fman.fm(PL + 0x008), be=True)
    h = board.run(s)
    runner.expect_ok(h, "policer_zero_buckets_and_ifr_ier regs")
    out["regs"] = {
        "ier": hex(ier_rd.value or 0),
        "eier": hex(eier_rd.value or 0),
        "evr_ifr": hex(evr_ifr.value or 0),
        "ifr_rd": hex(ifr_rd.value or 0),
        "evr_clr": hex(evr_clr.value or 0),
    }

    cases = [
        ("r2698_cbs0_pbs4", _pl_profile(0, mode=0xD0800000, cbs=0, pbs=4, cts=0, pts=0x80000000,
                                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003)),
        ("r2698_cbs4_pbs0", _pl_profile(0, mode=0xD0800000, cbs=4, pbs=0, cts=0x80000000, pts=0,
                                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003)),
        ("r4115_cbs0_ebs4", _pl_profile(0, mode=0xE0800000, cbs=0, pbs=4, cts=0, pts=0x80000000,
                                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003)),
        ("r4115_cbs4_ebs0", _pl_profile(0, mode=0xE0800000, cbs=4, pbs=0, cts=0x80000000, pts=0,
                                        gnia=0x80000001, ynia=0x80000002, rnia=0x80000003)),
    ]
    for label, pw in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PL_EDGE_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(PL + 0x000), 0xC0000000, be=True)
        for off, val in pw:
            s.w32(fman.fm(PL + off), val, be=True)
            if off == 0x08C:
                s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x004C8000, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_zero_buckets_and_ifr_ier[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        tag = s.r32(fman.fm(DATA + 0x100), be=True)
        fd_st = s.r32(fman.fm(DATA + 0x104), be=True)
        s.w32(fman.fm(PL + 0x08C), (1 << 31) | (1 << 30), be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        cts = s.r32(fman.fm(PL + 0x0B4), be=True)
        pts = s.r32(fman.fm(PL + 0x0B8), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_zero_buckets_and_ifr_ier[{label}] read")
        out[label] = {
            "tag": tag.value,
            "fd_status": hex(fd_st.value or 0),
            "cts": hex(cts.value or 0),
            "pts": hex(pts.value or 0),
        }
    runner.check("policer_zero_buckets_and_ifr_ier: IER/EIER/IFR and zero CBS/PBS buckets",
                 out["regs"]["evr_ifr"] == "0xc0000000" and out["regs"]["ifr_rd"] == "0x0"
                 and out["r2698_cbs0_pbs4"]["tag"] == 2 and out["r2698_cbs4_pbs0"]["tag"] == 3
                 and out["r4115_cbs0_ebs4"]["tag"] == 2 and out["r4115_cbs4_ebs0"]["tag"] == 1, str(out))
    return out


CORE_P23_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 0
{_const(2, 0xFFFFFFFF)}{_const(12, 0x00010000)}{_const(17, 0xFFFF0100)}{_const(18, 0x00500000)}    clz32 r11, r12
    memw.write.s0 0xb, r23, 0x200
    clz128 r13, r12 {{raw20_16=0}}
    memw.write.s0 0xd, r23, 0x204
    clz32 r14, r1
    memw.write.s0 0xe, r23, 0x208
    clznot128 r15, r2 {{raw20_16=0}}
    memw.write.s0 0xf, r23, 0x20c
    clz128.low16 r16, r17 {{raw20_16=0}}
    memw.write.s0 0x10, r23, 0x210
    clzclear32 r18, r19 {{raw20_16=0}}
    memw.write.s0 0x12, r23, 0x214
{_const(5, 0xAABBCCDD)}{_const(6, 0x12345678)}    bfins32 r5, r6, 4, 8, 4
    memw.write.s0 0x5, r23, 0x218
{_const(5, 0xAABBCCDD)}    bfins32 r5, r6, 20, 28, 28
    memw.write.s0 0x5, r23, 0x21c
{_const(5, 0xAABBCCDD)}    bfins32 r5, 0x15, 8, 12, 8
    memw.write.s0 0x5, r23, 0x220
{_const(5, 0xAABBCCDD)}    bfins32 r5, 0x0F, 30, 3, 29
    memw.write.s0 0x5, r23, 0x224
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p23c_end:
    park.cont p23c_end
"""


def core_bfins32_and_clz_variants(board, lib):
    """clz32/clz4/clznot4/clz4.low16/clzclear32 and bfins32 (register & immediate, normal & wraparound)."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P23_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    keys = ["clz32_16", "clz4_16", "clz32_0", "clznot4_ff", "clz4_lo16", "clzclr",
            "bfins_r1", "bfins_r2", "bfins_i1", "bfins_i2"]
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_bfins32_and_clz_variants")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_bfins32_and_clz_variants: clz variants and bfins32 reg/imm",
                 out["clz32_16"] == "0xf" and out["clzclr"] == "0x100000"
                 and out["bfins_r1"] == "0xaa45678d" and out["bfins_r2"] == "0x6abbccd5"
                 and out["bfins_i1"] == "0xaab015dd" and out["bfins_i2"] == "0xc0000003", str(out))
    return out


HW_P23_BUF_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_buf {{encoding=b7}}
{BOOT}
rx_buf:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(12, 0x90380)}{_const(13, 0x90388)}{_const(14, 0x9038c)}    unit12.load32 r12, r12
    unit12.result r4
    memw.write.s0 0x4, r23, 0x200
    unit12.load32 r12, r12
    unit12.result r5
    memw.write.s0 0x5, r23, 0x204
    lsl32 r6, r4, 8
    lsr32 r7, r5, 8
    or32 r8, r6, r7
    unit12.store32 r8, r13
    lsl32 r9, r4, 8
    unit12.store32 r9, r14
    unit12.load32 r14, r14
    unit12.result r10
    memw.write.s0 0xa, r23, 0x208
    lsr32 r7, r4, 8
    or32 r8, r6, r7
    unit12.store32 r8, r13
    unit12.store32 r9, r14
    unit12.load32 r14, r14
    unit12.result r11
    memw.write.s0 0xb, r23, 0x20c
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def hw_bmi_internal_buf_chain(board, lib):
    """BMI internal buffer alloc (0x380), link A->B (0x388), cursor/next-buf read (0x38C), unlink A->A."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(HW_P23_BUF_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "hw_bmi_internal_buf_chain rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_udp)], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    r = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "hw_bmi_internal_buf_chain read")
    a, b, linked, unlinked = r.value or [0, 0, 0, 0]
    out = {
        "valid": (a < 0x80000000 and b < 0x80000000),
        "aligned": ((a & 0xFF) == 0 and (b & 0xFF) == 0),
        "distinct": (a != b),
        "link_ok": (linked == (((a >> 8) << 16) | (b >> 8))),
        "unlink_ok": (unlinked == (((a >> 8) << 16) | (a >> 8))),
    }
    runner.check("hw_bmi_internal_buf_chain: alloc, link A->B, cursor read, unlink A->A",
                 all(out.values()), str(out))
    return out


def keygen_ht7x_unval_and_sym_mac(board, lib):
    """KeyGen GEC HT=0x7B (unvalidated IP1) vs 0x0B on bad IPv4 csum, and symmetric MAC hash."""
    runner, fman = lib.runner, lib.fman
    eth_fwd = bytes.fromhex("024d540002f0024d540002f1")
    eth_rev = bytes.fromhex("024d540002f1024d540002f0")
    f_udp = dict(parser_frames())["ipv4-udp"]
    f_rev_mac = eth_rev + f_udp[12:]

    udp_ok = struct.pack(">HHHH", 1000, 2000, 12, 0x1234) + b"ABCD"
    ip_badc = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 32, 1, 0, 64, 17, 0,
                                    bytes((10, 1, 2, 3)), bytes((10, 4, 5, 6))))
    ip_badc[10:12] = ((_ip4_csum(ip_badc) ^ 1) & 0xFFFF).to_bytes(2, "big")
    f_badc = eth_fwd + b"\x08\x00" + bytes(ip_badc) + udp_ok
    f_badc += bytes(max(0, 60 - len(f_badc)))

    base = 0x80000 + RX_PARSE * 0x1000
    sch_sym_mac = _kg_partition(0x80000000) + _kg_scheme(
        0, mode=0x80000001, ekfc=0x64000000, fqb=0x2000, hc=0x400000FF)
    cases = [
        ("gec_0b_bad_ip", f_badc,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, dv0=0xDEADBEEF, fqb=0x3000, hc=0x000000FF,
             gec0=(1 << 31) | (2 << 29) | (3 << 24) | (0xFF << 16) | (0x0B << 8) | 12)),
        ("gec_7b_bad_ip", f_badc,
         _kg_partition(0x80000000) + _kg_scheme(
             0, mode=0x80000001, ekfc=0, dv0=0xDEADBEEF, fqb=0x3000, hc=0x000000FF,
             gec0=(1 << 31) | (2 << 29) | (3 << 24) | (0xFF << 16) | (0x7B << 8) | 12)),
        ("sym_mac_fwd", f_udp, sch_sym_mac),
        ("sym_mac_rev", f_rev_mac, sch_sym_mac),
    ]
    out = {}
    for label, frame, kg_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P12_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480100, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_ht7x_unval_and_sym_mac[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        vals = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_ht7x_unval_and_sym_mac[{label}] read")
        out[label] = [hex(w) for w in (vals.value or [])]
    runner.check("keygen_ht7x_unval_and_sym_mac: GEC 0x7B vs 0x0B on bad IP, symmetric MAC",
                 out["gec_0b_bad_ip"][0] == "0x301b" and out["gec_7b_bad_ip"][0] == "0x3009"
                 and out["sym_mac_fwd"] == out["sym_mac_rev"], str(out))
    return out


def parser_sp_pr_to_keygen_and_clear_hb(board, lib):
    """Soft Parser modifies RA[0x17] (CPLAN) & RA[0x0C..0x0F], uses 0x0004/0x0005/0x0002, hands off to KeyGen."""
    from fman_emu.parser import IPV4_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    seq = 0x20
    hw = [
        0x060C,
        0x0002,
        0x8000 | (31 << 7) | (31 << 1) | 0,
        0x0005,
        0x2800 | (3 << 8) | (0x0F << 1) | 0,
        0x0800 | (0 << 7) | 0x17, 0x0002,
        0x0004,
        0x1800 | 0x3FE,
    ]
    buf = bytearray(0x200)
    for k, w in enumerate(hw):
        buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
    sp32 = [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]

    kg_writes = (
        _kg_partition(0xC0000000, 0x00000000)
        + _kg_plans(0, [0xFFFFFFFF, 0xFFFFFFFF, 0x40000000, 0xFFFFFFFF,
                        0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF])
        + _kg_scheme(0, mode=0x80000001, ekfc=0x00000006, fqb=0x2000, hc=0x000000FF)
        + _kg_scheme(1, mode=0x80000001, ekfc=0, fqb=0x5000, hc=0x000000FF,
                     gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x20 << 8) | 0x0C)
    )
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(KG_P12_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    s.wblock(fman.fm(0xC7000), sp32, be=True)
    s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
    for off, val in kg_writes:
        s.w32(fman.fm(KG + off), val, be=True)
        if off == 0x1FC:
            s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    cfg = [0] * 32
    cfg[2 * IPV4_HXS] = SSA_EN | seq
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    s.w32(fman.fm(base + 0x000), 0, be=True)
    s.w32(fman.fm(base + 0x028), 0x00480000, be=True)
    s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
    h = board.run(s)
    runner.expect_ok(h, "parser_sp_pr_to_keygen_and_clear_hb rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_udp)], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    vals = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_sp_pr_to_keygen_and_clear_hb read")
    out = [hex(w) for w in (vals.value or [])]
    runner.check("parser_sp_pr_to_keygen_and_clear_hb: SP PR modification -> KeyGen",
                 out[0] == "0x20d6", str(out))
    return out


# ----------------------------------------------------------------------------
# Pass 24 probes (board 2026-12-12): BMan partial acquire & multi-portal,
# Parser Other L3/L4 non-zero running sum, Soft Parser cross-frame WR & 0x0001 & NIA
# ----------------------------------------------------------------------------
def bman_partial_acquire_multiportal(board, lib):
    """BMan multi-portal release/acquire (Portal 0 <-> Portal 2) and partial acquire (all-or-nothing)."""
    runner, fman = lib.runner, lib.fman
    content = fman.BMAN + fman.B_POOL_CONTENT + 4 * BPID
    p2_ce = fman.BP_CE + 0x20000
    p2_ci = fman.BP_CI + 0x20000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.bman_init(s)
    s.w32(p2_ci + fman.P_CFG, 2, be=True)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(p2_ce, p2_ci, BPID, BUFFERS, 0x1000, 2)
    n_pre = s.r32(content, be=True)
    # 4-buffer acquire on Portal 2 when only 2 buffers exist -> all-or-nothing (verb 0x90, pool retains 2)
    s.dc(p2_ce + 0x0140, 64, "ivac")
    s.w32(p2_ce + 0x0000, (0x94 << 24) | (BPID << 16), be=True)
    s.dc(p2_ce + 0x0000, 64, "civac")
    s.delay(0.001)
    s.dc(p2_ce + 0x0140, 64, "ivac")
    rr1_w0 = s.r32(p2_ce + 0x0140, be=True)
    rr1_w1 = s.r32(p2_ce + 0x0144, be=True)
    rr1_w2 = s.r32(p2_ce + 0x0148, be=True)
    rr1_w3 = s.r32(p2_ce + 0x014C, be=True)
    n_mid = s.r32(content, be=True)
    # Refill 2 buffers via Portal 0, acquire 2 via Portal 2 (verb 0x12, RR0) so polarity returns to 0x80/RR1
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, BUFFERS, 0x1000, 2)
    s.dc(p2_ce + 0x0100, 64, "ivac")
    s.w32(p2_ce + 0x0000, (0x12 << 24) | (BPID << 16), be=True)
    s.dc(p2_ce + 0x0000, 64, "civac")
    s.delay(0.001)
    s.dc(p2_ce + 0x0100, 64, "ivac")
    rr0_w0 = s.r32(p2_ce + 0x0100, be=True)
    n_post = s.r32(content, be=True)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h = board.run(s)
    runner.expect_ok(h, "bman_partial_acquire_multiportal")
    out = {
        "n_pre": n_pre.value,
        "rr1_verb": hex((rr1_w0.value or 0) >> 24),
        "rr1_bpid": (rr1_w0.value or 0) >> 16 & 0xFF,
        "rr1_a0": hex((((rr1_w0.value or 0) & 0xFFFF) << 32) | (rr1_w1.value or 0)),
        "rr1_a1": hex((((rr1_w2.value or 0) & 0xFFFF) << 32) | (rr1_w3.value or 0)),
        "n_mid": n_mid.value,
        "rr0_verb": hex((rr0_w0.value or 0) >> 24),
        "n_post": n_post.value,
    }
    runner.check("bman_partial_acquire_multiportal: all-or-nothing acquire & multi-portal",
                 out["n_pre"] == 2 and out["rr1_verb"] == "0x90" and out["n_mid"] == 2
                 and out["rr0_verb"] == "0x12" and out["n_post"] == 0, str(out))
    return out


def parser_other_l3_l4_nonzero_rsum(board, lib):
    """Hard Parser Other L3 (0x0600) and Other L4 (IPv4/IPv6 proto 253) running sum with non-zero payload."""
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")
    pay = bytes(range(1, 27))
    f_l3 = eth + b"\x06\x00" + bytes(range(1, 47))
    ip4 = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(pay), 1, 0, 64, 253, 0,
                                bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip4[10:12] = _ip4_csum(ip4).to_bytes(2, "big")
    f_v4_l4 = eth + b"\x08\x00" + bytes(ip4) + pay
    f_v6_l4 = eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(pay), 253, 64) + src6 + dst6 + pay
    frames = [("other_l3_0600", f_l3), ("v4_other_l4_253", f_v4_l4), ("v6_other_l4_253", f_v6_l4)]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_other_l3_l4_nonzero_rsum rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=300, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_other_l3_l4_nonzero_rsum read")
    out = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out[name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
    runner.check("parser_other_l3_l4_nonzero_rsum: 3 frames parsed", out["count"] == 3, str(out))
    return out


SP_P24_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
    xfer14 act2 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x2, r23, 0x100
    lsl32 r3, r2, 4
    add32 r3, r23, r3
    li16 r1, 1
    memw.write.s0 0x1, r3, 0x200
    memw.read.s0 0x4, r26, 0x18
    memw.write.s0 0x4, r3, 0x204
    memw.read.s0 0x4, r26, 0x1c
    memw.write.s0 0x4, r3, 0x208
    addi16 r2, 1
    memw.write.s0 0x2, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
act2:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x2, r23, 0x100
    lsl32 r3, r2, 4
    add32 r3, r23, r3
    li16 r1, 2
    memw.write.s0 0x1, r3, 0x200
    memw.read.s0 0x4, r26, 0x18
    memw.write.s0 0x4, r3, 0x204
    memw.read.s0 0x4, r26, 0x1c
    memw.write.s0 0x4, r3, 0x208
    addi16 r2, 1
    memw.write.s0 0x2, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def soft_parser_cross_frame_wr_0001_nia(board, lib):
    """Soft Parser cross-frame WR0/WR1 reset, 0x0001 (walk.done), and RA[0x5D..0x5F] NIA rewrite."""
    from fman_emu.parser import IPV4_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    seq = 0x20
    sp_cross = [
        0x2800 | (3 << 8) | (0x4B << 1) | 0,
        0x2800 | (3 << 8) | (0x4F << 1) | 1,
        0x0200 | (31 << 1) | 0, 0x5678, 0x1234,
        0x0200 | (31 << 1) | 1, 0xDEF0, 0x9ABC,
        0x0001,
        0x1800 | 0x3FE,
    ]
    sp_nia_end = [
        0x0800 | (2 << 7) | 0x5F, 0x0002, 0x0000,
        0x1800 | 0x3FF,
    ]
    sp_nia_ret = [
        0x0800 | (2 << 7) | 0x5F, 0x0002, 0x0000,
        0x1800 | 0x3FE,
    ]
    out = {}
    for label, hw, nframes in [("cross_wr", sp_cross, 2), ("nia_end", sp_nia_end, 1), ("nia_ret", sp_nia_ret, 1)]:
        buf = bytearray(0x200)
        for k, w in enumerate(hw):
            buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
        sp32 = [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(SP_P24_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.wblock(fman.fm(0xC7000), sp32, be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        cfg[2 * IPV4_HXS] = SSA_EN | seq
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        h = board.run(s)
        runner.expect_ok(h, f"soft_parser_cross_frame_wr_0001_nia[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)] * nframes, listen_ms=250, gap_ms=30)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        cnt = s.r32(fman.fm(DATA + 0x100), be=True)
        recs = [s.rblock(fman.fm(DATA + 0x200 + 0x10 * i), 3, be=True) for i in range(nframes)]
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"soft_parser_cross_frame_wr_0001_nia[{label}] read")
        out[label] = {"count": cnt.value, "recs": [[hex(w) for w in (r.value or [])] for r in recs]}
    runner.check("soft_parser_cross_frame_wr_0001_nia: WR reset & NIA rewrite",
                 out["cross_wr"]["count"] == 2 and out["nia_end"]["recs"][0][0] == "0x2"
                 and out["nia_ret"]["recs"][0][0] == "0x2", str(out))
    return out


# ----------------------------------------------------------------------------
# Pass 25 probes (board 2026-12-12): Core ISA remaining corners
# (2e5f before set_adbase & companion timing & 19-bit mask, framewin.fb on
# ordinary reg, sticky overflow p9, dma.status overlap, 2-ctrl semaphore
# contention, dma.write without wait.cont before task.redispatch)
# ----------------------------------------------------------------------------
def _cap_p8_p9(off, tag):
    return (
        f"    li16 r20, 0\n"
        f"    brbitset14 r31, 23, {tag}_p8\n"
        f"    xfer14 {tag}_n8 {{encoding=b7}}\n"
        f"{tag}_p8:\n"
        f"    ori16 r20, 1\n"
        f"{tag}_n8:\n"
        f"    brbitset14 r31, 22, {tag}_p9\n"
        f"    xfer14 {tag}_n9 {{encoding=b7}}\n"
        f"{tag}_p9:\n"
        f"    ori16 r20, 2\n"
        f"{tag}_n9:\n"
        f"    memw.write.s0 0x14, r23, {off:#x}\n"
    )


CORE_P25_1_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(0, 0xCAFEBABE)}    xfer14.2e5f.comp after_pre
    nop
after_pre:
    memw.write.s0 0x0, r23, 0x200
{_const(4, 0x00123400)}    match.set_adbase r4, r4
{_const(0, 0xDEADBEEF)}    xfer14.2e5f.comp after_post
    memw.write.s0 0x0, r23, 0x204
after_post:
    memw.write.s0 0x0, r23, 0x208
{_const(4, 0xFFFFFFFF)}    match.set_adbase r4, r4
    xfer14.2e5f.comp after_mask
    nop
after_mask:
    memw.write.s0 0x0, r23, 0x230
{_const(5, 0x11223344)}{_const(6, 0xAABBCCDD)}    .word 0xfb053000
    memw.write.s0 0x6, r23, 0x20c
    .word 0xfb053200
    memw.write.s0 0x6, r23, 0x210
    .word 0xfb053400
    memw.write.s0 0x6, r23, 0x214
    .word 0xfb053600
    memw.write.s0 0x6, r23, 0x218
{_cap_p8_p9(0x21c, "init")}{_const(1, 0x7FFFFFFF)}    li16 r2, 1
    add32 r3, r1, r2 {{publish}}
{_cap_p8_p9(0x220, "ovf")}    li16 r1, 1
    add32 r3, r1, r2 {{publish}}
{_cap_p8_p9(0x224, "noovf")}    and32 r3, r1, r2 {{publish}}
{_cap_p8_p9(0x228, "logic")}    wait.cont after_wc
    nop
after_wc:
    lihi16 r23, 0x{DATA >> 16:x}
{_cap_p8_p9(0x22c, "wc")}    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p25_1_done:
    park.cont p25_1_done
"""


def core_2e5f_framewin_sticky_p9(board, lib):
    """2e5f before set_adbase, companion timing, 19-bit adbase mask, framewin.fb on ordinary reg, sticky p9."""
    runner, fman = lib.runner, lib.fman
    keys = [
        "r0_2e5f_pre", "r0_2e5f_comp", "r0_2e5f_tgt",
        "fb_sel0", "fb_sel1", "fb_sel2", "fb_sel3",
        "p89_init", "p89_ovf", "p89_noovf", "p89_logic", "p89_wc",
        "r0_2e5f_mask",
    ]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P25_1_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x200), len(keys), be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_2e5f_framewin_sticky_p9")
    out = dict(zip(keys, [hex(w) for w in (r.value or [])]))
    runner.check("core_2e5f_framewin_sticky_p9: 2e5f, framewin.fb, sticky p9",
                 out["r0_2e5f_pre"] == "0x0" and out["r0_2e5f_comp"] == "0x23400"
                 and out["r0_2e5f_mask"] == "0x7ffff" and out["fb_sel0"] == "0xaabbcc44"
                 and out["p89_logic"] == "0x2" and out["p89_wc"] == "0x0", str(out))
    return out


DDR_P25 = 0x82400000

CORE_P25_2_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act_c1 {{encoding=b7}}
    xfer14 act_c2 {{encoding=b7}}
    xfer14 act_done {{encoding=b7}}
{BOOT}
act_c1:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r10, 0
    dma.count 0x10
{_const(11, DDR_P25)}    dma.status r10, r23, 0x200
    wait.cont d_a
    nop
d_a:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r10, 0
{_const(11, DDR_P25 + 0x08)}    dma.status r10, r23, 0x204
    wait.cont d_b
    nop
d_b:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r10, 0
{_const(11, DDR_P25 + 0x10)}    dma.status r10, r23, 0x208
    wait.cont d_c
    nop
d_c:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r10, 0
{_const(11, DDR_P25 + 0x40)}    dma.status r10, r23, 0x20c
    wait.cont d_d
    nop
d_d:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r10, 0
    dma.count 0x20
{_const(11, DDR_P25 + 0x38)}    dma.status r10, r23, 0x210
    wait.cont d_e
    nop
d_e:
    lihi16 r23, 0x{DATA >> 16:x}
    ld.sm 0x2, 0x1, r23, 0x300
    retry.sm d_e
    li16 r2, 1
    memw.write.s0 0x2, r23, 0x340
    li16 r4, 400
c1_spin:
    subi16 r4, 1 {{publish}}
    brbitclr14 r31, 30, c1_spin
c1_done:
{_const(5, 0xAAAA5555)}    st.sm 0x2, 0x5, r23, 0x304
    memw.write.s0 0x1, r23, 0x344
    li16 r2, 1
    memw.write.s0 0x2, r23, 0x348
c1_park:
    park.cont c1_park

act_c2:
    lihi16 r23, 0x{DATA >> 16:x}
c2_wait:
    memw.read.s0 0x2, r23, 0x340
    subi16 r2, 1 {{publish}}
    brbitset14 r31, 30, c2_go
    xfer14 c2_wait {{encoding=b7}}
c2_go:
    ld.sm 0x2, 0x6, r23, 0x304
    retry.sm c2_go
    memw.write.s0 0x6, r23, 0x34c
{_const(7, 0xBBBB6666)}    st.sm 0x2, 0x7, r23, 0x304
{_const(8, 0xCAFE1234)}    memw.write.s0 0x8, r23, 0x380
    li16 r10, 0
    dma.count 0x4
{_const(11, DDR_P25 + 0x200)}{_const(6, DATA + 0x380)}    dma.write r10, r6, configured
    li16 r9, 3
    task.set_end_nia 0x9, r9
    task.redispatch

act_done:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
c2_park:
    park.cont c2_park
"""


def core_dma_overlap_sm2ctrl_redispatch(board, lib):
    """dma.status overlapping ranges, two-controller semaphore contention, and dma.write across task.redispatch."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s, port_buffers=((0x02, 0x00000100, 0x2F), (0x03, 0x00000100, 0x2F)))
    fman.iram_load(s, words_of(CORE_P25_2_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.w32(fman.fm(DATA + 0x300), 0x11111111, be=True)
    s.w32(fman.fm(DATA + 0x304), 0x22222222, be=True)
    s.w32(fman.fm(DATA + 0x340), 0, be=True)
    s.w32(fman.fm(DATA + 0x348), 0, be=True)
    s.fill(DDR_P25, 0x5A, 0x240)
    s.dc(DDR_P25, 0x240, "civac")
    fman.start_offline(s, pid=0x02, ofdne=1, ofne=1, ofene=1)
    fman.start_offline(s, pid=0x03, ofdne=2, ofne=2, ofene=2)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.5, be=True, fatal=True)
    s.poll32(fman.fm(DATA + 0x348), 0xFFFFFFFF, 1, timeout_s=0.5, be=True, fatal=True)
    s.delay(0.002)
    s.dc(DDR_P25 + 0x200, 64, "ivac")
    dma_st = s.rblock(fman.fm(DATA + 0x200), 5, be=True)
    sm_c1 = s.r32(fman.fm(DATA + 0x344), be=True)
    sm_c2 = s.r32(fman.fm(DATA + 0x34C), be=True)
    sm_fin = s.r32(fman.fm(DATA + 0x304), be=True)
    ddr_w = s.r32(DDR_P25 + 0x200, be=True)
    fman.stop_offline(s, pid=0x02)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_dma_overlap_sm2ctrl_redispatch")
    out = {
        "dma_status": [hex(w) for w in (dma_st.value or [])],
        "sm_c1_got": hex(sm_c1.value or 0),
        "sm_c2_got": hex(sm_c2.value or 0),
        "sm_final": hex(sm_fin.value or 0),
        "ddr_after_redispatch": hex(ddr_w.value or 0),
    }
    runner.check("core_dma_overlap_sm2ctrl_redispatch: overlap, 2-ctrl sm, async dma.write",
                 out["dma_status"] == ["0x20000000", "0x0", "0x20000040", "0x20000080", "0x200000c0"]
                 and out["sm_c2_got"] == "0xaaaa5555" and out["ddr_after_redispatch"] == "0xcafe1234",
                 str(out))
    return out


# ----------------------------------------------------------------------------
# Pass 26 probes (board 2026-12-12): KeyGen direct+CCEN partition check,
# PL=1 NIA low-byte replace, unparsed frame GEC, SYM EKFC+GEC; Policer
# PMRn PBNUM > 0xFF and FPP refill scaling
# ----------------------------------------------------------------------------
KG_P26_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
    xfer14 act2 {{encoding=b7}}
    xfer14 act3 {{encoding=b7}}
{BOOT}
act1:
    li16 r5, 1
    xfer14 rec {{encoding=b7}}
act2:
    li16 r5, 2
    xfer14 rec {{encoding=b7}}
act3:
    li16 r5, 3
rec:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x2, r23, 0x100
    lsl32 r3, r2, 5
    add32 r3, r23, r3
    memw.write.s0 0x5, r3, 0x200
    memw.read.s0 0x4, r26, 0x0c
    memw.write.s0 0x4, r3, 0x204
    memw.read.s0 0x4, r26, 0x10
    memw.write.s0 0x4, r3, 0x208
    memw.read.s0 0x4, r26, 0x14
    memw.write.s0 0x4, r3, 0x20c
    memw.read.s0 0x4, r26, 0x18
    memw.write.s0 0x4, r3, 0x210
    memw.read.s0 0x4, r26, 0x1c
    memw.write.s0 0x4, r3, 0x214
    memw.read.s0 0x4, r26, 0x48
    memw.write.s0 0x4, r3, 0x218
    memw.read.s0 0x4, r26, 0x4c
    memw.write.s0 0x4, r3, 0x21c
    addi16 r2, 1
    memw.write.s0 0x2, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def keygen_ccen_pl_unparsed_symgec(board, lib):
    """KeyGen direct+CCEN partition check, PL=1 NIA low-byte replace, unparsed GEC, and SYM EKFC+GEC."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("ccen_direct_no_part", 0x00480300,
         _kg_partition(0x00000000, 0x00000000) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x85000001, ekfc=0x00000006, fqb=0x1000, hc=0x000000FF, ccbs=0x00000003), None),
        ("ccen_direct_in_part", 0x00480300,
         _kg_partition(0x80000000, 0x00000000) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x85000001, ekfc=0x00000006, fqb=0x1000, hc=0x000000FF, ccbs=0x00000003), None),
        ("direct_no_part", 0x00480100,
         _kg_partition(0x00000000, 0x00000000) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x85000001, ekfc=0x00000006, fqb=0x1000, hc=0x000000FF, ccbs=0x00000003), None),
        ("kg_pl_pmo1_nzlow", 0x00480000,
         _kg_partition(0x80000000, 0x00000000) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0xC04C8005, ekfc=0x00000006, fqb=0x2000, hc=0x000000FF, ppc=0x00000010),
         ("pmo1", None, [(0x10, 0xC0000000, 0x80000002, 0x80000003, 0x80000001),
                         (0x15, 0xC4000000, 0x80000002, 0x80000003, 0x80000001)])),
        ("kg_pl_pmo0", 0x00480000,
         _kg_partition(0x80000000, 0x00000000) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0xC04C0000, ekfc=0x00000006, fqb=0x3000, hc=0x000000FF, ppc=0x00000003),
         ("pmo0", 0x80020020, [(0x23, 0xC0000000, 0x80000002, 0x80000003, 0x80000001)])),
        ("unparsed_gec", 0x00480000,
         _kg_partition(0x80000000, 0x00000000) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0, fqb=0x4000, hc=0x000000FF,
                      gec0=(1 << 31) | (3 << 24) | (0xFF << 16) | (0x10 << 8) | 0x00), None),
        ("sym_ekfc_gec", 0x00480000,
         _kg_partition(0x80000000, 0x00000000) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0x00000006, fqb=0x5000, hc=0x400000FF,
                      gec0=(1 << 31) | (1 << 24) | (0xFF << 16) | (0x10 << 8) | 0x0C), None),
    ]
    out = {}
    for label, rfne, kg_writes, pl_setup in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P26_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000001, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        if pl_setup is not None:
            _, pmr_val, profs = pl_setup
            s.w32(fman.fm(PL + 0x000), 0xE0000001, be=True)
            if pmr_val is not None:
                s.w32(fman.fm(PL + 0x200 + 4 * RX_PARSE), pmr_val, be=True)
            for pnum, mode, gnia, ynia, rnia in profs:
                for off, val in _pl_profile(pnum, mode=mode, gnia=gnia, ynia=ynia, rnia=rnia):
                    s.w32(fman.fm(PL + off), val, be=True)
                    if off == 0x08C:
                        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + (0x020 if label == "unparsed_gec" else 0x028)), rfne, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_ccen_pl_unparsed_symgec[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        cnt = s.r32(fman.fm(DATA + 0x100), be=True)
        rec = s.rblock(fman.fm(DATA + 0x200), 8, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_ccen_pl_unparsed_symgec[{label}] read")
        v = rec.value or [0] * 8
        ks = v[5] >> 24
        out[label] = {
            "count": cnt.value, "tag": v[0], "fd_st": hex(v[1]),
            "ic10": hex(v[2]), "ic14": hex(v[3]), "cco": hex(v[4] & 0xFF),
            "ks": ks, "digest": [hex(v[6]), hex(v[7])] if ks else ["0x0", "0x0"],
        }
    runner.check("keygen_ccen_pl_unparsed_symgec: direct+CCEN, PL replace, unparsed GEC, SYM",
                 out["ccen_direct_no_part"]["fd_st"] == "0x4004"
                 and out["ccen_direct_in_part"]["cco"] == "0x50"
                 and out["kg_pl_pmo1_nzlow"]["tag"] == 2
                 and out["unparsed_gec"]["ks"] == 4, str(out))
    return out


def policer_pmr_pbnum_and_fpp_refill(board, lib):
    """Policer PMRn with PBNUM > 0xFF (low 8 bits) and FPP = 0, +4, -4 token-bucket refill scaling."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("pmr_pbnum_gt_ff", 1, 20, 0x004C0003, 0x80020110, 0x13, 0xC4000000, 0, 0, 1, 1, 0, 0),
        ("fpp_0_refill", 2, 50, 0x004C8010, None, 0x10, 0xD0800000, 200, 200, 1, 1, 0x80000000, 0x80000000),
        ("fpp_pos4_no_refill", 2, 50, 0x004C8010, None, 0x10, 0xD0840000, 200, 200, 1, 1, 0x80000000, 0x80000000),
        ("fpp_neg4_refill", 2, 50, 0x004C8010, None, 0x10, 0xD09C0000, 20, 20, 1, 1, 0x80000000, 0x80000000),
        ("fpp_0_low_cir_red", 2, 50, 0x004C8010, None, 0x10, 0xD0800000, 20, 20, 1, 1, 0x80000000, 0x80000000),
    ]
    out = {}
    for label, nframes, gap_ms, nia, pmr, pnum, mode, cir, pir, cbs, pbs, cts, pts in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P26_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(PL + 0x000), 0xE0000001, be=True)
        s.w32(fman.fm(PL + 0x104), 0x80000000, be=True)
        if pmr is not None:
            s.w32(fman.fm(PL + 0x200 + 4 * RX_PARSE), pmr, be=True)
        for off, val in _pl_profile(pnum, mode=mode, gnia=0x80000002, ynia=0x80000003, rnia=0x80000001,
                                    cir=cir, pir=pir, cbs=cbs, pbs=pbs, cts=cts, pts=pts):
            s.w32(fman.fm(PL + off), val, be=True)
            if off == 0x08C:
                s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), nia, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_pmr_pbnum_and_fpp_refill[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)] * nframes, listen_ms=200, gap_ms=gap_ms)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        cnt = s.r32(fman.fm(DATA + 0x100), be=True)
        recs = [s.rblock(fman.fm(DATA + 0x200 + 0x20 * i), 2, be=True) for i in range(nframes)]
        upcr = s.r32(fman.fm(PL + 0x104), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_pmr_pbnum_and_fpp_refill[{label}] read")
        out[label] = {
            "count": cnt.value,
            "tags": [(r.value or [0, 0])[0] for r in recs],
            "fd_sts": [hex((r.value or [0, 0])[1]) for r in recs],
            "upcr": hex(upcr.value or 0),
        }
    runner.check("policer_pmr_pbnum_and_fpp_refill: PMRn low-8b PBNUM & FPP scaling",
                 out["pmr_pbnum_gt_ff"]["tags"] == [3]
                 and out["fpp_0_refill"]["tags"] == [2, 2]
                 and out["fpp_pos4_no_refill"]["tags"] == [2, 1]
                 and out["fpp_neg4_refill"]["tags"] == [2, 2]
                 and out["fpp_0_low_cir_red"]["tags"] == [2, 1], str(out))
    return out


# ----------------------------------------------------------------------------
# Pass 28 probe (board 2026-12-12): Board peripherals (SerDes1, mEMAC, EMI2/MDIO, PCS)
# ----------------------------------------------------------------------------
def board_peripherals_reset(board, lib):
    """SerDes1 lanes 2 & 3, mEMAC9/2 reset registers, EMI2 Clause 22 PHY/absent reads, and MAC9 PCS MDIO_CFG."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    sd = {
        "pccr8": s.r32(0x01EA0220, be=True),
        "pccrb": s.r32(0x01EA022C, be=True),
        "pll2_cr0": s.r32(0x01EA0024, be=True),
    }
    for lane in (2, 3):
        g = 0x01EA0800 + 0x40 * lane
        for name, addr in (
            ("gcr0", g), ("gcr1", g + 4), ("recr0", g + 0x10), ("tecr0", g + 0x18),
            ("ttlcr0", g + 0x20), ("sgmii_cr0", 0x01EA1800 + 0x10 * lane),
            ("sgmii_cr1", 0x01EA1804 + 0x10 * lane),
        ):
            sd[f"l{lane}_{name}"] = s.r32(addr, be=True)
    fman.fman_reset(s)
    macs = {}
    for mname, moff in (("mac9", 0xF0000), ("mac2", 0xE2000)):
        for rname, roff in (("cmd", 0x008), ("maxfrm", 0x014), ("tx_fifo", 0x020), ("if_mode", 0x300)):
            macs[f"{mname}_{rname}"] = s.r32(fman.fm(moff + roff), be=True)
    emi2 = fman.fm(0xFD000)
    s.w32(emi2 + 0x30, 0x00801408, be=True)
    emi2_reads = {}
    for phy, reg in ((0, 2), (0, 3), (1, 2), (2, 2), (31, 2)):
        s.w32(emi2 + 0x34, 0x8000 | (phy << 5) | reg, be=True)
        s.poll32(emi2 + 0x30, 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        emi2_reads[f"p{phy}_r{reg}"] = (s.r32(emi2 + 0x30, be=True), s.r32(emi2 + 0x38, be=True))
    pcs_cfg0 = s.r32(fman.fm(0xF1030), be=True)
    h = board.run(s)
    runner.expect_ok(h, "board_peripherals_reset")
    out = {
        "serdes1": {k: hex(v.value or 0) for k, v in sd.items()},
        "macs": {k: hex(v.value or 0) for k, v in macs.items()},
        "emi2_reads": {k: [hex(c.value or 0), hex(d.value or 0)] for k, (c, d) in emi2_reads.items()},
        "pcs_cfg0": hex(pcs_cfg0.value or 0),
    }
    runner.check("board_peripherals_reset: SerDes1, mEMAC, EMI2, PCS match board",
                 out["macs"]["mac9_tx_fifo"] == "0x400080" and out["macs"]["mac9_if_mode"] == "0x1000"
                 and out["emi2_reads"]["p0_r2"][1] == "0x67c9"
                 and out["emi2_reads"]["p31_r2"] == ["0x40801408", "0xffff"], str(out))
    return out


# ----------------------------------------------------------------------------
# Pass 29 probes (board 2026-12-12): Core ISA remaining corners
# (overlapping csumcopy.accum, unit.arg1 high bits, MA=0 base+disp alignment,
# duplicate match entries under GMASK, reset-context DEAS=0 & wait.cont,
# holding two semaphore regions simultaneously & address-targeted st.sm release)
# ----------------------------------------------------------------------------
DDR_P29 = 0x82410000
MT_P29 = DATA + 0x400

CORE_P29_1_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(1, DATA + 0x204)}    unit.arg1 r1, r1
{_const(2, DATA + 0x200)}    li16 r3, 7
    csum.setup
    csumcopy.accum r3, r2, 0x0
    csum.result r4
    memw.write.s0 0x4, r23, 0x280
{_const(1, DATA + 0x220)}    unit.arg1 r1, r1
{_const(2, DATA + 0x224)}    li16 r3, 7
    csum.setup
    csumcopy.accum r3, r2, 0x0
    csum.result r4
    memw.write.s0 0x4, r23, 0x284
{_const(1, 0xAB000000 | (DATA + 0x250))}    unit.arg1 r1, r1
{_const(2, 0xCD000000 | (DATA + 0x240))}    li16 r3, 3
    csum.setup
    csumcopy.accum r3, r2, 0x0
{_const(5, DATA + 0x262)}    memw.read.s0 0x6, r5, 2
    memw.write.s0 0x6, r23, 0x288
{_const(5, DATA + 0x260)}    memw.read.s0 0x6, r5, 2
    memw.write.s0 0x6, r23, 0x28c
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p29_1_park:
    park.cont p29_1_park
"""


def core_csumcopy_overlap_arg1_ma0(board, lib):
    """Overlapping csumcopy.accum (fwd/bwd), unit.arg1/src high-bit masking, and MA=0 (base+disp) alignment."""
    runner, fman = lib.runner, lib.fman
    o = fman.fm(0x80000 + 0x03 * 0x1000)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P29_1_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.wblock(fman.fm(DATA + 0x200), [0x11223344, 0x55667788, 0x99AABBCC, 0xDDEEFF00], be=True)
    s.wblock(fman.fm(DATA + 0x220), [0x11223344, 0x55667788, 0x99AABBCC, 0xDDEEFF00], be=True)
    s.w32(fman.fm(DATA + 0x240), 0xCAFEBABE, be=True)
    s.w32(fman.fm(DATA + 0x250), 0x00000000, be=True)
    s.wblock(fman.fm(DATA + 0x260), [0x11111111, 0x22222222, 0x33333333], be=True)
    s.w32(o + 0x018, 0x80340000, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    fwd = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
    bwd = s.rblock(fman.fm(DATA + 0x220), 4, be=True)
    hi_dst = s.r32(fman.fm(DATA + 0x250), be=True)
    meta = s.rblock(fman.fm(DATA + 0x280), 4, be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_csumcopy_overlap_arg1_ma0")
    out = {
        "fwd": [hex(w) for w in (fwd.value or [])],
        "bwd": [hex(w) for w in (bwd.value or [])],
        "hi_dst": hex(hi_dst.value or 0),
        "fwd_csum": hex((meta.value or [0] * 4)[0]),
        "bwd_csum": hex((meta.value or [0] * 4)[1]),
        "ma0_262_p2": hex((meta.value or [0] * 4)[2]),
        "ma0_260_p2": hex((meta.value or [0] * 4)[3]),
    }
    runner.check("core_csumcopy_overlap_arg1_ma0: overlap, high-bit mask, MA=0",
                 out["fwd"] == ["0x11223344", "0x11223344", "0x55667788", "0xddeeff00"]
                 and out["hi_dst"] == "0xcafebabe" and out["ma0_262_p2"] == "0x22222222", str(out))
    return out


CORE_P29_2_IMAGE = f"""
    xfer14 reset_p29 {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
reset_p29:
    controller.id r1
    brbitset14 r1, 0, r_done
    brbitset14 r1, 1, r_done
    lihi16 r23, 0x{DATA >> 16:x}
{_const(10, DDR_P29)}{_const(11, 0xDEADBEEF)}    dma.count 0x4
{_const(6, DATA + 0x290)}    dma.read r10, r6, configured
    wait.cont r_after_dma
    nop
r_after_dma:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(1, MAGIC)}    memw.write.s0 0x1, r23, 0x1c
r_done:
    park.cont r_done

act1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(4, 0x11223344)}{_const(24, 0x00010000)}{_const(25, (4 << 24) | MT_P29)}{_const(5, 0xFFFF0000)}    match.set_gmask r5, r5
    match.set_adbase r24, r24
    ccmatch.lookup 0x36, 0x4
    xfer14.2e5f.comp m_pub
    nop
m_pub:
    memw.write.s0 0x0, r23, 0x294
    keycmp.status r7
    memw.write.s0 0x7, r23, 0x298
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p29_2_park:
    park.cont p29_2_park
"""


def core_match_dup_and_reset_deas(board, lib):
    """Duplicate match entries under GMASK (first wins) and reset-context DEAS=0 DMA + wait.cont."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    s.w32(DDR_P29, 0x55AA1234, be=True)
    s.dc(DDR_P29, 64, "civac")
    s.wblock(fman.fm(MT_P29), [0x99990000, 0x11220001, 0x88880000, 0x11220002], be=True)
    fman.iram_load(s, words_of(CORE_P29_2_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.2, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x290), 3, be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_match_dup_and_reset_deas")
    v = r.value or [0, 0, 0]
    out = {"reset_dma_word": hex(v[0]), "match_r0": hex(v[1]), "match_idx": v[2]}
    runner.check("core_match_dup_and_reset_deas: DEAS=0 in reset & first-match wins",
                 out["reset_dma_word"] == "0x55aa1234" and out["match_idx"] == 1, str(out))
    return out


CORE_P29_3_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act_c1 {{encoding=b7}}
    xfer14 act_c2 {{encoding=b7}}
{BOOT}
act_c1:
    lihi16 r23, 0x{DATA >> 16:x}
    ld.sm 0x2, 0x1, r23, 0x300
    li16 r2, 0
    brbitset14 r31, 1, p30_0_set
    xfer14 p30_0_done {{encoding=b7}}
p30_0_set:
    li16 r2, 1
p30_0_done:
    memw.write.s0 0x2, r23, 0x340
    ld.sm 0x2, 0x3, r23, 0x320
    li16 r2, 0
    brbitset14 r31, 1, p30_1_set
    xfer14 p30_1_done {{encoding=b7}}
p30_1_set:
    li16 r2, 1
p30_1_done:
    memw.write.s0 0x2, r23, 0x344
    li16 r2, 1
    memw.write.s0 0x2, r23, 0x348
c1_wait:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x2, r23, 0x354
    subi16 r2, 1 {{publish}}
    brbitset14 r31, 30, c1_rel
    wait.cont c1_wait
    nop
c1_rel:
    li16 r1, 0x11
    st.sm 0x2, 0x1, r23, 0x300
    li16 r2, 1
    memw.write.s0 0x2, r23, 0x358
c1_wait2:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x2, r23, 0x364
    subi16 r2, 1 {{publish}}
    brbitset14 r31, 30, c1_rel2
    wait.cont c1_wait2
    nop
c1_rel2:
    li16 r3, 0x22
    st.sm 0x2, 0x3, r23, 0x320
    li16 r2, 1
    memw.write.s0 0x2, r23, 0x1f0
c1_pk:
    park.cont c1_pk

act_c2:
c2_w:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x2, r23, 0x348
    subi16 r2, 1 {{publish}}
    brbitset14 r31, 30, c2_go
    wait.cont c2_w
    nop
c2_go:
    ld.sm 0x2, 0x4, r23, 0x300
    li16 r2, 0
    brbitset14 r31, 1, c2_0_blk
    xfer14 c2_0_done {{encoding=b7}}
c2_0_blk:
    li16 r2, 1
c2_0_done:
    memw.write.s0 0x2, r23, 0x34c
    ld.sm 0x2, 0x5, r23, 0x320
    li16 r2, 0
    brbitset14 r31, 1, c2_1_blk
    xfer14 c2_1_done {{encoding=b7}}
c2_1_blk:
    li16 r2, 1
c2_1_done:
    memw.write.s0 0x2, r23, 0x350
    li16 r2, 1
    memw.write.s0 0x2, r23, 0x354
c2_w2:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x2, r23, 0x358
    subi16 r2, 1 {{publish}}
    brbitset14 r31, 30, c2_go2
    wait.cont c2_w2
    nop
c2_go2:
    ld.sm 0x2, 0x4, r23, 0x300
    li16 r2, 0
    brbitset14 r31, 1, c2_0b_blk
    xfer14 c2_0b_done {{encoding=b7}}
c2_0b_blk:
    li16 r2, 1
c2_0b_done:
    memw.write.s0 0x2, r23, 0x35c
    ld.sm 0x2, 0x5, r23, 0x320
    li16 r2, 0
    brbitset14 r31, 1, c2_1b_blk
    xfer14 c2_1b_done {{encoding=b7}}
c2_1b_blk:
    li16 r2, 1
c2_1b_done:
    memw.write.s0 0x2, r23, 0x360
    st.sm 0x2, 0x4, r23, 0x300
    st.sm 0x2, 0x5, r23, 0x320
    li16 r2, 1
    memw.write.s0 0x2, r23, 0x364
c2_pk:
    park.cont c2_pk
"""


def core_two_semaphores(board, lib):
    """Single task holding two semaphore regions simultaneously, with address-targeted st.sm release."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s, port_buffers=((0x02, 0x00000100, 0x2F), (0x03, 0x00000100, 0x2F)))
    fman.iram_load(s, words_of(CORE_P29_3_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.wblock(fman.fm(DATA + 0x340), [0] * 10, be=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    fman.start_offline(s, pid=0x02, ofdne=1, ofne=1, ofene=1)
    fman.start_offline(s, pid=0x03, ofdne=2, ofne=2, ofene=2)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.5, be=True, fatal=True)
    r = s.rblock(fman.fm(DATA + 0x340), 9, be=True)
    fman.stop_offline(s, pid=0x02)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_two_semaphores")
    v = r.value or [0] * 9
    out = {
        "c1_p30_r0": v[0], "c1_p30_r1": v[1],
        "c2_p30_r0": v[3], "c2_p30_r1": v[4],
        "after_st0_c2_r0": v[7], "after_st0_c2_r1": v[8],
    }
    runner.check("core_two_semaphores: dual hold & targeted st.sm release",
                 out == {"c1_p30_r0": 0, "c1_p30_r1": 0, "c2_p30_r0": 1, "c2_p30_r1": 1,
                         "after_st0_c2_r0": 0, "after_st0_c2_r1": 1}, str(out))
    return out


# ----------------------------------------------------------------------------
# Pass 30 probes (board 2026-12-12): Parser IPPID w/ IPv6 ext hdrs, L4CV under
# SSA_ERROR_MASK, CPlan 8-bit wrap, SP RA FD status writeback, and SP WO wrap
# ----------------------------------------------------------------------------
def parser_ippid_l4cv_mask_cplan_wrap(board, lib):
    """IPv6 ext-hdr IPPID, UDP bad csum under SSA_ERROR_MASK (L4CV without PHE), and CPlan mod-256 wrap."""
    from fman_emu.parser import ETH_HXS, IPV4_HXS, SSA_ERROR_MASK, UDP_HXS, VLAN_HXS, ones_sum
    runner, fman = lib.runner, lib.fman
    eth_u = bytes.fromhex("024d540002f0024d540002f1")
    eth_b = bytes.fromhex("ffffffffffff024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")
    upay = b"IPV6_EXT_IPPID_TEST!"
    ulen = 8 + len(upay)
    pseudo6 = src6 + dst6 + ulen.to_bytes(4, "big") + bytes((0, 0, 0, 17))
    uhdr0 = struct.pack(">HHHH", 0x1234, 0x5678, ulen, 0)
    ucsum = (~ones_sum(pseudo6 + uhdr0 + upay)) & 0xFFFF or 0xFFFF
    udp6 = struct.pack(">HHHH", 0x1234, 0x5678, ulen, ucsum) + upay
    hbh = bytes((60, 0, 1, 4, 0, 0, 0, 0))
    dst_o = bytes((17, 0, 1, 4, 0, 0, 0, 0))
    ip6 = struct.pack(">IHBB", 0x60000000, len(hbh) + len(dst_o) + len(udp6), 0, 64) + src6 + dst6
    f_v6_ext = eth_u + b"\x86\xdd" + ip6 + hbh + dst_o + udp6
    udp_bad = struct.pack(">HHHH", 0x1234, 0x5678, 8 + 18, 0xDEAD) + b"BAD_UDP_CSUM_01234"
    ip4_bad = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp_bad), 1, 0, 64, 17, 0,
                                    bytes((10, 0, 0, 1)), bytes((10, 0, 0, 2))))
    ip4_bad[10:12] = _ip4_csum(ip4_bad).to_bytes(2, "big")
    f_bad_udp = eth_u + b"\x08\x00" + bytes(ip4_bad) + udp_bad
    udp_ok = struct.pack(">HHHH", 0x1234, 0x5678, 8 + 14, 0) + b"CPLAN_WRAP_123"
    ip4_bc = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp_ok), 2, 0, 64, 17, 0,
                                   bytes((10, 0, 0, 1)), bytes((255, 255, 255, 255))))
    ip4_bc[10:12] = _ip4_csum(ip4_bc).to_bytes(2, "big")
    f_cplan = eth_b + b"\x81\x00\x00\x01\x81\x00\x00\x02\x08\x00" + bytes(ip4_bc) + udp_ok
    base = 0x80000 + RX_PARSE * 0x1000
    cfg = [0] * 32
    cfg[2 * UDP_HXS] = SSA_ERROR_MASK
    cfg[2 * ETH_HXS] = 8 << 28
    cfg[2 * VLAN_HXS] = 8 << 16
    cfg[2 * IPV4_HXS] = 7 << 28
    frames = [("v6_ext_ippid", f_v6_ext), ("udp_bad_masked", f_bad_udp), ("cplan_wrap_320", f_cplan)]
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, cfg, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_ippid_l4cv_mask_cplan_wrap rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=300, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_ippid_l4cv_mask_cplan_wrap read")
    out = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out[name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
    runner.check("parser_ippid_l4cv_mask_cplan_wrap: IPPID, masked L4CV, CPlan wrap",
                 out["count"] == 3 and out["udp_bad_masked"]["fd_status"] == "0x4", str(out))
    return out


SP_P30_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x4, r26, 0x0c
    memw.write.s0 0x4, r23, 0x200
    memw.read.s0 0x4, r26, 0x18
    memw.write.s0 0x4, r23, 0x204
    memw.read.s0 0x4, r26, 0x1c
    memw.write.s0 0x4, r23, 0x208
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def soft_parser_ra_fd_status_and_wo_wrap(board, lib):
    """Soft Parser RA[0x3C..0x3F] FD status writeback to IC and WO 8-bit wraparound."""
    from fman_emu.parser import IPV4_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    seq = 0x20
    sp_fd = [0x0800 | (3 << 7) | 0x3F, 0x1234, 0x0000, 0x1800 | 0x3FF]
    sp_wo = [0x07F0, 0x0720, 0x8000 | (31 << 7) | (31 << 1) | 0, 0x2800 | (3 << 8) | (0x4B << 1) | 0, 0x1800 | 0x3FE]
    out = {}
    for label, hw in [("sp_fd_status", sp_fd), ("sp_wo_wrap", sp_wo)]:
        buf = bytearray(0x200)
        for k, w in enumerate(hw):
            buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
        sp32 = [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(SP_P30_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.wblock(fman.fm(0xC7000), sp32, be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        cfg[2 * IPV4_HXS] = SSA_EN | seq
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        h = board.run(s)
        runner.expect_ok(h, f"soft_parser_ra_fd_status_and_wo_wrap[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=250, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        cnt = s.r32(fman.fm(DATA + 0x100), be=True)
        rec = s.rblock(fman.fm(DATA + 0x200), 3, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"soft_parser_ra_fd_status_and_wo_wrap[{label}] read")
        out[label] = {"count": cnt.value, "rec": [hex(w) for w in (rec.value or [])]}
    runner.check("soft_parser_ra_fd_status_and_wo_wrap: RA FD status & WO 8-bit wrap",
                 out["sp_fd_status"]["rec"][0] == "0x1234" and out["sp_wo_wrap"]["count"] == 1, str(out))
    return out


# ----------------------------------------------------------------------------
# Pass 31 probes (board 2026-12-12): KeyGen AR readback, CPGMASK/CPGBASE,
# IP-error EKFC DV, OR-extract miss DV; Policer keep_override debit, FLMC
# with STEN=0, and FLS offset == fd_length (0-byte IPv6/UDP sets L4CV)
# ----------------------------------------------------------------------------
def keygen_ar_cpg_iperr_ordv(board, lib):
    """KeyGen FMKG_AR readback, CPGMASK/CPGBASE, IP-error EKFC DV, and OR-extract miss DV."""
    from fman_emu.parser import ETH_HXS
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    f_bad_ip = bytearray(f_udp)
    f_bad_ip[24] ^= 0xFF
    f_bad_ip = bytes(f_bad_ip)
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(KG_P26_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    for off, val in _kg_scheme(0, mode=0x80000001, ekfc=0x00000006, fqb=0x1000, hc=0x000000FF):
        s.w32(fman.fm(KG + off), val, be=True)
        if off == 0x1FC:
            s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    ar_after_wr = s.r32(fman.fm(KG + 0x1FC), be=True)
    s.w32(fman.fm(KG + 0x1FC), 0xC0000000, be=True)
    s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    ar_after_rd = s.r32(fman.fm(KG + 0x1FC), be=True)
    h = board.run(s)
    runner.expect_ok(h, "keygen_ar_cpg_iperr_ordv ar")
    out = {"ar_after_wr": hex(ar_after_wr.value or 0), "ar_after_rd": hex(ar_after_rd.value or 0)}
    cases = [
        ("cpg_mask_base", f_udp, {2 * ETH_HXS + 1: 0x80000000},
         _kg_partition(0x80000000, (0x03 << 16) | 0x04) + _kg_plans(0, [0] * 8) + _kg_plans(4, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, mv=0x80000000, ekfc=0x00000006, fqb=0x1000, hc=0x000000FF)),
        ("iperr_ekfc_dv", f_bad_ip, {},
         _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0x00000006, fqb=0x2000, hc=0x000000FF, dv0=0xAA000000, dvc=0x00000020)),
        ("or_miss_dv", f_udp, {},
         _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0, fqb=0x3000, hc=0x000000FF, ppc=0, dv0=0x55667788,
                      gec0=(1 << 31) | (2 << 29) | (0 << 24) | (0xFF << 16) | (1 << 15) | (0x75 << 8) | 0x00)),
    ]
    for label, frame, pcfg, kg_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P26_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        for k, v in pcfg.items():
            cfg[k] = v
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480000, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_ar_cpg_iperr_ordv[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        rec = s.rblock(fman.fm(DATA + 0x200), 8, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_ar_cpg_iperr_ordv[{label}] read")
        v = rec.value or [0] * 8
        ks = v[5] >> 24
        out[label] = {"tag": v[0], "fd_st": hex(v[1]), "ic10": hex(v[2]), "ic14": hex(v[3]),
                      "ks": ks, "digest": [hex(v[6]), hex(v[7])] if ks else ["0x0", "0x0"]}
    runner.check("keygen_ar_cpg_iperr_ordv: AR readback, CPGBASE, IP-err DV, OR miss DV",
                 out["ar_after_wr"] == "0x8000" and out["ar_after_rd"] == "0x40000000"
                 and out["cpg_mask_base"]["tag"] == 1 and out["or_miss_dv"]["ic10"] == "0x5530ff", str(out))
    return out


def policer_keep_override_flmc_fls(board, lib):
    """Policer keep_override bucket debiting, FLMC with STEN=0, and FLS offset == fd_length."""
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    f_udp, f_arp = pf["ipv4-udp"], pf["arp"]
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")
    hbh = bytes((17, 0, 1, 4, 0, 0, 0, 0))
    f_l4_eq = eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(hbh), 0, 64) + src6 + dst6 + hbh
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(KG_P26_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    s.w32(fman.fm(PL + 0x000), 0xE0000001, be=True)
    for off, val in _pl_profile(0x10, mode=0x93800000, gnia=0x80000002, ynia=0x80000003, rnia=0x80000001,
                                cir=0, pir=0, cbs=1, pbs=1, cts=0x80000000, pts=0x80000000):
        s.w32(fman.fm(PL + off), val, be=True)
        if off == 0x08C:
            s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    s.w32(fman.fm(base + 0x000), 0, be=True)
    s.w32(fman.fm(base + 0x024), 0x803C0000 | (3 << 26), be=True)
    s.w32(fman.fm(base + 0x028), 0x004C8010, be=True)
    s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
    h = board.run(s)
    runner.expect_ok(h, "policer_keep_override_flmc_fls[keep_override] rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_udp)], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    rec = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
    s.w32(fman.fm(PL + 0x08C), 0xC0000010, be=True)
    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
    cts_after = s.r32(fman.fm(PL + 0x0A8), be=True)
    pts_after = s.r32(fman.fm(PL + 0x0AC), be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "policer_keep_override_flmc_fls[keep_override] read")
    v = rec.value or [0, 0]
    out["keep_override_debit"] = {"tag": v[0], "fd_st": hex(v[1]),
                                  "cts_after": hex(cts_after.value or 0), "pts_after": hex(pts_after.value or 0)}
    for label, gcr, frame, mode in [("flmc_sten0", 0xC0000001, f_arp, 0x9000B000),
                                    ("fls_l4_eq_len", 0xE0000001, f_l4_eq, 0x9000E000)]:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P26_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(PL + 0x000), gcr, be=True)
        flmc_pre = s.r32(fman.fm(PL + 0x058), be=True)
        for off, val in _pl_profile(0x10, mode=mode, gnia=0x80000002, ynia=0x80000003, rnia=0x80000001,
                                    cbs=64, pbs=64, cts=64 << 25, pts=64 << 25):
            s.w32(fman.fm(PL + off), val, be=True)
            if off == 0x08C:
                s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x004C8010, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_keep_override_flmc_fls[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        rec = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
        flmc_post = s.r32(fman.fm(PL + 0x058), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_keep_override_flmc_fls[{label}] read")
        v = rec.value or [0, 0]
        out[label] = {"tag": v[0], "fd_st": hex(v[1]),
                      "flmc_delta": ((flmc_post.value or 0) - (flmc_pre.value or 0)) & 0xFFFFFFFF}
    runner.check("policer_keep_override_flmc_fls: keep_override debit, FLMC STEN=0, FLS eq",
                 out["keep_override_debit"]["cts_after"] == "0x0"
                 and out["keep_override_debit"]["pts_after"] == "0x0"
                 and out["flmc_sten0"]["flmc_delta"] == 0
                 and out["fls_l4_eq_len"]["fd_st"] == "0x24", str(out))
    return out


# ----------------------------------------------------------------------------
# Pass 32 probes (board 2026-12-12): IRAM_IDATA read AIE, BMan FBPR capacity
# & RCR before CI_CFG, and Rx NIA_PREPARE with non-zero r28 byte offset
# ----------------------------------------------------------------------------
RX_PREP_R28_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
    xfer14 act2 {{encoding=b7}}
{BOOT}
act1:
{_const(1, 0x00500002)}    task.set_end_nia 0x9, r1
    task.redispatch
act2:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x4, r26, 0x00
    memw.write.s0 0x4, r23, 0x200
    memw.read.s0 0x4, r26, 0x04
    memw.write.s0 0x4, r23, 0x204
    memw.read.s0 0x4, r26, 0x08
    memw.write.s0 0x4, r23, 0x208
    memw.read.s0 0x4, r26, 0x0c
    memw.write.s0 0x4, r23, 0x20c
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000E0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def soc_iram_read_aie_and_bman_fbpr(board, lib):
    """IRAM_IDATA read auto-increment (AIE=1), BMan FBPR_FPC (STOCKPILE=48, 8/rec), and RCR before CI_CFG."""
    runner, fman = lib.runner, lib.fman
    fpc = fman.BMAN + fman.B_FBPR_FPC
    content = fman.BMAN + fman.B_POOL_CONTENT + 4 * BPID
    p3_ce = fman.BP_CE + 0x30000
    p3_ci = fman.BP_CI + 0x30000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(RX_PREP_R28_IMAGE), start=False)
    s.w32(fman.fm(fman.IRAM_IADD), fman.IADD_AIE | 0x1000, be=True)
    s.wblock(fman.fm(fman.IRAM_IDATA), [0x11111111, 0x22222222, 0x33333333, 0x44444444], inc=False, be=True)
    s.w32(fman.fm(fman.IRAM_IADD), fman.IADD_AIE | 0x1000, be=True)
    iram_rd = s.rblock(fman.fm(fman.IRAM_IDATA), 4, inc=False, be=True)
    iadd_after = s.r32(fman.fm(fman.IRAM_IADD), be=True)
    s.w32(fman.fm(fman.IRAM_IADD), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    fpc0 = s.r32(fpc, be=True)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, BUFFERS, 0x1000, 64)
    fpc_64 = s.r32(fpc, be=True)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, BUFFERS + 64 * 0x1000, 0x1000, 16)
    fpc_80 = s.r32(fpc, be=True)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, BUFFERS + 80 * 0x1000, 0x1000, 64)
    fpc_144 = s.r32(fpc, be=True)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=256)
    fpc_end = s.r32(fpc, be=True)
    p3_cfg = s.r32(p3_ci + fman.P_CFG, be=True)
    s.w32(p3_ce + 0x1004, BUFFERS & 0xFFFFFFFF, be=True)
    s.w32(p3_ce + 0x1000, (0x21 << 24) | (BPID << 16) | ((BUFFERS >> 32) & 0xFFFF), be=True)
    s.dc(p3_ce + 0x1000, 64, "civac")
    s.delay(0.001)
    n_p3 = s.r32(content, be=True)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h = board.run(s)
    runner.expect_ok(h, "soc_iram_read_aie_and_bman_fbpr")
    f0 = fpc0.value or 0
    out = {
        "iram_rd": [hex(w) for w in (iram_rd.value or [])],
        "iadd_after": hex(iadd_after.value or 0),
        "fbpr_used_64": f0 - (fpc_64.value or 0),
        "fbpr_used_80": f0 - (fpc_80.value or 0),
        "fbpr_used_144": f0 - (fpc_144.value or 0),
        "fbpr_used_end": f0 - (fpc_end.value or 0),
        "p3_cfg": hex(p3_cfg.value or 0),
        "n_after_p3_rcr_no_cfg": n_p3.value,
    }
    runner.check("soc_iram_read_aie_and_bman_fbpr: IRAM read AIE, FBPR 48/8, RCR before CFG",
                 out["iadd_after"] == "0x80001010" and out["fbpr_used_64"] == 2
                 and out["fbpr_used_144"] == 12 and out["n_after_p3_rcr_no_cfg"] == 0, str(out))
    return out


def hw_rx_prepare_r28_offset(board, lib):
    """Rx NIA_PREPARE with non-zero r28 byte offset copies from internal buffer byte 0."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(RX_PREP_R28_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.fill(PR_POOL_BASE, 0xAA, 2048)
    s.dc(PR_POOL_BASE, 2048, "civac")
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 1)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    s.w32(fman.fm(base + 0x000), 0, be=True)
    s.w32(fman.fm(base + 0x070), 2, be=True)
    s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
    h = board.run(s)
    runner.expect_ok(h, "hw_rx_prepare_r28_offset rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_udp)], listen_ms=250, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    fd = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
    s.dc(PR_POOL_BASE, 256, "ivac")
    ddr_w = s.rblock(PR_POOL_BASE, 8, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "hw_rx_prepare_r28_offset read")
    out = {"count": cnt.value, "fd": [hex(w) for w in (fd.value or [])],
           "ddr_head": [hex(w) for w in (ddr_w.value or [])]}
    runner.check("hw_rx_prepare_r28_offset: prepared DDR starts at frame byte 0",
                 out["count"] == 1 and out["ddr_head"][0] == "0x24d5400", str(out))
    return out


# ----------------------------------------------------------------------------
# Pass 33 probe (board 2026-12-12): MDIO Clause 45 (EMI2 POST_INC & absent PHY,
# MAC9 PCS STATUS1 LPA bit) and mEMAC9 Rx statistics counters
# ----------------------------------------------------------------------------
def board_mdio_c45_and_memac_stats(board, lib):
    """EMI2 Clause 45 POST_INC PHY ID1/2 & absent PHY 31, PCS C45 STATUS1 LPA bit, and mEMAC9 Rx stats."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    emi2, pcs, m9 = fman.fm(0xFD000), fman.fm(0xF1000), fman.fm(0xF0000)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    s.w32(emi2 + 0x30, 0x00801448, be=True)
    s.w32(emi2 + 0x34, (0 << 5) | 1, be=True)
    s.w32(emi2 + 0x3C, 0x0002, be=True)
    s.poll32(emi2 + 0x30, 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    s.w32(emi2 + 0x34, 0x4000 | (0 << 5) | 1, be=True)
    s.poll32(emi2 + 0x30, 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    c45_p0_cfg2 = s.r32(emi2 + 0x30, be=True)
    c45_p0_d2 = s.r32(emi2 + 0x38, be=True)
    s.w32(emi2 + 0x34, 0x8000 | (0 << 5) | 1, be=True)
    s.poll32(emi2 + 0x30, 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    c45_p0_d3 = s.r32(emi2 + 0x38, be=True)
    s.w32(emi2 + 0x34, (31 << 5) | 1, be=True)
    s.w32(emi2 + 0x3C, 0x0002, be=True)
    s.poll32(emi2 + 0x30, 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    s.w32(emi2 + 0x34, 0x8000 | (31 << 5) | 1, be=True)
    s.poll32(emi2 + 0x30, 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    c45_p31_cfg = s.r32(emi2 + 0x30, be=True)
    c45_p31_d = s.r32(emi2 + 0x38, be=True)
    s.w32(pcs + 0x30, 0x00001448, be=True)
    s.w32(pcs + 0x34, (0 << 5) | 3, be=True)
    s.w32(pcs + 0x3C, 0x0001, be=True)
    s.poll32(pcs + 0x30, 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    s.w32(pcs + 0x34, 0x8000 | (0 << 5) | 3, be=True)
    s.poll32(pcs + 0x30, 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    pcs_r1 = s.r32(pcs + 0x38, be=True)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    st_pre = s.rblock(m9 + 0x100, 32, be=True)
    h = board.run(s)
    runner.expect_ok(h, "board_mdio_c45_and_memac_stats rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_udp)] * 2, listen_ms=250, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    st_post = s.rblock(m9 + 0x100, 32, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "board_mdio_c45_and_memac_stats read")
    pre_v, post_v = st_pre.value or [0] * 32, st_post.value or [0] * 32
    nz = {hex(0x100 + 4 * i): (post_v[i] - pre_v[i]) & 0xFFFFFFFF for i in range(32) if post_v[i] != pre_v[i]}
    out = {
        "rx_cnt": cnt.value,
        "emi2_c45_p0": [hex(c45_p0_cfg2.value or 0), hex(c45_p0_d2.value or 0), hex(c45_p0_d3.value or 0)],
        "emi2_c45_p31": [hex(c45_p31_cfg.value or 0), hex(c45_p31_d.value or 0)],
        "pcs_r1_lpa": (pcs_r1.value or 0) & 2,
        "memac9_nz_deltas": nz,
    }
    runner.check("board_mdio_c45_and_memac_stats: C45 PHY ID, absent C45, PCS LPA, mEMAC Rx stats",
                 out["emi2_c45_p0"] == ["0x40801448", "0x67c9", "0xdf10"]
                 and out["emi2_c45_p31"] == ["0x40801448", "0xffff"]
                 and out["pcs_r1_lpa"] == 2
                 and out["memac9_nz_deltas"] == {"0x100": 128, "0x108": 128, "0x120": 2, "0x140": 2, "0x160": 2, "0x170": 2},
                 str(out))
    return out


# ----------------------------------------------------------------------------
# Pass 34 probe (board 2026-12-12): unit.arg1 19-bit MURAM width, andni8
# bit 10 ignored, and FMBM_OFCA sampled at dispatch
# ----------------------------------------------------------------------------
DDR_P34_A = 0x82420000
DDR_P34_B = 0x82421000

CORE_P34_1_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
{BOOT}
act1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(1, 0x00080000 | (DATA + 0x250))}    unit.arg1 r1, r1
{_const(2, DATA + 0x240)}    li16 r3, 3
    csum.setup
    csumcopy.accum r3, r2, 0x0
{_const(1, 0x00100000 | (DATA + 0x254))}    unit.arg1 r1, r1
{_const(2, DATA + 0x240)}    li16 r3, 3
    csum.setup
    csumcopy.accum r3, r2, 0x0
{_const(1, 0xFFFFFFFF)}    li16 r2, 0
    .word 0xf5611355
    memw.write.s0 0x2, r23, 0x280
    li16 r2, 0
    .word 0xf5611755
    memw.write.s0 0x2, r23, 0x284
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1e0
wait_flip:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x2, r23, 0x1e4
    subi16 r2, 1 {{publish}}
    brbitset14 r31, 30, after_flip
    wait.cont wait_flip
    nop
after_flip:
{_const(5, DATA + 0x262)}    memw.read.s0 0x6, r5, 0
    memw.write.s0 0x6, r23, 0x288
{_const(10, DDR_P34_A)}{_const(11, DDR_P34_B)}{_const(6, DATA + 0x28c)}    dma.count 0x4
    dma.read r10, r6, configured
    wait.cont after_dma
    nop
after_dma:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x1f0
p34_1_pk:
    park.cont p34_1_pk
"""


def core_arg1_width_andni8_ofca(board, lib):
    """unit.arg1 19-bit MURAM mask, andni8 bit 10 ignored, and FMBM_OFCA sampled at task dispatch."""
    runner, fman = lib.runner, lib.fman
    o = fman.fm(0x80000 + 0x03 * 0x1000)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P34_1_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x1E0), 0, be=True)
    s.w32(fman.fm(DATA + 0x1E4), 0, be=True)
    s.w32(fman.fm(DATA + 0x1F0), 0, be=True)
    s.w32(fman.fm(DATA + 0x240), 0xCAFEBABE, be=True)
    s.w32(fman.fm(DATA + 0x250), 0, be=True)
    s.w32(fman.fm(DATA + 0x254), 0, be=True)
    s.wblock(fman.fm(DATA + 0x260), [0x11223344, 0x55667788], be=True)
    s.w32(DDR_P34_A, 0xAAAAAAAA, be=True)
    s.w32(DDR_P34_B, 0xBBBBBBBB, be=True)
    s.dc(DDR_P34_A, 64, "civac")
    s.dc(DDR_P34_B, 64, "civac")
    s.w32(o + 0x018, 0x803C0000, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x1E0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    s.w32(o + 0x018, 0x80300000, be=True)
    s.w32(fman.fm(DATA + 0x1E4), 1, be=True)
    s.poll32(fman.fm(DATA + 0x1F0), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    dst = s.rblock(fman.fm(DATA + 0x250), 2, be=True)
    res = s.rblock(fman.fm(DATA + 0x280), 4, be=True)
    fman.stop_offline(s, pid=0x03)
    h = board.run(s)
    runner.expect_ok(h, "core_arg1_width_andni8_ofca")
    dv, rv = dst.value or [0, 0], res.value or [0, 0, 0, 0]
    out = {
        "arg1_bit19": hex(dv[0]), "arg1_bit20": hex(dv[1]),
        "andni8_b10_0": hex(rv[0]), "andni8_b10_1": hex(rv[1]),
        "ofca_flip_ma": hex(rv[2]), "ofca_flip_deas": hex(rv[3]),
    }
    runner.check("core_arg1_width_andni8_ofca: 19-bit arg1, andni8 bit 10, OFCA at dispatch",
                 out["arg1_bit19"] == "0xcafebabe" and out["andni8_b10_1"] == "0xffffffaa"
                 and out["ofca_flip_ma"] == "0x33445566" and out["ofca_flip_deas"] == "0xbbbbbbbb", str(out))
    return out


# ----------------------------------------------------------------------------
# Pass 35 probe (board 2026-12-12): KeyGen KSO (>56B key hashes full key,
# sets ST_KSO & KS=56), HT=0x20 EO=0x20..0x22 IC[AD] FQID, known-field EOF
# ----------------------------------------------------------------------------
KG_P35_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
    xfer14 act2 {{encoding=b7}}
{BOOT}
act1:
    li16 r5, 1
    xfer14 rec {{encoding=b7}}
act2:
    li16 r5, 2
rec:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.write.s0 0x5, r23, 0x200
    memw.read.s0 0x4, r26, 0x0c
    memw.write.s0 0x4, r23, 0x204
    memw.read.s0 0x4, r26, 0x10
    memw.write.s0 0x4, r23, 0x208
    memw.read.s0 0x4, r26, 0x14
    memw.write.s0 0x4, r23, 0x20c
    memw.read.s0 0x4, r26, 0x1c
    memw.write.s0 0x4, r23, 0x210
    memw.read.s0 0x4, r26, 0x48
    memw.write.s0 0x4, r23, 0x214
    memw.read.s0 0x4, r26, 0x4c
    memw.write.s0 0x4, r23, 0x218
    memw.read.s0 0x4, r26, 0x50
    memw.write.s0 0x4, r23, 0x21c
    memw.read.s0 0x4, r26, 0x54
    memw.write.s0 0x4, r23, 0x220
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def keygen_kso_fqid_eof(board, lib):
    """KeyGen KSO (>56B key), HT=0x20 IC[AD] FQID extract, and known-field past frame end."""
    from fman_emu.parser import IPV4_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    seq = 0x20
    sp_ip58 = [0x0800 | (0 << 7) | 0x2B, 0x003A, 0x1800 | 0x3FF]
    buf = bytearray(0x200)
    for k, w in enumerate(sp_ip58):
        buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
    sp32 = [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]
    g16 = (1 << 31) | (15 << 24) | (0xFF << 16) | (0x40 << 8) | 0x00
    w_kso = [0] * 23
    w_kso[0], w_kso[4], w_kso[5], w_kso[6], w_kso[7], w_kso[22] = (
        0x80000001, 0xFFFFFFFF, 0x1000, 0x000000FF, 0x10000000, 0x80000000)
    w_kso[8:12] = [g16] * 4
    w_kso[12:16] = [0x00FF0000] * 4
    kso_writes = [(0x100 + 4 * i, v) for i, v in enumerate(w_kso)] + [(0x1FC, (1 << 31) | 0x8000)]
    cases = [
        ("kso_64b", False, _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8) + kso_writes),
        ("ht20_fqid", False, _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0, fqb=0x2000, hc=0x000000FF,
                      gec0=(1 << 31) | (2 << 24) | (0xFF << 16) | (0x20 << 8) | 0x20)),
        ("known_eof", True, _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0x00000006, fqb=0x3000, hc=0x000000FF,
                      dv0=0xAABBCCDD, dvc=0x00000020)),
    ]
    out = {}
    for label, use_sp, kg_writes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(KG_P35_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        if use_sp:
            s.wblock(fman.fm(0xC7000), sp32, be=True)
        s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        if use_sp:
            cfg[2 * IPV4_HXS] = SSA_EN | seq
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480000, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_kso_fqid_eof[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        rec = s.rblock(fman.fm(DATA + 0x200), 9, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_kso_fqid_eof[{label}] read")
        v = rec.value or [0] * 9
        ks = v[4] >> 24
        out[label] = {
            "tag": v[0], "fd_st": hex(v[1]), "ic10": hex(v[2]), "ic14": hex(v[3]),
            "ks": ks, "digest": [hex(v[5]), hex(v[6])] if ks else ["0x0", "0x0"],
            "key01": [hex(v[7]), hex(v[8])] if ks else ["0x0", "0x0"],
        }
    runner.check("keygen_kso_fqid_eof: KSO full hash + KS=56, HT=0x20 FQID, known EOF",
                 out["kso_64b"]["fd_st"] == "0x2004" and out["kso_64b"]["ks"] == 56
                 and out["ht20_fqid"]["key01"][0] == "0xbad00"
                 and out["known_eof"]["ks"] == 4, str(out))
    return out


PL_P36_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act1 {{encoding=b7}}
    xfer14 act_g {{encoding=b7}}
    xfer14 act_y {{encoding=b7}}
    xfer14 act_r {{encoding=b7}}
{BOOT}
act1:
    memw.read.s0 0x1, r26, 0x0c
{_const(2, 0x08000000)}    or32 r1, r1, r2
    memw.write.s0 0x1, r26, 0x0c
{_const(3, 0x004C8010)}    task.set_end_nia 0x9, r3
    task.redispatch
act_g:
    li16 r5, 1
    xfer14 rec {{encoding=b7}}
act_y:
    li16 r5, 2
    xfer14 rec {{encoding=b7}}
act_r:
    li16 r5, 3
rec:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.write.s0 0x5, r23, 0x200
    memw.read.s0 0x4, r26, 0x0c
    memw.write.s0 0x4, r23, 0x204
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def policer_fls_underflow_and_par_psi_rw(board, lib):
    """Policer FLS L4-minus-FCS underflow rollback (FLM + FLMC + L2 bytes) and FMPL_PAR PSI=1, RW=1."""
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")
    hbh = bytes((17, 0, 1, 4, 0, 0, 0, 0))
    f_l4_eq = eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(hbh), 0, 64) + src6 + dst6 + hbh
    f_l4_2 = f_l4_eq + b"\xaa\xbb"
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PL_P36_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    s.w32(fman.fm(PL + 0x000), 0xE0000004, be=True)
    flmc_pre = s.r32(fman.fm(PL + 0x034), be=True)
    for off, val in _pl_profile(0x10, mode=0x9000E400, gnia=0x80000002, ynia=0x80000003, rnia=0x80000004,
                                cir=0, pir=0, cbs=128, pbs=128, cts=128 << 24, pts=128 << 24):
        s.w32(fman.fm(PL + off), val, be=True)
        if off == 0x08C:
            s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    s.w32(fman.fm(base + 0x000), 0, be=True)
    s.w32(fman.fm(base + 0x028), 0x00000001, be=True)
    s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
    h = board.run(s)
    runner.expect_ok(h, "policer_fls_underflow_and_par_psi_rw rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_l4_eq)], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    rec = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
    flmc_post = s.r32(fman.fm(PL + 0x034), be=True)
    s.w32(fman.fm(PL + 0x08C), 0xC0100000, be=True)
    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
    cts_after = s.r32(fman.fm(PL + 0x0B4), be=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    s.w32(fman.fm(PL + 0x0B4), 128 << 24, be=True)
    s.w32(fman.fm(PL + 0x0B8), 128 << 24, be=True)
    s.w32(fman.fm(PL + 0x08C), 0x80100060, be=True)
    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
    flmc_pre2 = s.r32(fman.fm(PL + 0x034), be=True)
    h1b = board.run(s)
    runner.expect_ok(h1b, "policer_fls_underflow_and_par_psi_rw rig2")
    if not h1b.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_l4_2)], listen_ms=200, gap_ms=20)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    rec2 = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
    flmc_post2 = s.r32(fman.fm(PL + 0x034), be=True)
    s.w32(fman.fm(PL + 0x08C), 0xC0100000, be=True)
    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
    cts_after2 = s.r32(fman.fm(PL + 0x0B4), be=True)
    s.w32(fman.fm(PL + 0x090), 0x800000AA, be=True)
    s.w32(fman.fm(PL + 0x08C), 0xA0008000, be=True)
    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
    for pnum, val in ((0x00, 0x80000001), (0x10, 0x80000010), (0xFF, 0x800000FF)):
        s.w32(fman.fm(PL + 0x090), val, be=True)
        s.w32(fman.fm(PL + 0x08C), 0x80008000 | (pnum << 16), be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(PL + 0x008), 0xFFFFFFFF, be=True)
    s.w32(fman.fm(PL + 0x090), 0x12345678, be=True)
    s.w32(fman.fm(PL + 0x08C), 0xE0108000, be=True)
    s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
    evr_psi_rw = s.r32(fman.fm(PL + 0x008), be=True)
    pe_after = s.r32(fman.fm(PL + 0x090), be=True)
    p_modes = {}
    for pnum in (0x00, 0x10, 0xFF):
        s.w32(fman.fm(PL + 0x08C), 0xC0000000 | (pnum << 16), be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        p_modes[pnum] = s.r32(fman.fm(PL + 0x090), be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "policer_fls_underflow_and_par_psi_rw read")
    v = rec.value or [0, 0]
    v2 = rec2.value or [0, 0]
    out = {
        "fls_underflow_0": {
            "tag": v[0], "fd_st": hex(v[1]),
            "flmc_delta": ((flmc_post.value or 0) - (flmc_pre.value or 0)) & 0xFFFFFFFF,
            "cts_after": hex(cts_after.value or 0),
            "bytes_debited": ((128 << 24) - (cts_after.value or 0)) >> 24,
        },
        "fls_underflow_2": {
            "tag": v2[0], "fd_st": hex(v2[1]),
            "flmc_delta": ((flmc_post2.value or 0) - (flmc_pre2.value or 0)) & 0xFFFFFFFF,
            "cts_after": hex(cts_after2.value or 0),
            "bytes_debited": ((128 << 24) - (cts_after2.value or 0)) >> 24,
        },
        "par_psi_rw": {
            "evr": hex(evr_psi_rw.value or 0),
            "pe_after": hex(pe_after.value or 0),
            "p00_mode": hex(p_modes[0x00].value or 0),
            "p10_mode": hex(p_modes[0x10].value or 0),
            "pff_mode": hex(p_modes[0xFF].value or 0),
        },
    }
    runner.check("policer_fls_underflow_and_par_psi_rw: rollback + FLM + FLMC and PAR PSI+RW",
                 out["fls_underflow_0"]["bytes_debited"] == 62 and out["fls_underflow_0"]["flmc_delta"] == 1
                 and out["fls_underflow_2"]["bytes_debited"] == 64 and out["fls_underflow_2"]["flmc_delta"] == 1
                 and out["par_psi_rw"]["evr"] == "0x80000000" and out["par_psi_rw"]["pe_after"] == "0x80000001",
                 str(out))
    return out


SP_P37_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_rec {{encoding=b7}}
{BOOT}
rx_rec:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x4, r26, 0x0c
    memw.write.s0 0x4, r23, 0x200
    memw.read.s0 0x4, r26, 0x10
    memw.write.s0 0x4, r23, 0x204
    memw.read.s0 0x4, r26, 0x14
    memw.write.s0 0x4, r23, 0x208
    memw.read.s0 0x4, r26, 0x18
    memw.write.s0 0x4, r23, 0x20c
    memw.read.s0 0x4, r26, 0x1c
    memw.write.s0 0x4, r23, 0x210
    memw.read.s0 0x4, r26, 0x20
    memw.write.s0 0x4, r23, 0x214
    memw.read.s0 0x4, r26, 0x24
    memw.write.s0 0x4, r23, 0x218
    memw.read.s0 0x4, r26, 0x28
    memw.write.s0 0x4, r23, 0x21c
    memw.read.s0 0x4, r26, 0x3c
    memw.write.s0 0x4, r23, 0x220
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
    li16 r1, 0
    memw.write.s0 0x1, r26, 0x14
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def soft_parser_hxs_attach_jump_trunc(board, lib):
    """Soft Parser attached to ETH_HXS/UDP_HXS, RA[0x60..0x7F] IPv4/IPv6 addresses, jump to hard HXS, and FW truncation."""
    from fman_emu.parser import ETH_HXS, IPV4_HXS, IPV6_HXS, UDP_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    f_v4, f_v6 = pf["ipv4-udp"], pf["ipv6-udp"]
    eth = bytes.fromhex("024d540002f0024d540002f1")
    udp_bytes = struct.pack(">HHHH", 0x1111, 0x2222, 16, 0) + b"ABCDEFGH"
    ip_p99 = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp_bytes), 0x1234, 0, 64, 99, 0,
                                   bytes((10, 1, 2, 3)), bytes((10, 4, 5, 6))))
    ip_p99[10:12] = _ip4_csum(ip_p99).to_bytes(2, "big")
    f_p99 = eth + b"\x08\x00" + bytes(ip_p99) + udp_bytes + bytes(60 - (14 + 20 + len(udp_bytes)))

    def pack_sp(seq, hw):
        buf = bytearray(0x200)
        for k, w in enumerate(hw):
            buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
        return [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]

    ld_fw = lambda bits, end_bit, r=0: 0x8000 | (end_bit << 7) | ((bits - 1) << 1) | r
    ld_ra = lambda nbytes, end_byte, r=0: 0x3000 | (end_byte << 4) | ((nbytes - 1) << 1) | r
    st_ra = lambda nbytes, end_byte, r=0: 0x2800 | ((nbytes - 1) << 8) | (end_byte << 1) | r
    st_iv_ra = lambda nbytes, end_byte: 0x0800 | ((nbytes - 1) << 7) | end_byte
    seq = 0x20
    sp_fw_ret = [ld_fw(32, 31, 0), st_ra(4, 0x43, 0), 0x1FFE]
    sp_ra_ip = [
        ld_ra(4, 0x63, 0), st_ra(4, 0x43, 0), ld_ra(4, 0x67, 0), st_ra(4, 0x47, 0),
        ld_ra(4, 0x73, 0), st_ra(4, 0x4B, 0), ld_ra(4, 0x7F, 0), st_ra(4, 0x4F, 0), 0x1FFF,
    ]
    sp_jmp_udp = [0x0600 | 20, 0x0002, 0x1C00 | UDP_HXS]
    sp_trunc = [0x0600 | 50, ld_fw(16, 15, 0), st_ra(2, 0x41, 0), st_iv_ra(2, 0x45), 0xDEAD, 0x1FFF]
    cases = [
        ("eth_attach", ETH_HXS, f_v4, sp_fw_ret),
        ("udp_attach", UDP_HXS, f_v4, sp_fw_ret),
        ("ra_ip_v4", IPV4_HXS, f_v4, sp_ra_ip),
        ("ra_ip_v6", IPV6_HXS, f_v6, sp_ra_ip),
        ("jump_hard_hxs", IPV4_HXS, f_p99, sp_jmp_udp),
        ("fw_trunc", IPV4_HXS, f_v4, sp_trunc),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}
    for label, hxs, frame, sp_hw in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(SP_P37_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.wblock(fman.fm(0xC7000), pack_sp(seq, sp_hw), be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        cfg[2 * hxs] = SSA_EN | seq
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00000001, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"soft_parser_hxs_attach_jump_trunc[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        done = s.r32(fman.fm(DATA + 0x100), be=True)
        rec = s.rblock(fman.fm(DATA + 0x200), 9, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"soft_parser_hxs_attach_jump_trunc[{label}] read")
        v = rec.value or [0] * 9
        out[label] = {
            "done": done.value,
            "fd_st": hex(v[0]),
            "ic10_1c": [hex(x) for x in v[1:5]],
            "pr0_2": [hex(x) for x in v[5:8]],
            "pr_l4_nxt": hex(v[8]),
        }
    runner.check("soft_parser_hxs_attach_jump_trunc: ETH/UDP attach, RA[0x60..0x7F], jump to hard HXS, FW truncation",
                 out["eth_attach"]["ic10_1c"][0] == "0x24d5400"
                 and out["udp_attach"]["ic10_1c"][0] == "0x3e807d0"
                 and out["jump_hard_hxs"]["pr0_2"][1] == "0x80804000"
                 and out["fw_trunc"]["fd_st"] == "0x20" and out["fw_trunc"]["pr0_2"][1] == "0x82200000", str(out))
    return out


BMI_P38_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 prep_entry {{encoding=b7}}
    xfer14 after_prep {{encoding=b7}}
    xfer14 a2_rel {{encoding=b7}}
{BOOT}
prep_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r23, 0x104
    li16 r2, 1
    add32 r1, r1, r2
    memw.write.s0 0x1, r23, 0x104
{_const(1, 0x00500002)}    task.set_end_nia 0x9, r1
    task.redispatch
after_prep:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x4, r26, 0x00
    memw.write.s0 0x4, r23, 0x200
    memw.read.s0 0x4, r26, 0x04
    memw.write.s0 0x4, r23, 0x204
    memw.read.s0 0x4, r26, 0x08
    memw.write.s0 0x4, r23, 0x208
    memw.read.s0 0x4, r26, 0x0c
    memw.write.s0 0x4, r23, 0x20c
    memw.read.s0 0x4, r26, 0x10
    memw.write.s0 0x4, r23, 0x210
    memw.read.s0 0x1, r23, 0x100
    li16 r2, 1
    add32 r1, r1, r2
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000E0)}    task.set_end_nia 0x9, r1
    task.redispatch
a2_rel:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r2, 0x2c
    frame.icad_a2_ops.set 0x9, r2
    memw.read.s0 0x1, r23, 0x100
    li16 r2, 1
    add32 r1, r1, r2
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def bmi_rx_error_routing_and_a2(board, lib):
    """BMI Rx FMBM_RFSEM/RFSDM/RCFG[FDOVR] discard vs error routing, and ICAD A2 (FWD|CWD|NENQ) at NIA_RELEASE."""
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    f_bad, f_ok = pf["ipv4-udp-badl4"], pf["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("rx_rfsem", f_bad, 1, 2, 0x20, 0x00, 0x4321, False, 1),
        ("rx_rfsdm_drop", f_bad, 1, 2, 0x00, 0x20, 0x4321, False, 1),
        ("rx_rfsdm_fdovr", f_bad, 1, 2, 0x00, 0x20, 0x5678, True, 1),
        ("rx_sem_and_sdm", f_bad, 1, 2, 0x20, 0x20, 0x5678, False, 1),
        ("rx_a2_release", f_ok, 3, 2, 0x00, 0x00, 0x0000, False, 2),
    ]
    out = {}
    for label, frame, rfpne, rfene, rfsem, rfsdm, refqid, fdovr, nframes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(BMI_P38_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        s.w32(fman.fm(DATA + 0x104), 0, be=True)
        s.wblock(fman.fm(DATA + 0x200), [0] * 5, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), rfpne, be=True)
        s.w32(fman.fm(base + 0x064), refqid, be=True)
        s.w32(fman.fm(base + 0x068), rfsdm, be=True)
        s.w32(fman.fm(base + 0x06C), rfsem, be=True)
        s.w32(fman.fm(base + 0x070), rfene, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000 | (0x02000000 if fdovr else 0), be=True)
        h = board.run(s)
        runner.expect_ok(h, f"bmi_rx_error_routing_and_a2[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)] * nframes, listen_ms=250, gap_ms=30)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        cnt_after = s.r32(fman.fm(DATA + 0x100), be=True)
        cnt_pre = s.r32(fman.fm(DATA + 0x104), be=True)
        rec = s.rblock(fman.fm(DATA + 0x200), 5, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"bmi_rx_error_routing_and_a2[{label}] read")
        v = rec.value or [0] * 5
        out[label] = {
            "pre": cnt_pre.value, "after": cnt_after.value,
            "bpid": (v[0] >> 16) & 0xFF, "fd_len": v[2] & 0xFFFFF,
            "fd_st": hex(v[3]), "ic10_fqid": hex(v[4]),
        }
    runner.check("bmi_rx_error_routing_and_a2: RFSDM drop, RCFG[FDOVR] bit 6 override, RFSEM wins, A2 NENQ release",
                 out["rx_rfsdm_drop"]["after"] == 0 and out["rx_rfsdm_fdovr"]["after"] == 1
                 and out["rx_sem_and_sdm"]["after"] == 1 and out["rx_a2_release"]["after"] == 2, str(out))
    return out


SP_P39_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_rec {{encoding=b7}}
    xfer14 pre_bypass {{encoding=b7}}
{BOOT}
pre_bypass:
    li16 r1, 0x20
    memw.write.s0 0x1, r26, 0x0c
{_const(1, 0x00440000)}    task.set_end_nia 0x9, r1
    task.redispatch
rx_rec:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x4, r26, 0x0c
    memw.write.s0 0x4, r23, 0x200
    memw.read.s0 0x4, r26, 0x10
    memw.write.s0 0x4, r23, 0x204
    memw.read.s0 0x4, r26, 0x20
    memw.write.s0 0x4, r23, 0x208
    memw.read.s0 0x4, r26, 0x24
    memw.write.s0 0x4, r23, 0x20c
    memw.read.s0 0x4, r26, 0x28
    memw.write.s0 0x4, r23, 0x210
    memw.read.s0 0x4, r26, 0x3c
    memw.write.s0 0x4, r23, 0x214
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
    li16 r1, 0
    memw.write.s0 0x1, r26, 0x14
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def soft_parser_isp_pte_next_hxs_bypass(board, lib):
    """Soft Parser ISP (0x40), FMPR_RPCLIM PTE (0x80), 0x0044/0x0045 next-HXS jumps, VLAN/TCP attach HB, and error bypass."""
    from fman_emu.parser import ETH_HXS, VLAN_HXS, IPV4_HXS, TCP_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    f_v4, f_tcp = pf["ipv4-udp"], pf["ipv4-tcp-syn-mss"]
    eth = bytes.fromhex("024d540002f0024d540002f1")
    f_vlan = eth + b"\x81\x00\x00\x64" + f_v4[12:]

    def pack_sp(seq, hw):
        buf = bytearray(0x200)
        for k, w in enumerate(hw):
            buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
        return [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]

    ld_fw = lambda bits, end_bit, r=0: 0x8000 | (end_bit << 7) | ((bits - 1) << 1) | r
    st_ra = lambda nbytes, end_byte, r=0: 0x2800 | ((nbytes - 1) << 8) | (end_byte << 1) | r
    st_iv_ra = lambda nbytes, end_byte: 0x0800 | ((nbytes - 1) << 7) | end_byte
    seq = 0x20
    sp_isp = [0x0007, st_iv_ra(2, 0x41), 0xDEAD, 0x1FFF]
    sp_pte = [0x1800 | seq]
    sp_jmp_etype = [0x0600 | 14, 0x0002, 0x0044]
    sp_jmp_ipproto = [0x0600 | 20, 0x0002, 0x0045]
    sp_fw_ret = [ld_fw(32, 31, 0), st_ra(4, 0x43, 0), 0x1FFE]
    cases = [
        ("sp_isp", IPV4_HXS, f_v4, sp_isp, 0x00440000, 0),
        ("sp_pte", IPV4_HXS, f_v4, sp_pte, 0x00440000, 64),
        ("sp_jmp_etype", ETH_HXS, f_v4, sp_jmp_etype, 0x00440000, 0),
        ("sp_jmp_ipproto", IPV4_HXS, f_v4, sp_jmp_ipproto, 0x00440000, 0),
        ("vlan_attach", VLAN_HXS, f_vlan, sp_fw_ret, 0x00440000, 0),
        ("tcp_attach", TCP_HXS, f_tcp, sp_fw_ret, 0x00440000, 0),
        ("parser_bypass", None, f_v4, [], 0x00000002, 0),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}
    for label, hxs, frame, sp_hw, rfne, rpclim in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(SP_P39_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        if sp_hw:
            s.wblock(fman.fm(0xC7000), pack_sp(seq, sp_hw), be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7840), rpclim, be=True)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        if hxs is not None:
            cfg[2 * hxs] = SSA_EN | seq
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x020), rfne, be=True)
        s.w32(fman.fm(base + 0x028), 0x00000001, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"soft_parser_isp_pte_next_hxs_bypass[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        done = s.r32(fman.fm(DATA + 0x100), be=True)
        rec = s.rblock(fman.fm(DATA + 0x200), 6, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"soft_parser_isp_pte_next_hxs_bypass[{label}] read")
        v = rec.value or [0] * 6
        out[label] = {
            "done": done.value, "fd_st": hex(v[0]), "ic10": hex(v[1]),
            "pr0_2": [hex(x) for x in v[2:5]], "pr_l4_nxt": hex(v[5]),
        }
    runner.check("soft_parser_isp_pte_next_hxs_bypass: ISP, PTE, 0x0044/0x0045, VLAN/TCP HB, bypass",
                 out["sp_isp"]["fd_st"] == "0x40" and out["sp_pte"]["fd_st"] == "0x80"
                 and out["sp_jmp_etype"]["pr0_2"][1] == "0x80004900"
                 and out["sp_jmp_ipproto"]["pr0_2"][1] == "0x80004900"
                 and out["vlan_attach"]["ic10"] == "0x640800"
                 and out["tcp_attach"]["ic10"] == "0x3f707df"
                 and out["parser_bypass"]["fd_st"] == "0x20" and out["parser_bypass"]["pr_l4_nxt"] == "0xffffffff",
                 str(out))
    return out


CORE_P40_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 work_a {{encoding=b7}}
    xfer14 work_b {{encoding=b7}}
{BOOT}
work_a:
    lihi16 r23, 0x{DATA >> 16:x}
    csum.init
    crc16.init
    csum.setup
{_const(2, DATA + 0x300)}    unit.arg1 r2, r2
{_const(3, DATA + 0x100)}    csumcopy.accum.fixed 0x0, r3, 0x0
    csum.result r5
    crc16.result r6
    memw.write.s0 0x5, r23, 0x204
    memw.write.s0 0x6, r23, 0x208
    csum.init
    crc16.init
    csum.setup {{descending}}
    li16 r4, 7
    csum.accum r4, r3, 0x7
    csum.result r5
    crc16.result r6
    memw.write.s0 0x5, r23, 0x20c
    memw.write.s0 0x6, r23, 0x210
    csum.init
    crc16.init
    csum.setup {{descending}}
{_const(2, DATA + 0x317)}    unit.arg1 r2, r2
    csumcopy.accum.fixed 0x3, r3, 0x7
    csum.result r5
    crc16.result r6
    memw.write.s0 0x5, r23, 0x214
    memw.write.s0 0x6, r23, 0x218
    controller.id r1
    memw.write.s0 0x1, r23, 0x224
{_const(2, DATA + 0x340)}    unit.arg1 r2, r2
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x180
    park.cont 0x1
work_b:
    lihi16 r23, 0x{DATA >> 16:x}
    controller.id r1
    memw.write.s0 0x1, r23, 0x228
    csum.init
    crc16.init
    csum.setup
    li16 r4, 3
{_const(3, DATA + 0x100)}    csumcopy.accum r4, r3, 0x0
    csum.result r5
    crc16.result r6
    memw.write.s0 0x5, r23, 0x21c
    memw.write.s0 0x6, r23, 0x220
    li16 r1, 2
    memw.write.s0 0x1, r23, 0x180
    park.cont 0x2
"""


def core_csum_desc_fixed0_arg1_cross_task(board, lib):
    """Core ISA: csumcopy.accum.fixed sel 0, descending csum.accum & fixed, and cross-task unit.arg1 latch persistence."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    s.w32(fman.fm(DATA + 0x100), 0x01234567, be=True)
    s.w32(fman.fm(DATA + 0x104), 0x89ABCDEF, be=True)
    s.w32(fman.fm(DATA + 0x300), 0xCCCCCCCC, be=True)
    s.w32(fman.fm(DATA + 0x310), 0xAAAAAAAA, be=True)
    s.w32(fman.fm(DATA + 0x314), 0xBBBBBBBB, be=True)
    s.w32(fman.fm(DATA + 0x340), 0xDEADBEEF, be=True)
    s.w32(fman.fm(DATA + 0x180), 0, be=True)
    fman.iram_load(s, words_of(CORE_P40_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(0xC3004), (0x03 << 24) | 0x00010000, be=True)
    s.w32(fman.fm(0xC3004), (0x04 << 24) | 0x00010000, be=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x180), 0xFFFFFFFF, 1, timeout_s=0.1, be=True, fatal=True)
    fman.start_offline(s, pid=0x04, ofdne=2, ofne=2, ofene=2)
    s.poll32(fman.fm(DATA + 0x180), 0xFFFFFFFF, 2, timeout_s=0.1, be=True, fatal=True)
    res = s.rblock(fman.fm(DATA + 0x200), 11, be=True)
    d_sel0 = s.r32(fman.fm(DATA + 0x300), be=True)
    d_desc = s.rblock(fman.fm(DATA + 0x310), 2, be=True)
    d_cross = s.r32(fman.fm(DATA + 0x340), be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    s.w32(fman.fm(0x84000), 0, be=True)
    h = board.run(s)
    runner.expect_ok(h, "core_csum_desc_fixed0_arg1_cross_task")
    v = res.value or [0] * 11
    out = {
        "fixed_sel0": {"csum": hex(v[1]), "crc": hex(v[2]), "dst": hex(d_sel0.value or 0)},
        "csum_desc": {"csum": hex(v[3]), "crc": hex(v[4])},
        "fixed_desc": {"csum": hex(v[5]), "crc": hex(v[6]), "dst": [hex(x) for x in (d_desc.value or [0, 0])]},
        "arg1_cross_task": {"ctrl_a": v[9], "ctrl_b": v[10], "csum": hex(v[7]), "crc": hex(v[8]),
                            "dst": hex(d_cross.value or 0)},
    }
    runner.check("core_csum_desc_fixed0_arg1_cross_task: fixed0, descending mode0/56, cross-task arg1",
                 out["fixed_sel0"]["dst"] == "0x1cccccc" and out["csum_desc"]["csum"] == "0x259e"
                 and out["fixed_desc"]["dst"] == ["0x1234567", "0x89abcdef"]
                 and out["arg1_cross_task"]["dst"] == "0x1234567", str(out))
    return out


P41_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_rec {{encoding=b7}}
{BOOT}
rx_rec:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x4, r26, 0x0c
    memw.write.s0 0x4, r23, 0x200
    memw.read.s0 0x4, r26, 0x10
    memw.write.s0 0x4, r23, 0x204
    memw.read.s0 0x4, r26, 0x1c
    memw.write.s0 0x4, r23, 0x208
    memw.read.s0 0x4, r26, 0x40
    memw.write.s0 0x4, r23, 0x20c
    memw.read.s0 0x4, r26, 0x44
    memw.write.s0 0x4, r23, 0x210
    memw.read.s0 0x4, r26, 0x50
    memw.write.s0 0x4, r23, 0x214
    memw.read.s0 0x4, r26, 0x54
    memw.write.s0 0x4, r23, 0x218
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def policer_brn_and_keygen_sym_hshift_ar(board, lib):
    """Policer BRN > 8 & PBNUM upper bits, KeyGen single-sided SYM, HSHIFT = 41, and FMKG_AR[SEL] = 3."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}
    for label, pmr_val in (("pl_brn9", 0x80090F50), ("pl_brn15", 0x800F0F50), ("pl_pbnum_hi", 0x80040F50)):
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(P41_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(PL + 0x090), 0, be=True)
        s.w32(fman.fm(PL + 0x08C), 0xA0008000, be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(PL + 0x000), 0xE0000001, be=True)
        s.w32(fman.fm(PL + 0x200 + 4 * RX_PARSE), pmr_val, be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x004C0023, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_brn_and_keygen_sym_hshift_ar[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        done = s.r32(fman.fm(DATA + 0x100), be=True)
        upcr = s.r32(fman.fm(PL + 0x104), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_brn_and_keygen_sym_hshift_ar[{label}] read")
        out[label] = {"done": done.value, "upcr": hex(upcr.value or 0), "pnum": (upcr.value or 0) & 0xFF}
    kg_cases = [
        ("kg_sym_single", _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=1 << 20, fqb=0x2000, hc=0x400000FF)),
        ("kg_hshift41", _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0x00000006, fqb=0x1000, hc=(41 << 24) | 0xFF)),
    ]
    for label, kg_writes in kg_cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(P41_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000002, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480000, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_brn_and_keygen_sym_hshift_ar[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        done = s.r32(fman.fm(DATA + 0x100), be=True)
        rec = s.rblock(fman.fm(DATA + 0x200), 7, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_brn_and_keygen_sym_hshift_ar[{label}] read")
        v = rec.value or [0] * 7
        out[label] = {
            "done": done.value, "fd_st": hex(v[0]), "ic10": hex(v[1]),
            "ks": v[2] >> 24, "key01": [hex(v[5]), hex(v[6])],
        }
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    s.w32(fman.fm(KG + 0x1FC), 0x83000000, be=True)
    s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    ar_w = s.r32(fman.fm(KG + 0x1FC), be=True)
    s.w32(fman.fm(KG + 0x1FC), 0xC3000000, be=True)
    s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    ar_r = s.r32(fman.fm(KG + 0x1FC), be=True)
    h3 = board.run(s)
    runner.expect_ok(h3, "policer_brn_and_keygen_sym_hshift_ar[kg_ar_sel3]")
    out["kg_ar_sel3"] = {"w_ar": hex(ar_w.value or 0), "r_ar": hex(ar_r.value or 0)}
    runner.check("policer_brn_and_keygen_sym_hshift_ar: BRN>8, PBNUM low8, single SYM, HSHIFT=41, AR SEL=3",
                 out["pl_brn9"]["pnum"] == 0x23 and out["pl_brn15"]["pnum"] == 0x23
                 and out["pl_pbnum_hi"]["pnum"] == 0x53 and out["kg_sym_single"]["ic10"] == "0x2083"
                 and out["kg_hshift41"]["ic10"] == "0x10fc"
                 and out["kg_ar_sel3"]["w_ar"] == "0x3000000", str(out))
    return out


BMI_P42_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 prep_entry {{encoding=b7}}
    xfer14 after_prep {{encoding=b7}}
    xfer14 disc_entry {{encoding=b7}}
{BOOT}
prep_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r23, 0x104
    li16 r2, 1
    add32 r1, r1, r2
    memw.write.s0 0x1, r23, 0x104
{_const(1, 0x00500002)}    task.set_end_nia 0x9, r1
    task.redispatch
after_prep:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x4, r26, 0x00
    memw.write.s0 0x4, r23, 0x200
    memw.read.s0 0x4, r26, 0x04
    memw.write.s0 0x4, r23, 0x204
    memw.read.s0 0x4, r26, 0x08
    memw.write.s0 0x4, r23, 0x208
    memw.read.s0 0x4, r26, 0x0c
    memw.write.s0 0x4, r23, 0x20c
    memw.read.s0 0x1, r23, 0x100
    li16 r2, 1
    add32 r1, r1, r2
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000E0)}    task.set_end_nia 0x9, r1
    task.redispatch
disc_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r23, 0x104
    li16 r2, 1
    add32 r1, r1, r2
    memw.write.s0 0x1, r23, 0x104
{_const(1, 0x005000C1)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def bmi_rx_multipool_and_discard(board, lib):
    """BMI Rx FMBM_RMPD0..3 first-fit multi-pool selection and NIA_DISCARD (0x5000C1) before allocation."""
    runner, fman = lib.runner, lib.fman
    f_small = dict(parser_frames())["ipv4-udp"]
    f_large = f_small + bytes(200 - len(f_small))
    bpid1 = BPID + 1
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("rx_multipool_small", f_small, 1, 0, 1),
        ("rx_multipool_large", f_large, 1, 0, 1),
        ("rx_discard_rfsdm0", f_small, 3, 0, 1),
        ("rx_discard_rfsdm_dis", f_small, 3, 0x00020000, 2),
    ]
    out = {}
    for label, frame, rfpne, rfsdm, nframes in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(BMI_P42_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        s.w32(fman.fm(DATA + 0x104), 0, be=True)
        s.wblock(fman.fm(DATA + 0x200), [0] * 4, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_drain(fman.BP_CE, fman.BP_CI, bpid1, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 8)
        s.bm_fill(fman.BP_CE, fman.BP_CI, bpid1, PR_POOL_BASE + 0x10000, 256, 8)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), rfpne, be=True)
        s.w32(fman.fm(base + 0x068), rfsdm, be=True)
        s.w32(fman.fm(base + 0x070), 2, be=True)
        s.w32(fman.fm(base + 0x100), 0x80000000 | (bpid1 << 16) | 128, be=True)
        s.w32(fman.fm(base + 0x104), 0x80000000 | (BPID << 16) | 2048, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"bmi_rx_multipool_and_discard[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)] * nframes, listen_ms=250, gap_ms=30)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        cnt_after = s.r32(fman.fm(DATA + 0x100), be=True)
        cnt_pre = s.r32(fman.fm(DATA + 0x104), be=True)
        rec = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        s.bm_drain(fman.BP_CE, fman.BP_CI, bpid1, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"bmi_rx_multipool_and_discard[{label}] read")
        v = rec.value or [0] * 4
        out[label] = {
            "pre": cnt_pre.value, "after": cnt_after.value,
            "bpid": (v[0] >> 16) & 0xFF, "fd_len": v[2] & 0xFFFFF, "fd_st": hex(v[3]),
        }
    runner.check("bmi_rx_multipool_and_discard: first-fit RMPD0/1 and NIA_DISCARD DIS+prepare vs drop",
                 out["rx_multipool_small"]["bpid"] == bpid1 and out["rx_multipool_large"]["bpid"] == BPID
                 and out["rx_discard_rfsdm0"]["fd_st"] == "0x20004" and out["rx_discard_rfsdm_dis"]["after"] == 0,
                 str(out))
    return out


SP_P43_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_rec {{encoding=b7}}
    xfer14 pre_v4 {{encoding=b7}}
{BOOT}
pre_v4:
    li16 r1, 14
    bfins32 r28, r1, 0x0, 24, 0
{_const(1, 0x00440005)}    task.set_end_nia 0x9, r1
    task.redispatch
rx_rec:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x4, r26, 0x0c
    memw.write.s0 0x4, r23, 0x200
    memw.read.s0 0x4, r26, 0x10
    memw.write.s0 0x4, r23, 0x204
    memw.read.s0 0x4, r26, 0x20
    memw.write.s0 0x4, r23, 0x208
    memw.read.s0 0x4, r26, 0x24
    memw.write.s0 0x4, r23, 0x20c
    memw.read.s0 0x4, r26, 0x28
    memw.write.s0 0x4, r23, 0x210
    memw.read.s0 0x4, r26, 0x3c
    memw.write.s0 0x4, r23, 0x214
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
    li16 r1, 0
    memw.write.s0 0x1, r26, 0x14
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def parser_start_hxs_and_sp_other_fn3_op6(board, lib):
    """Parser start at IPV4_HXS (0x440005) + IPv4 err3 precedence, SP OTHER_L3/OTHER_L4 HB, bitwise fn=3, cmp op=6."""
    from fman_emu.parser import IPV4_HXS, OTHER_L3_HXS, OTHER_L4_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    f_v4, f_arp = pf["ipv4-udp"], pf["arp"]
    eth = bytes.fromhex("024d540002f0024d540002f1")
    pay = b"\xca\xfe\xba\xbe" + bytes(12)
    ip_p99 = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(pay), 0x1234, 0, 64, 99, 0,
                                   bytes((10, 1, 2, 3)), bytes((10, 4, 5, 6))))
    ip_p99[10:12] = _ip4_csum(ip_p99).to_bytes(2, "big")
    f_p99 = eth + b"\x08\x00" + bytes(ip_p99) + pay + bytes(60 - (14 + 20 + len(pay)))

    def pack_sp(seq, hw):
        buf = bytearray(0x200)
        for k, w in enumerate(hw):
            buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
        return [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]

    ld_fw = lambda bits, end_bit, r=0: 0x8000 | (end_bit << 7) | ((bits - 1) << 1) | r
    ld_iv16 = lambda r=0: 0x0200 | (15 << 1) | r
    st_ra = lambda nbytes, end_byte, r=0: 0x2800 | ((nbytes - 1) << 8) | (end_byte << 1) | r
    st_iv_ra = lambda nbytes, end_byte: 0x0800 | ((nbytes - 1) << 7) | end_byte
    seq = 0x20
    sp_fw_ret = [ld_fw(32, 31, 0), st_ra(4, 0x43, 0), 0x1FFE]
    sp_bit_fn3 = [ld_iv16(0), 0x1234, ld_iv16(1), 0x5678, 0x0076, st_ra(4, 0x43, 0), 0x1FFF]
    sp_cmp_op6 = [
        ld_iv16(0), 0x0001, ld_iv16(1), 0x0001, 0x007E, seq + 9,
        st_iv_ra(2, 0x41), 0x1111, 0x1FFF, st_iv_ra(2, 0x41), 0x2222, 0x1FFF,
    ]
    cases = [
        ("start_hxs_ipv4", None, f_v4, [], 0x00000002),
        ("other_l3_attach", OTHER_L3_HXS, f_arp, sp_fw_ret, 0x00440000),
        ("other_l4_attach", OTHER_L4_HXS, f_p99, sp_fw_ret, 0x00440000),
        ("sp_bit_fn3", IPV4_HXS, f_v4, sp_bit_fn3, 0x00440000),
        ("sp_cmp_op6", IPV4_HXS, f_v4, sp_cmp_op6, 0x00440000),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}
    for label, hxs, frame, sp_hw, rfne in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(SP_P43_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        if sp_hw:
            s.wblock(fman.fm(0xC7000), pack_sp(seq, sp_hw), be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        if hxs is not None:
            cfg[2 * hxs] = SSA_EN | seq
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x020), rfne, be=True)
        s.w32(fman.fm(base + 0x028), 0x00000001, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"parser_start_hxs_and_sp_other_fn3_op6[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        done = s.r32(fman.fm(DATA + 0x100), be=True)
        rec = s.rblock(fman.fm(DATA + 0x200), 6, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"parser_start_hxs_and_sp_other_fn3_op6[{label}] read")
        v = rec.value or [0] * 6
        out[label] = {
            "done": done.value, "fd_st": hex(v[0]), "ic10": hex(v[1]),
            "pr0_2": [hex(x) for x in v[2:5]], "pr_l4_nxt": hex(v[5]),
        }
    runner.check("parser_start_hxs_and_sp_other_fn3_op6: HXS=5 err3, OTHER_L3/L4 HB, fn=3->0, op=6->false",
                 out["start_hxs_ipv4"]["pr0_2"][1] == "0x82300000"
                 and out["other_l3_attach"]["ic10"] == "0x10800"
                 and out["other_l4_attach"]["ic10"] == "0xcafebabe"
                 and out["sp_bit_fn3"]["ic10"] == "0x0" and out["sp_cmp_op6"]["ic10"] == "0x11110bad", str(out))
    return out


P44_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 act_def {{encoding=b7}}
    xfer14 act_g {{encoding=b7}}
    xfer14 act_y {{encoding=b7}}
    xfer14 act_r {{encoding=b7}}
{BOOT}
act_def:
    li16 r5, 1
    xfer14 rec {{encoding=b7}}
act_g:
    li16 r5, 2
    xfer14 rec {{encoding=b7}}
act_y:
    li16 r5, 3
    xfer14 rec {{encoding=b7}}
act_r:
    li16 r5, 4
rec:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.write.s0 0x5, r23, 0x200
    memw.read.s0 0x4, r26, 0x0c
    memw.write.s0 0x4, r23, 0x204
    memw.read.s0 0x4, r26, 0x10
    memw.write.s0 0x4, r23, 0x208
    memw.read.s0 0x4, r26, 0x14
    memw.write.s0 0x4, r23, 0x20c
    memw.read.s0 0x4, r26, 0x50
    memw.write.s0 0x4, r23, 0x210
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
    li16 r1, 0
    memw.write.s0 0x1, r26, 0x14
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def keygen_policer_reserved_fields(board, lib):
    """KeyGen PPS=24, KSPS=24, MCS=0x3F and Policer ALG=3, FLS=0 rollback, NIA_RESERVED ignored."""
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    f_udp, f_arp = pf["ipv4-udp"], pf["arp"]
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}
    gec0_or = (1 << 31) | (1 << 30) | (3 << 24) | (0xFF << 16) | (0x10 << 8)
    kg_cases = [
        ("kg_pps24", f_udp, _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0x00000006, fqb=0x1000, hc=0x00FFFFFF,
                      ppc=(1 << 31) | (0xFF << 16) | (8 << 12) | 0x10)),
        ("kg_ksps24", f_udp, _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0x00000006, fqb=0x1000, hc=0x00FFFFFF,
                      vsp=(24 << 24) | (0x3F << 12) | 0x05)),
        ("kg_mcs3f", f_udp, _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0x00000006, fqb=0x1000, hc=0x000000FF,
                      bmcl=(0x3F << 24))),
        ("kg_or_dv", f_arp, _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0, fqb=0x0, hc=0x0,
                      gec0=gec0_or, dv0=0x11223344, dvc=2 << 14, ppc=0)),
    ]
    for label, frame, kg_writes in kg_cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(P44_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000001, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480000, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_policer_reserved_fields[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        rec = s.rblock(fman.fm(DATA + 0x200), 5, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_policer_reserved_fields[{label}] read")
        v = rec.value or [0] * 5
        out[label] = {"tag": v[0], "fd_st": hex(v[1]), "ic10": hex(v[2]), "ic14": hex(v[3]),
                      "key0": hex(v[4]) if label != "kg_or_dv_real" else "0x0"}
    pl_cases = [
        ("pl_alg3", 0xF4000000, 0x004C8010),
        ("pl_fls0", 0xD0000000, 0x004C8010),
        ("pl_nia_rsv", 0xC4000000, 0x004C8110),
    ]
    for label, mode, pl_nia in pl_cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(P44_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(PL + 0x000), 0xE0000001, be=True)
        flmc_pre = s.r32(fman.fm(PL + 0x034), be=True)
        for off, val in _pl_profile(0x10, mode=mode, gnia=0x80000002, ynia=0x80000003, rnia=0x80000004,
                                    cir=0, pir=0, cbs=128, pbs=128, cts=128 << 24, pts=128 << 24):
            s.w32(fman.fm(PL + off), val, be=True)
            if off == 0x08C:
                s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), pl_nia, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_policer_reserved_fields[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        rec = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
        flmc_post = s.r32(fman.fm(PL + 0x034), be=True)
        s.w32(fman.fm(PL + 0x08C), 0xC0100000, be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        cts_after = s.r32(fman.fm(PL + 0x0B4), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_policer_reserved_fields[{label}] read")
        v = rec.value or [0, 0]
        out[label] = {
            "tag": v[0], "fd_st": hex(v[1]),
            "flmc_delta": ((flmc_post.value or 0) - (flmc_pre.value or 0)) & 0xFFFFFFFF,
            "bytes_debited": ((128 << 24) - (cts_after.value or 0)) >> 24,
        }
    runner.check("keygen_policer_reserved_fields: PPS/KSPS/MCS, ALG=3, FLS=0 rollback, NIA_RESERVED",
                 out["kg_pps24"]["ic14"] == "0x100000" and out["kg_ksps24"]["ic10"] == "0x5e4d4d6"
                 and out["pl_alg3"]["tag"] == 3 and out["pl_fls0"]["flmc_delta"] == 1
                 and out["pl_fls0"]["bytes_debited"] == 60 and out["pl_nia_rsv"]["tag"] == 3, str(out))
    return out


CORE_P45_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 spawner {{encoding=b7}}
    xfer14 svc_body {{encoding=b7}}
    xfer14 svc_after_dma {{encoding=b7}}
{BOOT}
spawner:
    task.info r5
    tnum.alloc r1
    task.info.set_low8 r1, r1
    task.set_cont svc_body
    task.retrigger
    task.info.set_low8 r5, r5
    park.cont spawner
svc_body:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x8, r23, 0x101
    memw.write.s0 0x8, r23, 0x200
{_const(4, 0x81000000)}{_const(5, 0x81000100)}{_const(6, DATA + 0x204)}{_const(27, 0x20000000)}    dma.read r4, r6, 8, 0x0
    wait.cont svc_after_dma
svc_after_dma:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x180
    park.cont svc_after_dma
"""


def core_service_task_fca_ma_deas(board, lib):
    """tnum.alloc service task runs with MA=1 (unaligned access) and DEAS=1 (40-bit DMA pair) even if spawner OFCA=0."""
    runner, fman = lib.runner, lib.fman
    out = {}
    for label, ofca in (("ofca_default", None), ("ofca_zero", 0)):
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        s.w32(0x81000000, 0xCAFEBABE, be=True)
        s.w32(0x81000100, 0x12345678, be=True)
        s.w32(fman.fm(DATA + 0x100), 0x11223344, be=True)
        s.w32(fman.fm(DATA + 0x104), 0x55667788, be=True)
        s.w32(fman.fm(DATA + 0x180), 0, be=True)
        s.w32(fman.fm(DATA + 0x200), 0, be=True)
        s.w32(fman.fm(DATA + 0x204), 0, be=True)
        fman.iram_load(s, words_of(CORE_P45_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        if ofca is not None:
            s.w32(fman.fm(0x83000 + 0x024), ofca, be=True)
        fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
        s.poll32(fman.fm(DATA + 0x180), 0xFFFFFFFF, 1, timeout_s=0.1, be=True, fatal=True)
        res = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
        s.w32(fman.fm(0x83000), 0, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"core_service_task_fca_ma_deas[{label}]")
        v = res.value or [0, 0]
        out[label] = {"unaligned_read": hex(v[0]), "dma_read": hex(v[1])}
    runner.check("core_service_task_fca_ma_deas: service task has MA=1 and DEAS=1",
                 out["ofca_default"] == {"unaligned_read": "0x22334455", "dma_read": "0x12345678"}
                 and out["ofca_zero"] == {"unaligned_read": "0x22334455", "dma_read": "0x12345678"}, str(out))
    return out


def bmi_rx_multipool_fallback(board, lib):
    """BMI Rx RMPD0 empty-pool fallback to RMPD1 (board 2026-12-12)."""
    runner, fman = lib.runner, lib.fman
    f_small = dict(parser_frames())["ipv4-udp"]
    bpid1 = BPID + 1
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(BMI_P42_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    s.w32(fman.fm(DATA + 0x104), 0, be=True)
    s.wblock(fman.fm(DATA + 0x200), [0] * 4, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_drain(fman.BP_CE, fman.BP_CI, bpid1, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 8)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    s.w32(fman.fm(base + 0x000), 0, be=True)
    s.w32(fman.fm(base + 0x028), 1, be=True)
    s.w32(fman.fm(base + 0x070), 2, be=True)
    s.w32(fman.fm(base + 0x100), 0x80000000 | (bpid1 << 16) | 128, be=True)
    s.w32(fman.fm(base + 0x104), 0x80000000 | (BPID << 16) | 2048, be=True)
    s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
    h = board.run(s)
    runner.expect_ok(h, "bmi_rx_multipool_fallback rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_small)], listen_ms=250, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt_after = s.r32(fman.fm(DATA + 0x100), be=True)
    cnt_pre = s.r32(fman.fm(DATA + 0x104), be=True)
    rec = s.rblock(fman.fm(DATA + 0x200), 4, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "bmi_rx_multipool_fallback read")
    v = rec.value or [0] * 4
    out = {"pre": cnt_pre.value, "after": cnt_after.value, "bpid": (v[0] >> 16) & 0xFF,
           "fd_len": v[2] & 0xFFFFF, "fd_st": hex(v[3])}
    runner.check("bmi_rx_multipool_fallback: empty RMPD0 falls back to RMPD1",
                 out["after"] == 1 and out["bpid"] == BPID and out["fd_len"] == 60, str(out))
    return out


def parser_mpls_and_pppoe(board, lib):
    """Hard Parser MPLS (1-label & 2-label stacked, default next HXS=ETH) and PPPoE (IPv4 0x0021 & IPv6 0x0057)."""
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    f_v4, f_v6 = pf["ipv4-udp"], pf["ipv6-udp"]
    eth, ip4_udp, ip6_udp = f_v4[:12], f_v4[14:], f_v6[14:]
    lse_s1 = struct.pack(">I", (100 << 12) | (1 << 8) | 64)
    lse_s0 = struct.pack(">I", (200 << 12) | (0 << 8) | 64)
    pppoe_v4_hdr = struct.pack(">BBHHH", 0x11, 0x00, 0x1234, 2 + len(ip4_udp), 0x0021)
    pppoe_v6_hdr = struct.pack(">BBHHH", 0x11, 0x00, 0x1234, 2 + len(ip6_udp), 0x0057)
    frames = [
        ("mpls_1_v4", eth + b"\x88\x47" + lse_s1 + ip4_udp),
        ("mpls_2_v4", eth + b"\x88\x47" + lse_s0 + lse_s1 + ip4_udp),
        ("pppoe_v4", eth + b"\x88\x64" + pppoe_v4_hdr + ip4_udp),
        ("pppoe_v6", eth + b"\x88\x64" + pppoe_v6_hdr + ip6_udp),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_mpls_and_pppoe rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=300, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_mpls_and_pppoe read")
    out = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out[name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
    runner.check("parser_mpls_and_pppoe: MPLS 1/2-label and PPPoE IPv4/IPv6",
                 out["count"] == 4 and out["mpls_1_v4"]["pr"][0] == "0x100090c0"
                 and out["mpls_2_v4"]["pr"][6] == "0xff0e12ff"
                 and out["pppoe_v4"]["pr"][0] == "0x10008800" and out["pppoe_v6"]["pr"][1] == "0x40004900", str(out))
    return out


DMA_P48_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 work {{encoding=b7}}
    xfer14 after1 {{encoding=b7}}
    xfer14 after2 {{encoding=b7}}
{BOOT}
work:
    lihi16 r23, 0x{DATA >> 16:x}
    dma.count 0x80
{_const(4, 0x00000000)}{_const(5, 0x81000000)}{_const(6, DATA + 0x200)}{_const(27, 0x20000000)}    dma.status r4, r6, 0x0
    wait.cont after1
after1:
    lihi16 r23, 0x{DATA >> 16:x}
    dma.count 0x40
{_const(4, 0x00000000)}{_const(5, 0x81000200)}{_const(6, DATA + 0x204)}{_const(27, 0x20000000)}    dma.status r4, r6, 0x0
    wait.cont after2
after2:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x180
    park.cont after2
"""


def keygen_or_dv_size16_and_dma_status_128(board, lib):
    """KeyGen OR generic extract DV MSB, GEC SIZE=16 (low 4 bits -> 1B), HT=0x7F EOF, and Core dma.status 128B->64B slot."""
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    f_udp, f_arp = pf["ipv4-udp"], pf["arp"]
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}
    gec_or_dv = (1 << 31) | (2 << 29) | (0 << 24) | (0xFF << 16) | (1 << 15) | (0x0B << 8)
    gec_size16 = (1 << 31) | (16 << 24) | (0xFF << 16) | (0x40 << 8)
    gec_ht7f = (1 << 31) | (2 << 29) | (3 << 24) | (0xFF << 16) | (0x7F << 8)
    kg_cases = [
        ("kg_or_dv_real", f_arp, _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0, fqb=0x0, hc=0x0,
                      gec0=gec_or_dv, dv0=0x11223344, ppc=0)),
        ("kg_gec_size16", f_udp, _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0, fqb=0x1000, hc=0x000000FF, gec0=gec_size16)),
        ("kg_gec_ht7f", f_udp, _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0, fqb=0x1000, hc=0x000000FF, gec0=gec_ht7f, dv0=0xAABBCCDD)),
    ]
    for label, frame, kg_writes in kg_cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(P44_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.w32(fman.fm(KG + 0x000), 0x80000001, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480000, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_or_dv_size16_and_dma_status_128[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        rec = s.rblock(fman.fm(DATA + 0x200), 5, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_or_dv_size16_and_dma_status_128[{label}] read")
        v = rec.value or [0] * 5
        out[label] = {"tag": v[0], "fd_st": hex(v[1]), "ic10": hex(v[2]), "ic14": hex(v[3]),
                      "key0": hex(v[4]) if label != "kg_or_dv_real" else "0x0"}
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    s.w32(0x81000000, 0x11111111, be=True)
    s.w32(0x81000040, 0x22222222, be=True)
    s.w32(0x81000200, 0x33333333, be=True)
    s.w32(fman.fm(0x000), 0xAAAAAAAA, be=True)
    s.w32(fman.fm(0x040), 0xBBBBBBBB, be=True)
    s.w32(fman.fm(0x080), 0xCCCCCCCC, be=True)
    s.w32(fman.fm(DATA + 0x180), 0, be=True)
    fman.iram_load(s, words_of(DMA_P48_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x180), 0xFFFFFFFF, 1, timeout_s=0.1, be=True, fatal=True)
    h12 = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
    m0 = s.r32(fman.fm(0x000), be=True)
    m40 = s.r32(fman.fm(0x040), be=True)
    m80 = s.r32(fman.fm(0x080), be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    h = board.run(s)
    runner.expect_ok(h, "keygen_or_dv_size16_and_dma_status_128[dma_status_128]")
    hv = h12.value or [0, 0]
    out["dma_status_128"] = {
        "h1": hex(hv[0]), "h2": hex(hv[1]),
        "m0": hex(m0.value or 0), "m40": hex(m40.value or 0), "m80": hex(m80.value or 0),
    }
    runner.check("keygen_or_dv_size16_and_dma_status_128: OR DV MSB, SIZE=16->1B, HT=0x7F EOF, dma.status 64B cap",
                 out["kg_or_dv_real"]["ic10"] == "0x110000" and out["kg_gec_size16"]["ic10"] == "0x10fd"
                 and out["kg_gec_ht7f"]["fd_st"] == "0x8004"
                 and out["dma_status_128"]["h1"] == "0x20000000" and out["dma_status_128"]["h2"] == "0x20000040"
                 and out["dma_status_128"]["m40"] == "0x33333333", str(out))
    return out


MAC_P49_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_rec {{encoding=b7}}
{BOOT}
rx_rec:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x4, r26, 0x08
    memw.write.s0 0x4, r23, 0x200
    memw.read.s0 0x4, r26, 0x0c
    memw.write.s0 0x4, r23, 0x204
    memw.read.s0 0x1, r23, 0x100
    li16 r2, 1
    add32 r1, r1, r2
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def board_memac_promis_addr_crc_fwd(board, lib):
    """mEMAC PROMIS=0 unicast MAC_ADDR_0/1 filtering (stats still count), matching DMAC accept, and CRC_FWD (+4B)."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("promis0_mismatch", 0x00000003, 0x11223344, 0x00005566),
        ("promis0_match", 0x00000003, 0x00544D02, 0x0000F002),
        ("promis1_crc_fwd", 0x00000053, 0x11223344, 0x00005566),
    ]
    out = {}
    for label, cmd_cfg, mac0, mac1 in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(MAC_P49_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        s.w32(fman.fm(DATA + 0x200), 0, be=True)
        s.w32(fman.fm(DATA + 0x204), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 8)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        s.w32(fman.fm(MAC9 + 0x00C), mac0, be=True)
        s.w32(fman.fm(MAC9 + 0x010), mac1, be=True)
        s.w32(fman.fm(MAC9 + 0x008), cmd_cfg, be=True)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 1, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"board_memac_promis_addr_crc_fwd[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=250, gap_ms=30)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        cnt = s.r32(fman.fm(DATA + 0x100), be=True)
        rec = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
        rfrm = s.r32(fman.fm(MAC9 + 0x120), be=True)
        rpkt = s.r32(fman.fm(MAC9 + 0x140), be=True)
        ruca = s.r32(fman.fm(MAC9 + 0x160), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"board_memac_promis_addr_crc_fwd[{label}] read")
        v = rec.value or [0, 0]
        out[label] = {
            "rx_cnt": cnt.value, "fd_len": v[0] & 0xFFFFF, "fd_st": hex(v[1]),
            "rfrm": rfrm.value, "rpkt": rpkt.value, "ruca": ruca.value,
        }
    runner.check("board_memac_promis_addr_crc_fwd: PROMIS=0 drop+stats, match accept, CRC_FWD=64B",
                 out["promis0_mismatch"]["rx_cnt"] == 0 and out["promis0_mismatch"]["rfrm"] == 1
                 and out["promis0_match"]["rx_cnt"] == 1 and out["promis0_match"]["fd_len"] == 60
                 and out["promis1_crc_fwd"]["rx_cnt"] == 1 and out["promis1_crc_fwd"]["fd_len"] == 64, str(out))
    return out


def parser_gre_ipip_sctp(board, lib):
    """Hard Parser GRE (47 -> inner IPv4/UDP), IP-in-IP (4 -> inner IPv4/UDP), and SCTP (132)."""
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    f_v4 = pf["ipv4-udp"]
    eth, inner_v4 = f_v4[:12], f_v4[14:]

    def make_ip4(proto, payload):
        hdr = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(payload), 0x1234, 0, 64, proto, 0,
                                    b"\x0a\x01\x01\x01", b"\x0a\x01\x01\x02"))
        hdr[10:12] = _ip4_csum(hdr).to_bytes(2, "big")
        return bytes(hdr) + payload

    sctp = struct.pack(">HHII", 1000, 2000, 0x11223344, 0) + b"ABCD"
    frames = [
        ("gre_v4", eth + b"\x08\x00" + make_ip4(47, struct.pack(">HH", 0x0000, 0x0800) + inner_v4)),
        ("ipip_v4", eth + b"\x08\x00" + make_ip4(4, inner_v4)),
        ("sctp_v4", eth + b"\x08\x00" + make_ip4(132, sctp) + bytes(60 - (14 + 20 + len(sctp)))),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    h = board.run(s)
    runner.expect_ok(h, "parser_gre_ipip_sctp rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=300, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_gre_ipip_sctp read")
    out = {"count": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out[name] = {"fbase_off": v[0] & 0xFF, "fd_status": hex(v[1]), "pr": [hex(w) for w in v[2:10]]}
    runner.check("parser_gre_ipip_sctp: GRE, IP-in-IP, SCTP",
                 out["count"] == 3 and out["gre_v4"]["pr"][1] == "0xa8004900"
                 and out["ipip_v4"]["pr"][1] == "0x88004900"
                 and out["sctp_v4"]["pr"][1] == "0x80008000" and out["sctp_v4"]["fbase_off"] == 38, str(out))
    return out


def soft_parser_case0c_and_neg_slice(board, lib):
    """Soft Parser CASE2_DC_WR_to_WR (0x000C) and zero-padded negative-start FW/RA loads."""
    from fman_emu.parser import IPV4_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    f_v4 = dict(parser_frames())["ipv4-udp"]

    def pack_sp(seq, hw):
        buf = bytearray(0x200)
        for k, w in enumerate(hw):
            buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
        return [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]

    ld_iv16 = lambda r=0: 0x0200 | (15 << 1) | r
    ld_iv64 = lambda r=0: 0x0200 | (63 << 1) | r
    st_ra = lambda nbytes, end_byte, r=0: 0x2800 | ((nbytes - 1) << 8) | (end_byte << 1) | r
    st_iv_ra = lambda nbytes, end_byte: 0x0800 | ((nbytes - 1) << 7) | end_byte
    seq = 0x20

    def make_case0c(wr0_val):
        return [
            ld_iv16(0), wr0_val, ld_iv64(1), 0x4444, 0x3333, 0x2222, 0x1111,
            0x000C, seq + 13, seq + 16,
            st_iv_ra(2, 0x41), 0xAAAA, 0x1FFF,
            st_iv_ra(2, 0x41), 0xBEE0, 0x1FFF,
            st_iv_ra(2, 0x41), 0xBEE1, 0x1FFF,
        ]

    cases = [
        ("case0c_4444", make_case0c(0x4444)),
        ("case0c_3333", make_case0c(0x3333)),
        ("case0c_2222", make_case0c(0x2222)),
        ("sp_fw_neg", [0x818E, st_ra(4, 0x43, 0), 0x1FFF]),
        ("sp_ra_neg", [st_iv_ra(2, 0x01), 0xCAFE, 0x3016, st_ra(4, 0x43, 0), 0x1FFF]),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}
    for label, sp_hw in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(SP_P39_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
        s.wblock(fman.fm(0xC7000), pack_sp(seq, sp_hw), be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        cfg[2 * IPV4_HXS] = SSA_EN | seq
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 1, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"soft_parser_case0c_and_neg_slice[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_v4)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        done = s.r32(fman.fm(DATA + 0x100), be=True)
        rec = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"soft_parser_case0c_and_neg_slice[{label}] read")
        v = rec.value or [0, 0]
        out[label] = {"done": done.value, "fd_st": hex(v[0]), "ic10": hex(v[1])}
    runner.check("soft_parser_case0c_and_neg_slice: CASE2_DC (0x000C) and zero-padded FW/RA neg slices",
                 out["case0c_4444"]["ic10"] == "0xbee00bad" and out["case0c_3333"]["ic10"] == "0xbee10bad"
                 and out["case0c_2222"]["ic10"] == "0xaaaa0bad"
                 and out["sp_fw_neg"]["ic10"] == "0x4" and out["sp_ra_neg"]["ic10"] == "0xcafe", str(out))
    return out


CORE_P52_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 spawner {{encoding=b7}}
    xfer14 svc_check {{encoding=b7}}
{BOOT}
spawner:
    lihi16 r23, 0x{DATA >> 16:x}
    frame.icad_spid.read r7
    memw.write.s0 0x7, r23, 0x200
    task.info r10
    tnum.alloc r1
    task.info.set_low8 r1, r1
    task.set_cont svc_check
    li16 r3, 3
    task.order.set r3 {{encoding=op31, raw20_16=0}}
    li16 r4, 0x20
    frame.icad_a2_ops.set 0x9, r4
    li16 r5, 1
    unit4.f17.submit1 r5, r5
    task.info.set_low8 r10, r10
    task.order.read r6
    memw.write.s0 0x6, r23, 0x204
    frame.icad_a2_ops.read r6
    memw.write.s0 0x6, r23, 0x208
    unit4.f17.read32 r6
    memw.write.s0 0x6, r23, 0x20c
    task.info.set_low8 r1, r1
    task.retrigger
    task.info.set_low8 r10, r10
    park.cont spawner
svc_check:
    lihi16 r23, 0x{DATA >> 16:x}
    task.order.read r6
    memw.write.s0 0x6, r23, 0x210
    frame.icad_a2_ops.read r6
    memw.write.s0 0x6, r23, 0x214
    unit4.f17.read32 r6
    memw.write.s0 0x6, r23, 0x218
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x180
    park.cont svc_check
"""


def core_oh_spid_and_foreign_tnum_writes(board, lib):
    """Unset frame.icad_spid.read on O/H task (0) and foreign-TNUM a2/f17/order writes targeting the named TNUM."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    s.w32(fman.fm(DATA + 0x180), 0, be=True)
    s.wblock(fman.fm(DATA + 0x200), [0] * 7, be=True)
    fman.iram_load(s, words_of(CORE_P52_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    fman.start_offline(s, pid=0x03, ofdne=1, ofne=1, ofene=1)
    s.poll32(fman.fm(DATA + 0x180), 0xFFFFFFFF, 1, timeout_s=0.1, be=True, fatal=True)
    res = s.rblock(fman.fm(DATA + 0x200), 7, be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    h = board.run(s)
    runner.expect_ok(h, "core_oh_spid_and_foreign_tnum_writes")
    v = res.value or [0] * 7
    out = {
        "oh_spid_unset": hex(v[0]),
        "own_after": {"order": hex(v[1]), "a2": hex(v[2]), "f17": hex(v[3])},
        "foreign_after": {"order": hex(v[4]), "a2": hex(v[5]), "f17": hex(v[6])},
    }
    runner.check("core_oh_spid_and_foreign_tnum_writes: O/H spid=0, foreign a2=0x20 & f17=0x1",
                 out["oh_spid_unset"] == "0x0" and out["own_after"] == {"order": "0x0", "a2": "0x0", "f17": "0x0"}
                 and out["foreign_after"] == {"order": "0x0", "a2": "0x20", "f17": "0x1"}, str(out))
    return out


def board_memac_maxfrm_and_mcast_filter(board, lib):
    """mEMAC MAXFRM exact/oversized truncation+LGE (0x40000), PROMIS=0 broadcast accept vs multicast drop, and Rx stats."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    f80 = f_udp + bytes(20)
    f_bcast = b"\xff\xff\xff\xff\xff\xff" + f_udp[6:]
    f_mcast = b"\x01\x00\x5e\x00\x00\x01" + f_udp[6:]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("maxfrm_exact", 0x00000013, 64, f_udp),
        ("maxfrm_over1", 0x00000013, 63, f_udp),
        ("maxfrm_70_f80", 0x00000013, 70, f80),
        ("maxfrm_72_f80", 0x00000013, 72, f80),
        ("promis0_bcast", 0x00000003, 0x600, f_bcast),
        ("promis0_mcast", 0x00000003, 0x600, f_mcast),
    ]
    out = {}
    for label, cmd_cfg, maxfrm, frame in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(MAC_P49_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        s.w32(fman.fm(DATA + 0x200), 0, be=True)
        s.w32(fman.fm(DATA + 0x204), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 8)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        s.w32(fman.fm(MAC9 + 0x00C), 0x11223344, be=True)
        s.w32(fman.fm(MAC9 + 0x010), 0x00005566, be=True)
        s.w32(fman.fm(MAC9 + 0x014), maxfrm, be=True)
        s.w32(fman.fm(MAC9 + 0x008), cmd_cfg, be=True)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 1, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"board_memac_maxfrm_and_mcast_filter[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=250, gap_ms=30)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        cnt = s.r32(fman.fm(DATA + 0x100), be=True)
        rec = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
        regs = {}
        for rname, roff in (
            ("reoct", 0x100), ("roct", 0x108), ("rfrm", 0x120), ("rerr", 0x138),
            ("ruca", 0x140), ("rmca", 0x148), ("rbca", 0x150), ("rdrp", 0x158),
            ("rpkt", 0x160), ("r64", 0x170), ("r127", 0x178), ("rovr", 0x1A8),
        ):
            regs[rname] = s.r32(fman.fm(MAC9 + roff), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"board_memac_maxfrm_and_mcast_filter[{label}] read")
        v = rec.value or [0, 0]
        d = {"rx_cnt": cnt.value, "fd_len": v[0] & 0xFFFFF, "fd_st": hex(v[1])}
        for rname, r in regs.items():
            d[rname] = r.value
        out[label] = d
    runner.check(
        "board_memac_maxfrm_and_mcast_filter: MAXFRM exact/trunc+LGE, PROMIS=0 bcast accept & mcast drop, stats",
        out["maxfrm_exact"]["fd_len"] == 60 and out["maxfrm_exact"]["fd_st"] == "0x4"
        and out["maxfrm_over1"]["fd_len"] == 56 and out["maxfrm_over1"]["fd_st"] == "0x40020"
        and out["maxfrm_70_f80"]["fd_len"] == 68 and out["maxfrm_70_f80"]["fd_st"] == "0x40000"
        and out["maxfrm_70_f80"]["rovr"] == 1 and out["maxfrm_70_f80"]["rerr"] == 1
        and out["maxfrm_72_f80"]["fd_len"] == 72 and out["maxfrm_72_f80"]["fd_st"] == "0x40000"
        and out["promis0_bcast"]["rx_cnt"] == 1 and out["promis0_bcast"]["rbca"] == 1
        and out["promis0_mcast"]["rx_cnt"] == 0 and out["promis0_mcast"]["rmca"] == 1,
        str(out),
    )
    return out


def parser_llc_snap_ipsec_and_nonzero_pr(board, lib):
    """Hard Parser 802.3 LLC+SNAP -> IPv4, non-SNAP LLC, IPsec ESP (50), IPsec AH (51), and nonzero L2R/L3R/L4R bypass."""
    runner, fman = lib.runner, lib.fman
    pf = dict(parser_frames())
    f_v4 = pf["ipv4-udp"]
    eth, inner_v4 = f_v4[:12], f_v4[14:]

    def make_ip4(proto, payload):
        hdr = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(payload), 0x1234, 0, 64, proto, 0,
                                    b"\x0a\x01\x01\x01", b"\x0a\x01\x01\x02"))
        hdr[10:12] = _ip4_csum(hdr).to_bytes(2, "big")
        return bytes(hdr) + payload

    f_snap = eth + struct.pack(">H", 8 + len(inner_v4)) + b"\xaa\xaa\x03\x00\x00\x00\x08\x00" + inner_v4
    f_llc = eth + struct.pack(">H", 46) + b"\x42\x42\x03" + bytes(43)
    f_esp = eth + b"\x08\x00" + make_ip4(50, struct.pack(">II", 0x11223344, 1) + bytes(range(18)))
    udp_hdr = struct.pack(">HHHH", 1234, 5678, 16, 0) + b"01234567"
    f_ah = eth + b"\x08\x00" + make_ip4(51, struct.pack(">BBHII", 17, 1, 0, 0x55667788, 2) + udp_hdr)
    frames = [("llc_snap_v4", f_snap), ("llc_nonsnap", f_llc), ("ipsec_esp", f_esp), ("ipsec_ah", f_ah)]
    base = 0x80000 + RX_PARSE * 0x1000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 16)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    s.w32(fman.fm(base + 0x000), 0, be=True)
    s.w32(fman.fm(base + 0x028), 1, be=True)
    s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
    h = board.run(s)
    runner.expect_ok(h, "parser_llc_snap_ipsec_and_nonzero_pr rig")
    if not h.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f) for _, f in frames], listen_ms=400, gap_ms=40)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt = s.r32(fman.fm(DATA + 0x100), be=True)
    recs = [s.rblock(fman.fm(DATA + 0x200 + 0x40 * i), 10, be=True) for i in range(len(frames))]
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h2 = board.run(s)
    runner.expect_ok(h2, "parser_llc_snap_ipsec_and_nonzero_pr read")
    out = {"cnt": cnt.value}
    for (name, _), r in zip(frames, recs):
        v = r.value or [0] * 10
        out[name] = {"end": hex(v[0] & 0xFF), "fd_st": hex(v[1]), "pr": [hex(x) for x in v[2:10]]}
    # Pre-populated nonzero L2R/L3R/L4R via FMBM_RPRI_1..2 -> parser bypass
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(PR_EDGE_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
    s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 8)
    port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
    s.w32(fman.fm(0xC7844), 1, be=True)
    s.w32(pcac, 1, be=True)
    s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
    s.wblock(port_mem, [0] * 32, be=True)
    s.w32(pcac, 0, be=True)
    _pr_link_up(s, fman)
    _pr_rx_port(s, fman)
    s.w32(fman.fm(base + 0x000), 0, be=True)
    s.w32(fman.fm(base + 0x028), 1, be=True)
    s.w32(fman.fm(base + 0x040), 0x10000001, be=True)
    s.w32(fman.fm(base + 0x044), 0x00010100, be=True)
    s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
    h3 = board.run(s)
    runner.expect_ok(h3, "parser_llc_snap_ipsec_and_nonzero_pr nonzero rig")
    if not h3.get("dry"):
        send = getattr(board, "lab_frames", None) or runner.lab_frames
        send([("lan", f_v4)], listen_ms=250, gap_ms=30)
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    cnt2 = s.r32(fman.fm(DATA + 0x100), be=True)
    rec2 = s.rblock(fman.fm(DATA + 0x200), 10, be=True)
    _pr_down(s, fman)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    h4 = board.run(s)
    runner.expect_ok(h4, "parser_llc_snap_ipsec_and_nonzero_pr nonzero read")
    v2 = rec2.value or [0] * 10
    out["nonzero_pr"] = {"cnt": cnt2.value, "end": hex(v2[0] & 0xFF), "fd_st": hex(v2[1]), "pr": [hex(x) for x in v2[2:10]]}
    runner.check(
        "parser_llc_snap_ipsec_and_nonzero_pr: LLC+SNAP, non-SNAP, ESP, AH, nonzero PR bypass",
        out["cnt"] == 4
        and out["llc_snap_v4"]["pr"][0] == "0x1000a000" and out["llc_snap_v4"]["pr"][1] == "0x80004900"
        and out["llc_nonsnap"]["pr"][0] == "0x1000a280" and out["llc_nonsnap"]["pr"][2] == "0x2e4542"
        and out["ipsec_esp"]["pr"][1] == "0x80006800" and out["ipsec_esp"]["end"] == "0x2a"
        and out["ipsec_ah"]["pr"][1] == "0x80006400" and out["ipsec_ah"]["end"] == "0x2e"
        and out["nonzero_pr"]["pr"][0] == "0x10000001" and out["nonzero_pr"]["end"] == "0x0",
        str(out),
    )
    return out


def policer_flmc_sten0_eqlen_keep_ov(board, lib):
    """Policer FLMC gated by STEN=0, offset==fd_length (0 bytes, no FLM), and keep_override bucket debit/clamp."""
    runner, fman = lib.runner, lib.fman
    eth = bytes.fromhex("024d540002f0024d540002f1")
    src6 = bytes.fromhex("20010db8000000000000000000000001")
    dst6 = bytes.fromhex("20010db8000000000000000000000002")
    hbh = bytes((17, 0, 1, 4, 0, 0, 0, 0))
    f_l4_eq = eth + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(hbh), 0, 64) + src6 + dst6 + hbh
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("flmc_sten0", 0xA0000004, 0x803C0000, 0x90005000, 128, 128, 128 << 24, 128 << 24, f_udp),
        ("offset_eq_len", 0xE0000004, 0x803C0000, 0x9000E000, 128, 128, 128 << 24, 128 << 24, f_l4_eq),
        ("keep_ov_2698", 0xE0000004, 0x8C3C0000, 0x93800000, 4, 4, 4 << 29, 4 << 29, f_udp),
        ("keep_ov_4115", 0xE0000004, 0x8C3C0000, 0xA3800000, 4, 4, 4 << 29, 4 << 29, f_udp),
        ("keep_ov_empty", 0xE0000004, 0x8C3C0000, 0x93800000, 4, 4, 0, 0, f_udp),
    ]
    out = {}
    for label, gcr, rfca, mode, cbs, pbs, cts, pts, frame in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(PL_P36_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 8)
        s.w32(fman.fm(PL + 0x000), gcr, be=True)
        flmc_pre = s.r32(fman.fm(PL + 0x034), be=True)
        tpc_pre = s.r32(fman.fm(PL + 0x030), be=True)
        for off, val in _pl_profile(0x10, mode=mode, gnia=0x80000002, ynia=0x80000003, rnia=0x80000004,
                                    cir=0, pir=0, cbs=cbs, pbs=pbs, cts=cts, pts=pts):
            s.w32(fman.fm(PL + off), val, be=True)
            if off == 0x08C:
                s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x024), rfca, be=True)
        s.w32(fman.fm(base + 0x028), 0x00000001, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"policer_flmc_sten0_eqlen_keep_ov[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        rec = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
        flmc_post = s.r32(fman.fm(PL + 0x034), be=True)
        tpc_post = s.r32(fman.fm(PL + 0x030), be=True)
        s.w32(fman.fm(PL + 0x08C), 0xC0100000, be=True)
        s.poll32(fman.fm(PL + 0x08C), 1 << 31, 0, timeout_s=0.1, be=True, fatal=True)
        cts_post = s.r32(fman.fm(PL + 0x0B4), be=True)
        pts_post = s.r32(fman.fm(PL + 0x0B8), be=True)
        gpc = s.r32(fman.fm(PL + 0x0BC), be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"policer_flmc_sten0_eqlen_keep_ov[{label}] read")
        v = rec.value or [0, 0]
        out[label] = {
            "action": v[0], "fd_st": hex(v[1]),
            "d_flmc": (flmc_post.value - flmc_pre.value) & 0xFFFFFFFF,
            "d_tpc": (tpc_post.value - tpc_pre.value) & 0xFFFFFFFF,
            "cts_post": hex(cts_post.value), "pts_post": hex(pts_post.value), "gpc": gpc.value,
        }
    runner.check(
        "policer_flmc_sten0_eqlen_keep_ov: STEN=0 gates FLMC, offset==len meters 0, keep_override debits & clamps",
        out["flmc_sten0"]["d_flmc"] == 0 and out["flmc_sten0"]["fd_st"] == "0x8000104"
        and out["offset_eq_len"]["d_flmc"] == 0 and out["offset_eq_len"]["cts_post"] == "0x80000000"
        and out["keep_ov_2698"]["cts_post"] == "0x60000000" and out["keep_ov_2698"]["pts_post"] == "0x60000000"
        and out["keep_ov_4115"]["cts_post"] == "0x60000000" and out["keep_ov_4115"]["pts_post"] == "0x80000000"
        and out["keep_ov_empty"]["cts_post"] == "0x0" and out["keep_ov_empty"]["pts_post"] == "0x0",
        str(out),
    )
    return out


def soft_parser_cross_hxs_and_case08(board, lib):
    """Soft Parser cross-HXS WR0/WR1/WO reset (ETH_HXS -> IPV4_HXS) and CASE1_DJ_WR_to_WR (0x0008)."""
    from fman_emu.parser import ETH_HXS, IPV4_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    f_v4 = dict(parser_frames())["ipv4-udp"]

    def pack_sp(entries):
        buf = bytearray(0x200)
        for seq, hw in entries:
            for k, w in enumerate(hw):
                buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
        return [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]

    ld_iv16 = lambda r=0: 0x0200 | (15 << 1) | r
    ld_iv32 = lambda r=0: 0x0200 | (31 << 1) | r
    ld_iv64 = lambda r=0: 0x0200 | (63 << 1) | r
    st_ra = lambda nbytes, end_byte, r=0: 0x2800 | ((nbytes - 1) << 8) | (end_byte << 1) | r
    st_iv_ra = lambda nbytes, end_byte: 0x0800 | ((nbytes - 1) << 7) | end_byte
    ld_fw4_wr0 = 0x8000 | (31 << 7) | (31 << 1) | 0
    seq1, seq2 = 0x20, 0x40
    eth_sp = [ld_iv32(0), 0x1122, 0x3344, ld_iv32(1), 0x5566, 0x7788, 0x0604, 0x1BFE]
    v4_sp_wr = [st_ra(2, 0x41, 0), st_ra(2, 0x43, 1), 0x1FFF]
    v4_sp_wo = [ld_fw4_wr0, st_ra(2, 0x41, 0), 0x1FFF]

    def make_case08(wr0_val):
        return [
            ld_iv16(0), wr0_val, ld_iv64(1), 0x4444, 0x3333, 0x2222, 0x1111,
            0x0008, seq1 + 10, seq1 + 13,
            st_iv_ra(2, 0x41), 0xBEE0, 0x1FFF,
            st_iv_ra(2, 0x41), 0xBEE1, 0x1FFF,
        ]

    cases = [
        ("cross_hxs_wr", [(seq1, eth_sp), (seq2, v4_sp_wr)], {ETH_HXS: seq1, IPV4_HXS: seq2}),
        ("cross_hxs_wo", [(seq1, eth_sp), (seq2, v4_sp_wo)], {ETH_HXS: seq1, IPV4_HXS: seq2}),
        ("case08_hit", [(seq1, make_case08(0x4444))], {IPV4_HXS: seq1}),
        ("case08_miss", [(seq1, make_case08(0x9999))], {IPV4_HXS: seq1}),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}
    for label, sp_entries, attach in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(SP_P39_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 8)
        s.wblock(fman.fm(0xC7000), pack_sp(sp_entries), be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        for hxs, pc in attach.items():
            cfg[2 * hxs] = SSA_EN | pc
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 1, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"soft_parser_cross_hxs_and_case08[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_v4)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        rec = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"soft_parser_cross_hxs_and_case08[{label}] read")
        v = rec.value or [0, 0]
        out[label] = {"fd_st": hex(v[0]), "ic10": hex(v[1])}
    runner.check(
        "soft_parser_cross_hxs_and_case08: WR/WO reset across HXSs and CASE1_DJ (0x0008)",
        out["cross_hxs_wr"]["ic10"] == "0x0" and out["cross_hxs_wo"]["ic10"] == "0x2e0bad"
        and out["case08_hit"]["ic10"] == "0xbee00bad" and out["case08_miss"]["ic10"] == "0xbee10bad",
        str(out),
    )
    return out


def keygen_rsv_ekfc_ht_pr_past_ippid(board, lib):
    """KeyGen EKFC bit 25 (LPID), reserved generic HT (DV), contiguous PR+IC[0x11:0x14], and IPPID under IP error."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    f_bad_ip = bytearray(f_udp)
    f_bad_ip[24] ^= 0xFF
    f_bad_ip = bytes(f_bad_ip)
    base = 0x80000 + RX_PARSE * 0x1000
    gec_rsv_ht = (1 << 31) | (2 << 29) | (3 << 24) | (0xFF << 16) | (0x55 << 8) | 0
    gec_pr_past = (1 << 31) | (2 << 29) | (3 << 24) | (0xFF << 16) | (0x20 << 8) | 0x1E
    kg_cases = [
        ("kg_rsv_ekfc", f_udp, _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0x00000040, fqb=0x1000, hc=0x000000FF, dv0=0xAABBCCDD)),
        ("kg_rsv_ht", f_udp, _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0, fqb=0x1000, hc=0x000000FF, gec0=gec_rsv_ht, dv0=0xAABBCCDD)),
        ("kg_pr_past_end", f_udp, _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0, fqb=0x1000, hc=0x000000FF, gec0=gec_pr_past, dv0=0xAABBCCDD)),
        ("kg_ippid_ok", f_udp, _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0x00000080, ekdv=0x00020000, fqb=0x1000, hc=0x000000FF, dv0=0x5A5A5A5A)),
        ("kg_ippid_iperr", f_bad_ip, _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0x00000080, ekdv=0x00020000, fqb=0x1000, hc=0x000000FF, dv0=0x5A5A5A5A)),
    ]
    out = {}
    for label, frame, kg_writes in kg_cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(P44_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 8)
        s.w32(fman.fm(KG + 0x000), 0x80000001, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480000, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_rsv_ekfc_ht_pr_past_ippid[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        rec = s.rblock(fman.fm(DATA + 0x200), 5, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_rsv_ekfc_ht_pr_past_ippid[{label}] read")
        v = rec.value or [0] * 5
        out[label] = {"fd_st": hex(v[1]), "ic10": hex(v[2]), "ic14": hex(v[3]), "key0": hex(v[4])}
    runner.check(
        "keygen_rsv_ekfc_ht_pr_past_ippid: EKFC25=LPID, rsv HT=DV, PR+IC contiguous, IPPID IP err=DV",
        out["kg_rsv_ekfc"]["key0"] == "0x10000000" and out["kg_rsv_ekfc"]["ic10"] == "0x10ef"
        and out["kg_rsv_ht"]["key0"] == "0xaabbccdd" and out["kg_rsv_ht"]["ic10"] == "0x10c5"
        and out["kg_pr_past_end"]["key0"] == "0x222a000b" and out["kg_pr_past_end"]["ic10"] == "0x106e"
        and out["kg_ippid_ok"]["key0"] == "0x11000000"
        and out["kg_ippid_iperr"]["key0"] == "0x5a000000",
        str(out),
    )
    return out


CORE_P58_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 test_entry {{encoding=b7}}
{BOOT}
test_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    memw.read.s0 0x1, r23, 0x100
    or32 r1, r1, r1 {{publish}}
    cbrz14 run_once
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
run_once:
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
    task.pram_stage.read r7
    memw.write.s0 0x7, r23, 0x200
    add32 r8, r26, r31
    memw.write.s0 0x8, r23, 0x230
    ld.sm 0x2, 0x1, r23, 0x301
    memw.write.s0 0x1, r23, 0x204
{_const(2, 0xAABBCCDD)}    st.sm 0x2, 0x2, r23, 0x301
{_const(5, 0x12345678)}{_const(6, 0xAABBCC00)}    li16 r1, 0
    or32 r1, r1, r1 {{publish}}
    .word 0x{0xFB000000 | (5 << 16) | (6 << 11) | (0 << 9):08x}
    memw.write.s0 0x6, r23, 0x208
    li16 r4, 1
    cbrz14 z_nz
    li16 r4, 2
z_nz:
    memw.write.s0 0x4, r23, 0x20c
    .word 0x{0xFB000000 | (5 << 16) | (6 << 11) | (1 << 9):08x}
    memw.write.s0 0x6, r23, 0x210
    .word 0x{0xFB000000 | (5 << 16) | (6 << 11) | (2 << 9):08x}
    memw.write.s0 0x6, r23, 0x214
    .word 0x{0xFB000000 | (5 << 16) | (6 << 11) | (3 << 9):08x}
    memw.write.s0 0x6, r23, 0x218
    dma.count 0x10
{_const(27, GBL)}    li16 r10, 0
{_const(11, 0x81000000)}    dma.status r10, r23, 0x220
    wait.cont d1
d1:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(27, GBL)}    li16 r10, 0
{_const(11, 0x81000008)}    dma.status r10, r23, 0x224
    wait.cont d2
d2:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(27, GBL)}    li16 r10, 0
{_const(11, 0x81000040)}    dma.status r10, r23, 0x228
    wait.cont d3
d3:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(9, 0x20000000 | DATA)}    li16 r8, 3
    csum.init
    csum.setup
    csum.accum r8, r9, 0x320
    csum.result r12
    memw.write.s0 0xc, r23, 0x22c
    li16 r1, 2
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def core_ldsm_framewin_dmast_pram_csum(board, lib):
    """Core initial task.pram_stage.read==IC, ld.sm/st.sm aligned under MA=1, framewin.fb publish, dma.status +8, csum hi-byte."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P58_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    s.w32(fman.fm(DATA + 0x300), 0x11223344, be=True)
    s.w32(fman.fm(DATA + 0x304), 0x55667788, be=True)
    s.w32(fman.fm(DATA + 0x320), 0x01020304, be=True)
    s.w32(0x81000000, 0xCAFEBABE, be=True)
    s.w32(0x81000008, 0xDEADBEEF, be=True)
    s.w32(0x81000040, 0x13579BDF, be=True)
    s.w32(fman.fm(0xC3004), fman.prc(3), be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    s.w32(fman.fm(0x83008), 0, be=True)
    s.w32(fman.fm(0x8300C), 0x00030003, be=True)
    s.w32(fman.fm(0x83010), 1, be=True)
    s.w32(fman.fm(0x83018), 0x000C0000, be=True)
    s.w32(fman.fm(0x83000), 0x80000000, be=True)
    s.poll32(fman.fm(DATA + 0x100), 0xFFFFFFFF, 2, timeout_s=0.2, be=True, fatal=True)
    res = s.rblock(fman.fm(DATA + 0x200), 13, be=True)
    mem_after = s.rblock(fman.fm(DATA + 0x300), 2, be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    h = board.run(s)
    runner.expect_ok(h, "core_ldsm_framewin_dmast_pram_csum")
    v = res.value or [0] * 13
    m = mem_after.value or [0, 0]
    out = {
        "pram_eq_ic": v[0] == v[12],
        "ldsm_ma1": hex(v[1]),
        "stsm_ma1": [hex(m[0]), hex(m[1])],
        "fw_sel": [hex(v[2]), hex(v[4]), hex(v[5]), hex(v[6])],
        "fw_z_kept": v[3],
        "dma_st": [hex(v[8]), hex(v[9]), hex(v[10])],
        "csum_hi": hex(v[11]),
    }
    runner.check(
        "core_ldsm_framewin_dmast_pram_csum: pram==IC, ld.sm aligned, framewin keeps Z, dma.status +8, csum 24b",
        out["pram_eq_ic"] and out["ldsm_ma1"] == "0x11223344" and out["stsm_ma1"] == ["0xaabbccdd", "0x55667788"]
        and out["fw_sel"] == ["0xaabbcc78", "0xaabbcc12", "0xaabbcc34", "0xaabbcc56"]
        and out["fw_z_kept"] == 1
        and out["dma_st"] == ["0x20000000", "0x0", "0x20000040"] and out["csum_hi"] == "0x406",
        str(out),
    )
    return out


BMI_P59_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 rx_rec {{encoding=b7}}
    xfer14 cont_entry {{encoding=b7}}
{BOOT}
rx_rec:
    lihi16 r23, 0x{DATA >> 16:x}
    frame.base r1
    memw.write.s0 0x1, r23, 0x200
    memw.read.s0 0x1, r26, 0x0c
    memw.write.s0 0x1, r23, 0x204
    memw.read.s0 0x1, r26, 0x30
    memw.write.s0 0x1, r23, 0x208
    memw.read.s0 0x1, r26, 0x38
    memw.write.s0 0x1, r23, 0x20c
    memw.read.s0 0x1, r26, 0x3c
    memw.write.s0 0x1, r23, 0x210
    add32 r1, r26, r31
    memw.write.s0 0x1, r23, 0x214
    task.info r1
    memw.write.s0 0x1, r23, 0x218
    memw.read.s0 0x2, r23, 0x108
    or32 r2, r2, r2 {{publish}}
    cbrz14 no_nl
    li16 r3, 0x10
    frame.icad_a2_ops.set r3, r3
no_nl:
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch

cont_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    add32 r1, r26, r31
    memw.write.s0 0x1, r23, 0x220
    task.info r1
    memw.write.s0 0x1, r23, 0x224
    li16 r3, 0
    frame.icad_a2_ops.set r3, r3
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x104
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def bmi_fdcs_rim_fof_and_cont_nl(board, lib):
    """BMI FMBM_RFNE[FDCS] all 8 bits, FMBM_RIM[FOF] margin+parse trim, and continuous mode ICAD[NL] -> FMBM_RCMNE."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("rfne_fdcs", 0xA5440000, 0, 0),
        ("rim_fof1", 0x00440000, 0x10000000, 0),
        ("cont_nl", 0x00440000, 0, 1),
    ]
    out = {}
    for label, rfne, rim, use_nl in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(BMI_P59_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        s.w32(fman.fm(DATA + 0x104), 0, be=True)
        s.w32(fman.fm(DATA + 0x108), use_nl, be=True)
        for off in range(0x200, 0x228, 4):
            s.w32(fman.fm(DATA + off), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 8)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x018), rim, be=True)
        s.w32(fman.fm(base + 0x020), rfne, be=True)
        s.w32(fman.fm(base + 0x028), 1, be=True)
        s.w32(fman.fm(base + 0x07C), 2, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"bmi_fdcs_rim_fof_and_cont_nl[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=250, gap_ms=30)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        d1 = s.r32(fman.fm(DATA + 0x100), be=True)
        d2 = s.r32(fman.fm(DATA + 0x104), be=True)
        rec = s.rblock(fman.fm(DATA + 0x200), 10, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"bmi_fdcs_rim_fof_and_cont_nl[{label}] read")
        v = rec.value or [0] * 10
        out[label] = {
            "rx_done": d1.value, "cont_done": d2.value,
            "r28_hi_lo": hex(v[0] & 0xFF0000FF), "fd_st": hex(v[1]),
            "pr4": hex(v[2]), "pr6": hex(v[3]), "pr7": hex(v[4]),
            "same_ic": (v[5] == v[8]) if use_nl else None,
            "same_tnum": ((v[6] & 0xFF) == (v[9] & 0xFF)) if use_nl else None,
        }
    runner.check(
        "bmi_fdcs_rim_fof_and_cont_nl: FDCS 0xA5, RIM FOF=1 r28/PHE, continuous mode NL keeps IC+TNUM",
        out["rfne_fdcs"]["fd_st"] == "0xa5000004"
        and out["rim_fof1"]["r28_hi_lo"] == "0x10000022" and out["rim_fof1"]["fd_st"] == "0x20"
        and out["cont_nl"]["cont_done"] == 1 and out["cont_nl"]["same_ic"] and out["cont_nl"]["same_tnum"],
        str(out),
    )
    return out


def board_memac_hashtable_and_ovr_crc_fwd(board, lib):
    """mEMAC HASHTABLE_CTRL (0x02C) 6-bit byte-parity multicast hash filter under PROMIS=0 and oversized CRC_FWD=1."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    f80 = f_udp + bytes(20)
    m1 = b"\x01\x00\x5e\x00\x00\x01" + f_udp[6:]   # hash = 37
    m2 = b"\x01\x00\x5e\x00\x00\x02" + f_udp[6:]   # hash = 37
    m3 = b"\x33\x33\x00\x00\x00\x01" + f_udp[6:]   # hash = 32
    base = 0x80000 + RX_PARSE * 0x1000
    cases = [
        ("m1_b37_hit", 0x00000003, 0x600, [0x100 | 37], m1),
        ("m2_b37_hit", 0x00000003, 0x600, [0x100 | 37], m2),
        ("m3_b37_miss", 0x00000003, 0x600, [0x100 | 37], m3),
        ("m1_b37_cleared", 0x00000003, 0x600, [0x100 | 37, 37], m1),
        ("oversized_crc_fwd", 0x00000053, 70, [], f80),
    ]
    out = {}
    for label, cmd_cfg, maxfrm, ht_writes, frame in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(MAC_P49_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        s.w32(fman.fm(DATA + 0x200), 0, be=True)
        s.w32(fman.fm(DATA + 0x204), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 8)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        s.w32(fman.fm(MAC9 + 0x00C), 0x11223344, be=True)
        s.w32(fman.fm(MAC9 + 0x010), 0x00005566, be=True)
        s.w32(fman.fm(MAC9 + 0x014), maxfrm, be=True)
        for v in ht_writes:
            s.w32(fman.fm(MAC9 + 0x02C), v, be=True)
        s.w32(fman.fm(MAC9 + 0x008), cmd_cfg, be=True)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 1, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"board_memac_hashtable_and_ovr_crc_fwd[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", frame)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        cnt = s.r32(fman.fm(DATA + 0x100), be=True)
        rec = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"board_memac_hashtable_and_ovr_crc_fwd[{label}] read")
        v = rec.value or [0, 0]
        out[label] = {"rx_cnt": cnt.value, "fd_len": v[0] & 0xFFFFF, "fd_st": hex(v[1])}
    runner.check(
        "board_memac_hashtable_and_ovr_crc_fwd: HASHTABLE_CTRL 0x02C hit/miss/clear and oversized CRC_FWD=1",
        out["m1_b37_hit"]["rx_cnt"] == 1 and out["m2_b37_hit"]["rx_cnt"] == 1
        and out["m3_b37_miss"]["rx_cnt"] == 0 and out["m1_b37_cleared"]["rx_cnt"] == 0
        and out["oversized_crc_fwd"]["fd_len"] == 68 and out["oversized_crc_fwd"]["fd_st"] == "0x40000",
        str(out),
    )
    return out


def keygen_ekfc_26_28_and_ht30_wrap(board, lib):
    """KeyGen reserved EKFC bits 26..28 (LPID 1B) and generic HT=0x30 masking EO to 4 bits + 0x10."""
    runner, fman = lib.runner, lib.fman
    f_udp = dict(parser_frames())["ipv4-udp"]
    base = 0x80000 + RX_PARSE * 0x1000
    gec_ht30_10 = (1 << 31) | (2 << 29) | (2 << 24) | (0xFF << 16) | (0x30 << 8) | 0x10
    gec_ht30_1f = (1 << 31) | (2 << 29) | (0 << 24) | (0xFF << 16) | (0x30 << 8) | 0x1F
    kg_cases = [
        ("kg_ekfc_b26", _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0x00000020, fqb=0x1000, hc=0x000000FF, dv0=0xAABBCCDD)),
        ("kg_ekfc_b27", _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0x00000010, fqb=0x1000, hc=0x000000FF, dv0=0xAABBCCDD)),
        ("kg_ekfc_b28", _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0x00000008, fqb=0x1000, hc=0x000000FF, dv0=0xAABBCCDD)),
        ("kg_ht30_eo10", _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0, fqb=0x1000, hc=0x000000FF, gec0=gec_ht30_10, dv0=0xAABBCCDD)),
        ("kg_ht30_eo1f", _kg_partition(0x80000000, 0) + _kg_plans(0, [0xFFFFFFFF] * 8)
         + _kg_scheme(0, mode=0x80000001, ekfc=0, fqb=0x1000, hc=0x000000FF, gec0=gec_ht30_1f, dv0=0xAABBCCDD)),
    ]
    out = {}
    for label, kg_writes in kg_cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(P44_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 8)
        s.w32(fman.fm(KG + 0x000), 0x80000001, be=True)
        for off, val in kg_writes:
            s.w32(fman.fm(KG + off), val, be=True)
            if off == 0x1FC:
                s.poll32(fman.fm(KG + 0x1FC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        s.wblock(port_mem, [0] * 32, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 0x00480000, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"keygen_ekfc_26_28_and_ht30_wrap[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_udp)], listen_ms=200, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        rec = s.rblock(fman.fm(DATA + 0x200), 5, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"keygen_ekfc_26_28_and_ht30_wrap[{label}] read")
        v = rec.value or [0] * 5
        out[label] = {"fd_st": hex(v[1]), "ic10": hex(v[2]), "key0": hex(v[4])}
    runner.check(
        "keygen_ekfc_26_28_and_ht30_wrap: EKFC 26..28=LPID and HT=0x30 EO wraps 4-bit + 0x10",
        out["kg_ekfc_b26"]["key0"] == "0x10000000" and out["kg_ekfc_b27"]["key0"] == "0x10000000"
        and out["kg_ekfc_b28"]["key0"] == "0x10000000"
        and out["kg_ht30_eo10"]["key0"] == "0xffff1700" and out["kg_ht30_eo1f"]["key0"] == "0x2a000000",
        str(out),
    )
    return out


def soft_parser_case10_and_pa_neg(board, lib):
    """Soft Parser CASE2_DJ_WR_to_WR (0x0010) and zero-padded negative-start PA load."""
    from fman_emu.parser import IPV4_HXS, SSA_EN
    runner, fman = lib.runner, lib.fman
    f_v4 = dict(parser_frames())["ipv4-udp"]

    def pack_sp(seq, hw):
        buf = bytearray(0x200)
        for k, w in enumerate(hw):
            buf[2 * (seq + k):2 * (seq + k) + 2] = w.to_bytes(2, "big")
        return [int.from_bytes(buf[4 * i:4 * i + 4], "big") for i in range(len(buf) // 4)]

    ld_iv16 = lambda r=0: 0x0200 | (15 << 1) | r
    ld_iv64 = lambda r=0: 0x0200 | (63 << 1) | r
    st_ra = lambda nbytes, end_byte, r=0: 0x2800 | ((nbytes - 1) << 8) | (end_byte << 1) | r
    st_iv_ra = lambda nbytes, end_byte: 0x0800 | ((nbytes - 1) << 7) | end_byte
    ld_pa_neg = 0x1000 | (1 << 4) | (3 << 1) | 0
    seq = 0x20

    def make_case10(wr0_val):
        return [
            ld_iv16(0), wr0_val, ld_iv64(1), 0x4444, 0x3333, 0x2222, 0x1111,
            0x0010, seq + 11, seq + 14, seq + 17,
            st_iv_ra(2, 0x41), 0xBEE0, 0x1FFF,
            st_iv_ra(2, 0x41), 0xBEE1, 0x1FFF,
            st_iv_ra(2, 0x41), 0xBEE2, 0x1FFF,
        ]

    cases = [
        ("sp_pa_neg", [ld_pa_neg, st_ra(4, 0x43, 0), 0x1FFF]),
        ("c10_hit0", make_case10(0x4444)),
        ("c10_hit1", make_case10(0x3333)),
        ("c10_dj", make_case10(0x9999)),
    ]
    base = 0x80000 + RX_PARSE * 0x1000
    out = {}
    for label, sp_hw in cases:
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        fman.fman_reset(s)
        fman.iram_load(s, words_of(SP_P39_IMAGE))
        s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
        s.w32(fman.fm(DATA + 0x100), 0, be=True)
        fman.bman_init(s)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)
        s.bm_fill(fman.BP_CE, fman.BP_CI, BPID, PR_POOL_BASE, 2048, 8)
        s.w32(fman.fm(0xC7800), 0xCAFEBABE, be=True)
        s.wblock(fman.fm(0xC7000), pack_sp(seq, sp_hw), be=True)
        port_mem, pcac = fman.fm(base + 0x800), fman.fm(base + 0xBF8)
        s.w32(fman.fm(0xC7844), 1, be=True)
        s.w32(pcac, 1, be=True)
        s.poll32(pcac, 0x100, 0, timeout_s=0.1, be=True, fatal=True)
        cfg = [0] * 32
        cfg[2 * IPV4_HXS] = SSA_EN | seq
        s.wblock(port_mem, cfg, be=True)
        s.w32(pcac, 0, be=True)
        _pr_link_up(s, fman)
        _pr_rx_port(s, fman)
        s.w32(fman.fm(base + 0x000), 0, be=True)
        s.w32(fman.fm(base + 0x028), 1, be=True)
        s.w32(fman.fm(base + 0x000), 0x80000000, be=True)
        h = board.run(s)
        runner.expect_ok(h, f"soft_parser_case10_and_pa_neg[{label}] rig")
        if not h.get("dry"):
            send = getattr(board, "lab_frames", None) or runner.lab_frames
            send([("lan", f_v4)], listen_ms=150, gap_ms=20)
        s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
        rec = s.rblock(fman.fm(DATA + 0x200), 2, be=True)
        _pr_down(s, fman)
        s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
        h2 = board.run(s)
        runner.expect_ok(h2, f"soft_parser_case10_and_pa_neg[{label}] read")
        v = rec.value or [0, 0]
        out[label] = {"fd_st": hex(v[0]), "ic10": hex(v[1])}
    runner.check(
        "soft_parser_case10_and_pa_neg: CASE2_DJ (0x0010) and zero-padded PA neg slice",
        out["sp_pa_neg"]["ic10"] == "0xcafe"
        and out["c10_hit0"]["ic10"] == "0xbee00bad"
        and out["c10_hit1"]["ic10"] == "0xbee10bad"
        and out["c10_dj"]["ic10"] == "0xbee20bad",
        str(out),
    )
    return out


def bman_rcr_8buf_and_preinit(board, lib):
    """BMan Portal 5 RCR: initial pi=8 (vb=0x80), pre-CFG write ignored, raw_count=8 releases 8, raw_count=0 releases 0, wrap."""
    runner, fman = lib.runner, lib.fman
    content = fman.BMAN + fman.B_POOL_CONTENT + 4 * BPID
    p5_ce, p5_ci = fman.BP_CE + 0x50000, fman.BP_CI + 0x50000
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.bman_init(s)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=4096)

    def write_rcr(slot, verb, addrs):
        entry = p5_ce + 0x1000 + 64 * slot
        for k, a in enumerate(addrs):
            if k > 0:
                s.w32(entry + 8 * k, (a >> 32) & 0xFFFF, be=True)
            s.w32(entry + 8 * k + 4, a & 0xFFFFFFFF, be=True)
        a0 = addrs[0]
        s.w32(entry, (verb << 24) | (BPID << 16) | ((a0 >> 32) & 0xFFFF), be=True)
        s.dc(entry, 64, "civac")

    pi_init = s.r32(p5_ci + 0x3000, be=True)
    # 1. With P_CFG = 0 (not valid-bit mode), writing RCR slot 0 does not consume
    s.w32(p5_ci + fman.P_CFG, 0, be=True)
    write_rcr(0, 0xA1, [BUFFERS + 0x10000])
    s.delay(0.001)
    n_pre_cfg = s.r32(content, be=True)

    # 2. Enable valid-bit mode (P_CFG = 2) -> immediately consumes slot 0's pending 0xA1 (1 buffer)!
    s.w32(p5_ci + fman.P_CFG, 2, be=True)
    s.delay(0.001)
    n_on_cfg = s.r32(content, be=True)
    # Slot 1: verb 0xA8 (raw_count=8 -> 8 buffers); Slot 2: verb 0xA0 (raw_count=0 -> 0 buffers, advances PI)
    write_rcr(1, 0xA8, [BUFFERS + 0x1000 * k for k in range(8)])
    s.delay(0.001)
    n_after_8 = s.r32(content, be=True)
    write_rcr(2, 0xA0, [BUFFERS + 0x1000 * (8 + k) for k in range(8)])
    s.delay(0.001)
    n_after_0 = s.r32(content, be=True)
    pi_after_0 = s.r32(p5_ci + 0x3000, be=True)

    # 3. Complete 16 total RCR entries (slots 3..7 vb=0x80, slots 0..7 vb=0x00) -> 1 + 8 + 0 + 5 + 8 = 22 buffers;
    #    leaves Portal 5 back at rcr_ci=0, rcr_vb=0x80 (pi=8) for idempotency!
    for slot in range(3, 8):
        write_rcr(slot, 0xA1, [BUFFERS + 0x1000 * (16 + slot)])
    for slot in range(8):
        write_rcr(slot, 0x21, [BUFFERS + 0x1000 * (24 + slot)])
    s.delay(0.001)
    n_after_wrap = s.r32(content, be=True)
    pi_end = s.r32(p5_ci + 0x3000, be=True)
    s.bm_drain(fman.BP_CE, fman.BP_CI, BPID, max_count=64)
    n_drained = s.r32(content, be=True)
    h = board.run(s)
    runner.expect_ok(h, "bman_rcr_8buf_and_preinit")
    out = {
        "pi_init": pi_init.value,
        "n_pre_cfg": n_pre_cfg.value,
        "n_on_cfg": n_on_cfg.value,
        "n_after_8": n_after_8.value,
        "n_after_0": n_after_0.value,
        "pi_after_0": pi_after_0.value,
        "n_after_wrap": n_after_wrap.value,
        "pi_end": pi_end.value,
        "n_drained": n_drained.value,
    }
    runner.check(
        "bman_rcr_8buf_and_preinit: pi=8, pre-cfg=0, on-cfg=1, raw8=9, raw0=9(pi=11), wrap=22(pi=8)",
        out["pi_init"] == 8 and out["n_pre_cfg"] == 0 and out["n_on_cfg"] == 1
        and out["n_after_8"] == 9 and out["n_after_0"] == 9 and out["pi_after_0"] == 11
        and out["n_after_wrap"] == 22 and out["pi_end"] == 8 and out["n_drained"] == 0,
        str(out),
    )
    return out


def _p64_p32(label, setup, insn, out_off):
    lines = ["    li16 r6, 0", "    or32 r6, r6, r6 {publish}", f"    {setup}", f"    {insn}", "    li16 r10, 0"]
    for b in range(32):
        lines.append(f"    brbitclr14 r31, {b}, {label}_c{b}")
        lines.append(_const(7, 1 << b).rstrip())
        lines.append("    or32 r10, r10, r7")
        lines.append(f"{label}_c{b}:")
    lines.append(f"    memw.write.s0 0xa, r23, {out_off:#x}")
    return "\n".join(lines) + "\n"


CORE_P64_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 test_entry {{encoding=b7}}
{BOOT}
test_entry:
    lihi16 r23, 0x{DATA >> 16:x}
    li16 r5, 0
{_p64_p32("r0",  "lihi16 r5, 0xffff\n    ori16 r5, 0xffff", "or32 r31, r5, r5", 0x200)}
{_p64_p32("r1",  "li16 r5, 0",                              "and32 r31, r31, r5", 0x204)}
{_p64_p32("r2",  "lihi16 r5, 0x8000",                       "or32 r31, r31, r5", 0x208)}
{_p64_p32("r3",  "lihi16 r5, 0x4000",                       "andn32 r31, r31, r5", 0x20c)}
{_p64_p32("r4",  "lihi16 r5, 0xc000",                       "xor32 r31, r31, r5", 0x210)}
{_p64_p32("r5",  _const(5, 0x7FFFFFFF).strip() + "\n    li16 r6, 1\n    add32 r6, r5, r6 {publish}\n    " + _const(5, 0x00400000).strip(), "andn32 r31, r31, r5\n    li16 r6, 0\n    or32 r6, r6, r6 {publish}", 0x214)}
{_p64_p32("r6",  "li16 r5, 0",                              "or32 r31, r31, r5 {publish}", 0x218)}
{_p64_p32("r7",  "li16 r5, 0",                              "or32 r31, r5 {discard, publish, raw10_6=31}", 0x21c)}
{_p64_p32("r8",  "lihi16 r5, 0xffff\n    ori16 r5, 0xffff", "and32 r31, r31, r5 {publish}", 0x220)}
{_p64_p32("r9",  "lihi16 r5, 0xffff\n    ori16 r5, 0xffff", "andn32 r31, r31, r5 {publish}", 0x224)}
{_p64_p32("r10", _const(5, 0x5D080001).strip(),             "xor32 r31, r31, r5 {publish}", 0x228)}
{_p64_p32("r11", "li16 r5, 0",                              "add32 r31, r31, r5 {publish}", 0x22c)}
{_p64_p32("r12", "lihi16 r5, 0x4000",                       "add32 r31, r5, r5", 0x230)}
{_p64_p32("r13", "nop",                                     "bset32 r31, r31, 31", 0x234)}
{_p64_p32("r14", "nop",                                     "bclr32 r31, r31, 0 {publish}", 0x238)}
{_p64_p32("r15", "li16 r5, 0x0080",                         "or32 r31, r5, r5 {bswap}", 0x23c)}
{_p64_p32("r16", "nop",                                     "orhi16 r31, 0x8000", 0x240)}
{_p64_p32("r17", "nop",                                     "andhi16 r31, 0xffff {publish}", 0x244)}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def core_r31_alu_publish(board, lib):
    """Core r31 status register: packed 32-bit read on bitwise a==31,c==31 / imm16 / bitops, and
    direct status-register writeback (including clearing sticky overflow p9)."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P64_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    s.w32(fman.fm(0xC3004), fman.prc(3), be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    s.w32(fman.fm(0x83008), 0, be=True)
    s.w32(fman.fm(0x8300C), 0x00030003, be=True)
    s.w32(fman.fm(0x83010), 1, be=True)
    s.w32(fman.fm(0x83000), 0x80000000, be=True)
    s.poll32(fman.fm(DATA + 0x100), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    res = s.rblock(fman.fm(DATA + 0x200), 18, be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    h = board.run(s)
    runner.expect_ok(h, "core_r31_alu_publish")
    v = res.value or [0] * 18
    names = [
        "wr_all_1s", "wr_all_0s", "or_set_p0", "andn_clr_p1", "xor_tog_p0p1", "sticky_ov_clr",
        "or_pub_0", "or_disc_c31", "and_pub_ff", "andn_pub_ff", "xor_pub_sr", "add_pub_0",
        "add_nopub_r31", "bset_nopub_31", "bclr_pub_0", "or_bswap_nopub", "orhi16_nopub", "andhi16_pub",
    ]
    out = {k: f"0x{val:08x}" for k, val in zip(names, v)}
    want = [
        0xFFFFFFFE, 0x00000000, 0xDD080000, 0x1D080000, 0x9D080000, 0x5D080000,
        0x000C0000, 0x000C0000, 0x000C0000, 0x5D080000, 0x5D080000, 0x5D080000,
        0x80000000, 0xDD080000, 0x0D080000, 0x00000080, 0xDD080080, 0x0D080000,
    ]
    runner.check(
        "core_r31_alu_publish: r31 packed status register read/write and sticky-overflow clear",
        v == want,
        str(out),
    )
    return out


def _p66_case(label, setup, insn, out_off):
    lines = [
        "    li16 r8, 0",
        "    and32 r31, r31, r8",
        "    or32 r8, r8, r8 {publish}",
        "    li16 r7, 0",
        f"    {setup}",
        f"    {insn}",
        "    li16 r10, 0",
    ]
    for p in range(16):
        lines.append(f"    brbitclr14 r31, {31 - p}, {label}_p{p}")
        lines.append(f"    ori16 r10, 0x{1 << p:x}")
        lines.append(f"{label}_p{p}:")
    lines.append(f"    memw.write.s0 0x7, r23, {out_off:#x}")
    lines.append(f"    memw.write.s0 0xa, r23, {out_off + 4:#x}")
    return "\n".join(lines) + "\n"


CORE_P66_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 test_entry {{encoding=b7}}
{BOOT}
test_entry:
    lihi16 r23, 0x{DATA >> 16:x}
{_p66_case("s0",  _const(5, 0x7FFFFFFF).strip() + "\n    li16 r6, 1",      "add32 r7, r5, r6 {publish, bitrev8}", 0x200)}
{_p66_case("s1",  "li16 r5, 0\n    lihi16 r6, 0x8000",                     "sub32 r7, r5, r6 {publish, bswap}",   0x208)}
{_p66_case("s2",  _const(5, 0x80000001).strip() + "\n    li16 r6, 1",      "andn32 r7, r5, r6 {publish, lsr1}",   0x210)}
{_p66_case("s3",  _const(5, 0x00800001).strip(),                           "clzclear32 r5, r7 {raw20_16=0}",      0x218)}
{_p66_case("s4",  "nop",                                                   "not32 r31",                           0x220)}
{_p66_case("s5",  "lihi16 r5, 0x7fff\n    ori16 r5, 0xffff",               "not32 r31, r5",                       0x228)}
{_p66_case("s6",  "lihi16 r5, 0x7fff\n    ori16 r5, 0xffff",               "not32 r31, r5 {encoding=f64}",        0x230)}
{_p66_case("s7",  "lihi16 r5, 0x4000",                                     "lsl32 r31, r5, 1",                    0x238)}
{_p66_case("s8",  "lihi16 r5, 0x8000",                                     "select32 r31, r31, r5 {select=p0}",   0x240)}
{_p66_case("s9",  "lihi16 r5, 0x8000",                                     "select32 r31, r31, r5 {select=!p0}",  0x248)}
{_p66_case("s10", "lihi16 r5, 0x8000\n    li16 r6, 0x0080",                "merge32 r31, r5, r6, 0, 16",          0x250)}
{_p66_case("s11", "lihi16 r5, 0x8000",                                     "rotmask32 r31, r5, 0, 0, 16",         0x258)}
{_p66_case("s12", "li16 r5, 0x0001",                                       "clz32 r31, r5",                       0x260)}
{_p66_case("s13", "nop",                                                   "orlane8 r31, r31, 0, 0x80",           0x268)}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def core_isa_r31_p15_clzclear(board, lib):
    """Core ISA sweep: pre-transform p15 (0x80000000), clzclear32 128*clz, not32 EE4/DDDF/F64 on r31,
    and c-dest vs b-dest r31 writeback."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P66_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    s.w32(fman.fm(0xC3004), fman.prc(3), be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    s.w32(fman.fm(0x83008), 0, be=True)
    s.w32(fman.fm(0x8300C), 0x00030003, be=True)
    s.w32(fman.fm(0x83010), 1, be=True)
    s.w32(fman.fm(0x83000), 0x80000000, be=True)
    s.poll32(fman.fm(DATA + 0x100), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    res = s.rblock(fman.fm(DATA + 0x200), 28, be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    h = board.run(s)
    runner.expect_ok(h, "core_isa_r31_p15_clzclear")
    v = res.value or [0] * 28
    names = [
        "add_bitrev8_ov", "sub_bswap_neg", "andn_lsr1", "clzclear_1", "not_ee4_r31", "not_dddf_r31",
        "not_f64_r31", "lsl_r31_r5", "select_r31_f", "select_r31_t", "merge32_r31", "rotmask_r31",
        "clz32_r31", "orlane8_r31",
    ]
    out = {k: [f"0x{v[2*idx]:08x}", f"0x{v[2*idx+1]:04x}"] for idx, k in enumerate(names)}
    runner.check(
        "core_isa_r31_p15_clzclear: p15 pre-transform, clzclear32 128*clz, not32/shift/bitfield r31",
        out["add_bitrev8_ov"] == ["0x01000000", "0x93b0"]
        and out["sub_bswap_neg"] == ["0x00000080", "0x9311"]
        and out["andn_lsr1"] == ["0x40000000", "0x90b0"]
        and out["clzclear_1"] == ["0x00000400", "0x10ba"]
        and out["not_ee4_r31"] == ["0x00000000", "0xef45"]
        and out["not_dddf_r31"] == ["0x00000000", "0x10bb"]
        and out["not_f64_r31"] == ["0x00000000", "0x10ba"]
        and out["lsl_r31_r5"] == ["0x00000000", "0x0001"]
        and out["select_r31_f"] == ["0x00000000", "0x0001"]
        and out["select_r31_t"] == ["0x00000000", "0x0000"]
        and out["merge32_r31"] == ["0x00000000", "0x0001"]
        and out["rotmask_r31"] == ["0x00000000", "0x0001"]
        and out["clz32_r31"] == ["0x00000000", "0x0000"]
        and out["orlane8_r31"] == ["0x00000000", "0x10ba"],
        str(out),
    )
    return out


CORE_P67_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 test_entry {{encoding=b7}}
{BOOT}
test_entry:
    lihi16 r23, 0x{DATA >> 16:x}
{_p66_case("g0", _const(5, 0x80000000).strip() + "\n    li16 r6, 1",      "sub32 r7, r5, r6 {publish, select=p0}", 0x200)}
{_p66_case("g1", "li16 r5, 0\n    li16 r6, 9",                            "sub32 r7, r5, r6 {publish, select=p0}", 0x208)}
{_p66_case("g2", _const(5, 0x80000000).strip() + "\n    memw.write.s0 0x5, r23, 0x180", "memw.readz 0x7, r23, 0x180", 0x210)}
{_p66_case("g3", _const(5, 0x80000000).strip() + "\n    or32 r5, r5, r5 {publish}\n    li16 r6, 1\n    memw.write.s0 0x6, r23, 0x180", "memw.readz 0x7, r23, 0x180", 0x218)}
{_p66_case("g4", _const(5, 0x80000000).strip() + "\n    memw.write.s0 0x5, r23, 0x180", "ld.sm.readz 0x7, r23, 0x180\n    st.sm 0x2, 0x7, r23, 0x180", 0x220)}
{_p66_case("g5", _const(5, 0x11223344).strip() + "\n    " + _const(7, 0xAABBCC00).strip(), ".word 0xfb053800", 0x228)}
{_p66_case("g6", _const(5, 0x11223344).strip() + "\n    " + _const(7, 0xAABBCC00).strip(), ".word 0xfb053a00", 0x230)}
{_p66_case("g7", _const(5, 0x11223344).strip() + "\n    " + _const(7, 0xAABBCC00).strip(), ".word 0xfb053c00", 0x238)}
{_p66_case("g8", _const(5, 0x11223344).strip() + "\n    " + _const(7, 0xAABBCC00).strip(), ".word 0xfb053e00", 0x240)}
{_p66_case("g9", "nop",                                                   "regpair.init r30", 0x248)}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def core_isa_sel_sub_and_memrz_p15(board, lib):
    """Core ISA sweep 2: sub32 {publish, select=pN} false path publishes logical flags (p10=p11=0),
    memw.readz and ld.sm.readz always clear p15 even for 0x80000000, framewin.fb selectors 0..3 on
    ordinary registers, and regpair.init r30 drops r31 write."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P67_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    s.w32(fman.fm(0xC3004), fman.prc(3), be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    s.w32(fman.fm(0x83008), 0, be=True)
    s.w32(fman.fm(0x8300C), 0x00030003, be=True)
    s.w32(fman.fm(0x83010), 1, be=True)
    s.w32(fman.fm(0x83000), 0x80000000, be=True)
    s.poll32(fman.fm(DATA + 0x100), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    res = s.rblock(fman.fm(DATA + 0x200), 20, be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    h = board.run(s)
    runner.expect_ok(h, "core_isa_sel_sub_and_memrz_p15")
    v = res.value or [0] * 20
    names = [
        "sub_sel_f_neg", "sub_sel_f_zero", "memw_rz_80m", "memw_rz_p15_in", "ldsm5_80m",
        "fw_sel0", "fw_sel1", "fw_sel2", "fw_sel3", "regpair_r30",
    ]
    out = {k: [f"0x{v[2*idx]:08x}", f"0x{v[2*idx+1]:04x}"] for idx, k in enumerate(names)}
    runner.check(
        "core_isa_sel_sub_and_memrz_p15: sub32 select false logical flags, mem*.readz/ld.sm.readz clear p15, framewin.fb",
        out["sub_sel_f_neg"] == ["0x80000000", "0x90bc"]
        and out["sub_sel_f_zero"] == ["0x00000000", "0x10ba"]
        and out["memw_rz_80m"] == ["0x80000000", "0x10bc"]
        and out["memw_rz_p15_in"] == ["0x00000001", "0x3010"]
        and out["ldsm5_80m"] == ["0x80000000", "0x10bc"]
        and out["fw_sel0"] == ["0xaabbcc44", "0x10ba"]
        and out["fw_sel1"] == ["0xaabbcc11", "0x10ba"]
        and out["fw_sel2"] == ["0xaabbcc22", "0x10ba"]
        and out["fw_sel3"] == ["0xaabbcc33", "0x10ba"]
        and out["regpair_r30"] == ["0x00000000", "0x10ba"],
        str(out),
    )
    return out


CORE_P68_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 test_entry {{encoding=b7}}
{BOOT}
test_entry:
    lihi16 r23, 0x{DATA >> 16:x}
{_p66_case("h0", _const(2, 0x80000000).strip(),                           ".word 0xd9ff10b8", 0x200)}
{_p66_case("h1", _const(5, 0xFFFFFFFF).strip() + "\n    li16 r6, 1\n    add32 r8, r5, r6 {publish}\n    li16 r2, 0", ".word 0xd9ff10b8", 0x208)}
{_p66_case("h2", "li16 r2, 5",                                            ".word 0xd9ff10b8", 0x210)}
{_p66_case("h3", "lihi16 r5, 0x8000",                                     "not32 r31, r31, r5 {publish, select=p0}", 0x218)}
{_p66_case("h4", "lihi16 r5, 0x8000",                                     "select32 r31, r5, r31 {publish, select=p0}", 0x220)}
{_p66_case("h5", "lihi16 r5, 0x8000",                                     "add32 r31, r31, r5 {publish, select=p0}", 0x228)}
{_p66_case("h6", "lihi16 r5, 0x8000",                                     "sub32 r31, r31, r5 {publish, select=p0}", 0x230)}
{_p66_case("h7", _const(5, 0xFFFFFFFF).strip(),                           "and32 r31, r5 {discard, publish, raw10_6=31}", 0x238)}
{_p66_case("h8", "nop",                                                   "lsl32 r31, 0 {discard, publish, raw10_6=31}", 0x240)}
{_p66_case("h9", _const(5, 0x12345678).strip() + "\n    memw.write.s0 0x5, r23, 0x180\n    or32 r6, r23, r23\n    addi16 r6, 0x184", "memw.read.s0 0x7, r6, -4", 0x248)}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def core_isa_test32_d78_d38_r31(board, lib):
    """Core ISA sweep 3: 0xD9FF10B8 (test32 r2) publishes full p0..p15, D78 not32 and D38 select32
    read packed r31 status word on a==31,c==31, while add32/sub32/lsl32 read 0."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P68_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    s.w32(fman.fm(0xC3004), fman.prc(3), be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    s.w32(fman.fm(0x83008), 0, be=True)
    s.w32(fman.fm(0x8300C), 0x00030003, be=True)
    s.w32(fman.fm(0x83010), 1, be=True)
    s.w32(fman.fm(0x83000), 0x80000000, be=True)
    s.poll32(fman.fm(DATA + 0x100), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    res = s.rblock(fman.fm(DATA + 0x200), 20, be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    h = board.run(s)
    runner.expect_ok(h, "core_isa_test32_d78_d38_r31")
    v = res.value or [0] * 20
    names = [
        "test32_80m", "test32_0_c1", "test32_5", "not_d78_r31_f", "sel32_r31_a31_f",
        "add_sel_r31_f", "sub_sel_r31_f", "and_disc_c31", "lsl_disc_c31", "memw_neg_disp",
    ]
    out = {k: [f"0x{v[2*idx]:08x}", f"0x{v[2*idx+1]:04x}"] for idx, k in enumerate(names)}
    runner.check(
        "core_isa_test32_d78_d38_r31: test32 full p0..p15, D78/D38 r31 status read, neg disp",
        out["test32_80m"] == ["0x00000000", "0x90bc"]
        and out["test32_0_c1"] == ["0x00000000", "0x10ba"]
        and out["test32_5"] == ["0x00000000", "0x3010"]
        and out["not_d78_r31_f"] == ["0x00000000", "0x3000"]
        and out["sel32_r31_a31_f"] == ["0x00000000", "0x3000"]
        and out["add_sel_r31_f"] == ["0x00000000", "0x10ba"]
        and out["sub_sel_r31_f"] == ["0x00000000", "0x10ba"]
        and out["and_disc_c31"] == ["0x00000000", "0x3000"]
        and out["lsl_disc_c31"] == ["0x00000000", "0x10ba"]
        and out["memw_neg_disp"] == ["0x12345678", "0x10ba"],
        str(out),
    )
    return out


CORE_P69_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 test_entry {{encoding=b7}}
{BOOT}
test_entry:
    lihi16 r23, 0x{DATA >> 16:x}
{_p66_case("i0",
    _const(5, 0x55667788).strip() + "\n    memw.write.s0 0x5, r23, 0x17c\n    " +
    _const(5, 0xAABBCCDD).strip() + "\n    or32 r6, r23, r23\n    addi16 r6, 0x97c\n    memw.write.s0 0x5, r6, 0\n    " +
    "or32 r6, r23, r23\n    addi16 r6, 0x180\n    csum.init\n    li16 r5, 3\n    csum.setup\n    csum.accum r5, r6, -4\n    csum.result r7",
    "nop", 0x200)}
{_p66_case("i1",
    _const(5, 0x12345678).strip() + "\n    memw.write.s0 0x5, r23, 0x180\n    " +
    _const(5, 0x00010001).strip() + "\n    memw.write.s0 0x5, r23, 0x184\n    " +
    "csum.init\n    li16 r5, 0x0103\n    csum.setup\n    csum.accum r5, r23, 0x180\n    csum.result r7",
    "nop", 0x208)}
{_p66_case("i2", _const(7, 0x00800001).strip(), "clzclear32 r7, r7 {raw20_16=0}", 0x210)}
{_p66_case("i3", "li16 r5, 0",                  "clzclear32 r5, r7 {raw20_16=0}", 0x218)}
{_p66_case("i4",
    _const(5, 0x12345678).strip() + "\n    memw.write.s0 0x5, r23, 0x180\n    " +
    _const(5, 0x00010001).strip() + "\n    memw.write.s0 0x5, r23, 0x184\n    " +
    "or32 r24, r23, r23\n    addi16 r24, 0x180\n    match.set_adbase r24, r24\n    " +
    "or32 r25, r23, r23\n    addi16 r25, 0x180\n    " +
    _const(8, 0x00010001).strip() + "\n    ccmatch.lookup 0x26, 0x8\n    keycmp.status r7",
    "nop", 0x220)}
{_p66_case("i5",
    _const(8, 0x99999999).strip() + "\n    ccmatch.lookup 0x26, 0x8\n    keycmp.status r7",
    "nop", 0x228)}
{_p66_case("i6", "nop", "bset32 r31, r31, 0 {publish, reverse, select=p0}", 0x230)}
{_p66_case("i7", "nop", "bset32 r31, r31, 0 {publish, reverse, select=!p0}", 0x238)}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def core_isa_csum_clzsame_lookup0(board, lib):
    """Core ISA sweep 4: csum.accum signed 11-bit disp and 8-bit length mask, clzclear32 same-reg
    precedence (cleared source wins), ccmatch.lookup entries=0 -> 256 entries (miss wraps to 0)."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P69_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    s.w32(fman.fm(0xC3004), fman.prc(3), be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    s.w32(fman.fm(0x83008), 0, be=True)
    s.w32(fman.fm(0x8300C), 0x00030003, be=True)
    s.w32(fman.fm(0x83010), 1, be=True)
    s.w32(fman.fm(0x83000), 0x80000000, be=True)
    s.poll32(fman.fm(DATA + 0x100), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    res = s.rblock(fman.fm(DATA + 0x200), 16, be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    h = board.run(s)
    runner.expect_ok(h, "core_isa_csum_clzsame_lookup0")
    v = res.value or [0] * 16
    names = [
        "csum_disp_7fc", "csum_len_0103", "clzclear_same", "clzclear_0",
        "lookup0_hit1", "lookup0_miss", "bset_d68_r31_f", "bset_d68_r31_t",
    ]
    out = {k: [f"0x{v[2*idx]:08x}", f"0x{v[2*idx+1]:04x}"] for idx, k in enumerate(names)}
    runner.check(
        "core_isa_csum_clzsame_lookup0: csum sx11/8b len, clzclear32 same-reg, lookup entries=0->256",
        out["csum_disp_7fc"] == ["0x0000ccee", "0x10ba"]
        and out["csum_len_0103"] == ["0x000068ac", "0x10ba"]
        and out["clzclear_same"] == ["0x00000001", "0x10ba"]
        and out["clzclear_0"] == ["0x00001000", "0x10ba"]
        and out["lookup0_hit1"] == ["0x00000001", "0x10ba"]
        and out["lookup0_miss"] == ["0x00000000", "0x10ba"]
        and out["bset_d68_r31_f"] == ["0x00000000", "0x3000"]
        and out["bset_d68_r31_t"] == ["0x00000000", "0x300c"],
        str(out),
    )
    return out


def _p70_fixed_body():
    lines = []
    for mode in range(8):
        dst_off = 0x500 + 0x40 * mode
        lines += [
            "    or32 r6, r23, r23",
            f"    addi16 r6, 0x{dst_off:x}",
            "    unit.arg1 r6, r6",
            "    csum.init",
            "    crc16.init",
            "    csum.setup",
            "    or32 r5, r23, r23",
            "    addi16 r5, 0x400",
            f"    csumcopy.accum.fixed 0x{mode:x}, r5, 0x0",
            "    csum.result r7",
            f"    memw.write.s0 0x7, r23, 0x{0x200 + 8*mode:x}",
            "    crc16.result r7",
            f"    memw.write.s0 0x7, r23, 0x{0x204 + 8*mode:x}",
        ]
    return "\n".join(lines)


CORE_P70_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 test_entry {{encoding=b7}}
{BOOT}
test_entry:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(5, 0xDEADBEEF)}    or32 r6, r23, r23
    addi16 r6, 0x57c
    memw.write.s0 0x5, r6, 0
    memw.write.s0 0x5, r23, 0x300
    memw.write.s0 0x5, r23, 0x304
{_const(10, DMA_PATTERN >> 32)}{_const(11, DMA_PATTERN & 0xFFFFFFFF)}{_const(27, GBL)}    or32 r8, r23, r23
    addi16 r8, 0x180
    dma.read r10, r8, 8, 0x3fc
    li16 r5, 0x0103
    dma.count r5 {{raw20_16=0}}
    or32 r8, r23, r23
    addi16 r8, 0x300
    dma.read r10, r8, configured
    wait.cont p70_after_dma

p70_after_dma:
    lihi16 r23, 0x{DATA >> 16:x}
    or32 r6, r23, r23
    addi16 r6, 0x57c
    memw.read.s0 0x7, r6, 0
    memw.write.s0 0x7, r23, 0x240
    memw.read.s0 0x7, r23, 0x300
    memw.write.s0 0x7, r23, 0x244
    memw.read.s0 0x7, r23, 0x304
    memw.write.s0 0x7, r23, 0x248
    task.order.mode 0xff
    task.order.read r7
    memw.write.s0 0x7, r23, 0x24c
    task.order.mode 0x04
    task.order.read r7
    memw.write.s0 0x7, r23, 0x250
{_const(5, 0xFFFFFFFF)}    task.pram_stage.set r5, r5
    task.pram_stage.read r7
    memw.write.s0 0x7, r23, 0x254
{_p70_fixed_body()}
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def core_isa_csumfixed_and_dma_edges(board, lib):
    """Core ISA sweep 5: all 8 csumcopy.accum.fixed modes 0..7 (mode 1 is 2B CRC/copy), dma.read
    10-bit disp, dma.count register 8-bit mask, task.order.mode mask, task.pram_stage.set mask."""
    runner, fman = lib.runner, lib.fman
    src_bytes = bytes(range(1, 65))
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P70_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(DMA_PATTERN, 0x01234567, be=True)
    s.w32(DMA_PATTERN + 4, 0x89ABCDEF, be=True)
    s.wblock(fman.fm(DATA + 0x400), [int.from_bytes(src_bytes[i:i + 4], "big") for i in range(0, 64, 4)], be=True)
    s.wblock(fman.fm(DATA + 0x500), [0xAAAAAAAA] * 128, be=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    s.w32(fman.fm(0xC3004), fman.prc(3), be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    s.w32(fman.fm(0x83008), 0, be=True)
    s.w32(fman.fm(0x8300C), 0x00030003, be=True)
    s.w32(fman.fm(0x83010), 1, be=True)
    s.w32(fman.fm(0x83000), 0x80000000, be=True)
    s.poll32(fman.fm(DATA + 0x100), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    res = s.rblock(fman.fm(DATA + 0x200), 22, be=True)
    dst = s.rblock(fman.fm(DATA + 0x500), 128, be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    h = board.run(s)
    runner.expect_ok(h, "core_isa_csumfixed_and_dma_edges")
    v = res.value or [0] * 22
    dv = dst.value or [0] * 128
    copied = []
    for mode in range(8):
        db = b"".join(w.to_bytes(4, "big") for w in dv[16 * mode:16 * (mode + 1)])
        copied.append(sum(1 for idx, b in enumerate(db) if b == src_bytes[idx]))
    out = {
        "fixed_csum": [f"0x{v[2 * m]:04x}" for m in range(8)],
        "fixed_crc": [f"0x{v[2 * m + 1]:04x}" for m in range(8)],
        "fixed_copied": copied,
        "dma_3fc": f"0x{v[16]:08x}",
        "dma_cnt_w0": f"0x{v[17]:08x}",
        "dma_cnt_w1": f"0x{v[18]:08x}",
        "order_ff": f"0x{v[19]:x}",
        "order_04": f"0x{v[20]:x}",
        "pram_ff": f"0x{v[21]:08x}",
    }
    runner.check(
        "core_isa_csumfixed_and_dma_edges: all 8 fixed csum/crc/copy lengths and DMA/task masks",
        copied == [1, 2, 4, 8, 16, 32, 48, 64]
        and out["fixed_crc"][1] == "0x3aca"
        and out["dma_3fc"] == "0x01234567"
        and out["dma_cnt_w0"] == "0x01234567" and out["dma_cnt_w1"] == "0xdeadbeef"
        and out["order_ff"] == "0x3" and out["order_04"] == "0x0"
        and out["pram_ff"] == "0x80ffff00",
        str(out),
    )
    return out


CORE_P71_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 test_entry {{encoding=b7}}
{BOOT}
test_entry:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(5, 0x08300C)}    unit12.load32 r5, r5
    unit12.result r7
    memw.write.s0 0x7, r23, 0x200
{_const(5, 0x08300F)}    unit12.load32 r5, r5
    unit12.result r7
    memw.write.s0 0x7, r23, 0x204
{_const(5, 0x11223344)}    memw.write.s0 0x5, r23, 0x380
{_const(5, 0x55667788)}    memw.write.s0 0x5, r23, 0x384
{_const(5, 0xAAAAAAAA)}    memw.write.s0 0x5, r23, 0x3a0
    or32 r6, r23, r23
    addi16 r6, 0x3a3
    unit.arg1 r6, r6
    csum.init
    crc16.init
    csum.setup {{descending}}
    csumcopy.accum.fixed 0x2, r23, 0x383
    csum.result r7
    memw.write.s0 0x7, r23, 0x208
    crc16.result r7
    memw.write.s0 0x7, r23, 0x20c
    memw.read.s0 0x7, r23, 0x3a0
    memw.write.s0 0x7, r23, 0x210
{_const(5, 0xAAAAAAAA)}    memw.write.s0 0x5, r23, 0x3a4
    or32 r6, r23, r23
    addi16 r6, 0x3a7
    unit.arg1 r6, r6
    csum.init
    crc16.init
    li16 r5, 2
    csum.setup {{descending}}
    csumcopy.accum r5, r23, 0x383
    csum.result r7
    memw.write.s0 0x7, r23, 0x214
    crc16.result r7
    memw.write.s0 0x7, r23, 0x218
    memw.read.s0 0x7, r23, 0x3a4
    memw.write.s0 0x7, r23, 0x21c
    task.info r15
{_const(5, 0xFFFF)}    task.info.set_context.alt r5, r5
    task.info r7
    andi16 r7, 0xffff
    memw.write.s0 0x7, r23, 0x220
    li16 r5, 0x1234
    task.info.set_context.alt r5, r5
    task.info r7
    andi16 r7, 0xffff
    memw.write.s0 0x7, r23, 0x224
{_const(5, 0xFFFF)}    task.info.set_context r5, r5
    li16 r6, 0x0056
    task.info.set_low8 r6, r6
    task.info r7
    andi16 r7, 0xffff
    memw.write.s0 0x7, r23, 0x228
    task.info.set_context r15, r15
    memh4.read 0x10, r23, 0x381
    memw.write.s0 0x10, r23, 0x22c
    memw.write.s0 0x11, r23, 0x230
    or32 r6, r23, r23
    addi16 r6, 0x384
    mem24.read 0x7, r6, -3
    memw.write.s0 0x7, r23, 0x234
    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def core_isa_u12_desc_tinfo_memh4(board, lib):
    """Core ISA sweep 6: unit12.load32 alignment, descending csumcopy.accum.fixed and odd 3B
    descending csumcopy.accum, task.info.set_context.alt bit-15 mask (0xBFFF), unaligned memh4.read,
    and negative-displacement mem24.read."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P71_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    s.w32(fman.fm(0xC3004), fman.prc(3), be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    s.w32(fman.fm(0x83008), 0, be=True)
    s.w32(fman.fm(0x8300C), 0x00030003, be=True)
    s.w32(fman.fm(0x83010), 1, be=True)
    s.w32(fman.fm(0x83000), 0x80000000, be=True)
    s.poll32(fman.fm(DATA + 0x100), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    res = s.rblock(fman.fm(DATA + 0x200), 14, be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    h = board.run(s)
    runner.expect_ok(h, "core_isa_u12_desc_tinfo_memh4")
    v = res.value or [0] * 14
    names = [
        "u12_0", "u12_3", "fix2_desc_csum", "fix2_desc_crc", "fix2_desc_dst",
        "odd3_desc_csum", "odd3_desc_crc", "odd3_desc_dst",
        "lo14_ff", "lo14_1234", "lo8_from_ctx_ff",
        "memh4_u1_r0", "memh4_u1_r1", "mem24_neg3",
    ]
    out = {k: f"0x{val:08x}" for k, val in zip(names, v)}
    runner.check(
        "core_isa_u12_desc_tinfo_memh4: unit12 align, desc csumcopy, task.info.set_context.alt 0xBFFF, memh4/mem24",
        out["u12_0"] == "0x00030003" and out["u12_3"] == "0x00030003"
        and out["fix2_desc_csum"] == "0x00006644" and out["fix2_desc_crc"] == "0x00001c1a"
        and out["fix2_desc_dst"] == "0x11223344"
        and out["odd3_desc_csum"] == "0x00006644" and out["odd3_desc_crc"] == "0x0000fbcd"
        and out["odd3_desc_dst"] == "0xaa223344"
        and out["lo14_ff"] == "0x0000bfff" and out["lo14_1234"] == "0x00001234"
        and out["lo8_from_ctx_ff"] == "0x0000bf56"
        and out["memh4_u1_r0"] == "0x00002233" and out["memh4_u1_r1"] == "0x00004455"
        and out["mem24_neg3"] == "0x00223344",
        str(out),
    )
    return out


CORE_P72_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 test_entry {{encoding=b7}}
{BOOT}
test_entry:
    lihi16 r23, 0x{DATA >> 16:x}
{_const(6, 0x11223344)}{_const(7, 0x55667788)}{_const(8, 0x99AABBCC)}

    ; 1. memd.write.upd positive disp (+0x10)
{_const(24, DATA + 0x380)}    memd.write.upd 0x6, r24, 0x10
    memw.write.s0 0x18, r23, 0x200

    ; 2. memd.write.upd negative signed-11-bit disp (-8)
{_const(24, DATA + 0x3a0)}    memd.write.upd 0x6, r24, -8
    memw.write.s0 0x18, r23, 0x204

    ; 3. memd.write.upd unaligned +3 (with default MA=1) + preserves unaligned low bits in base
{_const(24, DATA + 0x3b3)}    memd.write.upd 0x6, r24, 0x0
    memw.write.s0 0x18, r23, 0x208

    ; 4. memd.write.upd high-byte base (0xAA0303c0 + 8 -> preserves high byte in base)
{_const(24, 0xAA000000 | (DATA + 0x3c0))}    memd.write.upd 0x6, r24, 0x8
    memw.write.s0 0x18, r23, 0x20c

    ; 5. memd.write.upd with 0x1f (8 zero bytes + updates base)
{_const(24, DATA + 0x3d0)}    memd.write.upd 0x1f, r24, 0x8
    memw.write.s0 0x18, r23, 0x210

    ; 6. memd.write.upd with odd first_source (0x7 -> r7:r7)
{_const(24, DATA + 0x3e0)}    memd.write.upd 0x7, r24, 0x0
    memw.write.s0 0x18, r23, 0x214

    ; 7. memd.write.s0 with odd first_source (0x7 -> r7:r7)
    memd.write.s0 0x7, r23, 0x3e8

    ; 8. memd.read.s0 with odd dest (0x9 -> writes only r9 = first word, leaves r10 untouched)
{_const(9, 0xCAFE0009)}{_const(10, 0xCAFE000A)}    memd.read.s0 0x9, r23, 0x390
    memw.write.s0 0x9, r23, 0x218
    memw.write.s0 0xa, r23, 0x21c

    ; 9. memd.write.upd with base == first_source (stores old r6, then updates r6)
{_const(6, DATA + 0x3f0)}    memd.write.upd 0x6, r6, 0x8
    memw.write.s0 0x6, r23, 0x220

    ; 10. memd.write.upd with r26 base (updates r26 by +8; restore r26 after)
    or32 r11, r26, r26
    memd.write.upd 0x7, r26, 0x8
    or32 r12, r26, r26
    or32 r26, r11, r11
    sub32 r12, r12, r11
    memw.write.s0 0xc, r23, 0x224

    ; 11. Unaligned csumcopy.accum (BE and LE, src=+1, dst=+1; dst pre-filled by host)
{_const(4, DATA + 0x401)}    unit.arg1 r4, r4
    csum.init
    crc16.init
    li16 r5, 3
    csum.setup
    csumcopy.accum r5, r23, 0x391
    csum.result r7
    memw.write.s0 0x7, r23, 0x228
    crc16.result r7
    memw.write.s0 0x7, r23, 0x22c

{_const(4, DATA + 0x411)}    unit.arg1 r4, r4
    csum.init
    crc16.init
    li16 r5, 3
    csumcopy.accum r5, r23, 0x391
    csum.result r7
    memw.write.s0 0x7, r23, 0x230
    crc16.result r7
    memw.write.s0 0x7, r23, 0x234

    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def core_isa_memd_s2_and_odd_pair(board, lib):
    """Core ISA sweep 7: memd.write.upd pre-increment base update (signed 11-bit disp, unaligned
    base, high-byte preservation, 0x1f zero-pair, base==src, r26 update), odd-register doubleword
    pairs (r[a]:r[a|1] on stores, first-word-only on loads), and unaligned BE/LE csumcopy.accum."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P72_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    for off in range(0x380, 0x400, 4):
        s.w32(fman.fm(DATA + off), 0xDEADBEEF, be=True)
    for off in range(0x400, 0x420, 4):
        s.w32(fman.fm(DATA + off), 0xAAAAAAAA, be=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    s.w32(fman.fm(0xC3004), fman.prc(3), be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    s.w32(fman.fm(0x83008), 0, be=True)
    s.w32(fman.fm(0x8300C), 0x00030003, be=True)
    s.w32(fman.fm(0x83010), 1, be=True)
    s.w32(fman.fm(0x83000), 0x80000000, be=True)
    s.poll32(fman.fm(DATA + 0x100), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    regs = s.rblock(fman.fm(DATA + 0x200), 14, be=True)
    m390 = s.rblock(fman.fm(DATA + 0x390), 2, be=True)
    m398 = s.rblock(fman.fm(DATA + 0x398), 2, be=True)
    m3b0 = s.rblock(fman.fm(DATA + 0x3b0), 3, be=True)
    m3c8 = s.rblock(fman.fm(DATA + 0x3c8), 2, be=True)
    m3d8 = s.rblock(fman.fm(DATA + 0x3d8), 2, be=True)
    m3e0 = s.rblock(fman.fm(DATA + 0x3e0), 4, be=True)
    m3f8 = s.rblock(fman.fm(DATA + 0x3f8), 2, be=True)
    m400 = s.rblock(fman.fm(DATA + 0x400), 2, be=True)
    m410 = s.rblock(fman.fm(DATA + 0x410), 2, be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    h = board.run(s)
    runner.expect_ok(h, "core_isa_memd_s2_and_odd_pair")
    r = regs.value or [0] * 14
    rnames = [
        "r24_p10", "r24_neg8", "r24_u3", "r24_hi", "r24_1f", "r24_odd",
        "odd_rd_r9", "odd_rd_r10", "base_eq_src_r6", "r26_delta",
        "u1_be_csum", "u1_be_crc", "u1_le_csum", "u1_le_crc",
    ]
    out = {k: f"0x{v:08x}" for k, v in zip(rnames, r)}
    for tag, blk in (
        ("m390", m390), ("m398", m398), ("m3b0", m3b0), ("m3c8", m3c8),
        ("m3d8", m3d8), ("m3e0", m3e0), ("m3f8", m3f8), ("m400", m400), ("m410", m410),
    ):
        for idx, val in enumerate(blk.value or []):
            out[f"{tag}_{idx}"] = f"0x{val:08x}"
    runner.check(
        "core_isa_memd_s2_and_odd_pair: memd.write.upd base update, odd memd pairs, unaligned csumcopy",
        out["r24_p10"] == "0x00030390" and out["r24_neg8"] == "0x00030398"
        and out["r24_u3"] == "0x000303b3" and out["r24_hi"] == "0xaa0303c8"
        and out["r24_1f"] == "0x000303d8" and out["base_eq_src_r6"] == "0x000303f8"
        and out["r26_delta"] == "0x00000008"
        and out["m3d8_0"] == "0x00000000" and out["m3d8_1"] == "0x00000000"
        and out["m3e0_0"] == "0x55667788" and out["m3e0_1"] == "0x55667788"
        and out["m3e0_2"] == "0x55667788" and out["m3e0_3"] == "0x55667788"
        and out["odd_rd_r9"] == "0x11223344" and out["odd_rd_r10"] == "0xcafe000a"
        and out["m3f8_0"] == "0x000303f0" and out["m3f8_1"] == "0x55667788"
        and out["m400_0"] == "0xaa223344" and out["m400_1"] == "0x55aaaaaa"
        and out["m410_0"] == "0x112233aa" and out["m410_1"] == "0xaaaaaa88",
        str(out),
    )
    return out


CORE_P73_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 test_entry {{encoding=b7}}
{BOOT}
test_entry:
    lihi16 r23, 0x{DATA >> 16:x}

    ; 1-4. clz128.high8 (0xDB400021): 128 * clz32(v & 0xFF000000)
{_const(5, 0x80000000)}    clz128.high8 r7, r5 {{raw20_16=0}}
    memw.write.s0 0x7, r23, 0x200
{_const(5, 0x01000000)}    clz128.high8 r7, r5 {{raw20_16=0}}
    memw.write.s0 0x7, r23, 0x204
{_const(5, 0x00800000)}    clz128.high8 r7, r5 {{raw20_16=0}}
    memw.write.s0 0x7, r23, 0x208
{_const(5, 0x0001FFFF)}    clz128.high8 r7, r5 {{raw20_16=0}}
    memw.write.s0 0x7, r23, 0x20c

    ; 5-7. ornlane8 (0xF5C00000): r[dst] = r[src] | ~(imm8 << (8 * (3 - lane)))
{_const(5, 0x12345678)}    ornlane8 r6, r5, 3, 0x00
    memw.write.s0 0x6, r23, 0x210
    ornlane8 r6, r5, 3, 0x55
    memw.write.s0 0x6, r23, 0x214
    ornlane8 r6, r5, 1, 0xAA
    memw.write.s0 0x6, r23, 0x218

    ; 8. fill.ff (0xFFFFFFFF) no-op
{_const(5, 0x13572468)}    fill.ff
    memw.write.s0 0x5, r23, 0x21c

    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def core_isa_clz128_high8_and_ornlane8(board, lib):
    """Core ISA sweep 8: clz128.high8 (0xDB400021 = 128 * clz32(v & 0xFF000000)),
    ornlane8 (0xF5C00000 = r[src] | ~(imm8 << lane)), and fill.ff (0xFFFFFFFF) no-op."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P73_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    s.w32(fman.fm(0xC3004), fman.prc(3), be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    s.w32(fman.fm(0x83008), 0, be=True)
    s.w32(fman.fm(0x8300C), 0x00030003, be=True)
    s.w32(fman.fm(0x83010), 1, be=True)
    s.w32(fman.fm(0x83000), 0x80000000, be=True)
    s.poll32(fman.fm(DATA + 0x100), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    res = s.rblock(fman.fm(DATA + 0x200), 8, be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    h = board.run(s)
    runner.expect_ok(h, "core_isa_clz128_high8_and_ornlane8")
    names = [
        "clz_hi8_80m", "clz_hi8_01m", "clz_hi8_008m", "clz_hi8_1ffff",
        "orn_l3_00", "orn_l3_55", "orn_l1_aa", "after_fill_ff",
    ]
    out = {k: f"0x{v:08x}" for k, v in zip(names, res.value or [0] * 8)}
    runner.check(
        "core_isa_clz128_high8_and_ornlane8: clz128.high8, ornlane8, fill.ff",
        out["clz_hi8_80m"] == "0x00000000" and out["clz_hi8_01m"] == "0x00000380"
        and out["clz_hi8_008m"] == "0x00001000" and out["clz_hi8_1ffff"] == "0x00001000"
        and out["orn_l3_00"] == "0xffffffff" and out["orn_l3_55"] == "0xfffffffa"
        and out["orn_l1_aa"] == "0xff75ffff" and out["after_fill_ff"] == "0x13572468",
        str(out),
    )
    return out


CORE_P74_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 test_entry {{encoding=b7}}
{BOOT}
test_entry:
    lihi16 r23, 0x{DATA >> 16:x}

    ; 1. li16 r5, 0xabcd {{publish}} (0xebe5abcd)
    li16 r8, 0
    and32 r31, r31, r8
{_const(5, 0x12345678)}    li16 r5, 0xabcd {{publish}}
    memw.write.s0 0x5, r23, 0x200
    li16 r10, 0
    brbitclr14 r31, 30, p74_eb1_nz
    ori16 r10, 0x2
p74_eb1_nz:
    brbitclr14 r31, 25, p74_eb1_n6
    ori16 r10, 0x40
p74_eb1_n6:
    memw.write.s0 0xa, r23, 0x204

    ; 2. li16 r5, 0x0000 {{publish}} (0xebe50000 -> Z set)
    li16 r8, 0
    and32 r31, r31, r8
{_const(5, 0x12345678)}    li16 r5, 0 {{publish}}
    memw.write.s0 0x5, r23, 0x208
    li16 r10, 0
    brbitclr14 r31, 30, p74_eb2_nz
    ori16 r10, 0x2
p74_eb2_nz:
    memw.write.s0 0xa, r23, 0x20c

    ; 3. xnorlane8 (0xF64, non-publishing) lane=3, imm8=0x55
    li16 r8, 0
    and32 r31, r31, r8
{_const(5, 0x12345678)}    xnorlane8 r6, r5, 3, 0x55
    memw.write.s0 0x6, r23, 0x210

    ; 4. xnorlane8 {{publish}} (0xF66) lane=1, imm8=0xaa
    li16 r8, 0
    and32 r31, r31, r8
{_const(5, 0x12345678)}    xnorlane8 r6, r5, 1, 0xaa {{publish}}
    memw.write.s0 0x6, r23, 0x214

    ; 5. xnorlane8 {{publish}} (0xF66) lane=3, imm8=0xfc on 0xFFFFFF03 -> 0 + Z set
    li16 r8, 0
    and32 r31, r31, r8
{_const(5, 0xFFFFFF03)}    xnorlane8 r6, r5, 3, 0xfc {{publish}}
    memw.write.s0 0x6, r23, 0x218
    li16 r10, 0
    brbitclr14 r31, 30, p74_f66_nz
    ori16 r10, 0x2
p74_f66_nz:
    memw.write.s0 0xa, r23, 0x21c

    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def core_isa_li16_pub_and_xnorlane8(board, lib):
    """Core ISA sweep 9: li16 {publish} (0xEBE00000, formerly imm14.eb7?) and the full
    xnorlane8 / xnorlane8 {publish} (0xF64/0xF66) byte-lane XNOR family."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P74_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    s.w32(fman.fm(0xC3004), fman.prc(3), be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    s.w32(fman.fm(0x83008), 0, be=True)
    s.w32(fman.fm(0x8300C), 0x00030003, be=True)
    s.w32(fman.fm(0x83010), 1, be=True)
    s.w32(fman.fm(0x83000), 0x80000000, be=True)
    s.poll32(fman.fm(DATA + 0x100), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    res = s.rblock(fman.fm(DATA + 0x200), 8, be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    h = board.run(s)
    runner.expect_ok(h, "core_isa_li16_pub_and_xnorlane8")
    names = [
        "li16p_abcd", "li16p_abcd_p", "li16p_0", "li16p_0_p",
        "xnor_f64", "xnor_f66_aa", "xnor_f66_fc", "xnor_f66_fc_p",
    ]
    out = {k: f"0x{v:08x}" for k, v in zip(names, res.value or [0] * 8)}
    runner.check(
        "core_isa_li16_pub_and_xnorlane8: li16 {publish} and xnorlane8 (0xF64/0xF66)",
        out["li16p_abcd"] == "0x0000abcd" and out["li16p_abcd_p"] == "0x00000040"
        and out["li16p_0"] == "0x00000000" and out["li16p_0_p"] == "0x00000002"
        and out["xnor_f64"] == "0xedcba9d2" and out["xnor_f66_aa"] == "0xed61a987"
        and out["xnor_f66_fc"] == "0x00000000" and out["xnor_f66_fc_p"] == "0x00000002",
        str(out),
    )
    return out


CORE_P75_IMAGE = f"""
    xfer14 reset {{encoding=b7}}
    xfer14 test_entry {{encoding=b7}}
{BOOT}
test_entry:
    lihi16 r23, 0x{DATA >> 16:x}

    ; 1. xnori16 (0xEE4)
    li16 r8, 0
    and32 r31, r31, r8
{_const(5, 0xAABBCCDD)}    xnori16 r5, 0x1234
    memw.write.s0 0x5, r23, 0x200

    ; 2. xnori16 {{publish}} (0xEE6 -> 0 + Z set)
    li16 r8, 0
    and32 r31, r31, r8
{_const(5, 0xFFFF3322)}    xnori16 r5, 0xccdd {{publish}}
    memw.write.s0 0x5, r23, 0x204
    li16 r10, 0
    brbitclr14 r31, 30, p75_ee6_nz
    ori16 r10, 0x2
p75_ee6_nz:
    memw.write.s0 0xa, r23, 0x208

    ; 3. li16 {{discard, publish}} (0xEBA, formerly testi16)
    li16 r8, 0
    and32 r31, r31, r8
{_const(5, 0x12345678)}    li16 0 {{discard, publish, raw20_16=5}}
    memw.write.s0 0x5, r23, 0x20c
    li16 r10, 0
    brbitclr14 r31, 30, p75_eba_nz
    ori16 r10, 0x2
p75_eba_nz:
    memw.write.s0 0xa, r23, 0x210

    li16 r1, 1
    memw.write.s0 0x1, r23, 0x100
{_const(1, 0x005000C0)}    task.set_end_nia 0x9, r1
    task.redispatch
"""


def core_isa_xnori16_and_li16_disc(board, lib):
    """Core ISA sweep 10: xnori16 / xnori16 {publish} (0xEE4/0xEE6) and li16 {discard, publish} (0xEBA)."""
    runner, fman = lib.runner, lib.fman
    s = runner.Stream(cntfrq=board.cntfrq, watchdog_s=10)
    fman.fman_reset(s)
    fman.iram_load(s, words_of(CORE_P75_IMAGE))
    s.poll32(fman.fm(DATA + 0x1C), 0xFFFFFFFF, MAGIC, timeout_s=0.1, be=True, fatal=True)
    s.w32(fman.fm(DATA + 0x100), 0, be=True)
    s.w32(fman.fm(0xC3004), fman.prc(3), be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    s.w32(fman.fm(0x83008), 0, be=True)
    s.w32(fman.fm(0x8300C), 0x00030003, be=True)
    s.w32(fman.fm(0x83010), 1, be=True)
    s.w32(fman.fm(0x83000), 0x80000000, be=True)
    s.poll32(fman.fm(DATA + 0x100), 0xFFFFFFFF, 1, timeout_s=0.2, be=True, fatal=True)
    res = s.rblock(fman.fm(DATA + 0x200), 5, be=True)
    s.w32(fman.fm(0x83000), 0, be=True)
    h = board.run(s)
    runner.expect_ok(h, "core_isa_xnori16_and_li16_disc")
    names = ["ee4_r5", "ee6_r5", "ee6_z", "eba_r5", "eba_z"]
    out = {k: f"0x{v:08x}" for k, v in zip(names, res.value or [0] * 5)}
    runner.check(
        "core_isa_xnori16_and_li16_disc: xnori16 (0xEE4/0xEE6) and li16 {discard, publish}",
        out["ee4_r5"] == "0x55442116" and out["ee6_r5"] == "0x00000000"
        and out["ee6_z"] == "0x00000002" and out["eba_r5"] == "0x12345678"
        and out["eba_z"] == "0x00000002",
        str(out),
    )
    return out


PROBES = {"boot": boot, "bman_portal": bman_portal, "r1_window": r1_window, "request_line": request_line,
          "service_task": service_task, "unit_ops": unit_ops, "checksum_copy": checksum_copy,
          "classifier_match": classifier_match, "parser_result": parser_result, "keygen_result": keygen_result,
          "policer_result": policer_result, "match_one_byte": match_one_byte,
          "match_frame_r4": match_frame_r4, "match_r4_load": match_r4_load, "memw_high_bits": memw_high_bits,
          "match_r4_arming": match_r4_arming, "task_sequence": task_sequence, "match_r4_timing": match_r4_timing,
          "match_r4_mask": match_r4_mask, "dma_address_width": dma_address_width,
          "dma_region": dma_region, "mem_alignment": mem_alignment, "dma_deas": dma_deas,
          "dma_count_boundaries": dma_count_boundaries, "r28_alignment_spid": r28_alignment_spid,
          "dma_region_release": dma_region_release, "core_features": core_features,
          "rx_prepare_return": rx_prepare_return, "soft_parser": soft_parser,
          "match_csum_f17_edges": match_csum_f17_edges, "parser_edges": parser_edges,
          "soft_parser_edges": soft_parser_edges, "keygen_edges": keygen_edges,
          "alu_bitfield_mem24": alu_bitfield_mem24, "dma_count_reg_5d2": dma_count_reg_5d2,
          "parser_deep": parser_deep, "policer_edges": policer_edges, "soft_parser_alu": soft_parser_alu,
          "core_isa_deep": core_isa_deep, "policer_override_pmr": policer_override_pmr,
          "keygen_single_ip_n": keygen_single_ip_n, "parser_cplan_pad_removal": parser_cplan_pad_removal,
          "soft_parser_ic_ops": soft_parser_ic_ops,
          "alu_shifts_rol_p25": alu_shifts_rol_p25, "match_dup_winner": match_dup_winner,
          "parser_l234_deep": parser_l234_deep, "parser_v6_errs_tcp_e3": parser_v6_errs_tcp_e3,
          "keygen_vlan_pl": keygen_vlan_pl,
          "core_predicates_crc16": core_predicates_crc16, "policer_fls_precolour": policer_fls_precolour,
          "keygen_komv_sym": keygen_komv_sym, "parser_mcast_sp_full": parser_mcast_sp_full,
          "core_calls_jmptbl_hi": core_calls_jmptbl_hi, "vsp_storage_profile": vsp_storage_profile,
          "policer_concat_and_pre": policer_concat_and_pre, "soft_parser_pa_wo_cmp": soft_parser_pa_wo_cmp,
          "core_imm_carry_csum": core_imm_carry_csum, "parser_dcl4c_3vlan_zero_csum": parser_dcl4c_3vlan_zero_csum,
          "keygen_cplan_bmch_shift": keygen_cplan_bmch_shift, "bman_multipool_ring_wrap": bman_multipool_ring_wrap,
          "parser_trunc_and_udp_pad": parser_trunc_and_udp_pad, "keygen_bad_ip_and_eof": keygen_bad_ip_and_eof,
          "policer_psi_and_boundaries": policer_psi_and_boundaries, "core_wrap_and_edge_alu": core_wrap_and_edge_alu,
          "keygen_l4err_nss_pl": keygen_l4err_nss_pl, "policer_override_flmc_refill": policer_override_flmc_refill,
          "parser_v6_trunc_opts_sp": parser_v6_trunc_opts_sp, "core_shifts_bset_fb": core_shifts_bset_fb,
          "keygen_or_ippid_fdor_pr": keygen_or_ippid_fdor_pr, "soft_parser_bitwise_shift_wo": soft_parser_bitwise_shift_wo,
          "policer_pmr_4115_fls3": policer_pmr_4115_fls3, "core_deas0_csumcopy_andni8": core_deas0_csumcopy_andni8,
          "parser_bcast_mcast_nonfirst_frag": parser_bcast_mcast_nonfirst_frag, "keygen_ic_gdv_nofqid_ar": keygen_ic_gdv_nofqid_ar,
          "core_alu_transforms_select": core_alu_transforms_select, "core_sm_ctx_f17": core_sm_ctx_f17,
          "parser_tcp_flags_pad_v6frag": parser_tcp_flags_pad_v6frag, "soft_parser_iv_order_hb_wo": soft_parser_iv_order_hb_wo,
          "keygen_ccbs_gecmask_sym6_ht10": keygen_ccbs_gecmask_sym6_ht10, "core_branches_companions_memd": core_branches_companions_memd,
          "policer_dpmr_fls24_counters": policer_dpmr_fls24_counters, "keygen_bmch_vsp_symmac": keygen_bmch_vsp_symmac,
          "parser_ctpid_sp_endparse_iv32": parser_ctpid_sp_endparse_iv32, "core_dma_fixed_mem_crc16": core_dma_fixed_mem_crc16,
          "core_csum_fixed_disp_le": core_csum_fixed_disp_le, "parser_v4_short_totlen_v6_chain": parser_v4_short_totlen_v6_chain,
          "keygen_multi_gec_tcp_spc": keygen_multi_gec_tcp_spc, "policer_ifr_upcr_2698_4115": policer_ifr_upcr_2698_4115,
          "parser_v4_frag_qinq_tcp_pad": parser_v4_frag_qinq_tcp_pad, "keygen_ekfc_v6tc_fl_tcpf_pps31": keygen_ekfc_v6tc_fl_tcpf_pps31,
          "soft_parser_64b_iv_shifts_cmp": soft_parser_64b_iv_shifts_cmp, "core_indirect_mem_readz": core_indirect_mem_readz,
          "parser_udp_pad_v6zero_tcp_doff": parser_udp_pad_v6zero_tcp_doff, "keygen_ekfc_absent_gec_l2": keygen_ekfc_absent_gec_l2,
          "soft_parser_lcv_wr1_wo1": soft_parser_lcv_wr1_wo1, "core_task_order_pram_mem24w": core_task_order_pram_mem24w,
          "parser_sp_wo_wrap_cplan_v4err": parser_sp_wo_wrap_cplan_v4err, "keygen_empty_key_or_absent_ar": keygen_empty_key_or_absent_ar,
          "policer_flmc_sten0_keep_override": policer_flmc_sten0_keep_override, "core_csumcopy_desc_le_iadd_brbitind": core_csumcopy_desc_le_iadd_brbitind,
          "parser_dcl4c_pad_and_4vlan": parser_dcl4c_pad_and_4vlan, "keygen_ar_err_wsel_sym_gec10": keygen_ar_err_wsel_sym_gec10,
          "policer_rbfls_fcs_ovclr_yr": policer_rbfls_fcs_ovclr_yr, "core_csum1_le_iadd0_sp_ocadd": core_csum1_le_iadd0_sp_ocadd,
          "parser_v4_opts_df_v6_dest_sp_cmp": parser_v4_opts_df_v6_dest_sp_cmp, "keygen_feer_cpg_bmcl0_gec_ipn": keygen_feer_cpg_bmcl0_gec_ipn,
          "policer_upcr_w1c_pass_aware_evr": policer_upcr_w1c_pass_aware_evr, "core_dma256_shifts_rev_memd31": core_dma256_shifts_rev_memd31,
          "core_shift_rev_ror33_bset_rev": core_shift_rev_ror33_bset_rev, "parser_v4_csum_totlen_sp_concat": parser_v4_csum_totlen_sp_concat,
          "keygen_sel2_read_sym5_vsp_ksps": keygen_sel2_read_sym5_vsp_ksps, "policer_pmr_port_4115_pre_y_concat": policer_pmr_port_4115_pre_y_concat,
          "core_lanes_merge_rotmask": core_lanes_merge_rotmask, "parser_v6_mcast_v4_bcast_sp_sub": parser_v6_mcast_v4_bcast_sp_sub,
          "keygen_komv_nopnum_gec_l4": keygen_komv_nopnum_gec_l4, "policer_2698_pre_y_and_prof_cnts": policer_2698_pre_y_and_prof_cnts,
          "core_cmp32_preds_and_sm24": core_cmp32_preds_and_sm24, "parser_sp_ocadd64_v6_atomic_8023": parser_sp_ocadd64_v6_atomic_8023,
          "keygen_cplan_indirect_and_fdor_ht0": keygen_cplan_indirect_and_fdor_ht0, "policer_zero_buckets_and_ifr_ier": policer_zero_buckets_and_ifr_ier,
          "core_bfins32_and_clz_variants": core_bfins32_and_clz_variants, "hw_bmi_internal_buf_chain": hw_bmi_internal_buf_chain,
          "keygen_ht7x_unval_and_sym_mac": keygen_ht7x_unval_and_sym_mac, "parser_sp_pr_to_keygen_and_clear_hb": parser_sp_pr_to_keygen_and_clear_hb,
          "bman_partial_acquire_multiportal": bman_partial_acquire_multiportal,
          "parser_other_l3_l4_nonzero_rsum": parser_other_l3_l4_nonzero_rsum,
          "soft_parser_cross_frame_wr_0001_nia": soft_parser_cross_frame_wr_0001_nia,
          "core_2e5f_framewin_sticky_p9": core_2e5f_framewin_sticky_p9,
          "core_dma_overlap_sm2ctrl_redispatch": core_dma_overlap_sm2ctrl_redispatch,
          "keygen_ccen_pl_unparsed_symgec": keygen_ccen_pl_unparsed_symgec,
          "policer_pmr_pbnum_and_fpp_refill": policer_pmr_pbnum_and_fpp_refill,
          "board_peripherals_reset": board_peripherals_reset,
          "core_csumcopy_overlap_arg1_ma0": core_csumcopy_overlap_arg1_ma0,
          "core_match_dup_and_reset_deas": core_match_dup_and_reset_deas,
          "core_two_semaphores": core_two_semaphores,
          "parser_ippid_l4cv_mask_cplan_wrap": parser_ippid_l4cv_mask_cplan_wrap,
          "soft_parser_ra_fd_status_and_wo_wrap": soft_parser_ra_fd_status_and_wo_wrap,
          "keygen_ar_cpg_iperr_ordv": keygen_ar_cpg_iperr_ordv,
          "policer_keep_override_flmc_fls": policer_keep_override_flmc_fls,
          "soc_iram_read_aie_and_bman_fbpr": soc_iram_read_aie_and_bman_fbpr,
          "hw_rx_prepare_r28_offset": hw_rx_prepare_r28_offset,
          "board_mdio_c45_and_memac_stats": board_mdio_c45_and_memac_stats,
          "core_arg1_width_andni8_ofca": core_arg1_width_andni8_ofca,
          "keygen_kso_fqid_eof": keygen_kso_fqid_eof,
          "policer_fls_underflow_and_par_psi_rw": policer_fls_underflow_and_par_psi_rw,
          "soft_parser_hxs_attach_jump_trunc": soft_parser_hxs_attach_jump_trunc,
          "bmi_rx_error_routing_and_a2": bmi_rx_error_routing_and_a2,
          "soft_parser_isp_pte_next_hxs_bypass": soft_parser_isp_pte_next_hxs_bypass,
          "core_csum_desc_fixed0_arg1_cross_task": core_csum_desc_fixed0_arg1_cross_task,
          "policer_brn_and_keygen_sym_hshift_ar": policer_brn_and_keygen_sym_hshift_ar,
          "bmi_rx_multipool_and_discard": bmi_rx_multipool_and_discard,
          "parser_start_hxs_and_sp_other_fn3_op6": parser_start_hxs_and_sp_other_fn3_op6,
          "keygen_policer_reserved_fields": keygen_policer_reserved_fields,
          "core_service_task_fca_ma_deas": core_service_task_fca_ma_deas,
          "bmi_rx_multipool_fallback": bmi_rx_multipool_fallback,
          "parser_mpls_and_pppoe": parser_mpls_and_pppoe,
          "keygen_or_dv_size16_and_dma_status_128": keygen_or_dv_size16_and_dma_status_128,
          "board_memac_promis_addr_crc_fwd": board_memac_promis_addr_crc_fwd,
          "parser_gre_ipip_sctp": parser_gre_ipip_sctp,
          "soft_parser_case0c_and_neg_slice": soft_parser_case0c_and_neg_slice,
          "core_oh_spid_and_foreign_tnum_writes": core_oh_spid_and_foreign_tnum_writes,
          "board_memac_maxfrm_and_mcast_filter": board_memac_maxfrm_and_mcast_filter,
          "parser_llc_snap_ipsec_and_nonzero_pr": parser_llc_snap_ipsec_and_nonzero_pr,
          "policer_flmc_sten0_eqlen_keep_ov": policer_flmc_sten0_eqlen_keep_ov,
          "soft_parser_cross_hxs_and_case08": soft_parser_cross_hxs_and_case08,
          "keygen_rsv_ekfc_ht_pr_past_ippid": keygen_rsv_ekfc_ht_pr_past_ippid,
          "core_ldsm_framewin_dmast_pram_csum": core_ldsm_framewin_dmast_pram_csum,
          "bmi_fdcs_rim_fof_and_cont_nl": bmi_fdcs_rim_fof_and_cont_nl,
          "board_memac_hashtable_and_ovr_crc_fwd": board_memac_hashtable_and_ovr_crc_fwd,
          "keygen_ekfc_26_28_and_ht30_wrap": keygen_ekfc_26_28_and_ht30_wrap,
          "soft_parser_case10_and_pa_neg": soft_parser_case10_and_pa_neg,
          "bman_rcr_8buf_and_preinit": bman_rcr_8buf_and_preinit,
          "core_r31_alu_publish": core_r31_alu_publish,
          "core_isa_r31_p15_clzclear": core_isa_r31_p15_clzclear,
          "core_isa_sel_sub_and_memrz_p15": core_isa_sel_sub_and_memrz_p15,
          "core_isa_test32_d78_d38_r31": core_isa_test32_d78_d38_r31,
          "core_isa_csum_clzsame_lookup0": core_isa_csum_clzsame_lookup0,
          "core_isa_csumfixed_and_dma_edges": core_isa_csumfixed_and_dma_edges,
          "core_isa_u12_desc_tinfo_memh4": core_isa_u12_desc_tinfo_memh4,
          "core_isa_memd_s2_and_odd_pair": core_isa_memd_s2_and_odd_pair,
          "core_isa_clz128_high8_and_ornlane8": core_isa_clz128_high8_and_ornlane8,
          "core_isa_li16_pub_and_xnorlane8": core_isa_li16_pub_and_xnorlane8,
          "core_isa_xnori16_and_li16_disc": core_isa_xnori16_and_li16_disc}
# Probes whose subject the emulator refuses (run by name only; not in the default list or the comparison).
RESEARCH = {"match_one_byte_regs": match_one_byte_regs}
