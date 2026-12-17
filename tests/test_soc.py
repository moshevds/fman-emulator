#!/usr/bin/env python3
"""Self-test of the SoC model (fman_emu/soc.py, bman.py) and the probe-runner port
(fman_emu/probe_runner.py), driven by streams built with the bundled runner host library.

The interpreter checks compare with runner.c's documented behaviour (skip, loops, CRC
expectations, fatal polls, a full result area); the conformance probes then run on the
emulator with their own checks.

    python3 tests/test_soc.py [-k substring]
"""
import io
import os
import sys
import traceback
from contextlib import redirect_stdout

sys.dont_write_bytecode = True
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from conformance.__main__ import load_library  # noqa: E402
from conformance.probes import PROBES  # noqa: E402
from fman_emu.bman import BmanError  # noqa: E402
from fman_emu.probe_runner import EmuBoard  # noqa: E402
from fman_emu.soc import SocError  # noqa: E402

LIB = load_library(os.path.join(ROOT, "conformance", "runner2"))
runner, fman = LIB.runner, LIB.fman
DDR = 0x9_0000_0000


def eq(got, want, what=""):
    if got != want:
        show = lambda v: hex(v) if isinstance(v, int) and not isinstance(v, bool) else repr(v)
        raise AssertionError(f"{what}: got {show(got)}, want {show(want)}")


def raises(kind, fn, what=""):
    try:
        fn()
    except kind as error:
        return error
    raise AssertionError(f"{what}: expected {kind.__name__}")


def stream():
    return runner.Stream(cntfrq=25_000_000, watchdog_s=1)


def test_memory_and_byte_order():
    b = EmuBoard("mono-gateway-dk")
    s = stream()
    s.w32(DDR, 0x11223344)
    raw = s.rbytes(DDR, 4)
    s.w32(fman.fm(0x30000), 0xA1B2C3D4, be=True)
    muram = s.rbytes(fman.fm(0x30000), 4)
    be = s.r32(fman.fm(0x30000), be=True)
    le = s.r32(fman.fm(0x30000))
    s.w64(DDR + 8, 0x0102030405060708)
    wide = s.r64(DDR + 8)
    h = b.run(s)
    eq(h["status_name"], "OK", "status")
    eq(raw.value, bytes([0x44, 0x33, 0x22, 0x11]), "a CPU store is little-endian in memory")
    eq(muram.value, bytes([0xA1, 0xB2, 0xC3, 0xD4]), "a be=True store puts the value big-endian in MURAM")
    eq((be.value, le.value), (0xA1B2C3D4, 0xD4C3B2A1), "be=True loads swap back")
    eq(wide.value, 0x0102030405060708, "64-bit access to DDR")


def test_skip_loop_and_marks():
    b = EmuBoard("mono-gateway-dk")
    s = stream()
    s.w32(DDR, 5)
    s.r32(DDR)
    s.skip_if(0xFF, 5, 1)
    skipped = s.mark(1)
    kept = s.mark(2)
    with s.loop(3):
        s.rmw32(DDR, 0, 0)
        counter = s.r32(DDR)
    end = s.mark(3)
    h = b.run(s)
    eq(h["status_name"], "OK", "status")
    eq((skipped.value, kept.value, end.value), (None, 2, 3), "SKIP skips the next op when the last value matches")
    eq(counter.values, [5, 5, 5], "a loop records each pass")


def test_crc_expectation_and_fatal_poll():
    b = EmuBoard("mono-gateway-dk")
    s = stream()
    s.wblock(DDR, [1, 2, 3])
    good = s.rblock(DDR, 3, expect=runner.Stream.crc_words([1, 2, 3]))
    bad = s.rblock(DDR, 3, expect=0)
    after = s.mark(9)
    h = b.run(s)
    eq((h["status_name"], h["err_op"], good.value["n"], bad.value is not None, after.value),
       ("CHECK_FAIL", 2, 12, True, None), "a CRC other than expect= ends the run at that op")
    s = stream()
    poll = s.poll32(DDR, 0xFF, 7, timeout_s=0.01, fatal=True)
    h = b.run(s)
    eq((h["status_name"], poll.value["ok"], poll.value["value"]), ("POLL_TIMEOUT", False, 1), "fatal poll")
    eq(poll.value["ticks"] >= 250_000, True, "the poll waited its timeout in virtual time")


def test_result_area_full():
    b = EmuBoard("mono-gateway-dk")
    s = runner.Stream(cntfrq=25_000_000, watchdog_s=1, result_cap=96 + 3 * 8)      # header (96 bytes) + three records
    refs = [s.r32(DDR) for _ in range(5)]
    h = b.run(s)
    eq((h["status_name"], [r.value for r in refs]), ("RESULT_FULL", [0, 0, 0, None, None]), "result area full")


def test_unmodelled_access_raises():
    b = EmuBoard("mono-gateway-dk")
    s = stream()
    s.r32(0x01EE0000)                               # DCFG: not modelled
    raises(SocError, lambda: b.run(s), "access to an unmodelled device")
    s = stream()
    s.r8(fman.BMAN + fman.B_IP_REV_1)
    raises(SocError, lambda: b.run(s), "a byte access to a 32-bit register")
    s = stream()
    s.w32(fman.BP_CI + fman.P_CFG, 2, be=True)      # valid-bit mode, but no FBPR yet
    s.bm_release(fman.BP_CE, fman.BP_CI, 3, DDR)
    raises(BmanError, lambda: b.run(s), "a release before FBPR is programmed")


def test_board_devices_and_wire_in():
    """The board model (fman_emu.board) answers the CPU around the FMan, keeps its MAC blocks across an
    FMan reset, and gates lab frames: SerDes lane down or MAC9 RX_EN clear, nothing reaches BMI."""
    board = EmuBoard("mono-gateway-dk")
    soc = board.soc
    gcr0, gpdat = 0x01EA08C0, 0x02320008
    s = runner.Stream(cntfrq=board.cntfrq)
    lane = s.r32(gcr0, be=True)
    s.rmw32(gpdat, set_=0x00020000, be=True)
    fman.fman_reset(s)
    mac = s.r32(fman.fm(0xF0008), be=True)
    eq(board.run(s)["status_name"], "OK", "stream")
    eq((lane.value, mac.value), (0x33651500, 0x840), "U-Boot's lane D GCR0 and MAC9 COMMAND_CONFIG")
    eq(soc.board.tx_enabled(0), True, "the left cage gate is the board model's GPIO3")
    eq(soc.wire_in("lan", bytes(64)), False, "lane D powered down: no frame")
    soc.board.serdes.regs[0x8C0] = (lane.value & ~0x00180000) | 0x00600000
    eq(soc.wire_in("lan", bytes(64)), False, "MAC9 RX_EN clear: no frame")
    raises(SocError, lambda: soc.wire_in("rj45", bytes(64)), "only the lan port is modelled")


def test_fman_reset_keeps_iram_and_muram():
    b = EmuBoard("mono-gateway-dk")
    s = stream()
    s.w32(fman.fm(fman.IRAM_IADD), fman.IADD_AIE, be=True)
    s.wblock(fman.fm(fman.IRAM_IDATA), [0x12345678, 0x9ABCDEF0], inc=False, be=True)
    iadd = s.r32(fman.fm(fman.IRAM_IADD), be=True)
    s.w32(fman.fm(0x40000), 0x55AA55AA, be=True)
    s.w32(fman.fm(0xC008C), 0x00031234, be=True)             # FMPL_PAR (no GO) survives FMan reset (board)
    s.w32(fman.fm(fman.FM_RSTC), 0x80000000, be=True)
    s.poll32(fman.fm(fman.FM_RSTC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    ready = s.r32(fman.fm(fman.IRAM_IREADY), be=True)
    back = s.selread(fman.fm(fman.IRAM_IADD), fman.fm(fman.IRAM_IDATA), 2, be=True)
    muram = s.r32(fman.fm(0x40000), be=True)
    par = s.r32(fman.fm(0xC008C), be=True)
    h = b.run(s)
    eq(h["status_name"], "OK", "status")
    eq(iadd.value, fman.IADD_AIE | 8, "IADD advanced by 4 per auto-increment write")
    eq((ready.value, back.value, muram.value, par.value), (0, [0x12345678, 0x9ABCDEF0], 0x55AA55AA, 0x00031234),
       "FM_RSTC clears IREADY, keeps I-RAM, MURAM (assumed) and FMPL_PAR (board)")


def test_bman_portal_ring_wraps():
    b = EmuBoard("mono-gateway-dk")
    s = stream()
    fman.bman_init(s)
    s.bm_fill(fman.BP_CE, fman.BP_CI, 9, DDR, 0x100, 30)       # wraps the 8-entry RCR several times
    count = s.r32(fman.BMAN + fman.B_POOL_CONTENT + 4 * 9, be=True)
    drained = s.bm_drain(fman.BP_CE, fman.BP_CI, 9)
    h = b.run(s)
    eq((h["status_name"], count.value, drained.value), ("OK", 30, 30), "30 releases through the ring, 30 acquires")
    s = stream()
    s.bm_release(fman.BP_CE, fman.BP_CI, 9, DDR + 0x40)
    again = s.bm_acquire(fman.BP_CE, fman.BP_CI, 9)
    h = b.run(s)
    eq(again.value["addr"], DDR + 0x40, "a later run learns the portal state from the hardware again")


def test_bman_portal_errors_and_short_stream():
    """RCR release count > 8 raises BmanError; failed multi-buffer acquire leaves bman.log clean;
    truncated streams return ST_BAD_STREAM instead of raising struct.error."""
    import struct
    from fman_emu.probe_runner import RHDR, ST_BAD_STREAM, run_stream
    b = EmuBoard("mono-gateway-dk")
    s = stream()
    fman.bman_init(s)
    s.bm_fill(fman.BP_CE, fman.BP_CI, 4, DDR, 0x100, 2)
    eq(b.run(s)["status_name"], "OK", "seed pool 4 with 2 buffers")
    portal = b.soc.bman.portals[0]
    b.soc.bman.log.clear()
    # Acquire 4 buffers from a pool holding only 2: all-or-nothing, no spurious acquire entries in log
    portal.ce_write(0, bytes([0x80 | 0x10 | 4, 4]))
    eq((len(b.soc.bman.pools[4]), list(b.soc.bman.log)), (2, [("portal0", "empty", 4, None)]),
       "shortfall acquire leaves pool and log clean")
    # Invalid RCR count (9..15) raises BmanError
    entry = 0x1000 + 64 * portal.rcr_ci
    raises(BmanError, lambda: portal.ce_write(entry, bytes([portal.rcr_vb | 0x20 | 9, 4])),
           "RCR count > 8 refused")
    # Truncated stream (< 32 bytes) returns ST_BAD_STREAM cleanly
    block = run_stream(b.soc, b"short")
    eq(RHDR.unpack_from(block, 0)[2], ST_BAD_STREAM, "short stream returns ST_BAD_STREAM")


def test_conformance_probes_on_the_emulator():
    b = EmuBoard("mono-gateway-dk")
    runner.RESULTS.clear()
    with redirect_stdout(io.StringIO()) as out:
        for probe in PROBES.values():
            probe(b, LIB)
    failed = [name for name, ok in runner.RESULTS if not ok]
    eq(failed, [], "conformance checks\n" + out.getvalue())


TESTS = [v for k, v in sorted(globals().items()) if k.startswith("test_")]


def main(argv):
    only = argv[argv.index("-k") + 1] if "-k" in argv else None
    passed = failed = 0
    for test in TESTS:
        if only and only not in test.__name__:
            continue
        try:
            test()
            print(f"ok {test.__name__}")
            passed += 1
        except Exception:
            print(f"FAIL {test.__name__}")
            traceback.print_exc()
            failed += 1
    print(f"soc model: {passed}/{passed + failed} passed")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
