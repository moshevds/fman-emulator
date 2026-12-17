#!/usr/bin/env python3
"""Self-test of fman_emu/policer.py through fman_emu/hw.py: a normal-mode Rx port whose frames go to the
hard parser, then the Policer, then a controller program (written here) that copies IC 0x00..0x3f to MURAM
and records which entry the frame reached: GREEN, YELLOW or RED profile action, or FMPL_GCR[DEFNIA].

Expected colours, counters and bucket values are worked out here from the RM text (section 5.11) and the
model's stated assumptions (fman_emu.policer docstring), not taken from the model.

    python3 tests/test_policer.py [-k substring]
"""
import os
import sys
import traceback

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
from fman_emu.hw import BMI, PRS, ModelError  # noqa: E402
from fman_emu.policer import PolicerUnmodelled  # noqa: E402
from test_hw_model import DATA, RX_PORT, eq, raises, normal_mode  # noqa: E402
from test_keygen import udp4, ARP  # noqa: E402

PL = 0xC0000
GCR, EVR, IFR, EEVR, PAR, PE, UPCR, DTRCR, DPMR = (PL + o for o in (0, 8, 0x10, 0x14, 0x8C, 0x90, 0x104, 0x10C, 0x200))
RPC, YPC, RRPC, RYPC, TPC, FLMC = (PL + o for o in range(0x20, 0x38, 4))
GO, RW, PSI = 1 << 31, 1 << 30, 1 << 29
EN, STEN, DAR = 1 << 31, 1 << 30, 1 << 29
V = 1 << 31
PI, BLIND, PKT = 1 << 31, 1 << 30, 1 << 23
RFC2698, RFC4115 = 1 << 28, 2 << 28
NAMES = ("mode", "gnia", "ynia", "rnia", "cir", "cbs", "pir", "pbs", "lts", "cts", "pts", "gpc", "ypc", "rpc", "rypc",
         "rrpc")
G, Y, R, O = 0, 1, 2, 3
TAG = {1: G, 2: Y, 3: R, 4: "default"}


def _dump(tag):
    return "    lihi16 r3, 0x3\n" + "".join(
        f"    memw.read.s0 0x4, r26, {4 * n:#x}\n    memw.write.s0 0x4, r3, {0x200 + 4 * n:#x}\n" for n in range(16)) + f"""\
    li16 r4, {tag:#x}
    memw.write.s0 0x4, r3, 0x290
    lihi16 r5, 0x50
    ori16 r5, 0xc0
    task.boundary preserve, r5
"""


PL_DUMP = ("    park.cont 0x0\nrx_entry:\n" + _dump(1) + "rx_yellow:\n" + _dump(2) + "rx_red:\n" + _dump(3)
           + "rx_default:\n" + _dump(4) + "rx_filled:\n    nop\n")


def rig(rfpne=0x4C8000, gcr=EN | DAR, rfca=None):
    """Rx port: parser, then the Policer (`rfpne`); GREEN/YELLOW/RED actions -> tags 1/2/3, DEFNIA -> tag 4."""
    f, labels = normal_mode(PL_DUMP)
    f.host_write32(PRS + 0x844, 1)
    block = BMI + RX_PORT * 0x1000
    f.host_write32(block + 0x020, 0x440000)
    f.host_write32(block + 0x028, rfpne)
    if rfca is not None:
        f.host_write32(block + 0x024, rfca)
    f.host_write32(GCR, gcr | labels["rx_default"])
    return f, labels


def actions(labels):
    return dict(gnia=V | labels["rx_entry"], ynia=V | labels["rx_yellow"], rnia=V | labels["rx_red"])


def write_profile(f, n, select=0xFFFF, **fields):
    words = dict.fromkeys(NAMES, 0)
    words.update(fields)
    for k, name in enumerate(NAMES):
        f.host_write32(PE + 4 * k, words[name])
    f.host_write32(PAR, GO | n << 16 | select)


def read_profile(f, n):
    f.host_write32(PAR, GO | RW | n << 16)
    return dict(zip(NAMES, (f.host_read32(PE + 4 * k) for k in range(16))))


def run(f, frame):
    f.host_write32(DATA + 0x290, 0)
    f.receive(RX_PORT, frame)
    f.run()
    ic = b"".join(f.muram.r32(DATA + 0x200 + 4 * n).to_bytes(4, "big") for n in range(16))
    return TAG.get(f.muram.r32(DATA + 0x290)), ic


def fcl(ic):
    return int.from_bytes(ic[0x0C:0x10], "big") >> 10 & 3


# ------------------------------------------------------------------------------------------------------
def test_registers_and_atomic_access():
    """Reset values (RM Table 5-405; PSIC set once the reset initialisation is done: ASSUMED); FMPL_PAR atomic
    write with PWSEL, atomic read of all words, PSI over every entry, EVR w1c and IFR; PMRn and DPMR fields."""
    f, _ = normal_mode(PL_DUMP)
    eq([f.host_read32(r) for r in (GCR, EVR, PAR, EEVR, UPCR)], [0x00500002, 0, 0x2000FFFF, 0, 0], "reset (board: EVR 0)")
    write_profile(f, 7, mode=0x12345678, cbs=99, rrpc=5)
    eq(f.host_read32(PAR), 7 << 16 | 0xFFFF, "GO reads back clear")
    eq(f.host_read32(EVR), 0x40000000, "AAC set by the access")
    f.host_write32(EVR, 0x40000000)
    eq(f.host_read32(EVR), 0, "AAC cleared by writing 1")
    write_profile(f, 7, select=0x0400, mode=0xFFFFFFFF, cbs=1, rrpc=1)      # PWSEL bit 5: CBS only
    got = read_profile(f, 7)
    eq((got["mode"], got["cbs"], got["rrpc"]), (0x12345678, 1, 5), "partial write")
    for k in range(16):
        f.host_write32(PE + 4 * k, 0xAAAA0000 + k)
    f.host_write32(PAR, GO | PSI | 0x0001)                                  # PSI: RRPC of every entry
    eq(read_profile(f, 200)["rrpc"], 0xAAAA000F, "PSI wrote entry 200")
    eq((read_profile(f, 7)["rrpc"], read_profile(f, 7)["mode"]), (0xAAAA000F, 0x12345678), "PSI kept unselected words")
    f.host_write32(EVR, 0xFFFFFFFF)
    f.host_write32(PE, 0x12345678)
    f.host_write32(PAR, GO | PSI | RW | 7 << 16 | 0x8000)                   # board: loads profile 0, leaves PRAM intact, sets PSIC
    eq((f.host_read32(EVR), f.host_read32(PE), read_profile(f, 7)["mode"]), (0x80000000, 0, 0x12345678),
       "PSI with RW (board)")
    f.host_write32(EVR, 0xFFFFFFFF)
    f.host_write32(IFR, 0xFFFFFFFF)
    eq((f.host_read32(EVR), f.host_read32(IFR)), (0xC0000000, 0), "IFR sets EVR bits, reads 0")
    f.host_write32(DPMR, 0xFFFFFFFF)
    f.host_write32(DPMR + 4 * RX_PORT, 0xFFFFFFFF)
    f.host_write32(DPMR + 4 * 0x20, 0xFFFFFFFF)
    eq([f.host_read32(DPMR + 4 * n) for n in (0, RX_PORT, 0x20)], [0x000F0FFF, 0x800F0FFF, 0],
       "DPMR, PMR16, PMR32 (no such port reads 0; board)")


def test_uninitialised_profile():
    """MODE[PI] = 0 (RM 5.11.4.33.1): colour-aware pass-through to DEFNIA, FD status IPP, EEVR[IEE], the first
    access captured in FMPL_UPCR (PoID, PMO, PNUM) and kept until CAP is cleared; GPC counts."""
    f, labels = rig(rfpne=0x4C8005)
    tag, ic = run(f, udp4())
    eq(tag, "default", "DEFNIA")
    eq(int.from_bytes(ic[0x0C:0x10], "big"), 0x204, "FD status: IPP (and the parser's L4CV), colour GREEN")
    eq(f.host_read32(EEVR), 0x40000000, "IEE")
    eq(f.host_read32(UPCR), 0x80000000 | RX_PORT << 16 | 0x8000 | 5, "UPCR: CAP, PoID, PMO, PNUM (board)")
    f.host_write32(PL + 0x200 + 4 * RX_PORT, V | 6)                         # PMR16: profile 6 for NIA profile 0
    f.host_write32(BMI + RX_PORT * 0x1000 + 0x028, 0x4C0000)
    run(f, udp4())
    eq(f.host_read32(UPCR) & 0xFF, 5, "first capture kept")
    f.host_write32(UPCR, 0x80000000)
    run(f, udp4())
    eq(f.host_read32(UPCR), 0x80000000 | RX_PORT << 16 | 6, "after CAP clear: profile 6, PMO 0")
    eq((read_profile(f, 5)["gpc"], read_profile(f, 6)["gpc"]), (1, 2), "GPC")
    f, labels = rig(rfpne=0x4C8005)
    run(f, udp4())
    f.host_write32(UPCR, 0x80000000)
    eq(f.host_read32(UPCR), RX_PORT << 16 | 0x8000 | 5, "UPCR after CAP is cleared: the fields stay (board)")


def test_profile_mapping():
    """NIA[8] (PMO) clear: the port's FMPL_PMRn if V, else FMPL_DPMR; BRN keeps that many low PNUM bits,
    PBNUM gives the rest (RM Table 5-438); with PMO the NIA's PNUM is the profile."""
    cases = ((0x4C0007, V | 2 << 16 | 0x40, 0, 0x43),        # PMR16 V, BRN 2: {PBNUM[0:5], PNUM[6:7]}
             (0x4C0007, 2 << 16 | 0x40, 8 << 16 | 0x99, 0x07),  # PMR16 not valid: DPMR BRN 8 keeps all bits
             (0x4C0007, 0, 0x77, 0x77),                       # DPMR BRN 0: PBNUM alone
             (0x4C80F7, V | 0x40, 0x77, 0xF7))                # PMO: absolute
    for nia, pmr, dpmr, profile in cases:
        f, labels = rig(rfpne=nia)
        f.host_write32(PL + 0x200 + 4 * RX_PORT, pmr)
        f.host_write32(DPMR, dpmr)
        write_profile(f, profile, mode=PI, **actions(labels))
        tag, _ = run(f, udp4())
        eq((tag, read_profile(f, profile)["gpc"]), (G, 1), f"NIA {nia:#x} PMR {pmr:#x} DPMR {dpmr:#x}")


def test_pass_through():
    """Colour-aware pass-through keeps the pre-colour (FMBM_RFCA[COLOR] in FD status FCL, RM 5.5.4.5.10); OVERRIDE
    per OVCLR (0b11: kept, GNIA, GPC); colour-blind sets DEFCLR and counts a YELLOW/RED one as recoloured
    (board 2026-11-22); an action without V goes to DEFNIA."""
    cases = (  # (RFCA COLOR, MODE, action words or None for all valid, (tag, FCL, counter, recoloured))
        (Y, PI, None, (Y, Y, "ypc", 0)),
        (O, PI | 3 << 24, None, (G, O, "gpc", 0)),
        (O, PI | 2 << 24, None, (R, R, "rpc", 0)),
        (G, PI | BLIND | 2 << 26, None, (R, R, "rpc", 1)),
        (Y, PI | BLIND | 3 << 26, None, (G, O, "gpc", 0)),
        (Y, PI, dict(ynia=0), ("default", Y, "ypc", 0)),
    )
    for color, mode, nias, (tag_want, fcl_want, counter, recoloured) in cases:
        f, labels = rig(rfca=color << 26)
        words = actions(labels)
        words.update(nias or {})
        write_profile(f, 0, mode=mode, **words)
        tag, ic = run(f, udp4())
        entry = read_profile(f, 0)
        eq((tag, fcl(ic), entry[counter], entry["rypc"] + entry["rrpc"]), (tag_want, fcl_want, 1, recoloured),
           f"COLOR {color} MODE {mode:#x}")


def _sequence(f, n, frame=None):
    return [run(f, frame or udp4())[0] for _ in range(n)]


def test_rfc2698_packet_mode():
    """RFC-2698 colour-blind, PACKET mode, rates 0: CBS 3 and PBS 8 tokens give 3 GREEN (both buckets), 5 YELLOW
    (P only), then RED; buckets end empty; RYPC/RRPC count every YELLOW/RED (colour-blind); global counters with
    STEN.  Colour-aware with a YELLOW pre-colour: never GREEN."""
    f, labels = rig(gcr=EN | STEN | DAR)
    write_profile(f, 0, mode=PI | BLIND | RFC2698 | PKT, cbs=3, pbs=8, cts=0xFFFFFFFF, pts=0xFFFFFFFF, **actions(labels))
    eq(_sequence(f, 11), [G] * 3 + [Y] * 5 + [R] * 3, "colours")
    e = read_profile(f, 0)
    eq([e[k] for k in ("cts", "pts", "gpc", "ypc", "rpc", "rypc", "rrpc")], [0, 0, 3, 5, 3, 5, 3], "entry")
    eq([f.host_read32(r) for r in (RPC, YPC, RRPC, RYPC, TPC, FLMC)], [3, 5, 3, 5, 11, 0], "global counters")
    f, labels = rig(rfca=Y << 26)
    write_profile(f, 0, mode=PI | RFC2698 | PKT, cbs=3, pbs=4, cts=0xFFFFFFFF, pts=0xFFFFFFFF, **actions(labels))
    eq(_sequence(f, 6), [Y] * 4 + [R] * 2, "colour-aware, YELLOW pre-colour")
    e = read_profile(f, 0)
    eq((e["cts"], e["rypc"], e["rrpc"]), (3 << 30, 0, 2), "C untouched (3 in 2 integer bits); RED recoloured only")


def test_rfc4115_board_comparisons():
    """RFC-4115 as the board does it (policer_result, 2026-11-22): GREEN if B <= CTS, else YELLOW if B <= ETS (the
    RM writes <).  CBS 3, EBS 4, one token per packet: 3 GREEN, 4 YELLOW, then RED, both buckets empty."""
    f, labels = rig()
    write_profile(f, 0, mode=PI | BLIND | RFC4115 | PKT, cbs=3, pbs=4, cts=0xFFFFFFFF, pts=0xFFFFFFFF, **actions(labels))
    eq(_sequence(f, 9), [G] * 3 + [Y] * 4 + [R] * 2, "colours")
    e = read_profile(f, 0)
    eq((e["cts"], e["pts"]), (0, 0), "both buckets empty")


def test_refill_by_timestamp():
    """Refill TDIFF * rate (ASSUMED: TIMESTAMP = FMFP_TSP with 16 + FPP fraction bits).  FPP -16: whole ticks,
    1.0 token per tick; FPP 0: 0x8000 ticks are half a unit, half a token."""
    f, labels = rig()
    write_profile(f, 0, mode=PI | BLIND | RFC2698 | PKT | 0x10 << 16, cir=0x10000, pir=0x10000, cbs=1, pbs=1,
                  cts=0xFFFFFFFF, pts=0xFFFFFFFF, **actions(labels))
    out = _sequence(f, 2)
    f.clock += 1
    out += _sequence(f, 1)
    eq(out, [G, R, G], "integer timestamp")
    eq(read_profile(f, 0)["lts"], f.clock & 0xFFFFFFFF, "LTS = the last timestamp")
    write_profile(f, 1, mode=PI | BLIND | RFC2698 | PKT, cir=0x10000, pir=0x10000, cbs=1, pbs=1, lts=f.clock,
                  cts=0, pts=0, **actions(labels))
    f.host_write32(BMI + RX_PORT * 0x1000 + 0x028, 0x4C8001)
    out = []
    for _ in range(2):
        f.clock += 0x8000
        out += _sequence(f, 1)
    eq(out, [R, G], "half a token, then a whole one")


def test_byte_mode_frame_length():
    """BYTE mode (RM MODE[FLS], [RBFLS], [FCS]): L3 length = FD length - IPOffset_1, with FCS not counted at L3;
    L2 and full length count the stripped FCS.  ARP has no IP offset: rolled back to L2 (RBFLS 0) or the full
    length (RBFLS 1), FD status FLM, FMPL_FLMC (with STEN)."""
    frame = udp4()
    l3 = len(frame) - 14
    for fls, rbfls, which, size, mismatch in ((0xB, 0, frame, l3, False), (0x3, 0, frame, len(frame) + 4, False),
                                             (0xF, 0, frame, len(frame) + 4, False), (0xB, 0, ARP, len(ARP) + 4, True),
                                             (0xB, 1, ARP, len(ARP) + 4, True)):
        f, labels = rig(gcr=EN | STEN | DAR)
        mode = PI | BLIND | RFC2698 | fls << 12 | rbfls << 11 | 1 << 10
        write_profile(f, 0, mode=mode, cbs=1024, pbs=2048, cts=0xFFFFFFFF, pts=0xFFFFFFFF, **actions(labels))
        tag, ic = run(f, which)
        e = read_profile(f, 0)
        eq((tag, e["cts"], e["pts"]), (G, (1024 - size) << 21, (2048 - size) << 20), f"FLS {fls:#x} RBFLS {rbfls}")
        eq((bool(int.from_bytes(ic[0x0C:0x10], "big") & 0x100), f.host_read32(FLMC)), (mismatch, int(mismatch)),
           "FLM and FLMC")
    f, labels = rig()                                                       # exactly the bucket: B > CTS is false
    write_profile(f, 0, mode=PI | BLIND | RFC2698 | 0xB << 12, cbs=l3, pbs=4 * l3, cts=0xFFFFFFFF, pts=0xFFFFFFFF,
                  **actions(labels))
    eq(_sequence(f, 2), [G, Y], "B = CBS passes once")


def test_concatenation():
    """A profile action may be the Policer again (RM 5.11.6.5): blind YELLOW profile 1 -> profile 2 (aware
    pass-through) -> YELLOW action; both count.  A loop is refused."""
    f, labels = rig(rfpne=0x4C8001)
    write_profile(f, 1, mode=PI | BLIND | 1 << 26, **dict(actions(labels), ynia=V | 0x4C8002))
    write_profile(f, 2, mode=PI, **actions(labels))
    tag, ic = run(f, udp4())
    eq((tag, fcl(ic), read_profile(f, 1)["ypc"], read_profile(f, 2)["ypc"]), (Y, Y, 1, 1), "concatenated")
    write_profile(f, 2, mode=PI, **dict(actions(labels), ynia=V | 0x4C8002))
    raises(ModelError, lambda: run(f, udp4()), "profile 2 -> profile 2")


def test_refusals():
    """FMPL_GCR[EN] clear, a debug trace, reserved NIA bits, ALG 0b11, a reserved FLS."""
    f, labels = rig(gcr=0)
    write_profile(f, 0, mode=PI, **actions(labels))
    raises(ModelError, lambda: run(f, udp4()), "EN clear")
    f, labels = rig()
    f.host_write32(DTRCR, 1)
    raises(ModelError, lambda: run(f, udp4()), "debug trace")
    f, labels = rig(rfpne=0x4C8100)
    write_profile(f, 0, mode=PI | BLIND | (1 << 26), **actions(labels))
    eq(run(f, udp4())[0], Y, "reserved NIA bit ignored (board)")
    f, labels = rig()
    write_profile(f, 0, mode=PI | BLIND | 3 << 28 | (1 << 26), **actions(labels))
    eq(run(f, udp4())[0], Y, "ALG 0b11 acts as pass-through (board)")
    f, labels = rig(gcr=EN | STEN | DAR)
    write_profile(f, 0, mode=PI | RFC2698 | 0x5 << 12, cbs=100, pbs=100, cts=100 << 25, pts=100 << 25, **actions(labels))
    tag, ic = run(f, udp4())
    eq((tag, int.from_bytes(ic[0x0C:0x10], "big") & 0x100, f.host_read32(FLMC)), (G, 0x100, 1),
       "reserved FLS rolls back with FLM + FLMC (board)")
    # L3 byte mode with FCS=1 and ST_FCS=1 when fd_length - offset < 4 (unverified on hardware)
    from fman_emu.policer import Policer, GCR, PAR, PE, MODE, CBS, PBS, CTS, FLMC as P_FLMC, FLS_L3, ST_FCS, ST_FLM
    p = Policer()
    p.write32(GCR, 0xE0000000)
    p.write32(PE + 4 * MODE, PI | RFC4115 | FLS_L3 << 12 | 1 << 10)
    p.write32(PE + 4 * CBS, 100)
    p.write32(PE + 4 * PBS, 100)
    p.write32(PE + 4 * CTS, 100 << 25)
    p.write32(PAR, 0x8000FFFF)
    ic = bytearray(0x40)
    ic[0x08:0x0C] = (14).to_bytes(4, "big")
    ic[0x0C:0x10] = ST_FCS.to_bytes(4, "big")
    ic[0x20 + 0x1B] = 14
    p.process(0x8000, 0x10, ic, 0)                                          # board: underflow rolls back to L2 + sets FLM
    eq((int.from_bytes(ic[0x0C:0x10], "big") & ST_FLM, p.read32(P_FLMC), p.profile(0)[CTS] >> 25),
       (ST_FLM, 1, 100 - 14), "negative L3 length after FCS subtraction rolls back to L2 (board)")


def main(argv):
    only = argv[argv.index("-k") + 1] if "-k" in argv else ""
    tests = [(k, v) for k, v in globals().items() if k.startswith("test_") and only in k and callable(v)]
    failed = []
    for name, fn in tests:
        try:
            fn()
            print(f"ok {name}")
        except Exception:
            failed.append(name)
            print(f"FAIL {name}")
            traceback.print_exc()
    print(f"policer: {len(tests) - len(failed)}/{len(tests)} passed" + (f", failed: {failed}" if failed else ""))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
