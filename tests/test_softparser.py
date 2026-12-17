#!/usr/bin/env python3
"""Self-test of the soft parser model (fman_emu/parser.py SoftParser and parse_array): sequences attached
after the IPv6 HXS, written here from the fmc soft-parser assembler's encodings (test-only instruction words,
no copied soft-parser code).  The expected NIA, Parse Result and parse outcome are worked out from the
encodings, not taken from the model.

    python3 tests/test_softparser.py [-k substring]
"""
import os
import struct
import sys
import traceback

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from fman_emu.parser import (IPV6_HXS, L4R, SSA_EN, ParserUnmodelled, SoftParser,  # noqa: E402
                             parse, parse_array)

SEQ = 0x20                                   # sequence start, in words

NIA_STORE = 0x0800 | 2 << 7 | 0x5F           # store IV -> RA 0x5d..0x5f (3 bytes): the post-parse NIA
END = 0x1800 | 0x3FF                         # jump to END_PARSE
RETURN = 0x1800 | 0x3FE                      # jump to RETURN_HXS (the hard HXS's successor continues)
LOAD_VERSION = 0x8000 | 7 << 7 | 7 << 1      # load frame-window bits 0..7 (the IPv6 first byte) -> WR0
CMP_EQ = 0x4000                              # if WR0 == IV(1 word) jump to label


def iv(value, words):
    """IV words follow the instruction low 16 bits first."""
    return [value >> 16 * k & 0xFFFF for k in range(words)]


def code(words, at=SEQ):
    image = bytearray(0x800)
    for k, w in enumerate(words):
        struct.pack_into(">H", image, 2 * (at + k), w)
    return bytes(image)


def udp6(src_port=1234, dst_port=5678, payload=b"x" * 12):
    eth = bytes.fromhex("020000000002020000000001") + b"\x86\xdd"
    udp = struct.pack(">HHHH", src_port, dst_port, 8 + len(payload), 0) + payload
    ip = struct.pack(">IHBB", 0x60000000, len(udp), 17, 64) + bytes(range(16)) + bytes(range(16, 32))
    return eth + ip + udp


def run(words, nia=0x440000):
    config = [0] * 32
    config[2 * IPV6_HXS] = SSA_EN | SEQ
    pr, ic = bytearray(32), bytearray(32)
    status, end, out = parse_array(udp6(), pr, 0, 0, config, ic=ic, nia=nia, soft=SoftParser(code(words)))
    return status, end, out, pr


def eq(got, want, what):
    if got != want:
        raise AssertionError(f"{what}: got {got!r}, want {want!r}")


def test_store_nia_and_end_parse():
    status, end, nia, pr = run([NIA_STORE, *iv(0x4C0000, 2), END])
    eq(nia, 0x4C0000, "NIA written by the sequence")
    eq(pr[L4R], 0, "END_PARSE stops before the UDP HXS")


def test_return_continues_with_udp():
    status, end, nia, pr = run([NIA_STORE, *iv(0x123456, 2), RETURN])
    eq(nia, 0x123456, "NIA written by the sequence")
    ref = bytearray(32)
    parse(udp6(), ref)
    eq(pr[L4R], ref[L4R], "RETURN_HXS lets the UDP HXS run as without a sequence")


def test_window_load_and_compare():
    words = [LOAD_VERSION, CMP_EQ | SEQ + 7, 0x0060,          # 0x20..0x22: WR0 = first IPv6 byte; == 0x60 -> 0x27
             NIA_STORE, *iv(0x222222, 2), END,               # 0x23..0x26: not taken
             NIA_STORE, *iv(0x111111, 2), END]               # 0x27..0x2a
    eq(run(words)[2], 0x111111, "compare equal takes the label")
    words[2] = 0x0061
    eq(run(words)[2], 0x222222, "compare unequal falls through")


def test_refusals():
    try:
        run([0x0008])
    except ParserUnmodelled:
        pass
    else:
        raise AssertionError("an unmodelled case instruction is refused")
    try:
        run([0x1800 | SEQ])                                   # jumps to itself: cycle limit
    except ParserUnmodelled:
        pass
    else:
        raise AssertionError("an endless sequence is refused")
    # Out-of-bounds store slices (negative start from end < n - 1) must be refused instead of wrapping/resizing
    for label, words in (
        ("RA store start < 0", [0x2800 | 3 << 8 | 1 << 1, END]),           # end=1, n=4 -> start=-2
        ("IV store start < 0", [0x0800 | 3 << 7 | 1, 0, 0, END]),          # end=1, n=4 -> start=-2
    ):
        try:
            run(words)
        except ParserUnmodelled:
            pass
        else:
            raise AssertionError(f"{label} should be refused")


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
    print(f"soft parser: {len(tests) - len(failed)}/{len(tests)} passed" + (f", failed: {failed}" if failed else ""))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
