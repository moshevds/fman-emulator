#!/usr/bin/env python3
"""Self-test of fman_emu/keygen.py through fman_emu/hw.py: a normal-mode Rx port whose frames go to the
hard parser, then KeyGen, then a controller program (written here) that copies IC 0x00..0x87 to MURAM.

Expected keys, hashes and KDFV-derived values are computed here from the frame bytes, the RM formulas
(section 5.10) and a bit-by-bit CRC written for the test (NXP FMD's convention: reflected
CRC-64-ECMA-182, initial value all ones, no final XOR), independently of fman_emu.keygen.

    python3 tests/test_keygen.py [-k substring]
"""
import os
import struct
import sys
import traceback

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
from fman_emu.hw import BMI, PRS, ModelError  # noqa: E402
from fman_emu.keygen import KeyGenUnmodelled, crc64  # noqa: E402
from test_hw_model import DATA, RX_PORT, eq, raises, normal_mode, _ipv4, _udp, ETH, A, B  # noqa: E402

KG = 0xC1000
GCR, GDV0R, GDV1R, FDOR, AR, WIN = KG, KG + 0x44, KG + 0x48, KG + 0x40, KG + 0x1FC, KG + 0x100
GO, RW, ER = 1 << 31, 1 << 30, 1 << 29
NAMES = ("mode", "ekfc", "ekdv", "bmch", "bmcl", "fqb", "hc", "ppc", "gec0", "gec1", "gec2", "gec3", "gec4", "gec5",
         "gec6", "gec7", "spc", "dv0", "dv1", "ccbs", "mv", "om", "vsp")
FIVE_TUPLE = 0x001C0006                       # IPSRC_1, IPDST_1, PTYPE_1, L4PSRC, L4PDST (board N8)


def fmd_crc(data):
    crc = (1 << 64) - 1
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xC96C5795D7870F42 if crc & 1 else 0)
    return crc


def scheme(**fields):
    words = dict.fromkeys(NAMES, 0)
    words["bmcl"] = 0xFFFFFFFF
    words.update(fields)
    return [words[n] for n in NAMES]


def write_scheme(f, n, words, port=0, wsel=0x80):
    for k, w in enumerate(words):
        f.host_write32(WIN + 4 * k, w)
    f.host_write32(AR, GO | n << 16 | wsel << 8 | port)
    return f.host_read32(AR)


def write_partition(f, port, sp, cpp=0):
    f.host_write32(WIN, sp)
    f.host_write32(WIN + 4, cpp)
    f.host_write32(AR, GO | 2 << 24 | 0xC0 << 8 | port)


def write_plans(f, group, entries):
    for k, w in enumerate(entries):
        f.host_write32(WIN + 4 * k, w)
    f.host_write32(AR, GO | 1 << 24 | group << 16 | 0xFF << 8)


def _dump(tag):
    return "    lihi16 r3, 0x3\n" + "".join(
        f"    memw.read.s0 0x4, r26, {4 * n:#x}\n    memw.write.s0 0x4, r3, {0x200 + 4 * n:#x}\n" for n in range(34)) + f"""\
    li16 r4, {tag:#x}
    memw.write.s0 0x4, r3, 0x290
    lihi16 r5, 0x50
    ori16 r5, 0xc0
    task.boundary preserve, r5
"""


KG_DUMP = "    park.cont 0x0\nrx_entry:\n" + _dump(1) + "rx_default:\n" + _dump(2) + "rx_filled:\n    nop\n"


def rig(rfpne=0x480100, lcv_masks=None):
    """Rx port: parser, then KeyGen (`rfpne`); scheme NIA -> rx_entry (tag 1), DEFNIA -> rx_default (tag 2)."""
    f, labels = normal_mode(KG_DUMP)
    f.host_write32(PRS + 0x844, 1)
    block = BMI + RX_PORT * 0x1000
    for hxs, mask in (lcv_masks or {}).items():
        f.host_write32(block + 0x800 + 8 * hxs + 4, mask)
    f.host_write32(block + 0x020, 0x440000)
    f.host_write32(block + 0x028, rfpne)
    f.host_write32(GCR, 0x80000000 | labels["rx_default"])
    write_partition(f, RX_PORT, 0x80000000)
    return f, labels


def run(f, frame):
    f.host_write32(DATA + 0x290, 0)
    f.receive(RX_PORT, frame)
    f.run()
    ic = b"".join(f.muram.r32(DATA + 0x200 + 4 * n).to_bytes(4, "big") for n in range(34))
    return f.muram.r32(DATA + 0x290), ic


def udp4(src=A, dst=B, sport=0x1234, dport=0x5678, payload=bytes(range(30))):
    frame = bytearray(ETH + b"\x08\x00" + _ipv4(17, _udp(payload, src, dst)))
    if (sport, dport) != (0x1234, 0x5678):    # ports changed after the checksum: validation off below
        frame[34:38] = struct.pack(">HH", sport, dport)
        frame[40:42] = b"\0\0"                # UDP checksum 0: not validated over IPv4
    return bytes(frame)


ARP = ETH + b"\x08\x06" + bytes.fromhex("0001080006040001") + ETH[6:] + A + bytes(6) + B + bytes(18)


def five_tuple(frame):
    return frame[26:30] + frame[30:34] + frame[23:24] + frame[34:36] + frame[36:38]


# ------------------------------------------------------------------------------------------------------
def test_hash_is_the_fmd_crc():
    """The model's hash is NXP FMD's crc64_compute: CRC-64/XZ without its final XOR, and FMD's table."""
    eq(crc64(b"123456789") ^ ((1 << 64) - 1), 0x995DC9BBDF1939FA, "CRC-64/XZ check value after the final XOR")
    for data in (b"", b"\x00", bytes(range(13)), b"\xff" * 56):
        eq(crc64(data), fmd_crc(data), f"bitwise reference over {len(data)} bytes")
    eq(crc64(b"\x01", 0), 0xB32E4CBE03A75F6F, "FMD table entry 1 (crc64.h)")


def test_indirect_access():
    """FMKG_AR (RM 5.10.3.11): write and read a scheme through the window; SPC kept when WSEL[0] is clear;
    a scheme outside the port's partition sets ER and is not written; plan groups; unwritten entries."""
    f, _ = rig()
    words = scheme(mode=0x80000016, ekfc=FIVE_TUPLE, hc=0x80FFFFFF, spc=7)
    eq(write_scheme(f, 3, words) & (GO | ER), 0, "GO clears, no error")
    for k in range(23):
        f.host_write32(WIN + 4 * k, 0xDEADBEEF)
    f.host_write32(AR, GO | RW | 3 << 16)
    eq([f.host_read32(WIN + 4 * k) for k in range(23)], words, "read back")
    write_scheme(f, 3, scheme(mode=0x80000016, spc=99), wsel=0)
    f.host_write32(AR, GO | RW | 3 << 16)
    eq(f.host_read32(WIN + 0x40), 7, "SPC kept with WSEL[0] clear")
    write_partition(f, RX_PORT, 0x80000000)
    eq(write_scheme(f, 3, scheme(), port=RX_PORT) & ER, ER, "scheme 3 is not in port 0x10's partition")
    f.host_write32(AR, GO | RW | 3 << 16)
    eq(f.host_read32(WIN + 4), 0, "scheme 3 unchanged (EKFC of the last write with HPORTID 0)")
    write_plans(f, 5, list(range(8)))
    f.host_write32(AR, GO | RW | 1 << 24 | 5 << 16)
    eq([f.host_read32(WIN + 4 * k) for k in range(8)], list(range(8)), "plan group 5")
    f.host_write32(AR, GO | RW | 9 << 16)
    eq([f.host_read32(WIN + 4 * k) for k in range(23)], [0] * 23, "a scheme never written reads as zeros (RM 5.10.5)")


def test_five_tuple_as_board_n8():
    """N8's first scheme (direct scheme 0, NO_FQID_GEN, BMCL 0): 13-byte key in EKFC order, IC+0x1c =
    0x0d480100 (KS + HPNIA = FMBM_RFPNE), the hash at IC+0x48, scheme NIA reached; FQID left alone."""
    f, labels = rig()
    write_scheme(f, 0, scheme(mode=0x80000000 | labels["rx_entry"], ekfc=FIVE_TUPLE, bmcl=0, hc=0x80FFFFFF,
                              ppc=0x10000000, vsp=0x80000000))
    frame = udp4()
    tag, ic = run(f, frame)
    key = five_tuple(frame)
    eq(tag, 1, "scheme NIA")
    eq(ic[0x1C:0x20], bytes.fromhex("0d480100"), "KS 13, HPNIA")
    eq(ic[0x50:0x50 + 13], key, "key")
    eq(int.from_bytes(ic[0x48:0x50], "big"), fmd_crc(key), "hash")
    eq(int.from_bytes(ic[0x10:0x14], "big"), DATA + 0x100, "ICAD FQID = FMBM_RFQID (no FQID generation)")
    eq(int.from_bytes(ic[0x0C:0x10], "big"), 0x04, "FD status: the parser's L4CV only")


def test_port_mac_type_with_bmcl_zero():
    """N8's third scheme (PORTID, MACDST, MACSRC, ETYPE) with BMCL = 0: bit-mask command 0 (EKFC bit 0,
    offset 0, mask 0) zeroes the PORTID byte, as the board showed; with BMCL's reset value it is 0x10."""
    for bmcl, first in ((0, 0x00), (0xFFFFFFFF, RX_PORT)):
        f, labels = rig()
        write_scheme(f, 0, scheme(mode=0x80000000 | labels["rx_entry"], ekfc=0xE4000000, bmcl=bmcl, hc=0x80FFFFFF,
                                  ppc=0x10000000, vsp=0x80000000))
        frame = udp4()
        _, ic = run(f, frame)
        key = bytes([first]) + frame[0:12] + b"\x08\x00"
        eq((ic[0x1C], ic[0x50:0x50 + 15]), (15, key), f"key with BMCL {bmcl:#x}")
        eq(int.from_bytes(ic[0x48:0x50], "big"), fmd_crc(key), "hash")


def test_symmetric_hash():
    """SYM (RM 5.10.4.3.1): the hash covers src^dst once; reversed flows hash alike; the IC key is unchanged."""
    out = []
    for src, dst, sport, dport in ((A, B, 1000, 2000), (B, A, 2000, 1000)):
        f, labels = rig()
        write_scheme(f, 0, scheme(mode=0x80000000 | labels["rx_entry"], ekfc=FIVE_TUPLE, hc=0xC0FFFFFF,
                                  ppc=0x10000000, vsp=0x80000000))
        frame = udp4(src, dst, sport, dport)
        _, ic = run(f, frame)
        eq(ic[0x50:0x50 + 13], five_tuple(frame), "IC key: the fields as extracted")
        hashed = bytes(a ^ b for a, b in zip(src, dst)) + b"\x11" + struct.pack(">H", sport ^ dport)
        eq(int.from_bytes(ic[0x48:0x50], "big"), fmd_crc(hashed), "hash of the 7-byte symmetric key")
        out.append(ic[0x48:0x50])
    eq(out[0], out[1], "both directions")


def test_distribution_values():
    """KDFV = ((hash >> HSHIFT) & HMASK) | OR data[0:23]; FQID = KDFV | FQBASE; PNUM; storage profile
    (RM 5.10.4.4-7).  OR extract: frame byte 0 (0x02), mask 0xff, rotated right 16 -> 0x00000200."""
    f, labels = rig()
    shift, hmask = 8, 0x0003FC
    gec_or = 0x80000000 | 16 << 24 | 0xFF << 16 | 1 << 15 | 0x40 << 8 | 0
    ppc = 0 << 31 | 0x0F << 16 | 2 << 12 | 0x40              # shift 2, mask 0x0f, base 0x40
    vsp = 3 << 24 | 0x07 << 12 | 0x08                         # shift 3, mask 7, KSPID 8
    write_scheme(f, 0, scheme(mode=0x80000000 | labels["rx_entry"], ekfc=FIVE_TUPLE, fqb=0x4000,
                              hc=shift << 24 | hmask, ppc=ppc, vsp=vsp, om=0x00000001, gec0=gec_or))
    frame = udp4()
    _, ic = run(f, frame)
    digest = fmd_crc(five_tuple(frame))
    kdfv = ((digest >> shift) & hmask) | (0x00000200 >> 8)
    eq(int.from_bytes(ic[0x11:0x14], "big"), kdfv | 0x4000, "FQID")
    eq(ic[0x15], ((kdfv >> 2) & 0x0F) | 0x40, "PNUM")
    eq(ic[0x10], ((kdfv >> 3) & 7) | 8, "B0 = relative storage profile")
    eq(ic[0x14] & 1, 1, "VSPE from FMKG_SE_OM")


def test_defaults_and_validation():
    """Absent or erroneous headers give the selected default values (RM Table 5-374): IPADV = SE_DV0,
    PTYPEDV = SE_DV1, L4PDV = GDV1R; IPv4 sizes for absent IP headers."""
    for frame in (ARP, ETH + b"\x08\x00" + _ipv4(17, _udp(bytes(30), A, B), bad=True)):
        f, labels = rig()
        f.host_write32(GDV1R, 0x55667788)
        write_scheme(f, 0, scheme(mode=0x80000000 | labels["rx_entry"], ekfc=FIVE_TUPLE, ekdv=2 << 18 | 3 << 16 | 1 << 8,
                                  hc=0x80FFFFFF, ppc=0x10000000, vsp=0x80000000, dv0=0x11223344, dv1=0xAABBCCDD))
        _, ic = run(f, frame)
        key = bytes.fromhex("11223344 11223344 aa 5566 5566")
        eq((ic[0x1C], ic[0x50:0x50 + 13]), (13, key), "default key")


def test_generic_extracts_masks_and_eof():
    """GEC hash extracts (frame start; IPv4 with validation), the GEC last-byte mask, a bit-mask command on a
    generic extract, and an extract beyond the parsed headers: default value + FD status EOF."""
    f, labels = rig()
    gec0 = 0x80000000 | 5 << 24 | 0xF0 << 16 | 0x40 << 8 | 6              # MAC SA, last byte & 0xf0
    gec1 = 0x80000000 | 7 << 24 | 0xFF << 16 | 0x0B << 8 | 12             # IPv4 src + dst
    gec2 = 0x80000000 | 2 << 29 | 1 << 24 | 0xFF << 16 | 0x40 << 8 | 60   # 2 bytes at 60: beyond the parse end
    bmch = 0x21 << 26 | 1 << 16 | 0x3F << 20 | 0x3F << 10 | 0x3F << 4     # command 0: GEC1 byte 1
    write_scheme(f, 0, scheme(mode=0x80000000 | labels["rx_entry"], gec0=gec0, gec1=gec1, gec2=gec2, bmch=bmch,
                              bmcl=0x0FFFFFFF, hc=0x80FFFFFF, ppc=0x10000000, vsp=0x80000000, dv0=0xCAFEF00D))
    frame = udp4()
    _, ic = run(f, frame)
    mac = frame[6:11] + bytes([frame[11] & 0xF0])
    ips = bytearray(frame[26:34])
    ips[1] &= 0x0F
    key = mac + bytes(ips) + b"\xca\xfe"
    eq((ic[0x1C], ic[0x50:0x50 + 16]), (16, key), "key")
    eq(int.from_bytes(ic[0x0C:0x10], "big"), 0x8004, "FD status EOF (and the parser's L4CV)")


def test_indirect_selection_and_ccbase():
    """Indirect selection (RM 5.10.4.1.2): QLCV = LCV & plan entry; the first scheme of the partition whose
    match vector the QLCV contains; none -> NSS and FMKG_GCR[DEFNIA].  CCEN: CCO into IC+0x1b."""
    masks = {0: 0x80000000, 5: 0x20000000, 11: 0x04000000}           # ETH, IPv4, UDP line-up masks
    f, labels = rig(rfpne=0x480200, lcv_masks=masks)
    entry = 0x80000000 | labels["rx_entry"]
    write_scheme(f, 1, scheme(mode=entry | 0x8 << 24, mv=0x24000000, fqb=0x111, ccbs=0x24000000,
                              ppc=0x10000000, vsp=0x80000000))
    write_scheme(f, 2, scheme(mode=entry | 0x8 << 24, mv=0x80000000, fqb=0x222, ccbs=0x24000000,
                              ppc=0x10000000, vsp=0x80000000))
    write_partition(f, RX_PORT, 0x60000000)
    raises(ModelError, lambda: run(f, udp4()), "classification plan entry never written")
    f, labels = rig(rfpne=0x480200, lcv_masks=masks)
    for n, fqb in ((1, 0x111), (2, 0x222)):
        write_scheme(f, n, scheme(mode=entry | 0x8 << 24, mv=(0x24000000, 0x80000000)[n - 1], fqb=fqb,
                                  ccbs=0x24000000, ppc=0x10000000, vsp=0x80000000))
    write_partition(f, RX_PORT, 0x60000000)
    write_plans(f, 0, [0xFFFFFFFF] * 8)
    tag, ic = run(f, udp4())
    eq((tag, int.from_bytes(ic[0x11:0x14], "big"), ic[0x1B]), (1, 0x111, 0xB0), "UDP: scheme 1, CCO 0b1011")
    tag, ic = run(f, ARP)
    eq((tag, int.from_bytes(ic[0x11:0x14], "big"), ic[0x1B]), (1, 0x222, 0x80), "ARP: scheme 2, CCO = CCOBASE")
    write_partition(f, RX_PORT, 0x40000000)
    tag, ic = run(f, ARP)
    eq((tag, int.from_bytes(ic[0x0C:0x10], "big"), int.from_bytes(ic[0x10:0x14], "big"), ic[0x1C]),
       (2, 0x4000, DATA + 0x100, 0), "no scheme: DEFNIA, NSS, ICAD and KS untouched")


def test_refusals():
    """KeyGen disabled, a key over 56 bytes and a directly selected scheme never written are refused."""
    f, labels = rig()
    f.host_write32(GCR, labels["rx_default"])
    write_scheme(f, 0, scheme(mode=0x80000000 | labels["rx_entry"], ekfc=FIVE_TUPLE))
    raises(ModelError, lambda: run(f, udp4()), "FMKG_GCR[EN] clear")
    f, labels = rig()
    gec = 0x80000000 | 15 << 24 | 0xFF << 16 | 0x40 << 8
    write_scheme(f, 0, scheme(mode=0x80000000 | labels["rx_entry"], **{f"gec{n}": gec for n in range(4)}))
    tag, ic = run(f, udp4())
    eq((tag, int.from_bytes(ic[0x0C:0x10], "big") & 0x2000, ic[0x1C]), (1, 0x2000, 56), "64-byte key sets KSO and KS=56")
    f, labels = rig(rfpne=0x480105)
    raises(ModelError, lambda: run(f, udp4()), "scheme 5 never written")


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
    print(f"keygen: {len(tests) - len(failed)}/{len(tests)} passed" + (f", failed: {failed}" if failed else ""))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
