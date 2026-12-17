#!/usr/bin/env python3
"""Self-test of fman_emu/hw.py: the FMan hardware around the controllers.

Each test assembles a short program written for the test, boots it (I-RAM word 0
on all four controllers), and drives the model through host register writes,
frames and the clock.  The behaviours checked are the board measurements the
model cites (sources listed in the hw.py docstring); expected values are
computed here, independently of fman_emu.hw.

    python3 tests/test_hw_model.py [-k substring]
"""
import os
import struct
import sys
import traceback

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from fman_emu.core import Unimplemented  # noqa: E402
from fman_emu.board import Board  # noqa: E402
from fman_emu.hw import BMI, FPM, PRS, MEMAC, MEMAC_STRIDE, Fman, ModelError  # noqa: E402

EXTC, EXT1, TIMER0, PRC = FPM + 0x74, FPM + 0x78, FPM + 0x58, FPM + 0x04
DATA = 0x30000                      # MURAM words the test programs use (above the internal buffers)
DDR = 0x80000000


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


# Every controller parks its reset context at `work` (the model's TNUMs 0..3; on the board a reset
# context's task.info reads 0, so which TNUM ran is taken from the scheduler).  Request line 0 names
# TNUM 0 (FMFP_EXT1 = 0), so `trigger` runs `work` once as TNUM 0, on whichever controller.
# `tick` (used by the request-line tests) counts its runs in DATA + 0 and records task.info.
TICK = """
    park.cont work
work:
    lihi16 r3, 0x3
    memw.read.s0 0x2, r3, 0x0
    addi16 r2, 0x1
    memw.write.s0 0x2, r3, 0x0
    task.info r4
    memw.write.s0 0x4, r3, 0x4
    park.cont work
"""


def boot(body, **options):
    fman = Fman(profile="mono-gateway-dk", **options)
    fman.cpu.assemble(body, org=0)
    fman.reset()
    return fman


def runs(fman):
    return fman.muram.r32(DATA)


def last_tnum(fman):
    return fman.last_run


def trigger(fman):
    fman.host_write32(EXTC, 0x00800000)             # clear line 0
    fman.host_write32(EXTC, 0x80000000)             # raise it: TNUM 0 runs once
    fman.run()


# ---------------------------------------------------------------- request lines (SURF 1.2.1, EXTC)
def test_request_line_edge_and_latch():
    f = boot(TICK)
    eq((runs(f), sorted(f.parked)), (0, [0, 1, 2, 3]), "booted: four parked reset contexts, nothing run")
    f.host_write32(EXTC, 0x80000000)
    f.run()
    eq((runs(f), last_tnum(f)), (1, 0), "a raise wakes the line's parked TNUM once")
    eq(f.host_read32(EXTC) & 0xFF000000, 0x80000000, "the line stays latched (FMan does not clear it on admission)")
    f.host_write32(EXTC, 0x80000000)
    f.run()
    eq(runs(f), 1, "a raise of a latched line does nothing")
    f.host_write32(EXTC, 0x80800000)
    f.run()
    eq((runs(f), f.host_read32(EXTC) & 0xFF000000), (1, 0), "raise and clear of one line in one write only clears")
    f.host_write32(EXTC, 0x80000000)
    f.run()
    eq(runs(f), 2, "cleared, the next raise wakes again")
    f.host_write32(EXT1, 0x00020000)                # line 1 -> TNUM 2, line 0 -> TNUM 0
    f.host_write32(EXTC, 0x40000000)
    f.run()
    eq((runs(f), last_tnum(f)), (3, 2), "line 1 wakes the TNUM in byte lane 1 of FMFP_EXT1")


def test_raise_to_a_running_task_is_lost():
    """A raise that finds its task running is not delivered at the task's next park (EXTC):
    the task clears and raises its own line before it parks."""
    body = """
    park.cont work
work:
    lihi16 r3, 0x3
    memw.read.s0 0x2, r3, 0x0
    addi16 r2, 0x1
    memw.write.s0 0x2, r3, 0x0
    lihi16 r6, 0xc
    ori16 r6, 0x3074
    lihi16 r7, 0x80
    unit12.store32 r7, r6
    lihi16 r7, 0x8000
    unit12.store32 r7, r6
    park.cont work
"""
    f = boot(body)
    for n in range(1, 4):
        trigger(f)
        eq(runs(f), n, f"host clear + raise {n}: exactly one run")
        eq(f.host_read32(EXTC) & 0xFF000000, 0x80000000, "the task's own raise only latched the line")


# ---------------------------------------------------------------- request-line timers (SURF 1.2.1, TIMER)
def test_line_timer():
    f = boot(TICK)
    k = 24                                          # FMFP_TSP bit 7: an edge every 256 counts
    f.host_write32(TIMER0, (0x80 | k << 2) << 24)
    f.run()
    eq(runs(f), 0, "enabled while the bit is 0: no tick")
    f.clock = 0x80
    f.run()
    eq(runs(f), 1, "rising edge of bit 7: one tick")
    f.clock = 0xC0
    f.run()
    eq(runs(f), 1, "no edge, no tick")
    f.clock = 0x180
    f.run()
    eq(runs(f), 2, "next edge, one more")
    f.clock = 0x1000
    f.run()
    eq(runs(f), 3, "a step over several edges delivers one tick (the task was parked for the rest)")
    f.host_write32(EXTC, 0x80000000)                # wakes TNUM 0 once, latches line 0
    f.clock = 0x1080                                # edge while the task is ready, not parked
    eq(f.stats["timer_dropped"] + f.stats["timer_latched"], 1, "the tick finds the line latched")
    f.run()
    eq(runs(f), 4, "only the raise ran the task")
    f.clock = 0x1180
    f.run()
    eq(runs(f), 4, "a latched line gets no ticks")
    f.host_write32(EXTC, 0x00800000)
    f.clock = 0x1280
    f.run()
    eq(runs(f), 5, "cleared, ticks come again")
    f.host_write32(EXT1, 0x01000000)                # line 0 -> TNUM 1 (parked): ticks move with the mapping
    f.clock = 0x1380
    f.run()
    eq((runs(f), last_tnum(f)), (6, 1), "rewriting FMFP_EXT1 moves the ticks to the other parked task")


def test_line_timer_enable_while_bit_set():
    f = boot(TICK)
    f.clock = 0x80                                  # bit 7 is 1
    f.host_write32(TIMER0, (0x80 | 24 << 2) << 24)
    f.run()
    eq(runs(f), 1, "enabling while the selected bit is 1 ticks at once (free-running counter)")
    eq(f.host_read32(TIMER0), (0x80 | 24 << 2) << 24, "bits 1..0 of each byte are not stored")
    f.host_write32(TIMER0, 0xFF000000)
    eq(f.host_read32(TIMER0), 0xFC000000, "bits 1..0 of each byte are not stored")


# ---------------------------------------------------------------- BMan through the BMI (SURF 1.1, ZC v7/v8)
BMAN = """
    park.cont work
work:
    controller.id r1
    addi16 r1, 0x1
    lsl32 r1, r1, 0x1c                  ; (controller + 1) << 28: the gate value
    lihi16 r10, 0x8
    ori16 r10, 0x60
    unit12.store32 r1, r10              ; take the gate
    unit12.load32 r10, r10
    unit12.result r2
    lihi16 r9, 0x3
    memw.write.s0 0x2, r9, 0x8          ; DATA + 8: the gate as read back
    lihi16 r11, 0x8
    ori16 r11, 0x70                     ; address high
    lihi16 r12, 0x8
    ori16 r12, 0x74                     ; address low
    lihi16 r13, 0x8
    ori16 r13, 0x64                     ; command / status
    memw.read.s0 0x2, r9, 0x10          ; DATA + 0x10: the buffer to release (high, low)
    memw.read.s0 0x3, r9, 0x14
    unit12.store32 r2, r11
    unit12.store32 r3, r12
    lihi16 r4, 0x205                    ; release to pool 5
    unit12.store32 r4, r13
poll1:
    unit12.load32 r13, r13
    unit12.result r4
    brbitset14 r4, 0x0, poll1           ; bit 31: busy
    lihi16 r4, 0x105                    ; acquire from pool 5
    unit12.store32 r4, r13
poll2:
    unit12.load32 r13, r13
    unit12.result r4
    brbitset14 r4, 0x0, poll2
    unit12.load32 r11, r11
    unit12.result r5
    unit12.load32 r12, r12
    unit12.result r6
    memw.write.s0 0x5, r9, 0x18         ; DATA + 0x18: high word with the status, DATA + 0x1c: low
    memw.write.s0 0x6, r9, 0x1c
    lihi16 r4, 0x106                    ; acquire from pool 6 (empty)
    unit12.store32 r4, r13
poll3:
    unit12.load32 r13, r13
    unit12.result r4
    brbitset14 r4, 0x0, poll3
    unit12.load32 r11, r11
    unit12.result r5
    memw.write.s0 0x5, r9, 0x20         ; DATA + 0x20: high word of the failed acquire
    li16 r4, 0x0
    unit12.store32 r4, r10              ; release the gate
    park.cont work
"""


def test_bman_command_window():
    f = boot(BMAN, seed=1)
    buffer = 0x1_2345_6780
    f.muram.w32(DATA + 0x10, buffer >> 32)
    f.muram.w32(DATA + 0x14, buffer & 0xFFFFFFFF)
    trigger(f)
    gate = f.muram.r32(DATA + 8)
    eq(gate >> 28 in (1, 2, 3, 4) and not gate & 0x0FFFFFFF, True, f"gate reads back (controller + 1) << 28 ({gate:#x})")
    high, low = f.muram.r32(DATA + 0x18), f.muram.r32(DATA + 0x1C)
    eq((high >> 24 & 3, (high & 0xFFFF) << 32 | low), (2, buffer), "acquire: status 2 = a buffer, the released address")
    eq(f.muram.r32(DATA + 0x20) >> 24 & 3, 1, "acquire from an empty pool: status 1")
    eq(f.bman_log, [("release", 5, buffer), ("acquire", 5, buffer)], "BMan saw one release and one acquire")
    eq((f.pool(5), f.gate), ([], 0), "pool empty again, gate released")


def test_bman_window_needs_the_gate():
    body = """
    park.cont work
work:
    lihi16 r13, 0x8
    ori16 r13, 0x64
    lihi16 r4, 0x105
    unit12.store32 r4, r13
    park.cont work
"""
    f = boot(body)
    error = raises(ModelError, lambda: trigger(f), "a BMan command without the gate")
    eq("without holding the BMI gate" in str(error), True, f"refused for the gate ({error})")


# ---------------------------------------------------------------- normal-mode receive, QMan, transmit
# Receive port 0x10 in normal mode; its tasks enter at rx_entry, ask BMI for an external
# buffer (prepare to enqueue, 0x500002), continue at FMBM_RFENE = rx_filled and finish there.
RX_PORT, TX_PORT, FQ, BPID, VSP_BPID = 0x10, 0x30, 0x100, 7, 9


def rx_program(filled, entry_extra=""):
    return f"""
    park.cont 0x0
rx_entry:
{entry_extra}
    lihi16 r5, 0x50
    ori16 r5, 0x2
    task.boundary preserve, r5
rx_filled:
{filled}
"""


ENQUEUE = """
    li16 r18, 0x100
    task.set_fqid r18, r18
    lihi16 r5, 0x54
    task.boundary preserve, r5
"""


def normal_mode(body, *, margin=0x40, buffers=8, size=2048, fq=True, orr=False, **options):
    f = Fman(profile="mono-gateway-dk", **options)
    origin, words = f.cpu.assemble(body, org=0)
    f.reset()
    labels = _labels(body, origin, words)
    if "rx_entry" in labels:
        _receive_port(f, labels, margin, size, orr)
    f.pool(BPID).extend(DDR + 0x10000 * (n + 1) for n in range(buffers))
    if fq:
        f.fq_init(FQ, 0x800)
    tx = BMI + TX_PORT * 0x1000
    f.host_write32(tx + 0x018, 0x580000)                              # FMBM_TFDNE: QMI dequeue
    f.host_write32(tx + 0x070, 0x8000020C)                            # FMBM_TFNE: EBD | fetch
    f.host_write32(tx + 0x014, 0x202)                                 # FMBM_TICP: parse result from the buffer
    f.host_write32(tx + 0x42C, 0x500274)                              # FMQM_PnDN
    f.host_write32(tx + 0x430, 0x93001400)                            # FMQM_PnDC: sub-portal 0 = channel 0x800
    f.host_write32(tx + 0x400, 0x90000000)                            # FMQM_PnC: enabled
    f.host_write32(tx, 0x80000000)
    return f, labels


def _receive_port(f, labels, margin, size, orr):
    block = BMI + RX_PORT * 0x1000
    f.host_write32(block + 0x020, labels["rx_entry"])                 # FMBM_RFNE: the controller
    f.host_write32(block + 0x060, DATA + 0x100)                       # parameter page
    f.host_write32(block + 0x014, 0)                                  # FMBM_RICP
    f.host_write32(block + 0x01C, 0x80000000 | margin << 16)          # FMBM_REBM: margin
    f.host_write32(block + 0x070, labels["rx_filled"])                # FMBM_RFENE
    f.host_write32(block + 0x100, 0x80000000 | BPID << 16 | size)     # the port's pool
    f.host_write32(block + 0x41C, 0x5000C0)                           # FMQM_PnEN: release after the enqueue
    # FMBM_RFCA: DEAS | MA, with or without OR; the reset value 0x803c0000 has OR, MA and DEAS set (board)
    f.host_write32(block + 0x024, 0x800C0000 if orr else 0x000C0000)
    f.host_write32(block, 0x80000000)                                 # enable, normal mode


def _labels(body, origin, words):
    """Label word addresses.  The test programs have one instruction per line and no directives."""
    out, address = {}, origin
    for line in body.splitlines():
        text = line.split(";")[0].strip()
        if text.endswith(":"):
            out[text[:-1]] = address
        elif text:
            address += 1
    eq(address - origin, len(words), "label count matches the assembled size")
    return out


def ethernet(n, size=100):
    frame = bytes([n]) + bytes(5) + bytes.fromhex("020000000001") + b"\x88\xb5"
    return frame + bytes((n + i) & 0xFF for i in range(size - len(frame)))


# ---------------------------------------------------------------- hard parser (fman_emu/parser.py)
PARSE_DUMP = """
    park.cont 0x0
rx_entry:
    lihi16 r3, 0x3
""" + "".join(f"    memw.read.s0 0x4, r26, {0x20 + 4 * n:#x}\n    memw.write.s0 0x4, r3, {0x200 + 4 * n:#x}\n"
              for n in range(8)) + """    memw.read.s0 0x4, r26, 0xc
    memw.write.s0 0x4, r3, 0x220
    frame.base r4
    memw.write.s0 0x4, r3, 0x224
    memw.read.s0 0x4, r28, 0x0
    memw.write.s0 0x4, r3, 0x228
    lihi16 r5, 0x50
    ori16 r5, 0xc0
    task.boundary preserve, r5
rx_filled:
    nop
"""


def _csum(data):
    data = bytes(data) + (b"\0" if len(data) & 1 else b"")
    total = sum(struct.unpack(f">{len(data) // 2}H", data))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return total


def _ipv4(proto, payload, src=bytes([10, 0, 0, 1]), dst=bytes([10, 0, 0, 2]), bad=False):
    header = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(payload), 1, 0, 64, proto, 0, src, dst))
    header[10:12] = struct.pack(">H", (~_csum(header) & 0xFFFF) ^ (1 if bad else 0))
    return bytes(header) + payload


def _l4(proto, header, payload, src, dst, length=None, zero=False, v6=False):
    segment = bytearray(header + payload)
    at = 16 if proto == 6 else 6
    if not zero:
        pseudo = src + dst + (struct.pack(">IxxxB", len(segment), proto) if v6 else struct.pack(">xBH", proto, len(segment)))
        segment[at:at + 2] = struct.pack(">H", ~_csum(pseudo + segment) & 0xFFFF)
    return bytes(segment)


def _udp(payload, src, dst, v6=False, zero=False):
    return _l4(17, struct.pack(">HHHH", 0x1234, 0x5678, 8 + len(payload), 0), payload, src, dst, zero=zero, v6=v6)


ETH = bytes.fromhex("020000000002 020000000001")
A, B = bytes([10, 0, 0, 1]), bytes([10, 0, 0, 2])
UDP4 = ETH + b"\x08\x00" + _ipv4(17, _udp(bytes(range(30)), A, B))


def _parsed(frame, rfne=0x440000):
    f, labels = normal_mode(PARSE_DUMP)
    f.host_write32(PRS + 0x844, 1)                                    # FMPR_RPIMAC: PEN
    block = BMI + RX_PORT * 0x1000
    f.host_write32(block + 0x020, rfne)                               # FMBM_RFNE: the parser
    f.host_write32(block + 0x028, labels["rx_entry"])                 # FMBM_RFPNE: then the controller
    f.receive(RX_PORT, frame)
    f.run()
    words = [f.muram.r32(DATA + 0x200 + 4 * n) for n in range(11)]
    return f, words[:8], words[8], words[9], words[10]


def test_parser_ipv4_udp_as_on_the_board():
    """FHW-224's Ethernet/IPv4/UDP parse result (frame at internal offset 0 here, 0xc0 there; logical
    port = PortID 0x10 by the FMBM_RPRI reset value): with checksum validation off (DCL4C) the board's
    words, running sum 0xffff, and the exact syndrome 0x0100 when the checksum is XORed with 0x100."""
    want = [0x10008000, 0x80004800, 0x5678FFFF, 0, 0xFFFF1700, 0xFFFFFF0C, 0xFFFFFF0E, 0x0EFF222A]
    f, pr, status, base, word = _parsed(UDP4, rfne=0x10440000)
    eq(pr, want, "parse result")
    eq(status, 0x10000000, "FD status: only the DCL4C the port asked for")
    eq((base & 0xFF, word), (0x2A, int.from_bytes(UDP4[0x2A:0x2E], "big")),
       "frame window at the parse end; a word read at displacement 0 starts there (board, parser_result 2026-11-22)")
    bad = bytearray(UDP4)
    bad[40] ^= 0x01                                                   # UDP checksum XOR 0x0100
    _, pr, status, _, _ = _parsed(bytes(bad), rfne=0x10440000)
    eq(pr, want[:2] + [0x56780100] + want[3:], "syndrome 0x0100, nothing else changes")


def test_parser_checksum_validation():
    """RM 5.9.4.7.14/15 and N7: validation sets L4R bit 7 on a good datagram and leaves the FD status;
    a bad one gives an L4R checksum error and FD status 0x24 (PHE | L4CV)."""
    _, pr, status, _, _ = _parsed(UDP4)
    eq((pr[1] >> 8 & 0xFF, status), (0x49, 0x04), "valid UDP: validated, FD status L4CV (board 2026-11-22)")
    bad = bytearray(UDP4)
    bad[41] ^= 0x01
    _, pr, status, _, _ = _parsed(bytes(bad))
    syndrome = _csum(A + B + struct.pack(">xBH", 17, 38) + bytes(bad[34:]))
    eq((pr[1] >> 8 & 0xFF, status, pr[2] & 0xFFFF), (0x54, 0x24, syndrome), "bad UDP checksum")
    v6 = bytes.fromhex("20010db8000000000000000000000001"), bytes.fromhex("20010db8000000000000000000000002")
    udp = _udp(bytes(16), *v6, v6=True, zero=True)
    frame = ETH + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(udp), 17, 64) + v6[0] + v6[1] + udp
    _, pr, status, _, _ = _parsed(frame)
    eq((pr[0] & 0xFFFF, pr[1] >> 16, pr[1] >> 8 & 0xFF, status), (0x8000, 0x4000, 0x54, 0x24),
       "IPv6/UDP with checksum 0: an error (N7)")
    eq((pr[6] & 0xFF, pr[7] >> 8 & 0xFF), (14, 54), "IPOffset_1, L4Offset")


def test_parser_frame_longer_than_its_bytes():
    """parse_array's `length`: a frame of which only the first bytes are readable (NXP v106's reassembled IPv6
    frame, board 2026-11-23: 1062 bytes, 558 in internal memory, walked to UDP, its zero checksum flagged, FD status
    PHE | L4CV).  The length checks use the length; a header beyond the readable bytes is refused."""
    from fman_emu.parser import ParserUnmodelled, parse_array
    v6 = bytes.fromhex("20010db8000000000000000000000001"), bytes.fromhex("20010db8000000000000000000000002")
    udp = _udp(bytes(400), *v6, v6=True, zero=True)
    frame = ETH + b"\x86\xdd" + struct.pack(">IHBB", 0x60000000, len(udp), 17, 64) + v6[0] + v6[1] + udp
    pr = bytearray(32)
    status, end, _ = parse_array(frame[:200], pr, length=len(frame))
    eq((pr[4:6].hex(), pr[6], status, end), ("4000", 0x54, 0x24, 62), "walked to UDP: the zero checksum is an error")
    pr = bytearray(32)
    status, _, _ = parse_array(frame[:200], pr)
    eq((pr[4:6].hex(), status), ("4230", 0x20), "without the length: the IPv6 payload overruns the frame")
    raises(ParserUnmodelled, lambda: parse_array(frame[:30], bytearray(32), length=len(frame)),
           "the IPv6 header beyond the readable bytes")


def test_parser_vlan_tcp_and_errors():
    tcp = _l4(6, struct.pack(">HHIIBBHHH", 0x0400, 0x0050, 1, 0, 0x50, 0x10, 0x2000, 0, 0), bytes(10), A, B)
    frame = ETH + bytes.fromhex("8100 0064") + b"\x08\x00" + _ipv4(6, tcp)
    f, pr, status, base, _ = _parsed(frame)
    eq(pr, [0x1000C000, 0x80002500, 0x0050FFFF, 0, 0xFFFF1B00, 0xFF0E0E10, 0xFFFFFF12, 0x12FF263A],
       "VLAN, IPv4, TCP (ACK): L4R 0x25 = TCP, control bits, validated")
    eq((status, base & 0xFF), (0x04, 0x3A), "status L4CV, parse end")
    _, pr, status, base, _ = _parsed(ETH + b"\x08\x00" + _ipv4(17, _udp(bytes(30), A, B), bad=True))
    eq((pr[1] >> 16, pr[7] >> 8 & 0xFF, pr[2] >> 16, status, base & 0xFF), (0x8240, 0xFF, 17, 0x20, 34),
       "bad IPv4 header checksum: L3R 0x8240, no L4, PHE (N7); NxtHdr = protocol, parse end after the IPv4 header "
       "(board 2026-11-22)")
    arp = b"\xff" * 6 + ETH[6:] + b"\x08\x06" + bytes(28)
    _, pr, status, base, _ = _parsed(arp + bytes(32))
    eq((pr[0] & 0xFFFF, pr[1] >> 16, pr[2] >> 16, status, base & 0xFF), (0x80E0, 0, 0x0806, 0, 14),
       "ARP: Ethernet, broadcast, unknown protocol")
    _, pr, status, base, _ = _parsed(ETH + b"\x00\x40" + bytes(64))
    eq((pr[0] & 0xFFFF, pr[5] >> 24, status, base & 0xFF), (0xA280, 14, 0, 14),
       "802.3 non-SNAP LLC: L2R 0xA280, LLCSNAP offset 14 (board 2026-12-12)")


def test_parser_port_configuration():
    """RM Tables 5-324..5-333 and FMPR_PxCTPID: Line-up Enable Confirmation Masks OR into the LCV for the
    HXSs that completed without error; plan-ID offsets for broadcast/multicast/stacked VLAN; the
    error-report mask keeps PHE out of the FD status; the configured TPIDs mark VLAN tags; short-packet
    padding removal takes a 60-byte frame's padding out of the L4 sum."""
    def run(frame, words=None, ctpid=None):
        f, labels = normal_mode(PARSE_DUMP)
        f.host_write32(PRS + 0x844, 1)
        block = BMI + RX_PORT * 0x1000
        f.host_write32(block + 0x020, 0x440000)
        f.host_write32(block + 0x028, labels["rx_entry"])
        for n, value in (words or {}).items():
            f.host_write32(block + 0x800 + 4 * n, value)
        if ctpid is not None:
            f.host_write32(block + 0xBFC, ctpid)
        f.receive(RX_PORT, frame)
        f.run()
        return [f.muram.r32(DATA + 0x200 + 4 * n) for n in range(9)]
    masks = {2 * hxs + 1: 1 << hxs for hxs in range(16)}
    eq(run(UDP4, masks)[3], 1 << 0 | 1 << 5 | 1 << 11, "LCV: Ethernet, IPv4, UDP masks")
    bad = bytearray(UDP4)
    bad[41] ^= 1
    w = run(bytes(bad), masks)
    eq((w[3], w[8]), (1 << 0 | 1 << 5, 0x24), "an L4 error: no UDP mask; PHE | L4CV")
    w = run(bytes(bad), {2 * 11: 0x800})
    eq(w[8], 0x04, "UDP error-report mask: no PHE (L4CV stays, ASSUMED)")
    bcast = b"\xff" * 6 + UDP4[6:]
    eq(run(bcast, {0: 3 << 28 | 5 << 24})[1] & 0xFF, 4, "Ethernet broadcast plan offset 3 adds 4")
    tagged = UDP4[:12] + bytes.fromhex("9100 0064") + UDP4[12:]
    w = run(tagged)
    eq((w[0] & 0xFFFF, w[6] & 0xFF), (0xC000, 18), "TPID 0x9100 (FMPR_PxCTPID reset) is a VLAN tag")
    w = run(tagged, ctpid=0x12341234)
    eq(w[0] & 0xFFFF, 0x8080, "configured TPIDs changed: 0x9100 is an unknown EtherType")
    short = _ipv4(17, _udp(b"ab", A, B))
    frame = ETH + b"\x08\x00" + short + b"\x5a" * (46 - len(short))
    eq(len(frame), 60, "a padded 60-byte frame")
    w = run(frame)
    eq((w[1] >> 8 & 0xFF, w[8]), (0x54, 0x24), "padding in the L4 sum: the validation fails")
    w = run(frame, {2 * 11: 1 << 31})
    eq((w[1] >> 8 & 0xFF, w[2] & 0xFFFF, w[8]), (0x49, 0xFFFF, 0x04), "UDP padding removal: validated (L4CV)")


def test_mac_and_parser_enable():
    """mEMAC receive gating (ASSUMED: RX_EN, MAXFRM; the MAC is fman_emu.board's), and the parser's enable and
    per-port state: what the model refuses rather than guesses."""
    f, labels = normal_mode(PARSE_DUMP)
    block = BMI + RX_PORT * 0x1000
    f.host_write32(block + 0x020, 0x440000)
    f.host_write32(block + 0x028, labels["rx_entry"])
    raises(ModelError, lambda: f.mac_receive(9, UDP4), "no mEMAC model attached")
    Board("mono-gateway-dk").attach_fman(f.cpu.local)
    mac9 = MEMAC + 8 * MEMAC_STRIDE
    f.host_write32(mac9 + 0x008, 0x0)
    eq(f.mac_receive(9, UDP4), False, "RX_EN clear: dropped by the MAC")
    f.host_write32(mac9 + 0x008, 0x12)                                # PROMIS | RX_EN
    raises(ModelError, lambda: f.mac_receive(9, UDP4 + bytes(1500)),
           "longer than MAXFRM (1536 with the FCS): truncated with LGE, still passed to BMI (parser NIA with PEN clear)")
    raises(ModelError, lambda: f.mac_receive(9, UDP4), "RX_EN: BMI takes it on Rx port 0x10; parser NIA with PEN clear")
    f.host_write32(PRS + 0x844, 1)
    eq(f.mac_receive(9, UDP4), True, "with PEN: received and parsed")
    f.run()
    eq(f.muram.r32(DATA + 0x200 + 4) >> 16, 0x8000, "the parse result reached the controller")
    f, labels = normal_mode(PARSE_DUMP)
    f.host_write32(PRS + 0x844, 1)
    f.host_write32(block + 0x020, 0x440000)
    f.host_write32(block + 0x028, labels["rx_entry"])
    f.host_write32(block + 0x800 + 8 * 4, 0x00000400)               # MPLS HXS soft sequence enable (unmodelled HXS)
    raises(ModelError, lambda: f.receive(RX_PORT, UDP4), "an unmodelled HXS soft sequence attachment is refused")
    f.host_write32(block + 0x800 + 8 * 4, 0)
    f.host_write32(block + 0x018, 0x10000000)                         # FMBM_RIM FOF 1 (16B margin)
    eq(f.receive(RX_PORT, UDP4), True, "FOF != 0 shifts internal start & trims parse length (board 2026-12-12)")


def test_receive_copies_rccb_to_the_ic():
    """Board (cc-dispatch round 1, independent mode): IC+0x18 holds FMBM_RCCB when the controller gets the frame."""
    extra = """    lihi16 r3, 0x3
    memw.read.s0 0x4, r26, 0x18
    memw.write.s0 0x4, r3, 0x300
"""
    f, _ = normal_mode(rx_program(ENQUEUE, entry_extra=extra))
    f.host_write32(BMI + RX_PORT * 0x1000 + 0x034, 0x21C00)
    f.receive(RX_PORT, ethernet(1))
    f.run()
    eq(f.muram.r32(DATA + 0x300), 0x21C00, "IC+0x18")


def test_receive_icad_and_default_spid():
    """Normal-mode receive: ICAD from FMBM_RFQID / FMBM_RPP and IC+0x1c = FMBM_RFPNE (RM Tables 5-19, 5-32);
    frame.icad_spid.read before any set gives the port default VSPE << 8 | B0 (ASSUMED, SURF P2:p3.3)."""
    extra = """    lihi16 r3, 0x3
    frame.icad_spid.read r10
    memw.write.s0 0xa, r3, 0x300
    memw.read.s0 0x4, r26, 0x10
    memw.write.s0 0x4, r3, 0x304
    memw.read.s0 0x4, r26, 0x14
    memw.write.s0 0x4, r3, 0x308
    memw.read.s0 0x4, r26, 0x1c
    memw.write.s0 0x4, r3, 0x30c
"""
    f, _ = normal_mode(rx_program(ENQUEUE, entry_extra=extra))
    block = BMI + RX_PORT * 0x1000
    f.host_write32(block + 0x030, 0x8100002A)                         # FMBM_RPP: EBD, VSPE, PNUM 0x2a
    f.host_write32(block + 0x028, 0x123)                              # FMBM_RFPNE
    f.receive(RX_PORT, ethernet(1))
    raises(ModelError, f.run, "EBD from FMBM_RPP at the hand-over to BMI (effect not modelled)")
    eq([f.muram.r32(DATA + 0x300 + 4 * n) for n in range(4)], [0x00000100, DATA + 0x100, 0x812A0000, 0x123],
       "spid read (bit 31 clear before set), ICAD words, KS + HPNIA")
    f, _ = normal_mode(rx_program(ENQUEUE))
    block = BMI + RX_PORT * 0x1000
    f.host_write32(block + 0x030, 0x0000002A)                         # PNUM only, VSPE clear
    f.receive(RX_PORT, ethernet(1))
    f.run()
    eq(f.stats["qm_enqueued"], 1, "no operational bits: the frame is enqueued")
    # Default VSP via FMBM_RPP[VSPE] + FMBM_RFQID[B0] (also tests FQID >= 0x60000 and nonzero B0 in normal mode)
    f, _ = normal_mode(rx_program(ENQUEUE))
    block = BMI + RX_PORT * 0x1000
    f.host_write32(block + 0x030, 0x0100002A)                         # VSPE = 1
    f.host_write32(block + 0x060, 0x03100100)                         # B0 = 3, FQID = 0x100100 (> MURAM_SIZE)
    f.host_write32(0xDC000 + 3 * 0x40, 0x80000000 | VSP_BPID << 16 | 2048)
    f.host_write32(0xDC000 + 3 * 0x40 + 0x24, 0x80000000 | 0x10 << 16)
    f.host_write32(BMI + 0x304 + 4 * (RX_PORT - 1), 0x60000000)
    f.pool(VSP_BPID).append(DDR + 0x210000)
    frame = ethernet(7)
    f.receive(RX_PORT, frame)
    f.run()
    eq([e for e in f.bman_log if e[0] == "bmi"], [("bmi", VSP_BPID, DDR + 0x210000)],
       "default VSP from FMBM_RPP[VSPE] + FMBM_RFQID[B0]")
    eq(f.ddr.read(0x210000 + 0x10, len(frame)), frame, "written at default VSP margin")


def test_receive_enqueue_transmit():
    f, _ = normal_mode(rx_program(ENQUEUE), seed=None)
    frames = [ethernet(n + 1, 60 + 100 * n) for n in range(3)]
    for frame in frames:
        eq(f.receive(RX_PORT, frame), True, "frame accepted")
    f.run()
    eq(f.ports[TX_PORT].wire, frames, "every frame went out of the transmit port, in order, unchanged")
    used = [entry[2] for entry in f.bman_log if entry[0] == "bmi"]
    eq(len(used), 3, "BMI took one external buffer per frame")
    eq([e for e in f.bman_log if e[0] == "sent"], [("sent", BPID, a) for a in used], "EBD returned each buffer")
    eq(sorted(f.pool(BPID)), sorted(DDR + 0x10000 * (n + 1) for n in range(8)), "the pool is whole again")
    for address, frame in zip(used, frames):
        eq(f.ddr.read(address - DDR + 0x40, len(frame)), frame, "frame written at buffer + margin")
    eq((f.stats["qm_enqueued"], f.stats["rx_released"], f.ports[RX_PORT].tasks), (3, 3, set()), "tasks ended")


def test_prepare_writes_the_frame_descriptor():
    """After 0x500002 the IC holds the frame descriptor (BPID, 40-bit address, offset, length)."""
    filled = """
    lihi16 r9, 0x3
    memw.read.s0 0x2, r26, 0x0
    memw.read.s0 0x3, r26, 0x4
    memw.read.s0 0x4, r26, 0x8
    memw.write.s0 0x2, r9, 0x40
    memw.write.s0 0x3, r9, 0x44
    memw.write.s0 0x4, r9, 0x48
""" + ENQUEUE
    f, _ = normal_mode(rx_program(filled), margin=0x20)
    frame = ethernet(1, 200)
    f.receive(RX_PORT, frame)
    f.run()
    address = next(e[2] for e in f.bman_log if e[0] == "bmi")
    fd = [f.muram.r32(DATA + 0x40 + 4 * n) for n in range(3)]
    eq(fd, [BPID << 16 | address >> 32, address & 0xFFFFFFFF, 0x20 << 20 | len(frame)], "FD words 0..2")


def test_return_and_rejected_enqueue():
    f, _ = normal_mode(rx_program("    lihi16 r5, 0x50\n    ori16 r5, 0xe0\n    task.boundary preserve, r5\n"))
    f.receive(RX_PORT, ethernet(1))
    f.run()
    eq((f.stats["rx_returned"], len(f.pool(BPID)), f.ports[TX_PORT].wire), (1, 8, []),
       "0x5000e0 after allocation returns the frame's buffer (ZC r6)")
    f, _ = normal_mode(rx_program(ENQUEUE), fq=False)
    f.receive(RX_PORT, ethernet(1))
    f.run()
    eq((f.stats["qm_rejected"], len(f.pool(BPID)), f.ports[TX_PORT].wire), (1, 8, []),
       "an enqueue to a queue never initialised is rejected and BMI releases the buffer (ZC r3 prx)")
    eq([e[0] for e in f.bman_log], ["bmi", "rejected"], "BMan log")


def test_storage_profile_select():
    """frame.icad_spid.set 0x100 | n selects storage profile n for the frame (SURF 1.4)."""
    entry = "    li16 r5, 0x103\n    frame.icad_spid.set r5, r5\n"
    f, _ = normal_mode(rx_program(ENQUEUE, entry))
    f.host_write32(0xDC000 + 3 * 0x40, 0x80000000 | VSP_BPID << 16 | 2048)
    f.host_write32(0xDC000 + 3 * 0x40 + 0x24, 0x80000000 | 0x10 << 16)
    f.host_write32(BMI + 0x304 + 4 * (RX_PORT - 1), 0x60000000)
    f.pool(VSP_BPID).append(DDR + 0x200000)
    frame = ethernet(5)
    f.receive(RX_PORT, frame)
    f.run()
    eq([e for e in f.bman_log if e[0] == "bmi"], [("bmi", VSP_BPID, DDR + 0x200000)], "the profile's pool")
    eq(f.ddr.read(0x200000 + 0x10, len(frame)), frame, "at the profile's margin")
    eq(f.ports[TX_PORT].wire, [frame], "transmitted")


def test_frame_base_merges_and_spid_read():
    """frame.base.merge_lo8/_hi8 replace one byte of the frame base; frame.icad_spid.read gives
    0x80000000 | the selected value (fman-task-and-unit-state.md)."""
    entry = """
    frame.base r6
    li16 r7, 0x55
    frame.base.merge_lo8 r7, r7
    frame.base r8
    lihi16 r7, 0xab00
    frame.base.merge_hi8 r7, r7
    frame.base r9
    frame.base.set r6, r6
    li16 r5, 0x0
    frame.icad_spid.set r5, r5
    frame.icad_spid.read r10
    lihi16 r3, 0x3
    memw.write.s0 0x6, r3, 0x0
    memw.write.s0 0x8, r3, 0x4
    memw.write.s0 0x9, r3, 0x8
    memw.write.s0 0xa, r3, 0xc
"""
    f, _ = normal_mode(rx_program(ENQUEUE, entry))
    frame = ethernet(3)
    f.receive(RX_PORT, frame)
    f.run()
    base, lo, hi, spid = (f.muram.r32(DATA + 4 * n) for n in range(4))
    eq((base != 0, lo, hi, spid), (True, (base & ~0xFF) | 0x55, (base & 0xFFFF00) | 0xAB000055, 0x80000000),
       "merges and spid readback")
    eq(f.ports[TX_PORT].wire, [frame], "the frame went through with the base restored")


def test_boundary_after_pram_stage_is_refused():
    f, _ = normal_mode(rx_program(ENQUEUE, "    li16 r5, 0x1200\n    task.pram_stage.set r5, r5\n"))
    f.receive(RX_PORT, ethernet(1))
    raises(ModelError, f.run, "task.boundary after a lone staging write (board: the frame was stranded)")


def test_empty_pool_and_second_prepare_are_refused():
    f, _ = normal_mode(rx_program(ENQUEUE), buffers=0)
    f.receive(RX_PORT, ethernet(1))
    raises(ModelError, f.run, "prepare to enqueue with the pool empty (the board loses the frame)")
    twice = "    lihi16 r5, 0x50\n    ori16 r5, 0x2\n    task.boundary preserve, r5\n"
    f, _ = normal_mode(rx_program(twice))
    f.receive(RX_PORT, ethernet(1))
    raises(ModelError, f.run, "a second prepare to enqueue of one frame")


def built_fd_program(bpid, address, length):
    """The controller writes its own FD (no prepare to enqueue) and hands the task to the QMI enqueue."""
    return f"""
    park.cont 0x0
rx_entry:
    lihi16 r2, {bpid:#x}
    lihi16 r3, {address >> 16:#x}
    ori16 r3, {address & 0xFFFF:#x}
    li16 r4, {length:#x}
    li16 r6, 0
    memw.write.s0 0x2, r26, 0x0
    memw.write.s0 0x3, r26, 0x4
    memw.write.s0 0x4, r26, 0x8
    memw.write.s0 0x6, r26, 0xc
""" + ENQUEUE + "rx_filled:\n"


def test_enqueue_of_a_controller_built_fd():
    """A controller may put an FD of its own into the IC and enqueue without a prepare to enqueue (v210's IP
    fragmentation does; ASSUMED: QMI does not check where the buffer came from).  Still refused: the BPID-255
    FD of an unprepared receive frame, and a pool number BMan does not have."""
    frame, address = ethernet(9, 120), DDR + 0x200000
    f, _ = normal_mode(built_fd_program(BPID, address, len(frame)))
    f.ddr.write(address - DDR, frame)
    f.receive(RX_PORT, ethernet(1))
    f.run()
    eq(f.ports[TX_PORT].wire, [frame], "the built FD's frame went out")
    eq((f.bman_log[-1], f.stats["rx_filled"]), (("sent", BPID, address), 0), "EBD to the FD's pool; BMI wrote nothing")
    f, _ = normal_mode(rx_program(ENQUEUE).replace("    lihi16 r5, 0x50\n    ori16 r5, 0x2\n    task.boundary preserve, r5\n", ENQUEUE, 1))
    f.receive(RX_PORT, ethernet(1))
    raises(ModelError, f.run, "enqueue of the unprepared frame's BPID-255 FD")
    f, _ = normal_mode(built_fd_program(0x80, address, len(frame)))
    f.ddr.write(address - DDR, frame)
    f.receive(RX_PORT, ethernet(1))
    raises(ModelError, f.run, "BPID 128: no such BMan pool")


ORDERED = """
    membu.readz 0x4, r28, 0x0
    cbrz14 slow                         ; frames whose first byte is 0 dawdle before the enqueue
enq:
    li16 r18, 0x100
    task.set_fqid r18, r18
    lihi16 r5, {nia}
    task.boundary preserve, r5
slow:
    wait.cont enq
"""


def test_order_restoring_enqueue():
    first, second = ethernet(0), ethernet(1)
    f, _ = normal_mode(rx_program(ORDERED.format(nia="0x54")))
    f.receive(RX_PORT, first)
    f.receive(RX_PORT, second)
    f.run()
    eq(f.ports[TX_PORT].wire, [second, first], "plain enqueue: the late task's frame goes out last")
    f, _ = normal_mode(rx_program(ORDERED.format(nia="0xd4")), orr=True)
    f.receive(RX_PORT, first)
    f.receive(RX_PORT, second)
    f.run()
    eq(f.ports[TX_PORT].wire, [first, second], "order-restoring enqueue: dispatch order")
    eq(f.stats["orr_held"], 1, "the second frame's enqueue was held")
    f, _ = normal_mode(rx_program(ORDERED.format(nia="0xd4")))
    f.receive(RX_PORT, ethernet(1))
    raises(ModelError, f.run, "0xd40000 without FMBM_RFCA OR")


def test_unconstrained_port():
    """A constrained PortID runs one stage at a time; FMFP_PRC CPA 3 lifts that (board 2026-11-19)."""
    body = rx_program(ENQUEUE, "\n".join(["    nop"] * 40))

    def overlap(unconstrained):
        f, _ = normal_mode(body, seed=3, slice=(1, 4))
        if unconstrained:
            f.host_write32(PRC, RX_PORT << 24 | 3 << 16)
        seen = []
        f.cpu.trace = lambda record: seen.append(
            sum(1 for t in f.running if t is not None and t.port_id == RX_PORT))
        for n in range(4):
            f.receive(RX_PORT, ethernet(n + 1))
        f.run()
        eq(len(f.ports[TX_PORT].wire), 4, "all frames sent")
        return max(seen)

    eq(overlap(False), 1, "constrained: never two stages of the port at once")
    eq(overlap(True) > 1, True, "unconstrained: stages of one port run on several controllers")


# ---------------------------------------------------------------- transmit from QMan: S/G and checksums
# An offline-port task copies a host-built frame descriptor from DATA + 0x200 into its IC and
# enqueues it; the transmit port takes it from QMan (CAGE gt1, gt2).
OH = """
    park.cont 0x0
oh_entry:
    lihi16 r10, 0x3
    ori16 r10, 0x200
    memd.read.s0 0x2, r10, 0x0
    memd.write.s0 0x2, r26, 0x0
    memd.read.s0 0x2, r10, 0x8
    memd.write.s0 0x2, r26, 0x8
""" + ENQUEUE + """
oh_done:
    task.handoff
"""


def test_scatter_gather_transmit():
    table, parts = 0x40000, [(0x41000, 3, 0x10, b"A" * 70), (0x42000, 4, 0x20, b"B" * 50)]
    entries = b""
    for n, (address, bpid, offset, data) in enumerate(parts):
        last = 0x40000000 if n == len(parts) - 1 else 0
        entries += struct.pack(">QIBBH", DDR + address, last | len(data), 0, bpid, offset)
    writes = [(table, entries)] + [(a + o, d) for a, _, o, d in parts]
    f = offline_enqueue_with(writes, [6 << 16, DDR + table, 4 << 29 | 120, 0])
    eq(f.ports[TX_PORT].wire, [b"A" * 70 + b"B" * 50], "the entries' data in order")
    eq(sorted(e for e in f.bman_log if e[0] == "sent"),
       sorted([("sent", 6, DDR + table), ("sent", 3, DDR + 0x41000), ("sent", 4, DDR + 0x42000)]),
       "EBD: the table to the descriptor's pool, each entry's buffer to its own")


def offline_enqueue_with(ddr_writes, fd):
    f, labels = normal_mode(OH)
    for address, data in ddr_writes:
        f.ddr.write(address, data)
    for n, word in enumerate(fd):
        f.muram.w32(DATA + 0x200 + 4 * n, word)
    block = BMI + 0x03 * 0x1000
    f.host_write32(BMI + 0x104 + 2 * 4, 0)
    for reg in (0x10, 0x14, 0x70):
        f.host_write32(block + reg, labels["oh_entry"])
    f.host_write32(block + 0x41C, labels["oh_done"])
    f.host_write32(block, 0x80000000)
    f.run()
    return f


def ones_sum(data):
    data = bytes(data) + b"\0" * (len(data) & 1)
    total = sum(struct.unpack(f">{len(data) // 2}H", data))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return total


def test_transmit_checksum_fill():
    """FD command RPD | DTC with FMBM_TICP 0x202: BMI fills the IPv4 header and UDP checksums."""
    payload = bytes(range(37))
    udp = struct.pack(">HHHH", 1234, 5678, 8 + len(payload), 0xDEAD) + payload        # wrong sum on purpose
    ip = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp), 1, 0, 64, 17, 0xBEEF,
                               bytes([10, 0, 0, 1]), bytes([10, 0, 0, 2])))
    frame = bytes(12) + b"\x08\x00" + bytes(ip) + udp
    parse = bytearray(32)
    parse[4:6], parse[6], parse[0x1B], parse[0x1E] = (0x8000).to_bytes(2, "big"), 0x40, 14, 34
    f = offline_enqueue_with([(0x50000, bytes(parse) + bytes(32) + frame)],
                             [6 << 16, DDR + 0x50000, 64 << 20 | len(frame), 0x50000000])
    out = f.ports[TX_PORT].wire[0]
    eq(ones_sum(out[14:34]), 0xFFFF, "IPv4 header checksum verifies")
    pseudo = out[26:34] + bytes([0, 17]) + (len(udp)).to_bytes(2, "big")
    eq(ones_sum(pseudo + out[34:]), 0xFFFF, "UDP checksum verifies")
    eq((out[:14], out[36:40], out[42:]), (frame[:14], frame[36:40], frame[42:]), "nothing else changed")
    # Board 2026-12-12: when ~sum16 == 0, BMI writes 0xFFFF for both UDP and TCP.
    tlen = 26
    pseudo_t = bytes([10, 0, 0, 1, 10, 0, 0, 2, 0, 6]) + tlen.to_bytes(2, "big")
    thdr = struct.pack(">HHIIHHHH", 0x3333, 0x4444, 1, 2, 0x5010, 4096, 0, 0)
    tweak = (~ones_sum(pseudo_t + thdr + b"T4Z0\x00\x00")) & 0xFFFF
    tcp = thdr + b"T4Z0" + tweak.to_bytes(2, "big")
    ip_t = struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + tlen, 2, 0, 64, 6, 0, bytes([10, 0, 0, 1]), bytes([10, 0, 0, 2]))
    ft = bytes(12) + b"\x08\x00" + ip_t + tcp
    pt = bytearray(32)
    pt[4:6], pt[6], pt[0x1B], pt[0x1E] = (0x8000).to_bytes(2, "big"), 0x20, 14, 34
    f2 = offline_enqueue_with([(0x50000, bytes(pt) + bytes(32) + ft)],
                              [6 << 16, DDR + 0x50000, 64 << 20 | len(ft), 0x50000000])
    eq(int.from_bytes(f2.ports[TX_PORT].wire[0][50:52], "big"), 0xFFFF, "TCP zero checksum -> 0xFFFF (board 2026-12-12)")

# ---------------------------------------------------------------- task.info.set_low8 (fman-extc.md §3, z4, N9)
# Controller 0's reset context builds a service TNUM T: tnum.alloc, task.info.set_low8 T,
# task.set_cont svc, set_low8 back; it maps line 0 to T (FMFP_EXT1 lane 0) and parks at `kick`
# (line 1 -> TNUM 0).  DATA+0x08: T as allocated; +0x0c/+0x10: task.info with T / switched
# back; +0x14: task.info before.  `kick` does set_low8 T + task.retrigger + set_low8 back
# and counts at DATA+0x18 after that.  `svc` counts its runs at DATA+0 and stores task.info at
# DATA+4.  The other controllers hand their reset contexts back.
SERVICE = """
    controller.id r1
    addi16 r1, 0 {publish}
    cbrnz14 others
    lihi16 r3, 0x3
    tnum.alloc r2
    memw.write.s0 0x2, r3, 0x8
    task.info r5
    memw.write.s0 0x5, r3, 0x14
    task.info.set_low8 r2, r2
    task.info r6
    memw.write.s0 0x6, r3, 0xc
    task.set_cont svc
    task.info.set_low8 r5, r5
    task.info r6
    memw.write.s0 0x6, r3, 0x10
    lsl32 r7, r2, 24
    lihi16 r8, 0xc
    ori16 r8, 0x3078
    unit12.store32 r7, r8
    park.cont kick
others:
    task.handoff
kick:
    lihi16 r3, 0x3
    memw.read.s0 0x2, r3, 0x8
    task.info r5
    task.info.set_low8 r2, r2
    task.retrigger
    task.info.set_low8 r5, r5
    memw.read.s0 0x4, r3, 0x18
    addi16 r4, 0x1
    memw.write.s0 0x4, r3, 0x18
    park.cont kick
svc:
    lihi16 r3, 0x3
    memw.read.s0 0x2, r3, 0x0
    addi16 r2, 0x1
    memw.write.s0 0x2, r3, 0x0
    task.info r4
    memw.write.s0 0x4, r3, 0x4
    park.cont svc
"""


def raise_line(fman, line):
    fman.host_write32(EXTC, 0x00800000 >> line)
    fman.host_write32(EXTC, 0x80000000 >> line)


def test_service_tnum_built_with_set_low8():
    f = boot(SERVICE)
    m = f.muram.r32
    t = m(DATA + 8) & 0x7F
    own = m(DATA + 0x14)
    eq((m(DATA + 8) >> 31, t in f.parked, runs(f)), (1, True, 0), "tnum.alloc gave T; T is parked, not run")
    eq(m(DATA + 0xC), (own & ~0xFF) | t, "set_low8 replaces only the low byte of task.info")
    eq(m(DATA + 0x10), own, "set_low8 back restores the caller's task.info")
    eq(f.host_read32(EXT1) >> 24, t, "line 0 names T")
    raise_line(f, 0)
    f.run()
    eq((runs(f), m(DATA + 4) >> 16 & 0xFF, m(DATA + 4) & 0xFF), (1, t, t), "a raise runs T at its continuation, as T")
    raise_line(f, 0)
    f.run()
    eq(runs(f), 2, "T parked again; the next raise runs it again")


def test_retrigger_of_another_tnum():
    f = boot(SERVICE)
    raise_line(f, 1)                                # line 1 -> TNUM 0, the builder, parked at kick
    f.run()
    eq((runs(f), f.muram.r32(DATA + 0x18), f.stats["retriggers"]), (1, 1, 1),
       "set_low8 T + task.retrigger runs parked T once; the caller goes on")
    raise_line(f, 0)                                # T ready (not parked) when the caller retriggers it
    raise_line(f, 1)
    f.host_write32(EXTC, 0x00C00000)
    order = [task.tnum for task in f.ready]
    t = f.muram.r32(DATA + 8) & 0x7F
    eq(order, [t, 0], "both woken; T first")
    f.ready.rotate(1)                               # the caller runs first, while T waits for a controller
    f.run()
    eq((runs(f), f.muram.r32(DATA + 0x18), f.stats["retriggers_deferred"]), (3, 2, 1),
       "armed while T was not parked: delivered when T parks (T runs twice)")


BECOME = """
    controller.id r1
    subi16 r1, 1 {discard, publish}
    cbrnz14 others
    lihi16 r3, 0x3
    tnum.alloc r2
    memw.write.s0 0x2, r3, 0x8
    lsl32 r7, r2, 24
    lihi16 r8, 0xc
    ori16 r8, 0x3078
    unit12.store32 r7, r8
    task.info.set_low8 r2, r2
    park.cont svc
others:
    task.handoff
svc:
    lihi16 r3, 0x3
    memw.read.s0 0x2, r3, 0x0
    addi16 r2, 0x1
    memw.write.s0 0x2, r3, 0x0
    task.info r4
    memw.write.s0 0x4, r3, 0x4
    park.cont svc
"""


def test_park_after_set_low8_becomes_that_tnum():
    f = boot(BECOME)
    t = f.muram.r32(DATA + 8) & 0x7F
    eq((t in f.parked, 1 in f.tasks, 1 in f.orphaned), (True, False, True),
       "controller 1's reset context parked as T; TNUM 1 is left (not freed: ASSUMED)")
    raise_line(f, 0)
    f.run()
    eq((runs(f), f.muram.r32(DATA + 4) >> 16 & 0xFF, f.muram.r32(DATA + 4) & 0xFF), (1, t, t), "woken, it runs as T")


def test_task_ops_on_another_tnum_that_are_not_modelled():
    head = """
    controller.id r1
    addi16 r1, 0 {publish}
    cbrnz14 others
    tnum.alloc r2
    task.info.set_low8 r2, r2
"""
    tail = "\nothers:\n    task.handoff\nsvc:\n    park.cont svc\n"
    raises(Unimplemented, lambda: boot(head + "    task.set_cont svc\n    task.retrigger.default_cont\n" + tail),
           "default_cont for another TNUM (board: does not run it)")
    raises(Unimplemented, lambda: boot(head + "    task.set_end_nia 0x2, r2\n" + tail),
           "a task-state write while task.info names another TNUM")
    raises(ModelError, lambda: boot(head.replace("tnum.alloc r2", "li16 r2, 0x50") + "    task.set_cont svc\n" + tail),
           "set_cont for a TNUM tnum.alloc did not give")
    raises(ModelError, lambda: boot(head + "    task.retrigger\n" + tail), "retrigger of a TNUM that is no task")


def test_sm_retry_without_slice():
    """With slice=None, a task blocked on SM_RETRY yields so another controller can run the
    semaphore holder; a true deadlock with no runnable releaser still raises ModelError."""
    prog = """
    park.cont 0x0
holder:
    lihi16 r3, 0x3
    ld.sm 0x2, 0x4, r3, 0x0
    retry.sm holder
    wait.cont holder_rel
holder_rel:
    lihi16 r3, 0x3
    li16 r4, 0x1
    st.sm 0x2, 0x4, r3, 0x0
    lihi16 r5, 0x50
    ori16 r5, 0xc0
    task.boundary preserve, r5
waiter:
    lihi16 r3, 0x3
waiter_loop:
    ld.sm 0x2, 0x4, r3, 0x0
    retry.sm waiter_loop
    st.sm 0x2, 0x4, r3, 0x0
    lihi16 r5, 0x50
    ori16 r5, 0xc0
    task.boundary preserve, r5
"""
    f = Fman(profile="mono-gateway-dk")
    origin, words = f.cpu.assemble(prog, org=0)
    f.reset()
    labels = _labels(prog, origin, words)
    for pid, lbl in ((0x02, "holder"), (0x03, "waiter")):
        b = BMI + pid * 0x1000
        f.host_write32(b + 0x10, labels[lbl])
        f.host_write32(b, 0x80000000)
    f.step()                                                          # holder acquires sem and yields
    f.run(max_stages=50)
    eq((f.ports[0x02].tasks, f.ports[0x03].tasks), (set(), set()), "both tasks finished without livelock")
    # Deadlock: waiter alone on a semaphore held by a parked task that will not release it
    f2 = Fman(profile="mono-gateway-dk")
    origin, words = f2.cpu.assemble(prog, org=0)
    f2.reset()
    f2.cpu.semaphores[(id(f2.muram), DATA >> 5)] = (object(), 0)
    b = BMI + 0x03 * 0x1000
    f2.host_write32(b + 0x10, labels["waiter"])
    f2.host_write32(b, 0x80000000)
    raises(ModelError, lambda: f2.run(max_stages=50), "unreleasable semaphore deadlocks loudly")


def test_parser_ipv6_ext_overrun_and_nonfirst_frag():
    """IPv6 extension headers exceeding the IPv6 payload fail IPV6_HXS; a non-first IPv6 fragment
    stops at the fragment header instead of walking payload bytes as extension headers."""
    from fman_emu.parser import parse_array
    # Extension header length (48 bytes) overflows the 16-byte IPv6 payload
    ip6 = struct.pack(">IHBB", 0x60000000, 16, 60, 64) + bytes(32)
    ext = bytes([59, 5]) + bytes(14)                                  # nh=59 (No Next Header), len=48
    pr = bytearray(32)
    status, _, _ = parse_array(ETH + b"\x86\xdd" + ip6 + ext, pr)
    eq((pr[4:6].hex(), status), ("4220", 0x20), "IPv6 ext header overrun fails IPV6_HXS with PHE")
    # Non-first IPv6 fragment (offset=8, M=0) whose Next Header is 60 (Destination Options)
    frag = struct.pack(">BBHI", 60, 0, 8 << 3, 0x12345678)            # nh=60, frag offset=1 (8 bytes)
    payload = bytes([17, 200]) + bytes(14)                            # would overrun if walked as DestOpts
    ip6_nf = struct.pack(">IHBB", 0x60000000, len(frag) + len(payload), 44, 64) + bytes(32)
    pr2 = bytearray(32)
    status2, end2, _ = parse_array(ETH + b"\x86\xdd" + ip6_nf + frag + payload, pr2)
    eq((pr2[4:6].hex(), pr2[6], status2, end2), ("40c0", 0x00, 0x00, 62),
       "non-first IPv6 fragment stops after fragment header (Other L4)")


def test_bmi_invalid_port_and_cursor_refused():
    """Unpopulated port writes and unread cursor reads raise ModelError, not KeyError/TypeError."""
    f = Fman(profile="mono-gateway-dk")
    raises(ModelError, lambda: f.host_write32(BMI + 0x08 * 0x1000, 0x80000000), "unpopulated port config write")
    raises(ModelError, lambda: f.host_read32(BMI + 0x10 * 0x1000 + 0x38C), "next-buffer read without cursor")


def main(argv):
    only = argv[argv.index("-k") + 1] if "-k" in argv else ""
    tests = [(k, v) for k, v in globals().items() if k.startswith("test_") and only in k]
    failed = []
    for name, fn in tests:
        try:
            fn()
            print(f"ok {name}")
        except Exception:
            failed.append(name)
            print(f"FAIL {name}")
            traceback.print_exc()
    print(f"hardware model: {len(tests) - len(failed)}/{len(tests)} passed" + (f", failed: {failed}" if failed else ""))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
