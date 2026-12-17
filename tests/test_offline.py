#!/usr/bin/env python3
"""Self-test of the normal-mode offline port in fman_emu/hw.py: QMan delivers a frame descriptor from an
FQ of the port's channel, BMI builds the internal context (FD, ICAD from FMBM_OFQID/FMBM_OPP and the FQD
context A/B overrides, FMBM_OCCB, FMBM_OFPNE, Parse Result defaults from FMBM_OPRAI), fetches the frame
(FMQM_PnDN) and hands the task to the controller at FMBM_OFNE.  A controller program (written here) records
the IC and the first frame bytes, DMA-writes a result word into the external frame and enqueues; after the
enqueue FMQM_PnEN 0x5000c0 releases the task and QMI dequeues the next frame.  This is FMD's host-command
port set-up (fman_port.c init_bmi_oh, fm_port.c QMI defaults).

Expected values are worked out here from the RM text (5.4.3.1 Context A/B, 5.5.5.7 BMI offline flow,
5.5.6.11 enqueue FQID) and the model's stated assumptions, not taken from the model.

    python3 tests/test_offline.py [-k substring]
"""
import os
import sys
import traceback

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
from fman_emu.hw import BMI, ModelError  # noqa: E402
from test_hw_model import DATA, DDR, BPID, eq, raises, normal_mode  # noqa: E402

OH = 0x02
PAGE = BMI + OH * 0x1000
FQ_IN, FQ_CONF, FQ_CTX = 0x200, 0x201, 0x202
CHANNEL = 0x801                 # sub-portal 1 (the Tx port of normal_mode serves 0x800)
BUF = DDR + 0x100000            # the host's frame buffer
RESULT = 0x1F2E3D4C
OVFQ, ICMD, A1V, A2V, A0V, B0V, OVOM = (1 << (63 - n) for n in range(7))

# OH entry: IC 0x00..0x3f -> DATA+0x200, frame bytes 0..15 (r28) -> DATA+0x240, a count at DATA+0x2fc;
# the result word goes to the external frame at offset 12 by DMA, then QMI enqueue (no task.set_fqid,
# as the host-command completion of NXP's microcode).
OH_PROG = ("    park.cont 0x0\noh_entry:\n    lihi16 r3, 0x3\n"
           + "".join(f"    memw.read.s0 0x4, r26, {4 * n:#x}\n    memw.write.s0 0x4, r3, {0x200 + 4 * n:#x}\n"
                     for n in range(16))
           + "".join(f"    memw.read.s0 0x4, r28, {4 * n:#x}\n    memw.write.s0 0x4, r3, {0x240 + 4 * n:#x}\n"
                     for n in range(4))
           + f"""\
    memw.read.s0 0x4, r3, 0x2fc
    addi16 r4, 0x1
    memw.write.s0 0x4, r3, 0x2fc
    lihi16 r7, {RESULT >> 16:#x}
    ori16 r7, {RESULT & 0xFFFF:#x}
    memw.write.s0 0x7, r3, 0x2f0
    memw.read.s0 0x5, r26, 0x4
    addi16 r5, 0xc
    li16 r4, 0
    lihi16 r6, 0x3
    ori16 r6, 0x2f0
    dma.count 0x4
    dma.write r4, r6, configured
    lihi16 r0, 0x54
    task.boundary preserve, r0
""")


def rig(*, fetch=0x500208, budget=1, opp=0, occb=0, ofpne=0, prai=None, oim=0, ofqid=FQ_CONF,
        context_a=0, context_b=0, program=OH_PROG, extra=None, **options):
    f, labels = normal_mode(program, fq=False, **options)
    f.fq_init(FQ_IN, CHANNEL, context_a=context_a, context_b=context_b)
    for fq in (FQ_CONF, FQ_CTX):
        f.fq_init(fq, 0x0C0)                                    # the host's confirmation channel
    f.host_write32(BMI + 0x104 + (OH - 1) * 4, (budget - 1) << 24)   # FMBM_PP MXT
    regs = {0x010: 0x580000, 0x014: labels["oh_entry"], 0x024: opp, 0x028: occb, 0x01C: ofpne, 0x02C: oim,
            0x060: ofqid, 0x070: 0x540000, 0x41C: 0x5000C0, 0x42C: fetch, 0x430: (CHANNEL & 0xF) << 20,
            0x400: 0x80000000}
    for offset, value in regs.items():
        f.host_write32(PAGE + offset, value)
    for n, value in enumerate(prai or ()):
        f.host_write32(PAGE + 0x040 + 4 * n, value)
    for offset, value in (extra(labels) if extra else {}).items():
        f.host_write32(PAGE + offset, value)
    f.host_write32(PAGE, 0x80000000)
    return f, labels


def frame(n, size=64):
    return bytes((n * 7 + i) & 0xFF for i in range(size))


def put(f, n, *, offset=0x20, size=64, bpid=0, address=None, command=0):
    address = BUF + 0x1000 * n if address is None else address
    f.cpu.external.dma_write(address + offset, frame(n, size))
    return (bpid << 16 | address >> 32, address & 0xFFFFFFFF, offset << 20 | size, command)


def send(f, fd):
    f.host_enqueue(FQ_IN, fd)
    f.run()


def seen(f):
    ic = [f.muram.r32(DATA + 0x200 + 4 * n) for n in range(16)]
    data = b"".join(f.muram.r32(DATA + 0x240 + 4 * n).to_bytes(4, "big") for n in range(4))
    return ic, data


# ------------------------------------------------------------------------------------------------------
def test_dequeue_fetch_enqueue():
    """One FD: the IC holds the FD and the port's defaults, r28 is at the frame's first byte, the frame goes to
    FMBM_OFQID with the DMA-written result in its buffer, the task is released and its buffers come back."""
    prai = [0x11000000, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88]
    f, _ = rig(opp=0x07, occb=0x00012340, ofpne=0x440000, prai=prai)
    free_tnums, free_buffers = len(f.free_tnums), len(f.free_buffers)
    fd = put(f, 1)
    eq(f.host_enqueue(FQ_IN, fd), True, "accepted")
    f.run()
    ic, data = seen(f)
    eq(ic[:4], list(fd), "IC 0x00: the FD")
    eq(ic[4], FQ_CONF, "ICAD B0 0, FQID = FMBM_OFQID")
    eq(ic[5], 0x00070000, "ICAD A2 0, A0 = FMBM_OPP PNUM (bits 24-31, as the register figure; the ICAD table says 8-15), A1 0")
    eq(ic[6:8], [0x00012340, 0x440000], "IC 0x18 FMBM_OCCB, 0x1c KS 0 + FMBM_OFPNE")
    eq(ic[8:16], prai, "Parse Result defaults from FMBM_OPRAI")
    eq(data, frame(1)[:16], "r28 at the first frame byte")
    eq(f.host_dequeue(FQ_CONF), fd, "confirmation: the same FD")
    eq(int.from_bytes(f.cpu.external.dma_read(BUF + 0x1000 + 0x0C, 4), "big"), RESULT, "result at FD address + 12")
    eq((len(f.free_tnums), len(f.free_buffers), f.ports[OH].tasks), (free_tnums, free_buffers, set()), "released")
    eq((f.stats["oh_dequeued"], f.stats["oh_fetched"], f.stats["handover_dma"]), (1, 1, 1), "stats")


def test_default_prai():
    """FMBM_OPRAI left at reset: Parse Result words 0..3 = PortID << 24, 0, 0, 0; words 4..7 all ones
    (offsets 0xff: none found) -- ASSUMED, as the Rx port's defaults."""
    f, _ = rig()
    f.host_enqueue(FQ_IN, put(f, 2))
    f.run()
    eq(seen(f)[0][8:16], [OH << 24, 0, 0, 0] + [0xFFFFFFFF] * 4, "defaults")


def test_context_overrides():
    """Context A A0V/A1V/B0V and OVFQ: PPID, A1, B0 (and A2 VSPE) from the FQD; the enqueue goes to context B's
    FQID.  Without the valid bits the port registers stay."""
    context_a = A0V | A1V | B0V | OVFQ | 0x5A << 48 | 0xBEEF << 32 | 0x01 << 24
    f, _ = rig(opp=0x07, ofqid=0x3C000000 | FQ_CONF, context_a=context_a, context_b=0x21 << 24 | FQ_CTX)
    fd = put(f, 3)
    f.host_enqueue(FQ_IN, fd)
    f.run()
    ic, _ = seen(f)
    eq(ic[4], 0x21 << 24 | FQ_CTX, "ICAD B0 and FQID from context B")
    eq(ic[5], 0x01 << 24 | 0x5A << 16 | 0xBEEF, "A2 VSPE, A0, A1 from context A")
    eq((f.host_dequeue(FQ_CTX), f.host_dequeue(FQ_CONF)), (fd, None), "OVFQ: context B's FQID")

    f, _ = rig(opp=0x07, ofqid=0x3C000000 | FQ_CONF, context_b=0x21 << 24 | FQ_CTX)
    f.host_enqueue(FQ_IN, put(f, 3))
    f.run()
    ic, _ = seen(f)
    eq((ic[4], ic[5]), (0x3C000000 | FQ_CONF, 0x00070000), "no valid bits: the port's values")
    eq(f.host_dequeue(FQ_CONF) is not None, True, "default FQID")


def test_icmd():
    """FD command bits other than DCL4C are refused (not modelled); with context A ICMD they are ignored."""
    f, _ = rig()
    raises(ModelError, lambda: send(f, put(f, 4, command=0x40000000)), "RPD without ICMD")
    f, _ = rig(context_a=ICMD)
    f.host_enqueue(FQ_IN, put(f, 4, command=0x40000123))
    f.run()
    eq(seen(f)[0][3], 0x40000123, "ICMD: command execution ignored, fd[3] preserved verbatim (board 2026-12-12)")


def test_one_task_in_order():
    """FMBM_PP MXT 0 (FMD's host-command port): one task at a time, frames in FQ order."""
    f, _ = rig()
    fds = [put(f, n) for n in range(1, 4)]
    for fd in fds:
        f.host_enqueue(FQ_IN, fd)
    eq((len(f.ports[OH].tasks), len(f.qman[FQ_IN]["frames"])), (1, 2), "one task, two frames left in the FQ")
    f.run()
    eq([f.host_dequeue(FQ_CONF) for _ in range(4)], fds + [None], "all confirmed, in order")
    eq(f.muram.r32(DATA + 0x2FC), 3, "three runs")
    f, _ = rig(budget=3)
    for n in range(1, 4):
        f.host_enqueue(FQ_IN, put(f, n))
    eq(len(f.ports[OH].tasks), 3, "MXT 2: three tasks")


def test_fetch_all_ebd():
    """FMQM_PnDN 0x50020c with context A A2V EBD: the whole 300-byte frame in two linked internal buffers, the
    external buffer back to the FD's pool at the fetch."""
    f, _ = rig(fetch=0x50020C, context_a=A2V | 0x80 << 24)
    pool = list(f.pool(BPID))
    fd = put(f, 5, size=300, bpid=BPID)
    f.host_enqueue(FQ_IN, fd)
    f.run()
    eq(seen(f)[1], frame(5, 300)[:16], "first bytes")
    eq((f.pool(BPID), f.bman_log[-1]), (pool + [BUF + 0x5000], ("fetched", BPID, BUF + 0x5000)), "EBD")
    eq(f.host_dequeue(FQ_CONF), fd, "enqueued")


def test_refusals():
    f, _ = rig()
    raises(ModelError, lambda: send(f, put(f, 6)[:2] + (1 << 29 | 64, 0)), "S/G FD")
    f, _ = rig(oim=0x00200000)
    raises(ModelError, lambda: send(f, put(f, 6)), "internal margin")
    f, _ = rig(ofqid=0)
    raises(ModelError, lambda: send(f, put(f, 6)), "enqueue FQID 0")
    f, _ = rig(open_dma_at_handover="refuse")
    raises(ModelError, lambda: send(f, put(f, 6)), "open DMA refused")
    f, _ = rig(context_a=A2V | 0x80 << 24)
    raises(ModelError, lambda: send(f, put(f, 6)), "EBD with the header fetch")
    f, _ = rig()
    eq(f.host_enqueue(0x999, put(f, 6)), False, "uninitialised FQ")


# Continuous mode: the first pass sets ICAD A2 NL and enqueues; BMI keeps the task and its internal buffers and
# invokes FMBM_OCMNE ("again"), which counts, records the first frame word, clears NL and enqueues once more.
NL_PROG = """    park.cont 0x0
oh_entry:
    li16 r1, 0x10
    frame.icad_a2_ops.read r2
    or32 r2, r2, r1
    frame.icad_a2_ops.set r2, r2
    lihi16 r0, 0x54
    task.boundary preserve, r0
again:
    lihi16 r3, 0x3
    memw.read.s0 0x4, r3, 0x2fc
    addi16 r4, 0x1
    memw.write.s0 0x4, r3, 0x2fc
    memw.read.s0 0x5, r28, 0x0
    memw.write.s0 0x5, r3, 0x240
    li16 r1, 0x10
    frame.icad_a2_ops.read r2
    andn32 r2, r2, r1
    frame.icad_a2_ops.set r2, r2
    lihi16 r0, 0x54
    task.boundary preserve, r0
"""

# Offline prepare to enqueue with the A2 bits in r5, then FMBM_OFENE = after_prepare: order-restoring enqueue.
PREP_PROG = """    park.cont 0x0
oh_entry:
    frame.icad_a2_ops.read r2
    or32 r2, r2, r5
    frame.icad_a2_ops.set r2, r2
    lihi16 r0, 0x50
    ori16 r0, 0x2
    task.boundary preserve, r0
after_prepare:
    lihi16 r0, 0xd4
    task.boundary preserve, r0
"""


def a2_bits(value):
    return PREP_PROG.replace("oh_entry:\n", f"oh_entry:\n    li16 r5, {value:#x}\n")


def test_continuous_mode():
    """ICAD A2 NL (RM Table 5-24, 5.5.5.3.4, Table 5-87; ASSUMED, not board-probed): after the enqueue the release
    stage keeps the task, its IC and internal buffers and goes on at FMBM_OCMNE; the second enqueue without NL
    releases everything."""
    f, _ = rig(program=NL_PROG, extra=lambda labels: {0x07C: labels["again"]})
    free_tnums, free_buffers = len(f.free_tnums), len(f.free_buffers)
    fd = put(f, 7)
    send(f, fd)
    eq([f.host_dequeue(FQ_CONF) for _ in range(3)], [fd, fd, None], "the FD enqueued twice")
    eq(f.muram.r32(DATA + 0x2FC), 1, "OCMNE ran once")
    eq(f.muram.r32(DATA + 0x240).to_bytes(4, "big"), frame(7)[:4], "the frame is still in its internal buffers")
    eq((len(f.free_tnums), len(f.free_buffers), f.ports[OH].tasks), (free_tnums, free_buffers, set()), "released")
    eq(f.stats["continuous"], 1, "stats")
    f, _ = rig(program=NL_PROG)
    raises(ModelError, lambda: send(f, put(f, 7)), "NL with FMBM_OCMNE 0")


def test_prepare_without_allocation():
    """Offline prepare to enqueue (RM 5.5.5.7.4): no allocation unless VSPE = 1 and EBAD = 0, so FWD/EBAD/CWD have
    nothing to act on; the FD stays as dequeued, then FMBM_OFENE; the 0xd40000 enqueue needs FMBM_OFCA OR."""
    for bits in (0x00, 0x20, 0x40, 0x68):
        f, _ = rig(program=a2_bits(bits), extra=lambda labels: {0x070: labels["after_prepare"], 0x018: 0x80000000})
        pool = list(f.pool(BPID))
        fd = put(f, 8, bpid=BPID)
        send(f, fd)
        eq((f.host_dequeue(FQ_CONF), f.pool(BPID)), (fd, pool), f"A2 {bits:#04x}: same FD, no buffer taken")
    f, _ = rig(program=a2_bits(0x20), opp=0x01000000,
               extra=lambda labels: {0x070: labels["after_prepare"], 0x018: 0x80000000})
    raises(ModelError, lambda: send(f, put(f, 8)), "VSPE = 1, EBAD = 0: allocation is not modelled")
    f, _ = rig(program=a2_bits(0), extra=lambda labels: {0x070: labels["after_prepare"], 0x018: 0x000C0000})
    raises(ModelError, lambda: send(f, put(f, 8)), "order restoration without FMBM_OFCA OR")
    # FMBM_OFENE 0: controller action 0 runs the reset entry (here park.cont 0x0) as the frame's task, which keeps
    # the port's one task slot: nothing is enqueued and the next frame stays queued (board, v210 + FMD's IPR).
    f, _ = rig(program=a2_bits(0), extra=lambda labels: {0x070: 0})
    send(f, put(f, 8))
    send(f, put(f, 9))
    eq((f.host_dequeue(FQ_CONF), len(f.qman[FQ_IN]["frames"]), len(f.ports[OH].tasks)), (None, 1, 1),
       "FMBM_OFENE 0: the task parks in the reset entry; the port takes no other frame")


def test_no_enqueue():
    """ICAD A2 NENQ (RM Table 5-24, FMan_v3; board 2026-11-23: NXP v106's IP reassembly keeps each fragment so):
    after the prepare to enqueue BMI skips the enqueue and releases the task's internal resources; the FD's
    buffer goes back to no pool and the port takes the next frame."""
    f, _ = rig(program=a2_bits(0x04), extra=lambda labels: {0x070: labels["after_prepare"], 0x018: 0x80000000})
    pool, free_tnums, free_buffers = list(f.pool(BPID)), len(f.free_tnums), len(f.free_buffers)
    for n in (8, 9):
        send(f, put(f, n, bpid=BPID))
    eq((f.host_dequeue(FQ_CONF), f.pool(BPID), f.ports[OH].tasks, len(f.free_tnums), len(f.free_buffers)),
       (None, pool, set(), free_tnums, free_buffers), "nothing enqueued, nothing returned, everything released")
    eq((f.stats["oh_no_enqueue"], len(f.qman[FQ_IN]["frames"])), (2, 0), "both frames taken")



def test_discard_decision():
    """'Discard Frame' 0x5000c1 on an offline port (RM 5.5.6.8, Table 5-190; board 2026-11-23 with v210): DIS
    (FD status bit 14) is set; masks 0 enqueue to the frame's queue, FMBM_OFSDM drops the frame (its buffer is
    returned to no pool, the port goes on), FMBM_OFSEM or FMBM_OFSDM with FMBM_OCFG[FDOVR] pick FMBM_OEFQID."""
    prog = PREP_PROG.replace("ori16 r0, 0x2\n", "ori16 r0, 0xc1\n")
    dis = 0x00020000
    for sdm, sem, ocfg, where in ((0, 0, 0x80000000, FQ_CONF), (dis, 0, 0x80000000, None),
                                  (0, dis, 0x80000000, FQ_CTX), (dis, 0, 0x81000000, FQ_CTX),
                                  (0x10, 0, 0x81000000, FQ_CONF)):
        f, _ = rig(program=prog.replace("oh_entry:\n", "oh_entry:\n    li16 r5, 0x20\n"),
            extra=lambda labels: {0x070: 0x540000, 0x064: FQ_CTX, 0x068: sdm, 0x06C: sem})
        f.host_write32(PAGE, ocfg)
        pool = list(f.pool(BPID))
        fds = [put(f, n, bpid=BPID) for n in (8, 9)]
        for fd in fds:
            send(f, fd)
        got = {q: [f.host_dequeue(q) for _ in range(3)] for q in (FQ_CONF, FQ_CTX)}
        marked = [fd[:3] + (fd[3] | dis,) for fd in fds]
        want = {q: (marked if q == where else []) + [None] * (3 - (2 if q == where else 0)) for q in (FQ_CONF, FQ_CTX)}
        eq((got, f.pool(BPID), f.ports[OH].tasks), (want, pool, set()), f"OFSDM {sdm:#x} OFSEM {sem:#x} OCFG {ocfg:#x}")


def test_parse_fetched_frame():
    """FMBM_OFNE = the parser after a whole-frame fetch, then FMBM_OFPNE: the Parse Result in the IC describes
    the fetched Ethernet/IPv4/UDP frame (first IP header at 14, L4 at 34)."""
    f, labels = rig(fetch=0x50020C, extra=lambda labels: {0x014: 0x440000, 0x01C: labels["oh_entry"]})
    f.host_write32(0xC7000 + 0x844, 1)                         # FMPR_RPIMAC: PEN
    ip = bytes([0x45, 0, 0, 28, 0, 0, 0, 0, 64, 17, 0, 0, 10, 0, 0, 1, 10, 0, 0, 2])
    s = sum(int.from_bytes(ip[k:k + 2], "big") for k in range(0, 20, 2))
    s = (s & 0xFFFF) + (s >> 16)
    ip = ip[:10] + (~s & 0xFFFF).to_bytes(2, "big") + ip[12:]
    data = bytes(6) + bytes([2, 0, 0, 0, 0, 1]) + b"\x08\x00" + ip + bytes([0, 1, 0, 2, 0, 8, 0, 0]) + bytes(18)
    f.cpu.external.dma_write(BUF + 0x20, data)
    send(f, (0, BUF & 0xFFFFFFFF, 0x20 << 20 | len(data), 0))
    ic, _ = seen(f)
    eq((ic[14] & 0xFF, ic[15] >> 8 & 0xFF), (14, 34), "IP1 and L4 offsets")
    eq(f.stats["parsed"], 1, "parsed once")


def test_parse_from_a_start_offset():
    """The parser starts at r28's top byte within the first internal buffer (frame.base.merge_hi8, then NIA
    0x440000), with the IC FD's length (board 2026-11-23: NXP v106 builds the reassembled frame's headers at buffer
    + 8 and has them parsed so).  Offsets in the Parse Result are from that start; the window ends at the parse end."""
    prog = OH_PROG.replace("    park.cont 0x0\n", """    park.cont 0x0
shift:
    lihi16 r1, 0x800
    frame.base.merge_hi8 r1, r1
    memw.read.s0 0x2, r26, 0x8
    subi16 r2, 8
    memw.write.s0 0x2, r26, 0x8
    lihi16 r0, 0x44
    task.boundary preserve, r0
""")
    f, labels = rig(fetch=0x50020C, program=prog, extra=lambda labels: {0x014: labels["shift"], 0x01C: labels["oh_entry"]})
    f.host_write32(0xC7000 + 0x844, 1)                         # FMPR_RPIMAC: PEN
    ip = bytes([0x45, 0, 0, 28, 0, 0, 0, 0, 64, 17, 0, 0, 10, 0, 0, 1, 10, 0, 0, 2])
    s = sum(int.from_bytes(ip[k:k + 2], "big") for k in range(0, 20, 2))
    s = (s & 0xFFFF) + (s >> 16)
    ip = ip[:10] + (~s & 0xFFFF).to_bytes(2, "big") + ip[12:]
    data = bytes(6) + bytes([2, 0, 0, 0, 0, 1]) + b"\x08\x00" + ip + bytes([0, 1, 0, 2, 0, 8, 0, 0]) + bytes(range(18))
    junk = b"\x81" * 8                                          # parsed from offset 0 this would be no Ethernet frame
    f.cpu.external.dma_write(BUF + 0x20, junk + data)
    send(f, (0, BUF & 0xFFFFFFFF, 0x20 << 20 | len(junk + data), 0))
    ic, window = seen(f)
    eq((ic[8] & 0xFFFF, ic[9] >> 16, ic[9] >> 8 & 0xFF, ic[10] >> 16, ic[14] & 0xFF, ic[15] >> 8 & 0xFF),
       (0x8000, 0x8000, 0x40, 2, 14, 34), "L2R, L3R, L4R, NxtHdr (UDP destination port), IP1 and L4 offsets")
    eq(window, data[42:58], "the frame window at the parse end")


def _link_prog(unit):
    """At the entry: BMI link (FMBM reg 0x388 of the port, through unit 12) of the IC's buffer to MURAM `unit`, then
    the IC buffer to itself (the chain's end), then the recording program."""
    return OH_PROG.replace("    park.cont 0x0\n", f"""    park.cont 0x0
link:
    frame.port_id r1
    lsl32 r1, r1, 0xc
    lihi16 r2, 0x8
    ori16 r2, 0x388
    add32 r1, r2, r1
    lsr32 r4, r26, 0x8
    lsl32 r4, r4, 0x10
    or32 r5, r31, r4
    ori16 r4, {unit >> 8:#x}
    unit12.store32 r4, r1
    lsr32 r6, r26, 0x8
    or32 r5, r5, r6
    unit12.store32 r5, r1
    xfer14 oh_entry
""")


def test_link_to_a_foreign_unit():
    """A BMI link (reg 0x388) may name a MURAM unit outside BMI's internal-buffer pool, which belongs to no task
    (board 2026-11-23: NXP v106's IP reassembly links its IC buffer to a unit of FMD's reassembly buffer pool and
    unlinks it again); a unit of the pool the task does not own is refused."""
    f, _ = rig()
    foreign, inside = f.fifo_bounds[1], f.fifo_bounds[1] - 0x100      # past the pool; its last unit (free)
    f, _ = rig(program=_link_prog(foreign), extra=lambda labels: {0x014: labels["link"]})
    fd = put(f, 3)
    send(f, fd)
    eq((f.host_dequeue(FQ_CONF), f.links), (fd, {}), "linked, unlinked, enqueued")
    f, _ = rig(program=_link_prog(inside), extra=lambda labels: {0x014: labels["link"]})
    raises(ModelError, lambda: send(f, put(f, 3)), "a pool unit the task does not own")


def test_orr_release_without_retire():
    """An ordered offline-port enqueue (0xd40000) releases waiting tasks in port.orr_waiting as soon
    as the earlier task passes the enqueue, even when FMQM_PnEN continues to a controller action."""
    prog = """
    park.cont 0x0
oh_entry:
    membu.readz 0x4, r28, 0x0
    cbrz14 slow
enq:
    lihi16 r0, 0xd4
    task.boundary preserve, r0
slow:
    wait.cont enq
after_enq:
    lihi16 r0, 0x50
    ori16 r0, 0xc0
    task.boundary preserve, r0
"""
    f, labels = rig(budget=2, program=prog, extra=lambda labels: {0x41C: labels["after_enq"]})
    # Frame 0 starts with byte 0 (slow: yields once); frame 1 starts with 7 (reaches 0xd40000 first, held in orr_waiting)
    fd0 = put(f, 0)
    fd1 = put(f, 1)
    f.host_enqueue(FQ_IN, fd0)
    f.host_enqueue(FQ_IN, fd1)
    f.run()
    eq((f.host_dequeue(FQ_CONF), f.host_dequeue(FQ_CONF)), (fd0, fd1), "dequeued in order")
    eq((f.stats["orr_held"], f.ports[OH].orr_waiting), (1, []), "second frame held then released on enqueue")


TESTS = [(name, fn) for name, fn in sorted(globals().items()) if name.startswith("test_")]


def main():
    selected = sys.argv[2] if len(sys.argv) > 2 and sys.argv[1] == "-k" else ""
    failed = 0
    run_tests = [(n, fn) for n, fn in TESTS if selected in n]
    for name, fn in run_tests:
        try:
            fn()
        except Exception:
            failed += 1
            print(f"FAIL {name}")
            traceback.print_exc()
    print(f"offline port: {len(run_tests) - failed}/{len(run_tests)} passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
