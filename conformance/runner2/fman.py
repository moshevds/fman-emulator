"""FMan/BMan building blocks for runner streams (probes/runner/API.md section 4).  EXPERIMENT tooling.

Each function appends ops to a runner.Stream and returns Refs; nothing touches the board
until the stream runs.  Board-side guards (Stream.require, CRC expectations) end the run
early instead of letting a later step act on a bad state.

Register facts are the ones the v2 probe set used on the board (probes/dpaa/v2/dpaa_probe.py,
which cites loader/README.md, RM 5.5, DPAA RM 4.2.4, Linux fman.c/bman.c); this module only
re-expresses that sequence as stream ops.
"""
import struct

FMAN = 0x01A00000
BMAN = 0x01890000
BP_CE, BP_CI = 0x508000000, 0x50C000000           # BMan software portal 0 (v2: board-used)
FMFP_TSP = 0xC3068                                  # FPM time stamp: +1 per FMan clock, 600 MHz (N-set, 2026-11-17;
TSP_HZ = 600_000_000                                #   runner v1 assumed 700 MHz: its ns figures are 7/6 too small)

IRAM_IADD, IRAM_IDATA, IRAM_IREADY, IADD_AIE = 0xC4000, 0xC4004, 0xC400C, 0x80000000
FM_RSTC, QMI_GS = 0xC30CC, 0x80420
FPM_PRC, FPM_MXD, FPM_TSC1, FPM_TSC2 = 0xC3004, 0xC300C, 0xC3060, 0xC3064
BMI_INIT, BMI_CFG1, BMI_CFG2 = 0x80000, 0x80004, 0x80008
B_POOL_CONTENT, B_FBPR_FPC, B_STATE_IDLE, B_ECSR = 0x600, 0x800, 0x960, 0xA00
B_IP_REV_1, B_FBPR_BARE, B_FBPR_BAR, B_FBPR_AR, B_ICIDR, B_ERR_ISR = 0xBF8, 0xC00, 0xC04, 0xC10, 0xD08, 0xE00
P_CFG = 0x3300
FBPR_BASE, FBPR_AR_64K = 0x900FF0000, 15            # write-once per SoC reset: reuse exactly this

# Ports whose BMI config bit 31 means "enabled": Rx 0x08..0x11, Tx 0x28..0x31, offline 0x02..0x07
BUSY_PORTS = list(range(0x08, 0x12)) + list(range(0x28, 0x32)) + list(range(0x02, 0x08))


def fm(off):
    return FMAN + off


def image_words(path, magic=None):
    """Big-endian 32-bit words of a swasm image; optional magic check of word 1 (v2: 'DPAP')."""
    data = open(path, "rb").read()
    if len(data) % 4:
        raise ValueError(f"{path}: not a whole number of words")
    words = list(struct.unpack(f">{len(data) // 4}I", data))
    if magic is not None and words[1] != magic:
        raise ValueError(f"{path}: word 1 0x{words[1]:08x} is not the magic 0x{magic:08x}")
    return words


def require_ports_idle(s):
    """Guard: end the run unless every port listed in BUSY_PORTS is disabled (no FMan reset under traffic)."""
    for pid in BUSY_PORTS:
        s.require(fm(0x80000 + pid * 0x1000), 0x80000000, 0, be=True)


def fman_reset(s, bmi_pool_end=0x30000, port_buffers=((0x03, 0x00000100, 0x2F), (0x10, 0x0D000700, 0x5F),
                                                       (0x30, 0x0D000B00, 0x3F)), zero=(0x30000, 0x2000)):
    """FMan reset and the minimal BMI common state of the v2 probes (loader/README.md step 2c):
    BMI pool 0x1000..bmi_pool_end, per-port buffers (pid, FMBM_PP, FMBM_PFS), FMFP_TSP running."""
    require_ports_idle(s)
    s.w32(fm(IRAM_IREADY), 0x80000000, be=True)
    s.w32(fm(FM_RSTC), 0x80000000, be=True)
    s.poll32(fm(FM_RSTC), 0x80000000, 0, timeout_s=0.1, be=True, fatal=True)
    s.r32(fm(QMI_GS), be=True)
    s.skip_if(0x2, 0, 1)                                # QMI_GS bit 1 clear: no second reset
    s.w32(fm(FM_RSTC), 0x00010000, be=True)
    buffers = (bmi_pool_end - 0x1000) // 256
    s.w32(fm(BMI_CFG1), ((buffers - 1) << 16) | (0x1000 // 256), be=True)
    s.w32(fm(BMI_CFG2), 0x007B0000, be=True)
    for pid, pp, pfs in port_buffers:
        s.w32(fm(0x80104 + 4 * (pid - 1)), pp, be=True)
        s.w32(fm(0x80204 + 4 * (pid - 1)), pfs, be=True)
    s.w32(fm(BMI_INIT), 0x80000000, be=True)
    s.rmw32(fm(FPM_MXD), clear=0x1F000000, be=True)
    s.w32(fm(0xC3074), 0x00FF0000, be=True)
    s.w32(fm(0xC3078), 0, be=True)
    s.w32(fm(0xC307C), 0, be=True)
    if zero:
        s.fill(fm(zero[0]), 0, zero[1])
    s.w32(fm(FPM_TSC2), 0x00010000, be=True)
    s.w32(fm(FPM_TSC1), 0x80000000, be=True)


def iram_load(s, words, start=True):
    """Auto-increment I-RAM write (Linux fman.c load_fman_ucode), a select readback whose CRC must
    match (else the run ends with CHECK_FAIL before IREADY), then IREADY.  Returns the readback Ref."""
    s.w32(fm(IRAM_IADD), IADD_AIE, be=True)
    s.poll32(fm(IRAM_IADD), 0xFFFFFFFF, IADD_AIE, timeout_s=0.01, be=True, fatal=True)
    s.wblock(fm(IRAM_IDATA), words, inc=False, be=True)
    back = s.selread(fm(IRAM_IADD), fm(IRAM_IDATA), len(words), start=0, step=4, be=True,
                     expect=s.crc_words(words))
    s.w32(fm(IRAM_IADD), 0, be=True)
    if start:
        s.w32(fm(IRAM_IREADY), 0x80000000, be=True)
    return back


def prc(pid):
    c = 1 if pid % 2 == 0 else 2
    return pid << 24 | c << 16 | c


def start_offline(s, pid=0x03, ofdne=0x0C, ofne=0x10, ofene=0x12):
    """Offline port with the v2 probe image's vectors (command task 0x0c, post-fetch 0x10, post-enqueue 0x12)."""
    o = fm(0x80000 + pid * 0x1000)
    s.w32(fm(FPM_PRC), prc(pid), be=True)
    s.w32(o + 0x000, 0, be=True)
    for off in (0x008, 0x00C, 0x01C, 0x060, 0x064):
        s.w32(o + off, 0, be=True)
    s.w32(o + 0x010, ofdne, be=True)
    s.w32(o + 0x014, ofne, be=True)
    s.w32(o + 0x070, ofene, be=True)
    s.w32(o + 0x000, 0x80000000, be=True)


def stop_offline(s, pid=0x03):
    s.w32(fm(0x80000 + pid * 0x1000), 0, be=True)


class Mailbox:
    """The v2/v3 probe images' command mailbox in MURAM (PB_* in probes/dpaa/v2/dpaa_probe.py)."""

    OFF = {"MAGIC": 0x000, "BOOT": 0x004, "CMD": 0x020, "ST": 0x024, "A0": 0x028, "R0": 0x038, "ALIVE": 0x04C,
           "UNEXP": 0x050}

    def __init__(self, base=0x30000):
        self.base = base

    def at(self, name_or_off):
        off = self.OFF[name_or_off] if isinstance(name_or_off, str) else name_or_off
        return fm(self.base + off)

    def w(self, s, name, value):
        s.w32(self.at(name), value, be=True)

    def r(self, s, name):
        return s.r32(self.at(name), be=True)

    def ready(self, s, magic=0x44504150, alive_min=3, timeout_s=1.0):
        """After IREADY: wait for the image's magic, read the six BOOT words; after start_offline,
        call alive() to wait for the command task.  Returns the BOOT Ref."""
        s.poll32(self.at("MAGIC"), 0xFFFFFFFF, magic, timeout_s=timeout_s, be=True, fatal=True)
        return s.rblock(self.at("BOOT"), 6, be=True)

    def alive(self, s, alive_min=3, timeout_s=1.0):
        """Wait until PB_ALIVE >= alive_min (the offline command task polls).  Returns (poll, UNEXP) Refs."""
        poll = s.poll32(self.at("ALIVE"), 0xFFFFFFFF, alive_min, cmp="ge", timeout_s=timeout_s, be=True, fatal=True)
        return poll, self.r(s, "UNEXP")

    def cmd(self, s, n, a=(0, 0, 0, 0), timeout_s=1.0, fatal=True):
        """A0..A3, ST = ~0, CMD = n, wait CMD == 0.  Returns (poll, [ST, R0, R1, R2, R3]) Refs."""
        s.wblock(self.at("A0"), list(a) + [0] * (4 - len(a)), be=True)
        s.w32(self.at("ST"), 0xFFFFFFFF, be=True)
        s.w32(self.at("CMD"), n, be=True)
        done = s.poll32(self.at("CMD"), 0xFFFFFFFF, 0, timeout_s=timeout_s, be=True, fatal=fatal)
        st = s.r32(self.at("ST"), be=True)
        rr = s.rblock(self.at("R0"), 4, be=True)
        return done, st, rr


def bman_init(s, fbpr_base=FBPR_BASE, fbpr_ar=FBPR_AR_64K):
    """Program FBPR unless already programmed (write-once per SoC reset), then require that it is ours.
    Returns Refs (ip_rev, fbpr_ar_before, fpc, ecsr, err_isr)."""
    s.require(BMAN + B_IP_REV_1, 0xFFFFFFFF, 0x0A020201, be=True)
    ip = s.r32(BMAN + B_IP_REV_1, be=True)
    ar = s.r32(BMAN + B_FBPR_AR, be=True)
    s.skip_if(0xFFFFFFFF, 0, 4, cmp="ne")               # already programmed: keep (and check below)
    s.w32(BMAN + B_FBPR_BARE, fbpr_base >> 32, be=True)
    s.w32(BMAN + B_FBPR_BAR, fbpr_base & 0xFFFFFFFF, be=True)
    s.w32(BMAN + B_ICIDR, 0, be=True)
    s.w32(BMAN + B_FBPR_AR, fbpr_ar, be=True)
    s.require(BMAN + B_FBPR_BARE, 0xFFFFFFFF, fbpr_base >> 32, be=True)
    s.require(BMAN + B_FBPR_BAR, 0xFFFFFFFF, fbpr_base & 0xFFFFFFFF, be=True)
    s.poll32(BMAN + B_FBPR_FPC, 0xFFFFFFFF, 0, cmp="ne", timeout_s=0.1, be=True, fatal=True)
    s.poll32(BMAN + B_STATE_IDLE, 0xFFFFFFFF, 3, timeout_s=0.1, be=True, fatal=True)
    s.w32(BP_CI + P_CFG, 2, be=True)                    # valid-bit RCR mode
    fpc = s.r32(BMAN + B_FBPR_FPC, be=True)
    ecsr = s.r32(BMAN + B_ECSR, be=True)
    isr = s.r32(BMAN + B_ERR_ISR, be=True)
    return ip, ar, fpc, ecsr, isr


def pools(s, n=64):
    """BMAN_POOLn_CONTENT for n pools, one Ref (list)."""
    return s.rblock(BMAN + B_POOL_CONTENT, n, be=True)


def drain(s, bpid, count, timeout_s=0.01):
    """count host acquires from bpid through portal 0 (count is known from an earlier run's pools())."""
    return [s.bm_acquire(BP_CE, BP_CI, bpid, timeout_s) for _ in range(count)]


def tsp(s):
    """FMFP_TSP (600 MHz FMan clock count, TSP_HZ) as a Ref; pair with Stream.ts() for CPU time."""
    return s.r32(fm(FMFP_TSP), be=True)
