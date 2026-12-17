"""The board probe runner, executed against the SoC model instead of the board.

mono-switch-firmware probes/runner2 is a bare-metal aarch64 program that executes an op
stream (built by its host library `runner.py`, class Stream) on the board and returns a
result block.  `run_stream` here is a line-by-line port of its interpreter (runner.c
`run()`, stream format version 2) acting on a soc.Ls1046a: the same stream gives a result
block in the same format, so the host library decodes it as it decodes the board's, and a
probe's checks run unchanged against either.

`EmuBoard` has the `run(stream, on_pause)` method of the host library's Board.  It does not
import the host library: it needs only `stream.compile()` and `stream.decode(block)`.

Differences from the board, by design:
  * time is the SoC model's virtual time (soc.py), so recorded durations and timestamps
    are not the board's; values are;
  * DC (cache maintenance) is a no-op: the model is coherent;
  * an access the model cannot answer raises (soc.SocError, bman.BmanError, hw.ModelError)
    instead of producing a value: that is a modelling gap, not a board behaviour.
"""
import struct
import zlib

from .soc import Ls1046a, CNTFRQ

VERSION, S_MAGIC, R_MAGIC = 2, 0x32534E52, 0x32524E52
(OP_END, OP_W32, OP_R32, OP_W8, OP_R8, OP_W64, OP_R64, OP_RMW32, OP_POLL32, OP_DELAY, OP_TS, OP_FILL,
 OP_COPY, OP_RBYTES, OP_WBLOCK, OP_RBLOCK, OP_SELREAD, OP_DC, OP_PAUSE, OP_MARK, OP_SKIP, OP_LOOP,
 OP_ENDLOOP, OP_BM_REL, OP_BM_ACQ, OP_BM_FILL, OP_BM_DRAIN) = range(27)
F_BE, F_FATAL, F_INC, F_WIDE, F_CRC, CMP_SHIFT, MAX_ARGS = 1 << 8, 1 << 9, 1 << 10, 1 << 11, 1 << 14, 12, 6
(ST_OK, ST_BAD_STREAM, ST_POLL_TIMEOUT, ST_WATCHDOG, ST_EXCEPTION, ST_RESULT_FULL, ST_BAD_OP, ST_RX_FAIL,
 ST_PAUSE_TIMEOUT, ST_BAD_ARGS, ST_CHECK_FAIL) = range(11)
SHDR = struct.Struct("<4I2Q")
RHDR = struct.Struct("<8I8Q")
POLL_STEP = 25                             # ticks between two reads of a poll that finds nothing new (1 us)
M32 = 0xFFFFFFFF


def _bswap(v):
    return int.from_bytes(v.to_bytes(4, "little"), "big")


class _Stop(Exception):
    def __init__(self, status):
        self.status = status


class _Portal:
    """runner.c struct portal: the CPU side of a BMan software portal, learnt on first use."""

    def __init__(self, cpu, ce, ci):
        self.ce, self.ci = ce, ci
        pi = _bswap(cpu.rd32(ci + 0x3000))           # RCR_PI_CINH
        self.rcr_idx, self.rcr_vb = pi & 7, 0x80 if pi & 8 else 0
        self.rr = 0 if cpu.rd8(ce) & 0x80 else 1      # CR verb valid bit
        self.mc_vb = 0x80 if self.rr else 0


class _Cpu:
    """Run state of one stream (runner.c globals and run())."""

    def __init__(self, soc, data, on_pause):
        self.soc, self.on_pause = soc, on_pause
        self.data = data
        self.records = bytearray()
        self.portals = []
        self.opi = 0
        self.err_op = 0
        self.cap = 0

    # memory access (little-endian CPU loads and stores)
    def rd32(self, a):
        return int.from_bytes(self.soc.read(a, 4), "little")

    def wr32(self, a, v):
        self.soc.write(a, (v & M32).to_bytes(4, "little"))

    def rd8(self, a):
        return self.soc.read(a, 1)[0]

    def wr8(self, a, v):
        self.soc.write(a, bytes([v & 0xFF]))

    def rd64(self, a):
        return int.from_bytes(self.soc.read(a, 8), "little")

    def wr64(self, a, v):
        self.soc.write(a, (v & (1 << 64) - 1).to_bytes(8, "little"))

    @staticmethod
    def sw(v, f):
        return _bswap(v) if f & F_BE else v

    def now(self):
        return self.soc.ticks

    # results
    def rec(self, words):
        """Append one record (header + `words`); False when the result area is full."""
        n = len(words)
        hdr = [(self.opi & 0xFFFFF) | (0xFFF if n >= 0xFFF else n) << 20] + ([n] if n >= 0xFFF else [])
        if RHDR.size + len(self.records) + 4 * (len(hdr) + n) > self.cap:
            raise _Stop(ST_RESULT_FULL)
        self.records += struct.pack(f"<{len(hdr) + n}I", *hdr, *(w & M32 for w in words))

    def fail(self, status):
        self.err_op = self.opi
        raise _Stop(status)

    # BMan portal (runner.c bm_release / bm_acquire)
    def portal(self, ce, ci):
        for p in self.portals:
            if p.ce == ce:
                return p
        if len(self.portals) == 4:
            raise _Stop(ST_BAD_OP)
        p = _Portal(self, ce, ci)
        self.portals.append(p)
        return p

    def bm_release(self, p, bpid, addr):
        e, t0 = p.ce + 0x1000 + 64 * p.rcr_idx, self.now()
        pi = p.rcr_idx | (8 if p.rcr_vb else 0)
        while ((pi - (_bswap(self.rd32(p.ci + 0x3100)) & 15)) & 15) >= 7:
            if self.now() - t0 > CNTFRQ // 10:
                return False
            self.soc.advance(POLL_STEP)
        for i in range(1, 16):
            self.wr8(e + i, 0)
        self.wr8(e + 1, bpid)
        for i in range(6):
            self.wr8(e + 2 + i, addr >> (8 * (5 - i)))
        self.wr8(e, 0x21 | p.rcr_vb)                  # verb last
        p.rcr_idx += 1
        if p.rcr_idx == 8:
            p.rcr_idx, p.rcr_vb = 0, p.rcr_vb ^ 0x80
        return True

    def bm_acquire(self, p, bpid, timeout):
        for i in range(2, 16):
            self.wr8(p.ce + i, 0)
        self.wr8(p.ce + 1, bpid)
        self.wr8(p.ce, 0x11 | p.mc_vb)
        rr, t0 = p.ce + (0x140 if p.rr else 0x100), self.now()
        while True:
            v = self.rd8(rr)
            if v:
                break
            if self.now() - t0 > timeout:
                return None
            self.soc.advance(POLL_STEP)
        x = 0
        for i in range(6):
            x = x << 8 | self.rd8(rr + 2 + i)
        p.rr ^= 1
        p.mc_vb ^= 0x80
        return v, x

    # reads recorded whole or as a CRC (runner.c record_read)
    def record_read(self, f, n, get, expect):
        if f & F_CRC:
            raw = b"".join(struct.pack("<I", get(i) & M32) for i in range(0, n, 4))[:n]
            crc = zlib.crc32(raw)
            self.rec([crc, n])
            if f & F_FATAL and crc != expect & M32:
                self.fail(ST_CHECK_FAIL)
            return
        self.rec([get(i) for i in range(0, n, 4)])

    def poll_wait(self, read, ok, limit, deadline):
        """Read until ok(value) or `limit` ticks passed.  Time only passes while the value is
        not yet right; when the FMan is idle nothing can change it, so the wait skips ahead."""
        t0 = self.now()
        while True:
            v = read()
            if ok(v):
                return v, True, self.now() - t0
            if self.now() - t0 >= limit or self.now() >= deadline:
                return v, False, self.now() - t0
            step = POLL_STEP
            if self.soc.quiescent:            # only a timer tick (or the end of the wait) changes anything
                tick = self.soc.next_tick()
                rest = min(t0 + limit, deadline + 1) - self.now()
                step = max(step, min(rest, tick) if tick is not None else rest)
            self.soc.advance(step)


def _decode(words, pos, end):
    w = words[pos]
    code, nargs, ndata = w & 0xFF, (w >> 16) & 7, w >> 19
    if nargs > MAX_ARGS:
        return None
    p, args = pos + 1, [0] * MAX_ARGS
    for i in range(nargs):
        if w & F_WIDE:
            if p + 2 > end:
                return None
            args[i] = words[p] | words[p + 1] << 32
            p += 2
        else:
            if p + 1 > end:
                return None
            args[i] = words[p]
            p += 1
    if p + ndata > end:
        return None
    return w, code, args, words[p:p + ndata], p + ndata


def _cmp_ok(f, v, mask, val):
    v &= mask
    return (v == val, v != val, v >= val, v < val)[(f >> CMP_SHIFT) & 3]


def run_stream(soc, data, on_pause=None):
    """Execute a compiled stream (bytes) on `soc`; returns the result block (bytes)."""
    cpu = _Cpu(soc, data, on_pause)
    t_start = soc.ticks
    status, ops_done = ST_BAD_STREAM, 0
    if len(data) < SHDR.size:
        head = RHDR.pack(R_MAGIC, VERSION, status, 0, 0, 2, RHDR.size, zlib.crc32(data),
                         0, 0, 0, CNTFRQ, t_start, soc.ticks, 0, 0)
        return head
    magic, version, length, _nops, watchdog, cap = SHDR.unpack_from(data, 0)
    cpu.cap = cap or 1 << 20
    if magic == S_MAGIC and version == VERSION and SHDR.size <= length <= min(len(data), 1 << 20) and length % 4 == 0:
        words = struct.unpack_from(f"<{(length - SHDR.size) // 4}I", data, SHDR.size)
        try:
            status = _run(cpu, words, watchdog or 60 * CNTFRQ)
        except _Stop as stop:
            status = stop.status
        ops_done = cpu.ops_done
    head = RHDR.pack(R_MAGIC, VERSION, status, ops_done, cpu.err_op, 2, RHDR.size + len(cpu.records),
                     zlib.crc32(data[:length]) if status == ST_BAD_STREAM else 0,
                     0, 0, 0, CNTFRQ, t_start, soc.ticks, 0, 0)
    return head + bytes(cpu.records)


def _run(cpu, words, watchdog):
    soc = cpu.soc
    end, o = len(words), 0
    loops = []                                         # [position after LOOP, op index, count left]
    deadline = soc.ticks + watchdog
    acc = 0
    cpu.opi = cpu.ops_done = 0
    while o < end:
        cpu.ops_done = cpu.opi
        d = _decode(words, o, end)
        if d is None:
            return ST_BAD_STREAM
        f, code, args, payload, nxt = d
        a, b, c = args[0], args[1], args[2]
        if soc.ticks > deadline:
            return ST_WATCHDOG
        if code == OP_END:
            return ST_OK
        elif code == OP_W32:
            cpu.wr32(a, cpu.sw(b & M32, f))
        elif code == OP_R32:
            acc = cpu.sw(cpu.rd32(a), f)
            cpu.rec([acc])
        elif code == OP_W8:
            cpu.wr8(a, b)
        elif code == OP_R8:
            acc = cpu.rd8(a)
            cpu.rec([acc])
        elif code == OP_W64:
            cpu.wr64(a, b)
        elif code == OP_R64:
            v = cpu.rd64(a)
            acc = v & M32
            cpu.rec([v & M32, v >> 32])
        elif code == OP_RMW32:
            acc = cpu.sw(cpu.rd32(a), f)
            cpu.wr32(a, cpu.sw((acc & ~b & M32) | (c & M32), f))
        elif code == OP_POLL32:
            v, ok, dt = cpu.poll_wait(lambda: cpu.sw(cpu.rd32(a), f), lambda v: _cmp_ok(f, v, b & M32, c & M32),
                                      args[3], deadline)
            acc = v
            cpu.rec([v, int(ok), dt & M32, dt >> 32])
            if not ok and f & F_FATAL:
                cpu.fail(ST_POLL_TIMEOUT)
        elif code == OP_DELAY:
            soc.advance(min(a, max(0, deadline - soc.ticks) + 1))
            if soc.ticks > deadline:
                return ST_WATCHDOG
        elif code == OP_TS:
            t = soc.ticks
            cpu.rec([t & M32, t >> 32])
        elif code == OP_FILL:
            if not (a | c) & 3:
                for i in range(0, c, 4):
                    cpu.wr32(a + i, (b & 0xFF) * 0x01010101)
            else:
                for i in range(c):
                    cpu.wr8(a + i, b)
        elif code == OP_COPY:
            if not (a | b | c) & 3:
                for i in range(0, c, 4):
                    cpu.wr32(a + i, cpu.rd32(b + i))
            else:
                for i in range(c):
                    cpu.wr8(a + i, cpu.rd8(b + i))
        elif code == OP_RBYTES:
            def get_mem(i, a=a, n=b):
                if (a + i) & 3 or i + 4 > n:
                    return sum(cpu.rd8(a + i + k) << (8 * k) for k in range(4) if i + k < n)
                return cpu.rd32(a + i)
            cpu.record_read(f, b, get_mem, c)
        elif code == OP_WBLOCK:
            for i, w in enumerate(payload):
                cpu.wr32(a + (4 * i if f & F_INC else 0), cpu.sw(w, f))
        elif code == OP_RBLOCK:
            cpu.record_read(f, 4 * b, lambda i: cpu.sw(cpu.rd32(a + (i if f & F_INC else 0)), f), c)
        elif code == OP_SELREAD:
            def get_sel(i):
                cpu.wr32(a, cpu.sw((args[4] + (i // 4) * args[5]) & M32, f))
                return cpu.sw(cpu.rd32(b), f)
            cpu.record_read(f, 4 * c, get_sel, args[3])
        elif code == OP_DC:
            pass
        elif code == OP_PAUSE:
            if cpu.on_pause:
                cpu.on_pause(a)
            cpu.rec([a, 1, 0, 0])
        elif code == OP_MARK:
            cpu.rec([a])
        elif code == OP_SKIP:
            if _cmp_ok(f, acc, a & M32, b & M32):
                for _ in range(c):
                    if nxt >= end:
                        break
                    e = _decode(words, nxt, end)
                    if e is None:
                        return ST_BAD_STREAM
                    nxt = e[4]
                    cpu.opi += 1
        elif code == OP_LOOP:
            if len(loops) == 4 or not a:
                return ST_BAD_OP
            loops.append([nxt, cpu.opi, a])
        elif code == OP_ENDLOOP:
            if not loops:
                return ST_BAD_OP
            loops[-1][2] -= 1
            if loops[-1][2]:
                nxt, cpu.opi = loops[-1][0], loops[-1][1]
            else:
                loops.pop()
        elif code in (OP_BM_REL, OP_BM_ACQ):
            p = cpu.portal(a, b)
            if code == OP_BM_REL:
                if not cpu.bm_release(p, c, args[3]):
                    cpu.fail(ST_POLL_TIMEOUT)
            else:
                got = cpu.bm_acquire(p, c, args[3])
                verb, x = got if got else (0, 0)
                cpu.rec([verb, int(got is not None), x & M32, x >> 32])
                acc = verb
                if got is None and f & F_FATAL:
                    raise _Stop(ST_POLL_TIMEOUT)
        elif code == OP_BM_FILL:
            p = cpu.portal(a, b)
            for i in range(args[5]):
                if soc.ticks > deadline:
                    return ST_WATCHDOG
                if not cpu.bm_release(p, c, args[3] + i * args[4]):
                    cpu.fail(ST_POLL_TIMEOUT)
        elif code == OP_BM_DRAIN:
            p = cpu.portal(a, b)
            n = 0
            while n < args[3] and soc.ticks < deadline:
                got = cpu.bm_acquire(p, c, args[4])
                if got is None or not got[0] & 0x0F:
                    break
                n += 1
            cpu.rec([n])
            acc = n
        else:
            cpu.fail(ST_BAD_OP)
        o = nxt
        cpu.opi += 1
    return ST_OK


class EmuBoard:
    """Stand-in for the probe runner host library's Board: `run(stream, on_pause)` executes the
    stream on an Ls1046a model and returns the decoded header, filling the stream's Refs.
    The SoC persists across runs, as the board does between `go` commands (no SoC reset).
    Either `profile` (a BoardProfile or profile name) or a pre-built `soc` is required."""

    def __init__(self, profile=None, *, soc=None, **options):
        if soc is None:
            self.soc = Ls1046a(profile, **options)
        else:
            self.soc = soc
        self.cntfrq = CNTFRQ

    def lab_frames(self, sends, listen_ms=400, gap_ms=1):
        """Inject frames on the profile's wire ports, `gap_ms` apart (virtual time).
        Nothing reaches an external host here, so the result is empty."""
        for port, frame in sends:
            if port not in self.soc.profile.lab_ports:
                raise ValueError(f"refusing to send on {port!r}")
            self.soc.wire_in(port, frame)
            self.soc.advance(max(1, gap_ms * CNTFRQ // 1000))
        self.soc.advance(listen_ms * CNTFRQ // 1000)
        return {}

    def run(self, stream, on_pause=None):
        data = stream.compile()
        block = run_stream(self.soc, data, on_pause)
        h = stream.decode(block)
        h.update(upload_s=0.0, run_s=h["seconds"], download_s=0.0, stream_bytes=len(data),
                 result_bytes=len(block), pauses=[])
        return h
