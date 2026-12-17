"""Op-stream builder, decoder, and check helpers for the conformance suite (stream format v2).

A probe is written in Python against a `Stream`: every call appends one op and returns a `Ref`,
whose value is filled in once a runner (`fman_emu.probe_runner.EmuBoard` here) executes the
stream and the result block has been decoded.  Real-hardware UART/JTAG board transport is kept
separately out of scope of the standalone emulator release.
"""
import struct
import zlib

VERSION, S_MAGIC, R_MAGIC = 2, 0x32534E52, 0x32524E52

(OP_END, OP_W32, OP_R32, OP_W8, OP_R8, OP_W64, OP_R64, OP_RMW32, OP_POLL32, OP_DELAY, OP_TS, OP_FILL,
 OP_COPY, OP_RBYTES, OP_WBLOCK, OP_RBLOCK, OP_SELREAD, OP_DC, OP_PAUSE, OP_MARK, OP_SKIP, OP_LOOP,
 OP_ENDLOOP, OP_BM_REL, OP_BM_ACQ, OP_BM_FILL, OP_BM_DRAIN) = range(27)
F_BE, F_FATAL, F_INC, F_WIDE, F_CRC = 1 << 8, 1 << 9, 1 << 10, 1 << 11, 1 << 14
MAX_ARGS, MAX_DATA = 6, (1 << 13) - 1
CMP = {"eq": 0, "ne": 1, "ge": 2, "lt": 3}
STATUS = ["OK", "BAD_STREAM", "POLL_TIMEOUT", "WATCHDOG", "EXCEPTION", "RESULT_FULL", "BAD_OP", "RX_FAIL",
          "PAUSE_TIMEOUT", "BAD_ARGS", "CHECK_FAIL"]
RHDR = struct.Struct("<8I8Q")
RHDR_FIELDS = ("magic", "version", "status", "ops_done", "err_op", "current_el", "len", "stream_crc",
               "esr", "far", "elr", "cntfrq", "t_start", "t_end", "spsr", "uart")


class Ref:
    """One recorded op.  `value` is the (last) decoded value, `values` all of them (loops)."""

    def __init__(self, kind):
        self.kind, self.values = kind, []

    @property
    def value(self):
        return self.values[-1] if self.values else None

    def __repr__(self):
        return f"Ref({self.kind}, {self.value!r})"


class Stream:
    """Builds an op stream.  Times are in seconds and converted with the board's CNTFRQ."""

    def __init__(self, cntfrq=25_000_000, watchdog_s=60.0, result_cap=1 << 20):
        self.cntfrq, self.watchdog_s, self.result_cap = cntfrq, watchdog_s, result_cap
        self.ops, self.refs, self.loops = [], {}, []

    # -- plumbing
    def _ticks(self, s):
        return max(1, int(s * self.cntfrq))

    def _op(self, code, flags=0, args=(), data=(), ref=None):
        args = [x & (2**64 - 1) for x in args]
        if len(args) > MAX_ARGS or len(data) > MAX_DATA:
            raise ValueError("too many arguments or data words for one op")
        self.ops.append((code | flags, args, list(data)))
        if ref:
            self.refs[len(self.ops) - 1] = ref
        return ref

    @staticmethod
    def _be(be):
        return F_BE if be else 0

    # -- register and memory access
    def w32(self, addr, value, be=False):
        self._op(OP_W32, self._be(be), (addr, value & 0xFFFFFFFF))

    def r32(self, addr, be=False):
        return self._op(OP_R32, self._be(be), (addr,), ref=Ref("u32"))

    def w8(self, addr, value):
        self._op(OP_W8, 0, (addr, value & 0xFF))

    def r8(self, addr):
        return self._op(OP_R8, 0, (addr,), ref=Ref("u32"))

    def w64(self, addr, value):
        self._op(OP_W64, 0, (addr, value))

    def r64(self, addr):
        return self._op(OP_R64, 0, (addr,), ref=Ref("u64"))

    def rmw32(self, addr, clear=0, set_=0, be=False):
        self._op(OP_RMW32, self._be(be), (addr, clear & 0xFFFFFFFF, set_ & 0xFFFFFFFF))

    def poll32(self, addr, mask, value, timeout_s=1.0, cmp="eq", be=False, fatal=False):
        """Wait until (reg & mask) <cmp> value.  Records {value, ok, ticks, s}."""
        flags = self._be(be) | (F_FATAL if fatal else 0) | CMP[cmp] << 12
        return self._op(OP_POLL32, flags, (addr, mask & 0xFFFFFFFF, value & 0xFFFFFFFF, self._ticks(timeout_s)),
                        ref=Ref("poll"))

    def delay(self, s):
        self._op(OP_DELAY, 0, (self._ticks(s),))

    def ts(self):
        return self._op(OP_TS, ref=Ref("u64"))

    def fill(self, addr, byte, n):
        self._op(OP_FILL, 0, (addr, byte & 0xFF, n))

    def copy(self, dst, src, n):
        self._op(OP_COPY, 0, (dst, src, n))

    @staticmethod
    def _crcf(crc, expect):
        return (F_CRC if crc or expect is not None else 0) | (F_FATAL if expect is not None else 0)

    def rbytes(self, addr, n, crc=False, expect=None):
        """n bytes of memory (word reads when aligned).  crc=True records only {crc, n};
        expect=<crc32> also ends the run with CHECK_FAIL when the CRC differs."""
        return self._op(OP_RBYTES, self._crcf(crc, expect), (addr, n, expect or 0),
                        ref=Ref("crc" if crc or expect is not None else ("bytes", n)))

    def wblock(self, addr, words, inc=True, be=False):
        """Write words to addr (inc: addr, addr+4, ...; else all to addr).  Split into ops as needed."""
        words = [w & 0xFFFFFFFF for w in words]
        for i in range(0, len(words), MAX_DATA):
            self._op(OP_WBLOCK, self._be(be) | (F_INC if inc else 0), (addr + (4 * i if inc else 0),),
                     words[i:i + MAX_DATA])

    def rblock(self, addr, count, inc=True, be=False, crc=False, expect=None):
        """count words from addr (inc) or count reads of addr.  crc/expect as rbytes."""
        flags = self._be(be) | (F_INC if inc else 0) | self._crcf(crc, expect)
        return self._op(OP_RBLOCK, flags, (addr, count, expect or 0),
                        ref=Ref("crc" if crc or expect is not None else "words"))

    def selread(self, sel, data, count, start=0, step=4, be=False, crc=False, expect=None):
        """For i < count: write start + i*step to `sel`, then read `data`.  crc/expect as rbytes."""
        flags = self._be(be) | self._crcf(crc, expect)
        return self._op(OP_SELREAD, flags, (sel, data, count, expect or 0, start, step),
                        ref=Ref("crc" if crc or expect is not None else "words"))

    def require(self, addr, mask, value, cmp="eq", be=False, timeout_s=0.001):
        """Guard: end the run (POLL_TIMEOUT at this op) unless (reg & mask) <cmp> value soon."""
        return self.poll32(addr, mask, value, timeout_s=timeout_s, cmp=cmp, be=be, fatal=True)

    @staticmethod
    def crc_words(words):
        """The CRC a crc=True read of these 32-bit values records (value order, little-endian bytes)."""
        return zlib.crc32(struct.pack(f"<{len(words)}I", *words))

    def dc(self, addr, n, kind="civac"):
        self._op(OP_DC, 0, (addr, n, {"clean": 0, "civac": 1, "ivac": 2}[kind]))

    # -- control
    def pause(self, ident, timeout_s=120.0):
        """The runner prints `RUNNER PAUSE <id>` and waits for a newline from the host.  Records {id, ok, s}."""
        return self._op(OP_PAUSE, 0, (ident, self._ticks(timeout_s)), ref=Ref("pause"))

    def mark(self, ident):
        return self._op(OP_MARK, 0, (ident,), ref=Ref("u32"))

    def skip_if(self, mask, value, count, cmp="eq"):
        """Skip the next `count` ops if (last read value & mask) <cmp> value.  Never across a loop end."""
        self._op(OP_SKIP, CMP[cmp] << 12, (mask & 0xFFFFFFFF, value & 0xFFFFFFFF, count))

    def loop(self, count):
        stream = self

        class _Loop:
            def __enter__(self):
                stream._op(OP_LOOP, 0, (count,))
                stream.loops.append(len(stream.ops) - 1)
                return self

            def __exit__(self, *exc):
                stream.loops.pop()
                stream._op(OP_ENDLOOP)
        if count < 1:
            raise ValueError("loop count must be >= 1")
        return _Loop()

    # -- BMan software portal (the runner tracks the RCR index / valid bits per portal and run)
    def bm_release(self, ce, ci, bpid, addr):
        self._op(OP_BM_REL, 0, (ce, ci, bpid, addr))

    def bm_fill(self, ce, ci, bpid, first, stride, count):
        """count releases: first, first + stride, ...  (RCR flow-controlled; POLL_TIMEOUT if BMan stalls)."""
        self._op(OP_BM_FILL, 0, (ce, ci, bpid, first, stride, count))

    def bm_drain(self, ce, ci, bpid, max_count=1 << 20, timeout_s=0.01):
        """Acquire until the pool is empty (or max_count); records how many were acquired."""
        return self._op(OP_BM_DRAIN, 0, (ce, ci, bpid, max_count, self._ticks(timeout_s)), ref=Ref("u32"))

    def bm_acquire(self, ce, ci, bpid, timeout_s=0.1, fatal=False):
        """Records {verb, ok, addr}; addr is None unless the verb reports a buffer."""
        return self._op(OP_BM_ACQ, F_FATAL if fatal else 0, (ce, ci, bpid, self._ticks(timeout_s)),
                        ref=Ref("bmacq"))

    # -- encode / decode
    def listing(self):
        """Readable op list (for --list): index, op, arguments, data word count."""
        names = {v: k for k, v in globals().items() if k.startswith("OP_")}
        out = []
        for i, (op, args, data) in enumerate(self.ops):
            flags = [n for n, f in (("be", F_BE), ("fatal", F_FATAL), ("inc", F_INC), ("crc", F_CRC)) if op & f]
            if op & 0xFF in (OP_POLL32, OP_SKIP) and op >> 12 & 3:
                flags.append(["eq", "ne", "ge", "lt"][op >> 12 & 3])
            out.append(f"{i:5d} {names.get(op & 0xFF, op & 0xFF)[3:]:<8} " + " ".join(f"{x:#x}" for x in args) +
                       (f" +{len(data)} words" if data else "") + (f" [{','.join(flags)}]" if flags else ""))
        data = self.compile()
        out.append(f"-- {len(self.ops)} ops, {len(data)} bytes ({len(data) * 4 / 3 / 10000:.1f} s over the UART)")
        return "\n".join(out)

    def compile(self):
        body = []
        for op, args, data in self.ops + [(OP_END, [], [])]:
            wide = any(x >> 32 for x in args)
            word = op | (F_WIDE if wide else 0) | len(args) << 16 | len(data) << 19
            body.append(word)
            for x in args:
                body += [x & 0xFFFFFFFF, x >> 32] if wide else [x]
            body += data
        raw = struct.pack(f"<{len(body)}I", *body)
        head = struct.pack("<4I2Q", S_MAGIC, VERSION, 32 + len(raw), len(self.ops) + 1,
                           self._ticks(self.watchdog_s), self.result_cap)
        return head + raw

    def decode(self, block):
        h = dict(zip(RHDR_FIELDS, RHDR.unpack_from(block, 0)))
        if h["magic"] != R_MAGIC:
            raise ValueError(f"bad result magic 0x{h['magic']:08x}")
        h["status_name"] = STATUS[h["status"]] if h["status"] < len(STATUS) else str(h["status"])
        for ref in self.refs.values():
            ref.values = []
        pos, end = RHDR.size, min(h["len"], len(block))
        while pos + 4 <= end:
            word = struct.unpack_from("<I", block, pos)[0]
            index, n = word & 0xFFFFF, word >> 20
            pos += 4
            if n == 0xFFF:
                n = struct.unpack_from("<I", block, pos)[0]
                pos += 4
            payload = block[pos:pos + 4 * n]
            pos += 4 * n
            ref = self.refs.get(index)
            if ref is None:
                continue
            kind = ref.kind[0] if isinstance(ref.kind, tuple) else ref.kind
            if kind == "u32":
                v = struct.unpack("<I", payload)[0]
            elif kind == "u64":
                v = struct.unpack("<Q", payload)[0]
            elif kind == "poll":
                val, ok, dt = struct.unpack("<IIQ", payload)
                v = {"value": val, "ok": bool(ok), "ticks": dt, "s": dt / h["cntfrq"]}
            elif kind == "pause":
                ident, ok, dt = struct.unpack("<IIQ", payload)
                v = {"id": ident, "ok": bool(ok), "s": dt / h["cntfrq"]}
            elif kind == "bmacq":
                verb, ok, addr = struct.unpack("<IIQ", payload)
                v = {"verb": verb, "ok": bool(ok), "addr": addr if ok and verb & 0x0F else None}
            elif kind == "crc":
                crc, nbytes = struct.unpack("<II", payload)
                v = {"crc": crc, "n": nbytes}
            elif kind == "words":
                v = list(struct.unpack(f"<{n}I", payload))
            else:
                v = payload[:ref.kind[1]]
            ref.values.append(v)
        h["seconds"] = (h["t_end"] - h["t_start"]) / h["cntfrq"] if h["cntfrq"] else None
        return h


# ---- checks --------------------------------------------------------------------------------
RESULTS = []


def check(name, ok, detail=""):
    """Record and print one check."""
    RESULTS.append((name, bool(ok)))
    print(f"{'ok  ' if ok else 'FAIL'} {name}" + (f": {detail}" if detail else ""), flush=True)
    return ok


def summary():
    failed = [n for n, ok in RESULTS if not ok]
    print(f"{len(RESULTS) - len(failed)} of {len(RESULTS)} checks passed" +
          (": FAILED " + "; ".join(failed) if failed else ""), flush=True)
    return not failed


def expect_ok(h, what=""):
    """Check that a run ended OK; on failure print where and why."""
    detail = f"{h['status_name']} after op {h['ops_done']}"
    if h["status_name"] == "EXCEPTION":
        detail += f" esr 0x{h['esr']:x} far 0x{h['far']:x} elr 0x{h['elr']:x}"
    elif h["status_name"] != "OK":
        detail += f" (err_op {h['err_op']})"
    return check(f"{what} run status".strip(), h["status_name"] == "OK", detail)


class DryBoard:
    """Stands in for a runner Board in listing mode: prints each stream, returns status OK."""

    cntfrq = 25_000_000

    def run(self, stream, on_pause=None):
        print(stream.listing())
        return {"status_name": "OK", "status": 0, "ops_done": len(stream.ops), "err_op": 0, "seconds": 0,
                "cntfrq": self.cntfrq, "dry": True}
