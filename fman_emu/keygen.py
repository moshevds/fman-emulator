"""KeyGen (FMan classification key generator), LS1046A DPAA reference manual (RM) section 5.10.

Registers at FMan offset 0xC1000 (RM Table 5-360): FMKG_GCR (EN, DEFNIA), the error and counter
registers, FMKG_FDOR, FMKG_GDV0R/1R, the AWR window 0x100..0x158 and FMKG_AR, through which the window
is copied atomically to or from a scheme entry (SEL 0), a classification-plan group of eight entries
(SEL 1) or a port partition entry (SEL 2) (RM 5.10.3.11).  An access completes at once.

A frame handed to KeyGen (NIA 0x48xxxx: CCEN 0x200, SS 0x100, SCHEME 0x1f; RM Table 5-398) gets:

* a scheme: the NIA's SCHEME when SS is set, otherwise the first scheme of the port's partition
  (FMKG_PE_SP) whose match vector is contained in the qualified LCV, i.e. the Parse Result LCV masked
  by the classification plan entry the Parse Result CPLAN selects through FMKG_PE_CPP (RM 5.10.4.1;
  "contained in" follows RM Examples 5-2/5-3, where a zero match vector selects every frame);
* a key: the known fields of FMKG_SE_EKFC in bit order 0..31, then generic extract commands 0..7
  (RM 5.10.4.2), validated against the Parse Result offsets and L2R/L3R/L4R errors, otherwise the
  default value FMKG_SE_EKDV / GEC[DV] selects; the four bit-mask commands; at most 56 bytes;
* the hash: CRC-64-ECMA-182 (RM 5.10.4.3) as NXP's FMD driver computes it for the hash tables the
  hardware indexes (fman-dkms sdk_fman Pcd/crc64.h: reflected polynomial 0xC96C5795D7870F42, initial
  value all ones, no final XOR), over the key, or over the shorter symmetric key (RM 5.10.4.3.1);
* KDFV = ((hash >> HSHIFT) & HMASK) | OR data, then FQID, PNUM and storage profile (RM 5.10.4.4-7),
  the custom-classifier offset into IC+0x1b when the NIA has CCEN (RM 5.10.4.8), KS at IC+0x1c, the
  hash at IC+0x48 and the key at IC+0x50 (RM Table 5-19), FD status EOF/NSS (RM Figure 5-19), and
  the next NIA: the scheme's, or FMKG_GCR[DEFNIA] when no scheme is selected (RM 5.10.4.9).

Board facts (qe-isa-research docs/fman-v210-hardware-surface.md, probe N8): a 13-byte 5-tuple key
left IC+0x1c = 0x0d480100 (KS, then the HPNIA BMI copied from FMBM_RFPNE); the key bytes are the
fields in EKFC bit order; the hash is 8 bytes at IC+0x48; with FMKG_SE_BMCL = 0 the PORTID byte was
0x00 (bit-mask command 0 selects EKFC bit 0, offset 0, mask 0 - RM, as modelled).  Whether the hash
matches the FMD convention bit for bit is not board-checked yet (conformance probe keygen_result).

RM 5.10.5: out of reset all scheme entries and classification plans are zeros, so an indirect read of
one never written returns zeros (NXP's host-command code reads a scheme before writing it).
ASSUMED where the RM leaves room (each also marked below): a frame that reaches a scheme or plan entry
never written, and any access to an unwritten port partition, is refused rather than given a reset
value (the AWR window figures give other reset values than 5.10.5); masks apply to default values too; an OR
extract of an absent header uses the default value's first byte; a directly selected scheme that is
not initialised (SI = 0) sets NSS like a failed selection; PL ORs PNUM into the NIA; the IPv6 PTYPE is
the fixed header's Next Header; single-IP frames serve the *_N fields from the one IP header
(IPOffset_n = IPOffset_1, FHW-224) when L3R has no last-IP type; an empty key hashes to the initial
value.  Refused: GCR[EN] clear, key size overflow, Min. Encap.,
reserved HT/MCS/SIZE/HSHIFT/PPS values.  CCEN with a directly selected scheme takes
the QLCV from the port's classification plan as selection does (ASSUMED).
"""

GCR, EER, EEER, SEER, GSR, TPC, SERC, FDOR, GDV0R, GDV1R, FEER = (
    0x000, 0x00C, 0x010, 0x01C, 0x024, 0x028, 0x02C, 0x040, 0x044, 0x048, 0x064)
WINDOW, AR = 0x100, 0x1FC
GCR_EN = 1 << 31
AR_GO, AR_RW, AR_ER = 1 << 31, 1 << 30, 1 << 29
SCHEMES, SCHEME_WORDS, CP_GROUPS = 32, 23, 32
# scheme entry words (window index)
MODE, EKFC, EKDV, BMCH, BMCL, FQB, HC, PPC, GEC0, SPC, DV0, DV1, CCBS, MV, OM, VSP = (
    0, 1, 2, 3, 4, 5, 6, 7, 8, 16, 17, 18, 19, 20, 21, 22)
WINDOW_RESET = [0] * SCHEME_WORDS
WINDOW_RESET[BMCL] = 0xFFFFFFFF
for _n in range(8):
    WINDOW_RESET[GEC0 + _n] = 0x00FF0000
# KeyGen NIA bits (RM Table 5-398) and FD status bits (RM Figure 5-19)
NIA_KG, NIA_CCEN, NIA_SS = 0x480000, 0x200, 0x100
ST_EOF, ST_NSS, ST_KSO = 1 << 15, 1 << 14, 1 << 13
KEY_MAX = 56
# Parse Result offsets (RM Table 5-357), as fman_emu.parser
LPID, L2R, L3R, L4R, CPLAN, LCV = 0x00, 0x02, 0x04, 0x06, 0x07, 0x0C
OFFSETS = 0x10
ETH, LLC, VLAN1, VLANN, LASTETYPE, PPPOE, MPLS1, MPLSN, IP1, IPN, GRE, L4, NXTHDR_OFF = (
    0x3, 0x4, 0x5, 0x6, 0x7, 0x8, 0x9, 0xA, 0xB, 0xC, 0xD, 0xE, 0xF)
IPPID_OFF = 0x2
ABSENT = 0xFF

CRC64_ECMA_REFLECTED = 0xC96C5795D7870F42
_CRC_TABLE = []
for _i in range(256):
    _c = _i
    for _ in range(8):
        _c = (_c >> 1) ^ (CRC64_ECMA_REFLECTED if _c & 1 else 0)
    _CRC_TABLE.append(_c)


def crc64(data, crc=(1 << 64) - 1):
    """KeyGen hash as NXP's FMD computes it (crc64_init/crc64_compute): byte-wise, reflected."""
    for byte in data:
        crc = _CRC_TABLE[(crc ^ byte) & 0xFF] ^ (crc >> 8)
    return crc


class KeyGenUnmodelled(Exception):
    """The configuration or frame needs KeyGen behaviour the model does not have."""


def _dv_bytes(value, n):
    """A 32-bit default value as n key bytes: its bytes repeated (RM: {DV[0:31], DV[0:15]} for 6)."""
    raw = value.to_bytes(4, "big")
    return bytes(raw[k % 4] for k in range(n))


class KeyGen:
    """The register block (map it at FMan 0xC1000) and the frame step `process`."""

    def __init__(self):
        self.regs = {}
        self.window = list(WINDOW_RESET)
        self.schemes = {}                  # scheme -> 23 words (written entries only)
        self.plans = {}                    # plan entry 0..255 -> word (written entries only)
        self.partitions = {}               # hardware port -> [SP, CPP] (written words: None until written)

    # ---- registers ----------------------------------------------------------------------
    def read32(self, offset):
        if WINDOW <= offset < WINDOW + 4 * SCHEME_WORDS:
            return self.window[(offset - WINDOW) >> 2]
        if offset in (GSR, FEER):
            return 0                                   # never busy; FEER reads as 0 (RM)
        return self.regs.get(offset, 0)

    def write32(self, offset, value):
        value &= 0xFFFFFFFF
        if WINDOW <= offset < WINDOW + 4 * SCHEME_WORDS:
            self.window[(offset - WINDOW) >> 2] = value
        elif offset in (EER, SEER):                    # write 1 to clear
            self.regs[offset] = self.regs.get(offset, 0) & ~value
        elif offset == FEER:
            self.regs[EER] = self.regs.get(EER, 0) | (value & 0xC0000000)
        elif offset == AR:
            self._access(value)
        elif offset in (GSR, TPC):
            pass                                       # read only
        else:
            self.regs[offset] = value

    def _access(self, value):
        if not value & AR_GO:
            self.regs[AR] = value
            return
        sel, num, wsel, port = (value >> 24) & 3, (value >> 16) & 0x1F, (value >> 8) & 0xFF, value & 0x3F
        read, error = bool(value & AR_RW), False
        if sel == 0:
            if port and not self._scheme_in_partition(port, num):
                error = True
            elif read:                                 # never written: zeros (RM 5.10.5, out of reset)
                self.window = list(self.schemes.get(num, [0] * SCHEME_WORDS))
            else:
                entry = list(self.window)
                if not wsel & 0x80:                    # WSEL[0]: the packet counter
                    entry[SPC] = self.schemes.get(num, [0] * SCHEME_WORDS)[SPC]
                self.schemes[num] = entry
        elif sel == 1:
            # board 2026-12-12: SEL=1 (CPG) does not raise ER on port partition mismatch, and unwritten entries read 0xFFFFFFFF
            if read:
                for k in range(8):
                    self.window[k] = self.plans.get(8 * num + k, 0xFFFFFFFF)
            else:
                for k in range(8):
                    if wsel & (0x80 >> k):
                        self.plans[8 * num + k] = self.window[k]
        elif sel == 2:
            if not 0x02 <= port <= 0x11:
                raise KeyGenUnmodelled(f"port partition access for hardware port {port:#x} (Rx and O/H only)")
            entry = self.partitions.setdefault(port, [None, None])
            if read:
                if None in entry:
                    raise KeyGenUnmodelled(f"read of port {port:#x}'s partition, never written")
                self.window[0:2] = entry
            else:
                for k in range(2):
                    if wsel & (0x80 >> k):
                        entry[k] = self.window[k]
        else:                                    # board 2026-12-12: FMKG_AR[SEL] = 3 is a silent no-op (GO clears, ER = 0)
            pass
        # ASSUMED: FMKG_AR reads back as written with GO clear and ER as found
        self.regs[AR] = (value & ~(AR_GO | AR_ER)) | (AR_ER if error else 0)

    def _partition(self, port, word):
        entry = self.partitions.get(port, [None, None])
        if entry[word] is None:
            raise KeyGenUnmodelled(f"hardware port {port:#x}'s KeyGen partition was never written")
        return entry[word]

    def _scheme_in_partition(self, port, scheme):
        return bool(self._partition(port, 0) & (0x80000000 >> scheme))

    def _group_in_partition(self, port, group):
        """ASSUMED: the groups (x & CPGMASK) | CPGBASE (RM Table 5-389) are the port's."""
        cpp = self._partition(port, 1)
        mask, base = (cpp >> 16) & 0x1F, cpp & 0x1F
        return (group & ~mask & 0x1F) == (base & ~mask & 0x1F) and (group & base & mask) == (base & mask)

    # ---- frame step -----------------------------------------------------------------------
    def process(self, nia, port, ic, frame):
        """Run KeyGen for one frame.  `ic` is a bytearray of the internal context (at least 0x88 bytes),
        updated in place; `frame` the frame bytes.  Returns (next NIA, FQID or None, storage-profile
        select or None (bit 8 VSPE, bits 5..0 relative profile), selected scheme or None)."""
        gcr = self.regs.get(GCR, 0)
        if not gcr & GCR_EN:
            raise KeyGenUnmodelled("frame for KeyGen while FMKG_GCR[EN] is clear (graceful disable not modelled)")
        self.regs[TPC] = (self.regs.get(TPC, 0) + 1) & 0xFFFFFFFF
        pr = bytes(ic[0x20:0x40])
        if nia & NIA_SS:
            number = nia & 0x1F
            if number not in self.schemes:
                raise KeyGenUnmodelled(f"directly selected scheme {number} was never written")
            # CCEN with a direct scheme (FMD's IP-reassembly NIAs, KG | DIRECT | CC_EN | scheme): QLCV is
            # formed from the port's classification plan entry, and the port's scheme partition FMKG_PE_SP
            # is still checked (board 2026-12-12: direct scheme outside partition -> ST_NSS).
            qlcv = self._qlcv(port, pr) if nia & NIA_CCEN else None
            sp = self._partition(port, 0)
            scheme = number if (sp & (0x80000000 >> number)) and (self.schemes[number][MODE] & 0x80000000) else None
        else:
            scheme, qlcv = self._select(port, pr)
        if scheme is None:                            # RM 5.10.4.9 / Table 5-401 NSS; ASSUMED also SI = 0
            _or_status(ic, ST_NSS)
            return gcr & 0xFFFFFF, None, None, None
        s = self.schemes[scheme]
        s[SPC] = (s[SPC] + 1) & 0xFFFFFFFF
        key, hash_key, or_data, status = _Extract(self, s, pr, frame, ic).run()
        if status:
            _or_status(ic, status)
        hc = s[HC]
        digest = crc64(hash_key)                      # ASSUMED for an empty key: the initial value
        shift = (hc >> 24) & 0x3F                # board 2026-12-12: HSHIFT > 40 shifts right by all 6 bits (no error/clamp)
        kdfv = ((digest >> shift) & 0xFFFFFF & hc) | (or_data >> 8)
        fqid = spid = None
        if not hc & 0x80000000:                       # NO_FQID_GEN clear
            fqid = (kdfv | s[FQB]) & 0xFFFFFF
            ic[0x11:0x14] = fqid.to_bytes(3, "big")
        ppc = s[PPC]
        pnum = None
        if not ppc & 0x10000000:                      # NO_PNUM_GEN clear
            pps = (ppc >> 31) << 4 | (ppc >> 12) & 0xF   # board 2026-12-12: PPS > 0x17 shifts kdfv>>pps (yielding 0)
            pnum = ((kdfv >> pps) & 0xFF & (ppc >> 16)) | (ppc & 0xFF) | (or_data & 0xFF)
            ic[0x15] = pnum
        om, vsp = s[OM], s[VSP]
        if not vsp & 0x80000000:                      # NO_KSPEN clear: B0 = {0, 0, RSPID}, VSPE in ICAD bit 39
            ksps = (vsp >> 24) & 0x1F                 # board 2026-12-12: KSPS > 0x17 shifts kdfv>>ksps (yielding 0)
            rspid = ((kdfv >> ksps) & (vsp >> 12) & 0x3F) | (vsp & 0x3F)
            ic[0x10] = rspid
            ic[0x14] = (ic[0x14] & 0xFE) | (om & 1)
            spid = (om & 1) << 8 | rspid
        if om & 0x80000000:                           # KOMV: EBD..NENQ into ICAD A2
            ic[0x14] = (ic[0x14] & 0x01 if om & 0x40000000 else ic[0x14]) | (om & 0xFE)
        if nia & NIA_CCEN:
            ic[0x1B] = self._cco(s, qlcv) << 4
        ic_key = key[:KEY_MAX]
        ic[0x1C] = len(ic_key)
        if ic_key:                                    # IC[KS] = 0: hash and key not written (RM Table 5-19)
            ic[0x48:0x50] = digest.to_bytes(8, "big")
            ic[0x50:0x50 + len(ic_key)] = ic_key
        nxt = s[MODE] & 0xFFFFFF
        if s[MODE] & 0x40000000 and pnum is not None:
            nxt = (nxt & ~0xFF) | pnum                # PL: replaces the NIA's low byte (board 2026-12-12)
        return nxt, fqid, spid, scheme

    def _qlcv(self, port, pr):
        cpid = pr[CPLAN]
        cpp = self._partition(port, 1)
        group = ((cpid >> 3) & (cpp >> 16) & 0x1F) | (cpp & 0x1F)
        entry = group * 8 + (cpid & 7)
        if entry not in self.plans:
            raise KeyGenUnmodelled(f"classification plan entry {entry} was never written")
        return int.from_bytes(pr[LCV:LCV + 4], "big") & self.plans[entry]

    def _select(self, port, pr):
        qlcv = self._qlcv(port, pr)
        sp = self._partition(port, 0)
        for n in range(SCHEMES):
            if not sp & (0x80000000 >> n):
                continue
            if n not in self.schemes:
                raise KeyGenUnmodelled(f"scheme {n} is in port {port:#x}'s partition but was never written")
            s = self.schemes[n]
            if s[MODE] & 0x80000000 and qlcv & s[MV] == s[MV]:
                return n, qlcv
        return None, qlcv

    @staticmethod
    def _cco(s, qlcv):
        """Custom-classifier offset (RM 5.10.4.8, Figure 5-351): the QLCV bits FMKG_SE_CCBS selects, the
        least significant selected bit to CCO[3] (up to four), ORed with FMKG_SE_MODE[CCOBASE]."""
        cco, k = 0, 0
        for bit in range(32):                          # bit = significance (0: LSB)
            if s[CCBS] >> bit & 1:
                if k == 4:
                    break
                cco |= (qlcv >> bit & 1) << k
                k += 1
        return cco | (s[MODE] >> 24) & 0xF


def _or_status(ic, bits):
    word = int.from_bytes(ic[0x0C:0x10], "big") | bits
    ic[0x0C:0x10] = word.to_bytes(4, "big")


class _Extract:
    """Key extraction for one frame and scheme (RM 5.10.4.2)."""

    SYMMETRIC = ((1, 2), (11, 12), (16, 17), (29, 30))

    def __init__(self, kg, s, pr, frame, ic=None):
        self.kg, self.s, self.pr, self.f, self.ic = kg, s, pr, frame, ic
        self.l2r = int.from_bytes(pr[L2R:L2R + 2], "big")
        self.l3r = int.from_bytes(pr[L3R:L3R + 2], "big")
        self.l4r = pr[L4R]
        self.status = 0
        end = pr[OFFSETS + NXTHDR_OFF]                 # ASSUMED: 0xff (no parse) = no parse-end limit
        self.limit = min(len(frame), 256, (end if end != ABSENT else 256) + (kg.regs.get(FDOR, 0) & 0xFF))

    # ---- helpers ----
    def off(self, index):
        return self.pr[OFFSETS + index]

    def dv(self, selector, n):
        source = (self.kg.regs.get(GDV0R, 0), self.kg.regs.get(GDV1R, 0), self.s[DV0], self.s[DV1])[selector]
        return _dv_bytes(source, n)

    def ekdv(self, shift):
        return (self.s[EKDV] >> shift) & 3

    def take(self, at, n):
        # board 2026-12-12: known field past frame end reads zero bytes from internal buffer without ST_EOF
        if at >= len(self.f):
            return bytes(n)
        chunk = self.f[at:at + n]
        return chunk if len(chunk) == n else chunk + bytes(n - len(chunk))

    def l2_ok(self, offset_index, kind_bit=0):
        o = self.off(offset_index)
        return o != ABSENT and not self.l2r & 0x1F and (not kind_bit or self.l2r & kind_bit), o

    def ip(self, last):
        """(version 4/6 or None, offset) of the first or the last IP header, None when absent or in error."""
        if self.l3r & 0x1000:
            raise KeyGenUnmodelled("Min. Encap. header in the Parse Result")
        if last:
            o = self.off(IPN)
            if self.l3r & 0x0C00:
                version, error = (4 if self.l3r & 0x0800 else 6), self.l3r & 0x0008
            else:                                      # board 2026-12-11 (keygen_assumed): single IP does NOT serve *_N
                version, error = None, False
        else:
            o = self.off(IP1)
            version, error = (4 if self.l3r & 0x8000 else 6 if self.l3r & 0x4000 else None), self.l3r & 0x0200
        if o == ABSENT or version is None:
            return None, None, o
        return version, bool(error), o

    def l4(self, types):
        o = self.off(L4)
        t = self.l4r >> 5
        if o == ABSENT or self.l4r & 0x10 or t not in types:
            return None
        return o

    # ---- known fields (RM Table 5-373) ----
    def known(self, bit):
        """Field bytes for EKFC bit `bit` (0 = MSB)."""
        if bit == 0:
            return self.pr[LPID:LPID + 1]
        if bit in (1, 2):
            ok, o = self.l2_ok(ETH)
            return self.take(o + 6 * (bit - 1), 6) if ok else self.dv(self.ekdv(30), 6)
        if bit in (3, 4):
            ok, o = self.l2_ok(VLAN1 if bit == 3 else VLANN, 0x4000)
            return self.take(o, 2) if ok else self.dv(self.ekdv(28), 2)
        if bit == 5:
            ok, o = self.l2_ok(LASTETYPE)
            return self.take(o, 2) if ok else self.dv(self.ekdv(26), 2)
        if bit in (6, 7):
            ok, o = self.l2_ok(PPPOE, 0x0800)
            return self.take(o + (2 if bit == 6 else 6), 2) if ok else self.dv(self.ekdv(24 if bit == 6 else 22), 2)
        if bit in (8, 9, 10):
            ok, o = self.l2_ok(MPLS1 if bit != 10 else MPLSN, 0x1000)
            if ok and bit == 9:
                ok, o = self.off(MPLSN) != ABSENT and self.off(MPLSN) >= o + 4, o + 4
            return self.take(o, 4) if ok else self.dv(self.ekdv(20), 4)
        if 11 <= bit <= 15 or 16 <= bit <= 20:
            last = bit >= 16
            which = bit - (16 if last else 11)       # 0 SRC, 1 DST, 2 PTYPE, 3 TOS/TC, 4 FL
            version, error, o = self.ip(last)
            good = version is not None and not error
            if which in (0, 1):
                if good:
                    return self.take(o + (12 + 4 * which if version == 4 else 8 + 16 * which), 4 if version == 4 else 16)
                return self.dv(self.ekdv(18), 16 if version == 6 else 4)
            if which == 2:
                if good:
                    return self.take(o + (9 if version == 4 else 6), 1)
                return self.dv(self.ekdv(16), 1)
            if which == 3:
                if good:
                    if version == 4:
                        return self.take(o + 1, 1)
                    return (int.from_bytes(self.take(o, 2), "big") & 0xFFF0).to_bytes(2, "big")
                return self.dv(self.ekdv(14), 2 if version == 6 else 1)
            if good and version == 6:
                return (int.from_bytes(self.take(o, 4), "big") & 0xFFFFF).to_bytes(3, "big")
            dv = int.from_bytes(self.dv(self.ekdv(12), 4), "big")
            return ((dv >> 8) & 0xFFFFF).to_bytes(3, "big")          # {4'b0000, DV[4:23]} (board 2026-12-12)
        if bit == 21:
            o = self.off(GRE)
            ok = o != ABSENT and self.l3r & 0x2000 and not self.l3r & 0x0008
            return self.take(o + 2, 2) if ok else self.dv(self.ekdv(26), 2)
        if bit == 22:
            o = self.l4((3,))
            if o is not None and self.l4r & 0x0C:
                return self.take(o + (0 if self.l4r & 0x08 else 4), 4)
            return self.dv(self.ekdv(10), 4)
        if bit == 23:
            o = self.l4((3,))
            if o is not None and self.l4r & 0x04:
                return self.take(o, 1)
            return self.dv(self.ekdv(16), 1)
        if bit == 24:
            o = self.off(IPPID_OFF)
            ok = o != ABSENT and not self.l3r & 0x0208      # board 2026-12-12: IP error substitutes DV
            return self.take(o, 1) if ok else self.dv(self.ekdv(16), 1)
        if bit in (25, 26, 27, 28):                         # board 2026-12-12: reserved EKFC bits 25..28 extract LPID (1B)
            return self.pr[LPID:LPID + 1]
        if bit in (29, 30):
            o = self.l4((1, 2, 4, 5))
            return self.take(o + 2 * (bit - 29), 2) if o is not None else self.dv(self.ekdv(8), 2)
        if bit == 31:
            o = self.l4((1,))
            return self.take(o + 13, 1) if o is not None else self.dv(self.ekdv(6), 1)
        raise KeyGenUnmodelled(f"FMKG_SE_EKFC bit {bit} is reserved")

    # ---- generic extracts (RM Table 5-380) ----
    HT_VALID = {
        0x03: ("l2", 0x8000), 0x04: ("l2", 0x2000), 0x05: ("l2", 0x4000), 0x06: ("l2", 0x4000), 0x07: ("l2", 0),
        0x08: ("l2", 0x0800), 0x09: ("l2", 0x1000), 0x19: ("l2", 0x1000), 0x29: ("l2", 0x1000), 0x0A: ("l2", 0x1000),
        0x0B: ("l3", 0x8000), 0x1B: ("l3", 0x4000), 0x0C: ("l3", 0x0800), 0x1C: ("l3", 0x0400), 0x2C: ("l3", 0x1000),
        0x0D: ("l3", 0x2000), 0x0E: ("l4", 1), 0x1E: ("l4", 2), 0x2E: ("l4", 3), 0x3E: ("l4", 4), 0x4E: ("l4", 5),
        0x6E: ("l4", 3),
    }

    def generic_source(self, ht, eo):
        """(frame offset or None when the header does not exist, or bytes for PR/IC sources)."""
        if ht == 0x40:
            return eo
        if ht in (0x20, 0x30):
            sel = (eo & 0x0F) + 0x10 if ht == 0x30 else (eo & 0x3F)  # board 2026-12-12: HT=0x30 masks EO to 4 bits + 0x10
            if sel <= 0x22:
                return ("pr_ic", sel)                 # board 2026-12-12: PR[0:32] + IC[0x11:0x14] contiguous 35B
            raise KeyGenUnmodelled(f"generic extract HT 0x20 EO {eo:#x} is reserved")
        if ht >> 4 == 7:                             # without validation: the offset must exist
            o = self.off(ht & 0xF)
            return None if o == ABSENT else o + eo
        if ht not in self.HT_VALID:                   # board 2026-12-12: reserved HT treated as absent (substitutes DV)
            return None
        layer, bit = self.HT_VALID[ht]
        o = self.off(ht & 0xF)
        if o == ABSENT:
            return None
        if layer == "l2":
            ok = not self.l2r & 0x1F and (not bit or self.l2r & bit)
            if ok and ht in (0x19, 0x29):
                step = 4 if ht == 0x19 else 8
                ok = self.off(MPLSN) != ABSENT and self.off(MPLSN) - o >= step
                o += step
        elif layer == "l3":
            if bit == 0x1000:
                raise KeyGenUnmodelled("Min. Encap. generic extract")
            first = bit in (0x8000, 0x4000)
            ok = self.l3r & bit and not self.l3r & (0x0200 if first else 0x0008)
        else:
            t = self.l4r >> 5
            ok = t == bit and not self.l4r & 0x10
            if ok and ht == 0x2E:
                ok = bool(self.l4r & 0x04)
            if ok and ht == 0x6E:
                ok = bool(self.l4r & 0x08)
        return o + eo if ok else None

    def generic(self, g):
        dv, size, mask, kind, ht, eo = (g >> 29) & 3, (g >> 24) & 0x1F, (g >> 16) & 0xFF, (g >> 15) & 1, (g >> 8) & 0x7F, g & 0xFF
        n = 1 if kind else (size & 0xF) + 1          # board 2026-12-12: kind=0 uses low 4 bits of SIZE (size=16 -> 1B)
        if ht == 0x10:
            data = self.dv(dv, n)
        else:
            src = self.generic_source(ht, eo)
            if isinstance(src, tuple):
                _, sel = src
                buf = bytes(self.pr) + (bytes(self.ic[0x11:0x14]) if self.ic is not None else b"")
                if sel + n > len(buf):
                    raise KeyGenUnmodelled(f"generic extract of PR/IC[AD] bytes {sel:#x}+{n} beyond {len(buf)}")
                data = buf[sel:sel + n]
            elif src is None:
                data = self.dv(dv, n)                 # ASSUMED for an OR extract: the default value's first byte
            elif src + n > self.limit:
                self.status |= ST_EOF                  # RM Table 5-401: out-of-frame extract takes the default
                data = self.dv(dv, n)
            else:
                data = self.f[src:src + n]
        data = data[:-1] + bytes([data[-1] & mask])  # MASK: the last extracted byte
        if kind:
            value = data[0] << 24
            value = ((value >> size) | (value << (32 - size))) & 0xFFFFFFFF if size else value
            return None, value
        return data, 0

    # ---- bit-mask commands (RM 5.10.3.12.4-6) ----
    def masks(self):
        h, low, fqb = self.s[BMCH], self.s[BMCL], self.s[FQB]
        mcs = ((h >> 26) & 0x3F, (h >> 20) & 0x3F, (h >> 10) & 0x3F, (h >> 4) & 0x3F)
        mo = ((h >> 16) & 0xF, h & 0xF, (fqb >> 28) & 0xF, (fqb >> 24) & 0xF)
        bm = ((low >> 24) & 0xFF, (low >> 16) & 0xFF, (low >> 8) & 0xFF, low & 0xFF)
        return list(zip(mcs, mo, bm))

    def run(self):
        ekfc = self.s[EKFC]
        fields = []                                    # (command id: 0..31 EKFC, 0x20+n GEC n; bytes)
        for bit in range(32):
            if ekfc & (0x80000000 >> bit):
                fields.append([bit, bytearray(self.known(bit))])
        or_data = 0
        for n in range(8):
            g = self.s[GEC0 + n]
            if g & 0x80000000:
                data, value = self.generic(g)
                if data is None:
                    or_data |= value
                else:
                    fields.append([0x20 + n, bytearray(data)])
        for mcs, mo, bm in self.masks():
            if bm == 0xFF:
                continue                              # board 2026-12-12: mcs > 0x27 matches no command (ignored)
            for command, data in fields:
                if command == mcs and mo < len(data):
                    data[mo] &= bm
        key = b"".join(bytes(d) for _, d in fields)
        if len(key) > KEY_MAX:
            # board 2026-12-12: KSO sets ST_KSO (0x2000), hashes full key for CRC-64, truncates IC key to 56B
            self.status |= ST_KSO
        hash_key = key
        if self.s[HC] & 0x40000000:                    # SYM (RM 5.10.4.3.1)
            present = {c: d for c, d in fields if c < 0x20}
            parts, skip = [], set()
            for a, b in self.SYMMETRIC:
                if a in present and b in present:      # board 2026-12-12: single-sided pair is left untouched
                    if len(present[a]) != len(present[b]):
                        raise KeyGenUnmodelled(f"symmetric hash over fields of different sizes (EKFC {a}, {b})")
                    skip.add(b)
            for c, d in fields:                        # ASSUMED: the XOR stands where the first field stood
                if c in skip:
                    continue
                pair = next((b for a, b in self.SYMMETRIC if a == c), None)
                parts.append(bytes(x ^ y for x, y in zip(d, present[pair])) if pair in present else bytes(d))
            hash_key = b"".join(parts)
        return key, hash_key, or_data, self.status
