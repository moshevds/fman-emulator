"""FMan Policer (LS1046A DPAA RM 5.11): the register block at FMan 0xC0000 and the frame step.

Registers (RM Table 5-405): FMPL_GCR (EN, STEN, DAR, DEFNIA; reset 0x0050_0002), GSR (never busy:
reads 0), EVR/EEVR (write 1 to clear), IER/EIER, IFR (sets EVR bits), the global counters RPC, YPC,
RRPC, RYPC, TPC, FLMC (R/W), FMPL_PAR and the sixteen FMPL_PE* access words, SERC (no ECC errors:
reads 0), UPCR (CAP write 1 to clear), the debug trap registers (stored), FMPL_DPMR and FMPL_PMRn.

Profile RAM: 256 entries of 16 words, word n at entry offset 4n in FMPL_PE* order (MODE, GNIA, YNIA,
RNIA, CIR, CBS, PIR_EIR, PBS_EBS, LTS, CTS, PTS_ETS, GPC, YPC, RPC, RYPC, RRPC).  FMPL_PAR with GO: RW
reads the entry into the PE words; otherwise the PE words whose PWSEL bit is set (bit 0 = MODE) are
written to the entry, or with PSI to every entry.  Accesses complete at once: GO reads back clear and
FMPL_EVR[AAC] (or [PSIC] for PSI) is set.

Frame step (`process`, NIA 0x4Cxxxx: RM Figure 5-28, 5.11.5): NIA bit 0x8000 (PMO) selects the
profile NIA[16:23] absolutely; without it the port's FMPL_PMRn (if V) or FMPL_DPMR maps it: BRN keeps
that many low PNUM bits and takes the rest from PBNUM (RM Table 5-438, as its encoding table reads).
MODE[PI] = 0: colour-aware pass-through, next action FMPL_GCR[DEFNIA], FD status IPP, FMPL_EEVR[IEE],
first capture in FMPL_UPCR.  Otherwise pass-through (colour-aware, override per OVCLR; colour-blind
DEFCLR), RFC-2698 or RFC-4115 metering as RM 5.11.5.3.5 / 5.11.5.3.8 state it, in BYTE (MODE[FLS],
[RBFLS], [FCS] over the Parse Result offsets) or PACKET units.  The final colour goes to FD status
FCL; the next action is GNIA, YNIA or RNIA when its V bit is set, else DEFNIA (override: GNIA).
Profile and (with FMPL_GCR[STEN]) global counters as RM 5.11.4.8-13 and 5.11.4.33.12-16.

Board facts (conformance policer_result, 2026-11-22): after a SoC reset FMPL_EVR reads 0 (PSIC clear) and
FMPL_PAR 0x2000_FFFF (an FMan reset does not reset PAR); FMPL_PMRn exist for PortIDs 0x02..0x0d, 0x10 and
0x11 only (writable 0x800f_0fff; FMPL_DPMR 0x000f_0fff; the mapping uses PBNUM's low 8 bits: ASSUMED);
FMPL_UPCR captures CAP | PoID | PMO | PNUM (0x80108005), writing CAP clears only CAP (0x00108005 after it),
an FMan reset clears it; RFC-4115 passes a packet when B <= TS; colour-blind pass-through
counts recoloured packets (RRPC/RYPC) as metering does.

ASSUMED where the RM leaves room (each also marked below):
* Reserved register bits read 0.
* Timestamp: the policer's TIMESTAMP is FMFP_TSP, read as a fixed-point number with 16 + FPP fraction
  bits (FPP signed: 0b10000 = -16).  Token bucket status: CBS.bit_length() integer bits (the RM's
  example says 10 for 1024; with 10, a full one-packet bucket could not pass a packet), the rest
  fraction; refill = TDIFF * rate, truncated, capped at the full bucket.  No auto refresh (the probes
  set FMPL_GCR[DAR]).
* RFC-2698 compares with ">" as the RM writes it (RFC-4115: "<=", board).
* An override pre-colour kept by OVCLR = 0b11 in an RFC mode takes B from the buckets as a GREEN
  packet would (RFC-2698: both, RFC-4115: C), not below zero.
* Frame length: L2 = Parse Result EthOffset, L3 = IPOffset_1, L4 = L4Offset; an offset is invalid if it
  is 0xFF or greater than the FD length; the frame starts at internal offset 0.
* FMPL_FLMC counts only with FMPL_GCR[STEN], like the other global counters.
* GSR's last-profile fields are only for traced profiles: they stay 0.

Refused (PolicerUnmodelled): FMPL_GCR[EN] clear, a debug trace (FMPL_DTRCR != 0), reserved NIA bits,
ALG 0b11, reserved FLS or BRN values.
"""

GCR, GSR, EVR, IER, IFR, EEVR, EIER = 0x000, 0x004, 0x008, 0x00C, 0x010, 0x014, 0x018
RPC, YPC, RRPC, RYPC, TPC, FLMC = 0x020, 0x024, 0x028, 0x02C, 0x030, 0x034
PAR, PE, SERC, UPCR, DTRCR, DPMR = 0x08C, 0x090, 0x100, 0x104, 0x10C, 0x200
DEBUG_REGS = (0x110, 0x16C)
GCR_EN, GCR_STEN, GCR_DAR, GCR_MASK = 1 << 31, 1 << 30, 1 << 29, 0xE0FFFFFF
EV_PSIC, EV_AAC = 1 << 31, 1 << 30
EE_DECC, EE_IEE = 1 << 31, 1 << 30
PAR_GO, PAR_RW, PAR_PSI, PAR_MASK = 1 << 31, 1 << 30, 1 << 29, 0xE0FFFFFF
UPCR_CAP = 1 << 31
PMR_V, DPMR_MASK = 1 << 31, 0x000F0FFF        # board: DPMR writable 0x000f0fff, PMRn 0x800f0fff (2026-11-22)
PMR_PORTS = frozenset(range(0x02, 0x0E)) | {0x10, 0x11}   # board: the LS1046A's O/H 2..7 and Rx 8..0xd, 0x10, 0x11
PROFILES, WORDS = 256, 16
# profile entry words (RM 5.11.4.33)
MODE, GNIA, YNIA, RNIA, CIR, CBS, PIR, PBS, LTS, CTS, PTS, GPC, YPC_E, RPC_E, RYPC_E, RRPC_E = range(16)
MODE_PI = 1 << 31
GREEN, YELLOW, RED, OVERRIDE = 0, 1, 2, 3
ALG_PASS, ALG_2698, ALG_4115 = 0, 1, 2
# FD status (RM Figure 5-19): FCL bits 20-21, IPP bit 22, FLM bit 23; bit 4: the frame includes its FCS
ST_FCL_SHIFT, ST_IPP, ST_FLM, ST_FCS = 10, 1 << 9, 1 << 8, 1 << 27
NIA_PMO, NIA_RESERVED = 0x8000, 0x7F00
# Parse Result offsets (RM Table 5-357)
PR_ETH, PR_IP1, PR_L4 = 0x13, 0x1B, 0x1E
ABSENT = 0xFF
FLS_L2, FLS_L3, FLS_L4, FLS_FULL = 0x3, 0xB, 0xE, 0xF


class PolicerUnmodelled(Exception):
    """The configuration needs Policer behaviour the model does not have."""


class Policer:
    """The register block (map it at FMan 0xC0000) and the frame step `process`."""

    def __init__(self):
        self.regs = {GCR: 0x00500002, EVR: 0, PAR: 0x2000FFFF}   # board (SoC reset): EVR 0, PAR 0x2000ffff
        self.pe = [0] * WORDS
        self.pram = [[0] * WORDS for _ in range(PROFILES)]
        self.pmr = {}

    # ---- registers ----------------------------------------------------------------------
    def read32(self, offset):
        if PE <= offset < PE + 4 * WORDS:
            return self.pe[(offset - PE) >> 2]
        if DPMR < offset < DPMR + 0x100:
            return self.pmr.get((offset - DPMR) >> 2, 0)
        if offset in (GSR, IFR, SERC):
            return 0
        return self.regs.get(offset, 0)

    def write32(self, offset, value):
        value &= 0xFFFFFFFF
        if PE <= offset < PE + 4 * WORDS:
            self.pe[(offset - PE) >> 2] = value
        elif DPMR < offset < DPMR + 0x100:
            port = (offset - DPMR) >> 2
            if port in PMR_PORTS:
                self.pmr[port] = value & (PMR_V | DPMR_MASK)
        elif offset == DPMR:
            self.regs[DPMR] = value & DPMR_MASK
        elif offset == GCR:
            self.regs[GCR] = value & GCR_MASK
        elif offset in (EVR, EEVR):
            self.regs[offset] = self.regs.get(offset, 0) & ~value
        elif offset == IFR:
            self.regs[EVR] = self.regs.get(EVR, 0) | value & (EV_PSIC | EV_AAC)
        elif offset in (IER, EIER):
            self.regs[offset] = value & 0xC0000000
        elif offset == UPCR:                             # board: CAP clears, the captured fields stay
            if value & UPCR_CAP:
                self.regs[UPCR] = self.regs.get(UPCR, 0) & ~UPCR_CAP
        elif offset == PAR:
            self._access(value)
        elif offset in (RPC, YPC, RRPC, RYPC, TPC, FLMC, DTRCR) or DEBUG_REGS[0] <= offset <= DEBUG_REGS[1]:
            self.regs[offset] = value
        # GSR, SERC and reserved offsets: writes ignored

    def _access(self, value):
        value &= PAR_MASK
        if value & PAR_GO:
            entry = self.pram[value >> 16 & 0xFF]
            select = value & 0xFFFF
            if value & PAR_PSI:
                if value & PAR_RW:                       # board 2026-12-12: leaves PRAM intact, loads profile 0 into PE, sets EV_PSIC
                    self.pe = list(self.pram[0])
                else:
                    for e in self.pram:
                        self._write_words(e, select)
                self.regs[EVR] = self.regs.get(EVR, 0) | EV_PSIC
            else:
                if value & PAR_RW:
                    self.pe = list(entry)
                else:
                    self._write_words(entry, select)
                self.regs[EVR] = self.regs.get(EVR, 0) | EV_AAC
        self.regs[PAR] = value & ~PAR_GO

    def _write_words(self, entry, select):
        for n in range(WORDS):
            if select & (0x8000 >> n):
                entry[n] = self.pe[n]

    def profile(self, n):
        """Profile entry `n` as 16 words (a copy), for tests."""
        return list(self.pram[n])

    # ---- frame step ----------------------------------------------------------------------
    def select(self, nia, port):
        """The absolute profile number for policer NIA `nia` from PortID `port` (RM 5.11.4.31-32)."""
        pnum = nia & 0xFF
        if nia & NIA_PMO:
            return pnum
        pmr = self.pmr.get(port, 0) if port in PMR_PORTS else 0
        mapping = pmr if pmr & PMR_V else self.regs.get(DPMR, 0)
        brn, base = mapping >> 16 & 0xF, mapping & 0xFF
        keep = (1 << min(brn, 8)) - 1            # board 2026-12-12: BRN > 8 keeps all 8 bits of pnum; PBNUM uses low 8 bits
        return base & ~keep | pnum & keep

    def process(self, nia, port, ic, timestamp, pre_colour=None):
        """Police the frame whose internal context (from offset 0, at least 0x40 bytes) is `ic` (a
        bytearray, updated in place: FD status FCL, IPP, FLM).  Returns (next NIA, profile, colour).
        `pre_colour` (0..3) is the hardware task pre-colour (initialized from FMBM_RFCA[COLOR]; board
        2026-12-12: Policer reads this rather than IC+0x0c, and only rewrites IC+0x0c FCL when
        colour != pre_colour, or on IPP/FLM)."""
        gcr = self.regs.get(GCR, 0)
        if not gcr & GCR_EN:
            raise PolicerUnmodelled("policer NIA while FMPL_GCR[EN] is clear (the frame would wait; not modelled)")
        if self.regs.get(DTRCR, 0):
            raise PolicerUnmodelled("policer debug trace (FMPL_DTRCR != 0) is not modelled")
        p = self.select(nia, port)                       # board 2026-12-12: reserved NIA bits (0x7F00) are ignored
        e = self.pram[p]
        status = int.from_bytes(ic[0x0C:0x10], "big")
        pre = (status >> ST_FCL_SHIFT & 3) if pre_colour is None else (pre_colour & 3)
        mode = e[MODE]
        recolour = None                                  # "yellow" / "red" for RYPC / RRPC
        flm = False
        if not mode & MODE_PI:                           # not initialised (RM 5.11.4.33.1 PI)
            status |= ST_IPP
            self.regs[EEVR] = self.regs.get(EEVR, 0) | EE_IEE
            if not self.regs.get(UPCR, 0) & UPCR_CAP:
                self.regs[UPCR] = UPCR_CAP | (port & 0x3F) << 16 | (nia & NIA_PMO) | p
            colour, nxt = pre, gcr & 0xFFFFFF
        else:
            blind, alg = mode >> 30 & 1, mode >> 28 & 3
            defclr, ovclr = mode >> 26 & 3, mode >> 24 & 3
            if alg in (ALG_PASS, 3):                     # board 2026-12-12: MODE[ALG] == 3 acts as pass-through
                colour = defclr if blind else (ovclr if pre == OVERRIDE and ovclr != OVERRIDE else pre)
                pc = GREEN if blind else (ovclr if pre == OVERRIDE else pre)
                if colour in (YELLOW, RED) and colour != pc:     # board: blind pass-through counts RRPC/RYPC
                    recolour = "yellow" if colour == YELLOW else "red"
            else:
                colour, recolour, flm = self._meter(e, mode, alg, blind, pre, ovclr, ic, status, timestamp)
            nxt = self._next(e, colour, gcr)
        if colour != pre or not mode & MODE_PI or flm:
            status = status & ~(3 << ST_FCL_SHIFT) | colour << ST_FCL_SHIFT
            if flm:
                status |= ST_FLM
            ic[0x0C:0x10] = status.to_bytes(4, "big")
        counter = {GREEN: GPC, OVERRIDE: GPC, YELLOW: YPC_E, RED: RPC_E}[colour]
        e[counter] = (e[counter] + 1) & 0xFFFFFFFF
        if recolour == "yellow":
            e[RYPC_E] = (e[RYPC_E] + 1) & 0xFFFFFFFF
        elif recolour == "red":
            e[RRPC_E] = (e[RRPC_E] + 1) & 0xFFFFFFFF
        if gcr & GCR_STEN:
            bump = [TPC] + ([RPC] if colour == RED else [YPC] if colour == YELLOW else [])
            bump += [RYPC] if recolour == "yellow" else [RRPC] if recolour == "red" else []
            bump += [FLMC] if flm else []                # board 2026-12-12: FLMC counts with STEN only
            for reg in bump:
                self.regs[reg] = (self.regs.get(reg, 0) + 1) & 0xFFFFFFFF
        return nxt, p, colour

    def _next(self, e, colour, gcr):
        word = e[{GREEN: GNIA, OVERRIDE: GNIA, YELLOW: YNIA, RED: RNIA}[colour]]
        return word & 0xFFFFFF if word & 0x80000000 else gcr & 0xFFFFFF

    def _meter(self, e, mode, alg, blind, pre, ovclr, ic, status, timestamp):
        """RFC-2698 / RFC-4115 on profile entry `e`; returns (colour, recolour, frame length mismatch)."""
        flm = False
        if mode >> 23 & 1:                               # PACKET mode: one token per packet
            size = 1
        else:
            size, flm = self._length(mode, ic, status)
        # timestamp: ASSUMED FMFP_TSP with 16 + FPP fraction bits; rates 16.16 tokens per timestamp unit
        fpp = mode >> 16 & 0x1F
        fraction = 16 + (fpp - 32 if fpp & 0x10 else fpp)
        tdiff = (timestamp - e[LTS]) & 0xFFFFFFFF
        e[LTS] = timestamp & 0xFFFFFFFF
        c_shift, p_shift = 32 - e[CBS].bit_length(), 32 - e[PBS].bit_length()
        cts = min(e[CTS] + ((tdiff * e[CIR]) << c_shift >> (fraction + 16)), e[CBS] << c_shift & 0xFFFFFFFF)
        pts = min(e[PTS] + ((tdiff * e[PIR]) << p_shift >> (fraction + 16)), e[PBS] << p_shift & 0xFFFFFFFF)
        b_c, b_p = size << c_shift, size << p_shift
        keep_override = not blind and pre == OVERRIDE and ovclr == OVERRIDE
        if blind or keep_override:
            pc = GREEN
        else:
            pc = ovclr if pre == OVERRIDE else pre
        if keep_override:                                # board 2026-12-12: debits as GREEN (2698: C+P, 4115: C), clamped at 0
            cts = max(0, cts - b_c)
            if alg == ALG_2698:
                pts = max(0, pts - b_p)
            colour = OVERRIDE
        elif alg == ALG_2698:                            # RM 5.11.5.3.5
            if pc == RED or b_p > pts:
                colour = RED
            elif pc == YELLOW or b_c > cts:
                colour, pts = YELLOW, pts - b_p
            else:
                colour, pts, cts = GREEN, pts - b_p, cts - b_c
        else:                                            # RM 5.11.5.3.8 (PIR_EIR, PBS_EBS, PTS_ETS = E)
            colour = RED                                 # board: B <= TS passes (CBS 3 / EBS 4 gave exactly
            if pc == GREEN and b_c <= cts:               # 3 GREEN, 4 YELLOW and empty buckets; the RM says <)
                colour, cts = GREEN, cts - b_c
            elif pc in (GREEN, YELLOW) and b_p <= pts:
                colour, pts = YELLOW, pts - b_p
        e[CTS], e[PTS] = cts, pts
        recolour = None                                  # colour-blind: pc is GREEN, so every YELLOW/RED counts (RM)
        if colour in (YELLOW, RED) and colour != pc:
            recolour = "yellow" if colour == YELLOW else "red"
        return colour, recolour, flm

    def _length(self, mode, ic, status):
        """BYTE-mode packet length (RM MODE[FLS], [RBFLS], [FCS]): (length, mismatch)."""
        fls, rbfls, fcs = mode >> 12 & 0xF, mode >> 11 & 1, mode >> 10 & 1
        fd_length = int.from_bytes(ic[0x08:0x0C], "big") & 0xFFFFF
        with_fcs = bool(status & ST_FCS)
        add = 4 if fcs and not with_fcs else 0           # L2 / full: count the FCS the MAC stripped
        sub = 4 if fcs and with_fcs else 0               # L3 / L4: FCS belongs to L2

        def layer(offset_at, l2):
            offset = ic[0x20 + offset_at]
            if offset == ABSENT or offset > fd_length:   # board 2026-12-12: offset == fd_length meters 0 bytes (no FLM)
                return None
            if not l2 and fd_length - offset < sub:      # board 2026-12-12: underflow triggers RBFLS rollback + FLM + FLMC
                return None
            return fd_length - offset + add if l2 else fd_length - offset - sub

        if fls == FLS_FULL:
            return fd_length + add, False
        table = {FLS_L2: (PR_ETH, True), FLS_L3: (PR_IP1, False), FLS_L4: (PR_L4, False)}
        size = layer(*table[fls]) if fls in table else None  # board 2026-12-12: reserved FLS rolls back with FLM + FLMC
        if size is not None:
            return size, False
        if not rbfls:                                    # roll back to L2, else to the full length
            size = layer(PR_ETH, True)
            if size is not None:
                return size, True
        return fd_length + add, True
