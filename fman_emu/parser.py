"""Hard parser (FMan Parser, the hard HXSs) as far as v210-style receive needs it.

`parse(frame, pr, fd_status)` walks Ethernet, VLAN, IPv4, IPv6 (hop-by-hop, routing, destination
options and fragment extension headers), TCP and UDP, writes the 32-byte Parse Result `pr` (IC +
0x20) and returns the new FD status and the parse end (`NxtHdrOffset`).  Encodings are those of the
LS1046A DPAA reference manual (RM), section 5.9.4: Tables 5-342/5-343 (L2R), 5-349..5-352 (L3R),
5-353/5-354 (L4R), 5-357/5-358 (Parse Result), Figure 5-19 (Rx FD status).

Board facts it follows (qe-isa-research: docs/hardware-parser-checksum.md FHW-224;
docs/fman-v210-hardware-surface.md section 2, probe N7):

* the layout and values of a complete Ethernet/IPv4/UDP result (FHW-224): L2R 0x8000, L3R 0x8000,
  L4R 0x48, NxtHdr = UDP destination port, IPOffset_1 = IPOffset_n, offsets of absent headers 0xff,
  line-up confirmation vector and classification plan 0;
* the running sum: BMI puts the gross frame sum in it, the parser leaves pseudo-header + L4 segment
  (0xffff for a valid datagram, the exact syndrome for a corrupted one) (FHW-224, FHW-223);
* a bad IPv4 header checksum gives L3R 0x8240 and FD status 0x20 (PHE) (N7); the IPv4 header is still
  walked: NxtHdr = the protocol, NxtHdrOffset after the header, running sum over the rest of the frame,
  and the walk stops there (conformance parser_result, 2026-11-22);
* an L4 checksum the parser validated sets FD status L4CV (0x04), good or bad; a bad one (also IPv6/UDP
  sent with checksum 0) adds PHE (0x24) and an L4R error (N7; good frames: parser_result 2026-11-22);
* an L4 checksum or TCP flags error still completes the L4 header: NxtHdr = destination port,
  NxtHdrOffset after it; TCP validates its checksum even with a flags error (parser_result 2026-11-22);
* afterwards the frame window points at the parse end (N7/N8).

The rest is the RM, marked ASSUMED where it leaves a choice, including the port's Header Examination
Configuration (RM Tables 5-286, 5-324..5-333: per HXS a Soft Sequence Attachment word with the HXS
configuration, error-report mask, soft-sequence enable, and a Line-up Enable Confirmation Mask) and
FMPR_PxCTPID (two more VLAN TPIDs besides 0x8100 and 0x88a8; reset 0x9100_9100).  Headers the model does
not walk (LLC+SNAP, PPPoE, MPLS, GRE, minimal encapsulation, IP in IP, IPsec, SCTP, DCCP), soft sequences
and the IPv6 routing-header option raise ParserUnmodelled rather than produce a guess.
"""
ABSENT = 0xFF
# Parse Result byte offsets (RM Table 5-357)
LPID, SHIMR, L2R, L3R, L4R, CPLAN, NXTHDR, RSUM, LCV = 0x00, 0x01, 0x02, 0x04, 0x06, 0x07, 0x08, 0x0A, 0x0C
SHIM1, SHIM2, IPPID, ETH, LLC, VLAN1, VLANN, LASTETYPE = 0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17
PPPOE, MPLS1, MPLSN, IP1, IPN, GRE, L4, NXTHDR_OFF = 0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F
# Rx FD status bits (RM Figure 5-19; bit n big-endian = 1 << (31 - n))
DCL4C, PTE, ISP, PHE, L4CV = 1 << 28, 1 << 7, 1 << 6, 1 << 5, 1 << 2
VLAN_TPIDS = (0x8100, 0x88A8)          # RM FMPR_PxCTPID: always VLAN tags, besides the two configured
CTPID_RESET = 0x91009100
# HXS numbers: Header Examination Configuration index (RM Table 5-285/5-286)
ETH_HXS, LLC_HXS, VLAN_HXS, PPPOE_HXS, MPLS_HXS, IPV4_HXS, IPV6_HXS, GRE_HXS = range(8)
MINENC_HXS, OTHER_L3_HXS, TCP_HXS, UDP_HXS, IPSEC_HXS, SCTP_HXS, DCCP_HXS, OTHER_L4_HXS = range(8, 16)
SSA_ERROR_MASK, SSA_EN = 1 << 11, 1 << 10          # Soft Sequence Attachment bits 20 and 21 (RM Table 5-324)
PAD_REMOVAL, ROUTING_HEADER = 1 << 31, 1 << 15     # TCP/UDP bit 0 (Tables 5-331/332); IPv6 bit 16 (Table 5-330)
L4_KNOWN = {4, 6, 17, 33, 41, 47, 50, 51, 55, 132}    # IP, TCP, UDP, DCCP, IPv6, GRE, ESP, AH, MinEnc, SCTP
IPV6_EXT = (0, 43, 44, 60)             # hop-by-hop, routing, fragment, destination options


class ParserUnmodelled(Exception):
    """The frame needs a header walk the model does not have."""


def ones_sum(data, total=0):
    """Folded one's-complement sum of big-endian 16-bit words (an odd last byte is a high half)."""
    if len(data) & 1:
        data = bytes(data) + b"\0"
    total += sum(int.from_bytes(data[n:n + 2], "big") for n in range(0, len(data), 2))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return total


def _ra(pr_offset):
    """Parse Array byte of a Parse Result byte (RM Tables 5-334, 5-357): PR 0x00..0x0b are array 0x10..0x1b, PR
    0x10..0x1f are array 0x20..0x2f; the PR's LCV (0x0c..0x0f) is the parser's line-up vector, not an array field."""
    return 0x10 + pr_offset if pr_offset < LCV else 0x20 + pr_offset - 0x10


class _Walk:
    def __init__(self, frame, pr, status, config, ctpid, ic=None, nia=0, sp=None, length=None):
        self.f, self.pr, self.status = bytes(frame), pr, status
        self.n = max(len(self.f), length or 0)      # the frame's length; its first len(f) bytes are readable
        self.end = 0                   # NxtHdrOffset
        self.config = config           # 32 words: (Soft Sequence Attachment, Line-up mask) per HXS
        self.tpids = VLAN_TPIDS + (ctpid >> 16, ctpid & 0xFFFF)
        self.lcv = int.from_bytes(pr[LCV:LCV + 4], "big")   # initialised from the Parse Result (RM 5.9.4.5.4)
        self.cplan = pr[CPLAN]
        # The 128-byte Parse Array (RM 5.9.4.6, Table 5-334): GPRV 0x00..0x0f, the Parse Result fields, 0x30..0x4f
        # the internal context's first 32 bytes (FD, AD, CCBASE, KS, HPNIA), 0x5d..0x5f the NIA after parsing
        # (FMBM_RFPNE/OFPNE), 0x60..0x7f the IP addresses.  ASSUMED: every other byte starts at zero.
        self.ra = bytearray(128)
        self.ra[0x10:0x1C] = pr[0:LCV]
        self.ra[0x20:0x30] = pr[0x10:0x20]
        if ic is not None:
            self.ra[0x30:0x50] = ic[0:0x20]
        self.ra[0x5D:0x60] = (nia & 0xFFFFFF).to_bytes(3, "big")
        self.sp = sp                   # SoftParser or None
        self.ended = False             # a soft sequence ended the parse (END_PARSE)
        self.l3_ctx = None             # (proto, at, ip_end, pseudo, fragment, first_fragment, v6) from IPv4/IPv6 HXS

    def ssa(self, hxs):
        return self.config[2 * hxs]

    def done(self, hxs):
        """The HXS completed without error: its Line-up Enable Confirmation Mask joins the LCV."""
        self.lcv |= self.config[2 * hxs + 1]

    def plan(self, offset):
        """A Classification Plan ID offset field: 1..8 add 2**(offset - 1), 0 and 9..15 add nothing (RM)."""
        if 1 <= offset <= 8:
            self.cplan = (self.cplan + (1 << (offset - 1))) & 0xFF    # ASSUMED: modulo 256

    def put8(self, at, value):
        if value > 0xFF:
            raise ParserUnmodelled(f"header offset {value} beyond the 256-byte frame head")
        self.ra[_ra(at)] = value

    def put16(self, at, value):
        self.ra[_ra(at):_ra(at) + 2] = value.to_bytes(2, "big")

    def soft(self, hxs, hb):
        """The HXS's Soft Sequence Attachment, when enabled: run the soft parser from its address with the header
        base at the header the HXS examined (RM 5.9.4.2, 5.9.4.13: "at the end of each HXS, just before processing
        the Soft Sequence Attachment").  Returns False when the sequence ended the parse or jumped to a hard HXS."""
        ssa = self.ssa(hxs)
        if not ssa & SSA_EN:
            return True
        if self.sp is None:
            raise ParserUnmodelled(f"soft sequence attached to HXS {hxs} but no soft parser code was given")
        self.ra[0x17] = self.cplan
        self.ra[0x3C:0x40] = self.status.to_bytes(4, "big")
        outcome = self.sp.run(self, hxs, ssa & 0x3FF, hb)
        self.cplan = self.ra[0x17]
        self.status = int.from_bytes(self.ra[0x3C:0x40], "big")
        kind = outcome[0]
        if kind == "return":
            return True
        if kind == "isp":                                # board 2026-12-12: invalid SP opcode aborts with FD status ISP (0x40)
            self.status |= ISP
            self.ended = True
            return False
        if kind == "pte":                                # board 2026-12-12: FMPR_RPCLIM timeout aborts with FD status PTE (0x80)
            self.status |= PTE
            self.ended = True
            return False
        if kind == "trunc":                              # board 2026-12-12: FW load past frame end aborts SP + sets HXS truncation error
            l2r = int.from_bytes(self.ra[_ra(L2R):_ra(L2R) + 2], "big")
            l3r = int.from_bytes(self.ra[_ra(L3R):_ra(L3R) + 2], "big")
            if hxs == ETH_HXS:
                self.fail(ETH_HXS, L2R, l2r | 2)
            elif hxs == VLAN_HXS:
                self.fail(VLAN_HXS, L2R, l2r | 4)
            elif hxs in (IPV4_HXS, IPV6_HXS):
                self.fail(hxs, L3R, l3r | 0x0200 | (2 << 4))
            elif hxs == TCP_HXS:
                self.fail(TCP_HXS, L4R, 0x20 | 0x10 | 1)
            elif hxs == UDP_HXS:
                self.fail(UDP_HXS, L4R, 0x40 | 0x10 | 1)
            self.ended = True
            return False
        if kind == "hxs":                                # board 2026-12-12: jump to hard HXS at updated HB
            _, target, new_hb = outcome
            self._jump_hard_hxs(target, new_hb)
            return False
        self.ended = True
        return False

    def _jump_hard_hxs(self, target, at):
        if target == IPV4_HXS:
            self.ipv4(at)
        elif target == IPV6_HXS:
            self.ipv6(at)
        elif target in (TCP_HXS, UDP_HXS):
            if self.l3_ctx is not None:
                _, _, ip_end, pseudo, fragment, _, v6 = self.l3_ctx
            else:
                ip_end, pseudo, fragment, v6 = self.n, 0, False, False
            padded = self.n > ip_end
            validate = not fragment and not self.status & DCL4C and (not padded or self.n == 60)
            (self.tcp if target == TCP_HXS else self.udp)(at, ip_end, pseudo, validate, v6, fragment)
        elif target == OTHER_L3_HXS:
            self.done(OTHER_L3_HXS)
            self.soft(OTHER_L3_HXS, at)
        elif target == OTHER_L4_HXS:
            self.done(OTHER_L4_HXS)
            self.soft(OTHER_L4_HXS, at)
        else:
            raise ParserUnmodelled(f"soft parser jump to hard HXS {target:#x}")

    def u16(self, at):
        if at + 2 > len(self.f):
            raise IndexError(at)
        return int.from_bytes(self.f[at:at + 2], "big")

    def fail(self, hxs, field, value, end=None):
        """An LxR error: write it, set PHE unless the HXS's error-report mask is set, stop (RM 5.9.4.12.3,
        Table 5-324)."""
        (self.put16 if field in (L2R, L3R) else self.put8)(field, value)
        if not self.ssa(hxs) & SSA_ERROR_MASK:
            self.status |= PHE
        if end is not None:
            self.end = end

    def next_header(self, kind, at):
        self.put16(NXTHDR, kind)
        self.put8(NXTHDR_OFF, at)
        self.end = at

    def running_sum(self, value):
        self.put16(RSUM, value or 0xFFFF)   # board 2026-12-11 (v4_opt_bad): all-zero sum is 0xffff in 1's-complement

    # ---- layer 2 -----------------------------------------------------------------------
    def ethernet(self, o=0, l2=0x8000):
        f = self.f
        if self.n < o + 14:
            return self.fail(ETH_HXS, L2R, l2 | 2, o)
        eth = self.ssa(ETH_HXS)
        if f[o:o + 6] == b"\xff" * 6:
            l2 |= 0x0060               # frame type 11: broadcast
            self.plan(eth >> 28 & 0xF)
        elif f[o] & 1:
            l2 |= 0x0040               # 10: multicast
            self.plan(eth >> 24 & 0xF)
        self.put8(ETH, o)
        at, tags = o + 12, 0
        while self.u16(at) in self.tpids:
            if self.n < at + 6:
                return self.fail(VLAN_HXS, L2R, l2 | 0x4000 | 4, at)
            tci = at + 2
            l2 |= 0x4000 | (0x0100 if tags else 0)               # VLAN present; stacked from the second
            if self.u16(at) == 0x8100 and self.u16(tci) & 0x1000:
                l2 |= 0x0400                                     # CFI in an 8100 tag
            if not tags:
                self.put8(VLAN1, tci)
            elif tags == 1:
                self.plan(self.ssa(VLAN_HXS) >> 16 & 0xF)            # stacked VLAN, once
            self.put8(VLANN, tci)
            tags += 1
            at += 4
        self.done(ETH_HXS)             # ASSUMED: the VLAN HXS completes with the tags, Ethernet before it
        if tags:
            self.done(VLAN_HXS)
        etype = self.u16(at)
        self.put8(LASTETYPE, at)
        if etype < 0x0600:                                       # board 2026-12-12: 802.3 LLC / LLC+SNAP
            self.put8(LLC, at + 2)
            l2 |= 0x2000
            if at + 10 <= self.n and f[at + 2:at + 8] == b"\xaa\xaa\x03\x00\x00\x00":
                at += 8
                etype = self.u16(at)
                self.put8(LASTETYPE, at)
                self.done(LLC_HXS)
            else:
                self.put16(L2R, l2 | 0x0200 | 0x0080)
                self.next_header(etype, at + 2)
                self.running_sum(ones_sum(f[at + 2:]))
                self.done(LLC_HXS)
                if not self.soft(ETH_HXS, o):
                    return
                if tags and not self.soft(VLAN_HXS, at - 2):
                    return
                self.done(OTHER_L3_HXS)
                self.soft(OTHER_L3_HXS, at + 2)
                return
        start = at + 2
        if etype == 0x8864:
            return self.pppoe(start, l2)
        if etype in (0x8847, 0x8848):
            return self.mpls(start, l2)
        if etype in (0x0800, 0x86DD):
            self.put16(L2R, l2)
            self.next_header(etype, start)
            if not self.soft(ETH_HXS, o):
                return
            if tags and not self.soft(VLAN_HXS, at - 2):     # board 2026-12-12: VLAN HXS HB points to TCI (at - 2)
                return
            return (self.ipv4 if etype == 0x0800 else self.ipv6)(start)
        self.put16(L2R, l2 | 0x0080)                             # unknown protocol: Other L3 shell
        self.next_header(etype, start)
        self.running_sum(ones_sum(f[start:]))                    # ASSUMED: the headers walked are removed
        if not self.soft(ETH_HXS, o):
            return
        if tags and not self.soft(VLAN_HXS, at - 2):
            return
        self.done(OTHER_L3_HXS)
        self.soft(OTHER_L3_HXS, start)

    def pppoe(self, at, l2):
        f = self.f
        l2 |= 0x0800
        self.put8(PPPOE, at)
        if self.n < at + 8:
            return self.fail(PPPOE_HXS, L2R, l2 | 3, at)
        ppp_proto = self.u16(at + 6)
        start = at + 8
        self.done(PPPOE_HXS)
        if ppp_proto in (0x0021, 0x0057):
            etype = 0x0800 if ppp_proto == 0x0021 else 0x86DD
            self.put16(L2R, l2)
            self.next_header(etype, start)
            return (self.ipv4 if ppp_proto == 0x0021 else self.ipv6)(start)
        self.put16(L2R, l2 | 0x0080)
        self.next_header(ppp_proto, start)
        self.running_sum(ones_sum(f[start:]))
        self.done(OTHER_L3_HXS)
        self.soft(OTHER_L3_HXS, start)

    def mpls(self, at, l2):
        f = self.f
        l2 |= 0x1000
        first = True
        while True:
            if self.n < at + 4:
                return self.fail(MPLS_HXS, L2R, l2 | 3, at)
            if first:
                self.put8(MPLS1, at)
                first = False
            self.put8(MPLSN, at)
            bos = f[at + 2] & 1
            at += 4
            if bos:
                break
        self.done(MPLS_HXS)
        # board 2026-12-12: default next HXS (0 = ETH_HXS) re-runs Ethernet at `at`
        nxt = self.ssa(MPLS_HXS) >> 16 & 0xF
        if nxt == 0:
            return self.ethernet(at, l2)
        if nxt in (IPV4_HXS, IPV6_HXS):
            self.put16(L2R, l2)
            self.next_header(0x0800 if nxt == IPV4_HXS else 0x86DD, at)
            return (self.ipv4 if nxt == IPV4_HXS else self.ipv6)(at)
        self.put16(L2R, l2 | 0x0080)
        self.next_header(0, at)
        self.running_sum(ones_sum(f[at:]))
        self.done(OTHER_L3_HXS)

    # ---- layer 3 -----------------------------------------------------------------------
    def ipv4(self, o, inner=False):
        after = self._ipv4(o, inner=inner)
        if after:
            self.l3_ctx = after
            self.next_header(after[0], after[1])
        if self.soft(IPV4_HXS, o) and after:
            self.after_ip(*after, inner=inner)

    def ipv6(self, o, inner=False):
        after = self._ipv6(o, inner=inner)
        if after:
            self.l3_ctx = after
            self.next_header(after[0], after[1])
        if self.soft(IPV6_HXS, o) and after:
            self.after_ip(*after, inner=inner)

    def _ipv4(self, o, inner=False):
        f = self.f
        cur_l3r = int.from_bytes(self.ra[_ra(L3R):_ra(L3R) + 2], "big") if inner else 0
        base_l3r = (cur_l3r | 0x0800) if inner else 0x8000
        if not inner:
            self.put8(IP1, o)
        self.put8(IPN, o)
        if self.n < o + 20:
            return self.fail(IPV4_HXS, L3R, base_l3r | 0x0200 | 2 << 4)
        self.put8(IPPID, o + 9)
        ihl, total, proto = (f[o] & 0xF) * 4, self.u16(o + 2), f[o + 9]
        step = max(ihl, 20)
        if o + total > self.n:                            # board 2026-12-12: total>n (err 3) wins over ver!=4 (err 5) & ihl<20 (err 7)
            self.fail(IPV4_HXS, L3R, base_l3r | 0x0200 | 3 << 4)
            self.next_header(proto, o + step)
            return self.running_sum(ones_sum(f[o + step:]))
        if f[o] >> 4 != 4:                                # board 2026-12-12: error still sets NxtHdr/Off/rsum
            self.fail(IPV4_HXS, L3R, base_l3r | 0x0200 | 5 << 4)
            self.next_header(proto, o + step)
            return self.running_sum(ones_sum(f[o + step:]))
        if ihl < 20:                                      # board 2026-12-12: ihl<20 is error 7; o+ihl>n is error 2 (truncation)
            self.fail(IPV4_HXS, L3R, base_l3r | 0x0200 | 7 << 4)
            self.next_header(proto, o + step)
            return self.running_sum(ones_sum(f[o + step:]))
        if o + ihl > self.n:
            self.fail(IPV4_HXS, L3R, base_l3r | 0x0200 | 2 << 4)
            self.next_header(proto, o + ihl)
            return self.running_sum(ones_sum(f[o + ihl:]))
        flags = self.u16(o + 6)
        if ones_sum(f[o:o + ihl]) != 0xFFFF:              # board: 0x8240; the header is walked, then the walk stops
            self.fail(IPV4_HXS, L3R, base_l3r | 0x0200 | 4 << 4)
            self.next_header(proto, o + ihl)
            return self.running_sum(ones_sum(f[o + ihl:]))
        fragment = bool(flags & 0x2000 or flags & 0x1FFF)
        self.ra[0x1C:0x1E] = flags.to_bytes(2, "big")           # Flags [0:2] (rsv, D, M), Frag Offset [3:15]
        self.ra[0x60:0x68] = f[o + 12:o + 20]                      # IPv4 SA, DA
        info = (0x0100 if ihl > 20 else 0) | (0x0080 if proto not in L4_KNOWN else 0) | (0x0040 if fragment else 0)
        if f[o + 16:o + 20] == b"\xff" * 4:
            info |= 0x0030
            self.plan(self.ssa(IPV4_HXS) >> 28 & 0xF)
        elif f[o + 16] >> 4 == 0xE:
            info |= 0x0020
            self.plan(self.ssa(IPV4_HXS) >> 24 & 0xF)
        self.put16(L3R, base_l3r | info)
        self.done(IPV4_HXS)
        pseudo = ones_sum(f[o + 12:o + 20] + bytes([0, proto]))     # the L4 HXS adds the length
        self.running_sum(ones_sum(f[o + ihl:]))   # ASSUMED: the IP HXS removed its headers' share (RM Running Sum)
        return proto, o + ihl, o + total, pseudo, fragment, flags & 0x1FFF == 0, False

    def _ipv6(self, o, inner=False):
        f = self.f
        cur_l3r = int.from_bytes(self.ra[_ra(L3R):_ra(L3R) + 2], "big") if inner else 0
        base_l3r = (cur_l3r | 0x0400) if inner else 0x4000
        if not inner:
            self.put8(IP1, o)
        self.put8(IPN, o)
        if self.ssa(IPV6_HXS) & ROUTING_HEADER:
            raise ParserUnmodelled("IPv6 HXS Routing Header Enable (destination from the routing header)")
        if self.n < o + 40:                                # board 2026-12-12: sets IPPID=o+6, NxtHdr=f[o+6], rsum=0xFFFF
            if o + 6 < self.n:
                self.put8(IPPID, o + 6)
                self.put16(NXTHDR, f[o + 6])
            self.fail(IPV6_HXS, L3R, base_l3r | 0x0200 | 2 << 4)
            return self.running_sum(ones_sum(b""))
        self.put8(IPPID, o + 6)
        nh = f[o + 6]
        if f[o] >> 4 != 6:                                # board 2026-12-12: sets NxtHdr & rsum, keeps NxtHdrOffset=o
            self.fail(IPV6_HXS, L3R, base_l3r | 0x0200 | 5 << 4)
            self.put16(NXTHDR, nh)
            return self.running_sum(ones_sum(f[o + 40:]))
        payload = self.u16(o + 4)
        if payload == 0 or o + 40 + payload > self.n:
            self.fail(IPV6_HXS, L3R, base_l3r | 0x0200 | 3 << 4)
            self.put16(NXTHDR, nh)
            return self.running_sum(ones_sum(f[o + 40:]))
        ip_end = o + 40 + payload
        nh_at, at, info, fragment, first_fragment = o + 6, o + 40, 0, False, True
        seen_hop = False
        while nh in IPV6_EXT:
            if at + 8 > self.n:                            # board 2026-12-12: ext header bounds check uses frame length self.n, not ip_end
                if at < self.n:
                    self.put8(IPPID, at)
                    self.next_header(f[at], at)
                self.fail(IPV6_HXS, L3R, base_l3r | 0x0200 | 2 << 4)
                return self.running_sum(ones_sum(b""))
            if nh == 0:
                if seen_hop or at != o + 40:              # board 2026-12-12: sets IPPID, NxtHdr/Off=at, rsum
                    self.put8(IPPID, nh_at)
                    self.fail(IPV6_HXS, L3R, base_l3r | 0x0200 | 4 << 4)
                    self.next_header(nh, at)
                    return self.running_sum(ones_sum(f[at:]))
                seen_hop = True
                info |= 0x0110         # extension header present, hop-by-hop present
            elif nh == 44:
                word = self.u16(at + 2)            # Flags = (rsv, rsv, M), Frag Offset = the 13-bit offset
                if word & 0xFFF9:                  # board 2026-12-12: atomic frag (off=0, M=0) is NOT a fragment
                    fragment = True
                    first_fragment = first_fragment and (word & 0xFFF8 == 0)
                    info |= 0x0040
                self.ra[0x1C:0x1E] = ((word & 1) << 13 | word >> 3).to_bytes(2, "big")
            else:
                info |= 0x0100
            size = 8 if nh == 44 else (f[at + 1] + 1) * 8
            if at + size > self.n:                         # board 2026-12-12: sets IPPID=at, NxtHdr=f[at], Off=at, rsum
                self.put8(IPPID, at)
                self.fail(IPV6_HXS, L3R, base_l3r | 0x0200 | 2 << 4)
                self.next_header(f[at], at)
                return self.running_sum(ones_sum(f[at + size:]))
            nh, nh_at, at = f[at], at, at + size
            if fragment and not first_fragment:    # non-first fragment payload is not parsed as extension headers
                break
        if nh not in L4_KNOWN:
            info |= 0x0080
        if f[o + 24] == 0xFF:
            info |= 0x0020
            self.plan(self.ssa(IPV6_HXS) >> 24 & 0xF)
        self.put16(L3R, base_l3r | info)
        self.done(IPV6_HXS)
        self.put8(IPPID, nh_at)        # ASSUMED: the Next Header field that names the upper layer
        pseudo = ones_sum(f[o + 8:o + 40] + bytes([0, nh]))          # the L4 HXS adds the length
        self.ra[0x60:0x80] = f[o + 8:o + 40]                       # IPv6 SA, DA
        self.running_sum(ones_sum(f[at:]))        # ASSUMED: the IP HXS removed its headers' share (RM Running Sum)
        return nh, at, o + 40 + payload, pseudo, fragment, first_fragment, True

    def gre(self, o):
        f = self.f
        self.put8(GRE, o)
        cur_l3r = int.from_bytes(self.ra[_ra(L3R):_ra(L3R) + 2], "big")
        if self.n < o + 4:
            return self.fail(GRE_HXS, L3R, cur_l3r | 0x2000 | 0x0200 | 2 << 4)
        flags, proto = self.u16(o), self.u16(o + 2)
        hdr_len = 4 + (4 if flags & 0x8000 else 0) + (4 if flags & 0x2000 else 0) + (4 if flags & 0x1000 else 0)
        if self.n < o + hdr_len:
            return self.fail(GRE_HXS, L3R, cur_l3r | 0x2000 | 0x0200 | 2 << 4)
        self.put16(L3R, cur_l3r | 0x2000)
        self.done(GRE_HXS)
        start = o + hdr_len
        self.next_header(proto, start)
        if proto == 0x0800:
            return self.ipv4(start, inner=True)
        if proto == 0x86DD:
            return self.ipv6(start, inner=True)
        self.running_sum(ones_sum(f[start:]))

    def sctp(self, o):
        self.put8(L4, o)
        if self.n < o + 12:
            return self.fail(SCTP_HXS, L4R, 0x80 | 0x10 | 1)
        dst_port = self.u16(o + 2)
        self.put8(L4R, 0x80)                               # board 2026-12-12: SCTP sets NxtHdr=dst_port, Off=o+4, rsum=f[o+4:]
        self.next_header(dst_port, o + 4)
        self.running_sum(ones_sum(self.f[o + 4:]))
        self.done(SCTP_HXS)
        self.soft(SCTP_HXS, o)

    def ipsec_esp(self, o):
        self.put8(L4, o)
        if self.n < o + 8:
            return self.fail(IPSEC_HXS, L4R, 0x60 | 0x10 | 1)
        self.put8(L4R, 0x68)                                     # board 2026-12-12: ESP (0x68), NxtHdr=0, Off=o+8
        self.next_header(0, o + 8)
        self.running_sum(ones_sum(self.f[o + 8:]))
        self.done(IPSEC_HXS)
        self.soft(IPSEC_HXS, o)

    def ipsec_ah(self, o):
        self.put8(L4, o)
        if self.n < o + 12:
            return self.fail(IPSEC_HXS, L4R, 0x60 | 0x10 | 1)
        nh, ah_len = self.f[o], (self.f[o + 1] + 2) * 4
        if o + ah_len > self.n:
            return self.fail(IPSEC_HXS, L4R, 0x60 | 0x10 | 1)
        self.put8(L4R, 0x64)                                     # board 2026-12-12: AH (0x64), NxtHdr=nh, Off=o+ah_len
        self.next_header(nh, o + ah_len)
        self.running_sum(ones_sum(self.f[o + ah_len:]))
        self.done(IPSEC_HXS)
        self.soft(IPSEC_HXS, o)

    def after_ip(self, proto, at, ip_end, pseudo, fragment, first_fragment, v6, inner=False):
        self.next_header(proto, at)
        if not inner and first_fragment:
            if proto == 47:
                return self.gre(at)
            if proto == 4:
                return self.ipv4(at, inner=True)
            if proto == 41:
                return self.ipv6(at, inner=True)
        if proto in (55, 33) or (inner and proto in (4, 41, 47)):
            raise ParserUnmodelled(f"IP protocol {proto} (nested tunnel, MinEnc, DCCP)")
        if proto == 50 and first_fragment:
            return self.ipsec_esp(at)
        if proto == 51 and first_fragment:
            return self.ipsec_ah(at)
        if proto == 132 and first_fragment:
            return self.sctp(at)
        if proto not in (6, 17) or not first_fragment:
            self.running_sum(ones_sum(self.f[at:]))              # ASSUMED (Other L4 shell)
            self.done(OTHER_L4_HXS)
            self.soft(OTHER_L4_HXS, at)
            return
        # Validation conditions (RM 5.9.4.7.14/15): no fragment, DCL4C clear, no Ethernet padding unless
        # the frame is the 60-byte minimum.
        padded = self.n > ip_end
        validate = not fragment and not self.status & DCL4C and (not padded or self.n == 60)
        (self.tcp if proto == 6 else self.udp)(at, ip_end, pseudo, validate, v6, fragment)

    # ---- layer 4 -----------------------------------------------------------------------
    def tcp(self, o, ip_end, pseudo, validate, v6, fragment):
        f = self.f
        self.put8(L4, o)
        ip_pay = (ip_end - o) & 0xFFFF                      # 16-bit unsigned IP payload length (board 2026-12-12: total<ihl wraps)
        dst_port = self.u16(o + 2) if o + 4 <= self.n else 0
        doff = (f[o + 12] >> 4) * 4 if o + 13 <= self.n else 0
        bad_hdr = self.n < o + 20 or doff < 20 or o + doff > self.n or doff > ip_pay
        end, pad_removed = self.sum_end(TCP_HXS, ip_end, allow=validate and not bad_hdr)
        seed = pseudo + ip_pay + ((~self.u16(o - 2) & 0xFFFF) if pad_removed and ip_end < o else 0)
        total = ones_sum(f[o:end], seed)                    # length: IP payload (RM: Parse Array)
        self.running_sum((~total & 0xFFFF) if pad_removed else total)
        if self.n < o + 20:                                # board 2026-12-12: truncated TCP still updates rsum & NxtHdr/Off
            self.fail(TCP_HXS, L4R, 0x20 | 0x10 | 1)
            return self.next_header(dst_port, o + doff)
        flags = f[o + 13]
        # board 2026-12-11 (parser_deep / parser_l4_errors): even on doff < 20 (0x32), doff > frame end (0x31),
        # or doff > ip_end (0x33), hardware still computes running_sum and sets NxtHdr = dst_port, NxtHdrOffset = o + doff.
        if doff < 20:
            self.fail(TCP_HXS, L4R, 0x20 | 0x10 | 2)
            return self.next_header(dst_port, o + doff)
        if o + doff > self.n:
            self.fail(TCP_HXS, L4R, 0x20 | 0x10 | 1)
            return self.next_header(dst_port, o + doff)
        if doff > ip_pay:
            self.fail(TCP_HXS, L4R, 0x20 | 0x10 | 3)
            return self.next_header(dst_port, o + doff)
        syn, fin, rst = flags & 0x02, flags & 0x01, flags & 0x04
        if validate:
            self.status |= L4CV                          # board: validated, good or bad, also under SSA_ERROR_MASK (2026-12-11)
        if validate and total != 0xFFFF:                 # board 2026-12-11: bad checksum (0x34) wins over TCP flags error (0x35)
            self.fail(TCP_HXS, L4R, 0x20 | 0x10 | 4)
            return self.next_header(dst_port, o + doff)
        if (syn and fin) or (syn and rst) or (fin and rst) or not flags & 0x3F:     # RM Table 5-354
            self.fail(TCP_HXS, L4R, 0x20 | 0x10 | 5)  # "none of the flags being set is considered bad" = no control bit
            return self.next_header(dst_port, o + doff)
        info = (0x08 if doff > 20 else 0) | (0x04 if flags & 0x3F else 0) | (0x02 if f[o + 12] & 1 or flags & 0xC0 else 0)
        self.put8(L4R, 0x20 | info | (0x01 if validate else 0))
        self.next_header(dst_port, o + doff)
        self.done(TCP_HXS)
        self.soft(TCP_HXS, o)

    def udp(self, o, ip_end, pseudo, validate, v6, fragment):
        f = self.f
        self.put8(L4, o)
        dst_port = self.u16(o + 2) if o + 4 <= self.n else 0
        length = self.u16(o + 4) if o + 6 <= self.n else 0
        checksum = self.u16(o + 6) if o + 8 <= self.n else 0
        ip_pay = (ip_end - o) & 0xFFFF                      # 16-bit unsigned IP payload length (board 2026-12-12: total<ihl wraps)
        bad_hdr = self.n < o + 8 or length < 8 or (length > ip_pay and not fragment)
        validate = validate and length == ip_pay and bool(checksum or v6)        # UDP padding, IPv4 checksum 0
        # board 2026-12-12: PAD_REMOVAL only runs when checksum validation runs (validate and not bad_hdr)
        end, pad_removed = self.sum_end(UDP_HXS, ip_end, allow=validate and not bad_hdr)
        total = ones_sum(f[o:end], pseudo + length)   # length: the UDP header's (RM)
        self.running_sum((~total & 0xFFFF) if pad_removed else total)
        if self.n < o + 8:                                 # board 2026-12-12: truncated UDP still updates rsum & NxtHdr/Off (+8)
            if validate:
                self.status |= L4CV                        # board 2026-12-12: 0-byte IPv6/UDP (length==ip_pay==0) sets L4CV
            self.fail(UDP_HXS, L4R, 0x40 | 0x10 | 1)
            return self.next_header(dst_port, o + 8)
        if length < 8 or (length > ip_pay and not fragment):         # RM Table 5-354: the length must fit
            self.fail(UDP_HXS, L4R, 0x40 | 0x10 | 2)                 # board 2026-12-11: still updates rsum & NxtHdr/Off
            return self.next_header(dst_port, o + 8)
        if validate:
            self.status |= L4CV                          # board: validated, good or bad; ASSUMED: also under the mask
        if validate and (total != 0xFFFF or checksum == 0):
            self.fail(UDP_HXS, L4R, 0x40 | 0x10 | 4)
            return self.next_header(dst_port, o + 8)
        self.put8(L4R, 0x40 | (0x08 if checksum else 0) | (0x01 if validate else 0))
        self.next_header(dst_port, o + 8)
        self.done(UDP_HXS)
        self.soft(UDP_HXS, o)

    def sum_end(self, hxs, ip_end, allow=True):
        """Where the L4 sum stops: the frame's end (BMI's sum covers it all), or the IP end when the HXS's
        Short Packet Padding Removal is set and the frame was padded to 60 bytes (RM Tables 5-331/332).
        Returns (end, pad_removed): board 2026-12-11/12 showed hardware subtracts the padding via inverted
        1's-complement addition when not fragmented and header-valid, leaving (~total & 0xffff) in RSUM."""
        if allow and self.ssa(hxs) & PAD_REMOVAL and self.n == 60 and ip_end < 60:
            return ip_end, True
        return self.n, False


M64 = (1 << 64) - 1
RETURN_HXS, END_PARSE = 0x3FE, 0x3FF
SP_CYCLE_LIMIT = 4096          # ASSUMED stand-in for FMPR_RPCLIM: a runaway sequence is refused


class SoftParser:
    """The soft parser (RM 5.9.4.2, 5.9.4.11, 5.9.4.12): sequences of 16-bit instructions in the parser's code RAM
    (FMan 0xC7000..0xC77FF, big-endian words, PC = word index), run as a Soft Sequence Attachment at the end of a
    hard HXS.  The RM does not document the instruction set; the encodings are those of NXP's soft-parser assembler
    (fmc, source/spa: fm_sp_private.h opcodes, fm_sp_assembler.y bit layouts; MIT licence) and their meaning is
    the assembler's syntax and the fmc code generator's use of them (FMCSPCreateCode.cpp):

    * WR0/WR1: 64-bit working registers; HB: header base (a frame offset), WO: window offset; the frame window is
      the 8 bytes at HB + WO, its bit 0 the most significant bit of the first byte;
    * loads assign, or with the "shift" (concat) bit shift the register left by the loaded width first;
    * Parse Array stores write the register's (or immediate's) low bytes, big-endian, into the byte range;
    * comparisons are unsigned and jump when true; a jump with the HXS bit (or to 0x3fe/0x3ff) leaves the
      sequence: 0x3fe returns to the hard HXS (its successor continues), 0x3ff ends the parse;
    * CLM ORs the attaching HXS's Line-up Enable Confirmation Mask into the LCV; OR_IV_LCV ORs an immediate.

    ASSUMED (not board-checked yet): working registers start at zero for each frame; the ones-complement add
    folds WR1's four 16-bit words and WR0 with end-around carry into WR0; the load-to-window hazards the fmc
    generator avoids with NOPs are not modelled; a load past the frame's end (Frame Truncation) is refused."""

    def __init__(self, code, params=bytes(64), cycle_limit=0):
        self.code = bytes(code)
        self.params = bytes(params)
        self.cycle_limit = cycle_limit

    def word(self, pc):
        if not 0 <= pc < len(self.code) // 2:
            raise ParserUnmodelled(f"soft parser PC {pc:#x} outside the code RAM")
        return int.from_bytes(self.code[2 * pc:2 * pc + 2], "big")

    def run(self, walk, hxs, pc, hb):
        ra, f = walk.ra, walk.f
        wr = [0, 0]
        wo = 0

        def iv(n):
            return sum(self.word(pc + 1 + k) << (16 * k) for k in range(n))

        def put(value, start, end):
            if start < 0 or end >= len(ra) or start > end:
                raise ParserUnmodelled(f"soft parser Parse Array store {start}..{end} out of range")
            n = end - start + 1
            ra[start:end + 1] = (value & ((1 << (8 * n)) - 1)).to_bytes(n, "big")

        def load(w, value, bits, concat):
            wr[w] = (((wr[w] << bits) | value) if concat else value) & M64

        limit = self.cycle_limit if self.cycle_limit else SP_CYCLE_LIMIT
        for _ in range(limit):
            if pc in (RETURN_HXS, END_PARSE):
                return ("return" if pc == RETURN_HXS else "end", hb)
            w = self.word(pc)
            nxt = pc + 1
            if w & 0x8000:                                   # 1SMM MMMM MNNN NNNW  load bits FW -> WR
                concat, end, n, r = w >> 14 & 1, w >> 7 & 0x7F, (w >> 1 & 0x3F) + 1, w & 1
                start = max(0, end - n + 1)                  # board 2026-12-12: negative start zero-pads high bits
                width = end - start + 1
                first, last = hb + wo + start // 8, hb + wo + end // 8
                if first < 0 or last >= len(f):
                    return ("trunc", hb)                     # board 2026-12-12: aborts SP + sets HXS truncation error
                window = int.from_bytes(f[first:last + 1], "big")
                value = window >> (7 - end % 8) & ((1 << width) - 1)
                load(r, value, n, concat)
            elif w & 0x4000:                                 # 01CC IIJJ JJJJ JJJJ  compare WR0 with IV
                op, size = w >> 12 & 3, (w >> 10 & 3) + 1
                value = iv(size)
                if (wr[0] == value, wr[0] != value, wr[0] > value, wr[0] < value)[op]:
                    nxt = w & 0x3FF
                else:
                    nxt = pc + 1 + size
            elif w & 0xF000 == 0x3000:                       # 0011 SJJJ JJJJ KKKW  load bytes RA -> WR
                concat, end, n, r = w >> 11 & 1, w >> 4 & 0x7F, (w >> 1 & 7) + 1, w & 1
                start = max(0, end - n + 1)                  # board 2026-12-12: negative start zero-pads high bytes
                if end >= len(ra):
                    raise ParserUnmodelled(f"soft parser Parse Array load {start}..{end} out of range")
                load(r, int.from_bytes(ra[start:end + 1], "big"), 8 * n, concat)
            elif w & 0xF800 == 0x2800:                       # 0010 1SSS TTTT TTTW  store WR -> RA
                n, end, r = (w >> 8 & 7) + 1, w >> 1 & 0x7F, w & 1
                put(wr[r], end - n + 1, end)
            elif w & 0xF800 == 0x1800:                       # jump (bit 10: to a hard HXS)
                target = w & 0x3FF
                if w & 0x400 or target in (RETURN_HXS, END_PARSE):
                    if target == RETURN_HXS:
                        return ("return", hb)
                    if target == END_PARSE:
                        return ("end", hb)
                    return ("hxs", target, hb)
                nxt = target
            elif w & 0xF800 == 0x1000:                       # 0001 0SJJ JJJJ KKKW  load bytes PA -> WR
                concat, end, n, r = w >> 10 & 1, w >> 4 & 0x3F, (w >> 1 & 7) + 1, w & 1
                start = max(0, end - n + 1)                  # board 2026-12-12: negative start zero-pads high bytes
                if end >= len(self.params):
                    raise ParserUnmodelled(f"soft parser parameter load {start}..{end} out of range")
                load(r, int.from_bytes(self.params[start:end + 1], "big"), 8 * n, concat)
            elif w & 0xF800 == 0x0800:                       # 0000 10SS STTT TTTT  store IV -> RA
                n, end = (w >> 7 & 0xF) + 1, w & 0x7F
                words = (n + 1) // 2
                put(iv(words), end - n + 1, end)
                nxt = pc + 1 + words
            elif w & 0xFF00 == 0x0700:
                wo = (wo + (w & 0xFF)) & 0xFF                # ASSUMED: WO is 8 bits
            elif w & 0xFF00 == 0x0600:
                wo = w & 0xFF
            elif w & 0xFE00 == 0x0200:                       # 0000 0010 SNNN NNNW  load bits IV -> WR
                concat, n, r = w >> 7 & 1, (w >> 1 & 0x3F) + 1, w & 1
                words = (n + 15) // 16
                load(r, iv(words) & ((1 << n) - 1), n, concat)
                nxt = pc + 1 + words
            elif w & 0xFF00 == 0x0100:                       # shift left / right by value - 1 + 1
                r, by = w & 1, (w >> 1 & 0x3F) + 1
                wr[r] = (wr[r] >> by) if w & 0x80 else (wr[r] << by) & M64
            elif w & 0xFFC0 == 0x00C0:                       # 0000 0000 11VI IFFW  bitwise WR op IV -> WR
                target, size, fn, src = w >> 5 & 1, (w >> 3 & 3) + 1, w >> 1 & 3, w & 1
                value = iv(size)
                wr[target] = (wr[src] | value, wr[src] & value, wr[src] ^ value, 0)[fn]
                nxt = pc + 1 + size
            elif w & 0xFFFC == 0x0080:                       # 0000 0000 1000 00AW  WO = / += WR
                r = w & 1
                wo = ((wo + wr[r]) if w & 2 else wr[r]) & 0xFF
            elif w & 0xFFF8 == 0x0078:                       # compare working registers, label in the next word
                op = w & 7
                a, b = wr
                if op <= 5 and (a == b, a != b, a > b, a < b, a >= b, a <= b)[op]:
                    nxt = self.word(pc + 1) & 0x3FF
                else:
                    nxt = pc + 2
            elif w & 0xFFF8 == 0x0070:                       # 0000 0000 0111 0FFW  WR0 op WR1 -> WR
                fn, r = w >> 1 & 3, w & 1
                wr[r] = (wr[0] | wr[1], wr[0] & wr[1], wr[0] ^ wr[1], 0)[fn]
            elif 0x50 <= w < 0x60:                           # 0000 0000 0101 SVOW  WR +/- IV -> WR (32-bit, keeps target[63:32], board 2026-12-12)
                size, target, sub, src = (w >> 3 & 1) + 1, w >> 2 & 1, w >> 1 & 1, w & 1
                value = iv(size)
                res = (wr[src] - value if sub else wr[src] + value) & 0xFFFFFFFF
                wr[target] = (wr[target] & ~0xFFFFFFFF) | res
                nxt = pc + 1 + size
            elif w & 0xFFF8 == 0x0048:                       # 0000 0000 0100 1VOL  WR(L) +/- WR(other) -> WR(V) (32-bit, keeps target[63:32], board 2026-12-12)
                target, sub, left = w >> 2 & 1, w >> 1 & 1, w & 1
                a, b = wr[left], wr[1 - left]
                res = (a - b if sub else a + b) & 0xFFFFFFFF
                wr[target] = (wr[target] & ~0xFFFFFFFF) | res
            elif w == 0x0044:                                # board 2026-12-12: jump to next EtherType HXS
                etype = int.from_bytes(ra[_ra(NXTHDR):_ra(NXTHDR) + 2], "big")
                if etype == 0x0800:
                    return ("hxs", IPV4_HXS, hb)
                if etype == 0x86DD:
                    return ("hxs", IPV6_HXS, hb)
                if etype < 0x0600 or etype in (0x8864, 0x8847, 0x8848):
                    raise ParserUnmodelled(f"soft parser next-EtherType jump to {etype:#06x}")
                return ("hxs", OTHER_L3_HXS, hb)
            elif w == 0x0045:                                # board 2026-12-12: jump to next IP protocol HXS
                proto = int.from_bytes(ra[_ra(NXTHDR):_ra(NXTHDR) + 2], "big") & 0xFF
                if proto == 6:
                    return ("hxs", TCP_HXS, hb)
                if proto == 17:
                    return ("hxs", UDP_HXS, hb)
                if proto in (4, 41, 47, 55, 50, 51, 132, 33):
                    raise ParserUnmodelled(f"soft parser next-IP-protocol jump to {proto}")
                return ("hxs", OTHER_L4_HXS, hb)
            elif w & 0xFFFE == 0x0042:
                walk.lcv = wr[w & 1] & 0xFFFFFFFF
            elif w & 0xFFFE == 0x0040:
                wr[w & 1] = walk.lcv
            elif w == 0x0008:                                # board 2026-12-12: CASE1_DJ_WR_to_WR (WR0[15:0] vs WR1[15:0], else DJ)
                nxt = self.word(pc + (1 if (wr[0] & 0xFFFF) == (wr[1] & 0xFFFF) else 2)) & 0x3FF
            elif w == 0x000C:                                # board 2026-12-12: CASE2_DC_WR_to_WR (WR0[15:0] vs WR1[15:0], WR1[31:16])
                v = wr[0] & 0xFFFF
                if v == (wr[1] & 0xFFFF):
                    nxt = self.word(pc + 1) & 0x3FF
                elif v == ((wr[1] >> 16) & 0xFFFF):
                    nxt = self.word(pc + 2) & 0x3FF
                else:
                    nxt = pc + 3
            elif w == 0x0010:                                # board 2026-12-12: CASE2_DJ_WR_to_WR (WR0[15:0] vs WR1[15:0], WR1[31:16], else DJ)
                v = wr[0] & 0xFFFF
                if v == (wr[1] & 0xFFFF):
                    nxt = self.word(pc + 1) & 0x3FF
                elif v == ((wr[1] >> 16) & 0xFFFF):
                    nxt = self.word(pc + 2) & 0x3FF
                else:
                    nxt = self.word(pc + 3) & 0x3FF
            elif 0x08 <= w < 0x40:
                raise ParserUnmodelled(f"soft parser case instruction {w:#06x}")
            elif w == 0x0006:                                # ones-complement add WR1 into WR0[0:15]; preserves WR0[16:63] (board 2026-12-11)
                total = (wr[0] & 0xFFFF) + sum(wr[1] >> s & 0xFFFF for s in (0, 16, 32, 48))
                while total >> 16:
                    total = (total & 0xFFFF) + (total >> 16)
                wr[0] = (wr[0] & ~0xFFFF) | total
            elif w & 0xFFFE == 0x0004:
                wr[w & 1] = 0
            elif w == 0x0003:
                walk.lcv |= iv(2)
                nxt = pc + 3
            elif w == 0x0002:
                hb, wo = hb + wo, 0
            elif w == 0x0001:
                walk.done(hxs)
            elif w != 0x0000:
                return ("isp", hb)                           # board 2026-12-12: invalid SP opcode sets ISP (0x40)
            pc = nxt
        if self.cycle_limit:
            return ("pte", hb)                               # board 2026-12-12: FMPR_RPCLIM sets PTE (0x80)
        raise ParserUnmodelled("soft parser cycle limit (PTE)")


def parse_array(frame, pr, fd_status=0, hxs=0, config=None, ctpid=CTPID_RESET, ic=None, nia=0, soft=None,
                length=None):
    """The parser with the Parse Array (RM 5.9.4.6) and soft sequences: as `parse`, plus `ic` (bytearray, the
    internal context's first 32 bytes, changed in place: Parse Array 0x30..0x4f), `nia` (the port's
    post-parse NIA, Parse Array 0x5d..0x5f) and `soft` (a SoftParser for attached sequences).  Returns
    (FD status, NxtHdrOffset, NIA).  ASSUMED: at the end of parsing the Parse Array's IC bytes go back to the IC
    and its NIA is the one the frame continues with.

    `length` (default len(frame)) is the frame's length when only its first bytes are in `frame`: the length
    checks use it, the headers must lie in `frame`, the sums cover what `frame` holds (board 2026-11-23: NXP v106's
    reassembled IPv6 frame, 1062 bytes of which 558 were in internal memory, was walked to UDP and its zero checksum
    flagged, FD status PHE | L4CV; ASSUMED: the sums, which that frame did not show)."""
    config = list(config or [0] * 32)
    for n in range(16):
        if config[2 * n] & SSA_EN and n not in (
                ETH_HXS, VLAN_HXS, IPV4_HXS, IPV6_HXS, OTHER_L3_HXS, TCP_HXS, UDP_HXS, OTHER_L4_HXS):
            raise ParserUnmodelled(f"soft sequence attached to unmodelled HXS {n}")
    if hxs not in (ETH_HXS, IPV4_HXS, IPV6_HXS, OTHER_L3_HXS, OTHER_L4_HXS):
        raise ParserUnmodelled(f"parser start at HXS {hxs} is not modelled")
    if fd_status & 0xF8:                                           # board 2026-12-12: prior parser error bypasses parser
        return fd_status, pr[NXTHDR_OFF], nia & 0xFFFFFF
    if pr[L2R:L4R + 1] != bytes(5):                                # board 2026-12-12: nonzero L2R/L3R/L4R bypasses parser
        return fd_status, (0 if pr[NXTHDR_OFF] == ABSENT else pr[NXTHDR_OFF]), nia & 0xFFFFFF
    walk = _Walk(frame, pr, fd_status, config, ctpid, ic, nia, soft, length)
    try:
        if hxs == ETH_HXS:
            walk.ethernet()
        elif hxs == IPV4_HXS:
            walk.ipv4(0)
        elif hxs == IPV6_HXS:
            walk.ipv6(0)
        elif hxs == OTHER_L3_HXS:
            walk.done(OTHER_L3_HXS)
            walk.soft(OTHER_L3_HXS, 0)
        else:
            walk.done(OTHER_L4_HXS)
            walk.soft(OTHER_L4_HXS, 0)
    except IndexError:
        raise ParserUnmodelled(f"a header beyond the {len(frame)} readable bytes of a {walk.n}-byte frame") from None
    walk.ra[0x17] = walk.cplan
    pr[0:LCV] = walk.ra[0x10:0x1C]
    pr[LCV:LCV + 4] = walk.lcv.to_bytes(4, "big")
    pr[0x10:0x20] = walk.ra[0x20:0x30]
    if ic is not None:
        walk.ra[0x3C:0x40] = walk.status.to_bytes(4, "big")
        ic[0:0x20] = walk.ra[0x30:0x50]
    return walk.status, walk.end, int.from_bytes(walk.ra[0x5D:0x60], "big")


def parse(frame, pr, fd_status=0, hxs=0, config=None, ctpid=CTPID_RESET):
    """Run the hard parser from HXS `hxs` (0: Ethernet) over `frame` (from its first byte, which is
    also offset 0 of the internal buffer here).  `pr` is the 32-byte Parse Result BMI initialised
    (bytearray, changed in place); `config` the port's 32-word Header Examination Configuration (default
    all zeros), `ctpid` its FMPR_PxCTPID.  Returns (FD status, NxtHdrOffset).  No soft sequences."""
    config = list(config or [0] * 32)
    for n in range(16):
        if config[2 * n] & SSA_EN:
            raise ParserUnmodelled(f"soft sequence attached to HXS {n} (no soft parser code given)")
    status, end, _ = parse_array(frame, pr, fd_status, hxs, config, ctpid)
    return status, end
