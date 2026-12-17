# FMan checksum packet lifecycle

This report combines the LS1046A DPAA programming model, the decoded Controller firmware, and the FHW-221/FHW-222 live-hardware experiments. FMan has several checksum paths. They share frame metadata and fixed datapaths, but they are not one instruction engine used at every stage.

## Ownership by stage

| packet stage | implementation | checksum responsibility |
|---|---|---|
| Rx or Offline BMI ingestion | fixed BMI hardware | forms a bulk ones-complement sum over the frame; CSI and receive chopping exclude configured tail bytes |
| hard parsing and validation | fixed Parser HXS hardware | removes pre-L4 header contributions, adds the TCP/UDP pseudoheader, validates IPv4 and L4 checksums, and writes Parse Result plus FD status |
| header manipulation or Controller checksum command | FMan Controller firmware using fixed checksum and DMA datapaths | generates, repairs, or incrementally adjusts IPv4/TCP/UDP checksums while manipulating headers or processing a full fetched frame |
| Tx checksum insertion | fixed Tx BMI hardware | uses FD RPD/DTC and Parse Result offsets to generate IPv4 and TCP/UDP checksums before transmission |

QMI and QMan transport frame descriptors, while BMan manages buffer pools; none calculates packet checksums. ARM software selects the path through the FD, optional prepended Internal Context or supplied Parse Result, and header-manipulation descriptors. BMI, Parser, and the FMan Controller then perform the data-plane work.

## Data flow between the mechanisms

```text
receive bytes -> Rx BMI gross sum -> Parse Result Running Sum
                                      |
                                      v
                              hard Parser validation
                                      |
                                      v
                         Parse Result types/offsets/syndrome

frame bytes -> Controller csum.init/setup/accum/result
                                      |
                                      v
                         firmware header generation/repair

FD RPD/DTC + Parse Result offsets -> Tx BMI checksum insertion
```

Only the first arrow is an automatic checksum-state handoff: Rx BMI writes the gross sum that the hard Parser consumes. The Controller accumulator is separate. Controller firmware must explicitly submit bytes and explicitly use the returned sum. Tx BMI consumes packet metadata and frame bytes, not the Controller accumulator. A Controller or header-manipulation path that has already generated the transport checksum clears or avoids `DTC` so Tx BMI does not repeat the operation.

## Receive validation

Rx BMI calculates a bulk one's-complement sum while bringing the frame into FMan memory. `FMBM_RFED[CSI]` excludes zero through sixteen tail bytes; bytes removed by `CFED` are excluded in addition. For L4 validation, BMI must remove the Ethernet FCS from the running sum.

The hard Parser carries that value in the Parse Array Running Sum field. Each successfully parsed header before L4 is subtracted. For TCP or UDP the Parser adds the IP pseudoheader. A final value of `0xffff` is valid. IPv4 HXS separately validates the IPv4 header checksum. TCP/UDP validation updates L4R and sets FD status `L4CV`; `DCL4C=1` disables it. IPv4 UDP checksum zero means no validation, whereas IPv6 UDP checksum zero is an error.

An Offline port can either consume a gross sum supplied in prepended Internal Context (`RPD=1`) when only the header is fetched, or have Offline BMI fetch the full frame and calculate the gross sum itself. `FMBM_OFED[CSI]` controls tail exclusion for the latter path.

## Controller generation and repair

The Controller-visible checksum sequence is:

```text
csum.init
for each contribution:
    csum.setup
    csum.accum range, frame_address, byte_offset   # direct range
    csum.accum24 range, frame_address, byte_offset # mode-24 side path
    csum.accum.fixed encoded_length, frame_address, byte_offset # fixed 2..64-byte contribution
csum.result destination
```

FHW-221 proves that direct accumulation reads `(range | 1) + 1` bytes as complete big-endian 16-bit words from a byte-granular current-frame coordinate. FHW-223 proves that the instruction's low eleven bits add an unsigned byte displacement to the address register. FHW-222 proves that setup is required for each contribution and that repeated setup preserves the running sum. The returned value is folded but not complemented.

FHW-226 proves that each contribution also advances a second controller-local state exposed by `crc16.result`: raw reflected CRC-16/CCITT with right-shifting polynomial `0x8408`, prior result as state, and no final XOR. All 558 reconstructed transitions match. In modes 0 and 24 the Internet checksum consumes `(range|1)+1` bytes while CRC consumes exactly `range+1`; six even ranges in both modes establish odd CRC lengths. The fixed form feeds 1/1/4/8/16/32/48/64 bytes to CRC versus 2/2/4/8/16/32/48/64 to the Internet checksum; all four encodings of each low-three-bit selector have the same CRC behavior. `crc16.init` resets CRC to zero without changing the Internet sum; `csum.init` resets only the Internet sum. FHW-258 identifies the formerly neutral unit-16 operation as `unit.arg1`: it latches a current-frame destination without changing either accumulator.

The firmware contains 24 initializations, 33 setups, 18 direct range submissions, and 21 result transfers. The linear region after every setup contains a checksum instruction before the next setup: 18 first reach direct mode-0 ranges, 13 reach mode-24 ranges, and 2 reach mode-56 geometry-selected contributions. 13 intervals contain `unit.arg1` first. In 4 paths, setup precedes `csum.init`; setup therefore prepares a contribution path rather than initializing the running sum itself. In all 4 of these paths, mode 24 is the only checksum instruction between `csum.init` and `csum.result`.

One additional exact setup word, `csum.setup.rev` (`6fe0fc06`), occurs in a
frame-header movement path. It makes the following mode-24 contribution walk
backward from the source and latched destination endpoints. Four hardware
lengths establish `dst[-i] = src[-i]`, descending checksum consumption with
the normal complete-word rule, and descending CRC consumption over exactly
`range + 1` bytes.

8 results are followed by a halfword write to header offset 10, the IPv4 checksum field. Other sites feed incremental TCP/UDP adjustment and context-selected frame paths. FHW-223 proves that ordinary DMA does not feed the checksum accumulator. FHW-258 proves that mode 24 combines arithmetic with a byte-exact current-frame copy when `unit.arg1` has selected its destination; mode 0 performs the arithmetic without that copy.

The documented FMan-v3 HMCD opcode `0x14` calculates a complete TCP/UDP checksum on an Offline port. It requires the full frame, Parser execution with `DCL4C=1`, unchanged headers between parsing and the command, and placement as the first HM command. It clears the shared DTC/DCL4C FD bit so Tx BMI does not calculate the checksum again. Local IPv4, TCP/UDP, IPv6, and IP-header-replace HM commands instead perform checksum repair together with their field changes; changes that invalidate offsets require Parse After Header Manipulation.

## Transmit generation

The ordinary Tx path is fixed BMI hardware. ARM software or an earlier DPAA stage prepends Parse Result and sets FD `RPD` and `DTC`. Tx BMI uses the L3/L4 types and byte offsets to update one IPv4 header and one TCP or UDP checksum. It rejects tunnels and malformed or out-of-range layouts; L4 offset must be below `0xf0`, and the L4-to-L3 offset difference must be even. The Controller HMCD path is the FMan-v3 alternative when the checksum is generated before Tx rather than by Tx BMI.

## Other DPAA components

| component | relationship to packet checksum |
|---|---|
| Ethernet MAC | validates or generates Ethernet FCS, a separate CRC; whether FCS bytes are present determines what BMI must exclude from the Internet-checksum running sum |
| FMan DMA and internal buffers | make frame bytes available to BMI, Parser, and Controller; ordinary DMA does not alter Controller checksum state; mode 24 reads an explicit current-frame range, while mode 56 uses an encoded contribution-geometry selector |
| KeyGen and Policer | consume Parse Result fields and offsets after Parser; they do not update the checksum running sum |
| QMI and QMan | transport and enqueue the FD; FD command/status selects or reports checksum work, but QMI/QMan do not perform the checksum arithmetic |
| BMan | manages external buffer pools; it neither interprets Parse Result nor calculates packet checksums |
| ARM software | programs CSI/CFED, Parser configuration, FD RPD/DCL4C/DTC, prepended Internal Context, and HM descriptors; it chooses the hardware path and must keep Parse Result offsets consistent with header changes |

## Static setup-site classification

| setup | contribution | distance | init between | copy destination set | result before next setup |
|---:|---|---:|---:|---:|---:|
| `0x01bb` | direct-frame-range at `0x01bc` (`0x400c5000`) | 1 | 0 | 0 | `0x01bd` |
| `0x0805` | direct-frame-range at `0x0806` (`0x4012e000`) | 1 | 0 | 0 | `0x0807` |
| `0x1a8b` | direct-frame-range at `0x1a8c` (`0x40091800`) | 1 | 0 | 0 | `0x1a8d` |
| `0x1b3d` | direct-frame-range at `0x1b3e` (`0x40003800`) | 1 | 0 | 0 | `0x1b3f` |
| `0x1d5c` | direct-frame-range at `0x1d5d` (`0x40083800`) | 1 | 0 | 0 | `0x1d71` |
| `0x1ec3` | direct-frame-range at `0x1ec4` (`0x40052000`) | 1 | 0 | 0 | `0x1efb` |
| `0x2335` | mode56-fixed-length at `0x233b` (`0x47071800`) | 6 | 0 | 1 | `-` |
| `0x2572` | direct-frame-range at `0x2574` (`0x40032008`) | 2 | 0 | 0 | `0x2575` |
| `0x2576` | mode24-frame-range at `0x257a` (`0x43032000`) | 4 | 1 | 1 | `0x257b` |
| `0x2580` | direct-frame-range at `0x2582` (`0x40032008`) | 2 | 0 | 0 | `0x2583` |
| `0x2584` | mode24-frame-range at `0x2588` (`0x43032000`) | 4 | 1 | 1 | `0x2589` |
| `0x258f` | direct-frame-range at `0x2591` (`0x40032018`) | 2 | 0 | 0 | `0x2592` |
| `0x2593` | mode24-frame-range at `0x2597` (`0x43032000`) | 4 | 1 | 1 | `0x2598` |
| `0x25fd` | direct-frame-range at `0x25ff` (`0x40000800`) | 2 | 0 | 0 | `0x2610` |
| `0x2696` | mode24-frame-range at `0x2699` (`0x43062800`) | 3 | 0 | 1 | `-` |
| `0x26a1` | mode24-frame-range at `0x26a2` (`0x43062800`) | 1 | 0 | 0 | `-` |
| `0x26f3` | mode24-frame-range at `0x271f` (`0x43033000`) | 44 | 0 | 1 | `-` |
| `0x2768` | mode24-frame-range at `0x276b` (`0x43030800`) | 3 | 0 | 1 | `-` |
| `0x27b1` | mode24-frame-range at `0x27b2` (`0x43010000`) | 1 | 0 | 0 | `-` |
| `0x27be` | direct-frame-range at `0x27bf` (`0x40017800`) | 1 | 0 | 0 | `0x27c0` |
| `0x2806` | direct-frame-range at `0x2807` (`0x40013000`) | 1 | 0 | 0 | `0x2808` |
| `0x2810` | direct-frame-range at `0x2811` (`0x40012800`) | 1 | 0 | 0 | `0x281a` |
| `0x2851` | direct-frame-range at `0x2853` (`0x40012800`) | 2 | 0 | 0 | `-` |
| `0x2857` | direct-frame-range at `0x2858` (`0x40072800`) | 1 | 0 | 0 | `0x2859` |
| `0x2861` | direct-frame-range at `0x2862` (`0x40070800`) | 1 | 0 | 0 | `0x286b` |
| `0x288e` | mode24-frame-range at `0x2891` (`0x43001000`) | 3 | 0 | 1 | `-` |
| `0x28dd` | mode24-frame-range at `0x28e1` (`0x430c0800`) | 4 | 0 | 1 | `-` |
| `0x28fa` | direct-frame-range at `0x28fb` (`0x40030008`) | 1 | 0 | 0 | `0x2909` |
| `0x2948` | direct-frame-range at `0x2949` (`0x40030008`) | 1 | 0 | 0 | `0x294a` |
| `0x296d` | mode24-frame-range at `0x2972` (`0x430c0800`) | 5 | 1 | 1 | `0x2973` |
| `0x2ea2` | mode24-frame-range at `0x2ea5` (`0x43030000`) | 3 | 0 | 1 | `-` |
| `0x2eb3` | mode24-frame-range at `0x2eb6` (`0x43030000`) | 3 | 0 | 1 | `-` |
| `0x2f0a` | mode56-fixed-length at `0x2f0e` (`0x47071800`) | 4 | 0 | 1 | `-` |

## Evidence boundaries

The bulk BMI and hard-Parser algorithms are architectural facts from the LS1046A DPAA manual and are independently exercised by FHW-223/FHW-224. The Controller equations are LS1046A execution results. Setup-to-contribution entries are linear-region associations; the 44-word case at setup `0x26f3` crosses conditional control flow and is especially tentative. MURAM accesses through ordinary registers are confirmed to use the low 24 bits with signed 11-bit offsets.

Manual source anchors: `references/text/ls1046a-dpaa-reference-manual.txt` lines 28274-28279, 28484-28490, 30041-30043, 32169-32183, 36177-36187, 38125-38183, 46298-46303, 47084-47095, 47580-47670, 55303-55306, 56713-56718, 57228-57403, 57572-57617, and 57943-57967.
