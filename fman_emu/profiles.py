"""Board profiles describing the peripherals and port population around an LS1046A FMan.

The emulator does not assume a particular board: `Board`, `Ls1046a`, `EmuBoard` and
`Fman` (unless given an explicit `ports` map) require a `BoardProfile` or the name of a
built-in profile.  Currently one profile is shipped in-repo: `mono-gateway-dk`
(Mono Gateway DK, LS1046A).
"""
from dataclasses import dataclass
from typing import Mapping


# Every FMan port in the LS1046A silicon register map, populated MAC or not:
# Rx 0x08..0x11, Tx 0x28..0x31, offline/host-command 0x02..0x07.
ALL_LS1046A_PORTS = {
    **{pid: "rx" for pid in range(0x08, 0x12)},
    **{pid: "tx" for pid in range(0x28, 0x32)},
    **{pid: "oh" for pid in range(0x02, 0x08)},
}


@dataclass(frozen=True)
class BoardProfile:
    """Hardware configuration of a specific LS1046A board."""

    name: str
    description: str
    # FMan ports populated on this board (for standalone hw.Fman) and all SoC ports (for soc.Ls1046a).
    ports: Mapping[int, str]
    soc_ports: Mapping[int, str]
    # CPU/DMA-visible DDR banks: ((physical_base, size_bytes), ...).
    ddr_banks: tuple[tuple[int, int], ...]
    # Populated mEMACs: name -> FMan offset, and name -> Rx PortID.
    macs: Mapping[str, int]
    rx_port_ids: Mapping[str, int]
    # SFP/SFP+ cages: MAC names and SerDes1 lane indices per cage.
    cage_macs: tuple[str, ...]
    cage_lanes: tuple[int, ...]
    # External MDIO (EMI2) PHYs: MAC name -> MDIO address.
    phy_addresses: Mapping[str, int]
    # Logical wire ports for Ls1046a.wire_in: wire_name -> (mac_name, mac_number, cage_index_or_None).
    lab_ports: Mapping[str, tuple[str, int, int | None]]
    # GPIO3 cage signals (bit masks, big-endian pin n = 1 << (31 - n)) and boot/reset register states.
    tx_gate: tuple[int, ...]
    mod_abs: tuple[int, ...]
    rx_los: tuple[int, ...]
    cage_led_pins: tuple[tuple[int, int], ...]
    gpdir_boot: int
    gpdat_boot: int
    gpdir_reset: int
    # SerDes1 boot snapshot and per-cage protocol routing masks/values.
    serdes_regs: Mapping[int, int]
    serdes_boot_lane: Mapping[str, int]
    pccr8_route: tuple[tuple[int, int], ...]
    pccrb_route: tuple[tuple[int, int], ...]
    # Misc SoC/board boot defaults.
    altcbar: int
    rcwcr5: int
    i2c_ibfd: int
    sfp_mux_int: int
    has_retimer: bool
    emi2_cfg: int
    emi2_cfg_cold: int


# Mono Gateway DK (LS1046A):
#   MAC2 (Rx 0x09, EMI2 PHY 2), MAC5 (0x0c, PHY 0), MAC6 (0x0d, PHY 1) at 1G;
#   MAC9 (0x10, left SFP+ cage 0, SerDes1 lane D), MAC10 (0x11, right cage 1, lane C) at 10G;
#   six offline/host-command ports 0x02..0x07 (Linux qoriq-fman3-0-6oh.dtsi).
MONO_GATEWAY_DK = BoardProfile(
    name="mono-gateway-dk",
    description="Mono Gateway DK (LS1046A, SerDes1 0x1133, 2x SFP+ cages, 3x GPY115C PHYs, DS100DF410 retimer)",
    ports={
        0x09: "rx", 0x0C: "rx", 0x0D: "rx", 0x10: "rx", 0x11: "rx",
        0x29: "tx", 0x2C: "tx", 0x2D: "tx", 0x30: "tx", 0x31: "tx",
        **{pid: "oh" for pid in range(0x02, 0x08)},
    },
    soc_ports=ALL_LS1046A_PORTS,
    ddr_banks=((0x0_8000_0000, 2 << 30), (0x8_8000_0000, 6 << 30)),
    macs={"MAC2": 0xE2000, "MAC5": 0xE8000, "MAC6": 0xEA000, "MAC9": 0xF0000, "MAC10": 0xF2000},
    rx_port_ids={"MAC2": 0x09, "MAC5": 0x0C, "MAC6": 0x0D, "MAC9": 0x10, "MAC10": 0x11},
    cage_macs=("MAC9", "MAC10"),
    cage_lanes=(3, 2),                                       # SerDes1 lane D (3), lane C (2)
    phy_addresses={"MAC5": 0, "MAC6": 1, "MAC2": 2},         # GPY115C on EMI2
    lab_ports={"lan": ("MAC9", 9, 0)},                       # left SFP+ cage
    tx_gate=(0x00020000, 0x00040000),                        # 1 = transmitter enabled
    mod_abs=(0x00080000, 0x00200000),                        # 1 = absent
    rx_los=(0x00100000, 0x00400000),                         # 1 = loss of signal
    cage_led_pins=((0x00004000, 0x00002000), (0x00010000, 0x00008000)),
    gpdir_boot=0x2207E4A0,                                   # as U-Boot leaves GPIO3
    gpdat_boot=0xB18009E0,
    gpdir_reset=0x00000000,                                  # as EDK2 leaves GPIO3: every pin an input
    serdes_regs={0x220: 0x11000000, 0x22C: 0x21000000, 0x024: 0x20860008},
    serdes_boot_lane={
        "GCR0": 0x33651500,                                  # BOARD
        "GCR1": 0x00000019, "RECR0": 0x1000045F, "TECR0": 0x10233007,   # board 2026-12-12 (lanes 2 & 3)
        "TTLCR0": 0x00000400,                                # board 2026-12-12
        "SGMII_CR0": 0x80000000, "SGMII_CR1": 0x0000003F,    # board 2026-12-12 (lanes 2 & 3)
    },
    pccr8_route=((0x00070000, 0x00010000), (0x00700000, 0x00100000)),
    pccrb_route=((0x07000000, 0x01000000), (0x70000000, 0x20000000)),
    altcbar=0,
    rcwcr5=0x11335A06,
    i2c_ibfd=0x3E,
    sfp_mux_int=0x3,
    has_retimer=True,
    emi2_cfg=0x00801448,
    emi2_cfg_cold=0x00800008,
)

PROFILES = {MONO_GATEWAY_DK.name: MONO_GATEWAY_DK}


def list_profiles():
    """Return the sorted names of the built-in board profiles."""
    return sorted(PROFILES)


def get_profile(profile):
    """Resolve a profile name or `BoardProfile` instance; `None` or unknown names raise."""
    if profile is None:
        names = ", ".join(repr(n) for n in list_profiles())
        raise TypeError(f"a board profile is required (available: {names})")
    if isinstance(profile, BoardProfile):
        return profile
    if isinstance(profile, str) and profile in PROFILES:
        return PROFILES[profile]
    names = ", ".join(repr(n) for n in list_profiles())
    raise ValueError(f"unknown board profile {profile!r} (available: {names})")
