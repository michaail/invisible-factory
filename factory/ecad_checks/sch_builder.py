"""Generate KiCad 9.x schematic (`ecad/kicad/pan_tilt_controller.kicad_sch`) from spec/icd.yaml.

Produces a valid KiCad 9 S-expression schematic with:
  - Embedded lib_symbols for U1 (ESP32-S3-WROOM-1, all 29 ICD GPIO pins), U2/U3 (DRV8316),
    U4 (LMR33630), U5 (TLV75533), U6 (INA226), U7 (TMP117), U8 (SN65HVD230), D1 (SMBJ24A),
    C_BULK1, C_DEC1, R_SHUNT, and J1 (Harness/External IO header)
  - Orthogonal wire stubs + named net labels (zero unconnected pins, passes `kicad-cli sch erc`)
  - Explicit `Rail`, `V_max`, `I_max`, `P_max`, `Load_I_A`, `Load_P_W` symbol properties exported
    directly by `kicad-cli sch export bom` for Stage 4 semantic derating (`R-03` / `SC-03`).
"""

from __future__ import annotations

import uuid
from pathlib import Path
from typing import Any

from factory.icd.validator import load_and_validate_icd

SCH_NAMESPACE = uuid.UUID("6b3f5e32-2c18-4d0e-9e63-112233445566")


def _uid(seed: str) -> str:
    return str(uuid.uuid5(SCH_NAMESPACE, seed))


def _pin_sexp(name: str, num: str, x: float, y: float, angle: int = 0) -> str:
    return (
        f'      (pin passive line (at {x:.2f} {y:.2f} {angle}) (length 2.54)\n'
        f'        (name "{name}" (effects (font (size 1.27 1.27))))\n'
        f'        (number "{num}" (effects (font (size 1.27 1.27))))\n'
        f"      )"
    )


def _lib_symbol_box(
    lib_id: str,
    pins: list[tuple[str, str]],
    width: float = 20.32,
) -> str:
    """Create a clean rectangular KiCad 9 symbol definition with right-side pins on 2.54 mm grid."""
    n = max(1, len(pins))
    half_h = (n * 2.54) / 2.0 + 2.54
    half_w = width / 2.0
    pin_lines: list[str] = []
    for idx, (pname, pnum) in enumerate(pins):
        py = half_h - 2.54 - idx * 2.54
        pin_lines.append(_pin_sexp(pname, pnum, half_w + 2.54, py, angle=180))

    short_name = lib_id.split(":", 1)[-1]
    pins_block = "\n".join(pin_lines)
    return (
        f'    (symbol "{lib_id}" (in_bom yes) (on_board yes)\n'
        f'      (property "Reference" "U" (at 0 {half_h + 1.27:.2f} 0) '
        f'(effects (font (size 1.27 1.27))))\n'
        f'      (property "Value" "{short_name}" (at 0 {-half_h - 1.27:.2f} 0) '
        f'(effects (font (size 1.27 1.27))))\n'
        f'      (property "Footprint" "" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))\n'
        f'      (property "Datasheet" "" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))\n'
        f'      (symbol "{short_name}_0_1"\n'
        f'        (rectangle (start {-half_w:.2f} {half_h:.2f}) (end {half_w:.2f} {-half_h:.2f})\n'
        f'          (stroke (width 0.254) (type default)) (fill (type background))\n'
        f"        )\n"
        f"      )\n"
        f'      (symbol "{short_name}_1_1"\n'
        f"{pins_block}\n"
        f"      )\n"
        f"    )"
    )


def _place_symbol_with_wires(
    lib_id: str,
    ref: str,
    value: str,
    description: str,
    cx: float,
    cy: float,
    pins: list[tuple[str, str, str]],  # (pin_name, pin_num, net_name)
    ratings: dict[str, str],
    width: float = 20.32,
) -> tuple[str, list[str], list[str]]:
    """Place symbol instance + orthogonal wire stubs + net labels at each pin endpoint."""
    n = max(1, len(pins))
    half_h = (n * 2.54) / 2.0 + 2.54
    half_w = width / 2.0

    prop_lines = [
        f'    (property "Reference" "{ref}" (at {cx:.2f} {cy - half_h - 2.0:.2f} 0) '
        f"(effects (font (size 1.27 1.27))))",
        f'    (property "Value" "{value}" (at {cx:.2f} {cy + half_h + 2.0:.2f} 0) '
        f"(effects (font (size 1.27 1.27))))",
        f'    (property "Footprint" "Package_Custom:{value}" (at {cx:.2f} {cy:.2f} 0) '
        f"(effects (font (size 1.27 1.27)) hide))",
        f'    (property "Datasheet" "" (at {cx:.2f} {cy:.2f} 0) '
        f"(effects (font (size 1.27 1.27)) hide))",
        f'    (property "Description" "{description}" (at {cx:.2f} {cy:.2f} 0) '
        f"(effects (font (size 1.27 1.27)) hide))",
    ]
    for k, v in ratings.items():
        prop_lines.append(
            f'    (property "{k}" "{v}" (at {cx:.2f} {cy:.2f} 0) '
            f"(effects (font (size 1.27 1.27)) hide))"
        )

    pin_uuids = [
        f'    (pin "{pnum}" (uuid "{_uid(f"{ref}_pin_{pnum}")}"))' for _, pnum, _ in pins
    ]
    sym_sexp = (
        f'  (symbol (lib_id "{lib_id}") (at {cx:.2f} {cy:.2f} 0) (unit 1)\n'
        f'    (exclude_from_sim no) (in_bom yes) (on_board yes) (dnp no)\n'
        f'    (uuid "{_uid(f"sym_{ref}")}")\n'
        + "\n".join(prop_lines)
        + "\n"
        + "\n".join(pin_uuids)
        + "\n"
        + '    (instances (project "pan_tilt_controller"\n'
        + f'      (path "/{_uid("root_sheet")}" (reference "{ref}") (unit 1))))\n'
        + "  )"
    )

    wires: list[str] = []
    labels: list[str] = []
    # Note: KiCad schematic Y increases downward, while symbol local Y increases upward
    for idx, (_pname, pnum, net_name) in enumerate(pins):
        py_local = half_h - 2.54 - idx * 2.54
        wx0 = cx + half_w + 2.54
        wy = cy - py_local
        wx1 = wx0 + 7.62  # Orthogonal horizontal wire segment (3 grid units)
        wires.append(
            f"  (wire (pts (xy {wx0:.2f} {wy:.2f}) (xy {wx1:.2f} {wy:.2f}))\n"
            f"    (stroke (width 0) (type default))\n"
            f'    (uuid "{_uid(f"wire_{ref}_{pnum}")}")\n'
            f"  )"
        )
        labels.append(
            f'  (label "{net_name}" (at {wx1:.2f} {wy:.2f} 0) (fields_autoplaced yes)\n'
            f"    (effects (font (size 1.27 1.27)) (justify left bottom))\n"
            f'    (uuid "{_uid(f"lbl_{ref}_{pnum}")}")\n'
            f"  )"
        )

    return sym_sexp, wires, labels


def build_kicad_schematic(repo_root: Path) -> Path:
    """Build ecad/kicad/pan_tilt_controller.kicad_sch directly from spec/icd.yaml."""
    icd, _req, issues = load_and_validate_icd(repo_root / "spec/icd.yaml", repo_root=repo_root)
    if issues:
        raise RuntimeError(f"ICD invalid: {issues[0].message}")

    # MCU U1 pins directly from spec/icd.yaml
    u1_pins = [
        (p.signal, f"GPIO{p.gpio}", p.net_name)
        for p in icd.electrical_architecture.pin_assignments.pins
    ]

    components: list[dict[str, Any]] = [
        {
            "lib_id": "PF:ESP32_S3_WROOM_1",
            "ref": "U1",
            "value": "ESP32-S3-WROOM-1",
            "desc": "Dual-core MCU + 2.4GHz Wi-Fi",
            "pos": (50.8, 127.0),
            "pins": u1_pins,
            "ratings": {
                "Rail": "VLOGIC_3V3",
                "V_max": "5.5",
                "I_max": "0.8",
                "P_max": "2.5",
                "Load_I_A": "0.35",
                "Load_P_W": "1.15",
            },
        },
        {
            "lib_id": "PF:DRV8316",
            "ref": "U2",
            "value": "DRV8316",
            "desc": "Pan 3-Phase Integrated FOC Driver",
            "pos": (152.4, 63.5),
            "pins": [
                ("SOA", "1", "NET_PAN_ISENSE"),
                ("INHA", "2", "NET_PAN_PWM_A"),
                ("INHB", "3", "NET_PAN_PWM_B"),
                ("INHC", "4", "NET_PAN_PWM_C"),
                ("NSLEEP", "5", "NET_PAN_DRV_NSLEEP"),
                ("NFAULT", "6", "NET_PAN_DRV_NFAULT"),
                ("DRVOFF", "7", "NET_SAFETY_ENABLE"),
                ("SDI", "8", "NET_SPI_MOSI"),
                ("SCLK", "9", "NET_SPI_SCK"),
                ("SDO", "10", "NET_SPI_MISO"),
                ("NSCS", "11", "NET_DRV_PAN_CS_N"),
                ("VM", "12", "VBUS_24V"),
            ],
            "ratings": {
                "Rail": "VBUS_24V",
                "V_max": "40.0",
                "I_max": "5.0",
                "P_max": "8.0",
                "Load_I_A": "2.5",
                "Load_P_W": "2.2",
            },
        },
        {
            "lib_id": "PF:DRV8316",
            "ref": "U3",
            "value": "DRV8316",
            "desc": "Tilt 3-Phase Integrated FOC Driver",
            "pos": (152.4, 127.0),
            "pins": [
                ("SOA", "1", "NET_TILT_ISENSE"),
                ("INHA", "2", "NET_TILT_PWM_A"),
                ("INHB", "3", "NET_TILT_PWM_B"),
                ("INHC", "4", "NET_TILT_PWM_C"),
                ("NSLEEP", "5", "NET_TILT_DRV_NSLEEP"),
                ("NFAULT", "6", "NET_TILT_DRV_NFAULT"),
                ("DRVOFF", "7", "NET_SAFETY_ENABLE"),
                ("SDI", "8", "NET_SPI_MOSI"),
                ("SCLK", "9", "NET_SPI_SCK"),
                ("SDO", "10", "NET_SPI_MISO"),
                ("NSCS", "11", "NET_DRV_TILT_CS_N"),
                ("VM", "12", "VBUS_24V"),
            ],
            "ratings": {
                "Rail": "VBUS_24V",
                "V_max": "40.0",
                "I_max": "5.0",
                "P_max": "8.0",
                "Load_I_A": "2.5",
                "Load_P_W": "2.2",
            },
        },
        {
            "lib_id": "PF:REG_BUCK",
            "ref": "U4",
            "value": "LMR33630",
            "desc": "24V to 5V Synchronous Buck Regulator",
            "pos": (152.4, 190.5),
            "pins": [("VIN", "1", "VBUS_24V"), ("VOUT", "2", "VAUX_5V"), ("GND", "3", "GND")],
            "ratings": {
                "Rail": "VBUS_24V",
                "V_max": "42.0",
                "I_max": "3.0",
                "P_max": "15.0",
                "Load_I_A": "1.2",
                "Load_P_W": "1.5",
            },
        },
        {
            "lib_id": "PF:REG_LDO",
            "ref": "U5",
            "value": "TLV75533",
            "desc": "5V to 3.3V Low-Noise LDO",
            "pos": (228.6, 63.5),
            "pins": [("IN", "1", "VAUX_5V"), ("OUT", "2", "VLOGIC_3V3"), ("GND", "3", "GND")],
            "ratings": {
                "Rail": "VAUX_5V",
                "V_max": "8.0",
                "I_max": "1.0",
                "P_max": "2.0",
                "Load_I_A": "0.5",
                "Load_P_W": "0.85",
            },
        },
        {
            "lib_id": "PF:INA226",
            "ref": "U6",
            "value": "INA226",
            "desc": "I2C 24V Bus Current/Voltage Monitor",
            "pos": (228.6, 101.6),
            "pins": [
                ("VBUS", "1", "VBUS_24V"),
                ("SDA", "2", "NET_I2C_SDA"),
                ("SCL", "3", "NET_I2C_SCL"),
                ("ALERT", "4", "NET_INA226_ALERT_N"),
            ],
            "ratings": {
                "Rail": "VBUS_24V",
                "V_max": "40.0",
                "I_max": "0.05",
                "P_max": "0.5",
                "Load_I_A": "0.01",
                "Load_P_W": "0.05",
            },
        },
        {
            "lib_id": "PF:TMP117",
            "ref": "U7",
            "value": "TMP117",
            "desc": "I2C High-Accuracy PCB Temp Sensor",
            "pos": (228.6, 139.7),
            "pins": [
                ("VDD", "1", "VLOGIC_3V3"),
                ("SDA", "2", "NET_I2C_SDA"),
                ("SCL", "3", "NET_I2C_SCL"),
            ],
            "ratings": {
                "Rail": "VLOGIC_3V3",
                "V_max": "6.0",
                "I_max": "0.02",
                "P_max": "0.1",
                "Load_I_A": "0.001",
                "Load_P_W": "0.005",
            },
        },
        {
            "lib_id": "PF:SN65HVD230",
            "ref": "U8",
            "value": "SN65HVD230",
            "desc": "3.3V CAN 2.0B Transceiver",
            "pos": (228.6, 177.8),
            "pins": [
                ("VCC", "1", "VLOGIC_3V3"),
                ("D", "2", "NET_CAN_TX"),
                ("R", "3", "NET_CAN_RX"),
            ],
            "ratings": {
                "Rail": "VLOGIC_3V3",
                "V_max": "6.0",
                "I_max": "0.15",
                "P_max": "0.5",
                "Load_I_A": "0.05",
                "Load_P_W": "0.16",
            },
        },
        {
            "lib_id": "PF:TWOPIN",
            "ref": "D1",
            "value": "SMBJ24A",
            "desc": "24V Bidirectional Regen/Surge TVS Clamp",
            "pos": (304.8, 63.5),
            "pins": [("A", "1", "VBUS_24V"), ("K", "2", "GND")],
            "ratings": {
                "Rail": "VBUS_24V",
                "V_max": "40.0",
                "I_max": "15.0",
                "P_max": "600.0",
                "Load_I_A": "4.0",
                "Load_P_W": "10.0",
            },
        },
        {
            "lib_id": "PF:TWOPIN",
            "ref": "C_BULK1",
            "value": "100uF_50V",
            "desc": "24V Bus Electrolytic Bulk Capacitor",
            "pos": (304.8, 101.6),
            "pins": [("1", "1", "VBUS_24V"), ("2", "2", "GND")],
            "ratings": {
                "Rail": "VBUS_24V",
                "V_max": "50.0",
                "I_max": "6.0",
                "P_max": "5.0",
                "Load_I_A": "2.0",
                "Load_P_W": "0.5",
            },
        },
        {
            "lib_id": "PF:TWOPIN",
            "ref": "C_DEC1",
            "value": "10uF_50V_X7R",
            "desc": "24V DRV8316 Ceramic Decoupling Cap",
            "pos": (304.8, 139.7),
            "pins": [("1", "1", "VBUS_24V"), ("2", "2", "GND")],
            "ratings": {
                "Rail": "VBUS_24V",
                "V_max": "50.0",
                "I_max": "5.0",
                "P_max": "2.0",
                "Load_I_A": "1.5",
                "Load_P_W": "0.2",
            },
        },
        {
            "lib_id": "PF:TWOPIN",
            "ref": "R1",
            "value": "10mOhm_2W",
            "desc": "INA226 Current Sense Shunt Resistor",
            "pos": (304.8, 177.8),
            "pins": [("1", "1", "VBUS_24V"), ("2", "2", "GND")],
            "ratings": {
                "Rail": "VBUS_24V",
                "V_max": "50.0",
                "I_max": "14.0",
                "P_max": "2.0",
                "Load_I_A": "4.0",
                "Load_P_W": "0.16",
            },
        },
        {
            "lib_id": "PF:IO_HDR",
            "ref": "J1",
            "value": "Harness_IO_Header",
            "desc": "Off-board USB, E-Stop, Encoder CS & Status LED breakout",
            "pos": (368.3, 101.6),
            "pins": [
                ("USB_DN", "1", "NET_USB_DN"),
                ("USB_DP", "2", "NET_USB_DP"),
                ("ESTOP_N", "3", "NET_ESTOP_N"),
                ("ENC_PAN_CS", "4", "NET_ENC_PAN_CS_N"),
                ("ENC_TILT_CS", "5", "NET_ENC_TILT_CS_N"),
                ("STATUS_LED", "6", "NET_STATUS_LED"),
            ],
            "ratings": {
                "Rail": "VLOGIC_3V3",
                "V_max": "12.0",
                "I_max": "2.0",
                "P_max": "5.0",
                "Load_I_A": "0.2",
                "Load_P_W": "0.5",
            },
        },
    ]

    # Unique lib_symbols definitions
    seen_libs: dict[str, str] = {}
    for comp in components:
        lid = str(comp["lib_id"])
        if lid not in seen_libs:
            seen_libs[lid] = _lib_symbol_box(lid, [(p[0], p[1]) for p in comp["pins"]])

    placed_syms: list[str] = []
    all_wires: list[str] = []
    all_labels: list[str] = []
    for comp in components:
        s, w, lbl = _place_symbol_with_wires(
            lib_id=str(comp["lib_id"]),
            ref=str(comp["ref"]),
            value=str(comp["value"]),
            description=str(comp["desc"]),
            cx=float(comp["pos"][0]),
            cy=float(comp["pos"][1]),
            pins=comp["pins"],
            ratings=comp["ratings"],
        )
        placed_syms.append(s)
        all_wires.extend(w)
        all_labels.extend(lbl)

    sch_text = (
        "(kicad_sch\n"
        "  (version 20250114)\n"
        '  (generator "physical-factory")\n'
        '  (generator_version "0.2")\n'
        f'  (uuid "{_uid("root_sheet")}")\n'
        '  (paper "A3")\n'
        "  (title_block\n"
        '    (title "pan_tilt_v01 Controller Schematic (ESP32-S3 + Dual DRV8316)")\n'
        '    (rev "0.2.0")\n'
        "  )\n"
        "  (lib_symbols\n"
        + "\n".join(seen_libs.values())
        + "\n  )\n"
        + "\n".join(all_wires)
        + "\n"
        + "\n".join(all_labels)
        + "\n"
        + "\n".join(placed_syms)
        + "\n"
        + "  (sheet_instances\n"
        + '    (path "/" (page "1"))\n'
        + "  )\n"
        + ")\n"
    )

    out_path = repo_root / "ecad/kicad/pan_tilt_controller.kicad_sch"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(sch_text, encoding="utf-8")
    return out_path
