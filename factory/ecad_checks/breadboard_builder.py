"""Generic ICD-driven Breadboard & Bench Prototyping Wiring Guide + Interactive HTML Viewer.

Reads `products/<product_id>/spec/icd.yaml` (SSOT) and generates three synchronized,
human-readable prototyping artifacts for any product:
  1. `artifacts/ecad/breadboard_viewer.html` — self-contained (zero CDN / 100% offline)
     interactive bench wiring guide featuring:
       - Real physical ESP32-S3-DevKitC-1 Left (`J1`) & Right (`J3`) 22-pin header diagram
       - Step-by-step subsystem tabs (24 V off-breadboard power, 5V/3.3V star-GND, motor
         driver(s), SPI encoders, I2C sensors, CAN bus, safety/limits)
       - Clean per-step breakout diagram + hover-to-highlight pin + checkable wire checklist
  2. `artifacts/ecad/breadboard_guide.md` — clean step-by-step Markdown guide grouped by
     subsystem with exact physical DevKit header side & pin number.
  3. `ecad/harnesses/<product_id>_breadboard.yml` — machine-verifiable WireViz YAML for
     Stage 4 AWG ampacity verification.
"""

from __future__ import annotations

import html
import json
import shutil
import subprocess
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

from factory.icd.models import ICDDocument, PinEntry
from factory.icd.validator import compute_sha256, load_and_validate_icd

DEVKIT_BY_MCU: dict[str, str] = {
    "ESP32-S3-WROOM-1": "ESP32-S3-DevKitC-1 (USB-C)",
}

# Physical pin layout of ESP32-S3-DevKitC-1 (top-to-bottom, antenna at top, USB-C at bottom)
# Each entry: (physical_pin_num, label, gpio_int_or_None)
DEVKIT_LEFT_J1: list[tuple[int, str, int | None]] = [
    (1, "3V3", None),
    (2, "3V3", None),
    (3, "RST", None),
    (4, "GPIO4", 4),
    (5, "GPIO5", 5),
    (6, "GPIO6", 6),
    (7, "GPIO7", 7),
    (8, "GPIO15", 15),
    (9, "GPIO16", 16),
    (10, "GPIO17", 17),
    (11, "GPIO18", 18),
    (12, "GPIO8", 8),
    (13, "GPIO3*", 3),
    (14, "GPIO46*", 46),
    (15, "GPIO9", 9),
    (16, "GPIO10", 10),
    (17, "GPIO11", 11),
    (18, "GPIO12", 12),
    (19, "GPIO13", 13),
    (20, "GPIO14", 14),
    (21, "5V", None),
    (22, "GND", None),
]

DEVKIT_RIGHT_J3: list[tuple[int, str, int | None]] = [
    (1, "GND", None),
    (2, "TX (43)", 43),
    (3, "RX (44)", 44),
    (4, "GPIO1", 1),
    (5, "GPIO2", 2),
    (6, "GPIO42", 42),
    (7, "GPIO41", 41),
    (8, "GPIO40", 40),
    (9, "GPIO39", 39),
    (10, "GPIO38", 38),
    (11, "GPIO37", 37),
    (12, "GPIO36", 36),
    (13, "GPIO35", 35),
    (14, "GPIO0*", 0),
    (15, "GPIO45*", 45),
    (16, "GPIO48", 48),
    (17, "GPIO47", 47),
    (18, "GPIO21", 21),
    (19, "GPIO20", 20),
    (20, "GPIO19", 19),
    (21, "GND", None),
    (22, "GND", None),
]

COLOR_HEX: dict[str, str] = {
    "RD": "#ef4444",
    "BK": "#1e293b",
    "YE": "#eab308",
    "GN": "#22c55e",
    "BU": "#3b82f6",
    "VT": "#a855f7",
    "OG": "#f97316",
    "WH": "#cbd5e1",
    "BN": "#92400e",
    "GY": "#64748b",
    "PK": "#ec4899",
}

COLOR_NAMES: dict[str, str] = {
    "RD": "Red",
    "BK": "Black",
    "YE": "Yellow",
    "GN": "Green",
    "BU": "Blue",
    "VT": "Violet",
    "OG": "Orange",
    "WH": "White",
    "BN": "Brown",
    "GY": "Gray",
    "PK": "Pink",
}

GROUP_COLORS: dict[str, str] = {
    "power": "#ef4444",
    "driver": "#f97316",
    "spi": "#a855f7",
    "i2c": "#3b82f6",
    "can": "#22c55e",
    "safety": "#eab308",
    "onboard": "#64748b",
}

DRIVER_BREAKOUT_BY_IC: dict[str, str] = {
    "DRV8316": "TI DRV8316REVM / SimpleFOC Mini 3-Phase BLDC Breakout (OFF-BREADBOARD)",
}

BUS_PART_BREAKOUT: dict[str, str] = {
    "AS5048A": "AS5048A 14-bit Magnetic SPI Encoder Breakout + Diametric Magnet",
    "INA226": "INA226 High-Side I2C Current/Voltage Monitor Breakout",
    "TMP117": "TMP117 High-Accuracy I2C Temperature Sensor Breakout",
    "SN65HVD230": "SN65HVD230 3.3V CAN Bus Transceiver Breakout",
}


@dataclass(frozen=True)
class BreadboardArtifacts:
    guide_md: Path
    viewer_html: Path
    wireviz_yml: Path
    compiled_svg: Path | None


def _physical_pin_loc(gpio: int) -> str:
    for idx, _lbl, g in DEVKIT_LEFT_J1:
        if g == gpio:
            return f"Left J1 · Pin {idx}"
    for idx, _lbl, g in DEVKIT_RIGHT_J3:
        if g == gpio:
            return f"Right J3 · Pin {idx}"
    return f"GPIO{gpio}"


def _color_for_pin(pin: PinEntry) -> str:
    sig = pin.signal.upper()
    if "PWM_A" in sig or "SCK" in sig or "SCL" in sig:
        return "YE"
    if "PWM_B" in sig or "MOSI" in sig or "CAN_TX" in sig:
        return "GN"
    if "PWM_C" in sig or "MISO" in sig or "SDA" in sig:
        return "BU"
    if "CS_N" in sig or "NSLEEP" in sig:
        return "VT"
    if "NFAULT" in sig or "CAN_RX" in sig or "ALERT" in sig:
        return "WH"
    if "ESTOP" in sig or "SAFETY" in sig:
        return "OG"
    if "LIMIT" in sig or "ISENSE" in sig:
        return "BN"
    if "LED" in sig:
        return "PK"
    return "GY"


def _build_wiring_steps(icd: ICDDocument) -> list[dict[str, Any]]:
    """Organize all bench connections into clean, sequential subsystem wiring steps."""
    elec = icd.electrical_architecture
    vbus = elec.power_rails[0]
    pins = elec.pin_assignments.pins
    steps: list[dict[str, Any]] = []

    # Step 1: High-Current Off-Breadboard 24V Power & 5V/3.3V Star Ground
    pwr_wires: list[dict[str, Any]] = [
        {
            "id": "pwr_psu_vbus",
            "from_pin": f"Bench PSU (+{vbus.nominal_v:.0f}V)",
            "from_loc": "OFF-BREADBOARD",
            "gpio": None,
            "signal": vbus.id,
            "to_pin": "Inline 4A Fuse -> Wago 24V Bus (+ SMBJ24A TVS + 100uF/50V cap)",
            "gauge": "18 AWG",
            "zone": "OFF-BREADBOARD",
            "color": "RD",
            "note": "Keep 24V completely off the solderless breadboard.",
        },
        {
            "id": "pwr_psu_gnd",
            "from_pin": "Bench PSU (GND)",
            "from_loc": "OFF-BREADBOARD",
            "gpio": None,
            "signal": "GND_PWR",
            "to_pin": "Wago Star-GND Bus (common return)",
            "gauge": "18 AWG",
            "zone": "OFF-BREADBOARD",
            "color": "BK",
            "note": "Central star-ground reference node.",
        },
        {
            "id": "pwr_buck_in",
            "from_pin": "Wago 24V / Star-GND",
            "from_loc": "OFF-BREADBOARD",
            "gpio": None,
            "signal": "24V -> 5V Buck",
            "to_pin": "24V->5V Buck Module VIN+ / GND",
            "gauge": "18 AWG",
            "zone": "OFF-BREADBOARD",
            "color": "RD",
            "note": "Steps 24V down to regulated 5V (1.5A).",
        },
        {
            "id": "pwr_5v_devkit",
            "from_pin": "5V Buck VOUT+",
            "from_loc": "Left J1 · Pin 21",
            "gpio": None,
            "signal": "5V_IN",
            "to_pin": "ESP32-S3-DevKitC-1 `5V` pin",
            "gauge": "22 AWG",
            "zone": "BREADBOARD",
            "color": "OG",
            "note": "Powers DevKit when USB-C is unplugged (optional if USB-powered).",
        },
        {
            "id": "pwr_star_gnd",
            "from_pin": "Wago Star-GND",
            "from_loc": "Left J1 · Pin 22",
            "gpio": None,
            "signal": "STAR_GND",
            "to_pin": "Breadboard Blue `(-)` Rail -> DevKit `GND`",
            "gauge": "18 AWG",
            "zone": "STAR-GND",
            "color": "BK",
            "note": "Single ground link between power zone and logic breadboard.",
        },
        {
            "id": "pwr_3v3_rail",
            "from_pin": "DevKit `3V3` pin",
            "from_loc": "Left J1 · Pin 1",
            "gpio": None,
            "signal": "VLOGIC_3V3",
            "to_pin": "Breadboard Red `(+)` 3.3V Logic Rail",
            "gauge": "22 AWG",
            "zone": "BREADBOARD",
            "color": "RD",
            "note": "Supplies 3.3V to all breadboard sensors, CAN, and pull-ups.",
        },
    ]
    for drv in elec.actuator_drivers:
        pwr_wires.append(
            {
                "id": f"pwr_{drv.id}",
                "from_pin": "Wago 24V & Star-GND",
                "from_loc": "OFF-BREADBOARD",
                "gpio": None,
                "signal": f"{drv.id.upper()}_VM",
                "to_pin": f"{drv.id.upper()} ({drv.ic_part}) `VM` & `PGND` screw terminals",
                "gauge": "18 AWG",
                "zone": "OFF-BREADBOARD",
                "color": "RD",
                "note": f"High-current motor supply ({drv.configured_current_limit_a:.1f}A limit).",
            }
        )
    steps.append(
        {
            "id": "power",
            "title": "Step 1 · Power & Star Ground",
            "badge": "OFF-BB 24V + 3.3V Rail",
            "group": "power",
            "summary": (
                f"Wire {vbus.nominal_v:.0f}V motor power strictly off-breadboard with 18 AWG "
                "wire and Wago/screw terminals. Bring only regulated 5V/3.3V and one star-GND "
                "onto the breadboard rails."
            ),
            "warning": (
                f"NEVER connect {vbus.nominal_v:.0f}V ({vbus.max_current_a:.0f}A) or motor "
                "phases to breadboard strips — breadboard contacts are rated <= 0.5-1A."
            ),
            "wires": pwr_wires,
        }
    )

    # Lookup SPI CS pins per device
    spi_cs_by_dev: dict[str, str] = {}
    for bus in elec.buses:
        if bus.protocol == "spi":
            for dev in bus.devices:
                if dev.chip_select_signal:
                    spi_cs_by_dev[dev.id] = dev.chip_select_signal

    # Step 2..N: One clean step per actuator driver
    step_num = 2
    for drv in elec.actuator_drivers:
        drv_pins = [p for p in sorted(pins, key=lambda x: x.gpio) if p.subsystem == drv.id]
        cs_sig = spi_cs_by_dev.get(drv.id)
        if cs_sig:
            cs_match = [p for p in pins if p.signal == cs_sig]
            drv_pins.extend(cs_match)

        wires: list[dict[str, Any]] = [
            {
                "id": f"{drv.id}_lgnd",
                "from_pin": "Breadboard GND Rail",
                "from_loc": "Left J1 · Pin 22",
                "gpio": None,
                "signal": "LOGIC_GND",
                "to_pin": f"{drv.id.upper()} Logic `GND` header pin",
                "gauge": "22 AWG",
                "zone": "LOGIC -> OFF-BB",
                "color": "BK",
                "note": "Logic reference for 3.3V PWM/SPI signals.",
            }
        ]
        for p in drv_pins:
            role = p.signal.replace(f"{drv.joint_id.upper()}_", "")
            wires.append(
                {
                    "id": f"pin_{p.gpio}",
                    "from_pin": f"GPIO{p.gpio}",
                    "from_loc": _physical_pin_loc(p.gpio),
                    "gpio": p.gpio,
                    "signal": p.signal,
                    "to_pin": f"{drv.id.upper()} ({drv.ic_part}) -> `{role}`",
                    "gauge": "22 AWG",
                    "zone": "LOGIC -> OFF-BB",
                    "color": _color_for_pin(p),
                    "note": f"Direction: {p.direction} · Net: {p.net_name}",
                }
            )
        steps.append(
            {
                "id": f"drv_{drv.id}",
                "title": f"Step {step_num} · {drv.joint_id.title()} Driver ({drv.ic_part})",
                "badge": f"{len(wires)} jumpers",
                "group": "driver",
                "summary": (
                    f"Connect 3.3V PWM, fault, sleep, current-sense, and SPI CS logic jumpers "
                    f"from ESP32-S3 to the off-breadboard {drv.id.upper()} ({drv.ic_part}) "
                    "breakout. Connect the 3 BLDC motor wires directly to its screw terminals."
                ),
                "warning": None,
                "wires": wires,
            }
        )
        step_num += 1

    # Next Step: SPI Magnetic Encoders
    spi_bus_pins = [
        p
        for p in sorted(pins, key=lambda x: x.gpio)
        if p.signal in {"ENC_SPI_SCK", "ENC_SPI_MOSI", "ENC_SPI_MISO"}
    ]
    drv_id_set = {d.id for d in elec.actuator_drivers}
    enc_cs_pins: list[tuple[str, str, PinEntry]] = []
    for bus in elec.buses:
        if bus.protocol != "spi":
            continue
        for dev in bus.devices:
            if dev.id in drv_id_set or not dev.chip_select_signal:
                continue
            match = [p for p in pins if p.signal == dev.chip_select_signal]
            if match:
                enc_cs_pins.append((dev.id, dev.part or "SPI Sensor", match[0]))

    if spi_bus_pins or enc_cs_pins:
        enc_names = ", ".join(f"{eid.upper()} ({epart})" for eid, epart, _ in enc_cs_pins)
        spi_wires: list[dict[str, Any]] = [
            {
                "id": "spi_pwr",
                "from_pin": "Breadboard 3.3V & GND Rails",
                "from_loc": "Left J1 · Pin 1 / 22",
                "gpio": None,
                "signal": "3.3V / GND",
                "to_pin": f"VDD & GND on every encoder ({enc_names})",
                "gauge": "22 AWG",
                "zone": "BREADBOARD",
                "color": "RD",
                "note": "3.3V logic power only — never 5V unless breakout has LDO.",
            }
        ]
        for p in spi_bus_pins:
            role = p.signal.split("_")[-1]
            spi_wires.append(
                {
                    "id": f"pin_{p.gpio}",
                    "from_pin": f"GPIO{p.gpio}",
                    "from_loc": _physical_pin_loc(p.gpio),
                    "gpio": p.gpio,
                    "signal": p.signal,
                    "to_pin": f"Shared SPI `{role}` row -> all encoders ({enc_names})",
                    "gauge": "22 AWG",
                    "zone": "BREADBOARD",
                    "color": _color_for_pin(p),
                    "note": "Keep SPI jumper wires <= 15 cm for clean 4 MHz clock edges.",
                }
            )
        for eid, epart, p in enc_cs_pins:
            spi_wires.append(
                {
                    "id": f"pin_{p.gpio}",
                    "from_pin": f"GPIO{p.gpio}",
                    "from_loc": _physical_pin_loc(p.gpio),
                    "gpio": p.gpio,
                    "signal": p.signal,
                    "to_pin": f"{eid.upper()} ({epart}) -> dedicated `CSn` pin",
                    "gauge": "22 AWG",
                    "zone": "BREADBOARD",
                    "color": "VT",
                    "note": f"Unique active-low chip select for {eid}.",
                }
            )
        steps.append(
            {
                "id": "spi",
                "title": f"Step {step_num} · SPI Encoders (AS5048A)",
                "badge": f"{len(spi_wires)} jumpers",
                "group": "spi",
                "summary": (
                    "Wire shared SCK, MOSI, MISO lines on adjacent Right-header pins "
                    "(GPIO35–37), then run one dedicated violet CS jumper to each AS5048A "
                    "magnetic encoder breakout."
                ),
                "warning": None,
                "wires": spi_wires,
            }
        )
        step_num += 1

    # Next Step: I2C Sensors (INA226 + TMP117)
    i2c_pins = [p for p in sorted(pins, key=lambda x: x.gpio) if "I2C" in p.subsystem.upper()]
    if i2c_pins:
        i2c_wires: list[dict[str, Any]] = [
            {
                "id": "i2c_pwr",
                "from_pin": "Breadboard 3.3V & GND Rails",
                "from_loc": "Left J1 · Pin 1 / 22",
                "gpio": None,
                "signal": "3.3V / GND",
                "to_pin": "VCC & GND on INA226 (0x40) and TMP117 (0x48) breakouts",
                "gauge": "22 AWG",
                "zone": "BREADBOARD",
                "color": "RD",
                "note": "Check A0/A1 address jumpers: INA226=0x40 (GND), TMP117=0x48 (GND).",
            }
        ]
        for p in i2c_pins:
            if "SDA" in p.signal:
                to_pin = "INA226 `SDA` + TMP117 `SDA` (+ 4.7 kOhm pull-up to 3.3V)"
                note = "Shared I2C data line (400 kHz)."
            elif "SCL" in p.signal:
                to_pin = "INA226 `SCL` + TMP117 `SCL` (+ 4.7 kOhm pull-up to 3.3V)"
                note = "Shared I2C clock line (400 kHz)."
            else:
                to_pin = "INA226 `ALERT` (+ 10 kOhm pull-up to 3.3V)"
                note = "Active-low bus overcurrent/UVLO interrupt."
            i2c_wires.append(
                {
                    "id": f"pin_{p.gpio}",
                    "from_pin": f"GPIO{p.gpio}",
                    "from_loc": _physical_pin_loc(p.gpio),
                    "gpio": p.gpio,
                    "signal": p.signal,
                    "to_pin": to_pin,
                    "gauge": "22 AWG",
                    "zone": "BREADBOARD",
                    "color": _color_for_pin(p),
                    "note": note,
                }
            )
        steps.append(
            {
                "id": "i2c",
                "title": f"Step {step_num} · I2C Telemetry (INA226 + TMP117)",
                "badge": f"{len(i2c_wires)} jumpers",
                "group": "i2c",
                "summary": (
                    "Place INA226 (0x40) and TMP117 (0x48) breakouts on the breadboard and wire "
                    "SDA (GPIO15) + SCL (GPIO16) with 4.7 kOhm pull-ups to 3.3V."
                ),
                "warning": None,
                "wires": i2c_wires,
            }
        )
        step_num += 1

    # Next Step: CAN Transceiver
    can_pins = [p for p in sorted(pins, key=lambda x: x.gpio) if "CAN" in p.subsystem.upper()]
    if can_pins:
        can_wires: list[dict[str, Any]] = [
            {
                "id": "can_pwr",
                "from_pin": "Breadboard 3.3V & GND Rails",
                "from_loc": "Left J1 · Pin 1 / 22",
                "gpio": None,
                "signal": "3.3V / GND",
                "to_pin": "SN65HVD230 CAN Breakout `VCC` & `GND`",
                "gauge": "22 AWG",
                "zone": "BREADBOARD",
                "color": "RD",
                "note": "Use a 3.3V CAN transceiver (SN65HVD230), NOT a 5V MCP2551.",
            }
        ]
        for p in can_pins:
            role = "CTX / D" if "TX" in p.signal else "CRX / R"
            can_wires.append(
                {
                    "id": f"pin_{p.gpio}",
                    "from_pin": f"GPIO{p.gpio}",
                    "from_loc": _physical_pin_loc(p.gpio),
                    "gpio": p.gpio,
                    "signal": p.signal,
                    "to_pin": f"SN65HVD230 `{role}`",
                    "gauge": "22 AWG",
                    "zone": "BREADBOARD",
                    "color": _color_for_pin(p),
                    "note": "500 kbps CAN 2.0B; connect 120 Ohm resistor across CAN_H / CAN_L.",
                }
            )
        steps.append(
            {
                "id": "can",
                "title": f"Step {step_num} · CAN Bus (SN65HVD230)",
                "badge": f"{len(can_wires)} jumpers",
                "group": "can",
                "summary": (
                    "Wire TX (GPIO17) and RX (GPIO18) to the 3.3V SN65HVD230 breakout. "
                    "Twist CAN_H and CAN_L to your USB-CAN adapter with 120 Ohm termination."
                ),
                "warning": None,
                "wires": can_wires,
            }
        )
        step_num += 1

    # Next Step: Safety Interlocks & Limit Switches
    safety_pins = [p for p in sorted(pins, key=lambda x: x.gpio) if p.subsystem.lower() == "safety"]
    if safety_pins:
        saf_wires: list[dict[str, Any]] = []
        for p in safety_pins:
            if "ESTOP" in p.signal:
                to_pin = "NC E-Stop Switch -> `COM` (other side to GND) + 10 kOhm pull-up to 3.3V"
                note = "Normally-closed switch holds pin LOW/HIGH cleanly; breaks on press."
            elif "SAFETY_ENABLE" in p.signal:
                to_pin = "Driver `nSLEEP` / Hardware Enable Gate"
                note = "Software enable signal AND-gated with hardware E-Stop."
            else:
                to_pin = f"End-Stop Switch `{p.signal}` -> `OUT` (other side to GND) + 10 kOhm"
                note = "Active-low optical/mechanical end-stop."
            saf_wires.append(
                {
                    "id": f"pin_{p.gpio}",
                    "from_pin": f"GPIO{p.gpio}",
                    "from_loc": _physical_pin_loc(p.gpio),
                    "gpio": p.gpio,
                    "signal": p.signal,
                    "to_pin": to_pin,
                    "gauge": "22 AWG",
                    "zone": "BREADBOARD",
                    "color": _color_for_pin(p),
                    "note": note,
                }
            )
        steps.append(
            {
                "id": "safety",
                "title": f"Step {step_num} · E-Stop & Safety Inputs",
                "badge": f"{len(saf_wires)} jumpers",
                "group": "safety",
                "summary": (
                    "Wire hardware E-Stop, safety enable output, and any rail end-stop switches. "
                    "Test every switch with the 24V PSU turned OFF before enabling motion."
                ),
                "warning": None,
                "wires": saf_wires,
            }
        )

    return steps


def _build_breadboard_html(icd: ICDDocument, icd_sha: str, steps: list[dict[str, Any]]) -> str:
    """Generate a clean, offline interactive HTML bench wiring viewer."""
    pid = icd.product_metadata.id
    elec = icd.electrical_architecture
    reserved = sorted(elec.pin_assignments.reserved_system_pins)

    # Map gpio -> metadata for the interactive ESP32-S3-DevKitC-1 board SVG
    pin_lookup: dict[int, dict[str, Any]] = {}
    for st in steps:
        for w in st["wires"]:
            if w["gpio"] is not None:
                pin_lookup[int(w["gpio"])] = {
                    "signal": w["signal"],
                    "step_id": st["id"],
                    "group": st["group"],
                    "color": COLOR_HEX.get(w["color"], "#94a3b8"),
                    "to_pin": w["to_pin"],
                }
    for p in elec.pin_assignments.pins:
        if p.gpio not in pin_lookup:
            pin_lookup[p.gpio] = {
                "signal": p.signal,
                "step_id": "onboard",
                "group": "onboard",
                "color": "#64748b",
                "to_pin": "On-board DevKit feature (USB-C / RGB LED)",
            }

    payload = {
        "product_id": pid,
        "version": icd.product_metadata.version,
        "mcu": elec.pin_assignments.mcu,
        "icd_sha": icd_sha[:12],
        "reserved_gpios": reserved,
        "left_pins": DEVKIT_LEFT_J1,
        "right_pins": DEVKIT_RIGHT_J3,
        "pin_lookup": pin_lookup,
        "color_hex": COLOR_HEX,
        "color_names": COLOR_NAMES,
        "group_colors": GROUP_COLORS,
        "steps": steps,
    }
    data_json = json.dumps(payload)
    title_esc = html.escape(f"{pid} — Interactive Breadboard Wiring Guide")

    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>{title_esc}</title>
<style>
  :root {{
    --bg: #0f172a; --panel: #1e293b; --card: #162033; --border: #334155;
    --text: #f8fafc; --muted: #94a3b8; --accent: #38bdf8;
    --danger: #ef4444; --danger-bg: rgba(239,68,68,0.12);
    --ok: #22c55e;
  }}
  * {{ box-sizing: border-box; }}
  body {{
    margin: 0; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    background: var(--bg); color: var(--text); line-height: 1.45;
  }}
  header {{
    padding: 18px 24px; border-bottom: 1px solid var(--border);
    display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 12px;
    background: #0b1220;
  }}
  header h1 {{ margin: 0; font-size: 20px; letter-spacing: -0.01em; }}
  .meta {{ color: var(--muted); font-size: 13px; }}
  .progress-pill {{
    background: var(--panel); border: 1px solid var(--border); border-radius: 999px;
    padding: 6px 14px; font-size: 13px; font-weight: 600;
  }}
  .tabs {{
    display: flex; flex-wrap: wrap; gap: 8px; padding: 14px 24px;
    background: #111a2e; border-bottom: 1px solid var(--border);
  }}
  .tab {{
    background: var(--panel); color: var(--text); border: 1px solid var(--border);
    border-radius: 8px; padding: 8px 13px; font-size: 13px; font-weight: 600;
    cursor: pointer; display: flex; align-items: center; gap: 8px; transition: 0.15s;
  }}
  .tab:hover {{ border-color: var(--accent); }}
  .tab.active {{ background: #0c4a6e; border-color: var(--accent); color: #fff; }}
  .tab .dot {{ width: 9px; height: 9px; border-radius: 50%; display: inline-block; }}
  .layout {{
    display: grid; grid-template-columns: 440px 1fr; gap: 20px;
    padding: 20px 24px; max-width: 1520px; margin: 0 auto;
  }}
  @media (max-width: 1050px) {{ .layout {{ grid-template-columns: 1fr; }} }}
  .panel {{
    background: var(--panel); border: 1px solid var(--border); border-radius: 12px;
    padding: 18px;
  }}
  .panel h2 {{ margin: 0 0 8px 0; font-size: 16px; }}
  .summary {{ color: var(--muted); font-size: 14px; margin: 0 0 14px 0; }}
  .warning {{
    background: var(--danger-bg); border: 1px solid var(--danger); border-radius: 8px;
    padding: 10px 14px; color: #fecaca; font-size: 13px; font-weight: 600; margin-bottom: 14px;
  }}
  .wire-list {{ display: flex; flex-direction: column; gap: 10px; }}
  .wire-card {{
    background: var(--card); border: 1px solid var(--border); border-radius: 10px;
    padding: 12px 14px; display: grid; grid-template-columns: 26px 14px 1fr auto;
    align-items: start; gap: 12px; transition: 0.15s;
  }}
  .wire-card:hover {{ border-color: var(--accent); background: #1c2a44; }}
  .wire-card.done {{ opacity: 0.55; }}
  .wire-card input[type="checkbox"] {{
    width: 18px; height: 18px; margin-top: 2px; cursor: pointer;
  }}
  .swatch {{
    width: 12px; height: 34px; border-radius: 4px; border: 1px solid rgba(255,255,255,0.25);
    margin-top: 2px;
  }}
  .wire-route {{ font-size: 15px; font-weight: 700; margin-bottom: 3px; }}
  .wire-route .arrow {{ color: var(--accent); margin: 0 6px; }}
  .wire-sub {{ font-size: 12.5px; color: var(--muted); }}
  .badges {{ display: flex; flex-direction: column; align-items: flex-end; gap: 4px; }}
  .badge {{
    font-size: 11px; font-weight: 700; padding: 3px 8px; border-radius: 6px;
    white-space: nowrap;
  }}
  .b-off {{ background: rgba(239,68,68,0.2); color: #fca5a5; border: 1px solid #ef4444; }}
  .b-bb {{ background: rgba(56,189,248,0.16); color: #7dd3fc; border: 1px solid #0284c7; }}
  .b-star {{ background: rgba(234,179,8,0.18); color: #fde047; border: 1px solid #ca8a04; }}
  .board-wrap {{ display: flex; flex-direction: column; align-items: center; }}
  .legend {{
    display: flex; flex-wrap: wrap; gap: 10px; justify-content: center;
    margin-top: 10px; font-size: 12px; color: var(--muted);
  }}
  .legend span {{ display: inline-flex; align-items: center; gap: 5px; }}
  .legend i {{ width: 10px; height: 10px; border-radius: 3px; display: inline-block; }}
  .checklist-box {{
    margin-top: 18px; border-top: 1px solid var(--border); padding-top: 14px;
  }}
  .checklist-box ol {{ padding-left: 20px; margin: 8px 0 0 0; font-size: 13.5px; color: #cbd5e1; }}
  .checklist-box li {{ margin-bottom: 6px; }}
</style>
</head>
<body>
<header>
  <div>
    <h1>{title_esc}</h1>
    <div class="meta">
      MCU: <strong>{html.escape(elec.pin_assignments.mcu)}</strong> (ESP32-S3-DevKitC-1) ·
      ICD SHA-256: <code>{icd_sha[:12]}</code> · Auto-generated from <code>spec/icd.yaml</code>
    </div>
  </div>
  <div class="progress-pill" id="progressPill">0 / 0 wires checked</div>
</header>

<div class="tabs" id="stepTabs"></div>

<main class="layout">
  <section class="panel board-wrap">
    <h2>ESP32-S3-DevKitC-1 Physical Pinout</h2>
    <p class="summary" style="text-align:center;">
      Hover any wire on the right to spotlight its exact physical header pin.
    </p>
    <svg id="boardSvg" width="404" height="630" viewBox="0 0 404 630"></svg>
    <div class="legend">
      <span><i style="background:#ef4444"></i>Power</span>
      <span><i style="background:#f97316"></i>Motor Driver</span>
      <span><i style="background:#a855f7"></i>SPI Encoders</span>
      <span><i style="background:#3b82f6"></i>I2C Sensors</span>
      <span><i style="background:#22c55e"></i>CAN Bus</span>
      <span><i style="background:#eab308"></i>Safety/Limits</span>
      <span><i style="background:#334155"></i>Reserved*</span>
    </div>
  </section>

  <section class="panel">
    <div id="stepContent"></div>
    <div class="checklist-box">
      <h2>Safe 5-Step Power-On Bring-Up Checklist</h2>
      <ol>
        <li><strong>Power-Off Continuity:</strong> Confirm zero short between 24V &amp; GND and
          3.3V &amp; GND.</li>
        <li><strong>USB-Only Logic Test (24V PSU OFF):</strong> Plug USB-C into DevKit, verify
          3.3V on breadboard rail.</li>
        <li><strong>I2C &amp; SPI Scan (24V PSU OFF):</strong> Confirm INA226 (<code>0x40</code>),
          TMP117 (<code>0x48</code>), and AS5048A angles respond when rotated by hand.</li>
        <li><strong>Current-Limited 24V Bring-Up:</strong> Set bench PSU to
          <code>24.0V / 0.5A limit</code>; verify idle current &lt; 0.15A and <code>nFAULT</code>
          HIGH.</li>
        <li><strong>HITL Dry-Run First:</strong> Keep hand on E-Stop, run
          <code>uv run factory eval hil -p {html.escape(pid)} --dry-run</code> before live
          motion.</li>
      </ol>
    </div>
  </section>
</main>

<script>
const DATA = {data_json};
const STORE_KEY = "pf_bb_checked_" + DATA.product_id;
let checked = JSON.parse(localStorage.getItem(STORE_KEY) || "{{}}");
let activeStepId = DATA.steps[0].id;
let hoverGpio = null;

function saveChecked() {{
  localStorage.setItem(STORE_KEY, JSON.stringify(checked));
  updateProgress();
}}

function allWires() {{
  return DATA.steps.flatMap(s => s.wires);
}}

function updateProgress() {{
  const wires = allWires();
  const done = wires.filter(w => checked[w.id]).length;
  const pill = document.getElementById("progressPill");
  pill.textContent = `${{done}} / ${{wires.length}} wires checked`;
}}

function renderTabs() {{
  const el = document.getElementById("stepTabs");
  el.innerHTML = "";
  const tabs = [...DATA.steps, {{ id: "all", title: "All Connections", group: "onboard" }}];
  tabs.forEach(st => {{
    const btn = document.createElement("button");
    btn.className = "tab" + (activeStepId === st.id ? " active" : "");
    const col = DATA.group_colors[st.group] || "#94a3b8";
    btn.innerHTML = `<span class="dot" style="background:${{col}}"></span>${{st.title}}`;
    btn.onclick = () => {{ activeStepId = st.id; renderAll(); }};
    el.appendChild(btn);
  }});
}}

function renderBoard() {{
  const svg = document.getElementById("boardSvg");
  const activeStep = DATA.steps.find(s => s.id === activeStepId);
  const activeGpios = new Set(
    activeStepId === "all"
      ? Object.keys(DATA.pin_lookup).map(Number)
      : (activeStep ? activeStep.wires.filter(w => w.gpio !== null).map(w => w.gpio) : [])
  );

  let out = `
    <rect x="122" y="14" width="160" height="598" rx="14"
      fill="#0b1220" stroke="#475569" stroke-width="2"/>
    <rect x="148" y="24" width="108" height="62" rx="6" fill="#1e293b" stroke="#64748b"/>
    <text x="202" y="50" text-anchor="middle" fill="#cbd5e1"
      font-size="11" font-weight="700">2.4 GHz ANTENNA</text>
    <text x="202" y="68" text-anchor="middle" fill="#94a3b8"
      font-size="10">ESP32-S3-WROOM-1</text>
    <rect x="172" y="586" width="60" height="22" rx="4" fill="#334155" stroke="#94a3b8"/>
    <text x="202" y="601" text-anchor="middle" fill="#e2e8f0"
      font-size="10" font-weight="700">USB-C</text>
    <text x="140" y="102" fill="#94a3b8" font-size="10" font-weight="700">J1 (LEFT)</text>
    <text x="264" y="102" text-anchor="end" fill="#94a3b8"
      font-size="10" font-weight="700">J3 (RIGHT)</text>
  `;

  function drawRow(side, idx, label, gpio, y) {{
    const isLeft = side === "L";
    const pinX = isLeft ? 136 : 268;
    const isReserved = gpio !== null && DATA.reserved_gpios.includes(gpio);
    const meta = gpio !== null ? DATA.pin_lookup[gpio] : null;
    const isActive = gpio !== null && activeGpios.has(gpio);
    const isHover = hoverGpio !== null && gpio === hoverGpio;
    const isPowerLabel = label === "3V3" || label === "5V" || label === "GND";

    let fill = "#1e293b";
    let stroke = "#475569";
    let opacity = 1.0;

    if (isPowerLabel) {{
      fill = label === "GND" ? "#0f172a" : "#7f1d1d";
      stroke = label === "GND" ? "#94a3b8" : "#ef4444";
    }} else if (isReserved) {{
      fill = "#1e293b"; stroke = "#334155"; opacity = 0.45;
    }} else if (meta) {{
      fill = DATA.group_colors[meta.group] || "#38bdf8";
      stroke = "#f8fafc";
      opacity = (activeStepId === "all" || isActive) ? 1.0 : 0.25;
    }} else {{
      opacity = 0.35;
    }}

    if (isHover) {{
      opacity = 1.0;
      stroke = "#ffffff";
    }}

    const r = isHover ? 7.5 : 5.5;
    const lblX = isLeft ? 114 : 290;
    const anchor = isLeft ? "end" : "start";
    const tagText = meta ? `${{label}} · ${{meta.signal}}` : label;
    const textFill = isHover ? "#ffffff" : (isActive || isPowerLabel ? "#f8fafc" : "#64748b");
    const fontW = (isHover || isActive) ? "700" : "400";

    out += `<g opacity="${{opacity}}">`;
    if (isHover) {{
      const rx = isLeft ? 2 : 284;
      out += `<rect x="${{rx}}" y="${{y - 10}}" width="118" height="20" rx="4" `
        + `fill="rgba(56,189,248,0.22)" stroke="#38bdf8"/>`;
    }}
    const sw = isHover ? 2.5 : 1.4;
    const idxAnchor = isLeft ? "start" : "end";
    const idxX = isLeft ? 148 : 256;
    out += `<circle cx="${{pinX}}" cy="${{y}}" r="${{r}}" `
      + `fill="${{fill}}" stroke="${{stroke}}" stroke-width="${{sw}}"/>`;
    out += `<text x="${{idxX}}" y="${{y + 3.5}}" text-anchor="${{idxAnchor}}" `
      + `fill="#94a3b8" font-size="9.5">${{idx}}</text>`;
    out += `<text x="${{lblX}}" y="${{y + 3.5}}" text-anchor="${{anchor}}" `
      + `fill="${{textFill}}" font-size="10.5" font-weight="${{fontW}}">`
      + `${{tagText.slice(0, 21)}}</text>`;
    out += `</g>`;
  }}

  DATA.left_pins.forEach((p, i) => drawRow("L", p[0], p[1], p[2], 118 + i * 21.5));
  DATA.right_pins.forEach((p, i) => drawRow("R", p[0], p[1], p[2], 118 + i * 21.5));
  svg.innerHTML = out;
}}

function renderStepContent() {{
  const container = document.getElementById("stepContent");
  const stepsToShow = activeStepId === "all"
    ? DATA.steps
    : DATA.steps.filter(s => s.id === activeStepId);
  container.innerHTML = "";

  stepsToShow.forEach(st => {{
    const sec = document.createElement("div");
    sec.style.marginBottom = "20px";
    sec.innerHTML = `
      <h2>${{st.title}} <span class="badge b-bb" style="margin-left:8px;">${{st.badge}}</span></h2>
      <p class="summary">${{st.summary}}</p>
      ${{st.warning ? `<div class="warning">⚠ ${{st.warning}}</div>` : ""}}
      <div class="wire-list"></div>
    `;
    const list = sec.querySelector(".wire-list");
    st.wires.forEach(w => {{
      const card = document.createElement("div");
      card.className = "wire-card" + (checked[w.id] ? " done" : "");
      const hex = DATA.color_hex[w.color] || "#94a3b8";
      const cname = DATA.color_names[w.color] || w.color;
      const zClass = w.zone.includes("OFF")
        ? "b-off"
        : (w.zone.includes("STAR") ? "b-star" : "b-bb");
      card.innerHTML = `
        <input type="checkbox" ${{checked[w.id] ? "checked" : ""}} />
        <div class="swatch" style="background:${{hex}}" title="${{cname}} (${{w.color}})"></div>
        <div>
          <div class="wire-route">
            <span>${{w.from_pin}}</span>
            <span class="arrow">→</span>
            <span>${{w.to_pin}}</span>
          </div>
          <div class="wire-sub">
            <strong>${{w.from_loc}}</strong> · Signal: <code>${{w.signal}}</code> ·
            Wire: <strong>${{cname}} (${{w.gauge}})</strong> · ${{w.note}}
          </div>
        </div>
        <div class="badges">
          <span class="badge ${{zClass}}">${{w.zone}}</span>
          <span class="badge"
            style="background:#0f172a;border:1px solid #334155;color:#cbd5e1;">
            ${{w.gauge}}
          </span>
        </div>
      `;
      const cb = card.querySelector("input");
      cb.onchange = () => {{
        checked[w.id] = cb.checked;
        card.className = "wire-card" + (cb.checked ? " done" : "");
        saveChecked();
      }};
      card.onmouseenter = () => {{
        if (w.gpio !== null) {{ hoverGpio = w.gpio; renderBoard(); }}
      }};
      card.onmouseleave = () => {{
        if (hoverGpio !== null) {{ hoverGpio = null; renderBoard(); }}
      }};
      list.appendChild(card);
    }});
    container.appendChild(sec);
  }});
}}

function renderAll() {{
  renderTabs();
  renderBoard();
  renderStepContent();
  updateProgress();
}}

renderAll();
</script>
</body>
</html>
"""


def _build_breadboard_markdown(
    icd: ICDDocument,
    icd_sha: str,
    steps: list[dict[str, Any]],
) -> str:
    pid = icd.product_metadata.id
    elec = icd.electrical_architecture
    mcu = elec.pin_assignments.mcu
    devkit = DEVKIT_BY_MCU.get(mcu, f"{mcu} Development Board")
    vbus = elec.power_rails[0]
    reserved = ", ".join(f"GPIO{g}" for g in sorted(elec.pin_assignments.reserved_system_pins))

    lines: list[str] = [
        f"# Breadboard & Bench Prototyping Guide — `{pid}`",
        "",
        f"> **Interactive Visual Guide (Recommended):** Open "
        f"`products/{pid}/artifacts/ecad/breadboard_viewer.html` in any browser for the "
        "clickable ESP32-S3-DevKitC-1 pinout diagram, step-by-step filters, and wire checklist.  ",
        f"> **Source ICD SHA-256:** `{icd_sha}` · Regenerate with "
        f"`uv run factory ecad build-breadboard -p {pid}`.",
        "",
        "---",
        "",
        "## Safety Warning: Keep 24 V Off the Breadboard",
        "",
        f"> **NEVER route `{vbus.id}` ({vbus.nominal_v:.1f} V, up to {vbus.max_current_a:.1f} A) "
        "or 3-phase motor wires through a solderless breadboard.**  ",
        "> Use **18 AWG wire + Wago 221 / screw terminals** for 24 V power and motor drivers; "
        "put only `3.3 V` logic & sensors on the breadboard tied via **one star-ground (`GND`)**.",
        "",
        "---",
        "",
        "## COTS Breakout Shopping List (BOM)",
        "",
        "| Qty | Module | Spec / Part | Zone |",
        "| :---: | :--- | :--- | :--- |",
        f"| 1 | MCU DevKit | **{devkit}** (`{mcu}`) | Breadboard (3.3 V) |",
    ]

    for drv in elec.actuator_drivers:
        desc = DRIVER_BREAKOUT_BY_IC.get(drv.ic_part, f"{drv.ic_part} Breakout")
        lines.append(
            f"| 1 | `{drv.joint_id}` Motor Driver | **{desc}** "
            f"(`>= {drv.rated_abs_max_v:.0f} V`, `{drv.configured_current_limit_a:.1f} A`) | "
            "Off-Breadboard (18 AWG) |"
        )

    part_counts: dict[str, int] = {}
    for bus in elec.buses:
        if bus.transceiver:
            part_counts[bus.transceiver] = part_counts.get(bus.transceiver, 0) + 1
        for dev in bus.devices:
            if dev.part and dev.part not in {d.ic_part for d in elec.actuator_drivers}:
                part_counts[dev.part] = part_counts.get(dev.part, 0) + 1
    for part, qty in sorted(part_counts.items()):
        desc = BUS_PART_BREAKOUT.get(part, f"{part} Breakout")
        lines.append(f"| {qty} | `{part}` Breakout | **{desc}** | Breadboard (3.3 V) |")

    lines.extend(
        [
            "| 1 | `24V -> 5V` Buck | Synchronous buck (`>= 36 V` in, `5 V / 1.5 A` out) | "
            "Off-Breadboard -> 5 V |",
            "| 1 | Protection Kit | Inline `4 A` fuse + `SMBJ24A` TVS + `100 uF / 50 V` cap | "
            "Off-Breadboard (24 V) |",
            "| 1 | Passives & Wires | `2x 4.7 kOhm` (I2C), `120 Ohm` (CAN), `10 kOhm` pull-ups, "
            "NC E-Stop, `18 AWG` silicone wire, `22 AWG` DuPont jumpers, Wago 221 | Both Zones |",
            "",
            f"**Do NOT wire to reserved ESP32-S3 pins:** `{reserved}`.",
            "",
            "---",
            "",
        ]
    )

    # Step-by-step subsystem tables (mirrors the interactive HTML viewer!)
    for st in steps:
        lines.append(f"## {st['title']}")
        lines.append("")
        lines.append(str(st["summary"]))
        lines.append("")
        if st["warning"]:
            lines.append(f"> **Warning:** {st['warning']}")
            lines.append("")
        lines.append("| From (DevKit Side & Pin) | Signal | To (Breakout Pin) | Wire | Zone |")
        lines.append("| :--- | :--- | :--- | :---: | :---: |")
        for w in st["wires"]:
            cname = COLOR_NAMES.get(w["color"], w["color"])
            lines.append(
                f"| **{w['from_pin']}** ({w['from_loc']}) | `{w['signal']}` | "
                f"{w['to_pin']} | {cname} ({w['gauge']}) | `{w['zone']}` |"
            )
        lines.append("")

    # Also list on-board DevKit pins (USB-C & RGB LED) for 100% ICD traceability
    onboard = [
        p
        for p in sorted(elec.pin_assignments.pins, key=lambda x: x.gpio)
        if "USB" in p.subsystem.upper() or p.signal.upper() == "STATUS_LED"
    ]
    if onboard:
        lines.append("## On-Board DevKit Pins (No Jumper Wire Needed)")
        lines.append("")
        lines.append("| DevKit Pin | Signal | Built-In Function |")
        lines.append("| :--- | :--- | :--- |")
        for p in onboard:
            fn = "Native USB-C port" if "USB" in p.signal.upper() else "On-board RGB Status LED"
            lines.append(f"| `GPIO{p.gpio}` ({_physical_pin_loc(p.gpio)}) | `{p.signal}` | {fn} |")
        lines.append("")

    lines.extend(
        [
            "---",
            "",
            "## Safe 5-Step Power-On Smoke Test",
            "",
            "1. **Power-Off Continuity:** Verify zero short across `24V/GND` and `3.3V/GND`.",
            "2. **USB-Only Logic (24V OFF):** Plug USB-C into DevKit; measure `3.3 V` on rail.",
            "3. **I2C & SPI Scan (24V OFF):** Verify `INA226 (0x40)`, `TMP117 (0x48)`, "
            "and `AS5048A` counts change when rotated by hand.",
            "4. **Current-Limited 24V:** Set bench PSU to `24.0 V / 0.50 A limit`; "
            "verify `< 0.15 A` idle draw and `nFAULT` HIGH.",
            f"5. **HIL Dry-Run First:** Keep hand on E-Stop, run "
            f"`uv run factory eval hil -p {pid} --dry-run` before enabling live motion.",
            "",
        ]
    )
    return "\n".join(lines)


def _build_breadboard_wireviz_dict(icd: ICDDocument) -> dict[str, Any]:
    """Build compact machine-verifiable WireViz YAML for Stage 4 AWG ampacity gating."""
    pid = icd.product_metadata.id
    elec = icd.electrical_architecture
    vbus = elec.power_rails[0]
    pins = elec.pin_assignments.pins

    wired_pins = [
        p
        for p in sorted(pins, key=lambda x: x.gpio)
        if "USB" not in p.subsystem.upper()
        and "USB_D_" not in p.signal.upper()
        and p.signal.upper() != "STATUS_LED"
    ]

    devkit_labels: list[str] = ["5V_IN", "3V3_OUT", "GND"]
    devkit_pin_idx: dict[str, int] = {"5V_IN": 1, "3V3_OUT": 2, "GND": 3}
    for p in wired_pins:
        devkit_labels.append(f"GPIO{p.gpio}_{p.signal}")
        devkit_pin_idx[p.signal] = len(devkit_labels)

    connectors: dict[str, Any] = {
        "X_PSU_24V": {
            "type": "Wago 221 / Screw Term (OFF-BB)",
            "pincount": 2,
            "pinlabels": [vbus.id, "GND_PWR"],
            "notes": (
                f"Bench PSU {vbus.nominal_v:.0f}V {vbus.max_current_a:.0f}A + "
                "4A fuse + SMBJ24A TVS (OFF-BREADBOARD)"
            ),
        },
        "M_BUCK_5V": {
            "type": "24V-to-5V Buck Breakout",
            "pincount": 4,
            "pinlabels": ["VIN_24V", "GND_IN", "VOUT_5V", "GND_OUT"],
            "notes": "Off-breadboard 24V input to DevKit 5V rail",
        },
        "U_DEVKIT": {
            "type": DEVKIT_BY_MCU.get(elec.pin_assignments.mcu, elec.pin_assignments.mcu),
            "pincount": len(devkit_labels),
            "pinlabels": devkit_labels,
            "notes": "Mounted on solderless breadboard (3.3V logic zone)",
        },
    }
    cables: dict[str, Any] = {
        "W_PWR_BUCK": {
            "gauge": "18 AWG",
            "length": 0.20,
            "wirecount": 2,
            "colors": ["RD", "BK"],
            "notes": "OFF-BREADBOARD 18 AWG 24V supply to buck",
        },
        "W_5V_STAR_GND": {
            "gauge": "22 AWG",
            "length": 0.15,
            "wirecount": 2,
            "colors": ["OG", "BK"],
            "notes": "5V logic power and single star-ground to breadboard",
        },
    }
    connections: list[list[dict[str, list[int]]]] = [
        [{"X_PSU_24V": [1, 2]}, {"W_PWR_BUCK": [1, 2]}, {"M_BUCK_5V": [1, 2]}],
        [{"M_BUCK_5V": [3, 4]}, {"W_5V_STAR_GND": [1, 2]}, {"U_DEVKIT": [1, 3]}],
    ]

    spi_cs_by_dev: dict[str, str] = {}
    for bus in elec.buses:
        if bus.protocol == "spi":
            for dev in bus.devices:
                if dev.chip_select_signal:
                    spi_cs_by_dev[dev.id] = dev.chip_select_signal

    for drv in elec.actuator_drivers:
        drv_key = f"M_{drv.id.upper()}"
        drv_pins = [p for p in wired_pins if p.subsystem == drv.id]
        cs_sig = spi_cs_by_dev.get(drv.id)
        if cs_sig and cs_sig in devkit_pin_idx:
            drv_pins.append(next(p for p in wired_pins if p.signal == cs_sig))
        mod_labels = ["VM_24V", "GND_PWR", "GND_LOG"] + [p.signal for p in drv_pins]
        connectors[drv_key] = {
            "type": f"{drv.ic_part} Eval Breakout (OFF-BB)",
            "pincount": len(mod_labels),
            "pinlabels": mod_labels,
            "notes": (
                f"{drv.joint_id} 3-phase FOC driver "
                f"({drv.configured_current_limit_a:.1f}A limit, OFF-BREADBOARD)"
            ),
        }
        pwr_cable = f"W_PWR_{drv.id.upper()}"
        cables[pwr_cable] = {
            "gauge": "18 AWG",
            "length": 0.25,
            "wirecount": 2,
            "colors": ["RD", "BK"],
            "notes": f"OFF-BREADBOARD 18 AWG 24V motor power to {drv.id}",
        }
        connections.append([{"X_PSU_24V": [1, 2]}, {pwr_cable: [1, 2]}, {drv_key: [1, 2]}])

        logic_cable = f"W_JMP_{drv.id.upper()}"
        logic_colors = ["BK"] + [_color_for_pin(p) for p in drv_pins]
        devkit_idxs = [3] + [devkit_pin_idx[p.signal] for p in drv_pins]
        drv_idxs = list(range(3, 3 + len(logic_colors)))
        cables[logic_cable] = {
            "gauge": "22 AWG",
            "length": 0.15,
            "wirecount": len(logic_colors),
            "colors": logic_colors,
            "notes": f"22 AWG DuPont 3.3V logic jumpers to {drv.id}",
        }
        connections.append(
            [
                {"U_DEVKIT": devkit_idxs},
                {logic_cable: list(range(1, len(logic_colors) + 1))},
                {drv_key: drv_idxs},
            ]
        )

    spi_sck = next((p.signal for p in wired_pins if "SPI_SCK" in p.signal), None)
    spi_mosi = next((p.signal for p in wired_pins if "SPI_MOSI" in p.signal), None)
    spi_miso = next((p.signal for p in wired_pins if "SPI_MISO" in p.signal), None)
    drv_id_set = {d.id for d in elec.actuator_drivers}
    for bus in elec.buses:
        if bus.protocol != "spi":
            continue
        for dev in bus.devices:
            if dev.id in drv_id_set or not dev.chip_select_signal:
                continue
            if dev.chip_select_signal not in devkit_pin_idx:
                continue
            enc_key = f"M_{dev.id.upper()}"
            connectors[enc_key] = {
                "type": f"{dev.part or 'SPI'} Breakout (Breadboard)",
                "pincount": 6,
                "pinlabels": ["VDD_3V3", "GND", "SCK", "MOSI", "MISO", "CSN"],
                "notes": f"3.3V SPI sensor ({dev.id})",
            }
            c_name = f"W_JMP_{dev.id.upper()}"
            cables[c_name] = {
                "gauge": "22 AWG",
                "length": 0.20,
                "wirecount": 6,
                "colors": ["RD", "BK", "YE", "GN", "BU", "VT"],
                "notes": f"22 AWG DuPont SPI jumpers to {dev.id}",
            }
            dk_idxs = [
                2,
                3,
                devkit_pin_idx[spi_sck] if spi_sck else 3,
                devkit_pin_idx[spi_mosi] if spi_mosi else 3,
                devkit_pin_idx[spi_miso] if spi_miso else 3,
                devkit_pin_idx[dev.chip_select_signal],
            ]
            connections.append(
                [{"U_DEVKIT": dk_idxs}, {c_name: [1, 2, 3, 4, 5, 6]}, {enc_key: [1, 2, 3, 4, 5, 6]}]
            )

    i2c_pins = [p for p in wired_pins if "I2C" in p.subsystem.upper()]
    if i2c_pins:
        i2c_labels = ["VDD_3V3", "GND"] + [p.signal for p in i2c_pins]
        connectors["M_I2C_SENSORS"] = {
            "type": "INA226 (0x40) + TMP117 (0x48)",
            "pincount": len(i2c_labels),
            "pinlabels": i2c_labels,
            "notes": "Breadboard I2C bus with 4.7 kOhm pull-ups to 3.3V",
        }
        i2c_colors = ["RD", "BK"] + [_color_for_pin(p) for p in i2c_pins]
        cables["W_JMP_I2C"] = {
            "gauge": "22 AWG",
            "length": 0.12,
            "wirecount": len(i2c_colors),
            "colors": i2c_colors,
            "notes": "22 AWG DuPont I2C jumpers (SDA, SCL, ALERT)",
        }
        dk_i2c = [2, 3] + [devkit_pin_idx[p.signal] for p in i2c_pins]
        idx_range = list(range(1, len(i2c_colors) + 1))
        connections.append(
            [{"U_DEVKIT": dk_i2c}, {"W_JMP_I2C": idx_range}, {"M_I2C_SENSORS": idx_range}]
        )

    can_pins = [p for p in wired_pins if "CAN" in p.subsystem.upper()]
    if can_pins:
        can_labels = ["VDD_3V3", "GND"] + [p.signal for p in can_pins]
        connectors["M_CAN_XCVR"] = {
            "type": "SN65HVD230 3.3V CAN Breakout",
            "pincount": len(can_labels),
            "pinlabels": can_labels,
            "notes": "Breadboard 3.3V CAN transceiver (120 Ohm bus terminator)",
        }
        can_colors = ["RD", "BK"] + [_color_for_pin(p) for p in can_pins]
        cables["W_JMP_CAN"] = {
            "gauge": "22 AWG",
            "length": 0.12,
            "wirecount": len(can_colors),
            "colors": can_colors,
            "notes": "22 AWG DuPont CAN TX/RX jumpers",
        }
        dk_can = [2, 3] + [devkit_pin_idx[p.signal] for p in can_pins]
        idx_range = list(range(1, len(can_colors) + 1))
        connections.append(
            [{"U_DEVKIT": dk_can}, {"W_JMP_CAN": idx_range}, {"M_CAN_XCVR": idx_range}]
        )

    safety_pins = [p for p in wired_pins if p.subsystem.lower() == "safety"]
    if safety_pins:
        saf_labels = ["VDD_3V3", "GND"] + [p.signal for p in safety_pins]
        connectors["M_SAFETY_IO"] = {
            "type": "E-Stop and Limit Switches (Breadboard)",
            "pincount": len(saf_labels),
            "pinlabels": saf_labels,
            "notes": "Active-low safety inputs with 10 kOhm pull-ups to 3.3V",
        }
        saf_colors = ["RD", "BK"] + [_color_for_pin(p) for p in safety_pins]
        cables["W_JMP_SAFETY"] = {
            "gauge": "22 AWG",
            "length": 0.15,
            "wirecount": len(saf_colors),
            "colors": saf_colors,
            "notes": "22 AWG DuPont jumpers for E-Stop, safety enable and limits",
        }
        dk_saf = [2, 3] + [devkit_pin_idx[p.signal] for p in safety_pins]
        idx_range = list(range(1, len(saf_colors) + 1))
        connections.append(
            [{"U_DEVKIT": dk_saf}, {"W_JMP_SAFETY": idx_range}, {"M_SAFETY_IO": idx_range}]
        )

    return {
        "metadata": {
            "title": f"{pid} Breadboard and Bench Breakout Wiring",
            "pn": f"{pid}-BB-01",
            "company": "Physical Factory (Auto-generated from spec/icd.yaml)",
        },
        "connectors": connectors,
        "cables": cables,
        "connections": connections,
    }


def build_breadboard_artifacts(
    product_root: Path,
    compile_wireviz: bool = True,
) -> BreadboardArtifacts:
    """Generate `breadboard_viewer.html`, `breadboard_guide.md`, and WireViz YAML."""
    icd_path = product_root / "spec/icd.yaml"
    icd, _req, issues = load_and_validate_icd(icd_path, repo_root=product_root)
    if issues:
        raise RuntimeError(f"ICD invalid: {issues[0].message}")

    icd_sha = compute_sha256(icd_path)
    pid = icd.product_metadata.id
    steps = _build_wiring_steps(icd)

    ecad_art_dir = product_root / "artifacts/ecad"
    ecad_art_dir.mkdir(parents=True, exist_ok=True)

    viewer_path = ecad_art_dir / "breadboard_viewer.html"
    viewer_path.write_text(_build_breadboard_html(icd, icd_sha, steps), encoding="utf-8")

    guide_path = ecad_art_dir / "breadboard_guide.md"
    guide_path.write_text(_build_breadboard_markdown(icd, icd_sha, steps), encoding="utf-8")

    wv_yml = product_root / f"ecad/harnesses/{pid}_breadboard.yml"
    wv_yml.parent.mkdir(parents=True, exist_ok=True)
    wv_dict = _build_breadboard_wireviz_dict(icd)
    header = (
        f"# AUTO-GENERATED FROM spec/icd.yaml — DO NOT EDIT MANUALLY\n"
        f"# Product: {pid} | Source ICD SHA-256: {icd_sha}\n"
    )
    wv_text = header + yaml.safe_dump(wv_dict, sort_keys=False, width=100)
    wv_yml.write_text(wv_text, encoding="utf-8")

    compiled_svg: Path | None = None
    wv_bin = shutil.which("wireviz")
    if compile_wireviz and wv_bin is not None:
        out_dir = product_root / "artifacts/ecad/harnesses"
        out_dir.mkdir(parents=True, exist_ok=True)
        proc = subprocess.run(
            [wv_bin, str(wv_yml), "-o", str(out_dir)],
            capture_output=True,
            text=True,
            check=False,
        )
        if proc.returncode != 0:
            raise RuntimeError(f"WireViz compile failed for {wv_yml.name}:\n{proc.stderr}")
        svg_candidate = out_dir / f"{wv_yml.stem}.svg"
        if svg_candidate.is_file():
            compiled_svg = svg_candidate

    return BreadboardArtifacts(
        guide_md=guide_path,
        viewer_html=viewer_path,
        wireviz_yml=wv_yml,
        compiled_svg=compiled_svg,
    )
