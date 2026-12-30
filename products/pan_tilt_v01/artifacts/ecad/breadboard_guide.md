# Breadboard & Bench Prototyping Guide — `pan_tilt_v01`

> **Interactive Visual Guide (Recommended):** Open `products/pan_tilt_v01/artifacts/ecad/breadboard_viewer.html` in any browser for the clickable ESP32-S3-DevKitC-1 pinout diagram, step-by-step filters, and wire checklist.  
> **Source ICD SHA-256:** `47884ae46a9bd08d5f5669e1cb4120c389fa260df6942269092d94b7a9e30644` · Regenerate with `uv run factory ecad build-breadboard -p pan_tilt_v01`.

---

## Safety Warning: Keep 24 V Off the Breadboard

> **NEVER route `VBUS_24V` (24.0 V, up to 4.0 A) or 3-phase motor wires through a solderless breadboard.**  
> Use **18 AWG wire + Wago 221 / screw terminals** for 24 V power and motor drivers; put only `3.3 V` logic & sensors on the breadboard tied via **one star-ground (`GND`)**.

---

## COTS Breakout Shopping List (BOM)

| Qty | Module | Spec / Part | Zone |
| :---: | :--- | :--- | :--- |
| 1 | MCU DevKit | **ESP32-S3-DevKitC-1 (USB-C)** (`ESP32-S3-WROOM-1`) | Breadboard (3.3 V) |
| 1 | `pan` Motor Driver | **TI DRV8316REVM / SimpleFOC Mini 3-Phase BLDC Breakout (OFF-BREADBOARD)** (`>= 40 V`, `2.5 A`) | Off-Breadboard (18 AWG) |
| 1 | `tilt` Motor Driver | **TI DRV8316REVM / SimpleFOC Mini 3-Phase BLDC Breakout (OFF-BREADBOARD)** (`>= 40 V`, `2.5 A`) | Off-Breadboard (18 AWG) |
| 2 | `AS5048A` Breakout | **AS5048A 14-bit Magnetic SPI Encoder Breakout + Diametric Magnet** | Breadboard (3.3 V) |
| 1 | `INA226` Breakout | **INA226 High-Side I2C Current/Voltage Monitor Breakout** | Breadboard (3.3 V) |
| 1 | `SN65HVD230` Breakout | **SN65HVD230 3.3V CAN Bus Transceiver Breakout** | Breadboard (3.3 V) |
| 1 | `TMP117` Breakout | **TMP117 High-Accuracy I2C Temperature Sensor Breakout** | Breadboard (3.3 V) |
| 1 | `24V -> 5V` Buck | Synchronous buck (`>= 36 V` in, `5 V / 1.5 A` out) | Off-Breadboard -> 5 V |
| 1 | Protection Kit | Inline `4 A` fuse + `SMBJ24A` TVS + `100 uF / 50 V` cap | Off-Breadboard (24 V) |
| 1 | Passives & Wires | `2x 4.7 kOhm` (I2C), `120 Ohm` (CAN), `10 kOhm` pull-ups, NC E-Stop, `18 AWG` silicone wire, `22 AWG` DuPont jumpers, Wago 221 | Both Zones |

**Do NOT wire to reserved ESP32-S3 pins:** `GPIO0, GPIO3, GPIO26, GPIO27, GPIO28, GPIO29, GPIO30, GPIO31, GPIO32, GPIO45, GPIO46`.

---

## Step 1 · Power & Star Ground

Wire 24V motor power strictly off-breadboard with 18 AWG wire and Wago/screw terminals. Bring only regulated 5V/3.3V and one star-GND onto the breadboard rails.

> **Warning:** NEVER connect 24V (4A) or motor phases to breadboard strips — breadboard contacts are rated <= 0.5-1A.

| From (DevKit Side & Pin) | Signal | To (Breakout Pin) | Wire | Zone |
| :--- | :--- | :--- | :---: | :---: |
| **Bench PSU (+24V)** (OFF-BREADBOARD) | `VBUS_24V` | Inline 4A Fuse -> Wago 24V Bus (+ SMBJ24A TVS + 100uF/50V cap) | Red (18 AWG) | `OFF-BREADBOARD` |
| **Bench PSU (GND)** (OFF-BREADBOARD) | `GND_PWR` | Wago Star-GND Bus (common return) | Black (18 AWG) | `OFF-BREADBOARD` |
| **Wago 24V / Star-GND** (OFF-BREADBOARD) | `24V -> 5V Buck` | 24V->5V Buck Module VIN+ / GND | Red (18 AWG) | `OFF-BREADBOARD` |
| **5V Buck VOUT+** (Left J1 · Pin 21) | `5V_IN` | ESP32-S3-DevKitC-1 `5V` pin | Orange (22 AWG) | `BREADBOARD` |
| **Wago Star-GND** (Left J1 · Pin 22) | `STAR_GND` | Breadboard Blue `(-)` Rail -> DevKit `GND` | Black (18 AWG) | `STAR-GND` |
| **DevKit `3V3` pin** (Left J1 · Pin 1) | `VLOGIC_3V3` | Breadboard Red `(+)` 3.3V Logic Rail | Red (22 AWG) | `BREADBOARD` |
| **Wago 24V & Star-GND** (OFF-BREADBOARD) | `DRV_PAN_VM` | DRV_PAN (DRV8316) `VM` & `PGND` screw terminals | Red (18 AWG) | `OFF-BREADBOARD` |
| **Wago 24V & Star-GND** (OFF-BREADBOARD) | `DRV_TILT_VM` | DRV_TILT (DRV8316) `VM` & `PGND` screw terminals | Red (18 AWG) | `OFF-BREADBOARD` |

## Step 2 · Pan Driver (DRV8316)

Connect 3.3V PWM, fault, sleep, current-sense, and SPI CS logic jumpers from ESP32-S3 to the off-breadboard DRV_PAN (DRV8316) breakout. Connect the 3 BLDC motor wires directly to its screw terminals.

| From (DevKit Side & Pin) | Signal | To (Breakout Pin) | Wire | Zone |
| :--- | :--- | :--- | :---: | :---: |
| **Breadboard GND Rail** (Left J1 · Pin 22) | `LOGIC_GND` | DRV_PAN Logic `GND` header pin | Black (22 AWG) | `LOGIC -> OFF-BB` |
| **GPIO1** (Right J3 · Pin 4) | `PAN_ISENSE_ADC` | DRV_PAN (DRV8316) -> `ISENSE_ADC` | Brown (22 AWG) | `LOGIC -> OFF-BB` |
| **GPIO4** (Left J1 · Pin 4) | `PAN_PWM_A` | DRV_PAN (DRV8316) -> `PWM_A` | Yellow (22 AWG) | `LOGIC -> OFF-BB` |
| **GPIO5** (Left J1 · Pin 5) | `PAN_PWM_B` | DRV_PAN (DRV8316) -> `PWM_B` | Green (22 AWG) | `LOGIC -> OFF-BB` |
| **GPIO6** (Left J1 · Pin 6) | `PAN_PWM_C` | DRV_PAN (DRV8316) -> `PWM_C` | Blue (22 AWG) | `LOGIC -> OFF-BB` |
| **GPIO7** (Left J1 · Pin 7) | `PAN_DRV_NSLEEP` | DRV_PAN (DRV8316) -> `DRV_NSLEEP` | Violet (22 AWG) | `LOGIC -> OFF-BB` |
| **GPIO8** (Left J1 · Pin 12) | `PAN_DRV_NFAULT` | DRV_PAN (DRV8316) -> `DRV_NFAULT` | White (22 AWG) | `LOGIC -> OFF-BB` |
| **GPIO40** (Right J3 · Pin 8) | `DRV_PAN_CS_N` | DRV_PAN (DRV8316) -> `DRV_CS_N` | Violet (22 AWG) | `LOGIC -> OFF-BB` |

## Step 3 · Tilt Driver (DRV8316)

Connect 3.3V PWM, fault, sleep, current-sense, and SPI CS logic jumpers from ESP32-S3 to the off-breadboard DRV_TILT (DRV8316) breakout. Connect the 3 BLDC motor wires directly to its screw terminals.

| From (DevKit Side & Pin) | Signal | To (Breakout Pin) | Wire | Zone |
| :--- | :--- | :--- | :---: | :---: |
| **Breadboard GND Rail** (Left J1 · Pin 22) | `LOGIC_GND` | DRV_TILT Logic `GND` header pin | Black (22 AWG) | `LOGIC -> OFF-BB` |
| **GPIO2** (Right J3 · Pin 5) | `TILT_ISENSE_ADC` | DRV_TILT (DRV8316) -> `ISENSE_ADC` | Brown (22 AWG) | `LOGIC -> OFF-BB` |
| **GPIO9** (Left J1 · Pin 15) | `TILT_PWM_A` | DRV_TILT (DRV8316) -> `PWM_A` | Yellow (22 AWG) | `LOGIC -> OFF-BB` |
| **GPIO10** (Left J1 · Pin 16) | `TILT_PWM_B` | DRV_TILT (DRV8316) -> `PWM_B` | Green (22 AWG) | `LOGIC -> OFF-BB` |
| **GPIO11** (Left J1 · Pin 17) | `TILT_PWM_C` | DRV_TILT (DRV8316) -> `PWM_C` | Blue (22 AWG) | `LOGIC -> OFF-BB` |
| **GPIO12** (Left J1 · Pin 18) | `TILT_DRV_NSLEEP` | DRV_TILT (DRV8316) -> `DRV_NSLEEP` | Violet (22 AWG) | `LOGIC -> OFF-BB` |
| **GPIO13** (Left J1 · Pin 19) | `TILT_DRV_NFAULT` | DRV_TILT (DRV8316) -> `DRV_NFAULT` | White (22 AWG) | `LOGIC -> OFF-BB` |
| **GPIO41** (Right J3 · Pin 7) | `DRV_TILT_CS_N` | DRV_TILT (DRV8316) -> `DRV_CS_N` | Violet (22 AWG) | `LOGIC -> OFF-BB` |

## Step 4 · SPI Encoders (AS5048A)

Wire shared SCK, MOSI, MISO lines on adjacent Right-header pins (GPIO35–37), then run one dedicated violet CS jumper to each AS5048A magnetic encoder breakout.

| From (DevKit Side & Pin) | Signal | To (Breakout Pin) | Wire | Zone |
| :--- | :--- | :--- | :---: | :---: |
| **Breadboard 3.3V & GND Rails** (Left J1 · Pin 1 / 22) | `3.3V / GND` | VDD & GND on every encoder (ENC_PAN (AS5048A), ENC_TILT (AS5048A)) | Red (22 AWG) | `BREADBOARD` |
| **GPIO35** (Right J3 · Pin 13) | `ENC_SPI_MOSI` | Shared SPI `MOSI` row -> all encoders (ENC_PAN (AS5048A), ENC_TILT (AS5048A)) | Green (22 AWG) | `BREADBOARD` |
| **GPIO36** (Right J3 · Pin 12) | `ENC_SPI_SCK` | Shared SPI `SCK` row -> all encoders (ENC_PAN (AS5048A), ENC_TILT (AS5048A)) | Yellow (22 AWG) | `BREADBOARD` |
| **GPIO37** (Right J3 · Pin 11) | `ENC_SPI_MISO` | Shared SPI `MISO` row -> all encoders (ENC_PAN (AS5048A), ENC_TILT (AS5048A)) | Blue (22 AWG) | `BREADBOARD` |
| **GPIO38** (Right J3 · Pin 10) | `ENC_PAN_CS_N` | ENC_PAN (AS5048A) -> dedicated `CSn` pin | Violet (22 AWG) | `BREADBOARD` |
| **GPIO39** (Right J3 · Pin 9) | `ENC_TILT_CS_N` | ENC_TILT (AS5048A) -> dedicated `CSn` pin | Violet (22 AWG) | `BREADBOARD` |

## Step 5 · I2C Telemetry (INA226 + TMP117)

Place INA226 (0x40) and TMP117 (0x48) breakouts on the breadboard and wire SDA (GPIO15) + SCL (GPIO16) with 4.7 kOhm pull-ups to 3.3V.

| From (DevKit Side & Pin) | Signal | To (Breakout Pin) | Wire | Zone |
| :--- | :--- | :--- | :---: | :---: |
| **Breadboard 3.3V & GND Rails** (Left J1 · Pin 1 / 22) | `3.3V / GND` | VCC & GND on INA226 (0x40) and TMP117 (0x48) breakouts | Red (22 AWG) | `BREADBOARD` |
| **GPIO15** (Left J1 · Pin 8) | `SYS_I2C_SDA` | INA226 `SDA` + TMP117 `SDA` (+ 4.7 kOhm pull-up to 3.3V) | Blue (22 AWG) | `BREADBOARD` |
| **GPIO16** (Left J1 · Pin 9) | `SYS_I2C_SCL` | INA226 `SCL` + TMP117 `SCL` (+ 4.7 kOhm pull-up to 3.3V) | Yellow (22 AWG) | `BREADBOARD` |
| **GPIO42** (Right J3 · Pin 6) | `INA226_ALERT_N` | INA226 `ALERT` (+ 10 kOhm pull-up to 3.3V) | White (22 AWG) | `BREADBOARD` |

## Step 6 · CAN Bus (SN65HVD230)

Wire TX (GPIO17) and RX (GPIO18) to the 3.3V SN65HVD230 breakout. Twist CAN_H and CAN_L to your USB-CAN adapter with 120 Ohm termination.

| From (DevKit Side & Pin) | Signal | To (Breakout Pin) | Wire | Zone |
| :--- | :--- | :--- | :---: | :---: |
| **Breadboard 3.3V & GND Rails** (Left J1 · Pin 1 / 22) | `3.3V / GND` | SN65HVD230 CAN Breakout `VCC` & `GND` | Red (22 AWG) | `BREADBOARD` |
| **GPIO17** (Left J1 · Pin 10) | `CAN_TX` | SN65HVD230 `CTX / D` | Green (22 AWG) | `BREADBOARD` |
| **GPIO18** (Left J1 · Pin 11) | `CAN_RX` | SN65HVD230 `CRX / R` | White (22 AWG) | `BREADBOARD` |

## Step 7 · E-Stop & Safety Inputs

Wire hardware E-Stop, safety enable output, and any rail end-stop switches. Test every switch with the 24V PSU turned OFF before enabling motion.

| From (DevKit Side & Pin) | Signal | To (Breakout Pin) | Wire | Zone |
| :--- | :--- | :--- | :---: | :---: |
| **GPIO14** (Left J1 · Pin 20) | `SAFETY_ENABLE_OUT` | Driver `nSLEEP` / Hardware Enable Gate | Orange (22 AWG) | `BREADBOARD` |
| **GPIO21** (Right J3 · Pin 18) | `ESTOP_SENSE_IN` | NC E-Stop Switch -> `COM` (other side to GND) + 10 kOhm pull-up to 3.3V | Orange (22 AWG) | `BREADBOARD` |

## On-Board DevKit Pins (No Jumper Wire Needed)

| DevKit Pin | Signal | Built-In Function |
| :--- | :--- | :--- |
| `GPIO19` (Right J3 · Pin 20) | `USB_D_MINUS` | Native USB-C port |
| `GPIO20` (Right J3 · Pin 19) | `USB_D_PLUS` | Native USB-C port |
| `GPIO48` (Right J3 · Pin 16) | `STATUS_LED` | On-board RGB Status LED |

---

## Safe 5-Step Power-On Smoke Test

1. **Power-Off Continuity:** Verify zero short across `24V/GND` and `3.3V/GND`.
2. **USB-Only Logic (24V OFF):** Plug USB-C into DevKit; measure `3.3 V` on rail.
3. **I2C & SPI Scan (24V OFF):** Verify `INA226 (0x40)`, `TMP117 (0x48)`, and `AS5048A` counts change when rotated by hand.
4. **Current-Limited 24V:** Set bench PSU to `24.0 V / 0.50 A limit`; verify `< 0.15 A` idle draw and `nFAULT` HIGH.
5. **HIL Dry-Run First:** Keep hand on E-Stop, run `uv run factory eval hil -p pan_tilt_v01 --dry-run` before enabling live motion.
