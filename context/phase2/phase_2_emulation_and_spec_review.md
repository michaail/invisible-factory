# Phase 2 Trade Study: `R-10` Emulation (`ESP32-S3`) & `SC-04` Spec Promotion Review

**Document Purpose:** Close WS-5 of [phase_2_hardware_bringup_plan.md](./phase_2_hardware_bringup_plan.md) by documenting the `ESP32-S3` instruction-level SiL emulation trade-off (`R-10`) and staging the exact additive updates proposed when promoting `context/foundation/factory-spec.yaml` from `status: draft` to `v0.1` (`SC-04`).

---

## 1. `R-10` Instruction-Level SiL Emulation Trade Study (`ESP32-S3` Xtensa LX7)

`context/foundation/factory-spec.yaml` defines two SiL modes under `adapters.software_and_eval.sil_runner.modes`:
- `fast_loop: host_compiled_hal_with_mujoco` — **Active in v0.1/v0.2** (`libpan_tilt_core.so` linked into `MuJoCo` via `ctypes`, executing 8 scenarios in `< 2 s`).
- `fidelity_loop: renode_elf_emulation_with_mujoco` — **Assessed below for `ESP32-S3`**:

| Emulator Option | Xtensa LX7 (`ESP32-S3`) Support | Peripheral Models (`TWAI`, `SPI2`, `I2C0`, `MCPWM`) | MuJoCo Co-Simulation Effort | Recommendation |
| :--- | :--- | :--- | :--- | :--- |
| **Espressif `qemu-system-xtensa`** | **First-party maintained** (`esp32s3` machine target) | Good UART, SPI flash, I2C, timers; limited MCPWM FOC waveform modeling | Medium (socket/UART bridge to MuJoCo) | **Recommended** for nightly `ESP32-S3` ELF boot + protocol smoke tests |
| **Renode** | Partial / community Xtensa (`ESP32` / `ESP32-C3` RISC-V stronger than `S3`) | Strong on ARM Cortex-M (`STM32`) and RISC-V (`ESP32-C3`/`C6`) | High for `ESP32-S3` custom MCPWM/TWAI peripherals | Use if a future product revision migrates to RISC-V (`ESP32-C6`/`P4`) or `STM32` |
| **Host-Compiled C11 HAL (`D-05` Option A)** | N/A (portable C11 `firmware/src/` + `telemetry_wire.c`) | Deterministic mock HAL (`sil_bridge.c`), bit-exact proto3 wire checks | **Zero friction, 1000 Hz deterministic** | Keep as mandatory blocking PR gate |

**Decision:** Keep `fast_loop` (`host_compiled_hal_with_mujoco`) as the blocking PR gate, adopt `qemu-system-xtensa` for optional nightly `ESP32-S3` ELF boot tests in Phase 3, and retain strict `hal_isolation: mandatory` enforced by Stage 5 (`check_hal_isolation`).

---

## 2. Proposed Additive Diff for `context/foundation/factory-spec.yaml` (`SC-04` — Pending Explicit User Approval)

Per Phase 0 triage governance, `context/foundation/factory-spec.yaml` has **not** been modified automatically. When you approve promoting `factory-spec.yaml` from `status: draft` to `status: active`:

1. `metadata.status`: `draft` → `active`
2. `adapters.software_and_eval.sil_runner.modes.fidelity_loop`: `renode_elf_emulation_with_mujoco` → `qemu_xtensa_or_renode_elf_with_mujoco`
3. `adapters.software_and_eval.hil_runner.interfaces`: append `usb_jtag_esptool` alongside `swd_flasher`
4. `adapters.software_and_eval`: optionally note `digital_twin_ui: [viser, lichtblick_mcap_foxglove]` per `P2-D01`.
