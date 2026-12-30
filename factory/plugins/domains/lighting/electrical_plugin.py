"""Stage 4 LED Strip Voltage-Drop, Power-Injection & Physical Length ElectricalRulePlugin."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

from factory.core.diagnostics import GateIssue
from factory.icd.models import ICDDocument
from factory.plugins.domains.lighting.spec_plugin import LightingExtension


class LedVdropAndInjectionPlugin:
    """Verifies LED strip length fits brownfield `CHN_*` spline and DC voltage drop <= limit."""

    plugin_id = "led_vdrop_and_injection"

    def verify_electrical(
        self, product_root: Path, icd: ICDDocument, sim_context: dict[str, Any]
    ) -> list[GateIssue]:
        _ = sim_context
        raw_ext = icd.extensions.get("lighting")
        if raw_ext is None:
            return []
        ext = LightingExtension.model_validate(raw_ext)

        mp_path = product_root / "artifacts/mcad/mass_properties.json"
        sem_frames: dict[str, Any] = {}
        if mp_path.is_file():
            mp = json.loads(mp_path.read_text(encoding="utf-8"))
            sem_frames = dict(mp.get("semantic_frames", {}))

        rails = {r.id: r for r in icd.electrical_architecture.power_rails}
        issues: list[GateIssue] = []

        for ch in ext.led_channels:
            rail = rails[ch.supply_rail]
            # 1. Cross-check strip physical length against brownfield `CHN_*` arc_length_mm
            req_len_mm = (ch.pixel_count / ch.pixels_per_meter) * 1000.0
            anchor = sem_frames.get(ch.cad_channel_anchor)
            if isinstance(anchor, dict) and "arc_length_mm" in anchor:
                avail_mm = float(anchor["arc_length_mm"])
                if req_len_mm > avail_mm + 5.0:
                    issues.append(
                        GateIssue(
                            stage=4,
                            plugin_id=self.plugin_id,
                            category="led_strip_exceeds_cad_channel",
                            message=(
                                f"LED channel '{ch.id}' requires {req_len_mm:.1f} mm "
                                f"({ch.pixel_count} px @ {ch.pixels_per_meter:.0f}/m) > "
                                f"{ch.cad_channel_anchor} arc length {avail_mm:.1f} mm"
                            ),
                        )
                    )
                strip_len_m = req_len_mm / 1000.0
            else:
                strip_len_m = req_len_mm / 1000.0

            # 2. Distributed DC voltage drop along strip buses with N power-injection points:
            # Uniform current draw along segment of length L_seg = L / (2*N - 1 or N) ->
            # V_drop = 0.5 * (2 * R_per_m * L_seg) * I_seg = R_per_m * L_seg * I_seg
            ch_raw_i = (ch.pixel_count * ch.max_ma_per_pixel) / 1000.0
            ch_eff_i = min(ch_raw_i, ext.abl_current_limit_a)
            # Single-end feed: L_seg = L; dual-end feed (2 points): L_seg = L / 2, I_seg = I / 2
            segs = max(1, ch.power_injection_points)
            l_seg_m = strip_len_m / segs
            i_seg_a = ch_eff_i / segs
            v_drop = ch.strip_ohm_per_m * l_seg_m * i_seg_a
            v_drop_pct = 100.0 * v_drop / max(rail.nominal_v, 1e-6)
            if v_drop_pct > ch.max_voltage_drop_pct + 1e-6:
                needed_pts = math.ceil(math.sqrt(v_drop_pct / ch.max_voltage_drop_pct) * segs)
                issues.append(
                    GateIssue(
                        stage=4,
                        plugin_id=self.plugin_id,
                        category="led_voltage_drop_exceeded",
                        message=(
                            f"LED channel '{ch.id}' ({ch.pixel_count} px, {ch_eff_i:.2f} A on "
                            f"{rail.nominal_v:.1f} V) drops {v_drop:.3f} V ({v_drop_pct:.2f}% > "
                            f"{ch.max_voltage_drop_pct:.1f}% limit; increase power_injection_points"
                            f" to >= {needed_pts})"
                        ),
                    )
                )

            # 3. Verify rail max current accommodates ABL limit
            if ext.abl_current_limit_a > rail.max_current_a + 1e-6:
                issues.append(
                    GateIssue(
                        stage=4,
                        plugin_id=self.plugin_id,
                        category="abl_exceeds_rail_current",
                        message=(
                            f"ABL limit {ext.abl_current_limit_a:.2f} A exceeds rail "
                            f"'{rail.id}' max_current_a ({rail.max_current_a:.2f} A)"
                        ),
                    )
                )

        return issues
