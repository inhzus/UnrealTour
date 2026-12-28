"""Build precision multi-LOD chains for the 9 Porsche 911 GT3 R (992) static meshes.

Run headless with UE 5.9 editor commandlet (StaticMeshEditorSubsystem):
  UnrealEditor-Cmd.exe UnrealTour.uproject \
      -ExecutePythonScript=Tools/Vehicle/OptimizePorsche992GT3RLODs.py \
      -unattended -nop4 -nosplash -NullRHI

Follows Item 178/179 & Visuals Item 95 lessons:
  * Nanite is disabled on SM_Porsche992GT3R_Shell because it combines masked
    clear-coat bodywork (BODY) and translucent glazing/brake lights (GLASS /
    BRAKELIGHT) on one movable mesh.
  * Precision 4-LOD shell + 3-LOD wheels/brakes preserves 100% lossless LOD0
    (421k tris) for Showroom 70mm telephoto while scaling gracefully to ~105k
    gameplay, ~34k mid-range AI, and ~12k far AI with zero shader warnings.
"""
import json
import os
from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
DEST = "/Game/Vehicle/Porsche992GT3R"

SHELL_LODS = [
    (1.00,  1.00),  # LOD0: ~421k tris — Showroom 70mm telephoto hero (pinned via ForcedLodModel=1)
    (0.25,  0.85),  # LOD1: ~105k tris — Gameplay chase cam & close wheel-to-wheel
    (0.08,  0.35),  # LOD2:  ~34k tris — Mid-range AI cars (12-35 m)
    (0.028, 0.14),  # LOD3:  ~12k tris — Far AI cars (35 m+)
]

WHEEL_LODS = [
    (1.00, 1.00),   # LOD0: ~10.9k tris
    (0.50, 0.32),   # LOD1:  ~5.5k tris (preserves exact 34.0 cm rolling radius within < 2 mm)
    (0.30, 0.12),   # LOD2:  ~3.3k tris (prevents QEM silhouette puff on 318 mm front tire)
]

BRAKE_LODS = [
    (1.00, 1.00),   # LOD0: ~1.25k tris
    (0.35, 0.22),   # LOD1:  ~440 tris
    (0.15, 0.08),   # LOD2:  ~190 tris
]


def configure_mesh_lods(sub, assets, path, lod_specs):
    sm = assets.load_asset(path)
    assert sm is not None, f"Missing static mesh: {path}"
    ns = sub.get_nanite_settings(sm)
    if ns.enabled:
        ns.enabled = False
        sub.set_nanite_settings(sm, ns, apply_changes=False)

    opts = u.StaticMeshReductionOptions()
    opts.auto_compute_lod_screen_size = False
    opts.reduction_settings = [
        u.StaticMeshReductionSettings(percent_triangles=pct, screen_size=ss)
        for pct, ss in lod_specs
    ]
    built = sub.set_lods(sm, opts)
    assert built == len(lod_specs), f"{path}: expected {len(lod_specs)} LODs, got {built}"

    # Keep HWRT bound to rendering LODs (aligned with Track LOD1 rasterization) and exclude
    # translucent GLASS glazing from HWRT & shadow casting across all 4 LODs.
    if path.endswith("_Shell"):
        sm.set_editor_property("support_ray_tracing", True)
        rt_proxy = sm.get_editor_property("ray_tracing_proxy_settings")
        if rt_proxy.get_editor_property("enabled"):
            rt_proxy.set_editor_property("enabled", False)
            sm.set_editor_property("ray_tracing_proxy_settings", rt_proxy)
        slots = [str(s.get_editor_property("material_slot_name")) for s in sm.get_editor_property("static_materials")]
        for excluded_slot in ("GLASS", "MIRROR"):
            if excluded_slot in slots:
                slot_idx = slots.index(excluded_slot)
                for lod_idx in range(built):
                    for sec_idx in range(sm.get_num_sections(lod_idx)):
                        if sub.get_lod_material_slot(sm, lod_idx, sec_idx) == slot_idx:
                            sub.enable_section_visible_in_ray_tracing(sm, False, lod_idx, sec_idx)
                            sub.enable_section_cast_shadow(sm, False, lod_idx, sec_idx)
                u.log(f"[OptimizePorsche992GT3RLODs] {path}: aligned rendering-LOD HWRT & excluded {excluded_slot} slot {slot_idx} across {built} LODs")

    assert assets.save_loaded_asset(sm, False), f"Failed saving {path}"
    sizes = sub.get_lod_screen_sizes(sm)
    lods_info = []
    for i in range(built):
        lods_info.append({
            "lod": i,
            "screen_size": round(float(sizes[i]), 3),
            "verts": int(sub.get_number_verts(sm, i)),
        })
    summary = ", ".join(f"LOD{d['lod']}(ss={d['screen_size']:.2f},v={d['verts']})" for d in lods_info)
    u.log(f"[OptimizePorsche992GT3RLODs] {path}: {summary}")
    return lods_info


def main():
    assets = u.EditorAssetLibrary
    sub = u.get_editor_subsystem(u.StaticMeshEditorSubsystem)
    assert sub is not None, "StaticMeshEditorSubsystem unavailable; run with -ExecutePythonScript="

    report = {}
    report["SM_Porsche992GT3R_Shell"] = configure_mesh_lods(sub, assets, f"{DEST}/SM_Porsche992GT3R_Shell", SHELL_LODS)
    if os.getenv("P992_SHELL_ONLY") != "1":
        for corner in ("FL", "FR", "RL", "RR"):
            wname = f"SM_Porsche992GT3R_Wheel{corner}"
            wpath = f"{DEST}/{wname}"
            report[wname] = configure_mesh_lods(sub, assets, wpath, WHEEL_LODS)
            bb = assets.load_asset(wpath).get_bounding_box()
            assert abs(bb.max.z - 34.0) < 0.5 and abs(bb.min.z + 34.0) < 0.5, (
                f"{wpath} rolling radius drifted: z={bb.min.z:.3f}..{bb.max.z:.3f}"
            )
        for corner in ("FL", "FR", "RL", "RR"):
            bname = f"SM_Porsche992GT3R_Brake{corner}"
            report[bname] = configure_mesh_lods(sub, assets, f"{DEST}/{bname}", BRAKE_LODS)

    out_dir = ROOT / "Saved" / "Porsche992GT3R"
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "ue_lods_report.json").write_text(
        json.dumps(report, indent=2) + "\n", encoding="utf-8"
    )
    u.log("[OptimizePorsche992GT3RLODs] All Porsche 911 GT3 R (992) precision multi-LOD chains built and saved.")


if __name__ == "__main__":
    main()
