"""Build precision multi-LOD chains for all 27 Wave 1A GT3 static meshes (3 cars x 9 meshes).

Run headless with UE 5.9 editor commandlet (StaticMeshEditorSubsystem):
  UnrealEditor-Cmd.exe UnrealTour.uproject \
      -ExecutePythonScript=Tools/Vehicle/OptimizeWave1AGt3LODs.py \
      -unattended -nop4 -nosplash -NullRHI
"""
import json
import os
from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
PREFIXES = ["MercedesAmgGT3Evo", "BmwM4GT3", "McLaren720SGT3"]

SHELL_LODS = [
    (1.00,  1.00),  # LOD0: Hero Showroom 70mm telephoto (pinned via ForcedLodModel=1)
    (0.26,  0.85),  # LOD1: ~100-115k tris — Gameplay chase cam & close drafting
    (0.085, 0.35),  # LOD2:  ~34-38k tris — Mid-range AI cars (35-65 m)
    (0.030, 0.14),  # LOD3:  ~12-14k tris — Far AI cars (65 m+)
]

WHEEL_LODS = [
    (1.00, 1.00),
    (0.50, 0.32),
    (0.30, 0.12),
]

BRAKE_LODS = [
    (1.00, 1.00),
    (0.35, 0.22),
    (0.15, 0.08),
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

    # Keep HWRT bound to rendering LODs (RayTracingProxy disabled) so Track LOD1 rasterization
    # (bOverrideMinLOD=true, MinLOD=1, ForcedLodModel=2) matches the exact LOD1 HWRT BLAS
    # while Showroom hero (bShowroomHeroLOD=true) retains lossless LOD0.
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
                u.log(f"[OptimizeWave1AGt3LODs] {path}: aligned rendering-LOD HWRT & excluded {excluded_slot} slot {slot_idx} across {built} LODs")

    assert assets.save_loaded_asset(sm, False), f"Failed saving {path}"
    sizes = sub.get_lod_screen_sizes(sm)
    lods_info = [
        {"lod": i, "screen_size": round(float(sizes[i]), 3), "verts": int(sub.get_number_verts(sm, i))}
        for i in range(built)
    ]
    summary = ", ".join(f"LOD{d['lod']}(ss={d['screen_size']:.2f},v={d['verts']})" for d in lods_info)
    u.log(f"[OptimizeWave1AGt3LODs] {path}: {summary}")
    return lods_info


def optimize_car(sub, assets, prefix):
    dest = f"/Game/Vehicle/{prefix}"
    report = {}
    report[f"SM_{prefix}_Shell"] = configure_mesh_lods(sub, assets, f"{dest}/SM_{prefix}_Shell", SHELL_LODS)
    if os.getenv("WAVE1A_SHELL_ONLY") != "1":
        for corner in ("FL", "FR", "RL", "RR"):
            wname = f"SM_{prefix}_Wheel{corner}"
            wpath = f"{dest}/{wname}"
            report[wname] = configure_mesh_lods(sub, assets, wpath, WHEEL_LODS)
            bb = assets.load_asset(wpath).get_bounding_box()
            assert abs(bb.max.z - 34.0) < 0.6 and abs(bb.min.z + 34.0) < 0.6, (
                f"{wpath} rolling radius drifted: z={bb.min.z:.3f}..{bb.max.z:.3f}"
            )
        for corner in ("FL", "FR", "RL", "RR"):
            bname = f"SM_{prefix}_Brake{corner}"
            report[bname] = configure_mesh_lods(sub, assets, f"{dest}/{bname}", BRAKE_LODS)

    out_dir = ROOT / "Saved" / prefix
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "ue_lods_report.json").write_text(
        json.dumps(report, indent=2) + "\n", encoding="utf-8"
    )
    u.log(f"[OptimizeWave1AGt3LODs] Precision multi-LODs built & saved for {prefix}.")


def main():
    assets = u.EditorAssetLibrary
    sub = u.get_editor_subsystem(u.StaticMeshEditorSubsystem)
    assert sub is not None, "StaticMeshEditorSubsystem unavailable; run with -ExecutePythonScript="
    only = os.getenv("WAVE1A_CAR", "").strip()
    for prefix in PREFIXES:
        if only and prefix.lower() != only.lower():
            continue
        optimize_car(sub, assets, prefix)
    u.log("[OptimizeWave1AGt3LODs] All Wave 1A GT3 multi-LOD chains complete.")


if __name__ == "__main__":
    main()
