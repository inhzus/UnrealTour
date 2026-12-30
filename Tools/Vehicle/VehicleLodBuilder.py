"""Shared exterior-only GT3 shell multi-LOD builder (Item 554 Option A SSOT).

Builds a 4-LOD chain on GT3 *_Shell static meshes where:
  - LOD0: 100% lossless Showroom hero (all slots including INTERIOR & MIRROR).
  - LOD1: High-detail track HeroClose mesh reduced from LOD0 with HIGHEST silhouette
          and HIGH texture/shading importance (all slots intact, MIRROR preserved).
  - LOD2: Exterior-only (~45-52k tris) built by stripping hidden INTERIOR, INSIDE,
          and sub-pixel MIRROR polygons from a temporary LOD0 MeshDescription copy,
          leaving exact slots [0:BODY, 1:CHASSIS, 2:GLASS, 3:BRAKELIGHT] mapped 1:1
          with HIGHEST silhouette, HIGH texture/shading, and 0.05 cm seam welding.
  - LOD3: Exterior-only (~22-28k tris) reduced cleanly from exterior-only LOD2 with
          HIGHEST silhouette, HIGH texture/shading, and 0.05 cm seam welding.

GLASS and MIRROR sections are excluded from HWRT BLAS and shadow casting across all
4 LODs, and RayTracingProxy is kept disabled so HWRT tracks the active rendering LOD.
"""
import unreal as u

STRIPPED_DISTANT_SLOTS = ("INTERIOR", "INSIDE", "MIRROR")
EXCLUDED_RT_SHADOW_SLOTS = ("GLASS", "MIRROR")
LOD_WELDING_THRESHOLD_CM = 0.05

# Per-car calibrated shell LOD specs:
#   lod1_pct: fraction of LOD0 total tris (~88k-146k)
#   lod2_ext_pct: fraction of exterior-only tris (~48k-51k)
#   lod3_from_lod2_pct: fraction of LOD2 tris (~24k-26k)
#   screen_sizes: [LOD0, LOD1, LOD2, LOD3]
GT3_SHELL_SPECS = {
    "SM_GT3_Shell": {
        "lod1_pct": 0.20,
        "lod2_ext_pct": 0.095,
        "lod3_from_lod2_pct": 0.50,
        "screen_sizes": [1.00, 0.85, 0.40, 0.16],
    },
    "SM_Porsche992GT3R_Shell": {
        "lod1_pct": 0.25,
        "lod2_ext_pct": 0.34,
        "lod3_from_lod2_pct": 0.52,
        "screen_sizes": [1.00, 0.85, 0.40, 0.16],
    },
    "SM_MercedesAmgGT3Evo_Shell": {
        "lod1_pct": 0.26,
        "lod2_ext_pct": 0.32,
        "lod3_from_lod2_pct": 0.52,
        "screen_sizes": [1.00, 0.85, 0.40, 0.16],
    },
    "SM_BmwM4GT3_Shell": {
        "lod1_pct": 0.26,
        "lod2_ext_pct": 0.135,
        "lod3_from_lod2_pct": 0.52,
        "screen_sizes": [1.00, 0.85, 0.40, 0.16],
    },
    "SM_McLaren720SGT3_Shell": {
        "lod1_pct": 0.26,
        "lod2_ext_pct": 0.31,
        "lod3_from_lod2_pct": 0.52,
        "screen_sizes": [1.00, 0.85, 0.40, 0.16],
    },
}


def _apply_shell_rt_and_shadow_flags(sub, sm, built_lods):
    sm.set_editor_property("support_ray_tracing", True)
    rt_proxy = sm.get_editor_property("ray_tracing_proxy_settings")
    if rt_proxy.get_editor_property("enabled"):
        rt_proxy.set_editor_property("enabled", False)
        sm.set_editor_property("ray_tracing_proxy_settings", rt_proxy)

    slots = [str(s.get_editor_property("material_slot_name")) for s in sm.get_editor_property("static_materials")]
    for excluded_slot in EXCLUDED_RT_SHADOW_SLOTS:
        if excluded_slot in slots:
            slot_idx = slots.index(excluded_slot)
            for lod_idx in range(built_lods):
                for sec_idx in range(sm.get_num_sections(lod_idx)):
                    if sub.get_lod_material_slot(sm, lod_idx, sec_idx) == slot_idx:
                        sub.enable_section_visible_in_ray_tracing(sm, False, lod_idx, sec_idx)
                        sub.enable_section_cast_shadow(sm, False, lod_idx, sec_idx)


def configure_gt3_shell_lods(sub, assets, path, spec=None, log_prefix="[VehicleLodBuilder]"):
    sm = assets.load_asset(path)
    assert sm is not None, f"Missing static mesh: {path}"
    mesh_name = sm.get_name()
    if spec is None:
        assert mesh_name in GT3_SHELL_SPECS, f"No GT3 shell LOD spec for {mesh_name}"
        spec = GT3_SHELL_SPECS[mesh_name]

    orig_bb = sm.get_bounding_box()
    orig_mats = list(sm.get_editor_property("static_materials"))
    orig_slots = [str(s.get_editor_property("material_slot_name")) for s in orig_mats]
    assert orig_slots[:4] == ["BODY", "CHASSIS", "GLASS", "BRAKELIGHT"], (
        f"{path}: unexpected leading material slots {orig_slots[:4]}"
    )
    name_to_mi = {
        str(s.get_editor_property("material_slot_name")): s.get_editor_property("material_interface")
        for s in orig_mats
    }

    ns = sub.get_nanite_settings(sm)
    if ns.enabled:
        ns.enabled = False
        sub.set_nanite_settings(sm, ns, apply_changes=False)

    # 1. Build a temporary exterior-only mesh (INTERIOR, INSIDE & MIRROR stripped) so LOD2/LOD3
    #    dedicate 100% of their triangles to [0:BODY, 1:CHASSIS, 2:GLASS, 3:BRAKELIGHT] (1:1 slot parity).
    tmp_path = f"/Game/Vehicle/_TmpExtLod_{mesh_name}"
    if assets.does_asset_exist(tmp_path):
        assets.delete_asset(tmp_path)

    ext_sm = assets.duplicate_asset(path, tmp_path)
    assert ext_sm is not None, f"Failed duplicating {path} -> {tmp_path}"
    try:
        sub.remove_lods(ext_sm)
        orig_bs = sub.get_lod_build_settings(ext_sm, 0)
        md = ext_sm.get_static_mesh_description(0)
        assert md is not None, f"Missing LOD0 StaticMeshDescription for {path}"

        ext_slots = [str(s.get_editor_property("material_slot_name")) for s in ext_sm.get_editor_property("static_materials")]
        deleted_polys = 0
        for strip_name in STRIPPED_DISTANT_SLOTS:
            if strip_name in ext_slots:
                pgi = ext_slots.index(strip_name)
                polys = list(md.get_polygon_group_polygons(u.PolygonGroupID(pgi)))
                for pid in polys:
                    md.delete_polygon(pid)
                    deleted_polys += 1
                md.delete_polygon_group(u.PolygonGroupID(pgi))

        ext_sm.build_from_static_mesh_descriptions([md], build_simple_collision=False, fast_build=False)
        sub.set_lod_build_settings(ext_sm, 0, orig_bs)

        # BuildFromStaticMeshDescriptions compacts non-empty polygon groups into contiguous sections
        # [0..K-1] (e.g., BODY, CHASSIS, GLASS, BRAKELIGHT, GRILLE_MASKED). Populate ext_sm's
        # static_materials with only those non-stripped slots in exact order and bind each section
        # 1:1 so SetLodFromStaticMesh(reuse_existing_material_slots=True) remaps GRILLE_MASKED cleanly
        # back to its trailing slot on sm (never colliding with stripped INTERIOR/MIRROR indices).
        ext_only_mats = []
        for s in orig_mats:
            sname = str(s.get_editor_property("material_slot_name"))
            if sname in STRIPPED_DISTANT_SLOTS:
                continue
            sm_copy = u.StaticMaterial()
            sm_copy.set_editor_property("material_slot_name", s.get_editor_property("material_slot_name"))
            sm_copy.set_editor_property("material_interface", s.get_editor_property("material_interface"))
            ext_only_mats.append(sm_copy)
        ext_sm.set_editor_property("static_materials", ext_only_mats)
        num_ext_secs = int(ext_sm.get_num_sections(0))
        assert num_ext_secs == len(ext_only_mats), (
            f"{path}: ext_sm section count mismatch ({num_ext_secs} != {len(ext_only_mats)})"
        )
        for sec_i in range(num_ext_secs):
            sub.set_lod_material_slot(ext_sm, sec_i, 0, sec_i)

        ext_tris = int(ext_sm.get_num_triangles(0))
        ext_names = [str(s.get_editor_property("material_slot_name")) for s in ext_only_mats]
        u.log(f"{log_prefix} {mesh_name}: stripped {deleted_polys} interior/mirror polys -> exterior base {ext_tris} tris slots={ext_names}")

        # 2. Initialize 4-LOD chain without running throwaway QEM passes on LOD1..3 before injecting LOD2.
        screen_sizes = spec["screen_sizes"]
        sub.remove_lods(sm)
        opts_4 = u.StaticMeshReductionOptions()
        opts_4.auto_compute_lod_screen_size = False
        opts_4.reduction_settings = [
            u.StaticMeshReductionSettings(percent_triangles=1.00, screen_size=screen_sizes[0]),
            u.StaticMeshReductionSettings(percent_triangles=1.00, screen_size=screen_sizes[1]),
            u.StaticMeshReductionSettings(percent_triangles=1.00, screen_size=screen_sizes[2]),
            u.StaticMeshReductionSettings(percent_triangles=1.00, screen_size=screen_sizes[3]),
        ]
        assert sub.set_lods(sm, opts_4) == 4, f"{path}: failed initializing 4-LOD chain"

        # 3. Inject exterior-only mesh ONCE into LOD2 SourceModel (LOD3 reduces from base=2, zero duplicate data).
        injected_lod2 = sub.set_lod_from_static_mesh(sm, 2, ext_sm, 0, True)
        assert injected_lod2 == 2, f"{path}: set_lod_from_static_mesh(LOD2) returned {injected_lod2}"
        # Fast pre-flight verification before QEM: LOD2 sections must map exclusively to non-stripped slots.
        post_inj_slots = [str(s.get_editor_property("material_slot_name")) for s in sm.get_editor_property("static_materials")]
        lod2_pre_secs = [post_inj_slots[sub.get_lod_material_slot(sm, 2, s)] for s in range(sm.get_num_sections(2))]
        u.log(f"{log_prefix} {mesh_name}: LOD2 post-inject secs={lod2_pre_secs}")
        for stripped in ("INTERIOR", "INSIDE", "MIRROR"):
            assert stripped not in lod2_pre_secs, f"{path}: {stripped} leaked into LOD2 pre-QEM! secs={lod2_pre_secs}"

        # 4. Apply protected QEM reduction settings to LOD1 (base=0), LOD2 (base=2), and LOD3 (base=2).
        for lod_idx, base_lod, pct, weld in (
            (1, 0, spec["lod1_pct"], 0.0),
            (2, 2, spec["lod2_ext_pct"], LOD_WELDING_THRESHOLD_CM),
            (3, 2, spec["lod3_from_lod2_pct"], LOD_WELDING_THRESHOLD_CM),
        ):
            rs = sub.get_lod_reduction_settings(sm, lod_idx)
            rs.base_lod_model = base_lod
            rs.percent_triangles = pct
            rs.silhouette_importance = u.MeshFeatureImportance.HIGHEST
            rs.texture_importance = u.MeshFeatureImportance.HIGH
            rs.shading_importance = u.MeshFeatureImportance.HIGH
            rs.welding_threshold = weld
            sub.set_lod_reduction_settings(sm, lod_idx, rs)

        sub.set_lod_screen_sizes(sm, screen_sizes)
    finally:
        if assets.does_asset_exist(tmp_path):
            assets.delete_asset(tmp_path)

    # 5. Verify exact material slots, exclude GLASS/MIRROR from HWRT/shadow, and stamp manual screen sizes.
    final_slots = [str(s.get_editor_property("material_slot_name")) for s in sm.get_editor_property("static_materials")]
    assert final_slots == orig_slots, f"{path}: material slots mutated! {orig_slots} -> {final_slots}"
    _apply_shell_rt_and_shadow_flags(sub, sm, 4)
    assert sub.set_lod_screen_sizes(sm, spec["screen_sizes"]), f"{path}: failed setting manual LOD screen sizes"

    # 6. Verify strict quality & integrity contracts before saving (1.5 cm QEM envelope tolerance).
    final_bb = sm.get_bounding_box()
    assert (
        abs(final_bb.min.x - orig_bb.min.x) < 1.5
        and abs(final_bb.max.x - orig_bb.max.x) < 1.5
        and abs(final_bb.min.y - orig_bb.min.y) < 1.5
        and abs(final_bb.max.y - orig_bb.max.y) < 1.5
        and abs(final_bb.min.z - orig_bb.min.z) < 1.5
        and abs(final_bb.max.z - orig_bb.max.z) < 1.5
    ), f"{path}: bounding box drifted! orig={orig_bb} final={final_bb}"

    sizes = sub.get_lod_screen_sizes(sm)
    lods_info = []
    for l in range(4):
        tris = int(sm.get_num_triangles(l))
        verts = int(sub.get_number_verts(sm, l))
        sec_slots = [final_slots[sub.get_lod_material_slot(sm, l, s)] for s in range(sm.get_num_sections(l))]
        assert "BODY" in sec_slots, f"{path} LOD{l}: BODY section missing! secs={sec_slots}"
        if l in (0, 1) and "MIRROR" in final_slots:
            assert "MIRROR" in sec_slots, f"{path} LOD{l}: MIRROR section missing! secs={sec_slots}"
        if l in (2, 3):
            for stripped in ("INTERIOR", "INSIDE"):
                assert stripped not in sec_slots, f"{path} LOD{l}: {stripped} leaked into exterior LOD! secs={sec_slots}"
        lods_info.append({
            "lod": l,
            "screen_size": round(float(sizes[l]), 3),
            "verts": verts,
            "tris": tris,
            "sections": sec_slots,
        })

    assert lods_info[2]["tris"] >= 35000, f"{path}: LOD2 tris {lods_info[2]['tris']} < 35000 floor"
    assert lods_info[3]["tris"] >= 18000, f"{path}: LOD3 tris {lods_info[3]['tris']} < 18000 floor"

    assert assets.save_loaded_asset(sm, False), f"Failed saving {path}"
    summary = ", ".join(
        f"LOD{d['lod']}(ss={d['screen_size']:.2f},t={d['tris']},v={d['verts']},secs={d['sections']})"
        for d in lods_info
    )
    u.log(f"{log_prefix} {path}: {summary}")
    return lods_info


def main():
    assets = u.EditorAssetLibrary
    sub = u.get_editor_subsystem(u.StaticMeshEditorSubsystem)
    assert sub is not None, "StaticMeshEditorSubsystem unavailable; run with -ExecutePythonScript="

    shells = [
        "/Game/Vehicle/GT3/SM_GT3_Shell",
        "/Game/Vehicle/Porsche992GT3R/SM_Porsche992GT3R_Shell",
        "/Game/Vehicle/MercedesAmgGT3Evo/SM_MercedesAmgGT3Evo_Shell",
        "/Game/Vehicle/BmwM4GT3/SM_BmwM4GT3_Shell",
        "/Game/Vehicle/McLaren720SGT3/SM_McLaren720SGT3_Shell",
    ]
    for path in shells:
        configure_gt3_shell_lods(sub, assets, path)
    u.log("[VehicleLodBuilder] All 5 GT3 exterior-only shell multi-LOD chains rebuilt & verified.")


if __name__ == "__main__":
    main()
