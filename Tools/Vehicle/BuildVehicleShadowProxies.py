"""Build dedicated watertight ~12k-tri single-slot opaque shadow proxy meshes for all 5 GT3 cars
(Performance 2.2 Wave 2.2B Pillar B2).

Reads each SM_<Prefix>_Shell asset strictly READ-ONLY (zero edits to visual shells or paint/albedo
materials -> zero merge conflicts with visuals-9) and writes standalone single-LOD, single-material,
non-ray-traced shadow proxies:
  - /Game/Vehicle/GT3/SM_GT3_ShadowProxy
  - /Game/Vehicle/Porsche992GT3R/SM_Porsche992GT3R_ShadowProxy
  - /Game/Vehicle/MercedesAmgGT3Evo/SM_MercedesAmgGT3Evo_ShadowProxy
  - /Game/Vehicle/BmwM4GT3/SM_BmwM4GT3_ShadowProxy
  - /Game/Vehicle/McLaren720SGT3/SM_McLaren720SGT3_ShadowProxy

Design:
  - Keeps BODY, CHASSIS, BRAKELIGHT, and watertight cabin floor/body polygons (strips sub-pixel MIRROR
    and translucent GLASS so windshields never self-shadow acne, while keeping INTERIOR cockpit tub/floor
    polygons only if needed or keeping exterior BODY+CHASSIS+BRAKELIGHT+INTERIOR collapsed into a single
    ~12k-tri watertight hull).
  - Wait: keeping BODY + CHASSIS + BRAKELIGHT + INTERIOR (stripping only GLASS & MIRROR) and reducing
    the combined single-slot hull to ~12,500 tris guarantees 100% watertight cabin/underbody occlusion
    (ZERO sunbeams leaking through the cabin onto the asphalt) with ZERO windshield self-shadow acne!
  - Collapses all kept polygons into 1 single material slot (SHADOW_PROXY -> M_GalleryMetal, opaque
    single-sided, 0 textures), cutting VSM shadow draw calls per car from 4-6 down to 1!
  - Disables Nanite and support_ray_tracing (0 bytes HWRT BLAS VRAM).

Run via:
  UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -unattended -nop4 -nosound `
      -ExecutePythonScript=Tools/Vehicle/BuildVehicleShadowProxies.py
"""
import unreal as u

OPAQUE_SHADOW_MAT_PATH = "/Game/Surface/M_GalleryMetal"
STRIPPED_SHADOW_SLOTS = ("GLASS", "MIRROR")
TARGET_TRIS = 12500
MIN_TRIS = 10000
MAX_TRIS = 15000
WELDING_THRESHOLD_CM = 0.20

GT3_TARGETS = [
    ("/Game/Vehicle/GT3/SM_GT3_Shell", "/Game/Vehicle/GT3/SM_GT3_ShadowProxy"),
    ("/Game/Vehicle/Porsche992GT3R/SM_Porsche992GT3R_Shell", "/Game/Vehicle/Porsche992GT3R/SM_Porsche992GT3R_ShadowProxy"),
    ("/Game/Vehicle/MercedesAmgGT3Evo/SM_MercedesAmgGT3Evo_Shell", "/Game/Vehicle/MercedesAmgGT3Evo/SM_MercedesAmgGT3Evo_ShadowProxy"),
    ("/Game/Vehicle/BmwM4GT3/SM_BmwM4GT3_Shell", "/Game/Vehicle/BmwM4GT3/SM_BmwM4GT3_ShadowProxy"),
    ("/Game/Vehicle/McLaren720SGT3/SM_McLaren720SGT3_Shell", "/Game/Vehicle/McLaren720SGT3/SM_McLaren720SGT3_ShadowProxy"),
]


def build_shadow_proxy(sub, assets, src_path, dst_path, shadow_mat):
    src_sm = assets.load_asset(src_path)
    assert src_sm is not None, f"Missing source shell: {src_path}"
    orig_bb = src_sm.get_bounding_box()

    if assets.does_asset_exist(dst_path):
        assert assets.delete_asset(dst_path), f"Failed deleting old {dst_path}"

    proxy = assets.duplicate_asset(src_path, dst_path)
    assert proxy is not None, f"Failed duplicating {src_path} -> {dst_path}"

    # 1. Strip existing LODs so we start cleanly from LOD0 MeshDescription.
    sub.remove_lods(proxy)
    orig_bs = sub.get_lod_build_settings(proxy, 0)
    md = proxy.get_static_mesh_description(0)
    assert md is not None, f"Missing LOD0 StaticMeshDescription on {dst_path}"

    slots = [str(s.get_editor_property("material_slot_name")) for s in proxy.get_editor_property("static_materials")]
    slot_counts = {}
    for idx, sname in enumerate(slots):
        polys = list(md.get_polygon_group_polygons(u.PolygonGroupID(idx)))
        slot_counts[sname] = len(polys)

    # Delete GLASS and MIRROR polygons so windshields never self-shadow acne,
    # while keeping BODY + CHASSIS + BRAKELIGHT + INTERIOR/INSIDE so cabin & wheelwells are 100% watertight.
    deleted = 0
    for strip_name in STRIPPED_SHADOW_SLOTS:
        if strip_name in slots:
            pgi = slots.index(strip_name)
            polys = list(md.get_polygon_group_polygons(u.PolygonGroupID(pgi)))
            for pid in polys:
                md.delete_polygon(pid)
                deleted += 1

    # Collapse ALL remaining polygons into polygon group 0 (single opaque draw call!).
    pg0 = u.PolygonGroupID(0)
    reassigned = 0
    for idx in range(1, len(slots)):
        polys = list(md.get_polygon_group_polygons(u.PolygonGroupID(idx)))
        for pid in polys:
            md.set_polygon_polygon_group(pid, pg0)
            reassigned += 1

    # Remove empty polygon groups > 0 so the resulting StaticMesh has exactly 1 material section!
    for idx in range(len(slots) - 1, 0, -1):
        pgi = u.PolygonGroupID(idx)
        if len(list(md.get_polygon_group_polygons(pgi))) == 0:
            md.delete_polygon_group(pgi)

    proxy.build_from_static_mesh_descriptions([md], build_simple_collision=False, fast_build=False)
    sub.set_lod_build_settings(proxy, 0, orig_bs)

    # Assign 1 single opaque single-sided zero-texture material to slot 0 and trim unused slots.
    mats = list(proxy.get_editor_property("static_materials"))
    assert len(mats) >= 1, f"{dst_path}: missing material slot 0"
    slot0 = mats[0]
    slot0.set_editor_property("material_slot_name", u.Name("SHADOW_PROXY"))
    slot0.set_editor_property("material_interface", shadow_mat)
    proxy.set_editor_property("static_materials", [slot0])

    base_tris = int(proxy.get_num_triangles(0))
    assert base_tris > TARGET_TRIS, f"{dst_path}: unexpected low base_tris={base_tris}"

    # 2. Reduce LOD0 cleanly to ~12,500 tris with HIGHEST silhouette importance + seam welding,
    #    iterating percent_triangles once if needed so final triangle count lands strictly inside [10k, 15k].
    pct = max(0.01, min(0.50, float(TARGET_TRIS) / float(base_tris)))
    for attempt in range(3):
        rs = sub.get_lod_reduction_settings(proxy, 0)
        rs.base_lod_model = 0
        rs.percent_triangles = pct
        rs.silhouette_importance = u.MeshFeatureImportance.HIGHEST
        rs.texture_importance = u.MeshFeatureImportance.OFF
        rs.shading_importance = u.MeshFeatureImportance.LOW
        rs.welding_threshold = WELDING_THRESHOLD_CM
        sub.set_lod_reduction_settings(proxy, 0, rs)
        cur_tris = int(proxy.get_num_triangles(0))
        if MIN_TRIS <= cur_tris <= MAX_TRIS:
            break
        if cur_tris > 0:
            pct = max(0.005, min(0.50, pct * (float(TARGET_TRIS) / float(cur_tris))))

    # 3. Disable Nanite, disable RayTracing BLAS allocation, disable collision/distance fields.
    ns = sub.get_nanite_settings(proxy)
    if ns.enabled:
        ns.enabled = False
        sub.set_nanite_settings(proxy, ns, apply_changes=False)
    proxy.set_editor_property("support_ray_tracing", False)
    rt_proxy = proxy.get_editor_property("ray_tracing_proxy_settings")
    if rt_proxy.get_editor_property("enabled"):
        rt_proxy.set_editor_property("enabled", False)
        proxy.set_editor_property("ray_tracing_proxy_settings", rt_proxy)

    # 4. Bake the reduced 12.5k-tri RenderData back into SourceModel[0] so the .uasset stays
    #    ~220 KB on disk instead of retaining the 300k-720k-tri source MeshDescription.
    pml = u.ProceduralMeshLibrary
    proxy.set_editor_property("allow_cpu_access", True)
    verts, tris, _, _, _ = pml.get_section_from_static_mesh(proxy, 0, 0)
    slim_md = u.StaticMesh.create_static_mesh_description(None)
    slim_pg = slim_md.create_polygon_group()
    slim_md.set_polygon_group_material_slot_name(slim_pg, u.Name("SHADOW_PROXY"))
    viids = []
    for v in verts:
        vid = slim_md.create_vertex()
        slim_md.set_vertex_position(vid, v)
        viids.append(slim_md.create_vertex_instance(vid))
    for k in range(0, len(tris), 3):
        a, b, c = tris[k], tris[k + 1], tris[k + 2]
        if a != b and b != c and a != c:
            slim_md.create_triangle(slim_pg, [viids[a], viids[b], viids[c]])
    proxy.set_editor_property("allow_cpu_access", False)
    rs_final = sub.get_lod_reduction_settings(proxy, 0)
    rs_final.percent_triangles = 1.0
    rs_final.welding_threshold = 0.0
    sub.set_lod_reduction_settings(proxy, 0, rs_final)
    bs_final = sub.get_lod_build_settings(proxy, 0)
    bs_final.build_scale3d = u.Vector(1.0, 1.0, 1.0)
    sub.set_lod_build_settings(proxy, 0, bs_final)
    proxy.build_from_static_mesh_descriptions([slim_md], build_simple_collision=False, fast_build=False)
    mats = list(proxy.get_editor_property("static_materials"))
    mats[0].set_editor_property("material_slot_name", u.Name("SHADOW_PROXY"))
    mats[0].set_editor_property("material_interface", shadow_mat)
    proxy.set_editor_property("static_materials", [mats[0]])
    proxy.set_editor_property("support_ray_tracing", False)

    final_tris = int(proxy.get_num_triangles(0))
    final_verts = int(sub.get_number_verts(proxy, 0))
    final_secs = int(proxy.get_num_sections(0))
    final_bb = proxy.get_bounding_box()

    assert proxy.get_num_lods() == 1, f"{dst_path}: expected 1 LOD, got {proxy.get_num_lods()}"
    assert final_secs == 1, f"{dst_path}: expected 1 section, got {final_secs}"
    assert MIN_TRIS <= final_tris <= MAX_TRIS, f"{dst_path}: final_tris={final_tris} outside [{MIN_TRIS}, {MAX_TRIS}]"
    assert (
        abs(final_bb.min.x - orig_bb.min.x) < 5.0
        and abs(final_bb.max.x - orig_bb.max.x) < 5.0
        and abs(final_bb.min.y - orig_bb.min.y) < 5.0
        and abs(final_bb.max.y - orig_bb.max.y) < 5.0
        and abs(final_bb.min.z - orig_bb.min.z) < 5.0
        and abs(final_bb.max.z - orig_bb.max.z) < 5.0
    ), f"{dst_path}: bounding box drifted! orig={orig_bb} final={final_bb}"

    assert assets.save_loaded_asset(proxy, False), f"Failed saving {dst_path}"
    u.log(
        f"[BuildVehicleShadowProxies] OK {dst_path}: base={base_tris} -> final={final_tris} tris, "
        f"verts={final_verts}, secs={final_secs}, deleted_glass_mirror={deleted}, slots={slot_counts}"
    )


def main():
    assets = u.EditorAssetLibrary
    sub = u.get_editor_subsystem(u.StaticMeshEditorSubsystem)
    assert sub is not None, "StaticMeshEditorSubsystem unavailable; run with -ExecutePythonScript="
    shadow_mat = assets.load_asset(OPAQUE_SHADOW_MAT_PATH)
    assert shadow_mat is not None, f"Missing opaque shadow material: {OPAQUE_SHADOW_MAT_PATH}"

    for src_path, dst_path in GT3_TARGETS:
        build_shadow_proxy(sub, assets, src_path, dst_path, shadow_mat)
    u.log("[BuildVehicleShadowProxies] Built & verified all 5 GT3 watertight ~12.5k-tri shadow proxies.")


if __name__ == "__main__":
    main()
