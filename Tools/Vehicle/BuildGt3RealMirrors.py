"""Create dedicated opaque physical side-mirror material (M_Gt3Mirror / MI_Gt3Mirror)
and assign the true side-mirror glass polygons of all 5 GT3 shells to an opaque MIRROR slot.

Why this is required on Epic (@3):
  * Epic ReflectionQuality@3 locks r.Lumen.TranslucencyReflections.FrontLayer.Allow=0
    (WaveACInvariants), so Huracan GT3, Porsche 992 GT3 R, Mercedes-AMG GT3 Evo, and
    McLaren 720S GT3 (whose mirror glass lived on translucent GLASS) received ZERO Lumen
    ray-traced reflections — only blurry RadianceCache / SkyLight haze and housing bleed.
  * BMW M4 GT3's mirror glass lived on BODY (MSM_CLEAR_COAT with CoatRoughness=0.28 > 0.25
    MaxRoughnessToTraceClamp and Roughness >= 0.11, plus 53 remaining inverted +X inboard
    mirror faces), producing a flat hazy reflection with no horizon or pursuing car.
  * Moving ONLY the true mirror-glass polygons of all 5 GT3 cars onto a dedicated opaque
    MSM_DEFAULT_LIT MIRROR slot (MI_Gt3Mirror) lets Epic Lumen HWRT HitLighting trace real
    physical reflection rays (R = I - 2(I.N)N against true geometric normals, zero normal
    hacks, zero FrontLayer translucency cost, zero extra SceneCapture2D passes).

Run headless with UE 5.9 editor commandlet (StaticMeshEditorSubsystem):
  UnrealEditor-Cmd.exe UnrealTour.uproject \
      -ExecutePythonScript=Tools/Vehicle/BuildGt3RealMirrors.py \
      -unattended -nop4 -nosplash -nosound -NullRHI
"""
import math
import os
import unreal as u

asset_tools = u.AssetToolsHelpers.get_asset_tools()
assets = u.EditorAssetLibrary
mat_lib = u.MaterialEditingLibrary

MIRROR_DEST = "/Game/Vehicle"
MIRROR_MAT_NAME = "M_Gt3Mirror"
MIRROR_MI_NAME = "MI_Gt3Mirror"

# Exact verified mirror-glass envelopes (shell-local cm) and LOD specs per GT3 car.
# Geometric normals are NEVER altered or faked; only BMW's 53 inverted +X inboard
# mirror triangles have their winding reversed to match the rest of the mirror pane.
CAR_SPECS = [
    {
        "name": "BmwM4GT3",
        "shell": "/Game/Vehicle/BmwM4GT3/SM_BmwM4GT3_Shell",
        "source_slot": "BODY",
        "box": (30.0, 44.0, 85.0, 105.0, 41.0, 56.5),
        "bmw_uv_filter": True,
        "flip_inverted_pos_x": True,
        "expected_min": 360,
        "expected_max": 450,
        "shell_lods": [(1.00, 1.00), (0.26, 0.85), (0.085, 0.35), (0.030, 0.14)],
    },
    {
        "name": "HuracanGT3",
        "shell": "/Game/Vehicle/GT3/SM_GT3_Shell",
        "source_slot": "GLASS",
        "box": (79.0, 90.0, 90.0, 111.0, 22.0, 33.0),
        "bmw_uv_filter": False,
        "flip_inverted_pos_x": False,
        "expected_min": 70,
        "expected_max": 95,
        "shell_lods": [(1.00, 1.00), (0.20, 0.85), (0.06, 0.35), (0.018, 0.14)],
    },
    {
        "name": "Porsche992GT3R",
        "shell": "/Game/Vehicle/Porsche992GT3R/SM_Porsche992GT3R_Shell",
        "source_slot": "GLASS",
        "box": (50.0, 64.0, 82.0, 100.0, 28.0, 41.0),
        "bmw_uv_filter": False,
        "flip_inverted_pos_x": False,
        "expected_min": 105,
        "expected_max": 130,
        "shell_lods": [(1.00, 1.00), (0.25, 0.85), (0.08, 0.35), (0.028, 0.14)],
    },
    {
        "name": "MercedesAmgGT3Evo",
        "shell": "/Game/Vehicle/MercedesAmgGT3Evo/SM_MercedesAmgGT3Evo_Shell",
        "source_slot": "GLASS",
        "box": (-15.0, -2.0, 84.0, 103.0, 36.0, 48.0),
        "bmw_uv_filter": False,
        "flip_inverted_pos_x": False,
        "expected_min": 115,
        "expected_max": 140,
        "shell_lods": [(1.00, 1.00), (0.26, 0.85), (0.085, 0.35), (0.030, 0.14)],
    },
    {
        "name": "McLaren720SGT3",
        "shell": "/Game/Vehicle/McLaren720SGT3/SM_McLaren720SGT3_Shell",
        "source_slot": "GLASS",
        "box": (80.0, 90.0, 90.0, 104.0, 31.0, 42.0),
        "bmw_uv_filter": False,
        "flip_inverted_pos_x": False,
        "expected_min": 105,
        "expected_max": 130,
        "shell_lods": [(1.00, 1.00), (0.26, 0.85), (0.085, 0.35), (0.030, 0.14)],
    },
]


def expr(mat, kind, x, y, **kwargs):
    node = mat_lib.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for k, v in kwargs.items():
        node.set_editor_property(k, v)
    return node


def wire(a, b, pin, out=""):
    assert mat_lib.connect_material_expressions(a, out, b, pin), f"wire {a.get_name()}->{b.get_name()}:{pin}"
    return b


def output(node, slot, pin=""):
    assert mat_lib.connect_material_property(node, pin, getattr(u.MaterialProperty, "MP_" + slot)), slot


def build_mirror_material():
    mat_path = f"{MIRROR_DEST}/{MIRROR_MAT_NAME}"
    if assets.does_asset_exist(mat_path):
        mat = assets.load_asset(mat_path)
    else:
        mat = asset_tools.create_asset(MIRROR_MAT_NAME, MIRROR_DEST, u.Material, u.MaterialFactoryNew())
    mat_lib.delete_all_material_expressions(mat)

    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
    mat.set_editor_property("two_sided", False)

    # Aluminized automotive first-surface mirror reflectance (~86% with subtle soda-lime glass tint).
    tint = expr(
        mat, "VectorParameter", -520, -240,
        parameter_name="MirrorTint",
        default_value=u.LinearColor(0.84, 0.88, 0.90, 1.0),
    )
    metallic = expr(mat, "ScalarParameter", -520, -40, parameter_name="Metallic", default_value=1.0)
    base_rough = expr(mat, "ScalarParameter", -520, 100, parameter_name="BaseRoughness", default_value=0.025)
    aa_scale = expr(mat, "ScalarParameter", -520, 220, parameter_name="SpecularAAScale", default_value=0.65)
    norm_ws = expr(mat, "VertexNormalWS", -520, 340)

    r_inputs = []
    for pname in ("BaseR", "AAScale", "N"):
        pin = u.CustomInput()
        pin.set_editor_property("input_name", pname)
        r_inputs.append(pin)

    # Physically based Tokuyoshi-Kaplanyan geometric Specular AA:
    # Flat mirror interior pixels have nVar ~= 0 -> crisp BaseRoughness (0.025) for razor-sharp
    # Epic Lumen HWRT HitLighting reflection; curved edges/distant bevels widen cleanly to avoid flicker.
    rough_aa = expr(
        mat, "Custom", -200, 140,
        description="Mirror optical roughness + Kaplanyan-Hill geometric Specular AA",
        inputs=r_inputs,
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT1,
        code="""
float3 nNorm = normalize(N);
float3 dndu = ddx(nNorm);
float3 dndv = ddy(nNorm);
float nVar = clamp(dot(dndu, dndu) + dot(dndv, dndv), 0.0, 1.0);
float aaR2 = min(nVar * AAScale, 0.16);
return clamp(sqrt(saturate(BaseR * BaseR + aaR2)), BaseR, 0.35);
""",
    )
    wire(base_rough, rough_aa, "BaseR")
    wire(aa_scale, rough_aa, "AAScale")
    wire(norm_ws, rough_aa, "N")

    output(tint, "BASE_COLOR")
    output(metallic, "METALLIC")
    output(rough_aa, "ROUGHNESS")
    output(expr(mat, "Constant", -200, -40, r=1.0), "SPECULAR")

    assert assets.save_loaded_asset(mat, False), f"Failed saving {mat_path}"
    u.log(f"[BuildGt3RealMirrors] Saved master material {mat_path}")

    mi_path = f"{MIRROR_DEST}/{MIRROR_MI_NAME}"
    if assets.does_asset_exist(mi_path):
        mi = assets.load_asset(mi_path)
    else:
        mi = asset_tools.create_asset(
            MIRROR_MI_NAME, MIRROR_DEST, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew()
        )
    mat_lib.set_material_instance_parent(mi, mat)
    mat_lib.set_material_instance_vector_parameter_value(mi, "MirrorTint", u.LinearColor(0.84, 0.88, 0.90, 1.0))
    mat_lib.set_material_instance_scalar_parameter_value(mi, "Metallic", 1.0)
    mat_lib.set_material_instance_scalar_parameter_value(mi, "BaseRoughness", 0.025)
    mat_lib.set_material_instance_scalar_parameter_value(mi, "SpecularAAScale", 0.65)
    mat_lib.update_material_instance(mi)
    assert assets.save_loaded_asset(mi, False), f"Failed saving {mi_path}"
    u.log(f"[BuildGt3RealMirrors] Saved material instance {mi_path}")
    return mi


def assign_mirror_slot(sub, spec, mirror_mi):
    path = spec["shell"]
    sm = assets.load_asset(path)
    assert sm is not None, f"Missing static mesh {path}"

    orig_mats = list(sm.get_editor_property("static_materials"))
    slot_names = [str(m.get_editor_property("material_slot_name")) for m in orig_mats]
    slot_interfaces = [m.get_editor_property("material_interface") for m in orig_mats]
    md = sm.get_static_mesh_description(0)
    assert md is not None, f"Missing LOD0 StaticMeshDescription for {path}"
    raw_xs = [md.get_vertex_position(u.VertexID(i)).x for i in range(md.get_vertex_count())]
    raw_min_x, raw_max_x = min(raw_xs), max(raw_xs)

    # Ensure MIRROR polygon group exists (idempotent on re-runs).
    if "MIRROR" in slot_names:
        mirror_pg_idx = slot_names.index("MIRROR")
        mirror_pgid = u.PolygonGroupID(mirror_pg_idx)
        slot_interfaces[mirror_pg_idx] = mirror_mi
    else:
        mirror_pgid = md.create_polygon_group()
        md.set_polygon_group_material_slot_name(mirror_pgid, u.Name("MIRROR"))
        slot_names.append("MIRROR")
        slot_interfaces.append(mirror_mi)
        mirror_pg_idx = len(slot_names) - 1

    # Explicitly stamp every polygon group's imported material slot name so
    # build_from_static_mesh_descriptions maps polygon groups 1:1 to static_materials.
    for idx, sname in enumerate(slot_names):
        md.set_polygon_group_material_slot_name(u.PolygonGroupID(idx), u.Name(sname))

    xmin, xmax, ymin, ymax, zmin, zmax = spec["box"]
    # Scan existing MIRROR slot FIRST so polygons moved from source_slot are never double-counted.
    src_slots = ["MIRROR", spec["source_slot"]]

    moved = 0
    already_mirror = 0
    flipped = 0
    l_count = 0
    r_count = 0
    l_n = [0.0, 0.0, 0.0]
    r_n = [0.0, 0.0, 0.0]

    for sname in src_slots:
        if sname not in slot_names:
            continue
        pgi = slot_names.index(sname)
        polys = list(md.get_polygon_group_polygons(u.PolygonGroupID(pgi)))
        for pid in polys:
            vs = md.get_polygon_vertices(pid)
            if len(vs) < 3:
                continue
            v0 = md.get_vertex_position(vs[0])
            v1 = md.get_vertex_position(vs[1])
            v2 = md.get_vertex_position(vs[2])
            cx = (v0.x + v1.x + v2.x) / 3.0
            cy = (v0.y + v1.y + v2.y) / 3.0
            cz = (v0.z + v1.z + v2.z) / 3.0
            if not (xmin <= cx <= xmax and ymin <= abs(cy) <= ymax and zmin <= cz <= zmax):
                continue

            e1x, e1y, e1z = v1.x - v0.x, v1.y - v0.y, v1.z - v0.z
            e2x, e2y, e2z = v2.x - v0.x, v2.y - v0.y, v2.z - v0.z
            # Outward front-face normal in UE left-handed coordinates is -(e1 x e2)
            nx = -(e1y * e2z - e1z * e2y)
            ny = -(e1z * e2x - e1x * e2z)
            nz = -(e1x * e2y - e1y * e2x)
            nl = math.sqrt(nx * nx + ny * ny + nz * nz)
            if nl < 1e-6:
                continue
            nx /= nl
            ny /= nl
            nz /= nl

            if spec["bmw_uv_filter"]:
                vis = md.get_polygon_vertex_instances(pid)
                uvs = [md.get_vertex_instance_uv(vi, 0) for vi in vis]
                au = sum(t.x for t in uvs) / len(uvs)
                av = sum(t.y for t in uvs) / len(uvs)
                # Exact BMW BODY mirror-chrome UV islands: L (0.938..0.988, 0.940..0.975), R (0.874..0.923, 0.943..0.978).
                if not (au >= 0.87 and av >= 0.93):
                    continue
                if abs(nx) < 0.70:
                    continue
                if spec["flip_inverted_pos_x"] and nx > 0.70:
                    md.reverse_polygon_facing(pid)
                    nx, ny, nz = -nx, -ny, -nz
                    flipped += 1
            else:
                if nx > -0.50:
                    continue

            if sname != "MIRROR":
                md.set_polygon_polygon_group(pid, mirror_pgid)
                moved += 1
            else:
                already_mirror += 1

            if cy < 0:
                l_count += 1
                l_n[0] += nx
                l_n[1] += ny
                l_n[2] += nz
            else:
                r_count += 1
                r_n[0] += nx
                r_n[1] += ny
                r_n[2] += nz

    total_mirror = moved + already_mirror
    assert spec["expected_min"] <= total_mirror <= spec["expected_max"], (
        f"{spec['name']}: unexpected mirror poly count {total_mirror} "
        f"(expected [{spec['expected_min']}, {spec['expected_max']}])"
    )
    assert l_count > 0 and r_count > 0, f"{spec['name']}: missing L ({l_count}) or R ({r_count}) mirror"

    # Rebuild static mesh from updated LOD0 MeshDescription with full SourceModel commit (fast_build=False),
    # preserving original LOD0 build settings (recompute_normals=False, scale, tangents) and removing old
    # reduced LODs first so SourceModels[0] commits cleanly before rebuilding LOD1-LOD3.
    orig_bs = sub.get_lod_build_settings(sm, 0)
    sub.remove_lods(sm)
    new_static_mats = []
    for sname, mi in zip(slot_names, slot_interfaces):
        smat = u.StaticMaterial(material_interface=mi, material_slot_name=u.Name(sname))
        new_static_mats.append(smat)
    sm.set_editor_property("static_materials", new_static_mats)
    sm.build_from_static_mesh_descriptions([md], build_simple_collision=False, fast_build=False)
    sub.set_lod_build_settings(sm, 0, orig_bs)

    # Restore exact static_materials after build (UE build_from_static_mesh_descriptions can reset unassigned slots).
    rebuilt_mats = list(sm.get_editor_property("static_materials"))
    name_to_mi = dict(zip(slot_names, slot_interfaces))
    for smat in rebuilt_mats:
        sname = str(smat.get_editor_property("material_slot_name"))
        if sname in name_to_mi and name_to_mi[sname] is not None:
            smat.set_editor_property("material_interface", name_to_mi[sname])
    sm.set_editor_property("static_materials", rebuilt_mats)

    # Rebuild precision 4-LOD chain with HWRT aligned to rendering LODs (50aadc5 contract).
    ns = sub.get_nanite_settings(sm)
    if ns.enabled:
        ns.enabled = False
        sub.set_nanite_settings(sm, ns, apply_changes=False)

    lod_specs = spec["shell_lods"]
    opts = u.StaticMeshReductionOptions()
    opts.auto_compute_lod_screen_size = False
    opts.reduction_settings = [
        u.StaticMeshReductionSettings(percent_triangles=pct, screen_size=ss)
        for pct, ss in lod_specs
    ]
    built = sub.set_lods(sm, opts)
    assert built == len(lod_specs), f"{path}: expected {len(lod_specs)} LODs, got {built}"

    sm.set_editor_property("support_ray_tracing", True)
    rt_proxy = sm.get_editor_property("ray_tracing_proxy_settings")
    if rt_proxy.get_editor_property("enabled"):
        rt_proxy.set_editor_property("enabled", False)
        sm.set_editor_property("ray_tracing_proxy_settings", rt_proxy)

    final_slots = [str(s.get_editor_property("material_slot_name")) for s in sm.get_editor_property("static_materials")]
    assert "MIRROR" in final_slots, f"{path}: MIRROR slot lost after build! slots={final_slots}"
    glass_slot = final_slots.index("GLASS") if "GLASS" in final_slots else -1
    mirror_slot = final_slots.index("MIRROR")

    mirror_lods_present = []
    for lod_idx in range(built):
        has_mirror_sec = False
        lod_secs = []
        for sec_idx in range(sm.get_num_sections(lod_idx)):
            ms = sub.get_lod_material_slot(sm, lod_idx, sec_idx)
            lod_secs.append((sec_idx, ms, final_slots[ms] if ms < len(final_slots) else "?"))
            if ms == glass_slot:
                sub.enable_section_visible_in_ray_tracing(sm, False, lod_idx, sec_idx)
                sub.enable_section_cast_shadow(sm, False, lod_idx, sec_idx)
            elif ms == mirror_slot:
                # Mirror glass receives outgoing Lumen HWRT reflection rays from opaque G-buffer,
                # while excluding the thin mirror pane from BLAS/shadow eliminates grazing self-intersection.
                sub.enable_section_visible_in_ray_tracing(sm, False, lod_idx, sec_idx)
                sub.enable_section_cast_shadow(sm, False, lod_idx, sec_idx)
                has_mirror_sec = True
        u.log(f"[BuildGt3RealMirrors] {spec['name']} LOD{lod_idx} secs={lod_secs}")
        mirror_lods_present.append(has_mirror_sec)

    assert mirror_lods_present[0] and mirror_lods_present[1], (
        f"{path}: MIRROR section missing on LOD0/LOD1! present={mirror_lods_present}"
    )

    bb_after = sm.get_bounding_box()
    assert abs(bb_after.max.x - raw_max_x) < 0.5 and abs(bb_after.min.x - raw_min_x) < 0.5, (
        f"{path}: bounds drifted vs LOD0 raw vertices! raw=[{raw_min_x:.2f},{raw_max_x:.2f}] after={bb_after}"
    )
    assert assets.save_loaded_asset(sm, False), f"Failed saving {path}"

    ln = [x / l_count for x in l_n]
    rn = [x / r_count for x in r_n]
    u.log(
        f"[BuildGt3RealMirrors] {spec['name']}: OK moved={moved} kept={already_mirror} flipped={flipped} "
        f"L={l_count} N_L=({ln[0]:+.3f},{ln[1]:+.3f},{ln[2]:+.3f}) "
        f"R={r_count} N_R=({rn[0]:+.3f},{rn[1]:+.3f},{rn[2]:+.3f}) "
        f"slots={final_slots} mirrorInLODs={mirror_lods_present}"
    )


def main():
    sub = u.get_editor_subsystem(u.StaticMeshEditorSubsystem)
    assert sub is not None, "StaticMeshEditorSubsystem unavailable; run with -ExecutePythonScript="
    mirror_mi = build_mirror_material()
    only = {s.strip().lower() for s in os.getenv("MIRROR_CARS", "").split(",") if s.strip()}
    for spec in CAR_SPECS:
        if only and spec["name"].lower() not in only:
            continue
        assign_mirror_slot(sub, spec, mirror_mi)
    u.log("[BuildGt3RealMirrors] GT3 real opaque physical mirrors built and verified.")


if __name__ == "__main__":
    main()
