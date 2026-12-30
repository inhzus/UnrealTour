"""Build shared lightweight static mesh /Game/Vehicle/SM_WheelRadialBlurDisc
for Performance 2.3 Wave 2.3A Pillar 2.3-A2.

Replaces 32 per-car UProceduralMeshComponent wheel blur discs (4 x 8 cars) with a single
shared 72-triangle concave annular UStaticMesh (0 per-car dynamic VB memory, 0 HWRT BLAS,
non-Nanite, 1 material slot bound to /Game/Vehicle/M_WheelRadialBlur).

Canonical geometry (Right-side +Y outward normal):
  - Outer ring: radius = 100.0 cm, Y =  0.0 cm, UV0 = (1.0, azimuth_frac)
  - Inner ring: radius =  32.83582 cm (0.22 / 0.67), Y = -1.4 cm concave dish, UV0 = (0.0, azimuth_frac)
  - Scaled at runtime by (OuterR / 100.0, 1.0, OuterR / 100.0); left wheels rotate +180 deg Z
    so scale remains strictly positive with outward -Y normal and inward +1.4 cm hub dish.

Run headless:
  UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -unattended -nop4 -nosound `
      -ExecutePythonScript=Tools/Vehicle/BuildWheelBlurDiscMesh.py
"""
import math
import unreal as u

DEST_DIR = "/Game/Vehicle"
ASSET_NAME = "SM_WheelRadialBlurDisc"
ASSET_PATH = f"{DEST_DIR}/{ASSET_NAME}"
MAT_PATH = "/Game/Vehicle/M_WheelRadialBlur"

RING_SEGMENTS = 36
OUTER_RADIUS_CM = 100.0
INNER_RADIUS_RATIO = 0.22 / 0.67  # Matches TourCarBody InnerRadiusRatio / OuterRadiusRatio
INNER_RADIUS_CM = OUTER_RADIUS_CM * INNER_RADIUS_RATIO
CONCAVE_DISH_Y_CM = -1.4


def main():
    assets = u.EditorAssetLibrary
    tools = u.AssetToolsHelpers.get_asset_tools()
    sub = u.get_editor_subsystem(u.StaticMeshEditorSubsystem)
    assert sub is not None, "StaticMeshEditorSubsystem unavailable; run with -ExecutePythonScript="

    blur_mat = assets.load_asset(MAT_PATH)
    assert blur_mat is not None, f"Missing material: {MAT_PATH}"

    if assets.does_asset_exist(ASSET_PATH):
        assert assets.delete_asset(ASSET_PATH), f"Failed deleting existing {ASSET_PATH}"

    sm = tools.create_asset(ASSET_NAME, DEST_DIR, u.StaticMesh, None)
    assert sm is not None, f"Failed creating StaticMesh asset {ASSET_PATH}"

    md = u.StaticMesh.create_static_mesh_description(None)
    pg = md.create_polygon_group()
    md.set_polygon_group_material_slot_name(pg, u.Name("WHEEL_BLUR"))

    out_normal = u.Vector(0.0, 1.0, 0.0)
    viids = []
    for s in range(RING_SEGMENTS + 1):
        frac = float(s) / float(RING_SEGMENTS)
        ang = frac * 2.0 * math.pi
        c = math.cos(ang)
        sn = math.sin(ang)

        v_in = md.create_vertex()
        md.set_vertex_position(v_in, u.Vector(INNER_RADIUS_CM * c, CONCAVE_DISH_Y_CM, INNER_RADIUS_CM * sn))
        vi_in = md.create_vertex_instance(v_in)
        md.set_vertex_instance_uv(vi_in, u.Vector2D(0.0, frac), 0)
        viids.append(vi_in)

        v_out = md.create_vertex()
        md.set_vertex_position(v_out, u.Vector(OUTER_RADIUS_CM * c, 0.0, OUTER_RADIUS_CM * sn))
        vi_out = md.create_vertex_instance(v_out)
        md.set_vertex_instance_uv(vi_out, u.Vector2D(1.0, frac), 0)
        viids.append(vi_out)

    for s in range(RING_SEGMENTS):
        b = s * 2
        md.create_triangle(pg, [viids[b + 0], viids[b + 1], viids[b + 3]])
        md.create_triangle(pg, [viids[b + 0], viids[b + 3], viids[b + 2]])

    sm.build_from_static_mesh_descriptions([md], build_simple_collision=False, fast_build=False)

    # Configure non-Nanite, zero HWRT BLAS, zero CPU access, single material slot.
    ns = sub.get_nanite_settings(sm)
    if ns.enabled:
        ns.enabled = False
        sub.set_nanite_settings(sm, ns, apply_changes=False)
    sm.set_editor_property("support_ray_tracing", False)
    rt_proxy = sm.get_editor_property("ray_tracing_proxy_settings")
    if rt_proxy.get_editor_property("enabled"):
        rt_proxy.set_editor_property("enabled", False)
        sm.set_editor_property("ray_tracing_proxy_settings", rt_proxy)
    sm.set_editor_property("allow_cpu_access", False)

    slot0 = u.StaticMaterial(material_interface=blur_mat, material_slot_name=u.Name("WHEEL_BLUR"))
    sm.set_editor_property("static_materials", [slot0])
    mats = list(sm.get_editor_property("static_materials"))
    assert len(mats) == 1, f"Expected 1 material slot, got {len(mats)}"

    tris = int(sm.get_num_triangles(0))
    verts = int(sub.get_number_verts(sm, 0))
    assert tris == RING_SEGMENTS * 2, f"Expected {RING_SEGMENTS * 2} tris, got {tris}"
    assert assets.save_loaded_asset(sm, False), f"Failed saving {ASSET_PATH}"
    u.log(f"[BuildWheelBlurDiscMesh] OK {ASSET_PATH}: tris={tris}, verts={verts}, slots=1, support_ray_tracing=False")


if __name__ == "__main__":
    main()
