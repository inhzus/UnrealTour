"""Blender 5.3 headless script: build Track 3.1 Wave 2 sculpted Nanite ISM operational
human figures, pit-lane micro-equipment, and biome understory breakup props.

All assets follow the Track 3.0/3.1 fixed-function Nanite ISM contract:
  - Strictly static, zero WPO, zero dynamic lights, NoCollision
  - Track-facing front is -Y in Blender (= +Y in UE after FBX import)
  - Seated cleanly at Z = 0.0 (meters -> cm via FBX scale)
  - Baked vertex-color crevice AO in "Col" color layer

Outputs under Saved/Track31Assets/:
  1. SM_ArchKit_FIA_FlagMarshal.fbx     (standing high-vis marshal holding flag)
  2. SM_ArchKit_FIA_Photographer.fbx    (crouching media photographer with 600 mm telephoto)
  3. SM_ArchKit_FIA_PitEngineer.fbx     (standing pit-wall race engineer with headset + tablet)
  4. SM_ArchKit_FIA_PitCrew.fbx         (helmeted pit-lane mechanic with wheelgun)
  5. SM_ArchKit_FIA_TyreTrolley.fbx     (4-tyre thermal-blanket wheeled paddock trolley)
  6. SM_ArchKit_FIA_NitrogenCart.fbx    (twin-bottle nitrogen/air cylinder trolley)
  7. SM_ArchKit_Spa_ArdennesBracken.fbx (mossy fallen Ardennes spruce log + bracken fern cluster)
  8. SM_ArchKit_Monza_ParkRailing.fbx   (Parco di Monza wrought-iron estate railing + leaf litter)

Run via:
    & 'C:\\Program Files\\Blender Foundation\\Blender 5.3\\blender.exe' -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildTrack31Wave2Assets.py
"""

from __future__ import annotations

import math
from pathlib import Path
import bpy
import bmesh
from mathutils import Euler, Matrix, Vector

OUT_DIR = Path(__file__).resolve().parents[2] / "Saved" / "Track31Assets"
OUT_DIR.mkdir(parents=True, exist_ok=True)


def _new_scene(mesh_name: str, slot_names: list[str]):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    mesh = bpy.data.meshes.new(mesh_name)
    bm = bmesh.new()
    ao_layer = bm.loops.layers.color.new("Col")
    uv_layer = bm.loops.layers.uv.new("UVMap")
    for sname in slot_names:
        m = bpy.data.materials.new(name=sname)
        mesh.materials.append(m)
    return mesh, bm, ao_layer, uv_layer


def _finalize_and_export(mesh_name: str, mesh, bm) -> Path:
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()

    obj = bpy.data.objects.new(mesh_name, mesh)
    bpy.context.collection.objects.link(obj)
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)

    out_path = OUT_DIR / f"{mesh_name}.fbx"
    bpy.ops.export_scene.fbx(
        filepath=str(out_path),
        use_selection=True,
        global_scale=1.0,
        apply_unit_scale=True,
        apply_scale_options="FBX_SCALE_ALL",
        axis_forward="-Y",
        axis_up="Z",
        use_mesh_modifiers=True,
        mesh_smooth_type="FACE",
        bake_space_transform=False,
        object_types={"MESH"},
        add_leaf_bones=False,
        colors_type="SRGB",
    )
    tri_count = sum(len(p.vertices) - 2 for p in mesh.polygons)
    print(f"Exported {out_path.name}: {tri_count} tris, {len(mesh.materials)} slots")
    return out_path


def _set_ao_uv(faces, ao_layer, uv_layer, ao_val: float = 0.85) -> None:
    for f in faces:
        for loop in f.loops:
            if ao_layer is not None:
                loop[ao_layer] = (ao_val, ao_val, ao_val, 1.0)
            if uv_layer is not None:
                v = loop.vert.co
                loop[uv_layer].uv = (v.x * 1.2 + v.y * 0.7, v.z * 1.2)


def _add_capsule(
    bm,
    mat_idx: int,
    p0: Vector,
    p1: Vector,
    r0: float,
    r1: float,
    segs: int = 8,
    ao_layer=None,
    uv_layer=None,
    ao0: float = 0.72,
    ao1: float = 0.92,
) -> None:
    axis = p1 - p0
    length = axis.length
    if length < 1e-4:
        return
    z_dir = axis / length
    ref = Vector((1.0, 0.0, 0.0)) if abs(z_dir.x) < 0.85 else Vector((0.0, 1.0, 0.0))
    x_dir = z_dir.cross(ref).normalized()
    y_dir = z_dir.cross(x_dir).normalized()

    t_vals = (0.0, 0.5, 1.0)
    r_vals = (r0, 0.5 * (r0 + r1) * 1.04, r1)
    ao_vals = (ao0, 0.5 * (ao0 + ao1), ao1)
    rings = []
    for t, rad in zip(t_vals, r_vals):
        center = p0.lerp(p1, t)
        ring = []
        for s in range(segs):
            ang = 2.0 * math.pi * s / segs
            pos = center + (x_dir * math.cos(ang) + y_dir * math.sin(ang)) * rad
            ring.append(bm.verts.new(pos))
        rings.append(ring)

    faces = []
    for ri in range(len(rings) - 1):
        ra, rb = rings[ri], rings[ri + 1]
        for s in range(segs):
            sn = (s + 1) % segs
            try:
                f = bm.faces.new((ra[s], ra[sn], rb[sn], rb[s]))
                f.material_index = mat_idx
                f.smooth = True
                faces.append(f)
            except ValueError:
                pass

    tip0 = bm.verts.new(p0 - z_dir * (r0 * 0.45))
    tip1 = bm.verts.new(p1 + z_dir * (r1 * 0.45))
    for s in range(segs):
        sn = (s + 1) % segs
        for tri in ((tip0, rings[0][sn], rings[0][s]), (tip1, rings[-1][s], rings[-1][sn])):
            try:
                f = bm.faces.new(tri)
                f.material_index = mat_idx
                f.smooth = True
                faces.append(f)
            except ValueError:
                pass

    v_ao = {tip0: ao0, tip1: ao1}
    for ri, ring in enumerate(rings):
        for v in ring:
            v_ao[v] = ao_vals[ri]
    for f in faces:
        for lp in f.loops:
            a = v_ao.get(lp.vert, 0.82)
            if ao_layer is not None:
                lp[ao_layer] = (a, a, a, 1.0)
            if uv_layer is not None:
                co = lp.vert.co
                lp[uv_layer].uv = (co.x + co.y, co.z)


def _add_ellipsoid(
    bm,
    mat_idx: int,
    center: Vector,
    radii: Vector,
    rot_mat: Matrix,
    u_segs: int = 10,
    v_rings: int = 6,
    ao_layer=None,
    uv_layer=None,
    ao_bot: float = 0.58,
    ao_top: float = 1.0,
) -> None:
    rings = []
    ring_t = []
    top_v = bm.verts.new(center + rot_mat @ Vector((0.0, 0.0, radii.z)))
    bot_v = bm.verts.new(center + rot_mat @ Vector((0.0, 0.0, -radii.z)))
    for ri in range(1, v_rings):
        phi = math.pi * ri / v_rings
        sp, cp = math.sin(phi), math.cos(phi)
        ring = []
        for si in range(u_segs):
            ang = 2.0 * math.pi * si / u_segs
            local = Vector((math.cos(ang) * sp * radii.x, math.sin(ang) * sp * radii.y, cp * radii.z))
            ring.append(bm.verts.new(center + rot_mat @ local))
        rings.append(ring)
        ring_t.append(1.0 - ri / v_rings)

    faces = []
    for si in range(u_segs):
        sn = (si + 1) % u_segs
        f = bm.faces.new((top_v, rings[0][si], rings[0][sn]))
        f.material_index = mat_idx
        f.smooth = True
        faces.append(f)
    for ri in range(len(rings) - 1):
        ra, rb = rings[ri], rings[ri + 1]
        for si in range(u_segs):
            sn = (si + 1) % u_segs
            f = bm.faces.new((ra[si], rb[si], rb[sn], ra[sn]))
            f.material_index = mat_idx
            f.smooth = True
            faces.append(f)
    for si in range(u_segs):
        sn = (si + 1) % u_segs
        f = bm.faces.new((bot_v, rings[-1][sn], rings[-1][si]))
        f.material_index = mat_idx
        f.smooth = True
        faces.append(f)

    v_ao = {top_v: ao_top, bot_v: ao_bot}
    for r, t in zip(rings, ring_t):
        a = ao_bot + (ao_top - ao_bot) * (t ** 0.75)
        for v in r:
            v_ao[v] = a
    for f in faces:
        for lp in f.loops:
            a = v_ao.get(lp.vert, 0.82)
            if ao_layer is not None:
                lp[ao_layer] = (a, a, a, 1.0)
            if uv_layer is not None:
                co = lp.vert.co
                lp[uv_layer].uv = (co.x + co.y, co.z)


def _add_box(bm, mat_idx: int, center: Vector, size: Vector, rot_mat: Matrix, ao_layer=None, uv_layer=None, ao_val: float = 0.85, bevel: float = 0.0) -> None:
    before_faces = set(bm.faces)
    xf = Matrix.Translation(center) @ rot_mat.to_4x4() @ Matrix.Diagonal((size.x, size.y, size.z, 1.0))
    ret = bmesh.ops.create_cube(bm, size=1.0, matrix=xf)
    verts = ret["verts"]
    if bevel > 0.0:
        edges = list({e for v in verts for e in v.link_edges})
        bmesh.ops.bevel(bm, geom=edges, offset=bevel, segments=1, affect="EDGES", clamp_overlap=True)
    faces = [f for f in bm.faces if f not in before_faces and f.is_valid]
    for f in faces:
        f.material_index = mat_idx
        f.smooth = False
    _set_ao_uv(faces, ao_layer, uv_layer, ao_val)


def _add_cylinder_wheel(bm, mat_idx: int, center: Vector, radius: float, width: float, axis: str, segs: int, ao_layer, uv_layer, ao_val: float = 0.75) -> None:
    if axis == "X":
        rot = Euler((0.0, math.pi * 0.5, 0.0), "XYZ").to_matrix().to_4x4()
    elif axis == "Y":
        rot = Euler((math.pi * 0.5, 0.0, 0.0), "XYZ").to_matrix().to_4x4()
    else:
        rot = Matrix.Identity(4)
    xf = Matrix.Translation(center) @ rot
    ret = bmesh.ops.create_cone(
        bm, cap_ends=True, cap_tris=False, segments=segs,
        radius1=radius, radius2=radius, depth=width, matrix=xf,
    )
    verts = set(ret["verts"])
    faces = [f for f in bm.faces if all(v in verts for v in f.verts)]
    for f in faces:
        f.material_index = mat_idx
        f.smooth = True
    _set_ao_uv(faces, ao_layer, uv_layer, ao_val)


# ---------------------------------------------------------------------------
# 1. SM_ArchKit_FIA_FlagMarshal — Standing FIA Track Marshal holding flag
# ---------------------------------------------------------------------------
def build_flag_marshal() -> None:
    mesh, bm, ao, uv = _new_scene(
        "SM_ArchKit_FIA_FlagMarshal",
        ["CrowdPants", "CrowdSkin", "MarshalVest", "DarkSteel", "GalvSteel", "FlagYellow"],
    )
    I = Matrix.Identity(3)
    # Boots & legs (standing stance facing -Y)
    for sx in (-1.0, 1.0):
        foot = Vector((sx * 0.13, -0.04, 0.05))
        ankle = Vector((sx * 0.13, 0.02, 0.10))
        knee = Vector((sx * 0.12, -0.01, 0.50))
        hip = Vector((sx * 0.10, 0.01, 0.90))
        _add_ellipsoid(bm, 3, foot, Vector((0.055, 0.11, 0.045)), I, 8, 4, ao, uv, 0.45, 0.72)
        _add_capsule(bm, 0, ankle, knee, 0.055, 0.068, 8, ao, uv, 0.58, 0.78)
        _add_capsule(bm, 0, knee, hip, 0.070, 0.085, 8, ao, uv, 0.72, 0.84)

    # Pelvis + high-vis orange/yellow FIA marshal vest torso
    _add_ellipsoid(bm, 0, Vector((0.0, 0.01, 0.92)), Vector((0.17, 0.12, 0.10)), I, 10, 5, ao, uv, 0.65, 0.82)
    _add_ellipsoid(bm, 2, Vector((0.0, 0.0, 1.22)), Vector((0.20, 0.135, 0.25)), I, 10, 6, ao, uv, 0.70, 0.98)
    # Reflective silver vest chest bands
    _add_ellipsoid(bm, 4, Vector((0.0, 0.0, 1.12)), Vector((0.205, 0.140, 0.032)), I, 10, 4, ao, uv, 0.85, 1.0)
    _add_ellipsoid(bm, 4, Vector((0.0, 0.0, 1.26)), Vector((0.205, 0.140, 0.030)), I, 10, 4, ao, uv, 0.85, 1.0)

    # Left arm (relaxed at side / holding radio)
    _add_capsule(bm, 2, Vector((-0.21, 0.0, 1.38)), Vector((-0.24, -0.04, 1.12)), 0.054, 0.046, 8, ao, uv)
    _add_capsule(bm, 1, Vector((-0.24, -0.04, 1.12)), Vector((-0.18, -0.14, 1.04)), 0.044, 0.036, 8, ao, uv)

    # Right arm raised holding FIA marshal flag pole angled forward (-Y)
    _add_capsule(bm, 2, Vector((0.21, 0.0, 1.38)), Vector((0.28, -0.14, 1.34)), 0.054, 0.046, 8, ao, uv)
    _add_capsule(bm, 1, Vector((0.28, -0.14, 1.34)), Vector((0.24, -0.32, 1.44)), 0.044, 0.036, 8, ao, uv)

    # Neck, head & FIA marshal cap
    _add_capsule(bm, 1, Vector((0.0, 0.0, 1.46)), Vector((0.0, -0.01, 1.54)), 0.050, 0.048, 8, ao, uv)
    _add_ellipsoid(bm, 1, Vector((0.0, -0.01, 1.63)), Vector((0.092, 0.105, 0.112)), I, 10, 6, ao, uv, 0.72, 1.0)
    _add_ellipsoid(bm, 3, Vector((0.0, -0.02, 1.69)), Vector((0.102, 0.118, 0.068)), I, 10, 4, ao, uv, 0.76, 1.0)
    _add_box(bm, 3, Vector((0.0, -0.13, 1.66)), Vector((0.14, 0.09, 0.014)), I, ao, uv, 0.85)

    # Flag pole + waved cloth pennant (static, zero WPO)
    p_bot = Vector((0.22, -0.24, 1.18))
    p_top = Vector((0.30, -0.58, 2.02))
    _add_capsule(bm, 4, p_bot, p_top, 0.014, 0.012, 6, ao, uv, 0.82, 0.96)
    # 3-segment gently rippled rectangular FIA flag cloth hanging from pole top
    pole_dir = (p_top - p_bot).normalized()
    out_dir = Vector((0.18, -0.95, -0.24)).normalized()
    flag_len = 0.68
    flag_h = 0.48
    cols = 4
    rows = 3
    grid_f = []
    grid_b = []
    for ci in range(cols + 1):
        u_f = ci / float(cols)
        wave_x = math.sin(u_f * math.pi * 1.6) * 0.055
        row_f, row_b = [], []
        for ri in range(rows + 1):
            v_f = ri / float(rows)
            pos = p_top - pole_dir * (v_f * flag_h) + out_dir * (u_f * flag_len) + Vector((wave_x, 0.0, -0.08 * u_f * u_f))
            row_f.append(bm.verts.new(pos + Vector((0.002, 0.0, 0.0))))
            row_b.append(bm.verts.new(pos - Vector((0.002, 0.0, 0.0))))
        grid_f.append(row_f)
        grid_b.append(row_b)
    flag_faces = []
    for ci in range(cols):
        for ri in range(rows):
            af, bf, cf, df = grid_f[ci][ri], grid_f[ci + 1][ri], grid_f[ci + 1][ri + 1], grid_f[ci][ri + 1]
            ab, bb, cb, db = grid_b[ci][ri], grid_b[ci + 1][ri], grid_b[ci + 1][ri + 1], grid_b[ci][ri + 1]
            for quad in ((af, bf, cf, df), (db, cb, bb, ab)):
                f = bm.faces.new(quad)
                f.material_index = 5
                f.smooth = True
                flag_faces.append(f)
    _set_ao_uv(flag_faces, ao, uv, 0.92)

    _finalize_and_export("SM_ArchKit_FIA_FlagMarshal", mesh, bm)


# ---------------------------------------------------------------------------
# 2. SM_ArchKit_FIA_Photographer — Crouching Media Photographer + 600mm Lens
# ---------------------------------------------------------------------------
def build_photographer() -> None:
    mesh, bm, ao, uv = _new_scene(
        "SM_ArchKit_FIA_Photographer",
        ["CrowdPants", "CrowdSkin", "MediaVest", "DarkSteel", "TelephotoWhite"],
    )
    I = Matrix.Identity(3)
    lean = Euler((math.radians(-16.0), 0.0, 0.0), "XYZ").to_matrix()

    # Crouching/kneeling stance (right knee down, left foot planted)
    _add_ellipsoid(bm, 3, Vector((-0.14, -0.22, 0.045)), Vector((0.055, 0.11, 0.045)), I, 8, 4, ao, uv, 0.45, 0.70)
    _add_capsule(bm, 0, Vector((-0.14, -0.18, 0.08)), Vector((-0.16, -0.24, 0.46)), 0.056, 0.070, 8, ao, uv, 0.55, 0.76)
    _add_capsule(bm, 0, Vector((-0.16, -0.24, 0.46)), Vector((-0.11, 0.04, 0.58)), 0.072, 0.086, 8, ao, uv, 0.65, 0.80)

    _add_ellipsoid(bm, 3, Vector((0.14, 0.24, 0.06)), Vector((0.055, 0.11, 0.05)), I, 8, 4, ao, uv, 0.45, 0.70)
    _add_capsule(bm, 0, Vector((0.14, 0.20, 0.08)), Vector((0.14, -0.06, 0.10)), 0.056, 0.068, 8, ao, uv, 0.50, 0.70)
    _add_capsule(bm, 0, Vector((0.14, -0.06, 0.10)), Vector((0.11, 0.06, 0.56)), 0.070, 0.084, 8, ao, uv, 0.60, 0.78)

    # Torso leaning forward in FIA media bib
    _add_ellipsoid(bm, 0, Vector((0.0, 0.05, 0.58)), Vector((0.17, 0.13, 0.10)), I, 10, 5, ao, uv, 0.60, 0.80)
    _add_ellipsoid(bm, 2, Vector((0.0, -0.02, 0.86)), Vector((0.195, 0.14, 0.24)), lean, 10, 6, ao, uv, 0.68, 0.96)
    # Camera gear backpack on back
    _add_box(bm, 3, Vector((0.0, 0.18, 0.88)), Vector((0.28, 0.16, 0.38)), lean, ao, uv, 0.74, bevel=0.025)

    # Arms braced forward holding camera body & 600mm telephoto lens barrel
    _add_capsule(bm, 2, Vector((-0.20, -0.06, 1.00)), Vector((-0.18, -0.26, 0.92)), 0.052, 0.044, 8, ao, uv)
    _add_capsule(bm, 1, Vector((-0.18, -0.26, 0.92)), Vector((-0.04, -0.44, 1.06)), 0.042, 0.036, 8, ao, uv)
    _add_capsule(bm, 2, Vector((0.20, -0.06, 1.00)), Vector((0.20, -0.24, 0.96)), 0.052, 0.044, 8, ao, uv)
    _add_capsule(bm, 1, Vector((0.20, -0.24, 0.96)), Vector((0.08, -0.32, 1.08)), 0.042, 0.036, 8, ao, uv)

    # Head behind viewfinder + cap
    _add_ellipsoid(bm, 1, Vector((0.0, -0.10, 1.18)), Vector((0.090, 0.104, 0.110)), lean, 10, 6, ao, uv, 0.70, 0.98)
    _add_ellipsoid(bm, 3, Vector((0.0, -0.09, 1.24)), Vector((0.100, 0.112, 0.064)), lean, 10, 4, ao, uv, 0.75, 1.0)

    # Pro DSLR body + iconic white 600mm f/4 telephoto lens + black hood + monopod to ground
    _add_box(bm, 3, Vector((0.0, -0.26, 1.12)), Vector((0.15, 0.10, 0.14)), I, ao, uv, 0.80, bevel=0.012)
    _add_capsule(bm, 4, Vector((0.0, -0.31, 1.12)), Vector((0.0, -0.68, 1.13)), 0.048, 0.072, 10, ao, uv, 0.84, 0.98)
    _add_capsule(bm, 3, Vector((0.0, -0.68, 1.13)), Vector((0.0, -0.82, 1.13)), 0.074, 0.076, 10, ao, uv, 0.78, 0.90)
    _add_capsule(bm, 3, Vector((0.0, -0.48, 0.02)), Vector((0.0, -0.48, 1.06)), 0.014, 0.016, 6, ao, uv, 0.65, 0.88)

    _finalize_and_export("SM_ArchKit_FIA_Photographer", mesh, bm)


# ---------------------------------------------------------------------------
# 3. SM_ArchKit_FIA_PitEngineer — Race Engineer with Headset & Telemetry Tablet
# ---------------------------------------------------------------------------
def build_pit_engineer() -> None:
    mesh, bm, ao, uv = _new_scene(
        "SM_ArchKit_FIA_PitEngineer",
        ["CrowdPants", "CrowdSkin", "EngineerJacket", "DarkSteel", "RedAccent", "PitMonitor"],
    )
    I = Matrix.Identity(3)
    for sx in (-1.0, 1.0):
        _add_ellipsoid(bm, 3, Vector((sx * 0.12, -0.04, 0.045)), Vector((0.052, 0.105, 0.044)), I, 8, 4, ao, uv, 0.46, 0.72)
        _add_capsule(bm, 0, Vector((sx * 0.12, 0.02, 0.09)), Vector((sx * 0.11, 0.0, 0.49)), 0.052, 0.066, 8, ao, uv, 0.58, 0.78)
        _add_capsule(bm, 0, Vector((sx * 0.11, 0.0, 0.49)), Vector((sx * 0.095, 0.01, 0.89)), 0.068, 0.082, 8, ao, uv, 0.70, 0.84)

    _add_ellipsoid(bm, 0, Vector((0.0, 0.01, 0.91)), Vector((0.165, 0.118, 0.095)), I, 10, 5, ao, uv, 0.66, 0.82)
    _add_ellipsoid(bm, 2, Vector((0.0, 0.0, 1.21)), Vector((0.195, 0.132, 0.25)), I, 10, 6, ao, uv, 0.70, 0.98)
    # Shoulder accent stripe
    _add_ellipsoid(bm, 4, Vector((0.0, 0.0, 1.38)), Vector((0.202, 0.122, 0.045)), I, 10, 4, ao, uv, 0.82, 1.0)

    # Arms holding angled telemetry tablet in front of chest
    _add_capsule(bm, 2, Vector((-0.20, 0.0, 1.37)), Vector((-0.22, -0.10, 1.14)), 0.052, 0.044, 8, ao, uv)
    _add_capsule(bm, 1, Vector((-0.22, -0.10, 1.14)), Vector((-0.10, -0.28, 1.18)), 0.040, 0.034, 8, ao, uv)
    _add_capsule(bm, 2, Vector((0.20, 0.0, 1.37)), Vector((0.22, -0.10, 1.14)), 0.052, 0.044, 8, ao, uv)
    _add_capsule(bm, 1, Vector((0.22, -0.10, 1.14)), Vector((0.10, -0.28, 1.18)), 0.040, 0.034, 8, ao, uv)

    # Glowing telemetry tablet
    tab_rot = Euler((math.radians(32.0), 0.0, 0.0), "XYZ").to_matrix()
    _add_box(bm, 3, Vector((0.0, -0.32, 1.20)), Vector((0.26, 0.018, 0.19)), tab_rot, ao, uv, 0.82)
    _add_box(bm, 5, Vector((0.0, -0.31, 1.205)), Vector((0.23, 0.008, 0.16)), tab_rot, ao, uv, 0.98)

    # Head + over-ear pit-wall comms headset + boom mic
    _add_capsule(bm, 1, Vector((0.0, 0.0, 1.45)), Vector((0.0, -0.01, 1.53)), 0.048, 0.046, 8, ao, uv)
    _add_ellipsoid(bm, 1, Vector((0.0, -0.01, 1.62)), Vector((0.090, 0.102, 0.110)), I, 10, 6, ao, uv, 0.72, 1.0)
    # Earcups + headband + mic boom
    for sx in (-1.0, 1.0):
        _add_ellipsoid(bm, 3, Vector((sx * 0.102, -0.01, 1.62)), Vector((0.028, 0.046, 0.054)), I, 8, 4, ao, uv, 0.78, 0.95)
    _add_capsule(bm, 3, Vector((-0.095, -0.01, 1.66)), Vector((0.0, -0.01, 1.75)), 0.014, 0.014, 6, ao, uv)
    _add_capsule(bm, 3, Vector((0.095, -0.01, 1.66)), Vector((0.0, -0.01, 1.75)), 0.014, 0.014, 6, ao, uv)
    _add_capsule(bm, 4, Vector((-0.095, -0.04, 1.60)), Vector((-0.01, -0.13, 1.57)), 0.008, 0.008, 6, ao, uv)

    _finalize_and_export("SM_ArchKit_FIA_PitEngineer", mesh, bm)


# ---------------------------------------------------------------------------
# 4. SM_ArchKit_FIA_PitCrew — Helmeted Pit-Lane Mechanic with Wheelgun
# ---------------------------------------------------------------------------
def build_pit_crew() -> None:
    mesh, bm, ao, uv = _new_scene(
        "SM_ArchKit_FIA_PitCrew",
        ["PitSuitRed", "WhiteHelmet", "DarkSteel", "GalvSteel"],
    )
    I = Matrix.Identity(3)
    # Slightly athletic ready stance
    for sx in (-1.0, 1.0):
        _add_ellipsoid(bm, 2, Vector((sx * 0.16, -0.05, 0.048)), Vector((0.056, 0.11, 0.046)), I, 8, 4, ao, uv, 0.45, 0.70)
        _add_capsule(bm, 0, Vector((sx * 0.16, 0.01, 0.09)), Vector((sx * 0.16, -0.04, 0.48)), 0.058, 0.072, 8, ao, uv, 0.56, 0.76)
        _add_capsule(bm, 0, Vector((sx * 0.16, -0.04, 0.48)), Vector((sx * 0.11, 0.02, 0.87)), 0.074, 0.088, 8, ao, uv, 0.68, 0.82)

    _add_ellipsoid(bm, 0, Vector((0.0, 0.02, 0.89)), Vector((0.18, 0.13, 0.105)), I, 10, 5, ao, uv, 0.64, 0.82)
    _add_ellipsoid(bm, 0, Vector((0.0, 0.0, 1.19)), Vector((0.21, 0.145, 0.25)), I, 10, 6, ao, uv, 0.70, 0.96)
    # Racing belt & shoulder straps
    _add_ellipsoid(bm, 2, Vector((0.0, 0.0, 0.96)), Vector((0.19, 0.138, 0.036)), I, 10, 4, ao, uv, 0.72, 0.90)

    # Arms gripping pneumatic impact wheelgun in front
    _add_capsule(bm, 0, Vector((-0.22, 0.0, 1.35)), Vector((-0.24, -0.14, 1.10)), 0.056, 0.048, 8, ao, uv)
    _add_capsule(bm, 2, Vector((-0.24, -0.14, 1.10)), Vector((-0.06, -0.28, 1.04)), 0.044, 0.038, 8, ao, uv)
    _add_capsule(bm, 0, Vector((0.22, 0.0, 1.35)), Vector((0.24, -0.14, 1.12)), 0.056, 0.048, 8, ao, uv)
    _add_capsule(bm, 2, Vector((0.24, -0.14, 1.12)), Vector((0.06, -0.26, 1.06)), 0.044, 0.038, 8, ao, uv)

    # Pneumatic wheelgun
    _add_capsule(bm, 3, Vector((0.0, -0.22, 1.08)), Vector((0.0, -0.46, 1.06)), 0.036, 0.024, 8, ao, uv, 0.80, 0.96)
    _add_capsule(bm, 2, Vector((0.0, -0.26, 0.96)), Vector((0.0, -0.28, 1.08)), 0.020, 0.022, 6, ao, uv)

    # Full-face FIA pit helmet + dark visor
    _add_ellipsoid(bm, 1, Vector((0.0, -0.02, 1.60)), Vector((0.128, 0.148, 0.142)), I, 12, 6, ao, uv, 0.72, 1.0)
    _add_ellipsoid(bm, 2, Vector((0.0, -0.115, 1.61)), Vector((0.108, 0.068, 0.052)), I, 10, 4, ao, uv, 0.76, 0.95)

    _finalize_and_export("SM_ArchKit_FIA_PitCrew", mesh, bm)


# ---------------------------------------------------------------------------
# 5. SM_ArchKit_FIA_TyreTrolley — 4-Tyre Thermal-Blanket Wheeled Paddock Trolley
# ---------------------------------------------------------------------------
def build_tyre_trolley() -> None:
    mesh, bm, ao, uv = _new_scene(
        "SM_ArchKit_FIA_TyreTrolley",
        ["GalvSteel", "DarkSteel", "RubberPad", "RedAccent"],
    )
    I = Matrix.Identity(3)
    # Wheeled steel base frame (1.46 m x 0.72 m)
    _add_box(bm, 0, Vector((0.0, 0.0, 0.16)), Vector((1.46, 0.72, 0.05)), I, ao, uv, 0.78, bevel=0.008)
    for sx in (-0.64, 0.64):
        for sy in (-0.28, 0.28):
            _add_cylinder_wheel(bm, 2, Vector((sx, sy, 0.075)), 0.075, 0.045, "Y", 10, ao, uv, 0.58)
            _add_box(bm, 1, Vector((sx, sy, 0.12)), Vector((0.05, 0.06, 0.08)), I, ao, uv, 0.68)

    # Vertical tubular frame rails + push handle + power control box
    for sy in (-0.33, 0.33):
        _add_capsule(bm, 0, Vector((-0.70, sy, 0.18)), Vector((-0.70, sy, 1.08)), 0.018, 0.018, 8, ao, uv)
        _add_capsule(bm, 0, Vector((0.70, sy, 0.18)), Vector((0.70, sy, 1.08)), 0.018, 0.018, 8, ao, uv)
        _add_capsule(bm, 0, Vector((-0.70, sy, 1.06)), Vector((0.70, sy, 1.06)), 0.018, 0.018, 8, ao, uv)
    _add_capsule(bm, 1, Vector((-0.72, -0.33, 1.06)), Vector((-0.72, 0.33, 1.06)), 0.020, 0.020, 8, ao, uv)
    _add_box(bm, 1, Vector((0.72, 0.0, 0.84)), Vector((0.10, 0.36, 0.26)), I, ao, uv, 0.80, bevel=0.01)

    # 4 GT3 slick tyres standing upright wrapped in red/black thermal blankets
    for tx in (-0.495, -0.165, 0.165, 0.495):
        _add_cylinder_wheel(bm, 2, Vector((tx, 0.0, 0.54)), 0.335, 0.295, "X", 14, ao, uv, 0.72)
        # Thermal tyre-warmer blanket band around tread + side Velcro collar
        _add_cylinder_wheel(bm, 3, Vector((tx, 0.0, 0.54)), 0.344, 0.245, "X", 14, ao, uv, 0.86)
        _add_cylinder_wheel(bm, 1, Vector((tx, 0.0, 0.54)), 0.18, 0.305, "X", 10, ao, uv, 0.65)

    _finalize_and_export("SM_ArchKit_FIA_TyreTrolley", mesh, bm)


# ---------------------------------------------------------------------------
# 6. SM_ArchKit_FIA_NitrogenCart — Twin-Bottle Nitrogen / Wheelgun Air Cart
# ---------------------------------------------------------------------------
def build_nitrogen_cart() -> None:
    mesh, bm, ao, uv = _new_scene(
        "SM_ArchKit_FIA_NitrogenCart",
        ["GalvSteel", "DarkSteel", "RubberPad", "NitrogenBottle", "HazardYellow"],
    )
    I = Matrix.Identity(3)
    # Wheeled baseplate + rear push handle
    _add_box(bm, 1, Vector((0.0, 0.0, 0.12)), Vector((0.84, 0.52, 0.045)), I, ao, uv, 0.74, bevel=0.008)
    for sx in (-0.44, 0.44):
        _add_cylinder_wheel(bm, 2, Vector((sx, 0.16, 0.14)), 0.14, 0.055, "X", 12, ao, uv, 0.62)
        _add_capsule(bm, 0, Vector((sx * 0.88, 0.22, 0.14)), Vector((sx * 0.88, 0.26, 1.24)), 0.018, 0.018, 8, ao, uv)
    _add_capsule(bm, 0, Vector((-0.39, 0.26, 1.24)), Vector((0.39, 0.26, 1.24)), 0.020, 0.020, 8, ao, uv)
    # Retaining waist strap
    _add_box(bm, 4, Vector((0.0, -0.02, 0.78)), Vector((0.76, 0.34, 0.055)), I, ao, uv, 0.86)

    # Twin high-pressure nitrogen cylinders + brass/steel pressure regulators
    for sx in (-0.17, 0.17):
        _add_capsule(bm, 3, Vector((sx, 0.0, 0.22)), Vector((sx, 0.0, 1.32)), 0.125, 0.125, 12, ao, uv, 0.72, 0.94)
        _add_capsule(bm, 0, Vector((sx, 0.0, 1.34)), Vector((sx, 0.0, 1.48)), 0.032, 0.026, 8, ao, uv, 0.82, 0.96)
        _add_box(bm, 4, Vector((sx, -0.07, 1.44)), Vector((0.08, 0.06, 0.08)), I, ao, uv, 0.90)

    # Side coiled pneumatic hose reel
    _add_cylinder_wheel(bm, 4, Vector((0.40, 0.12, 0.88)), 0.16, 0.06, "X", 12, ao, uv, 0.86)

    _finalize_and_export("SM_ArchKit_FIA_NitrogenCart", mesh, bm)


# ---------------------------------------------------------------------------
# 7. SM_ArchKit_Spa_ArdennesBracken — Mossy Fallen Spruce Log + Bracken Ferns
# ---------------------------------------------------------------------------
def build_ardennes_bracken() -> None:
    mesh, bm, ao, uv = _new_scene(
        "SM_ArchKit_Spa_ArdennesBracken",
        ["BarkBrown", "UnderstorySpa"],
    )
    I = Matrix.Identity(3)
    # Fallen gnarled mossy Ardennes spruce log (~3.1 m long)
    _add_capsule(bm, 0, Vector((-1.55, -0.18, 0.15)), Vector((-0.15, 0.06, 0.22)), 0.18, 0.21, 9, ao, uv, 0.48, 0.76)
    _add_capsule(bm, 0, Vector((-0.15, 0.06, 0.22)), Vector((1.48, 0.14, 0.14)), 0.20, 0.13, 9, ao, uv, 0.56, 0.74)
    # Broken branch stub
    _add_capsule(bm, 0, Vector((-0.45, 0.02, 0.26)), Vector((-0.82, -0.35, 0.56)), 0.075, 0.042, 7, ao, uv, 0.62, 0.84)

    # Ground forest duff / moss cushions flanking log
    for cx, cy, rx, ry, rz in (
        (-0.85, -0.25, 0.72, 0.55, 0.12),
        (0.25, 0.22, 0.85, 0.60, 0.14),
        (1.05, -0.15, 0.68, 0.52, 0.11),
    ):
        _add_ellipsoid(bm, 1, Vector((cx, cy, 0.04)), Vector((rx, ry, rz)), I, 8, 4, ao, uv, 0.42, 0.72)

    # 18 arched bracken fern fronds radiating organically around the fallen log
    frond_clusters = [(-1.05, 0.28), (-0.15, -0.34), (0.65, 0.36), (1.15, -0.26)]
    for ci, (fx, fy) in enumerate(frond_clusters):
        for k in range(5):
            ang = (k / 5.0) * 2.0 * math.pi + ci * 0.65
            flen = 0.55 + 0.22 * ((k + ci) % 3) / 2.0
            f_h = 0.38 + 0.16 * ((k * 2 + ci) % 3) / 2.0
            dx, dy = math.cos(ang), math.sin(ang)
            nx, ny = -dy, dx
            # 3-segment arched blade ribbon
            p0 = Vector((fx, fy, 0.04))
            p1 = Vector((fx + dx * flen * 0.45, fy + dy * flen * 0.45, f_h))
            p2 = Vector((fx + dx * flen * 0.85, fy + dy * flen * 0.85, f_h * 0.82))
            p3 = Vector((fx + dx * flen, fy + dy * flen, f_h * 0.46))
            w1, w2 = 0.14, 0.09
            for z_off, flip in ((0.003, False), (-0.003, True)):
                off = Vector((0.0, 0.0, z_off))
                v0 = bm.verts.new(p0 + off)
                v1l = bm.verts.new(p1 + Vector((nx * w1, ny * w1, 0.0)) + off)
                v1r = bm.verts.new(p1 - Vector((nx * w1, ny * w1, 0.0)) + off)
                v2l = bm.verts.new(p2 + Vector((nx * w2, ny * w2, 0.0)) + off)
                v2r = bm.verts.new(p2 - Vector((nx * w2, ny * w2, 0.0)) + off)
                v3 = bm.verts.new(p3 + off)
                tris = ((v0, v1r, v1l), (v1r, v2r, v2l, v1l), (v2r, v3, v2l)) if flip else ((v0, v1l, v1r), (v1l, v2l, v2r, v1r), (v2l, v3, v2r))
                for verts in tris:
                    f = bm.faces.new(verts)
                    f.material_index = 1
                    f.smooth = True
                    _set_ao_uv([f], ao, uv, 0.78)

    _finalize_and_export("SM_ArchKit_Spa_ArdennesBracken", mesh, bm)


# ---------------------------------------------------------------------------
# 8. SM_ArchKit_Monza_ParkRailing — Parco di Monza Estate Iron Railing + Leaf Litter
# ---------------------------------------------------------------------------
def build_monza_park_railing() -> None:
    mesh, bm, ao, uv = _new_scene(
        "SM_ArchKit_Monza_ParkRailing",
        ["DarkSteel", "Concrete", "UnderstoryMonza"],
    )
    I = Matrix.Identity(3)
    # Stone plinth end posts (3.2 m bay)
    for sx in (-1.60, 1.60):
        _add_box(bm, 1, Vector((sx, 0.0, 0.44)), Vector((0.26, 0.26, 0.96)), I, ao, uv, 0.78, bevel=0.015)
        _add_box(bm, 1, Vector((sx, 0.0, 0.96)), Vector((0.32, 0.32, 0.09)), I, ao, uv, 0.88, bevel=0.012)
    # Low stone curb plinth running beneath railing
    _add_box(bm, 1, Vector((0.0, 0.0, 0.10)), Vector((3.04, 0.18, 0.24)), I, ao, uv, 0.72, bevel=0.01)

    # Top & bottom wrought-iron horizontal rails + vertical Estate pickets
    _add_box(bm, 0, Vector((0.0, 0.0, 0.86)), Vector((3.06, 0.042, 0.045)), I, ao, uv, 0.84)
    _add_box(bm, 0, Vector((0.0, 0.0, 0.30)), Vector((3.06, 0.036, 0.036)), I, ao, uv, 0.76)
    for k in range(13):
        px = -1.38 + k * (2.76 / 12.0)
        _add_capsule(bm, 0, Vector((px, 0.0, 0.22)), Vector((px, 0.0, 0.94)), 0.012, 0.010, 6, ao, uv, 0.72, 0.92)

    # Wind-blown Lombardy autumn leaf-litter mounds banked against stone base
    for lx, ly, rx, ry, rz in (
        (-0.95, -0.18, 0.78, 0.38, 0.08),
        (0.10, 0.16, 0.92, 0.42, 0.09),
        (1.02, -0.14, 0.72, 0.36, 0.08),
    ):
        _add_ellipsoid(bm, 2, Vector((lx, ly, 0.03)), Vector((rx, ry, rz)), I, 8, 4, ao, uv, 0.48, 0.76)

    _finalize_and_export("SM_ArchKit_Monza_ParkRailing", mesh, bm)


def main() -> None:
    build_flag_marshal()
    build_photographer()
    build_pit_engineer()
    build_pit_crew()
    build_tyre_trolley()
    build_nitrogen_cart()
    build_ardennes_bracken()
    build_monza_park_railing()
    print(f"Track 3.1 Wave 2 Blender FBX assets complete in {OUT_DIR}")


if __name__ == "__main__":
    main()
