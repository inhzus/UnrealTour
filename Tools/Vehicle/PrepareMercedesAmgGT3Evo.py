"""Normalize, fine-model, and export the Mercedes-AMG GT3 Evo (#3 Red Bull) for UnrealTour.

Source package (Sketchfab, CC BY 4.0):
  "Mercedes Benz AMG GT3 Red Bull" by toddeppe
  https://sketchfab.com/3d-models/mercedes-benz-amg-gt3-red-bull-83c34fe5c0d64d838bc3c5e0f2d7f56a
  Downloaded with Tools/Sketchfab/sketchfab.ps1 into Saved/MercedesAmgGT3Evo/source/.

Run headless with Blender 5.3:
  blender -b --factory-startup --disable-autoexec --python-exit-code 1 \
      -P Tools/Vehicle/PrepareMercedesAmgGT3Evo.py -- Saved/MercedesAmgGT3Evo/source/scene.gltf \
      [--out Saved/MercedesAmgGT3Evo]
"""
import argparse
from array import array
import json
import math
import sys
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix, Vector

ROOT = Path(__file__).resolve().parents[2]
MAT_ORDER = ["BODY", "CHASSIS", "GLASS", "BRAKELIGHT", "INTERIOR", "TIRE", "WHEEL"]
CORNER_TITLE = {"FL": "FL", "FR": "FR", "RL": "RL", "RR": "RR"}

# Official Mercedes-AMG GT3 Evo & UnrealTour vehicle geometry constants (metres).
TARGET_WHEELBASE_M = 2.625           # FIA Mercedes-AMG GT3 Evo wheelbase (2,625 mm)
STATIC_FRONT_SHARE = 0.51            # 51/49 front-mid 6.2L NA V8 static weight split
EFFECTIVE_RADIUS_M = 0.340           # shared GT3 rolling radius (680 mm diameter)
FRONT_TIRE_WIDTH_M = 0.315           # 315 mm FIA GT3 front slick
REAR_TIRE_WIDTH_M = 0.335            # 335 mm staggered FIA GT3 rear slick
TARGET_HALF_TRACK_M = 0.820          # 1,640 mm symmetric centerline track (matches AMG wheel wells cleanly)
CHASSIS_ORIGIN_HEIGHT_M = 0.50       # actor CG origin 50.0 cm above ground plane
TARGET_SPLITTER_CLEARANCE_M = 0.076  # FIA GT3 endurance front splitter clearance (>=35mm full-lock arch clearance)
STATIC_FRONT_CAMBER_DEG = -2.6       # FIA GT3 front-mid camber
STATIC_REAR_CAMBER_DEG = -2.2        # FIA GT3 rear camber
FULL_LOCK_STEER_DEG = 25.0

BRAKELIGHT_PARENTS = (
    "Glass-PlasticRed_",
    "Glass-PlasticWhite_",
    "Glass-ReflectorRed_",
    "Glass-AluminumAMG_",
)
SPLIT_AT_X0_PARENTS = (
    "Glass-TailLightCover_",
    "Glass-PlasticGlossBlack_",
)


def parse_args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("source", help="scene.gltf (or its package directory)")
    ap.add_argument("--out", default=str(ROOT / "Saved" / "MercedesAmgGT3Evo"))
    return ap.parse_args(argv)


def mesh_bbox(obj):
    lo = [math.inf] * 3
    hi = [-math.inf] * 3
    for v in obj.data.vertices:
        for i in range(3):
            lo[i] = min(lo[i], v.co[i])
            hi[i] = max(hi[i], v.co[i])
    return Vector(lo), Vector(hi)


def classify_parent(chain):
    p0 = chain[0] if chain else ""
    full = "/".join(chain)
    corner = None
    for tag in ("FL", "FR", "RL", "RR"):
        if f"-{tag}_" in p0 or f"-{tag}-" in p0 or f"-{tag}_" in full:
            corner = tag
            break
    if p0.startswith(("Caliper-", "Duct-")):
        if corner is None:
            raise ValueError(f"Brake part without corner: {chain}")
        return "brake", corner
    if p0.startswith(("Tire-", "Rim-", "Disc-")):
        if corner is None:
            raise ValueError(f"Wheel part without corner: {chain}")
        return "wheel", corner
    return "shell", None


def transform_mesh_with_normals(me, xform):
    nmat = xform.to_3x3().inverted_safe().transposed()
    normals = None
    if me.has_custom_normals:
        normals = [(nmat @ cn.vector).normalized() for cn in me.corner_normals]
    me.transform(xform)
    if xform.determinant() < 0:
        me.flip_normals()
        if normals is not None:
            reordered = [None] * len(normals)
            for poly in me.polygons:
                ls = poly.loop_start
                lt = poly.loop_total
                for k in range(lt):
                    reordered[ls + k] = normals[ls + (lt - 1 - k)]
            normals = reordered
    me.update()
    if normals is not None:
        me.normals_split_custom_set(normals)
        me.update()


def mirror_mesh_y(src_obj, new_name):
    me = src_obj.data.copy()
    me.name = new_name
    ob = bpy.data.objects.new(new_name, me)
    bpy.context.scene.collection.objects.link(ob)
    transform_mesh_with_normals(me, Matrix.Diagonal((1.0, -1.0, 1.0, 1.0)))
    return ob


def split_mesh_by_predicate(obj, pred, true_name, false_name):
    """Split a mesh object into two clean objects based on triangle centroid predicate."""
    src_me = obj.data
    src_me.calc_loop_triangles()
    corner_normals = src_me.corner_normals
    uv_layer = src_me.uv_layers[0] if src_me.uv_layers else None

    def build_half(name, want):
        verts, vmap, faces, loop_nrms = [], {}, [], []
        uvs = array("f")
        for tri in src_me.loop_triangles:
            p0 = src_me.vertices[tri.vertices[0]].co
            p1 = src_me.vertices[tri.vertices[1]].co
            p2 = src_me.vertices[tri.vertices[2]].co
            ctr = (p0 + p1 + p2) / 3.0
            if bool(pred(ctr)) != want:
                continue
            f = []
            for vi in tri.vertices:
                if vi not in vmap:
                    vmap[vi] = len(verts)
                    p = src_me.vertices[vi].co
                    verts.append((p.x, p.y, p.z))
                f.append(vmap[vi])
            faces.append(tuple(f))
            for li in tri.loops:
                loop_nrms.append(tuple(corner_normals[li].vector))
                if uv_layer is not None:
                    uv = uv_layer.data[li].uv
                    uvs.extend((uv.x, uv.y))
        me = bpy.data.meshes.new(name)
        me.from_pydata(verts, [], faces)
        for m in src_me.materials:
            me.materials.append(m)
        me.polygons.foreach_set("use_smooth", [True] * len(faces))
        me.update()
        if uv_layer is not None and faces:
            ul = me.uv_layers.new(name="UV0")
            ul.data.foreach_set("uv", uvs)
        if faces:
            me.normals_split_custom_set(loop_nrms)
        me.update()
        ob = bpy.data.objects.new(name, me)
        bpy.context.scene.collection.objects.link(ob)
        return ob

    a_ob = build_half(true_name, True)
    b_ob = build_half(false_name, False)
    bpy.data.objects.remove(obj, do_unlink=True)
    return a_ob, b_ob


def subdivide_tire_smooth(tire_obj):
    """Upgrade 576-tri AMG source tire to 2,304 smooth tris via quad-join + Catmull-Clark subdiv."""
    me = tire_obj.data
    orig_tris = len(me.polygons)
    # Remove duplicate UV layers before subdiv so only UV0 is interpolated cleanly.
    layers = list(me.uv_layers)
    while len(layers) > 1:
        me.uv_layers.remove(layers.pop())
    bm = bmesh.new()
    bm.from_mesh(me)
    bmesh.ops.join_triangles(
        bm, faces=bm.faces,
        cmp_seam=False, cmp_sharp=False, cmp_uvs=True, cmp_vcols=False, cmp_materials=True,
        angle_face_threshold=math.radians(40), angle_shape_threshold=math.radians(40),
    )
    bm.to_mesh(me)
    bm.free()
    me.polygons.foreach_set("use_smooth", [True] * len(me.polygons))
    me.update()

    mod = tire_obj.modifiers.new("SmoothTireSubdiv", "SUBSURF")
    mod.subdivision_type = "CATMULL_CLARK"
    mod.levels = 1
    mod.render_levels = 1
    mod.uv_smooth = "PRESERVE_CORNERS"

    deps = bpy.context.evaluated_depsgraph_get()
    ev = tire_obj.evaluated_get(deps)
    new_me = bpy.data.meshes.new_from_object(ev)
    new_me.name = me.name + "_Subdiv"
    new_me.polygons.foreach_set("use_smooth", [True] * len(new_me.polygons))
    new_me.update()
    tire_obj.modifiers.remove(mod)
    tire_obj.data = new_me
    bpy.data.meshes.remove(me)
    new_me.calc_loop_triangles()
    print(f"Subdivided {tire_obj.name}: {orig_tris} tris -> {len(new_me.loop_triangles)} smooth tris")


def create_fia_rain_light_pod(rear_x_m, z_center_m, glass_mat):
    """Create a flush FIA center vertical LED rain light pod in the center diffuser slot.

    UVs are placed strictly inside [0.935, 0.985] x [0.935, 0.985] (disjoint from all
    source Glass UVs) so channel B of T_MercedesAmgGT3Evo_BRAKELIGHT_Emissive lights it cleanly.
    """
    half_w = 0.022   # 44 mm wide FIA rain light lens
    half_h = 0.028   # 56 mm tall FIA rain light lens
    depth = 0.012    # 12 mm shallow flush housing
    x0 = rear_x_m - depth
    x1 = rear_x_m + 0.008
    z0 = z_center_m - half_h
    z1 = z_center_m + half_h

    verts = [
        # Rear luminous face (facing -X)
        (x0, -half_w, z0), (x0,  half_w, z0), (x0,  half_w, z1), (x0, -half_w, z1),
        # Housing back into bumper
        (x1, -half_w, z0), (x1,  half_w, z0), (x1,  half_w, z1), (x1, -half_w, z1),
    ]
    faces = [
        (0, 3, 2, 1),  # Rear face (-X normal)
        (4, 5, 6, 7),  # Front face (+X)
        (0, 1, 5, 4),  # Bottom (-Z)
        (3, 7, 6, 2),  # Top (+Z)
        (0, 4, 7, 3),  # Right (-Y)
        (1, 2, 6, 5),  # Left (+Y)
    ]
    me = bpy.data.meshes.new("FIA_RainLight_Pod")
    me.from_pydata(verts, [], faces)
    if glass_mat is not None:
        me.materials.append(glass_mat)
    me.update()
    ul = me.uv_layers.new(name="UV0")
    # Put rear face strictly in B-channel rain light UV box; sides in dark unlit bezel corner [0.90, 0.92]
    for poly in me.polygons:
        if poly.index == 0:
            box = ((0.94, 0.94), (0.94, 0.98), (0.98, 0.98), (0.98, 0.94))
        else:
            box = ((0.905, 0.905), (0.905, 0.92), (0.92, 0.92), (0.92, 0.905))
        for k, li in enumerate(poly.loop_indices):
            ul.data[li].uv = box[k % 4]
    me.update()
    ob = bpy.data.objects.new("FIA_RainLight_Pod", me)
    bpy.context.scene.collection.objects.link(ob)
    ob["tour_part"] = "Glass-FIA-RainLight"
    return ob


def signed_dist_to_steered_tire(vx, vy, vz, hx, hy, hz, r, hw, steer_rad, camber_rad):
    side_sign = 1.0 if hy > 0.0 else -1.0
    dx = vx - hx
    dy = vy - hy
    dz = vz - hz
    ca, sa = math.cos(steer_rad), math.sin(steer_rad)
    sx = dx * ca + dy * sa
    sy = -dx * sa + dy * ca
    sz = dz
    cb = side_sign * camber_rad
    cc, sc = math.cos(cb), math.sin(cb)
    ly = sy * cc - sz * sc
    lz = sy * sc + sz * cc
    radial = math.hypot(sx, lz)
    dr = max(0.0, radial - r)
    dly = max(0.0, abs(ly) - hw)
    if dr == 0.0 and dly == 0.0:
        return -min(r - radial, hw - abs(ly)), (sx, ly, lz)
    return math.hypot(dr, dly), (sx, ly, lz)


def recess_inner_wheel_well_liners(objs, target_hub, target_width, min_margin_m=0.044):
    moved = 0
    corners = [
        ("FL", target_hub["FL"], target_width["FL"] * 0.5, STATIC_FRONT_CAMBER_DEG, (-FULL_LOCK_STEER_DEG, 0.0, FULL_LOCK_STEER_DEG)),
        ("FR", target_hub["FR"], target_width["FR"] * 0.5, STATIC_FRONT_CAMBER_DEG, (-FULL_LOCK_STEER_DEG, 0.0, FULL_LOCK_STEER_DEG)),
        ("RL", target_hub["RL"], target_width["RL"] * 0.5, STATIC_REAR_CAMBER_DEG, (0.0,)),
        ("RR", target_hub["RR"], target_width["RR"] * 0.5, STATIC_REAR_CAMBER_DEG, (0.0,)),
    ]
    for obj in objs:
        me = obj.data
        changed = False
        for v in me.vertices:
            vx, vy, vz = v.co.x, v.co.y, v.co.z
            if vz < 0.14 or vz > 0.78 or abs(vy) > 0.945:
                continue
            for tag, hub, hw, cam_deg, steers in corners:
                if (vy > 0.0) != (hub.y > 0.0):
                    continue
                if abs(vx - hub.x) > 0.48:
                    continue
                side = 1.0 if hub.y > 0.0 else -1.0
                for _ in range(3):
                    worst_d = math.inf
                    worst_push = Vector((0.0, 0.0, 0.0))
                    for sdeg in steers:
                        d, _ = signed_dist_to_steered_tire(
                            vx, vy, vz, hub.x, hub.y, hub.z,
                            EFFECTIVE_RADIUS_M, hw, math.radians(sdeg), math.radians(cam_deg)
                        )
                        if d < worst_d:
                            worst_d = d
                            if abs(vy) < abs(hub.y) - hw + 0.06:
                                worst_push = Vector((0.0, -side, 0.0))
                            else:
                                rv = Vector((vx - hub.x, 0.0, max(0.0, vz - hub.z)))
                                worst_push = rv.normalized() if rv.length >= 1e-4 else Vector((0.0, 0.0, 1.0))
                    if worst_d < min_margin_m:
                        delta = (min_margin_m - worst_d) + 0.002
                        vx += worst_push.x * delta
                        vy += worst_push.y * delta
                        vz += worst_push.z * delta
                        changed = True
                        moved += 1
                    else:
                        break
            v.co.x, v.co.y, v.co.z = vx, vy, vz
        if changed:
            me.update()
    return moved


def measure_clearances(body_objs, liner_objs, target_hub, target_width):
    report = {}
    for tag in ("FL", "FR", "RL", "RR"):
        hub = target_hub[tag]
        hw = target_width[tag] * 0.5
        is_front = tag in ("FL", "FR")
        cam_deg = STATIC_FRONT_CAMBER_DEG if is_front else STATIC_REAR_CAMBER_DEG
        steers = (0.0, -FULL_LOCK_STEER_DEG, FULL_LOCK_STEER_DEG) if is_front else (0.0,)
        c_rep = {}
        for sdeg in steers:
            srad, crad = math.radians(sdeg), math.radians(cam_deg)
            min_body_3d = math.inf
            min_body_vert = math.inf
            min_liner_3d = math.inf
            for obj in body_objs:
                for v in obj.data.vertices:
                    if v.co.z < 0.14 or v.co.z > 0.92:
                        continue
                    if abs(v.co.x - hub.x) > 0.55 or abs(v.co.y - hub.y) > 0.45:
                        continue
                    d, (sx, ly, lz) = signed_dist_to_steered_tire(
                        v.co.x, v.co.y, v.co.z, hub.x, hub.y, hub.z,
                        EFFECTIVE_RADIUS_M, hw, srad, crad
                    )
                    if d < min_body_3d:
                        min_body_3d = d
                    if abs(sx) < 0.22 and abs(ly) <= hw and v.co.z > hub.z:
                        tire_top_z = hub.z + math.sqrt(max(0.0, EFFECTIVE_RADIUS_M ** 2 - sx * sx))
                        vc = v.co.z - tire_top_z
                        if vc < min_body_vert:
                            min_body_vert = vc
            for obj in liner_objs:
                for v in obj.data.vertices:
                    if v.co.z < 0.14 or v.co.z > 0.92:
                        continue
                    if abs(v.co.x - hub.x) > 0.55 or abs(v.co.y - hub.y) > 0.45:
                        continue
                    d, _ = signed_dist_to_steered_tire(
                        v.co.x, v.co.y, v.co.z, hub.x, hub.y, hub.z,
                        EFFECTIVE_RADIUS_M, hw, srad, crad
                    )
                    if d < min_liner_3d:
                        min_liner_3d = d
            c_rep[f"steer_{sdeg:+.0f}deg"] = {
                "body_vert_arch_mm": round(min_body_vert * 1000.0, 2) if math.isfinite(min_body_vert) else 999.0,
                "body_3d_min_mm": round(min_body_3d * 1000.0, 2) if math.isfinite(min_body_3d) else 999.0,
                "liner_3d_min_mm": round(min_liner_3d * 1000.0, 2) if math.isfinite(min_liner_3d) else 999.0,
            }
        report[CORNER_TITLE[tag]] = c_rep
    return report


def main():
    args = parse_args()
    src = Path(args.source)
    if src.is_dir():
        src = src / "scene.gltf"
    src = src.resolve()
    out_dir = Path(args.out)
    if not out_dir.is_absolute():
        out_dir = (ROOT / out_dir).resolve()
    mesh_dir = out_dir / "Meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)
    if not src.is_file():
        raise FileNotFoundError(src)

    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(src))
    bpy.context.view_layer.update()
    scene = bpy.context.scene

    # Rotate +90 deg around Z: source (-Y fwd, +X left, +Z up) -> (+X fwd, +Y left, +Z up).
    rot90 = Matrix.Rotation(math.pi * 0.5, 4, "Z")

    # 1. Bake transforms, orient +X forward, classify every part
    meshes = [o for o in scene.objects if o.type == "MESH"]
    info = {}
    glass_src_mat = None
    for obj in meshes:
        chain = []
        p = obj.parent
        while p is not None:
            chain.append(p.name)
            p = p.parent
        parent_name = chain[0] if chain else obj.name
        mats = [s.material.name for s in obj.material_slots if s.material]
        if len(mats) != 1:
            raise ValueError(f"{obj.name}: expected 1 material, got {mats}")
        role, corner = classify_parent(chain)
        mw = rot90 @ obj.matrix_world.copy()
        me = obj.data
        if me.users > 1:
            me = me.copy()
            obj.data = me
        transform_mesh_with_normals(me, mw)
        obj.parent = None
        obj.matrix_world = Matrix.Identity(4)

        mat_upper = mats[0].upper()
        if mat_upper == "GLASS" and glass_src_mat is None:
            glass_src_mat = obj.material_slots[0].material
        slot = mat_upper
        if any(parent_name.startswith(pref) for pref in BRAKELIGHT_PARENTS):
            slot = "BRAKELIGHT"

        obj["tour_part"] = parent_name
        info[obj.name] = {
            "parent": parent_name,
            "role": role,
            "corner": corner,
            "material": mat_upper,
            "slot": slot,
            "object": obj,
        }
    for obj in [o for o in scene.objects if o.type == "EMPTY"]:
        bpy.data.objects.remove(obj, do_unlink=True)
    bpy.context.view_layer.update()

    # 2. Split front/rear spanning Glass meshes at X=0 so rear covers stay in BRAKELIGHT
    for pref in SPLIT_AT_X0_PARENTS:
        key = next((k for k, d in info.items() if d["parent"].startswith(pref)), None)
        if key is None:
            continue
        item = info.pop(key)
        f_ob, r_ob = split_mesh_by_predicate(
            item["object"], lambda c: c.x > 0.0,
            f"{pref}Front", f"{pref}Rear",
        )
        f_ob["tour_part"] = f"{pref}Front"
        r_ob["tour_part"] = f"{pref}Rear"
        info[f_ob.name] = {
            "parent": f"{pref}Front", "role": "shell", "corner": None,
            "material": "GLASS", "slot": "GLASS", "object": f_ob,
        }
        info[r_ob.name] = {
            "parent": f"{pref}Rear", "role": "shell", "corner": None,
            "material": "GLASS", "slot": "BRAKELIGHT", "object": r_ob,
        }
        print(f"Split {pref}: front={len(f_ob.data.polygons)} tris (GLASS), rear={len(r_ob.data.polygons)} tris (BRAKELIGHT)")

    # Split Glass-PlasticRed_24 into outer brake lamps (|Y|>=0.15) and center high-mount LED bar (|Y|<0.15)
    pred_key = next((k for k, d in info.items() if d["parent"].startswith("Glass-PlasticRed_")), None)
    if pred_key is not None:
        item = info.pop(pred_key)
        c_ob, o_ob = split_mesh_by_predicate(
            item["object"], lambda c: abs(c.y) < 0.15,
            "Glass_PlasticRed_Center", "Glass_PlasticRed_Outer",
        )
        c_ob["tour_part"] = "Glass-PlasticRed-Center"
        o_ob["tour_part"] = "Glass-PlasticRed-Outer"
        info[c_ob.name] = {
            "parent": "Glass-PlasticRed-Center", "role": "shell", "corner": None,
            "material": "GLASS", "slot": "BRAKELIGHT", "object": c_ob,
        }
        info[o_ob.name] = {
            "parent": "Glass-PlasticRed-Outer", "role": "shell", "corner": None,
            "material": "GLASS", "slot": "BRAKELIGHT", "object": o_ob,
        }
        print(f"Split Glass-PlasticRed: center={len(c_ob.data.polygons)} tris, outer={len(o_ob.data.polygons)} tris")

    # 3. Subdivide all 4 AMG source tires (576 -> 2,304 smooth tris per tire!)
    for d in info.values():
        if d["parent"].startswith("Tire-"):
            subdivide_tire_smooth(d["object"])

    # 4. Measure raw axles, scale uniformly to exact FIA 2.625 m wheelbase, and set 51/49 CG + 58 mm splitter
    measured_raw = {}
    for tag in ("FL", "FR", "RL", "RR"):
        rim = next(d["object"] for d in info.values() if d["parent"].startswith(f"Rim-{tag}_"))
        rlo, rhi = mesh_bbox(rim)
        measured_raw[tag] = (rlo + rhi) * 0.5
    raw_front_x = 0.5 * (measured_raw["FL"].x + measured_raw["FR"].x)
    raw_rear_x = 0.5 * (measured_raw["RL"].x + measured_raw["RR"].x)
    raw_wb = raw_front_x - raw_rear_x
    uni_scale = TARGET_WHEELBASE_M / raw_wb
    scale_mat = Matrix.Diagonal((uni_scale, uni_scale, uni_scale, 1.0))
    for d in info.values():
        transform_mesh_with_normals(d["object"].data, scale_mat)
    bpy.context.view_layer.update()

    measured = {}
    for tag in ("FL", "FR", "RL", "RR"):
        rim = next(d["object"] for d in info.values() if d["parent"].startswith(f"Rim-{tag}_"))
        tire = next(d["object"] for d in info.values() if d["parent"].startswith(f"Tire-{tag}_"))
        disc = next(d["object"] for d in info.values() if d["parent"].startswith(f"Disc-{tag}_"))
        rlo, rhi = mesh_bbox(rim)
        tlo, thi = mesh_bbox(tire)
        dlo, dhi = mesh_bbox(disc)
        rc = (rlo + rhi) * 0.5
        tc = (tlo + thi) * 0.5
        measured[tag] = {
            "hub": Vector((tc.x, tc.y, tc.z)),
            "disc_center": (dlo + dhi) * 0.5,
            "tire_radius_x": (thi.x - tlo.x) * 0.5,
            "tire_radius_z": (thi.z - tlo.z) * 0.5,
            "tire_width": thi.y - tlo.y,
            "tire_min_z": tlo.z,
        }

    front_x = 0.5 * (measured["FL"]["hub"].x + measured["FR"]["hub"].x)
    rear_x = 0.5 * (measured["RL"]["hub"].x + measured["RR"]["hub"].x)
    wheelbase = front_x - rear_x
    y_mid = 0.25 * sum(measured[t]["hub"].y for t in ("FL", "FR", "RL", "RR"))

    splitter_raw_z = min(
        v.co.z
        for d in info.values() if d["role"] == "shell"
        for v in d["object"].data.vertices
        if v.co.x > front_x + 0.35
    )
    shell_z_shift = TARGET_SPLITTER_CLEARANCE_M - splitter_raw_z

    front_axle_m = (1.0 - STATIC_FRONT_SHARE) * wheelbase  # 49% of WB ahead of CG (+1.28625 m)
    rear_axle_m = STATIC_FRONT_SHARE * wheelbase           # 51% of WB behind CG (-1.33875 m)
    x_origin = front_x - front_axle_m

    shift = Vector((-x_origin, -y_mid, shell_z_shift))
    shift_mat = Matrix.Translation(shift)
    for d in info.values():
        d["object"].data.transform(shift_mat)
        d["object"].data.update()
    bpy.context.view_layer.update()

    # Add crisp flush FIA center vertical LED rain light pod in the dark diffuser slot below the H&R plate
    rear_center_xs = [
        v.co.x
        for d in info.values() if d["role"] == "shell"
        for v in d["object"].data.vertices
        if abs(v.co.y) < 0.06 and 0.30 <= v.co.z <= 0.38 and v.co.x < -1.8
    ]
    rain_x = min(rear_center_xs) if rear_center_xs else -2.345
    rain_pod = create_fia_rain_light_pod(rain_x, 0.340, glass_src_mat)
    info[rain_pod.name] = {
        "parent": "Glass-FIA-RainLight", "role": "shell", "corner": None,
        "material": "GLASS", "slot": "BRAKELIGHT", "object": rain_pod,
    }
    print(f"Added flush FIA center rain light pod at X={rain_x:.3f}m, Z=0.340m")

    # 5. Enforce L/R brake caliper & duct symmetry (FL->FR, RL->RR)
    for dst_tag, src_tag in (("FR", "FL"), ("RR", "RL")):
        dst_keys = [k for k, d in info.items() if d["role"] == "brake" and d["corner"] == dst_tag]
        src_items = [d for d in info.values() if d["role"] == "brake" and d["corner"] == src_tag]
        for k in dst_keys:
            bpy.data.objects.remove(info.pop(k)["object"], do_unlink=True)
        src_hub_s = measured[src_tag]["hub"] + shift
        dst_hub_s = measured[dst_tag]["hub"] + shift
        for sd in src_items:
            m_ob = mirror_mesh_y(sd["object"], f"{sd['parent']}_MirroredTo_{dst_tag}")
            fix = Vector((dst_hub_s.x - src_hub_s.x, dst_hub_s.y - (-src_hub_s.y), dst_hub_s.z - src_hub_s.z))
            m_ob.data.transform(Matrix.Translation(fix))
            m_ob.data.update()
            info[m_ob.name] = {
                "parent": f"{sd['parent']}_To_{dst_tag}", "role": "brake", "corner": dst_tag,
                "material": "WHEEL", "slot": "WHEEL", "object": m_ob,
            }

    # 6. Normalize wheels & calipers to exact FIA GT3 radius/widths/track
    target_hub = {
        "FL": Vector((front_axle_m, TARGET_HALF_TRACK_M, EFFECTIVE_RADIUS_M)),
        "FR": Vector((front_axle_m, -TARGET_HALF_TRACK_M, EFFECTIVE_RADIUS_M)),
        "RL": Vector((-rear_axle_m, TARGET_HALF_TRACK_M, EFFECTIVE_RADIUS_M)),
        "RR": Vector((-rear_axle_m, -TARGET_HALF_TRACK_M, EFFECTIVE_RADIUS_M)),
    }
    target_tire_width = {
        "FL": FRONT_TIRE_WIDTH_M, "FR": FRONT_TIRE_WIDTH_M,
        "RL": REAR_TIRE_WIDTH_M, "RR": REAR_TIRE_WIDTH_M,
    }
    wheel_scale_xz, wheel_scale_y = {}, {}
    for tag in ("FL", "FR", "RL", "RR"):
        cur_hub = measured[tag]["hub"] + shift
        scale_x = EFFECTIVE_RADIUS_M / measured[tag]["tire_radius_x"]
        scale_z = EFFECTIVE_RADIUS_M / measured[tag]["tire_radius_z"]
        scale_y = target_tire_width[tag] / measured[tag]["tire_width"]
        scale_xz = 0.5 * (scale_x + scale_z)
        wheel_scale_xz[tag] = scale_xz
        wheel_scale_y[tag] = scale_y
        wheel_xform = (
            Matrix.Translation(target_hub[tag])
            @ Matrix.Diagonal((scale_x, scale_y, scale_z, 1.0))
            @ Matrix.Translation(-cur_hub)
        )
        disc_off_y = measured[tag]["disc_center"].y - measured[tag]["hub"].y
        caliper_y_comp = disc_off_y * (scale_y - scale_xz)
        brake_xform = (
            Matrix.Translation(target_hub[tag] + Vector((0.0, caliper_y_comp, 0.0)))
            @ Matrix.Diagonal((scale_xz, scale_xz, scale_xz, 1.0))
            @ Matrix.Translation(-cur_hub)
        )
        for d in info.values():
            if d["corner"] != tag:
                continue
            if d["role"] == "wheel":
                transform_mesh_with_normals(d["object"].data, wheel_xform)
            elif d["role"] == "brake":
                transform_mesh_with_normals(d["object"].data, brake_xform)
    bpy.context.view_layer.update()

    # 7. Recess hidden inner wheel-well liners for >= 40 mm full-lock clearance
    body_objs = [d["object"] for d in info.values() if d["parent"].startswith("Body-Body")]
    liner_objs = [d["object"] for d in info.values() if d["parent"].startswith(("Chassis-Underbody", "Chassis-Black", "Chassis-PaintBlack", "Chassis-PlasticBlack"))]
    clearances_before = measure_clearances(body_objs, liner_objs, target_hub, target_tire_width)
    recessed_verts = recess_inner_wheel_well_liners(liner_objs, target_hub, target_tire_width, min_margin_m=0.044)
    clearances_after = measure_clearances(body_objs, liner_objs, target_hub, target_tire_width)
    print(f"Recessed {recessed_verts} inner wheel-well liner vertices")
    print("CLEARANCES_AFTER:", json.dumps(clearances_after))

    # 8. Strip unused UV1..UV3 -> UV0 only
    for d in info.values():
        me = d["object"].data
        layers = list(me.uv_layers)
        while len(layers) > 1:
            me.uv_layers.remove(layers.pop())
        if not me.uv_layers:
            me.uv_layers.new(name="UV0")
        me.uv_layers[0].name = "UV0"

    # 9. Organize editable collections
    coll_names = [
        "01 Shell",
        "02 Wheel FL", "02 Wheel FR", "02 Wheel RL", "02 Wheel RR",
        "03 Brake FL", "03 Brake FR", "03 Brake RL", "03 Brake RR",
    ]
    colls = {}
    for name in coll_names:
        c = bpy.data.collections.new(name)
        scene.collection.children.link(c)
        colls[name] = c
    for d in info.values():
        obj = d["object"]
        for c in list(obj.users_collection):
            c.objects.unlink(obj)
        if d["role"] == "shell":
            target = colls["01 Shell"]
        else:
            prefix = "02 Wheel " if d["role"] == "wheel" else "03 Brake "
            target = colls[prefix + CORNER_TITLE[d["corner"]]]
        target.objects.link(obj)
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0

    # 10. Export the 9 Unreal StaticMesh FBX assets
    def build_and_export(asset_name, objects, pivot):
        objects = sorted(objects, key=lambda d: d["object"].name)
        mats_present = []
        for d in objects:
            if d["slot"] not in mats_present:
                mats_present.append(d["slot"])
        mats_present.sort(key=lambda m: MAT_ORDER.index(m))

        verts, faces, face_mats, loop_normals = [], [], [], []
        uv_data = array("f")
        for d in objects:
            obj = d["object"]
            mat_idx = mats_present.index(d["slot"])
            src_mesh = obj.data
            src_mesh.calc_loop_triangles()
            v_base = len(verts)
            for v in src_mesh.vertices:
                p = v.co - pivot
                verts.append((p.x, p.y, p.z))
            corner_normals = src_mesh.corner_normals
            uv_layer = src_mesh.uv_layers[0]
            for tri in src_mesh.loop_triangles:
                a, b, c = tri.vertices
                faces.append((v_base + a, v_base + b, v_base + c))
                face_mats.append(mat_idx)
                for li in tri.loops:
                    loop_normals.append(tuple(corner_normals[li].vector))
                    uv = uv_layer.data[li].uv
                    uv_data.extend((uv.x, uv.y))

        me = bpy.data.meshes.new(asset_name)
        me.from_pydata(verts, [], faces)
        for m in mats_present:
            mat = bpy.data.materials.get(m) or bpy.data.materials.new(m)
            me.materials.append(mat)
        me.polygons.foreach_set("material_index", face_mats)
        me.polygons.foreach_set("use_smooth", [True] * len(faces))
        me.update()
        ul = me.uv_layers.new(name="UV0")
        ul.data.foreach_set("uv", uv_data)
        me.normals_split_custom_set(loop_normals)
        me.update()

        ob = bpy.data.objects.new(asset_name, me)
        scene.collection.objects.link(ob)
        bpy.ops.object.select_all(action="DESELECT")
        ob.select_set(True)
        bpy.context.view_layer.objects.active = ob
        fbx_path = mesh_dir / f"{asset_name}.fbx"
        bpy.ops.export_scene.fbx(
            filepath=str(fbx_path),
            use_selection=True,
            global_scale=1.0,
            apply_scale_options="FBX_SCALE_ALL",
            axis_forward="X",
            axis_up="Z",
            use_mesh_modifiers=False,
            mesh_smooth_type="FACE",
            bake_space_transform=False,
            object_types={"MESH"},
        )
        lo, hi = mesh_bbox(ob)
        ctr = (lo + hi) * 0.5
        sz = hi - lo
        stats = {
            "object": asset_name,
            "fbx": fbx_path.name,
            "verts": len(verts),
            "tris": len(faces),
            "materials": mats_present,
            "uv_layers": 1,
            "fbx_bytes": fbx_path.stat().st_size,
            "local_min_m": [round(x, 5) for x in lo],
            "local_max_m": [round(x, 5) for x in hi],
            "local_center_m": [round(x, 5) for x in ctr],
            "local_size_m": [round(x, 5) for x in sz],
        }
        print(
            f"Exported {asset_name}: {len(faces)} tris, {len(verts)} verts, slots={mats_present}, "
            f"sz=({sz.x:.3f},{sz.y:.3f},{sz.z:.3f})m, ctr=({ctr.x:+.4f},{ctr.y:+.4f},{ctr.z:+.4f})m"
        )
        bpy.data.objects.remove(ob, do_unlink=True)
        bpy.data.meshes.remove(me, do_unlink=True)
        return stats

    shell_pivot = Vector((0.0, 0.0, CHASSIS_ORIGIN_HEIGHT_M))
    assets = []
    shell_objs = [d for d in info.values() if d["role"] == "shell"]
    assets.append(build_and_export("SM_MercedesAmgGT3Evo_Shell", shell_objs, shell_pivot))
    for tag in ("FL", "FR", "RL", "RR"):
        wheel_objs = [d for d in info.values() if d["role"] == "wheel" and d["corner"] == tag]
        assets.append(build_and_export(f"SM_MercedesAmgGT3Evo_Wheel{tag}", wheel_objs, target_hub[tag]))
    for tag in ("FL", "FR", "RL", "RR"):
        brake_objs = [d for d in info.values() if d["role"] == "brake" and d["corner"] == tag]
        assets.append(build_and_export(f"SM_MercedesAmgGT3Evo_Brake{tag}", brake_objs, target_hub[tag]))

    blend_path = out_dir / "MercedesAmgGT3Evo.blend"
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(blend_path), check_existing=False, compress=False)

    def world_bounds(objects):
        lo = [math.inf] * 3
        hi = [-math.inf] * 3
        for o in objects:
            for v in o.data.vertices:
                for i in range(3):
                    lo[i] = min(lo[i], v.co[i])
                    hi[i] = max(hi[i], v.co[i])
        return [round(x, 5) for x in lo], [round(x, 5) for x in hi]

    shell_lo, shell_hi = world_bounds([d["object"] for d in shell_objs])
    body_lo, body_hi = world_bounds(body_objs)

    final_splitter_z = min(
        v.co.z
        for d in shell_objs
        for v in d["object"].data.vertices
        if v.co.x > front_axle_m + 0.35
    )

    manifest = {
        "vehicle_id": "MercedesAmgGT3Evo",
        "display_name": "Mercedes-AMG GT3 Evo",
        "livery": "Red Bull #3 (DTM)",
        "uid": "83c34fe5c0d64d838bc3c5e0f2d7f56a",
        "normalization": {
            "uniform_scale": round(uni_scale, 6),
            "measured_wheelbase_m": round(wheelbase, 5),
            "static_front_share": STATIC_FRONT_SHARE,
            "splitter_clearance_mm": round(final_splitter_z * 1000.0, 2),
            "recessed_liner_verts": recessed_verts,
        },
        "layout": {
            "front_cm": round(front_axle_m * 100.0, 3),
            "rear_cm": round(rear_axle_m * 100.0, 3),
            "wheelbase_cm": round(wheelbase * 100.0, 3),
            "half_track_cm": round(TARGET_HALF_TRACK_M * 100.0, 2),
            "radius_cm": round(EFFECTIVE_RADIUS_M * 100.0, 2),
            "front_tire_width_cm": round(FRONT_TIRE_WIDTH_M * 100.0, 2),
            "rear_tire_width_cm": round(REAR_TIRE_WIDTH_M * 100.0, 2),
            "chassis_origin_height_cm": CHASSIS_ORIGIN_HEIGHT_M * 100.0,
        },
        "shell_bounds_m": {"min": shell_lo, "max": shell_hi},
        "body_bounds_m": {"min": body_lo, "max": body_hi},
        "clearances": clearances_after,
        "assets": assets,
        "total_tris": sum(a["tris"] for a in assets),
    }
    (out_dir / "mercedesamggt3evo_manifest.json").write_text(
        json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
    )
    print(f"DONE MercedesAmgGT3Evo: total_tris={manifest['total_tris']}, splitter={manifest['normalization']['splitter_clearance_mm']} mm")


if __name__ == "__main__":
    main()
