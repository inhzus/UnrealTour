"""Normalize, un-subdivide, fine-model, and export the BMW M4 GT3 (#46 Team WRT Rossi) for UnrealTour.

Source package (Sketchfab, CC BY 4.0):
  "BMW M4 GT3" by toddeppe
  https://sketchfab.com/3d-models/bmw-m4-gt3-cbf6fd3ea47f41b3aad3f385ee0ee853
  Downloaded with Tools/Sketchfab/sketchfab.ps1 into Saved/BmwM4GT3/source/.

Run headless with Blender 5.3:
  blender -b --factory-startup --disable-autoexec --python-exit-code 1 \
      -P Tools/Vehicle/PrepareBmwM4GT3.py -- Saved/BmwM4GT3/source/scene.gltf \
      [--out Saved/BmwM4GT3]

Un-subdivides cleanly from 2.56M studio subdiv-2 tris to ~460-500k crisp hero LOD0 tris,
preserves UV0 cleanly, maps FLOOR -> CHASSIS, isolates all rear lights & covers into BRAKELIGHT,
and adds a flush center FIA vertical LED rain light pod above the rear diffuser.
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
MAT_ORDER = ["BODY", "CHASSIS", "GLASS", "BRAKELIGHT", "INTERIOR", "INSIDE", "TIRE", "WHEEL"]
CORNER_TITLE = {"LF": "FL", "RF": "FR", "LR": "RL", "RR": "RR"}

# Official BMW M4 GT3 & UnrealTour vehicle geometry constants (metres).
TARGET_WHEELBASE_M = 2.917           # FIA BMW M4 GT3 long wheelbase (2,917 mm)
STATIC_FRONT_SHARE = 0.50            # 50/50 front-engine 3.0L TT I6 static weight split
EFFECTIVE_RADIUS_M = 0.340           # shared GT3 rolling radius (680 mm diameter)
FRONT_TIRE_WIDTH_M = 0.315           # 315 mm FIA GT3 front slick
REAR_TIRE_WIDTH_M = 0.335            # 335 mm staggered FIA GT3 rear slick
TARGET_HALF_TRACK_M = 0.815          # 1,630 mm symmetric centerline track (tucked cleanly in BMW M4 arches)
CHASSIS_ORIGIN_HEIGHT_M = 0.50       # actor CG origin 50.0 cm above ground plane
TARGET_SPLITTER_CLEARANCE_M = 0.088  # FIA GT3 endurance front splitter clearance (>=35mm full-lock arch clearance)
STATIC_FRONT_CAMBER_DEG = -2.4       # FIA GT3 front camber
STATIC_REAR_CAMBER_DEG = -2.2        # FIA GT3 rear camber
FULL_LOCK_STEER_DEG = 25.0

BRAKELIGHT_PARENTS = (
    "Glass-TailLight_",
    "Glass-TailLightCenter_",
    "Glass-TailLightRightCover_",
    "Glass-TailLightCenterCover_",
    "Glass-ReverseLight_",
)


def parse_args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("source", help="scene.gltf (or its package directory)")
    ap.add_argument("--out", default=str(ROOT / "Saved" / "BmwM4GT3"))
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
    for tag in ("LF", "RF", "LR", "RR"):
        if f"_{tag}_" in p0 or f"Wheel{tag}_" in full or f"Wheel_{tag}_" in full:
            corner = tag
            break
    if corner is not None and "Caliper" in p0:
        return "brake", corner
    if corner is not None and (p0.startswith("Tire_") or p0.startswith("Wheel_")):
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


def merge_split_chunks(info_dict):
    """UV-aware weld of Sketchfab 64k-vertex glTF chunks sharing (parent, role, corner, slot).

    Welds coincident seam vertices ONLY when both XYZ (to 0.01 mm) AND UV0 (to 1e-4) match,
    so 64k glTF chunk boundaries become 100% watertight without EVER collapsing across UV seams.
    """
    groups = {}
    for k, d in list(info_dict.items()):
        gkey = (d["parent"], d["role"], d["corner"], d["slot"])
        groups.setdefault(gkey, []).append((k, d))

    merged_count = 0
    for gkey, items in groups.items():
        if len(items) <= 1:
            continue
        parent, role, corner, slot = gkey
        verts, faces = [], []
        vmap = {}
        uv_data = array("f")
        first_mat = None
        for _, d in items:
            obj = d["object"]
            me = obj.data
            if first_mat is None and me.materials:
                first_mat = me.materials[0]
            me.calc_loop_triangles()
            uv_layer = me.uv_layers[0] if me.uv_layers else None
            for tri in me.loop_triangles:
                f = []
                for vi, li in zip(tri.vertices, tri.loops):
                    co = me.vertices[vi].co
                    if uv_layer is not None:
                        uv = uv_layer.data[li].uv
                        key = (round(co.x, 5), round(co.y, 5), round(co.z, 5), round(uv.x, 4), round(uv.y, 4))
                        uv_data.extend((uv.x, uv.y))
                    else:
                        key = (round(co.x, 5), round(co.y, 5), round(co.z, 5))
                    idx = vmap.get(key)
                    if idx is None:
                        idx = len(verts)
                        vmap[key] = idx
                        verts.append((co.x, co.y, co.z))
                    f.append(idx)
                if f[0] != f[1] and f[1] != f[2] and f[2] != f[0]:
                    faces.append(tuple(f))
                elif uv_layer is not None:
                    del uv_data[-6:]

        new_name = f"{parent}_Welded"
        me = bpy.data.meshes.new(new_name)
        me.from_pydata(verts, [], faces)
        if first_mat is not None:
            me.materials.append(first_mat)
        me.polygons.foreach_set("use_smooth", [True] * len(faces))
        me.update()
        if uv_data:
            ul = me.uv_layers.new(name="UV0")
            ul.data.foreach_set("uv", uv_data)
        me.update()

        ob = bpy.data.objects.new(new_name, me)
        bpy.context.scene.collection.objects.link(ob)
        ob["tour_part"] = parent
        first_d = items[0][1]
        for k, d in items:
            old_ob = d["object"]
            old_me = old_ob.data
            bpy.data.objects.remove(old_ob, do_unlink=True)
            if old_me.users == 0:
                bpy.data.meshes.remove(old_me)
            info_dict.pop(k, None)
        info_dict[ob.name] = {
            "parent": parent,
            "role": role,
            "corner": corner,
            "material": first_d["material"],
            "slot": slot,
            "object": ob,
        }
        merged_count += 1
        print(f"UV-welded {len(items)} glTF chunks for {parent} -> {len(me.polygons)} tris ({len(verts)} verts)")
    return merged_count


def unsubdivide_and_reduce(obj, unsub_iters=2, collapse_ratio=None, weld_doubles=False):
    """Cleanly un-subdivide studio subdiv-2 geometry while preserving UV0 seams and smooth shading."""
    me = obj.data
    layers = list(me.uv_layers)
    while len(layers) > 1:
        me.uv_layers.remove(layers.pop())
    if len(me.polygons) < 120:
        return

    # 1. Clear stale glTF custom split normals BEFORE topology ops so Blender computes clean smooth normals
    if "custom_normal" in me.attributes:
        me.attributes.remove(me.attributes["custom_normal"])

    # 2. Reconstruct quads from triangulated subdiv-2 mesh strictly preserving UV seams (NEVER blind remove_doubles!)
    bm = bmesh.new()
    bm.from_mesh(me)
    bmesh.ops.join_triangles(
        bm, faces=bm.faces,
        cmp_seam=True, cmp_sharp=False, cmp_uvs=True, cmp_vcols=False, cmp_materials=True,
        angle_face_threshold=math.radians(40), angle_shape_threshold=math.radians(40),
    )
    bm.to_mesh(me)
    bm.free()
    me.update()

    # 3. Apply Blender UNSUBDIV modifier (exact inverse of Catmull-Clark level 1/2)
    if unsub_iters > 0:
        m_unsub = obj.modifiers.new("Unsub", "DECIMATE")
        m_unsub.decimate_type = "UNSUBDIV"
        m_unsub.iterations = unsub_iters

    # 4. Optional UV-preserving collapse for ultra-dense secondary parts (wheels/interior/calipers)
    if collapse_ratio is not None and collapse_ratio < 0.99:
        m_col = obj.modifiers.new("Collapse", "DECIMATE")
        m_col.decimate_type = "COLLAPSE"
        m_col.ratio = collapse_ratio
        m_col.delimit = {"UV"}

    deps = bpy.context.evaluated_depsgraph_get()
    ev = obj.evaluated_get(deps)
    new_me = bpy.data.meshes.new_from_object(ev)
    new_me.name = me.name + "_Opt"
    if "custom_normal" in new_me.attributes:
        new_me.attributes.remove(new_me.attributes["custom_normal"])
    # Ensure consistent outward winding and zero degenerate micro-faces after decimation
    bm2 = bmesh.new()
    bm2.from_mesh(new_me)
    bmesh.ops.dissolve_degenerate(bm2, dist=1e-6, edges=bm2.edges)
    bmesh.ops.recalc_face_normals(bm2, faces=bm2.faces)
    bm2.to_mesh(new_me)
    bm2.free()
    new_me.polygons.foreach_set("use_smooth", [True] * len(new_me.polygons))
    new_me.update()
    for mod in list(obj.modifiers):
        obj.modifiers.remove(mod)
    obj.data = new_me
    bpy.data.meshes.remove(me)


def create_fia_rain_light_pod(rear_x_m, z_center_m, glass_mat):
    """Create a flush FIA center vertical LED rain light pod centered above the rear diffuser."""
    half_w = 0.026   # 52 mm wide FIA rain light lens
    half_h = 0.032   # 64 mm tall FIA rain light lens
    depth = 0.014
    x0 = rear_x_m - depth
    x1 = rear_x_m + 0.008
    z0 = z_center_m - half_h
    z1 = z_center_m + half_h

    verts = [
        (x0, -half_w, z0), (x0,  half_w, z0), (x0,  half_w, z1), (x0, -half_w, z1),
        (x1, -half_w, z0), (x1,  half_w, z0), (x1,  half_w, z1), (x1, -half_w, z1),
    ]
    faces = [
        (0, 3, 2, 1),
        (4, 5, 6, 7),
        (0, 1, 5, 4),
        (3, 7, 6, 2),
        (0, 4, 7, 3),
        (1, 2, 6, 5),
    ]
    me = bpy.data.meshes.new("FIA_RainLight_Pod")
    me.from_pydata(verts, [], faces)
    if glass_mat is not None:
        me.materials.append(glass_mat)
    me.update()
    ul = me.uv_layers.new(name="UV0")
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
    dx, dy, dz = vx - hx, vy - hy, vz - hz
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
        ("LF", target_hub["LF"], target_width["LF"] * 0.5, STATIC_FRONT_CAMBER_DEG, (-FULL_LOCK_STEER_DEG, 0.0, FULL_LOCK_STEER_DEG)),
        ("RF", target_hub["RF"], target_width["RF"] * 0.5, STATIC_FRONT_CAMBER_DEG, (-FULL_LOCK_STEER_DEG, 0.0, FULL_LOCK_STEER_DEG)),
        ("LR", target_hub["LR"], target_width["LR"] * 0.5, STATIC_REAR_CAMBER_DEG, (0.0,)),
        ("RR", target_hub["RR"], target_width["RR"] * 0.5, STATIC_REAR_CAMBER_DEG, (0.0,)),
    ]
    for obj in objs:
        me = obj.data
        changed = False
        for v in me.vertices:
            vx, vy, vz = v.co.x, v.co.y, v.co.z
            if vz < 0.14 or vz > 0.80 or abs(vy) > 0.955:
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
    for tag in ("LF", "RF", "LR", "RR"):
        hub = target_hub[tag]
        hw = target_width[tag] * 0.5
        is_front = tag in ("LF", "RF")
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
                    if v.co.z < 0.14 or v.co.z > 0.94:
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
                    if v.co.z < 0.14 or v.co.z > 0.94:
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

    # BMW M4 GT3 glTF is ALREADY +X forward, +Y left, +Z up!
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
        mw = obj.matrix_world.copy()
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
        slot = "CHASSIS" if mat_upper == "FLOOR" else mat_upper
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

    # Split Glass-Black_n3d_40 at X=-1.5 so rear taillight bezel stays in BRAKELIGHT
    gb_key = next((k for k, d in info.items() if d["parent"].startswith("Glass-Black_")), None)
    if gb_key is not None:
        item = info.pop(gb_key)
        f_ob, r_ob = split_mesh_by_predicate(
            item["object"], lambda c: c.x > -1.5,
            "Glass_Black_Front", "Glass_Black_Rear",
        )
        f_ob["tour_part"] = "Glass-Black-Front"
        r_ob["tour_part"] = "Glass-Black-Rear"
        info[f_ob.name] = {
            "parent": "Glass-Black-Front", "role": "shell", "corner": None,
            "material": "GLASS", "slot": "GLASS", "object": f_ob,
        }
        info[r_ob.name] = {
            "parent": "Glass-Black-Rear", "role": "shell", "corner": None,
            "material": "GLASS", "slot": "BRAKELIGHT", "object": r_ob,
        }

    # 2. Weld 64k glTF vertex-buffer chunks FIRST so UNSUBDIV never splits seams across panels!
    merge_split_chunks(info)
    bpy.context.view_layer.update()

    # Clean Un-Subdivide from 2.56M -> ~440-490k crisp hero LOD0 tris!
    # Exterior Body-Body uses pure UNSUBDIV(2) with ZERO destructive COLLAPSE so trunk/fender
    # surfaces remain 100% smooth with zero triangulated artifacts.
    for d in info.values():
        ob = d["object"]
        slot = d["slot"]
        parent = d["parent"]
        ntris = len(ob.data.polygons)
        if slot == "BODY":
            if parent.startswith("Body-Body"):
                unsubdivide_and_reduce(ob, unsub_iters=2, collapse_ratio=None, weld_doubles=True)
            elif ntris > 12000:
                unsubdivide_and_reduce(ob, unsub_iters=2, collapse_ratio=0.45, weld_doubles=True)
            else:
                unsubdivide_and_reduce(ob, unsub_iters=2, collapse_ratio=None, weld_doubles=True)
        elif slot == "CHASSIS":
            unsubdivide_and_reduce(ob, unsub_iters=2, collapse_ratio=0.45 if ntris > 8000 else None, weld_doubles=True)
        elif slot in ("GLASS", "BRAKELIGHT"):
            # Keep curved glazing (especially rear quarter windows) cleanly quad-unsubdivided
            # with zero destructive COLLAPSE so side profiles stay razor-smooth across LODs.
            unsubdivide_and_reduce(ob, unsub_iters=2, collapse_ratio=None, weld_doubles=True)
        elif slot == "INTERIOR":
            unsubdivide_and_reduce(ob, unsub_iters=4, collapse_ratio=0.40 if ntris > 8000 else None, weld_doubles=True)
        elif slot == "INSIDE":
            unsubdivide_and_reduce(ob, unsub_iters=4, collapse_ratio=0.35 if ntris > 5000 else None, weld_doubles=True)
        elif slot == "TIRE":
            # 7,168 -> ~1,934 clean quad-unsubdivided smooth tire tris!
            unsubdivide_and_reduce(ob, unsub_iters=2, collapse_ratio=None, weld_doubles=True)
        elif slot == "WHEEL":
            if d["role"] == "brake":
                # 27,936 -> ~2,500 crisp caliper tris
                unsubdivide_and_reduce(ob, unsub_iters=4, collapse_ratio=0.35, weld_doubles=True)
            elif "Wheel_n3d" in parent:
                # 134k rim -> ~10.5k crisp spokes
                unsubdivide_and_reduce(ob, unsub_iters=4, collapse_ratio=0.22, weld_doubles=True)
            elif ntris > 5000:
                unsubdivide_and_reduce(ob, unsub_iters=4, collapse_ratio=0.30, weld_doubles=True)
            else:
                unsubdivide_and_reduce(ob, unsub_iters=2, collapse_ratio=None, weld_doubles=True)
    bpy.context.view_layer.update()

    # 3. Measure raw axles, scale uniformly to exact FIA 2.917 m wheelbase, set 50/50 CG + 58 mm splitter
    def corner_rim_bbox(tag):
        rims = [d["object"] for d in info.values() if d["role"] == "wheel" and d["corner"] == tag and "Wheel_n3d" in d["parent"]]
        lo = [math.inf] * 3
        hi = [-math.inf] * 3
        for r in rims:
            rlo, rhi = mesh_bbox(r)
            for i in range(3):
                lo[i] = min(lo[i], rlo[i])
                hi[i] = max(hi[i], rhi[i])
        return Vector(lo), Vector(hi)

    raw_hubs = {t: (corner_rim_bbox(t)[0] + corner_rim_bbox(t)[1]) * 0.5 for t in ("LF", "RF", "LR", "RR")}
    raw_front_x = 0.5 * (raw_hubs["LF"].x + raw_hubs["RF"].x)
    raw_rear_x = 0.5 * (raw_hubs["LR"].x + raw_hubs["RR"].x)
    uni_scale = TARGET_WHEELBASE_M / (raw_front_x - raw_rear_x)
    scale_mat = Matrix.Diagonal((uni_scale, uni_scale, uni_scale, 1.0))
    for d in info.values():
        transform_mesh_with_normals(d["object"].data, scale_mat)
    bpy.context.view_layer.update()

    measured = {}
    for tag in ("LF", "RF", "LR", "RR"):
        rlo, rhi = corner_rim_bbox(tag)
        tire = next(d["object"] for d in info.values() if d["parent"].startswith(f"Tire_{tag}_"))
        disc = next(d["object"] for d in info.values() if d["parent"].startswith(f"Wheel_{tag}_BrakeDisc_"))
        tlo, thi = mesh_bbox(tire)
        dlo, dhi = mesh_bbox(disc)
        tc = (tlo + thi) * 0.5
        measured[tag] = {
            "hub": Vector((tc.x, tc.y, tc.z)),
            "disc_center": (dlo + dhi) * 0.5,
            "tire_radius_x": (thi.x - tlo.x) * 0.5,
            "tire_radius_z": (thi.z - tlo.z) * 0.5,
            "tire_width": thi.y - tlo.y,
            "tire_min_z": tlo.z,
        }

    front_x = 0.5 * (measured["LF"]["hub"].x + measured["RF"]["hub"].x)
    rear_x = 0.5 * (measured["LR"]["hub"].x + measured["RR"]["hub"].x)
    wheelbase = front_x - rear_x
    y_mid = 0.25 * sum(measured[t]["hub"].y for t in ("LF", "RF", "LR", "RR"))

    splitter_raw_z = min(
        v.co.z
        for d in info.values() if d["role"] == "shell"
        for v in d["object"].data.vertices
        if v.co.x > front_x + 0.35
    )
    shell_z_shift = TARGET_SPLITTER_CLEARANCE_M - splitter_raw_z

    front_axle_m = (1.0 - STATIC_FRONT_SHARE) * wheelbase  # +1.4585 m
    rear_axle_m = STATIC_FRONT_SHARE * wheelbase           # -1.4585 m
    x_origin = front_x - front_axle_m

    shift = Vector((-x_origin, -y_mid, shell_z_shift))
    shift_mat = Matrix.Translation(shift)
    for d in info.values():
        d["object"].data.transform(shift_mat)
        d["object"].data.update()
    bpy.context.view_layer.update()

    # Add flush FIA center vertical LED rain light pod centered above rear diffuser
    rear_center_xs = [
        v.co.x
        for d in info.values() if d["role"] == "shell"
        for v in d["object"].data.vertices
        if abs(v.co.y) < 0.08 and 0.36 <= v.co.z <= 0.52 and v.co.x < -1.8
    ]
    rain_x = min(rear_center_xs) if rear_center_xs else -2.54
    rain_pod = create_fia_rain_light_pod(rain_x, 0.422, glass_src_mat)
    info[rain_pod.name] = {
        "parent": "Glass-FIA-RainLight", "role": "shell", "corner": None,
        "material": "GLASS", "slot": "BRAKELIGHT", "object": rain_pod,
    }
    print(f"Added flush FIA center rain light pod at X={rain_x:.3f}m, Z=0.422m")

    # 4. Enforce L/R brake caliper symmetry (LF->RF, LR->RR)
    for dst_tag, src_tag in (("RF", "LF"), ("RR", "LR")):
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

    # 5. Normalize wheels & calipers to exact FIA GT3 radius/widths/track
    target_hub = {
        "LF": Vector((front_axle_m, TARGET_HALF_TRACK_M, EFFECTIVE_RADIUS_M)),
        "RF": Vector((front_axle_m, -TARGET_HALF_TRACK_M, EFFECTIVE_RADIUS_M)),
        "LR": Vector((-rear_axle_m, TARGET_HALF_TRACK_M, EFFECTIVE_RADIUS_M)),
        "RR": Vector((-rear_axle_m, -TARGET_HALF_TRACK_M, EFFECTIVE_RADIUS_M)),
    }
    target_tire_width = {
        "LF": FRONT_TIRE_WIDTH_M, "RF": FRONT_TIRE_WIDTH_M,
        "LR": REAR_TIRE_WIDTH_M, "RR": REAR_TIRE_WIDTH_M,
    }
    for tag in ("LF", "RF", "LR", "RR"):
        cur_hub = measured[tag]["hub"] + shift
        scale_x = EFFECTIVE_RADIUS_M / measured[tag]["tire_radius_x"]
        scale_z = EFFECTIVE_RADIUS_M / measured[tag]["tire_radius_z"]
        scale_y = target_tire_width[tag] / measured[tag]["tire_width"]
        scale_xz = 0.5 * (scale_x + scale_z)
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

    # 6. Recess hidden inner wheel-well liners for >= 40 mm full-lock clearance
    #    and recess INTERIOR vertices behind both rear quarter windows inward by 2.5 cm
    #    so LOD decimation never pokes dark INTERIOR triangles through rear quarter glazing.
    body_objs = [d["object"] for d in info.values() if d["parent"].startswith("Body-Body")]
    liner_objs = [d["object"] for d in info.values() if d["parent"].startswith("Floor-Floor")]
    recessed_verts = recess_inner_wheel_well_liners(liner_objs, target_hub, target_tire_width, min_margin_m=0.044)
    qtr_recessed = 0
    for d in info.values():
        if d["slot"] != "INTERIOR":
            continue
        me_int = d["object"].data
        changed = False
        for v in me_int.vertices:
            if -1.45 < v.co.x < -0.58 and 0.92 < v.co.z < 1.25 and abs(v.co.y) > 0.58:
                v.co.y -= math.copysign(0.025, v.co.y)
                changed = True
                qtr_recessed += 1
        if changed:
            me_int.update()
    print(f"Recessed {qtr_recessed} INTERIOR vertices behind rear quarter windows by 2.5 cm")
    clearances_after = measure_clearances(body_objs, liner_objs, target_hub, target_tire_width)
    print(f"Recessed {recessed_verts} inner wheel-well liner vertices")
    print("CLEARANCES_AFTER:", json.dumps(clearances_after))

    # 7. Strip unused UV1..UVN -> UV0 only
    for d in info.values():
        me = d["object"].data
        layers = list(me.uv_layers)
        while len(layers) > 1:
            me.uv_layers.remove(layers.pop())
        if not me.uv_layers:
            me.uv_layers.new(name="UV0")
        me.uv_layers[0].name = "UV0"

    # 8. Organize collections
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

    # 9. Export 9 Unreal StaticMesh FBX assets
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
            is_shell_glass = (asset_name == "SM_BmwM4GT3_Shell" and d["slot"] == "GLASS")
            is_shell_body = (asset_name == "SM_BmwM4GT3_Shell" and d["slot"] == "BODY")
            flipped_mirror_tris = 0
            for tri in src_mesh.loop_triangles:
                a, b, c = tri.vertices
                ctr_tri = (src_mesh.vertices[a].co + src_mesh.vertices[b].co + src_mesh.vertices[c].co) / 3.0 - pivot
                if is_shell_glass:
                    # Strip inward-facing back-wall faces on side & rear-quarter windows so
                    # single-sided translucent M_BmwM4GT3_Glass never overdraws across the cabin.
                    if -1.45 <= ctr_tri.x <= 0.70 and abs(ctr_tri.y) > 0.58 and ctr_tri.z > 0.36:
                        if tri.normal.y * ctr_tri.y < -0.25 * abs(ctr_tri.y):
                            continue
                flip_mirror = False
                if is_shell_body and 0.30 <= ctr_tri.x <= 0.44 and abs(ctr_tri.y) >= 0.85 and 0.41 <= ctr_tri.z <= 0.565 and tri.normal.x > 0.5:
                    avg_u = sum(uv_layer.data[li].uv.x for li in tri.loops) / 3.0
                    avg_v = sum(uv_layer.data[li].uv.y for li in tri.loops) / 3.0
                    if avg_u >= 0.87 and avg_v <= 0.07:
                        flip_mirror = True
                        flipped_mirror_tris += 1
                if flip_mirror:
                    # Flip inverted +X side-mirror glass faces so normals genuinely face -X (rearward).
                    faces.append((v_base + a, v_base + c, v_base + b))
                    face_mats.append(mat_idx)
                    for li in (tri.loops[0], tri.loops[2], tri.loops[1]):
                        n = corner_normals[li].vector
                        loop_normals.append((-n.x, -n.y, -n.z))
                        uv = uv_layer.data[li].uv
                        uv_data.extend((uv.x, uv.y))
                else:
                    faces.append((v_base + a, v_base + b, v_base + c))
                    face_mats.append(mat_idx)
                    for li in tri.loops:
                        loop_normals.append(tuple(corner_normals[li].vector))
                        uv = uv_layer.data[li].uv
                        uv_data.extend((uv.x, uv.y))
            if flipped_mirror_tris:
                print(f"Flipped {flipped_mirror_tris} inverted +X BMW mirror-glass tris to face -X in {obj.name}")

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
    assets.append(build_and_export("SM_BmwM4GT3_Shell", shell_objs, shell_pivot))
    for tag in ("LF", "RF", "LR", "RR"):
        title = CORNER_TITLE[tag]
        wheel_objs = [d for d in info.values() if d["role"] == "wheel" and d["corner"] == tag]
        assets.append(build_and_export(f"SM_BmwM4GT3_Wheel{title}", wheel_objs, target_hub[tag]))
    for tag in ("LF", "RF", "LR", "RR"):
        title = CORNER_TITLE[tag]
        brake_objs = [d for d in info.values() if d["role"] == "brake" and d["corner"] == tag]
        assets.append(build_and_export(f"SM_BmwM4GT3_Brake{title}", brake_objs, target_hub[tag]))

    blend_path = out_dir / "BmwM4GT3.blend"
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
        "vehicle_id": "BmwM4GT3",
        "display_name": "BMW M4 GT3",
        "livery": "Team WRT #46 Valentino Rossi (WEC LMGT3)",
        "uid": "cbf6fd3ea47f41b3aad3f385ee0ee853",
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
    (out_dir / "bmwm4gt3_manifest.json").write_text(
        json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
    )
    print(f"DONE BmwM4GT3: total_tris={manifest['total_tris']}, splitter={manifest['normalization']['splitter_clearance_mm']} mm")


if __name__ == "__main__":
    main()
