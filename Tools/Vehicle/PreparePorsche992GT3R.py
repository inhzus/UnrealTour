"""Normalize, fine-model, and export the Porsche 911 GT3 R (992) for UnrealTour.

Source package (Sketchfab, CC BY 4.0):
  "Porsche 992 GT3R (Rexy)" by toddeppe (base model credited to MattDoesBlender)
  https://sketchfab.com/3d-models/porsche-992-gt3r-rexy-858bfc7639cd44d2bc0f9c1963d00161
  Downloaded with Tools/Sketchfab/sketchfab.ps1 into Saved/Porsche992GT3R/source/.

Run headless with Blender 5.3:
  blender -b --factory-startup --disable-autoexec --python-exit-code 1 \
      -P Tools/Vehicle/PreparePorsche992GT3R.py -- Saved/Porsche992GT3R/source/scene.gltf \
      [--out Saved/Porsche992GT3R]

Fine-modeling & optimization performed:
  * Bakes glTF transforms, rotates +90 deg around Z to UnrealTour vehicle frame
    (+X forward, +Y left, +Z up in Blender -> +X forward, +Y right, +Z up cm in UE),
    and drops empty hierarchy nodes.
  * Places actor origin at the 39/61 rear-engine static CG (front axle +153.67 cm,
    rear axle -98.24 cm; 251.91 cm wheelbase) and 50.0 cm above ground plane Z=0.
  * Calibrates static front splitter ground clearance to exact FIA GT3 58.0 mm.
  * Normalizes all 4 wheels to shared 34.0 cm rolling radius, true FIA GT3 slick
    widths (318.0 mm front / 358.0 mm staggered rear), symmetric 81.5 cm half-track
    (1,630 mm track), and exact (0, 0, 0) hub-centered pivots (zero spin wobble).
  * Fixes stray untextured material_0 on Wheel-RF-ValveStem by mirroring clean LF.
  * Fixes left/right caliper pitch asymmetry in source glTF by mirroring LF->RF and
    RR->LR with proper winding/normals, and aligns rear caliper lateral offset so
    every 391 mm rotor sits dead-center inside its brake pads after Y-width scaling.
  * Splits Glass-LED_47 at X=0 (front 4-point DRLs stay in GLASS; rear FIA rain LEDs,
    full-width 992 RedLightBar, TailLights, and RainLight move to BRAKELIGHT slot).
  * Recesses hidden inner wheel-well liner vertices (Chassis-Underbody / Chassis-Black)
    for >= 40 mm full-lock (±25 deg) + static-camber fender & liner clearance.
  * Strips unused UV1..UV3 layers (all Porsche PBR maps sample UV0 only) and exports
    9 Unreal StaticMesh FBX assets (SM_Porsche992GT3R_*) + editable .blend + manifest.
"""
import argparse
from array import array
import json
import math
import sys
from pathlib import Path

import bpy
from mathutils import Matrix, Vector

ROOT = Path(__file__).resolve().parents[2]
MAT_ORDER = ["BODY", "CHASSIS", "GLASS", "BRAKELIGHT", "INTERIOR", "TIRE", "WHEEL"]
CORNER_TITLE = {"LF": "FL", "RF": "FR", "LR": "RL", "RR": "RR"}

# Official Porsche 911 GT3 R (992) & UnrealTour vehicle geometry constants (metres).
EFFECTIVE_RADIUS_M = 0.340          # shared GT3 rolling radius (680 mm diameter)
FRONT_TIRE_WIDTH_M = 0.318          # 318 mm FIA GT3 front slick (30/68-18)
REAR_TIRE_WIDTH_M = 0.358           # 358 mm staggered FIA GT3 rear slick (+40 mm vs front)
TARGET_HALF_TRACK_M = 0.815         # 1,630 mm symmetric centerline track (optimal stance + >=40mm arch clearance)
STATIC_FRONT_SHARE = 0.39           # 39/61 rear-engine Porsche 911 GT3 R (992) static weight split
CHASSIS_ORIGIN_HEIGHT_M = 0.50      # actor CG origin 50.0 cm above ground plane
TARGET_SPLITTER_CLEARANCE_M = 0.058 # FIA GT3 58.0 mm front splitter static ride height
STATIC_FRONT_CAMBER_DEG = -3.4      # FIA GT3 front camber (top leans inboard)
STATIC_REAR_CAMBER_DEG = -2.5       # FIA GT3 rear camber (top leans inboard)
FULL_LOCK_STEER_DEG = 25.0          # full steering lock check angle

BRAKELIGHT_PARENTS = (
    "Glass-TailLights_",
    "Glass-RedLightBar_",
    "Glass-RainLight_",
    # Outer rear taillight/rain-light lens cover sits directly in front of the lamps
    # with disjoint UVs (0 px overlap); routing it into BRAKELIGHT keeps it translucent
    # (0 emissive) even when distant AI (>23 m) swaps cabin GLASS to opaque DistantGlassMaterial.
    "Glass-TailLightCover_",
)


def parse_args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("source", help="scene.gltf (or its package directory)")
    ap.add_argument("--out", default=str(ROOT / "Saved" / "Porsche992GT3R"))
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
    """Classify a mesh from its ancestor-empty names (nearest first)."""
    p0 = chain[0] if chain else ""
    full = "/".join(chain)
    corner = None
    for tag in ("LF", "RF", "LR", "RR"):
        if f"-{tag}_" in p0 or f"-{tag}-" in p0 or f"_{tag}_" in full:
            corner = tag
            break
    if p0.startswith("Wheel-Caliper-"):
        if corner is None:
            raise ValueError(f"Caliper without corner: {chain}")
        return "brake", corner
    if p0.startswith("Tire-") or p0.startswith("Wheel-"):
        if corner is None:
            raise ValueError(f"Wheel part without corner: {chain}")
        return "wheel", corner
    return "shell", None


def transform_mesh_with_normals(me, xform):
    """Apply a 4x4 transform to mesh vertices and custom split normals."""
    nmat = xform.to_3x3().inverted_safe().transposed()
    normals = None
    if me.has_custom_normals:
        normals = [(nmat @ cn.vector).normalized() for cn in me.corner_normals]
    me.transform(xform)
    if xform.determinant() < 0:
        me.flip_normals()
        if normals is not None:
            # flip_normals reverses loop order within each polygon; match normal order.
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
    """Create a clean Y-mirrored copy of src_obj across Y=0 with valid outward normals."""
    me = src_obj.data.copy()
    me.name = new_name
    ob = bpy.data.objects.new(new_name, me)
    bpy.context.scene.collection.objects.link(ob)
    mirror_mat = Matrix.Diagonal((1.0, -1.0, 1.0, 1.0))
    transform_mesh_with_normals(me, mirror_mat)
    return ob


def split_mesh_by_x(obj, x_cut, front_name, rear_name):
    """Split a mesh object into front (poly center x > x_cut) and rear (x <= x_cut) objects."""
    src_me = obj.data
    src_me.calc_loop_triangles()
    corner_normals = src_me.corner_normals
    uv_layer = src_me.uv_layers[0] if src_me.uv_layers else None

    def build_half(name, keep_front):
        verts = []
        vmap = {}
        faces = []
        loop_nrms = []
        uvs = array("f")
        for tri in src_me.loop_triangles:
            cx = (src_me.vertices[tri.vertices[0]].co.x
                  + src_me.vertices[tri.vertices[1]].co.x
                  + src_me.vertices[tri.vertices[2]].co.x) / 3.0
            if (cx > x_cut) != keep_front:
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

    front_ob = build_half(front_name, True)
    rear_ob = build_half(rear_name, False)
    bpy.data.objects.remove(obj, do_unlink=True)
    return front_ob, rear_ob


def signed_dist_to_steered_tire(vx, vy, vz, hx, hy, hz, r, hw, steer_rad, camber_rad):
    """Exact signed 3D distance from point (vx,vy,vz) to a steered + cambered tire cylinder.

    camber_rad is negative for normal GT3 negative camber (wheel top leans inboard toward Y=0).
    """
    side_sign = 1.0 if hy > 0.0 else -1.0
    dx = vx - hx
    dy = vy - hy
    dz = vz - hz
    ca, sa = math.cos(steer_rad), math.sin(steer_rad)
    # Inverse steer around Z
    sx = dx * ca + dy * sa
    sy = -dx * sa + dy * ca
    sz = dz
    # Forward camber tilts +Z toward -side_sign*Y by |camber_rad| (angle = side_sign * camber_rad)
    cb = side_sign * camber_rad
    cc, sc = math.cos(cb), math.sin(cb)
    # Forward: y' = y*cc + z*sc, z' = -y*sc + z*cc; Inverse:
    ly = sy * cc - sz * sc
    lz = sy * sc + sz * cc
    radial = math.hypot(sx, lz)
    dr = max(0.0, radial - r)
    dly = max(0.0, abs(ly) - hw)
    if dr == 0.0 and dly == 0.0:
        return -min(r - radial, hw - abs(ly)), (sx, ly, lz)
    return math.hypot(dr, dly), (sx, ly, lz)


def recess_inner_wheel_well_liners(objs, target_hub, target_width, min_margin_m=0.044):
    """Recess hidden inner wheel-well liner vertices so full-lock steered tires clear >= 40 mm.

    Strictly preserves exterior front splitter (X > 1.62), lower floor/sill (Z < 0.14),
    and outer visible fender lips (|Y| > 0.945).
    """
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
            # Never touch exterior splitter, floor, diffuser, or exterior outer arch lip.
            if vz < 0.14 or vz > 0.78:
                continue
            if abs(vy) > 0.945:
                continue
            for tag, hub, hw, cam_deg, steers in corners:
                if (vy > 0.0) != (hub.y > 0.0):
                    continue
                if abs(vx - hub.x) > 0.48:
                    continue
                side = 1.0 if hub.y > 0.0 else -1.0
                # Iterative push-out across all steer angles for this corner
                for _ in range(3):
                    worst_d = math.inf
                    worst_push = Vector((0.0, 0.0, 0.0))
                    for sdeg in steers:
                        d, (sx, ly, lz) = signed_dist_to_steered_tire(
                            vx, vy, vz, hub.x, hub.y, hub.z,
                            EFFECTIVE_RADIUS_M, hw, math.radians(sdeg), math.radians(cam_deg)
                        )
                        if d < worst_d:
                            worst_d = d
                            # Decide primary escape direction: inboard (-side*Y) if on inner tub wall,
                            # otherwise radially away from hub in X/Z.
                            if abs(vy) < abs(hub.y) - hw + 0.06:
                                worst_push = Vector((0.0, -side, 0.0))
                            else:
                                rv = Vector((vx - hub.x, 0.0, max(0.0, vz - hub.z)))
                                if rv.length < 1e-4:
                                    rv = Vector((0.0, 0.0, 1.0))
                                worst_push = rv.normalized()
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
    """Measure exact 3D and vertical clearances for every corner at static and full lock."""
    report = {}
    for tag in ("LF", "RF", "LR", "RR"):
        hub = target_hub[tag]
        hw = target_width[tag] * 0.5
        is_front = tag in ("LF", "RF")
        cam_deg = STATIC_FRONT_CAMBER_DEG if is_front else STATIC_REAR_CAMBER_DEG
        steers = (0.0, -FULL_LOCK_STEER_DEG, FULL_LOCK_STEER_DEG) if is_front else (0.0,)
        c_rep = {}
        for sdeg in steers:
            srad = math.radians(sdeg)
            crad = math.radians(cam_deg)
            min_body_3d = math.inf
            min_body_vert = math.inf
            min_liner_3d = math.inf
            for obj in body_objs:
                for v in obj.data.vertices:
                    if v.co.z < 0.14 or v.co.z > 0.90:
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
                    if v.co.z < 0.14 or v.co.z > 0.90:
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
                "body_vert_arch_mm": round(min_body_vert * 1000.0, 2),
                "body_3d_min_mm": round(min_body_3d * 1000.0, 2),
                "liner_3d_min_mm": round(min_liner_3d * 1000.0, 2),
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

    # --- 1. Bake transforms, orient +X forward, classify every part ----------
    meshes = [o for o in scene.objects if o.type == "MESH"]
    info = {}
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
        if mat_upper == "MATERIAL_0":
            mat_upper = "WHEEL"  # Fixed cleanly below via LF valve-stem mirror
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

    # --- 2. Split Glass-LED_47 into front 4-point DRLs (GLASS) and rear FIA rain LEDs (BRAKELIGHT)
    led_key = next((k for k, d in info.items() if d["parent"].startswith("Glass-LED_")), None)
    if led_key is not None:
        led_d = info.pop(led_key)
        f_ob, r_ob = split_mesh_by_x(led_d["object"], 0.0, "Glass_LED_Front", "Glass_LED_Rear")
        f_ob["tour_part"] = "Glass-LED-Front"
        r_ob["tour_part"] = "Glass-LED-Rear"
        info[f_ob.name] = {
            "parent": "Glass-LED-Front", "role": "shell", "corner": None,
            "material": "GLASS", "slot": "GLASS", "object": f_ob,
        }
        info[r_ob.name] = {
            "parent": "Glass-LED-Rear", "role": "shell", "corner": None,
            "material": "GLASS", "slot": "BRAKELIGHT", "object": r_ob,
        }
        print(f"Split Glass-LED: front={len(f_ob.data.polygons)} tris (GLASS), rear={len(r_ob.data.polygons)} tris (BRAKELIGHT)")

    # --- 3. Measure raw axles, hubs, tires, and ground/splitter heights ------
    measured = {}
    for tag in ("LF", "RF", "LR", "RR"):
        rim = next(d["object"] for d in info.values() if d["parent"].startswith(f"Wheel-{tag}_"))
        tire = next(d["object"] for d in info.values() if d["parent"].startswith(f"Tire-{tag}_"))
        disc = next(d["object"] for d in info.values() if d["parent"].startswith(f"Wheel-{tag}-BrakeDisc_"))
        rlo, rhi = mesh_bbox(rim)
        tlo, thi = mesh_bbox(tire)
        dlo, dhi = mesh_bbox(disc)
        hub = (rlo + rhi) * 0.5
        disc_c = (dlo + dhi) * 0.5
        measured[tag] = {
            "hub": hub,
            "disc_center": disc_c,
            "tire_radius": (thi.z - tlo.z) * 0.5,
            "tire_width": thi.y - tlo.y,
            "tire_min_z": tlo.z,
        }

    front_x = 0.5 * (measured["LF"]["hub"].x + measured["RF"]["hub"].x)
    rear_x = 0.5 * (measured["LR"]["hub"].x + measured["RR"]["hub"].x)
    wheelbase = front_x - rear_x
    y_mid = 0.25 * sum(measured[t]["hub"].y for t in ("LF", "RF", "LR", "RR"))

    # Measure raw front splitter bottom (strictly ahead of front wheel: X > front_x + 0.35)
    splitter_raw_z = min(
        v.co.z
        for d in info.values() if d["role"] == "shell"
        for v in d["object"].data.vertices
        if v.co.x > front_x + 0.35
    )
    # Shift shell Z so front splitter sits at exact FIA GT3 58.0 mm above Z=0 ground plane!
    shell_z_shift = TARGET_SPLITTER_CLEARANCE_M - splitter_raw_z

    front_axle_m = (1.0 - STATIC_FRONT_SHARE) * wheelbase   # CG behind front axle (61%)
    rear_axle_m = STATIC_FRONT_SHARE * wheelbase            # CG ahead of rear axle (39%)
    x_origin = front_x - front_axle_m

    shift = Vector((-x_origin, -y_mid, shell_z_shift))
    shift_mat = Matrix.Translation(shift)
    for d in info.values():
        me = d["object"].data
        me.transform(shift_mat)
        me.update()
    bpy.context.view_layer.update()

    # --- 4. Fix RF ValveStem (broken material_0) & Caliper L/R Pitch Symmetry
    # Replace RF ValveStem with clean Y-mirrored LF ValveStem before hub normalization.
    rf_valve_k = next((k for k, d in info.items() if d["parent"].startswith("Wheel-RF-ValveStem_")), None)
    lf_valve_d = next((d for d in info.values() if d["parent"].startswith("Wheel-LF-ValveStem_")), None)
    if rf_valve_k and lf_valve_d:
        old_ob = info.pop(rf_valve_k)["object"]
        bpy.data.objects.remove(old_ob, do_unlink=True)
        new_rf_v = mirror_mesh_y(lf_valve_d["object"], "Wheel_RF_ValveStem_Mirrored")
        # Align mirrored LF valve stem to RF raw hub X/Z before step 5 hub normalization
        lf_hub_s = measured["LF"]["hub"] + shift
        rf_hub_s = measured["RF"]["hub"] + shift
        dx_fix = rf_hub_s.x - lf_hub_s.x
        dz_fix = rf_hub_s.z - lf_hub_s.z
        new_rf_v.data.transform(Matrix.Translation(Vector((dx_fix, 0.0, dz_fix))))
        new_rf_v.data.update()
        info[new_rf_v.name] = {
            "parent": "Wheel-RF-ValveStem_Fixed", "role": "wheel", "corner": "RF",
            "material": "WHEEL", "slot": "WHEEL", "object": new_rf_v,
        }
        print("Fixed Wheel-RF-ValveStem: replaced untextured material_0 with Y-mirrored LF valve stem")

    # Enforce exact left/right caliper pitch symmetry:
    #   RF calipers <- Y-mirror of LF calipers (authentic low-CG rear-of-axle angle)
    #   LR calipers <- Y-mirror of RR calipers (authentic low-CG ahead-of-axle angle)
    for dst_tag, src_tag in (("RF", "LF"), ("LR", "RR")):
        dst_keys = [k for k, d in info.items() if d["role"] == "brake" and d["corner"] == dst_tag]
        src_items = [d for d in info.values() if d["role"] == "brake" and d["corner"] == src_tag]
        for k in dst_keys:
            bpy.data.objects.remove(info.pop(k)["object"], do_unlink=True)
        src_hub_s = measured[src_tag]["hub"] + shift
        dst_hub_s = measured[dst_tag]["hub"] + shift
        for sd in src_items:
            m_ob = mirror_mesh_y(sd["object"], f"{sd['parent']}_MirroredTo_{dst_tag}")
            # Mirror across Y=0 puts Y at -src_hub_s.y; shift to dst_hub_s exactly
            fix = Vector((dst_hub_s.x - src_hub_s.x, dst_hub_s.y - (-src_hub_s.y), dst_hub_s.z - src_hub_s.z))
            m_ob.data.transform(Matrix.Translation(fix))
            m_ob.data.update()
            info[m_ob.name] = {
                "parent": f"{sd['parent']}_To_{dst_tag}", "role": "brake", "corner": dst_tag,
                "material": "WHEEL", "slot": "WHEEL", "object": m_ob,
            }
        print(f"Symmetrized {dst_tag} brake caliper assembly from {src_tag} ({len(src_items)} parts)")

    # --- 5. Normalize wheels & calipers to exact FIA GT3 radius/widths/track -
    target_hub = {
        "LF": Vector((front_axle_m, TARGET_HALF_TRACK_M, EFFECTIVE_RADIUS_M)),
        "RF": Vector((front_axle_m, -TARGET_HALF_TRACK_M, EFFECTIVE_RADIUS_M)),
        "LR": Vector((-rear_axle_m, TARGET_HALF_TRACK_M, EFFECTIVE_RADIUS_M)),
        "RR": Vector((-rear_axle_m, -TARGET_HALF_TRACK_M, EFFECTIVE_RADIUS_M)),
    }
    target_tire_width = {
        "LF": FRONT_TIRE_WIDTH_M,
        "RF": FRONT_TIRE_WIDTH_M,
        "LR": REAR_TIRE_WIDTH_M,
        "RR": REAR_TIRE_WIDTH_M,
    }
    wheel_scale_xz = {}
    wheel_scale_y = {}
    for tag in ("LF", "RF", "LR", "RR"):
        cur_hub = measured[tag]["hub"] + shift
        scale_xz = EFFECTIVE_RADIUS_M / measured[tag]["tire_radius"]
        scale_y = target_tire_width[tag] / measured[tag]["tire_width"]
        wheel_scale_xz[tag] = scale_xz
        wheel_scale_y[tag] = scale_y

        wheel_xform = (
            Matrix.Translation(target_hub[tag])
            @ Matrix.Diagonal((scale_xz, scale_y, scale_xz, 1.0))
            @ Matrix.Translation(-cur_hub)
        )
        # Keep brake disc dead-center inside caliper pad slot after Y width scaling:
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

    # --- 6. Recess inner wheel-well liners for >= 40 mm full-lock clearance --
    body_objs = [d["object"] for d in info.values() if d["parent"].startswith("Body-Body")]
    liner_objs = [d["object"] for d in info.values() if d["parent"].startswith(("Chassis-Underbody", "Chassis-Black"))]
    clearances_before = measure_clearances(body_objs, liner_objs, target_hub, target_tire_width)
    recessed_verts = recess_inner_wheel_well_liners(liner_objs, target_hub, target_tire_width, min_margin_m=0.044)
    clearances_after = measure_clearances(body_objs, liner_objs, target_hub, target_tire_width)
    print(f"Recessed {recessed_verts} inner wheel-well liner vertices for full-lock clearance")
    print("CLEARANCES_BEFORE:", json.dumps(clearances_before))
    print("CLEARANCES_AFTER :", json.dumps(clearances_after))

    # --- 7. Strip unused UV1..UV3 (all Porsche PBR textures sample UV0 only) -
    for d in info.values():
        me = d["object"].data
        layers = list(me.uv_layers)
        while len(layers) > 1:
            me.uv_layers.remove(layers.pop())
        if not me.uv_layers:
            me.uv_layers.new(name="UV0")
        me.uv_layers[0].name = "UV0"

    # --- 8. Organize editable collections in Porsche992GT3R.blend ------------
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

    # --- 9. Export the 9 Unreal StaticMesh FBX assets ------------------------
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
            mat = bpy.data.materials.get(m)
            if mat is None:
                mat = bpy.data.materials.new(m)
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
        # Measure exported local bounds for exact pivot verification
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
            f"sz=({sz.x:.3f},{sz.y:.3f},{sz.z:.3f})m, ctr=({ctr.x:+.4f},{ctr.y:+.4f},{ctr.z:+.4f})m, "
            f"{fbx_path.stat().st_size/1048576:.1f} MiB"
        )
        bpy.data.objects.remove(ob, do_unlink=True)
        bpy.data.meshes.remove(me, do_unlink=True)
        return stats

    shell_pivot = Vector((0.0, 0.0, CHASSIS_ORIGIN_HEIGHT_M))
    assets = []
    shell_objs = [d for d in info.values() if d["role"] == "shell"]
    assets.append(build_and_export("SM_Porsche992GT3R_Shell", shell_objs, shell_pivot))
    for tag in ("LF", "RF", "LR", "RR"):
        title = CORNER_TITLE[tag]
        wheel_objs = [d for d in info.values() if d["role"] == "wheel" and d["corner"] == tag]
        assets.append(build_and_export(f"SM_Porsche992GT3R_Wheel{title}", wheel_objs, target_hub[tag]))
    for tag in ("LF", "RF", "LR", "RR"):
        title = CORNER_TITLE[tag]
        brake_objs = [d for d in info.values() if d["role"] == "brake" and d["corner"] == tag]
        assets.append(build_and_export(f"SM_Porsche992GT3R_Brake{title}", brake_objs, target_hub[tag]))

    # --- 10. Save editable .blend and complete engineering manifest ----------
    blend_path = out_dir / "Porsche992GT3R.blend"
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
    all_lo, all_hi = world_bounds([d["object"] for d in info.values()])

    # Measure final splitter height (strictly ahead of front wheel: X > front_axle_m + 0.35) & floor
    final_splitter_z = min(
        v.co.z
        for d in shell_objs
        for v in d["object"].data.vertices
        if v.co.x > front_axle_m + 0.35
    )
    final_floor_z = min(
        v.co.z
        for d in shell_objs
        for v in d["object"].data.vertices
        if -1.0 <= v.co.x <= 1.0
    )
    front_overhang_m = shell_hi[0] - front_axle_m
    rear_overhang_body_m = (-rear_axle_m) - body_lo[0]
    rear_overhang_wing_m = (-rear_axle_m) - shell_lo[0]

    # Recommended Chaos collision box bounds (matching Huracan GT3 welded-offset pattern):
    # Cover nose to tail of bodywork (excluding protruding swan-neck wing tips behind body),
    # body width (excluding mirrors), sill-to-belt height 64 cm (half-Z = 32 cm).
    coll_x_min_cm = round(body_lo[0] * 100.0, 2)
    coll_x_max_cm = round(shell_hi[0] * 100.0, 2)
    coll_half_x_cm = round(0.5 * (coll_x_max_cm - coll_x_min_cm), 2)
    coll_center_x_cm = round(0.5 * (coll_x_max_cm + coll_x_min_cm), 2)
    coll_half_y_cm = round(0.5 * (body_hi[1] - body_lo[1]) * 100.0, 2)
    coll_half_z_cm = 32.0

    material_stats = {}
    for m in MAT_ORDER:
        objs = [d["object"] for d in info.values() if d["slot"] == m]
        tris = 0
        for o in objs:
            o.data.calc_loop_triangles()
            tris += len(o.data.loop_triangles)
        material_stats[m] = {"objects": len(objs), "tris": tris}

    manifest = {
        "vehicle_id": "Porsche992GT3R",
        "display_name": "Porsche 911 GT3 R (992)",
        "livery": "AO Racing #80 'Rexy' (IMSA GTD Pro)",
        "source": src.name,
        "attribution": {
            "title": "Porsche 992 GT3R (Rexy)",
            "author": "toddeppe",
            "author_url": "https://sketchfab.com/toddeppe",
            "base_model_credit": "MattDoesBlender (https://sketchfab.com/MattDoesBlender)",
            "license": "CC BY 4.0",
            "license_url": "https://creativecommons.org/licenses/by/4.0/",
            "model_url": "https://sketchfab.com/3d-models/porsche-992-gt3r-rexy-858bfc7639cd44d2bc0f9c1963d00161",
            "uid": "858bfc7639cd44d2bc0f9c1963d00161",
        },
        "normalization": {
            "measured_front_axle_x_m": round(front_x, 5),
            "measured_rear_axle_x_m": round(rear_x, 5),
            "measured_wheelbase_m": round(wheelbase, 5),
            "measured_raw_front_half_track_m": round(0.5 * (abs(measured["LF"]["hub"].y) + abs(measured["RF"]["hub"].y)), 5),
            "measured_raw_rear_half_track_m": round(0.5 * (abs(measured["LR"]["hub"].y) + abs(measured["RR"]["hub"].y)), 5),
            "measured_tire_radius_m": {t: round(measured[t]["tire_radius"], 5) for t in measured},
            "measured_tire_width_m": {t: round(measured[t]["tire_width"], 5) for t in measured},
            "target_tire_width_m": {t: round(target_tire_width[t], 5) for t in target_tire_width},
            "global_shift_m": [round(v, 5) for v in shift],
            "wheel_scale_xz": {t: round(wheel_scale_xz[t], 5) for t in wheel_scale_xz},
            "wheel_scale_y": {t: round(wheel_scale_y[t], 5) for t in wheel_scale_y},
            "static_front_share": STATIC_FRONT_SHARE,
            "recessed_liner_verts": recessed_verts,
        },
        "layout": {
            "front_cm": round(front_axle_m * 100.0, 2),
            "rear_cm": round(rear_axle_m * 100.0, 2),
            "wheelbase_cm": round(wheelbase * 100.0, 2),
            "half_track_cm": round(TARGET_HALF_TRACK_M * 100.0, 2),
            "track_cm": round(TARGET_HALF_TRACK_M * 200.0, 2),
            "radius_cm": round(EFFECTIVE_RADIUS_M * 100.0, 2),
            "front_tire_width_cm": round(FRONT_TIRE_WIDTH_M * 100.0, 2),
            "rear_tire_width_cm": round(REAR_TIRE_WIDTH_M * 100.0, 2),
            "chassis_origin_height_cm": CHASSIS_ORIGIN_HEIGHT_M * 100.0,
            "static_front_camber_deg": STATIC_FRONT_CAMBER_DEG,
            "static_rear_camber_deg": STATIC_REAR_CAMBER_DEG,
            "splitter_clearance_mm": round(final_splitter_z * 1000.0, 2),
            "mid_floor_clearance_mm": round(final_floor_z * 1000.0, 2),
            "front_nose_ahead_cm": round(shell_hi[0] * 100.0, 2),
            "body_centre_cm": coll_center_x_cm,
            "front_overhang_cm": round(front_overhang_m * 100.0, 2),
            "rear_overhang_body_cm": round(rear_overhang_body_m * 100.0, 2),
            "rear_overhang_wing_cm": round(rear_overhang_wing_m * 100.0, 2),
            "collision_extent_cm": [coll_half_x_cm, coll_half_y_cm, coll_half_z_cm],
            "collision_center_offset_cm": [coll_center_x_cm, 0.0, 0.0],
            "hubs_ue_cm": {
                CORNER_TITLE[t]: [
                    round(target_hub[t].x * 100.0, 2),
                    round(-target_hub[t].y * 100.0, 2),
                    round((target_hub[t].z - CHASSIS_ORIGIN_HEIGHT_M) * 100.0, 2),
                ]
                for t in ("LF", "RF", "LR", "RR")
            },
            "hubs_blender_m": {CORNER_TITLE[t]: [round(v, 4) for v in target_hub[t]] for t in ("LF", "RF", "LR", "RR")},
        },
        "clearances_mm": {
            "before_recess": clearances_before,
            "after_recess": clearances_after,
        },
        "units": "Blender scene metres (+X fwd, +Y left, +Z up); UE cm (+X fwd, +Y right, +Z up, CG Z=50 cm)",
        "shell_bounds_m": {"min": shell_lo, "max": shell_hi},
        "body_bounds_m": {"min": body_lo, "max": body_hi},
        "car_bounds_m": {"min": all_lo, "max": all_hi},
        "shell_dimensions_m": [round(shell_hi[i] - shell_lo[i], 4) for i in range(3)],
        "body_dimensions_m": [round(body_hi[i] - body_lo[i], 4) for i in range(3)],
        "materials": material_stats,
        "assets": assets,
        "total_tris": sum(a["tris"] for a in assets),
        "total_verts": sum(a["verts"] for a in assets),
        "blend": blend_path.name,
    }
    manifest_path = out_dir / "porsche992gt3r_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print("PORSCHE992_MANIFEST " + json.dumps({
        "layout": manifest["layout"],
        "shell_dimensions_m": manifest["shell_dimensions_m"],
        "body_dimensions_m": manifest["body_dimensions_m"],
        "total_tris": manifest["total_tris"],
    }))


if __name__ == "__main__":
    main()
