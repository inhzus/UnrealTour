"""Normalize and export the Sketchfab Lamborghini Huracan GT3 package for UnrealTour.

Source package (Sketchfab, CC BY 4.0):
  "Lamborghini Huracan GT3" by toddeppe
  https://sketchfab.com/3d-models/lamborghini-huracan-gt3-96b91c8d81ba4152bb4c7e3c0e59a110
  Downloaded with Tools/Sketchfab/sketchfab.py into Saved/GT3Vehicle/source/.

Run headless with Blender 5.3:
  blender -b --factory-startup --disable-autoexec --python-exit-code 1 \
      -P Tools/Vehicle/PrepareGT3.py -- Saved/GT3Vehicle/source/scene.gltf \
      [--out Saved/GT3Vehicle] [--decimate none|balanced|game]

What it does:
  * bakes glTF transforms into mesh data and drops the Sketchfab empties;
  * centres the car on its centreline and puts the origin at the game chassis
    origin (CG, 50 cm above the ground);
  * scales each axle's wheel/brake assembly so the rolling radius matches the
    shared 0.340 m game radius while the tires stay on the ground;
  * splits body/glazing/chassis/interior (Shell) from the four spinning wheels
    (tire + rim + hub + rotor + center lock) and the four steering calipers
    (caliper + pads + bracket);
  * writes Saved/GT3Vehicle/GT3.blend, 9 FBX assets (SM_GT3_*), and
    Saved/GT3Vehicle/gt3_manifest.json with every measured dimension.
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
MULTI_UV_MATERIALS = {"BODY", "INTERIOR"}

# Game vehicle constants (metres unless noted). Keep in sync with
# Source/UnrealTour/Vehicle/TourVehicleRegistry.cpp and TourCarBody.h.
EFFECTIVE_RADIUS_M = 0.340      # shared game rolling radius (front/rear normalized)
# Real FIA GT3 Pirelli P Zero DHE slick widths (305/680-18 front, 325/705-18 rear):
# source Sketchfab tires measure ~40.0 cm raw (~40.76 cm front after uniform radius scale),
# causing front fender/arch poke-through under steering lock and rear arch clipping under bump.
# Normalize lateral (Y) tire/wheel width symmetrically about each hub while preserving the
# exact 0.340 m rolling radius in X/Z and full caliper-to-spoke clearance.
FRONT_TIRE_WIDTH_M = 0.318      # 318 mm front carcass width (18x12J rim ~306 mm)
REAR_TIRE_WIDTH_M = 0.358       # 358 mm staggered rear carcass width (+40 mm vs front)
STATIC_FRONT_SHARE = 0.42       # 42/58 weight distribution (Huracan GT3 EVO2)
CHASSIS_ORIGIN_HEIGHT_M = 0.50  # chassis actor origin above the ground

# Material / part split rules for the Sketchfab Huracan GT3 hierarchy.
SPIN_KEYS = ("Wheel-Rim", "Wheel-Hub", "Wheel-Disc", "Wheel-Nut", "Wheel-Steel")
BRAKE_KEYS = ("Wheel-Caliper", "Wheel-BrakePad", "Wheel-Aluminum")
# All rear red taillight / Y-motif brake-light glass parts route into BRAKELIGHT
# so the full rear lamp assembly illuminates uniformly and survives distant AI glass swaps.
BRAKELIGHT_PARENTS = ("Glass-BrakeLight", "Glass-TailLight")
# Solid red taillight UV island centroid in GLASS_baseColor.png (RGBA=[0.8, 0.0, 0.0, 0.50]),
# used to repair Glass-BrakeLight_n3d_51 whose Sketchfab glTF UVs are collapsed to (0.0, 0.0).
BRAKELIGHT_REPAIRED_UV = (0.85, 0.10)

# Decimation ratios by parent-empty name substring (only used with --decimate).
DECIMATE_BALANCED = [
    ("Fasteners", 0.12),
    ("Hoodpin", 0.30),
    ("Interior-", 0.40),
    ("EngineCover", 0.60),
    ("HoodInake", 0.55),
    ("CarbonFiber", 0.65),
    ("Body-", 0.80),
    ("Chassis-", 0.60),
    ("Glass-", 0.80),
]


def parse_args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("source", help="scene.gltf (or its package directory)")
    ap.add_argument("--out", default=str(ROOT / "Saved" / "GT3Vehicle"))
    ap.add_argument("--decimate", default="none", choices=["none", "balanced", "game"])
    ap.add_argument("--plan-only", "--materialize-decimation", dest="plan_only", action="store_true",
                    help="Print the per-object decimation plan and exit.")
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
    full = "/".join(chain)
    corner = None
    for tag in ("LF", "RF", "LR", "RR"):
        if f"_{tag}" in full or f"_{tag}_" in full:
            corner = tag
            break
    is_tire = any(p.startswith("Tire_") for p in chain)
    is_spin_part = any(p.startswith("Wheel-") and any(k in p for k in SPIN_KEYS) for p in chain)
    is_brake_part = any(p.startswith("Wheel-") and any(k in p for k in BRAKE_KEYS) for p in chain)
    if is_tire or is_spin_part:
        if corner is None:
            raise ValueError(f"Spin part without corner: {chain}")
        return "wheel", corner
    if is_brake_part:
        if corner is None:
            raise ValueError(f"Brake part without corner: {chain}")
        return "brake", corner
    return "shell", None


def main():
    args = parse_args()
    src = Path(args.source)
    if src.is_dir():
        src = src / "scene.gltf"
    src = src.resolve()
    out_dir = Path(args.out)
    if not out_dir.is_absolute():
        out_dir = (ROOT / out_dir).resolve()
    mesh_dir = out_dir / "GT3Meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)
    if not src.is_file():
        raise FileNotFoundError(src)

    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(src))
    bpy.context.view_layer.update()
    scene = bpy.context.scene

    # --- 1. Bake transforms and drop the Sketchfab empties -----------------
    meshes = [o for o in scene.objects if o.type == "MESH"]
    info = {}
    for obj in meshes:
        chain = []
        p = obj.parent
        while p is not None:
            chain.append(p.name)
            p = p.parent
        parent_name = chain[0] if chain else ""
        mats = [s.material.name for s in obj.material_slots if s.material]
        if len(mats) != 1:
            raise ValueError(f"{obj.name}: expected 1 material, got {mats}")
        role, corner = classify_parent(chain)
        mw = obj.matrix_world.copy()
        me = obj.data
        if me.users > 1:
            me = me.copy()
            obj.data = me
        # Transform custom normals with the face normal matrix before baking.
        nmat = mw.to_3x3().inverted_safe().transposed()
        normals = None
        if me.has_custom_normals:
            normals = [(nmat @ cn.vector).normalized() for cn in me.corner_normals]
        me.transform(mw)
        if mw.determinant() < 0:
            me.flip_normals()
        me.update()
        if normals is not None:
            me.normals_split_custom_set(normals)
        obj.parent = None
        obj.matrix_world = Matrix.Identity(4)
        # Repair collapsed (0,0) UVs on Glass-BrakeLight_n3d_51 so it samples the
        # solid red taillight patch in GLASS_baseColor and T_GT3_BRAKELIGHT_Emissive.
        if parent_name.startswith("Glass-BrakeLight") and me.uv_layers:
            uv0 = me.uv_layers[0].data
            u_vals = [l.uv.x for l in uv0]
            v_vals = [l.uv.y for l in uv0]
            if max(u_vals) - min(u_vals) < 1e-4 and max(v_vals) - min(v_vals) < 1e-4:
                for ul in me.uv_layers:
                    for loop_uv in ul.data:
                        loop_uv.uv.x = BRAKELIGHT_REPAIRED_UV[0]
                        loop_uv.uv.y = BRAKELIGHT_REPAIRED_UV[1]
                print(f"Repaired collapsed UVs on {parent_name} -> {BRAKELIGHT_REPAIRED_UV}")

        is_brakelight = any(parent_name.startswith(p) for p in BRAKELIGHT_PARENTS)
        info[obj.name] = {
            "parent": parent_name, "role": role, "corner": corner,
            "material": mats[0], "object": obj,
            # Rear taillight & Y-motif brake-light meshes share GLASS base/normal maps
            # but live in BRAKELIGHT so UE drives idle/brake emissive cleanly across all LODs.
            "slot": "BRAKELIGHT" if is_brakelight else mats[0],
        }
    for obj in [o for o in scene.objects if o.type == "EMPTY"]:
        bpy.data.objects.remove(obj, do_unlink=True)
    bpy.context.view_layer.update()

    # --- 2. Measure hubs and tires -----------------------------------------
    measured = {}
    for tag in ("LF", "RF", "LR", "RR"):
        rim = next(d["object"] for d in info.values() if d["parent"].startswith("Wheel-Rim") and f"_{tag}" in d["parent"])
        tire = next(d["object"] for d in info.values() if d["parent"].startswith("Tire_") and f"_{tag}" in d["parent"])
        rlo, rhi = mesh_bbox(rim)
        tlo, thi = mesh_bbox(tire)
        hub = (rlo + rhi) * 0.5
        tyre_c = (tlo + thi) * 0.5
        radius = (thi.z - tlo.z) * 0.5
        width = thi.y - tlo.y
        measured[tag] = {"hub": hub, "tire_center": tyre_c, "tire_radius": radius, "tire_width": width}
    front_x = 0.5 * (measured["LF"]["hub"].x + measured["RF"]["hub"].x)
    rear_x = 0.5 * (measured["LR"]["hub"].x + measured["RR"]["hub"].x)
    base = front_x - rear_x
    y_mid = 0.25 * sum(measured[t]["hub"].y for t in ("LF", "RF", "LR", "RR"))
    ground_z = min(mesh_bbox(d["object"])[0].z for d in info.values() if d["parent"].startswith("Tire_"))
    front_axle_m = (1.0 - STATIC_FRONT_SHARE) * base     # CG behind front axle
    rear_axle_m = STATIC_FRONT_SHARE * base              # CG ahead of rear axle
    x_origin = front_x - front_axle_m
    left_y = 0.5 * (measured["LF"]["hub"].y + measured["LR"]["hub"].y) - y_mid
    right_y = y_mid - 0.5 * (measured["RF"]["hub"].y + measured["RR"]["hub"].y)
    half_track = 0.5 * (left_y + right_y)
    shift = Vector((-x_origin, -y_mid, -ground_z))

    # Apply the global normalization shift to every mesh.
    shift_mat = Matrix.Translation(shift)
    for d in info.values():
        me = d["object"].data
        # custom normals are unaffected by translation
        me.transform(shift_mat)
        me.update()
    bpy.context.view_layer.update()

    # --- 3. Normalize each wheel/brake assembly to the shared rolling radius
    #        and realistic FIA GT3 front/rear lateral tire width
    target_hub = {
        "LF": Vector((front_axle_m, half_track, EFFECTIVE_RADIUS_M)),
        "RF": Vector((front_axle_m, -half_track, EFFECTIVE_RADIUS_M)),
        "LR": Vector((-rear_axle_m, half_track, EFFECTIVE_RADIUS_M)),
        "RR": Vector((-rear_axle_m, -half_track, EFFECTIVE_RADIUS_M)),
    }
    target_tire_width = {
        "LF": FRONT_TIRE_WIDTH_M,
        "RF": FRONT_TIRE_WIDTH_M,
        "LR": REAR_TIRE_WIDTH_M,
        "RR": REAR_TIRE_WIDTH_M,
    }
    wheel_scale = {}
    wheel_scale_y = {}
    for tag in ("LF", "RF", "LR", "RR"):
        cur_hub = measured[tag]["hub"] + shift
        scale_xz = EFFECTIVE_RADIUS_M / measured[tag]["tire_radius"]
        scale_y = target_tire_width[tag] / measured[tag]["tire_width"]
        wheel_scale[tag] = scale_xz
        wheel_scale_y[tag] = scale_y
        wheel_xform = (Matrix.Translation(target_hub[tag]) @ Matrix.Diagonal((scale_xz, scale_y, scale_xz, 1.0))
                       @ Matrix.Translation(-cur_hub))
        wheel_nmat = wheel_xform.to_3x3().inverted_safe().transposed()
        brake_xform = (Matrix.Translation(target_hub[tag]) @ Matrix.Diagonal((scale_xz, scale_xz, scale_xz, 1.0))
                       @ Matrix.Translation(-cur_hub))
        for d in info.values():
            if d["corner"] != tag:
                continue
            if d["role"] == "wheel":
                me = d["object"].data
                # Non-uniform Y width scale requires transforming custom split normals
                # with the inverse-transpose normal matrix so sidewall/rim shading stays exact.
                normals = None
                if me.has_custom_normals:
                    normals = [(wheel_nmat @ cn.vector).normalized() for cn in me.corner_normals]
                me.transform(wheel_xform)
                me.update()
                if normals is not None:
                    me.normals_split_custom_set(normals)
            elif d["role"] == "brake":
                me = d["object"].data
                # custom normals: uniform scale + translation keeps directions
                me.transform(brake_xform)
                me.update()
    bpy.context.view_layer.update()

    # --- 4. Optional decimation --------------------------------------------
    def decimate_ratio(d, tris):
        if args.decimate == "none":
            return 1.0
        if d["role"] in ("wheel", "brake"):
            return 1.0
        if tris < 2500:
            return 1.0
        parent = d["parent"]
        r = 0.70
        for key, value in DECIMATE_BALANCED:
            if key in parent:
                r = value
                break
        if args.decimate == "game":
            r = r * r
        return max(0.04, r)

    plan = {}
    for d in info.values():
        obj = d["object"]
        me = obj.data
        me.calc_loop_triangles()
        tris = len(me.loop_triangles)
        ratio = decimate_ratio(d, tris)
        plan[obj.name] = {"parent": d["parent"], "tris": tris, "ratio": round(ratio, 4),
                          "target": int(round(tris * ratio))}
    if args.plan_only:
        print(json.dumps(plan, indent=1))
        return
    if args.decimate != "none":
        for d in info.values():
            obj = d["object"]
            ratio = plan[obj.name]["ratio"]
            if ratio >= 0.999:
                continue
            bpy.context.view_layer.objects.active = obj
            obj.select_set(True)
            mod = obj.modifiers.new("GT3Decimate", "DECIMATE")
            mod.decimate_type = "COLLAPSE"
            mod.ratio = ratio
            mod.use_collapse_triangulate = True
            bpy.ops.object.modifier_apply(modifier=mod.name)
            obj.select_set(False)
            obj.data.update()
        bpy.context.view_layer.update()

    # --- 5. Reduce UV layers to the channels each material samples ----------
    for d in info.values():
        me = d["object"].data
        keep = 4 if d["material"] in MULTI_UV_MATERIALS else 1
        layers = list(me.uv_layers)
        while len(layers) > keep:
            layer = layers.pop()
            me.uv_layers.remove(layer)
        while len(layers) < keep:
            me.uv_layers.new(name="UV" + str(len(layers)))
            layers = list(me.uv_layers)
        for i, layer in enumerate(layers):
            layer.name = "UV" + str(i)

    # --- 6. Organize editable collections in GT3.blend ----------------------
    coll_names = ["01 Shell", "02 Wheel FL", "02 Wheel FR", "02 Wheel RL", "02 Wheel RR",
                  "03 Brake FL", "03 Brake FR", "03 Brake RL", "03 Brake RR"]
    colls = {}
    for name in coll_names:
        c = bpy.data.collections.new(name)
        scene.collection.children.link(c)
        colls[name] = c
    corner_title = {"LF": "FL", "RF": "FR", "LR": "RL", "RR": "RR"}
    for d in info.values():
        obj = d["object"]
        for c in list(obj.users_collection):
            c.objects.unlink(obj)
        if d["role"] == "shell":
            target = colls["01 Shell"]
        else:
            prefix = "02 Wheel " if d["role"] == "wheel" else "03 Brake "
            target = colls[prefix + corner_title[d["corner"]]]
        target.objects.link(obj)
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0

    # --- 7. Export the 9 Unreal static mesh FBX assets ----------------------
    def build_and_export(asset_name, objects, pivot):
        objects = sorted(objects, key=lambda d: d["object"].name)
        mats_present = []
        for d in objects:
            if d["slot"] not in mats_present:
                mats_present.append(d["slot"])
        mats_present.sort(key=lambda m: MAT_ORDER.index(m))
        n_uv = 4 if asset_name == "SM_GT3_Shell" else 1
        verts, faces, face_mats, loop_normals = [], [], [], []
        # The shell alone has 8.75M UV pairs. Keep contiguous float32
        # buffers for foreach_set instead of building millions of tuples.
        uv_data = [array("f") for _ in range(n_uv)]
        for d in objects:
            obj = d["object"]
            mat_idx = mats_present.index(d["slot"])
            # use the processed object mesh (modifiers already applied)
            src_mesh = obj.data
            src_mesh.calc_loop_triangles()
            v_base = len(verts)
            for v in src_mesh.vertices:
                p = v.co - pivot
                verts.append((p.x, p.y, p.z))
            corner_normals = src_mesh.corner_normals
            uv_layers = list(src_mesh.uv_layers)
            for tri in src_mesh.loop_triangles:
                a, b, c = tri.vertices
                faces.append((v_base + a, v_base + b, v_base + c))
                face_mats.append(mat_idx)
                loops = tri.loops
                for k in range(3):
                    loop = loops[k]
                    loop_normals.append(tuple(corner_normals[loop].vector))
                for layer_i in range(n_uv):
                    layer = uv_layers[min(layer_i, len(uv_layers) - 1)]
                    for k in range(3):
                        uv = layer.data[loops[k]].uv
                        uv_data[layer_i].extend(uv)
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
        for layer_i in range(n_uv):
            layer = me.uv_layers.new(name="UV" + str(layer_i))
            layer.data.foreach_set("uv", uv_data[layer_i])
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
        stats = {"object": asset_name, "fbx": str(fbx_path.name), "verts": len(verts),
                 "tris": len(faces), "materials": mats_present, "uv_layers": n_uv,
                 "fbx_bytes": fbx_path.stat().st_size}
        print(f"Exported {asset_name}: {len(faces)} tris, {len(verts)} verts, slots={mats_present}, {fbx_path.stat().st_size/1048576:.1f} MiB")
        bpy.data.objects.remove(ob, do_unlink=True)
        bpy.data.meshes.remove(me, do_unlink=True)
        return stats

    shell_pivot = Vector((0.0, 0.0, CHASSIS_ORIGIN_HEIGHT_M))
    assets = []
    shell_objs = [d for d in info.values() if d["role"] == "shell"]
    assets.append(build_and_export("SM_GT3_Shell", shell_objs, shell_pivot))
    for tag in ("LF", "RF", "LR", "RR"):
        title = corner_title[tag]
        wheel_objs = [d for d in info.values() if d["role"] == "wheel" and d["corner"] == tag]
        brake_objs = [d for d in info.values() if d["role"] == "brake" and d["corner"] == tag]
        assets.append(build_and_export(f"SM_GT3_Wheel{title}", wheel_objs, target_hub[tag]))
    for tag in ("LF", "RF", "LR", "RR"):
        title = corner_title[tag]
        brake_objs = [d for d in info.values() if d["role"] == "brake" and d["corner"] == tag]
        assets.append(build_and_export(f"SM_GT3_Brake{title}", brake_objs, target_hub[tag]))

    # --- 8. Save GT3.blend and the manifest ---------------------------------
    blend_path = out_dir / "GT3.blend"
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
    all_lo, all_hi = world_bounds([d["object"] for d in info.values()])
    material_stats = {}
    for m in MAT_ORDER:
        objs = [d["object"] for d in info.values() if d["slot"] == m]
        tris = 0
        for o in objs:
            o.data.calc_loop_triangles()
            tris += len(o.data.loop_triangles)
        material_stats[m] = {"objects": len(objs), "tris": tris}
    manifest = {
        "source": src.name,
        "attribution": {
            "title": "Lamborghini Huracan GT3",
            "author": "toddeppe",
            "author_url": "https://sketchfab.com/toddeppe",
            "license": "CC BY 4.0",
            "license_url": "https://creativecommons.org/licenses/by/4.0/",
            "model_url": "https://sketchfab.com/3d-models/lamborghini-huracan-gt3-96b91c8d81ba4152bb4c7e3c0e59a110",
            "uid": "96b91c8d81ba4152bb4c7e3c0e59a110",
        },
        "normalization": {
            "measured_front_axle_x_m": round(front_x, 5),
            "measured_rear_axle_x_m": round(rear_x, 5),
            "measured_wheelbase_m": round(base, 5),
            "measured_left_hub_y_m": round(measured["LF"]["hub"].y, 5),
            "measured_right_hub_y_m": round(measured["RF"]["hub"].y, 5),
            "measured_tire_radius_m": {t: round(measured[t]["tire_radius"], 5) for t in measured},
            "measured_tire_width_m": {t: round(measured[t]["tire_width"], 5) for t in measured},
            "target_tire_width_m": {t: round(target_tire_width[t], 5) for t in target_tire_width},
            "global_shift_m": [round(v, 5) for v in shift],
            "wheel_scale": {t: round(wheel_scale[t], 5) for t in wheel_scale},
            "wheel_scale_y": {t: round(wheel_scale_y[t], 5) for t in wheel_scale_y},
            "static_front_share": STATIC_FRONT_SHARE,
        },
        "layout": {
            "front_cm": round(front_axle_m * 100.0, 2),
            "rear_cm": round(rear_axle_m * 100.0, 2),
            "half_track_cm": round(half_track * 100.0, 2),
            "radius_cm": round(EFFECTIVE_RADIUS_M * 100.0, 2),
            "chassis_origin_height_cm": CHASSIS_ORIGIN_HEIGHT_M * 100.0,
            "front_m": round(front_axle_m, 4), "rear_m": round(rear_axle_m, 4),
            "half_track_m": round(half_track, 4), "radius_m": EFFECTIVE_RADIUS_M,
            "hubs_m": {t: [round(v, 4) for v in target_hub[t]] for t in target_hub},
        },
        "units": "Blender scene metres, +X forward, +Y left, +Z up; FBX exported with UnrealTour vehicle settings",
        "shell_bounds_m": {"min": shell_lo, "max": shell_hi},
        "car_bounds_m": {"min": all_lo, "max": all_hi},
        "shell_dimensions_m": [round(all_hi[i] - all_lo[i], 4) for i in range(3)],
        "decimate": args.decimate,
        "decimation_plan": plan if args.decimate != "none" else None,
        "materials": material_stats,
        "assets": assets,
        "total_tris": sum(a["tris"] for a in assets),
        "blend": blend_path.name,
    }
    (out_dir / "gt3_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print("GT3_MANIFEST " + json.dumps({k: manifest[k] for k in ("layout", "shell_dimensions_m", "total_tris", "decimate")}))


if __name__ == "__main__":
    main()
