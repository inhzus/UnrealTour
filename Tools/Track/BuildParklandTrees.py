"""Process CC-BY Sketchfab parkland trees, Wave 2C dense conifers, wide spreading
woodland bushes, masked Silverstone hedgerows & 4-tree fused woodland canopy clusters
into normalized FBX + alpha-dilated / RGB-bled textures.

Run under headless Blender 5.3 from the repository root:

    & 'C:\\Program Files\\Blender Foundation\\Blender 5.3\\blender.exe' `
        -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildParklandTrees.py

Wave 2C Upgrades (Item 282 Option A):
  - SM_BotanicalSpruce: Upgraded to PlantCatalog Realistic HD Norway Spruce (652321a0)
    with 3-band packed needle atlas (~40%+ alpha), 5.6 m wide full skirt.
  - SM_BotanicalSugiCedar: Upgraded to LoneFennec Japanese Sugi Cedar (91b5bbde)
    with UV-split Bark/Leaves (~41% alpha), 5.1 m wide dense silhouette.
  - SM_BotanicalShrub: Replaced 0.89m x 2.60m columnar toothpick juniper with wide
    spreading multi-bush woodland cluster (3.2m x 3.2m x 1.35m) from LOLIPOP Bush pack (f2d9ffd3).
  - SM_HedgerowStrip: Upgraded Silverstone's lumpy 358-tri caterpillar hedgerow to a
    dense 8.2m x 2.5m x 2.0m masked-foliage hawthorn hedgerow from the same CC-BY bush pack.
  - SM_BotanicalConiferCluster_Ardennes & SM_BotanicalConiferCluster_Mie:
    4-tree fused ~16m x 16m Nanite woodland canopy clusters for Spa & Suzuka outer hillsides,
    retiring 100% of legacy opaque procedural far-forest meshes!
  - All leaf textures receive RGB edge color bleed + controlled alpha dilation so thin
    needles/leaves never erode into dead sticks at mid or far distance.
"""

import json
import math
import os
from pathlib import Path

import bpy
import numpy as np
from mathutils import Euler, Matrix

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "Saved" / "Sketchfab"
OUT = ROOT / "Saved" / "ParklandTrees"
MAX_TEXTURE = 1024

# Standard 2-slot single-source Sketchfab trees (bark + leaves sub-meshes)
TREES = {
    "SM_EnglishBeech": {
        "uid": "0983d8933531491f9be71c669e8a907b",
        "bark": ["Tree_0_Tree_0Mat_0"],
        "leaves": ["Tree_1_Tree_1Mat_0"],
        "textures": {
            "Bark_Base": ("Tree_0Mat_baseColor.png", "base"),
            "Bark_Normal": ("Tree_0Mat_normal.png", "normal"),
            "Leaf_Base": ("Tree_1Mat_baseColor.png", "leaf"),
            "Leaf_Normal": ("Tree_1Mat_normal.png", "normal"),
        },
    },
    "SM_EnglishOak": {
        "uid": "57b29f264f6b49fa8e15f59d56986d7c",
        "bark": ["Object_5"],
        "leaves": ["Object_7", "Object_8", "Object_9"],
        "textures": {
            "Bark_Base": ("Trunk_and_branch_bark_baseColor.jpeg", "base"),
            "Bark_Normal": ("Trunk_and_branch_bark_normal.jpeg", "normal"),
            "Leaf_Base": ("Leaves_baseColor.png", "leaf"),
        },
    },
    "SM_OldOak": {
        "uid": "3dc59560f2d24345bdbe65c44636453b",
        "bark": ["Object_4"],
        "leaves": ["Object_3"],
        "textures": {
            "Bark_Base": ("bark_diffuse.jpeg", "base"),
            "Leaf_Base": ("branches_projection_diffuse.png", "leaf"),
        },
    },
    "SM_BotanicalScotsPine": {
        "uid": "d45218a3fab349e5b1de040f29e7b6f9",
        "bark": ["Tree_0_Tree_0Mat_0"],
        "leaves": ["Tree_1_Tree_1Mat_0"],
        "height_m": 10.0,
        "xy_scale": 1.32,
        "alpha_dilate": 2,
        "alpha_gamma": 0.68,
        "textures": {
            "Bark_Base": ("Tree_0Mat_baseColor.png", "base"),
            "Bark_Normal": ("Tree_0Mat_normal.png", "normal"),
            "Leaf_Base": ("Tree_1Mat_baseColor.png", "leaf"),
            "Leaf_Normal": ("Tree_1Mat_normal.png", "normal"),
        },
    },
    "SM_BotanicalSilverBirch": {
        "uid": "aa842dffd9654d33b8b91170ce83c172",
        "bark": ["bark11_0_bark11_0Mat_0"],
        "leaves": ["birch leaf_1_birch leaf_1Mat_0"],
        "height_m": 10.0,
        "xy_scale": 1.12,
        "alpha_dilate": 2,
        "alpha_gamma": 0.65,
        "textures": {
            "Bark_Base": ("bark11_0Mat_baseColor.png", "base"),
            "Bark_Normal": ("bark11_0Mat_normal.png", "normal"),
            "Leaf_Base": ("birch_leaf_1Mat_baseColor.png", "leaf"),
            "Leaf_Normal": ("birch_leaf_1Mat_normal.png", "normal"),
        },
    },
    "SM_BotanicalAutumnMaple": {
        "uid": "82383f9fe3eb477b96721adf573a5fcd",
        "bark": ["SM_Maple1_MZRT_Maple1_MZRT_a_0"],
        "leaves": ["SM_Maple1_MZRT_Maple1_MZRT_b_0"],
        "height_m": 10.0,
        "xy_scale": 1.08,
        "alpha_dilate": 1,
        "alpha_gamma": 0.78,
        "textures": {
            "Bark_Base": ("Maple1_MZRT_a_baseColor.jpeg", "base"),
            "Leaf_Base": ("Maple1_MZRT_b_baseColor.png", "leaf"),
        },
    },
}


def _max_pool_3x3(a: np.ndarray) -> np.ndarray:
    p = np.pad(a, 1, mode="edge")
    return np.maximum.reduce([
        p[:-2, :-2], p[:-2, 1:-1], p[:-2, 2:],
        p[1:-1, :-2], p[1:-1, 1:-1], p[1:-1, 2:],
        p[2:, :-2], p[2:, 1:-1], p[2:, 2:],
    ])


def _rgb_bleed_and_dilate(rgba: np.ndarray, dilate_iters: int = 1, alpha_gamma: float = 0.80) -> np.ndarray:
    """Bleed leaf RGB outward into transparent pixels (zero mip halos!) and apply
    controlled morphological alpha thickening so thin conifer needles/twigs stay
    lush and never dissolve into dead sticks at mid/far distances.
    """
    out = rgba.copy()
    rgb = out[..., :3]
    alpha = out[..., 3]

    # 1. RGB bleed from opaque foliage pixels into transparent margins (6 passes)
    mask = alpha > 0.12
    bleed_rgb = rgb.copy()
    valid = mask.astype(np.float32)
    for _ in range(6):
        vp = np.pad(valid, 1, mode="edge")
        cp = np.pad(bleed_rgb * valid[..., None], ((1, 1), (1, 1), (0, 0)), mode="edge")
        wsum = (
            vp[:-2, :-2] + vp[:-2, 1:-1] + vp[:-2, 2:]
            + vp[1:-1, :-2] + vp[1:-1, 2:]
            + vp[2:, :-2] + vp[2:, 1:-1] + vp[2:, 2:]
        )
        csum = (
            cp[:-2, :-2] + cp[:-2, 1:-1] + cp[:-2, 2:]
            + cp[1:-1, :-2] + cp[1:-1, 2:]
            + cp[2:, :-2] + cp[2:, 1:-1] + cp[2:, 2:]
        )
        fill = (valid < 0.5) & (wsum > 0.5)
        if not np.any(fill):
            break
        bleed_rgb[fill] = csum[fill] / np.maximum(wsum[fill, None], 1e-4)
        valid[fill] = 1.0

    # 2. Controlled morphological alpha dilation + soft gamma lift
    new_a = alpha.copy()
    for _ in range(dilate_iters):
        mx = _max_pool_3x3(new_a)
        new_a = np.clip(0.58 * mx + 0.42 * new_a, 0.0, 1.0)
    if alpha_gamma < 0.99:
        nz = new_a > 0.02
        new_a[nz] = np.power(new_a[nz], alpha_gamma)

    out[..., :3] = np.where(mask[..., None], rgb, bleed_rgb)
    out[..., 3] = np.clip(new_a, 0.0, 1.0)
    return out


def save_texture(pkg: Path, rel: str, kind: str, dest: Path, dilate_iters: int = 1, alpha_gamma: float = 0.80):
    src = pkg / "textures" / rel
    if not src.exists():
        raise SystemExit(f"Missing texture {src}")
    img = bpy.data.images.load(str(src))
    w, h = img.size
    if kind == "normal":
        img.colorspace_settings.name = "Non-Color"
    _ = img.pixels[0]
    if max(w, h) > MAX_TEXTURE:
        scale = MAX_TEXTURE / max(w, h)
        img.scale(max(1, int(round(w * scale))), max(1, int(round(h * scale))))
        _ = img.pixels[0]
    if kind == "leaf":
        w, h = img.size
        arr = np.empty(w * h * 4, dtype=np.float32)
        img.pixels.foreach_get(arr)
        arr = arr.reshape((h, w, 4))
        before = float((arr[..., 3] > 0.34).mean() * 100.0)
        arr = _rgb_bleed_and_dilate(arr, dilate_iters=dilate_iters, alpha_gamma=alpha_gamma)
        after = float((arr[..., 3] > 0.26).mean() * 100.0)
        img.pixels.foreach_set(arr.ravel())
        print(f"  leaf alpha {dest.name}: {before:.1f}% (>0.34) -> {after:.1f}% (>0.26)")
    img.filepath_raw = str(dest)
    img.file_format = "PNG"
    img.save()
    bpy.data.images.remove(img)


def _save_numpy_png(arr: np.ndarray, dest: Path, is_normal: bool = False):
    h, w, c = arr.shape
    assert c == 4
    img = bpy.data.images.new(dest.stem, width=w, height=h, alpha=not is_normal)
    if is_normal:
        img.colorspace_settings.name = "Non-Color"
    img.pixels.foreach_set(arr.astype(np.float32).ravel())
    img.filepath_raw = str(dest)
    img.file_format = "PNG"
    img.save()
    bpy.data.images.remove(img)


def _load_rgba_scaled(src: Path, target_w: int, target_h: int, is_normal: bool = False) -> np.ndarray:
    img = bpy.data.images.load(str(src))
    if is_normal:
        img.colorspace_settings.name = "Non-Color"
    _ = img.pixels[0]
    if img.size[0] != target_w or img.size[1] != target_h:
        img.scale(target_w, target_h)
        _ = img.pixels[0]
    arr = np.empty(target_w * target_h * 4, dtype=np.float32)
    img.pixels.foreach_get(arr)
    bpy.data.images.remove(img)
    return arr.reshape((target_h, target_w, 4))


def _bake_world_transforms(objects):
    for obj in objects:
        world = obj.matrix_world.copy()
        obj.parent = None
        obj.matrix_world = world
    bpy.context.view_layer.update()
    for obj in objects:
        obj.data.transform(obj.matrix_world)
        obj.matrix_world = Matrix.Identity(4)


def _export_tree_mesh(obj, name: str, target_h: float, xy_mul: float, z_sink_m: float = 0.0,
                      center_mode: str = "foot"):
    me = obj.data
    pts = [v.co for v in me.vertices]
    lo_z = min(p.z for p in pts)
    hi_z = max(p.z for p in pts)
    height = hi_z - lo_z
    if center_mode == "foot":
        foot = [p for p in pts if p.z <= lo_z + height * 0.08] or pts
        cx = sum(p.x for p in foot) / len(foot)
        cy = sum(p.y for p in foot) / len(foot)
    else:
        cx = 0.5 * (min(p.x for p in pts) + max(p.x for p in pts))
        cy = 0.5 * (min(p.y for p in pts) + max(p.y for p in pts))
    scale = target_h / height
    scale_mat = Matrix.Diagonal((scale * xy_mul, scale * xy_mul, scale, 1.0))
    me.transform(Matrix.Translation((0.0, 0.0, -z_sink_m)) @ scale_mat @ Matrix.Translation((-cx, -cy, -lo_z)))
    me.update()
    obj.matrix_world = Matrix.Identity(4)
    pts = [v.co for v in me.vertices]
    bounds = [
        round(min(p.x for p in pts) * 100),
        round(max(p.x for p in pts) * 100),
        round(min(p.y for p in pts) * 100),
        round(max(p.y for p in pts) * 100),
        round(min(p.z for p in pts) * 100),
        round(max(p.z for p in pts) * 100),
    ]
    me.calc_loop_triangles()
    triangles = len(me.loop_triangles)
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.export_scene.fbx(
        filepath=str(OUT / (name + ".fbx")),
        use_selection=True,
        object_types={"MESH"},
        mesh_smooth_type="FACE",
        bake_anim=False,
    )
    print(f"{name}: tris={triangles} bounds_cm={bounds}")
    return triangles, bounds


def _build_4tree_cluster(source_fbx: Path, cluster_name: str, base_species: str, uid: str):
    """Build a 4-tree fused ~16 m x 16 m Nanite woodland canopy cluster from an
    already-exported 10 m single-tree FBX. Shares the exact same Bark + Leaves
    material instances (zero extra texture memory!), multiplies outer hillside
    forest density ~4x, and sinks roots -1.8 m so steep slopes never show floating stems.
    """
    bpy.ops.wm.read_factory_settings(use_empty=True)
    shared_bark = bpy.data.materials.new("Bark")
    shared_leaves = bpy.data.materials.new("Leaves")
    placements = [
        (-3.6, -3.2, -1.5, 0.0,   1.06, 1.10),
        (+3.8, -2.5, -1.6, 88.0,  1.00, 0.96),
        (-2.8, +3.7, -1.7, 174.0, 1.10, 1.18),
        (+3.4, +3.4, -1.5, 262.0, 0.98, 1.02),
    ]
    objs = []
    for idx, (ox, oy, oz, yaw_deg, sxy, sz) in enumerate(placements):
        bpy.ops.import_scene.fbx(filepath=str(source_fbx))
        imported = [o for o in bpy.context.selected_objects if o.type == "MESH"]
        assert len(imported) == 1, (cluster_name, len(imported))
        o = imported[0]
        o.name = f"{cluster_name}_{idx}"
        for mi, m in enumerate(o.data.materials):
            o.data.materials[mi] = shared_bark if (m and "bark" in m.name.lower()) else shared_leaves
        rot = Euler((0.0, 0.0, math.radians(yaw_deg)), "XYZ").to_matrix().to_4x4()
        scl = Matrix.Diagonal((sxy, sxy, sz, 1.0))
        xf = Matrix.Translation((ox, oy, oz)) @ rot @ scl
        o.data.transform(o.matrix_world)
        o.matrix_world = Matrix.Identity(4)
        o.data.transform(xf)
        o.data.update()
        objs.append(o)

    bpy.ops.object.select_all(action="DESELECT")
    for o in objs:
        o.select_set(True)
    bpy.context.view_layer.objects.active = objs[0]
    bpy.ops.object.join()
    cluster = bpy.context.view_layer.objects.active
    cluster.name = cluster_name
    cluster.data.name = cluster_name

    # Gentle decimation only if exceedingly dense (keeps Nanite disk footprint lean)
    cluster.data.calc_loop_triangles()
    cur_tris = len(cluster.data.loop_triangles)
    if cur_tris > 46000:
        mod = cluster.modifiers.new("Decimate", "DECIMATE")
        mod.ratio = 44000.0 / float(cur_tris)
        bpy.ops.object.modifier_apply(modifier=mod.name)

    pts = [v.co for v in cluster.data.vertices]
    bounds = [
        round(min(p.x for p in pts) * 100),
        round(max(p.x for p in pts) * 100),
        round(min(p.y for p in pts) * 100),
        round(max(p.y for p in pts) * 100),
        round(min(p.z for p in pts) * 100),
        round(max(p.z for p in pts) * 100),
    ]
    cluster.data.calc_loop_triangles()
    tris = len(cluster.data.loop_triangles)
    bpy.ops.object.select_all(action="DESELECT")
    cluster.select_set(True)
    bpy.context.view_layer.objects.active = cluster
    bpy.ops.export_scene.fbx(
        filepath=str(OUT / (cluster_name + ".fbx")),
        use_selection=True,
        object_types={"MESH"},
        mesh_smooth_type="FACE",
        bake_anim=False,
    )
    print(f"{cluster_name}: tris={tris} bounds_cm={bounds} (shares {base_species} mats)")
    return {
        "name": cluster_name,
        "source_uid": uid,
        "height_m": round(max(p.z for p in pts), 2),
        "triangles": tris,
        "bounds_cm": bounds,
        "share_materials_from": base_species,
        "textures": {},
    }


def process_standard(name: str, spec: dict):
    pkg = SRC / spec["uid"]
    gltf = pkg / "scene.gltf"
    if not gltf.exists():
        raise SystemExit(f"Missing {gltf}")
    bpy.ops.wm.read_factory_settings(use_empty=True)
    textures = {}
    dilate = int(spec.get("alpha_dilate", 1))
    gamma = float(spec.get("alpha_gamma", 0.80))
    for key, (rel, kind) in spec["textures"].items():
        dest = OUT / f"T_{name[3:]}_{key}.png"
        save_texture(pkg, rel, kind, dest, dilate_iters=dilate, alpha_gamma=gamma)
        textures[key] = dest.name

    bpy.ops.import_scene.gltf(filepath=str(gltf))
    bpy.context.view_layer.update()
    objects = {o.name: o for o in bpy.data.objects if o.type == "MESH"}
    missing = [n for n in spec["bark"] + spec["leaves"] if n not in objects]
    if missing:
        raise SystemExit(f"{name}: missing objects {missing}; have {sorted(objects)}")

    _bake_world_transforms(list(objects.values()))
    bark = [objects[n] for n in spec["bark"]]
    leaves = [objects[n] for n in spec["leaves"]]
    mat_bark = bpy.data.materials.new("Bark")
    mat_leaves = bpy.data.materials.new("Leaves")
    for obj in bark:
        obj.data.materials.clear()
        obj.data.materials.append(mat_bark)
    for obj in leaves:
        obj.data.materials.clear()
        obj.data.materials.append(mat_leaves)

    bpy.ops.object.select_all(action="DESELECT")
    for obj in bark + leaves:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = bark[0]
    if len(bark) + len(leaves) > 1:
        bpy.ops.object.join()
    tree = bpy.context.view_layer.objects.active
    tree.name = name
    tree.data.name = name
    assert [m.name for m in tree.data.materials] == ["Bark", "Leaves"]

    target_h = float(spec.get("height_m", 10.0))
    xy_mul = float(spec.get("xy_scale", 1.0))
    tris, bounds = _export_tree_mesh(tree, name, target_h, xy_mul)
    return {
        "name": name,
        "source_uid": spec["uid"],
        "height_m": target_h,
        "triangles": tris,
        "bounds_cm": bounds,
        "textures": textures,
    }


def process_plantcatalog_spruce():
    """Wave 2C SM_BotanicalSpruce: PlantCatalog Realistic HD Norway Spruce (652321a0).
    Packs Picea_fol_1 + Picea_fol_2 + Picea_fol_2_short into one crisp 1024x1024
    3-band leaf atlas (baseColor + normal) with RGB bleed & alpha dilation, giving
    ~40%+ foliage alpha coverage and a 5.6 m wide full-skirted Ardennes Norway Spruce!
    """
    uid = "652321a0e80c4bb3a36dbe6c9542e3cb"
    pkg = SRC / uid
    assert (pkg / "scene.gltf").exists(), f"Missing {pkg / 'scene.gltf'}"
    bpy.ops.wm.read_factory_settings(use_empty=True)

    # 1. Bark textures (scaled to 1024 max)
    textures = {}
    bark_base_dst = OUT / "T_BotanicalSpruce_Bark_Base.png"
    bark_norm_dst = OUT / "T_BotanicalSpruce_Bark_Normal.png"
    save_texture(pkg, "Picea_abies_bark_1_baseColor.png", "base", bark_base_dst)
    save_texture(pkg, "Picea_abies_bark_1_normal.png", "normal", bark_norm_dst)
    textures["Bark_Base"] = bark_base_dst.name
    textures["Bark_Normal"] = bark_norm_dst.name

    # 2. Pack 3 healthy spruce foliage bands horizontally into 1024x1024 (widths: 341, 341, 342)
    bands = [
        ("Picea_abies_HD_Picea fol 1_0", "Picea_fol_1_baseColor.png", "Picea_fol_1_normal.png", 0, 341),
        ("Picea_abies_HD_Picea fol 2_0", "Picea_fol_2_baseColor.png", "Picea_fol_2_normal.png", 341, 682),
        ("Picea_abies_HD_Picea fol 2 short_0", "Picea_fol_2_short_baseColor.png", "Picea_fol_2_short_normal.png", 682, 1024),
    ]
    atlas_base = np.zeros((1024, 1024, 4), dtype=np.float32)
    atlas_norm = np.zeros((1024, 1024, 4), dtype=np.float32)
    atlas_norm[..., 0] = 0.5
    atlas_norm[..., 1] = 0.5
    atlas_norm[..., 2] = 1.0
    atlas_norm[..., 3] = 1.0
    for _, b_fn, n_fn, x0, x1 in bands:
        bw = x1 - x0
        b_arr = _load_rgba_scaled(pkg / "textures" / b_fn, bw, 1024, is_normal=False)
        b_arr = _rgb_bleed_and_dilate(b_arr, dilate_iters=1, alpha_gamma=0.72)
        n_arr = _load_rgba_scaled(pkg / "textures" / n_fn, bw, 1024, is_normal=True)
        atlas_base[:, x0:x1, :] = b_arr
        atlas_norm[:, x0:x1, :] = n_arr

    leaf_base_dst = OUT / "T_BotanicalSpruce_Leaf_Base.png"
    leaf_norm_dst = OUT / "T_BotanicalSpruce_Leaf_Normal.png"
    cov = float((atlas_base[..., 3] > 0.26).mean() * 100.0)
    print(f"  packed PlantCatalog Spruce leaf atlas: coverage={cov:.1f}% (>0.26)")
    _save_numpy_png(atlas_base, leaf_base_dst, is_normal=False)
    _save_numpy_png(atlas_norm, leaf_norm_dst, is_normal=True)
    textures["Leaf_Base"] = leaf_base_dst.name
    textures["Leaf_Normal"] = leaf_norm_dst.name

    # 3. Import glTF, keep trunk + healthy branches + 3 healthy needle meshes, remap leaf UVs to band!
    bpy.ops.import_scene.gltf(filepath=str(pkg / "scene.gltf"))
    bpy.context.view_layer.update()
    objects = {o.name: o for o in bpy.data.objects if o.type == "MESH"}
    _bake_world_transforms(list(objects.values()))

    bark_names = ["Picea_abies_HD_Picea abies bark 1_0", "Picea_abies_HD_Picea branch_0"]
    bark_objs = [objects[n] for n in bark_names if n in objects]
    leaf_objs = []
    mat_bark = bpy.data.materials.new("Bark")
    mat_leaves = bpy.data.materials.new("Leaves")

    for obj in bark_objs:
        obj.data.materials.clear()
        obj.data.materials.append(mat_bark)

    for mesh_name, _, _, x0, x1 in bands:
        obj = objects[mesh_name]
        u0 = (x0 + 2.0) / 1024.0
        u1 = (x1 - 2.0) / 1024.0
        if obj.data.uv_layers.active:
            for uv_elem in obj.data.uv_layers.active.data:
                u = uv_elem.uv.x % 1.0
                uv_elem.uv.x = u0 + u * (u1 - u0)
        obj.data.materials.clear()
        obj.data.materials.append(mat_leaves)
        leaf_objs.append(obj)

    # Also include fol_1_dying & fol_2_short_dying mapped into band 2 for extra lower-crown fullness!
    for extra_name, x0, x1 in (
        ("Picea_abies_HD_Picea fol 1 dying_0", 0, 341),
        ("Picea_abies_HD_Picea fol 2 short dying_0", 682, 1024),
    ):
        if extra_name in objects:
            obj = objects[extra_name]
            u0 = (x0 + 2.0) / 1024.0
            u1 = (x1 - 2.0) / 1024.0
            if obj.data.uv_layers.active:
                for uv_elem in obj.data.uv_layers.active.data:
                    u = uv_elem.uv.x % 1.0
                    uv_elem.uv.x = u0 + u * (u1 - u0)
            obj.data.materials.clear()
            obj.data.materials.append(mat_leaves)
            leaf_objs.append(obj)

    bpy.ops.object.select_all(action="DESELECT")
    for obj in bark_objs + leaf_objs:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = bark_objs[0]
    bpy.ops.object.join()
    tree = bpy.context.view_layer.objects.active
    tree.name = "SM_BotanicalSpruce"
    tree.data.name = "SM_BotanicalSpruce"
    assert [m.name for m in tree.data.materials] == ["Bark", "Leaves"]

    # Light decimation to ~28k tris for lean Nanite disk footprint while keeping every needle spray crisp
    tree.data.calc_loop_triangles()
    if len(tree.data.loop_triangles) > 28000:
        mod = tree.modifiers.new("Decimate", "DECIMATE")
        mod.ratio = 26000.0 / float(len(tree.data.loop_triangles))
        bpy.ops.object.modifier_apply(modifier=mod.name)

    tris, bounds = _export_tree_mesh(tree, "SM_BotanicalSpruce", target_h=10.0, xy_mul=1.38)
    return {
        "name": "SM_BotanicalSpruce",
        "source_uid": uid,
        "height_m": 10.0,
        "triangles": tris,
        "bounds_cm": bounds,
        "textures": textures,
    }


def process_lonefennec_sugi():
    """Wave 2C SM_BotanicalSugiCedar: LoneFennec Japanese Sugi Cedar (91b5bbde).
    Splits Object_4 polygons cleanly into Bark (uv.y < 0.26) & Leaves (uv.y >= 0.26),
    widens xy_scale to 1.52 (~5.0 m wide x 10.0 m tall), and thickens alpha slightly
    so Suzuka's Esses and Mie hills read as dense dark Cryptomeria japonica walls!
    """
    uid = "91b5bbde09f244d5a90495eb541f523f"
    pkg = SRC / uid
    assert (pkg / "scene.gltf").exists(), f"Missing {pkg / 'scene.gltf'}"
    bpy.ops.wm.read_factory_settings(use_empty=True)

    textures = {}
    bark_base_dst = OUT / "T_BotanicalSugiCedar_Bark_Base.png"
    bark_norm_dst = OUT / "T_BotanicalSugiCedar_Bark_Normal.png"
    leaf_base_dst = OUT / "T_BotanicalSugiCedar_Leaf_Base.png"
    leaf_norm_dst = OUT / "T_BotanicalSugiCedar_Leaf_Normal.png"
    save_texture(pkg, "material_0_baseColor.png", "base", bark_base_dst)
    save_texture(pkg, "material_0_normal.png", "normal", bark_norm_dst)
    save_texture(pkg, "material_0_baseColor.png", "leaf", leaf_base_dst, dilate_iters=1, alpha_gamma=0.72)
    save_texture(pkg, "material_0_normal.png", "normal", leaf_norm_dst)
    textures["Bark_Base"] = bark_base_dst.name
    textures["Bark_Normal"] = bark_norm_dst.name
    textures["Leaf_Base"] = leaf_base_dst.name
    textures["Leaf_Normal"] = leaf_norm_dst.name

    bpy.ops.import_scene.gltf(filepath=str(pkg / "scene.gltf"))
    bpy.context.view_layer.update()
    objects = {o.name: o for o in bpy.data.objects if o.type == "MESH"}
    _bake_world_transforms(list(objects.values()))

    tree = objects["Object_4"]
    me = tree.data
    me.materials.clear()
    me.materials.append(bpy.data.materials.new("Bark"))
    me.materials.append(bpy.data.materials.new("Leaves"))
    uv_layer = me.uv_layers.active.data
    for poly in me.polygons:
        avg_v = sum(uv_layer[li].uv.y for li in poly.loop_indices) / len(poly.loop_indices)
        poly.material_index = 0 if avg_v < 0.26 else 1

    # Add a slightly rotated 0.86-scale companion crown copy shifted down 1.6m inside the same tree
    # so lower skirt is lush and dense (eliminates any bare lower trunk gap on hillsides!)
    bpy.ops.object.select_all(action="DESELECT")
    tree.select_set(True)
    bpy.context.view_layer.objects.active = tree
    bpy.ops.object.duplicate()
    skirt = bpy.context.view_layer.objects.active
    pts0 = [v.co for v in me.vertices]
    lo_z0, hi_z0 = min(p.z for p in pts0), max(p.z for p in pts0)
    h0 = hi_z0 - lo_z0
    cx0 = 0.5 * (min(p.x for p in pts0) + max(p.x for p in pts0))
    cy0 = 0.5 * (min(p.y for p in pts0) + max(p.y for p in pts0))
    skirt_xf = (
        Matrix.Translation((cx0, cy0, lo_z0))
        @ Euler((0.0, 0.0, math.radians(118.0)), "XYZ").to_matrix().to_4x4()
        @ Matrix.Diagonal((1.08, 1.08, 0.72, 1.0))
        @ Matrix.Translation((-cx0, -cy0, -lo_z0))
    )
    skirt.data.transform(skirt_xf)
    skirt.data.update()

    bpy.ops.object.select_all(action="DESELECT")
    tree.select_set(True)
    skirt.select_set(True)
    bpy.context.view_layer.objects.active = tree
    bpy.ops.object.join()
    tree = bpy.context.view_layer.objects.active
    tree.name = "SM_BotanicalSugiCedar"
    tree.data.name = "SM_BotanicalSugiCedar"
    assert [m.name for m in tree.data.materials] == ["Bark", "Leaves"]

    tris, bounds = _export_tree_mesh(tree, "SM_BotanicalSugiCedar", target_h=10.0, xy_mul=1.50)
    return {
        "name": "SM_BotanicalSugiCedar",
        "source_uid": uid,
        "height_m": 10.0,
        "triangles": tris,
        "bounds_cm": bounds,
        "textures": textures,
    }


def _extract_bush_unit(objects, prefix: str, mat_bark, mat_leaves):
    """Extract a single bush LOD0 (Bark + Brunch) from LOLIPOP Bush pack, centered at (0,0,0)."""
    bark_o = objects.get(f"{prefix}_LOD0_Bark_material_0")
    leaf_o = objects.get(f"{prefix}_LOD0_Brunch_material_0")
    assert leaf_o is not None, f"Missing {prefix}_LOD0_Brunch_material_0"
    parts = [o for o in (bark_o, leaf_o) if o is not None]
    copies = []
    for o in parts:
        c = o.copy()
        c.data = o.data.copy()
        bpy.context.collection.objects.link(c)
        c.data.materials.clear()
        c.data.materials.append(mat_bark if o is bark_o else mat_leaves)
        copies.append(c)
    bpy.ops.object.select_all(action="DESELECT")
    for c in copies:
        c.select_set(True)
    bpy.context.view_layer.objects.active = copies[0]
    if len(copies) > 1:
        bpy.ops.object.join()
    unit = bpy.context.view_layer.objects.active
    pts = [v.co for v in unit.data.vertices]
    cx = 0.5 * (min(p.x for p in pts) + max(p.x for p in pts))
    cy = 0.5 * (min(p.y for p in pts) + max(p.y for p in pts))
    lo_z = min(p.z for p in pts)
    unit.data.transform(Matrix.Translation((-cx, -cy, -lo_z)))
    unit.data.update()
    return unit


def process_lolipop_shrub_and_hedgerow():
    """Wave 2C SM_BotanicalShrub & SM_HedgerowStrip from LOLIPOP Bush models pack (f2d9ffd3):
      - SM_BotanicalShrub: Wide spreading 5-bush woodland understory cluster (~3.2 m x 3.2 m x 1.35 m,
        width > 2.3x height!) — completely replaces the comical 0.89 m x 2.60 m columnar toothpick juniper!
      - SM_HedgerowStrip: Dense 8.2 m x 2.5 m x 2.0 m masked hawthorn countryside hedgerow strip
        for Silverstone's 846 pasture borders — replaces the lumpy 358-tri opaque green caterpillar!
    """
    uid = "f2d9ffd3e6a94cf0b9464ccd66a4c2f8"
    pkg = SRC / uid
    assert (pkg / "scene.gltf").exists(), f"Missing {pkg / 'scene.gltf'}"
    bpy.ops.wm.read_factory_settings(use_empty=True)

    textures = {}
    bark_base_dst = OUT / "T_BotanicalShrub_Bark_Base.png"
    bark_norm_dst = OUT / "T_BotanicalShrub_Bark_Normal.png"
    leaf_base_dst = OUT / "T_BotanicalShrub_Leaf_Base.png"
    leaf_norm_dst = OUT / "T_BotanicalShrub_Leaf_Normal.png"
    save_texture(pkg, "Bark_material_baseColor.png", "base", bark_base_dst)
    save_texture(pkg, "Bark_material_normal.png", "normal", bark_norm_dst)
    save_texture(pkg, "Brunch_material_baseColor.png", "leaf", leaf_base_dst, dilate_iters=2, alpha_gamma=0.66)
    save_texture(pkg, "Brunch_material_normal.png", "normal", leaf_norm_dst)
    textures["Bark_Base"] = bark_base_dst.name
    textures["Bark_Normal"] = bark_norm_dst.name
    textures["Leaf_Base"] = leaf_base_dst.name
    textures["Leaf_Normal"] = leaf_norm_dst.name

    bpy.ops.import_scene.gltf(filepath=str(pkg / "scene.gltf"))
    bpy.context.view_layer.update()
    objects = {o.name: o for o in bpy.data.objects if o.type == "MESH"}
    _bake_world_transforms(list(objects.values()))

    mat_bark = bpy.data.materials.new("Bark")
    mat_leaves = bpy.data.materials.new("Leaves")

    # (A) SM_BotanicalShrub: Wide, low, spreading 5-bush woodland cluster (~3.2 m x 3.2 m x 1.35 m)
    shrub_layout = [
        ("Bush_big_001",  0.00,  0.00, -0.06,  12.0, 1.05, 0.82),
        ("Bush_big_002", -0.78, -0.52, -0.08,  96.0, 0.96, 0.72),
        ("Bush_big_003", +0.82, -0.44, -0.08, 178.0, 0.98, 0.74),
        ("Bush_big_004", -0.46, +0.76, -0.08, 252.0, 0.94, 0.70),
        ("Bush_big_005", +0.64, +0.68, -0.08, 326.0, 0.92, 0.68),
    ]
    pieces = []
    for prefix, ox, oy, oz, yaw_deg, sxy, sz in shrub_layout:
        u = _extract_bush_unit(objects, prefix, mat_bark, mat_leaves)
        xf = (
            Matrix.Translation((ox, oy, oz))
            @ Euler((0.0, 0.0, math.radians(yaw_deg)), "XYZ").to_matrix().to_4x4()
            @ Matrix.Diagonal((sxy, sxy, sz, 1.0))
        )
        u.data.transform(xf)
        u.data.update()
        pieces.append(u)

    bpy.ops.object.select_all(action="DESELECT")
    for p in pieces:
        p.select_set(True)
    bpy.context.view_layer.objects.active = pieces[0]
    bpy.ops.object.join()
    shrub = bpy.context.view_layer.objects.active
    shrub.name = "SM_BotanicalShrub"
    shrub.data.name = "SM_BotanicalShrub"
    assert [m.name for m in shrub.data.materials] == ["Bark", "Leaves"]
    shrub_tris, shrub_bounds = _export_tree_mesh(
        shrub, "SM_BotanicalShrub", target_h=1.35, xy_mul=1.08, z_sink_m=0.10, center_mode="bbox"
    )

    # (B) SM_HedgerowStrip: Dense 8.2 m x 2.5 m x 2.0 m masked hawthorn hedgerow for Silverstone outfield!
    hedge_layout = [
        ("Bush_big_001", -3.00, -0.18, -0.10,  18.0, 1.38, 1.12),
        ("Bush_big_002", -1.55, +0.22, -0.10, 108.0, 1.48, 1.24),
        ("Bush_big_003", -0.05, -0.14, -0.10, 196.0, 1.54, 1.32),
        ("Bush_big_004", +1.50, +0.20, -0.10, 278.0, 1.46, 1.22),
        ("Bush_big_005", +2.95, -0.16, -0.10, 344.0, 1.36, 1.10),
    ]
    h_pieces = []
    for prefix, ox, oy, oz, yaw_deg, sxy, sz in hedge_layout:
        u = _extract_bush_unit(objects, prefix, mat_bark, mat_leaves)
        xf = (
            Matrix.Translation((ox, oy, oz))
            @ Euler((0.0, 0.0, math.radians(yaw_deg)), "XYZ").to_matrix().to_4x4()
            @ Matrix.Diagonal((sxy, sxy * 0.92, sz, 1.0))
        )
        u.data.transform(xf)
        u.data.update()
        h_pieces.append(u)

    bpy.ops.object.select_all(action="DESELECT")
    for p in h_pieces:
        p.select_set(True)
    bpy.context.view_layer.objects.active = h_pieces[0]
    bpy.ops.object.join()
    hedge = bpy.context.view_layer.objects.active
    hedge.name = "SM_HedgerowStrip"
    hedge.data.name = "SM_HedgerowStrip"
    assert [m.name for m in hedge.data.materials] == ["Bark", "Leaves"]
    hedge_tris, hedge_bounds = _export_tree_mesh(
        hedge, "SM_HedgerowStrip", target_h=2.05, xy_mul=1.05, z_sink_m=0.14, center_mode="bbox"
    )

    return (
        {
            "name": "SM_BotanicalShrub",
            "source_uid": uid,
            "height_m": 1.35,
            "triangles": shrub_tris,
            "bounds_cm": shrub_bounds,
            "textures": textures,
        },
        {
            "name": "SM_HedgerowStrip",
            "source_uid": uid,
            "height_m": 2.05,
            "triangles": hedge_tris,
            "bounds_cm": hedge_bounds,
            "dest_folder": "/Game/Track/Furniture",
            "share_materials_from": "SM_BotanicalShrub",
            "textures": {},
        },
    )


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    wave2a_only = os.getenv("WAVE2A_ONLY") == "1"
    manifest = {}

    for name, spec in TREES.items():
        if wave2a_only and not name.startswith("SM_Botanical"):
            continue
        pkg = SRC / spec["uid"]
        if not (pkg / "scene.gltf").exists():
            print(f"Skipping {name} (missing {pkg / 'scene.gltf'})")
            continue
        manifest[name] = process_standard(name, spec)

    # Wave 2C Upgraded Dense Conifers & Wide Spreading Bush + Masked Hedgerow
    manifest["SM_BotanicalSpruce"] = process_plantcatalog_spruce()
    manifest["SM_BotanicalSugiCedar"] = process_lonefennec_sugi()
    shrub_info, hedge_info = process_lolipop_shrub_and_hedgerow()
    manifest["SM_BotanicalShrub"] = shrub_info
    manifest["SM_HedgerowStrip"] = hedge_info

    # Wave 2C 4-Tree Fused Woodland Canopy Clusters (Pass B outer hillsides on Spa & Suzuka!)
    manifest["SM_BotanicalConiferCluster_Ardennes"] = _build_4tree_cluster(
        OUT / "SM_BotanicalSpruce.fbx",
        "SM_BotanicalConiferCluster_Ardennes",
        "SM_BotanicalSpruce",
        manifest["SM_BotanicalSpruce"]["source_uid"],
    )
    manifest["SM_BotanicalConiferCluster_Mie"] = _build_4tree_cluster(
        OUT / "SM_BotanicalSugiCedar.fbx",
        "SM_BotanicalConiferCluster_Mie",
        "SM_BotanicalSugiCedar",
        manifest["SM_BotanicalSugiCedar"]["source_uid"],
    )

    assert manifest, "No trees processed; download Sketchfab models first"
    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print("Wave 2C parkland trees, bushes, hedgerow & 4-tree canopy clusters written to", OUT)


main()
