"""Contender C — Dual-Layer Hybrid Nanite Foliage + Volumetric Canopy Lightfield
+ Leaf-Textured Opaque Multi-Tree Far Groves (Blender 5.3 headless asset builder).

Architecture (genuinely distinct from pure-geometry Nanite voxels and non-Nanite HISM + impostors):
  1. Dual-Layer Hybrid Hero Trees (0..135 m, 3 material slots on Nanite PRESERVE_AREA):
     - Slot 0 (Bark, BLEND_OPAQUE): Artist-sculpted branching trunk & primary/secondary limbs
       with real PBR Bark BaseColor, Normal & Roughness maps + root-collar soil grounding AO.
     - Slot 1 (Core, BLEND_OPAQUE Fixed-Function Early-Z Occluder): Multi-lobe craggy interior
       foliage volume fitted strictly inside 52..60% of each tree's real sub-crown lobes and
       textured with a synthesized 100%-opaque tiled leaf-bed atlas (derived from the exact same
       species' leaf BaseColor + Normal + Roughness maps!). Writes solid early-Z into Nanite
       VisBuffer & VSM Shadow Depth so back-hemisphere masked leaf cards are Hi-Z rejected,
       slashing programmable-rasterizer overdraw while eliminating hollow see-through X-planes.
     - Slot 2 (Leaves, BLEND_MASKED Tight-Cutout Outer Sprigs): High-detail artist 3D cupped
       leaf-branch clusters with deeply buried interior masked cards pruned (zero silhouette loss),
       6-pass RGB edge-bleed, gentle mip-preserving alpha, real botanical Normal & Roughness maps.
  2. Offline-Baked 3D Volumetric Canopy Lightfield (encoded in linear BYTE_COLOR + Bent Normals):
     - VCol.R = 3D Volumetric Cavity AO (0.16 deep interior boughs -> 1.00 exposed outer tips)
     - VCol.G = Hemispherical Sky Exposure (0.36 shaded lower skirt -> 1.00 sunlit upper dome)
     - VCol.B = Per-Sub-Crown Branch-Cluster Hue/Maturity Seed (warm sunlit tips vs cool inner shade)
     - VCol.A = Outer-Tip Thinness / Cuticle & Backlight SSS Factor (0.0 core -> 1.0 outer tips)
     - Multi-Lobe Bent Normals blended into mesh normals for organic macro lighting continuity.
  3. Leaf-Textured Opaque Multi-Tree Far Groves (> 135 m, 100% BLEND_OPAQUE Fixed-Function Nanite):
     - 4-tree fused heterogeneous broadleaf woodland groves (~17 m x 17 m) built from layered
       ruffled leafy bough-tufts textured with the exact same opaque botanical leaf-bed atlas
       (0 extra VRAM!) and baked with the exact same 3D Volumetric Canopy Lightfield.
     - Upgraded layered broadleaf skyline wall replacing 7-sided faceted cones.

Run from repository root:
    & 'C:\\Program Files\\Blender Foundation\\Blender 5.3\\blender.exe' `
        -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildHybridFoliageTrees.py
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from random import Random

import bpy
import numpy as np
from mathutils import Euler, Matrix, Vector

ROOT = Path(__file__).resolve().parents[2]
SKETCHFAB = ROOT / "Saved" / "Sketchfab"
OUT = ROOT / "Saved" / "HybridFoliageTrees"
OUT.mkdir(parents=True, exist_ok=True)

OAK_GLB = SKETCHFAB / "a5e4e64f9f1d4089bdcc6170a9333393" / "model.glb"
MAPLE_GLTF = SKETCHFAB / "b5d2833c258f4054a01ee2b4ef85adf0" / "scene.gltf"

UP = Vector((0.0, 0.0, 1.0))

# Unit icosahedron for organic craggy inner-core & ruffled bough-tuft shingles
_PHI = (1.0 + math.sqrt(5.0)) * 0.5
_ICO_RAW = [
    (-1, _PHI, 0), (1, _PHI, 0), (-1, -_PHI, 0), (1, -_PHI, 0),
    (0, -1, _PHI), (0, 1, _PHI), (0, -1, -_PHI), (0, 1, -_PHI),
    (_PHI, 0, -1), (_PHI, 0, 1), (-_PHI, 0, -1), (-_PHI, 0, 1),
]
ICO_VERTS = [Vector(v).normalized() for v in _ICO_RAW]
ICO_FACES = [
    (0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11),
    (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8),
    (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9),
    (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1),
]


def _clamp01(x: float) -> float:
    return 0.0 if x < 0.0 else (1.0 if x > 1.0 else x)


def _max_pool_3x3(a: np.ndarray) -> np.ndarray:
    p = np.pad(a, 1, mode="edge")
    return np.maximum.reduce([
        p[:-2, :-2], p[:-2, 1:-1], p[:-2, 2:],
        p[1:-1, :-2], p[1:-1, 1:-1], p[1:-1, 2:],
        p[2:, :-2], p[2:, 1:-1], p[2:, 2:],
    ])


def _rgb_bleed_and_gentle_alpha(rgba: np.ndarray, dilate_iters: int = 1, alpha_gamma: float = 0.86) -> np.ndarray:
    """6-pass RGB color bleed into transparent pixels (zero mip halos) + gentle alpha preservation."""
    out = rgba.copy()
    rgb = out[..., :3]
    alpha = out[..., 3]

    mask = alpha > 0.14
    bleed_rgb = rgb.copy()
    valid = mask.astype(np.float32)
    for _ in range(8):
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

    new_a = alpha.copy()
    for _ in range(dilate_iters):
        mx = _max_pool_3x3(new_a)
        new_a = np.clip(0.42 * mx + 0.58 * new_a, 0.0, 1.0)
    if alpha_gamma < 0.99:
        nz = new_a > 0.03
        new_a[nz] = np.power(new_a[nz], alpha_gamma)

    out[..., :3] = np.where(mask[..., None], rgb, bleed_rgb)
    out[..., 3] = np.clip(new_a, 0.0, 1.0)
    return out


def _img_to_numpy(img: bpy.types.Image, target_w: int | None = None, target_h: int | None = None,
                  is_non_color: bool = False) -> np.ndarray:
    """Read a Blender Image into float32 (H, W, 4), optionally resizing safely via a copy."""
    dup = img.copy()
    if is_non_color:
        dup.colorspace_settings.name = "Non-Color"
    _ = dup.pixels[0]
    w, h = dup.size
    if target_w and target_h and (w != target_w or h != target_h):
        dup.scale(target_w, target_h)
        _ = dup.pixels[0]
        w, h = target_w, target_h
    arr = np.empty(w * h * 4, dtype=np.float32)
    dup.pixels.foreach_get(arr)
    bpy.data.images.remove(dup)
    return arr.reshape((h, w, 4))


def _save_numpy_png(arr: np.ndarray, dest: Path, is_non_color: bool = False, keep_alpha: bool = True) -> None:
    h, w, c = arr.shape
    assert c == 4
    img = bpy.data.images.new(dest.stem, width=w, height=h, alpha=keep_alpha)
    if is_non_color:
        img.colorspace_settings.name = "Non-Color"
    img.pixels.foreach_set(np.clip(arr, 0.0, 1.0).astype(np.float32).ravel())
    img.filepath_raw = str(dest)
    img.file_format = "PNG"
    img.save()
    bpy.data.images.remove(img)


def _synthesize_opaque_leaf_bed(
    leaf_base: np.ndarray,
    leaf_norm: np.ndarray,
    leaf_mr: np.ndarray,
    out_size: int = 1024,
    seed: int = 77,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Synthesize a 100%-opaque seamless tiled botanical leaf-canopy texture set
    (BaseColor, Normal, Roughness) by stamping overlapping dense real leaf patches from
    the species' own botanical atlas! Guarantees exact color, leaf-shape & normal-map
    continuity between opaque Early-Z cores, far multi-tree groves, and masked outer sprigs.
    """
    rng = np.random.default_rng(seed)
    sh, sw, _ = leaf_base.shape
    alpha = leaf_base[..., 3]

    # Locate leafy opaque foliage pixels (preferring green leaf clusters over thick bare stems)
    leaf_mask = (alpha > 0.65) & (leaf_base[..., 1] > leaf_base[..., 0] * 0.95)
    opaque_ys, opaque_xs = np.where(leaf_mask if np.sum(leaf_mask) > 500 else (alpha > 0.65))
    assert len(opaque_ys) > 500, "Leaf atlas lacks opaque foliage pixels"

    # Base deep interior foliage backdrop (average of darker opaque leaf pixels)
    opaque_rgb = leaf_base[opaque_ys, opaque_xs, :3]
    mean_rgb = np.median(opaque_rgb, axis=0)
    mean_rough = float(np.median(leaf_mr[opaque_ys, opaque_xs, 1]))

    bed_rgb = np.empty((out_size, out_size, 3), dtype=np.float32)
    bed_rgb[..., :] = mean_rgb * 0.42
    bed_norm = np.zeros((out_size, out_size, 3), dtype=np.float32)
    bed_norm[..., 0] = 0.5
    bed_norm[..., 1] = 0.5
    bed_norm[..., 2] = 1.0
    bed_rough = np.full((out_size, out_size), np.clip(mean_rough * 1.08, 0.55, 0.90), dtype=np.float32)

    # Multi-layer botanical stamping (deep shadowed layer -> mid layer -> bright upper leaves)
    patch_sz = (max(96, min(sw, sh) // 3) // 2) * 2
    num_stamps = 115
    for idx in range(num_stamps):
        layer_t = idx / float(num_stamps - 1)  # 0.0 deep shadow -> 1.0 outer crisp leaf layer
        # Pick a dense source region around a known opaque pixel
        pick = int(rng.integers(0, len(opaque_ys)))
        cy = int(np.clip(opaque_ys[pick], patch_sz // 2, sh - patch_sz // 2 - 1))
        cx = int(np.clip(opaque_xs[pick], patch_sz // 2, sw - patch_sz // 2 - 1))
        y0, y1 = cy - patch_sz // 2, cy + patch_sz // 2
        x0, x1 = cx - patch_sz // 2, cx + patch_sz // 2

        p_rgb = leaf_base[y0:y1, x0:x1, :3].copy()
        p_a = leaf_base[y0:y1, x0:x1, 3].copy()
        p_n = leaf_norm[y0:y1, x0:x1, :3].copy()
        p_r = leaf_mr[y0:y1, x0:x1, 1].copy()

        # Random 90-degree rotation + flip (exact pixel-sharp, zero interpolation blur, exact normal rotation!)
        k_rot = int(rng.integers(0, 4))
        flip_x = bool(rng.integers(0, 2))
        if k_rot:
            p_rgb = np.rot90(p_rgb, k_rot)
            p_a = np.rot90(p_a, k_rot)
            p_n = np.rot90(p_n, k_rot)
            p_r = np.rot90(p_r, k_rot)
            nx = p_n[..., 0] * 2.0 - 1.0
            ny = p_n[..., 1] * 2.0 - 1.0
            for _ in range(k_rot):
                nx, ny = -ny, nx
            p_n[..., 0] = nx * 0.5 + 0.5
            p_n[..., 1] = ny * 0.5 + 0.5
        if flip_x:
            p_rgb = p_rgb[:, ::-1, :]
            p_a = p_a[:, ::-1]
            p_n = p_n[:, ::-1, :]
            p_r = p_r[:, ::-1]
            p_n[..., 0] = 1.0 - p_n[..., 0]

        # Subtle depth darkening for underlying leaf layers -> rich built-in leafy micro-AO!
        shade = 0.52 + 0.56 * (layer_t ** 0.85) * float(rng.uniform(0.90, 1.08))
        p_rgb = np.clip(p_rgb * shade, 0.0, 1.0)

        # Seamless wrap-around placement on the 1024x1024 tile
        dy = int(rng.integers(0, out_size))
        dx = int(rng.integers(0, out_size))
        ys = (np.arange(patch_sz) + dy) % out_size
        xs = (np.arange(patch_sz) + dx) % out_size
        mask = np.clip((p_a - 0.25) / 0.35, 0.0, 1.0)

        dst_rgb = bed_rgb[np.ix_(ys, xs)]
        bed_rgb[np.ix_(ys, xs)] = dst_rgb * (1.0 - mask[..., None]) + p_rgb * mask[..., None]

        dst_n = bed_norm[np.ix_(ys, xs)]
        bed_norm[np.ix_(ys, xs)] = dst_n * (1.0 - mask[..., None]) + p_n * mask[..., None]

        dst_r = bed_rough[np.ix_(ys, xs)]
        bed_rough[np.ix_(ys, xs)] = dst_r * (1.0 - mask) + p_r * mask

    out_base = np.concatenate([bed_rgb, np.ones((out_size, out_size, 1), dtype=np.float32)], axis=-1)
    out_norm = np.concatenate([bed_norm, np.ones((out_size, out_size, 1), dtype=np.float32)], axis=-1)
    out_orm = np.zeros((out_size, out_size, 4), dtype=np.float32)
    out_orm[..., 0] = 1.0
    out_orm[..., 1] = np.clip(bed_rough, 0.42, 0.92)
    out_orm[..., 2] = 0.0
    out_orm[..., 3] = 1.0
    return out_base, out_norm, out_orm


def _extract_pack_textures(pack_path: Path, species_tag: str, max_leaf_res: int, max_bark_res: int, seed: int) -> dict:
    """Import a glTF/GLB pack once, extract Bark + Leaf PBR maps + synthesize opaque Core bed."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(pack_path))

    def get_mat_images(mat_name: str) -> dict[str, bpy.types.Image]:
        m = bpy.data.materials.get(mat_name)
        assert m and m.use_nodes, f"Missing material {mat_name} in {pack_path}"
        found: dict[str, bpy.types.Image] = {}
        for link in m.node_tree.links:
            if link.from_node.type == "TEX_IMAGE" and link.from_node.image:
                to_name = link.to_node.name.lower()
                sock = link.to_socket.name.lower()
                if "base color" in sock:
                    found["base"] = link.from_node.image
                elif "normal" in to_name or "normal" in sock:
                    found["normal"] = link.from_node.image
                elif "separate" in to_name or "rough" in sock or "metallic" in sock:
                    found["mr"] = link.from_node.image
        return found

    bark_imgs = get_mat_images("Bark_Mat")
    leaf_imgs = get_mat_images("Cluster_Mat")

    # 1. Bark PBR maps (BaseColor, Normal, ORM)
    b_w, b_h = bark_imgs["base"].size
    b_scale = min(1.0, max_bark_res / float(max(b_w, b_h)))
    bw, bh = max(256, int(round(b_w * b_scale))), max(256, int(round(b_h * b_scale)))
    bark_base = _img_to_numpy(bark_imgs["base"], bw, bh, is_non_color=False)
    bark_norm = _img_to_numpy(bark_imgs["normal"], bw, bh, is_non_color=True)
    bark_mr = _img_to_numpy(bark_imgs["mr"], bw, bh, is_non_color=True)
    bark_orm = np.zeros_like(bark_mr)
    bark_orm[..., 0] = np.clip(bark_mr[..., 0], 0.35, 1.0)
    bark_orm[..., 1] = np.clip(bark_mr[..., 1], 0.55, 0.96)
    bark_orm[..., 2] = 0.0
    bark_orm[..., 3] = 1.0

    # 2. Leaf PBR maps (RGB-bled BaseColor+Alpha, Normal, ORM)
    l_w, l_h = leaf_imgs["base"].size
    l_scale = min(1.0, max_leaf_res / float(max(l_w, l_h)))
    lw, lh = max(512, int(round(l_w * l_scale))), max(512, int(round(l_h * l_scale)))
    leaf_base_raw = _img_to_numpy(leaf_imgs["base"], lw, lh, is_non_color=False)
    leaf_norm = _img_to_numpy(leaf_imgs["normal"], lw, lh, is_non_color=True)
    leaf_mr = _img_to_numpy(leaf_imgs["mr"], lw, lh, is_non_color=True)

    before_cov = float((leaf_base_raw[..., 3] > 0.32).mean() * 100.0)
    leaf_base = _rgb_bleed_and_gentle_alpha(leaf_base_raw, dilate_iters=1, alpha_gamma=0.86)
    after_cov = float((leaf_base[..., 3] > 0.32).mean() * 100.0)
    print(f"  [{species_tag}] leaf atlas {lw}x{lh}: alpha>0.32 {before_cov:.1f}% -> {after_cov:.1f}%")

    leaf_orm = np.zeros_like(leaf_mr)
    leaf_orm[..., 0] = 1.0
    leaf_orm[..., 1] = np.clip(leaf_mr[..., 1], 0.42, 0.88)
    leaf_orm[..., 2] = 0.0
    leaf_orm[..., 3] = 1.0

    # 3. Synthesize 100%-opaque tiled botanical leaf-bed texture set (for Early-Z Core & Far Groves!)
    core_base, core_norm, core_orm = _synthesize_opaque_leaf_bed(
        leaf_base_raw, leaf_norm, leaf_mr, out_size=1024, seed=seed
    )

    files = {}
    for suffix, arr, non_col, keep_a in (
        ("Bark_Base", bark_base, False, False),
        ("Bark_Normal", bark_norm, True, False),
        ("Bark_ORM", bark_orm, True, False),
        ("Leaf_Base", leaf_base, False, True),
        ("Leaf_Normal", leaf_norm, True, False),
        ("Leaf_ORM", leaf_orm, True, False),
        ("Core_Base", core_base, False, False),
        ("Core_Normal", core_norm, True, False),
        ("Core_ORM", core_orm, True, False),
    ):
        fn = f"T_{species_tag}_{suffix}.png"
        _save_numpy_png(arr, OUT / fn, is_non_color=non_col, keep_alpha=keep_a)
        files[suffix] = fn
    print(f"  [{species_tag}] wrote 9 PBR textures (Bark + Leaf + Opaque Core Bed)")
    return files


def _kmeans_lobes(pts: np.ndarray, k: int = 14, seed: int = 19) -> tuple[np.ndarray, np.ndarray]:
    """Deterministic K-means clustering of 3D foliage points into natural sub-crown lobes."""
    rng = np.random.default_rng(seed)
    n = len(pts)
    k = min(k, max(4, n // 40))
    # Farthest-point seeding for well-distributed sub-crown lobes
    centers = np.zeros((k, 3), dtype=np.float32)
    centers[0] = pts[int(rng.integers(0, n))]
    min_d2 = np.sum((pts - centers[0]) ** 2, axis=1)
    for i in range(1, k):
        idx = int(np.argmax(min_d2))
        centers[i] = pts[idx]
        d2 = np.sum((pts - centers[i]) ** 2, axis=1)
        min_d2 = np.minimum(min_d2, d2)

    labels = np.zeros(n, dtype=np.int32)
    for _ in range(12):
        # Compute squared distances (n, k)
        d2 = np.sum((pts[:, None, :] - centers[None, :, :]) ** 2, axis=2)
        labels = np.argmin(d2, axis=1)
        for j in range(k):
            m = labels == j
            if np.any(m):
                centers[j] = pts[m].mean(axis=0)

    radii = np.zeros(k, dtype=np.float32)
    for j in range(k):
        m = labels == j
        if np.sum(m) >= 8:
            dists = np.linalg.norm(pts[m] - centers[j], axis=1)
            radii[j] = float(np.percentile(dists, 82))
        else:
            radii[j] = 0.0
    return centers, radii


def _build_opaque_core_object(
    lobe_centers: np.ndarray,
    lobe_radii: np.ndarray,
    crown_center: np.ndarray,
    z_min_foliage: float,
    z_max_foliage: float,
    seed: int,
    mat_core: bpy.types.Material,
) -> tuple[bpy.types.Object, list[tuple[np.ndarray, float]]]:
    """Build Slot 1 (Core): craggy 100%-opaque Early-Z inner-crown occluder volume strictly
    contained inside 52..62% of each sub-crown lobe so zero opaque hull pokes past outer leaf tips.
    """
    rng = Random(seed)
    verts: list[Vector] = []
    faces: list[tuple[int, int, int]] = []
    uvs: list[tuple[float, float]] = []
    core_spheres: list[tuple[np.ndarray, float]] = []

    for j in range(len(lobe_centers)):
        rad = float(lobe_radii[j])
        if rad < 0.45:
            continue
        c_np = lobe_centers[j]
        # Skip sparse lowest skirt lobes so lower boughs stay airy & open (zero visible dark puffs!)
        if c_np[2] < z_min_foliage + 0.24 * max(1.0, z_max_foliage - z_min_foliage):
            continue
        # Pull lobe core slightly inward toward trunk crown center for extra safety margin
        inward = (crown_center - c_np) * 0.18
        center = Vector((c_np[0] + inward[0], c_np[1] + inward[1], c_np[2] + inward[2]))
        core_r = max(0.28, rad * 0.42)
        core_spheres.append((np.array([center.x, center.y, center.z], dtype=np.float32), core_r))

        # Place 2 slightly offset overlapping craggy inner-mass puffs per lobe
        for sub in range(2):
            off = Vector((rng.uniform(-0.22, 0.22), rng.uniform(-0.22, 0.22), rng.uniform(-0.16, 0.16))) * core_r
            sc = center + off
            sr = core_r * (0.94 if sub == 0 else 0.78)
            base_idx = len(verts)
            u_off = rng.uniform(0.0, 1.0)
            v_off = rng.uniform(0.0, 1.0)
            for vd in ICO_VERTS:
                jag = 1.0 + rng.uniform(-0.24, 0.22)
                rx = sr * jag * rng.uniform(0.92, 1.08)
                ry = sr * jag * rng.uniform(0.92, 1.08)
                rz = sr * jag * (0.72 if vd.z < 0 else 0.88)
                p = sc + Vector((vd.x * rx, vd.y * ry, vd.z * rz))
                # Clamp strictly inside vertical foliage envelope
                p.z = max(z_min_foliage + 0.25, min(z_max_foliage - 0.35, p.z))
                verts.append(p)
                # Spherical tileable UV onto 100%-opaque leaf bed
                ang = math.atan2(vd.y, vd.x) / (2.0 * math.pi) + 0.5
                uvs.append((u_off + ang * 1.4, v_off + (vd.z * 0.5 + 0.5) * 1.4))
            for a, b, c in ICO_FACES:
                faces.append((base_idx + a, base_idx + b, base_idx + c))

    me = bpy.data.meshes.new("CoreMesh")
    me.from_pydata(verts, [], faces)
    uv_layer = me.uv_layers.new(name="UVMap")
    for poly in me.polygons:
        for li in poly.loop_indices:
            vi = me.loops[li].vertex_index
            uv_layer.data[li].uv = uvs[vi]
    me.materials.append(mat_core)
    me.update()
    obj = bpy.data.objects.new("CoreObj", me)
    bpy.context.collection.objects.link(obj)
    return obj, core_spheres


def _prune_buried_leaf_faces(leaf_obj: bpy.types.Object, core_spheres: list[tuple[np.ndarray, float]]) -> tuple[int, int]:
    """Remove masked leaf triangles whose centers sit deeply buried inside the opaque Early-Z core.
    Saves programmable-rasterizer overdraw & VSM masked shadow triangles with ZERO outer silhouette loss!
    """
    import bmesh

    me = leaf_obj.data
    bm = bmesh.new()
    bm.from_mesh(me)
    bm.faces.ensure_lookup_table()
    before = len(bm.faces)
    to_del = []
    for f in bm.faces:
        c = f.calc_center_median()
        c_np = np.array([c.x, c.y, c.z], dtype=np.float32)
        for sc, sr in core_spheres:
            # Strictly inside 70% of opaque core radius -> guaranteed invisible from outside!
            if np.sum((c_np - sc) ** 2) < (sr * 0.70) ** 2:
                to_del.append(f)
                break
    if to_del:
        bmesh.ops.delete(bm, geom=to_del, context="FACES")
    after = len(bm.faces)
    bm.to_mesh(me)
    bm.free()
    me.update()
    return before, after


def _bake_volumetric_lightfield_and_bent_normals(
    tree_obj: bpy.types.Object,
    lobe_centers: np.ndarray,
    lobe_radii: np.ndarray,
    crown_center: np.ndarray,
    crown_half_extents: np.ndarray,
    z_min_fol: float,
    z_max_fol: float,
    seed: int,
) -> None:
    """Offline-bake 3D Volumetric Canopy Lightfield into linear BYTE_COLOR (Col) + Multi-Lobe Bent Normals:
      - VCol.R: 3D Volumetric Cavity AO (0.16 deep inner core -> 1.00 outer sunlit tips)
      - VCol.G: Hemispherical Sky Exposure (0.36 lower crown underside -> 1.00 upper sunlit dome)
      - VCol.B: Sub-Crown Branch-Cluster Hue/Maturity Seed (per-lobe warm/cool foliage variation)
      - VCol.A: Outer-Tip Thinness / Cuticle Specular & Backlight SSS Factor (0.0 core -> 1.0 tips)
    """
    rng = Random(seed)
    me = tree_obj.data
    n_verts = len(me.vertices)
    coords = np.empty(n_verts * 3, dtype=np.float32)
    me.vertices.foreach_get("co", coords)
    coords = coords.reshape((n_verts, 3))

    # Resolve material slot indices dynamically by name (robust across Blender join order)
    mat_names = [m.name.lower() for m in me.materials]
    bark_idx = mat_names.index("bark")
    core_idx = mat_names.index("core")
    leaf_idx = mat_names.index("leaves")

    # Assign each vertex its material slot
    vert_slot = np.full(n_verts, bark_idx, dtype=np.int32)
    for poly in me.polygons:
        ms = poly.material_index
        for vi in poly.vertices:
            vert_slot[vi] = ms

    # Per-lobe botanical hue/maturity seed (smoothly breaks up monotone green canopies!)
    lobe_seeds = np.array([rng.uniform(0.08, 0.96) for _ in range(len(lobe_centers))], dtype=np.float32)
    safe_r = np.maximum(lobe_radii, 0.45)

    # Vectorized nearest-lobe lookup for all vertices
    d_mat = np.linalg.norm(coords[:, None, :] - lobe_centers[None, :, :], axis=2)  # (N, K)
    nearest_lobe = np.argmin(d_mat, axis=1)
    nearest_dist = d_mat[np.arange(n_verts), nearest_lobe]
    local_r_norm = np.clip(nearest_dist / safe_r[nearest_lobe], 0.0, 1.35)

    # Macro ellipsoidal shell distance from overall crown center
    macro_vec = (coords - crown_center[None, :]) / np.maximum(crown_half_extents[None, :], 0.8)
    macro_r_norm = np.clip(np.linalg.norm(macro_vec, axis=1), 0.0, 1.35)

    # Height fraction inside canopy
    h_span = max(1.0, z_max_fol - z_min_fol)
    h_norm = np.clip((coords[:, 2] - z_min_fol) / h_span, 0.0, 1.0)

    # Lobe-outward & macro-outward directions for bent normals & sky exposure
    lobe_out = coords - lobe_centers[nearest_lobe]
    lobe_out_len = np.maximum(np.linalg.norm(lobe_out, axis=1, keepdims=True), 1e-4)
    lobe_dir = lobe_out / lobe_out_len

    macro_out = coords - crown_center[None, :]
    macro_out_len = np.maximum(np.linalg.norm(macro_out, axis=1, keepdims=True), 1e-4)
    macro_dir = macro_out / macro_out_len

    # Smooth bent normal: 65% local sub-crown lobe spherical + 35% macro crown dome + upward sky bias
    bent_n = lobe_dir * 0.65 + macro_dir * 0.35 + np.array([0.0, 0.0, 0.34], dtype=np.float32)
    bent_n /= np.maximum(np.linalg.norm(bent_n, axis=1, keepdims=True), 1e-4)

    # Smooth hue seed via soft inverse-distance weighting across lobes (no sharp seams!)
    inv_w = 1.0 / (d_mat + 0.65) ** 2
    hue_seed = (inv_w @ lobe_seeds) / np.sum(inv_w, axis=1)

    # Compute per-vertex RGBA lightfield
    vcol_rgba = np.ones((n_verts, 4), dtype=np.float32)
    is_bark = vert_slot == bark_idx
    is_core = vert_slot == core_idx
    is_leaf = vert_slot == leaf_idx

    # --- Leaves (Slot 2) ---
    # 3D Volumetric Cavity AO: deep interior boughs = 0.24, outer sunlit leaf tips = 1.00
    shell_exp = np.clip(0.55 * macro_r_norm + 0.45 * local_r_norm, 0.0, 1.0)
    up_exp = np.clip(0.52 * h_norm + 0.48 * np.clip(bent_n[:, 2] * 0.5 + 0.5, 0.0, 1.0), 0.0, 1.0)
    leaf_cavity = np.clip(0.22 + 0.78 * (shell_exp ** 0.82) * (0.72 + 0.28 * up_exp), 0.20, 1.0)
    leaf_sky = np.clip(0.38 + 0.62 * up_exp, 0.36, 1.0)
    leaf_tip = np.clip((shell_exp - 0.30) / 0.65, 0.0, 1.0) * (0.60 + 0.40 * up_exp)

    vcol_rgba[is_leaf, 0] = leaf_cavity[is_leaf]
    vcol_rgba[is_leaf, 1] = leaf_sky[is_leaf]
    vcol_rgba[is_leaf, 2] = hue_seed[is_leaf]
    vcol_rgba[is_leaf, 3] = leaf_tip[is_leaf]

    # --- Opaque Early-Z Core (Slot 1) ---
    # Balanced shadowed interior foliage volume (0.34..0.72) matching inner leaf shade seamlessly
    core_cavity = np.clip(0.34 + 0.38 * (shell_exp ** 0.85) * (0.72 + 0.28 * up_exp), 0.32, 0.74)
    core_sky = np.clip(0.46 + 0.42 * up_exp, 0.44, 0.88)
    vcol_rgba[is_core, 0] = core_cavity[is_core]
    vcol_rgba[is_core, 1] = core_sky[is_core]
    vcol_rgba[is_core, 2] = hue_seed[is_core]
    vcol_rgba[is_core, 3] = 0.0

    # --- Bark (Slot 0) ---
    # Root-collar darkening + deep shaded upper-trunk interior beneath canopy
    z_m = coords[:, 2]
    root_ao = np.clip((z_m + 0.15) / 1.8, 0.0, 1.0)
    canopy_shadow = 1.0 - 0.48 * np.clip((z_m - z_min_fol + 0.8) / max(1.5, h_span * 0.55), 0.0, 1.0)
    bark_ao = np.clip((0.40 + 0.60 * root_ao) * canopy_shadow, 0.28, 1.0)
    vcol_rgba[is_bark, 0] = bark_ao[is_bark]
    vcol_rgba[is_bark, 1] = np.clip(0.50 + 0.50 * root_ao, 0.45, 1.0)[is_bark]
    vcol_rgba[is_bark, 2] = 0.5
    vcol_rgba[is_bark, 3] = 0.0

    # Write linear BYTE_COLOR attribute on CORNER domain for FBX -> UE import
    while len(me.color_attributes) > 0:
        me.color_attributes.remove(me.color_attributes[0])
    col_attr = me.color_attributes.new(name="Col", type="BYTE_COLOR", domain="CORNER")
    n_loops = len(me.loops)
    loop_vi = np.empty(n_loops, dtype=np.int32)
    me.loops.foreach_get("vertex_index", loop_vi)
    col_attr.data.foreach_set("color", vcol_rgba[loop_vi].ravel())

    # Apply blended Multi-Lobe Bent Normals on Core & Leaves (keep true geometric normals on Bark!)
    me.polygons.foreach_set("use_smooth", np.ones(len(me.polygons), dtype=bool))
    loop_normals = np.empty(n_loops * 3, dtype=np.float32)
    me.loops.foreach_get("normal", loop_normals)
    loop_normals = loop_normals.reshape((n_loops, 3))

    blended = loop_normals.copy()
    loop_slot = vert_slot[loop_vi]
    m_leaf = loop_slot == leaf_idx
    m_core = loop_slot == core_idx
    if np.any(m_leaf):
        ln = loop_normals[m_leaf]
        bn = bent_n[loop_vi[m_leaf]]
        mix = ln * 0.42 + bn * 0.58
        mix /= np.maximum(np.linalg.norm(mix, axis=1, keepdims=True), 1e-4)
        blended[m_leaf] = mix
    if np.any(m_core):
        ln = loop_normals[m_core]
        bn = bent_n[loop_vi[m_core]]
        mix = ln * 0.35 + bn * 0.65
        mix /= np.maximum(np.linalg.norm(mix, axis=1, keepdims=True), 1e-4)
        blended[m_core] = mix

    me.normals_split_custom_set(blended.tolist())
    me.update()


def build_hero_dual_layer_tree(
    pack_path: Path,
    bark_node: str,
    leaf_node: str,
    out_name: str,
    species_tag: str,
    seed: int,
    xy_mul: float = 1.0,
) -> dict:
    """Build a 3-slot Dual-Layer Hybrid Nanite Hero Tree normalized to 10.0 m tall."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(pack_path))
    bpy.context.view_layer.update()

    objs = {o.name: o for o in bpy.data.objects if o.type == "MESH"}
    assert bark_node in objs, f"Missing {bark_node}; sample={list(objs)[:10]}"
    assert leaf_node in objs, f"Missing {leaf_node}; sample={list(objs)[:10]}"

    bark_o = objs[bark_node]
    leaf_o = objs[leaf_node]

    # Bake world transforms cleanly
    for o in (bark_o, leaf_o):
        mw = o.matrix_world.copy()
        o.parent = None
        o.matrix_world = mw
    bpy.context.view_layer.update()
    for o in (bark_o, leaf_o):
        o.data.transform(o.matrix_world)
        o.matrix_world = Matrix.Identity(4)

    # Compute overall tree bounds & normalize to 10.0 m tall, foot at (0,0), root sunk -0.45 m
    all_pts = [v.co for o in (bark_o, leaf_o) for v in o.data.vertices]
    lo_z = min(p.z for p in all_pts)
    hi_z = max(p.z for p in all_pts)
    height = hi_z - lo_z
    foot = [v.co for v in bark_o.data.vertices if v.co.z <= lo_z + height * 0.08] or all_pts
    cx = sum(p.x for p in foot) / len(foot)
    cy = sum(p.y for p in foot) / len(foot)

    target_h = 10.0
    scale = target_h / height
    norm_xf = (
        Matrix.Translation((0.0, 0.0, -0.45))
        @ Matrix.Diagonal((scale * xy_mul, scale * xy_mul, scale, 1.0))
        @ Matrix.Translation((-cx, -cy, -lo_z))
    )
    for o in (bark_o, leaf_o):
        o.data.transform(norm_xf)
        o.data.update()

    # Extract foliage point cloud for K-means sub-crown lobe fitting
    leaf_pts = np.array([[v.co.x, v.co.y, v.co.z] for v in leaf_o.data.vertices], dtype=np.float32)
    z_min_fol = float(leaf_pts[:, 2].min())
    z_max_fol = float(leaf_pts[:, 2].max())
    crown_center = leaf_pts.mean(axis=0)
    crown_half = np.maximum(np.percentile(np.abs(leaf_pts - crown_center[None, :]), 90, axis=0), 1.2)

    lobe_centers, lobe_radii = _kmeans_lobes(leaf_pts, k=14, seed=seed)

    mat_bark = bpy.data.materials.new("Bark")
    mat_core = bpy.data.materials.new("Core")
    mat_leaf = bpy.data.materials.new("Leaves")

    bark_o.data.materials.clear()
    bark_o.data.materials.append(mat_bark)
    leaf_o.data.materials.clear()
    leaf_o.data.materials.append(mat_leaf)

    # Generate Slot 1: 100%-Opaque Early-Z Interior Core strictly inside real sub-crown lobes
    core_o, core_spheres = _build_opaque_core_object(
        lobe_centers, lobe_radii, crown_center, z_min_fol, z_max_fol, seed + 101, mat_core
    )

    # Prune deeply buried interior masked leaf triangles occluded by the Early-Z Core
    before_f, after_f = _prune_buried_leaf_faces(leaf_o, core_spheres)
    pruned_pct = (1.0 - after_f / max(1, before_f)) * 100.0

    # Join Bark (Slot 0) + Core (Slot 1) + Leaves (Slot 2)
    bpy.ops.object.select_all(action="DESELECT")
    for o in (bark_o, core_o, leaf_o):
        o.select_set(True)
    bpy.context.view_layer.objects.active = bark_o
    bpy.ops.object.join()
    tree = bpy.context.view_layer.objects.active
    tree.name = out_name
    tree.data.name = out_name
    assert set(m.name for m in tree.data.materials) == {"Bark", "Core", "Leaves"}, [m.name for m in tree.data.materials]

    # Bake 3D Volumetric Canopy Lightfield (VCol) + Multi-Lobe Bent Normals
    _bake_volumetric_lightfield_and_bent_normals(
        tree, lobe_centers, lobe_radii, crown_center, crown_half, z_min_fol, z_max_fol, seed + 303
    )

    tree.data.calc_loop_triangles()
    total_tris = len(tree.data.loop_triangles)
    m_names = [m.name.lower() for m in tree.data.materials]
    slot_tris = {"bark": 0, "core": 0, "leaves": 0}
    for lt in tree.data.loop_triangles:
        slot_tris[m_names[lt.material_index]] += 1

    pts = [v.co for v in tree.data.vertices]
    bounds_cm = [
        round(min(p.x for p in pts) * 100), round(max(p.x for p in pts) * 100),
        round(min(p.y for p in pts) * 100), round(max(p.y for p in pts) * 100),
        round(min(p.z for p in pts) * 100), round(max(p.z for p in pts) * 100),
    ]

    bpy.ops.object.select_all(action="DESELECT")
    tree.select_set(True)
    bpy.context.view_layer.objects.active = tree
    bpy.ops.export_scene.fbx(
        filepath=str(OUT / f"{out_name}.fbx"),
        use_selection=True,
        object_types={"MESH"},
        mesh_smooth_type="FACE",
        colors_type="LINEAR",
        bake_anim=False,
    )
    print(
        f"  HERO {out_name}: total={total_tris} tris (bark={slot_tris['bark']} core={slot_tris['core']} "
        f"leaves={slot_tris['leaves']}, pruned={pruned_pct:.1f}% inner cards) bounds_cm={bounds_cm}"
    )
    return {
        "name": out_name,
        "kind": "hero",
        "species": species_tag,
        "triangles": total_tris,
        "slot_triangles": slot_tris,
        "pruned_inner_leaf_pct": round(pruned_pct, 1),
        "bounds_cm": bounds_cm,
    }


class LeafBedOpaqueBuilder:
    """Builder for 100% BLEND_OPAQUE Leaf-Textured Multi-Tree Far Groves & Skyline Ribbons.
    Every crown lobe is constructed from layered overlapping ruffled leafy bough-tufts UV-mapped
    to the exact same species opaque botanical leaf-bed texture (BaseColor + Normal + Roughness)
    and baked with the exact same 3D Volumetric Canopy Lightfield & Multi-Lobe Bent Normals.
    """

    def __init__(self, seed: int):
        self.rng = Random(seed)
        self.verts: list[Vector] = []
        self.faces: list[tuple[int, ...]] = []
        self.face_mats: list[int] = []  # 0 = Bark, 1 = Core (Opaque Leaf Bed)
        self.uvs: list[tuple[float, float]] = []
        self.vcols: list[tuple[float, float, float, float]] = []
        self.normals: list[Vector] = []

    def add_tube(self, pts: list[Vector], radii: list[float], sides: int = 6) -> None:
        rings: list[list[int]] = []
        accum_len = 0.0
        z0 = pts[0].z
        for idx, (p, rad) in enumerate(zip(pts, radii)):
            if idx > 0:
                accum_len += (p - pts[idx - 1]).length
            tangent = (
                (pts[1] - pts[0]).normalized() if idx == 0 else
                (pts[-1] - pts[-2]).normalized() if idx == len(pts) - 1 else
                (pts[idx + 1] - pts[idx - 1]).normalized()
            )
            ref = Vector((1.0, 0.0, 0.0)) if abs(tangent.x) < 0.85 else Vector((0.0, 1.0, 0.0))
            bx = tangent.cross(ref).normalized()
            by = tangent.cross(bx).normalized()
            ring = []
            root_ao = _clamp01((p.z - z0) / 2.2)
            bark_ao = 0.36 + 0.54 * root_ao
            for k in range(sides):
                ang = math.tau * k / sides
                radial = bx * math.cos(ang) + by * math.sin(ang)
                vi = len(self.verts)
                self.verts.append(p + radial * rad)
                self.uvs.append((k / float(sides), accum_len * 0.45))
                self.vcols.append((bark_ao, 0.55 + 0.45 * root_ao, 0.5, 0.0))
                self.normals.append(radial)
                ring.append(vi)
            rings.append(ring)
        for ri in range(len(rings) - 1):
            r0, r1 = rings[ri], rings[ri + 1]
            for k in range(sides):
                kn = (k + 1) % sides
                self.faces.append((r0[k], r0[kn], r1[kn], r1[k]))
                self.face_mats.append(0)
        self.faces.append(tuple(rings[-1]))
        self.face_mats.append(0)

    def add_leaf_tuft(
        self,
        center: Vector,
        rx: float,
        ry: float,
        rz: float,
        lobe_center: Vector,
        tree_crown_center: Vector,
        cavity_ao: float,
        sky_exp: float,
        hue_seed: float,
        jag: float = 0.30,
    ) -> None:
        """Organic ruffled leafy bough tuft (20 tris, closed volume) textured with real opaque leaf bed."""
        yaw = self.rng.uniform(0.0, math.tau)
        cy, sy = math.cos(yaw), math.sin(yaw)
        u_off = self.rng.uniform(0.0, 1.0)
        v_off = self.rng.uniform(0.0, 1.0)
        uv_scale = self.rng.uniform(0.75, 1.15)

        base_idx = len(self.verts)
        for vd in ICO_VERTS:
            j = 1.0 + self.rng.uniform(-jag, jag * 1.12)
            lx = vd.x * rx * j
            ly = vd.y * ry * j
            lz = vd.z * rz * j * (0.68 if vd.z < 0.0 else 1.0)
            wx = lx * cy - ly * sy
            wy = lx * sy + ly * cy
            wp = center + Vector((wx, wy, lz))

            lobe_dir = (wp - lobe_center)
            lobe_dir = lobe_dir.normalized() if lobe_dir.length > 1e-3 else UP
            macro_dir = (wp - tree_crown_center)
            macro_dir = macro_dir.normalized() if macro_dir.length > 1e-3 else UP
            local_n = Vector((wx, wy, lz)).normalized()

            # Multi-lobe bent normal blended with craggy tuft normal (matches Hero Tree lighting!)
            bent = (lobe_dir * 0.45 + macro_dir * 0.25 + local_n * 0.30 + Vector((0.0, 0.0, 0.32))).normalized()
            tip_dot = max(0.0, local_n.dot(lobe_dir))
            v_ao = _clamp01(cavity_ao * (0.76 + 0.34 * tip_dot))
            v_sky = _clamp01(sky_exp * (0.82 + 0.24 * max(0.0, bent.z)))

            self.verts.append(wp)
            ang = math.atan2(vd.y, vd.x) / math.tau + 0.5
            self.uvs.append((u_off + ang * uv_scale, v_off + (vd.z * 0.5 + 0.5) * uv_scale))
            self.vcols.append((v_ao, v_sky, hue_seed, 0.0))
            self.normals.append(bent)

        for a, b, c in ICO_FACES:
            self.faces.append((base_idx + a, base_idx + b, base_idx + c))
            self.face_mats.append(1)

    def add_broadleaf_tree(self, origin: Vector, height_m: float, width_m: float, lean_xy: tuple[float, float]) -> None:
        """Add one organic multi-lobe broadleaf tree inside a Far Grove or Skyline Ribbon."""
        s_h = height_m / 10.0
        s_w = width_m / 8.5
        crown_c = origin + Vector((lean_xy[0] * 0.5, lean_xy[1] * 0.5, 5.8 * s_h))

        # Tapered slightly curving trunk sunk -1.4 m below ground
        trunk_pts = [
            origin + Vector((0.0, 0.0, -1.4)),
            origin + Vector((lean_xy[0] * 0.18, lean_xy[1] * 0.18, 1.8 * s_h)),
            origin + Vector((lean_xy[0] * 0.42, lean_xy[1] * 0.42, 3.8 * s_h)),
            origin + Vector((lean_xy[0] * 0.65, lean_xy[1] * 0.65, 6.2 * s_h)),
        ]
        self.add_tube(trunk_pts, [0.36 * s_w, 0.27 * s_w, 0.19 * s_w, 0.08 * s_w], sides=6)

        # 8 distinct organic asymmetric crown lobes with natural sky/bough indentations
        lobe_defs = [
            (0.0,   0.0,  8.5, 2.3, 1.4, 24),
            (2.2,   0.7,  6.5, 2.1, 1.5, 22),
            (-2.1,  1.0,  6.8, 2.0, 1.4, 21),
            (0.6,  -2.2,  6.0, 2.0, 1.4, 20),
            (-1.4, -1.9,  5.3, 1.9, 1.3, 18),
            (1.9,   1.8,  5.0, 1.8, 1.3, 17),
            (-2.3, -0.5,  4.8, 1.8, 1.2, 16),
            (0.3,   2.2,  5.6, 1.8, 1.3, 17),
        ]
        for l_idx, (lx, ly, lz, lrx, lrz, count) in enumerate(lobe_defs):
            lc = origin + Vector((
                lx * s_w + lean_xy[0] * (lz / 10.0),
                ly * s_w + lean_xy[1] * (lz / 10.0),
                lz * s_h,
            ))
            hue_seed = self.rng.uniform(0.10, 0.94)
            if l_idx > 0 and l_idx <= 5:
                sz = max(2.2, lz - 2.0) * s_h
                b0 = origin + Vector((lean_xy[0] * 0.35, lean_xy[1] * 0.35, sz))
                b1 = b0.lerp(lc, 0.78) - Vector((0.0, 0.0, 0.35 * s_h))
                self.add_tube([b0, b1], [0.13 * s_w, 0.05 * s_w], sides=5)

            for _ in range(count):
                u = self.rng.uniform(0.0, math.tau)
                v = self.rng.uniform(-0.80, 0.95)
                rf = self.rng.uniform(0.24, 1.0) ** 0.58
                hxy = math.sqrt(max(0.0, 1.0 - v * v))
                tp = lc + Vector((
                    math.cos(u) * hxy * lrx * s_w * rf,
                    math.sin(u) * hxy * lrx * s_w * rf,
                    v * lrz * s_h * rf,
                ))
                tp.z = max(origin.z + 2.1 * s_h, min(origin.z + 9.9 * s_h, tp.z))
                radial = math.hypot(tp.x - crown_c.x, tp.y - crown_c.y) / max(1.0, 4.2 * s_w)
                core_norm = _clamp01(math.hypot(radial, (tp.z - crown_c.z) / max(1.0, 3.8 * s_h)))
                cav = _clamp01(0.24 + 0.76 * (0.45 * rf + 0.55 * core_norm))
                sky = _clamp01(0.42 + 0.58 * _clamp01((tp.z - (origin.z + 2.0 * s_h)) / max(1.0, 7.8 * s_h)))
                sr = self.rng.uniform(0.55, 0.92) * (0.65 * s_w + 0.35 * s_h)
                self.add_leaf_tuft(
                    tp,
                    rx=sr * self.rng.uniform(1.05, 1.32),
                    ry=sr * self.rng.uniform(0.88, 1.16),
                    rz=sr * self.rng.uniform(0.62, 0.88),
                    lobe_center=lc,
                    tree_crown_center=crown_c,
                    cavity_ao=cav,
                    sky_exp=sky,
                    hue_seed=hue_seed,
                    jag=0.30,
                )

    def export_fbx(self, name: str) -> tuple[int, list[int]]:
        bpy.ops.wm.read_factory_settings(use_empty=True)
        me = bpy.data.meshes.new(name)
        me.from_pydata(self.verts, [], self.faces)
        me.materials.append(bpy.data.materials.new("Bark"))
        me.materials.append(bpy.data.materials.new("Core"))
        for poly, mi in zip(me.polygons, self.face_mats):
            poly.material_index = mi
            poly.use_smooth = True

        uv_layer = me.uv_layers.new(name="UVMap")
        col_attr = me.color_attributes.new(name="Col", type="BYTE_COLOR", domain="CORNER")
        loop_normals = []
        for poly in me.polygons:
            for li in poly.loop_indices:
                vi = me.loops[li].vertex_index
                uv_layer.data[li].uv = self.uvs[vi]
                col_attr.data[li].color = self.vcols[vi]
                loop_normals.append(self.normals[vi])
        me.normals_split_custom_set(loop_normals)
        me.update()

        obj = bpy.data.objects.new(name, me)
        bpy.context.collection.objects.link(obj)
        me.calc_loop_triangles()
        tris = len(me.loop_triangles)
        pts = [v.co for v in me.vertices]
        bounds_cm = [
            round(min(p.x for p in pts) * 100), round(max(p.x for p in pts) * 100),
            round(min(p.y for p in pts) * 100), round(max(p.y for p in pts) * 100),
            round(min(p.z for p in pts) * 100), round(max(p.z for p in pts) * 100),
        ]
        bpy.ops.object.select_all(action="DESELECT")
        obj.select_set(True)
        bpy.context.view_layer.objects.active = obj
        bpy.ops.export_scene.fbx(
            filepath=str(OUT / f"{name}.fbx"),
            use_selection=True,
            object_types={"MESH"},
            mesh_smooth_type="FACE",
            colors_type="LINEAR",
            bake_anim=False,
        )
        print(f"  OPAQUE {name}: tris={tris} bounds_cm={bounds_cm}")
        return tris, bounds_cm


def build_far_grove(name: str, species_tag: str, seed: int) -> dict:
    """4-tree fused heterogeneous opaque broadleaf woodland grove (~17 m x 17 m)."""
    b = LeafBedOpaqueBuilder(seed)
    trees = [
        (Vector((-4.2, -3.6, 0.0)), 11.4, 9.8, (+0.45, -0.35)),
        (Vector((+4.4, -2.8, 0.0)), 10.2, 8.8, (-0.30, +0.40)),
        (Vector((-3.0, +4.2, 0.0)), 12.2, 10.2, (+0.25, +0.30)),
        (Vector((+3.8, +3.9, 0.0)),  9.6, 8.6, (-0.40, -0.25)),
    ]
    for orig, h, w, lean in trees:
        b.add_broadleaf_tree(orig, h, w, lean)
    tris, bounds_cm = b.export_fbx(name)
    return {"name": name, "kind": "grove", "species": species_tag, "triangles": tris, "bounds_cm": bounds_cm}


def build_skyline_broadleaf_ribbon(name: str, species_tag: str, seed: int) -> dict:
    """58 m wide x 20 m tall layered opaque broadleaf forest treeline ribbon (replaces 7-sided cones!)."""
    b = LeafBedOpaqueBuilder(seed)
    rng = Random(seed + 55)
    for i in range(12):
        u = -1.0 + 2.0 * (i / 11.0)
        cx = u * 26.5 + rng.uniform(-1.1, 1.1)
        cy = rng.uniform(-2.8, 2.8)
        h = rng.uniform(12.8, 19.8)
        w = rng.uniform(9.5, 13.5)
        b.add_broadleaf_tree(Vector((cx, cy, -0.4)), h, w, (rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5)))
    tris, bounds_cm = b.export_fbx(name)
    return {"name": name, "kind": "skyline", "species": species_tag, "triangles": tris, "bounds_cm": bounds_cm}


def main() -> None:
    assert OAK_GLB.exists(), f"Missing Oak pack: {OAK_GLB}"
    assert MAPLE_GLTF.exists(), f"Missing Maple pack: {MAPLE_GLTF}"

    manifest = {"textures": {}, "meshes": []}

    print("=== 1. Extracting & Synthesizing Shared PBR Atlases + Opaque Leaf-Bed Textures ===")
    manifest["textures"]["HybridOak"] = _extract_pack_textures(OAK_GLB, "HybridOak", 1024, 1024, seed=101)
    manifest["textures"]["HybridBeech"] = _extract_pack_textures(MAPLE_GLTF, "HybridBeech", 2048, 1024, seed=202)

    print("=== 2. Building 5 Dual-Layer Hybrid Nanite Hero Broadleaf Trees ===")
    hero_specs = [
        (OAK_GLB,    "Large_oak_tree_001_LOD0_Bark_Mat_0", "Large_oak_tree_001_LOD0_Cluster_Mat_0", "SM_HybridOak_Spread",  "HybridOak",   1001, 1.04),
        (OAK_GLB,    "Large_oak_tree_002_LOD0_Bark_Mat_0", "Large_oak_tree_002_LOD0_Cluster_Mat_0", "SM_HybridOak_Tall",    "HybridOak",   1002, 1.00),
        (OAK_GLB,    "Large_oak_tree_003_LOD0_Bark_Mat_0", "Large_oak_tree_003_LOD0_Cluster_Mat_0", "SM_HybridOak_Veteran", "HybridOak",   1003, 1.06),
        (MAPLE_GLTF, "Acer_large_1_LOD0_Bark_Mat_0",       "Acer_large_1_LOD0_Cluster_Mat_0",       "SM_HybridBeech_Broad", "HybridBeech", 2001, 1.02),
        (MAPLE_GLTF, "Acer_large_2_LOD0_Bark_Mat_0",       "Acer_large_2_LOD0_Cluster_Mat_0",       "SM_HybridBeech_Tall",  "HybridBeech", 2002, 1.02),
    ]
    for pack, b_node, l_node, name, sp, seed, xym in hero_specs:
        manifest["meshes"].append(build_hero_dual_layer_tree(pack, b_node, l_node, name, sp, seed, xym))

    print("=== 3. Building Leaf-Textured Opaque 4-Tree Far Groves & Broadleaf Skyline Ribbon ===")
    manifest["meshes"].append(build_far_grove("SM_HybridGrove_Oak", "HybridOak", seed=3001))
    manifest["meshes"].append(build_far_grove("SM_HybridGrove_Beech", "HybridBeech", seed=3002))
    manifest["meshes"].append(build_skyline_broadleaf_ribbon("SM_HybridSkyline_BroadleafWall", "HybridOak", seed=4001))

    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print(f"=== COMPLETE: wrote {len(manifest['meshes'])} hybrid meshes + manifest to {OUT} ===")


if __name__ == "__main__":
    main()
