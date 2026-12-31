"""Contender C Wave 1 — Hybrid Monza Parkland Foliage Builder (Blender 5.3 headless).

Builds the finalized Dual-Layer Hybrid Nanite Foliage family for Monza GP (and reusable
across Silverstone, Spa, and Suzuka):
  1. Dual-Layer Hybrid Hero Broadleaf Trees (0..135 m, 3 slots on Nanite PRESERVE_AREA):
     - Slot 0 (Bark, BLEND_OPAQUE): Artist-sculpted branching trunk & limbs with real PBR
       Bark maps + root-collar soil grounding AO.
     - Slot 1 (Core, BLEND_OPAQUE Fixed-Function Early-Z Occluder): Tightened K-means
       interior crown volume (core_r = 0.33 * lobe_r, recessed inward 0.26..0.34 toward crown
       center, skipping sparse peripheral & lower skirt lobes) textured with a 100%-opaque
       synthesized leaf-bed atlas. Eliminates close-up inner-core peek while preserving
       back-hemisphere VisBuffer/VSM Hi-Z rejection.
     - Slot 2 (Leaves, BLEND_MASKED Tight-Cutout Outer Sprigs): High-detail CC-BY 3D cupped
       leaf-branch clusters with conservative buried-card pruning (< 0.62 * core_r), 8-pass
       RGB edge-bleed, gentle mip-preserving alpha, and real botanical Normal/ORM maps.
  2. New Hybrid Composition Additions (0 extra leaf textures — reusing Oak/Beech PBR atlases!):
     - SM_HybridPoplar_Tall: Slender columnar Lombardy Poplar (Populus nigra 'Italica')
       constructed from a tall fastigiate trunk/branch skeleton clothed in real harvested
       CC-BY 3D cupped botanical leaf sprigs + recessed opaque core spine.
     - SM_HybridEdgeSapling: Multi-stem 3.8 m woodland edge sapling / hazel understory built
       from curved woody stems and real harvested CC-BY 3D cupped botanical leaf sprigs to
       ground tall trunks along Monza's wooded corridors without flat-grass gaps.
  3. Leaf-Textured Opaque Far Groves & Skyline Ribbons (> 135 m, 100% BLEND_OPAQUE Fixed-Function):
     - SM_HybridGrove_Oak, SM_HybridGrove_Beech (with integrated vertical Poplar accent),
       and SM_HybridSkyline_BroadleafWall (with integrated Lombardy Poplar skyline accents).
     - Refined jagged multi-tier spray silhouettes (eliminating smooth spherical dome caps),
       calibrated upward/sun-aligned multi-lobe normals, and baked VCol.A outer-tip exposure
       so Dusk backlit SSS matches foreground M_HybridFoliageLeaf seamlessly.
  4. Disk-Footprint Discipline:
     - Preserves crisp 2048x2048 Beech outer leaf BaseColor/Normal and 1024x1024 Oak leaf
       BaseColor/Normal while downsampling secondary ORM maps to 512x512 (Beech Leaf ORM 1024)
       and Core/Bark maps to 1024x1024 with zero visual loss.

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
BIRCH_GLTF = SKETCHFAB / "08fe5117138e4fdaa7ca440ef1201e07" / "scene.gltf"
SPRUCE_GLTF = SKETCHFAB / "652321a0e80c4bb3a36dbe6c9542e3cb" / "scene.gltf"
PINE_GLTF = SKETCHFAB / "d45218a3fab349e5b1de040f29e7b6f9" / "scene.gltf"
SUGI_GLTF = SKETCHFAB / "91b5bbde09f244d5a90495eb541f523f" / "scene.gltf"

UP = Vector((0.0, 0.0, 1.0))

# Unit icosahedron for craggy inner-core & jagged bough-sprig tufts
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
    """8-pass RGB color bleed into transparent pixels (zero mip halos) + gentle alpha preservation."""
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


def _downsample_box(arr: np.ndarray, target_h: int, target_w: int) -> np.ndarray:
    """Fast deterministic box-filter downsample for secondary ORM/Core maps."""
    h, w, c = arr.shape
    if h == target_h and w == target_w:
        return arr
    if h % target_h == 0 and w % target_w == 0:
        fh = h // target_h
        fw = w // target_w
        return arr.reshape(target_h, fh, target_w, fw, c).mean(axis=(1, 3)).astype(np.float32)
    # Fallback via Blender scale
    img = bpy.data.images.new("_tmp_rsz", width=w, height=h, alpha=True)
    img.colorspace_settings.name = "Non-Color"
    img.pixels.foreach_set(arr.astype(np.float32).ravel())
    img.scale(target_w, target_h)
    out = np.empty(target_w * target_h * 4, dtype=np.float32)
    img.pixels.foreach_get(out)
    bpy.data.images.remove(img)
    return out.reshape((target_h, target_w, 4))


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
    orm_size: int = 512,
    seed: int = 77,
    norm_size: int | None = None,
    y_min_frac: float = 0.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Synthesize a 100%-opaque seamless tiled botanical leaf-canopy texture set
    (BaseColor, Normal, Roughness) by stamping overlapping dense real leaf patches from
    the species' own botanical atlas.
    """
    rng = np.random.default_rng(seed)
    sh, sw, _ = leaf_base.shape
    y_floor = int(round(sh * y_min_frac))
    alpha = leaf_base[..., 3]

    y_mask = np.zeros((sh, sw), dtype=bool)
    y_mask[y_floor:, :] = True
    leaf_mask = y_mask & (alpha > 0.65) & (leaf_base[..., 1] > leaf_base[..., 0] * 0.92)
    fallback_mask = y_mask & (alpha > 0.55)
    opaque_ys, opaque_xs = np.where(leaf_mask if np.sum(leaf_mask) > 500 else fallback_mask)
    assert len(opaque_ys) > 200, "Leaf atlas lacks opaque foliage pixels"

    opaque_rgb = leaf_base[opaque_ys, opaque_xs, :3]
    mean_rgb = np.median(opaque_rgb, axis=0)
    mean_rough = float(np.median(leaf_mr[opaque_ys, opaque_xs, 1]))

    bed_rgb = np.empty((out_size, out_size, 3), dtype=np.float32)
    bed_rgb[..., :] = mean_rgb * 0.48
    bed_norm = np.zeros((out_size, out_size, 3), dtype=np.float32)
    bed_norm[..., 0] = 0.5
    bed_norm[..., 1] = 0.5
    bed_norm[..., 2] = 1.0
    bed_rough = np.full((out_size, out_size), np.clip(mean_rough * 1.06, 0.55, 0.90), dtype=np.float32)

    avail_h = max(64, sh - y_floor)
    patch_sz = (max(80, min(sw, avail_h) // 3) // 2) * 2
    num_stamps = 125
    for idx in range(num_stamps):
        layer_t = idx / float(num_stamps - 1)
        pick = int(rng.integers(0, len(opaque_ys)))
        cy = int(np.clip(opaque_ys[pick], y_floor + patch_sz // 2, sh - patch_sz // 2 - 1))
        cx = int(np.clip(opaque_xs[pick], patch_sz // 2, sw - patch_sz // 2 - 1))
        y0, y1 = cy - patch_sz // 2, cy + patch_sz // 2
        x0, x1 = cx - patch_sz // 2, cx + patch_sz // 2

        p_rgb = leaf_base[y0:y1, x0:x1, :3].copy()
        p_a = leaf_base[y0:y1, x0:x1, 3].copy()
        p_n = leaf_norm[y0:y1, x0:x1, :3].copy()
        p_r = leaf_mr[y0:y1, x0:x1, 1].copy()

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

        # Slightly lifted shadow floor (0.56 -> 1.08) so far groves stay luminous & leafy at Dusk
        shade = 0.56 + 0.52 * (layer_t ** 0.85) * float(rng.uniform(0.92, 1.08))
        p_rgb = np.clip(p_rgb * shade, 0.0, 1.0)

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
    out_norm_full = np.concatenate([bed_norm, np.ones((out_size, out_size, 1), dtype=np.float32)], axis=-1)
    ns = norm_size or out_size
    out_norm = _downsample_box(out_norm_full, ns, ns) if ns != out_size else out_norm_full
    out_orm_full = np.zeros((out_size, out_size, 4), dtype=np.float32)
    out_orm_full[..., 0] = 1.0
    out_orm_full[..., 1] = np.clip(bed_rough, 0.42, 0.92)
    out_orm_full[..., 2] = 0.0
    out_orm_full[..., 3] = 1.0
    out_orm = _downsample_box(out_orm_full, orm_size, orm_size)
    return out_base, out_norm, out_orm


def _extract_pack_textures(
    pack_path: Path,
    species_tag: str,
    max_leaf_res: int,
    max_leaf_orm_res: int,
    max_bark_res: int,
    max_bark_orm_res: int,
    core_res: int,
    core_orm_res: int,
    seed: int,
    bark_mat_name: str = "Bark_Mat",
    leaf_mat_name: str = "Cluster_Mat",
    dilate_iters: int = 1,
    alpha_gamma: float = 0.86,
    core_norm_res: int | None = None,
    default_bark_rough: float = 0.80,
    default_leaf_rough: float = 0.64,
) -> dict:
    """Import a glTF/GLB pack once, extract Bark + Leaf PBR maps + synthesize opaque Core bed.
    Preserves crisp 2K Beech / 1K outer leaf BaseColor+Normal while trimming secondary ORM
    and Core maps cleanly to cut repository disk footprint with zero visual loss.
    """
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(pack_path))

    def get_mat_images(mat_name: str) -> dict[str, bpy.types.Image]:
        m = bpy.data.materials.get(mat_name)
        assert m and m.use_nodes, f"Missing material {mat_name} in {pack_path}; have {[x.name for x in bpy.data.materials]}"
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

    bark_imgs = get_mat_images(bark_mat_name)
    leaf_imgs = get_mat_images(leaf_mat_name)

    def _flat_norm(h: int, w: int) -> np.ndarray:
        a = np.zeros((h, w, 4), dtype=np.float32)
        a[..., 0] = 0.5; a[..., 1] = 0.5; a[..., 2] = 1.0; a[..., 3] = 1.0
        return a

    def _const_mr(h: int, w: int, r: float) -> np.ndarray:
        a = np.zeros((h, w, 4), dtype=np.float32)
        a[..., 0] = 1.0; a[..., 1] = r; a[..., 2] = 0.0; a[..., 3] = 1.0
        return a

    # 1. Bark PBR maps (BaseColor & Normal at max_bark_res, ORM trimmed to max_bark_orm_res)
    b_w, b_h = bark_imgs["base"].size
    b_scale = min(1.0, max_bark_res / float(max(b_w, b_h)))
    bw, bh = max(256, int(round(b_w * b_scale))), max(256, int(round(b_h * b_scale)))
    bo_scale = min(1.0, max_bark_orm_res / float(max(b_w, b_h)))
    bow, boh = max(256, int(round(b_w * bo_scale))), max(256, int(round(b_h * bo_scale)))
    bark_base = _img_to_numpy(bark_imgs["base"], bw, bh, is_non_color=False)
    bark_norm = _img_to_numpy(bark_imgs["normal"], bw, bh, is_non_color=True) if "normal" in bark_imgs else _flat_norm(bh, bw)
    bark_mr = _img_to_numpy(bark_imgs["mr"], bow, boh, is_non_color=True) if "mr" in bark_imgs else _const_mr(boh, bow, default_bark_rough)
    bark_orm = np.zeros_like(bark_mr)
    bark_orm[..., 0] = np.clip(bark_mr[..., 0], 0.35, 1.0)
    bark_orm[..., 1] = np.clip(bark_mr[..., 1], 0.55, 0.96)
    bark_orm[..., 2] = 0.0
    bark_orm[..., 3] = 1.0

    # 2. Leaf PBR maps (crisp 2K/1K BaseColor+Normal, trimmed Leaf ORM)
    l_w, l_h = leaf_imgs["base"].size
    l_scale = min(1.0, max_leaf_res / float(max(l_w, l_h)))
    lw, lh = max(512, int(round(l_w * l_scale))), max(512, int(round(l_h * l_scale)))
    lo_scale = min(1.0, max_leaf_orm_res / float(max(l_w, l_h)))
    low, loh = max(512, int(round(l_w * lo_scale))), max(512, int(round(l_h * lo_scale)))
    leaf_base_raw = _img_to_numpy(leaf_imgs["base"], lw, lh, is_non_color=False)
    leaf_norm = _img_to_numpy(leaf_imgs["normal"], lw, lh, is_non_color=True) if "normal" in leaf_imgs else _flat_norm(lh, lw)
    leaf_mr_full = _img_to_numpy(leaf_imgs["mr"], lw, lh, is_non_color=True) if "mr" in leaf_imgs else _const_mr(lh, lw, default_leaf_rough)
    leaf_mr_orm = _downsample_box(leaf_mr_full, loh, low)

    before_cov = float((leaf_base_raw[..., 3] > 0.32).mean() * 100.0)
    leaf_base = _rgb_bleed_and_gentle_alpha(leaf_base_raw, dilate_iters=dilate_iters, alpha_gamma=alpha_gamma)
    after_cov = float((leaf_base[..., 3] > 0.32).mean() * 100.0)
    print(f"  [{species_tag}] leaf={lw}x{lh} (ORM {low}x{loh}), bark={bw}x{bh} (ORM {bow}x{boh}), core={core_res} (ORM {core_orm_res}); alpha>0.32 {before_cov:.1f}%->{after_cov:.1f}%")

    leaf_orm = np.zeros_like(leaf_mr_orm)
    leaf_orm[..., 0] = 1.0
    leaf_orm[..., 1] = np.clip(leaf_mr_orm[..., 1], 0.42, 0.88)
    leaf_orm[..., 2] = 0.0
    leaf_orm[..., 3] = 1.0

    # 3. Synthesize 100%-opaque tiled botanical leaf-bed texture set (for Early-Z Core & Far Groves!)
    core_base, core_norm, core_orm = _synthesize_opaque_leaf_bed(
        leaf_base_raw, leaf_norm, leaf_mr_full,
        out_size=core_res, orm_size=core_orm_res, seed=seed, norm_size=core_norm_res,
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
    return files


def _load_file_rgba(src: Path, tw: int, th: int, is_non_color: bool = False) -> np.ndarray:
    img = bpy.data.images.load(str(src))
    if is_non_color:
        img.colorspace_settings.name = "Non-Color"
    _ = img.pixels[0]
    if img.size[0] != tw or img.size[1] != th:
        img.scale(tw, th)
        _ = img.pixels[0]
    arr = np.empty(tw * th * 4, dtype=np.float32)
    img.pixels.foreach_get(arr)
    bpy.data.images.remove(img)
    return arr.reshape((th, tw, 4))


def _extract_spruce_textures(seed: int = 404) -> dict:
    """Pack PlantCatalog Norway Spruce (652321a0) 3 healthy needle bands into 1024x1024
    T_HybridSpruce_Leaf_Base/Normal + compact 512 ORM/Bark/Core_Normal + 1024 opaque Core_Base.
    """
    bpy.ops.wm.read_factory_settings(use_empty=True)
    tex_dir = SPRUCE_GLTF.parent / "textures"
    bark_base = _load_file_rgba(tex_dir / "Picea_abies_bark_1_baseColor.png", 512, 512, is_non_color=False)
    bark_norm = _load_file_rgba(tex_dir / "Picea_abies_bark_1_normal.png", 512, 512, is_non_color=True)
    bark_orm = np.zeros((512, 512, 4), dtype=np.float32)
    bark_orm[..., 0] = 0.85; bark_orm[..., 1] = 0.86; bark_orm[..., 3] = 1.0

    bands = [
        ("Picea_fol_1_baseColor.png", "Picea_fol_1_normal.png", 0, 341),
        ("Picea_fol_2_baseColor.png", "Picea_fol_2_normal.png", 341, 682),
        ("Picea_fol_2_short_baseColor.png", "Picea_fol_2_short_normal.png", 682, 1024),
    ]
    atlas_base_raw = np.zeros((1024, 1024, 4), dtype=np.float32)
    atlas_base = np.zeros((1024, 1024, 4), dtype=np.float32)
    atlas_norm = np.zeros((1024, 1024, 4), dtype=np.float32)
    atlas_norm[..., 0] = 0.5; atlas_norm[..., 1] = 0.5; atlas_norm[..., 2] = 1.0; atlas_norm[..., 3] = 1.0
    for b_fn, n_fn, x0, x1 in bands:
        bw = x1 - x0
        b_raw = _load_file_rgba(tex_dir / b_fn, bw, 1024, is_non_color=False)
        b_bleed = _rgb_bleed_and_gentle_alpha(b_raw, dilate_iters=1, alpha_gamma=0.72)
        n_arr = _load_file_rgba(tex_dir / n_fn, bw, 1024, is_non_color=True)
        atlas_base_raw[:, x0:x1, :] = b_raw
        atlas_base[:, x0:x1, :] = b_bleed
        atlas_norm[:, x0:x1, :] = n_arr

    leaf_mr_full = np.zeros((1024, 1024, 4), dtype=np.float32)
    leaf_mr_full[..., 0] = 1.0; leaf_mr_full[..., 1] = 0.72; leaf_mr_full[..., 3] = 1.0
    leaf_orm = _downsample_box(leaf_mr_full, 512, 512)

    cov = float((atlas_base[..., 3] > 0.30).mean() * 100.0)
    print(f"  [HybridSpruce] 3-band leaf=1024x1024 (ORM 512), bark=512, core=1024 (Norm/ORM 512); alpha>0.30={cov:.1f}%")
    core_base, core_norm, core_orm = _synthesize_opaque_leaf_bed(
        atlas_base_raw, atlas_norm, leaf_mr_full, out_size=1024, orm_size=512, seed=seed, norm_size=512,
    )

    files = {}
    for suffix, arr, non_col, keep_a in (
        ("Bark_Base", bark_base, False, False),
        ("Bark_Normal", bark_norm, True, False),
        ("Bark_ORM", bark_orm, True, False),
        ("Leaf_Base", atlas_base, False, True),
        ("Leaf_Normal", atlas_norm, True, False),
        ("Leaf_ORM", leaf_orm, True, False),
        ("Core_Base", core_base, False, False),
        ("Core_Normal", core_norm, True, False),
        ("Core_ORM", core_orm, True, False),
    ):
        fn = f"T_HybridSpruce_{suffix}.png"
        _save_numpy_png(arr, OUT / fn, is_non_color=non_col, keep_alpha=keep_a)
        files[suffix] = fn
    return files


def _extract_sugi_textures(seed: int = 505) -> dict:
    """Extract LoneFennec Japanese Sugi Cedar (91b5bbde) maps + opaque needle-bed Core textures
    (sampling strictly from the upper foliage region uv.y >= 0.28 so zero bark leaks into Core!).
    """
    bpy.ops.wm.read_factory_settings(use_empty=True)
    tex_dir = SUGI_GLTF.parent / "textures"
    bark_base = _load_file_rgba(tex_dir / "material_0_baseColor.png", 512, 512, is_non_color=False)
    bark_norm = _load_file_rgba(tex_dir / "material_0_normal.png", 512, 512, is_non_color=True)
    bark_orm = np.zeros((512, 512, 4), dtype=np.float32)
    bark_orm[..., 0] = 0.85; bark_orm[..., 1] = 0.86; bark_orm[..., 3] = 1.0

    leaf_base_raw = _load_file_rgba(tex_dir / "material_0_baseColor.png", 1024, 1024, is_non_color=False)
    leaf_norm = _load_file_rgba(tex_dir / "material_0_normal.png", 1024, 1024, is_non_color=True)
    leaf_base = _rgb_bleed_and_gentle_alpha(leaf_base_raw, dilate_iters=1, alpha_gamma=0.72)

    leaf_mr_full = np.zeros((1024, 1024, 4), dtype=np.float32)
    leaf_mr_full[..., 0] = 1.0; leaf_mr_full[..., 1] = 0.72; leaf_mr_full[..., 3] = 1.0
    leaf_orm = _downsample_box(leaf_mr_full, 512, 512)

    cov = float((leaf_base[280:, :, 3] > 0.30).mean() * 100.0)
    print(f"  [HybridSugi] leaf=1024x1024 (ORM 512), bark=512, core=1024 (Norm/ORM 512); needle alpha>0.30={cov:.1f}%")
    core_base, core_norm, core_orm = _synthesize_opaque_leaf_bed(
        leaf_base_raw, leaf_norm, leaf_mr_full, out_size=1024, orm_size=512, seed=seed, norm_size=512, y_min_frac=0.30,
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
        fn = f"T_HybridSugi_{suffix}.png"
        _save_numpy_png(arr, OUT / fn, is_non_color=non_col, keep_alpha=keep_a)
        files[suffix] = fn
    return files


def _kmeans_lobes(pts: np.ndarray, k: int = 14, seed: int = 19) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Deterministic K-means clustering of 3D foliage points into natural sub-crown lobes.
    Returns (centers, radii_p82, counts).
    """
    rng = np.random.default_rng(seed)
    n = len(pts)
    k = min(k, max(4, n // 40))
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
        d2 = np.sum((pts[:, None, :] - centers[None, :, :]) ** 2, axis=2)
        labels = np.argmin(d2, axis=1)
        for j in range(k):
            m = labels == j
            if np.any(m):
                centers[j] = pts[m].mean(axis=0)

    radii = np.zeros(k, dtype=np.float32)
    counts = np.zeros(k, dtype=np.int32)
    for j in range(k):
        m = labels == j
        cnt = int(np.sum(m))
        counts[j] = cnt
        if cnt >= 8:
            dists = np.linalg.norm(pts[m] - centers[j], axis=1)
            radii[j] = float(np.percentile(dists, 82))
        else:
            radii[j] = 0.0
    return centers, radii, counts


def _build_opaque_core_object(
    lobe_centers: np.ndarray,
    lobe_radii: np.ndarray,
    lobe_counts: np.ndarray,
    crown_center: np.ndarray,
    crown_half: np.ndarray,
    z_min_foliage: float,
    z_max_foliage: float,
    seed: int,
    mat_core: bpy.types.Material,
    core_radius_ratio: float = 0.33,
    min_skirt_frac: float = 0.30,
) -> tuple[bpy.types.Object, list[tuple[np.ndarray, float]]]:
    """Wave 1/2 Close-Up Core-Peek Fix: build Slot 1 (Core) strictly recessed inside dense
    interior sub-crown lobes (core_r = 0.33 * lobe_r, inward shift 0.26..0.36 toward crown
    center, skipping sparse peripheral boughs & lowest skirt) so zero smooth dark
    patches peek through outer leaf sprigs at 10-25 m while preserving back-hemisphere Hi-Z!
    """
    rng = Random(seed)
    verts: list[Vector] = []
    faces: list[tuple[int, int, int]] = []
    uvs: list[tuple[float, float]] = []
    core_spheres: list[tuple[np.ndarray, float]] = []

    h_fol = max(1.0, z_max_foliage - z_min_foliage)
    median_cnt = float(np.median(lobe_counts[lobe_counts > 0])) if np.any(lobe_counts > 0) else 50.0

    for j in range(len(lobe_centers)):
        rad = float(lobe_radii[j])
        cnt = int(lobe_counts[j])
        if rad < 0.45 or cnt < max(20, int(median_cnt * 0.44)):
            continue
        c_np = lobe_centers[j]
        if c_np[2] < z_min_foliage + min_skirt_frac * h_fol:
            continue
        # Measure how far out toward the perimeter this lobe sits -> deeper inward recess on outer boughs!
        rel_vec = (c_np - crown_center) / np.maximum(crown_half, 0.8)
        shell_d = float(np.linalg.norm(rel_vec))
        if shell_d > 1.05 and cnt < median_cnt * 0.85:
            continue
        inward_pull = 0.26 + 0.12 * _clamp01((shell_d - 0.55) / 0.55)
        inward = (crown_center - c_np) * inward_pull
        center = Vector((c_np[0] + inward[0], c_np[1] + inward[1], c_np[2] + inward[2]))

        # Tighten radius smoothly on sparse/outer lobes (0.33 core -> down to 0.27 on outer limbs)
        density_scale = _clamp01(0.78 + 0.22 * min(1.2, cnt / max(1.0, median_cnt)))
        outer_trim = 1.0 - 0.18 * _clamp01((shell_d - 0.60) / 0.50)
        core_r = max(0.18, rad * core_radius_ratio * density_scale * outer_trim)
        core_spheres.append((np.array([center.x, center.y, center.z], dtype=np.float32), core_r))

        # 2 tightly clustered craggy inner-mass puffs per dense lobe
        for sub in range(2):
            off = Vector((rng.uniform(-0.12, 0.12), rng.uniform(-0.12, 0.12), rng.uniform(-0.10, 0.10))) * core_r
            sc = center + off
            sr = core_r * (0.88 if sub == 0 else 0.70)
            base_idx = len(verts)
            u_off = rng.uniform(0.0, 1.0)
            v_off = rng.uniform(0.0, 1.0)
            for vd in ICO_VERTS:
                jag = 1.0 + rng.uniform(-0.18, 0.16)
                rx = sr * jag * rng.uniform(0.92, 1.06)
                ry = sr * jag * rng.uniform(0.92, 1.06)
                rz = sr * jag * (0.68 if vd.z < 0 else 0.84)
                p = sc + Vector((vd.x * rx, vd.y * ry, vd.z * rz))
                p.z = max(z_min_foliage + 0.45, min(z_max_foliage - 0.55, p.z))
                verts.append(p)
                # Higher UV repeat (2.3x) so any deep interior glimpse shows crisp leaf-bed grain
                ang = math.atan2(vd.y, vd.x) / math.tau + 0.5
                uvs.append((u_off + ang * 2.3, v_off + (vd.z * 0.5 + 0.5) * 2.3))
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
    """Conservatively prune only deeply buried leaf triangles (< 0.62 * core_r) so the outer
    botanical leaf shell completely cloaks the tightened Early-Z core with zero silhouette loss.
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
            if np.sum((c_np - sc) ** 2) < (sr * 0.62) ** 2:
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
    has_core: bool = True,
) -> None:
    """Offline-bake 3D Volumetric Canopy Lightfield into linear BYTE_COLOR (Col) + Multi-Lobe Bent Normals:
      - VCol.R: 3D Volumetric Cavity AO (deep inner boughs -> exposed outer tips)
      - VCol.G: Hemispherical Sky Exposure (shaded underside -> sunlit upper dome)
      - VCol.B: Sub-Crown Branch-Cluster Hue/Maturity Seed
      - VCol.A: Outer-Tip Thinness / Cuticle Specular & Backlight SSS Factor
    """
    rng = Random(seed)
    me = tree_obj.data
    n_verts = len(me.vertices)
    coords = np.empty(n_verts * 3, dtype=np.float32)
    me.vertices.foreach_get("co", coords)
    coords = coords.reshape((n_verts, 3))

    mat_names = [m.name.lower() for m in me.materials]
    bark_idx = mat_names.index("bark")
    core_idx = mat_names.index("core") if (has_core and "core" in mat_names) else -1
    leaf_idx = mat_names.index("leaves")

    vert_slot = np.full(n_verts, bark_idx, dtype=np.int32)
    for poly in me.polygons:
        ms = poly.material_index
        for vi in poly.vertices:
            vert_slot[vi] = ms

    lobe_seeds = np.array([rng.uniform(0.08, 0.96) for _ in range(len(lobe_centers))], dtype=np.float32)
    safe_r = np.maximum(lobe_radii, 0.45)

    d_mat = np.linalg.norm(coords[:, None, :] - lobe_centers[None, :, :], axis=2)
    nearest_lobe = np.argmin(d_mat, axis=1)
    nearest_dist = d_mat[np.arange(n_verts), nearest_lobe]
    local_r_norm = np.clip(nearest_dist / safe_r[nearest_lobe], 0.0, 1.35)

    macro_vec = (coords - crown_center[None, :]) / np.maximum(crown_half_extents[None, :], 0.65)
    macro_r_norm = np.clip(np.linalg.norm(macro_vec, axis=1), 0.0, 1.35)

    h_span = max(1.0, z_max_fol - z_min_fol)
    h_norm = np.clip((coords[:, 2] - z_min_fol) / h_span, 0.0, 1.0)

    lobe_out = coords - lobe_centers[nearest_lobe]
    lobe_out_len = np.maximum(np.linalg.norm(lobe_out, axis=1, keepdims=True), 1e-4)
    lobe_dir = lobe_out / lobe_out_len

    macro_out = coords - crown_center[None, :]
    macro_out_len = np.maximum(np.linalg.norm(macro_out, axis=1, keepdims=True), 1e-4)
    macro_dir = macro_out / macro_out_len

    bent_n = lobe_dir * 0.65 + macro_dir * 0.35 + np.array([0.0, 0.0, 0.38], dtype=np.float32)
    bent_n /= np.maximum(np.linalg.norm(bent_n, axis=1, keepdims=True), 1e-4)

    inv_w = 1.0 / (d_mat + 0.65) ** 2
    hue_seed = (inv_w @ lobe_seeds) / np.sum(inv_w, axis=1)

    vcol_rgba = np.ones((n_verts, 4), dtype=np.float32)
    is_bark = vert_slot == bark_idx
    is_core = (vert_slot == core_idx) if core_idx >= 0 else np.zeros(n_verts, dtype=bool)
    is_leaf = vert_slot == leaf_idx

    # --- Leaves (Slot 2) ---
    shell_exp = np.clip(0.55 * macro_r_norm + 0.45 * local_r_norm, 0.0, 1.0)
    up_exp = np.clip(0.52 * h_norm + 0.48 * np.clip(bent_n[:, 2] * 0.5 + 0.5, 0.0, 1.0), 0.0, 1.0)
    leaf_cavity = np.clip(0.24 + 0.76 * (shell_exp ** 0.82) * (0.72 + 0.28 * up_exp), 0.22, 1.0)
    leaf_sky = np.clip(0.40 + 0.60 * up_exp, 0.38, 1.0)
    leaf_tip = np.clip((shell_exp - 0.28) / 0.66, 0.0, 1.0) * (0.60 + 0.40 * up_exp)

    vcol_rgba[is_leaf, 0] = leaf_cavity[is_leaf]
    vcol_rgba[is_leaf, 1] = leaf_sky[is_leaf]
    vcol_rgba[is_leaf, 2] = hue_seed[is_leaf]
    vcol_rgba[is_leaf, 3] = leaf_tip[is_leaf]

    # --- Opaque Early-Z Core (Slot 1) ---
    # Calibrated interior cavity (0.40..0.74) matching shaded inner botanical leaves without black blotches
    if np.any(is_core):
        core_cavity = np.clip(0.40 + 0.34 * (shell_exp ** 0.85) * (0.74 + 0.26 * up_exp), 0.38, 0.76)
        core_sky = np.clip(0.52 + 0.38 * up_exp, 0.50, 0.90)
        vcol_rgba[is_core, 0] = core_cavity[is_core]
        vcol_rgba[is_core, 1] = core_sky[is_core]
        vcol_rgba[is_core, 2] = hue_seed[is_core]
        vcol_rgba[is_core, 3] = 0.08

    # --- Bark (Slot 0) ---
    z_m = coords[:, 2]
    root_ao = np.clip((z_m + 0.15) / 1.8, 0.0, 1.0)
    canopy_shadow = 1.0 - 0.48 * np.clip((z_m - z_min_fol + 0.8) / max(1.5, h_span * 0.55), 0.0, 1.0)
    bark_ao = np.clip((0.40 + 0.60 * root_ao) * canopy_shadow, 0.28, 1.0)
    vcol_rgba[is_bark, 0] = bark_ao[is_bark]
    vcol_rgba[is_bark, 1] = np.clip(0.50 + 0.50 * root_ao, 0.45, 1.0)[is_bark]
    vcol_rgba[is_bark, 2] = 0.5
    vcol_rgba[is_bark, 3] = 0.0

    while len(me.color_attributes) > 0:
        me.color_attributes.remove(me.color_attributes[0])
    col_attr = me.color_attributes.new(name="Col", type="BYTE_COLOR", domain="CORNER")
    n_loops = len(me.loops)
    loop_vi = np.empty(n_loops, dtype=np.int32)
    me.loops.foreach_get("vertex_index", loop_vi)
    col_attr.data.foreach_set("color", vcol_rgba[loop_vi].ravel())

    me.polygons.foreach_set("use_smooth", np.ones(len(me.polygons), dtype=bool))
    loop_normals = np.empty(n_loops * 3, dtype=np.float32)
    me.loops.foreach_get("normal", loop_normals)
    loop_normals = loop_normals.reshape((n_loops, 3))

    blended = loop_normals.copy()
    loop_slot = vert_slot[loop_vi]
    m_leaf = loop_slot == leaf_idx
    m_core = (loop_slot == core_idx) if core_idx >= 0 else np.zeros(n_loops, dtype=bool)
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

    for o in (bark_o, leaf_o):
        mw = o.matrix_world.copy()
        o.parent = None
        o.matrix_world = mw
    bpy.context.view_layer.update()
    for o in (bark_o, leaf_o):
        o.data.transform(o.matrix_world)
        o.matrix_world = Matrix.Identity(4)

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

    leaf_pts = np.array([[v.co.x, v.co.y, v.co.z] for v in leaf_o.data.vertices], dtype=np.float32)
    z_min_fol = float(leaf_pts[:, 2].min())
    z_max_fol = float(leaf_pts[:, 2].max())
    crown_center = leaf_pts.mean(axis=0)
    crown_half = np.maximum(np.percentile(np.abs(leaf_pts - crown_center[None, :]), 90, axis=0), 1.2)

    lobe_centers, lobe_radii, lobe_counts = _kmeans_lobes(leaf_pts, k=14, seed=seed)

    mat_bark = bpy.data.materials.new("Bark")
    mat_core = bpy.data.materials.new("Core")
    mat_leaf = bpy.data.materials.new("Leaves")

    bark_o.data.materials.clear()
    bark_o.data.materials.append(mat_bark)
    leaf_o.data.materials.clear()
    leaf_o.data.materials.append(mat_leaf)

    core_o, core_spheres = _build_opaque_core_object(
        lobe_centers, lobe_radii, lobe_counts, crown_center, crown_half,
        z_min_fol, z_max_fol, seed + 101, mat_core, core_radius_ratio=0.33,
    )

    before_f, after_f = _prune_buried_leaf_faces(leaf_o, core_spheres)
    pruned_pct = (1.0 - after_f / max(1, before_f)) * 100.0

    bpy.ops.object.select_all(action="DESELECT")
    for o in (bark_o, core_o, leaf_o):
        o.select_set(True)
    bpy.context.view_layer.objects.active = bark_o
    bpy.ops.object.join()
    tree = bpy.context.view_layer.objects.active
    tree.name = out_name
    tree.data.name = out_name
    assert set(m.name for m in tree.data.materials) == {"Bark", "Core", "Leaves"}, [m.name for m in tree.data.materials]

    _bake_volumetric_lightfield_and_bent_normals(
        tree, lobe_centers, lobe_radii, crown_center, crown_half, z_min_fol, z_max_fol, seed + 303, has_core=True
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


def _harvest_botanical_sprig_templates(
    pack_path: Path,
    leaf_node: str,
    max_templates: int = 24,
    seed: int = 41,
) -> list[tuple[np.ndarray, np.ndarray, list[tuple[int, ...]]]]:
    """Harvest real artist-sculpted 3D cupped botanical twig-cluster islands from a CC-BY tree
    mesh so our new Lombardy Poplar and Edge Sapling share 100% authentic botanical PBR leaf
    geometry and reuse the exact same Leaf PBR atlas (0 extra textures, 0 stylized cards!).
    Returns list of (local_verts (V,3), local_uvs (L,2), faces_local_idx).
    """
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(pack_path))
    bpy.context.view_layer.update()

    objs = {o.name: o for o in bpy.data.objects if o.type == "MESH"}
    assert leaf_node in objs, f"Missing {leaf_node}"
    leaf_o = objs[leaf_node]
    mw = leaf_o.matrix_world.copy()
    leaf_o.parent = None
    leaf_o.matrix_world = mw
    bpy.context.view_layer.update()
    leaf_o.data.transform(leaf_o.matrix_world)
    leaf_o.matrix_world = Matrix.Identity(4)

    me = leaf_o.data
    uv_layer = me.uv_layers.active.data
    n_verts = len(me.vertices)

    # Connected components of faces sharing vertices -> discrete 3D cupped leaf-sprig clusters
    adj: list[list[int]] = [[] for _ in range(n_verts)]
    vert_polys: list[list[int]] = [[] for _ in range(n_verts)]
    for pi, poly in enumerate(me.polygons):
        vs = list(poly.vertices)
        for v in vs:
            vert_polys[v].append(pi)
        for i in range(len(vs)):
            a, b = vs[i], vs[(i + 1) % len(vs)]
            adj[a].append(b)
            adj[b].append(a)

    visited = [False] * n_verts
    islands: list[tuple[float, np.ndarray, list[tuple[int, ...]], list[tuple[float, float]]]] = []
    for start in range(n_verts):
        if visited[start]:
            continue
        stack = [start]
        visited[start] = True
        comp_v: list[int] = []
        while stack:
            u = stack.pop()
            comp_v.append(u)
            for nb in adj[u]:
                if not visited[nb]:
                    visited[nb] = True
                    stack.append(nb)
        if len(comp_v) < 6 or len(comp_v) > 420:
            continue
        poly_set = set()
        for v in comp_v:
            for pi in vert_polys[v]:
                poly_set.add(pi)
        if len(poly_set) < 2 or len(poly_set) > 220:
            continue

        vmap = {old: idx for idx, old in enumerate(comp_v)}
        pts = np.array([[me.vertices[v].co.x, me.vertices[v].co.y, me.vertices[v].co.z] for v in comp_v], dtype=np.float32)
        ctr = pts.mean(axis=0)
        pts_rel = pts - ctr[None, :]
        # Normalize each sprig template to ~1.0 m characteristic diameter
        diam = float(np.percentile(np.linalg.norm(pts_rel, axis=1), 92)) * 2.0
        if diam < 1e-3:
            continue
        pts_norm = pts_rel / diam

        faces_l: list[tuple[int, ...]] = []
        uvs_l: list[tuple[float, float]] = []
        for pi in sorted(poly_set):
            poly = me.polygons[pi]
            faces_l.append(tuple(vmap[v] for v in poly.vertices))
            for li in poly.loop_indices:
                uv = uv_layer[li].uv
                uvs_l.append((float(uv.x), float(uv.y)))
        islands.append((float(len(faces_l)), pts_norm, faces_l, uvs_l))

    assert len(islands) >= 4, f"Too few botanical sprig islands harvested from {leaf_node}: {len(islands)}"
    # Prefer rich mid-sized cupped clusters (avoid tiny single triangles or giant merged slabs)
    islands.sort(key=lambda item: abs(item[0] - 28.0))
    rng = Random(seed)
    pool = islands[: min(len(islands), max_templates * 3)]
    rng.shuffle(pool)
    chosen = [(pts, np.array(uvs, dtype=np.float32), fl) for _, pts, fl, uvs in pool[:max_templates]]
    print(f"  Harvested {len(chosen)} CC-BY botanical 3D leaf-sprig templates from {leaf_node} (pool={len(islands)})")
    return chosen


def _append_tube(
    verts: list[Vector],
    faces: list[tuple[int, ...]],
    face_mats: list[int],
    loop_uvs: list[tuple[float, float]],
    pts: list[Vector],
    radii: list[float],
    sides: int = 6,
    mat_idx: int = 0,
) -> None:
    rings: list[list[int]] = []
    ring_lens: list[float] = []
    accum = 0.0
    for idx, (p, rad) in enumerate(zip(pts, radii)):
        if idx > 0:
            accum += (p - pts[idx - 1]).length
        tangent = (
            (pts[1] - pts[0]).normalized() if idx == 0 else
            (pts[-1] - pts[-2]).normalized() if idx == len(pts) - 1 else
            (pts[idx + 1] - pts[idx - 1]).normalized()
        )
        ref = Vector((1.0, 0.0, 0.0)) if abs(tangent.x) < 0.85 else Vector((0.0, 1.0, 0.0))
        bx = tangent.cross(ref).normalized()
        by = tangent.cross(bx).normalized()
        ring = []
        for k in range(sides):
            ang = math.tau * k / sides
            radial = bx * math.cos(ang) + by * math.sin(ang)
            vi = len(verts)
            verts.append(p + radial * rad)
            ring.append(vi)
        rings.append(ring)
        ring_lens.append(accum)

    for ri in range(len(rings) - 1):
        r0, r1 = rings[ri], rings[ri + 1]
        v0, v1 = ring_lens[ri] * 0.55, ring_lens[ri + 1] * 0.55
        for k in range(sides):
            kn = (k + 1) % sides
            u0, u1 = k / float(sides), (k + 1) / float(sides)
            faces.append((r0[k], r0[kn], r1[kn], r1[k]))
            face_mats.append(mat_idx)
            loop_uvs.extend([(u0, v0), (u1, v0), (u1, v1), (u0, v1)])


def build_hybrid_lombardy_poplar(
    pack_path: Path,
    out_name: str = "SM_HybridPoplar_Tall",
    species_tag: str = "HybridPoplar",
    seed: int = 5001,
) -> dict:
    """Build a photorealistic columnar Lombardy Poplar (Populus nigra 'Italica') in Contender C's
    Dual-Layer Hybrid Nanite style (10.0 m normalized, root sunk -0.45 m, 0 extra textures!) by
    re-shaping artist-sculpted CC-BY Acer_medium_1 + Acer_small_1/2 branching & 3D cupped leaf
    clusters into a tall slender fastigiate flame silhouette with recessed Early-Z core spine.
    """
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(pack_path))
    bpy.context.view_layer.update()

    objs = {o.name: o for o in bpy.data.objects if o.type == "MESH"}
    parts = [
        ("Acer_medium_1_LOD0_Bark_Mat_0", "Acer_medium_1_LOD0_Cluster_Mat_0", 0.0, 9.5, 0.44, 0.0),
        ("Acer_small_1_LOD0_Bark_Mat_0",  "Acer_small_1_LOD0_Cluster_Mat_0",  2.4, 7.6, 0.42, 2.1),
    ]

    def poplar_radius(z: float) -> float:
        t = _clamp01((z - 1.25) / 8.75)
        return 1.72 * (math.sin(t * math.pi) ** 0.70) * (1.14 - 0.36 * t) + 0.14 * (1.0 - t)

    bark_objs: list[bpy.types.Object] = []
    leaf_objs: list[bpy.types.Object] = []
    for b_name, l_name, z_off, h_target, xy_comp, yaw_rad in parts:
        bo = objs[b_name]
        lo = objs[l_name]
        for o in (bo, lo):
            mw = o.matrix_world.copy()
            o.parent = None
            o.matrix_world = mw
        bpy.context.view_layer.update()
        for o in (bo, lo):
            o.data.transform(o.matrix_world)
            o.matrix_world = Matrix.Identity(4)

        pts = [v.co for o in (bo, lo) for v in o.data.vertices]
        lo_z = min(p.z for p in pts)
        hi_z = max(p.z for p in pts)
        h_raw = max(0.5, hi_z - lo_z)
        foot = [v.co for v in bo.data.vertices if v.co.z <= lo_z + h_raw * 0.10] or pts
        cx = sum(p.x for p in foot) / len(foot)
        cy = sum(p.y for p in foot) / len(foot)
        s = h_target / h_raw
        xf = (
            Matrix.Translation((0.0, 0.0, z_off - (0.45 if z_off == 0.0 else 0.0)))
            @ Matrix.Rotation(yaw_rad, 4, "Z")
            @ Matrix.Diagonal((s * xy_comp, s * xy_comp, s, 1.0))
            @ Matrix.Translation((-cx, -cy, -lo_z))
        )
        for o in (bo, lo):
            o.data.transform(xf)
            # Softly pull vertices into authentic slender flame-columnar Lombardy Poplar envelope
            # while lifting outer boughs slightly upward (fastigiate habit!)
            for v in o.data.vertices:
                p = v.co
                r = math.hypot(p.x, p.y)
                if p.z > 1.1 and r > 0.08:
                    rmax = poplar_radius(p.z)
                    if r > rmax:
                        new_r = rmax * (0.86 + 0.14 * math.tanh((r - rmax) / max(0.25, rmax)))
                        sc = new_r / r
                        # Fastigiate upward sweep proportional to lateral tuck
                        p.z = min(10.05, p.z + (r - new_r) * 0.24)
                        p.x *= sc
                        p.y *= sc
                elif z_off > 0.5 and p.z < z_off + 0.6:
                    # Tuck upper stacked sub-crown stem cleanly inside main bole
                    p.x *= 0.22
                    p.y *= 0.22
            o.data.update()
        bark_objs.append(bo)
        leaf_objs.append(lo)

    # Join bark parts & leaf parts cleanly
    mat_bark = bpy.data.materials.new("Bark")
    mat_core = bpy.data.materials.new("Core")
    mat_leaf = bpy.data.materials.new("Leaves")

    bpy.ops.object.select_all(action="DESELECT")
    for o in bark_objs:
        o.data.materials.clear()
        o.data.materials.append(mat_bark)
        o.select_set(True)
    bpy.context.view_layer.objects.active = bark_objs[0]
    bpy.ops.object.join()
    bark_o = bpy.context.view_layer.objects.active

    bpy.ops.object.select_all(action="DESELECT")
    for o in leaf_objs:
        o.data.materials.clear()
        o.data.materials.append(mat_leaf)
        o.select_set(True)
    bpy.context.view_layer.objects.active = leaf_objs[0]
    bpy.ops.object.join()
    leaf_o = bpy.context.view_layer.objects.active

    leaf_pts = np.array([[v.co.x, v.co.y, v.co.z] for v in leaf_o.data.vertices], dtype=np.float32)
    z_min_fol = float(leaf_pts[:, 2].min())
    z_max_fol = float(leaf_pts[:, 2].max())
    crown_center = leaf_pts.mean(axis=0)
    crown_half = np.maximum(np.percentile(np.abs(leaf_pts - crown_center[None, :]), 90, axis=0), 0.75)
    lobe_centers, lobe_radii, lobe_counts = _kmeans_lobes(leaf_pts, k=10, seed=seed)

    core_o, core_spheres = _build_opaque_core_object(
        lobe_centers, lobe_radii, lobe_counts, crown_center, crown_half,
        z_min_fol, z_max_fol, seed + 101, mat_core, core_radius_ratio=0.30,
    )
    before_f, after_f = _prune_buried_leaf_faces(leaf_o, core_spheres)
    pruned_pct = (1.0 - after_f / max(1, before_f)) * 100.0

    bpy.ops.object.select_all(action="DESELECT")
    for o in (bark_o, core_o, leaf_o):
        o.select_set(True)
    bpy.context.view_layer.objects.active = bark_o
    bpy.ops.object.join()
    tree = bpy.context.view_layer.objects.active
    tree.name = out_name
    tree.data.name = out_name
    assert set(m.name for m in tree.data.materials) == {"Bark", "Core", "Leaves"}, [m.name for m in tree.data.materials]

    _bake_volumetric_lightfield_and_bent_normals(
        tree, lobe_centers, lobe_radii, crown_center, crown_half, z_min_fol, z_max_fol, seed + 303, has_core=True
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
        f"  POPLAR {out_name}: total={total_tris} tris (bark={slot_tris['bark']} core={slot_tris['core']} "
        f"leaves={slot_tris['leaves']}, pruned={pruned_pct:.1f}%) bounds_cm={bounds_cm}"
    )
    return {
        "name": out_name,
        "kind": "hero",
        "species": species_tag,
        "triangles": total_tris,
        "slot_triangles": slot_tris,
        "bounds_cm": bounds_cm,
    }


def build_hybrid_edge_sapling(
    pack_path: Path,
    out_name: str = "SM_HybridEdgeSapling",
    species_tag: str = "HybridUnderstory",
    seed: int = 6001,
) -> dict:
    """Build a photorealistic multi-stem woodland edge sapling / understory cluster (~3.9 m tall,
    ~4.2 m wide, foliage grounding down to Z = 0.28 m) by combining artist-sculpted CC-BY
    Acer_small_1 + Acer_small_2 + Acer_Sapling_1 (0 extra leaf textures, 0 stylized cards!).
    """
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(pack_path))
    bpy.context.view_layer.update()

    objs = {o.name: o for o in bpy.data.objects if o.type == "MESH"}
    sub_specs = [
        ("Acer_small_1_LOD0_Bark_Mat_0",   "Acer_small_1_LOD0_Cluster_Mat_0",   (-0.42, -0.25, -0.28), 3.90, 1.08, 0.35,  0.07),
        ("Acer_small_2_LOD0_Bark_Mat_0",   "Acer_small_2_LOD0_Cluster_Mat_0",   (+0.48, +0.28, -0.32), 3.35, 1.15, 2.45, -0.09),
        ("Acer_Sapling_1_LOD0_Bark_Mat_0", "Acer_Sapling_1_LOD0_Cluster_Mat_0", (+0.12, -0.58, -0.20), 2.45, 1.22, 4.35,  0.08),
    ]

    bark_objs: list[bpy.types.Object] = []
    leaf_objs: list[bpy.types.Object] = []
    for b_name, l_name, offset, h_target, xy_mul, yaw_rad, tilt_rad in sub_specs:
        if b_name not in objs or l_name not in objs:
            continue
        bo = objs[b_name]
        lo = objs[l_name]
        for o in (bo, lo):
            mw = o.matrix_world.copy()
            o.parent = None
            o.matrix_world = mw
        bpy.context.view_layer.update()
        for o in (bo, lo):
            o.data.transform(o.matrix_world)
            o.matrix_world = Matrix.Identity(4)

        pts = [v.co for o in (bo, lo) for v in o.data.vertices]
        lo_z = min(p.z for p in pts)
        hi_z = max(p.z for p in pts)
        h_raw = max(0.3, hi_z - lo_z)
        foot = [v.co for v in bo.data.vertices if v.co.z <= lo_z + h_raw * 0.12] or pts
        cx = sum(p.x for p in foot) / len(foot)
        cy = sum(p.y for p in foot) / len(foot)
        s = h_target / h_raw
        xf = (
            Matrix.Translation(offset)
            @ Matrix.Rotation(yaw_rad, 4, "Z")
            @ Matrix.Rotation(tilt_rad, 4, "X")
            @ Matrix.Diagonal((s * xy_mul, s * xy_mul, s, 1.0))
            @ Matrix.Translation((-cx, -cy, -lo_z))
        )
        for o in (bo, lo):
            o.data.transform(xf)
            o.data.update()
        bark_objs.append(bo)
        leaf_objs.append(lo)

    mat_bark = bpy.data.materials.new("Bark")
    mat_leaf = bpy.data.materials.new("Leaves")

    bpy.ops.object.select_all(action="DESELECT")
    for o in bark_objs:
        o.data.materials.clear()
        o.data.materials.append(mat_bark)
        o.select_set(True)
    bpy.context.view_layer.objects.active = bark_objs[0]
    bpy.ops.object.join()
    bark_o = bpy.context.view_layer.objects.active

    bpy.ops.object.select_all(action="DESELECT")
    for o in leaf_objs:
        o.data.materials.clear()
        o.data.materials.append(mat_leaf)
        o.select_set(True)
    bpy.context.view_layer.objects.active = leaf_objs[0]
    bpy.ops.object.join()
    leaf_o = bpy.context.view_layer.objects.active

    leaf_pts = np.array([[v.co.x, v.co.y, v.co.z] for v in leaf_o.data.vertices], dtype=np.float32)
    z_min_fol = float(leaf_pts[:, 2].min())
    z_max_fol = float(leaf_pts[:, 2].max())
    crown_center = leaf_pts.mean(axis=0)
    crown_half = np.maximum(np.percentile(np.abs(leaf_pts - crown_center[None, :]), 90, axis=0), 0.70)
    lobe_centers, lobe_radii, _ = _kmeans_lobes(leaf_pts, k=8, seed=seed + 11)

    bpy.ops.object.select_all(action="DESELECT")
    for o in (bark_o, leaf_o):
        o.select_set(True)
    bpy.context.view_layer.objects.active = bark_o
    bpy.ops.object.join()
    obj = bpy.context.view_layer.objects.active
    obj.name = out_name
    obj.data.name = out_name

    _bake_volumetric_lightfield_and_bent_normals(
        obj, lobe_centers, lobe_radii, crown_center, crown_half, z_min_fol, z_max_fol, seed + 29, has_core=False
    )

    me = obj.data
    me.calc_loop_triangles()
    total_tris = len(me.loop_triangles)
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
        filepath=str(OUT / f"{out_name}.fbx"),
        use_selection=True,
        object_types={"MESH"},
        mesh_smooth_type="FACE",
        colors_type="LINEAR",
        bake_anim=False,
    )
    print(f"  SAPLING {out_name}: total={total_tris} tris bounds_cm={bounds_cm}")
    return {"name": out_name, "kind": "sapling", "species": species_tag, "triangles": total_tris, "bounds_cm": bounds_cm}


class LeafBedOpaqueBuilder:
    """Wave 1 Builder for 100% BLEND_OPAQUE Leaf-Textured Multi-Tree Far Groves & Skyline Ribbons.
    Uses jagged irregular layered bough-sprig tufts (no bulbous spherical dome caps!), calibrated
    upward-biased multi-lobe normals, and baked VCol.A outer-tip translucency exposure so Dusk
    and Noon brightness align seamlessly with foreground M_HybridFoliageLeaf canopies!
    """

    def __init__(self, seed: int):
        self.rng = Random(seed)
        self.verts: list[Vector] = []
        self.faces: list[tuple[int, ...]] = []
        self.face_mats: list[int] = []  # 0 = Bark, 1 = Core (FarGrove Opaque Leaf Bed)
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
        tip_exp: float,
        jag: float = 0.44,
    ) -> None:
        """Craggy serrated leafy bough-sprig tuft (20 tris, flattened irregular silhouette)
        textured with the species opaque botanical leaf bed + calibrated Dusk/Noon bent normals.
        """
        yaw = self.rng.uniform(0.0, math.tau)
        tilt = self.rng.uniform(-0.34, 0.34)
        rot = Euler((tilt, self.rng.uniform(-0.28, 0.28), yaw), "XYZ").to_matrix()
        u_off = self.rng.uniform(0.0, 1.0)
        v_off = self.rng.uniform(0.0, 1.0)
        uv_scale = self.rng.uniform(0.95, 1.45)

        base_idx = len(self.verts)
        for vd in ICO_VERTS:
            # Stronger asymmetric vertex jag breaks spherical silhouette into crisp jagged leaf clusters!
            j = 1.0 + self.rng.uniform(-jag * 0.85, jag * 1.25)
            lx = vd.x * rx * j
            ly = vd.y * ry * j
            lz = vd.z * rz * j * (0.58 if vd.z < 0.0 else 1.08)
            local_v = rot @ Vector((lx, ly, lz))
            wp = center + local_v

            lobe_dir = wp - lobe_center
            lobe_dir = lobe_dir.normalized() if lobe_dir.length > 1e-3 else UP
            macro_dir = wp - tree_crown_center
            macro_dir = macro_dir.normalized() if macro_dir.length > 1e-3 else UP
            local_n = local_v.normalized() if local_v.length > 1e-3 else UP

            # Wave 1 Dusk/Noon calibrated multi-lobe normal:
            # Stronger upward sky alignment (+0.56 Z) + local sprig variation (0.46) breaks up smooth
            # bulbous shading and catches low-angle golden Dusk sunlight across the whole crown!
            bent = (lobe_dir * 0.36 + macro_dir * 0.18 + local_n * 0.46 + Vector((0.0, 0.0, 0.56))).normalized()
            tip_dot = max(0.0, local_n.dot(lobe_dir))
            v_ao = _clamp01(cavity_ao * (0.80 + 0.28 * tip_dot))
            v_sky = _clamp01(sky_exp * (0.86 + 0.20 * max(0.0, bent.z)))
            v_tip = _clamp01(tip_exp * (0.68 + 0.42 * tip_dot))

            self.verts.append(wp)
            ang = math.atan2(vd.y, vd.x) / math.tau + 0.5
            self.uvs.append((u_off + ang * uv_scale, v_off + (vd.z * 0.5 + 0.5) * uv_scale))
            self.vcols.append((v_ao, v_sky, hue_seed, v_tip))
            self.normals.append(bent)

        for a, b, c in ICO_FACES:
            self.faces.append((base_idx + a, base_idx + b, base_idx + c))
            self.face_mats.append(1)

    def add_broadleaf_tree(self, origin: Vector, height_m: float, width_m: float, lean_xy: tuple[float, float]) -> None:
        """Add one irregular multi-tiered broadleaf tree with broken branching silhouette (no dome caps!)."""
        s_h = height_m / 10.0
        s_w = width_m / 8.5
        crown_c = origin + Vector((lean_xy[0] * 0.5, lean_xy[1] * 0.5, 5.7 * s_h))

        trunk_pts = [
            origin + Vector((0.0, 0.0, -1.4)),
            origin + Vector((lean_xy[0] * 0.18, lean_xy[1] * 0.18, 1.8 * s_h)),
            origin + Vector((lean_xy[0] * 0.42, lean_xy[1] * 0.42, 3.8 * s_h)),
            origin + Vector((lean_xy[0] * 0.65, lean_xy[1] * 0.65, 6.2 * s_h)),
        ]
        self.add_tube(trunk_pts, [0.36 * s_w, 0.27 * s_w, 0.19 * s_w, 0.08 * s_w], sides=6)

        # 11 asymmetric irregular sub-crown bough sprays + projecting upper leader shoots
        # (deliberately varied heights & horizontal reach so sky notches break up the top silhouette!)
        base_yaw = self.rng.uniform(0.0, math.tau)
        cy, sy = math.cos(base_yaw), math.sin(base_yaw)
        lobe_defs = [
            # Irregular staggered top leader shoots (replace smooth single dome cap!)
            ( 0.55,  0.30,  9.2, 1.55, 1.05, 18),
            (-1.20, -0.55,  8.6, 1.60, 1.00, 17),
            ( 1.35, -1.10,  7.9, 1.70, 1.05, 17),
            # Mid asymmetric radiating main boughs
            ( 2.45,  0.85,  6.7, 1.95, 1.15, 20),
            (-2.35,  1.25,  7.0, 1.90, 1.15, 20),
            ( 0.55, -2.55,  6.2, 1.90, 1.10, 18),
            (-1.65, -2.10,  5.5, 1.80, 1.05, 17),
            ( 2.15,  2.05,  5.2, 1.75, 1.05, 16),
            (-2.55, -0.60,  4.9, 1.75, 1.00, 16),
            ( 0.25,  2.45,  5.9, 1.80, 1.10, 17),
            # Lower projecting side skirt spray
            (-0.85,  1.95,  4.2, 1.65, 0.90, 14),
        ]
        for l_idx, (lx_r, ly_r, lz, lrx, lrz, count) in enumerate(lobe_defs):
            lx = lx_r * cy - ly_r * sy
            ly = lx_r * sy + ly_r * cy
            lc = origin + Vector((
                lx * s_w + lean_xy[0] * (lz / 10.0),
                ly * s_w + lean_xy[1] * (lz / 10.0),
                lz * s_h,
            ))
            hue_seed = self.rng.uniform(0.10, 0.94)
            if l_idx >= 3 and l_idx <= 7:
                sz = max(2.2, lz - 2.1) * s_h
                b0 = origin + Vector((lean_xy[0] * 0.35, lean_xy[1] * 0.35, sz))
                b1 = b0.lerp(lc, 0.78) - Vector((0.0, 0.0, 0.35 * s_h))
                self.add_tube([b0, b1], [0.13 * s_w, 0.05 * s_w], sides=5)

            for ti in range(count):
                u = self.rng.uniform(0.0, math.tau)
                v = self.rng.uniform(-0.75, 0.98)
                # Outer fringe tufts reach further out & are smaller/flatter to serrate the silhouette
                is_fringe = (ti >= int(count * 0.62))
                rf = self.rng.uniform(0.82, 1.24) if is_fringe else (self.rng.uniform(0.22, 0.92) ** 0.60)
                hxy = math.sqrt(max(0.0, 1.0 - v * v))
                tp = lc + Vector((
                    math.cos(u) * hxy * lrx * s_w * rf,
                    math.sin(u) * hxy * lrx * s_w * rf,
                    v * lrz * s_h * rf,
                ))
                tp.z = max(origin.z + 2.0 * s_h, min(origin.z + 10.4 * s_h, tp.z))
                radial = math.hypot(tp.x - crown_c.x, tp.y - crown_c.y) / max(1.0, 4.4 * s_w)
                core_norm = _clamp01(math.hypot(radial, (tp.z - crown_c.z) / max(1.0, 4.0 * s_h)))
                cav = _clamp01(0.38 + 0.62 * (0.42 * min(1.0, rf) + 0.58 * core_norm))
                sky = _clamp01(0.56 + 0.44 * _clamp01((tp.z - (origin.z + 2.0 * s_h)) / max(1.0, 8.0 * s_h)))
                tip_exp = _clamp01(0.36 + 0.64 * (0.55 * core_norm + 0.45 * (1.0 if is_fringe else 0.55)))
                sr = (self.rng.uniform(0.28, 0.48) if is_fringe else self.rng.uniform(0.42, 0.68)) * (0.65 * s_w + 0.35 * s_h)
                self.add_leaf_tuft(
                    tp,
                    rx=sr * self.rng.uniform(1.05, 1.38),
                    ry=sr * self.rng.uniform(0.82, 1.16),
                    rz=sr * self.rng.uniform(0.46, 0.70),
                    lobe_center=lc,
                    tree_crown_center=crown_c,
                    cavity_ao=cav,
                    sky_exp=sky,
                    hue_seed=hue_seed,
                    tip_exp=tip_exp,
                    jag=0.44,
                )

    def add_poplar_tree(self, origin: Vector, height_m: float, width_m: float) -> None:
        """Add a densely clothed columnar Lombardy Poplar spire for >185 m horizon skyline ribbons
        (continuous overlapping foliage column with zero bare-stick gaps!).
        """
        s_h = height_m / 15.0
        s_w = width_m / 3.4
        crown_c = origin + Vector((0.0, 0.0, 8.2 * s_h))
        trunk_pts = [
            origin + Vector((0.0, 0.0, -1.4)),
            origin + Vector((0.0, 0.0, 4.0 * s_h)),
            origin + Vector((0.0, 0.0, 9.5 * s_h)),
            origin + Vector((0.0, 0.0, 12.6 * s_h)),
        ]
        self.add_tube(trunk_pts, [0.24 * s_w, 0.16 * s_w, 0.09 * s_w, 0.03 * s_w], sides=5)

        hue_seed = self.rng.uniform(0.18, 0.55)
        for tier in range(18):
            t = tier / 17.0
            tz = (2.0 + t * 12.4) * s_h
            rmax = (1.65 * (math.sin(t * math.pi) ** 0.65) * (1.08 - 0.34 * t) + 0.30) * s_w
            lc = origin + Vector((0.0, 0.0, tz))
            n_tufts = 7 if t < 0.80 else 4
            for k in range(n_tufts):
                ang = (k / float(n_tufts)) * math.tau + tier * 0.7 + self.rng.uniform(-0.25, 0.25)
                rf = self.rng.uniform(0.15, 0.92) * rmax
                tp = lc + Vector((math.cos(ang) * rf, math.sin(ang) * rf, self.rng.uniform(-0.35, 0.45) * s_h))
                cav = _clamp01(0.40 + 0.60 * min(1.0, rf / max(0.3, rmax)))
                sky = _clamp01(0.56 + 0.44 * t)
                tip_exp = _clamp01(0.42 + 0.58 * min(1.0, rf / max(0.3, rmax)))
                sr = self.rng.uniform(0.52, 0.78) * (0.55 * s_w + 0.45 * s_h) * (1.0 - 0.32 * t)
                self.add_leaf_tuft(
                    tp, rx=sr * 0.96, ry=sr * 0.96, rz=sr * 1.48,
                    lobe_center=lc, tree_crown_center=crown_c,
                    cavity_ao=cav, sky_exp=sky, hue_seed=hue_seed, tip_exp=tip_exp, jag=0.38,
                )

    def add_conifer_tree(
        self,
        origin: Vector,
        height_m: float,
        width_m: float,
        lean_xy: tuple[float, float],
        flat_top: bool = False,
    ) -> None:
        """Add one 100%-opaque jagged conifer (Ardennes Norway Spruce / Mie Sugi Cedar spire,
        or irregular flat-topped Scots Pine umbrella crown when flat_top=True) with zero dome blobs!
        """
        s_h = height_m / 11.5
        s_w = width_m / 5.4
        crown_c = origin + Vector((lean_xy[0] * 0.4, lean_xy[1] * 0.4, (6.8 if flat_top else 5.4) * s_h))

        trunk_pts = [
            origin + Vector((0.0, 0.0, -1.8)),
            origin + Vector((lean_xy[0] * 0.16, lean_xy[1] * 0.16, 2.5 * s_h)),
            origin + Vector((lean_xy[0] * 0.42, lean_xy[1] * 0.42, 6.2 * s_h)),
            origin + Vector((lean_xy[0] * 0.68, lean_xy[1] * 0.68, 9.6 * s_h)),
        ]
        self.add_tube(trunk_pts, [0.30 * s_w, 0.21 * s_w, 0.12 * s_w, 0.035 * s_w], sides=5)

        base_yaw = self.rng.uniform(0.0, math.tau)
        if flat_top:
            # Irregular open-crowned Scots Pine: exposed reddish lower trunk + layered spreading upper boughs
            hue_seed = self.rng.uniform(0.15, 0.85)
            tiers = [
                (5.2, 2.55, 8, 0.62),
                (6.4, 2.85, 9, 0.66),
                (7.6, 2.70, 9, 0.62),
                (8.7, 2.25, 8, 0.56),
                (9.7, 1.55, 6, 0.50),
                (10.5, 0.85, 4, 0.44),
            ]
            for ti, (tz_r, r_tier, n_tufts, sr_base) in enumerate(tiers):
                tz = tz_r * s_h
                lc = origin + Vector((lean_xy[0] * (tz_r / 11.5), lean_xy[1] * (tz_r / 11.5), tz))
                for k in range(n_tufts):
                    ang = base_yaw + (k / float(n_tufts)) * math.tau + ti * 0.55 + self.rng.uniform(-0.28, 0.28)
                    rad = r_tier * s_w * self.rng.uniform(0.45, 1.08)
                    tp = lc + Vector((math.cos(ang) * rad, math.sin(ang) * rad, self.rng.uniform(-0.32, 0.40) * s_h))
                    t_norm = _clamp01((tz_r - 4.8) / 6.0)
                    cav = _clamp01(0.38 + 0.62 * min(1.0, rad / max(0.4, r_tier * s_w)))
                    sky = _clamp01(0.54 + 0.46 * t_norm)
                    tip = _clamp01(0.40 + 0.60 * min(1.0, rad / max(0.4, r_tier * s_w)))
                    sr = sr_base * self.rng.uniform(0.84, 1.20) * (0.60 * s_w + 0.40 * s_h)
                    self.add_leaf_tuft(
                        tp, rx=sr * 1.25, ry=sr * 1.05, rz=sr * 0.54,
                        lobe_center=lc, tree_crown_center=crown_c,
                        cavity_ao=cav, sky_exp=sky, hue_seed=hue_seed, tip_exp=tip, jag=0.46,
                    )
            return

        # Pyramidal multi-whorl Norway Spruce / Japanese Sugi Cedar with drooping boughs & jagged spire tip!
        hue_seed = self.rng.uniform(0.08, 0.92)
        n_whorls = 11
        for wi in range(n_whorls):
            t = wi / float(n_whorls - 1)
            tz = (1.55 + t * 9.35) * s_h
            # Authentic conical taper with fuller lower drooping skirt and crisp leader spire
            profile = ((1.0 - t) ** 0.78) * (1.0 + 0.14 * math.sin(t * math.pi * 2.0))
            r_whorl = (2.85 * profile + 0.22) * s_w
            lc = origin + Vector((lean_xy[0] * t * 0.7, lean_xy[1] * t * 0.7, tz))
            n_boughs = max(3, int(round(8.5 * (1.0 - 0.62 * t))))
            for bi in range(n_boughs):
                ang = base_yaw + (bi / float(n_boughs)) * math.tau + wi * 0.68 + self.rng.uniform(-0.22, 0.22)
                # Inner + outer drooping needle spray along each whorl bough
                steps = 2 if r_whorl > 1.15 * s_w else 1
                for st in range(steps):
                    frac = 0.52 if (steps == 2 and st == 0) else self.rng.uniform(0.86, 1.14)
                    rad = r_whorl * frac
                    droop = -0.34 * rad * (1.0 - 0.75 * t)
                    tp = lc + Vector((
                        math.cos(ang) * rad,
                        math.sin(ang) * rad,
                        droop + self.rng.uniform(-0.18, 0.22) * s_h,
                    ))
                    cav = _clamp01(0.36 + 0.64 * min(1.0, frac))
                    sky = _clamp01(0.50 + 0.50 * t)
                    tip = _clamp01(0.34 + 0.66 * (0.55 * min(1.0, frac) + 0.45 * t))
                    sr = self.rng.uniform(0.42, 0.64) * (1.0 - 0.52 * t) * (0.62 * s_w + 0.38 * s_h)
                    self.add_leaf_tuft(
                        tp,
                        rx=sr * self.rng.uniform(1.12, 1.44),
                        ry=sr * self.rng.uniform(0.84, 1.12),
                        rz=sr * self.rng.uniform(0.52, 0.80),
                        lobe_center=lc,
                        tree_crown_center=crown_c,
                        cavity_ao=cav,
                        sky_exp=sky,
                        hue_seed=hue_seed,
                        tip_exp=tip,
                        jag=0.46,
                    )
        # Sharp vertical spire apex leader tuft
        apex = origin + Vector((lean_xy[0] * 0.72, lean_xy[1] * 0.72, 11.25 * s_h))
        sr_top = 0.34 * (0.5 * s_w + 0.5 * s_h)
        self.add_leaf_tuft(
            apex, rx=sr_top * 0.72, ry=sr_top * 0.72, rz=sr_top * 1.95,
            lobe_center=apex - Vector((0.0, 0.0, 0.6 * s_h)), tree_crown_center=crown_c,
            cavity_ao=0.92, sky_exp=0.98, hue_seed=hue_seed, tip_exp=0.96, jag=0.36,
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


def build_far_grove(name: str, species_tag: str, seed: int, include_poplar: bool = False) -> dict:
    """4-tree fused heterogeneous opaque broadleaf woodland grove (~18 m x 18 m)."""
    b = LeafBedOpaqueBuilder(seed)
    trees = [
        (Vector((-4.3, -3.5, 0.0)), 11.4, 9.6, (+0.45, -0.35)),
        (Vector((+4.4, -2.8, 0.0)), 10.4, 8.8, (-0.30, +0.40)),
        (Vector((-3.0, +4.2, 0.0)), 12.2, 10.0, (+0.25, +0.30)),
    ]
    for orig, h, w, lean in trees:
        b.add_broadleaf_tree(orig, h, w, lean)
    if include_poplar:
        # Authentic Parco di Monza vertical Lombardy Poplar spire rising slightly above broadleaf grove
        b.add_poplar_tree(Vector((+3.9, +3.7, 0.0)), height_m=15.8, width_m=3.6)
    else:
        b.add_broadleaf_tree(Vector((+3.8, +3.9, 0.0)), 9.8, 8.6, (-0.40, -0.25))
    tris, bounds_cm = b.export_fbx(name)
    return {"name": name, "kind": "grove", "species": species_tag, "triangles": tris, "bounds_cm": bounds_cm}


def build_skyline_broadleaf_ribbon(name: str, species_tag: str, seed: int) -> dict:
    """58 m wide layered opaque broadleaf forest treeline ribbon with tall Lombardy Poplar accents
    (replaces legacy 324 origami prism walls cleanly across Lesmo & 305 m aerial overview!).
    """
    b = LeafBedOpaqueBuilder(seed)
    rng = Random(seed + 55)
    for i in range(11):
        u = -1.0 + 2.0 * (i / 10.0)
        cx = u * 26.5 + rng.uniform(-1.1, 1.1)
        cy = rng.uniform(-2.8, 2.8)
        if i in (3, 8):
            b.add_poplar_tree(Vector((cx, cy, -0.4)), height_m=rng.uniform(21.5, 25.0), width_m=rng.uniform(4.2, 4.9))
        else:
            h = rng.uniform(12.5, 19.2)
            w = rng.uniform(9.2, 13.0)
            b.add_broadleaf_tree(Vector((cx, cy, -0.4)), h, w, (rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5)))
    tris, bounds_cm = b.export_fbx(name)
    return {"name": name, "kind": "skyline", "species": species_tag, "triangles": tris, "bounds_cm": bounds_cm}


def build_hero_spruce(out_name: str, species_tag: str, seed: int, xy_mul: float = 1.38, yaw_deg: float = 0.0) -> dict:
    """Build a 3-slot Dual-Layer Hybrid Nanite Norway Spruce (652321a0) normalized to 10.0 m
    with conical 0.33x recessed Early-Z core + 3D Volumetric Canopy Lightfield.
    """
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(SPRUCE_GLTF))
    bpy.context.view_layer.update()

    objs = {o.name: o for o in bpy.data.objects if o.type == "MESH"}
    for o in objs.values():
        mw = o.matrix_world.copy()
        o.parent = None
        o.matrix_world = mw
    bpy.context.view_layer.update()
    for o in objs.values():
        o.data.transform(o.matrix_world)
        o.matrix_world = Matrix.Identity(4)

    bark_names = ["Picea_abies_HD_Picea abies bark 1_0", "Picea_abies_HD_Picea branch_0"]
    bark_parts = [objs[n] for n in bark_names if n in objs]
    leaf_bands = [
        ("Picea_abies_HD_Picea fol 1_0", 0, 341),
        ("Picea_abies_HD_Picea fol 2_0", 341, 682),
        ("Picea_abies_HD_Picea fol 2 short_0", 682, 1024),
        ("Picea_abies_HD_Picea fol 1 dying_0", 0, 341),
        ("Picea_abies_HD_Picea fol 2 short dying_0", 682, 1024),
    ]
    leaf_parts = []
    for mn, x0, x1 in leaf_bands:
        if mn not in objs:
            continue
        o = objs[mn]
        u0 = (x0 + 2.0) / 1024.0
        u1 = (x1 - 2.0) / 1024.0
        if o.data.uv_layers.active:
            for uvel in o.data.uv_layers.active.data:
                u = uvel.uv.x % 1.0
                uvel.uv.x = u0 + u * (u1 - u0)
        leaf_parts.append(o)

    mat_bark = bpy.data.materials.new("Bark")
    mat_core = bpy.data.materials.new("Core")
    mat_leaf = bpy.data.materials.new("Leaves")

    bpy.ops.object.select_all(action="DESELECT")
    for o in bark_parts:
        o.data.materials.clear(); o.data.materials.append(mat_bark); o.select_set(True)
    bpy.context.view_layer.objects.active = bark_parts[0]
    if len(bark_parts) > 1:
        bpy.ops.object.join()
    bark_o = bpy.context.view_layer.objects.active

    bpy.ops.object.select_all(action="DESELECT")
    for o in leaf_parts:
        o.data.materials.clear(); o.data.materials.append(mat_leaf); o.select_set(True)
    bpy.context.view_layer.objects.active = leaf_parts[0]
    if len(leaf_parts) > 1:
        bpy.ops.object.join()
    leaf_o = bpy.context.view_layer.objects.active

    # Keep Nanite disk footprint lean (~24k tris for outer needles) while preserving crisp boughs
    leaf_o.data.calc_loop_triangles()
    if len(leaf_o.data.loop_triangles) > 24000:
        mod = leaf_o.modifiers.new("Decimate", "DECIMATE")
        mod.ratio = 22500.0 / float(len(leaf_o.data.loop_triangles))
        bpy.ops.object.modifier_apply(modifier=mod.name)

    all_pts = [v.co for o in (bark_o, leaf_o) for v in o.data.vertices]
    lo_z = min(p.z for p in all_pts); hi_z = max(p.z for p in all_pts)
    height = max(0.5, hi_z - lo_z)
    foot = [v.co for v in bark_o.data.vertices if v.co.z <= lo_z + height * 0.08] or all_pts
    cx = sum(p.x for p in foot) / len(foot); cy = sum(p.y for p in foot) / len(foot)
    scale = 10.0 / height
    norm_xf = (
        Matrix.Translation((0.0, 0.0, -0.45))
        @ Matrix.Rotation(math.radians(yaw_deg), 4, "Z")
        @ Matrix.Diagonal((scale * xy_mul, scale * xy_mul, scale, 1.0))
        @ Matrix.Translation((-cx, -cy, -lo_z))
    )
    for o in (bark_o, leaf_o):
        o.data.transform(norm_xf)
        o.data.update()

    leaf_pts = np.array([[v.co.x, v.co.y, v.co.z] for v in leaf_o.data.vertices], dtype=np.float32)
    z_min_fol = float(leaf_pts[:, 2].min()); z_max_fol = float(leaf_pts[:, 2].max())
    crown_center = leaf_pts.mean(axis=0)
    crown_half = np.maximum(np.percentile(np.abs(leaf_pts - crown_center[None, :]), 90, axis=0), 0.85)
    lobe_centers, lobe_radii, lobe_counts = _kmeans_lobes(leaf_pts, k=12, seed=seed)

    core_o, core_spheres = _build_opaque_core_object(
        lobe_centers, lobe_radii, lobe_counts, crown_center, crown_half,
        z_min_fol, z_max_fol, seed + 101, mat_core, core_radius_ratio=0.33, min_skirt_frac=0.20,
    )
    before_f, after_f = _prune_buried_leaf_faces(leaf_o, core_spheres)
    pruned_pct = (1.0 - after_f / max(1, before_f)) * 100.0

    bpy.ops.object.select_all(action="DESELECT")
    for o in (bark_o, core_o, leaf_o):
        o.select_set(True)
    bpy.context.view_layer.objects.active = bark_o
    bpy.ops.object.join()
    tree = bpy.context.view_layer.objects.active
    tree.name = out_name; tree.data.name = out_name
    assert set(m.name for m in tree.data.materials) == {"Bark", "Core", "Leaves"}

    _bake_volumetric_lightfield_and_bent_normals(
        tree, lobe_centers, lobe_radii, crown_center, crown_half, z_min_fol, z_max_fol, seed + 303, has_core=True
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
    tree.select_set(True); bpy.context.view_layer.objects.active = tree
    bpy.ops.export_scene.fbx(
        filepath=str(OUT / f"{out_name}.fbx"),
        use_selection=True, object_types={"MESH"}, mesh_smooth_type="FACE", colors_type="LINEAR", bake_anim=False,
    )
    print(f"  SPRUCE {out_name}: total={total_tris} tris (bark={slot_tris['bark']} core={slot_tris['core']} leaves={slot_tris['leaves']}, pruned={pruned_pct:.1f}%) bounds_cm={bounds_cm}")
    return {"name": out_name, "kind": "hero", "species": species_tag, "triangles": total_tris, "slot_triangles": slot_tris, "bounds_cm": bounds_cm}


def build_hero_sugi(out_name: str = "SM_HybridSugi_Tall", species_tag: str = "HybridSugi", seed: int = 7201, xy_mul: float = 1.50) -> dict:
    """Build a 3-slot Dual-Layer Hybrid Nanite Japanese Sugi Cedar (91b5bbde) normalized to 10.0 m
    with UV-split Bark/Leaves, fuller lower skirt, conical 0.33x recessed Early-Z core & Lightfield.
    """
    import bmesh

    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(SUGI_GLTF))
    bpy.context.view_layer.update()

    objs = {o.name: o for o in bpy.data.objects if o.type == "MESH"}
    src = objs["Object_4"]
    mw = src.matrix_world.copy(); src.parent = None; src.matrix_world = mw
    bpy.context.view_layer.update()
    src.data.transform(src.matrix_world); src.matrix_world = Matrix.Identity(4)

    # Duplicate rotated lower companion skirt so Mie hillsides never show bare lower trunks
    bpy.ops.object.select_all(action="DESELECT")
    src.select_set(True); bpy.context.view_layer.objects.active = src
    bpy.ops.object.duplicate()
    skirt = bpy.context.view_layer.objects.active
    pts0 = [v.co for v in src.data.vertices]
    lo_z0 = min(p.z for p in pts0)
    cx0 = 0.5 * (min(p.x for p in pts0) + max(p.x for p in pts0))
    cy0 = 0.5 * (min(p.y for p in pts0) + max(p.y for p in pts0))
    skirt_xf = (
        Matrix.Translation((cx0, cy0, lo_z0))
        @ Euler((0.0, 0.0, math.radians(118.0)), "XYZ").to_matrix().to_4x4()
        @ Matrix.Diagonal((1.08, 1.08, 0.72, 1.0))
        @ Matrix.Translation((-cx0, -cy0, -lo_z0))
    )
    skirt.data.transform(skirt_xf); skirt.data.update()

    bpy.ops.object.select_all(action="DESELECT")
    src.select_set(True); skirt.select_set(True); bpy.context.view_layer.objects.active = src
    bpy.ops.object.join()
    combined = bpy.context.view_layer.objects.active

    # Normalize to 10.0 m tall, root sunk -0.45 m
    all_pts = [v.co for v in combined.data.vertices]
    lo_z = min(p.z for p in all_pts); hi_z = max(p.z for p in all_pts)
    height = max(0.5, hi_z - lo_z)
    foot = [p for p in all_pts if p.z <= lo_z + height * 0.08] or all_pts
    cx = sum(p.x for p in foot) / len(foot); cy = sum(p.y for p in foot) / len(foot)
    scale = 10.0 / height
    norm_xf = (
        Matrix.Translation((0.0, 0.0, -0.45))
        @ Matrix.Diagonal((scale * xy_mul, scale * xy_mul, scale, 1.0))
        @ Matrix.Translation((-cx, -cy, -lo_z))
    )
    combined.data.transform(norm_xf); combined.data.update()

    # Split combined Sugi into separate bark_o (uv.y < 0.26) and leaf_o (uv.y >= 0.26)
    def _filter_faces(orig_obj: bpy.types.Object, keep_bark: bool, name: str, mat: bpy.types.Material) -> bpy.types.Object:
        me = orig_obj.data.copy()
        me.name = name
        bm = bmesh.new(); bm.from_mesh(me)
        uv_l = bm.loops.layers.uv.active
        del_faces = []
        for f in bm.faces:
            avg_v = sum(l[uv_l].uv.y for l in f.loops) / max(1, len(f.loops))
            is_bark = avg_v < 0.26
            if is_bark != keep_bark:
                del_faces.append(f)
        if del_faces:
            bmesh.ops.delete(bm, geom=del_faces, context="FACES")
        bm.to_mesh(me); bm.free()
        me.materials.clear(); me.materials.append(mat); me.update()
        o = bpy.data.objects.new(name, me)
        bpy.context.collection.objects.link(o)
        return o

    mat_bark = bpy.data.materials.new("Bark")
    mat_core = bpy.data.materials.new("Core")
    mat_leaf = bpy.data.materials.new("Leaves")
    bark_o = _filter_faces(combined, True, "SugiBark", mat_bark)
    leaf_o = _filter_faces(combined, False, "SugiLeaves", mat_leaf)
    bpy.data.objects.remove(combined, do_unlink=True)

    leaf_pts = np.array([[v.co.x, v.co.y, v.co.z] for v in leaf_o.data.vertices], dtype=np.float32)
    z_min_fol = float(leaf_pts[:, 2].min()); z_max_fol = float(leaf_pts[:, 2].max())
    crown_center = leaf_pts.mean(axis=0)
    crown_half = np.maximum(np.percentile(np.abs(leaf_pts - crown_center[None, :]), 90, axis=0), 0.85)
    lobe_centers, lobe_radii, lobe_counts = _kmeans_lobes(leaf_pts, k=12, seed=seed)

    core_o, core_spheres = _build_opaque_core_object(
        lobe_centers, lobe_radii, lobe_counts, crown_center, crown_half,
        z_min_fol, z_max_fol, seed + 101, mat_core, core_radius_ratio=0.33, min_skirt_frac=0.20,
    )
    before_f, after_f = _prune_buried_leaf_faces(leaf_o, core_spheres)
    pruned_pct = (1.0 - after_f / max(1, before_f)) * 100.0

    bpy.ops.object.select_all(action="DESELECT")
    for o in (bark_o, core_o, leaf_o):
        o.select_set(True)
    bpy.context.view_layer.objects.active = bark_o
    bpy.ops.object.join()
    tree = bpy.context.view_layer.objects.active
    tree.name = out_name; tree.data.name = out_name
    assert set(m.name for m in tree.data.materials) == {"Bark", "Core", "Leaves"}

    _bake_volumetric_lightfield_and_bent_normals(
        tree, lobe_centers, lobe_radii, crown_center, crown_half, z_min_fol, z_max_fol, seed + 303, has_core=True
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
    tree.select_set(True); bpy.context.view_layer.objects.active = tree
    bpy.ops.export_scene.fbx(
        filepath=str(OUT / f"{out_name}.fbx"),
        use_selection=True, object_types={"MESH"}, mesh_smooth_type="FACE", colors_type="LINEAR", bake_anim=False,
    )
    print(f"  SUGI {out_name}: total={total_tris} tris (bark={slot_tris['bark']} core={slot_tris['core']} leaves={slot_tris['leaves']}, pruned={pruned_pct:.1f}%) bounds_cm={bounds_cm}")
    return {"name": out_name, "kind": "hero", "species": species_tag, "triangles": total_tris, "slot_triangles": slot_tris, "bounds_cm": bounds_cm}


def build_conifer_far_grove(name: str, species_tag: str, seed: int, flat_top_mix: bool = False) -> dict:
    """4-tree fused 100%-opaque conifer Far Grove (~17 m x 17 m, roots sunk -1.8 m for steep slopes)."""
    b = LeafBedOpaqueBuilder(seed)
    trees = [
        (Vector((-3.9, -3.4, 0.0)), 13.6, 5.8, (+0.25, -0.20), flat_top_mix),
        (Vector((+4.1, -2.6, 0.0)), 12.2, 5.2, (-0.20, +0.25), False),
        (Vector((-2.7, +3.9, 0.0)), 14.8, 6.0, (+0.18, +0.22), flat_top_mix),
        (Vector((+3.5, +3.5, 0.0)), 11.6, 5.0, (-0.25, -0.18), False),
    ]
    for orig, h, w, lean, is_flat in trees:
        b.add_conifer_tree(orig, h, w, lean, flat_top=is_flat)
    tris, bounds_cm = b.export_fbx(name)
    return {"name": name, "kind": "grove", "species": species_tag, "triangles": tris, "bounds_cm": bounds_cm}


def build_skyline_conifer_ribbon(name: str, species_tag: str, seed: int) -> dict:
    """58 m wide jagged 100%-opaque conifer skyline ridge ribbon (replaces legacy origami
    SM_ArchKit_Skyline_FarTreeWall on Spa-Francorchamps and Suzuka Circuit!).
    """
    b = LeafBedOpaqueBuilder(seed)
    rng = Random(seed + 77)
    for i in range(12):
        u = -1.0 + 2.0 * (i / 11.0)
        cx = u * 26.8 + rng.uniform(-0.9, 0.9)
        cy = rng.uniform(-2.6, 2.6)
        h = rng.uniform(14.5, 23.2)
        w = rng.uniform(5.8, 7.6)
        b.add_conifer_tree(Vector((cx, cy, -0.6)), h, w, (rng.uniform(-0.35, 0.35), rng.uniform(-0.35, 0.35)), flat_top=(i in (4, 9)))
    tris, bounds_cm = b.export_fbx(name)
    return {"name": name, "kind": "skyline", "species": species_tag, "triangles": tris, "bounds_cm": bounds_cm}


def main() -> None:
    for req in (OAK_GLB, MAPLE_GLTF, BIRCH_GLTF, SPRUCE_GLTF, PINE_GLTF, SUGI_GLTF):
        assert req.exists(), f"Missing Sketchfab source pack: {req}"

    manifest = {"textures": {}, "meshes": []}

    print("=== 1. Extracting & Synthesizing Shared PBR Atlases + Opaque Leaf-Bed Textures (6 species total) ===")
    manifest["textures"]["HybridOak"] = _extract_pack_textures(
        OAK_GLB, "HybridOak",
        max_leaf_res=1024, max_leaf_orm_res=512,
        max_bark_res=1024, max_bark_orm_res=512,
        core_res=1024, core_orm_res=512, seed=101,
    )
    manifest["textures"]["HybridBeech"] = _extract_pack_textures(
        MAPLE_GLTF, "HybridBeech",
        max_leaf_res=2048, max_leaf_orm_res=1024,
        max_bark_res=1024, max_bark_orm_res=512,
        core_res=1024, core_orm_res=512, seed=202,
    )
    manifest["textures"]["HybridBirch"] = _extract_pack_textures(
        BIRCH_GLTF, "HybridBirch",
        max_leaf_res=1024, max_leaf_orm_res=512,
        max_bark_res=1024, max_bark_orm_res=512,
        core_res=1024, core_orm_res=512, seed=303,
        bark_mat_name="Birch_bark", leaf_mat_name="Birch_Atlas",
        dilate_iters=1, alpha_gamma=0.80, core_norm_res=512,
        default_bark_rough=0.78, default_leaf_rough=0.62,
    )
    manifest["textures"]["HybridSpruce"] = _extract_spruce_textures(seed=404)
    manifest["textures"]["HybridPine"] = _extract_pack_textures(
        PINE_GLTF, "HybridPine",
        max_leaf_res=1024, max_leaf_orm_res=512,
        max_bark_res=512, max_bark_orm_res=512,
        core_res=1024, core_orm_res=512, seed=606,
        bark_mat_name="Tree_0Mat", leaf_mat_name="Tree_1Mat",
        dilate_iters=2, alpha_gamma=0.68, core_norm_res=512,
        default_bark_rough=0.84, default_leaf_rough=0.70,
    )
    manifest["textures"]["HybridSugi"] = _extract_sugi_textures(seed=505)

    print("=== 2. Building Dual-Layer Hybrid Nanite Hero Trees (Broadleaf + Birch + Conifers, Core 0.33x) ===")
    hero_specs = [
        (OAK_GLB,    "Large_oak_tree_001_LOD0_Bark_Mat_0", "Large_oak_tree_001_LOD0_Cluster_Mat_0", "SM_HybridOak_Spread",   "HybridOak",   1001, 1.04),
        (OAK_GLB,    "Large_oak_tree_002_LOD0_Bark_Mat_0", "Large_oak_tree_002_LOD0_Cluster_Mat_0", "SM_HybridOak_Tall",     "HybridOak",   1002, 1.00),
        (OAK_GLB,    "Large_oak_tree_003_LOD0_Bark_Mat_0", "Large_oak_tree_003_LOD0_Cluster_Mat_0", "SM_HybridOak_Veteran",  "HybridOak",   1003, 1.06),
        (MAPLE_GLTF, "Acer_large_1_LOD0_Bark_Mat_0",       "Acer_large_1_LOD0_Cluster_Mat_0",       "SM_HybridBeech_Broad",  "HybridBeech", 2001, 1.02),
        (MAPLE_GLTF, "Acer_large_2_LOD0_Bark_Mat_0",       "Acer_large_2_LOD0_Cluster_Mat_0",       "SM_HybridBeech_Tall",   "HybridBeech", 2002, 1.02),
        (BIRCH_GLTF, "Birch_Birch_bark_0",                 "Birch_Birch_Atlas_0",                   "SM_HybridBirch_Tall",   "HybridBirch", 2501, 1.02),
        (BIRCH_GLTF, "Birch_2_Birch_bark_0",               "Birch_2_Birch_Atlas_0",                 "SM_HybridBirch_Spread", "HybridBirch", 2502, 1.08),
        (PINE_GLTF,  "Tree_0_Tree_0Mat_0",                 "Tree_1_Tree_1Mat_0",                    "SM_HybridPine_Tall",    "HybridPine",  7101, 1.32),
    ]
    for pack, b_node, l_node, name, sp, seed, xym in hero_specs:
        manifest["meshes"].append(build_hero_dual_layer_tree(pack, b_node, l_node, name, sp, seed, xym))

    manifest["meshes"].append(build_hero_spruce("SM_HybridSpruce_Tall",  "HybridSpruce", seed=7001, xy_mul=1.38, yaw_deg=0.0))
    manifest["meshes"].append(build_hero_spruce("SM_HybridSpruce_Broad", "HybridSpruce", seed=7002, xy_mul=1.52, yaw_deg=124.0))
    manifest["meshes"].append(build_hero_sugi("SM_HybridSugi_Tall",      "HybridSugi",   seed=7201, xy_mul=1.50))

    print("=== 3. Building Hybrid Lombardy Poplar & Multi-Story Edge Sapling (Artist CC-BY Geometry, 0 Extra Textures) ===")
    manifest["meshes"].append(build_hybrid_lombardy_poplar(MAPLE_GLTF, "SM_HybridPoplar_Tall", "HybridPoplar", seed=5001))
    manifest["meshes"].append(build_hybrid_edge_sapling(MAPLE_GLTF, "SM_HybridEdgeSapling", "HybridUnderstory", seed=6001))

    print("=== 4. Building Jagged-Silhouette Opaque 4-Tree Far Groves & Broadleaf/Conifer Skyline Ribbons ===")
    manifest["meshes"].append(build_far_grove("SM_HybridGrove_Oak", "HybridOak", seed=3001, include_poplar=False))
    manifest["meshes"].append(build_far_grove("SM_HybridGrove_Beech", "HybridBeech", seed=3002, include_poplar=False))
    manifest["meshes"].append(build_conifer_far_grove("SM_HybridGrove_Spruce", "HybridSpruce", seed=3101, flat_top_mix=False))
    manifest["meshes"].append(build_conifer_far_grove("SM_HybridGrove_Pine",   "HybridPine",   seed=3102, flat_top_mix=True))
    manifest["meshes"].append(build_conifer_far_grove("SM_HybridGrove_Sugi",   "HybridSugi",   seed=3103, flat_top_mix=False))
    manifest["meshes"].append(build_skyline_broadleaf_ribbon("SM_HybridSkyline_BroadleafWall", "HybridOak", seed=4001))
    manifest["meshes"].append(build_skyline_conifer_ribbon("SM_HybridSkyline_ConiferWall", "HybridSpruce", seed=4101))

    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print(f"=== COMPLETE: wrote {len(manifest['meshes'])} hybrid meshes + manifest to {OUT} ===")


if __name__ == "__main__":
    main()
