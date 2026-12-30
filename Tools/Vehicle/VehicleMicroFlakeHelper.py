"""Visuals 3.0 Wave 2: Mip-filtered stochastic micro-flake normal LUT & ClearCoatBottomNormal helper.

Bakes & imports `/Game/Vehicle/Shared/T_MicroFlakeNormal_256` (256x256 tileable BC5 tangent-space
normal map with hardware mip chain). Replaces unfiltered `floor(LP * 7.5)` box-grid scalar sparkle
aliasing with energy-conserving mip-filtered metallic micro-facet normals routed cleanly into UE 5.9's
`MaterialExpressionClearCoatNormalCustomOutput` (Clear Coat Bottom Normal).
"""

from __future__ import annotations

import math
from pathlib import Path
import struct
import zlib
import unreal as u

SHARED_VEHICLE_DIR = "/Game/Vehicle/Shared"
FLAKE_TEX_NAME = "T_MicroFlakeNormal_256"
FLAKE_TEX_PATH = f"{SHARED_VEHICLE_DIR}/{FLAKE_TEX_NAME}"

ROOT = Path(__file__).resolve().parents[2]
TEMP_DIR = ROOT / "Saved" / "VehicleLUTs"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
lib = u.MaterialEditingLibrary


def _write_rgba_png(path: Path, width: int, height: int, rgba_bytes: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)

    def chunk(tag: bytes, data: bytes) -> bytes:
        crc = zlib.crc32(tag + data) & 0xFFFFFFFF
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0)
    stride = width * 4
    rows = bytearray((stride + 1) * height)
    for y in range(height):
        dst = y * (stride + 1)
        rows[dst] = 0
        rows[dst + 1 : dst + 1 + stride] = rgba_bytes[y * stride : (y + 1) * stride]
    idat = zlib.compress(bytes(rows), level=6)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", idat) + chunk(b"IEND", b"")
    path.write_bytes(png)


def _hash21(ix: int, iy: int, seed: int) -> float:
    h = (ix * 374761393 + iy * 668265263 + seed * 1442695041) & 0xFFFFFFFF
    h = ((h ^ (h >> 13)) * 1274126177) & 0xFFFFFFFF
    h = (h ^ (h >> 16)) & 0xFFFFFFFF
    return (h & 0x00FFFFFF) / float(0x01000000)


def ensure_micro_flake_normal_lut() -> u.Texture2D:
    """Load or bake+import seamless 256x256 mip-filtered metallic micro-flake normal map."""
    if not assets.does_directory_exist(SHARED_VEHICLE_DIR):
        assets.make_directory(SHARED_VEHICLE_DIR)
    if assets.does_asset_exist(FLAKE_TEX_PATH):
        tex = assets.load_asset(FLAKE_TEX_PATH)
        if tex is not None:
            return tex

    # 256x256 seamless Voronoi metallic micro-flakes (~64 flakes per side -> ~0.75 mm flakes at 4.8 cm tile).
    # Each flake gets an independent stochastic tilt in a physical cone (<= 16 deg) so specular glints
    # catch directional light & clearcoat reflections cleanly up close and average to (0,0,1) via hardware mips.
    size = 256
    cells = 64
    pts = [
        [
            (
                gx + 0.15 + 0.70 * _hash21(gx, gy, 103),
                gy + 0.15 + 0.70 * _hash21(gx, gy, 293),
                # Stochastic flake tilt (nx, ny) within cone + flake sparkle probability
                (_hash21(gx, gy, 541) - 0.5) * 0.52,
                (_hash21(gx, gy, 769) - 0.5) * 0.52,
                1.0 if _hash21(gx, gy, 997) > 0.35 else 0.35,
            )
            for gx in range(cells)
        ]
        for gy in range(cells)
    ]

    buf = bytearray(size * size * 4)
    for y in range(size):
        fy = ((y + 0.5) / size) * cells
        cy = int(fy)
        row_off = y * size
        for x in range(size):
            fx = ((x + 0.5) / size) * cells
            cx = int(fx)
            d_min = 9.0
            best_nx, best_ny = 0.0, 0.0
            for oy in (-1, 0, 1):
                ny = (cy + oy) % cells
                wy = cy + oy - ny
                row = pts[ny]
                for ox in (-1, 0, 1):
                    nx = (cx + ox) % cells
                    wx = cx + ox - nx
                    px, py, fnx, fny, w = row[nx]
                    dx = fx - (px + wx)
                    dy = fy - (py + wy)
                    d2 = dx * dx + dy * dy
                    if d2 < d_min:
                        d_min = d2
                        best_nx = fnx * w
                        best_ny = fny * w
            nz = math.sqrt(max(1.0 - best_nx * best_nx - best_ny * best_ny, 0.25))
            inv_l = 1.0 / math.sqrt(best_nx * best_nx + best_ny * best_ny + nz * nz)
            j = (row_off + x) * 4
            buf[j + 0] = int(max(0.0, min(1.0, (best_nx * inv_l) * 0.5 + 0.5)) * 255.0 + 0.5)
            buf[j + 1] = int(max(0.0, min(1.0, (best_ny * inv_l) * 0.5 + 0.5)) * 255.0 + 0.5)
            buf[j + 2] = int(max(0.0, min(1.0, (nz * inv_l) * 0.5 + 0.5)) * 255.0 + 0.5)
            buf[j + 3] = 255

    png_path = TEMP_DIR / f"{FLAKE_TEX_NAME}.png"
    _write_rgba_png(png_path, size, size, bytes(buf))

    task = u.AssetImportTask()
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", False)
    task.set_editor_property("filename", str(png_path.resolve()))
    task.set_editor_property("destination_path", SHARED_VEHICLE_DIR)
    task.set_editor_property("destination_name", FLAKE_TEX_NAME)
    tools.import_asset_tasks([task])

    tex = assets.load_asset(FLAKE_TEX_PATH)
    assert tex is not None, f"Failed importing {FLAKE_TEX_PATH}"
    tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_NORMALMAP)
    tex.set_editor_property("srgb", False)
    tex.set_editor_property("filter", u.TextureFilter.TF_TRILINEAR)
    tex.set_editor_property("address_x", u.TextureAddress.TA_WRAP)
    tex.set_editor_property("address_y", u.TextureAddress.TA_WRAP)
    tex.set_editor_property("mip_gen_settings", u.TextureMipGenSettings.TMGS_FROM_TEXTURE_GROUP)
    assert assets.save_loaded_asset(tex, False), f"Failed saving {FLAKE_TEX_PATH}"
    u.log(f"[MicroFlake30] Baked & saved {FLAKE_TEX_PATH} ({size}x{size} BC5 mip-filtered)")
    return tex


def create_flake_tex_object(mat, x: int, y: int):
    tex = ensure_micro_flake_normal_lut()
    node = lib.create_material_expression(mat, u.MaterialExpressionTextureObjectParameter, x, y)
    node.set_editor_property("parameter_name", "MicroFlakeNormalTex")
    node.set_editor_property("texture", tex)
    node.set_editor_property("sampler_type", u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    return node


def wire_clearcoat_bottom_normal(mat, bottom_normal_node, x: int, y: int):
    """Connect a tangent-space normal expression to UE 5.9 ClearCoatNormalCustomOutput."""
    cc_out = lib.create_material_expression(mat, u.MaterialExpressionClearCoatNormalCustomOutput, x, y)
    assert lib.connect_material_expressions(bottom_normal_node, "", cc_out, "Input"), (
        "Failed connecting ClearCoatNormalCustomOutput Input"
    )
    return cc_out
