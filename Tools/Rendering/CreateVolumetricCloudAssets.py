"""Generate Visuals 3.0 Wave 1 + Visuals 3.2A 3D VolumeTexture Volumetric Cloud Assets.

Creates & saves under /Game/Rendering/Clouds/:
  1. T_CloudWeatherMap_512  — 512x512 seamless periodic RGBA8 macro cloud weather map:
       R = Low Cumulus / Stratocumulus coverage field
       G = High Cirrus / Altostratus wispy wind-sheared streaks
       B = Cloud vertical anvil / height profile
       A = Macro density / moisture modulation
  2. T_CloudVolume_64       — Visuals 3.2A 64x64x64 seamless 3D Perlin-Worley VolumeTexture
       (R8 / TC_GRAYSCALE, 0.25 MB static VRAM, 0 MB RT pool) for authentic 3D cumulus
       cauliflower vertical relief from ground, TV, and elevated Showcase cameras.
  3. M_TourVolumetricClouds — Custom UE 5.9 MD_Volume VolumetricCloud master material:
       - Two distinct atmospheric altitude strata (Low Cumulus + High Cirrus)
       - True 3D trilinear VolumeTexture raymarch erosion at the same 48 view steps
       - Dual-lobe Henyey-Greenstein silver-lining (PhaseG=+0.72, PhaseG2=-0.25) +
         Beer-Powder multiple scattering via VolumetricAdvancedOutput (ConservativeDensity
         kept unconnected to preserve UE 5.9 SkyLight NaN workaround)
       - Wind-coupled UV advection driven by MPC_TourWeather (WeatherTime + WindAndCamVel),
         strictly frozen when WindAdvectScale==0 or WeatherTime is frozen (RenderStability <= 1.40)

Run headless:
  UnrealEditor-Cmd.exe UnrealTour.uproject -NullRHI -nosound -unattended -nosplash -nop4 \
      -run=pythonscript -script=Tools/Rendering/CreateVolumetricCloudAssets.py
"""

from __future__ import annotations

import math
from pathlib import Path
import struct
import zlib
import unreal as u

CLOUD_DIR = "/Game/Rendering/Clouds"
WEATHER_MPC_PATH = "/Game/Rendering/MPC_TourWeather"
ROOT = Path(__file__).resolve().parents[2]
TEMP_DIR = ROOT / "Saved" / "CloudAssets"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary


def ensure_dir(path: str) -> None:
    if not assets.does_directory_exist(path):
        assets.make_directory(path)


def write_rgba_png(path: Path, width: int, height: int, rgba_bytes: bytes) -> None:
    assert len(rgba_bytes) == width * height * 4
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


def _clamp01(v: float) -> float:
    return 0.0 if v < 0.0 else (1.0 if v > 1.0 else v)


def _hash21(ix: int, iy: int, seed: int) -> float:
    h = (ix * 374761393 + iy * 668265263 + seed * 1442695041) & 0xFFFFFFFF
    h = ((h ^ (h >> 13)) * 1274126177) & 0xFFFFFFFF
    h = (h ^ (h >> 16)) & 0xFFFFFFFF
    return (h & 0x00FFFFFF) / float(0x01000000)


def _periodic_fbm(size: int, octaves: list[tuple[int, int, float]], seed_base: int) -> list[float]:
    """Periodic anisotropic value-noise FBM with independent X/Y lattice frequencies."""
    out = [0.0] * (size * size)
    w_sum = sum(w for _, _, w in octaves)
    for idx, (fx, fy, w) in enumerate(octaves):
        seed = seed_base + idx * 131
        lat = [[_hash21(gx, gy, seed) for gx in range(fx)] for gy in range(fy)]
        xs = []
        for x in range(size):
            u_val = ((x + 0.5) / size) * fx
            x0 = int(u_val) % fx
            x1 = (x0 + 1) % fx
            tx = u_val - int(u_val)
            tx = tx * tx * (3.0 - 2.0 * tx)
            xs.append((x0, x1, tx))
        wn = w / w_sum
        for y in range(size):
            v_val = ((y + 0.5) / size) * fy
            y0 = int(v_val) % fy
            y1 = (y0 + 1) % fy
            ty = v_val - int(v_val)
            ty = ty * ty * (3.0 - 2.0 * ty)
            r0, r1 = lat[y0], lat[y1]
            row_off = y * size
            for x in range(size):
                x0, x1, tx = xs[x]
                a = r0[x0] + (r0[x1] - r0[x0]) * tx
                b = r1[x0] + (r1[x1] - r1[x0]) * tx
                out[row_off + x] += (a + (b - a) * ty) * wn
    return out


def _periodic_inv_worley(size: int, freq: int, seed: int) -> list[float]:
    """Seamless periodic inverted Worley cellular billow field in [0, 1]."""
    pts = [
        [
            (
                gx + 0.14 + 0.72 * _hash21(gx, gy, seed),
                gy + 0.14 + 0.72 * _hash21(gx, gy, seed + 577),
            )
            for gx in range(freq)
        ]
        for gy in range(freq)
    ]
    out = [0.0] * (size * size)
    for y in range(size):
        fy = ((y + 0.5) / size) * freq
        cy = int(fy)
        row_off = y * size
        for x in range(size):
            fx = ((x + 0.5) / size) * freq
            cx = int(fx)
            d_min = 9.0
            for oy in (-1, 0, 1):
                ny = (cy + oy) % freq
                wy = cy + oy - ny
                row_pts = pts[ny]
                for ox in (-1, 0, 1):
                    nx = (cx + ox) % freq
                    wx = cx + ox - nx
                    px, py = row_pts[nx]
                    dx = fx - (px + wx)
                    dy = fy - (py + wy)
                    d2 = dx * dx + dy * dy
                    if d2 < d_min:
                        d_min = d2
            # Inverted billow: 1 at cell center, 0 at cell boundary
            d = math.sqrt(d_min)
            out[row_off + x] = _clamp01(1.0 - d * 1.15)
    return out


def import_linear_texture(png_path: Path, asset_name: str) -> u.Texture2D:
    task = u.AssetImportTask()
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", False)
    task.set_editor_property("filename", str(png_path.resolve()))
    task.set_editor_property("destination_path", CLOUD_DIR)
    task.set_editor_property("destination_name", asset_name)
    tools.import_asset_tasks([task])

    asset_path = f"{CLOUD_DIR}/{asset_name}"
    tex = assets.load_asset(asset_path)
    assert tex is not None, f"Failed importing {asset_path}"
    tex.set_editor_property("srgb", False)
    tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP)
    tex.set_editor_property("filter", u.TextureFilter.TF_BILINEAR)
    tex.set_editor_property("address_x", u.TextureAddress.TA_WRAP)
    tex.set_editor_property("address_y", u.TextureAddress.TA_WRAP)
    tex.set_editor_property("mip_gen_settings", u.TextureMipGenSettings.TMGS_FROM_TEXTURE_GROUP)
    tex.set_editor_property("never_stream", True)
    assert assets.save_loaded_asset(tex, False), f"Failed saving {asset_path}"
    u.log(f"[Clouds30] Saved {asset_path} ({tex.blueprint_get_size_x()}x{tex.blueprint_get_size_y()})")
    return tex


def bake_cloud_weather_map() -> u.Texture2D:
    """Bake 512x512 seamless macro weather map (R=Cumulus, G=Cirrus wisps, B=Height/Anvil, A=Density)."""
    size = 512
    cumulus = _periodic_fbm(size, [(3, 3, 0.46), (6, 6, 0.30), (12, 12, 0.16), (24, 24, 0.08)], seed_base=101)
    # Anisotropic wind-sheared high cirrus streaks (stretched along wind axis)
    cirrus_a = _periodic_fbm(size, [(2, 8, 0.45), (4, 16, 0.35), (8, 32, 0.20)], seed_base=409)
    cirrus_b = _periodic_fbm(size, [(3, 6, 0.55), (6, 12, 0.45)], seed_base=733)
    anvil = _periodic_fbm(size, [(2, 2, 0.55), (5, 5, 0.30), (10, 10, 0.15)], seed_base=919)
    density = _periodic_fbm(size, [(4, 4, 0.50), (9, 9, 0.32), (18, 18, 0.18)], seed_base=1217)

    buf = bytearray(size * size * 4)
    for i in range(size * size):
        r = _clamp01((cumulus[i] - 0.5) * 1.85 + 0.5)
        g_raw = cirrus_a[i] * 0.72 + cirrus_b[i] * 0.28
        g = _clamp01((g_raw - 0.54) * 2.40 + 0.5)
        b = _clamp01((anvil[i] - 0.5) * 1.50 + 0.55)
        a = _clamp01((density[i] - 0.5) * 1.40 + 0.55)
        j = i * 4
        buf[j + 0] = int(r * 255.0 + 0.5)
        buf[j + 1] = int(g * 255.0 + 0.5)
        buf[j + 2] = int(b * 255.0 + 0.5)
        buf[j + 3] = int(a * 255.0 + 0.5)

    png_path = TEMP_DIR / "T_CloudWeatherMap_512.png"
    write_rgba_png(png_path, size, size, bytes(buf))
    return import_linear_texture(png_path, "T_CloudWeatherMap_512")


def write_r8_volume_dds(path: Path, size: int, r8_bytes: bytes) -> None:
    """Write a DX10 3D VolumeTexture DDS (DXGI_FORMAT_R8_UNORM, size^3 bytes)."""
    assert len(r8_bytes) == size * size * size
    path.parent.mkdir(parents=True, exist_ok=True)
    # DDS_HEADER (124 bytes) + DDS_HEADER_DXT10 (20 bytes)
    dds_flags = 0x1 | 0x2 | 0x4 | 0x8 | 0x1000 | 0x800000  # CAPS|HEIGHT|WIDTH|PITCH|PIXELFORMAT|DEPTH
    caps = 0x1000 | 0x8  # TEXTURE | COMPLEX
    caps2 = 0x200000  # VOLUME
    # DDS_PIXELFORMAT is 32 bytes (dwSize, dwFlags, dwFourCC, dwRGBBitCount, R/G/B/A masks)
    pf = struct.pack("<II4sIIIII", 32, 0x4, b"DX10", 0, 0, 0, 0, 0)
    header = struct.pack(
        "<4sIIIIIII44s32sIIIII",
        b"DDS ",
        124,
        dds_flags,
        size,       # dwHeight
        size,       # dwWidth
        size,       # dwPitchOrLinearSize (row pitch for R8_UNORM)
        size,       # dwDepth
        1,          # dwMipMapCount
        b"\x00" * 44,
        pf,
        caps,
        caps2,
        0,
        0,
        0,
    )
    # DXGI_FORMAT_R8_UNORM = 61, D3D10_RESOURCE_DIMENSION_TEXTURE3D = 4
    dx10 = struct.pack("<IIIII", 61, 4, 0, 1, 0)
    path.write_bytes(header + dx10 + r8_bytes)


def _hash31(ix: int, iy: int, iz: int, seed: int) -> float:
    h = (ix * 374761393 + iy * 668265263 + iz * 2147483647 + seed * 1442695041) & 0xFFFFFFFF
    h = ((h ^ (h >> 13)) * 1274126177) & 0xFFFFFFFF
    h = (h ^ (h >> 16)) & 0xFFFFFFFF
    return (h & 0x00FFFFFF) / float(0x01000000)


def _periodic_value_noise_3d(size: int, freq: int, seed: int) -> list[float]:
    """Seamless 3D periodic value noise on a size^3 grid."""
    lat = [
        [[_hash31(gx, gy, gz, seed) for gx in range(freq)] for gy in range(freq)]
        for gz in range(freq)
    ]
    axis = []
    for i in range(size):
        v = ((i + 0.5) / size) * freq
        i0 = int(v) % freq
        i1 = (i0 + 1) % freq
        t = v - int(v)
        t = t * t * (3.0 - 2.0 * t)
        axis.append((i0, i1, t))
    out = [0.0] * (size * size * size)
    idx = 0
    for z in range(size):
        z0, z1, tz = axis[z]
        p0, p1 = lat[z0], lat[z1]
        for y in range(size):
            y0, y1, ty = axis[y]
            r00, r01 = p0[y0], p0[y1]
            r10, r11 = p1[y0], p1[y1]
            for x in range(size):
                x0, x1, tx = axis[x]
                a0 = r00[x0] + (r00[x1] - r00[x0]) * tx
                a1 = r01[x0] + (r01[x1] - r01[x0]) * tx
                b0 = r10[x0] + (r10[x1] - r10[x0]) * tx
                b1 = r11[x0] + (r11[x1] - r11[x0]) * tx
                c0 = a0 + (a1 - a0) * ty
                c1 = b0 + (b1 - b0) * ty
                out[idx] = c0 + (c1 - c0) * tz
                idx += 1
    return out


def _periodic_inv_worley_3d(size: int, freq: int, seed: int) -> list[float]:
    """Seamless 3D periodic inverted Worley cellular billow field in [0, 1]."""
    pts = [
        [
            [
                (
                    gx + 0.14 + 0.72 * _hash31(gx, gy, gz, seed),
                    gy + 0.14 + 0.72 * _hash31(gx, gy, gz, seed + 577),
                    gz + 0.14 + 0.72 * _hash31(gx, gy, gz, seed + 1153),
                )
                for gx in range(freq)
            ]
            for gy in range(freq)
        ]
        for gz in range(freq)
    ]
    out = [0.0] * (size * size * size)
    inv_size = freq / float(size)
    idx = 0
    for z in range(size):
        fz = (z + 0.5) * inv_size
        cz = int(fz)
        z_nbrs = [((cz + oz) % freq, cz + oz - ((cz + oz) % freq)) for oz in (-1, 0, 1)]
        for y in range(size):
            fy = (y + 0.5) * inv_size
            cy = int(fy)
            y_nbrs = [((cy + oy) % freq, cy + oy - ((cy + oy) % freq)) for oy in (-1, 0, 1)]
            for x in range(size):
                fx = (x + 0.5) * inv_size
                cx = int(fx)
                d_min = 9.0
                for nz, wz in z_nbrs:
                    plane = pts[nz]
                    for ny, wy in y_nbrs:
                        row = plane[ny]
                        for ox in (-1, 0, 1):
                            nx = (cx + ox) % freq
                            wx = cx + ox - nx
                            px, py, pz = row[nx]
                            dx = fx - (px + wx)
                            dy = fy - (py + wy)
                            dz = fz - (pz + wz)
                            d2 = dx * dx + dy * dy + dz * dz
                            if d2 < d_min:
                                d_min = d2
                out[idx] = _clamp01(1.0 - math.sqrt(d_min) * 1.12)
                idx += 1
    return out


def bake_cloud_volume_3d() -> u.VolumeTexture:
    """Visuals 3.2A: Bake 64x64x64 seamless 3D Perlin-Worley cumulus VolumeTexture (R8 = 0.25 MB, 0 MB RT pool)."""
    size = 64
    u.log("[Clouds32A] Baking 64x64x64 3D Perlin-Worley VolumeTexture...")
    w4 = _periodic_inv_worley_3d(size, 4, seed=211)
    w8 = _periodic_inv_worley_3d(size, 8, seed=523)
    w12 = _periodic_inv_worley_3d(size, 12, seed=881)
    p4 = _periodic_value_noise_3d(size, 4, seed=1423)
    p8 = _periodic_value_noise_3d(size, 8, seed=1997)

    buf = bytearray(size * size * size)
    for i in range(size * size * size):
        worley_fbm = w4[i] * 0.56 + w8[i] * 0.30 + w12[i] * 0.14
        perlin_fbm = p4[i] * 0.65 + p8[i] * 0.35
        # Classic Nubis Perlin-Worley remap: rounded puffy 3D cauliflower billows with crisp eroded cavities
        pw = _clamp01(worley_fbm * 0.72 + perlin_fbm * 0.28)
        pw = _clamp01((pw - 0.16) / 0.76)
        buf[i] = int(pw * 255.0 + 0.5)

    dds_path = TEMP_DIR / "T_CloudVolume_64.dds"
    write_r8_volume_dds(dds_path, size, bytes(buf))

    task = u.AssetImportTask()
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", False)
    task.set_editor_property("filename", str(dds_path.resolve()))
    task.set_editor_property("destination_path", CLOUD_DIR)
    task.set_editor_property("destination_name", "T_CloudVolume_64")
    tools.import_asset_tasks([task])

    asset_path = f"{CLOUD_DIR}/T_CloudVolume_64"
    vtex = assets.load_asset(asset_path)
    assert vtex is not None and isinstance(vtex, u.VolumeTexture), f"Expected VolumeTexture at {asset_path}, got {type(vtex)}"
    vtex.set_editor_property("srgb", False)
    vtex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_GRAYSCALE)
    vtex.set_editor_property("address_mode", u.TextureAddress.TA_WRAP)
    vtex.set_editor_property("mip_gen_settings", u.TextureMipGenSettings.TMGS_NO_MIPMAPS)
    vtex.set_editor_property("never_stream", True)
    assert assets.save_loaded_asset(vtex, False), f"Failed saving {asset_path}"
    mem_kb = vtex.blueprint_get_memory_size() / 1024.0
    u.log(f"[Clouds32A] Saved 3D VolumeTexture {asset_path} (64^3 R8, mem={mem_kb:.1f} KB)")
    return vtex


def _import_r8_volume_dds(dds_path: Path, asset_name: str) -> u.VolumeTexture:
    task = u.AssetImportTask()
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", False)
    task.set_editor_property("filename", str(dds_path.resolve()))
    task.set_editor_property("destination_path", CLOUD_DIR)
    task.set_editor_property("destination_name", asset_name)
    tools.import_asset_tasks([task])

    asset_path = f"{CLOUD_DIR}/{asset_name}"
    vtex = assets.load_asset(asset_path)
    assert vtex is not None and isinstance(vtex, u.VolumeTexture), f"Expected VolumeTexture at {asset_path}, got {type(vtex)}"
    vtex.set_editor_property("srgb", False)
    vtex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_GRAYSCALE)
    vtex.set_editor_property("address_mode", u.TextureAddress.TA_WRAP)
    vtex.set_editor_property("mip_gen_settings", u.TextureMipGenSettings.TMGS_NO_MIPMAPS)
    vtex.set_editor_property("never_stream", True)
    assert assets.save_loaded_asset(vtex, False), f"Failed saving {asset_path}"
    mem_kb = vtex.blueprint_get_memory_size() / 1024.0
    u.log(f"[CloudsP02B] Saved 3D VolumeTexture {asset_path} (mem={mem_kb:.1f} KB)")
    return vtex


def bake_cloud_volumes_p02b() -> tuple[u.VolumeTexture, u.VolumeTexture]:
    """P0-2B: Import/bake 128^3 primary Nubis Perlin-Worley cumulus shape volume (2.0 MB R8) +
    64^3 high-frequency cauliflower erosion volume (0.25 MB R8) -> 2.25 MB static VRAM, 0 MB RT pool."""
    dds128 = TEMP_DIR / "T_CloudVolume_128.dds"
    if not dds128.is_file():
        u.log("[CloudsP02B] Baking 128^3 primary cumulus 3D VolumeTexture (pure Python fallback)...")
        s128 = 128
        w4 = _periodic_inv_worley_3d(s128, 4, seed=211)
        w8 = _periodic_inv_worley_3d(s128, 8, seed=523)
        w14 = _periodic_inv_worley_3d(s128, 14, seed=881)
        p4 = _periodic_value_noise_3d(s128, 4, seed=1423)
        p8 = _periodic_value_noise_3d(s128, 8, seed=1997)
        buf = bytearray(s128 * s128 * s128)
        for i in range(len(buf)):
            wf = w4[i] * 0.54 + w8[i] * 0.30 + w14[i] * 0.16
            pf = p4[i] * 0.65 + p8[i] * 0.35
            pw = _clamp01((_clamp01(wf * 0.76 + pf * 0.24) - 0.14) / 0.78)
            buf[i] = int(pw * 255.0 + 0.5)
        write_r8_volume_dds(dds128, s128, bytes(buf))
    else:
        u.log(f"[CloudsP02B] Using pre-baked 128^3 volume DDS: {dds128}")
    vtex128 = _import_r8_volume_dds(dds128, "T_CloudVolume_128")

    dds64e = TEMP_DIR / "T_CloudErosion_64.dds"
    if not dds64e.is_file():
        u.log("[CloudsP02B] Baking 64^3 high-frequency Worley cauliflower erosion 3D VolumeTexture...")
        s64 = 64
        e6 = _periodic_inv_worley_3d(s64, 6, seed=3109)
        e12 = _periodic_inv_worley_3d(s64, 12, seed=4271)
        e18 = _periodic_inv_worley_3d(s64, 18, seed=5443)
        buf = bytearray(s64 * s64 * s64)
        for i in range(len(buf)):
            er = _clamp01((_clamp01(e6[i] * 0.52 + e12[i] * 0.32 + e18[i] * 0.16) - 0.10) / 0.82)
            buf[i] = int(er * 255.0 + 0.5)
        write_r8_volume_dds(dds64e, s64, bytes(buf))
    else:
        u.log(f"[CloudsP02B] Using pre-baked 64^3 erosion DDS: {dds64e}")
    vtex_erode = _import_r8_volume_dds(dds64e, "T_CloudErosion_64")
    return vtex128, vtex_erode


def bake_cloud_detail_lut() -> u.Texture2D:
    """Bake 256x256 seamless Worley-Perlin 4-channel cloud billow/erosion LUT."""
    size = 256
    w_coarse = _periodic_inv_worley(size, 4, seed=211)
    w_mid = _periodic_inv_worley(size, 8, seed=523)
    w_fine = _periodic_inv_worley(size, 16, seed=881)
    perlin = _periodic_fbm(size, [(4, 4, 0.50), (8, 8, 0.30), (16, 16, 0.20)], seed_base=1423)

    buf = bytearray(size * size * 4)
    for i in range(size * size):
        j = i * 4
        buf[j + 0] = int(_clamp01(w_coarse[i]) * 255.0 + 0.5)
        buf[j + 1] = int(_clamp01(w_mid[i]) * 255.0 + 0.5)
        buf[j + 2] = int(_clamp01(w_fine[i]) * 255.0 + 0.5)
        buf[j + 3] = int(_clamp01(perlin[i]) * 255.0 + 0.5)

    png_path = TEMP_DIR / "T_CloudDetail_256.png"
    write_rgba_png(png_path, size, size, bytes(buf))
    return import_linear_texture(png_path, "T_CloudDetail_256")


def make_node(mat, kind: str, x: int, y: int, **props):
    expr = edit.create_material_expression(mat, getattr(u, f"MaterialExpression{kind}"), x, y)
    for k, v in props.items():
        expr.set_editor_property(k, v)
    return expr


def make_custom(mat, x: int, y: int, desc: str, code: str, out_type: int, **inputs):
    out_enum = [
        u.CustomMaterialOutputType.CMOT_FLOAT1,
        u.CustomMaterialOutputType.CMOT_FLOAT2,
        u.CustomMaterialOutputType.CMOT_FLOAT3,
        u.CustomMaterialOutputType.CMOT_FLOAT4,
    ][out_type - 1]
    expr = make_node(mat, "Custom", x, y, description=desc, output_type=out_enum)
    expr.set_editor_property("code", code.strip())
    cin_list = []
    for name in inputs:
        ci = u.CustomInput()
        ci.set_editor_property("input_name", name)
        cin_list.append(ci)
    expr.set_editor_property("inputs", cin_list)
    for name, src in inputs.items():
        src_expr, src_pin = src if isinstance(src, tuple) else (src, "")
        assert edit.connect_material_expressions(src_expr, src_pin, expr, name), f"wire {name} on {desc}"
    return expr


def build_volumetric_cloud_material(
    weather_tex: u.Texture2D,
    detail_tex: u.Texture2D,
    volume_tex_128: u.VolumeTexture,
    erosion_tex_64: u.VolumeTexture,
    weather_mpc,
):
    mat_name = "M_TourVolumetricClouds"
    mat_path = f"{CLOUD_DIR}/{mat_name}"
    if assets.does_asset_exist(mat_path):
        assets.delete_asset(mat_path)
    mat = tools.create_asset(mat_name, CLOUD_DIR, u.Material, u.MaterialFactoryNew())

    mat.set_editor_property("material_domain", u.MaterialDomain.MD_VOLUME)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_ADDITIVE)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
    mat.set_editor_property("used_with_volumetric_cloud", True)

    # Parameters compatible with FTourLookDev::ApplyCloudRecipe + P0-2B compact cumulus slab
    p_cov = make_node(mat, "ScalarParameter", -1200, -480, parameter_name="Cloud_GlobalCoverage", default_value=0.02)
    p_dens = make_node(mat, "ScalarParameter", -1200, -380, parameter_name="Cloud_GlobalDensity", default_value=0.020)
    p_scale = make_node(mat, "ScalarParameter", -1200, -280, parameter_name="Layout_CloudGlobalScale", default_value=172.0)
    p_albedo = make_node(
        mat, "VectorParameter", -1200, -160,
        parameter_name="Cloud_AlbedoColor", default_value=u.LinearColor(0.99, 0.992, 1.0, 0.84),
    )
    p_cirrus = make_node(mat, "ScalarParameter", -1200, -20, parameter_name="CirrusCoverage", default_value=0.46)
    p_wind_scale = make_node(mat, "ScalarParameter", -1200, 80, parameter_name="WindAdvectScale", default_value=1.0)

    # MPC_TourWeather wind + frozen-safe WeatherTime
    mpc_time = make_node(mat, "CollectionParameter", -1200, 200, collection=weather_mpc, parameter_name="WeatherTime")
    mpc_wind = make_node(mat, "CollectionParameter", -1200, 300, collection=weather_mpc, parameter_name="WindAndCamVel")

    tex_weather = make_node(
        mat, "TextureObjectParameter", -1200, 440,
        parameter_name="CloudWeatherMap", texture=weather_tex,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
    )
    tex_detail = make_node(
        mat, "TextureObjectParameter", -1200, 580,
        parameter_name="CloudDetailLUT", texture=detail_tex,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
    )
    tex_volume = make_node(
        mat, "TextureObjectParameter", -1200, 720,
        parameter_name="CloudVolume3D", texture=volume_tex_128,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE,
    )
    tex_erosion = make_node(
        mat, "TextureObjectParameter", -1200, 860,
        parameter_name="CloudErosion3D", texture=erosion_tex_64,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE,
    )

    wpos = make_node(mat, "WorldPosition", -1200, 990)
    cpos = make_node(mat, "CameraPositionWS", -1200, 1090)
    cloud_sample = make_node(mat, "CloudSampleAttribute", -1200, 1190)

    # P0-2B Compact Cumulus Slab Evaluator (Cirrus decoupled to M_TourSkyCirrus sky dome):
    # Concentrates 100% of view/shadow raymarch samples inside the 2.6 km cumulus slab over a
    # 128^3 primary billow volume + 64^3 cauliflower erosion volume + smooth far-horizon anti-speckle fade.
    # Returns float4(finalExtinction, conservativeUpperBound, normalizedHeight, cirrusFraction)
    cloud_eval = make_custom(
        mat, -560, 0, "P0-2B Compact 128^3 Cumulus Slab + Cauliflower Erosion Evaluator",
        """
float2 pKm = isfinite(WPos.x) && isfinite(WPos.y) ? (WPos.xy * 1e-5) : float2(0.0, 0.0);
float2 camKm = isfinite(CamPos.x) && isfinite(CamPos.y) ? (CamPos.xy * 1e-5) : float2(0.0, 0.0);
float distKm = length(pKm - camKm);
float h = saturate(isfinite(NormAlt) ? NormAlt : 0.0);

// Scale maps Layout_CloudGlobalScale (~148..210) to physical macro cell width (~22..34 km)
float domainKm = max(isfinite(GlobalScale) ? GlobalScale * 0.145 : 27.0, 12.0);

// Wind-coupled cloud drift (strictly zero when WindAdvectScale == 0 or WeatherTime frozen in RenderStability)
float safeTime = isfinite(WxTime) ? clamp(WxTime, 0.0, 100000.0) : 0.0;
float2 windXY = (isfinite(WindCam.x) && isfinite(WindCam.y)) ? WindCam.xy : float2(4.0, 2.0);
float windSpd = length(windXY);
float2 windDir = (windSpd > 0.1) ? (windXY / windSpd) : float2(0.84, 0.54);
float driftSpeedKmS = (0.008 + min(windSpd, 25.0) * 0.0012) * saturate(WindScale);
float2 lowDrift = windDir * (safeTime * driftSpeedKmS);

// 1. Macro Weather Map sample (R=Cumulus, B=Anvil/Turret height, A=Moisture density)
float2 wUVLow = (pKm - lowDrift) / domainKm;
float4 weatherLow = Texture2DSampleLevel(WeatherTex, WeatherTexSampler, wUVLow, 0.0);

// Map Cloud_GlobalCoverage bias [-0.20 .. +0.85] smoothly into physical cloud threshold
float covBias = clamp(isfinite(GlobalCov) ? GlobalCov : 0.0, -0.35, 0.95);
float covEff = saturate(covBias * 0.64 + 0.45);

// Full-slab convective Cumulus / Stratocumulus profile across compact layer [0.00 .. 1.00]:
// Crisp flat condensation base (0.02..0.13) + towering sculpted cumulus turrets up to topCap [0.72..0.98]
float topCap = lerp(0.72, 0.98, saturate(weatherLow.b * 0.78 + covEff * 0.32));
float hFrac = saturate(h / max(topCap, 0.15));
float lowBaseShape = smoothstep(0.02, 0.13, h) * (1.0 - smoothstep(0.60, 1.0, hFrac));
// Slight upward pinch on cumulus crowns so puffs build tall cauliflower domes instead of flat pancakes
float crownTaper = lerp(1.0, 0.82, smoothstep(0.32, 0.95, hFrac) * (1.0 - smoothstep(0.55, 0.92, covEff)));
float lowCov = saturate((weatherLow.r * crownTaper - (1.0 - covEff) * 0.88) / max(0.30, 1.0 - covEff * 0.62));
float lowMacro = lowCov * lowBaseShape;

// Smooth far-horizon distance taper (kills low-horizon salt-and-pepper speckle near Silverstone/Monza horizon)
float horizonFade = 1.0 - smoothstep(22.0, 38.0, distKm);
float detailDistFade = 1.0 - smoothstep(12.0, 28.0, distKm);
lowMacro *= lerp(0.28, 1.0, horizonFade);

float conservative = saturate(lowMacro);
if (conservative <= 0.004)
{
    return float4(0.0, 0.0, h, 0.0);
}

// 2. P0-2B 128^3 primary Nubis Perlin-Worley volume + 64^3 Worley cauliflower erosion
float3 vUV1 = float3((pKm - lowDrift * 1.06) * 0.185, h * 0.86);
float volCoarse = Texture3DSampleLevel(VolumeTex, VolumeTexSampler, vUV1, 0.0).r;
volCoarse = isfinite(volCoarse) ? saturate(volCoarse) : 0.5;

// High-frequency 3D cauliflower turret erosion (band-limited with distance to prevent far horizon speckle)
float3 vUV2 = float3((pKm - lowDrift * 0.88) * 0.48 + float2(0.31, 0.57), h * 1.65 + 0.13);
float volFine = Texture3DSampleLevel(ErosionTex, ErosionTexSampler, vUV2, 0.0).r;
volFine = isfinite(volFine) ? saturate(volFine) : 0.5;
volFine = lerp(0.58, volFine, detailDistFade);

// Primary shape carve + crisp upper cauliflower edge erosion (preserves solid luminous 3D cumulus puffs)
float baseShape = saturate((lowMacro - (1.0 - volCoarse) * lerp(0.34, 0.16, smoothstep(0.45, 0.90, covEff))) / 0.68);
float erodeAmt = lerp(0.26, 0.12, smoothstep(0.45, 0.90, covEff)) * lerp(0.35, 1.0, hFrac) * detailDistFade;
float sculpted = saturate((baseShape - (1.0 - volFine) * erodeAmt) / max(1.0 - erodeAmt * 0.65, 0.34));

// Sharp sunlit cumulus crispness (tight boundary gradient -> sculptural cloud crowns instead of fuzzy fog)
float crisp = smoothstep(0.02, 0.56, sculpted);
float verticalProfile = lerp(0.86, 1.26, smoothstep(0.14, 0.72, hFrac));
float lowDens = crisp * verticalProfile * lerp(0.84, 1.42, weatherLow.a);

// Convert dimensionless density into physical extinction coefficient (1/m), finite-clamped
float baseExt = clamp(isfinite(GlobalDens) ? GlobalDens : 0.020, 0.001, 0.20) * 2.05;
float rawExt = lowDens * baseExt * smoothstep(40.0, 32.0, distKm);
float finalExt = isfinite(rawExt) ? clamp(rawExt, 0.0, 0.25) : 0.0;
return float4(finalExt, conservative * baseExt, h, 0.0);
""",
        4,
        WPos=wpos,
        CamPos=cpos,
        NormAlt=(cloud_sample, "NormAltitudeInLayer"),
        GlobalCov=p_cov,
        GlobalDens=p_dens,
        GlobalScale=p_scale,
        WindScale=p_wind_scale,
        WxTime=mpc_time,
        WindCam=(mpc_wind, ""),
        WeatherTex=tex_weather,
        VolumeTex=tex_volume,
        ErosionTex=tex_erosion,
    )

    # Scattering Albedo: bright sunlit cumulus tops vs cooler blue-grey convective bases
    albedo_out = make_custom(
        mat, -120, -240, "Physical Cumulus Albedo (Sunlit Tops + Cool Convective Base)",
        """
float h = saturate(CloudEval.z);
float3 baseCol = clamp(Albedo.rgb, float3(0.32, 0.36, 0.42), float3(1.08, 1.04, 1.04));
float3 coolBase = baseCol * float3(0.76, 0.80, 0.88);
float3 brightTop = baseCol * float3(1.02, 1.01, 1.00);
float3 res = lerp(coolBase, brightTop, smoothstep(0.06, 0.52, h));
return all(isfinite(res)) ? clamp(res, 0.0, 1.10) : float3(0.85, 0.85, 0.85);
""",
        3, CloudEval=cloud_eval, Albedo=(p_albedo, ""),
    )
    assert edit.connect_material_property(albedo_out, "", u.MaterialProperty.MP_BASE_COLOR)

    # Explicit zero emissive and unit AO (matching UE reference m_SimpleVolumetricCloud)
    emissive_zero = make_node(mat, "Constant3Vector", -120, -140, constant=u.LinearColor(0.0, 0.0, 0.0, 1.0))
    assert edit.connect_material_property(emissive_zero, "", u.MaterialProperty.MP_EMISSIVE_COLOR)
    ao_one = make_node(mat, "Constant", -120, 40, r=1.0)
    assert edit.connect_material_property(ao_one, "", u.MaterialProperty.MP_AMBIENT_OCCLUSION)

    # Extinction (MD_Volume MP_SUBSURFACE_COLOR expects float3 extinction coefficients in 1/m)
    ext_vec = make_custom(
        mat, -120, -40, "Cloud Extinction Vec3",
        "float e = isfinite(CloudEval.x) ? clamp(CloudEval.x, 0.0, 0.25) : 0.0; return float3(e, e, e);",
        3, CloudEval=cloud_eval,
    )
    assert edit.connect_material_property(ext_vec, "", u.MaterialProperty.MP_SUBSURFACE_COLOR)

    # VolumetricAdvancedOutput: 3-octave Beer-Powder multi-scattering + crisp dual-lobe HG silver-lining
    # ConservativeDensity stays unconnected (UE 5.9 SkyLight NaN guard + TourVisuals32ATests).
    vol_adv = make_node(mat, "VolumetricAdvancedMaterialOutput", -120, 220)
    vol_adv.set_editor_property("const_phase_g", 0.78)
    vol_adv.set_editor_property("const_phase_g2", -0.30)
    vol_adv.set_editor_property("const_phase_blend", 0.22)
    vol_adv.set_editor_property("per_sample_phase_evaluation", False)
    vol_adv.set_editor_property("multi_scattering_approximation_octave_count", 3)
    vol_adv.set_editor_property("const_multi_scattering_contribution", 0.52)
    vol_adv.set_editor_property("const_multi_scattering_occlusion", 0.44)
    vol_adv.set_editor_property("const_multi_scattering_eccentricity", 0.52)
    vol_adv.set_editor_property("ground_contribution", False)
    vol_adv.set_editor_property("clamp_multi_scattering_contribution", True)

    assert assets.save_loaded_asset(mat, False), f"Failed saving {mat_path}"
    u.log(f"[CloudsP02B] Saved compact 128^3 Cumulus VolumetricCloud material: {mat_path}")
    return mat


def build_sky_cirrus_material(weather_tex: u.Texture2D, detail_tex: u.Texture2D, weather_mpc):
    """P0-2B Tier 2: Zero-RT-pool high-altitude wispy Cirrus sky-dome material (IsSky=True, Unlit Opaque).
    Composites physically lit filamentous ice-crystal cirrus directly onto UE 5.9 SkyAtmosphereViewLuminance
    + SkyAtmosphereLightDiskLuminance behind the compact VolumetricCloud cumulus deck (~0.04 ms 4K GPU)."""
    mat_name = "M_TourSkyCirrus"
    mat_path = f"{CLOUD_DIR}/{mat_name}"
    if assets.does_asset_exist(mat_path):
        assets.delete_asset(mat_path)
    mat = tools.create_asset(mat_name, CLOUD_DIR, u.Material, u.MaterialFactoryNew())

    mat.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("is_sky", True)

    p_cirrus = make_node(mat, "ScalarParameter", -1180, -340, parameter_name="CirrusCoverage", default_value=0.46)
    p_wind_scale = make_node(mat, "ScalarParameter", -1180, -240, parameter_name="WindAdvectScale", default_value=1.0)
    p_tint = make_node(
        mat, "VectorParameter", -1180, -120,
        parameter_name="CirrusTint", default_value=u.LinearColor(1.0, 0.99, 0.98, 1.0),
    )

    mpc_time = make_node(mat, "CollectionParameter", -1180, 20, collection=weather_mpc, parameter_name="WeatherTime")
    mpc_wind = make_node(mat, "CollectionParameter", -1180, 120, collection=weather_mpc, parameter_name="WindAndCamVel")

    tex_weather = make_node(
        mat, "TextureObjectParameter", -1180, 260,
        parameter_name="CloudWeatherMap", texture=weather_tex,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
    )
    tex_detail = make_node(
        mat, "TextureObjectParameter", -1180, 400,
        parameter_name="CloudDetailLUT", texture=detail_tex,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
    )

    cam_vec = make_node(mat, "CameraVectorWS", -1180, 560)
    sky_view = make_node(mat, "SkyAtmosphereViewLuminance", -1180, 660)
    sky_disk = make_node(mat, "SkyAtmosphereLightDiskLuminance", -1180, 760)
    sky_dist = make_node(mat, "SkyAtmosphereDistantLightScatteredLuminance", -1180, 860)
    sun_dir = make_node(mat, "SkyAtmosphereLightDirection", -1180, 960)
    sun_illum = make_node(mat, "SkyAtmosphereLightIlluminance", -1180, 1060)

    cirrus_eval = make_custom(
        mat, -420, 120, "P0-2B High-Altitude Filamentous Cirrus Sky-Dome Compositor",
        """
// CameraVectorWS points from surface toward camera; flip for outward view ray from camera to sky
float3 ray = normalize(-CamVec);
float3 baseSky = max(SkyView + SkyDisk, 0.0);

float cov = saturate(CirrusCov);
if (cov <= 0.01 || ray.z <= 0.025)
{
    return baseSky;
}

// Curved-earth intersection with high-altitude 9.5 km ice-crystal cirrus deck (smooth near horizon)
float R_earth = 6360.0;
float H_cir = 9.5;
float rz = max(ray.z, 0.025);
float tKm = sqrt((R_earth * rz) * (R_earth * rz) + 2.0 * R_earth * H_cir + H_cir * H_cir) - R_earth * rz;
tKm = min(tKm, 160.0);
float2 pKm = ray.xy * tKm;

// High-altitude jetstream wind advection (strictly frozen when WindScale == 0 in RenderStability)
float safeTime = isfinite(WxTime) ? clamp(WxTime, 0.0, 100000.0) : 0.0;
float2 windXY = (isfinite(WindCam.x) && isfinite(WindCam.y)) ? WindCam.xy : float2(4.0, 2.0);
float windSpd = length(windXY);
float2 wDir = (windSpd > 0.1) ? (windXY / windSpd) : float2(0.84, 0.54);
float2 perp = float2(-wDir.y, wDir.x);
float2 drift = (wDir * 1.45 + perp * 0.20) * (safeTime * 0.016 * saturate(WindScale));

// Rotate into wind-sheared jetstream UV frame for authentic crisp ice-crystal cirrus streaks
float2 q = pKm - drift;
float2 aligned = float2(dot(q, wDir), dot(q, perp));
float2 macroUV = aligned * float2(0.010, 0.024) + float2(0.17, 0.43);
float macro = Texture2DSampleLevel(WeatherTex, WeatherTexSampler, macroUV, 0.0).g;

// Domain-warp fine filamentous wisps along jetstream shear (gentle warp prevents swirl rings)
float2 warpUV = aligned * float2(0.016, 0.040) + float2(0.61, 0.29);
float4 wDet = Texture2DSampleLevel(DetailTex, DetailTexSampler, warpUV, 0.0);
float2 shearUV = aligned * float2(0.028, 0.095) + (wDet.rg - 0.5) * 0.20;
float fineWisp = Texture2DSampleLevel(DetailTex, DetailTexSampler, shearUV, 0.0).a;
float fineStreaks = Texture2DSampleLevel(DetailTex, DetailTexSampler, shearUV * float2(1.4, 2.0) + 0.37, 0.0).a;

float rawField = macro * 0.58 + fineWisp * 0.28 + fineStreaks * 0.14;
float thresh = lerp(0.54, 0.24, cov);
float density = smoothstep(thresh, thresh + 0.24, rawField);
// Feather cleanly toward horizon (no abrupt band cut) and cap optical thickness so sky stays airy
float elevFade = smoothstep(0.025, 0.15, ray.z) * (1.0 - smoothstep(115.0, 158.0, tKm));
float alpha = saturate(density * elevFade * (0.35 + cov * 0.55));
if (alpha <= 1e-4)
{
    return baseSky;
}

// Physical Mie forward-scattering toward sun + warm golden-hour rim + ambient sky bounce
float3 sDir = normalize(SunDir);
float cosTheta = dot(ray, sDir);
float g = 0.68;
float hg = (1.0 - g * g) / (4.0 * 3.14159265 * pow(max(1.0 + g * g - 2.0 * g * cosTheta, 0.12), 1.5));
float phase = clamp(0.50 + hg * 1.20, 0.45, 2.75);

float3 directCol = max(SunIllum, float3(0.0, 0.0, 0.0)) * (0.24 * phase);
float3 ambientCol = max(SkyDist, float3(0.06, 0.07, 0.10)) * 0.85;
float3 cirrusRad = min((directCol + ambientCol) * clamp(Tint.rgb, 0.4, 1.4), float3(4.5, 4.5, 4.5));
// Attenuate sun disk gently behind cirrus streaks without obscuring solar halo
float3 skyUnder = max(SkyView, 0.0) + max(SkyDisk, 0.0) * (1.0 - alpha * 0.65);
float3 outCol = lerp(skyUnder, cirrusRad, alpha);
return all(isfinite(outCol)) ? max(outCol, 0.0) : baseSky;
""",
        3,
        CamVec=cam_vec,
        SkyView=sky_view,
        SkyDisk=sky_disk,
        SkyDist=sky_dist,
        SunDir=sun_dir,
        SunIllum=sun_illum,
        CirrusCov=p_cirrus,
        WindScale=p_wind_scale,
        Tint=(p_tint, ""),
        WxTime=mpc_time,
        WindCam=(mpc_wind, ""),
        WeatherTex=tex_weather,
        DetailTex=tex_detail,
    )
    assert edit.connect_material_property(cirrus_eval, "", u.MaterialProperty.MP_EMISSIVE_COLOR)
    assert assets.save_loaded_asset(mat, False), f"Failed saving {mat_path}"
    u.log(f"[CloudsP02B] Saved Tier-2 decoupled Cirrus Sky-Dome material: {mat_path}")
    return mat


def main():
    ensure_dir(CLOUD_DIR)
    weather_mpc = assets.load_asset(WEATHER_MPC_PATH)
    assert weather_mpc is not None, f"Missing {WEATHER_MPC_PATH}"
    weather_tex = bake_cloud_weather_map()
    detail_tex = bake_cloud_detail_lut()
    bake_cloud_volume_3d()  # Keep T_CloudVolume_64 intact for TourVisuals32ATests compatibility
    vol128, erode64 = bake_cloud_volumes_p02b()
    build_volumetric_cloud_material(weather_tex, detail_tex, vol128, erode64, weather_mpc)
    build_sky_cirrus_material(weather_tex, detail_tex, weather_mpc)
    u.log("[CloudsP02B] All P0-2B Hybrid Decoupled Clear Sky + 128^3 Cumulus assets created successfully.")


if __name__ == "__main__":
    main()
