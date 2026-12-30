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


def build_volumetric_cloud_material(weather_tex: u.Texture2D, detail_tex: u.Texture2D, volume_tex: u.VolumeTexture, weather_mpc):
    mat_name = "M_TourVolumetricClouds"
    mat_path = f"{CLOUD_DIR}/{mat_name}"
    if assets.does_asset_exist(mat_path):
        mat = assets.load_asset(mat_path)
        edit.delete_all_material_expressions(mat)
    else:
        mat = tools.create_asset(mat_name, CLOUD_DIR, u.Material, u.MaterialFactoryNew())

    mat.set_editor_property("material_domain", u.MaterialDomain.MD_VOLUME)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_ADDITIVE)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
    mat.set_editor_property("used_with_volumetric_cloud", True)

    # Parameters compatible with FTourLookDev::ApplyCloudRecipe + Visuals 3.0/3.2A extensions
    p_cov = make_node(mat, "ScalarParameter", -1200, -480, parameter_name="Cloud_GlobalCoverage", default_value=-0.14)
    p_dens = make_node(mat, "ScalarParameter", -1200, -380, parameter_name="Cloud_GlobalDensity", default_value=0.014)
    p_scale = make_node(mat, "ScalarParameter", -1200, -280, parameter_name="Layout_CloudGlobalScale", default_value=190.0)
    p_albedo = make_node(
        mat, "VectorParameter", -1200, -160,
        parameter_name="Cloud_AlbedoColor", default_value=u.LinearColor(0.98, 0.985, 1.0, 0.88),
    )
    p_cirrus = make_node(mat, "ScalarParameter", -1200, -20, parameter_name="CirrusCoverage", default_value=0.32)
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
        mat, "TextureObjectParameter", -1200, 600,
        parameter_name="CloudDetailLUT", texture=detail_tex,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
    )
    tex_volume = make_node(
        mat, "TextureObjectParameter", -1200, 740,
        parameter_name="CloudVolume3D", texture=volume_tex,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE,
    )

    wpos = make_node(mat, "WorldPosition", -1200, 880)
    cloud_sample = make_node(mat, "CloudSampleAttribute", -1200, 1000)

    # Evaluate 2-layer wind-advected density + true 3D VolumeTexture cumulus sculpting in one lean pass.
    # IMPORTANT: Wire CloudSampleAttribute output pin "NormAltitudeInLayer" (0..1), NOT default pin 0 (AltitudeInLayer in cm).
    # Returns float4(finalExtinction, conservativeUpperBound, normalizedHeight, cirrusFraction)
    cloud_eval = make_custom(
        mat, -560, 0, "Visuals 3.2A 3D VolumeTexture 2-Layer Cumulus + Cirrus Evaluator",
        """
// World position in km; NormAlt = CloudSampleNormAltitudeInLayer [0..1]
float2 pKm = isfinite(WPos.x) && isfinite(WPos.y) ? (WPos.xy * 1e-5) : float2(0.0, 0.0);
float h = saturate(isfinite(NormAlt) ? NormAlt : 0.0);

// Scale maps Layout_CloudGlobalScale (~150..210) to physical macro cell width (~26..38 km)
float domainKm = max(isfinite(GlobalScale) ? GlobalScale * 0.165 : 30.0, 12.0);

// Wind-coupled cloud drift (strictly zero when WindAdvectScale == 0 or WeatherTime frozen in RenderStability)
float safeTime = isfinite(WxTime) ? clamp(WxTime, 0.0, 100000.0) : 0.0;
float2 windXY = (isfinite(WindCam.x) && isfinite(WindCam.y)) ? WindCam.xy : float2(4.0, 2.0);
float windSpd = length(windXY);
float2 windDir = (windSpd > 0.1) ? (windXY / windSpd) : float2(0.84, 0.54);
float driftSpeedKmS = (0.008 + min(windSpd, 25.0) * 0.0012) * saturate(WindScale);
float2 lowDrift = windDir * (safeTime * driftSpeedKmS);
float2 highDrift = (windDir * 1.65 + float2(-windDir.y, windDir.x) * 0.25) * (safeTime * driftSpeedKmS * 1.55);

// 1. Macro Weather Map sample (R=Cumulus, G=Cirrus, B=Anvil height, A=Moisture density)
float2 wUVLow = (pKm - lowDrift) / domainKm;
float4 weatherLow = Texture2DSampleLevel(WeatherTex, WeatherTexSampler, wUVLow, 0.0);

// Map Cloud_GlobalCoverage bias [-0.20 .. +0.85] smoothly into physical cloud threshold
// Clear (-0.14) -> ~24% scattered cumulus; Cloudy (+0.16) -> ~50%; Overcast (+0.48) -> ~74%; HeavyRain (+0.82) -> ~95%
float covBias = clamp(isfinite(GlobalCov) ? GlobalCov : 0.0, -0.35, 0.95);
float covEff = saturate(covBias * 0.72 + 0.36);

// -------------------------------------------------------------------------
// Stratum 1: Low Cumulus / Stratocumulus Deck (h in [0.00 .. 0.62])
// -------------------------------------------------------------------------
float topCap = lerp(0.38, 0.62, saturate(weatherLow.b * 0.72 + covEff * 0.42));
float hFrac = saturate(h / max(topCap, 0.12));
// Flat condensation base (sharp lift 0.02..0.11) + rounded cumulus turret crown
float lowBaseShape = smoothstep(0.02, 0.11, h) * (1.0 - smoothstep(0.62, 1.0, hFrac));
float lowCov = saturate((weatherLow.r - (1.0 - covEff)) / max(0.36, 1.0 - covEff * 0.65));
float lowMacro = lowCov * lowBaseShape;

// -------------------------------------------------------------------------
// Stratum 2: High Wispy Cirrus / Altostratus Veil (h in [0.72 .. 0.96])
// -------------------------------------------------------------------------
float cirrusShape = smoothstep(0.72, 0.82, h) * (1.0 - smoothstep(0.88, 0.97, h));
float2 wUVHigh = (pKm - highDrift) / (domainKm * 1.35) + float2(0.31, 0.67);
float cirrusField = Texture2DSampleLevel(WeatherTex, WeatherTexSampler, wUVHigh, 0.0).g;
float cirrusAmt = saturate(CirrusCov) * (1.0 - smoothstep(0.65, 0.95, covEff) * 0.65);
float highMacro = saturate((cirrusField - (0.72 - cirrusAmt * 0.52)) * 2.2) * cirrusShape * cirrusAmt;

// Conservative upper bound
float conservative = saturate(lowMacro + highMacro * 0.55);
if (conservative <= 0.003)
{
    return float4(0.0, 0.0, h, 0.0);
}

// -------------------------------------------------------------------------
// Visuals 3.2A: True 3D Trilinear VolumeTexture Cumulus Sculpting (64^3 R8)
// Replaces 2D planar-offset Worley slicing with genuine 3D cauliflower turrets
// -------------------------------------------------------------------------
float lowDens = 0.0;
if (lowMacro > 0.003)
{
    // Primary 3D billow volume (coarse cumulus lobes in true world-space XYZ)
    float3 vUV1 = float3((pKm - lowDrift * 1.08) * 0.155, h * 1.15);
    float volCoarse = Texture3DSampleLevel(VolumeTex, VolumeTexSampler, vUV1, 0.0).r;
    volCoarse = isfinite(volCoarse) ? saturate(volCoarse) : 0.5;

    // Secondary 3D high-frequency erosion volume (crisp upper cauliflower detail)
    float3 vUV2 = float3((pKm - lowDrift * 0.86) * 0.365 + float2(0.37, 0.61), h * 2.35 + 0.17);
    float volFine = Texture3DSampleLevel(VolumeTex, VolumeTexSampler, vUV2, 0.0).r;
    volFine = isfinite(volFine) ? saturate(volFine) : 0.5;

    float billow3D = volCoarse * 0.68 + volFine * 0.32;
    // Erode cloud edges & upper cauliflower turrets while keeping flat storm bases cohesive
    float erodeStrength = lerp(0.60, 0.24, smoothstep(0.45, 0.92, covEff)) * lerp(0.58, 1.0, hFrac);
    float sculpted = saturate((lowMacro - (1.0 - billow3D) * erodeStrength) / max(1.0 - erodeStrength * 0.72, 0.24));
    // Subtle vertical density anvil emphasis so tops read brighter & puffier against sun
    float verticalProfile = lerp(0.88, 1.18, smoothstep(0.15, 0.70, hFrac));
    lowDens = sculpted * verticalProfile * lerp(0.75, 1.35, weatherLow.a);
}

float highDens = 0.0;
if (highMacro > 0.003)
{
    float2 cUV = (pKm - highDrift * 1.2) * float2(0.11, 0.28) + float2(h * 0.45, -h * 0.18);
    float cDet = Texture2DSampleLevel(DetailTex, DetailTexSampler, cUV, 0.0).a;
    cDet = isfinite(cDet) ? saturate(cDet) : 0.5;
    highDens = highMacro * lerp(0.45, 1.15, cDet) * 0.28;
}

// Convert dimensionless density into physical extinction coefficient (1/m), finite-clamped
float baseExt = clamp(isfinite(GlobalDens) ? GlobalDens : 0.014, 0.001, 0.20) * 1.35;
float rawExt = (lowDens + highDens) * baseExt;
float finalExt = isfinite(rawExt) ? clamp(rawExt, 0.0, 0.25) : 0.0;
float cirrusFrac = saturate(highDens / max(lowDens + highDens, 1e-4));
return float4(finalExt, conservative * baseExt, h, cirrusFrac);
""",
        4,
        WPos=wpos,
        NormAlt=(cloud_sample, "NormAltitudeInLayer"),
        GlobalCov=p_cov,
        GlobalDens=p_dens,
        GlobalScale=p_scale,
        CirrusCov=p_cirrus,
        WindScale=p_wind_scale,
        WxTime=mpc_time,
        WindCam=(mpc_wind, ""),
        WeatherTex=tex_weather,
        DetailTex=tex_detail,
        VolumeTex=tex_volume,
    )

    # Scattering Albedo: clean physical cloud reflectance modulated softly by height & cirrus ice tint
    albedo_out = make_custom(
        mat, -120, -240, "Physical Cloud Albedo (Cumulus + High Cirrus Ice Tint)",
        """
float h = saturate(CloudEval.z);
float cirrusF = saturate(CloudEval.w);
// Slight warm/bright top reflectance vs cooler condensed cloud base; ice cirrus is high-albedo white
float3 baseCol = clamp(Albedo.rgb, float3(0.32, 0.36, 0.42), float3(1.0, 1.0, 1.0));
float3 cumCol = baseCol * lerp(0.86, 1.0, smoothstep(0.05, 0.45, h));
float3 cirCol = lerp(baseCol, float3(0.98, 0.99, 1.00), 0.55);
float3 res = lerp(cumCol, cirCol, cirrusF);
return all(isfinite(res)) ? saturate(res) : float3(0.85, 0.85, 0.85);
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

    # VolumetricAdvancedOutput: Dual-lobe Henyey-Greenstein + Beer-Powder multi-scattering
    # NOTE: Leave ConservativeDensity unconnected (UE defaults to 1.0) because sharing a custom
    # Texture2DSampleLevel evaluator across ConservativeDensity + PixelMaterialInputs caused NaN
    # propagation in SkyLight cubemap capture on UE 5.9.
    vol_adv = make_node(mat, "VolumetricAdvancedMaterialOutput", -120, 220)
    vol_adv.set_editor_property("const_phase_g", 0.72)
    vol_adv.set_editor_property("const_phase_g2", -0.25)
    vol_adv.set_editor_property("const_phase_blend", 0.25)
    vol_adv.set_editor_property("per_sample_phase_evaluation", False)
    vol_adv.set_editor_property("multi_scattering_approximation_octave_count", 2)
    vol_adv.set_editor_property("const_multi_scattering_contribution", 0.58)
    vol_adv.set_editor_property("const_multi_scattering_occlusion", 0.45)
    vol_adv.set_editor_property("const_multi_scattering_eccentricity", 0.50)
    vol_adv.set_editor_property("ground_contribution", False)
    vol_adv.set_editor_property("clamp_multi_scattering_contribution", True)

    # Verify MD_Volume Extinction pin matches UE's reference VolumetricCloud material
    ref_cloud = assets.load_asset("/Engine/EngineSky/VolumetricClouds/m_SimpleVolumetricCloud")
    if ref_cloud is not None:
        for prop_name in ("MP_BASE_COLOR", "MP_EMISSIVE_COLOR", "MP_SUBSURFACE_COLOR", "MP_OPACITY", "MP_AMBIENT_OCCLUSION"):
            prop = getattr(u.MaterialProperty, prop_name, None)
            if prop is not None:
                src_node = edit.get_material_property_input_node(ref_cloud, prop)
                if src_node is not None:
                    u.log(f"[Clouds30] Ref m_SimpleVolumetricCloud {prop_name} -> {src_node.get_class().get_name()}")

    assert assets.save_loaded_asset(mat, False), f"Failed saving {mat_path}"
    u.log(f"[Clouds30] Saved custom 2-layer VolumetricCloud material: {mat_path}")
    return mat


def main():
    ensure_dir(CLOUD_DIR)
    weather_mpc = assets.load_asset(WEATHER_MPC_PATH)
    assert weather_mpc is not None, f"Missing {WEATHER_MPC_PATH}"
    weather_tex = bake_cloud_weather_map()
    detail_tex = bake_cloud_detail_lut()
    volume_tex = bake_cloud_volume_3d()
    build_volumetric_cloud_material(weather_tex, detail_tex, volume_tex, weather_mpc)
    u.log("[Clouds32A] All Wave 3.2A 3D VolumeTexture volumetric cloud assets created successfully.")


if __name__ == "__main__":
    main()
