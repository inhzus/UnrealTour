"""Generate Wave 0 Dynamic Rain & Wet-Track base rendering assets headlessly in UE 5.9.

Creates / updates under /Game/Rendering/:
  1. MPC_TourWeather       (11 frozen scalar & vector parameters)
  2. T_TrackWetness_Default (4x4 all-zero uncompressed linear BGRA8 texture, TA_Wrap / TA_Clamp)
  3. M_TourRainVolume      (1-DC GPU toroidal WPO rain streaks, MSM_UNLIT, velocity disabled)
  4. M_TireWetSpray        (1-DC wet tire spray plume, MSM_UNLIT, velocity disabled, MPC sun/sky tint)
  5. M_PP_RainLens         (lightweight post-process rain lens drops, BlendWeight=0 when dry/Showroom)

Run strictly headless:
  UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended -nosplash -nop4 \
      -run=pythonscript -script=Tools/Rendering/CreateWeatherAssets.py
"""

from pathlib import Path
import math
import os
import struct
import zlib
import unreal as u

ASSET_DIR = "/Game/Rendering"
ROOT = Path(__file__).resolve().parents[2]
TEMP_DIR = ROOT / "Saved" / "Temp"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary


def ensure_dir(content_dir: str) -> None:
    if not assets.does_directory_exist(content_dir):
        assets.make_directory(content_dir)


def write_rgba_png(path: Path, width: int, height: int, rgba_bytes: bytes) -> None:
    """Write an 8-bit RGBA PNG using Python stdlib only."""
    assert len(rgba_bytes) == width * height * 4, "RGBA byte length mismatch"
    path.parent.mkdir(parents=True, exist_ok=True)

    def chunk(tag: bytes, data: bytes) -> bytes:
        crc = zlib.crc32(tag + data) & 0xFFFFFFFF
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0)  # 8-bit RGBA
    stride = width * 4
    rows = bytearray((stride + 1) * height)
    for y in range(height):
        dst = y * (stride + 1)
        rows[dst] = 0
        rows[dst + 1 : dst + 1 + stride] = rgba_bytes[y * stride : (y + 1) * stride]
    idat = zlib.compress(bytes(rows), level=6)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", idat) + chunk(b"IEND", b"")
    path.write_bytes(png)


def write_zero_rgba_png(path: Path, width: int = 4, height: int = 4) -> None:
    """Write an uncompressed-source 4x4 all-zero 8-bit RGBA PNG using Python stdlib only."""
    write_rgba_png(path, width, height, b"\x00" * (width * height * 4))


def _clamp01(v: float) -> float:
    return 0.0 if v < 0.0 else (1.0 if v > 1.0 else v)


def _smoothstep(edge0: float, edge1: float, x: float) -> float:
    t = _clamp01((x - edge0) / max(edge1 - edge0, 1e-6))
    return t * t * (3.0 - 2.0 * t)


def _hash21(ix: int, iy: int, seed: int) -> float:
    h = (ix * 374761393 + iy * 668265263 + seed * 1442695041) & 0xFFFFFFFF
    h = ((h ^ (h >> 13)) * 1274126177) & 0xFFFFFFFF
    h = (h ^ (h >> 16)) & 0xFFFFFFFF
    return (h & 0x00FFFFFF) / float(0x01000000)


def _periodic_fbm_grid(size: int, octaves: list, seed_base: int, contrast_gain: float = 1.65) -> list:
    """Build a strictly periodic [size x size] tileable Hermite value-noise FBM in [0, 1]."""
    out = [0.0] * (size * size)
    weight_sum = sum(w for _, w in octaves)
    for oct_idx, (freq, weight) in enumerate(octaves):
        seed = seed_base + oct_idx * 97
        lattice = [[_hash21(gx, gy, seed) for gx in range(freq)] for gy in range(freq)]
        xs = []
        for x in range(size):
            u = ((x + 0.5) / size) * freq
            x0 = int(u) % freq
            x1 = (x0 + 1) % freq
            tx = u - int(u)
            tx = tx * tx * (3.0 - 2.0 * tx)
            xs.append((x0, x1, tx))
        w_norm = weight / weight_sum
        for y in range(size):
            v = ((y + 0.5) / size) * freq
            y0 = int(v) % freq
            y1 = (y0 + 1) % freq
            ty = v - int(v)
            ty = ty * ty * (3.0 - 2.0 * ty)
            row0 = lattice[y0]
            row1 = lattice[y1]
            row_off = y * size
            for x in range(size):
                x0, x1, tx = xs[x]
                a = row0[x0] + (row0[x1] - row0[x0]) * tx
                b = row1[x0] + (row1[x1] - row1[x0]) * tx
                out[row_off + x] += (a + (b - a) * ty) * w_norm
    return [_clamp01((v - 0.5) * contrast_gain + 0.5) for v in out]


def create_wet_spray_noise_lut_texture():
    """P1.3-A3: Bake 256x256 seamless periodic multi-frequency noise LUT for M_TireWetSpray.

    Channels (uncompressed linear BGRA8, TA_Wrap, bilinear, NeverStream=True):
      - R: Coarse swirling billow / domain-warp X (4+8+16 octaves)
      - G: Orthogonal coarse swirling billow / domain-warp Y (4+8+16 octaves)
      - B: Medium wispy spray turbulence (8+16+32 octaves)
      - A: High-frequency liquid flecks / fine mist grain (16+32+64 octaves)
    """
    size = 256
    ch_r = _periodic_fbm_grid(size, [(4, 0.55), (8, 0.30), (16, 0.15)], seed_base=11, contrast_gain=1.85)
    ch_g = _periodic_fbm_grid(size, [(4, 0.55), (8, 0.30), (16, 0.15)], seed_base=37, contrast_gain=1.85)
    ch_b = _periodic_fbm_grid(size, [(8, 0.50), (16, 0.32), (32, 0.18)], seed_base=73, contrast_gain=1.95)
    ch_a = _periodic_fbm_grid(size, [(16, 0.45), (32, 0.35), (64, 0.20)], seed_base=131, contrast_gain=2.10)

    rgba = bytearray(size * size * 4)
    for i in range(size * size):
        b4 = i * 4
        rgba[b4 + 0] = int(round(ch_r[i] * 255.0))
        rgba[b4 + 1] = int(round(ch_g[i] * 255.0))
        rgba[b4 + 2] = int(round(ch_b[i] * 255.0))
        rgba[b4 + 3] = int(round(ch_a[i] * 255.0))

    png_path = TEMP_DIR / "T_TireWetSpray_NoiseLUT.png"
    write_rgba_png(png_path, size, size, bytes(rgba))

    task = u.AssetImportTask()
    task.filename = str(png_path.resolve())
    task.destination_path = ASSET_DIR
    task.destination_name = "T_TireWetSpray_NoiseLUT"
    task.replace_existing = True
    task.automated = True
    task.save = True
    tools.import_asset_tasks([task])

    tex_path = f"{ASSET_DIR}/T_TireWetSpray_NoiseLUT"
    tex = assets.load_asset(tex_path)
    assert tex, f"Failed importing {tex_path}"

    tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP)
    tex.set_editor_property("srgb", False)
    tex.set_editor_property("mip_gen_settings", u.TextureMipGenSettings.TMGS_NO_MIPMAPS)
    tex.set_editor_property("address_x", u.TextureAddress.TA_WRAP)
    tex.set_editor_property("address_y", u.TextureAddress.TA_WRAP)
    tex.set_editor_property("filter", u.TextureFilter.TF_BILINEAR)
    tex.set_editor_property("never_stream", True)
    assert assets.save_loaded_asset(tex, False), f"Failed saving {tex_path}"
    u.log(f"Weather assets saved {tex_path} ({tex.blueprint_get_size_x()}x{tex.blueprint_get_size_y()})")

    try:
        png_path.unlink(missing_ok=True)
    except OSError:
        pass
    return tex


def create_rain_lens_voronoi_lut_texture():
    """P1.3-B1: Bake 256x256 strictly periodic 12x12 Voronoi teardrop normal/mask/bokeh LUT.

    Channels (uncompressed linear BGRA8, TA_Wrap, bilinear, NeverStream=True):
      - R: Droplet refraction normal X encoded as nx * 0.5 + 0.5 (0.5 outside drops)
      - G: Droplet refraction normal Y encoded as ny * 0.5 + 0.5 (0.5 outside drops)
      - B: Smooth teardrop mask [0..1]
      - A: Optical bokeh / meniscus rim weight [0..1]
    """
    size = 256
    grid_n = 12
    density_cut = 0.48
    min_rad = 0.14
    max_rad = 0.30
    wobble_amp = 0.082
    stretch_y = 0.82
    max_rad_bound_sq = (max_rad * (1.0 + wobble_amp)) ** 2

    # Precompute periodic 12x12 Voronoi cells.
    cells = [[None for _ in range(grid_n)] for _ in range(grid_n)]
    two_pi = 2.0 * math.pi
    for cy in range(grid_n):
        for cx in range(grid_n):
            hx = _hash21(cx, cy, 401)
            hy = _hash21(cx, cy, 809)
            h3 = _hash21(cx, cy, 1217)
            # Strictly periodic organic clustering modulo grid_n.
            ang_x = (cx / grid_n) * two_pi * 2.0
            ang_y = (cy / grid_n) * two_pi * 2.0
            cluster = 0.5 + 0.5 * math.sin(ang_x + math.sin(ang_y) * 1.4)
            if hx * 0.74 + cluster * 0.26 < density_cut:
                continue
            center_x = 0.14 + (0.86 - 0.14) * hx
            center_y = 0.14 + (0.86 - 0.14) * hy
            base_rad = min_rad + (max_rad - min_rad) * (h3 * h3)
            phi = hy * two_pi
            cells[cy][cx] = (center_x, center_y, base_rad, math.sin(phi), math.cos(phi))

    rgba = bytearray(size * size * 4)
    for py in range(size):
        v = ((py + 0.5) / size) * grid_n
        iy = int(v)
        fy = v - iy
        oy0 = -1 if fy < 0.5 else 0
        row_off = py * size * 4
        for px in range(size):
            u_coord = ((px + 0.5) / size) * grid_n
            ix = int(u_coord)
            fx = u_coord - ix
            ox0 = -1 if fx < 0.5 else 0

            best_mask = 0.0
            best_off_x = 0.0
            best_off_y = 0.0
            best_bokeh = 0.0

            for dy in (0, 1):
                oy = oy0 + dy
                cy = (iy + oy) % grid_n
                cell_row = cells[cy]
                for dx in (0, 1):
                    ox = ox0 + dx
                    cx = (ix + ox) % grid_n
                    c = cell_row[cx]
                    if c is None:
                        continue
                    c_x, c_y, base_rad, s_phi, c_phi = c
                    ddx = fx - (ox + c_x)
                    ddy = fy - (oy + c_y)
                    taper_x = 1.0 + _clamp01(-ddy * 1.8) * 0.14
                    dsx = ddx * taper_x
                    dsy = ddy * stretch_y
                    dist_sq = dsx * dsx + dsy * dsy
                    if dist_sq >= max_rad_bound_sq:
                        continue
                    dist = math.sqrt(max(dist_sq, 1e-8))
                    inv_d = 1.0 / dist
                    dnx = dsx * inv_d
                    dny = dsy * inv_d
                    c3 = dnx * (dnx * dnx - 3.0 * dny * dny)
                    s3 = dny * (3.0 * dnx * dnx - dny * dny)
                    org_rad = base_rad * (1.0 + (s3 * c_phi + c3 * s_phi) * wobble_amp)
                    m = 1.0 - _smoothstep(org_rad * 0.52, org_rad, dist)
                    if m > best_mask:
                        best_mask = m
                        inv_rad = 1.0 / max(org_rad, 1e-3)
                        best_off_x = max(-1.0, min(1.0, dsx * inv_rad)) if dist > 1e-4 else 0.0
                        best_off_y = max(-1.0, min(1.0, dsy * inv_rad)) if dist > 1e-4 else 0.0
                        size_norm = _clamp01(org_rad / max(max_rad, 1e-3))
                        edge = _smoothstep(org_rad * 0.62, org_rad * 0.94, dist) * (
                            1.0 - _smoothstep(org_rad * 0.94, org_rad * 1.12, dist)
                        )
                        best_bokeh = _clamp01(size_norm * (0.65 + 0.35 * edge))

            b4 = row_off + px * 4
            rgba[b4 + 0] = int(round(_clamp01(best_off_x * 0.5 + 0.5) * 255.0))
            rgba[b4 + 1] = int(round(_clamp01(best_off_y * 0.5 + 0.5) * 255.0))
            rgba[b4 + 2] = int(round(_clamp01(best_mask) * 255.0))
            rgba[b4 + 3] = int(round(_clamp01(best_bokeh) * 255.0))

    png_path = TEMP_DIR / "T_RainLens_VoronoiLUT.png"
    write_rgba_png(png_path, size, size, bytes(rgba))

    task = u.AssetImportTask()
    task.filename = str(png_path.resolve())
    task.destination_path = ASSET_DIR
    task.destination_name = "T_RainLens_VoronoiLUT"
    task.replace_existing = True
    task.automated = True
    task.save = True
    tools.import_asset_tasks([task])

    tex_path = f"{ASSET_DIR}/T_RainLens_VoronoiLUT"
    tex = assets.load_asset(tex_path)
    assert tex, f"Failed importing {tex_path}"

    tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP)
    tex.set_editor_property("srgb", False)
    tex.set_editor_property("mip_gen_settings", u.TextureMipGenSettings.TMGS_NO_MIPMAPS)
    tex.set_editor_property("address_x", u.TextureAddress.TA_WRAP)
    tex.set_editor_property("address_y", u.TextureAddress.TA_WRAP)
    tex.set_editor_property("filter", u.TextureFilter.TF_BILINEAR)
    tex.set_editor_property("never_stream", True)
    assert assets.save_loaded_asset(tex, False), f"Failed saving {tex_path}"
    u.log(f"Weather assets saved {tex_path} ({tex.blueprint_get_size_x()}x{tex.blueprint_get_size_y()})")

    try:
        png_path.unlink(missing_ok=True)
    except OSError:
        pass
    return tex


def create_mpc_tour_weather():
    path = f"{ASSET_DIR}/MPC_TourWeather"
    if assets.does_asset_exist(path):
        mpc = assets.load_asset(path)
        assert mpc, f"Failed to load {path}"
        # Preserve existing parameter GUIDs so no track/vehicle material loses its CollectionParameter reference!
        scalars_list = list(mpc.get_editor_property("scalar_parameters"))
        vectors_list = list(mpc.get_editor_property("vector_parameters"))
        existing_s = {str(p.get_editor_property("parameter_name")) for p in scalars_list}
        existing_v = {str(p.get_editor_property("parameter_name")) for p in vectors_list}
        req_s = {"RainIntensity", "GlobalWetness", "GlobalPuddleLevel", "WeatherTime",
                 "RainLightActive", "HeadlightBoost", "CameraFovScale", "ShowroomMask"}
        req_v = {"WindAndCamVel", "CamWorldVel", "SunAndSkyTint"}
        wave4_v = [
            ("FocusHeadlightPos", u.LinearColor(0.0, 0.0, -50000.0, 0.0)),
            ("FocusHeadlightDir", u.LinearColor(1.0, 0.0, 0.0, 5200.0)),
        ]
        if req_s.issubset(existing_s) and req_v.issubset(existing_v):
            added = 0
            for vname, vcol in wave4_v:
                if vname not in existing_v:
                    p = u.CollectionVectorParameter()
                    p.set_editor_property("parameter_name", vname)
                    p.set_editor_property("default_value", vcol)
                    vectors_list.append(p)
                    added += 1
            if added > 0:
                mpc.set_editor_property("vector_parameters", vectors_list)
                assert assets.save_loaded_asset(mpc, False), f"Failed saving appended Wave 4 vectors to {path}"
                u.log(f"Weather assets appended {added} Wave 4 vector(s) to {path} preserving existing GUIDs ({len(scalars_list)} scalars, {len(vectors_list)} vectors)")
            else:
                u.log(f"Weather assets preserved existing {path} GUIDs ({len(existing_s)} scalars, {len(existing_v)} vectors)")
            return mpc
    else:
        mpc = tools.create_asset(
            "MPC_TourWeather",
            ASSET_DIR,
            u.MaterialParameterCollection,
            u.MaterialParameterCollectionFactoryNew(),
        )
    assert mpc, f"Failed to create/load {path}"

    scalar_defs = [
        ("RainIntensity", 0.0),
        ("GlobalWetness", 0.0),
        ("GlobalPuddleLevel", 0.0),
        ("WeatherTime", 0.0),
        ("RainLightActive", 0.0),
        ("HeadlightBoost", 1.0),
        ("CameraFovScale", 1.0),
        ("ShowroomMask", 1.0),
    ]
    vector_defs = [
        ("WindAndCamVel", u.LinearColor(0.0, 0.0, 0.0, 0.0)),
        ("CamWorldVel", u.LinearColor(0.0, 0.0, 0.0, 1.0)),
        ("SunAndSkyTint", u.LinearColor(0.42, 0.50, 0.62, 1.0)),
        ("FocusHeadlightPos", u.LinearColor(0.0, 0.0, -50000.0, 0.0)),
        ("FocusHeadlightDir", u.LinearColor(1.0, 0.0, 0.0, 5200.0)),
    ]

    scalars = []
    for name, val in scalar_defs:
        p = u.CollectionScalarParameter()
        p.set_editor_property("parameter_name", name)
        p.set_editor_property("default_value", float(val))
        scalars.append(p)

    vectors = []
    for name, col in vector_defs:
        p = u.CollectionVectorParameter()
        p.set_editor_property("parameter_name", name)
        p.set_editor_property("default_value", col)
        vectors.append(p)

    mpc.set_editor_property("scalar_parameters", scalars)
    mpc.set_editor_property("vector_parameters", vectors)
    assert assets.save_loaded_asset(mpc, False), f"Failed saving {path}"
    u.log(f"Weather assets saved {path} ({len(scalars)} scalars, {len(vectors)} vectors)")
    return mpc


def create_default_wetness_texture():
    png_path = TEMP_DIR / "T_TrackWetness_Default.png"
    write_zero_rgba_png(png_path, 4, 4)

    task = u.AssetImportTask()
    task.filename = str(png_path.resolve())
    task.destination_path = ASSET_DIR
    task.destination_name = "T_TrackWetness_Default"
    task.replace_existing = True
    task.automated = True
    task.save = True
    tools.import_asset_tasks([task])

    tex_path = f"{ASSET_DIR}/T_TrackWetness_Default"
    tex = assets.load_asset(tex_path)
    assert tex, f"Failed importing {tex_path}"

    # Uncompressed linear BGRA8, no mips, wrap along track (X), clamp across track (Y).
    tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP)
    tex.set_editor_property("srgb", False)
    tex.set_editor_property("mip_gen_settings", u.TextureMipGenSettings.TMGS_NO_MIPMAPS)
    tex.set_editor_property("address_x", u.TextureAddress.TA_WRAP)
    tex.set_editor_property("address_y", u.TextureAddress.TA_CLAMP)
    tex.set_editor_property("filter", u.TextureFilter.TF_BILINEAR)
    tex.set_editor_property("never_stream", True)
    assert assets.save_loaded_asset(tex, False), f"Failed saving {tex_path}"
    u.log(f"Weather assets saved {tex_path} ({tex.blueprint_get_size_x()}x{tex.blueprint_get_size_y()})")

    try:
        png_path.unlink(missing_ok=True)
    except OSError:
        pass
    return tex


def load_or_create_material(name: str):
    path = f"{ASSET_DIR}/{name}"
    if assets.does_asset_exist(path):
        m = assets.load_asset(path)
    else:
        m = tools.create_asset(name, ASSET_DIR, u.Material, u.MaterialFactoryNew())
    assert m, f"Failed creating material {path}"
    edit.delete_all_material_expressions(m)
    return m


def make_node(mat, kind: str, x: int, y: int, **props):
    n = edit.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for k, v in props.items():
        n.set_editor_property(k, v)
    return n


def wire(a, b, key: str, out: str = ""):
    if not edit.connect_material_expressions(a, out, b, key):
        raise ValueError(f"Bad connection: {a} ({out}) -> {b} ({key})")


def out_prop(mat, expr, prop_name: str, out: str = ""):
    if not edit.connect_material_property(expr, out, getattr(u.MaterialProperty, "MP_" + prop_name)):
        raise ValueError(f"Bad material property connection: {expr} -> MP_{prop_name}")


def mpc_param(mat, mpc, param_name: str, x: int, y: int):
    return make_node(mat, "CollectionParameter", x, y, collection=mpc, parameter_name=param_name)


def make_custom(mat, x: int, y: int, label: str, code: str, size: int, **sources):
    inputs = []
    for name in sources:
        pin = u.CustomInput()
        pin.set_editor_property("input_name", name)
        inputs.append(pin)
    n = make_node(
        mat,
        "Custom",
        x,
        y,
        description=label,
        code=code,
        inputs=inputs,
        output_type=getattr(u.CustomMaterialOutputType, f"CMOT_FLOAT{size}"),
    )
    for name, src in sources.items():
        expr, ch = src if isinstance(src, tuple) else (src, "")
        wire(expr, n, name, ch)
    return n


def create_rain_volume_material(mpc):
    """1-DC GPU toroidal vertex-wrapped rain volume material (zero TV hard-cut gap)."""
    mat = load_or_create_material("M_TourRainVolume")
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("allow_front_layer_translucency", False)
    mat.set_editor_property("screen_space_reflections", False)
    mat.set_editor_property("output_translucent_velocity", False)

    rain_int = mpc_param(mat, mpc, "RainIntensity", -1100, -400)
    wx_time = mpc_param(mat, mpc, "WeatherTime", -1100, -280)
    fov_scale = mpc_param(mat, mpc, "CameraFovScale", -1100, -160)
    showroom = mpc_param(mat, mpc, "ShowroomMask", -1100, -40)
    wind_cam = mpc_param(mat, mpc, "WindAndCamVel", -1100, 100)
    cam_vel = mpc_param(mat, mpc, "CamWorldVel", -1100, 240)
    sun_sky = mpc_param(mat, mpc, "SunAndSkyTint", -1100, 380)

    uv0 = make_node(mat, "TextureCoordinate", -1100, 540, coordinate_index=0)
    vc = make_node(mat, "VertexColor", -1100, 680)
    wpos = make_node(mat, "WorldPosition", -1100, 820)
    campos = make_node(mat, "CameraPositionWS", -1100, 960)

    box_size_cm = make_node(mat, "ScalarParameter", -1100, 1100, parameter_name="ToroidalBoxSizeCm", default_value=1400.0)
    fall_speed_cm = make_node(mat, "ScalarParameter", -1100, 1220, parameter_name="FallSpeedCmPerSec", default_value=1100.0)

    # Pure GPU toroidal wrapping in WPO (Item 446 fix: split VC_RGB/VC_A & wrap by fall+wind only).
    wpo = make_custom(
        mat,
        -460,
        420,
        "GPU toroidal rain streak world-position offset (no CamVel*Time jitter)",
        """
float active = saturate(RainInt) * saturate(Showroom);
if (active <= 1e-4) return float3(0.0, 0.0, -50000.0);
float box = max(BoxSize, 200.0);
float3 fallWindVel = float3(WindCam.x * 100.0, WindCam.y * 100.0, -FallSpeed);
float3 shifted = WPos - CamPos + fallWindVel * Time;
float3 wrapped = frac(shifted / box) * box - 0.5 * box;
float3 quadCenter = CamPos + wrapped;
float3 relVel = fallWindVel - CamVel.xyz * 100.0;
float relSpeed = max(length(relVel), 100.0);
float3 streakDir = relVel / relSpeed;
float3 toCam = CamPos - quadCenter;
float dist = max(length(toCam), 1.0);
float3 viewDir = toCam / dist;
float3 sideAxis = cross(streakDir, viewDir);
float sideLen = length(sideAxis);
sideAxis = (sideLen > 1e-4) ? (sideAxis / sideLen) : float3(1.0, 0.0, 0.0);
float halfW = max(0.32, dist * 0.00046);
float halfL = 22.0 * clamp(relSpeed / 1180.0, 0.85, 2.2);
float sx = (UV0.x - 0.5) * 2.0;
float sy = (UV0.y - 0.5) * 2.0;
return (quadCenter + sideAxis * (sx * halfW) + streakDir * (sy * halfL)) - WPos;
""",
        3,
        RainInt=rain_int,
        Showroom=showroom,
        BoxSize=box_size_cm,
        FallSpeed=fall_speed_cm,
        WindCam=(wind_cam, ""),
        CamVel=(cam_vel, ""),
        WPos=wpos,
        CamPos=campos,
        Time=wx_time,
        UV0=uv0,
    )
    out_prop(mat, wpo, "WORLD_POSITION_OFFSET")

    emissive = make_custom(
        mat,
        -460,
        -180,
        "Unlit sky-tinted rain streak radiance",
        """
float3 baseTint = max(SunSky.rgb, float3(0.32, 0.36, 0.42));
return baseTint * lerp(1.35, 2.20, saturate(RainInt)) * saturate(Showroom);
""",
        3,
        SunSky=(sun_sky, ""),
        RainInt=rain_int,
        Showroom=showroom,
    )
    out_prop(mat, emissive, "EMISSIVE_COLOR")

    opacity = make_custom(
        mat,
        -460,
        60,
        "Soft rain streak alpha (fixed VC_A pin) with FOV telephoto attenuation and showroom suppression",
        """
float active = saturate(RainInt) * saturate(Showroom);
if (active <= 1e-4) return 0.0;
float uEdge = 1.0 - smoothstep(0.08, 0.50, abs(UV0.x - 0.5));
float vEdge = smoothstep(0.0, 0.20, UV0.y) * (1.0 - smoothstep(0.78, 1.0, UV0.y));
float fovAtten = clamp(FovScale, 0.35, 1.0);
float perStreak = max(VC_A, 0.35);
return saturate(active * uEdge * vEdge * fovAtten * perStreak * 0.22);
""",
        1,
        RainInt=rain_int,
        Showroom=showroom,
        UV0=uv0,
        FovScale=fov_scale,
        VC_A=(vc, "A"),
    )
    out_prop(mat, opacity, "OPACITY")

    assert assets.save_loaded_asset(mat, False), "Failed saving M_TourRainVolume"
    u.log("Weather assets saved /Game/Rendering/M_TourRainVolume")
    return mat


def create_tire_wet_spray_material(mpc, noise_lut):
    """Visuals 3.0 Wave 4 + P1.3-A3: Physically lit, VSM-shadow-receiving 3-layer wet tire &
    diffuser twin-vortex spray material with Henyey-Greenstein headlight forward scattering.

    Uses MSM_DEFAULT_LIT + TLM_VOLUMETRIC_PER_VERTEX_DIRECTIONAL (modular across both CPU
    UTourVfxQuadMeshComponent and GPU Niagara emitters via MPC_TourWeather), preserving
    2-tap T_TireWetSpray_NoiseLUT morphology, output_translucent_velocity=False, and DepthFade.
    """
    mat = load_or_create_material("M_TireWetSpray")
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
    mat.set_editor_property(
        "translucency_lighting_mode",
        u.TranslucencyLightingMode.TLM_VOLUMETRIC_PER_VERTEX_DIRECTIONAL,
    )
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("allow_front_layer_translucency", False)
    mat.set_editor_property("screen_space_reflections", False)
    mat.set_editor_property("output_translucent_velocity", False)

    vc = make_node(mat, "VertexColor", -1120, -320)
    uv0 = make_node(mat, "TextureCoordinate", -1120, -120, coordinate_index=0)
    uv1 = make_node(mat, "TextureCoordinate", -1120, 60, coordinate_index=1)
    sun_sky = mpc_param(mat, mpc, "SunAndSkyTint", -1120, -520)
    showroom = mpc_param(mat, mpc, "ShowroomMask", -1120, -680)
    cam_vel = mpc_param(mat, mpc, "CamWorldVel", -1120, -840)
    head_pos = mpc_param(mat, mpc, "FocusHeadlightPos", -1120, -1000)
    head_dir = mpc_param(mat, mpc, "FocusHeadlightDir", -1120, -1140)
    wpos = make_node(mat, "WorldPosition", -1120, -1280)
    cpos = make_node(mat, "CameraPositionWS", -1120, -1420)
    depth_dist = make_node(mat, "ScalarParameter", -1120, 260, parameter_name="DepthFadeDistance", default_value=52.0)
    noise_tex = make_node(
        mat,
        "TextureObjectParameter",
        -1120,
        420,
        texture=noise_lut,
        parameter_name="SprayNoiseLUT",
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
    )

    # Physical water-mist diffuse albedo fed into UE's directional + VSM shadow + SkyLight volumetric shading
    # Visuals 3.1B: Cooler storm-shadowed DiffuserVortex albedo prevents milky-white center sightline washout
    # while keeping ContactSplash crisply legible.
    base_col = make_custom(
        mat,
        -520,
        -680,
        "Visuals 3.1B volumetric lit/shadowed 3-layer wet spray diffuse albedo",
        """
float2 p = (UV0 - 0.5) * 2.0;
float layerIdx = floor(max(UV1.x, 0.0) + 1e-4);
float seed = frac(UV1.x);
float age = saturate(UV1.y);
float2 lutUv = UV0 * 0.85 + float2(seed * 1.37 + age * 0.16, seed * 0.79 - age * 0.12);
float4 nSample = Texture2DSampleLevel(NoiseLut, NoiseLutSampler, lutUv, 0.0);
float wisp = ((nSample.r * 0.65 + nSample.b * 0.35) - 0.5) * 2.0;
float bright = max(CamVel.a, 0.45);
float selfOcc = lerp(0.60, 1.04, saturate(0.50 - p.y * 0.40 + wisp * 0.22));
float layerLuma = (layerIdx < 0.5) ? 1.14 : ((layerIdx < 1.5) ? 0.94 : 0.76);
// Optically thin translucent mist albedo prevents double-lighting whiteout under 210 cd LED SpotLights
float3 mistAlbedo = min(Col, float3(0.64, 0.65, 0.68)) * (0.42 * selfOcc * layerLuma * clamp(bright, 0.52, 1.02));
return saturate(mistAlbedo) * saturate(Showroom);
""",
        3,
        Col=(vc, ""),
        UV0=uv0,
        UV1=uv1,
        CamVel=(cam_vel, ""),
        Showroom=showroom,
        NoiseLut=noise_tex,
    )
    out_prop(mat, base_col, "BASE_COLOR")

    rough_c = make_node(mat, "Constant", -520, -480, r=0.88)
    out_prop(mat, rough_c, "ROUGHNESS")

    emissive = make_custom(
        mat,
        -520,
        -300,
        "Wave 4 Henyey-Greenstein headlight forward scatter + internal crimson taillight backscatter",
        """
float show = saturate(Showroom);
if (show <= 1e-4) return float3(0.0, 0.0, 0.0);
float2 p = (UV0 - 0.5) * 2.0;
float layerIdx = floor(max(UV1.x, 0.0) + 1e-4);
float seed = frac(UV1.x);
float age = saturate(UV1.y);
float2 lutUv = UV0 * 0.85 + float2(seed * 1.37 + age * 0.16, seed * 0.79 - age * 0.12);
float4 nSample = Texture2DSampleLevel(NoiseLut, NoiseLutSampler, lutUv, 0.0);
float wisp = ((nSample.r * 0.65 + nSample.b * 0.35) - 0.5) * 2.0;
float turb = 0.78 + 0.40 * saturate(wisp * 0.5 + 0.5);

// 1. Subtle sky-ambient volumetric fill (keeps spray shadowed under bridges/trees without crushing black)
float3 skyIrrad = max(SunSky.rgb, float3(0.16, 0.20, 0.26));
float3 ambientFill = min(Col, float3(0.64, 0.65, 0.68)) * skyIrrad * 0.07 * turb;

// 2. Physical Henyey-Greenstein (g = 0.72) + Beer-Lambert (sigma_t = 0.00052 cm^-1) forward-scatter lobe
//    (calibrated as a restrained anisotropic complement to TLM_VolumetricPerVertexDirectional SpotLight lighting)
float3 headScatter = float3(0.0, 0.0, 0.0);
float headStrength = saturate(HeadPos.w);
if (headStrength > 1e-3)
{
    float3 toPuff = WPos - HeadPos.xyz;
    float distCm = length(toPuff);
    float maxRange = max(HeadDir.w, 1200.0);
    if (distCm > 180.0 && distCm < maxRange)
    {
        float3 lightDir = toPuff / max(distCm, 1.0);
        float3 beamAxis = normalize(HeadDir.xyz + float3(1e-5, 0.0, 0.0));
        float cosCone = dot(lightDir, beamAxis);
        // Dual-beam angular profile matching FocusHeadlightOuterConeDeg (36 deg) & inner core (15 deg)
        float coneMask = smoothstep(0.8090, 0.9659, cosCone);
        // Beer-Lambert optical extinction + gentle near-car ramp avoiding close-range SpotLight double-count
        float rangeTrans = exp(-distCm * 0.00052) * smoothstep(180.0, 520.0, distCm) * (1.0 - smoothstep(maxRange * 0.72, maxRange, distCm));
        // Henyey-Greenstein water-droplet phase function (g = 0.72)
        float3 viewDir = normalize(WPos - CamPos);
        float cosTheta = dot(viewDir, lightDir);
        const float g = 0.72;
        float denom = max(1.0 + g * g - 2.0 * g * cosTheta, 0.12);
        float hgPhase = (1.0 - g * g) / (4.0 * 3.14159265 * pow(denom, 1.5));
        float phaseGain = clamp(hgPhase * 1.45, 0.15, 1.35);
        float3 ledColor = float3(0.88, 0.93, 1.00); // 5800 K motorsport LED headlamp spectrum
        headScatter = ledColor * (headStrength * coneMask * rangeTrans * phaseGain * turb * 0.22);
    }
}

// 3. Visuals 3.1B: Tightened internal crimson taillight / brake-light / 4 Hz FIA rain-light backscatter
//    Hugs active rear lamps & central rain-light plume cleanly without wide pink diffuser fog halos.
float redExcess = max(Col.r - 0.72, 0.0);
float radialCore = exp(-dot(p, p) * lerp(3.4, 1.90, age));
float ageFade = exp(-age * 4.6) * (1.0 - smoothstep(0.22, 0.54, age));
float layerRedScale = (layerIdx > 1.5) ? 0.44 : 0.85;
float3 crimsonCol = float3(1.0, 0.007, 0.011);
float3 redBackscatter = crimsonCol * redExcess * ageFade * layerRedScale * (0.28 + 0.86 * radialCore) * turb * 0.88;

return (ambientFill + headScatter + redBackscatter) * show;
""",
        3,
        Col=(vc, ""),
        UV0=uv0,
        UV1=uv1,
        SunSky=(sun_sky, ""),
        Showroom=showroom,
        HeadPos=(head_pos, ""),
        HeadDir=(head_dir, ""),
        WPos=wpos,
        CamPos=cpos,
        NoiseLut=noise_tex,
    )
    out_prop(mat, emissive, "EMISSIVE_COLOR")

    shape = make_custom(
        mat,
        -560,
        60,
        "P1.3-A3 2-tap LUT 3-layer spray morphology: ContactSplash, RoosterTail, DiffuserVortex",
        """
float2 p = (UV0 - 0.5) * 2.0;
float pLen = length(p);
float quadSafe = 1.0 - smoothstep(0.74, 0.98, pLen);
if (quadSafe <= 1e-4) return 0.0;

float layerIdx = floor(max(UV1.x, 0.0) + 1e-4);
float seed = frac(UV1.x);
float age = saturate(UV1.y);
float ang = seed * 6.2831853 + age * lerp(0.8, 1.9, saturate(layerIdx * 0.5));
float sa, ca;
sincos(ang, sa, ca);
float2 rp = float2(p.x * ca - p.y * sa, p.x * sa + p.y * ca);
float2 seedOff = float2(seed * 1.73, seed * 2.41);

// Tap 1: 2D domain-warp vector from periodic R8G8 channels of T_TireWetSpray_NoiseLUT
float2 warpUv = rp * ((layerIdx < 0.5) ? 0.62 : 0.44) + seedOff + float2(age * 0.22, -age * 0.19);
float4 nWarp = Texture2DSampleLevel(NoiseLut, NoiseLutSampler, warpUv, 0.0);
float2 warpVec = (nWarp.rg * 2.0 - 1.0);

if (layerIdx < 0.5)
{
    // Layer 0 (Visuals 3.1B): Contact Splash Jet — sharper directional liquid spray filaments & micro-droplet burst
    float2 anisoSp = float2(rp.x * 1.35, rp.y * 0.78) + warpVec * (0.24 * (0.40 + 0.55 * age));
    float sr = length(anisoSp);
    float2 detailUv = float2(anisoSp.x * 1.25, anisoSp.y * 0.68) + seedOff * 1.31 + float2(-age * 0.18, age * 0.34);
    float4 nDet = Texture2DSampleLevel(NoiseLut, NoiseLutSampler, detailUv, 0.0);
    float sprayFbm = (nDet.r * 0.42 + nDet.b * 0.32 + nDet.a * 0.26) * 2.0 - 1.0;
    float filamentMask = (1.0 - smoothstep(0.06, 0.80, sr + sprayFbm * 0.32)) * saturate(0.56 + 0.56 * sprayFbm);
    float fineFlecks = pow(saturate(nDet.a), 2.3) * (1.0 - smoothstep(0.14, 0.84, sr)) * 0.78;
    float splash = saturate(filamentMask * 0.72 + fineFlecks) * quadSafe;
    return min(0.36, saturate(Alpha * splash * saturate(Showroom)));
}

// Layer 1 (RoosterTail) & Layer 2 (DiffuserVortex): 2-tap LUT sculpted swirling mist preserving lead-car legibility
float warpAmp = (layerIdx > 1.5) ? 0.32 : 0.24;
float2 wp = rp + warpVec * (warpAmp * (0.55 + 0.60 * age));
float r = length(wp);
float2 fbmUv = wp * 0.56 + seedOff * 1.17 + float2(age * 0.18, -age * 0.14);
float4 nFbm = Texture2DSampleLevel(NoiseLut, NoiseLutSampler, fbmUv, 0.0);
float fbm = (nFbm.r * 0.52 + nFbm.b * 0.32 + nFbm.a * 0.16) * 2.0 - 1.0;

// Visuals 3.1B: Sculpted billowing turbulence on DiffuserVortex avoids flat milky whiteout in center sightline
float edgeLo = (layerIdx > 1.5) ? 0.12 : 0.08;
float edgeHi = (layerIdx > 1.5) ? 0.88 : 0.85;
float body = 1.0 - smoothstep(edgeLo, edgeHi, r + fbm * (0.28 + 0.18 * age));
float softPow = (layerIdx > 1.5) ? 1.32 : 1.38;
float softMist = pow(saturate(body), softPow) * saturate(0.60 + 0.40 * fbm) * quadSafe;
return min(0.38, saturate(Alpha * softMist * saturate(Showroom)));
""",
        1,
        Alpha=(vc, "A"),
        UV0=uv0,
        UV1=uv1,
        Showroom=showroom,
        NoiseLut=noise_tex,
    )

    depth_fade = make_node(mat, "DepthFade", -260, 180, fade_distance_default=52.0)
    wire(shape, depth_fade, "Opacity")
    wire(depth_dist, depth_fade, "FadeDistance")
    out_prop(mat, depth_fade, "OPACITY")

    assert assets.save_loaded_asset(mat, False), "Failed saving M_TireWetSpray"
    u.log("Weather assets saved /Game/Rendering/M_TireWetSpray (P1.3-A3 2-tap LUT 3-layer ACC-Intense)")
    return mat


def create_rain_squall_sheets_material(mpc):
    """M6 1-DC wind-driven distant storm squall sheets (25-110 m translucent rain curtains).

    Uses MSM_UNLIT + BLEND_TRANSLUCENT + output_translucent_velocity=False for zero ghosting
    and zero HWRT BLAS overhead (rendered on UTourVfxQuadMeshComponent).
    """
    mat = load_or_create_material("M_TourRainSquallSheets")
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("allow_front_layer_translucency", False)
    mat.set_editor_property("screen_space_reflections", False)
    mat.set_editor_property("output_translucent_velocity", False)

    rain_int = mpc_param(mat, mpc, "RainIntensity", -1120, -440)
    wx_time = mpc_param(mat, mpc, "WeatherTime", -1120, -320)
    showroom = mpc_param(mat, mpc, "ShowroomMask", -1120, -200)
    wind_cam = mpc_param(mat, mpc, "WindAndCamVel", -1120, -80)
    sun_sky = mpc_param(mat, mpc, "SunAndSkyTint", -1120, 40)
    uv0 = make_node(mat, "TextureCoordinate", -1120, 180, coordinate_index=0)
    uv1 = make_node(mat, "TextureCoordinate", -1120, 300, coordinate_index=1)
    vc = make_node(mat, "VertexColor", -1120, 420)
    depth_dist = make_node(mat, "ScalarParameter", -1120, 560, parameter_name="DepthFadeDistance", default_value=240.0)

    emissive = make_custom(
        mat,
        -520,
        -220,
        "M6 Storm sky-lit distant squall sheet radiance",
        """
float3 sky = max(SunSky.rgb, float3(0.26, 0.30, 0.36));
float heightGrad = lerp(0.84, 1.18, saturate(UV0.y));
return sky * lerp(0.95, 1.32, saturate(RainInt)) * heightGrad * saturate(Showroom);
""",
        3,
        SunSky=(sun_sky, ""),
        RainInt=rain_int,
        Showroom=showroom,
        UV0=uv0,
    )
    out_prop(mat, emissive, "EMISSIVE_COLOR")

    squall_alpha = make_custom(
        mat,
        -520,
        140,
        "M6 Wind-driven diagonal storm squall curtain waves (25-110 m atmospheric depth)",
        """
float active = saturate(RainInt) * saturate(Showroom);
if (active <= 0.04) return 0.0;
float seed = UV1.x;
float windSpeed = length(WindCam.xy);
float slant = clamp(windSpeed * 0.032, 0.06, 0.36);

// Diagonal sheared rain-sheet coordinates moving rapidly with wind gusts + gravity fall
float u = UV0.x * lerp(4.0, 9.0, UV1.y) + UV0.y * slant * 6.5 - Time * (0.28 + windSpeed * 0.045) + seed * 13.7;
float v = UV0.y * 2.4 + Time * 1.45 + seed * 7.3;

// Multi-scale streaking storm curtain bands (sweeping patches of heavy & light squall density)
float sheet1 = 0.5 + 0.5 * sin(u * 2.6 + sin(v * 1.4 + seed * 5.0) * 0.65);
float sheet2 = 0.5 + 0.5 * sin(u * 6.1 - v * 0.8 + seed * 11.3);
float streak = 0.5 + 0.5 * sin(u * 19.0 + sin(v * 2.5) * 0.4);
float curtain = pow(saturate(sheet1 * 0.55 + sheet2 * 0.30 + streak * 0.15), 1.65);

// Smooth fade at top sky edge, bottom ground edge, and panel ends (zero hard edges!)
float horizFade = smoothstep(0.0, 0.18, UV0.x) * (1.0 - smoothstep(0.82, 1.0, UV0.x));
float vertFade = smoothstep(0.0, 0.18, UV0.y) * (1.0 - smoothstep(0.68, 1.0, UV0.y));
float alpha = active * curtain * horizFade * vertFade * max(VC_A, 0.0) * lerp(0.06, 0.15, active);
return saturate(alpha);
""",
        1,
        RainInt=rain_int,
        Showroom=showroom,
        Time=wx_time,
        WindCam=(wind_cam, ""),
        UV0=uv0,
        UV1=uv1,
        VC_A=(vc, "A"),
    )

    depth_fade = make_node(mat, "DepthFade", -240, 220, fade_distance_default=240.0)
    wire(squall_alpha, depth_fade, "Opacity")
    wire(depth_dist, depth_fade, "FadeDistance")
    out_prop(mat, depth_fade, "OPACITY")

    assert assets.save_loaded_asset(mat, False), "Failed saving M_TourRainSquallSheets"
    u.log("Weather assets saved /Game/Rendering/M_TourRainSquallSheets (M6 1-DC squall sheets)")
    return mat


def create_rain_splash_mist_material(mpc):
    """M6 Near-field ground & car-roof raindrop splash crown + rebound mist material.

    Stitches falling sky rain into wet asphalt & car body roofs/wings with zero RT overhead.
    """
    mat = load_or_create_material("M_TourRainSplashMist")
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("allow_front_layer_translucency", False)
    mat.set_editor_property("screen_space_reflections", False)
    mat.set_editor_property("output_translucent_velocity", False)

    rain_int = mpc_param(mat, mpc, "RainIntensity", -1120, -380)
    showroom = mpc_param(mat, mpc, "ShowroomMask", -1120, -260)
    sun_sky = mpc_param(mat, mpc, "SunAndSkyTint", -1120, -140)
    uv0 = make_node(mat, "TextureCoordinate", -1120, 20, coordinate_index=0)
    uv1 = make_node(mat, "TextureCoordinate", -1120, 140, coordinate_index=1)
    vc = make_node(mat, "VertexColor", -1120, 260)
    depth_dist = make_node(mat, "ScalarParameter", -1120, 400, parameter_name="DepthFadeDistance", default_value=14.0)

    emissive = make_custom(
        mat,
        -520,
        -180,
        "M6 Crisp storm-lit splash crown & rebound mist radiance",
        """
float3 sky = max(SunSky.rgb, float3(0.32, 0.36, 0.42));
float sparkle = lerp(1.25, 1.65, saturate(UV1.y));
return Col * sky * sparkle * saturate(Showroom);
""",
        3,
        Col=(vc, ""),
        SunSky=(sun_sky, ""),
        UV1=uv1,
        Showroom=showroom,
    )
    out_prop(mat, emissive, "EMISSIVE_COLOR")

    splash_alpha = make_custom(
        mat,
        -520,
        120,
        "M6 Animated upward splash crown + fine rebound mist puff",
        """
float active = saturate(RainInt) * saturate(Showroom);
if (active <= 0.02) return 0.0;
float phase = saturate(UV1.y);
float seed = frac(UV1.x);
float2 p = float2((UV0.x - 0.5) * 2.0, UV0.y); // p.x in [-1,1], p.y = 0 at base, 1 at top

// Rising fan-shaped splash crown droplets + soft mist dome at ground/roof impact point
float fanW = lerp(0.28, 0.88, saturate(p.y * 0.85 + phase * 0.55));
float xNorm = abs(p.x) / max(fanW, 0.15);
float yRise = saturate(1.0 - abs(p.y - lerp(0.18, 0.62, phase)) * 2.3);
float mistDome = (1.0 - smoothstep(0.15, 0.98, xNorm)) * yRise * smoothstep(0.0, 0.14, p.y) * (1.0 - smoothstep(0.72, 1.0, p.y));

// Fine spiky crown jets early in splash life
float jetFreq = sin(p.x * 16.0 + seed * 19.7) * 0.5 + 0.5;
float crownJets = pow(jetFreq, 2.4) * (1.0 - smoothstep(0.0, 0.65, phase)) * smoothstep(0.04, 0.25, p.y) * (1.0 - smoothstep(0.50, 0.92, p.y)) * (1.0 - smoothstep(0.35, 0.95, xNorm));

float lifeEnv = smoothstep(0.0, 0.12, phase) * pow(1.0 - phase, 1.35);
float shape = saturate(mistDome * 0.65 + crownJets * 0.85) * lifeEnv;
return min(0.34, saturate(active * VC_A * shape));
""",
        1,
        RainInt=rain_int,
        Showroom=showroom,
        UV0=uv0,
        UV1=uv1,
        VC_A=(vc, "A"),
    )

    depth_fade = make_node(mat, "DepthFade", -240, 180, fade_distance_default=14.0)
    wire(splash_alpha, depth_fade, "Opacity")
    wire(depth_dist, depth_fade, "FadeDistance")
    out_prop(mat, depth_fade, "OPACITY")

    assert assets.save_loaded_asset(mat, False), "Failed saving M_TourRainSplashMist"
    u.log("Weather assets saved /Game/Rendering/M_TourRainSplashMist (M6 ground & roof splash mist)")
    return mat


def create_rain_lens_pp_material(mpc, voronoi_lut):
    """Visuals 3.2B + P1.3-B1: Pre-tonemap HDR Voronoi LUT edge rain lens (0 MB RT pool).

    Visuals 3.2B upgrade:
      - Moves MD_POST_PROCESS to BL_SCENE_COLOR_BEFORE_BLOOM (UE 5.9 pre-tonemap linear HDR scene color)
        so droplets over glowing GT3 brake lights, headlamps, and sun glints refract true linear HDR
        energy into crisp HDR specular bokeh crescents that feed naturally into Bloom & ACES Tonemapper!
      - Preserves P1.3-B1 single-tap PostProcessInput0 early-out for the central ~66% clear view and
        empty bezel pixels, coprime-tiled Voronoi LUT lookups, strict isfinite() safety clamps, and
        0.00 ms / 0 MB RT pool overhead when dry, Showroom, CircuitShowcase, or RenderStability.
    """
    mat = load_or_create_material("M_PP_RainLens")
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_POST_PROCESS)
    if hasattr(u, "BlendableLocation"):
        for candidate in ("BL_SCENE_COLOR_BEFORE_BLOOM", "BL_SCENE_COLOR_BEFORE_TONEMAPPING", "BL_BEFORE_TONEMAPPING", "BL_SCENE_COLOR_AFTER_DOF"):
            if hasattr(u.BlendableLocation, candidate):
                mat.set_editor_property("blendable_location", getattr(u.BlendableLocation, candidate))
                break

    spos = make_node(mat, "ScreenPosition", -1240, -360)
    base_scene = make_node(
        mat,
        "SceneTexture",
        -960,
        -360,
        scene_texture_id=u.SceneTextureId.PPI_POST_PROCESS_INPUT0,
    )
    rain_int = mpc_param(mat, mpc, "RainIntensity", -1240, -120)
    wx_time = mpc_param(mat, mpc, "WeatherTime", -1240, 0)
    showroom = mpc_param(mat, mpc, "ShowroomMask", -1240, 120)
    wind_cam = mpc_param(mat, mpc, "WindAndCamVel", -1240, 240)
    lens_weight = make_node(mat, "ScalarParameter", -1240, 360, parameter_name="LensWeight", default_value=0.0)
    clear_radius = make_node(mat, "ScalarParameter", -1240, 480, parameter_name="CenterClearRadius", default_value=0.66)
    draft_spray = make_node(mat, "ScalarParameter", -1240, 600, parameter_name="DraftSprayExposure", default_value=0.0)
    voronoi_tex = make_node(
        mat,
        "TextureObjectParameter",
        -1240,
        740,
        texture=voronoi_lut,
        parameter_name="RainLensVoronoiLUT",
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
    )

    pp_emissive = make_custom(
        mat,
        -360,
        -80,
        "Visuals 3.2B Pre-tonemap HDR Voronoi LUT + single-tap early-out + HDR bokeh crescent rain lens",
        """
// 1. Immediate single-tap pass-through when dry/Showroom or inside central ~66% crystal-clear driving view.
float3 safeBase = isfinite(dot(BaseCol.rgb, float3(1.0, 1.0, 1.0))) ? max(BaseCol.rgb, 0.0) : float3(0.0, 0.0, 0.0);
float eff = saturate((RainInt + DraftSpray * 0.75) * LensWeight * Showroom);
if (eff <= 1e-4) return safeBase;

float2 c = (UV - 0.5) * 2.0;
float r = length(c * float2(0.94, 1.06));
float edgeMask = smoothstep(clamp(ClearRad, 0.45, 0.85), 1.05, r);
if (edgeMask <= 1e-4) return safeBase;

float speedNorm = saturate(WindCam.a / 55.0);
float2 radialDir = normalize(c + float2(1e-4, 1e-4));
float2 uvWarp = UV + float2(sin(UV.y * 7.3) * 0.008, cos(UV.x * 6.1) * 0.006);

float2 totalOff = float2(0.0, 0.0);
float totalMask = 0.0;
float totalBokeh = 0.0;

// Layer 1 (Large foreground teardrops): scale (0.58, 0.33), +9 deg, stick-slip vertical drip + radial fling
{
    float ca = 0.9877, sa = 0.1564;
    float2 q1 = uvWarp * float2(0.58, 0.33);
    float2 p1 = float2(q1.x * ca - q1.y * sa, q1.x * sa + q1.y * ca);
    float colBand = floor(p1.x * 12.0);
    float colSeed = frac(sin(colBand * 127.1 + 3.7) * 43758.5453);
    float slipPhase = Time * (0.08 + 0.12 * colSeed) * (1.0 - 0.55 * speedNorm) + colSeed * 9.0;
    float stickSlip = floor(slipPhase) + smoothstep(0.65, 1.0, frac(slipPhase));
    p1.y -= stickSlip * 0.035;
    float2 rRot = float2(radialDir.x * ca - radialDir.y * sa, radialDir.x * sa + radialDir.y * ca);
    p1 -= rRot * (Time * 0.018 * speedNorm);
    float4 s1 = Texture2DSampleLevel(VoronoiLut, VoronoiLutSampler, p1, 0.0);
    float2 nLoc = (s1.rg * 2.0 - 1.0);
    float2 nScr = float2(nLoc.x * ca + nLoc.y * sa, -nLoc.x * sa + nLoc.y * ca);
    totalOff += nScr * (s1.b * 0.024);
    totalMask = max(totalMask, s1.b);
    totalBokeh = max(totalBokeh, s1.b * lerp(0.70, 1.00, s1.a));
}

// Layer 2 (Medium clustered droplets): coprime scale (0.97, 0.55), +27 deg, independent flow & offset
{
    float ca = 0.8910, sa = 0.4540;
    float2 flow2 = lerp(float2(0.0, 0.18), radialDir * 0.95, speedNorm);
    float2 q2 = (uvWarp - flow2 * (Time * 0.09)) * float2(0.97, 0.55);
    float2 p2 = float2(q2.x * ca - q2.y * sa, q2.x * sa + q2.y * ca) + float2(0.37, 0.61);
    float4 s2 = Texture2DSampleLevel(VoronoiLut, VoronoiLutSampler, p2, 0.0);
    float2 nLoc = (s2.rg * 2.0 - 1.0);
    float2 nScr = float2(nLoc.x * ca + nLoc.y * sa, -nLoc.x * sa + nLoc.y * ca);
    totalOff += nScr * (s2.b * 0.016);
    totalMask = max(totalMask, s2.b * 0.90);
    totalBokeh = max(totalBokeh, s2.b * 0.78 * lerp(0.58, 0.95, s2.a));
}

// Layer 3 (Fine outer-bezel micro-spray beads): coprime scale (1.93, 1.09), -33 deg, gated to edgeMask > 0.16
if (edgeMask > 0.16)
{
    float ca = 0.8387, sa = -0.5446;
    float2 q3 = (uvWarp - radialDir * (Time * (0.025 + 0.11 * speedNorm))) * float2(1.93, 1.09);
    float2 p3 = float2(q3.x * ca - q3.y * sa, q3.x * sa + q3.y * ca) + float2(0.73, 0.19);
    float4 s3 = Texture2DSampleLevel(VoronoiLut, VoronoiLutSampler, p3, 0.0);
    float2 nLoc = (s3.rg * 2.0 - 1.0);
    float2 nScr = float2(nLoc.x * ca + nLoc.y * sa, -nLoc.x * sa + nLoc.y * ca);
    float outerRing = smoothstep(0.16, 0.80, edgeMask);
    totalOff += nScr * (s3.b * outerRing * 0.010);
    totalMask = max(totalMask, s3.b * outerRing * 0.76);
    totalBokeh = max(totalBokeh, s3.b * outerRing * 0.52);
}

float rimBokeh = smoothstep(0.58, 1.00, edgeMask) * 0.28;
float visGain = saturate(pow(eff, 0.55) * edgeMask);
float2 dropOff = totalOff * visGain;
float m = saturate(totalMask * visGain);
float b = saturate(max(totalBokeh, rimBokeh) * visGain);

// 2. Empty bezel pixel early-out: still only 1 single BaseSceneCol fetch!
if (m <= 1e-4 && b <= 0.01) return safeBase;

// 3. Pre-tonemap linear HDR refracted center & luminance-weighted optical bokeh lookups:
//    IMPORTANT (UE 5.9 MaterialTemplate.ush:3439): MaterialExpressionSceneTexture (BaseCol) multiplies
//    by View.OneOverPreExposure before handing off to custom nodes, whereas raw 3-arg SceneTextureLookup
//    does NOT. Multiplying every lookup by View.OneOverPreExposure keeps all 5 HDR taps in exact 1:1
//    linear HDR radiance space with BaseCol (zero brightness step or opaque grey blobs!).
float2 rUV = clamp(UV - dropOff, float2(0.001, 0.001), float2(0.999, 0.999));
float offLenSq = dot(dropOff, dropOff);
float invPreExp = View.OneOverPreExposure;
float3 c0 = (offLenSq > 1e-10)
    ? max(SceneTextureLookup(ViewportUVToSceneTextureUV(rUV, 14), 14, true).rgb * invPreExp, 0.0)
    : safeBase;
c0 = isfinite(dot(c0, float3(1.0, 1.0, 1.0))) ? min(c0, float3(48.0, 48.0, 48.0)) : safeBase;

if (m <= 1e-4)
{
    float2 dOff = float2(0.0064, 0.0076) * b;
    float3 cA = min(max(SceneTextureLookup(ViewportUVToSceneTextureUV(clamp(rUV + dOff, float2(0.001, 0.001), float2(0.999, 0.999)), 14), 14, true).rgb * invPreExp, 0.0), float3(48.0, 48.0, 48.0));
    float3 cB = min(max(SceneTextureLookup(ViewportUVToSceneTextureUV(clamp(rUV - dOff, float2(0.001, 0.001), float2(0.999, 0.999)), 14), 14, true).rgb * invPreExp, 0.0), float3(48.0, 48.0, 48.0));
    float3 rimCol = c0 * 0.40 + (cA + cB) * 0.30;
    return max(lerp(c0, rimCol, saturate(b * 1.15)), 0.0);
}

const float3 lumaW = float3(0.2126, 0.7152, 0.0722);
float l0 = dot(c0, lumaW);
float3 peakHdr = c0;
float peakLuma = l0;
float3 col = c0;
if (b > 0.01)
{
    float2 uv1 = clamp(rUV + float2( 0.0074,  0.0082) * b, float2(0.001, 0.001), float2(0.999, 0.999));
    float2 uv2 = clamp(rUV + float2(-0.0074,  0.0082) * b, float2(0.001, 0.001), float2(0.999, 0.999));
    float2 uv3 = clamp(rUV + float2( 0.0050, -0.0114) * b, float2(0.001, 0.001), float2(0.999, 0.999));
    float2 uv4 = clamp(rUV + float2(-0.0050, -0.0114) * b, float2(0.001, 0.001), float2(0.999, 0.999));
    float3 c1 = min(max(SceneTextureLookup(ViewportUVToSceneTextureUV(uv1, 14), 14, true).rgb * invPreExp, 0.0), float3(48.0, 48.0, 48.0));
    float3 c2 = min(max(SceneTextureLookup(ViewportUVToSceneTextureUV(uv2, 14), 14, true).rgb * invPreExp, 0.0), float3(48.0, 48.0, 48.0));
    float3 c3 = min(max(SceneTextureLookup(ViewportUVToSceneTextureUV(uv3, 14), 14, true).rgb * invPreExp, 0.0), float3(48.0, 48.0, 48.0));
    float3 c4 = min(max(SceneTextureLookup(ViewportUVToSceneTextureUV(uv4, 14), 14, true).rgb * invPreExp, 0.0), float3(48.0, 48.0, 48.0));

    // HDR highlight-weighted optical bokeh: keeps emissive brake lights/headlamps luminous inside droplets
    float l1 = dot(c1, lumaW); float l2 = dot(c2, lumaW); float l3 = dot(c3, lumaW); float l4 = dot(c4, lumaW);
    float w0 = 0.28 * (1.0 + smoothstep(0.65, 3.5, l0) * min(l0, 16.0) * 0.55);
    float w1 = 0.18 * (1.0 + smoothstep(0.65, 3.5, l1) * min(l1, 16.0) * 0.55);
    float w2 = 0.18 * (1.0 + smoothstep(0.65, 3.5, l2) * min(l2, 16.0) * 0.55);
    float w3 = 0.18 * (1.0 + smoothstep(0.65, 3.5, l3) * min(l3, 16.0) * 0.55);
    float w4 = 0.18 * (1.0 + smoothstep(0.65, 3.5, l4) * min(l4, 16.0) * 0.55);
    float3 bokehCol = (c0 * w0 + c1 * w1 + c2 * w2 + c3 * w3 + c4 * w4) / max(w0 + w1 + w2 + w3 + w4, 1e-4);
    col = lerp(c0, bokehCol, saturate(b * 1.15));

    if (l1 > peakLuma) { peakLuma = l1; peakHdr = c1; }
    if (l2 > peakLuma) { peakLuma = l2; peakHdr = c2; }
    if (l3 > peakLuma) { peakLuma = l3; peakHdr = c3; }
    if (l4 > peakLuma) { peakLuma = l4; peakHdr = c4; }
}

// 4. Pre-tonemap HDR specular bokeh crescents & exposure-calibrated meniscus Fresnel catchlights.
float offLen = sqrt(offLenSq);
float2 nDir = (offLen > 1e-5) ? (dropOff / offLen) : float2(0.0, 0.0);
float softM = smoothstep(0.0, 0.35, m);
float rim = smoothstep(0.0012, 0.0075, offLen) * softM;
float topSpec = pow(saturate(dot(nDir, float2(-0.3222, -0.9467))), 4.5) * rim;
float botCaustic = pow(saturate(dot(nDir, float2(0.2402, 0.9707))), 5.2) * rim;
float baseLuma = dot(safeBase, lumaW);
float hdrSignal = smoothstep(0.55, 3.20, peakLuma);
float3 hdrCrescentTint = peakHdr / max(peakLuma, 0.18);
float3 hdrCrescentEnergy = hdrCrescentTint * (min(peakLuma, 16.0) * hdrSignal * (topSpec * 0.72 + botCaustic * 0.52));
// Strictly proportional to local linear luminance so dark Dusk shadows never turn flat grey.
float3 skyGlint = float3(0.84, 0.91, 1.00) * min(baseLuma * 0.24, 0.32);

col = lerp(safeBase, col, softM);
col *= (1.0 - rim * 0.24);
col += skyGlint * (topSpec * 0.55 + botCaustic * 0.35) + hdrCrescentEnergy;
return isfinite(dot(col, float3(1.0, 1.0, 1.0))) ? clamp(col, float3(0.0, 0.0, 0.0), float3(48.0, 48.0, 48.0)) : safeBase;
""",
        3,
        UV=(spos, ""),
        BaseCol=(base_scene, "Color"),
        RainInt=rain_int,
        Time=wx_time,
        Showroom=showroom,
        WindCam=(wind_cam, ""),
        LensWeight=lens_weight,
        ClearRad=clear_radius,
        DraftSpray=draft_spray,
        VoronoiLut=voronoi_tex,
    )
    out_prop(mat, pp_emissive, "EMISSIVE_COLOR")

    assert assets.save_loaded_asset(mat, False), "Failed saving M_PP_RainLens"
    u.log("Weather assets saved /Game/Rendering/M_PP_RainLens (P1.3-B1 coprime Voronoi LUT + single-tap bokeh)")
    return mat


def write_gt3_endurance_ies(path: Path) -> None:
    """Write a physically accurate IESNA LM-63-2002 asymmetric FIA GT3 endurance LED headlight profile.

    Coordinate convention verified directly against UE 5.9 SpotLightSceneProxy.cpp & IESLightProfilesCommon.ush:
      - theta = 0 deg points straight ahead along SpotLight local +X; theta = 90 deg is perpendicular to +X.
      - phi = 0..360 deg wraps around +X where alpha = (phi/360 - 0.5) * 2*pi = atan2(rz, ry):
          phi = 90 deg  -> -Z (down onto asphalt road)
          phi = 180 deg -> +Y (right side / apex)
          phi = 270 deg -> +Z (up above horizon -> sharp ECE R112 horizontal cutoff!)
          phi = 0/360   -> -Y (left side)
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    # Vertical angles theta (0..90 deg, high density inside 0..48 deg SpotLight cone)
    thetas = [0, 1, 2, 3, 4, 5, 6, 8, 10, 12, 15, 18, 22, 26, 30, 35, 40, 46, 54, 65, 78, 90]
    # Horizontal angles phi (0..360 deg every 10 deg -> smooth crisp horizontal cutoff)
    phis = list(range(0, 361, 10))

    def smoothstep(edge0: float, edge1: float, x: float) -> float:
        t = max(0.0, min(1.0, (x - edge0) / max(edge1 - edge0, 1e-6)))
        return t * t * (3.0 - 2.0 * t)

    def candela(theta_deg: float, phi_deg: float) -> float:
        if theta_deg >= 32.0:
            return 0.0
        th = math.radians(theta_deg)
        alpha = (phi_deg / 360.0 - 0.5) * (2.0 * math.pi)
        rx = math.cos(th)
        ry = math.sin(th) * math.cos(alpha)  # +right, -left
        rz = math.sin(th) * math.sin(alpha)  # +up, -down
        elev = math.degrees(math.atan2(rz, max(rx, 1e-5)))
        azim = math.degrees(math.atan2(ry, max(rx, 1e-5)))

        # Visuals 2.2B Wave 1: Crisp lateral cutoff beyond |azim| > 26 deg paired with 29 deg
        # SpotLight OuterConeAngle prevents unshadowed headlight beams leaking through solid
        # bridge parapets and close trackside walls (e.g. Suzuka Crossover).
        lat_cutoff = 1.0 - smoothstep(19.0, 26.2, abs(azim))
        if lat_cutoff <= 1e-4:
            return 0.0

        # Asymmetric ECE R112 / FIA GT3 endurance cutoff:
        #   Left/center stays cleanly below -1.0 deg to prevent blinding/blowing out leading cars;
        #   Right shoulder rises gently by up to +1.6 deg to illuminate apex kerbs and marshals.
        cutoff_elev = -1.0 + max(0.0, min(1.6, azim * 0.11))
        above_cutoff = smoothstep(cutoff_elev - 0.8, cutoff_elev + 1.4, elev)
        cutoff_atten = 1.0 - 0.94 * above_cutoff  # sharp 94% cutoff above horizon

        # Long-throw central beam hotspot (-5.5..-0.5 deg elev, tightened azimuth)
        hot_az = math.exp(-((azim - 1.0) / 12.5) ** 2)
        hot_el = math.exp(-((elev + 2.6) / 4.2) ** 2)
        hotspot = 1.00 * hot_az * hot_el

        # Controlled lateral spread (clamped cleanly inside +/-26 deg azim)
        wide_az = math.exp(-(azim / 20.0) ** 2)
        wide_el = math.exp(-((elev + 6.5) / 8.0) ** 2)
        wide_beam = 0.46 * wide_az * wide_el

        # Controlled foreground road fill (-24..-6 deg elev, soft 0.22x so near asphalt never burns white!)
        near_az = math.exp(-(azim / 22.0) ** 2)
        near_el = math.exp(-((elev + 14.5) / 9.5) ** 2)
        foreground = 0.22 * near_az * near_el

        # Outer radial cone taper matching tightened SpotLight OuterConeAngle=29 deg
        outer_fade = 1.0 - smoothstep(23.5, 29.5, theta_deg)
        val = (hotspot + wide_beam + foreground) * cutoff_atten * lat_cutoff * outer_fade
        return max(0.0, val * 1000.0)

    lines = [
        "IESNA:LM-63-2002",
        "[TEST] UNREALTOUR_GT3_ENDURANCE_LED",
        "[MANUFAC] UnrealTour Optical Lab",
        "[LUMCAT] FIA-GT3-R112-ASYM",
        "TILT=NONE",
        f"1 1000.0 1.0 {len(thetas)} {len(phis)} 1 2 0.14 0.08 0.08",
        "1.0 1.0 45.0",
        " ".join(f"{t:.1f}" for t in thetas),
        " ".join(f"{p:.1f}" for p in phis),
    ]
    for p in phis:
        vals = [f"{candela(t, p):.1f}" for t in thetas]
        lines.append(" ".join(vals))

    path.write_text("\n".join(lines) + "\n", encoding="ascii")


def create_gt3_headlight_ies_profile():
    """Import procedural asymmetric FIA GT3 endurance LED IES profile as UTextureLightProfile."""
    ies_path = TEMP_DIR / "T_IES_GT3_Endurance.ies"
    write_gt3_endurance_ies(ies_path)

    task = u.AssetImportTask()
    task.filename = str(ies_path.resolve())
    task.destination_path = ASSET_DIR
    task.destination_name = "T_IES_GT3_Endurance"
    task.replace_existing = True
    task.automated = True
    task.save = True
    tools.import_asset_tasks([task])

    asset_path = f"{ASSET_DIR}/T_IES_GT3_Endurance"
    ies_tex = assets.load_asset(asset_path)
    assert ies_tex, f"Failed importing IES light profile {asset_path}"
    assert assets.save_loaded_asset(ies_tex, False), f"Failed saving {asset_path}"
    u.log(f"Weather assets saved {asset_path} (TextureLightProfile)")

    try:
        ies_path.unlink(missing_ok=True)
    except OSError:
        pass
    return ies_tex


def main() -> None:
    ensure_dir(ASSET_DIR)
    if os.environ.get("IES_ONLY") == "1":
        create_gt3_headlight_ies_profile()
        u.log("IES_ONLY BAKE COMPLETE")
        return
    if os.environ.get("RAIN_LENS_ONLY") == "1":
        mpc = assets.load_asset(f"{ASSET_DIR}/MPC_TourWeather")
        voronoi_lut = assets.load_asset(f"{ASSET_DIR}/T_RainLens_VoronoiLUT")
        assert mpc and voronoi_lut, "Missing MPC_TourWeather or T_RainLens_VoronoiLUT"
        create_rain_lens_pp_material(mpc, voronoi_lut)
        u.log("RAIN_LENS_ONLY BAKE COMPLETE")
        return
    mpc = create_mpc_tour_weather()
    if os.environ.get("PERF13_WEATHER_ONLY") == "1":
        noise_lut = create_wet_spray_noise_lut_texture()
        voronoi_lut = create_rain_lens_voronoi_lut_texture()
        create_tire_wet_spray_material(mpc, noise_lut)
        create_rain_lens_pp_material(mpc, voronoi_lut)
        u.log("PERF13_WEATHER_ONLY BAKE COMPLETE")
        return
    if os.environ.get("RAIN_LENS_ONLY") == "1":
        voronoi_lut = create_rain_lens_voronoi_lut_texture()
        create_rain_lens_pp_material(mpc, voronoi_lut)
        u.log("RAIN_LENS_ONLY BAKE COMPLETE")
        return
    create_default_wetness_texture()
    create_gt3_headlight_ies_profile()
    noise_lut = create_wet_spray_noise_lut_texture()
    voronoi_lut = create_rain_lens_voronoi_lut_texture()
    create_rain_volume_material(mpc)
    create_tire_wet_spray_material(mpc, noise_lut)
    create_rain_lens_pp_material(mpc, voronoi_lut)
    u.log("WAVE0+WAVE2+PERF13+VISUALS30_WAVE4 WEATHER ASSETS COMPLETE")


if __name__ == "__main__":
    main()
