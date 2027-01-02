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
    """Route B (Gap 2): Bake 512x512 seamless periodic atomized liquid-droplet & turbulent mist LUT.

    Channels (uncompressed linear BGRA8, TA_Wrap, bilinear, NeverStream=True, +0 MB RT Pool):
      - R: Coarse aerodynamic billow / domain-warp X (4+8+16 octaves)
      - G: Orthogonal aerodynamic billow / domain-warp Y (4+8+16 octaves)
      - B: Fine turbulent liquid spray filaments (12+24+48 octaves)
      - A: High-frequency atomized water-droplet cellular grain (32+64+128 octaves, kills smooth smoke look!)
    """
    size = 512
    ch_r = _periodic_fbm_grid(size, [(4, 0.55), (8, 0.30), (16, 0.15)], seed_base=11, contrast_gain=1.90)
    ch_g = _periodic_fbm_grid(size, [(4, 0.55), (8, 0.30), (16, 0.15)], seed_base=37, contrast_gain=1.90)
    ch_b = _periodic_fbm_grid(size, [(12, 0.48), (24, 0.34), (48, 0.18)], seed_base=73, contrast_gain=2.15)
    ch_a_raw = _periodic_fbm_grid(size, [(32, 0.35), (64, 0.40), (128, 0.25)], seed_base=131, contrast_gain=2.55)
    # Sharpen cellular droplet micro-flecks in A channel so close-up 1:1 spray reads as atomized water droplets
    ch_a = [_clamp01((v * v) * 1.45) for v in ch_a_raw]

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
    """Contender A P0-4: Bake 256x256 strictly periodic asymmetric multi-scale droplet & tail-rivulet LUT.

    Channels (uncompressed linear BGRA8, TA_Wrap, bilinear, NeverStream=True):
      - R: Droplet refraction normal X encoded as nx * 0.5 + 0.5 (0.5 outside drops)
      - G: Droplet refraction normal Y encoded as ny * 0.5 + 0.5 (0.5 outside drops)
      - B: Smooth teardrop + tapered gravity/aero tail mask [0..1]
      - A: Optical meniscus rim & chromatic dispersion weight [0..1]
    """
    size = 256
    grid_n = 16  # Finer 16x16 multi-scale distribution eliminates giant top-center lens blobs
    density_cut = 0.52
    min_rad = 0.10
    max_rad = 0.24
    wobble_amp = 0.065
    stretch_y = 0.72  # Elongated teardrop + wind/gravity rivulet profile
    max_rad_bound_sq = (max_rad * (1.0 + wobble_amp) * 1.45) ** 2

    cells = [[None for _ in range(grid_n)] for _ in range(grid_n)]
    two_pi = 2.0 * math.pi
    for cy in range(grid_n):
        for cx in range(grid_n):
            hx = _hash21(cx, cy, 401)
            hy = _hash21(cx, cy, 809)
            h3 = _hash21(cx, cy, 1217)
            h4 = _hash21(cx, cy, 1607)
            ang_x = (cx / grid_n) * two_pi * 2.0
            ang_y = (cy / grid_n) * two_pi * 2.0
            cluster = 0.5 + 0.5 * math.sin(ang_x + math.sin(ang_y) * 1.3)
            if hx * 0.78 + cluster * 0.22 < density_cut:
                continue
            center_x = 0.16 + (0.84 - 0.16) * hx
            center_y = 0.18 + (0.82 - 0.18) * hy
            # Asymmetric bimodal distribution: mostly crisp micro-beads + occasional medium rivulet heads
            base_rad = min_rad + (max_rad - min_rad) * (h3 * h3 * h3)
            has_tail = 1.0 if (h4 > 0.58 and base_rad > 0.145) else 0.0
            phi = hy * two_pi
            cells[cy][cx] = (center_x, center_y, base_rad, math.sin(phi), math.cos(phi), has_tail)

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
                    c_x, c_y, base_rad, s_phi, c_phi, has_tail = c
                    ddx = fx - (ox + c_x)
                    ddy = fy - (oy + c_y)
                    # Tapered trailing capillary rivulet tail behind moving droplets (ddy < 0)
                    tail_elong = 1.0 + has_tail * _clamp01(-ddy * 2.4) * 0.42
                    taper_x = 1.0 + _clamp01(-ddy * 2.2) * (0.20 + 0.35 * has_tail)
                    dsx = ddx * taper_x
                    dsy = ddy * (stretch_y / tail_elong)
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
                    m = 1.0 - _smoothstep(org_rad * 0.58, org_rad, dist)
                    if m > best_mask:
                        best_mask = m
                        inv_rad = 1.0 / max(org_rad, 1e-3)
                        best_off_x = max(-1.0, min(1.0, dsx * inv_rad)) if dist > 1e-4 else 0.0
                        best_off_y = max(-1.0, min(1.0, dsy * inv_rad)) if dist > 1e-4 else 0.0
                        size_norm = _clamp01(org_rad / max(max_rad, 1e-3))
                        edge = _smoothstep(org_rad * 0.64, org_rad * 0.94, dist) * (
                            1.0 - _smoothstep(org_rad * 0.94, org_rad * 1.08, dist)
                        )
                        best_bokeh = _clamp01(size_norm * (0.55 + 0.45 * edge))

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
    """Contender A P0-2: Hybrid Dual-Geometry MSM_UNLIT Analytical Two-Term Wet Spray Material.

    Replaces MSM_DEFAULT_LIT volumetric shading (which double-lit under boosted Rain SkyLight=2.95
    and caused luminous daytime cotton-smoke clouds even at Dusk) with explicit analytical two-term
    illumination in MSM_UNLIT:
      1. Ground-occluded sky-locked slate mist (strictly capped below overcast sky luminance in Noon & Dusk)
      2. Dual-lobe Henyey-Greenstein crimson taillight / 4 Hz FIA rain-light backscatter + LED headlamp cone
      3. Layer 0 continuous extruded tire water-sheeting ribbons (longitudinal liquid filament morphology)
         + Layer 1/2 brooding ground-hugging rooster-tail & diffuser twin-vortex wake volumes.
    Preserves 2-tap T_TireWetSpray_NoiseLUT, DepthFade, and output_translucent_velocity=False.
    """
    mat = load_or_create_material("M_TireWetSpray")
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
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
    sky_dist = make_node(mat, "SkyAtmosphereDistantLightScatteredLuminance", -1120, -1560)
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
    # Route B-v3: 4 live 3D world-space rear-lamp emitters (Pos.xyz + RubyPower.w, RearDir.xyz + HalfWidthCm.w)
    # Pack RGB + A via AppendVector into true float4 (VectorParameter "" pin outputs float3 in UE 5.9!).
    def _vec4_param(name: str, col, x: int, y: int):
        vp = make_node(mat, "VectorParameter", x, y, parameter_name=name, default_value=col)
        av = make_node(mat, "AppendVector", x + 220, y)
        wire(vp, av, "A", "")
        wire(vp, av, "B", "A")
        return av

    rl_pos0 = _vec4_param("RearLampPos0", u.LinearColor(0.0, 0.0, -50000.0, 0.0), -1120, 580)
    rl_dir0 = _vec4_param("RearLampDir0", u.LinearColor(-1.0, 0.0, 0.0, 58.0), -1120, 680)
    rl_pos1 = _vec4_param("RearLampPos1", u.LinearColor(0.0, 0.0, -50000.0, 0.0), -1120, 780)
    rl_dir1 = _vec4_param("RearLampDir1", u.LinearColor(-1.0, 0.0, 0.0, 58.0), -1120, 880)
    rl_pos2 = _vec4_param("RearLampPos2", u.LinearColor(0.0, 0.0, -50000.0, 0.0), -1120, 980)
    rl_dir2 = _vec4_param("RearLampDir2", u.LinearColor(-1.0, 0.0, 0.0, 58.0), -1120, 1080)
    rl_pos3 = _vec4_param("RearLampPos3", u.LinearColor(0.0, 0.0, -50000.0, 0.0), -1120, 1180)
    rl_dir3 = _vec4_param("RearLampDir3", u.LinearColor(-1.0, 0.0, 0.0, 58.0), -1120, 1280)

    emissive = make_custom(
        mat,
        -520,
        -300,
        "Route B-v3 MSM_UNLIT mist veil + live 3D world-space 4-car analytical inverse-square/HG ruby backscatter",
        """
float show = saturate(Showroom);
if (show <= 1e-4) return float3(0.0, 0.0, 0.0);
float2 p = (UV0 - 0.5) * 2.0;
float layerIdx = floor(max(UV1.x, 0.0) + 1e-4);
float seed = frac(UV1.x);
float age = saturate(UV1.y);
float2 lutUv = UV0 * 0.85 + float2(seed * 1.37 + age * 0.22, seed * 0.79 - age * 0.16);
float4 nSample = Texture2DSampleLevel(NoiseLut, NoiseLutSampler, lutUv, 0.0);
float2 fineUv = UV0 * 2.65 + float2(seed * 2.19 - age * 0.35, seed * 1.13 + age * 0.28);
float4 nFine = Texture2DSampleLevel(NoiseLut, NoiseLutSampler, fineUv, 0.0);
float wisp = ((nSample.r * 0.50 + nSample.b * 0.50) - 0.5) * 2.0;
float dropletSparkle = smoothstep(0.40, 0.90, nFine.a);
float turb = 0.72 + 0.34 * saturate(wisp * 0.5 + 0.5) + dropletSparkle * 0.32;

// 1. Physical scene-referred SkyDist-locked wet dark-slate mist veil
float3 physSky = clamp(SkyDist, float3(0.010, 0.014, 0.020), float3(1.10, 1.18, 1.28));
float physLuma = dot(physSky, float3(0.2126, 0.7152, 0.0722));
float3 coolTint = lerp(float3(physLuma, physLuma, physLuma), physSky, 0.58) * float3(0.84, 0.90, 0.98);
float vertOcc = (layerIdx < 0.5)
    ? lerp(0.28, 0.78, saturate(UV0.y))
    : lerp(0.22, 0.64, saturate(0.46 - p.y * 0.48 + wisp * 0.18));
float layerShade = (layerIdx < 0.5) ? 0.48 : ((layerIdx < 1.5) ? 0.30 : 0.25);
float3 ambientMist = coolTint * (vertOcc * layerShade * turb);

// 2. Physical Henyey-Greenstein (g = 0.76) LED headlamp forward scattering through mist
float3 viewDir = normalize(WPos - CamPos);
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
        float coneMask = smoothstep(0.8090, 0.9659, cosCone);
        float rangeTrans = exp(-distCm * 0.00050) * smoothstep(180.0, 480.0, distCm) * (1.0 - smoothstep(maxRange * 0.72, maxRange, distCm));
        float cosTheta = dot(viewDir, lightDir);
        const float g = 0.76;
        float denom = max(1.0 + g * g - 2.0 * g * cosTheta, 0.10);
        float hgPhase = (1.0 - g * g) / (4.0 * 3.14159265 * pow(denom, 1.5));
        float phaseGain = clamp(hgPhase * 1.45, 0.20, 1.50);
        float3 ledColor = float3(0.90, 0.95, 1.00);
        headScatter = ledColor * (headStrength * coneMask * rangeTrans * phaseGain * turb * (0.18 + 0.16 * saturate(physLuma * 2.0)));
    }
}

// 3. Route B-v3: Live 3D World-Space Analytical Inverse-Square + Henyey-Greenstein Ruby Backscatter
//    Evaluates actual 3D distance & rear-cone direction from up to 4 nearest cars' live taillights & 4 Hz FIA strobe
//    (ZERO 8-bit VertexColor clamping, ZERO spawn-time lag, pulses synchronously across the entire mist wake!)
float4 lampPos[4] = { RLPos0, RLPos1, RLPos2, RLPos3 };
float4 lampDir[4] = { RLDir0, RLDir1, RLDir2, RLDir3 };
float rubyEnergy = 0.0;
[unroll]
for (int k = 0; k < 4; ++k)
{
    float pwr = lampPos[k].w;
    if (pwr > 1e-3)
    {
        float3 d = WPos - lampPos[k].xyz;
        float distSq = dot(d, d);
        if (distSq < 950.0 * 950.0)
        {
            float dist = sqrt(max(distSq, 64.0));
            float3 lDir = d / dist;
            float3 rAxis = normalize(lampDir[k].xyz + float3(-1e-5, 0.0, 0.0));
            float cosRear = dot(lDir, rAxis);
            // Wide rear lamp emission cone (~75 deg half-angle) + tight intense central core
            float rearCone = smoothstep(-0.08, 0.55, cosRear);
            float coreCone = pow(saturate(cosRear), 2.4);
            // Physical regularized inverse-square falloff (vivid 0..4.5 m behind rival, smooth decay to 9 m)
            float invSq = 1.0 / (1.0 + distSq * 0.0000155);
            float coreInvSq = 1.0 / (1.0 + distSq * 0.000048);
            // Mild forward-to-camera scattering boost when trailing behind rival taillights
            float cosV = dot(-viewDir, lDir);
            float phase = 0.72 + 0.48 * saturate(cosV * 0.5 + 0.5);
            rubyEnergy += pwr * rearCone * phase * (0.48 * invSq + 1.35 * coreCone * coreInvSq);
        }
    }
}
float redExposureScale = clamp(0.45 + physLuma * 2.1, 0.46, 1.48);
float3 rubyCol = float3(1.12, 0.038, 0.028);
float3 redBackscatter = rubyCol * (min(rubyEnergy, 3.6) * redExposureScale * (0.85 + 0.40 * dropletSparkle) * 0.58);

return (ambientMist + headScatter + redBackscatter) * show;
""",
        3,
        Col=(vc, ""),
        UV0=uv0,
        UV1=uv1,
        SunSky=(sun_sky, ""),
        SkyDist=(sky_dist, ""),
        Showroom=showroom,
        HeadPos=(head_pos, ""),
        HeadDir=(head_dir, ""),
        WPos=wpos,
        CamPos=cpos,
        NoiseLut=noise_tex,
        RLPos0=(rl_pos0, ""),
        RLDir0=(rl_dir0, ""),
        RLPos1=(rl_pos1, ""),
        RLDir1=(rl_dir1, ""),
        RLPos2=(rl_pos2, ""),
        RLDir2=(rl_dir2, ""),
        RLPos3=(rl_pos3, ""),
        RLDir3=(rl_dir3, ""),
    )
    out_prop(mat, emissive, "EMISSIVE_COLOR")

    shape = make_custom(
        mat,
        -560,
        60,
        "Route B Atomized liquid-sheet ribbons (Layer 0) + droplet-textured grounded spray wake (Layer 1/2)",
        """
float layerIdx = floor(max(UV1.x, 0.0) + 1e-4);
float seed = frac(UV1.x);
float age = saturate(UV1.y);
float2 seedOff = float2(seed * 1.73, seed * 2.41);

if (layerIdx < 0.5)
{
    // Layer 0 (Route B): Continuous vertex-stitched world-space liquid water-sheeting ribbon
    // Uses continuous world-distance UV0.x with NO per-quad uEdge gap so adjacent stitched segments fuse seamlessly!
    float vGround = smoothstep(0.0, 0.12, UV0.y);
    float vCrest = 1.0 - smoothstep(0.32, 0.96, UV0.y);
    float2 sheetUv = float2(UV0.x * 0.72, UV0.y * 1.15 - age * 0.45);
    float4 nSheet = Texture2DSampleLevel(NoiseLut, NoiseLutSampler, sheetUv, 0.0);
    float2 fineUv = float2(UV0.x * 2.15 + 0.37, UV0.y * 2.65 - age * 0.85);
    float4 nFine = Texture2DSampleLevel(NoiseLut, NoiseLutSampler, fineUv, 0.0);
    float sheetStreaks = saturate(0.46 + (nSheet.b * 0.52 + nFine.a * 0.48 - 0.38) * 1.55);
    float ribbonAlpha = saturate(sheetStreaks * vGround * vCrest);
    return min(0.52, saturate(Alpha * ribbonAlpha * 1.25 * saturate(Showroom)));
}

// Layer 1 (RoosterTail) & Layer 2 (DiffuserVortex): Atomized liquid aerosol mist (kills smooth cotton-ball puffs!)
float2 p = (UV0 - 0.5) * 2.0;
float2 ep = float2(p.x * 0.88, p.y * 1.22);
float pLen = length(ep);
float quadSafe = 1.0 - smoothstep(0.68, 0.96, pLen);
if (quadSafe <= 1e-4) return 0.0;

float ang = seed * 6.2831853 + age * lerp(0.35, 0.75, saturate(layerIdx * 0.5));
float sa, ca;
sincos(ang, sa, ca);
float2 rp = float2(ep.x * ca - ep.y * sa, ep.x * sa + ep.y * ca);

float2 warpUv = rp * 0.48 + seedOff + float2(age * 0.24, -age * 0.18);
float4 nWarp = Texture2DSampleLevel(NoiseLut, NoiseLutSampler, warpUv, 0.0);
float2 warpVec = (nWarp.rg * 2.0 - 1.0);

float warpAmp = (layerIdx > 1.5) ? 0.40 : 0.32;
float2 wp = rp + warpVec * (warpAmp * (0.55 + 0.65 * age));
float r = length(wp);
float2 fbmUv = wp * 0.72 + seedOff * 1.17 + float2(age * 0.22, -age * 0.16);
float4 nFbm = Texture2DSampleLevel(NoiseLut, NoiseLutSampler, fbmUv, 0.0);
float2 dropUv = wp * 2.35 + seedOff * 1.91 + float2(-age * 0.42, age * 0.28);
float4 nDrop = Texture2DSampleLevel(NoiseLut, NoiseLutSampler, dropUv, 0.0);
float fbm = (nFbm.r * 0.35 + nFbm.b * 0.45 + nDrop.a * 0.20) * 2.0 - 1.0;

float body = 1.0 - smoothstep(0.06, 0.84, r + fbm * (0.34 + 0.22 * age));
float dropletGrain = lerp(0.58, 1.38, saturate(nDrop.a * 0.75 + nFbm.b * 0.35));
float softMist = pow(saturate(body), 1.32) * saturate(0.54 + 0.46 * fbm) * dropletGrain * quadSafe;
return min(0.46, saturate(Alpha * softMist * saturate(Showroom)));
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
    u.log("Weather assets saved /Game/Rendering/M_TireWetSpray (Contender A Hybrid Ribbon + MSM_UNLIT Analytical)")
    return mat


def create_rain_squall_sheets_material(mpc):
    """Route B: 1-DC Driveclub-Style 3-Shell Velocity-Aligned Conical Parallax Rain Continuum.

    Replaces legacy vertical scrolling wallpaper cylinders with 3 concentric open-ended conical shells
    (5 m / 14 m / 36 m) whose 3D actor axis dynamically tilts to exact RelRainVel = Wind + Gravity - 0.62*CamVel.
    Uses Premultiplied Alpha (BLEND_ALPHA_COMPOSITE, zero SceneColor RT copy -> +0.00 MB RT Pool) so
    hairline rain sheets silhouette subtly dark-slate against bright overcast sky while staying delicate
    translucent silver-grey over dark Ardennes pines, lighting up cleanly inside LED headlight cones.
    """
    mat = load_or_create_material("M_TourRainSquallSheets")
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_ALPHA_COMPOSITE)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("allow_front_layer_translucency", False)
    mat.set_editor_property("screen_space_reflections", False)
    mat.set_editor_property("output_translucent_velocity", False)

    rain_int = mpc_param(mat, mpc, "RainIntensity", -1180, -480)
    wx_time = mpc_param(mat, mpc, "WeatherTime", -1180, -360)
    showroom = mpc_param(mat, mpc, "ShowroomMask", -1180, -240)
    fov_scale = mpc_param(mat, mpc, "CameraFovScale", -1180, -120)
    wind_cam = mpc_param(mat, mpc, "WindAndCamVel", -1180, 0)
    head_pos = mpc_param(mat, mpc, "FocusHeadlightPos", -1180, 120)
    head_dir = mpc_param(mat, mpc, "FocusHeadlightDir", -1180, 240)
    sky_dist = make_node(mat, "SkyAtmosphereDistantLightScatteredLuminance", -1180, 360)
    noise_lut_asset = assets.load_asset(f"{ASSET_DIR}/T_TireWetSpray_NoiseLUT")
    noise_tex = make_node(
        mat,
        "TextureObjectParameter",
        -1180,
        480,
        texture=noise_lut_asset,
        parameter_name="SquallNoiseLUT",
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
    )
    uv0 = make_node(mat, "TextureCoordinate", -1180, 620, coordinate_index=0)
    uv1 = make_node(mat, "TextureCoordinate", -1180, 740, coordinate_index=1)
    vc = make_node(mat, "VertexColor", -1180, 860)
    wpos = make_node(mat, "WorldPosition", -1180, 980)
    cpos = make_node(mat, "CameraPositionWS", -1180, 1100)
    vnorm = make_node(mat, "VertexNormalWS", -1180, 1220)
    cone_axis_p = make_node(
        mat, "VectorParameter", -1240, 1340,
        parameter_name="RainConeAxisWS", default_value=u.LinearColor(0.0, 0.0, 1.0, 11.0),
    )
    cone_axis = make_node(mat, "AppendVector", -980, 1340)
    wire(cone_axis_p, cone_axis, "A", "")
    wire(cone_axis_p, cone_axis, "B", "A")
    depth_dist = make_node(mat, "ScalarParameter", -1180, 1460, parameter_name="DepthFadeDistance", default_value=160.0)

    # Shared procedural analytical anti-aliased hairline rain-sheet mask evaluator -> float2(attenAlpha, reflWeight)
    sheet_eval = make_custom(
        mat,
        -640,
        140,
        "Route B Analytical Anti-Aliased 3-Shell Conical Parallax Hairline Rain-Sheet Mask",
        """
float active = saturate(RainInt) * saturate(Showroom);
if (active <= 0.04) return float2(0.0, 0.0);

float shellIdx = floor(UV1.x + 0.5);
float relSpdMps = clamp(max(ConeAxis.w, 10.5), 9.0, 32.0);
float rainRamp = smoothstep(0.04, 0.95, active);

// Smoothly fade near cone open ends (UV0.y) AND right around the axial vanishing point
float3 viewDir = normalize(WPos - CamPos + float3(1e-4, 0.0, 0.0));
float axisAlign = abs(dot(viewDir, normalize(ConeAxis.xyz + float3(0.0, 0.0, 1e-4))));
float poleFade = 1.0 - smoothstep(0.955, 0.992, axisAlign);
float endFade = smoothstep(0.02, 0.16, UV0.y) * (1.0 - smoothstep(0.84, 0.98, UV0.y));
if (poleFade * endFade <= 1e-4) return float2(0.0, 0.0);

// Physical scrolling purely along cone axis V (exact match to tilted 3D RelRainVel, zero UV shear!)
float shellHeightM = lerp(13.0, 48.0, saturate(shellIdx * 0.5));
float scrollV = Time * (relSpdMps / shellHeightM);

// Pure analytical 2-layer cell-hashed razor-thin (~1.3 px) raindrop filaments with ddx/ddy anti-aliasing
// Eliminates blurry Perlin cloud-LUT stripes while keeping 100% continuous non-stroboscopic motion!
float colsA = (shellIdx < 0.5) ? 240.0 : ((shellIdx < 1.5) ? 380.0 : 560.0);
float rowsA = (shellIdx < 0.5) ? 7.0   : ((shellIdx < 1.5) ? 10.0  : 14.0);
float colsB = (shellIdx < 0.5) ? 360.0 : ((shellIdx < 1.5) ? 540.0 : 760.0);
float rowsB = (shellIdx < 0.5) ? 11.0  : ((shellIdx < 1.5) ? 15.0  : 20.0);

float uA = UV0.x * colsA;
float vA = UV0.y * rowsA + scrollV * rowsA * 0.24;
float ixA = fmod(floor(uA) + colsA, colsA);
float iyA = floor(vA);
float fxA = frac(uA);
float fyA = frac(vA);
float hA0 = frac(sin(dot(float2(ixA, iyA), float2(127.1, 311.7)) + shellIdx * 19.3) * 43758.5453);
float hA1 = frac(sin(dot(float2(ixA, iyA), float2(269.5, 183.3)) + shellIdx * 37.1) * 43758.5453);
float hA2 = frac(sin(dot(float2(ixA, iyA), float2(419.2, 371.9)) + shellIdx * 53.7) * 43758.5453);
float presA = step(0.64, hA0);
float cxA = lerp(0.18, 0.82, hA1);
float wA = max(0.032, max(abs(ddx(uA)), abs(ddy(uA))) * 0.90);
float xProfA = exp(-pow((fxA - cxA) / wA, 2.0));
float lenA = lerp(0.30, 0.72, hA2);
float stA = lerp(0.04, 0.96 - lenA, frac(hA0 * 17.3));
float tA = saturate((fyA - stA) / max(lenA, 0.08));
float yProfA = step(stA, fyA) * step(fyA, stA + lenA) * smoothstep(0.0, 0.22, tA) * (1.0 - smoothstep(0.76, 1.0, tA)) * lerp(0.50, 1.15, tA);
float streakA = presA * xProfA * yProfA;

float uB = UV0.x * colsB + 0.37;
float vB = UV0.y * rowsB + scrollV * rowsB * 0.29 + 0.41;
float ixB = fmod(floor(uB) + colsB, colsB);
float iyB = floor(vB);
float fxB = frac(uB);
float fyB = frac(vB);
float hB0 = frac(sin(dot(float2(ixB, iyB), float2(163.7, 293.3)) + shellIdx * 29.7 + 7.1) * 43758.5453);
float hB1 = frac(sin(dot(float2(ixB, iyB), float2(313.1, 149.9)) + shellIdx * 43.3 + 3.7) * 43758.5453);
float hB2 = frac(sin(dot(float2(ixB, iyB), float2(461.9, 257.1)) + shellIdx * 61.9 + 5.3) * 43758.5453);
float presB = step(0.68, hB0);
float cxB = lerp(0.18, 0.82, hB1);
float wB = max(0.038, max(abs(ddx(uB)), abs(ddy(uB))) * 0.95);
float xProfB = exp(-pow((fxB - cxB) / wB, 2.0));
float lenB = lerp(0.24, 0.62, hB2);
float stB = lerp(0.04, 0.96 - lenB, frac(hB0 * 13.9));
float tB = saturate((fyB - stB) / max(lenB, 0.08));
float yProfB = step(stB, fyB) * step(fyB, stB + lenB) * smoothstep(0.0, 0.24, tB) * (1.0 - smoothstep(0.76, 1.0, tB)) * lerp(0.50, 1.10, tB);
float streakB = presB * xProfB * yProfB;

float fineRain = saturate(streakA * 0.82 + streakB * 0.62);

// Low-frequency storm squall gust envelope + subtle far-shell (36 m) atmospheric rain-shaft veil
float2 uvGust = float2(UV0.x * 3.0 + Time * 0.018 + shellIdx * 0.41, UV0.y * 0.75 + scrollV * 0.08);
float4 nGust = Texture2DSampleLevel(NoiseLut, NoiseLutSampler, uvGust, 0.0);
float shaftVeil = (shellIdx > 1.5) ? (smoothstep(0.36, 0.88, nGust.r) * 0.12) : 0.0;
float gustPatch = lerp(0.62, 1.24, smoothstep(0.22, 0.82, nGust.r));

float fovAtten = lerp(0.65, 1.0, saturate(FovScale));
float baseEnv = rainRamp * poleFade * endFade * fovAtten * max(VC_A, 0.0) * gustPatch;
float attenAlpha = saturate((fineRain * 0.24 + shaftVeil * 0.22) * baseEnv);
float reflWeight = saturate((fineRain * 0.26 + shaftVeil * 0.12) * baseEnv);
return float2(attenAlpha, reflWeight);
""",
        2,
        RainInt=rain_int,
        Showroom=showroom,
        FovScale=fov_scale,
        Time=wx_time,
        UV0=uv0,
        UV1=uv1,
        VC_A=(vc, "A"),
        WPos=wpos,
        CamPos=cpos,
        ConeAxis=(cone_axis, ""),
        NoiseLut=noise_tex,
    )

    depth_fade = make_node(mat, "DepthFade", -380, 260, fade_distance_default=160.0)
    mask_a = make_node(mat, "ComponentMask", -480, 140, r=True, g=False, b=False, a=False)
    wire(sheet_eval, mask_a, "")
    wire(mask_a, depth_fade, "Opacity")
    wire(depth_dist, depth_fade, "FadeDistance")
    out_prop(mat, depth_fade, "OPACITY")

    # Premultiplied AlphaComposite emissive: Out = Emissive + (1 - Opacity) * Dest
    # Low calibrated sky reflectance (0.24x) silhouettes dark against bright sky & stays delicate silver over dark pines!
    emissive = make_custom(
        mat,
        -240,
        -120,
        "Route B Premultiplied AlphaComposite Dual-Contrast Rain Radiance + Headlight Mie Shaft",
        """
float attenA = saturate(SheetMask.x * saturate(DF));
float reflW = saturate(SheetMask.y * saturate(DF));
if (attenA <= 1e-4 && reflW <= 1e-4) return float3(0.0, 0.0, 0.0);

float3 physSky = clamp(SkyDist, float3(0.012, 0.016, 0.022), float3(1.05, 1.12, 1.22));
float skyLuma = dot(physSky, float3(0.2126, 0.7152, 0.0722));
float3 coolSilver = lerp(float3(skyLuma, skyLuma, skyLuma), physSky, 0.45) * float3(0.86, 0.92, 1.00);

// Balanced premultiplied sky reflection keeps dark pines silky (no chalk snow) while higher Opacity silhouettes over bright sky!
float3 basePremul = coolSilver * (reflW * 0.34);

// Subtle Mie forward-scattering catchlight strictly on razor-thin hairlines inside LED headlamp beams
float3 headPremul = float3(0.0, 0.0, 0.0);
float hs = saturate(HeadPos.w);
if (hs > 1e-3)
{
    float3 toP = WPos - HeadPos.xyz;
    float d = length(toP);
    float maxR = max(HeadDir.w, 1200.0);
    if (d > 140.0 && d < maxR)
    {
        float cone = smoothstep(0.86, 0.975, dot(toP / max(d, 1.0), normalize(HeadDir.xyz + float3(1e-5, 0.0, 0.0))));
        float atten = exp(-d * 0.00068) * (1.0 - smoothstep(maxR * 0.68, maxR, d));
        headPremul = float3(0.92, 0.96, 1.00) * (hs * cone * atten * reflW * 0.26);
    }
}
return (basePremul + headPremul) * saturate(Showroom);
""",
        3,
        SheetMask=sheet_eval,
        DF=depth_fade,
        SkyDist=(sky_dist, ""),
        Showroom=showroom,
        HeadPos=(head_pos, ""),
        HeadDir=(head_dir, ""),
        WPos=wpos,
    )
    out_prop(mat, emissive, "EMISSIVE_COLOR")

    assert assets.save_loaded_asset(mat, False), "Failed saving M_TourRainSquallSheets"
    u.log("Weather assets saved /Game/Rendering/M_TourRainSquallSheets (Route B 3-Shell Conical AlphaComposite Continuum)")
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
    sun_sky = mpc_param(mat, mpc, "SunAndSkyTint", -1240, 300)
    lens_weight = make_node(mat, "ScalarParameter", -1240, 380, parameter_name="LensWeight", default_value=0.0)
    clear_radius = make_node(mat, "ScalarParameter", -1240, 480, parameter_name="CenterClearRadius", default_value=0.66)
    draft_spray = make_node(mat, "ScalarParameter", -1240, 580, parameter_name="DraftSprayExposure", default_value=0.0)
    onboard_mode = make_node(mat, "ScalarParameter", -1240, 680, parameter_name="OnboardMode", default_value=0.0)
    voronoi_tex = make_node(
        mat,
        "TextureObjectParameter",
        -1240,
        780,
        texture=voronoi_lut,
        parameter_name="RainLensVoronoiLUT",
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
    )

    pp_emissive = make_custom(
        mat,
        -360,
        -80,
        "Contender A P0-4 Pre-tonemap HDR zero-darkening chromatic edge dispersion + Onboard perimeter mask rain lens",
        """
// 1. Immediate single-tap pass-through when dry/Showroom or inside central crystal-clear driving view.
float3 safeBase = isfinite(dot(BaseCol.rgb, float3(1.0, 1.0, 1.0))) ? max(BaseCol.rgb, 0.0) : float3(0.0, 0.0, 0.0);
float eff = saturate((RainInt + DraftSpray * 0.75) * LensWeight * Showroom);
if (eff <= 1e-4) return safeBase;

float2 c = (UV - 0.5) * 2.0;
// Dedicated Onboard windshield-perimeter mask: keeps lower wiper-swept windscreen crystal clear
// while beading droplets along upper header, A-pillar borders & outer corners!
float onboardF = saturate(OnboardMode);
float rChase = length(c * float2(0.92, 1.08));
// Wiper sweep center sits low-center (UV.x=0.5, UV.y=0.92); outside arc gets windshield perimeter droplets
float2 wiperDelta = (UV - float2(0.50, 0.94)) * float2(1.05, 1.25);
float rOnboard = length(wiperDelta);
float edgeChase = smoothstep(clamp(ClearRad, 0.52, 0.88), 1.08, rChase);
float edgeOnboard = smoothstep(0.68, 0.98, rOnboard) * (1.0 - smoothstep(0.72, 0.88, UV.y));
float edgeMask = lerp(edgeChase, max(edgeOnboard, smoothstep(0.84, 1.10, rChase) * 0.65), onboardF);
if (edgeMask <= 1e-4) return safeBase;

float speedNorm = saturate(WindCam.a / 55.0);
float draftBurst = saturate(DraftSpray) * (1.0 - onboardF);
float2 radialDir = normalize(c + float2(1e-4, 1e-4));
// Route B-v3: Dynamic wake-burst radial wind-shear elongation in exterior Hood/Bumper/Chase bezels!
float2 uvWarp = UV + float2(sin(UV.y * 6.5) * 0.005, cos(UV.x * 5.7) * 0.004) - radialDir * (draftBurst * 0.018);

float2 totalOff = float2(0.0, 0.0);
float totalMask = 0.0;
float totalBokeh = 0.0;
float radialShear = 1.0 - draftBurst * 0.16;

// Layer 1 (Crisp small-medium foreground water beads + subtle rivulets; compact tiling avoids giant smudges)
{
    float ca = 0.9877, sa = 0.1564;
    float2 q1 = uvWarp * float2(1.18, 0.72 * radialShear);
    float2 p1 = float2(q1.x * ca - q1.y * sa, q1.x * sa + q1.y * ca);
    float colBand = floor(p1.x * 16.0);
    float colSeed = frac(sin(colBand * 127.1 + 3.7) * 43758.5453);
    float slipPhase = Time * (0.09 + 0.13 * colSeed) * (1.0 - 0.50 * speedNorm) + colSeed * 9.0;
    float stickSlip = floor(slipPhase) + smoothstep(0.65, 1.0, frac(slipPhase));
    p1.y -= stickSlip * 0.032;
    float2 rRot = float2(radialDir.x * ca - radialDir.y * sa, radialDir.x * sa + radialDir.y * ca);
    p1 -= rRot * (Time * (0.018 * speedNorm + 0.040 * draftBurst));
    float4 s1 = Texture2DSampleLevel(VoronoiLut, VoronoiLutSampler, p1, 0.0);
    float2 nLoc = (s1.rg * 2.0 - 1.0);
    float2 nScr = float2(nLoc.x * ca + nLoc.y * sa, -nLoc.x * sa + nLoc.y * ca);
    totalOff += nScr * (s1.b * (0.0085 + 0.0035 * draftBurst));
    totalMask = max(totalMask, s1.b);
    totalBokeh = max(totalBokeh, s1.b * lerp(0.55, 0.90, s1.a));
}

// Layer 2 (Fine clustered droplets): coprime scale (1.85, 1.12), +27 deg
{
    float ca = 0.8910, sa = 0.4540;
    float2 flow2 = lerp(float2(0.0, 0.16), radialDir * (0.75 + 0.45 * draftBurst), saturate(speedNorm + draftBurst * 0.5));
    float2 q2 = (uvWarp - flow2 * (Time * (0.075 + 0.060 * draftBurst))) * float2(1.85, 1.12 * radialShear);
    float2 p2 = float2(q2.x * ca - q2.y * sa, q2.x * sa + q2.y * ca) + float2(0.37, 0.61);
    float4 s2 = Texture2DSampleLevel(VoronoiLut, VoronoiLutSampler, p2, 0.0);
    float2 nLoc = (s2.rg * 2.0 - 1.0);
    float2 nScr = float2(nLoc.x * ca + nLoc.y * sa, -nLoc.x * sa + nLoc.y * ca);
    float burstDensity = lerp(0.76, 1.12, draftBurst);
    totalOff += nScr * (s2.b * (0.0065 + 0.0035 * draftBurst));
    totalMask = max(totalMask, saturate(s2.b * burstDensity));
    totalBokeh = max(totalBokeh, s2.b * 0.62 * lerp(0.45, 0.85, s2.a));
}

// Layer 3 (Micro outer-bezel spray beads surging dynamically in rival wakes): coprime scale (2.85, 1.72), -33 deg
if (edgeMask > 0.14)
{
    float ca = 0.8387, sa = -0.5446;
    float2 q3 = (uvWarp - radialDir * (Time * (0.025 + 0.09 * speedNorm + 0.10 * draftBurst))) * float2(2.85, 1.72 * radialShear);
    float2 p3 = float2(q3.x * ca - q3.y * sa, q3.x * sa + q3.y * ca) + float2(0.73, 0.19);
    float4 s3 = Texture2DSampleLevel(VoronoiLut, VoronoiLutSampler, p3, 0.0);
    float2 nLoc = (s3.rg * 2.0 - 1.0);
    float2 nScr = float2(nLoc.x * ca + nLoc.y * sa, -nLoc.x * sa + nLoc.y * ca);
    float outerRing = smoothstep(0.14, 0.78, edgeMask);
    float wakeBoost = lerp(0.65, 1.15, draftBurst);
    totalOff += nScr * (s3.b * outerRing * (0.0045 + 0.003 * draftBurst));
    totalMask = max(totalMask, saturate(s3.b * outerRing * wakeBoost));
    totalBokeh = max(totalBokeh, s3.b * outerRing * (0.40 + 0.30 * draftBurst));
}

float visGain = saturate(pow(eff, 0.65) * edgeMask * lerp(0.72 + 0.42 * draftBurst, 0.96, onboardF));
// Route B: Compact transparent clear-glass lens droplets (zero oversized white-rimmed smudges!)
float2 dropOff = clamp(totalOff * visGain * 1.05, float2(-0.0095, -0.0095), float2(0.0095, 0.0095));
float m = saturate(totalMask * visGain * (0.86 + 0.24 * draftBurst));
float b = saturate(totalBokeh * visGain * (0.78 + 0.25 * draftBurst));

// 2. Empty bezel pixel early-out: still only 1 single BaseSceneCol fetch!
if (m <= 1e-4) return safeBase;

// 3. Pre-tonemap linear HDR refracted center + subtle 3-tap RGB chromatic edge dispersion
float2 rUV = clamp(UV - dropOff, float2(0.001, 0.001), float2(0.999, 0.999));
float2 rUV_R = clamp(UV - dropOff * 1.14, float2(0.001, 0.001), float2(0.999, 0.999));
float2 rUV_B = clamp(UV - dropOff * 0.86, float2(0.001, 0.001), float2(0.999, 0.999));
float offLenSq = dot(dropOff, dropOff);
float invPreExp = View.OneOverPreExposure;

float3 cMid = min(max(SceneTextureLookup(ViewportUVToSceneTextureUV(rUV, 14), 14, true).rgb * invPreExp, 0.0), float3(48.0, 48.0, 48.0));
float3 cDispR = min(max(SceneTextureLookup(ViewportUVToSceneTextureUV(rUV_R, 14), 14, true).rgb * invPreExp, 0.0), float3(48.0, 48.0, 48.0));
float3 cDispB = min(max(SceneTextureLookup(ViewportUVToSceneTextureUV(rUV_B, 14), 14, true).rgb * invPreExp, 0.0), float3(48.0, 48.0, 48.0));
float3 c0 = float3(lerp(cMid.r, cDispR.r, 0.55), cMid.g, lerp(cMid.b, cDispB.b, 0.55));
c0 = isfinite(dot(c0, float3(1.0, 1.0, 1.0))) ? c0 : safeBase;

const float3 lumaW = float3(0.2126, 0.7152, 0.0722);
float l0 = dot(c0, lumaW);
float3 peakHdr = c0;
float peakLuma = l0;
float3 col = c0;
if (b > 0.04)
{
    float2 uv1 = clamp(rUV + float2( 0.0052,  0.0058) * b, float2(0.001, 0.001), float2(0.999, 0.999));
    float2 uv2 = clamp(rUV + float2(-0.0052, -0.0058) * b, float2(0.001, 0.001), float2(0.999, 0.999));
    float3 c1 = min(max(SceneTextureLookup(ViewportUVToSceneTextureUV(uv1, 14), 14, true).rgb * invPreExp, 0.0), float3(48.0, 48.0, 48.0));
    float3 c2 = min(max(SceneTextureLookup(ViewportUVToSceneTextureUV(uv2, 14), 14, true).rgb * invPreExp, 0.0), float3(48.0, 48.0, 48.0));
    float l1 = dot(c1, lumaW); float l2 = dot(c2, lumaW);
    float w0 = 0.44 * (1.0 + smoothstep(0.65, 3.5, l0) * min(l0, 16.0) * 0.45);
    float w1 = 0.28 * (1.0 + smoothstep(0.65, 3.5, l1) * min(l1, 16.0) * 0.45);
    float w2 = 0.28 * (1.0 + smoothstep(0.65, 3.5, l2) * min(l2, 16.0) * 0.45);
    float3 bokehCol = (c0 * w0 + c1 * w1 + c2 * w2) / max(w0 + w1 + w2, 1e-4);
    col = lerp(c0, bokehCol, saturate(b * 0.55));
    if (l1 > peakLuma) { peakLuma = l1; peakHdr = c1; }
    if (l2 > peakLuma) { peakLuma = l2; peakHdr = c2; }
}

// 4. Transparent clear-glass water droplet optics (sharp tiny Fresnel glint, ZERO chalky white oval rings!)
float offLen = sqrt(offLenSq);
float2 nDir = (offLen > 1e-5) ? (dropOff / offLen) : float2(0.0, 0.0);
float softM = smoothstep(0.0, 0.24, m);
float rim = smoothstep(0.0007, 0.0042, offLen) * softM;
float topSpec = pow(saturate(dot(nDir, float2(-0.28, -0.96))), 6.0) * rim;
float botCaustic = pow(saturate(dot(nDir, float2(0.22, 0.975))), 5.0) * rim;
float hdrSignal = smoothstep(0.50, 2.80, peakLuma);
float3 hdrCrescentTint = peakHdr / max(peakLuma, 0.18);
float3 hdrCrescentEnergy = hdrCrescentTint * (min(peakLuma, 16.0) * hdrSignal * (topSpec * 1.15 + botCaustic * 0.85));
// Restrained clear-glass sky glint (never paints bright white rings over dark pines!)
float3 skyRefl = clamp(SunSky.rgb, float3(0.06, 0.08, 0.11), float3(0.52, 0.56, 0.62)) * lerp(0.14, 0.22, draftBurst);

col = lerp(safeBase, col, softM * 0.86);
// Subtle clear-glass total-internal-reflection edge contrast (dark hairline meniscus + bright lower caustic)
col *= (1.0 + botCaustic * 0.10 - rim * 0.06);
col += skyRefl * (topSpec * 0.42 + botCaustic * 0.22) + hdrCrescentEnergy * 0.85;
return isfinite(dot(col, float3(1.0, 1.0, 1.0))) ? clamp(col, float3(0.0, 0.0, 0.0), float3(48.0, 48.0, 48.0)) : safeBase;
""",
        3,
        UV=(spos, ""),
        BaseCol=(base_scene, "Color"),
        RainInt=rain_int,
        Time=wx_time,
        Showroom=showroom,
        WindCam=(wind_cam, ""),
        SunSky=(sun_sky, ""),
        LensWeight=lens_weight,
        ClearRad=clear_radius,
        DraftSpray=draft_spray,
        OnboardMode=onboard_mode,
        VoronoiLut=voronoi_tex,
    )
    out_prop(mat, pp_emissive, "EMISSIVE_COLOR")

    assert assets.save_loaded_asset(mat, False), "Failed saving M_PP_RainLens"
    u.log("Weather assets saved /Game/Rendering/M_PP_RainLens (Route B-v3 wake-burst radial shear + HDR Voronoi LUT)")
    return mat


def create_headlight_volumetric_cone_material(mpc):
    """Route B-v3: 1-DC 3D Fresnel-faded twin LED volumetric Tyndall headlight cone with exact LeadClipDistCm plane."""
    mat = load_or_create_material("M_HeadlightVolumetricCone")
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_ADDITIVE)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("allow_front_layer_translucency", False)
    mat.set_editor_property("screen_space_reflections", False)
    mat.set_editor_property("output_translucent_velocity", False)

    uv0 = make_node(mat, "TextureCoordinate", -1100, -320, coordinate_index=0)
    uv1 = make_node(mat, "TextureCoordinate", -1100, -200, coordinate_index=1)
    vnorm = make_node(mat, "VertexNormalWS", -1100, -80)
    cvec = make_node(mat, "CameraVectorWS", -1100, 40)
    rain_int = mpc_param(mat, mpc, "RainIntensity", -1100, 160)
    showroom = mpc_param(mat, mpc, "ShowroomMask", -1100, 280)
    wx_time = mpc_param(mat, mpc, "WeatherTime", -1100, 400)
    sky_dist = make_node(mat, "SkyAtmosphereDistantLightScatteredLuminance", -1100, 520)
    cone_int = make_node(mat, "ScalarParameter", -1100, 640, parameter_name="ConeIntensity", default_value=0.0)
    lead_clip = make_node(mat, "ScalarParameter", -1100, 760, parameter_name="LeadClipDistCm", default_value=2600.0)
    wpos = make_node(mat, "WorldPosition", -1100, 880)
    cpos = make_node(mat, "CameraPositionWS", -1100, 1000)
    df_one = make_node(mat, "Constant", -840, 880, r=1.0)
    df_dist = make_node(mat, "ScalarParameter", -840, 960, parameter_name="DepthFadeDistance", default_value=140.0)
    df = make_node(mat, "DepthFade", -640, 880, fade_distance_default=140.0)
    wire(df_one, df, "Opacity")
    wire(df_dist, df, "FadeDistance")

    em = make_custom(
        mat,
        -280,
        -60,
        "Route B-v3 3D Fresnel-faded twin LED volumetric Tyndall headlight cone with exact LeadClipDistCm plane",
        """
float active = saturate(ConeInt) * saturate(Showroom) * smoothstep(0.05, 0.35, saturate(RainInt));
if (active <= 1e-4) return float3(0.0, 0.0, 0.0);

float axialFrac = saturate(UV0.x);
float axialCm = max(UV1.x, 0.0);

// Exact smooth clip plane right behind the leading car's wake -> ZERO rear-bumper blowout!
float leadClipMask = 1.0 - smoothstep(max(LeadClip - 360.0, 140.0), max(LeadClip, 220.0), axialCm);
if (leadClipMask <= 1e-4) return float3(0.0, 0.0, 0.0);

// Camera-proximity fade prevents bright white frustum wedges in Bumper/Hood upper corners!
float camDistFade = smoothstep(220.0, 560.0, length(WPos - CamPos));
if (camDistFade <= 1e-4) return float3(0.0, 0.0, 0.0);

// Soft Fresnel silhouette edge fade so frustum geometry NEVER shows hard polygon borders from any camera angle
float ndv = abs(dot(normalize(N), normalize(V)));
float edgeFresnel = pow(saturate(ndv), 1.85);

// Natural axial attenuation: crisp bright beam emergence near LED lens tapering smoothly into storm mist
float nearStart = smoothstep(0.01, 0.09, axialFrac);
float farDecay = pow(1.0 - axialFrac, 1.75);
// Subtle drifting rain-mist modulation inside the Tyndall shaft
float mistMod = 0.86 + 0.14 * sin(UV0.x * 16.0 - Time * 4.5 + UV0.y * 6.28318);

// Adapt radiance cleanly to ambient twilight vs overcast noon (vivid Tyndall shafts at Dusk, near-invisible at Noon)
float skyLuma = dot(max(SkyDist, float3(0.005, 0.007, 0.010)), float3(0.2126, 0.7152, 0.0722));
float twilightBoost = lerp(1.30, 0.08, smoothstep(0.05, 0.28, skyLuma));
float3 ledCol = float3(0.86, 0.94, 1.00);
float energy = active * edgeFresnel * nearStart * farDecay * leadClipMask * camDistFade * mistMod * saturate(DF) * twilightBoost * lerp(0.10, 0.24, saturate(RainInt));
return ledCol * energy;
""",
        3,
        UV0=uv0,
        UV1=uv1,
        N=vnorm,
        V=cvec,
        RainInt=rain_int,
        Showroom=showroom,
        Time=wx_time,
        SkyDist=(sky_dist, ""),
        ConeInt=cone_int,
        LeadClip=lead_clip,
        WPos=wpos,
        CamPos=cpos,
        DF=df,
    )
    out_prop(mat, em, "EMISSIVE_COLOR")
    assert assets.save_loaded_asset(mat, False), "Failed saving M_HeadlightVolumetricCone"
    u.log("Weather assets saved /Game/Rendering/M_HeadlightVolumetricCone")
    return mat


def create_rain_light_wet_halo_material(mpc):
    """Route B-v3: 1-DC camera-facing WPO additive wet-air radial ruby halo for FIA rain lamp & taillights."""
    mat = load_or_create_material("M_RainLightWetHalo")
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_ADDITIVE)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("allow_front_layer_translucency", False)
    mat.set_editor_property("screen_space_reflections", False)
    mat.set_editor_property("output_translucent_velocity", False)

    uv0 = make_node(mat, "TextureCoordinate", -1100, -320, coordinate_index=0)
    uv1 = make_node(mat, "TextureCoordinate", -1100, -200, coordinate_index=1)
    wpos = make_node(mat, "WorldPosition", -1100, -80)
    cpos = make_node(mat, "CameraPositionWS", -1100, 40)
    vnorm = make_node(mat, "VertexNormalWS", -1100, 160)
    rain_int = mpc_param(mat, mpc, "RainIntensity", -1100, 280)
    showroom = mpc_param(mat, mpc, "ShowroomMask", -1100, 400)
    brake_d = make_node(mat, "ScalarParameter", -1100, 520, parameter_name="BrakeDrive", default_value=0.0)
    strobe_d = make_node(mat, "ScalarParameter", -1100, 640, parameter_name="StrobeDrive", default_value=0.0)
    df_one = make_node(mat, "Constant", -840, 760, r=1.0)
    df_dist = make_node(mat, "ScalarParameter", -840, 840, parameter_name="DepthFadeDistance", default_value=24.0)
    df = make_node(mat, "DepthFade", -640, 760, fade_distance_default=24.0)
    wire(df_one, df, "Opacity")
    wire(df_dist, df, "FadeDistance")

    # Expand zero-area vertex centers into camera-facing radial halo billboards in WPO
    wpo = make_custom(
        mat,
        -320,
        360,
        "Route B-v3 Camera-facing radial wet-air halo billboard WPO",
        """
float halfSz = clamp(UV1.x, 10.0, 26.0);
float3 toCam = normalize(CamPos - WPos + float3(1e-4, 0.0, 0.0));
float3 upRef = float3(0.0, 0.0, 1.0);
float3 rightAxis = normalize(cross(upRef, toCam) + float3(1e-4, 0.0, 0.0));
float3 upAxis = normalize(cross(toCam, rightAxis));
float2 s = (UV0 - 0.5) * 2.0;
return rightAxis * (s.x * halfSz) + upAxis * (s.y * halfSz) + toCam * 3.5;
""",
        3,
        UV0=uv0,
        UV1=uv1,
        WPos=wpos,
        CamPos=cpos,
    )
    out_prop(mat, wpo, "WORLD_POSITION_OFFSET")

    em = make_custom(
        mat,
        -320,
        -100,
        "Route B-v3 Saturated ruby wet-air radial halo synced to FIA 4 Hz strobe & braking",
        """
float active = saturate(Showroom) * smoothstep(0.08, 0.40, saturate(RainInt));
if (active <= 1e-4) return float3(0.0, 0.0, 0.0);
float3 deltaCam = CamPos - WPos;
float camDist = length(deltaCam);
float3 toCam = deltaCam / max(camDist, 1.0);
// Strictly visible from rear hemisphere (zero bleed through car front!) + close-up hero fade
float rearVis = smoothstep(0.08, 0.58, dot(normalize(RearDir), toCam));
float closeFade = smoothstep(220.0, 440.0, camDist);
if (rearVis * closeFade <= 1e-4) return float3(0.0, 0.0, 0.0);

float2 p = (UV0 - 0.5) * 2.0;
float r2 = dot(p, p);
if (r2 >= 1.0) return float3(0.0, 0.0, 0.0);
float core = exp(-r2 * 14.5);
float aura = exp(-r2 * 4.8) * (1.0 - smoothstep(0.48, 1.0, sqrt(r2)));
float isFia = step(0.5, UV1.y);
float lampDrive = (isFia > 0.5)
    ? (0.24 + saturate(StrobeD) * 1.15 + saturate(BrakeD) * 0.28)
    : (0.16 + saturate(BrakeD) * 0.65);
float3 rubyCol = float3(1.15, 0.0, 0.028);
return rubyCol * (active * rearVis * closeFade * lampDrive * (core * 0.24 + aura * 0.08) * saturate(DF));
""",
        3,
        UV0=uv0,
        UV1=uv1,
        WPos=wpos,
        CamPos=cpos,
        RearDir=vnorm,
        RainInt=rain_int,
        Showroom=showroom,
        BrakeD=brake_d,
        StrobeD=strobe_d,
        DF=df,
    )
    out_prop(mat, em, "EMISSIVE_COLOR")
    assert assets.save_loaded_asset(mat, False), "Failed saving M_RainLightWetHalo"
    u.log("Weather assets saved /Game/Rendering/M_RainLightWetHalo")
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
        create_rain_squall_sheets_material(mpc)
        create_rain_lens_pp_material(mpc, voronoi_lut)
        create_headlight_volumetric_cone_material(mpc)
        create_rain_light_wet_halo_material(mpc)
        u.log("PERF13_WEATHER_ONLY BAKE COMPLETE")
        return
    create_default_wetness_texture()
    create_gt3_headlight_ies_profile()
    noise_lut = create_wet_spray_noise_lut_texture()
    voronoi_lut = create_rain_lens_voronoi_lut_texture()
    create_rain_volume_material(mpc)
    create_tire_wet_spray_material(mpc, noise_lut)
    create_rain_squall_sheets_material(mpc)
    create_rain_lens_pp_material(mpc, voronoi_lut)
    create_headlight_volumetric_cone_material(mpc)
    create_rain_light_wet_halo_material(mpc)
    u.log("WAVE0+WAVE2+PERF13+VISUALS30_WAVE4 WEATHER ASSETS COMPLETE")


if __name__ == "__main__":
    main()
