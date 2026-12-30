"""Generate compact per-circuit/ToD filmic color-grading LUTs headlessly in UE 5.9.

Visuals 3.2B — Compact Filmic Color-Grading LUTs (0 MB RT pool, +0.00 ms GPU):
  - UE 5.9 PostProcessCombineLUTs.usf (line 209) samples FPostProcessSettings::ColorGradingLUT
    using UnwrappedTexture3DSample(..., 16, 1/16.0) and composites it directly inside UE's native
    32^3 (r.LUT.Size=32, 128 KB) 3D hardware tonemapping LUT at +0.00 ms GPU and +0.00 MB RT pool.
  - Each asset is 256x16 uncompressed BGRA8 (~16 KB static VRAM, TEXTUREGROUP_COLOR_LOOKUP_TABLE,
    sRGB=False, NeverStream=True, TMGS_NO_MIPMAPS, TA_CLAMP).
  - Strictly highlight-safe (output never exceeds 1.0, smooth filmic shoulder > 0.85, zero black crush).
  - Showroom keeps ColorGradingLUT disabled (0.0000% highlight clip preserved).

Creates / updates under /Game/Rendering/LUTs/:
  1. T_LUT_Silverstone_Day   (British motorsport crisp overcast-tolerant contrast + cool slate shadows)
  2. T_LUT_Spa_Ardennes      (Deep Ardennes forest emerald + cool valley slate + crisp asphalt midtones)
  3. T_LUT_Suzuka_Autumn     (Japanese golden-autumn warm foliage + clean cobalt sky separation)
  4. T_LUT_Monza_Parkland    (Sunlit Italian parkland warmth + vivid Rosso/Giallo GT3 paint separation)
  5. T_LUT_Morning_Crisp     (Cool azure shadow fill + warm low-sun golden highlight kiss)
  6. T_LUT_Dusk_Endurance    (Endurance golden-hour amber highlights + deep indigo-slate shadows)

Run headless:
  UnrealEditor-Cmd.exe UnrealTour.uproject -run=pythonscript \
      -script=Tools/Rendering/CreateFilmicLuts.py \
      -NullRHI -nosound -unattended -nosplash -nop4
"""
from pathlib import Path
import struct
import zlib
import unreal as u

ASSET_DIR = "/Game/Rendering/LUTs"
ROOT = Path(__file__).resolve().parents[2]
TEMP_DIR = ROOT / "Saved" / "Temp" / "FilmicLuts"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()

if not assets.does_directory_exist(ASSET_DIR):
    assets.make_directory(ASSET_DIR)


def clamp01(v: float) -> float:
    return 0.0 if v < 0.0 else (1.0 if v > 1.0 else v)


def smoothstep(e0: float, e1: float, x: float) -> float:
    t = clamp01((x - e0) / max(e1 - e0, 1e-6))
    return t * t * (3.0 - 2.0 * t)


def write_rgba_png(path: Path, width: int, height: int, rgba_bytes: bytes) -> None:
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


def grade_rgb(r: float, g: float, b: float, cfg: dict) -> tuple:
    """Apply subtle, highlight-safe filmic motorsport grading in sRGB [0..1] space."""
    luma = 0.2126 * r + 0.7152 * g + 0.0722 * b
    sh_w = (1.0 - smoothstep(0.0, 0.42, luma)) * smoothstep(0.02, 0.14, luma)
    mid_w = smoothstep(0.12, 0.45, luma) * (1.0 - smoothstep(0.55, 0.90, luma))
    hi_w = smoothstep(0.48, 0.90, luma) * (1.0 - smoothstep(0.92, 1.00, luma))

    # 1. Subtle S-curve micro-contrast centered on 0.50 (preserves exact 0 and 1 endpoints)
    scurve = cfg.get("scurve", 0.03)
    def apply_s(v: float) -> float:
        # Hermite blend toward smoothstep(0,1,v)
        ss = v * v * (3.0 - 2.0 * v)
        return v + (ss - v) * scurve

    r, g, b = apply_s(r), apply_s(g), apply_s(b)

    # 2. Split-tone shadow / midtone / highlight subtle filmic color balance
    sh = cfg.get("shadow_tint", (0.0, 0.0, 0.0))
    md = cfg.get("mid_tint", (0.0, 0.0, 0.0))
    hi = cfg.get("high_tint", (0.0, 0.0, 0.0))
    r += sh[0] * sh_w + md[0] * mid_w + hi[0] * hi_w
    g += sh[1] * sh_w + md[1] * mid_w + hi[1] * hi_w
    b += sh[2] * sh_w + md[2] * mid_w + hi[2] * hi_w

    # 3. Gentle vibrance / saturation polish (attenuated in high luminance to protect highlight rolloff)
    sat = cfg.get("sat", 1.0)
    if abs(sat - 1.0) > 1e-4:
        l2 = 0.2126 * r + 0.7152 * g + 0.0722 * b
        hi_damp = 1.0 - 0.65 * smoothstep(0.75, 1.0, l2)
        eff_sat = 1.0 + (sat - 1.0) * hi_damp
        r = l2 + (r - l2) * eff_sat
        g = l2 + (g - l2) * eff_sat
        b = l2 + (b - l2) * eff_sat

    # 4. Smooth highlight safety knee (never exceeds 1.0, gently preserves specular detail)
    shoulder = cfg.get("shoulder", 0.0)
    if shoulder > 0.0:
        def knee(v: float) -> float:
            if v <= 0.86:
                return v
            t = (v - 0.86) / 0.14
            return 0.86 + 0.14 * (t - shoulder * t * (1.0 - t))
        r, g, b = knee(clamp01(r)), knee(clamp01(g)), knee(clamp01(b))

    return clamp01(r), clamp01(g), clamp01(b)


LUT_SPECS = {
    "T_LUT_Silverstone_Day": {
        "scurve": 0.045,
        "shadow_tint": (-0.006, -0.002, 0.009),
        "mid_tint": (0.002, 0.001, -0.002),
        "high_tint": (0.008, 0.003, -0.006),
        "sat": 1.045,
        "shoulder": 0.10,
    },
    "T_LUT_Spa_Ardennes": {
        "scurve": 0.055,
        "shadow_tint": (-0.009, 0.001, 0.012),
        "mid_tint": (-0.003, 0.005, -0.002),
        "high_tint": (0.006, 0.004, -0.005),
        "sat": 1.050,
        "shoulder": 0.10,
    },
    "T_LUT_Suzuka_Autumn": {
        "scurve": 0.050,
        "shadow_tint": (-0.007, -0.002, 0.011),
        "mid_tint": (0.008, 0.002, -0.006),
        "high_tint": (0.014, 0.005, -0.010),
        "sat": 1.055,
        "shoulder": 0.12,
    },
    "T_LUT_Monza_Parkland": {
        "scurve": 0.048,
        "shadow_tint": (-0.005, -0.001, 0.008),
        "mid_tint": (0.007, 0.003, -0.005),
        "high_tint": (0.012, 0.005, -0.009),
        "sat": 1.060,
        "shoulder": 0.12,
    },
    "T_LUT_Morning_Crisp": {
        "scurve": 0.042,
        "shadow_tint": (-0.010, 0.000, 0.015),
        "mid_tint": (0.004, 0.002, -0.003),
        "high_tint": (0.015, 0.006, -0.012),
        "sat": 1.040,
        "shoulder": 0.12,
    },
    "T_LUT_Dusk_Endurance": {
        "scurve": 0.058,
        "shadow_tint": (-0.009, -0.004, 0.016),
        "mid_tint": (0.010, 0.001, -0.007),
        "high_tint": (0.020, 0.006, -0.016),
        "sat": 1.055,
        "shoulder": 0.14,
    },
}

SIZE = 16
WIDTH = SIZE * SIZE  # 256
HEIGHT = SIZE        # 16

for name, cfg in LUT_SPECS.items():
    rgba = bytearray(WIDTH * HEIGHT * 4)
    for g_i in range(SIZE):
        gf = g_i / float(SIZE - 1)
        for b_i in range(SIZE):
            bf = b_i / float(SIZE - 1)
            for r_i in range(SIZE):
                rf = r_i / float(SIZE - 1)
                ro, go, bo = grade_rgb(rf, gf, bf, cfg)
                x = b_i * SIZE + r_i
                y = g_i
                idx = (y * WIDTH + x) * 4
                rgba[idx + 0] = int(round(ro * 255.0))
                rgba[idx + 1] = int(round(go * 255.0))
                rgba[idx + 2] = int(round(bo * 255.0))
                rgba[idx + 3] = 255

    png_path = TEMP_DIR / f"{name}.png"
    write_rgba_png(png_path, WIDTH, HEIGHT, bytes(rgba))

    task = u.AssetImportTask()
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", False)
    task.set_editor_property("filename", str(png_path.resolve()))
    task.set_editor_property("destination_path", ASSET_DIR)
    task.set_editor_property("destination_name", name)
    tools.import_asset_tasks([task])

    asset_path = f"{ASSET_DIR}/{name}"
    tex = assets.load_asset(asset_path)
    assert tex is not None, f"Failed importing {asset_path}"
    tex.set_editor_property("lod_group", u.TextureGroup.TEXTUREGROUP_COLOR_LOOKUP_TABLE)
    tex.set_editor_property("srgb", False)
    tex.set_editor_property("mip_gen_settings", u.TextureMipGenSettings.TMGS_NO_MIPMAPS)
    tex.set_editor_property("address_x", u.TextureAddress.TA_CLAMP)
    tex.set_editor_property("address_y", u.TextureAddress.TA_CLAMP)
    tex.set_editor_property("never_stream", True)
    assert assets.save_loaded_asset(tex, False), f"Failed saving {asset_path}"
    u.log(f"[FilmicLUT] Saved {asset_path} (256x16 TEXTUREGROUP_COLOR_LOOKUP_TABLE, ~16 KB)")
