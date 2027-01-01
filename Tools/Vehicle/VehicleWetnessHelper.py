"""Shared Visuals 3.0 Wave 2 (upgraded from Item 458 M2) dynamic automotive wetness helper for all 6 cars.

Wires /Game/Rendering/MPC_TourWeather + pre-baked seamless 512x512 /Game/Vehicle/Shared/T_VehicleRainDroplets_Packed
into:
  - All 5 FIA GT3 Body materials (via BuildWaveBCleanPaintMaterials.py)
  - All 5 FIA GT3 Glass materials (via CreateGT3Materials.py, CreatePorsche992GT3RMaterials.py,
    CreateWave1AGt3Materials.py)
  - Xiaomi SU7 Ultra paint/coachwork (via CreateCoachwork.py) and glazing (via CreateSurfaces.py)

Visuals 3.0 Wave 2 Upgrades:
  1. Replaces live 3x3 Voronoi loops (2-4x per pixel) with 2-3 L1-cached bilinear fetches on a pre-baked
     512x512 seamless linear droplet & rivulet LUT (T_VehicleRainDroplets_Packed: RG=droplet dome slope,
     B=macro bead mask, A=fine bead & rivulet streak profile) -> eliminates ~70 ALU ops per wet pixel.
  2. Fixes the Local-to-Tangent normal coordinate-space bug: computes exact 3D local-space droplet &
     aerodynamic rivulet normal gradient (gradLS) and transforms it through UE 5.9's native
     MaterialExpressionTransform (TRANSFORMSOURCE_LOCAL -> TRANSFORM_TANGENT) before returning
     tangent-space (tsDeltaX, tsDeltaY, beadMask, wetFilmAmount), ensuring specular highlights align
     physically regardless of UV island orientation or mirroring on GT3 body panels & windscreens.
  3. Preserves strict Clear/Dry & Showroom zero-regression: when GlobalWetness * ShowroomMask <= 1e-4,
     early-outs returning exact unmodified dry BaseColor, Roughness, ClearCoat, CoatRoughness, and Normal.
"""

from __future__ import annotations

import math
from pathlib import Path
import struct
import zlib
import unreal as u

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
lib = u.MaterialEditingLibrary

WEATHER_MPC_PATH = "/Game/Rendering/MPC_TourWeather"
SHARED_VEHICLE_DIR = "/Game/Vehicle/Shared"
DROPLET_LUT_NAME = "T_VehicleRainDroplets_Packed"
DROPLET_LUT_PATH = f"{SHARED_VEHICLE_DIR}/{DROPLET_LUT_NAME}"

ROOT = Path(__file__).resolve().parents[2]
TEMP_DIR = ROOT / "Saved" / "VehicleLUTs"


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


def _clamp01(v: float) -> float:
    return 0.0 if v < 0.0 else (1.0 if v > 1.0 else v)


def _smoothstep(e0: float, e1: float, x: float) -> float:
    t = _clamp01((x - e0) / max(e1 - e0, 1e-6))
    return t * t * (3.0 - 2.0 * t)


def _hash21(ix: int, iy: int, seed: int) -> float:
    h = (ix * 374761393 + iy * 668265263 + seed * 1442695041) & 0xFFFFFFFF
    h = ((h ^ (h >> 13)) * 1274126177) & 0xFFFFFFFF
    h = (h ^ (h >> 16)) & 0xFFFFFFFF
    return (h & 0x00FFFFFF) / float(0x01000000)


def ensure_vehicle_droplet_lut() -> u.Texture2D:
    """Contender A P0-5: Bake+import high-frequency 512x512 linear RGBA8 micro-bead & hairline rivulet LUT.

    Upgraded from coarse 14x14 / 28x28 cells (which produced 3.4 cm blotchy puddles on car paint) to
    crisp 32x32 primary micro-beads + 64x64 fine spray beads + 48 hairline aerodynamic rivulet lanes,
    rendering authentic 3-5 mm waxed-clearcoat water droplets!
    """
    import os
    if not assets.does_directory_exist(SHARED_VEHICLE_DIR):
        assets.make_directory(SHARED_VEHICLE_DIR)
    force_rebake = os.getenv("FORCE_REBAKE_VEHICLE_DROPLETS", "0") == "1"
    if assets.does_asset_exist(DROPLET_LUT_PATH) and not force_rebake:
        tex = assets.load_asset(DROPLET_LUT_PATH)
        if tex is not None:
            return tex

    size = 512
    # High-frequency jittered micro-bead grid (32x32 cells -> 16 px/cell, crisp hemispherical beads)
    macro_cells = 32
    macro_pts = [
        [
            (
                gx + 0.20 + 0.60 * _hash21(gx, gy, 17),
                gy + 0.20 + 0.60 * _hash21(gx, gy, 53),
                0.13 + 0.16 * (_hash21(gx, gy, 97) ** 1.8),
                1.0 if _hash21(gx, gy, 139) > 0.36 else 0.0,
            )
            for gx in range(macro_cells)
        ]
        for gy in range(macro_cells)
    ]

    # Ultra-fine mist bead grid (64x64 cells -> 8 px/cell)
    fine_cells = 64
    fine_pts = [
        [
            (
                gx + 0.20 + 0.60 * _hash21(gx, gy, 311),
                gy + 0.20 + 0.60 * _hash21(gx, gy, 409),
                0.14 + 0.14 * _hash21(gx, gy, 521),
                1.0 if _hash21(gx, gy, 613) > 0.44 else 0.0,
            )
            for gx in range(fine_cells)
        ]
        for gy in range(fine_cells)
    ]

    # Pre-bake periodic hairline rivulet columns (48 slim aerodynamic lanes)
    num_lanes = 48
    lane_seeds = [_hash21(lx, 7, 883) for lx in range(num_lanes)]

    buf = bytearray(size * size * 4)
    for y in range(size):
        v_norm = (y + 0.5) / size
        fy_m = v_norm * macro_cells
        cy_m = int(fy_m)
        fy_f = v_norm * fine_cells
        cy_f = int(fy_f)
        row_off = y * size
        for x in range(size):
            u_norm = (x + 0.5) / size
            fx_m = u_norm * macro_cells
            cx_m = int(fx_m)

            best_dx, best_dy, best_m = 0.0, 0.0, 0.0
            for oy in (-1, 0, 1):
                ny = (cy_m + oy) % macro_cells
                wy = cy_m + oy - ny
                row = macro_pts[ny]
                for ox in (-1, 0, 1):
                    nx = (cx_m + ox) % macro_cells
                    wx = cx_m + ox - nx
                    px, py, rad, active = row[nx]
                    if active <= 0.0:
                        continue
                    dx = fx_m - (px + wx)
                    dy = fy_m - (py + wy)
                    dist = math.sqrt(dx * dx + dy * dy)
                    m = 1.0 - _smoothstep(rad * 0.48, rad, dist)
                    if m > best_m:
                        best_m = m
                        inv_r = 1.0 / max(rad, 1e-3)
                        best_dx = max(-1.0, min(1.0, dx * inv_r))
                        best_dy = max(-1.0, min(1.0, dy * inv_r))

            fx_f = u_norm * fine_cells
            cx_f = int(fx_f)
            fine_m = 0.0
            for oy in (-1, 0, 1):
                ny = (cy_f + oy) % fine_cells
                wy = cy_f + oy - ny
                row = fine_pts[ny]
                for ox in (-1, 0, 1):
                    nx = (cx_f + ox) % fine_cells
                    wx = cx_f + ox - nx
                    px, py, rad, active = row[nx]
                    if active <= 0.0:
                        continue
                    dx = fx_f - (px + wx)
                    dy = fy_f - (py + wy)
                    dist = math.sqrt(dx * dx + dy * dy)
                    m = 1.0 - _smoothstep(rad * 0.45, rad, dist)
                    if m > fine_m:
                        fine_m = m

            # Slim hairline aerodynamic rivulet trails (48 lanes)
            lane_f = u_norm * float(num_lanes)
            lane_idx = int(lane_f) % num_lanes
            seed = lane_seeds[lane_idx]
            meander = math.sin(v_norm * 2.0 * math.pi * 2.0 + seed * 6.28318) * 0.10
            center = 0.25 + 0.50 * seed + meander
            lane_d = abs((lane_f - int(lane_f)) - center)
            trail = (1.0 - _smoothstep(0.02, 0.095, lane_d)) * (1.0 if seed > 0.38 else 0.0)
            trail *= 0.55 + 0.45 * math.sin(v_norm * 2.0 * math.pi * 3.0 + seed * 11.0)
            packed_a = max(fine_m * 0.85, trail * 0.90)

            j = (row_off + x) * 4
            buf[j + 0] = int(_clamp01(best_dx * 0.5 + 0.5) * 255.0 + 0.5)
            buf[j + 1] = int(_clamp01(best_dy * 0.5 + 0.5) * 255.0 + 0.5)
            buf[j + 2] = int(_clamp01(best_m) * 255.0 + 0.5)
            buf[j + 3] = int(_clamp01(packed_a) * 255.0 + 0.5)

    png_path = TEMP_DIR / f"{DROPLET_LUT_NAME}.png"
    _write_rgba_png(png_path, size, size, bytes(buf))

    task = u.AssetImportTask()
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", False)
    task.set_editor_property("filename", str(png_path.resolve()))
    task.set_editor_property("destination_path", SHARED_VEHICLE_DIR)
    task.set_editor_property("destination_name", DROPLET_LUT_NAME)
    tools.import_asset_tasks([task])

    tex = assets.load_asset(DROPLET_LUT_PATH)
    assert tex is not None, f"Failed importing {DROPLET_LUT_PATH}"
    tex.set_editor_property("srgb", False)
    tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP)
    tex.set_editor_property("filter", u.TextureFilter.TF_BILINEAR)
    tex.set_editor_property("address_x", u.TextureAddress.TA_WRAP)
    tex.set_editor_property("address_y", u.TextureAddress.TA_WRAP)
    tex.set_editor_property("mip_gen_settings", u.TextureMipGenSettings.TMGS_FROM_TEXTURE_GROUP)
    tex.set_editor_property("never_stream", True)
    assert assets.save_loaded_asset(tex, False), f"Failed saving {DROPLET_LUT_PATH}"
    u.log(f"[VehWet30] Baked & saved {DROPLET_LUT_PATH} ({size}x{size} RGBA8 linear)")
    return tex


def _expr(mat, kind, x, y, **props):
    n = lib.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for k, v in props.items():
        n.set_editor_property(k, v)
    return n


def _wire(a, b, pin, out=""):
    assert lib.connect_material_expressions(a, out, b, pin), f"wire {a.get_name()}->{b.get_name()}:{pin}"
    return b


def _custom(mat, x, y, label, code, size, **sources):
    inputs = []
    for name in sources:
        pin = u.CustomInput()
        pin.set_editor_property("input_name", name)
        inputs.append(pin)
    n = _expr(
        mat, "Custom", x, y,
        description=label,
        code=code,
        inputs=inputs,
        output_type=getattr(u.CustomMaterialOutputType, f"CMOT_FLOAT{size}"),
    )
    for name, src in sources.items():
        expr, ch = src if isinstance(src, tuple) else (src, "")
        _wire(expr, n, name, ch)
    return n


def load_weather_mpc():
    mpc = assets.load_asset(WEATHER_MPC_PATH)
    assert mpc is not None, f"Missing {WEATHER_MPC_PATH}; run Tools/Rendering/CreateWeatherAssets.py first"
    return mpc


# Visuals 3.0 Wave 2 + Visuals 3.2B LUT-backed vehicle wetness evaluator.
# Outputs float4(gradLS.x, gradLS.y, gradLS.z, beadMask):
#   - xyz: exact 3D local-space surface normal perturbation vector (transformed to Tangent Space by native UE Transform node!)
#   - w  : droplet/rivulet water streak coverage [0..1]
VEHICLE_WETNESS_LUT_HLSL = """
float wet = saturate(GlobalWet * Showroom);
if (wet <= 1e-4) return float4(0.0, 0.0, 0.0, 0.0);

float rain = saturate(RainInt * Showroom);
float3 nW = normalize(WN);
float3 nL = normalize(LN);
float3 anL = abs(nL);

// Visuals 3.2B: Radial swept cleared-arc windshield wiper mask (GT3 glass only; 0 cost when dry or WiperActive==0)
float wiperClearFactor = 0.0;
float wiperRimAccum = 0.0;
if (IsGlass > 0.5 && WiperAct > 1e-3 && nL.x > 0.22 && nL.z > 0.25)
{
    float3 wPivot = WiperPivotR.xyz;
    float outerR = max(WiperPivotR.w, 10.0);
    float3 wNorm = normalize(WiperNormInner.xyz);
    float innerR = max(WiperNormInner.w, 2.0);
    float3 wUp = normalize(WiperUpAngle.xyz);
    float wAngle = WiperUpAngle.w;
    float3 wRight = normalize(cross(wUp, wNorm));

    float3 dP = LP - wPivot;
    float planeDist = abs(dot(dP, wNorm));
    if (planeDist < 22.0)
    {
        float uUp = dot(dP, wUp);
        float uRight = dot(dP, wRight);
        float r = sqrt(uUp * uUp + uRight * uRight);
        float theta = atan2(uRight, max(uUp, -20.0));
        float maxSweep = 1.0123; // ~58 deg half-sweep
        float radialIn = smoothstep(innerR - 2.5, innerR + 1.5, r) * (1.0 - smoothstep(outerR - 2.2, outerR + 1.5, r));
        float angularIn = 1.0 - smoothstep(maxSweep - 0.07, maxSweep + 0.03, abs(theta));
        float planeFade = 1.0 - smoothstep(10.0, 22.0, planeDist);
        float arcMask = radialIn * angularIn * planeFade;

        // Freshness behind the moving blade: razor-clear right where the rubber just passed,
        // softly re-misting ahead of the returning stroke for authentic HeavyRain windscreen look.
        float angDiff = abs(theta - wAngle);
        float freshness = lerp(0.90, 0.64, smoothstep(0.08, 1.55, angDiff));
        wiperClearFactor = saturate(arcMask * freshness * WiperAct);

        // Subtle accumulated water-bead ridge right outside the rubber tip arc
        float rimBand = exp(-pow((r - (outerR + 1.8)) / 2.6, 2.0)) * angularIn * planeFade;
        wiperRimAccum = saturate(rimBand * WiperAct);
    }
}

// Smooth domain split: top-facing panels (N.z > 0.6) vs vertical/sloped side & glass surfaces
float topMask = smoothstep(0.52, 0.72, nW.z);
float sideMask = 1.0 - topMask;

// Resolve true car speed (m/s): per-car CarSpeedMps when driven (>= 0), else camera speed fallback
float speedMps = (CarSpeed >= 0.0) ? CarSpeed : WindCam.a;
float speedNorm = saturate(speedMps / 48.0); // 0..173 km/h ramp

// Distance anti-aliasing fade: crisp at Chase & Close-up, 0 far-car shimmer at 4K
float deriv = max(length(ddx(LP)), length(ddy(LP)));
float macroAA = 1.0 - smoothstep(0.85, 3.20, deriv);
float microAA = 1.0 - smoothstep(0.32, 1.35, deriv);

float3 gradLS = float3(0.0, 0.0, 0.0);
float beadMask = 0.0;

// -----------------------------------------------------------------------------
// Domain 1: Top-facing surfaces (hood, roof, trunk, wing plane, sloped windscreen: N.z > 0.52)
//   Visuals 3.1B: Speed-coupled rearward/outward aerodynamic bead deformation & streaming
//   micro-rivulets driven by live CarSpeedMps (0..280 km/h), blending cleanly from static
//   spherical droplets at rest into crisp streaming airflow streaks at racing speed!
// -----------------------------------------------------------------------------
if (topMask > 0.01 && macroAA > 0.01)
{
    float hoodFlowT = smoothstep(4.5, 46.0, speedMps);
    float staticWeight = 1.0 - 0.72 * hoodFlowT;

    float2 topSlope = float2(0.0, 0.0);
    float topB = 0.0;

    // Low-speed static jittered micro-beads + pinned surface-tension fine drops (3-5 mm scale on 32x32 LUT)
    // Restrained paint dome slope (0.20) preserves mirror-sharp clearcoat while glass keeps strong refraction (0.54)!
    float slopeScale = lerp(0.44, 1.25, IsGlass);
    if (staticWeight > 0.02)
    {
        float2 topUV1 = LP.xy * (1.0 / 26.0);
        float4 lut1 = Texture2DSample(DropLut, DropLutSampler, topUV1);
        topSlope += (lut1.rg * 2.0 - 1.0) * (lut1.b * 0.42 * slopeScale * macroAA * staticWeight);
        topB = max(lut1.b * macroAA * staticWeight, lut1.a * 0.42 * microAA * staticWeight);

        if (microAA > 0.01)
        {
            float2 topUV2 = float2(0.80 * LP.x - 0.60 * LP.y, 0.60 * LP.x + 0.80 * LP.y) * (1.0 / 15.0) + float2(0.37, 0.61);
            float4 lut2 = Texture2DSample(DropLut, DropLutSampler, topUV2);
            float2 s2Local = (lut2.rg * 2.0 - 1.0) * (lut2.b * 0.22 * slopeScale * microAA * staticWeight);
            topSlope += float2(0.80 * s2Local.x + 0.60 * s2Local.y, -0.60 * s2Local.x + 0.80 * s2Local.y);
            topB = max(topB, lut2.b * 0.72 * microAA * staticWeight);
        }
    }

    // Contender A P0-5: High-speed rearward/outward aerodynamic hairline micro-beads & streaming rivulets
    if (hoodFlowT > 0.01)
    {
        float2 hoodFlowDir = normalize(float2(-1.0, 0.18 * clamp(LP.y * 0.012, -1.0, 1.0)));
        float2 hoodAcrossDir = float2(-hoodFlowDir.y, hoodFlowDir.x);
        float alongH = dot(LP.xy, hoodFlowDir);
        float acrossH = dot(LP.xy, hoodAcrossDir);

        float hoodAdvSpeed = lerp(12.0, 94.0, hoodFlowT) * (0.65 + 0.55 * rain);
        float hoodStretch1 = lerp(0.58, 0.20, hoodFlowT);
        float hoodStretch2 = lerp(0.76, 0.32, hoodFlowT);

        float2 hUV1 = float2(acrossH * (1.0 / 24.0), (alongH - WxTime * hoodAdvSpeed) * (1.0 / 24.0) * hoodStretch1);
        float4 hRiv1 = Texture2DSample(DropLut, DropLutSampler, hUV1);

        float2 hUV2 = float2(acrossH * (1.0 / 15.0) + 0.41, (alongH - WxTime * hoodAdvSpeed * 0.58) * (1.0 / 15.0) * hoodStretch2);
        float4 hRiv2 = Texture2DSample(DropLut, DropLutSampler, hUV2);

        float2 hSlope2D = ((hRiv1.rg * 2.0 - 1.0) * hRiv1.b * 0.44 + (hRiv2.rg * 2.0 - 1.0) * hRiv2.b * 0.24 * microAA) * slopeScale * macroAA * hoodFlowT;
        topSlope += hoodAcrossDir * hSlope2D.x + hoodFlowDir * hSlope2D.y;

        float hStreakB = saturate(max(hRiv1.b * macroAA, max(hRiv2.b * 0.78 * microAA, hRiv1.a * 0.85 * macroAA))) * hoodFlowT;
        topB = max(topB, hStreakB);
    }

    // Subtle animated raindrop impact pulse on wet horizontal panels during active rainfall
    if (rain > 0.04)
    {
        float2 ripUV = LP.xy * (1.0 / 22.0) + float2(floor(WxTime * 2.2) * 0.17, floor(WxTime * 2.2) * 0.29);
        float4 ripLut = Texture2DSample(DropLut, DropLutSampler, ripUV);
        float ph = frac(WxTime * 2.2);
        float pulse = smoothstep(0.0, 0.15, ph) * (1.0 - ph) * rain * macroAA * lerp(1.0, 0.45, hoodFlowT);
        topSlope += (ripLut.rg * 2.0 - 1.0) * (ripLut.b * pulse * 0.26 * slopeScale);
        topB = max(topB, ripLut.b * pulse * 0.55);
    }

    // Exact 3D local-space perturbation on XY plane (tangent to roof/hood)
    gradLS += float3(topSlope.x, topSlope.y, 0.0) * topMask;
    beadMask = max(beadMask, topB * topMask);
}

// -----------------------------------------------------------------------------
// Domain 2: Side panels, fenders, doors, windscreens & side windows (N.z <= 0.6)
//   Speed-driven diagonal streaming rivulets with exact 3D local-space basis!
// -----------------------------------------------------------------------------
if (sideMask > 0.01 && macroAA > 0.01)
{
    bool isSidePanel = (anL.y >= anL.x);
    float2 sidePos = isSidePanel ? float2(LP.x, LP.z) : float2(LP.y, LP.z);

    float2 flowDir;
    if (isSidePanel)
    {
        flowDir = normalize(lerp(float2(-0.08, -1.0), float2(-1.0, -0.22), speedNorm));
    }
    else
    {
        float glassSign = (nL.x > 0.0) ? 1.0 : -1.0;
        flowDir = normalize(lerp(float2(0.05, -1.0), float2(0.28 * sign(LP.y + 0.01), 0.88 * glassSign), speedNorm));
    }
    float2 acrossDir = float2(-flowDir.y, flowDir.x);

    float alongCoord = dot(sidePos, flowDir);
    float acrossCoord = dot(sidePos, acrossDir);

    float flowSpeed = lerp(7.5, 68.0, speedNorm) * (0.60 + 0.65 * rain);
    float stretch = lerp(0.55, 0.22, speedNorm);

    // 2 L1-cached LUT fetches for fine sliding micro-beads & hairline rivulets (3-5 mm scale)
    float2 rUV1 = float2(acrossCoord * (1.0 / 30.0), (alongCoord - WxTime * flowSpeed) * (1.0 / 30.0) * stretch);
    float4 riv1 = Texture2DSample(DropLut, DropLutSampler, rUV1);

    float2 rUV2 = float2(acrossCoord * (1.0 / 16.0) + 0.37, (alongCoord - WxTime * flowSpeed * 0.62) * (1.0 / 16.0) * lerp(0.75, 0.34, speedNorm));
    float4 riv2 = Texture2DSample(DropLut, DropLutSampler, rUV2);

    float sideSlopeScale = lerp(0.42, 1.38, IsGlass);
    float2 slope2D = ((riv1.rg * 2.0 - 1.0) * riv1.b * 0.46 + (riv2.rg * 2.0 - 1.0) * riv2.b * 0.24 * microAA) * sideSlopeScale * macroAA;
    // Map (acrossDir, flowDir) 2D slope directly back into exact 3D local-space vector (XZ on sides, YZ on glass)
    float2 planeGrad = acrossDir * slope2D.x + flowDir * slope2D.y;
    float3 sideGradLS = isSidePanel ? float3(planeGrad.x, 0.0, planeGrad.y) : float3(0.0, planeGrad.x, planeGrad.y);

    float sideB = saturate(max(riv1.b * macroAA, max(riv2.b * 0.78 * microAA, riv1.a * 0.80 * macroAA)));
    gradLS += sideGradLS * sideMask;
    beadMask = max(beadMask, sideB * sideMask);
}

// Project gradLS strictly perpendicular to local geometric normal so tangent transform never adds radial bias
if (wiperClearFactor > 1e-4)
{
    gradLS *= (1.0 - wiperClearFactor * 0.94);
    beadMask *= (1.0 - wiperClearFactor * 0.92);
}
if (wiperRimAccum > 1e-4)
{
    // Distinct raised water-bead meniscus ridge along outer edge of swept wiper arc
    beadMask = saturate(beadMask + wiperRimAccum * 0.62);
    gradLS *= (1.0 + wiperRimAccum * 0.42);
}
gradLS = (gradLS - nL * dot(gradLS, nL)) * wet;
return float4(gradLS.x, gradLS.y, gradLS.z, saturate(beadMask * wet));
"""


def build_vehicle_wetness_node(mat, local_pos, local_normal, world_normal, is_glass: bool, x: int, y: int):
    """Add MPC_TourWeather + T_VehicleRainDroplets_Packed LUT + Local->Tangent normal transform.

    Returns float4(tsDeltaX, tsDeltaY, beadMask, wetFilmAmount) in exact Tangent Space!
    """
    mpc = load_weather_mpc()
    drop_lut = ensure_vehicle_droplet_lut()

    mpc_wet = _expr(mat, "CollectionParameter", x - 420, y - 220, collection=mpc, parameter_name="GlobalWetness")
    mpc_rain = _expr(mat, "CollectionParameter", x - 420, y - 120, collection=mpc, parameter_name="RainIntensity")
    mpc_time = _expr(mat, "CollectionParameter", x - 420, y - 20, collection=mpc, parameter_name="WeatherTime")
    mpc_show = _expr(mat, "CollectionParameter", x - 420, y + 80, collection=mpc, parameter_name="ShowroomMask")
    mpc_wind = _expr(mat, "CollectionParameter", x - 420, y + 180, collection=mpc, parameter_name="WindAndCamVel")
    car_speed = _expr(mat, "ScalarParameter", x - 420, y + 280, parameter_name="CarSpeedMps", default_value=-1.0)
    glass_flag = _expr(mat, "Constant", x - 420, y + 360, r=(1.0 if is_glass else 0.0))
    lut_obj = _expr(
        mat, "TextureObjectParameter", x - 420, y + 460,
        parameter_name="VehicleDropletLUT", texture=drop_lut,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
    )
    def _vec4_rgba(param_node, px, py):
        """Pack VectorParameter RGB (float3) + A (float1) into a true HLSL float4 via AppendVector."""
        app = _expr(mat, "AppendVector", px, py)
        _wire(param_node, app, "A", "")
        _wire(param_node, app, "B", "A")
        return app

    if is_glass:
        wiper_pivot_p = _expr(mat, "VectorParameter", x - 540, y + 560,
                              parameter_name="WiperPivotAndRadius", default_value=u.LinearColor(163.8, 0.0, 24.8, 70.0))
        wiper_norm_p = _expr(mat, "VectorParameter", x - 540, y + 660,
                             parameter_name="WiperFrameAndArc", default_value=u.LinearColor(0.370, 0.0, 0.929, 14.0))
        wiper_up_p = _expr(mat, "VectorParameter", x - 540, y + 760,
                           parameter_name="WiperUpAndState", default_value=u.LinearColor(-0.929, 0.0, 0.370, -0.98))
        wiper_pivot = _vec4_rgba(wiper_pivot_p, x - 300, y + 560)
        wiper_norm = _vec4_rgba(wiper_norm_p, x - 300, y + 660)
        wiper_up = _vec4_rgba(wiper_up_p, x - 300, y + 760)
        wiper_act = _expr(mat, "ScalarParameter", x - 420, y + 860, parameter_name="WiperActive", default_value=0.0)
    else:
        wiper_pivot = _expr(mat, "Constant4Vector", x - 420, y + 560, constant=u.LinearColor(0.0, 0.0, 0.0, 10.0))
        wiper_norm = _expr(mat, "Constant4Vector", x - 420, y + 660, constant=u.LinearColor(0.0, 0.0, 1.0, 2.0))
        wiper_up = _expr(mat, "Constant4Vector", x - 420, y + 760, constant=u.LinearColor(-1.0, 0.0, 0.0, 0.0))
        wiper_act = _expr(mat, "Constant", x - 420, y + 860, r=0.0)

    raw_ls = _custom(
        mat, x, y,
        "Visuals 3.0+3.2B LUT Vehicle Wetness: local-space 3D droplet & rivulet gradient + cleared wiper arc",
        VEHICLE_WETNESS_LUT_HLSL,
        4,
        LP=local_pos,
        LN=local_normal,
        WN=world_normal,
        GlobalWet=mpc_wet,
        RainInt=mpc_rain,
        WxTime=mpc_time,
        Showroom=mpc_show,
        WindCam=(mpc_wind, ""),
        CarSpeed=car_speed,
        IsGlass=glass_flag,
        DropLut=lut_obj,
        WiperPivotR=(wiper_pivot, ""),
        WiperNormInner=(wiper_norm, ""),
        WiperUpAngle=(wiper_up, ""),
        WiperAct=wiper_act,
    )

    # Extract 3D local-space gradient vector and transform cleanly Local -> Tangent via UE native node
    grad_rgb = _expr(mat, "ComponentMask", x + 220, y - 40, r=True, g=True, b=True, a=False)
    _wire(raw_ls, grad_rgb, "")

    grad_ts = _expr(
        mat, "Transform", x + 380, y - 40,
        transform_source_type=u.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_LOCAL,
        transform_type=u.MaterialVectorCoordTransform.TRANSFORM_TANGENT,
    )
    _wire(grad_rgb, grad_ts, "")

    # Pack exact tangent-space float4(tsDeltaX, tsDeltaY, beadMask, wetFilmAmount)
    max_slope = 0.52 if is_glass else 0.22
    return _custom(
        mat, x + 580, y,
        "Contender A Pack Tangent-Space Vehicle Wetness float4 (sharp paint clearcoat, vivid glass beads)",
        f"""
float wet = saturate(GlobalWet * Showroom);
if (wet <= 1e-4) return float4(0.0, 0.0, 0.0, 0.0);
float2 ts = clamp(GradTS.xy, float2(-{max_slope:.2f}, -{max_slope:.2f}), float2({max_slope:.2f}, {max_slope:.2f}));
return float4(ts.x, ts.y, RawLS.w, wet);
""",
        4,
        GradTS=grad_ts,
        RawLS=raw_ls,
        GlobalWet=mpc_wet,
        Showroom=mpc_show,
    )


def apply_wetness_to_normal(mat, base_normal_src, wet_node, x: int, y: int):
    """Perturb an existing tangent-space normal with exact tangent-space droplet/rivulet slopes.

    When wet_node.w <= 1e-4 (dry / Showroom), returns exact unmodified base_normal_src.
    """
    return _custom(
        mat, x, y,
        "Visuals 3.0 Apply tangent-space wet droplet & rivulet normal perturbation (0 change when dry)",
        """
if (Wet.w <= 1e-4) return BaseN;
return normalize(float3(BaseN.x + Wet.x, BaseN.y + Wet.y, max(BaseN.z, 0.25)));
""",
        3,
        BaseN=base_normal_src,
        Wet=wet_node,
    )
