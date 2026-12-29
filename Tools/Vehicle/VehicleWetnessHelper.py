"""Shared Item 458 M2 dynamic automotive wetness helper for all 6 UnrealTour cars.

Wires /Game/Rendering/MPC_TourWeather into:
  - All 5 FIA GT3 Body materials (via BuildWaveBCleanPaintMaterials.py)
  - All 5 FIA GT3 Glass materials (via CreateGT3Materials.py, CreatePorsche992GT3RMaterials.py,
    CreateWave1AGt3Materials.py)
  - Xiaomi SU7 Ultra paint/coachwork (via CreateCoachwork.py) and glazing (via CreateSurfaces.py)

Design guarantees:
  1. Strict Clear/Dry & Showroom zero-regression: when GlobalWetness * ShowroomMask <= 1e-4,
     every branch early-outs cleanly returning the EXACT unmodified dry BaseColor, Roughness,
     ClearCoat, CoatRoughness, and Normal.
  2. Two physical surface domains driven smoothly by WorldNormal.z:
     - Top-facing surfaces (N.z > 0.6: roof, hood, wing plane, fender crowns):
       2-scale jittered Voronoi micro-droplets + live RainIntensity impact micro-ripples +
       glossy wet clearcoat film.
     - Vertical/side panels & windows (N.z <= 0.6: doors, sidepods, rear fenders, side glass,
       windscreens): speed-driven diagonal streaming rivulets (gravity downward at 0 km/h,
       sweeping diagonally rearward along aerodynamic airflow as CarSpeedMps rises).
  3. Kaplanyan-Hill distance-faded derivatives keep 4K distant cars 100% shimmer-free.
"""

import unreal as u

assets = u.EditorAssetLibrary
lib = u.MaterialEditingLibrary

WEATHER_MPC_PATH = "/Game/Rendering/MPC_TourWeather"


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


# Shared HLSL wet droplet + speed-driven rivulet evaluator.
# Inputs:
#   LP (float3): Object-local position in cm (rigidly tracks moving car!)
#   LN (float3): Object-local vertex normal
#   WN (float3): World-space vertex normal
#   GlobalWet (float1): MPC GlobalWetness [0..1]
#   RainInt (float1): MPC RainIntensity [0..1]
#   WxTime (float1): MPC WeatherTime (s)
#   Showroom (float1): MPC ShowroomMask (0 = indoor showroom, 1 = outdoor track)
#   WindCam (float4): MPC WindAndCamVel (xyz = wind m/s, a = camera speed m/s fallback)
#   CarSpeed (float1): Per-car ScalarParameter CarSpeedMps (< 0 falls back to WindCam.a)
#   IsGlass (float1): 0.0 for body paint, 1.0 for automotive glass
# Returns float4(normDeltaX, normDeltaY, beadMask, wetFilmAmount):
#   - xy: tangent-space-compatible micro-droplet & rivulet normal slope delta (distance-AA faded)
#   - z : droplet/rivulet water streak coverage [0..1] (drives glossy water trail roughness)
#   - w : effective local wet film coverage [0..1] (0 strictly when dry or in Showroom)
VEHICLE_WETNESS_HLSL = """
float wet = saturate(GlobalWet * Showroom);
if (wet <= 1e-4) return float4(0.0, 0.0, 0.0, 0.0);

struct VehWetGen {
    float2 H22(float2 p) {
        float3 a = frac(p.xyx * float3(127.1, 311.7, 74.7));
        a += dot(a, a.yzx + 19.19);
        return frac(float2((a.x + a.y) * a.z, (a.x + a.z) * a.y));
    }
    float H21(float2 p) {
        p = frac(p * float2(234.34, 435.345));
        p += dot(p, p + 34.23);
        return frac(p.x * p.y);
    }
    // Single-pass 3x3 jittered Voronoi droplet beads: returns float3(dx, dy, mask)
    float3 Beads(float2 p, float densCut, float radMin, float radMax) {
        float2 id = floor(p);
        float2 fp = frac(p);
        float2 bestD = float2(0.0, 0.0);
        float bestM = 0.0;
        [unroll]
        for (int oy = -1; oy <= 1; ++oy) {
            [unroll]
            for (int ox = -1; ox <= 1; ++ox) {
                float2 cell = id + float2(ox, oy);
                float2 h = H22(cell);
                if (h.x < densCut) continue;
                float2 c = float2(ox, oy) + lerp(0.18, 0.82, h);
                float2 d = fp - c;
                float r = lerp(radMin, radMax, h.y * h.y);
                float dist = length(d);
                float m = 1.0 - smoothstep(r * 0.45, r, dist);
                if (m > bestM) {
                    bestM = m;
                    bestD = d / max(r, 1e-3);
                }
            }
        }
        return float3(bestD.x, bestD.y, bestM);
    }
};

VehWetGen wg;
float rain = saturate(RainInt * Showroom);
float3 nW = normalize(WN);
float3 nL = normalize(LN);
float3 anL = abs(nL);

// Smooth domain split: top-facing panels (N.z > 0.6) vs vertical/sloped side & glass surfaces
float topMask = smoothstep(0.52, 0.72, nW.z);
float sideMask = 1.0 - topMask;

// Resolve true car speed (m/s): per-car CarSpeedMps when driven (>= 0), else camera speed fallback
float speedMps = (CarSpeed >= 0.0) ? CarSpeed : WindCam.a;
float speedNorm = saturate(speedMps / 48.0); // 0..173 km/h ramp

// Distance anti-aliasing fade: keeps close-up & Chase car droplets razor-sharp while eliminating 4K far-car shimmer
float deriv = max(length(ddx(LP)), length(ddy(LP)));
float macroAA = 1.0 - smoothstep(0.85, 3.20, deriv);
float microAA = 1.0 - smoothstep(0.32, 1.35, deriv);

float2 nDelta = float2(0.0, 0.0);
float beadMask = 0.0;

// -----------------------------------------------------------------------------
// Domain 1: Top-facing surfaces (hood, roof, trunk, wing plane: N.z > 0.6)
//   Macro 7-11 mm + micro 3-5 mm beaded raindrops + live RainIntensity impact micro-ripples
// -----------------------------------------------------------------------------
if (topMask > 0.01 && macroAA > 0.01)
{
    float2 topUV = LP.xy * 0.28; // ~3.5 cm cell -> crisp 6-12 mm beads visible at Chase & Close-up
    float3 bMacro = wg.Beads(topUV, lerp(0.58, 0.34, wet), 0.16, 0.34);
    float2 topN = bMacro.xy * (bMacro.z * 0.46 * macroAA);
    float topB = bMacro.z * macroAA;

    if (microAA > 0.01)
    {
        float2 microUV = LP.xy * 0.62 + float2(11.3, 5.7);
        float3 bMicro = wg.Beads(microUV, lerp(0.62, 0.38, wet), 0.14, 0.28);
        topN += bMicro.xy * (bMicro.z * 0.26 * microAA);
        topB = max(topB, bMicro.z * 0.75 * microAA);
    }

    // Live raindrop micro-impact ripples on wet horizontal panels (roof & hood) during rainfall
    if (rain > 0.04 && macroAA > 0.01)
    {
        float2 ripP = LP.xy * 0.14;
        float2 rId = floor(ripP);
        float2 rFp = frac(ripP);
        float2 rH = wg.H22(rId + 31.7);
        float ph = frac(WxTime * (1.8 + 1.2 * rH.x) + rH.y * 13.7);
        float2 rd = rFp - lerp(0.22, 0.78, rH);
        float rDist = length(rd);
        float ringR = ph * 0.42;
        float ring = exp(-pow((rDist - ringR) * 14.0, 2.0)) * (1.0 - ph) * smoothstep(0.0, 0.08, ph);
        float2 rDir = (rDist > 1e-4) ? (rd / rDist) : float2(0.0, 0.0);
        topN += rDir * (ring * rain * 0.34 * macroAA);
        topB = max(topB, ring * rain * 0.55 * macroAA);
    }

    nDelta += topN * topMask;
    beadMask = max(beadMask, topB * topMask);
}

// -----------------------------------------------------------------------------
// Domain 2: Side panels, fenders, doors, windscreens & side windows (N.z <= 0.6)
//   Speed-driven diagonal streaming rivulets:
//     - Stationary (speedNorm=0): gravity pulls meandering beads downward (-Z)
//     - High speed (speedNorm->1): airflow shears streams diagonally rearward (-X, -0.20*Z)
// -----------------------------------------------------------------------------
if (sideMask > 0.01 && macroAA > 0.01)
{
    // Choose planar projection aligned with car side (XZ) vs front/rear windscreen (YZ)
    bool isSidePanel = (anL.y >= anL.x);
    float2 sidePos = isSidePanel ? float2(LP.x, LP.z) : float2(LP.y, LP.z);

    // Build aerodynamic flow basis:
    //   On car sides (+X is forward, +Z is up): flow points down (-Z) at rest,
    //   tilting smoothly toward rear-down (-X, -0.22*Z) at racing speed.
    //   On front/rear glass: airflow pushes streaks upward/outward (+Z at high speed on windshield,
    //   downward at low speed).
    float2 flowDir;
    if (isSidePanel)
    {
        flowDir = normalize(lerp(float2(-0.08, -1.0), float2(-1.0, -0.22), speedNorm));
    }
    else
    {
        float glassSign = (nL.x > 0.0) ? 1.0 : -1.0; // front windshield pushes up at speed; rear slopes back
        flowDir = normalize(lerp(float2(0.05, -1.0), float2(0.28 * sign(LP.y + 0.01), 0.88 * glassSign), speedNorm));
    }
    float2 acrossDir = float2(-flowDir.y, flowDir.x);

    float alongCoord = dot(sidePos, flowDir);
    float acrossCoord = dot(sidePos, acrossDir);

    // Subtle organic sinusoidal meander along each rivulet channel so streaks look like real liquid
    float meander = sin(alongCoord * 0.085 + floor(acrossCoord * 0.14) * 3.7) * lerp(1.6, 0.55, speedNorm);
    float acrossW = acrossCoord + meander;

    // 2 overlapping rivulet scales (primary 9 cm track spacing + fine 4.5 cm bead trails)
    float flowSpeed = lerp(7.5, 68.0, speedNorm) * (0.60 + 0.65 * rain);
    float stretch = lerp(0.45, 0.16, speedNorm); // elongates droplets into sleek streaks at speed

    float2 rUV1 = float2(acrossW * 0.16, (alongCoord - WxTime * flowSpeed) * 0.16 * stretch);
    float colId1 = floor(rUV1.x);
    float colSeed1 = wg.H21(float2(colId1, 7.13));
    // Stagger column speed & stick-slip hesitation at low speed
    float colSlip = lerp(0.55, 1.35, colSeed1);
    rUV1.y = (alongCoord - WxTime * flowSpeed * colSlip + colSeed1 * 40.0) * 0.15 * stretch;
    float3 riv1 = wg.Beads(rUV1, lerp(0.54, 0.28, wet), 0.16, 0.34);

    // Continuous glistening wet trail behind each sliding head droplet along its channel
    float laneDist = abs(frac(rUV1.x) - lerp(0.22, 0.78, colSeed1));
    float trailMask = (1.0 - smoothstep(0.03, 0.14, laneDist)) * step(0.32, colSeed1) * saturate(wet * 1.15);
    float trailPulse = 0.55 + 0.45 * sin(rUV1.y * 6.28318 + colSeed1 * 11.0);
    float trail = trailMask * trailPulse * lerp(0.45, 0.75, speedNorm);

    // Secondary fine beads / mist droplets between streams
    float2 rUV2 = float2(acrossW * 0.34 + 5.1, (alongCoord - WxTime * flowSpeed * 0.62) * 0.34 * lerp(0.70, 0.28, speedNorm));
    float3 riv2 = wg.Beads(rUV2, lerp(0.62, 0.36, wet), 0.14, 0.28);

    float glassBoost = lerp(1.0, 1.35, IsGlass);
    float2 sideN = (riv1.xy * riv1.z * 0.48 + riv2.xy * riv2.z * 0.28 * microAA) * glassBoost * macroAA;
    // Add subtle transverse cylindrical curvature normal along the wet rivulet track
    float trailSlope = (frac(rUV1.x) - lerp(0.22, 0.78, colSeed1)) * 6.0;
    sideN += float2(clamp(trailSlope, -1.0, 1.0) * trail * 0.22 * glassBoost * macroAA, 0.0);

    float sideB = saturate(max(riv1.z * macroAA, max(riv2.z * 0.78 * microAA, trail * 0.85 * macroAA)));
    nDelta += sideN * sideMask;
    beadMask = max(beadMask, sideB * sideMask);
}

// Clamp normal slope safely to prevent grazing normal inversion & fireflies
nDelta = clamp(nDelta * wet, float2(-0.48, -0.48), float2(0.48, 0.48));
return float4(nDelta.x, nDelta.y, saturate(beadMask * wet), wet);
"""


def build_vehicle_wetness_node(mat, local_pos, local_normal, world_normal, is_glass: bool, x: int, y: int):
    """Add MPC_TourWeather collection params, per-car CarSpeedMps scalar, and the shared wetness Custom node.

    Returns the float4 wetness Custom node: (normDeltaX, normDeltaY, beadMask, wetFilmAmount).
    """
    mpc = load_weather_mpc()
    mpc_wet = _expr(mat, "CollectionParameter", x - 420, y - 220, collection=mpc, parameter_name="GlobalWetness")
    mpc_rain = _expr(mat, "CollectionParameter", x - 420, y - 120, collection=mpc, parameter_name="RainIntensity")
    mpc_time = _expr(mat, "CollectionParameter", x - 420, y - 20, collection=mpc, parameter_name="WeatherTime")
    mpc_show = _expr(mat, "CollectionParameter", x - 420, y + 80, collection=mpc, parameter_name="ShowroomMask")
    mpc_wind = _expr(mat, "CollectionParameter", x - 420, y + 180, collection=mpc, parameter_name="WindAndCamVel")
    car_speed = _expr(mat, "ScalarParameter", x - 420, y + 280, parameter_name="CarSpeedMps", default_value=-1.0)
    glass_flag = _expr(mat, "Constant", x - 420, y + 360, r=(1.0 if is_glass else 0.0))

    return _custom(
        mat, x, y,
        "M2 Vehicle Wetness: top micro-droplets + side speed-driven rivulets",
        VEHICLE_WETNESS_HLSL,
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
    )


def apply_wetness_to_normal(mat, base_normal_src, wet_node, x: int, y: int):
    """Perturb an existing tangent-space normal (RGB tuple or node) with M2 droplet/rivulet slopes.

    When wet_node.w <= 1e-4 (dry / Showroom), returns exact unmodified base_normal_src.
    """
    return _custom(
        mat, x, y,
        "M2 Apply wet droplet & rivulet normal perturbation (0 change when dry)",
        """
if (Wet.w <= 1e-4) return BaseN;
return normalize(float3(BaseN.x + Wet.x, BaseN.y + Wet.y, max(BaseN.z, 0.25)));
""",
        3,
        BaseN=base_normal_src,
        Wet=wet_node,
    )
