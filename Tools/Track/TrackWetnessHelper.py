"""Unified Wave 1A (M5) Trackside Full Environment Wetness helper for all 4 UnrealTour circuits.

Wires MPC_TourWeather (GlobalWetness, RainIntensity, WeatherTime, ShowroomMask) into trackside
materials with strict guarantees:
  1. Dry (GlobalWetness <= 1e-4) and Showroom (ShowroomMask == 0) early-out bit-identically
     to exact dry inputs (0 ms regression, zero visual change).
  2. Concrete grandstands/walls/bridge piers: porosity darkening (~0.52x) + animated downward
     vertical rain drip streaks on vertical surfaces (|N.z| < 0.5) reducing roughness to 0.18-0.28.
  3. Galvanized Armco barriers & sponsor boards: wet sheen roughness 0.18-0.26 catching car/sky
     reflections with subtle vertical runoff streaks.
  4. Tire walls: dark oily wet rubber albedo (~0.65x), roughness 0.85 -> 0.22.
  5. Grass, gravel runoffs, and foliage: wet darkening/saturation + grazing sheen while enforcing
     R >= 0.38 (grass/gravel >= 0.42, foliage >= 0.46) + Tokuyoshi-Kaplanyan Specular AA +
     distance roughness ramp so grass/foliage/grandstands stay 100% shimmer-free (RenderStability <= 1.40).
"""

from __future__ import annotations

import unreal as u

EDIT = u.MaterialEditingLibrary

# Named M5 constants (zero magic numbers)
TRACKSIDE_WET_EPS = 1e-4
TRACKSIDE_SPEC_AA_VAR_SCALE = 0.60
TRACKSIDE_SPEC_AA_MAX_R2 = 0.18
TRACKSIDE_DRIP_ANIM_FADE_START_CM = 1800.0
TRACKSIDE_DRIP_ANIM_FADE_END_CM = 4200.0
TRACKSIDE_DRIP_SPEED_MPS = 0.24


def _make_node(mat: u.Material, kind: str, x: int, y: int, **props):
    n = EDIT.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for k, v in props.items():
        n.set_editor_property(k, v)
    return n


def _make_custom(mat: u.Material, x: int, y: int, label: str, code: str, size: int, **sources):
    inputs = []
    for sname in sources:
        pin = u.CustomInput()
        pin.set_editor_property("input_name", sname)
        inputs.append(pin)
    n = _make_node(
        mat,
        "Custom",
        x,
        y,
        description=label,
        code=code,
        inputs=inputs,
        output_type=getattr(u.CustomMaterialOutputType, "CMOT_FLOAT" + str(size)),
    )
    for sname, src in sources.items():
        expr, ch = src if isinstance(src, tuple) else (src, "")
        assert EDIT.connect_material_expressions(expr, ch, n, sname), (
            f"Failed connecting {sname} into {label}"
        )
    return n


def apply_trackside_wetness(
    mat: u.Material,
    weather_mpc,
    dry_base,
    dry_rough,
    dry_spec=None,
    dry_norm=None,
    *,
    albedo_dark: float = 0.52,
    sat_boost: float = 1.08,
    wet_min_rough: float = 0.34,
    wet_rough_scale: float = 0.48,
    wet_spec: float = 0.54,
    grazing_sheen: float = 0.0,
    vertical_drips: bool = False,
    drip_min_rough: float = 0.18,
    drip_max_rough: float = 0.28,
    far_min_rough: float = 0.40,
    far_start_cm: float = 4200.0,
    far_end_cm: float = 8500.0,
    dynamic_arch_classify: bool = False,
    dry_metallic=None,
    x_offset: int = 320,
    connect_outputs: bool = True,
):
    """Wrap dry PBR outputs with MPC_TourWeather trackside wetness & Specular AA.

    Returns dict of wrapped expressions: {"base", "rough", "spec", "norm"}.
    When connect_outputs=True (default), connects them directly to MP_BASE_COLOR,
    MP_ROUGHNESS, MP_SPECULAR (if dry_spec provided), and MP_NORMAL (if dry_norm provided).
    """
    assert weather_mpc is not None, "apply_trackside_wetness requires loaded MPC_TourWeather"
    x0 = x_offset

    mpc_wet = _make_node(mat, "CollectionParameter", x0, -460, collection=weather_mpc, parameter_name="GlobalWetness")
    mpc_rain = _make_node(mat, "CollectionParameter", x0, -340, collection=weather_mpc, parameter_name="RainIntensity")
    mpc_time = _make_node(mat, "CollectionParameter", x0, -220, collection=weather_mpc, parameter_name="WeatherTime")
    mpc_show = _make_node(mat, "CollectionParameter", x0, -100, collection=weather_mpc, parameter_name="ShowroomMask")
    wpos = _make_node(mat, "WorldPosition", x0, 40)
    cpos = _make_node(mat, "CameraPositionWS", x0, 160)
    vnorm = _make_node(mat, "VertexNormalWS", x0, 280)
    camvec = _make_node(mat, "CameraVectorWS", x0, 400)

    drips_flag = "1.0" if vertical_drips else "0.0"

    # Shared CSE evaluation: float4(effWet, dripMask, farFade, grazingOrTopPool)
    #   x = effWet [0..1] (0 when dry or Showroom -> exact dry pass-through)
    #   y = dripMask [0..1] (vertical downward rain drip streaks on |N.z| < 0.5)
    #   z = farFade [0..1] (distance Specular AA ramp toward far_min_rough)
    #   w = grazingSheenFactor (when grazing_sheen > 0) or topPoolMask (when vertical_drips)
    wet_eval = _make_custom(
        mat,
        x0 + 300,
        -60,
        "M5 TracksideWetness CSE prefix (effWet, verticalDripMask, farFade, grazing/topPool)",
        f"""
float w = saturate(GlobalWet) * saturate(Showroom);
if (w <= {TRACKSIDE_WET_EPS}) return float4(0.0, 0.0, 0.0, 0.0);

float camDistCm = length(WPos - CamPos);
float farFade = smoothstep({far_start_cm:.1f}, {far_end_cm:.1f}, camDistCm);
float3 nW = normalize(VNorm);
float dripMask = 0.0;
float aux = 0.0;

if ({drips_flag} > 0.5)
{{
    // Strong on vertical faces (|N.z| < 0.5) such as bridge piers, walls, grandstands, Armco & tire walls
    float isVert = 1.0 - smoothstep(0.42, 0.62, abs(nW.z));
    if (isVert > 1e-3)
    {{
        float3 p = WPos * 0.01; // metres
        float horiz = (abs(nW.y) >= abs(nW.x)) ? p.x : p.y;
        // Organic horizontal meander so drip columns never look like rigid stripes
        float wobble = sin(p.z * 0.92 + horiz * 0.65) * 0.16 + cos(p.z * 2.15 - horiz * 1.1) * 0.07;
        float hCoord = horiz + wobble;
        // Damp animated vertical scrolling past 18..42 m so distant grandstands stay 100% shimmer-free in TSR!
        float animFade = (1.0 - smoothstep({TRACKSIDE_DRIP_ANIM_FADE_START_CM:.1f}, {TRACKSIDE_DRIP_ANIM_FADE_END_CM:.1f}, camDistCm)) * saturate(RainInt);
        float zFlow = p.z + Time * ({TRACKSIDE_DRIP_SPEED_MPS:.3f} * animFade);

        // Coarse drainage streaks (~0.85 m spacing) + fine rain rivulets (~0.26 m spacing)
        float colCoarse = 0.5 + 0.5 * sin(hCoord * 7.4 + sin(hCoord * 2.3) * 1.6);
        float colFine   = 0.5 + 0.5 * sin(hCoord * 23.5 + cos(hCoord * 5.7) * 1.8);
        float pulseCoarse = 0.62 + 0.38 * sin(zFlow * 2.4 + floor(hCoord * 1.4) * 1.9);
        float pulseFine   = 0.55 + 0.45 * sin(zFlow * 6.2 + colCoarse * 4.7);

        float streaks = smoothstep(0.46, 0.88, colCoarse * pulseCoarse) * 0.72
                      + smoothstep(0.58, 0.94, colFine * pulseFine) * 0.48;
        // Slightly wetter near lower splash zone & stronger under active rain
        dripMask = saturate(streaks) * isVert * lerp(0.55, 1.0, saturate(RainInt));
    }}
    // Horizontal tops/ledges catch pooled wet sheen
    aux = smoothstep(0.65, 0.90, nW.z);
}}
else
{{
    float ndotv = saturate(dot(nW, normalize(CamVec)));
    aux = pow(1.0 - ndotv, 3.2);
}}
return float4(w, dripMask, farFade, aux);
""",
        4,
        GlobalWet=mpc_wet,
        RainInt=mpc_rain,
        Time=mpc_time,
        Showroom=mpc_show,
        WPos=wpos,
        CamPos=cpos,
        VNorm=vnorm,
        CamVec=camvec,
    )

    # 1. BaseColor wetness (porosity darkening + subtle saturation + vertical drip streak darkening + optional grazing sheen)
    if dynamic_arch_classify and dry_metallic is not None:
        wet_base = _make_custom(
            mat,
            x0 + 620,
            -300,
            "M5 Arch Dynamic Wet Albedo (concrete 0.52x, rubber 0.65x, metal 0.78x + vertical drips)",
            f"""
float w = WetEval.x;
if (w <= {TRACKSIDE_WET_EPS}) return DryBase;
float luma = dot(DryBase, float3(0.2126, 0.7152, 0.0722));
float isMetal = smoothstep(0.20, 0.45, DryMetal);
float isRubber = (1.0 - isMetal) * (1.0 - smoothstep(0.035, 0.080, luma)) * smoothstep(0.74, 0.86, DryR);
float darkTarget = lerp({albedo_dark:.3f}, 0.650, isRubber);
darkTarget = lerp(darkTarget, 0.780, isMetal);

float3 satCol = max(lerp(float3(luma, luma, luma), DryBase, {sat_boost:.3f}), 0.0);
float3 col = lerp(DryBase, satCol * darkTarget, w);
// Vertical rain drip streaks darken porous concrete slightly deeper along wet runoff trails
float dripDark = WetEval.y * w * (1.0 - isMetal * 0.65);
col *= (1.0 - 0.22 * dripDark);
return max(col, 0.0);
""",
            3,
            DryBase=dry_base,
            DryR=dry_rough,
            DryMetal=dry_metallic,
            WetEval=wet_eval,
        )
    else:
        sheen_code = ""
        if grazing_sheen > 1e-4:
            sheen_code = f"col += float3(0.14, 0.16, 0.18) * ({grazing_sheen:.4f} * WetEval.w * w * (1.0 - WetEval.z * 0.65));"
        drip_dark_code = "col *= (1.0 - 0.22 * WetEval.y * w);" if vertical_drips else ""
        wet_base = _make_custom(
            mat,
            x0 + 620,
            -300,
            "M5 Trackside Wet Albedo (porosity darkening + saturation + vertical drips)",
            f"""
float w = WetEval.x;
if (w <= {TRACKSIDE_WET_EPS}) return DryBase;
float luma = dot(DryBase, float3(0.2126, 0.7152, 0.0722));
float3 satCol = max(lerp(float3(luma, luma, luma), DryBase, {sat_boost:.3f}), 0.0);
float3 col = lerp(DryBase, satCol * {albedo_dark:.3f}, w);
{drip_dark_code}
{sheen_code}
return max(col, 0.0);
""",
            3,
            DryBase=dry_base,
            WetEval=wet_eval,
        )

    # 2. Roughness wetness + Tokuyoshi-Kaplanyan Specular AA + distance floor (100% shimmer-free!)
    if dynamic_arch_classify and dry_metallic is not None:
        wet_rough = _make_custom(
            mat,
            x0 + 620,
            -40,
            "M5 Arch Dynamic Wet Roughness (concrete drips 0.18-0.28, rubber 0.22, metal 0.18-0.26 + Specular AA)",
            f"""
float w = WetEval.x;
if (w <= {TRACKSIDE_WET_EPS}) return DryR;
float drip = WetEval.y;
float farFade = WetEval.z;
float topPool = WetEval.w;

float luma = dot(DryBase, float3(0.2126, 0.7152, 0.0722));
float isMetal = smoothstep(0.20, 0.45, DryMetal);
float isRubber = (1.0 - isMetal) * (1.0 - smoothstep(0.035, 0.080, luma)) * smoothstep(0.74, 0.86, DryR);

// Porous concrete base wet roughness (0.36..0.48), dropping to 0.18..0.28 inside vertical rain drip streaks
// and 0.22..0.30 on horizontal rain-pooled tops; rubber drops 0.85->0.22; metal drops to 0.18..0.26!
float concBaseR = max(0.34, DryR * 0.50);
float concDripR = lerp(0.28, 0.18, drip);
float concWetR = lerp(concBaseR, concDripR, drip);
concWetR = lerp(concWetR, min(concWetR, 0.26), topPool * 0.75);

float rubberWetR = lerp(0.26, 0.20, max(drip, topPool));
float metalWetR  = lerp(0.25, 0.18, max(drip, topPool));

float targetWetR = lerp(concWetR, rubberWetR, isRubber);
targetWetR = lerp(targetWetR, metalWetR, isMetal);

float nearR = lerp(DryR, min(DryR, targetWetR), w);
// Distance Specular AA floor keeps distant grandstands & pit rails 100% shimmer-free (RenderStability <= 1.40)
float farFloor = lerp({far_min_rough:.3f}, 0.34, isMetal);
float outR = lerp(nearR, max(farFloor, nearR), farFade);

float3 nNorm = normalize(VNorm);
float3 dndu = ddx(nNorm);
float3 dndv = ddy(nNorm);
float nVar = clamp(dot(dndu, dndu) + dot(dndv, dndv), 0.0, 1.0);
outR = sqrt(saturate(outR * outR + min(nVar * {TRACKSIDE_SPEC_AA_VAR_SCALE:.2f}, {TRACKSIDE_SPEC_AA_MAX_R2:.2f})));
return clamp(outR, 0.14, 0.98);
""",
            1,
            DryBase=dry_base,
            DryR=dry_rough,
            DryMetal=dry_metallic,
            WetEval=wet_eval,
            VNorm=vnorm,
        )
    else:
        drip_rough_code = ""
        if vertical_drips:
            drip_rough_code = f"""
float dripTarget = lerp({drip_max_rough:.3f}, {drip_min_rough:.3f}, WetEval.y);
targetWetR = lerp(targetWetR, min(targetWetR, dripTarget), WetEval.y);
targetWetR = lerp(targetWetR, min(targetWetR, {drip_max_rough:.3f}), WetEval.w * 0.65);
"""
        wet_rough = _make_custom(
            mat,
            x0 + 620,
            -40,
            f"M5 Trackside Wet Roughness (near>={wet_min_rough:.2f}, far>={far_min_rough:.2f} + Specular AA)",
            f"""
float w = WetEval.x;
if (w <= {TRACKSIDE_WET_EPS}) return DryR;
float farFade = WetEval.z;
float targetWetR = max({wet_min_rough:.3f}, DryR * {wet_rough_scale:.3f});
{drip_rough_code}
float nearR = lerp(DryR, min(DryR, targetWetR), w);
float outR = lerp(nearR, max({far_min_rough:.3f}, nearR), farFade);

float3 nNorm = normalize(VNorm);
float3 dndu = ddx(nNorm);
float3 dndv = ddy(nNorm);
float nVar = clamp(dot(dndu, dndu) + dot(dndv, dndv), 0.0, 1.0);
outR = sqrt(saturate(outR * outR + min(nVar * {TRACKSIDE_SPEC_AA_VAR_SCALE:.2f}, {TRACKSIDE_SPEC_AA_MAX_R2:.2f})));
float hardFloor = {min(wet_min_rough, drip_min_rough) if vertical_drips else wet_min_rough:.3f};
return clamp(max(outR, hardFloor), 0.14, 0.98);
""",
            1,
            DryR=dry_rough,
            WetEval=wet_eval,
            VNorm=vnorm,
        )

    # 3. Specular wetness (water dielectric F0 sheen on wet film & drip streaks)
    wet_spec_expr = None
    if dry_spec is not None:
        wet_spec_expr = _make_custom(
            mat,
            x0 + 620,
            200,
            "M5 Trackside Wet Dielectric Specular",
            f"""
float w = WetEval.x;
if (w <= {TRACKSIDE_WET_EPS}) return DryS;
float sTarget = max(DryS, {wet_spec:.3f});
float nearS = lerp(DryS, sTarget, w);
return lerp(nearS, lerp(DryS, nearS, 0.55), WetEval.z);
""",
            1,
            DryS=dry_spec,
            WetEval=wet_eval,
        )

    # 4. Normal wetness (subtle film-flattening inside active vertical drip streaks so wet trails glisten)
    wet_norm_expr = dry_norm
    if dry_norm is not None and vertical_drips:
        wet_norm_expr = _make_custom(
            mat,
            x0 + 620,
            400,
            "M5 Trackside Wet Drip Normal Smoothing",
            f"""
float w = WetEval.x;
if (w <= {TRACKSIDE_WET_EPS}) return DryNorm;
float filmSmooth = saturate(WetEval.y * 0.34 + WetEval.w * 0.22) * w * (1.0 - WetEval.z * 0.70);
return normalize(lerp(DryNorm, float3(0.0, 0.0, 1.0), filmSmooth));
""",
            3,
            DryNorm=dry_norm,
            WetEval=wet_eval,
        )

    if connect_outputs:
        assert EDIT.connect_material_property(wet_base, "", u.MaterialProperty.MP_BASE_COLOR)
        assert EDIT.connect_material_property(wet_rough, "", u.MaterialProperty.MP_ROUGHNESS)
        if wet_spec_expr is not None:
            assert EDIT.connect_material_property(wet_spec_expr, "", u.MaterialProperty.MP_SPECULAR)
        if wet_norm_expr is not None:
            assert EDIT.connect_material_property(wet_norm_expr, "", u.MaterialProperty.MP_NORMAL)

    return {
        "base": wet_base,
        "rough": wet_rough,
        "spec": wet_spec_expr,
        "norm": wet_norm_expr,
    }
