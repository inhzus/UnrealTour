"""Rebuild the GT7-craft coachwork material with the UE Python commandlet.

Uses the Clear Coat shading model with procedural object-space automotive
micro-surface detail:
- Metallic flake sparkle + subtle clear-coat micro-orange-peel normal + rich
  two-tone Fresnel metallic flop on car paint (FlakeStrength > 0).
- Genuine triplanar 2x2 twill woven carbon-fiber base color, anisotropic weave
  normal, and glossy resin roughness on carbon aero parts (CarbonWeave > 0).
- Subtle brushed metallic grain on brake discs, exhausts, and machined forged
  spokes (BrushedMetal > 0), blending smoothly with wheel SpinSpeed.
- Realistic satin-matte vulcanized rubber grain on tires (RubberGrain > 0).

Preserves all existing runtime parameters (Color, Metallic, Roughness, Lacquer,
CoatRoughness, Glow) and defaults all new parameters to 0.0 for full backward
compatibility.
"""
from pathlib import Path
import sys
import unreal as u

sys.path.insert(0, str(Path(__file__).resolve().parent))
import VehicleMicroFlakeHelper as vflake
import VehiclePbrConstants as vpbr
import VehicleWetnessHelper as vwet

lib = u.MaterialEditingLibrary
assets = u.EditorAssetLibrary
path = "/Game/Vehicle/M_Coachwork"
mat = assets.load_asset(path) if assets.does_asset_exist(path) else u.AssetToolsHelpers.get_asset_tools().create_asset(
    "M_Coachwork", "/Game/Vehicle", u.Material, u.MaterialFactoryNew())
lib.delete_all_material_expressions(mat)
mat.set_editor_property("two_sided", True)
mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_CLEAR_COAT)


def expression(kind, x, y, **kwargs):
    node = lib.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for name, value in kwargs.items():
        node.set_editor_property(name, value)
    return node


def scalar(name, default, x, y):
    return expression("ScalarParameter", x, y, parameter_name=name, default_value=default)


def output(node, slot, pin=""):
    assert lib.connect_material_property(node, pin, getattr(u.MaterialProperty, "MP_" + slot)), slot


def wire(a, b, pin, out=""):
    assert lib.connect_material_expressions(a, out, b, pin), pin


def custom(x, y, label, code, size, **sources):
    inputs = []
    for name in sources:
        pin = u.CustomInput()
        pin.set_editor_property("input_name", name)
        inputs.append(pin)
    n = expression("Custom", x, y, description=label, code=code, inputs=inputs,
                   output_type=getattr(u.CustomMaterialOutputType, "CMOT_FLOAT" + str(size)))
    for name, source in sources.items():
        expr, ch = source if isinstance(source, tuple) else (source, "")
        wire(expr, n, name, ch)
    return n


# Standard runtime parameters (preserved)
paint = expression("VectorParameter", -1450, -560, parameter_name="Color", default_value=u.LinearColor(1, 1, 1, 1))
metallic = scalar("Metallic", 0.35, -1450, -380)
roughness = scalar("Roughness", 0.24, -1450, -260)
lacquer = scalar("Lacquer", 0.0, -1450, -140)
coat_rough_param = scalar("CoatRoughness", vpbr.GLOSS_COAT_ROUGHNESS, -1450, -20)
glow_param = scalar("Glow", 0.0, -1450, 120)

# New procedural automotive craft parameters (safe 0.0 defaults)
flake_strength = scalar("FlakeStrength", 0.0, -1450, 260)
carbon_weave = scalar("CarbonWeave", 0.0, -1450, 360)
brushed_metal = scalar("BrushedMetal", 0.0, -1450, 460)
rubber_grain = scalar("RubberGrain", 0.0, -1450, 560)
spin_speed = scalar("SpinSpeed", 0.0, -1450, 660)
blur_alpha = scalar("BlurAlpha", 0.0, -1450, 710)
brake_disc_temp_norm = scalar("BrakeDiscTempNorm", 0.0, -1450, 760)
brake_disc_glow_enable = scalar("BrakeDiscGlowEnable", 0.0, -1450, 860)
stint_grime = scalar("StintGrime01", 0.0, -1450, 960)
brake_dust = scalar("BrakeDust01", 0.0, -1450, 1060)

# Geometry vectors & object-local coordinates (rigidly attached to moving vehicle/wheels!)
cam_vec = expression("CameraVectorWS", -1450, -820)
normal_ws = expression("VertexNormalWS", -1450, -720)
world_pos = expression("WorldPosition", -1450, -940)

local_pos = expression(
    "TransformPosition", -1200, -940,
    transform_source_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_WORLD,
    transform_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_LOCAL,
)
wire(world_pos, local_pos, "")

local_normal = expression(
    "Transform", -1200, -720,
    transform_source_type=u.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_WORLD,
    transform_type=u.MaterialVectorCoordTransform.TRANSFORM_LOCAL,
)
wire(normal_ws, local_normal, "")

# Map Lacquer smoothly into automotive clear-coat weight
coat = custom(
    -960, -140, "Automotive clear coat weight",
    "return smoothstep(0.05, 0.56, Lacquer);",
    1, Lacquer=lacquer,
)

flake_tex = vflake.create_flake_tex_object(mat, -1180, 560)

# Visuals 3.0 Wave 2: Unified procedural micro-surface helper with mip-filtered T_MicroFlakeNormal_256
# and separated clearcoat top vs bottom normal slopes.
# Outputs float4(colorMul, roughDelta, bottomNx, bottomNy):
# - Paint (Flake > 0): hardware mip-filtered stochastic metallic micro-flake normal + energy-conserving sparkle.
# - Carbon (Carbon > 0): triplanar 2x2 twill weave modulating color, bottom weave normal, and resin roughness.
# - BrushedMetal (Brushed > 0): subtle CNC/rotor directional sheen modulated by wheel SpinSpeed.
# - Rubber (Rubber > 0): vulcanized satin-rubber micro-roughness grain softened under wheel SpinSpeed.
surface_detail = custom(
    -820, 280, "Visuals 3.0 Automotive dual-lobe micro-flake & carbon weave craft", """
float colorMul = 1.0;
float roughDelta = 0.0;
float nx = 0.0;
float ny = 0.0;

float3 an = abs(normalize(LN));
float3 blend = pow(an, 4.0);
blend /= max(dot(blend, float3(1.0, 1.0, 1.0)), 1e-4);
float2 uvXY = LP.xy;
float2 uvXZ = LP.xz;
float2 uvYZ = LP.yz;
float spin = saturate(Spin);

// 1. Mip-filtered stochastic metallic micro-flake normal + sparkle (replaces floor(LP*7.5) box-grid aliasing!)
if (Flake > 0.01)
{
    float2 fUV = ((an.z > an.x && an.z > an.y) ? uvXY : ((an.y > an.x) ? uvXZ : uvYZ)) * (1.0 / 4.8);
    float3 fN = Texture2DSample(FlakeTex, FlakeTexSampler, fUV).xyz * 2.0 - 1.0;
    float flakeTilt = length(fN.xy);
    float ndv = saturate(dot(normalize(N), normalize(V)));
    float sparkle = saturate(flakeTilt * 2.4) * (0.45 + 0.55 * ndv);
    colorMul += Flake * sparkle * 0.09;
    roughDelta -= Flake * sparkle * 0.014;
    // Route stochastic micro-flake tilt cleanly into ClearCoatBottomNormal (smooth top coat stays glassy!)
    nx += Flake * fN.x * 0.22;
    ny += Flake * fN.y * 0.22;
}

// 2. Triplanar 2x2 twill woven carbon fiber (~0.60 cm per tow, 2.4 cm repeat)
if (Carbon > 0.01)
{
    float scale = 1.90;
    float2 uv = (an.z > an.x && an.z > an.y) ? uvXY : ((an.y > an.x) ? uvXZ : uvYZ);
    // Rotate 30 deg for authentic motorsport diagonal twill weave
    float2 ruv = float2(uv.x * 0.866 - uv.y * 0.5, uv.x * 0.5 + uv.y * 0.866) * scale;
    // Distance anti-aliasing fade: preserves 100% crisp weave in Showroom & close-ups while
    // eliminating high-frequency normal/roughness shimmer on carbon mirrors & endplates at Far Chase.
    float weaveFade = 1.0 - smoothstep(0.18, 0.55, max(fwidth(ruv.x), fwidth(ruv.y)));
    float2 f = frac(ruv);
    float2 id = floor(ruv);
    float diag = frac((id.x + id.y) * 0.25);
    float isWarp = step(0.5, diag);
    float uAlong = isWarp > 0.5 ? f.x : f.y;
    float uAcross = isWarp > 0.5 ? f.y : f.x;
    // Rounded tow crown profile + dark resin valley between tows
    float towCrown = sin(uAcross * 3.14159265);
    float towArch = sin(uAlong * 3.14159265);
    float weaveVal = (0.30 + 0.70 * towCrown) * (0.75 + 0.25 * towArch);
    // Alternating anisotropic glint between warp & weft tows (calibrated to avoid frosted backlit wing blowout)
    float ndv = saturate(dot(normalize(N), normalize(V)));
    float glint = lerp(0.62, 1.48, isWarp) * (0.75 + 0.40 * ndv);
    float cMulRaw = lerp(0.30, 1.52, weaveVal) * lerp(0.86, 1.12, saturate(glint * 0.65)) * 1.10;
    float cMulAvg = 1.12 * lerp(0.86, 1.12, saturate(0.65 * (0.75 + 0.40 * ndv))) * 1.10;
    float cMul = lerp(cMulAvg, cMulRaw, weaveFade);
    colorMul = lerp(colorMul, cMul, Carbon);
    // Crisp subtle twill bump normal so sunlight plays across alternating fiber bands (faded at distance)
    float slope = (uAcross - 0.5) * 0.32 * weaveFade;
    nx += Carbon * (isWarp > 0.5 ? slope : -slope * 0.35);
    ny += Carbon * (isWarp > 0.5 ? -slope * 0.35 : slope);
    roughDelta += Carbon * lerp(0.10, -0.06, towCrown) * weaveFade;
}

// 3. Brushed CNC / brake-rotor / exhaust metallic sheen (modulated by wheel SpinSpeed)
if (Brushed > 0.01)
{
    float rad = length(LP.xz);
    float brush = sin(rad * 14.0 + LP.y * 8.0) * 0.5 + 0.5;
    float streak = lerp(brush, 0.55, spin * 0.75);
    colorMul *= lerp(1.0, 0.90 + 0.18 * streak, Brushed);
    roughDelta += Brushed * ((streak - 0.5) * 0.08 - 0.10 + spin * 0.06);
    nx += Brushed * (streak - 0.5) * 0.03 * (1.0 - spin * 0.7);
}

// 4. Vulcanized satin-matte tire rubber grain (smooths subtly at high wheel spin)
if (Rubber > 0.01)
{
    float2 pr = (uvXZ * blend.y + uvXY * blend.z + uvYZ * blend.x) * 4.5;
    float g = frac(sin(dot(floor(pr), float2(12.9898, 78.233))) * 43758.5453);
    float grain = lerp(g - 0.5, 0.0, spin * 0.65);
    colorMul *= lerp(1.0, 0.92 + 0.14 * grain, Rubber);
    roughDelta += Rubber * (grain * 0.10 - spin * 0.04);
}

return float4(colorMul, roughDelta, nx, ny);
""",
    4,
    LP=local_pos,
    LN=local_normal,
    N=normal_ws,
    V=cam_vec,
    Flake=flake_strength,
    Carbon=carbon_weave,
    Brushed=brushed_metal,
    Rubber=rubber_grain,
    Spin=spin_speed,
    FlakeTex=flake_tex,
)

# M2 Dynamic Vehicle Wetness: top micro-droplets + side speed-driven diagonal rivulets (0 cost/change when dry/Showroom)
veh_wet = vwet.build_vehicle_wetness_node(mat, local_pos, local_normal, normal_ws, is_glass=False, x=-820, y=680)

# Rich automotive clear-coat base color with Fresnel metallic flop + procedural micro-detail + M2 wetness
base_color = custom(
    -380, -560, "GT7 metallic flop & micro-surface base color + M2 wetness", """
float ndv = saturate(dot(normalize(N), normalize(V)));
float grazing = pow(1.0 - ndv, 2.1);
// Deepen shadow/grazing metallic flop & warm up direct highlight rolloff on lacquered paint
float flop = Coat * saturate(Metal * 1.65) * 0.46;
float3 deepTone = Paint * Paint * 0.35 + Paint * 0.65;
float3 flopped = lerp(Paint * (1.0 + 0.10 * Coat * ndv), deepTone * (1.0 - flop * 0.55), grazing * Coat);
float3 col = saturate(flopped * Detail.x);
if (Wet.w > 1e-4 && Glow < 0.5)
{
    float wetDark = lerp(0.90, 0.72, saturate(Carbon + Rubber * 0.65));
    col *= lerp(1.0, wetDark, Wet.w * (0.65 + 0.35 * Wet.z));
}
// Visuals 3.0 Wave 4: Subtle progressive lower-sill stint grime/rubber film & rim brake dust (0 in Showroom)
if (Grime > 1e-4 && Glow < 0.5)
{
    float lowZone = 1.0 - smoothstep(14.0, 52.0, LP.z);
    float rearWake = smoothstep(-85.0, -185.0, LP.x) * (1.0 - smoothstep(42.0, 74.0, LP.z));
    float noise = 0.72 + 0.28 * sin(LP.x * 0.14 + cos(LP.y * 0.19) * 2.1) * cos(LP.z * 0.22);
    float gMask = saturate(max(lowZone, rearWake * 0.80) * noise * saturate(Grime));
    col = lerp(col, col * 0.62 + float3(0.036, 0.034, 0.031), gMask * 0.58);
}
if (Dust > 1e-4 && Brushed > 0.05 && Glow < 0.5)
{
    col *= lerp(float3(1.0, 1.0, 1.0), float3(0.74, 0.72, 0.70), saturate(Dust));
}
if (BlurA > 1e-3 && Brushed > 0.05 && GlowEnable < 0.5 && Glow < 0.5)
{
    float r = length(LP.xz);
    float spokeMask = smoothstep(7.5, 10.5, r) * (1.0 - smoothstep(23.0, 25.6, r)) * smoothstep(3.2, 7.2, abs(LP.y));
    col *= lerp(1.0, 0.24, saturate(BlurA) * spokeMask);
}
return col;
""",
    3, Paint=(paint, ""), Coat=coat, Metal=metallic, N=normal_ws, V=cam_vec, Detail=surface_detail,
    Wet=veh_wet, Carbon=carbon_weave, Rubber=rubber_grain, Glow=glow_param,
    LP=local_pos, Grime=stint_grime, Dust=brake_dust, Brushed=brushed_metal,
    BlurA=blur_alpha, GlowEnable=brake_disc_glow_enable,
)
output(base_color, "BASE_COLOR")

# Lacquered metallic base: automotive paint uses a deeper reflective metallic
# layer under the clear coat so sky, cloud and trackside reflections read
# strongly without washing out the pigment. Non-flake finishes keep their
# authored metallic value.
paint_mask = custom(-820, -420, "Automotive paint mask",
                    "return saturate(Flake * 2.0);", 1, Flake=flake_strength)
output(custom(-380, -440, "Metallic base with lacquer reflection boost & dielectric autoclave carbon", f"""
float paintMetal = clamp(Metal + PaintMask * Coat * 0.24, 0.0, 0.95);
return lerp(paintMetal, {vpbr.AUTOCLAVE_CARBON_METALLIC:.2f}, saturate(Carbon));
""", 1, Metal=metallic, PaintMask=paint_mask, Coat=coat, Carbon=carbon_weave), "METALLIC")

# Standard dielectric Fresnel law (IOR 1.50 -> F0 = 0.04 -> UE default Specular = 0.50; zero 0.65 boost).

# Shared Tokuyoshi-Kaplanyan (2019) screen-space geometric Specular AA variance (kappa=0.50, tau_max=0.18)
spec_aa_var = custom(
    -760, -200, "Tokuyoshi-Kaplanyan geometric Specular AA variance",
    vpbr.GEOMETRIC_SPECULAR_AA_EXPR_HLSL,
    1, N=normal_ws,
)

# Dual-lobe base roughness + AutoclaveSatinCarbon + physical water-film wetness + unified Specular AA
base_rough = custom(
    -380, -200, "Dual-lobe base roughness + AutoclaveSatinCarbon + M2 wetness + Specular AA", f"""
float cMask = saturate(Carbon);
float paintBase = clamp(Rough * (1.0 - 0.62 * PaintMask), 0.055, 0.34);
float r = lerp(Rough, paintBase, Coat * 0.85 * saturate(1.0 - max(0.0, Metal - 0.72) * 3.5));
r = clamp(r + Detail.y, 0.04, 0.96);
r = lerp(r, clamp({vpbr.AUTOCLAVE_CARBON_ROUGHNESS:.2f} + Detail.y, {vpbr.AUTOCLAVE_CARBON_MIN_ROUGHNESS:.2f}, {vpbr.AUTOCLAVE_CARBON_MAX_ROUGHNESS:.2f}), cMask);
if (Wet.w > 1e-4 && Glow < 0.5)
{{
    float wetCoverage = saturate(Wet.w * (1.0 - cMask * 0.5));
    float targetWaterR = {vpbr.WATER_FILM_TARGET_ROUGHNESS:.2f};
    float substrateFloor = max(lerp(targetWaterR, {vpbr.AUTOCLAVE_CARBON_WET_MIN_ROUGHNESS:.2f}, cMask), saturate(Rubber) * 0.24);
    r = lerp(r, max(substrateFloor, min(r, lerp(0.16, targetWaterR, Wet.z))), wetCoverage);
}}
if (Grime > 1e-4 && Glow < 0.5)
{{
    float lowZone = 1.0 - smoothstep(14.0, 52.0, LP.z);
    float rearWake = smoothstep(-85.0, -185.0, LP.x) * (1.0 - smoothstep(42.0, 74.0, LP.z));
    r = clamp(r + max(lowZone, rearWake * 0.80) * saturate(Grime) * 0.18, 0.04, 0.96);
}}
if (Dust > 1e-4 && Brushed > 0.05 && Glow < 0.5)
{{
    r = clamp(r + saturate(Dust) * 0.14, 0.04, 0.96);
}}
if (BlurA > 1e-3 && Brushed > 0.05 && GlowEnable < 0.5 && Glow < 0.5)
{{
    float rad = length(LP.xz);
    float spokeMask = smoothstep(7.5, 10.5, rad) * (1.0 - smoothstep(23.0, 25.6, rad)) * smoothstep(3.2, 7.2, abs(LP.y));
    r = lerp(r, max(r, 0.80), saturate(BlurA) * spokeMask);
}}
return sqrt(saturate(r * r + SpecAA));
""",
    1, Rough=roughness, Coat=coat, Metal=metallic, PaintMask=paint_mask, Detail=surface_detail, SpecAA=spec_aa_var,
    Wet=veh_wet, Rubber=rubber_grain, Glow=glow_param, LP=local_pos, Grime=stint_grime, Dust=brake_dust, Brushed=brushed_metal,
    BlurA=blur_alpha, GlowEnable=brake_disc_glow_enable, Carbon=carbon_weave,
)
output(base_rough, "ROUGHNESS")

# Visuals 3.0 Wave 2 Dual-Normal ClearCoat:
#  - Top coat MP_NORMAL: ultra-smooth urethane clearcoat + subtle micro-orange-peel + tangent-space wet droplets.
#  - Single-lobe AutoclaveSatinCarbon, brushed metal & rubber route their micro-normal directly onto top layer.
#  - Bottom coat ClearCoatNormalCustomOutput: 2x2 twill carbon weave + mip-filtered metallic micro-flake + brushed CNC.
top_coat_normal = custom(
    -380, 280, "Visuals 3.0 Top urethane clearcoat normal + tangent-space wet droplets", """
float nx = 0.0;
float ny = 0.0;
if (Flake > 0.01)
{
    float3 an = abs(normalize(LN));
    float2 pPeel = (an.z > an.x && an.z > an.y) ? LP.xy : ((an.y > an.x) ? LP.xz : LP.yz);
    nx += Flake * sin(pPeel.x * 3.4 + cos(pPeel.y * 2.9)) * 0.0012;
    ny += Flake * cos(pPeel.y * 3.7 - sin(pPeel.x * 2.6)) * 0.0012;
}
// Non-clearcoat brushed/rubber & single-lobe AutoclaveSatinCarbon keep their surface normal on top layer
float noCoat = max(1.0 - smoothstep(0.05, 0.35, Coat), saturate(Carbon));
nx += Detail.z * noCoat;
ny += Detail.w * noCoat;
if (Wet.w > 1e-4 && Rubber < 0.5 && Glow < 0.5)
{
    nx += Wet.x;
    ny += Wet.y;
}
return normalize(float3(nx, ny, 1.0));
""",
    3, LP=local_pos, LN=local_normal, Flake=flake_strength, Coat=coat, Carbon=carbon_weave, Detail=surface_detail, Wet=veh_wet, Rubber=rubber_grain, Glow=glow_param,
)
output(top_coat_normal, "NORMAL")

bottom_coat_normal = custom(
    -380, 440, "Visuals 3.0 ClearCoatBottomNormal (carbon weave + mip-filtered metallic micro-flake)", """
return normalize(float3(Detail.z, Detail.w, 1.0));
""",
    3, Detail=surface_detail,
)
vflake.wire_clearcoat_bottom_normal(mat, bottom_coat_normal, -120, 440)

wet_coat = custom(
    -680, -100, "Clear coat weight + AutoclaveSatinCarbon + M2 wet water film", f"""
float cMask = saturate(Carbon);
float baseCoat = lerp(Coat, {vpbr.AUTOCLAVE_CARBON_CLEAR_COAT:.2f}, cMask);
if (Wet.w <= 1e-4 || Rubber > 0.5 || Glow > 0.5) return baseCoat;
float wetCoverage = saturate(Wet.w * (1.0 - cMask * 0.5));
return lerp(baseCoat, max(baseCoat, 1.0 - cMask), wetCoverage);
""",
    1, Coat=coat, Carbon=carbon_weave, Wet=veh_wet, Rubber=rubber_grain, Glow=glow_param,
)
output(wet_coat, "CUSTOM_DATA0")

# Physical automotive clearcoat roughness + AutoclaveSatinCarbon (0.40 > Epic 0.36) + M2 water film + unified Specular AA.
coat_rough = custom(
    -380, -20, "Adaptive clear coat roughness + AutoclaveSatinCarbon + M2 wetness + Specular AA", f"""
float cMask = saturate(Carbon);
float baseCoatR = lerp(0.16, CoatRough, smoothstep(0.1, 0.95, Coat));
float cr = lerp(baseCoatR, {vpbr.AUTOCLAVE_CARBON_ROUGHNESS:.2f}, cMask);
if (Wet.w > 1e-4 && Rubber < 0.5 && Glow < 0.5)
{{
    float wetCoverage = saturate(Wet.w * (1.0 - cMask * 0.5));
    float targetWaterR = {vpbr.WATER_FILM_TARGET_ROUGHNESS:.2f};
    float substrateFloor = lerp(targetWaterR, {vpbr.AUTOCLAVE_CARBON_WET_MIN_ROUGHNESS:.2f}, cMask);
    cr = lerp(cr, max(substrateFloor, min(cr, targetWaterR)), wetCoverage);
}}
cr = clamp(cr, 0.020, {vpbr.AUTOCLAVE_CARBON_MAX_ROUGHNESS:.2f});
float coatAA = (cr < 0.25) ? min(SpecAA * {vpbr.CLEAR_COAT_SPECULAR_AA_KAPPA / vpbr.SPECULAR_AA_KAPPA:.2f}, {vpbr.CLEAR_COAT_SPECULAR_AA_TAU_MAX:.4f}) : SpecAA;
return sqrt(saturate(cr * cr + coatAA));
""",
    1, CoatRough=coat_rough_param, Coat=coat, Carbon=carbon_weave, SpecAA=spec_aa_var,
    Wet=veh_wet, Rubber=rubber_grain, Glow=glow_param,
)
output(coat_rough, "CUSTOM_DATA1")

# Emissive glow for DRLs, running lights, dynamic brake-light flare, and SU7 Ceramic brake-disc blackbody glow + inner rim bounce
glow = custom(
    -380, 120, "Coachwork lamp emissive + SU7 Ceramic brake-disc blackbody thermal glow & rim bounce", """
float3 baseEmissive = Glow * Paint;
if (TempNorm <= 1e-4)
{
    return baseEmissive;
}
float r = length(LP.xz);
float t = saturate(TempNorm);
float3 cCherry = float3(1.00, 0.015, 0.002);
float3 cCrimson = float3(1.00, 0.065, 0.005);
float3 cBright = float3(1.00, 0.175, 0.010);
float3 directGlow = float3(0.0, 0.0, 0.0);
if (GlowEnable >= 0.5)
{
    float radMask = smoothstep(10.2, 11.8, r) * (1.0 - smoothstep(19.4, 20.9, r));
    float padBand = 0.68 + 0.32 * sin(saturate((r - 11.0) / 9.0) * 3.14159265);
    float trackTex = 0.88 + 0.12 * sin(r * 15.0);
    float effT = saturate(t * padBand);
    float3 bbColor = (effT < 0.5)
        ? lerp(cCherry, cCrimson, effT * 2.0)
        : lerp(cCrimson, cBright, (effT - 0.5) * 2.0);
    float intensity = lerp(0.18, 4.20, pow(effT, 1.40)) * smoothstep(0.0, 0.08, t);
    directGlow = bbColor * (intensity * radMask * trackTex);
}
// Wave 4: Analytic warm glowing brake-disc bounce on brushed SU7 Alloy/Gunmetal inner rim spokes
float3 rimBounce = float3(0.0, 0.0, 0.0);
if (Brushed > 0.05 && GlowEnable < 0.5)
{
    float rimZone = smoothstep(11.5, 13.8, r) * (1.0 - smoothstep(23.8, 26.2, r)) * (1.0 - smoothstep(9.5, 13.5, abs(LP.y)));
    if (rimZone > 1e-4)
    {
        float2 radDir = LP.xz / max(r, 1e-3);
        float3 nLoc = normalize(LN + float3(0.0, 1e-5, 0.0));
        float inwardFace = saturate(-dot(nLoc.xz, radDir) * 0.58 + 0.42);
        float dRotorCm = max(0.0, r - 19.4) + max(0.0, abs(LP.y) - 6.0) * 0.55;
        float invSq = 1.0 / (1.0 + dRotorCm * dRotorCm * 0.085);
        float3 bounceCol = (t < 0.5) ? lerp(cCherry, cCrimson, t * 2.0) : lerp(cCrimson, cBright, (t - 0.5) * 2.0);
        float bounceInt = lerp(0.06, 0.72, pow(t, 1.60)) * smoothstep(0.0, 0.10, t);
        rimBounce = bounceCol * (bounceInt * rimZone * inwardFace * invSq);
    }
}
return baseEmissive + directGlow + rimBounce;
""",
    3,
    Glow=glow_param,
    Paint=(paint, ""),
    LP=local_pos,
    LN=local_normal,
    TempNorm=brake_disc_temp_norm,
    GlowEnable=brake_disc_glow_enable,
    Brushed=brushed_metal,
)
output(glow, "EMISSIVE_COLOR")

assert assets.save_loaded_asset(mat, False)
u.log("GT7 Coachwork material saved successfully")
