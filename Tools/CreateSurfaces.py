"""Generate the shared surface materials in a UE Python commandlet."""
import os
from pathlib import Path
import sys
import unreal as u

HEADLIGHT_HALO_ONLY = os.environ.get("HEADLIGHT_HALO_ONLY") == "1"
CONTACT_AO_ONLY = os.environ.get("CONTACT_AO_ONLY") == "1"

sys.path.insert(0, str(Path(__file__).resolve().parent / "Vehicle"))
import VehicleWetnessHelper as vwet

edit = u.MaterialEditingLibrary
assets = u.EditorAssetLibrary
def material(name):
    path = "/Game/Surface/" + name
    m = assets.load_asset(path) if assets.does_asset_exist(path) else u.AssetToolsHelpers.get_asset_tools().create_asset(name, "/Game/Surface", u.Material, u.MaterialFactoryNew())
    edit.delete_all_material_expressions(m)
    m.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
    m.set_editor_property("two_sided", True)
    m.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    m.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
    return m

def node(kind, x, y, **props):
    n = edit.create_material_expression(mat, getattr(u, "MaterialExpression"+kind), x, y)
    for k, v in props.items():
        n.set_editor_property(k,v)
    return n

def wire(a, b, key, out=""):
    if not edit.connect_material_expressions(a, out, b, key):
        raise ValueError("Bad connection: "+str(a)+" -> "+str(b)+" "+key)

def output(n, k):
    if not edit.connect_material_property(n, "", getattr(u.MaterialProperty, "MP_"+k)):
        raise ValueError(k)

def scalar(name, value, x, y):
    return node("ScalarParameter", x, y, parameter_name=name, default_value=value)

def custom(x, y, label, code, size, **sources):
    inputs = []
    for name in sources:
        pin = u.CustomInput()
        pin.set_editor_property("input_name", name)
        inputs.append(pin)
    n = node("Custom", x, y, description=label, code=code, inputs=inputs,
             output_type=getattr(u.CustomMaterialOutputType, "CMOT_FLOAT" + str(size)))
    for name, source in sources.items():
        expr, ch = source if isinstance(source, tuple) else (source, "")
        wire(expr, n, name, ch)
    return n

def save():
    assert assets.save_loaded_asset(mat, False)
    u.log("Tour surface saved " + mat.get_name())

weather_mpc = u.EditorAssetLibrary.load_asset("/Game/Rendering/MPC_TourWeather")
assert weather_mpc, "Missing /Game/Rendering/MPC_TourWeather (run CreateWeatherAssets.py first)"

def build_headlight_halo():
    global mat
    # ==============================================================================
    # M_HeadlightHalo — Item 446 Option A + Item 553 Option 2A Directional Rival Headlamp Glare Cards + Wet Ground Pools
    #   Replaces legacy 2.72 m side-visible crossed triangle cones:
    #     VC.a > 0.5: camera-facing headlamp lens glare card gated by dot(CarFwdWS, ToCam)^3.2 + DepthFade
    #     VC.a <= 0.5: subtle low-profile wet asphalt ground light pool modulated by GlobalWetness + DepthFade
    #   Zero dynamic lights on rivals; MSM_UNLIT + BLEND_ADDITIVE + output_translucent_velocity=False.
    # ==============================================================================
    mat = material("M_HeadlightHalo")
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_ADDITIVE)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
    mat.set_editor_property("allow_front_layer_translucency", False)
    mat.set_editor_property("screen_space_reflections", False)
    mat.set_editor_property("output_translucent_velocity", False)

    h_vc = node("VertexColor", -960, -260)
    h_uv0 = node("TextureCoordinate", -960, -100, coordinate_index=0)
    h_wpos = node("WorldPosition", -960, 40)
    h_cpos = node("CameraPositionWS", -960, 160)
    h_vnorm = node("VertexNormalWS", -960, 280)
    h_int = scalar("HaloIntensity", 0.55, -960, 400)
    h_show = node("CollectionParameter", -960, 520, collection=weather_mpc, parameter_name="ShowroomMask")
    h_wet = node("CollectionParameter", -960, 640, collection=weather_mpc, parameter_name="GlobalWetness")
    h_one = node("Constant", -740, 740, r=1.0)
    h_df_dist = scalar("DepthFadeDistCm", 28.0, -740, 840)
    h_df = node("DepthFade", -520, 760, fade_distance_default=28.0)
    assert edit.connect_material_expressions(h_one, "", h_df, "Opacity")
    assert edit.connect_material_expressions(h_df_dist, "", h_df, "FadeDistance")

    h_wpo = custom(-420, 220, "Camera-facing billboard WPO for rival lens glare cards (ground pools stay world-locked)", """
if (CardType <= 0.5) return float3(0.0, 0.0, 0.0);
float3 toCam = CamPos - WPos;
float dist = max(length(toCam), 1.0);
float3 viewDir = toCam / dist;
float3 rightAxis = normalize(cross(float3(0.0, 0.0, 1.0), viewDir));
float3 upAxis = normalize(cross(viewDir, rightAxis));
// Gentle distance growth keeps distant headlamps readable without bloating close-up lenses.
// Item 553 Option 2A: tightened from 34..54 cm -> 14..22 cm so rival LEDs read as crisp optics, not oversized orbs.
float radius = lerp(14.0, 22.0, saturate((dist - 600.0) / 3800.0));
float sx = (UV0.x - 0.5) * 2.0;
float sy = (UV0.y - 0.5) * 2.0;
return rightAxis * (sx * radius) + upAxis * (sy * radius);
""", 3, CardType=(h_vc, "A"), UV0=h_uv0, WPos=h_wpos, CamPos=h_cpos)
    output(h_wpo, "WORLD_POSITION_OFFSET")

    h_em = custom(-360, -120, "Fresnel view-angle gated headlamp glare card + subtle wet ground light pool", """
float master = saturate(Intensity * Showroom) * saturate(DepthFadeVal);
if (master <= 1e-4) return float3(0.0, 0.0, 0.0);

if (CardType > 0.5)
{
    // Directional lens glare: crisp star-bloom head-on / in rear-view mirrors, vanishes from side & rear.
    float3 toCam = normalize(CamPos - WPos);
    float facing = saturate(dot(normalize(CarFwdWS), toCam));
    float angleGate = pow(facing, 3.2);
    float2 p = (UV0 - 0.5) * 2.0;
    float r = length(p);
    float quadMask = 1.0 - smoothstep(0.76, 1.0, r);
    float core = exp(-r * r * 18.0) * 1.15;
    float halo = exp(-r * r * 3.4) * 0.42;
    float anamorphic = exp(-abs(p.y) * 13.0) * exp(-abs(p.x) * 2.4) * 0.34;
    float glare = (core + halo + anamorphic) * quadMask * angleGate * 1.35;
    return Col * master * glare;
}

// Contender A P1-4: Physical oncoming grazing Fresnel wet-road headlight reflection ribbon (~17.5 m)
// Bright elongated specular reflection column toward oncoming cameras (TV / mirrors), while
// rear/chase cameras see only a restrained short forward road pool (ZERO 17 m additive stripes under cars ahead, ZERO sin*cos grid!).
float along = saturate(UV0.x);
float across = abs(UV0.y - 0.5) * 2.0;
float3 toCam = normalize(CamPos - WPos);
float facing = saturate(dot(normalize(CarFwdWS), toCam));
float grazing = pow(1.0 - saturate(abs(toCam.z)), 2.0);
// Oncoming reflection streak reaches full 17.5 m; rear/side diffuse ground pool decays smoothly within ~4.5 m
float lonOncoming = smoothstep(0.0, 0.16, along) * exp(-along * 2.15) * (1.0 - smoothstep(0.76, 1.0, along));
float lonRearPool = smoothstep(0.0, 0.08, along) * exp(-along * 7.8) * (1.0 - smoothstep(0.28, 0.42, along));
float latWidth = lerp(5.2, 2.4, along);
float lat = exp(-across * across * latWidth) * (1.0 - smoothstep(0.74, 1.0, across));
float wetMask = smoothstep(0.08, 0.35, saturate(GlobalWet));
float oncomingStreak = lonOncoming * facing * (0.14 + 0.34 * grazing);
float rearPool = lonRearPool * 0.085;
return Col * master * lat * wetMask * (oncomingStreak + rearPool);
""", 3, Col=(h_vc, ""), CardType=(h_vc, "A"), UV0=h_uv0, WPos=h_wpos, CamPos=h_cpos,
        CarFwdWS=h_vnorm, Intensity=h_int, Showroom=h_show, GlobalWet=h_wet, DepthFadeVal=h_df)
    output(h_em, "EMISSIVE_COLOR")
    save()

if HEADLIGHT_HALO_ONLY:
    build_headlight_halo()
    sys.exit(0)

def build_contact_ao():
    global mat
    # Visuals 3.2A: Under-chassis contact ambient occlusion, four-tire grounding shadow,
    # and wet-asphalt indirect specular damping decal.
    # Uses DBM_Translucent (with Normal unconnected so asphalt aggregate stays crisp) to:
    #   1) Darken BaseColor toward ShadowTint identically to legacy stain darkening
    #   2) Raise GBuffer Roughness above Epic MaxRoughnessToTraceClamp (0.36) and lower
    #      dielectric Specular inside the under-chassis cavity when road is wet, eliminating
    #      bright overcast sky puddle reflections beneath splitters, floorpans, and diffusers
    #      with 0 MB RT pool growth and without re-enabling ShortRangeAO=1.
    #   3) Parameterize exact per-vehicle chassis floorpan & 4-wheel footprint in 1:1 CG-local cm
    #      across the 580 cm (U -> +X) x 300 cm (V -> +Y) decal box.
    mat = material("M_ContactAO")
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_DEFERRED_DECAL)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("two_sided", False)

    uv_ao = node("TextureCoordinate", -1160, 0)
    ao_strength = scalar("AOStrength", 1.0, -1160, 140)
    ao_tint = node("VectorParameter", -1160, -260, parameter_name="ShadowTint",
                   default_value=u.LinearColor(0.015, 0.018, 0.022, 1.0))
    # Per-vehicle physical footprint in CG-local cm (defaults match legacy Huracan/Kestrel envelope).
    # AppendVector(RGB, A) passes explicit float4 into Custom HLSL (pin "" on VectorParameter is float3).
    core_bounds = node("VectorParameter", -1160, 280, parameter_name="ChassisCoreBounds",
                       default_value=u.LinearColor(14.0, 180.0, 72.0, 26.0))
    core_bounds4 = node("AppendVector", -900, 280)
    wire(core_bounds, core_bounds4, "A", "")
    wire(core_bounds, core_bounds4, "B", "A")

    axle_layout = node("VectorParameter", -1160, 440, parameter_name="AxleLayout",
                       default_value=u.LinearColor(138.0, -132.0, 82.0, 31.0))
    axle_layout4 = node("AppendVector", -900, 440)
    wire(axle_layout, axle_layout4, "A", "")
    wire(axle_layout, axle_layout4, "B", "A")

    tire_skirt = node("VectorParameter", -1160, 600, parameter_name="TireAndSkirt",
                      default_value=u.LinearColor(16.5, 10.0, 1.0, 0.22))
    tire_skirt4 = node("AppendVector", -900, 600)
    wire(tire_skirt, tire_skirt4, "A", "")
    wire(tire_skirt, tire_skirt4, "B", "A")

    mpc_wet = node("CollectionParameter", -1160, 780, collection=weather_mpc, parameter_name="GlobalWetness")
    mpc_show = node("CollectionParameter", -1160, 880, collection=weather_mpc, parameter_name="ShowroomMask")

    output(ao_tint, "BASE_COLOR")
    output(node("Constant", -520, -240, r=0.0), "METALLIC")

    # Returns float4(opacity, roughness, specular, wetCoreMask)
    ao_eval = custom(-520, 60, "Visuals 3.2A Per-Chassis Contact AO & Wet-Specular Cavity Damping", """
// Car-local coordinates in cm relative to decal box center (580 cm length x 300 cm width)
float2 p = (UV - 0.5) * float2(580.0, 300.0);

float coreCenterX = CoreBounds.r;
float coreHalfL   = max(CoreBounds.g, 60.0);
float coreHalfW   = max(CoreBounds.b, 40.0);
float coreRad     = clamp(CoreBounds.a, 8.0, min(coreHalfL, coreHalfW) * 0.45);

float frontAxleX  = AxleData.r;
float rearAxleX   = AxleData.g;
float halfTrack   = max(AxleData.b, 45.0);
float tireHalfL   = max(AxleData.a, 16.0);
float tireHalfW   = max(TireSkirt.r, 10.0);
float skirtPad    = clamp(TireSkirt.g, 4.0, 22.0);
float wetDamp     = saturate(TireSkirt.b);
float wetBoost    = clamp(TireSkirt.a, 0.0, 0.30);

// 1) Tight underbody floorpan/splitter/diffuser occlusion core
float2 pCore = p - float2(coreCenterX, 0.0);
float2 coreHalf = float2(coreHalfL, coreHalfW);
float2 qc = abs(pCore) - (coreHalf - coreRad);
float dCore = length(max(qc, 0.0)) + min(max(qc.x, qc.y), 0.0) - coreRad;
float coreMask = 1.0 - smoothstep(-8.0, 14.0, dCore);
float coreAO = coreMask * 0.74;

// 2) Subtle hemispherical sky-occlusion skirt tucked under sills & splitter edge
float2 skirtHalf = coreHalf + float2(skirtPad * 0.65, skirtPad);
float skirtRad = coreRad + 6.0;
float2 qs = abs(pCore) - (skirtHalf - skirtRad);
float dSkirt = length(max(qs, 0.0)) + min(max(qs.x, qs.y), 0.0) - skirtRad;
float skirtAO = (1.0 - smoothstep(-6.0, 20.0, dSkirt)) * 0.16;

// 3) Four exact per-chassis tire contact patch crevices
float2 tFL = (p - float2(frontAxleX, -halfTrack)) / float2(tireHalfL, tireHalfW);
float2 tFR = (p - float2(frontAxleX,  halfTrack)) / float2(tireHalfL, tireHalfW);
float2 tRL = (p - float2(rearAxleX,  -halfTrack)) / float2(tireHalfL * 1.06, tireHalfW * 1.06);
float2 tRR = (p - float2(rearAxleX,   halfTrack)) / float2(tireHalfL * 1.06, tireHalfW * 1.06);

float dTire = min(min(length(tFL), length(tFR)), min(length(tRL), length(tRR)));
float tireCore = (1.0 - smoothstep(0.24, 0.88, dTire)) * 0.84;
float tireSkirt = (1.0 - smoothstep(0.50, 1.42, dTire)) * 0.20;

// Combine occlusions physically via complementary transmission: 1 - prod(1 - ao_i)
float trans = (1.0 - coreAO) * (1.0 - skirtAO) * (1.0 - tireCore) * (1.0 - tireSkirt);
float combined = 1.0 - trans;

// Smooth fade to zero near decal box boundary to prevent any hard rectangular clipping
float2 edge = smoothstep(0.0, 0.12, UV) * smoothstep(0.0, 0.12, 1.0 - UV);
float edgeMask = edge.x * edge.y;

float showMask = saturate(ShowMask);
float effWet = saturate(GlobalWet) * showMask * wetDamp;
float cavityMask = max(coreMask, 1.0 - smoothstep(0.30, 0.95, dTire));

// Preserve exact 0.58 baseline opacity in Showroom & Dry Clear; in Wet/HeavyRain boost inner
// cavity occlusion smoothly up to 0.80 so DBM_Translucent drives wet puddle roughness well
// above Epic MaxRoughnessToTraceClamp (0.36) and kills bright overcast sky bleed under cars.
float peakScale = 0.58 + wetBoost * effWet * cavityMask;
float outOpacity = saturate(combined * edgeMask * Strength * peakScale);

// GBuffer Roughness & Specular targets:
//   - Showroom (showMask=0): subtle 0.48 roughness / 0.26 specular (no matte cutout ring)
//   - Dry track (effWet=0):  0.84 roughness / 0.28 specular (matches dry SMA tarmac)
//   - Wet track (effWet=1):  0.94 roughness / 0.02 specular (kills sky puddle reflection under car)
float dryRough = lerp(0.48, 0.84, showMask);
float outRough = lerp(dryRough, 0.94, effWet);
float drySpec  = lerp(0.26, 0.28, showMask);
float outSpec  = lerp(drySpec, 0.02, effWet);

return float4(outOpacity, outRough, outSpec, effWet * cavityMask);
""", 4, UV=uv_ao, Strength=ao_strength, CoreBounds=core_bounds4, AxleData=axle_layout4,
        TireSkirt=tire_skirt4, GlobalWet=mpc_wet, ShowMask=mpc_show)

    op_mask = node("ComponentMask", -160, 0, r=True, g=False, b=False, a=False)
    wire(ao_eval, op_mask, "")
    output(op_mask, "OPACITY")

    rough_mask = node("ComponentMask", -160, 120, r=False, g=True, b=False, a=False)
    wire(ao_eval, rough_mask, "")
    output(rough_mask, "ROUGHNESS")

    spec_mask = node("ComponentMask", -160, 240, r=False, g=False, b=True, a=False)
    wire(ao_eval, spec_mask, "")
    output(spec_mask, "SPECULAR")
    save()

if CONTACT_AO_ONLY:
    build_contact_ao()
    u.log("[Visuals32A] CONTACT_AO_ONLY=1 complete (M_ContactAO updated cleanly).")
    sys.exit(0)

# Shared clear-coat surface used by trackside venue trim, architectural glass, and lights.
mat = material("M_Car")
mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_CLEAR_COAT)
paint = node("VectorParameter", -990,-320, parameter_name="Color", default_value=u.LinearColor(1,1,1,1))
tint = node("Multiply", -740, -80)
wire(paint,tint,"A")
wire(node("VertexColor",-990,0), tint, "B")
color = node("LinearInterpolate", -520, -180)
wire(paint,color,"A")
wire(tint,color,"B")
wire(scalar("VertexTint",0,-740,150), color,"Alpha")
rough_car = scalar("Roughness",.27,-540,40)
metal_car = scalar("Metallic",.35,-540,140)
spec_car = scalar("Specular",.5,-540,240)
coat_car = scalar("ClearCoat",0.,-540,340)
coat_rough_car = scalar("CoatRoughness",.04,-540,440)
glass_mullions = scalar("GlassMullions", 0., -740, 260)
wpos_car = node("WorldPosition", -990, 260)
# Optional architectural curtain-wall mullions & subtle pane ripple (enabled only when GlassMullions > 0).
mullion_data = custom(-520, 260, "Architectural curtain-wall mullions and pane ripple", """
if (Enable < 0.5) return float4(0.0, 0.0, 0.0, 0.0);
float uCoord = (Pos.x + Pos.y) / 180.0;
float vCoord = Pos.z / 290.0;
float2 cell = float2(uCoord, vCoord);
float2 f = abs(frac(cell) - 0.5);
float2 aa = max(fwidth(cell), 0.002);
float fadeU = 1.0 - smoothstep(0.06, 0.30, aa.x);
float fadeV = 1.0 - smoothstep(0.06, 0.30, aa.y);
float barX = (1.0 - smoothstep(0.014, 0.024 + aa.x, f.x)) * fadeU;
float barY = (1.0 - smoothstep(0.010, 0.019 + aa.y, f.y)) * fadeV;
float mullion = saturate(max(barX, barY));
float2 pid = floor(cell);
float h1 = frac(sin(dot(pid, float2(127.1, 311.7))) * 43758.5453) - 0.5;
float h2 = frac(sin(dot(pid, float2(269.5, 183.3))) * 43758.5453) - 0.5;
float ripple = sin(uCoord * 6.283185) * cos(vCoord * 6.283185) * 0.004;
float nx = (h1 * 0.018 + ripple) * (1.0 - mullion) * min(fadeU, fadeV);
float ny = (h2 * 0.016 - ripple) * (1.0 - mullion) * min(fadeU, fadeV);
return float4(mullion, h1 * 0.12 * (1.0 - mullion), nx, ny);
""", 4, Pos=wpos_car, Enable=glass_mullions)
output(custom(-260, -180, "Base color with optional glass mullions", """
float3 c = Col * (1.0 + M.y);
return lerp(c, float3(0.022, 0.025, 0.030), M.x * 0.85);
""", 3, Col=color, M=mullion_data), "BASE_COLOR")
output(custom(-260, 40, "Clamped surface roughness", "return clamp(lerp(R, 0.42, M.x), 0.035, 0.96);", 1, R=rough_car, M=mullion_data), "ROUGHNESS")
output(metal_car, "METALLIC")
output(spec_car, "SPECULAR")
output(custom(-260, 340, "Clear coat masked at mullions", "return C * (1.0 - M.x);", 1, C=coat_car, M=mullion_data), "CUSTOM_DATA0")
output(custom(-260, 440, "Clamped clear coat roughness", "return clamp(CR, 0.02, 0.5);", 1, CR=coat_rough_car), "CUSTOM_DATA1")
output(custom(-260, 260, "Architectural pane normal", "return normalize(float3(M.z, M.w, 1.0));", 3, M=mullion_data), "NORMAL")
emit = node("Multiply",-260,540)
wire(color,emit,"A")
wire(scalar("Glow",0,-540,560),emit,"B")
output(emit,"EMISSIVE_COLOR")
edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
save()

# Physically based translucent automotive glazing preserving the existing
# TintColorAndOpacity RGBA parameter interface used by ATourCarBody.
# Uses DefaultLit Surface Per-Pixel Lighting + Front-Layer Lumen reflections
# with crisp dielectric fresnel so sky/trees reflect cleanly while the cabin remains legible.
mat = material("M_Glazing")
mat.set_editor_property("two_sided", False)
mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
mat.set_editor_property("translucency_lighting_mode", u.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING)
mat.set_editor_property("allow_front_layer_translucency", True)
mat.set_editor_property("screen_space_reflections", True)
mat.set_editor_property("output_translucent_velocity", True)

tint_param = node("VectorParameter", -960, -260, parameter_name="TintColorAndOpacity",
                  default_value=u.LinearColor(0.036, 0.074, 0.12, 0.50))
cam_vec = node("CameraVectorWS", -960, 120)
normal_ws = node("VertexNormalWS", -960, 260)
glaze_wpos = node("WorldPosition", -1240, 440)
glaze_lpos = node(
    "TransformPosition", -960, 440,
    transform_source_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_WORLD,
    transform_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_LOCAL,
)
wire(glaze_wpos, glaze_lpos, "")
glaze_lnrm = node(
    "Transform", -960, 560,
    transform_source_type=u.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_WORLD,
    transform_type=u.MaterialVectorCoordTransform.TRANSFORM_LOCAL,
)
wire(normal_ws, glaze_lnrm, "")
glaze_wet = vwet.build_vehicle_wetness_node(mat, glaze_lpos, glaze_lnrm, normal_ws, is_glass=True, x=-560, y=500)

rough_param = scalar("Roughness", 0.010, -520, -40)
spec_param = scalar("Specular", 0.96, -520, 60)

# Deep, neutral-cool laminated glass substrate prevents milky washout at all sun angles.
base_dark = custom(-520, -280, "Dark laminated glass substrate",
                   "return saturate(Tint * float3(0.060, 0.075, 0.095));", 3, Tint=(tint_param, ""))
output(base_dark, "BASE_COLOR")
output(node("Constant", -520, -140, r=0.0), "METALLIC")
output(spec_param, "SPECULAR")
output(custom(-520, -30, "Clamped optical glass roughness + M2 wet streaks", """
float baseR = clamp(R, 0.004, 0.5);
if (Wet.w > 1e-4)
{
    float wetR = lerp(max(baseR, 0.052), 0.010, Wet.z);
    return lerp(baseR, wetR, Wet.w);
}
return baseR;
""", 1, R=rough_param, Wet=glaze_wet), "ROUGHNESS")

output(custom(-200, 420, "M2 SU7 glazing droplet & rivulet normal (0 change when dry)", """
if (Wet.w <= 1e-4) return float3(0.0, 0.0, 1.0);
return normalize(float3(Wet.x * 1.15, Wet.y * 1.15, 1.0));
""", 3, Wet=glaze_wet), "NORMAL")

# Refined Schlick-style fresnel opacity: side windows read as sleek tinted glass
# even near normal incidence while grazing windscreens lock onto bright sky/scenery reflections.
opacity_expr = custom(-520, 180, "Fresnel laminated glass opacity + M2 rain droplet beading", """
float ndv = saturate(dot(normalize(N), normalize(V)));
float fresnel = pow(1.0 - ndv, 2.8);
float normalTint = saturate(Alpha * 0.86);
float outOp = saturate(lerp(normalTint, 0.97, fresnel));
if (Wet.w > 1e-4)
{
    outOp = saturate(outOp + Wet.z * 0.065 * Wet.w);
}
return outOp;
""", 1, Alpha=(tint_param, "A"), N=normal_ws, V=cam_vec, Wet=glaze_wet)
output(opacity_expr, "OPACITY")
save()

build_contact_ao()

mat = material("M_Track")
pos = node("WorldPosition",-2390,0)
base = node("VertexColor",-1300,-490)
noise = u.load_asset("/Engine/EngineMaterials/Good64x64TilingNoiseHighFreq.Good64x64TilingNoiseHighFreq")
# Four non-aligned projections avoid obvious repetition along the main straight.
# Project Z into both texture axes so cut faces and vertical barriers retain detail.
for i,(period,angle,variation) in enumerate(((97.,.61,.28),(227.,-.42,.19),(768.,.21,.09),(3519.,1.16,.075))):
    import math
    x,y = -2070,i*450
    values=[]
    for j,vec in enumerate(((math.cos(angle),math.sin(angle),.4),(-math.sin(angle),math.cos(angle),.73))):
        axis=node("Constant3Vector",x-100,y+j*190,constant=u.LinearColor(*(s/period for s in vec),1))
        dot=node("DotProduct",x+130,y+j*190)
        wire(pos,dot,"A")
        wire(axis,dot,"B")
        values.append(dot)
    coord=node("AppendVector",x+320,y)
    wire(values[0],coord,"A")
    wire(values[1],coord,"B")
    tex=node("TextureSample",x+550,y,texture=noise)
    tex.set_editor_property("sampler_type", u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
    wire(coord,tex,"UVs")
    grain=node("LinearInterpolate",x+840,y,const_a=1.-variation,const_b=1.+variation)
    wire(tex,grain,"Alpha","R")
    mul=node("Multiply",-940+i*192,-210)
    wire(base,mul,"A")
    wire(grain,mul,"B")
    if i==1:
        rough=node("LinearInterpolate",-410,210,const_a=.62,const_b=.74)
        wire(tex,rough,"Alpha","R")
        output(rough,"ROUGHNESS")
    base=mul
output(base,"BASE_COLOR")
output(node("Constant",-410,340,r=.44),"SPECULAR")
save()

# Dynamic tire skidmark ribbon material (Item 204 / Visuals 3.1B Lit Shadow & Wet-Sheen Upgrade).
# Translucent DefaultLit (TLM_SURFACE) dark-rubber / dirt-track ribbon driven by VertexColor RGBA:
# - RGB: physical surface tint (jet-black carbon rubber on asphalt vs warm tan gravel/grass track-out)
# - A:   physical slip-power / T_flash opacity
# - UV0.x: [0..1] lateral across tire tread for soft feathered edges (never hard razor strips)
# - UV0.y: cumulative distance (m) for subtle longitudinal tire-grain / rib texture
# - UV1.x: monotonic ring-buffer quad serial for zero-CPU oldest-10% tail fade
# - UV1.y: lateral drift-smear factor [0..1] (0 = longitudinal striations, 1 = wide smeared drift band)
# Visuals 3.1B: MSM_DEFAULT_LIT + TLM_SURFACE grounds skidmarks into directional shadows and bridges,
# couples roughness/specular live to MPC_TourWeather.GlobalWetness, and preserves strict Item 164
# anti-ghosting & RT-pool neutrality (output_translucent_velocity=False, no SSR, no FrontLayer).
mat = material("M_DynamicSkidmark")
mat.set_editor_property("two_sided", False)
mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
mat.set_editor_property("translucency_lighting_mode", u.TranslucencyLightingMode.TLM_SURFACE)
mat.set_editor_property("allow_front_layer_translucency", False)
mat.set_editor_property("screen_space_reflections", False)
mat.set_editor_property("output_translucent_velocity", False)

skid_vc = node("VertexColor", -1040, -260)
skid_uv0 = node("TextureCoordinate", -1040, -60, coordinate_index=0)
skid_uv1 = node("TextureCoordinate", -1040, 120, coordinate_index=1)
skid_head = scalar("RingHeadSerial", 0.0, -1040, 280)
skid_cap = scalar("RingCapacity", 4096.0, -1040, 380)
skid_fade = scalar("RingFadeQuads", 410.0, -1040, 480)
skid_exposure = scalar("SurfaceExposure", 1.0, -1040, -400)
weather_mpc = u.EditorAssetLibrary.load_asset("/Game/Rendering/MPC_TourWeather")
assert weather_mpc, "Missing /Game/Rendering/MPC_TourWeather (run CreateWeatherAssets.py first)"
skid_wet = node("CollectionParameter", -1040, 600, collection=weather_mpc, parameter_name="GlobalWetness")
skid_showroom = node("CollectionParameter", -1040, 720, collection=weather_mpc, parameter_name="ShowroomMask")

skid_color = custom(-520, -260, "Visuals 3.1B Lit shadow & wet-aware skidmark rubber/dirt albedo", """
float2 c = floor(float2(UV0.x * 18.0, UV0.y * 42.0));
float h = frac(sin(dot(c, float2(127.1, 311.7))) * 43758.5453);
float grain = 0.88 + 0.12 * h;
float wet = saturate(GlobalWet) * saturate(Showroom);
// Wet rubber & damp dirt darken subtly as water fills asphalt micro-pores
float wetDark = lerp(1.0, 0.65, wet);
return saturate(Col * grain * Exposure * wetDark);
""", 3, Col=(skid_vc, ""), UV0=skid_uv0, Exposure=skid_exposure, GlobalWet=skid_wet, Showroom=skid_showroom)
output(skid_color, "BASE_COLOR")

skid_rough = custom(-520, -120, "Visuals 3.1B Wetness-coupled skidmark roughness (matte dry rubber -> glossy wet film)", """
float wet = saturate(GlobalWet) * saturate(Showroom);
// Gravel/grass dirt track-out has higher albedo than carbon-black rubber (0.005)
float luma = dot(Col, float3(0.299, 0.587, 0.114));
float dirtMask = smoothstep(0.03, 0.10, luma);
float dryR = lerp(0.76, 0.88, dirtMask);
float wetR = lerp(0.14, 0.34, dirtMask);
return clamp(lerp(dryR, wetR, wet), 0.10, 0.94);
""", 1, Col=(skid_vc, ""), GlobalWet=skid_wet, Showroom=skid_showroom)
output(skid_rough, "ROUGHNESS")

skid_spec = custom(-520, -10, "Visuals 3.1B Wetness-coupled skidmark dielectric specular", """
float wet = saturate(GlobalWet) * saturate(Showroom);
return lerp(0.32, 0.64, wet);
""", 1, GlobalWet=skid_wet, Showroom=skid_showroom)
output(skid_spec, "SPECULAR")
output(node("Constant", -520, -340, r=0.0), "METALLIC")

skid_opacity = custom(-520, 120, "Dynamic skidmark lateral feather, tread grain, and ring tail fade", """
// Soft lateral feathering across UV0.x so ribbon edges blend seamlessly into asphalt
float edge = smoothstep(0.0, 0.12, UV0.x) * smoothstep(0.0, 0.12, 1.0 - UV0.x);

// Subtle racing tire shoulder load bias + strictly longitudinal tread ribs (zero diagonal banding)
float xCentered = (UV0.x - 0.5) * 2.0;
float shoulderBias = 0.93 + 0.07 * (xCentered * xCentered);
float fineRib = 0.92 + 0.08 * cos(UV0.x * 25.132741);

// Isotropic hash value-noise asphalt pore breakup (~1.5-2 cm aggregate scale, zero periodic waves)
float2 cell = float2(UV0.x * 22.0, UV0.y * 52.0);
float2 fi = floor(cell);
float2 ff = frac(cell);
ff = ff * ff * (3.0 - 2.0 * ff);
float h00 = frac(sin(dot(fi + float2(0.0, 0.0), float2(127.1, 311.7))) * 43758.5453);
float h10 = frac(sin(dot(fi + float2(1.0, 0.0), float2(127.1, 311.7))) * 43758.5453);
float h01 = frac(sin(dot(fi + float2(0.0, 1.0), float2(127.1, 311.7))) * 43758.5453);
float h11 = frac(sin(dot(fi + float2(1.0, 1.0), float2(127.1, 311.7))) * 43758.5453);
float n = lerp(lerp(h00, h10, ff.x), lerp(h01, h11, ff.x), ff.y);
float asphaltGrain = 0.90 + 0.10 * n;

float lockupPattern = shoulderBias * fineRib * asphaltGrain;
float driftPattern = (0.93 + 0.07 * asphaltGrain) * (0.95 + 0.05 * shoulderBias);
float pattern = lerp(lockupPattern, driftPattern, saturate(UV1.y));

// Zero-CPU ring-buffer tail fade across the oldest RingFadeQuads segments
float age = HeadSerial - UV1.x;
float tailFade = (HeadSerial > 0.5 && age >= 0.0)
    ? saturate((Capacity - age) / max(FadeQuads, 1.0))
    : 1.0;

// Restrained wet attenuation so wet lit rubber ribbons integrate naturally with damp asphalt reflections
float wetDamp = lerp(1.0, 0.68, saturate(GlobalWet) * saturate(Showroom));

return saturate(Alpha * edge * pattern * tailFade * wetDamp);
""", 1, Alpha=(skid_vc, "A"), UV0=skid_uv0, UV1=skid_uv1,
    HeadSerial=skid_head, Capacity=skid_cap, FadeQuads=skid_fade,
    GlobalWet=skid_wet, Showroom=skid_showroom)
output(skid_opacity, "OPACITY")
save()

# Visuals 3.1B: Single-draw-call dry-track titanium undertray bottoming sparks material.
# Additive Unlit velocity-aligned spark streaks (UV0.x = 0 tail -> 1 hot incandescent tip,
# UV0.y = [0..1] streak cross-width, UV1.x = normalized age [0..1], VC.rgb = HDR color, VC.a = intensity).
# Zero RT pool overhead, output_translucent_velocity=False, no SSR, no FrontLayer.
mat = material("M_UndertraySparks")
mat.set_editor_property("two_sided", True)
mat.set_editor_property("blend_mode", u.BlendMode.BLEND_ADDITIVE)
mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
mat.set_editor_property("allow_front_layer_translucency", False)
mat.set_editor_property("screen_space_reflections", False)
mat.set_editor_property("output_translucent_velocity", False)

sp_vc = node("VertexColor", -960, -200)
sp_uv0 = node("TextureCoordinate", -960, 0, coordinate_index=0)
sp_uv1 = node("TextureCoordinate", -960, 140, coordinate_index=1)
sp_show = node("CollectionParameter", -960, 280, collection=weather_mpc, parameter_name="ShowroomMask")

sp_emissive = custom(-420, -60, "Visuals 3.1B Titanium skid-block incandescent white-gold -> amber spark streak", """
float show = saturate(Showroom);
if (show <= 1e-4) return float3(0.0, 0.0, 0.0);
// UV0.x: 0 = cooling trailing tail, 1 = incandescent titanium spark head
// UV0.y: 0.5 = streak centerline
float vDist = abs(UV0.y - 0.5) * 2.0;
float coreW = pow(saturate(1.0 - vDist), 2.6);
float axialProfile = smoothstep(0.0, 0.25, UV0.x) * (1.0 - smoothstep(0.86, 1.0, UV0.x));
float headHot = pow(saturate(UV0.x), 2.2) * (1.0 - smoothstep(0.88, 1.0, UV0.x));
float age = saturate(UV1.x);
// Titanium oxidation blackbody ramp: incandescent white-gold tip -> bright amber-orange tail
float3 whiteGold = float3(1.00, 0.88, 0.52);
float3 hotAmber  = float3(1.00, 0.36, 0.03);
float3 coolEmber = float3(0.95, 0.14, 0.01);
float3 bodyCol = lerp(lerp(hotAmber, whiteGold, headHot * (1.0 - 0.65 * age)), coolEmber, age * 0.85);
float rad = lerp(2.2, 11.5, headHot * (1.0 - 0.55 * age)) * Alpha * coreW * axialProfile * show;
return Col * bodyCol * rad;
""", 3, Col=(sp_vc, ""), Alpha=(sp_vc, "A"), UV0=sp_uv0, UV1=sp_uv1, Showroom=sp_show)
output(sp_emissive, "EMISSIVE_COLOR")
save()

# Single-draw-call tire smoke, gravel dust, and grass mist billboard material
# (Visuals 3.0 Wave 4: upgraded from MSM_UNLIT to MSM_DEFAULT_LIT + TLM_VOLUMETRIC_PER_VERTEX_DIRECTIONAL
# with 2-tap T_TireWetSpray_NoiseLUT lookup and MPC_TourWeather Henyey-Greenstein headlight forward scatter).
# Preserves Item 164 anti-ghosting: output_translucent_velocity=False, no SSR, no FrontLayer, soft DepthFade.
mat = material("M_TireSmokePlume")
mat.set_editor_property("two_sided", True)
mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
mat.set_editor_property(
    "translucency_lighting_mode",
    u.TranslucencyLightingMode.TLM_VOLUMETRIC_PER_VERTEX_DIRECTIONAL,
)
mat.set_editor_property("allow_front_layer_translucency", False)
mat.set_editor_property("screen_space_reflections", False)
mat.set_editor_property("output_translucent_velocity", False)

smoke_noise_lut = assets.load_asset("/Game/Rendering/T_TireWetSpray_NoiseLUT")
assert smoke_noise_lut, "Missing /Game/Rendering/T_TireWetSpray_NoiseLUT; run CreateWeatherAssets.py first"

smoke_vc = node("VertexColor", -1120, -320)
smoke_uv0 = node("TextureCoordinate", -1120, -80, coordinate_index=0)
smoke_uv1 = node("TextureCoordinate", -1120, 100, coordinate_index=1)
smoke_sun_dir = node("VectorParameter", -1120, -520, parameter_name="SunDirection",
                     default_value=u.LinearColor(0.45, -0.35, 0.82, 0.0))
smoke_sun_col = node("VectorParameter", -1120, -680, parameter_name="SunColor",
                     default_value=u.LinearColor(1.0, 0.96, 0.88, 1.0))
smoke_sky_col = node("VectorParameter", -1120, -840, parameter_name="SkyAmbientColor",
                     default_value=u.LinearColor(0.42, 0.50, 0.62, 1.0))
smoke_head_pos = node("CollectionParameter", -1120, -1000, collection=weather_mpc, parameter_name="FocusHeadlightPos")
smoke_head_dir = node("CollectionParameter", -1120, -1140, collection=weather_mpc, parameter_name="FocusHeadlightDir")
smoke_wpos = node("WorldPosition", -1120, -1280)
smoke_cpos = node("CameraPositionWS", -1120, -1420)
smoke_depth_dist = scalar("DepthFadeDistance", 42.0, -1120, 320)
smoke_lut_tex = node(
    "TextureObjectParameter",
    -1120,
    460,
    texture=smoke_noise_lut,
    parameter_name="SmokeNoiseLUT",
    sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
)

smoke_base = custom(-520, -620, "Wave 4 lit volumetric smoke/dust diffuse albedo", """
float2 p = (UV0 - 0.5) * 2.0;
float seed = UV1.x;
float age = saturate(UV1.y);
float2 lutUv = UV0 * 0.78 + float2(seed * 1.43 + age * 0.14, seed * 0.89 - age * 0.11);
float4 nS = Texture2DSampleLevel(NoiseLut, NoiseLutSampler, lutUv, 0.0);
float wisp = ((nS.r * 0.60 + nS.b * 0.40) - 0.5) * 2.0;
float selfOcc = lerp(0.74, 1.02, saturate(0.52 - p.y * 0.35 + wisp * 0.20));
return saturate(Col * selfOcc * 0.62);
""", 3, Col=(smoke_vc, ""), UV0=smoke_uv0, UV1=smoke_uv1, NoiseLut=smoke_lut_tex)
output(smoke_base, "BASE_COLOR")
output(node("Constant", -520, -480, r=0.92), "ROUGHNESS")

smoke_emissive = custom(-520, -320, "Wave 4 headlight forward scatter + subtle sky fill on tire smoke", """
float2 p = (UV0 - 0.5) * 2.0;
float seed = UV1.x;
float age = saturate(UV1.y);
float2 lutUv = UV0 * 0.78 + float2(seed * 1.43 + age * 0.14, seed * 0.89 - age * 0.11);
float4 nS = Texture2DSampleLevel(NoiseLut, NoiseLutSampler, lutUv, 0.0);
float turb = 0.82 + 0.36 * saturate(nS.r * 0.6 + nS.b * 0.4);
// Subtle shadowed sky ambient floor (preserves directional VSM shadow darkening under bridges/canopies)
float3 ambient = Col * SkyCol.rgb * 0.12 * turb;
// Physical Henyey-Greenstein (g = 0.65) headlamp beam scatter through lockup/drift smoke at Dusk/Rain
float3 headScatter = float3(0.0, 0.0, 0.0);
float headStrength = saturate(HeadPos.w);
if (headStrength > 1e-3)
{
    float3 toPuff = WPos - HeadPos.xyz;
    float distCm = length(toPuff);
    float maxRange = max(HeadDir.w, 1200.0);
    if (distCm > 80.0 && distCm < maxRange)
    {
        float3 lightDir = toPuff / max(distCm, 1.0);
        float3 beamAxis = normalize(HeadDir.xyz + float3(1e-5, 0.0, 0.0));
        float coneMask = smoothstep(0.8090, 0.9659, dot(lightDir, beamAxis));
        float rangeTrans = exp(-distCm * 0.00052) * smoothstep(80.0, 300.0, distCm) * (1.0 - smoothstep(maxRange * 0.72, maxRange, distCm));
        float3 viewDir = normalize(WPos - CamPos);
        float cosTheta = dot(viewDir, lightDir);
        const float g = 0.65;
        float denom = max(1.0 + g * g - 2.0 * g * cosTheta, 0.10);
        float hgPhase = (1.0 - g * g) / (4.0 * 3.14159265 * pow(denom, 1.5));
        float phaseGain = clamp(hgPhase * 1.45, 0.18, 1.35);
        headScatter = Col * float3(0.92, 0.95, 1.00) * (headStrength * coneMask * rangeTrans * phaseGain * turb * 0.28);
    }
}
// Keep SunDir/SunCol referenced so dynamic MID updates remain valid without stripping parameters
float sunTouch = saturate(dot(normalize(SunDir.xyz + float3(0.0, 0.0, 1e-4)), float3(0.0, 0.0, 1.0))) * 0.02;
return ambient + headScatter + Col * SunCol.rgb * sunTouch;
""", 3, Col=(smoke_vc, ""), UV0=smoke_uv0, UV1=smoke_uv1, SunDir=(smoke_sun_dir, ""),
    SunCol=(smoke_sun_col, ""), SkyCol=(smoke_sky_col, ""), HeadPos=(smoke_head_pos, ""),
    HeadDir=(smoke_head_dir, ""), WPos=smoke_wpos, CamPos=smoke_cpos, NoiseLut=smoke_lut_tex)
output(smoke_emissive, "EMISSIVE_COLOR")

smoke_shape = custom(-560, 40, "Wave 4 2-tap LUT organic domain-warped wispy smoke silhouette", """
float2 p = (UV0 - 0.5) * 2.0;
float quadSafe = 1.0 - smoothstep(0.76, 0.98, length(p));
if (quadSafe <= 1e-4) return 0.0;
float age = saturate(UV1.y);
float seed = UV1.x;
float ang = seed * 6.2831853 + age * 0.85;
float sa, ca;
sincos(ang, sa, ca);
float2 rp = float2(p.x * ca - p.y * sa, p.x * sa + p.y * ca);
float2 seedOff = float2(seed * 1.73, seed * 2.41);

float2 warpUv = rp * 0.46 + seedOff + float2(age * 0.16, -age * 0.14);
float4 nWarp = Texture2DSampleLevel(NoiseLut, NoiseLutSampler, warpUv, 0.0);
float2 wp = rp + (nWarp.rg * 2.0 - 1.0) * (0.24 + 0.18 * age);
float2 aniso = float2(wp.x * 0.92, wp.y * 1.12);
float r = length(aniso);

float2 fbmUv = wp * 0.56 + seedOff * 1.19 + float2(age * 0.12, -age * 0.10);
float4 nFbm = Texture2DSampleLevel(NoiseLut, NoiseLutSampler, fbmUv, 0.0);
float fbm = (nFbm.r * 0.50 + nFbm.b * 0.34 + nFbm.a * 0.16) * 2.0 - 1.0;

float radialDist = r + fbm * (0.28 + 0.18 * age);
float body = 1.0 - smoothstep(0.10, 0.88, radialDist);
float wisp = saturate(0.58 + 0.42 * fbm);
float ageErode = lerp(0.88, 0.62, age);
float softCloud = pow(saturate(body), 1.45) * lerp(ageErode, 1.0, wisp) * quadSafe;
return saturate(Alpha * softCloud);
""", 1, Alpha=(smoke_vc, "A"), UV0=smoke_uv0, UV1=smoke_uv1, NoiseLut=smoke_lut_tex)

smoke_depth_fade = node("DepthFade", -260, 180, fade_distance_default=42.0)
wire(smoke_shape, smoke_depth_fade, "Opacity")
wire(smoke_depth_dist, smoke_depth_fade, "FadeDistance")
output(smoke_depth_fade, "OPACITY")
save()

# ==============================================================================
# M_TourRainStreaks — Item 446 Option A Zero-Seam 1-DC 3-Shell GPU Toroidal Rain Curtain
#   Fixes Wave 2A fatal VC.a HLSL compile bug (splits VertexColor RGB and A pins cleanly)
#   and fixes CamVel * Time wrap-jitter bug (wraps by world-space fall+wind only; CamVel
#   exclusively tilts & stretches streaks). Adds 4K anti-TSR minimum pixel width floor
#   and forward headlight-cone Mie scattering boost.
#   Item 164 hygiene: MSM_UNLIT, output_translucent_velocity=False, no SSR, no FrontLayer.
# ==============================================================================
mat = material("M_TourRainStreaks")
mat.set_editor_property("two_sided", True)
mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
mat.set_editor_property("allow_front_layer_translucency", False)
mat.set_editor_property("screen_space_reflections", False)
mat.set_editor_property("output_translucent_velocity", False)

r_rain = node("CollectionParameter", -1140, -540, collection=weather_mpc, parameter_name="RainIntensity")
r_time = node("CollectionParameter", -1140, -420, collection=weather_mpc, parameter_name="WeatherTime")
r_fov = node("CollectionParameter", -1140, -300, collection=weather_mpc, parameter_name="CameraFovScale")
r_show = node("CollectionParameter", -1140, -180, collection=weather_mpc, parameter_name="ShowroomMask")
r_hboost = node("CollectionParameter", -1140, -60, collection=weather_mpc, parameter_name="HeadlightBoost")
r_wind = node("CollectionParameter", -1140, 60, collection=weather_mpc, parameter_name="WindAndCamVel")
r_cvel = node("CollectionParameter", -1140, 180, collection=weather_mpc, parameter_name="CamWorldVel")
r_sky = node("CollectionParameter", -1140, 300, collection=weather_mpc, parameter_name="SunAndSkyTint")
r_uv0 = node("TextureCoordinate", -1140, 440, coordinate_index=0)
r_uv1 = node("TextureCoordinate", -1140, 560, coordinate_index=1)
r_vc = node("VertexColor", -1140, 680)
r_wpos = node("WorldPosition", -1140, 820)
r_cpos = node("CameraPositionWS", -1140, 940)
r_head_pos = node("VectorParameter", -1140, 1060, parameter_name="FocusHeadlightPos",
                  default_value=u.LinearColor(0.0, 0.0, -50000.0, 0.0))
r_head_dir = node("VectorParameter", -1140, 1180, parameter_name="FocusHeadlightDir",
                  default_value=u.LinearColor(1.0, 0.0, 0.0, 5200.0))
r_near_box = scalar("NearBoxSizeCm", 1100.0, -1140, 1300)
r_mid_box = scalar("MidBoxSizeCm", 2400.0, -1140, 1400)
r_far_box = scalar("FarBoxSizeCm", 4800.0, -1140, 1500)
r_fall_spd = scalar("FallSpeedCmPerSec", 1180.0, -1140, 1600)

r_wpo = custom(-460, 520, "Zero-seam 3-shell GPU toroidal rain streak WPO (no CamVel*Time jitter, 4K anti-TSR width)", """
float active = saturate(RainInt) * saturate(Showroom);
if (active <= 1e-4) return float3(0.0, 0.0, -50000.0);

// 3 nested toroidal shells encoded in VC_RGB.r: 0.0 = Near, 0.5 = Mid, 1.0 = Far.
float layer = saturate(VC_RGB.r);
float boxNearMid = lerp(NearBox, MidBox, saturate(layer * 2.0));
float box = max(lerp(boxNearMid, FarBox, saturate((layer - 0.5) * 2.0)), 400.0);
float speedScale = max(VC_RGB.g, 0.5);

// Constant world-space fall + wind velocity drives smooth toroidal wrap with ZERO accel/brake teleport jitter!
float3 fallWindVel = float3(WindCam.x * 100.0, WindCam.y * 100.0, -FallSpeed * speedScale);
float3 shifted = WPos - CamPos + fallWindVel * Time;
float3 wrapped = frac(shifted / box) * box - 0.5 * box;
float3 quadCenter = CamPos + wrapped;

// Relative velocity (including -CamVel) ONLY controls aerodynamic streak tilt & speed stretch.
float3 relVel = fallWindVel - CamVel.xyz * 100.0;
float relSpeed = max(length(relVel), 100.0);
float3 streakDir = relVel / relSpeed;

// Camera-facing width axis perpendicular to velocity-stretched streak axis.
float3 toCam = CamPos - quadCenter;
float dist = max(length(toCam), 1.0);
float3 viewDir = toCam / dist;
float3 sideAxis = cross(streakDir, viewDir);
float sideLen = length(sideAxis);
sideAxis = (sideLen > 1e-4) ? (sideAxis / sideLen) : float3(1.0, 0.0, 0.0);

// Soft optically scaled rain needles with 4K anti-TSR minimum pixel floor.
float fovWidth = lerp(0.68, 1.0, saturate(FovScale));
float speedStretch = clamp(relSpeed / 1180.0, 0.85, 2.35);
float minPixelHalfW = dist * 0.00044 * fovWidth;
float halfW = max(UV1.x * fovWidth, minPixelHalfW);
float halfL = max(UV1.y, 12.0) * speedStretch;
float sx = (UV0.x - 0.5) * 2.0;
float sy = (UV0.y - 0.5) * 2.0;
float3 cornerPos = quadCenter + sideAxis * (sx * halfW) + streakDir * (sy * halfL);
return cornerPos - WPos;
""", 3, RainInt=r_rain, Showroom=r_show, VC_RGB=(r_vc, ""), NearBox=r_near_box, MidBox=r_mid_box, FarBox=r_far_box,
    FallSpeed=r_fall_spd, WindCam=(r_wind, ""), CamVel=(r_cvel, ""), WPos=r_wpos, CamPos=r_cpos,
    Time=r_time, FovScale=r_fov, UV0=r_uv0, UV1=r_uv1)
output(r_wpo, "WORLD_POSITION_OFFSET")

r_emissive = custom(-460, -180, "M6 World-space headlight-cone Mie scatter + storm sky lighting on rain streaks", """
float3 baseTint = max(SunSky.rgb, float3(0.28, 0.32, 0.38));
float3 toStreak = WPos - CamPos;
float viewDist = max(length(toStreak), 1.0);
float3 viewDir = toStreak / viewDist;
// Upper-sky & horizon scattering response (brighter glints against dark lower track, softer near zenith)
float skyScatter = lerp(1.18, 0.86, saturate(viewDir.z * 1.4 + 0.3));
// Subtle per-drop internal specular bead variation along streak length
float glintProfile = 0.78 + 0.44 * sin(UV0.y * 3.14159265) * (0.7 + 0.3 * VC_RGB.b);
float3 rainRad = baseTint * lerp(0.82, 1.28, saturate(RainInt)) * skyScatter * glintProfile;

// M6 Real 3D World-Space Focus-Car Headlight Cone Mie Forward-Scattering (replaces static ScreenUV ellipse!)
float headEnable = saturate(HeadEnable) * saturate((HeadBoost - 1.0) * 0.85);
float3 ledScatter = float3(0.0, 0.0, 0.0);
if (headEnable > 0.01)
{
    float3 fwd = normalize(HeadDir + float3(1e-4, 0.0, 0.0));
    float coneReach = max(HeadReach, 2400.0);
    float3 delta = WPos - HeadPos;
    float along = dot(delta, fwd);
    if (along > 120.0 && along < coneReach)
    {
        float3 perp = delta - fwd * along;
        // Asymmetric GT3 beam envelope: wider horizontally, tighter vertically above cutoff
        float horizSpread = 110.0 + along * 0.44;
        float vertSpread = 85.0 + along * 0.24;
        float lateralSq = (perp.x * perp.x + perp.y * perp.y) / max(horizSpread * horizSpread, 1.0);
        float verticalBias = max(perp.z + along * 0.04, 0.0) * 1.6 + min(perp.z + along * 0.04, 0.0) * 0.7;
        float vertSq = (verticalBias * verticalBias) / max(vertSpread * vertSpread, 1.0);
        float radialCone = exp(-(lateralSq + vertSq) * 2.2);
        float distAtten = smoothstep(120.0, 480.0, along) * pow(1.0 - saturate(along / coneReach), 1.55);
        // Stronger forward Mie scatter when raindrop lies in front of camera looking into beam
        float miePhase = 0.55 + 0.45 * saturate(dot(viewDir, fwd) * 0.5 + 0.5);
        ledScatter = float3(1.12, 1.18, 1.28) * (radialCone * distAtten * miePhase * headEnable * 1.35);
    }
}
return (rainRad + ledScatter) * saturate(Showroom);
""", 3, SunSky=(r_sky, ""), RainInt=r_rain, Showroom=r_show, WPos=r_wpos, CamPos=r_cpos,
    UV0=r_uv0, VC_RGB=(r_vc, ""), HeadPos=(r_head_pos, ""), HeadEnable=(r_head_pos, "A"),
    HeadDir=(r_head_dir, ""), HeadReach=(r_head_dir, "A"), HeadBoost=r_hboost)
output(r_emissive, "EMISSIVE_COLOR")

r_opacity = custom(-460, 100, "Soft atmospheric rain streak alpha with near-lens fade & telephoto FOV attenuation", """
float active = saturate(RainInt) * saturate(Showroom);
if (active <= 1e-4) return 0.0;
// Soft fade inside 1.8..4.5 m from camera lens so ultra-close drops never turn into harsh foreground bars.
float distCm = length(WPos - CamPos);
float nearFade = smoothstep(180.0, 450.0, distCm);
float uEdge = 1.0 - smoothstep(0.0, 0.50, abs(UV0.x - 0.5));
uEdge = pow(saturate(uEdge), 2.15);
float vEdge = smoothstep(0.0, 0.26, UV0.y) * (1.0 - smoothstep(0.70, 1.0, UV0.y));
// Attenuate outer/mid shells gracefully on 24 deg telephoto TV cameras.
float layer = saturate(VC_RGB.r);
float fovAtten = lerp(clamp(FovScale, 0.48, 1.0), clamp(FovScale * FovScale, 0.22, 1.0), layer);
float perStreak = max(VC_A, 0.35);
float rainAlpha = lerp(0.12, 0.26, saturate(RainInt));
return saturate(active * nearFade * uEdge * vEdge * fovAtten * perStreak * rainAlpha);
""", 1, RainInt=r_rain, Showroom=r_show, WPos=r_wpos, CamPos=r_cpos, UV0=r_uv0, FovScale=r_fov, VC_RGB=(r_vc, ""), VC_A=(r_vc, "A"))
output(r_opacity, "OPACITY")
save()

# Build M_HeadlightHalo via shared helper.
build_headlight_halo()
