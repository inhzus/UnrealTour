"""Import Porsche 911 GT3 R (992) PBR textures and build UE 5.9 materials.

Run headless with UE 5.9 Python commandlet (NO foreground window popup):
  UnrealEditor-Cmd.exe UnrealTour.uproject -run=pythonscript \
      -script=Tools/Vehicle/CreatePorsche992GT3RMaterials.py \
      -NullRHI -nosound -unattended -nosplash -nop4

Creates under /Game/Vehicle/Porsche992GT3R:
  * T_Porsche992GT3R_<Material>_<Map> (20 PBR textures incl. front DRL & rear brake emissives)
  * M_Porsche992GT3R_Body       masked clear-coat PBR (BODY livery + dynamic Repaint mask)
  * M_Porsche992GT3R_Coachwork  opaque PBR with MinRoughness floor (TIRE, WHEEL)
  * M_Porsche992GT3R_Chassis    masked PBR for alpha-cutout grilles & window net (CHASSIS, INTERIOR)
  * M_Porsche992GT3R_Glass      translucent Fresnel PBR with output_translucent_velocity=True (Item 164)
  * MI_Porsche992GT3R_*         7 material instances matching the UnrealTour GT3 slot contract
"""
from pathlib import Path
import os
import sys
import unreal as u

sys.path.insert(0, str(Path(__file__).resolve().parent))
import VehicleGlassReflectionHelper as vglass
import VehicleWetnessHelper as vwet

ROOT = Path(__file__).resolve().parents[2]
TEX_DIR = ROOT / "Saved" / "Porsche992GT3R" / "textures_ue"
DEST = "/Game/Vehicle/Porsche992GT3R"

TEXTURES = [
    ("BODY", "BaseColor", "color"),
    ("BODY", "MetallicRoughness", "masks"),
    ("BODY", "Normal", "normal"),
    ("CHASSIS", "BaseColor", "color"),
    ("CHASSIS", "MetallicRoughness", "masks"),
    ("CHASSIS", "Normal", "normal"),
    ("GLASS", "BaseColor", "color"),
    ("GLASS", "Emissive", "emissive"),
    ("BRAKELIGHT", "Emissive", "emissive"),
    ("GLASS", "MetallicRoughness", "masks"),
    ("GLASS", "Normal", "normal"),
    ("INTERIOR", "BaseColor", "color"),
    ("INTERIOR", "MetallicRoughness", "masks"),
    ("INTERIOR", "Normal", "normal"),
    ("TIRE", "BaseColor", "color"),
    ("TIRE", "MetallicRoughness", "masks"),
    ("TIRE", "Normal", "normal"),
    ("WHEEL", "BaseColor", "color"),
    ("WHEEL", "MetallicRoughness", "masks"),
    ("WHEEL", "Normal", "normal"),
]

asset_tools = u.AssetToolsHelpers.get_asset_tools()
assets = u.EditorAssetLibrary
lib = u.MaterialEditingLibrary


def tex_path(material, map_name):
    return f"{DEST}/T_Porsche992GT3R_{material}_{map_name}"


def import_textures():
    out = {}
    selective = os.getenv("P992_SELECTIVE_TEXTURES") == "1"
    for material, map_name, kind in TEXTURES:
        src = TEX_DIR / f"T_Porsche992GT3R_{material}_{map_name}.png"
        dest_name = f"T_Porsche992GT3R_{material}_{map_name}"
        path = f"{DEST}/{dest_name}"
        if selective and not src.is_file():
            tex = assets.load_asset(path)
            assert tex is not None, f"Missing existing texture {path}"
            out[(material, map_name)] = tex
            continue
        assert src.is_file(), f"Missing prepared texture {src}; run PreparePorsche992GT3RTextures.py"
        task = u.AssetImportTask()
        task.set_editor_property("filename", str(src))
        task.set_editor_property("destination_path", DEST)
        task.set_editor_property("destination_name", dest_name)
        task.set_editor_property("replace_existing", True)
        task.set_editor_property("automated", True)
        task.set_editor_property("save", False)
        asset_tools.import_asset_tasks([task])
        tex = assets.load_asset(path)
        assert tex is not None, f"Failed to import {src}"
        if kind == "normal":
            tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_NORMALMAP)
            tex.set_editor_property("srgb", False)
            tex.set_editor_property("flip_green_channel", True)
        elif kind == "masks":
            tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_MASKS)
            tex.set_editor_property("srgb", False)
            tex.set_editor_property("flip_green_channel", False)
        else:
            tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_DEFAULT)
            tex.set_editor_property("srgb", True)
            tex.set_editor_property("flip_green_channel", False)
        assert assets.save_loaded_asset(tex, False), f"Failed saving {path}"
        out[(material, map_name)] = tex
        u.log(
            f"[CreatePorsche992GT3RMaterials] texture {path} "
            f"{tex.blueprint_get_size_x()}x{tex.blueprint_get_size_y()} srgb={tex.get_editor_property('srgb')}"
        )
    return out


def expression(mat, kind, x, y, **kwargs):
    node = lib.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for name, value in kwargs.items():
        node.set_editor_property(name, value)
    return node


def wire(a, b, pin, out=""):
    assert lib.connect_material_expressions(a, out, b, pin), f"wire {a.get_name()}->{b.get_name()}:{pin}"
    return b


def output(node, slot, pin=""):
    assert lib.connect_material_property(node, pin, getattr(u.MaterialProperty, "MP_" + slot)), slot


def get_material(name):
    path = f"{DEST}/{name}"
    if assets.does_asset_exist(path):
        mat = assets.load_asset(path)
    else:
        mat = asset_tools.create_asset(name, DEST, u.Material, u.MaterialFactoryNew())
    lib.delete_all_material_expressions(mat)
    return mat


def tex_param(mat, name, texture, sampler, x, y):
    uv = expression(mat, "TextureCoordinate", x - 320, y, coordinate_index=0)
    node = expression(
        mat, "TextureSampleParameter2D", x, y,
        parameter_name=name, sampler_type=sampler, texture=texture,
    )
    wire(uv, node, "UVs")
    return node


def scalar(mat, name, default, x, y):
    return expression(mat, "ScalarParameter", x, y, parameter_name=name, default_value=default)


def mul(mat, a, b, x, y, a_pin="", b_pin=""):
    node = expression(mat, "Multiply", x, y)
    wire(a, node, "A", a_pin)
    wire(b, node, "B", b_pin)
    return node


def finish_material(mat, name):
    assert assets.save_loaded_asset(mat, False), f"Failed saving material {name}"
    u.log(f"[CreatePorsche992GT3RMaterials] material {DEST}/{name} saved")


def build_wheel_tire_opaque(tex):
    """P1.1-C1 + Visuals 2.2B Wave 2 + Visuals 3.1B: Single-sided opaque single-UV PBR for closed 992 GT3 R
    wheels & tires with azimuthal sidewall speed blur, static-spoke blur handover, and brake-disc glow."""
    mat = get_material("M_Porsche992GT3R_WheelTire")
    mat.set_editor_property("two_sided", False)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
    uv0 = expression(mat, "TextureCoordinate", -980, -480, coordinate_index=0)
    base_obj = expression(
        mat, "TextureObjectParameter", -980, -340,
        parameter_name="BaseColorTex",
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR,
        texture=tex[("WHEEL", "BaseColor")],
    )
    mr = tex_param(mat, "MRTex", tex[("WHEEL", "MetallicRoughness")], u.MaterialSamplerType.SAMPLERTYPE_MASKS, -500, -100)
    nrm = tex_param(mat, "NormalTex", tex[("WHEEL", "Normal")], u.MaterialSamplerType.SAMPLERTYPE_NORMAL, -500, 200)
    floor = scalar(mat, "MinRoughness", 0.16, -540, 520)
    spin = scalar(mat, "SpinSpeed", 0.0, -540, 620)
    blur_alpha = scalar(mat, "BlurAlpha", 0.0, -540, 690)
    brake_dust = scalar(mat, "BrakeDust01", 0.0, -540, 760)
    disc_norm = scalar(mat, "BrakeDiscTempNorm", 0.0, -980, 740)
    disc_enable = scalar(mat, "BrakeDiscGlowEnable", 0.0, -980, 840)
    weather_mpc = vwet.load_weather_mpc()
    mpc_wet = expression(mat, "CollectionParameter", -980, 940, collection=weather_mpc, parameter_name="GlobalWetness")
    mpc_show = expression(mat, "CollectionParameter", -980, 1020, collection=weather_mpc, parameter_name="ShowroomMask")
    mpc_time = expression(mat, "CollectionParameter", -980, 1100, collection=weather_mpc, parameter_name="WeatherTime")

    wpos = expression(mat, "WorldPosition", -1240, 960)
    local_pos = expression(
        mat, "TransformPosition", -980, 960,
        transform_source_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_WORLD,
        transform_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_LOCAL,
    )
    wire(wpos, local_pos, "")
    norm_ws = expression(mat, "VertexNormalWS", -1240, 1080)
    local_nrm = expression(
        mat, "Transform", -980, 1080,
        transform_source_type=u.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_WORLD,
        transform_type=u.MaterialVectorCoordTransform.TRANSFORM_LOCAL,
    )
    wire(norm_ws, local_nrm, "")

    b_inputs = []
    for pname in ("BaseTex", "UV0", "LP", "LN", "Spin", "BlurA", "Dust", "GlowEnable", "GlobalWet", "Showroom"):
        pin = u.CustomInput()
        pin.set_editor_property("input_name", pname)
        b_inputs.append(pin)
    base_dusted = expression(
        mat, "Custom", -240, -340,
        description="Visuals 3.1B + Route B-v3 3-Zone wet tire/sidewall/alloy BaseColor, sidewall blur & brake dust",
        inputs=b_inputs,
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
        code="""
float3 col = Texture2DSample(BaseTex, BaseTexSampler, UV0).rgb;
float r = length(LP.xz);
float spinBlur = smoothstep(0.16, 0.78, saturate(Spin));
float blurA = saturate(BlurA);
float3 nLoc = normalize(LN + float3(0.0, 1e-5, 0.0));

if (GlowEnable < 0.5 && spinBlur > 1e-3)
{
    float sidewallMask = smoothstep(0.45, 0.72, abs(nLoc.y)) * smoothstep(20.5, 22.8, r) * (1.0 - smoothstep(32.0, 35.0, r));
    if (sidewallMask > 1e-3)
    {
        float3 tSpin = float3(-LP.z, 0.0, LP.x) / max(r, 1e-3);
        float3 dPdx = ddx(LP);
        float3 dPdy = ddy(LP);
        float a = dot(dPdx, dPdx);
        float b = dot(dPdx, dPdy);
        float c = dot(dPdy, dPdy);
        float det = a * c - b * b;
        float2 dUV = float2(0.0, 0.0);
        if (abs(det) > 1e-6)
        {
            float invDet = 1.0 / det;
            float sx = (c * dot(tSpin, dPdx) - b * dot(tSpin, dPdy)) * invDet;
            float sy = (a * dot(tSpin, dPdy) - b * dot(tSpin, dPdx)) * invDet;
            dUV = ddx(UV0) * sx + ddy(UV0) * sy;
            float dLen = length(dUV);
            if (dLen > 0.032) dUV *= (0.032 / dLen);
        }
        float mipB = spinBlur * 3.8;
        float span = lerp(1.5, 6.0, spinBlur);
        float3 acc = Texture2DSampleBias(BaseTex, BaseTexSampler, UV0 + dUV * (-1.5 * span), mipB).rgb
                   + Texture2DSampleBias(BaseTex, BaseTexSampler, UV0 + dUV * (-0.5 * span), mipB).rgb
                   + Texture2DSampleBias(BaseTex, BaseTexSampler, UV0 + dUV * ( 0.5 * span), mipB).rgb
                   + Texture2DSampleBias(BaseTex, BaseTexSampler, UV0 + dUV * ( 1.5 * span), mipB).rgb;
        float3 mipAvg = Texture2DSampleBias(BaseTex, BaseTexSampler, UV0, 5.2).rgb;
        float3 blurred = lerp(acc * 0.25, mipAvg, 0.48 * spinBlur);
        float chroma = max(blurred.r, max(blurred.g, blurred.b)) - min(blurred.r, min(blurred.g, blurred.b));
        float3 neutralTire = float3(0.022, 0.023, 0.025);
        float ringBand = smoothstep(23.5, 25.2, r) * (1.0 - smoothstep(28.8, 30.8, r));
        float3 pirelliRing = lerp(neutralTire, blurred * 0.72 + float3(0.038, 0.028, 0.004) * saturate(chroma * 6.0) * ringBand, 0.65);
        col = lerp(col, lerp(blurred, pirelliRing, spinBlur * 0.75), spinBlur * sidewallMask);
    }
}

if (GlowEnable >= 0.5 && blurA > 1e-3)
{
    float spokeMask = smoothstep(7.5, 10.5, r) * (1.0 - smoothstep(22.2, 24.8, r)) * smoothstep(3.2, 7.2, abs(LP.y));
    col *= lerp(1.0, 0.24, blurA * spokeMask);
}

float wet = saturate(GlobalWet * Showroom);
if (wet > 1e-4)
{
    float isTread = (GlowEnable < 0.5) ? saturate(smoothstep(29.0, 31.8, r) + (1.0 - smoothstep(0.35, 0.65, abs(nLoc.y)))) : 0.0;
    float wetDark = (GlowEnable >= 0.5) ? 0.86 : lerp(0.74, 0.58, isTread);
    col *= lerp(1.0, wetDark, wet);
}

float d = saturate(Dust) * step(0.5, GlowEnable);
return saturate(col * lerp(float3(1.0, 1.0, 1.0), float3(0.74, 0.72, 0.70), d));
""",
    )
    wire(base_obj, base_dusted, "BaseTex")
    wire(uv0, base_dusted, "UV0")
    wire(local_pos, base_dusted, "LP")
    wire(local_nrm, base_dusted, "LN")
    wire(spin, base_dusted, "Spin")
    wire(blur_alpha, base_dusted, "BlurA")
    wire(brake_dust, base_dusted, "Dust")
    wire(disc_enable, base_dusted, "GlowEnable")
    wire(mpc_wet, base_dusted, "GlobalWet")
    wire(mpc_show, base_dusted, "Showroom")
    output(base_dusted, "BASE_COLOR")

    r_inputs = []
    for pname in ("Rough", "Floor", "Spin", "BlurA", "LP", "LN", "Dust", "GlowEnable", "GlobalWet", "Showroom"):
        pin = u.CustomInput()
        pin.set_editor_property("input_name", pname)
        r_inputs.append(pin)
    rough = expression(
        mat, "Custom", -240, 60,
        description="Roughness floor with Route B-v3 3-Zone wet tire/sidewall/alloy hydro-sheen",
        inputs=r_inputs,
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT1,
        code="""
float baseR = max(Rough, Floor);
float rSpin = lerp(baseR, max(baseR, 0.36), saturate(Spin) * 0.38);
float r = length(LP.xz);
if (GlowEnable >= 0.5 && BlurA > 1e-3)
{
    float spokeMask = smoothstep(7.5, 10.5, r) * (1.0 - smoothstep(22.2, 24.8, r)) * smoothstep(3.2, 7.2, abs(LP.y));
    rSpin = lerp(rSpin, max(rSpin, 0.80), saturate(BlurA) * spokeMask);
}
float outR = rSpin + saturate(Dust) * step(0.5, GlowEnable) * 0.14;
float wet = saturate(GlobalWet * Showroom);
if (wet > 1e-4)
{
    float3 nLoc = normalize(LN + float3(0.0, 1e-5, 0.0));
    if (GlowEnable >= 0.5)
    {
        outR = lerp(outR, max(0.08, outR * 0.55), wet);
    }
    else
    {
        float isTread = saturate(smoothstep(29.0, 31.8, r) + (1.0 - smoothstep(0.35, 0.65, abs(nLoc.y))));
        outR = lerp(outR, min(outR, lerp(0.28, 0.18, isTread)), wet);
    }
}
return clamp(outR, 0.04, 0.98);
""",
    )
    wire(mr, rough, "Rough", "G")
    wire(floor, rough, "Floor")
    wire(spin, rough, "Spin")
    wire(blur_alpha, rough, "BlurA")
    wire(local_pos, rough, "LP")
    wire(local_nrm, rough, "LN")
    wire(brake_dust, rough, "Dust")
    wire(disc_enable, rough, "GlowEnable")
    wire(mpc_wet, rough, "GlobalWet")
    wire(mpc_show, rough, "Showroom")
    output(rough, "ROUGHNESS")

    m_inputs = []
    for pname in ("Metal", "BlurA", "LP", "GlowEnable"):
        pin = u.CustomInput()
        pin.set_editor_property("input_name", pname)
        m_inputs.append(pin)
    metal_out = expression(
        mat, "Custom", -240, -100,
        description="Metallic with static-spoke blur handover attenuation",
        inputs=m_inputs,
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT1,
        code="""
float m = saturate(Metal);
if (GlowEnable >= 0.5 && BlurA > 1e-3)
{
    float r = length(LP.xz);
    float spokeMask = smoothstep(7.5, 10.5, r) * (1.0 - smoothstep(22.2, 24.8, r)) * smoothstep(3.2, 7.2, abs(LP.y));
    m = lerp(m, m * 0.18, saturate(BlurA) * spokeMask);
}
return m;
""",
    )
    wire(mr, metal_out, "Metal", "B")
    wire(blur_alpha, metal_out, "BlurA")
    wire(local_pos, metal_out, "LP")
    wire(disc_enable, metal_out, "GlowEnable")
    output(metal_out, "METALLIC")
    output(mr, "AMBIENT_OCCLUSION", "R")
    output(nrm, "NORMAL", "RGB")

    # Visuals 2.2B Wave 2 + Visuals 3.0 Wave 4: Physical brake-disc thermal blackbody glow
    # + analytic warm crimson-orange reflection/bounce inside wheel rim barrel & inner spokes.
    disc_inputs = []
    for pname in ("LP", "LN", "BaseRGB", "TempNorm", "GlowEnable", "GlobalWet", "Showroom", "WxTime"):
        pin = u.CustomInput()
        pin.set_editor_property("input_name", pname)
        disc_inputs.append(pin)
    disc_glow = expression(
        mat, "Custom", -240, 840,
        description="Physical GT3 brake-disc thermal glow + Route B-v3 hot-rotor rain-quench steam glow",
        inputs=disc_inputs,
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
        code="""
if (GlowEnable < 0.5 || TempNorm <= 1e-4)
{
    return float3(0.0, 0.0, 0.0);
}
float r = length(LP.xz);
float t = saturate(TempNorm);
float3 cCherry = float3(1.00, 0.015, 0.002);
float3 cCrimson = float3(1.00, 0.065, 0.005);
float3 cBright = float3(1.00, 0.175, 0.010);

float radMask = smoothstep(10.0, 11.4, r) * (1.0 - smoothstep(18.6, 19.8, r));
float axialMask = 1.0 - smoothstep(6.8, 8.2, abs(LP.y));
float discMask = radMask * axialMask;
float3 directGlow = float3(0.0, 0.0, 0.0);
if (discMask > 1e-4)
{
    float padBand = 0.68 + 0.32 * sin(saturate((r - 10.8) / 8.2) * 3.14159265);
    float trackTex = 0.88 + 0.12 * sin(r * 16.0);
    float slotDetail = lerp(0.42, 1.05, saturate(dot(BaseRGB, float3(0.30, 0.60, 0.10)) * 3.0));
    float faceBias = lerp(0.70, 1.0, abs(normalize(LN).y));
    float effT = saturate(t * padBand);
    float3 bbColor = (effT < 0.5)
        ? lerp(cCherry, cCrimson, effT * 2.0)
        : lerp(cCrimson, cBright, (effT - 0.5) * 2.0);
    float intensity = lerp(0.18, 4.20, pow(effT, 1.40)) * smoothstep(0.0, 0.08, t);
    directGlow = bbColor * (intensity * discMask * trackTex * slotDetail * faceBias);
}

// Visuals 3.0 Wave 4: Analytic warm glowing brake-disc bounce inside wheel rim barrel & inner spokes
float rimZone = smoothstep(11.5, 13.5, r) * (1.0 - smoothstep(23.5, 25.8, r)) * (1.0 - smoothstep(9.5, 13.5, abs(LP.y)));
float3 rimBounce = float3(0.0, 0.0, 0.0);
if (rimZone > 1e-4 && discMask < 0.85)
{
    float2 radDir = LP.xz / max(r, 1e-3);
    float3 nLoc = normalize(LN + float3(0.0, 1e-5, 0.0));
    float inwardFace = saturate(-dot(nLoc.xz, radDir) * 0.58 + 0.42);
    float dRotorCm = max(0.0, r - 18.6) + max(0.0, abs(LP.y) - 6.0) * 0.55;
    float invSq = 1.0 / (1.0 + dRotorCm * dRotorCm * 0.085);
    float3 bounceCol = (t < 0.5) ? lerp(cCherry, cCrimson, t * 2.0) : lerp(cCrimson, cBright, (t - 0.5) * 2.0);
    float metallicReflect = lerp(0.45, 1.05, saturate(dot(BaseRGB, float3(0.30, 0.59, 0.11)) * 2.5));
    float bounceInt = lerp(0.06, 0.72, pow(t, 1.60)) * smoothstep(0.0, 0.10, t);
    rimBounce = bounceCol * (bounceInt * rimZone * (1.0 - discMask) * inwardFace * invSq * metallicReflect);

    float wetSteam = saturate(GlobalWet * Showroom) * smoothstep(0.25, 0.75, t);
    if (wetSteam > 1e-3)
    {
        float wisp = 0.5 + 0.5 * sin(LP.x * 0.45 + LP.z * 0.35 - WxTime * 6.5) * cos(LP.y * 0.60 + WxTime * 4.2);
        float upperBarrel = smoothstep(-6.0, 14.0, LP.z);
        rimBounce += float3(0.95, 0.48, 0.24) * (wetSteam * upperBarrel * wisp * 0.24 * rimZone * (1.0 - discMask));
    }
}
return directGlow + rimBounce;
""",
    )
    wire(local_pos, disc_glow, "LP")
    wire(local_nrm, disc_glow, "LN")
    wire(base_dusted, disc_glow, "BaseRGB")
    wire(disc_norm, disc_glow, "TempNorm")
    wire(disc_enable, disc_glow, "GlowEnable")
    wire(mpc_wet, disc_glow, "GlobalWet")
    wire(mpc_show, disc_glow, "Showroom")
    wire(mpc_time, disc_glow, "WxTime")
    output(disc_glow, "EMISSIVE_COLOR")
    finish_material(mat, "M_Porsche992GT3R_WheelTire")


def build_coachwork_opaque(tex):
    """Opaque single-UV PBR with MinRoughness floor (legacy two-sided coachwork parent)."""
    mat = get_material("M_Porsche992GT3R_Coachwork")
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
    base = tex_param(mat, "BaseColorTex", tex[("WHEEL", "BaseColor")], u.MaterialSamplerType.SAMPLERTYPE_COLOR, -500, -400)
    mr = tex_param(mat, "MRTex", tex[("WHEEL", "MetallicRoughness")], u.MaterialSamplerType.SAMPLERTYPE_MASKS, -500, -100)
    nrm = tex_param(mat, "NormalTex", tex[("WHEEL", "Normal")], u.MaterialSamplerType.SAMPLERTYPE_NORMAL, -500, 200)
    output(base, "BASE_COLOR", "RGB")
    floor = scalar(mat, "MinRoughness", 0.16, -540, 640)
    rough = expression(mat, "Max", -240, 60)
    wire(mr, rough, "A", "G")
    wire(floor, rough, "B")
    output(rough, "ROUGHNESS")
    output(mr, "METALLIC", "B")
    output(mr, "AMBIENT_OCCLUSION", "R")
    output(nrm, "NORMAL", "RGB")
    finish_material(mat, "M_Porsche992GT3R_Coachwork")


def build_chassis_masked(tex):
    """Masked single-UV PBR for alpha-cutout grilles & window safety net: CHASSIS, INTERIOR."""
    mat = get_material("M_Porsche992GT3R_Chassis")
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_MASKED)
    mat.set_editor_property("opacity_mask_clip_value", 0.333)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
    base = tex_param(mat, "BaseColorTex", tex[("CHASSIS", "BaseColor")], u.MaterialSamplerType.SAMPLERTYPE_COLOR, -500, -400)
    mr = tex_param(mat, "MRTex", tex[("CHASSIS", "MetallicRoughness")], u.MaterialSamplerType.SAMPLERTYPE_MASKS, -500, -100)
    nrm = tex_param(mat, "NormalTex", tex[("CHASSIS", "Normal")], u.MaterialSamplerType.SAMPLERTYPE_NORMAL, -500, 200)
    output(base, "BASE_COLOR", "RGB")
    floor = scalar(mat, "MinRoughness", 0.22, -540, 640)
    rough = expression(mat, "Max", -240, 60)
    wire(mr, rough, "A", "G")
    wire(floor, rough, "B")
    output(rough, "ROUGHNESS")
    output(mr, "METALLIC", "B")
    output(mr, "AMBIENT_OCCLUSION", "R")
    output(nrm, "NORMAL", "RGB")
    op_scale = scalar(mat, "OpacityScale", 1.0, -540, -560)
    mask = mul(mat, base, op_scale, -240, -560, a_pin="A", b_pin="")
    output(mask, "OPACITY_MASK")
    finish_material(mat, "M_Porsche992GT3R_Chassis")


def build_body_clearcoat(tex):
    """Masked clear-coat PBR with optional Rexy emerald-green Repaint chroma mask."""
    mat = get_material("M_Porsche992GT3R_Body")
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_MASKED)
    mat.set_editor_property("opacity_mask_clip_value", 0.333)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_CLEAR_COAT)

    base = tex_param(mat, "BaseColorTex", tex[("BODY", "BaseColor")], u.MaterialSamplerType.SAMPLERTYPE_COLOR, -500, -420)
    mr = tex_param(mat, "MRTex", tex[("BODY", "MetallicRoughness")], u.MaterialSamplerType.SAMPLERTYPE_MASKS, -500, -140)
    nrm = tex_param(mat, "NormalTex", tex[("BODY", "Normal")], u.MaterialSamplerType.SAMPLERTYPE_NORMAL, -500, 140)

    # Rexy #80 primary emerald green: high G significantly above both R and B.
    # Preserves white numbers, T-Rex teeth, black carbon aero, and red/yellow sponsor logos.
    def green_excess(other_ch, gain, y):
        diff = expression(mat, "Subtract", -1850, y)
        wire(base, diff, "A", "G")
        wire(base, diff, "B", other_ch)
        return mul(mat, diff, expression(mat, "Constant", -1850, y + 140, r=gain), -1630, y)

    minimum = expression(mat, "Min", -1400, -940)
    wire(green_excess("R", 4.0, -1100), minimum, "A")
    wire(green_excess("B", 4.0, -780), minimum, "B")
    coverage = wire(minimum, expression(mat, "Saturate", -1190, -940), "Input")
    mask = mul(mat, coverage, scalar(mat, "Repaint", 0.0, -1180, -730), -940, -940)

    def blend(slot, original, pin, replacement, y):
        mix = expression(mat, "LinearInterpolate", -230, y)
        wire(original, mix, "A", pin)
        wire(replacement, mix, "B")
        wire(mask, mix, "Alpha")
        output(mix, slot)

    color = expression(
        mat, "VectorParameter", -650, -920,
        parameter_name="Color", default_value=u.LinearColor(1.0, 1.0, 1.0, 1.0),
    )
    blend("BASE_COLOR", base, "RGB", color, -630)
    blend("ROUGHNESS", mr, "G", scalar(mat, "Roughness", 0.24, -920, 740), -310)
    blend("METALLIC", mr, "B", scalar(mat, "Metallic", 0.35, -920, 920), -100)
    blend("CUSTOM_DATA0", scalar(mat, "ClearCoat", 0.85, -610, 740), "",
          scalar(mat, "PaintCoat", 0.85, -610, 920), 720)
    blend("CUSTOM_DATA1", scalar(mat, "CoatRoughness", 0.035, -610, 1100), "",
          scalar(mat, "PaintCoatRoughness", 0.04, -610, 1280), 1100)

    output(mr, "AMBIENT_OCCLUSION", "R")
    output(nrm, "NORMAL", "RGB")
    op_scale = scalar(mat, "OpacityScale", 1.0, -980, -560)
    op_mask = mul(mat, base, op_scale, -300, -560, a_pin="A", b_pin="")
    output(op_mask, "OPACITY_MASK")
    finish_material(mat, "M_Porsche992GT3R_Body")


def build_glass(tex):
    """Translucent Fresnel PBR with output_translucent_velocity=True (Item 164 zero ghosting)."""
    mat = get_material("M_Porsche992GT3R_Glass")
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
    mat.set_editor_property("translucency_lighting_mode", u.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING)
    mat.set_editor_property("allow_front_layer_translucency", True)
    mat.set_editor_property("screen_space_reflections", True)
    # Mandatory Item 164 fix: write motion vectors for translucent glass/headlights/taillights
    # so Lumen/TSR produces zero high-speed rear ghosting!
    mat.set_editor_property("output_translucent_velocity", True)

    base = tex_param(mat, "BaseColorTex", tex[("GLASS", "BaseColor")], u.MaterialSamplerType.SAMPLERTYPE_COLOR, -500, -420)
    mr = tex_param(mat, "MRTex", tex[("GLASS", "MetallicRoughness")], u.MaterialSamplerType.SAMPLERTYPE_MASKS, -500, -140)
    nrm = tex_param(mat, "NormalTex", tex[("GLASS", "Normal")], u.MaterialSamplerType.SAMPLERTYPE_NORMAL, -500, 140)
    emis = tex_param(mat, "EmissiveTex", tex[("GLASS", "Emissive")], u.MaterialSamplerType.SAMPLERTYPE_COLOR, -500, 420)

    op_scale = scalar(mat, "OpacityScale", 1.0, -980, -560)
    base_scale = scalar(mat, "BaseColorScale", 1.0, -980, -440)
    em_scale = scalar(mat, "EmissiveStrength", 1.2, -980, 520)
    use_dual = scalar(mat, "UseDualChannelBrake", 0.0, -980, 620)
    idle_ref = scalar(mat, "IdleEmissiveRef", 0.50, -980, 720)
    peak_ref = scalar(mat, "PeakEmissiveRef", 3.80, -980, 820)
    rain_idle = scalar(mat, "RainLightIdle", 0.65, -980, 920)
    rain_peak = scalar(mat, "RainLightPeak", 2.80, -980, 1020)
    rain_phase = scalar(mat, "RainLightPhaseOffset", 0.0, -980, 1120)
    weather_mpc = assets.load_asset("/Game/Rendering/MPC_TourWeather")
    assert weather_mpc, "Missing /Game/Rendering/MPC_TourWeather"
    mpc_rain_active = expression(mat, "CollectionParameter", -980, 1220, collection=weather_mpc, parameter_name="RainLightActive")
    mpc_wx_time = expression(mat, "CollectionParameter", -980, 1320, collection=weather_mpc, parameter_name="WeatherTime")
    mpc_head_boost = expression(mat, "CollectionParameter", -980, 1420, collection=weather_mpc, parameter_name="HeadlightBoost")
    mpc_showroom = expression(mat, "CollectionParameter", -980, 1520, collection=weather_mpc, parameter_name="ShowroomMask")
    cam_vec = expression(mat, "CameraVectorWS", -980, -320)
    norm_ws = expression(mat, "VertexNormalWS", -980, -220)
    wpos = expression(mat, "WorldPosition", -1240, 1680)
    local_pos = expression(
        mat, "TransformPosition", -980, 1680,
        transform_source_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_WORLD,
        transform_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_LOCAL,
    )
    wire(wpos, local_pos, "")
    local_normal = expression(
        mat, "Transform", -980, 1780,
        transform_source_type=u.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_WORLD,
        transform_type=u.MaterialVectorCoordTransform.TRANSFORM_LOCAL,
    )
    wire(norm_ws, local_normal, "")
    veh_wet = vwet.build_vehicle_wetness_node(mat, local_pos, local_normal, norm_ws, is_glass=True, x=-560, y=1680)

    op_inputs = []
    for pname in ("BaseA", "OpScale", "N", "V", "Wet"):
        pin = u.CustomInput()
        pin.set_editor_property("input_name", pname)
        op_inputs.append(pin)
    opacity = expression(
        mat, "Custom", -260, -560,
        description="Fresnel automotive glass opacity + M2 rain droplet beading",
        inputs=op_inputs,
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT1,
        code="""
float ndv = saturate(abs(dot(normalize(N), normalize(V))));
float fresnel = pow(1.0 - ndv, 2.8);
float baseOp = saturate(BaseA * OpScale);
float outOp = saturate(lerp(baseOp, max(baseOp, 0.96), fresnel * 0.85));
if (Wet.w > 1e-4)
{
    outOp = saturate(outOp + Wet.z * 0.065 * Wet.w);
}
return outOp;
""",
    )
    wire(base, opacity, "BaseA", "A")
    wire(op_scale, opacity, "OpScale")
    wire(norm_ws, opacity, "N")
    wire(cam_vec, opacity, "V")
    wire(veh_wet, opacity, "Wet")

    rough_inputs = []
    for pname in ("R", "M", "N", "Wet"):
        pin = u.CustomInput()
        pin.set_editor_property("input_name", pname)
        rough_inputs.append(pin)
    rough = expression(
        mat, "Custom", -260, -140,
        description="Optical glass roughness + metallic mirror Specular AA clamp + M2 wet streaks",
        inputs=rough_inputs,
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT1,
        code="""
float clearGlassR = clamp(min(R, 0.055), 0.012, 0.08);
if (M < 0.5)
{
    if (Wet.w > 1e-4)
    {
        float wetR = lerp(max(clearGlassR, 0.052), 0.010, Wet.z);
        return lerp(clearGlassR, wetR, Wet.w);
    }
    return clearGlassR;
}
float3 nNorm = normalize(N);
float3 dndu = ddx(nNorm);
float3 dndv = ddy(nNorm);
float nVar = clamp(dot(dndu, dndu) + dot(dndv, dndv), 0.0, 1.0);
float aaR2 = min(nVar * 0.45, 0.16);
float aaRough = sqrt(saturate(clearGlassR * clearGlassR + aaR2));
return max(0.09, aaRough);
""",
    )
    wire(mr, rough, "R", "G")
    wire(mr, rough, "M", "B")
    wire(norm_ws, rough, "N")
    wire(veh_wet, rough, "Wet")

    base_tinted = mul(mat, base, base_scale, -260, -420, a_pin="RGB", b_pin="")

    em_inputs = []
    for pname in ("EmisTex", "BaseRGB", "BaseN", "EmStrength", "UseDual", "IdleRef", "PeakRef", "RainIdle", "RainPeak",
                  "PhaseOff", "RainActive", "WxTime", "HeadBoost", "Showroom", "N", "V", "LP"):
        pin = u.CustomInput()
        pin.set_editor_property("input_name", pname)
        em_inputs.append(pin)
    emissive = expression(
        mat, "Custom", -260, 480,
        description="Contender A P0-5 Front DRL or sub-LED matrix ACES-invariant ruby 3-channel DRL/Brake/RainLight",
        inputs=em_inputs,
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
        code="""
float outdoor = saturate(Showroom);
if (UseDual < 0.5)
{
    float boost = lerp(1.0, max(HeadBoost, 1.0), outdoor);
    return EmisTex * EmStrength * boost;
}
float brakeFrac = saturate((EmStrength - IdleRef) / max(PeakRef - IdleRef, 0.01));
// R = horizontal 992 DRL lightbar, G = outer/upper brake clusters, B = center FIA rain light LEDs
float rainWet = saturate(RainActive * outdoor);
float rainBoost = lerp(1.0, 2.45, rainWet);
float drlInt = lerp(IdleRef * rainBoost, PeakRef * 0.95 * rainBoost, brakeFrac);
float brakeInt = lerp(0.0, PeakRef * lerp(1.0, 1.95, rainWet), brakeFrac);
float rainInt = lerp(RainIdle, RainPeak, brakeFrac);
// FIA 4 Hz (250 ms) staggered crisp ruby rain-light strobe (high HDR peak in rain -> saturated crimson wet halation!)
float isRainPulse = 0.0;
if (rainWet > 0.5)
{
    float cyc = frac((WxTime + PhaseOff) * 4.0);
    float pulse = smoothstep(0.0, 0.08, cyc) * (1.0 - smoothstep(0.46, 0.56, cyc));
    rainInt = max(rainInt, lerp(0.85, 5.60, pulse));
    isRainPulse = pulse * step(0.15, EmisTex.b);
}
float totalInt = max(EmisTex.r * drlInt, max(EmisTex.g * brakeInt, EmisTex.b * rainInt));
float ndv = saturate(abs(dot(normalize(N), normalize(V))));
float peakMask = max(EmisTex.r, max(EmisTex.g, EmisTex.b));
float lensSlope = saturate(1.0 - length(BaseN.xy) * 1.45);
float housingOptic = lerp(0.56, 1.15, saturate(dot(BaseRGB, float3(0.35, 0.50, 0.15)) * 2.4 + 0.30));
float ledAA = 1.0 - smoothstep(0.35, 1.80, max(length(ddx(LP)), length(ddy(LP))));
float ledGrid = (0.5 + 0.5 * sin(LP.y * 4.2)) * (0.5 + 0.5 * sin(LP.z * 5.6));
float ledMatrix = lerp(1.0, lerp(0.62, 1.32, pow(ledGrid, 0.75)), ledAA * 0.72);
float coreCollim = pow(ndv, lerp(2.2, 1.65, rainWet));
float opticalGain = lerp(0.28, 1.12, coreCollim) * lerp(0.65, 1.15, smoothstep(0.18, 0.90, peakMask)) * lerp(0.75, 1.08, lensSlope) * housingOptic * ledMatrix;
float knee = lerp(2.25, 4.80, rainWet);
float compInt = min(totalInt, knee) + max(totalInt - knee, 0.0) * 0.14;
float coreMix = pow(ndv, 2.6) * smoothstep(0.45, 0.95, peakMask) * lensSlope;
float3 deepRubyRim = float3(0.95, 0.0, 0.028);
float3 brightLedCore = float3(1.00, 0.0, 0.020);
float3 ledColor = lerp(deepRubyRim, brightLedCore, saturate(coreMix * 0.85 + isRainPulse * 0.35));
return ledColor * (compInt * opticalGain);
""",
    )
    wire(emis, emissive, "EmisTex", "RGB")
    wire(base, emissive, "BaseRGB", "RGB")
    wire(nrm, emissive, "BaseN", "RGB")
    wire(em_scale, emissive, "EmStrength")
    wire(use_dual, emissive, "UseDual")
    wire(idle_ref, emissive, "IdleRef")
    wire(peak_ref, emissive, "PeakRef")
    wire(rain_idle, emissive, "RainIdle")
    wire(rain_peak, emissive, "RainPeak")
    wire(rain_phase, emissive, "PhaseOff")
    wire(mpc_rain_active, emissive, "RainActive")
    wire(mpc_wx_time, emissive, "WxTime")
    wire(mpc_head_boost, emissive, "HeadBoost")
    wire(mpc_showroom, emissive, "Showroom")
    wire(norm_ws, emissive, "N")
    wire(cam_vec, emissive, "V")
    wire(local_pos, emissive, "LP")

    output(base_tinted, "BASE_COLOR")
    output(rough, "ROUGHNESS")
    output(expression(mat, "Constant", -260, -20, r=0.92), "SPECULAR")
    output(mr, "METALLIC", "B")
    wet_glass_nrm = vwet._custom(
        mat, -20, 200, "M2 Glass droplet/rivulet normal (preserves mirror chrome)",
        """
if (Wet.w <= 1e-4 || M >= 0.5) return BaseN;
return normalize(float3(BaseN.x + Wet.x * 1.15, BaseN.y + Wet.y * 1.15, max(BaseN.z, 0.25)));
""",
        3, BaseN=(nrm, "RGB"), Wet=veh_wet, M=(mr, "B"),
    )
    emissive_with_refl = vglass.build_outdoor_glass_reflection_nodes(
        mat, weather_mpc, norm_ws, cam_vec, (mr, "B"), use_dual, emis, veh_wet, emissive, x=60, y=480,
    )
    output(wet_glass_nrm, "NORMAL")
    output(emissive_with_refl, "EMISSIVE_COLOR")
    output(opacity, "OPACITY")
    assert mat.get_editor_property("output_translucent_velocity") is True, "output_translucent_velocity must be True!"
    finish_material(mat, "M_Porsche992GT3R_Glass")


def build_instance(name, parent, tex, pairs, scalars=None):
    path = f"{DEST}/{name}"
    if assets.does_asset_exist(path):
        mi = assets.load_asset(path)
        lib.set_material_instance_parent(mi, parent)
    else:
        mi = asset_tools.create_asset(name, DEST, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
        lib.set_material_instance_parent(mi, parent)
    for param, key in pairs.items():
        lib.set_material_instance_texture_parameter_value(mi, param, tex[key])
    for param, value in (scalars or {}).items():
        lib.set_material_instance_scalar_parameter_value(mi, param, value)
    lib.update_material_instance(mi)
    assert assets.save_loaded_asset(mi, False), f"Failed saving material instance {path}"
    u.log(f"[CreatePorsche992GT3RMaterials] material instance {path} saved")
    return mi


def main():
    if os.getenv("P992_MATERIALS_ONLY") == "1":
        tex = {(m, k): assets.load_asset(tex_path(m, k)) for m, k, _ in TEXTURES}
        assert all(tex.values()), "Missing Porsche992GT3R textures. Run full import first."
    else:
        tex = import_textures()

    if os.getenv("P992_GLASS_ONLY") == "1":
        build_glass(tex)
        u.log("[CreatePorsche992GT3RMaterials] Rebuilt M_Porsche992GT3R_Glass only.")
        return

    if os.getenv("P992_WHEELTIRES_ONLY") == "1":
        build_wheel_tire_opaque(tex)
        wheel_tire = assets.load_asset(f"{DEST}/M_Porsche992GT3R_WheelTire")
        common = {"BaseColorTex": "BaseColor", "MRTex": "MetallicRoughness", "NormalTex": "Normal"}
        build_instance("MI_Porsche992GT3R_Tire", wheel_tire, tex,
                       {k: ("TIRE", v) for k, v in common.items()},
                       {"MinRoughness": 0.56, "SpinSpeed": 0.0, "BrakeDiscTempNorm": 0.0, "BrakeDiscGlowEnable": 0.0})
        build_instance("MI_Porsche992GT3R_Wheel", wheel_tire, tex,
                       {k: ("WHEEL", v) for k, v in common.items()},
                       {"MinRoughness": 0.16, "SpinSpeed": 0.0, "BrakeDiscTempNorm": 0.0, "BrakeDiscGlowEnable": 1.0})
        u.log("[CreatePorsche992GT3RMaterials] Rebuilt single-sided M_Porsche992GT3R_WheelTire + Tire/Wheel only.")
        return

    build_coachwork_opaque(tex)
    build_wheel_tire_opaque(tex)
    build_chassis_masked(tex)
    build_body_clearcoat(tex)
    build_glass(tex)

    coachwork = assets.load_asset(f"{DEST}/M_Porsche992GT3R_Coachwork")
    wheel_tire = assets.load_asset(f"{DEST}/M_Porsche992GT3R_WheelTire")
    chassis_m = assets.load_asset(f"{DEST}/M_Porsche992GT3R_Chassis")
    body_m = assets.load_asset(f"{DEST}/M_Porsche992GT3R_Body")
    glass_m = assets.load_asset(f"{DEST}/M_Porsche992GT3R_Glass")

    common = {"BaseColorTex": "BaseColor", "MRTex": "MetallicRoughness", "NormalTex": "Normal"}
    build_instance("MI_Porsche992GT3R_Body", body_m, tex,
                   {k: ("BODY", v) for k, v in common.items()},
                   {"OpacityScale": 1.0, "Repaint": 0.0})
    build_instance("MI_Porsche992GT3R_Chassis", chassis_m, tex,
                   {k: ("CHASSIS", v) for k, v in common.items()},
                   {"MinRoughness": 0.24, "OpacityScale": 1.0})
    build_instance("MI_Porsche992GT3R_Interior", chassis_m, tex,
                   {k: ("INTERIOR", v) for k, v in common.items()},
                   {"MinRoughness": 0.42, "OpacityScale": 1.0})
    build_instance("MI_Porsche992GT3R_Tire", wheel_tire, tex,
                   {k: ("TIRE", v) for k, v in common.items()},
                   {"MinRoughness": 0.56, "SpinSpeed": 0.0, "BrakeDiscTempNorm": 0.0, "BrakeDiscGlowEnable": 0.0})
    build_instance("MI_Porsche992GT3R_Wheel", wheel_tire, tex,
                   {k: ("WHEEL", v) for k, v in common.items()},
                   {"MinRoughness": 0.16, "SpinSpeed": 0.0, "BrakeDiscTempNorm": 0.0, "BrakeDiscGlowEnable": 1.0})

    glass_pairs = {k: ("GLASS", v) for k, v in common.items()}
    glass_pairs["EmissiveTex"] = ("GLASS", "Emissive")
    # Bright 4-point cool-white LED DRLs (P08..P15 light-guides + Glass_LED_Front, EmissiveStrength=3.8)
    # shine crisply through clarified dielectric outer headlamp covers (Metallic=0, Alpha=0.14).
    build_instance("MI_Porsche992GT3R_Glass", glass_m, tex, glass_pairs,
                   {"OpacityScale": 0.91, "BaseColorScale": 1.0, "UseDualChannelBrake": 0.0, "EmissiveStrength": 3.8})

    brake_pairs = {k: ("GLASS", v) for k, v in common.items()}
    brake_pairs["EmissiveTex"] = ("BRAKELIGHT", "Emissive")
    # Darken unlit red lens diffuse albedo (BaseColorScale=0.22) so Sun=11.4 / +0.32 EV never
    # pushes unlit TailLights into neon orange; drive 3-channel DRL(R)/Brake(G)/Rain(B) crimson.
    build_instance("MI_Porsche992GT3R_BrakeLight", glass_m, tex, brake_pairs, {
        "OpacityScale": 1.0,
        "BaseColorScale": 0.22,
        "UseDualChannelBrake": 1.0,
        "EmissiveStrength": 0.50,
        "IdleEmissiveRef": 0.50,
        "PeakEmissiveRef": 3.80,
        "RainLightIdle": 0.65,
        "RainLightPeak": 2.80,
    })

    u.log("[CreatePorsche992GT3RMaterials] All Porsche 911 GT3 R (992) textures and materials created.")


if __name__ == "__main__":
    main()
