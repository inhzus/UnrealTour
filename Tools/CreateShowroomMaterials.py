"""Create dedicated automotive studio materials for the Vehicle Showroom.

Run with UnrealEditor-Cmd:
  UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended -nosplash -nop4 \
      -run=pythonscript -script=Tools/CreateShowroomMaterials.py

Creates under /Game/Surface:
  * M_ShowroomFloor    Seamless dark obsidian studio floor with subtle satin reflection
                       of the car that fades radially to pure dark infinity (no horizon seam,
                       no harsh mirror glare from overhead lights).
  * M_ShowroomDome     Directional studio cyclorama enclosure: pure velvety obsidian-black
                       behind the car (clean distraction-free background), paired with a
                       soft luminous studio light-tent gradient overhead & behind the camera
                       so metallic & clear-coat finishes (Space Silver, Obsidian Black, GT3)
                       reflect silky, continuous automotive studio gradients.
  * M_ShowroomSoftbox  Clean photographic studio softbox diffuser with feathered edge falloff
                       (placed above/outside camera frustum to trace crisp body-contour ribbons).
"""
import unreal as u

edit = u.MaterialEditingLibrary
assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
folder = "/Game/Surface"
noise = assets.load_asset("/Engine/EngineMaterials/Good64x64TilingNoiseHighFreq")


def new_material(name):
    path = f"{folder}/{name}"
    mat = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, folder, u.Material, u.MaterialFactoryNew())
    )
    edit.delete_all_material_expressions(mat)
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
    return mat


def node(mat, kind, x, y, **props):
    n = edit.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for k, v in props.items():
        n.set_editor_property(k, v)
    return n


def wire(a, b, pin, out=""):
    assert edit.connect_material_expressions(a, out, b, pin), f"wire failed -> {pin}"


def output(n, prop, out=""):
    assert edit.connect_material_property(n, out, getattr(u.MaterialProperty, "MP_" + prop)), prop


def custom(mat, x, y, label, code, size, **sources):
    inputs = []
    for name in sources:
        pin = u.CustomInput()
        pin.set_editor_property("input_name", name)
        inputs.append(pin)
    n = node(
        mat, "Custom", x, y,
        description=label,
        code=code,
        inputs=inputs,
        output_type=getattr(u.CustomMaterialOutputType, "CMOT_FLOAT" + str(size)),
    )
    for name, src in sources.items():
        expr, ch = src if isinstance(src, tuple) else (src, "")
        wire(expr, n, name, ch)
    return n


def save(mat):
    assert assets.save_loaded_asset(mat, False), f"Failed saving {mat.get_name()}"
    u.log("Saved showroom material " + mat.get_name())


# ------------------------------------------------------------------ M_ShowroomFloor
# UV0 is normalized radial coordinates centered at (0.5, 0.5), radius 0.5 = outer disc edge.
# Uses DefaultLit satin-matte epoxy (no harsh clear-coat glare) so the car's underside,
# wheels, and bodywork cast a subtle, dark moody reflection that dissolves cleanly into void.
mat = new_material("M_ShowroomFloor")
mat.set_editor_property("two_sided", False)
mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)

uv = node(mat, "TextureCoordinate", -1400, -100)
fine_uv = node(mat, "Multiply", -1080, 120)
wire(uv, fine_uv, "A")
wire(node(mat, "Constant", -1320, 180, r=32.0), fine_uv, "B")
fine_tex = node(mat, "TextureSample", -840, 120, texture=noise,
                sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
wire(fine_uv, fine_tex, "UVs")

macro_uv = node(mat, "Multiply", -1080, 360)
wire(uv, macro_uv, "A")
wire(node(mat, "Constant", -1320, 420, r=7.0), macro_uv, "B")
macro_tex = node(mat, "TextureSample", -840, 360, texture=noise,
                 sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
wire(macro_uv, macro_tex, "UVs")

floor_base = custom(
    mat, -420, -240, "Radial obsidian studio floor base color",
    """
float2 d = (UV - 0.5) * 2.0;
float r = length(d);
// Soft studio pool directly beneath the vehicle, fading smoothly to pure black void
float pool = exp(-r * r * 5.2) * (1.0 - smoothstep(0.52, 0.88, r));
float micro = 0.88 + 0.14 * (Fine - 0.5) + 0.18 * (Macro - 0.5);
float3 centerCol = float3(0.0085, 0.0095, 0.0125) * micro;
return centerCol * pool;
""", 3, UV=uv, Fine=(fine_tex, "R"), Macro=(macro_tex, "R"),
)
output(floor_base, "BASE_COLOR")

floor_rough = custom(
    mat, -420, 0, "Radial studio floor satin roughness",
    """
float2 d = (UV - 0.5) * 2.0;
float r = length(d);
float micro = (Fine - 0.5) * 0.04 + (Macro - 0.5) * 0.05;
// Satin reflection (0.28..0.34) directly under car: shows subtle paint/wheel reflection
// without turning overhead lights into a blinding white puddle.
float gloss = lerp(0.30 + micro, 0.96, smoothstep(0.22, 0.68, r));
return clamp(gloss, 0.24, 0.98);
""", 1, UV=uv, Fine=(fine_tex, "R"), Macro=(macro_tex, "R"),
)
output(floor_rough, "ROUGHNESS")

floor_spec = custom(
    mat, -420, 220, "Radial studio floor specular fade",
    """
float2 d = (UV - 0.5) * 2.0;
float r = length(d);
return 0.26 * (1.0 - smoothstep(0.22, 0.64, r));
""", 1, UV=uv,
)
output(floor_spec, "SPECULAR")
output(node(mat, "Constant", -420, 380, r=0.02), "METALLIC")

floor_norm = custom(
    mat, -420, 520, "Subtle honed studio floor micro-normal",
    """
float2 d = (UV - 0.5) * 2.0;
float fade = 1.0 - smoothstep(0.26, 0.65, length(d));
float nx = (Fine - 0.5) * 0.032 * fade;
float ny = (Macro - 0.5) * 0.028 * fade;
return normalize(float3(nx, ny, 1.0));
""", 3, UV=uv, Fine=(fine_tex, "R"), Macro=(macro_tex, "R"),
)
output(floor_norm, "NORMAL")
save(mat)

# ------------------------------------------------------------------ M_ShowroomDome
# UV0.x encodes dome azimuth [0..1] around studio (+X=0, +Y=0.25, -X=0.5, -Y=0.75);
# UV0.y encodes normalized dome height [0=floor .. 1=ceiling zenith].
# Camera sits in front-left (+X, -Y, azimuth ~ -38 deg -> UV.x ~ 0.89) looking toward (-X, +Y, UV.x ~ 0.39).
# Therefore:
#  - Far wall behind car (UV.x ~ 0.15..0.65, UV.y < 0.65) stays pure dark studio obsidian!
#  - Front-left hemisphere BEHIND the camera (UV.x ~ 0.72..1.0 and 0.0..0.14) and high ceiling (UV.y > 0.72)
#    radiate a soft, balanced studio cyclorama reflection wrap so metallic paints (Space Silver,
#    Titanio Satin, Obsidian Black) gleam with smooth, photographic studio gradients!
mat = new_material("M_ShowroomDome")
mat.set_editor_property("two_sided", True)
mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
dome_uv = node(mat, "TextureCoordinate", -960, 0)

output(node(mat, "Constant3Vector", -420, -240, constant=u.LinearColor(0.0012, 0.0015, 0.0022, 1.0)), "BASE_COLOR")
output(node(mat, "Constant", -420, -80, r=0.98), "ROUGHNESS")
output(node(mat, "Constant", -420, 40, r=0.0), "METALLIC")
output(node(mat, "Constant", -420, 160, r=0.0), "SPECULAR")

dome_emit = custom(
    mat, -420, 320, "Out-of-frame studio reflection cyclorama wrap",
    """
float ang = UV.x * 6.2831853;
float h = saturate(UV.y);
// Camera direction from studio center is (+0.78, -0.62) -> azimuth -0.67 rad.
// cosDiff = +1 directly behind camera (out of frame), -1 directly behind car (in frame!).
float2 dir = float2(cos(ang), sin(ang));
float2 camDir = normalize(float2(0.78, -0.62));
float frontMask = smoothstep(-0.05, 0.55, dot(dir, camDir));
// Soft studio scrim band behind the camera (sculpts smooth metallic reflections on doors & fenders)
float bandH = smoothstep(0.04, 0.24, h) * (1.0 - smoothstep(0.62, 0.92, h));
float frontScrim = frontMask * bandH * 0.42;
// Soft zenith ceiling bounce above camera frustum (gives smooth metallic roof & hood sheen)
float zenith = smoothstep(0.74, 0.98, h) * 0.34;
// Ultra-subtle cool horizon ambiance behind the car (barely visible, prevents flat black banding)
float backGlow = (1.0 - frontMask) * (1.0 - smoothstep(0.0, 0.28, h)) * 0.0035;
float3 warmStudio = float3(1.0, 0.985, 0.96);
float3 coolStudio = float3(0.78, 0.87, 1.0);
return warmStudio * (frontScrim + zenith) + coolStudio * backGlow;
""", 3, UV=dome_uv,
)
output(dome_emit, "EMISSIVE_COLOR")
save(mat)

# ------------------------------------------------------------------ M_ShowroomSoftbox
# Emissive softbox panel with feathered photographic diffuser falloff (placed strictly
# above camera frustum to draw crisp automotive light-bank highlights on paint & glass).
mat = new_material("M_ShowroomSoftbox")
mat.set_editor_property("two_sided", False)
mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
s_uv = node(mat, "TextureCoordinate", -900, 0)
s_col = node(mat, "VectorParameter", -900, -240, parameter_name="SoftboxColor",
             default_value=u.LinearColor(1.0, 0.985, 0.96, 1.0))
s_int = node(mat, "ScalarParameter", -900, 220, parameter_name="Intensity", default_value=3.2)

softbox_emit = custom(
    mat, -420, 0, "Feathered automotive softbox diffuser",
    """
float2 p = abs(UV - 0.5) * 2.0;
float edgeX = 1.0 - smoothstep(0.72, 1.0, p.x);
float edgeY = 1.0 - smoothstep(0.64, 1.0, p.y);
float hot = 0.72 + 0.28 * (1.0 - saturate(length(p) * 0.75));
return Color * Intensity * edgeX * edgeY * hot;
""", 3, UV=s_uv, Color=(s_col, ""), Intensity=s_int,
)
output(softbox_emit, "EMISSIVE_COLOR")
save(mat)

u.log("Showroom materials created successfully.")
