"""Generate /Game/Surface/M_ExhaustHeatHaze in a headless UE 5.9 Python commandlet.

Visuals 3.2B — Combustion GT3 Exhaust Heat-Haze Distortion Material (0 MB RT pool):
  - BLEND_TRANSLUCENT + MSM_UNLIT + RM_IndexOfRefraction using UE's existing SceneColor copy
    (strictly 0 new render targets, 0 MB RT pool, 0 shadow, 0 HWRT).
  - Ultra-low opacity (0.002 * mask) with zero emissive tint -> glass-clear thermal shimmer only.
  - Rising dual-octave convective turbulence waves flowing out of the pipe bore, feathered cleanly
    at all 4 quad edges and grazing angles so quad silhouettes are never visible.
  - Sampled MPC_TourWeather.ShowroomMask enforces 0.0 distortion in Showroom as a shader-level guard.

Run headless:
  UnrealEditor-Cmd.exe UnrealTour.uproject -run=pythonscript \
      -script=Tools/Vehicle/CreateExhaustHeatHazeMaterial.py \
      -NullRHI -nosound -unattended -nosplash -nop4
"""
import unreal as u

edit = u.MaterialEditingLibrary
assets = u.EditorAssetLibrary

ASSET_DIR = "/Game/Surface"
ASSET_NAME = "M_ExhaustHeatHaze"
ASSET_PATH = f"{ASSET_DIR}/{ASSET_NAME}"

mat = (
    assets.load_asset(ASSET_PATH)
    if assets.does_asset_exist(ASSET_PATH)
    else u.AssetToolsHelpers.get_asset_tools().create_asset(
        ASSET_NAME, ASSET_DIR, u.Material, u.MaterialFactoryNew()
    )
)
edit.delete_all_material_expressions(mat)

mat.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
mat.set_editor_property("two_sided", True)
mat.set_editor_property("allow_front_layer_translucency", False)
mat.set_editor_property("screen_space_reflections", False)
mat.set_editor_property("output_translucent_velocity", False)
if hasattr(u, "RefractionMode") and hasattr(u.RefractionMode, "RM_INDEX_OF_REFRACTION"):
    mat.set_editor_property("refraction_method", u.RefractionMode.RM_INDEX_OF_REFRACTION)


def node(kind, x, y, **props):
    n = edit.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for k, v in props.items():
        n.set_editor_property(k, v)
    return n


def wire(a, b, key, out=""):
    if not edit.connect_material_expressions(a, out, b, key):
        raise ValueError(f"Bad connection: {a} -> {b} ({key})")


def custom(x, y, label, code, size, **sources):
    inputs = []
    for name in sources:
        pin = u.CustomInput()
        pin.set_editor_property("input_name", name)
        inputs.append(pin)
    n = node(
        "Custom",
        x,
        y,
        description=label,
        code=code,
        inputs=inputs,
        output_type=getattr(u.CustomMaterialOutputType, "CMOT_FLOAT" + str(size)),
    )
    for name, source in sources.items():
        expr, ch = source if isinstance(source, tuple) else (source, "")
        wire(expr, n, name, ch)
    return n


weather_mpc = assets.load_asset("/Game/Rendering/MPC_TourWeather")
assert weather_mpc, "Missing /Game/Rendering/MPC_TourWeather"

uv0 = node("TextureCoordinate", -1100, -260, coordinate_index=0)
vc = node("VertexColor", -1100, -120)
cam_vec = node("CameraVectorWS", -1100, 20)
norm_ws = node("VertexNormalWS", -1100, 160)
haze_strength = node("ScalarParameter", -1100, 300, parameter_name="HazeStrength", default_value=0.0)
haze_phase = node("ScalarParameter", -1100, 420, parameter_name="HazePhase", default_value=0.0)
mpc_showroom = node("CollectionParameter", -1100, 540, collection=weather_mpc, parameter_name="ShowroomMask")
zero_col = node("Constant3Vector", -420, -280, constant=u.LinearColor(0.0, 0.0, 0.0, 1.0))

haze_code = """
float strength = saturate(HazeStrength) * saturate(Showroom);
if (strength <= 1e-4) return float2(0.0, 1.0);

float u = UV0.x;
float v = (UV0.y - 0.5) * 2.0;
float vAbs = abs(v);

// Soft teardrop thermal plume envelope: starts cleanly past tailpipe mouth, expands gently, fades to 0 at edges.
float envU = smoothstep(0.0, 0.14, u) * (1.0 - smoothstep(0.52, 1.0, u));
float widthEnv = lerp(0.52, 0.94, smoothstep(0.0, 0.80, u));
float envV = 1.0 - smoothstep(widthEnv * 0.42, widthEnv, vAbs);
float ndv = abs(dot(normalize(Nws), normalize(Vws)));
float viewFade = smoothstep(0.14, 0.52, ndv);
float mask = envU * envV * viewFade;
if (mask <= 1e-4) return float2(0.0, 1.0);

float seed = VC.g * 19.7;
float t = HazePhase;
// Dual-octave rising convective shimmer waves flowing rapidly down exhaust plume axis.
float w1 = sin(u * 19.0 - t * 14.5 + v * 5.2 + seed) * cos(v * 9.5 + u * 8.0 - t * 9.2);
float w2 = sin(u * 37.0 - t * 23.0 - v * 13.0 + seed * 1.7);
float wave = 0.62 * w1 + 0.38 * w2;

// P0-3 fix: keep IOR strictly >= 1.0 with subtle physical micro-shimmer (+0.0032 vs +/-0.022)
// so side-exit exhaust refraction (BMW M4 GT3 FR wheel arch) never tears black underbody pixels
// across adjacent tires or triggers grazing-angle total-internal-reflection speckles.
float ior = 1.0 + saturate(wave * 0.5 + 0.5) * strength * mask * 0.0032;
float op = clamp(0.0012 * mask * strength, 0.0, 0.006);
return float2(op, ior);
"""

haze_node = custom(
    -420,
    40,
    "Visuals 3.2B Combustion GT3 exhaust convective heat-haze refraction (0 MB RT pool)",
    haze_code,
    2,
    UV0=uv0,
    VC=(vc, ""),
    Nws=norm_ws,
    Vws=cam_vec,
    HazeStrength=haze_strength,
    HazePhase=haze_phase,
    Showroom=mpc_showroom,
)

op_mask = node("ComponentMask", -140, -20, r=True, g=False, b=False, a=False)
ior_mask = node("ComponentMask", -140, 100, r=False, g=True, b=False, a=False)
wire(haze_node, op_mask, "")
wire(haze_node, ior_mask, "")

assert edit.connect_material_property(zero_col, "", u.MaterialProperty.MP_EMISSIVE_COLOR)
assert edit.connect_material_property(op_mask, "", u.MaterialProperty.MP_OPACITY)
assert edit.connect_material_property(ior_mask, "", u.MaterialProperty.MP_REFRACTION)

assert assets.save_loaded_asset(mat, False), "Failed to save M_ExhaustHeatHaze"
u.log("Saved /Game/Surface/M_ExhaustHeatHaze cleanly.")
