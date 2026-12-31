"""Generate /Game/Surface/M_ExhaustBackfire in a headless UE 5.9 Python commandlet.

Physically authored unlit additive GT3 exhaust detonation flame material:
- BLEND_ADDITIVE + MSM_UNLIT (pure optical light emission, zero opaque cartoon smoke/silhouettes)
- Natural ambient contrast: identical linear radiance reads restrained & subtle under Noon+Clear
  and vivid & dramatic under Dusk+Overcast (ACES Filmic + bloom threshold 1.90).
- Item 164 anti-ghosting hygiene: output_translucent_velocity=False, screen_space_reflections=False,
  allow_front_layer_translucency=False (zero TSR trailing ghosting, zero Lumen/DF cost).
- Dual mesh layers encoded in VertexColor.R:
    * R < 0.5 : 4-way crossed axial supersonic plasma fins (with grazing-angle fade so
                edge-on planes never show hard seams or star artifacts)
    * R >= 0.5: Recessed pipe-throat shock core disc (ensures crisp incandescent blue-white
                core with electric blue plasma rim even looking straight down the pipe).

Run headless:
  UnrealEditor-Cmd.exe UnrealTour.uproject -run=pythonscript \
      -script=Tools/Vehicle/CreateExhaustBackfireMaterial.py \
      -NullRHI -nosound -unattended -nosplash -nop4
"""
import unreal as u

edit = u.MaterialEditingLibrary
assets = u.EditorAssetLibrary

ASSET_DIR = "/Game/Surface"
ASSET_NAME = "M_ExhaustBackfire"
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
mat.set_editor_property("blend_mode", u.BlendMode.BLEND_ADDITIVE)
mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
mat.set_editor_property("two_sided", True)
mat.set_editor_property("allow_front_layer_translucency", False)
mat.set_editor_property("screen_space_reflections", False)
mat.set_editor_property("output_translucent_velocity", False)


def node(kind, x, y, **props):
    n = edit.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for k, v in props.items():
        n.set_editor_property(k, v)
    return n


def wire(a, b, key, out=""):
    if not edit.connect_material_expressions(a, out, b, key):
        raise ValueError(f"Bad connection: {a} -> {b} ({key})")


def scalar(name, value, x, y):
    return node("ScalarParameter", x, y, parameter_name=name, default_value=value)


def vec_param(name, rgba, x, y):
    return node("VectorParameter", x, y, parameter_name=name, default_value=u.LinearColor(*rgba))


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


uv0 = node("TextureCoordinate", -1200, -340, coordinate_index=0)
vc = node("VertexColor", -1200, -140)
cam_vec = node("CameraVectorWS", -1200, 60)
norm_ws = node("VertexNormalWS", -1200, 220)

core_rad = scalar("CoreRadiance", 0.0, -1200, 380)
tail_rad = scalar("TailRadiance", 0.0, -1200, 480)
len_norm = scalar("ActiveLengthNorm", 1.0, -1200, 580)
heat_phase = scalar("HeatPhase", 1.0, -1200, 680)
seed_phase = scalar("SeedPhase", 0.0, -1200, 780)

# Physically calibrated blackbody-inspired linear RGB chromaticities (ACES Filmic safe):
# - CoreColor: rich electric blue-cyan (~6000 K CH/C2 combustion radical emission) that reads
#              incandescent blue-white at the hot center and crisp blue around the shock rim.
# - MidColor : stoichiometric transition gold-amber (~2800 K)
# - TailColor: unburned hydrocarbon amber-orange tail (~1900 K)
core_col = vec_param("CoreColor", (0.18, 0.56, 1.72, 1.0), -1200, -560)
mid_col = vec_param("MidColor", (1.12, 0.54, 0.12, 1.0), -1200, -720)
tail_col = vec_param("TailColor", (1.18, 0.24, 0.012, 1.0), -1200, -880)

emissive_code = """
float totalRad = max(CoreRad, 0.0) + max(TailRad, 0.0);
if (totalRad <= 1e-4) return float3(0.0, 0.0, 0.0);

float isThroat = step(0.5, VC.r);
float tipOffset = VC.g * 17.3 + Seed * 31.7;
float heat = saturate(Heat);
float activeLen = clamp(LenNorm, 0.20, 1.0);

// === Branch A: Recessed Pipe-Throat Shock Disc (VC.r >= 0.5) ===
// Hybrid P0-3 (Contender C): Enforce continuous blackbody progression (never add low-G blue CoreCol
// directly onto low-G red TailCol, which caused the non-physical pink/magenta wheel-arch patch
// on the BMW M4 side-exit exhaust pipe under ACES!).
if (isThroat > 0.5)
{
    float2 p = (UV0 - 0.5) * 2.0;
    float r = length(p);
    float edgeMask = 1.0 - smoothstep(0.54, 0.94, r);
    float ang = atan2(p.y, p.x);
    float turb = 0.88 + 0.12 * sin(ang * 5.0 + tipOffset) * cos(r * 6.5 - tipOffset * 0.7);

    float coreEnv = exp(-r * r * 7.5) * edgeMask;
    float outerEnv = exp(-r * r * 2.4) * smoothstep(0.24, 0.78, r) * edgeMask * turb;
    float ndv = abs(dot(normalize(Nws), normalize(Vws)));
    float viewWeight = 0.28 + 0.72 * pow(saturate(ndv), 0.60);

    // Hot stoichiometric center transitions smoothly from incandescent blue-white (peak heat)
    // through warm white-gold into rich amber-orange rim with ZERO red+blue magenta overlap!
    float blueZone = smoothstep(0.55, 0.95, heat) * (1.0 - smoothstep(0.18, 0.44, r));
    float3 innerColor = lerp(float3(1.12, 0.88, 0.52), float3(0.76, 0.92, 1.18), blueZone);
    float3 rimColor = lerp(TailCol, MidCol, 0.55);
    float3 colCore = innerColor * (CoreRad * 0.88 * coreEnv * (0.42 + 0.58 * heat));
    float3 colRim  = rimColor   * (TailRad * 0.84 * outerEnv * (1.0 - blueZone * 0.95));
    return (colCore + colRim) * viewWeight;
}

// === Branch B: 4-Way Crossed Axial Supersonic Detonation Fins (VC.r < 0.5) ===
float u = UV0.x / activeLen;
if (u >= 1.0) return float3(0.0, 0.0, 0.0);

float vSigned = (UV0.y - 0.5) * 2.0;
float vAbs = abs(vSigned);

// Crisp supersonic axial shear flutter (no chunky blobs)
float t1 = sin(u * 16.0 - tipOffset * 1.3) * cos(vSigned * 5.5 + tipOffset * 0.6);
float t2 = sin(u * 31.0 + vSigned * 10.0 + tipOffset * 2.1);
float shearNoise = 0.5 + 0.30 * t1 + 0.20 * t2;

// Tight supersonic lance silhouette: starts inside bore (0.44), swells subtly at waist (0.72),
// pinches sharply to a clean spear tip (0.04) so there is zero X-star artifact from behind.
float widthEnv = lerp(0.44, 0.72, smoothstep(0.0, 0.20, u)) * (1.0 - smoothstep(0.20, 1.0, u) * 0.95);
widthEnv = max(widthEnv, 0.03);
float rNorm = vAbs / widthEnv;

// Layered radial profile: razor-hot inner core -> decoupled blue shock -> amber shear layer
float radialHot   = exp(-rNorm * rNorm * 9.5);
float radialBlue  = exp(-rNorm * rNorm * 4.2);
float radialTail  = exp(-rNorm * rNorm * 2.35);
float borderSafe  = (1.0 - smoothstep(0.70, 0.98, vAbs)) * (1.0 - smoothstep(0.84, 1.0, u));
float mouthFade   = smoothstep(0.0, 0.04, UV0.x);

// Subtle Mach-shock diamond pressure nodes at u ~ 0.13 and u ~ 0.34
float mach1 = exp(-pow((u - 0.13) / 0.09, 2.0));
float mach2 = 0.55 * exp(-pow((u - 0.34) / 0.12, 2.0));
float machBoost = 1.0 + (0.65 * mach1 + 0.38 * mach2) * heat;

float axialHot  = (1.0 - smoothstep(0.08, 0.34, u)) * (0.40 + 0.60 * heat);
// Decouple blue shock zone axially (u < 0.28) from amber tail (u > 0.24) to prevent pink/magenta overlap!
float axialBlue = (1.0 - smoothstep(0.10, 0.30, u)) * smoothstep(0.45, 0.90, heat);
float axialMid  = smoothstep(0.08, 0.24, u) * (1.0 - smoothstep(0.32, 0.76, u)) * (0.45 + 0.55 * heat);
float axialTail = smoothstep(0.22, 0.42, u) * (1.0 - smoothstep(0.45, 1.00, u)) * (0.74 + 0.26 * shearNoise);

// Smooth grazing fade eliminates hard plane creases when viewed edge-on (scaled for 4 fins).
float ndv = abs(dot(normalize(Nws), normalize(Vws)));
float finViewFade = smoothstep(0.16, 0.58, ndv) * 0.72;

float3 hotTerm  = float3(1.05, 0.94, 0.78) * (CoreRad * 0.74 * axialHot * radialHot * machBoost);
float3 blueTerm = lerp(float3(0.45, 0.78, 1.35), CoreCol, 0.55) * (CoreRad * 0.68 * axialBlue * radialBlue * machBoost);
float3 midTerm  = MidCol  * (CoreRad * 0.52 * axialMid * radialTail * (0.85 + 0.15 * shearNoise));
float3 tailTerm = TailCol * (TailRad * 1.18 * axialTail * radialTail * (0.78 + 0.34 * shearNoise));

return (hotTerm + blueTerm + midTerm + tailTerm) * borderSafe * mouthFade * finViewFade;
"""

emissive_node = custom(
    -420,
    -120,
    "Physically authored GT3 blue-white core to amber-orange exhaust detonation jet",
    emissive_code,
    3,
    UV0=uv0,
    VC=(vc, ""),
    Nws=norm_ws,
    Vws=cam_vec,
    CoreRad=core_rad,
    TailRad=tail_rad,
    LenNorm=len_norm,
    Heat=heat_phase,
    Seed=seed_phase,
    CoreCol=(core_col, ""),
    MidCol=(mid_col, ""),
    TailCol=(tail_col, ""),
)

if not edit.connect_material_property(emissive_node, "", u.MaterialProperty.MP_EMISSIVE_COLOR):
    raise ValueError("Failed to connect EMISSIVE_COLOR on M_ExhaustBackfire")

assert assets.save_loaded_asset(mat, False), "Failed to save M_ExhaustBackfire"
u.log("Saved /Game/Surface/M_ExhaustBackfire cleanly.")
