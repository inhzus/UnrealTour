"""Standalone Track 1.0 Wave 2 Architectural, Cliff, Bridge, Armco & Crowd Materials.

100% decoupled from Tools/Track/Materials/TrackMaterialCore.py and all driving road/asphalt
materials (NEVER modifies or rebakes M_Circuit / M_*Asphalt / M_*Core / M_*Kerb / M_*Runoff!).

Outputs under /Game/Track/ArchKit/Materials/:
  Master Materials (Nanite + ISM fixed-function, zero WPO):
    - M_TrackArchParallaxGlass : Analytical single Ray-Box Interior Parallax shader
                                 (distance-gated 80..125 m, zero distant shimmer, zero geo cost,
                                  supports VIP Lounge / Hilton Hotel / Race Control monitor rooms)
    - M_TrackArchWeatheredBase : World-space biplanar 2K architectural PBR with wall-foot mud/sand
                                 splash, damp moss gradient, racing-height tyre scuffs, vertical
                                 rain grime, and optional precast panel joints (fixes Silverstone L23!)
    - M_TrackArdennesShaleCliff: 3D dipping stratified Ardennes shale/slate cliff rock shader
                                 (fracture strata normals, upward-ledge moss, wet seepage streaks)
    - M_TrackBridgeConcrete    : Weathered bridge box-girder concrete with formwork lift lines,
                                 water-drip tear stains below scuppers, and pier-foot moss
    - M_TrackWBeamArmco        : Galvanized 3D corrugated W-Beam Armco steel + zinc spangle + scuffs
    - M_TrackSpectatorCrowd    : Ultra-lightweight matte Nanite ISM seated crowd shader (zero WPO)

  Circuit Material Instances:
    - Silverstone (Hilton facade + parallax glass + Wing/Pit/Grandstand/Crowd)
    - Spa (Ardennes shale cliff + gabion wall + parallax glass + Crowd)
    - Suzuka (Crossover bridge concrete + crash pads + underpass LED + parallax glass + Crowd)
    - Monza (1955 Sopraelevata concrete + 3D W-Beam Armco + beveled Jersey wall + parallax glass + Tifosi Crowd)

Run headless via:
    UnrealEditor-Cmd.exe UnrealTour.uproject -RenderOffScreen -nullrhi -nosound -unattended \
        -nop4 -nosplash -stdout -run=pythonscript -script=<abs>/Tools/Track/TrackArchMaterials.py
"""

from __future__ import annotations

import sys
from pathlib import Path

import unreal as u

_TRACK_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TRACK_TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TRACK_TOOLS_DIR)
from TrackWetnessHelper import apply_trackside_wetness

DEST = "/Game/Track/ArchKit/Materials"
PBR = "/Game/Track/PBR"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary

WRAP = u.SamplerSourceMode.SSM_WRAP_WORLD_GROUP_SETTINGS


def load_tex(path: str):
    t = assets.load_asset(path)
    assert t, f"Missing required texture: {path}"
    return t


def load_mpc(path: str):
    return assets.load_asset(path) if assets.does_asset_exist(path) else None


def open_mat(name: str, *, two_sided: bool = False):
    path = f"{DEST}/{name}"
    mat = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, DEST, u.Material, u.MaterialFactoryNew())
    )
    edit.delete_all_material_expressions(mat)
    mat.set_editor_property("two_sided", two_sided)
    return mat


def save_mat(mat, *, nanite: bool = True, ism: bool = True):
    if nanite:
        edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    if ism:
        edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    u.log(f"TrackArchMaterials: saved {mat.get_path_name()}")


def node(mat, cls_name: str, x: int, y: int, **props):
    expr = edit.create_material_expression(mat, getattr(u, "MaterialExpression" + cls_name), x, y)
    for k, v in props.items():
        expr.set_editor_property(k, v)
    return expr


def wire(a, b, pin: str, out_ch: str = ""):
    assert edit.connect_material_expressions(a, out_ch, b, pin)


def out(expr, prop: str, ch: str = ""):
    assert edit.connect_material_property(expr, ch, getattr(u.MaterialProperty, "MP_" + prop))


def custom(mat, x: int, y: int, desc: str, code: str, size: int, **sources):
    inputs = []
    for sname in sources:
        pin = u.CustomInput()
        pin.set_editor_property("input_name", sname)
        inputs.append(pin)
    expr = node(
        mat,
        "Custom",
        x,
        y,
        description=desc,
        code=code,
        inputs=inputs,
        output_type=getattr(u.CustomMaterialOutputType, f"CMOT_FLOAT{size}"),
    )
    for sname, src in sources.items():
        n_expr, ch = src if isinstance(src, tuple) else (src, "")
        wire(n_expr, expr, sname, ch)
    return expr


def tex2d(mat, texture, uv_expr, x: int, y: int, stype):
    ts = node(
        mat,
        "TextureSample",
        x,
        y,
        texture=texture,
        sampler_type=stype,
        sampler_source=WRAP,
    )
    wire(uv_expr, ts, "UVs")
    return ts


def mpc_wetness(mat, mpc, x: int, y: int):
    if mpc is not None:
        return node(mat, "CollectionParameter", x, y, collection=mpc, parameter_name="GlobalWetness")
    return node(mat, "Constant", x, y, r=0.0)


def mpc_dusk_weight(mat, venue_mpc, x: int, y: int):
    if venue_mpc is not None:
        return node(mat, "CollectionParameter", x, y, collection=venue_mpc, parameter_name="DuskEmissiveWeight")
    return node(mat, "Constant", x, y, r=0.0)


def build_venue_lighting_mpc():
    """Create or update Track-owned MPC_TrackVenueLighting (decoupled from MPC_TourWeather)."""
    path = f"{DEST}/MPC_TrackVenueLighting"
    mpc = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(
            "MPC_TrackVenueLighting",
            DEST,
            u.MaterialParameterCollection,
            u.MaterialParameterCollectionFactoryNew(),
        )
    )
    assert mpc, f"Failed to create or load {path}"
    sp = u.CollectionScalarParameter()
    sp.set_editor_property("parameter_name", "DuskEmissiveWeight")
    sp.set_editor_property("default_value", 0.0)
    mpc.set_editor_property("scalar_parameters", [sp])
    mpc.set_editor_property("vector_parameters", [])
    assert assets.save_loaded_asset(mpc, False)
    u.log(f"TrackArchMaterials: saved {mpc.get_path_name()} (DuskEmissiveWeight default=0.0)")
    return mpc


def make_mi(name: str, parent, *, vectors: dict | None = None, scalars: dict | None = None, textures: dict | None = None):
    path = f"{DEST}/{name}"
    mi = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, DEST, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    )
    if not isinstance(mi, u.MaterialInstanceConstant):
        assets.delete_asset(path)
        mi = tools.create_asset(name, DEST, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    edit.set_material_instance_parent(mi, parent)
    for k, v in (vectors or {}).items():
        if len(v) == 3:
            v = (v[0], v[1], v[2], 1.0)
        edit.set_material_instance_vector_parameter_value(mi, k, u.LinearColor(*v))
    for k, v in (scalars or {}).items():
        edit.set_material_instance_scalar_parameter_value(mi, k, float(v))
    for k, v in (textures or {}).items():
        if v is not None:
            edit.set_material_instance_texture_parameter_value(mi, k, v)
    edit.update_material_instance(mi)
    assert assets.save_loaded_asset(mi, False)
    u.log(f"TrackArchMaterials: saved MI {path}")
    return mi


# ==============================================================================
# 1. M_TrackArchParallaxGlass — Single Ray-Box Interior Parallax + Distance Gate
#    + ToD-driven Dusk Static Emissive Venue Lighting (0 dynamic lights!)
# ==============================================================================
def build_parallax_glass_master(t_grime, mpc, venue_mpc):
    mat = open_mat("M_TrackArchParallaxGlass", two_sided=False)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_CLEAR_COAT)

    wpos = node(mat, "WorldPosition", -2000, -40)
    cpos = node(mat, "CameraPositionWS", -2000, 100)
    vnorm = node(mat, "VertexNormalWS", -2000, 240)
    camv = node(mat, "CameraVectorWS", -2000, 380)
    wet = mpc_wetness(mat, mpc, -2000, 520)
    dusk_w = mpc_dusk_weight(mat, venue_mpc, -2000, 640)

    p_tint = node(mat, "VectorParameter", -1520, -420, parameter_name="GlassTint", default_value=u.LinearColor(0.020, 0.036, 0.052, 1.0))
    p_icol = node(mat, "VectorParameter", -1520, -240, parameter_name="InteriorColor", default_value=u.LinearColor(0.14, 0.125, 0.105, 1.0))
    p_lit = node(mat, "ScalarParameter", -1520, -60, parameter_name="InteriorLightScale", default_value=0.30)
    p_rough = node(mat, "ScalarParameter", -1520, 60, parameter_name="Roughness", default_value=0.065)
    p_depth = node(mat, "ScalarParameter", -1520, 180, parameter_name="InteriorDepthM", default_value=3.40)
    p_pw = node(mat, "ScalarParameter", -1520, 300, parameter_name="PaneWidthM", default_value=2.40)
    p_ph = node(mat, "ScalarParameter", -1520, 420, parameter_name="PaneHeightM", default_value=3.10)
    p_mode = node(mat, "ScalarParameter", -1520, 540, parameter_name="StyleMode", default_value=0.0)

    uv_grime = custom(
        mat, -1520, 680, "Glass rain grime UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float h = (an.y >= an.x) ? p.x : p.y;
return float2(h / 7.5, p.z / 6.5);
""",
        2, Pos=wpos, N=vnorm,
    )
    s_grime = tex2d(mat, t_grime, uv_grime, -1180, 680, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

    # Single-step analytical Ray-Box Interior Mapping with 80..125 m distance gate
    glass_eval = custom(
        mat, -700, -140, "Wave 2 Analytical Single Ray-Box Interior Parallax",
        """
float3 p = Pos * 0.01;
float3 nW = normalize(N);
float3 an = abs(nW);
float horiz = (an.y >= an.x) ? p.x : p.y;
float vert = p.z;
float pw = max(PaneW, 0.8);
float ph = max(PaneH, 1.2);
float2 paneCoord = float2(horiz / pw, vert / ph);
float2 paneId = floor(paneCoord);
float2 paneUV = frac(paneCoord);
float h1 = frac(sin(dot(paneId, float2(127.1, 311.7))) * 43758.5453);
float h2 = frac(sin(dot(paneId, float2(269.5, 183.3))) * 43758.5453);
float h3 = frac(sin(dot(paneId, float2(419.2, 371.9))) * 43758.5453);

// Anti-aliased aluminum curtain-wall mullions + transom rail
float2 edgeD = min(paneUV, 1.0 - paneUV);
float fw = length(fwidth(paneCoord));
float frameVis = 1.0 - smoothstep(0.18, 0.72, fw);
float mullion = (1.0 - smoothstep(0.016, 0.036, min(edgeD.x, edgeD.y))) * frameVis;
// Subtle mid-height transom bar on hotel/office glazing
float transom = (1.0 - smoothstep(0.010, 0.024, abs(paneUV.y - 0.28))) * frameVis * step(0.5, Mode) * 0.75;
mullion = saturate(max(mullion, transom));

float3 viewDir = normalize(CamVec);
float NdotV = saturate(dot(nW, viewDir));
float fresnel = pow(1.0 - NdotV, 3.4);

// Distance degradation: full Ray-Box inside 80 m, smooth fade to cheap fallback by 125 m
float camDistCm = length(Pos - CamPos);
float parallaxVis = 1.0 - smoothstep(8000.0, 12500.0, camDistCm);
float dusk = saturate(DuskW);
// Track 3.0 Wave 0: calibrated warm Dusk room glow (prevents glaring white strips on Spa Bus Stop!)
float duskGain = lerp(1.0, 2.6, dusk);
float roomThresh = lerp(0.28, 0.24, dusk);

float3 intShade = IntCol * (0.45 + 0.35 * h1);
float3 emissiveCol = float3(0.0, 0.0, 0.0);

if (parallaxVis > 0.01)
{
    // Orthonormal tangent basis aligned to wall facade
    float3 fRight = (an.y >= an.x) ? float3(1.0, 0.0, 0.0) : float3(0.0, 1.0, 0.0);
    if (an.z > max(an.x, an.y)) fRight = float3(1.0, 0.0, 0.0);
    float3 fUp = normalize(cross(nW, fRight));
    if (fUp.z < 0.0) { fUp = -fUp; fRight = -fRight; }

    float3 rayIn = -viewDir;
    float rU = dot(rayIn, fRight);
    float rV = dot(rayIn, fUp);
    float rZ = max(dot(rayIn, -nW), 0.14);

    float depthNorm = clamp(RoomDepthM / ph, 0.55, 2.60);
    float tBack = depthNorm / rZ;
    float tWallX = (rU > 1e-4) ? ((1.0 - paneUV.x) / rU) : ((rU < -1e-4) ? (-paneUV.x / rU) : 1e5);
    float tSlabY = (rV > 1e-4) ? ((1.0 - paneUV.y) / rV) : ((rV < -1e-4) ? (-paneUV.y / rV) : 1e5);
    float tHit = min(tBack, min(tWallX, tSlabY));
    float2 hitUV = saturate(paneUV + float2(rU, rV) * tHit);
    float hitDepth = saturate((rZ * tHit) / depthNorm);

    bool isBack  = (tBack <= tWallX && tBack <= tSlabY);
    bool isCeil  = (!isBack && tSlabY <= tWallX && rV > 0.0);
    bool isFloor = (!isBack && tSlabY <= tWallX && rV <= 0.0);

    // Per-style room palette: 0=VIP Lounge, 1=Hotel (Hilton warm), 2=Race Control (cool monitors)
    float3 warmTint = IntCol * float3(1.16, 0.98, 0.78);
    float3 coolTint = IntCol * float3(0.82, 0.96, 1.14);
    float3 roomTint = (Mode > 1.5) ? lerp(coolTint, warmTint, 0.25 * h2)
                    : ((Mode > 0.5) ? lerp(warmTint, IntCol, 0.35 * h2)
                    : lerp(warmTint, coolTint, step(0.52, h2)));

    float depthAO = lerp(1.0, 0.38, hitDepth);
    float3 surfCol = roomTint * (0.58 + 0.44 * h1) * depthAO;
    float roomOn = step(roomThresh, h2);
    float3 lampTint = (Mode > 1.5) ? float3(0.82, 0.94, 1.08) : float3(1.05, 0.92, 0.72);

    if (isCeil)
    {
        float lightRect = smoothstep(0.16, 0.24, hitUV.x) * (1.0 - smoothstep(0.76, 0.84, hitUV.x))
                        * smoothstep(0.20, 0.32, hitDepth) * (1.0 - smoothstep(0.68, 0.80, hitDepth));
        surfCol *= 1.20;
        emissiveCol += lampTint * (lightRect * roomOn * LitScale * duskGain * parallaxVis);
    }
    else if (isFloor)
    {
        surfCol *= 0.58;
        emissiveCol += lampTint * (0.14 * roomOn * LitScale * dusk * parallaxVis);
    }
    else if (isBack)
    {
        float deskMask = 1.0 - smoothstep(0.30, 0.37, hitUV.y);
        float wallPanel = 0.86 + 0.14 * sin(hitUV.x * 12.566);
        surfCol *= lerp(wallPanel, 0.46, deskMask * 0.68);
        // Subtle dusk warm interior wall bounce so lit pit/hotel offices glow cleanly from trackside
        emissiveCol += lampTint * ((0.38 + 0.26 * hitUV.y) * roomOn * LitScale * 1.45 * dusk * parallaxVis);
        // Race Control telemetry screen bank glow or Hilton bedside warm lamp glow
        if (Mode > 1.5)
        {
            float monBand = smoothstep(0.38, 0.44, hitUV.y) * (1.0 - smoothstep(0.68, 0.74, hitUV.y));
            float monCell = step(0.12, frac(hitUV.x * 3.0)) * step(frac(hitUV.x * 3.0), 0.88);
            emissiveCol += float3(0.38, 0.68, 1.0) * (monBand * monCell * LitScale * 0.75 * duskGain * parallaxVis);
        }
        else if (Mode > 0.5 && h3 > 0.45)
        {
            float lampGlow = exp(-dot((hitUV - float2(0.25 + 0.5 * h1, 0.42)) * float2(3.5, 4.0), (hitUV - float2(0.25 + 0.5 * h1, 0.42)) * float2(3.5, 4.0)));
            emissiveCol += float3(1.0, 0.82, 0.54) * (lampGlow * LitScale * 0.85 * duskGain * parallaxVis);
        }
    }
    else
    {
        surfCol *= 0.80;
        emissiveCol += lampTint * (0.28 * roomOn * LitScale * 1.35 * dusk * parallaxVis);
    }

    // Hotel side drapes / office upper roller blinds
    float blindDrop = step(0.76 + 0.18 * h1, paneUV.y);
    float curtainSide = (Mode > 0.5 && Mode < 1.5) ? (step(paneUV.x, 0.14 * h3) + step(1.0 - 0.14 * h3, paneUV.x)) : 0.0;
    float cover = saturate(blindDrop * 0.42 + curtainSide * 0.55);
    surfCol = lerp(surfCol, float3(0.16, 0.15, 0.14), cover);
    emissiveCol *= (1.0 - cover * 0.65);
    intShade = lerp(intShade, surfCol, parallaxVis);
}

// Dusk far-distance (> 80 m) anti-aliased static emissive window fallback so distant pit buildings,
// race control towers & Hilton facades stay alive at Dusk with 0 dynamic lights and 0 shimmer.
if (dusk > 0.001 && parallaxVis < 0.99)
{
    float farRoomOn = step(0.42, h2);
    float vGrad = 0.55 + 0.45 * smoothstep(0.12, 0.86, paneUV.y);
    float farSoft = lerp(farRoomOn * vGrad, 0.36, smoothstep(0.35, 1.10, fw));
    float3 farTint = (Mode > 1.5) ? float3(0.74, 0.88, 1.02) : float3(1.08, 0.80, 0.48);
    emissiveCol += farTint * (farSoft * LitScale * 1.15 * dusk * (1.0 - parallaxVis));
}

float3 glassBase = lerp(Tint + intShade * (1.0 - fresnel) * 0.64, Tint * 0.72, fresnel);
glassBase = lerp(glassBase, float3(0.032, 0.035, 0.040), mullion);
glassBase = lerp(glassBase, glassBase + float3(0.020, 0.019, 0.018), Grime.r * 0.24 * (1.0 - mullion));
glassBase *= lerp(1.0, 0.84, Wet * 0.55);
float emisMask = (1.0 - fresnel * lerp(1.0, 0.45, dusk)) * (1.0 - mullion);
return float4(max(glassBase, 0.0), min(dot(emissiveCol, float3(0.333, 0.333, 0.333)) * emisMask, 3.6));
""",
        4,
        Pos=wpos, CamPos=cpos, N=vnorm, CamVec=camv,
        Tint=p_tint, IntCol=p_icol, LitScale=p_lit, RoomDepthM=p_depth,
        PaneW=p_pw, PaneH=p_ph, Mode=p_mode, Grime=(s_grime, "RGB"), Wet=wet, DuskW=dusk_w,
    )

    out(custom(mat, -260, -240, "Glass BaseColor", "return G.rgb;", 3, G=glass_eval), "BASE_COLOR")
    out(
        custom(
            mat, -260, -80, "Glass Interior Emissive",
            "float3 tint = (Mode > 1.5) ? float3(0.75, 0.90, 1.05) : float3(1.05, 0.92, 0.74); return tint * G.a;",
            3, G=glass_eval, Mode=p_mode,
        ),
        "EMISSIVE_COLOR",
    )
    out(
        custom(
            mat, -260, 80, "Tempered glass roughness + rain sheen",
            """
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
float2 paneId = floor(float2(horiz / max(PaneW, 0.8), p.z / max(PaneH, 1.2)));
float h = frac(sin(dot(paneId, float2(127.1, 311.7))) * 43758.5453);
float r = clamp(BaseR + (h - 0.5) * 0.04 + Grime.r * 0.12, 0.035, 0.34);
return lerp(r, max(0.03, r * 0.55), Wet * 0.75);
""",
            1, Pos=wpos, N=vnorm, BaseR=p_rough, PaneW=p_pw, PaneH=p_ph, Grime=(s_grime, "RGB"), Wet=wet,
        ),
        "ROUGHNESS",
    )
    out(node(mat, "Constant", -260, 220, r=0.14), "METALLIC")
    out(node(mat, "Constant", -260, 320, r=0.86), "SPECULAR")
    out(node(mat, "Constant", -260, 420, r=0.92), "CUSTOM_DATA0")
    out(node(mat, "Constant", -260, 520, r=0.04), "CUSTOM_DATA1")
    out(
        custom(
            mat, -260, 620, "Subtle per-pane normal bow",
            """
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
float2 paneId = floor(float2(horiz / max(PaneW, 0.8), p.z / max(PaneH, 1.2)));
float hx = frac(sin(dot(paneId, float2(127.1, 311.7))) * 43758.5453) - 0.5;
float hy = frac(sin(dot(paneId, float2(269.5, 183.3))) * 43758.5453) - 0.5;
return normalize(float3(hx * 0.025, hy * 0.025, 1.0));
""",
            3, Pos=wpos, N=vnorm, PaneW=p_pw, PaneH=p_ph,
        ),
        "NORMAL",
    )
    save_mat(mat)
    return mat


# ==============================================================================
# 2. M_TrackArchWeatheredBase — World-Space Biplanar + Wall-Foot Mud/Moss/Scuffs
#    + ToD-driven Dusk Emissive Boost (0 dynamic lights!)
# ==============================================================================
def build_arch_weathered_master(t_conc_n, t_conc_orm, t_grime, t_scuff, mpc, venue_mpc):
    mat = open_mat("M_TrackArchWeatheredBase", two_sided=False)

    wpos = node(mat, "WorldPosition", -2120, -60)
    vnorm = node(mat, "VertexNormalWS", -2120, 120)
    irand = node(mat, "PerInstanceRandom", -2120, 280)
    uv1 = node(mat, "TextureCoordinate", -2120, 420, coordinate_index=1)
    wet = mpc_wetness(mat, mpc, -2120, 560)
    dusk_w = mpc_dusk_weight(mat, venue_mpc, -2120, 680)

    p_col = node(mat, "VectorParameter", -1420, -520, parameter_name="BaseColor", default_value=u.LinearColor(0.36, 0.35, 0.33, 1.0))
    p_col2 = node(mat, "VectorParameter", -1420, -340, parameter_name="SecondaryColor", default_value=u.LinearColor(0.28, 0.27, 0.25, 1.0))
    p_emis = node(mat, "VectorParameter", -1420, -160, parameter_name="Emissive", default_value=u.LinearColor(0.0, 0.0, 0.0, 1.0))
    p_dusk_boost = node(mat, "ScalarParameter", -1420, -60, parameter_name="DuskEmissiveBoost", default_value=0.0)
    p_rough = node(mat, "ScalarParameter", -1420, 20, parameter_name="Roughness", default_value=0.82)
    p_metal = node(mat, "ScalarParameter", -1420, 120, parameter_name="Metallic", default_value=0.0)
    p_spec = node(mat, "ScalarParameter", -1420, 220, parameter_name="Specular", default_value=0.38)
    p_tile = node(mat, "ScalarParameter", -1420, 320, parameter_name="DetailTileM", default_value=2.4)
    p_nstr = node(mat, "ScalarParameter", -1420, 420, parameter_name="NormalStrength", default_value=0.92)
    p_rbase = node(mat, "ScalarParameter", -1420, 520, parameter_name="DetailRoughBase", default_value=0.84)
    p_rain = node(mat, "ScalarParameter", -1420, 620, parameter_name="RainGrimeStrength", default_value=0.44)
    p_splash = node(mat, "ScalarParameter", -1420, 720, parameter_name="BaseSplashStrength", default_value=0.48)
    p_moss = node(mat, "ScalarParameter", -1420, 820, parameter_name="BaseMossStrength", default_value=0.36)
    p_scuff = node(mat, "ScalarParameter", -1420, 920, parameter_name="TyreScuffStrength", default_value=0.22)
    p_panel = node(mat, "ScalarParameter", -1420, 1020, parameter_name="PanelGridMode", default_value=0.0)
    p_use_uv1h = node(mat, "ScalarParameter", -1420, 1120, parameter_name="UseUV1Height", default_value=0.0)

    uv_near = custom(
        mat, -1680, -40, "Biplanar near detail UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float2 uv = (an.z >= an.x && an.z >= an.y) ? p.xy : ((an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z));
return uv / max(TileM, 0.25);
""",
        2, Pos=wpos, N=vnorm, TileM=p_tile,
    )
    uv_mid = custom(
        mat, -1680, 120, "Biplanar mid detail UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float2 uv = (an.z >= an.x && an.z >= an.y) ? p.xy : ((an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z));
return float2(0.866 * uv.x - 0.500 * uv.y, 0.500 * uv.x + 0.866 * uv.y) / (max(TileM, 0.25) * 3.1);
""",
        2, Pos=wpos, N=vnorm, TileM=p_tile,
    )
    uv_grime = custom(
        mat, -1680, 280, "Architectural vertical grime UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
return float2(horiz / 7.2, p.z / 6.2);
""",
        2, Pos=wpos, N=vnorm,
    )
    uv_scuff = custom(
        mat, -1680, 440, "Architectural tyre scuff UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
float hCm = (UseUV1H > 0.5) ? UV1.x : max(Pos.z, 0.0);
return float2(horiz / 11.0, saturate(hCm / 120.0));
""",
        2, Pos=wpos, N=vnorm, UV1=uv1, UseUV1H=p_use_uv1h,
    )

    det_n = node(
        mat, "TextureSampleParameter2D", -1140, -100,
        texture=t_conc_n, parameter_name="DetailNormal",
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL, sampler_source=WRAP,
    )
    wire(uv_near, det_n, "UVs")
    det_n_mid = node(
        mat, "TextureSampleParameter2D", -1140, 80,
        texture=t_conc_n, parameter_name="DetailNormalMid",
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL, sampler_source=WRAP,
    )
    wire(uv_mid, det_n_mid, "UVs")
    det_orm = node(
        mat, "TextureSampleParameter2D", -1140, 260,
        texture=t_conc_orm, parameter_name="DetailORM",
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_MASKS, sampler_source=WRAP,
    )
    wire(uv_near, det_orm, "UVs")

    s_grime = tex2d(mat, t_grime, uv_grime, -1140, 440, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    s_scuff = tex2d(mat, t_scuff, uv_scuff, -1140, 620, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

    # Pack masks: x=splash, y=rainGrime, z=tyreScuff, w=baseMoss
    w_masks = custom(
        mat, -760, 260, "Wall-foot mud/moss/tyre-scuff & rain-grime masks",
        """
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
float hCm = (UseUV1H > 0.5) ? UV1.x : (Pos.z - floor(Pos.z / 5000.0) * 0.0);
// Use UV1.x when available (Silverstone Venue L23/L50!), else world-Z relative to near ground band
float baseBand = (UseUV1H > 0.5) ? (1.0 - smoothstep(-8.0, 118.0, hCm)) : (1.0 - smoothstep(-15.0, 130.0, frac(Pos.z * 0.0001) * 10000.0));
float lowZone = (UseUV1H > 0.5) ? (1.0 - smoothstep(-4.0, 92.0, hCm)) : (1.0 - smoothstep(-10.0, 95.0, max(Pos.z, 0.0)));
float splash = saturate(baseBand * SplashStr * (0.68 + 0.52 * Grime.g) * isVert);
float moss = saturate(lowZone * MossStr * smoothstep(0.30, 0.78, Grime.g * 0.65 + Grime.b * 0.55) * isVert);
float rain = saturate(Grime.r * RainStr * isVert);
float scuffBand = smoothstep(22.0, 36.0, hCm) * (1.0 - smoothstep(82.0, 108.0, hCm)) * isVert;
float scuff = saturate(Scuff.r * ScuffStr * ((UseUV1H > 0.5) ? scuffBand : isVert * 0.65));
return float4(splash, rain, scuff, moss);
""",
        4, Pos=wpos, N=vnorm, UV1=uv1, UseUV1H=p_use_uv1h,
        Grime=(s_grime, "RGB"), Scuff=(s_scuff, "RGB"),
        SplashStr=p_splash, MossStr=p_moss, RainStr=p_rain, ScuffStr=p_scuff,
    )

    base_col = custom(
        mat, -380, -280, "Weathered arch albedo + optional Hilton precast cladding panels + wall-foot moss/splash",
        """
float3 col = Col;
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));

// PanelGridMode > 0.5: Modern architectural precast facade panels + dark floor spandrel bands (Silverstone Hilton L23!)
if (PanelMode > 0.5)
{
    float floorCoord = p.z / 3.60;
    float floorFrac = frac(floorCoord);
    float floorId = floor(floorCoord);
    float bayCoord = horiz / 3.20;
    float bayFrac = frac(bayCoord);
    float bayId = floor(bayCoord);
    float ph = frac(sin(dot(float2(bayId, floorId), float2(127.1, 311.7))) * 43758.5453);

    float fw = length(fwidth(float2(bayCoord, floorCoord)));
    float seamVis = 1.0 - smoothstep(0.15, 0.65, fw);
    float vSeam = (1.0 - smoothstep(0.012, 0.028, min(bayFrac, 1.0 - bayFrac))) * seamVis;
    float hSeam = (1.0 - smoothstep(0.012, 0.028, min(floorFrac, 1.0 - floorFrac))) * seamVis;
    // Crisp architectural concrete/champagne spandrel band at floor slabs
    float spandrel = smoothstep(0.03, 0.06, floorFrac) * (1.0 - smoothstep(0.20, 0.24, floorFrac));
    // Roof mechanical parapet cap
    float isRoof = smoothstep(0.65, 0.85, N.z);
    float3 facadeCol = lerp(Col, Col2, spandrel * 0.82 + (ph - 0.5) * 0.16);
    facadeCol *= (1.0 - max(vSeam, hSeam) * 0.34);
    col = lerp(facadeCol, Col2 * 0.76, isRoof);
}

// Cap FIA daylight albedo <= 0.60 linear
float maxC = max(col.r, max(col.g, col.b));
if (maxC > 0.60) col *= (0.60 / maxC);

float fwW = length(fwidth(Pos.xyz) * 0.01);
float detailVis = 1.0 - smoothstep(0.32, 2.20, fwW);
float microAO = lerp(1.0, lerp(0.72, 1.10, ORM.r), detailVis * 0.90);
float macroTone = (0.91 + 0.18 * (Grime.b - 0.5)) * (0.95 + 0.10 * (Rand - 0.5));
col *= microAO * macroTone;

// Wall-foot weathering: mud/sand splash + organic green moss + vertical rain streaks + tyre scuffs
col = lerp(col, col * float3(0.48, 0.44, 0.38) + float3(0.018, 0.015, 0.011), Masks.x * 0.78);
col = lerp(col, col * float3(0.42, 0.58, 0.32) + float3(0.010, 0.018, 0.007), Masks.w * 0.72);
col = lerp(col, col * float3(0.52, 0.52, 0.49), Masks.y * 0.74);
col = lerp(col, float3(0.020, 0.020, 0.023), Masks.z * 0.82);

// Wet darkening in rain (read-only MPC_TourWeather)
col *= lerp(1.0, 0.58, Wet * 0.78);
return max(col, 0.0);
""",
        3, Col=p_col, Col2=p_col2, Pos=wpos, N=vnorm, ORM=(det_orm, "RGB"),
        Grime=(s_grime, "RGB"), Rand=irand, Masks=w_masks, PanelMode=p_panel, Wet=wet,
    )
    out(base_col, "BASE_COLOR")

    rough_expr = custom(
        mat, -380, -40, "Weathered arch roughness + rain sheen",
        """
float fw = length(fwidth(Pos.xyz) * 0.01);
float detailVis = 1.0 - smoothstep(0.25, 1.80, fw);
float r = BaseR + (ORM.g - RBase) * 0.52 * detailVis + (Grime.b - 0.5) * 0.14;
r += Masks.y * 0.10 + Masks.w * 0.12;
r = lerp(r, 0.88, Masks.z * 0.75);
r = lerp(r, max(0.24, r * 0.48), Wet * 0.80);
return clamp(r, 0.14, 0.98);
""",
        1, Pos=wpos, BaseR=p_rough, RBase=p_rbase, ORM=(det_orm, "RGB"), Grime=(s_grime, "RGB"), Masks=w_masks, Wet=wet,
    )
    out(rough_expr, "ROUGHNESS")

    metal_expr = custom(
        mat, -380, 120, "Weathered arch metallic",
        "float damp = 1.0 - saturate(Masks.x * 0.55 + Masks.y * 0.45 + Masks.z * 0.85 + Masks.w * 0.70); return saturate(M * damp);",
        1, M=p_metal, Masks=w_masks,
    )
    out(metal_expr, "METALLIC")
    out(p_spec, "SPECULAR")
    emis_expr = custom(
        mat, -380, 200, "ToD-driven Dusk architectural emissive boost (0 dynamic lights)",
        "return Emis * (1.0 + max(Boost, 0.0) * saturate(DuskW));",
        3, Emis=p_emis, Boost=p_dusk_boost, DuskW=dusk_w,
    )
    out(emis_expr, "EMISSIVE_COLOR")

    norm_expr = custom(
        mat, -380, 280, "Dual-scale world biplanar architectural normal",
        """
float fw = length(fwidth(Pos.xyz) * 0.01);
float nearFade = 1.0 - smoothstep(0.08, 0.65, fw);
float midFade  = 1.0 - smoothstep(0.45, 2.45, fw);
float2 n = DetN.xy * (Str * 0.92 * nearFade) + DetNMid.xy * (Str * 0.55 * midFade);
return normalize(float3(n, 1.0));
""",
        3, Pos=wpos, DetN=(det_n, "RGB"), DetNMid=(det_n_mid, "RGB"), Str=p_nstr,
    )
    out(norm_expr, "NORMAL")
    save_mat(mat)
    return mat


# ==============================================================================
# 3. M_TrackArdennesShaleCliff — 3D Stratified Devonian Shale Rock (Spa Eau Rouge)
# ==============================================================================
def build_ardennes_shale_master(t_rock_b, t_rock_n, t_rock_orm, t_grime, mpc):
    mat = open_mat("M_TrackArdennesShaleCliff", two_sided=False)

    wpos = node(mat, "WorldPosition", -2000, -40)
    vnorm = node(mat, "VertexNormalWS", -2000, 140)
    irand = node(mat, "PerInstanceRandom", -2000, 300)
    wet = mpc_wetness(mat, mpc, -2000, 440)

    p_tint = node(mat, "VectorParameter", -1440, -340, parameter_name="RockTint", default_value=u.LinearColor(0.50, 0.50, 0.49, 1.0))
    p_moss = node(mat, "ScalarParameter", -1440, -160, parameter_name="MossAmount", default_value=0.50)
    p_strata = node(mat, "ScalarParameter", -1440, -40, parameter_name="StrataStrength", default_value=0.38)

    # Dipping Ardennes Devonian shale bedding (16-degree geological tilt!)
    uv_strata = custom(
        mat, -1620, -20, "Dipping Ardennes shale strata biplanar UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float h = (an.y >= an.x) ? p.x : p.y;
float dipZ = p.z + h * 0.28;
return float2(h / 4.2, dipZ / 2.6);
""",
        2, Pos=wpos, N=vnorm,
    )
    uv_macro = custom(
        mat, -1620, 160, "Shale macro seepage & moss UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float h = (an.y >= an.x) ? p.x : p.y;
return float2(h / 9.5, p.z / 7.5);
""",
        2, Pos=wpos, N=vnorm,
    )

    s_rb = tex2d(mat, t_rock_b, uv_strata, -1180, -200, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    s_rn = tex2d(mat, t_rock_n, uv_strata, -1180, -20, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    s_ro = tex2d(mat, t_rock_orm, uv_strata, -1180, 160, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    s_gr = tex2d(mat, t_grime, uv_macro, -1180, 340, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

    shale_col = custom(
        mat, -540, -180, "Ardennes Devonian shale cliff albedo with bedding strata, moss ledges & wet seepage",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float h = (an.y >= an.x) ? p.x : p.y;
float dipZ = p.z + h * 0.28;

// Non-periodic organic Devonian shale variation (Track 1.1 Wave 1: softened periodic bands -> zero stripes!)
float warp = Grime.b * 4.2 + Grime.g * 2.6 + RockORM.b * 1.8;
float band1 = sin(dipZ * 2.6 + warp);
float band2 = sin(dipZ * 6.2 - warp * 1.3 + h * 0.35);
float strata = saturate(0.5 + 0.24 * band1 + 0.14 * band2 + 0.18 * (Grime.g - 0.5));
float3 slateDark = float3(0.118, 0.125, 0.134);
float3 slateMid  = float3(0.205, 0.204, 0.194);
float3 ochreVein = float3(0.255, 0.214, 0.158);
float3 strataCol = lerp(slateDark, lerp(slateMid, ochreVein, smoothstep(0.62, 0.94, strata)), strata);

// Blend calibrated rock detail texture with organic sedimentary variation
float rockLum = max(dot(RockBase, float3(0.3, 0.59, 0.11)), 0.04);
float3 rockDetail = RockBase / rockLum;
float3 col = lerp(RockBase * Tint * 2.05, strataCol * lerp(float3(1.0, 1.0, 1.0), rockDetail, 0.62) * Tint * 1.42, StrataStr * 0.65);
col *= lerp(0.78, 1.16, RockORM.r) * (0.92 + 0.16 * (Rand - 0.5));

// Vertical groundwater seepage dark streaks down cliff faces
float seep = Grime.r * (1.0 - smoothstep(0.45, 0.78, abs(N.z)));
col *= (1.0 - seep * 0.28);

// Natural Ardennes olive-green moss ONLY on truly horizontal top ledges & upper crest
float upLedge = smoothstep(0.68, 0.90, N.z);
float mossMask = saturate(upLedge * MossAmt * smoothstep(0.32, 0.78, Grime.g * 0.65 + RockORM.b * 0.55));
float3 mossCol = float3(0.048, 0.086, 0.030) * (0.85 + 0.30 * Grime.b);
col = lerp(col, mossCol, mossMask * 0.78);

// Wet rock darkening
col *= lerp(1.0, 0.58, saturate(Wet * 0.85 + seep * 0.28));
return max(col, 0.0);
""",
        3, Pos=wpos, N=vnorm, Rand=irand, RockBase=(s_rb, "RGB"), RockORM=(s_ro, "RGB"),
        Grime=(s_gr, "RGB"), Tint=p_tint, MossAmt=p_moss, StrataStr=p_strata, Wet=wet,
    )
    out(shale_col, "BASE_COLOR")

    shale_r = custom(
        mat, -540, 40, "Ardennes shale roughness",
        """
float seep = Grime.r * (1.0 - smoothstep(0.45, 0.78, abs(N.z)));
float r = clamp(0.86 + (RockORM.g - 0.82) * 0.55 - seep * 0.16, 0.36, 0.96);
return lerp(r, max(0.26, r * 0.46), Wet * 0.85);
""",
        1, N=vnorm, RockORM=(s_ro, "RGB"), Grime=(s_gr, "RGB"), Wet=wet,
    )
    out(shale_r, "ROUGHNESS")
    out(node(mat, "Constant", -540, 180, r=0.0), "METALLIC")
    out(node(mat, "Constant", -540, 280, r=0.28), "SPECULAR")

    shale_n = custom(
        mat, -540, 400, "Ardennes fractured dipping shale normal",
        """
float fw = length(fwidth(Pos.xyz) * 0.01);
float nearFade = 1.0 - smoothstep(0.10, 0.90, fw);
float midFade  = 1.0 - smoothstep(0.55, 3.00, fw);
float3 p = Pos * 0.01;
float3 an = abs(N);
float h = (an.y >= an.x) ? p.x : p.y;
float dipZ = p.z + h * 0.28;
float strataRidge = cos(dipZ * 6.5 + Grime.g * 4.5) * 0.065 * StrataStr * (nearFade + 0.4 * midFade);
float2 n = RockN.xy * (1.12 * nearFade + 0.58 * midFade) + float2(0.0, strataRidge);
return normalize(float3(n, 1.0));
""",
        3, Pos=wpos, N=vnorm, RockN=(s_rn, "RGB"), Grime=(s_gr, "RGB"), StrataStr=p_strata,
    )
    out(shale_n, "NORMAL")
    save_mat(mat)
    return mat


# ==============================================================================
# 4. M_TrackBridgeConcrete — Box-Girder Concrete + Formwork Tie-Holes + Splash/Spalling
# ==============================================================================
def build_bridge_concrete_master(t_conc_b, t_conc_n, t_conc_orm, t_grime, t_scuff, mpc):
    mat = open_mat("M_TrackBridgeConcrete", two_sided=False)

    wpos = node(mat, "WorldPosition", -2000, -40)
    vnorm = node(mat, "VertexNormalWS", -2000, 140)
    uv0 = node(mat, "TextureCoordinate", -2000, 260, coordinate_index=0)
    wet = mpc_wetness(mat, mpc, -2000, 380)

    p_col = node(mat, "VectorParameter", -1440, -340, parameter_name="BaseColor", default_value=u.LinearColor(0.28, 0.275, 0.26, 1.0))
    p_drip = node(mat, "ScalarParameter", -1440, -160, parameter_name="WaterStreakStrength", default_value=0.78)
    p_age = node(mat, "ScalarParameter", -1440, -40, parameter_name="AgePatina", default_value=0.60)
    p_splash = node(mat, "ScalarParameter", -1440, 80, parameter_name="FootSplashStrength", default_value=0.64)
    p_scuff = node(mat, "ScalarParameter", -1440, 200, parameter_name="ScuffStrength", default_value=0.35)

    uv_form = custom(
        mat, -1620, -20, "Bridge concrete formwork biplanar UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float2 uv = (an.z >= an.x && an.z >= an.y) ? p.xy : ((an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z));
return uv / 2.4;
""",
        2, Pos=wpos, N=vnorm,
    )
    uv_drip = custom(
        mat, -1620, 160, "Bridge rainwater drip tear-stain UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float h = (an.y >= an.x) ? p.x : p.y;
return float2(h / 4.8, p.z / 5.4);
""",
        2, Pos=wpos, N=vnorm,
    )
    uv_scuff = custom(
        mat, -1620, 320, "Bridge wall barrier-height scuff UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float h = (an.y >= an.x) ? p.x : p.y;
return float2(h / 10.5, saturate(UV0.y));
""",
        2, Pos=wpos, N=vnorm, UV0=uv0,
    )

    s_cb = tex2d(mat, t_conc_b, uv_form, -1180, -260, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    s_cn = tex2d(mat, t_conc_n, uv_form, -1180, -100, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    s_co = tex2d(mat, t_conc_orm, uv_form, -1180, 60, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    s_gr = tex2d(mat, t_grime, uv_drip, -1180, 240, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    s_sc = tex2d(mat, t_scuff, uv_scuff, -1180, 400, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

    b_col = custom(
        mat, -540, -180, "Track 1.1 CC0 bridge concrete: formwork tie-holes, wall-foot splash, spalling & scuffs",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float h = (an.y >= an.x) ? p.x : p.y;
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
float isSoffit = smoothstep(-0.45, -0.85, N.z);

// Blend calibrated 2K CC0 concrete_layers_02 albedo mottling (mean ~0.24) with circuit tint
float3 cc0Factor = clamp(ConcBase / 0.240, 0.62, 1.38);

// Horizontal poured concrete formwork lift lines every 1.25 m + vertical joint every 4.0 m + tie-rod holes
float fw = length(fwidth(float2(h, p.z)));
float seamVis = 1.0 - smoothstep(0.18, 0.78, fw);
float liftLine = (1.0 - smoothstep(0.010, 0.028, abs(frac(p.z / 1.25) - 0.5) * 2.0)) * seamVis * isVert;
float jointLine = (1.0 - smoothstep(0.008, 0.022, abs(frac(h / 4.0) - 0.5) * 2.0)) * seamVis * isVert;
float2 tieCell = (frac(float2(h / 1.333, p.z / 1.25)) - 0.5) * float2(1.333, 1.25);
float tieDist = length(tieCell);
float tieHole = (1.0 - smoothstep(0.022, 0.044, tieDist)) * seamVis * isVert;
// Subtle rust/mineral bleed streak dripping 25 cm directly below each tie-rod hole
float tieDrip = (1.0 - smoothstep(0.012, 0.040, abs(tieCell.x)))
              * smoothstep(0.02, -0.02, tieCell.y) * smoothstep(-0.32, -0.04, tieCell.y)
              * seamVis * isVert * (0.45 + 0.55 * Grime.r);

float3 col = Col * lerp(float3(1.0, 1.0, 1.0), cc0Factor, 0.72) * lerp(0.70, 1.10, ORM.r) * (0.86 + 0.24 * (Grime.b - 0.5));
col *= (1.0 - liftLine * 0.26 - jointLine * 0.34 - tieHole * 0.48);
col = lerp(col, col * float3(0.56, 0.48, 0.40), tieDrip * 0.46);

// Prominent vertical rainwater tear-stain streaks hanging down girder & pier faces
float tearWave = smoothstep(0.28, 0.80, Grime.r) * (0.65 + 0.35 * sin(h * 1.9 + Grime.g * 4.0));
float tearStreak = saturate(tearWave * DripStr * isVert);
col = lerp(col, col * float3(0.42, 0.41, 0.38), tearStreak * 0.86);

// Wall-foot road-dust / damp silt splash (0..65 cm above wing-wall / pier base using UV0.y)
float baseBand = (1.0 - smoothstep(0.02, 0.34, saturate(UV0.y))) * isVert;
float footSplash = saturate(baseBand * SplashStr * (0.58 + 0.62 * Grime.g));
col = lerp(col, col * float3(0.44, 0.41, 0.36) + float3(0.012, 0.010, 0.008), footSplash * 0.82);

// Racing-height tyre-rub scuff streaks along wing walls & lower barriers
float scuffBand = smoothstep(0.10, 0.22, saturate(UV0.y)) * (1.0 - smoothstep(0.58, 0.78, saturate(UV0.y))) * isVert;
float scuffAmt = saturate(Scuff.r * scuffBand * ScuffStr);
col = lerp(col, float3(0.022, 0.022, 0.025), scuffAmt * 0.74);

// Historic concrete spalling / exposed aggregate flaking + lichen patina (strong on 1955 Monza Sopraelevata!)
float spallMask = smoothstep(0.62, 0.86, Grime.g * 0.62 + (1.0 - ORM.b) * 0.52) * smoothstep(0.35, 0.90, Age);
col = lerp(col, col * float3(0.58, 0.55, 0.50) + float3(0.014, 0.013, 0.010), spallMask * 0.64);
float patina = smoothstep(0.48, 0.82, Grime.g) * Age;
col = lerp(col, col * float3(0.62, 0.67, 0.50) + float3(0.015, 0.019, 0.009), patina * 0.58);

// Underside soffit natural occlusion darkening (deeper box-girder underside shadow)
col *= lerp(1.0, 0.54, isSoffit);
col *= lerp(1.0, 0.56, Wet * 0.82);
return max(col, 0.0);
""",
        3, Col=p_col, Pos=wpos, N=vnorm, UV0=uv0, ConcBase=(s_cb, "RGB"), ORM=(s_co, "RGB"),
        Grime=(s_gr, "RGB"), Scuff=(s_sc, "RGB"), DripStr=p_drip, Age=p_age, SplashStr=p_splash, ScuffStr=p_scuff, Wet=wet,
    )
    out(b_col, "BASE_COLOR")

    b_r = custom(
        mat, -540, 40, "Bridge concrete roughness (spalling, splash & scuffs)",
        """
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
float spall = smoothstep(0.62, 0.86, Grime.g * 0.62 + (1.0 - ORM.b) * 0.52) * smoothstep(0.35, 0.90, Age);
float r = clamp(0.86 + (ORM.g - 0.85) * 0.58 + Grime.r * 0.08 + spall * 0.07, 0.44, 0.98);
r = lerp(r, 0.88, saturate(Scuff.r * ScuffStr * isVert) * 0.65);
return lerp(r, max(0.30, r * 0.50), Wet * 0.82);
""",
        1, N=vnorm, ORM=(s_co, "RGB"), Grime=(s_gr, "RGB"), Scuff=(s_sc, "RGB"), Age=p_age, ScuffStr=p_scuff, Wet=wet,
    )
    out(b_r, "ROUGHNESS")
    out(node(mat, "Constant", -540, 180, r=0.0), "METALLIC")
    out(node(mat, "Constant", -540, 280, r=0.28), "SPECULAR")

    b_n = custom(
        mat, -540, 400, "Bridge concrete CC0 formwork + tie-hole recess normal",
        """
float fw = length(fwidth(Pos.xyz) * 0.01);
float nearFade = 1.0 - smoothstep(0.08, 0.72, fw);
float midFade  = 1.0 - smoothstep(0.45, 2.40, fw);
float3 p = Pos * 0.01;
float3 an = abs(N);
float h = (an.y >= an.x) ? p.x : p.y;
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
float2 tieCell = (frac(float2(h / 1.333, p.z / 1.25)) - 0.5) * float2(1.333, 1.25);
float tieRing = smoothstep(0.015, 0.036, length(tieCell)) * (1.0 - smoothstep(0.036, 0.060, length(tieCell))) * nearFade * isVert;
float2 tieGrad = normalize(tieCell + 1e-4) * (tieRing * 0.32);
return normalize(float3(ConcN.xy * (1.15 * nearFade + 0.58 * midFade) + tieGrad, 1.0));
""",
        3, Pos=wpos, N=vnorm, ConcN=(s_cn, "RGB"),
    )
    out(b_n, "NORMAL")
    save_mat(mat)
    return mat


# ==============================================================================
# 5. M_TrackWBeamArmco — 3D Galvanized W-Beam Steel Guardrail + Tyre Scuffs
# ==============================================================================
def build_wbeam_armco_master(t_steel_n, t_steel_orm, t_scuff, t_grime, mpc):
    mat = open_mat("M_TrackWBeamArmco", two_sided=False)

    wpos = node(mat, "WorldPosition", -2000, -40)
    vnorm = node(mat, "VertexNormalWS", -2000, 140)
    wet = mpc_wetness(mat, mpc, -2000, 300)

    p_col = node(mat, "VectorParameter", -1440, -280, parameter_name="SteelTint", default_value=u.LinearColor(0.44, 0.46, 0.48, 1.0))

    uv_st = custom(
        mat, -1620, -20, "Armco steel biplanar UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float2 uv = (an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z);
return uv / 1.15;
""",
        2, Pos=wpos, N=vnorm,
    )
    uv_sc = custom(
        mat, -1620, 160, "Armco scuff UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float h = (an.y >= an.x) ? p.x : p.y;
return float2(h / 9.5, frac(p.z * 0.85));
""",
        2, Pos=wpos, N=vnorm,
    )

    s_sn = tex2d(mat, t_steel_n, uv_st, -1180, -100, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    s_so = tex2d(mat, t_steel_orm, uv_st, -1180, 80, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    s_sc = tex2d(mat, t_scuff, uv_sc, -1180, 260, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    s_gr = tex2d(mat, t_grime, uv_sc, -1180, 440, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

    a_col = custom(
        mat, -540, -160, "Galvanized 3D W-Beam Armco albedo with splice patina & tyre scuffs",
        """
float3 col = Tint * lerp(0.80, 1.14, ORM.r) * (0.92 + 0.16 * (Grime.b - 0.5));
// Racing-height black tyre-rub streaks along corrugated rail crests
float scuff = saturate(Scuff.r * 0.58);
col = lerp(col, float3(0.024, 0.024, 0.028), scuff);
col *= lerp(1.0, 0.72, Wet * 0.65);
return max(col, 0.0);
""",
        3, Tint=p_col, ORM=(s_so, "RGB"), Scuff=(s_sc, "RGB"), Grime=(s_gr, "RGB"), Wet=wet,
    )
    out(a_col, "BASE_COLOR")

    a_r = custom(
        mat, -540, 40, "Armco steel roughness",
        """
float r = clamp(0.52 + (ORM.g - 0.42) * 0.55 + Scuff.r * 0.34, 0.30, 0.92);
return lerp(r, max(0.20, r * 0.55), Wet * 0.75);
""",
        1, ORM=(s_so, "RGB"), Scuff=(s_sc, "RGB"), Wet=wet,
    )
    out(a_r, "ROUGHNESS")

    a_m = custom(
        mat, -540, 180, "Armco steel metallic",
        "return saturate(0.54 * (1.0 - Scuff.r * 0.72));",
        1, Scuff=(s_sc, "RGB"),
    )
    out(a_m, "METALLIC")
    out(node(mat, "Constant", -540, 300, r=0.46), "SPECULAR")

    a_n = custom(
        mat, -540, 420, "Armco zinc spangle normal",
        """
float fw = length(fwidth(Pos.xyz) * 0.01);
float vis = 1.0 - smoothstep(0.08, 0.85, fw);
return normalize(float3(SteelN.xy * (0.85 * vis), 1.0));
""",
        3, Pos=wpos, SteelN=(s_sn, "RGB"),
    )
    out(a_n, "NORMAL")
    save_mat(mat)
    return mat


# ==============================================================================
# 6. M_TrackSpectatorCrowd — Ultra-Lightweight Fixed-Function ISM Crowd Shader
# ==============================================================================
def build_spectator_crowd_master():
    mat = open_mat("M_TrackSpectatorCrowd", two_sided=False)

    wpos = node(mat, "WorldPosition", -1280, -140)
    irand = node(mat, "PerInstanceRandom", -1280, 40)
    vcol = node(mat, "VertexColor", -1280, -320)
    p_c0 = node(mat, "VectorParameter", -1280, 200, parameter_name="PaletteA", default_value=u.LinearColor(0.38, 0.035, 0.030, 1.0))
    p_c1 = node(mat, "VectorParameter", -1280, 380, parameter_name="PaletteB", default_value=u.LinearColor(0.045, 0.075, 0.140, 1.0))
    p_c2 = node(mat, "VectorParameter", -1280, 560, parameter_name="PaletteC", default_value=u.LinearColor(0.46, 0.45, 0.42, 1.0))
    p_c3 = node(mat, "VectorParameter", -1280, 740, parameter_name="PaletteD", default_value=u.LinearColor(0.095, 0.105, 0.115, 1.0))

    c_col = custom(
        mat, -560, 100, "Track 3.0 Per-spectator matte clothing palette + baked crevice AO (zero WPO)",
        """
// Spatial hash per ~0.52 m seat cell + PerInstanceRandom -> lively non-repeating grandstand crowd!
float2 cell = floor(Pos.xy / 52.0);
float h1 = frac(sin(dot(cell, float2(127.1, 311.7)) + Rand * 43.17) * 43758.5453);
float h2 = frac(sin(dot(cell, float2(269.5, 183.3)) + Rand * 19.73) * 43758.5453);
float3 col = (h1 < 0.30) ? C0 : ((h1 < 0.56) ? C1 : ((h1 < 0.78) ? C2 : C3));
col *= (0.76 + 0.34 * h2);
// Vertex-color crevice AO from sculpted Blender spectator meshes (white=1.0 fallback on legacy)
float ao = lerp(0.55, 1.05, saturate(VCol.r));
return max(col * ao, 0.0);
""",
        3, Pos=wpos, Rand=irand, VCol=vcol, C0=p_c0, C1=p_c1, C2=p_c2, C3=p_c3,
    )
    out(c_col, "BASE_COLOR")
    out(node(mat, "Constant", -560, 320, r=0.88), "ROUGHNESS")
    out(node(mat, "Constant", -560, 420, r=0.0), "METALLIC")
    out(node(mat, "Constant", -560, 520, r=0.22), "SPECULAR")
    save_mat(mat)
    return mat


# ==============================================================================
# 7. Track 3.0 Wave 2: M_TrackArchTrimSheet — 2K 8-Band Architectural Trim Sheet
#    + Vertex-Color Crevice AO + M5 Rain Wetness + Dusk Emissive
# ==============================================================================
def ensure_arch_trim_sheet_textures():
    from pathlib import Path
    tex_dest = "/Game/Track/ArchKit/Textures"
    src_dir = Path(u.Paths.project_saved_dir()) / "TrackArchKit"
    out_tex = {}
    for name, srgb, comp in (
        ("T_PBR_ArchTrimSheet_Base", True, u.TextureCompressionSettings.TC_DEFAULT),
        ("T_PBR_ArchTrimSheet_Normal", False, u.TextureCompressionSettings.TC_NORMALMAP),
        ("T_PBR_ArchTrimSheet_ORM", False, u.TextureCompressionSettings.TC_MASKS),
    ):
        asset_path = f"{tex_dest}/{name}"
        png_path = src_dir / f"{name}.png"
        if png_path.is_file():
            task = u.AssetImportTask()
            task.set_editor_property("automated", True)
            task.set_editor_property("replace_existing", True)
            task.set_editor_property("save", False)
            task.set_editor_property("filename", str(png_path.resolve()))
            task.set_editor_property("destination_path", tex_dest)
            task.set_editor_property("destination_name", name)
            tools.import_asset_tasks([task])
            tex = assets.load_asset(asset_path)
            assert tex, f"Failed importing {asset_path}"
            tex.set_editor_property("srgb", srgb)
            tex.set_editor_property("compression_settings", comp)
            tex.set_editor_property("filter", u.TextureFilter.TF_TRILINEAR)
            assert assets.save_loaded_asset(tex, False)
            out_tex[name] = tex
        elif assets.does_asset_exist(asset_path):
            out_tex[name] = assets.load_asset(asset_path)
        else:
            out_tex[name] = None
    return out_tex


def build_arch_trim_sheet_master(trim_tex: dict, t_grime, mpc):
    if not (trim_tex.get("T_PBR_ArchTrimSheet_Base") and trim_tex.get("T_PBR_ArchTrimSheet_Normal") and trim_tex.get("T_PBR_ArchTrimSheet_ORM")):
        return None
    mat = open_mat("M_TrackArchTrimSheet", two_sided=False)
    uv0 = node(mat, "TextureCoordinate", -1800, -180, coordinate_index=0)
    wpos = node(mat, "WorldPosition", -1800, 40)
    vnorm = node(mat, "VertexNormalWS", -1800, 200)
    vcol = node(mat, "VertexColor", -1800, -360)

    p_tint = node(mat, "VectorParameter", -1360, -440, parameter_name="TintColor", default_value=u.LinearColor(0.72, 0.72, 0.72, 1.0))
    p_metal = node(mat, "ScalarParameter", -1360, -240, parameter_name="MetallicScale", default_value=0.22)

    s_base = tex2d(mat, trim_tex["T_PBR_ArchTrimSheet_Base"], uv0, -1240, -120, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    s_norm = tex2d(mat, trim_tex["T_PBR_ArchTrimSheet_Normal"], uv0, -1240, 80, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    s_orm = tex2d(mat, trim_tex["T_PBR_ArchTrimSheet_ORM"], uv0, -1240, 280, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    uv_g = custom(mat, -1480, 480, "Trim grime UV", "float3 p = Pos * 0.01; return float2((abs(N.y) >= abs(N.x) ? p.x : p.y) / 9.0, p.z / 8.0);", 2, Pos=wpos, N=vnorm)
    s_gr = tex2d(mat, t_grime, uv_g, -1120, 480, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

    dry_col = custom(
        mat, -540, -200, "Track 3.1 TrimSheet albedo with crevice AO & rain grime",
        """
float3 col = Base * Tint * lerp(0.62, 1.05, ORM.r) * lerp(0.64, 1.04, saturate(VCol.r));
col *= (0.90 + 0.18 * (Grime.b - 0.5)) * (1.0 - 0.28 * Grime.r * (1.0 - abs(N.z)));
return max(col, 0.0);
""",
        3, Base=(s_base, "RGB"), Tint=p_tint, ORM=(s_orm, "RGB"), VCol=vcol, Grime=(s_gr, "RGB"), N=vnorm,
    )
    dry_rough = custom(
        mat, -540, 40, "Track 3.1 TrimSheet dry roughness",
        "return clamp(ORM.g + Grime.r * 0.12, 0.20, 0.96);",
        1, ORM=(s_orm, "RGB"), Grime=(s_gr, "RGB"),
    )
    dry_spec = node(mat, "Constant", -540, 260, r=0.44)
    dry_norm = custom(
        mat, -540, 380, "Track 3.1 TrimSheet normal",
        "float vis = 1.0 - smoothstep(0.10, 1.40, length(fwidth(Pos.xyz) * 0.01)); return normalize(float3(Nrm.xy * (0.95 * vis), 1.0));",
        3, Pos=wpos, Nrm=(s_norm, "RGB"),
    )
    out(p_metal, "METALLIC")
    if mpc is not None:
        apply_trackside_wetness(
            mat, mpc, dry_col, dry_rough, dry_spec, dry_norm,
            albedo_dark=0.54, sat_boost=1.06, wet_min_rough=0.28, wet_rough_scale=0.44,
            wet_spec=0.54, vertical_drips=True, drip_min_rough=0.18, drip_max_rough=0.28,
            far_min_rough=0.40, dynamic_arch_classify=True, dry_metallic=p_metal,
            connect_outputs=True,
        )
    else:
        out(dry_col, "BASE_COLOR")
        out(dry_rough, "ROUGHNESS")
        out(dry_spec, "SPECULAR")
        out(dry_norm, "NORMAL")
    save_mat(mat)
    return mat


def main():
    t_conc_b = load_tex(f"{PBR}/T_PBR_ConcreteFormwork_Base")
    t_conc_n = load_tex(f"{PBR}/T_PBR_ConcreteFormwork_Normal")
    t_conc_orm = load_tex(f"{PBR}/T_PBR_ConcreteFormwork_ORM")
    t_steel_n = load_tex(f"{PBR}/T_PBR_GalvanizedSteel_Normal")
    t_steel_orm = load_tex(f"{PBR}/T_PBR_GalvanizedSteel_ORM")
    t_corrug_n = load_tex(f"{PBR}/T_PBR_CorrugatedMetal_Normal")
    t_corrug_orm = load_tex(f"{PBR}/T_PBR_CorrugatedMetal_ORM")
    t_rubber_n = load_tex(f"{PBR}/T_PBR_RubberTread_Normal")
    t_rubber_orm = load_tex(f"{PBR}/T_PBR_RubberTread_ORM")
    t_grime = load_tex(f"{PBR}/T_PBR_GrimeRainStreaks")
    t_scuff = load_tex(f"{PBR}/T_PBR_TyreScuffDecal")
    # Track 1.1 Wave 2: Use calibrated 2K CC0 Ardennes shale rock scan (Poly Haven dark_rock_02)
    t_spa_rock_b = load_tex(f"{PBR}/T_PBR_ArdennesShaleRock_Base")
    t_spa_rock_n = load_tex(f"{PBR}/T_PBR_ArdennesShaleRock_Normal")
    t_spa_rock_orm = load_tex(f"{PBR}/T_PBR_ArdennesShaleRock_ORM")
    mpc = load_mpc("/Game/Rendering/MPC_TourWeather")
    venue_mpc = build_venue_lighting_mpc()

    m_glass = build_parallax_glass_master(t_grime, mpc, venue_mpc)
    m_arch = build_arch_weathered_master(t_conc_n, t_conc_orm, t_grime, t_scuff, mpc, venue_mpc)
    m_shale = build_ardennes_shale_master(t_spa_rock_b, t_spa_rock_n, t_spa_rock_orm, t_grime, mpc)
    m_bridge = build_bridge_concrete_master(t_conc_b, t_conc_n, t_conc_orm, t_grime, t_scuff, mpc)
    m_armco = build_wbeam_armco_master(t_steel_n, t_steel_orm, t_scuff, t_grime, mpc)
    m_crowd = build_spectator_crowd_master()
    trim_tex = ensure_arch_trim_sheet_textures()
    m_trim = build_arch_trim_sheet_master(trim_tex, t_grime, mpc)
    if m_trim is not None:
        make_mi("MI_Arch_TrimWeathered", m_trim,
                vectors={"TintColor": (0.72, 0.73, 0.74)},
                scalars={"MetallicScale": 0.22})
        make_mi("MI_Arch_TrimWarm", m_trim,
                vectors={"TintColor": (0.76, 0.72, 0.66)},
                scalars={"MetallicScale": 0.14})

    # ------------------------------------------------------------------
    # Shared Utility Instances
    # ------------------------------------------------------------------
    make_mi("MI_Arch_Concrete", m_arch,
            vectors={"BaseColor": (0.31, 0.30, 0.28)},
            scalars={"Roughness": 0.86, "Metallic": 0.0, "Specular": 0.28, "DetailTileM": 2.6, "NormalStrength": 1.05, "DetailRoughBase": 0.84, "RainGrimeStrength": 0.46, "BaseSplashStrength": 0.50, "BaseMossStrength": 0.36, "TyreScuffStrength": 0.24},
            textures={"DetailNormal": t_conc_n, "DetailNormalMid": t_conc_n, "DetailORM": t_conc_orm})
    make_mi("MI_Arch_DarkSteel", m_arch,
            vectors={"BaseColor": (0.052, 0.056, 0.064)},
            scalars={"Roughness": 0.46, "Metallic": 0.62, "Specular": 0.50, "DetailTileM": 1.5, "NormalStrength": 0.82, "DetailRoughBase": 0.42, "RainGrimeStrength": 0.26, "BaseSplashStrength": 0.32, "BaseMossStrength": 0.08, "TyreScuffStrength": 0.12},
            textures={"DetailNormal": t_steel_n, "DetailNormalMid": t_steel_n, "DetailORM": t_steel_orm})
    make_mi("MI_Arch_GalvSteel", m_arch,
            vectors={"BaseColor": (0.42, 0.44, 0.46)},
            scalars={"Roughness": 0.42, "Metallic": 0.74, "Specular": 0.54, "DetailTileM": 1.3, "NormalStrength": 0.88, "DetailRoughBase": 0.42, "RainGrimeStrength": 0.28, "BaseSplashStrength": 0.34, "BaseMossStrength": 0.08, "TyreScuffStrength": 0.18},
            textures={"DetailNormal": t_steel_n, "DetailNormalMid": t_steel_n, "DetailORM": t_steel_orm})
    make_mi("MI_Arch_Cladding", m_arch,
            vectors={"BaseColor": (0.29, 0.30, 0.315)},
            scalars={"Roughness": 0.58, "Metallic": 0.16, "Specular": 0.42, "DetailTileM": 2.2, "NormalStrength": 0.94, "DetailRoughBase": 0.48, "RainGrimeStrength": 0.48, "BaseSplashStrength": 0.44, "BaseMossStrength": 0.20, "TyreScuffStrength": 0.0},
            textures={"DetailNormal": t_corrug_n, "DetailNormalMid": t_corrug_n, "DetailORM": t_corrug_orm})
    make_mi("MI_Arch_RoofMetal", m_arch,
            vectors={"BaseColor": (0.27, 0.28, 0.295)},
            scalars={"Roughness": 0.56, "Metallic": 0.22, "Specular": 0.44, "DetailTileM": 2.0, "NormalStrength": 0.90, "DetailRoughBase": 0.48, "RainGrimeStrength": 0.42, "BaseSplashStrength": 0.20, "BaseMossStrength": 0.12, "TyreScuffStrength": 0.0},
            textures={"DetailNormal": t_corrug_n, "DetailNormalMid": t_corrug_n, "DetailORM": t_corrug_orm})
    make_mi("MI_Arch_FloodlightEmis", m_arch,
            vectors={"BaseColor": (0.48, 0.50, 0.52), "Emissive": (0.18, 0.17, 0.15)},
            scalars={"Roughness": 0.18, "Metallic": 0.10, "Specular": 0.58, "DetailTileM": 1.0, "NormalStrength": 0.05, "RainGrimeStrength": 0.0, "BaseSplashStrength": 0.0, "BaseMossStrength": 0.0, "TyreScuffStrength": 0.0, "DuskEmissiveBoost": 18.0})
    make_mi("MI_Arch_HazardYellow", m_arch,
            vectors={"BaseColor": (0.58, 0.42, 0.025)},
            scalars={"Roughness": 0.62, "Metallic": 0.0, "Specular": 0.38, "DetailTileM": 1.2, "NormalStrength": 0.42, "DetailRoughBase": 0.72, "RainGrimeStrength": 0.18, "BaseSplashStrength": 0.22, "BaseMossStrength": 0.0, "TyreScuffStrength": 0.28},
            textures={"DetailNormal": t_conc_n, "DetailNormalMid": t_conc_n, "DetailORM": t_conc_orm})
    make_mi("MI_Arch_CeilingLightEmis", m_arch,
            vectors={"BaseColor": (0.56, 0.58, 0.60), "Emissive": (1.65, 1.72, 1.85)},
            scalars={"Roughness": 0.22, "Metallic": 0.0, "Specular": 0.52, "DetailTileM": 1.0, "NormalStrength": 0.05, "RainGrimeStrength": 0.0, "BaseSplashStrength": 0.0, "BaseMossStrength": 0.0, "TyreScuffStrength": 0.0, "DuskEmissiveBoost": 1.60})
    make_mi("MI_Arch_RubberPad", m_arch,
            vectors={"BaseColor": (0.028, 0.030, 0.033)},
            scalars={"Roughness": 0.88, "Metallic": 0.0, "Specular": 0.24, "DetailTileM": 0.9, "NormalStrength": 1.15, "DetailRoughBase": 0.90, "RainGrimeStrength": 0.16, "BaseSplashStrength": 0.34, "BaseMossStrength": 0.05, "TyreScuffStrength": 0.75},
            textures={"DetailNormal": t_rubber_n, "DetailNormalMid": t_rubber_n, "DetailORM": t_rubber_orm})
    make_mi("MI_Arch_CrowdPants", m_arch,
            vectors={"BaseColor": (0.042, 0.048, 0.062)},
            scalars={"Roughness": 0.90, "Metallic": 0.0, "Specular": 0.20, "NormalStrength": 0.10, "RainGrimeStrength": 0.0, "BaseSplashStrength": 0.0, "BaseMossStrength": 0.0, "TyreScuffStrength": 0.0})
    make_mi("MI_Arch_CrowdSkin", m_arch,
            vectors={"BaseColor": (0.36, 0.23, 0.17)},
            scalars={"Roughness": 0.74, "Metallic": 0.0, "Specular": 0.30, "NormalStrength": 0.05, "RainGrimeStrength": 0.0, "BaseSplashStrength": 0.0, "BaseMossStrength": 0.0, "TyreScuffStrength": 0.0})

    # ------------------------------------------------------------------
    # 1. Silverstone GP Material Instances (Hilton L23 UV=0 fix + Wing + Stands)
    # ------------------------------------------------------------------
    make_mi("MI_Silverstone_HiltonFacade", m_arch,
            vectors={"BaseColor": (0.48, 0.45, 0.40), "SecondaryColor": (0.16, 0.17, 0.19)},
            scalars={"Roughness": 0.74, "Metallic": 0.04, "Specular": 0.36, "DetailTileM": 2.4, "NormalStrength": 0.92, "DetailRoughBase": 0.80, "RainGrimeStrength": 0.42, "BaseSplashStrength": 0.48, "BaseMossStrength": 0.26, "TyreScuffStrength": 0.0, "PanelGridMode": 1.0, "UseUV1Height": 1.0},
            textures={"DetailNormal": t_conc_n, "DetailNormalMid": t_conc_n, "DetailORM": t_conc_orm})
    make_mi("MI_Silverstone_GlassParallax", m_glass,
            vectors={"GlassTint": (0.020, 0.036, 0.054), "InteriorColor": (0.15, 0.13, 0.10)},
            scalars={"InteriorLightScale": 0.34, "Roughness": 0.065, "InteriorDepthM": 3.4, "PaneWidthM": 2.4, "PaneHeightM": 3.2, "StyleMode": 1.0})
    make_mi("MI_Silverstone_RedAccent", m_arch,
            vectors={"BaseColor": (0.46, 0.028, 0.024)},
            scalars={"Roughness": 0.48, "Metallic": 0.06, "Specular": 0.46, "DetailTileM": 1.8, "NormalStrength": 0.65, "DetailRoughBase": 0.48, "RainGrimeStrength": 0.28, "BaseSplashStrength": 0.26, "BaseMossStrength": 0.04, "TyreScuffStrength": 0.15},
            textures={"DetailNormal": t_corrug_n, "DetailNormalMid": t_corrug_n, "DetailORM": t_corrug_orm})
    make_mi("MI_Silverstone_SeatCharcoal", m_arch,
            vectors={"BaseColor": (0.048, 0.056, 0.072)},
            scalars={"Roughness": 0.68, "Metallic": 0.02, "Specular": 0.34, "DetailTileM": 1.6, "NormalStrength": 0.35, "RainGrimeStrength": 0.18, "BaseSplashStrength": 0.12, "BaseMossStrength": 0.0})
    make_mi("MI_Silverstone_Crowd", m_crowd,
            vectors={
                "PaletteA": (0.40, 0.036, 0.030),  # Silverstone red jackets
                "PaletteB": (0.035, 0.082, 0.165), # British motorsport navy/blue
                "PaletteC": (0.44, 0.44, 0.42),    # Light windbreakers
                "PaletteD": (0.075, 0.082, 0.090), # Dark waterproof shells
            })

    # ------------------------------------------------------------------
    # 2. Spa-Francorchamps Material Instances (Eau Rouge 3D Shale Cliff + Gabion + Pits/Stands)
    # ------------------------------------------------------------------
    make_mi("MI_Spa_ShaleCliff", m_shale,
            vectors={"RockTint": (0.48, 0.48, 0.47)},
            scalars={"MossAmount": 0.48, "StrataStrength": 0.38})
    make_mi("MI_Spa_GabionStone", m_shale,
            vectors={"RockTint": (0.50, 0.49, 0.46)},
            scalars={"MossAmount": 0.32, "StrataStrength": 0.55})
    make_mi("MI_Spa_GlassParallax", m_glass,
            vectors={"GlassTint": (0.018, 0.035, 0.050), "InteriorColor": (0.13, 0.12, 0.10)},
            scalars={"InteriorLightScale": 0.28, "Roughness": 0.068, "InteriorDepthM": 3.2, "PaneWidthM": 2.4, "PaneHeightM": 3.0, "StyleMode": 0.0})
    make_mi("MI_Spa_RedAccent", m_arch,
            vectors={"BaseColor": (0.44, 0.026, 0.022)},
            scalars={"Roughness": 0.48, "Metallic": 0.06, "Specular": 0.44, "DetailTileM": 1.8, "NormalStrength": 0.62, "DetailRoughBase": 0.48, "RainGrimeStrength": 0.32, "BaseSplashStrength": 0.30, "BaseMossStrength": 0.12},
            textures={"DetailNormal": t_corrug_n, "DetailNormalMid": t_corrug_n, "DetailORM": t_corrug_orm})
    make_mi("MI_Spa_YellowAccent", m_arch,
            vectors={"BaseColor": (0.56, 0.38, 0.020)},
            scalars={"Roughness": 0.52, "Metallic": 0.04, "Specular": 0.42, "DetailTileM": 1.8, "NormalStrength": 0.58, "DetailRoughBase": 0.48, "RainGrimeStrength": 0.30, "BaseSplashStrength": 0.28, "BaseMossStrength": 0.08},
            textures={"DetailNormal": t_corrug_n, "DetailNormalMid": t_corrug_n, "DetailORM": t_corrug_orm})
    make_mi("MI_Spa_Crowd", m_crowd,
            vectors={
                "PaletteA": (0.44, 0.032, 0.026),  # Belgian red
                "PaletteB": (0.54, 0.38, 0.022),   # Belgian yellow rain jackets
                "PaletteC": (0.048, 0.072, 0.120), # Ardennes navy
                "PaletteD": (0.082, 0.086, 0.092), # Charcoal rain shells
            })

    # ------------------------------------------------------------------
    # 3. Suzuka GP Material Instances (Crossover Bridge + Crash Pads + Race Control Parallax)
    # ------------------------------------------------------------------
    make_mi("MI_Suzuka_BridgeConcrete", m_bridge,
            vectors={"BaseColor": (0.285, 0.278, 0.262)},
            scalars={"WaterStreakStrength": 0.84, "AgePatina": 0.56, "FootSplashStrength": 0.72, "ScuffStrength": 0.48})
    make_mi("MI_Suzuka_GlassParallax", m_glass,
            vectors={"GlassTint": (0.014, 0.030, 0.046), "InteriorColor": (0.12, 0.13, 0.14)},
            scalars={"InteriorLightScale": 0.16, "Roughness": 0.065, "InteriorDepthM": 3.4, "PaneWidthM": 2.4, "PaneHeightM": 3.0, "StyleMode": 2.0})
    make_mi("MI_Suzuka_CrimsonAccent", m_arch,
            vectors={"BaseColor": (0.44, 0.026, 0.022)},
            scalars={"Roughness": 0.48, "Metallic": 0.06, "Specular": 0.44, "DetailTileM": 1.8, "NormalStrength": 0.62, "DetailRoughBase": 0.48, "RainGrimeStrength": 0.28, "BaseSplashStrength": 0.28, "BaseMossStrength": 0.06},
            textures={"DetailNormal": t_corrug_n, "DetailNormalMid": t_corrug_n, "DetailORM": t_corrug_orm})
    make_mi("MI_Suzuka_CrashPad", m_arch,
            vectors={"BaseColor": (0.56, 0.40, 0.020)},
            scalars={"Roughness": 0.72, "Metallic": 0.0, "Specular": 0.30, "DetailTileM": 1.0, "NormalStrength": 0.90, "DetailRoughBase": 0.88, "RainGrimeStrength": 0.18, "BaseSplashStrength": 0.42, "BaseMossStrength": 0.0, "TyreScuffStrength": 0.65},
            textures={"DetailNormal": t_rubber_n, "DetailNormalMid": t_rubber_n, "DetailORM": t_rubber_orm})
    make_mi("MI_Suzuka_UnderpassLight", m_arch,
            vectors={"BaseColor": (0.58, 0.56, 0.50), "Emissive": (1.85, 1.62, 1.25)},
            scalars={"Roughness": 0.20, "Metallic": 0.0, "Specular": 0.50, "NormalStrength": 0.05, "RainGrimeStrength": 0.0, "BaseSplashStrength": 0.0, "BaseMossStrength": 0.0, "DuskEmissiveBoost": 1.20})
    make_mi("MI_Suzuka_Crowd", m_crowd,
            vectors={
                "PaletteA": (0.42, 0.030, 0.025),  # Suzuka crimson
                "PaletteB": (0.48, 0.48, 0.46),    # Crisp Japanese off-white
                "PaletteC": (0.042, 0.068, 0.125), # Navy jackets
                "PaletteD": (0.088, 0.092, 0.100), # Slate
            })

    # ------------------------------------------------------------------
    # 4. Monza GP Material Instances (1955 Sopraelevata + 3D W-Beam Armco + Jersey Wall + Tifosi)
    # ------------------------------------------------------------------
    make_mi("MI_Monza_SopraelevataConcrete", m_bridge,
            vectors={"BaseColor": (0.245, 0.238, 0.212)},
            scalars={"WaterStreakStrength": 0.92, "AgePatina": 0.94, "FootSplashStrength": 0.74, "ScuffStrength": 0.24})
    make_mi("MI_Monza_WBeamArmco", m_armco,
            vectors={"SteelTint": (0.30, 0.315, 0.33)})
    make_mi("MI_Monza_JerseyWall", m_arch,
            vectors={"BaseColor": (0.34, 0.33, 0.30)},
            scalars={"Roughness": 0.86, "Metallic": 0.0, "Specular": 0.28, "DetailTileM": 2.4, "NormalStrength": 1.08, "DetailRoughBase": 0.84, "RainGrimeStrength": 0.44, "BaseSplashStrength": 0.52, "BaseMossStrength": 0.24, "TyreScuffStrength": 0.58},
            textures={"DetailNormal": t_conc_n, "DetailNormalMid": t_conc_n, "DetailORM": t_conc_orm})
    make_mi("MI_Monza_GlassParallax", m_glass,
            vectors={"GlassTint": (0.018, 0.036, 0.056), "InteriorColor": (0.14, 0.125, 0.10)},
            scalars={"InteriorLightScale": 0.32, "Roughness": 0.065, "InteriorDepthM": 3.4, "PaneWidthM": 2.4, "PaneHeightM": 3.1, "StyleMode": 0.0})
    make_mi("MI_Monza_RossoAccent", m_arch,
            vectors={"BaseColor": (0.46, 0.024, 0.020)},
            scalars={"Roughness": 0.46, "Metallic": 0.06, "Specular": 0.46, "DetailTileM": 1.8, "NormalStrength": 0.65, "DetailRoughBase": 0.48, "RainGrimeStrength": 0.28, "BaseSplashStrength": 0.28, "BaseMossStrength": 0.05},
            textures={"DetailNormal": t_corrug_n, "DetailNormalMid": t_corrug_n, "DetailORM": t_corrug_orm})
    make_mi("MI_Monza_VerdeAccent", m_arch,
            vectors={"BaseColor": (0.022, 0.230, 0.060)},
            scalars={"Roughness": 0.50, "Metallic": 0.04, "Specular": 0.42, "DetailTileM": 1.8, "NormalStrength": 0.60, "DetailRoughBase": 0.48, "RainGrimeStrength": 0.28, "BaseSplashStrength": 0.28, "BaseMossStrength": 0.08},
            textures={"DetailNormal": t_corrug_n, "DetailNormalMid": t_corrug_n, "DetailORM": t_corrug_orm})
    make_mi("MI_Monza_Crowd", m_crowd,
            vectors={
                "PaletteA": (0.48, 0.024, 0.020),  # Tifosi Rosso Corsa!
                "PaletteB": (0.44, 0.032, 0.026),  # Deep Italian crimson (heavy Tifosi red ratio)
                "PaletteC": (0.48, 0.48, 0.45),    # Bianco shirts
                "PaletteD": (0.026, 0.200, 0.058), # Verde accents
            })

    u.log("TrackArchMaterials: ALL Wave 2 architectural, cliff, bridge, Armco & crowd materials built cleanly (0 road assets touched)!")


if __name__ == "__main__":
    main()
