"""Standalone Track 1.0 Wave 3 Materials & 4-Circuit Biome Understory Material Instances.

100% decoupled from Tools/Track/Materials/TrackMaterialCore.py and all driving road/asphalt
materials (NEVER modifies or rebakes M_Circuit / M_*Asphalt / M_*Core / M_*Kerb / M_*Runoff!).

Outputs under /Game/Track/ArchKit/Materials/ & /Game/Track/ArchKit/Textures/:
  Textures:
    - T_ArchKit_CornerNumbers  : 1024x1024 4x5 FIA Corner Number Atlas (T1..T19 + PIT)
  Master Materials (Nanite + ISM fixed-function, strictly ZERO WPO!):
    - M_TrackCornerSign        : Samples T_ArchKit_CornerNumbers via PerInstanceCustomData(0)
                                 for crisp exact per-corner turn numbers in 1 DrawCall!
    - M_MarshalLED_Dynamic     : Procedural 22x16 FIA LED dot-matrix flag panel via
                                 PerInstanceCustomData(0)=FlagCode(0..7) & (1)=BlinkPhase
                                 (ACES-safe 4.5-8.0 emissive, zero dynamic light, zero WPO!)
    - M_TrackUnderstory        : Zero-WPO opaque two-sided foliage shader for 3D sculpted
                                 ferns, woodland shrubs, woody stems & fallen leaf litter duff
                                 (world-space macro variation + root AO + M5 wetness sheen)
  Material Instances (inheriting M_TrackArchWeatheredBase & M_TrackUnderstory):
    - MI_Arch_TecproRed, MI_Arch_TecproWhite, MI_Arch_SafetyOrange, MI_Arch_FlagGreen
    - MI_Arch_WindsockOrange, MI_Arch_WindsockWhite, MI_Arch_CastIron, MI_Arch_DrainTrough
    - MI_Arch_TimingLoopTar, MI_Arch_GlassLens
    - MI_Understory_Silverstone, MI_Understory_Spa, MI_Understory_Suzuka, MI_Understory_Monza

Run headless via:
    UnrealEditor-Cmd.exe UnrealTour.uproject -RenderOffScreen -nullrhi -nosound -unattended \
        -nop4 -nosplash -stdout -run=pythonscript -script=<abs>/Tools/Track/TrackWave3Materials.py
"""

from __future__ import annotations

import os
import sys
from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
_TRACK_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TRACK_TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TRACK_TOOLS_DIR)

from TrackWetnessHelper import apply_trackside_wetness

DEST_MAT = "/Game/Track/ArchKit/Materials"
DEST_TEX = "/Game/Track/ArchKit/Textures"
PBR = "/Game/Track/PBR"
SRC_ATLAS = ROOT / "Saved" / "Wave3DetailsAssets" / "T_ArchKit_CornerNumbers.png"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary
WRAP = u.SamplerSourceMode.SSM_WRAP_WORLD_GROUP_SETTINGS


def load_asset_req(path: str):
    a = assets.load_asset(path)
    assert a, f"Missing required asset: {path}"
    return a


def open_mat(name: str, *, two_sided: bool = False):
    path = f"{DEST_MAT}/{name}"
    mat = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, DEST_MAT, u.Material, u.MaterialFactoryNew())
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
    u.log(f"TrackWave3Materials: saved {mat.get_path_name()}")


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


def make_mi(name: str, parent, *, vectors: dict | None = None, scalars: dict | None = None, textures: dict | None = None):
    path = f"{DEST_MAT}/{name}"
    mi = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, DEST_MAT, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    )
    if not isinstance(mi, u.MaterialInstanceConstant):
        assets.delete_asset(path)
        mi = tools.create_asset(name, DEST_MAT, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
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
    u.log(f"TrackWave3Materials: saved MI {path}")
    return mi


def import_corner_atlas() -> u.Texture2D:
    assert SRC_ATLAS.is_file(), f"Missing corner atlas PNG: {SRC_ATLAS}"
    task = u.AssetImportTask()
    task.filename = str(SRC_ATLAS.resolve())
    task.destination_path = DEST_TEX
    task.destination_name = "T_ArchKit_CornerNumbers"
    task.replace_existing = True
    task.automated = True
    task.save = True
    tools.import_asset_tasks([task])
    tex = load_asset_req(f"{DEST_TEX}/T_ArchKit_CornerNumbers")
    tex.set_editor_property("srgb", True)
    tex.set_editor_property("address_x", u.TextureAddress.TA_CLAMP)
    tex.set_editor_property("address_y", u.TextureAddress.TA_CLAMP)
    tex.set_editor_property("filter", u.TextureFilter.TF_TRILINEAR)
    assert assets.save_loaded_asset(tex, False)
    u.log(f"TrackWave3Materials: imported {DEST_TEX}/T_ArchKit_CornerNumbers")
    return tex


# ==============================================================================
# 1. M_TrackCornerSign — FIA Numbered Turn Sign via PerInstanceCustomData(0)
# ==============================================================================
def build_corner_sign_master(atlas_tex: u.Texture2D, weather_mpc):
    mat = open_mat("M_TrackCornerSign", two_sided=False)
    uv0 = node(mat, "TextureCoordinate", -1100, -180, coordinate_index=0)
    cid = node(mat, "PerInstanceCustomData", -1100, 0, data_index=0)

    atlas_uv = custom(
        mat,
        -760,
        -120,
        "4x5 Corner Number Atlas UV from PerInstanceCustomData(0)",
        """
float idx = clamp(floor(Idx + 0.5), 0.0, 19.0);
float col = fmod(idx, 4.0);
float row = floor(idx * 0.25);
float2 cell = saturate(UV);
// Small inset avoids cross-cell mip bleed
cell = lerp(float2(0.012, 0.012), float2(0.988, 0.988), cell);
return float2((col + cell.x) * 0.25, (row + cell.y) * 0.20);
""",
        2,
        UV=uv0,
        Idx=cid,
    )
    ts = node(
        mat,
        "TextureSample",
        -440,
        -140,
        texture=atlas_tex,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR,
        sampler_source=u.SamplerSourceMode.SSM_CLAMP_WORLD_GROUP_SETTINGS,
    )
    wire(atlas_uv, ts, "UVs")

    rough = node(mat, "Constant", -440, 120, r=0.58)
    spec = node(mat, "Constant", -440, 240, r=0.38)
    apply_trackside_wetness(
        mat,
        weather_mpc,
        (ts, "RGB"),
        rough,
        dry_spec=spec,
        albedo_dark=0.80,
        sat_boost=1.08,
        wet_min_rough=0.28,
        wet_rough_scale=0.52,
        wet_spec=0.45,
        grazing_sheen=0.04,
        vertical_drips=False,
        far_min_rough=0.54,
        far_start_cm=3200.0,
        far_end_cm=7000.0,
    )
    save_mat(mat, nanite=True, ism=True)
    return mat


# ==============================================================================
# 1b. M_MarshalLED_Dynamic — Procedural 22x16 FIA LED Flag Matrix (Zero WPO!)
#     PerInstanceCustomData(0) = FlagCode 0..7 (1:1 TourCircuitSignals::EFiaFlagState)
#     PerInstanceCustomData(1) = BlinkPhase (0.25 / 1.0)
# ==============================================================================
def build_marshal_led_dynamic_master():
    mat = open_mat("M_MarshalLED_Dynamic", two_sided=False)
    uv0 = node(mat, "TextureCoordinate", -1240, -180, coordinate_index=0)
    cid_flag = node(mat, "PerInstanceCustomData", -1240, 0, data_index=0)
    cid_blink = node(mat, "PerInstanceCustomData", -1240, 140, data_index=1)
    try:
        cid_flag.set_editor_property("default_value", 1.0)
        cid_blink.set_editor_property("default_value", 1.0)
    except Exception:
        pass

    emissive = custom(
        mat,
        -620,
        -60,
        "22x16 FIA Marshal LED Matrix (CustomData[0]=FlagCode 0..7, CustomData[1]=BlinkPhase)",
        """
float code = floor(FlagCode + 0.5);
float blink = clamp(Blink, 0.0, 1.0);

// Matte black louver bezel around active 22x16 diode matrix
float2 innerUV = (UV - float2(0.045, 0.055)) / float2(0.91, 0.89);
float inBounds = step(0.0, innerUV.x) * step(innerUV.x, 1.0)
               * step(0.0, innerUV.y) * step(innerUV.y, 1.0);
float2 safeUV = saturate(innerUV);

float2 grid = float2(22.0, 16.0);
float2 cellPos = safeUV * grid;
float2 cellIdx = floor(min(cellPos, grid - float2(1.0, 1.0)));
float2 cellLocal = frac(cellPos) - float2(0.5, 0.5);

// Distance/footprint-aware AA circular diode mask (prevents far sub-pixel shimmer)
float fw = max(length(fwidth(cellPos)), 0.02);
float dist = length(cellLocal);
float diodeSharp = 1.0 - smoothstep(0.30 - fw * 0.5, 0.38 + fw * 0.5, dist);
float farFade = smoothstep(0.55, 1.35, fw);
float diodeMask = lerp(diodeSharp, 0.48, farFade) * inBounds;
float hotCore = (1.0 - smoothstep(0.0, 0.24, dist)) * (1.0 - farFade);
float diodeGain = lerp(0.92, 1.15, hotCore);

// ACES-safe FIA motorsport emissive palette (calibrated for UE 5.9 ACES Filmic)
float3 cGreen  = float3(0.010, 0.940, 0.180);
float3 cYellow = float3(1.000, 0.720, 0.008);
float3 cRed    = float3(1.000, 0.010, 0.018);
float3 cBlue   = float3(0.018, 0.280, 1.000);
float3 cWhite  = float3(0.960, 0.970, 1.000);

float3 col = float3(0.0, 0.0, 0.0);
float inten = 0.0;

if (code < 0.5)
{
    // 0: Off (standby / red-light start hold)
    col = float3(0.0, 0.0, 0.0);
    inten = 0.0;
}
else if (code < 1.5)
{
    // 1: Green (Track Clear / Lights-Out Green)
    bool isBorder = (cellIdx.x < 0.5 || cellIdx.x > 20.5 || cellIdx.y < 0.5 || cellIdx.y > 14.5);
    col = cGreen;
    inten = isBorder ? 4.5 : 5.4;
}
else if (code < 2.5)
{
    // 2: Yellow (Single Local Yellow — flashing)
    bool isBorder = (cellIdx.x < 0.5 || cellIdx.x > 20.5 || cellIdx.y < 0.5 || cellIdx.y > 14.5);
    col = cYellow;
    inten = (isBorder ? 5.2 : 6.6) * blink;
}
else if (code < 3.5)
{
    // 3: DoubleYellow (Twin horizontal yellow bands + bold frame — flashing)
    bool isBorder = (cellIdx.x < 1.5 || cellIdx.x > 19.5 || cellIdx.y < 1.5 || cellIdx.y > 13.5);
    bool isMidGap = (cellIdx.y >= 6.5 && cellIdx.y <= 8.5) && (cellIdx.x >= 2.5 && cellIdx.x <= 18.5);
    col = cYellow;
    inten = isMidGap ? 0.25 : ((isBorder ? 7.8 : 7.0) * blink);
}
else if (code < 4.5)
{
    // 4: SurfaceSlippery (5 symmetric FIA Red & Yellow vertical bands snapped to discrete diode columns 4-5-4-5-4)
    bool isRedStripe = (cellIdx.x < 3.5) || (cellIdx.x > 8.5 && cellIdx.x < 12.5) || (cellIdx.x > 17.5);
    col = isRedStripe ? cRed : cYellow;
    inten = isRedStripe ? 6.2 : 5.6;
}
else if (code < 5.5)
{
    // 5: Blue (FIA Blue Flag — flashing)
    bool isBorder = (cellIdx.x < 0.5 || cellIdx.x > 20.5 || cellIdx.y < 0.5 || cellIdx.y > 14.5);
    col = cBlue;
    inten = (isBorder ? 5.6 : 7.4) * blink;
}
else if (code < 6.5)
{
    // 6: Checkered (FIA Black & White 6x4 checkered finish flag snapped to discrete whole LED diodes)
    float cx = floor((cellIdx.x + 0.5) * 6.0 / 22.0);
    float cy = floor(cellIdx.y * 0.25);
    bool isWhiteSq = fmod(cx + cy, 2.0) < 0.5;
    col = cWhite;
    inten = isWhiteSq ? 6.2 : 0.0;
}
else
{
    // 7: White (FIA Final Lap White Flag)
    bool isBorder = (cellIdx.x < 0.5 || cellIdx.x > 20.5 || cellIdx.y < 0.5 || cellIdx.y > 14.5);
    col = cWhite;
    inten = isBorder ? 4.6 : 5.6;
}

return col * (inten * diodeMask * diodeGain);
""",
        3,
        UV=uv0,
        FlagCode=cid_flag,
        Blink=cid_blink,
    )

    base_col = node(mat, "Constant3Vector", -620, -240, constant=u.LinearColor(0.014, 0.015, 0.017, 1.0))
    metallic = node(mat, "Constant", -620, 140, r=0.05)
    specular = node(mat, "Constant", -620, 240, r=0.28)
    rough = node(mat, "Constant", -620, 340, r=0.46)

    out(base_col, "BASE_COLOR")
    out(metallic, "METALLIC")
    out(specular, "SPECULAR")
    out(rough, "ROUGHNESS")
    out(emissive, "EMISSIVE_COLOR")

    # STRICTLY ZERO WPO: MP_WORLD_POSITION_OFFSET is NOT connected!
    save_mat(mat, nanite=True, ism=True)
    return mat


# ==============================================================================
# 2. M_TrackUnderstory — Zero-WPO Opaque 3D Forest Understory (Fern / Shrub / Duff)
# ==============================================================================
def build_understory_master(weather_mpc):
    mat = open_mat("M_TrackUnderstory", two_sided=True)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)

    uv0 = node(mat, "TextureCoordinate", -1320, -260, coordinate_index=0)
    vcol = node(mat, "VertexColor", -1320, -80)
    wpos = node(mat, "WorldPosition", -1320, 100)

    p_fern_a = node(mat, "VectorParameter", -1320, -760, parameter_name="FernColorA", default_value=u.LinearColor(0.036, 0.088, 0.020, 1.0))
    p_fern_b = node(mat, "VectorParameter", -1320, -600, parameter_name="FernColorB", default_value=u.LinearColor(0.072, 0.112, 0.028, 1.0))
    p_shrub_a = node(mat, "VectorParameter", -1320, -440, parameter_name="ShrubColorA", default_value=u.LinearColor(0.028, 0.068, 0.020, 1.0))
    p_shrub_b = node(mat, "VectorParameter", -1040, -760, parameter_name="ShrubColorB", default_value=u.LinearColor(0.066, 0.088, 0.028, 1.0))
    p_bark = node(mat, "VectorParameter", -1040, -600, parameter_name="TwigBarkColor", default_value=u.LinearColor(0.048, 0.035, 0.022, 1.0))
    p_litter_a = node(mat, "VectorParameter", -1040, -440, parameter_name="LitterColorA", default_value=u.LinearColor(0.056, 0.042, 0.022, 1.0))
    p_litter_b = node(mat, "VectorParameter", -1040, -280, parameter_name="LitterColorB", default_value=u.LinearColor(0.098, 0.068, 0.030, 1.0))
    p_sss = node(mat, "VectorParameter", -1040, 420, parameter_name="SSSColor", default_value=u.LinearColor(0.062, 0.096, 0.024, 1.0))

    base_color = custom(
        mat,
        -480,
        -260,
        "Zero-WPO 3D woodland understory (fern, shrub, woody twig & fallen leaf litter)",
        """
struct UHash {
    float H21(float2 p) {
        p = frac(p * float2(127.1, 311.7));
        p += dot(p, p + 34.7);
        return frac(p.x * p.y);
    }
    float VN(float2 p) {
        float2 i = floor(p), f = frac(p);
        f = f * f * (3. - 2. * f);
        return lerp(lerp(H21(i), H21(i + float2(1., 0.)), f.x),
                    lerp(H21(i + float2(0., 1.)), H21(i + float2(1., 1.)), f.x), f.y);
    }
    float FBM(float2 p) {
        return 0.56 * VN(p) + 0.29 * VN(p * 2.07 + 7.3) + 0.15 * VN(p * 4.13 + 19.1);
    }
};
UHash n;
float2 m = WorldPos.xy * 0.01;
float h = saturate(UV.x);
float pal = saturate(UV.y);
float vcAO = saturate(VCol.r);
float kind = saturate(VCol.b); // 0.0=fern, 0.45=shrub, 0.85=twig, 1.0=litter

float macro = n.FBM(m * 0.035 + 3.7);
float micro = n.VN(m * 0.42 + 11.9);

// Kind blend weights
float wFern = 1.0 - smoothstep(0.12, 0.30, kind);
float wShrub = smoothstep(0.18, 0.36, kind) * (1.0 - smoothstep(0.58, 0.76, kind));
float wTwig = smoothstep(0.68, 0.82, kind) * (1.0 - smoothstep(0.89, 0.96, kind));
float wLitter = smoothstep(0.90, 0.98, kind);
float wSum = max(wFern + wShrub + wTwig + wLitter, 1e-4);

float3 fernCol = lerp(FernA, FernB, smoothstep(0.15, 0.85, pal * 0.65 + h * 0.35));
float3 shrubCol = lerp(ShrubA, ShrubB, smoothstep(0.18, 0.84, pal * 0.70 + macro * 0.30));
float3 twigCol = BarkCol * lerp(0.75, 1.22, micro);
float3 litCol = lerp(LitterA, LitterB, smoothstep(0.12, 0.88, pal * 0.55 + micro * 0.45));

float3 col = (fernCol * wFern + shrubCol * wShrub + twigCol * wTwig + litCol * wLitter) / wSum;
col *= lerp(0.78, 1.18, macro) * lerp(0.88, 1.12, micro);

// Strong baked contact root AO grounds foliage into forest floor without VSM shadows
float ao = lerp(0.36, 1.04, vcAO);
return max(col * ao, 0.0);
""",
        3,
        UV=uv0,
        VCol=(vcol, "RGB"),
        WorldPos=wpos,
        FernA=(p_fern_a, "RGB"),
        FernB=(p_fern_b, "RGB"),
        ShrubA=(p_shrub_a, "RGB"),
        ShrubB=(p_shrub_b, "RGB"),
        BarkCol=(p_bark, "RGB"),
        LitterA=(p_litter_a, "RGB"),
        LitterB=(p_litter_b, "RGB"),
    )

    rough = custom(
        mat,
        -480,
        100,
        "Matte shimmer-free forest understory roughness (0.82-0.96)",
        """
float kind = saturate(VCol.b);
float h = saturate(UV.x);
float foliageR = lerp(0.90, 0.82, h);
float duffR = 0.95;
return clamp(lerp(foliageR, duffR, smoothstep(0.65, 0.95, kind)), 0.82, 0.96);
""",
        1,
        UV=uv0,
        VCol=(vcol, "RGB"),
    )

    spec = node(mat, "Constant", -480, 240, r=0.05)

    apply_trackside_wetness(
        mat,
        weather_mpc,
        base_color,
        rough,
        dry_spec=spec,
        albedo_dark=0.68,
        sat_boost=1.14,
        wet_min_rough=0.46,
        wet_rough_scale=0.58,
        wet_spec=0.22,
        grazing_sheen=0.035,
        vertical_drips=False,
        far_min_rough=0.68,
        far_start_cm=2600.0,
        far_end_cm=5800.0,
    )

    # Preserve sculpted upward-biased vertex normals on both sides of opaque leaves
    two_sided_sign = node(mat, "TwoSidedSign", -1040, 260)
    normal_fix = custom(
        mat,
        -480,
        340,
        "Preserve sculpted radial-blended understory normals on both faces",
        "return float3(0.0, 0.0, Sign < 0.0 ? -1.0 : 1.0);",
        3,
        Sign=two_sided_sign,
    )
    out(normal_fix, "NORMAL")

    # Subtle backlit translucency ONLY on fern/shrub leaves (0 on bark & litter duff)
    sss = custom(
        mat,
        -480,
        480,
        "Backlit fern/shrub tip translucency (zero on twigs & litter)",
        """
float h = saturate(UV.x);
float kind = saturate(VCol.b);
float isLeaf = 1.0 - smoothstep(0.55, 0.82, kind);
return SSSCol * isLeaf * smoothstep(0.24, 0.94, h);
""",
        3,
        UV=uv0,
        VCol=(vcol, "RGB"),
        SSSCol=(p_sss, "RGB"),
    )
    out(sss, "SUBSURFACE_COLOR")

    # STRICTLY ZERO WPO: MP_WORLD_POSITION_OFFSET is NOT connected!
    save_mat(mat, nanite=True, ism=True)
    return mat


def main():
    if os.environ.get("TOUR_ONLY_LIVE_CIRCUIT") == "1":
        build_marshal_led_dynamic_master()
        u.log("TrackWave3Materials: built M_MarshalLED_Dynamic only (TOUR_ONLY_LIVE_CIRCUIT=1).")
        return

    weather_mpc = load_asset_req("/Game/Rendering/MPC_TourWeather")
    m_arch = load_asset_req(f"{DEST_MAT}/M_TrackArchWeatheredBase")
    t_conc_n = load_asset_req(f"{PBR}/T_PBR_ConcreteFormwork_Normal")
    t_conc_orm = load_asset_req(f"{PBR}/T_PBR_ConcreteFormwork_ORM")
    t_steel_n = load_asset_req(f"{PBR}/T_PBR_GalvanizedSteel_Normal")
    t_steel_orm = load_asset_req(f"{PBR}/T_PBR_GalvanizedSteel_ORM")
    t_rubber_n = load_asset_req(f"{PBR}/T_PBR_RubberTread_Normal")
    t_rubber_orm = load_asset_req(f"{PBR}/T_PBR_RubberTread_ORM")

    atlas_tex = import_corner_atlas()
    build_corner_sign_master(atlas_tex, weather_mpc)
    build_marshal_led_dynamic_master()
    m_under = build_understory_master(weather_mpc)

    # ------------------------------------------------------------------
    # Wave 3 FIA Safety & Broadcast Material Instances
    # ------------------------------------------------------------------
    make_mi(
        "MI_Arch_TecproRed",
        m_arch,
        vectors={"BaseColor": (0.56, 0.024, 0.018)},
        scalars={"Roughness": 0.44, "Metallic": 0.0, "Specular": 0.46, "DetailTileM": 1.1, "NormalStrength": 0.34, "DetailRoughBase": 0.56, "RainGrimeStrength": 0.24, "BaseSplashStrength": 0.38, "BaseMossStrength": 0.04, "TyreScuffStrength": 0.52},
        textures={"DetailNormal": t_conc_n, "DetailNormalMid": t_conc_n, "DetailORM": t_conc_orm},
    )
    make_mi(
        "MI_Arch_TecproWhite",
        m_arch,
        vectors={"BaseColor": (0.72, 0.71, 0.68)},
        scalars={"Roughness": 0.46, "Metallic": 0.0, "Specular": 0.44, "DetailTileM": 1.1, "NormalStrength": 0.32, "DetailRoughBase": 0.58, "RainGrimeStrength": 0.26, "BaseSplashStrength": 0.42, "BaseMossStrength": 0.05, "TyreScuffStrength": 0.56},
        textures={"DetailNormal": t_conc_n, "DetailNormalMid": t_conc_n, "DetailORM": t_conc_orm},
    )
    make_mi(
        "MI_Arch_SafetyOrange",
        m_arch,
        vectors={"BaseColor": (0.74, 0.16, 0.018)},
        scalars={"Roughness": 0.42, "Metallic": 0.0, "Specular": 0.48, "DetailTileM": 1.0, "NormalStrength": 0.24, "RainGrimeStrength": 0.16, "BaseSplashStrength": 0.22, "BaseMossStrength": 0.0, "TyreScuffStrength": 0.18},
    )
    make_mi(
        "MI_Arch_FlagGreen",
        m_arch,
        vectors={"BaseColor": (0.025, 0.34, 0.068)},
        scalars={"Roughness": 0.74, "Metallic": 0.0, "Specular": 0.24, "NormalStrength": 0.12, "RainGrimeStrength": 0.08, "BaseSplashStrength": 0.05, "BaseMossStrength": 0.0},
    )
    make_mi(
        "MI_Arch_WindsockOrange",
        m_arch,
        vectors={"BaseColor": (0.76, 0.14, 0.015)},
        scalars={"Roughness": 0.84, "Metallic": 0.0, "Specular": 0.18, "NormalStrength": 0.12, "RainGrimeStrength": 0.05, "BaseSplashStrength": 0.0, "BaseMossStrength": 0.0},
    )
    make_mi(
        "MI_Arch_WindsockWhite",
        m_arch,
        vectors={"BaseColor": (0.76, 0.75, 0.72)},
        scalars={"Roughness": 0.84, "Metallic": 0.0, "Specular": 0.18, "NormalStrength": 0.12, "RainGrimeStrength": 0.05, "BaseSplashStrength": 0.0, "BaseMossStrength": 0.0},
    )
    make_mi(
        "MI_Arch_CastIron",
        m_arch,
        vectors={"BaseColor": (0.11, 0.115, 0.122)},
        scalars={"Roughness": 0.56, "Metallic": 0.76, "Specular": 0.48, "DetailTileM": 0.8, "NormalStrength": 0.95, "DetailRoughBase": 0.54, "RainGrimeStrength": 0.28, "BaseSplashStrength": 0.34, "BaseMossStrength": 0.08, "TyreScuffStrength": 0.24},
        textures={"DetailNormal": t_steel_n, "DetailNormalMid": t_steel_n, "DetailORM": t_steel_orm},
    )
    make_mi(
        "MI_Arch_DrainTrough",
        m_arch,
        vectors={"BaseColor": (0.012, 0.013, 0.014)},
        scalars={"Roughness": 0.82, "Metallic": 0.0, "Specular": 0.18, "NormalStrength": 0.25, "RainGrimeStrength": 0.0, "BaseSplashStrength": 0.0, "BaseMossStrength": 0.0},
    )
    make_mi(
        "MI_Arch_TimingLoopTar",
        m_arch,
        vectors={"BaseColor": (0.014, 0.014, 0.016)},
        scalars={"Roughness": 0.42, "Metallic": 0.0, "Specular": 0.46, "DetailTileM": 0.7, "NormalStrength": 0.48, "DetailRoughBase": 0.48, "RainGrimeStrength": 0.0, "BaseSplashStrength": 0.0, "BaseMossStrength": 0.0},
        textures={"DetailNormal": t_rubber_n, "DetailNormalMid": t_rubber_n, "DetailORM": t_rubber_orm},
    )
    make_mi(
        "MI_Arch_GlassLens",
        m_arch,
        vectors={"BaseColor": (0.012, 0.018, 0.028)},
        scalars={"Roughness": 0.08, "Metallic": 0.12, "Specular": 0.72, "NormalStrength": 0.02, "RainGrimeStrength": 0.0, "BaseSplashStrength": 0.0, "BaseMossStrength": 0.0},
    )
    # Track 1.1 Wave 1: Matte Opaque Skyline Silhouette Materials (zero shimmer, zero shadows, zero WPO)
    make_mi(
        "MI_Arch_SkylineCanopy",
        m_arch,
        vectors={"BaseColor": (0.032, 0.056, 0.026)},
        scalars={"Roughness": 0.95, "Metallic": 0.0, "Specular": 0.04, "DetailTileM": 6.0, "NormalStrength": 0.25, "RainGrimeStrength": 0.0, "BaseSplashStrength": 0.0, "BaseMossStrength": 0.0, "TyreScuffStrength": 0.0},
    )
    make_mi(
        "MI_Arch_SkylineBark",
        m_arch,
        vectors={"BaseColor": (0.042, 0.030, 0.018)},
        scalars={"Roughness": 0.95, "Metallic": 0.0, "Specular": 0.06, "NormalStrength": 0.15, "RainGrimeStrength": 0.0, "BaseSplashStrength": 0.0, "BaseMossStrength": 0.0, "TyreScuffStrength": 0.0},
    )
    make_mi(
        "MI_Arch_SkylineMieHill",
        m_arch,
        vectors={"BaseColor": (0.044, 0.068, 0.062)},
        scalars={"Roughness": 0.96, "Metallic": 0.0, "Specular": 0.03, "DetailTileM": 18.0, "NormalStrength": 0.18, "RainGrimeStrength": 0.0, "BaseSplashStrength": 0.0, "BaseMossStrength": 0.0, "TyreScuffStrength": 0.0},
    )

    # ------------------------------------------------------------------
    # 4-Circuit Biome Forest Understory Material Instances (Zero WPO!)
    # ------------------------------------------------------------------
    make_mi(
        "MI_Understory_Silverstone",
        m_under,
        vectors={
            "FernColorA": (0.036, 0.086, 0.020),
            "FernColorB": (0.078, 0.114, 0.028),
            "ShrubColorA": (0.028, 0.068, 0.020),
            "ShrubColorB": (0.064, 0.090, 0.028),
            "TwigBarkColor": (0.048, 0.036, 0.022),
            "LitterColorA": (0.056, 0.044, 0.022),
            "LitterColorB": (0.094, 0.068, 0.030),
            "SSSColor": (0.064, 0.098, 0.024),
        },
    )
    make_mi(
        "MI_Understory_Spa",
        m_under,
        vectors={
            "FernColorA": (0.024, 0.074, 0.018),
            "FernColorB": (0.054, 0.096, 0.022),
            "ShrubColorA": (0.018, 0.056, 0.016),
            "ShrubColorB": (0.044, 0.076, 0.022),
            "TwigBarkColor": (0.040, 0.028, 0.018),
            "LitterColorA": (0.044, 0.032, 0.016),
            "LitterColorB": (0.076, 0.052, 0.022),
            "SSSColor": (0.046, 0.082, 0.020),
        },
    )
    make_mi(
        "MI_Understory_Suzuka",
        m_under,
        vectors={
            "FernColorA": (0.034, 0.082, 0.022),
            "FernColorB": (0.082, 0.104, 0.028),
            "ShrubColorA": (0.030, 0.066, 0.020),
            "ShrubColorB": (0.092, 0.074, 0.026),  # Warm Mie autumn hint
            "TwigBarkColor": (0.046, 0.032, 0.020),
            "LitterColorA": (0.064, 0.042, 0.020),
            "LitterColorB": (0.116, 0.068, 0.026),
            "SSSColor": (0.068, 0.092, 0.024),
        },
    )
    make_mi(
        "MI_Understory_Monza",
        m_under,
        vectors={
            "FernColorA": (0.038, 0.088, 0.022),
            "FernColorB": (0.084, 0.112, 0.028),
            "ShrubColorA": (0.032, 0.072, 0.020),
            "ShrubColorB": (0.076, 0.092, 0.028),
            "TwigBarkColor": (0.052, 0.038, 0.024),
            "LitterColorA": (0.068, 0.048, 0.022),
            "LitterColorB": (0.112, 0.078, 0.032),  # Warm Lombardy oak leaf duff
            "SSSColor": (0.068, 0.100, 0.025),
        },
    )

    u.log("TrackWave3Materials: ALL Wave 3 FIA detail & 4-circuit understory materials built cleanly (0 road assets touched)!")


if __name__ == "__main__":
    main()
