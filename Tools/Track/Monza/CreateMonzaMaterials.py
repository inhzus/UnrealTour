"""Author all Autodromo Nazionale Monza Track 1.0 PBR materials under /Game/Track/Monza/Materials/
via unified TrackMaterialCore (preserving 100% of Rain v2 Wave 1A M1 + M5 wetness & ripples):
  - M_MonzaAsphalt    : 2K Italian SMA tarmac (exact 2896.5 m half-lap, R >= 0.58) + patches/tar/marbles
  - M_MonzaKerb       : Italian Tricolore (Verde/Bianco/Rosso) kerbs + UV3 slope-fix & precast joints
  - M_MonzaRunoff     : 2K world-aligned runoff tarmac + Height-Lerp rims
  - M_MonzaGravel     : Non-corduroy 3-scale domain-warped Alpine dolomite gravel + excursion ruts
  - M_MonzaTerrain    : Nanite 2K Parco di Monza Lombardy parkland turf + woodland duff
  - M_MonzaArmco / M_MonzaTyreWall / M_MonzaStructure / M_MonzaCore : Biplanar Nanite structures
  - M_MonzaWeathering : 5-class surface weathering & Italian FIA chevrons
  - MI_MonzaGrassTuft / MI_MonzaLeaf_* / M_MonzaCanopyReflProxy : Anti-shimmer foliage & proxy

Run as an Unreal Python commandlet:
    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended \
        -nosplash -nop4 -run=pythonscript -script=<abs>/Tools/Track/Monza/CreateMonzaMaterials.py
"""

from __future__ import annotations

import sys
from pathlib import Path
import unreal as u

_TRACK_TOOLS_DIR = str(Path(__file__).resolve().parents[1])
if _TRACK_TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TRACK_TOOLS_DIR)

from Materials.TrackMaterialCore import (
    ASSETS,
    EDIT,
    AsphaltProfile,
    BiplanarMatSpec,
    GravelProfile,
    KerbProfile,
    MaterialGraphBuilder,
    RunoffProfile,
    TerrainProfile,
    WeatheringProfile,
    build_biplanar_nanite_mat,
    build_gravel_material,
    build_kerb_material,
    build_road_asphalt_material,
    build_runoff_material,
    build_terrain_material,
    build_weathering_material,
    import_pbr_texture_set,
    load_core_assets,
    open_material,
    open_mi,
    save_material,
)

ROOT = Path(__file__).resolve().parents[3]
MONZA_PBR_SRC = ROOT / "Saved" / "MonzaPBR"
MONZA_TEX_FOLDER = "/Game/Track/Monza/Textures"
SPA_TEX_FOLDER = "/Game/Track/Spa/Textures"
MAT_FOLDER = "/Game/Track/Monza/Materials"


def _load_spa_tex(name: str) -> u.Texture2D:
    path = f"{SPA_TEX_FOLDER}/{name}"
    t = ASSETS.load_asset(path)
    assert t, f"Missing shared 2K PBR texture {path}"
    return t


core = load_core_assets()
core.ground_mask_default = _load_spa_tex("T_Spa_GroundMask_Default")

if MONZA_PBR_SRC.exists():
    pngs = sorted(MONZA_PBR_SRC.glob("T_Monza_*.png"))
    assert len(pngs) <= 6, f"Monza texture budget exceeded: {len(pngs)} > 6"

# Track 1.2 cleanup: T_Monza_GrassLombardy_* and legacy Spa Asphalt/Gravel procedural maps were
# retired after Track 1.1 Wave 2 migrated those slots to shared 2K CC0 PBR maps under /Game/Track/PBR/.
assert (
    core.cc0_asphalt_base and core.cc0_asphalt_norm and core.cc0_asphalt_orm
    and core.cc0_gravel_base and core.cc0_gravel_norm and core.cc0_gravel_orm
    and core.cc0_grass_base and core.cc0_grass_norm and core.cc0_grass_orm
), "Missing shared 2K CC0 PBR textures under /Game/Track/PBR/ (run ImportTrackPBRTextures.py)"

monza_tex = import_pbr_texture_set(
    MONZA_PBR_SRC,
    MONZA_TEX_FOLDER,
    [
        "T_Monza_SoilLombardy_Base", "T_Monza_SoilLombardy_Normal", "T_Monza_SoilLombardy_ORM",
    ],
    allow_existing_if_missing_png=True,
)

tex = {
    "Asphalt_Base": core.cc0_asphalt_base,
    "Asphalt_Normal": core.cc0_asphalt_norm,
    "Asphalt_ORM": _load_spa_tex("T_Spa_Asphalt_ORM"),
    "Astroturf_Base": _load_spa_tex("T_Spa_Astroturf_Base"),
    "Astroturf_Normal": _load_spa_tex("T_Spa_Astroturf_Normal"),
    "Astroturf_ORM": _load_spa_tex("T_Spa_Astroturf_ORM"),
    "KerbConcrete_Normal": _load_spa_tex("T_Spa_KerbConcrete_Normal"),
    "KerbConcrete_ORM": _load_spa_tex("T_Spa_KerbConcrete_ORM"),
    "AsphaltRunoff_Base": _load_spa_tex("T_Spa_AsphaltRunoff_Base"),
    "AsphaltRunoff_Normal": _load_spa_tex("T_Spa_AsphaltRunoff_Normal"),
    "AsphaltRunoff_ORM": _load_spa_tex("T_Spa_AsphaltRunoff_ORM"),
    "Gravel_Base": core.cc0_gravel_base,
    "Gravel_Normal": core.cc0_gravel_norm,
    "Gravel_ORM": _load_spa_tex("T_Spa_GravelArdennes_ORM"),
    "Grass_Base": core.cc0_grass_base,
    "Grass_Normal": core.cc0_grass_norm,
    "Grass_ORM": core.cc0_grass_orm,
    "Soil_Base": monza_tex["T_Monza_SoilLombardy_Base"],
    "Soil_Normal": monza_tex["T_Monza_SoilLombardy_Normal"],
    "Soil_ORM": monza_tex["T_Monza_SoilLombardy_ORM"],
    "Armco_Normal": _load_spa_tex("T_Spa_Armco_Normal"),
    "Armco_ORM": _load_spa_tex("T_Spa_Armco_ORM"),
    "RubberTyre_Normal": _load_spa_tex("T_Spa_RubberTyre_Normal"),
    "RubberTyre_ORM": _load_spa_tex("T_Spa_RubberTyre_ORM"),
}

# 1. M_MonzaAsphalt — 2896.5 m exact half-lap periodicity, dry Roughness strictly >= 0.58
build_road_asphalt_material(
    MAT_FOLDER,
    AsphaltProfile(
        mat_name="M_MonzaAsphalt",
        period_m=2896.5,
        coarse_u_scale=0.13982393,
        coarse_mod=405.0,
        coarse_sin_freq=0.06507703,
        fine_u_scale=0.41947178,
        fine_mod=1215.0,
        fine_cos_freq=0.13015406,
        micro_uv_scale=0.595,
        macro_uv_scale=0.183,
        astro_uv_scale=0.68,
        asp_norm_divisor=0.043,
        tarmac_base_gain=0.96,
        white_line_tint_gain=0.94,
        white_line_chip_lo=0.62,
        white_line_chip_hi=0.90,
        white_line_chip_weight=0.40,
        white_line_chip_binder=(0.040, 0.041, 0.044),
        transverse_pitch_m=46.0,
        transverse_strength=0.34,
        tar_seam_strength=0.52,
        patch_slab_strength=0.58,
        timing_loop_strength=0.68,
        repair_tint=(0.86, 0.88, 0.91),
        rubber_dark=0.54,
        dry_spec=0.35,
        groove_spec=0.42,
        white_line_spec=0.42,
        spec_max=0.50,
        dry_rough_inner=0.76,
        dry_rough_outer=0.83,
        dry_rough_clamp=(0.74, 0.87),
        groove_rough_base=0.62,
        groove_rough_clamp=(0.59, 0.70),
        road_rough_floor=0.58,
        mip_comp_gain=0.13,
        drain_rough=0.60,
        white_line_rough=0.62,
        white_line_rough_clamp=(0.58, 0.76),
        wobble_sin_freq=0.13015406,
    ),
    tex,
    core,
)

# 2. M_MonzaKerb — Italian Tricolore concrete kerbs (with UV3 slope fix)
build_kerb_material(
    MAT_FOLDER,
    KerbProfile(
        mat_name="M_MonzaKerb",
        raw_concrete_rgb=(0.255, 0.250, 0.238),
        chip_albedo_weight=0.56,
        groove_dark=0.42,
        trough_dark=0.080,
        lip_crease_dark=0.22,
        scuff_dark=0.64,
        scuff_strength=0.68,
        paint_spec=0.46,
        spec_max=0.50,
        paint_rough_base=0.48,
        paint_rough_crest_drop=0.06,
        paint_rough_orm_scale=0.28,
        paint_rough_min=0.42,
        scuff_rough=0.62,
    ),
    tex,
    core,
)

# 3. M_MonzaRunoff
build_runoff_material(
    MAT_FOLDER,
    RunoffProfile(
        mat_name="M_MonzaRunoff",
        gravel_tint=(1.16, 1.12, 1.04),
        soil_gain=0.84,
        soil_blend=0.74,
        gravel_blend=0.74,
        rough_min=0.64,
        soil_rough=0.91,
        gravel_rough=0.90,
        soil_spec=0.15,
        gravel_spec=0.17,
    ),
    tex,
    core,
)

# 4. M_MonzaGravel — Non-corduroy domain-warped 3-scale pale Alpine dolomite gravel
build_gravel_material(
    MAT_FOLDER,
    GravelProfile(
        mat_name="M_MonzaGravel",
        gravel_tint=(1.18, 1.14, 1.05),
        albedo_gain=1.16,
        soil_gain=0.84,
        soil_blend=0.74,
    ),
    tex,
    core,
)

# 5. M_MonzaTerrain — Parco di Monza Lombardy parkland turf + broadleaf woodland duff
MONZA_TERRAIN_BASE_HLSL = """
struct LombNoise {
    float H21(float2 p) { p = frac(p * float2(127.1, 311.7)); p += dot(p, p + 34.7); return frac(p.x * p.y); }
    float VN(float2 p) {
        float2 i = floor(p), f = frac(p); f = f * f * (3.0 - 2.0 * f);
        float a = H21(i), b = H21(i + float2(1., 0.)), c = H21(i + float2(0., 1.)), d = H21(i + float2(1., 1.));
        return lerp(lerp(a, b, f.x), lerp(c, d, f.x), f.y);
    }
    float FBM(float2 p) { return 0.54 * VN(p) + 0.29 * VN(p * 2.07 + 13.7) + 0.17 * VN(p * 4.11 + 5.9); }
};
LombNoise n;
float2 m = Pos.xy * 0.01;
float soilBlend = W.x, gravelBlend = W.y, nearMask = W.w;
float3 gMix = lerp(Grass1, Grass2, 0.38);
float macroPatch = n.FBM(m * 0.020 + 7.3);
float medClump   = n.VN(m * 0.14 + 19.7);
float canopy     = n.FBM(m * 0.0055 + 23.4);
gMix *= lerp(0.78, 1.20, macroPatch) * lerp(0.88, 1.12, medClump) * lerp(0.78, 1.10, GrassORM.r);
float stripe = smoothstep(-0.60, 0.60, sin(dot(m, float2(0.995, 0.095)) * 0.54));
gMix *= 1.0 + (stripe - 0.5) * 0.120 * nearMask * (1.0 - soilBlend * 0.85);
float ndotv = saturate(dot(normalize(VNorm), normalize(CamVec)));
gMix += pow(1.0 - ndotv, 3.8) * 0.032 * float3(0.115, 0.132, 0.042) * (1.0 - soilBlend * 0.85);
float woodFloor = smoothstep(0.26, 0.72, canopy + (1.0 - nearMask) * 0.22);
float3 deepMeadow = gMix * float3(0.54, 0.62, 0.48);
float3 leafDuff   = float3(0.056, 0.048, 0.028) * lerp(0.78, 1.14, macroPatch);
float3 parkland   = lerp(gMix * float3(0.96, 0.98, 0.82), lerp(deepMeadow, leafDuff, 0.38), woodFloor);
float3 turfCol = lerp(parkland, gMix, nearMask * 0.80);
float3 soilCol = SoilBase * lerp(0.78, 1.08, SoilORM.r) * 0.92;
float3 gravCol = SoilBase * float3(1.38, 1.38, 1.35) * lerp(0.84, 1.12, SoilORM.b);
return max(lerp(lerp(turfCol, soilCol, soilBlend), gravCol, gravelBlend * 0.80), 0.0);
"""

MONZA_TERRAIN_ROUGH_HLSL = """
float2 m = Pos.xy * 0.01;
float stripe = smoothstep(-0.60, 0.60, sin(dot(m, float2(0.995, 0.095)) * 0.54));
float grassR = clamp(0.90 + (GrassORM.g - 0.90) * 0.65 + (stripe - 0.5) * -0.110 * W.w * (1.0 - W.x * 0.85), 0.84, 0.96);
float soilR  = clamp(0.88 + (SoilORM.g - 0.86) * 0.50, 0.80, 0.96);
return lerp(grassR, soilR, max(W.x, W.y * 0.75));
"""

MONZA_TERRAIN_SPEC_HLSL = "return lerp(0.115, 0.130, max(W.x, W.y));"

build_terrain_material(
    MAT_FOLDER,
    TerrainProfile(
        mat_name="M_MonzaTerrain",
        has_rock_slope=False,
        biome_base_hlsl=MONZA_TERRAIN_BASE_HLSL,
        biome_rough_hlsl=MONZA_TERRAIN_ROUGH_HLSL,
        biome_spec_hlsl=MONZA_TERRAIN_SPEC_HLSL,
        grass_mid_norm=0.70,
    ),
    tex,
    core,
)

# 6. Biplanar Nanite Barrier & Structure Materials (historic 1955 Sopraelevata moss & weathering)
for spec, norm_tex, orm_tex in (
    (BiplanarMatSpec("M_MonzaArmco", "Armco_Normal", "Armco_ORM", 1.45, 0.46, 0.52, 0.48, 0.94,
                     scuff_strength=0.84, joint_strength=0.60, rain_strength=0.34, splash_strength=0.40,
                     moss_strength=0.14, use_uv0_height=True, wet_profile="armco", albedo_cap=0.56),
     tex["Armco_Normal"], tex["Armco_ORM"]),
    (BiplanarMatSpec("M_MonzaTyreWall", "RubberTyre_Normal", "RubberTyre_ORM", 1.10, 0.88, 0.0, 0.26, 1.22,
                     scuff_strength=0.65, joint_strength=0.0, rain_strength=0.20, splash_strength=0.36,
                     moss_strength=0.10, use_uv0_height=True, wet_profile="tyre", albedo_cap=0.56),
     tex["RubberTyre_Normal"], tex["RubberTyre_ORM"]),
    (BiplanarMatSpec("M_MonzaStructure", "Conc_Normal", "Conc_ORM", 2.85, 0.86, 0.0, 0.32, 1.12,
                     scuff_strength=0.72, joint_strength=0.82, rain_strength=0.52, splash_strength=0.48,
                     moss_strength=0.36, use_uv0_height=False, wet_profile="concrete", albedo_cap=0.56),
     core.conc_shared_norm, core.conc_shared_orm),
    (BiplanarMatSpec("M_MonzaCore", "Conc_Normal", "Conc_ORM", 2.60, 0.80, 0.04, 0.36, 0.96,
                     scuff_strength=0.35, joint_strength=0.65, rain_strength=0.42, splash_strength=0.40,
                     moss_strength=0.22, use_uv0_height=False, wet_profile="concrete", albedo_cap=0.56),
     core.conc_shared_norm, core.conc_shared_orm),
):
    build_biplanar_nanite_mat(MAT_FOLDER, spec, norm_tex, orm_tex, core)

# 7. M_MonzaWeathering
build_weathering_material(
    MAT_FOLDER,
    WeatheringProfile(
        mat_name="M_MonzaWeathering",
        gravel_dust_lo=(0.165, 0.160, 0.148),
        gravel_dust_hi=(0.225, 0.215, 0.195),
        chevron_white=(0.74, 0.74, 0.72),
        skid_rough=0.58,
        kerb_scuff_rough=0.62,
        skid_spec=0.42,
        kerb_scuff_spec=0.40,
    ),
    tex["Asphalt_ORM"],
    tex["Gravel_ORM"],
    core,
)

# 8. Lombardy Parkland Grass Tuft & Anti-Shimmer Broadleaf Leaf Instances + Canopy Reflection Proxy
mi_grass = open_mi(MAT_FOLDER, "MI_MonzaGrassTuft", "/Game/Track/M_GrassTuft")
EDIT.set_material_instance_vector_parameter_value(mi_grass, "LushColor", u.LinearColor(0.044, 0.078, 0.024, 1.0))
EDIT.set_material_instance_vector_parameter_value(mi_grass, "OliveColor", u.LinearColor(0.068, 0.098, 0.032, 1.0))
EDIT.set_material_instance_vector_parameter_value(mi_grass, "DryColor", u.LinearColor(0.140, 0.122, 0.048, 1.0))
EDIT.set_material_instance_vector_parameter_value(mi_grass, "RootColor", u.LinearColor(0.030, 0.036, 0.016, 1.0))
EDIT.set_material_instance_vector_parameter_value(mi_grass, "StripeParams", u.LinearColor(0.995, 0.095, 0.54, 0.12))
EDIT.set_material_instance_scalar_parameter_value(mi_grass, "DryBias", 0.24)
EDIT.set_material_instance_vector_parameter_value(mi_grass, "SSSColor", u.LinearColor(0.088, 0.132, 0.034, 1.0))
EDIT.update_material_instance(mi_grass)
assert ASSETS.save_loaded_asset(mi_grass, False)

for mi_name, parent_mi, tint_rgb in (
    ("MI_MonzaLeaf_EnglishOak", "/Game/Track/MI_EnglishOak_Leaf", (0.48, 0.58, 0.36, 1.0)),
    ("MI_MonzaLeaf_OldOak", "/Game/Track/MI_OldOak_Leaf", (0.44, 0.54, 0.34, 1.0)),
    ("MI_MonzaLeaf_EnglishBeech", "/Game/Track/MI_EnglishBeech_Leaf", (0.50, 0.60, 0.38, 1.0)),
):
    mi_leaf = open_mi(MAT_FOLDER, mi_name, parent_mi)
    EDIT.set_material_instance_vector_parameter_value(mi_leaf, "Tint", u.LinearColor(*tint_rgb))
    EDIT.set_material_instance_scalar_parameter_value(mi_leaf, "Roughness", 0.84)
    EDIT.set_material_instance_scalar_parameter_value(mi_leaf, "Specular", 0.14)
    EDIT.set_material_instance_scalar_parameter_value(mi_leaf, "AlphaBoost", 1.58)
    EDIT.set_material_instance_scalar_parameter_value(mi_leaf, "SssScale", 0.65)
    EDIT.update_material_instance(mi_leaf)
    assert ASSETS.save_loaded_asset(mi_leaf, False)

refl_mat = open_material(MAT_FOLDER, "M_MonzaCanopyReflProxy", nanite=False, two_sided=False)
rb = MaterialGraphBuilder(refl_mat, core)
rb.output(rb.node("Constant3Vector", -400, -180, constant=u.LinearColor(0.032, 0.056, 0.022, 1.0)), "BASE_COLOR")
rb.output(rb.node("Constant", -400, 0, r=0.88), "ROUGHNESS")
rb.output(rb.node("Constant", -400, 120, r=0.12), "SPECULAR")
rb.output(rb.node("Constant", -400, 240, r=0.0), "METALLIC")
EDIT.set_base_material_usage(refl_mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
save_material(refl_mat)

u.log("All Monza Track 1.0 materials built cleanly via TrackMaterialCore.")
