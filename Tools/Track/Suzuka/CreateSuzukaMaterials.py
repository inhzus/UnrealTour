"""Author all Suzuka Circuit Track 1.0 PBR materials under /Game/Track/Suzuka/Materials/
via unified TrackMaterialCore (preserving 100% of Rain v2 Wave 1A M1 + M5 wetness & ripples):
  - M_SuzukaAsphalt    : 2K Japanese tarmac + resurfacing patches, tar snakes, timing loops & marbles
  - M_SuzukaKerb       : FIA Crimson Red (#A80605) & Off-White (#D6D4CC) kerbs + UV3 slope-fix
  - M_SuzukaRunoff     : 2K world-aligned runoff tarmac + Height-Lerp rims
  - M_SuzukaGravel     : Non-corduroy 3-scale domain-warped Japanese river gravel + excursion ruts
  - M_SuzukaTerrain    : Nanite 2K Mie Prefecture autumn turf + clay-loam verge + rock slopes
  - M_SuzukaArmco / M_SuzukaTyreWall / M_SuzukaStructure / M_SuzukaCore : Biplanar Nanite structures
  - M_SuzukaWeathering : 5-class zero-collision surface weathering & crimson-white FIA chevrons

Run as an Unreal Python commandlet:
    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended \
        -nosplash -nop4 -run=pythonscript -script=<abs>/Tools/Track/Suzuka/CreateSuzukaMaterials.py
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
    AsphaltProfile,
    BiplanarMatSpec,
    GravelProfile,
    KerbProfile,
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
)

ROOT = Path(__file__).resolve().parents[3]
SUZUKA_PBR_SRC = ROOT / "Saved" / "SuzukaPBR"
SUZUKA_TEX_FOLDER = "/Game/Track/Suzuka/Textures"
SPA_TEX_FOLDER = "/Game/Track/Spa/Textures"
MAT_FOLDER = "/Game/Track/Suzuka/Materials"


def _load_spa_tex(name: str) -> u.Texture2D:
    path = f"{SPA_TEX_FOLDER}/{name}"
    t = ASSETS.load_asset(path)
    assert t, f"Missing shared 2K PBR texture {path}"
    return t


core = load_core_assets()
core.ground_mask_default = _load_spa_tex("T_Spa_GroundMask_Default")

# Track 1.2 cleanup: T_Suzuka_GrassMie_* and legacy Spa Asphalt/Gravel/Rock procedural maps were
# retired after Track 1.1 Wave 2 migrated those slots to shared 2K CC0 PBR maps under /Game/Track/PBR/.
assert (
    core.cc0_asphalt_base and core.cc0_asphalt_norm and core.cc0_asphalt_orm
    and core.cc0_gravel_base and core.cc0_gravel_norm and core.cc0_gravel_orm
    and core.cc0_grass_base and core.cc0_grass_norm and core.cc0_grass_orm
    and core.cc0_rock_base and core.cc0_rock_norm and core.cc0_rock_orm
), "Missing shared 2K CC0 PBR textures under /Game/Track/PBR/ (run ImportTrackPBRTextures.py)"

suzuka_tex = import_pbr_texture_set(
    SUZUKA_PBR_SRC,
    SUZUKA_TEX_FOLDER,
    [
        "T_Suzuka_SoilMie_Base", "T_Suzuka_SoilMie_Normal", "T_Suzuka_SoilMie_ORM",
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
    "Soil_Base": suzuka_tex["T_Suzuka_SoilMie_Base"],
    "Soil_Normal": suzuka_tex["T_Suzuka_SoilMie_Normal"],
    "Soil_ORM": suzuka_tex["T_Suzuka_SoilMie_ORM"],
    "Rock_Base": core.cc0_rock_base,
    "Rock_Normal": core.cc0_rock_norm,
    "Rock_ORM": core.cc0_rock_orm,
    "Armco_Normal": _load_spa_tex("T_Spa_Armco_Normal"),
    "Armco_ORM": _load_spa_tex("T_Spa_Armco_ORM"),
    "RubberTyre_Normal": _load_spa_tex("T_Spa_RubberTyre_Normal"),
    "RubberTyre_ORM": _load_spa_tex("T_Spa_RubberTyre_ORM"),
}

# 1. M_SuzukaAsphalt — High-grip Japanese volcanic tarmac (2900 m half-lap period)
build_road_asphalt_material(
    MAT_FOLDER,
    AsphaltProfile(
        mat_name="M_SuzukaAsphalt",
        period_m=2900.0,
        coarse_u_scale=0.14,
        coarse_mod=406.0,
        coarse_sin_freq=0.06499848,
        fine_u_scale=0.42,
        fine_mod=1218.0,
        fine_cos_freq=0.12999695,
        micro_uv_scale=0.595,
        macro_uv_scale=0.183,
        astro_uv_scale=0.68,
        asp_norm_divisor=0.043,
        tarmac_base_gain=0.97,
        white_line_tint_gain=0.94,
        white_line_chip_lo=0.62,
        white_line_chip_hi=0.90,
        white_line_chip_weight=0.40,
        white_line_chip_binder=(0.044, 0.045, 0.048),
        transverse_pitch_m=46.0,
        transverse_strength=0.34,
        tar_seam_strength=0.58,
        patch_slab_strength=0.62,
        timing_loop_strength=0.68,
        repair_tint=(0.86, 0.88, 0.91),
        rubber_dark=0.54,
        dry_spec=0.36,
        groove_spec=0.43,
        white_line_spec=0.43,
        spec_max=0.52,
        dry_rough_inner=0.76,
        dry_rough_outer=0.82,
        dry_rough_clamp=(0.74, 0.86),
        groove_rough_base=0.61,
        groove_rough_clamp=(0.57, 0.68),
        road_rough_floor=0.57,
        mip_comp_gain=0.13,
        drain_rough=0.58,
        white_line_rough=0.60,
        white_line_rough_clamp=(0.55, 0.74),
        wobble_sin_freq=0.12999695,
    ),
    tex,
    core,
)

# 2. M_SuzukaKerb — Crisp Crimson Red & Off-White kerbs (with UV3 slope fix)
build_kerb_material(
    MAT_FOLDER,
    KerbProfile(
        mat_name="M_SuzukaKerb",
        raw_concrete_rgb=(0.255, 0.250, 0.238),
        chip_albedo_weight=0.62,
        groove_dark=0.44,
        trough_dark=0.080,
        lip_crease_dark=0.24,
        scuff_dark=0.66,
        scuff_strength=0.70,
        paint_spec=0.48,
        spec_max=0.52,
        paint_rough_base=0.47,
        paint_rough_crest_drop=0.07,
        paint_rough_orm_scale=0.28,
        paint_rough_min=0.40,
        scuff_rough=0.62,
    ),
    tex,
    core,
)

# 3. M_SuzukaRunoff
build_runoff_material(
    MAT_FOLDER,
    RunoffProfile(
        mat_name="M_SuzukaRunoff",
        gravel_tint=(1.10, 1.05, 0.96),
        soil_gain=0.82,
        soil_blend=0.74,
        gravel_blend=0.74,
        rough_min=0.62,
        soil_rough=0.91,
        gravel_rough=0.90,
        soil_spec=0.15,
        gravel_spec=0.17,
    ),
    tex,
    core,
)

# 4. M_SuzukaGravel — Non-corduroy domain-warped 3-scale Japanese river gravel
build_gravel_material(
    MAT_FOLDER,
    GravelProfile(
        mat_name="M_SuzukaGravel",
        gravel_tint=(1.12, 1.07, 0.96),
        albedo_gain=1.18,
        soil_gain=0.82,
        soil_blend=0.74,
    ),
    tex,
    core,
)

# 5. M_SuzukaTerrain — Mie Prefecture autumn afternoon hillsides
SUZUKA_TERRAIN_BASE_HLSL = """
struct MieNoise {
    float H21(float2 p) { p = frac(p * float2(127.1, 311.7)); p += dot(p, p + 34.7); return frac(p.x * p.y); }
    float VN(float2 p) {
        float2 i = floor(p), f = frac(p); f = f * f * (3.0 - 2.0 * f);
        float a = H21(i), b = H21(i + float2(1., 0.)), c = H21(i + float2(0., 1.)), d = H21(i + float2(1., 1.));
        return lerp(lerp(a, b, f.x), lerp(c, d, f.x), f.y);
    }
    float FBM(float2 p) { return 0.54 * VN(p) + 0.29 * VN(p * 2.07 + 13.7) + 0.17 * VN(p * 4.11 + 5.9); }
};
MieNoise n;
float2 m = Pos.xy * 0.01;
float soilBlend = W.x, gravelBlend = W.y, rockBlend = W.z, nearMask = W.w;
float3 gMix = lerp(Grass1, Grass2, 0.38);
float macroPatch = n.FBM(m * 0.024 + 5.1);
float medClump   = n.VN(m * 0.15 + 19.7);
float canopy     = n.FBM(m * 0.0068 + 31.4);
float autumnPatch = n.VN(m * 0.0042 + 12.6);
gMix *= lerp(0.74, 1.24, macroPatch) * lerp(0.86, 1.14, medClump) * lerp(0.76, 1.10, GrassORM.r);
float stripe = smoothstep(-0.60, 0.60, sin(dot(m, float2(0.78, 0.62)) * 0.54));
gMix *= 1.0 + (stripe - 0.5) * 0.130 * nearMask * (1.0 - soilBlend * 0.85);
float ndotv = saturate(dot(normalize(VNorm), normalize(CamVec)));
gMix += pow(1.0 - ndotv, 3.8) * 0.036 * float3(0.145, 0.128, 0.044) * (1.0 - soilBlend * 0.85);
float elevFrac = saturate(Pos.z / 4040.0);
float cedarFloor = smoothstep(0.22, 0.70, canopy + (1.0 - nearMask) * 0.24);
float3 deepCedar = gMix * float3(0.46, 0.56, 0.44);
float3 cedarDuff = float3(0.046, 0.038, 0.022) * lerp(0.76, 1.14, macroPatch);
float3 mossUnder = float3(0.036, 0.048, 0.024) * lerp(0.80, 1.14, medClump);
float3 warmTurf  = gMix * float3(0.94, 0.90, 0.72);
float3 hillside  = lerp(warmTurf, lerp(lerp(deepCedar, cedarDuff, 0.42), mossUnder, 0.24), cedarFloor);
float susuki = smoothstep(0.56, 0.86, autumnPatch) * (0.35 + 0.65 * elevFrac) * (1.0 - nearMask * 0.76);
hillside = lerp(hillside, hillside * float3(1.26, 1.04, 0.64), susuki * 0.36);
float3 turfCol = lerp(hillside, gMix, nearMask * 0.78);
float3 soilCol = SoilBase * lerp(0.76, 1.08, SoilORM.r) * 0.92;
float3 gravCol = SoilBase * float3(1.38, 1.38, 1.36) * lerp(0.84, 1.12, SoilORM.b);
float3 col = lerp(lerp(turfCol, soilCol, soilBlend), gravCol, gravelBlend * 0.80);
float3 rockCol = RockBase * float3(1.04, 1.02, 0.98) * lerp(0.80, 1.12, RockORM.r) * lerp(0.86, 1.14, macroPatch);
return max(lerp(col, rockCol, rockBlend * 0.80), 0.0);
"""

SUZUKA_TERRAIN_ROUGH_HLSL = """
float2 m = Pos.xy * 0.01;
float stripe = smoothstep(-0.60, 0.60, sin(dot(m, float2(0.78, 0.62)) * 0.54));
float grassR = clamp(0.90 + (GrassORM.g - 0.90) * 0.65 + (stripe - 0.5) * -0.120 * W.w * (1.0 - W.x * 0.85), 0.84, 0.96);
float soilR  = clamp(0.88 + (SoilORM.g - 0.86) * 0.50, 0.80, 0.96);
float rockR  = clamp(0.84 + (RockORM.g - 0.82) * 0.45, 0.70, 0.96);
return lerp(lerp(grassR, soilR, max(W.x, W.y * 0.75)), rockR, W.z * 0.82);
"""

SUZUKA_TERRAIN_SPEC_HLSL = "return lerp(lerp(0.115, 0.130, max(W.x, W.y)), 0.20, W.z);"

build_terrain_material(
    MAT_FOLDER,
    TerrainProfile(
        mat_name="M_SuzukaTerrain",
        has_rock_slope=True,
        biome_base_hlsl=SUZUKA_TERRAIN_BASE_HLSL,
        biome_rough_hlsl=SUZUKA_TERRAIN_ROUGH_HLSL,
        biome_spec_hlsl=SUZUKA_TERRAIN_SPEC_HLSL,
        steep_lo=0.16,
        steep_hi=0.40,
    ),
    tex,
    core,
)

# 6. Biplanar Nanite Barrier & Structure Materials
for spec, norm_tex, orm_tex in (
    (BiplanarMatSpec("M_SuzukaArmco", "Armco_Normal", "Armco_ORM", 1.45, 0.44, 0.56, 0.50, 0.94,
                     scuff_strength=0.84, joint_strength=0.58, rain_strength=0.34, splash_strength=0.40,
                     moss_strength=0.10, use_uv0_height=True, wet_profile="armco", albedo_cap=0.56),
     tex["Armco_Normal"], tex["Armco_ORM"]),
    (BiplanarMatSpec("M_SuzukaTyreWall", "RubberTyre_Normal", "RubberTyre_ORM", 1.10, 0.88, 0.0, 0.26, 1.22,
                     scuff_strength=0.65, joint_strength=0.0, rain_strength=0.20, splash_strength=0.36,
                     moss_strength=0.08, use_uv0_height=True, wet_profile="tyre", albedo_cap=0.56),
     tex["RubberTyre_Normal"], tex["RubberTyre_ORM"]),
    (BiplanarMatSpec("M_SuzukaStructure", "Conc_Normal", "Conc_ORM", 2.85, 0.84, 0.0, 0.34, 1.08,
                     scuff_strength=0.72, joint_strength=0.80, rain_strength=0.44, splash_strength=0.44,
                     moss_strength=0.18, use_uv0_height=False, wet_profile="concrete", albedo_cap=0.56),
     core.conc_shared_norm, core.conc_shared_orm),
    (BiplanarMatSpec("M_SuzukaCore", "Conc_Normal", "Conc_ORM", 2.60, 0.78, 0.04, 0.38, 0.96,
                     scuff_strength=0.35, joint_strength=0.65, rain_strength=0.42, splash_strength=0.40,
                     moss_strength=0.14, use_uv0_height=False, wet_profile="concrete", albedo_cap=0.56),
     core.conc_shared_norm, core.conc_shared_orm),
):
    build_biplanar_nanite_mat(MAT_FOLDER, spec, norm_tex, orm_tex, core)

# 7. M_SuzukaWeathering
build_weathering_material(
    MAT_FOLDER,
    WeatheringProfile(
        mat_name="M_SuzukaWeathering",
        gravel_dust_lo=(0.155, 0.148, 0.135),
        gravel_dust_hi=(0.215, 0.202, 0.180),
        chevron_white=(0.76, 0.76, 0.74),
        skid_rough=0.52,
        kerb_scuff_rough=0.60,
        skid_spec=0.44,
        kerb_scuff_spec=0.42,
    ),
    tex["Asphalt_ORM"],
    tex["Gravel_ORM"],
    core,
)

u.log("All Suzuka Track 1.0 materials built cleanly via TrackMaterialCore.")
