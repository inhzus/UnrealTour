"""Author all Spa-Francorchamps Track 1.0 PBR materials under /Game/Track/Spa/Materials/
via unified TrackMaterialCore (preserving 100% of Rain v2 Wave 1A M1 + M5 wetness & ripples):
  - M_SpaAsphalt   : 2K Belgian SMA asphalt + resurfacing patches, tar snakes, timing loops & marbles
  - M_SpaKerb      : Classic Spa FIA Red-Yellow kerbs with UV3 slope-fix & 0.667 m precast joints
  - M_SpaRunoff    : 2K world-aligned runoff tarmac + classic Spa green/red-yellow edge markings
  - M_SpaGravel    : Non-corduroy 3-scale domain-warped Ardennes gravel + excursion drag ruts
  - M_SpaTerrain   : Nanite 2K damp Ardennes forest turf + Height-Lerp verge/mud + slate slopes
  - M_SpaArmco / M_SpaTyreWall / M_SpaStructure / M_SpaCore : Biplanar Nanite weathered barriers/structures

Run as an Unreal Python commandlet:
    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended \
        -nosplash -nop4 -run=pythonscript -script=<abs>/Tools/Track/Spa/CreateSpaMaterials.py
"""

from __future__ import annotations

import os
import sys
from pathlib import Path
import unreal as u

_TRACK_TOOLS_DIR = str(Path(__file__).resolve().parents[1])
if _TRACK_TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TRACK_TOOLS_DIR)

from Materials.TrackMaterialCore import (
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
SRC = ROOT / "Saved" / "SpaPBR"
TEX_FOLDER = "/Game/Track/Spa/Textures"
MAT_FOLDER = "/Game/Track/Spa/Materials"

core = load_core_assets()

# Track 2.0-C Wave 1: All cross-track shared maps (Astroturf, AsphaltRunoff, ConcreteFormwork,
# GalvanizedSteel, RubberTread, GroundMask_Default) and 2K CC0 micro-textures (AsphaltCoarse,
# GravelAngular, GrassParkland, ArdennesShaleRock) are sourced from /Game/Track/PBR/.
# Only Spa's unique regional soil (T_Spa_SoilArdennes_*) remains in /Game/Track/Spa/Textures/.
assert (
    core.cc0_asphalt_coarse_base and core.cc0_asphalt_coarse_norm and core.cc0_asphalt_coarse_orm
    and core.cc0_gravel_angular_base and core.cc0_gravel_angular_norm and core.cc0_gravel_angular_orm
    and core.cc0_grass_base and core.cc0_grass_norm and core.cc0_grass_orm
    and core.cc0_rock_base and core.cc0_rock_norm and core.cc0_rock_orm
    and core.pbr_astroturf_base and core.pbr_astroturf_norm and core.pbr_astroturf_orm
    and core.pbr_runoff_base and core.pbr_runoff_norm and core.pbr_runoff_orm
    and core.pbr_steel_norm and core.pbr_steel_orm
    and core.pbr_rubber_norm and core.pbr_rubber_orm
), "Missing shared 2K PBR/CC0 textures under /Game/Track/PBR/ (run CalibrateCC0Textures.py + ImportTrackPBRTextures.py)"

SPA_TEXTURE_NAMES = [
    "T_Spa_SoilArdennes_Base", "T_Spa_SoilArdennes_Normal", "T_Spa_SoilArdennes_ORM",
]
raw_tex = import_pbr_texture_set(SRC, TEX_FOLDER, SPA_TEXTURE_NAMES, allow_existing_if_missing_png=True)

tex = {
    "Asphalt_Base": core.cc0_asphalt_coarse_base,
    "Asphalt_Normal": core.cc0_asphalt_coarse_norm,
    "Asphalt_ORM": core.cc0_asphalt_coarse_orm,
    "Astroturf_Base": core.pbr_astroturf_base,
    "Astroturf_Normal": core.pbr_astroturf_norm,
    "Astroturf_ORM": core.pbr_astroturf_orm,
    "KerbConcrete_Normal": core.conc_shared_norm,
    "KerbConcrete_ORM": core.conc_shared_orm,
    "AsphaltRunoff_Base": core.pbr_runoff_base,
    "AsphaltRunoff_Normal": core.pbr_runoff_norm,
    "AsphaltRunoff_ORM": core.pbr_runoff_orm,
    "Gravel_Base": core.cc0_gravel_angular_base,
    "Gravel_Normal": core.cc0_gravel_angular_norm,
    "Gravel_ORM": core.cc0_gravel_angular_orm,
    "Grass_Base": core.cc0_grass_base,
    "Grass_Normal": core.cc0_grass_norm,
    "Grass_ORM": core.cc0_grass_orm,
    "Soil_Base": raw_tex["T_Spa_SoilArdennes_Base"],
    "Soil_Normal": raw_tex["T_Spa_SoilArdennes_Normal"],
    "Soil_ORM": raw_tex["T_Spa_SoilArdennes_ORM"],
    "Rock_Base": core.cc0_rock_base,
    "Rock_Normal": core.cc0_rock_norm,
    "Rock_ORM": core.cc0_rock_orm,
    "Armco_Normal": core.pbr_steel_norm,
    "Armco_ORM": core.pbr_steel_orm,
    "RubberTyre_Normal": core.pbr_rubber_norm,
    "RubberTyre_ORM": core.pbr_rubber_orm,
}

# 1. M_SpaAsphalt — Belgian Ardennes porphyry SMA (3500 m half-lap period)
build_road_asphalt_material(
    MAT_FOLDER,
    AsphaltProfile(
        mat_name="M_SpaAsphalt",
        period_m=3500.0,
        coarse_u_scale=0.14,
        coarse_mod=490.0,
        coarse_sin_freq=0.05385587,
        fine_u_scale=0.42,
        fine_mod=1470.0,
        fine_cos_freq=0.10771175,
        micro_uv_scale=0.58,
        macro_uv_scale=0.177,
        astro_uv_scale=0.66,
        streak_uv_scale=(0.024, 0.78),
        disp_amp=(0.48, -0.36),
        asp_norm_divisor=0.042,
        tarmac_base_gain=0.98,
        white_line_tint_gain=0.86,
        white_line_chip_lo=0.56,
        white_line_chip_hi=0.86,
        white_line_chip_weight=0.52,
        white_line_chip_binder=(0.042, 0.043, 0.046),
        outer_dust_tint=(0.064, 0.058, 0.048),
        outer_dust_weight=0.44,
        transverse_pitch_m=41.0,
        transverse_strength=0.42,
        tar_seam_strength=0.82,
        patch_slab_strength=0.78,
        timing_loop_strength=0.65,
        repair_tint=(0.84, 0.86, 0.89),
        rubber_dark=0.52,
        dry_spec=0.38,
        groove_spec=0.45,
        white_line_spec=0.42,
        spec_max=0.52,
        dry_rough_inner=0.75,
        dry_rough_outer=0.82,
        dry_rough_clamp=(0.72, 0.85),
        groove_rough_base=0.60,
        groove_rough_clamp=(0.55, 0.66),
        road_rough_floor=0.55,
        mip_comp_gain=0.14,
        drain_rough=0.58,
        white_line_rough=0.62,
        white_line_rough_clamp=(0.56, 0.76),
        wobble_sin_freq=0.10771175,
        brake_sin_freq=0.0837758,
        drift_sin_freq=0.104719755,
    ),
    tex,
    core,
)
if os.environ.get("TOUR_ASPHALT_ONLY") == "1":
    sys.exit(0)

# 2. M_SpaKerb — Classic Spa FIA Red-Yellow painted concrete kerbs (with UV3 slope fix)
build_kerb_material(
    MAT_FOLDER,
    KerbProfile(
        mat_name="M_SpaKerb",
        raw_concrete_rgb=(0.245, 0.238, 0.222),
        chip_albedo_weight=0.68,
        groove_dark=0.46,
        trough_dark=0.085,
        lip_crease_dark=0.26,
        scuff_dark=0.68,
        scuff_strength=0.72,
        paint_spec=0.46,
        spec_max=0.50,
        paint_rough_base=0.54,
        paint_rough_crest_drop=0.08,
        paint_rough_orm_scale=0.38,
        paint_rough_min=0.44,
        scuff_rough=0.66,
        concrete_ao_lo=0.84,
        chip_thresh_lo=0.56,
        chip_thresh_hi=0.84,
    ),
    tex,
    core,
)

# 3. M_SpaRunoff — Belgian runoff tarmac + iconic Spa green & red-yellow diagonal edge stripes
build_runoff_material(
    MAT_FOLDER,
    RunoffProfile(
        mat_name="M_SpaRunoff",
        gravel_tint=(1.00, 1.00, 1.00),
        soil_gain=0.78,
        soil_blend=0.78,
        gravel_blend=0.76,
        rough_min=0.62,
        soil_rough=0.90,
        gravel_rough=0.91,
        soil_spec=0.16,
        gravel_spec=0.18,
        has_spa_painted_stripes=True,
        rim_grass_m=1.35,
        rim_gravel_m=1.85,
        rim_barrier_m=1.95,
        barrier_dark=0.24,
    ),
    tex,
    core,
)

# 4. M_SpaGravel — Non-corduroy domain-warped 3-scale Ardennes gravel
build_gravel_material(
    MAT_FOLDER,
    GravelProfile(
        mat_name="M_SpaGravel",
        gravel_tint=(1.00, 1.00, 1.00),
        albedo_gain=1.16,
        soil_gain=0.80,
        soil_blend=0.78,
    ),
    tex,
    core,
)

# 5. M_SpaTerrain — Ardennes forest turf + damp mud + Belgian shale/slate rock cuttings
SPA_TERRAIN_BASE_HLSL = """
struct ArdennesNoise {
    float H21(float2 p) { p = frac(p * float2(127.1, 311.7)); p += dot(p, p + 34.7); return frac(p.x * p.y); }
    float VN(float2 p) {
        float2 i = floor(p), f = frac(p); f = f * f * (3.0 - 2.0 * f);
        float a = H21(i), b = H21(i + float2(1., 0.)), c = H21(i + float2(0., 1.)), d = H21(i + float2(1., 1.));
        return lerp(lerp(a, b, f.x), lerp(c, d, f.x), f.y);
    }
    float FBM(float2 p) { return 0.54 * VN(p) + 0.29 * VN(p * 2.07 + 13.7) + 0.17 * VN(p * 4.11 + 5.9); }
};
ArdennesNoise n;
float2 m = Pos.xy * 0.01;
float soilBlend = W.x, gravelBlend = W.y, rockBlend = W.z, nearMask = W.w;
float3 gMix = lerp(Grass1, Grass2, 0.38);
float macroPatch = n.FBM(m * 0.022 + 3.4);
float medClump   = n.VN(m * 0.14 + 17.2);
float forestCanopy = n.FBM(m * 0.0062 + 29.1);
float gladeNoise   = n.VN(m * 0.0034 + 9.3);
gMix *= lerp(0.72, 1.26, macroPatch) * lerp(0.86, 1.14, medClump) * lerp(0.76, 1.10, GrassORM.r);
float stripe = smoothstep(-0.62, 0.62, sin(dot(m, float2(0.84, 0.54)) * 0.56));
gMix *= 1.0 + (stripe - 0.5) * 0.130 * nearMask * (1.0 - soilBlend * 0.85);
float ndotv = saturate(dot(normalize(VNorm), normalize(CamVec)));
gMix += pow(1.0 - ndotv, 3.8) * 0.032 * float3(0.105, 0.122, 0.040) * (1.0 - soilBlend * 0.85);
float elevFrac = saturate(Pos.z / 10220.0);
float spruceBand = smoothstep(0.22, 0.70, forestCanopy + (1.0 - nearMask) * 0.24);
float3 spruceDeep = gMix * float3(0.46, 0.56, 0.44);
float3 pineHumus  = float3(0.044, 0.036, 0.020) * lerp(0.76, 1.14, macroPatch);
float3 mossShade  = float3(0.032, 0.046, 0.022) * lerp(0.80, 1.14, medClump);
float3 fernMoss   = gMix * float3(0.84, 0.90, 0.68);
float3 hillside = lerp(fernMoss, lerp(lerp(spruceDeep, pineHumus, 0.44), mossShade, 0.26), spruceBand);
float bracken = smoothstep(0.58, 0.86, gladeNoise) * (0.32 + 0.68 * elevFrac) * (1.0 - nearMask);
hillside = lerp(hillside, hillside * float3(1.18, 1.00, 0.68), bracken * 0.36);
hillside *= lerp(float3(1.0, 1.0, 1.0), float3(0.80, 0.88, 0.82), (1.0 - smoothstep(0.0, 0.32, elevFrac)) * 0.34);
float3 turfCol = lerp(hillside, gMix, nearMask * 0.78);
float3 soilCol = SoilBase * lerp(0.76, 1.08, SoilORM.r) * 0.88;
float3 gravCol = SoilBase * float3(1.42, 1.48, 1.56) * lerp(0.82, 1.12, SoilORM.b);
float3 col = lerp(lerp(turfCol, soilCol, soilBlend), gravCol, gravelBlend * 0.82);
float3 rockCol = RockBase * lerp(0.78, 1.12, RockORM.r) * lerp(0.84, 1.14, macroPatch);
return max(lerp(col, rockCol, rockBlend * 0.82), 0.0);
"""

SPA_TERRAIN_ROUGH_HLSL = """
float2 m = Pos.xy * 0.01;
float stripe = smoothstep(-0.62, 0.62, sin(dot(m, float2(0.84, 0.54)) * 0.56));
float grassR = clamp(0.90 + (GrassORM.g - 0.90) * 0.65 + (stripe - 0.5) * -0.120 * W.w * (1.0 - W.x * 0.85), 0.84, 0.96);
float soilR  = clamp(0.79 + (SoilORM.g - 0.86) * 0.45, 0.74, 0.84);
float rockR  = clamp(0.84 + (RockORM.g - 0.82) * 0.45, 0.70, 0.96);
float r = lerp(lerp(grassR, soilR, W.x), 0.91, W.y * 0.75);
return lerp(r, rockR, W.z * 0.82);
"""

SPA_TERRAIN_SPEC_HLSL = "return lerp(lerp(lerp(0.115, 0.18, W.x), 0.14, W.y * 0.75), 0.20, W.z);"

build_terrain_material(
    MAT_FOLDER,
    TerrainProfile(
        mat_name="M_SpaTerrain",
        has_rock_slope=True,
        biome_base_hlsl=SPA_TERRAIN_BASE_HLSL,
        biome_rough_hlsl=SPA_TERRAIN_ROUGH_HLSL,
        biome_spec_hlsl=SPA_TERRAIN_SPEC_HLSL,
        steep_lo=0.14,
        steep_hi=0.38,
    ),
    tex,
    core,
)

# 6. Biplanar Nanite Barrier & Structure Materials
# Track 3.0 Wave 0: recalibrated M_SpaArmco metallic/roughness/albedo_cap to eliminate pale
# sky-mirror glare on Sector 2 inner-corner walls under Dusk+Cloudy lighting!
for spec, norm_tex, orm_tex in (
    (BiplanarMatSpec("M_SpaArmco", "Armco_Normal", "Armco_ORM", 1.45, 0.58, 0.42, 0.44, 1.02,
                     scuff_strength=0.86, joint_strength=0.42, rain_strength=0.40, splash_strength=0.46,
                     moss_strength=0.18, use_uv0_height=True, wet_profile="armco", albedo_cap=0.34),
     tex["Armco_Normal"], tex["Armco_ORM"]),
    (BiplanarMatSpec("M_SpaTyreWall", "RubberTyre_Normal", "RubberTyre_ORM", 1.10, 0.88, 0.0, 0.26, 1.22,
                     scuff_strength=0.65, joint_strength=0.0, rain_strength=0.20, splash_strength=0.36,
                     moss_strength=0.10, use_uv0_height=True, wet_profile="tyre", albedo_cap=0.60),
     tex["RubberTyre_Normal"], tex["RubberTyre_ORM"]),
    (BiplanarMatSpec("M_SpaStructure", "Conc_Normal", "Conc_ORM", 2.85, 0.84, 0.0, 0.34, 1.08,
                     scuff_strength=0.72, joint_strength=0.78, rain_strength=0.44, splash_strength=0.44,
                     moss_strength=0.28, use_uv0_height=False, wet_profile="concrete", albedo_cap=0.60),
     core.conc_shared_norm, core.conc_shared_orm),
    (BiplanarMatSpec("M_SpaCore", "Conc_Normal", "Conc_ORM", 2.60, 0.78, 0.04, 0.38, 0.96,
                     scuff_strength=0.35, joint_strength=0.65, rain_strength=0.42, splash_strength=0.40,
                     moss_strength=0.22, use_uv0_height=False, wet_profile="concrete", albedo_cap=0.60),
     core.conc_shared_norm, core.conc_shared_orm),
):
    build_biplanar_nanite_mat(MAT_FOLDER, spec, norm_tex, orm_tex, core)

# 7. Track 3.0 Wave 0/1: M_SpaWeathering unified onto TrackMaterialCore (fixes missing rain wetness
#    and wires the Track 3.0 2K authored weathering decal atlas + Belgian Red-Yellow chevrons!)
build_weathering_material(
    MAT_FOLDER,
    WeatheringProfile(
        mat_name="M_SpaWeathering",
        gravel_dust_lo=(0.135, 0.130, 0.122),
        gravel_dust_hi=(0.185, 0.178, 0.165),
        chevron_white=(0.66, 0.67, 0.64),
        chevron_v_angle=1.40,
        chevron_u_fade_lo=0.005,
        chevron_u_fade_hi=0.075,
        skid_rough=0.52,
        kerb_scuff_rough=0.60,
        skid_spec=0.44,
        kerb_scuff_spec=0.42,
        spa_red_yellow_alt=True,
    ),
    core.cc0_asphalt_coarse_orm,
    tex["Gravel_ORM"],
    core,
)

u.log("All Spa-Francorchamps Track 3.0 materials built cleanly via TrackMaterialCore.")
