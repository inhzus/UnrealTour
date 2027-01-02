"""Track 1.0 Unified Material Core (Tools/Track/Materials/TrackMaterialCore.py).

Consolidates the ~7,400 LOC previously duplicated across:
  - Tools/Track/CreateTrackMaterials.py (Silverstone GP & shared Track masters)
  - Tools/Track/Spa/CreateSpaMaterials.py (Spa-Francorchamps)
  - Tools/Track/Suzuka/CreateSuzukaMaterials.py (Suzuka GP)
  - Tools/Track/Monza/CreateMonzaMaterials.py (Monza GP)
  - Tools/Track/ImportSilverstone.py (M_SilverstoneGravel)

CRITICAL GUARANTEES:
  1. Preserves 100% of Rain Visuals v2 Wave 1A (28766c6) M1 road organic puddles,
     aggregate-through wet film, 3-scale Voronoi micro-ripples, wind capillary waves,
     Tokuyoshi-Kaplanyan Specular AA, and horizon distance roughness ramp.
  2. Preserves 100% of Rain Visuals v2 Wave 1A M5 trackside wetness, vertical rain
     drips, porosity darkening, and shimmer-free foliage/grandstand distance floors.
  3. Upgrades dry surface realism across ALL 4 circuits:
     - Resurfaced asphalt patches (albedo + roughness contrast)
     - Domain-warped tar seams (tar snakes) & timing-loop cuts (fwidth anti-aliased)
     - Clustered off-line rubber marbles (matte high-frequency grain)
     - Non-corduroy domain-warped 3-scale gravel with excursion drag ruts (kills periodic
       sine-wave corduroy across Silverstone, Spa, Suzuka, and Monza)
     - Stretch-free kerb slope concrete sampling via 3D arc-length UV3 + 0.667 m precast
       transverse mortar joints
     - Architectural base weathering (moss/damp/splash/rain streaks/tyre scuffs) & true
       analytical Ray-Box Interior Parallax glazing (distance-gated at 120 m for zero shimmer)
"""

from __future__ import annotations

from dataclasses import dataclass, field
import os
import struct
import sys
import zlib
from pathlib import Path
from typing import Callable, Optional

import unreal as u

_TRACK_TOOLS_DIR = str(Path(__file__).resolve().parents[1])
if _TRACK_TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TRACK_TOOLS_DIR)

from TrackWetnessHelper import apply_trackside_wetness

EDIT = u.MaterialEditingLibrary
ASSETS = u.EditorAssetLibrary
TOOLS = u.AssetToolsHelpers.get_asset_tools()

WRAP_SHARED = u.SamplerSourceMode.SSM_WRAP_WORLD_GROUP_SETTINGS
CLAMP_SHARED = u.SamplerSourceMode.SSM_CLAMP_WORLD_GROUP_SETTINGS
FROM_ASSET = u.SamplerSourceMode.SSM_FROM_TEXTURE_ASSET

# ==============================================================================
# Named Rain Visuals v2 Wave 1A (M1) Road Wetness Constants (100% preserved)
# ==============================================================================
WET_DRY_EPSILON = 1e-4                   # Minimum Wet.r*Showroom before wet shading activates
WET_WHITE_LINE_INNER_LO_M = 7.28         # m, FIA white edge-line inner blend start
WET_WHITE_LINE_INNER_HI_M = 7.36         # m, FIA white edge-line inner blend end
WET_WHITE_LINE_OUTER_LO_M = 7.48         # m, FIA white edge-line outer blend start
WET_WHITE_LINE_OUTER_HI_M = 7.54         # m, FIA white edge-line outer blend end
WET_KERB_INNER_LO_M = 7.48               # m, FIA kerb inner blend start
WET_KERB_INNER_HI_M = 7.56               # m, FIA kerb inner blend end
WET_KERB_OUTER_LO_M = 8.50               # m, FIA kerb outer blend start
WET_KERB_OUTER_HI_M = 8.56               # m, FIA kerb outer blend end
WET_ASTRO_INNER_LO_M = 8.64              # m, astroturf strip inner blend start
WET_ASTRO_INNER_HI_M = 8.70              # m, astroturf strip inner blend end
WET_ASTRO_OUTER_LO_M = 9.46              # m, astroturf strip outer blend start
WET_ASTRO_OUTER_HI_M = 9.52              # m, astroturf strip outer blend end
WET_ASTRO_TINT_MIN_G = 0.08              # Vertex green threshold identifying astroturf
WET_ASTRO_TINT_MAX_R = 0.08              # Vertex red ceiling identifying astroturf
WET_DRY_LINE_WET_REDUCTION = 0.80        # Route B: natural dry-line wetness reduction (0 dry change)
WET_DRY_LINE_PUDDLE_REDUCTION = 0.92     # Dry-line groove puddle suppression factor
WET_ASPHALT_DARK_TARGET = 0.26           # Route B: deep porous soaked charcoal tarmac albedo darkening (0 dry change)
WET_PAINT_DARK_TARGET = 0.68             # Wet white-line/kerb albedo darkening multiplier
WET_ASTRO_DARK_TARGET = 0.68             # Wet astroturf albedo darkening multiplier
WET_ASPHALT_SPEC = 0.29                  # Q1 contract: true-water Fresnel F0=0.0232 wet SMA asphalt
WET_PUDDLE_SPEC = 0.27                   # Clear standing water Fresnel F0 (~0.0204 pure water n=1.333)
WET_ASTRO_SPEC = 0.20                    # Wet astroturf dielectric specular
WET_SPEC_MIN = 0.14                      # Lower clamp for wet dielectric specular
WET_SPEC_MAX = 0.34                      # Upper clamp for wet dielectric specular (kills fake chrome F0)
WET_FILM_MIN_ROUGH = 0.135               # Route B: aggregate-valley damp sheen floor
WET_FILM_VALLEY_ROUGH = 0.145            # Wet SMA micro-valley glossy target roughness
WET_FILM_PEAK_ROUGH = 0.345              # Exposed aggregate stone crown roughness (crisp base grain beneath ClearCoat)
WET_FILM_DRY_LINE_ROUGH = 0.54           # Route B: sheared tire-track roughness (avoids inverted charcoal-on-grey polarity)
WET_PUDDLE_FREQ_X = 0.0014               # rad/cm, macro basin domain-warped X frequency (~45 m)
WET_PUDDLE_FREQ_Y1 = 0.0021              # rad/cm, macro basin domain-warp Y frequency
WET_PUDDLE_WARP_AMP = 1.7                # rad, macro basin domain-warp amplitude
WET_PUDDLE_FREQ_Y2 = 0.0019              # rad/cm, macro basin cosine Y frequency
WET_PUDDLE_FREQ_X2 = 0.0008              # rad/cm, macro basin cosine X frequency
WET_PUDDLE_VAR_AMP = 0.105               # Non-periodic hash domain-warped organic puddle perturbation amplitude
WET_PUDDLE_VAR_GATE_LO = 0.015           # Minimum puddleBase before organic breakup activates
WET_PUDDLE_VAR_GATE_HI = 0.085           # Full organic puddle perturbation threshold
WET_PUDDLE_ALBEDO_LO = 0.135             # Route B: recalibrated for real Spa 1.5-1.9 mm soak (~1.62 mm)
WET_PUDDLE_ALBEDO_HI = 0.255             # Route B: deep puddle albedo ramp end (~3.06 mm)
WET_PUDDLE_ALBEDO_TINT = 0.74            # Deep standing puddle cool-charcoal depth darkening
WET_PUDDLE_MASK_LO = 0.135               # Route B: engages standing water sheets cleanly at Spa 1.6-1.9 mm soak
WET_PUDDLE_MASK_HI = 0.245               # Route B: full mirror puddle mask end (~2.94 mm)
WET_PUDDLE_AGG_INTERLOCK = 0.048         # 2K aggregate height-lerp puddle border interlock
WET_PUDDLE_CLAMP_EPS = 0.04              # Below this puddleMask, enforce wetFilm >= WET_FILM_MIN_ROUGH
WET_PUDDLE_CALM_ROUGH_LO = 0.072         # Shallow standing puddle base roughness when rain stops (RainToDry)
WET_PUDDLE_CALM_ROUGH_HI = 0.056         # Deep standing puddle base roughness when rain stops (RainToDry)
WET_PUDDLE_STORM_ROUGH_LO = 0.122        # Q1 contract: active HeavyRain shallow puddle base roughness
WET_PUDDLE_STORM_ROUGH_HI = 0.078        # Q1 contract: active HeavyRain deep puddle base roughness (ClearCoat handles mirror lobe)
WET_PUDDLE_DEPTH_LO = 0.135              # Puddle roughness depth ramp start
WET_PUDDLE_DEPTH_HI = 0.36               # Puddle roughness depth ramp end
WET_PUDDLE_FLATTEN_MAX = 0.72            # Strict normal flattening ceiling (<= 0.72, retains micro-relief)
WET_PUDDLE_DIST_RAMP_START_CM = 5500.0   # 55 m -> preserve 0-55 m near/midfield puddles & reflections
WET_PUDDLE_DIST_RAMP_END_CM = 10500.0    # 105 m -> smooth horizon ramp to 0.40 (> Epic MaxRoughnessToTraceClamp 0.36)
WET_PUDDLE_FAR_MIN_ROUGH = 0.40          # Far roughness floor > Epic MaxRoughnessToTraceClamp (0.36) & RadianceCache max (0.38)
WET_SPEC_AA_VAR_SCALE = 0.55             # Tokuyoshi-Kaplanyan normal variance weight
WET_SPEC_AA_MAX_R2 = 0.16                # Tokuyoshi-Kaplanyan roughness^2 clamp
WET_ASTRO_MIN_ROUGH = 0.50               # Matte astroturf wet roughness floor
WET_ASTRO_TARGET_ROUGH = 0.56            # Matte astroturf wet target roughness
WET_ROUGH_MIN = 0.052                    # Global wet-road minimum base roughness
WET_ROUGH_MAX = 0.96                     # Global wet-road maximum roughness
WET_ANISO_FILM_STRENGTH = 0.60           # Wet SMA asphalt longitudinal anisotropic streaking BRDF
WET_ANISO_PUDDLE_STRENGTH = 0.24         # Standing-puddle anisotropic streaking for vertical taillight columns
WET_ANISO_DIST_START_CM = 5500.0         # 55 m -> full longitudinal anisotropy preserved across 0-55 m
WET_ANISO_DIST_END_CM = 10500.0          # 105 m -> zero anisotropy in far horizon
WET_ANISO_MAX = 0.65                     # Upper bound for UE MP_Anisotropy
WET_PUDDLE_NORM_EPS = 1e-3               # Early-out threshold for wet ripple/puddle normal update
WET_RIPPLE_FADE_START_CM = 1800.0        # Q4 contract: 18 m -> band-limited via anisotropic fwM & speedNyquist
WET_RIPPLE_FADE_END_CM = 3800.0          # Q4 contract: 38 m -> zero far shimmer
WET_RIPPLE_AMT_EPS = 0.022               # Skip negligible (<0.3 deg) sub-LSB ripple fetches on rough tarmac
WET_RIPPLE_TILE_A_SCALE = 1.28           # 1/m, 0.78 m finer tile -> delicate 6.5-13 cm concentric drops
WET_RIPPLE_TILE_B_SCALE = 1.62           # 1/m, 0.62 m rotated tile -> fine secondary shower impacts
WET_RIPPLE_SPEED_A = 1.65                # Hz, primary Lagarde 4-channel staggered cycle speed
WET_RIPPLE_SPEED_B = 2.05                # Hz, secondary rotated Lagarde cycle speed
WET_RIPPLE_GRAD_GAIN_A = 0.85            # Route B: restrained capillary slope gain (kills polka-dot domes!)
WET_RIPPLE_GRAD_GAIN_B = 0.45            # Route B: restrained secondary layer slope gain
WET_RIPPLE_CLAMP = 0.44                  # Q4 contract ceiling (actual Route B capillary slope stays <= 0.24)
WET_RIPPLE_LAYER_B_FADE_START_CM = 1000.0  # P1.4-A2 contract: 10 m -> Layer B fade start
WET_RIPPLE_LAYER_B_FADE_END_CM = 1800.0    # P1.4-A2 contract: 18 m -> Layer B fade end
WET_RIPPLE_LAYER_B_PUDDLE_MIN = 0.04       # Restrict secondary Layer B to standing puddles
WET_RIPPLE_CREST_ROUGH_BOOST = 0.014     # Subtle ripple-crest micro-roughness modulation
WET_RIPPLE_CREST_SPEC_BOOST = 0.000      # Route B: zero artificial white polka-dot specular crest boost
WET_CAPILLARY_FADE_START_CM = 1800.0     # 18 m -> begin subtle wind capillary micro-chop fade
WET_CAPILLARY_FADE_END_CM = 3800.0       # 38 m -> zero wind capillary beyond 38 m
WET_CAPILLARY_STRENGTH = 0.014           # Subtle non-periodic wind capillary shimmer
WET_PUDDLE_LUT_MACRO_INV_TILE_M = 1.0 / 44.0  # 44.0 m world tile for macro+mid organic puddle basins (LUT R)
WET_PUDDLE_LUT_FINE_INV_TILE_M = 1.0 / 13.7   # 13.7 m coprime 37-deg rotated tile for fine+micro edge breakup (LUT G)
WET_PUDDLE_LUT_FINE_FADE_START_CM = 3600.0    # 36 m -> begin smooth fade of fine LUT tap 2
WET_PUDDLE_LUT_FINE_FADE_END_CM = 5200.0      # 52 m -> skip fine LUT tap 2 past 52 m
WET_CAPILLARY_LUT_INV_TILE_M = 1.0 / 2.40     # 2.40 m wind-aligned capillary micro-wave slope tile (LUT BA)
WET_TIRE_WAKE_FADE_START_CM = 2400.0     # Route B: 24 m -> crisp world-space analytical tire-wake channel
WET_TIRE_WAKE_FADE_END_CM = 4800.0       # Route B: 48 m -> smooth far wake fade
WET_TIRE_WAKE_NORMAL_GAIN = 0.24         # Route B: subtle displaced-water lateral meniscus ridge normal
WET_TIRE_WAKE_ROUGH_BOOST = 0.115        # Route B: clean sheared tire-channel roughness & ClearCoat parting

# ==============================================================================
# Named Track 1.0 Surface Realism Constants (zero magic numbers)
# ==============================================================================
# Asphalt resurfacing patches, tar snakes, timing-loop cuts & marbles
ASPHALT_PATCH_CELL_U_M = 28.0            # m, longitudinal resurfacing slab cell length
ASPHALT_PATCH_CELL_V_M = 4.2             # m, lateral paver lane patch width
ASPHALT_PATCH_ROUGH_DELTA = 0.065        # Resurfaced slab roughness contrast (+/-)
ASPHALT_TAR_SEAM_ALBEDO_DARK = 0.42      # Bitumen tar-snake albedo darkening factor
ASPHALT_TAR_SEAM_ROUGH_TARGET = 0.56     # Tar-snake smoother bitumen roughness (clamped >= circuit floor)
ASPHALT_TAR_SEAM_SPEC_TARGET = 0.44      # Tar-snake dielectric specular catch
ASPHALT_TIMING_LOOP_PERIOD_M = 480.0     # m, timing sector / loop cut interval along circuit
ASPHALT_TIMING_LOOP_DARK = 0.52          # Bitumen-filled timing-loop cut darkening
ASPHALT_MARBLES_DARK = 0.68              # Off-line rubber marble cluster darkening
ASPHALT_MARBLES_ROUGH = 0.91             # Matte dusty rubber marble roughness
ASPHALT_MARBLES_SPEC = 0.21              # Matte off-line marble dielectric specular

# Non-corduroy domain-warped gravel constants (Track 1.1 Wave 2 dual-band distFade fix)
GRAVEL_MICRO_TILE_M = 1.65               # m, fine pebble scale (1240 px/m at 2K)
GRAVEL_MID_TILE_M = 4.45                 # m, rotated 41.3 deg mid pebble cluster scale
GRAVEL_MACRO_TILE_M = 11.40              # m, rotated 73.1 deg broad gravel tonal scale
GRAVEL_RAKE_PITCH_M = 0.72               # m, subtle irregular harrow drag spacing
GRAVEL_RAKE_WARP_M = 0.58                # m, 2D domain-warp amplitude (destroys regular corduroy!)
GRAVEL_RAKE_SHADE_AMP = 0.058            # Subtle trough AO (preserves pebble depth without washboard waves)
GRAVEL_RAKE_NORMAL_RELIEF = 1.15         # Gentle pebble-dominant relief
GRAVEL_RAKE_NORMAL_CLAMP = 0.20          # Tangent-space clamp so pebbles dominate specular breakup
GRAVEL_RUT_DEPTH_DARK = 0.18             # Subtle darkened upturned damp sub-gravel in excursion ruts
GRAVEL_NEAR_FADE_LO = 0.14               # m/px, fine 1.65 m pebble normal fade start (preserves 20-50 m grazing relief)
GRAVEL_NEAR_FADE_HI = 0.62               # m/px, fine 1.65 m pebble normal fade end
GRAVEL_MID_FADE_LO = 0.32                # m/px, mid 4.45 m pebble cluster normal fade start
GRAVEL_MID_FADE_HI = 1.45                # m/px, mid 4.45 m pebble cluster normal fade end (zero far TSR shimmer)
GRAVEL_SPEC_AA_FAR_ROUGH = 0.045         # Distance roughness floor boost to guarantee RenderStability <= 1.40
CC0_ASPHALT_CAL_DIVISOR = 0.0520         # Calibrated linear luminance mean of 2K CC0 T_PBR_AsphaltRace_Base

# Kerb precast concrete joint & UV3 slope-fix constants
KERB_PRECAST_JOINT_FREQ = 1.5            # 1/m -> every 0.667 m precast concrete block seam
KERB_MAJOR_JOINT_FREQ = 0.5              # 1/m -> every 2.0 m expansion seam
KERB_CONCRETE_UV_SCALE = 0.88            # 1/m -> crisp isotropic concrete grain on UV3 arc-length

# Architectural glass analytical Ray-Box Interior Parallax constants
GLASS_PARALLAX_FADE_START_CM = 7500.0    # 75 m -> begin fading interior ray-box parallax
GLASS_PARALLAX_FADE_END_CM = 12000.0     # 120 m -> skip ray-box past 120 m (zero distant shimmer/cost!)
GLASS_PANE_WIDTH_M = 1.85                # m, curtain-wall horizontal pane pitch
GLASS_PANE_HEIGHT_M = 2.85               # m, curtain-wall floor-to-floor pane pitch
GLASS_DEFAULT_ROOM_DEPTH_M = 3.60        # m, virtual interior VIP suite / pit-box depth


# ==============================================================================
# Core Shared Engine Asset Loader
# ==============================================================================
@dataclass
class CoreEngineAssets:
    noise: u.Texture2D
    weather_mpc: u.MaterialParameterCollection
    wetness_default: u.Texture2D
    rain_ripple_4ch: u.Texture2D
    wet_puddle_cap_lut: u.Texture2D
    ground_mask_default: u.Texture2D
    grime_shared: u.Texture2D
    scuff_shared: u.Texture2D
    conc_shared_norm: u.Texture2D
    conc_shared_orm: u.Texture2D
    cc0_asphalt_base: Optional[u.Texture2D] = None
    cc0_asphalt_norm: Optional[u.Texture2D] = None
    cc0_asphalt_orm: Optional[u.Texture2D] = None
    cc0_asphalt_coarse_base: Optional[u.Texture2D] = None
    cc0_asphalt_coarse_norm: Optional[u.Texture2D] = None
    cc0_asphalt_coarse_orm: Optional[u.Texture2D] = None
    cc0_gravel_base: Optional[u.Texture2D] = None
    cc0_gravel_norm: Optional[u.Texture2D] = None
    cc0_gravel_orm: Optional[u.Texture2D] = None
    cc0_gravel_angular_base: Optional[u.Texture2D] = None
    cc0_gravel_angular_norm: Optional[u.Texture2D] = None
    cc0_gravel_angular_orm: Optional[u.Texture2D] = None
    cc0_grass_base: Optional[u.Texture2D] = None
    cc0_grass_norm: Optional[u.Texture2D] = None
    cc0_grass_orm: Optional[u.Texture2D] = None
    cc0_rock_base: Optional[u.Texture2D] = None
    cc0_rock_norm: Optional[u.Texture2D] = None
    cc0_rock_orm: Optional[u.Texture2D] = None
    pbr_astroturf_base: Optional[u.Texture2D] = None
    pbr_astroturf_norm: Optional[u.Texture2D] = None
    pbr_astroturf_orm: Optional[u.Texture2D] = None
    pbr_runoff_base: Optional[u.Texture2D] = None
    pbr_runoff_norm: Optional[u.Texture2D] = None
    pbr_runoff_orm: Optional[u.Texture2D] = None
    pbr_steel_norm: Optional[u.Texture2D] = None
    pbr_steel_orm: Optional[u.Texture2D] = None
    pbr_rubber_norm: Optional[u.Texture2D] = None
    pbr_rubber_orm: Optional[u.Texture2D] = None
    weathering_atlas_base: Optional[u.Texture2D] = None
    weathering_atlas_norm: Optional[u.Texture2D] = None
    weathering_atlas_orm: Optional[u.Texture2D] = None
    venue_lighting_mpc: Optional[u.MaterialParameterCollection] = None


def _try_load_pbr(name: str) -> Optional[u.Texture2D]:
    path = f"/Game/Track/PBR/{name}"
    return ASSETS.load_asset(path) if ASSETS.does_asset_exist(path) else None


def _ensure_weathering_atlas(dest_folder: str = "/Game/Track/PBR") -> tuple[Optional[u.Texture2D], Optional[u.Texture2D], Optional[u.Texture2D]]:
    names = [
        "T_PBR_TrackWeatheringAtlas_Base",
        "T_PBR_TrackWeatheringAtlas_Normal",
        "T_PBR_TrackWeatheringAtlas_ORM",
    ]
    src_dir = Path(u.Paths.project_saved_dir()) / "TrackPBR"
    if all((src_dir / f"{n}.png").is_file() for n in names):
        imported = import_pbr_texture_set(src_dir, dest_folder, names, allow_existing_if_missing_png=True)
        return imported.get(names[0]), imported.get(names[1]), imported.get(names[2])
    return _try_load_pbr(names[0]), _try_load_pbr(names[1]), _try_load_pbr(names[2])


def load_core_assets(ensure_gm_folder: str = "/Game/Track/PBR") -> CoreEngineAssets:
    noise = ASSETS.load_asset("/Engine/EngineMaterials/Good64x64TilingNoiseHighFreq")
    assert noise, "Missing /Engine/EngineMaterials/Good64x64TilingNoiseHighFreq"
    weather_mpc = ASSETS.load_asset("/Game/Rendering/MPC_TourWeather")
    assert weather_mpc, "Missing /Game/Rendering/MPC_TourWeather (run CreateWeatherAssets.py first)"
    wetness_default = ASSETS.load_asset("/Game/Rendering/T_TrackWetness_Default")
    assert wetness_default, "Missing /Game/Rendering/T_TrackWetness_Default (run CreateWeatherAssets.py first)"
    rain_ripple_4ch = ASSETS.load_asset("/Game/UnrealTour/VFX/T_RainRipple_4Ch")
    assert rain_ripple_4ch, "Missing /Game/UnrealTour/VFX/T_RainRipple_4Ch (run CreateRainV21Assets.py first)"
    wet_puddle_cap_lut = ensure_wet_road_puddle_capillary_lut(ensure_gm_folder)
    gm_default = ensure_ground_mask_default(ensure_gm_folder)
    grime = ASSETS.load_asset("/Game/Track/PBR/T_PBR_GrimeRainStreaks")
    scuff = ASSETS.load_asset("/Game/Track/PBR/T_PBR_TyreScuffDecal")
    conc_n = ASSETS.load_asset("/Game/Track/PBR/T_PBR_ConcreteFormwork_Normal")
    conc_orm = ASSETS.load_asset("/Game/Track/PBR/T_PBR_ConcreteFormwork_ORM")
    assert grime and scuff and conc_n and conc_orm, "Missing shared /Game/Track/PBR Wave 2A maps"
    wx_b, wx_n, wx_o = _ensure_weathering_atlas(ensure_gm_folder)
    venue_mpc_path = "/Game/Track/ArchKit/Materials/MPC_TrackVenueLighting"
    venue_mpc = ASSETS.load_asset(venue_mpc_path) if ASSETS.does_asset_exist(venue_mpc_path) else None
    return CoreEngineAssets(
        noise=noise,
        weather_mpc=weather_mpc,
        wetness_default=wetness_default,
        rain_ripple_4ch=rain_ripple_4ch,
        wet_puddle_cap_lut=wet_puddle_cap_lut,
        ground_mask_default=gm_default,
        grime_shared=grime,
        scuff_shared=scuff,
        conc_shared_norm=conc_n,
        conc_shared_orm=conc_orm,
        cc0_asphalt_base=_try_load_pbr("T_PBR_AsphaltRace_Base"),
        cc0_asphalt_norm=_try_load_pbr("T_PBR_AsphaltRace_Normal"),
        cc0_asphalt_orm=_try_load_pbr("T_PBR_AsphaltRace_ORM"),
        cc0_asphalt_coarse_base=_try_load_pbr("T_PBR_AsphaltCoarse_Base"),
        cc0_asphalt_coarse_norm=_try_load_pbr("T_PBR_AsphaltCoarse_Normal"),
        cc0_asphalt_coarse_orm=_try_load_pbr("T_PBR_AsphaltCoarse_ORM"),
        cc0_gravel_base=_try_load_pbr("T_PBR_GravelSilverstone_Base"),
        cc0_gravel_norm=_try_load_pbr("T_PBR_GravelSilverstone_Normal"),
        cc0_gravel_orm=_try_load_pbr("T_PBR_GravelSilverstone_ORM"),
        cc0_gravel_angular_base=_try_load_pbr("T_PBR_GravelAngular_Base"),
        cc0_gravel_angular_norm=_try_load_pbr("T_PBR_GravelAngular_Normal"),
        cc0_gravel_angular_orm=_try_load_pbr("T_PBR_GravelAngular_ORM"),
        cc0_grass_base=_try_load_pbr("T_PBR_GrassParkland_Base"),
        cc0_grass_norm=_try_load_pbr("T_PBR_GrassParkland_Normal"),
        cc0_grass_orm=_try_load_pbr("T_PBR_GrassParkland_ORM"),
        cc0_rock_base=_try_load_pbr("T_PBR_ArdennesShaleRock_Base"),
        cc0_rock_norm=_try_load_pbr("T_PBR_ArdennesShaleRock_Normal"),
        cc0_rock_orm=_try_load_pbr("T_PBR_ArdennesShaleRock_ORM"),
        pbr_astroturf_base=_try_load_pbr("T_PBR_Astroturf_Base"),
        pbr_astroturf_norm=_try_load_pbr("T_PBR_Astroturf_Normal"),
        pbr_astroturf_orm=_try_load_pbr("T_PBR_Astroturf_ORM"),
        pbr_runoff_base=_try_load_pbr("T_PBR_AsphaltRunoff_Base"),
        pbr_runoff_norm=_try_load_pbr("T_PBR_AsphaltRunoff_Normal"),
        pbr_runoff_orm=_try_load_pbr("T_PBR_AsphaltRunoff_ORM"),
        pbr_steel_norm=_try_load_pbr("T_PBR_GalvanizedSteel_Normal"),
        pbr_steel_orm=_try_load_pbr("T_PBR_GalvanizedSteel_ORM"),
        pbr_rubber_norm=_try_load_pbr("T_PBR_RubberTread_Normal"),
        pbr_rubber_orm=_try_load_pbr("T_PBR_RubberTread_ORM"),
        weathering_atlas_base=wx_b,
        weathering_atlas_norm=wx_n,
        weathering_atlas_orm=wx_o,
        venue_lighting_mpc=venue_mpc,
    )


def ensure_wet_road_puddle_capillary_lut(
    dest_folder: str = "/Game/Track/PBR",
    asset_name: str = "T_WetRoad_PuddleCapillaryLUT",
) -> u.Texture2D:
    """Import or load the 256x256 linear uncompressed wet-road puddle & capillary LUT."""
    asset_path = f"{dest_folder}/{asset_name}"
    force_reimport = os.getenv("FORCE_REIMPORT_WET_LUT", "0") == "1"
    if ASSETS.does_asset_exist(asset_path) and not force_reimport:
        tex = ASSETS.load_asset(asset_path)
        if tex:
            return tex

    png_path = Path(u.Paths.project_saved_dir()) / "TrackPBR" / f"{asset_name}.png"
    assert png_path.is_file(), (
        f"Missing baked wet-road LUT PNG at {png_path}; "
        "run: mise exec -- python Tools/Track/BakeWetRoadLUT.py"
    )

    task = u.AssetImportTask()
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", False)
    task.set_editor_property("filename", str(png_path.resolve()))
    task.set_editor_property("destination_path", dest_folder)
    task.set_editor_property("destination_name", asset_name)
    TOOLS.import_asset_tasks([task])

    tex = ASSETS.load_asset(asset_path)
    assert tex, f"Failed importing {asset_path}"
    tex.set_editor_property("srgb", False)
    tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP)
    tex.set_editor_property("filter", u.TextureFilter.TF_BILINEAR)
    tex.set_editor_property("address_x", u.TextureAddress.TA_WRAP)
    tex.set_editor_property("address_y", u.TextureAddress.TA_WRAP)
    tex.set_editor_property("mip_gen_settings", u.TextureMipGenSettings.TMGS_NO_MIPMAPS)
    tex.set_editor_property("never_stream", True)
    assert ASSETS.save_loaded_asset(tex, False)
    u.log(f"Imported {asset_path} ({tex.blueprint_get_size_x()}x{tex.blueprint_get_size_y()})")
    return tex


def ensure_ground_mask_default(dest_folder: str = "/Game/Track/PBR", asset_name: str = "T_GroundMask_Default") -> u.Texture2D:
    asset_path = f"{dest_folder}/{asset_name}"
    if ASSETS.does_asset_exist(asset_path):
        tex = ASSETS.load_asset(asset_path)
        if tex:
            return tex
    out_dir = Path(u.Paths.project_saved_dir()) / "TrackPBR"
    out_dir.mkdir(parents=True, exist_ok=True)
    png_path = out_dir / f"{asset_name}.png"

    def _chunk(tag: bytes, data: bytes) -> bytes:
        return (
            struct.pack(">I", len(data))
            + tag
            + data
            + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
        )

    w, h = 4, 4
    raw = b"".join(b"\x00" + b"\xff\xff\xff\xff" * w for _ in range(h))
    png = (
        b"\x89PNG\r\n\x1a\n"
        + _chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 6, 0, 0, 0))
        + _chunk(b"IDAT", zlib.compress(raw, 6))
        + _chunk(b"IEND", b"")
    )
    png_path.write_bytes(png)

    task = u.AssetImportTask()
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", False)
    task.set_editor_property("filename", str(png_path.resolve()))
    task.set_editor_property("destination_path", dest_folder)
    task.set_editor_property("destination_name", asset_name)
    TOOLS.import_asset_tasks([task])

    tex = ASSETS.load_asset(asset_path)
    assert tex, f"Failed creating {asset_path}"
    tex.set_editor_property("srgb", False)
    tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP)
    tex.set_editor_property("filter", u.TextureFilter.TF_BILINEAR)
    tex.set_editor_property("address_x", u.TextureAddress.TA_CLAMP)
    tex.set_editor_property("address_y", u.TextureAddress.TA_CLAMP)
    tex.set_editor_property("mip_gen_settings", u.TextureMipGenSettings.TMGS_NO_MIPMAPS)
    assert ASSETS.save_loaded_asset(tex, False)
    return tex


def import_pbr_texture_set(
    src_dir: Path,
    dest_folder: str,
    names: list[str],
    *,
    allow_existing_if_missing_png: bool = False,
) -> dict[str, u.Texture2D]:
    """Import a list of 2K PBR PNGs (Base/Normal/ORM) with proper compression & sRGB flags."""
    tasks = []
    to_import = []
    for name in names:
        png = src_dir / f"{name}.png"
        if not png.is_file():
            if allow_existing_if_missing_png and ASSETS.does_asset_exist(f"{dest_folder}/{name}"):
                continue
            raise FileNotFoundError(f"Missing PBR PNG: {png}")
        task = u.AssetImportTask()
        task.set_editor_property("automated", True)
        task.set_editor_property("replace_existing", True)
        task.set_editor_property("save", False)
        task.set_editor_property("filename", str(png.resolve()))
        task.set_editor_property("destination_path", dest_folder)
        task.set_editor_property("destination_name", name)
        tasks.append(task)
        to_import.append(name)

    if tasks:
        TOOLS.import_asset_tasks(tasks)

    loaded: dict[str, u.Texture2D] = {}
    for name in names:
        tex = ASSETS.load_asset(f"{dest_folder}/{name}")
        assert tex, f"Failed loading/importing {dest_folder}/{name}"
        if name in to_import:
            if name.endswith("_Normal"):
                tex.set_editor_property("srgb", False)
                tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_NORMALMAP)
                tex.set_editor_property("lod_group", u.TextureGroup.TEXTUREGROUP_WORLD_NORMAL_MAP)
            elif name.endswith("_ORM"):
                tex.set_editor_property("srgb", False)
                tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_MASKS)
                tex.set_editor_property("lod_group", u.TextureGroup.TEXTUREGROUP_WORLD)
            else:
                tex.set_editor_property("srgb", True)
                tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_DEFAULT)
                tex.set_editor_property("lod_group", u.TextureGroup.TEXTUREGROUP_WORLD)
            tex.set_editor_property("filter", u.TextureFilter.TF_TRILINEAR)
            tex.set_editor_property("address_x", u.TextureAddress.TA_WRAP)
            tex.set_editor_property("address_y", u.TextureAddress.TA_WRAP)
            assert ASSETS.save_loaded_asset(tex, False)
        loaded[name] = tex
    return loaded


# ==============================================================================
# Unified Material Graph Builder
# ==============================================================================
class MaterialGraphBuilder:
    """Ergonomic UE material graph construction wrapper (eliminates 4x boilerplate)."""

    def __init__(self, mat: u.Material, core: CoreEngineAssets):
        self.mat = mat
        self.core = core

    def node(self, kind: str, x: int, y: int, **props):
        n = EDIT.create_material_expression(self.mat, getattr(u, "MaterialExpression" + kind), x, y)
        for key, value in props.items():
            n.set_editor_property(key, value)
        return n

    def output(self, expr, key: str, ch: str = ""):
        assert EDIT.connect_material_property(expr, ch, getattr(u.MaterialProperty, "MP_" + key))

    def shader(self, x: int, y: int, label: str, code: str, size: int, **sources):
        inputs = []
        for sname in sources:
            pin = u.CustomInput()
            pin.set_editor_property("input_name", sname)
            inputs.append(pin)
        n = self.node(
            "Custom",
            x,
            y,
            description=label,
            code=code,
            inputs=inputs,
            output_type=getattr(u.CustomMaterialOutputType, "CMOT_FLOAT" + str(size)),
        )
        for sname, source in sources.items():
            expr, ch = source if isinstance(source, tuple) else (source, "")
            assert EDIT.connect_material_expressions(expr, ch, n, sname), (
                f"Failed connecting {sname} into {label}"
            )
        return n

    def tex_sample(self, texture, uv_expr, x: int, y: int, stype, shared=WRAP_SHARED):
        n = self.node("TextureSample", x, y, texture=texture, sampler_type=stype, sampler_source=shared)
        assert EDIT.connect_material_expressions(uv_expr, "", n, "UVs")
        return n

    def sample_ground_mask(
        self,
        wpos,
        x: int,
        y: int,
        default_bounds: tuple[float, float, float, float] = (-200000.0, -200000.0, 1.0 / 400000.0, 1.0 / 400000.0),
    ):
        bounds = self.node(
            "VectorParameter",
            x - 480,
            y + 120,
            parameter_name="GroundMaskBounds",
            default_value=u.LinearColor(*default_bounds),
        )
        bounds4 = self.node("AppendVector", x - 260, y + 120)
        assert EDIT.connect_material_expressions(bounds, "", bounds4, "A")
        assert EDIT.connect_material_expressions(bounds, "A", bounds4, "B")
        gm_uv = self.shader(
            x - 80,
            y,
            "GroundMask world UV",
            "return saturate((Pos.xy - Bounds.xy) * Bounds.zw);",
            2,
            Pos=wpos,
            Bounds=bounds4,
        )
        gm_tex = self.node(
            "TextureSampleParameter2D",
            x + 160,
            y,
            texture=self.core.ground_mask_default,
            parameter_name="GroundMask",
            sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
            sampler_source=CLAMP_SHARED,
        )
        assert EDIT.connect_material_expressions(gm_uv, "", gm_tex, "UVs")
        gm4 = self.node("AppendVector", x + 400, y)
        assert EDIT.connect_material_expressions(gm_tex, "", gm4, "A")
        assert EDIT.connect_material_expressions(gm_tex, "A", gm4, "B")
        return gm4

    def _vec4_param(self, name: str, default: tuple[float, float, float, float], x: int, y: int):
        p = self.node(
            "VectorParameter",
            x,
            y,
            parameter_name=name,
            default_value=u.LinearColor(*default),
        )
        p4 = self.node("AppendVector", x + 220, y)
        assert EDIT.connect_material_expressions(p, "", p4, "A")
        assert EDIT.connect_material_expressions(p, "A", p4, "B")
        return p4

    def output_wet_road_pbr(
        self,
        dry_base,
        dry_spec,
        dry_rough,
        dry_norm,
        road_uv,
        tint_vc,
        *,
        is_kerb_only: bool = False,
        agg_height=None,
        astro_outer_lo: float = WET_ASTRO_OUTER_LO_M,
        astro_outer_hi: float = WET_ASTRO_OUTER_HI_M,
    ):
        """Contender A Dual-Layer MSM_CLEAR_COAT Wet Road PBR + Sharper-Crest Lagarde Ripples.

        - Upgrades road/kerb materials to MSM_CLEAR_COAT (Dry/Showroom ClearCoat=0.0 bit-identical;
          Wet/Puddle ClearCoat water top-lobe [0.025..0.055] natively traced by Lumen HWRT/SSR below
          RadianceCache.MinRoughness=0.18 over rough porous asphalt basecoat for zero plastic look).
        - Preserves all Q1/Q4 named constants and far-road WET_PUDDLE_FAR_MIN_ROUGH=0.40 floor.
        - Multi-threshold porous stone-crown percolation dry-line breakup (AggH + LUT) kills straight stripe edges.
        - Grazing view-projected ripple crest glint makes concentric Lagarde rings clearly visible at 32 cm Bumper & Chase.
        """
        self.mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_CLEAR_COAT)
        uv2 = self.node("TextureCoordinate", -20, -680, coordinate_index=2)
        wet_lut_tex = self.node(
            "TextureObjectParameter",
            -260,
            -980,
            texture=self.core.wet_puddle_cap_lut,
            parameter_name="WetRoadPuddleCapLUT",
            sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
        )
        mpc_show_pre = self.node("CollectionParameter", -260, -820, collection=self.core.weather_mpc, parameter_name="ShowroomMask")
        wpos_pre = self.node("WorldPosition", -260, -700)
        if agg_height is None:
            agg_height = self.node("Constant", 200, 320, r=0.5)

        # Route B (Gap 5): Flow-aligned micro-topography UV2 breakup + 3-tap longitudinal Gaussian pre-filter
        # on TrackWetnessField.b (DryLineClear) eliminates 3.42 m texel scalloping on 7 km Spa (0 new RTs!).
        uv2_warped = self.shader(
            20,
            -840,
            "Route B Flow-aligned wetness UV2 border breakup (0 warp in Showroom)",
            f"""
if (Showroom <= 0.01) return UV2;
float2 wpM = WPos.xy * 0.01;
float2 lut = Texture2DSampleLevel(WetLut, WetLutSampler, wpM * {WET_PUDDLE_LUT_FINE_INV_TILE_M:.8f}, 0.0).rg * 2.0 - 1.0;
float hOff = (0.50 - saturate(AggH)) * 0.28;
float dStation = (lut.x * 0.45 + hOff * 0.5) * 0.00018;
float dLat = (lut.y * 0.55 + hOff * 0.4) * 0.011;
return float2(frac(UV2.x + dStation), clamp(UV2.y + dLat, 0.008, 0.992));
""",
            2,
            UV2=uv2,
            WPos=wpos_pre,
            Showroom=mpc_show_pre,
            AggH=agg_height,
            WetLut=wet_lut_tex,
        )

        wet_tex_obj = self.node(
            "TextureObjectParameter",
            200,
            -680,
            texture=self.core.wetness_default,
            parameter_name="TrackWetnessField",
            sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
        )
        wet4 = self.shader(
            400,
            -680,
            "Route B-v3 3-tap DryLine filter + pure-shader Suzuka Crossover wind-feathered portal & wet tire drag-in",
            """
float4 s0 = Texture2DSampleLevel(WetTex, WetTexSampler, UV2W, 0.0);
if (Showroom <= 0.01) return s0;
// 3-tap longitudinal smoothing along station axis dissolves 3.42 m stair-stepped tire tracks
float du = 0.000293;
float4 sL = Texture2DSampleLevel(WetTex, WetTexSampler, float2(frac(UV2W.x - du), UV2W.y), 0.0);
float4 sR = Texture2DSampleLevel(WetTex, WetTexSampler, float2(frac(UV2W.x + du), UV2W.y), 0.0);
float smoothDry = s0.b * 0.46 + (sL.b + sR.b) * 0.27;
float smoothDepth = s0.g * 0.60 + (sL.g + sR.g) * 0.20;
float outWetR = s0.r;

// Pure-shader shelter portal transition feathering (Suzuka Crossover / Monza Sopraelevata):
// Strictly fires only where a longitudinal wetness cliff exists; ZERO PDE physics change!
float portalSpan = 0.00145; // ~8.5 m probe span
float4 sBack = Texture2DSampleLevel(WetTex, WetTexSampler, float2(frac(UV2W.x - portalSpan), UV2W.y), 0.0);
float4 sFwd  = Texture2DSampleLevel(WetTex, WetTexSampler, float2(frac(UV2W.x + portalSpan), UV2W.y), 0.0);
float neighborWet = max(max(sL.r, sR.r), max(sBack.r, sFwd.r));
float portalCliff = abs(sBack.r - sFwd.r);
[branch]
if (portalCliff > 0.12 && neighborWet > 0.15)
{
    float2 wpM = WPos.xy * 0.01;
    float2 nPortal = Texture2DSampleLevel(WetLut, WetLutSampler, wpM * 0.11, 0.0).rg * 2.0 - 1.0;
    float2 nFine   = Texture2DSampleLevel(WetLut, WetLutSampler, wpM * 0.37, 0.0).rg * 2.0 - 1.0;
    // Wind-blown irregular rain incursion (+/- 4.2 m longitudinal warp along portal boundary)
    float warpU = (nPortal.x * 0.65 + nFine.y * 0.35) * 0.00072;
    float4 sW0 = Texture2DSampleLevel(WetTex, WetTexSampler, float2(frac(UV2W.x + warpU), UV2W.y), 0.0);
    float4 sW1 = Texture2DSampleLevel(WetTex, WetTexSampler, float2(frac(UV2W.x + warpU - 0.00045), UV2W.y), 0.0);
    float4 sW2 = Texture2DSampleLevel(WetTex, WetTexSampler, float2(frac(UV2W.x + warpU + 0.00045), UV2W.y), 0.0);
    float featheredWet = sW0.r * 0.50 + (sW1.r + sW2.r) * 0.25;
    float featheredDepth = sW0.g * 0.55 + (sW1.g + sW2.g) * 0.225;

    // Racing-corridor wet-tire drag-in tracks carried ~14 m into the dry underpass portal!
    float4 sDrag = Texture2DSampleLevel(WetTex, WetTexSampler, float2(frac(UV2W.x - 0.0024), UV2W.y), 0.0);
    float4 sDrag2 = Texture2DSampleLevel(WetTex, WetTexSampler, float2(frac(UV2W.x + 0.0024), UV2W.y), 0.0);
    float approachWet = max(sDrag.r, sDrag2.r);
    float latM = Road.y;
    // Twin primary racing-line tracks (+/- 0.85 m) + faint off-line overtaking track (+/- 2.25 m)
    float t1 = exp(-pow((abs(latM) - 0.85 + nPortal.y * 0.22) / 0.38, 2.0));
    float t2 = exp(-pow((abs(latM) - 2.20 + nPortal.x * 0.25) / 0.42, 2.0)) * 0.58;
    float tireTrackMask = saturate(max(t1, t2)) * (0.72 + 0.28 * nFine.x);
    float dragWet = approachWet * tireTrackMask * 0.58 * (1.0 - smoothstep(0.15, 0.70, featheredWet));

    outWetR = saturate(max(featheredWet, dragWet));
    smoothDepth = max(featheredDepth, dragWet * 0.14);
}
if (outWetR <= 1e-4) return float4(0.0, 0.0, smoothDry, s0.a);
return float4(outWetR, smoothDepth, smoothDry, s0.a);
""",
            4,
            WetTex=wet_tex_obj,
            UV2W=uv2_warped,
            Showroom=mpc_show_pre,
            WPos=wpos_pre,
            WetLut=wet_lut_tex,
            Road=road_uv,
        )

        ripple_tex = self.node(
            "TextureObjectParameter",
            200,
            -840,
            texture=self.core.rain_ripple_4ch,
            parameter_name="RainRipple4ChTex",
            sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
        )

        mpc_rain = self.node("CollectionParameter", 200, -520, collection=self.core.weather_mpc, parameter_name="RainIntensity")
        mpc_time = self.node("CollectionParameter", 200, -400, collection=self.core.weather_mpc, parameter_name="WeatherTime")
        mpc_show = mpc_show_pre
        mpc_wind = self.node("CollectionParameter", 200, -160, collection=self.core.weather_mpc, parameter_name="WindAndCamVel")
        wpos = wpos_pre
        cpos = self.node("CameraPositionWS", 200, 80)
        vnorm = self.node("VertexNormalWS", 200, 200)

        # Q4 Ultra + Route B: 4 moving-car tire wakes + 4-knot world-space breadcrumb polylines (0 cost when dry/idle)
        wake_pos0 = self._vec4_param("TireWakePos0", (0.0, 0.0, 0.0, 0.0), -260, 560)
        wake_dir0 = self._vec4_param("TireWakeDir0", (1.0, 0.0, 0.85, 1.35), -260, 680)
        wake_pos1 = self._vec4_param("TireWakePos1", (0.0, 0.0, 0.0, 0.0), -260, 800)
        wake_dir1 = self._vec4_param("TireWakeDir1", (1.0, 0.0, 0.85, 1.35), -260, 920)
        wake_pos2 = self._vec4_param("TireWakePos2", (0.0, 0.0, 0.0, 0.0), -260, 1040)
        wake_dir2 = self._vec4_param("TireWakeDir2", (1.0, 0.0, 0.85, 1.35), -260, 1160)
        wake_pos3 = self._vec4_param("TireWakePos3", (0.0, 0.0, 0.0, 0.0), -260, 1280)
        wake_dir3 = self._vec4_param("TireWakeDir3", (1.0, 0.0, 0.85, 1.35), -260, 1400)
        wake_t0a  = self._vec4_param("TireWakeTrail0A", (0.0, 0.0, 0.0, 0.0), -260, 1520)
        wake_t0b  = self._vec4_param("TireWakeTrail0B", (0.0, 0.0, 0.85, 0.0), -260, 1640)
        wake_t1a  = self._vec4_param("TireWakeTrail1A", (0.0, 0.0, 0.0, 0.0), -260, 1760)
        wake_t1b  = self._vec4_param("TireWakeTrail1B", (0.0, 0.0, 0.85, 0.0), -260, 1880)

        kerb_flag = "1.0" if is_kerb_only else "0.0"

        # Perf 1.4B (P1.4-A2): Offline-baked 256x256 seamless T_WetRoad_PuddleCapillaryLUT replaces
        # legacy runtime 'struct PuddleHashNoise' (20 hash ops) and 'sin(WPos.x * ...)' macro trig
        # inside compiled road HLSL with 1-2 L1-cached bilinear LUT fetches (0 hashes, 0 trig).
        wet_eval = self.shader(
            560,
            -260,
            "P1.0-C3 Shared WetEval CSE Prefix (Perf 1.4B LUT organic puddles, effWet, isAstro, puddleRaw, camDistCm)",
            f"""
float outdoor = saturate(Showroom);
float wetR = saturate(Wet.r) * outdoor;
if (wetR <= {WET_DRY_EPSILON}) return float4(0.0, 0.0, -1.0, 0.0);

float edge = abs(Road.y);
float isAstro = (1.0 - {kerb_flag})
    * smoothstep({WET_ASTRO_INNER_LO_M}, {WET_ASTRO_INNER_HI_M}, edge)
    * (1.0 - smoothstep({astro_outer_lo}, {astro_outer_hi}, edge))
    * step({WET_ASTRO_TINT_MIN_G}, Tint.g) * step(Tint.r, {WET_ASTRO_TINT_MAX_R});

float camDistCm = length(WPos - CamPos);
float dryRaw = saturate(Wet.b);
float effWet = saturate(wetR * (1.0 - {WET_DRY_LINE_WET_REDUCTION} * dryRaw));
float puddleBase = saturate(Wet.g * (1.0 - dryRaw * {WET_DRY_LINE_PUDDLE_REDUCTION})) * outdoor;
float puddleRaw = puddleBase;

// P1.4-A2 LUT lookup: evaluate offline-baked 256x256 periodic organic noise only within 0-105 m;
// Tap 1 handles macro+mid basins & dry-line edge; Tap 2 (37-deg coprime fine+micro) runs only on puddle zones < 52 m.
[branch]
if (camDistCm < {WET_PUDDLE_DIST_RAMP_END_CM} && (puddleBase > {WET_PUDDLE_VAR_GATE_LO} || (dryRaw > 0.002 && dryRaw < 0.998)))
{{
    float2 wpM = WPos.xy * 0.01;
    float2 uv1 = wpM * {WET_PUDDLE_LUT_MACRO_INV_TILE_M:.8f};
    float2 lut1 = Texture2DSampleLevel(WetLut, WetLutSampler, uv1, 0.0).rg * 2.0 - 1.0;

    // Route B-v3: Multi-scale porous stone-crown percolation dry-line breakup (eliminates ruler-straight RainToDry lanes!)
    float2 uvDryMacro = wpM * 0.032 + float2(0.19, 0.47);
    float2 lutMacro = Texture2DSampleLevel(WetLut, WetLutSampler, uvDryMacro, 0.0).rg * 2.0 - 1.0;
    float stonePercolate = (saturate(AggH) - 0.46) * 0.68;
    float dryEdgeNoise = (0.44 * lutMacro.x + 0.34 * lut1.y + 0.22 * lut1.x + stonePercolate) * 0.62 * sqrt(max(dryRaw * (1.0 - dryRaw), 0.0));
    float dryLine = saturate(dryRaw + dryEdgeNoise);
    effWet = saturate(wetR * (1.0 - {WET_DRY_LINE_WET_REDUCTION} * dryLine));
    puddleBase = saturate(Wet.g * (1.0 - dryLine * {WET_DRY_LINE_PUDDLE_REDUCTION})) * outdoor;
    puddleRaw = puddleBase;
    [branch]
    if (puddleBase > {WET_PUDDLE_VAR_GATE_LO})
    {{
        float fineW = 1.0 - smoothstep({WET_PUDDLE_LUT_FINE_FADE_START_CM}, {WET_PUDDLE_LUT_FINE_FADE_END_CM}, camDistCm);
        float fineNoise = 0.0;
        [branch]
        if (fineW > 0.005)
        {{
            float2 uv2 = float2(0.7986 * wpM.x - 0.6018 * wpM.y, 0.6018 * wpM.x + 0.7986 * wpM.y) * {WET_PUDDLE_LUT_FINE_INV_TILE_M:.8f} + float2(0.37, 0.61);
            fineNoise = (Texture2DSampleLevel(WetLut, WetLutSampler, uv2, 0.0).g * 2.0 - 1.0) * fineW;
        }}
        float orgNoise = 0.58 * lut1.x + 0.42 * fineNoise;
        float heightInterlock = (0.50 - saturate(AggH)) * ({WET_PUDDLE_AGG_INTERLOCK} * 1.65);
        puddleRaw = saturate(puddleBase + (orgNoise * ({WET_PUDDLE_VAR_AMP} * 1.32) + heightInterlock) * smoothstep({WET_PUDDLE_VAR_GATE_LO}, {WET_PUDDLE_VAR_GATE_HI}, puddleBase));
    }}
}}
return float4(effWet, isAstro, puddleRaw, camDistCm);
""",
            4,
            Wet=wet4,
            Showroom=mpc_show,
            Road=road_uv,
            Tint=tint_vc,
            WPos=wpos,
            CamPos=cpos,
            AggH=agg_height,
            WetLut=wet_lut_tex,
        )

        # Route B (Gap 1 & Gap 5): Motion- & Footprint-Band-Limited Micro-Capillary Puddle Ripples +
        # World-Space Infinite-Resolution Twin-Wheel Tire-Wake Parting Channel (0 fetches when dry/far!)
        # Returns float4(waveTS.x, waveTS.y, waveRoughBoost, wakePartingMask)
        wet_wave_eval = self.shader(
            560,
            640,
            "Route B Motion-Band-Limited Lagarde 4-Ch Ripples (Layer B 10-18 m), LUT Capillary & World-Space Tire Wakes",
            f"""
if (WetEval.z < 0.0) return float4(0.0, 0.0, 0.0, 0.0);
float effWet = WetEval.x;
float isAstro = WetEval.y;
float camDistCm = WetEval.w;
// Ripples/capillary end at 30-38 m and tire wakes end at 48 m -> early-out all far road pixels (>= 48 m).
if (isAstro > 0.98 || camDistCm >= {WET_TIRE_WAKE_FADE_END_CM}) return float4(0.0, 0.0, 0.0, 0.0);

float puddleMask = smoothstep({WET_PUDDLE_MASK_LO}, {WET_PUDDLE_MASK_HI}, WetEval.z) * (1.0 - isAstro);
float microLensMask = smoothstep(0.095, 0.185, WetEval.z) * (1.0 - isAstro);
// P1.4-A2 contract: Layer B converges cleanly over 10-18 m.
float layerBFade = 1.0 - smoothstep(1000.0, 1800.0, camDistCm);
// Route B: Restrict concentric ripples strictly to standing puddles & shallow water lenses (ZERO polka-dot grid on damp straights!)
float rippleSurface = max(puddleMask, microLensMask * 0.55) * (1.0 - isAstro);
float elevCos = saturate(abs(CamPos.z - WPos.z) / max(camDistCm, 1.0));
float2 wpM = WPos.xy * 0.01;

// Route B Mip-Scaled Speed-Preserved Footprint Band-Limiting:
// Preserves legible concentric puddle ripples at 100-200 km/h (0.52 floor + velocity mip-bias)
// while still eliminating high-frequency bubble-wrap TSR aliasing!
float fwM = max(length(ddx(wpM)), length(ddy(wpM)) * 0.68);
float aaBandLimit = 1.0 - smoothstep(0.020, 0.078, fwM);
float camSpeedMps = max(WindCam.a, 0.0);
float speedNyquist = lerp(1.0, 0.52, smoothstep(20.0, 58.0, camSpeedMps));
float rippleFade = (1.0 - smoothstep({WET_RIPPLE_FADE_START_CM}, {WET_RIPPLE_FADE_END_CM}, camDistCm))
                 * smoothstep(0.012, 0.048, elevCos) * aaBandLimit * speedNyquist;
float rippleAmt = rippleSurface * saturate(RainInt) * rippleFade;

float2 gradWS = float2(0.0, 0.0);
float waveRoughBoost = 0.0;
float wakePartingMask = 0.0;

// 1. Sebastien Lagarde 4-channel 2D wave-equation fine concentric puddle ripple lookup (T_RainRipple_4Ch)
[branch]
if (rippleAmt > {WET_RIPPLE_AMT_EPS})
{{
    float mipLvl = clamp(log2(max(fwM * 512.0, 1.0)) * 0.60 + log2(1.0 + camSpeedMps * 0.045), 0.0, 2.75);
    float eps = exp2(mipLvl) / 512.0;

    // Layer A: 0.78 m tile (fine non-grid Poisson concentric drops)
    float4 phA = frac(Time * {WET_RIPPLE_SPEED_A} + float4(0.0, 0.25, 0.50, 0.75));
    float4 wA = smoothstep(0.0, 0.08, phA) * (1.0 - smoothstep(0.20, 0.48, phA));
    float2 uvA = wpM * {WET_RIPPLE_TILE_A_SCALE};
    float4 sA0 = Texture2DSampleLevel(RippleTex, RippleTexSampler, uvA, mipLvl);
    float4 sAx = Texture2DSampleLevel(RippleTex, RippleTexSampler, uvA + float2(eps, 0.0), mipLvl);
    float4 sAy = Texture2DSampleLevel(RippleTex, RippleTexSampler, uvA + float2(0.0, eps), mipLvl);
    float2 gA = float2(dot(sAx - sA0, wA), dot(sAy - sA0, wA)) * {WET_RIPPLE_GRAD_GAIN_A};

    // Layer B: rotated 37-deg incommensurate tile inside 0..18 m
    float2 gB = float2(0.0, 0.0);
    [branch]
    if (layerBFade > 0.01 && puddleMask > {WET_RIPPLE_LAYER_B_PUDDLE_MIN})
    {{
        float4 phB = frac(Time * {WET_RIPPLE_SPEED_B} + float4(0.13, 0.38, 0.63, 0.88));
        float4 wB = smoothstep(0.0, 0.08, phB) * (1.0 - smoothstep(0.20, 0.44, phB)) * (0.72 * layerBFade);
        float2 uvB = float2(0.80 * wpM.x - 0.60 * wpM.y, 0.60 * wpM.x + 0.80 * wpM.y) * {WET_RIPPLE_TILE_B_SCALE} + float2(0.37, 0.61);
        float4 sB0 = Texture2DSampleLevel(RippleTex, RippleTexSampler, uvB, mipLvl);
        float4 sBx = Texture2DSampleLevel(RippleTex, RippleTexSampler, uvB + float2(eps, 0.0), mipLvl);
        float4 sBy = Texture2DSampleLevel(RippleTex, RippleTexSampler, uvB + float2(0.0, eps), mipLvl);
        float2 gBLocal = float2(dot(sBx - sB0, wB), dot(sBy - sB0, wB)) * {WET_RIPPLE_GRAD_GAIN_B};
        gB = float2(0.80 * gBLocal.x + 0.60 * gBLocal.y, -0.60 * gBLocal.x + 0.80 * gBLocal.y);
    }}

    float nearHeroBoost = lerp(1.0, 1.12, (1.0 - smoothstep(600.0, 1600.0, camDistCm)) * puddleMask);
    float2 ripG = (gA + gB) * (rippleAmt * nearHeroBoost);
    gradWS += ripG;
    float ripMag = length(ripG);
    waveRoughBoost += saturate(ripMag * 1.45) * {WET_RIPPLE_CREST_ROUGH_BOOST};
}}

// 2. P1.4-A2 LUT wind-driven capillary micro-chop on open puddles (18-38 m fade, 1 fetch, 0 trig)
float capFade = (1.0 - smoothstep({WET_CAPILLARY_FADE_START_CM}, {WET_CAPILLARY_FADE_END_CM}, camDistCm))
              * smoothstep(0.018, 0.060, elevCos) * aaBandLimit * puddleMask;
[branch]
if (capFade > 0.05)
{{
    float2 windXY = WindCam.xy;
    float windSpd = length(windXY);
    float2 wDir = (windSpd > 0.1) ? (windXY / windSpd) : float2(0.85, -0.52);
    float2 wPerp = float2(-wDir.y, wDir.x);
    float windGain = saturate(0.35 + windSpd * 0.14);
    float2 adv = wpM - wDir * (Time * (0.28 + windSpd * 0.06));
    float2 capUV = float2(dot(adv, wDir), dot(adv, wPerp)) * {WET_CAPILLARY_LUT_INV_TILE_M:.8f} + float2(-Time * 0.055, Time * 0.019);
    float2 capLocal = Texture2DSampleLevel(WetLut, WetLutSampler, capUV, 0.0).ba * 2.0 - 1.0;
    float2 capSlope = wDir * capLocal.x + wPerp * capLocal.y;
    gradWS += capSlope * ({WET_CAPILLARY_STRENGTH} * capFade * windGain);
}}

// 3. Route B: True 4-Knot World-Space Breadcrumb Polyline Tire-Wake Channels (Slots 0..1) + Far Fallback (Slots 2..3)
//    Traces actual driven S-curves/chicanes (Eau Rouge, T9, Blanchimont, Bus Stop) with organic LUT breakup!
float anyWake = WakePos0.w + WakePos1.w + WakePos2.w + WakePos3.w;
float wakeDistFade = (anyWake > 0.01)
    ? ((1.0 - smoothstep({WET_TIRE_WAKE_FADE_START_CM}, {WET_TIRE_WAKE_FADE_END_CM}, camDistCm))
       * saturate(puddleMask * 1.15 + effWet * 0.72) * (1.0 - isAstro))
    : 0.0;
[branch]
if (wakeDistFade > 0.02)
{{
    float4 carPos[4] = {{ WakePos0, WakePos1, WakePos2, WakePos3 }};
    float4 carDir[4] = {{ WakeDir0, WakeDir1, WakeDir2, WakeDir3 }};
    float4 trA[2] = {{ WakeT0A, WakeT1A }};
    float4 trB[2] = {{ WakeT0B, WakeT1B }};
    // Organic porous-asphalt edge modulation prevents rigid straight painted grey rails
    float wakeEdgeNoise = Texture2DSampleLevel(WetLut, WetLutSampler, wpM * 0.31 + float2(0.17, 0.53), 0.0).g * 2.0 - 1.0;
    [unroll]
    for (int k = 0; k < 4; ++k)
    {{
        float wakeStr = carPos[k].w;
        [branch]
        if (wakeStr > 0.01)
        {{
            float2 dM = (WPos.xy - carPos[k].xy) * 0.01;
            [branch]
            if (dot(dM, dM) < 625.0)
            {{
                float halfTrackM = max(carDir[k].z, 0.65);
                float axleOffM = max(carDir[k].w, 1.0);
                bool bUsePolyline = (k < 2) && (trB[k].w > 0.5);
                float bestAcrossM = 999.0;
                float bestTrailM = 999.0;
                float2 bestRight = float2(0.0, 1.0);
                bool bHitWake = false;

                if (bUsePolyline)
                {{
                    float2 knots[4] = {{
                        carPos[k].xy * 0.01,
                        trA[k].xy * 0.01,
                        trA[k].zw * 0.01,
                        trB[k].xy * 0.01
                    }};
                    float2 pM = WPos.xy * 0.01;
                    float cumArcM = 0.0;
                    float bestAbsLat = 999.0;
                    [unroll]
                    for (int seg = 0; seg < 3; ++seg)
                    {{
                        float2 a = knots[seg];
                        float2 b = knots[seg + 1];
                        float2 ab = b - a;
                        float segLen = length(ab);
                        if (segLen > 0.25)
                        {{
                            float2 tanDir = ab / segLen; // points AFT along car's driven trail
                            float2 ap = pM - a;
                            float proj = clamp(dot(ap, tanDir), 0.0, segLen);
                            float2 closest = a + tanDir * proj;
                            float2 rightVec = float2(tanDir.y, -tanDir.x);
                            float latSigned = dot(pM - closest, rightVec);
                            float absLat = abs(latSigned);
                            if (absLat < bestAbsLat && absLat <= 3.2)
                            {{
                                bestAbsLat = absLat;
                                bestAcrossM = latSigned;
                                bestTrailM = cumArcM + proj;
                                bestRight = rightVec;
                                bHitWake = true;
                            }}
                            cumArcM += segLen;
                        }}
                    }}
                }}
                else
                {{
                    float2 fwd = normalize(carDir[k].xy + float2(1e-5, 0.0));
                    float2 right = float2(-fwd.y, fwd.x);
                    float alongM = dot(dM, fwd);
                    float acrossM = dot(dM, right);
                    if (alongM <= 1.8 && alongM >= -22.0 && abs(acrossM) <= 3.2)
                    {{
                        bestAcrossM = acrossM;
                        bestTrailM = clamp(axleOffM - alongM, 0.0, 24.0);
                        bestRight = right;
                        bHitWake = true;
                    }}
                }}

                if (bHitWake && bestTrailM >= 0.65 && bestTrailM <= 22.0)
                {{
                    float behindGate = smoothstep(0.65, 1.55, bestTrailM) * (1.0 - smoothstep(13.5, 22.0, bestTrailM));
                    float trailDecay = exp(-bestTrailM * 0.088) * behindGate * wakeStr * wakeDistFade;

                    [unroll]
                    for (int side = 0; side < 2; ++side)
                    {{
                        float sideSign = (side == 0) ? -1.0 : 1.0;
                        float s = bestAcrossM - sideSign * halfTrackM + wakeEdgeNoise * (0.045 + bestTrailM * 0.004);
                        float latD = abs(s);
                        float outSign = (s >= 0.0) ? 1.0 : -1.0;
                        float trackHalfW = lerp(0.17, 0.27, saturate(bestTrailM / 18.0));
                        // Natural organic water-parting groove (subtle porous refill, never opaque flat grey rails!)
                        float groovePart = (1.0 - smoothstep(trackHalfW * 0.48, trackHalfW * 1.48, latD)) * trailDecay * lerp(0.68, 1.0, saturate(0.55 + wakeEdgeNoise * 0.45));
                        float meniscusD = latD - (trackHalfW * 1.25 + bestTrailM * 0.022);
                        float meniscusRidge = exp(-meniscusD * meniscusD * 38.0) * smoothstep(0.06, 0.16, latD) * trailDecay * aaBandLimit;
                        gradWS += (bestRight * outSign) * (meniscusRidge * {WET_TIRE_WAKE_NORMAL_GAIN});
                        waveRoughBoost += groovePart * ({WET_TIRE_WAKE_ROUGH_BOOST} * 0.72);
                        wakePartingMask = max(wakePartingMask, groovePart);
                    }}
                }}
            }}
        }}
    }}
}}

// Transform world-space wave gradient cleanly into road tangent space only when non-zero.
float2 waveTS = float2(0.0, 0.0);
if (dot(gradWS, gradWS) > 1e-8)
{{
    waveTS = mul(Parameters.TangentToWorld, float3(-gradWS.x, -gradWS.y, 0.0)).xy;
    waveTS = clamp(waveTS, -{WET_RIPPLE_CLAMP}, {WET_RIPPLE_CLAMP});
}}
return float4(waveTS.x, waveTS.y, saturate(waveRoughBoost), saturate(wakePartingMask));
""",
            4,
            WetEval=wet_eval,
            WPos=wpos,
            CamPos=cpos,
            RainInt=mpc_rain,
            Time=mpc_time,
            WindCam=(mpc_wind, ""),
            AggH=agg_height,
            RippleTex=ripple_tex,
            WetLut=wet_lut_tex,
            WakePos0=wake_pos0,
            WakeDir0=wake_dir0,
            WakePos1=wake_pos1,
            WakeDir1=wake_dir1,
            WakePos2=wake_pos2,
            WakeDir2=wake_dir2,
            WakePos3=wake_pos3,
            WakeDir3=wake_dir3,
            WakeT0A=wake_t0a,
            WakeT0B=wake_t0b,
            WakeT1A=wake_t1a,
            WakeT1B=wake_t1b,
        )

        wet_base = self.shader(
            860,
            -420,
            "Q1 Ultra Wet Albedo, Organic Basin Puddles & Tire Wake Foam Sheen",
            f"""
if (WetEval.z < 0.0) return DryBase;
float effWet = WetEval.x;
float isAstro = WetEval.y;
float edge = abs(Road.y);
float isWhiteLine = smoothstep({WET_WHITE_LINE_INNER_LO_M}, {WET_WHITE_LINE_INNER_HI_M}, edge)
                  * (1.0 - smoothstep({WET_WHITE_LINE_OUTER_LO_M}, {WET_WHITE_LINE_OUTER_HI_M}, edge));
float isKerb = max({kerb_flag},
    smoothstep({WET_KERB_INNER_LO_M}, {WET_KERB_INNER_HI_M}, edge)
    * (1.0 - smoothstep({WET_KERB_OUTER_LO_M}, {WET_KERB_OUTER_HI_M}, edge)));
float darkTarget = lerp({WET_ASPHALT_DARK_TARGET}, {WET_PAINT_DARK_TARGET}, max(isWhiteLine, isKerb));
darkTarget = lerp(darkTarget, {WET_ASTRO_DARK_TARGET}, isAstro);
float3 wetCol = DryBase * lerp(1.0, darkTarget, effWet);
float puddleMask = smoothstep({WET_PUDDLE_ALBEDO_LO}, {WET_PUDDLE_ALBEDO_HI}, WetEval.z) * (1.0 - isAstro);
wetCol *= lerp(1.0, {WET_PUDDLE_ALBEDO_TINT}, puddleMask);
// Keep wet road albedo clean & dark inside tire wakes (zero bright zebra stripe wash!)
return max(wetCol, 0.0);
""",
            3,
            DryBase=dry_base,
            WetEval=wet_eval,
            WaveEval=wet_wave_eval,
            Road=road_uv,
        )

        wet_spec = self.shader(
            860,
            -140,
            "Route B Physical True-Water Fresnel F0 Specular (zero white polka-dot crest boost)",
            f"""
if (WetEval.z < 0.0) return DrySpec;
float puddleMask = smoothstep({WET_PUDDLE_MASK_LO}, {WET_PUDDLE_MASK_HI}, WetEval.z) * (1.0 - WetEval.y);
float roadWetSpec = lerp({WET_ASPHALT_SPEC}, {WET_PUDDLE_SPEC}, puddleMask);
float targetSpec = lerp(roadWetSpec, {WET_ASTRO_SPEC}, WetEval.y);
return clamp(lerp(DrySpec, targetSpec, WetEval.x), {WET_SPEC_MIN}, {WET_SPEC_MAX});
""",
            1,
            DrySpec=dry_spec,
            WetEval=wet_eval,
        )

        wet_rough = self.shader(
            860,
            120,
            "Q1/Q4 Ultra Rain-Linked Puddle Roughness (0.078-0.122), Wet SMA Film, Wave Crests & Horizon AA",
            f"""
if (WetEval.z < 0.0) return DryR;
float effWet = WetEval.x;
float isAstro = WetEval.y;
float puddleRaw = WetEval.z;
float camDistCm = WetEval.w;
float wetR = max(saturate(Wet.r), 1e-4);
float dryLine = saturate((1.0 - effWet / wetR) / {WET_DRY_LINE_WET_REDUCTION});
float wakeBoost = smoothstep(0.05, 0.45, dryLine);

float aggPeak = smoothstep(0.28, 0.84, saturate(AggH));
float filmBaseR = lerp({WET_FILM_VALLEY_ROUGH}, {WET_FILM_PEAK_ROUGH}, aggPeak);
float wetFilmTarget = lerp(filmBaseR, {WET_FILM_DRY_LINE_ROUGH}, max(dryLine, wakeBoost * 0.65));
float wetFilmNearR = max({WET_FILM_MIN_ROUGH}, lerp(DryR, wetFilmTarget, effWet));
float distRamp = smoothstep({WET_PUDDLE_DIST_RAMP_START_CM}, {WET_PUDDLE_DIST_RAMP_END_CM}, camDistCm);
float wetFilmR = lerp(wetFilmNearR, max({WET_PUDDLE_FAR_MIN_ROUGH}, wetFilmNearR), distRamp);

float puddleMask = smoothstep({WET_PUDDLE_MASK_LO}, {WET_PUDDLE_MASK_HI}, puddleRaw) * (1.0 - isAstro);
float outR = wetFilmR;
if (puddleMask > 0.0 && distRamp < 0.999)
{{
    float depthFrac = smoothstep({WET_PUDDLE_DEPTH_LO}, {WET_PUDDLE_DEPTH_HI}, puddleRaw);
    float rInt = saturate(RainInt);
    float nearLo = lerp({WET_PUDDLE_CALM_ROUGH_LO}, {WET_PUDDLE_STORM_ROUGH_LO}, rInt);
    float nearHi = lerp({WET_PUDDLE_CALM_ROUGH_HI}, {WET_PUDDLE_STORM_ROUGH_HI}, rInt);
    float puddleNearR = lerp(nearLo, nearHi, depthFrac);
    float puddleR = lerp(puddleNearR, max({WET_PUDDLE_FAR_MIN_ROUGH}, wetFilmR), distRamp);
    outR = lerp(wetFilmR, puddleR, puddleMask);
}}

// Q4 Ultra: Ripple crest highlight modulation & churned tire-wake transient roughness perturbation
outR += WaveEval.z * (1.0 - isAstro);

float3 nNorm = normalize(VNorm);
float3 dndu = ddx(nNorm);
float3 dndv = ddy(nNorm);
float nVar = clamp(dot(dndu, dndu) + dot(dndv, dndv), 0.0, 1.0);
float aaR2 = min(nVar * {WET_SPEC_AA_VAR_SCALE}, {WET_SPEC_AA_MAX_R2});
outR = sqrt(saturate(outR * outR + aaR2));

if (puddleMask < {WET_PUDDLE_CLAMP_EPS}) outR = max({WET_FILM_MIN_ROUGH}, outR);
outR = lerp(outR, max({WET_ASTRO_MIN_ROUGH}, lerp(DryR, {WET_ASTRO_TARGET_ROUGH}, effWet)), isAstro);
return clamp(outR, {WET_ROUGH_MIN}, {WET_ROUGH_MAX});
""",
            1,
            DryR=dry_rough,
            WetEval=wet_eval,
            WaveEval=wet_wave_eval,
            Wet=wet4,
            VNorm=vnorm,
            AggH=agg_height,
            RainInt=mpc_rain,
        )

        wet_norm = self.shader(
            860,
            420,
            "Q1/Q4 Ultra Wet Normal (flatten<=0.72, Anisotropic Micro-Grain, 4-Ch Lagarde Ripples & Tire Wakes)",
            f"""
if (WetEval.z < 0.0) return DryNorm;
float effWet = WetEval.x;
float isAstro = WetEval.y;
float puddleMask = smoothstep({WET_PUDDLE_MASK_LO}, {WET_PUDDLE_MASK_HI}, WetEval.z) * (1.0 - isAstro);
float aggPeak = smoothstep(0.28, 0.84, saturate(AggH));
// Q1 Ultra: Cap normal flattening strictly <= 0.72 so active storm puddles retain realistic micro-texture
float flattenBlend = min({WET_PUDDLE_FLATTEN_MAX}, saturate(puddleMask * 0.68 + effWet * (1.0 - aggPeak) * 0.12)) * (1.0 - isAstro);

// Q1 Ultra: Anisotropic micro-normal shaping on wet SMA asphalt film stretches longitudinal taillight/headlight
// shards along road Tangent X while keeping lateral scatter tight (zero cost when dry/far).
float filmMask = effWet * (1.0 - puddleMask) * (1.0 - isAstro);
float anisoNear = 1.0 - smoothstep(2500.0, 7500.0, WetEval.w);
float shapeAmt = filmMask * anisoNear;
float3 shapedDryN = (shapeAmt > 1e-4)
    ? normalize(float3(DryNorm.x * lerp(1.0, 1.18, shapeAmt), DryNorm.y * lerp(1.0, 0.72, shapeAmt), DryNorm.z))
    : DryNorm;

float3 baseWetN = normalize(lerp(shapedDryN, float3(0.0, 0.0, 1.0), flattenBlend));
return normalize(float3(baseWetN.xy + WaveEval.xy, baseWetN.z));
""",
            3,
            DryNorm=dry_norm,
            WetEval=wet_eval,
            WaveEval=wet_wave_eval,
            AggH=agg_height,
        )

        wet_aniso = self.shader(
            860,
            720,
            "Q1 Ultra Wet-Road Anisotropic Streaking BRDF (MP_ANISOTROPY, strictly 0.0 when dry/Showroom)",
            f"""
if (WetEval.z < 0.0 || WetEval.w >= {WET_ANISO_DIST_END_CM}) return 0.0;
float effWet = WetEval.x;
float isAstro = WetEval.y;
if (isAstro > 0.95) return 0.0;
float puddleMask = smoothstep({WET_PUDDLE_MASK_LO}, {WET_PUDDLE_MASK_HI}, WetEval.z);
float3 viewWS = (CamPos - WPos) / max(WetEval.w, 1.0);
float3 viewTS = mul(Parameters.TangentToWorld, viewWS);
float viewLonAlign = abs(viewTS.x) / max(length(viewTS.xy), 1e-4);
float grazingFactor = smoothstep(0.06, 0.52, 1.0 - saturate(abs(viewWS.z)));
float distFade = 1.0 - smoothstep({WET_ANISO_DIST_START_CM}, {WET_ANISO_DIST_END_CM}, WetEval.w);
float anisoBase = lerp({WET_ANISO_FILM_STRENGTH}, {WET_ANISO_PUDDLE_STRENGTH}, puddleMask);
return clamp(effWet * (1.0 - isAstro) * anisoBase * (0.45 + 0.55 * viewLonAlign) * grazingFactor * distFade, 0.0, {WET_ANISO_MAX});
""",
            1,
            WetEval=wet_eval,
            WPos=wpos,
            CamPos=cpos,
        )

        # Route B: Porosity-Height Submergence ClearCoat (exposes 45-55% dark wet crushed-stone aggregate vs ragged mirror puddles!)
        wet_clearcoat = self.shader(
            860,
            880,
            "Route B Porosity-Height Submergence ClearCoat (crisp stone aggregate vs organic mirror puddle contrast)",
            f"""
if (WetEval.z < 0.0) return 0.0;
float effWet = WetEval.x;
float isAstro = WetEval.y;
if (isAstro > 0.95) return 0.0;
float camDistCm = WetEval.w;
float distFade = 1.0 - smoothstep({WET_PUDDLE_DIST_RAMP_START_CM}, {WET_PUDDLE_DIST_RAMP_END_CM}, camDistCm);
if (distFade <= 0.005) return 0.0;
float aggCrown = smoothstep(0.22, 0.86, saturate(AggH));
float aggValley = 1.0 - aggCrown;
float3 viewWS = normalize(CamPos - WPos);
float ndv = saturate(abs(dot(normalize(VNorm), viewWS)));
float grazingFilm = pow(1.0 - ndv, 2.35);

// Physical porosity-height submergence: standing water only forms a smooth mirror coat where local
// water depth exceeds stone-aggregate crown height -> eliminates uniform grey-plastic road sheets!
float rInt = saturate(RainInt);
float stoneHeightThresh = 0.140 + 0.165 * aggCrown;
float waterAboveStone = smoothstep(-0.025, 0.095, WetEval.z - stoneHeightThresh);
float steepFilm = lerp(0.08, 0.18, rInt) + lerp(0.22, 0.42, rInt) * aggValley;
float grazingMax = lerp(0.38, 0.72, rInt);
float grazingCoat = lerp(steepFilm, grazingMax, grazingFilm * 0.84);
float filmCoat = saturate(effWet * effWet * grazingCoat);
float coat = saturate(max(waterAboveStone * lerp(0.82, 0.95, rInt), filmCoat)) * (1.0 - isAstro) * distFade;
float wakePart = saturate(WaveEval.w * 0.50);
return saturate(coat * (1.0 - wakePart));
""",
            1,
            WetEval=wet_eval,
            WaveEval=wet_wave_eval,
            AggH=agg_height,
            WPos=wpos,
            CamPos=cpos,
            VNorm=vnorm,
            RainInt=mpc_rain,
        )

        wet_clearcoat_rough = self.shader(
            860,
            1020,
            "Route B Porosity-Height ClearCoat Roughness (exposes dark wet stone texture & elongates wet taillight ribbons)",
            f"""
if (WetEval.z < 0.0) return 0.05;
float aggCrown = smoothstep(0.22, 0.86, saturate(AggH));
float stoneHeightThresh = 0.140 + 0.165 * aggCrown;
float waterAboveStone = smoothstep(-0.025, 0.095, WetEval.z - stoneHeightThresh);
float rInt = saturate(RainInt);
// Exposed dark stone crowns stay tactile satin (0.095..0.148), while submerged puddle basins gleam smoothly
// at 0.032..0.046 (elongating wet brake-light reflections cleanly instead of flat 0.022 mirror squares!).
float filmCalmR = lerp(0.072, 0.142, aggCrown);
float filmStormR = lerp(0.068, 0.136, aggCrown);
float calmPuddleR = lerp(filmCalmR, lerp(0.044, 0.068, aggCrown * 0.55), waterAboveStone);
float stormPuddleR = lerp(filmStormR, 0.032, waterAboveStone);
float coatR = lerp(calmPuddleR, stormPuddleR, rInt);
float meniscusBand = waterAboveStone * (1.0 - waterAboveStone) * 4.0;
coatR = saturate(coatR - meniscusBand * 0.010 + WaveEval.z * 0.24 + WaveEval.w * 0.048);
return clamp(coatR, 0.028, 0.168);
""",
            1,
            WetEval=wet_eval,
            WaveEval=wet_wave_eval,
            AggH=agg_height,
            RainInt=mpc_rain,
        )

        # Route B: Porosity-Exposed Wet Crushed-Stone Micro-Facet Sparkle + Grazing Tarmac Rain-Impact Splash Sheen
        sky_dist_road = self.node("SkyAtmosphereDistantLightScatteredLuminance", 560, 1180)
        wet_sparkle = self.shader(
            860,
            1180,
            "Route B Wet Crushed-Stone Micro-Facet Sparkle + Grazing Tarmac Rain-Impact Sheen (0 dry/Showroom)",
            """
if (WetEval.z < 0.0) return float3(0.0, 0.0, 0.0);
float effWet = WetEval.x;
float isAstro = WetEval.y;
float camDistCm = WetEval.w;
if (isAstro > 0.90 || camDistCm >= 4800.0 || effWet <= 0.05) return float3(0.0, 0.0, 0.0);

float aggCrown = smoothstep(0.22, 0.86, saturate(AggH));
float stoneHeightThresh = 0.140 + 0.165 * aggCrown;
float waterAboveStone = smoothstep(-0.025, 0.095, WetEval.z - stoneHeightThresh);
float exposedStone = effWet * (1.0 - waterAboveStone * 0.78) * smoothstep(0.24, 0.82, saturate(AggH));

float2 wpM = WPos.xy * 0.01;
float fwM = max(length(ddx(wpM)), length(ddy(wpM)));
float nyquistAA = 1.0 - smoothstep(0.022, 0.088, fwM);
float distFade = 1.0 - smoothstep(1600.0, 4600.0, camDistCm);
float3 viewWS = normalize(CamPos - WPos);
float3 physSky = clamp(SkyDist, float3(0.015, 0.020, 0.028), float3(1.10, 1.18, 1.28));

float glintEnergy = 0.0;
if (exposedStone * nyquistAA * distFade > 1e-3)
{
    float2 f1 = Texture2DSampleLevel(WetLut, WetLutSampler, wpM * 2.85, 0.0).rg * 2.0 - 1.0;
    float2 f2 = Texture2DSampleLevel(WetLut, WetLutSampler, float2(0.80 * wpM.x - 0.60 * wpM.y, 0.60 * wpM.x + 0.80 * wpM.y) * 5.90 + float2(0.41, 0.73), 0.0).ba * 2.0 - 1.0;
    float3 facetN = normalize(float3((f1.x * 0.55 + f2.x * 0.45) * 0.65, (f1.y * 0.55 + f2.y * 0.45) * 0.65, 1.0));
    float3 skyLightDir = normalize(float3(-viewWS.x * 0.55, -viewWS.y * 0.55, 0.82));
    float3 hVec = normalize(viewWS + skyLightDir);
    float ndh = saturate(dot(facetN, hVec));
    float glint = pow(ndh, 36.0) * smoothstep(0.84, 0.990, ndh);
    float fresnel = 0.04 + 0.96 * pow(1.0 - saturate(dot(facetN, viewWS)), 4.0);
    float meniscusRim = waterAboveStone * (1.0 - waterAboveStone) * 4.0 * effWet * 0.055;
    glintEnergy = (glint * fresnel * exposedStone * 1.95 + meniscusRim) * nyquistAA * distFade;
}

// Subtle grazing-angle tarmac rain-impact splash-mist sheen on flooded basins (fuses falling rain into wet road!)
float grazing = pow(1.0 - saturate(abs(viewWS.z)), 3.2);
float splashSheen = waterAboveStone * saturate(RainInt) * grazing * (1.0 - smoothstep(1800.0, 4800.0, camDistCm)) * 0.028;
return physSky * (glintEnergy + splashSheen);
""",
            3,
            WetEval=wet_eval,
            AggH=agg_height,
            WPos=wpos,
            CamPos=cpos,
            WetLut=wet_lut_tex,
            SkyDist=(sky_dist_road, ""),
            RainInt=mpc_rain,
        )

        self.output(wet_base, "BASE_COLOR")
        self.output(wet_spec, "SPECULAR")
        self.output(wet_rough, "ROUGHNESS")
        self.output(wet_norm, "NORMAL")
        self.output(wet_aniso, "ANISOTROPY")
        self.output(wet_clearcoat, "CUSTOM_DATA0")
        self.output(wet_clearcoat_rough, "CUSTOM_DATA1")
        self.output(wet_sparkle, "EMISSIVE_COLOR")

    def output_wet_global_pbr(
        self,
        dry_base,
        dry_spec,
        dry_rough,
        dry_norm,
        *,
        min_rough: float = 0.27,
        albedo_dark: float = 0.52,
        wet_spec: float = 0.50,
        sat_boost: float = 1.08,
        grazing_sheen: float = 0.0,
        far_min_rough: float = 0.40,
        far_start_cm: float = 4800.0,
        far_end_cm: float = 9500.0,
        vertical_drips: bool = False,
        drip_min_rough: float = 0.18,
        drip_max_rough: float = 0.28,
        dynamic_arch_classify: bool = False,
        dry_metallic=None,
    ):
        """100% Preserved Rain Visuals v2 Wave 1A (M5) Trackside Wetness Wrapper."""
        apply_trackside_wetness(
            self.mat,
            self.core.weather_mpc,
            dry_base,
            dry_rough,
            dry_spec=dry_spec,
            dry_norm=dry_norm,
            albedo_dark=albedo_dark,
            sat_boost=sat_boost,
            wet_min_rough=min_rough,
            wet_rough_scale=0.52 if min_rough >= 0.38 else (0.48 if vertical_drips else 0.32),
            wet_spec=wet_spec,
            grazing_sheen=grazing_sheen,
            vertical_drips=vertical_drips,
            drip_min_rough=drip_min_rough,
            drip_max_rough=drip_max_rough,
            far_min_rough=far_min_rough,
            far_start_cm=far_start_cm,
            far_end_cm=far_end_cm,
            dynamic_arch_classify=dynamic_arch_classify,
            dry_metallic=dry_metallic,
        )


def open_material(
    folder: str,
    name: str,
    *,
    nanite: bool = False,
    two_sided: bool = False,
    translucent: bool = False,
    masked: bool = False,
    opacity_mask_clip: float = 0.42,
) -> u.Material:
    path = f"{folder}/{name}"
    mat = (
        ASSETS.load_asset(path)
        if ASSETS.does_asset_exist(path)
        else TOOLS.create_asset(name, folder, u.Material, u.MaterialFactoryNew())
    )
    EDIT.delete_all_material_expressions(mat)
    mat.set_editor_property("two_sided", two_sided or masked)
    if translucent:
        mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
    elif masked:
        mat.set_editor_property("blend_mode", u.BlendMode.BLEND_MASKED)
        mat.set_editor_property("opacity_mask_clip_value", opacity_mask_clip)
    else:
        mat.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    if nanite:
        EDIT.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
        EDIT.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    return mat


def save_material(mat: u.Material) -> None:
    assert ASSETS.save_loaded_asset(mat, False), f"Failed saving {mat.get_name()}"
    u.log(f"Saved {mat.get_name()}")


def open_mi(folder: str, name: str, parent_path: str) -> u.MaterialInstanceConstant:
    parent = ASSETS.load_asset(parent_path)
    assert parent, f"Missing parent material {parent_path}"
    path = f"{folder}/{name}"
    mi = (
        ASSETS.load_asset(path)
        if ASSETS.does_asset_exist(path)
        else TOOLS.create_asset(name, folder, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    )
    if not isinstance(mi, u.MaterialInstanceConstant):
        ASSETS.delete_asset(path)
        mi = TOOLS.create_asset(name, folder, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    EDIT.set_material_instance_parent(mi, parent)
    return mi


# ==============================================================================
# Declarative Per-Circuit Profiles (zero duplicated 1,800-line scripts!)
# ==============================================================================
@dataclass
class AsphaltProfile:
    mat_name: str
    period_m: float
    coarse_u_scale: float
    coarse_mod: float
    coarse_sin_freq: float
    fine_u_scale: float
    fine_mod: float
    fine_cos_freq: float
    micro_uv_scale: float
    macro_uv_scale: float
    astro_uv_scale: float
    streak_uv_scale: tuple[float, float] = (0.025, 0.80)
    disp_amp: tuple[float, float] = (0.46, -0.34)
    asp_norm_divisor: float = 0.043
    tarmac_base_gain: float = 0.97
    white_line_tint_gain: float = 0.94
    white_line_chip_lo: float = 0.62
    white_line_chip_hi: float = 0.90
    white_line_chip_weight: float = 0.40
    white_line_chip_binder: tuple[float, float, float] = (0.044, 0.045, 0.048)
    outer_dust_tint: tuple[float, float, float] = (0.064, 0.058, 0.048)
    outer_dust_weight: float = 0.40
    transverse_pitch_m: float = 46.0
    transverse_strength: float = 0.34
    tar_seam_strength: float = 0.55
    patch_slab_strength: float = 0.55
    timing_loop_strength: float = 0.65
    repair_tint: tuple[float, float, float] = (0.86, 0.88, 0.91)
    rubber_dark: float = 0.54
    dry_spec: float = 0.36
    groove_spec: float = 0.43
    white_line_spec: float = 0.43
    spec_max: float = 0.52
    dry_rough_inner: float = 0.76
    dry_rough_outer: float = 0.82
    dry_rough_clamp: tuple[float, float] = (0.74, 0.86)
    groove_rough_base: float = 0.61
    groove_rough_clamp: tuple[float, float] = (0.57, 0.68)
    road_rough_floor: float = 0.57
    mip_comp_gain: float = 0.13
    drain_rough: float = 0.58
    white_line_rough: float = 0.60
    white_line_rough_clamp: tuple[float, float] = (0.55, 0.74)
    wobble_sin_freq: float = 0.13
    brake_sin_freq: float = 0.092
    drift_sin_freq: float = 0.11


@dataclass
class KerbProfile:
    mat_name: str
    raw_concrete_rgb: tuple[float, float, float] = (0.255, 0.250, 0.238)
    chip_albedo_weight: float = 0.62
    groove_dark: float = 0.44
    trough_dark: float = 0.080
    lip_crease_dark: float = 0.24
    scuff_dark: float = 0.66
    scuff_strength: float = 0.70
    paint_spec: float = 0.48
    spec_max: float = 0.52
    paint_rough_base: float = 0.47
    paint_rough_crest_drop: float = 0.07
    paint_rough_orm_scale: float = 0.28
    paint_rough_min: float = 0.40
    scuff_rough: float = 0.62
    concrete_ao_lo: float = 0.86
    chip_thresh_lo: float = 0.58
    chip_thresh_hi: float = 0.86


@dataclass
class RunoffProfile:
    mat_name: str
    gravel_tint: tuple[float, float, float] = (1.10, 1.05, 0.96)
    soil_gain: float = 0.82
    soil_blend: float = 0.74
    gravel_blend: float = 0.74
    rough_min: float = 0.62
    soil_rough: float = 0.91
    gravel_rough: float = 0.90
    soil_spec: float = 0.15
    gravel_spec: float = 0.17
    has_spa_painted_stripes: bool = False
    rim_grass_m: float = 1.25
    rim_gravel_m: float = 1.75
    rim_barrier_m: float = 1.85
    barrier_dark: float = 0.22


@dataclass
class GravelProfile:
    mat_name: str
    gravel_tint: tuple[float, float, float] = (1.0, 1.0, 1.0)
    albedo_gain: float = 1.16
    soil_gain: float = 0.82
    soil_blend: float = 0.76
    rake_shade_amp: float = GRAVEL_RAKE_SHADE_AMP
    rake_normal_relief: float = GRAVEL_RAKE_NORMAL_RELIEF
    use_ground_mask_iso: bool = False  # True for Silverstone L32/L59; False for UV1.x traps (Spa/Suzuka/Monza)
    use_vertex_tint: bool = False
    nanite: bool = False
    two_sided: bool = False
    rough_base: float = 0.92
    spec_val: float = 0.20


@dataclass
class BiplanarMatSpec:
    mat_name: str
    norm_key: str
    orm_key: str
    tile_m: float
    base_rough: float
    metallic: float
    specular: float
    norm_strength: float
    scuff_strength: float = 0.0
    joint_strength: float = 0.0
    rain_strength: float = 0.36
    splash_strength: float = 0.38
    moss_strength: float = 0.18
    use_uv0_height: bool = False
    wet_profile: str = "concrete"
    albedo_cap: float = 0.56


@dataclass
class WeatheringProfile:
    mat_name: str
    gravel_dust_lo: tuple[float, float, float] = (0.155, 0.148, 0.135)
    gravel_dust_hi: tuple[float, float, float] = (0.215, 0.202, 0.180)
    chevron_white: tuple[float, float, float] = (0.76, 0.76, 0.74)
    skid_rough: float = 0.52
    kerb_scuff_rough: float = 0.60
    skid_spec: float = 0.44
    kerb_scuff_spec: float = 0.42
    chevron_u_fade_lo: float = 0.005
    chevron_u_fade_hi: float = 0.075
    chevron_v_angle: float = 1.40
    spa_red_yellow_alt: bool = False


# ==============================================================================
# Shared HLSL Snippet: Track 1.0 Asphalt Realism (Patches + Tar Snakes + Timing Loops)
# ==============================================================================
def _asphalt_patches_tar_hlsl(
    tar_strength: float,
    patch_strength: float,
    timing_strength: float,
    transverse_pitch_m: float,
    transverse_strength: float,
    repair_tint: tuple[float, float, float],
) -> str:
    """Returns HLSL computing float4(patchMask, tarMask, timingMask, seamMask)."""
    return f"""
// Track 1.0 Surface Realism: non-repeating milled resurfacing slabs, domain-warped bitumen tar snakes,
// longitudinal paver joints & inductive timing-loop cuts (all fwidth anti-aliased for zero shimmer!)
float fwS = fwidth(Road.x);
float fwY = fwidth(edge);
float lineDetailFade = 1.0 - smoothstep(0.02, 0.15, max(fwS, fwY));

// 1. Longitudinal paving machine joints
float jointL = abs(edge - 2.55 + 0.040 * (Patch - 0.5) + 0.016 * (AspORM.b - 0.5));
float jointR = abs(edge - 5.15 - 0.034 * (Macro - 0.5));
float seamL = 1.0 - smoothstep(0.006, 0.044 + fwY, jointL);
float seamR = 1.0 - smoothstep(0.006, 0.048 + fwY, jointR);
float seam = saturate(seamL + 0.72 * seamR) * (1.0 - smoothstep(0.02, 0.16, fwY)) * onRoad;

// 2. Transverse thermal joints
float tCrack = abs(frac(Road.x / {transverse_pitch_m:.1f} + 0.028 * (Macro - 0.5)) - 0.5);
float transverse = (1.0 - smoothstep(0.0, 0.0032 + fwidth(Road.x / {transverse_pitch_m:.1f}), tCrack))
                 * (1.0 - smoothstep(0.02, 0.12, fwS)) * onRoad * {transverse_strength:.3f};

// 3. Domain-warped bitumen tar snakes (fatigue crack repairs with crisp anti-aliased width)
float crackWarp = 0.092 * (Macro - 0.5) + 0.038 * (AspORM.b - 0.5) + 0.028 * sin(Road.x * 0.21 + Road.y * 0.45);
float fracture1 = abs(Patch + crackWarp - 0.412);
float fracture2 = abs(frac(Road.x * 0.037 + 0.35 * (Patch - 0.5) + 0.18 * sin(Road.y * 0.65)) - 0.5);
float tar1 = (1.0 - smoothstep(0.002, 0.013 + fwS * 0.012, fracture1)) * smoothstep(0.40, 0.72, Macro);
float tar2 = (1.0 - smoothstep(0.002, 0.007 + fwS * 0.010, fracture2)) * smoothstep(0.58, 0.84, Patch) * smoothstep(0.35, 0.70, Macro) * 0.68;
float tarMask = saturate(tar1 + tar2) * lineDetailFade * onRoad * {tar_strength:.3f};

// 4. Milled & resurfaced rectangular asphalt repair patches (albedo + roughness contrast!)
float2 slabCoord = float2(Road.x / {ASPHALT_PATCH_CELL_U_M:.1f}, (Road.y + 7.5) / {ASPHALT_PATCH_CELL_V_M:.1f});
float2 slabId = floor(slabCoord);
float2 slabFrac = frac(slabCoord);
float slabH1 = frac(sin(dot(slabId, float2(127.1, 311.7))) * 43758.5453);
float slabH2 = frac(sin(dot(slabId, float2(269.5, 183.3))) * 43758.5453);
float slabEdgeNoise = (AspORM.b - 0.5) * 0.035;
float slabBox = step(0.74, slabH1)
              * smoothstep(0.06, 0.12, slabFrac.x + slabEdgeNoise) * (1.0 - smoothstep(0.86, 0.94, slabFrac.x + slabEdgeNoise))
              * smoothstep(0.05, 0.11, slabFrac.y + slabEdgeNoise) * (1.0 - smoothstep(0.89, 0.95, slabFrac.y + slabEdgeNoise));
float repairMacro = smoothstep(0.46, 0.58, Patch + 0.05 * (Macro - 0.5));
float patchMask = saturate(max(repairMacro * 0.65, slabBox * (0.65 + 0.35 * slabH2))) * onRoad * {patch_strength:.3f};

// 5. Transverse FIA inductive timing-loop saw cuts (paired 3 cm bitumen-sealed slots)
float loopPhase = frac(Road.x / {ASPHALT_TIMING_LOOP_PERIOD_M:.1f});
float loopDistM = min(loopPhase, 1.0 - loopPhase) * {ASPHALT_TIMING_LOOP_PERIOD_M:.1f};
float loopCut1 = 1.0 - smoothstep(0.012, 0.032 + fwS, abs(loopDistM - 0.35));
float loopCut2 = 1.0 - smoothstep(0.012, 0.032 + fwS, abs(loopDistM - 1.15));
float timingMask = saturate(loopCut1 + loopCut2) * lineDetailFade * onRoad * {timing_strength:.3f};
"""


# ==============================================================================
# 1. Unified Circuit Road Asphalt Builder (Spa / Suzuka / Monza)
# ==============================================================================
def build_road_asphalt_material(
    folder: str,
    profile: AsphaltProfile,
    tex: dict[str, u.Texture2D],
    core: CoreEngineAssets,
) -> u.Material:
    mat = open_material(folder, profile.mat_name)
    b = MaterialGraphBuilder(mat, core)

    uv = b.node("TextureCoordinate", -2280, -280)
    line = b.node("TextureCoordinate", -1040, -340, coordinate_index=1)
    paint = b.node("VertexColor", -1040, -580)

    patch = b.shader(
        -1960,
        380,
        f"{profile.mat_name} {profile.period_m:.1f}m periodic resurfacing & variation",
        f"""
float2 p = UV * float2({profile.coarse_u_scale:.8f}, 0.32);
p.y += 0.42 * sin({profile.coarse_sin_freq:.8f} * UV.x);
float2 f = smoothstep(0., 1., frac(p));
float2 base = floor(p);
float2 x = frac((base.x + float2(0., 1.)) / {profile.coarse_mod:.1f}) * {profile.coarse_mod:.1f};
float4 h = frac(x.xyxy * 0.1031 + (base.y + float4(0., 0., 1., 1.)) * 0.3179);
h *= h + 31.7;
h = frac(h * (h + 9.1));
float2 row = lerp(h.xz, h.yw, f.x);
float coarse = lerp(row.x, row.y, f.y);

float2 p2 = UV * float2({profile.fine_u_scale:.8f}, 0.74);
p2.y += 0.27 * cos({profile.fine_cos_freq:.8f} * UV.x);
float2 f2 = smoothstep(0., 1., frac(p2));
float2 b2 = floor(p2);
float2 x2 = frac((b2.x + float2(0., 1.)) / {profile.fine_mod:.1f}) * {profile.fine_mod:.1f};
float4 h2 = frac(x2.xyxy * 0.1373 + (b2.y + float4(0., 0., 1., 1.)) * 0.2931);
h2 *= h2 + 27.3;
h2 = frac(h2 * (h2 + 11.7));
float2 r2 = lerp(h2.xz, h2.yw, f2.x);
return 0.62 * coarse + 0.38 * lerp(r2.x, r2.y, f2.y);
""",
        1,
        UV=uv,
    )

    displaced = b.shader(
        -1720,
        -180,
        "Anti-tiling displaced road UV",
        f"return Road + float2({profile.disp_amp[0]:.3f}, {profile.disp_amp[1]:.3f}) * (Patch - 0.5);",
        2,
        Road=uv,
        Patch=patch,
    )

    uv_asp1 = b.shader(-1480, -520, "Asphalt micro UV", f"return UV * {profile.micro_uv_scale:.4f};", 2, UV=displaced)
    uv_asp2 = b.shader(
        -1480,
        -340,
        "Asphalt oblique macro UV (37 deg)",
        f"return float2(0.798 * UV.x - 0.602 * UV.y, 0.602 * UV.x + 0.798 * UV.y) * {profile.macro_uv_scale:.4f};",
        2,
        UV=displaced,
    )
    uv_astro = b.shader(-1480, 120, "Astroturf UV", f"return UV * {profile.astro_uv_scale:.4f};", 2, UV=uv)
    uv_streak = b.shader(
        -1480,
        620,
        "Longitudinal rubber streak UV",
        f"return UV * float2({profile.streak_uv_scale[0]:.4f}, {profile.streak_uv_scale[1]:.4f});",
        2,
        UV=uv,
    )
    uv_macro = b.shader(
        -1480,
        800,
        "Oblique macro tarmac wear UV",
        "return float2(0.13 * UV.x + 0.10 * UV.y, -0.09 * UV.x + 0.16 * UV.y);",
        2,
        UV=displaced,
    )

    t_asp_b = tex.get("Asphalt_Base") or core.cc0_asphalt_base
    t_asp_n = tex.get("Asphalt_Normal") or core.cc0_asphalt_norm
    t_asp_o = tex.get("Asphalt_ORM") or core.cc0_asphalt_orm
    assert t_asp_b and t_asp_n and t_asp_o, f"Missing asphalt PBR maps for {profile.mat_name}"
    asp_divisor = CC0_ASPHALT_CAL_DIVISOR

    asp_base1 = b.tex_sample(t_asp_b, uv_asp1, -1140, -680, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    asp_norm1 = b.tex_sample(t_asp_n, uv_asp1, -1140, -520, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    asp_norm2 = b.tex_sample(t_asp_n, uv_asp2, -1140, -360, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    asp_orm1 = b.tex_sample(t_asp_o, uv_asp1, -1140, -200, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    asp_base2 = b.tex_sample(t_asp_b, uv_asp2, -1140, -40, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    astro_base = b.tex_sample(tex["Astroturf_Base"], uv_astro, -1140, 120, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    astro_norm = b.tex_sample(tex["Astroturf_Normal"], uv_astro, -1140, 280, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    astro_orm = b.tex_sample(tex["Astroturf_ORM"], uv_astro, -1140, 440, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    streak = b.tex_sample(core.noise, uv_streak, -1140, 620, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
    macro = b.tex_sample(core.noise, uv_macro, -1140, 800, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)

    # Pack float4(totalWear, grooveFilm, marblesMask, 0)
    rubber = b.shader(
        -560,
        40,
        f"{profile.mat_name} driven line rubber groove, braking marbling & clustered off-line marbles",
        f"""
float s = Road.x;
float edge = abs(Road.y);
float wobble = 0.22 * (Patch - 0.5) + 0.06 * sin(s * {profile.wobble_sin_freq:.8f});
float d = Lane.x + wobble;
float wheels = abs(abs(d) - 0.84);
float path = 1.0 - smoothstep(0.75, 2.70, abs(d) + 0.34 * (Streak - 0.5));
float tracks = 1.0 - smoothstep(0.06, 0.58, wheels);
float braking = saturate(Lane.y - 1.0);
float polish = (0.24 * path + 0.20 * tracks) * (0.78 + 0.94 * saturate(Lane.y)) * (0.64 + 0.72 * Streak);
float brakeOff = 0.22 * (Macro - 0.5) + 0.14 * sin(s * {profile.brake_sin_freq:.8f});
float w1 = abs(abs(d + brakeOff) - 0.84);
float w2 = abs(abs(d - brakeOff * 0.7 + 0.42) - 0.82);
float skidGate = smoothstep(0.22, 0.76, Lane.y) * smoothstep(0.30, 0.78, Streak + 0.35 * (Patch - 0.5));
float skid = (1.0 - smoothstep(0.055, 0.15, w1)) * skidGate * 0.48;
skid += (1.0 - smoothstep(0.06, 0.17, w2)) * skidGate * 0.24 * smoothstep(0.35, 0.80, Macro);
float drift = 0.11 * sin(s * {profile.drift_sin_freq:.8f}) + 0.13 * (Patch - 0.5);
float locks = 1.0 - smoothstep(0.085, 0.146, abs(abs(Lane.x + drift - 0.18) - 0.815));
locks += 0.62 * (1.0 - smoothstep(0.074, 0.16, abs(abs(Lane.x - drift + 0.29) - 0.86)));
skid += braking * (0.52 * locks + 0.18 * tracks) * smoothstep(0.18, 0.62, Streak + 0.24 * Patch);

// Off-line rubber marbles: clustered granules pushed outside racing line (strongest near corner exits)
float offLine = smoothstep(4.65, 7.35, edge) * (1.0 - smoothstep(7.45, 8.20, edge));
float debris = offLine * (0.22 + 0.42 * saturate(Lane.y)) * (0.35 * Streak + 0.48 * smoothstep(0.54, 0.88, AspH));
float crumbClump = smoothstep(0.70, 0.91, AspH + 0.26 * (Patch - 0.5) + 0.16 * (Macro - 0.5));
float marbles = saturate(crumbClump * offLine * (0.40 + 0.60 * saturate(Lane.y)) + debris * 0.68);
float groove = saturate(polish * 1.05 + skid * 0.75);
float totalWear = saturate(polish + skid + 0.40 * debris);
return float4(totalWear, groove, marbles, 0.0);
""",
        4,
        Road=uv,
        Lane=line,
        Patch=patch,
        Streak=(streak, "R"),
        AspH=(asp_orm1, "B"),
        Macro=(macro, "R"),
    )

    # Shared CSE surface-detail pack: float4(patchMask, tarMask, timingMask, seamAndTransverse)
    surface_fx = b.shader(
        -560,
        -240,
        f"{profile.mat_name} Track 1.0 resurfacing patches, tar snakes & timing-loop cuts",
        """
float edge = abs(Road.y);
float onRoad = 1.0 - smoothstep(7.30, 7.52, edge);
""" + _asphalt_patches_tar_hlsl(
            profile.tar_seam_strength,
            profile.patch_slab_strength,
            profile.timing_loop_strength,
            profile.transverse_pitch_m,
            profile.transverse_strength,
            profile.repair_tint,
        ) + """
return float4(patchMask, tarMask, timingMask, saturate(0.24 * seam + 0.26 * transverse));
""",
        4,
        Road=uv,
        AspORM=(asp_orm1, "RGB"),
        Patch=patch,
        Macro=(macro, "R"),
    )

    rt = profile.repair_tint
    wb = profile.white_line_chip_binder
    od = profile.outer_dust_tint

    dry_base = b.shader(
        -220,
        -420,
        f"{profile.mat_name} Track 1.0 dry asphalt albedo (patches, tar snakes, timing loops, marbles & astroturf)",
        f"""
float edge = abs(Road.y);
float onRoad = 1.0 - smoothstep(7.30, 7.52, edge);
float isAstro = smoothstep(8.64, 8.70, edge) * (1.0 - smoothstep(9.46, 9.52, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float isWhiteLine = smoothstep(7.28, 7.36, edge) * (1.0 - smoothstep(7.48, 7.54, edge));

float3 aspMix = lerp(AspBase1, AspBase2, 0.36);
float3 aspFactor = clamp(aspMix / {asp_divisor:.4f}, 0.60, 1.52);
float tarmacMod = ({profile.tarmac_base_gain:.3f} + 0.14 * (Macro - 0.5) + 0.13 * (Patch - 0.5) + 0.06 * (Streak - 0.5)) * lerp(0.84, 1.08, AspORM.r);
float3 grainCol = aspFactor * tarmacMod;

float crown = 1.03 - 0.072 * smoothstep(2.2, 7.3, edge);
float chipNoise = AspORM.b + 0.30 * (Macro - 0.5) + 0.24 * (Patch - 0.5) + 0.30 * Wear.x;
float whiteLineChip = smoothstep({profile.white_line_chip_lo:.3f}, {profile.white_line_chip_hi:.3f}, chipNoise) * isWhiteLine;
float3 coat = Tint * lerp(1.0, {profile.white_line_tint_gain:.3f}, isWhiteLine);
coat = lerp(coat, float3({wb[0]:.4f}, {wb[1]:.4f}, {wb[2]:.4f}), saturate(whiteLineChip * {profile.white_line_chip_weight:.3f}));

float3 astroCol = AstroBase * (0.94 + 0.14 * (Macro - 0.5));
float outerDust = smoothstep(9.26, 9.54, edge) * (0.32 + 0.42 * Macro);
astroCol = lerp(astroCol, float3({od[0]:.4f}, {od[1]:.4f}, {od[2]:.4f}), outerDust * {profile.outer_dust_weight:.3f});

float drain = max(
    1.0 - smoothstep(0.043, 0.067, abs(edge - 8.60)),
    (1.0 - smoothstep(0.042, 0.065, abs(edge - 9.49))) * step(Tint.g, 0.30));
float slot = abs(frac(10.0 * Road.x) - 0.5);
float slat = lerp(1.0 - smoothstep(0.15, 0.23, slot), 0.38, saturate(fwidth(Road.x) * 12.0));
coat = lerp(coat, lerp(float3(0.13, 0.14, 0.142), float3(0.008, 0.009, 0.010), slat),
            drain * (1.0 - smoothstep(0.05, 0.21, fwidth(edge))));

// Apply resurfacing slab patches, bitumen tar snakes, timing-loop cuts & off-line rubber marbles
float patchMask  = SFX.x;
float tarMask    = SFX.y;
float timingMask = SFX.z;
float seamDark   = SFX.w;
coat *= lerp(float3(1.0, 0.996, 0.992), float3({rt[0]:.3f}, {rt[1]:.3f}, {rt[2]:.3f}), patchMask);
coat *= (1.0 - {ASPHALT_TAR_SEAM_ALBEDO_DARK:.3f} * tarMask) * (1.0 - {ASPHALT_TIMING_LOOP_DARK:.3f} * timingMask);

float3 roadOut = coat * grainCol * crown
               * (1.01 - {profile.rubber_dark:.3f} * onRoad * Wear.x)
               * (1.0 - seamDark)
               * (1.0 - {ASPHALT_MARBLES_DARK:.3f} * Wear.z * onRoad);
return lerp(roadOut, astroCol, isAstro * (1.0 - drain));
""",
        3,
        Tint=paint,
        Road=uv,
        AspBase1=(asp_base1, "RGB"),
        AspBase2=(asp_base2, "RGB"),
        AspORM=(asp_orm1, "RGB"),
        AstroBase=(astro_base, "RGB"),
        Patch=patch,
        Streak=(streak, "R"),
        Wear=rubber,
        SFX=surface_fx,
        Macro=(macro, "R"),
    )

    dry_spec = b.shader(
        -220,
        225,
        f"{profile.mat_name} Track 1.0 dielectric specular (tarmac, groove, tar snakes, marbles & astroturf)",
        f"""
float edge = abs(Road.y);
float isAstro = smoothstep(8.64, 8.72, edge) * (1.0 - smoothstep(9.46, 9.52, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float isWhiteLine = smoothstep(7.28, 7.38, edge) * (1.0 - smoothstep(7.48, 7.56, edge));
float drain = max(
    1.0 - smoothstep(0.043, 0.067, abs(edge - 8.60)),
    (1.0 - smoothstep(0.042, 0.065, abs(edge - 9.49))) * step(Tint.g, 0.30));

float s = {profile.dry_spec:.3f} + (Patch - 0.5) * 0.025 + (AspORM.r - 0.5) * 0.02;
s = lerp(s, {profile.groove_spec:.3f}, smoothstep(0.08, 0.90, Wear.y));
s = lerp(s, {ASPHALT_TAR_SEAM_SPEC_TARGET:.3f}, max(SFX.y, SFX.z * 0.65));
s = lerp(s, {ASPHALT_MARBLES_SPEC:.3f}, smoothstep(0.10, 0.78, Wear.z));
s = lerp(s, {profile.white_line_spec:.3f}, isWhiteLine * 0.82);
s = lerp(s, 0.16, isAstro * (1.0 - drain));
s = lerp(s, 0.42, drain * 0.75);
return clamp(s, 0.14, {profile.spec_max:.3f});
""",
        1,
        Tint=paint,
        Road=uv,
        AspORM=(asp_orm1, "RGB"),
        Patch=patch,
        Wear=rubber,
        SFX=surface_fx,
    )

    dry_rough = b.shader(
        -220,
        65,
        f"{profile.mat_name} Track 1.0 dry roughness (patches, tar snakes, groove, marbles & mip compensation)",
        f"""
float edge = abs(Road.y);
float isAstro = smoothstep(8.64, 8.72, edge) * (1.0 - smoothstep(9.46, 9.52, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float isWhiteLine = smoothstep(7.28, 7.38, edge) * (1.0 - smoothstep(7.48, 7.56, edge));
float drain = max(
    1.0 - smoothstep(0.043, 0.067, abs(edge - 8.60)),
    (1.0 - smoothstep(0.042, 0.065, abs(edge - 9.49))) * step(Tint.g, 0.30));

float fw = fwidth(Road.x);
float nearFade = 1.0 - smoothstep(0.05, 0.36, fw);
float mipComp = (1.0 - nearFade) * {profile.mip_comp_gain:.3f};

float patchDelta = (SFX.x - 0.35) * {ASPHALT_PATCH_ROUGH_DELTA:.4f};
float dryAspR = clamp(
    lerp({profile.dry_rough_inner:.3f}, {profile.dry_rough_outer:.3f}, smoothstep(2.4, 7.1, edge))
    + (AspORM.g - 0.66) * 0.28 + (Patch - 0.5) * 0.07 + patchDelta + (Macro - 0.5) * 0.04,
    {profile.dry_rough_clamp[0]:.3f}, {profile.dry_rough_clamp[1]:.3f});
float grooveAmt = smoothstep(0.08, 0.90, Wear.y);
float grooveR = clamp({profile.groove_rough_base:.3f} + (AspORM.g - 0.66) * 0.22 + (Macro - 0.5) * 0.04,
                      {profile.groove_rough_clamp[0]:.3f}, {profile.groove_rough_clamp[1]:.3f});
float roadR = lerp(dryAspR, grooveR, grooveAmt);
// Bitumen tar snakes catch subtle low-roughness sheen without ever dropping below circuit floor
float tarTargetR = max({profile.road_rough_floor:.3f}, {ASPHALT_TAR_SEAM_ROUGH_TARGET:.3f});
roadR = lerp(roadR, tarTargetR, max(SFX.y, SFX.z * 0.55) * nearFade);
// Off-line rubber marbles: dusty matte clumps
roadR = lerp(roadR, clamp({ASPHALT_MARBLES_ROUGH:.3f} + (Macro - 0.5) * 0.04, 0.88, 0.93), smoothstep(0.10, 0.78, Wear.z));
roadR = clamp(roadR + mipComp, {profile.road_rough_floor:.3f}, 0.96);
roadR = lerp(roadR, clamp({profile.white_line_rough:.3f} + (Macro - 0.5) * 0.05 + mipComp * 0.50,
                          {profile.white_line_rough_clamp[0]:.3f}, {profile.white_line_rough_clamp[1]:.3f}), isWhiteLine * 0.82);

float astroR = clamp(0.89 + (AstroORM.g - 0.79) * 0.55 + (Macro - 0.5) * 0.04 + (1.0 - nearFade) * 0.04, 0.84, 0.94);
float outR = lerp(roadR, astroR, isAstro * (1.0 - drain));
return clamp(lerp(outR, {profile.drain_rough:.3f}, drain * 0.75), {profile.road_rough_floor:.3f}, 0.96);
""",
        1,
        Tint=paint,
        Road=uv,
        AspORM=(asp_orm1, "RGB"),
        AstroORM=(astro_orm, "RGB"),
        Patch=patch,
        Wear=rubber,
        SFX=surface_fx,
        Macro=(macro, "R"),
    )

    dry_norm = b.shader(
        -220,
        410,
        f"{profile.mat_name} Track 3.0 dual-scale asphalt normal + normal-mapped seams/tar/patches & astroturf",
        """
float edge = abs(Road.y);
float isAstro = smoothstep(8.64, 8.70, edge) * (1.0 - smoothstep(9.46, 9.52, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float fw = fwidth(Road.x);
float nearFade = 1.0 - smoothstep(0.05, 0.36, fw);
float midFade  = 1.0 - smoothstep(0.28, 1.55, fw);
float2 nMid = float2(0.798 * AspNorm2.x + 0.602 * AspNorm2.y, -0.602 * AspNorm2.x + 0.798 * AspNorm2.y);
// Track 3.0 Wave 1: analytical normal relief on tar snakes, paver joints, timing cuts & milled patch lips (0 extra taps)
float defectHeight = SFX.y * 0.42 - SFX.w * 0.55 - SFX.z * 0.65 + SFX.x * 0.22;
float2 defectGrad = clamp(float2(ddx(defectHeight), ddy(defectHeight)) * 1.45, -0.16, 0.16) * nearFade;
float3 nAsp = float3(AspNorm.xy * (0.90 * nearFade) + nMid * (0.68 * midFade) + defectGrad, 1.0);
float3 nAstro = float3(AstroNorm.xy * (0.96 * nearFade + 0.25 * midFade), 1.0);
return normalize(lerp(nAsp, nAstro, isAstro));
""",
        3,
        Tint=paint,
        Road=uv,
        AspNorm=(asp_norm1, "RGB"),
        AspNorm2=(asp_norm2, "RGB"),
        AstroNorm=(astro_norm, "RGB"),
        SFX=surface_fx,
    )

    b.output_wet_road_pbr(
        dry_base,
        dry_spec,
        dry_rough,
        dry_norm,
        uv,
        paint,
        is_kerb_only=False,
        agg_height=(asp_orm1, "B"),
    )
    save_material(mat)
    return mat


# ==============================================================================
# 2. Unified FIA Kerb Material Builder (Spa / Suzuka / Monza) with UV3 Slope-Fix!
# ==============================================================================
def build_kerb_material(
    folder: str,
    profile: KerbProfile,
    tex: dict[str, u.Texture2D],
    core: CoreEngineAssets,
) -> u.Material:
    mat = open_material(folder, profile.mat_name)
    b = MaterialGraphBuilder(mat, core)

    uv = b.node("TextureCoordinate", -1920, -240, coordinate_index=0)
    line = b.node("TextureCoordinate", -1920, -60, coordinate_index=1)
    # UV3 holds exact 3D surface arc-length metric UVs (ArcAlongM, ArcAcrossM) from C++ builders,
    # eliminating barcode UV stretching on steep 16-deg inner chamfers, outer drops & sawtooth rib ramps!
    uv3 = b.node("TextureCoordinate", -1920, 140, coordinate_index=3)
    paint = b.node("VertexColor", -1920, -440)

    uv_conc = b.shader(
        -1560,
        -240,
        "Track 1.0 Stretch-free UV3 3D arc-length kerb concrete micro UV",
        f"float2 src = (abs(UV3.x) + abs(UV3.y) > 1e-4) ? UV3 : Road; return src * {KERB_CONCRETE_UV_SCALE:.3f};",
        2,
        Road=uv,
        UV3=uv3,
    )
    uv_macro = b.shader(
        -1560,
        20,
        "Kerb wear macro UV (arc-length)",
        "float2 src = (abs(UV3.x) + abs(UV3.y) > 1e-4) ? UV3 : Road; return float2(src.x * 0.16, src.y * 0.45);",
        2,
        Road=uv,
        UV3=uv3,
    )
    uv_scuff = b.shader(
        -1560,
        200,
        "Kerb diagonal scuff UV (arc-length)",
        "float2 src = (abs(UV3.x) + abs(UV3.y) > 1e-4) ? UV3 : Road; return float2(src.x * 0.42 + src.y * 0.25, src.y * 1.15);",
        2,
        Road=uv,
        UV3=uv3,
    )

    k_norm = b.tex_sample(tex["KerbConcrete_Normal"], uv_conc, -1220, -320, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    k_orm = b.tex_sample(tex["KerbConcrete_ORM"], uv_conc, -1220, -140, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    k_macro = b.tex_sample(core.noise, uv_macro, -1220, 40, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
    k_scuff = b.tex_sample(core.noise, uv_scuff, -1220, 220, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)

    # float4(concreteChip, rubberScuff, seamGroove, ribCrest)
    kerb_fx = b.shader(
        -760,
        80,
        f"{profile.mat_name} Track 1.0 bevel wear, 0.667m precast mortar joints & apex rubber scuff",
        f"""
float edge = abs(Road.y);
float kFrac = saturate((edge - 7.50) / 1.03);
float innerBevel = 1.0 - smoothstep(0.02, 0.22, kFrac);
float outerBevel = smoothstep(0.76, 0.98, kFrac);
float bevelZone = max(innerBevel * 0.95, outerBevel * 0.80);

float ribPhase = frac(Road.x * {KERB_PRECAST_JOINT_FREQ:.2f});
float ribCrest = smoothstep(0.22, 0.33, ribPhase) * (1.0 - smoothstep(0.33, 0.50, ribPhase));
float chipField = KORM.b * 0.62 + Macro * 0.38;
float chip = smoothstep({profile.chip_thresh_lo:.3f}, {profile.chip_thresh_hi:.3f}, chipField + bevelZone * 0.32 + ribCrest * 0.10) * (0.24 + 0.76 * bevelZone);

// Major 2.0 m expansion seams + Track 1.0 0.667 m precast block mortar seams (anti-aliased via fwidth)
float fwX = fwidth(Road.x);
float distFade = 1.0 - smoothstep(0.015, 0.14, fwX);
float majorKey = abs(frac(Road.x * {KERB_MAJOR_JOINT_FREQ:.2f} + 0.5) - 0.5);
float majorGroove = (1.0 - smoothstep(0.0, 0.022 + fwX * 0.25, majorKey)) * distFade;
float precastKey = abs(frac(Road.x * {KERB_PRECAST_JOINT_FREQ:.2f} + 0.5) - 0.5);
float precastGroove = (1.0 - smoothstep(0.0, 0.026 + fwX * 0.45, precastKey)) * (1.0 - smoothstep(0.012, 0.095, fwX)) * 0.48;
float groove = saturate(max(majorGroove, precastGroove));

float nearLine = 1.0 - smoothstep(1.8, 5.2, abs(Lane.x));
float loadMask = smoothstep(0.12, 0.85, saturate(Lane.y));
float crownBand = smoothstep(0.08, 0.26, kFrac) * (1.0 - smoothstep(0.72, 0.94, kFrac));
float scuffBand = smoothstep(0.34, 0.82, Scuff * 0.65 + Macro * 0.35) * (0.45 + 0.55 * KORM.b);
float rubberScuff = saturate(nearLine * (0.25 + 0.75 * loadMask) * crownBand * scuffBand * {profile.scuff_strength:.3f});
return float4(chip, rubberScuff, groove, ribCrest);
""",
        4,
        Road=uv,
        Lane=line,
        KORM=(k_orm, "RGB"),
        Macro=(k_macro, "R"),
        Scuff=(k_scuff, "R"),
    )

    rc = profile.raw_concrete_rgb
    dry_base = b.shader(
        -320,
        -260,
        f"{profile.mat_name} painted concrete albedo with precast mortar joints",
        f"""
float edge = abs(Road.y);
float ribPhase = frac(Road.x * {KERB_PRECAST_JOINT_FREQ:.2f});
float ribFade = 1.0 - smoothstep(0.06, 0.40, fwidth(Road.x));
float ribTrough = ((1.0 - smoothstep(0.0, 0.10, ribPhase)) + smoothstep(0.90, 1.0, ribPhase)) * ribFade;
float lipCrease = (1.0 - smoothstep(0.0, 0.042, abs(edge - 7.505))) + (1.0 - smoothstep(0.0, 0.050, abs(edge - 8.525)));

float concreteAO = lerp({profile.concrete_ao_lo:.3f}, 1.06, KORM.r);
float paintVar = 0.95 + 0.10 * (Macro - 0.5);
float3 col = Tint * concreteAO * paintVar;

float3 rawConcrete = float3({rc[0]:.3f}, {rc[1]:.3f}, {rc[2]:.3f}) * lerp(0.82, 1.12, KORM.r);
col = lerp(col, rawConcrete, FX.x * {profile.chip_albedo_weight:.3f});
col *= 1.0 - saturate({profile.groove_dark:.3f} * FX.z + {profile.trough_dark:.3f} * ribTrough + {profile.lip_crease_dark:.3f} * lipCrease);
col *= 1.0 + 0.055 * FX.w * ribFade;
col = lerp(col, float3(0.024, 0.024, 0.026), FX.y * {profile.scuff_dark:.3f});
return max(col, 0.0);
""",
        3,
        Tint=paint,
        Road=uv,
        KORM=(k_orm, "RGB"),
        Macro=(k_macro, "R"),
        FX=kerb_fx,
    )

    dry_spec = b.shader(
        -320,
        220,
        f"{profile.mat_name} specular",
        f"""
float s = {profile.paint_spec:.3f} + 0.02 * FX.w;
s = lerp(s, 0.28, FX.x * 0.85);
s = lerp(s, 0.40, FX.y * 0.60);
s = lerp(s, 0.24, FX.z * 0.80);
return clamp(s, 0.22, {profile.spec_max:.3f});
""",
        1,
        FX=kerb_fx,
    )

    dry_rough = b.shader(
        -320,
        40,
        f"{profile.mat_name} roughness",
        f"""
float distFade = 1.0 - smoothstep(0.05, 0.38, fwidth(Road.x));
float paintR = {profile.paint_rough_base:.3f} - {profile.paint_rough_crest_drop:.3f} * FX.w
             + (KORM.g - 0.85) * {profile.paint_rough_orm_scale:.3f}
             + (Macro - 0.5) * 0.06 + (1.0 - distFade) * 0.05;
float r = lerp(paintR, 0.88, FX.x * 0.82);
r = lerp(r, {profile.scuff_rough:.3f}, FX.y * 0.60);
r = lerp(r, 0.92, FX.z * 0.80);
return clamp(r, {profile.paint_rough_min:.3f}, 0.95);
""",
        1,
        Road=uv,
        KORM=(k_orm, "RGB"),
        Macro=(k_macro, "R"),
        FX=kerb_fx,
    )

    dry_norm = b.shader(
        -320,
        380,
        f"{profile.mat_name} stretch-free concrete + precast joint normal",
        f"""
float edge = abs(Road.y);
float distFade = 1.0 - smoothstep(0.05, 0.38, fwidth(Road.x));
float joint = frac({KERB_MAJOR_JOINT_FREQ:.2f} * Road.x + 0.5) - 0.5;
float relief = sign(joint) * (1.0 - smoothstep(0.003, 0.024, abs(joint)));
float pJoint = frac({KERB_PRECAST_JOINT_FREQ:.2f} * Road.x + 0.5) - 0.5;
float pRelief = sign(pJoint) * (1.0 - smoothstep(0.004, 0.028, abs(pJoint))) * 0.42;
float ribPhase = frac(Road.x * {KERB_PRECAST_JOINT_FREQ:.2f});
float ribRamp = (1.0 - smoothstep(0.0, 0.33, ribPhase)) * 0.10 - smoothstep(0.33, 0.95, ribPhase) * 0.042;
float lipEdge = (1.0 - smoothstep(0.0, 0.055, abs(edge - 7.54))) * 0.22 - (1.0 - smoothstep(0.0, 0.065, abs(edge - 8.48))) * 0.22;
float3 n = float3(
    KNorm.x * 0.62 * distFade + (0.46 * relief + pRelief + ribRamp) * distFade,
    KNorm.y * 0.62 * distFade + lipEdge * sign(Road.y) * distFade,
    1.0);
return normalize(n);
""",
        3,
        Road=uv,
        KNorm=(k_norm, "RGB"),
    )

    b.output_wet_road_pbr(
        dry_base,
        dry_spec,
        dry_rough,
        dry_norm,
        uv,
        paint,
        is_kerb_only=True,
        agg_height=(k_orm, "B"),
    )
    save_material(mat)
    return mat


# ==============================================================================
# 3. Unified Runoff Asphalt Material Builder (Spa / Suzuka / Monza)
# ==============================================================================
def build_runoff_material(
    folder: str,
    profile: RunoffProfile,
    tex: dict[str, u.Texture2D],
    core: CoreEngineAssets,
) -> u.Material:
    mat = open_material(folder, profile.mat_name)
    b = MaterialGraphBuilder(mat, core)

    wpos = b.node("WorldPosition", -2160, 40)
    uv0 = b.node("TextureCoordinate", -2160, -340, coordinate_index=0)
    uv1 = b.node("TextureCoordinate", -2160, -180, coordinate_index=1)
    tint = b.node("VertexColor", -2160, -480)
    gm4 = b.sample_ground_mask(wpos, -1660, 660)

    uv_r1 = b.shader(-1700, -280, "Runoff 1.55m micro UV", "return Pos.xy * 0.01 / 1.55;", 2, Pos=wpos)
    uv_r2 = b.shader(
        -1700,
        -120,
        "Runoff 4.5m rotated UV",
        "float2 m = Pos.xy * 0.01; return float2(0.851 * m.x - 0.525 * m.y, 0.525 * m.x + 0.851 * m.y) / 4.50;",
        2,
        Pos=wpos,
    )
    uv_rmacro = b.shader(-1700, 40, "Runoff 15m macro UV", "return Pos.xy * 0.01 / 15.0;", 2, Pos=wpos)
    uv_rsoil = b.shader(-1700, 220, "Runoff rim soil UV", "return Pos.xy * 0.01 / 2.15;", 2, Pos=wpos)
    uv_rgrav = b.shader(-1700, 380, "Runoff gravel spill UV", "return Pos.xy * 0.01 / 1.85;", 2, Pos=wpos)

    r_base1 = b.tex_sample(tex["AsphaltRunoff_Base"], uv_r1, -1340, -340, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    r_norm1 = b.tex_sample(tex["AsphaltRunoff_Normal"], uv_r1, -1340, -180, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    r_norm2 = b.tex_sample(tex["AsphaltRunoff_Normal"], uv_r2, -1340, -100, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    r_orm1 = b.tex_sample(tex["AsphaltRunoff_ORM"], uv_r1, -1340, -20, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    r_base2 = b.tex_sample(tex["AsphaltRunoff_Base"], uv_r2, -1340, 140, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    r_macro = b.tex_sample(core.noise, uv_rmacro, -1340, 300, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
    r_soil_b = b.tex_sample(tex["Soil_Base"], uv_rsoil, -1340, 460, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    r_soil_n = b.tex_sample(tex["Soil_Normal"], uv_rsoil, -1340, 620, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    r_soil_orm = b.tex_sample(tex["Soil_ORM"], uv_rsoil, -1340, 780, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    t_rgrav_b = tex.get("Gravel_Base") or core.cc0_gravel_base
    t_rgrav_o = tex.get("Gravel_ORM") or core.cc0_gravel_orm
    assert t_rgrav_b and t_rgrav_o, f"Missing runoff gravel PBR maps for {profile.mat_name}"
    r_grav_b = b.tex_sample(t_rgrav_b, uv_rgrav, -1340, 940, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    r_grav_orm = b.tex_sample(t_rgrav_o, uv_rgrav, -1340, 1100, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

    runoff_rim = b.shader(
        -760,
        460,
        f"{profile.mat_name} GroundMask Height-Lerp rim weights",
        f"""
float grassDistM   = GM.a * 32.0;
float gravelDistM  = GM.b * 12.0;
float barrierDistM = GM.g * 10.0;
float rimZone = 1.0 - smoothstep(0.05, {profile.rim_grass_m:.2f}, grassDistM);
float soilRim = saturate((rimZone * 0.94 + (SoilORM.b - AspORM.b) * 0.48 - 0.30) / 0.26) * smoothstep(0.02, 0.22, rimZone);
float gravZone = 1.0 - smoothstep(0.05, {profile.rim_gravel_m:.2f}, gravelDistM);
float gravelSpill = saturate((gravZone * 0.94 + (GravORM.b - AspORM.b) * 0.56 - 0.35) / 0.22) * smoothstep(0.03, 0.22, gravZone);
float barrierDark = (1.0 - smoothstep(0.10, {profile.rim_barrier_m:.2f}, barrierDistM)) * {profile.barrier_dark:.3f};
return float3(soilRim, gravelSpill, barrierDark);
""",
        3,
        GM=gm4,
        AspORM=(r_orm1, "RGB"),
        SoilORM=(r_soil_orm, "RGB"),
        GravORM=(r_grav_orm, "RGB"),
    )

    spa_paint_code = ""
    base_inputs = dict(
        Tint=tint,
        Base1=(r_base1, "RGB"),
        Base2=(r_base2, "RGB"),
        AspORM=(r_orm1, "RGB"),
        Macro=(r_macro, "R"),
        SoilBase=(r_soil_b, "RGB"),
        GravBase=(r_grav_b, "RGB"),
        Rim=runoff_rim,
    )
    rough_inputs = dict(
        Pos=wpos,
        AspORM=(r_orm1, "RGB"),
        Macro=(r_macro, "R"),
        Rim=runoff_rim,
    )
    paint_rough_code = ""
    if profile.has_spa_painted_stripes:
        base_inputs["UV0"] = uv0
        base_inputs["UV1"] = uv1
        rough_inputs["UV1"] = uv1
        spa_paint_code = """
float edgeM = UV1.x;
float paintZone = smoothstep(0.15, 0.85, UV1.y);
if (paintZone > 0.005)
{
    float diagCoord = (UV0.x + edgeM * 0.92) / 3.4;
    float bar = abs(frac(diagCoord) - 0.5);
    float aa = clamp(fwidth(diagCoord) * 1.15, 0.006, 0.22);
    float isRedBar = 1.0 - smoothstep(0.24 - aa, 0.24 + aa, bar);
    float paintGrain = (0.78 + 0.30 * AspORM.b) * lerp(0.86, 1.08, AspORM.r) * (0.92 + 0.16 * Macro);
    float greenBand = smoothstep(0.04, 0.16, edgeM) * (1.0 - smoothstep(1.42, 1.56, edgeM));
    float3 spaGreen = float3(0.022, 0.125, 0.058) * paintGrain;
    float stripeBand = smoothstep(1.58, 1.72, edgeM) * (1.0 - smoothstep(5.35, 5.75, edgeM));
    float3 spaRed    = float3(0.46, 0.032, 0.024) * paintGrain;
    float3 spaYellow = float3(0.68, 0.45, 0.026) * paintGrain;
    float3 redYellow = lerp(spaYellow, spaRed, isRedBar);
    float keyLine1 = (1.0 - smoothstep(0.04, 0.11 + fwidth(edgeM), abs(edgeM - 1.56)));
    float keyLine2 = (1.0 - smoothstep(0.04, 0.11 + fwidth(edgeM), abs(edgeM - 5.72)));
    float keyLine = saturate(keyLine1 + keyLine2) * 0.82;
    float3 painted = col;
    painted = lerp(painted, spaGreen, greenBand * 0.88);
    painted = lerp(painted, redYellow, stripeBand * 0.84);
    painted = lerp(painted, float3(0.58, 0.59, 0.56) * paintGrain, keyLine);
    col = lerp(col, painted, paintZone);
}
"""
        paint_rough_code = "float paintZone = smoothstep(0.15, 0.85, UV1.y) * (1.0 - smoothstep(5.4, 5.9, UV1.x));\n"
        paint_r_term = " - paintZone * 0.05"
    else:
        paint_r_term = ""

    gt = profile.gravel_tint
    dry_base = b.shader(
        -320,
        -260,
        f"{profile.mat_name} tarmac + Height-Lerp rims",
        f"""
float3 aspMix = lerp(Base1, Base2, 0.36);
float macroPatch = lerp(0.82, 1.16, Macro);
float3 aspCol = aspMix * macroPatch * lerp(0.84, 1.10, AspORM.r);
float3 col = aspCol * 0.80 * clamp(Tint / 0.070, 0.78, 1.18);
{spa_paint_code}
float3 gravCol = GravBase * float3({gt[0]:.3f}, {gt[1]:.3f}, {gt[2]:.3f});
col = lerp(col, gravCol * 0.88, Rim.y * {profile.gravel_blend:.3f});
col = lerp(col, SoilBase * {profile.soil_gain:.3f}, Rim.x * {profile.soil_blend:.3f});
col *= (1.0 - Rim.z);
return max(col, 0.0);
""",
        3,
        **base_inputs,
    )

    dry_rough = b.shader(
        -320,
        80,
        f"{profile.mat_name} roughness with mip compensation",
        f"""
float fw = length(fwidth(Pos.xy) * 0.01);
float nearFade = 1.0 - smoothstep(0.05, 0.42, fw);
float mipComp = (1.0 - nearFade) * 0.10;
{paint_rough_code}float r = clamp(0.80 + (AspORM.g - 0.76) * 0.42 + (Macro - 0.5) * 0.10{paint_r_term} + mipComp, {profile.rough_min:.3f}, 0.96);
r = lerp(r, {profile.soil_rough:.3f}, Rim.x * 0.80);
r = lerp(r, {profile.gravel_rough:.3f}, Rim.y * 0.45);
return r;
""",
        1,
        **rough_inputs,
    )

    dry_spec = b.shader(
        -320,
        220,
        f"{profile.mat_name} specular",
        f"""
float s = 0.36;
s = lerp(s, {profile.gravel_spec:.3f}, Rim.y * 0.85);
s = lerp(s, {profile.soil_spec:.3f}, Rim.x * 0.90);
return clamp(s, 0.14, 0.40);
""",
        1,
        Rim=runoff_rim,
    )

    dry_norm = b.shader(
        -320,
        380,
        f"{profile.mat_name} dual-scale normal",
        """
float fw = length(fwidth(Pos.xy) * 0.01);
float nearFade = 1.0 - smoothstep(0.05, 0.42, fw);
float midFade  = 1.0 - smoothstep(0.30, 1.75, fw);
float2 n2Rot = float2(0.851 * AspN2.x + 0.525 * AspN2.y, -0.525 * AspN2.x + 0.851 * AspN2.y);
float2 nAsp = AspN.xy * (1.06 * nearFade) + n2Rot * (0.52 * midFade);
float2 nSoil = SoilN.xy * (0.78 * nearFade + 0.28 * midFade);
return normalize(float3(lerp(nAsp, nSoil, Rim.x * 0.80), 1.0));
""",
        3,
        Pos=wpos,
        AspN=(r_norm1, "RGB"),
        AspN2=(r_norm2, "RGB"),
        SoilN=(r_soil_n, "RGB"),
        Rim=runoff_rim,
    )

    # Track 3.1 Wave 1: Blend live TrackWetnessField into runoff inner apron band (UV2.y in [0.02..0.98])
    # so puddles & wet sheen align seamlessly across the HalfW+2.07..3.0 m carriageway-to-runoff transition,
    # falling back cleanly to global M5 trackside wetness on outer runoff zones.
    uv2_r = b.node("TextureCoordinate", -1040, -640, coordinate_index=2)
    wet_tex_r = b.node(
        "TextureSampleParameter2D",
        -760,
        -640,
        texture=core.wetness_default,
        parameter_name="TrackWetnessField",
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
        sampler_source=FROM_ASSET,
    )
    assert EDIT.connect_material_expressions(uv2_r, "", wet_tex_r, "UVs")
    wet_mpc_g = b.node("CollectionParameter", -760, -480, collection=core.weather_mpc, parameter_name="GlobalWetness")
    wet_mpc_s = b.node("CollectionParameter", -760, -380, collection=core.weather_mpc, parameter_name="ShowroomMask")
    wet_mpc_r = b.node("CollectionParameter", -760, -180, collection=core.weather_mpc, parameter_name="RainIntensity")
    wet_mpc_t = b.node("CollectionParameter", -760, -80, collection=core.weather_mpc, parameter_name="WeatherTime")
    runoff_rip_tex = b.node(
        "TextureObjectParameter",
        -760,
        20,
        texture=core.rain_ripple_4ch,
        parameter_name="RainRipple4ChTex",
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
    )
    cpos_r = b.node("CameraPositionWS", -760, -280)

    runoff_wet_eval = b.shader(
        -40,
        -520,
        f"{profile.mat_name} Track 3.1 inner-band TrackWetnessField + global wetness",
        f"""
float outdoor = saturate(Showroom);
float gWet = saturate(GlobalWet) * outdoor;
float edgeBand = smoothstep(0.005, 0.06, UV2.y) * (1.0 - smoothstep(0.94, 0.995, UV2.y));
float fieldWet = saturate(WetTex.r) * outdoor;
float fieldPuddle = smoothstep({WET_PUDDLE_MASK_LO}, {WET_PUDDLE_MASK_HI}, saturate(WetTex.g) * outdoor) * edgeBand * (1.0 - max(Rim.x, Rim.y));
float effWet = max(gWet, fieldWet * edgeBand);
float camDistCm = length(WPos - CamPos);
float farFade = smoothstep({WET_PUDDLE_DIST_RAMP_START_CM}, {WET_PUDDLE_DIST_RAMP_END_CM}, camDistCm);
return float4(effWet, fieldPuddle, farFade, 1.0 - max(Rim.x, Rim.y));
""",
        4,
        UV2=uv2_r,
        WetTex=(wet_tex_r, "RGB"),
        GlobalWet=wet_mpc_g,
        Showroom=wet_mpc_s,
        Rim=runoff_rim,
        WPos=wpos,
        CamPos=cpos_r,
    )

    vnorm_r = b.node("VertexNormalWS", -760, -330)
    runoff_out_base = b.shader(
        260,
        -260,
        f"{profile.mat_name} Route B-v3 lightweight MSM_DEFAULT_LIT wet albedo aligned with carriageway (0 ClearCoat cost)",
        """
float3 col = DryB;
float w = WE.x;
float p = WE.y;
float tarmacMask = WE.w;
float darkT = lerp(0.46, 0.265, tarmacMask);
col *= lerp(1.0, darkT, w);
col *= lerp(1.0, 0.78, p);
return max(col, 0.0);
""",
        3,
        DryB=dry_base,
        WE=runoff_wet_eval,
    )
    runoff_out_rough = b.shader(
        260,
        80,
        f"{profile.mat_name} Route B-v3 single-lobe MSM_DEFAULT_LIT Fresnel roughness strictly < 0.18 Lumen HWRT cutoff",
        f"""
float w = WE.x;
float p = WE.y;
float farFade = WE.z;
float tarmacMask = WE.w;
// Keep lightweight MSM_DEFAULT_LIT (0 ClearCoat GBuffer cost!) and pull wet tarmac runoff strictly
// below r.Lumen.Reflections.RadianceCache.MinRoughness = 0.18 (0.105..0.155 Fresnel-coupled) so all
// 4 circuits eliminate the pale milky-grey runoff seam cleanly while soil/gravel rims stay matte (>= 0.48)!
float3 viewWS = normalize(CamPos - WPos);
float ndv = saturate(abs(dot(normalize(VNorm), viewWS)));
float grazing = pow(1.0 - ndv, 2.4);
float tarmacWetR = lerp(0.155, 0.105, grazing);
float wetFilmR = lerp(0.48, tarmacWetR, tarmacMask);
float wetR = lerp(DryR, wetFilmR, w);
float puddleR = lerp(0.068, {WET_PUDDLE_FAR_MIN_ROUGH}, farFade);
wetR = lerp(wetR, min(wetR, puddleR), p);
float farFloor = lerp(0.165, 0.36, farFade);
return clamp(max(wetR, lerp(0.0, farFloor, w * (1.0 - p) * farFade)), 0.055, 0.96);
""",
        1,
        DryR=dry_rough,
        WE=runoff_wet_eval,
        WPos=wpos,
        CamPos=cpos_r,
        VNorm=vnorm_r,
    )
    runoff_out_spec = b.shader(
        260,
        220,
        f"{profile.mat_name} Route B-v3 wet dielectric Fresnel specular boost on tarmac runoff",
        f"""
float w = WE.x;
float p = WE.y;
float tarmacMask = WE.w;
float wetSpecT = lerp({WET_ASPHALT_SPEC}, 0.56, tarmacMask);
float s = lerp(DryS, wetSpecT, w);
return clamp(lerp(s, 0.58, p), 0.14, 0.58);
""",
        1,
        DryS=dry_spec,
        WE=runoff_wet_eval,
    )
    runoff_out_norm = b.shader(
        260,
        380,
        f"{profile.mat_name} Contender A P1-2 wet puddle normal flattening + Lagarde 4-ch rain ripples",
        f"""
float w = WE.x;
float p = WE.y;
float tarmacMask = WE.w;
float3 nOut = normalize(lerp(DryN, float3(0.0, 0.0, 1.0), p * 0.72));
float camDistCm = length(WPos - CamPos);
float ripFade = (1.0 - smoothstep({WET_RIPPLE_FADE_START_CM}, {WET_RIPPLE_FADE_END_CM}, camDistCm)) * saturate(RainInt) * max(p, w * 0.30) * tarmacMask;
[branch]
if (ripFade > 0.03)
{{
    float2 wpM = WPos.xy * 0.01;
    float fwM = max(length(ddx(wpM)), length(ddy(wpM)) * 0.30);
    float aa = 1.0 - smoothstep(0.024, 0.095, fwM);
    float mipLvl = clamp(log2(max(fwM * 512.0, 1.0)) * 0.50, 0.0, 2.2);
    float eps = exp2(mipLvl) / 512.0;
    float4 ph = frac(Time * {WET_RIPPLE_SPEED_A} + float4(0.0, 0.25, 0.50, 0.75));
    float4 ww = smoothstep(0.0, 0.07, ph) * (1.0 - smoothstep(0.18, 0.44, ph));
    float2 uv = wpM * {WET_RIPPLE_TILE_A_SCALE};
    float4 s0 = Texture2DSampleLevel(RippleTex, RippleTexSampler, uv, mipLvl);
    float4 sx = Texture2DSampleLevel(RippleTex, RippleTexSampler, uv + float2(eps, 0.0), mipLvl);
    float4 sy = Texture2DSampleLevel(RippleTex, RippleTexSampler, uv + float2(0.0, eps), mipLvl);
    float2 gWS = float2(dot(sx - s0, ww), dot(sy - s0, ww)) * ({WET_RIPPLE_GRAD_GAIN_A} * ripFade * aa);
    float2 gTS = clamp(mul(Parameters.TangentToWorld, float3(-gWS.x, -gWS.y, 0.0)).xy, -{WET_RIPPLE_CLAMP}, {WET_RIPPLE_CLAMP});
    nOut = normalize(float3(nOut.xy + gTS, nOut.z));
}}
return nOut;
""",
        3,
        DryN=dry_norm,
        WE=runoff_wet_eval,
        WPos=wpos,
        CamPos=cpos_r,
        RainInt=wet_mpc_r,
        Time=wet_mpc_t,
        RippleTex=runoff_rip_tex,
    )
    b.output(runoff_out_base, "BASE_COLOR")
    b.output(runoff_out_rough, "ROUGHNESS")
    b.output(runoff_out_spec, "SPECULAR")
    b.output(runoff_out_norm, "NORMAL")
    save_material(mat)
    return mat


# ==============================================================================
# 4. Unified Non-Corduroy Domain-Warped Gravel Material Builder (ALL 4 Circuits!)
# ==============================================================================
def build_gravel_material(
    folder: str,
    profile: GravelProfile,
    tex: dict[str, u.Texture2D],
    core: CoreEngineAssets,
    *,
    default_gm_bounds: tuple[float, float, float, float] = (-200000.0, -200000.0, 1.0 / 400000.0, 1.0 / 400000.0),
) -> u.Material:
    """Builds a coarse, multi-scale, non-corduroy domain-warped FIA gravel trap material.

    Replaces the legacy periodic sine-wave corduroy harrow pattern with:
      - 3-scale non-harmonic stochastic pebble blend (1.65 m + 4.45 m @ 41.3 deg + 11.4 m @ 73.1 deg)
      - 2D domain-warped subtle irregular rake traces (organic patchiness, zero washboard stripes)
      - Scattered car excursion tire drag ruts with darker damp upturned sub-gravel
      - GroundMask Height-Lerp organic soil/verge borders + Rain v2 M5 wetness
    """
    mat = open_material(folder, profile.mat_name, nanite=profile.nanite, two_sided=profile.two_sided)
    b = MaterialGraphBuilder(mat, core)

    wpos = b.node("WorldPosition", -2160, 40)
    gm4 = b.sample_ground_mask(wpos, -1660, 740, default_bounds=default_gm_bounds)
    uv1 = None if profile.use_ground_mask_iso else b.node("TextureCoordinate", -2160, -240, coordinate_index=1)
    tint = b.node("VertexColor", -1240, -620) if profile.use_vertex_tint else None

    uv_gr1 = b.shader(-1700, -340, "Gravel 1.65m fine pebble UV", f"return Pos.xy * 0.01 / {GRAVEL_MICRO_TILE_M:.2f};", 2, Pos=wpos)
    uv_gr2 = b.shader(
        -1700,
        -180,
        "Gravel 4.45m rotated 41.3 deg mid cluster UV",
        f"float2 m = Pos.xy * 0.01; return float2(0.751 * m.x - 0.660 * m.y, 0.660 * m.x + 0.751 * m.y) / {GRAVEL_MID_TILE_M:.2f};",
        2,
        Pos=wpos,
    )
    uv_gr3 = b.shader(
        -1700,
        -20,
        "Gravel 11.4m rotated 73.1 deg macro tone UV",
        f"float2 m = Pos.xy * 0.01; return float2(0.291 * m.x - 0.957 * m.y, 0.957 * m.x + 0.291 * m.y) / {GRAVEL_MACRO_TILE_M:.2f};",
        2,
        Pos=wpos,
    )
    uv_grmacro = b.shader(-1700, 140, "Gravel 19m damp/warp macro UV", "return Pos.xy * 0.01 / 19.0;", 2, Pos=wpos)
    uv_grsoil = b.shader(-1700, 300, "Gravel border soil UV", "return Pos.xy * 0.01 / 2.15;", 2, Pos=wpos)

    t_grv_b = tex.get("Gravel_Base") or core.cc0_gravel_base
    t_grv_n = tex.get("Gravel_Normal") or core.cc0_gravel_norm
    t_grv_o = tex.get("Gravel_ORM") or core.cc0_gravel_orm
    assert t_grv_b and t_grv_n and t_grv_o, f"Missing gravel PBR maps for {profile.mat_name}"

    gr_base1 = b.tex_sample(t_grv_b, uv_gr1, -1340, -400, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    gr_norm1 = b.tex_sample(t_grv_n, uv_gr1, -1340, -240, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    gr_orm1 = b.tex_sample(t_grv_o, uv_gr1, -1340, -80, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    gr_base2 = b.tex_sample(t_grv_b, uv_gr2, -1340, 80, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    gr_norm2 = b.tex_sample(t_grv_n, uv_gr2, -1340, 240, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    gr_orm2 = b.tex_sample(t_grv_o, uv_gr2, -1340, 320, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    gr_base3 = b.tex_sample(t_grv_b, uv_gr3, -1340, 400, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    gr_macro = b.tex_sample(core.noise, uv_grmacro, -1340, 560, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
    gr_soil_b = b.tex_sample(tex["Soil_Base"], uv_grsoil, -1340, 720, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    gr_soil_n = b.tex_sample(tex["Soil_Normal"], uv_grsoil, -1340, 880, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    gr_soil_orm = b.tex_sample(tex["Soil_ORM"], uv_grsoil, -1340, 1040, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

    if profile.use_ground_mask_iso:
        coord_setup = """
float isoM         = GM.a * 32.0;
float barrierDistM = GM.g * 10.0;
float fwIso        = fwidth(isoM);
float edgeMargin   = smoothstep(0.45, 1.45, isoM) * smoothstep(0.35, 1.25, barrierDistM);
float rimZone      = 1.0 - smoothstep(0.05, 1.05, isoM);
"""
        field_inputs = dict(Pos=wpos, GM=gm4, GravORM=(gr_orm1, "RGB"), SoilORM=(gr_soil_orm, "RGB"), Macro=(gr_macro, "R"))
    else:
        coord_setup = """
float isoM         = UV1.x;
float trapFrac     = UV1.y;
float grassDistM   = GM.a * 32.0;
float barrierDistM = GM.g * 10.0;
float fwIso        = fwidth(isoM);
float edgeMargin   = smoothstep(0.45, 1.45, isoM) * (1.0 - smoothstep(0.86, 0.98, trapFrac)) * smoothstep(0.35, 1.25, barrierDistM);
float rimZone      = max(1.0 - smoothstep(0.05, 1.25, grassDistM), smoothstep(0.91, 0.995, trapFrac) * 0.72);
"""
        field_inputs = dict(Pos=wpos, UV1=uv1, GM=gm4, GravORM=(gr_orm1, "RGB"), SoilORM=(gr_soil_orm, "RGB"), Macro=(gr_macro, "R"))

    # float4(warpedRake [-1..1], rakeFade [0..1], soilBorder [0..1], excursionRut [0..1])
    gravel_field = b.shader(
        -760,
        440,
        f"{profile.mat_name} Track 1.0 non-corduroy domain-warped gravel + excursion ruts + Height-Lerp border",
        f"""
{coord_setup}
float2 wp = Pos.xy * 0.01;
// Multi-octave 2D domain warp breaks up parallel periodic corduroy waves into organic irregular rake traces!
float w1 = sin(wp.x * 0.23 + cos(wp.y * 0.19) * 1.8) * cos(wp.y * 0.27 - wp.x * 0.14);
float w2 = sin(wp.x * 0.71 - wp.y * 0.58 + Macro * 5.2) * 0.45;
float warpM = (w1 * 0.65 + w2 * 0.35 + (Macro - 0.5) * 0.85) * {GRAVEL_RAKE_WARP_M:.3f};
float phaseA = (isoM + warpM) * (6.2831853 / {GRAVEL_RAKE_PITCH_M:.3f});
float phaseB = (isoM * 1.47 - warpM * 0.82) * (6.2831853 / {GRAVEL_RAKE_PITCH_M:.3f});
// Patchy breakup so rake traces fade organically in disturbed/compacted zones
float rakePresence = smoothstep(0.22, 0.78, 0.5 + 0.5 * sin(wp.x * 0.11 + wp.y * 0.09 + Macro * 3.1));
float rakeFade = (1.0 - smoothstep(0.04, 0.20, fwIso)) * edgeMargin * (0.28 + 0.72 * rakePresence);
float warpedRake = (sin(phaseA) * 0.58 + sin(phaseB + 1.3) * 0.42) * (0.55 + 0.45 * GravORM.b);

// Subtle scattered car off-track excursion wheel ruts (irregular oblique tracks with damp upturned gravel)
float rutCoord = dot(wp, float2(0.86, 0.51)) * 0.14 + sin(dot(wp, float2(-0.51, 0.86)) * 0.08) * 1.6;
float rutCell = floor(rutCoord);
float rutHash = frac(sin(rutCell * 127.1 + 31.7) * 43758.5453);
float rutLocal = frac(rutCoord) - 0.5;
float pair = max(1.0 - smoothstep(0.015, 0.055, abs(rutLocal - 0.09)),
                 1.0 - smoothstep(0.015, 0.055, abs(rutLocal + 0.09)));
float rutMask = step(0.78, rutHash) * pair * smoothstep(0.30, 0.75, Macro) * edgeMargin * (1.0 - smoothstep(0.06, 0.32, fwIso));

float soilBorder = saturate((rimZone * 0.94 + (SoilORM.b - GravORM.b) * 0.55 - 0.30) / 0.24) * smoothstep(0.03, 0.22, rimZone);
return float4(warpedRake, rakeFade, soilBorder, rutMask);
""",
        4,
        **field_inputs,
    )

    # Per-circuit mineral hue balance on top of the shared 2K CC0 clean_pebbles base
    _regional_gravel_mult = {
        "M_SpaGravel": (0.86, 0.90, 0.98),       # Cool Ardennes slate/river-stone balance
        "M_SuzukaGravel": (0.90, 0.92, 0.94),    # Balanced Mie river gravel (prevents over-brightening)
        "M_MonzaGravel": (0.91, 0.93, 0.95),     # Pale Alpine dolomite gravel
    }.get(profile.mat_name, (1.0, 1.0, 1.0))
    gt = (
        profile.gravel_tint[0] * _regional_gravel_mult[0],
        profile.gravel_tint[1] * _regional_gravel_mult[1],
        profile.gravel_tint[2] * _regional_gravel_mult[2],
    )
    base_inputs = dict(
        Base1=(gr_base1, "RGB"),
        Base2=(gr_base2, "RGB"),
        Base3=(gr_base3, "RGB"),
        ORM=(gr_orm1, "RGB"),
        ORM2=(gr_orm2, "RGB"),
        Macro=(gr_macro, "R"),
        SoilBase=(gr_soil_b, "RGB"),
        Field=gravel_field,
    )
    if profile.use_vertex_tint and tint is not None:
        base_inputs["Tint"] = tint
        tint_line = "float3 tintNorm = clamp(Tint / 0.44, 0.68, 1.15);\n"
        tint_mul = " * tintNorm"
    else:
        tint_line = ""
        tint_mul = ""

    dry_base = b.shader(
        -320,
        -240,
        f"{profile.mat_name} Track 1.1 3-scale CC0 photogrammetry pebble trap albedo",
        f"""
// 3-scale stochastic non-harmonic pebble mix kills wallpaper & sand-dune patterns
float3 gMix = lerp(lerp(Base1, Base2, 0.42), Base3, 0.22) * float3({gt[0]:.3f}, {gt[1]:.3f}, {gt[2]:.3f});
{tint_line}float moisture = 0.85 + 0.26 * Macro;
// Dual-scale AO preserves pebble cavity depth across 20-50 m grazing angles
float dualAO = lerp(ORM.r, ORM2.r, 0.38);
float3 col = gMix{tint_mul} * moisture * lerp(0.68, 1.16, dualAO) * {profile.albedo_gain:.3f};
// Subtle pebble-dominant irregular rake shading (zero corduroy!)
col *= 1.0 + Field.x * Field.y * {profile.rake_shade_amp:.4f};
// Darkened damp upturned gravel along scattered off-track car excursion ruts
col *= 1.0 - Field.w * {GRAVEL_RUT_DEPTH_DARK:.3f};
// Height-Lerp organic soil/thatch rim border
col = lerp(col, SoilBase * {profile.soil_gain:.3f}, Field.z * {profile.soil_blend:.3f});
return max(col, 0.0);
""",
        3,
        **base_inputs,
    )

    if profile.use_vertex_tint:
        rough_p = b.node("ScalarParameter", -760, 120, parameter_name="Roughness", default_value=profile.rough_base)
        spec_p = b.node("ScalarParameter", -760, 220, parameter_name="Specular", default_value=profile.spec_val)
        dry_rough = b.shader(
            -320,
            80,
            f"{profile.mat_name} gravel roughness with distance Specular AA",
            f"""
float fwM = length(fwidth(Pos.xy) * 0.01);
float nearFade = 1.0 - smoothstep({GRAVEL_NEAR_FADE_LO:.2f}, {GRAVEL_NEAR_FADE_HI:.2f}, fwM);
float r = clamp(R + (ORM.g - 0.90) * 0.38 - (Macro - 0.5) * 0.08 - Field.w * 0.04 + (1.0 - nearFade) * {GRAVEL_SPEC_AA_FAR_ROUGH:.3f}, 0.82, 0.98);
return lerp(r, 0.92, Field.z * 0.75);
""",
            1,
            Pos=wpos,
            R=rough_p,
            ORM=(gr_orm1, "RGB"),
            Macro=(gr_macro, "R"),
            Field=gravel_field,
        )
        dry_spec = spec_p
    else:
        dry_rough = b.shader(
            -320,
            80,
            f"{profile.mat_name} gravel roughness with distance Specular AA",
            f"""
float fwM = length(fwidth(Pos.xy) * 0.01);
float nearFade = 1.0 - smoothstep({GRAVEL_NEAR_FADE_LO:.2f}, {GRAVEL_NEAR_FADE_HI:.2f}, fwM);
float r = clamp({profile.rough_base:.3f} + (ORM.g - 0.88) * 0.40 - (Macro - 0.5) * 0.08 - Field.w * 0.04 + (1.0 - nearFade) * {GRAVEL_SPEC_AA_FAR_ROUGH:.3f}, 0.78, 0.98);
return lerp(r, 0.90, Field.z * 0.75);
""",
            1,
            Pos=wpos,
            ORM=(gr_orm1, "RGB"),
            Macro=(gr_macro, "R"),
            Field=gravel_field,
        )
        dry_spec = b.node("Constant", -320, 220, r=profile.spec_val)

    dry_norm = b.shader(
        -320,
        380,
        f"{profile.mat_name} Track 1.1 dual-band CC0 pebble normal (20-50 m grazing relief + TSR anti-shimmer)",
        f"""
float fwM = length(fwidth(Pos.xy) * 0.01);
float nearFade = 1.0 - smoothstep({GRAVEL_NEAR_FADE_LO:.2f}, {GRAVEL_NEAR_FADE_HI:.2f}, fwM);
float midFade  = 1.0 - smoothstep({GRAVEL_MID_FADE_LO:.2f}, {GRAVEL_MID_FADE_HI:.2f}, fwM);
float2 n2Rot = float2(0.751 * N2.x + 0.660 * N2.y, -0.660 * N2.x + 0.751 * N2.y);
// Dual-band pebble normals keep 20-50 m grazing gravel crisp while fading cleanly beyond 65 m for TSR stability
float2 pebbleN = N1.xy * (1.26 * nearFade) + n2Rot * (0.84 * midFade);

float relief = (Field.x * {profile.rake_normal_relief:.3f} - Field.w * 1.15) * Field.y;
float3 a = ddx(Pos);
float3 b = ddy(Pos);
float3 surfN = normalize(cross(a, b));
float denom = max(0.25, length(cross(a, b)));
float3 slopeWS = (cross(b, surfN) * ddx(relief) + cross(surfN, a) * ddy(relief)) / denom;
float2 rakeN = -clamp(mul(Parameters.TangentToWorld, slopeWS).xy, -{GRAVEL_RAKE_NORMAL_CLAMP:.3f}, {GRAVEL_RAKE_NORMAL_CLAMP:.3f}) * Field.y;

float2 totalN = lerp(pebbleN + rakeN, SoilN.xy * 0.78 * nearFade, Field.z * 0.80);
return normalize(float3(totalN, 1.0));
""",
        3,
        Pos=wpos,
        N1=(gr_norm1, "RGB"),
        N2=(gr_norm2, "RGB"),
        SoilN=(gr_soil_n, "RGB"),
        Field=gravel_field,
    )

    b.output_wet_global_pbr(
        dry_base,
        dry_spec,
        dry_rough,
        dry_norm,
        min_rough=0.42,
        albedo_dark=0.58,
        wet_spec=0.32,
        sat_boost=1.12,
        grazing_sheen=0.025,
        far_min_rough=0.56,
    )
    save_material(mat)
    return mat


# ==============================================================================
# 5. Unified Biplanar Nanite Barrier & Structure Builder (Armco/TyreWall/Structure/Core)
# ==============================================================================
def build_biplanar_nanite_mat(
    folder: str,
    spec: BiplanarMatSpec,
    det_norm_tex: u.Texture2D,
    det_orm_tex: u.Texture2D,
    core: CoreEngineAssets,
) -> u.Material:
    m = open_material(folder, spec.mat_name, nanite=True, two_sided=False)
    b = MaterialGraphBuilder(m, core)

    tint = b.node("VertexColor", -1240, -520)
    uv0 = b.node("TextureCoordinate", -1800, -240)
    wpos = b.node("WorldPosition", -1800, 80)
    vnorm = b.node("VertexNormalWS", -1800, 280)

    uv_bi = b.shader(
        -1360,
        140,
        f"{spec.mat_name} biplanar near UV",
        f"""
float3 p = Pos * 0.01;
float3 an = abs(N);
float2 uv = (an.z >= an.x && an.z >= an.y) ? p.xy : ((an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z));
return uv / {spec.tile_m:.3f};
""",
        2,
        Pos=wpos,
        N=vnorm,
    )
    uv_bi_mid = b.shader(
        -1360,
        300,
        f"{spec.mat_name} biplanar mid-scale UV (alive past 15 m)",
        f"""
float3 p = Pos * 0.01;
float3 an = abs(N);
float2 uv = (an.z >= an.x && an.z >= an.y) ? p.xy : ((an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z));
return uv / {spec.tile_m * 2.55:.3f};
""",
        2,
        Pos=wpos,
        N=vnorm,
    )
    uv_grime = b.shader(
        -1360,
        -60,
        f"{spec.mat_name} rain-streak & splash UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float h = (an.y >= an.x) ? p.x : p.y;
return float2(h / 7.5, p.z / 6.5);
""",
        2,
        Pos=wpos,
        N=vnorm,
    )
    uv_scuff = b.shader(
        -1360,
        -240,
        f"{spec.mat_name} wall tyre-scuff & joint UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
return float2(UV0.x * 0.25 + horiz * 0.015, saturate(UV0.y));
""" if spec.use_uv0_height else """
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
return float2(horiz / 11.0, frac(p.z / 1.35));
""",
        2,
        UV0=uv0,
        Pos=wpos,
        N=vnorm,
    )

    det_n = b.tex_sample(det_norm_tex, uv_bi, -980, 120, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    det_n_mid = b.tex_sample(det_norm_tex, uv_bi_mid, -980, 300, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    det_orm = b.tex_sample(det_orm_tex, uv_bi, -980, 480, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    grime = b.tex_sample(core.grime_shared, uv_grime, -980, -60, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    scuff = b.tex_sample(core.scuff_shared, uv_scuff, -980, -240, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

    h_expr = "saturate(UV0.y)" if spec.use_uv0_height else "saturate(frac(Pos.z * 0.0025 + 0.15))"
    dry_base_expr = b.shader(
        -420,
        -220,
        f"{spec.mat_name} Track 1.0 weathered albedo (base moss/splash, rain streaks, tyre scuffs)",
        f"""
float3 baseCol = Tint;
float maxC = max(baseCol.r, max(baseCol.g, baseCol.b));
if (maxC > {spec.albedo_cap:.3f}) baseCol *= ({spec.albedo_cap:.3f} / maxC);

float fw = length(fwidth(Pos.xyz) * 0.01);
float detailVis = 1.0 - smoothstep(0.35, 2.25, fw);
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
float hNorm = {h_expr};

float microAO = lerp(1.0, lerp(0.76, 1.10, ORM.r), detailVis * 0.86);
float weather = (0.93 + 0.14 * (Grime.b - 0.5)) * microAO;
float3 col = baseCol * weather;

float jointMask = Scuff.g * isVert * {spec.joint_strength:.3f} * detailVis;
col *= (1.0 - 0.44 * jointMask);

// Lower base damp splash + subtle moss/grime transition along wall footings
float splash = (1.0 - smoothstep(0.06, 0.48, hNorm)) * isVert * (0.48 + 0.52 * Grime.g) * {spec.splash_strength:.3f};
col = lerp(col, col * float3(0.56, 0.54, 0.50), saturate(splash));
float baseMoss = (1.0 - smoothstep(0.02, 0.28, hNorm)) * isVert * smoothstep(0.36, 0.82, Grime.g * 0.65 + Grime.b * 0.35) * {spec.moss_strength:.3f};
col = lerp(col, col * float3(0.54, 0.66, 0.42) + float3(0.012, 0.018, 0.008), saturate(baseMoss));

// Vertical rain-streak grime under top edges & rooflines
float rain = Grime.r * isVert * (0.45 + 0.55 * smoothstep(0.35, 0.95, hNorm)) * {spec.rain_strength:.3f};
col = lerp(col, col * float3(0.60, 0.60, 0.57), saturate(rain));

// Racing-height (30..95 cm) dark rubber tyre wall-rub scuffs
float scuffBand = smoothstep(0.18, 0.30, hNorm) * (1.0 - smoothstep(0.74, 0.90, hNorm)) * isVert;
float scuffAmt = saturate(Scuff.r * scuffBand * {spec.scuff_strength:.3f});
col = lerp(col, float3(0.020, 0.020, 0.023), scuffAmt * 0.82);
return max(col, 0.0);
""",
        3,
        Tint=tint,
        UV0=uv0,
        Pos=wpos,
        N=vnorm,
        ORM=(det_orm, "RGB"),
        Grime=(grime, "RGB"),
        Scuff=(scuff, "RGB"),
    )

    dry_rough_expr = b.shader(
        -420,
        40,
        f"{spec.mat_name} weathered roughness",
        f"""
float fw = length(fwidth(Pos.xyz) * 0.01);
float detailVis = 1.0 - smoothstep(0.25, 1.85, fw);
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
float hNorm = {h_expr};
float scuffBand = smoothstep(0.18, 0.30, hNorm) * (1.0 - smoothstep(0.74, 0.90, hNorm)) * isVert;
float scuffAmt = saturate(Scuff.r * scuffBand * {spec.scuff_strength:.3f});
float r = {spec.base_rough:.3f} + (Grime.b - 0.5) * 0.14 + (ORM.g - {spec.base_rough:.3f}) * 0.52 * detailVis + Grime.r * isVert * 0.10;
r = lerp(r, 0.86, scuffAmt * 0.72);
return clamp(r, 0.18, 0.98);
""",
        1,
        UV0=uv0,
        Pos=wpos,
        N=vnorm,
        ORM=(det_orm, "RGB"),
        Grime=(grime, "RGB"),
        Scuff=(scuff, "RGB"),
    )

    b.output(
        b.shader(
            -420,
            200,
            f"{spec.mat_name} metallic",
            f"""
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
float scuffAmt = saturate(Scuff.r * isVert * {spec.scuff_strength:.3f});
return {spec.metallic:.3f} * (1.0 - scuffAmt * 0.85) * (1.0 - Grime.r * isVert * 0.30);
""",
            1,
            N=vnorm,
            Grime=(grime, "RGB"),
            Scuff=(scuff, "RGB"),
        ),
        "METALLIC",
    )

    dry_spec_expr = b.node("Constant", -420, 320, r=spec.specular)
    dry_norm_expr = b.shader(
        -420,
        460,
        f"{spec.mat_name} dual-scale biplanar normal (alive past 15 m)",
        f"""
float fw = length(fwidth(Pos.xyz) * 0.01);
float nearFade = 1.0 - smoothstep(0.08, 0.65, fw);
float midFade  = 1.0 - smoothstep(0.45, 2.40, fw);
float2 n = DetN.xy * ({spec.norm_strength:.3f} * nearFade) + DetNMid.xy * ({spec.norm_strength * 0.58:.3f} * midFade);
return normalize(float3(n, 1.0));
""",
        3,
        Pos=wpos,
        DetN=(det_n, "RGB"),
        DetNMid=(det_n_mid, "RGB"),
    )

    if spec.wet_profile == "armco":
        b.output_wet_global_pbr(
            dry_base_expr, dry_spec_expr, dry_rough_expr, dry_norm_expr,
            albedo_dark=0.76, sat_boost=1.05, min_rough=0.18, wet_spec=0.62,
            vertical_drips=True, drip_min_rough=0.18, drip_max_rough=0.26, far_min_rough=0.34,
        )
    elif spec.wet_profile == "tyre":
        apply_trackside_wetness(
            m, core.weather_mpc, dry_base_expr, dry_rough_expr,
            dry_spec=dry_spec_expr, dry_norm=dry_norm_expr,
            albedo_dark=0.65, sat_boost=1.04, wet_min_rough=0.22, wet_rough_scale=0.26,
            wet_spec=0.58, vertical_drips=True, drip_min_rough=0.20, drip_max_rough=0.26, far_min_rough=0.38,
        )
    else:
        b.output_wet_global_pbr(
            dry_base_expr, dry_spec_expr, dry_rough_expr, dry_norm_expr,
            albedo_dark=0.52, sat_boost=1.06, min_rough=0.34, wet_spec=0.56,
            vertical_drips=True, drip_min_rough=0.18, drip_max_rough=0.28, far_min_rough=0.40,
        )
    save_material(m)
    return m


# ==============================================================================
# 6. Unified Track Weathering Decal Material Builder (Silverstone / Suzuka / Monza)
# ==============================================================================
def build_weathering_material(
    folder: str,
    profile: WeatheringProfile,
    asp_orm_tex: u.Texture2D,
    grv_orm_tex: u.Texture2D,
    core: CoreEngineAssets,
) -> u.Material:
    mat = open_material(folder, profile.mat_name, translucent=True, two_sided=False)
    b = MaterialGraphBuilder(mat, core)

    uv0 = b.node("TextureCoordinate", -1680, -320, coordinate_index=0)
    uv1 = b.node("TextureCoordinate", -1680, -140, coordinate_index=1)
    vcol = b.node("VertexColor", -1680, -520)
    vcol4 = b.node("AppendVector", -1380, -520)
    assert EDIT.connect_material_expressions(vcol, "", vcol4, "A")
    assert EDIT.connect_material_expressions(vcol, "A", vcol4, "B")
    wpos = b.node("WorldPosition", -1680, 120)

    uv_asp = b.shader(-1380, 40, "Weathering asphalt ORM UV", "return Pos.xy * 0.01 * 0.62;", 2, Pos=wpos)
    uv_grv = b.shader(-1380, 220, "Weathering gravel ORM UV", "return Pos.xy * 0.01 * 0.58;", 2, Pos=wpos)
    asp_orm = b.tex_sample(asp_orm_tex, uv_asp, -1060, 40, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    grv_orm = b.tex_sample(grv_orm_tex, uv_grv, -1060, 220, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

    # Track 3.0 Wave 1: Authored 2K 4-quadrant decal atlas (Q0=skid, Q1=kerb scuff, Q2=gravel, Q3=pit oil)
    has_atlas = bool(core.weathering_atlas_base and core.weathering_atlas_norm and core.weathering_atlas_orm)
    atlas_uv = b.shader(
        -1380,
        400,
        "Track 3.0 4-quadrant weathering decal atlas UV",
        """
float k = UV1.x;
float2 local = saturate(UV0);
// Pad 1.5% inward from quadrant edges so bilinear mips never bleed across quadrants
local = local * 0.97 + 0.015;
float2 qOff = (k < 0.5) ? float2(0.0, 0.0)
            : ((k < 1.5) ? float2(0.5, 0.0)
            : ((k < 2.5) ? float2(0.0, 0.5) : float2(0.5, 0.5)));
return qOff + local * 0.5;
""",
        2,
        UV0=uv0,
        UV1=uv1,
    )
    if has_atlas:
        atl_b = b.tex_sample(core.weathering_atlas_base, atlas_uv, -1060, 380, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
        atl_n = b.tex_sample(core.weathering_atlas_norm, atlas_uv, -1060, 540, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
        atl_o = b.tex_sample(core.weathering_atlas_orm, atlas_uv, -1060, 700, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    else:
        atl_b = b.node("Constant3Vector", -1060, 380, constant=u.LinearColor(0.015, 0.015, 0.017, 1.0))
        atl_n = b.node("Constant3Vector", -1060, 540, constant=u.LinearColor(0.0, 0.0, 1.0, 1.0))
        atl_o = b.node("Constant3Vector", -1060, 700, constant=u.LinearColor(0.5, 0.6, 0.5, 1.0))

    glo = profile.gravel_dust_lo
    ghi = profile.gravel_dust_hi
    cw = profile.chevron_white
    alt_expr = (
        f"float isRedYellow = step(0.35, Tint.r); float3 altCol = lerp(float3({cw[0]:.3f}, {cw[1]:.3f}, {cw[2]:.3f}), float3(0.84, 0.58, 0.018), isRedYellow) * paintWear;"
        if profile.spa_red_yellow_alt
        else f"float3 altCol = float3({cw[0]:.3f}, {cw[1]:.3f}, {cw[2]:.3f}) * paintWear;"
    )
    atlas_flag = "1.0" if has_atlas else "0.0"
    weather_rgba = b.shader(
        -520,
        -240,
        f"{profile.mat_name} Track 3.0 2K authored atlas + procedural skidmarks, kerb scuffs, gravel trails, pit oil & FIA chevrons",
        f"""
float u = UV0.x;
float v = UV0.y;
float kind = UV1.x;
float param = UV1.y;
float3 col = Tint.rgb;
float alpha = 0.0;
float useAtl = {atlas_flag};

if (kind < 0.5)
{{
    float edgeFade = smoothstep(0.0, 0.16, u) * smoothstep(1.0, 0.72, u);
    float wobble = (AspORM.b - 0.5) * 0.055;
    float t1 = 1.0 - smoothstep(0.055, 0.138, abs(v - (0.28 + wobble)));
    float t2 = (1.0 - smoothstep(0.050, 0.128, abs(v - (0.72 - wobble * 0.8)))) * (0.56 + 0.44 * smoothstep(0.10, 0.44, u));
    float striation = 0.68 + 0.32 * sin((v * 58.0 + AspORM.r * 3.0) * 3.14159);
    float micro = 0.64 + 0.56 * AspORM.b;
    float procA = saturate(max(t1, t2) * edgeFade * striation * micro);
    float atlA = saturate(AtlORM.r * (0.72 + 0.42 * AspORM.b));
    alpha = lerp(procA, atlA, useAtl * 0.82) * Tint.a;
    col = lerp(float3(0.013, 0.013, 0.015), AtlBase.rgb * 0.95, useAtl * 0.70);
}}
else if (kind < 1.5)
{{
    float alongFade = smoothstep(0.0, 0.20, u) * smoothstep(1.0, 0.78, u);
    float acrossFade = smoothstep(0.04, 0.24, v) * smoothstep(0.98, 0.76, v);
    float diag = frac(u * max(param, 5.0) + v * 0.72 + (AspORM.b - 0.5) * 0.22);
    float band = (1.0 - smoothstep(0.08, 0.36, abs(diag - 0.5)));
    float scrub = smoothstep(0.26, 0.78, AspORM.r * 0.65 + AspORM.b * 0.55);
    float procA = saturate(alongFade * acrossFade * (0.36 + 0.64 * band) * scrub);
    float atlA = saturate(AtlORM.r * (0.65 + 0.50 * AspORM.r));
    alpha = lerp(procA, atlA, useAtl * 0.75) * Tint.a;
    col = lerp(float3(0.017, 0.017, 0.019), AtlBase.rgb, useAtl * 0.65);
}}
else if (kind < 2.5)
{{
    float alongFade = smoothstep(0.0, 0.12, u) * smoothstep(1.0, 0.22, u);
    float edgeTaper = 1.0 - smoothstep(0.08, 0.92, v + (GrvORM.b - 0.5) * 0.32);
    float streak = 0.55 + 0.45 * smoothstep(0.25, 0.78, GrvORM.r + 0.35 * (AspORM.b - 0.5));
    float pebbles = smoothstep(0.68, 0.92, GrvORM.b) * (1.0 - smoothstep(0.0, 0.72, v));
    float procA = saturate(alongFade * edgeTaper * streak + pebbles * alongFade * 0.55);
    float atlA = saturate(AtlORM.r * (0.78 + 0.35 * GrvORM.r));
    alpha = lerp(procA, atlA, useAtl * 0.80) * Tint.a;
    float3 baseTint = lerp(float3({glo[0]:.3f}, {glo[1]:.3f}, {glo[2]:.3f}), float3({ghi[0]:.3f}, {ghi[1]:.3f}, {ghi[2]:.3f}), saturate(pebbles + AtlORM.b * 0.45));
    col = baseTint * lerp(1.0, clamp(dot(AtlBase.rgb, float3(0.3, 0.59, 0.11)) / 0.24, 0.72, 1.32), useAtl);
}}
else if (kind < 3.5)
{{
    float2 q = (float2(u, v) - 0.5) * 2.0;
    float r2 = dot(q, q);
    float blob = 1.0 - smoothstep(0.18, 0.92, r2 + (AspORM.b - 0.5) * 0.38);
    float oil = 1.0 - smoothstep(0.04, 0.32, length(q * float2(1.4, 1.8) + float2(0.05, 0.0)));
    float procA = saturate((blob * 0.66 + oil * 0.56) * (0.65 + 0.55 * AspORM.r));
    float atlA = saturate(AtlORM.r * (0.76 + 0.42 * AspORM.r));
    alpha = lerp(procA, atlA, useAtl * 0.85) * Tint.a;
    col = lerp(lerp(float3(0.023, 0.023, 0.025), float3(0.011, 0.012, 0.014), oil), AtlBase.rgb, useAtl * 0.75);
}}
else
{{
    float repeatN = max(param, 6.0);
    float chevronCoord = u * repeatN + abs(v - 0.5) * {profile.chevron_v_angle:.2f};
    float bar = abs(frac(chevronCoord) - 0.5);
    float aa = clamp(fwidth(chevronCoord) * 1.15, 0.008, 0.22);
    float stripe = 1.0 - smoothstep(0.23 - aa, 0.23 + aa, bar);
    float frame = smoothstep({profile.chevron_u_fade_lo:.3f}, {profile.chevron_u_fade_hi:.3f}, u)
                * smoothstep({1.0 - profile.chevron_u_fade_lo:.3f}, {1.0 - profile.chevron_u_fade_hi:.3f}, u)
                * smoothstep(0.02, 0.06, v) * smoothstep(0.98, 0.94, v);
    float paintWear = 0.82 + 0.24 * AspORM.b;
    {alt_expr}
    col = lerp(altCol, Tint.rgb * paintWear, stripe);
    alpha = frame * (0.76 + 0.14 * AspORM.r) * Tint.a;
}}
return float4(max(col, 0.0), saturate(alpha));
""",
        4,
        UV0=uv0,
        UV1=uv1,
        Tint=vcol4,
        AspORM=(asp_orm, "RGB"),
        GrvORM=(grv_orm, "RGB"),
        AtlBase=(atl_b, "RGB") if has_atlas else atl_b,
        AtlORM=(atl_o, "RGB") if has_atlas else atl_o,
    )

    # Track 3.1 Wave 1: Wire TrackWetnessField (UV2) + GlobalWetness into Weathering decals so
    # skidmarks, kerb scuffs, gravel trails & pit oil get wet roughness, physical water Fresnel,
    # and realistic submersion opacity in standing puddles (eliminates dry-floating decals in HeavyRain!).
    wx_uv2 = b.node("TextureCoordinate", -1060, 860, coordinate_index=2)
    wx_wet_tex = b.node(
        "TextureSampleParameter2D",
        -760,
        860,
        texture=core.wetness_default,
        parameter_name="TrackWetnessField",
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
        sampler_source=FROM_ASSET,
    )
    assert EDIT.connect_material_expressions(wx_uv2, "", wx_wet_tex, "UVs")
    wx_mpc_wet = b.node("CollectionParameter", -520, 260, collection=core.weather_mpc, parameter_name="GlobalWetness")
    wx_mpc_show = b.node("CollectionParameter", -520, 380, collection=core.weather_mpc, parameter_name="ShowroomMask")
    wx_cpos = b.node("CameraPositionWS", -520, 500)

    wx_wet_eval = b.shader(
        -460, 860, "Track 3.1 Weathering TrackWetnessField + Puddle submersion evaluator",
        f"""
float outdoor = saturate(Showroom);
float fieldWet = saturate(WetTex.r) * outdoor;
float dryLine = saturate(WetTex.b);
float effWet = max(saturate(GlobalWet) * outdoor * 0.85, fieldWet * (1.0 - 0.55 * dryLine));
float puddleMask = smoothstep({WET_PUDDLE_MASK_LO}, {WET_PUDDLE_MASK_HI}, saturate(WetTex.g) * (1.0 - 0.85 * dryLine) * outdoor);
float camDistCm = length(WPos - CamPos);
float farFade = smoothstep({WET_PUDDLE_DIST_RAMP_START_CM}, {WET_PUDDLE_DIST_RAMP_END_CM}, camDistCm);
return float3(effWet, puddleMask, farFade);
""",
        3, WetTex=(wx_wet_tex, "RGB"), GlobalWet=wx_mpc_wet, Showroom=wx_mpc_show, WPos=wpos, CamPos=wx_cpos,
    )

    b.output(
        b.shader(
            -180, -240, "Weathering RGB with TrackWetnessField darkening & puddle submersion",
            "float3 c = RGBA.rgb * lerp(1.0, 0.56, WE.x); return c * lerp(1.0, 0.80, WE.y);",
            3, RGBA=weather_rgba, WE=wx_wet_eval,
        ),
        "BASE_COLOR",
    )
    b.output(
        b.shader(
            -180, -40, "Weathering Opacity with TrackWetnessField puddle submersion damping",
            "return RGBA.a * lerp(1.0, 0.68, WE.x) * lerp(1.0, 0.42, WE.y);",
            1, RGBA=weather_rgba, WE=wx_wet_eval,
        ),
        "OPACITY",
    )
    b.output(
        b.shader(
            -180, 140, "Weathering roughness (Track 3.1 wet film + puddle gloss + far floor)",
            f"""
float k = UV1.x;
float2 q = (UV0 - 0.5) * 2.0;
float oil = 1.0 - smoothstep(0.04, 0.38, length(q * float2(1.4, 1.8) + float2(0.05, 0.0)));
float pitR = lerp(0.68, 0.22, oil);
float baseR = (k < 0.5) ? {profile.skid_rough:.2f} : ((k < 1.5) ? {profile.kerb_scuff_rough:.2f} : ((k < 2.5) ? 0.92 : ((k < 3.5) ? pitR : 0.70)));
float useAtl = {atlas_flag} * step(k, 3.5);
float dryR = clamp(lerp(baseR, AtlORM.g, useAtl * 0.65), 0.18, 0.96);
float wetFilmR = lerp(0.18, {WET_PUDDLE_FAR_MIN_ROUGH}, WE.z);
float puddleR = lerp(0.088, {WET_PUDDLE_FAR_MIN_ROUGH}, WE.z);
float r = lerp(dryR, min(dryR, wetFilmR), WE.x);
return clamp(lerp(r, min(r, puddleR), WE.y), 0.075, 0.96);
""",
            1, UV0=uv0, UV1=uv1, AtlORM=(atl_o, "RGB") if has_atlas else atl_o, WE=wx_wet_eval,
        ),
        "ROUGHNESS",
    )
    b.output(
        b.shader(
            -180, 300, "Weathering specular (Track 3.1 physical water Fresnel in rain/puddles)",
            f"""
float k = UV1.x;
float2 q = (UV0 - 0.5) * 2.0;
float oil = 1.0 - smoothstep(0.04, 0.38, length(q * float2(1.4, 1.8) + float2(0.05, 0.0)));
float pitS = lerp(0.32, 0.56, oil);
float dryS = (k < 0.5) ? {profile.skid_spec:.2f} : ((k < 1.5) ? {profile.kerb_scuff_spec:.2f} : ((k < 2.5) ? 0.18 : ((k < 3.5) ? pitS : 0.40)));
float wetS = lerp(dryS, {WET_ASPHALT_SPEC}, WE.x);
return clamp(lerp(wetS, {WET_PUDDLE_SPEC}, WE.y), 0.14, 0.56);
""",
            1, UV0=uv0, UV1=uv1, WE=wx_wet_eval,
        ),
        "SPECULAR",
    )
    if has_atlas:
        b.output(
            b.shader(
                -180, 460, "Track 3.0 Weathering Atlas micro-normal relief (puddle-flattened)",
                """
float fw = length(fwidth(Pos.xy) * 0.01);
float vis = (1.0 - smoothstep(0.08, 0.55, fw)) * step(UV1.x, 3.5) * (1.0 - 0.72 * WE.y);
return normalize(float3(AtlN.xy * (0.72 * vis), 1.0));
""",
                3, Pos=wpos, UV1=uv1, AtlN=(atl_n, "RGB"), WE=wx_wet_eval,
            ),
            "NORMAL",
        )
    save_material(mat)
    return mat


def build_grid_paint_material(folder: str, core: CoreEngineAssets) -> u.Material:
    """Track 3.0/3.1: M_TrackGridPaint — Weathered FIA road-paint material for Sec 1 Trim
    (starting grid boxes & S/F chequered line) sampling 2K CC0 asphalt ORM/Normal + live
    TrackWetnessField (UV2) so starting grid boxes match wet road film & puddles seamlessly!
    """
    mat = open_material(folder, "M_TrackGridPaint", nanite=False, two_sided=False)
    b = MaterialGraphBuilder(mat, core)
    wpos = b.node("WorldPosition", -1680, 0)
    cpos = b.node("CameraPositionWS", -1680, 140)
    tint = b.node("VertexColor", -1680, -240)
    uv2 = b.node("TextureCoordinate", -1680, 320, coordinate_index=2)
    uv_g = b.shader(-1360, 40, "Grid paint world aggregate UV", "return Pos.xy * 0.01 * 0.58;", 2, Pos=wpos)
    t_orm = core.cc0_asphalt_orm or core.cc0_asphalt_coarse_orm or core.conc_shared_orm
    t_nrm = core.cc0_asphalt_norm or core.cc0_asphalt_coarse_norm or core.conc_shared_norm
    s_orm = b.tex_sample(t_orm, uv_g, -1040, 0, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    s_nrm = b.tex_sample(t_nrm, uv_g, -1040, 180, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)

    gp_wet_tex = b.node(
        "TextureSampleParameter2D",
        -1040,
        360,
        texture=core.wetness_default,
        parameter_name="TrackWetnessField",
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
        sampler_source=FROM_ASSET,
    )
    assert EDIT.connect_material_expressions(uv2, "", gp_wet_tex, "UVs")
    gp_mpc_wet = b.node("CollectionParameter", -1040, 520, collection=core.weather_mpc, parameter_name="GlobalWetness")
    gp_mpc_show = b.node("CollectionParameter", -1040, 620, collection=core.weather_mpc, parameter_name="ShowroomMask")
    gp_mpc_rain = b.node("CollectionParameter", -1040, 720, collection=core.weather_mpc, parameter_name="RainIntensity")
    gp_mpc_time = b.node("CollectionParameter", -1040, 820, collection=core.weather_mpc, parameter_name="WeatherTime")
    gp_rip_tex = b.node(
        "TextureObjectParameter",
        -1040,
        920,
        texture=core.rain_ripple_4ch,
        parameter_name="RainRipple4ChTex",
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
    )

    gp_wet_eval = b.shader(
        -680, 420, "Track 3.1 Grid paint TrackWetnessField + Puddle evaluator",
        f"""
float outdoor = saturate(Showroom);
float dryLine = saturate(WetTex.b);
float fieldWet = saturate(WetTex.r) * (1.0 - 0.55 * dryLine) * outdoor;
float effWet = max(saturate(GlobalWet) * outdoor * 0.85, fieldWet);
float puddleMask = smoothstep({WET_PUDDLE_MASK_LO}, {WET_PUDDLE_MASK_HI}, saturate(WetTex.g) * (1.0 - 0.85 * dryLine) * outdoor);
float camDistCm = length(WPos - CamPos);
float farFade = smoothstep({WET_PUDDLE_DIST_RAMP_START_CM}, {WET_PUDDLE_DIST_RAMP_END_CM}, camDistCm);
return float3(effWet, puddleMask, farFade);
""",
        3, WetTex=(gp_wet_tex, "RGB"), GlobalWet=gp_mpc_wet, Showroom=gp_mpc_show, WPos=wpos, CamPos=cpos,
    )

    dry_b = b.shader(
        -420, -180, "Weathered FIA grid paint over asphalt aggregate + wet darkening",
        """
float chip = smoothstep(0.62, 0.90, ORM.b) * 0.28;
float3 col = Tint * (0.88 + 0.20 * ORM.r);
col = lerp(col, float3(0.044, 0.045, 0.048), chip);
col *= lerp(1.0, 0.66, WE.x) * lerp(1.0, 0.84, WE.y);
return max(col, 0.0);
""",
        3, Tint=tint, ORM=(s_orm, "RGB"), WE=gp_wet_eval,
    )
    dry_r = b.shader(
        -420, 40, "Grid paint roughness (Track 3.1 TrackWetnessField + puddles + far floor)",
        f"""
float dryR = clamp(0.62 + (ORM.g - 0.66) * 0.28 + smoothstep(0.62, 0.90, ORM.b) * 0.08, 0.50, 0.86);
float wetFilmR = lerp(0.175, {WET_PUDDLE_FAR_MIN_ROUGH}, WE.z);
float puddleR = lerp(0.085, {WET_PUDDLE_FAR_MIN_ROUGH}, WE.z);
float r = lerp(dryR, wetFilmR, WE.x);
return clamp(lerp(r, puddleR, WE.y), 0.075, 0.94);
""",
        1, ORM=(s_orm, "RGB"), WE=gp_wet_eval,
    )
    dry_s = b.shader(
        -420, 180, "Grid paint wet dielectric Fresnel specular",
        f"float s = lerp(0.44, {WET_ASPHALT_SPEC}, WE.x); return clamp(lerp(s, {WET_PUDDLE_SPEC}, WE.y), 0.14, 0.46);",
        1, WE=gp_wet_eval,
    )
    dry_n = b.shader(
        -420, 320, "Contender A P1-2 Grid paint aggregate micro-normal + Lagarde rain ripples",
        f"""
float vis = (1.0 - smoothstep(0.06, 0.42, length(fwidth(Pos.xy) * 0.01))) * (1.0 - 0.72 * WE.y);
float3 nOut = normalize(float3(Nrm.xy * (0.52 * vis), 1.0));
float camDistCm = length(Pos - CamPos);
float ripFade = (1.0 - smoothstep({WET_RIPPLE_FADE_START_CM}, {WET_RIPPLE_FADE_END_CM}, camDistCm)) * saturate(RainInt) * max(WE.y, WE.x * 0.28);
[branch]
if (ripFade > 0.03)
{{
    float2 wpM = Pos.xy * 0.01;
    float fwM = max(length(ddx(wpM)), length(ddy(wpM)) * 0.30);
    float aa = 1.0 - smoothstep(0.024, 0.095, fwM);
    float mipLvl = clamp(log2(max(fwM * 512.0, 1.0)) * 0.50, 0.0, 2.2);
    float eps = exp2(mipLvl) / 512.0;
    float4 ph = frac(Time * {WET_RIPPLE_SPEED_A} + float4(0.0, 0.25, 0.50, 0.75));
    float4 ww = smoothstep(0.0, 0.07, ph) * (1.0 - smoothstep(0.18, 0.44, ph));
    float2 uv = wpM * {WET_RIPPLE_TILE_A_SCALE};
    float4 s0 = Texture2DSampleLevel(RippleTex, RippleTexSampler, uv, mipLvl);
    float4 sx = Texture2DSampleLevel(RippleTex, RippleTexSampler, uv + float2(eps, 0.0), mipLvl);
    float4 sy = Texture2DSampleLevel(RippleTex, RippleTexSampler, uv + float2(0.0, eps), mipLvl);
    float2 gWS = float2(dot(sx - s0, ww), dot(sy - s0, ww)) * ({WET_RIPPLE_GRAD_GAIN_A} * ripFade * aa);
    float2 gTS = clamp(mul(Parameters.TangentToWorld, float3(-gWS.x, -gWS.y, 0.0)).xy, -{WET_RIPPLE_CLAMP}, {WET_RIPPLE_CLAMP});
    nOut = normalize(float3(nOut.xy + gTS, nOut.z));
}}
return nOut;
""",
        3, Pos=wpos, CamPos=cpos, Nrm=(s_nrm, "RGB"), WE=gp_wet_eval, RainInt=gp_mpc_rain, Time=gp_mpc_time, RippleTex=gp_rip_tex,
    )
    b.output(dry_b, "BASE_COLOR")
    b.output(dry_r, "ROUGHNESS")
    b.output(dry_s, "SPECULAR")
    b.output(dry_n, "NORMAL")
    save_material(mat)
    return mat


# ==============================================================================
# 7. Upgraded Master Architectural Weathering & Ray-Box Interior Parallax Glazing
# ==============================================================================
def build_track_arch_weathered_material(folder: str, core: CoreEngineAssets) -> u.Material:
    """Track 1.0 M_TrackArchWeathered master (base splash, moss/grime, rain streaks, tyre scuffs, M5 wetness)."""
    mat = open_material(folder, "M_TrackArchWeathered", nanite=True, two_sided=False)
    b = MaterialGraphBuilder(mat, core)

    wpos_w = b.node("WorldPosition", -2160, 80)
    vnorm_w = b.node("VertexNormalWS", -2160, 280)
    lpos_w = b.node(
        "TransformPosition",
        -1900,
        480,
        transform_source_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_WORLD,
        transform_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_LOCAL,
    )
    assert EDIT.connect_material_expressions(wpos_w, "", lpos_w, "")
    irand_w = b.node("PerInstanceRandom", -1900, -480)

    p_col = b.node("VectorParameter", -1320, -640, parameter_name="BaseColor", default_value=u.LinearColor(0.48, 0.49, 0.48, 1.0))
    p_emis = b.node("VectorParameter", -720, 740, parameter_name="Emissive", default_value=u.LinearColor(0.0, 0.0, 0.0, 1.0))
    p_rough = b.node("ScalarParameter", -1320, -420, parameter_name="Roughness", default_value=0.74)
    p_metal = b.node("ScalarParameter", -720, 440, parameter_name="Metallic", default_value=0.0)
    p_spec = b.node("ScalarParameter", -720, 560, parameter_name="Specular", default_value=0.40)
    p_tile = b.node("ScalarParameter", -1900, 660, parameter_name="DetailTileM", default_value=2.80)
    p_nstr = b.node("ScalarParameter", -720, 280, parameter_name="NormalStrength", default_value=0.88)
    p_rbase = b.node("ScalarParameter", -1320, -300, parameter_name="DetailRoughBase", default_value=0.80)
    p_rain = b.node("ScalarParameter", -1320, -180, parameter_name="RainGrimeStrength", default_value=0.38)
    p_splash = b.node("ScalarParameter", -1320, -60, parameter_name="BaseSplashStrength", default_value=0.36)
    p_moss = b.node("ScalarParameter", -1320, 300, parameter_name="MossStrength", default_value=0.16)
    p_scuff_s = b.node("ScalarParameter", -1320, 60, parameter_name="TyreScuffStrength", default_value=0.0)
    p_basez = b.node("ScalarParameter", -1320, 180, parameter_name="BaseHeightZCm", default_value=0.0)
    p_cap = b.node("ScalarParameter", -1320, -520, parameter_name="AlbedoCap", default_value=0.60)

    uv_w_bi = b.shader(
        -1620, 120, "Arch biplanar 2K detail UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float2 uv = (an.z >= an.x && an.z >= an.y) ? p.xy : ((an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z));
return uv / max(TileM, 0.25);
""",
        2, Pos=wpos_w, N=vnorm_w, TileM=p_tile,
    )
    uv_w_mid = b.shader(
        -1620, 280, "Arch mid-scale detail UV (alive past 15m)",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float2 uv = (an.z >= an.x && an.z >= an.y) ? p.xy : ((an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z));
return uv / max(TileM * 2.65, 0.80);
""",
        2, Pos=wpos_w, N=vnorm_w, TileM=p_tile,
    )
    uv_w_grime = b.shader(
        -1620, 440, "Arch rain-streak & splash UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
return float2(horiz / 8.5, p.z / 7.5);
""",
        2, Pos=wpos_w, N=vnorm_w,
    )
    uv_w_scuff = b.shader(
        -1620, 600, "Arch racing-height tyre scuff UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
float hNorm = saturate((LP.z - BaseZ) / 120.0);
return float2(horiz / 11.0, hNorm);
""",
        2, Pos=wpos_w, N=vnorm_w, LP=lpos_w, BaseZ=p_basez,
    )

    w_det_n = b.node(
        "TextureSampleParameter2D", -1120, 240, texture=core.conc_shared_norm,
        parameter_name="DetailNormal", sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL, sampler_source=WRAP_SHARED,
    )
    assert EDIT.connect_material_expressions(uv_w_bi, "", w_det_n, "UVs")
    w_det_n_mid = b.node(
        "TextureSampleParameter2D", -1120, 420, texture=core.conc_shared_norm,
        parameter_name="DetailNormalMid", sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL, sampler_source=WRAP_SHARED,
    )
    assert EDIT.connect_material_expressions(uv_w_mid, "", w_det_n_mid, "UVs")
    w_det_orm = b.node(
        "TextureSampleParameter2D", -1120, 600, texture=core.conc_shared_orm,
        parameter_name="DetailORM", sampler_type=u.MaterialSamplerType.SAMPLERTYPE_MASKS, sampler_source=WRAP_SHARED,
    )
    assert EDIT.connect_material_expressions(uv_w_bi, "", w_det_orm, "UVs")

    w_grime = b.tex_sample(core.grime_shared, uv_w_grime, -1120, 780, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    w_scuff = b.tex_sample(core.scuff_shared, uv_w_scuff, -1120, 960, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

    w_masks = b.shader(
        -720, -180, "Compute architectural base weathering masks (splash, rain streaks, tyre scuffs, moss/roof)",
        """
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
float hAboveBaseCm = LP.z - BaseZ;
float splashBand = (1.0 - smoothstep(-8.0, 105.0, hAboveBaseCm)) * smoothstep(-320.0, -25.0, hAboveBaseCm);
float splash = saturate(splashBand * (0.62 + 0.55 * Grime.g) * max(SplashStr, 0.34));
float rain = saturate(Grime.r * isVert * (0.52 + 0.55 * smoothstep(65.0, 340.0, hAboveBaseCm)) * max(RainStr, 0.28));
float scuffBand = smoothstep(18.0, 34.0, hAboveBaseCm) * (1.0 - smoothstep(85.0, 108.0, hAboveBaseCm)) * isVert;
float scuff = saturate(Scuff.r * scuffBand * ScuffStr);
// Pack roof dust + base moss into channel w: positive = roof dust (top), negative = lower base moss
float topDust = smoothstep(0.65, 0.92, N.z) * (0.12 + 0.16 * Grime.b) * RainStr;
float baseMoss = (1.0 - smoothstep(-5.0, 68.0, hAboveBaseCm)) * smoothstep(-200.0, -10.0, hAboveBaseCm)
               * isVert * smoothstep(0.38, 0.84, Grime.g * 0.60 + Grime.b * 0.40) * MossStr;
return float4(splash, rain, scuff, topDust - baseMoss);
""",
        4, N=vnorm_w, LP=lpos_w, BaseZ=p_basez, Grime=(w_grime, "RGB"), Scuff=(w_scuff, "RGB"),
        SplashStr=p_splash, RainStr=p_rain, ScuffStr=p_scuff_s, MossStr=p_moss,
    )

    arch_dry_b = b.shader(
        -340, -340, "Track 1.0 weathered architectural albedo (calibrated <= 0.60 linear + base moss)",
        """
float cap = max(Cap, 0.15);
float3 col = Col;
float maxC = max(col.r, max(col.g, col.b));
if (maxC > cap) col *= (cap / maxC);

float fw = length(fwidth(Pos.xyz) * 0.01);
float detailVis = 1.0 - smoothstep(0.35, 2.20, fw);
float microAO = lerp(1.0, lerp(0.68, 1.12, ORM.r), detailVis * 0.92);
float macroTone = (0.90 + 0.20 * (Grime.b - 0.5)) * (0.94 + 0.12 * (Rand - 0.5));
col *= microAO * macroTone;

float3 splashCol = col * float3(0.48, 0.46, 0.43);
col = lerp(col, splashCol, Masks.x);
float3 grimeCol = col * float3(0.50, 0.50, 0.47);
col = lerp(col, grimeCol, Masks.y * 0.78);
float topDust = max(Masks.w, 0.0);
float baseMoss = saturate(-Masks.w);
col = lerp(col, col * 0.78 + float3(0.035, 0.033, 0.029), topDust * 0.55);
col = lerp(col, col * float3(0.52, 0.64, 0.40) + float3(0.010, 0.016, 0.007), baseMoss * 0.72);
col = lerp(col, float3(0.020, 0.020, 0.023), Masks.z * 0.82);
return max(col, 0.0);
""",
        3, Col=p_col, Cap=p_cap, Pos=wpos_w, ORM=(w_det_orm, "RGB"), Grime=(w_grime, "RGB"), Rand=irand_w, Masks=w_masks,
    )

    arch_dry_r = b.shader(
        -340, -40, "Weathered architectural roughness",
        """
float fw = length(fwidth(Pos.xyz) * 0.01);
float detailVis = 1.0 - smoothstep(0.25, 1.80, fw);
float r = BaseR + (ORM.g - RBase) * 0.55 * detailVis + (Grime.b - 0.5) * 0.16;
r = lerp(r, max(0.48, r - 0.10), Masks.x * 0.45);
r += Masks.y * 0.12 + max(Masks.w, 0.0) * 0.10 + saturate(-Masks.w) * 0.14;
r = lerp(r, 0.86, Masks.z * 0.75);
return clamp(r, 0.14, 0.98);
""",
        1, Pos=wpos_w, BaseR=p_rough, RBase=p_rbase, ORM=(w_det_orm, "RGB"), Grime=(w_grime, "RGB"), Masks=w_masks,
    )

    arch_dry_m = b.shader(
        -340, 140, "Weathered architectural metallic",
        "float dampReduce = 1.0 - saturate(Masks.x * 0.55 + Masks.y * 0.45 + Masks.z * 0.85); return saturate(M * dampReduce);",
        1, M=p_metal, Masks=w_masks,
    )
    b.output(arch_dry_m, "METALLIC")
    if core.venue_lighting_mpc is not None:
        p_dusk_boost = b.node("ScalarParameter", -720, 860, parameter_name="DuskEmissiveBoost", default_value=0.0)
        dusk_w = b.node("CollectionParameter", -720, 960, collection=core.venue_lighting_mpc, parameter_name="DuskEmissiveWeight")
        arch_emis = b.shader(
            -340, 760, "Track 3.0 Dusk-aware architectural emissive",
            "return BaseEmis * (1.0 + max(Boost, 0.0) * saturate(DuskW));",
            3, BaseEmis=p_emis, Boost=p_dusk_boost, DuskW=dusk_w,
        )
        b.output(arch_emis, "EMISSIVE_COLOR")
    else:
        b.output(p_emis, "EMISSIVE_COLOR")

    arch_dry_n = b.shader(
        -340, 320, "Dual-scale architectural normal (alive past 15 m)",
        """
float fw = length(fwidth(Pos.xyz) * 0.01);
float nearFade = 1.0 - smoothstep(0.08, 0.65, fw);
float midFade  = 1.0 - smoothstep(0.45, 2.45, fw);
float2 n = DetN.xy * (Str * 0.92 * nearFade) + DetNMid.xy * (Str * 0.56 * midFade);
return normalize(float3(n, 1.0));
""",
        3, Pos=wpos_w, DetN=(w_det_n, "RGB"), DetNMid=(w_det_n_mid, "RGB"), Str=p_nstr,
    )

    b.output_wet_global_pbr(
        arch_dry_b,
        p_spec,
        arch_dry_r,
        arch_dry_n,
        albedo_dark=0.52,
        sat_boost=1.06,
        min_rough=0.34,
        wet_spec=0.58,
        vertical_drips=True,
        drip_min_rough=0.18,
        drip_max_rough=0.28,
        far_min_rough=0.40,
        dynamic_arch_classify=True,
        dry_metallic=arch_dry_m,
    )
    save_material(mat)
    return mat


def build_track_glass_parallax_material(folder: str, core: CoreEngineAssets) -> u.Material:
    """Track 1.0 M_TrackGlassParallax — True Ray-Box Interior Mapping (distance-gated <= 120 m) + M5 rain sheen."""
    mat = open_material(folder, "M_TrackGlassParallax", nanite=True, two_sided=False)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_CLEAR_COAT)
    b = MaterialGraphBuilder(mat, core)

    wpos_g = b.node("WorldPosition", -1960, 0)
    cpos_g = b.node("CameraPositionWS", -1960, 120)
    vnorm_g = b.node("VertexNormalWS", -1960, 240)
    cam_g = b.node("CameraVectorWS", -1960, 400)
    g_tint = b.node("VectorParameter", -1420, -340, parameter_name="GlassTint", default_value=u.LinearColor(0.022, 0.038, 0.052, 1.0))
    g_int_col = b.node("VectorParameter", -1420, -140, parameter_name="InteriorColor", default_value=u.LinearColor(0.11, 0.10, 0.085, 1.0))
    g_lit = b.node("ScalarParameter", -1420, 60, parameter_name="InteriorLightScale", default_value=0.22)
    g_rough = b.node("ScalarParameter", -1420, 180, parameter_name="Roughness", default_value=0.07)
    g_depth = b.node("ScalarParameter", -1420, 300, parameter_name="InteriorDepthM", default_value=GLASS_DEFAULT_ROOM_DEPTH_M)

    uv_g_grime = b.shader(
        -1520, 440, "Glass rain grime UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float h = (an.y >= an.x) ? p.x : p.y;
return float2(h / 7.5, p.z / 6.5);
""",
        2, Pos=wpos_g, N=vnorm_g,
    )
    g_grime = b.tex_sample(core.grime_shared, uv_g_grime, -1160, 440, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

    # Analytical single-step Ray-Box Interior Mapping (~18 ALU, distance-gated at 120 m for zero distant shimmer!)
    glass_eval = b.shader(
        -660, -180, "Track 1.0 Analytical Ray-Box Interior Parallax + Tempered Glass Mullions",
        f"""
float3 p = Pos * 0.01;
float3 nW = normalize(N);
float3 an = abs(nW);
float horiz = (an.y >= an.x) ? p.x : p.y;
float vert = p.z;
float2 paneCoord = float2(horiz / {GLASS_PANE_WIDTH_M:.2f}, vert / {GLASS_PANE_HEIGHT_M:.2f});
float2 paneId = floor(paneCoord);
float2 paneUV = frac(paneCoord);
float paneHash  = frac(sin(dot(paneId, float2(127.1, 311.7))) * 43758.5453);
float paneHash2 = frac(sin(dot(paneId, float2(269.5, 183.3))) * 43758.5453);

// Aluminum curtain-wall mullions (anti-aliased with fwidth)
float2 edgeD = min(paneUV, 1.0 - paneUV);
float fw = length(fwidth(paneCoord));
float frameVis = 1.0 - smoothstep(0.18, 0.72, fw);
float mullion = (1.0 - smoothstep(0.018, 0.036, min(edgeD.x, edgeD.y))) * frameVis;

float3 viewDir = normalize(CamVec); // points from surface -> camera
float NdotV = saturate(dot(nW, viewDir));
float fresnel = pow(1.0 - NdotV, 3.2);

// Distance gate skips Ray-Box interior intersection past 120 m (zero cost & zero distant shimmer!)
float camDistCm = length(Pos - CamPos);
float parallaxVis = 1.0 - smoothstep({GLASS_PARALLAX_FADE_START_CM:.1f}, {GLASS_PARALLAX_FADE_END_CM:.1f}, camDistCm);

float3 intShade = IntCol * (0.42 + 0.36 * paneHash);
float emissiveLit = 0.0;

if (parallaxVis > 0.01)
{{
    // Build orthonormal facade basis (right U, up V, inward -N)
    float3 fRight = (an.y >= an.x) ? float3(1.0, 0.0, 0.0) : float3(0.0, 1.0, 0.0);
    float3 fUp = float3(0.0, 0.0, 1.0);
    float3 rayIn = -viewDir; // points into the room
    float rU = dot(rayIn, fRight);
    float rV = dot(rayIn, fUp);
    float rZ = max(dot(rayIn, -nW), 0.12);

    // Virtual room box in normalized cell space: u in [0,1], v in [0,1], depth d in [0, depthNorm]
    float depthNorm = clamp(RoomDepthM / {GLASS_PANE_HEIGHT_M:.2f}, 0.55, 2.50);
    float tBack = depthNorm / rZ;
    float tWallX = (rU > 1e-4) ? ((1.0 - paneUV.x) / rU) : ((rU < -1e-4) ? (-paneUV.x / rU) : 1e5);
    float tSlabY = (rV > 1e-4) ? ((1.0 - paneUV.y) / rV) : ((rV < -1e-4) ? (-paneUV.y / rV) : 1e5);
    float tHit = min(tBack, min(tWallX, tSlabY));
    float2 hitUV = saturate(paneUV + float2(rU, rV) * tHit);
    float hitDepth = saturate((rZ * tHit) / depthNorm);

    // Classify hit surface: back wall, ceiling slab (with recessed LED panels), floor slab, or side partitions
    bool isBack = (tBack <= tWallX && tBack <= tSlabY);
    bool isCeil = (!isBack && tSlabY <= tWallX && rV > 0.0);
    bool isFloor = (!isBack && tSlabY <= tWallX && rV <= 0.0);

    float3 roomTint = lerp(IntCol * float3(1.05, 0.98, 0.88), IntCol * float3(0.86, 0.96, 1.08), step(0.55, paneHash2));
    float depthAO = lerp(1.0, 0.42, hitDepth);
    float3 surfCol = roomTint * (0.58 + 0.42 * paneHash) * depthAO;

    if (isCeil)
    {{
        // Acoustic ceiling tiles + recessed warm/cool fluorescent race-control / VIP light panels
        float lightRect = smoothstep(0.18, 0.26, hitUV.x) * (1.0 - smoothstep(0.74, 0.82, hitUV.x))
                        * smoothstep(0.22, 0.34, hitDepth) * (1.0 - smoothstep(0.68, 0.80, hitDepth));
        float roomOn = step(0.28, paneHash2);
        surfCol *= 1.18;
        emissiveLit = lightRect * roomOn * LitScale * parallaxVis;
    }}
    else if (isFloor)
    {{
        // Slightly darker matte hospitality carpet / pit garage epoxy floor
        surfCol *= 0.62;
    }}
    else if (isBack)
    {{
        // Back wall structural pillar + subtle desk/monitor silhouette + horizontal blinds near top
        float deskSilhouette = 1.0 - smoothstep(0.32, 0.38, hitUV.y);
        float wallBands = 0.88 + 0.12 * sin(hitUV.x * 12.566);
        surfCol *= lerp(wallBands, 0.52, deskSilhouette * 0.65);
    }}
    else
    {{
        // Side concrete partition walls
        surfCol *= 0.82;
    }}
    // Upper venetian blind overhang near window top
    float blindDrop = step(0.74 + 0.20 * paneHash, paneUV.y);
    surfCol *= (1.0 - 0.35 * blindDrop);
    intShade = lerp(intShade, surfCol, parallaxVis);
}}

float3 glassBase = lerp(Tint + intShade * (1.0 - fresnel) * 0.56, Tint * 0.72, fresnel);
glassBase = lerp(glassBase, float3(0.025, 0.027, 0.032), mullion);
glassBase = lerp(glassBase, glassBase + float3(0.022, 0.021, 0.019), Grime.r * 0.28 * (1.0 - mullion));
float finalEmis = emissiveLit * (1.0 - fresnel) * (1.0 - mullion);
return float4(max(glassBase, 0.0), finalEmis);
""",
        4,
        Pos=wpos_g,
        CamPos=cpos_g,
        N=vnorm_g,
        CamVec=cam_g,
        Tint=g_tint,
        IntCol=g_int_col,
        LitScale=g_lit,
        RoomDepthM=g_depth,
        Grime=(g_grime, "RGB"),
    )

    b.output(b.shader(-260, -240, "Glass BaseColor", "return G.rgb;", 3, G=glass_eval), "BASE_COLOR")
    if core.venue_lighting_mpc is not None:
        g_dusk = b.node("CollectionParameter", -660, 120, collection=core.venue_lighting_mpc, parameter_name="DuskEmissiveWeight")
        b.output(
            b.shader(
                -260, -80, "Track 3.0 Dusk-aware Glass Interior Emissive",
                "return float3(1.04, 0.86, 0.62) * G.a * lerp(1.0, 2.5, saturate(DuskW));",
                3, G=glass_eval, DuskW=g_dusk,
            ),
            "EMISSIVE_COLOR",
        )
    else:
        b.output(b.shader(-260, -80, "Glass Interior Emissive", "return float3(1.0, 0.93, 0.80) * G.a;", 3, G=glass_eval), "EMISSIVE_COLOR")
    b.output(
        b.shader(
            -260, 80, "Per-pane tempered glass roughness",
            f"""
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
float2 paneId = floor(float2(horiz / {GLASS_PANE_WIDTH_M:.2f}, p.z / {GLASS_PANE_HEIGHT_M:.2f}));
float h = frac(sin(dot(paneId, float2(127.1, 311.7))) * 43758.5453);
return clamp(BaseR + (h - 0.5) * 0.045 + Grime.r * 0.14, 0.04, 0.36);
""",
            1, Pos=wpos_g, N=vnorm_g, BaseR=g_rough, Grime=(g_grime, "RGB"),
        ),
        "ROUGHNESS",
    )
    b.output(b.node("Constant", -260, 220, r=0.14), "METALLIC")
    b.output(b.node("Constant", -260, 320, r=0.86), "SPECULAR")
    b.output(b.node("Constant", -260, 420, r=0.92), "CUSTOM_DATA0")
    b.output(b.node("Constant", -260, 520, r=0.04), "CUSTOM_DATA1")
    b.output(
        b.shader(
            -260, 620, "Subtle per-pane tempered glass normal warp",
            f"""
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
float2 paneId = floor(float2(horiz / {GLASS_PANE_WIDTH_M:.2f}, p.z / {GLASS_PANE_HEIGHT_M:.2f}));
float hx = frac(sin(dot(paneId, float2(127.1, 311.7))) * 43758.5453) - 0.5;
float hy = frac(sin(dot(paneId, float2(269.5, 183.3))) * 43758.5453) - 0.5;
return normalize(float3(hx * 0.028, hy * 0.028, 1.0));
""",
            3, Pos=wpos_g, N=vnorm_g,
        ),
        "NORMAL",
    )
    save_material(mat)
    return mat


# ==============================================================================
# 8. Unified Circuit Terrain Builder (Spa / Suzuka / Monza)
# ==============================================================================
@dataclass
class TerrainProfile:
    mat_name: str
    has_rock_slope: bool
    biome_base_hlsl: str
    biome_rough_hlsl: str
    biome_spec_hlsl: str
    soil_gain_norm: float = 0.86
    grass_mid_norm: float = 0.72
    steep_lo: float = 0.14
    steep_hi: float = 0.38


def build_terrain_material(
    folder: str,
    profile: TerrainProfile,
    tex: dict[str, u.Texture2D],
    core: CoreEngineAssets,
) -> u.Material:
    mat = open_material(folder, profile.mat_name, nanite=True, two_sided=False)
    b = MaterialGraphBuilder(mat, core)

    wpos = b.node("WorldPosition", -2320, 40)
    vnorm = b.node("VertexNormalWS", -2320, 260)
    camvec = b.node("CameraVectorWS", -2320, 440)
    gm4 = b.sample_ground_mask(wpos, -1800, 860)

    uv_g1 = b.shader(-1840, -520, "Grass 3.1m micro UV", "return Pos.xy * 0.01 / 3.10;", 2, Pos=wpos)
    uv_g2 = b.shader(
        -1840, -360, "Grass 10.2m oblique macro UV (35 deg)",
        "float2 m = Pos.xy * 0.01; return float2(0.819 * m.x - 0.574 * m.y, 0.574 * m.x + 0.819 * m.y) / 10.20;",
        2, Pos=wpos,
    )
    uv_soil = b.shader(-1840, -160, "Soil 2.1m UV", "return Pos.xy * 0.01 / 2.10;", 2, Pos=wpos)
    uv_org = b.shader(-1840, 180, "Organic verge noise UV", "return Pos.xy * 0.01 / 7.5;", 2, Pos=wpos)

    use_cc0_grass = (
        core.cc0_grass_base is not None
        and core.cc0_grass_norm is not None
        and core.cc0_grass_orm is not None
    )
    t_grass_b = core.cc0_grass_base if use_cc0_grass else tex["Grass_Base"]
    t_grass_n = core.cc0_grass_norm if use_cc0_grass else tex["Grass_Normal"]
    t_grass_o = core.cc0_grass_orm if use_cc0_grass else tex["Grass_ORM"]

    g1_base_raw = b.tex_sample(t_grass_b, uv_g1, -1480, -680, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    g1_norm = b.tex_sample(t_grass_n, uv_g1, -1480, -520, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    g1_orm = b.tex_sample(t_grass_o, uv_g1, -1480, -360, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    g2_base_raw = b.tex_sample(t_grass_b, uv_g2, -1480, -200, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    g2_norm = b.tex_sample(t_grass_n, uv_g2, -1480, -40, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)

    # Preserve each circuit's authentic biome grass palette over shared 2K CC0 GrassParkland base
    _biome_grass_tint = {
        "M_SpaTerrain": (0.654, 0.748, 0.716),
        "M_SuzukaTerrain": (1.338, 1.095, 1.012),
        "M_MonzaTerrain": (1.003, 1.090, 0.904),
    }.get(profile.mat_name)
    if use_cc0_grass and _biome_grass_tint is not None:
        bt = _biome_grass_tint
        g1_base = b.shader(-1220, -680, f"{profile.mat_name} biome grass tint near",
                           f"return C * float3({bt[0]:.3f}, {bt[1]:.3f}, {bt[2]:.3f});", 3, C=(g1_base_raw, "RGB"))
        g2_base = b.shader(-1220, -200, f"{profile.mat_name} biome grass tint mid",
                           f"return C * float3({bt[0]:.3f}, {bt[1]:.3f}, {bt[2]:.3f});", 3, C=(g2_base_raw, "RGB"))
        g1_base_pin = g1_base
        g2_base_pin = g2_base
    else:
        g1_base_pin = (g1_base_raw, "RGB")
        g2_base_pin = (g2_base_raw, "RGB")

    soil_base = b.tex_sample(tex["Soil_Base"], uv_soil, -1480, 120, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    soil_norm = b.tex_sample(tex["Soil_Normal"], uv_soil, -1480, 280, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    soil_orm = b.tex_sample(tex["Soil_ORM"], uv_soil, -1480, 440, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    org_noise = b.tex_sample(core.noise, uv_org, -1480, 1080, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)

    weight_inputs = dict(GM=gm4, GrassORM=(g1_orm, "RGB"), SoilORM=(soil_orm, "RGB"), OrgNoise=(org_noise, "R"))
    base_inputs = dict(
        Pos=wpos, VNorm=vnorm, CamVec=camvec,
        Grass1=g1_base_pin, Grass2=g2_base_pin, GrassORM=(g1_orm, "RGB"),
        SoilBase=(soil_base, "RGB"), SoilORM=(soil_orm, "RGB"),
    )
    norm_inputs = dict(Pos=wpos, GrassN1=(g1_norm, "RGB"), GrassN2=(g2_norm, "RGB"), SoilN=(soil_norm, "RGB"))
    rough_inputs = dict(Pos=wpos, GrassORM=(g1_orm, "RGB"), SoilORM=(soil_orm, "RGB"))

    if profile.has_rock_slope:
        uv_rock = b.shader(
            -1840, 20, "Rock 4.2m biplanar UV",
            """
float3 p = Pos * 0.01;
float3 an = abs(N);
float2 uv = (an.z >= an.x && an.z >= an.y) ? p.xy : ((an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z));
return uv / 4.20;
""",
            2, Pos=wpos, N=vnorm,
        )
        t_rock_b = core.cc0_rock_base if core.cc0_rock_base is not None else tex["Rock_Base"]
        t_rock_n = core.cc0_rock_norm if core.cc0_rock_norm is not None else tex["Rock_Normal"]
        t_rock_o = core.cc0_rock_orm if core.cc0_rock_orm is not None else tex["Rock_ORM"]
        rock_base = b.tex_sample(t_rock_b, uv_rock, -1480, 600, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
        rock_norm = b.tex_sample(t_rock_n, uv_rock, -1480, 760, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
        rock_orm = b.tex_sample(t_rock_o, uv_rock, -1480, 920, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
        weight_inputs["N"] = vnorm
        weight_inputs["RockORM"] = (rock_orm, "RGB")
        base_inputs["RockBase"] = (rock_base, "RGB")
        base_inputs["RockORM"] = (rock_orm, "RGB")
        norm_inputs["RockN"] = (rock_norm, "RGB")
        rough_inputs["RockORM"] = (rock_orm, "RGB")
        rock_w_code = f"""
float hRock = RockORM.b;
float steep = smoothstep({profile.steep_lo:.2f}, {profile.steep_hi:.2f}, 1.0 - saturate(N.z));
float rockBlend = saturate((steep * 1.08 + (hRock - hGrass) * 0.48 - 0.30) / 0.26) * smoothstep(0.04, 0.22, steep);
"""
        rock_norm_code = """
float2 nRock = RockN.xy * (1.10 * nearFade + 0.58 * midFade);
n = lerp(n, nRock, W.z * 0.85);
"""
    else:
        rock_w_code = "float rockBlend = 0.0;\n"
        rock_norm_code = ""

    terrain_weights = b.shader(
        -920, 240, f"{profile.mat_name} GroundMask Height-Lerp weights",
        f"""
float borderM  = GM.r * 16.0;
float barrierM = GM.g * 10.0;
float gravelM  = GM.b * 12.0;

float organic = (OrgNoise - 0.5) * 0.22;
float borderWear  = 1.0 - smoothstep(0.25, 2.40, borderM);
float barrierWear = 1.0 - smoothstep(0.65, 3.10, barrierM);
float rawWear = max(borderWear * 0.92, barrierWear * 0.88);
float gravelProx = 1.0 - smoothstep(0.15, 2.30, gravelM);

float hGrass = GrassORM.b;
float hSoil  = SoilORM.b;
float soilBlend   = saturate((rawWear * 1.15 + (hSoil - hGrass) * 0.46 + organic - 0.18) / 0.24) * smoothstep(0.03, 0.20, rawWear);
float gravelBlend = saturate((gravelProx * 1.02 + (hSoil - hGrass) * 0.52 + organic - 0.22) / 0.22) * smoothstep(0.04, 0.22, gravelProx);
{rock_w_code}float nearMask = 1.0 - smoothstep(10.0, 16.0, borderM);
return float4(soilBlend, gravelBlend, rockBlend, nearMask);
""",
        4, **weight_inputs,
    )

    base_inputs["W"] = terrain_weights
    norm_inputs["W"] = terrain_weights
    rough_inputs["W"] = terrain_weights

    dry_base = b.shader(-420, -280, f"{profile.mat_name} biome albedo", profile.biome_base_hlsl, 3, **base_inputs)
    dry_norm = b.shader(
        -420, 120, f"{profile.mat_name} dual-scale near+mid normal",
        f"""
float fw = length(fwidth(Pos.xy) * 0.01);
float nearFade = 1.0 - smoothstep(0.08, 0.55, fw);
float midFade  = 1.0 - smoothstep(0.45, 2.20, fw);
float2 nMid = float2(0.819 * GrassN2.x + 0.574 * GrassN2.y, -0.574 * GrassN2.x + 0.819 * GrassN2.y);
float2 nGrass = GrassN1.xy * (0.85 * nearFade) + nMid * ({profile.grass_mid_norm:.2f} * midFade);
float2 nSoil  = SoilN.xy * ({profile.soil_gain_norm:.2f} * nearFade + 0.34 * midFade);
float2 n = lerp(nGrass, nSoil, max(W.x, W.y * 0.78));
{rock_norm_code}return normalize(float3(n, 1.0));
""",
        3, **norm_inputs,
    )
    dry_rough = b.shader(-420, 340, f"{profile.mat_name} biome roughness", profile.biome_rough_hlsl, 1, **rough_inputs)
    dry_spec = b.shader(-420, 520, f"{profile.mat_name} biome specular", profile.biome_spec_hlsl, 1, W=terrain_weights)

    b.output_wet_global_pbr(
        dry_base, dry_spec, dry_rough, dry_norm,
        min_rough=0.42, albedo_dark=0.68, wet_spec=0.26, sat_boost=1.16,
        grazing_sheen=0.045, far_min_rough=0.58,
    )
    save_material(mat)
    return mat


# ==============================================================================
# Visuals 3.0 Wave 2: Unified Silverstone M_Circuit Builder (Single TrackMaterialCore SSOT)
# ==============================================================================
def build_silverstone_circuit_material(
    folder: str,
    core: CoreEngineAssets,
    *,
    t_asphalt_base: u.Texture2D,
    t_asphalt_norm: u.Texture2D,
    t_asphalt_orm: u.Texture2D,
    t_astro_base: u.Texture2D,
    t_astro_norm: u.Texture2D,
    t_astro_orm: u.Texture2D,
    t_conc_norm: u.Texture2D,
) -> u.Material:
    """Unified Silverstone GP M_Circuit road + UV3 stretch-free kerb + astroturf + Wet PBR.

    Consolidates Silverstone tarmac/kerb shading directly inside TrackMaterialCore.py alongside
    Spa, Suzuka, and Monza so all 4 circuits share one maintainable wet-road + micro-topography core.
    """
    mat = open_material(folder, "M_Circuit")
    b = MaterialGraphBuilder(mat, core)

    def _grain(uv_in, y: int, along: float, across: float):
        coord = b.node("Multiply", -1160, y)
        scale = b.node("Constant2Vector", -1440, y + 65, r=along, g=across)
        assert EDIT.connect_material_expressions(uv_in, "", coord, "A")
        assert EDIT.connect_material_expressions(scale, "", coord, "B")
        tex = b.node(
            "TextureSample", -910, y, texture=core.noise,
            sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE,
            sampler_source=WRAP_SHARED,
        )
        assert EDIT.connect_material_expressions(coord, "", tex, "UVs")
        return tex, "R"

    uv = b.node("TextureCoordinate", -2250, -250, coordinate_index=0)
    line = b.node("TextureCoordinate", -930, -330, coordinate_index=1)
    uv3 = b.node("TextureCoordinate", -2250, 560, coordinate_index=3)
    paint = b.node("VertexColor", -910, -600)

    patch = b.shader(
        -1940, 400, "Silverstone 3000m periodic resurfacing and moisture",
        """
float2 p = UV * float2(0.16, 0.34);
p.y += 0.42 * sin(0.06283185 * UV.x);
float2 f = smoothstep(0., 1., frac(p));
float2 base = floor(p);
float2 x = frac((base.x + float2(0., 1.)) / 480.) * 480.;
float4 h = frac(x.xyxy * 0.1031 + (base.y + float4(0., 0., 1., 1.)) * 0.3179);
h *= h + 31.7;
h = frac(h * (h + 9.1));
float2 row = lerp(h.xz, h.yw, f.x);
float coarse = lerp(row.x, row.y, f.y);

float2 p2 = UV * float2(0.45, 0.78);
p2.y += 0.27 * cos(0.12566371 * UV.x);
float2 f2 = smoothstep(0., 1., frac(p2));
float2 b2 = floor(p2);
float2 x2 = frac((b2.x + float2(0., 1.)) / 1350.) * 1350.;
float4 h2 = frac(x2.xyxy * 0.1373 + (b2.y + float4(0., 0., 1., 1.)) * 0.2931);
h2 *= h2 + 27.3;
h2 = frac(h2 * (h2 + 11.7));
float2 r2 = lerp(h2.xz, h2.yw, f2.x);
return 0.62 * coarse + 0.38 * lerp(r2.x, r2.y, f2.y);
""",
        1, UV=uv,
    )
    aggregate = b.shader(-1710, -140, "Displaced grain", "return Road + float2(0.46, -0.34) * (Patch - 0.5);", 2, Road=uv, Patch=patch)
    uv_asp_micro = b.shader(-1460, -520, "2K Asphalt micro UV", "return UV * 0.55;", 2, UV=aggregate)
    uv_asp_mid = b.shader(
        -1460, -360, "2K Asphalt 5.88m oblique macro UV (37 deg)",
        "return float2(0.798 * UV.x - 0.602 * UV.y, 0.602 * UV.x + 0.798 * UV.y) * 0.170;",
        2, UV=aggregate,
    )
    uv_astro = b.shader(-1460, 120, "2K Astroturf UV", "return UV * 0.62;", 2, UV=uv)
    uv_kerb = b.shader(
        -1460, 560, "Track 1.0 Stretch-free UV3 3D arc-length Kerb concrete UV",
        f"float2 src = (abs(UV3.x) + abs(UV3.y) > 1e-4) ? UV3 : Road; return src * {KERB_CONCRETE_UV_SCALE:.3f};",
        2, Road=uv, UV3=uv3,
    )

    asp_base1 = b.tex_sample(t_asphalt_base, uv_asp_micro, -1140, -640, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    asp_norm1 = b.tex_sample(t_asphalt_norm, uv_asp_micro, -1140, -480, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    asp_norm2 = b.tex_sample(t_asphalt_norm, uv_asp_mid, -1140, -320, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    asp_orm1 = b.tex_sample(t_asphalt_orm, uv_asp_micro, -1140, -160, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

    astro_base = b.tex_sample(t_astro_base, uv_astro, -1140, 80, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    astro_norm = b.tex_sample(t_astro_norm, uv_astro, -1140, 240, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    astro_orm = b.tex_sample(t_astro_orm, uv_astro, -1140, 400, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    kerb_norm = b.tex_sample(t_conc_norm, uv_kerb, -1140, 580, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)

    streak = _grain(uv, 940, 0.026, 0.76)
    macro_coord = b.shader(-1440, 1180, "Macro tarmac wear", "return float2(0.14 * UV.x + 0.11 * UV.y, -0.09 * UV.x + 0.17 * UV.y);", 2, UV=aggregate)
    macro = _grain(macro_coord, 1180, 1.0, 1.0)

    rubber = b.shader(
        -550, 60, "Driven line groove, braking rubber, clustered marbles and kerb scrub",
        """
float s = Road.x;
float edge = abs(Road.y);
float wobble = 0.24 * (Patch - 0.5) + 0.06 * sin(s * 0.12566371);
float d = Lane.x + wobble;
float wheels = abs(abs(d) - 0.84);
float path = 1.0 - smoothstep(0.75, 2.65, abs(d) + 0.35 * (Streak - 0.5));
float tracks = 1.0 - smoothstep(0.06, 0.62, wheels);
float braking = saturate(Lane.y - 1.);
float polish = (0.21 * path + 0.16 * tracks) * (0.74 + 0.90 * saturate(Lane.y)) * (0.65 + 0.7 * Streak);
float brakeOffset = 0.22 * (Macro - 0.5) + 0.14 * sin(s * 0.0837758);
float w1 = abs(abs(d + brakeOffset) - 0.84);
float w2 = abs(abs(d - brakeOffset * 0.7 + 0.42) - 0.82);
float skidGate = smoothstep(0.24, 0.78, Lane.y) * smoothstep(0.32, 0.78, Streak + 0.35 * (Patch - 0.5));
float skid = (1.0 - smoothstep(0.055, 0.15, w1)) * skidGate * 0.48;
skid += (1.0 - smoothstep(0.06, 0.17, w2)) * skidGate * 0.26 * smoothstep(0.35, 0.8, Macro);
float drift = 0.11 * sin(s * 0.104719755) + 0.13 * (Patch - .5);
float locks = 1. - smoothstep(.085,.146, abs(abs(Lane.x + drift - .18) - .815));
locks += .64 * (1. - smoothstep(.074,.16, abs(abs(Lane.x - drift + .29) - .86)));
skid += braking * (.52 * locks + .17 * tracks) * smoothstep(.19,.62,Streak + .24 * Patch);
float apexKerb = smoothstep(7.25, 7.62, edge) * (1.0 - smoothstep(8.18, 8.68, edge));
float kerbScrub = apexKerb * saturate(Lane.y) * (0.51 * Streak + 0.47 * smoothstep(0.35, 0.86, Macro)) * (1. - smoothstep(2.4,5.,abs(Lane.x)));
float offLine = smoothstep(4.65, 7.35, edge) * (1.0 - smoothstep(7.45, 8.20, edge));
float debris = offLine * (0.20 + 0.42 * saturate(Lane.y)) * (0.35 * Streak + 0.48 * smoothstep(0.54, 0.88, AspH));
float flecks = smoothstep(0.70, 0.91, AspH + 0.26 * (Patch - 0.5) + 0.16 * (Macro - 0.5));
float marbles = saturate(flecks * offLine * (0.40 + 0.60 * saturate(Lane.y)) + debris * 0.68);
float groove = saturate(polish * 1.05 + skid * 0.75);
float totalWear = saturate(polish + skid + kerbScrub + .38 * debris);
return float4(totalWear, groove, marbles, saturate(kerbScrub));
""",
        4, Road=uv, Lane=line, Patch=patch, Streak=streak, AspH=(asp_orm1, "B"), Macro=macro,
    )

    ss_surface_fx = b.shader(
        -550, -240, "Silverstone Track 1.0 resurfacing slabs, tar snakes & timing-loop cuts",
        """
float edge = abs(Road.y);
float onRoad = 1.0 - smoothstep(7.30, 7.52, edge);
""" + _asphalt_patches_tar_hlsl(
            tar_strength=0.88,
            patch_strength=0.82,
            timing_strength=0.68,
            transverse_pitch_m=37.5,
            transverse_strength=0.45,
            repair_tint=(0.86, 0.875, 0.895),
        ) + """
return float4(patchMask, tarMask, timingMask, saturate(0.28 * seam + 0.32 * transverse));
""",
        4, Road=uv, AspORM=(asp_orm1, "RGB"), Patch=patch, Macro=macro,
    )

    circuit_dry_base = b.shader(
        -220, -420, "Silverstone unified tarmac (patches, tar snakes, timing loops, marbles), kerbs & astroturf",
        f"""
float edge = abs(Road.y);
float onRoad = 1.0 - smoothstep(7.30, 7.52, edge);
float isKerb = smoothstep(7.48, 7.54, edge) * (1.0 - smoothstep(8.50, 8.56, edge));
float isAstro = smoothstep(8.64, 8.70, edge) * (1.0 - smoothstep(9.44, 9.50, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float3 aspFactor = clamp(AspBase1 / 0.052, 0.62, 1.48);
float tarmacMod = (0.98 + 0.14 * (Macro - 0.5) + 0.14 * (Patch - 0.5) + 0.06 * (Streak - 0.5)) * lerp(0.84, 1.06, AspORM.r);
float kerbMod = (0.96 + 0.12 * (AspORM.r - 0.5) + 0.10 * (Macro - 0.5));
float3 grainCol = lerp(aspFactor * tarmacMod, float3(kerbMod, kerbMod, kerbMod), isKerb);

float crown = 1.03 - 0.075 * smoothstep(2.2, 7.3, edge);
float chipNoise = AspORM.b + 0.34 * (Macro - 0.5) + 0.28 * (Patch - 0.5) + 0.36 * Wear.x;
float whiteLineChip = smoothstep(0.54, 0.84, chipNoise) * smoothstep(7.28, 7.38, edge) * (1.0 - smoothstep(7.48, 7.56, edge));
float kerbChip = smoothstep(0.68, 0.90, chipNoise) * smoothstep(7.52, 7.66, edge) * (1.0 - smoothstep(8.46, 8.56, edge));
float3 binder = lerp(float3(.052,.052,.053), float3(.225,.214,.198), step(7.50, edge));

float apron = edge - 9.57;
float bars = abs(frac((Road.x + apron * 0.82) / 6.0) - 0.5);
float aa = clamp(fwidth(bars), 0.002, 0.2);
float hatch = (1.0 - smoothstep(0.135 - aa, 0.135 + aa, bars)) * smoothstep(0.85, 1.05, apron);
float3 escapeStripe = lerp(Tint, float3(0.42, 0.44, 0.41), hatch * (0.76 + 0.18 * (AspORM.b - 0.5)));
float isWhiteLine = smoothstep(7.28, 7.36, edge) * (1.0 - smoothstep(7.48, 7.54, edge));
escapeStripe *= lerp(1.0, 0.82, isWhiteLine);
float3 coat = lerp(escapeStripe, binder, saturate(whiteLineChip * 0.58 + kerbChip * 0.48));

float3 astroCol = AstroBase * (0.94 + 0.14 * (Macro - 0.5));
float outerDust = smoothstep(9.26, 9.54, edge) * (0.38 + 0.48 * Macro);
astroCol = lerp(astroCol, float3(0.088, 0.074, 0.052), outerDust * 0.48);

float fwX = fwidth(Road.x);
float ribPhase = frac(Road.x * {KERB_PRECAST_JOINT_FREQ:.2f});
float ribTrough = (1.0 - smoothstep(0.0, 0.10, ribPhase)) + smoothstep(0.90, 1.0, ribPhase);
float ribCrest = smoothstep(0.24, 0.33, ribPhase) * (1.0 - smoothstep(0.33, 0.48, ribPhase));
float ribFade = 1.0 - smoothstep(0.06, 0.40, fwX);
float lipCrease = (1.0 - smoothstep(0.0, 0.040, abs(edge - 7.505))) + 1.00 * (1.0 - smoothstep(0.0, 0.048, abs(edge - 8.525)));
float majorKey = abs(frac(Road.x * {KERB_MAJOR_JOINT_FREQ:.2f} + 0.5) - 0.5);
float majorGroove = (1.0 - smoothstep(0.0, 0.022 + fwX * 0.25, majorKey)) * (1.0 - smoothstep(0.01, 0.12, fwX));
float precastKey = abs(frac(Road.x * {KERB_PRECAST_JOINT_FREQ:.2f} + 0.5) - 0.5);
float precastGroove = (1.0 - smoothstep(0.0, 0.026 + fwX * 0.45, precastKey)) * (1.0 - smoothstep(0.012, 0.095, fwX)) * 0.46;
float groove = saturate(max(majorGroove, precastGroove));
coat *= 1.0 - saturate(0.38 * groove + 0.055 * ribTrough * ribFade + 0.24 * lipCrease) * isKerb;
coat *= 1.0 + 0.045 * ribCrest * ribFade * isKerb;

float drain = max(1.-smoothstep(.043,.067,abs(edge-8.60)),(1.-smoothstep(.042,.065,abs(edge-9.49))) * step(Tint.g,.3));
float slot = abs(frac(10.*Road.x)-.5);
float slat = lerp(1.-smoothstep(.15,.23,slot),.38,saturate(fwX*12.));
coat = lerp(coat, lerp(float3(.14,.15,.148),float3(.009,.009,.009),slat), drain * (1.-smoothstep(.05,.21,fwidth(edge))));

coat *= lerp(float3(1.0, 0.994, 0.986), float3(0.86, 0.875, 0.895), SFX.x);
coat *= (1.0 - {ASPHALT_TAR_SEAM_ALBEDO_DARK:.3f} * SFX.y) * (1.0 - {ASPHALT_TIMING_LOOP_DARK:.3f} * SFX.z);
float rubberDark = lerp(0.40, 0.54, onRoad);
float3 roadOut = coat * grainCol * crown * (1.01 - rubberDark * Wear.x) * (1.0 - SFX.w) * (1.0 - {ASPHALT_MARBLES_DARK:.3f} * Wear.z * onRoad);
return lerp(roadOut, astroCol, isAstro * (1.0 - drain));
""",
        3, Tint=paint, Road=uv, AspBase1=(asp_base1, "RGB"), AspORM=(asp_orm1, "RGB"),
        AstroBase=(astro_base, "RGB"), Patch=patch, Streak=streak, Wear=rubber, SFX=ss_surface_fx, Macro=macro,
    )

    circuit_dry_spec = b.shader(
        -220, 225, "Silverstone unified dielectric specular",
        f"""
float edge = abs(Road.y);
float isWhiteLine = smoothstep(7.28, 7.36, edge) * (1.0 - smoothstep(7.48, 7.54, edge));
float isKerb = smoothstep(7.46, 7.56, edge) * (1.0 - smoothstep(8.50, 8.60, edge));
float isAstro = smoothstep(8.64, 8.72, edge) * (1.0 - smoothstep(9.44, 9.52, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float drain = max(1.0 - smoothstep(0.043, 0.067, abs(edge - 8.60)),
                  (1.0 - smoothstep(0.042, 0.065, abs(edge - 9.49))) * step(Tint.g, 0.30));

float chipNoise = AspORM.b + 0.34 * (Macro - 0.5) + 0.28 * (Patch - 0.5) + 0.36 * Wear.x;
float whiteChip = smoothstep(0.54, 0.84, chipNoise) * isWhiteLine;
float kerbChip = smoothstep(0.68, 0.90, chipNoise) * isKerb;
float ribPhase = frac(Road.x * 1.5);
float ribCrest = smoothstep(0.18, 0.33, ribPhase) * (1.0 - smoothstep(0.33, 0.52, ribPhase));
float key = abs(frac(Road.x * 0.5 + 0.5) - 0.5);
float joint = (1.0 - smoothstep(0.0, 0.022, key)) * (1.0 - smoothstep(0.01, 0.12, fwidth(Road.x)));

float aspSpec = 0.32 + (Patch - 0.5) * 0.03 + (AspORM.r - 0.5) * 0.02;
aspSpec = lerp(aspSpec, 0.41, smoothstep(0.08, 0.90, Wear.y));
aspSpec = lerp(aspSpec, {ASPHALT_TAR_SEAM_SPEC_TARGET:.3f}, max(SFX.y, SFX.z * 0.65));
aspSpec = lerp(aspSpec, {ASPHALT_MARBLES_SPEC:.3f}, smoothstep(0.10, 0.78, Wear.z));
aspSpec = lerp(aspSpec, 0.42, isWhiteLine * (1.0 - whiteChip * 0.65));

float kerbSpec = 0.45 + 0.03 * ribCrest;
kerbSpec = lerp(kerbSpec, 0.28, kerbChip * 0.82);
kerbSpec = lerp(kerbSpec, 0.40, Wear.w * 0.55);
kerbSpec = lerp(kerbSpec, 0.24, joint * 0.80);

float s = lerp(aspSpec, kerbSpec, isKerb);
s = lerp(s, 0.16, isAstro * (1.0 - drain));
s = lerp(s, 0.42, drain * 0.75);
return clamp(s, 0.14, 0.52);
""",
        1, Tint=paint, Road=uv, AspORM=(asp_orm1, "RGB"), Patch=patch, Wear=rubber, SFX=ss_surface_fx, Macro=macro,
    )

    circuit_dry_rough = b.shader(
        -220, 65, "Silverstone unified roughness",
        f"""
float edge = abs(Road.y);
float isWhiteLine = smoothstep(7.28, 7.36, edge) * (1.0 - smoothstep(7.48, 7.54, edge));
float isKerb = smoothstep(7.46, 7.56, edge) * (1.0 - smoothstep(8.50, 8.60, edge));
float isAstro = smoothstep(8.64, 8.72, edge) * (1.0 - smoothstep(9.44, 9.52, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float drain = max(1.0 - smoothstep(0.043, 0.067, abs(edge - 8.60)),
                  (1.0 - smoothstep(0.042, 0.065, abs(edge - 9.49))) * step(Tint.g, 0.30));

float fw = fwidth(Road.x);
float nearFade = 1.0 - smoothstep(0.05, 0.36, fw);
float mipComp = (1.0 - nearFade) * 0.13;

float chipNoise = AspORM.b + 0.34 * (Macro - 0.5) + 0.28 * (Patch - 0.5) + 0.36 * Wear.x;
float whiteChip = smoothstep(0.54, 0.84, chipNoise) * isWhiteLine;
float kerbChip = smoothstep(0.68, 0.90, chipNoise) * isKerb;
float ribPhase = frac(Road.x * 1.5);
float ribCrest = smoothstep(0.18, 0.33, ribPhase) * (1.0 - smoothstep(0.33, 0.52, ribPhase));
float key = abs(frac(Road.x * 0.5 + 0.5) - 0.5);
float joint = (1.0 - smoothstep(0.0, 0.022, key)) * (1.0 - smoothstep(0.01, 0.12, fw));

float patchContrast = (Patch - 0.5) * 0.07 + (SFX.x - 0.35) * {ASPHALT_PATCH_ROUGH_DELTA:.4f};
float dryAspR = clamp(lerp(0.82, 0.88, smoothstep(2.4, 7.1, edge)) + (AspORM.g - 0.66) * 0.30 + patchContrast + (Macro - 0.5) * 0.04, 0.78, 0.93);
float grooveAmt = smoothstep(0.08, 0.90, Wear.y);
float grooveR = clamp(0.63 + (AspORM.g - 0.66) * 0.22 + (Macro - 0.5) * 0.04, 0.58, 0.70);
float aspR = lerp(dryAspR, grooveR, grooveAmt);
aspR = lerp(aspR, max(0.58, {ASPHALT_TAR_SEAM_ROUGH_TARGET:.3f}), max(SFX.y, SFX.z * 0.55) * nearFade);
aspR = lerp(aspR, clamp({ASPHALT_MARBLES_ROUGH:.3f} + (Macro - 0.5) * 0.04, 0.88, 0.93), smoothstep(0.10, 0.78, Wear.z));
aspR = clamp(aspR + mipComp, 0.58, 0.96);
aspR = lerp(aspR, clamp(0.64 + (Macro - 0.5) * 0.06 + mipComp * 0.55, 0.58, 0.78), isWhiteLine * (1.0 - whiteChip * 0.65));

float kerbR = 0.54 - 0.08 * ribCrest + (Macro - 0.5) * 0.06 + mipComp * 0.45;
kerbR = lerp(kerbR, 0.88, kerbChip * 0.85);
kerbR = lerp(kerbR, 0.66, Wear.w * 0.55);
kerbR = lerp(kerbR, 0.92, joint * 0.82);

float roadRough = clamp(lerp(aspR, kerbR, isKerb), 0.46, 0.95);
float astroRough = clamp(0.89 + (AstroORM.g - 0.79) * 0.55 + (Macro - 0.5) * 0.04 + (1.0 - nearFade) * 0.04, 0.84, 0.94);
float outR = lerp(roadRough, astroRough, isAstro * (1.0 - drain));
return lerp(outR, 0.58, drain * 0.75);
""",
        1, Tint=paint, Road=uv, AspORM=(asp_orm1, "RGB"), AstroORM=(astro_orm, "RGB"),
        Patch=patch, Wear=rubber, SFX=ss_surface_fx, Macro=macro,
    )

    circuit_dry_norm = b.shader(
        -220, 410, "Silverstone unified dual-scale asphalt normal, UV3 kerb & astroturf",
        f"""
float edge = abs(Road.y);
float isKerb = smoothstep(7.48, 7.56, edge) * (1.0 - smoothstep(8.50, 8.56, edge));
float isAstro = smoothstep(8.64, 8.70, edge) * (1.0 - smoothstep(9.44, 9.50, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float fw = fwidth(Road.x);
float nearFade = 1.0 - smoothstep(0.05, 0.36, fw);
float midFade  = 1.0 - smoothstep(0.28, 1.55, fw);

float2 nMid = float2(0.798 * AspNorm2.x + 0.602 * AspNorm2.y, -0.602 * AspNorm2.x + 0.798 * AspNorm2.y);
// Track 3.0 Wave 1: analytical normal relief on tar snakes, paver joints, timing cuts & milled patch lips
float defectHeight = SFX.y * 0.42 - SFX.w * 0.55 - SFX.z * 0.65 + SFX.x * 0.22;
float2 defectGrad = clamp(float2(ddx(defectHeight), ddy(defectHeight)) * 1.45, -0.16, 0.16) * nearFade;
float3 nAsp = float3(AspNorm.xy * (0.88 * nearFade) + nMid * (0.68 * midFade) + defectGrad, 1.0);

float joint = frac({KERB_MAJOR_JOINT_FREQ:.2f} * Road.x + 0.5) - 0.5;
float relief = sign(joint) * (1.0 - smoothstep(0.003, 0.023, abs(joint))) * isKerb;
float pJoint = frac({KERB_PRECAST_JOINT_FREQ:.2f} * Road.x + 0.5) - 0.5;
float pRelief = sign(pJoint) * (1.0 - smoothstep(0.004, 0.028, abs(pJoint))) * 0.42 * isKerb;
float ribPhase = frac(Road.x * {KERB_PRECAST_JOINT_FREQ:.2f});
float ribRamp = (1.0 - smoothstep(0.0, 0.33, ribPhase)) * 0.08 - smoothstep(0.33, 0.95, ribPhase) * 0.035;
float lipEdge = (1.0 - smoothstep(0.0, 0.05, abs(edge - 7.54))) * 0.18 - (1.0 - smoothstep(0.0, 0.06, abs(edge - 8.48))) * 0.18;
float kerbPersist = nearFade + 0.28 * midFade;
float3 nKerb = float3(
    KerbNorm.x * 0.54 * kerbPersist + (0.44 * relief + pRelief + ribRamp) * nearFade,
    KerbNorm.y * 0.54 * kerbPersist + lipEdge * sign(Road.y) * nearFade,
    1.0);
float3 nAstro = float3(AstroNorm.xy * (0.95 * nearFade + 0.25 * midFade), 1.0);

return normalize(lerp(lerp(nAsp, nKerb, isKerb), nAstro, isAstro));
""",
        3, Tint=paint, Road=uv, AspNorm=(asp_norm1, "RGB"), AspNorm2=(asp_norm2, "RGB"),
        KerbNorm=(kerb_norm, "RGB"), AstroNorm=(astro_norm, "RGB"), SFX=ss_surface_fx,
    )

    b.output_wet_road_pbr(
        circuit_dry_base, circuit_dry_spec, circuit_dry_rough, circuit_dry_norm,
        uv, paint, is_kerb_only=False, agg_height=(asp_orm1, "B"),
        astro_outer_lo=9.44, astro_outer_hi=9.50,
    )
    save_material(mat)
    return mat
