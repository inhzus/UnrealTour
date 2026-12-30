"""Author Silverstone GP & shared Track 1.0 master materials under /Game/Track/
via unified TrackMaterialCore (preserving 100% of Rain v2 Wave 1A M1 + M5 wetness & ripples):
  - M_Circuit             : Silverstone GP tarmac + patches/tar snakes/timing loops/marbles
                            + UV3 stretch-free kerb concrete + 0.667 m precast joints + astroturf
  - M_DebrisFence         : Anti-aliased woven diamond catch-fencing
  - M_Verge / M_VergeSkirt: Parkland grass, Height-Lerp soil/gravel & Voronoi outfield
  - M_Highlands / M_Schist / M_Formwork / M_Bark / M_Armco / M_SponsorBoard / M_Grove / M_InfieldPaving
  - M_TrackArchWeathered  : Unified architectural base weathering master (splash/moss/rain/scuffs/M5)
  - M_TrackGlassParallax  : Analytical Ray-Box Interior Parallax glazing (distance-gated <= 120 m)
  - M_TrackWeathering     : 5-class surface weathering & Silverstone FIA runoff chevrons

Run with UnrealEditor-Cmd -run=pythonscript -script=<abs>/Tools/Track/CreateTrackMaterials.py
"""

from __future__ import annotations

import sys
from pathlib import Path
import unreal as u

_TRACK_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TRACK_TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TRACK_TOOLS_DIR)

from Materials.TrackMaterialCore import (
    ASPHALT_MARBLES_DARK,
    ASPHALT_MARBLES_ROUGH,
    ASPHALT_MARBLES_SPEC,
    ASPHALT_PATCH_ROUGH_DELTA,
    ASPHALT_TAR_SEAM_ALBEDO_DARK,
    ASPHALT_TAR_SEAM_ROUGH_TARGET,
    ASPHALT_TAR_SEAM_SPEC_TARGET,
    ASPHALT_TIMING_LOOP_DARK,
    ASSETS,
    EDIT,
    KERB_CONCRETE_UV_SCALE,
    KERB_MAJOR_JOINT_FREQ,
    KERB_PRECAST_JOINT_FREQ,
    WRAP_SHARED,
    MaterialGraphBuilder,
    WeatheringProfile,
    _asphalt_patches_tar_hlsl,
    build_grid_paint_material,
    build_track_arch_weathered_material,
    build_track_glass_parallax_material,
    build_weathering_material,
    load_core_assets,
    open_material,
    save_material,
)
from TrackWetnessHelper import apply_trackside_wetness

folder = "/Game/Track"
pbr_folder = "/Game/Track/PBR"
core = load_core_assets(pbr_folder)
SILVERSTONE_GM_BOUNDS = (-70000.0, -90000.0, 1.0 / 230000.0, 1.0 / 180000.0)


def load_pbr(name: str) -> u.Texture2D:
    tex = ASSETS.load_asset(f"{pbr_folder}/{name}")
    assert tex, f"Missing PBR texture: {pbr_folder}/{name}"
    return tex


t_asphalt_base = load_pbr("T_PBR_AsphaltCoarse_Base")
t_asphalt_norm = load_pbr("T_PBR_AsphaltCoarse_Normal")
t_asphalt_orm = load_pbr("T_PBR_AsphaltCoarse_ORM")
t_asphalt_race_orm = load_pbr("T_PBR_AsphaltRace_ORM")

t_runoff_base = load_pbr("T_PBR_AsphaltRunoff_Base")
t_runoff_norm = load_pbr("T_PBR_AsphaltRunoff_Normal")
t_runoff_orm = load_pbr("T_PBR_AsphaltRunoff_ORM")

t_astro_base = load_pbr("T_PBR_Astroturf_Base")
t_astro_norm = load_pbr("T_PBR_Astroturf_Normal")
t_astro_orm = load_pbr("T_PBR_Astroturf_ORM")

t_conc_norm = load_pbr("T_PBR_ConcreteFormwork_Normal")
t_steel_norm = load_pbr("T_PBR_GalvanizedSteel_Normal")
t_steel_orm = load_pbr("T_PBR_GalvanizedSteel_ORM")
t_grime = load_pbr("T_PBR_GrimeRainStreaks")
t_scuff = load_pbr("T_PBR_TyreScuffDecal")
t_sponsor = load_pbr("T_PBR_SponsorBoardAtlas")

t_grass_base = load_pbr("T_PBR_GrassParkland_Base")
t_grass_norm = load_pbr("T_PBR_GrassParkland_Normal")
t_grass_orm = load_pbr("T_PBR_GrassParkland_ORM")

t_soil_base = load_pbr("T_PBR_SoilVerge_Base")
t_soil_norm = load_pbr("T_PBR_SoilVerge_Normal")
t_soil_orm = load_pbr("T_PBR_SoilVerge_ORM")

t_gravel_base = load_pbr("T_PBR_GravelSilverstone_Base")
t_gravel_norm = load_pbr("T_PBR_GravelSilverstone_Normal")
t_gravel_orm = load_pbr("T_PBR_GravelSilverstone_ORM")


def grain(b: MaterialGraphBuilder, uv, y: int, along: float, across: float):
    coord = b.node("Multiply", -1160, y)
    scale = b.node("Constant2Vector", -1440, y + 65, r=along, g=across)
    assert EDIT.connect_material_expressions(uv, "", coord, "A")
    assert EDIT.connect_material_expressions(scale, "", coord, "B")
    tex = b.node(
        "TextureSample", -910, y, texture=core.noise,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE,
        sampler_source=WRAP_SHARED,
    )
    assert EDIT.connect_material_expressions(coord, "", tex, "UVs")
    return tex, "R"


def variation(b: MaterialGraphBuilder, uv):
    return b.shader(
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


# ==============================================================================
# 1. M_Circuit — Silverstone GP Track 1.0 Road + UV3 Stretch-Free Kerb + Astroturf + M1 Wet PBR
# ==============================================================================
mat = open_material(folder, "M_Circuit")
b = MaterialGraphBuilder(mat, core)
uv = b.node("TextureCoordinate", -2250, -250, coordinate_index=0)
line = b.node("TextureCoordinate", -930, -330, coordinate_index=1)
uv3 = b.node("TextureCoordinate", -2250, 560, coordinate_index=3)
paint = b.node("VertexColor", -910, -600)
patch = variation(b, uv)
aggregate = b.shader(-1710, -140, "Displaced grain", "return Road + float2(0.46, -0.34) * (Patch - 0.5);", 2, Road=uv, Patch=patch)

uv_asp_micro = b.shader(-1460, -520, "2K Asphalt micro UV", "return UV * 0.55;", 2, UV=aggregate)
uv_asp_mid = b.shader(
    -1460, -360, "2K Asphalt 5.88m oblique macro UV (37 deg)",
    "return float2(0.798 * UV.x - 0.602 * UV.y, 0.602 * UV.x + 0.798 * UV.y) * 0.170;",
    2, UV=aggregate,
)
uv_astro = b.shader(-1460, 120, "2K Astroturf UV", "return UV * 0.62;", 2, UV=uv)
# Track 1.0 Kerb Slope UV Stretching Fix: sample kerb concrete on exact 3D arc-length UV3!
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

streak = grain(b, uv, 940, 0.026, 0.76)
macro_coord = b.shader(-1440, 1180, "Macro tarmac wear", "return float2(0.14 * UV.x + 0.11 * UV.y, -0.09 * UV.x + 0.17 * UV.y);", 2, UV=aggregate)
macro = grain(b, macro_coord, 1180, 1.0, 1.0)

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

# Shared CSE Track 1.0 asphalt surface realism pack: float4(patchMask, tarMask, timingMask, seamAndTransverse)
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
    -220, -420, "Silverstone Track 1.0 tarmac (patches, tar snakes, timing loops, marbles), kerbs & astroturf",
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

// Track 1.0: Synchronized 3-ribs-per-2m sawtooth kerb trough AO, 0.667 m precast mortar seams & 2 m joints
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

// Apply Track 1.0 resurfacing patches, tar snakes, timing-loop cuts & off-line marbles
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
    -220, 225, "Silverstone Track 1.0 dielectric specular (tarmac, tar snakes, groove, marbles, kerb & astroturf)",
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
    -220, 65, "Silverstone Track 1.0 roughness (resurfacing slabs, tar snakes, groove, chipped kerb & astroturf)",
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
    -220, 410, "Silverstone dual-scale asphalt normal, stretch-free UV3 kerb concrete & astroturf",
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


# ==============================================================================
# 2. M_DebrisFence
# ==============================================================================
mat = open_material(folder, "M_DebrisFence", masked=True)
b = MaterialGraphBuilder(mat, core)
uv = b.node("TextureCoordinate", -740, 160)
b.output(b.shader(-300, -240, "Galvanized steel wire tint", "return Tint * 1.45 + float3(0.055, 0.062, 0.068);", 3, Tint=b.node("VertexColor", -620, -240)), "BASE_COLOR")
b.output(b.node("Constant", -260, -80, r=0.48), "ROUGHNESS")
b.output(b.node("Constant", -260, 40, r=0.52), "METALLIC")
b.output(
    b.shader(
        -320, 220, "Anti-aliased woven diamond mesh",
        """
float2 netUV = float2(Net.x, min(Net.y, 2.38) + max(Net.y - 2.38, 0.) * 0.66);
float2 q = float2(netUV.x + netUV.y, netUV.x - netUV.y) / 0.145;
float2 wire = abs(frac(q + 0.5) - 0.5);
float2 span = fwidth(q);
float2 halfW = clamp(0.044 + span * 0.22, 0.044, 0.14);
float2 fade = 1.0 - smoothstep(0.32, 0.88, span);
float2 m = (1.0 - smoothstep(halfW - 0.015, halfW + 0.015, wire)) * fade;
return max(m.x, m.y);
""",
        1, Net=uv,
    ),
    "OPACITY_MASK",
)
save_material(mat)


# ==============================================================================
# 3. M_Verge — Northamptonshire Parkland Turf + GroundMask Height-Lerp + Voronoi Outfield
# ==============================================================================
mat = open_material(folder, "M_Verge")
b = MaterialGraphBuilder(mat, core)
uv = b.node("TextureCoordinate", -2350, -320)
uv1 = b.node("TextureCoordinate", -2350, -120, coordinate_index=1)
tint = b.node("VertexColor", -2350, -520)
wpos = b.node("WorldPosition", -2350, 120)
vnorm = b.node("VertexNormalWS", -2350, 280)
camvec = b.node("CameraVectorWS", -2350, 440)
gm4 = b.sample_ground_mask(wpos, -1820, 620, default_bounds=SILVERSTONE_GM_BOUNDS)

uv_g1 = b.shader(-1860, -520, "2K Grass micro UV", "return UV * 0.28;", 2, UV=uv)
uv_g2 = b.shader(-1860, -360, "2K Grass oblique mid/macro UV (37 deg)", "return float2(0.076 * UV.x - 0.057 * UV.y, 0.057 * UV.x + 0.076 * UV.y);", 2, UV=uv)
uv_soil = b.shader(-1860, -140, "2K Soil UV", "return UV * 0.45;", 2, UV=uv)

g1_base = b.tex_sample(t_grass_base, uv_g1, -1520, -680, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
g1_norm = b.tex_sample(t_grass_norm, uv_g1, -1520, -520, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
g1_orm = b.tex_sample(t_grass_orm, uv_g1, -1520, -360, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
g1_orm4 = b.node("AppendVector", -1260, -360)
assert EDIT.connect_material_expressions(g1_orm, "", g1_orm4, "A")
assert EDIT.connect_material_expressions(g1_orm, "A", g1_orm4, "B")
g2_base = b.tex_sample(t_grass_base, uv_g2, -1520, -200, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
g2_norm = b.tex_sample(t_grass_norm, uv_g2, -1520, -40, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)

soil_base = b.tex_sample(t_soil_base, uv_soil, -1520, 120, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
soil_norm = b.tex_sample(t_soil_norm, uv_soil, -1520, 280, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
soil_orm = b.tex_sample(t_soil_orm, uv_soil, -1520, 440, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

verge_weights = b.shader(
    -940, 260, "Pixel-level GroundMask Height-Lerp weights",
    """
float turfMask = smoothstep(0.18, 0.82, saturate(Mask.x));
float borderM  = GM.r * 16.0;
float barrierM = GM.g * 10.0;
float gravelM  = GM.b * 12.0;
float skirtDirt = saturate(Mask.y);
float borderWear  = max(1.0 - smoothstep(0.12, 1.45, borderM), skirtDirt * 0.92);
float barrierWear = 1.0 - smoothstep(0.15, 1.85, barrierM);
float rawWear = max(borderWear * 0.90, barrierWear * 0.82);
float gravelProximity = 1.0 - smoothstep(0.08, 1.75, gravelM);
float hGrass = GrassORM.b;
float bleedMask = GrassORM.a;
float hSoil = SoilORM.b;
float soilBlend = saturate((rawWear * 1.12 + (hSoil - hGrass) * 0.50 - 0.24) / 0.24) * smoothstep(0.04, 0.22, rawWear);
float gravelBlend = saturate((gravelProximity * 0.98 + (bleedMask - 0.45) * 0.55 + (hSoil - hGrass) * 0.35 - 0.26) / 0.22) * smoothstep(0.05, 0.24, gravelProximity);
soilBlend = max(soilBlend, smoothstep(0.22, 0.82, skirtDirt * (0.78 + 0.45 * hSoil)));
float stripe = smoothstep(-0.62, 0.62, sin(dot(UV, float2(0.89, 0.456)) * 0.5712));
return float4(soilBlend, gravelBlend, stripe, turfMask);
""",
    4, UV=uv, Mask=uv1, GM=gm4, GrassORM=g1_orm4, SoilORM=(soil_orm, "RGB"),
)

verge_dry_base = b.shader(
    -420, -280, "Parkland grass, Height-Lerp soil/gravel, grazing fuzz & Voronoi outfield",
    """
struct LandNoise {
    float H21(float2 p) { p = frac(p * float2(127.1, 311.7)); p += dot(p, p + 34.7); return frac(p.x * p.y); }
    float2 H22(float2 p) {
        float3 a = frac(p.xyx * float3(123.34, 234.34, 345.65)); a += dot(a, a + 34.45);
        return frac(float2(a.x * a.y, a.y * a.z));
    }
    float VN(float2 p) {
        float2 i = floor(p), f = frac(p); f = f * f * (3. - 2. * f);
        float a = H21(i), b = H21(i + float2(1., 0.)), c = H21(i + float2(0., 1.)), d = H21(i + float2(1., 1.));
        return lerp(lerp(a, b, f.x), lerp(c, d, f.x), f.y);
    }
    float FBM(float2 p) { return 0.55 * VN(p) + 0.28 * VN(p * 2.03 + 13.1) + 0.17 * VN(p * 4.07 + 5.3); }
};
LandNoise n;
float soilBlend = W.x, gravelBlend = W.y, stripe = W.z, turfMask = W.w;
float hillFactor = saturate(-Mask.y);
float3 gMix = lerp(Grass1, Grass2, 0.38) * float3(1.06, 1.24, 1.00);
float macroPatch = n.FBM(UV * 0.022 + 4.1);
float medClump = n.VN(UV * 0.14 + 13.7);
float dryPatch = smoothstep(0.48, 0.84, n.VN(UV * 0.012 + 21.3));
gMix *= lerp(0.80, 1.22, macroPatch) * lerp(0.90, 1.12, medClump) * lerp(0.82, 1.12, GrassORM.r);
gMix = lerp(gMix, gMix * float3(1.22, 1.06, 0.80), dryPatch * 0.32);
gMix *= 1.0 + (stripe - 0.5) * 0.170 * (1.0 - soilBlend * 0.85);
gMix *= lerp(float3(1.0, 1.0, 1.0), Tint / max(float3(0.112, 0.183, 0.055), 0.001), 0.14);
float ndotv = saturate(dot(normalize(VNorm), normalize(CamVec)));
gMix += pow(1.0 - ndotv, 3.8) * 0.036 * float3(0.125, 0.138, 0.044) * (1.0 - soilBlend * 0.85) * (0.78 + 0.44 * stripe);
float3 soilCol = SoilBase * lerp(0.76, 1.08, SoilORM.r) * 0.80;
float3 gravCol = SoilBase * float3(1.50, 1.54, 1.60) * lerp(0.82, 1.12, SoilORM.b);
float3 nearCol = lerp(lerp(gMix, soilCol, soilBlend), gravCol, gravelBlend * 0.86);
float3 outCol = nearCol;
if (turfMask < 0.995) {
    float2 warp = (float2(n.FBM(UV * 0.0028 + 4.7), n.FBM(UV * 0.0028 + 29.3)) - 0.5) * 165.0;
    float2 q = (UV + warp) / 235.0;
    float2 ip = floor(q), fp = frac(q);
    float d1 = 8.0, d2 = 8.0;
    float2 bestCell = ip;
    for (int oy = -1; oy <= 1; ++oy) {
        for (int ox = -1; ox <= 1; ++ox) {
            float2 g = float2(ox, oy);
            float2 diff = g + (0.14 + 0.72 * n.H22(ip + g)) - fp;
            float d = dot(diff, diff);
            if (d < d1) { d2 = d1; d1 = d; bestCell = ip + g; }
            else if (d < d2) { d2 = d; }
        }
    }
    float borderDist = (sqrt(d2) - sqrt(d1)) * 235.0;
    float r1 = n.H21(bestCell + 3.7), r2 = n.H21(bestCell * 1.7 + 9.2), r3 = n.H21(bestCell + 21.3);
    float3 field = (r1 < 0.34) ? float3(0.072, 0.098, 0.038)
                 : ((r1 < 0.62) ? float3(0.058, 0.084, 0.033)
                 : ((r1 < 0.78) ? float3(0.098, 0.114, 0.048)
                 : ((r1 < 0.90) ? float3(0.138, 0.128, 0.068) : float3(0.108, 0.096, 0.056))));
    field *= (0.88 + 0.24 * r3);
    float rowAngle = r2 * 6.2831853;
    field *= 1.0 + 0.032 * sin(dot(UV, float2(cos(rowAngle), sin(rowAngle))) * 0.42) * lerp(0.20, 1.0, smoothstep(0.68, 0.88, r1));
    field *= clamp(lerp(1.0, dot(Grass2, float3(0.3, 0.59, 0.11)) / 0.068, 0.44), 0.74, 1.26);
    field *= 0.86 + 0.28 * n.VN(UV * 0.011 + r3 * 19.0);
    float hn = n.VN(UV * 0.11 + 17.0);
    float hedge = 1.0 - smoothstep(1.5, 11.0, borderDist + (hn - 0.5) * 6.0);
    field = lerp(field, lerp(float3(0.034, 0.054, 0.022), float3(0.060, 0.080, 0.034), hn), hedge * 0.46);
    float hillWood = smoothstep(0.30, 0.78, n.VN(UV * 0.0065 + 7.1));
    field = lerp(field, lerp(float3(0.060, 0.086, 0.038), float3(0.036, 0.058, 0.028), hillWood), hillFactor * 0.62);
    outCol = lerp(field, nearCol, turfMask);
}
return max(outCol, 0.0);
""",
    3, UV=uv, Tint=tint, Mask=uv1, W=verge_weights, VNorm=vnorm, CamVec=camvec,
    Grass1=(g1_base, "RGB"), Grass2=(g2_base, "RGB"), GrassORM=g1_orm4,
    SoilBase=(soil_base, "RGB"), SoilORM=(soil_orm, "RGB"),
)

verge_dry_norm = b.shader(
    -420, 120, "Dual-scale near+mid turf & soil normal",
    """
float fw = length(fwidth(UV));
float nearFade = 1.0 - smoothstep(0.08, 0.55, fw);
float midFade  = 1.0 - smoothstep(0.45, 2.20, fw);
float2 nMid = float2(0.80 * GrassN2.x + 0.60 * GrassN2.y, -0.60 * GrassN2.x + 0.80 * GrassN2.y);
float2 nGrass = GrassN1.xy * (0.85 * nearFade) + nMid * (0.72 * midFade);
float2 nSoil  = SoilN.xy * (0.85 * nearFade + 0.34 * midFade);
return normalize(float3(lerp(nGrass, nSoil, max(W.x, W.y * 0.85)) * lerp(0.55, 1.00, W.w), 1.0));
""",
    3, UV=uv, W=verge_weights, GrassN1=(g1_norm, "RGB"), GrassN2=(g2_norm, "RGB"), SoilN=(soil_norm, "RGB"),
)
verge_dry_rough = b.shader(
    -420, 340, "Matte fibrous verge roughness with mower-stripe shift",
    """
float stripeRough = (W.z - 0.5) * -0.130 * (1.0 - W.x * 0.85);
float grassR = clamp(0.90 + (GrassORM.g - 0.90) * 0.65 + stripeRough, 0.84, 0.96);
float soilR  = clamp(0.89 + (SoilORM.g - 0.88) * 0.45, 0.82, 0.96);
return lerp(0.94, lerp(grassR, soilR, max(W.x, W.y)), W.w);
""",
    1, W=verge_weights, GrassORM=g1_orm4, SoilORM=(soil_orm, "RGB"),
)
verge_dry_spec = b.shader(-420, 520, "Matte dielectric verge specular", "return lerp(0.11, lerp(0.115, 0.128, max(W.x, W.y)), W.w);", 1, W=verge_weights)
b.output_wet_global_pbr(
    verge_dry_base, verge_dry_spec, verge_dry_rough, verge_dry_norm,
    min_rough=0.42, albedo_dark=0.68, wet_spec=0.26, sat_boost=1.16, grazing_sheen=0.045, far_min_rough=0.58,
)
save_material(mat)


# ==============================================================================
# 4. M_VergeSkirt
# ==============================================================================
mat = open_material(folder, "M_VergeSkirt", translucent=True)
b = MaterialGraphBuilder(mat, core)
wpos_sk = b.node("WorldPosition", -2100, 40)
vcol_sk = b.node("VertexColor", -2100, -320)
vcol_sk4 = b.node("AppendVector", -1840, -320)
assert EDIT.connect_material_expressions(vcol_sk, "", vcol_sk4, "A")
assert EDIT.connect_material_expressions(vcol_sk, "A", vcol_sk4, "B")
uv1_sk = b.node("TextureCoordinate", -2100, -140, coordinate_index=1)

uv_sk_soil = b.shader(-1740, -120, "Skirt Soil UV", "return Pos.xy * 0.01 * 0.48;", 2, Pos=wpos_sk)
uv_sk_grav = b.shader(-1740, 40, "Skirt Gravel UV", "return Pos.xy * 0.01 * 0.52;", 2, Pos=wpos_sk)
uv_sk_grass = b.shader(-1740, 200, "Skirt Grass Bleed UV", "return Pos.xy * 0.01 * 0.30;", 2, Pos=wpos_sk)

sk_soil_b = b.tex_sample(t_soil_base, uv_sk_soil, -1400, -240, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
sk_soil_n = b.tex_sample(t_soil_norm, uv_sk_soil, -1400, -80, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
sk_soil_orm = b.tex_sample(t_soil_orm, uv_sk_soil, -1400, 80, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
sk_grav_b = b.tex_sample(t_gravel_base, uv_sk_grav, -1400, 240, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
sk_grav_n = b.tex_sample(t_gravel_norm, uv_sk_grav, -1400, 400, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
sk_grav_orm = b.tex_sample(t_gravel_orm, uv_sk_grav, -1400, 560, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
sk_grass_orm = b.tex_sample(t_grass_orm, uv_sk_grass, -1400, 720, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
sk_grass_orm4 = b.node("AppendVector", -1140, 720)
assert EDIT.connect_material_expressions(sk_grass_orm, "", sk_grass_orm4, "A")
assert EDIT.connect_material_expressions(sk_grass_orm, "A", sk_grass_orm4, "B")

skirt_rgba = b.shader(
    -560, -120, "Feathered gravel-dust & soil transition skirt RGBA",
    """
float feather = saturate(VCol.a);
float isGravel = saturate(UV1.x);
float organic = (lerp(SoilORM.b, GravORM.b, isGravel) - 0.5) * 0.42 + (GrassORM.a - 0.5) * 0.36;
float alpha = smoothstep(0.06, 0.88, feather * 1.12 + organic * (1.0 - abs(feather * 2.0 - 1.0))) * smoothstep(0.0, 0.08, feather);
float3 soilCol = SoilBase * lerp(0.76, 1.06, SoilORM.r) * 0.82;
float3 gravCol = GravBase * lerp(0.78, 1.12, GravORM.r) * 0.94;
float3 runCol = lerp(soilCol, float3(0.062, 0.060, 0.056), smoothstep(0.55, 0.98, feather) * 0.65);
float3 grvMix = lerp(soilCol * 1.08, gravCol, smoothstep(0.22, 0.82, feather + (GravORM.b - 0.5) * 0.35));
return float4(max(lerp(runCol, grvMix, isGravel), 0.0), saturate(alpha * 0.94));
""",
    4, VCol=vcol_sk4, UV1=uv1_sk, SoilBase=(sk_soil_b, "RGB"), SoilORM=(sk_soil_orm, "RGB"),
    GravBase=(sk_grav_b, "RGB"), GravORM=(sk_grav_orm, "RGB"), GrassORM=sk_grass_orm4,
)
b.output(b.shader(-200, -20, "VergeSkirt Opacity", "return RGBA.a;", 1, RGBA=skirt_rgba), "OPACITY")
skirt_base = b.shader(-200, -180, "VergeSkirt RGB", "return RGBA.rgb;", 3, RGBA=skirt_rgba)
skirt_rough = b.shader(-200, 140, "VergeSkirt Roughness", "return clamp(lerp(0.90, 0.93, saturate(UV1.x)) + (SoilORM.g - 0.90) * 0.35, 0.84, 0.96);", 1, UV1=uv1_sk, SoilORM=(sk_soil_orm, "RGB"))
skirt_spec = b.node("Constant", -200, 280, r=0.12)
skirt_norm = b.shader(
    -200, 420, "VergeSkirt Normal",
    """
float fade = 1.0 - smoothstep(0.08, 0.65, length(fwidth(Pos.xy) * 0.01));
return normalize(float3(lerp(SoilN.xy * 0.72, GravN.xy * 0.85, saturate(UV1.x)) * fade, 1.0));
""",
    3, Pos=wpos_sk, UV1=uv1_sk, SoilN=(sk_soil_n, "RGB"), GravN=(sk_grav_n, "RGB"),
)
# Track 3.0 Wave 0 parity: wire M5 wetness into M_VergeSkirt so feathered seams match wet M_Verge!
b.output_wet_global_pbr(
    skirt_base, skirt_spec, skirt_rough, skirt_norm,
    min_rough=0.44, albedo_dark=0.66, wet_spec=0.24, sat_boost=1.12, far_min_rough=0.58,
)
save_material(mat)


# ==============================================================================
# 5. M_Highlands, M_Schist, M_Formwork, M_Bark, M_Armco
# ==============================================================================
mat = open_material(folder, "M_Highlands")
b = MaterialGraphBuilder(mat, core)
uv = b.node("TextureCoordinate", -1580, -250)
tint = b.node("VertexColor", -920, -400)
field = grain(b, uv, 0, 0.0045, 0.0075)
meadow = grain(b, uv, 400, 0.12, 0.19)
oblique_h = b.shader(-1360, 760, "Oblique pasture", "return float2(0.062 * UV.x - 0.041 * UV.y, 0.041 * UV.x + 0.062 * UV.y);", 2, UV=uv)
crop = grain(b, oblique_h, 760, 1.0, 1.0)
b.output(b.shader(-440, -290, "Lichen, scree and mountain forest", "return Tint * (.83 + .62 * (Field - .5) + .45 * (Meadow - .5) + .39 * (Crop - .5));", 3, Tint=tint, UV=uv, Field=field, Meadow=meadow, Crop=crop), "BASE_COLOR")
b.output(b.node("Constant", -300, 200, r=0.96), "ROUGHNESS")
b.output(b.node("Constant", -300, 380, r=0.1), "SPECULAR")
save_material(mat)

mat = open_material(folder, "M_Schist", nanite=True)
b = MaterialGraphBuilder(mat, core)
position = b.node("WorldPosition", -2070, -380)
layers = b.shader(
    -1610, -315, "Folded strata, joints, fines and lichen",
    """
struct SchistNoise {
    float value(float2 p) {
        float2 i = floor(p); float2 a = smoothstep(0.,1.,frac(p));
        float4 h = frac((i.x + float4(0.,1.,0.,1.))*.1031 + (i.y + float4(0.,0.,1.,1.))*.3179);
        h *= h+31.7; h = frac(h*(h+9.1));
        float2 row = lerp(h.xz,h.yw,a.x); return lerp(row.x,row.y,a.y);
    }
};
SchistNoise n;
float3 p = Position*.01;
float x = dot(p.xy,float2(.78,.63)); float y = dot(p.xy,float2(-.63,.78));
float2 a = float2(x+.36*p.z,y-.6*p.z);
float fold = n.value(a*.16);
float2 q = float2(x-.67*y, p.z+.19*x-.1*y+1.86*fold);
float chips = n.value(a*3.7+q*1.9);
float fine = n.value(float2(y,x)+q*float2(14.,29.));
q.y += (chips-.5)*.14 + n.value(a*.83)*.54;
float detail = n.value(q*float2(1.55,9.3));
float band = n.value(q*float2(.19,1.65));
float bed = abs(frac(q.y*.77+band*.24)-.5);
float joint = abs(frac(.18*y+.25*x-.24*p.z+.46*fold+.12*chips)-.5);
float seam = 1.-smoothstep(.004,.067,min(bed,joint*1.6));
float gr = .31*chips+.24*fine+.45*detail;
float stain = smoothstep(.35,.77,n.value(a*.35+q*.05)+.42*(gr-.5));
float moss = (1.-smoothstep(1.6,8.8,p.z))*smoothstep(.14,.64,stain+.65*(gr-.5));
float cavity = saturate(.11+.60*seam+.42*(.60-band)+.29*(.58-gr));
return float4(band*.61+gr*.39,stain,moss,cavity);
""",
    4, Position=position,
)
schist_base = b.shader(-690, -380, "Graphite, iron oxide and moss", "float3 mineral = lerp(lerp(float3(.079,.087,.096),float3(.244,.196,.143),Layer.y), float3(.074,.089,.031), Layer.z); return mineral * (.31+1.36*Layer.x) * (1.-.78*Layer.w);", 3, Layer=layers)
b.output(b.shader(-710, -45, "Cavity occlusion", "return 1.-.93*Layer.w;", 1, Layer=layers), "AMBIENT_OCCLUSION")
schist_rough = b.shader(-710, 190, "Dry stone and damp seams", "return .75+.16*Layer.x-.13*Layer.z;", 1, Layer=layers)
schist_spec = b.node("Constant", -710, 370, r=0.23)
schist_norm = b.shader(
    -680, 560, "Chipped laminae",
    """
float relief = 7.8*Layer.x-11.*Layer.w;
float3 a = ddx(Position); float3 b = ddy(Position);
float3 n = normalize(cross(a,b));
float3 slope = (cross(b,n)*ddx(relief)+cross(n,a)*ddy(relief))/max(.05,length(cross(a,b)));
return normalize(float3(-clamp(mul(Parameters.TangentToWorld,slope).xy,-1.2,1.2),1.));
""",
    3, Layer=layers, Position=position,
)
apply_trackside_wetness(
    mat, core.weather_mpc, schist_base, schist_rough, dry_spec=schist_spec, dry_norm=schist_norm,
    albedo_dark=0.50, sat_boost=1.08, wet_min_rough=0.34, wet_rough_scale=0.48,
    wet_spec=0.52, vertical_drips=True, drip_min_rough=0.20, drip_max_rough=0.30, far_min_rough=0.44,
)
save_material(mat)

for mname, scale_u, scale_v, roughness, metallic, code in (
    (
        "M_Formwork", 0.21, 0.019, 0.78, 0.0,
        """
float2 seam = abs(frac(UV/float2(3.,1.2)+.5)-.5);
float joint = 1.-smoothstep(.001,.009,min(seam.x,seam.y));
float2 tie = frac(UV/float2(1.5,.6)+.25)-.5;
float hole = 1.-smoothstep(.013,.023,length(tie*float2(1.5,.6)));
float stain = smoothstep(.54,.89,Vein+.11*(Grain-.5));
float3 c = Tint * (1.+.26*(Grain-.5)+.18*(Pits-.5)-.19*stain-.27*joint-.48*hole);
return min(c, float3(0.58, 0.58, 0.58));
""",
    ),
):
    mat = open_material(folder, mname)
    b = MaterialGraphBuilder(mat, core)
    uv = b.node("TextureCoordinate", -1830, -400)
    vein = grain(b, uv, 0, scale_u, scale_v)
    grit = grain(b, uv, 370, 0.84, 1.14)
    pits = grain(b, uv, 765, 2.45, 2.45)
    dry_b = b.shader(-410, -340, mname[2:], code, 3, UV=uv, Tint=b.node("VertexColor", -820, -360), Vein=vein, Grain=grit, Pits=pits)
    dry_r = b.shader(-410, 0, "Surface finish", "return clamp(Base + (Grain-.5)*.19 + (Vein-.5)*.13, .16, .98);", 1, Base=b.node("Constant", -820, -530, r=roughness), Grain=grit, Vein=vein)
    dry_s = b.node("Constant", -410, 140, r=0.50)
    b.output(b.node("Constant", -340, 270, r=metallic), "METALLIC")
    dry_n = b.shader(-410, 450, "Surface relief", "return normalize(float3((float2(Grain, Pits) - .5 + float2(.17,.76)*(Vein-.5)) * Strength, 1.));", 3, Grain=grit, Pits=pits, Vein=vein, Strength=b.node("Constant", -780, 1030, r=0.35))
    if mname == "M_Formwork":
        apply_trackside_wetness(mat, core.weather_mpc, dry_b, dry_r, dry_spec=dry_s, dry_norm=dry_n, albedo_dark=0.52, sat_boost=1.06, wet_min_rough=0.34, wet_rough_scale=0.48, wet_spec=0.56, vertical_drips=True, drip_min_rough=0.18, drip_max_rough=0.28, far_min_rough=0.40)
    else:
        apply_trackside_wetness(mat, core.weather_mpc, dry_b, dry_r, dry_spec=dry_s, dry_norm=dry_n, albedo_dark=0.56, sat_boost=1.06, wet_min_rough=0.42, wet_rough_scale=0.50, wet_spec=0.34, vertical_drips=True, drip_min_rough=0.38, drip_max_rough=0.46, far_min_rough=0.64)
    save_material(mat)

mat = open_material(folder, "M_Armco", nanite=True)
b = MaterialGraphBuilder(mat, core)
uv_a = b.node("TextureCoordinate", -1900, -420)
wpos_a = b.node("WorldPosition", -1900, -180)
vnorm_a = b.node("VertexNormalWS", -1900, 40)
tint_a = b.node("VertexColor", -1200, -520)
uv_a_bi = b.shader(-1520, -160, "Armco biplanar UV", "float3 p = Pos * 0.01; float3 an = abs(N); float2 uv = (an.z >= an.x && an.z >= an.y) ? p.xy : ((an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z)); return uv / 1.45;", 2, Pos=wpos_a, N=vnorm_a)
uv_a_scuff = b.shader(-1520, 40, "Armco scuff UV", "return float2(UV.x * 0.045 + (Pos.x + Pos.y) * 0.00018, saturate(UV.y));", 2, UV=uv_a, Pos=wpos_a)
uv_a_grime = b.shader(-1520, 220, "Armco grime UV", "float3 p = Pos * 0.01; float3 an = abs(N); float2 uv = (an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z); return uv / 6.5;", 2, Pos=wpos_a, N=vnorm_a)
a_steel_n = b.tex_sample(t_steel_norm, uv_a_bi, -1160, -220, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
a_steel_orm = b.tex_sample(t_steel_orm, uv_a_bi, -1160, -40, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
a_scuff = b.tex_sample(t_scuff, uv_a_scuff, -1160, 140, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
a_grime = b.tex_sample(t_grime, uv_a_grime, -1160, 320, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
armco_dry_b = b.shader(
    -420, -280, "Weathered galvanized Armco with tyre rubs & base splash",
    """
float3 col = min(Tint, float3(0.58, 0.58, 0.58));
float zinc = lerp(0.84, 1.12, ORM.r) * lerp(0.88, 1.10, Grime.b);
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
float hNorm = saturate(UV.y);
float splash = (1.0 - smoothstep(0.05, 0.44, hNorm)) * isVert * (0.45 + 0.55 * Grime.g);
float scuffBand = smoothstep(0.16, 0.30, hNorm) * (1.0 - smoothstep(0.72, 0.90, hNorm)) * isVert;
float scuffAmt = saturate(Scuff.r * scuffBand * 0.82);
col *= zinc * (1.0 - 0.30 * splash - 0.16 * Grime.r * isVert);
return max(lerp(col, float3(0.022, 0.022, 0.025), scuffAmt * 0.78), 0.0);
""",
    3, Tint=tint_a, UV=uv_a, N=vnorm_a, ORM=(a_steel_orm, "RGB"), Scuff=(a_scuff, "RGB"), Grime=(a_grime, "RGB"),
)
armco_dry_r = b.shader(-420, -20, "Weathered Armco roughness", "float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z)); float scuffAmt = saturate(Scuff.r * isVert * 0.82); float r = clamp(0.42 + (ORM.g - 0.42) * 0.65 + (Grime.b - 0.5) * 0.16 + Grime.r * 0.14, 0.24, 0.88); return lerp(r, 0.84, scuffAmt * 0.70);", 1, N=vnorm_a, ORM=(a_steel_orm, "RGB"), Scuff=(a_scuff, "RGB"), Grime=(a_grime, "RGB"))
b.output(b.shader(-420, 160, "Weathered Armco metallic", "float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z)); return lerp(0.70, 0.06, saturate(Scuff.r * isVert * 0.82));", 1, N=vnorm_a, Scuff=(a_scuff, "RGB")), "METALLIC")
armco_dry_s = b.node("Constant", -420, 260, r=0.50)
armco_dry_n = b.shader(-420, 340, "Weathered Armco normal", "float fw = length(fwidth(Pos.xyz) * 0.01); float s = 0.72 * (1.0 - smoothstep(0.08, 0.60, fw)) + 0.36 * (1.0 - smoothstep(0.45, 2.35, fw)); return normalize(float3(DetN.xy * s, 1.0));", 3, Pos=wpos_a, DetN=(a_steel_n, "RGB"))
apply_trackside_wetness(mat, core.weather_mpc, armco_dry_b, armco_dry_r, dry_spec=armco_dry_s, dry_norm=armco_dry_n, albedo_dark=0.76, sat_boost=1.05, wet_min_rough=0.18, wet_rough_scale=0.48, wet_spec=0.62, vertical_drips=True, drip_min_rough=0.18, drip_max_rough=0.26, far_min_rough=0.34)
save_material(mat)


# ==============================================================================
# 6. Shared Track 1.0/3.0 Masters: M_TrackArchWeathered, M_TrackGlassParallax & M_TrackGridPaint
# ==============================================================================
build_track_arch_weathered_material(folder, core)
build_track_glass_parallax_material(folder, core)
build_grid_paint_material(folder, core)


# ==============================================================================
# 7. M_SponsorBoard, M_InfieldPaving & M_TrackWeathering (M_Bark / M_Grove retired in Wave 2C)
# ==============================================================================
mat = open_material(folder, "M_SponsorBoard", nanite=True)
b = MaterialGraphBuilder(mat, core)
uv_sb = b.node("TextureCoordinate", -1320, -180)
wpos_sb = b.node("WorldPosition", -1320, 80)
irand_sb = b.node("PerInstanceRandom", -1320, 260)
sb_atlas = b.tex_sample(t_sponsor, uv_sb, -880, -220, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
uv_sb_grime = b.shader(-980, 120, "Sponsor grime UV", "return float2(Pos.x + Pos.y, Pos.z) * 0.0014;", 2, Pos=wpos_sb)
sb_grime = b.tex_sample(t_grime, uv_sb_grime, -680, 120, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
sb_dry_b = b.shader(-300, -220, "Weathered FIA vinyl sponsor board albedo", "float3 col = min(Tex, float3(0.58, 0.58, 0.58)); return max(col * (0.94 + 0.12 * (Grime.b - 0.5)) * (0.96 + 0.08 * (Rand - 0.5)) * (1.0 - 0.14 * Grime.r), 0.0);", 3, Tex=(sb_atlas, "RGB"), Grime=(sb_grime, "RGB"), Rand=irand_sb)
sb_dry_r = b.shader(-300, 40, "Weathered vinyl roughness", "return clamp(0.56 + (Grime.b - 0.5) * 0.14 + Grime.r * 0.12, 0.44, 0.78);", 1, Grime=(sb_grime, "RGB"))
b.output(b.node("Constant", -300, 180, r=0.04), "METALLIC")
sb_dry_s = b.node("Constant", -300, 280, r=0.42)
apply_trackside_wetness(mat, core.weather_mpc, sb_dry_b, sb_dry_r, dry_spec=sb_dry_s, albedo_dark=0.74, sat_boost=1.10, wet_min_rough=0.20, wet_rough_scale=0.38, wet_spec=0.60, vertical_drips=True, drip_min_rough=0.18, drip_max_rough=0.26, far_min_rough=0.36)
save_material(mat)

mat = open_material(folder, "M_InfieldPaving")
b = MaterialGraphBuilder(mat, core)
wpos = b.node("WorldPosition", -2100, -160)
tint = b.node("VertexColor", -900, -420)
gm4 = b.sample_ground_mask(wpos, -1660, 420, default_bounds=SILVERSTONE_GM_BOUNDS)
uv_p1 = b.shader(-1680, -280, "2K Paving micro UV", "return Pos.xy * 0.01 / 1.85;", 2, Pos=wpos)
uv_p2 = b.shader(-1680, -120, "2K Paving oblique macro UV", "float2 m = Pos.xy * 0.01; return float2(0.85 * m.x - 0.52 * m.y, 0.52 * m.x + 0.85 * m.y) / 6.2;", 2, Pos=wpos)
uv_psoil = b.shader(-1680, 60, "2K Paving edge soil UV", "return Pos.xy * 0.01 / 2.2;", 2, Pos=wpos)
p_base1 = b.tex_sample(t_runoff_base, uv_p1, -1340, -340, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
p_norm1 = b.tex_sample(t_runoff_norm, uv_p1, -1340, -180, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
p_orm1 = b.tex_sample(t_runoff_orm, uv_p1, -1340, -20, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
p_base2 = b.tex_sample(t_runoff_base, uv_p2, -1340, 140, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
p_soil = b.tex_sample(t_soil_base, uv_psoil, -1340, 300, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
p_soil_orm = b.tex_sample(t_soil_orm, uv_psoil, -1340, 460, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
paving_dry_base = b.shader(
    -420, -280, "2K PBR weathered paddock tarmac, concrete expansion joints & edge blend",
    """
float3 mixBase = lerp(Base1, Base2, 0.35);
float3 grainFac = clamp(mixBase / 0.088, 0.65, 1.42) * lerp(0.86, 1.08, ORM.r);
float luma = dot(Tint, float3(0.3, 0.59, 0.11));
float isPaint = smoothstep(0.45, 0.72, luma);
float isConcrete = smoothstep(0.115, 0.165, luma) * (1.0 - isPaint);
float2 m = Pos.xy * 0.01;
float2 jGrid = abs(frac(m / 4.5) - 0.5) * 4.5;
float jAA = max(0.012, length(fwidth(m)) * 1.4);
float expJoint = (1.0 - smoothstep(0.012, 0.032 + jAA, min(jGrid.x, jGrid.y))) * (1.0 - smoothstep(0.08, 0.45, length(fwidth(m)))) * isConcrete;
float2 pCell = floor(m / 11.0);
float ph = frac(sin(dot(pCell, float2(127.1, 311.7))) * 43758.5453);
float2 pFrac = frac(m / 11.0);
float patchBox = step(0.76, ph) * smoothstep(0.10, 0.16, pFrac.x) * (1.0 - smoothstep(0.78, 0.86, pFrac.x))
                                * smoothstep(0.14, 0.22, pFrac.y) * (1.0 - smoothstep(0.72, 0.80, pFrac.y));
float tarmacPatch = patchBox * (1.0 - isConcrete) * (1.0 - isPaint);
float3 col = Tint * lerp(grainFac, lerp(float3(1.,1.,1.), grainFac, 0.35), isPaint) * (1.0 - 0.36 * expJoint) * lerp(1.0, 0.78, tarmacPatch);
float rim = (1.0 - smoothstep(0.05, 1.15, GM.a * 32.0)) * (1.0 - isPaint);
float soilMask = saturate((rim * 0.92 + (SoilORM.b - ORM.b) * 0.45 - 0.25) / 0.30) * smoothstep(0.02, 0.20, rim);
return lerp(col, SoilBase * 0.80, soilMask * 0.78);
""",
    3, Pos=wpos, Tint=tint, Base1=(p_base1, "RGB"), Base2=(p_base2, "RGB"), ORM=(p_orm1, "RGB"),
    SoilBase=(p_soil, "RGB"), SoilORM=(p_soil_orm, "RGB"), GM=gm4,
)
paving_dry_rough = b.shader(-420, 40, "2K PBR paddock asphalt roughness", "return clamp(0.82 + (ORM.g - 0.76) * 0.48, 0.62, 0.96);", 1, ORM=(p_orm1, "RGB"))
paving_dry_spec = b.node("Constant", -420, 220, r=0.34)
paving_dry_norm = b.shader(-420, 380, "2K PBR paddock surface normal", "return normalize(float3(Norm.xy * 0.72 * (1.0 - smoothstep(0.06, 0.42, length(fwidth(Pos.xy) * 0.01))), 1.0));", 3, Pos=wpos, Norm=(p_norm1, "RGB"))
b.output_wet_global_pbr(paving_dry_base, paving_dry_spec, paving_dry_rough, paving_dry_norm, min_rough=0.22, albedo_dark=0.48, wet_spec=0.56, sat_boost=1.06, far_min_rough=0.34, far_start_cm=5500.0, far_end_cm=11000.0)
save_material(mat)

build_weathering_material(
    folder,
    WeatheringProfile(
        mat_name="M_TrackWeathering",
        gravel_dust_lo=(0.145, 0.132, 0.106),
        gravel_dust_hi=(0.185, 0.168, 0.138),
        chevron_white=(0.66, 0.67, 0.64),
        skid_rough=0.52,
        kerb_scuff_rough=0.60,
        skid_spec=0.44,
        kerb_scuff_spec=0.42,
        chevron_u_fade_lo=0.01,
        chevron_u_fade_hi=0.04,
        chevron_v_angle=1.45,
    ),
    t_asphalt_race_orm,
    t_gravel_orm,
    core,
)

u.log("All Silverstone & shared Track 1.0 materials built cleanly via TrackMaterialCore.")
