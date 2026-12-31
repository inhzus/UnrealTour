"""Single Source of Truth (SSOT) physical vehicle PBR constants & shared Specular AA HLSL.

Exact Python mirror of Source/UnrealTour/Vehicle/TourVehiclePbrContract.h (Item 630 RFC).
Consumed by:
  - Tools/Vehicle/BuildWaveBCleanPaintMaterials.py
  - Tools/Vehicle/CreateCoachwork.py
  - Tools/Vehicle/BuildGt3RealMirrors.py
"""

# Reference Epic [ReflectionQuality@3] r.Lumen.Reflections.MaxRoughnessToTraceClamp
EPIC_LUMEN_MAX_ROUGHNESS_REF = 0.36

# 3 physical automotive finish classes (P0-3 crisp wet-lacquer clearcoat)
GLOSS_COAT_WEIGHT = 0.88
GLOSS_COAT_ROUGHNESS = 0.025

RACE_VINYL_COAT_WEIGHT = 0.80
RACE_VINYL_COAT_ROUGHNESS = 0.042

SATIN_MAGNO_COAT_WEIGHT = 0.25
SATIN_MAGNO_COAT_ROUGHNESS = 0.38

# Autoclave satin prepreg carbon aero (dielectric resin, single-lobe satin, strictly > Epic 0.36)
AUTOCLAVE_CARBON_METALLIC = 0.0
AUTOCLAVE_CARBON_ROUGHNESS = 0.40
AUTOCLAVE_CARBON_MIN_ROUGHNESS = 0.38
AUTOCLAVE_CARBON_MAX_ROUGHNESS = 0.54
AUTOCLAVE_CARBON_CLEAR_COAT = 0.0
AUTOCLAVE_CARBON_WET_MIN_ROUGHNESS = 0.20

# Standard dielectric Fresnel (IOR 1.50 -> F0 = 0.04 -> UE Specular = 0.50) & water film
DIELECTRIC_SPECULAR_DEFAULT = 0.50
WATER_FILM_TARGET_ROUGHNESS = 0.04

# Shared Tokuyoshi & Kaplanyan (2019) screen-space normal-variance Specular AA
SPECULAR_AA_KAPPA = 0.50
SPECULAR_AA_TAU_MAX = 0.18
CLEARCOAT_AA_SCALE = 0.26
CLEARCOAT_AA_TAU_MAX = 0.014

# Physical automotive aluminized convex side-mirror reflectance (~78-84% after soda-lime glass)
MIRROR_REFLECTANCE_RGB = (0.78, 0.82, 0.84)

assert AUTOCLAVE_CARBON_MIN_ROUGHNESS > EPIC_LUMEN_MAX_ROUGHNESS_REF
assert SATIN_MAGNO_COAT_ROUGHNESS > EPIC_LUMEN_MAX_ROUGHNESS_REF

# Inline HLSL block computing float aaVar from world-space vertex normal N.
GEOMETRIC_SPECULAR_AA_HLSL = f"""
float3 nNorm = normalize(N);
float3 dndu = ddx(nNorm);
float3 dndv = ddy(nNorm);
float nVar = clamp(dot(dndu, dndu) + dot(dndv, dndv), 0.0, 1.0);
float aaVar = min(nVar * {SPECULAR_AA_KAPPA:.2f}, {SPECULAR_AA_TAU_MAX:.2f});
""".strip()

# Standalone HLSL Custom-node body returning aaVar (float1) from input N.
GEOMETRIC_SPECULAR_AA_EXPR_HLSL = f"""
{GEOMETRIC_SPECULAR_AA_HLSL}
return aaVar;
""".strip()
