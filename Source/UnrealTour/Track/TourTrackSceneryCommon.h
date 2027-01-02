#pragma once

#include "CoreMinimal.h"
#include "CircuitMesh.h"
#include "TourCircuitSurvey.h"

class ATourTrack;
class UMaterialInterface;
class USceneComponent;
class UStaticMesh;

namespace TourCircuit
{
struct FCircuitGroundMask;

// ============================================================================
// Unity-build-safe Fixed-Function Nanite WPO disable distance (cm) &
// Named Far-Sector Cull Bounds (cm, aligned with Performance 2.3A 1200-1600 m).
// ============================================================================
inline constexpr int32 TrackFixedFunctionNaniteWpoDisableDistanceCm = 1;

namespace TrackCullBounds
{
    inline constexpr int32 HeroLandmarkStartCm      = 120000; // 1200 m
    inline constexpr int32 HeroLandmarkEndCm        = 160000; // 1600 m
    inline constexpr int32 PitShelterStartCm        =  85000; //  850 m
    inline constexpr int32 PitShelterEndCm          = 125000; // 1250 m
    inline constexpr int32 OperationalFigureStartCm =  35000; //  350 m
    inline constexpr int32 OperationalFigureEndCm   =  62000; //  620 m
    inline constexpr int32 PitMicroPropStartCm      =  38000; //  380 m
    inline constexpr int32 PitMicroPropEndCm        =  68000; //  680 m
    inline constexpr int32 PitNumberBoardStartCm    =  55000; //  550 m
    inline constexpr int32 PitNumberBoardEndCm      =  92000; //  920 m
    inline constexpr int32 CatchBasinStartCm        =  28000; //  280 m
    inline constexpr int32 CatchBasinEndCm          =  48000; //  480 m
    inline constexpr int32 BiomeMicroPropStartCm    =  42000; //  420 m
    inline constexpr int32 BiomeMicroPropEndCm      =  76000; //  760 m
    inline constexpr int32 ArmcoWBeamStartCm        = 105000; // 1050 m
    inline constexpr int32 ArmcoWBeamEndCm          = 145000; // 1450 m
    inline constexpr int32 PitGantryBoomStartCm     =  52000; //  520 m
    inline constexpr int32 PitGantryBoomEndCm       =  86000; //  860 m
} // namespace TrackCullBounds

// ============================================================================
// Declarative Scenery & Pit-Lane Layout Constants (Track 3.2A anti-magic-number)
// ============================================================================
namespace TrackSceneryMetrics
{
    inline constexpr int32  NumTeamLiveryPalettes        = 8;      // Matches M_TrackTeamLivery PerInstanceCustomData[0] 0..7
    inline constexpr int32  StandardPitBoxCount          = 20;     // FIA boxes 01..20
    inline constexpr double PitEngineerPairOffsetCm      = 95.0;   // +/- along-pit offset beside each pit shelter
    inline constexpr double SilverstoneEngineerOffsetCm  = 110.0;
    inline constexpr double PitCrewAlongOffsetCm         = 180.0;  // Crew stand offset relative to pit box center
    inline constexpr double PitCrewSecondaryOffsetCm     = 65.0;   // Kneeling wheelgunner offset opposite primary crew
    inline constexpr double PitTyreTrolleyOffsetCm       = 170.0;
    inline constexpr double PitNitrogenCartOffsetCm      = 150.0;
    inline constexpr double PitNumberBoardHeightCm       = 410.0;
    inline constexpr double PitGantryBoomBackOffsetCm    = 65.0;   // Anchored cleanly at garage lintel plane
    inline constexpr double MarshalBackWallOffsetCm      = 250.0;
    inline constexpr double PhotographerBackWallOffsetCm = 175.0;
    inline constexpr double ArmcoWBeamWallOffsetCm       = 6.5;    // Front rail (OBJ Y=-8.5 = UE +8.5 cm) sits 2 cm proud of backing wall
    inline constexpr double ArmcoWBeamMaxPitchDeg        = 8.0;
    inline constexpr double HorizonSkirtHalfExtentCm     = 450000.0; // +/- 4.5 km pure-visual horizon extension
    inline constexpr int32  HorizonSkirtRadialRings      = 10;
    inline constexpr double BarrierWallThicknessCm       = 48.0;     // Guardrail / Armco solid wall thickness outside Survey.Wall
    inline constexpr double HybridConiferSkylineWallHalfLenCm   = 3200.0; // Fallback unscaled local half-length (X) of SM_HybridSkyline_ConiferWall
    inline constexpr double HybridConiferSkylineWallHalfDepthCm =  700.0; // Fallback unscaled local half-depth (Y) of SM_HybridSkyline_ConiferWall
    inline constexpr double HybridGroveFallbackHalfRadiusCm     =  880.0; // Fallback unscaled local XY half-extent of 4-tree SM_HybridGrove_*
    inline constexpr double HybridConiferFallbackHalfRadiusCm   =  420.0; // Fallback unscaled local XY half-extent of single SM_HybridSpruce_*
    inline constexpr double SpaSkylineWallMinWallClearanceCm    = 1400.0; // >= 14.0 m clearance outside outer barrier face
    inline constexpr double SpaHilltopConiferMinWallClearanceCm = 1200.0; // >= 12.0 m clearance outside outer barrier face
} // namespace TrackSceneryMetrics

/**
 * Computes tight LOD0 vertex local AABB when available (falling back to UStaticMesh::GetBoundingBox)
 * so Nanite cluster padding does not inflate footprint clearance checks.
 */
UNREALTOUR_API FBox ComputeExactStaticMeshLocalBounds(const UStaticMesh* Asset);

/**
 * Computes exact signed minimum 2D horizontal clearance (cm) from an oriented 2D footprint
 * (OBB centered at CenterCm, local +X along YawDeg, half-extents HalfLenCm x HalfDepthCm)
 * against the ENTIRE closed-loop Survey.Line + Survey.Wall (+ BarrierWallThickCm) envelope
 * across all non-adjacent track legs.
 *   > 0.0  : exact minimum Euclidean distance (cm) outside the barrier corridor.
 *   <= 0.0 : footprint touches or intrudes inside the barrier corridor (negative = intrusion depth).
 */
UNREALTOUR_API double ComputeFootprintCorridorClearanceCm(
    const FTourCircuitSurvey& Survey,
    const FVector2D& CenterCm,
    double YawDeg,
    double HalfLenCm,
    double HalfDepthCm,
    double BarrierWallThickCm = TrackSceneryMetrics::BarrierWallThicknessCm,
    int32* OutNearestRow = nullptr);

/**
 * Checks whether an oriented 2D footprint (OBB: HalfLenCm x HalfDepthCm at YawDeg) clears
 * the ENTIRE closed-loop Survey.Line + Survey.Wall envelope across all track legs by at least
 * MinClearOutsideWallCm, immune to FCircuitGroundMask's 60 m Chamfer saturation and 160 m grid cutoff.
 * When OptionalMask is provided, also verifies sampled footprint points inside the mask grid do not
 * overlap marked roads, pit lanes, runoff, gravel, or ground structures.
 */
UNREALTOUR_API bool IsFootprintClearOfCircuitCorridor(
    const FTourCircuitSurvey& Survey,
    const FVector2D& CenterCm,
    double YawDeg,
    double HalfLenCm,
    double HalfDepthCm,
    double MinClearOutsideWallCm,
    const FCircuitGroundMask* OptionalMask = nullptr);

/**
 * Returns true if MeshName belongs to the vertical foliage / skyline-wall ISM category
 * (trees, groves, saplings, shrubs, bamboo clusters, hedgerows, skyline tree walls)
 * that must never intrude inside a circuit's Survey.Wall corridor.
 */
UNREALTOUR_API bool IsFoliageOrSkylineWallMeshName(const FString& MeshName);

struct FFoliageClearanceViolation
{
    FString MeshName;
    int32 InstanceIndex = INDEX_NONE;
    FVector WorldCenterCm = FVector::ZeroVector;
    double MinClearanceCm = 0.0;
    int32 NearestRow = INDEX_NONE;
    double NearestStationM = 0.0;
};

struct FFoliageClearanceAuditResult
{
    int32 ComponentsChecked = 0;
    int32 InstancesChecked = 0;
    double WorstClearanceCm = TNumericLimits<double>::Max();
    FString WorstMeshName;
    int32 ViolationCount = 0;
    FFoliageClearanceViolation FirstViolation;
};

/**
 * Audits every spawned vertical foliage/tree/grove/sapling/shrub/bamboo/skyline-wall
 * UInstancedStaticMeshComponent on Track by transforming each instance's local XY bounding box
 * into world space and computing exact horizontal clearance against the closed-loop Survey.Wall
 * corridor across all track legs.
 */
UNREALTOUR_API FFoliageClearanceAuditResult AuditTrackFoliageClearance(
    const ATourTrack& Track,
    const FTourCircuitSurvey& Survey,
    double MinRequiredClearCm = 0.0);

// ============================================================================
// Contender A: Track-Hull Signed-Distance Horizon Layout Solver (cm)
// Replaces naive HalfX/HalfY ellipse placement so every skyline layer clears
// sharp bounding-box corners (Suzuka T1/Spoon, Spa La Source, Monza Parabolica)
// and segregates into strictly disjoint concentric depth bands.
// ============================================================================
namespace TourHorizonLayout
{
    inline constexpr double TreelineFrontClearanceCm      = 27000.0; // Band 1: 270 m perimeter conifer/broadleaf collar
    inline constexpr double TreelineStaggerCm             =  3500.0; // Alternating 35 m depth stagger for organic treeline
    inline constexpr double ValleyVillageFrontClearanceCm = 44000.0; // Band 2a: 440 m Spa Francorchamps chalet benches
    inline constexpr double CoastalTownFrontClearanceCm   = 56000.0; // Band 2b: 560 m Suzuka coastal town plain
    inline constexpr double DefaultConiferWallHalfDepthCm =  1400.0;
    inline constexpr double SuzukaCityHalfDepthCm         =  2000.0;
    inline constexpr double BelgianChaletHalfDepthCm      =  1200.0;

    /** Exact minimum 2D Euclidean distance (cm) from PtCm to the circuit centerline Survey.Line. */
    double ComputeMinTrackDistance2DCm(const FTourCircuitSurvey& Survey, const FVector2D& PtCm);

    /**
     * Analytically resolves the nearest point along ray (OriginCm + Dir(AzimuthRad) * R)
     * whose front toe (R - AssetHalfDepthCm) clears EVERY sample of Survey.Line by at least
     * MinFrontClearanceCm (eliminates bounding-box corner pinches and layer interpenetration).
     */
    FVector2D ResolveClearedHorizonPointCm(
        const FTourCircuitSurvey& Survey,
        const FVector2D& OriginCm,
        double AzimuthRad,
        double MinFrontClearanceCm,
        double AssetHalfDepthCm);
} // namespace TourHorizonLayout

// ============================================================================
// Named FIA Visual Palette Constants (eliminates scattered FLinearColor magic numbers)
// ============================================================================
namespace TrackPalette
{
    // Shared carriageway, drainage apron & barrier tones
    inline constexpr FLinearColor AsphaltSilverstone       = FLinearColor(0.050f, 0.050f, 0.051f, 1.0f);
    inline constexpr FLinearColor AsphaltGridStraight      = FLinearColor(0.090f, 0.090f, 0.090f, 1.0f);
    inline constexpr FLinearColor GridPaintWeathered       = FLinearColor(0.600f, 0.600f, 0.570f, 1.0f);
    inline constexpr FLinearColor GridDarkCheck            = FLinearColor(0.032f, 0.035f, 0.039f, 1.0f);
    inline constexpr FLinearColor ConcreteDrainApron       = FLinearColor(0.155f, 0.162f, 0.158f, 1.0f);
    inline constexpr FLinearColor ConcreteDrainApronLight  = FLinearColor(0.160f, 0.165f, 0.162f, 1.0f);
    inline constexpr FLinearColor KerbWearConcreteWarm     = FLinearColor(0.340f, 0.320f, 0.290f, 1.0f);
    inline constexpr FLinearColor KerbWearConcreteSpa      = FLinearColor(0.320f, 0.300f, 0.270f, 1.0f);
    inline constexpr FLinearColor KerbWearConcreteNeutral  = FLinearColor(0.320f, 0.300f, 0.280f, 1.0f);

    // Catch fence & guardrail structural tones
    inline constexpr FLinearColor CatchFenceWire           = FLinearColor(0.540f, 0.560f, 0.580f, 1.0f);
    inline constexpr FLinearColor CatchFenceSteel          = FLinearColor(0.460f, 0.480f, 0.500f, 1.0f);
    inline constexpr FLinearColor BarrierDefaultGray       = FLinearColor(0.460f, 0.480f, 0.500f, 1.0f);
    inline constexpr FLinearColor BarkTrunkBrown           = FLinearColor(0.047f, 0.031f, 0.016f, 1.0f);

    // Silverstone GP kerb, astroturf & venue layer tints
    inline constexpr FLinearColor SilverstoneKerbRed       = FLinearColor(0.580f, 0.028f, 0.020f, 1.0f);
    inline constexpr FLinearColor SilverstoneKerbWhite     = FLinearColor(0.760f, 0.750f, 0.700f, 1.0f);
    inline constexpr FLinearColor SilverstoneAstroturf     = FLinearColor(0.026f, 0.138f, 0.076f, 1.0f);
    inline constexpr FLinearColor VenueRunoffTint          = FLinearColor(0.420f, 0.440f, 0.460f, 1.0f);
    inline constexpr FLinearColor VenueGravelTint          = FLinearColor(0.460f, 0.440f, 0.410f, 1.0f);
    inline constexpr FLinearColor VenueAsphaltDarkTint     = FLinearColor(0.180f, 0.200f, 0.220f, 1.0f);
    inline constexpr FLinearColor VenueSandBorderTint      = FLinearColor(0.360f, 0.330f, 0.280f, 1.0f);
    inline constexpr FLinearColor VenueBrightFacadeTint    = FLinearColor(0.840f, 0.840f, 0.840f, 1.0f);
    inline constexpr FLinearColor VenueMidFacadeTint       = FLinearColor(0.780f, 0.780f, 0.780f, 1.0f);
    inline constexpr FLinearColor VenueDefaultTint         = FLinearColor(0.720f, 0.720f, 0.720f, 1.0f);

    // Spa-Francorchamps kerbs, barriers & Ardennes terrain tints
    inline constexpr FLinearColor SpaKerbRed               = FLinearColor(0.640f, 0.022f, 0.016f, 1.0f);
    inline constexpr FLinearColor SpaKerbYellow            = FLinearColor(0.900f, 0.620f, 0.014f, 1.0f);
    inline constexpr FLinearColor SpaAstroturf             = FLinearColor(0.022f, 0.132f, 0.068f, 1.0f);
    inline constexpr FLinearColor SpaBarrierStripeRed      = FLinearColor(0.580f, 0.030f, 0.025f, 1.0f);
    inline constexpr FLinearColor SpaBarrierStripeWhite    = FLinearColor(0.760f, 0.750f, 0.720f, 1.0f);
    inline constexpr FLinearColor SpaTerrainMeadow         = FLinearColor(0.036f, 0.088f, 0.030f, 1.0f);
    inline constexpr FLinearColor SpaTerrainDeepForest     = FLinearColor(0.020f, 0.056f, 0.022f, 1.0f);

    // Suzuka GP kerbs (#A80605 / #D6D4CC), barriers & Mie terrain tints
    inline constexpr FLinearColor SuzukaKerbCrimson        = FLinearColor(168.0f / 255.0f, 6.0f / 255.0f, 5.0f / 255.0f, 1.0f);
    inline constexpr FLinearColor SuzukaKerbOffWhite       = FLinearColor(214.0f / 255.0f, 212.0f / 255.0f, 204.0f / 255.0f, 1.0f);
    inline constexpr FLinearColor SuzukaAstroturf          = FLinearColor(0.022f, 0.142f, 0.070f, 1.0f);
    inline constexpr FLinearColor SuzukaBarrierStripeRed   = FLinearColor(0.620f, 0.024f, 0.020f, 1.0f);
    inline constexpr FLinearColor SuzukaBarrierStripeWhite = FLinearColor(0.800f, 0.790f, 0.760f, 1.0f);
    inline constexpr FLinearColor SuzukaTerrainMeadow      = FLinearColor(0.052f, 0.105f, 0.036f, 1.0f);
    inline constexpr FLinearColor SuzukaTerrainHillside    = FLinearColor(0.036f, 0.072f, 0.026f, 1.0f);

    // Monza GP Tricolore kerbs, barriers & Lombardy parkland tints
    inline constexpr FLinearColor MonzaKerbVerde           = FLinearColor(0.015f, 0.215f, 0.055f, 1.0f);
    inline constexpr FLinearColor MonzaKerbBianco          = FLinearColor(0.720f, 0.715f, 0.685f, 1.0f);
    inline constexpr FLinearColor MonzaKerbRosso           = FLinearColor(0.580f, 0.018f, 0.016f, 1.0f);
    inline constexpr FLinearColor MonzaAstroturf           = FLinearColor(0.020f, 0.145f, 0.064f, 1.0f);
    inline constexpr FLinearColor MonzaBarrierStripeRed    = FLinearColor(0.600f, 0.022f, 0.018f, 1.0f);
    inline constexpr FLinearColor MonzaBarrierStripeWhite  = FLinearColor(0.760f, 0.750f, 0.720f, 1.0f);
    inline constexpr FLinearColor MonzaTerrainMeadow       = FLinearColor(0.056f, 0.112f, 0.038f, 1.0f);
    inline constexpr FLinearColor MonzaTerrainWoodland     = FLinearColor(0.038f, 0.078f, 0.028f, 1.0f);

    // Circuit atmosphere sun & sky daylight tints (TourTrackRegistry)
    inline constexpr FLinearColor SilverstoneSunTint       = FLinearColor(1.000f, 0.968f, 0.915f, 1.0f);
    inline constexpr FLinearColor SilverstoneSkyLum        = FLinearColor(0.950f, 0.985f, 1.030f, 1.0f);
    inline constexpr FLinearColor SpaSunTint               = FLinearColor(0.985f, 0.972f, 0.945f, 1.0f);
    inline constexpr FLinearColor SpaSkyLum                = FLinearColor(0.950f, 0.985f, 1.030f, 1.0f);
    inline constexpr FLinearColor SuzukaSunTint            = FLinearColor(1.000f, 0.955f, 0.895f, 1.0f);
    inline constexpr FLinearColor SuzukaSkyLum             = FLinearColor(0.960f, 0.990f, 1.040f, 1.0f);
    inline constexpr FLinearColor MonzaSunTint             = FLinearColor(1.000f, 0.962f, 0.905f, 1.0f);
    inline constexpr FLinearColor MonzaSkyLum              = FLinearColor(0.960f, 0.990f, 1.040f, 1.0f);
    inline constexpr FLinearColor MonzaNoonSunTint         = FLinearColor(1.000f, 0.972f, 0.925f, 1.0f);
    inline constexpr FLinearColor MonzaNoonSkyTint         = FLinearColor(1.020f, 1.010f, 0.970f, 1.0f);
    inline constexpr FLinearColor MonzaLowerHemiTint       = FLinearColor(0.175f, 0.172f, 0.148f, 1.0f);
} // namespace TrackPalette

/** Shared Silverstone Venue layer tint lookup (consolidates CircuitVenue & CookSilverstoneNanite). */
FLinearColor EvalSilverstoneVenueLayerTint(int32 LayerId);

// ============================================================================
// Unified FIA Corrugated Kerb Profile & 3D Arc-Length UV3 Helpers
// (100% bit-exact physical height; zero collision/elevation change!)
// ============================================================================
inline constexpr double FiaKerbWidthCm = 103.0;
inline constexpr double FiaKerbPeakHeightCm = 4.95;
inline constexpr double FiaKerbCrossSectionCutsCm[5] = { 0.0, 14.0, 48.0, 84.0, 103.0 };
inline constexpr double FiaKerbRibSubFractions[7] = {
    0.0,
    0.11,
    1.0 / 3.0,
    1.0 / 3.0 + 0.11,
    2.0 / 3.0,
    2.0 / 3.0 + 0.11,
    1.0
};

inline double EvalFiaKerbBaseHeightCm(double AcrossCm)
{
    if (AcrossCm <= 0.0 || AcrossCm >= FiaKerbWidthCm) return 0.0;
    if (AcrossCm < 14.0) return 3.60 * (AcrossCm / 14.0);
    if (AcrossCm < 48.0) return FMath::Lerp(3.60, 4.00, (AcrossCm - 14.0) / 34.0);
    if (AcrossCm < 84.0) return FMath::Lerp(4.00, 4.30, (AcrossCm - 48.0) / 36.0);
    return 4.30 * ((FiaKerbWidthCm - AcrossCm) / 19.0);
}

inline double EvalFiaKerbRibAmpCm(double AcrossCm)
{
    if (AcrossCm <= 0.0 || AcrossCm >= FiaKerbWidthCm) return 0.0;
    if (AcrossCm < 14.0) return 0.55 * (AcrossCm / 14.0);
    if (AcrossCm < 48.0) return FMath::Lerp(0.55, 0.65, (AcrossCm - 14.0) / 34.0);
    if (AcrossCm < 84.0) return 0.65;
    return 0.65 * ((FiaKerbWidthCm - AcrossCm) / 19.0);
}

inline double EvalFiaKerbSawtoothWave(double SubFrac)
{
    const double Phase = FMath::Fmod(FMath::Clamp(SubFrac, 0.0, 1.0) * 3.0, 1.0);
    constexpr double Rise = 0.33;
    return Phase < Rise ? (Phase / Rise) : ((1.0 - Phase) / (1.0 - Rise));
}

inline double EvalFiaKerbHeightCm(double AcrossCm, double KerbEnv, double SubFrac, double HeightScale = 1.0)
{
    if (KerbEnv <= 0.0 || AcrossCm <= 0.0 || AcrossCm >= FiaKerbWidthCm) return 0.0;
    return HeightScale * KerbEnv * (EvalFiaKerbBaseHeightCm(AcrossCm) + EvalFiaKerbRibAmpCm(AcrossCm) * EvalFiaKerbSawtoothWave(SubFrac));
}

inline double EvalFiaKerbHeightClampedCm(double AcrossCm, double KerbEnv, double SubFrac)
{
    if (KerbEnv <= 0.0 || AcrossCm <= 0.0 || AcrossCm >= FiaKerbWidthCm) return 0.0;
    return FMath::Min(FiaKerbPeakHeightCm, EvalFiaKerbHeightCm(AcrossCm, KerbEnv, SubFrac, 1.0));
}

/**
 * Computes true 3D surface arc-length metric coordinates (ArcAlongM, ArcAcrossM) for UV3
 * so concrete kerb textures never stretch across the 16-deg inner chamfer, 15-deg outer drop,
 * sawtooth rib bevels, or track-width widening transitions (pure visual UV; zero XYZ change!).
 */
FVector2D ComputeRoadVertexArcUV3(
    double RowIndex,
    double RowLenM,
    double SubFrac,
    double NominalYCm,
    double ActualLatCm,
    double NominalEdgeCm,
    double KerbEnv,
    double HeightScale = 1.0);

// ============================================================================
// Unified Static Nanite ISM, Grass ISM, Hash & Spline Catch-Fence Helpers
// ============================================================================
enum class ETrackStructureRayTracingRole : uint8
{
    GroundOrTracksideProp,
    OverheadTrackOccluder, // Track-spanning / cantilevered structure: forces bCastShadow = true & bVisibleInRayTracing = true
};

struct FStaticISMOptions
{
    bool bCastShadow = true;
    int32 StartCullCm = 0;
    int32 EndCullCm = 0;
    bool bRayTracing = false;
    bool bAffectDF = false;
    ETrackStructureRayTracingRole RayTracingRole = ETrackStructureRayTracingRole::GroundOrTracksideProp;
    UMaterialInterface* LeafMatOverride = nullptr;
    UMaterialInterface* CoreMatOverride = nullptr;
    UMaterialInterface* Slot0MatOverride = nullptr;
    bool bRayTracingOnly = false;
    int32 WpoDisableDistanceCm = TrackFixedFunctionNaniteWpoDisableDistanceCm;
    const TCHAR* LogContext = TEXT("TrackScenery");
};

UStaticMesh* PublishStaticNaniteISM(
    AActor& Owner,
    USceneComponent* Parent,
    const TCHAR* AssetPath,
    const TArray<FTransform>& Transforms,
    const FStaticISMOptions& Options);

int32 PublishStaticGrassISM(
    AActor& Owner,
    USceneComponent* Parent,
    UStaticMesh* Mesh,
    UMaterialInterface* MatOverride,
    const TArray<FTransform>& Transforms,
    int32 StartCullCm,
    int32 EndCullCm,
    int32 WpoDisableDistanceCm = TrackFixedFunctionNaniteWpoDisableDistanceCm);

/** Deterministic 2D integer hash in [0, 1] shared across grass placement passes. */
inline double TrackGrassHash21(int32 X, int32 Y, uint32 Seed)
{
    uint32 H = uint32(X) * 374761393u + uint32(Y) * 668265263u + Seed * 2246822519u;
    H = (H ^ (H >> 13)) * 1274126177u;
    return double((H ^ (H >> 16)) & 0xFFFFFFu) / 16777215.0;
}

struct FSplineCatchFenceSpec
{
    double StartM = 0.0;
    double EndM = 0.0;
    int32 SideIdx = 0;
    double WallOffsetCm = 24.0;
    double BaseZOffsetCm = 112.0;
    double VerticalHeightCm = 260.0;
    double OverhangInCm = 48.0;
    double OverhangUpCm = 48.0;
    double PostEmbedCm = 18.0;
    bool bIncludeHorizontalCables = true;
    bool bFullFourSidedPosts = true;
};

int32 AppendSplineCatchFence(
    FBatch& WireBatch,
    FBatch& SteelBatch,
    const FTourCircuitSurvey& Survey,
    const FSplineCatchFenceSpec& Spec,
    TFunctionRef<FVector(int32 Row, double LatCm, double ZOffCm)> EvalSurface);

// ============================================================================
// Track 1.0 Wave 3: Shared FIA Safety/Broadcast Suite & Zero-WPO Understory
// (100% pure visual NoCollision Nanite ISMs; zero physics/AI/road-material impact!)
// ============================================================================
struct FWave3TrackDetails
{
    // FIA safety & broadcast trackside kit
    TArray<FTransform> TecproBarriers;
    TArray<FTransform> TecproSingleRed;    // Track 1.1 Wave 1: 1.20 m single red block for tight bends (R < 60 m)
    TArray<FTransform> TecproSingleWhite;  // Track 1.1 Wave 1: 1.20 m single white block for tight bends (R < 60 m)
    TArray<FTransform> FiaMarshalPosts;
    TArray<FTransform> TVCameraTowers;
    TArray<FTransform> ApexCamBoxes;
    TArray<FTransform> Windsocks;
    TArray<FTransform> CornerSignXforms;
    TArray<float>      CornerSignIndices; // 0..18 -> T1..T19, 19 -> PIT
    TArray<FTransform> PitBollards;

    // Micro-geometry: 3D recessed slotted cast-iron grates, flush timing-loop tar cuts & continuous gravel lips
    TArray<FTransform> RecessedDrainGrates;
    TArray<FTransform> TimingLoopCuts;
    TArray<FTransform> TimingJunctionBoxes;
    TArray<FTransform> GravelRetainingLips; // Legacy discrete ISM (kept empty in Track 1.1; replaced by ContinuousGravelLips!)
    FBatch             ContinuousGravelLips;

    // 3D Forest Understory (strictly Zero-WPO, bCastShadow=false, 42-84 m smooth cull)
    TArray<FTransform> UnderstoryFerns;
    TArray<FTransform> UnderstoryShrubs;
    TArray<FTransform> UnderstoryLeafLitter;
    // Track 1.1 Wave 1: Offline Blender-merged 4-5 m composite woodland-edge clusters (55-65% fewer instances!)
    TArray<FTransform> UnderstoryClusterA;
    TArray<FTransform> UnderstoryClusterB;
    TArray<FTransform> UnderstoryClusterC;
    TArray<FTransform> UnderstorySlopeSkirt; // Seam-sealing scrub/heather skirt (Spa Eau Rouge cliff rim & slope)

    // Track 1.1 Wave 1: Shared Modular 2-Story Paddock Team Hospitality & Logistics Units
    TArray<FTransform> PaddockHospitalityA;
    TArray<FTransform> PaddockHospitalityB;

    // Track 1.1 Wave 1: Low-Poly Opaque Skyline Silhouettes (strictly bCastShadow=false, zero RT/DF!)
    TArray<FTransform> SkylineFarTreeWalls;
    // Track 1.2: Optional per-circuit far-distance culling for SkylineFarTreeWalls (0 = uncapped).
    int32 SkylineFarTreeWallStartCullCm = 0;
    int32 SkylineFarTreeWallEndCullCm = 0;
    TArray<FTransform> SkylineMieHills;
    TArray<FTransform> SkylineParkPavilions;
    TArray<FTransform> SkylineAirfieldHangars;

    // Track 3.0 Wave 2: Shared FIA Floodlight Masts (0 dynamic lights, MPC Dusk emissive),
    // Pedestrian Footbridges (>= 620 cm soffit clearance) & Circuit Hero Landmarks
    TArray<FTransform> FloodlightMasts;
    TArray<FTransform> PedestrianBridges;
    TArray<FTransform> SilverstoneBRDCClubhouse;
    TArray<FTransform> SilverstoneMaggottsStands;
    TArray<FTransform> SpaEauRougeChalets;
    TArray<FTransform> SpaPaddockTowers;
    TArray<FTransform> SuzukaDunlopArches;
    TArray<FTransform> SuzukaMotopiaCoasters;
    TArray<FTransform> SuzukaBambooGroves;
    TArray<FTransform> MonzaPodiums;
    TArray<FTransform> MonzaParkWalls;

    // Track 3.0 Wave 3: Biome-Correct Horizon Enclosure (strictly bCastShadow=false, zero RT/DF, zero WPO!)
    TArray<FTransform> SkylineBroadleafTreeWalls;
    TArray<FTransform> SkylineArdennesRidges;
    TArray<FTransform> SkylineBelgianChalets;
    TArray<FTransform> SkylineSuzukaMountains;
    TArray<FTransform> SkylineIseBayWaters;
    TArray<FTransform> SkylineSuzukaCities;
    TArray<FTransform> SkylineTechParks;
    TArray<FTransform> SkylineBrianzaRidges;
    // Contender A: Single continuous 360-deg Polar Vista Amphitheater Nanite mesh (1 draw call, zero VSM/WPO/RT/DF)
    const TCHAR* SkylineVistaRingAssetPath = nullptr;

    // Track 3.1 / 3.2A: Operational Human Presence (2 static stances per role + 8-team PerInstanceCustomData
    // livery palettes, 0 WPO, 0 skeletal animation, 0 extra draw calls), Pit Gantry Booms, Shelters & Micro-Equipment
    TArray<FTransform> FlagMarshals;
    TArray<FTransform> FlagMarshalsB;
    TArray<FTransform> Photographers;
    TArray<FTransform> PhotographersB;
    TArray<FTransform> PitEngineers;
    TArray<float>      PitEngineerLiveryIndices;
    TArray<FTransform> PitEngineersB;
    TArray<float>      PitEngineerBLiveryIndices;
    TArray<FTransform> PitCrews;
    TArray<float>      PitCrewLiveryIndices;
    TArray<FTransform> PitCrewsB;
    TArray<float>      PitCrewBLiveryIndices;
    TArray<FTransform> PitGantryBooms;
    TArray<FTransform> TyreTrolleys;
    TArray<FTransform> NitrogenCarts;
    TArray<FTransform> PitNumberBoardXforms;
    TArray<float>      PitNumberBoardIndices; // 0..19 -> pit boxes 01..20
    TArray<FTransform> PitWallShelters;
    TArray<FTransform> StormCatchBasins;
    TArray<FTransform> SpaArdennesBracken;
    TArray<FTransform> MonzaParkRailings;
    TArray<FTransform> MonzaEstateArches;
    TArray<FTransform> SilverstoneWingOverlays;
    TArray<FTransform> SilverstoneGantryOverlays;

    // Diagnostic telemetry for Tecpro zero-intrusion verification
    double MaxTecproIntrusionCm = 0.0;

    void AddCornerSign(const FTransform& Xf, int32 TurnNumber1Based)
    {
        CornerSignXforms.Add(Xf);
        CornerSignIndices.Add(float(FMath::Clamp(TurnNumber1Based - 1, 0, 19)));
    }

    void AddPitNumberBoard(const FTransform& Xf, int32 BoxNumber1Based)
    {
        PitNumberBoardXforms.Add(Xf);
        PitNumberBoardIndices.Add(float(FMath::Clamp(BoxNumber1Based - 1, 0, 19)));
    }

    void AddPitEngineer(const FTransform& Xf, int32 TeamPaletteIndex, bool bStanceB = false)
    {
        const float Livery = float(FMath::Abs(TeamPaletteIndex) % TrackSceneryMetrics::NumTeamLiveryPalettes);
        if (bStanceB)
        {
            PitEngineersB.Add(Xf);
            PitEngineerBLiveryIndices.Add(Livery);
        }
        else
        {
            PitEngineers.Add(Xf);
            PitEngineerLiveryIndices.Add(Livery);
        }
    }

    void AddPitCrew(const FTransform& Xf, int32 TeamPaletteIndex, bool bStanceB = false)
    {
        const float Livery = float(FMath::Abs(TeamPaletteIndex) % TrackSceneryMetrics::NumTeamLiveryPalettes);
        if (bStanceB)
        {
            PitCrewsB.Add(Xf);
            PitCrewBLiveryIndices.Add(Livery);
        }
        else
        {
            PitCrews.Add(Xf);
            PitCrewLiveryIndices.Add(Livery);
        }
    }
};

/**
 * Track 1.1 Wave 1: Continuous pure-visual beveled precast concrete gravel retaining lip extruded
 * along per-vertex terrain-conforming 3D polyline points (exposed <= 5.0 cm, buried 4.0 cm,
 * 28 cm wide, zero gaps, zero collision, eliminates 1,674 discrete ISM instances).
 */
void AppendContinuousGravelRetainingLip(
    FBatch& OutBatch,
    const TArray<FVector>& PolylinePts);

/**
 * Track 1.1 Wave 1: Outer-offset true 2D arc-length Tecpro barrier placement with outer-curve tangent
 * alignment, automatic 1.20 m single red/white modules on tight curves (R < 60 m), and analytical
 * 0.0 cm inward intrusion clamping on both track-facing corners of every block.
 */
void AppendOuterArcTecproRun(
    FWave3TrackDetails& Details,
    double StartM,
    double EndM,
    int32 SideSign,
    TFunctionRef<bool(double StationM, FVector& OutRoadCenter, FVector& OutRight2D, double& OutSafeFrontCm, double& OutGroundZCm)> EvalStation);

UStaticMesh* PublishStaticCustomDataNaniteISM(
    AActor& Owner,
    USceneComponent* Parent,
    const TCHAR* AssetPath,
    const TArray<FTransform>& Transforms,
    const TArray<float>& CustomData0,
    const FStaticISMOptions& Options);

void PublishWave3TrackDetails(
    AActor& Owner,
    USceneComponent* Parent,
    const FWave3TrackDetails& Details,
    const TCHAR* UnderstoryMatPath,
    const TCHAR* LogContext);

/** Tile camber-conforming flush timing-loop black bitumen tar cuts across a surveyed track + verge junction box. */
void AppendSurveyTimingLoop(
    FWave3TrackDetails& Details,
    const FTourCircuitSurvey& Survey,
    double StationM,
    int32 JunctionSide,
    TFunctionRef<FVector(int32 Row, double LatCm, double ZOffCm)> EvalRoad);

} // namespace TourCircuit
