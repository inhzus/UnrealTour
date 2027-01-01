#pragma once

#include "CoreMinimal.h"
#include "TourVehiclePbrContract.h"
#include "TourVehicleTypes.h"
#include "Physics/TourCollisionModel.h"
#include "Physics/UltraDrive.h"
#include "Physics/TourVehicle.h"

// Selectable vehicle catalogue for UnrealTour.
//
// Selection is driven by the -TourCar=<id> command-line switch (for example
// `Play.cmd -TourCar=GT3` or `Play.cmd -TourCar=Porsche992GT3R`). The default
// remains SU7 so every existing launch path, test and benchmark keeps its
// original behaviour.
namespace TourVehicleRegistry
{
    // [Source/Rationale] Untouched Xiaomi SU7 Ultra Chaos box half-extents (cm),
    // centered at actor CG origin (4.88 m x 1.96 m x 0.66 m).
    inline const FVector DefaultSU7CollisionExtentCm(244.0, 98.0, 33.0);
    // [Source/Rationale] Lamborghini Huracan GT3 EVO2 Chaos box half-extents (cm),
    // calibrated to SM_GT3_Shell UE bounds X=[-198.82, +269.16] cm (manifest [-198.54, +267.44] cm),
    // body width 205 cm (excl. mirrors), sill-to-belt height 64 cm: half-extents (234.0, 102.5, 32.0) cm.
    inline const FVector Gt3CollisionExtentCm(234.0, 102.5, 32.0);
    // [Source/Rationale] Huracan GT3 EVO2 geometric body midpoint offset (+35.0 cm
    // forward of the 42/58 physical CG origin): places welded collision hull at
    // X=[-199.0, +269.0] cm while keeping CG & inertia at (0,0,0).
    inline const FVector Gt3CollisionCenterOffsetCm(35.0, 0.0, 0.0);
    // [Source/Rationale] Porsche 911 GT3 R (992) Chaos box half-extents (cm),
    // calibrated to SM_Porsche992GT3R_Shell UE bounds (Docs/Vehicles/Porsche992GT3R/Model-Spec.md):
    // body X=[-205.14, +261.79] cm, width 204.91 cm, sill-to-belt 64 cm.
    inline const FVector Porsche992GT3RCollisionExtentCm(233.46, 102.45, 32.0);
    inline const FVector Porsche992GT3RCollisionCenterOffsetCm(28.33, 0.0, 0.0);
    // [Source/Rationale] Mercedes-AMG GT3 Evo (#3 Red Bull) Chaos box half-extents (cm),
    // calibrated to SM_MercedesAmgGT3Evo_Shell UE bounds (Docs/Vehicles/MercedesAmgGT3Evo/Model-Spec.md):
    // shell X=[-237.37, +225.71] cm, width 204.77 cm, sill-to-belt 64 cm.
    inline const FVector MercedesAmgGT3EvoCollisionExtentCm(231.54, 102.39, 32.0);
    inline const FVector MercedesAmgGT3EvoCollisionCenterOffsetCm(-5.83, 0.0, 0.0);
    // [Source/Rationale] BMW M4 GT3 (#46 Team WRT Rossi) Chaos box half-extents (cm),
    // calibrated to SM_BmwM4GT3_Shell UE bounds (Docs/Vehicles/BmwM4GT3/Model-Spec.md):
    // body X=[-254.12, +237.03] cm (excl. rear wing overhang), body width 203.11 cm, sill-to-belt 64 cm.
    inline const FVector BmwM4GT3CollisionExtentCm(245.58, 101.56, 32.0);
    inline const FVector BmwM4GT3CollisionCenterOffsetCm(-8.55, 0.0, 0.0);
    // [Source/Rationale] McLaren 720S GT3 (#70 Inception) Chaos box half-extents (cm),
    // calibrated to SM_McLaren720SGT3_Shell UE bounds (Docs/Vehicles/McLaren720SGT3/Model-Spec.md):
    // body X=[-189.86, +269.17] cm (excl. rear wing overhang), body width 209.55 cm, sill-to-belt 64 cm.
    inline const FVector McLaren720SGT3CollisionExtentCm(229.52, 104.78, 32.0);
    inline const FVector McLaren720SGT3CollisionCenterOffsetCm(39.66, 0.0, 0.0);

    // [ACES/Lighting Rationale] ACES Filmic (AP1) +0.32 EV / SunIntensity=11.4 brake-light
    // emissive calibration constants (linear emissive multipliers; BloomThreshold = 1.45).
    // Idle DRL values keep total linear radiance <= ~0.85 (rich deep ruby, zero orange skew).
    // Peak brake values trigger clean crimson bloom (> 1.45) without yellow-orange clipping.
    inline constexpr float HuracanBrakeLightIdleEmissive = 0.72f;     // linear multiplier, Huracan GT3 rear Y-motif DRL (recessed under decklid)
    inline constexpr float HuracanBrakeLightPeakEmissive = 3.80f;     // linear multiplier, Huracan GT3 full braking vivid crimson flare
    inline constexpr float Porsche992BrakeLightIdleEmissive = 0.50f;  // linear multiplier, Porsche 992 horizontal DRL lightbar
    inline constexpr float Porsche992BrakeLightPeakEmissive = 3.80f;  // linear multiplier, Porsche 992 outer brake clusters + bar
    inline constexpr float MercedesAmgBrakeLightIdleEmissive = 0.56f; // linear multiplier, AMG GT3 Evo horizontal red DRL blades
    inline constexpr float MercedesAmgBrakeLightPeakEmissive = 3.80f; // linear multiplier, AMG GT3 Evo outer brake clusters + DRL
    inline constexpr float BmwM4BrakeLightIdleEmissive = 0.56f;       // linear multiplier, BMW M4 GT3 outer G82 OLED DRL blades
    inline constexpr float BmwM4BrakeLightPeakEmissive = 3.80f;       // linear multiplier, BMW M4 GT3 inner trunk brake clusters + OLED
    inline constexpr float McLaren720SBrakeLightIdleEmissive = 0.56f; // linear multiplier, McLaren 720S curved LED tail blade DRL
    inline constexpr float McLaren720SBrakeLightPeakEmissive = 3.80f; // linear multiplier, McLaren 720S outer brake clusters + blade
    // SU7 Ultra rear emitters sit behind 82.6%-opaque M_Glazing (17.4% transmission):
    // 2.0f -> ~0.35 transmitted idle ruby halo; 9.5f -> ~1.65 transmitted vivid crimson 3rd brake & inner blades.
    inline constexpr float Su7TailLightIdleGlow = 2.00f;              // M_Coachwork Glow scalar, SU7 main halo idle DRL
    inline constexpr float Su7TailLightPeakGlow = 7.00f;              // M_Coachwork Glow scalar, SU7 main halo under braking
    inline constexpr float Su7TailBrakeIdleGlow = 0.00f;              // M_Coachwork Glow scalar, SU7 3rd brake & brake chambers off
    inline constexpr float Su7TailBrakePeakGlow = 9.50f;              // M_Coachwork Glow scalar, SU7 3rd brake & brake chambers peak
    inline constexpr float Su7TailLensReflectorGlow = 0.00f;          // M_Coachwork Glow scalar, passive lower-bumper reflectors (never lit)

    // Backward-compatible alias for the canonical ETourVehicleId enum.
    using EKind = ETourVehicleId;

    struct FVehiclePaintDescriptor
    {
        const TCHAR* Id = TEXT("");
        const TCHAR* Name = TEXT("");
        const TCHAR* NameZh = TEXT("");
        ELiveryKind Kind = ELiveryKind::FactoryPaint;
        FLinearColor Color = FLinearColor::White;
        FLinearColor AccentColor = FLinearColor(0.02f, 0.02f, 0.025f, 1.f);
        float Metallic = 0.f;
        float Roughness = 0.20f;
        float Coat = TourVehiclePbr::GlossCoatWeight;
        float CoatRoughness = TourVehiclePbr::GlossCoatRoughness;
        float FlakeStrength = 0.35f;
        bool bShowStripe = false;
        bool bUniqueOnGrid = false;
        uint8 HueBucket = 0; // 0=Neutral, 1=Red, 2=Orange, 3=Yellow, 4=Green, 5=Blue, 6=Pink/Purple
        const TCHAR* BodyBaseColorPath = nullptr;
        const TCHAR* GlassBaseColorPath = nullptr;
        FLinearColor CaliperColor = FLinearColor(-1.f, -1.f, -1.f, 0.f); // SU7 curated caliper override (A <= 0 = default)
        ETourPaintFinishClass FinishClass = ETourPaintFinishClass::GlossClearCoat;
    };

    // Visuals 3.2A: Authoritative per-vehicle under-chassis grounding & wet-specular
    // occlusion footprint in 1:1 CG-local centimeters (mapped to M_ContactAO 580 x 300 cm box).
    struct FTourContactFootprintSpec
    {
        float CoreCenterXCm = 14.0f;           // Floorpan/splitter/diffuser core center X (cm)
        float CoreHalfLengthCm = 180.0f;       // Floorpan half-length (cm; recessed behind diffuser per Item 237)
        float CoreHalfWidthCm = 72.0f;         // Floorpan half-width (cm)
        float CoreCornerRadiusCm = 26.0f;      // Rounded floorpan corner radius (cm)
        float FrontAxleXCm = 138.0f;           // Front axle X relative to CG (cm)
        float RearAxleXCm = -132.0f;           // Rear axle X relative to CG (cm)
        float HalfTrackCm = 82.0f;             // Physical tire center half-track (cm)
        float TirePatchHalfLengthCm = 31.0f;   // Tire contact patch longitudinal half-length (cm)
        float TirePatchHalfWidthCm = 16.5f;    // Tire contact patch lateral half-width (cm)
        float SkirtPaddingCm = 10.0f;          // Soft sill hemispherical skirt pad (cm)
        float WetSpecularDamp = 1.0f;          // 0..1 wet-asphalt indirect specular damping strength
        float WetCoreOpacityBoost = 0.22f;     // Extra inner-cavity occlusion when GlobalWetness -> 1
    };

    // Visuals 3.2B: Authoritative per-GT3 endurance windshield wiper pivot, glass plane & cleared-arc spec
    // in 1:1 CG-local centimeters (verified against SM_*_Shell LOD0 GLASS vertices; strictly disabled on SU7 EV).
    struct FTourWiperSpec
    {
        bool bHasWiper = false;
        FVector PivotLocalCm = FVector::ZeroVector;        // Base cowl pivot on windscreen centerline (+1.4 cm normal lift)
        FVector GlassNormalLocal = FVector(0.42, 0.0, 0.91); // Outward unit normal of front windscreen
        FVector GlassUpLocal = FVector(-0.91, 0.0, 0.42);  // Unit vector pointing up along windscreen slope
        float BladeStartCm = 10.0f;                        // Arm hub standoff before rubber blade begins (cm)
        float BladeLengthCm = 66.0f;                       // Total arm + blade length (cm)
        float ClearedArcInnerCm = 14.0f;                   // Inner cleared-arc radius (cm)
        float ClearedArcOuterCm = 68.0f;                   // Outer cleared-arc radius (cm)
        float ParkAngleDeg = -56.0f;                       // Parked lower-cowl angle in Dry/Showroom/Stability (deg)
        float SweepMinDeg = -56.0f;                        // Left-side sweep limit (deg from windscreen centerline)
        float SweepMaxDeg = 56.0f;                         // Right-side sweep limit (deg from windscreen centerline)
        bool bHasBakedStaticWiper = false;                 // Contender A P0-5: true when SM_*_Shell already bakes a static blade (prevents double-wiper!)
    };

    // Data-driven visual, asset-mounting, wheel-layout, collision, and lighting geometry spec.
    // Shared cleanly by ATourCarBody, ATourMenuStage, TourCircuitSurvey, TourContactSim, and Mode.
    struct FTourVehicleGeometrySpec
    {
        bool bUsesSplitStaticPackage = false; // true = 9-mesh Shell + 4xWheel + 4xBrake + MI_*_BrakeLight
        bool bHasCombustionExhaust = false;   // true on FIA GT3 ICE cars; strictly false on Xiaomi SU7 Ultra EV!
        const TCHAR* AssetRoot = TEXT("");    // e.g. "/Game/Vehicle/GT3" or "/Game/Vehicle/Porsche992GT3R"
        const TCHAR* AssetPrefix = TEXT("");  // e.g. "GT3" or "Porsche992GT3R"
        const TCHAR* BrakeLightMaterialPart = TEXT("BrakeLight");
        const TCHAR* BrakeLightEmissiveParam = TEXT("EmissiveStrength");
        float BrakeLightIdleEmissive = HuracanBrakeLightIdleEmissive;
        float BrakeLightPeakEmissive = HuracanBrakeLightPeakEmissive;

        FTourWheelLayout WheelLayout = SU7Layout;
        // Physical tire tread widths in SI meters (RFC Item 198 Section 1.5; synced from WheelLayout).
        double FrontTireWidthM = 0.265;
        double RearTireWidthM = 0.305;
        double StaticShellLiftM = 0.0;        // Vertical shell lift in ATourCarBody::BeginPlay (m)
        double CameraScale = 1.0;
        double BodyCentreCm = 0.0;
        double RearSightlineLiftCm = 95.0;
        // Authoritative longitudinal distance from actor origin (CG) forward (+X) to front nose/splitter tip (cm).
        double FrontNoseAheadCm = 0.0;
        // Data-driven per-vehicle headlamp lens center in chassis-local cm (+X forward, +Y right half-track, Z above CG).
        // Left headlamp uses (X, -Y, Z); right headlamp uses (X, +Y, Z). Replaces legacy hardcoded Z=+52 cm flashlight mount.
        FVector HeadlightLocalOffsetCm = FVector(228.0, 68.0, 14.0);
        double LengthM = 0., WidthM = 0., HeightM = 0.;
        FVector CollisionExtentCm = FVector::ZeroVector;
        FVector CollisionCenterOffsetCm = FVector::ZeroVector;
        // Wave 1B: 16-vertex boat-tapered chamfered convex hull (CG-local cm, bContributeToMass=false).
        TourCollisionModel::FChamferedHullSpec ChamferedHullSpec;
        // Visuals 3.2A: Exact per-chassis grounding & wet-specular occlusion footprint (1:1 CG-local cm).
        FTourContactFootprintSpec ContactFootprint;
        // Visuals 3.2B: Per-GT3 endurance windshield wiper geometry & cleared-arc spec (disabled on SU7 EV).
        FTourWiperSpec WiperSpec;
        // Visual wheel alignment & arch envelope (deg / m; negative camber leans wheel top inboard).
        double StaticFrontCamberDeg = 0.;
        double StaticRearCamberDeg = 0.;
        double VisualArchBumpMaxFrontM = TourVehicle::TravelLimit;
        double VisualArchBumpMaxRearM = TourVehicle::TravelLimit;
        bool bRenderDynamicCamber = false;

        double ResolvedFrontNoseAheadCm() const
        {
            return FrontNoseAheadCm > 0.0 ? FrontNoseAheadCm : (BodyCentreCm + 0.5 * LengthM * 100.0);
        }

        double TireWidthForCorner(int32 Corner) const
        {
            return (Corner >= 2 && RearTireWidthM > 0.0) ? RearTireWidthM : FrontTireWidthM;
        }

        // Standard split meshes use the same corner order as the contact solver (0=FL, 1=FR, 2=RL, 3=RR).
        FString AssetPath(const TCHAR* Prefix, const TCHAR* Part, int32 Corner = INDEX_NONE) const;
    };

    struct FVehicleEntry : TourUltra::FVehicleProfile, FTourVehicleGeometrySpec, FTourVehicleHudMetadata
    {
        const TCHAR* Id = TEXT("");           // Stable CLI/registry ID (e.g. "SU7", "GT3", "Porsche992GT3R")
        const TCHAR* MenuId = TEXT("");       // Stable Menu/INI slug (e.g. "su7-ultra", "huracan-gt3", "porsche-992-gt3-r")
        ETourVehicleId Model = ETourVehicleId::Su7Ultra;
        ETourAudioProfileId AudioProfile = ETourAudioProfileId::EvSu7Ultra;

        // UI & Localization-Clean Metadata (eliminates hardcoded 2-car strings in Menu/Slate).
        const TCHAR* Brand = TEXT("");        // e.g. "XIAOMI", "LAMBORGHINI", "PORSCHE"
        const TCHAR* BannerTag = TEXT("");    // e.g. "ELECTRIC", "GT3"
        const TCHAR* HeroTitle = TEXT("");    // e.g. "SU7 Ultra", "Huracán GT3", "911 GT3 R"
        const TCHAR* DisplayName = TEXT("");
        const TCHAR* ShortName = TEXT("");
        const TCHAR* CreditLine = TEXT("");
        const TCHAR* Category = TEXT("Performance EV");
        const TCHAR* Drivetrain = TEXT("AWD");
        const TCHAR* DrivetrainLabel = TEXT("Tri-motor AWD");
        const TCHAR* EngineLayout = TEXT("");     // e.g. "Front-Mid 51/49", "Front 50/50", "Mid 42/58"
        const TCHAR* Aspiration = TEXT("");       // e.g. "Naturally Aspirated", "Twin-Turbocharged", "Electric"
        const TCHAR* PhysicsLabel = TEXT("TourUltra envelope  /  active physics");
        const TCHAR* DriveLog = TEXT("Ultra2025");
        const TCHAR* Finish = TEXT("Yellow");
        const TCHAR* SourceUrl = TEXT("");
        const TCHAR* Adaptation = TEXT("");
        double DisplayZeroTo100S = 2.39;
        double DisplayTopSpeedKph = 362.0;
        // Optional authentic UI/Showroom metadata overrides (0 = derive directly from live physics profile).
        // Lets Wave 0 show real-world FIA GT3 specs in Garage while physics/visuals cleanly delegate to Huracan GT3 fallback.
        double DisplayPeakPowerKw = 0.0;
        double DisplayTorqueNm = 0.0;
        double DisplayMassKg = 0.0;
        double DisplayWheelbaseM = 0.0;
        bool bUsesTemporaryFallbackAssets = false; // True in Wave 0 until Wave 1A drops dedicated /Game/Vehicle/<Car>/ assets

        // Driver control / steering ergonomics (replaces hardcoded bGT3 ? 26 : 31 ternaries).
        double SteerMaxLockDeg = 31.0;
        double SteeringRatio = 13.5;
        double EstMaxLatG = 1.55;

        TArray<FVehiclePaintDescriptor> Paints;
        TArray<FString> PreferredAiPaintOrder;
        TArray<FString> Aliases;

        const FTourVehicleGeometrySpec& GeometrySpec() const { return *this; }
        const FTourVehicleHudMetadata& HudMetadata() const { return *this; }
    };

    using FTourVehicleSpec = FVehicleEntry;

    UNREALTOUR_API const TArray<FVehicleEntry>& All();
    UNREALTOUR_API FString NormalizeId(const FString& Raw);
    UNREALTOUR_API const FVehicleEntry* Find(const FString& IdOrAlias);
    UNREALTOUR_API const FVehicleEntry& Selected();
    UNREALTOUR_API const FVehicleEntry& ByKind(ETourVehicleId Kind);
    UNREALTOUR_API const FVehicleEntry& GetVehicleSpec(ETourVehicleId Id);
    UNREALTOUR_API TArray<const FVehicleEntry*> ByClass(ETourVehicleClass Class);
    UNREALTOUR_API TourUltra::FVehicleProfile MakeProfile(const FVehicleEntry& Entry);
}
