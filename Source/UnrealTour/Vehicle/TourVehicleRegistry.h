#pragma once

#include "CoreMinimal.h"
#include "Physics/UltraDrive.h"
#include "Physics/TourVehicle.h"

// Selectable vehicle catalogue for UnrealTour.
//
// Selection is driven by the -TourCar=<id> command-line switch (for example
// `Play.cmd -TourCar=GT3`). The default remains SU7 so every existing launch
// path, test and benchmark keeps its original behaviour. The main-menu /
// settings UI can list All() and pass the chosen Id to the game launch as
// -TourCar=<Id>; see Docs/GT3Vehicle/Vehicle.md for the hook notes.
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
    // X=[-199.0, +269.0] cm (1.6 mm exposed front nose vs +391.6 mm before;
    // 1.8 mm rear air-box vs 311.8 mm before) while keeping CG & inertia at (0,0,0).
    inline const FVector Gt3CollisionCenterOffsetCm(35.0, 0.0, 0.0);

    enum class EKind : uint8
    {
        SU7Ultra = 0,
        HuracanGT3 = 1,
    };

    struct FVehicleEntry : TourUltra::FVehicleProfile
    {
        const TCHAR* Id = TEXT("");
        const TCHAR* DisplayName = TEXT("");
        const TCHAR* ShortName = TEXT("");
        const TCHAR* CreditLine = TEXT("");
        EKind Model = EKind::SU7Ultra;
        const TCHAR* Category = TEXT("Performance EV");
        const TCHAR* Drivetrain = TEXT("AWD");
        const TCHAR* DriveLog = TEXT("Ultra2025");
        const TCHAR* Finish = TEXT("Yellow");
        const TCHAR* SourceUrl = TEXT("");
        const TCHAR* Adaptation = TEXT("");
        const TCHAR* AssetRoot = TEXT("");
        double CameraScale = 1., BodyCentreCm = 0.;
        // Authoritative longitudinal distance from actor origin (CG) forward (+X) to front nose/splitter tip (cm).
        double FrontNoseAheadCm = 0.;
        double LengthM = 0., WidthM = 0., HeightM = 0.;
        FVector CollisionExtentCm = FVector::ZeroVector;
        FVector CollisionCenterOffsetCm = FVector::ZeroVector;
        // Visual wheel alignment & arch envelope (deg / m; negative camber leans wheel top inboard).
        double StaticFrontCamberDeg = 0.;
        double StaticRearCamberDeg = 0.;
        double VisualArchBumpMaxFrontM = TourVehicle::TravelLimit;
        double VisualArchBumpMaxRearM = TourVehicle::TravelLimit;
        bool bRenderDynamicCamber = false;
        TArray<FString> Aliases;

        double ResolvedFrontNoseAheadCm() const
        {
            return FrontNoseAheadCm > 0.0 ? FrontNoseAheadCm : (BodyCentreCm + 0.5 * LengthM * 100.0);
        }

        // Standard split meshes use the same corner order as the contact solver.
        FString AssetPath(const TCHAR* Prefix, const TCHAR* Part, int32 Corner = INDEX_NONE) const;
    };

    UNREALTOUR_API const TArray<FVehicleEntry>& All();
    UNREALTOUR_API FString NormalizeId(const FString& Raw);
    UNREALTOUR_API const FVehicleEntry* Find(const FString& IdOrAlias);
    UNREALTOUR_API const FVehicleEntry& Selected();
    UNREALTOUR_API const FVehicleEntry& ByKind(EKind Kind);
    UNREALTOUR_API TourUltra::FVehicleProfile MakeProfile(const FVehicleEntry& Entry);
}
