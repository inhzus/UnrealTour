#pragma once

#include "CoreMinimal.h"
#include "Physics/UltraDrive.h"

// Selectable vehicle catalogue for UnrealTour.
//
// Selection is driven by the -TourCar=<id> command-line switch (for example
// `Play.cmd -TourCar=GT3`). The default remains SU7 so every existing launch
// path, test and benchmark keeps its original behaviour. The main-menu /
// settings UI can list All() and pass the chosen Id to the game launch as
// -TourCar=<Id>; see Docs/GT3Vehicle/Vehicle.md for the hook notes.
namespace TourVehicleRegistry
{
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
