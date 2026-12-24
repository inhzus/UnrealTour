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

    struct FVehicleEntry
    {
        const TCHAR* Id = TEXT("");
        const TCHAR* DisplayName = TEXT("");
        const TCHAR* ShortName = TEXT("");
        const TCHAR* CreditLine = TEXT("");
        EKind Kind = EKind::SU7Ultra;
        double MassKg = 2435.;
        // Wheel layout in centimetres (shared with FTourWheelLayout in TourCarBody.h).
        double FrontCm = 155., RearCm = 145., HalfTrackCm = 85., RadiusCm = 36.;
        // Engine and 6-speed sequential gearbox (GT3; unused by the electric SU7).
        double IdleRpm = 1200., RedlineRpm = 8600., UpshiftRpm = 8400., DownshiftRpm = 4300.;
        double PeakTorqueNm = 570., TorquePeakRpm = 6500.;
        double PeakPowerW = 470700., PowerPeakRpm = 8250.;
        double GearRatios[6] = {2.85, 1.95, 1.48, 1.20, 1.00, 0.86};
        double FinalDrive = 4.37;
        double DrivetrainEfficiency = 0.92;
        double ShiftTimeS = 0.04;
        double EngineBrakeNm = 55.;
        // Fixed-wing aero map (GT3).
        double BaseCdA = 0.95, BaseClA = 2.40, FrontAeroBalance = 0.44;
        // Published catalogue dimensions (metres, for docs/HUD).
        double LengthM = 0., WidthM = 0., HeightM = 0., WheelbaseM = 0.;

        bool bGT3() const { return Kind == EKind::HuracanGT3; }
    };

    UNREALTOUR_API const TArray<FVehicleEntry>& All();
    UNREALTOUR_API FString NormalizeId(const FString& Raw);
    UNREALTOUR_API const FVehicleEntry* Find(const FString& IdOrAlias);
    UNREALTOUR_API const FVehicleEntry& Selected();
    UNREALTOUR_API const FVehicleEntry& ByKind(EKind Kind);
    UNREALTOUR_API TourUltra::FVehicleProfile MakeProfile(const FVehicleEntry& Entry);
}
