#pragma once

#include "CoreMinimal.h"
#include "AI/TourAIRacecraftTypes.h"
#include "Menu/TourMenuModel.h"
#include "TourRacingDriver.h"
#include "TourRoute.h"
#include "Track/TourTrackRegistry.h"

// Pure-C++ multi-car race session model, staggered Silverstone grid builder,
// live standings/gap solver, personality telemetry accumulator, and multi-car
// racecraft perception & passing/defending engine.
// Decoupled from UObject/World so UI (Item 90) and unit tests consume it directly.
namespace TourRace
{
    enum class ECarRole : uint8
    {
        Human = 0,
        AI = 1
    };

    enum class ERacecraftState : uint8
    {
        FreeAir = 0,
        Drafting = 1,
        Overtaking = 2,
        Defending = 3,
        SideBySide = 4,
        Yielding = 5
    };

    const TCHAR* RacecraftStateName(ERacecraftState State);

    struct FDriverIdentity
    {
        int32 CarIndex = 0;
        int32 GridSlot = 0;
        FString DisplayName = TEXT("Player");
        FString ShortCode = TEXT("PLY");
        ECarRole Role = ECarRole::Human;
        TourDrive::EAIPersonality Personality = TourDrive::EAIPersonality::Balanced;
        FString VehicleId = TEXT("su7-ultra");
        FString PaintId = TEXT("lightning-yellow");
        FLinearColor AccentColor = FLinearColor(0.91f, 0.21f, 0.11f, 1.f);
    };

    struct FGridSlotSpec
    {
        FDriverIdentity Identity;
        // Signed longitudinal offset along track centerline from start/finish (m; <= 0 = behind stripe).
        double StationOffsetM = 0.0;
        // Signed lateral offset from track centerline (m; + = right, - = left).
        double LateralOffsetM = 0.0;
    };

    // Staggered FIA-style grid spacing constants on Silverstone GP start/finish straight.
    // [Source/Rationale] Silverstone start/finish width is ~14.4 m (half-width ~7.2 m);
    // 8.0 m longitudinal stagger matches FIA GT3/F1 grid boxes and +/-2.2 m lateral stagger
    // provides 4.4 m center-to-center (2.4 m clear door-to-door) separation and >3.8 m wall margin.
    inline constexpr double GridLongitudinalSpacingM = 8.0;
    inline constexpr double GridLateralStaggerM = 2.2;

    // Build grid slots for Solo, Race (Player + N AI), or Spectate (2..N AI).
    // Optional CliGridSpec supports comma-separated "Vehicle:Paint:Personality" overrides
    // (e.g. "GT3:abissale:PrecisionPace,GT3:iron-dames-83:ApexHunter").
    // Optional Survey pins multi-car slot coordinates 1:1 to that circuit's painted FIA
    // starting grid boxes (defaults to the circuit selected in MenuState).
    TArray<FGridSlotSpec> BuildGrid(const TourMenu::FMenuState& MenuState,
        const FString& CliGridSpec = FString(),
        const TourCircuit::FTourCircuitSurvey* Survey = nullptr);

    // Compute world-space spawn transform on the circuit centerline + lateral offset.
    FTransform ComputeGridTransform(const TourDrive::FRoute& Route, const FGridSlotSpec& Slot, double BaseZCm = 51.0);

    struct FCarTrackState
    {
        int32 CarIndex = 0;
        double StationM = 0.0;
        double LateralM = 0.0;
        double SpeedMps = 0.0;
        double AccelMps2 = 0.0;
        double GridLateralOffsetM = 0.0;
        double RaceElapsedS = 0.0;
        double HalfWidthM = 1.0;
        double HalfLengthM = 2.3;
        int32 LapCount = 0;
        double LapProgressM = 0.0;
        double TotalProgressM = 0.0;
        bool bLapValid = true;
        bool bRecovering = false;
        bool bStartHold = false;
        ERacecraftState RacecraftState = ERacecraftState::FreeAir;
    };

    struct FCarStanding
    {
        int32 CarIndex = 0;
        int32 Rank = 1; // 1-based live race position
        int32 LapCount = 0;
        int32 LapsBehind = 0; // Full laps behind P1 (0 when on lead lap)
        double StationM = 0.0;
        double TotalProgressM = 0.0;
        double GapToLeaderM = 0.0;
        double GapToLeaderS = 0.0;
        double SpeedKph = 0.0;
        bool bValid = true;
        bool bRecovering = false;
        ERacecraftState RacecraftState = ERacecraftState::FreeAir;
        FDriverIdentity Identity;
    };

    // Rank all cars by TotalProgressM descending and compute live gap & laps behind P1.
    void ComputeStandings(const TArray<FCarTrackState>& States, const TArray<FDriverIdentity>& Identities,
        TArray<FCarStanding>& OutStandings, double TrackLengthM = 0.0);

    // Per-car persistent hysteresis memory preventing passing-lane and defense oscillation.
    // Fixed-capacity POD (zero heap allocations per tick).
    struct FRacecraftMemory
    {
        int32 ChosenPassSign = 0; // -1 = left, +1 = right, 0 = none
        int32 TargetCarIndex = INDEX_NONE;
        double HoldTimerS = 0.0;
        double DefendHoldTimerS = 0.0;
        double DefendShiftM = 0.0;
        double LastDesiredOffsetM = 0.0;
        int32 DefendMovesUsedThisStraight = 0;
        double PrevEgoLateralM = 0.0;
        double EgoLateralVelMps = 0.0;
        bool bHasPrevEgoLat = false;
        uint32 TickCounter = 0;
        TStaticArray<TourAI::FTrackedRivalMotion, 16> RivalMotion;
    };

    struct FRacecraftDecision
    {
        ERacecraftState State = ERacecraftState::FreeAir;
        TourAI::EManeuverType Maneuver = TourAI::EManeuverType::Clear;
        TourDrive::FRacecraftInput DriverInput;
        int32 PrimaryOpponentIndex = INDEX_NONE;
        double NearestGapM = 999.0;
        double MinTtcS = 99.0;
        double AeroDraft = 0.0; // Normalized slipstream wake [0..1] forwarded to TourAero (strictly 0 beyond 70 m)
        bool bSideBySide = false;
    };

    // Wrap signed longitudinal separation (Other - Ego) onto [-TrackLengthM/2, +TrackLengthM/2).
    double WrapStationDeltaM(double EgoStationM, double OtherStationM, double TrackLengthM);

    // Pure-C++ multi-car perception & racecraft solver backed by TourAI::FTourAISpatialField.
    // Evaluates 360-degree dynamic occupancy, 2-4 s kinodynamic trajectory prediction, continuous TTC,
    // free corridor slices, realistic 65-70 m GT3 wake cone, and FIA-compliant overtaking/defending.
    FRacecraftDecision EvaluateRacecraft(
        const FCarTrackState& Ego,
        const TArray<FCarTrackState>& AllCars,
        double TrackLengthM,
        double TrackHalfWidthM,
        double PlannedLineLateralM,
        double UpcomingSignedCurvatureInvM,
        const TourDrive::FAIPersonalityProfile& Personality,
        double Dt,
        FRacecraftMemory& InOutMemory,
        const TourAI::FTrackPreviewView* TrackPreview = nullptr);

    // Live telemetry accumulator comparing personality signatures and racecraft events.
    struct FCarTelemetryStats
    {
        int32 Samples = 0;
        int32 TrailBrakeSamples = 0;
        int32 OffLineCompSamples = 0;
        int32 RacecraftActiveSamples = 0;
        int32 SideBySideSamples = 0;
        int32 OvertakeSamples = 0;
        int32 DefendSamples = 0;
        double PeakSpeedKph = 0.0;
        double MaxLateralOffsetAbsM = 0.0;
        double MaxRacecraftOffsetAbsM = 0.0;
        double TrailBrakeShareSum = 0.0;
        double BrakePedalSum = 0.0;
        double SteerRateSqSum = 0.0;
        double PrevSteer = 0.0;
        bool bHasPrevSteer = false;
        // First braking initiation station (m) in heavy Silverstone zones (Abbey, Brooklands, Stowe).
        double AbbeyBrakeStartM = -1.0;
        double BrooklandsBrakeStartM = -1.0;
        double StoweBrakeStartM = -1.0;
        // Minimum apex speed (km/h) and corner-exit speed (+60 m past apex) at Brooklands & Stowe.
        double BrooklandsMinKph = 999.0;
        double StoweMinKph = 999.0;
        double StoweExitKph = 0.0;
        int32 BrakeZoneLap = -1;

        void Reset();
        void Record(double Dt, int32 LapIndex, double StationM, double SpeedKph,
            float Throttle, float Brake, float Steer,
            const TourDrive::FDriverTelemetry& DriverTel, ERacecraftState State,
            const TourTrackRegistry::FTelemetryCornerZone* TrackZones = nullptr);
        double TrailBrakeFraction() const { return Samples > 0 ? double(TrailBrakeSamples) / Samples : 0.0; }
        double MeanTrailBrakeShare() const { return TrailBrakeSamples > 0 ? TrailBrakeShareSum / TrailBrakeSamples : 0.0; }
        double SteerRateRms() const { return Samples > 1 ? FMath::Sqrt(SteerRateSqSum / (Samples - 1)) : 0.0; }
    };
}
