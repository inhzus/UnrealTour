#pragma once
#include "CoreMinimal.h"
#include "UltraDrive.h"
#include "TourContact.h"
#include "TourBrakePlanner.h"

// Deterministic production-path braking stop-test harness and metrics.
//
// Runs full-pedal or partial-pedal stops through TourContact::Solve with the
// persistent FVehicleState (active GT3 brake package or compat rollback),
// records per-sample per-corner telemetry and computes distance, time,
// average/peak deceleration, thermal peaks, fade, ABS duty/cycles, regen,
// aero deployment, EBD and stability metrics. Used by automation tests, the
// bench CSV writer and Docs/BrakingResults.md evidence.
namespace TourBrakeValidation
{
    struct FStopScenario
    {
        FString Name = TEXT("stop");
        double StartKph = 300.;
        double EndKph = 100.;
        double Hz = 120.;
        bool bFullPedal = true;
        double Pedal = 1.;
        bool bUseSubsteps = true;
        bool bAbsEnabled = true;
        int32 Repeats = 1;
        double CooldownSeconds = 0.;
        double CooldownSpeedKph = 90.;
        bool bResetState = true;
        bool bCompat = false;
        double InitialTempC = 40.;
        double MaxSeconds = 30.;
        bool bRecordTrace = false;
        int32 SurfaceKind = -1; // TourTire ESurface override; -1 = dry default
        double Wetness = 0.;
    };

    struct FStopSample
    {
        double TimeS = 0.;
        double DistanceM = 0.;
        double SpeedMps = 0.;
        double DecelG = 0.;
        double PedalRaw = 0.;
        double PedalEffective = 0.;
        double LoadN[4] = {};
        double GripN[4] = {};
        double FxN[4] = {};
        double BrakeTorqueNm[4] = {};
        double PressureBar[4] = {};
        double SlipRatio[4] = {};
        double DiscSurfaceC[4] = {};
        double DiscBulkC[4] = {};
        double PadC[4] = {};
        double FluidC[4] = {};
        double Fade[4] = {1., 1., 1., 1.};
        double LateralUtil[4] = {};
        int32 AbsActive[4] = {};
        double DownforceN = 0.;
        double DragN = 0.;
        double AeroDeploy = 0.;
        double RegenN = 0.;
        double EbdShare = .668;
        double YawRateRadS = 0.;
        double LateralM = 0.;
        bool bAnyAbs = false;
        bool bAnyLocked = false;
    };

    struct FStopMetrics
    {
        FString Name;
        double StartKph = 0.;
        double EndKph = 0.;
        double ActualStartKph = 0.;
        double DistanceM = 0.;
        double TimeS = 0.;
        double AvgG = 0.;
        double PeakG = 0.;
        double At200mKph = 0.;
        double PeakFrontLoadN = 0.;
        double MinRearLoadN = 1.e9;
        double PeakDownforceN = 0.;
        double PeakDragN = 0.;
        double MaxAeroDeploy = 0.;
        double PeakBrakeTorqueNm = 0.;
        double PeakPressureBar = 0.;
        double PeakDiscSurfaceFrontC = 40.;
        double PeakDiscSurfaceRearC = 40.;
        double PeakDiscBulkFrontC = 40.;
        double PeakDiscBulkRearC = 40.;
        double PeakPadFrontC = 40.;
        double PeakPadRearC = 40.;
        double PeakFluidC = 40.;
        double MinFade = 1.;
        double MinFadeWarm = 1.;
        double MinPadFade = 1.;
        double MinDiscFade = 1.;
        double MinFluidFade = 1.;
        double FinalPadFrontC = 40.;
        double FinalDiscBulkFrontC = 40.;
        double FinalFluidC = 40.;
        double AbsCycles = 0.;
        double AbsDuty = 0.;
        int32 AbsActiveSamples = 0;
        int32 Samples = 0;
        double RegenEnergyJ = 0.;
        double PeakRegenN = 0.;
        double MeanEbdFrontShare = .668;
        double MaxLateralM = 0.;
        double MaxYawRadS = 0.;
        bool bAnyLocked = false;
        bool bStable = true;
        bool bFinite = true;
        bool bHitEnd = true;
        uint64 Digest = 0;
    };

    struct FStopResult
    {
        FStopScenario Scenario;
        FStopMetrics Metrics;
        TArray<FStopMetrics> Repeats;
        TArray<FStopSample> Trace;
    };

    // Flat dry track height callback for the harness.
    double FlatHeight(FVector P, double& Beyond);
    void ResetScenarioState(TourUltra::FVehicleState& State, const FStopScenario& Scenario);
    FStopMetrics RunStop(TourUltra::FVehicleState& State, const FStopScenario& Scenario,
        TArray<FStopSample>* OutTrace = nullptr);
    FStopMetrics RunCooldownAndStop(TourUltra::FVehicleState& State, const FStopScenario& Scenario,
        int32 StopIndex, TArray<FStopSample>* OutTrace = nullptr);
    void RunCooldown(TourUltra::FVehicleState& State, double SpeedKph, double Seconds,
        double Hz, bool bUseSubsteps);
    uint64 HashMetrics(const FStopMetrics& M);
    FString MetricsToJson(const FStopMetrics& M);
    bool WriteTraceCsv(const FString& Path, const TArray<FStopSample>& Trace);
    // Active planner envelope values used by gates/docs.
    double PlannerEstimate300To100M();
    // Default active/compat stop acceptance gates.
    bool CheckActiveGates(const FStopMetrics& M300100, const FStopMetrics& M3000,
        const FStopMetrics& M2000, const FStopMetrics& M1000, FString& OutFailures);
}
