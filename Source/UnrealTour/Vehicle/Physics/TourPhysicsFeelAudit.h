#pragma once
#include "CoreMinimal.h"
#include "../TourVehicleTypes.h"

// Physics 2.0 Wave 1: Read-Only Physics Feel & Health Audit (`TourPhysicsFeelAudit`).
//
// Deterministic, world-independent, headless (-NullRHI) diagnostic suite covering
// the 6 core driver-feel & engineering-health dimensions:
//   1. Steering Honesty (80 / 150 / 240 km/h full-stick per-layer angle truncation)
//   2. Trail-Braking Linearity (5%-35% light-pedal monotonicity & Bosch M5 ABS onset)
//   3. FFB Richness & Clipping Rate (400 Hz high-speed corner clipping & kerb/hop SNR)
//   4. Kerb Wheel-Hop Baseline (49.5 mm serrated kerb tire-load ripple — Wave 1 vs Wave 2)
//   5. 5-Car GT3 Cornering Character (turn-in yaw gain, apex balance, exit slip tolerance)
//   6. 960 Hz Perf, Force Ledger, Unified Wear SSOT & FVehicleState Cold-Field Audit
//
// Pure read-only diagnostics: zero mutation of global/persistent settings, zero
// UWorld/GPU dependencies, zero heap allocations in inner 960 Hz solver loops.
namespace TourPhysicsFeelAudit
{
    namespace Constants
    {
        inline constexpr double Dt960S = 1.0 / 960.0;                  // s, canonical 960 Hz inner physics step [Real]
        inline constexpr double Dt60S = 1.0 / 60.0;                    // s, 60 Hz outer frame interval (16 substeps) [Real]
        inline constexpr int32 SubstepsPer60HzFrame = 16;              // count, 960 / 60 substeps per frame [Real]
        inline constexpr double KphPerMps = 3.6;                       // (km/h)/(m/s), SI speed conversion [Real]
        inline constexpr double GravityMps2 = 9.81;                    // m/s^2, standard gravitational acceleration [Real]
        inline constexpr double Gt3BodyHeightM = 0.64;                 // m, FIA GT3 sill-to-belt inertia box height [Real]
        inline constexpr double InitialCgHeightM = 0.50;               // m, level static CG height for flat-road probes [Real]

        // Metric 1: Steering Honesty probe speeds & gamepad filter defaults
        inline constexpr double SteerProbeSpeedsKph[3] = { 80.0, 150.0, 240.0 }; // km/h, low/mid/high speed checks [Tuned]
        inline constexpr double DefaultGamepadDeadzone = 0.08;         // dimensionless, TourSettings default deadzone [Real]
        inline constexpr double DefaultGamepadCurveExp = 1.0;          // dimensionless, TourSettings default curve [Real]
        inline constexpr double DefaultGamepadQuadraticMix = 0.48;     // dimensionless, TourModeDrive gamepad mix [Real]
        inline constexpr double SteerTransientWindowS = 0.150;         // s (150 ms), gamepad turn-in response window [Tuned]
        inline constexpr double CountersteerTestSideslipDeg = 6.0;     // deg, sideslip angle verifying full unlock [Real]

        // Metric 2: Trail-Braking Linearity probe parameters
        inline constexpr double TrailBrakeSpeedKph = 160.0;            // km/h, typical GT3 trail-braking entry speed [Real]
        inline constexpr double TrailBrakeStartPct = 5.0;              // %, start of light trail-braking sweep [Tuned]
        inline constexpr double TrailBrakeEndPct = 35.0;               // %, end of light trail-braking sweep [Tuned]
        inline constexpr double TrailBrakeStepPct = 5.0;               // %, sweep step spacing [Tuned]
        inline constexpr double GamepadDefaultBrakeGamma = 1.55;       // dimensionless, gamepad progressive brake curve [Real]
        inline constexpr double BrakePreSettleS = 0.25;                // s, flat-road suspension settle before brake apply [Tuned]
        inline constexpr double BrakeSettleS = 0.20;                   // s, hydraulic pressure settle per probe point [Tuned]

        // Metric 3: High-speed corner FFB richness & clipping probe parameters
        inline constexpr double FfbCornerSpeedKph = 190.0;             // km/h, high-downforce cornering probe speed [Real]
        inline constexpr double FfbCornerSteerDeg = 3.2;               // deg, road-wheel angle for ~2.0+ g corner [Tuned]
        inline constexpr double FfbClipThreshold = 0.98;               // dimensionless, |FfbNormalized| clipping threshold [Tuned]
        inline constexpr double FfbSteadyDurationS = 1.50;             // s, steady high-speed cornering window [Tuned]
        inline constexpr double FfbKerbStrikeDurationS = 0.50;         // s, kerb-strike overlay measurement window [Tuned]

        // Metric 4: 49.5 mm serrated kerb wheel-hop baseline (FIA/Silverstone kerb)
        inline constexpr double KerbHeightMm = 49.5;                   // mm, FIA serrated kerb peak height [Real]
        inline constexpr double KerbToothPitchM = 0.60;                // m, longitudinal serrated kerb tooth spacing [Real]
        inline constexpr double KerbStripStartM = 12.0;                // m, straight run-in before kerb contact [Tuned]
        inline constexpr double KerbStripLengthM = 18.0;               // m, serrated kerb strip length [Tuned]
        inline constexpr double KerbProbeSpeedsKph[2] = { 120.0, 180.0 }; // km/h, medium & fast kerb strike speeds [Real]

        // Metric 5: 5-Car GT3 cornering character standardized maneuver
        inline constexpr double CharEntrySpeedKph = 140.0;             // km/h, medium-fast corner entry speed [Real]
        inline constexpr double CharSteerStepDeg = 3.0;                // deg, standardized front road-wheel step steer [Tuned]
        inline constexpr double CharTurnInWindowS = 0.35;              // s, initial turn-in yaw response window [Tuned]
        inline constexpr double CharApexWindowS = 1.25;                // s, steady mid-corner balance window [Tuned]
        inline constexpr double CharExitWindowS = 1.00;                // s, progressive throttle-exit window [Tuned]
        inline constexpr double CharExitThrottle = 0.85;               // dimensionless, corner-exit throttle application [Tuned]

        // Metric 6: 960 Hz performance & ledger budgets
        inline constexpr int32 PerfWarmupSubsteps = 128;               // count, cache warmup iterations [Tuned]
        inline constexpr int32 PerfMeasureSubsteps = 1920;             // count, 2.0 s of 960 Hz single-car timing [Tuned]
        inline constexpr int32 BatchCarCount = 12;                     // count, full 12-car grid concurrency check [Real]
        inline constexpr int32 BatchMeasureFrames = 10;                // count, averaged 60 Hz batch frames (160 substeps/car) [Tuned]
        inline constexpr double SingleStepBudgetUs = 20.0;             // us/step, Physics 2.0 single-car 960 Hz budget [Real]
        inline constexpr double Batch12CarBudgetMs = 2.5;              // ms/frame, Physics 2.0 12-car 60 Hz frame budget [Real]
    }

    // 1. Steering Honesty per-speed layer breakdown
    struct FSteeringHonestyRow
    {
        double SpeedKph = 0.;
        double StaticMaxLockDeg = 0.;      // Layer 0: vehicle static steering lock
        double AfterCurveNorm = 0.;        // Layer 1: ApplyCurve(1.0) normalized stick
        double PhysicalLimitDeg = 0.;      // Layer 2: PhysicalSteerLimitDeg(V)
        double HighSpeedScale = 1.;        // Layer 3: HighSpeedAuthorityScale(V)
        double SteadyTargetDeg = 0.;       // Layer 2 * Layer 3 steady road-wheel lock
        double After150msDeg = 0.;         // Layer 4: StepSteer after 150 ms ramp
        double CountersteerUnlockDeg = 0.; // Lock recovered when countersteering at 6 deg beta
        double SpeedEnvelopeCutPct = 0.;   // % trimmed from static lock by PhysicalSteerLimitDeg
        double HighSpeedTaperCutPct = 0.;  // % trimmed from PhysicalLimitDeg by HighSpeedAuthorityScale
        double TotalSteadyCutPct = 0.;     // % total reduction from static lock to steady target
    };

    // 2. Trail-Braking Linearity point & curve summary
    struct FTrailBrakePoint
    {
        double PedalPct = 0.;
        double ShapedPedal = 0.;
        double FrontPressureBar = 0.;
        double DecelG = 0.;
        bool bAbsActive = false;
    };

    struct FTrailBrakeCurveReport
    {
        double BrakeGamma = 1.0;
        TArray<FTrailBrakePoint> LightZonePoints; // 5%..35% in 5% increments
        bool bStrictlyMonotonic = true;
        double MinStepDeltaG = 0.;
        double MaxStepDeltaG = 0.;
        double LinearityR2 = 0.;           // R^2 fit over active 5%-35% light-braking window
        double EffectiveDeadzonePct = 0.;  // lowest pedal % producing > 0.1 bar hydraulic pressure
        double AbsOnsetPedalPct = 100.;    // lowest pedal % triggering Bosch M5 ABS
        double DecelAt10PctG = 0.;
        double DecelAt25PctG = 0.;
        double DecelAt35PctG = 0.;
    };

    // 3. FFB Richness & Clipping per GT3 car
    struct FFfbCarAuditRow
    {
        ETourVehicleId VehicleId = ETourVehicleId::HuracanGt3;
        FString CarName;
        double PeakTorqueNm = 0.;
        double MeanAbsTorqueNm = 0.;
        double PeakFfbNorm = 0.;
        double ClipRatioPct = 0.;          // % of samples with |FfbNormalized| >= 0.98
        double KerbChannelPeakNm = 0.;     // kerb strike peak channel amplitude
        double ModalChannelPeakNm = 0.;    // wheel-modal hop peak channel amplitude
        double DetailToMainSnrDb = 0.;     // 20 * log10(DetailPeak / Max(0.1, MeanAbsTorqueNm))
    };

    // 4. Kerb Wheel-Hop Baseline (49.5 mm serrated kerb, Wave 1 pre-2-DOF reference)
    struct FKerbHopBaselineRow
    {
        double SpeedKph = 0.;
        double StaticCornerLoadN = 0.;
        double MinTireLoadN = 0.;          // min vertical load fed to MF6.2
        double MaxTireLoadN = 0.;          // max vertical load fed to MF6.2
        double LoadRipplePct = 0.;         // (Max - Min) / Static * 100
        double UnsprungExcursionMm = 0.;   // peak |UnsprungZ| during kerb strike
        double PeakUnsprungLoadN = 0.;     // peak UnsprungTireLoadN (wheel-side contact load)
        double MinUnsprungLoadN = 0.;      // min UnsprungTireLoadN (unloading trough)
        double UnsprungRipplePct = 0.;     // (MaxUnsprung - MinUnsprung) / Static * 100
        double UnloadDurationMs = 0.;      // ms where MF6.2 LoadN drops < 75% static load
    };

    // 5. 5-Car GT3 Cornering Character comparison
    struct FGt3CharacterRow
    {
        ETourVehicleId VehicleId = ETourVehicleId::HuracanGt3;
        FString CarName;
        double TurnInYawGainDpsPerDeg = 0.; // peak yaw rate / steer deg in first 0.35 s
        double ApexLatG = 0.;               // steady mid-corner lateral accel (g)
        double ApexSlipDiffDeg = 0.;        // |alpha_front| - |alpha_rear| (+ understeer, - oversteer)
        double ExitPeakRearSlip = 0.;       // peak rear longitudinal slip ratio under 85% exit throttle
        double ExitPeakSideslipDeg = 0.;    // peak body sideslip angle on corner exit
        double ExitPeakTcCutPct = 0.;       // peak TC intervention % on exit
    };

    // 6. 960 Hz Performance, Force Ledger, Unified Wear SSOT & State Footprint
    struct FPerfAndIntegrityAudit
    {
        double SingleStepAvgUs = 0.;
        double SingleStepP99Us = 0.;
        double Batch12CarFrameMs = 0.;      // 12 cars x 16 substeps (one 60 Hz frame)
        int32 LedgerChecks = 0;
        int32 LedgerFailures = 0;
        double WearSsotMaxDivergence = 0.;  // max |TS.Wear - MeanZoneWear| across GT3 stint
        double WearInnerOuterDelta = 0.;    // asymmetric 3-zone wear spread under cambered load
        int32 FfbSnapshotBytes = 0;
        int32 VehicleStateBytes = 0;
        int32 LegacyCompatBrakesBytes = 0;
    };

    struct FFeelAuditReport
    {
        TArray<FSteeringHonestyRow> SteeringHonesty;
        FTrailBrakeCurveReport TrailBrakeLinear;
        FTrailBrakeCurveReport TrailBrakeGamepad;
        TArray<FFfbCarAuditRow> FfbCars;
        TArray<FKerbHopBaselineRow> KerbHopBaseline;
        TArray<FGt3CharacterRow> Gt3Character;
        FPerfAndIntegrityAudit PerfAndIntegrity;
        uint64 DeterministicDigest = 0;
        bool bAllGatesPass = false;
    };

    // Runs all 6 read-only diagnostics deterministically in headless mode.
    FFeelAuditReport RunFullAudit();

    // Formats a plain-language Chinese/English summary table suitable for UE logs & reports.
    FString FormatHumanReadableReport(const FFeelAuditReport& Report);
}
