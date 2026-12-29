#pragma once
#include "CoreMinimal.h"
#include "TourBrakeAero.h"

// Braking-distance and corner-entry planner for the overhauled grip, brake and
// active-aero envelope. Used by AutoDrive (TourRacingDriver), the manual brake
// cue (TourManual) and the stop-test validation gates. It deliberately applies
// configurable use factors below the theoretical limit so the car has margin
// for transients, combined slip and driver reaction.
namespace TourBrakePlanner
{
    // Named SI calibration constants for the 3D plan-coupled player brake cue (Item 217).
    // Every constant has explicit physical units and engineering rationale; verified by
    // FTourBrakeCueSynergyTest and FTourDisplayV3BrakingAndTelemetryTest across Spa & Silverstone.
    namespace BrakeCueCalibration
    {
        // [Rationale] Visual anticipation lead time (s) for a driver already watching the Prepare
        // countdown bar; replaces 0.25 s surprise hazard latency so Margin=0 lands +4..+10 m ahead of optimal.
        inline constexpr double DefaultLeadTimeS = 0.05;          // s
        // [Rationale] Shared 3D player reference plan lateral grip utilization (dimensionless, 0..1).
        inline constexpr double PlanLateralUse = 0.93;            // dimensionless
        // [Rationale] Shared 3D player reference plan straight-line braking utilization (dimensionless, 0..1).
        inline constexpr double PlanBrakeUse = 0.93;              // dimensionless
        // [Rationale] Shared 3D player reference plan aerodynamic downforce trust factor (dimensionless, 0..1).
        inline constexpr double PlanDownforceUse = 0.96;          // dimensionless
        // [Physical] Friction-ellipse combined-slip exponent p in (1 - r_lat^2)^p for human trail-braking.
        inline constexpr double PlanTrailBrakeExponent = 0.52;    // dimensionless
        // [Physical] Effective active braking aero deployment fraction during heavy straight braking
        // (TourBrakeAero AttackTauS = 0.12 s reaches 95% deployment within 0.36 s).
        inline constexpr double ActiveAeroCueFraction = 0.90;     // dimensionless
        // [Rationale] Maximum forward lookahead distance along centerline for candidate upcoming bends (m).
        inline constexpr double MaxBendLookaheadM = 450.0;        // m
        // [Rationale] Calm Prepare countdown horizon time constant (s): ~1.5 s gives clear anticipation
        // without prematurely lighting before Spa Start/Finish line.
        inline constexpr double PrepareTimeHorizonS = 1.50;       // s
        // [Rationale] Minimum and maximum Prepare countdown horizon distance clamps (m).
        inline constexpr double PrepareHorizonMinM = 45.0;        // m
        inline constexpr double PrepareHorizonMaxM = 115.0;       // m
        // [Rationale] Bounded anti-flicker hysteresis distance (m) for releasing an active bBrake cue;
        // eliminates permanent red latch when the driver lifts or slows past Margin = +6 m.
        inline constexpr double BrakeReleaseHysteresisM = 6.0;    // m
        // [Rationale] Excess speed deadband above corner apex speed (m/s) required to trigger bBrake.
        inline constexpr double BrakeSpeedExcessMps = 0.60;       // m/s (~2.16 km/h)
        // [Rationale] Live grip threshold below which the 3D plan speed profile scales by sqrt(LiveGripScale).
        inline constexpr double GripDegradeThreshold = 0.98;      // dimensionless
        // [Rationale] Distance ahead of apex (m) within which pinched-inside lateral offset trims corner speed.
        inline constexpr double PinchedEntryWindowM = 90.0;       // m
        // [Rationale] Margin threshold (m) below which an unbraked cue escalates from optimal Brake to BrakeUrgent.
        inline constexpr double UrgentLateMarginM = -8.0;         // m
        // [Estimated/Tuned] Dynamic braking-dive CG height drop (m, 40 mm) under heavy 1.8-2.2 g GT3 braking
        // (maps static 0.42 m Huracan CG -> 0.38 m matching FBrakeEnvelope::GT3Race()).
        inline constexpr double Gt3BrakingDiveCgDropM = 0.04;     // m
        // [Tuned] Minimum physical CG height safety floor (m) for braking load-transfer calculation.
        inline constexpr double MinCueCgHeightM = 0.25;           // m
    }

    // Named SI / dimensionless constants for braking envelope defaults, out-in-out
    // racing-line optimization, 3D speed profile integration, and brake cue queries.
    namespace Constants
    {
        // --- Default FBrakeEnvelope SI parameters & RoadLegacy preset ---
        inline constexpr double DefaultMassKg = 2435.0;                  // kg, SU7 Ultra curb+driver baseline mass [Real]
        inline constexpr double DefaultGravityMps2 = 9.81;                                                 // m/s^2, standard gravitational acceleration [Real]
        inline constexpr double DefaultAirDensityKgM3 = TourBrakeAero::Constants::DefaultAirDensityKgM3; // kg/m^3, ISA sea-level air density [Real]
        inline constexpr double DefaultMu = 1.44;                        // dimensionless, race slick baseline friction [Estimated]
        inline constexpr double RoadLegacyMu = 1.22;                     // dimensionless, SU7 legacy road tire friction [Real/Estimated]
        inline constexpr double DefaultLoadRefN = 6600.0;                // N, race slick reference corner load [Estimated]
        inline constexpr double RoadLegacyLoadRefN = 6000.0;             // N, legacy road reference corner load [Estimated]
        inline constexpr double DefaultLoadSlope = 0.06;                 // dimensionless, race tire load sensitivity [Estimated]
        inline constexpr double RoadLegacyLoadSlope = 0.08;              // dimensionless, road tire load sensitivity [Estimated]
        inline constexpr double DefaultLoadClampMin = 0.74;              // dimensionless, race load-mu lower bound [Tuned]
        inline constexpr double DefaultLoadClampMax = 1.08;              // dimensionless, race load-mu upper bound [Tuned]
        inline constexpr double RoadLegacyLoadClampMin = 0.72;           // dimensionless, legacy load-mu lower bound [Tuned]
        inline constexpr double RoadLegacyLoadClampMax = 1.10;           // dimensionless, legacy load-mu upper bound [Tuned]
        inline constexpr double DefaultBaseClA = 0.48;                   // m^2, SU7 base downforce area [Real]
        inline constexpr double DefaultBaseCdA = 0.72;                   // m^2, SU7 base drag area [Real]
        inline constexpr double DefaultBrakeDeltaClA = 0.95;             // m^2, active airbrake extra ClA [Estimated]
        inline constexpr double DefaultBrakeDeltaCdA = 0.10;             // m^2, active airbrake extra CdA [Estimated]
        inline constexpr double DefaultBrakeFrontShare = 0.44;           // dimensionless, active braking aero front share [Estimated]
        inline constexpr double RoadLegacyBrakeFrontShare = 0.40;        // dimensionless, passive aero front share [Real]
        inline constexpr double DefaultCrr = 0.013;                      // dimensionless, rolling resistance coefficient [Real]
        inline constexpr double DefaultCgHeightM = 0.45;                 // m, SU7 static chassis CG height [Real]
        inline constexpr double DefaultWheelbaseM = 3.0;                 // m, SU7 wheelbase [Real]
        inline constexpr double DefaultWheelRadiusM = 0.35;              // m, SU7 rolling wheel radius [Real]
        inline constexpr double DefaultStaticFrontShare = 0.40;          // dimensionless, default envelope static front load share [Estimated]
        inline constexpr double DefaultFrontAeroBalance = 0.44;          // dimensionless, default envelope front aero balance [Estimated]
        inline constexpr double DefaultHalfTrackM = 0.85;                // m, default SU7 half track width [Real]
        inline constexpr double DefaultBrakeTorqueFrontNm = 7300.0;      // N*m, GT3 sprint front wheel brake torque [Estimated]
        inline constexpr double DefaultBrakeTorqueRearNm = 3660.0;       // N*m, GT3 sprint rear wheel brake torque [Estimated]
        inline constexpr double RoadLegacyBrakeTorqueFrontNm = 4500.0;   // N*m, legacy front brake cap [Estimated]
        inline constexpr double RoadLegacyBrakeTorqueRearNm = 2500.0;    // N*m, legacy rear brake cap [Estimated]
        inline constexpr double DefaultBrakeUse = 0.92;                  // dimensionless, default braking utilization factor [Tuned]
        inline constexpr double DefaultLateralUse = 0.88;                // dimensionless, default lateral grip utilization factor [Tuned]
        inline constexpr double DefaultDownforceUse = 0.85;              // dimensionless, default downforce trust factor [Tuned]
        inline constexpr double DefaultThrottleGripUse = 0.90;           // dimensionless, default driven-axle throttle grip budget [Tuned]
        inline constexpr double DefaultTrailBrakeExponent = 0.70;        // dimensionless, default combined-slip friction-ellipse exponent [Tuned]
        inline constexpr double DefaultBrakingAccelThresholdMps2 = -1.2; // m/s^2, deceleration marking a braking zone [Tuned]
        inline constexpr double DefaultReactionTimeS = 0.60;             // s, default driver reaction time for stop estimates [Tuned]
        inline constexpr double DefaultGradientStepScale = 0.006;        // dimensionless, compatibility config field [Tuned]
        inline constexpr double DefaultPeakCurvWeightPower = 0.50;       // dimensionless, IRLS local-peak curvature flattening exponent [Tuned]
        inline constexpr double DefaultTargetKnotSpacingM = 6.0;         // m, coarse QP spline knot spacing [Tuned]

        // --- Deceleration, cornering & stop-distance physics bounds ---
        inline constexpr double MinMassKg = 100.0;                       // kg, minimum valid vehicle mass [Tuned]
        inline constexpr double FallbackGt3MassKg = 1300.0;              // kg, fallback GT3 mass in speed profile [Estimated]
        inline constexpr double MinAirDensityKgM3 = 0.2;                 // kg/m^3, lower air density clamp [Tuned]
        inline constexpr double MinSurfaceMuScale = 0.05;                // dimensionless, lower surface mu scale clamp [Tuned]
        inline constexpr double MaxSurfaceMuScale = 1.6;                 // dimensionless, upper surface mu scale clamp [Tuned]
        inline constexpr double MaxDownforceUse = 1.2;                   // dimensionless, upper downforce use clamp [Tuned]
        inline constexpr double MinAeroShare = 0.2;                      // dimensionless, lower aero balance share clamp [Tuned]
        inline constexpr double MaxAeroShare = 0.8;                      // dimensionless, upper aero balance share clamp [Tuned]
        inline constexpr double MinWheelbaseM = 0.5;                     // m, minimum wheelbase guard [Tuned]
        inline constexpr double MinCgHeightM = 0.05;                     // m, lower CG height clamp [Tuned]
        inline constexpr double MaxCgHeightM = 1.5;                      // m, upper CG height clamp [Tuned]
        inline constexpr double MinMuFloor = 0.05;                       // dimensionless, minimum friction coefficient guard [Tuned]
        inline constexpr double AbsRefSpeedMps = 90.0;                   // m/s (324 km/h), ABS high-speed slip loss reference [Estimated]
        inline constexpr double MinAbsEfficiency = 0.50;                 // dimensionless, lower sustained ABS efficiency clamp [Tuned]
        inline constexpr double MaxAbsHighSpeedSlipLoss = 0.20;          // dimensionless, upper high-speed ABS slip loss clamp [Tuned]
        inline constexpr double MinWheelRadiusM = 0.15;                  // m, minimum wheel rolling radius guard [Tuned]
        inline constexpr double MaxGradientDeg = 45.0;                   // deg, road slope angle clamp [Tuned]
        inline constexpr double DecelInitGuessMps2 = 10.0;               // m/s^2, fixed-point braking transfer initial guess [Tuned]
        inline constexpr double QuarterLoadFactor = 0.25;                // dimensionless, 4-wheel average vertical load share [Real]
        inline constexpr double MinLateralUseScale = 0.2;                // dimensionless, lower lateral-use scale clamp [Tuned]
        inline constexpr double MaxLateralUseScale = 1.5;                // dimensionless, upper lateral-use scale clamp [Tuned]
        inline constexpr double MinHalfTrackM = 0.45;                    // m, minimum half-track guard [Tuned]
        inline constexpr double MaxStaticCamberRad = 0.15;               // rad, static camber input clamp [Tuned]
        inline constexpr double LoadSlopeActiveEps = 1.e-5;              // dimensionless, threshold enabling load-transfer loop [Tuned]
        inline constexpr double RollStiffActiveFloorNmPerRad = 1.e4;     // N*m/rad, threshold enabling roll-camber loss model [Tuned]
        inline constexpr double FallbackFrontShare = 0.45;               // dimensionless, fallback static front share [Estimated]
        inline constexpr double LatTransferAxleDenom = 4.0;              // dimensionless, 4-wheel lateral load transfer divisor [Real]
        inline constexpr double MaxLatTransferFrac = 0.85;               // dimensionless, max lateral transfer fraction of FzAvg [Tuned]
        inline constexpr double MaxBodyRollRad = 0.18;                   // rad (~10.3 deg), body roll angle clamp [Tuned]
        inline constexpr double OutwardCamberActiveEps = 1.e-5;          // rad, positive outward camber activation threshold [Tuned]
        inline constexpr double MaxCamberRatio = 1.5;                    // dimensionless, upper clamp on outward camber ratio [Tuned]
        inline constexpr double MinRollCamberScale = 0.80;               // dimensionless, minimum roll-camber grip retention [Tuned]
        inline constexpr double FallbackCornerRadiusM = 10.0;            // m, non-finite corner radius fallback [Tuned]
        inline constexpr double MinCornerLatAccelMps2 = 0.1;             // m/s^2, sqrt floor for corner speed iteration [Tuned]
        inline constexpr double CornerDenomEps = 1.e-6;                  // kg/m, aero-exceeds-centrifugal flat-out guard [Tuned]
        inline constexpr double StopIntegrateHz = 120.0;                 // Hz, stop-distance numerical integration rate [Tuned]
        inline constexpr double MinStopDecelMps2 = 0.2;                  // m/s^2, minimum positive decel guard in stop integration [Tuned]
        inline constexpr double MaxSearchSpeedMps = 140.0;               // m/s (504 km/h), bisection upper speed bound [Tuned]
        inline constexpr double MinStraightLengthM = 10.0;               // m, minimum straight length in lap-delta estimator [Tuned]
        inline constexpr double FallbackStraightLengthM = 300.0;         // m, default straight length in lap-delta estimator [Tuned]
        inline constexpr double LapDeltaRefEntrySpeedMps = 80.0;         // m/s, lap-delta estimator reference entry speed [Tuned]
        inline constexpr double LapDeltaRefCornerSpeedMps = 30.0;        // m/s, lap-delta estimator reference apex speed [Tuned]
        inline constexpr double LapDeltaCornerWeight = 0.15;             // dimensionless, per-corner weight in lap-delta heuristic [Tuned]
        inline constexpr double LapDeltaMinCornerScale = 0.2;            // dimensionless, minimum corner weight clamp [Tuned]
        inline constexpr double LapDeltaSpeedNormMps = 60.0;             // m/s, distance-to-time conversion divisor [Tuned]
        inline constexpr double LapDeltaMaxSavedS = 5.0;                 // s, upper cap on estimated lap time delta [Tuned]

        // --- Geometry, banded SPD solver & out-in-out racing-line solver constants ---
        inline constexpr double BendDenomEps = 1.e-9;                    // m^3, circumradius collinearity guard [Tuned]
        inline constexpr double StationSpanEpsM = 1.e-6;                 // m, station interpolation span floor [Tuned]
        inline constexpr double SpdCholeskyFloor = 1.e-14;               // dimensionless, SPD diagonal pivot floor [Tuned]
        inline constexpr double MinAvgSpacingM = 0.25;                   // m, minimum track sample spacing guard [Tuned]
        inline constexpr double MaxIrlsPower = 1.25;                     // dimensionless, upper clamp on IRLS exponent [Tuned]
        inline constexpr double MinKnotSpacingM = 1.5;                   // m, minimum coarse QP knot spacing [Tuned]
        inline constexpr double MaxKnotSpacingM = 16.0;                  // m, maximum coarse QP knot spacing [Tuned]
        inline constexpr double TightCurvStencilLengthM = 6.0;           // m, tight-apex curvature stencil half-length [Tuned]
        inline constexpr double TightCurvWindowHalfM = 8.0;              // m, tight-apex peak search half-window [Tuned]
        inline constexpr double DefaultTrackHalfWidthM = 7.5;            // m, fallback track half-width when missing [Estimated]
        inline constexpr double MinActiveBoundM = 1.e-4;                 // m, minimum lateral corridor enabling QP optimization [Tuned]
        inline constexpr double CurvRateActiveEps = 1.e-9;               // m^2, threshold enabling dk/ds 7-diagonal band [Tuned]
        inline constexpr double ExitOpenLookM = 18.0;                    // m, corner exit-opening lookahead distance [Tuned]
        inline constexpr double ExitOpenCurvScaleInvM = 0.025;           // 1/m, normalization curvature for exit-weight ramp [Tuned]
        inline constexpr double IrlsWindowHalfM = 60.0;                  // m, local-peak IRLS curvature normalization half-window [Tuned]
        inline constexpr double MinSegLenM = 1.e-3;                      // m, minimum spline segment length guard [Tuned]
        inline constexpr double IrlsPowerActiveEps = 1.e-4;              // dimensionless, threshold enabling IRLS weighting [Tuned]
        inline constexpr double IrlsMinLocalCurvInvM = 0.0025;           // 1/m, IRLS denominator floor for straight sections [Tuned]
        inline constexpr double IrlsBaseWeight = 0.35;                   // dimensionless, IRLS baseline weight offset [Tuned]
        inline constexpr double LmMinDiagFloor = 1.e-6;                  // dimensionless, initial max-diagonal floor [Tuned]
        inline constexpr double LmAbsDiagFloor = 1.e-7;                  // dimensionless, absolute LM diagonal floor [Tuned]
        inline constexpr double PdasPenaltyMultiplier = 1.e8;            // dimensionless, active-set box constraint penalty scale [Tuned]
        inline constexpr double SqpFollowPassDamping = 0.75;             // dimensionless, SQP outer pass step damping (pass >= 1) [Tuned]
        inline constexpr double CatmullRomA0Weight = 5.0;                // dimensionless, Catmull-Rom t^2 center-knot coeff [Real]
        inline constexpr double CatmullRomA1Weight = 4.0;                // dimensionless, Catmull-Rom t^2 next-knot coeff [Real]
        inline constexpr double CatmullRomCubicWeight = 3.0;             // dimensionless, Catmull-Rom t^3 interior coeff [Real]
        inline constexpr double FinalCurvStencilM = 8.0;                 // m, output racing-line curvature stencil length [Tuned]

        // --- 3D speed-profile solver constants ---
        inline constexpr double MaxGradeAngleRad = 0.52;                 // rad (~30 deg), road grade clamp [Tuned]
        inline constexpr double MaxVertCurvInvM = 0.02;                  // 1/m, vertical crest/valley curvature clamp [Tuned]
        inline constexpr double MaxRoadCamberRad = 0.35;                 // rad (~20 deg), road transverse banking clamp [Tuned]
        inline constexpr double MaxTransientTauS = 0.35;                 // s, upper clamp on transient yaw/roll tau [Tuned]
        inline constexpr double MinUseFactor = 0.20;                     // dimensionless, lower grip-use factor clamp [Tuned]
        inline constexpr double MinTrailExp = 0.35;                      // dimensionless, lower trail-brake exponent clamp [Tuned]
        inline constexpr double MaxTrailExp = 2.5;                       // dimensionless, upper trail-brake exponent clamp [Tuned]
        inline constexpr double FallbackMaxSpeedMps = 60.0;              // m/s, fallback speed ceiling [Tuned]
        inline constexpr double BrakeLatUseRatio = 0.99;                 // dimensionless, combined-braking lateral ceiling ratio [Tuned]
        inline constexpr double BrakeLatUseMin = 0.91;                   // dimensionless, lower combined-braking lateral ceiling [Tuned]
        inline constexpr double BrakeLatUseMax = 0.92;                   // dimensionless, upper combined-braking lateral ceiling [Tuned]
        inline constexpr double TransientTauActiveEpsS = 1.e-4;          // s, threshold enabling transient dk/ds roll/yaw envelope [Tuned]
        inline constexpr double DkDsStencilHalfM = 6.0;                  // m, symmetric dk/ds finite-difference half-length [Tuned]
        inline constexpr double SettleLengthGain = 1.5;                  // dimensionless, roll/yaw settling length multiplier [Tuned]
        inline constexpr double SettleLengthMinM = 6.0;                  // m, minimum upwind settling decay length [Tuned]
        inline constexpr double SettleLengthMaxM = 20.0;                 // m, maximum upwind settling decay length [Tuned]
        inline constexpr double CamberDropStencilM = 10.0;               // m, forward camber-drop finite-difference span [Tuned]
        inline constexpr double CamberDropAheadM = 22.0;                 // m, forward lookahead envelope for camber reversals [Tuned]
        inline constexpr double CamberDropMinCurvInvM = 0.0025;          // 1/m, minimum corner curvature for camber-drop tracking [Tuned]
        inline constexpr double CamberDropAheadDecay = 0.65;             // dimensionless, lookahead linear attenuation slope [Tuned]
        inline constexpr double StraightCurvEpsInvM = 1.e-5;             // 1/m, straight-line curvature cutoff [Tuned]
        inline constexpr double SignedCurvActiveEps = 1.e-6;             // 1/m, signed curvature banking direction guard [Tuned]
        inline constexpr double MinCosPhiIn = 0.5;                       // dimensionless, cosine banking denominator floor [Tuned]
        inline constexpr double MinNormalGScale = 0.25;                  // dimensionless, crest unloading min normal g scale [Tuned]
        inline constexpr double MaxNormalGScale = 2.2;                   // dimensionless, valley compression max normal g scale [Tuned]
        inline constexpr double MinNormalLoadN = 100.0;                  // N, minimum total vertical load floor [Tuned]
        inline constexpr double MinLatAccelFloorMps2 = 0.5;              // m/s^2, minimum lateral acceleration denominator [Tuned]
        inline constexpr double DkDsActiveEps = 1.e-7;                   // 1/m^2, non-zero curvature-rate activation guard [Tuned]
        inline constexpr double CamberDropThresholdRadPerM = 0.00022;    // rad/m, flat-circuit drainage crown deadband [Tuned]
        inline constexpr double OffCamberDeadbandRad = 0.008;            // rad (~0.46 deg), off-camber deadband [Tuned]
        inline constexpr double CamberDropActiveEps = 1.e-5;             // rad/m, active camber-drop gate [Tuned]
        inline constexpr double OffCamberActiveEps = 1.e-4;              // rad, active off-camber gate [Tuned]
        inline constexpr double RearBiasWeightSlope = 2.4;               // dimensionless, rear-heavy camber-reversal sensitivity [Tuned]
        inline constexpr double RearBiasNeutralRearShare = 0.54;         // dimensionless, neutral rear-weight threshold [Tuned]
        inline constexpr double CamberDropRateGain = 1.25;               // dimensionless, camber-drop angular rate derate gain [Tuned]
        inline constexpr double CamberDropRefRateRadPerS = 0.024;        // rad/s, reference camber-reversal angular rate [Tuned]
        inline constexpr double OffCamberDerateSlope = 0.65;             // dimensionless, off-camber grip derate slope [Tuned]
        inline constexpr double MinCamberUnloadScale = 0.87;             // dimensionless, minimum camber-unload cornering retention [Tuned]
        inline constexpr double CrestUnloadingEpsInvM = -1.e-4;          // 1/m, crest vertical curvature activation threshold [Tuned]
        inline constexpr double CrestAmpGain = 0.50;                     // dimensionless, crest-plus-camber-drop amplification [Tuned]
        inline constexpr double CrestAmpMax = 1.28;                      // dimensionless, maximum crest amplification clamp [Tuned]
        inline constexpr double Brake3DLoadScaleMin = 0.55;              // dimensionless, minimum 3D braking normal-load scale [Tuned]
        inline constexpr double Brake3DLoadScaleMax = 1.45;              // dimensionless, maximum 3D braking normal-load scale [Tuned]
        inline constexpr double MinDrivenFrac = 0.1;                     // dimensionless, minimum driven-axle weight fraction [Tuned]
        inline constexpr double AwdDrivenFracThreshold = 0.99;           // dimensionless, threshold selecting AWD traction path [Tuned]
        inline constexpr double ExitUnloadLatOnset = 0.45;               // dimensionless, lateral utilization onset for exit camber reserve [Tuned]
        inline constexpr double ExitUnloadLatFull = 0.78;                // dimensionless, lateral utilization full exit camber reserve [Tuned]
        inline constexpr double ExitCamberRateGain = 1.10;               // dimensionless, corner-exit camber-drop derate gain [Tuned]
        inline constexpr double ExitCrestGain = 0.40;                    // dimensionless, corner-exit crest unloading derate gain [Tuned]
        inline constexpr double ExitCrestMinScale = 0.84;                // dimensionless, corner-exit crest derate floor [Tuned]
        inline constexpr double ExitUnloadMinScale = 0.80;               // dimensionless, combined corner-exit derate floor [Tuned]
        inline constexpr double MaxAccelSquatWeightFrac = 0.22;          // dimensionless, max dynamic squat weight transfer fraction [Tuned]
        inline constexpr double MinFrontLatDemandN = 500.0;              // N, front lateral demand activating squat-steering guard [Tuned]
        inline constexpr double FrontLatSquatLimitFrac = 0.92;           // dimensionless, front lateral grip threshold capping squat [Tuned]
        inline constexpr double MinFrontMuFloor = 0.2;                   // dimensionless, denominator floor for front-limited squat [Tuned]

        // --- EvaluateRouteBrakeCue query constants ---
        inline constexpr double MinCueSpeedMps = 3.0;                    // m/s, standstill cutoff for brake cue queries [Tuned]
        inline constexpr double MinCueGripScale = 0.35;                  // dimensionless, lower live grip scale clamp [Tuned]
        inline constexpr double MaxCueGripScale = 1.25;                  // dimensionless, upper live grip scale clamp [Tuned]
        inline constexpr double MinCueUseFactor = 0.30;                  // dimensionless, lower cue lateral/brake use clamp [Tuned]
        inline constexpr double MaxCueMu = 1.85;                         // dimensionless, upper effective cue friction clamp [Tuned]
        inline constexpr double MinEntryBackScanM = 220.0;               // m, minimum backward scan from apex for braking onset [Tuned]
        inline constexpr double EntryBackMarginM = 180.0;                // m, extra backward scan margin ahead of bend entry [Tuned]
        inline constexpr double MildBrakingAccelMps2 = -0.5;             // m/s^2, gentle decel tail still counted as braking zone [Tuned]
        inline constexpr double MinCurvInvM = 1.e-4;                     // 1/m, curvature floor for corner radius inversion [Tuned]
        inline constexpr double MaxPinchedInsideM = 7.0;                 // m, upper clamp on pinched-inside lateral offset [Tuned]
        inline constexpr double PinchedActiveEpsM = 1.e-3;               // m, active pinched-inside offset threshold [Tuned]
        inline constexpr double PinchedMaxRadiusM = 500.0;               // m, straight radius above which pinch penalty skips [Tuned]
        inline constexpr double MinEffectiveRadiusM = 5.0;               // m, minimum effective pinched corner radius [Tuned]
        inline constexpr double MinPinchedSpeedScale = 0.55;             // dimensionless, lower clamp on pinched speed reduction [Tuned]
        inline constexpr double RampSpeedEpsMps = 1.e-6;                 // m/s, braking ramp speed-difference guard [Tuned]
        inline constexpr double ActiveBrakeScoreBias = 1000.0;           // m, priority score offset favoring active braking turns [Tuned]
        inline constexpr double MpsToKph = 3.6;                          // (km/h)/(m/s), SI speed-to-kph conversion factor [Real]
    }

    struct FBrakeEnvelope
    {
        double MassKg = Constants::DefaultMassKg;
        double Gravity = Constants::DefaultGravityMps2;
        double AirDensity = Constants::DefaultAirDensityKgM3;
        double Mu = Constants::DefaultMu;
        double LoadRefN = Constants::DefaultLoadRefN;
        double FrontLoadRefN = 0.; // Optional staggered front-axle load reference (N); 0 = use LoadRefN
        double RearLoadRefN = 0.; // Optional staggered rear-axle load reference (N); 0 = use LoadRefN
        double LoadSlope = Constants::DefaultLoadSlope;
        double LoadClampMin = Constants::DefaultLoadClampMin;
        double LoadClampMax = Constants::DefaultLoadClampMax;
        double BaseClA = Constants::DefaultBaseClA;
        double BaseCdA = Constants::DefaultBaseCdA;
        double BrakeDeltaClA = Constants::DefaultBrakeDeltaClA;
        double BrakeDeltaCdA = Constants::DefaultBrakeDeltaCdA;
        double BrakeFrontShare = Constants::DefaultBrakeFrontShare;
        double Crr = Constants::DefaultCrr;
        double CgHeightM = Constants::DefaultCgHeightM;
        double WheelbaseM = Constants::DefaultWheelbaseM;
        double WheelRadiusM = Constants::DefaultWheelRadiusM;
        double StaticFrontShare = Constants::DefaultStaticFrontShare;
        double FrontAeroBalance = Constants::DefaultFrontAeroBalance;
        double DrivenGripFraction = 1.;
        double DriveMu = 0.; // Optional forward-drive mu override (0 = use Mu)
        // Optional longitudinal braking friction & load-sensitivity overrides (from MF6.2 PDx1/PDx2;
        // 0 / < 0 falls back to Mu / LoadSlope for backward compatibility with synthetic envelopes).
        double BrakeMu = 0.;              // [Physical] dimensionless, longitudinal peak braking mu
        double BrakeLoadSlopeFront = -1.; // [Physical] dimensionless, front longitudinal load sensitivity (-PDx2)
        double BrakeLoadSlopeRear = -1.;  // [Physical] dimensionless, rear longitudinal load sensitivity (-PDx2)
        double AbsEfficiency = 1.0;       // [Derived] dimensionless, sustained ABS modulation efficiency
        double AbsHighSpeedSlipLoss = 0.; // [Derived] dimensionless, additional ABS slip-curve loss at 90 m/s
        double TransientLatTauS = 0.0;    // [Derived] s, yaw/roll transient curvature-rate time constant
        double HalfTrackM = Constants::DefaultHalfTrackM; // [Physical] m, half track width for lateral load-transfer grip sensitivity
        double RollStiffnessNmPerRad = 0.;// [Physical] N*m/rad, total 4-corner spring+ARB roll stiffness K_phi (0 = rigid/legacy)
        double StaticCamberAvgRad = 0.;   // [Physical] rad, average static wheel camber (- = inward negative camber)
        double BrakeTorqueFrontNm = Constants::DefaultBrakeTorqueFrontNm;
        double BrakeTorqueRearNm = Constants::DefaultBrakeTorqueRearNm;
        double BrakeUse = Constants::DefaultBrakeUse;
        double LateralUse = Constants::DefaultLateralUse;
        double DownforceUse = Constants::DefaultDownforceUse;
        double ReactionTimeS = Constants::DefaultReactionTimeS;

        static FBrakeEnvelope GT3Race();
        static FBrakeEnvelope RoadLegacy();
    };

    // Corner window along centerline stations (metres) for brake-cue queries.
    struct FBendWindow
    {
        double EntryM = 0.;
        double ExitM = 0.;
        double SignedAngleRad = 0.;
    };

    // Named SI calibration constants for the track-adaptive white-line-hugging out-in-out
    // racing-line solver, opt-in kerb-riding hook, and PDAS active-set convergence (Item 228).
    // Default AI tiers strictly hug the painted white line on dry asphalt with ZERO kerb riding;
    // future aggressive AI archetypes opt in cleanly via ApexKerbAllowanceM / ExitKerbAllowanceM > 0.
    namespace RacingLineCalibration
    {
        // [Tuned] Minimum non-kerb chassis-edge margin inside the painted white line (m).
        inline constexpr double DefaultHardAsphaltMinMarginM = 0.18;     // m
        // [Tuned] Track-adaptive centerline offset sanity guard (m); replaces legacy 4.75/5.10 m caps.
        inline constexpr double TrackAdaptiveMaxOffsetGuardM = 12.0;     // m
        // [Real] FIA kerb-height safety ceiling (cm): disables opt-in kerb riding on tall sausage kerbs (> 6.5 cm).
        inline constexpr double MaxRideableKerbPeakHeightCm = 6.5;       // cm
        // [Real] Inner apex kerb inset matching TourCircuitSurvey::KerbEnvelopeAt (m).
        inline constexpr double InnerKerbInsetM = 6.0;                   // m
        // [Real] Outer exit kerb start offset past bend midpoint matching KerbEnvelopeAt (m).
        inline constexpr double OuterKerbStartOffsetM = 5.0;             // m
        // [Real] Outer exit kerb end extension past bend exit matching KerbEnvelopeAt (m).
        inline constexpr double OuterKerbEndExtendM = 16.5;              // m
        // [Tuned] Smooth internal taper length strictly inside physical KerbEnvelopeAt footprint (m).
        inline constexpr double KerbInternalTaperM = 14.0;               // m

        // [Tuned] Outer SQP re-linearization passes for exact nonlinear discrete Frenet curvature (count).
        inline constexpr int32 PdasDefaultOuterIterations = 5;           // count
        // [Tuned] Maximum Primal-Dual Active Set iterations per SQP pass (count); eliminates Maggotts/Chapel truncation.
        inline constexpr int32 PdasDefaultMaxIterations = 64;            // count
        // [Tuned] Internal safety ceiling on PDAS active-set iterations per SQP pass (count).
        inline constexpr int32 PdasInternalMaxIterationsCap = 80;        // count
        // [Derived] Scaled Levenberg-Marquardt diagonal regularization ratio (dimensionless)
        // ensuring strict diagonal dominance & monotone PDAS active-set convergence across S-complexes.
        inline constexpr double PdasLmDiagRegularization = 1.0e-5;       // dimensionless

        // [Tuned] High-tier default white-line-hugging corridor (outer tire ~0.28 m inside white line, 0 kerb riding).
        inline constexpr double HighEdgeMarginM = 0.22;                  // m
        inline constexpr double HighMaxOffsetM = TrackAdaptiveMaxOffsetGuardM; // m
        inline constexpr double HighApexKerbAllowanceM = 0.00;           // m
        inline constexpr double HighExitKerbAllowanceM = 0.00;           // m
        inline constexpr double HighCorridorBlend = 1.00;                // dimensionless
        inline constexpr double HighExitCurvatureWeight = 0.30;          // dimensionless
        inline constexpr double HighCurvatureRateWeight = 11.0;          // m^2

        // [Tuned] Medium-tier default white-line-hugging corridor (0 kerb riding).
        inline constexpr double MediumEdgeMarginM = 0.70;                // m
        inline constexpr double MediumMaxOffsetM = TrackAdaptiveMaxOffsetGuardM; // m
        inline constexpr double MediumApexKerbAllowanceM = 0.00;         // m
        inline constexpr double MediumExitKerbAllowanceM = 0.00;         // m
        inline constexpr double MediumCorridorBlend = 1.00;              // dimensionless
        inline constexpr double MediumExitCurvatureWeight = 0.26;        // dimensionless
        inline constexpr double MediumCurvatureRateWeight = 11.0;        // m^2

        // [Tuned] Low-tier conservative novice corridor (0 kerb riding).
        inline constexpr double LowEdgeMarginM = 1.50;                   // m
        inline constexpr double LowMaxOffsetM = TrackAdaptiveMaxOffsetGuardM; // m
        inline constexpr double LowApexKerbAllowanceM = 0.00;            // m
        inline constexpr double LowExitKerbAllowanceM = 0.00;            // m
        inline constexpr double LowCorridorBlend = 0.80;                 // dimensionless
        inline constexpr double LowExitCurvatureWeight = 0.14;           // dimensionless
        inline constexpr double LowCurvatureRateWeight = 12.0;           // m^2
    }

    // Optional convergence diagnostics from SolveOutInOutLine's warm-started PDAS solver.
    struct FPdasConvergenceStats
    {
        int32 OuterSqpPasses = 0;
        int32 MaxPdasIterationsUsed = 0;
        int32 TotalPdasIterations = 0;
        int32 UnconvergedSqpPasses = 0;
        bool AllPassesConverged() const { return OuterSqpPasses > 0 && UnconvergedSqpPasses == 0; }
    };

    // Named parameters for the shared out-in-out minimum-curvature racing-line solver.
    struct FRacingLineConfig
    {
        // [Real] Half of the vehicle chassis width (m).
        double VehicleHalfWidthM = 1.0;
        // [Tuned] Lateral clearance reserved between chassis edge and painted white line (m).
        double EdgeMarginM = RacingLineCalibration::MediumEdgeMarginM;
        // [Tuned] Track-adaptive centerline excursion sanity ceiling (m).
        double MaxOffsetM = RacingLineCalibration::MediumMaxOffsetM;
        // [Tuned] Opt-in inward clearance permitted ONLY on inner apex kerbs (m; 0.00 m for default AI).
        double ApexKerbAllowanceM = RacingLineCalibration::MediumApexKerbAllowanceM;
        // [Tuned] Opt-in outward clearance permitted ONLY on outer exit kerbs (m; 0.00 m for default AI).
        double ExitKerbAllowanceM = RacingLineCalibration::MediumExitKerbAllowanceM;
        // [Tuned] Asymmetric exit-curvature penalty so corners bias toward late-apex / early-straightening.
        double ExitCurvatureWeight = RacingLineCalibration::MediumExitCurvatureWeight;
        // [Tuned] Fraction of computed lateral corridor used (0..1; <1 pulls novice lines closer to center).
        double CorridorBlend = RacingLineCalibration::MediumCorridorBlend;
        // [Tuned] Step-size coefficient retained for config compatibility.
        double GradientStepScale = Constants::DefaultGradientStepScale;
        // [Tuned] Projected-gradient iterations retained for config compatibility.
        int32 IterationsPerLevel = 250;
        // [Tuned] Curvature-rate regularization lambda (m^2) in integral(w*k^2 + lambda*(dk/ds)^2 ds).
        // Suppresses entry/apex V-kinks and sharp steering-rate spikes across all circuit geometries.
        double CurvatureRateWeight = RacingLineCalibration::MediumCurvatureRateWeight;
        // [Tuned] Local-peak IRLS curvature exponent in [0, 1.2] flattening corner curvature peaks
        // so corners sweep smooth near-constant-radius arcs (optimal Copse/Maggotts/Abbey balance at 0.50).
        double PeakCurvatureWeightPower = Constants::DefaultPeakCurvWeightPower;
        // [Tuned] Track-agnostic coarse QP spline knot spacing (m); adapts automatically to any loop length.
        double TargetKnotSpacingM = Constants::DefaultTargetKnotSpacingM;
        // [Tuned] Outer SQP re-linearization passes for exact nonlinear discrete Frenet curvature.
        int32 QpOuterIterations = RacingLineCalibration::PdasDefaultOuterIterations;
        // [Tuned] Maximum Primal-Dual Active Set iterations per SQP pass.
        int32 ActiveSetMaxIterations = RacingLineCalibration::PdasDefaultMaxIterations;
    };

    // Named parameters for the shared forward-backward speed & braking profile solver.
    struct FSpeedProfileConfig
    {
        // [Rationale] Fraction of physical peak lateral tire+aero grip budgeted for steady cornering (0..1).
        double LateralUse = Constants::DefaultLateralUse;
        // [Rationale] Fraction of physical peak braking tire+aero capacity budgeted for straight braking (0..1).
        double BrakeUse = Constants::DefaultBrakeUse;
        // [Rationale] Fraction of aero downforce trusted by the speed planner (0..1).
        double DownforceUse = Constants::DefaultDownforceUse;
        // [Rationale] Fraction of driven-axle traction budgeted for corner-exit acceleration (0..1).
        double ThrottleGripUse = Constants::DefaultThrottleGripUse;
        // [Physical] Friction-ellipse combined-slip exponent p in (1 - r_lat^2)^p:
        // p = 0.50 is the exact circular/elliptical friction limit (full trail-braking);
        // larger p reduces simultaneous braking + cornering overlap.
        double TrailBrakeExponent = Constants::DefaultTrailBrakeExponent;
        // [Physical] Active aero braking deployment fraction (0..1; ignored when BrakeDeltaClA == 0).
        double BrakeDeploy = 1.0;
        // [Rationale] Deceleration threshold (m/s^2) marking a planned braking zone for telemetry and cue alignment.
        double BrakingAccelThresholdMps2 = Constants::DefaultBrakingAccelThresholdMps2;
        // [Rationale] Optional explicit speed ceiling (m/s, 0 = uncapped).
        double MaxSpeedCapMps = 0.0;
    };

    struct FRouteSample
    {
        FVector2D PointM = FVector2D::ZeroVector;
        double LineStationM = 0.;
        double CenterStationM = 0.;
        double LateralOffsetM = 0.;
        double SignedCurvatureInvM = 0.;
        double CurvatureInvM = 0.;
        double Grade = 0.;
        double VerticalCurvInvM = 0.;
        double CamberRad = 0.;
        double TargetSpeedMps = 0.;
        double PlannedAccelMps2 = 0.;
        bool bBrakingZone = false;
    };

    // Solved physics-coupled out-in-out racing line and forward-backward speed/braking plan.
    // Shared between High-tier racing AI and the player's HUD brake cue / brake assist.
    struct FRouteBrakePlan
    {
        TArray<FRouteSample> Samples;
        TArray<FBendWindow> Bends;
        double TotalLineLengthM = 0.;
        double CenterlineLengthM = 0.;
        FBrakeEnvelope Envelope;
        FSpeedProfileConfig SpeedConfig;

        bool IsValid() const { return Samples.Num() >= 3 && TotalLineLengthM > 1. && CenterlineLengthM > 1.; }
        double SpeedAtCenterStationM(double CenterStationM) const;
        double CurvatureAtCenterStationM(double CenterStationM) const;
        double OffsetAtCenterStationM(double CenterStationM) const;
        double AccelAtCenterStationM(double CenterStationM) const;
        double GradeAtCenterStationM(double CenterStationM) const;
    };

    struct FBrakeCueQuery
    {
        int32 Turn = 0;
        bool bRight = false;
        bool bBrake = false;
        double TargetKph = 0.;
        double MarginM = 0.;
        double DistanceToCornerM = 0.;
        double BrakePointStationM = 0.;
        double ApexStationM = 0.;
        double PrepareHorizonM = 0.;
    };

    struct FDecelBreakdown
    {
        double SpeedMps = 0.;
        double DownforceN = 0.;
        double DragN = 0.;
        double FrontLoadN = 0.;
        double RearLoadN = 0.;
        double FrontTireN = 0.;
        double RearTireN = 0.;
        double TorqueLimitN = 0.;
        double TotalN = 0.;
        double DecelMps2 = 0.;
        double DecelG = 0.;
        double DownforceUsed = 0.;
    };

    FDecelBreakdown DecelAtSpeed(const FBrakeEnvelope& Env, double SpeedMps,
        double BrakeDeploy = 1., double SurfaceMuScale = 1., double GradientDeg = 0.);
    double StopDistanceM(const FBrakeEnvelope& Env, double V0Mps, double V1Mps,
        double BrakeDeploy = 1., double SurfaceMuScale = 1., double GradientDeg = 0.);
    double CornerSpeedMps(const FBrakeEnvelope& Env, double RadiusM, double LateralUseScale = 1.);
    double LateralAccelG(const FBrakeEnvelope& Env, double SpeedMps, double LateralUseScale = 1.);
    double ReactionDistanceM(const FBrakeEnvelope& Env, double SpeedMps, double ReactionTimeS = -1.);
    double BrakePointDistanceM(const FBrakeEnvelope& Env, double V0Mps, double VCornerMps,
        double SurfaceMuScale = 1., double ReactionTimeS = -1.);
    double MaxSpeedForDistanceM(const FBrakeEnvelope& Env, double AvailableDistanceM,
        double VCornerMps, double SurfaceMuScale = 1., double ReactionTimeS = -1.);
    double EstimateLapTimeDeltaS(const FBrakeEnvelope& OldEnv, const FBrakeEnvelope& NewEnv,
        double StraightLengthM, int32 CornerCount = 10);

    // Solve a smooth, exit-prioritized out-in-out racing line within track & opt-in kerb bounds.
    void SolveOutInOutLine(const TArray<FVector2D>& CenterPointsM, const TArray<double>& HalfWidthsM,
        const TArray<double>& LeftKerbBonusM, const TArray<double>& RightKerbBonusM,
        const FRacingLineConfig& Config, TArray<FVector2D>& OutLinePointsM,
        TArray<double>& OutOffsetsM, TArray<double>& OutSignedCurvatureInvM,
        const TArray<double>* LeftExitKerbBonusM = nullptr,
        const TArray<double>* RightExitKerbBonusM = nullptr,
        FPdasConvergenceStats* OutConvergenceStats = nullptr);

    // Solve a physics-coupled forward-backward speed and braking profile along a closed loop.
    // Continuous 3D road geometry (Grades dz/ds, VerticalCurvInvM 1/R_v, CamberRad transverse banking)
    // and optional SignedCurvatureInvM (for signed transient curvature-rate bandwidth) evaluate cleanly
    // to exact flat physics when zero/nullptr with zero binary elevation thresholds.
    void SolveSpeedProfile(const TArray<FVector2D>& LinePointsM, const TArray<double>& AbsCurvatureInvM,
        const FBrakeEnvelope& Env, const FSpeedProfileConfig& Config,
        TFunctionRef<double(double)> DriveForceN, TFunctionRef<double(double)> ResistanceN,
        double MaxSpeedMps, TArray<double>& OutSpeedMps, TArray<double>& OutAccelMps2,
        const TArray<double>* Grades = nullptr, const TArray<double>* VerticalCurvInvM = nullptr,
        const TArray<double>* CamberRad = nullptr, const TArray<double>* SignedCurvatureInvM = nullptr);

    // Build a complete shared out-in-out racing line & braking plan for a circuit + vehicle.
    FRouteBrakePlan BuildRouteBrakePlan(const TArray<FVector2D>& CenterPointsM,
        const TArray<double>& CenterStationsM, const TArray<double>& HalfWidthsM,
        const TArray<double>& LeftKerbBonusM, const TArray<double>& RightKerbBonusM,
        const FBrakeEnvelope& Env, const FRacingLineConfig& LineCfg, const FSpeedProfileConfig& SpeedCfg,
        TFunctionRef<double(double)> DriveForceN, TFunctionRef<double(double)> ResistanceN,
        double MaxSpeedMps,
        const TArray<double>* Grades = nullptr, const TArray<double>* VerticalCurvInvM = nullptr,
        const TArray<double>* LeftExitKerbBonusM = nullptr,
        const TArray<double>* RightExitKerbBonusM = nullptr,
        const TArray<double>* CamberRad = nullptr);

    // Query the player brake cue directly against a shared High-tier FRouteBrakePlan.
    FBrakeCueQuery EvaluateRouteBrakeCue(const FRouteBrakePlan& Plan, double CenterStationM,
        double OffsetM, double SpeedMps, double CurrentAccelMps2, double ReactionTimeS,
        double LiveGripScale, double CueLateralUse, double CueBrakeUse,
        const TArray<FBendWindow>& Bends, int32 PreviousTurn = 0);
}
