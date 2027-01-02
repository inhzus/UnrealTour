#pragma once
#include "UltraDrive.h"
#include "TourAero.h"
#include "TourVehicle.h"
#include "TourPhysicsCore.h"
#include "TourSteering.h"
#include "TourSuspensionGeometry.h"
#include "TourSurface.h"
#include "TourContactGeometry.h"
#include "TourRoadRoughness.h"
#include "TourWheelSlipTelemetry.h"
#include "../../Track/TourTrackWetnessTypes.h"
#include "../TourCarBody.h"
#include "../TourVehicleRegistry.h"

// SI. The solver owns the rigid body. Only this short-lived predictor advances
// inside a physics step. Re-seed from the actual particle after every solve.
namespace TourContact
{
constexpr int32 Intervals=8;
// Diagnostic buffers and the Chaos callback support dynamic substeps up to
// this limit. The solver plan targets a constant 1/960 s inner step for
// 30/60/120/240 Hz outer frames (32/16/8/4 substeps).
constexpr int32 MaxSubsteps=32;
// [Source] Pacejka / MF-Tyre low-speed slip-angle regularisation velocity (m/s):
// 2.0 m/s (7.2 km/h) is unconditionally stable in the 960 Hz fixed-tick solver
// and preserves accurate low-speed turn-in, whereas legacy 30 Hz compat keeps
// TourVehicle::SlipRegularisation (9.0 m/s).
constexpr double ActiveSlipFloorMps=2.0;
// [Source/Rationale] Minimum footprint vertical height range (m) indicating
// physical 3D corrugated FIA kerb geometry (efedcb7 6.5 mm sawtooth ribs yield
// ~3.87 mm filtered footprint range); suppresses redundant synthetic kerb buzz.
inline constexpr double KerbPhysicalReliefThresholdM=0.003; // m (3.0 mm)
// [Source/Rationale] Fallback vertical buzz scale (dimensionless) applied ONLY
// on legacy flat kerbs (HeightRangeM < KerbPhysicalReliefThresholdM).
inline constexpr double KerbLegacySyntheticScale=0.30;      // dimensionless
// [Source/Rationale] Spatial wavenumber (rad/m) for legacy flat-kerb synthetic
// phase (~35 cm rib spacing on legacy flat contact planes).
inline constexpr double KerbRippleWaveNumberRadPerM=18.0;   // rad/m
// [Real/Step 12] Zero artificial chassis angular damping (0.0 s^-1): roll,
// pitch, and yaw damping emerge purely from suspension dampers, tires, and aero.
inline constexpr double DefaultAngularDampingPerS=0.0;      // s^-1
// [Estimated/Tuned] Standing-start road-plane static-friction grid pinning
// constants (RFC-StandingStart-FiveRedLights). Critically damped (zeta = 1.0)
// anchor spring-damper + exact slope gravity feedforward holds 3D displacement
// < 0.1 mm across 10.0 s on both flat Silverstone and +0.72% Spa grids while
// keeping Chaos rigid body & 4-wheel suspension live (Contacts == 4).
// Stability check at 960 Hz (H = 1/960 s): omega_n * H = sqrt(120)/960 = 0.0114 << 2.
inline constexpr double StartHoldAnchorStiffnessPerKg=120.0; // N/(m*kg), road-plane anchor stiffness per unit mass
inline constexpr double StartHoldDampingRatio=1.0;           // dimensionless, critical damping ratio (zeta = 1.0)
inline constexpr double StartHoldYawDampingPerKg=28.0;       // N*m*s/(rad*kg), road-normal yaw damping per unit mass
inline constexpr double StartHoldMaxGripShare=0.55;          // dimensionless, static-friction hold cap (55% of total tire grip)
inline constexpr double StartHoldAnchorResetDistM=0.50;      // m, teleport re-anchor threshold (matches Unsprung::TeleportResetThresholdM)
// [Source/Rationale] Lamborghini Huracan GT3 EVO2 underbody / front splitter
// floor-contact calibration (Item 158 / Item 162):
// - Gt3FloorMeshBaseHeightM (46.9 mm) is SM_GT3_Shell's raw front splitter bottom
//   above road at 50 cm origin; adding Gt3Susp::StaticShellLiftM (+11.1 mm) yields
//   Gt3FloorStaticHeightM = 58.0 mm (real FIA GT3 58-60 mm race splitter clearance).
// - Gt3FloorPlankClearanceM (6.0 mm) engages progressive titanium skid-block
//   contact cleanly before 0 mm asphalt penetration while remaining exact 0 N during
//   normal driving, 250 km/h 2.2 g sweepers, 49.5 mm FIA kerbs, Silverstone GT3
//   (min front +12.8 mm), and Spa GT3 Eau Rouge (min front +12.0 mm, rear +6.3 mm).
// - Gt3FloorFrontOverhangM (2.25 m) and Gt3FloorRearOverhangM (1.113 m, FIA flat
//   floor trailing edge at rear axle before diffuser upsweep) capture actual CG-to-
//   splitter and CG-to-floor lever arms; Gt3FloorWidthM (1.20 m, half-span 0.60 m)
//   matches the flat central front splitter / FIA skid beam width for live roll dip.
inline constexpr double Gt3FloorMeshBaseHeightM=0.0469;      // m (46.9 mm), raw SM_GT3_Shell splitter bottom height
inline constexpr double Gt3FloorStaticHeightM=Gt3FloorMeshBaseHeightM+TourVehicle::Gt3Susp::StaticShellLiftM; // m (58.0 mm), FIA GT3 static splitter clearance
inline constexpr double Gt3FloorPlankClearanceM=0.006;       // m (6.0 mm), progressive titanium skid-block engagement height
inline constexpr double Gt3FloorFrontOverhangM=2.25;         // m, CG to front splitter floor edge lever arm
inline constexpr double Gt3FloorRearOverhangM=1.113;         // m, CG to rear flat-floor trailing edge (rear axle line before diffuser upsweep)
inline constexpr double Gt3FloorWidthM=1.20;                 // m, flat central splitter / FIA skid beam lateral span for roll dip
inline constexpr double Gt3FloorStiffnessNPerM=1200000.0;    // N/m, race titanium/carbon skid-block contact stiffness (omega*H=0.052 << 2)
inline constexpr double Gt3FloorDamperNsPerM=14000.0;        // N*s/m, skid-block vertical impact damping
inline constexpr double Gt3FloorMaxForceN=35000.0;           // N, per-end skid-block vertical force ceiling
inline constexpr double Gt3FloorFrictionMu=0.45;             // dimensionless, titanium-on-asphalt skid friction

// [Source] Porsche 911 GT3 R (992) underbody & baked 58.00 mm front splitter floor geometry
// (Docs/Vehicles/Porsche992GT3R/Model-Spec.md, StaticShellLiftM = 0.0, 39/61 rear-engine CG).
inline constexpr double Porsche992FloorStaticHeightM=0.0580;    // m (58.00 mm), [Real] baked SM_Porsche992GT3R_Shell front splitter height
inline constexpr double Porsche992FloorPlankClearanceM=0.006;   // m (6.0 mm), [Real] progressive titanium skid-block engagement clearance
inline constexpr double Porsche992FloorFrontOverhangM=2.20;     // m, [Real] CG-to-flat-front-splitter skid edge lever arm (50 mm shorter than Huracan)
inline constexpr double Porsche992FloorRearOverhangM=0.9824;    // m, [Real] CG-to-rear-axle flat floor trailing edge before diffuser upsweep
inline constexpr double Porsche992FloorWidthM=1.24;             // m, [Real] 992 flat central splitter / FIA skid beam lateral span

// [Source] Mercedes-AMG GT3 Evo underbody & 58.00 mm front splitter floor geometry (51/49 front-mid CG).
inline constexpr double MercedesAmgFloorStaticHeightM=0.0580;   // m (58.00 mm), [Real] FIA GT3 static splitter height
inline constexpr double MercedesAmgFloorPlankClearanceM=0.006;  // m (6.0 mm), [Real] progressive titanium skid-block clearance
inline constexpr double MercedesAmgFloorFrontOverhangM=2.12;    // m, [Real/Estimated] CG-to-front-splitter edge lever arm (51/49 CG)
inline constexpr double MercedesAmgFloorRearOverhangM=1.3388;   // m, [Real] CG-to-rear-axle flat floor trailing edge
inline constexpr double MercedesAmgFloorWidthM=1.26;            // m, [Real/Estimated] wide AMG flat splitter / skid beam span

// [Source] BMW M4 GT3 underbody & 58.00 mm front splitter floor geometry (50/50 long-WB 2,917 mm CG).
inline constexpr double BmwM4FloorStaticHeightM=0.0580;         // m (58.00 mm), [Real] FIA GT3 static splitter height
inline constexpr double BmwM4FloorPlankClearanceM=0.006;        // m (6.0 mm), [Real] progressive titanium skid-block clearance
inline constexpr double BmwM4FloorFrontOverhangM=2.24;          // m, [Real/Estimated] CG-to-front-splitter edge lever arm (50/50 long WB)
inline constexpr double BmwM4FloorRearOverhangM=1.4585;         // m, [Real] CG-to-rear-axle flat floor trailing edge
inline constexpr double BmwM4FloorWidthM=1.25;                  // m, [Real/Estimated] M4 flat splitter / skid beam span

// [Source] McLaren 720S GT3 underbody & 58.00 mm front splitter floor geometry (42/58 mid-engine CG).
inline constexpr double McLaren720SFloorStaticHeightM=0.0580;   // m (58.00 mm), [Real] FIA GT3 static splitter height
inline constexpr double McLaren720SFloorPlankClearanceM=0.006;  // m (6.0 mm), [Real] progressive titanium skid-block clearance
inline constexpr double McLaren720SFloorFrontOverhangM=2.26;    // m, [Real/Estimated] CG-to-front-splitter edge lever arm (42/58 CG)
inline constexpr double McLaren720SFloorRearOverhangM=1.1214;   // m, [Real] CG-to-rear-axle flat floor trailing edge
inline constexpr double McLaren720SFloorWidthM=1.22;            // m, [Real/Estimated] 720S flat splitter / skid beam span

// [Real/Source] Xiaomi SU7 Ultra underbody floor geometry (SU7Layout 3.00 m wheelbase, 100 mm static ride).
// Symmetric pitch arm (0.5 * WheelbaseM = 1.50 m) guarantees exact zero phantom pitch torque on a level
// flat drop landing (FrontForceN == RearForceN) while restoring nose-dive / rear-squat pitch cleanly.
inline constexpr double Su7FloorStaticHeightM   = 0.100;                                     // m (100.0 mm), [Real] nominal SU7 static underbody clearance
inline constexpr double Su7FloorFrontOverhangM  = 0.5 * 0.01 * (SU7Layout.Front + SU7Layout.Rear); // m (1.50 m), [Real] symmetric SU7 underbody front pitch arm
inline constexpr double Su7FloorRearOverhangM   = 0.5 * 0.01 * (SU7Layout.Front + SU7Layout.Rear); // m (1.50 m), [Real] symmetric SU7 underbody rear pitch arm

// [Real/Source] Legacy SU7 non-bAeroGT front downforce share (matching TourAero::FAeroMap::Production 40/60).
inline constexpr double LegacySu7FrontAeroShare=0.40;            // dimensionless, [Real]
// [Real/Estimated] Shared chassis origin height & legacy SU7 aero proxy bounds (Physics 1.0 Pillar B).
inline constexpr double NominalChassisOriginHeightM=0.50;        // m (500 mm), [Real] static chassis origin height above flat road
inline constexpr double LegacySu7AeroStaticRideHeightM=0.10;     // m (100 mm), [Real] SU7 road-car static aero ride height
inline constexpr double LegacySu7AeroMinRideHeightM=0.015;       // m (15 mm), [Tuned] SU7 minimum aero ride-height clamp
inline constexpr double LegacySu7AeroMaxRideHeightM=0.45;        // m (450 mm), [Tuned] SU7 maximum aero ride-height clamp
inline constexpr double MaxAntiGeometryFrac=0.50;                // dimensionless, [Tuned] upper safety clamp on anti-dive / anti-squat fraction
inline constexpr double MinGeometrySpanM=0.50;                   // m, [Tuned] minimum wheelbase/track denominator safety floor
inline constexpr double MinRollCenterHeightM=-0.10;              // m (-100 mm), [Tuned] lower physical safety bound on roll-center height
inline constexpr double MaxRollCenterCgRatio=0.50;               // dimensionless, [Tuned] upper RC/CG height ratio cap for kinematic lateral load transfer
inline constexpr double DefaultGravityAccelMps2=9.81;            // m/s^2, [Real] standard gravitational acceleration fallback
inline constexpr double DefaultGyroTorqueLimitNm=400.0;          // N*m, [Tuned] safety clamp on front-wheel steering gyroscopic precession torque

// [Tuned] Named SI contact, footprint, steering & floor constants (zero inline magic floats in TourContact.h).
namespace Constants
{
    inline constexpr double CmToM = 0.01;                         // m/cm, [Real] Unreal cm to SI m
    inline constexpr double HalfTrackCmToTrackM = 0.02;           // m/cm, [Real] half-track cm to full track m
    inline constexpr double MinRollCenterMaxClampM = 0.05;        // m, [Tuned] lower floor on upper RC clamp
    inline constexpr double MinCgHeightFloorM = 0.10;             // m, [Tuned] denominator floor for RC/CG ratio
    inline constexpr double FallbackTireWidthM = 0.28;            // m, [Estimated] fallback tread width if non-finite
    inline constexpr double GravelSinkageActiveEps = 1.0e-6;      // dimensionless, [Tuned] gravel blend threshold
    inline constexpr double GravelSinkageClearEpsM = 1.0e-9;      // m, [Tuned] sinkage snap-to-zero threshold
    inline constexpr double GravelLoadNormMin = 0.3;              // dimensionless, [Tuned] lower gravel load-norm clamp
    inline constexpr double GravelLoadNormMax = 1.8;              // dimensionless, [Tuned] upper gravel load-norm clamp
    inline constexpr double Su7FloorClearanceM = 0.025;           // m, [Estimated] legacy SU7 underbody floor clearance
    inline constexpr double Su7FloorStiffnessNPerM = 60000.0;     // N/m, [Estimated] legacy SU7 underbody contact stiffness
    inline constexpr double Su7FloorDamperNsPerM = 1500.0;        // N*s/m, [Estimated] legacy SU7 underbody contact damping
    inline constexpr double Su7FloorMaxForceN = 25000.0;          // N, [Tuned] legacy SU7 underbody force ceiling
    inline constexpr double SuspLutHalfSpanM = 0.12;              // m, [Real] suspension LUT travel half-span (matches TravelLimit)
    inline constexpr double SuspLutFullSpanM = 0.24;              // m, [Real] suspension LUT full travel span (2 * TravelLimit)
    inline constexpr double DefaultLedgerRelTol = 1.0e-6;         // dimensionless, [Tuned] FForceLedger::Validate default tolerance
    inline constexpr double HeightBoundsInitM = 1.0e9;            // m, [Tuned] sentinel min/max height accumulator init
    inline constexpr double InvalidPatchHeightM = -1000.0;        // m, [Tuned] invalid sample ground-height cutoff
    inline constexpr double NoGroundSentinelHeightM = -10000.0;   // m, [Tuned] empty-patch sentinel ground Z
    inline constexpr double PlaneSlopeDenomEps = 1.0e-12;         // m^2, [Tuned] least-squares plane slope denominator floor
    inline constexpr double PlaneFlatResidualMaxM = 2.0e-4;       // m (0.2 mm), [Tuned] planarity residual ceiling for slope normal
    inline constexpr double PlaneMaxSlope = 4.0;                  // dimensionless, [Tuned] safety clamp on fitted road slope
    inline constexpr double SteerActiveEpsDeg = 1.0e-9;           // deg, [Tuned] non-zero steer gate
    inline constexpr double UniformHeightTolM = 1.0e-7;           // m, [Tuned] uniform-patch height equality tolerance
    inline constexpr double UniformNormalTol = 1.0e-5;            // dimensionless, [Tuned] uniform-patch Up normal tolerance
    inline constexpr double ActiveWeightMinEps = 1.0e-12;         // dimensionless, [Tuned] active footprint weight floor
    inline constexpr double ActiveHeightTieEpsM = 1.0e-9;         // m, [Tuned] representative-point height tie tolerance
    inline constexpr double MinPatchNormalZ = 0.1;                // dimensionless, [Tuned] minimum valid averaged contact normal Z
    inline constexpr double MinUpDotFloor = 0.1;                  // dimensionless, [Tuned] floor on Up|RoadUp in roll atan2
    inline constexpr double RoadUpSqEps = 1.0e-6;                 // dimensionless, [Tuned] non-zero road-normal sum threshold
    inline constexpr double AirborneArmDropZOffsetM = 0.62;       // m, [Estimated] airborne contact-arm vertical drop offset
    inline constexpr double TravelEvalEpsM = 1.0e-6;              // m, [Tuned] non-zero travel gate for LUT lookup
    inline constexpr double AeroPitchSinClamp = 0.35;             // dimensionless, [Tuned] aero pitch sin clamp (~20.5 deg)
    inline constexpr double MinSubstepDtS = 1.0e-6;               // s, [Tuned] safe inverse-step floor
    inline constexpr double MaxAssistSteerRateRadS = 20.0;        // rad/s, [Tuned] steering rate derivative clamp
    inline constexpr double StartHoldMinLoadN = 1.0e-3;           // N, [Tuned] supported-load gate for start-hold anchor
    inline constexpr double StartHoldMinMagN = 1.0e-9;            // N, [Tuned] non-zero hold-force clamp guard
    inline constexpr double KerbContactMinFraction = 0.10;        // dimensionless, [Tuned] kerb patch fraction activating legacy buzz
    inline constexpr double MinVisualWheelRadiusM = 0.1;          // m, [Tuned] visual wheel-spin radius denominator floor
    inline constexpr double LegacySu7SteerTrackM = 1.70;          // m, [Real] legacy SU7 nominal track width for steering geometry
    inline constexpr double GravelSteerSinClampRad = 0.75;        // rad (~43 deg), [Tuned] gravel berm steer angle clamp
    inline constexpr double FfbPeakTorqueFloorNm = 1.0e-6;        // N*m, [Tuned] FFB normalization denominator floor
    inline constexpr double GyroSteerRateEpsRadS = 1.0e-4;        // rad/s, [Tuned] gyroscopic precession active steer-rate gate
    inline constexpr double LegacySu7FloorMinRideM = 0.01;        // m (10 mm), [Tuned] legacy SU7 floor ride-height proxy floor
    inline constexpr double PercentToFractionDivisor = 100.0;     // %, [Real] percentage to dimensionless fraction divisor
    inline constexpr double MToCm = 100.0;                        // cm/m, [Real] SI meters to Unreal centimetres
    inline constexpr double MaxAssistYawAccelRadS2 = 100.0;       // rad/s^2, [Tuned] ESC yaw acceleration clamp
    inline constexpr double FloorPitchSinClamp = 0.25;            // dimensionless, [Tuned] floor contact pitch sin clamp (~14.5 deg)
    inline constexpr double QuarterMeanWeight = 0.25;             // dimensionless, [Real] 4-wheel arithmetic mean weight (1/4)
    // Physics 1.4 Pillar 2A: Safe positive mechanical trail clamp band [8 mm, 45 mm]
    // guaranteeing steering self-aligning torque NEVER reverses under extreme braking pitch.
    inline constexpr double MinPitchCoupledTrailM = 0.008;        // m (8.0 mm), [Real/Safety] positive trail lower clamp
    inline constexpr double MaxPitchCoupledTrailM = 0.045;        // m (45.0 mm), [Real/Safety] mechanical trail upper clamp
    // Physics 1.6 Wave 1A: GT3 Caster camber gain clamp & 960 Hz ambient wind soft-cap / low-speed gate.
    inline constexpr double MaxEffectiveCasterRad = 0.35;         // rad (~20 deg), [Tuned] effective pitch-coupled caster clamp
    inline constexpr double WindActiveEpsMps = 1.0e-6;            // m/s, [Tuned] non-zero wind vector gate
    inline constexpr double WindGateSpeedOnsetMps = 3.0;          // m/s, [Tuned] low-speed wind fade-in onset preventing standstill creep
    inline constexpr double WindGateSpeedFullMps = 12.0;          // m/s, [Tuned] speed at full ambient wind coupling
    inline constexpr double WindSoftKneeMps = 6.0;                // m/s, [Tuned] lossless pass-through ceiling (Clear 1.84 / LightRain 2.8-4.8 m/s)
    inline constexpr double MaxPhysicsWindMps = 8.0;              // m/s (28.8 km/h), [Tuned] smooth soft-cap ceiling for HeavyRain 10.3 m/s gusts
}

// Physics 1.6 Wave 1A: Smoothly soft-caps ambient wind speed at MaxPhysicsWindMps (8.0 m/s)
// while passing Clear (1.84 m/s) and LightRain (2.8-4.8 m/s) winds <= 6.0 m/s losslessly.
inline FVector ClampPhysicsWindMps(const FVector& RawWindWorldMps)
{
    if (!FMath::IsFinite(RawWindWorldMps.X) || !FMath::IsFinite(RawWindWorldMps.Y) || !FMath::IsFinite(RawWindWorldMps.Z))
    {
        return FVector::ZeroVector;
    }
    const double Mag = RawWindWorldMps.Size();
    if (Mag <= Constants::WindSoftKneeMps)
    {
        return RawWindWorldMps;
    }
    const double Headroom = FMath::Max(0.1, Constants::MaxPhysicsWindMps - Constants::WindSoftKneeMps);
    const double EffMag = Constants::WindSoftKneeMps
        + Headroom * FMath::Tanh((Mag - Constants::WindSoftKneeMps) / Headroom);
    return RawWindWorldMps * (FMath::Min(EffMag, Constants::MaxPhysicsWindMps) / Mag);
}

// Physics 1.4 Pillar 2A: Pitch-coupled effective mechanical kingpin trail for GT3.
// Nose dive (PitchRad < 0) reduces effective caster by PitchRad, shortening trail by
// R_tire * sin(PitchRad) (~ -8.9 mm / -33..-36% at -1.5 deg heavy trail braking),
// clamped strictly inside [8 mm, 45 mm] so self-aligning torque never reverses.
inline double ComputePitchCoupledTrailM(double LutTrailM, double FrontTireRadiusM, double PitchRad)
{
    if (!FMath::IsFinite(LutTrailM))
    {
        return Constants::MinPitchCoupledTrailM;
    }
    const double SafeR = (FMath::IsFinite(FrontTireRadiusM) && FrontTireRadiusM > 0.) ? FrontTireRadiusM : 0.;
    const double SafePitch = FMath::IsFinite(PitchRad) ? PitchRad : 0.;
    return FMath::Clamp(LutTrailM + SafeR * FMath::Sin(SafePitch),
        Constants::MinPitchCoupledTrailM, Constants::MaxPitchCoupledTrailM);
}

// [Real] Exact zero-sum kinematic lateral load transfer through axle roll center:
//   dFz_RC = (Fy_axle * h_RC) / TrackM
// Positive Fy_axle (+Y right turn) loads the outer left wheel (+dFz_RC) and unloads
// the inner right wheel (-dFz_RC). Clamped symmetrically by both unilateral 0 N floor
// and MaxLoadN ceiling so the applied pair (+dFz, -dFz) is strictly zero-sum.
inline double ApplyRollCenterLoadTransfer(
    double FyAxleN, double RollCenterHeightM, double TrackM, double CgHeightM,
    double MaxLoadN, double& InOutLeftLoadN, double& InOutRightLoadN)
{
    if (!FMath::IsFinite(FyAxleN) || !FMath::IsFinite(RollCenterHeightM)
        || !FMath::IsFinite(TrackM) || TrackM < MinGeometrySpanM)
    {
        return 0.0;
    }
    const double MaxRcM = FMath::Max(Constants::MinRollCenterMaxClampM,
        MaxRollCenterCgRatio * FMath::Max(Constants::MinCgHeightFloorM, CgHeightM));
    const double SafeRcM = FMath::Clamp(RollCenterHeightM, MinRollCenterHeightM, MaxRcM);
    const double RawTransferN = (FyAxleN * SafeRcM) / TrackM;
    const double MaxPosN = FMath::Min(InOutRightLoadN, FMath::Max(0.0, MaxLoadN - InOutLeftLoadN));
    const double MaxNegN = FMath::Min(InOutLeftLoadN, FMath::Max(0.0, MaxLoadN - InOutRightLoadN));
    const double AppliedN = FMath::Clamp(RawTransferN, -MaxNegN, MaxPosN);
    InOutLeftLoadN += AppliedN;
    InOutRightLoadN -= AppliedN;
    return AppliedN;
}

// [Real/Estimated] Tire contact-patch footprint geometry constants (SI m).
// Longitudinal patch half-length = 135 mm (270 mm contact length); lateral half-width
// derives from per-car per-corner tire tread width (0.5 * TireWidthMForCorner).
inline constexpr double ContactPatchHalfLengthM=0.135;           // m, longitudinal contact patch half-length
inline constexpr double MinContactPatchHalfWidthM=0.080;         // m, minimum physical tread half-width safety floor
inline constexpr double MaxContactPatchHalfWidthM=0.250;         // m, maximum physical tread half-width safety ceiling

// [Real/Tuned] Smooth unilateral tire-contact air-gap blend span (m, 5.0 mm) past the
// unloaded tire carcass surface (HubZ - RoadZ > StaticLoadN / TireRateNPerM).
// When StepUnsprungCoupled() detects unilateral contact loss (UnsprungTireLoadN <= 0)
// AND the wheel hub has physically separated above the unloaded carcass surface (AirGapM > 0),
// chassis normal load blends smoothly to exact 0.0 N over [0, 5 mm] air gap (zero phantom
// mid-air grip on sharp kerb drops/crests), while grounded compressions (AirGapM <= 0,
// including 49.5 mm FIA kerb ramps and 0.5 m drop landings) remain exact 1.0 (bit-identical).
inline constexpr double UnsprungAirGapFullM=0.005;               // m (5.0 mm)

inline double ComputeContactPatchHalfWidthM(bool bGT3Profile, const TourUltra::FVehicleProfile& Prof, int32 Corner)
{
    const double WidthM = bGT3Profile
        ? Prof.TireWidthMForCorner(Corner)
        : SU7Layout.TireWidthForCorner(Corner);
    return FMath::Clamp(0.5 * (FMath::IsFinite(WidthM) ? WidthM : Constants::FallbackTireWidthM),
        MinContactPatchHalfWidthM, MaxContactPatchHalfWidthM);
}

inline double ComputeUnsprungContactGate(
    double UnsprungTireLoadN, double HubZM, double RoadZM,
    double StaticLoadN, double TireRateNPerM)
{
    if (!FMath::IsFinite(UnsprungTireLoadN) || UnsprungTireLoadN > 0.0)
    {
        return 1.0;
    }
    if (!FMath::IsFinite(HubZM) || !FMath::IsFinite(RoadZM))
    {
        return 0.0;
    }
    const double StaticDeflM = (FMath::IsFinite(StaticLoadN) && FMath::IsFinite(TireRateNPerM) && TireRateNPerM > 1.0)
        ? FMath::Max(0.0, StaticLoadN / TireRateNPerM)
        : 0.0;
    const double AirGapM = (HubZM - RoadZM) - StaticDeflM;
    if (AirGapM <= 0.0)
    {
        return 1.0;
    }
    return 1.0 - FMath::SmoothStep(0.0, UnsprungAirGapFullM, AirGapM);
}

// [Real/Estimated] Option B FIA Grade 1 pea-gravel soft-bed wheel sinkage & unsprung compliance
// (FIA Appendix O 200-300 mm washed river pea-gravel beds: 15-45 mm vertical carcass sinkage,
// softer granular bed compliance, higher rebound energy absorption, and lateral berm steering tug).
inline constexpr double GravelBaseSinkageM=0.018;               // m (18 mm), [Real/Estimated] baseline carcass sinkage on gravel
inline constexpr double GravelLoadSinkageM=0.016;               // m (16 mm), [Estimated] load-proportional additional sinkage at 4 kN
inline constexpr double GravelSinkageLoadRefN=4000.0;           // N, [Real] reference static wheel load for sinkage scaling
inline constexpr double GravelSinkageMinM=0.015;                // m (15 mm), [Real/Estimated] minimum full-gravel sinkage depth
inline constexpr double GravelSinkageMaxM=0.045;                // m (45 mm), [Real/Estimated] maximum full-gravel sinkage cap (<58 mm GT3 splitter)
inline constexpr double GravelSinkageSkimStartMps=10.0;         // m/s (36 km/h), [Estimated] high-speed granular skimming onset
inline constexpr double GravelSinkageSkimFullMps=45.0;          // m/s (162 km/h), [Estimated] full granular skimming reduction speed
inline constexpr double GravelSinkageSkimReduction=0.35;        // dimensionless, [Estimated] 35% shallower sinkage while skimming at speed
inline constexpr double GravelSinkageTauS=0.060;                // s (60 ms), [Tuned] first-order sinkage transition filter preventing step spikes
inline constexpr double GravelBedStiffnessScale=0.55;           // dimensionless, [Estimated] loose gravel bed vertical stiffness ratio vs 220 kN/m asphalt
inline constexpr double GravelBedDampingScale=1.60;             // dimensionless, [Estimated] granular stone damping multiplier vs 650 N*s/m sidewall
inline constexpr double GravelSteerPlowArmM=0.018;              // m (18 mm), [Estimated] lateral gravel berm steering resistance arm
inline constexpr double GravelSteerPlowSpeedFloorMps=1.5;       // m/s (5.4 km/h), [Tuned] gravel steering resistance speed gate onset
inline constexpr double GravelSteerPlowSpeedFullMps=12.0;       // m/s (43.2 km/h), [Tuned] gravel steering resistance full speed
inline constexpr double GravelSteerPlowMaxRimNm=3.20;           // N*m, [Tuned] peak lateral gravel berm resistance on steering rim
// [Tuned] Minimum surface wetness fraction classifying dry asphalt as WetAsphalt in unified slip telemetry.
inline constexpr double SlipWetAsphaltThreshold=0.15;           // dimensionless

inline TourSlip::ESurfaceKind ResolveSlipSurfaceKind(int32 RawSurfaceKind, bool bAsphalt, double Wetness)
{
    if (RawSurfaceKind >= 0 && RawSurfaceKind < TourSlip::SurfaceKindCount)
    {
        const TourSlip::ESurfaceKind Kind = static_cast<TourSlip::ESurfaceKind>(RawSurfaceKind);
        if (Kind == TourSlip::ESurfaceKind::DryAsphalt && Wetness >= SlipWetAsphaltThreshold)
            return TourSlip::ESurfaceKind::WetAsphalt;
        return Kind;
    }
    if (!bAsphalt) return TourSlip::ESurfaceKind::Grass;
    return (Wetness >= SlipWetAsphaltThreshold)
        ? TourSlip::ESurfaceKind::WetAsphalt
        : TourSlip::ESurfaceKind::DryAsphalt;
}

inline double ComputeGravelTargetSinkageM(double GravelFraction, double StaticLoadN, double SpeedMps)
{
    const double G = FMath::Clamp(FMath::IsFinite(GravelFraction) ? GravelFraction : 0.0, 0.0, 1.0);
    if (G <= Constants::GravelSinkageActiveEps) return 0.0;
    const double LoadNorm = FMath::Clamp(FMath::Max(0.0, StaticLoadN) / GravelSinkageLoadRefN,
        Constants::GravelLoadNormMin, Constants::GravelLoadNormMax);
    const double V = FMath::Abs(FMath::IsFinite(SpeedMps) ? SpeedMps : 0.0);
    const double Skim = 1.0 - GravelSinkageSkimReduction * FMath::SmoothStep(GravelSinkageSkimStartMps, GravelSinkageSkimFullMps, V);
    const double DepthM = FMath::Clamp(GravelBaseSinkageM + GravelLoadSinkageM * LoadNorm * Skim,
        GravelSinkageMinM, GravelSinkageMaxM);
    return G * DepthM;
}

inline TourSurface::FFloorConfig MakeFloorConfig(bool bUseGt3)
{
    TourSurface::FFloorConfig Cfg;
    if (bUseGt3)
    {
        Cfg.ClearanceM=Gt3FloorPlankClearanceM;
        Cfg.StiffnessNPerM=Gt3FloorStiffnessNPerM;
        Cfg.DamperNsPerM=Gt3FloorDamperNsPerM;
        Cfg.MaxForceN=Gt3FloorMaxForceN;
        Cfg.FrictionMu=Gt3FloorFrictionMu;
        Cfg.CgFromFrontM=Gt3FloorFrontOverhangM;
        Cfg.WheelbaseM=Gt3FloorFrontOverhangM+Gt3FloorRearOverhangM;
        Cfg.TrackM=Gt3FloorWidthM;
    }
    else
    {
        Cfg.ClearanceM=Constants::Su7FloorClearanceM;
        Cfg.StiffnessNPerM=Constants::Su7FloorStiffnessNPerM;
        Cfg.DamperNsPerM=Constants::Su7FloorDamperNsPerM;
        Cfg.MaxForceN=Constants::Su7FloorMaxForceN;
    }
    return Cfg;
}

// Table-driven constexpr POD registry for FIA GT3 underbody floor geometry (Huracan..McLaren720S).
struct FGt3FloorGeometryRow
{
    double StaticHeightM;
    double PlankClearanceM;
    double FrontOverhangM;
    double RearOverhangM;
    double WidthM;
};

inline constexpr FGt3FloorGeometryRow Gt3FloorTable[5] = {
    { Gt3FloorStaticHeightM,         Gt3FloorPlankClearanceM,         Gt3FloorFrontOverhangM,         Gt3FloorRearOverhangM,         Gt3FloorWidthM },
    { Porsche992FloorStaticHeightM,  Porsche992FloorPlankClearanceM,  Porsche992FloorFrontOverhangM,  Porsche992FloorRearOverhangM,  Porsche992FloorWidthM },
    { MercedesAmgFloorStaticHeightM, MercedesAmgFloorPlankClearanceM, MercedesAmgFloorFrontOverhangM, MercedesAmgFloorRearOverhangM, MercedesAmgFloorWidthM },
    { BmwM4FloorStaticHeightM,       BmwM4FloorPlankClearanceM,       BmwM4FloorFrontOverhangM,       BmwM4FloorRearOverhangM,       BmwM4FloorWidthM },
    { McLaren720SFloorStaticHeightM, McLaren720SFloorPlankClearanceM, McLaren720SFloorFrontOverhangM, McLaren720SFloorRearOverhangM, McLaren720SFloorWidthM },
};

inline TourSurface::FFloorConfig MakeFloorConfigForVehicle(ETourVehicleId Id, bool bUseGt3)
{
    TourSurface::FFloorConfig Cfg = MakeFloorConfig(bUseGt3);
    if (!bUseGt3) return Cfg;
    const int32 RawIdx = static_cast<int32>(Id) - 1;
    const int32 RowIdx = (RawIdx >= 0 && RawIdx < UE_ARRAY_COUNT(Gt3FloorTable)) ? RawIdx : 0;
    const FGt3FloorGeometryRow& Row = Gt3FloorTable[RowIdx];
    Cfg.ClearanceM = Row.PlankClearanceM;
    Cfg.CgFromFrontM = Row.FrontOverhangM;
    Cfg.WheelbaseM = Row.FrontOverhangM + Row.RearOverhangM;
    Cfg.TrackM = Row.WidthM;
    return Cfg;
}

inline void GetFloorGeometryForVehicle(ETourVehicleId Id, double& OutStaticHeightM, double& OutFrontOverhangM, double& OutRearOverhangM)
{
    if (Id == ETourVehicleId::Su7Ultra)
    {
        OutStaticHeightM = Su7FloorStaticHeightM;
        OutFrontOverhangM = Su7FloorFrontOverhangM;
        OutRearOverhangM = Su7FloorRearOverhangM;
        return;
    }
    const int32 RawIdx = static_cast<int32>(Id) - 1;
    const int32 RowIdx = (RawIdx >= 0 && RawIdx < UE_ARRAY_COUNT(Gt3FloorTable)) ? RawIdx : 0;
    const FGt3FloorGeometryRow& Row = Gt3FloorTable[RowIdx];
    OutStaticHeightM = Row.StaticHeightM;
    OutFrontOverhangM = Row.FrontOverhangM;
    OutRearOverhangM = Row.RearOverhangM;
}
constexpr double Mass=TourUltra::FSpec::Mass, Ratio=Mass/1300.;
inline double LoadN(double Static,double Travel,double Speed)
{
    return TourVehicle::CornerLoad(Static,Travel,-Speed,Ratio).Load;
}
struct FBody
{
    FVector X,V,W;
    FQuat R;
    FVector Moment;
    double Gravity;
    double MassKg=TourUltra::FSpec::Mass;
    double AngularDampingPerS=DefaultAngularDampingPerS;
    void Advance(const FVector& Force,const FVector& Torque,double Dt)
    {
        V+=(Force/MassKg+FVector(0,0,Gravity))*Dt;
        W+=R.RotateVector(R.UnrotateVector(Torque)/Moment)*Dt;
        if (AngularDampingPerS>0.) W*=FMath::Max(0.,1.-AngularDampingPerS*Dt);
        X+=V*Dt;
        R=(FQuat(W.X*Dt*.5,W.Y*Dt*.5,W.Z*Dt*.5,1.)*R).GetNormalized();
    }
};

struct FControls
{
    double Pedal=0.,Brake=0.,Steer=0.,Grip=1.,Wetness=0.;
    int32 ShiftRequest=0;         // -1 down, 0 none, +1 up (manual paddles; sets ManualShiftHoldTimer)
    double AeroDraft=0.;          // [0..1] normalized slipstream factor forwarded to Vehicle->AeroDraft
    int32 AdvisoryShiftRequest=0; // -1 down, 0 none, +1 up (AI/ECU advisory; does NOT set ManualShiftHoldTimer)
    bool bStartHold=false;        // Standing-start 10 s grid hold: pin vehicle on road plane while allowing free revving
    // Wave 0 lock-free 2048x64 wetness/dynamic dry-line snapshot shared read-only with 960 Hz Chaos PT.
    TSharedPtr<const TourWetness::FTourWetnessSnapshot> WetnessSnapshot;
    // True ONLY when a legacy explicit wetness override is active with WetnessSnapshot == nullptr.
    bool bLegacyWetnessOverride=false;
    // Physics 1.6 Wave 1A: Optional ambient air density & world wind vector (0-ULP sea-level still-air defaults).
    double AeroAirDensityKgM3=TourUltra::FSpec::AirDensity;
    FVector AeroWindWorldMps=FVector::ZeroVector;
    // Physics 2.1 Pillar 3 (P2): Optional unified track ambient temperature (C; < -500 sentinel keeps default).
    double AmbientTempC=TourPhysics::FTrackEnvironment::UnsetTempSentinelC;
};

// Precomputed full-travel 3D suspension kinematics LUT from TourSuspensionGeometry
// (17 nodes across [-0.12, +0.12] m, zero heap allocations, < 20 ns/substep).
struct FSuspensionLut
{
    static constexpr int32 Nodes=17;
    double CamberDelta[4][Nodes]={};
    double ToeDelta[4][Nodes]={};
    double AntiDivePct[4]={};
    double AntiSquatPct[4]={};
    double StaticBrakeShare[4]={0.60, 0.60, 0.40, 0.40};
    double RollCenterHeightM[4]={};
    double TrailM[2]={};
    double ScrubRadiusM[2]={};
    // Physics 1.4 Pillar 2A: 17-node full-travel dynamic kinematics tables
    // (exact match to static S0 scalars at Travel == 0, node index 8).
    double RollCenterM[4][Nodes]={};
    double AntiDivePctLut[4][Nodes]={};
    double AntiSquatPctLut[4][Nodes]={};
    double TrailMLut[2][Nodes]={};
    double ScrubMLut[2][Nodes]={};
    // Physics 1.6 Wave 1A: 17-node front kingpin Caster & KPI LUTs for steering camber gain.
    double CasterRadLut[2][Nodes]={};
    double KingpinInclRadLut[2][Nodes]={};
    explicit FSuspensionLut(const TourSuspension::FVehicleGeometry& Geom)
    {
        for (int32 I=0; I<4; ++I)
        {
            const auto S0=Geom.Kinematics(I,0.);
            AntiDivePct[I]=S0.AntiDivePct;
            AntiSquatPct[I]=S0.AntiSquatPct;
            StaticBrakeShare[I]=Geom.Corner(I).Hardpoints.BrakeShare;
            RollCenterHeightM[I]=S0.RollCenterHeightM;
            if (I<2)
            {
                TrailM[I]=S0.TrailM;
                ScrubRadiusM[I]=S0.ScrubRadiusM;
            }
            for (int32 K=0; K<Nodes; ++K)
            {
                const double T=-Constants::SuspLutHalfSpanM+Constants::SuspLutFullSpanM*(double(K)/double(Nodes-1));
                const auto SK=Geom.Kinematics(I,T);
                CamberDelta[I][K]=SK.CamberRad-S0.CamberRad;
                ToeDelta[I][K]=SK.ToeRad-S0.ToeRad;
                RollCenterM[I][K]=SK.RollCenterHeightM;
                AntiDivePctLut[I][K]=SK.AntiDivePct;
                AntiSquatPctLut[I][K]=SK.AntiSquatPct;
                if (I<2)
                {
                    TrailMLut[I][K]=SK.TrailM;
                    ScrubMLut[I][K]=SK.ScrubRadiusM;
                    CasterRadLut[I][K]=SK.CasterRad;
                    KingpinInclRadLut[I][K]=SK.KingpinInclRad;
                }
            }
        }
    }
    FSuspensionLut() : FSuspensionLut(TourSuspension::FVehicleGeometry::MakeSU7()) {}
    static double LerpNode(const double (&Table)[Nodes], double Travel)
    {
        const double U=FMath::Clamp((Travel+Constants::SuspLutHalfSpanM)/Constants::SuspLutFullSpanM,0.,1.)*double(Nodes-1);
        const int32 Lo=FMath::Clamp(int32(U),0,Nodes-2);
        const double F=U-double(Lo);
        return FMath::Lerp(Table[Lo],Table[Lo+1],F);
    }
    void Eval(int32 I,double Travel,double& OutCamber,double& OutToe) const
    {
        const double U=FMath::Clamp((Travel+Constants::SuspLutHalfSpanM)/Constants::SuspLutFullSpanM,0.,1.)*double(Nodes-1);
        const int32 Lo=FMath::Clamp(int32(U),0,Nodes-2);
        const double F=U-double(Lo);
        OutCamber=FMath::Lerp(CamberDelta[I][Lo],CamberDelta[I][Lo+1],F);
        OutToe=FMath::Lerp(ToeDelta[I][Lo],ToeDelta[I][Lo+1],F);
    }
    double EvalRollCenterM(int32 I, double Travel) const
    {
        return LerpNode(RollCenterM[FMath::Clamp(I, 0, 3)], Travel);
    }
    double EvalAntiDivePct(int32 I, double Travel) const
    {
        return LerpNode(AntiDivePctLut[FMath::Clamp(I, 0, 3)], Travel);
    }
    double EvalAntiSquatPct(int32 I, double Travel) const
    {
        return LerpNode(AntiSquatPctLut[FMath::Clamp(I, 0, 3)], Travel);
    }
    double EvalTrailM(int32 I, double Travel) const
    {
        return LerpNode(TrailMLut[FMath::Clamp(I, 0, 1)], Travel);
    }
    double EvalScrubM(int32 I, double Travel) const
    {
        return LerpNode(ScrubMLut[FMath::Clamp(I, 0, 1)], Travel);
    }
    double EvalCasterRad(int32 I, double Travel) const
    {
        return LerpNode(CasterRadLut[FMath::Clamp(I, 0, 1)], Travel);
    }
    double EvalKingpinInclRad(int32 I, double Travel) const
    {
        return LerpNode(KingpinInclRadLut[FMath::Clamp(I, 0, 1)], Travel);
    }
};
inline const FSuspensionLut& GetSuspensionLut()
{
    static const FSuspensionLut Lut(TourSuspension::FVehicleGeometry::MakeSU7());
    return Lut;
}
inline const FSuspensionLut& GetSuspensionLutGT3()
{
    static const FSuspensionLut Lut(TourSuspension::FVehicleGeometry::MakeGT3());
    return Lut;
}
inline const FSuspensionLut& GetSuspensionLutForVehicle(ETourVehicleId Id)
{
    static const FSuspensionLut Luts[static_cast<int32>(ETourVehicleId::Count)] = {
        FSuspensionLut(TourSuspension::FVehicleGeometry::MakeForVehicle(ETourVehicleId::Su7Ultra)),
        FSuspensionLut(TourSuspension::FVehicleGeometry::MakeForVehicle(ETourVehicleId::HuracanGt3)),
        FSuspensionLut(TourSuspension::FVehicleGeometry::MakeForVehicle(ETourVehicleId::Porsche992Gt3R)),
        FSuspensionLut(TourSuspension::FVehicleGeometry::MakeForVehicle(ETourVehicleId::MercedesAmgGt3Evo)),
        FSuspensionLut(TourSuspension::FVehicleGeometry::MakeForVehicle(ETourVehicleId::BmwM4Gt3)),
        FSuspensionLut(TourSuspension::FVehicleGeometry::MakeForVehicle(ETourVehicleId::McLaren720SGt3)),
    };
    return Luts[VehicleIdIndex(Id)];
}

struct FPoint
{
    FVector Ground=FVector::ZeroVector;
    double Travel=0.,Beyond=0.;
    bool Supported=false;
    // Step 2 contact-patch summary (trailing, default-initialized).
    FVector Normal=FVector::UpVector;
    int32 SurfaceKind=-1;
    int32 Samples=0,SamplesSupported=0;
    double HeightRangeM=0.,Coverage=0.;
    bool bFootprint=false;
};

// Explicit SI force/torque ledger for one substep (and the averaged outer
// frame). Every applied force/torque term is accumulated exactly once in a
// named bucket; Applied/Torque are what Solve returns as Result.Force/Torque.
// Gravity is informational here because Chaos owns gravity on the production
// path (Result.Force excludes it). No UObject/allocator use: safe in callback.
struct FForceLedger
{
    FVector TireLongitudinal=FVector::ZeroVector;
    FVector TireLateral=FVector::ZeroVector;
    FVector Normal=FVector::ZeroVector;
    FVector AeroDrag=FVector::ZeroVector;
    FVector AeroDownforce=FVector::ZeroVector;
    FVector AeroSide=FVector::ZeroVector;
    FVector Kerb=FVector::ZeroVector;
    FVector Floor=FVector::ZeroVector;
    FVector Applied=FVector::ZeroVector;
    FVector Gravity=FVector::ZeroVector;
    FVector Total=FVector::ZeroVector;
    FVector TorqueTire=FVector::ZeroVector;
    FVector TorqueNormal=FVector::ZeroVector;
    FVector TorqueAero=FVector::ZeroVector;
    FVector TorqueKerb=FVector::ZeroVector;
    FVector TorqueFloor=FVector::ZeroVector;
    FVector Torque=FVector::ZeroVector;
    double WheelFx[4]={0.,0.,0.,0.};
    double WheelFy[4]={0.,0.,0.,0.};
    double WheelFz[4]={0.,0.,0.,0.};
    double WheelGripN[4]={0.,0.,0.,0.};
    double NormalSumN=0.,DownforceN=0.,DragN=0.,GravityN=0.;
    double AppliedDriveN=0.,BrakeN=0.,RollingN=0.,RegenN=0.;
    // Steering-system self-aligning torque sum (N*m about body Up). This is an
    // internal tire/steering moment used for FFB, not a chassis yaw torque;
    // kept out of Torque and out of the applied force sum deliberately.
    double AlignTorqueSumNm=0.;
    void Reset() { *this=FForceLedger(); }
    void Add(const FForceLedger& O,double Weight=1.)
    {
        TireLongitudinal+=O.TireLongitudinal*Weight;
        TireLateral+=O.TireLateral*Weight;
        Normal+=O.Normal*Weight;
        AeroDrag+=O.AeroDrag*Weight;
        AeroDownforce+=O.AeroDownforce*Weight;
        AeroSide+=O.AeroSide*Weight;
        Kerb+=O.Kerb*Weight;
        Floor+=O.Floor*Weight;
        Applied+=O.Applied*Weight;
        Gravity+=O.Gravity*Weight;
        Total+=O.Total*Weight;
        TorqueTire+=O.TorqueTire*Weight;
        TorqueNormal+=O.TorqueNormal*Weight;
        TorqueAero+=O.TorqueAero*Weight;
        TorqueKerb+=O.TorqueKerb*Weight;
        TorqueFloor+=O.TorqueFloor*Weight;
        Torque+=O.Torque*Weight;
        for (int32 I=0; I<4; ++I)
        {
            WheelFx[I]+=O.WheelFx[I]*Weight;
            WheelFy[I]+=O.WheelFy[I]*Weight;
            WheelFz[I]+=O.WheelFz[I]*Weight;
            WheelGripN[I]+=O.WheelGripN[I]*Weight;
        }
        NormalSumN+=O.NormalSumN*Weight;
        DownforceN+=O.DownforceN*Weight;
        DragN+=O.DragN*Weight;
        GravityN+=O.GravityN*Weight;
        AppliedDriveN+=O.AppliedDriveN*Weight;
        BrakeN+=O.BrakeN*Weight;
        RollingN+=O.RollingN*Weight;
        RegenN+=O.RegenN*Weight;
        AlignTorqueSumNm+=O.AlignTorqueSumNm*Weight;
    }
    void Scale(double S)
    {
        TireLongitudinal*=S; TireLateral*=S; Normal*=S; AeroDrag*=S;
        AeroDownforce*=S; AeroSide*=S; Kerb*=S; Floor*=S; Applied*=S;
        Gravity*=S; Total*=S; TorqueTire*=S; TorqueNormal*=S;
        TorqueAero*=S; TorqueKerb*=S; TorqueFloor*=S; Torque*=S;
        for (int32 I=0; I<4; ++I) { WheelFx[I]*=S; WheelFy[I]*=S; WheelFz[I]*=S; WheelGripN[I]*=S; }
        NormalSumN*=S; DownforceN*=S; DragN*=S; GravityN*=S;
        AppliedDriveN*=S; BrakeN*=S; RollingN*=S; RegenN*=S;
        AlignTorqueSumNm*=S;
    }
    bool Validate(double RelativeTolerance=Constants::DefaultLedgerRelTol) const
    {
        const FVector ForceSum=TireLongitudinal+TireLateral+Normal+AeroDrag+AeroDownforce+AeroSide+Kerb+Floor;
        const FVector TorqueSum=TorqueTire+TorqueNormal+TorqueAero+TorqueKerb+TorqueFloor;
        const double FTol=RelativeTolerance*FMath::Max(1.,Applied.Size());
        const double TTol=RelativeTolerance*FMath::Max(1.,Torque.Size());
        if (!Applied.Equals(ForceSum,FTol)) return false;
        if (!Torque.Equals(TorqueSum,TTol)) return false;
        if (!Total.Equals(Applied+Gravity,FTol)) return false;
        double SumFz=0.;
        for (int32 I=0; I<4; ++I)
        {
            if (!FMath::IsFinite(WheelFx[I])||!FMath::IsFinite(WheelFy[I])||!FMath::IsFinite(WheelFz[I])) return false;
            SumFz+=WheelFz[I];
        }
        if (FMath::Abs(SumFz-NormalSumN)>RelativeTolerance*FMath::Max(1.,FMath::Abs(NormalSumN))) return false;
        const double Values[]={TireLongitudinal.X,TireLongitudinal.Y,TireLongitudinal.Z,
            TireLateral.X,TireLateral.Y,TireLateral.Z,Normal.X,Normal.Y,Normal.Z,
            AeroDrag.X,AeroDrag.Y,AeroDrag.Z,AeroDownforce.X,AeroDownforce.Y,AeroDownforce.Z,
            AeroSide.X,AeroSide.Y,AeroSide.Z,Kerb.X,Kerb.Y,Kerb.Z,Floor.X,Floor.Y,Floor.Z,
            Applied.X,Applied.Y,Applied.Z,Gravity.X,Gravity.Y,Gravity.Z,
            Torque.X,Torque.Y,Torque.Z,NormalSumN,DownforceN,DragN,GravityN};
        for (double V : Values) if (!FMath::IsFinite(V)) return false;
        if (!FMath::IsFinite(AlignTorqueSumNm)) return false;
        return true;
    }
};

// Per-wheel contact-patch telemetry averaged across substeps/frames.
struct FContactPatchInfo
{
    double Samples=0.,SamplesSupported=0.;
    double HeightRangeM=0.,Coverage=0.;
    double LenM=0.,SweepM=0.;
    double HeightMinM=0.,HeightMaxM=0.;
    double NormalX=0.,NormalY=0.,NormalZ=0.;
    double KerbFraction=0.,GrassFraction=0.,OffTrackFraction=0.;
    double GravelFraction=0.,SinkageM=0.;
    double WaterDepthMm=0.,PaintFraction=0.,RubberDensity=0.;
    int32 SurfaceKind=-1;
    double SweptHit=0.;
    void Reset() { *this=FContactPatchInfo(); }
    void Add(const FContactPatchInfo& O,double W=1.)
    {
        Samples+=O.Samples*W;
        SamplesSupported+=O.SamplesSupported*W;
        HeightRangeM+=O.HeightRangeM*W;
        Coverage+=O.Coverage*W;
        LenM+=O.LenM*W; SweepM+=O.SweepM*W;
        HeightMinM+=O.HeightMinM*W; HeightMaxM+=O.HeightMaxM*W;
        NormalX+=O.NormalX*W; NormalY+=O.NormalY*W; NormalZ+=O.NormalZ*W;
        KerbFraction+=O.KerbFraction*W;
        GrassFraction+=O.GrassFraction*W;
        OffTrackFraction+=O.OffTrackFraction*W;
        GravelFraction+=O.GravelFraction*W;
        SinkageM+=O.SinkageM*W;
        WaterDepthMm+=O.WaterDepthMm*W;
        PaintFraction+=O.PaintFraction*W;
        RubberDensity+=O.RubberDensity*W;
        SweptHit+=O.SweptHit*W;
        if (W>0. && O.SurfaceKind>=0) SurfaceKind=O.SurfaceKind;
    }
    void Scale(double S)
    {
        Samples*=S; SamplesSupported*=S;
        HeightRangeM*=S; Coverage*=S; LenM*=S; SweepM*=S;
        HeightMinM*=S; HeightMaxM*=S; NormalX*=S; NormalY*=S; NormalZ*=S;
        KerbFraction*=S; GrassFraction*=S; OffTrackFraction*=S;
        GravelFraction*=S; SinkageM*=S;
        WaterDepthMm*=S; PaintFraction*=S; RubberDensity*=S;
        SweptHit*=S;
    }
};

struct FResult
{
    FVector Force=FVector::ZeroVector,Torque=FVector::ZeroVector;
    TourUltra::FOutput Power;
    TourUltra::FContact Tires[4];
    double Rotation[4]={};
    FForceLedger Ledger;
    FContactPatchInfo Patch[4];
    TourSlip::FCarSlipTelemetrySnapshot SlipTelemetry;
};

// Per-substep footprint geometry passed to force application when the contact
// patch is non-uniform (kerb edge, slope, drop edge). Normal load is distributed
// across the active contact samples with their own lever arms.
struct FPatchForce
{
    bool bDistributed=false;
    int32 Count=0;
    FVector Points[TourContactGeometry::MaxFootprintSamples];
    FVector Normals[TourContactGeometry::MaxFootprintSamples];
    double Weights[TourContactGeometry::MaxFootprintSamples];
    double SumWeight=0.;
    FVector ContactNormal=FVector::UpVector;
    FVector ContactCentroid=FVector::ZeroVector;
};

// A single time sample uses one common pose for all four struts. Unilateral,
// velocity-damped springs, exactly the same ride height and limits as the
// renderer. No stored contact across a gap. Solver force includes aerodynamic
// load and drag, and excludes gravity (already owned by Chaos).
template<typename Surface, typename Observe>
void Solve(FBody State,const FControls& Input,TourUltra::FBattery& Battery,double Dt,int32 N,
    Surface&& Height,Observe&& Record,FResult& Result,TourUltra::FVehicleState* Vehicle=nullptr);

// Generic height-callback footprint probe grid (used by pure Solve/tests and
// any caller that does not supply a triangle-mesh query). 9x9 probes over the
// 27 cm x 28 cm patch: <=3.5 cm probe spacing (covering radius ~2.4 cm) so any
// 5 cm strip at any orientation/phase is touched, independent of speed, and
// flat ground collapses to the exact legacy midpoint sample.
template<typename Surface,typename Classify>
void GenericFootprintQuery(const FVector& Center,const FVector& LongAxis,const FVector& LatAxis,
    double HalfLengthM,double HalfWidthM,Surface&& Height,Classify&& ClassifySurface,
    TourContactGeometry::FFootprint& Out)
{
    constexpr int32 LongN=9,LatN=9,HalfL=4,HalfW=4;
    Out=TourContactGeometry::FFootprint();
    Out.Center=Center; Out.LongAxis=LongAxis; Out.LatAxis=LatAxis;
    Out.HalfLengthM=HalfLengthM; Out.HalfWidthM=HalfWidthM;
    const FVector L(FVector(LongAxis.X,LongAxis.Y,0.).GetSafeNormal2D());
    FVector R=LatAxis; R.Z=0.; R=R.GetSafeNormal();
    if (R.IsNearlyZero()) R=FVector(-L.Y,L.X,0.);
    double Heights[LongN*LatN]={};
    double Beyonds[LongN*LatN]={};
    int32 Kinds[LongN*LatN]={};
    int32 Index=0;
    double MinH=Constants::HeightBoundsInitM,MaxH=-Constants::HeightBoundsInitM;
    const double StepL=2.*HalfLengthM/double(LongN-1),StepW=2.*HalfWidthM/double(LatN-1);
    for (int32 IL=0; IL<LongN; ++IL)
    {
        const double Along=HalfLengthM*double(IL-HalfL)/double(HalfL);
        for (int32 IW=0; IW<LatN; ++IW)
        {
            const double Lateral=HalfWidthM*double(IW-HalfW)/double(HalfW);
            FPoint Temp;
            Temp.Ground=Center+L*Along+R*Lateral;
            Temp.Beyond=-1.;
            Temp.Ground.Z=Height(Temp.Ground,Temp.Beyond);
            Temp.Supported=true;
            const int32 Kind=ClassifySurface(Temp);
            Heights[Index]=Temp.Ground.Z;
            Beyonds[Index]=Temp.Beyond;
            Kinds[Index]=Kind;
            MinH=FMath::Min(MinH,Temp.Ground.Z);
            MaxH=FMath::Max(MaxH,Temp.Ground.Z);
            ++Index;
        }
    }
    const int32 CenterIndex=HalfL*LatN+HalfW;
    // Least-squares plane gradient + residual check: only use a tilted
    // normal when the probe grid is genuinely planar (ramp/slope). A coarse
    // grid across a kerb/step discontinuity must not invent a fake slope
    // normal; fall back to world Up (production triangle queries carry exact
    // per-triangle normals instead).
    double SumH=0.,SumLL=0.,SumWW=0.,SumLH=0.,SumWH=0.;
    const double GridN=double(LongN*LatN);
    Index=0;
    for (int32 IL=0; IL<LongN; ++IL)
    {
        const double Along=HalfLengthM*double(IL-HalfL)/double(HalfL);
        for (int32 IW=0; IW<LatN; ++IW)
        {
            const double Lateral=HalfWidthM*double(IW-HalfW)/double(HalfW);
            const double H=Heights[Index++];
            SumH+=H; SumLL+=Along*Along; SumWW+=Lateral*Lateral;
            SumLH+=Along*H; SumWH+=Lateral*H;
        }
    }
    const double MeanH=SumH/GridN;
    const double dHdL=SumLL>Constants::PlaneSlopeDenomEps ? SumLH/SumLL : 0.;
    const double dHdW=SumWW>Constants::PlaneSlopeDenomEps ? SumWH/SumWW : 0.;
    double MaxResidual=0.;
    Index=0;
    for (int32 IL=0; IL<LongN; ++IL)
    {
        const double Along=HalfLengthM*double(IL-HalfL)/double(HalfL);
        for (int32 IW=0; IW<LatN; ++IW)
        {
            const double Lateral=HalfWidthM*double(IW-HalfW)/double(HalfW);
            const double Pred=MeanH+dHdL*Along+dHdW*Lateral;
            MaxResidual=FMath::Max(MaxResidual,FMath::Abs(Heights[Index++]-Pred));
        }
    }
    const FVector Normal=MaxResidual<=Constants::PlaneFlatResidualMaxM ?
        (FVector::UpVector-L*FMath::Clamp(dHdL,-Constants::PlaneMaxSlope,Constants::PlaneMaxSlope)
            -R*FMath::Clamp(dHdW,-Constants::PlaneMaxSlope,Constants::PlaneMaxSlope)).GetSafeNormal() :
        FVector::UpVector;
    Index=0;
    for (int32 IL=0; IL<LongN; ++IL)
    {
        const double Along=HalfLengthM*double(IL-HalfL)/double(HalfL);
        for (int32 IW=0; IW<LatN; ++IW)
        {
            const double Lateral=HalfWidthM*double(IW-HalfW)/double(HalfW);
            TourContactGeometry::FFootprintSample S;
            S.AlongM=Along; S.LateralM=Lateral;
            S.HeightM=Heights[Index];
            S.Ground=Center+L*Along+R*Lateral;
            S.Ground.Z=S.HeightM;
            S.Weight=1./double(LongN*LatN);
            S.SurfaceKind=Kinds[Index];
            S.Beyond=Beyonds[Index];
            S.Normal=Normal;
            Out.AddSample(S);
            ++Index;
        }
    }
    Out.Count=LongN*LatN;
    Out.CenterHeightM=Heights[CenterIndex];
    Out.CenterBeyond=Beyonds[CenterIndex];
    Out.CenterSurfaceKind=Kinds[CenterIndex];
    Out.MinHeightM=MinH; Out.MaxHeightM=MaxH;
    Out.bOverlapHit=false;
    Out.bFieldCoverage=false;
    Out.TrianglesTested=0;
}

// Implementation with optional surface classification and footprint query
// callbacks. Production uses SolveClassifiedFootprint via ContactSim with the
// triangle-mesh rectangle query; pure Solve callers get the generic grid.
template<typename Surface, typename Observe, typename Classify, typename FootprintQuery>
void SolveClassifiedFootprint(FBody State,const FControls& Input,TourUltra::FBattery& Battery,double Dt,int32 N,
    Surface&& Height,Observe&& Record,FResult& Result,TourUltra::FVehicleState* Vehicle,
    Classify&& ClassifySurface,FootprintQuery&& QueryFootprint)
{
    const double H=Dt/N;
    const bool bDamageActiveAtStart=Vehicle && !Vehicle->bPhysicsCompat && Vehicle->DamageState.IsActive();
    const double DamageSteerBiasDeg=bDamageActiveAtStart ? Vehicle->DamageState.SteerBiasDeg() : 0.;
    const double EffectiveSteerDeg=(DamageSteerBiasDeg!=0.) ? (Input.Steer+DamageSteerBiasDeg) : Input.Steer;
    const double Sin=FMath::Sin(FMath::DegreesToRadians(EffectiveSteerDeg));
    const double Cos=FMath::Cos(FMath::DegreesToRadians(EffectiveSteerDeg));
    const bool bSteerActive=Vehicle && Vehicle->bSteeringActive;
    static const TourUltra::FVehicleProfile DefaultProfile;
    const TourUltra::FVehicleProfile& Prof=Vehicle ? Vehicle->Profile : DefaultProfile;
    const bool bGT3Profile=Prof.bGT3();
    // Physics 1.4 Opt-In Endurance Fuel Stint Bridge (default bEnabled == false => 0-ULP unchanged):
    // Dynamically couples live fuel-adjusted mass, longitudinal CG, CG height, and rotational
    // inertia inside the 960 Hz substep loop while maintaining exact FForceLedger closure.
    const bool bFuelStintActive=bGT3Profile && Vehicle && Vehicle->FuelStint.bEnabled;
    const double BodyMass=bFuelStintActive
        ? Vehicle->FuelStint.EffectiveMassKg
        : (State.MassKg>1. ? State.MassKg : Prof.MassKg);
    const FVector BaseMoment=State.Moment;
    // Keep the original SU7 expressions (same operation order) so the
    // calibrated production envelope stays bit-identical.
    const double MassRatio=bGT3Profile ? BodyMass/TourVehicle::ReferenceMassKg : Ratio;
    const double WheelbaseM=Prof.FrontAxleM+Prof.RearAxleM;
    const bool bUseGt3Floor=(bGT3Profile && Vehicle && !Vehicle->bPhysicsCompat);
    const bool bUseGt3Susp=(bGT3Profile && Vehicle && !Vehicle->bPhysicsCompat);
    const TourVehicle::FSuspensionSpec SuspSpec=bUseGt3Susp
        ? TourVehicle::FSuspensionSpec::ForVehicle(Prof.VehicleId)
        : TourVehicle::FSuspensionSpec{};
    TourSteering::FSteerGeometry SteerGeom;
    SteerGeom.WheelbaseM=bGT3Profile ? WheelbaseM : Constants::CmToM*SU7Layout.Base();
    SteerGeom.TrackM=bGT3Profile ? 2.*Prof.HalfTrackM : Constants::HalfTrackCmToTrackM*SU7Layout.HalfTrack;
    SteerGeom.AckermannFactor=bUseGt3Susp ? SuspSpec.AckermannFactor : 1.0;
    const TourSteering::FAnglePair SteerPair=(bSteerActive&&FMath::Abs(EffectiveSteerDeg)>Constants::SteerActiveEpsDeg) ?
        TourSteering::Ackermann(FMath::DegreesToRadians(EffectiveSteerDeg),SteerGeom) : TourSteering::FAnglePair{};
    // Steering geometry is constant for the whole callback; hoist the
    // per-wheel direction trig out of the substep loop (only body yaw changes
    // the base forward vector, so the rotation sin/cos stay constant).
    double SL=0.,CL=1.,SR=0.,CR=1.;
    if (bSteerActive && FMath::Abs(EffectiveSteerDeg)>Constants::SteerActiveEpsDeg)
    {
        const bool bRight=EffectiveSteerDeg>=0.;
        const double LeftDeg=FMath::RadiansToDegrees(bRight ? SteerPair.OuterRad : SteerPair.InnerRad);
        const double RightDeg=FMath::RadiansToDegrees(bRight ? SteerPair.InnerRad : SteerPair.OuterRad);
        SL=FMath::Sin(FMath::DegreesToRadians(LeftDeg));
        CL=FMath::Cos(FMath::DegreesToRadians(LeftDeg));
        SR=FMath::Sin(FMath::DegreesToRadians(RightDeg));
        CR=FMath::Cos(FMath::DegreesToRadians(RightDeg));
    }
    // Physics 2.0 Wave 2 (Seam #1): True 2-DOF series-converted suspension spec for GT3.
    // Converts effective wheel-to-ground rates into coilover wheel-to-hub rates in series
    // with nominal dry tire radial stiffness so static ride height and 1g roll gradient
    // stay within +-0.03 deg of Wave 1 baseline while genuinely coupling hub & chassis.
    // SU7 Ultra EV (bUseGt3Susp == false) is 100% bypassed (0 ULP on 0xABADB4E0010E52CC).
    const bool bTrue2DofGt3=bUseGt3Susp && Vehicle && Vehicle->bUnsprungDynamics;
    TourVehicle::FSuspensionSpec SeriesSuspSpec=SuspSpec;
    if (bTrue2DofGt3)
    {
        const auto NomFrontU=TourVehicle::Unsprung::ResolveAxleUnsprungParams(Prof.VehicleId,true,false);
        const auto NomRearU=TourVehicle::Unsprung::ResolveAxleUnsprungParams(Prof.VehicleId,false,false);
        SeriesSuspSpec=TourVehicle::Unsprung::ConvertToSeries2DofSpec(
            SuspSpec,NomFrontU.TireRateNPerM,NomRearU.TireRateNPerM);
    }
    const TourSurface::FFloorConfig FloorCfg=MakeFloorConfigForVehicle(Prof.VehicleId, bUseGt3Floor);
    double FloorStaticHeightM=Gt3FloorStaticHeightM;
    double FloorFrontOverhangM=Gt3FloorFrontOverhangM;
    double FloorRearOverhangM=Gt3FloorRearOverhangM;
    GetFloorGeometryForVehicle(bGT3Profile ? Prof.VehicleId : ETourVehicleId::Su7Ultra,
        FloorStaticHeightM, FloorFrontOverhangM, FloorRearOverhangM);
    double Gt3AeroRefFrontM = LegacySu7AeroStaticRideHeightM;
    double Gt3AeroRefRearM = LegacySu7AeroStaticRideHeightM;
    if (bUseGt3Susp)
    {
        TourAero::GetStaticRideHeightsM(Prof.VehicleId, Gt3AeroRefFrontM, Gt3AeroRefRearM);
    }
    const FVector InitRight = State.R.GetRightVector();
    const double InitAyMps2 = (State.W ^ State.V) | InitRight;
    const double InitFrontShare=bFuelStintActive
        ? ((WheelbaseM-Vehicle->FuelStint.EffectiveCgFromFrontM)/FMath::Max(MinGeometrySpanM,WheelbaseM))
        : Prof.StaticFrontShare;
    double PrevAxleFyFrontN = bUseGt3Susp ? (BodyMass * InitAyMps2 * InitFrontShare) : 0.0;
    double PrevAxleFyRearN = bUseGt3Susp ? (BodyMass * InitAyMps2 * (1.0 - InitFrontShare)) : 0.0;
    const double PatchHL=ContactPatchHalfLengthM;
    Result.SlipTelemetry=TourSlip::FCarSlipTelemetrySnapshot{};
    for (int32 J=0; J<N; ++J)
    {
        if (Vehicle && !Vehicle->bPhysicsCompat && Vehicle->DamageState.IsEnabled())
        {
            TourDamage::StepRecovery(Vehicle->DamageState, H);
        }
        const bool bDamageActive=Vehicle && !Vehicle->bPhysicsCompat && Vehicle->DamageState.IsActive();
        const double CornerMaxLoadN=bUseGt3Susp ? SuspSpec.MaxLoadN : (TourVehicle::MaxLoadBase*MassRatio);
        auto ApplyCornerDamperDamage=[&](int32 CornerIdx, TourVehicle::FCornerLoad& Corner)
        {
            if (!bDamageActive) return;
            const double DampScale=Vehicle->DamageState.CornerDamperScale(CornerIdx);
            if (DampScale!=1.)
            {
                Corner.Damper*=DampScale;
                Corner.Load=FMath::Clamp(Corner.Spring+Corner.Damper+Corner.BumpStop,0.,CornerMaxLoadN);
            }
        };
        const double StepMassKg=bFuelStintActive ? Vehicle->FuelStint.EffectiveMassKg : BodyMass;
        const double StepFrontAxleM=bFuelStintActive ? Vehicle->FuelStint.EffectiveCgFromFrontM : Prof.FrontAxleM;
        const double StepRearAxleM=bFuelStintActive ? (WheelbaseM-StepFrontAxleM) : Prof.RearAxleM;
        const double StepFrontShare=bFuelStintActive
            ? (StepRearAxleM/FMath::Max(MinGeometrySpanM,WheelbaseM))
            : Prof.StaticFrontShare;
        const double StepCgHeightM=bFuelStintActive ? Vehicle->FuelStint.EffectiveCgHeightM : SuspSpec.CgHeightM;
        if (bFuelStintActive)
        {
            State.MassKg=StepMassKg;
            State.Moment=BaseMoment*Vehicle->FuelStint.InertiaScaleRatio;
        }
        const FVector Forward=State.R.GetForwardVector();
        const FVector Back=Forward.GetSafeNormal2D();
        const FVector Front(Back.X*Cos-Back.Y*Sin,Back.X*Sin+Back.Y*Cos,0.);
        FVector FrontL=Front,FrontR=Front;
        if (bSteerActive && FMath::Abs(EffectiveSteerDeg)>Constants::SteerActiveEpsDeg)
        {
            FrontL=FVector(Back.X*CL-Back.Y*SL,Back.X*SL+Back.Y*CL,0.);
            FrontR=FVector(Back.X*CR-Back.Y*SR,Back.X*SR+Back.Y*CR,0.);
        }
        const FVector LongWheel[4]={FrontL,FrontR,Back,Back};
        FPoint Samples[4]{};
        int32 SurfaceKind[4]={-1,-1,-1,-1};
        FVector Arm[4],ContactArm[4];
        FPatchForce PatchForce[4];
        FContactPatchInfo PatchInfo[4];
        double TravelAll[4]={}, VcompAll[4]={}, SpringAll[4]={}, DamperAll[4]={},
            BumpAll[4]={}, LoadAll[4]={}, ArbAll[4]={};
        double BodyZAll[4]={}, BodyVzAll[4]={}, RoadZAll[4]={}, RoadVzAll[4]={},
            MeshRoadZAll[4]={}, MeshRoadVzAll[4]={}, StaticAll[4]={};
        const double GravityAccel=State.Gravity!=0. ? -State.Gravity : DefaultGravityAccelMps2;
        for (int32 I=0; I<4; ++I)
        {
            auto& P=Samples[I];
            const double AxleXI=bFuelStintActive ? (I<2 ? StepFrontAxleM : -StepRearAxleM) : Prof.AxleX(I);
            Arm[I]=State.R.RotateVector(bGT3Profile ? FVector(AxleXI,Prof.AxleY(I),0.) : Constants::CmToM*SU7Layout.Axle(I));
            const FVector Mount=State.X+Arm[I];
            const FVector Speed=State.V+(State.W^Arm[I]);
            const FVector Center=Mount+Speed*(.5*H);
            const double Static=bGT3Profile ?
                StepMassKg*GravityAccel*(I<2?StepRearAxleM:StepFrontAxleM)/(2.*WheelbaseM) :
                Mass*GravityAccel*(I<2?SU7Layout.Rear:SU7Layout.Front)/(2.*SU7Layout.Base());
            const double Vcomp=-Speed.Z;
            BodyZAll[I]=Mount.Z-NominalChassisOriginHeightM;
            BodyVzAll[I]=Speed.Z;
            StaticAll[I]=Static;
            RoadZAll[I]=BodyZAll[I]-TourVehicle::TravelLimit-1.;
            RoadVzAll[I]=0.;
            const bool bFootprint=Vehicle && Vehicle->bContactFootprint;
            bool bPatchHandled=false;
            if (bFootprint)
            {
                TourContactGeometry::FFootprint Patch;
                Patch.Center=Center;
                Patch.LongAxis=LongWheel[I];
                Patch.LatAxis=(FVector::UpVector^LongWheel[I]).GetSafeNormal();
                if (Patch.LatAxis.IsNearlyZero()) Patch.LatAxis=FVector::RightVector;
                const double CornerPatchHW=ComputeContactPatchHalfWidthM(bGT3Profile, Prof, I);
                Patch.HalfLengthM=PatchHL;
                Patch.HalfWidthM=CornerPatchHW;
                QueryFootprint(Center,Patch.LongAxis,Patch.LatAxis,PatchHL,CornerPatchHW,Patch);
                bPatchHandled=true;
                if (Patch.Count<=0)
                {
                    P.Ground=Center; P.Ground.Z=Constants::NoGroundSentinelHeightM;
                    P.Supported=false; P.Travel=-TourVehicle::TravelLimit; P.Beyond=0.;
                    P.SurfaceKind=-1; P.Normal=FVector::UpVector;
                    P.Samples=0; P.SamplesSupported=0; P.Coverage=0.; P.HeightRangeM=0.; P.bFootprint=true;
                    SurfaceKind[I]=-1;
                    TravelAll[I]=P.Travel; VcompAll[I]=Vcomp;
                    SpringAll[I]=DamperAll[I]=BumpAll[I]=LoadAll[I]=0.;
                            PatchInfo[I].Samples=0; PatchInfo[I].Coverage=0.; PatchInfo[I].SurfaceKind=-1;
                            PatchInfo[I].NormalZ=1.;
                            PatchInfo[I].HeightMinM=PatchInfo[I].HeightMaxM=Patch.CenterHeightM;
                }
                else
                {
                    // Uniform patch (flat road/kerb plateau): exact legacy
                    // single-point result so calibrated flat-road behavior is
                    // bit-identical to the pre-Step-2 solver.
                    bool bUniform=true;
                    for (int32 K=0; K<Patch.Count; ++K)
                    {
                        const auto& S=Patch.Samples[K];
                        if (!FMath::IsFinite(S.HeightM)||FMath::Abs(S.HeightM-Patch.CenterHeightM)>Constants::UniformHeightTolM||
                            S.SurfaceKind!=Patch.CenterSurfaceKind||(S.Normal-FVector::UpVector).Size()>Constants::UniformNormalTol)
                        {
                            bUniform=false;
                            break;
                        }
                    }
                    if (bUniform)
                    {
                        P.Ground=Center; P.Ground.Z=Patch.CenterHeightM;
                        P.Beyond=Patch.CenterBeyond;
                        P.SurfaceKind=Patch.CenterSurfaceKind;
                        P.Normal=FVector::UpVector;
                        RoadZAll[I]=P.Ground.Z;
                        const double Raw=NominalChassisOriginHeightM+P.Ground.Z-Mount.Z-Speed.Z*(.5*H);
                        P.Supported=Raw>=-TourVehicle::TravelLimit && Raw<NominalChassisOriginHeightM;
                        P.Travel=FMath::Clamp(Raw,-TourVehicle::TravelLimit,TourVehicle::TravelLimit);
                        SurfaceKind[I]=P.Supported ? Patch.CenterSurfaceKind : -1;
                        auto Corner=bUseGt3Susp
                            ? TourVehicle::CornerLoadSpec(SuspSpec,Static,P.Travel,Vcomp,I<2)
                            : TourVehicle::CornerLoad(Static,P.Travel,Vcomp,MassRatio);
                        ApplyCornerDamperDamage(I,Corner);
                        TravelAll[I]=P.Travel; VcompAll[I]=Vcomp;
                        SpringAll[I]=P.Supported ? Corner.Spring : 0.;
                        DamperAll[I]=P.Supported ? Corner.Damper : 0.;
                        BumpAll[I]=P.Supported ? Corner.BumpStop : 0.;
                        LoadAll[I]=P.Supported ? Corner.Load : 0.;
                        P.Samples=Patch.Count;
                        P.SamplesSupported=P.Supported ? Patch.Count : 0;
                        P.HeightRangeM=0.; P.Coverage=P.Supported ? 1. : 0.; P.bFootprint=true;
                        PatchInfo[I].Samples=Patch.Count;
                        PatchInfo[I].SamplesSupported=P.SamplesSupported;
                        PatchInfo[I].HeightRangeM=0.;
                        PatchInfo[I].HeightMinM=PatchInfo[I].HeightMaxM=Patch.CenterHeightM;
                        PatchInfo[I].Coverage=P.Coverage;
                        PatchInfo[I].NormalX=0.; PatchInfo[I].NormalY=0.; PatchInfo[I].NormalZ=1.;
                        PatchInfo[I].KerbFraction=(P.Supported&&P.SurfaceKind==2) ? 1. : 0.;
                        PatchInfo[I].GrassFraction=(P.Supported&&P.SurfaceKind==3) ? 1. : 0.;
                        PatchInfo[I].GravelFraction=(P.Supported&&P.SurfaceKind==4) ? 1. : 0.;
                        PatchInfo[I].OffTrackFraction=(P.Supported&&P.Beyond>0.) ? 1. : 0.;
                        PatchInfo[I].SurfaceKind=SurfaceKind[I];
                        PatchInfo[I].SweptHit=Patch.bOverlapHit ? 1. : 0.;
                    }
                    else
                    {
                        struct FActiveSample
                        {
                            FVector Ground,Normal;
                            double Weight=0.,Raw=0.,Height=0.,Beyond=0.;
                            int32 Kind=-1;
                        };
                        FActiveSample Active[TourContactGeometry::MaxFootprintSamples];
                        int32 ActiveN=0;
                        double SumW=0.,RawSum=0.,HeightSum=0.,AlongSum=0.,LateralSum=0.;
                        double TotalW=0.,KerbW=0.,GrassW=0.,GravelW=0.,OffW=0.;
                        double MinHS=Constants::HeightBoundsInitM,MaxHS=-Constants::HeightBoundsInitM;
                        FVector NormalSum=FVector::ZeroVector;
                        double ValidMinH=Constants::HeightBoundsInitM,ValidMaxH=-Constants::HeightBoundsInitM;
                        for (int32 K=0; K<Patch.Count; ++K)
                        {
                            const auto& S=Patch.Samples[K];
                            if (FMath::IsFinite(S.HeightM)&&S.HeightM>Constants::InvalidPatchHeightM)
                            {
                                ValidMinH=FMath::Min(ValidMinH,S.HeightM);
                                ValidMaxH=FMath::Max(ValidMaxH,S.HeightM);
                            }
                        }
                        const bool bStepBarrier=(ValidMaxH-ValidMinH)>TourVehicle::TravelLimit;
                        for (int32 K=0; K<Patch.Count; ++K)
                        {
                            const auto& S=Patch.Samples[K];
                            if (!FMath::IsFinite(S.HeightM)||S.HeightM<Constants::InvalidPatchHeightM) continue;
                            const double W=FMath::Max(0.,S.Weight);
                            if (W<=0.) continue;
                            TotalW+=W;
                            const double Raw=NominalChassisOriginHeightM+S.HeightM-Mount.Z-Speed.Z*(.5*H);
                            if (Raw<-TourVehicle::TravelLimit || Raw>=NominalChassisOriginHeightM) continue; // outside travel / wall step
                            if (bStepBarrier && S.HeightM>ValidMinH+TourVehicle::TravelLimit) continue; // barrier/step top, not drivable
                            if (ActiveN>=TourContactGeometry::MaxFootprintSamples) break;
                            FActiveSample& A=Active[ActiveN++];
                            A.Ground=S.Ground; A.Normal=S.Normal; A.Weight=W; A.Raw=Raw;
                            A.Height=S.HeightM; A.Beyond=S.Beyond; A.Kind=S.SurfaceKind;
                            SumW+=W; RawSum+=W*Raw; HeightSum+=W*A.Height;
                            AlongSum+=W*S.AlongM; LateralSum+=W*S.LateralM;
                            NormalSum+=S.Normal*W;
                            if (A.Kind==2) KerbW+=W; else if (A.Kind==3) GrassW+=W; else if (A.Kind==4) GravelW+=W;
                            if (A.Beyond>0.) OffW+=W;
                            MinHS=FMath::Min(MinHS,A.Height); MaxHS=FMath::Max(MaxHS,A.Height);
                        }
                        if (ActiveN<=0||SumW<=Constants::ActiveWeightMinEps)
                        {
                            P.Ground=Center; P.Ground.Z=Patch.CenterHeightM;
                            P.Supported=false; P.Travel=-TourVehicle::TravelLimit; P.Beyond=Patch.CenterBeyond;
                            P.SurfaceKind=-1; P.Normal=FVector::UpVector;
                            P.Samples=Patch.Count; P.SamplesSupported=0;
                            P.HeightRangeM=FMath::Max(0.,Patch.MaxHeightM-Patch.MinHeightM);
                            P.Coverage=0.; P.bFootprint=true;
                            SurfaceKind[I]=-1;
                            TravelAll[I]=P.Travel; VcompAll[I]=Vcomp;
                            SpringAll[I]=DamperAll[I]=BumpAll[I]=LoadAll[I]=0.;
                            PatchInfo[I].Samples=Patch.Count; PatchInfo[I].SamplesSupported=0;
                            PatchInfo[I].HeightRangeM=P.HeightRangeM; PatchInfo[I].Coverage=0.;
                            PatchInfo[I].HeightMinM=PatchInfo[I].HeightMaxM=Patch.CenterHeightM;
                            PatchInfo[I].NormalX=0.; PatchInfo[I].NormalY=0.; PatchInfo[I].NormalZ=1.;
                            PatchInfo[I].SurfaceKind=-1;
                            PatchInfo[I].SweptHit=Patch.bOverlapHit ? 1. : 0.;
                        }
                        else
                        {
                            const double RawEff=RawSum/SumW;
                            const double Travel=FMath::Clamp(RawEff,-TourVehicle::TravelLimit,TourVehicle::TravelLimit);
                            const double GroundZ=HeightSum/SumW;
                            const double OffL=AlongSum/SumW,OffWt=LateralSum/SumW;
                            FVector Navg=NormalSum.GetSafeNormal();
                            if (Navg.IsNearlyZero()||Navg.Z<Constants::MinPatchNormalZ) Navg=FVector::UpVector;
                            // Dominant surface by contact weight, center-kind tie break.
                            double KindW[8]={0.,0.,0.,0.,0.,0.,0.,0.};
                            for (int32 K=0; K<ActiveN; ++K)
                            {
                                const int32 Kind=FMath::Clamp(Active[K].Kind,0,7);
                                KindW[Kind]+=Active[K].Weight;
                            }
                            int32 BestKind=Patch.CenterSurfaceKind>=0 ? Patch.CenterSurfaceKind : Active[0].Kind;
                            double BestW=BestKind>=0 ? KindW[FMath::Clamp(BestKind,0,7)] : -1.;
                            for (int32 Kind=0; Kind<8; ++Kind)
                                if (KindW[Kind]>BestW+Constants::ActiveWeightMinEps) { BestW=KindW[Kind]; BestKind=Kind; }
                            const FVector LatWheel=(FVector::UpVector^LongWheel[I]).GetSafeNormal();
                            // Telemetry/GroundCheck representative point must be
                            // an actual mesh ground point, not a mean between
                            // different surface heights. Force lever arms use
                            // the weighted contact centroid below.
                            int32 Rep=0;
                            for (int32 K=1; K<ActiveN; ++K)
                            {
                                if (Active[K].Height>Active[Rep].Height+Constants::ActiveHeightTieEpsM||
                                    (FMath::Abs(Active[K].Height-Active[Rep].Height)<=Constants::ActiveHeightTieEpsM&&
                                     Active[K].Weight>Active[Rep].Weight+Constants::ActiveWeightMinEps))
                                    Rep=K;
                            }
                            const FVector MidShift = Speed * (.5 * H);
                            const FVector Centroid(Mount.X+LongWheel[I].X*OffL+LatWheel.X*OffWt,
                                Mount.Y+LongWheel[I].Y*OffL+LatWheel.Y*OffWt,GroundZ);
                            P.Ground=Active[Rep].Ground;
                            P.Beyond=Active[Rep].Beyond;
                            P.Travel=Travel;
                            P.Supported=true;
                            P.Normal=Navg;
                            RoadZAll[I]=GroundZ;
                            RoadVzAll[I]=-(Navg.X*Speed.X+Navg.Y*Speed.Y)
                                /FMath::Max(TourVehicle::Unsprung::MinSlopeNormalZ,Navg.Z);
                            P.SurfaceKind=BestKind;
                            P.Samples=Patch.Count;
                            P.SamplesSupported=ActiveN;
                            P.HeightRangeM=MaxHS-MinHS;
                            P.Coverage=FMath::Clamp(TotalW>0. ? SumW/TotalW : 0.,0.,1.);
                            P.bFootprint=true;
                            SurfaceKind[I]=BestKind;
                            // Project strut compression velocity onto the road surface normal so
                            // steady uphill/downhill motion on 3D slopes produces zero spurious
                            // damper force (exact match to -Speed.Z on flat ground where Navg=(0,0,1)).
                            const double VcompPatch = -(Speed | Navg) / FMath::Max(.5, Navg.Z);
                            auto Corner=bUseGt3Susp
                                ? TourVehicle::CornerLoadSpec(SuspSpec,Static,P.Travel,VcompPatch,I<2)
                                : TourVehicle::CornerLoad(Static,P.Travel,VcompPatch,MassRatio);
                            ApplyCornerDamperDamage(I,Corner);
                            TravelAll[I]=P.Travel; VcompAll[I]=VcompPatch;
                            SpringAll[I]=Corner.Spring; DamperAll[I]=Corner.Damper;
                            BumpAll[I]=Corner.BumpStop; LoadAll[I]=Corner.Load;
                            PatchForce[I].bDistributed=true;
                            PatchForce[I].Count=ActiveN;
                            PatchForce[I].SumWeight=SumW;
                            PatchForce[I].ContactNormal=Navg;
                            PatchForce[I].ContactCentroid=Centroid;
                            for (int32 K=0; K<ActiveN; ++K)
                            {
                                PatchForce[I].Points[K]=Active[K].Ground-FVector(MidShift.X,MidShift.Y,0.);
                                PatchForce[I].Normals[K]=Active[K].Normal;
                                PatchForce[I].Weights[K]=Active[K].Weight;
                            }
                            PatchInfo[I].Samples=Patch.Count;
                            PatchInfo[I].SamplesSupported=ActiveN;
                            PatchInfo[I].HeightRangeM=P.HeightRangeM;
                            PatchInfo[I].HeightMinM=MinHS; PatchInfo[I].HeightMaxM=MaxHS;
                            PatchInfo[I].Coverage=P.Coverage;
                            PatchInfo[I].NormalX=Navg.X; PatchInfo[I].NormalY=Navg.Y; PatchInfo[I].NormalZ=Navg.Z;
                            PatchInfo[I].KerbFraction=KerbW/SumW;
                            PatchInfo[I].GrassFraction=GrassW/SumW;
                            PatchInfo[I].GravelFraction=GravelW/SumW;
                            PatchInfo[I].OffTrackFraction=OffW/SumW;
                            PatchInfo[I].SurfaceKind=BestKind;
                            PatchInfo[I].SweptHit=Patch.bOverlapHit ? 1. : 0.;
                        }
                    }
                }
            }
            if (!bPatchHandled)
            {
                // Legacy single midpoint probe (compat rollback / stateless path).
                P.Ground=Center;
                P.Ground.Z=Height(P.Ground,P.Beyond);
                RoadZAll[I]=P.Ground.Z;
                const double Raw=NominalChassisOriginHeightM+P.Ground.Z-Mount.Z-Speed.Z*(.5*H);
                P.Supported=Raw>=-TourVehicle::TravelLimit && Raw<NominalChassisOriginHeightM;
                P.Travel=FMath::Clamp(Raw,-TourVehicle::TravelLimit,TourVehicle::TravelLimit);
                SurfaceKind[I]=P.Supported ? ClassifySurface(P) : -1;
                auto Corner=bUseGt3Susp
                    ? TourVehicle::CornerLoadSpec(SuspSpec,Static,P.Travel,Vcomp,I<2)
                    : TourVehicle::CornerLoad(Static,P.Travel,Vcomp,MassRatio);
                ApplyCornerDamperDamage(I,Corner);
                TravelAll[I]=P.Travel; VcompAll[I]=Vcomp;
                SpringAll[I]=P.Supported ? Corner.Spring : 0.;
                DamperAll[I]=P.Supported ? Corner.Damper : 0.;
                BumpAll[I]=P.Supported ? Corner.BumpStop : 0.;
                LoadAll[I]=P.Supported ? Corner.Load : 0.;
                P.Normal=FVector::UpVector;
                P.SurfaceKind=SurfaceKind[I];
                P.Samples=1; P.SamplesSupported=P.Supported ? 1 : 0;
                P.Coverage=P.Supported ? 1. : 0.; P.HeightRangeM=0.; P.bFootprint=false;
                PatchInfo[I].Samples=1;
                PatchInfo[I].SamplesSupported=P.SamplesSupported;
                PatchInfo[I].Coverage=P.Coverage;
                PatchInfo[I].HeightMinM=PatchInfo[I].HeightMaxM=P.Ground.Z;
                PatchInfo[I].NormalX=0.; PatchInfo[I].NormalY=0.; PatchInfo[I].NormalZ=1.;
                PatchInfo[I].KerbFraction=(P.Supported&&SurfaceKind[I]==2) ? 1. : 0.;
                PatchInfo[I].GrassFraction=(P.Supported&&SurfaceKind[I]==3) ? 1. : 0.;
                PatchInfo[I].GravelFraction=(P.Supported&&SurfaceKind[I]==4) ? 1. : 0.;
                PatchInfo[I].OffTrackFraction=(P.Supported&&P.Beyond>0.) ? 1. : 0.;
                PatchInfo[I].SurfaceKind=SurfaceKind[I];
                PatchInfo[I].SweptHit=0.;
            }
            // Option B: FIA gravel trap soft-bed vertical wheel sinkage (15-45 mm).
            // Smooth first-order transition eliminates vertical step spikes on gravel
            // entry/exit while keeping dry asphalt & kerbs strictly 0.0 (zero ops).
            if (Vehicle && !Vehicle->bPhysicsCompat && Vehicle->bSurfaceActive &&
                (PatchInfo[I].GravelFraction>Constants::GravelSinkageActiveEps || Vehicle->GravelSinkageM[I]>Constants::GravelSinkageClearEpsM))
            {
                const double TargetSinkM = P.Supported
                    ? ComputeGravelTargetSinkageM(PatchInfo[I].GravelFraction, StaticAll[I], State.V.Size2D())
                    : 0.0;
                const double SinkAlpha = 1.0 - FMath::Exp(-H / GravelSinkageTauS);
                Vehicle->GravelSinkageM[I] += (TargetSinkM - Vehicle->GravelSinkageM[I]) * SinkAlpha;
                if (Vehicle->GravelSinkageM[I] < Constants::GravelSinkageClearEpsM && TargetSinkM <= 0.0)
                {
                    Vehicle->GravelSinkageM[I] = 0.0;
                }
                const double SinkM = Vehicle->GravelSinkageM[I];
                PatchInfo[I].SinkageM = SinkM;
                if (P.Supported && SinkM > 0.0)
                {
                    RoadZAll[I] -= SinkM;
                    if (!Vehicle->bUnsprungDynamics)
                    {
                        const double SinkTravel = FMath::Clamp(TravelAll[I] - SinkM,
                            -TourVehicle::TravelLimit, TourVehicle::TravelLimit);
                        P.Travel = SinkTravel;
                        TravelAll[I] = SinkTravel;
                        auto Corner = bUseGt3Susp
                            ? TourVehicle::CornerLoadSpec(SuspSpec, StaticAll[I], SinkTravel, VcompAll[I], I < 2)
                            : TourVehicle::CornerLoad(StaticAll[I], SinkTravel, VcompAll[I], MassRatio);
                        ApplyCornerDamperDamage(I, Corner);
                        SpringAll[I] = Corner.Spring;
                        DamperAll[I] = Corner.Damper;
                        BumpAll[I] = Corner.BumpStop;
                        LoadAll[I] = Corner.Load;
                    }
                }
            }
            // Preserve macro track-mesh elevation/slope velocity separately from
            // millimeter ISO-8608 micro-roughness so the Ohlins/SU7 hub damper
            // references the macro road plane while the tire spring/sidewall
            // (220 kN/m, 650 N*s/m) receives full micro-roughness excitation.
            MeshRoadZAll[I]=RoadZAll[I];
            MeshRoadVzAll[I]=RoadVzAll[I];
            // Step 12: Deterministic ISO-8608 road micro-roughness vertical displacement
            // & analytical velocity dh/dt fed cleanly into StepUnsprung / road profile.
            // Exact zero under -TourStraight (bRoadRoughnessActive==false), compat,
            // physical 3D kerbs (SurfaceKind==2 -> Flat), and unsupported wheels.
            if (Vehicle && Vehicle->bRoadRoughnessActive && !Vehicle->bPhysicsCompat && P.Supported)
            {
                const TourRoadRoughness::ESurfaceClass RoughClass=
                    TourRoadRoughness::SurfaceClassFromTrackKind(SurfaceKind[I],P.Beyond>0.);
                if (RoughClass!=TourRoadRoughness::ESurfaceClass::Flat)
                {
                    const FVector2D Long2D(LongWheel[I].X,LongWheel[I].Y);
                    const TourRoadRoughness::FRoughnessSample Rough=
                        TourRoadRoughness::EvaluateWorld(Center.X,Center.Y,Long2D,RoughClass);
                    const double RoughVz=Rough.dHdX*Speed.X+Rough.dHdY*Speed.Y;
                    RoadZAll[I]+=Rough.HeightM;
                    RoadVzAll[I]+=RoughVz;
                    if (!Vehicle->bUnsprungDynamics)
                    {
                        const double RoughTravel=FMath::Clamp(TravelAll[I]+Rough.HeightM,
                            -TourVehicle::TravelLimit,TourVehicle::TravelLimit);
                        const double RoughVcomp=VcompAll[I]+RoughVz;
                        P.Travel=RoughTravel;
                        TravelAll[I]=RoughTravel;
                        VcompAll[I]=RoughVcomp;
                        auto Corner=bUseGt3Susp
                            ? TourVehicle::CornerLoadSpec(SuspSpec,Static,RoughTravel,RoughVcomp,I<2)
                            : TourVehicle::CornerLoad(Static,RoughTravel,RoughVcomp,MassRatio);
                        ApplyCornerDamperDamage(I,Corner);
                        SpringAll[I]=Corner.Spring;
                        DamperAll[I]=Corner.Damper;
                        BumpAll[I]=Corner.BumpStop;
                        LoadAll[I]=Corner.Load;
                    }
                }
            }
            PatchInfo[I].LenM=P.bFootprint ? 2.*PatchHL : 0.;
            PatchInfo[I].SweepM=P.bFootprint ? PatchInfo[I].LenM+
                FVector(Speed.X,Speed.Y,0.).Size()*H : 0.;
        }
        // Step 12 Part 2 + Physics 2.0 Wave 2 (Seam #1): 4-wheel unsprung corner mass +
        // vertical tire carcass spring + sidewall damping at 960 Hz.
        // For FIA GT3 (bTrue2DofGt3), the wheel hub is genuinely coupled to the sprung
        // chassis body (BodyZAll / BodyVzAll) through the series-converted coilover,
        // ARB, packer, and Ohlins damper (SeriesSuspSpec), and true unilateral tire
        // contact load UnsprungTireLoadN[I] drives MF6.2 & WheelModalNm FFB.
        // SU7 Ultra EV (!bTrue2DofGt3) preserves the exact legacy path (0 ULP).
        double UnsprungContactGate[4]={1.,1.,1.,1.};
        if (Vehicle && Vehicle->bUnsprungDynamics && !Vehicle->bPhysicsCompat)
        {
            using namespace TourVehicle::Unsprung;
            if (bTrue2DofGt3)
            {
                double PreTravel[4]={};
                double PreVcomp[4]={};
                TourVehicle::FCornerLoad PreCorner[4];
                double PreLoad[4]={};
                double PreArb[4]={};
                double PrePacker[4]={};
                for (int32 I=0; I<4; ++I)
                {
                    // RoadZAll[I] was sampled at Center = Mount + Speed*(0.5*H) (time t + 0.5*H).
                    // Shift back by 0.5*H*RoadVzAll[I] to align with UnsprungZ[I] & BodyZAll[I] at
                    // substep start t so steady 3D slopes (e.g. Spa Raidillon +16.8% @ 240 km/h)
                    // produce exact 0.000 m spurious tire/spring compression.
                    const double RoadZStart=RoadZAll[I]-RoadVzAll[I]*(.5*H);
                    const double InitZ=Samples[I].Supported ? RoadZStart : BodyZAll[I];
                    const double InitVz=Samples[I].Supported ? RoadVzAll[I] : BodyVzAll[I];
                    if (!Vehicle->UnsprungInitialized[I] ||
                        !FMath::IsFinite(Vehicle->UnsprungZ[I]) ||
                        !FMath::IsFinite(Vehicle->UnsprungVz[I]) ||
                        FMath::Abs(Vehicle->UnsprungZ[I]-InitZ)>TeleportResetThresholdM)
                    {
                        Vehicle->UnsprungZ[I]=InitZ;
                        Vehicle->UnsprungVz[I]=InitVz;
                        Vehicle->UnsprungInitialized[I]=true;
                    }
                    PreTravel[I]=FMath::Clamp(Vehicle->UnsprungZ[I]-BodyZAll[I],
                        -TourVehicle::TravelLimit,TourVehicle::TravelLimit);
                    PreVcomp[I]=Vehicle->UnsprungVz[I]-BodyVzAll[I];
                    PreCorner[I]=TourVehicle::CornerLoadSpec(SeriesSuspSpec,StaticAll[I],PreTravel[I],PreVcomp[I],I<2);
                    ApplyCornerDamperDamage(I,PreCorner[I]);
                    PreLoad[I]=FMath::Max(0.,PreCorner[I].Spring);
                }
                // Compute pre-step heave packers & blade ARB forces coupling left/right hubs.
                const double PreFrontHeave=0.5*(PreTravel[0]+PreTravel[1]);
                const double PreFrontHeaveOver=PreFrontHeave-SeriesSuspSpec.FrontHeavePackerStartM;
                if (PreFrontHeaveOver>0.)
                {
                    const double FrontHeaveV=0.5*(PreVcomp[0]+PreVcomp[1]);
                    const double FrontHyst=SeriesSuspSpec.bCellastoHysteresis
                        ? TourVehicle::CellastoHysteresisScale(FrontHeaveV,SeriesSuspSpec.CellastoHysteresisEta,SeriesSuspSpec.CellastoRefSpeedMps)
                        : 1.;
                    const double PackerN=SeriesSuspSpec.FrontHeavePackerRateNPerM2*PreFrontHeaveOver*PreFrontHeaveOver*FrontHyst;
                    if (PreLoad[0]>0.) PrePacker[0]=PackerN;
                    if (PreLoad[1]>0.) PrePacker[1]=PackerN;
                }
                const double PreRearHeave=0.5*(PreTravel[2]+PreTravel[3]);
                const double PreRearHeaveOver=PreRearHeave-SeriesSuspSpec.RearHeavePackerStartM;
                if (PreRearHeaveOver>0.)
                {
                    const double RearHeaveV=0.5*(PreVcomp[2]+PreVcomp[3]);
                    const double RearHyst=SeriesSuspSpec.bCellastoHysteresis
                        ? TourVehicle::CellastoHysteresisScale(RearHeaveV,SeriesSuspSpec.CellastoHysteresisEta,SeriesSuspSpec.CellastoRefSpeedMps)
                        : 1.;
                    const double PackerN=SeriesSuspSpec.RearHeavePackerRateNPerM2*PreRearHeaveOver*PreRearHeaveOver*RearHyst;
                    if (PreLoad[2]>0.) PrePacker[2]=PackerN;
                    if (PreLoad[3]>0.) PrePacker[3]=PackerN;
                }
                double PreWarp[2]={0.,0.};
                TourVehicle::ComputeChassisWarpRelief(SeriesSuspSpec,PreTravel,PreWarp[0],PreWarp[1]);
                for (int32 Axle=0; Axle<2; ++Axle)
                {
                    const int32 L=Axle*2, R=L+1;
                    const double KArb=(Axle==0) ? SeriesSuspSpec.AntiRollFrontNPerM : SeriesSuspSpec.AntiRollRearNPerM;
                    const double RawTr=KArb*(PreTravel[L]-PreTravel[R])+PreWarp[Axle];
                    const double Tr=FMath::Clamp(RawTr,-PreLoad[L],PreLoad[R]);
                    PreArb[L]=Tr;
                    PreArb[R]=-Tr;
                }
                for (int32 I=0; I<4; ++I)
                {
                    const double GravelBedBlend=FMath::Clamp(PatchInfo[I].GravelFraction,0.,1.);
                    const bool bUseGt3Press=Vehicle->Profile.bGT3() && Vehicle->bUseTireMF62;
                    const double LivePressureKPa=bUseGt3Press
                        ? Vehicle->Thermal3Zone[I].PressureKPa
                        : Vehicle->Tire[I].PressureKPa;
                    const double NomPressureKPa=bUseGt3Press
                        ? ((I<2) ? Vehicle->TireMF62Front.NominalPressureKPa : Vehicle->TireMF62Rear.NominalPressureKPa)
                        : Vehicle->Params.PressureOptimalKPa;
                    const FAxleUnsprungParams AxleUnsprung=ResolveAxleUnsprungParams(
                        Prof.VehicleId,I<2,Vehicle->Compound.bFullWetCompound);
                    const double BaseTireK=Vehicle->bThermal
                        ? PressureScaledTireRateNPerM(AxleUnsprung.TireRateNPerM,LivePressureKPa,NomPressureKPa)
                        : AxleUnsprung.TireRateNPerM;
                    const double EffTireK=GravelBedBlend>Constants::GravelSinkageActiveEps
                        ? FMath::Lerp(BaseTireK,BaseTireK*GravelBedStiffnessScale,GravelBedBlend)
                        : BaseTireK;
                    const double EffTireC=GravelBedBlend>Constants::GravelSinkageActiveEps
                        ? FMath::Lerp(AxleUnsprung.TireDampNsPerM,AxleUnsprung.TireDampNsPerM*GravelBedDampingScale,GravelBedBlend)
                        : AxleUnsprung.TireDampNsPerM;

                    double HubTanC=TourVehicle::DamperTangentSpec(SeriesSuspSpec,PreVcomp[I],I<2);
                    if (bDamageActive)
                    {
                        const double DampScale=Vehicle->DamageState.CornerDamperScale(I);
                        if (DampScale!=1.) HubTanC*=DampScale;
                    }
                    const double WheelK=(I<2) ? SeriesSuspSpec.FrontWheelRateNPerM : SeriesSuspSpec.RearWheelRateNPerM;
                    const double ArbTanK=(I<2) ? SeriesSuspSpec.AntiRollFrontNPerM : SeriesSuspSpec.AntiRollRearNPerM;
                    const double BumpOver=FMath::Max(0.,PreTravel[I]-SeriesSuspSpec.BumpStopStartM);
                    const double BumpTanK=(BumpOver>0.) ? (2.*SeriesSuspSpec.BumpStopRateNPerM2*BumpOver) : 0.;
                    const double HeaveOver=(I<2) ? FMath::Max(0.,PreFrontHeaveOver) : FMath::Max(0.,PreRearHeaveOver);
                    const double HeaveRate=(I<2) ? SeriesSuspSpec.FrontHeavePackerRateNPerM2 : SeriesSuspSpec.RearHeavePackerRateNPerM2;
                    const double PackerTanK=(HeaveOver>0.) ? (HeaveRate*HeaveOver) : 0.;
                    const double SuspTanK=WheelK+ArbTanK+BumpTanK+PackerTanK;
                    // High-dive symmetric axle heave-bump Maxwell damping compensation (3rd-element
                    // heave compression above MaxwellHeaveOnsetMps: exact 0.0 on roll unwind, rebound,
                    // kerbs, and roughness; applied equal-and-opposite to hub PreSuspForce and sprung
                    // ChassisLoadAll for exact Newton's 3rd law & FForceLedger closure).
                    const double EffWheelK=(I<2) ? SuspSpec.FrontWheelRateNPerM : SuspSpec.RearWheelRateNPerM;
                    const double SeriesScale=FMath::Clamp((AxleUnsprung.TireRateNPerM-EffWheelK)/FMath::Max(1.,AxleUnsprung.TireRateNPerM),SeriesMinMarginRatio,1.);
                    const int32 AxleBase=(I<2) ? 0 : 2;
                    const double AxleHeaveBumpV=0.5*((MeshRoadVzAll[AxleBase]-BodyVzAll[AxleBase])
                        +(MeshRoadVzAll[AxleBase+1]-BodyVzAll[AxleBase+1]));
                    const double HeaveExcessV=AxleHeaveBumpV-MaxwellHeaveOnsetMps;
                    double MaxwellDampN=(Samples[I].Supported && HeaveExcessV>0.)
                        ? (MaxwellBodyDampCompGain*(1.-SeriesScale)*TourVehicle::DamperForceSpec(SuspSpec,HeaveExcessV,I<2))
                        : 0.;
                    if (bDamageActive && MaxwellDampN!=0.)
                    {
                        MaxwellDampN*=Vehicle->DamageState.CornerDamperScale(I);
                    }
                    const double PreSuspForce=FMath::Max(0.,PreCorner[I].Spring+PreArb[I])
                        +PreCorner[I].Damper+MaxwellDampN+PreCorner[I].BumpStop+PrePacker[I];

                    // True 2-DOF hub integration referenced to sprung chassis BodyZAll/BodyVzAll,
                    // with exact linearized progressive sidewall stiffening above 9 mm carcass deflection
                    // and exact time-aligned road elevation at substep start (t) and end (t + H) for 3D slopes.
                    const double RoadZAtStepStart=RoadZAll[I]-RoadVzAll[I]*(.5*H);
                    const double RoadZAtStepEnd=RoadZAll[I]+RoadVzAll[I]*(.5*H);
                    const double PreTireDefM=Samples[I].Supported ? (RoadZAtStepStart-Vehicle->UnsprungZ[I]) : 0.;
                    double PreProgForceN=0., PreProgTanK=0.;
                    EvaluateProgressiveCarcass(PreTireDefM,PreProgForceN,PreProgTanK);
                    const double StepStaticLoadN=StaticAll[I]+PreProgForceN-PreProgTanK*PreTireDefM;
                    const double StepTireK=EffTireK+PreProgTanK;
                    const double PreContactLoadN=TourSuspension::StepUnsprungCoupled(
                        Vehicle->UnsprungZ[I],Vehicle->UnsprungVz[I],
                        Samples[I].Supported,RoadZAtStepStart,RoadVzAll[I],BodyZAll[I],BodyVzAll[I],
                        StepStaticLoadN,PreSuspForce,SuspTanK,HubTanC,
                        AxleUnsprung.MassKg,StepTireK,EffTireC,
                        TourVehicle::TravelLimit,StopRateMultiplier,HubOverTravelMarginM,H);
                    // Trapezoidal midpoint unilateral tire contact load over substep H
                    // removes 1-substep explicit velocity overshoot while keeping exact 0.0 N air-gap unloading.
                    const double PostTireDefM=Samples[I].Supported ? (RoadZAtStepEnd-Vehicle->UnsprungZ[I]) : 0.;
                    double PostProgForceN=0., PostProgTanK=0.;
                    EvaluateProgressiveCarcass(PostTireDefM,PostProgForceN,PostProgTanK);
                    const double PostTireForceRaw=Samples[I].Supported
                        ? (StaticAll[I]+EffTireK*PostTireDefM+PostProgForceN
                            +EffTireC*(RoadVzAll[I]-Vehicle->UnsprungVz[I]))
                        : 0.;
                    const double PostContactLoadN=(Samples[I].Supported && PostTireForceRaw>0.) ? PostTireForceRaw : 0.;
                    Vehicle->UnsprungTireLoadN[I]=(PreContactLoadN>0. || PostContactLoadN>0.)
                        ? (0.5*(PreContactLoadN+PostContactLoadN))
                        : 0.;

                    const double BodyZAtStepEnd=BodyZAll[I]+BodyVzAll[I]*H;
                    const double NewTravel=FMath::Clamp(Vehicle->UnsprungZ[I]-BodyZAtStepEnd,
                        -TourVehicle::TravelLimit,TourVehicle::TravelLimit);
                    const double NewVcomp=Vehicle->UnsprungVz[I]-BodyVzAll[I];
                    Samples[I].Travel=NewTravel;
                    TravelAll[I]=NewTravel;
                    VcompAll[I]=NewVcomp;
                    if (Samples[I].Supported)
                    {
                        auto Corner=TourVehicle::CornerLoadSpec(SeriesSuspSpec,StaticAll[I],NewTravel,NewVcomp,I<2);
                        ApplyCornerDamperDamage(I,Corner);
                        Corner.Damper+=MaxwellDampN;
                        Corner.Load=FMath::Clamp(Corner.Spring+Corner.Damper+Corner.BumpStop,0.,SeriesSuspSpec.MaxLoadN);
                        const double EffectiveSpringLoadN=FMath::Max(StaticAll[I],Corner.Spring);
                        const double Gate=ComputeUnsprungContactGate(
                            Vehicle->UnsprungTireLoadN[I],Vehicle->UnsprungZ[I],RoadZAtStepEnd,
                            EffectiveSpringLoadN,EffTireK);
                        UnsprungContactGate[I]=Gate;
                        // Keep corner loads ungated prior to AntiRollSpec so the sway bar still
                        // transfers full inner-spring load to the outer corner when the inside
                        // tire lifts off the road; UnsprungContactGate is applied once after ARB.
                        SpringAll[I]=Corner.Spring;
                        DamperAll[I]=Corner.Damper;
                        BumpAll[I]=Corner.BumpStop;
                        LoadAll[I]=Corner.Load;
                    }
                    else
                    {
                        UnsprungContactGate[I]=0.;
                        SpringAll[I]=DamperAll[I]=BumpAll[I]=LoadAll[I]=0.;
                    }
                }
            }
            else
            {
                for (int32 I=0; I<4; ++I)
                {
                    // RoadZAll[I] was sampled at Center = Mount + Speed*(0.5*H) (time t + 0.5*H).
                    // Shift back by 0.5*H*RoadVzAll[I] to align with UnsprungZ[I] & BodyZAll[I] at
                    // substep start t so steady 3D slopes (e.g. Spa Raidillon +16.8% @ 240 km/h)
                    // produce exact 0.000 m spurious tire/spring compression.
                    const double RoadZStart=RoadZAll[I]-RoadVzAll[I]*(.5*H);
                    const double InitZ=Samples[I].Supported ? RoadZStart : BodyZAll[I];
                    const double InitVz=Samples[I].Supported ? RoadVzAll[I] : BodyVzAll[I];
                    if (!Vehicle->UnsprungInitialized[I] ||
                        !FMath::IsFinite(Vehicle->UnsprungZ[I]) ||
                        !FMath::IsFinite(Vehicle->UnsprungVz[I]) ||
                        FMath::Abs(Vehicle->UnsprungZ[I]-InitZ)>TeleportResetThresholdM)
                    {
                        Vehicle->UnsprungZ[I]=InitZ;
                        Vehicle->UnsprungVz[I]=InitVz;
                        Vehicle->UnsprungInitialized[I]=true;
                    }
                    const double GravelBedBlend = FMath::Clamp(PatchInfo[I].GravelFraction, 0., 1.);
                    const bool bUseGt3Press = Vehicle->Profile.bGT3() && Vehicle->bUseTireMF62;
                    const double LivePressureKPa = bUseGt3Press
                        ? Vehicle->Thermal3Zone[I].PressureKPa
                        : Vehicle->Tire[I].PressureKPa;
                    const double NomPressureKPa = bUseGt3Press
                        ? ((I < 2) ? Vehicle->TireMF62Front.NominalPressureKPa : Vehicle->TireMF62Rear.NominalPressureKPa)
                        : Vehicle->Params.PressureOptimalKPa;
                    const FAxleUnsprungParams AxleUnsprung = FAxleUnsprungParams{ MassKg, TireRateNPerM, TireDampNsPerM };
                    const double BaseTireK = Vehicle->bThermal
                        ? PressureScaledTireRateNPerM(LivePressureKPa, NomPressureKPa)
                        : AxleUnsprung.TireRateNPerM;
                    const double EffTireK = GravelBedBlend > Constants::GravelSinkageActiveEps
                        ? FMath::Lerp(BaseTireK, BaseTireK * GravelBedStiffnessScale, GravelBedBlend)
                        : BaseTireK;
                    const double EffTireC = GravelBedBlend > Constants::GravelSinkageActiveEps
                        ? FMath::Lerp(AxleUnsprung.TireDampNsPerM, AxleUnsprung.TireDampNsPerM * GravelBedDampingScale, GravelBedBlend)
                        : AxleUnsprung.TireDampNsPerM;
                    const double PreTireForceRaw = Samples[I].Supported
                        ? (StaticAll[I] + EffTireK * (RoadZAll[I] - Vehicle->UnsprungZ[I])
                            + EffTireC * (RoadVzAll[I] - Vehicle->UnsprungVz[I]))
                        : 0.;
                    const bool bHubGrounded = Samples[I].Supported && (PreTireForceRaw > 0.);
                    const double RefBodyZ=bHubGrounded ? MeshRoadZAll[I] : BodyZAll[I];
                    const double RefBodyVz=bHubGrounded ? MeshRoadVzAll[I] : BodyVzAll[I];
                    const double HubRelV=Vehicle->UnsprungVz[I]-RefBodyVz;
                    double HubDamper=TourVehicle::DamperForceBase(HubRelV)*MassRatio;
                    double HubTanC=TourVehicle::DamperTangentBase(HubRelV,MassRatio);
                    if (bDamageActive)
                    {
                        const double DampScale=Vehicle->DamageState.CornerDamperScale(I);
                        if (DampScale!=1.)
                        {
                            HubDamper*=DampScale;
                            HubTanC*=DampScale;
                        }
                    }
                    const double PreTravel=FMath::Clamp(Vehicle->UnsprungZ[I]-BodyZAll[I],
                        -TourVehicle::TravelLimit,TourVehicle::TravelLimit);
                    const double WheelK=TourVehicle::WheelRateBase*MassRatio;
                    const double PreSuspForce=bHubGrounded
                        ? (StaticAll[I]+HubDamper)
                        : (FMath::Max(0.,StaticAll[I]+WheelK*PreTravel)+HubDamper);
                    const double SuspTanK=bHubGrounded ? 0. : WheelK;
                    Vehicle->UnsprungTireLoadN[I]=TourSuspension::StepUnsprungCoupled(
                        Vehicle->UnsprungZ[I],Vehicle->UnsprungVz[I],
                        Samples[I].Supported,RoadZAll[I],RoadVzAll[I],RefBodyZ,RefBodyVz,
                        StaticAll[I],PreSuspForce,SuspTanK,HubTanC,
                        AxleUnsprung.MassKg,EffTireK,EffTireC,
                        TourVehicle::TravelLimit,StopRateMultiplier,HubOverTravelMarginM,H);
                    const double NewTravel=FMath::Clamp(Vehicle->UnsprungZ[I]-BodyZAll[I]-BodyVzAll[I]*(.5*H),
                        -TourVehicle::TravelLimit,TourVehicle::TravelLimit);
                    const double NewVcomp=Vehicle->UnsprungVz[I]-BodyVzAll[I];
                    Samples[I].Travel=NewTravel;
                    TravelAll[I]=NewTravel;
                    VcompAll[I]=NewVcomp;
                    if (Samples[I].Supported)
                    {
                        auto Corner=TourVehicle::CornerLoad(StaticAll[I],NewTravel,NewVcomp,MassRatio);
                        ApplyCornerDamperDamage(I,Corner);
                        const double EffectiveSpringLoadN=FMath::Max(StaticAll[I],Corner.Spring);
                        const double Gate=ComputeUnsprungContactGate(
                            Vehicle->UnsprungTireLoadN[I],Vehicle->UnsprungZ[I],RoadZAll[I],
                            EffectiveSpringLoadN,EffTireK);
                        UnsprungContactGate[I]=Gate;
                        // Keep corner loads ungated prior to AntiRollSpec so the sway bar still
                        // transfers full inner-spring load to the outer corner when the inside
                        // tire lifts off the road; UnsprungContactGate is applied once after ARB.
                        SpringAll[I]=Corner.Spring;
                        DamperAll[I]=Corner.Damper;
                        BumpAll[I]=Corner.BumpStop;
                        LoadAll[I]=Corner.Load;
                    }
                    else
                    {
                        UnsprungContactGate[I]=0.;
                        SpringAll[I]=DamperAll[I]=BumpAll[I]=LoadAll[I]=0.;
                    }
                }
            }
        }
        if (bUseGt3Susp) TourVehicle::AntiRollSpec(bTrue2DofGt3 ? SeriesSuspSpec : SuspSpec,TravelAll,LoadAll,ArbAll,VcompAll);
        else TourVehicle::AntiRoll(MassRatio,TravelAll,LoadAll,ArbAll);
        if (Vehicle && Vehicle->bUnsprungDynamics && !Vehicle->bPhysicsCompat)
        {
            for (int32 I=0; I<4; ++I)
            {
                if (UnsprungContactGate[I]<1.)
                {
                    if (bTrue2DofGt3)
                    {
                        SpringAll[I]*=UnsprungContactGate[I];
                        DamperAll[I]*=UnsprungContactGate[I];
                        BumpAll[I]*=UnsprungContactGate[I];
                    }
                    LoadAll[I]*=UnsprungContactGate[I];
                }
            }
        }
        double PreKinematicLoad[4]={LoadAll[0],LoadAll[1],LoadAll[2],LoadAll[3]};
        const auto& SuspLut=bUseGt3Susp ? GetSuspensionLutForVehicle(Prof.VehicleId) : GetSuspensionLut();
        // Step 7: zero-sum wishbone anti-dive / anti-squat load transfer for GT3.
        // Transfers a kinematic fraction of longitudinal pitch load through the
        // suspension links (opposing nose dive under braking and rear squat under
        // acceleration) while preserving exact total vertical normal force.
        if (bUseGt3Susp && Samples[0].Supported && Samples[1].Supported &&
            Samples[2].Supported && Samples[3].Supported &&
            LoadAll[0]>0. && LoadAll[1]>0. && LoadAll[2]>0. && LoadAll[3]>0.)
        {
            const double FrontAntiDivePct=.5*(SuspLut.EvalAntiDivePct(0,TravelAll[0])+SuspLut.EvalAntiDivePct(1,TravelAll[1]));
            const double RearAntiSquatPct=.5*(SuspLut.EvalAntiSquatPct(2,TravelAll[2])+SuspLut.EvalAntiSquatPct(3,TravelAll[3]));
            // Physics 2.1 Pillar 2 (P1): Scale front anti-dive & rear anti-lift by live MFD brake-bias
            // ratio relative to static suspension-geometry brake share (1.0 when unedited).
            const double StaticFrontShare = FMath::Max(0.15, 0.5 * (SuspLut.StaticBrakeShare[0] + SuspLut.StaticBrakeShare[1]));
            const double StaticRearShare = FMath::Max(0.15, 0.5 * (SuspLut.StaticBrakeShare[2] + SuspLut.StaticBrakeShare[3]));
            const double LiveFrontShare = FMath::Clamp(Vehicle->BrakeControllerConfig.Ebd.BaseFrontShare, 0.35, 0.80);
            const double FrontBiasScale = FMath::Clamp(LiveFrontShare / StaticFrontShare, 0.50, 1.50);
            const double RearBiasScale = FMath::Clamp((1.0 - LiveFrontShare) / StaticRearShare, 0.50, 1.50);
            const double AntiDiveFrac=FMath::Clamp((FrontAntiDivePct/Constants::PercentToFractionDivisor)*FrontBiasScale,0.,MaxAntiGeometryFrac);
            const double RearAntiLiftPct=.5*(SuspLut.EvalAntiDivePct(2,TravelAll[2])+SuspLut.EvalAntiDivePct(3,TravelAll[3]));
            const double RearAntiLiftFrac=FMath::Clamp((RearAntiLiftPct/Constants::PercentToFractionDivisor)*RearBiasScale,0.,MaxAntiGeometryFrac);
            const double AntiSquatFrac=FMath::Clamp(RearAntiSquatPct/Constants::PercentToFractionDivisor,0.,MaxAntiGeometryFrac);
            double AxleTransfer=0.;
            if (Vehicle->LastAxleFxFrontN<0.)
                AxleTransfer+=AntiDiveFrac*(-Vehicle->LastAxleFxFrontN)*(StepCgHeightM/FMath::Max(MinGeometrySpanM,WheelbaseM));
            if (Vehicle->LastAxleFxRearN<0. && RearAntiLiftFrac>0.)
                AxleTransfer+=RearAntiLiftFrac*(-Vehicle->LastAxleFxRearN)*(StepCgHeightM/FMath::Max(MinGeometrySpanM,WheelbaseM));
            if (Vehicle->LastAxleFxRearN>0.)
                AxleTransfer-=AntiSquatFrac*(Vehicle->LastAxleFxRearN)*(StepCgHeightM/FMath::Max(MinGeometrySpanM,WheelbaseM));
            const double HalfTransfer=.5*AxleTransfer;
            const double MaxF=FMath::Min(LoadAll[2],LoadAll[3]);
            const double MaxR=FMath::Min(LoadAll[0],LoadAll[1]);
            const double Clamped=FMath::Clamp(HalfTransfer,-MaxR,MaxF);
            LoadAll[0]=FMath::Clamp(LoadAll[0]+Clamped,0.,SuspSpec.MaxLoadN);
            LoadAll[1]=FMath::Clamp(LoadAll[1]+Clamped,0.,SuspSpec.MaxLoadN);
            LoadAll[2]=FMath::Clamp(LoadAll[2]-Clamped,0.,SuspSpec.MaxLoadN);
            LoadAll[3]=FMath::Clamp(LoadAll[3]-Clamped,0.,SuspSpec.MaxLoadN);
        }
        // Physics 1.0 Pillar B + Physics 1.4 Pillar 2A: exact zero-sum kinematic roll-center
        // lateral load transfer using full-travel 17-node SuspLut.EvalRollCenterM:
        //   dFz_RC = +/- (Fy_axle * h_RC(z)) / T.
        if (bUseGt3Susp)
        {
            const double AxleTrackM=FMath::Max(MinGeometrySpanM,2.*Prof.HalfTrackM);
            if (Samples[0].Supported && Samples[1].Supported && LoadAll[0]>0. && LoadAll[1]>0.)
            {
                const double FrontRcM=.5*(SuspLut.EvalRollCenterM(0,TravelAll[0])+SuspLut.EvalRollCenterM(1,TravelAll[1]));
                ApplyRollCenterLoadTransfer(PrevAxleFyFrontN,FrontRcM,AxleTrackM,StepCgHeightM,
                    SuspSpec.MaxLoadN,LoadAll[0],LoadAll[1]);
            }
            if (Samples[2].Supported && Samples[3].Supported && LoadAll[2]>0. && LoadAll[3]>0.)
            {
                const double RearRcM=.5*(SuspLut.EvalRollCenterM(2,TravelAll[2])+SuspLut.EvalRollCenterM(3,TravelAll[3]));
                ApplyRollCenterLoadTransfer(PrevAxleFyRearN,RearRcM,AxleTrackM,StepCgHeightM,
                    SuspSpec.MaxLoadN,LoadAll[2],LoadAll[3]);
            }
        }
        const FVector Up=State.R.GetUpVector();
        const FVector Right=State.R.GetRightVector();
        const FVector Fwd2=Forward.GetSafeNormal2D();
        // Ground-plane surface normal averaged over supported wheels (exact UpVector on flat
        // ground; keeps road-relative tire camber, aero pitch/roll, and underbody floor-bottoming
        // accurate on 3D slopes & banked corners like Silverstone and Spa Eau Rouge/Raidillon).
        FVector RoadUpSum = FVector::ZeroVector;
        for (int32 I = 0; I < 4; ++I)
            if (Samples[I].Supported) RoadUpSum += Samples[I].Normal;
        const FVector RoadUp = RoadUpSum.SizeSquared() > Constants::RoadUpSqEps ? RoadUpSum.GetSafeNormal() : FVector::UpVector;
        const double BodyRollRad=FMath::Atan2(-(Right | RoadUp),FMath::Max(Constants::MinUpDotFloor,Up | RoadUp));
        double ChassisLoadAll[4]={LoadAll[0],LoadAll[1],LoadAll[2],LoadAll[3]};
        double TireContactLoadAll[4]={LoadAll[0],LoadAll[1],LoadAll[2],LoadAll[3]};
        if (bTrue2DofGt3)
        {
            // Physics 2.0 Wave 2 (Seam #1): Feed true unilateral tire contact load
            // UnsprungTireLoadN[I] (+ kinematic wishbone anti-dive/squat & RC transfer)
            // into MF6.2 while applying sprung suspension load ChassisLoadAll[I] to the
            // chassis rigid body so FForceLedger::Validate() remains 100% conserved.
            for (int32 I=0; I<4; ++I)
            {
                const double DeltaKinematicN=LoadAll[I]-PreKinematicLoad[I];
                if (!Samples[I].Supported || !(Vehicle->UnsprungTireLoadN[I]>0.)
                    || !FMath::IsFinite(Vehicle->UnsprungTireLoadN[I]))
                {
                    TireContactLoadAll[I]=0.;
                }
                else
                {
                    const double GuardMaxLoadN=FMath::Min(
                        SuspSpec.MaxLoadN,
                        ChassisLoadAll[I]+TourVehicle::Unsprung::MaxCarcassDynamicSpikeN);
                    TireContactLoadAll[I]=FMath::Clamp(
                        Vehicle->UnsprungTireLoadN[I]+DeltaKinematicN,0.,GuardMaxLoadN);
                }
            }
        }
        // Physics 2.1 Pillar 3 (P2): Precompute 3D road-tangent orthonormal wheel bases (FlDir, FlatDir)
        // once per substep so GT3 tire slip-angle / speed evaluation and TourSlip telemetry share the
        // exact same 3D road-tangent plane on sloped & banked circuits (exact 0-ULP on flat ground,
        // and SU7 EV retains horizontal XY projection for 0-ULP isolation).
        FVector FlDirAll[4], FlatDirAll[4];
        for (int32 I=0; I<4; ++I)
        {
            const FVector Long=LongWheel[I];
            FVector FlDir=Long, FlatDir=FVector::UpVector^Long;
            if (PatchForce[I].bDistributed)
            {
                const FVector Nrm=PatchForce[I].ContactNormal;
                const FVector Projected=(Long-Nrm*(Long|Nrm)).GetSafeNormal();
                if (!Projected.IsNearlyZero()) FlDir=Projected;
                const FVector LatN=(Nrm^FlDir).GetSafeNormal();
                if (!LatN.IsNearlyZero()) FlatDir=LatN;
            }
            FlDirAll[I]=FlDir;
            FlatDirAll[I]=FlatDir;
        }
        if (bUseGt3Susp && Vehicle)
        {
            const FVector FwdOnRoad=(Forward-RoadUp*(Forward|RoadUp)).GetSafeNormal();
            if (!FwdOnRoad.IsNearlyZero())
            {
                const FVector RightOnRoad=(RoadUp^FwdOnRoad).GetSafeNormal();
                Vehicle->LiveRoadGradientDeg=FMath::Clamp(
                    FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(FwdOnRoad.Z,-1.,1.))),
                    -TourBrakeSurface::Constants::MaxGradientDeg,TourBrakeSurface::Constants::MaxGradientDeg);
                Vehicle->LiveRoadCrossSlopeDeg=!RightOnRoad.IsNearlyZero()
                    ? FMath::Clamp(
                        FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(RightOnRoad.Z,-1.,1.))),
                        -TourBrakeSurface::Constants::MaxGradientDeg,TourBrakeSurface::Constants::MaxGradientDeg)
                    : 0.;
            }
        }
        for (int32 I=0; I<4; ++I)
        {
            auto& P=Samples[I];
            Arm[I].Z=P.Supported ? P.Ground.Z-State.X.Z : Arm[I].Z-Constants::AirborneArmDropZOffsetM;
            if (PatchForce[I].bDistributed && P.Supported)
                ContactArm[I]=PatchForce[I].ContactCentroid-State.X;
            else
                ContactArm[I]=Arm[I];
            const FVector At=State.V+(State.W^ContactArm[I]);
            const FVector Long=LongWheel[I];
            const double U=bUseGt3Susp ? (At|FlDirAll[I]) : (At|Long);
            // Step 5/9/12/13: suspension geometry camber, bump-steer toe, GT3 static
            // negative camber (-1.4 deg F / -2.8 deg R) + chassis roll camber relative
            // to road, and GT3 static rear toe-in (+0.25 deg per rear wheel).
            const double SideSign=(I%2) ? 1. : -1.;
            double StaticCamber=0.;
            if (bUseGt3Susp && Vehicle && Vehicle->bUseTireMF62)
            {
                StaticCamber=(I<2) ? SuspSpec.StaticFrontCamberRad
                                   : SuspSpec.StaticRearCamberRad;
            }
            double DynamicCamber=StaticCamber*SideSign;
            double DynamicToe=bUseGt3Susp
                ? (SideSign*(I<2 ? SuspSpec.StaticFrontToeOutRad : SuspSpec.StaticRearToeInRad))
                : 0.;
            if (Vehicle && !Vehicle->bPhysicsCompat && FMath::Abs(P.Travel)>Constants::TravelEvalEpsM)
            {
                double CDelta=0., TDelta=0.;
                SuspLut.Eval(I,P.Travel,CDelta,TDelta);
                DynamicCamber+=CDelta*SideSign;
                DynamicToe+=TDelta*SideSign;
            }
            if (bUseGt3Susp && Vehicle && Vehicle->bUseTireMF62)
            {
                // Road-relative camber: chassis roll to the left (BodyRollRad < 0 on
                // right turn) tilts both wheel tops left (-Y), subtracting from the
                // outer left wheel's static negative camber (+Y lean).
                DynamicCamber+=BodyRollRad;
                // Physics 1.6 Wave 1A: GT3 front-wheel steering Caster + KPI camber gain:
                //   dGamma_steer = +sin(delta_i)*sin(Caster_eff,i) + SideSign_i*(1 - cos(delta_i))*sin(KPI_i)
                // Exact 0 ULP when steering is zero and strictly bypassed on SU7 EV.
                if (I<2 && FMath::Abs(EffectiveSteerDeg)>Constants::SteerActiveEpsDeg)
                {
                    const double SinDelta=bSteerActive ? ((I==0) ? SL : SR) : Sin;
                    const double CosDelta=bSteerActive ? ((I==0) ? CL : CR) : Cos;
                    const double RoadPitchRad=FMath::Asin(FMath::Clamp(Forward | RoadUp,
                        -Constants::AeroPitchSinClamp,Constants::AeroPitchSinClamp));
                    const double CasterEffRad=FMath::Clamp(
                        SuspLut.EvalCasterRad(I,P.Travel)+RoadPitchRad,
                        0.,Constants::MaxEffectiveCasterRad);
                    const double KpiRad=SuspLut.EvalKingpinInclRad(I,P.Travel);
                    DynamicCamber+=SinDelta*FMath::Sin(CasterEffRad)
                        +SideSign*(1.-CosDelta)*FMath::Sin(KpiRad);
                }
            }
            const double SlipFloor=(Vehicle&&!Vehicle->bPhysicsCompat) ? ActiveSlipFloorMps : TourVehicle::SlipRegularisation;
            const double VLatSlip=bUseGt3Susp ? (At|FlatDirAll[I]) : (Long.X*At.Y-Long.Y*At.X);
            const double Slip=FMath::Atan2(VLatSlip,FMath::Max(FMath::Abs(U),SlipFloor))+DynamicToe;
            // Physics 1.5 Direction 1: Bounded zero-mean lockup flatspot 1x vertical load perturbation
            // (<= +/-5% Fz, applied prior to Result.Tires[I] so FForceLedger::Validate() remains 100% closed;
            // strictly skipped with 0 ULP overhead whenever Flatspot[I] <= 0.05).
            if (Vehicle && Vehicle->bFlatspotLoadPerturbation && !Vehicle->bPhysicsCompat
                && P.Supported && ChassisLoadAll[I]>0.
                && Vehicle->BrakeSurfaceState.Flatspot[I]>TourWheelModal::Constants::FlatspotActiveThreshold)
            {
                const double PerturbFrac=TourWheelModal::EvaluateFlatspotLoadPerturbationFrac(
                    Vehicle->BrakeSurfaceState.Flatspot[I],Vehicle->WheelPhaseRad[I],U);
                if (PerturbFrac!=0.)
                {
                    ChassisLoadAll[I]=FMath::Max(0.,ChassisLoadAll[I]*(1.+PerturbFrac));
                    LoadAll[I]=ChassisLoadAll[I];
                    TireContactLoadAll[I]=FMath::Max(0.,TireContactLoadAll[I]*(1.+PerturbFrac));
                }
            }
            Result.Tires[I]={TireContactLoadAll[I],U,Slip,P.Beyond<=0.,Input.Grip,-1.,P.Travel,VcompAll[I],
                SpringAll[I],DamperAll[I],ArbAll[I],BumpAll[I]};
            Result.Tires[I].CamberRad=DynamicCamber;
            Result.Tires[I].ToeRad=DynamicToe;
            Result.Tires[I].SurfaceKind=(Vehicle&&Vehicle->bSurfaceActive) ? SurfaceKind[I] : -1;
            // Wave 0: decouple per-wheel wetness from binary BrakeControllerConfig.bWetMode.
            // Preserve legacy bWetMode -> 1.0 fallback ONLY when WetnessSnapshot == nullptr AND
            // an explicit legacy wetness override is active.
            const bool bUseLegacyWetFallback = (!Input.WetnessSnapshot.IsValid() && Input.bLegacyWetnessOverride
                && Vehicle && Vehicle->BrakeControllerConfig.bWetMode);
            Result.Tires[I].Wetness = bUseLegacyWetFallback ? FMath::Max(Input.Wetness, 1.) : Input.Wetness;
            Result.Tires[I].KerbFraction=PatchInfo[I].KerbFraction;
            Result.Tires[I].GrassFraction=PatchInfo[I].GrassFraction;
            Result.Tires[I].GravelFraction=PatchInfo[I].GravelFraction;
            Result.Tires[I].OffTrackFraction=PatchInfo[I].OffTrackFraction;
            Result.Tires[I].WaterDepthMm=PatchInfo[I].WaterDepthMm;
            Result.Tires[I].PaintFraction=PatchInfo[I].PaintFraction;
            Result.Tires[I].RubberDensity=PatchInfo[I].RubberDensity;
        }
        if (Vehicle)
        {
            if (J==0 && Input.ShiftRequest!=0)
                Vehicle->PendingShiftRequest=Input.ShiftRequest;
            if (J==0 && Input.AdvisoryShiftRequest!=0)
                Vehicle->AdvisoryShiftRequest=Input.AdvisoryShiftRequest;
            Vehicle->AeroDraft=FMath::Clamp(Input.AeroDraft,0.,1.);
            if (Vehicle->bAeroGT)
            {
                if (bUseGt3Susp)
                {
                    // Under true 2-DOF coupling, measure chassis ride height directly against
                    // the macro road plane at midpoint t + 0.5*H (coilover + tire carcass deflection combined).
                    const double Drop0=bTrue2DofGt3
                        ? FMath::Clamp(MeshRoadZAll[0]-(BodyZAll[0]+BodyVzAll[0]*(.5*H)),-TourVehicle::TravelLimit,TourVehicle::TravelLimit)
                        : TravelAll[0];
                    const double Drop1=bTrue2DofGt3
                        ? FMath::Clamp(MeshRoadZAll[1]-(BodyZAll[1]+BodyVzAll[1]*(.5*H)),-TourVehicle::TravelLimit,TourVehicle::TravelLimit)
                        : TravelAll[1];
                    const double Drop2=bTrue2DofGt3
                        ? FMath::Clamp(MeshRoadZAll[2]-(BodyZAll[2]+BodyVzAll[2]*(.5*H)),-TourVehicle::TravelLimit,TourVehicle::TravelLimit)
                        : TravelAll[2];
                    const double Drop3=bTrue2DofGt3
                        ? FMath::Clamp(MeshRoadZAll[3]-(BodyZAll[3]+BodyVzAll[3]*(.5*H)),-TourVehicle::TravelLimit,TourVehicle::TravelLimit)
                        : TravelAll[3];
                    Vehicle->AeroRideHeightFrontM=FMath::Clamp(
                        Gt3AeroRefFrontM-.5*(Drop0+Drop1),
                        TourAero::FiaMinAeroRideHeightM,TourAero::FiaMaxAeroRideHeightM);
                    Vehicle->AeroRideHeightRearM=FMath::Clamp(
                        Gt3AeroRefRearM-.5*(Drop2+Drop3),
                        TourAero::FiaMinAeroRideHeightM,TourAero::FiaMaxAeroRideHeightM);
                }
                else
                {
                    Vehicle->AeroRideHeightFrontM=FMath::Clamp(
                        LegacySu7AeroStaticRideHeightM-.5*(TravelAll[0]+TravelAll[1]),
                        LegacySu7AeroMinRideHeightM,LegacySu7AeroMaxRideHeightM);
                    Vehicle->AeroRideHeightRearM=FMath::Clamp(
                        LegacySu7AeroStaticRideHeightM-.5*(TravelAll[2]+TravelAll[3]),
                        LegacySu7AeroMinRideHeightM,LegacySu7AeroMaxRideHeightM);
                }
                Vehicle->AeroPitchRad=FMath::Asin(FMath::Clamp(Forward | RoadUp,-Constants::AeroPitchSinClamp,Constants::AeroPitchSinClamp));
                Vehicle->AeroRollRad=FMath::Atan2(-(Right | RoadUp),FMath::Max(Constants::MinUpDotFloor,Up | RoadUp));
                Vehicle->AeroYawRad=FMath::Atan2(State.V|Right,
                    FMath::Max(1.,FMath::Abs(State.V|Fwd2)));
            }
            const double RoadYawRateRadS=State.W | RoadUp;
            Vehicle->AssistYawRateRad=RoadYawRateRadS;
            Vehicle->AssistSteerRad=FMath::DegreesToRadians(Input.Steer);
            Vehicle->AssistSideslipRad=FMath::Atan2(State.V|Right,
                FMath::Max(1.,FMath::Abs(State.V|Fwd2)));
            const double InvH=H>Constants::MinSubstepDtS ? 1./H : 0.;
            if (Vehicle->bAssistInputsInitialized)
            {
                Vehicle->AssistYawAccelRadS2=FMath::Clamp(
                    (RoadYawRateRadS-Vehicle->AssistLastYawRateRad)*InvH,
                    -Constants::MaxAssistYawAccelRadS2,Constants::MaxAssistYawAccelRadS2);
                Vehicle->AssistSteerRateRadS=FMath::Clamp(
                    (Vehicle->AssistSteerRad-Vehicle->AssistLastSteerRad)*InvH,
                    -Constants::MaxAssistSteerRateRadS,Constants::MaxAssistSteerRateRadS);
            }
            else
            {
                Vehicle->AssistYawAccelRadS2=0.;
                Vehicle->AssistSteerRateRadS=0.;
            }
            Vehicle->AssistLastYawRateRad=RoadYawRateRadS;
            Vehicle->AssistLastSteerRad=Vehicle->AssistSteerRad;
            Vehicle->AssistRollRad=BodyRollRad;
            // Body-frame centripetal lateral acceleration (positive to the
            // right under a positive right-turn yaw rate).
            Vehicle->AssistLateralAccelMps2=(State.W^State.V)|Right;
            Vehicle->bAssistInputsInitialized=true;
            Vehicle->bStartHold=Input.bStartHold;
            if (!Input.bStartHold) Vehicle->bStartHoldAnchorValid=false;
        }
        const bool bStartHoldActive=Vehicle && Input.bStartHold;
        // Physics 1.6 Wave 1A: Propagate GT3 altitude ISA air density & soft-capped wind vector
        // (gated to 0 during standing-start hold and < 3 m/s to prevent standstill creep; SU7 EV bypassed).
        FVector EffWindWorldMps=FVector::ZeroVector;
        if (bGT3Profile && Vehicle && !Vehicle->bPhysicsCompat)
        {
            if (FMath::IsFinite(Input.AeroAirDensityKgM3) && Input.AeroAirDensityKgM3>0.
                && Input.AeroAirDensityKgM3!=TourUltra::FSpec::AirDensity)
            {
                Vehicle->AeroAirDensityKgM3=Input.AeroAirDensityKgM3;
            }
            if (FMath::IsFinite(Input.AmbientTempC) && Input.AmbientTempC > -500.)
            {
                Vehicle->TrackAmbientTempC=FMath::Clamp(Input.AmbientTempC,-40.,65.);
            }
            if (!Input.AeroWindWorldMps.IsZero())
            {
                Vehicle->AeroWindWorldMps=Input.AeroWindWorldMps;
            }
            if (!bStartHoldActive)
            {
                const FVector RawWind=(!Input.AeroWindWorldMps.IsZero())
                    ? Input.AeroWindWorldMps
                    : Vehicle->AeroWindWorldMps;
                if (!RawWind.IsZero() && FMath::IsFinite(RawWind.X) && FMath::IsFinite(RawWind.Y) && FMath::IsFinite(RawWind.Z))
                {
                    const double WindGate=FMath::SmoothStep(
                        Constants::WindGateSpeedOnsetMps,Constants::WindGateSpeedFullMps,State.V.Size());
                    if (WindGate>0.)
                    {
                        EffWindWorldMps=ClampPhysicsWindMps(RawWind)*WindGate;
                    }
                }
            }
        }
        auto& Power=Result.Power;
        // True 3D ground speed |V| feeds drivetrain, ABS, assists & surface models;
        // when ambient wind is active, relative airspeed |V - V_wind| is routed strictly to
        // TourAero::Evaluate via Vehicle->AeroAirSpeedOverrideMps so ABS/TC/gearbox stay ground-referenced.
        const double GroundSpeedMps=State.V.Size();
        if (Vehicle)
        {
            if (!EffWindWorldMps.IsZero() && Vehicle->bAeroGT)
            {
                const TourAero::FRelativeAirflow RelFlow=TourAero::ComputeRelativeAirflow(
                    State.V,Forward,Right,EffWindWorldMps);
                Vehicle->AeroAirSpeedOverrideMps=RelFlow.AirSpeedMps;
                Vehicle->AeroYawRad=RelFlow.YawRad;
            }
            else
            {
                Vehicle->AeroAirSpeedOverrideMps=-1.;
            }
        }
        Power=TourUltra::Step(Result.Tires,GroundSpeedMps,Input.Pedal,Input.Brake,Battery,Vehicle,H);
        if (Vehicle)
        {
            Vehicle->AssistDownforceN=Power.DownN;
            Vehicle->LastAxleFxFrontN=Power.Wheel[0].Fx+Power.Wheel[1].Fx;
            Vehicle->LastAxleFxRearN=Power.Wheel[2].Fx+Power.Wheel[3].Fx;
        }
        if (bUseGt3Susp)
        {
            PrevAxleFyFrontN=Power.Wheel[0].LateralN+Power.Wheel[1].LateralN;
            PrevAxleFyRearN=Power.Wheel[2].LateralN+Power.Wheel[3].LateralN;
        }
        FVector StartHoldWheelForce[4]={
            FVector::ZeroVector,FVector::ZeroVector,FVector::ZeroVector,FVector::ZeroVector
        };
        FVector StartHoldYawTorque=FVector::ZeroVector;
        if (bStartHoldActive)
        {
            double SumSupportedLoad=0., SumGripN=0.;
            int32 SupportedCount=0;
            for (int32 I=0; I<4; ++I)
            {
                if (Samples[I].Supported && Result.Tires[I].LoadN>0.)
                {
                    SumSupportedLoad+=Result.Tires[I].LoadN;
                    ++SupportedCount;
                }
                SumGripN+=FMath::Max(0.,Power.Wheel[I].GripN);
            }
            if (SupportedCount>0 && SumSupportedLoad>Constants::StartHoldMinLoadN)
            {
                const bool bAnchorInvalid=!Vehicle->bStartHoldAnchorValid
                    || !FMath::IsFinite(Vehicle->StartHoldAnchorM.X)
                    || !FMath::IsFinite(Vehicle->StartHoldAnchorM.Y)
                    || !FMath::IsFinite(Vehicle->StartHoldAnchorM.Z)
                    || (State.X-Vehicle->StartHoldAnchorM).SizeSquared()
                        > StartHoldAnchorResetDistM*StartHoldAnchorResetDistM;
                if (bAnchorInvalid)
                {
                    Vehicle->StartHoldAnchorM=State.X;
                    Vehicle->bStartHoldAnchorValid=true;
                }
                const double HoldMass=bGT3Profile ? StepMassKg : Mass;
                const FVector FgVec(0.,0.,HoldMass*State.Gravity);
                const FVector FgPlane=FgVec-RoadUp*(FgVec|RoadUp);
                const FVector DeltaX=State.X-Vehicle->StartHoldAnchorM;
                const FVector DeltaXPlane=DeltaX-RoadUp*(DeltaX|RoadUp);
                const FVector VPlane=State.V-RoadUp*(State.V|RoadUp);
                const double KPos=StartHoldAnchorStiffnessPerKg*HoldMass;
                const double CPos=2.*StartHoldDampingRatio*FMath::Sqrt(KPos*HoldMass);
                FVector FHoldPlane=-FgPlane-KPos*DeltaXPlane-CPos*VPlane;
                const double MaxHoldN=StartHoldMaxGripShare*SumGripN;
                const double HoldMag=FHoldPlane.Size();
                if (HoldMag>MaxHoldN && HoldMag>Constants::StartHoldMinMagN)
                    FHoldPlane*=(MaxHoldN/HoldMag);
                for (int32 I=0; I<4; ++I)
                {
                    if (Samples[I].Supported && Result.Tires[I].LoadN>0.)
                        StartHoldWheelForce[I]=FHoldPlane*(Result.Tires[I].LoadN/SumSupportedLoad);
                }
                const double YawRateRoad=State.W|RoadUp;
                const double MaxYawNm=MaxHoldN*.5*WheelbaseM;
                const double YawDampNm=FMath::Clamp(
                    -StartHoldYawDampingPerKg*HoldMass*YawRateRoad,-MaxYawNm,MaxYawNm);
                StartHoldYawTorque=RoadUp*YawDampNm;
            }
        }
        FVector Force,Torque;
        FForceLedger Step;
        if (Vehicle&&Vehicle->bAeroGT)
        {
            // Per-wheel GT downforce shares, side force, 3D aerodynamic drag along -(V - V_wind)/|V - V_wind|,
            // and road-normal yaw moment along RoadUp (eliminates spurious roll torque on 3D grades).
            Step.AeroSide=Right*Power.AeroSideN;
            const FVector RelAirVel=EffWindWorldMps.IsZero() ? State.V : (State.V-EffWindWorldMps);
            Step.AeroDrag=-RelAirVel.GetSafeNormal()*Power.DragN;
            Force=Step.AeroSide+Step.AeroDrag;
            Step.TorqueAero=RoadUp*Power.AeroYawMomentNm;
            Torque=Step.TorqueAero;
            for (int32 I=0; I<4; ++I)
            {
                const FVector Fdw=-Up*Power.AeroWheelDownN[I];
                const FVector Tdw=Arm[I]^Fdw;
                Step.AeroDownforce+=Fdw;
                Step.TorqueAero+=Tdw;
                Force+=Fdw;
                Torque+=Tdw;
            }
            Step.DownforceN=Power.DownN;
        }
        else
        {
            const FVector Aero=-Up*Power.DownN;
            Step.AeroDownforce=Aero;
            Step.AeroDrag=-State.V.GetSafeNormal()*Power.DragN;
            Step.TorqueAero=(Forward*(bGT3Profile
                ? (Prof.FrontAeroBalance*WheelbaseM-StepRearAxleM)
                : Constants::CmToM*(LegacySu7FrontAeroShare*SU7Layout.Base()-SU7Layout.Rear)))^Aero;
            Force=Aero+Step.AeroDrag;
            Torque=Step.TorqueAero;
            Step.DownforceN=Power.DownN;
        }
        Step.DragN=Power.DragN;
        // ML v2.9-3DKerb Defect A (GT3-only, 0 ULP on SU7 EV):
        //   Progressive C^1 high-roll lateral CG-arm & outer slick tread-shoulder rollover stabilization:
        //   1. Below static negative-camber saturation (~2.6 deg, normal <= 1.5 G cornering), preserves
        //      exact calibrated GT3 load transfer, breakaway slip, and TC/ESC thresholds.
        //   2. Above 2.6 deg -> 6.0 deg (0.045..0.105 rad), smoothly transitions lateral tire-force arm
        //      to true physical CG (StepCgHeightM) and migrates vertical normal-force pivot onto the
        //      outer slick tread shoulder (+-CornerPatchHW), raising dry-asphalt rollover threshold > 2.25 G.
        constexpr double Gt3RollStabOnsetRad=0.045; // rad (~2.58 deg, static negative camber saturation)
        constexpr double Gt3RollStabFullRad=0.105;  // rad (~6.02 deg, full CG-arm + outer tread shoulder pivot)
        const double Gt3RollStabFrac=bUseGt3Susp
            ? FMath::SmoothStep(Gt3RollStabOnsetRad,Gt3RollStabFullRad,FMath::Abs(BodyRollRad))
            : 0.0;
        const FVector CgShiftWorld=(Gt3RollStabFrac>0.0)
            ? (Up*((NominalChassisOriginHeightM-StepCgHeightM)*Gt3RollStabFrac))
            : FVector::ZeroVector;
        const double Gt3RollShiftFrac=(Gt3RollStabFrac>0.0)
            ? ((BodyRollRad>=0.0 ? 1.0 : -1.0)*Gt3RollStabFrac)
            : 0.0;
        for (int32 I=0; I<4; ++I)
        {
            const auto& Wheel=Power.Wheel[I];
            const FVector Long=LongWheel[I];
            const FVector FlDir=FlDirAll[I];
            const FVector FlatDir=FlatDirAll[I];
            double WheelFxN=Wheel.LongitudinalN();
            double WheelFyN=Wheel.LateralN;
            if (bStartHoldActive)
            {
                WheelFxN=StartHoldWheelForce[I]|FlDir;
                WheelFyN=StartHoldWheelForce[I]|FlatDir;
            }
            const FVector Fl=FlDir*WheelFxN;
            const FVector Flat=FlatDir*WheelFyN;
            const bool bDist=PatchForce[I].bDistributed && PatchForce[I].Count>0 && PatchForce[I].SumWeight>0.;
            const double ChassisLoadN=ChassisLoadAll[I];
            const FVector LatRollShift=(bUseGt3Susp && Samples[I].Supported)
                ? (FlatDir*(ComputeContactPatchHalfWidthM(bGT3Profile, Prof, I)*Gt3RollShiftFrac))
                : FVector::ZeroVector;
            if (bDist)
            {
                const FVector CntArmLat=bUseGt3Susp ? (ContactArm[I]+CgShiftWorld) : ContactArm[I];
                const FVector Tt=(ContactArm[I]^Fl)+(CntArmLat^Flat);
                Step.TireLongitudinal+=Fl;
                Step.TireLateral+=Flat;
                Step.TorqueTire+=Tt;
                Force+=Fl+Flat;
                Torque+=Tt;
                for (int32 K=0; K<PatchForce[I].Count; ++K)
                {
                    const double Ws=PatchForce[I].Weights[K]/PatchForce[I].SumWeight;
                    const FVector Fn=PatchForce[I].Normals[K]*(ChassisLoadN*Ws);
                    const FVector Sarm=bUseGt3Susp
                        ? ((PatchForce[I].Points[K]-State.X)+LatRollShift)
                        : (PatchForce[I].Points[K]-State.X);
                    Step.Normal+=Fn;
                    Step.TorqueNormal+=Sarm^Fn;
                    Force+=Fn;
                    Torque+=Sarm^Fn;
                }
                Step.WheelFx[I]=WheelFxN;
                Step.WheelFy[I]=WheelFyN;
                Step.WheelFz[I]=ChassisLoadN;
                Step.WheelGripN[I]=Wheel.GripN;
                Step.NormalSumN+=ChassisLoadN;
                Step.AlignTorqueSumNm+=Wheel.AlignTorqueNm;
            }
            else
            {
                const FVector Fn=FVector::UpVector*ChassisLoadN;
                Step.TireLongitudinal+=Fl;
                Step.TireLateral+=Flat;
                Step.Normal+=Fn;
                if (bUseGt3Susp)
                {
                    const FVector LatArm=Arm[I]+CgShiftWorld;
                    const FVector NormArm=Arm[I]+LatRollShift;
                    const FVector Tt=(Arm[I]^Fl)+(LatArm^Flat);
                    const FVector Tn=NormArm^Fn;
                    Step.TorqueTire+=Tt;
                    Step.TorqueNormal+=Tn;
                    Force+=Fl+Flat+Fn;
                    Torque+=Tt+Tn;
                }
                else
                {
                    Step.TorqueTire+=Arm[I]^(Fl+Flat);
                    Step.TorqueNormal+=Arm[I]^Fn;
                    Force+=Fl+Flat+Fn;
                    Torque+=Arm[I]^(Fl+Flat+Fn);
                }
                Step.WheelFx[I]=WheelFxN;
                Step.WheelFy[I]=WheelFyN;
                Step.WheelFz[I]=ChassisLoadN;
                Step.WheelGripN[I]=Wheel.GripN;
                Step.NormalSumN+=ChassisLoadN;
                Step.AlignTorqueSumNm+=Wheel.AlignTorqueNm;
            }
            // P2-1 kerb rumble coupling: suppress redundant synthetic vertical buzz
            // when the tire footprint already resolves physical 3D corrugated FIA kerb
            // geometry (HeightRangeM >= KerbPhysicalReliefThresholdM); keep bounded
            // heading-isotropic fallback only for legacy flat kerbs.
            const bool bKerbContact=Result.Tires[I].SurfaceKind==int32(TourTire::ESurface::Kerb)||
                PatchInfo[I].KerbFraction>=Constants::KerbContactMinFraction;
            const bool bHasPhysicalKerbRelief=PatchInfo[I].HeightRangeM>=KerbPhysicalReliefThresholdM;
            if (Vehicle&&Vehicle->bSurfaceActive&&bKerbContact&&!bHasPhysicalKerbRelief&&Samples[I].Supported)
            {
                const double U=State.V.Size2D();
                const FVector Long2D=Long.GetSafeNormal2D();
                const double TravelAlongM=Samples[I].Ground.X*Long2D.X+Samples[I].Ground.Y*Long2D.Y;
                const auto Rumble=TourSurface::EvaluateKerb(TourSurface::ESurface::Kerb,U,
                    TravelAlongM*KerbRippleWaveNumberRadPerM,LoadAll[I],0.);
                const FVector Fv=Up*(Rumble.VerticalForceN*KerbLegacySyntheticScale);
                Step.Kerb+=Fv;
                Step.TorqueKerb+=Arm[I]^Fv;
                Force+=Fv;
                Torque+=Arm[I]^Fv;
            }
            const double CornerRadiusM=bGT3Profile ? Prof.WheelRadiusForCorner(I) : TourUltra::FSpec::Radius;
            const double VisualOmegaRad=(Vehicle && Vehicle->bWheelDynamics && !Vehicle->bPhysicsCompat)
                ? Wheel.WheelOmegaRad
                : (Wheel.TreadMps/FMath::Max(Constants::MinVisualWheelRadiusM,CornerRadiusM));
            Result.Rotation[I]+=VisualOmegaRad*H;
            if (Vehicle && !Vehicle->bPhysicsCompat)
            {
                Vehicle->WheelPhaseRad[I]=TourWheelModal::AdvanceWheelPhaseRad(
                    Vehicle->WheelPhaseRad[I],bStartHoldActive ? 0.0 : VisualOmegaRad,H);
            }

            // Populate unified 960 Hz POD tire slip/surface telemetry (RFC Item 198 Sec. 1.2-1.4, 0 heap allocs).
            TourSlip::FWheelSlipVfxAudioState WState;
            const FVector ContactPosM=bDist ? PatchForce[I].ContactCentroid : Samples[I].Ground;
            const FVector RawNorm=bDist ? PatchForce[I].ContactNormal : Samples[I].Normal;
            const FVector SafeNorm=RawNorm.GetSafeNormal();
            const FVector WheelVelMps=State.V+(State.W^ContactArm[I]);
            const double HubRoadSpeedMps=WheelVelMps | FlDir;
            const double HubSlipLatMps=WheelVelMps | FlatDir;
            WState.ContactPointCm=FVector3f(ContactPosM*Constants::MToCm);
            WState.ContactNormal=FVector3f(SafeNorm.IsNearlyZero() ? FVector::UpVector : SafeNorm);
            WState.WheelLongAxis=FVector3f(FlDir);
            WState.WheelVelWorldMps=FVector3f(WheelVelMps);
            WState.WheelRadiusM=float(CornerRadiusM);
            WState.WheelOmegaRad=float(bStartHoldActive ? 0.0 : VisualOmegaRad);
            WState.RoadSpeedMps=float(bStartHoldActive ? 0.0 : HubRoadSpeedMps);
            WState.VSlipLatMps=float(bStartHoldActive ? 0.0 : HubSlipLatMps);
            TourSlip::ComputeSlipVelocities(WState);
            WState.SlipRatio=float(bStartHoldActive ? 0.0
                : ((Vehicle && Vehicle->bWheelDynamics && !Vehicle->bPhysicsCompat)
                    ? Wheel.WheelSlipMeasured : Wheel.SlipRatio));
            WState.SlipAngleRad=float(bStartHoldActive ? 0.0 : Wheel.SlipAngleEffRad);
            WState.EffectiveAlphaPeakRad=float(FMath::DegreesToRadians(FMath::Max(1.0,Wheel.EffectiveAlphaPeakDeg)));
            WState.FzN=float(FMath::Max(0.0,Result.Tires[I].LoadN));
            const double TrueSlipPowerW=(Samples[I].Supported
                && Result.Tires[I].LoadN>double(TourSlip::Constants::LoadGateOnsetN)
                && !bStartHoldActive)
                ? (FMath::Abs(WheelFxN*double(WState.VSlipLonMps))+FMath::Abs(WheelFyN*double(WState.VSlipLatMps)))
                : 0.0;
            WState.SlipPowerW=float(TrueSlipPowerW);
            WState.T_flash=float(Wheel.TireFlashTempC);
            WState.T_bulk=float(Wheel.TempC);
            WState.TireWidthM=float(bGT3Profile ? Prof.TireWidthMForCorner(I) : SU7Layout.TireWidthForCorner(I));
            WState.KerbFraction=float(FMath::Clamp(PatchInfo[I].KerbFraction,0.0,1.0));
            WState.SurfaceKind=ResolveSlipSurfaceKind(
                Result.Tires[I].SurfaceKind, Result.Tires[I].Asphalt, Result.Tires[I].Wetness);
            WState.bSupported=(Samples[I].Supported && Result.Tires[I].LoadN>1.0) ? 1u : 0u;
            WState.bLocked=(!bStartHoldActive && (Wheel.bWheelLocked || Wheel.bBrakeLocked)) ? 1u : 0u;
            WState.bWheelSpinning=(!bStartHoldActive && Wheel.bWheelSpinning) ? 1u : 0u;
            WState.bDrivenWheel=(bGT3Profile ? Prof.IsDrivenWheel(I) : true) ? 1u : 0u;
            if (!bStartHoldActive)
            {
                TourSlip::ComputeNormalizedIntensities(WState);
            }
            TourSlip::MergeSubstepTelemetry(Result.SlipTelemetry.Wheel[I], WState, J == 0);
        }
        Result.SlipTelemetry.ChassisSpeedMps=float(bStartHoldActive ? 0.0 : State.V.Size2D());
        Result.SlipTelemetry.SideslipAngleRad=float(bStartHoldActive ? 0.0
            : FMath::Atan2(State.V | Right, FMath::Max(1.0, FMath::Abs(State.V | Fwd2))));
        Result.SlipTelemetry.YawRateRadS=float(bStartHoldActive ? 0.0 : State.W.Z);
        Result.SlipTelemetry.bValid=1u;
        // Physics 1.5 Direction 1: 960 Hz front-axle unsprung wheel-hop high-pass FFB (<= +/-1.4 N*m)
        // + lockup flatspot 1x phase harmonic FFB (<= +/-2.2 N*m) + per-wheel modal RMS [0..1].
        if (Vehicle && !Vehicle->bPhysicsCompat)
        {
            TourWheelModal::FStepInput ModalIn;
            ModalIn.VehicleSpeedMps=bStartHoldActive ? 0.0 : State.V.Size2D();
            const bool bUseUnsprungSignals=Vehicle->bUnsprungDynamics;
            for (int32 I=0; I<4; ++I)
            {
                ModalIn.UnsprungVzMps[I]=bUseUnsprungSignals ? Vehicle->UnsprungVz[I] : VcompAll[I];
                ModalIn.WheelLoadN[I]=(bUseUnsprungSignals && Vehicle->UnsprungInitialized[I])
                    ? Vehicle->UnsprungTireLoadN[I]
                    : Result.Tires[I].LoadN;
                ModalIn.Flatspot[I]=Vehicle->BrakeSurfaceState.Flatspot[I];
                ModalIn.WheelPhaseRad[I]=Vehicle->WheelPhaseRad[I];
                ModalIn.WheelSpeedMps[I]=bStartHoldActive ? 0.0 : Result.Tires[I].SpeedMps;
                ModalIn.bWheelSupported[I]=Samples[I].Supported;
            }
            TourWheelModal::Step(Vehicle->WheelModalState,ModalIn,H);
        }
        if (bStartHoldActive && !StartHoldYawTorque.IsNearlyZero())
        {
            Step.TorqueTire+=StartHoldYawTorque;
            Torque+=StartHoldYawTorque;
        }
        // Step 5 / Step 11B-3: physical steering kingpin/tie-rod torque FFB
        // (front TrailM + ScrubRadiusM + GT3 speed-sensitive EPS) & front-wheel
        // gyroscopic precession torque under steering rate.
        if (Vehicle && Vehicle->bSteeringActive && !Vehicle->bPhysicsCompat)
        {
            const ETourVehicleId ActiveVehicleId = bGT3Profile ? Prof.VehicleId : ETourVehicleId::Su7Ultra;
            const double SpecSteeringRatio = TourVehicleRegistry::GetVehicleSpec(ActiveVehicleId).SteeringRatio;
            TourSteering::FSteerGeometry SteerGeo;
            SteerGeo.WheelbaseM=WheelbaseM;
            SteerGeo.TrackM=bGT3Profile ? Prof.TrackM : Constants::LegacySu7SteerTrackM;
            SteerGeo.SteeringRatio=(FMath::IsFinite(SpecSteeringRatio) && SpecSteeringRatio > 1.0)
                ? SpecSteeringRatio
                : TourSteering::DefaultSteeringRatio;
            if (bUseGt3Susp)
            {
                // Physics 1.4 Pillar 2A: Full-travel 17-node kingpin trail/scrub LUT
                // + pitch-coupled effective mechanical trail clamped safely inside [8 mm, 45 mm].
                const double LutTrailM=.5*(SuspLut.EvalTrailM(0,TravelAll[0])+SuspLut.EvalTrailM(1,TravelAll[1]));
                const double FrontTireRadiusM=.5*(Prof.WheelRadiusForCorner(0)+Prof.WheelRadiusForCorner(1));
                const double RoadPitchRad=FMath::Asin(FMath::Clamp(Forward | RoadUp,
                    -Constants::AeroPitchSinClamp,Constants::AeroPitchSinClamp));
                SteerGeo.MechanicalTrailM=ComputePitchCoupledTrailM(LutTrailM,FrontTireRadiusM,RoadPitchRad);
                SteerGeo.ScrubRadiusM=.5*(SuspLut.EvalScrubM(0,TravelAll[0])+SuspLut.EvalScrubM(1,TravelAll[1]));
            }
            else
            {
                SteerGeo.MechanicalTrailM=.5*(SuspLut.TrailM[0]+SuspLut.TrailM[1]);
                SteerGeo.ScrubRadiusM=.5*(SuspLut.ScrubRadiusM[0]+SuspLut.ScrubRadiusM[1]);
            }
            TourSteering::FAxleSteerForces Axle;
            Axle.LeftFxN=Power.Wheel[0].LongitudinalN();
            Axle.LeftFyN=Power.Wheel[0].LateralN;
            Axle.LeftAlignTorqueNm=Power.Wheel[0].AlignTorqueNm;
            Axle.RightFxN=Power.Wheel[1].LongitudinalN();
            Axle.RightFyN=Power.Wheel[1].LateralN;
            Axle.RightAlignTorqueNm=Power.Wheel[1].AlignTorqueNm;
            Axle.MeanSlipAngleRad=.5*(Result.Tires[0].SlipAngleRad+Result.Tires[1].SlipAngleRad);
            const TourSteering::FEpsParams EpsParams = TourSteering::FEpsParams::ForVehicle(ActiveVehicleId);
            const auto Ffb=TourSteering::FeedbackFromFrontAxle(Axle,SteerGeo,State.V.Size2D(),EpsParams);
            double RimTorqueNm=Ffb.SteeringWheelTorqueNm;
            // Option B: lateral gravel berm plowing resistance on turned front wheels
            // (zero on dry asphalt/kerbs; resists turning sharply in deep pea gravel).
            const double FrontGravel=0.5*(PatchInfo[0].GravelFraction+PatchInfo[1].GravelFraction);
            if (FrontGravel>Constants::GravelSinkageActiveEps)
            {
                const double VGravel=State.V.Size2D();
                const double SpeedGate=FMath::SmoothStep(GravelSteerPlowSpeedFloorMps,GravelSteerPlowSpeedFullMps,VGravel);
                const double FrontLoadN=Result.Tires[0].LoadN+Result.Tires[1].LoadN;
                const double SteerSin=FMath::Sin(FMath::Clamp(Vehicle->AssistSteerRad,
                    -Constants::GravelSteerSinClampRad,Constants::GravelSteerSinClampRad));
                const double BermMomentNm=FrontGravel*SpeedGate*FrontLoadN*GravelSteerPlowArmM*SteerSin;
                const double BermRimNm=FMath::Clamp(BermMomentNm/SteerGeo.SteeringRatio,
                    -GravelSteerPlowMaxRimNm,GravelSteerPlowMaxRimNm);
                RimTorqueNm=FMath::Clamp(RimTorqueNm+BermRimNm,
                    -EpsParams.ServoTorqueLimitNm,EpsParams.ServoTorqueLimitNm);
            }
            if (bDamageActive)
            {
                const double DmgPullNm=Vehicle->DamageState.SteerTorqueBiasNm(State.V.Size2D());
                if (DmgPullNm!=0.)
                {
                    RimTorqueNm=FMath::Clamp(RimTorqueNm+DmgPullNm,
                        -EpsParams.ServoTorqueLimitNm,EpsParams.ServoTorqueLimitNm);
                }
            }
            Power.SteeringWheelTorqueNm=RimTorqueNm;
            Power.FfbNormalized=FMath::Clamp(RimTorqueNm/FMath::Max(Constants::FfbPeakTorqueFloorNm,EpsParams.FfbPeakTorqueNm),-1.,1.);
            if (FMath::Abs(Vehicle->AssistSteerRateRadS)>Constants::GyroSteerRateEpsRadS)
            {
                const double AvgFrontOmega=.5*(Power.Wheel[0].WheelOmegaRad+Power.Wheel[1].WheelOmegaRad);
                // Gyroscopic precession: tau = 2 * I_wF * (omega_spin x omega_steer) along longitudinal roll axis.
                const double FrontWheelInertia = bUseGt3Susp
                    ? TourUltra::FGt3DrivelineTable::Find(Prof.VehicleId).FrontWheelInertiaKgM2
                    : TourUltra::FSpec::WheelInertiaKgM2;
                const double GyroRollNm=FMath::Clamp(2.*FrontWheelInertia*AvgFrontOmega*Vehicle->AssistSteerRateRadS,
                    -DefaultGyroTorqueLimitNm,DefaultGyroTorqueLimitNm);
                const FVector Tgyro=Forward*GyroRollNm;
                Step.TorqueTire+=Tgyro;
                Torque+=Tgyro;
            }
        }
        // Floor/bottoming contact coupling for extreme compression/dive.
        if (Vehicle&&Vehicle->bSurfaceActive)
        {
            if (bUseGt3Floor)
            {
                // ML v2.9-3DKerb Defect B (GT3-only, 0 ULP on SU7 EV):
                // True 3D 4-corner underbody skid-rail clearance & restoring pitch+anti-roll moment.
                // Eliminates phantom mid-air floor forces from -TravelLimit clamping when inside wheels lift.
                const double HalfFloorW=0.5*FMath::Max(0.1,FloorCfg.TrackM);
                const double FloorLocalZM=FloorStaticHeightM-NominalChassisOriginHeightM;
                const double Clearance=FMath::Max(TourSurface::Constants::MinFloorClearanceM,
                    FMath::IsFinite(FloorCfg.ClearanceM) ? FloorCfg.ClearanceM : TourSurface::Constants::DefaultFloorClearanceM);
                const double CornerStiff=0.5*FMath::Max(0.0,
                    FMath::IsFinite(FloorCfg.StiffnessNPerM) ? FloorCfg.StiffnessNPerM : TourSurface::Constants::DefaultFloorStiffnessNPerM);
                const double CornerDamp=0.5*FMath::Max(0.0,
                    FMath::IsFinite(FloorCfg.DamperNsPerM) ? FloorCfg.DamperNsPerM : TourSurface::Constants::DefaultFloorDamperNsPerM);
                const double CornerMaxF=0.5*FMath::Max(0.0,
                    FMath::IsFinite(FloorCfg.MaxForceN) ? FloorCfg.MaxForceN : TourSurface::Constants::DefaultFloorMaxForceN);
                const double RoadUpZSafe=FMath::Max(0.5,RoadUp.Z);

                FVector RoadOrigin=FVector::ZeroVector;
                int32 SupportedCnt=0;
                for (int32 I=0; I<4; ++I)
                {
                    if (Samples[I].Supported && FMath::IsFinite(Samples[I].Ground.Z))
                    {
                        RoadOrigin+=Samples[I].Ground;
                        ++SupportedCnt;
                    }
                }
                const bool bAllFourGrounded=(SupportedCnt==4);
                if (SupportedCnt>0) RoadOrigin/=double(SupportedCnt);

                const double XEnds[2]={FloorFrontOverhangM,-FloorRearOverhangM};
                const double YSides[2]={-HalfFloorW,HalfFloorW};
                double SumNormalN=0.0;
                FVector Tfloor=FVector::ZeroVector;
                for (int32 EIdx=0; EIdx<2; ++EIdx)
                {
                    for (int32 SIdx=0; SIdx<2; ++SIdx)
                    {
                        const FVector CornerRel=Forward*XEnds[EIdx]+Right*YSides[SIdx]+Up*FloorLocalZM;
                        const FVector CornerWorld=State.X+CornerRel;
                        double RideHeightM=0.0;
                        if (bAllFourGrounded)
                        {
                            RideHeightM=(CornerWorld-RoadOrigin)|RoadUp;
                        }
                        else
                        {
                            double DummyBeyond=-1.0;
                            const double GroundZ=Height(CornerWorld,DummyBeyond);
                            if (!FMath::IsFinite(GroundZ) || GroundZ<Constants::NoGroundSentinelHeightM+100.0) continue;
                            RideHeightM=(CornerWorld.Z-GroundZ)*RoadUpZSafe;
                        }
                        const double Pen=Clearance-RideHeightM;
                        if (Pen<=0.0) continue;
                        const double VzCorner=(State.V+(State.W^CornerRel))|RoadUp;
                        const double RawForce=(VzCorner>0.0)
                            ? FMath::Max(0.0,CornerStiff*Pen-TourCollisionModel::FloorReboundDampRatio*CornerDamp*VzCorner)
                            : (FMath::Max(0.0,CornerStiff*Pen)+CornerDamp*FMath::Max(0.0,-VzCorner));
                        const double CornerNormalN=FMath::Clamp(RawForce,0.0,CornerMaxF);
                        if (CornerNormalN<=0.0) continue;
                        SumNormalN+=CornerNormalN;
                        Tfloor+=CornerRel^(RoadUp*CornerNormalN);
                    }
                }
                if (SumNormalN>0.0)
                {
                    const double Speed2D=FMath::Abs(State.V.Size2D());
                    const double FloorMaxF=FMath::Max(0.0,
                        FMath::IsFinite(FloorCfg.MaxForceN) ? FloorCfg.MaxForceN : TourSurface::Constants::DefaultFloorMaxForceN);
                    const double DragForceN=FMath::Clamp(
                        SumNormalN*FMath::Clamp(FloorCfg.FrictionMu,0.0,TourSurface::Constants::MaxFloorFrictionMu)
                            *FMath::Clamp(Speed2D/TourSurface::Constants::FloorDragSpeedRampMps,0.0,1.0),
                        0.0,FloorMaxF*TourSurface::Constants::FloorMaxDragMultiplier);
                    const FVector Ffloor=RoadUp*SumNormalN-State.V.GetSafeNormal2D()*DragForceN;
                    Step.Floor+=Ffloor;
                    Force+=Ffloor;
                    Step.TorqueFloor+=Tfloor;
                    Torque+=Tfloor;
                }
            }
            else
            {
                const double Pitch=FMath::Asin(FMath::Clamp(Forward | RoadUp,
                    -Constants::FloorPitchSinClamp,Constants::FloorPitchSinClamp));
                const double VzRel=State.V | RoadUp;
                const double FloorDivePitchRad=-Pitch;
                const double FloorRollRad=0.;
                // Ground-relative average ride height from suspension compression:
                // nominal 0.10 m minus mean travel (positive = compression).
                const double AvgTravel=Constants::QuarterMeanWeight*(TravelAll[0]+TravelAll[1]+TravelAll[2]+TravelAll[3]);
                const double RideProxy=FMath::Max(Constants::LegacySu7FloorMinRideM,LegacySu7AeroStaticRideHeightM-AvgTravel);
                const auto Floor=TourSurface::EvaluateFloor(RideProxy,FloorDivePitchRad,FloorRollRad,VzRel,
                    State.V.Size2D(),FloorCfg);
                if (Floor.bTouching)
                {
                    const FVector Ffloor=Up*(Floor.FrontForceN+Floor.RearForceN)
                        -State.V.GetSafeNormal2D()*Floor.DragForceN;
                    Step.Floor+=Ffloor;
                    Force+=Ffloor;
                    const FVector Tfloor=((Forward*FloorFrontOverhangM)^(Up*Floor.FrontForceN))
                        +((-Forward*FloorRearOverhangM)^(Up*Floor.RearForceN));
                    Step.TorqueFloor+=Tfloor;
                    Torque+=Tfloor;
                }
            }
        }
        Step.Applied=Force;
        Step.Torque=Torque;
        Step.Gravity=FVector(0.,0.,(bGT3Profile ? StepMassKg : Mass)*State.Gravity);
        Step.GravityN=-(bGT3Profile ? StepMassKg : Mass)*State.Gravity;
        Step.Total=Step.Applied+Step.Gravity;
        if (bStartHoldActive)
        {
            const double HoldSumFx=Step.WheelFx[0]+Step.WheelFx[1]+Step.WheelFx[2]+Step.WheelFx[3];
            Step.AppliedDriveN=0.;
            Step.BrakeN=-HoldSumFx;
            Step.RollingN=0.;
            Step.RegenN=0.;
        }
        else
        {
            Step.AppliedDriveN=Power.AppliedDriveN;
            Step.BrakeN=Power.BrakeN;
            Step.RollingN=Power.RollingN;
            Step.RegenN=Power.RegenN;
        }
        Result.Ledger.Add(Step,1./N);
        for (int32 I=0; I<4; ++I) Result.Patch[I].Add(PatchInfo[I],1./N);
        Record(J,H,State,Samples,Result);
        Result.Force+=Force/N;
        Result.Torque+=Torque/N;
        if (J+1<N) State.Advance(Force,Torque,H);
    }
}

template<typename Surface, typename Observe, typename Classify>
void SolveClassified(FBody State,const FControls& Input,TourUltra::FBattery& Battery,double Dt,int32 N,
    Surface&& Height,Observe&& Record,FResult& Result,TourUltra::FVehicleState* Vehicle,
    Classify&& ClassifySurface)
{
    SolveClassifiedFootprint(State,Input,Battery,Dt,N,Height,Record,Result,Vehicle,ClassifySurface,
        [&](const FVector& Center,const FVector& LongAxis,const FVector& LatAxis,
            double HalfLengthM,double HalfWidthM,TourContactGeometry::FFootprint& Out)
        {
            GenericFootprintQuery(Center,LongAxis,LatAxis,HalfLengthM,HalfWidthM,Height,ClassifySurface,Out);
        });
}

template<typename Surface, typename Observe>
void Solve(FBody State,const FControls& Input,TourUltra::FBattery& Battery,double Dt,int32 N,
    Surface&& Height,Observe&& Record,FResult& Result,TourUltra::FVehicleState* Vehicle)
{
    SolveClassified(State,Input,Battery,Dt,N,Height,Record,Result,Vehicle,
        [](const FPoint&){ return -1; });
}
}
