#pragma once

#include "CoreMinimal.h"
#include "InputCoreTypes.h"
#include "../Track/TourCircuitSurvey.h"
#include "../Vehicle/TourVehicleTypes.h"

struct FTourLookInput
{
    enum class EGlance : uint8 { None, Left, Right, Rear };
    EGlance Glance=EGlance::None;
    FVector2D MouseDelta=FVector2D::ZeroVector;
    FVector2D Stick=FVector2D::ZeroVector;
    bool bDragging=false;
};

// All offsets are relative to the level heading of the car, in cm and degrees.
// Actor origin sits 50.0 cm above the road plane (Z_road = -50.0 cm, Z_gnd = Z_actor + 50.0 cm).
struct FTourChaseCamera
{
    enum class EView : uint8 { Close, Far, Hood, Roof, Onboard, Bumper };

    static constexpr bool IsMountedView(EView InView)
    {
        return InView == EView::Hood || InView == EView::Roof
            || InView == EView::Onboard || InView == EView::Bumper;
    }
    bool IsMountedView() const { return IsMountedView(View); }

    // Per-vehicle geometry and GT7/ACC chase & cowl camera rig (actor-local cm).
    struct FVehicleRig
    {
        ETourVehicleId VehicleId=ETourVehicleId::Su7Ultra;
        // Close Chase default arm behind vehicle CG and height above actor origin (cm).
        double CloseArmCm=550.0;                 // cm (5.50 m behind CG; 5.32 m at 240 km/h)
        double CloseHeightCm=178.0;              // cm (Z_gnd = 2.28 m; +0.81 m over roof)
        double CloseSpeedPullInCm=18.0;          // cm subtle speed-based pull-in at SpeedRefKph
        double CloseSpeedLiftCm=4.0;             // cm subtle speed-based lift at SpeedRefKph
        // Far Chase arm behind vehicle CG and height above actor origin (cm).
        double FarArmCm=665.0;                   // cm (6.65 m behind CG; 6.45 m at 240 km/h)
        double FarHeightCm=212.0;                // cm (Z_gnd = 2.62 m; +34 cm over Close)
        double FarSpeedPullInCm=20.0;            // cm
        double FarSpeedLiftCm=5.0;               // cm
        // Authentic cowl-mounted Hood camera coordinates (actor-local cm, Z_gnd = HoodZCm + 50).
        double HoodXCm=86.0;                     // cm ahead of CG
        double HoodZCm=79.0;                     // cm (Z_gnd = 1.29 m on SU7)
        double HoodRearSightlineLiftCm=95.0;     // cm lift on aft glance so sightline clears roof/lidar
        // Visuals 3.2B: GT3 Broadcast/Onboard camera rigs (actor-local cm, calibrated to exact SM_*_Shell bounds).
        double RoofXCm=-14.0;                    // cm, FIA GT3 Roof-Pod / T-Cam mount above roofline
        double RoofZCm=110.0;                    // cm (Z_gnd = RoofZCm + 50)
        double OnboardXCm=32.0;                  // cm, Roll-Cage Onboard mount behind windscreen header
        double OnboardYCm=14.0;                  // cm, passenger-side FIA roll-cage broadcast shoulder offset
        double OnboardZCm=76.0;                  // cm, clear windscreen sightline over cowl & wiper arc
        double BumperXCm=250.0;                  // cm, ahead of front splitter/nose (zero bodywork occlusion)
        double BumperZCm=-16.0;                  // cm (~34 cm above asphalt road plane)
        // Authoritative framing anchor points (actor-local cm): lowest visible rear diffuser/bumper
        // bottom (keeps car cleanly above the 768x126 bottom HUD) and highest roof/wing silhouettes.
        double RearBumperXCm=-250.0;             // cm
        double RearBumperZCm=-39.1;              // cm (10.9 cm above ground)
        double RoofTopXCm=-20.0;                 // cm
        double RoofTopZCm=96.7;                  // cm (146.7 cm above ground)
        double WingTopXCm=-215.0;                // cm
        double WingTopZCm=70.0;                  // cm (120.0 cm above ground)

        double MaxTopGroundZCm() const { return FMath::Max(RoofTopZCm, WingTopZCm) + 50.0; }
        double HoodGroundZCm() const { return HoodZCm + 50.0; }

        // Named SU7 Ultra chase-camera calibration constants (actor-local cm; Item 234).
        // SU7 Ultra rear overhang sits at RearBumperXCm = -250.0 cm (51.2 cm longer aft than Huracan GT3
        // at -198.8 cm and 44.9 cm longer than 992 GT3 R at -205.1 cm) and roofline at 146.7 cm gnd
        // (+26.7 cm taller than Huracan / +22.1 cm taller than 992). Pulling Close/Far arms back by
        // +62/+55 cm and lifting +6/+8 cm matches GT3 bumper-to-lens gap, pitch (~-13.64 deg),
        // horizon (~21.9%), car vertical height (~45.0%), and >= 8.0 deg over-roof sightline 1:1.
        static constexpr double Su7CloseArmCm=640.0;    // cm behind CG (3.90 m bumper gap @ 0 km/h -> 3.80 m @ 240 km/h)
        static constexpr double Su7CloseHeightCm=186.0; // cm above actor origin (Z_gnd = 2.36 m; +0.893 m over 1.467 m roof -> 8.20 deg over-roof)
        static constexpr double Su7FarArmCm=730.0;      // cm behind CG (4.80 m bumper gap @ 0 km/h -> 4.66 m @ 240 km/h)
        static constexpr double Su7FarHeightCm=224.0;   // cm above actor origin (Z_gnd = 2.74 m; +0.38 m over Close -> 10.16 deg over-roof)

        static FVehicleRig Su7Ultra()
        {
            FVehicleRig R;
            R.VehicleId=ETourVehicleId::Su7Ultra;
            R.CloseArmCm=Su7CloseArmCm;
            R.CloseHeightCm=Su7CloseHeightCm;
            R.CloseSpeedPullInCm=10.0;
            R.CloseSpeedLiftCm=4.0;
            R.FarArmCm=Su7FarArmCm;
            R.FarHeightCm=Su7FarHeightCm;
            R.FarSpeedPullInCm=14.0;
            R.FarSpeedLiftCm=5.0;
            R.HoodXCm=86.0;
            R.HoodZCm=79.0;                      // Z_gnd = 1.29 m
            R.HoodRearSightlineLiftCm=95.0;
            R.RoofXCm=-14.0;
            R.RoofZCm=110.0;                     // Z_gnd = 1.60 m (+13 cm above roof)
            R.OnboardXCm=32.0;
            R.OnboardYCm=14.0;
            R.OnboardZCm=76.0;
            R.BumperXCm=250.0;                   // 6 cm ahead of front nose
            R.BumperZCm=-16.0;                   // Z_gnd = 0.34 m
            R.RearBumperXCm=-250.0;              // SM_Sable_Shell Min.X
            R.RearBumperZCm=-39.1;               // SM_Sable_Shell Min.Z
            R.RoofTopXCm=-20.0;
            R.RoofTopZCm=96.7;                   // SM_Sable_Shell Max.Z (146.7 cm gnd)
            R.WingTopXCm=-215.0;
            R.WingTopZCm=70.0;                   // Fixed rear carbon wing top (~120 cm gnd)
            return R;
        }

        static FVehicleRig HuracanGt3()
        {
            FVehicleRig R;
            R.VehicleId=ETourVehicleId::HuracanGt3;
            R.CloseArmCm=545.0;                  // 5.45 m @ 0 km/h -> 5.35 m @ 240 km/h
            R.CloseHeightCm=152.0;               // Z_gnd = 2.02 m (+0.82 m over 1.20 m roof/wing -> 8.6 deg over-top)
            R.CloseSpeedPullInCm=10.0;
            R.CloseSpeedLiftCm=4.0;
            R.FarArmCm=645.0;
            R.FarHeightCm=188.0;                 // Z_gnd = 2.38 m (+36 cm over Close)
            R.FarSpeedPullInCm=14.0;
            R.FarSpeedLiftCm=5.0;
            R.HoodXCm=92.0;
            R.HoodZCm=60.0;                      // Z_gnd = 1.10 m
            R.HoodRearSightlineLiftCm=22.0;
            R.RoofXCm=12.0;
            R.RoofZCm=82.0;                      // Z_gnd = 1.32 m (+14 cm FIA T-Cam pod over roof)
            R.OnboardXCm=72.0;
            R.OnboardYCm=14.0;
            R.OnboardZCm=43.0;                   // behind windscreen header (80.9, 56.7), clear view over wiper arc
            R.BumperXCm=275.0;                   // 6 cm ahead of SM_GT3_Shell Max.X (+269.2 cm)
            R.BumperZCm=-18.0;                   // Z_gnd = 0.32 m
            R.RearBumperXCm=-198.8;              // SM_GT3_Shell Min.X
            R.RearBumperZCm=-44.2;               // SM_GT3_Shell Min.Z + 1.11 cm static shell lift
            R.RoofTopXCm=10.0;
            R.RoofTopZCm=68.1;                   // 118.1 cm gnd incl. +1.11 cm static shell lift
            R.WingTopXCm=-192.0;
            R.WingTopZCm=70.0;                   // Rear wing top (~120 cm gnd)
            return R;
        }

        static FVehicleRig Porsche992Gt3R()
        {
            FVehicleRig R;
            R.VehicleId=ETourVehicleId::Porsche992Gt3R;
            R.CloseArmCm=555.0;                  // 5.55 m @ 0 km/h -> 5.45 m @ 240 km/h
            R.CloseHeightCm=158.0;               // Z_gnd = 2.08 m (+0.83 m over 1.246 m swan-neck wing -> 8.55 deg over-top)
            R.CloseSpeedPullInCm=10.0;
            R.CloseSpeedLiftCm=4.0;
            R.FarArmCm=655.0;
            R.FarHeightCm=194.0;                 // Z_gnd = 2.44 m (+36 cm over Close)
            R.FarSpeedPullInCm=14.0;
            R.FarSpeedLiftCm=5.0;
            R.HoodXCm=88.0;
            R.HoodZCm=62.0;                      // Z_gnd = 1.12 m
            R.HoodRearSightlineLiftCm=26.0;
            R.RoofXCm=18.0;
            R.RoofZCm=86.0;                      // Z_gnd = 1.36 m (+14 cm FIA T-Cam pod over roof)
            R.OnboardXCm=42.0;
            R.OnboardYCm=14.0;
            R.OnboardZCm=51.0;                   // behind windscreen header (50.1, 65.5), clear view over wiper arc
            R.BumperXCm=268.0;                   // 6 cm ahead of SM_Porsche992GT3R_Shell Max.X (+261.8 cm)
            R.BumperZCm=-18.0;                   // Z_gnd = 0.32 m
            R.RearBumperXCm=-205.1;              // SM_Porsche992GT3R_Shell body diffuser rear
            R.RearBumperZCm=-45.0;               // SM_Porsche992GT3R_Shell Min.Z (4.97 cm gnd)
            R.RoofTopXCm=20.0;
            R.RoofTopZCm=71.6;                   // 121.6 cm gnd roofline
            R.WingTopXCm=-210.0;
            R.WingTopZCm=74.6;                   // 124.6 cm gnd swan-neck rear wing top
            return R;
        }

        static FVehicleRig MercedesAmgGt3Evo()
        {
            // Calibrated to exact SM_MercedesAmgGT3Evo_Shell UE bounds:
            // X=[-237.37, +225.71] cm, Z=[-42.40, +76.35] cm (126.35 cm gnd top).
            // Matches Huracan/992 framing parity: horizon ~22.7%, car height ~43.5%, over-top 8.58 deg.
            FVehicleRig R;
            R.VehicleId=ETourVehicleId::MercedesAmgGt3Evo;
            R.CloseArmCm=590.0;                  // 3.53 m bumper gap @ 0 km/h
            R.CloseHeightCm=158.0;               // Z_gnd = 2.08 m (+0.82 m over 1.26 m roof/wing -> 8.58 deg over-top)
            R.CloseSpeedPullInCm=10.0;
            R.CloseSpeedLiftCm=4.0;
            R.FarArmCm=690.0;
            R.FarHeightCm=194.0;                 // Z_gnd = 2.44 m (+36 cm over Close)
            R.FarSpeedPullInCm=14.0;
            R.FarSpeedLiftCm=5.0;
            R.HoodXCm=78.0;
            R.HoodZCm=60.0;                      // Z_gnd = 1.10 m (GT3 cowl parity)
            R.HoodRearSightlineLiftCm=28.0;
            R.RoofXCm=-12.0;
            R.RoofZCm=86.0;                      // Z_gnd = 1.36 m (+14 cm FIA T-Cam pod over roof)
            R.OnboardXCm=-16.0;
            R.OnboardYCm=14.0;
            R.OnboardZCm=52.0;                   // behind windscreen header (-9.6, 66.3), clear view over wiper arc
            R.BumperXCm=232.0;                   // 6 cm ahead of SM_MercedesAmgGT3Evo_Shell Max.X (+225.7 cm)
            R.BumperZCm=-18.0;                   // Z_gnd = 0.32 m
            R.RearBumperXCm=-237.4;              // SM_MercedesAmgGT3Evo_Shell Min.X
            R.RearBumperZCm=-42.4;               // SM_MercedesAmgGT3Evo_Shell Min.Z (7.60 cm gnd)
            R.RoofTopXCm=-20.0;
            R.RoofTopZCm=72.0;                   // 122.0 cm gnd roofline
            R.WingTopXCm=-235.0;
            R.WingTopZCm=76.4;                   // 126.4 cm gnd rear wing top
            return R;
        }

        static FVehicleRig BmwM4Gt3()
        {
            // Calibrated to exact SM_BmwM4GT3_Shell UE bounds:
            // X=[-266.93, +237.03] cm, Z=[-42.43, +95.49] cm (145.49 cm gnd swan-neck wing top).
            // Matches Huracan/992 framing parity: horizon ~22.0%, car height ~44.2%, over-top 8.80 deg.
            FVehicleRig R;
            R.VehicleId=ETourVehicleId::BmwM4Gt3;
            R.CloseArmCm=638.0;                  // 3.71 m bumper gap @ 0 km/h -> 3.61 m @ 240 km/h (CG arm <= 6.4 m)
            R.CloseHeightCm=178.0;               // Z_gnd = 2.28 m (+0.83 m over 1.45 m wing -> 8.80 deg over-top)
            R.CloseSpeedPullInCm=10.0;
            R.CloseSpeedLiftCm=4.0;
            R.FarArmCm=738.0;
            R.FarHeightCm=214.0;                 // Z_gnd = 2.64 m (+36 cm over Close)
            R.FarSpeedPullInCm=14.0;
            R.FarSpeedLiftCm=5.0;
            R.HoodXCm=82.0;
            R.HoodZCm=60.0;                      // Z_gnd = 1.10 m (GT3 cowl parity)
            R.HoodRearSightlineLiftCm=40.0;
            R.RoofXCm=-18.0;
            R.RoofZCm=98.0;                      // Z_gnd = 1.48 m (+14 cm FIA T-Cam pod over roof)
            R.OnboardXCm=8.0;
            R.OnboardYCm=14.0;
            R.OnboardZCm=64.0;                   // behind windscreen header (16.5, 79.7), clear view over wiper arc
            R.BumperXCm=243.0;                   // 6 cm ahead of SM_BmwM4GT3_Shell Max.X (+237.0 cm)
            R.BumperZCm=-18.0;                   // Z_gnd = 0.32 m
            R.RearBumperXCm=-266.9;              // SM_BmwM4GT3_Shell Min.X
            R.RearBumperZCm=-42.4;               // SM_BmwM4GT3_Shell Min.Z (7.57 cm gnd)
            R.RoofTopXCm=-30.0;
            R.RoofTopZCm=84.0;                   // 134.0 cm gnd roofline
            R.WingTopXCm=-262.0;
            R.WingTopZCm=95.5;                   // 145.5 cm gnd swan-neck wing top
            return R;
        }

        static FVehicleRig McLaren720SGt3()
        {
            // Calibrated to exact SM_McLaren720SGT3_Shell UE bounds:
            // X=[-202.14, +269.17] cm, Z=[-42.77, +67.63] cm (117.63 cm gnd top).
            // Matches Huracan/992 framing parity: horizon ~22.0%, car height ~43.1%, over-top 9.13 deg.
            FVehicleRig R;
            R.VehicleId=ETourVehicleId::McLaren720SGt3;
            R.CloseArmCm=540.0;                  // 3.38 m bumper gap @ 0 km/h
            R.CloseHeightCm=152.0;               // Z_gnd = 2.02 m (+0.84 m over 1.18 m wing -> 9.13 deg over-top)
            R.CloseSpeedPullInCm=10.0;
            R.CloseSpeedLiftCm=4.0;
            R.FarArmCm=640.0;
            R.FarHeightCm=188.0;                 // Z_gnd = 2.38 m (+36 cm over Close)
            R.FarSpeedPullInCm=14.0;
            R.FarSpeedLiftCm=5.0;
            R.HoodXCm=90.0;
            R.HoodZCm=60.0;                      // Z_gnd = 1.10 m (GT3 cowl parity)
            R.HoodRearSightlineLiftCm=22.0;
            R.RoofXCm=16.0;
            R.RoofZCm=76.0;                      // Z_gnd = 1.26 m (+14 cm FIA T-Cam pod over roof)
            R.OnboardXCm=64.0;
            R.OnboardYCm=14.0;
            R.OnboardZCm=45.0;                   // behind windscreen header (71.8, 59.5), clear view over wiper arc
            R.BumperXCm=275.0;                   // 6 cm ahead of SM_McLaren720SGT3_Shell Max.X (+269.2 cm)
            R.BumperZCm=-18.0;                   // Z_gnd = 0.32 m
            R.RearBumperXCm=-202.1;              // SM_McLaren720SGT3_Shell Min.X
            R.RearBumperZCm=-42.8;               // SM_McLaren720SGT3_Shell Min.Z (7.23 cm gnd)
            R.RoofTopXCm=20.0;
            R.RoofTopZCm=62.0;                   // 112.0 cm gnd teardrop roof
            R.WingTopXCm=-200.0;
            R.WingTopZCm=67.6;                   // 117.6 cm gnd rear wing top
            return R;
        }

        static FVehicleRig ForVehicle(ETourVehicleId Id)
        {
            switch (Id)
            {
            case ETourVehicleId::HuracanGt3:        return HuracanGt3();
            case ETourVehicleId::Porsche992Gt3R:    return Porsche992Gt3R();
            case ETourVehicleId::MercedesAmgGt3Evo: return MercedesAmgGt3Evo();
            case ETourVehicleId::BmwM4Gt3:          return BmwM4Gt3();
            case ETourVehicleId::McLaren720SGt3:    return McLaren720SGt3();
            case ETourVehicleId::Su7Ultra:
            default:                                return Su7Ultra();
            }
        }
    };

    // Per-frame external context supplied by ATourDriver (Settings offsets + 3D track grade + finish choreography).
    struct FContext
    {
        double HeightOffsetCm=0.0;               // cm, Settings.HeightOffsetCm applied BEFORE bumper-anchor pitch
        double FovOffsetDeg=0.0;                 // deg, Settings.FovOffsetDeg applied BEFORE bumper-anchor pitch
        double RoadGrade=0.0;                    // dimensionless dZ/dS along car heading (+uphill, -downhill)
        // Post-finish cinematic glory sweep (strictly 0.0 during Racing -> bit-identical normal driving camera).
        double FinishSweepAlpha=0.0;             // [0..1] normalized sweep weight
        double FinishOrbitDeg=0.0;               // deg 3/4 rear-quarter glory orbit (+38 deg + ~5 deg/s drift)
        double FinishExtraArmCm=190.0;           // cm spring pull-back distance
        double FinishExtraHeightCm=55.0;         // cm elevation lift
        double FinishTargetFovDeg=62.0;          // deg telephoto broadcast compression FOV
    };

    // Named physical and camera-rig tuning constants (units + rationale).
    struct FTuning
    {
        // [Rationale] Critically damped spring natural frequency for longitudinal
        // surge G (rad/s). 19 rad/s (tau ~ 53 ms) keeps braking/accel pitch crisp
        // without amplifying 1-tick finite-difference velocity noise.
        double SurgeFreqRadS=19.0;               // rad/s
        // [Rationale] Critically damped spring natural frequencies for lateral G
        // sway and yaw-rate chase lag (rad/s). Matched at 22 rad/s (tau ~ 45 ms,
        // 90% settle in ~177 ms) so boom orbit and camera aim decay in exact phase
        // with zero rubber-band swing-back after steering release.
        double LateralFreqRadS=22.0;             // rad/s
        double YawLagFreqRadS=22.0;              // rad/s
        // [Rationale] G-sensor clamps (g) matched to the GT3 slick braking and
        // cornering envelope without saturating HUD or camera motion.
        double MinLongitudinalG=-1.4;            // g
        double MaxLongitudinalG=1.0;             // g
        double MaxLateralG=1.4;                  // g
        // [Rationale] Yaw-rate heading lag gain (s = deg / (deg/s)) and clamp (deg).
        double YawLagGainSec=0.065;              // s (deg per deg/s)
        double YawLagMaxDeg=2.5;                 // deg
        // [Rationale] Lateral-G boom orbit swing (deg/g), counter-aim lead (deg/g), and
        // Visuals 3.2B subtle physics-grounded look-to-apex yaw anticipation (matched 22 rad/s
        // critically damped spring -> zero overshoot, zero phase drift, 0.0 when stationary).
        double OrbitLateralDegPerG=0.85;         // deg/g
        double AimLateralLeadDegPerG=0.48;       // deg/g
        double LookToApexGainSec=0.015;          // s (deg per deg/s yaw rate into corner apex, chase views)
        double LookToApexMaxDeg=0.30;            // deg (keeps total chase CarShiftDeg < 0.98 deg, 0 phase drift)
        double MountedLookToApexGainSec=0.032;   // s (subtle apex anticipation for Hood/Roof/Onboard/Bumper)
        double MountedLookToApexMaxDeg=1.60;     // deg
        // [Rationale] Subtle chase-camera horizon bank into the corner (deg/g).
        double AimRollDegPerG=0.35;              // deg/g
        // [Rationale] Hood/mounted-camera yaw lag share (dimensionless), roll bank (deg/g),
        // and Visuals 3.2B decoupled high-frequency Hood micro-vibration (0 when stationary).
        double HoodYawLagScale=0.10;             // dimensionless
        double HoodAimRollDegPerG=0.30;          // deg/g
        double HoodMicroVibFreq1Hz=19.0;         // Hz, primary chassis/cowl road-texture micro-tremor
        double HoodMicroVibFreq2Hz=31.0;         // Hz, incommensurate secondary micro-tremor harmonic
        double HoodMicroVibMaxZCm=0.42;          // cm, decoupled vertical Hood micro-vibration ceiling
        double HoodMicroVibMaxPitchDeg=0.14;     // deg, subtle road-surface micro-pitch texture
        double HoodMicroVibMaxRollDeg=0.10;      // deg, subtle road-surface micro-roll texture
        // [Rationale] Longitudinal boom stretch/lift (cm/g) and pitch cue (deg/g),
        // scaled proportionally for the tight ~5.1-5.5 m GT7/ACC chase arm so hard
        // -1.4 g braking stays crisp with zero bumper/wing clipping or HUD overlap.
        double BoomSurgeStretchCmPerG=22.0;      // cm/g
        double BoomSurgeLiftCmPerG=4.5;          // cm/g
        double AimSurgePitchDegPerG=0.25;        // deg/g
        // [Rationale] Minimum clearance behind the rear bumper (cm) enforced under
        // peak braking surge so the lens can never clip the rear wing or diffuser.
        double MinArmBehindBumperCm=220.0;       // cm
        // [Rationale] Speed-normalization spring (rad/s), reference speed (km/h)
        // for FOV widening and boom pull-in, and low-speed yaw-lag fade-in (km/h).
        double SpeedFreqRadS=7.0;                // rad/s
        double SpeedRefKph=240.0;                // km/h
        double MovingBlendEndKph=35.0;           // km/h
        // [Rationale] Kerb rumble spring frequency (rad/s).
        double RumbleFreqRadS=40.0;              // rad/s
        // [Rationale] GT7/ACC horizontal FOV envelope (deg) at 16:9 reference aspect.
        // Close/Far chase widen 75 -> 78 deg with speed; Hood widens 66 -> 74 deg.
        double CloseFovBaseDeg=75.0;             // deg HFOV @ 0 km/h
        double CloseFovSpeedAddDeg=3.0;          // deg HFOV @ SpeedRefKph -> 78 deg
        double FarFovBaseDeg=75.0;               // deg HFOV @ 0 km/h
        double FarFovSpeedAddDeg=3.0;            // deg HFOV @ SpeedRefKph -> 78 deg
        double HoodFovBaseDeg=66.0;              // deg HFOV @ 0 km/h
        double HoodFovSpeedAddDeg=8.0;           // deg HFOV @ SpeedRefKph -> 74 deg
        double HoodPitchDeg=-2.5;                // deg static cowl pitch
        double RoofFovBaseDeg=70.0;              // deg HFOV @ 0 km/h (FIA GT3 T-Cam broadcast framing)
        double RoofFovSpeedAddDeg=6.0;           // deg HFOV @ SpeedRefKph -> 76 deg
        double RoofPitchDeg=-4.5;                // deg static roof-pod downward pitch over hood
        double OnboardFovBaseDeg=64.0;           // deg HFOV @ 0 km/h (Roll-Cage Onboard framing through windscreen)
        double OnboardFovSpeedAddDeg=6.0;        // deg HFOV @ SpeedRefKph -> 70 deg
        double OnboardPitchDeg=-1.8;             // deg static roll-cage pitch over dash/wiper
        double BumperFovBaseDeg=72.0;            // deg HFOV @ 0 km/h (low visceral nose/splitter speed view)
        double BumperFovSpeedAddDeg=8.0;         // deg HFOV @ SpeedRefKph -> 80 deg
        double BumperPitchDeg=-0.8;              // deg static bumper level pitch
        // [Rationale] Reference aspect ratio used by UE AspectRatio_MaintainYFOV
        // (UCameraComponent default 16:9) to derive exact VFOV from HFOV.
        double ReferenceAspectRatio=16.0/9.0;    // dimensionless
        // [Rationale] Target screen vertical fraction (0=top, 1=bottom) for the
        // rear bumper/diffuser bottom. Bottom HUD top edge is y = 927/1080 = 85.83%.
        // Close 0.840 -> 907 px (+20 px above HUD); Far 0.834 -> 901 px (+26 px above HUD).
        double CloseBumperAnchorScreenY=0.840;   // fraction of screen height
        double FarBumperAnchorScreenY=0.834;     // fraction of screen height
        // [Rationale] Critically-damped 70% road-slope pitch follower (4.0 rad/s)
        // clamped at +/-14 deg raw grade angle so Spa Eau Rouge (+16.8% = +9.54 deg)
        // opens crest visibility without kerb impulses jolting the horizon.
        double SlopeFollowGain=0.70;             // dimensionless (70% grade follow)
        double SlopeFreqRadS=4.0;                // rad/s critically damped
        double SlopeMaxRoadPitchDeg=14.0;        // deg raw road grade angle clamp

        // Pre-audit (commit 8670cdf) loose chase-cam rig constants for BEFORE/AFTER regression tests.
        static FTuning Legacy()
        {
            FTuning T;
            T.SurgeFreqRadS=19.0;
            T.LateralFreqRadS=16.0;
            T.YawLagFreqRadS=13.0;
            T.YawLagGainSec=0.19;
            T.YawLagMaxDeg=7.0;
            T.OrbitLateralDegPerG=2.6;
            T.AimLateralLeadDegPerG=2.4;
            T.LookToApexGainSec=0.0;
            T.LookToApexMaxDeg=0.0;
            T.MountedLookToApexGainSec=0.0;
            T.MountedLookToApexMaxDeg=0.0;
            T.AimRollDegPerG=0.95;
            T.HoodYawLagScale=0.12;
            T.HoodAimRollDegPerG=0.45;
            return T;
        }
    };

    EView View=EView::Close;
    FTuning Tuning;
    FVehicleRig VehicleRig=FVehicleRig::Su7Ultra();
    FVector Offset=FVector(-FVehicleRig::Su7CloseArmCm,0.,FVehicleRig::Su7CloseHeightCm);
    FRotator Aim=FRotator(-13.64,0.,0.);
    double Fov=75.;
    FRotator BodyLean=FRotator::ZeroRotator;
    double BodyHeave=0.;
    double LongitudinalG=0., LateralG=0.;
    double SlopePitchDeg=0.;
    double LookToApexYawDeg=0.;
    double HoodMicroVibrationZCm=0.;
    double AppliedHeightOffsetCm=0.;
    double AppliedFovOffsetDeg=0.;
    EView AppliedView=EView::Close;
    bool bHasUpdated=false;
    bool bGlanceCut=false;

    void SetVehicle(ETourVehicleId InVehicleId);
    void CycleView();
    void Reset();
    // In-game camera view cycle key bindings (keyboard V + Xbox View / PS Share / Switch Minus).
    static bool IsCycleViewKey(const FKey& Key)
    {
        return Key==EKeys::V || Key==EKeys::Gamepad_Special_Left;
    }
    static bool ShouldCycleViewOnInput(bool bMenuBlocking, bool bInspect, bool bSessionActive,
        bool bKeyboardCyclePressed, bool bGamepadCyclePressed)
    {
        return !bMenuBlocking && !bInspect && bSessionActive
            && (bKeyboardCyclePressed || bGamepadCyclePressed);
    }
    bool IsOrbiting() const
    {
        return !IsMountedView(View) && (LastGlance!=FTourLookInput::EGlance::None ||
                                    LookYaw.Value!=0. || LookPitch.Value!=0.);
    }
    bool IsFinishSweepActive() const { return LastFinishSweepAlpha > 1.e-4; }
    void Update(double Dt, const FVector& VelocityMps, double Heading, double YawRateDeg, double Kerb,
                const FTourLookInput& Look={}, const FContext& Context={});
    // Recomputes pose immediately for live Settings preview (even while paused) without advancing springs.
    void ReapplySettingsOffsets(double HeightOffsetCm, double FovOffsetDeg);

    // Exact perspective-projection & framing audit helpers (16:9 MaintainYFOV convention).
    static double VerticalFovDeg(double HorizontalFovDeg, double AspectRatio=16.0/9.0);
    static double ProjectLocalPointScreenY(const FVector& CamOffsetCm, double AimPitchDeg,
        double HorizontalFovDeg, const FVector& PointLocalCm, double AspectRatio=16.0/9.0);
    double ComputeOverTopElevationDeg() const;
    double ComputeBumperScreenY() const;
    double ComputeHorizonScreenY() const;
    double ComputeTopSilhouetteScreenY() const;
    double ComputeForwardTrackBand() const;

    static double KerbAt(double Station, double SignedOffset, double HalfWidth);
    static double KerbAt(const TourCircuit::FTourCircuitSurvey& Survey, double Station, double SignedOffset, double HalfWidth);

    // [Real/Tuned] Wave 0 3D crossover underpass bridge soffit camera clearance constants (cm / m).
    static constexpr double UnderpassSoffitMarginCm  = 45.0; // [Tuned] cm, vertical clearance below overpass soffit
    static constexpr double UnderpassApproachMarginM = 30.0; // [Tuned] m, longitudinal corridor margin around underpass

    // [Tuned] Wave 2B collision shock oscillator, horizon knock, chassis shudder & safety guard constants.
    static constexpr double CollisionShockMinDeltaVMps              = 0.45;   // [Tuned] m/s, minimum |LocalDeltaVMps| threshold to trigger shock
    static constexpr double CollisionShockSmoothMinMps              = 0.50;   // [Tuned] m/s, lower SmoothStep edge for directional punch & knock scaling
    static constexpr double CollisionShockSmoothMaxMps              = 14.0;   // [Tuned] m/s, upper SmoothStep edge (full-scale severe impact)
    static constexpr double CollisionShockAngleOnsetMaxMps          = 1.50;   // [Tuned] m/s, SmoothStep onset ramp for horizon knock & shudder above threshold
    static constexpr double CollisionShockOmegaNRadS                = 28.0;   // [Tuned] rad/s, natural frequency of unclamped 2nd-order shock oscillator
    static constexpr double CollisionShockZeta                      = 0.72;   // [Tuned] dimensionless, damping ratio of 2nd-order shock oscillator
    static constexpr double CollisionShockMaxPunchCm                = 14.0;   // [Tuned] cm, maximum directional translational boom punch magnitude
    static constexpr double CollisionShockVerticalPunchScale        = 0.35;   // [Tuned] dimensionless, vertical-axis attenuation for translational shock punch
    static constexpr double CollisionShockMinAngleDeg               = 0.60;   // [Tuned] deg, baseline horizon roll/pitch knock angle at light-moderate impacts
    static constexpr double CollisionShockMaxAngleDeg               = 3.20;   // [Tuned] deg, maximum horizon roll/pitch knock angle at heavy impacts
    static constexpr double CollisionShockCornerRollBias            = 0.25;   // [Tuned] dimensionless, lateral contact side-sign bias for glancing corner hits
    static constexpr double CollisionShockShudderFreq1Hz            = 22.0;   // [Tuned] Hz, primary high-frequency chassis shudder sine frequency
    static constexpr double CollisionShockShudderFreq2Hz            = 37.0;   // [Tuned] Hz, secondary incommensurate chassis shudder sine frequency
    static constexpr double CollisionShockShudderWeight1            = 0.62;   // [Tuned] dimensionless, primary shudder harmonic weight (Weight1 + Weight2 = 1.0)
    static constexpr double CollisionShockShudderWeight2            = 0.38;   // [Tuned] dimensionless, secondary shudder harmonic weight
    static constexpr double CollisionShockShudderTauS               = 0.16;   // [Tuned] s, exponential decay time constant of chassis shudder
    static constexpr double CollisionShockShudderFadeStartS         = 0.30;   // [Tuned] s, smooth C1 tail fade start so shudder settles cleanly to 0.0
    static constexpr double CollisionShockShudderDurationS          = 0.46;   // [Tuned] s, smooth C1 tail fade completion (~0.4 s shudder window; zero jitter after)
    static constexpr double CollisionShockShudderMinCm              = 0.30;   // [Tuned] cm, minimum chassis shudder amplitude on light impacts
    static constexpr double CollisionShockShudderMaxCm              = 1.80;   // [Tuned] cm, maximum chassis shudder amplitude on heavy impacts
    static constexpr double CollisionShockSettleEpsilonPosCm        = 1.0e-3; // [Tuned] cm, translational oscillator auto-zero sleep threshold
    static constexpr double CollisionShockSettleEpsilonVelCmS       = 1.0e-2; // [Tuned] cm/s, translational oscillator velocity sleep threshold
    static constexpr double CollisionShockSettleEpsilonAngleDeg     = 1.0e-3; // [Tuned] deg, angular oscillator auto-zero sleep threshold
    static constexpr double CollisionShockSettleEpsilonAngleRateDegS= 1.0e-2; // [Tuned] deg/s, angular oscillator rate sleep threshold
    static constexpr double CollisionShockMaxBumperScreenY          = 0.854;  // [Tuned] screen-height fraction, keeps rear bumper above 768x126 HUD (927/1080 = 0.8583)
    static constexpr double CollisionShockHoodPunchScale            = 0.25;   // [Tuned] dimensionless, Hood Cam translational punch scale (<= 3.5 cm)
    static constexpr double CollisionShockHoodShudderScale          = 0.35;   // [Tuned] dimensionless, Hood Cam chassis shudder scale (<= 0.63 cm)
    static constexpr double CollisionShockHoodAngleScale            = 0.60;   // [Tuned] dimensionless, Hood Cam horizon knock scale (<= 1.92 deg)
    static constexpr double CollisionShockHoodMaxDownCm             = 1.0;    // [Tuned] cm, Hood Cam downward shock clamp preventing hood mesh clipping

    // Active applied collision shock telemetry (strictly zero during clean driving).
    FVector ShockOffsetCm=FVector::ZeroVector;
    double ShockPitchDeg=0.0;
    double ShockRollDeg=0.0;

    // Triggers an unclamped 2nd-order directional impact punch, horizon knock, and dual-sine
    // chassis shudder from a chassis-local collision delta-V (m/s) and lateral impact side sign
    // (-1 = left, +1 = right, 0 = centered). Ignores impacts with |LocalDeltaVMps| < 0.45 m/s.
    void NotifyCollision(const FVector& LocalDeltaVMps, double LateralSideSign=0.0);
    void ResetCollisionShock();
    bool IsCollisionShockActive() const { return bCollisionShockActive; }

    // Pure zero-raycast ceiling clamp protecting chase & free-orbit cameras inside a Figure-8 underpass.
    // Clamps InOutCamPosCm.Z <= OverpassSoffitZCm - UnderpassSoffitMarginCm when Crossover.bActive,
    // the car is near the underpass corridor, and camera XY lies inside Crossover.AabbCm.
    static bool ClampBridgeSoffitCeiling(
        const TourCircuit::FCrossoverZone& Crossover,
        double CarStationM,
        FVector& InOutCamPosCm)
    {
        if (!Crossover.bActive || !Crossover.AabbCm.bIsValid)
        {
            return false;
        }
        const double StartM = Crossover.UnderpassStartM - UnderpassApproachMarginM;
        const double EndM = Crossover.UnderpassEndM + UnderpassApproachMarginM;
        if (CarStationM < StartM || CarStationM > EndM)
        {
            return false;
        }
        if (!Crossover.AabbCm.IsInsideOrOn(FVector2D(InOutCamPosCm.X, InOutCamPosCm.Y)))
        {
            return false;
        }
        const double MaxCamZCm = Crossover.OverpassSoffitZCm - UnderpassSoffitMarginCm;
        if (InOutCamPosCm.Z > MaxCamZCm)
        {
            InOutCamPosCm.Z = MaxCamZCm;
            return true;
        }
        return false;
    }

    // Pure zero-raycast ceiling clamp protecting chase & free-orbit cameras beneath non-drivable
    // overhead structures (e.g. Monza historic Sopraelevata viaduct where Crossover.bActive == false).
    static bool ClampOverheadStructureCeiling(
        const TourCircuit::FOverheadStructureZone& Zone,
        double CarStationM,
        FVector& InOutCamPosCm,
        double TrackLenM = 0.0)
    {
        if (!Zone.AabbCm.IsValid)
        {
            return false;
        }
        bool bNearCorridor = false;
        if (TrackLenM > 1.0)
        {
            const double MidM = 0.5 * (Zone.StartM + Zone.EndM);
            const double HalfSpanM = 0.5 * FMath::Abs(Zone.EndM - Zone.StartM) + UnderpassApproachMarginM;
            double Delta = FMath::Fmod(CarStationM - MidM, TrackLenM);
            if (Delta > 0.5 * TrackLenM) Delta -= TrackLenM;
            if (Delta < -0.5 * TrackLenM) Delta += TrackLenM;
            bNearCorridor = (FMath::Abs(Delta) <= HalfSpanM);
        }
        else
        {
            bNearCorridor = (CarStationM >= Zone.StartM - UnderpassApproachMarginM
                && CarStationM <= Zone.EndM + UnderpassApproachMarginM);
        }
        if (!bNearCorridor)
        {
            return false;
        }
        if (InOutCamPosCm.X < Zone.AabbCm.Min.X || InOutCamPosCm.X > Zone.AabbCm.Max.X ||
            InOutCamPosCm.Y < Zone.AabbCm.Min.Y || InOutCamPosCm.Y > Zone.AabbCm.Max.Y)
        {
            return false;
        }
        const double MaxCamZCm = Zone.SoffitZCm - UnderpassSoffitMarginCm;
        if (InOutCamPosCm.Z > MaxCamZCm)
        {
            InOutCamPosCm.Z = MaxCamZCm;
            return true;
        }
        return false;
    }

private:
    struct FSpring
    {
        double Value=0., Rate=0.;
        double Advance(double Target, double Frequency, double Dt);
    };
    struct FDampedOscillator
    {
        double Value=0., Velocity=0.;
        void Advance(double OmegaN, double Zeta, double Dt);
        double PredictPeakAbs(double OmegaN, double Zeta) const;
    };
    FSpring Speed, Surge, Sway, YawLag, LookToApex, LookToApexMounted, Rumble, SlopePitch;
    FSpring LookYaw, LookPitch;
    FTourLookInput::EGlance LastGlance=FTourLookInput::EGlance::None;
    // Unclamped collision shock state (strictly separate from G-load springs).
    FDampedOscillator ShockPosX, ShockPosY, ShockPosZ;
    FDampedOscillator ShockAnglePitch, ShockAngleRoll;
    double ShockShudderAmpCm=0.0;
    double ShockShudderElapsedS=0.0;
    FVector ShockShudderCm=FVector::ZeroVector;
    bool bCollisionShockActive=false;
    void AdvanceCollisionShock(double Dt);
    void ComposePose(double Pace, double Lag, double Vibration, double HeightOffsetCm, double FovOffsetDeg,
        double FinishSweepAlpha=0.0, double FinishOrbitDeg=0.0,
        double FinishExtraArmCm=190.0, double FinishExtraHeightCm=55.0, double FinishTargetFovDeg=62.0);
    void ApplyLook(double Dt, const FTourLookInput& Input);
    FVector PreviousVelocity=FVector::ZeroVector;
    double PreviousDt=0., Phase=0.;
    double HoodMicroPhase1=0., HoodMicroPhase2=0.;
    double LastLag=0., LastVibration=0., LastLookToApexChase=0., LastLookToApexMounted=0.;
    double LastHoodMicroPitchDeg=0., LastHoodMicroRollDeg=0.;
    double LastFinishSweepAlpha=0.;
};
