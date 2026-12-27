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
    enum class EView : uint8 { Close, Far, Hood };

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
            R.RearBumperXCm=-205.1;              // SM_Porsche992GT3R_Shell body diffuser rear
            R.RearBumperZCm=-45.0;               // SM_Porsche992GT3R_Shell Min.Z (4.97 cm gnd)
            R.RoofTopXCm=20.0;
            R.RoofTopZCm=71.6;                   // 121.6 cm gnd roofline
            R.WingTopXCm=-210.0;
            R.WingTopZCm=74.6;                   // 124.6 cm gnd swan-neck rear wing top
            return R;
        }

        static FVehicleRig ForVehicle(ETourVehicleId Id)
        {
            switch (Id)
            {
            case ETourVehicleId::HuracanGt3:     return HuracanGt3();
            case ETourVehicleId::Porsche992Gt3R: return Porsche992Gt3R();
            case ETourVehicleId::Su7Ultra:
            default:                             return Su7Ultra();
            }
        }
    };

    // Per-frame external context supplied by ATourDriver (Settings offsets + 3D track grade).
    struct FContext
    {
        double HeightOffsetCm=0.0;               // cm, Settings.HeightOffsetCm applied BEFORE bumper-anchor pitch
        double FovOffsetDeg=0.0;                 // deg, Settings.FovOffsetDeg applied BEFORE bumper-anchor pitch
        double RoadGrade=0.0;                    // dimensionless dZ/dS along car heading (+uphill, -downhill)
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
        // [Rationale] Lateral-G boom orbit swing (deg/g) and counter-aim lead (deg/g).
        double OrbitLateralDegPerG=0.85;         // deg/g
        double AimLateralLeadDegPerG=0.65;       // deg/g
        // [Rationale] Subtle chase-camera horizon bank into the corner (deg/g).
        double AimRollDegPerG=0.35;              // deg/g
        // [Rationale] Hood-camera yaw lag share (dimensionless) and roll bank (deg/g).
        double HoodYawLagScale=0.10;             // dimensionless
        double HoodAimRollDegPerG=0.30;          // deg/g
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
        return View!=EView::Hood && (LastGlance!=FTourLookInput::EGlance::None ||
                                    LookYaw.Value!=0. || LookPitch.Value!=0.);
    }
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

private:
    struct FSpring
    {
        double Value=0., Rate=0.;
        double Advance(double Target, double Frequency, double Dt);
    };
    FSpring Speed, Surge, Sway, YawLag, Rumble, SlopePitch;
    FSpring LookYaw, LookPitch;
    FTourLookInput::EGlance LastGlance=FTourLookInput::EGlance::None;
    void ComposePose(double Pace, double Lag, double Vibration, double HeightOffsetCm, double FovOffsetDeg);
    void ApplyLook(double Dt, const FTourLookInput& Input);
    FVector PreviousVelocity=FVector::ZeroVector;
    double PreviousDt=0., Phase=0.;
    double LastLag=0., LastVibration=0.;
};
