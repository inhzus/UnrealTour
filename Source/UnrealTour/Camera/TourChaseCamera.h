#pragma once

#include "CoreMinimal.h"

namespace TourCircuit { struct FTourCircuitSurvey; }

struct FTourLookInput
{
    enum class EGlance : uint8 { None, Left, Right, Rear };
    EGlance Glance=EGlance::None;
    FVector2D MouseDelta=FVector2D::ZeroVector;
    FVector2D Stick=FVector2D::ZeroVector;
    bool bDragging=false;
};

// All offsets are relative to the level heading of the car, in cm and degrees.
struct FTourChaseCamera
{
    enum class EView : uint8 { Close, Far, Hood };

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
        // with zero rubber-band swing-back after steering release (was mismatched
        // 16 rad/s sway vs 13 rad/s yaw lag).
        double LateralFreqRadS=22.0;             // rad/s
        double YawLagFreqRadS=22.0;              // rad/s
        // [Rationale] G-sensor clamps (g) matched to the GT3 slick braking and
        // cornering envelope without saturating HUD or camera motion.
        double MinLongitudinalG=-1.4;            // g
        double MaxLongitudinalG=1.0;             // g
        double MaxLateralG=1.4;                  // g
        // [Rationale] Yaw-rate heading lag gain (s = deg / (deg/s)) and clamp (deg).
        // 0.065 s clamped at 2.5 deg conveys turn-in rotation while keeping the
        // sightline tightly locked to the chassis nose on corner exit (was 0.19 s / 7.0 deg).
        double YawLagGainSec=0.065;              // s (deg per deg/s)
        double YawLagMaxDeg=2.5;                 // deg
        // [Rationale] Lateral-G boom orbit swing (deg/g) and counter-aim lead (deg/g).
        // 0.85 deg/g orbit (~35-54 cm boom shift at 1.4 g, down from 2.6 deg/g / ~157 cm)
        // paired with 0.65 deg/g aim lead leaves a clean 0.20 deg/g net heading bias
        // (same sign as YawLag) and <= 0.91 deg apparent car-in-frame shift (was 3.36 deg).
        double OrbitLateralDegPerG=0.85;         // deg/g
        double AimLateralLeadDegPerG=0.65;       // deg/g
        // [Rationale] Subtle chase-camera horizon bank into the corner (deg/g).
        // 0.35 deg/g (~0.49 deg at 1.4 g, down from 0.95 deg/g / 1.33 deg) preserves
        // cornering load feel while keeping the horizon stable so real chassis roll reads clearly.
        double AimRollDegPerG=0.35;              // deg/g
        // [Rationale] Hood-camera yaw lag share (dimensionless) and roll bank (deg/g),
        // keeping the hood mount tightly connected to chassis heading.
        double HoodYawLagScale=0.10;             // dimensionless
        double HoodAimRollDegPerG=0.30;          // deg/g
        // [Rationale] Longitudinal boom stretch/lift (cm/g) and pitch cue (deg/g).
        double BoomSurgeStretchCmPerG=39.0;      // cm/g
        double BoomSurgeLiftCmPerG=8.0;          // cm/g
        double AimSurgePitchDegPerG=0.35;        // deg/g
        // [Rationale] Speed-normalization spring (rad/s), reference speed (km/h)
        // for FOV widening and boom pull-in, and low-speed yaw-lag fade-in (km/h).
        double SpeedFreqRadS=7.0;                // rad/s
        double SpeedRefKph=240.0;                // km/h
        double MovingBlendEndKph=35.0;           // km/h
        // [Rationale] Kerb rumble spring frequency (rad/s).
        double RumbleFreqRadS=40.0;              // rad/s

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
    FVector Offset=FVector(-905,0,176);
    FRotator Aim=FRotator(-6,0,0);
    double Fov=58.;
    FRotator BodyLean=FRotator::ZeroRotator;
    double BodyHeave=0.;
    double LongitudinalG=0., LateralG=0.;
    bool bGlanceCut=false;

    void CycleView();
    void Reset();
    bool IsOrbiting() const
    {
        return View!=EView::Hood && (LastGlance!=FTourLookInput::EGlance::None ||
                                    LookYaw.Value!=0. || LookPitch.Value!=0.);
    }
    void Update(double Dt, const FVector& VelocityMps, double Heading, double YawRateDeg, double Kerb,
                const FTourLookInput& Look={});
    static double KerbAt(double Station, double SignedOffset, double HalfWidth);
    static double KerbAt(const TourCircuit::FTourCircuitSurvey& Survey, double Station, double SignedOffset, double HalfWidth);

private:
    struct FSpring
    {
        double Value=0., Rate=0.;
        double Advance(double Target, double Frequency, double Dt);
    };
    FSpring Speed, Surge, Sway, YawLag, Rumble;
    FSpring LookYaw, LookPitch;
    FTourLookInput::EGlance LastGlance=FTourLookInput::EGlance::None;
    void ApplyLook(double Dt, const FTourLookInput& Input);
    FVector PreviousVelocity=FVector::ZeroVector;
    double PreviousDt=0., Phase=0.;
};
