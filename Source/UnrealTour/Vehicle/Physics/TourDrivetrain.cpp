#include "TourDrivetrain.h"

namespace TourDrivetrain
{
namespace
{
    // Compile-time drive mode preset POD table (indexed by EDriveMode).
    struct FDriveModePresetSpec
    {
        EDriveMode Mode;
        double ThrottleMapMin;
        double TorqueScale;
        double RegenStrength;
        bool bLaunchEnabled;
        double TcLevel;
        double TcTargetSlipRatio;
        double VectorLevel;
        double LaunchRampSeconds;
        double LaunchInitialScale;
        double LaunchTargetSlipRatio;
        double LaunchAbortSlipRatio;
        FDifferentialConfig::EMode FrontDiffMode;
        FDifferentialConfig::EMode RearDiffMode;
    };

    inline constexpr FDriveModePresetSpec DriveModePresetTable[5] = {
        // Comfort [Tuned]
        { EDriveMode::Comfort, .50, 1.,  .65, true,  .75, .09, .50, 1.4, .55, .09, .32,
          FDifferentialConfig::EMode::Open, FDifferentialConfig::EMode::Lsd },
        // Sport [Tuned]
        { EDriveMode::Sport,   .35, 1.,  .85, true,  .45, .10, .40,  .8, .65, .10, .38,
          FDifferentialConfig::EMode::Open, FDifferentialConfig::EMode::Lsd },
        // Race [Tuned]
        { EDriveMode::Race,    .25, 1.,  1.,  true,  .20, .12, .30,  .5, .75, .12, .45,
          FDifferentialConfig::EMode::Open, FDifferentialConfig::EMode::Vectoring },
        // Wet [Tuned]
        { EDriveMode::Wet,     .65, .85, .45, false, .90, .07, .60, 2.0, .35, .07, .28,
          FDifferentialConfig::EMode::Open, FDifferentialConfig::EMode::Lsd },
        // Off (neutral/unassisted; identical to production calibration) [Real]
        { EDriveMode::Off,     .4,  1.,  1.,  false, 0.,  .10, 0.,  0.,  1.,  .10, .35,
          FDifferentialConfig::EMode::Open, FDifferentialConfig::EMode::Open },
    };
}

// ============================================================================
// Differential
// ============================================================================
FDifferentialOutput Split(const FDifferentialConfig& Config, FDifferentialState* State,
    double TotalTorqueNm, double SpeedLeftRadPerSec, double SpeedRightRadPerSec,
    double CapacityLeftNm, double CapacityRightNm, double RadiusM,
    double YawMomentRequestNm, double HalfTrackM)
{
    FDifferentialOutput Out;
    if (!FMath::IsFinite(TotalTorqueNm) || !FMath::IsFinite(SpeedLeftRadPerSec)
        || !FMath::IsFinite(SpeedRightRadPerSec) || !FMath::IsFinite(CapacityLeftNm)
        || !FMath::IsFinite(CapacityRightNm) || !FMath::IsFinite(RadiusM)
        || !FMath::IsFinite(YawMomentRequestNm) || !FMath::IsFinite(HalfTrackM))
        return Out;
    const double CapL = FMath::Max(0., CapacityLeftNm);
    const double CapR = FMath::Max(0., CapacityRightNm);
    const double Radius = FMath::Max(Constants::MinWheelRadiusM, RadiusM);
    const double Track = FMath::Max(Constants::MinHalfTrackM, HalfTrackM);
    const double T = TotalTorqueNm;
    const double BaseTorque = .5 * T;
    const double SpeedDiff = SpeedLeftRadPerSec - SpeedRightRadPerSec;

    switch (Config.Mode)
    {
    case FDifferentialConfig::EMode::Open:
    {
        // Equal torque to both wheels, limited by the lower-grip wheel.
        const double Mag = FMath::Min(FMath::Abs(BaseTorque), FMath::Min(CapL, CapR));
        Out.TorqueLeftNm = Out.TorqueRightNm = FMath::Sign(T) * Mag;
        Out.bCapped = FMath::Abs(Out.TorqueLeftNm + Out.TorqueRightNm - T) > Constants::EpsilonTiny;
        break;
    }
    case FDifferentialConfig::EMode::Lsd:
    {
        const double Ramp = T >= 0. ? FMath::Max(0., Config.PowerLock) : FMath::Max(0., Config.CoastLock);
        double Lock = FMath::Max(0., Config.PreloadNm) + Ramp * FMath::Abs(T)
            + FMath::Max(0., Config.ViscousNmPerRadPerSec) * FMath::Abs(SpeedDiff);
        if (Config.LockingTorqueCapNm > 0.) Lock = FMath::Min(Lock, Config.LockingTorqueCapNm);
        const double Ref = FMath::Max(Constants::EpsilonSmall, Config.LockSpeedRefRadPerSec);
        // Physics 1.2 Pillar 2A: C^infinity tanh engagement when enabled (GT3 Drexler LSD),
        // keeping legacy C^0 Clamp(SpeedDiff / Ref, -1, 1) bit-identical when false.
        const double Dir = Config.bSmoothEngagementTanh
            ? FMath::Tanh(SpeedDiff / Ref)
            : FMath::Clamp(SpeedDiff / Ref, -1., 1.);
        // Faster wheel loses torque, slower wheel gains: the locking torque
        // opposes the speed difference.
        const double TL = FMath::Clamp(BaseTorque - Lock * Dir, -CapL, CapL);
        const double TR = FMath::Clamp(BaseTorque + Lock * Dir, -CapR, CapR);
        Out.TorqueLeftNm = TL;
        Out.TorqueRightNm = TR;
        Out.LockTorqueNm = .5 * FMath::Abs(TR - TL);
        Out.bCapped = FMath::Abs(TL + TR - T) > Constants::EpsilonTiny;
        break;
    }
    case FDifferentialConfig::EMode::Locked:
    {
        // Spool: equal wheel speeds, torque distributed by available capacity.
        const double Sum = CapL + CapR;
        if (Sum > Constants::EpsilonSpoolSum)
        {
            double TR = FMath::Clamp(T * CapR / Sum, -CapR, CapR);
            const double TL = FMath::Clamp(T - TR, -CapL, CapL);
            TR = FMath::Clamp(T - TL, -CapR, CapR);
            Out.TorqueLeftNm = TL;
            Out.TorqueRightNm = TR;
            Out.LockTorqueNm = .5 * FMath::Abs(TR - TL);
            Out.bCapped = FMath::Abs(TL + TR - T) > Constants::EpsilonTiny;
        }
        break;
    }
    case FDifferentialConfig::EMode::Vectoring:
    {
        // Open base split plus signed bias; positive yaw request = more left.
        const double Bias = Config.VectorBias * T
            + YawMomentRequestNm * Radius / (2. * Track);
        double TL = FMath::Clamp(BaseTorque + Bias, -CapL, CapL);
        const double TR = FMath::Clamp(T - TL, -CapR, CapR);
        TL = FMath::Clamp(T - TR, -CapL, CapL);
        Out.TorqueLeftNm = TL;
        Out.TorqueRightNm = TR;
        Out.LockTorqueNm = .5 * FMath::Abs(TR - TL);
        Out.bCapped = FMath::Abs(TL + TR - T) > Constants::EpsilonTiny;
        break;
    }
    }
    // Positive yaw moment turns right: more forward force on the left wheel.
    Out.YawMomentNm = Track * (Out.TorqueLeftNm - Out.TorqueRightNm) / Radius;
    if (State)
    {
        State->LockTorqueNm = Out.LockTorqueNm;
        State->SpeedDiffRad = SpeedDiff;
        State->YawMomentNm = Out.YawMomentNm;
    }
    return Out;
}

// ============================================================================
// Drive mode presets
// ============================================================================
FDriveModeConfig Preset(EDriveMode Mode)
{
    const int32 Idx = FMath::Clamp(int32(Mode), 0, 4);
    const FDriveModePresetSpec& Spec = DriveModePresetTable[Idx];
    FDriveModeConfig M;
    M.Mode = Mode;
    M.ThrottleMapMin = Spec.ThrottleMapMin;
    M.TorqueScale = Spec.TorqueScale;
    M.RegenStrength = Spec.RegenStrength;
    M.bLaunchEnabled = Spec.bLaunchEnabled;
    M.TcLevel = Spec.TcLevel;
    M.TcTargetSlipRatio = Spec.TcTargetSlipRatio;
    M.VectorLevel = Spec.VectorLevel;
    M.LaunchRampSeconds = Spec.LaunchRampSeconds;
    M.LaunchInitialScale = Spec.LaunchInitialScale;
    M.LaunchTargetSlipRatio = Spec.LaunchTargetSlipRatio;
    M.LaunchAbortSlipRatio = Spec.LaunchAbortSlipRatio;
    M.FrontDiffMode = Spec.FrontDiffMode;
    M.RearDiffMode = Spec.RearDiffMode;
    return M;
}
}
