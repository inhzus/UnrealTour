#include "TourDrivetrain.h"

namespace TourDrivetrain
{
namespace
{
    int32 BitCount(int32 Mask)
    {
        int32 Count = 0;
        for (int32 Bit = 0; Bit < 4; ++Bit)
            if (Mask & (1 << Bit)) ++Count;
        return Count;
    }

    // Collects the wheel indices driven by a unit. Supports one or two wheels.
    int32 UnitWheels(int32 Mask, int32 OutIndices[2])
    {
        int32 Count = 0;
        for (int32 Bit = 0; Bit < 4 && Count < 2; ++Bit)
            if (Mask & (1 << Bit)) OutIndices[Count++] = Bit;
        return Count;
    }

    void KahanAdd(double& Sum, double& Compensation, double Value)
    {
        const double Y = Value - Compensation;
        const double T = Sum + Y;
        Compensation = (T - Sum) - Y;
        Sum = T;
    }

    double SafeValue(double Value, double Fallback)
    {
        return FMath::IsFinite(Value) ? Value : Fallback;
    }

    // Physics 1.2 compile-time drive mode preset POD table (indexed by EDriveMode).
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

    // Single-motor EV reference powertrain constants [Estimated]
    namespace SingleMotorEvSpec
    {
        inline constexpr double JoulesPerKwh = 3600000.;
        inline constexpr double PackKwh = 60.;                 // kWh
        inline constexpr double RatedW = 120000.;              // W
        inline constexpr double PeakW = 260000.;               // W
        inline constexpr double BurstDurationS = 10.;          // s
        inline constexpr double PeakRegenW = 120000.;          // W
        inline constexpr double PeakRegenG = .25;              // g
        inline constexpr double RedlineRpm = 18000.;           // RPM
        inline constexpr double FixedReduction = 9.0;          // dimensionless
        inline constexpr double LsdPreloadNm = 40.;            // N*m
        inline constexpr double LsdPowerLock = .30;            // dimensionless
        inline constexpr double LsdCoastLock = .20;            // dimensionless
        inline constexpr double LsdLockCapNm = 600.;           // N*m
        inline constexpr FTorquePoint CurveKnots[7] = {
            { 0., 350. }, { 3000., 350. }, { 6000., 350. }, { 9000., 230. },
            { 12000., 175. }, { 15000., 130. }, { 18000., 0. }
        };
    }

    // Generalized 6-speed GT ICE reference powertrain constants [Estimated]
    namespace Gt6SpeedSpec
    {
        inline constexpr double RedlineRpm = 8000.;            // RPM
        inline constexpr double LsdPreloadNm = 50.;            // N*m
        inline constexpr double LsdPowerLock = .35;            // dimensionless
        inline constexpr double LsdCoastLock = .25;            // dimensionless
        inline constexpr double LsdLockCapNm = 900.;           // N*m
        inline constexpr double LsdViscousNmPerRadS = 25.;     // N*m/(rad/s)
        inline constexpr double GearRatios[6] = { 3.2, 2.1, 1.55, 1.20, .97, .80 };
        inline constexpr double FinalDrive = 3.9;              // dimensionless
        inline constexpr double UpRpm = 7300.;                 // RPM
        inline constexpr double DownRpm = 3600.;               // RPM
        inline constexpr double MinShiftIntervalS = .25;       // s
        inline constexpr double ShiftCutS = .10;               // s
        inline constexpr double EngageS = .08;                 // s
        inline constexpr double EngageStartScale = .30;        // dimensionless
        inline constexpr double RevMatchS = .16;               // s
        inline constexpr double RevMatchTorqueNm = 240.;       // N*m
        inline constexpr double RevMatchGainNmPerRpm = .35;    // N*m/RPM
        inline constexpr double RevMatchTargetRatio = .95;     // dimensionless
        inline constexpr double NonLimitingEnergyJ = 1.e12;    // J
        inline constexpr double NonLimitingPowerW = 1.e9;      // W
        inline constexpr FTorquePoint CurveKnots[8] = {
            { 800., 380. }, { 2500., 520. }, { 4000., 610. }, { 5500., 660. },
            { 6500., 640. }, { 7200., 560. }, { 7800., 420. }, { 8000., 0. }
        };
    }
}

// ============================================================================
// Torque curve
// ============================================================================
FTorqueCurve FTorqueCurve::FromUltraMotor(const TourUltra::FMotor& Motor)
{
    FTorqueCurve Curve;
    Curve.bUltraMotor = true;
    Curve.UltraMotor = Motor;
    Curve.PeakW = Motor.PeakW;
    return Curve;
}

FTorqueCurve FTorqueCurve::FromPoints(const TArray<FTorquePoint>& InPoints, double HardRpmLimit)
{
    FTorqueCurve Curve;
    Curve.Points = InPoints;
    Curve.RpmLimit = HardRpmLimit;
    Curve.Rebuild();
    return Curve;
}

void FTorqueCurve::Rebuild()
{
    Slopes.Reset();
    if (bUltraMotor)
    {
        PeakW = UltraMotor.PeakW;
        return;
    }
    TArray<FTorquePoint> Clean;
    for (const FTorquePoint& P : Points)
    {
        if (!FMath::IsFinite(P.Rpm) || !FMath::IsFinite(P.TorqueNm)) continue;
        FTorquePoint Point;
        Point.Rpm = FMath::Max(0., P.Rpm);
        Point.TorqueNm = FMath::Max(0., P.TorqueNm);
        Clean.Add(Point);
    }
    Clean.Sort([](const FTorquePoint& A, const FTorquePoint& B) { return A.Rpm < B.Rpm; });
    Points.Reset();
    for (const FTorquePoint& P : Clean)
    {
        if (Points.Num() > 0 && FMath::Abs(P.Rpm - Points.Last().Rpm) < Constants::EpsilonTiny)
            Points.Last().TorqueNm = FMath::Max(Points.Last().TorqueNm, P.TorqueNm);
        else
            Points.Add(P);
    }
    PeakW = 0.;
    const int32 N = Points.Num();
    if (N >= 2)
    {
        // Monotone cubic (PCHIP, Fritsch-Carlson) slopes keep the curve smooth
        // and prevent overshoot between table knots.
        TArray<double> H, D;
        H.SetNum(N - 1);
        D.SetNum(N - 1);
        for (int32 I = 0; I < N - 1; ++I)
        {
            H[I] = Points[I + 1].Rpm - Points[I].Rpm;
            D[I] = H[I] > Constants::EpsilonTiny ? (Points[I + 1].TorqueNm - Points[I].TorqueNm) / H[I] : 0.;
        }
        Slopes.SetNumZeroed(N);
        auto EndSlope = [](double H0, double H1, double D0, double D1)
        {
            if (!(H0 > Constants::EpsilonTiny) || !(H1 > Constants::EpsilonTiny)) return 0.;
            double M = ((2. * H0 + H1) * D0 - H0 * D1) / (H0 + H1);
            if (FMath::Sign(M) != FMath::Sign(D0)) M = 0.;
            else if (FMath::Sign(D0) != FMath::Sign(D1) && FMath::Abs(M) > 3. * FMath::Abs(D0))
                M = 3. * D0;
            return M;
        };
        if (N == 2)
        {
            Slopes[0] = Slopes[1] = D[0];
        }
        else
        {
            Slopes[0] = EndSlope(H[0], H[1], D[0], D[1]);
            Slopes[N - 1] = EndSlope(H[N - 2], H[N - 3], D[N - 2], D[N - 3]);
            for (int32 I = 1; I < N - 1; ++I)
            {
                if (D[I - 1] * D[I] <= 0.) Slopes[I] = 0.;
                else
                {
                    const double W1 = 2. * H[I] + H[I - 1];
                    const double W2 = H[I] + 2. * H[I - 1];
                    Slopes[I] = (W1 + W2) / (W1 / D[I - 1] + W2 / D[I]);
                }
            }
        }
    }
    for (const FTorquePoint& P : Points)
        PeakW = FMath::Max(PeakW, P.TorqueNm * P.Rpm * Constants::RpmToRadS);
}

bool FTorqueCurve::IsValid() const
{
    if (bUltraMotor)
        return FMath::IsFinite(UltraMotor.MaxRpm) && UltraMotor.MaxRpm > 0.
            && FMath::IsFinite(UltraMotor.StallNm) && UltraMotor.StallNm > 0.
            && FMath::IsFinite(UltraMotor.PeakW) && UltraMotor.PeakW > 0.
            && FMath::IsFinite(PeakW) && PeakW > 0.;
    if (Points.Num() < 2) return false;
    for (int32 I = 0; I < Points.Num(); ++I)
    {
        if (!FMath::IsFinite(Points[I].Rpm) || !FMath::IsFinite(Points[I].TorqueNm)
            || Points[I].Rpm < 0. || Points[I].TorqueNm < 0.) return false;
        if (I > 0 && Points[I].Rpm <= Points[I - 1].Rpm) return false;
    }
    return FMath::IsFinite(PeakW) && PeakW > 0.;
}

double FTorqueCurve::TorqueAt(double Rpm) const
{
    if (!FMath::IsFinite(Rpm)) return 0.;
    const double X = FMath::Abs(Rpm);
    if (bUltraMotor) return UltraMotor.TorqueNm(X);
    if (!(X > 0.)) return Points.Num() > 0 ? Points[0].TorqueNm : 0.;
    if (RpmLimit > 0. && X >= RpmLimit) return 0.;
    const int32 N = Points.Num();
    if (N == 0) return 0.;
    if (N == 1) return Points[0].TorqueNm;
    if (X <= Points[0].Rpm) return Points[0].TorqueNm;
    if (X >= Points[N - 1].Rpm) return Points[N - 1].TorqueNm;
    int32 I = 0;
    while (I < N - 2 && X > Points[I + 1].Rpm) ++I;
    const double H = Points[I + 1].Rpm - Points[I].Rpm;
    if (!(H > Constants::EpsilonTiny)) return Points[I].TorqueNm;
    const double T = (X - Points[I].Rpm) / H;
    const double T2 = T * T, T3 = T2 * T;
    const double M0 = Slopes.Num() == N ? Slopes[I] : 0.;
    const double M1 = Slopes.Num() == N ? Slopes[I + 1] : 0.;
    const double Y0 = Points[I].TorqueNm, Y1 = Points[I + 1].TorqueNm;
    const double H00 = 2. * T3 - 3. * T2 + 1.;
    const double H10 = T3 - 2. * T2 + T;
    const double H01 = -2. * T3 + 3. * T2;
    const double H11 = T3 - T2;
    return FMath::Max(0., H00 * Y0 + H10 * H * M0 + H01 * Y1 + H11 * H * M1);
}

double FTorqueCurve::PowerAt(double Rpm) const
{
    if (!FMath::IsFinite(Rpm)) return 0.;
    return TorqueAt(Rpm) * FMath::Abs(Rpm) * Constants::RpmToRadS;
}

double FTorqueCurve::MaxTorqueNm() const
{
    if (bUltraMotor) return UltraMotor.StallNm;
    double Max = 0.;
    for (const FTorquePoint& P : Points) Max = FMath::Max(Max, P.TorqueNm);
    return Max;
}

double FTorqueCurve::RedlineRpm() const
{
    if (bUltraMotor) return UltraMotor.MaxRpm;
    if (RpmLimit > 0.) return RpmLimit;
    return Points.Num() > 0 ? Points.Last().Rpm : 0.;
}

double FTorqueCurve::BaseRpm() const
{
    if (bUltraMotor) return UltraMotor.PeakW / UltraMotor.StallNm * Constants::RadSToRpm;
    const double Red = RedlineRpm();
    if (!(Red > 0.) || !(PeakW > 0.)) return 0.;
    for (int32 K = 1; K <= Constants::BaseRpmSearchSteps; ++K)
    {
        const double Rpm = Red * K / double(Constants::BaseRpmSearchSteps);
        if (PowerAt(Rpm) >= Constants::BaseRpmPowerThresholdFrac * PeakW) return Rpm;
    }
    return Red;
}

// ============================================================================
// Gearbox / shift state machine
// ============================================================================
double FGearboxConfig::RatioForGear(int32 Gear) const
{
    if (Ratios.Num() == 0) return Gear == 1 ? 1. : 0.;
    if (Gear >= 1 && Gear <= Ratios.Num()) return FMath::Max(0., Ratios[Gear - 1]);
    if (Gear == -1 && ReverseRatio > 0.) return -ReverseRatio;
    return 0.;
}

void FShiftState::Reset(int32 InitialGear)
{
    const int32 Keep = InitialGear;
    *this = FShiftState();
    Gear = FMath::Max(1, Keep);
}

void RequestShift(FShiftState& State, const FGearboxConfig& Config, int32 TargetGear, double EngineRpm)
{
    const int32 N = Config.NumGears();
    if (TargetGear < 1 || TargetGear > N || TargetGear == State.Gear) return;
    if (State.bShiftPending) return;
    const int32 Dir = TargetGear > State.Gear ? 1 : -1;
    State.LastDirection = Dir;
    State.PendingGear = TargetGear;
    State.SinceShiftStart = 0.;
    State.BlipTorqueNm = 0.;
    State.LastCutSeconds = 0.;
    if (!(Config.ShiftCutSeconds > 0.))
    {
        State.Gear = TargetGear;
        State.SinceShift = 0.;
        State.LastCutSeconds = 0.;
        State.EngageRemaining = Config.EngageSeconds;
        State.bShiftPending = false;
        State.CutRemaining = 0.;
        State.BlipRemaining = 0.;
        State.PendingGear = 0;
        State.BlipTorqueNm = 0.;
        ++State.ShiftCount;
        return;
    }
    State.bShiftPending = true;
    State.CutRemaining = Config.ShiftCutSeconds;
    State.BlipRemaining = Dir < 0 ? FMath::Max(0., Config.RevMatchSeconds) : 0.;
}

double StepGearbox(FShiftState& State, const FGearboxConfig& Config, double EngineRpm,
                   double Throttle, double SpeedMps, double Dt)
{
    if (!(Dt > 0.) || !FMath::IsFinite(Dt)) return State.TorqueScale;
    State.SinceShift += Dt;
    State.SinceShiftStart += Dt;

    // Finish a shift once the torque cut has elapsed.
    if (State.bShiftPending && State.CutRemaining <= Constants::EpsilonTiny)
    {
        State.Gear = State.PendingGear;
        State.bShiftPending = false;
        State.PendingGear = 0;
        State.CutRemaining = 0.;
        State.BlipRemaining = 0.;
        State.BlipTorqueNm = 0.;
        State.SinceShift = 0.;
        ++State.ShiftCount;
        State.EngageRemaining = FMath::Max(0., Config.EngageSeconds);
    }

    // Automatic shift decision with hysteresis and a minimum interval.
    if (!State.bShiftPending && Config.bAuto && State.SinceShift >= Config.MinShiftIntervalSeconds
        && State.EngageRemaining <= 0. && FMath::IsFinite(EngineRpm))
    {
        const int32 N = Config.NumGears();
        if (EngineRpm >= Config.UpRpm && Throttle >= Config.UpShiftMinThrottle && State.Gear < N)
            RequestShift(State, Config, State.Gear + 1, EngineRpm);
        else if (EngineRpm <= Config.DownRpm && Throttle <= Config.DownShiftMaxThrottle && State.Gear > 1)
            RequestShift(State, Config, State.Gear - 1, EngineRpm);
    }

    double Scale = 1.;
    if (State.bShiftPending)
    {
        Scale = FMath::Clamp(Config.CutTorqueScale, 0., 1.);
        if (State.BlipRemaining > 0.)
        {
            const double Current = FMath::Max(Constants::EpsilonTiny, Config.RatioForGear(State.Gear));
            const double Target = Config.RatioForGear(State.PendingGear);
            const double TargetRpm = EngineRpm * (Target / Current) * Config.RevMatchTargetRatio;
            const double Need = FMath::Max(0., TargetRpm - EngineRpm);
            double Blip = 0.;
            if (Need > 0.)
            {
                if (Config.RevMatchGainNmPerRpm > 0.)
                    Blip = Need * Config.RevMatchGainNmPerRpm;
                else if (Config.RevMatchTorqueNm > 0.)
                    Blip = Config.RevMatchTorqueNm * FMath::SmoothStep(0., Constants::RevMatchSmoothSpanRpm, Need);
                const double Cap = Config.RevMatchTorqueNm > 0. ? Config.RevMatchTorqueNm : Constants::RevMatchFallbackCapNm;
                Blip = FMath::Clamp(Blip, 0., Cap);
            }
            State.BlipTorqueNm = Blip;
            State.BlipRemaining = FMath::Max(0., State.BlipRemaining - Dt);
        }
        else
        {
            State.BlipTorqueNm = 0.;
        }
        State.CutRemaining -= Dt;
        State.LastCutSeconds += Dt;
    }
    else
    {
        State.BlipTorqueNm = 0.;
        State.BlipRemaining = 0.;
        if (State.EngageRemaining > 0.)
        {
            const double Elapsed = FMath::Max(0., Config.EngageSeconds - State.EngageRemaining);
            const double T = Config.EngageSeconds > Constants::EpsilonTiny
                ? FMath::Clamp(Elapsed / Config.EngageSeconds, 0., 1.) : 1.;
            Scale = FMath::Lerp(FMath::Clamp(Config.EngageStartScale, 0., 1.), 1., FMath::SmoothStep(0., 1., T));
            State.EngageRemaining = FMath::Max(0., State.EngageRemaining - Dt);
        }
    }
    State.TorqueScale = Scale;
    return Scale;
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
        double TL = FMath::Clamp(BaseTorque - Lock * Dir, -CapL, CapL);
        double TR = FMath::Clamp(BaseTorque + Lock * Dir, -CapR, CapR);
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
            double TL = FMath::Clamp(T - TR, -CapL, CapL);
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
        double TR = FMath::Clamp(T - TL, -CapR, CapR);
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
// Energy / battery
// ============================================================================
void ResetEnergy(FEnergyState& State, const FEnergyConfig& Config, double InitialSoc)
{
    State = FEnergyState();
    State.InitialSoc = FMath::Clamp(SafeValue(InitialSoc, Constants::DefaultInitialSoc), 0., 1.);
    State.Soc = State.InitialSoc;
    State.BoostJ = Config.BurstJ;
    State.PackTempC = Config.AmbientC;
    State.Derate = 1.;
    State.ChargeDerate = 1.;
}

double AvailableW(const FEnergyState& State, const FEnergyConfig& Config, double Dt)
{
    if (!(Dt > 0.) || !FMath::IsFinite(Dt)) return 0.;
    const double Soc = FMath::Clamp(SafeValue(State.Soc, 0.), 0., 1.);
    const double Ramp = FMath::Clamp((Soc - Config.LowSocStart)
        / FMath::Max(Constants::EpsilonTiny, Config.LowSocFull - Config.LowSocStart), 0., 1.);
    const double Peak = FMath::Lerp(Config.LowSocPeakW, Config.PeakW, Ramp)
        * FMath::Clamp(Soc / FMath::Max(Constants::EpsilonTiny, Config.LowSocStart), 0., 1.);
    const double Excess = Config.RatedW + State.BoostJ / Dt;
    const double Energy = Soc * Config.UsableJ / Dt;
    const double Derate = FMath::Clamp(Config.DischargeDerate * State.Derate, 0., 1.);
    return FMath::Max(0., FMath::Min3(Peak, Excess, Energy) * Derate);
}

double RegenAcceptanceW(const FEnergyState& State, const FEnergyConfig& Config, double Dt)
{
    if (!(Dt > 0.) || !FMath::IsFinite(Dt)) return 0.;
    const double Soc = FMath::Clamp(SafeValue(State.Soc, 0.), 0., 1.);
    const double Charge = FMath::Clamp((1. - Soc) / FMath::Max(Constants::EpsilonTiny, Config.RegenSocTaper), 0., 1.)
        * FMath::Clamp(Config.ChargeDerate * State.ChargeDerate, 0., 1.);
    const double Power = Config.PeakRegenW * Charge;
    const double Energy = (1. - Soc) * Config.UsableJ
        / (Dt * FMath::Max(Constants::EpsilonTiny, Config.RegenEfficiency));
    return FMath::Max(0., FMath::Min(Power, Energy));
}

void AdvanceEnergy(FEnergyState& State, const FEnergyConfig& Config, double DcWatts,
                   double RegenMechW, double Dt)
{
    if (!(Dt > 0.) || !FMath::IsFinite(Dt) || !FMath::IsFinite(DcWatts)) return;
    const double Delta = DcWatts * Dt;
    KahanAdd(State.NetDcJ, State.NetDcComp, Delta);
    if (Delta >= 0.) KahanAdd(State.DischargedJ, State.DischargedComp, Delta);
    else KahanAdd(State.RecoveredJ, State.RecoveredComp, -Delta);
    const double Usable = FMath::Max(1., Config.UsableJ);
    State.Soc = FMath::Clamp(State.InitialSoc - State.NetDcJ / Usable, 0., 1.);
    State.BoostJ = FMath::Clamp(State.BoostJ
        + FMath::Min(Config.BurstRecoveryW, Config.RatedW - DcWatts) * Dt, 0., Config.BurstJ);
    State.RegenW = FMath::Max(0., SafeValue(RegenMechW, 0.));
    if (Config.bThermalEnabled)
    {
        const double HeatW = FMath::Max(0., Config.ThermalDriveLossFrac) * FMath::Max(0., DcWatts)
            + FMath::Max(0., Config.ThermalRegenLossFrac) * State.RegenW;
        const double CoolW = FMath::Max(0., Config.PackCoolWPerK) * (State.PackTempC - Config.AmbientC);
        State.PackTempC += (HeatW - CoolW) * Dt / FMath::Max(1., Config.PackHeatCapacityJPerK);
        const double SpanD = FMath::Max(Constants::EpsilonSmall, Config.DerateEndC - Config.DerateStartC);
        const double SpanR = FMath::Max(Constants::EpsilonSmall, Config.RegenDerateEndC - Config.RegenDerateStartC);
        const double DriveDerate = FMath::Clamp(1. - (State.PackTempC - Config.DerateStartC) / SpanD
            * (1. - Config.DerateMin), Config.DerateMin, 1.);
        const double ChargeDerate = FMath::Clamp(1. - (State.PackTempC - Config.RegenDerateStartC) / SpanR
            * (1. - Config.DerateMin), Config.DerateMin, 1.);
        State.Derate = State.PackTempC > Config.DerateStartC ? DriveDerate : 1.;
        State.ChargeDerate = State.PackTempC > Config.RegenDerateStartC ? ChargeDerate : 1.;
    }
    else
    {
        State.PackTempC = Config.AmbientC;
        State.Derate = 1.;
        State.ChargeDerate = 1.;
    }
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

void ApplyMode(FDrivetrainConfig& Config, EDriveMode Mode)
{
    Config.Mode = Preset(Mode);
    Config.Traction.Level = Config.Mode.TcLevel;
    Config.Traction.TargetSlipRatio = Config.Mode.TcTargetSlipRatio;
    Config.Launch.bEnabled = Config.Mode.bLaunchEnabled;
    Config.Launch.RampSeconds = Config.Mode.LaunchRampSeconds;
    Config.Launch.InitialTorqueScale = Config.Mode.LaunchInitialScale;
    Config.Launch.TargetSlipRatio = Config.Mode.LaunchTargetSlipRatio;
    Config.Launch.AbortSlipRatio = Config.Mode.LaunchAbortSlipRatio;
    for (FMotorUnit& Unit : Config.Motors)
    {
        if (BitCount(Unit.WheelMask) != 2) continue;
        const bool bFront = (Unit.WheelMask & 3) != 0;
        Unit.Diff.Mode = bFront ? Config.Mode.FrontDiffMode : Config.Mode.RearDiffMode;
    }
}

// ============================================================================
// Config builders
// ============================================================================
FDrivetrainConfig FDrivetrainConfig::MakeUltraConfig(EDriveMode Mode)
{
    FDrivetrainConfig C;
    C.Energy = FEnergyConfig();
    C.Gearbox = FGearboxConfig();
    C.Gearbox.Ratios = {1.};
    C.Gearbox.FinalDrive = 1.;
    C.Gearbox.bAuto = false;
    C.Gearbox.UpRpm = Constants::InfiniteRpmSentinel;
    C.Gearbox.DownRpm = 0.;
    C.Gearbox.ShiftCutSeconds = 0.;

    FMotorUnit Front;
    Front.Motor.Curve = FTorqueCurve::FromUltraMotor(TourUltra::FrontMotor);
    Front.Motor.FixedReduction = TourUltra::FrontMotor.Ratio;
    Front.WheelMask = (1 << 0) | (1 << 1);
    Front.Diff.Mode = FDifferentialConfig::EMode::Open;
    C.Motors.Add(Front);
    for (int32 Wheel : {2, 3})
    {
        FMotorUnit Rear;
        Rear.Motor.Curve = FTorqueCurve::FromUltraMotor(TourUltra::RearMotor);
        Rear.Motor.FixedReduction = TourUltra::RearMotor.Ratio;
        Rear.WheelMask = 1 << Wheel;
        C.Motors.Add(Rear);
    }
    ApplyMode(C, Mode);
    return C;
}

FDrivetrainConfig FDrivetrainConfig::MakeSingleMotorEV(EDriveMode Mode)
{
    using namespace SingleMotorEvSpec;
    FDrivetrainConfig C;
    C.Gearbox.Ratios = {1.};
    C.Gearbox.FinalDrive = 1.;
    C.Gearbox.bAuto = false;
    C.Energy.UsableJ = PackKwh * JoulesPerKwh;
    C.Energy.RatedW = RatedW;
    C.Energy.PeakW = PeakW;
    C.Energy.BurstJ = (C.Energy.PeakW - C.Energy.RatedW) * BurstDurationS;
    C.Energy.PeakRegenW = PeakRegenW;
    C.Energy.PeakRegenG = PeakRegenG;

    TArray<FTorquePoint> Knots(CurveKnots, UE_ARRAY_COUNT(CurveKnots));
    FTorqueCurve Curve = FTorqueCurve::FromPoints(Knots, RedlineRpm);
    FMotorUnit Rear;
    Rear.Motor.Curve = Curve;
    Rear.Motor.FixedReduction = FixedReduction;
    Rear.WheelMask = (1 << 2) | (1 << 3);
    Rear.Diff.Mode = FDifferentialConfig::EMode::Lsd;
    Rear.Diff.PreloadNm = LsdPreloadNm;
    Rear.Diff.PowerLock = LsdPowerLock;
    Rear.Diff.CoastLock = LsdCoastLock;
    Rear.Diff.LockingTorqueCapNm = LsdLockCapNm;
    C.Motors.Add(Rear);
    ApplyMode(C, Mode);
    return C;
}

FDrivetrainConfig FDrivetrainConfig::MakeGT6Speed(EDriveMode Mode)
{
    using namespace Gt6SpeedSpec;
    FDrivetrainConfig C;
    // Naturally aspirated 4.0 L flat-six style curve: ~380 kW at 5500 rpm.
    TArray<FTorquePoint> Knots(CurveKnots, UE_ARRAY_COUNT(CurveKnots));
    FTorqueCurve Curve = FTorqueCurve::FromPoints(Knots, RedlineRpm);
    FMotorUnit Rear;
    Rear.Motor.Curve = Curve;
    Rear.Motor.FixedReduction = 1.;
    Rear.WheelMask = (1 << 2) | (1 << 3);
    Rear.Diff.Mode = FDifferentialConfig::EMode::Lsd;
    Rear.Diff.PreloadNm = LsdPreloadNm;
    Rear.Diff.PowerLock = LsdPowerLock;
    Rear.Diff.CoastLock = LsdCoastLock;
    Rear.Diff.LockingTorqueCapNm = LsdLockCapNm;
    Rear.Diff.ViscousNmPerRadPerSec = LsdViscousNmPerRadS;
    C.Motors.Add(Rear);
    C.Gearbox.Ratios = TArray<double>(GearRatios, UE_ARRAY_COUNT(GearRatios));
    C.Gearbox.FinalDrive = FinalDrive;
    C.Gearbox.bAuto = true;
    C.Gearbox.UpRpm = UpRpm;
    C.Gearbox.DownRpm = DownRpm;
    C.Gearbox.MinShiftIntervalSeconds = MinShiftIntervalS;
    C.Gearbox.ShiftCutSeconds = ShiftCutS;
    C.Gearbox.CutTorqueScale = 0.;
    C.Gearbox.EngageSeconds = EngageS;
    C.Gearbox.EngageStartScale = EngageStartScale;
    C.Gearbox.RevMatchSeconds = RevMatchS;
    C.Gearbox.RevMatchTorqueNm = RevMatchTorqueNm;
    C.Gearbox.RevMatchGainNmPerRpm = RevMatchGainNmPerRpm;
    C.Gearbox.RevMatchTargetRatio = RevMatchTargetRatio;
    // Internal-combustion: make the battery budget non-limiting.
    C.Energy.UsableJ = NonLimitingEnergyJ;
    C.Energy.RatedW = NonLimitingPowerW;
    C.Energy.PeakW = NonLimitingPowerW;
    C.Energy.BurstJ = NonLimitingPowerW;
    C.Energy.AuxW = 0.;
    C.Energy.PeakRegenW = 0.;
    C.Energy.PeakRegenG = 0.;
    ApplyMode(C, Mode);
    return C;
}

// ============================================================================
// Drivetrain state and main step
// ============================================================================
void FLaunchState::Reset()
{
    *this = FLaunchState();
}

void FDrivetrainState::Reset(const FDrivetrainConfig& Config, double InitialSoc)
{
    ResetEnergy(Energy, Config.Energy, InitialSoc);
    Shift.Reset(1);
    Tc = FTcState();
    Launch.Reset();
    for (double& Slip : LastSlipEstimate) Slip = 0.;
    bInitialized = true;
}

void Reset(FDrivetrainState& State, const FDrivetrainConfig& Config, double InitialSoc)
{
    State.Reset(Config, InitialSoc);
}

void RequestShift(FDrivetrainState& State, const FDrivetrainConfig& Config, int32 TargetGear)
{
    RequestShift(State.Shift, Config.Gearbox, TargetGear, 0.);
}

FDrivetrainOutput Step(FDrivetrainState& State, const FDrivetrainConfig& Config, const FDrivetrainInput& Input)
{
    FDrivetrainOutput Out;
    if (!State.bInitialized)
    {
        const double Initial = FMath::Clamp(SafeValue(State.Energy.Soc, Constants::DefaultInitialSoc), 0., 1.);
        State.Reset(Config, Initial);
    }
    const double Dt = Input.Dt;
    const double Radius = FMath::Max(Constants::MinWheelRadiusM, SafeValue(Config.WheelRadius, FSpec::Radius));
    if (!(Dt > 0.) || !FMath::IsFinite(Dt))
    {
        Out.Gear = State.Shift.Gear;
        Out.Soc = State.Energy.Soc;
        Out.BoostJ = State.Energy.BoostJ;
        Out.Derate = State.Energy.Derate;
        return Out;
    }

    const double Pedal = FMath::Clamp(SafeValue(Input.Pedal, 0.), 0., 1.);
    const double Brake = FMath::Clamp(SafeValue(Input.Brake, 0.), 0., 1.);
    const double Speed = SafeValue(Input.VehicleSpeedMps, 0.);
    const double Gas = Brake > 0. ? 0. : FMath::Clamp(Pedal, 0., 1.);
    const double Stop = Brake;
    const double VehicleMass = FMath::Max(1., Config.Mass);
    const int32 NumUnits = FMath::Min(Config.Motors.Num(), 4);

    // ---- wheel grip, brake and rolling state -------------------------------
    double GripN[4], Capacity[4], Qy[4], Compliance[4], Direction[4], BrakeN[4], RollingN[4], SpeedW[4];
    for (int32 I = 0; I < 4; ++I)
    {
        const FWheelInput& WI = Input.Wheel[I];
        const double Load = FMath::Max(0., SafeValue(WI.LoadN, 0.));
        SpeedW[I] = SafeValue(WI.SpeedMps, 0.);
        const double SlipAngle = SafeValue(WI.SlipAngleRad, 0.);
        const double GripScale = FMath::Clamp(SafeValue(WI.GripScale, 1.), 0., 1.);
        const double G = WI.MeanGripN >= 0. ? SafeValue(WI.MeanGripN, 0.)
            : TourUltra::Grip(Load, WI.bAsphalt);
        GripN[I] = G * GripScale;
        Qy[I] = -SlipAngle / FMath::Max(Constants::EpsilonSmall, Config.PeakSlipAngleRad);
        Capacity[I] = GripN[I] * TourUltra::LongitudinalLimit(Qy[I]);
        Compliance[I] = Config.PeakSlipRatio * FMath::Abs(SpeedW[I]) / FMath::Max(1., GripN[I]);
        Direction[I] = FMath::Clamp(SpeedW[I] / Constants::WheelDirectionRampSpeedMps, -1., 1.);
        const double BrakeFraction = SpeedW[I] < Constants::DefaultReverseSpeedMps ? FMath::Max(Stop, Gas) : Stop;
        const double BrakeCapacity = (I < 2 ? Config.BrakeTorqueFrontNm : Config.BrakeTorqueRearNm) / Radius;
        BrakeN[I] = Direction[I] * FMath::Min(BrakeFraction * BrakeCapacity, Capacity[I]);
        RollingN[I] = Direction[I] * FMath::Min(Config.Crr * Load, Capacity[I] - FMath::Abs(BrakeN[I]));
    }

    // ---- gearbox / shift state ---------------------------------------------
    double TotalPeakW = 0.;
    int32 PrimaryUnit = 0;
    for (int32 U = 0; U < NumUnits; ++U)
    {
        TotalPeakW += FMath::Max(0., Config.Motors[U].Motor.Curve.PeakW);
        if (U == 0 && Config.Motors[U].WheelMask != 0) PrimaryUnit = U;
    }
    int32 PrimaryWheels[2] = {0, 1};
    int32 PrimaryCount = NumUnits > 0 ? UnitWheels(Config.Motors[PrimaryUnit].WheelMask, PrimaryWheels) : 0;
    double PrimarySpeed = 0.;
    for (int32 K = 0; K < PrimaryCount; ++K) PrimarySpeed += SpeedW[PrimaryWheels[K]];
    if (PrimaryCount > 0) PrimarySpeed /= PrimaryCount;
    const double PrimaryRed = NumUnits > 0 ? Config.Motors[PrimaryUnit].Motor.FixedReduction
        * Config.Gearbox.FinalDrive * Config.Gearbox.RatioForGear(State.Shift.Gear) : 1.;
    const double EngineRpmBefore = FMath::Abs(PrimarySpeed) * FMath::Max(Constants::EpsilonTiny, PrimaryRed)
        * Constants::RadSToRpm / Radius;
    StepGearbox(State.Shift, Config.Gearbox, EngineRpmBefore, Gas, Speed, Dt);
    const double GearRatioNow = Config.Gearbox.RatioForGear(State.Shift.Gear) * Config.Gearbox.FinalDrive;
    Out.Gear = State.Shift.Gear;
    Out.ShiftCut = (State.Shift.bShiftPending || State.Shift.EngageRemaining > 0.)
        ? State.Shift.TorqueScale : 1.;
    Out.ShiftBlipNm = State.Shift.BlipTorqueNm;

    // ---- budget, pedal curve and nominal (pre-assist) force per unit -------
    Out.LimitW = AvailableW(State.Energy, Config.Energy, Dt);
    const double Aux = FMath::Min(FMath::Max(0., Config.Energy.AuxW), Out.LimitW);
    const double WheelBudget = FMath::Max(0., (Out.LimitW - Aux) * Config.InverterEfficiency * Config.GearEfficiency);
    const double GasCurve = Gas * (Config.Mode.ThrottleMapMin + (1. - Config.Mode.ThrottleMapMin) * Gas);
    const double AssistLaunch = FMath::Clamp(SafeValue(Input.Assist.LaunchScale, 1.), 0., Constants::AssistLaunchScaleMax);
    const double BaseDemand = GasCurve * FMath::Clamp(Config.Mode.TorqueScale, 0., Constants::ModeTorqueScaleMax) * AssistLaunch
        * FMath::Clamp(State.Shift.TorqueScale, 0., 1.);

    double Share[4] = {0., 0., 0., 0.};
    double BaseNomForce[4] = {0., 0., 0., 0.}; // per-wheel nominal force at raw demand
    double UnitReduction[4] = {0., 0., 0., 0.};
    double UnitFactor[4] = {0., 0., 0., 0.};
    double UnitBaseSpeed[4] = {0., 0., 0., 0.};
    double UnitSlope[4] = {0., 0., 0., 0.};
    int32 UnitW[4][2] = {{0, 0}, {0, 0}, {0, 0}, {0, 0}};
    int32 UnitN[4] = {0, 0, 0, 0};
    int32 WheelUnit[4] = {-1, -1, -1, -1};
    double RawSlip[4] = {0., 0., 0., 0.};
    double MaxRawSlip = 0.;
    for (int32 U = 0; U < NumUnits; ++U)
    {
        const FMotorUnit& Unit = Config.Motors[U];
        UnitN[U] = UnitWheels(Unit.WheelMask, UnitW[U]);
        if (UnitN[U] <= 0) continue;
        for (int32 K = 0; K < UnitN[U]; ++K) WheelUnit[UnitW[U][K]] = U;
        const double Peak = FMath::Max(0., Unit.Motor.Curve.PeakW);
        Share[U] = Unit.ShareOverride > 0. ? Unit.ShareOverride
            : (TotalPeakW > 0. ? Peak / TotalPeakW : 1. / FMath::Max(1, NumUnits));
        UnitReduction[U] = FMath::Max(Constants::EpsilonSmall, Unit.Motor.FixedReduction * GearRatioNow);
        UnitFactor[U] = UnitReduction[U] * Config.GearEfficiency / (Radius * UnitN[U]);
        double BaseSpeed = 0., Slope = 0.;
        for (int32 K = 0; K < UnitN[U]; ++K)
        {
            BaseSpeed += SpeedW[UnitW[U][K]];
            Slope += Compliance[UnitW[U][K]];
        }
        BaseSpeed /= UnitN[U];
        Slope /= UnitN[U];
        UnitBaseSpeed[U] = BaseSpeed;
        UnitSlope[U] = Slope;
        const double BaseRpm = FMath::Abs(BaseSpeed) * UnitReduction[U] * Constants::RadSToRpm / Radius;
        const double Factor = UnitFactor[U];
        // Per-wheel force the motor/pedal request would make at this speed,
        // before traction capacity or TC cuts.
        BaseNomForce[U] = BaseDemand * Unit.Motor.Curve.TorqueAt(BaseRpm) * Factor;
        for (int32 K = 0; K < UnitN[U]; ++K)
        {
            const int32 W = UnitW[U][K];
            RawSlip[W] = Config.PeakSlipRatio * (BaseNomForce[U] - BrakeN[W]) / FMath::Max(1., GripN[W]);
            MaxRawSlip = FMath::Max(MaxRawSlip, RawSlip[W]);
        }
    }

    // ---- launch control ----------------------------------------------------
    FLaunchConfig LC = Config.Launch;
    const bool bLaunchArmed = Input.bLaunchArmed && LC.bEnabled;
    if (!bLaunchArmed)
    {
        State.Launch.Reset();
    }
    else if (!State.Launch.bActive && !State.Launch.bAborted && Gas >= LC.MinPedal
        && Brake <= Constants::LaunchBrakeReleaseMax && Speed < LC.MaxSpeedMps)
    {
        State.Launch.bActive = true;
        State.Launch.Timer = 0.;
        State.Launch.AbortTimer = 0.;
        State.Launch.Scale = LC.InitialTorqueScale;
        State.Launch.Stage = int32(ELaunchStage::Ramping);
    }
    if (State.Launch.bActive)
    {
        State.Launch.Timer += Dt;
        const double T = LC.RampSeconds > Constants::EpsilonTiny ? FMath::Clamp(State.Launch.Timer / LC.RampSeconds, 0., 1.) : 1.;
        State.Launch.Scale = FMath::Lerp(LC.InitialTorqueScale, 1., FMath::SmoothStep(0., 1., T));
        State.Launch.Stage = int32(T >= 1. ? ELaunchStage::Full : ELaunchStage::Ramping);
        if (MaxRawSlip > LC.AbortSlipRatio)
        {
            State.Launch.AbortTimer += Dt;
            if (State.Launch.AbortTimer >= LC.AbortSeconds)
            {
                State.Launch.bActive = false;
                State.Launch.bAborted = true;
                State.Launch.Stage = int32(ELaunchStage::Aborted);
                State.Launch.Scale = 1.;
            }
        }
        else State.Launch.AbortTimer = 0.;
        if (State.Launch.bActive && (Speed >= LC.MaxSpeedMps || Gas < Constants::LaunchMinGasContinue || Brake > Constants::LaunchBrakeReleaseMax))
        {
            State.Launch.bActive = false;
            State.Launch.Stage = Speed >= LC.MaxSpeedMps ? int32(ELaunchStage::Completed) : int32(ELaunchStage::Inactive);
            State.Launch.Scale = 1.;
        }
    }
    Out.LaunchScale = State.Launch.Scale;
    Out.bLaunchActive = State.Launch.bActive;
    Out.bLaunchAborted = State.Launch.bAborted;
    Out.LaunchStage = State.Launch.Stage;

    // ---- traction control (reference PI per driven wheel) ------------------
    const bool bLaunchSlipControl = State.Launch.bActive;
    const double TcLevelBase = FMath::Clamp(Config.Traction.Level, 0., 1.);
    const double TcTarget = bLaunchSlipControl ? FMath::Clamp(LC.TargetSlipRatio, 0., 1.)
        : FMath::Clamp(Config.Traction.TargetSlipRatio, 0., 1.);
    const double TcLevel = bLaunchSlipControl ? FMath::Max(TcLevelBase, 1.) : TcLevelBase;
    double MaxTcCut = 0.;
    for (int32 I = 0; I < 4; ++I)
    {
        const int32 U = WheelUnit[I];
        double Cut = 0.;
        if (U >= 0)
        {
            const double PrevCut = FMath::Clamp(State.Tc.Cut[I], 0., Config.Traction.MaxCut);
            double SlipEst;
            if (Input.Wheel[I].bUseMeasuredSlip)
                SlipEst = SafeValue(Input.Wheel[I].MeasuredSlipRatio, 0.);
            else
                SlipEst = Config.PeakSlipRatio
                    * (BaseNomForce[U] * State.Launch.Scale * (1. - PrevCut) - BrakeN[I])
                    / FMath::Max(1., GripN[I]);
            SlipEst = FMath::Clamp(SlipEst, Constants::TcSlipEstimateMin, Constants::TcSlipEstimateMax);
            State.Tc.SlipEstimate[I] = SlipEst;
            const double Rise = FMath::Max(0., Config.Traction.CutRiseRatePerSec) * Dt;
            const double Fall = FMath::Max(0., Config.Traction.CutFallRatePerSec) * Dt;
            if (TcLevel > 0. && Gas > Constants::TcMinGasThreshold && Brake <= Constants::TcMaxBrakeThreshold && Speed > Config.Traction.MinSpeedMps)
            {
                // Feed-forward cut: the quasi-static slip estimate is linear
                // in applied torque, so the exact cut that brings demand slip
                // to the target is closed form. PI trims residual error
                // (measured wheel spin, nonlinear tires) and TcLevel scales
                // the feedback aggressiveness.
                const double RawSlipDrive = Config.PeakSlipRatio
                    * (BaseNomForce[U] * State.Launch.Scale - BrakeN[I]) / FMath::Max(1., GripN[I]);
                const double FeedForward = RawSlipDrive > TcTarget && RawSlipDrive > Constants::EpsilonSmall
                    ? 1. - TcTarget / RawSlipDrive : 0.;
                const double Error = SlipEst - TcTarget;
                double& Integral = State.Tc.Integral[I];
                if (Error > 0.)
                    Integral = FMath::Clamp(Integral + Config.Traction.IntegralGain * TcLevel * Error * Dt,
                        0., FMath::Max(0., Config.Traction.IntegralLimit));
                else
                    Integral = FMath::Max(0., Integral - Config.Traction.IntegralGain * TcLevel * (-Error) * Dt);
                const double Desired = FMath::Clamp(FeedForward + Config.Traction.ProportionalGain * TcLevel * Error + Integral,
                    0., Config.Traction.MaxCut);
                Cut = Desired > PrevCut ? FMath::Min(Desired, PrevCut + Rise) : FMath::Max(Desired, PrevCut - Fall);
            }
            else
            {
                State.Tc.Integral[I] = FMath::Max(0., State.Tc.Integral[I] - FMath::Max(0., Config.Traction.IntegralGain) * Dt);
                Cut = FMath::Max(0., PrevCut - Fall);
            }
            Cut = FMath::Clamp(Cut, 0., Config.Traction.MaxCut);
        }
        State.Tc.Cut[I] = Cut;
        Out.TcCutWheel[I] = Cut;
        MaxTcCut = FMath::Max(MaxTcCut, Cut);
    }
    Out.TcCut = MaxTcCut;

    // ---- motor units: allocation, differential, tire forces, regen --------
    double TotalDriveW = 0., TotalRegenW = 0.;
    for (int32 U = 0; U < NumUnits; ++U)
    {
        if (UnitN[U] <= 0) continue;
        const FMotorUnit& Unit = Config.Motors[U];
        const int32 L = UnitW[U][0], R = UnitN[U] == 2 ? UnitW[U][1] : L;
        const int32 N = UnitN[U];
        const double Reduction = UnitReduction[U];
        const double Factor = UnitFactor[U];
        const double BaseSpeed = UnitBaseSpeed[U];
        const double Slope = UnitSlope[U];
        double TcCutUnit = 0., ExtCutUnit = 0.;
        for (int32 K = 0; K < N; ++K)
        {
            const int32 W = UnitW[U][K];
            TcCutUnit = FMath::Max(TcCutUnit, State.Tc.Cut[W]);
            ExtCutUnit = FMath::Max(ExtCutUnit, FMath::Clamp(SafeValue(Input.Assist.DriveCut[W], 0.), 0., 1.));
        }
        const double UnitScale = State.Launch.Scale * (1. - TcCutUnit) * (1. - ExtCutUnit);
        const double DemandU = BaseDemand * UnitScale;

        // Independent-motor torque vectoring: bias force between left and
        // right single-wheel motors on the same axle.
        double BiasForce = 0.;
        if (N == 1 && Config.bVectorAcrossIndependentAxles && Config.Mode.VectorLevel > 0.
            && Gas > Constants::VectorMinGasThreshold && Brake <= Constants::VectorMaxBrakeThreshold)
        {
            const int32 W = UnitW[U][0];
            const bool bLeft = (W % 2) == 0;
            const int32 Partner = bLeft ? W + 1 : W - 1;
            bool bHasPartner = false;
            for (int32 V = 0; V < NumUnits; ++V)
            {
                if (V == U || UnitN[V] != 1) continue;
                if (UnitW[V][0] == Partner) { bHasPartner = true; break; }
            }
            if (bHasPartner)
            {
                const double Mz = SafeValue(Input.Assist.YawMomentRequestNm, 0.) * Config.Mode.VectorLevel;
                BiasForce = (bLeft ? 1. : -1.) * Mz / (2. * FMath::Max(Constants::MinHalfTrackM, Config.HalfTrackM));
            }
        }

        const bool bOpen = Unit.Diff.Mode == FDifferentialConfig::EMode::Open;
        double CapBound;
        if (N == 1) CapBound = Capacity[L];
        else if (bOpen) CapBound = FMath::Min(Capacity[L], Capacity[R]);
        else CapBound = .5 * (Capacity[L] + Capacity[R]);
        const double StallT = Unit.Motor.Curve.TorqueAt(0.);
        double DemandBound = DemandU * StallT * Factor + BiasForce;
        double High = FMath::Min(CapBound, DemandBound);
        if (FMath::Min(SpeedW[L], SpeedW[R]) < Config.ReverseSpeedMps || WheelBudget <= 0.) High = 0.;
        High = FMath::Max(0., High);
        double Low = 0.;
        const double ShareBudget = WheelBudget * Share[U];
        const double RpmScale = Reduction * Constants::RadSToRpm / Radius;
        for (int32 J = 0; J < Constants::BisectMaxIterations && High - Low > Constants::BisectForceTolN; ++J)
        {
            const double Trial = .5 * (Low + High);
            const double TrialSpeed = FMath::Abs(BaseSpeed + Slope * Trial);
            const double Rpm = TrialSpeed * RpmScale;
            double LimitForce = DemandU * Unit.Motor.Curve.TorqueAt(Rpm) * Factor + BiasForce;
            if (LimitForce < 0.) LimitForce = 0.;
            if (Trial <= LimitForce && Trial * N * TrialSpeed <= ShareBudget) Low = Trial;
            else High = Trial;
        }

        // Differential split for two-wheel units; single-wheel units pass
        // their force straight through.
        double DriveL = Low, DriveR = Low;
        if (N == 2)
        {
            FDifferentialState DiffState;
            const FDifferentialOutput DiffOut = Split(Unit.Diff, &DiffState,
                2. * Low * Radius, SpeedW[L] / Radius, SpeedW[R] / Radius,
                Capacity[L] * Radius, Capacity[R] * Radius, Radius,
                SafeValue(Input.Assist.YawMomentRequestNm, 0.) * Config.Mode.VectorLevel,
                Config.HalfTrackM);
            DriveL = DiffOut.TorqueLeftNm / Radius;
            DriveR = DiffOut.TorqueRightNm / Radius;
            const int32 Axle = L < 2 ? 0 : 1;
            Out.DiffLockTorqueNm[Axle] = FMath::Max(Out.DiffLockTorqueNm[Axle], DiffOut.LockTorqueNm);
        }
        const double DriveWheels[2] = {DriveL, DriveR};
        for (int32 K = 0; K < N; ++K)
        {
            const int32 W = UnitW[U][K];
            FWheelOutput& WO = Out.Wheel[W];
            WO.DriveForceN = DriveWheels[K];
            WO.SlipRatio = Config.PeakSlipRatio * (WO.DriveForceN - BrakeN[W]) / FMath::Max(1., GripN[W]);
            WO.SlipDemand = RawSlip[W];
            WO.TreadMps = SpeedW[W] + Compliance[W] * (WO.DriveForceN - BrakeN[W]);
            WO.OmegaRad = WO.TreadMps / Radius;
            WO.DriveScale = UnitScale;
        }
        const double Tread = N == 2 ? .5 * (Out.Wheel[L].TreadMps + Out.Wheel[R].TreadMps)
            : Out.Wheel[L].TreadMps;
        const double Rpm = FMath::Abs(Tread) * RpmScale;
        Out.Motor[U].Rpm = Rpm;
        Out.Motor[U].Gear = State.Shift.Gear;
        Out.Motor[U].DriveScale = UnitScale;
        Out.Motor[U].BlipTorqueNm = State.Shift.BlipTorqueNm;

        // Regen blending: limited by the brake force actually transmitted by
        // the combined contact, motor torque, pack acceptance, SOC taper, a
        // deceleration ceiling and a low-speed fade.
        const double RegenLimit = RegenAcceptanceW(State.Energy, Config.Energy, Dt)
            * FMath::Clamp(Config.Mode.RegenStrength * SafeValue(Input.Assist.RegenScale, 1.), 0., Constants::RegenStrengthScaleMax);
        Out.RegenAcceptanceW = FMath::Max(Out.RegenAcceptanceW, RegenLimit);
        const double MotorLimit = Unit.Motor.Curve.TorqueAt(Rpm) * Reduction / (Radius * N);
        const double Available = FMath::Min3(MotorLimit,
            Share[U] * RegenLimit / (N * FMath::Max(1., Tread)),
            Share[U] * Config.Energy.PeakRegenG * VehicleMass * Config.Gravity / N);
        // Resolve longitudinal tire forces first; regen is checked against the
        // transmitted brake force below.
        for (int32 K = 0; K < N; ++K)
        {
            const int32 W = UnitW[U][K];
            FWheelOutput& WO = Out.Wheel[W];
            const double Request = WO.DriveForceN - BrakeN[W] - RollingN[W];
            double Fx, Fy, G;
            TourUltra::CombinedForces(GripN[W], Qy[W], Request, WO.Qx, Fx, Fy, G);
            WO.FxN = Fx;
            WO.LateralN = Fy;
            WO.GripN = GripN[W];
            WO.CapacityN = Capacity[W];
            WO.Qy = Qy[W];
            WO.CombinedG = G;
        }
        const double BrakeL = FMath::Clamp(-(Out.Wheel[L].FxN + RollingN[L]), 0., BrakeN[L]);
        const double BrakeR = FMath::Clamp(-(Out.Wheel[R].FxN + RollingN[R]), 0., BrakeN[R]);
        double Regen = FMath::Clamp(FMath::Min(BrakeL, BrakeR), 0., Available)
            * FMath::SmoothStep(0., Config.Energy.RegenBlendSpeedMps, Tread);
        Regen = FMath::Max(0., Regen);
        const double DriveShaft = Low / Factor;
        const double RegenShaft = Regen * N * Radius * Config.GearEfficiency / Reduction;
        Out.Motor[U].ShaftTorqueNm = DriveShaft - RegenShaft;
        Out.Motor[U].DriveTorqueNm = DriveShaft;
        Out.Motor[U].RegenTorqueNm = RegenShaft;
        Out.Motor[U].ShaftPowerW = Low * N * Tread;
        double UnitDriveW = 0., UnitRegenW = 0.;
        for (int32 K = 0; K < N; ++K)
        {
            const int32 W = UnitW[U][K];
            FWheelOutput& WO = Out.Wheel[W];
            WO.RegenForceN = Regen;
            WO.RegenTorqueNm = Regen * Radius;
            WO.DriveTorqueNm = WO.DriveForceN * Radius;
            WO.BrakeForceN = BrakeN[W];
            WO.BrakeTorqueNm = BrakeN[W] * Radius;
            WO.RollingForceN = RollingN[W];
            Out.DriveForceN += WO.DriveForceN;
            Out.BrakeForceN += WO.BrakeForceN;
            Out.RegenForceN += Regen;
            Out.RollingForceN += WO.RollingForceN;
            UnitDriveW += WO.DriveForceN * FMath::Abs(WO.TreadMps);
            UnitRegenW += Regen * FMath::Max(0., WO.TreadMps);
        }
        Out.Motor[U].DcPowerW = UnitDriveW / (Config.GearEfficiency * Config.InverterEfficiency)
            - UnitRegenW * Config.Energy.RegenEfficiency;
        TotalDriveW += UnitDriveW;
        TotalRegenW += UnitRegenW;
    }

    Out.MotorCount = NumUnits;
    Out.DriveW = TotalDriveW;
    Out.RegenW = TotalRegenW;
    Out.AuxW = Aux;
    Out.DcW = Aux + TotalDriveW / (Config.GearEfficiency * Config.InverterEfficiency)
        - TotalRegenW * Config.Energy.RegenEfficiency;
    AdvanceEnergy(State.Energy, Config.Energy, Out.DcW, TotalRegenW, Dt);
    Out.Soc = State.Energy.Soc;
    Out.BoostJ = State.Energy.BoostJ;
    Out.Derate = State.Energy.Derate;
    Out.DischargedJ = State.Energy.DischargedJ;
    Out.RecoveredJ = State.Energy.RecoveredJ;
    Out.NetDcJ = State.Energy.NetDcJ;

    // Drive-torque yaw moment (positive turns right). Torque vectoring and
    // split-axle asymmetry both show up here.
    Out.VectorYawMomentNm = Config.HalfTrackM * ((Out.Wheel[0].DriveForceN - Out.Wheel[1].DriveForceN)
        + (Out.Wheel[2].DriveForceN - Out.Wheel[3].DriveForceN));
    for (int32 I = 0; I < 4; ++I)
    {
        Out.BrakeDeltaNm[I] = SafeValue(Input.Assist.BrakeDeltaNm[I], 0.);
        State.LastSlipEstimate[I] = Out.Wheel[I].SlipRatio;
    }
    if (Brake > 0.)
        Out.Phase = Out.RegenForceN > Constants::EpsilonSmall ? EDrivePhase::Regen : EDrivePhase::Brake;
    else if (Out.DriveForceN > Constants::EpsilonSmall) Out.Phase = EDrivePhase::Drive;
    else Out.Phase = EDrivePhase::Coast;
    return Out;
}
}
