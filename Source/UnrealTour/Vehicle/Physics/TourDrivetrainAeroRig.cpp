#include "TourDrivetrainAeroRig.h"
#include "TourVehicle.h"
#include <cstring>

namespace TourDrivetrainAeroRig
{
namespace
{
    // SU7 geometry (metres). Matches TourCarBody SU7Layout and the aero map.
    constexpr double FrontArm = 1.55;
    constexpr double RearArm = 1.45;
    constexpr double WheelbaseM = FrontArm + RearArm;
    constexpr double HalfTrack = .85;
    constexpr double BoxLength = 4.88, BoxHeight = .66;
    constexpr double AngularDamping = .68;
    constexpr double SpanEps = 1.e-12;                         // dimensionless, linear crossing interpolation guard [Tuned]
    constexpr double ScheduleEpsS = 1.e-6;                     // s, phase schedule boundary tolerance [Tuned]
    constexpr double TerminalWindowEpsS = 1e-9;                // s, terminal speed averaging upper guard [Tuned]
    constexpr double RefMassKg = 1300.;                        // kg, TourVehicle CornerLoad mass-scale reference [Real]
    constexpr double BoxInertiaDivisor = 12.;                  // dimensionless, cuboid moment-of-inertia divisor [Real]
    constexpr double GravityMps2 = 9.81;                       // m/s^2, standard gravitational acceleration [Real]
    constexpr double StaticEquilibriumZM = .50;                // m, level static equilibrium chassis CG height [Real]
    constexpr double ContactSupportMaxZM = .62;                // m, maximum wheel-mount height maintaining road contact [Real]
    constexpr double AmbientCoolantTempC = 25.;                // C, closed-duct straight-line coolant temperature [Real]
    constexpr double MinValidHeightM = -.25;                   // m, lower chassis Z validity bound [Tuned]
    constexpr double MaxValidHeightM = 2.0;                    // m, upper chassis Z validity bound [Tuned]
    constexpr double StoppedSpeedMps = .05;                    // m/s, full-stop velocity threshold [Tuned]
    constexpr double KphPerMps = 3.6;                          // (km/h)/(m/s), SI speed unit conversion [Real]
    constexpr double TerminalAvgWindowS = 5.;                  // s, terminal speed averaging window before DriveEndS [Tuned]
    constexpr double Speed100Kph = 100.;                       // km/h, 0-100 acceleration & 100-0 brake crossing [Real]
    constexpr double Speed200Kph = 200.;                       // km/h, 0-200 acceleration & 200-0 brake crossing [Real]
    constexpr double Speed300Kph = 300.;                       // km/h, 0-300 acceleration crossing [Real]
    constexpr double Speed320Kph = 320.;                       // km/h, coast-down lower speed crossing [Real]
    constexpr double Speed350Kph = 350.;                       // km/h, 0-350 & coast-down upper speed crossing [Real]
    constexpr double QuarterMileM = 400.;                      // m, 400 m trap benchmark distance [Real]
    constexpr double RadToDegHalfTurn = 180.;                  // deg, radians-to-degrees conversion numerator [Real]

    struct FScalar
    {
        double T = 0., V = 0., X = 0.;
    };

    FScalar LerpSample(const FScalar& A, const FScalar& B, double Threshold, bool bRising, bool bUseX)
    {
        const double VA = bUseX ? A.X : A.V;
        const double VB = bUseX ? B.X : B.V;
        const double Span = VB - VA;
        const double U = FMath::Abs(Span) > SpanEps ? (Threshold - VA) / Span : 1.;
        FScalar R;
        R.T = FMath::Lerp(A.T, B.T, U);
        R.V = FMath::Lerp(A.V, B.V, U);
        R.X = FMath::Lerp(A.X, B.X, U);
        return R;
    }

    bool FindCrossing(const TArray<FRigSample>& Samples, int32 Begin, int32 End, double Threshold,
        bool bRising, bool bUseX, FScalar& Out)
    {
        const int32 N = Samples.Num();
        Begin = FMath::Max(0, Begin);
        End = FMath::Min(End, N);
        for (int32 I = Begin + 1; I < End; ++I)
        {
            const double A = bUseX ? Samples[I - 1].X : Samples[I - 1].Vx;
            const double B = bUseX ? Samples[I].X : Samples[I].Vx;
            const bool bHit = bRising ? (A < Threshold && B >= Threshold) : (A > Threshold && B <= Threshold);
            if (bHit)
            {
                FScalar SA{Samples[I - 1].Time, Samples[I - 1].Vx, Samples[I - 1].X};
                FScalar SB{Samples[I].Time, Samples[I].Vx, Samples[I].X};
                Out = LerpSample(SA, SB, Threshold, bRising, bUseX);
                return true;
            }
        }
        return false;
    }

    uint64 HashValue(uint64 Hash, double Value)
    {
        if (Value == 0.) Value = 0.; // canonicalise -0.0
        uint64 Bits = 0;
        std::memcpy(&Bits, &Value, sizeof(Bits));
        Hash ^= Bits;
        Hash *= 1099511628211ull;
        return Hash;
    }
}

FRigMetrics RunStraight(const FRigConfig& Config, TArray<FRigSample>* Trace)
{
    FRigMetrics M;
    M.Hz = Config.Hz;
    const double Dt = 1. / FMath::Max(1., Config.Hz);
    const int32 Steps = FMath::Max(1, FMath::CeilToInt32(Config.DurationS * Config.Hz));
    const double BodyMass = Config.Drivetrain.Mass;
    const double Scale = BodyMass / RefMassKg;
    const double Iyy = BodyMass * (BoxLength * BoxLength + BoxHeight * BoxHeight) / BoxInertiaDivisor;
    const double StaticFront = BodyMass * GravityMps2 * RearArm / (2. * WheelbaseM);
    const double StaticRear = BodyMass * GravityMps2 * FrontArm / (2. * WheelbaseM);
    double Static[4] = {StaticFront, StaticFront, StaticRear, StaticRear};

    // The shared corner model is preloaded by Static at zero travel, so the
    // level static equilibrium is chassis height 0.50 m and zero pitch.
    const double ThetaEq = 0.;
    const double ZEq = StaticEquilibriumZM;

    TArray<FRigSample> Local;
    TArray<FRigSample>& Samples = Trace ? *Trace : Local;
    Samples.Reset();
    if (Trace) Samples.Reserve(Steps + 1);
    else Samples.Reserve(Steps + 1);

    double X = 0., Z = Config.StartHeightM, Vx = 0., Vz = 0., Theta = 0., Omega = 0.;
    TourDrivetrain::FDrivetrainState State;
    TourDrivetrain::Reset(State, Config.Drivetrain, Config.InitialSoc);
    uint64 Digest = 1469598103934665603ull;
    bool bFinite = true, bStopped = false;
    double StopTime = 0.;
    bool bLaunchActivated = false, bLaunchAborted = false;
    double MaxTcCut = 0.;
    int32 FinalLaunchStage = 0, MaxGear = 1;

    for (int32 K = 0; K < Steps; ++K)
    {
        const double T = K * Dt;
        const double Seconds = T + ScheduleEpsS;
        double Pedal = 0., Brake = 0.;
        if (Config.FixedPedal >= 0.)
            Pedal = Seconds >= Config.DriveStartS ? FMath::Clamp(Config.FixedPedal, 0., 1.) : 0.;
        else
            Pedal = (Seconds >= Config.DriveStartS && Seconds < Config.DriveEndS) ? 1. : 0.;
        if (Config.FixedBrake >= 0.)
            Brake = Seconds >= Config.BrakeStartS ? FMath::Clamp(Config.FixedBrake, 0., 1.) : 0.;
        else if (Config.bBrakeEnabled)
            Brake = Seconds >= Config.BrakeStartS ? 1. : 0.;

        // Suspension travel and vertical wheel velocity at each mount.
        double Travel[4], Load[4], Arb[4] = {0., 0., 0., 0.};
        double FrontLoadSum = 0., LoadSum = 0.;
        const double SinT = FMath::Sin(Theta), CosT = FMath::Cos(Theta);
        TourDrivetrain::FDrivetrainInput In;
        In.Dt = Dt;
        In.Pedal = Pedal;
        In.Brake = Brake;
        In.VehicleSpeedMps = Vx;
        In.bLaunchArmed = Config.bLaunchArmed;
        for (int32 I = 0; I < 4; ++I)
        {
            const bool bFront = I < 2;
            const double ArmX = bFront ? FrontArm : -RearArm;
            const double MountX = X + ArmX * CosT;
            const double MountZ = Z + ArmX * SinT;
            const double VzMount = Vz + Omega * ArmX * CosT;
            const bool bSupported = MountZ <= ContactSupportMaxZM;
            double T1 = 0.;
            if (bSupported) T1 = FMath::Clamp(StaticEquilibriumZM - MountZ, -TourVehicle::TravelLimit, TourVehicle::TravelLimit);
            const auto Corner = TourVehicle::CornerLoad(Static[I], T1, -VzMount, Scale);
            Travel[I] = T1;
            Load[I] = bSupported ? Corner.Load : 0.;
            In.Wheel[I].SpeedMps = Vx;
            In.Wheel[I].LoadN = Load[I];
            In.Wheel[I].SlipAngleRad = 0.;
            In.Wheel[I].bAsphalt = bSupported;
            In.Wheel[I].GripScale = Config.GripScale;
            // Production averages the sampled capacity across substeps; a
            // single-sample flat-road step uses the same Grip() value.
            In.Wheel[I].MeanGripN = bSupported ? TourUltra::Grip(Load[I], true) : -1.;
        }
        TourVehicle::AntiRoll(Scale, Travel, Load, Arb);
        for (int32 I = 0; I < 4; ++I)
        {
            In.Wheel[I].LoadN = Load[I];
            In.Wheel[I].MeanGripN = Load[I] > 0. ? TourUltra::Grip(Load[I], true) : -1.;
        }
        LoadSum = 0.;
        FrontLoadSum = 0.;
        for (int32 I = 0; I < 4; ++I)
        {
            LoadSum += Load[I];
            if (I < 2) FrontLoadSum += Load[I];
        }

        const TourDrivetrain::FDrivetrainOutput Out = TourDrivetrain::Step(State, Config.Drivetrain, In);
        bLaunchActivated = bLaunchActivated || Out.bLaunchActive;
        bLaunchAborted = bLaunchAborted || Out.bLaunchAborted;
        MaxTcCut = FMath::Max(MaxTcCut, Out.TcCut);
        FinalLaunchStage = Out.LaunchStage;
        MaxGear = FMath::Max(MaxGear, Out.Gear);

        TourAero::FAeroState AeroState;
        AeroState.SpeedMps = Vx;
        if (Config.bUseAeroAttitude)
        {
            AeroState.RideHeightFrontM = Config.AeroRefRideFrontM + (Z - ZEq) + FrontArm * Theta;
            AeroState.RideHeightRearM = Config.AeroRefRideRearM + (Z - ZEq) - RearArm * Theta;
        }
        else
        {
            AeroState.RideHeightFrontM = Config.AeroRefRideFrontM;
            AeroState.RideHeightRearM = Config.AeroRefRideRearM;
        }
        AeroState.PitchRad = Theta;
        AeroState.CoolantTempC = AmbientCoolantTempC;
        const TourAero::FAeroOutput Aero = TourAero::Evaluate(AeroState, Config.Aero);

        double FxTotal = -Aero.DragN;
        double FzTotal = -BodyMass * GravityMps2 - Aero.DownforceN;
        double Moment = 0.;
        for (int32 I = 0; I < 4; ++I)
        {
            const double ArmX = I < 2 ? FrontArm : -RearArm;
            const double Fx = Out.Wheel[I].FxN;
            FxTotal += Fx;
            FzTotal += Load[I];
            Moment += ArmX * Load[I] + Z * Fx;
        }
        // Downforce applied at each axle; at 40/60 this is equivalent to the
        // production center of pressure 0.25 m behind the CG.
        Moment += -FrontArm * Aero.FrontDownN + RearArm * Aero.RearDownN;

        const double Ax = FxTotal / BodyMass;
        FRigSample S;
        S.Time = T;
        S.X = X;
        S.Z = Z;
        S.Vx = Vx;
        S.Vz = Vz;
        S.Theta = Theta;
        S.Ax = Ax;
        S.Pedal = Pedal;
        S.Brake = Brake;
        S.DriveN = Out.DriveForceN;
        S.BrakeN = Out.BrakeForceN;
        S.RegenN = Out.RegenForceN;
        S.RollingN = Out.RollingForceN;
        S.DragN = Aero.DragN;
        S.DownN = Aero.DownforceN;
        S.FrontDownN = Aero.FrontDownN;
        S.RearDownN = Aero.RearDownN;
        S.TotalLoadN = LoadSum;
        S.FrontLoadN = FrontLoadSum;
        S.Soc = Out.Soc;
        S.DcW = Out.DcW;
        S.RegenW = Out.RegenW;
        S.LimitW = Out.LimitW;
        S.Gear = Out.Gear;
        S.ShiftCut = Out.ShiftCut;
        S.TcCut = Out.TcCut;
        S.LaunchScale = Out.LaunchScale;
        S.MaxTravelM = FMath::Max(FMath::Abs(Travel[0]), FMath::Abs(Travel[2]));
        S.YawMomentNm = Out.VectorYawMomentNm;
        Samples.Add(S);

        // Digest over the state and forces so repeat runs can be compared.
        Digest = HashValue(Digest, T);
        Digest = HashValue(Digest, X);
        Digest = HashValue(Digest, Z);
        Digest = HashValue(Digest, Vx);
        Digest = HashValue(Digest, Vz);
        Digest = HashValue(Digest, Theta);
        Digest = HashValue(Digest, Omega);
        Digest = HashValue(Digest, Out.DcW);
        Digest = HashValue(Digest, Out.DriveForceN);
        Digest = HashValue(Digest, Out.Soc);
        Digest = HashValue(Digest, double(Out.Gear));

        if (!FMath::IsFinite(FxTotal) || !FMath::IsFinite(FzTotal) || !FMath::IsFinite(Moment)
            || !FMath::IsFinite(Vx) || !FMath::IsFinite(Z) || !FMath::IsFinite(Theta)
            || !FMath::IsFinite(Out.Soc) || !FMath::IsFinite(Out.DcW))
        {
            bFinite = false;
            break;
        }
        if (Z < MinValidHeightM || Z > MaxValidHeightM || FMath::Abs(Theta) > .5)
        {
            M.bValid = false;
            break;
        }

        // Advance the rigid body exactly one force application per outer step.
        Vx += (FxTotal / BodyMass) * Dt;
        X += Vx * Dt;
        Vz += ((FzTotal) / BodyMass) * Dt;
        Z += Vz * Dt;
        const double Alpha = Moment / Iyy;
        Omega += Alpha * Dt;
        Omega *= 1. - AngularDamping * Dt;
        Theta += Omega * Dt;

        if (Brake > .5 && Vx < StoppedSpeedMps && !bStopped)
        {
            bStopped = true;
            StopTime = T + Dt;
            if (Config.FixedBrake < 0.) break;
        }
    }

    M.bFinite = bFinite;
    M.bValid = M.bValid && bFinite;
    M.bStopped = bStopped;
    M.Digest = Digest;
    M.Duration = Steps * Dt;
    M.EndSoc = State.Energy.Soc;
    M.DischargedJ = State.Energy.DischargedJ;
    M.RecoveredJ = State.Energy.RecoveredJ;
    M.NetDcJ = State.Energy.NetDcJ;
    M.bLaunchActivated = bLaunchActivated;
    M.bLaunchAborted = bLaunchAborted;
    M.MaxTcCut = MaxTcCut;
    M.FinalLaunchStage = FinalLaunchStage;
    M.MaxGear = MaxGear;

    if (!bFinite || Samples.Num() == 0)
    {
        M.bValid = false;
        return M;
    }

    // Drive window: first sample with throttle, last sample of continuous throttle.
    int32 DriveBegin = INDEX_NONE, DriveEnd = INDEX_NONE;
    for (int32 I = 0; I < Samples.Num(); ++I)
    {
        if (Samples[I].Pedal > .5)
        {
            if (DriveBegin == INDEX_NONE) DriveBegin = I;
            DriveEnd = I + 1;
        }
    }
    int32 BrakeBegin = INDEX_NONE, BrakeEnd = Samples.Num();
    for (int32 I = 0; I < Samples.Num(); ++I)
    {
        if (Samples[I].Brake > .5)
        {
            if (BrakeBegin == INDEX_NONE) BrakeBegin = I;
            if (bStopped && Samples[I].Vx < StoppedSpeedMps) { BrakeEnd = I + 1; break; }
        }
    }
    int32 CoastBegin = INDEX_NONE, CoastEnd = INDEX_NONE;
    for (int32 I = 0; I < Samples.Num(); ++I)
    {
        const bool bCoast = Samples[I].Pedal < .5 && Samples[I].Brake < .5;
        const double TT = Samples[I].Time + ScheduleEpsS;
        if (bCoast && TT >= Config.DriveEndS && (BrakeBegin == INDEX_NONE || I < BrakeBegin))
        {
            if (CoastBegin == INDEX_NONE) CoastBegin = I;
            CoastEnd = I + 1;
        }
    }

    // Peak and terminal speed.
    for (const FRigSample& S : Samples) M.PeakKph = FMath::Max(M.PeakKph, S.Vx * KphPerMps);
    if (DriveBegin != INDEX_NONE)
    {
        M.DriveStartS = Samples[DriveBegin].Time;
        double Sum = 0.;
        int32 Count = 0;
        const double EndT = Config.DriveEndS;
        for (int32 I = DriveBegin; I < DriveEnd; ++I)
        {
            if (Samples[I].Time >= EndT - TerminalAvgWindowS - ScheduleEpsS && Samples[I].Time < EndT - ScheduleEpsS + TerminalWindowEpsS)
            {
                Sum += Samples[I].Vx;
                ++Count;
            }
        }
        if (Count > 0) M.TerminalKph = Sum / Count * KphPerMps;
        else M.TerminalKph = Samples[FMath::Max(DriveBegin, DriveEnd - 1)].Vx * KphPerMps;
        // Crossings in the drive window.
        const FScalar Start{Samples[DriveBegin].Time, Samples[DriveBegin].Vx, Samples[DriveBegin].X};
        FScalar C;
        if (FindCrossing(Samples, DriveBegin, DriveEnd, Speed100Kph / KphPerMps, true, false, C))
            M.To100 = C.T - Start.T;
        if (FindCrossing(Samples, DriveBegin, DriveEnd, Speed200Kph / KphPerMps, true, false, C))
            M.To200 = C.T - Start.T;
        if (FindCrossing(Samples, DriveBegin, DriveEnd, Speed300Kph / KphPerMps, true, false, C))
            M.To300 = C.T - Start.T;
        if (FindCrossing(Samples, DriveBegin, DriveEnd, Speed350Kph / KphPerMps, true, false, C))
            M.To350 = C.T - Start.T;
        if (FindCrossing(Samples, DriveBegin, DriveEnd, Start.X + QuarterMileM, true, true, C))
        {
            M.Time400 = C.T - Start.T;
            M.TrapKph = C.V * KphPerMps;
        }
    }

    // Braking distances and stop.
    if (BrakeBegin != INDEX_NONE && BrakeEnd > BrakeBegin)
    {
        const FRigSample& Stop = Samples[BrakeEnd - 1];
        M.StopTimeS = Stop.Time;
        FScalar C;
        if (FindCrossing(Samples, BrakeBegin, BrakeEnd, Speed100Kph / KphPerMps, false, false, C))
            M.Brake100 = Stop.X - C.X;
        if (FindCrossing(Samples, BrakeBegin, BrakeEnd, Speed200Kph / KphPerMps, false, false, C))
            M.Brake200 = Stop.X - C.X;
        M.StopDistance = Stop.X - Samples[BrakeBegin].X;
    }

    // Coast-down metrics.
    if (CoastBegin != INDEX_NONE && CoastEnd > CoastBegin + 1)
    {
        M.Coast10M = Samples[CoastEnd - 1].X - Samples[CoastBegin].X;
        if (BrakeBegin != INDEX_NONE)
            M.Coast10Kph = Samples[BrakeBegin].Vx * KphPerMps;
        else
            M.Coast10Kph = Samples[CoastEnd - 1].Vx * KphPerMps;
        FScalar A, B;
        const bool bA = FindCrossing(Samples, CoastBegin, CoastEnd, Speed350Kph / KphPerMps, false, false, A);
        const bool bB = FindCrossing(Samples, CoastBegin, CoastEnd, Speed320Kph / KphPerMps, false, false, B);
        if (bA && bB) M.Coast350_320S = B.T - A.T;
    }

    int32 PreviousGear = Samples[0].Gear;
    for (const FRigSample& S : Samples)
    {
        M.PeakDcW = FMath::Max(M.PeakDcW, S.DcW);
        M.PeakRegenW = FMath::Max(M.PeakRegenW, S.RegenW);
        M.MaxPitchDeg = FMath::Max(M.MaxPitchDeg, FMath::Abs(S.Theta) * RadToDegHalfTurn / UE_DOUBLE_PI);
        M.MaxDownN = FMath::Max(M.MaxDownN, S.DownN);
        M.MaxDragN = FMath::Max(M.MaxDragN, S.DragN);
        const double RideF = Config.AeroRefRideFrontM + (S.Z - ZEq) + FrontArm * S.Theta;
        const double RideR = Config.AeroRefRideRearM + (S.Z - ZEq) - RearArm * S.Theta;
        M.MinRideM = FMath::Min(M.MinRideM, FMath::Min(RideF, RideR));
        if (S.Gear != PreviousGear) { ++M.GearShifts; PreviousGear = S.Gear; }
    }
    if (M.MinRideM > Constants::SentinelMinRideCheckM) M.MinRideM = Config.AeroRefRideFrontM;
    return M;
}

FString TraceCsvHeader()
{
    return TEXT("time_s,x_m,z_m,vx_mps,vz_mps,theta_rad,ax_mps2,throttle,brake,drive_N,brake_N,regen_N,"
        "rolling_N,drag_N,down_N,front_down_N,rear_down_N,total_load_N,front_load_N,soc,dc_W,regen_W,"
        "limit_W,gear,shift_cut,tc_cut,launch_scale,max_travel_m,drive_yaw_Nm");
}

FString TraceCsvRow(const FRigSample& S)
{
    return FString::Printf(TEXT("%.8f,%.6f,%.6f,%.6f,%.6f,%.7f,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f,"
        "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.9f,%.3f,%.3f,%.3f,%.0f,%.5f,%.5f,%.5f,%.6f,%.3f"),
        S.Time, S.X, S.Z, S.Vx, S.Vz, S.Theta, S.Ax, S.Pedal, S.Brake, S.DriveN, S.BrakeN, S.RegenN,
        S.RollingN, S.DragN, S.DownN, S.FrontDownN, S.RearDownN, S.TotalLoadN, S.FrontLoadN, S.Soc,
        S.DcW, S.RegenW, S.LimitW, S.Gear, S.ShiftCut, S.TcCut, S.LaunchScale, S.MaxTravelM, S.YawMomentNm);
}
}
