#include "TourTireBrakeSim.h"

namespace TourTireBrakeSim
{
namespace
{
constexpr double Mass = TourUltra::FSpec::Mass;
constexpr double Ratio = Mass / 1300.;
constexpr double Radius = TourUltra::FSpec::Radius;
const FVector InertiaVector(
    Mass * (1.96 * 1.96 + .66 * .66) / 12.,
    Mass * (4.88 * 4.88 + .66 * .66) / 12.,
    Mass * (4.88 * 4.88 + 1.96 * 1.96) / 12.);

TourContact::FBody RestBody(double HeightM, double SpeedMps)
{
    TourContact::FBody B;
    B.X = FVector(0., 0., HeightM);
    B.V = FVector(SpeedMps, 0., 0.);
    B.W = FVector::ZeroVector;
    B.R = FQuat::Identity;
    B.Moment = InertiaVector;
    B.Gravity = -9.81;
    return B;
}
}

FSimConfig FSimConfig::ProductionCompat()
{
    FSimConfig C;
    C.Mode = ESimMode::ProductionCompat;
    C.Combined = TourTire::ECombinedMode::LateralPriority;
    C.bAbs = false;
    C.TireParams = TourTire::ProductionCompatParams();
    C.BrakeSpec = TourBrakes::FBrakeSpec::ProductionCompat();
    return C;
}

FSimConfig FSimConfig::TireV2()
{
    FSimConfig C;
    C.Mode = ESimMode::TireV2;
    C.Combined = TourTire::ECombinedMode::FrictionEllipse;
    C.bAbs = true;
    C.TireParams = TourTire::ProductionCompatParams();
    C.BrakeSpec = TourBrakes::FBrakeSpec{};
    return C;
}

void InitSimState(FSimState& State, const FSimConfig& Config, double SpeedMps, double HeightM)
{
    State = FSimState{};
    State.Body = RestBody(HeightM, SpeedMps);
    for (int32 I = 0; I < 4; ++I)
        TourTire::InitWheelState(State.Wheels[I], Config.TireParams, SpeedMps, Radius);
    TourBrakes::ResetState(State.Brakes, Config.BrakeSpec);
}

FSimStepOutput StepSim(FSimState& State, const FSimConfig& Config,
    const FSimControls& Controls, double Dt)
{
    FSimStepOutput Out;
    if (!FMath::IsFinite(Dt) || !(Dt > 0.)) return Out;

    const bool bCompat = Config.Mode == ESimMode::ProductionCompat;
    const int32 N = bCompat
        ? 8
        : FMath::Clamp(FMath::CeilToInt32(Dt / (1. / 960.)), 8, 32);
    const double H = Dt / double(N);
    const double Stop = FMath::Clamp(Controls.Brake, 0., 1.);
    const double Handbrake = FMath::Clamp(Controls.Handbrake, 0., 1.);
    const double SinSteer = FMath::Sin(FMath::DegreesToRadians(Controls.SteerDeg));
    const double CosSteer = FMath::Cos(FMath::DegreesToRadians(Controls.SteerDeg));

    // Drive torque is computed once per outer step from the persistent body so
    // speed-hold tests are deterministic across frame rates.
    double DriveTorqueWheel[4] = {};
    if (Controls.SpeedHoldMps >= 0.)
    {
        const FVector Fwd = State.Body.R.GetForwardVector();
        const FVector Fwd2 = FVector(Fwd.X, Fwd.Y, 0.).GetSafeNormal();
        const double U = State.Body.V | Fwd2;
        const double Error = Controls.SpeedHoldMps - U;
        State.SpeedIntegral = FMath::Clamp(State.SpeedIntegral + Error * Dt, -4., 4.);
        const double ForceCmd = FMath::Clamp(Config.SpeedHoldKp * Error + Config.SpeedHoldKi * State.SpeedIntegral, -6000., 12000.);
        const double TotalTorque = ForceCmd * Radius;
        DriveTorqueWheel[0] = DriveTorqueWheel[1] = .4 * TotalTorque / 2.;
        DriveTorqueWheel[2] = DriveTorqueWheel[3] = .6 * TotalTorque / 2.;
    }
    else if (Controls.Pedal > 0.)
    {
        const double Gas = FMath::Clamp(Controls.Pedal, 0., 1.);
        for (int32 I = 0; I < 4; ++I)
            DriveTorqueWheel[I] = Gas * (I < 2 ? Config.MaxDriveTorqueFrontNm : Config.MaxDriveTorqueRearNm);
    }

    const TourTire::FParams& P = Config.TireParams;
    TourContact::FBody Pred = State.Body;
    FVector SumForce = FVector::ZeroVector;
    FVector SumTorque = FVector::ZeroVector;
    FWheelTelemetry LastWheel[4];
    double LastBrakeTorque = 0., LastRegenTorque = 0., LastRegenPower = 0.;

    for (int32 J = 0; J < N; ++J)
    {
        const FVector Forward = Pred.R.GetForwardVector();
        const FVector Back = Forward.GetSafeNormal2D();
        const FVector Front(Back.X * CosSteer - Back.Y * SinSteer, Back.X * SinSteer + Back.Y * CosSteer, 0.);

        FVector Arm[4];
        double TravelAll[4] = {}, LoadAll[4] = {}, SlipAll[4] = {}, SpeedU[4] = {};
        bool SupportedAll[4] = {};
        double LateralAll[4] = {};
        for (int32 I = 0; I < 4; ++I)
        {
            Arm[I] = Pred.R.RotateVector(.01 * SU7Layout.Axle(I));
            const FVector Mount = Pred.X + Arm[I];
            const FVector Speed = Pred.V + (Pred.W ^ Arm[I]);
            // Flat ground at Z = 0, same midpoint quadrature as TourContact::Solve.
            FVector Ground = Mount + Speed * (.5 * H);
            Ground.Z = 0.;
            const double Raw = .50 + Ground.Z - Mount.Z - Speed.Z * (.5 * H);
            const bool bSupported = Raw >= -.12 && Raw < .50;
            const double Travel = FMath::Clamp(Raw, -.12, .12);
            const double Static = Mass * 9.81 * (I < 2 ? SU7Layout.Rear : SU7Layout.Front) / (2. * SU7Layout.Base());
            const double Vcomp = -Speed.Z;
            const auto Corner = TourVehicle::CornerLoad(Static, Travel, Vcomp, Ratio);
            SupportedAll[I] = bSupported;
            TravelAll[I] = Travel;
            LoadAll[I] = bSupported ? Corner.Load : 0.;
            Arm[I].Z = bSupported ? Ground.Z - Pred.X.Z : Arm[I].Z - .62;
            const FVector At = Pred.V + (Pred.W ^ Arm[I]);
            const FVector Long = I < 2 ? Front : Back;
            const FVector Lat = FVector::UpVector ^ Long;
            const double U = At | Long;
            SpeedU[I] = U;
            SlipAll[I] = TourVehicle::SlipAngle(Long.X * At.Y - Long.Y * At.X, U);
            LateralAll[I] = At | Lat;
        }
        double ArbAll[4] = {};
        TourVehicle::AntiRoll(Ratio, TravelAll, LoadAll, ArbAll);

        FVector Force = FVector::ZeroVector;
        FVector Torque = FVector::ZeroVector;
        // Aero drag/downforce and 40 % front center of pressure, matching the
        // production TourContact::Solve force application exactly.
        const double AirSpeed = Pred.V.Size2D();
        const FVector Aero = -Pred.R.GetUpVector() * TourUltra::Downforce(AirSpeed);
        Force += Aero - Pred.V.GetSafeNormal2D() * TourUltra::Drag(AirSpeed);
        Torque += (Pred.R.GetForwardVector() * (.01 * (.4 * SU7Layout.Base() - SU7Layout.Rear))) ^ Aero;

        TourTire::FInputs TireInputs[4];
        TourTire::FOutputs PrelimOut[4];
        TourBrakes::FBrakeOutput BrakeOut;
        if (!bCompat)
        {
            TourBrakes::FBrakeInput BI;
            BI.Pedal = Stop;
            BI.Handbrake = Handbrake;
            BI.SpeedMps = Pred.V.Size2D();
            BI.RadiusM = Radius;
            for (int32 I = 0; I < 4; ++I)
            {
                TourTire::FInputs& TI = TireInputs[I];
                TI.LoadN = LoadAll[I];
                TI.ForwardSpeed = SpeedU[I];
                TI.LateralSpeed = LateralAll[I];
                TI.SlipAngle = SlipAll[I];
                TI.CamberRad = Config.CamberRad;
                TI.ToeRad = Config.ToeRad;
                TI.Wetness = Config.Wetness;
                TI.Surface = Config.Surface;
                TI.GripScale = Config.GripScale;
                const double Denom = FMath::Max(FMath::Abs(SpeedU[I]), FMath::Max(P.SlipSpeedFloorMps, .1));
                const double SlipNow = FMath::Clamp((State.Wheels[I].Omega * Radius - SpeedU[I]) / Denom,
                    -P.MaxSlipRatio, P.MaxSlipRatio);
                TI.SlipRatio = SlipNow;
                PrelimOut[I] = TourTire::EvaluateSteadyWithState(
                    State.Wheels[I].Tire, TI, P, Config.Combined);
                const double Qy = -PrelimOut[I].SlipAngleEff / FMath::Max(P.PeakSlipAngle, 1.e-5);
                const double CapacityN = FMath::Max(0., PrelimOut[I].GripN * TourTire::LongitudinalLimit(Qy, P));
                BI.WheelSlipRatio[I] = SlipNow;
                BI.WheelSpeedMps[I] = State.Wheels[I].Omega * Radius;
                BI.bAbsEnabled[I] = Config.bAbs;
                BI.TireLongitudinalCapacityN[I] = CapacityN;
                BI.AvailableRegenTorqueNm[I] = Config.RegenAvailablePerWheel[I] > 0.
                    ? Config.RegenAvailablePerWheel[I] : Config.AvailableRegenTorqueNm;
                BI.EscTorqueDeltaNm[I] = Config.EscTorqueDeltaNm[I];
            }
            // Brake state advances exactly once per physics interval for all four wheels.
            BrakeOut = TourBrakes::Step(State.Brakes, Config.BrakeSpec, BI, H);
        }
        double IntervalBrakeTorque = 0., IntervalRegenTorque = 0., IntervalRegenPower = 0.;
        for (int32 I = 0; I < 4; ++I)
        {
            const FVector Long = I < 2 ? Front : Back;
            const FVector Lat = FVector::UpVector ^ Long;
            const double Load = LoadAll[I];
            const double Slip = SlipAll[I];
            const double U = SpeedU[I];
            double FxTotal = 0., FyTotal = 0.;
            FWheelTelemetry T;
            T.LoadN = Load;
            T.SlipAngleRad = Slip;
            T.bSupported = SupportedAll[I];

            if (bCompat)
            {
                // Production-compatible force request path: lateral-priority
                // ellipse with calibrated caps and rolling resistance.
                const double GripN = TourTire::GripAtLoad(Load, Config.Surface, Config.Wetness, P)
                    * FMath::Clamp(Config.GripScale, 0., 1.);
                const double Qy = -Slip / FMath::Max(P.PeakSlipAngle, 1.e-5);
                const double Capacity = GripN * TourTire::LongitudinalLimit(Qy, P);
                const double Direction = FMath::Clamp(U / .6, -1., 1.);
                const double BrakeCapacity = (I < 2 ? 4500. : 2500.) / Radius;
                const double BrakeN = Direction * FMath::Min(Stop * BrakeCapacity, Capacity);
                const double Crr = TourTire::SurfaceRollingResistance(Config.Surface, Config.Wetness, P);
                const double RollingN = Direction * FMath::Min(Crr * Load, FMath::Max(0., Capacity - FMath::Abs(BrakeN)));
                const double DriveN = DriveTorqueWheel[I] / Radius;
                const double Request = DriveN - BrakeN - RollingN;
                double Qx, Fx, Fy, G;
                TourTire::CombinedForcesRequest(GripN, Qy, Request, Qx, Fx, Fy, G, P);
                FxTotal = Fx;
                FyTotal = Fy;
                T.GripN = GripN;
                T.Mu = Load > 1. ? GripN / Load : 0.;
                T.Fx = Fx;
                T.Fy = Fy;
                T.Utilization = GripN > 1. ? FMath::Sqrt(Fx * Fx + Fy * Fy) / GripN : 0.;
                T.SlipRatio = GripN > 1. ? P.PeakSlipRatio * (DriveN - BrakeN) / FMath::Max(1., GripN) : 0.;
                T.SlipRatioMeasured = T.SlipRatio;
                T.Omega = Radius > 0. ? U / Radius : 0.;
                T.WheelSpeedMps = U;
                T.BrakeTorqueNm = FMath::Abs(BrakeN) * Radius;
                T.TempC = 85.;
                T.DiscTempC = 40.;
                T.Fade = 1.;
                T.AbsScale = 1.;
                T.ThermalScale = 1.;
                T.WearScale = 1.;
                T.PressureScale = 1.;
            }
            else
            {
                const double BrakeTorque = BrakeOut.TorqueNm[I] + BrakeOut.RegenTorqueNm[I];

                const TourTire::FOutputs TO = TourTire::StepWheel(State.Wheels[I],
                    Config.WheelInertiaKgM2, Radius, TireInputs[I], DriveTorqueWheel[I], BrakeTorque,
                    P, Config.Combined, H);

                // Rolling resistance acts inside the same friction circle as
                // the slip force, matching TourUltra's capped rolling request.
                FxTotal = TO.Fx + TO.RollingResistanceN;
                FyTotal = TO.Fy;
                if (TO.GripN > 1.)
                {
                    const double Mag = FMath::Sqrt(FxTotal * FxTotal + FyTotal * FyTotal);
                    if (Mag > TO.GripN)
                    {
                        const double Scale = TO.GripN / Mag;
                        FxTotal *= Scale;
                        FyTotal *= Scale;
                    }
                }
                T.SlipRatio = TO.SlipRatioEff;
                T.SlipRatioMeasured = TO.SlipRatioMeasured;
                T.Fx = TO.Fx;
                T.Fy = TO.Fy;
                T.GripN = TO.GripN;
                T.Mu = TO.Mu;
                T.Utilization = TO.Utilization;
                T.ThermalScale = TO.ThermalScale;
                T.WearScale = TO.WearScale;
                T.PressureScale = TO.PressureScale;
                T.AlignTorqueNm = TO.AlignTorqueNm;
                T.SlipPowerW = TO.SlipPowerW;
                T.TempC = State.Wheels[I].Tire.TreadC;
                T.Wear = State.Wheels[I].Tire.Wear;
                T.Grain = State.Wheels[I].Tire.Grain;
                T.PressureKPa = State.Wheels[I].Tire.PressureKPa;
                T.Omega = State.Wheels[I].Omega;
                T.WheelSpeedMps = State.Wheels[I].Omega * Radius;
                T.BrakeTorqueNm = BrakeOut.TorqueNm[I];
                T.RegenTorqueNm = BrakeOut.RegenTorqueNm[I];
                T.DiscTempC = BrakeOut.DiscTempC[I];
                T.Fade = BrakeOut.Fade[I];
                T.AbsScale = BrakeOut.AbsScale[I];
                T.EscTorqueNm = BrakeOut.EscTorqueNm[I];
                T.bLocked = TO.bWheelLocked;
                T.bAbsActive = BrakeOut.bAbsActive[I];
                IntervalBrakeTorque += BrakeOut.TorqueNm[I];
                IntervalRegenTorque += BrakeOut.RegenTorqueNm[I];
                IntervalRegenPower += BrakeOut.RegenTorqueNm[I] * FMath::Max(0., State.Wheels[I].Omega);
            }
            LastWheel[I] = T;

            const FVector F = Long * FxTotal + Lat * FyTotal + FVector::UpVector * Load;
            Force += F;
            Torque += Arm[I] ^ F;
        }
        LastBrakeTorque = IntervalBrakeTorque;
        LastRegenTorque = IntervalRegenTorque;
        LastRegenPower = IntervalRegenPower;

        SumForce += Force / double(N);
        SumTorque += Torque / double(N);
        if (J + 1 < N) Pred.Advance(Force, Torque, H);
    }

    Out.Force = SumForce;
    Out.Torque = SumTorque;
    Out.SpeedMps = State.Body.V.Size2D();
    double TotalLoad = 0., FrontLoad = 0.;
    for (int32 I = 0; I < 4; ++I)
    {
        Out.Wheel[I] = LastWheel[I];
        TotalLoad += LastWheel[I].LoadN;
        if (I < 2) FrontLoad += LastWheel[I].LoadN;
    }
    Out.FrontLoadShare = TotalLoad > 1. ? FrontLoad / TotalLoad : 0.;
    Out.TotalBrakeTorqueNm = LastBrakeTorque;
    Out.TotalRegenTorqueNm = LastRegenTorque;
    Out.RegenPowerW = LastRegenPower;

    State.Body.Advance(Out.Force, Out.Torque, Dt);
    State.Time += Dt;
    return Out;
}

FStraightBrakeResult RunStraightBrake(double StartKph, double Hz, const FSimConfig& Config,
    const FSimControls& Controls, double MaxSeconds)
{
    FStraightBrakeResult R;
    if (!(Hz > 0.) || !(StartKph > 0.)) return R;
    FSimState S;
    InitSimState(S, Config, StartKph / 3.6);
    const double X0 = S.Body.X.X;
    const double Dt = 1. / Hz;
    FSimControls C = Controls;
    if (C.Brake <= 0.) C.Brake = 1.;
    C.SpeedHoldMps = -1.;
    const int32 MaxSteps = FMath::Clamp(FMath::CeilToInt32(MaxSeconds * Hz), 1, 200000);
    for (int32 K = 0; K < MaxSteps; ++K)
    {
        const double SpeedBefore = S.Body.V.Size2D();
        const FSimStepOutput O = StepSim(S, Config, C, Dt);
        const double SpeedAfter = S.Body.V.Size2D();
        double SumLoad = 0., FrontLoad = 0.;
        for (int32 I = 0; I < 4; ++I)
        {
            const auto& W = O.Wheel[I];
            if (!FMath::IsFinite(W.LoadN) || !FMath::IsFinite(W.Fx) || !FMath::IsFinite(W.Fy))
                R.bFinite = false;
            R.PeakLoadN = FMath::Max(R.PeakLoadN, W.LoadN);
            if (W.bSupported || W.LoadN > 0.)
                R.MinLoadN = FMath::Min(R.MinLoadN, W.LoadN);
            R.PeakDiscTempC = FMath::Max(R.PeakDiscTempC, W.DiscTempC);
            R.MinFade = FMath::Min(R.MinFade, W.Fade);
            R.MaxBrakePowerW = FMath::Max(R.MaxBrakePowerW, FMath::Abs(W.BrakeTorqueNm * W.WheelSpeedMps / Radius));
            if (W.bAbsActive) R.bAbsActive = true;
            if (SpeedBefore > 5. && W.LoadN > 10.)
            {
                const double RatioSpeed = FMath::Abs(W.Omega) * Radius / FMath::Max(SpeedBefore, 1.e-6);
                R.MinOmegaRatioMove = FMath::Min(R.MinOmegaRatioMove, RatioSpeed);
                const double SlipAbs = FMath::Max(0., -W.SlipRatioMeasured);
                R.MaxSlipMove = FMath::Max(R.MaxSlipMove, SlipAbs);
                R.MeanSlipMove += SlipAbs;
                R.SlipSamples += 1;
                if (W.bLocked) R.bLockedMove = true;
            }
            SumLoad += W.LoadN;
            if (I < 2) FrontLoad += W.LoadN;
        }
        if (SumLoad > 1.)
        {
            const double Share = FrontLoad / SumLoad;
            R.PeakFrontShare = FMath::Max(R.PeakFrontShare, Share);
            R.MinFrontShare = FMath::Min(R.MinFrontShare, Share);
        }
        R.PeakPitchDeg = FMath::Max(R.PeakPitchDeg, FMath::Abs(S.Body.R.Rotator().Pitch));
        R.TimeS = S.Time;
        R.DistanceM = S.Body.X.X - X0;
        if (!FMath::IsFinite(S.Body.X.X) || !FMath::IsFinite(S.Body.V.X))
        {
            R.bFinite = false;
            break;
        }
        if (FMath::Abs(S.Body.V.X) <= .05 && SpeedAfter <= .05) break;
    }
    if (R.SlipSamples > 0) R.MeanSlipMove /= double(R.SlipSamples);
    return R;
}

FCornerResult RunSteadyCorner(const FSimConfig& Config, double SpeedMps, double SteerDeg,
    double Seconds, double Hz)
{
    FCornerResult R;
    if (!(Hz > 0.) || !(SpeedMps > 0.)) return R;
    FSimState S;
    InitSimState(S, Config, SpeedMps);
    const double Dt = 1. / Hz;
    const int32 Steps = FMath::Clamp(FMath::CeilToInt32(Seconds * Hz), 1, 200000);
    const int32 Window = FMath::Max(1, int32(double(Hz)));
    double SumAy = 0., PeakAy = 0., SumYaw = 0., SumSlip = 0., SumFSlip = 0., SumRSlip = 0., SumSpeed = 0.;
    int32 Samples = 0;
    FSimControls C;
    C.SteerDeg = SteerDeg;
    C.SpeedHoldMps = SpeedMps;
    for (int32 K = 0; K < Steps; ++K)
    {
        const FSimStepOutput O = StepSim(S, Config, C, Dt);
        for (int32 I = 0; I < 4; ++I)
        {
            const auto& W = O.Wheel[I];
            if (!FMath::IsFinite(W.Fy) || !FMath::IsFinite(W.LoadN)) R.bFinite = false;
            R.PeakLoadN = FMath::Max(R.PeakLoadN, W.LoadN);
            R.MaxUtilization = FMath::Max(R.MaxUtilization, W.Utilization);
        }
        const double Yaw = S.Body.W.Z;
        const double Ay = Yaw * S.Body.V.Size2D();
        PeakAy = FMath::Max(PeakAy, FMath::Abs(Ay));
        const FRotator Rot = S.Body.R.Rotator();
        R.MaxRollDeg = FMath::Max(R.MaxRollDeg, FMath::Abs(Rot.Roll));
        R.MaxPitchDeg = FMath::Max(R.MaxPitchDeg, FMath::Abs(Rot.Pitch));
        if (K >= Steps - Window)
        {
            SumYaw += Yaw;
            SumAy += Ay;
            const FVector Fwd = S.Body.R.GetForwardVector();
            const FVector Right = S.Body.R.GetRightVector();
            const double U = S.Body.V | FVector(Fwd.X, Fwd.Y, 0.);
            const double Vr = S.Body.V | Right;
            SumSlip += U > .5 ? FMath::RadiansToDegrees(FMath::Atan2(Vr, U)) : 0.;
            SumFSlip += FMath::RadiansToDegrees(.5 * (O.Wheel[0].SlipAngleRad + O.Wheel[1].SlipAngleRad));
            SumRSlip += FMath::RadiansToDegrees(.5 * (O.Wheel[2].SlipAngleRad + O.Wheel[3].SlipAngleRad));
            SumSpeed += S.Body.V.Size2D();
            ++Samples;
        }
        if (!FMath::IsFinite(S.Body.X.X) || !FMath::IsFinite(S.Body.X.Y) || !FMath::IsFinite(S.Body.W.Z))
            R.bFinite = false;
    }
    const double N = double(FMath::Max(1, Samples));
    R.AvgAyG = SumAy / N / 9.81;
    R.PeakAyG = PeakAy / 9.81;
    R.AvgYawDps = FMath::RadiansToDegrees(SumYaw / N);
    R.AvgBodySlipDeg = SumSlip / N;
    R.AvgFrontSlipDeg = SumFSlip / N;
    R.AvgRearSlipDeg = SumRSlip / N;
    R.AvgSpeedMps = SumSpeed / N;
    return R;
}
}
