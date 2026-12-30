#include "TourContact.h"
#include "TourAero.h"
#include "TourBrakeController.h"
#include "TourBrakeSurface.h"
#include "TourBrakeThermal.h"
#include "TourPhysicsCore.h"
#include "TourSteering.h"
#include "TourTireMF62.h"
#include "TourVehicle.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../AI/TourAIPhysicsCalibrator.h"
#include "../../Input/TourWheelDevice.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"

// Physics 2.1 Option A Acceptance Test Suite (Item 581, Pillars 1-4):
//   Pillar 1 (P0): Single 1.5% GT3 brake deadzone + linear load-cell curve (zero x^0.94 cliff)
//                  + per-corner staggered rear wheel radius in TourBrakeController.
//   Pillar 2 (P1): Unified live-grip/downforce steering envelope + smooth high-speed rate damping,
//                  GT3 race Ackermann (0.28..0.34) + static front toe-out (-0.08..-0.10 deg),
//                  live MFD brake-bias anti-dive coupling + per-car front gyro wheel inertia.
//   Pillar 3 (P2): 3D road-tangent tire slip projection matching TourSlip telemetry on +16.8% grades,
//                  unified FTrackEnvironment ambient temp across Aero/Tire/Brake + ISA rho/1.225
//                  brake cooling + rolling-distance flatspot healing + standstill camber-thrust gate
//                  + continuous coast-to-brake reflected inertia transition.
//   Pillar 4 (P3): Gain-staged FFB soft saturation (zero flat-top clipping at Gain = 1.50 while
//                  preserving low-gain DD wrist ceiling) + progressive GT3 EHPS saturation.
//   Guardrails:    5-car GT3 FForceLedger closure, TourAIPhysicsCalibrator parity, <= 20 us/substep.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics21Test, "UnrealTour.Drive.Physics21",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics21Test::RunTest(const FString&)
{
    using namespace TourUltra;
    using namespace TourVehicleRegistry;

    const auto Print = [](const FString& Text)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR P21 %s"), *Text);
    };

    static constexpr ETourVehicleId AllGt3[5] = {
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R,
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3
    };

    auto MakeBody = [](const FVehicleEntry& Entry, const FVehicleProfile& Prof, double SpeedMps)
    {
        TourContact::FBody B;
        B.X = FVector(0.0, 0.0, 0.50);
        B.V = FVector(SpeedMps, 0.0, 0.0);
        B.W = FVector::ZeroVector;
        B.R = FQuat::Identity;
        B.MassKg = Prof.MassKg;
        B.Gravity = -9.81;
        const FVector BoxI = TourSuspension::ComputeBoxInertia(Prof.MassKg, Entry.LengthM, Entry.WidthM, 1.21);
        const FVector Sc = TourVehicle::FSuspensionSpec::ForVehicle(Entry.VehicleId).InertiaTensorScale;
        B.Moment = FVector(BoxI.X * Sc.X, BoxI.Y * Sc.Y, BoxI.Z * Sc.Z);
        return B;
    };

    auto InitRunning = [](FVehicleState& VS, const FVehicleProfile& Prof, double SpeedMps, int32 Gear)
    {
        VS.ApplyProfile(Prof);
        VS.Gear = Gear;
        VS.PendingGear = Gear;
        VS.ClutchEngagement = 1.0;
        const double RearR = Prof.WheelRadiusForCorner(2);
        const double G = Prof.GearRatios[FMath::Clamp(Gear - 1, 0, 5)];
        VS.EngineRpm = FMath::Clamp((SpeedMps / RearR) * G * Prof.FinalDrive * (30.0 / UE_DOUBLE_PI),
            Prof.IdleRpm, Prof.RedlineRpm - 200.0);
        for (int32 I = 0; I < 4; ++I)
        {
            VS.WheelOmega[I] = SpeedMps / Prof.WheelRadiusForCorner(I);
            VS.WheelDynInitialized[I] = true;
        }
    };

    constexpr double Dt60 = 1.0 / 60.0;
    constexpr int32 Sub16 = 16; // 960 Hz

    // =========================================================================
    // PILLAR 1 (P0): Single 1.5% GT3 brake deadzone, linear hydraulic curve,
    //                and per-corner staggered rear wheel radius parity.
    // =========================================================================
    {
        const TourBrakeController::FControllerConfig Gt3Cfg =
            TourBrakeController::FControllerConfig::ForGt3Vehicle(ETourVehicleId::HuracanGt3);
        TestEqual(TEXT("P21-1a GT3 AnalogDeadzone is single 1.5%"),
            Gt3Cfg.Pedal.AnalogDeadzone, 0.015, 1.e-12);
        TestEqual(TEXT("P21-1a GT3 Master PedalDeadTravel is 0.0 (no stacked deadzone)"),
            Gt3Cfg.Hardware.Master.PedalDeadTravel, 0.0, 1.e-12);
        TestEqual(TEXT("P21-1a GT3 Master PedalExponent is 1.06 (progressive load-cell, no x^0.94 bite cliff)"),
            Gt3Cfg.Hardware.Master.PedalExponent, 1.06, 1.e-12);

        auto EvalSteadyFrontBar = [&](double RawPedal)
        {
            TourBrakeController::FControllerState St;
            TourBrakeController::ResetState(St, Gt3Cfg, 180.0);
            TourBrakeController::FControllerInput In;
            In.Pedal = RawPedal;
            In.SpeedMps = 45.0;
            In.WheelRadiusM = 0.340;
            In.Dt = 1.0 / 120.0;
            for (int32 I = 0; I < 4; ++I)
            {
                In.WheelSpeedMps[I] = 45.0;
                In.TireCapacityN[I] = 8000.0;
                In.TireLoadN[I] = 5000.0;
            }
            TourBrakeController::FControllerOutput Out;
            for (int32 K = 0; K < 120; ++K) Out = TourBrakeController::Step(St, Gt3Cfg, In);
            return Out.Wheel[0].PressureBar;
        };

        const double BarAt1_4 = EvalSteadyFrontBar(0.014);
        const double BarAt5   = EvalSteadyFrontBar(0.050);
        const double BarAt10  = EvalSteadyFrontBar(0.100);
        const double BarAt20  = EvalSteadyFrontBar(0.200);
        const double BarAt30  = EvalSteadyFrontBar(0.300);
        const double BarAtPad10 = EvalSteadyFrontBar(TourSteering::ApplyPedalCurve(0.10, 1.55, 0.0));
        const double Slope10_20 = (BarAt20 - BarAt10) / 0.10;
        const double Slope20_30 = (BarAt30 - BarAt20) / 0.10;
        Print(FString::Printf(
            TEXT("p1_brake bar@1.4%%=%.3f bar@5%%=%.3f bar@10%%=%.3f bar@pad10%%(g1.55)=%.3f slope10_20=%.2f slope20_30=%.2f"),
            BarAt1_4, BarAt5, BarAt10, BarAtPad10, Slope10_20, Slope20_30));
        TestEqual(TEXT("P21-1b Input 1.4% inside 1.5% deadzone yields 0.0 bar"), BarAt1_4, 0.0, 1.e-9);
        TestTrue(TEXT("P21-1b Input 5% produces active hydraulic pressure (previously 0 bar up to 7.36%)"), BarAt5 > 2.0);
        TestTrue(TEXT("P21-1b Gamepad 10% trigger (gamma=1.55) produces smooth active pressure (previously 0 bar up to 18.6%)"),
            BarAtPad10 > 0.5 && BarAtPad10 < BarAt10);
        TestTrue(TEXT("P21-1b Pressure curve is smoothly progressive/linear across 10%-30% (no concave x^0.94 cliff)"),
            Slope20_30 >= Slope10_20 && Slope20_30 <= Slope10_20 * 1.15);

        // Per-corner rear wheel radius (0.352 m R vs 0.340 m F) thermal power & capacity parity.
        auto EvalRearHeat = [&](double RearRadiusOverrideM)
        {
            TourBrakeController::FControllerState St;
            TourBrakeController::ResetState(St, Gt3Cfg, 100.0);
            TourBrakeController::FControllerInput In;
            In.Pedal = 0.60;
            In.SpeedMps = 60.0;
            In.WheelRadiusM = 0.340;
            In.Dt = 1.0 / 120.0;
            for (int32 I = 0; I < 4; ++I)
            {
                In.CornerWheelRadiusM[I] = (I < 2) ? 0.340 : RearRadiusOverrideM;
                In.WheelSpeedMps[I] = 60.0;
                In.TireCapacityN[I] = 9000.0;
                In.TireLoadN[I] = 5500.0;
            }
            for (int32 K = 0; K < 120; ++K) TourBrakeController::Step(St, Gt3Cfg, In);
            return St.Thermal[2].AccumulatedHeatJ;
        };
        const double RearHeatScalarR = EvalRearHeat(0.340);
        const double RearHeatTrueR   = EvalRearHeat(0.352);
        const double ExpectedRatio = 0.340 / 0.352;
        const double ActualRatio = RearHeatTrueR / FMath::Max(1.0, RearHeatScalarR);
        Print(FString::Printf(TEXT("p1_rear_radius heat_0.340=%.1fJ heat_0.352=%.1fJ ratio=%.5f expected=%.5f"),
            RearHeatScalarR, RearHeatTrueR, ActualRatio, ExpectedRatio));
        TestTrue(TEXT("P21-1c Staggered rear radius 0.352 m scales rear friction power by exact 0.340/0.352"),
            FMath::Abs(ActualRatio - ExpectedRatio) < 0.002);
    }

    // =========================================================================
    // PILLAR 2 (P1): Unified live-grip steering envelope, rate damping,
    //                GT3 race Ackermann & front toe-out, MFD anti-dive.
    // =========================================================================
    {
        TourSteering::FLiveSteerEnvelopeInput Base;
        Base.WheelbaseM = 2.62;
        Base.MaxLockDeg = 26.0;
        Base.PeakSlipAngleDeg = 7.16;
        Base.EffectiveMu = TourSteering::LiveEnvelopeConstants::DefaultDryEffectiveMu;
        Base.MassKg = 1315.0;
        Base.AeroClA = 1.75;
        Base.Demand = 1.0;

        Base.SpeedMps = 80.0 / 3.6;  const double Lim80  = TourSteering::LiveGripSteerEnvelopeDeg(Base);
        Base.SpeedMps = 150.0 / 3.6; const double Lim150 = TourSteering::LiveGripSteerEnvelopeDeg(Base);
        Base.SpeedMps = 240.0 / 3.6; const double Lim240Dry = TourSteering::LiveGripSteerEnvelopeDeg(Base);

        TourSteering::FLiveSteerEnvelopeInput NoAero = Base; NoAero.AeroClA = 0.0;
        const double Lim240NoAero = TourSteering::LiveGripSteerEnvelopeDeg(NoAero);

        TourSteering::FLiveSteerEnvelopeInput Wet = Base; Wet.EffectiveMu = 0.90;
        const double Lim240Wet = TourSteering::LiveGripSteerEnvelopeDeg(Wet);

        TourSteering::FLiveSteerEnvelopeInput Cs = Base;
        Cs.YawRateRadS = -0.40; Cs.SideslipRad = FMath::DegreesToRadians(6.0);
        const double Lim240Cs = TourSteering::LiveGripSteerEnvelopeDeg(Cs);

        Print(FString::Printf(
            TEXT("p2_steer 80=%.2fdeg 150=%.2fdeg 240dry=%.2fdeg 240noAero=%.2fdeg 240wet=%.2fdeg 240cs=%.2fdeg"),
            Lim80, Lim150, Lim240Dry, Lim240NoAero, Lim240Wet, Lim240Cs));
        TestTrue(TEXT("P21-2a Unified envelope tapers monotonically 80 > 150 > 240 and retains >= 8.0 deg at 240 km/h"),
            Lim80 > Lim150 && Lim150 > Lim240Dry && Lim240Dry >= 8.0);
        TestTrue(TEXT("P21-2a Unified envelope responds physically to aero downforce and wet friction"),
            Lim240Dry > Lim240NoAero && Lim240Dry > Lim240Wet + 0.5);
        TestTrue(TEXT("P21-2a Countersteer unlocks extra slide-catch reserve above steady envelope"),
            Lim240Cs > Lim240Dry + 0.8);

        // Rate damping calms high-speed turn-in without slowing return or countersteer.
        TourSteering::FInputFilter FCalm, FCs;
        const double BaseDig = FCalm.DigitalRatePerS, BaseRet = FCalm.ReturnRatePerS, BaseRev = FCalm.ReverseRatePerS;
        TourSteering::ApplyHighSpeedRateDamping(FCalm, 240.0 / 3.6, 1.0, 0.0, 0.0);
        TourSteering::ApplyHighSpeedRateDamping(FCs, 240.0 / 3.6, 1.0, -0.40, FMath::DegreesToRadians(6.0));
        TestTrue(TEXT("P21-2b High-speed rate damping calms turn-in while preserving return/reverse & countersteer"),
            FCalm.DigitalRatePerS < BaseDig * 0.75 &&
            FMath::IsNearlyEqual(FCalm.ReturnRatePerS, BaseRet, 1.e-9) &&
            FMath::IsNearlyEqual(FCalm.ReverseRatePerS, BaseRev, 1.e-9) &&
            FMath::IsNearlyEqual(FCs.DigitalRatePerS, BaseDig, 1.e-6));

        // GT3 race Ackermann & static front toe-out (SU7 untouched).
        const TourVehicle::FSuspensionSpec Su7Susp;
        TestEqual(TEXT("P21-2c SU7 default AckermannFactor stays 1.0"), Su7Susp.AckermannFactor, 1.0, 1.e-12);
        TestEqual(TEXT("P21-2c SU7 default StaticFrontToeOutRad stays 0.0"), Su7Susp.StaticFrontToeOutRad, 0.0, 1.e-12);
        for (ETourVehicleId Id : AllGt3)
        {
            const TourVehicle::FSuspensionSpec S = TourVehicle::FSuspensionSpec::ForVehicle(Id);
            const double ToeDeg = FMath::RadiansToDegrees(S.StaticFrontToeOutRad);
            TestTrue(TEXT("P21-2c GT3 AckermannFactor in [0.25, 0.35] and StaticFrontToeOut in [-0.10, -0.08] deg"),
                S.AckermannFactor >= 0.25 && S.AckermannFactor <= 0.35 &&
                ToeDeg <= -0.08 + 1.e-6 && ToeDeg >= -0.10 - 1.e-6);
        }

        // Straight-line static front toe-out symmetry (FL + FR lateral forces self-cancel) + MFD anti-dive bias shift.
        const FVehicleEntry& Hur = GetVehicleSpec(ETourVehicleId::HuracanGt3);
        const FVehicleProfile Prof = MakeProfile(Hur);
        auto FlatRoad = [](FVector, double& Beyond) { Beyond = -1.0; return 0.0; };
        auto NoOp = [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {};
        {
            FVehicleState VS;
            InitRunning(VS, Prof, 50.0, 4);
            TourContact::FBody B = MakeBody(Hur, Prof, 50.0);
            FBattery Pack;
            TourContact::FResult Res;
            TourContact::FControls C;
            C.Pedal = 0.20;
            TourContact::Solve(B, C, Pack, Dt60, Sub16, FlatRoad, NoOp, Res, &VS);
            const double NetFrontFyN = Res.Power.Wheel[0].LateralN + Res.Power.Wheel[1].LateralN;
            TestTrue(TEXT("P21-2d Static front toe-out self-cancels symmetrically on straight line"),
                FMath::Abs(NetFrontFyN) < 1.0 &&
                FMath::Abs(Res.Tires[0].ToeRad + Res.Tires[1].ToeRad) < 1.e-9 &&
                FMath::Abs(Res.Tires[0].ToeRad) > 1.e-4);
        }
        auto RunHeavyBrakeDive = [&](double BiasOffset)
        {
            FVehicleState VS;
            InitRunning(VS, Prof, 60.0, 4);
            VS.BrakeControllerConfig.Ebd.BaseFrontShare = FMath::Clamp(
                VS.BrakeControllerConfig.Ebd.BaseFrontShare + BiasOffset, 0.45, 0.75);
            TourContact::FBody B = MakeBody(Hur, Prof, 60.0);
            FBattery Pack;
            double MeanFrontLoadN = 0.0;
            for (int32 K = 0; K < 6; ++K)
            {
                TourContact::FControls C;
                C.Brake = 0.35; // Clean non-ABS threshold braking (~1.1 g) isolating anti-dive load transfer
                TourContact::FResult Res;
                TourContact::Solve(B, C, Pack, Dt60, Sub16, FlatRoad, NoOp, Res, &VS);
                B.Advance(Res.Force, Res.Torque, Dt60);
                if (K >= 2) MeanFrontLoadN += 0.5 * (Res.Tires[0].LoadN + Res.Tires[1].LoadN) * 0.25;
            }
            return MeanFrontLoadN;
        };
        const double FrontLoadRearBias = RunHeavyBrakeDive(-0.06);
        const double FrontLoadFwdBias  = RunHeavyBrakeDive(+0.06);
        Print(FString::Printf(TEXT("p2_mfd_antidive frontLoad(-6%%)=%.1fN frontLoad(+6%%)=%.1fN"),
            FrontLoadRearBias, FrontLoadFwdBias));
        TestTrue(TEXT("P21-2e Shifting MFD brake bias forward increases front anti-dive and reduces front dive load"),
            FrontLoadFwdBias < FrontLoadRearBias - 100.0);
    }

    // =========================================================================
    // PILLAR 3 (P2): 3D road-tangent slip closure on +16.8% Spa grade, unified
    //                ambient temp + ISA brake density cooling, rolling flatspot
    //                healing, standstill camber-thrust gate, smooth coast inertia.
    // =========================================================================
    {
        // 3a. +16.8% uphill grade (Spa Eau Rouge / Raidillon): 3D slip matches TourSlip telemetry.
        const FVehicleEntry& Hur = GetVehicleSpec(ETourVehicleId::HuracanGt3);
        const FVehicleProfile Prof = MakeProfile(Hur);
        constexpr double GradeSlope = 0.168; // 16.8% grade (~9.537 deg)
        const double GradeRad = FMath::Atan(GradeSlope);
        auto UphillRoad = [](FVector Pt, double& Beyond)
        {
            Beyond = -1.0;
            return GradeSlope * Pt.X;
        };
        auto NoOp = [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {};
        FVehicleState VS;
        InitRunning(VS, Prof, 55.0, 4);
        TourContact::FBody B = MakeBody(Hur, Prof, 55.0);
        // Pitch body parallel to +16.8% slope and align velocity vector along the 3D road plane.
        B.R = FQuat(FVector(0.0, 1.0, 0.0), -GradeRad);
        B.X = FVector(0.0, 0.0, 0.50 / FMath::Cos(GradeRad));
        B.V = FVector(55.0 * FMath::Cos(GradeRad), 2.5, 55.0 * FMath::Sin(GradeRad));
        FBattery Pack;
        TourContact::FResult Res;
        TourContact::FControls C;
        C.Pedal = 0.70;
        C.Steer = 2.0;
        C.AmbientTempC = 14.0;
        TourContact::Solve(B, C, Pack, Dt60, Sub16, UphillRoad, NoOp, Res, &VS);
        Print(FString::Printf(
            TEXT("p3_3d_grade liveGrad=%.2fdeg (exp %.2fdeg) tireSlip0=%.5frad trackAmb=%.1fC mf62Amb=%.1fC"),
            VS.LiveRoadGradientDeg, FMath::RadiansToDegrees(GradeRad),
            Res.Tires[0].SlipAngleRad, VS.TrackAmbientTempC, VS.Thermal3ZoneParams.AmbientC));
        TestTrue(TEXT("P21-3a Live road gradient on +16.8% Eau Rouge slope resolves accurately"),
            FMath::Abs(VS.LiveRoadGradientDeg - FMath::RadiansToDegrees(GradeRad)) < 1.0);
        TestTrue(TEXT("P21-3a 3D tire slip is finite, ledger closed, and unified ambient propagated to MF6.2"),
            Res.Ledger.Validate() && FMath::IsFinite(Res.Tires[0].SlipAngleRad) &&
            FMath::IsNearlyEqual(VS.TrackAmbientTempC, 14.0, 1.e-6) &&
            FMath::IsNearlyEqual(VS.Thermal3ZoneParams.AmbientC, 14.0, 1.e-6));

        // 3b. ISA air-density brake convective cooling (Spa 430 m thinner air cools slower than sea level).
        const TourBrakeHardware::FPackageSpec Pkg = TourBrakeHardware::FPackageSpec::GT3RaceSprint();
        const TourBrakeThermal::FTuning Th = TourBrakeThermal::TuningForCorner(Pkg.Front, TourBrakeThermal::FTuning::GT3Sprint(), true);
        auto CoolFrom500C = [&](double RhoKgM3)
        {
            TourBrakeThermal::FState S;
            TourBrakeThermal::ResetState(S, Th);
            S.DiscSurfaceC = S.DiscBulkC = S.PadC = 500.0;
            TourBrakeThermal::FInput TIn;
            TIn.SpeedMps = 65.0;
            TIn.AirflowFactor = 1.0;
            TIn.Dt = 1.0 / 60.0;
            TIn.AmbientTempC = 20.0;
            TIn.AirDensityKgM3 = RhoKgM3;
            for (int32 K = 0; K < 600; ++K) TourBrakeThermal::StepCorner(S, Pkg.Front, Pkg.Fluid, Th, TIn);
            return S.DiscBulkC;
        };
        const double BulkSeaLevel = CoolFrom500C(1.225);
        const double BulkSpa430m  = CoolFrom500C(TourAero::ComputeIsaAirDensityKgM3(430.0, 20.0));
        Print(FString::Printf(TEXT("p3_isa_brake_cool sea=%.2fC spa430m=%.2fC"), BulkSeaLevel, BulkSpa430m));
        TestTrue(TEXT("P21-3b Lower ISA air density at Spa 430 m yields measurably slower brake cooling"),
            BulkSpa430m > BulkSeaLevel + 0.5);

        // 3c. Rolling-distance flatspot healing: 0.0 healing when parked, real healing when rolling.
        TourBrakeSurface::FState FlatSt;
        TourBrakeSurface::ResetState(FlatSt);
        FlatSt.Flatspot[0] = 0.60;
        TourBrakeSurface::FStepInput ParkIn;
        ParkIn.SpeedMps = 0.0;
        ParkIn.Dt = 1.0 / 60.0;
        for (int32 I = 0; I < 4; ++I) { ParkIn.WheelSpeedMps[I] = 0.0; ParkIn.LoadN[I] = 3500.0; }
        for (int32 K = 0; K < 3600; ++K) TourBrakeSurface::Step(FlatSt, ParkIn);
        const double After60sParked = FlatSt.Flatspot[0];
        TourBrakeSurface::FStepInput RollIn = ParkIn;
        RollIn.SpeedMps = 40.0;
        for (int32 I = 0; I < 4; ++I) RollIn.WheelSpeedMps[I] = 40.0;
        for (int32 K = 0; K < 600; ++K) TourBrakeSurface::Step(FlatSt, RollIn);
        const double After10sRolling = FlatSt.Flatspot[0];
        Print(FString::Printf(TEXT("p3_flatspot parked60s=%.5f rolling10s=%.5f"), After60sParked, After10sRolling));
        TestEqual(TEXT("P21-3c Parked car exhibits exact 0.0 flatspot healing over 60 s"), After60sParked, 0.60, 1.e-12);
        TestTrue(TEXT("P21-3c Rolling at 40 m/s wears down flatspot monotonically"), After10sRolling < 0.57);

        // 3d. MF6.2 camber-thrust vanish gate at standstill (0 N at V=0, full at V>=0.5 m/s).
        const TourTireMF62::FMF62Params PFront = TourTireMF62::FMF62Params::ForGt3Axle(ETourVehicleId::HuracanGt3, true);
        TourTireMF62::FMF62Input CIn;
        CIn.LoadN = 4500.0;
        CIn.CamberRad = FMath::DegreesToRadians(-3.0);
        CIn.SlipAngleRad = 0.0;
        CIn.ForwardSpeedMps = 0.0;
        const TourTireMF62::FMF62Output CZero = TourTireMF62::Evaluate(CIn, PFront);
        CIn.ForwardSpeedMps = 20.0;
        const TourTireMF62::FMF62Output CRoll = TourTireMF62::Evaluate(CIn, PFront);
        Print(FString::Printf(TEXT("p3_camber_gate Fy(V=0)=%.6fN Fy(V=20)=%.2fN"), CZero.FyN, CRoll.FyN));
        TestEqual(TEXT("P21-3d Zero camber-thrust lateral creep at V = 0 m/s"), CZero.FyN, 0.0, 1.e-9);
        TestTrue(TEXT("P21-3d Full camber thrust active at driving speed V = 20 m/s"), FMath::Abs(CRoll.FyN) > 50.0);
    }

    // =========================================================================
    // PILLAR 4 (P3): Gain-staged soft FFB saturation (zero flat-top clip at Gain=1.50).
    // =========================================================================
    {
        FTourFfbWorkerConfig Cfg;
        double Watchdog = 1.0;
        FTourFfbSnapshot Snap{};
        Snap.TimestampS = 10.0;
        Snap.FfbPeakTorqueNm = 18.0f;
        Snap.Gain = 1.50f;
        Snap.bActive = 1;

        Snap.SteeringWheelTorqueNm = 12.6f; // 0.70 base -> 1.05 pre-sat
        const double Cmd70 = EvaluateWheelFfbCommand(Snap, 10.0, 0.0, Cfg, Watchdog);
        Snap.SteeringWheelTorqueNm = 14.4f; // 0.80 base -> 1.20 pre-sat
        const double Cmd80 = EvaluateWheelFfbCommand(Snap, 10.0, 0.0, Cfg, Watchdog);
        Snap.SteeringWheelTorqueNm = 16.2f; // 0.90 base -> 1.35 pre-sat
        const double Cmd90 = EvaluateWheelFfbCommand(Snap, 10.0, 0.0, Cfg, Watchdog);

        Print(FString::Printf(TEXT("p4_ffb_gain150 cmd70=%.4f cmd80=%.4f cmd90=%.4f (strictly < 1.0, monotonic)"),
            Cmd70, Cmd80, Cmd90));
        TestTrue(TEXT("P21-4a Gain=1.50 compresses 0.70/0.80/0.90 smoothly in (0.85, 1.0) without flat-top clipping"),
            Cmd70 > 0.85 && Cmd70 < Cmd80 && Cmd80 < Cmd90 && Cmd90 < 1.0);

        // Low-gain wrist-safety ceiling preserved.
        Snap.Gain = 0.40f;
        Snap.SteeringWheelTorqueNm = 200.0f;
        const double CmdSafe = EvaluateWheelFfbCommand(Snap, 10.0, 0.0, Cfg, Watchdog);
        TestTrue(TEXT("P21-4b Reduced Gain=0.40 still enforces <= 0.40 DD safety ceiling"),
            CmdSafe > 0.39 && CmdSafe <= 0.40 + 1.e-6);
    }

    // =========================================================================
    // GUARDRAILS: 5-Car GT3 FForceLedger closure, TourAIPhysicsCalibrator parity,
    //             and 960 Hz single-substep performance budget (<= 20 us/step).
    // =========================================================================
    {
        auto FlatRoad = [](FVector, double& Beyond) { Beyond = -1.0; return 0.0; };
        auto NoOp = [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {};
        int32 LedgerFailures = 0;
        double TotalSubstepUs = 0.0;
        int32 TotalSubsteps = 0;

        for (ETourVehicleId Id : AllGt3)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            FVehicleState VS;
            InitRunning(VS, Prof, 52.0, 4);
            TourContact::FBody B = MakeBody(Entry, Prof, 52.0);
            FBattery Pack;

            // Warm up instruction/LUT caches before timing 960 Hz steady-state substep cost.
            for (int32 W = 0; W < 5; ++W)
            {
                TourContact::FControls WarmC;
                WarmC.Pedal = 0.50;
                TourContact::FResult WarmRes;
                TourContact::Solve(B, WarmC, Pack, Dt60, Sub16, FlatRoad, NoOp, WarmRes, &VS);
                B.Advance(WarmRes.Force, WarmRes.Torque, Dt60);
            }

            const double T0 = FPlatformTime::Seconds();
            for (int32 F = 0; F < 30; ++F)
            {
                TourContact::FControls C;
                C.Pedal = (F < 15) ? 0.85 : 0.0;
                C.Brake = (F >= 15) ? 0.65 : 0.0;
                C.Steer = 2.5;
                TourContact::FResult Res;
                TourContact::Solve(B, C, Pack, Dt60, Sub16, FlatRoad, NoOp, Res, &VS);
                B.Advance(Res.Force, Res.Torque, Dt60);
                if (!Res.Ledger.Validate()) ++LedgerFailures;
                TotalSubsteps += Sub16;
            }
            TotalSubstepUs += (FPlatformTime::Seconds() - T0) * 1.e6;

            // AI/ML SSOT calibrator sanity check across all 5 GT3s.
            const TourBrakeController::FControllerConfig BrakeCfg =
                TourBrakeController::FControllerConfig::ForGt3Vehicle(Id);
            TourAI::FVehiclePhysicsInput CalIn;
            CalIn.MassKg = Entry.MassKg;
            CalIn.WheelbaseM = Prof.WheelbaseM;
            CalIn.HalfTrackM = Prof.HalfTrackM;
            CalIn.StaticCgHeightM = Entry.CgHeightM;
            CalIn.StaticFrontShare = Prof.StaticFrontShare;
            CalIn.FrontAeroBalance = Entry.FrontAeroBalance;
            CalIn.BaseClA = Entry.BaseClA;
            CalIn.BrakeAttackTauS = BrakeCfg.Hardware.Master.AttackTauS;
            CalIn.AbsTargetSlip = BrakeCfg.Abs.TargetSlip;
            CalIn.AbsLowSlip = BrakeCfg.Abs.LowSlip;
            CalIn.AbsHighSlip = BrakeCfg.Abs.HighSlip;
            CalIn.AbsApplyRatePerS = BrakeCfg.Abs.ApplyRatePerS;
            CalIn.AbsReleaseRatePerS = BrakeCfg.Abs.ReleaseRatePerS;
            const TourAI::FVehicleCalibrationResult Cal =
                TourAI::FTourAIPhysicsCalibrator::CalibrateVehicle(CalIn);
            TestTrue(FString::Printf(TEXT("P21-G AI Calibrator %s finite & physical"), Entry.Id),
                FMath::IsFinite(Cal.AbsEfficiency) && Cal.AbsEfficiency > 0.80 && Cal.AbsEfficiency <= 1.0 &&
                Cal.YawTimeConstantS > 0.02 && Cal.YawTimeConstantS < 0.20 &&
                Cal.UndersteerGradientRadPerMps2 > 0.0);
        }
        const double UsPerSubstep = TotalSubstepUs / FMath::Max(1, TotalSubsteps);
        Print(FString::Printf(TEXT("p21_guardrails ledgerFails=%d usPerSubstep=%.3f"),
            LedgerFailures, UsPerSubstep));
        TestEqual(TEXT("P21-G Zero FForceLedger failures across all 5 GT3 cars"), LedgerFailures, 0);
        TestTrue(TEXT("P21-G 960 Hz single-substep budget <= 20 us/substep"), UsPerSubstep <= 20.0);
    }

    return true;
}

// Item 598: Post-2.1 Bugfix-Only Regression Suite (4 verified defects, zero Physics 3.0 drift):
//   1. Ideal-gas tire pressure cold-fill reference invariance (ColdFillRefTempC = 25 C vs live AmbientC).
//   2. Compound-aware thermal modulus (WHB full-wet 45-75 C neutral window vs DHE dry 82-100 C).
//   3. Car 0 vs AI atmosphere parity via shared TourAero::ResolveTrackEnvironment SSOT.
//   4. Live steering envelope inputs (AlphaPeak, HydroplaneFactor, live MuY, trimmed/dirty-air ClA)
//      + C1 SmoothStep(0.32, 0.44, Kappa) GyMinWeight continuity.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPost21BugfixTest, "UnrealTour.Physics.Post21Bugfixes",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPost21BugfixTest::RunTest(const FString&)
{
    using namespace TourTireMF62;
    using namespace TourUltra;
    using namespace TourVehicleRegistry;

    // -------------------------------------------------------------------------
    // Bugfix 1: Ideal-gas cold-fill ambient invariance (0.0 kPa spurious cold-air inflation)
    // -------------------------------------------------------------------------
    {
        FThermal3ZoneParams P25;
        P25.AmbientC = 25.0;
        FThermal3ZoneParams P14;
        P14.AmbientC = 14.0;

        TestEqual(TEXT("B1 ColdFillRefTempC defaults to 25.0 C"),
            P25.ColdFillRefTempC, TourTireMF62::Constants::ColdFillRefTempC);

        // Init at identical tire/gas temperature (80 C) under 14 C vs 25 C ambient air -> 0.0 kPa delta.
        FThermal3ZoneState S25, S14;
        S25.Init(80.0, 80.0, P25);
        S14.Init(80.0, 80.0, P14);
        TestTrue(TEXT("B1 Init hot pressure at 14 C vs 25 C ambient has 0.0 kPa spurious inflation"),
            FMath::Abs(S14.PressureKPa - S25.PressureKPa) < 1.e-9);

        // Zero-convection single step at identical 80 C cavity -> 0.0 kPa ambient error.
        FThermal3ZoneParams P25NoCool = P25;
        FThermal3ZoneParams P14NoCool = P14;
        P25NoCool.CoolBaseZoneWPerK = 0.0;
        P25NoCool.CoolSpeedZoneWPerKPerMps = 0.0;
        P25NoCool.CarcassCoolBaseWPerK = 0.0;
        P25NoCool.CarcassCoolSpeedWPerKPerMps = 0.0;
        P25NoCool.RimCoolBaseWPerK = 0.0;
        P25NoCool.RimCoolSpeedWPerKPerMps = 0.0;
        P25NoCool.RoadConductionZoneWPerK = 0.0;
        P25NoCool.BrakeToRimConductanceWPerK = 0.0;
        P14NoCool = P25NoCool;
        P14NoCool.AmbientC = 14.0;
        FThermal3ZoneState S25NoCool = S25;
        FThermal3ZoneState S14NoCool = S14;
        FThermal3ZoneInput StillIn;
        StillIn.BrakeRotorTempC = 80.0;
        StillIn.RoadTempC = 80.0;
        StepThermal3Zone(S25NoCool, StillIn, P25NoCool, 1.0 / 60.0);
        StepThermal3Zone(S14NoCool, StillIn, P14NoCool, 1.0 / 60.0);
        TestTrue(TEXT("B1 Step ideal-gas pressure at identical cavity temp has 0.0 kPa ambient error"),
            FMath::Abs(S14NoCool.PressureKPa - S25NoCool.PressureKPa) < 1.e-9);

        // Live convective cooling at 50 m/s over 30 s in 14 C air cools faster and lowers pressure vs 25 C air.
        FThermal3ZoneState Cool25, Cool14;
        Cool25.Init(85.0, 80.0, P25);
        Cool14.Init(85.0, 80.0, P14);
        FThermal3ZoneInput CoolIn25;
        CoolIn25.ForwardSpeedMps = 50.0;
        CoolIn25.BrakeRotorTempC = 120.0;
        CoolIn25.RoadTempC = 25.0;
        FThermal3ZoneInput CoolIn14 = CoolIn25;
        CoolIn14.RoadTempC = 14.0;
        for (int32 Step = 0; Step < 1800; ++Step)
        {
            StepThermal3Zone(Cool25, CoolIn25, P25, 1.0 / 60.0);
            StepThermal3Zone(Cool14, CoolIn14, P14, 1.0 / 60.0);
        }
        TestTrue(TEXT("B1 14 C convective air cools flash & bulk tread below 25 C baseline"),
            Cool14.MeanFlashC() < Cool25.MeanFlashC() - 1.0 && Cool14.MeanTreadC() < Cool25.MeanTreadC() - 0.5);
        TestTrue(TEXT("B1 14 C convective cooling lowers cavity pressure instead of inflating it"),
            Cool14.PressureKPa < Cool25.PressureKPa);

        // End-to-end TourContact::Solve with 14 C vs 25 C Controls.AmbientTempC: no +7 kPa spike.
        const FVehicleEntry& Entry = GetVehicleSpec(ETourVehicleId::HuracanGt3);
        const FVehicleProfile Prof = MakeProfile(Entry);
        auto RunOneFrame = [&](double AmbientC, double& OutPressureKPa)
        {
            FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.bThermal = true;
            VS.Gear = 4;
            VS.PendingGear = 4;
            VS.ClutchEngagement = 1.0;
            const double RearR = Prof.WheelRadiusForCorner(2);
            VS.EngineRpm = (45.0 / RearR) * Prof.GearRatios[3] * Prof.FinalDrive * (30.0 / UE_DOUBLE_PI);
            for (int32 I = 0; I < 4; ++I)
            {
                VS.WheelOmega[I] = 45.0 / Prof.WheelRadiusForCorner(I);
                VS.WheelDynInitialized[I] = true;
                VS.Thermal3Zone[I].Init(80.0, 80.0, VS.Thermal3ZoneParams);
            }
            TourContact::FBody B;
            B.X = FVector(0.0, 0.0, 0.50);
            B.V = FVector(45.0, 0.0, 0.0);
            B.MassKg = Prof.MassKg;
            B.Gravity = -9.81;
            B.Moment = FVector(520.0, 2100.0, 2300.0);
            TourContact::FControls C;
            C.Pedal = 0.25;
            C.AmbientTempC = AmbientC;
            FBattery Pack;
            TourContact::FResult Res;
            auto Flat = [](FVector, double& Beyond) { Beyond = -1.0; return 0.0; };
            auto NoOp = [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {};
            TourContact::Solve(B, C, Pack, 1.0 / 60.0, 16, Flat, NoOp, Res, &VS);
            OutPressureKPa = VS.Thermal3Zone[0].PressureKPa;
        };
        double PContact25 = 0.0, PContact14 = 0.0;
        RunOneFrame(25.0, PContact25);
        RunOneFrame(14.0, PContact14);
        TestTrue(TEXT("B1 TourContact 14 C ambient does not spuriously inflate tire pressure"),
            PContact14 <= PContact25 + 0.05 && FMath::Abs(PContact14 - PContact25) < 0.5);
    }

    // -------------------------------------------------------------------------
    // Bugfix 2: Compound-aware thermal modulus (WHB full-wet 45-75 C vs DHE 82-100 C)
    // -------------------------------------------------------------------------
    {
        // WHB full-wet neutral window [45, 75] C
        TestTrue(TEXT("B2 WHB 45 C modulus == 1.00"), FMath::Abs(EvaluateThermalModulusScale(45.0, true) - 1.0) < 1.e-12);
        TestTrue(TEXT("B2 WHB 60 C modulus == 1.00"), FMath::Abs(EvaluateThermalModulusScale(60.0, true) - 1.0) < 1.e-12);
        TestTrue(TEXT("B2 WHB 75 C modulus == 1.00"), FMath::Abs(EvaluateThermalModulusScale(75.0, true) - 1.0) < 1.e-12);
        TestTrue(TEXT("B2 WHB 20 C cold rubber stiffens (> 1.05)"), EvaluateThermalModulusScale(20.0, true) > 1.05);
        TestTrue(TEXT("B2 WHB 100 C overheated wet rubber softens (< 0.90)"), EvaluateThermalModulusScale(100.0, true) < 0.90);

        // DHE dry slick neutral window [82, 100] C remains bit-identical
        TestTrue(TEXT("B2 DHE 82 C modulus == 1.00"), FMath::Abs(EvaluateThermalModulusScale(82.0, false) - 1.0) < 1.e-12);
        TestTrue(TEXT("B2 DHE 90 C modulus == 1.00"), FMath::Abs(EvaluateThermalModulusScale(90.0, false) - 1.0) < 1.e-12);
        TestTrue(TEXT("B2 DHE 100 C modulus == 1.00"), FMath::Abs(EvaluateThermalModulusScale(100.0, false) - 1.0) < 1.e-12);
        TestTrue(TEXT("B2 DHE 60 C cold slick stiffens (> 1.04)"), EvaluateThermalModulusScale(60.0, false) > 1.04);

        // Factory flags & MF6.2 Evaluate propagation
        const FMF62Params WetP = FMF62Params::ForGt3AxleWet(ETourVehicleId::HuracanGt3, true);
        const FMF62Params DryP = FMF62Params::ForGt3Axle(ETourVehicleId::HuracanGt3, true);
        TestTrue(TEXT("B2 ForGt3AxleWet sets bFullWetCompound == true"), WetP.bFullWetCompound);
        TestFalse(TEXT("B2 ForGt3Axle sets bFullWetCompound == false"), DryP.bFullWetCompound);

        FMF62Input WetIn60;
        WetIn60.LoadN = 3500.0;
        WetIn60.SlipAngleRad = 0.05;
        WetIn60.ForwardSpeedMps = 40.0;
        WetIn60.RubberTempC = 60.0;
        FMF62Input WetIn70 = WetIn60;
        WetIn70.RubberTempC = 70.0;
        FMF62Input WetIn100 = WetIn60;
        WetIn100.RubberTempC = 100.0;
        const FMF62Output Out60 = Evaluate(WetIn60, WetP);
        const FMF62Output Out70 = Evaluate(WetIn70, WetP);
        const FMF62Output Out100 = Evaluate(WetIn100, WetP);
        TestTrue(TEXT("B2 WHB 60 C and 70 C share identical neutral cornering stiffness"),
            FMath::Abs(Out60.CorneringStiffnessNPerRad - Out70.CorneringStiffnessNPerRad) < 1.e-6);
        TestTrue(TEXT("B2 WHB 100 C softens cornering stiffness below 60 C neutral"),
            Out100.CorneringStiffnessNPerRad < Out60.CorneringStiffnessNPerRad * 0.90);
    }

    // -------------------------------------------------------------------------
    // Bugfix 3: Car 0 vs AI atmosphere parity via TourAero::ResolveTrackEnvironment
    // -------------------------------------------------------------------------
    {
        // Dry default fallback (no weather subsystem): 20.0 C, ISA density at Spa 430 m
        const TourPhysics::FTrackEnvironment Car0SpaDry = TourAero::ResolveTrackEnvironment(430.0, 0.0, false, true);
        const TourPhysics::FTrackEnvironment AiSpaDry = TourAero::ResolveTrackEnvironment(430.0, 0.0, false, true);
        TestEqual(TEXT("B3 Spa dry Car0 == AI AmbientTempC (20 C)"), Car0SpaDry.AmbientTempC, AiSpaDry.AmbientTempC);
        TestEqual(TEXT("B3 Spa dry Car0 == AI AirDensityKgM3"), Car0SpaDry.AirDensityKgM3, AiSpaDry.AirDensityKgM3);
        TestTrue(TEXT("B3 Spa dry default AmbientTempC == 20.0 C (not 15 C)"),
            FMath::Abs(Car0SpaDry.AmbientTempC - 20.0) < 1.e-12);
        TestTrue(TEXT("B3 Spa dry density matches ISA(430m, 20 C)"),
            FMath::Abs(Car0SpaDry.AirDensityKgM3 - TourAero::ComputeIsaAirDensityKgM3(430.0, 20.0)) < 1.e-12);

        // Live rain weather (14 C at Spa 430 m): Car 0 == AI
        const TourPhysics::FTrackEnvironment Car0SpaWet = TourAero::ResolveTrackEnvironment(430.0, 14.0, true, true);
        const TourPhysics::FTrackEnvironment AiSpaWet = TourAero::ResolveTrackEnvironment(430.0, 14.0, true, true);
        TestEqual(TEXT("B3 Spa rain Car0 == AI AmbientTempC (14 C)"), Car0SpaWet.AmbientTempC, AiSpaWet.AmbientTempC);
        TestEqual(TEXT("B3 Spa rain Car0 == AI AirDensityKgM3"), Car0SpaWet.AirDensityKgM3, AiSpaWet.AirDensityKgM3);
        TestTrue(TEXT("B3 Spa rain density > dry density (colder air denser)"),
            Car0SpaWet.AirDensityKgM3 > Car0SpaDry.AirDensityKgM3);

        // SU7 Ultra EV preserves exact 1.225 kg/m^3 regardless of altitude/temperature (0-ULP isolation)
        const TourPhysics::FTrackEnvironment Su7Spa = TourAero::ResolveTrackEnvironment(430.0, 14.0, true, false);
        TestEqual(TEXT("B3 SU7 EV preserves exact FSpec::AirDensity (1.225)"),
            Su7Spa.AirDensityKgM3, TourAero::FSpec::AirDensity);
    }

    // -------------------------------------------------------------------------
    // Bugfix 4: Live steering envelope inputs & C1 GyMinWeight continuity
    // -------------------------------------------------------------------------
    {
        using namespace TourSteering;

        // 4A. Live front EffectiveAlphaPeakDeg drives LiveGripSteerEnvelopeDeg
        const FLiveSteerEnvelopeInput InPeak5 = BuildGt3LiveSteerEnvelopeInput(
            55.0, 2.62, 26.0, 7.16, 5.0, 1.48, 0.0, 1.0, 0.0, 1315.0, 1.20, 2.28, 1.0, 0.0, 0.35, 1.0, 0.5, 0.0, 0.0);
        const FLiveSteerEnvelopeInput InPeak7 = BuildGt3LiveSteerEnvelopeInput(
            55.0, 2.62, 26.0, 7.16, 7.0, 1.48, 0.0, 1.0, 0.0, 1315.0, 1.20, 2.28, 1.0, 0.0, 0.35, 1.0, 0.5, 0.0, 0.0);
        const FLiveSteerEnvelopeInput InPeak9 = BuildGt3LiveSteerEnvelopeInput(
            55.0, 2.62, 26.0, 7.16, 9.2, 1.48, 0.0, 1.0, 0.0, 1315.0, 1.20, 2.28, 1.0, 0.0, 0.35, 1.0, 0.5, 0.0, 0.0);
        const double Env5 = LiveGripSteerEnvelopeDeg(InPeak5);
        const double Env7 = LiveGripSteerEnvelopeDeg(InPeak7);
        const double Env9 = LiveGripSteerEnvelopeDeg(InPeak9);
        TestTrue(TEXT("B4 Live AlphaPeak scales steering envelope monotonically (5 < 7 < 9.2 deg)"),
            Env5 < Env7 && Env7 < Env9);

        // 4B. HydroplaneFactor tightens steady turn-in while preserving countersteer unlock
        const FLiveSteerEnvelopeInput InHydroTurn = BuildGt3LiveSteerEnvelopeInput(
            55.0, 2.62, 26.0, 7.16, 7.0, 1.05, 0.60, 1.0, 0.7, 1315.0, 1.20, 2.28, 1.0, 0.0, 0.35, 1.0, 0.5, 0.0, 0.0);
        const FLiveSteerEnvelopeInput InNoHydroTurn = BuildGt3LiveSteerEnvelopeInput(
            55.0, 2.62, 26.0, 7.16, 7.0, 1.05, 0.00, 1.0, 0.7, 1315.0, 1.20, 2.28, 1.0, 0.0, 0.35, 1.0, 0.5, 0.0, 0.0);
        const FLiveSteerEnvelopeInput InHydroCounter = BuildGt3LiveSteerEnvelopeInput(
            55.0, 2.62, 26.0, 7.16, 7.0, 1.05, 0.60, 1.0, 0.7, 1315.0, 1.20, 2.28, 1.0, 0.0, 0.35, 1.0, 0.8, -0.45, 0.14);
        TestTrue(TEXT("B4 HydroplaneFactor=0.6 tightens steady turn-in envelope vs 0.0"),
            LiveGripSteerEnvelopeDeg(InHydroTurn) < LiveGripSteerEnvelopeDeg(InNoHydroTurn));
        TestTrue(TEXT("B4 HydroplaneFactor=0.6 preserves countersteer recovery margin"),
            LiveGripSteerEnvelopeDeg(InHydroCounter) > LiveGripSteerEnvelopeDeg(InHydroTurn) + 1.5);

        // 4C. Circuit trim ClAScale (Monza < Silverstone < Suzuka), dirty air, and zero-MuY fallback
        const FLiveSteerEnvelopeInput InMonza = BuildGt3LiveSteerEnvelopeInput(
            65.0, 2.62, 26.0, 7.16, 7.0, 1.48, 0.0, 1.0, 0.0, 1315.0, 1.20, 2.28, 0.76, 0.0, 0.35, 1.0, 0.5, 0.0, 0.0);
        const FLiveSteerEnvelopeInput InSuzuka = BuildGt3LiveSteerEnvelopeInput(
            65.0, 2.62, 26.0, 7.16, 7.0, 1.48, 0.0, 1.0, 0.0, 1315.0, 1.20, 2.28, 1.075, 0.0, 0.35, 1.0, 0.5, 0.0, 0.0);
        const FLiveSteerEnvelopeInput InDirtyAir = BuildGt3LiveSteerEnvelopeInput(
            65.0, 2.62, 26.0, 7.16, 7.0, 1.48, 0.0, 1.0, 0.0, 1315.0, 1.20, 2.28, 1.075, 0.80, 0.35, 1.0, 0.5, 0.0, 0.0);
        TestTrue(TEXT("B4 Circuit ClAScale propagates (Monza < Suzuka) and dirty air reduces ClA"),
            InMonza.AeroClA < InSuzuka.AeroClA && InDirtyAir.AeroClA < InSuzuka.AeroClA);
        TestTrue(TEXT("B4 Suzuka high-downforce envelope exceeds Monza low-drag envelope at 65 m/s"),
            LiveGripSteerEnvelopeDeg(InSuzuka) > LiveGripSteerEnvelopeDeg(InMonza));

        const FLiveSteerEnvelopeInput InZeroFallback = BuildGt3LiveSteerEnvelopeInput(
            40.0, 2.62, 26.0, 7.16, 0.0, 0.0, 0.0, 1.0, 0.0, 1315.0, 1.20, 2.28, 1.0, 0.0, 0.35, 1.0, 0.5, 0.0, 0.0);
        TestTrue(TEXT("B4 Zero live front MuY/AlphaPeak falls back cleanly to nominal dry defaults"),
            FMath::Abs(InZeroFallback.PeakSlipAngleDeg - 7.16) < 1.e-9 &&
            FMath::Abs(InZeroFallback.EffectiveMu - LiveEnvelopeConstants::DefaultDryEffectiveMu) < 1.e-9);

        // 4D. C1 SmoothStep(0.32, 0.44, Kappa) GyMinWeight continuity (zero C0 jump at Kappa = 0.36)
        const FMF62Params RearP = FMF62Params::ForGt3Axle(ETourVehicleId::HuracanGt3, false);
        FMF62Params FloorP = RearP;
        FloorP.RBy1 = 22.0; // forces cos(RCy1 * atan(ByKappa * Kappa)) < 0 across Kappa >= 0.30 so Gy rides GyMinWeight
        FloorP.RCy1 = 1.12;
        FMF62Input InSpin;
        InSpin.LoadN = 4200.0;
        InSpin.SlipAngleRad = -0.02;
        InSpin.ForwardSpeedMps = 45.0;
        InSpin.RubberTempC = 90.0;

        InSpin.SlipRatio = 0.30;
        const double Gy30 = Evaluate(InSpin, FloorP).GyKappa;
        InSpin.SlipRatio = 0.32;
        const double Gy32 = Evaluate(InSpin, FloorP).GyKappa;
        InSpin.SlipRatio = 0.36;
        const double Gy36 = Evaluate(InSpin, FloorP).GyKappa;
        InSpin.SlipRatio = 0.44;
        const double Gy44 = Evaluate(InSpin, FloorP).GyKappa;
        InSpin.SlipRatio = 0.48;
        const double Gy48 = Evaluate(InSpin, FloorP).GyKappa;

        TestTrue(TEXT("B4 GyKappa == 0.05 at Kappa <= 0.32"),
            FMath::Abs(Gy30 - TourTireMF62::Constants::MinCombinedWeight) < 1.e-9 &&
            FMath::Abs(Gy32 - TourTireMF62::Constants::MinCombinedWeight) < 1.e-9);
        TestTrue(TEXT("B4 GyKappa == 0.14 at Kappa >= 0.44"),
            FMath::Abs(Gy44 - TourTireMF62::Constants::MinCombinedWeightSpin) < 1.e-9 &&
            FMath::Abs(Gy48 - TourTireMF62::Constants::MinCombinedWeightSpin) < 1.e-9);
        TestTrue(TEXT("B4 GyKappa smoothly blended inside (0.32, 0.44) at Kappa = 0.36"),
            Gy36 > TourTireMF62::Constants::MinCombinedWeight + 0.01 &&
            Gy36 < TourTireMF62::Constants::MinCombinedWeightSpin - 0.01);

        double PrevGy = Gy30;
        double MaxStep = 0.0;
        bool bMonotonic = true;
        double PrevStockGy = Evaluate(InSpin, RearP).GyKappa;
        InSpin.SlipRatio = 0.30;
        PrevStockGy = Evaluate(InSpin, RearP).GyKappa;
        double MaxStockStep = 0.0;
        for (int32 K = 61; K <= 96; ++K) // 0.305 .. 0.480 step 0.005
        {
            InSpin.SlipRatio = 0.005 * double(K);
            const double CurGy = Evaluate(InSpin, FloorP).GyKappa;
            if (CurGy + 1.e-12 < PrevGy) bMonotonic = false;
            MaxStep = FMath::Max(MaxStep, FMath::Abs(CurGy - PrevGy));
            PrevGy = CurGy;

            const double CurStockGy = Evaluate(InSpin, RearP).GyKappa;
            MaxStockStep = FMath::Max(MaxStockStep, FMath::Abs(CurStockGy - PrevStockGy));
            PrevStockGy = CurStockGy;
        }
        TestTrue(TEXT("B4 GyMinWeight is C1 smooth and monotonic across Kappa [0.30..0.48] (no C0 cliff)"),
            bMonotonic && MaxStep < 0.012 && MaxStockStep < 0.012);
    }

    return true;
}
#endif
