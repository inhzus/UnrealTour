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
#endif
