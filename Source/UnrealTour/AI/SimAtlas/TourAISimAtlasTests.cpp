#if WITH_DEV_AUTOMATION_TESTS
#include "TourAIMultiLaneAtlas.h"
#include "TourAILimitTracker.h"
#include "TourAIRacecraftDirector.h"
#include "../../TourRacingDriver.h"
#include "../../Track/CircuitLayout.h"
#include "../../Track/TourTrack.h"
#include "../../Track/TourTrackWetnessTypes.h"
#include "../../Vehicle/TourVehicleRegistry.h"
#include "../../Vehicle/Physics/TourBrakeController.h"
#include "../../Vehicle/Physics/TourDamage.h"
#include "../../Vehicle/Physics/UltraDrive.h"
#include "Misc/AutomationTest.h"
#include <type_traits>

// AI 5.0 SimAtlas Phase 1 & Phase 2 Pure-Math Unit Proofs (additive; TourAI4ControlTests untouched!).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAISimAtlasTests, "UnrealTour.Drive.SimAtlasTests",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAISimAtlasTests::RunTest(const FString&)
{
    using namespace TourAI;
    using namespace TourDrive;

    // Compile-time zero-heap POD contracts for runtime hot-path state.
    static_assert(std::is_trivially_copyable_v<FPhysics16LiveContext>, "FPhysics16LiveContext must be POD");
    static_assert(std::is_trivially_copyable_v<FSimAtlasTrackerState>, "FSimAtlasTrackerState must be POD");
    static_assert(std::is_trivially_copyable_v<FSimAtlasQuery>, "FSimAtlasQuery must be POD");
    static_assert(std::is_trivially_copyable_v<FSimAtlasTrackerOutput>, "FSimAtlasTrackerOutput must be POD");

    // 1. SimAtlas v3 legal kerb config stays bounded within owner-approved slight kerb usage (<= 0.45 m)
    //    while preserving TourRacingDriverTests.cpp zero-kerb legacy contract untouched.
    TestTrue(TEXT("SimAtlas v3 legal apex kerb allowance is in (0.0, 0.45] m"),
        SimAtlasCal::DefaultApexKerbAllowanceM > 0.0 && SimAtlasCal::DefaultApexKerbAllowanceM <= 0.45);
    TestTrue(TEXT("SimAtlas v3 legal exit kerb allowance is in (0.0, 0.40] m"),
        SimAtlasCal::DefaultExitKerbAllowanceM > 0.0 && SimAtlasCal::DefaultExitKerbAllowanceM <= 0.40);

    // Build AMG GT3 Evo envelope for realistic physics proofs.
    TourUltra::FVehicleState AmgState;
    AmgState.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::MercedesAmgGt3Evo));
    FVehicleEnvelope AmgEnv;
    AmgEnv.UseGT3(1.0, AmgState);

    TestTrue(TEXT("UseGT3 extracts 6-speed gearbox & pedal gamma metadata"),
        AmgEnv.bHasGearboxSpec && AmgEnv.GearRatios[0] > AmgEnv.GearRatios[5] && AmgEnv.RedlineRpm > 6000.0);

    // 2. Real 6-speed gearbox force vs fake CVT: respects gear ratios & redline cutoff.
    {
        const double FLow = FTourAIMultiLaneAtlas::EvalRealDriveForceN(AmgEnv, 20.0);
        const double FMid = FTourAIMultiLaneAtlas::EvalRealDriveForceN(AmgEnv, 50.0);
        const double FHigh = FTourAIMultiLaneAtlas::EvalRealDriveForceN(AmgEnv, 75.0);
        const double FOverRedline = FTourAIMultiLaneAtlas::EvalRealDriveForceN(AmgEnv, 120.0);
        TestTrue(TEXT("6-speed gearbox force monotonically drops from low to high speed and cuts at redline"),
            FLow > FMid && FMid > FHigh && FHigh > 1000.0 && FOverRedline < 1.0);
    }

    // 3. Exact InvertBrakePedalMap round-trip with TourBrakeController::MapPedal.
    {
        TourBrakeController::FPedalConfig PedalCfg = AmgState.BrakeControllerConfig.Pedal;
        PedalCfg.AnalogDeadzone = 0.04;
        PedalCfg.AnalogExponent = 1.65;
        for (double TargetEff : { 0.10, 0.35, 0.65, 0.90 })
        {
            const double Raw = FTourAILimitTracker::InvertBrakePedalMap(TargetEff, PedalCfg.AnalogDeadzone, PedalCfg.AnalogExponent);
            const double Mapped = TourBrakeController::MapPedal(Raw, PedalCfg);
            TestTrue(FString::Printf(TEXT("Brake pedal inverse exact at eff=%.2f (mapped=%.5f)"), TargetEff, Mapped),
                FMath::IsNearlyEqual(Mapped, TargetEff, 1.e-4));
        }
    }

    // 4. 4-Lane Atlas build on Silverstone centerline: Fast/Left/Right/Defend strictly valid & corridor-separated.
    TArray<FVector> Samples;
    ATourTrack::BuildCenterline(Samples);
    FRoute Road;
    Road.Init(Samples, ATourTrack::HalfWidth);

    FRacingDriver DriverHigh, DriverMed, DriverLow;
    DriverHigh.SetSimAtlasEnabled(true);
    DriverMed.SetSimAtlasEnabled(true);
    DriverLow.SetSimAtlasEnabled(true);
    DriverHigh.Plan(Road, AmgEnv, 0.0, EAIDifficulty::High);
    DriverMed.Plan(Road, AmgEnv, 0.0, EAIDifficulty::Medium);
    DriverLow.Plan(Road, AmgEnv, 0.0, EAIDifficulty::Low);

    TestTrue(TEXT("SimAtlas built and active on GT3 High"), DriverHigh.IsSimAtlasActive());
    for (int32 LaneIdx = 0; LaneIdx < static_cast<int32>(ESimAtlasLaneId::Count); ++LaneIdx)
    {
        const FSimAtlasLane& Lane = DriverHigh.SimAtlas.GetLane(static_cast<ESimAtlasLaneId>(LaneIdx));
        TestTrue(FString::Printf(TEXT("Atlas lane %d valid"), LaneIdx), Lane.IsValid() && Lane.EstimatedLapTimeS > 60.0);
    }

    // Verify Left lane stays strictly left of divider and Right lane stays strictly right of divider.
    const FSimAtlasLane& LeftLane = DriverHigh.SimAtlas.GetLane(ESimAtlasLaneId::Left);
    const FSimAtlasLane& RightLane = DriverHigh.SimAtlas.GetLane(ESimAtlasLaneId::Right);
    double MinLRGapM = 999.0;
    for (int32 I = 0; I < LeftLane.Samples.Num(); ++I)
    {
        MinLRGapM = FMath::Min(MinLRGapM, RightLane.Samples[I].LateralOffsetM - LeftLane.Samples[I].LateralOffsetM);
    }
    TestTrue(FString::Printf(TEXT("Left and Right corridors maintain positive separation (min=%.2f m)"), MinLRGapM),
        MinLRGapM >= 0.45);

    TestTrue(TEXT("SimAtlas Fast lap time strictly monotonic High < Medium < Low"),
        DriverHigh.SimAtlas.GetLane(ESimAtlasLaneId::Fast).EstimatedLapTimeS
            < DriverMed.SimAtlas.GetLane(ESimAtlasLaneId::Fast).EstimatedLapTimeS - 2.0
        && DriverMed.SimAtlas.GetLane(ESimAtlasLaneId::Fast).EstimatedLapTimeS
            < DriverLow.SimAtlas.GetLane(ESimAtlasLaneId::Fast).EstimatedLapTimeS - 4.0);

    // 5. High-speed valley sweeper (Eau Rouge / 130R) flat-out proof (0.00 brake!).
    {
        // Synthetic 1,200 m loop with a 210 m radius high-speed sweeper + mild valley compression (Eau Rouge / 130R proxy).
        const int32 N = 240;
        const double RadiusM = 190.9859; // 2*pi*R = 1200 m
        TArray<FVector2D> Pts;
        TArray<double> SignedK, VertK, Grades, Cambers;
        Pts.SetNum(N);
        SignedK.SetNum(N);
        VertK.Init(0.0, N);
        Grades.Init(0.0, N);
        Cambers.Init(0.0, N);
        for (int32 I = 0; I < N; ++I)
        {
            const double Theta = 2.0 * UE_DOUBLE_PI * double(I) / double(N);
            Pts[I] = FVector2D(RadiusM * FMath::Cos(Theta), RadiusM * FMath::Sin(Theta));
            SignedK[I] = (I >= 80 && I <= 120) ? 0.0046 : 0.0; // R = 217 m sweeper (130R / Eau Rouge scale)
            VertK[I] = (I >= 80 && I <= 120) ? 0.0030 : 0.0;   // Eau Rouge compression valley
        }
        TourBrakePlanner::FSpeedProfileConfig Cfg;
        Cfg.LateralUse = SimAtlasCal::HighLateralUse;
        Cfg.BrakeUse = SimAtlasCal::HighBrakeUse;
        Cfg.DownforceUse = SimAtlasCal::HighDownforceUse;
        Cfg.ThrottleGripUse = SimAtlasCal::HighThrottleGripUse;
        Cfg.TrailBrakeExponent = SimAtlasCal::HighTrailBrakeExponent;

        TArray<double> Speeds, Accels;
        FTourAIMultiLaneAtlas::SolvePhysicsExactSpeedProfile(
            Pts, SignedK, AmgEnv, Cfg, 76.0, &Grades, &VertK, &Cambers, Speeds, Accels);

        double MinSweeperKph = 999.0;
        for (int32 I = 80; I <= 120; ++I)
        {
            MinSweeperKph = FMath::Min(MinSweeperKph, Speeds[I] * 3.6);
        }
        TestTrue(FString::Printf(TEXT("High-speed valley sweeper solves flat-out > 260 kph (got %.1f kph)"), MinSweeperKph),
            MinSweeperKph >= 260.0);
    }

    // 6. Energy-based braking zero-early-brake proof (fixes AI 4.5 Lap 1 T1 90m early brake!).
    {
        // Locate a braking zone entry on Silverstone where planned speed drops sharply ahead,
        // and feed actual speed 12 m/s SLOWER than local planned speed: must NOT brake early!
        int32 BrkStartIdx = INDEX_NONE;
        for (int32 I = 10; I < DriverHigh.Speed.Num() - 10; ++I)
        {
            if (DriverHigh.SharedPlan.Samples[I].bBrakingZone && !DriverHigh.SharedPlan.Samples[I - 1].bBrakingZone
                && DriverHigh.Speed[I] > 55.0)
            {
                BrkStartIdx = I;
                break;
            }
        }
        TestTrue(TEXT("Found heavy braking zone start on Silverstone"), BrkStartIdx != INDEX_NONE);
        if (BrkStartIdx != INDEX_NONE)
        {
            FSimAtlasTrackerState St;
            const auto& Samp = DriverHigh.SimAtlas.GetLane(ESimAtlasLaneId::Fast).Samples[BrkStartIdx];
            const auto& NextSamp = DriverHigh.SimAtlas.GetLane(ESimAtlasLaneId::Fast).Samples[(BrkStartIdx + 1) % DriverHigh.Speed.Num()];
            const FVector2D Fwd = (NextSamp.PointM - Samp.PointM).GetSafeNormal();
            const double SlowApproachV = Samp.TargetSpeedMps - 14.0; // -50 km/h below flying-lap brake entry speed

            FSimAtlasTrackerInput TrkIn;
            TrkIn.Dt = 1.0 / 60.0;
            TrkIn.RoadEdge = BrkStartIdx;
            TrkIn.CenterStationM = Samp.CenterStationM;
            TrkIn.CenterLatM = Samp.LateralOffsetM;
            TrkIn.PositionCm = Samp.PointM * 100.0;
            TrkIn.Forward = Fwd;
            TrkIn.VelocityMps = Fwd * SlowApproachV;
            TrkIn.RoadTangent = Fwd;
            TrkIn.Atlas = &DriverHigh.SimAtlas;
            TrkIn.Car = &AmgEnv;
            TrkIn.Profile = &DriverHigh.Profile;

            const FSimAtlasTrackerOutput Out = FTourAILimitTracker::Step(TrkIn, St);
            TestTrue(FString::Printf(TEXT("Energy braking stays on throttle when V << V_plan at brake onset (brk=%.3f thr=%.3f)"), Out.Brake, Out.Throttle),
                Out.Brake <= 0.01f && Out.Throttle > 0.30f);
        }
    }

    // 7. Physics 1.6 Wind (15 m/s crosswind + tailwind) + Light Collision Damage + Brake Fade proofs.
    {
        FPhysics16LiveContext Ctx;
        Ctx.bValid = true;
        Ctx.AirDensityKgM3 = 1.225;
        Ctx.WindWorldMps = FVector2D(10.0, 15.0); // 10 m/s tailwind (+X) + 15 m/s crosswind (+Y right)
        Ctx.BrakeFadeScale = 0.65;
        Ctx.DamageState.Reset(TourDamage::EDamageMode::Light);
        Ctx.DamageState.FrontAero = 0.45;
        Ctx.DamageState.CornerSusp[1] = 0.40; // FR damaged -> positive SteerBiasDeg (pulls right)

        const auto Fac = FTourAILimitTracker::EvaluatePhysics16Factors(
            AmgEnv, Ctx, FVector2D(1.0, 0.0), FVector2D(60.0, 0.0));
        TestTrue(FString::Printf(TEXT("Tailwind + FrontAero damage lowers CornerSpeedScale (%.3f < 0.96)"), Fac.CornerSpeedScale),
            Fac.CornerSpeedScale < 0.96 && Fac.CornerSpeedScale > 0.74);
        TestTrue(FString::Printf(TEXT("Brake fade reduces BrakeCapScale (%.3f < 0.70)"), Fac.BrakeCapScale),
            Fac.BrakeCapScale < 0.70 && Fac.BrakeCapScale >= 0.45);
        TestTrue(FString::Printf(TEXT("FR suspension damage injects negative counter-steer bias (%.4f rad)"), Fac.DamageSteerFfRad),
            Fac.DamageSteerFfRad < -0.005);
        TestTrue(FString::Printf(TEXT("15 m/s crosswind injects nonzero analytical steering feedforward (%.4f rad)"), Fac.CrosswindSteerFfRad),
            FMath::Abs(Fac.CrosswindSteerFfRad) > 0.001);
    }

    // 8. 30 fps vs 60 fps Lateral & Longitudinal Invariance Proof (2-substep @ 30 Hz).
    {
        FSimAtlasTrackerState St60, St30;
        const auto& Samp = DriverHigh.SimAtlas.GetLane(ESimAtlasLaneId::Fast).Samples[50];
        const auto& NextSamp = DriverHigh.SimAtlas.GetLane(ESimAtlasLaneId::Fast).Samples[51];
        const FVector2D Fwd = (NextSamp.PointM - Samp.PointM).GetSafeNormal();

        FSimAtlasTrackerInput BaseIn;
        BaseIn.RoadEdge = 50;
        BaseIn.CenterStationM = Samp.CenterStationM;
        BaseIn.CenterLatM = Samp.LateralOffsetM + 0.65; // 0.65 m cross-track disturbance
        BaseIn.PositionCm = Samp.PointM * 100.0;
        BaseIn.Forward = Fwd;
        BaseIn.VelocityMps = Fwd * 48.0;
        BaseIn.RoadTangent = Fwd;
        BaseIn.Atlas = &DriverHigh.SimAtlas;
        BaseIn.Car = &AmgEnv;
        BaseIn.Profile = &DriverHigh.Profile;

        FSimAtlasTrackerOutput Out60, Out30;
        for (int32 K = 0; K < 12; ++K)
        {
            BaseIn.Dt = 1.0 / 60.0;
            Out60 = FTourAILimitTracker::Step(BaseIn, St60);
        }
        for (int32 K = 0; K < 6; ++K)
        {
            BaseIn.Dt = 1.0 / 30.0;
            Out30 = FTourAILimitTracker::Step(BaseIn, St30);
        }
        TestTrue(FString::Printf(TEXT("30 fps vs 60 fps steering parity over 200 ms (|%.4f - %.4f| <= 0.04)"), Out30.SteeringNorm, Out60.SteeringNorm),
            FMath::Abs(Out30.SteeringNorm - Out60.SteeringNorm) <= 0.04f);
    }

    // 9. Phase 2 Closed-Loop Physics 1.6 Stress Suite:
    //    (a) 15 m/s crosswind + 10 m/s tailwind, (b) Light Collision Damage steer-pull cancellation,
    //    (c) 40% Brake Thermal Fade earlier energy-ceiling braking — 0 spins, 0 off-track excursions!
    {
        // (a+b) Closed-loop lateral kinematic roll-out over 120 ticks (2.0 s @ 60 Hz) on a straight under
        // 15 m/s crosswind + FR suspension damage pulling right (+SteerBiasRad): verify zero drift off-track.
        FSimAtlasTrackerState StStress;
        FPhysics16LiveContext StressCtx;
        StressCtx.bValid = true;
        StressCtx.AirDensityKgM3 = 1.225;
        StressCtx.WindWorldMps = FVector2D(10.0, 15.0);
        StressCtx.BrakeFadeScale = 0.60;
        StressCtx.DamageState.Reset(TourDamage::EDamageMode::Light);
        StressCtx.DamageState.FrontAero = 0.45;
        StressCtx.DamageState.CornerSusp[1] = 0.45; // FR damage pulls right!

        const auto& S0 = DriverHigh.SimAtlas.GetLane(ESimAtlasLaneId::Fast).Samples[20];
        const auto& S1 = DriverHigh.SimAtlas.GetLane(ESimAtlasLaneId::Fast).Samples[21];
        const FVector2D Tan = (S1.PointM - S0.PointM).GetSafeNormal();
        const FVector2D RVec(-Tan.Y, Tan.X);
        double SimLatM = S0.LateralOffsetM;
        double SimYawErr = 0.0;
        double MaxAbsErrM = 0.0;
        const double VTest = 58.0;
        for (int32 K = 0; K < 120; ++K)
        {
            const FVector2D EgoFwd(
                Tan.X * FMath::Cos(SimYawErr) - Tan.Y * FMath::Sin(SimYawErr),
                Tan.X * FMath::Sin(SimYawErr) + Tan.Y * FMath::Cos(SimYawErr));
            FSimAtlasTrackerInput TrkIn;
            TrkIn.Dt = 1.0 / 60.0;
            TrkIn.RoadEdge = 20;
            TrkIn.CenterStationM = S0.CenterStationM;
            TrkIn.CenterLatM = SimLatM;
            TrkIn.PositionCm = (S0.PointM + RVec * (SimLatM - S0.LateralOffsetM)) * 100.0;
            TrkIn.Forward = EgoFwd;
            TrkIn.VelocityMps = EgoFwd * VTest;
            TrkIn.RoadTangent = Tan;
            TrkIn.YawRateRadS = 0.0;
            TrkIn.Atlas = &DriverHigh.SimAtlas;
            TrkIn.Car = &AmgEnv;
            TrkIn.Profile = &DriverHigh.Profile;
            TrkIn.Physics16 = &StressCtx;

            const auto Out = FTourAILimitTracker::Step(TrkIn, StStress);
            // Physical wheel angle = commanded steer + real damage steer pull (+SteerBiasRad).
            const double EffWheelRad = double(Out.SteeringNorm) * FMath::DegreesToRadians(18.0) + StressCtx.DamageState.SteerBiasRad();
            const double YawRate = (VTest / AmgEnv.WheelbaseM) * FMath::Tan(FMath::Clamp(EffWheelRad, -0.35, 0.35));
            SimYawErr = FMath::Clamp(SimYawErr + YawRate * (1.0 / 60.0), -0.35, 0.35);
            SimLatM += VTest * FMath::Sin(SimYawErr) * (1.0 / 60.0);
            MaxAbsErrM = FMath::Max(MaxAbsErrM, FMath::Abs(SimLatM - S0.LateralOffsetM));
        }
        TestTrue(FString::Printf(TEXT("Phase 2 Wind+Damage closed-loop stays on line (maxErr=%.3f m <= 0.45 m)"), MaxAbsErrM),
            MaxAbsErrM <= 0.45);

        // (c) Brake Thermal Fade (BrakeFadeScale=0.60) brakes strictly earlier/harder than healthy brakes (1.00)
        // approaching a heavy corner at identical speed & station!
        int32 BrkIdx = INDEX_NONE;
        for (int32 I = 20; I < DriverHigh.Speed.Num() - 20; ++I)
        {
            if (DriverHigh.SharedPlan.Samples[I].bBrakingZone && !DriverHigh.SharedPlan.Samples[I - 1].bBrakingZone
                && DriverHigh.Speed[I] > 55.0)
            {
                BrkIdx = FMath::Max(5, I - 4); // ~20 m BEFORE normal braking point
                break;
            }
        }
        if (BrkIdx != INDEX_NONE)
        {
            const auto& SB = DriverHigh.SimAtlas.GetLane(ESimAtlasLaneId::Fast).Samples[BrkIdx];
            const auto& SBN = DriverHigh.SimAtlas.GetLane(ESimAtlasLaneId::Fast).Samples[(BrkIdx + 1) % DriverHigh.Speed.Num()];
            const FVector2D FwdB = (SBN.PointM - SB.PointM).GetSafeNormal();
            FPhysics16LiveContext FreshCtx, FadedCtx;
            FreshCtx.bValid = true; FreshCtx.BrakeFadeScale = 1.0;
            FadedCtx.bValid = true; FadedCtx.BrakeFadeScale = 0.58;

            FSimAtlasTrackerState StFresh, StFaded;
            FSimAtlasTrackerInput InB;
            InB.Dt = 1.0 / 60.0;
            InB.RoadEdge = BrkIdx;
            InB.CenterStationM = SB.CenterStationM;
            InB.CenterLatM = SB.LateralOffsetM;
            InB.PositionCm = SB.PointM * 100.0;
            InB.Forward = FwdB;
            InB.VelocityMps = FwdB * (SB.TargetSpeedMps - 0.5);
            InB.RoadTangent = FwdB;
            InB.Atlas = &DriverHigh.SimAtlas;
            InB.Car = &AmgEnv;
            InB.Profile = &DriverHigh.Profile;

            InB.Physics16 = &FreshCtx;
            const auto OutFresh = FTourAILimitTracker::Step(InB, StFresh);
            InB.Physics16 = &FadedCtx;
            const auto OutFaded = FTourAILimitTracker::Step(InB, StFaded);
            TestTrue(FString::Printf(TEXT("Phase 2 Brake Fade initiates earlier/stronger braking (faded=%.3f > fresh=%.3f)"),
                OutFaded.Brake, OutFresh.Brake),
                OutFaded.Brake > OutFresh.Brake + 0.05f || OutFaded.GoalSpeedMps < OutFresh.GoalSpeedMps - 0.5);
        }
    }

    // 10. Phase 3 Layer 1 TourAIRacecraftDirector Proofs:
    //     2-column Lap 1 launch, Reciprocal n_divider zero-overlap, Clean-air pull-out, FIA Rule 1 zero-MUB!
    {
        // (a) Reciprocal n_divider symmetry & guaranteed >= W_car + 0.55 m clearance for BOTH cars.
        double DivA = 0.0, MinA = 0.0, MaxA = 0.0;
        double DivB = 0.0, MinB = 0.0, MaxB = 0.0;
        bool bALeft = false, bBLeft = false;
        FTourAIRacecraftDirector::ComputeReciprocalCorridor(0, -1.2, 1.0, 1, +1.4, 1.0, 7.2, DivA, MinA, MaxA, bALeft);
        FTourAIRacecraftDirector::ComputeReciprocalCorridor(1, +1.4, 1.0, 0, -1.2, 1.0, 7.2, DivB, MinB, MaxB, bBLeft);
        TestTrue(TEXT("Reciprocal n_divider is bit-identical for both cars with opposite side assignment"),
            FMath::IsNearlyEqual(DivA, DivB, 1.e-9) && bALeft && !bBLeft);
        TestTrue(FString::Printf(TEXT("Reciprocal corridors guarantee >= 0.70 m door clearance (MaxA=%.2f, MinB=%.2f)"), MaxA, MinB),
            (MinB - MaxA) >= 2.70);

        // (b) 2-Column Lap 1 Standing-Start: Left grid car tracks Atlas.Left, Right grid car tracks Atlas.Right
        //     without cross-column phantom braking!
        TArray<TourRace::FCarTrackState> Grid2;
        TourRace::FCarTrackState C0, C1;
        C0.CarIndex = 0; C0.StationM = 120.0; C0.TotalProgressM = 120.0; C0.LateralM = -2.1; C0.GridLateralOffsetM = -2.2; C0.SpeedMps = 45.0; C0.HalfWidthM = 1.0;
        C1.CarIndex = 1; C1.StationM = 112.0; C1.TotalProgressM = 112.0; C1.LateralM = +2.1; C1.GridLateralOffsetM = +2.2; C1.SpeedMps = 46.0; C1.HalfWidthM = 1.0;
        Grid2.Add(C0); Grid2.Add(C1);

        TourRace::FRacecraftMemory Mem0, Mem1;
        const auto D0 = FTourAIRacecraftDirector::Evaluate(C0, Grid2, DriverHigh.SimAtlas, Road.Length * 0.01, 7.2, 0.0, 0.0,
            DriverHigh.PersonalityProfile, 1.0 / 60.0, Mem0);
        const auto D1 = FTourAIRacecraftDirector::Evaluate(C1, Grid2, DriverHigh.SimAtlas, Road.Length * 0.01, 7.2, 0.0, 0.0,
            DriverHigh.PersonalityProfile, 1.0 / 60.0, Mem1);
        TestTrue(FString::Printf(TEXT("Lap 1 2-column launch splits Left (%.2f m) and Right (%.2f m) with zero cross-column follow"),
            D0.DriverInput.TargetTrackLateralM, D1.DriverInput.TargetTrackLateralM),
            D0.DriverInput.TargetTrackLateralM < -0.35 && D1.DriverInput.TargetTrackLateralM > 0.35
            && !D1.DriverInput.bHasContinuousFollow);

        // (c) FIA Rule 1: Zero moving under straight-line braking when threatened from behind under deceleration.
        // StationM = 150.0 m on Silverstone is on the straight braking approach (LocalAbsK < 0.0055).
        TourRace::FCarTrackState DefCar, Chaser;
        DefCar.CarIndex = 0; DefCar.StationM = 150.0; DefCar.TotalProgressM = 150.0; DefCar.LapCount = 1;
        DefCar.LateralM = -2.5; DefCar.SpeedMps = 62.0; DefCar.AccelMps2 = -4.5; DefCar.HalfWidthM = 1.0;
        Chaser.CarIndex = 1; Chaser.StationM = 139.0; Chaser.TotalProgressM = 139.0; Chaser.LapCount = 1;
        Chaser.LateralM = +1.0; Chaser.SpeedMps = 65.0; Chaser.AccelMps2 = -3.0; Chaser.HalfWidthM = 1.0;
        TArray<TourRace::FCarTrackState> Duel;
        Duel.Add(DefCar); Duel.Add(Chaser);
        TourRace::FRacecraftMemory MemDef;
        const auto DDef = FTourAIRacecraftDirector::Evaluate(DefCar, Duel, DriverHigh.SimAtlas, Road.Length * 0.01, 7.2, -2.5, 0.008,
            DriverHigh.PersonalityProfile, 1.0 / 60.0, MemDef);
        TestTrue(FString::Printf(TEXT("FIA Rule 1 blocks moving under braking (cmdLat=%.2f vs egoLat=%.2f, flags=%u)"),
            DDef.DriverInput.TargetTrackLateralM, DefCar.LateralM, DDef.FiaFlags),
            FMath::Abs(DDef.DriverInput.TargetTrackLateralM - DefCar.LateralM) < 0.05
            && (DDef.FiaFlags & ToMask(EFIAEnforcementFlags::BlockedMoveUnderBraking)) != 0);
    }

    // 11. SimAtlas v3 Systemic Upgrade Proofs:
    //     (a) Real SSOT roll-stiffness share & pitch sensitivity populated in UseGT3;
    //     (b) Upgrade 2: Proactive IsLaneSwitchEnergyFeasible rejects suicidal late off-line dive;
    //     (c) Upgrade 5: 3-point 2D Swept-Corridor Tube distinguishes clear adjacent lanes from converging turn-in;
    //     (d) Upgrade 3: Direct 2048x64 WetnessField spatial puddle lookahead brakes earlier than dry with 0 wet magic scalars!
    {
        // (a) Real SSOT physical metadata from TourVehicle::FSuspensionSpec & TourAero::FAeroMap
        TestTrue(TEXT("UseGT3 populates real FrontRollStiffnessShare & AeroPitchSensitivity & MF6.2 peak slip"),
            AmgEnv.FrontRollStiffnessShare > 0.30 && AmgEnv.FrontRollStiffnessShare < 0.72
            && AmgEnv.AeroPitchSensitivity > 0.15 && AmgEnv.AeroPitchSensitivity < 0.75
            && AmgEnv.FrontPeakSlipRad >= 0.105 && AmgEnv.FrontPeakSlipRad <= 0.145);

        // (b) IsLaneSwitchEnergyFeasible: fast straight is feasible; late high-speed pull-out onto tight corner is infeasible
        int32 TightCornerIdx = INDEX_NONE;
        double MinCornerV = 999.0;
        for (int32 I = 40; I < DriverHigh.Speed.Num() - 40; ++I)
        {
            if (DriverHigh.Speed[I] < MinCornerV)
            {
                MinCornerV = DriverHigh.Speed[I];
                TightCornerIdx = I;
            }
        }
        if (TightCornerIdx != INDEX_NONE)
        {
            const auto& FastLane = DriverHigh.SimAtlas.GetLane(ESimAtlasLaneId::Fast);
            const double ApexS = FastLane.Samples[TightCornerIdx].CenterStationM;
            const double ApproachS = FMath::Max(0.0, ApexS - 45.0);
            const double OverspeedMps = MinCornerV + 38.0; // way too fast to switch to tight inside lane 45 m before apex
            const bool bSuicidalDiveOk = FTourAIRacecraftDirector::IsLaneSwitchEnergyFeasible(
                DriverHigh.SimAtlas, ApproachS, OverspeedMps, 12.0, ESimAtlasLaneId::Right, 3.5);
            const bool bSafeSlowSwitchOk = FTourAIRacecraftDirector::IsLaneSwitchEnergyFeasible(
                DriverHigh.SimAtlas, ApproachS, MinCornerV * 0.90, 12.0, ESimAtlasLaneId::Right, 3.5);
            TestTrue(TEXT("Upgrade 2 IsLaneSwitchEnergyFeasible blocks suicidal overspeed off-line dive & allows feasible switch"),
                !bSuicidalDiveOk && bSafeSlowSwitchOk);
        }

        // (c) 3-point 2D Swept-Corridor Tube: parallel adjacent cars clear; converging turn-in detects conflict
        const double TrackLenM = DriverHigh.SimAtlas.CenterlineLengthM;
        TourRace::FCarTrackState EgoP, OtherP;
        EgoP.StationM = 400.0; EgoP.LateralM = -2.5; EgoP.SpeedMps = 45.0; EgoP.HalfWidthM = 1.0;
        OtherP.StationM = 406.0; OtherP.LateralM = +1.5; OtherP.SpeedMps = 43.0; OtherP.HalfWidthM = 1.0;
        const double ClearDist = FTourAIRacecraftDirector::ComputeSweptCorridorMinLatClearanceM(
            EgoP, OtherP, -2.5, TrackLenM, 0.70);

        TourRace::FCarTrackState EgoC = EgoP, OtherC = OtherP;
        EgoC.LateralM = -1.8; EgoC.SpeedMps = 50.0;
        OtherC.LateralM = +1.2; OtherC.SpeedMps = 43.0;
        const double ConvergingDist = FTourAIRacecraftDirector::ComputeSweptCorridorMinLatClearanceM(
            EgoC, OtherC, +1.2, TrackLenM, 0.70);
        TestTrue(FString::Printf(TEXT("Upgrade 5 2D Swept Corridor separates parallel (%.2f m) from converging (%.2f m)"),
            ClearDist, ConvergingDist),
            ClearDist >= 3.5 && ConvergingDist < 1.8);

        // (d) Direct 2048x64 WetnessField spatial puddle lookahead produces strictly earlier/stronger braking!
        TourWetness::FTourWetnessSnapshot Snap;
        Snap.TrackLengthM = DriverHigh.SimAtlas.CenterlineLengthM;
        Snap.Env.bWetActive = 1;
        Snap.Env.RainRateMmPerHr = 4.5f;
        Snap.PackedRGBA8.Init(FColor(0, 0, 0, 0), TourWetness::GridTexelCount);

        // Put a deep 4.5 mm standing-water puddle strictly 30..140 m ahead of a high-speed corner entry.
        int32 BrkTestIdx = INDEX_NONE;
        for (int32 I = 25; I < DriverHigh.Speed.Num() - 25; ++I)
        {
            if (DriverHigh.SharedPlan.Samples[I].bBrakingZone && !DriverHigh.SharedPlan.Samples[I - 1].bBrakingZone
                && DriverHigh.Speed[I] > 55.0)
            {
                BrkTestIdx = FMath::Max(10, I - 6); // ~30 m before dry braking onset
                break;
            }
        }
        if (BrkTestIdx != INDEX_NONE && Snap.TrackLengthM > 100.0)
        {
            const auto& SStart = DriverHigh.SimAtlas.GetLane(ESimAtlasLaneId::Fast).Samples[BrkTestIdx];
            const auto& SNext = DriverHigh.SimAtlas.GetLane(ESimAtlasLaneId::Fast).Samples[(BrkTestIdx + 1) % DriverHigh.Speed.Num()];
            const FVector2D FwdW = (SNext.PointM - SStart.PointM).GetSafeNormal();
            // Fill 4.5 mm puddle (G = 4.5 / 12.0 * 255 = 96) across stations +25..+140 m ahead
            for (int32 Row = 0; Row < TourWetness::NumStations; ++Row)
            {
                const double RowS = (double(Row) / double(TourWetness::NumStations)) * Snap.TrackLengthM;
                double Ds = RowS - SStart.CenterStationM;
                if (Ds < -0.5 * Snap.TrackLengthM) Ds += Snap.TrackLengthM;
                if (Ds > 0.5 * Snap.TrackLengthM) Ds -= Snap.TrackLengthM;
                if (Ds >= 20.0 && Ds <= 150.0)
                {
                    for (int32 Col = 0; Col < TourWetness::NumLateral; ++Col)
                    {
                        Snap.PackedRGBA8[Row * TourWetness::NumLateral + Col] = FColor(230, 110, 0, 128);
                    }
                }
            }
            TourWetness::FTrackWetnessFieldView WetView;
            WetView.Snapshot = &Snap;
            WetView.DefaultHalfWidthM = 7.5;
            WetView.GlobalRainIntensity = 0.5;
            WetView.MeanTrackWetness = 0.4;
            WetView.bWetActive = true;

            FSimAtlasTrackerState StDry, StPuddle;
            FSimAtlasTrackerInput InW;
            InW.Dt = 1.0 / 60.0;
            InW.RoadEdge = BrkTestIdx;
            InW.CenterStationM = SStart.CenterStationM;
            InW.CenterLatM = SStart.LateralOffsetM;
            InW.PositionCm = SStart.PointM * 100.0;
            InW.Forward = FwdW;
            InW.VelocityMps = FwdW * (SStart.TargetSpeedMps - 0.5);
            InW.RoadTangent = FwdW;
            InW.Atlas = &DriverHigh.SimAtlas;
            InW.Car = &AmgEnv;
            InW.Profile = &DriverHigh.Profile;
            InW.LocalWetMuRatio = 1.0;
            InW.LocalHydroScale = 1.0;

            const auto OutDry = FTourAILimitTracker::Step(InW, StDry);
            InW.WetnessField = &WetView;
            InW.PerceivedWetness = 0.5;
            const auto OutPuddle = FTourAILimitTracker::Step(InW, StPuddle);
            TestTrue(FString::Printf(TEXT("Upgrade 3 Spatial WetnessField puddle triggers earlier braking (puddle=%.3f vs dry=%.3f, goal=%.1f vs %.1f)"),
                OutPuddle.Brake, OutDry.Brake, OutPuddle.GoalSpeedMps, OutDry.GoalSpeedMps),
                OutPuddle.Brake > OutDry.Brake + 0.05f || OutPuddle.GoalSpeedMps < OutDry.GoalSpeedMps - 1.5);
        }

        // (e) 3-Tier Track-Limit Feedback Hierarchy proof (owner directive):
        //     OnAsphalt (0) < KerbRiding (weak) << PartialOffTrack (clear negative) << AllFourOffTrack (very strong hard deterrence).
        const double HWTest = 7.0;
        const double CarHWTest = 1.0;
        const double KerbAllowTest = 0.35;
        const auto T0 = FTourAILimitTracker::EvaluateTrackLimitTier(4.50, HWTest, CarHWTest, KerbAllowTest);
        const auto T1 = FTourAILimitTracker::EvaluateTrackLimitTier(6.20, HWTest, CarHWTest, KerbAllowTest);
        const auto T2 = FTourAILimitTracker::EvaluateTrackLimitTier(6.75, HWTest, CarHWTest, KerbAllowTest);
        const auto T3 = FTourAILimitTracker::EvaluateTrackLimitTier(8.10, HWTest, CarHWTest, KerbAllowTest);
        const double C0 = FTourAILimitTracker::EvaluateTrackLimitCost(4.50, HWTest, CarHWTest, KerbAllowTest);
        const double C1 = FTourAILimitTracker::EvaluateTrackLimitCost(6.20, HWTest, CarHWTest, KerbAllowTest);
        const double C2 = FTourAILimitTracker::EvaluateTrackLimitCost(6.75, HWTest, CarHWTest, KerbAllowTest);
        const double C3 = FTourAILimitTracker::EvaluateTrackLimitCost(8.10, HWTest, CarHWTest, KerbAllowTest);
        TestTrue(FString::Printf(TEXT("3-Tier Track-Limit hierarchy strictly ordered: C0=%.1f < C1=%.1f << C2=%.1f << C3=%.1f"),
            C0, C1, C2, C3),
            T0 == ESimAtlasTrackLimitTier::OnAsphalt
            && T1 == ESimAtlasTrackLimitTier::KerbRiding
            && T2 == ESimAtlasTrackLimitTier::PartialOffTrack
            && T3 == ESimAtlasTrackLimitTier::AllFourOffTrack
            && C0 == 0.0 && C1 > 0.2 && C1 <= 2.5 && C2 >= 25.0 && C3 >= 1000.0);
    }

    // 11. Integration Surgical Fixes 1-4 Unit Proofs:
    //     (a) Surgical Fix 1: High-speed dry sweeper predictive CBF stays brake-free (0.00 brake, lift+steer only).
    //     (b) Surgical Fix 2: Clean-air straight-line target speed is NOT penalized by tire thermal grip scaling.
    //     (c) Surgical Fix 3: Slow-corner side-by-side car does NOT trigger dead-stop longitudinal CACC braking.
    //     (d) Surgical Fix 4: Extra wet margin widens reciprocal corridor safety pad + SU7 Ultra activates SimAtlas.
    {
        // (a) High-speed dry sweeper zero-brake proof (synthetic 65 m/s flat-out sweeper with outward velocity).
        {
            const int32 N = 240;
            const double RadiusM = 240.0;
            TArray<FVector2D> CPts;
            TArray<double> CStations, HWs, FastOffs, FastK;
            CPts.SetNum(N);
            CStations.SetNum(N + 1);
            HWs.Init(7.5, N);
            FastOffs.Init(0.0, N);
            FastK.Init(1.0 / RadiusM, N);
            double AccS = 0.0;
            for (int32 I = 0; I < N; ++I)
            {
                const double Th = 2.0 * UE_DOUBLE_PI * double(I) / double(N);
                CPts[I] = FVector2D(RadiusM * FMath::Cos(Th), RadiusM * FMath::Sin(Th));
                CStations[I] = AccS;
                AccS += 2.0 * UE_DOUBLE_PI * RadiusM / double(N);
            }
            CStations[N] = AccS;
            const FTourAIMultiLaneAtlas SweeperAtlas = FTourAIMultiLaneAtlas::Build(
                CPts, CStations, HWs, CPts, FastOffs, FastK, nullptr, nullptr, nullptr,
                AmgEnv, DriverHigh.Profile, 76.0, 0.35, 0.25);
            TestTrue(TEXT("SweeperAtlas valid"), SweeperAtlas.IsValid());

            const auto& S0 = SweeperAtlas.GetLane(ESimAtlasLaneId::Fast).Samples[0];
            const auto& S1 = SweeperAtlas.GetLane(ESimAtlasLaneId::Fast).Samples[1];
            const FVector2D Fwd = (S1.PointM - S0.PointM).GetSafeNormal();
            const FVector2D RightV(-Fwd.Y, Fwd.X);
            FSimAtlasTrackerState StSw;
            FSimAtlasTrackerInput InSw;
            InSw.Dt = 1.0 / 60.0;
            InSw.RoadEdge = 0;
            InSw.CenterStationM = S0.CenterStationM;
            InSw.CenterLatM = 5.45; // Inside legal white line (HW 7.5 - CarHW ~1.0 = 6.5), moving outward
            InSw.PositionCm = (S0.PointM + RightV * 5.45) * 100.0;
            InSw.Forward = Fwd;
            InSw.VelocityMps = Fwd * 62.0 + RightV * 2.4; // Predictive barrier trips while still on asphalt
            InSw.RoadTangent = Fwd;
            InSw.YawRateRadS = 62.0 / RadiusM;
            InSw.Atlas = &SweeperAtlas;
            InSw.Car = &AmgEnv;
            InSw.Profile = &DriverHigh.Profile;
            const FSimAtlasTrackerOutput OutSw = FTourAILimitTracker::Step(InSw, StSw);
            TestTrue(FString::Printf(TEXT("Surgical Fix 1: High-speed dry sweeper predictive CBF uses steer+lift with 0.00 brake (brk=%.3f)"), OutSw.Brake),
                OutSw.Brake <= 0.001f);
        }

        // (b) Clean-air straight-line speed parity under live tire thermal snapshot.
        {
            int32 StraightIdx = INDEX_NONE;
            const auto& FastLane = DriverHigh.SimAtlas.GetLane(ESimAtlasLaneId::Fast);
            for (int32 I = 0; I < FastLane.Samples.Num(); ++I)
            {
                if (FastLane.Samples[I].CurvatureInvM < 0.0004 && FastLane.Samples[I].TargetSpeedMps > 68.0
                    && !FastLane.Samples[I].bBrakingZone && FastLane.Samples[(I + 25) % FastLane.Samples.Num()].TargetSpeedMps > 68.0)
                {
                    StraightIdx = I;
                    break;
                }
            }
            if (StraightIdx != INDEX_NONE)
            {
                const auto& S0 = FastLane.Samples[StraightIdx];
                const auto& S1 = FastLane.Samples[(StraightIdx + 1) % FastLane.Samples.Num()];
                const FVector2D Fwd = (S1.PointM - S0.PointM).GetSafeNormal();
                FAITireThermalSnapshot WarmTherm;
                WarmTherm.bValid = true;
                WarmTherm.FrontGripScale = 0.91;
                WarmTherm.RearGripScale = 0.95;
                WarmTherm.FrontMeanTreadC = 94.0;
                WarmTherm.RearMeanTreadC = 96.0;

                FSimAtlasTrackerState StNoTh, StWarmTh;
                FSimAtlasTrackerInput InSt;
                InSt.Dt = 1.0 / 60.0;
                InSt.RoadEdge = StraightIdx;
                InSt.CenterStationM = S0.CenterStationM;
                InSt.CenterLatM = S0.LateralOffsetM;
                InSt.PositionCm = S0.PointM * 100.0;
                InSt.Forward = Fwd;
                InSt.VelocityMps = Fwd * 65.0;
                InSt.RoadTangent = Fwd;
                InSt.Atlas = &DriverHigh.SimAtlas;
                InSt.Car = &AmgEnv;
                InSt.Profile = &DriverHigh.Profile;
                const auto OutSolo = FTourAILimitTracker::Step(InSt, StNoTh);
                InSt.Thermal = &WarmTherm;
                const auto OutRace = FTourAILimitTracker::Step(InSt, StWarmTh);
                TestTrue(FString::Printf(TEXT("Surgical Fix 2: Clean-air straight goal speed unaffected by thermal (race=%.2f vs solo=%.2f m/s)"),
                    OutRace.GoalSpeedMps, OutSolo.GoalSpeedMps),
                    FMath::Abs(OutRace.GoalSpeedMps - OutSolo.GoalSpeedMps) <= 0.15);
            }
        }

        // (c) Slow-corner side-by-side car must NOT trigger dead-stop CACC braking.
        {
            TourRace::FCarTrackState Ego, Rival;
            Ego.CarIndex = 0; Ego.StationM = 500.0; Ego.LateralM = -1.2; Ego.SpeedMps = 11.0; Ego.HalfWidthM = 1.0; Ego.HalfLengthM = 2.3; Ego.LapCount = 1; Ego.TotalProgressM = 6000.0;
            Rival.CarIndex = 1; Rival.StationM = 504.9; Rival.LateralM = +1.0; Rival.SpeedMps = 11.0; Rival.HalfWidthM = 1.0; Rival.HalfLengthM = 2.3; Rival.LapCount = 1; Rival.TotalProgressM = 6004.9;
            TArray<TourRace::FCarTrackState> Cars = { Ego, Rival };
            TourRace::FRacecraftMemory Mem;
            const auto Dec = FTourAIRacecraftDirector::Evaluate(
                Ego, Cars, DriverHigh.SimAtlas, Road.Length * 0.01, 7.5, 0.0, 0.015,
                DriverHigh.PersonalityProfile, 1.0 / 60.0, Mem, nullptr, &DriverHigh.DriverDNA);
            TestTrue(FString::Printf(TEXT("Surgical Fix 3: Side-by-side slow-corner rival does not slam CACC emergency brake (follow=%d cmd=%.2f)"),
                Dec.DriverInput.bHasContinuousFollow ? 1 : 0, Dec.DriverInput.FollowAccelCmdMps2),
                !Dec.DriverInput.bHasContinuousFollow || Dec.DriverInput.FollowAccelCmdMps2 >= -2.5);

            // Clean-air apex test: when no rival is nearby, LateralOffsetM must stay 0.0 even where FastLatM uses legal kerb!
            TourRace::FCarTrackState SoloApex;
            SoloApex.CarIndex = 0; SoloApex.StationM = 200.0; SoloApex.LateralM = 0.0; SoloApex.SpeedMps = 45.0;
            SoloApex.HalfWidthM = 1.0; SoloApex.HalfLengthM = 2.3; SoloApex.LapCount = 1; SoloApex.TotalProgressM = 6000.0;
            const auto& FastLaneRef = DriverHigh.SimAtlas.GetLane(ESimAtlasLaneId::Fast);
            double MaxAbsFastLat = 0.0;
            for (const auto& Smp : FastLaneRef.Samples)
            {
                if (FMath::Abs(Smp.LateralOffsetM) > MaxAbsFastLat)
                {
                    MaxAbsFastLat = FMath::Abs(Smp.LateralOffsetM);
                    SoloApex.StationM = Smp.CenterStationM;
                    SoloApex.LateralM = Smp.LateralOffsetM;
                }
            }
            TArray<TourRace::FCarTrackState> Alone = { SoloApex };
            TourRace::FRacecraftMemory SoloMem;
            const auto CleanDec = FTourAIRacecraftDirector::Evaluate(
                SoloApex, Alone, DriverHigh.SimAtlas, Road.Length * 0.01, 7.5, SoloApex.LateralM, 0.012,
                DriverHigh.PersonalityProfile, 1.0 / 60.0, SoloMem, nullptr, &DriverHigh.DriverDNA);
            TestTrue(FString::Printf(TEXT("Surgical Fix 2b: Clean-air apex preserves Atlas.Fast without corridor clamp (off=%.4f)"),
                CleanDec.DriverInput.LateralOffsetM),
                FMath::Abs(CleanDec.DriverInput.LateralOffsetM) < 1.e-4 && !CleanDec.DriverInput.bUseTrackCenterlineLat);
        }

        // (d) Wet extra margin widens reciprocal corridor + SU7 Ultra activates SimAtlas cleanly.
        {
            double DivDry = 0.0, MinDry = 0.0, MaxDry = 0.0;
            double DivWet = 0.0, MinWet = 0.0, MaxWet = 0.0;
            bool bLeftDry = false, bLeftWet = false;
            FTourAIRacecraftDirector::ComputeReciprocalCorridor(0, -1.5, 1.0, 1, +1.5, 1.0, 7.5, DivDry, MinDry, MaxDry, bLeftDry, 0.0);
            FTourAIRacecraftDirector::ComputeReciprocalCorridor(0, -1.5, 1.0, 1, +1.5, 1.0, 7.5, DivWet, MinWet, MaxWet, bLeftWet, 0.20);
            TestTrue(FString::Printf(TEXT("Surgical Fix 4a: Wet reciprocal margin stays further inside edge (minWet=%.2f > minDry=%.2f)"), MinWet, MinDry),
                MinWet > MinDry + 0.15);

            FVehicleEnvelope Su7Env;
            Su7Env.UseUltra(1.0, false, TEXT("race"));
            FRacingDriver Su7Driver;
            Su7Driver.SetSimAtlasEnabled(true);
            Su7Driver.Plan(Road, Su7Env, 0.0, EAIDifficulty::High);
            TestTrue(TEXT("Surgical Fix 4b: SU7 Ultra activates SimAtlas cleanly"),
                Su7Driver.IsSimAtlasActive() && Su7Driver.SimAtlas.IsValid());
        }
    }

    return true;
}
#endif
