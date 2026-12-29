#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourAero.h"
#include "TourBrakeController.h"
#include "TourBrakeHardware.h"
#include "TourContact.h"
#include "TourPhysicsCore.h"
#include "TourSuspensionGeometry.h"
#include "TourVehicle.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../Track/TourTrackRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS

// Bot Item 479 — Physics 1.4 Pillar 1 Unit & Integration Test Suite:
//   1. Overdamped 1-DOF Elastic Driveline (FGt3DrivelineTable[5], zeta_t = 0.78, overshoot <= 2.5%)
//   2. Zero-Double-Counting Gear-Reflected Wheel Rotational Inertia (G2 vs G6 vs Clutch-Open Blip & 2-DOF burnout)
//   3. Per-Car Aero Yaw CoP Stability (20 car x circuit combos @ 15 deg >= +20 mm), ISA Density & Ambient Wind Vector
//   4. Dirty-Air Wake Brake Cooling & Cooling Drag Dual Closure (Draft = 0.0 vs 0.80 realistic Monza disc temp rise)
//   5. Opt-In Endurance Fuel Stint Mass/CG Framework (FGt3FuelTankTable[5], BSFC burn, 0-ULP when disabled)
//   6. Xiaomi SU7 Ultra EV Strict Isolation & Bit-Exact Hash Lock (0xABADB4E0010E52CC)
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics14DrivelineAeroTest,
    "UnrealTour.Physics.Physics14DrivelineAero",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics14DrivelineAeroTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;
    using namespace TourUltra;

    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS14_P1 %s"), *Line);
    };

    const ETourVehicleId AllGt3Cars[5] = {
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R,
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3,
    };

    const ETourAeroTrimPackage AllTrims[4] = {
        ETourAeroTrimPackage::SilverstoneBaseline,
        ETourAeroTrimPackage::SpaMediumLow,
        ETourAeroTrimPackage::SuzukaHighDownforce,
        ETourAeroTrimPackage::MonzaLowDrag,
    };

    auto FlatRoad = [](FVector, double& Beyond) -> double
    {
        Beyond = -1.0;
        return 0.0;
    };

    auto NoOpObserve = [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {};

    auto MakeGt3Body = [](const FVehicleEntry& Entry, const FVehicleProfile& Prof, double SpeedMps) -> TourContact::FBody
    {
        TourContact::FBody B;
        B.X = FVector(0.0, 0.0, 0.50);
        B.V = FVector(SpeedMps, 0.0, 0.0);
        B.W = FVector::ZeroVector;
        B.R = FQuat::Identity;
        B.MassKg = Prof.MassKg;
        B.Gravity = -9.81;
        const FVector BoxI = TourSuspension::ComputeBoxInertia(Prof.MassKg, Entry.LengthM, Entry.WidthM, 0.64);
        const FVector Scale = TourVehicle::FSuspensionSpec::ForVehicle(Entry.VehicleId).InertiaTensorScale;
        B.Moment = FVector(BoxI.X * Scale.X, BoxI.Y * Scale.Y, BoxI.Z * Scale.Z);
        return B;
    };

    auto MakeSu7Body = [](double SpeedMps) -> TourContact::FBody
    {
        TourContact::FBody B;
        B.X = FVector(0.0, 0.0, 0.50);
        B.V = FVector(SpeedMps, 0.0, 0.0);
        B.W = FVector::ZeroVector;
        B.R = FQuat::Identity;
        const double BodyMass = FSpec::Mass;
        B.MassKg = BodyMass;
        B.Moment = FVector(
            BodyMass * (1.96 * 1.96 + 0.66 * 0.66) / 12.0,
            BodyMass * (4.88 * 4.88 + 0.66 * 0.66) / 12.0,
            BodyMass * (4.88 * 4.88 + 1.96 * 1.96) / 12.0);
        B.Gravity = -9.81;
        return B;
    };

    constexpr double Dt60 = 1.0 / 60.0;
    constexpr double Dt960 = 1.0 / 960.0;
    constexpr double Dt30 = 1.0 / 30.0;
    constexpr int32 Sub960From60 = 16;

    // =========================================================================
    // 1. Overdamped 1-DOF Elastic Driveline (FGt3DrivelineTable[5], zeta_t=0.78)
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const FGt3DrivelineProfile& Drv = FGt3DrivelineTable::Find(Id);

            // 1A: Table bounds & 2nd-gear natural frequency check (14.5..16.2 Hz)
            const double Ng2 = Prof.GearRatios[1] * Prof.FinalDrive;
            const double IeAxle2 = Prof.DrivetrainEfficiency * Prof.EngineInertiaKgM2 * Ng2 * Ng2;
            const double IwAxle = 2.0 * Drv.RearWheelInertiaKgM2;
            const double Ieq2 = (IeAxle2 * IwAxle) / (IeAxle2 + IwAxle);
            const double Fn2Hz = FMath::Sqrt(Drv.TorsionalStiffnessNmPerRad / Ieq2) / UE_DOUBLE_TWO_PI;

            TestTrue(FString::Printf(
                    TEXT("Driveline table %s: IwF=%.2f IwR=%.2f Kt=%.0f zeta=%.2f fn2=%.2fHz"),
                    Entry.Id, Drv.FrontWheelInertiaKgM2, Drv.RearWheelInertiaKgM2,
                    Drv.TorsionalStiffnessNmPerRad, Drv.TorsionalDampingRatio, Fn2Hz),
                Drv.VehicleId == Id &&
                Drv.FrontWheelInertiaKgM2 >= 1.15 && Drv.FrontWheelInertiaKgM2 <= 1.25 &&
                Drv.RearWheelInertiaKgM2 >= 1.44 && Drv.RearWheelInertiaKgM2 <= 1.55 &&
                Drv.TorsionalDampingRatio >= Gt3DrivelineMinDampingRatio &&
                FMath::IsNearlyEqual(Drv.TorsionalDampingRatio, 0.78, 1.e-9) &&
                Fn2Hz >= 14.5 && Fn2Hz <= 16.2);

            // 1B: Pure step-torque ODE response at 960 Hz and coarse 30 Hz (A-stable, overshoot <= 2.5%)
            auto CheckPureStep = [&](double StepDt, int32 Steps, double& OutOvPct, double& OutFinalErrPct)
            {
                FDrivelineTorsionState St;
                constexpr double InputNm = 3200.0;
                double PeakNm = 0.0;
                double LastNm = 0.0;
                for (int32 K = 0; K < Steps; ++K)
                {
                    LastNm = StepTorsionalDriveline(St, InputNm,
                        Drv.TorsionalStiffnessNmPerRad, Drv.TorsionalDampingRatio, Ieq2, StepDt);
                    PeakNm = FMath::Max(PeakNm, LastNm);
                }
                OutOvPct = FMath::Max(0.0, 100.0 * (PeakNm / InputNm - 1.0));
                OutFinalErrPct = 100.0 * FMath::Abs(LastNm - InputNm) / InputNm;
            };

            double Ov960 = 0.0, Err960 = 0.0, Ov30 = 0.0, Err30 = 0.0;
            CheckPureStep(Dt960, 480, Ov960, Err960);
            CheckPureStep(Dt30, 20, Ov30, Err30);

            // 1C: Live 960 Hz 3rd-gear WOT tip-in: elastic vs rigid comparison
            auto RunTipIn = [&](bool bElastic, double& OutOvershootPct, double& OutMaxStepDeltaNm, double& OutSteadyNm)
            {
                const double SpeedMps = 40.0;
                const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.bElasticDriveline = bElastic;
                VS.bManualShiftMode = true;
                VS.AssistConfig.TcLevel = 0.0;
                VS.AssistConfig.EscLevel = 0.0;
                VS.Gear = 3;
                VS.PendingGear = 3;
                VS.ClutchEngagement = 1.0;
                VS.EngineThrottle = 0.0;
                VS.LastAxleTorqueNm = 0.0;
                const double SyncRpm = (SpeedMps / RearR) * Prof.GearRatios[2] * Prof.FinalDrive * (60.0 / UE_DOUBLE_TWO_PI);
                VS.EngineRpm = FMath::Clamp(SyncRpm, Prof.IdleRpm + 200.0, Prof.RedlineRpm - 500.0);
                if (Prof.bTurbocharged) VS.TurboBoostNorm = 1.0;
                for (int32 W = 0; W < 4; ++W)
                {
                    VS.WheelOmega[W] = SpeedMps / FMath::Max(0.1, Prof.WheelRadiusForCorner(W));
                    VS.WheelDynInitialized[W] = true;
                }
                FContact C[4];
                for (int32 W = 0; W < 4; ++W)
                {
                    C[W].LoadN = (W < 2) ? 3500.0 : 5800.0;
                    C[W].SpeedMps = SpeedMps;
                    C[W].Asphalt = true;
                    C[W].GripScale = 1.0;
                    C[W].SurfaceKind = 0;
                }
                FBattery Pack;
                double PeakNm = 0.0, SteadySum = 0.0, PrevNm = 0.0;
                OutMaxStepDeltaNm = 0.0;
                int32 SteadyCnt = 0;
                for (int32 K = 0; K < 384; ++K)
                {
                    if (Prof.bTurbocharged) VS.TurboBoostNorm = 1.0;
                    TourUltra::Step(C, SpeedMps, 1.0, 0.0, Pack, &VS, Dt960);
                    const double Cur = VS.LastAxleTorqueNm;
                    PeakNm = FMath::Max(PeakNm, Cur);
                    if (K > 0) OutMaxStepDeltaNm = FMath::Max(OutMaxStepDeltaNm, FMath::Abs(Cur - PrevNm));
                    PrevNm = Cur;
                    if (K >= 288) { SteadySum += Cur; ++SteadyCnt; }
                }
                OutSteadyNm = SteadySum / FMath::Max(1, SteadyCnt);
                OutOvershootPct = (OutSteadyNm > 1.0) ? FMath::Max(0.0, 100.0 * (PeakNm / OutSteadyNm - 1.0)) : 999.0;
            };

            double ElOv = 0.0, ElDelta = 0.0, ElSteady = 0.0;
            double RigOv = 0.0, RigDelta = 0.0, RigSteady = 0.0;
            RunTipIn(true, ElOv, ElDelta, ElSteady);
            RunTipIn(false, RigOv, RigDelta, RigSteady);

            Print(FString::Printf(
                TEXT("driveline car=%s fn2=%.2fHz pureOv960=%.3f%% pureOv30=%.3f%% liveElOv=%.3f%% elMaxStep=%.1fNm rigMaxStep=%.1fNm steadyEl=%.1fNm steadyRig=%.1fNm"),
                Entry.Id, Fn2Hz, Ov960, Ov30, ElOv, ElDelta, RigDelta, ElSteady, RigSteady));

            TestTrue(FString::Printf(
                    TEXT("Elastic driveline %s: pureOv960=%.3f%%<=2.5, pureOv30=%.3f%%<=2.5, liveOv=%.3f%%<=2.5, smoothDelta=%.1f<%.1f"),
                    Entry.Id, Ov960, Ov30, ElOv, ElDelta, RigDelta),
                Ov960 <= 2.5 && Err960 < 0.05 &&
                Ov30 <= 2.5 && Err30 < 0.10 &&
                ElOv <= 2.5 &&
                ElDelta < RigDelta * 0.70 &&
                FMath::Abs(ElSteady - RigSteady) < RigSteady * 0.02);
        }
    }

    // =========================================================================
    // 2. Zero-Double-Counting Gear-Reflected Wheel Rotational Inertia
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const FGt3DrivelineProfile& Drv = FGt3DrivelineTable::Find(Id);

            // 2A: Analytic effective wheel inertia ordering & zero-double-counting dropout
            const double IwF   = ComputeEffectiveWheelInertiaKgM2(Prof, 0, 2, 1.0, false, 0.0, true);
            const double IwG1  = ComputeEffectiveWheelInertiaKgM2(Prof, 2, 1, 1.0, false, 0.0, true);
            const double IwG2  = ComputeEffectiveWheelInertiaKgM2(Prof, 2, 2, 1.0, false, 0.0, true);
            const double IwG3  = ComputeEffectiveWheelInertiaKgM2(Prof, 2, 3, 1.0, false, 0.0, true);
            const double IwG6  = ComputeEffectiveWheelInertiaKgM2(Prof, 2, 6, 1.0, false, 0.0, true);
            const double IwN   = ComputeEffectiveWheelInertiaKgM2(Prof, 2, 0, 1.0, false, 0.0, true);
            const double IwBlp = ComputeEffectiveWheelInertiaKgM2(Prof, 2, 2, 1.0, true,  0.0, true);
            const double IwBrn = ComputeEffectiveWheelInertiaKgM2(Prof, 2, 1, 1.0, false, 1.0, true);
            const double IwOff = ComputeEffectiveWheelInertiaKgM2(Prof, 2, 1, 1.0, false, 0.0, false);

            TestTrue(FString::Printf(
                    TEXT("Reflected Iw %s: F=%.2f G1=%.2f > G2=%.2f > G3=%.2f > G6=%.2f > bare=%.2f (blip=%.2f burnout=%.2f off=%.2f)"),
                    Entry.Id, IwF, IwG1, IwG2, IwG3, IwG6, Drv.RearWheelInertiaKgM2, IwBlp, IwBrn, IwOff),
                FMath::IsNearlyEqual(IwF, Drv.FrontWheelInertiaKgM2, 1.e-12) &&
                FMath::IsNearlyEqual(IwN, Drv.RearWheelInertiaKgM2, 1.e-12) &&
                FMath::IsNearlyEqual(IwBlp, Drv.RearWheelInertiaKgM2, 1.e-12) &&
                FMath::IsNearlyEqual(IwBrn, Drv.RearWheelInertiaKgM2, 1.e-12) &&
                FMath::IsNearlyEqual(IwOff, FSpec::WheelInertiaKgM2, 1.e-12) &&
                IwG1 > IwG2 && IwG2 > IwG3 && IwG3 > IwG6 && IwG6 > Drv.RearWheelInertiaKgM2 + 0.8);

            // 2B: Live 960 Hz heavy-brake rear-wheel ODE probe (G2 vs G6 vs Clutch-Open Blip)
            auto ProbeBrakeDecel = [&](int32 Gear, bool bClutchOpenBlip, double& OutDw, double& OutImpliedIw)
            {
                const double SpeedMps = 95.0 / 3.6;
                const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
                const double InitOmega = SpeedMps / RearR;

                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.bManualShiftMode = true;
                VS.bWheelDynamics = true;
                VS.BrakeControllerConfig.Abs.bEnabled = false;
                VS.Gear = Gear;
                VS.PendingGear = Gear;
                VS.ClutchEngagement = bClutchOpenBlip ? 0.0 : 1.0;
                VS.ShiftBlipTimer = bClutchOpenBlip ? 0.08 : 0.0;
                const double SyncRpm = InitOmega * Prof.GearRatios[Gear - 1] * Prof.FinalDrive * (60.0 / UE_DOUBLE_TWO_PI);
                VS.EngineRpm = FMath::Clamp(SyncRpm, Prof.IdleRpm + 200.0, Prof.RedlineRpm - 200.0);

                FContact C[4];
                for (int32 W = 0; W < 4; ++W)
                {
                    C[W].LoadN = (W < 2) ? 4500.0 : 1400.0;
                    C[W].SpeedMps = SpeedMps;
                    C[W].Asphalt = true;
                    C[W].GripScale = 1.0;
                    C[W].SurfaceKind = 0;
                }
                FBattery Pack;

                for (int32 K = 0; K < 80; ++K)
                {
                    if (bClutchOpenBlip) { VS.ShiftBlipTimer = 0.08; VS.ClutchEngagement = 0.0; }
                    for (int32 W = 0; W < 4; ++W)
                    {
                        VS.WheelOmega[W] = SpeedMps / FMath::Max(0.1, Prof.WheelRadiusForCorner(W));
                        VS.WheelDynInitialized[W] = true;
                        VS.Tire[W].RelaxKappa = 0.0;
                    }
                    TourUltra::Step(C, SpeedMps, 0.0, 1.0, Pack, &VS, Dt960);
                }
                for (int32 W = 0; W < 4; ++W)
                {
                    VS.WheelOmega[W] = SpeedMps / FMath::Max(0.1, Prof.WheelRadiusForCorner(W));
                    VS.WheelDynInitialized[W] = true;
                }
                double Impulse = 0.0;
                for (int32 K = 0; K < 16; ++K)
                {
                    if (bClutchOpenBlip) { VS.ShiftBlipTimer = 0.08; VS.ClutchEngagement = 0.0; }
                    const FOutput Out = TourUltra::Step(C, SpeedMps, 0.0, 1.0, Pack, &VS, Dt960);
                    const FWheel& RW = Out.Wheel[2];
                    const double FxTread = RW.Fx + RW.PlowDragN + RW.WaterDragN;
                    const double NetTq = VS.WheelDriveTorqueRequestNm[2] - RW.BrakeTotalTorqueNm
                        - RW.RollingN * RearR - FxTread * RearR;
                    Impulse += FMath::Abs(NetTq) * Dt960;
                }
                OutDw = InitOmega - VS.WheelOmega[2];
                OutImpliedIw = (OutDw > 1.e-4) ? (Impulse / OutDw) : 0.0;
            };

            double DwG2 = 0.0, ImpIwG2 = 0.0;
            double DwG6 = 0.0, ImpIwG6 = 0.0;
            double DwBlip = 0.0, ImpIwBlip = 0.0;
            ProbeBrakeDecel(2, false, DwG2, ImpIwG2);
            ProbeBrakeDecel(6, false, DwG6, ImpIwG6);
            ProbeBrakeDecel(2, true,  DwBlip, ImpIwBlip);

            Print(FString::Printf(
                TEXT("reflected_brake car=%s dwG2=%.3f dwG6=%.3f dwBlip=%.3f impIwG2=%.2f(exp=%.2f) impIwG6=%.2f(exp=%.2f) impIwBlip=%.2f(exp=%.2f)"),
                Entry.Id, DwG2, DwG6, DwBlip, ImpIwG2, IwG2, ImpIwG6, IwG6, ImpIwBlip, Drv.RearWheelInertiaKgM2));

            TestTrue(FString::Printf(
                    TEXT("Live reflected inertia %s: impIwG2=%.2f > impIwG6=%.2f > impIwBlip=%.2f (~%.2f bare)"),
                    Entry.Id, ImpIwG2, ImpIwG6, ImpIwBlip, Drv.RearWheelInertiaKgM2),
                ImpIwG2 > ImpIwG6 * 1.8 &&
                ImpIwG6 > ImpIwBlip * 1.3 &&
                DwBlip > DwG6 * 1.3 &&
                DwG6 > DwG2 * 1.8 &&
                FMath::Abs(ImpIwBlip - Drv.RearWheelInertiaKgM2) < 0.15);
        }
    }

    // =========================================================================
    // 3. Per-Car Aero Yaw CoP Stability (20 Combos @ 15 deg), ISA Density & Wind
    // =========================================================================
    {
        // 3A: ISA air density accuracy against RFC Spa (430 m, 16 C) & Monza (180 m, 26 C)
        const double RhoSea   = TourAero::ComputeIsaAirDensityKgM3(0.0, 15.0);
        const double RhoSpa   = TourAero::ComputeIsaAirDensityKgM3(430.0, 16.0);
        const double RhoMonza = TourAero::ComputeIsaAirDensityKgM3(180.0, 26.0);
        Print(FString::Printf(TEXT("isa_rho sea=%.6f spa=%.6f monza=%.6f"), RhoSea, RhoSpa, RhoMonza));

        TestEqual(TEXT("ISA sea-level 0 m / 15 C air density is 0-ULP 1.225 kg/m^3"), RhoSea, FSpec::AirDensity);
        TestTrue(FString::Printf(TEXT("ISA Spa 430 m / 16 C air density %.4f ~ 1.1598 kg/m^3"), RhoSpa),
            FMath::Abs(RhoSpa - 1.1598) < 0.0010);
        TestTrue(FString::Printf(TEXT("ISA Monza 180 m / 26 C air density %.4f ~ 1.1550 kg/m^3"), RhoMonza),
            FMath::Abs(RhoMonza - 1.1550) < 0.0010);

        // 3B: 20 car x trim combos @ 0/10/15 deg yaw AND 5 m/s crosswind
        double MinCp15Mm = 1.e9;
        double MinCpCrosswindMm = 1.e9;
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            for (const ETourAeroTrimPackage Trim : AllTrims)
            {
                const TourAero::FGt3AeroTrimRow& Row = TourAero::GetGt3AeroTrim(Trim);
                const TourAero::FAeroMap Map = TourAero::FAeroMap::ForVehicle(Prof, Trim, Row.DefaultBrakeDuctOpening);

                TourAero::FAeroState S0;
                S0.SpeedMps = 250.0 / 3.6;
                S0.RideHeightFrontM = Map.RideHeightRefFrontM;
                S0.RideHeightRearM = Map.RideHeightRefRearM;
                const TourAero::FAeroOutput O0 = TourAero::Evaluate(S0, Map);

                // Standard still-air environment must be bit-exact 0-ULP identical
                const TourAero::FAeroOutput O0Env = TourAero::EvaluateWithEnvironment(
                    S0, Map, TourAero::FAeroEnvironment::SeaLevelStandard());
                TestTrue(FString::Printf(TEXT("%s/%s standard still-air 0-ULP parity"), Entry.Id, Row.Name),
                    O0Env.DragN == O0.DragN &&
                    O0Env.DownforceN == O0.DownforceN &&
                    O0Env.FrontBalanceEff == O0.FrontBalanceEff &&
                    O0Env.CpBehindCgM == O0.CpBehindCgM);

                TourAero::FAeroState S15 = S0;
                S15.YawRad = FMath::DegreesToRadians(15.0);
                const TourAero::FAeroOutput O15 = TourAero::Evaluate(S15, Map);
                const double Cp15Mm = O15.CpBehindCgM * 1000.0;
                MinCp15Mm = FMath::Min(MinCp15Mm, Cp15Mm);

                // Headwind (-5 m/s), Tailwind (+5 m/s), Crosswind (+5 m/s Y)
                const FVector CarVel(S0.SpeedMps, 0.0, 0.0);
                const TourAero::FAeroEnvironment HeadEnv = TourAero::FAeroEnvironment::FromAltitudeAndTemp(0.0, 15.0, FVector(-5.0, 0.0, 0.0));
                const TourAero::FAeroEnvironment TailEnv = TourAero::FAeroEnvironment::FromAltitudeAndTemp(0.0, 15.0, FVector(+5.0, 0.0, 0.0));
                const TourAero::FAeroEnvironment CrossEnv = TourAero::FAeroEnvironment::FromAltitudeAndTemp(0.0, 15.0, FVector(0.0, +5.0, 0.0));

                const TourAero::FAeroOutput OHead = TourAero::EvaluateWithEnvironment(S0, Map, HeadEnv, CarVel, FVector::ForwardVector, FVector::RightVector, true);
                const TourAero::FAeroOutput OTail = TourAero::EvaluateWithEnvironment(S0, Map, TailEnv, CarVel, FVector::ForwardVector, FVector::RightVector, true);
                const TourAero::FAeroOutput OCross = TourAero::EvaluateWithEnvironment(S0, Map, CrossEnv, CarVel, FVector::ForwardVector, FVector::RightVector, true);
                const double CpCrossMm = OCross.CpBehindCgM * 1000.0;
                MinCpCrosswindMm = FMath::Min(MinCpCrosswindMm, CpCrossMm);

                TestTrue(FString::Printf(
                        TEXT("Aero yaw & wind %s/%s: cp15=%.1fmm>=20, cpCross=%.1fmm>=20, bal15(%.4f)<bal0(%.4f)"),
                        Entry.Id, Row.Name, Cp15Mm, CpCrossMm, O15.FrontBalanceEff, O0.FrontBalanceEff),
                    Cp15Mm >= 20.0 &&
                    CpCrossMm >= 20.0 &&
                    O15.FrontBalanceEff < O0.FrontBalanceEff - 0.004 &&
                    OHead.DragN > O0.DragN && OHead.DownforceN > O0.DownforceN &&
                    OTail.DragN < O0.DragN && OTail.DownforceN < O0.DownforceN &&
                    OCross.SideForceN > 50.0);
            }
        }
        Print(FString::Printf(TEXT("aero_yaw_wind combos=20 minCp15Mm=%.2f minCpCross5MpsMm=%.2f"), MinCp15Mm, MinCpCrosswindMm));

        // 3C: Live TourUltra::Step air density scaling (Spa 430 m vs Sea Level)
        {
            const FVehicleProfile Prof = MakeProfile(GetVehicleSpec(ETourVehicleId::HuracanGt3));
            FVehicleState VSSea, VSSpa;
            VSSea.ApplyProfile(Prof);
            VSSpa.ApplyProfile(Prof);
            VSSpa.AeroAirDensityKgM3 = RhoSpa;
            FContact C[4];
            for (int32 W = 0; W < 4; ++W) { C[W].LoadN = 4000.0; C[W].SpeedMps = 70.0; C[W].Asphalt = true; }
            FBattery P1, P2;
            const FOutput OSea = TourUltra::Step(C, 70.0, 0.5, 0.0, P1, &VSSea, Dt960);
            const FOutput OSpa = TourUltra::Step(C, 70.0, 0.5, 0.0, P2, &VSSpa, Dt960);
            const double ExpectedRatio = RhoSpa / FSpec::AirDensity;
            TestTrue(FString::Printf(TEXT("Live Spa air density scales aero Drag/Downforce by %.4f (got %.4f/%.4f)"),
                    ExpectedRatio, OSpa.DragN / OSea.DragN, OSpa.DownN / OSea.DownN),
                FMath::IsNearlyEqual(OSpa.DragN / OSea.DragN, ExpectedRatio, 1.e-4) &&
                FMath::IsNearlyEqual(OSpa.DownN / OSea.DownN, ExpectedRatio, 1.e-4));
        }
    }

    // =========================================================================
    // 4. Dirty-Air Wake Brake Cooling & Cooling Drag Closure (Draft = 0 vs 0.80)
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);

            // 4A: CoolingDragN scales with DraftDragFactor when Draft > 0
            const TourAero::FAeroMap MonzaMap = TourAero::FAeroMap::ForVehicle(Prof, ETourAeroTrimPackage::MonzaLowDrag, 1.0);
            TourAero::FAeroState SClean;
            SClean.SpeedMps = 250.0 / 3.6;
            SClean.RideHeightFrontM = MonzaMap.RideHeightRefFrontM;
            SClean.RideHeightRearM = MonzaMap.RideHeightRefRearM;
            SClean.DraftFactor = 0.0;
            const TourAero::FAeroOutput OClean = TourAero::Evaluate(SClean, MonzaMap);
            TourAero::FAeroState SDraft = SClean;
            SDraft.DraftFactor = 0.80;
            const TourAero::FAeroOutput ODraft = TourAero::Evaluate(SDraft, MonzaMap);

            TestTrue(FString::Printf(TEXT("Monza wake CoolingDrag %s: clean=%.2fN draft=%.2fN ratio=%.3f (exp=%.3f)"),
                    Entry.Id, OClean.CoolingDragN, ODraft.CoolingDragN,
                    ODraft.CoolingDragN / FMath::Max(1.e-6, OClean.CoolingDragN), ODraft.DraftDragFactor),
                OClean.CoolingDragN > 15.0 &&
                FMath::IsNearlyEqual(ODraft.CoolingDragN, OClean.CoolingDragN * ODraft.DraftDragFactor, 1.e-6));

            // 4B: Live Monza 3-stop thermal rise in dirty air (Draft = 0.80 vs 0.0)
            auto RunMonza3Stop = [&](double Draft, double& OutPeakDiscC, double& OutMinFade)
            {
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.ApplyCircuitAeroAndBrakeDuct(ETourAeroTrimPackage::MonzaLowDrag, 1.0);
                VS.AeroDraft = Draft;
                VS.bManualShiftMode = true;
                VS.Gear = 4;
                VS.PendingGear = 4;
                VS.ClutchEngagement = 1.0;
                FBattery Pack;
                OutPeakDiscC = 0.0;
                OutMinFade = 1.0;
                const double V0 = 265.0 / 3.6;
                const double V1 = 80.0 / 3.6;
                const double VCool = 240.0 / 3.6;
                for (int32 Stop = 0; Stop < 3; ++Stop)
                {
                    for (int32 K = 0; K < 90; ++K)
                    {
                        const double VCur = FMath::Lerp(V0, V1, (K + 0.5) / 90.0);
                        VS.AeroDraft = Draft;
                        FContact C[4];
                        for (int32 W = 0; W < 4; ++W)
                        {
                            C[W].LoadN = (W < 2) ? 5800.0 : 2600.0;
                            C[W].SpeedMps = VCur;
                            C[W].Asphalt = true;
                            VS.WheelOmega[W] = VCur / FMath::Max(0.1, Prof.WheelRadiusForCorner(W));
                            VS.WheelDynInitialized[W] = true;
                        }
                        const FOutput Out = TourUltra::Step(C, VCur, 0.0, 0.92, Pack, &VS, Dt30);
                        OutPeakDiscC = FMath::Max(OutPeakDiscC, Out.Wheel[0].BrakeDiscSurfaceC);
                        OutMinFade = FMath::Min(OutMinFade, Out.BrakeFluidFadeMin);
                    }
                    for (int32 K = 0; K < 300; ++K)
                    {
                        VS.AeroDraft = Draft;
                        FContact C[4];
                        for (int32 W = 0; W < 4; ++W)
                        {
                            C[W].LoadN = (W < 2) ? 3800.0 : 4800.0;
                            C[W].SpeedMps = VCool;
                            C[W].Asphalt = true;
                            VS.WheelOmega[W] = VCool / FMath::Max(0.1, Prof.WheelRadiusForCorner(W));
                            VS.WheelDynInitialized[W] = true;
                        }
                        const FOutput Out = TourUltra::Step(C, VCool, 0.55, 0.0, Pack, &VS, Dt30);
                        OutPeakDiscC = FMath::Max(OutPeakDiscC, Out.Wheel[0].BrakeDiscSurfaceC);
                        OutMinFade = FMath::Min(OutMinFade, Out.BrakeFluidFadeMin);
                    }
                }
            };

            double DiscClean = 0.0, FadeClean = 1.0, DiscDraft = 0.0, FadeDraft = 1.0;
            RunMonza3Stop(0.0, DiscClean, FadeClean);
            RunMonza3Stop(0.80, DiscDraft, FadeDraft);
            const double DeltaDiscC = DiscDraft - DiscClean;

            Print(FString::Printf(
                TEXT("wake_brake car=%s clean=%.1fC draft=%.1fC delta=%+.1fC minFade=%.3f"),
                Entry.Id, DiscClean, DiscDraft, DeltaDiscC, FMath::Min(FadeClean, FadeDraft)));

            TestTrue(FString::Printf(
                    TEXT("Monza dirty-air brake rise %s: clean=%.1fC draft=%.1fC delta=%+.1fC in [+15..+55 C], fade=%.3f"),
                    Entry.Id, DiscClean, DiscDraft, DeltaDiscC, FadeDraft),
                DeltaDiscC >= 15.0 && DeltaDiscC <= 55.0 && FadeDraft > 0.70);
        }
    }

    // =========================================================================
    // 5. Opt-In Stint Fuel Mass/CG Framework (FGt3FuelTankTable[5] & BSFC Burn)
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const FGt3FuelTankProfile& Tank = FGt3FuelTankTable::Find(Id);

            // 5A: Default opt-in OFF => 0-ULP inactive
            FVehicleState VSOff;
            VSOff.ApplyProfile(Prof);
            TestFalse(FString::Printf(TEXT("Fuel stint %s defaults disabled"), Entry.Id), VSOff.FuelStint.bEnabled);
            TestEqual(FString::Printf(TEXT("Fuel stint %s default EffectiveMassKg == dry"), Entry.Id),
                VSOff.FuelStint.EffectiveMassKg, Prof.MassKg);
            TestEqual(FString::Printf(TEXT("Fuel stint %s default EffectiveCg == dry"), Entry.Id),
                VSOff.FuelStint.EffectiveCgFromFrontM, Prof.CgFromFrontAxleM);

            // 5B: Opt-in +60 kg stint load: exact CG shift + 10 s live WOT BSFC burn
            FVehicleState VSOn;
            VSOn.ApplyProfile(Prof);
            VSOn.ConfigureFuelStint(60.0, true);
            const double InitMassKg = VSOn.FuelStint.EffectiveMassKg;
            const double InitCgX = VSOn.FuelStint.EffectiveCgFromFrontM;
            const double DeltaCgXMm = (InitCgX - Prof.CgFromFrontAxleM) * 1000.0;
            const double DryFrontPct = (1.0 - Prof.CgFromFrontAxleM / Prof.WheelbaseM) * 100.0;
            const double WetFrontPct = (1.0 - InitCgX / Prof.WheelbaseM) * 100.0;

            // Verify vehicle-specific real tank layout shifts from RFC table
            if (Id == ETourVehicleId::Porsche992Gt3R)
            {
                TestTrue(FString::Printf(TEXT("992 front-trunk +60 kg shifts CG forward dCgX=%.2fmm (-42 mm)"), DeltaCgXMm),
                    DeltaCgXMm < -39.0 && DeltaCgXMm > -45.0 && WetFrontPct > DryFrontPct + 1.4);
            }
            else if (Id == ETourVehicleId::MercedesAmgGt3Evo || Id == ETourVehicleId::BmwM4Gt3)
            {
                TestTrue(FString::Printf(TEXT("%s rear-mid +60 kg shifts CG rearward dCgX=%+.2fmm (+28.7 mm)"), Entry.Id, DeltaCgXMm),
                    DeltaCgXMm > 26.0 && DeltaCgXMm < 31.5 && WetFrontPct < DryFrontPct - 0.8);
            }
            else
            {
                TestTrue(FString::Printf(TEXT("%s mid-cell +60 kg keeps CG nearly neutral dCgX=%+.2fmm (< 6.5 mm)"), Entry.Id, DeltaCgXMm),
                    FMath::Abs(DeltaCgXMm) < 6.5);
            }

            // Step 10 s of 5th-gear WOT through TourUltra::Step (well below redline in full powerband)
            // and verify monotonic BSFC fuel consumption (~0.25..0.38 kg over 10 s WOT).
            VSOn.bManualShiftMode = true;
            VSOn.Gear = 5;
            VSOn.PendingGear = 5;
            VSOn.ClutchEngagement = 1.0;
            const double SpeedMps = 60.0;
            const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
            VSOn.EngineRpm = FMath::Clamp(
                (SpeedMps / RearR) * Prof.GearRatios[4] * Prof.FinalDrive * (60.0 / UE_DOUBLE_TWO_PI),
                Prof.IdleRpm + 500.0, Prof.RedlineRpm - 500.0);
            if (Prof.bTurbocharged) VSOn.TurboBoostNorm = 1.0;
            FContact C[4];
            for (int32 W = 0; W < 4; ++W)
            {
                C[W].LoadN = (W < 2) ? 3500.0 : 5200.0;
                C[W].SpeedMps = SpeedMps;
                C[W].Asphalt = true;
            }
            FBattery Pack;
            double PrevFuel = VSOn.FuelStint.FuelKg;
            bool bMonotonicBurn = true;
            for (int32 K = 0; K < 600; ++K) // 10.0 s at 60 Hz
            {
                if (Prof.bTurbocharged) VSOn.TurboBoostNorm = 1.0;
                TourUltra::Step(C, SpeedMps, 1.0, 0.0, Pack, &VSOn, Dt60);
                if (VSOn.FuelStint.FuelKg > PrevFuel + 1.e-12) bMonotonicBurn = false;
                PrevFuel = VSOn.FuelStint.FuelKg;
            }

            const double BurnedKg = VSOn.FuelStint.FuelBurnedKg;
            const double PostCgX = VSOn.FuelStint.EffectiveCgFromFrontM;
            const bool bCgReturnedTowardDry = FMath::Abs(PostCgX - Prof.CgFromFrontAxleM) < FMath::Abs(InitCgX - Prof.CgFromFrontAxleM);

            Print(FString::Printf(
                TEXT("fuel_stint car=%s tankX=%.2fm dryMass=%.0f wetMass=%.0f dCgX=%+.2fmm dryF=%.2f%% wetF=%.2f%% burn10s=%.4fkg rate=%.4fkg/s"),
                Entry.Id, Tank.TankXFromFrontM, Prof.MassKg, InitMassKg, DeltaCgXMm, DryFrontPct, WetFrontPct,
                BurnedKg, VSOn.FuelStint.LastBurnRateKgPerS));

            TestTrue(FString::Printf(
                    TEXT("Fuel stint %s: mass=%.1f, monotonic=%d, burn10s=%.4fkg in [0.18..0.42], cgReturns=%d"),
                    Entry.Id, InitMassKg, bMonotonicBurn ? 1 : 0, BurnedKg, bCgReturnedTowardDry ? 1 : 0),
                FMath::IsNearlyEqual(InitMassKg, Prof.MassKg + 60.0, 1.e-9) &&
                FMath::IsNearlyEqual(VSOn.FuelStint.EffectiveMassKg, Prof.MassKg + VSOn.FuelStint.FuelKg, 1.e-9) &&
                bMonotonicBurn &&
                BurnedKg >= 0.18 && BurnedKg <= 0.42 &&
                bCgReturnedTowardDry);

            // 5C: Closed-loop 960 Hz TourContact::Solve fuel mass/CG bridge verification
            // (verifies live NormalSumN, GravityN, front/rear static weight split, burn & FForceLedger closure).
            FVehicleState VSBridgeDry, VSBridgeWet;
            VSBridgeDry.ApplyProfile(Prof);
            VSBridgeWet.ApplyProfile(Prof);
            VSBridgeWet.ConfigureFuelStint(60.0, true);
            TourContact::FBody BodyDry = MakeGt3Body(Entry, Prof, 0.0);
            TourContact::FBody BodyWet = MakeGt3Body(Entry, Prof, 0.0);
            FBattery PackDry, PackWet;
            TourContact::FControls RestCtrl;
            TourContact::FResult ResDry, ResWet;
            TourContact::Solve(BodyDry, RestCtrl, PackDry, Dt60, Sub960From60, FlatRoad, NoOpObserve, ResDry, &VSBridgeDry);
            TourContact::Solve(BodyWet, RestCtrl, PackWet, Dt60, Sub960From60, FlatRoad, NoOpObserve, ResWet, &VSBridgeWet);
            const double DryFrontFzShare = (ResDry.Ledger.WheelFz[0] + ResDry.Ledger.WheelFz[1]) / FMath::Max(1.0, ResDry.Ledger.NormalSumN);
            const double WetFrontFzShare = (ResWet.Ledger.WheelFz[0] + ResWet.Ledger.WheelFz[1]) / FMath::Max(1.0, ResWet.Ledger.NormalSumN);
            const double DeltaGravityN = ResWet.Ledger.GravityN - ResDry.Ledger.GravityN;
            const double DeltaNormalN = ResWet.Ledger.NormalSumN - ResDry.Ledger.NormalSumN;
            const double ExpectedDeltaWeightN = 60.0 * 9.81;

            // Closed-loop 2.0 s WOT pull with opt-in fuel active must burn fuel and keep FForceLedger 100% closed
            FVehicleState VSBridgeRun;
            VSBridgeRun.ApplyProfile(Prof);
            VSBridgeRun.ConfigureFuelStint(60.0, true);
            const double RunSpeed = 35.0;
            VSBridgeRun.Gear = 3;
            VSBridgeRun.PendingGear = 3;
            VSBridgeRun.ClutchEngagement = 1.0;
            VSBridgeRun.EngineRpm = FMath::Clamp(
                (RunSpeed / RearR) * Prof.GearRatios[2] * Prof.FinalDrive * (60.0 / UE_DOUBLE_TWO_PI),
                Prof.IdleRpm + 500.0, Prof.RedlineRpm - 500.0);
            for (int32 W = 0; W < 4; ++W)
            {
                VSBridgeRun.WheelOmega[W] = RunSpeed / FMath::Max(0.1, Prof.WheelRadiusForCorner(W));
                VSBridgeRun.WheelDynInitialized[W] = true;
            }
            TourContact::FBody BodyRun = MakeGt3Body(Entry, Prof, RunSpeed);
            const FVector BaseRunMoment = BodyRun.Moment;
            FBattery PackRun;
            bool bBridgeRunLedgerOk = true;
            for (int32 K = 0; K < 120; ++K)
            {
                TourContact::FControls W;
                W.Pedal = 1.0;
                TourContact::FResult R;
                TourContact::Solve(BodyRun, W, PackRun, Dt60, Sub960From60, FlatRoad, NoOpObserve, R, &VSBridgeRun);
                BodyRun.MassKg = VSBridgeRun.FuelStint.EffectiveMassKg;
                BodyRun.Moment = BaseRunMoment * VSBridgeRun.FuelStint.InertiaScaleRatio;
                BodyRun.Advance(R.Force, R.Torque, Dt60);
                bBridgeRunLedgerOk = bBridgeRunLedgerOk && R.Ledger.Validate();
            }

            Print(FString::Printf(
                TEXT("fuel_bridge car=%s dGravN=%.1f dNormN=%.1f dryFShare=%.4f wetFShare=%.4f expectWetF=%.4f burn2s=%.4fkg led=%d"),
                Entry.Id, DeltaGravityN, DeltaNormalN, DryFrontFzShare, WetFrontFzShare, WetFrontPct / 100.0,
                VSBridgeRun.FuelStint.FuelBurnedKg, (ResDry.Ledger.Validate() && ResWet.Ledger.Validate() && bBridgeRunLedgerOk) ? 1 : 0));

            TestTrue(FString::Printf(
                    TEXT("Fuel bridge %s: dGrav=%.1fN dNorm=%.1fN wetFShare=%.4f vs %.4f burn2s=%.4fkg led=%d"),
                    Entry.Id, DeltaGravityN, DeltaNormalN, WetFrontFzShare, WetFrontPct / 100.0,
                    VSBridgeRun.FuelStint.FuelBurnedKg, bBridgeRunLedgerOk ? 1 : 0),
                ResDry.Ledger.Validate() && ResWet.Ledger.Validate() && bBridgeRunLedgerOk &&
                FMath::Abs(DeltaGravityN - ExpectedDeltaWeightN) < 2.0 &&
                FMath::Abs(DeltaNormalN - ExpectedDeltaWeightN) < 5.0 &&
                FMath::Abs(WetFrontFzShare - (WetFrontPct / 100.0)) < 0.002 &&
                VSBridgeRun.FuelStint.FuelBurnedKg > 0.02);
        }
    }

    // =========================================================================
    // 6. Xiaomi SU7 Ultra EV Isolation & Bit-Exact Hash Lock (0xABADB4E0010E52CC)
    // =========================================================================
    {
        const FVehicleProfile Su7Prof = MakeProfile(GetVehicleSpec(ETourVehicleId::Su7Ultra));
        FVehicleState Su7State;
        Su7State.ApplyProfile(Su7Prof);
        Su7State.ConfigureFuelStint(60.0, true); // Must be strictly ignored on EV

        TestTrue(TEXT("SU7 EV keeps elastic driveline, reflected inertia & fuel stint disabled"),
            !Su7State.bElasticDriveline &&
            !Su7State.bGearReflectedInertia &&
            !Su7State.FuelStint.bEnabled &&
            Su7State.FuelStint.FuelKg == 0.0 &&
            ComputeEffectiveWheelInertiaKgM2(Su7Prof, 2, 1, 1.0, false, 0.0, true) == FSpec::WheelInertiaKgM2);

        TourContact::FBody B = MakeSu7Body(0.0);
        FBattery Pack;
        uint64 Hash = 1469598103934665603ull;
        constexpr int32 TotalFrames = 570;
        for (int32 K = 0; K < TotalFrames; ++K)
        {
            const double T = K * Dt60;
            TourContact::FControls C;
            if (T < 4.0) C.Pedal = 1.0;
            else if (T < 6.5) { C.Pedal = 0.28; C.Steer = 2.5; }
            else C.Brake = 1.0;

            TourContact::FResult Res;
            TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &Su7State);
            B.Advance(Res.Force, Res.Torque, Dt60);

            if ((K % 6) == 0 || K == TotalFrames - 1)
            {
                const double Row[18] = {
                    B.X.X, B.X.Y, B.X.Z,
                    B.V.X, B.V.Y, B.V.Z,
                    B.W.X, B.W.Y, B.W.Z,
                    B.R.X, B.R.Y, B.R.Z, B.R.W,
                    Res.Force.X, Res.Force.Y, Res.Force.Z,
                    Pack.Soc,
                    Res.Power.FfbNormalized
                };
                Hash = TourPhysics::HashDoubles(Row, UE_ARRAY_COUNT(Row), Hash);
            }
        }
        static constexpr uint64 ExpectedSu7Hash = 0xABADB4E0010E52CCull;
        Print(FString::Printf(TEXT("su7_lock hash=0x%016llX expected=0x%016llX"),
            static_cast<unsigned long long>(Hash), static_cast<unsigned long long>(ExpectedSu7Hash)));
        TestEqual(TEXT("SU7 EV deterministic telemetry hash remains bit-exact 0xABADB4E0010E52CC"),
            Hash, ExpectedSu7Hash);
    }

    return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
