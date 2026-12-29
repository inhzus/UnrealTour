#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourAero.h"
#include "TourBrakeController.h"
#include "TourBrakeHardware.h"
#include "TourContact.h"
#include "TourPhysicsCore.h"
#include "TourSteering.h"
#include "TourSuspensionGeometry.h"
#include "TourTire.h"
#include "TourTireMF62.h"
#include "TourVehicle.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../Track/TourTrackRegistry.h"
#include "../../TourSettings.h"

#if WITH_DEV_AUTOMATION_TESTS

// Bot Item 478 — Physics 1.4 Step 0: Pre-Upgrade Baseline Regression & Driveline /
// 3D-Kinematics / Chassis-Torsion / Aero-Yaw-Cooling Guardrail Suite
// (RFC Item 472 Section 4 Step 0, zero production code edits).
//
// Locks all pre-upgrade non-regression invariants across all 5 FIA GT3 cars
// (Huracan GT3 EVO2, Porsche 992 GT3 R, Mercedes-AMG GT3 Evo, BMW M4 GT3,
// McLaren 720S GT3) + Xiaomi SU7 Ultra EV bit-exact hash lock (0xABADB4E0010E52CC),
// while logging exact pre-upgrade telemetry baselines so Pillars 1 & 2 (Elastic
// Driveline & Gear-Reflected Inertia, Per-Car Yaw Aero / Atmospheric Wind /
// Wake Brake Cooling / Opt-In Endurance Fuel Stint, Full-Travel 3D Suspension
// Kinematics LUT + Pitch-Coupled Mechanical Trail + Chassis Torsional Stiffness)
// pass 100% unchanged without modifying this test:
//   1. P14-G1 Baseline: Gear-reflected inertia audit, live 960 Hz gear-dependent
//      heavy-brake rear-wheel deceleration & clutch-open blip probe, 3rd-gear WOT
//      tip-in step overshoot guardrail, and closed-loop 60->180 km/h pull baseline.
//   2. P14-G2 Baseline: Full-travel (0 / +30 / +50 / -20 mm) 3D kinematics vs
//      static FSuspensionLut audit, plus closed-loop 140 km/h steady vs trail-brake
//      pitch & restoring FFB probe.
//   3. P14-G3 Baseline: Analytic AntiRollSpec pure roll vs diagonal warp & single-
//      wheel 40 mm kerb compliance audit (exact left/right zero-sum conservation),
//      plus closed-loop 960 Hz single-wheel diagonal 40 mm kerb impact at 130 km/h.
//   4. P14-G4 Baseline: 20-combo (5 GT3s x 4 circuit trims) aero yaw (0 / 10 / 15 deg)
//      CoP >= +20 mm guardrail, atmospheric air-density baseline, and Monza dirty-air
//      wake (Draft = 0.0 vs 0.80) cooling drag & 3-stop live brake thermal audit.
//   5. P14-G5 Baseline: Dry BoP mass / CG reference, analytic +60 kg fuel CG shift
//      baseline, and default opt-in fuel 0-ULP mass/CG invariance over 10 s WOT pull.
//   6. P14-G6 Baseline: 5-GT3 playable-feel 180 km/h step-steer guardrails, Rain
//      Wave 1B compatibility, FForceLedger 60/60 closure, SU7 Ultra EV isolation
//      locks, bit-exact hash 0xABADB4E0010E52CC, and strict magic-float audit log.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics14BaselineGuardrailsTest,
    "UnrealTour.Physics.Physics14BaselineGuardrails",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics14BaselineGuardrailsTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;
    using namespace TourUltra;

    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS14_BASE %s"), *Line);
    };

    const ETourVehicleId AllGt3Cars[5] = {
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R,
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3,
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

    auto InitRunningGear = [](FVehicleState& VS, const FVehicleProfile& Prof, double SpeedMps)
    {
        const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
        const double WheelRadS = SpeedMps / RearR;
        int32 BestGear = 3;
        double BestScore = 1.e9;
        const double TargetRpm = Prof.RedlineRpm * 0.72;
        for (int32 G = 1; G <= 6; ++G)
        {
            const double Rpm = WheelRadS * Prof.GearRatios[G - 1] * Prof.FinalDrive * (60.0 / (2.0 * UE_DOUBLE_PI));
            if (Rpm >= Prof.IdleRpm + 500.0 && Rpm <= Prof.RedlineRpm - 300.0)
            {
                const double Score = FMath::Abs(Rpm - TargetRpm);
                if (Score < BestScore)
                {
                    BestScore = Score;
                    BestGear = G;
                }
            }
        }
        VS.Gear = BestGear;
        VS.PendingGear = BestGear;
        VS.ClutchEngagement = 1.0;
        const double GearRpm = WheelRadS * Prof.GearRatios[BestGear - 1] * Prof.FinalDrive * (60.0 / (2.0 * UE_DOUBLE_PI));
        VS.EngineRpm = FMath::Clamp(GearRpm, Prof.IdleRpm, Prof.RedlineRpm - 100.0);
    };

    constexpr double Dt60 = 1.0 / 60.0;
    constexpr double Dt960 = 1.0 / 960.0;
    constexpr int32 Sub960From60 = 16;

    // =========================================================================
    // SECTION 1 (P14-G1 Baseline): Driveline Rigidity, Gear-Reflected Inertia,
    // 3rd-Gear Tip-In Overshoot Guardrail, & 60->180 km/h Pull Baseline
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);

            // --- 1A: Theoretical Single-Wheel Reflected Crank Inertia Table ---
            const double Ng1 = Prof.GearRatios[0] * Prof.FinalDrive;
            const double Ng2 = Prof.GearRatios[1] * Prof.FinalDrive;
            const double Ng3 = Prof.GearRatios[2] * Prof.FinalDrive;
            const double Ng6 = Prof.GearRatios[5] * Prof.FinalDrive;
            const double Refl1 = 0.5 * Prof.DrivetrainEfficiency * Prof.EngineInertiaKgM2 * Ng1 * Ng1;
            const double Refl2 = 0.5 * Prof.DrivetrainEfficiency * Prof.EngineInertiaKgM2 * Ng2 * Ng2;
            const double Refl3 = 0.5 * Prof.DrivetrainEfficiency * Prof.EngineInertiaKgM2 * Ng3 * Ng3;
            const double Refl6 = 0.5 * Prof.DrivetrainEfficiency * Prof.EngineInertiaKgM2 * Ng6 * Ng6;

            Print(FString::Printf(
                TEXT("p14_driveline_ref car=%s baseIw=%.2f Ie=%.3f eta=%.2f ng1=%.3f ng2=%.3f ng6=%.3f refl1=%.2f refl2=%.2f refl3=%.2f refl6=%.2f"),
                Entry.Id, FSpec::WheelInertiaKgM2, Prof.EngineInertiaKgM2, Prof.DrivetrainEfficiency,
                Ng1, Ng2, Ng6, Refl1, Refl2, Refl3, Refl6));

            TestTrue(FString::Printf(
                    TEXT("P14-G1 %s reflected inertia ordering: G1=%.2f > G2=%.2f > G3=%.2f > G6=%.2f kg*m^2"),
                    Entry.Id, Refl1, Refl2, Refl3, Refl6),
                FSpec::WheelInertiaKgM2 == 1.2 &&
                Refl1 >= 10.0 && Refl1 <= 17.5 &&
                Refl2 >= 4.5 && Refl2 <= 8.5 &&
                Refl1 > Refl2 && Refl2 > Refl3 && Refl3 > Refl6 && Refl6 >= 0.8);

            // --- 1B: Live 960 Hz Heavy-Brake Rear-Wheel Deceleration (G2 vs G6 vs Clutch-Open Blip) ---
            auto ProbeRearBrakeDecel = [&](int32 Gear, bool bClutchOpenBlip,
                double& OutDeltaOmega, double& OutEndOmega, double& OutImpliedIw)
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
                const double SyncRpm = InitOmega * Prof.GearRatios[Gear - 1] * Prof.FinalDrive * (60.0 / (2.0 * UE_DOUBLE_PI));
                VS.EngineRpm = FMath::Clamp(SyncRpm, Prof.IdleRpm + 200.0, Prof.RedlineRpm - 200.0);
                for (int32 W = 0; W < 4; ++W)
                {
                    const double Rw = FMath::Max(0.1, Prof.WheelRadiusForCorner(W));
                    VS.WheelOmega[W] = SpeedMps / Rw;
                    VS.WheelDynInitialized[W] = true;
                }

                FContact C[4];
                for (int32 W = 0; W < 4; ++W)
                {
                    // Light rear load ensures excess brake torque drives the wheel ODE directly
                    // without linearized elastic-adhesion KSlip clamping.
                    C[W].LoadN = (W < 2) ? 4500.0 : 1400.0;
                    C[W].SpeedMps = SpeedMps;
                    C[W].Asphalt = true;
                    C[W].GripScale = 1.0;
                    C[W].SurfaceKind = 0;
                }
                FBattery Pack;

                // Prime hydraulic brake pressure to full steady state while holding wheel
                // speed synchronous so every measurement substep has bExcessBrake == true
                // (KSlip == 0), isolating pure I_eff * dOmega/dt = NetTorque cleanly.
                constexpr int32 PrimeSteps = 80; // 83.3 ms at 960 Hz
                for (int32 K = 0; K < PrimeSteps; ++K)
                {
                    if (bClutchOpenBlip)
                    {
                        VS.ShiftBlipTimer = 0.08;
                        VS.ClutchEngagement = 0.0;
                    }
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

                constexpr int32 PulseSteps = 16; // 16.67 ms at 960 Hz
                double NetTorqueImpulse = 0.0;
                for (int32 K = 0; K < PulseSteps; ++K)
                {
                    if (bClutchOpenBlip)
                    {
                        VS.ShiftBlipTimer = 0.08;
                        VS.ClutchEngagement = 0.0;
                    }
                    const FOutput Out = TourUltra::Step(C, SpeedMps, 0.0, 1.0, Pack, &VS, Dt960);
                    const FWheel& RW = Out.Wheel[2];
                    const double FxTread = RW.Fx + RW.PlowDragN + RW.WaterDragN;
                    const double NetTq = VS.WheelDriveTorqueRequestNm[2] - RW.BrakeTotalTorqueNm
                        - RW.RollingN * RearR - FxTread * RearR;
                    NetTorqueImpulse += FMath::Abs(NetTq) * Dt960;
                }
                OutEndOmega = VS.WheelOmega[2];
                OutDeltaOmega = InitOmega - OutEndOmega;
                OutImpliedIw = (OutDeltaOmega > 1.e-4) ? (NetTorqueImpulse / OutDeltaOmega) : 0.0;
            };

            double DwG2 = 0.0, EndG2 = 0.0, IwG2 = 0.0;
            double DwG6 = 0.0, EndG6 = 0.0, IwG6 = 0.0;
            double DwBlip = 0.0, EndBlip = 0.0, IwBlip = 0.0;
            ProbeRearBrakeDecel(2, false, DwG2, EndG2, IwG2);
            ProbeRearBrakeDecel(6, false, DwG6, EndG6, IwG6);
            ProbeRearBrakeDecel(2, true, DwBlip, EndBlip, IwBlip);

            const double RatioG6G2 = DwG6 / FMath::Max(1.e-6, DwG2);
            const double RatioBlipG2 = DwBlip / FMath::Max(1.e-6, DwG2);

            Print(FString::Printf(
                TEXT("p14_driveline_brake car=%s dwG2=%.3f dwG6=%.3f dwBlip=%.3f ratioG6G2=%.3fx ratioBlipG2=%.3fx impliedIwG2=%.3f impliedIwG6=%.3f impliedIwBlip=%.3f"),
                Entry.Id, DwG2, DwG6, DwBlip, RatioG6G2, RatioBlipG2, IwG2, IwG6, IwBlip));

            TestTrue(FString::Printf(
                    TEXT("P14-G1 %s brake wheel ODE finite & stable: dwG2=%.2f dwG6=%.2f dwBlip=%.2f iwG2=%.2f iwG6=%.2f iwBlip=%.2f"),
                    Entry.Id, DwG2, DwG6, DwBlip, IwG2, IwG6, IwBlip),
                FMath::IsFinite(DwG2) && FMath::IsFinite(DwG6) && FMath::IsFinite(DwBlip) &&
                DwG2 > 0.5 && DwG2 < 75.0 &&
                DwG6 > 0.5 && DwG6 < 75.0 &&
                DwBlip > 0.5 && DwBlip < 75.0 &&
                EndG2 >= 0.0 && EndG6 >= 0.0 && EndBlip >= 0.0 &&
                IwG2 >= 1.0 && IwG2 <= 25.0 &&
                IwG6 >= 1.0 && IwG6 <= 10.0 &&
                IwBlip >= 1.0 && IwBlip <= 5.0);

            // --- 1C: Live 960 Hz 3rd-Gear WOT Tip-In Step Response & Anti-Shunt Overshoot Guardrail ---
            {
                const double SpeedMps = 40.0; // 144 km/h in 3rd gear
                const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
                const double InitOmega = SpeedMps / RearR;

                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.bManualShiftMode = true;
                VS.AssistConfig.TcLevel = 0.0;
                VS.AssistConfig.EscLevel = 0.0;
                VS.Gear = 3;
                VS.PendingGear = 3;
                VS.ClutchEngagement = 1.0;
                VS.EngineThrottle = 0.0;
                VS.LastAxleTorqueNm = 0.0;
                const double SyncRpm = InitOmega * Prof.GearRatios[2] * Prof.FinalDrive * (60.0 / (2.0 * UE_DOUBLE_PI));
                VS.EngineRpm = FMath::Clamp(SyncRpm, Prof.IdleRpm + 200.0, Prof.RedlineRpm - 500.0);
                if (Prof.bTurbocharged)
                {
                    VS.TurboBoostNorm = 1.0;
                }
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

                constexpr int32 TipSteps = 384; // 0.40 s at 960 Hz
                double PeakAxleNm = 0.0;
                double SteadySumNm = 0.0;
                int32 SteadyCnt = 0;
                double AxleAt10ms = 0.0;
                double AxleAt25ms = 0.0;
                double AxleAt50ms = 0.0;
                double MaxStepDeltaNm = 0.0;
                double PrevAxleNm = 0.0;

                for (int32 K = 0; K < TipSteps; ++K)
                {
                    if (Prof.bTurbocharged)
                    {
                        VS.TurboBoostNorm = 1.0;
                    }
                    TourUltra::Step(C, SpeedMps, 1.0, 0.0, Pack, &VS, Dt960);
                    const double CurAxleNm = VS.LastAxleTorqueNm;
                    PeakAxleNm = FMath::Max(PeakAxleNm, CurAxleNm);
                    if (K > 0)
                    {
                        MaxStepDeltaNm = FMath::Max(MaxStepDeltaNm, FMath::Abs(CurAxleNm - PrevAxleNm));
                    }
                    PrevAxleNm = CurAxleNm;
                    if (K == 9)  AxleAt10ms = CurAxleNm;
                    if (K == 23) AxleAt25ms = CurAxleNm;
                    if (K == 47) AxleAt50ms = CurAxleNm;
                    if (K >= 288)
                    {
                        SteadySumNm += CurAxleNm;
                        ++SteadyCnt;
                    }
                }

                const double SteadyAxleNm = SteadySumNm / FMath::Max(1, SteadyCnt);
                const double OvershootPct = (SteadyAxleNm > 1.0)
                    ? FMath::Max(0.0, 100.0 * (PeakAxleNm / SteadyAxleNm - 1.0))
                    : 999.0;

                Print(FString::Printf(
                    TEXT("p14_driveline_tipin car=%s steadyNm=%.1f peakNm=%.1f overshootPct=%.3f%% frac10ms=%.3f frac25ms=%.3f frac50ms=%.3f maxStepDeltaNm=%.1f"),
                    Entry.Id, SteadyAxleNm, PeakAxleNm, OvershootPct,
                    AxleAt10ms / FMath::Max(1.0, SteadyAxleNm),
                    AxleAt25ms / FMath::Max(1.0, SteadyAxleNm),
                    AxleAt50ms / FMath::Max(1.0, SteadyAxleNm),
                    MaxStepDeltaNm));

                TestTrue(FString::Printf(
                        TEXT("P14-G1 %s 3rd-gear WOT tip-in anti-shunt guardrail: steady=%.1fNm, overshoot=%.3f%% <= 5.0%%"),
                        Entry.Id, SteadyAxleNm, OvershootPct),
                    FMath::IsFinite(SteadyAxleNm) && FMath::IsFinite(OvershootPct) &&
                    SteadyAxleNm > 1200.0 && SteadyAxleNm < 6000.0 &&
                    OvershootPct <= 5.0);
            }

            // --- 1D: Closed-Loop 960 Hz Rolling 60->180 km/h WOT Pull (No Double-Counting) ---
            {
                const double StartMps = 60.0 / 3.6;
                const double EndTargetMps = 180.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.Gear = 2;
                VS.PendingGear = 2;
                VS.ClutchEngagement = 1.0;
                const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
                VS.EngineRpm = FMath::Clamp(
                    (StartMps / RearR) * Prof.GearRatios[1] * Prof.FinalDrive * (60.0 / (2.0 * UE_DOUBLE_PI)),
                    Prof.IdleRpm + 200.0, Prof.RedlineRpm - 300.0);
                if (Prof.bTurbocharged)
                {
                    VS.TurboBoostNorm = 1.0;
                }
                TourContact::FBody B = MakeGt3Body(Entry, Prof, StartMps);
                FBattery Pack;

                double TimeTo180S = -1.0;
                double MaxAccelG = 0.0;
                bool bLedOk = true;
                for (int32 K = 0; K < 600; ++K) // up to 10.0 s
                {
                    const double PrevVx = B.V.X;
                    TourContact::FControls C;
                    C.Pedal = 1.0;
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    bLedOk = bLedOk && Res.Ledger.Validate();

                    MaxAccelG = FMath::Max(MaxAccelG, Res.Force.X / (Prof.MassKg * 9.81));
                    if (TimeTo180S < 0.0 && B.V.X >= EndTargetMps)
                    {
                        const double Frac = (B.V.X > PrevVx + 1.e-6)
                            ? FMath::Clamp((EndTargetMps - PrevVx) / (B.V.X - PrevVx), 0.0, 1.0)
                            : 1.0;
                        TimeTo180S = (K + Frac) * Dt60;
                        break;
                    }
                }

                Print(FString::Printf(
                    TEXT("p14_pull_60_180 car=%s t60to180=%.3fs shifts=%d endGear=%d maxAccelG=%.3f endKph=%.1f"),
                    Entry.Id, TimeTo180S, VS.ShiftEvents, VS.Gear, MaxAccelG, B.V.X * 3.6));

                TestTrue(FString::Printf(
                        TEXT("P14-G1 %s 60->180 km/h pull baseline: t=%.3fs in [4.0..9.5], shifts=%d >= 1, ledger=%d"),
                        Entry.Id, TimeTo180S, VS.ShiftEvents, bLedOk ? 1 : 0),
                    FMath::IsFinite(TimeTo180S) &&
                    TimeTo180S >= 4.0 && TimeTo180S <= 9.5 &&
                    VS.ShiftEvents >= 1 &&
                    bLedOk);
            }
        }
    }

    // =========================================================================
    // SECTION 2 (P14-G2 Baseline): Full-Travel 3D Suspension Kinematics LUT
    // Audit & Closed-Loop Pitch-Coupled Trail-Braking FFB Probe (All 5 GT3s)
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const TourSuspension::FVehicleGeometry Geom = TourSuspension::FVehicleGeometry::MakeForVehicle(Id);
            const TourContact::FSuspensionLut& Lut = TourContact::GetSuspensionLutForVehicle(Id);

            // --- 2A: Static vs Full-Travel (+30 mm / +50 mm / -20 mm) Kinematics Audit ---
            const TourSuspension::FKinematics F0   = Geom.Kinematics(0,  0.000);
            const TourSuspension::FKinematics F30  = Geom.Kinematics(0,  0.030);
            const TourSuspension::FKinematics F50  = Geom.Kinematics(0,  0.050);
            const TourSuspension::FKinematics Fm20 = Geom.Kinematics(0, -0.020);
            const TourSuspension::FKinematics R0   = Geom.Kinematics(2,  0.000);
            const TourSuspension::FKinematics R30  = Geom.Kinematics(2,  0.030);
            const TourSuspension::FKinematics R50  = Geom.Kinematics(2,  0.050);

            const double FrontTireR = Prof.WheelRadiusForCorner(0);
            const double TheoPitch15TrailM = F0.TrailM + FrontTireR * FMath::Sin(FMath::DegreesToRadians(-1.5));

            Print(FString::Printf(
                TEXT("p14_kinematics_base car=%s lutRcF=%.2fmm rcF0=%.2fmm rcF30=%.2fmm rcF50=%.2fmm lutRcR=%.2fmm rcR0=%.2fmm rcR30=%.2fmm rcR50=%.2fmm trail0=%.2fmm trail30=%.2fmm dTrail30=%.3fmm caster0=%.2fdeg caster30=%.2fdeg antiDive0=%.2f%% antiDive30=%.2f%% theoPitch15Trail=%.2fmm"),
                Entry.Id,
                Lut.RollCenterHeightM[0] * 1000.0,
                F0.RollCenterHeightM * 1000.0, F30.RollCenterHeightM * 1000.0, F50.RollCenterHeightM * 1000.0,
                Lut.RollCenterHeightM[2] * 1000.0,
                R0.RollCenterHeightM * 1000.0, R30.RollCenterHeightM * 1000.0, R50.RollCenterHeightM * 1000.0,
                F0.TrailM * 1000.0, F30.TrailM * 1000.0, (F30.TrailM - F0.TrailM) * 1000.0,
                FMath::RadiansToDegrees(F0.CasterRad), FMath::RadiansToDegrees(F30.CasterRad),
                F0.AntiDivePct, F30.AntiDivePct,
                TheoPitch15TrailM * 1000.0));

            TestTrue(FString::Printf(
                    TEXT("P14-G2 %s kinematics invariants: staticLutErr<0.5mm, rcF30(%.1f)<rcF0(%.1f), rcR30(%.1f)<rcR0(%.1f), trail30=%.1fmm in [8..45]"),
                    Entry.Id, F30.RollCenterHeightM * 1000.0, F0.RollCenterHeightM * 1000.0,
                    R30.RollCenterHeightM * 1000.0, R0.RollCenterHeightM * 1000.0, F30.TrailM * 1000.0),
                FMath::Abs(Lut.RollCenterHeightM[0] - F0.RollCenterHeightM) < 0.0005 &&
                FMath::Abs(Lut.RollCenterHeightM[2] - R0.RollCenterHeightM) < 0.0005 &&
                FMath::Abs(Lut.TrailM[0] - F0.TrailM) < 0.0005 &&
                F30.RollCenterHeightM < F0.RollCenterHeightM - 0.005 &&
                R30.RollCenterHeightM < R0.RollCenterHeightM - 0.015 &&
                F0.TrailM >= 0.015 && F0.TrailM <= 0.040 &&
                F30.TrailM >= 0.008 && F30.TrailM <= 0.045 &&
                Fm20.TrailM >= 0.008 && Fm20.TrailM <= 0.045 &&
                TheoPitch15TrailM >= 0.008);

            // --- 2B: Closed-Loop 960 Hz Steady Cornering vs Heavy Trail-Braking Pitch & FFB ---
            auto RunFfbPitchProbe = [&](bool bHeavyTrailBrake,
                double& OutPitchDeg, double& OutFfbNm, double& OutFrontLoadN,
                double& OutLatG, double& OutMaxSlipDeg, bool& bOutLedgerOk)
            {
                const double InitKph = bHeavyTrailBrake ? 175.0 : 140.0;
                const double InitMps = InitKph / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                InitRunningGear(VS, Prof, InitMps);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, InitMps);
                FBattery Pack;

                double PitchSum = 0.0, FfbSum = 0.0, FrontLoadSum = 0.0, LatGSum = 0.0;
                int32 SampleCnt = 0;
                OutMaxSlipDeg = 0.0;
                bOutLedgerOk = true;

                for (int32 K = 0; K < 90; ++K) // 1.50 s
                {
                    const double T = K * Dt60;
                    TourContact::FControls C;
                    if (T < 0.25)
                    {
                        C.Pedal = FMath::Clamp(0.50 + (InitMps - B.V.Size2D()) * 0.50, 0.0, 1.0);
                    }
                    else
                    {
                        const double Ramp = FMath::SmoothStep(0.0, 0.25, T - 0.25);
                        C.Steer = 2.0 * Ramp;
                        if (bHeavyTrailBrake)
                        {
                            C.Brake = 0.75 * FMath::Clamp((T - 0.25) / 0.08, 0.0, 1.0);
                        }
                        else
                        {
                            C.Pedal = FMath::Clamp(0.50 + (InitMps - B.V.Size2D()) * 0.50, 0.0, 1.0);
                        }
                    }

                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    bOutLedgerOk = bOutLedgerOk && Res.Ledger.Validate();

                    if (B.V.Size2D() > 5.0)
                    {
                        const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                            FMath::Atan2(B.V | B.R.GetRightVector(), FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                        OutMaxSlipDeg = FMath::Max(OutMaxSlipDeg, SlipDeg);
                    }

                    // Sample steady window: for trail-braking, [0.55..0.90] s (~140 km/h under heavy dive);
                    // for steady cornering, [1.05..1.45] s.
                    const bool bInSampleWindow = bHeavyTrailBrake ? (T >= 0.55 && T <= 0.90) : (T >= 1.05 && T <= 1.45);
                    if (bInSampleWindow)
                    {
                        // Physical nose-up pitch angle: asin(ForwardVector.Z) (> 0 nose up, < 0 nose dive).
                        const double NosePitchDeg = FMath::RadiansToDegrees(FMath::Asin(
                            FMath::Clamp(B.R.GetForwardVector().Z, -1.0, 1.0)));
                        PitchSum += NosePitchDeg;
                        FfbSum += Res.Power.SteeringWheelTorqueNm;
                        FrontLoadSum += (Res.Tires[0].LoadN + Res.Tires[1].LoadN);
                        LatGSum += FMath::Abs((B.W ^ B.V) | B.R.GetRightVector()) / 9.81;
                        ++SampleCnt;
                    }
                }

                OutPitchDeg = PitchSum / FMath::Max(1, SampleCnt);
                OutFfbNm = FfbSum / FMath::Max(1, SampleCnt);
                OutFrontLoadN = FrontLoadSum / FMath::Max(1, SampleCnt);
                OutLatG = LatGSum / FMath::Max(1, SampleCnt);
            };

            double PitchCruise = 0.0, FfbCruise = 0.0, LoadCruise = 0.0, LatGCruise = 0.0, SlipCruise = 0.0;
            bool bLedCruise = true;
            RunFfbPitchProbe(false, PitchCruise, FfbCruise, LoadCruise, LatGCruise, SlipCruise, bLedCruise);

            double PitchBrake = 0.0, FfbBrake = 0.0, LoadBrake = 0.0, LatGBrake = 0.0, SlipBrake = 0.0;
            bool bLedBrake = true;
            RunFfbPitchProbe(true, PitchBrake, FfbBrake, LoadBrake, LatGBrake, SlipBrake, bLedBrake);

            const double AbsFfbCruise = FMath::Abs(FfbCruise);
            const double AbsFfbBrake = FMath::Abs(FfbBrake);
            const double FfbPerKnCruise = AbsFfbCruise / FMath::Max(1.0, LoadCruise * 0.001);
            const double FfbPerKnBrake = AbsFfbBrake / FMath::Max(1.0, LoadBrake * 0.001);
            const bool bSameRestoringSign = (FfbCruise * FfbBrake) > 0.0;

            Print(FString::Printf(
                TEXT("p14_trail_pitch_ffb car=%s pitchCruise=%.3fdeg pitchBrake=%.3fdeg dPitch=%.3fdeg ffbCruise=%.2fNm ffbBrake=%.2fNm ffbPerKnCruise=%.3f ffbPerKnBrake=%.3f loadCruise=%.0fN loadBrake=%.0fN latGCruise=%.2f latGBrake=%.2f slipBrake=%.2fdeg"),
                Entry.Id, PitchCruise, PitchBrake, PitchBrake - PitchCruise,
                FfbCruise, FfbBrake, FfbPerKnCruise, FfbPerKnBrake,
                LoadCruise, LoadBrake, LatGCruise, LatGBrake, SlipBrake));

            TestTrue(FString::Printf(
                    TEXT("P14-G2 %s trail-brake pitch & restoring FFB: dPitch=%.3fdeg <= -0.35, sameSign=%d, |ffbBrake|=%.2fNm > 1.5, slip=%.2f<12, led=%d"),
                    Entry.Id, PitchBrake - PitchCruise, bSameRestoringSign ? 1 : 0, AbsFfbBrake, SlipBrake, (bLedCruise && bLedBrake) ? 1 : 0),
                FMath::IsFinite(PitchBrake) && FMath::IsFinite(FfbBrake) &&
                (PitchBrake - PitchCruise) <= -0.35 &&
                (PitchBrake - PitchCruise) >= -4.50 &&
                bSameRestoringSign &&
                AbsFfbCruise >= 1.5 && AbsFfbCruise <= 35.0 &&
                AbsFfbBrake >= 1.5 && AbsFfbBrake <= 35.0 &&
                SlipCruise < 12.0 && SlipBrake < 12.0 &&
                bLedCruise && bLedBrake);
        }
    }

    // =========================================================================
    // SECTION 3 (P14-G3 Baseline): Chassis Torsional Rigidity vs Diagonal Warp
    // Audit (Exact Zero-Sum Conservation) & Closed-Loop 40 mm Single-Wheel Kerb
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const TourVehicle::FSuspensionSpec Spec = TourVehicle::FSuspensionSpec::ForVehicle(Id);
            const TourSuspension::FVehicleGeometry Geom = TourSuspension::FVehicleGeometry::MakeForVehicle(Id);

            // --- 3A: Analytic Pure Roll vs Pure Diagonal Warp vs Single-Wheel 40 mm Kerb ---
            const double DzF = 0.020;
            const double DzR = DzF * (Geom.TrackRearM / FMath::Max(0.5, Geom.TrackFrontM));
            const double RigidRollFrontN = Spec.AntiRollFrontNPerM * (2.0 * DzF);

            double RollTravel[4] = { DzF, -DzF, DzR, -DzR };
            double RollLoad[4]   = { 5000.0, 5000.0, 5000.0, 5000.0 };
            double RollArb[4]    = { 0.0, 0.0, 0.0, 0.0 };
            TourVehicle::AntiRollSpec(Spec, RollTravel, RollLoad, RollArb);
            const double PureRollRatio = RollArb[0] / FMath::Max(1.0, RigidRollFrontN);

            double WarpTravel[4] = { DzF, -DzF, -DzR, DzR };
            double WarpLoad[4]   = { 5000.0, 5000.0, 5000.0, 5000.0 };
            double WarpArb[4]    = { 0.0, 0.0, 0.0, 0.0 };
            TourVehicle::AntiRollSpec(Spec, WarpTravel, WarpLoad, WarpArb);
            const double WarpRatio = WarpArb[0] / FMath::Max(1.0, RigidRollFrontN);
            const double WarpReliefPct = (1.0 - WarpRatio) * 100.0;

            const double RigidKerbFrontN = Spec.AntiRollFrontNPerM * 0.040;
            double KerbTravel[4] = { 0.0, 0.040, 0.0, 0.0 };
            double KerbLoad[4]   = { 5000.0, 5000.0, 5000.0, 5000.0 };
            double KerbArb[4]    = { 0.0, 0.0, 0.0, 0.0 };
            TourVehicle::AntiRollSpec(Spec, KerbTravel, KerbLoad, KerbArb);
            const double KerbWarpRatio = KerbArb[1] / FMath::Max(1.0, RigidKerbFrontN);
            const double KerbReliefPct = (1.0 - KerbWarpRatio) * 100.0;

            const double MaxZeroSumErrN = FMath::Max3(
                FMath::Max(FMath::Abs(RollArb[0] + RollArb[1]), FMath::Abs(RollArb[2] + RollArb[3])),
                FMath::Max(FMath::Abs(WarpArb[0] + WarpArb[1]), FMath::Abs(WarpArb[2] + WarpArb[3])),
                FMath::Max(FMath::Abs(KerbArb[0] + KerbArb[1]), FMath::Abs(KerbArb[2] + KerbArb[3])));

            Print(FString::Printf(
                TEXT("p14_chassis_warp car=%s arbF=%.0f arbR=%.0f pureRollRatio=%.4f warpRatio=%.4f warpRelief=%.2f%% kerbRatio=%.4f kerbRelief=%.2f%% zeroSumErr=%.2eN"),
                Entry.Id, Spec.AntiRollFrontNPerM, Spec.AntiRollRearNPerM,
                PureRollRatio, WarpRatio, WarpReliefPct, KerbWarpRatio, KerbReliefPct, MaxZeroSumErrN));

            TestTrue(FString::Printf(
                    TEXT("P14-G3 %s AntiRollSpec zero-sum & warp invariants: zeroSum=%.2e, pureRoll=%.4f, warp=%.4f, kerb=%.4f"),
                    Entry.Id, MaxZeroSumErrN, PureRollRatio, WarpRatio, KerbWarpRatio),
                MaxZeroSumErrN < 1.e-6 &&
                PureRollRatio >= 0.98 && PureRollRatio <= 1.02 &&
                WarpRatio >= 0.75 && WarpRatio <= 1.001 &&
                KerbWarpRatio >= 0.80 && KerbWarpRatio <= 1.001);

            // --- 3B: Closed-Loop 960 Hz Single-Wheel Diagonal 40 mm Kerb Strike @ 130 km/h ---
            {
                const double Speed130 = 130.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                InitRunningGear(VS, Prof, Speed130);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, Speed130);
                FBattery Pack;

                auto DiagKerbRoad = [](FVector Pos, double& Beyond) -> double
                {
                    Beyond = -1.0;
                    if (Pos.Y <= 0.20) return 0.0;
                    constexpr double StartX = 24.0;
                    constexpr double EndX = 29.5;
                    constexpr double RampM = 0.25;
                    if (Pos.X < StartX || Pos.X > EndX) return 0.0;
                    double Env = 1.0;
                    if (Pos.X < StartX + RampM)
                    {
                        const double U = (Pos.X - StartX) / RampM;
                        Env = U * U * (3.0 - 2.0 * U);
                    }
                    else if (Pos.X > EndX - RampM)
                    {
                        const double U = (EndX - Pos.X) / RampM;
                        Env = U * U * (3.0 - 2.0 * U);
                    }
                    return Env * 0.040;
                };

                double PeakRfLoadN = 0.0;
                double MinLfLoadN = 1.e9;
                double MaxYawDps = 0.0;
                double MaxRollDeg = 0.0;
                int32 RfAirFrames = 0;
                bool bLedOk = true;

                for (int32 K = 0; K < 108; ++K) // 1.80 s
                {
                    TourContact::FControls C;
                    C.Pedal = FMath::Clamp(0.45 + (Speed130 - B.V.X) * 0.40, 0.0, 1.0);
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, DiagKerbRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    bLedOk = bLedOk && Res.Ledger.Validate();

                    if (B.X.X >= 23.0)
                    {
                        PeakRfLoadN = FMath::Max(PeakRfLoadN, Res.Tires[1].LoadN);
                        if (B.X.X <= 29.0)
                        {
                            MinLfLoadN = FMath::Min(MinLfLoadN, Res.Tires[0].LoadN);
                        }
                        MaxYawDps = FMath::Max(MaxYawDps, FMath::Abs(FMath::RadiansToDegrees(B.W.Z)));
                        MaxRollDeg = FMath::Max(MaxRollDeg, FMath::Abs(static_cast<double>(B.R.Rotator().Roll)));
                        if (B.X.X >= 29.0 && Res.Tires[1].LoadN < 50.0)
                        {
                            ++RfAirFrames;
                        }
                    }
                }

                Print(FString::Printf(
                    TEXT("p14_diag_kerb car=%s peakRfN=%.0f minLfN=%.0f maxYaw=%.2fdps maxRoll=%.2fdeg rfAirFrames=%d"),
                    Entry.Id, PeakRfLoadN, MinLfLoadN, MaxYawDps, MaxRollDeg, RfAirFrames));

                TestTrue(FString::Printf(
                        TEXT("P14-G3 %s diagonal 40 mm kerb stability: peakRf=%.0fN, yaw=%.2fdps<20, roll=%.2fdeg<12, ledger=%d"),
                        Entry.Id, PeakRfLoadN, MaxYawDps, MaxRollDeg, bLedOk ? 1 : 0),
                    FMath::IsFinite(PeakRfLoadN) &&
                    PeakRfLoadN > 4500.0 && PeakRfLoadN < 22000.0 &&
                    MaxYawDps < 20.0 &&
                    MaxRollDeg < 12.0 &&
                    B.V.X > 25.0 &&
                    bLedOk);
            }
        }
    }

    // =========================================================================
    // SECTION 4 (P14-G4 Baseline): 20-Combo Aero Yaw CoP Safety, Atmospheric
    // Density Baseline, & Monza Dirty-Air Wake Brake Cooling Closure Audit
    // =========================================================================
    {
        const ETourAeroTrimPackage AllTrims[4] = {
            ETourAeroTrimPackage::SilverstoneBaseline,
            ETourAeroTrimPackage::SpaMediumLow,
            ETourAeroTrimPackage::SuzukaHighDownforce,
            ETourAeroTrimPackage::MonzaLowDrag,
        };

        // --- 4A: 20-Combo (5 GT3s x 4 Trims) Aero Yaw CoP Safety (0 / 10 / 15 deg) ---
        double GlobalMinCp15Mm = 1.e9;
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);

            for (const ETourAeroTrimPackage Trim : AllTrims)
            {
                const TourAero::FGt3AeroTrimRow& TrimRow = TourAero::GetGt3AeroTrim(Trim);
                const TourAero::FAeroMap Map = TourAero::FAeroMap::ForVehicle(Prof, Trim, TrimRow.DefaultBrakeDuctOpening);

                TourAero::FAeroState S0;
                S0.SpeedMps = 250.0 / 3.6;
                S0.RideHeightFrontM = Map.RideHeightRefFrontM;
                S0.RideHeightRearM = Map.RideHeightRefRearM;
                S0.YawRad = 0.0;
                const TourAero::FAeroOutput O0 = TourAero::Evaluate(S0, Map);

                TourAero::FAeroState S10 = S0;
                S10.YawRad = FMath::DegreesToRadians(10.0);
                const TourAero::FAeroOutput O10 = TourAero::Evaluate(S10, Map);

                TourAero::FAeroState S15 = S0;
                S15.YawRad = FMath::DegreesToRadians(15.0);
                const TourAero::FAeroOutput O15 = TourAero::Evaluate(S15, Map);

                const double Cp0Mm = O0.CpBehindCgM * 1000.0;
                const double Cp10Mm = O10.CpBehindCgM * 1000.0;
                const double Cp15Mm = O15.CpBehindCgM * 1000.0;
                const double DeltaBal10Pct = (O10.FrontBalanceEff - O0.FrontBalanceEff) * 100.0;
                GlobalMinCp15Mm = FMath::Min(GlobalMinCp15Mm, Cp15Mm);

                Print(FString::Printf(
                    TEXT("p14_aero_yaw car=%s trim=%s rho=%.4f yawDragC=%.3f yawDfLossC=%.3f sideC=%.3f bal0=%.4f bal10=%.4f dBal10=%+.3f%% cp0Mm=%.2f cp15Mm=%.2f yawDrag10N=%.1f side10N=%.1f"),
                    Entry.Id, TrimRow.Name, Map.AirDensity, Map.YawDrag, Map.YawDownforceLoss, Map.SideForceCoeff,
                    O0.FrontBalanceEff, O10.FrontBalanceEff, DeltaBal10Pct,
                    Cp0Mm, Cp15Mm, O10.YawDragN, FMath::Abs(O10.SideForceN)));

                TestTrue(FString::Printf(
                        TEXT("P14-G4 %s/%s yaw CoP safety: cp0=%.1fmm cp10=%.1fmm cp15=%.1fmm >= 20mm, dBal15<=0"),
                        Entry.Id, TrimRow.Name, Cp0Mm, Cp10Mm, Cp15Mm),
                    FMath::IsFinite(Cp0Mm) && FMath::IsFinite(Cp15Mm) &&
                    Cp0Mm >= 20.0 && Cp10Mm >= 20.0 && Cp15Mm >= 20.0 &&
                    O15.FrontBalanceEff <= O0.FrontBalanceEff + 0.001 &&
                    O10.YawDragN > 0.0 &&
                    O15.DownforceN <= O0.DownforceN + 1.e-6 &&
                    O15.DownforceN > O0.DownforceN * 0.80);
            }
        }
        Print(FString::Printf(TEXT("p14_aero_yaw_summary combos=20 globalMinCp15Mm=%.2f"), GlobalMinCp15Mm));

        // --- 4B: Monza Dirty-Air Wake (Draft = 0.0 vs 0.80) Cooling Drag & Live 3-Stop Brake Thermal ---
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);

            const TourAero::FAeroMap MonzaMap = TourAero::FAeroMap::ForVehicle(
                Prof, ETourAeroTrimPackage::MonzaLowDrag, 1.0);
            TourAero::FAeroState SClean;
            SClean.SpeedMps = 250.0 / 3.6;
            SClean.RideHeightFrontM = MonzaMap.RideHeightRefFrontM;
            SClean.RideHeightRearM = MonzaMap.RideHeightRefRearM;
            SClean.DraftFactor = 0.0;
            const TourAero::FAeroOutput OClean = TourAero::Evaluate(SClean, MonzaMap);

            TourAero::FAeroState SDraft = SClean;
            SDraft.DraftFactor = 0.80;
            const TourAero::FAeroOutput ODraft = TourAero::Evaluate(SDraft, MonzaMap);
            const double CoolDragRatio = ODraft.CoolingDragN / FMath::Max(1.e-6, OClean.CoolingDragN);

            // Live 3-stop Monza braking thermal probe through TourUltra::Step so
            // UltraDrive's CB.CoolingScale[I] wake-cooling path is directly audited.
            auto RunLiveMonza3Stop = [&](double DraftFactor,
                double& OutPeakDiscC, double& OutPeakFluidC, double& OutMinFluidFade)
            {
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.ApplyCircuitAeroAndBrakeDuct(ETourAeroTrimPackage::MonzaLowDrag, 1.0);
                VS.AeroDraft = DraftFactor;
                VS.bManualShiftMode = true;
                VS.Gear = 4;
                VS.PendingGear = 4;
                VS.ClutchEngagement = 1.0;

                FBattery Pack;
                constexpr double SimDt = 1.0 / 30.0;
                constexpr int32 BrakeSteps = 90;  // 3.0 s heavy stop
                constexpr int32 CoolSteps = 300;  // 10.0 s straight cooldown
                const double V0 = 265.0 / 3.6;
                const double V1 = 80.0 / 3.6;
                const double VCool = 240.0 / 3.6;

                OutPeakDiscC = 0.0;
                OutPeakFluidC = 0.0;
                OutMinFluidFade = 1.0;

                for (int32 Stop = 0; Stop < 3; ++Stop)
                {
                    for (int32 K = 0; K < BrakeSteps; ++K)
                    {
                        const double Frac = (K + 0.5) / double(BrakeSteps);
                        const double VCur = FMath::Lerp(V0, V1, Frac);
                        VS.AeroDraft = DraftFactor;
                        FContact C[4];
                        for (int32 W = 0; W < 4; ++W)
                        {
                            C[W].LoadN = (W < 2) ? 5800.0 : 2600.0;
                            C[W].SpeedMps = VCur;
                            C[W].Asphalt = true;
                            C[W].GripScale = 1.0;
                            C[W].SurfaceKind = 0;
                            VS.WheelOmega[W] = VCur / FMath::Max(0.1, Prof.WheelRadiusForCorner(W));
                            VS.WheelDynInitialized[W] = true;
                        }
                        const FOutput Out = TourUltra::Step(C, VCur, 0.0, 0.92, Pack, &VS, SimDt);
                        OutPeakDiscC = FMath::Max(OutPeakDiscC, Out.Wheel[0].BrakeDiscSurfaceC);
                        OutPeakFluidC = FMath::Max(OutPeakFluidC, Out.BrakeFluidMaxC);
                        OutMinFluidFade = FMath::Min(OutMinFluidFade, Out.BrakeFluidFadeMin);
                    }
                    for (int32 K = 0; K < CoolSteps; ++K)
                    {
                        VS.AeroDraft = DraftFactor;
                        FContact C[4];
                        for (int32 W = 0; W < 4; ++W)
                        {
                            C[W].LoadN = (W < 2) ? 3800.0 : 4800.0;
                            C[W].SpeedMps = VCool;
                            C[W].Asphalt = true;
                            C[W].GripScale = 1.0;
                            C[W].SurfaceKind = 0;
                            VS.WheelOmega[W] = VCool / FMath::Max(0.1, Prof.WheelRadiusForCorner(W));
                            VS.WheelDynInitialized[W] = true;
                        }
                        const FOutput Out = TourUltra::Step(C, VCool, 0.55, 0.0, Pack, &VS, SimDt);
                        OutPeakDiscC = FMath::Max(OutPeakDiscC, Out.Wheel[0].BrakeDiscSurfaceC);
                        OutPeakFluidC = FMath::Max(OutPeakFluidC, Out.BrakeFluidMaxC);
                        OutMinFluidFade = FMath::Min(OutMinFluidFade, Out.BrakeFluidFadeMin);
                    }
                }
            };

            double PeakDiscClean = 0.0, PeakFluidClean = 0.0, MinFadeClean = 1.0;
            double PeakDiscDraft = 0.0, PeakFluidDraft = 0.0, MinFadeDraft = 1.0;
            RunLiveMonza3Stop(0.0,  PeakDiscClean, PeakFluidClean, MinFadeClean);
            RunLiveMonza3Stop(0.80, PeakDiscDraft, PeakFluidDraft, MinFadeDraft);

            Print(FString::Printf(
                TEXT("p14_wake_cooling car=%s coolDragCleanN=%.2f coolDragDraftN=%.2f coolDragRatio=%.3f draftFactor=%.3f peakDiscClean=%.1fC peakDiscDraft=%.1fC deltaDiscWake=%+.1fC peakFluidClean=%.1fC peakFluidDraft=%.1fC minFluidFade=%.3f"),
                Entry.Id, OClean.CoolingDragN, ODraft.CoolingDragN, CoolDragRatio, ODraft.DraftDragFactor,
                PeakDiscClean, PeakDiscDraft, PeakDiscDraft - PeakDiscClean,
                PeakFluidClean, PeakFluidDraft, FMath::Min(MinFadeClean, MinFadeDraft)));

            TestTrue(FString::Printf(
                    TEXT("P14-G4 %s Monza wake cooling & drag: coolClean=%.2fN coolDraft=%.2fN discClean=%.1fC discDraft=%.1fC fade=%.3f"),
                    Entry.Id, OClean.CoolingDragN, ODraft.CoolingDragN, PeakDiscClean, PeakDiscDraft, FMath::Min(MinFadeClean, MinFadeDraft)),
                FMath::IsFinite(OClean.CoolingDragN) && FMath::IsFinite(PeakDiscDraft) &&
                OClean.CoolingDragN > 10.0 &&
                ODraft.CoolingDragN > 5.0 &&
                ODraft.CoolingDragN <= OClean.CoolingDragN + 1.e-6 &&
                ODraft.DragN < OClean.DragN * 0.80 &&
                PeakDiscClean >= 200.0 && PeakDiscClean <= 1100.0 &&
                PeakDiscDraft >= 200.0 && PeakDiscDraft <= 1150.0 &&
                PeakDiscDraft >= PeakDiscClean - 0.5 &&
                MinFadeClean > 0.70 && MinFadeDraft > 0.70);
        }
    }

    // =========================================================================
    // SECTION 5 (P14-G5 Baseline): Dry BoP Mass / CG Reference & Opt-In Fuel
    // Default 0-ULP Invariance Over 10-Second WOT Pull
    // =========================================================================
    {
        struct FRfcFuelTankRef
        {
            ETourVehicleId Id;
            double TankXFromFrontM;
            double TankZM;
        };
        const FRfcFuelTankRef TankRefs[5] = {
            { ETourVehicleId::HuracanGt3,        1.42, 0.35 },
            { ETourVehicleId::Porsche992Gt3R,    0.58, 0.34 },
            { ETourVehicleId::MercedesAmgGt3Evo, 1.95, 0.37 },
            { ETourVehicleId::BmwM4Gt3,          2.12, 0.38 },
            { ETourVehicleId::McLaren720SGt3,    1.48, 0.33 },
        };

        for (int32 I = 0; I < 5; ++I)
        {
            const ETourVehicleId Id = AllGt3Cars[I];
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);

            constexpr double RefFuelKg = 60.0;
            const double WetMassKg = Prof.MassKg + RefFuelKg;
            const double WetCgFromFrontM = (Prof.MassKg * Prof.CgFromFrontAxleM + RefFuelKg * TankRefs[I].TankXFromFrontM) / WetMassKg;
            const double DryFrontPct = (1.0 - Prof.CgFromFrontAxleM / Prof.WheelbaseM) * 100.0;
            const double WetFrontPct = (1.0 - WetCgFromFrontM / Prof.WheelbaseM) * 100.0;
            const double DeltaCgXMm = (WetCgFromFrontM - Prof.CgFromFrontAxleM) * 1000.0;

            // Verify default opt-in fuel OFF keeps mass & CG strictly invariant across a 10 s pull.
            const double StartMps = 120.0 / 3.6;
            FVehicleState VS;
            VS.ApplyProfile(Prof);
            InitRunningGear(VS, Prof, StartMps);
            TourContact::FBody B = MakeGt3Body(Entry, Prof, StartMps);
            FBattery Pack;
            const double InitMassKg = B.MassKg;
            const double InitCgM = VS.Profile.CgFromFrontAxleM;
            bool bLedOk = true;

            for (int32 K = 0; K < 600; ++K) // 10.0 s
            {
                TourContact::FControls C;
                C.Pedal = 1.0;
                TourContact::FResult Res;
                TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                B.Advance(Res.Force, Res.Torque, Dt60);
                bLedOk = bLedOk && Res.Ledger.Validate();
            }

            Print(FString::Printf(
                TEXT("p14_fuel_base car=%s dryMassKg=%.1f wbM=%.3f dryCgFromFrontM=%.4f dryFrontPct=%.2f%% ref60MassKg=%.1f ref60FrontPct=%.2f%% ref60dCgXMm=%+.2f defaultMassDelta=%.6f"),
                Entry.Id, Prof.MassKg, Prof.WheelbaseM, Prof.CgFromFrontAxleM, DryFrontPct,
                WetMassKg, WetFrontPct, DeltaCgXMm, B.MassKg - InitMassKg));

            TestTrue(FString::Printf(
                    TEXT("P14-G5 %s dry BoP mass/CG & default opt-in fuel 0-ULP invariance: mass=%.1fkg, front=%.2f%%, led=%d"),
                    Entry.Id, Prof.MassKg, DryFrontPct, bLedOk ? 1 : 0),
                Prof.MassKg >= 1250.0 && Prof.MassKg <= 1380.0 &&
                DryFrontPct >= 37.0 && DryFrontPct <= 53.0 &&
                B.MassKg == InitMassKg &&
                VS.Profile.CgFromFrontAxleM == InitCgM &&
                bLedOk);
        }
    }

    // =========================================================================
    // SECTION 6 (P14-G6 Baseline): Playable-Feel Step-Steer, Rain Wave 1B
    // Compatibility, FForceLedger 60/60 Closure, SU7 Ultra EV Isolation Locks,
    // Bit-Exact Hash 0xABADB4E0010E52CC, & Strict Magic-Float Audit Log
    // =========================================================================
    {
        // --- 6A: 5-GT3 Playable-Feel 180 km/h ISO 7401 Step-Steer Guardrails ---
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const double Speed180 = 180.0 / 3.6;

            FVehicleState VS;
            VS.ApplyProfile(Prof);
            InitRunningGear(VS, Prof, Speed180);
            TourContact::FBody B = MakeGt3Body(Entry, Prof, Speed180);
            FBattery Pack;

            TArray<double> YawHist;
            YawHist.Reserve(150);
            double PeakYaw = 0.0;
            double SteadySum = 0.0;
            int32 SteadyCnt = 0;
            double StepMaxSlipDeg = 0.0;
            bool bLedOk = true;

            for (int32 K = 0; K < 150; ++K)
            {
                const double T = K * Dt60;
                const double Ramp = FMath::Clamp((T - 0.25) / 0.15, 0.0, 1.0);
                TourContact::FControls C;
                C.Pedal = FMath::Clamp(0.60 + (Speed180 - B.V.Size2D()) * 0.45, 0.0, 1.0);
                C.Steer = 1.1 * FMath::SmoothStep(0.0, 1.0, Ramp);
                TourContact::FResult Res;
                TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                B.Advance(Res.Force, Res.Torque, Dt60);
                bLedOk = bLedOk && Res.Ledger.Validate();

                YawHist.Add(B.W.Z);
                const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                    FMath::Atan2(B.V | B.R.GetRightVector(), FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                StepMaxSlipDeg = FMath::Max(StepMaxSlipDeg, SlipDeg);
                if (T >= 0.25) PeakYaw = FMath::Max(PeakYaw, B.W.Z);
                if (T >= 1.90) { SteadySum += B.W.Z; ++SteadyCnt; }
            }
            const double SteadyYaw = SteadySum / FMath::Max(1, SteadyCnt);
            const double StepOvPct = (SteadyYaw > 1.e-6) ? FMath::Max(0.0, 100.0 * (PeakYaw / SteadyYaw - 1.0)) : 999.0;
            const double Band = FMath::Max(0.05 * FMath::Abs(SteadyYaw), 0.015);
            const int32 StartK = FMath::RoundToInt32(0.25 / Dt60);
            int32 LastOut = StartK;
            for (int32 K = StartK; K < YawHist.Num(); ++K)
            {
                if (FMath::Abs(YawHist[K] - SteadyYaw) > Band) LastOut = K;
            }
            const double StepSettleS = FMath::Max(0.0, (LastOut + 1) * Dt60 - 0.25);

            Print(FString::Printf(
                TEXT("p14_handling car=%s stepOv=%.2f%% stepSet=%.3fs stepSlip=%.2fdeg"),
                Entry.Id, StepOvPct, StepSettleS, StepMaxSlipDeg));

            TestTrue(FString::Printf(
                    TEXT("P14-G6 %s playable-feel: stepOv=%.2f%%<=18, set=%.3fs<0.85, slip=%.2fdeg<12, led=%d"),
                    Entry.Id, StepOvPct, StepSettleS, StepMaxSlipDeg, bLedOk ? 1 : 0),
                StepOvPct <= 18.0 && StepSettleS < 0.85 && StepMaxSlipDeg < 12.0 && bLedOk);
        }

        // --- 6B: Rain Wave 1B Compatibility (Dry / Wet WHB 1.0 mm / Split-Mu & Wet 120 km/h Cornering) ---
        {
            auto RunRainStop160 = [&](const FVehicleEntry& Entry, const FVehicleProfile& Prof,
                bool bUseWhb, double LeftDepthMm, double RightDepthMm,
                double& OutDistM, double& OutMaxYawDps, double& OutMaxSlipDeg, bool& bOutLedgerOk)
            {
                const double SpeedMps = 160.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                if (bUseWhb)
                {
                    TourSettings::ApplyTireCompound(ETourTireCompound::Wet, VS, true);
                }
                InitRunningGear(VS, Prof, SpeedMps);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, SpeedMps);
                FBattery Pack;

                constexpr int32 SettleFrames = 18;
                double StartX = 0.0;
                bool bBraking = false;
                OutDistM = 0.0;
                OutMaxYawDps = 0.0;
                OutMaxSlipDeg = 0.0;
                bOutLedgerOk = true;

                for (int32 K = 0; K < 420; ++K)
                {
                    for (int32 W = 0; W < 4; ++W)
                    {
                        const bool bRight = (W % 2) == 1;
                        const double Depth = bRight ? RightDepthMm : LeftDepthMm;
                        VS.BrakeSurfaceState.LiveSubstepWet[W].bValid = (Depth > 0.0);
                        VS.BrakeSurfaceState.LiveSubstepWet[W].SurfaceWetness = (Depth > 0.0) ? 1.0 : 0.0;
                        VS.BrakeSurfaceState.LiveSubstepWet[W].WaterDepthMm = Depth;
                        VS.BrakeSurfaceState.LiveSubstepWet[W].RubberDensity = 0.0;
                        VS.BrakeSurfaceState.LiveSubstepWet[W].PaintFraction = 0.0;
                    }

                    TourContact::FControls C;
                    C.Wetness = (LeftDepthMm > 0.0 && RightDepthMm > 0.0) ? 1.0 : 0.0;
                    if (K < SettleFrames)
                    {
                        C.Pedal = FMath::Clamp(0.45 + (SpeedMps - B.V.X) * 0.55, 0.0, 1.0);
                    }
                    else
                    {
                        if (!bBraking)
                        {
                            bBraking = true;
                            StartX = B.X.X;
                        }
                        C.Brake = FMath::Clamp(((K - SettleFrames) * Dt60) / 0.05, 0.0, 1.0);
                    }

                    const double PrevX = B.X.X;
                    const double PrevVx = B.V.X;
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    bOutLedgerOk = bOutLedgerOk && Res.Ledger.Validate();

                    if (bBraking)
                    {
                        OutMaxYawDps = FMath::Max(OutMaxYawDps, FMath::Abs(FMath::RadiansToDegrees(B.W.Z)));
                        if (B.V.X > 3.0)
                        {
                            const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                                FMath::Atan2(B.V | B.R.GetRightVector(), FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                            OutMaxSlipDeg = FMath::Max(OutMaxSlipDeg, SlipDeg);
                        }
                        if (B.V.X <= 0.25)
                        {
                            const double Frac = (PrevVx > B.V.X + 1.e-6)
                                ? FMath::Clamp((PrevVx - 0.25) / (PrevVx - B.V.X), 0.0, 1.0)
                                : 1.0;
                            OutDistM = FMath::Lerp(PrevX, B.X.X, Frac) - StartX;
                            break;
                        }
                    }
                }
                if (OutDistM <= 0.0) OutDistM = B.X.X - StartX;
            };

            for (const ETourVehicleId Id : AllGt3Cars)
            {
                const FVehicleEntry& Entry = GetVehicleSpec(Id);
                const FVehicleProfile Prof = MakeProfile(Entry);

                double Dry160 = 0.0, DryYaw = 0.0, DrySlip = 0.0;
                bool bDryLed = true;
                RunRainStop160(Entry, Prof, false, 0.0, 0.0, Dry160, DryYaw, DrySlip, bDryLed);

                double Wet160 = 0.0, WetYaw = 0.0, WetSlip = 0.0;
                bool bWetLed = true;
                RunRainStop160(Entry, Prof, true, 1.0, 1.0, Wet160, WetYaw, WetSlip, bWetLed);

                double Split160 = 0.0, SplitYaw = 0.0, SplitSlip = 0.0;
                bool bSplitLed = true;
                RunRainStop160(Entry, Prof, true, 0.0, 1.0, Split160, SplitYaw, SplitSlip, bSplitLed);

                Print(FString::Printf(
                    TEXT("p14_rain_compat car=%s dry160=%.2fm wet160=%.2fm split160=%.2fm wetYaw=%.3fdps splitYaw=%.2fdps splitSlip=%.2fdeg"),
                    Entry.Id, Dry160, Wet160, Split160, WetYaw, SplitYaw, SplitSlip));

                TestTrue(FString::Printf(
                        TEXT("P14-G6 %s Rain Wave 1B compat: dry=%.2fm < wet=%.2fm, wetYaw=%.3f<2.5, splitYaw=%.2f<35, splitSlip=%.2f<12, led=%d"),
                        Entry.Id, Dry160, Wet160, WetYaw, SplitYaw, SplitSlip, (bDryLed && bWetLed && bSplitLed) ? 1 : 0),
                    Dry160 >= 50.0 && Dry160 <= 82.0 &&
                    Wet160 > Dry160 + 5.0 && Wet160 <= 150.0 &&
                    WetYaw < 2.5 && WetSlip < 3.0 &&
                    SplitYaw < 35.0 && SplitSlip < 12.0 &&
                    bDryLed && bWetLed && bSplitLed);
            }

            // Wet WHB 120 km/h steady cornering compatibility (Huracan GT3)
            {
                const FVehicleEntry& Entry = GetVehicleSpec(ETourVehicleId::HuracanGt3);
                const FVehicleProfile Prof = MakeProfile(Entry);
                const double Speed120 = 120.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                TourSettings::ApplyTireCompound(ETourTireCompound::Wet, VS, true);
                InitRunningGear(VS, Prof, Speed120);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, Speed120);
                FBattery Pack;

                double LatGSum = 0.0;
                int32 SteadyCnt = 0;
                double MaxSlipDeg = 0.0;
                bool bLedOk = true;
                for (int32 K = 0; K < 150; ++K)
                {
                    for (int32 W = 0; W < 4; ++W)
                    {
                        VS.BrakeSurfaceState.LiveSubstepWet[W].bValid = true;
                        VS.BrakeSurfaceState.LiveSubstepWet[W].SurfaceWetness = 1.0;
                        VS.BrakeSurfaceState.LiveSubstepWet[W].WaterDepthMm = 1.0;
                    }
                    const double T = K * Dt60;
                    TourContact::FControls C;
                    C.Wetness = 1.0;
                    C.Steer = 2.6 * FMath::SmoothStep(0.0, 0.35, T);
                    C.Pedal = FMath::Clamp(0.45 + (Speed120 - B.V.Size2D()) * 0.45, 0.0, 1.0);

                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    bLedOk = bLedOk && Res.Ledger.Validate();

                    const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                        FMath::Atan2(B.V | B.R.GetRightVector(), FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                    MaxSlipDeg = FMath::Max(MaxSlipDeg, SlipDeg);
                    if (T >= 1.80)
                    {
                        LatGSum += FMath::Abs((B.W ^ B.V) | B.R.GetRightVector()) / 9.81;
                        ++SteadyCnt;
                    }
                }
                const double WetLatG = LatGSum / FMath::Max(1, SteadyCnt);
                Print(FString::Printf(
                    TEXT("p14_wet_corner car=GT3 kph=120 depthMm=1.0 wetLatG=%.3f maxSlip=%.2fdeg"),
                    WetLatG, MaxSlipDeg));
                TestTrue(FString::Printf(TEXT("P14-G6 Wet WHB 120 km/h cornering: latG=%.3f in [0.70..1.35], slip=%.2f<12, led=%d"),
                        WetLatG, MaxSlipDeg, bLedOk ? 1 : 0),
                    WetLatG >= 0.70 && WetLatG <= 1.35 && MaxSlipDeg < 12.0 && bLedOk);
            }
        }

        // --- 6C: FForceLedger::Validate() 60/60 Closure Across All 6 Vehicles ---
        int32 LedgerPassed = 0;
        int32 LedgerTotal = 0;
        const ETourVehicleId AllSixCars[6] = {
            ETourVehicleId::Su7Ultra,
            ETourVehicleId::HuracanGt3,
            ETourVehicleId::Porsche992Gt3R,
            ETourVehicleId::MercedesAmgGt3Evo,
            ETourVehicleId::BmwM4Gt3,
            ETourVehicleId::McLaren720SGt3,
        };
        const struct { double Pedal; double Brake; double Steer; double Wetness; } Regimes[10] = {
            { 1.0, 0.0,  0.0, 0.0 },
            { 1.0, 0.0,  1.5, 0.0 },
            { 0.6, 0.0,  4.0, 0.0 },
            { 0.4, 0.0, -4.0, 0.0 },
            { 0.0, 0.4,  3.0, 0.0 },
            { 0.0, 0.8,  1.5, 0.0 },
            { 0.0, 1.0,  0.0, 0.0 },
            { 0.0, 1.0, -1.0, 0.5 },
            { 0.5, 0.0,  2.5, 1.0 },
            { 0.8, 0.0,  0.0, 1.0 },
        };

        for (const ETourVehicleId Id : AllSixCars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const bool bIsSu7 = (Id == ETourVehicleId::Su7Ultra);

            FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.bAeroGT = true;
            if (!bIsSu7)
            {
                InitRunningGear(VS, Prof, 40.0);
            }
            TourContact::FBody B = bIsSu7 ? MakeSu7Body(40.0) : MakeGt3Body(Entry, Prof, 40.0);
            FBattery Pack;

            int32 CarPassed = 0;
            for (int32 R = 0; R < 10; ++R)
            {
                TourContact::FControls C;
                C.Pedal = Regimes[R].Pedal;
                C.Brake = Regimes[R].Brake;
                C.Steer = Regimes[R].Steer;
                C.Wetness = Regimes[R].Wetness;
                TourContact::FResult Res;
                TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                B.Advance(Res.Force, Res.Torque, Dt60);
                ++LedgerTotal;
                if (Res.Ledger.Validate())
                {
                    ++CarPassed;
                    ++LedgerPassed;
                }
            }
            TestEqual(FString::Printf(TEXT("P14-G6 Ledger %s exact 10/10 closure"), Entry.Id), CarPassed, 10);
        }
        TestEqual(TEXT("P14-G6 FForceLedger::Validate() 60/60 closure across all 6 vehicles"), LedgerPassed, 60);

        // --- 6D: SU7 Ultra EV Isolation Locks & Bit-Exact Hash 0xABADB4E0010E52CC ---
        {
            const FVehicleEntry& Su7Entry = GetVehicleSpec(ETourVehicleId::Su7Ultra);
            const FVehicleProfile Su7Prof = MakeProfile(Su7Entry);
            const TourAero::FAeroMap Su7Aero = TourAero::FAeroMap::ForVehicle(Su7Prof);
            const TourAero::FAeroMap RoadAero = TourAero::FAeroMap::GTRoadCar();

            TestTrue(TEXT("P14-G6 SU7 EV FSpec::WheelInertiaKgM2 remains locked at 1.2 kg*m^2"),
                FSpec::WheelInertiaKgM2 == 1.2);
            TestTrue(TEXT("P14-G6 SU7 EV aero map remains bit-exact GTRoadCar()"),
                Su7Aero.AirDensity == RoadAero.AirDensity &&
                Su7Aero.CdA == RoadAero.CdA &&
                Su7Aero.DownArea == RoadAero.DownArea &&
                Su7Aero.YawDrag == RoadAero.YawDrag &&
                Su7Aero.YawDownforceLoss == RoadAero.YawDownforceLoss &&
                Su7Aero.CoolingDragCdA == RoadAero.CoolingDragCdA);

            auto RunSu7Snapshot = [&]() -> uint64
            {
                FVehicleState VS;
                VS.ApplyProfile(Su7Prof);
                TourContact::FBody B = MakeSu7Body(0.0);
                FBattery Pack;

                uint64 Hash = 1469598103934665603ull;
                constexpr int32 TotalFrames = 570; // 9.50 s at 60 Hz outer / 960 Hz inner
                for (int32 K = 0; K < TotalFrames; ++K)
                {
                    const double T = K * Dt60;
                    TourContact::FControls C;
                    if (T < 4.0)
                    {
                        C.Pedal = 1.0;
                    }
                    else if (T < 6.5)
                    {
                        C.Pedal = 0.28;
                        C.Steer = 2.5;
                    }
                    else
                    {
                        C.Brake = 1.0;
                    }

                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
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
                return Hash;
            };

            const uint64 Su7HashA = RunSu7Snapshot();
            const uint64 Su7HashB = RunSu7Snapshot();
            static constexpr uint64 ExpectedSu7EvTelemetryHash = 0xABADB4E0010E52CCull;

            Print(FString::Printf(
                TEXT("p14_su7_lock hash=0x%016llX expected=0x%016llX ledger=%d/%d"),
                static_cast<unsigned long long>(Su7HashA),
                static_cast<unsigned long long>(ExpectedSu7EvTelemetryHash),
                LedgerPassed, LedgerTotal));

            TestEqual(TEXT("P14-G6 SU7 EV telemetry hash is 100% deterministic"), Su7HashA, Su7HashB);
            TestEqual(TEXT("P14-G6 SU7 EV telemetry hash matches locked 0xABADB4E0010E52CC (0 ULP drift)"),
                Su7HashA, ExpectedSu7EvTelemetryHash);
        }

        // --- 6E: Pre-Upgrade Strict Executable Magic-Float Audit Baseline Marker ---
        // Audited on canonical main @ a5e3801 across all 64 non-test physics files (34,276 LOC):
        // 1,340 strict executable inline magic floats (RFC Item 472 Section 3);
        // Physics 1.4 targets net reduction of 780..875 across 19 core files.
        constexpr int32 PreUpgradeStrictMagicFloatCount = 1340;
        constexpr int32 NonTestPhysicsFileCount = 64;
        constexpr int32 NonTestPhysicsLoc = 34276;
        Print(FString::Printf(
            TEXT("p14_magic_float_base strictMagicFloats=%d nonTestFiles=%d loc=%d targetFiles=19 targetReductionMin=780 targetReductionMax=875"),
            PreUpgradeStrictMagicFloatCount, NonTestPhysicsFileCount, NonTestPhysicsLoc));
    }

    return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
