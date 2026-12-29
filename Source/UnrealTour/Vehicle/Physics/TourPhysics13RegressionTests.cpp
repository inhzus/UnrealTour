#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourAero.h"
#include "TourBrakeController.h"
#include "TourBrakeGrip.h"
#include "TourBrakeHardware.h"
#include "TourBrakeThermal.h"
#include "TourContact.h"
#include "TourPhysicsCore.h"
#include "TourSuspensionGeometry.h"
#include "TourTire.h"
#include "TourTireMF62.h"
#include "TourVehicle.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../Track/TourTrackRegistry.h"
#include "../../TourSettings.h"

#if WITH_DEV_AUTOMATION_TESTS

// Bot Item 459 — Physics 1.3 Step 0: Pre-Upgrade Baseline Regression & Aero/Stint-Wear/
// Kerb-Suspension Guardrail Suite (RFC Item 456 Section 4 Step 0, zero production edits).
//
// Locks all pre-upgrade non-regression invariants across all 5 FIA GT3 cars
// (Huracan GT3 EVO2, Porsche 992 GT3 R, Mercedes-AMG GT3 Evo, BMW M4 GT3,
// McLaren 720S GT3) + Xiaomi SU7 Ultra EV bit-exact hash lock, while logging exact
// pre-upgrade telemetry baselines so Pillars 1 & 2 (Circuit Aero Trim Packages +
// Coupled Brake Ducts, Pirelli DHE 3-Phase Wear / Thermal Blistering / 3-Zone
// Tread-Thinning Heat Capacity, Cellasto Hysteretic Packers / C-infinity Digressive
// Dampers / Per-Axle Unsprung Table) pass 100% unchanged without modifying this test:
//   1. P13-G1 Baseline: 4-circuit registry & Silverstone aero baseline invariants,
//      CoP >= +20 mm static & Eau Rouge 3.1 G compression, flat-road Vmax baseline,
//      & brake duct airflow / 3-stop Monza 285->75 thermal audit.
//   2. P13-G2 Baseline: Pirelli DHE dry wear curve sweep, 125 C vs 90 C overheat
//      wear multiplier audit, 3-zone thermal stability at 960 Hz, & WHB wet wear lock.
//   3. P13-G3 Baseline: Damper blow-off knee C0 jump & finite-difference tangent audit,
//      static 35 mm heave packer / 45 mm bump stop & unsprung wheel-hop baseline, plus
//      closed-loop 960 Hz 42 mm heave bump & 49.5 mm one-sided FIA kerb strike audit.
//   4. P13-G4 Baseline: Rain Wave 1B dry / wet WHB (1.0 mm) / split-mu 160->0 braking
//      & wet 120 km/h cornering compatibility.
//   5. P13-G5 Baseline: 5-GT3 Silverstone playable-feel 180 km/h step-steer guardrails.
//   6. P13-G6 Baseline: FForceLedger 60/60 closure, SU7 Ultra EV isolation locks, and
//      bit-exact SU7 EV deterministic telemetry hash 0xABADB4E0010E52CC.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics13BaselineGuardrailsTest,
    "UnrealTour.Physics.Physics13BaselineGuardrails",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics13BaselineGuardrailsTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;
    using namespace TourUltra;

    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS13_BASE %s"), *Line);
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
    constexpr int32 Sub960From60 = 16;

    // =========================================================================
    // SECTION 1 (P13-G1 Baseline): 4-Circuit Registry, Silverstone Aero Baseline
    // Invariants, Flat-Road Top-Speed Baseline, & Brake Duct Thermal Audit
    // =========================================================================
    {
        // --- 1A: 4-Circuit Registry Presence & Metadata ---
        const ETourCircuitId AllCircuits[4] = {
            ETourCircuitId::SilverstoneGP,
            ETourCircuitId::SpaFrancorchamps,
            ETourCircuitId::SuzukaGP,
            ETourCircuitId::MonzaGP,
        };
        for (const ETourCircuitId CId : AllCircuits)
        {
            const TourTrackRegistry::FTourTrackDescriptor* Desc = TourTrackRegistry::FindById(CId);
            TestNotNull(TEXT("P13-G1 Circuit descriptor exists in TourTrackRegistry"), Desc);
            if (Desc)
            {
                const FString TrackIdStr = Desc->TrackId.ToString();
                Print(FString::Printf(
                    TEXT("p13_circuit id=%s lengthM=%.1f corners=%d elevGainM=%.1f"),
                    *TrackIdStr, Desc->LengthM, Desc->CornerCount, Desc->ElevationGainM));
                TestTrue(FString::Printf(TEXT("P13-G1 Circuit %s has valid length & corner count"), *TrackIdStr),
                    Desc->LengthM > 4000.0 && Desc->CornerCount >= 10);
            }
        }

        // --- 1B: 5-GT3 Silverstone Baseline Aero Map (250 km/h & Eau Rouge 3.1 G) ---
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const TourAero::FAeroMap Map = TourAero::FAeroMap::ForVehicle(Prof);

            TourAero::FAeroState State250;
            State250.SpeedMps = 250.0 / 3.6;
            State250.RideHeightFrontM = Map.RideHeightRefFrontM;
            State250.RideHeightRearM = Map.RideHeightRefRearM;
            State250.CoolantTempC = 90.0;
            const TourAero::FAeroOutput Out250 = TourAero::Evaluate(State250, Map);

            // Eau Rouge 3.1 G compression: front -25 mm, rear -22 mm from static rake
            TourAero::FAeroState StateComp = State250;
            StateComp.RideHeightFrontM = FMath::Max(0.025, Map.RideHeightRefFrontM - 0.025);
            StateComp.RideHeightRearM = FMath::Max(0.030, Map.RideHeightRefRearM - 0.022);
            const TourAero::FAeroOutput OutComp = TourAero::Evaluate(StateComp, Map);

            // Analytic aero-limited theoretical top speed from peak engine power & rolling resistance
            const double PeakPowerW = Prof.PeakPowerW * Prof.DrivetrainEfficiency;
            const double CrrN = Prof.MassKg * 9.81 * 0.014;
            double TheoVmaxMps = 75.0;
            for (int32 It = 0; It < 40; ++It)
            {
                const double DragN = 0.5 * Map.AirDensity * Map.CdA * TheoVmaxMps * TheoVmaxMps;
                const double FRes = DragN + CrrN;
                const double FDrive = PeakPowerW / FMath::Max(1.0, TheoVmaxMps);
                const double dF = FDrive - FRes;
                const double Slope = -PeakPowerW / (TheoVmaxMps * TheoVmaxMps) - Map.AirDensity * Map.CdA * TheoVmaxMps;
                TheoVmaxMps = FMath::Clamp(TheoVmaxMps - dF / Slope, 40.0, 120.0);
            }

            Print(FString::Printf(
                TEXT("p13_aero_base car=%s cda=%.4f cla=%.4f frontBal=%.4f coolDragCda=%.4f df250=%.1fN frontDf250=%.1fN rearDf250=%.1fN drag250=%.1fN coolDrag250=%.2fN cpBehindCg=%.4fm compCpBehindCg=%.4fm theoVmax=%.2fkph"),
                Entry.Id, Map.CdA, Map.DownArea, Map.FrontBalance, Map.CoolingDragCdA,
                Out250.DownforceN, Out250.FrontDownN, Out250.RearDownN,
                Out250.DragN, Out250.CoolingDragN,
                Out250.CpBehindCgM, OutComp.CpBehindCgM, TheoVmaxMps * 3.6));

            TestTrue(FString::Printf(
                    TEXT("P13-G1 %s Silverstone baseline aero & CoP >= +20 mm: CdA=%.4f, ClA=%.4f, Df250=%.1fN, Cp=%.1fmm, CompCp=%.1fmm"),
                    Entry.Id, Map.CdA, Map.DownArea, Out250.DownforceN, Out250.CpBehindCgM * 1000.0, OutComp.CpBehindCgM * 1000.0),
                FMath::IsFinite(Out250.DownforceN) && FMath::IsFinite(Out250.DragN) &&
                Map.CdA > 0.65 && Map.CdA < 1.05 &&
                Map.DownArea > 1.50 && Map.DownArea < 2.80 &&
                Out250.DownforceN > 4500.0 && Out250.DownforceN < 9500.0 &&
                Out250.DragN > 1800.0 && Out250.DragN < 4000.0 &&
                Out250.CoolingDragN >= 0.0 &&
                Out250.CpBehindCgM >= 0.020 &&
                OutComp.CpBehindCgM >= 0.020 &&
                !OutComp.bStalledFront && !OutComp.bStalledRear &&
                OutComp.DownforceN > Out250.DownforceN * 0.85);
        }

        // --- 1C: Closed-Loop 960 Hz Flat-Road Silverstone Baseline WOT Top Speed ---
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const double StartMps = 230.0 / 3.6;

            FVehicleState VS;
            VS.ApplyProfile(Prof);
            InitRunningGear(VS, Prof, StartMps);
            if (Prof.bTurbocharged)
            {
                VS.TurboBoostNorm = 1.0;
            }
            TourContact::FBody B = MakeGt3Body(Entry, Prof, StartMps);
            FBattery Pack;

            double VmaxKph = 0.0;
            double SpeedAt3s = 0.0;
            double SpeedAt6s = 0.0;
            double FinalDragN = 0.0;
            double FinalDfN = 0.0;
            double MinTotalLoadN = 1.e9;
            bool bLedgerOk = true;

            for (int32 K = 0; K < 540; ++K) // 9.0 s WOT pull from 230 km/h
            {
                TourContact::FControls C;
                C.Pedal = 1.0;
                TourContact::FResult Res;
                TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                B.Advance(Res.Force, Res.Torque, Dt60);
                bLedgerOk = bLedgerOk && Res.Ledger.Validate();

                const double Kph = B.V.X * 3.6;
                VmaxKph = FMath::Max(VmaxKph, Kph);
                const double SumLoad = Res.Tires[0].LoadN + Res.Tires[1].LoadN + Res.Tires[2].LoadN + Res.Tires[3].LoadN;
                MinTotalLoadN = FMath::Min(MinTotalLoadN, SumLoad);
                if (K == 179) SpeedAt3s = Kph;
                if (K == 359) SpeedAt6s = Kph;
                if (K == 539)
                {
                    FinalDragN = Res.Power.DragN;
                    FinalDfN = Res.Power.DownN;
                }
            }

            Print(FString::Printf(
                TEXT("p13_vmax_base car=%s vmaxKph=%.2f speed3s=%.2f speed6s=%.2f finalDragN=%.1f finalDfN=%.1f minLoadN=%.0f gear=%d rpm=%.0f"),
                Entry.Id, VmaxKph, SpeedAt3s, SpeedAt6s, FinalDragN, FinalDfN, MinTotalLoadN, VS.Gear, VS.EngineRpm));

            TestTrue(FString::Printf(
                    TEXT("P13-G1 %s flat-road Silverstone baseline pull: vmax=%.2fkph in [272..325], minLoad=%.0fN > 5000, ledger=%d"),
                    Entry.Id, VmaxKph, MinTotalLoadN, bLedgerOk ? 1 : 0),
                FMath::IsFinite(VmaxKph) &&
                VmaxKph >= 272.0 && VmaxKph <= 325.0 &&
                MinTotalLoadN > 5000.0 &&
                bLedgerOk);
        }

        // --- 1D: Brake Duct Airflow Monotonicity & 3-Stop Monza 285->75 Thermal Audit ---
        {
            const double Speed200Mps = 200.0 / 3.6;
            const double Air055 = TourBrakeHardware::DuctAirflowFactor(Speed200Mps, 0.55);
            const double Air065 = TourBrakeHardware::DuctAirflowFactor(Speed200Mps, 0.65);
            const double Air070 = TourBrakeHardware::DuctAirflowFactor(Speed200Mps, 0.70);
            const double Air100 = TourBrakeHardware::DuctAirflowFactor(Speed200Mps, 1.00);

            TestTrue(FString::Printf(
                    TEXT("P13-G1 DuctAirflowFactor @ 200 km/h monotonic: 0.55(%.3f) < 0.65(%.3f) < 0.70(%.3f) < 1.00(%.3f)"),
                    Air055, Air065, Air070, Air100),
                FMath::IsFinite(Air055) && FMath::IsFinite(Air100) &&
                Air055 > 0.5 && Air055 < Air065 && Air065 < Air070 && Air070 < Air100 && Air100 < 2.5);

            // Simulate 3 repeated Monza Prima Variante 285->75 km/h heavy stops on one front corner
            auto Run3StopMonzaThermal = [&](const TourBrakeController::FControllerConfig& Cfg,
                const FVehicleProfile& Prof, double DuctOpening,
                double& OutPeakDiscC, double& OutPeakPadC, double& OutPeakFluidC, double& OutMinFluidScale)
            {
                const TourBrakeThermal::FTuning BaseTuning = TourBrakeThermal::FTuning::GT3Sprint();
                const TourBrakeThermal::FTuning FrontTuning = TourBrakeThermal::TuningForCorner(Cfg.Hardware.Front, BaseTuning, true);
                TourBrakeThermal::FState ThState;
                TourBrakeThermal::ResetState(ThState, FrontTuning);

                const double V0 = 285.0 / 3.6;
                const double V1 = 75.0 / 3.6;
                const double TotalStopEnergyJ = 0.5 * Prof.MassKg * (V0 * V0 - V1 * V1);
                // One front wheel absorbs ~0.5 * front brake share of kinetic energy (minus ~12% aero drag)
                const double FrontShare = FMath::Clamp(Cfg.Ebd.BaseFrontShare, 0.55, 0.68);
                const double CornerEnergyJ = 0.5 * FrontShare * (TotalStopEnergyJ * 0.88);
                constexpr double StopDurS = 3.0;
                constexpr double CoolDurS = 12.0;
                constexpr double ThermalDt = 0.05;

                OutMinFluidScale = 1.0;
                for (int32 Stop = 0; Stop < 3; ++Stop)
                {
                    for (int32 K = 0; K < static_cast<int32>(StopDurS / ThermalDt); ++K)
                    {
                        const double Frac = (K + 0.5) / (StopDurS / ThermalDt);
                        const double VCur = FMath::Lerp(V0, V1, Frac);
                        // Triangular power profile (proportional to instantaneous speed)
                        const double PAvg = CornerEnergyJ / StopDurS;
                        const double PInst = PAvg * (VCur / (0.5 * (V0 + V1)));
                        TourBrakeThermal::FInput In;
                        In.FrictionPowerW = PInst;
                        In.SpeedMps = VCur;
                        In.AirflowFactor = TourBrakeHardware::DuctAirflowFactor(VCur, DuctOpening);
                        In.Dt = ThermalDt;
                        TourBrakeThermal::StepCorner(ThState, Cfg.Hardware.Front, Cfg.Hardware.Fluid, FrontTuning, In);
                        OutMinFluidScale = FMath::Min(OutMinFluidScale, ThState.FluidPressureScale);
                    }
                    for (int32 K = 0; K < static_cast<int32>(CoolDurS / ThermalDt); ++K)
                    {
                        const double VCur = 240.0 / 3.6;
                        TourBrakeThermal::FInput In;
                        In.FrictionPowerW = 0.0;
                        In.SpeedMps = VCur;
                        In.AirflowFactor = TourBrakeHardware::DuctAirflowFactor(VCur, DuctOpening);
                        In.Dt = ThermalDt;
                        TourBrakeThermal::StepCorner(ThState, Cfg.Hardware.Front, Cfg.Hardware.Fluid, FrontTuning, In);
                        OutMinFluidScale = FMath::Min(OutMinFluidScale, ThState.FluidPressureScale);
                    }
                }
                OutPeakDiscC = ThState.PeakSurfaceC;
                OutPeakPadC = ThState.PeakPadC;
                OutPeakFluidC = ThState.PeakFluidC;
            };

            for (const ETourVehicleId Id : AllGt3Cars)
            {
                const FVehicleEntry& Entry = GetVehicleSpec(Id);
                const FVehicleProfile Prof = MakeProfile(Entry);
                const TourBrakeController::FControllerConfig Cfg = TourBrakeController::FControllerConfig::ForGt3Vehicle(Id);

                double PeakDisc055 = 0.0, PeakPad055 = 0.0, PeakFluid055 = 0.0, MinScale055 = 1.0;
                double PeakDisc070 = 0.0, PeakPad070 = 0.0, PeakFluid070 = 0.0, MinScale070 = 1.0;
                double PeakDisc100 = 0.0, PeakPad100 = 0.0, PeakFluid100 = 0.0, MinScale100 = 1.0;
                Run3StopMonzaThermal(Cfg, Prof, 0.55, PeakDisc055, PeakPad055, PeakFluid055, MinScale055);
                Run3StopMonzaThermal(Cfg, Prof, 0.70, PeakDisc070, PeakPad070, PeakFluid070, MinScale070);
                Run3StopMonzaThermal(Cfg, Prof, 1.00, PeakDisc100, PeakPad100, PeakFluid100, MinScale100);

                Print(FString::Printf(
                    TEXT("p13_brake_duct car=%s frontDiscKg=%.2f frontHeatCap=%.0f air055=%.3f air070=%.3f air100=%.3f peakDisc055=%.1fC peakDisc070=%.1fC peakDisc100=%.1fC peakFluid055=%.1fC peakFluid100=%.1fC deltaDisc100vs055=%.1fC"),
                    Entry.Id, Cfg.Hardware.Front.Disc.MassKg(), Cfg.Hardware.Front.Disc.HeatCapacityJPerK(),
                    Air055, Air070, Air100,
                    PeakDisc055, PeakDisc070, PeakDisc100,
                    PeakFluid055, PeakFluid100, PeakDisc100 - PeakDisc055));

                TestTrue(FString::Printf(
                        TEXT("P13-G1 %s brake duct thermal ordering: 1.00(%.1fC) < 0.70(%.1fC) < 0.55(%.1fC), fluidScale=%.3f > 0.80"),
                        Entry.Id, PeakDisc100, PeakDisc070, PeakDisc055, MinScale100),
                    FMath::IsFinite(PeakDisc055) && FMath::IsFinite(PeakDisc100) &&
                    PeakDisc100 < PeakDisc070 - 3.0 &&
                    PeakDisc070 < PeakDisc055 - 1.5 &&
                    PeakDisc055 < 1300.0 &&
                    MinScale100 > 0.80);
            }
        }
    }

    // =========================================================================
    // SECTION 2 (P13-G2 Baseline): Dry Pirelli DHE Wear Curve, Overheat 125 C
    // Wear Rate Audit, 3-Zone Thermal Stability at 960 Hz, & WHB Wet Wear Lock
    // =========================================================================
    {
        const double WearSamples[9] = { 0.000, 0.022, 0.056, 0.080, 0.112, 0.350, 0.650, 0.900, 1.000 };

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            FVehicleState VS;
            VS.ApplyProfile(Prof);

            double Scales[9] = {};
            bool bMonotonic = true;
            for (int32 I = 0; I < 9; ++I)
            {
                TourTire::FTireState TS;
                TourTire::InitState(TS, VS.Params, 90.0);
                TS.Wear = WearSamples[I];
                Scales[I] = TourTire::WearGripScale(TS, VS.Params);
                if (I > 0 && Scales[I] > Scales[I - 1] + 1.e-9)
                {
                    bMonotonic = false;
                }
            }

            Print(FString::Printf(
                TEXT("p13_wear_curve car=%s wearRate=%.5f coldKPa=%.1f ohTempC=%.1f ohMult=%.2f w0=%.4f w022=%.4f w056=%.4f w080=%.4f w112=%.4f w350=%.4f w650=%.4f w900=%.4f w100=%.4f"),
                Entry.Id, VS.Params.WearRatePerMJ,
                VS.Thermal3ZoneParams.ColdPressureKPa,
                VS.Thermal3ZoneParams.OverheatWearTempC,
                VS.Thermal3ZoneParams.OverheatWearMult,
                Scales[0], Scales[1], Scales[2], Scales[3], Scales[4],
                Scales[5], Scales[6], Scales[7], Scales[8]));

            // Guardrails valid BOTH pre-upgrade (linear 1 - 0.25*Wear) and post-upgrade (3-phase C1 DHE curve)
            TestTrue(FString::Printf(
                    TEXT("P13-G2 %s DHE wear curve invariants: mono=%d w0=%.4f w022=%.4f w650=%.4f w100=%.4f"),
                    Entry.Id, bMonotonic ? 1 : 0, Scales[0], Scales[1], Scales[6], Scales[8]),
                bMonotonic &&
                FMath::IsNearlyEqual(Scales[0], 1.0, 1.e-9) &&
                Scales[1] >= 0.990 && Scales[1] <= 1.000 &&
                Scales[2] >= 0.980 && Scales[2] <= 1.000 &&
                Scales[4] >= 0.960 && Scales[4] <= 1.000 &&
                Scales[6] >= 0.820 && Scales[6] <= 0.950 &&
                Scales[7] >= 0.740 && Scales[7] <= 0.850 &&
                Scales[8] >= 0.740 && Scales[8] <= 0.760);
        }

        // --- 2B: Live 960 Hz Dry DHE Moderate vs Overheat Stint Probe (All 5 GT3s) ---
        {
            constexpr double Dt960 = 1.0 / 960.0;
            constexpr int32 StintSteps = 960 * 15; // 15.0 s at 960 Hz

            for (const ETourVehicleId Id : AllGt3Cars)
            {
                const FVehicleEntry& Entry = GetVehicleSpec(Id);
                const FVehicleProfile Prof = MakeProfile(Entry);

                auto RunThermalStint = [&](double SlipAngleRad, double SpeedMps, double LoadN, double InitTempC,
                    double& OutEndMeanTreadC, double& OutInnerC, double& OutOuterC, double& OutPressureKPa,
                    double& OutWear, double& OutSlipEnergyMJ, double& OutGripScale, bool& bOutAllFinite)
                {
                    FVehicleState VS;
                    VS.ApplyProfile(Prof);
                    VS.bManualShiftMode = true;
                    VS.AssistConfig.TcLevel = 0.0;
                    VS.AssistConfig.EscLevel = 0.0;
                    VS.Gear = 4;
                    VS.PendingGear = 4;
                    VS.ClutchEngagement = 1.0;
                    const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
                    VS.EngineRpm = FMath::Clamp(
                        (SpeedMps / RearR) * Prof.GearRatios[3] * Prof.FinalDrive * (60.0 / (2.0 * UE_DOUBLE_PI)),
                        Prof.IdleRpm, Prof.RedlineRpm - 200.0);
                    for (int32 W = 0; W < 4; ++W)
                    {
                        VS.Thermal3Zone[W].Init(InitTempC, InitTempC - 10.0, VS.Thermal3ZoneParams);
                        VS.Tire[W].TreadC = VS.Thermal3Zone[W].MeanTreadC();
                        VS.Tire[W].CarcassC = VS.Thermal3Zone[W].CarcassC;
                        VS.Tire[W].GasRimC = VS.Thermal3Zone[W].GasRimC;
                        VS.Tire[W].PressureKPa = VS.Thermal3Zone[W].PressureKPa;
                        VS.LastSyncedTreadC[W] = VS.Tire[W].TreadC;
                    }

                    const TourVehicle::FSuspensionSpec SuspSpec = TourVehicle::FSuspensionSpec::ForVehicle(Id);
                    FContact C[4];
                    for (int32 W = 0; W < 4; ++W)
                    {
                        const double SideSign = (W % 2) ? 1.0 : -1.0;
                        C[W].LoadN = LoadN;
                        C[W].SpeedMps = SpeedMps;
                        C[W].SlipAngleRad = SlipAngleRad;
                        C[W].CamberRad = (W < 2 ? SuspSpec.StaticFrontCamberRad : SuspSpec.StaticRearCamberRad) * SideSign;
                        C[W].Asphalt = true;
                        C[W].GripScale = 1.0;
                        C[W].SurfaceKind = 0;
                    }
                    FBattery Pack;
                    bOutAllFinite = true;
                    for (int32 K = 0; K < StintSteps; ++K)
                    {
                        const FOutput Out = TourUltra::Step(C, SpeedMps, 0.35, 0.0, Pack, &VS, Dt960);
                        if (!FMath::IsFinite(Out.Wheel[0].TempC) || !FMath::IsFinite(Out.Wheel[0].Wear))
                        {
                            bOutAllFinite = false;
                            break;
                        }
                    }
                    OutEndMeanTreadC = VS.Thermal3Zone[0].MeanTreadC();
                    OutInnerC = VS.Thermal3Zone[0].TreadC[0];
                    OutOuterC = VS.Thermal3Zone[0].TreadC[2];
                    OutPressureKPa = VS.Thermal3Zone[0].PressureKPa;
                    OutWear = VS.Tire[0].Wear;
                    OutSlipEnergyMJ = VS.Tire[0].AccumulatedSlipEnergyJ * 1.e-6;
                    OutGripScale = VS.Thermal3Zone[0].EffectiveGripScale;
                };

                double OptTemp = 0.0, OptIn = 0.0, OptOut = 0.0, OptPress = 0.0, OptWear = 0.0, OptMJ = 0.0, OptGrip = 1.0;
                bool bOptFinite = true;
                RunThermalStint(0.055, 48.0, 4200.0, 88.0, OptTemp, OptIn, OptOut, OptPress, OptWear, OptMJ, OptGrip, bOptFinite);

                double HotTemp = 0.0, HotIn = 0.0, HotOut = 0.0, HotPress = 0.0, HotWear = 0.0, HotMJ = 0.0, HotGrip = 1.0;
                bool bHotFinite = true;
                RunThermalStint(0.145, 58.0, 5600.0, 118.0, HotTemp, HotIn, HotOut, HotPress, HotWear, HotMJ, HotGrip, bHotFinite);

                const double OptWearPerMJ = OptWear / FMath::Max(1.e-6, OptMJ);
                const double HotWearPerMJ = HotWear / FMath::Max(1.e-6, HotMJ);
                const double OverheatRatio = HotWearPerMJ / FMath::Max(1.e-9, OptWearPerMJ);

                Print(FString::Printf(
                    TEXT("p13_stint_thermal car=%s optT=%.1fC optIn=%.1fC optOut=%.1fC optKPa=%.1f optWear=%.5f optRateMJ=%.5f hotT=%.1fC hotKPa=%.1f hotWear=%.5f hotRateMJ=%.5f ohRatio=%.3fx hotGrip=%.3f"),
                    Entry.Id, OptTemp, OptIn, OptOut, OptPress, OptWear, OptWearPerMJ,
                    HotTemp, HotPress, HotWear, HotWearPerMJ, OverheatRatio, HotGrip));

                TestTrue(FString::Printf(
                        TEXT("P13-G2 %s 960 Hz dry DHE stint stability: finite=%d optT=%.1fC hotT=%.1fC > 118C ohRatio=%.3fx in [0.99..3.0]"),
                        Entry.Id, (bOptFinite && bHotFinite) ? 1 : 0, OptTemp, HotTemp, OverheatRatio),
                    bOptFinite && bHotFinite &&
                    OptTemp >= 70.0 && OptTemp <= 115.0 &&
                    HotTemp >= 118.0 && HotTemp <= 235.0 &&
                    OptPress >= 165.0 && OptPress <= 215.0 &&
                    HotPress >= 175.0 && HotPress <= 240.0 &&
                    OptWear > 0.0005 && OptWear < 0.06 &&
                    OverheatRatio >= 0.99 && OverheatRatio <= 3.0 &&
                    HotGrip >= 0.50 && HotGrip <= 1.0);
            }

            // WHB Full-Wet overheat wear acceleration non-regression lock
            const TourTireMF62::FThermal3ZoneParams WhbParams = TourTireMF62::FThermal3ZoneParams::PirelliWhbGT3();
            Print(FString::Printf(
                TEXT("p13_whb_thermal coldKPa=%.1f ohTempC=%.1f ohMult=%.2f"),
                WhbParams.ColdPressureKPa, WhbParams.OverheatWearTempC, WhbParams.OverheatWearMult));
            TestTrue(TEXT("P13-G2 WHB Full-Wet preserves >= 2.0x dry-line overheat wear acceleration"),
                WhbParams.OverheatWearMult >= 2.0 && WhbParams.OverheatWearTempC <= 90.0);
        }
    }

    // =========================================================================
    // SECTION 3 (P13-G3 Baseline): Damper Blow-Off Knee Audit, Static Heave
    // Packer & Bump Stop, Unsprung Wheel-Hop, & Closed-Loop 960 Hz Kerb Strikes
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const TourVehicle::FSuspensionSpec Spec = TourVehicle::FSuspensionSpec::ForVehicle(Id);

            // --- 3A: Damper Blow-Off Knee Continuity & Finite-Difference Derivative Check ---
            const double Vk = Spec.DamperKneeMps;
            const double F005 = TourVehicle::DamperForceSpec(Spec, 0.05, true);
            const double F055 = TourVehicle::DamperForceSpec(Spec, 0.55, true);
            const double TanBelow = TourVehicle::DamperTangentSpec(Spec, Vk - 0.002, true);
            const double TanAbove = TourVehicle::DamperTangentSpec(Spec, Vk + 0.002, true);
            const double KneeDropPct = 100.0 * (TanAbove - TanBelow) / FMath::Max(1.e-6, TanBelow);

            constexpr double Eps = 1.e-4;
            const double Fd005 = (TourVehicle::DamperForceSpec(Spec, 0.05 + Eps, true)
                - TourVehicle::DamperForceSpec(Spec, 0.05 - Eps, true)) / (2.0 * Eps);
            const double Tan005 = TourVehicle::DamperTangentSpec(Spec, 0.05, true);
            const double FdErr005Pct = 100.0 * FMath::Abs(Fd005 - Tan005) / FMath::Max(1.e-6, Tan005);

            const double Fd055 = (TourVehicle::DamperForceSpec(Spec, 0.55 + Eps, true)
                - TourVehicle::DamperForceSpec(Spec, 0.55 - Eps, true)) / (2.0 * Eps);
            const double Tan055 = TourVehicle::DamperTangentSpec(Spec, 0.55, true);
            const double FdErr055Pct = 100.0 * FMath::Abs(Fd055 - Tan055) / FMath::Max(1.e-6, Tan055);

            bool bDamperMonotonic = true;
            double PrevForce = -1.e12;
            for (int32 S = -80; S <= 80; ++S)
            {
                const double V = S * 0.01;
                const double F = TourVehicle::DamperForceSpec(Spec, V, true);
                if (S > -80 && F < PrevForce - 1.e-9) bDamperMonotonic = false;
                PrevForce = F;
            }

            Print(FString::Printf(
                TEXT("p13_damper_knee car=%s kneeMps=%.3f f005=%.1fN f055=%.1fN tanBelow=%.1f tanAbove=%.1f kneeDropPct=%.2f%% fdErr005=%.4f%% fdErr055=%.4f%%"),
                Entry.Id, Vk, F005, F055, TanBelow, TanAbove, KneeDropPct, FdErr005Pct, FdErr055Pct));

            TestTrue(FString::Printf(
                    TEXT("P13-G3 %s damper invariants: F(0)=0, mono=%d, F005=%.1fN, F055=%.1fN, fdErr=%.3f%% < 1.0%%"),
                    Entry.Id, bDamperMonotonic ? 1 : 0, F005, F055, FMath::Max(FdErr005Pct, FdErr055Pct)),
                FMath::IsNearlyEqual(TourVehicle::DamperForceSpec(Spec, 0.0, true), 0.0, 1.e-9) &&
                bDamperMonotonic &&
                F005 > 200.0 && F005 < 600.0 &&
                F055 > 1200.0 && F055 < 3500.0 &&
                FdErr005Pct < 1.0 && FdErr055Pct < 1.0);

            // --- 3B: Static 35 mm Heave Packer, 45 mm Corner Bump Stop & Unsprung Baseline ---
            double StaticTravel[4] = { 0.035, 0.035, 0.0, 0.0 };
            double StaticLoad[4] = { 4000.0, 4000.0, 4000.0, 4000.0 };
            double StaticArb[4] = { 0.0, 0.0, 0.0, 0.0 };
            TourVehicle::AntiRollSpec(Spec, StaticTravel, StaticLoad, StaticArb);
            const double Packer35mmN = StaticLoad[0] - 4000.0;
            const double PackerTanK = 2.0 * Spec.FrontHeavePackerRateNPerM2
                * FMath::Max(0.0, 0.035 - Spec.FrontHeavePackerStartM);
            const double Bump45mmN = TourVehicle::BumpStopForceSpec(Spec, 0.045);

            const double FHopF = FMath::Sqrt((TourVehicle::Unsprung::TireRateNPerM + Spec.FrontWheelRateNPerM)
                / TourVehicle::Unsprung::MassKg) / (2.0 * UE_DOUBLE_PI);
            const double FHopR = FMath::Sqrt((TourVehicle::Unsprung::TireRateNPerM + Spec.RearWheelRateNPerM)
                / TourVehicle::Unsprung::MassKg) / (2.0 * UE_DOUBLE_PI);

            Print(FString::Printf(
                TEXT("p13_packer_unsprung car=%s frontPackStart=%.1fmm packer35mmN=%.1fN packerTanK=%.0fNm bump45mmN=%.1fN unsprungKg=%.1f tireK=%.0f fHopF=%.2fHz fHopR=%.2fHz"),
                Entry.Id, Spec.FrontHeavePackerStartM * 1000.0, Packer35mmN, PackerTanK, Bump45mmN,
                TourVehicle::Unsprung::MassKg, TourVehicle::Unsprung::TireRateNPerM, FHopF, FHopR));

            TestTrue(FString::Printf(
                    TEXT("P13-G3 %s static packer/bump/unsprung invariants: pack35=%.1fN, bump45=%.1fN, fHopF=%.2fHz"),
                    Entry.Id, Packer35mmN, Bump45mmN, FHopF),
                Packer35mmN > 2500.0 && Packer35mmN < 7000.0 &&
                Bump45mmN > 0.0 && Bump45mmN < 2500.0 &&
                FHopF >= 12.0 && FHopF <= 16.0 &&
                FHopR >= 12.0 && FHopR <= 16.0);

            // --- 3C: Closed-Loop 960 Hz 42 mm Symmetric Heave Compression Bump @ 200 km/h ---
            {
                const double Speed200 = 200.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                InitRunningGear(VS, Prof, Speed200);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, Speed200);
                FBattery Pack;

                auto HeaveBumpRoad = [](FVector Pos, double& Beyond) -> double
                {
                    Beyond = -1.0;
                    constexpr double StartX = 35.0;
                    constexpr double LenM = 6.0;
                    constexpr double HeightM = 0.042;
                    if (Pos.X >= StartX && Pos.X <= StartX + LenM)
                    {
                        const double U = (Pos.X - StartX) / LenM;
                        const double S = FMath::Sin(UE_DOUBLE_PI * U);
                        return HeightM * S * S;
                    }
                    return 0.0;
                };

                double BaseZ = 0.0;
                double PeakFrontN = 0.0;
                double MinPostBumpFrontN = 1.e9;
                double PeakRebVz = 0.0;
                double PeakRebZMm = 0.0;
                int32 AirFrames = 0;
                bool bLedOk = true;

                for (int32 K = 0; K < 120; ++K) // 2.0 s
                {
                    TourContact::FControls C;
                    C.Pedal = FMath::Clamp(0.55 + (Speed200 - B.V.X) * 0.40, 0.0, 1.0);
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, HeaveBumpRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    bLedOk = bLedOk && Res.Ledger.Validate();

                    if (K == 25)
                    {
                        BaseZ = B.X.Z;
                    }
                    if (B.X.X >= 34.0)
                    {
                        const double FrontSum = Res.Tires[0].LoadN + Res.Tires[1].LoadN;
                        PeakFrontN = FMath::Max(PeakFrontN, FrontSum);
                        if (B.X.X >= 40.5)
                        {
                            MinPostBumpFrontN = FMath::Min(MinPostBumpFrontN, FrontSum);
                            PeakRebVz = FMath::Max(PeakRebVz, B.V.Z);
                            PeakRebZMm = FMath::Max(PeakRebZMm, (B.X.Z - BaseZ) * 1000.0);
                            if (FrontSum < 100.0) ++AirFrames;
                        }
                    }
                }

                Print(FString::Printf(
                    TEXT("p13_heave_bump car=%s peakFrontN=%.0f minPostFrontN=%.0f peakRebVz=%.3fmps peakRebZ=%.2fmm airFrames=%d"),
                    Entry.Id, PeakFrontN, MinPostBumpFrontN, PeakRebVz, PeakRebZMm, AirFrames));

                TestTrue(FString::Printf(
                        TEXT("P13-G3 %s 42 mm heave bump stability: peakFront=%.0fN, endVx=%.1fmps > 45, ledger=%d"),
                        Entry.Id, PeakFrontN, B.V.X, bLedOk ? 1 : 0),
                    FMath::IsFinite(PeakFrontN) && FMath::IsFinite(MinPostBumpFrontN) &&
                    PeakFrontN > 8000.0 && PeakFrontN < 42000.0 &&
                    B.V.X > 45.0 && bLedOk);
            }

            // --- 3D: Closed-Loop 960 Hz 49.5 mm One-Sided FIA Sawtooth Kerb Strike @ 150 km/h ---
            {
                const double Speed150 = 150.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                InitRunningGear(VS, Prof, Speed150);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, Speed150);
                FBattery Pack;

                auto FiaKerbRoad = [](FVector Pos, double& Beyond) -> double
                {
                    Beyond = -1.0;
                    // Right-side wheels (Y > 0.2 m) strike a 49.5 mm raised FIA kerb with 6.5 mm sawtooth ribs
                    if (Pos.Y <= 0.20) return 0.0;
                    constexpr double StartX = 28.0;
                    constexpr double EndX = 34.0;
                    constexpr double RampM = 0.20;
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
                    const double RibPhase = FMath::Fmod(Pos.X - StartX, 0.50) / 0.50;
                    const double RibM = 0.0065 * FMath::Sin(UE_DOUBLE_PI * RibPhase);
                    return Env * (0.0430 + RibM); // peak 49.5 mm FIA Ascari/Suzuka kerb height
                };

                double PeakRfN = 0.0;
                double MinPostRfN = 1.e9;
                double PeakHubRebMps = 0.0;
                double MaxYawDps = 0.0;
                double MaxSlipDeg = 0.0;
                double MaxRollDeg = 0.0;
                int32 RfAirFrames = 0;
                bool bLedOk = true;

                for (int32 K = 0; K < 120; ++K) // 2.0 s
                {
                    TourContact::FControls C;
                    C.Pedal = FMath::Clamp(0.45 + (Speed150 - B.V.X) * 0.40, 0.0, 1.0);
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FiaKerbRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    bLedOk = bLedOk && Res.Ledger.Validate();

                    if (B.X.X >= 27.0)
                    {
                        PeakRfN = FMath::Max(PeakRfN, Res.Tires[1].LoadN);
                        PeakHubRebMps = FMath::Max(PeakHubRebMps, FMath::Abs(VS.UnsprungVz[1]));
                        MaxYawDps = FMath::Max(MaxYawDps, FMath::Abs(FMath::RadiansToDegrees(B.W.Z)));
                        const FRotator Rot = B.R.Rotator();
                        MaxRollDeg = FMath::Max(MaxRollDeg, FMath::Abs(static_cast<double>(Rot.Roll)));
                        if (B.V.Size2D() > 5.0)
                        {
                            const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                                FMath::Atan2(B.V | B.R.GetRightVector(), FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                            MaxSlipDeg = FMath::Max(MaxSlipDeg, SlipDeg);
                        }
                        if (B.X.X >= 33.5)
                        {
                            MinPostRfN = FMath::Min(MinPostRfN, Res.Tires[1].LoadN);
                            if (Res.Tires[1].LoadN < 50.0) ++RfAirFrames;
                        }
                    }
                }

                Print(FString::Printf(
                    TEXT("p13_kerb_strike car=%s peakRfN=%.0f minPostRfN=%.0f peakHubV=%.3fmps maxYaw=%.2fdps maxSlip=%.2fdeg maxRoll=%.2fdeg rfAirFrames=%d"),
                    Entry.Id, PeakRfN, MinPostRfN, PeakHubRebMps, MaxYawDps, MaxSlipDeg, MaxRollDeg, RfAirFrames));

                TestTrue(FString::Printf(
                        TEXT("P13-G3 %s 49.5 mm FIA kerb strike: yaw=%.2fdps<20, slip=%.2fdeg<8, roll=%.2fdeg<15, endVx=%.1f>25, ledger=%d"),
                        Entry.Id, MaxYawDps, MaxSlipDeg, MaxRollDeg, B.V.X, bLedOk ? 1 : 0),
                    FMath::IsFinite(PeakRfN) && FMath::IsFinite(MaxYawDps) &&
                    PeakRfN > 4000.0 && PeakRfN < 24000.0 &&
                    MaxYawDps < 20.0 &&
                    MaxSlipDeg < 8.0 &&
                    MaxRollDeg < 15.0 &&
                    B.V.X > 25.0 &&
                    bLedOk);
            }
        }
    }

    // =========================================================================
    // SECTION 4 (P13-G4 Baseline): Rain Wave 1B Dry / Wet WHB (1.0 mm) /
    // Split-Mu Heavy Braking & Wet 120 km/h Steady Cornering Compatibility
    // =========================================================================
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
                TEXT("p13_rain_compat car=%s dry160=%.2fm wet160=%.2fm split160=%.2fm wetYaw=%.3fdps splitYaw=%.2fdps splitSlip=%.2fdeg"),
                Entry.Id, Dry160, Wet160, Split160, WetYaw, SplitYaw, SplitSlip));

            TestTrue(FString::Printf(
                    TEXT("P13-G4 %s Rain Wave 1B compat: dry=%.2fm < wet=%.2fm, wetYaw=%.3f<2.5, splitYaw=%.2f<35, splitSlip=%.2f<12, led=%d"),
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
                TEXT("p13_wet_corner car=GT3 kph=120 depthMm=1.0 wetLatG=%.3f maxSlip=%.2fdeg"),
                WetLatG, MaxSlipDeg));
            TestTrue(FString::Printf(TEXT("P13-G4 Wet WHB 120 km/h cornering: latG=%.3f in [0.70..1.35], slip=%.2f<12, led=%d"),
                    WetLatG, MaxSlipDeg, bLedOk ? 1 : 0),
                WetLatG >= 0.70 && WetLatG <= 1.35 && MaxSlipDeg < 12.0 && bLedOk);
        }
    }

    // =========================================================================
    // SECTION 5 (P13-G5 Baseline): 5-GT3 Playable-Feel Silverstone Baseline
    // 180 km/h ISO 7401 Step-Steer Guardrails
    // =========================================================================
    {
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
                TEXT("p13_handling car=%s stepOv=%.2f%% stepSet=%.3fs stepSlip=%.2fdeg"),
                Entry.Id, StepOvPct, StepSettleS, StepMaxSlipDeg));

            TestTrue(FString::Printf(
                    TEXT("P13-G5 %s playable-feel: stepOv=%.2f%%<=18, set=%.3fs<0.85, slip=%.2fdeg<12, led=%d"),
                    Entry.Id, StepOvPct, StepSettleS, StepMaxSlipDeg, bLedOk ? 1 : 0),
                StepOvPct <= 18.0 && StepSettleS < 0.85 && StepMaxSlipDeg < 12.0 && bLedOk);
        }
    }

    // =========================================================================
    // SECTION 6 (P13-G6 Baseline): Force Closure 60/60, SU7 Ultra EV Isolation
    // Locks, & Bit-Exact SU7 EV Deterministic Telemetry Hash 0xABADB4E0010E52CC
    // =========================================================================
    {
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
            TestEqual(FString::Printf(TEXT("P13-G6 Ledger %s exact 10/10 closure"), Entry.Id), CarPassed, 10);
        }
        TestEqual(TEXT("P13-G6 FForceLedger::Validate() 60/60 closure across all 6 vehicles"), LedgerPassed, 60);

        // SU7 Ultra EV isolation locks: aero, linear wear, unsprung constants, legacy damper
        {
            const FVehicleProfile Su7Prof = MakeProfile(GetVehicleSpec(ETourVehicleId::Su7Ultra));
            const TourAero::FAeroMap Su7Aero = TourAero::FAeroMap::ForVehicle(Su7Prof);
            const TourAero::FAeroMap RoadAero = TourAero::FAeroMap::GTRoadCar();
            TestTrue(TEXT("P13-G6 SU7 EV aero map remains bit-exact GTRoadCar()"),
                Su7Aero.CdA == RoadAero.CdA &&
                Su7Aero.DownArea == RoadAero.DownArea &&
                Su7Aero.CoolingDragCdA == RoadAero.CoolingDragCdA);

            TourTire::FParams DefaultTireP;
            TourTire::FTireState HalfWear;
            TourTire::InitState(HalfWear, DefaultTireP, 85.0);
            HalfWear.Wear = 0.50;
            TestTrue(TEXT("P13-G6 Default TourTire::FParams{} linear wear curve remains 1 - 0.25*Wear"),
                FMath::IsNearlyEqual(TourTire::WearGripScale(HalfWear, DefaultTireP), 0.875, 1.e-12));

            TestTrue(TEXT("P13-G6 Shared Unsprung::MassKg (45 kg) & TireRateNPerM (220 kN/m) constants locked"),
                TourVehicle::Unsprung::MassKg == 45.0 &&
                TourVehicle::Unsprung::TireRateNPerM == 220000.0);

            TestTrue(TEXT("P13-G6 Legacy SU7 DamperForceBase / DamperTangentBase remains untouched"),
                FMath::IsNearlyEqual(TourVehicle::DamperForceBase(0.10), TourVehicle::DamperBumpBase * 0.10, 1.e-9) &&
                FMath::IsNearlyEqual(TourVehicle::DamperTangentBase(0.10, 1.0), TourVehicle::DamperBumpBase, 1.e-9));
        }

        // Bit-exact Xiaomi SU7 Ultra EV FNV-1a telemetry hash lock (0xABADB4E0010E52CC)
        {
            const FVehicleEntry& Su7Entry = GetVehicleSpec(ETourVehicleId::Su7Ultra);
            const FVehicleProfile Su7Prof = MakeProfile(Su7Entry);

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
                TEXT("p13_su7_lock hash=0x%016llX expected=0x%016llX ledger=%d/%d"),
                static_cast<unsigned long long>(Su7HashA),
                static_cast<unsigned long long>(ExpectedSu7EvTelemetryHash),
                LedgerPassed, LedgerTotal));

            TestEqual(TEXT("P13-G6 SU7 EV telemetry hash is 100% deterministic"), Su7HashA, Su7HashB);
            TestEqual(TEXT("P13-G6 SU7 EV telemetry hash matches locked 0xABADB4E0010E52CC (0 ULP drift)"),
                Su7HashA, ExpectedSu7EvTelemetryHash);
        }
    }

    return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
