#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourAero.h"
#include "TourBrakeController.h"
#include "TourBrakeHardware.h"
#include "TourBrakePlanner.h"
#include "TourContact.h"
#include "TourPhysicsCore.h"
#include "TourSuspensionGeometry.h"
#include "TourVehicle.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../Track/TourTrackRegistry.h"
#include "../../TourRacingDriver.h"

#if WITH_DEV_AUTOMATION_TESTS

// Bot Item 460 — Physics 1.3 Pillar 1: Circuit-Specific FIA GT3 Aero Downforce/Drag Trim Packages,
// Coupled Brake Cooling Ducts (Cooling Airflow + Aerodynamic Cooling Drag CdA), AI/BrakePlanner
// Integration, 20-Combination Static & Compressed Pitch Stability Margin (Cp - CG >= +20 mm),
// Silverstone 0-ULP Reference Parity, and SU7 Ultra EV Bit-Exact Hash Lock (0xABADB4E0010E52CC).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics13AeroDuctTest,
    "UnrealTour.Physics.Physics13AeroDuct",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics13AeroDuctTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;
    using namespace TourUltra;

    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS13_AERO_DUCT %s"), *Line);
    };

    const ETourVehicleId AllGt3Cars[5] = {
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R,
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3,
    };

    const ETourCircuitId AllCircuits[4] = {
        ETourCircuitId::SilverstoneGP,
        ETourCircuitId::SpaFrancorchamps,
        ETourCircuitId::SuzukaGP,
        ETourCircuitId::MonzaGP,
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
    // 1. Track Registry Circuit Aero Trim & Brake Duct Metadata Truth Table
    // =========================================================================
    {
        const struct
        {
            ETourCircuitId CircuitId;
            ETourAeroTrimPackage ExpectedTrim;
            double ExpectedDuct;
        } ExpectedTracks[4] = {
            { ETourCircuitId::SilverstoneGP,    ETourAeroTrimPackage::SilverstoneBaseline, 0.70 },
            { ETourCircuitId::SpaFrancorchamps, ETourAeroTrimPackage::SpaMediumLow,        0.65 },
            { ETourCircuitId::SuzukaGP,         ETourAeroTrimPackage::SuzukaHighDownforce, 0.55 },
            { ETourCircuitId::MonzaGP,          ETourAeroTrimPackage::MonzaLowDrag,        1.00 },
        };

        for (const auto& Exp : ExpectedTracks)
        {
            const TourTrackRegistry::FTourTrackDescriptor* Desc = TourTrackRegistry::FindById(Exp.CircuitId);
            TestNotNull(TEXT("Circuit descriptor present in TourTrackRegistry"), Desc);
            if (Desc)
            {
                TestEqual(FString::Printf(TEXT("%s DefaultAeroTrim matches RFC table"), *Desc->TrackId.ToString()),
                    static_cast<uint8>(Desc->DefaultAeroTrim), static_cast<uint8>(Exp.ExpectedTrim));
                TestTrue(FString::Printf(TEXT("%s DefaultBrakeDuctOpening matches %.2f"), *Desc->TrackId.ToString(), Exp.ExpectedDuct),
                    FMath::IsNearlyEqual(Desc->DefaultBrakeDuctOpening, Exp.ExpectedDuct, 1.e-12));
            }
        }
    }

    // =========================================================================
    // 2. Silverstone 0-ULP Parity & 20 Car x Circuit Static/Compressed CoP >= +20 mm
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);

            const TourAero::FAeroMap BaseDefault = TourAero::FAeroMap::ForVehicle(Prof);
            const TourAero::FAeroMap SilverSentinel = TourAero::FAeroMap::ForVehicle(
                Prof, ETourAeroTrimPackage::SilverstoneBaseline, TourAero::BrakeDuctDefaultOpeningSentinel);
            const TourAero::FAeroMap SilverExplicit = TourAero::FAeroMap::ForVehicle(
                Prof, ETourAeroTrimPackage::SilverstoneBaseline, TourAero::BrakeDuctReferenceOpening);

            TestTrue(FString::Printf(TEXT("%s Silverstone 0-ULP bit-exact parity"), Entry.Id),
                BaseDefault.CdA == Prof.BaseCdA &&
                BaseDefault.DownArea == Prof.BaseClA &&
                BaseDefault.FrontBalance == Prof.FrontAeroBalance &&
                BaseDefault.CoolingDragCdA == 0.0 &&
                !BaseDefault.bFixedCoolingDuct &&
                SilverSentinel.CdA == BaseDefault.CdA &&
                SilverSentinel.DownArea == BaseDefault.DownArea &&
                SilverSentinel.FrontBalance == BaseDefault.FrontBalance &&
                SilverExplicit.CdA == BaseDefault.CdA &&
                SilverExplicit.DownArea == BaseDefault.DownArea &&
                SilverExplicit.FrontBalance == BaseDefault.FrontBalance &&
                SilverExplicit.CoolingDragCdA == 0.0);

            double Df250ByCircuit[4] = {};
            double EffCdAByCircuit[4] = {};

            for (int32 Ci = 0; Ci < 4; ++Ci)
            {
                const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(AllCircuits[Ci]);
                const TourAero::FAeroMap Map = TourAero::FAeroMap::ForVehicle(
                    Prof, Desc.DefaultAeroTrim, Desc.DefaultBrakeDuctOpening);

                TourAero::FAeroState State250;
                State250.SpeedMps = 250.0 / 3.6;
                State250.RideHeightFrontM = Map.RideHeightRefFrontM;
                State250.RideHeightRearM = Map.RideHeightRefRearM;
                State250.CoolantTempC = 60.0; // Default FVehicleState coolant temp (proves fixed brake duct is temp-independent)
                const TourAero::FAeroOutput Out250 = TourAero::Evaluate(State250, Map);

                TourAero::FAeroState StateComp = State250;
                StateComp.RideHeightFrontM = FMath::Max(0.025, Map.RideHeightRefFrontM - 0.025);
                StateComp.RideHeightRearM = FMath::Max(0.030, Map.RideHeightRefRearM - 0.022);
                const TourAero::FAeroOutput OutComp = TourAero::Evaluate(StateComp, Map);

                Df250ByCircuit[Ci] = Out250.DownforceN;
                EffCdAByCircuit[Ci] = Map.EffectiveStraightCdA();

                Print(FString::Printf(
                    TEXT("matrix car=%s track=%s cda=%.4f coolCda=%.4f effCda=%.4f cla=%.4f frontBal=%.4f df250=%.1fN drag250=%.1fN coolDrag250=%.2fN cpMm=%.1f compCpMm=%.1f"),
                    Entry.Id, *Desc.TrackId.ToString(), Map.CdA, Map.CoolingDragCdA, Map.EffectiveStraightCdA(),
                    Map.DownArea, Map.FrontBalance, Out250.DownforceN, Out250.DragN, Out250.CoolingDragN,
                    Out250.CpBehindCgM * 1000.0, OutComp.CpBehindCgM * 1000.0));

                TestTrue(FString::Printf(
                        TEXT("%s @ %s CoP >= +20 mm (static=%.1fmm, comp=%.1fmm, stalled=%d/%d)"),
                        Entry.Id, *Desc.TrackId.ToString(),
                        Out250.CpBehindCgM * 1000.0, OutComp.CpBehindCgM * 1000.0,
                        OutComp.bStalledFront ? 1 : 0, OutComp.bStalledRear ? 1 : 0),
                    FMath::IsFinite(Out250.DownforceN) && FMath::IsFinite(Out250.DragN) &&
                    Out250.CpBehindCgM >= 0.020 &&
                    OutComp.CpBehindCgM >= 0.020 &&
                    !OutComp.bStalledFront && !OutComp.bStalledRear &&
                    Out250.CoolingDragN >= 0.0);

                if (AllCircuits[Ci] == ETourCircuitId::MonzaGP)
                {
                    TestTrue(FString::Printf(TEXT("%s Monza 1.00 brake duct produces +0.006 m^2 CoolingDragN=%.2fN > 15 N"),
                            Entry.Id, Out250.CoolingDragN),
                        Map.bFixedCoolingDuct &&
                        FMath::IsNearlyEqual(Map.CoolingDragCdA, 0.006, 1.e-9) &&
                        Out250.CoolingDragN > 15.0 &&
                        FMath::IsNearlyEqual(Out250.CdAEffective, Map.EffectiveStraightCdA(), 1.e-6));
                }
            }

            // Ordering: Suzuka > Silverstone > Spa > Monza for both downforce and effective straight drag area
            TestTrue(FString::Printf(TEXT("%s downforce ordering Suzuka(%.0f) > Silverstone(%.0f) > Spa(%.0f) > Monza(%.0f)"),
                    Entry.Id, Df250ByCircuit[2], Df250ByCircuit[0], Df250ByCircuit[1], Df250ByCircuit[3]),
                Df250ByCircuit[2] > Df250ByCircuit[0] * 1.06 &&
                Df250ByCircuit[0] > Df250ByCircuit[1] * 1.07 &&
                Df250ByCircuit[1] > Df250ByCircuit[3] * 1.15);

            TestTrue(FString::Printf(TEXT("%s CdA ordering Suzuka(%.4f) > Silverstone(%.4f) > Spa(%.4f) > Monza(%.4f)"),
                    Entry.Id, EffCdAByCircuit[2], EffCdAByCircuit[0], EffCdAByCircuit[1], EffCdAByCircuit[3]),
                EffCdAByCircuit[2] > EffCdAByCircuit[0] &&
                EffCdAByCircuit[0] > EffCdAByCircuit[1] &&
                EffCdAByCircuit[1] > EffCdAByCircuit[3]);
        }
    }

    // =========================================================================
    // 3. Analytic Aero Vmax & Closed-Loop 960 Hz 1,120 m Monza-Straight Pull
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            double TheoVmaxByCircuit[4] = {};
            double StraightVByCircuit[4] = {};
            double StraightTimeByCircuit[4] = {};

            for (int32 Ci = 0; Ci < 4; ++Ci)
            {
                const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(AllCircuits[Ci]);
                const TourAero::FAeroMap Map = TourAero::FAeroMap::ForVehicle(
                    Prof, Desc.DefaultAeroTrim, Desc.DefaultBrakeDuctOpening);
                const double EffCdA = Map.EffectiveStraightCdA();
                const double PeakPowerW = Prof.PeakPowerW * Prof.DrivetrainEfficiency;
                const double CrrN = Prof.MassKg * 9.81 * 0.014;
                double TheoVmaxMps = 75.0;
                for (int32 It = 0; It < 40; ++It)
                {
                    const double DragN = 0.5 * Map.AirDensity * EffCdA * TheoVmaxMps * TheoVmaxMps;
                    const double FRes = DragN + CrrN;
                    const double FDrive = PeakPowerW / FMath::Max(1.0, TheoVmaxMps);
                    const double dF = FDrive - FRes;
                    const double Slope = -PeakPowerW / (TheoVmaxMps * TheoVmaxMps) - Map.AirDensity * EffCdA * TheoVmaxMps;
                    TheoVmaxMps = FMath::Clamp(TheoVmaxMps - dF / Slope, 40.0, 125.0);
                }
                TheoVmaxByCircuit[Ci] = TheoVmaxMps * 3.6;

                // Closed-loop 960 Hz WOT pull from 180 km/h (Parabolica exit) over 1,120 m (Monza Rettifilo straight)
                const double StartMps = 180.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.ApplyCircuitAeroAndBrakeDuct(Desc.DefaultAeroTrim, Desc.DefaultBrakeDuctOpening);
                InitRunningGear(VS, Prof, StartMps);
                if (Prof.bTurbocharged)
                {
                    VS.TurboBoostNorm = 1.0;
                }
                TourContact::FBody B = MakeGt3Body(Entry, Prof, StartMps);
                FBattery Pack;

                constexpr double StraightTargetM = 1120.0;
                double EndKph = 0.0;
                double TimeS = 0.0;
                bool bLedgerOk = true;
                for (int32 K = 0; K < 1500; ++K)
                {
                    const double PrevX = B.X.X;
                    const double PrevKph = B.V.X * 3.6;
                    TourContact::FControls C;
                    C.Pedal = 1.0;
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    bLedgerOk = bLedgerOk && Res.Ledger.Validate();
                    if (B.X.X >= StraightTargetM)
                    {
                        const double Alpha = (B.X.X > PrevX + 1.e-6)
                            ? FMath::Clamp((StraightTargetM - PrevX) / (B.X.X - PrevX), 0.0, 1.0)
                            : 1.0;
                        EndKph = FMath::Lerp(PrevKph, B.V.X * 3.6, Alpha);
                        TimeS = (K + Alpha) * Dt60;
                        break;
                    }
                }
                StraightVByCircuit[Ci] = EndKph;
                StraightTimeByCircuit[Ci] = TimeS;
                TestTrue(FString::Printf(TEXT("%s @ %s 1120 m WOT pull force ledger closure"), Entry.Id, *Desc.TrackId.ToString()), bLedgerOk);
            }

            Print(FString::Printf(
                TEXT("vmax car=%s theoMonza=%.2f theoSpa=%.2f theoSilv=%.2f theoSuz=%.2f | s1120_monza=%.2fkph(%.3fs) spa=%.2fkph(%.3fs) silv=%.2fkph(%.3fs) suz=%.2fkph(%.3fs) dMonzaSpa=+%.2fkph"),
                Entry.Id,
                TheoVmaxByCircuit[3], TheoVmaxByCircuit[1], TheoVmaxByCircuit[0], TheoVmaxByCircuit[2],
                StraightVByCircuit[3], StraightTimeByCircuit[3],
                StraightVByCircuit[1], StraightTimeByCircuit[1],
                StraightVByCircuit[0], StraightTimeByCircuit[0],
                StraightVByCircuit[2], StraightTimeByCircuit[2],
                StraightVByCircuit[3] - StraightVByCircuit[1]));

            TestTrue(FString::Printf(
                    TEXT("%s aero-limited Vmax ordering Monza(%.2f) > Spa(%.2f)+6 > Silverstone(%.2f)+3 > Suzuka(%.2f)+3"),
                    Entry.Id, TheoVmaxByCircuit[3], TheoVmaxByCircuit[1], TheoVmaxByCircuit[0], TheoVmaxByCircuit[2]),
                TheoVmaxByCircuit[3] >= 310.0 &&
                TheoVmaxByCircuit[3] > TheoVmaxByCircuit[1] + 6.0 &&
                TheoVmaxByCircuit[1] > TheoVmaxByCircuit[0] + 3.0 &&
                TheoVmaxByCircuit[0] > TheoVmaxByCircuit[2] + 3.0);

            const bool bExpect290At1120 = (Id == ETourVehicleId::HuracanGt3
                || Id == ETourVehicleId::Porsche992Gt3R
                || Id == ETourVehicleId::BmwM4Gt3);
            TestTrue(FString::Printf(
                    TEXT("%s 1120 m straight ordering Monza(%.2f, %.3fs) > Spa(%.2f, %.3fs) > Silverstone(%.2f, %.3fs) > Suzuka(%.2f, %.3fs)"),
                    Entry.Id,
                    StraightVByCircuit[3], StraightTimeByCircuit[3],
                    StraightVByCircuit[1], StraightTimeByCircuit[1],
                    StraightVByCircuit[0], StraightTimeByCircuit[0],
                    StraightVByCircuit[2], StraightTimeByCircuit[2]),
                StraightVByCircuit[3] >= (bExpect290At1120 ? 290.0 : 287.0) &&
                StraightVByCircuit[3] > StraightVByCircuit[1] + 0.5 &&
                StraightVByCircuit[1] > StraightVByCircuit[0] + 1.5 &&
                StraightVByCircuit[0] > StraightVByCircuit[2] + 1.5 &&
                StraightTimeByCircuit[3] < StraightTimeByCircuit[1] - 0.10 &&
                StraightTimeByCircuit[1] < StraightTimeByCircuit[0] - 0.05 &&
                StraightTimeByCircuit[0] < StraightTimeByCircuit[2] - 0.05);
        }
    }

    // =========================================================================
    // 4. Coupled Brake Cooling Duct: Live TourBrakeController Cooling + Aero Drag
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);

            // 4A: Aero drag strictly increases monotonically with duct opening at fixed trim.
            const TourAero::FAeroMap MapDuct055 = TourAero::FAeroMap::ForVehicle(Prof, ETourAeroTrimPackage::SilverstoneBaseline, 0.55);
            const TourAero::FAeroMap MapDuct070 = TourAero::FAeroMap::ForVehicle(Prof, ETourAeroTrimPackage::SilverstoneBaseline, 0.70);
            const TourAero::FAeroMap MapDuct100 = TourAero::FAeroMap::ForVehicle(Prof, ETourAeroTrimPackage::SilverstoneBaseline, 1.00);
            const double Drag055 = TourAero::DragAtSpeed(250.0 / 3.6, MapDuct055);
            const double Drag070 = TourAero::DragAtSpeed(250.0 / 3.6, MapDuct070);
            const double Drag100 = TourAero::DragAtSpeed(250.0 / 3.6, MapDuct100);
            TestTrue(FString::Printf(TEXT("%s duct opening increases aero drag: 0.55(%.1fN) < 0.70(%.1fN) < 1.00(%.1fN)"),
                    Entry.Id, Drag055, Drag070, Drag100),
                Drag055 < Drag070 - 5.0 && Drag070 < Drag100 - 10.0);

            // 4B: Live TourBrakeController::Step consumes Corner.DuctOpening across 3 heavy Monza stops.
            auto RunController3Stop = [&](double DuctOpening, double& OutPeakDiscC)
            {
                TourBrakeController::FControllerConfig Cfg = TourBrakeController::FControllerConfig::ForGt3Vehicle(Id);
                Cfg.Hardware.Front.DuctOpening = DuctOpening;
                Cfg.Hardware.Rear.DuctOpening = DuctOpening;
                TourBrakeController::FControllerState St;
                TourBrakeController::ResetState(St, Cfg, 110.0);

                constexpr double SimDt = 0.02;
                OutPeakDiscC = 0.0;
                for (int32 Stop = 0; Stop < 3; ++Stop)
                {
                    // 3.0 s heavy braking 285 -> 75 km/h
                    for (int32 K = 0; K < 150; ++K)
                    {
                        const double Frac = (K + 0.5) / 150.0;
                        const double V = FMath::Lerp(285.0 / 3.6, 75.0 / 3.6, Frac);
                        TourBrakeController::FControllerInput In;
                        In.Pedal = 0.85;
                        In.SpeedMps = V;
                        In.WheelRadiusM = Prof.WheelRadiusM;
                        In.Dt = SimDt;
                        for (int32 W = 0; W < 4; ++W)
                        {
                            In.WheelSpeedMps[W] = V * 0.96;
                            In.SlipRatio[W] = -0.04;
                            In.TireLoadN[W] = (W < 2) ? 5500.0 : 2500.0;
                            In.TireCapacityN[W] = In.TireLoadN[W] * 1.45;
                        }
                        const TourBrakeController::FControllerOutput Out = TourBrakeController::Step(St, Cfg, In);
                        OutPeakDiscC = FMath::Max(OutPeakDiscC, Out.Wheel[0].DiscSurfaceC);
                    }
                    // 12.0 s straight cooling at 240 km/h
                    for (int32 K = 0; K < 600; ++K)
                    {
                        const double V = 240.0 / 3.6;
                        TourBrakeController::FControllerInput In;
                        In.Pedal = 0.0;
                        In.SpeedMps = V;
                        In.WheelRadiusM = Prof.WheelRadiusM;
                        In.Dt = SimDt;
                        for (int32 W = 0; W < 4; ++W)
                        {
                            In.WheelSpeedMps[W] = V;
                            In.TireLoadN[W] = 4500.0;
                            In.TireCapacityN[W] = 6500.0;
                        }
                        TourBrakeController::Step(St, Cfg, In);
                    }
                }
            };

            double Peak055 = 0.0, Peak070 = 0.0, Peak100 = 0.0;
            RunController3Stop(0.55, Peak055);
            RunController3Stop(0.70, Peak070);
            RunController3Stop(1.00, Peak100);

            Print(FString::Printf(
                TEXT("ctrl_duct car=%s peakDisc055=%.1fC peakDisc070=%.1fC peakDisc100=%.1fC coolBenefit=%.1fC"),
                Entry.Id, Peak055, Peak070, Peak100, Peak055 - Peak100));

            TestTrue(FString::Printf(
                    TEXT("%s live TourBrakeController cooling follows Corner.DuctOpening: 1.00(%.1fC) < 0.70(%.1fC) < 0.55(%.1fC)"),
                    Entry.Id, Peak100, Peak070, Peak055),
                Peak100 < Peak070 - 3.0 && Peak070 < Peak055 - 1.5);
        }
    }

    // =========================================================================
    // 5. AI FVehicleEnvelope & TourBrakePlanner Circuit Trim Consumption
    // =========================================================================
    {
        const FVehicleProfile Prof = MakeProfile(GetVehicleSpec(ETourVehicleId::HuracanGt3));

        auto BuildEnvForCircuit = [&](ETourCircuitId CircuitId) -> TourDrive::FVehicleEnvelope
        {
            const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(CircuitId);
            FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.ApplyCircuitAeroAndBrakeDuct(Desc.DefaultAeroTrim, Desc.DefaultBrakeDuctOpening);
            TourDrive::FVehicleEnvelope Env;
            Env.UseGT3(1.0, VS);
            return Env;
        };

        const TourDrive::FVehicleEnvelope EnvSilver = BuildEnvForCircuit(ETourCircuitId::SilverstoneGP);
        const TourDrive::FVehicleEnvelope EnvSuzuka = BuildEnvForCircuit(ETourCircuitId::SuzukaGP);
        const TourDrive::FVehicleEnvelope EnvMonza  = BuildEnvForCircuit(ETourCircuitId::MonzaGP);

        const TourBrakePlanner::FBrakeEnvelope BrkSilver = EnvSilver.BuildBrakeEnvelope();
        const TourBrakePlanner::FBrakeEnvelope BrkSuzuka = EnvSuzuka.BuildBrakeEnvelope();
        const TourBrakePlanner::FBrakeEnvelope BrkMonza  = EnvMonza.BuildBrakeEnvelope();

        const double Stop280Silver = TourBrakePlanner::StopDistanceM(BrkSilver, 280.0 / 3.6, 80.0 / 3.6);
        const double Stop280Monza  = TourBrakePlanner::StopDistanceM(BrkMonza,  280.0 / 3.6, 80.0 / 3.6);
        const double Corner200SilverKph = TourBrakePlanner::CornerSpeedMps(BrkSilver, 200.0) * 3.6;
        const double Corner200SuzukaKph = TourBrakePlanner::CornerSpeedMps(BrkSuzuka, 200.0) * 3.6;

        Print(FString::Printf(
            TEXT("ai_env silverCdA=%.4f monzaCdA=%.4f suzukaClA=%.4f stop280Silver=%.2fm stop280Monza=%.2fm corner200Silver=%.2fkph corner200Suzuka=%.2fkph"),
            EnvSilver.BaseCdA, EnvMonza.BaseCdA, EnvSuzuka.BaseClA,
            Stop280Silver, Stop280Monza, Corner200SilverKph, Corner200SuzukaKph));

        TestTrue(TEXT("AI FVehicleEnvelope reflects Monza lower drag/downforce and earlier braking point"),
            EnvMonza.BaseCdA < EnvSilver.BaseCdA - 0.08 &&
            EnvMonza.BaseClA < EnvSilver.BaseClA - 0.50 &&
            EnvMonza.Resistance(75.0) < EnvSilver.Resistance(75.0) - 350.0 &&
            Stop280Monza > Stop280Silver + 4.0);

        TestTrue(TEXT("AI FVehicleEnvelope reflects Suzuka higher downforce and faster high-speed corner speed"),
            EnvSuzuka.BaseClA > EnvSilver.BaseClA + 0.15 &&
            Corner200SuzukaKph > Corner200SilverKph + 1.5);
    }

    // =========================================================================
    // 6. Xiaomi SU7 Ultra EV Isolation & Bit-Exact Hash Lock (0xABADB4E0010E52CC)
    // =========================================================================
    {
        const FVehicleProfile Su7Prof = MakeProfile(GetVehicleSpec(ETourVehicleId::Su7Ultra));
        FVehicleState Su7State;
        Su7State.ApplyProfile(Su7Prof);
        Su7State.ApplyCircuitAeroAndBrakeDuct(ETourAeroTrimPackage::MonzaLowDrag, 0.55);

        const TourAero::FAeroMap Su7MonzaMap = TourAero::FAeroMap::ForVehicle(
            Su7Prof, ETourAeroTrimPackage::MonzaLowDrag, 1.0);
        const TourAero::FAeroMap Su7RoadMap = TourAero::FAeroMap::GTRoadCar();

        TestTrue(TEXT("SU7 EV ignores circuit GT3 aero trim and brake duct overrides"),
            Su7State.AeroTrimPackage == ETourAeroTrimPackage::SilverstoneBaseline &&
            Su7State.BrakeDuctOpening == -1.0 &&
            Su7State.BrakeControllerConfig.Hardware.Front.DuctOpening == 1.0 &&
            Su7State.BrakeControllerConfig.Hardware.Rear.DuctOpening == 1.0 &&
            Su7MonzaMap.CdA == Su7RoadMap.CdA &&
            Su7MonzaMap.DownArea == Su7RoadMap.DownArea &&
            Su7MonzaMap.CoolingDragCdA == Su7RoadMap.CoolingDragCdA &&
            !Su7MonzaMap.bFixedCoolingDuct);

        // Exact 570-frame SU7 EV deterministic telemetry hash lock
        TourContact::FBody B = MakeSu7Body(0.0);
        FBattery Pack;
        uint64 Hash = 1469598103934665603ull;
        constexpr int32 TotalFrames = 570;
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
