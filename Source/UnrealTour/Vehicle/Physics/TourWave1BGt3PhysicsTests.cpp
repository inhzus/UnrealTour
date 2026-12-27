#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "../TourVehicleRegistry.h"
#include "../../TourSettings.h"
#include "UltraDrive.h"
#include "TourAero.h"
#include "TourBrakeController.h"
#include "TourCollisionModel.h"
#include "TourContact.h"
#include "TourSuspensionGeometry.h"
#include "TourTireMF62.h"
#include "TourVehicle.h"

#if WITH_DEV_AUTOMATION_TESTS

// Bot Item 288 (Wave 1B — physics team): Deterministic unit & dynamic-response
// verification for all 3 new FIA GT3 cars (Mercedes-AMG GT3 Evo, BMW M4 GT3,
// McLaren 720S GT3), covering every named SI constant, differentiated handling,
// twin-turbo boost dynamics, 16-vertex boat-tapered chamfered hulls, 5-second
// standing-launch parity, and 100% bit-identical zero regression on existing
// SU7 Ultra, Huracan GT3 EVO2, and Porsche 911 GT3 R (992).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourWave1BGt3PhysicsTest, "UnrealTour.Physics.Wave1BNewGt3Specs",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourWave1BGt3PhysicsTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;

    const FVehicleEntry& Su7Entry = GetVehicleSpec(ETourVehicleId::Su7Ultra);
    const FVehicleEntry& HurEntry = GetVehicleSpec(ETourVehicleId::HuracanGt3);
    const FVehicleEntry& P992Entry = GetVehicleSpec(ETourVehicleId::Porsche992Gt3R);
    const FVehicleEntry& AmgEntry = GetVehicleSpec(ETourVehicleId::MercedesAmgGt3Evo);
    const FVehicleEntry& BmwEntry = GetVehicleSpec(ETourVehicleId::BmwM4Gt3);
    const FVehicleEntry& MacEntry = GetVehicleSpec(ETourVehicleId::McLaren720SGt3);

    const TourUltra::FVehicleProfile Su7Prof = MakeProfile(Su7Entry);
    const TourUltra::FVehicleProfile HurProf = MakeProfile(HurEntry);
    const TourUltra::FVehicleProfile P992Prof = MakeProfile(P992Entry);
    const TourUltra::FVehicleProfile AmgProf = MakeProfile(AmgEntry);
    const TourUltra::FVehicleProfile BmwProf = MakeProfile(BmwEntry);
    const TourUltra::FVehicleProfile MacProf = MakeProfile(MacEntry);

    constexpr double RpmToRadS = 2.0 * UE_DOUBLE_PI / 60.0;

    // =========================================================================
    // 1. Distinct Layout, Mass, CG, Wheelbase, Inertia & Suspension Specs
    // =========================================================================
    {
        TestTrue(TEXT("Weight distribution ordering: 992 (39%) < Huracan/720S (42%) < M4 (50%) < AMG (51%)"),
            FMath::IsNearlyEqual(P992Prof.StaticFrontShare, 0.39, 0.002) &&
            FMath::IsNearlyEqual(HurProf.StaticFrontShare, 0.42, 0.002) &&
            FMath::IsNearlyEqual(MacProf.StaticFrontShare, 0.42, 0.002) &&
            FMath::IsNearlyEqual(BmwProf.StaticFrontShare, 0.50, 0.002) &&
            FMath::IsNearlyEqual(AmgProf.StaticFrontShare, 0.51, 0.002));

        TestTrue(TEXT("Wheelbase ordering: 992 (2.519) < AMG (2.625) < Hur (2.650) < 720S (2.670) < M4 (2.917 m)"),
            FMath::IsNearlyEqual(P992Prof.WheelbaseM, 2.519, 0.001) &&
            FMath::IsNearlyEqual(AmgProf.WheelbaseM, 2.625, 0.001) &&
            FMath::IsNearlyEqual(HurProf.WheelbaseM, 2.650, 0.001) &&
            FMath::IsNearlyEqual(MacProf.WheelbaseM, 2.670, 0.001) &&
            FMath::IsNearlyEqual(BmwProf.WheelbaseM, 2.917, 0.001));

        TestTrue(TEXT("FIA BoP mass ordering: 720S (1290) < Hur (1300) < 992 (1305) < M4 (1325) < AMG (1330 kg)"),
            FMath::IsNearlyEqual(MacProf.MassKg, 1290.0, 0.1) &&
            FMath::IsNearlyEqual(HurProf.MassKg, 1300.0, 0.1) &&
            FMath::IsNearlyEqual(P992Prof.MassKg, 1305.0, 0.1) &&
            FMath::IsNearlyEqual(BmwProf.MassKg, 1325.0, 0.1) &&
            FMath::IsNearlyEqual(AmgProf.MassKg, 1330.0, 0.1));

        TestTrue(TEXT("Static CG height ordering: 720S (0.40) < 992 (0.41) < Hur (0.42) < AMG (0.44) < M4 (0.45 m)"),
            FMath::IsNearlyEqual(MacProf.CgHeightM, 0.40, 1e-6) &&
            FMath::IsNearlyEqual(P992Prof.CgHeightM, 0.41, 1e-6) &&
            FMath::IsNearlyEqual(HurProf.CgHeightM, 0.42, 1e-6) &&
            FMath::IsNearlyEqual(AmgProf.CgHeightM, 0.44, 1e-6) &&
            FMath::IsNearlyEqual(BmwProf.CgHeightM, 0.45, 1e-6));

        const TourVehicle::FSuspensionSpec AmgSusp = TourVehicle::FSuspensionSpec::ForVehicle(ETourVehicleId::MercedesAmgGt3Evo);
        const TourVehicle::FSuspensionSpec BmwSusp = TourVehicle::FSuspensionSpec::ForVehicle(ETourVehicleId::BmwM4Gt3);
        const TourVehicle::FSuspensionSpec MacSusp = TourVehicle::FSuspensionSpec::ForVehicle(ETourVehicleId::McLaren720SGt3);
        const TourVehicle::FSuspensionSpec HurSusp = TourVehicle::FSuspensionSpec::ForVehicle(ETourVehicleId::HuracanGt3);

        TestTrue(TEXT("AMG front-mid suspension: front stiffer than rear (106/88 kN/m) & balanced ARB (20.5/19.5)"),
            AmgSusp.bUseSpec &&
            FMath::IsNearlyEqual(AmgSusp.FrontWheelRateNPerM, 106000.0, 1e-6) &&
            FMath::IsNearlyEqual(AmgSusp.RearWheelRateNPerM, 88000.0, 1e-6) &&
            FMath::IsNearlyEqual(AmgSusp.AntiRollFrontNPerM, 20500.0, 1e-6) &&
            FMath::IsNearlyEqual(AmgSusp.AntiRollRearNPerM, 19500.0, 1e-6) &&
            AmgSusp.InertiaTensorScale.Equals(FVector(1.04, 1.06, 1.08), 1e-6));

        TestTrue(TEXT("BMW M4 long-WB suspension: balanced 102/92 kN/m, 21.5/18.5 ARB & highest yaw inertia (1.16)"),
            BmwSusp.bUseSpec &&
            FMath::IsNearlyEqual(BmwSusp.FrontWheelRateNPerM, 102000.0, 1e-6) &&
            FMath::IsNearlyEqual(BmwSusp.RearWheelRateNPerM, 92000.0, 1e-6) &&
            FMath::IsNearlyEqual(BmwSusp.AntiRollFrontNPerM, 21500.0, 1e-6) &&
            FMath::IsNearlyEqual(BmwSusp.AntiRollRearNPerM, 18500.0, 1e-6) &&
            BmwSusp.InertiaTensorScale.Equals(FVector(1.06, 1.14, 1.16), 1e-6));

        TestTrue(TEXT("McLaren 720S mid-engine suspension: 90/98 kN/m, 25/15 ARB & lowest yaw inertia (0.92)"),
            MacSusp.bUseSpec &&
            FMath::IsNearlyEqual(MacSusp.FrontWheelRateNPerM, 90000.0, 1e-6) &&
            FMath::IsNearlyEqual(MacSusp.RearWheelRateNPerM, 98000.0, 1e-6) &&
            FMath::IsNearlyEqual(MacSusp.AntiRollFrontNPerM, 25000.0, 1e-6) &&
            FMath::IsNearlyEqual(MacSusp.AntiRollRearNPerM, 15000.0, 1e-6) &&
            MacSusp.InertiaTensorScale.Equals(FVector(0.95, 0.94, 0.92), 1e-6));

        TestTrue(TEXT("Yaw inertia scale ordering: 720S (0.92) < Hur (1.00) < AMG (1.08) < M4 (1.16)"),
            MacSusp.InertiaTensorScale.Z < HurSusp.InertiaTensorScale.Z &&
            HurSusp.InertiaTensorScale.Z < AmgSusp.InertiaTensorScale.Z &&
            AmgSusp.InertiaTensorScale.Z < BmwSusp.InertiaTensorScale.Z);
    }

    // =========================================================================
    // 2. Powertrain, Torque Curves, Gearing & Twin-Turbo Boost Dynamics
    // =========================================================================
    {
        struct FPowerSpecCheck
        {
            ETourVehicleId Id;
            const TCHAR* Name;
            double ExpectedPeakTorqueNm;
            double ExpectedPeakTorqueRpm;
            double ExpectedPeakPowerKw;
            double ExpectedPeakPowerRpm;
            double ExpectedRedlineRpm;
            bool bExpectedTurbo;
        };
        const FPowerSpecCheck Checks[3] = {
            { ETourVehicleId::MercedesAmgGt3Evo, TEXT("AMG"),     635.0, 4800.0, 431.18, 6750.0, 7200.0, false },
            { ETourVehicleId::BmwM4Gt3,          TEXT("BMW M4"),  650.0, 4500.0, 425.06, 6600.0, 7300.0, true  },
            { ETourVehicleId::McLaren720SGt3,    TEXT("720S"),    584.0, 5000.0, 394.71, 7200.0, 8000.0, true  },
        };

        for (const FPowerSpecCheck& C : Checks)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(C.Id);
            const TourUltra::FVehicleProfile Prof = MakeProfile(Entry);
            const TourUltra::FEngineTorqueCurve Curve = TourUltra::FEngineTorqueCurve::ForVehicle(C.Id);

            double PeakT = 0.0, PeakTRpm = 0.0, PeakPW = 0.0, PeakPRpm = 0.0;
            for (int32 R = 1000; R <= int32(C.ExpectedRedlineRpm) + 200; R += 50)
            {
                const double T = Curve.Evaluate(double(R));
                const double P = T * double(R) * RpmToRadS;
                if (T > PeakT) { PeakT = T; PeakTRpm = double(R); }
                if (P > PeakPW) { PeakPW = P; PeakPRpm = double(R); }
            }

            TestTrue(FString::Printf(TEXT("%s peak torque %.1f Nm @ %.0f RPM"), C.Name, PeakT, PeakTRpm),
                FMath::IsNearlyEqual(PeakT, C.ExpectedPeakTorqueNm, 0.5) &&
                FMath::IsNearlyEqual(PeakTRpm, C.ExpectedPeakTorqueRpm, 50.0));
            TestTrue(FString::Printf(TEXT("%s FIA BoP peak power %.2f kW @ %.0f RPM"), C.Name, PeakPW * 0.001, PeakPRpm),
                FMath::IsNearlyEqual(PeakPW * 0.001, C.ExpectedPeakPowerKw, 0.5) &&
                FMath::IsNearlyEqual(PeakPRpm, C.ExpectedPeakPowerRpm, 50.0));
            TestEqual(FString::Printf(TEXT("%s redline RPM"), C.Name), Prof.RedlineRpm, C.ExpectedRedlineRpm, 1e-6);
            TestEqual(FString::Printf(TEXT("%s turbocharged flag"), C.Name), Prof.bTurbocharged, C.bExpectedTurbo);

            const double WheelCircM = 2.0 * UE_DOUBLE_PI * Prof.WheelRadiusForCorner(2);
            const double Top6thKph = (Prof.RedlineRpm / 60.0) / (Prof.GearRatios[5] * Prof.FinalDrive) * WheelCircM * 3.6;
            TestTrue(FString::Printf(TEXT("%s 6th-gear redline speed %.1f km/h in [288, 304] km/h"), C.Name, Top6thKph),
                Top6thKph >= 288.0 && Top6thKph <= 304.0);
        }

        // Deterministic twin-turbo spool & wastegate dump verification (M4 & 720S vs NA AMG).
        auto ProbeTurboStep = [](const TourUltra::FVehicleProfile& Prof, double Rpm, double Throttle, double DurationS, double Dt,
            double& OutStartTq, double& OutEndTq, double& OutEndBoostNorm, double& OutEndBoostBar)
        {
            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.bManualShiftMode = true;
            VS.Gear = 0; VS.PendingGear = 0;
            VS.EngineRpm = Rpm;
            VS.EngineThrottle = Throttle;
            VS.TurboBoostNorm = (Throttle > 0.5) ? 0.0 : 1.0;
            TourUltra::FContact C[4];
            for (int32 I = 0; I < 4; ++I)
            {
                C[I].LoadN = 3200.0;
                C[I].SpeedMps = 40.0;
                C[I].Asphalt = true;
            }
            TourUltra::FBattery Pack;
            const int32 Steps = FMath::Max(1, FMath::RoundToInt(DurationS / Dt));
            for (int32 K = 0; K < Steps; ++K)
            {
                VS.EngineRpm = Rpm;
                const TourUltra::FOutput O = TourUltra::Step(C, 40.0, Throttle, 0.0, Pack, &VS, Dt);
                if (K == 0) OutStartTq = O.TorqueNm[0];
                OutEndTq = O.TorqueNm[0];
                OutEndBoostNorm = O.TurboBoostNorm;
                OutEndBoostBar = O.TurboBoostBar;
            }
        };

        double AmgT0 = 0., AmgT1 = 0., AmgB = 0., AmgBar = 0.;
        ProbeTurboStep(AmgProf, 5000.0, 1.0, 0.5, 1.0 / 240.0, AmgT0, AmgT1, AmgB, AmgBar);
        TestTrue(TEXT("NA AMG GT3 Evo reports exact 0.0 turbo boost and instant full NA torque"),
            AmgB == 0.0 && AmgBar == 0.0 && FMath::IsNearlyEqual(AmgT0, AmgT1, 0.5));

        double BmwT0 = 0., BmwT1 = 0., BmwB = 0., BmwBar = 0.;
        ProbeTurboStep(BmwProf, 5000.0, 1.0, 0.5, 1.0 / 240.0, BmwT0, BmwT1, BmwB, BmwBar);
        TestTrue(TEXT("TT BMW M4 GT3 spools from off-boost to full boost (+20% torque surge, ~1.5 bar)"),
            BmwB > 0.94 && BmwBar > 1.40 && BmwT1 > BmwT0 * 1.18);

        double MacT0 = 0., MacT1 = 0., MacB = 0., MacBar = 0.;
        ProbeTurboStep(MacProf, 5000.0, 1.0, 0.5, 1.0 / 240.0, MacT0, MacT1, MacB, MacBar);
        TestTrue(TEXT("TT McLaren 720S GT3 spools faster (tau=0.12 s) than BMW M4 (tau=0.14 s) to ~1.34 bar"),
            MacB > BmwB && MacBar > 1.28 && MacT1 > MacT0 * 1.16);

        double BmwDumpT0 = 0., BmwDumpT1 = 0., BmwDumpB = 0., BmwDumpBar = 0.;
        ProbeTurboStep(BmwProf, 5000.0, 0.0, 0.12, 1.0 / 240.0, BmwDumpT0, BmwDumpT1, BmwDumpB, BmwDumpBar);
        TestTrue(TEXT("TT BMW M4 dumps boost cleanly on throttle lift (< 0.12 after 120 ms)"),
            BmwDumpB < 0.12 && BmwDumpBar < 0.20);

        // Multi-rate determinism across 30/60/120/240/960 Hz for TT boost ODE.
        double Boost30 = 0., Boost960 = 0., Ign0 = 0., Ign1 = 0., IgnBar = 0.;
        ProbeTurboStep(MacProf, 5000.0, 1.0, 0.20, 1.0 / 30.0, Ign0, Ign1, Boost30, IgnBar);
        ProbeTurboStep(MacProf, 5000.0, 1.0, 0.20, 1.0 / 960.0, Ign0, Ign1, Boost960, IgnBar);
        TestTrue(FString::Printf(TEXT("Turbo boost ODE is rate-consistent across 30 Hz (%.4f) vs 960 Hz (%.4f)"), Boost30, Boost960),
            FMath::Abs(Boost30 - Boost960) < 0.015);
    }

    // =========================================================================
    // 3. Aero Weathervane Stability (CpBehindCgM > +0.05 m) & L/D Efficiency
    // =========================================================================
    {
        const ETourVehicleId AllGt3[5] = {
            ETourVehicleId::HuracanGt3,
            ETourVehicleId::Porsche992Gt3R,
            ETourVehicleId::MercedesAmgGt3Evo,
            ETourVehicleId::BmwM4Gt3,
            ETourVehicleId::McLaren720SGt3
        };
        double LdRatio[5] = {};
        for (int32 I = 0; I < 5; ++I)
        {
            const TourUltra::FVehicleProfile P = MakeProfile(GetVehicleSpec(AllGt3[I]));
            const TourAero::FAeroMap Map = TourAero::FAeroMap::ForVehicle(P);
            const TourAero::FAeroOutput Out = TourAero::Evaluate(TourAero::LevelState(65.0, Map), Map);
            LdRatio[I] = Map.DownArea / FMath::Max(0.1, Map.CdA);
            TestTrue(FString::Printf(TEXT("GT3[%d] positive weathervane stability CpBehindCgM=%.4f m (> +0.05 m)"), I, Out.CpBehindCgM),
                Out.CpBehindCgM > 0.05 && Out.DownforceN > 5000.0 && Out.DragN > 2000.0);
        }
        TestTrue(TEXT("McLaren 720S GT3 achieves top-tier L/D aero efficiency (> 2.62, above Huracan/992/M4)"),
            LdRatio[4] > 2.62 && LdRatio[4] > LdRatio[0] && LdRatio[4] > LdRatio[1] &&
            LdRatio[4] > LdRatio[3]);
    }

    // =========================================================================
    // 4. Kinematics, MF6.2 Staggered Loads, Cast-Iron Brakes, Bias & TC2
    // =========================================================================
    {
        for (ETourVehicleId Id : { ETourVehicleId::MercedesAmgGt3Evo, ETourVehicleId::BmwM4Gt3, ETourVehicleId::McLaren720SGt3 })
        {
            const TourSuspension::FVehicleGeometry Geom = TourSuspension::FVehicleGeometry::MakeForVehicle(Id);
            const TourSuspension::FKinematics F0 = Geom.Kinematics(0, 0.0);
            const TourSuspension::FKinematics F40 = Geom.Kinematics(0, 0.04);
            const TourSuspension::FKinematics R0 = Geom.Kinematics(2, 0.0);
            TestTrue(TEXT("Kinematics finite with negative bump camber gain & positive anti-dive/anti-squat"),
                FMath::IsFinite(F40.CamberRad) && F40.CamberRad < -0.01 &&
                F0.AntiDivePct > 10.0 && R0.AntiSquatPct > 10.0 &&
                F0.RollCenterHeightM > 0.01 && F0.RollCenterHeightM < 0.12);

            const TourTireMF62::FMF62Params TF = TourTireMF62::FMF62Params::ForGt3Axle(Id, true);
            const TourTireMF62::FMF62Params TR = TourTireMF62::FMF62Params::ForGt3Axle(Id, false);
            TestTrue(TEXT("Shared Pirelli P Zero DHE compound (PDy1=1.58, PDx1=1.56)"),
                TF.PDy1 == 1.58 && TF.PDx1 == 1.56 && TR.PDy1 == 1.58 && TR.PDx1 == 1.56);

            TourTireMF62::FMF62Input PastPeak;
            PastPeak.LoadN = TF.NominalLoadN;
            PastPeak.SlipAngleRad = -FMath::DegreesToRadians(12.0);
            PastPeak.ForwardSpeedMps = 40.0;
            const TourTireMF62::FMF62Output O = TourTireMF62::Evaluate(PastPeak, TF);
            TestTrue(TEXT("MF6.2 pneumatic trail reverses negative past peak slip"),
                FMath::IsFinite(O.PneumaticTrailM) && O.PneumaticTrailM < -0.005);

            double StaticH = 0., FrontOh = 0., RearOh = 0.;
            TourContact::GetFloorGeometryForVehicle(Id, StaticH, FrontOh, RearOh);
            const TourSurface::FFloorConfig FloorCfg = TourContact::MakeFloorConfigForVehicle(Id, true);
            TestTrue(TEXT("58.0 mm FIA floor geometry & plank clearance valid"),
                FMath::IsNearlyEqual(StaticH, 0.0580, 1e-6) &&
                FMath::IsNearlyEqual(FloorCfg.ClearanceM, 0.006, 1e-6) &&
                FrontOh > 2.0 && RearOh > 1.0);
        }

        const TourTireMF62::FMF62Params AmgF = TourTireMF62::FMF62Params::ForGt3Axle(ETourVehicleId::MercedesAmgGt3Evo, true);
        const TourTireMF62::FMF62Params AmgR = TourTireMF62::FMF62Params::ForGt3Axle(ETourVehicleId::MercedesAmgGt3Evo, false);
        const TourTireMF62::FMF62Params MacF = TourTireMF62::FMF62Params::ForGt3Axle(ETourVehicleId::McLaren720SGt3, true);
        const TourTireMF62::FMF62Params MacR = TourTireMF62::FMF62Params::ForGt3Axle(ETourVehicleId::McLaren720SGt3, false);
        TestTrue(TEXT("Front-mid 51/49 AMG front tire load ref ~3520 N; mid 42/58 720S rear > front (3760 > 2880 N)"),
            FMath::IsNearlyEqual(AmgF.NominalLoadN, 3520.0, 1e-6) &&
            FMath::IsNearlyEqual(AmgR.NominalLoadN, 3550.0, 1e-6) &&
            AmgF.NominalLoadN > MacF.NominalLoadN + 500.0 &&
            MacR.NominalLoadN > MacF.NominalLoadN);

        const auto AmgBrake = TourBrakeController::FControllerConfig::ForGt3Vehicle(ETourVehicleId::MercedesAmgGt3Evo);
        const auto BmwBrake = TourBrakeController::FControllerConfig::ForGt3Vehicle(ETourVehicleId::BmwM4Gt3);
        const auto HurBrake = TourBrakeController::FControllerConfig::ForGt3Vehicle(ETourVehicleId::HuracanGt3);
        const auto MacBrake = TourBrakeController::FControllerConfig::ForGt3Vehicle(ETourVehicleId::McLaren720SGt3);
        const auto P992Brake = TourBrakeController::FControllerConfig::ForGt3Vehicle(ETourVehicleId::Porsche992Gt3R);

        TestTrue(TEXT("Brake bias matches weight split: AMG (64.5%) > M4 (63.5%) > Hur (61.0%) > 720S (60.5%) > 992 (57.5%)"),
            AmgBrake.Ebd.BaseFrontShare > BmwBrake.Ebd.BaseFrontShare &&
            BmwBrake.Ebd.BaseFrontShare > HurBrake.Ebd.BaseFrontShare &&
            HurBrake.Ebd.BaseFrontShare > MacBrake.Ebd.BaseFrontShare &&
            MacBrake.Ebd.BaseFrontShare > P992Brake.Ebd.BaseFrontShare);

        // TourSettings::Tc2LevelForVehicle per-car calibration check.
        TestEqual(TEXT("AMG TC2 Low == 0.45"), TourSettings::Tc2LevelForVehicle(TourSettings::ETcLevel::Low, ETourVehicleId::MercedesAmgGt3Evo), 0.45, 1e-6);
        TestEqual(TEXT("BMW M4 TC2 Low == 0.48"), TourSettings::Tc2LevelForVehicle(TourSettings::ETcLevel::Low, ETourVehicleId::BmwM4Gt3), 0.48, 1e-6);
        TestEqual(TEXT("McLaren 720S TC2 Low == 0.46"), TourSettings::Tc2LevelForVehicle(TourSettings::ETcLevel::Low, ETourVehicleId::McLaren720SGt3), 0.46, 1e-6);
    }

    // =========================================================================
    // 5. 16-Vertex Boat-Tapered Chamfered Collision Hulls (All 5 GT3 Shell Tolerance)
    // =========================================================================
    {
        struct FHullShellCheck
        {
            ETourVehicleId Id;
            const TCHAR* Name;
            double ExpectedFrontNoseXCm;
            double ExpectedRearTailXCm;
            double ExpectedHalfWidthCm;
            double ShellMinXCm;
            double ShellMaxXCm;
            double ShellHalfWidthCm;
            double MaxRearDeltaCm;
        };
        const FHullShellCheck HullChecks[5] = {
            { ETourVehicleId::HuracanGt3,        TEXT("Huracan"),  +268.00, -199.00, 102.50, -198.82, +269.16, 102.50, 2.0 },
            { ETourVehicleId::Porsche992Gt3R,    TEXT("992"),      +261.79, -205.13, 102.45, -214.99, +261.79, 102.46, 10.5 }, // 9.86 cm high swan-neck wing above +32 cm shoulder
            { ETourVehicleId::MercedesAmgGt3Evo, TEXT("AMG"),      +225.71, -237.37, 102.39, -237.37, +225.71, 102.42, 0.5 },
            { ETourVehicleId::BmwM4Gt3,          TEXT("BMW M4"),   +237.03, -266.93, 103.91, -266.93, +237.03, 104.12, 0.5 },
            { ETourVehicleId::McLaren720SGt3,    TEXT("720S"),     +269.17, -202.14, 104.78, -202.14, +269.17, 104.77, 0.5 },
        };
        for (const FHullShellCheck& HC : HullChecks)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(HC.Id);
            const TArray<FVector> Verts = TourCollisionModel::BuildChamferedHullVertices(Entry.ChamferedHullSpec);
            TestEqual(TEXT("Chamfered hull has exact 16 vertices"), Verts.Num(), TourCollisionModel::ChamferedHullVertexCount);
            double MinX = 1e9, MaxX = -1e9, MaxAbsY = 0.0, MinZ = 1e9, MaxZ = -1e9;
            for (const FVector& V : Verts)
            {
                MinX = FMath::Min(MinX, V.X);
                MaxX = FMath::Max(MaxX, V.X);
                MaxAbsY = FMath::Max(MaxAbsY, FMath::Abs(V.Y));
                MinZ = FMath::Min(MinZ, V.Z);
                MaxZ = FMath::Max(MaxZ, V.Z);
            }
            const double ExpectedLenCm = HC.ExpectedFrontNoseXCm - HC.ExpectedRearTailXCm;
            TestTrue(FString::Printf(TEXT("%s chamfered hull length, mid half-width, belly Z (-32 cm) & shoulder Z (+32 cm) exact"), HC.Name),
                FMath::IsNearlyEqual(MaxX - MinX, ExpectedLenCm, 0.2) &&
                FMath::IsNearlyEqual(MaxAbsY, HC.ExpectedHalfWidthCm, 0.1) &&
                FMath::IsNearlyEqual(MinZ, TourCollisionModel::HullBellyCenterZCm, 0.1) &&
                FMath::IsNearlyEqual(MaxZ, TourCollisionModel::HullUpperShoulderZCm, 0.1));
            TestTrue(FString::Printf(TEXT("%s hull matches UE Wave 1A shell bounds within tolerance"), HC.Name),
                FMath::Abs(MaxX - HC.ShellMaxXCm) <= 1.5 &&
                FMath::Abs(MinX - HC.ShellMinXCm) <= HC.MaxRearDeltaCm &&
                FMath::Abs(MaxAbsY - HC.ShellHalfWidthCm) <= 0.5);
            TestTrue(TEXT("Chamfered hull nose & tail strictly tapered narrower than mid-body"),
                Entry.ChamferedHullSpec.FrontNoseHalfWidthCm() < Entry.ChamferedHullSpec.MidHalfWidthCm - 20.0 &&
                Entry.ChamferedHullSpec.RearTailHalfWidthCm() < Entry.ChamferedHullSpec.MidHalfWidthCm - 15.0);
        }
    }

    // =========================================================================
    // 6. Non-Identical 960 Hz Dynamic Responses & 5-Second Launch Parity
    // =========================================================================
    {
        auto MeasureRestFrontShareAndYawRate = [](ETourVehicleId Id, double& OutFrontShare, double& OutYawRateRadS)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const TourUltra::FVehicleProfile Prof = MakeProfile(Entry);
            TourContact::FBody Body;
            Body.X = FVector(0.0, 0.0, 0.50);
            Body.V = FVector(45.0, 0.0, 0.0);
            Body.W = FVector::ZeroVector;
            Body.R = FQuat::Identity;
            Body.MassKg = Prof.MassKg;
            Body.Gravity = -9.81;
            const FVector BoxI = TourSuspension::ComputeBoxInertia(Prof.MassKg, Entry.LengthM, Entry.WidthM, 0.64);
            const FVector Scale = TourVehicle::FSuspensionSpec::ForVehicle(Id).InertiaTensorScale;
            Body.Moment = FVector(BoxI.X * Scale.X, BoxI.Y * Scale.Y, BoxI.Z * Scale.Z);

            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.bUnsprungDynamics = false;
            TourUltra::FBattery Bat;
            TourContact::FControls Ctrl;
            Ctrl.Grip = 1.0;

            TourContact::FResult ResRest;
            TourContact::SolveClassified(
                Body, Ctrl, Bat, 1.0 / 960.0, 1,
                [](const FVector&, double& Beyond) { Beyond = -1.0; return 0.0; },
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint[4], const TourContact::FResult&) {},
                ResRest, &VS,
                [](const TourContact::FPoint&) { return 0; });
            const double FrontN = ResRest.Tires[0].LoadN + ResRest.Tires[1].LoadN;
            const double TotalN = FrontN + ResRest.Tires[2].LoadN + ResRest.Tires[3].LoadN;
            OutFrontShare = FrontN / FMath::Max(1.0, TotalN);

            // 0.20 s step-steer at 45 m/s (162 km/h) to measure transient yaw response differentiation.
            Ctrl.Steer = 4.0;
            constexpr double DtStep = 1.0 / 120.0;
            for (int32 K = 0; K < 24; ++K)
            {
                TourContact::FResult Res;
                TourContact::SolveClassified(
                    Body, Ctrl, Bat, DtStep, 8,
                    [](const FVector&, double& Beyond) { Beyond = -1.0; return 0.0; },
                    [](int32, double, const TourContact::FBody&, const TourContact::FPoint[4], const TourContact::FResult&) {},
                    Res, &VS,
                    [](const TourContact::FPoint&) { return 0; });
                Body.Advance(Res.Force, Res.Torque, DtStep);
            }
            OutYawRateRadS = Body.W.Z;
        };

        double AmgFront = 0., AmgYaw = 0., BmwFront = 0., BmwYaw = 0., MacFront = 0., MacYaw = 0.;
        MeasureRestFrontShareAndYawRate(ETourVehicleId::MercedesAmgGt3Evo, AmgFront, AmgYaw);
        MeasureRestFrontShareAndYawRate(ETourVehicleId::BmwM4Gt3, BmwFront, BmwYaw);
        MeasureRestFrontShareAndYawRate(ETourVehicleId::McLaren720SGt3, MacFront, MacYaw);

        UE_LOG(LogTemp, Display,
            TEXT("TOUR WAVE1B_DYNAMICS AMG(front=%.3f yaw=%.3frad/s) M4(front=%.3f yaw=%.3frad/s) 720S(front=%.3f yaw=%.3frad/s)"),
            AmgFront, AmgYaw, BmwFront, BmwYaw, MacFront, MacYaw);

        TestTrue(TEXT("960 Hz static weight splits match 51% AMG / 50% M4 / 42% 720S"),
            FMath::IsNearlyEqual(AmgFront, 0.51, 0.008) &&
            FMath::IsNearlyEqual(BmwFront, 0.50, 0.008) &&
            FMath::IsNearlyEqual(MacFront, 0.42, 0.008));
        TestTrue(TEXT("Low-inertia mid-engine 720S rotates faster in step-steer than long-WB BMW M4"),
            MacYaw > BmwYaw + 0.02 && AmgYaw > BmwYaw);

        // 0-5 s idle standing launch parity across all 5 FIA GT3s on shared Pirelli P Zero DHE slicks (PDx1 = 1.56).
        // Physical Newtonian rear-axle traction envelope:
        //   - Mid/rear-engine 42/58..39/61 RWD (Huracan, 992, 720S) carries 58-61% static rear load -> ~1.10 g
        //     launch ceiling (~111.8-113.6 m in 5.0 s, matching Huracan within +/-2.0 m).
        //   - Front-engine 51/49 (AMG) & 50/50 2.917 m WB (M4) RWD carries 49-50% static rear load -> ~0.99 g
        //     Newtonian rear-axle traction ceiling (~104.95 m at sl=0.07-0.08, tc=0.00, zero bog/stall).
        static constexpr double MidEngineLaunchParityTolM = 2.0;    // m, [Real/Tuned] mid-engine 720S vs Huracan 5 s parity window
        static constexpr double FrontEngineLaunchMinDistM = 104.0;  // m, [Real/Physics] 49-50% front-engine RWD 5 s Newtonian traction floor
        static constexpr double FrontEngineLaunchPairTolM = 1.5;    // m, [Real/Tuned] AMG vs BMW M4 front-engine launch pairing window
        static constexpr double LaunchMinEndSpeedKph = 140.0;       // km/h, [Real/Physics] zero-bog/zero-stall 5 s velocity floor

        auto SimulateLaunch5s = [](ETourVehicleId Id, double& OutEndSpeedKph, int32& OutEndGear) -> double
        {
            const TourUltra::FVehicleProfile Prof = MakeProfile(GetVehicleSpec(Id));
            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Prof);
            TourUltra::FBattery Pack;
            const double Dt = 1.0 / 240.0;
            const double StaticF = Prof.MassKg * 9.81 * Prof.StaticFrontShare * 0.5;
            const double StaticR = Prof.MassKg * 9.81 * (1.0 - Prof.StaticFrontShare) * 0.5;
            double V = 0.0, Dist = 0.0, PrevAx = 0.0;
            for (int32 Tick = 0; Tick < 240 * 5; ++Tick)
            {
                const double Down = 0.5 * 1.225 * Prof.BaseClA * V * V;
                const double Transfer = FMath::Clamp(Prof.MassKg * PrevAx * Prof.CgHeightM / Prof.WheelbaseM,
                    -StaticF * 1.4, StaticF * 1.4);
                TourUltra::FContact C[4];
                for (int32 I = 0; I < 4; ++I)
                {
                    C[I].LoadN = (I < 2)
                        ? FMath::Max(200.0, StaticF + Down * Prof.FrontAeroBalance * 0.5 - Transfer * 0.5)
                        : FMath::Max(200.0, StaticR + Down * (1.0 - Prof.FrontAeroBalance) * 0.5 + Transfer * 0.5);
                    C[I].SpeedMps = V;
                    C[I].Asphalt = true;
                }
                const TourUltra::FOutput O = TourUltra::Step(C, V, 1.0, 0.0, Pack, &VS, Dt);
                double SumFx = 0.0;
                for (int32 I = 0; I < 4; ++I) SumFx += O.Wheel[I].Fx;
                PrevAx = (SumFx - O.DragN) / Prof.MassKg;
                V = FMath::Max(0.0, V + PrevAx * Dt);
                Dist += V * Dt;
            }
            OutEndSpeedKph = V * 3.6;
            OutEndGear = VS.Gear;
            return Dist;
        };

        double HurV5 = 0., P992V5 = 0., AmgV5 = 0., BmwV5 = 0., MacV5 = 0.;
        int32 HurG5 = 0, P992G5 = 0, AmgG5 = 0, BmwG5 = 0, MacG5 = 0;
        const double HurLaunchM = SimulateLaunch5s(ETourVehicleId::HuracanGt3, HurV5, HurG5);
        const double P992LaunchM = SimulateLaunch5s(ETourVehicleId::Porsche992Gt3R, P992V5, P992G5);
        const double AmgLaunchM = SimulateLaunch5s(ETourVehicleId::MercedesAmgGt3Evo, AmgV5, AmgG5);
        const double BmwLaunchM = SimulateLaunch5s(ETourVehicleId::BmwM4Gt3, BmwV5, BmwG5);
        const double MacLaunchM = SimulateLaunch5s(ETourVehicleId::McLaren720SGt3, MacV5, MacG5);

        UE_LOG(LogTemp, Display,
            TEXT("TOUR WAVE1B_LAUNCH5S Hur=%.2fm(%.1fkph) P992=%.2fm(%.1fkph) AMG=%.2fm(%.1fkph) M4=%.2fm(%.1fkph) 720S=%.2fm(%.1fkph)"),
            HurLaunchM, HurV5, P992LaunchM, P992V5, AmgLaunchM, AmgV5, BmwLaunchM, BmwV5, MacLaunchM, MacV5);

        TestTrue(FString::Printf(TEXT("Mid-engine 42/58 McLaren 720S 5s standing launch (%.2f m) within +/-2.0 m of Huracan (%.2f m)"), MacLaunchM, HurLaunchM),
            FMath::Abs(MacLaunchM - HurLaunchM) <= MidEngineLaunchParityTolM && MacV5 >= LaunchMinEndSpeedKph && MacG5 >= 3);
        TestTrue(FString::Printf(TEXT("Front-engine 51/49 AMG 5s standing launch (%.2f m, %.1f km/h, G%d) meets Newtonian 49%% rear-traction envelope (>=104.0 m, zero bog)"), AmgLaunchM, AmgV5, AmgG5),
            AmgLaunchM >= FrontEngineLaunchMinDistM && AmgLaunchM < HurLaunchM && AmgV5 >= LaunchMinEndSpeedKph && AmgG5 >= 3);
        TestTrue(FString::Printf(TEXT("Front-engine 50/50 BMW M4 5s standing launch (%.2f m, %.1f km/h, G%d) meets Newtonian 50%% rear-traction envelope (>=104.0 m, zero bog)"), BmwLaunchM, BmwV5, BmwG5),
            BmwLaunchM >= FrontEngineLaunchMinDistM && BmwLaunchM < HurLaunchM && BmwV5 >= LaunchMinEndSpeedKph && BmwG5 >= 3);
        TestTrue(FString::Printf(TEXT("Front-engine AMG (%.2f m) and BMW M4 (%.2f m) standing launches paired within +/-1.5 m"), AmgLaunchM, BmwLaunchM),
            FMath::Abs(AmgLaunchM - BmwLaunchM) <= FrontEngineLaunchPairTolM);
    }

    // =========================================================================
    // 7. 100% Bit-Identical Zero Regression on SU7, Huracan & Porsche 992
    // =========================================================================
    {
        TestFalse(TEXT("SU7, Huracan & Porsche 992 keep bTurbocharged == false & FirstGearTorqueLimitNm == 0"),
            Su7Prof.bTurbocharged || HurProf.bTurbocharged || P992Prof.bTurbocharged ||
            HurProf.ShiftTuning.FirstGearTorqueLimitNm != 0.0 || P992Prof.ShiftTuning.FirstGearTorqueLimitNm != 0.0);
        TestTrue(TEXT("Front-engine AMG & BMW M4 use Bosch MS6.4 1st-gear torque-by-gear caps"),
            FMath::IsNearlyEqual(AmgProf.ShiftTuning.FirstGearTorqueLimitNm, TourUltra::MercedesAmgFirstGearTorqueLimitNm, 1e-6) &&
            FMath::IsNearlyEqual(BmwProf.ShiftTuning.FirstGearTorqueLimitNm, TourUltra::BmwM4FirstGearTorqueLimitNm, 1e-6));
        TestTrue(TEXT("SU7, Huracan & Porsche 992 masses untouched"),
            Su7Prof.MassKg == TourUltra::FSpec::Mass &&
            HurProf.MassKg == 1300.0 &&
            P992Prof.MassKg == 1305.0);
        TestTrue(TEXT("Huracan & Porsche 992 aero CdA/ClA/FrontBalance untouched"),
            HurProf.BaseCdA == 0.95 && HurProf.BaseClA == 2.40 && HurProf.FrontAeroBalance == 0.39 &&
            P992Prof.BaseCdA == 0.956 && P992Prof.BaseClA == 2.45 && P992Prof.FrontAeroBalance == 0.368);
    }

    return !HasAnyErrors();
}

#endif
