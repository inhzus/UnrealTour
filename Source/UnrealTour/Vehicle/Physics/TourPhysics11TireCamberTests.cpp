#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourTireMF62.h"
#include "TourVehicle.h"
#include "../TourVehicleRegistry.h"
#include <limits>

#if WITH_DEV_AUTOMATION_TESTS

// Bot Item 436 — Physics 1.1 Pillar A (physics-1) Deterministic Unit Tests:
//   1. P11-A1: C1 high-load MF6.2 lateral curvature Ey <= 0.25 cap, exact value/slope
//      continuity at df_z = 0, elimination of 992/720S/Huracan high-load peak-slip
//      singularity (DHE 7.5/8.0 kN & WHB 7.5 kN), progressive 2*alpha_peak plateau,
//      2*Fz0 negative pneumatic trail reversal, & zero nominal/wet-film drift.
//   2. P11-A2: Compile-time constexpr Gt3MF62Table[5] POD registry completeness,
//      exact wrapper parity, wet WHB derivation, and safe non-GT3 fallback.
//   3. P11-A3: Pure-SI EvaluateRelaxationLengthM (+ Lat/Long/WHB helpers) matching
//      Pacejka Ch. 7 load/pressure/sidewall targets, strict monotonicity, 960 Hz
//      stability (dt_960 / tau_min < 1.0 at 306 km/h), and NaN/non-positive safety.
//   4. P11-A4: Unified 5-GT3 visual-vs-physical static camber SSOT (0.00 deg split
//      across all 5 cars, front in [-3.4, -2.8] deg, SU7 EV untouched at 0.0 deg,
//      and straight-line 3-zone Inner > Outer thermal gradient).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics11TireCamberTest,
    "UnrealTour.Physics.Physics11TireCamber",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics11TireCamberTest::RunTest(const FString&)
{
    using namespace TourTireMF62;

    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS11_PILLARA %s"), *Line);
    };

    const ETourVehicleId AllGt3Cars[5] = {
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R,
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3,
    };

    // =========================================================================
    // 1. P11-A1: C1 High-Load Ey <= 0.25 Cap & Singularity Elimination
    // =========================================================================
    {
        const FMF62Params HurF = FMF62Params::ForGt3Axle(ETourVehicleId::HuracanGt3, true);
        const FMF62Params P992F = FMF62Params::ForGt3Axle(ETourVehicleId::Porsche992Gt3R, true);

        // Exact nominal value & linear branch for df_z <= 0.
        TestEqual(TEXT("P11-A1 Ey(df_z=0) equals PEy1 (-0.08)"),
            EvaluateLateralCurvatureEy(0.0, HurF), HurF.PEy1, 1e-12);
        TestEqual(TEXT("P11-A1 Ey(df_z=-0.5) stays exact linear"),
            EvaluateLateralCurvatureEy(-0.5, HurF), HurF.PEy1 + HurF.PEy2 * (-0.5), 1e-12);

        // Exact C1 slope continuity across df_z = 0 (left derivative == right derivative == PEy2).
        constexpr double EpsDfz = 1.0e-5;
        const double LeftSlope = (EvaluateLateralCurvatureEy(0.0, P992F) - EvaluateLateralCurvatureEy(-EpsDfz, P992F)) / EpsDfz;
        const double RightSlope = (EvaluateLateralCurvatureEy(+EpsDfz, P992F) - EvaluateLateralCurvatureEy(0.0, P992F)) / EpsDfz;
        TestEqual(TEXT("P11-A1 Ey left derivative at df_z=0 matches PEy2"), LeftSlope, P992F.PEy2, 1e-4);
        TestEqual(TEXT("P11-A1 Ey right derivative at df_z=0 matches PEy2 (C1 continuous)"), RightSlope, P992F.PEy2, 1e-4);

        // Monotone increasing and strictly bounded <= 0.25 up to extreme overload.
        double PrevEy = -10.0;
        for (int32 Step = -9; Step <= 35; ++Step)
        {
            const double Dfz = static_cast<double>(Step) * 0.1;
            const double Ey = EvaluateLateralCurvatureEy(Dfz, P992F);
            TestTrue(TEXT("P11-A1 Ey finite, monotone, and <= 0.25 across full df_z range"),
                FMath::IsFinite(Ey) && Ey >= PrevEy - 1e-12 && Ey <= Constants::MaxHighLoadCurvatureEy + 1e-12);
            PrevEy = Ey;
        }
        TestTrue(TEXT("P11-A1 extreme df_z=10.0 saturates strictly <= 0.25"),
            EvaluateLateralCurvatureEy(10.0, P992F) <= Constants::MaxHighLoadCurvatureEy);

        // Sweep all 5 GT3s x F/R x DHE/WHB at nominal, 6.0 kN, 7.5 kN, and 8.0 kN.
        auto MeasureTruePeakAndDrop = [](const FMF62Params& P, double LoadN,
            double& OutPeakDeg, double& OutDrop2xPct)
        {
            double BestFy = -1.0;
            OutPeakDeg = 0.0;
            for (int32 Step = 1; Step <= 300; ++Step)
            {
                const double AlphaDeg = static_cast<double>(Step) * 0.1;
                FMF62Input In;
                In.LoadN = LoadN;
                In.SlipAngleRad = -FMath::DegreesToRadians(AlphaDeg);
                In.ForwardSpeedMps = 45.0;
                In.PressureKPa = P.NominalPressureKPa;
                const FMF62Output O = Evaluate(In, P);
                if (O.FyN > BestFy)
                {
                    BestFy = O.FyN;
                    OutPeakDeg = AlphaDeg;
                }
            }
            FMF62Input In2x;
            In2x.LoadN = LoadN;
            In2x.SlipAngleRad = -FMath::DegreesToRadians(FMath::Min(60.0, 2.0 * OutPeakDeg));
            In2x.ForwardSpeedMps = 45.0;
            In2x.PressureKPa = P.NominalPressureKPa;
            const FMF62Output Out2x = Evaluate(In2x, P);
            OutDrop2xPct = (BestFy > 1.0) ? FMath::Max(0.0, 100.0 * (BestFy - Out2x.FyN) / BestFy) : 0.0;
        };

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const TourVehicleRegistry::FVehicleEntry& Entry = TourVehicleRegistry::GetVehicleSpec(Id);
            for (int32 AxleIdx = 0; AxleIdx < 2; ++AxleIdx)
            {
                const bool bFront = (AxleIdx == 0);
                const TCHAR* AxleLabel = bFront ? TEXT("F") : TEXT("R");
                const FMF62Params DheP = FMF62Params::ForGt3Axle(Id, bFront);
                const FMF62Params WhbP = FMF62Params::ForGt3AxleWet(Id, bFront);

                const double Dfz7500 = (7500.0 - DheP.NominalLoadN) / DheP.NominalLoadN;
                const double Ey7500 = EvaluateLateralCurvatureEy(Dfz7500, DheP);

                double DheNomDeg = 0.0, DheNomDrop = 0.0;
                double Dhe7500Deg = 0.0, Dhe7500Drop = 0.0;
                double Dhe8000Deg = 0.0, Dhe8000Drop = 0.0;
                double Whb7500Deg = 0.0, Whb7500Drop = 0.0;
                MeasureTruePeakAndDrop(DheP, DheP.NominalLoadN, DheNomDeg, DheNomDrop);
                MeasureTruePeakAndDrop(DheP, 7500.0, Dhe7500Deg, Dhe7500Drop);
                MeasureTruePeakAndDrop(DheP, 8000.0, Dhe8000Deg, Dhe8000Drop);
                MeasureTruePeakAndDrop(WhbP, 7500.0, Whb7500Deg, Whb7500Drop);

                // 2*Fz0 pneumatic trail past peak (1.25 * alpha_peak) must stay strictly negative for FFB warning.
                double Peak2Fz0Deg = 0.0, Drop2Fz0 = 0.0;
                MeasureTruePeakAndDrop(DheP, 2.0 * DheP.NominalLoadN, Peak2Fz0Deg, Drop2Fz0);
                FMF62Input TrailIn;
                TrailIn.LoadN = 2.0 * DheP.NominalLoadN;
                TrailIn.SlipAngleRad = -FMath::DegreesToRadians(1.25 * Peak2Fz0Deg);
                TrailIn.ForwardSpeedMps = 45.0;
                TrailIn.PressureKPa = DheP.NominalPressureKPa;
                const double Trail2Fz0Mm = Evaluate(TrailIn, DheP).PneumaticTrailM * 1000.0;

                Print(FString::Printf(
                    TEXT("ey_cap car=%s axle=%s nom=%.2fdeg 7500N[Ey=%.3f dhe=%.2fdeg drop2x=%.2f%% whb=%.2fdeg] 8000N=%.2fdeg trail2Fz0=%.2fmm"),
                    Entry.Id, AxleLabel, DheNomDeg, Ey7500, Dhe7500Deg, Dhe7500Drop, Whb7500Deg, Dhe8000Deg, Trail2Fz0Mm));

                TestTrue(FString::Printf(TEXT("P11-A1 %s %s: 7.5 kN Ey (%.3f) <= 0.25"), Entry.Id, AxleLabel, Ey7500),
                    Ey7500 <= Constants::MaxHighLoadCurvatureEy);
                TestTrue(FString::Printf(TEXT("P11-A1 %s %s: DHE 7.5 kN alpha_peak (%.2f deg) in [7.5, 13.5]"), Entry.Id, AxleLabel, Dhe7500Deg),
                    Dhe7500Deg >= 7.5 && Dhe7500Deg <= 13.5);
                TestTrue(FString::Printf(TEXT("P11-A1 %s %s: DHE 8.0 kN alpha_peak (%.2f deg) <= 14.5"), Entry.Id, AxleLabel, Dhe8000Deg),
                    Dhe8000Deg <= 14.5);
                TestTrue(FString::Printf(TEXT("P11-A1 %s %s: WHB 7.5 kN alpha_peak (%.2f deg) <= 15.5"), Entry.Id, AxleLabel, Whb7500Deg),
                    Whb7500Deg <= 15.5);
                TestTrue(FString::Printf(TEXT("P11-A1 %s %s: 7.5 kN 2*alpha_peak drop (%.2f%%) progressive in [5%%, 10%%]"), Entry.Id, AxleLabel, Dhe7500Drop),
                    Dhe7500Drop >= 5.0 && Dhe7500Drop <= 10.0);
                TestTrue(FString::Printf(TEXT("P11-A1 %s %s: 2*Fz0 pneumatic trail at 1.25*alpha_peak (%.2f mm) < 0"), Entry.Id, AxleLabel, Trail2Fz0Mm),
                    Trail2Fz0Mm < 0.0);
            }
        }

        // Verify zero drift on Rain Wave 1B wet-film narrowing on Huracan F DHE (target ~5.53 deg).
        FMF62Input WetIn;
        WetIn.LoadN = HurF.NominalLoadN;
        WetIn.SlipAngleRad = -0.05;
        WetIn.ForwardSpeedMps = 40.0;
        WetIn.SurfaceMuScale = 0.78 / 1.58;
        WetIn.WetFilmBlend = 1.0;
        const double WetPeakDeg = FMath::RadiansToDegrees(Evaluate(WetIn, HurF).EffectiveAlphaPeakRad);
        TestTrue(FString::Printf(TEXT("P11-A1 Huracan F wet-film narrowing preserved at %.2f deg (target 5.53 deg)"), WetPeakDeg),
            FMath::IsNearlyEqual(WetPeakDeg, 5.53, 0.10));
    }

    // =========================================================================
    // 2. P11-A2: constexpr Gt3MF62Table[5] POD Registry & Factory Parity
    // =========================================================================
    {
        TestEqual(TEXT("P11-A2 Gt3MF62Table holds all 5 FIA GT3 vehicles"),
            static_cast<int32>(UE_ARRAY_COUNT(Gt3MF62Table)), 5);

        for (int32 I = 0; I < 5; ++I)
        {
            TestEqual(TEXT("P11-A2 Gt3MF62Table VehicleId matches canonical GT3 order"),
                static_cast<uint8>(Gt3MF62Table[I].VehicleId), static_cast<uint8>(AllGt3Cars[I]));
            const FGt3MF62CarRow& Row = GetGt3CarRow(AllGt3Cars[I]);
            TestEqual(TEXT("P11-A2 GetGt3CarRow returns exact table entry"),
                static_cast<uint8>(Row.VehicleId), static_cast<uint8>(AllGt3Cars[I]));
            TestTrue(TEXT("P11-A2 Front & Rear sidewall heights positive and Rear > Front"),
                Row.Front.SidewallHeightM > 0.08 && Row.Rear.SidewallHeightM > Row.Front.SidewallHeightM);
        }

        // Fallback safety for non-GT3 vehicle IDs.
        TestEqual(TEXT("P11-A2 GetGt3CarRow(Su7Ultra) safely defaults to HuracanGt3 row"),
            static_cast<uint8>(GetGt3CarRow(ETourVehicleId::Su7Ultra).VehicleId),
            static_cast<uint8>(ETourVehicleId::HuracanGt3));

        // Exact bit parity between ForGt3Axle and legacy named factory wrappers.
        auto CheckParamsEqual = [&](const TCHAR* Label, const FMF62Params& A, const FMF62Params& B)
        {
            TestTrue(Label,
                A.NominalLoadN == B.NominalLoadN &&
                A.UnloadedRadiusM == B.UnloadedRadiusM &&
                A.SidewallHeightM == B.SidewallHeightM &&
                A.NominalPressureKPa == B.NominalPressureKPa &&
                A.PKx1 == B.PKx1 && A.PDx2 == B.PDx2 &&
                A.PKy1 == B.PKy1 && A.PKy2 == B.PKy2 && A.PEy2 == B.PEy2);
        };
        CheckParamsEqual(TEXT("P11-A2 Huracan F parity"), FMF62Params::ForGt3Axle(ETourVehicleId::HuracanGt3, true), FMF62Params::PirelliDheGT3Front());
        CheckParamsEqual(TEXT("P11-A2 Huracan R parity"), FMF62Params::ForGt3Axle(ETourVehicleId::HuracanGt3, false), FMF62Params::PirelliDheGT3Rear());
        CheckParamsEqual(TEXT("P11-A2 Porsche992 F parity"), FMF62Params::ForGt3Axle(ETourVehicleId::Porsche992Gt3R, true), FMF62Params::PirelliDhePorsche992Front());
        CheckParamsEqual(TEXT("P11-A2 Porsche992 R parity"), FMF62Params::ForGt3Axle(ETourVehicleId::Porsche992Gt3R, false), FMF62Params::PirelliDhePorsche992Rear());
        CheckParamsEqual(TEXT("P11-A2 AMG F parity"), FMF62Params::ForGt3Axle(ETourVehicleId::MercedesAmgGt3Evo, true), FMF62Params::PirelliDheMercedesAmgFront());
        CheckParamsEqual(TEXT("P11-A2 AMG R parity"), FMF62Params::ForGt3Axle(ETourVehicleId::MercedesAmgGt3Evo, false), FMF62Params::PirelliDheMercedesAmgRear());
        CheckParamsEqual(TEXT("P11-A2 BMW M4 F parity"), FMF62Params::ForGt3Axle(ETourVehicleId::BmwM4Gt3, true), FMF62Params::PirelliDheBmwM4Front());
        CheckParamsEqual(TEXT("P11-A2 BMW M4 R parity"), FMF62Params::ForGt3Axle(ETourVehicleId::BmwM4Gt3, false), FMF62Params::PirelliDheBmwM4Rear());
        CheckParamsEqual(TEXT("P11-A2 McLaren 720S F parity"), FMF62Params::ForGt3Axle(ETourVehicleId::McLaren720SGt3, true), FMF62Params::PirelliDheMcLaren720SFront());
        CheckParamsEqual(TEXT("P11-A2 McLaren 720S R parity"), FMF62Params::ForGt3Axle(ETourVehicleId::McLaren720SGt3, false), FMF62Params::PirelliDheMcLaren720SRear());
    }

    // =========================================================================
    // 3. P11-A3: Pure-SI Load/Pressure/Sidewall Relaxation Length & 960 Hz Stability
    // =========================================================================
    {
        const double Fz0F = Constants::Gt3FrontNominalLoadN;
        const double Fz0R = Constants::Gt3RearNominalLoadN;
        const double PiDhe = Constants::Gt3NominalPressureKPa;
        const double PiWhb = Constants::WhbNominalPressureKPa;
        const double SwF = Constants::Gt3FrontSidewallHeightM;
        const double SwR = Constants::Gt3RearSidewallHeightM;

        // Exact RFC calibration targets for DHE Front & Rear via exported 5-parameter EvaluateRelaxationLengthM.
        const double DheFNom  = EvaluateRelaxationLengthM(Fz0F, Fz0F, PiDhe, PiDhe, SwF);
        const double DheFHalf = EvaluateRelaxationLengthM(0.5 * Fz0F, Fz0F, PiDhe, PiDhe, SwF);
        const double DheF2x   = EvaluateRelaxationLengthM(2.0 * Fz0F, Fz0F, PiDhe, PiDhe, SwF);
        const double DheFCold = EvaluateRelaxationLengthM(Fz0F, Fz0F, PiDhe - 25.0, PiDhe, SwF);
        const double DheFHot  = EvaluateRelaxationLengthM(Fz0F, Fz0F, PiDhe + 25.0, PiDhe, SwF);

        const double DheRNom  = EvaluateRelaxationLengthM(Fz0R, Fz0R, PiDhe, PiDhe, SwR);
        const double DheRHalf = EvaluateRelaxationLengthM(0.5 * Fz0R, Fz0R, PiDhe, PiDhe, SwR);
        const double DheR2x   = EvaluateRelaxationLengthM(2.0 * Fz0R, Fz0R, PiDhe, PiDhe, SwR);
        const double DheRCold = EvaluateRelaxationLengthM(Fz0R, Fz0R, PiDhe - 25.0, PiDhe, SwR);
        const double DheRHot  = EvaluateRelaxationLengthM(Fz0R, Fz0R, PiDhe + 25.0, PiDhe, SwR);

        // WHB full-wet calibration targets.
        const double WhbFNom  = EvaluateRelaxationLengthLatM(Fz0F, Fz0F, PiWhb, PiWhb, SwF, true);
        const double WhbFHalf = EvaluateRelaxationLengthLatM(0.5 * Fz0F, Fz0F, PiWhb, PiWhb, SwF, true);
        const double WhbF2x   = EvaluateRelaxationLengthLatM(2.0 * Fz0F, Fz0F, PiWhb, PiWhb, SwF, true);
        const double WhbRNom  = EvaluateRelaxationLengthLatM(Fz0R, Fz0R, PiWhb, PiWhb, SwR, true);
        const double WhbRHalf = EvaluateRelaxationLengthLatM(0.5 * Fz0R, Fz0R, PiWhb, PiWhb, SwR, true);
        const double WhbR2x   = EvaluateRelaxationLengthLatM(2.0 * Fz0R, Fz0R, PiWhb, PiWhb, SwR, true);

        Print(FString::Printf(
            TEXT("relax DHE_F(0.5/1/2x=%.3f/%.3f/%.3f cold/hot=%.3f/%.3f) DHE_R(0.5/1/2x=%.3f/%.3f/%.3f cold/hot=%.3f/%.3f) WHB_F(%.3f) WHB_R(%.3f)"),
            DheFHalf, DheFNom, DheF2x, DheFCold, DheFHot,
            DheRHalf, DheRNom, DheR2x, DheRCold, DheRHot, WhbFNom, WhbRNom));

        TestEqual(TEXT("P11-A3 DHE Front nominal sigma_alpha = 0.220 m"), DheFNom, 0.220, 1e-6);
        TestEqual(TEXT("P11-A3 DHE Front 0.5*Fz0 sigma_alpha = 0.161 m"), DheFHalf, 0.161, 0.002);
        TestEqual(TEXT("P11-A3 DHE Front 2.0*Fz0 sigma_alpha = 0.301 m"), DheF2x, 0.301, 0.002);
        TestEqual(TEXT("P11-A3 DHE Front cold (-25 kPa) sigma_alpha = 0.239 m"), DheFCold, 0.239, 0.002);
        TestEqual(TEXT("P11-A3 DHE Front hot (+25 kPa) sigma_alpha = 0.201 m"), DheFHot, 0.201, 0.002);

        TestEqual(TEXT("P11-A3 DHE Rear nominal sigma_alpha = 0.280 m"), DheRNom, 0.280, 1e-6);
        TestEqual(TEXT("P11-A3 DHE Rear 0.5*Fz0 sigma_alpha = 0.205 m"), DheRHalf, 0.205, 0.002);
        TestEqual(TEXT("P11-A3 DHE Rear 2.0*Fz0 sigma_alpha = 0.382 m"), DheR2x, 0.382, 0.002);
        TestEqual(TEXT("P11-A3 DHE Rear cold (-25 kPa) sigma_alpha = 0.304 m"), DheRCold, 0.304, 0.002);
        TestEqual(TEXT("P11-A3 DHE Rear hot (+25 kPa) sigma_alpha = 0.256 m"), DheRHot, 0.256, 0.002);

        TestEqual(TEXT("P11-A3 WHB Front nominal sigma_alpha = 0.310 m"), WhbFNom, 0.310, 1e-6);
        TestEqual(TEXT("P11-A3 WHB Front 0.5*Fz0 sigma_alpha = 0.227 m"), WhbFHalf, 0.227, 0.002);
        TestEqual(TEXT("P11-A3 WHB Front 2.0*Fz0 sigma_alpha = 0.423 m"), WhbF2x, 0.423, 0.002);
        TestEqual(TEXT("P11-A3 WHB Rear nominal sigma_alpha = 0.370 m"), WhbRNom, 0.370, 1e-6);
        TestEqual(TEXT("P11-A3 WHB Rear 0.5*Fz0 sigma_alpha = 0.271 m"), WhbRHalf, 0.271, 0.002);
        TestEqual(TEXT("P11-A3 WHB Rear 2.0*Fz0 sigma_alpha = 0.505 m"), WhbR2x, 0.505, 0.002);

        // Strict physical monotonicity: Fz up -> sigma up; Pressure up -> sigma down; Rear > Front; WHB > DHE.
        TestTrue(TEXT("P11-A3 sigma_alpha monotonic in LoadN, inverse in PressureKPa, Rear > Front, WHB > DHE"),
            DheFHalf < DheFNom && DheFNom < DheF2x &&
            DheFHot < DheFNom && DheFNom < DheFCold &&
            DheRNom > DheFNom &&
            WhbFNom > DheFNom && WhbRNom > DheRNom);

        // 960 Hz unconditional stability check at 306 km/h (85 m/s) under unloaded hot tire (0.5*Fz0, +25 kPa).
        constexpr double Speed306KphMps = 306.0 / 3.6;
        constexpr double Dt960 = 1.0 / 960.0;
        const double ExtremeHotUnloadM = EvaluateRelaxationLengthM(0.5 * Fz0F, Fz0F, PiDhe + 25.0, PiDhe, SwF);
        const double TauMinS = ExtremeHotUnloadM / Speed306KphMps;
        const double DtOverTau = Dt960 / TauMinS;
        TestTrue(FString::Printf(TEXT("P11-A3 960 Hz stability at 306 km/h: tau_min=%.3f ms (>= 1.70), dt/tau=%.3f (< 1.0)"),
                TauMinS * 1000.0, DtOverTau),
            TauMinS >= 0.00170 && DtOverTau < 0.65);

        // Longitudinal relaxation length helper bounds & monotonicity.
        const double LongDheNom  = EvaluateRelaxationLengthLongM(Fz0F, Fz0F, PiDhe, PiDhe, false);
        const double LongDhe2x   = EvaluateRelaxationLengthLongM(2.0 * Fz0F, Fz0F, PiDhe, PiDhe, false);
        const double LongDheHot  = EvaluateRelaxationLengthLongM(Fz0F, Fz0F, PiDhe + 25.0, PiDhe, false);
        const double LongWhbNom  = EvaluateRelaxationLengthLongM(Fz0F, Fz0F, PiWhb, PiWhb, true);
        TestTrue(TEXT("P11-A3 longitudinal relaxation length bounded in [0.018, 0.090] m and monotonic"),
            FMath::IsNearlyEqual(LongDheNom, 0.030, 1e-6) &&
            FMath::IsNearlyEqual(LongWhbNom, 0.045, 1e-6) &&
            LongDhe2x > LongDheNom && LongDheHot < LongDheNom &&
            LongDheNom >= Constants::RelaxLongMinM && LongWhbNom <= Constants::RelaxLongMaxM);

        // NaN / zero / negative input safety.
        const double NaN = std::numeric_limits<double>::quiet_NaN();
        const double SafeOut1 = EvaluateRelaxationLengthM(NaN, NaN, NaN, NaN, NaN);
        const double SafeOut2 = EvaluateRelaxationLengthM(-100.0, 0.0, -50.0, 0.0, -1.0);
        TestTrue(TEXT("P11-A3 EvaluateRelaxationLengthM NaN/negative inputs remain finite and clamped"),
            FMath::IsFinite(SafeOut1) && SafeOut1 >= Constants::RelaxLatMinM && SafeOut1 <= Constants::RelaxLatMaxM &&
            FMath::IsFinite(SafeOut2) && SafeOut2 >= Constants::RelaxLatMinM && SafeOut2 <= Constants::RelaxLatMaxM);
    }

    // =========================================================================
    // 4. P11-A4: Unified 5-GT3 Visual & Physical Static Camber SSOT
    // =========================================================================
    {
        struct FExpectedCamberRow
        {
            ETourVehicleId Id;
            double FrontDeg;
            double RearDeg;
        };
        const FExpectedCamberRow Expected[5] = {
            { ETourVehicleId::HuracanGt3,        -2.9, -2.6 },
            { ETourVehicleId::Porsche992Gt3R,    -3.4, -2.4 },
            { ETourVehicleId::MercedesAmgGt3Evo, -3.2, -2.2 },
            { ETourVehicleId::BmwM4Gt3,          -3.0, -2.2 },
            { ETourVehicleId::McLaren720SGt3,    -2.8, -2.5 },
        };

        for (const FExpectedCamberRow& E : Expected)
        {
            const TourVehicleRegistry::FVehicleEntry& Entry = TourVehicleRegistry::GetVehicleSpec(E.Id);
            const TourVehicle::FSuspensionSpec Susp = TourVehicle::FSuspensionSpec::ForVehicle(E.Id);
            const double PhysFrontDeg = FMath::RadiansToDegrees(Susp.StaticFrontCamberRad);
            const double PhysRearDeg = FMath::RadiansToDegrees(Susp.StaticRearCamberRad);

            Print(FString::Printf(
                TEXT("camber_ssot car=%s vis=(%.2f/%.2f) phys=(%.2f/%.2f) split=(%.4f/%.4f)"),
                Entry.Id, Entry.StaticFrontCamberDeg, Entry.StaticRearCamberDeg,
                PhysFrontDeg, PhysRearDeg,
                FMath::Abs(Entry.StaticFrontCamberDeg - PhysFrontDeg),
                FMath::Abs(Entry.StaticRearCamberDeg - PhysRearDeg)));

            TestEqual(FString::Printf(TEXT("P11-A4 %s visual-vs-physical front camber split == 0.00 deg"), Entry.Id),
                Entry.StaticFrontCamberDeg, PhysFrontDeg, 1e-9);
            TestEqual(FString::Printf(TEXT("P11-A4 %s visual-vs-physical rear camber split == 0.00 deg"), Entry.Id),
                Entry.StaticRearCamberDeg, PhysRearDeg, 1e-9);
            TestEqual(FString::Printf(TEXT("P11-A4 %s front camber matches Physics 1.1 SSOT (%.1f deg)"), Entry.Id, E.FrontDeg),
                Entry.StaticFrontCamberDeg, E.FrontDeg, 1e-9);
            TestEqual(FString::Printf(TEXT("P11-A4 %s rear camber matches Physics 1.1 SSOT (%.1f deg)"), Entry.Id, E.RearDeg),
                Entry.StaticRearCamberDeg, E.RearDeg, 1e-9);
            TestTrue(FString::Printf(TEXT("P11-A4 %s front camber within FIA GT3 [-3.4, -2.8] deg band"), Entry.Id),
                Entry.StaticFrontCamberDeg >= -3.4 - 1e-9 && Entry.StaticFrontCamberDeg <= -2.8 + 1e-9);

            // Straight-line 30 s 3-zone thermal test verifies authentic inner-shoulder heating under unified front camber.
            const FThermal3ZoneParams ThP;
            FThermal3ZoneState ThS;
            ThS.Init(75.0, 65.0, ThP);
            FThermal3ZoneInput ThIn;
            ThIn.SlipPowerW = 2500.0;
            ThIn.RollingPowerW = 1200.0;
            ThIn.ForwardSpeedMps = 60.0;
            ThIn.InwardCamberRad = -Susp.StaticFrontCamberRad;
            ThIn.BrakeRotorTempC = 180.0;
            for (int32 K = 0; K < 300; ++K)
            {
                StepThermal3Zone(ThS, ThIn, ThP, 0.1);
            }
            const double DeltaIO = ThS.TreadC[0] - ThS.TreadC[2];
            TestTrue(FString::Printf(TEXT("P11-A4 %s unified front camber produces strong straight-line Inner > Outer (+%.2f C > +2.0 C)"),
                    Entry.Id, DeltaIO),
                DeltaIO > 2.0);
        }

        // Verify SU7 Ultra EV camber remains 0.0 / 0.0 and legacy path untouched.
        const TourVehicleRegistry::FVehicleEntry& Su7Entry = TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::Su7Ultra);
        const TourVehicle::FSuspensionSpec Su7Susp = TourVehicle::FSuspensionSpec::ForVehicle(ETourVehicleId::Su7Ultra);
        TestTrue(TEXT("P11-A4 SU7 Ultra EV untouched: 0.0/0.0 static camber and bUseSpec == false"),
            !Su7Susp.bUseSpec &&
            FMath::IsNearlyEqual(Su7Entry.StaticFrontCamberDeg, 0.0, 1e-9) &&
            FMath::IsNearlyEqual(Su7Entry.StaticRearCamberDeg, 0.0, 1e-9));
    }

    return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
