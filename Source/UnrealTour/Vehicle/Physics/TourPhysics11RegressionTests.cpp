#include "CoreMinimal.h"
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"
#include "TourBrakeGrip.h"
#include "TourBrakeSurface.h"
#include "TourContact.h"
#include "TourPhysicsCore.h"
#include "TourSteering.h"
#include "TourSurface.h"
#include "TourTire.h"
#include "TourTireMF62.h"
#include "TourVehicle.h"
#include "TourWetPhysics.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../TourSettings.h"

#if WITH_DEV_AUTOMATION_TESTS

// Bot Item 435 — Physics 1.1 Step 0: Pre-Upgrade Baseline Regression & Tire/Surface
// Guardrail Suite (RFC Item 432 Section 3 & Section 4 Step 0, zero production code edits).
//
// Locks all pre-upgrade non-regression invariants across all 5 FIA GT3 cars
// (Huracan GT3 EVO2, Porsche 992 GT3 R, Mercedes-AMG GT3 Evo, BMW M4 GT3,
// McLaren 720S GT3) on dry DHE slicks & wet WHB full-wets + Xiaomi SU7 Ultra EV
// bit-exact hash lock, while recording exact pre-upgrade baseline metrics:
//   1. P11-G1 Baseline: MF6.2 finite forces [1.5..8.5] kN, smooth post-peak continuity,
//      wet-film narrowing, and pre-fix high-load Ey / alpha_peak singularity audit.
//   2. P11-G2 Baseline: Static relaxation length audit & 60/240/960 Hz multi-rate convergence.
//   3. P11-G3 Baseline: 5-GT3 visual-vs-physical camber splits & 3-zone Inner > Outer gradient.
//   4. P11-G4 Baseline: 60 s GT3 thermal + wear/grain/heat-cycle integrity, WHB >85 C wear
//      acceleration, and 960 Hz step CPU timing baseline.
//   5. P11-G5 Baseline: 7-tier wet-surface grip monotonicity & 3-table surface mu diff audit.
//   6. P11-G6 Baseline: 5-GT3 dry + wet WHB handling overshoot/Lat-G/FFB guardrails,
//      FForceLedger::Validate() 60/60 closure, and bit-exact SU7 EV hash 0xABADB4E0010E52CC.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics11BaselineGuardrailsTest,
    "UnrealTour.Physics.Physics11BaselineGuardrails",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics11BaselineGuardrailsTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;
    using namespace TourUltra;

    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS11_BASE %s"), *Line);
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
    // SECTION 1 (P11-G1 Baseline): MF6.2 Force Finiteness [1.5..8.5] kN,
    // Post-Peak Continuity (Zero Cliff Snap), Wet-Film Narrowing, & High-Load
    // Ey / alpha_peak Singularity Audit (All 5 GT3s x F/R x DHE & WHB)
    // =========================================================================
    {
        auto ScanLateralCurve = [](const TourTireMF62::FMF62Params& P, double LoadN,
            double SurfaceMuScale, double WetFilmBlend,
            double& OutTruePeakDeg, double& OutPeakFyN, double& OutEstPeakDeg,
            double& OutDrop2xPct, double& OutMaxStepDropPct, bool& bOutAllFinite, bool& bOutAllPos)
        {
            OutTruePeakDeg = 0.0;
            OutPeakFyN = 0.0;
            OutEstPeakDeg = 0.0;
            OutDrop2xPct = 0.0;
            OutMaxStepDropPct = 0.0;
            bOutAllFinite = true;
            bOutAllPos = true;

            // 0.1 deg resolution up to 70 deg reveals true unclamped pre-upgrade peaks (e.g. 992 29.4/42.9/61.4 deg).
            for (int32 Step = 1; Step <= 700; ++Step)
            {
                const double AlphaDeg = static_cast<double>(Step) * 0.1;
                TourTireMF62::FMF62Input In;
                In.LoadN = LoadN;
                In.SlipAngleRad = -FMath::DegreesToRadians(AlphaDeg); // right turn -> Fy > 0
                In.SlipRatio = 0.0;
                In.ForwardSpeedMps = 45.0;
                In.PressureKPa = P.NominalPressureKPa;
                In.SurfaceMuScale = SurfaceMuScale;
                In.WetFilmBlend = WetFilmBlend;
                const TourTireMF62::FMF62Output O = TourTireMF62::Evaluate(In, P);
                if (!FMath::IsFinite(O.FxN) || !FMath::IsFinite(O.FyN)
                    || !FMath::IsFinite(O.AlignTorqueNm) || !FMath::IsFinite(O.PneumaticTrailM))
                {
                    bOutAllFinite = false;
                }
                if (AlphaDeg <= 30.0 && !(O.FyN > 0.0))
                {
                    bOutAllPos = false;
                }
                if (O.FyN > OutPeakFyN)
                {
                    OutPeakFyN = O.FyN;
                    OutTruePeakDeg = AlphaDeg;
                    OutEstPeakDeg = FMath::RadiansToDegrees(O.EffectiveAlphaPeakRad);
                }
            }

            // Smoothness check across [0.25..30.0] deg in 0.25 deg increments (zero cliff snap).
            double PrevFy = 0.0;
            for (int32 Step = 1; Step <= 120; ++Step)
            {
                const double AlphaDeg = static_cast<double>(Step) * 0.25;
                TourTireMF62::FMF62Input In;
                In.LoadN = LoadN;
                In.SlipAngleRad = -FMath::DegreesToRadians(AlphaDeg);
                In.ForwardSpeedMps = 45.0;
                In.PressureKPa = P.NominalPressureKPa;
                In.SurfaceMuScale = SurfaceMuScale;
                In.WetFilmBlend = WetFilmBlend;
                const TourTireMF62::FMF62Output O = TourTireMF62::Evaluate(In, P);
                if (Step > 1 && OutPeakFyN > 1.0 && O.FyN < PrevFy)
                {
                    const double StepDropPct = 100.0 * (PrevFy - O.FyN) / OutPeakFyN;
                    OutMaxStepDropPct = FMath::Max(OutMaxStepDropPct, StepDropPct);
                }
                PrevFy = O.FyN;
            }

            // Post-peak drop at 2 * alpha_peak (clamped to 70 deg).
            const double Eval2xDeg = FMath::Min(70.0, 2.0 * OutTruePeakDeg);
            TourTireMF62::FMF62Input In2x;
            In2x.LoadN = LoadN;
            In2x.SlipAngleRad = -FMath::DegreesToRadians(Eval2xDeg);
            In2x.ForwardSpeedMps = 45.0;
            In2x.PressureKPa = P.NominalPressureKPa;
            In2x.SurfaceMuScale = SurfaceMuScale;
            In2x.WetFilmBlend = WetFilmBlend;
            const TourTireMF62::FMF62Output Out2x = TourTireMF62::Evaluate(In2x, P);
            OutDrop2xPct = (OutPeakFyN > 1.0)
                ? FMath::Max(0.0, 100.0 * (OutPeakFyN - Out2x.FyN) / OutPeakFyN)
                : 0.0;
        };

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            for (int32 AxleIdx = 0; AxleIdx < 2; ++AxleIdx)
            {
                const bool bFront = (AxleIdx == 0);
                const TCHAR* AxleLabel = bFront ? TEXT("F") : TEXT("R");

                for (int32 CompIdx = 0; CompIdx < 2; ++CompIdx)
                {
                    const bool bWetWhb = (CompIdx == 1);
                    const TCHAR* CompLabel = bWetWhb ? TEXT("WHB") : TEXT("DHE");
                    const TourTireMF62::FMF62Params P = bWetWhb
                        ? TourTireMF62::FMF62Params::ForGt3AxleWet(Id, bFront)
                        : TourTireMF62::FMF62Params::ForGt3Axle(Id, bFront);

                    const double LoadsN[6] = { 1500.0, P.NominalLoadN, 6000.0, 7500.0, 8000.0, 8500.0 };
                    bool bAllLoadsFinite = true;
                    bool bAllLoadsSmooth = true;
                    double MaxStepDropAnyLoad = 0.0;
                    double PeakDegAt1500 = 0.0;
                    double PeakDegAtNom = 0.0;
                    double PeakDegAt6000 = 0.0;

                    for (const double Fz : LoadsN)
                    {
                        const double Dfz = FMath::Clamp(
                            (Fz - P.NominalLoadN) / FMath::Max(100.0, P.NominalLoadN),
                            TourTireMF62::Constants::MinDfz, TourTireMF62::Constants::MaxDfz);
                        const double LinearEy = FMath::Clamp(
                            P.PEy1 + P.PEy2 * Dfz,
                            TourTireMF62::Constants::MinCurvatureE, TourTireMF62::Constants::MaxCurvatureE);

                        double TruePeakDeg = 0.0;
                        double PeakFyN = 0.0;
                        double EstPeakDeg = 0.0;
                        double Drop2xPct = 0.0;
                        double MaxStepDropPct = 0.0;
                        bool bFinite = true;
                        bool bPos = true;
                        ScanLateralCurve(P, Fz, 1.0, 0.0,
                            TruePeakDeg, PeakFyN, EstPeakDeg, Drop2xPct, MaxStepDropPct, bFinite, bPos);

                        // Also verify combined longitudinal + lateral finiteness across [-0.15, +0.15] slip ratio.
                        for (const double Kappa : { -0.15, 0.0, 0.15 })
                        {
                            TourTireMF62::FMF62Input CIn;
                            CIn.LoadN = Fz;
                            CIn.SlipRatio = Kappa;
                            CIn.SlipAngleRad = -FMath::DegreesToRadians(8.0);
                            CIn.ForwardSpeedMps = 45.0;
                            CIn.PressureKPa = P.NominalPressureKPa;
                            const TourTireMF62::FMF62Output COut = TourTireMF62::Evaluate(CIn, P);
                            if (!FMath::IsFinite(COut.FxN) || !FMath::IsFinite(COut.FyN)
                                || !FMath::IsFinite(COut.AlignTorqueNm) || !FMath::IsFinite(COut.SlipPowerW))
                            {
                                bFinite = false;
                            }
                            if (Kappa > 0.0 && !(COut.FxN > 0.0)) bFinite = false;
                            if (Kappa < 0.0 && !(COut.FxN < 0.0)) bFinite = false;
                        }

                        bAllLoadsFinite = bAllLoadsFinite && bFinite && bPos && (PeakFyN > 100.0);
                        bAllLoadsSmooth = bAllLoadsSmooth && (MaxStepDropPct < 5.0);
                        MaxStepDropAnyLoad = FMath::Max(MaxStepDropAnyLoad, MaxStepDropPct);

                        if (FMath::IsNearlyEqual(Fz, 1500.0, 1.0)) PeakDegAt1500 = TruePeakDeg;
                        if (FMath::IsNearlyEqual(Fz, P.NominalLoadN, 1.0)) PeakDegAtNom = TruePeakDeg;
                        if (FMath::IsNearlyEqual(Fz, 6000.0, 1.0)) PeakDegAt6000 = TruePeakDeg;

                        Print(FString::Printf(
                            TEXT("p11_mf62 car=%s axle=%s comp=%s fz0=%.0f pky1=%.2f pky2=%.2f pey2=%.2f load=%.0f dfz=%.3f linEy=%.3f truePeakDeg=%.2f estPeakDeg=%.2f peakFyN=%.1f drop2xPct=%.2f maxStepDropPct=%.3f"),
                            Entry.Id, AxleLabel, CompLabel, P.NominalLoadN, P.PKy1, P.PKy2, P.PEy2,
                            Fz, Dfz, LinearEy, TruePeakDeg, EstPeakDeg, PeakFyN, Drop2xPct, MaxStepDropPct));
                    }

                    // Measure 2*Fz0 pneumatic trail past peak (1.25 * truePeakDeg) for before-vs-after FFB audit.
                    double Peak2Fz0Deg = 0.0, PeakFy2Fz0 = 0.0, Est2Fz0 = 0.0, Drop2Fz0 = 0.0, Step2Fz0 = 0.0;
                    bool bFin2Fz0 = true, bPos2Fz0 = true;
                    ScanLateralCurve(P, 2.0 * P.NominalLoadN, 1.0, 0.0,
                        Peak2Fz0Deg, PeakFy2Fz0, Est2Fz0, Drop2Fz0, Step2Fz0, bFin2Fz0, bPos2Fz0);
                    TourTireMF62::FMF62Input TrailIn;
                    TrailIn.LoadN = 2.0 * P.NominalLoadN;
                    TrailIn.SlipAngleRad = -FMath::DegreesToRadians(1.25 * Peak2Fz0Deg);
                    TrailIn.ForwardSpeedMps = 45.0;
                    TrailIn.PressureKPa = P.NominalPressureKPa;
                    const TourTireMF62::FMF62Output TrailOut = TourTireMF62::Evaluate(TrailIn, P);
                    Print(FString::Printf(
                        TEXT("p11_mf62_trail2fz0 car=%s axle=%s comp=%s load2Fz0=%.0f peak2Fz0Deg=%.2f trailAt125PeakMm=%.2f"),
                        Entry.Id, AxleLabel, CompLabel, 2.0 * P.NominalLoadN, Peak2Fz0Deg, TrailOut.PneumaticTrailM * 1000.0));

                    TestTrue(FString::Printf(
                            TEXT("P11-G1 %s %s %s: finite Fx/Fy across [1.5..8.5] kN & smooth post-peak continuity (maxStepDrop=%.3f%% < 5%%)"),
                            Entry.Id, AxleLabel, CompLabel, MaxStepDropAnyLoad),
                        bAllLoadsFinite && bAllLoadsSmooth);

                    const double NomLowDeg = bWetWhb ? 7.5 : 5.8;
                    const double NomHighDeg = bWetWhb ? 11.2 : 8.0;
                    TestTrue(FString::Printf(
                            TEXT("P11-G1 %s %s %s: nominal Fz0 alpha_peak %.2f deg in [%.1f, %.1f]"),
                            Entry.Id, AxleLabel, CompLabel, PeakDegAtNom, NomLowDeg, NomHighDeg),
                        PeakDegAtNom >= NomLowDeg && PeakDegAtNom <= NomHighDeg);

                    if (Id == ETourVehicleId::HuracanGt3 && bFront && !bWetWhb)
                    {
                        const double LoadShiftDeg = PeakDegAt6000 - PeakDegAt1500;
                        TestTrue(FString::Printf(
                                TEXT("P11-G1 Huracan F DHE: 1500->6000 N alpha_peak migration +%.2f deg >= 2.5 deg"),
                                LoadShiftDeg),
                            LoadShiftDeg >= 2.5);

                        // Wet-film narrowing guardrail on DHE front slick at Fz0.
                        double WetPeakDeg = 0.0, WetFy = 0.0, WetEst = 0.0, WetDrop = 0.0, WetStep = 0.0;
                        bool bWetFin = true, bWetPos = true;
                        ScanLateralCurve(P, P.NominalLoadN, 0.78 / 1.58, 1.0,
                            WetPeakDeg, WetFy, WetEst, WetDrop, WetStep, bWetFin, bWetPos);
                        Print(FString::Printf(
                            TEXT("p11_mf62_wetfilm car=%s dryNomPeakDeg=%.2f wetFilmPeakDeg=%.2f estWetFilmDeg=%.2f"),
                            Entry.Id, PeakDegAtNom, WetPeakDeg, WetEst));
                        TestTrue(FString::Printf(
                                TEXT("P11-G1 Huracan F DHE wet-film narrowing: %.2f deg in [4.4, 5.8] & < dry %.2f"),
                                WetEst, PeakDegAtNom),
                            bWetFin && WetEst >= 4.4 && WetEst <= 5.8 && WetEst < PeakDegAtNom - 0.8);
                    }
                }
            }
        }
    }

    // =========================================================================
    // SECTION 2 (P11-G2 Baseline): Static Relaxation Length Audit &
    // 60 / 240 / 960 Hz Multi-Rate Step-Steer Stability Convergence
    // =========================================================================
    {
        const TourBrakeGrip::FCompoundSpec DheSpec = TourBrakeGrip::FCompoundSpec::PirelliDheGT3();
        const TourBrakeGrip::FCompoundSpec WhbSpec = TourBrakeGrip::FCompoundSpec::PirelliWhbGT3();
        const TourBrakeGrip::FCompoundSpec Ps4sSpec = TourBrakeGrip::FCompoundSpec::RoadPS4S();
        const TourTire::FParams CompatParams = TourTire::ProductionCompatParams();

        Print(FString::Printf(TEXT("p11_relax_spec comp=DHE relaxLatM=%.4f relaxLongM=%.4f"), DheSpec.RelaxLatM, DheSpec.RelaxLongM));
        Print(FString::Printf(TEXT("p11_relax_spec comp=WHB relaxLatM=%.4f relaxLongM=%.4f"), WhbSpec.RelaxLatM, WhbSpec.RelaxLongM));
        Print(FString::Printf(TEXT("p11_relax_spec comp=PS4S relaxLatM=%.4f relaxLongM=%.4f"), Ps4sSpec.RelaxLatM, Ps4sSpec.RelaxLongM));
        Print(FString::Printf(TEXT("p11_relax_spec comp=CompatDefault relaxLatM=%.4f relaxLongM=%.4f"), CompatParams.RelaxLatM, CompatParams.RelaxLongM));

        TestTrue(TEXT("P11-G2 relaxation specs positive, bounded, and WHB > DHE"),
            DheSpec.RelaxLatM > 0.10 && DheSpec.RelaxLatM < 0.60 &&
            WhbSpec.RelaxLatM > DheSpec.RelaxLatM &&
            DheSpec.RelaxLongM > 0.01 && WhbSpec.RelaxLongM > DheSpec.RelaxLongM);

        // Multi-rate step-steer convergence (60 Hz / 240 Hz / 960 Hz outer rates -> 960 Hz inner).
        const FVehicleEntry& HurEntry = GetVehicleSpec(ETourVehicleId::HuracanGt3);
        const FVehicleProfile HurProf = MakeProfile(HurEntry);
        const double Speed180 = 180.0 / 3.6;
        const int32 RatesHz[3] = { 60, 240, 960 };
        double SteadyYaws[3] = {};
        double PeakYaws[3] = {};
        double Overshoots[3] = {};

        for (int32 RIdx = 0; RIdx < 3; ++RIdx)
        {
            const int32 RateHz = RatesHz[RIdx];
            const double Dt = 1.0 / static_cast<double>(RateHz);
            const int32 Substeps = 960 / RateHz;
            const int32 TotalSteps = RateHz * 2 + RateHz / 2; // 2.50 s

            FVehicleState VS;
            VS.ApplyProfile(HurProf);
            InitRunningGear(VS, HurProf, Speed180);
            TourContact::FBody B = MakeGt3Body(HurEntry, HurProf, Speed180);
            FBattery Pack;

            double PeakYaw = 0.0;
            double SteadySum = 0.0;
            int32 SteadyCnt = 0;
            for (int32 K = 0; K < TotalSteps; ++K)
            {
                const double T = K * Dt;
                const double RampFrac = FMath::Clamp((T - 0.25) / 0.15, 0.0, 1.0);
                TourContact::FControls C;
                C.Pedal = FMath::Clamp(0.60 + (Speed180 - B.V.Size2D()) * 0.45, 0.0, 1.0);
                C.Steer = 1.1 * FMath::SmoothStep(0.0, 1.0, RampFrac);
                TourContact::FResult Res;
                TourContact::Solve(B, C, Pack, Dt, Substeps, FlatRoad, NoOpObserve, Res, &VS);
                B.Advance(Res.Force, Res.Torque, Dt);

                if (T >= 0.25)
                {
                    PeakYaw = FMath::Max(PeakYaw, B.W.Z);
                }
                if (T >= 1.90)
                {
                    SteadySum += B.W.Z;
                    ++SteadyCnt;
                }
            }
            SteadyYaws[RIdx] = SteadySum / FMath::Max(1, SteadyCnt);
            PeakYaws[RIdx] = PeakYaw;
            Overshoots[RIdx] = (SteadyYaws[RIdx] > 1.e-6)
                ? FMath::Max(0.0, 100.0 * (PeakYaw / SteadyYaws[RIdx] - 1.0))
                : 999.0;
        }

        double MaxSteadyErrPct = 0.0;
        double MaxPeakErrPct = 0.0;
        for (int32 RIdx = 0; RIdx < 3; ++RIdx)
        {
            const double SteadyErrPct = 100.0 * FMath::Abs(SteadyYaws[RIdx] - SteadyYaws[2]) / FMath::Max(1.e-6, SteadyYaws[2]);
            const double PeakErrPct = 100.0 * FMath::Abs(PeakYaws[RIdx] - PeakYaws[2]) / FMath::Max(1.e-6, PeakYaws[2]);
            MaxSteadyErrPct = FMath::Max(MaxSteadyErrPct, SteadyErrPct);
            MaxPeakErrPct = FMath::Max(MaxPeakErrPct, PeakErrPct);
            Print(FString::Printf(
                TEXT("p11_multirate rateHz=%d steadyYawDps=%.3f peakYawDps=%.3f overshootPct=%.2f steadyErrPct=%.3f peakErrPct=%.3f"),
                RatesHz[RIdx], FMath::RadiansToDegrees(SteadyYaws[RIdx]), FMath::RadiansToDegrees(PeakYaws[RIdx]),
                Overshoots[RIdx], SteadyErrPct, PeakErrPct));
        }

        TestTrue(FString::Printf(
                TEXT("P11-G2 multi-rate 60/240/960 Hz step-steer convergence (steadyErr=%.3f%% < 2%%, peakErr=%.3f%% < 2%%)"),
                MaxSteadyErrPct, MaxPeakErrPct),
            MaxSteadyErrPct < 2.0 && MaxPeakErrPct < 2.0 &&
            Overshoots[0] <= 18.0 && Overshoots[1] <= 18.0 && Overshoots[2] <= 18.0);
    }

    // =========================================================================
    // SECTION 3 (P11-G3 Baseline): 5-GT3 Visual-vs-Physical Camber Splits &
    // Straight-Line 3-Zone Inner > Outer Thermal Gradient
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const TourVehicle::FSuspensionSpec Susp = TourVehicle::FSuspensionSpec::ForVehicle(Id);
            const double VisF = Entry.StaticFrontCamberDeg;
            const double VisR = Entry.StaticRearCamberDeg;
            const double PhysF = FMath::RadiansToDegrees(Susp.StaticFrontCamberRad);
            const double PhysR = FMath::RadiansToDegrees(Susp.StaticRearCamberRad);
            const double SplitF = FMath::Abs(VisF - PhysF);
            const double SplitR = FMath::Abs(VisR - PhysR);

            Print(FString::Printf(
                TEXT("p11_camber car=%s visF=%.2f physF=%.2f splitF=%.2f visR=%.2f physR=%.2f splitR=%.2f"),
                Entry.Id, VisF, PhysF, SplitF, VisR, PhysR, SplitR));

            TestTrue(FString::Printf(
                    TEXT("P11-G3 %s visual & physical cambers negative and within FIA GT3 envelope [-4.5, -1.0] deg"),
                    Entry.Id),
                VisF <= -1.0 && VisF >= -4.5 &&
                VisR <= -1.0 && VisR >= -4.5 &&
                PhysF <= -1.0 && PhysF >= -4.5 &&
                PhysR <= -1.0 && PhysR >= -4.5);

            // Straight-line 30 s 3-zone thermal test with physical front negative camber -> Inner > Outer.
            const TourTireMF62::FThermal3ZoneParams ThP;
            TourTireMF62::FThermal3ZoneState ThS;
            ThS.Init(75.0, 65.0, ThP);
            TourTireMF62::FThermal3ZoneInput ThIn;
            ThIn.SlipPowerW = 2500.0;
            ThIn.RollingPowerW = 1200.0;
            ThIn.ForwardSpeedMps = 60.0;
            ThIn.InwardCamberRad = -Susp.StaticFrontCamberRad; // positive inward lean heats Inner rib
            ThIn.BrakeRotorTempC = 180.0;
            ThIn.LateralLoadShift = 0.0;
            for (int32 Step = 0; Step < 300; ++Step)
            {
                TourTireMF62::StepThermal3Zone(ThS, ThIn, ThP, 0.1);
            }
            const double DeltaIO = ThS.TreadC[0] - ThS.TreadC[2];
            Print(FString::Printf(
                TEXT("p11_camber_therm car=%s physFrontDeg=%.2f innerC=%.2f midC=%.2f outerC=%.2f deltaIO=%.2f"),
                Entry.Id, PhysF, ThS.TreadC[0], ThS.TreadC[1], ThS.TreadC[2], DeltaIO));

            TestTrue(FString::Printf(
                    TEXT("P11-G3 %s straight-line 3-zone thermal Inner(%.2f C) > Outer(%.2f C) under negative camber"),
                    Entry.Id, ThS.TreadC[0], ThS.TreadC[2]),
                DeltaIO > 0.5 && FMath::IsFinite(ThS.TreadC[0]) && FMath::IsFinite(ThS.TreadC[2]));
        }
    }

    // =========================================================================
    // SECTION 4 (P11-G4 Baseline): 60 s GT3 960 Hz Thermal + Wear/Grain/
    // Heat-Cycle Integrity, WHB Dry-Line >85 C 2.5x Wear, & Step CPU Timing
    // =========================================================================
    {
        const FVehicleEntry& HurEntry = GetVehicleSpec(ETourVehicleId::HuracanGt3);
        const FVehicleProfile HurProf = MakeProfile(HurEntry);

        auto RunHighSlipStint = [&](bool bWhb, double WaterDepthMm, double StartTempC, double SlipAngleRad,
            int32 Steps, double Dt,
            double& OutMeanTreadC, double& OutCarcassC, double& OutPressKPa,
            double& OutWear, double& OutGrain, int32& OutHeatCycles, double& OutSlipMJ,
            double& OutLastWearScale, double& OutUsPerStep)
        {
            FVehicleState VS;
            VS.ApplyProfile(HurProf);
            if (bWhb)
            {
                TourSettings::ApplyTireCompound(ETourTireCompound::Wet, VS, true);
            }
            for (int32 W = 0; W < 4; ++W)
            {
                VS.Thermal3Zone[W].Init(StartTempC, StartTempC - 5.0, VS.Thermal3ZoneParams);
                VS.Tire[W].TreadC = StartTempC;
                VS.Tire[W].CarcassC = StartTempC;
                VS.Tire[W].GasRimC = StartTempC - 5.0;
                VS.Tire[W].bWasHot = (StartTempC >= VS.Params.WindowLowC);
            }
            InitRunningGear(VS, HurProf, 48.0);
            FBattery Pack;

            FContact C[4];
            for (int32 W = 0; W < 4; ++W)
            {
                C[W].LoadN = (W < 2) ? 3600.0 : 4200.0;
                C[W].SpeedMps = 48.0;
                C[W].SlipAngleRad = SlipAngleRad;
                C[W].Asphalt = true;
                C[W].GripScale = 1.0;
                C[W].SurfaceKind = 0;
                C[W].Wetness = (WaterDepthMm > 0.01) ? 1.0 : 0.0;
                C[W].WaterDepthMm = WaterDepthMm;
            }

            const double T0 = FPlatformTime::Seconds();
            for (int32 K = 0; K < Steps; ++K)
            {
                TourUltra::Step(C, 48.0, 0.35, 0.0, Pack, &VS, Dt);
            }
            const double ElapsedS = FPlatformTime::Seconds() - T0;

            OutMeanTreadC = VS.Thermal3Zone[0].MeanTreadC();
            OutCarcassC = VS.Thermal3Zone[0].CarcassC;
            OutPressKPa = VS.Thermal3Zone[0].PressureKPa;
            OutWear = VS.Tire[0].Wear;
            OutGrain = VS.Tire[0].Grain;
            OutHeatCycles = VS.Tire[0].HeatCycles;
            OutSlipMJ = VS.Tire[0].AccumulatedSlipEnergyJ * 1.e-6;
            OutLastWearScale = VS.Tire[0].LastWearScale;
            OutUsPerStep = (ElapsedS * 1.e6) / FMath::Max(1, Steps);
        };

        // 60 s continuous high-slip stint at 960 Hz (57,600 steps) for DHE dry slick
        // (starts cold at 55 C so it builds cold graining and crosses WindowLowC = 75 C for heatCycles >= 1).
        constexpr int32 Steps60s960Hz = 60 * 960;
        constexpr double Dt960 = 1.0 / 960.0;
        double DheTreadC = 0.0, DheCarcassC = 0.0, DhePress = 0.0, DheWear = 0.0, DheGrain = 0.0, DheSlipMJ = 0.0, DheWearScale = 1.0, DheUs = 0.0;
        int32 DheCycles = 0;
        RunHighSlipStint(false, 0.0, 55.0, -0.115, Steps60s960Hz, Dt960,
            DheTreadC, DheCarcassC, DhePress, DheWear, DheGrain, DheCycles, DheSlipMJ, DheWearScale, DheUs);

        Print(FString::Printf(
            TEXT("p11_thermal_wear mode=DHE_Dry60s meanTreadC=%.2f carcassC=%.2f pressKPa=%.2f wear=%.6f grain=%.6f heatCycles=%d slipMJ=%.3f wearScale=%.4f usPerStep=%.3f"),
            DheTreadC, DheCarcassC, DhePress, DheWear, DheGrain, DheCycles, DheSlipMJ, DheWearScale, DheUs));

        // 60 s WHB dry-line overheat (>85 C) vs 60 s WHB wet-cooled (1.0 mm water, stays < 80 C) at 960 Hz.
        double WhbDryTreadC = 0.0, WhbDryCarcassC = 0.0, WhbDryPress = 0.0, WhbDryWear = 0.0, WhbDryGrain = 0.0, WhbDrySlipMJ = 0.0, WhbDryWearScale = 1.0, WhbDryUs = 0.0;
        int32 WhbDryCycles = 0;
        RunHighSlipStint(true, 0.0, 86.0, -0.058, Steps60s960Hz, Dt960,
            WhbDryTreadC, WhbDryCarcassC, WhbDryPress, WhbDryWear, WhbDryGrain, WhbDryCycles, WhbDrySlipMJ, WhbDryWearScale, WhbDryUs);

        double WhbWetTreadC = 0.0, WhbWetCarcassC = 0.0, WhbWetPress = 0.0, WhbWetWear = 0.0, WhbWetGrain = 0.0, WhbWetSlipMJ = 0.0, WhbWetWearScale = 1.0, WhbWetUs = 0.0;
        int32 WhbWetCycles = 0;
        RunHighSlipStint(true, 1.0, 58.0, -0.058, Steps60s960Hz, Dt960,
            WhbWetTreadC, WhbWetCarcassC, WhbWetPress, WhbWetWear, WhbWetGrain, WhbWetCycles, WhbWetSlipMJ, WhbWetWearScale, WhbWetUs);

        const double WhbWearPerMJDry = WhbDryWear / FMath::Max(1.e-6, WhbDrySlipMJ);
        const double WhbWearPerMJWet = WhbWetWear / FMath::Max(1.e-6, WhbWetSlipMJ);
        const double WhbOverheatRatio = WhbWearPerMJDry / FMath::Max(1.e-9, WhbWearPerMJWet);

        Print(FString::Printf(
            TEXT("p11_thermal_wear mode=WHB_DryLine60s meanTreadC=%.2f carcassC=%.2f pressKPa=%.2f wear=%.6f grain=%.6f heatCycles=%d slipMJ=%.3f wearScale=%.4f usPerStep=%.3f"),
            WhbDryTreadC, WhbDryCarcassC, WhbDryPress, WhbDryWear, WhbDryGrain, WhbDryCycles, WhbDrySlipMJ, WhbDryWearScale, WhbDryUs));
        Print(FString::Printf(
            TEXT("p11_thermal_wear mode=WHB_Wet1mm60s meanTreadC=%.2f carcassC=%.2f pressKPa=%.2f wear=%.6f grain=%.6f heatCycles=%d slipMJ=%.3f wearScale=%.4f usPerStep=%.3f overheatWearRatio=%.3f"),
            WhbWetTreadC, WhbWetCarcassC, WhbWetPress, WhbWetWear, WhbWetGrain, WhbWetCycles, WhbWetSlipMJ, WhbWetWearScale, WhbWetUs, WhbOverheatRatio));

        TestTrue(FString::Printf(
                TEXT("P11-G4 DHE 60s 960Hz: finite thermal (%.1f C, %.1f kPa), wear %.5f > 0, heatCycles %d >= 1, slip %.2f MJ > 0"),
                DheTreadC, DhePress, DheWear, DheCycles, DheSlipMJ),
            FMath::IsFinite(DheTreadC) && DheTreadC > 60.0 && DheTreadC < 220.0 &&
            FMath::IsFinite(DhePress) && DhePress > TourTireMF62::Constants::Gt3ColdPressureKPa &&
            DheWear > 0.001 && DheSlipMJ > 0.5 && DheCycles >= 1 &&
            DheWearScale <= 1.0 && DheWearScale >= 0.40);

        TestTrue(FString::Printf(
                TEXT("P11-G4 WHB dry-line overheat (%.1f C > 85 C) accelerates wear/MJ by %.2fx (> 1.8x) vs wet (%.1f C)"),
                WhbDryTreadC, WhbOverheatRatio, WhbWetTreadC),
            WhbDryTreadC > 85.0 && WhbWetTreadC < 80.0 &&
            WhbOverheatRatio > 1.8 && WhbOverheatRatio < 2.8);
    }

    // =========================================================================
    // SECTION 5 (P11-G5 Baseline): Wet-Surface 7-Tier Grip Monotonicity &
    // 3-Table Surface Friction Diff Audit (TourTire vs TourSurface vs TourBrakeSurface)
    // =========================================================================
    {
        auto CheckWetHierarchy = [&](const TCHAR* Name, const TourBrakeGrip::FCompoundSpec& Spec)
        {
            TourTire::FParams P;
            TourBrakeGrip::ApplyCompound(Spec, P);
            const double DryAsph     = TourTire::SurfaceMu(TourTire::ESurface::DryAsphalt,  0.0, P);
            const double DryRubbered = DryAsph * TourWetPhysics::RubberLineWetFactor(1.0, 0.0);
            const double WetOffline  = TourTire::SurfaceMu(TourTire::ESurface::DryAsphalt,  1.0, P);
            const double WetRubbered = WetOffline * TourWetPhysics::RubberLineWetFactor(1.0, 0.50);
            const double WetRunoff   = TourTire::SurfaceMu(TourTire::ESurface::PavedRunoff, 1.0, P);
            const double WetKerb     = TourTire::SurfaceMu(TourTire::ESurface::Kerb,        1.0, P);
            const double WetPaint    = TourTire::SurfaceMu(TourTire::ESurface::PaintedLine, 1.0, P);
            const double WetGravel   = TourTire::SurfaceMu(TourTire::ESurface::Gravel,      1.0, P);
            const double WetGrass    = TourTire::SurfaceMu(TourTire::ESurface::Grass,       1.0, P);

            Print(FString::Printf(
                TEXT("p11_wet_hierarchy comp=%s dry=%.4f dryRub=%.4f wetOff=%.4f wetRub=%.4f wetRunoff=%.4f wetKerb=%.4f wetPaint=%.4f wetGravel=%.4f wetGrass=%.4f"),
                Name, DryAsph, DryRubbered, WetOffline, WetRubbered, WetRunoff, WetKerb, WetPaint, WetGravel, WetGrass));

            TestTrue(FString::Printf(
                    TEXT("P11-G5 (%s) 7-tier wet grip monotonicity: offline(%.3f)>rubber(%.3f)>runoff(%.3f)>kerb(%.3f)>paint(%.3f)>gravel(%.3f)>grass(%.3f)"),
                    Name, WetOffline, WetRubbered, WetRunoff, WetKerb, WetPaint, WetGravel, WetGrass),
                WetOffline > WetRubbered &&
                WetRubbered > WetRunoff &&
                WetRunoff > WetKerb &&
                WetKerb > WetPaint &&
                WetPaint > WetGravel &&
                WetGravel > WetGrass &&
                DryRubbered > DryAsph);
        };

        CheckWetHierarchy(TEXT("SU7-PS4S"), TourBrakeGrip::FCompoundSpec::RoadPS4S());
        CheckWetHierarchy(TEXT("GT3-DHE"),  TourBrakeGrip::FCompoundSpec::PirelliDheGT3());
        CheckWetHierarchy(TEXT("GT3-WHB"),  TourBrakeGrip::FCompoundSpec::PirelliWhbGT3());

        // 3-table surface mu diff audit (TourTire vs TourSurface vs TourBrakeSurface scaled by 1.22 dry base).
        const TourTire::FParams TireP = TourTire::ProductionCompatParams();
        struct FSurfaceTripleRow
        {
            const TCHAR* Name;
            TourTire::ESurface TireSurf;
            TourSurface::ESurface EnvSurf;
            TourBrakeSurface::EBrakeSurface BrakeSurf;
            bool bHasEnvAndBrake;
        };
        const FSurfaceTripleRow Rows[7] = {
            { TEXT("DryAsphalt"),  TourTire::ESurface::DryAsphalt,  TourSurface::ESurface::Asphalt,    TourBrakeSurface::EBrakeSurface::DryAsphalt, true  },
            { TEXT("WetAsphalt"),  TourTire::ESurface::WetAsphalt,  TourSurface::ESurface::WetAsphalt, TourBrakeSurface::EBrakeSurface::WetAsphalt, true  },
            { TEXT("Kerb"),        TourTire::ESurface::Kerb,        TourSurface::ESurface::Kerb,       TourBrakeSurface::EBrakeSurface::Kerb,       true  },
            { TEXT("PaintedLine"), TourTire::ESurface::PaintedLine, TourSurface::ESurface::Painted,    TourBrakeSurface::EBrakeSurface::Painted,    true  },
            { TEXT("Gravel"),      TourTire::ESurface::Gravel,      TourSurface::ESurface::Gravel,     TourBrakeSurface::EBrakeSurface::Gravel,     true  },
            { TEXT("Grass"),       TourTire::ESurface::Grass,       TourSurface::ESurface::Grass,      TourBrakeSurface::EBrakeSurface::Grass,      true  },
            { TEXT("PavedRunoff"), TourTire::ESurface::PavedRunoff, TourSurface::ESurface::Asphalt,    TourBrakeSurface::EBrakeSurface::DryAsphalt, false },
        };

        const double DryRef = TireP.DryMu; // 1.22
        for (const FSurfaceTripleRow& Row : Rows)
        {
            const double TireDry = TourTire::SurfaceMu(Row.TireSurf, 0.0, TireP);
            const double TireWet = TourTire::SurfaceMu(Row.TireSurf, 1.0, TireP);
            const double TireRet = TireWet / FMath::Max(1.e-6, TireDry);

            const double SurfDry = Row.bHasEnvAndBrake ? TourSurface::Lookup(Row.EnvSurf, 0.0).Mu : -1.0;
            const double SurfWet = Row.bHasEnvAndBrake ? TourSurface::Lookup(Row.EnvSurf, 1.0).Mu : -1.0;
            const double SurfRet = Row.bHasEnvAndBrake ? (SurfWet / FMath::Max(1.e-6, SurfDry)) : -1.0;

            bool bHydroDry = false, bHydroWet = false;
            const double BrakeDry = Row.bHasEnvAndBrake
                ? (TourBrakeSurface::SurfaceMuFor(Row.BrakeSurf, 0.0, 20.0, bHydroDry) * DryRef)
                : -1.0;
            const double BrakeWet = Row.bHasEnvAndBrake
                ? (TourBrakeSurface::SurfaceMuFor(Row.BrakeSurf, 1.0, 20.0, bHydroWet) * DryRef)
                : -1.0;
            const double BrakeRet = Row.bHasEnvAndBrake ? (BrakeWet / FMath::Max(1.e-6, BrakeDry)) : -1.0;
            const double BrakeTableDerate = Row.bHasEnvAndBrake
                ? TourBrakeSurface::Lookup(Row.BrakeSurf).WetnessDerate
                : -1.0;

            Print(FString::Printf(
                TEXT("p11_surface_3table surf=%s tireDry=%.4f tireWet=%.4f tireRet=%.4f surfDry=%.4f surfWet=%.4f surfRet=%.4f brakeDry=%.4f brakeWet=%.4f brakeRet=%.4f brakeDerate=%.4f"),
                Row.Name, TireDry, TireWet, TireRet, SurfDry, SurfWet, SurfRet, BrakeDry, BrakeWet, BrakeRet, BrakeTableDerate));

            TestTrue(FString::Printf(TEXT("P11-G5 3-table %s finite & positive"), Row.Name),
                FMath::IsFinite(TireDry) && TireDry > 0.0 && FMath::IsFinite(TireWet) && TireWet > 0.0 &&
                (!Row.bHasEnvAndBrake || (SurfDry > 0.0 && SurfWet > 0.0 && BrakeDry > 0.0 && BrakeWet > 0.0)));
        }
    }

    // =========================================================================
    // SECTION 6 (P11-G6 Baseline): 5-GT3 Dry & Wet WHB Handling/Cornering/FFB
    // Guardrails, FForceLedger 60/60 Closure, & SU7 EV Hash 0xABADB4E0010E52CC
    // =========================================================================
    {
        static constexpr double MaxYawOvershootPct = 18.0;
        static constexpr double MaxSettlingTimeS = 0.85;
        static constexpr double MaxSideslipDeg = 12.0;

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);

            // --- 6A: Dry DHE 180 km/h Step-Steer & 140 km/h Steady Cornering ---
            double DryOvershootPct = 0.0;
            double DrySettleS = 0.0;
            double DryMaxSlipDeg = 0.0;
            double DrySteadyLatG = 0.0;
            {
                const double SpeedMps = 180.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                InitRunningGear(VS, Prof, SpeedMps);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, SpeedMps);
                FBattery Pack;

                constexpr int32 TotalFrames = 150;
                TArray<double> YawHist;
                YawHist.Reserve(TotalFrames);
                double PeakYaw = 0.0;
                double SteadySum = 0.0;
                int32 SteadyCnt = 0;

                for (int32 K = 0; K < TotalFrames; ++K)
                {
                    const double T = K * Dt60;
                    const double RampFrac = FMath::Clamp((T - 0.25) / 0.15, 0.0, 1.0);
                    TourContact::FControls C;
                    C.Pedal = FMath::Clamp(0.60 + (SpeedMps - B.V.Size2D()) * 0.45, 0.0, 1.0);
                    C.Steer = 1.1 * FMath::SmoothStep(0.0, 1.0, RampFrac);
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);

                    YawHist.Add(B.W.Z);
                    const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                        FMath::Atan2(B.V | B.R.GetRightVector(), FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                    DryMaxSlipDeg = FMath::Max(DryMaxSlipDeg, SlipDeg);
                    if (T >= 0.25) PeakYaw = FMath::Max(PeakYaw, B.W.Z);
                    if (T >= 1.90) { SteadySum += B.W.Z; ++SteadyCnt; }
                }

                const double SteadyYaw = SteadySum / FMath::Max(1, SteadyCnt);
                DryOvershootPct = (SteadyYaw > 1.e-6) ? FMath::Max(0.0, 100.0 * (PeakYaw / SteadyYaw - 1.0)) : 999.0;
                const double Band = FMath::Max(0.05 * FMath::Abs(SteadyYaw), 0.015);
                const int32 StartK = FMath::RoundToInt32(0.25 / Dt60);
                int32 LastOut = StartK;
                for (int32 K = StartK; K < YawHist.Num(); ++K)
                {
                    if (FMath::Abs(YawHist[K] - SteadyYaw) > Band) LastOut = K;
                }
                DrySettleS = FMath::Max(0.0, (LastOut + 1) * Dt60 - 0.25);
            }

            {
                const double CornerMps = 140.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                InitRunningGear(VS, Prof, CornerMps);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, CornerMps);
                FBattery Pack;

                double LatSum = 0.0;
                int32 LatCnt = 0;
                for (int32 K = 0; K < 210; ++K)
                {
                    const double T = K * Dt60;
                    TourContact::FControls C;
                    C.Steer = 4.5;
                    C.Pedal = FMath::Clamp(0.45 + (CornerMps - B.V.Size2D()) * 0.14, 0.0, 1.0);
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    if (T >= 2.50)
                    {
                        LatSum += FMath::Abs((B.W ^ B.V) | B.R.GetRightVector()) / 9.81;
                        ++LatCnt;
                    }
                }
                DrySteadyLatG = LatSum / FMath::Max(1, LatCnt);
            }

            // --- 6B: Wet WHB 140 km/h Step-Steer & 120 km/h Steady Cornering (0.50 mm wet film) ---
            double WetOvershootPct = 0.0;
            double WetSettleS = 0.0;
            double WetMaxSlipDeg = 0.0;
            double WetSteadyLatG = 0.0;
            {
                const double SpeedMps = 140.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                TourSettings::ApplyTireCompound(ETourTireCompound::Wet, VS, true);
                InitRunningGear(VS, Prof, SpeedMps);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, SpeedMps);
                FBattery Pack;

                constexpr int32 TotalFrames = 150;
                TArray<double> YawHist;
                YawHist.Reserve(TotalFrames);
                double PeakYaw = 0.0;
                double SteadySum = 0.0;
                int32 SteadyCnt = 0;

                for (int32 K = 0; K < TotalFrames; ++K)
                {
                    const double T = K * Dt60;
                    const double RampFrac = FMath::Clamp((T - 0.25) / 0.15, 0.0, 1.0);
                    for (int32 W = 0; W < 4; ++W)
                    {
                        VS.BrakeSurfaceState.LiveSubstepWet[W].bValid = true;
                        VS.BrakeSurfaceState.LiveSubstepWet[W].SurfaceWetness = 1.0;
                        VS.BrakeSurfaceState.LiveSubstepWet[W].WaterDepthMm = 0.50;
                        VS.BrakeSurfaceState.LiveSubstepWet[W].RubberDensity = 0.0;
                        VS.BrakeSurfaceState.LiveSubstepWet[W].PaintFraction = 0.0;
                    }
                    TourContact::FControls C;
                    C.Wetness = 1.0;
                    C.Pedal = FMath::Clamp(0.55 + (SpeedMps - B.V.Size2D()) * 0.40, 0.0, 1.0);
                    C.Steer = 1.1 * FMath::SmoothStep(0.0, 1.0, RampFrac);
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);

                    YawHist.Add(B.W.Z);
                    const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                        FMath::Atan2(B.V | B.R.GetRightVector(), FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                    WetMaxSlipDeg = FMath::Max(WetMaxSlipDeg, SlipDeg);
                    if (T >= 0.25) PeakYaw = FMath::Max(PeakYaw, B.W.Z);
                    if (T >= 1.90) { SteadySum += B.W.Z; ++SteadyCnt; }
                }

                const double SteadyYaw = SteadySum / FMath::Max(1, SteadyCnt);
                WetOvershootPct = (SteadyYaw > 1.e-6) ? FMath::Max(0.0, 100.0 * (PeakYaw / SteadyYaw - 1.0)) : 999.0;
                const double Band = FMath::Max(0.05 * FMath::Abs(SteadyYaw), 0.015);
                const int32 StartK = FMath::RoundToInt32(0.25 / Dt60);
                int32 LastOut = StartK;
                for (int32 K = StartK; K < YawHist.Num(); ++K)
                {
                    if (FMath::Abs(YawHist[K] - SteadyYaw) > Band) LastOut = K;
                }
                WetSettleS = FMath::Max(0.0, (LastOut + 1) * Dt60 - 0.25);
            }

            {
                const double CornerMps = 120.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                TourSettings::ApplyTireCompound(ETourTireCompound::Wet, VS, true);
                InitRunningGear(VS, Prof, CornerMps);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, CornerMps);
                FBattery Pack;

                double LatSum = 0.0;
                int32 LatCnt = 0;
                for (int32 K = 0; K < 210; ++K)
                {
                    const double T = K * Dt60;
                    for (int32 W = 0; W < 4; ++W)
                    {
                        VS.BrakeSurfaceState.LiveSubstepWet[W].bValid = true;
                        VS.BrakeSurfaceState.LiveSubstepWet[W].SurfaceWetness = 1.0;
                        VS.BrakeSurfaceState.LiveSubstepWet[W].WaterDepthMm = 0.50;
                        VS.BrakeSurfaceState.LiveSubstepWet[W].RubberDensity = 0.0;
                        VS.BrakeSurfaceState.LiveSubstepWet[W].PaintFraction = 0.0;
                    }
                    TourContact::FControls C;
                    C.Wetness = 1.0;
                    C.Steer = 4.5;
                    C.Pedal = FMath::Clamp(0.45 + (CornerMps - B.V.Size2D()) * 0.14, 0.0, 1.0);
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    if (T >= 2.50)
                    {
                        LatSum += FMath::Abs((B.W ^ B.V) | B.R.GetRightVector()) / 9.81;
                        ++LatCnt;
                    }
                }
                WetSteadyLatG = LatSum / FMath::Max(1, LatCnt);
            }

            // --- 6C: Steering FFB Baseline at 1.35 * Fz0 (Guardrail) & 2.0 * Fz0 (High-Load Audit) ---
            const TourTireMF62::FMF62Params FrontTire = TourTireMF62::FMF62Params::ForGt3Axle(Id, true);
            const auto& SuspLut = TourContact::GetSuspensionLutForVehicle(Id);
            TourSteering::FSteerGeometry Geo;
            Geo.WheelbaseM = Prof.WheelbaseM;
            Geo.TrackM = Prof.TrackM;
            Geo.SteeringRatio = Entry.SteeringRatio;
            Geo.MechanicalTrailM = 0.5 * (SuspLut.TrailM[0] + SuspLut.TrailM[1]);
            Geo.ScrubRadiusM = 0.5 * (SuspLut.ScrubRadiusM[0] + SuspLut.ScrubRadiusM[1]);
            const TourSteering::FEpsParams Eps;

            auto EvalFfbSweep = [&](double LoadScale, double& OutAlphaFy, double& OutAlphaFfb,
                double& OutPeakFfb, double& OutDropPct, int32& OutReversals)
            {
                const double LoadN = FrontTire.NominalLoadN * LoadScale;
                double PeakFy = 0.0;
                OutAlphaFy = 0.0;
                OutPeakFfb = 0.0;
                OutAlphaFfb = 0.0;
                OutReversals = 0;

                constexpr int32 NumSteps = 80; // 0..20 deg
                TArray<double> FfbCurve;
                FfbCurve.Reserve(NumSteps + 1);
                for (int32 S = 0; S <= NumSteps; ++S)
                {
                    const double AlphaDeg = S * 0.25;
                    TourTireMF62::FMF62Input Tin;
                    Tin.LoadN = LoadN;
                    Tin.SlipAngleRad = -FMath::DegreesToRadians(AlphaDeg);
                    Tin.ForwardSpeedMps = 45.0;
                    const TourTireMF62::FMF62Output Tout = TourTireMF62::Evaluate(Tin, FrontTire);

                    TourSteering::FAxleSteerForces Axle;
                    Axle.LeftFyN = Tout.FyN;
                    Axle.RightFyN = Tout.FyN;
                    Axle.LeftAlignTorqueNm = Tout.AlignTorqueNm;
                    Axle.RightAlignTorqueNm = Tout.AlignTorqueNm;
                    Axle.MeanSlipAngleRad = Tin.SlipAngleRad;
                    const TourSteering::FSteerFeedback Fb = TourSteering::FeedbackFromFrontAxle(Axle, Geo, 45.0, Eps);

                    FfbCurve.Add(Fb.SteeringWheelTorqueNm);
                    if (Tout.FyN > PeakFy) { PeakFy = Tout.FyN; OutAlphaFy = AlphaDeg; }
                    if (Fb.SteeringWheelTorqueNm > OutPeakFfb) { OutPeakFfb = Fb.SteeringWheelTorqueNm; OutAlphaFfb = AlphaDeg; }
                }

                const int32 PeakFfbIdx = FMath::RoundToInt32(OutAlphaFfb / 0.25);
                const int32 EndIdx = FMath::Min(NumSteps, FMath::RoundToInt32((OutAlphaFy + 3.0) / 0.25));
                double Prev = FfbCurve[PeakFfbIdx];
                for (int32 Idx = PeakFfbIdx + 1; Idx <= EndIdx; ++Idx)
                {
                    if (FfbCurve[Idx] > Prev + 1.e-4) ++OutReversals;
                    Prev = FfbCurve[Idx];
                }
                OutDropPct = 100.0 * (OutPeakFfb - FfbCurve[EndIdx]) / FMath::Max(1.e-6, OutPeakFfb);
            };

            double NomAlphaFy = 0.0, NomAlphaFfb = 0.0, NomPeakFfb = 0.0, NomDropPct = 0.0;
            int32 NomRev = 0;
            EvalFfbSweep(1.35, NomAlphaFy, NomAlphaFfb, NomPeakFfb, NomDropPct, NomRev);

            double HiAlphaFy = 0.0, HiAlphaFfb = 0.0, HiPeakFfb = 0.0, HiDropPct = 0.0;
            int32 HiRev = 0;
            EvalFfbSweep(2.00, HiAlphaFy, HiAlphaFfb, HiPeakFfb, HiDropPct, HiRev);

            Print(FString::Printf(
                TEXT("p11_handling car=%s dryOv=%.2f%% drySet=%.3fs drySlip=%.2fdeg dryLatG=%.4f wetOv=%.2f%% wetSet=%.3fs wetSlip=%.2fdeg wetLatG=%.4f ffbNom[fy=%.2f ffb=%.2f lead=%.2f pk=%.2f drop=%.1f%% rev=%d] ffbHi[fy=%.2f ffb=%.2f lead=%.2f pk=%.2f drop=%.1f%%]"),
                Entry.Id, DryOvershootPct, DrySettleS, DryMaxSlipDeg, DrySteadyLatG,
                WetOvershootPct, WetSettleS, WetMaxSlipDeg, WetSteadyLatG,
                NomAlphaFy, NomAlphaFfb, NomAlphaFy - NomAlphaFfb, NomPeakFfb, NomDropPct, NomRev,
                HiAlphaFy, HiAlphaFfb, HiAlphaFy - HiAlphaFfb, HiPeakFfb, HiDropPct));

            TestTrue(FString::Printf(
                    TEXT("P11-G6 Dry %s: overshoot %.2f%% <= 18%%, settle %.3fs < 0.85s, slip %.2fdeg < 12deg, latG %.3fg in [1.30, 1.90]"),
                    Entry.Id, DryOvershootPct, DrySettleS, DryMaxSlipDeg, DrySteadyLatG),
                DryOvershootPct <= MaxYawOvershootPct &&
                DrySettleS < MaxSettlingTimeS &&
                DryMaxSlipDeg < MaxSideslipDeg &&
                DrySteadyLatG >= 1.30 && DrySteadyLatG <= 1.90);

            TestTrue(FString::Printf(
                    TEXT("P11-G6 Wet WHB %s: overshoot %.2f%% <= 18%%, settle %.3fs < 0.85s, slip %.2fdeg < 12deg, wetLatG %.3fg < dryLatG %.3fg"),
                    Entry.Id, WetOvershootPct, WetSettleS, WetMaxSlipDeg, WetSteadyLatG, DrySteadyLatG),
                WetOvershootPct <= MaxYawOvershootPct &&
                WetSettleS < MaxSettlingTimeS &&
                WetMaxSlipDeg < MaxSideslipDeg &&
                WetSteadyLatG >= 0.85 && WetSteadyLatG < DrySteadyLatG);

            TestTrue(FString::Printf(
                    TEXT("P11-G6 FFB %s: peak leads Fy by %.2f deg (>= 0.5), lightens %.1f%% (>= 15%%), 0 reversals"),
                    Entry.Id, NomAlphaFy - NomAlphaFfb, NomDropPct),
                (NomAlphaFy - NomAlphaFfb) >= 0.50 &&
                NomPeakFfb > 2.5 &&
                NomDropPct >= 15.0 &&
                NomRev == 0);
        }

        // --- 6D: FForceLedger::Validate() 60/60 Closure (All 6 Cars x 10 Regimes) ---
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
            TestEqual(FString::Printf(TEXT("P11-G6 Ledger %s exact 10/10 closure"), Entry.Id), CarPassed, 10);
        }
        TestEqual(TEXT("P11-G6 FForceLedger::Validate() 60/60 closure across all 6 vehicles"), LedgerPassed, 60);

        // --- 6E: Bit-Exact Xiaomi SU7 Ultra EV Hash Lock (0xABADB4E0010E52CC) ---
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
                TEXT("p11_su7_lock hash=0x%016llX expected=0x%016llX ledger=%d/%d"),
                static_cast<unsigned long long>(Su7HashA),
                static_cast<unsigned long long>(ExpectedSu7EvTelemetryHash),
                LedgerPassed, LedgerTotal));

            TestEqual(TEXT("P11-G6 SU7 EV telemetry hash is 100% deterministic"), Su7HashA, Su7HashB);
            TestEqual(TEXT("P11-G6 SU7 EV telemetry hash matches locked 0xABADB4E0010E52CC (0 ULP drift)"),
                Su7HashA, ExpectedSu7EvTelemetryHash);
        }
    }

    return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
