#include "TourRoadRoughness.h"
#include <limits>

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Step 12 Part 1 deterministic verification of the ISO-8608 road micro-roughness
// synthesizer: named SI constant provenance, Class A/B/C RMS bounds over a full
// 5,891 m Silverstone sweep, smooth C1 analytical slopes (N.Z >= 0.99),
// cadence-invariant spatial determinism across 30/60/120/240 Hz, 27 cm wheel
// footprint low-pass enveloping, and exact-zero disable gates (-TourStraight).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourStep12RoadRoughnessTest, "UnrealTour.Drive.Step12RoadRoughness",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourStep12RoadRoughnessTest::RunTest(const FString&)
{
    using namespace TourRoadRoughness;
    const auto Print = [](const FString& Msg)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR STEP12_ROUGH %s"), *Msg);
    };

    // 1. Named SI constants & analytical ISO-8608 PSD integral checks.
    {
        TestEqual(TEXT("ISO-8608 reference spatial frequency n_0 = 0.1 cycles/m"),
            Constants::ReferenceSpatialFreqCpm, 0.1, 1e-12);
        TestEqual(TEXT("ISO-8608 waviness exponent w = 2.0"),
            Constants::WavinessExponent, 2.0, 1e-12);
        TestEqual(TEXT("ISO-8608 Class A G_d(n_0) = 16e-6 m^3"),
            Constants::ClassAPsdM3, 16.0e-6, 1e-12);
        TestEqual(TEXT("ISO-8608 Class B G_d(n_0) = 64e-6 m^3"),
            Constants::ClassBPsdM3, 64.0e-6, 1e-12);
        TestEqual(TEXT("ISO-8608 Class C G_d(n_0) = 256e-6 m^3"),
            Constants::ClassCPsdM3, 256.0e-6, 1e-12);
        TestEqual(TEXT("Minimum wavelength = 0.30 m"),
            Constants::MinWavelengthM, 0.30, 1e-12);
        TestEqual(TEXT("Maximum wavelength = 20.0 m"),
            Constants::MaxWavelengthM, 20.0, 1e-12);
        TestEqual(TEXT("Default wheel contact-patch length = 0.27 m (27 cm)"),
            Constants::DefaultPatchLengthM, 0.27, 1e-12);
        TestEqual(TEXT("Default wheel contact-patch width = 0.28 m (28 cm)"),
            Constants::DefaultPatchWidthM, 0.28, 1e-12);
        TestEqual(TEXT("OctaveBandCount = 16 bands"),
            Constants::OctaveBandCount, 16);
        TestEqual(TEXT("MinSafeNormalZ = 0.94"),
            Constants::MinSafeNormalZ, 0.94, 1e-12);
        TestEqual(TEXT("SilverstoneLapLengthM = 5891 m"),
            Constants::SilverstoneLapLengthM, 5891.0, 1e-9);

        const double TheoA = TheoreticalRmsHeightM(ESurfaceClass::ClassA);
        const double TheoB = TheoreticalRmsHeightM(ESurfaceClass::ClassB);
        const double TheoC = TheoreticalRmsHeightM(ESurfaceClass::ClassC);
        TestEqual(TEXT("Class A analytical ISO-8608 RMS = 1.7754 mm"),
            TheoA, FMath::Sqrt(16.0e-6 * 0.01 * 19.7), 1e-9);
        TestEqual(TEXT("Class B analytical RMS = 2x Class A"), TheoB, 2.0 * TheoA, 1e-9);
        TestEqual(TEXT("Class C analytical RMS = 4x Class A"), TheoC, 4.0 * TheoA, 1e-9);
        TestEqual(TEXT("Flat class analytical RMS = 0.0"),
            TheoreticalRmsHeightM(ESurfaceClass::Flat), 0.0, 1e-12);
    }

    // 2. Full 5,891 m Silverstone sweep: Class A/B/C RMS bounds, smooth slopes (N.Z >= 0.99), zero NaNs/outliers.
    {
        const FRoughnessConfig Cfg;
        constexpr double StepM = 0.10; // 10 cm resolution -> 58,911 samples over 5,891 m
        const int32 SampleCount = static_cast<int32>(Constants::SilverstoneLapLengthM / StepM) + 1;

        double SumA = 0.0, SumSqA = 0.0, MaxAbsA = 0.0, MinNzA = 1.0;
        double SumSqB = 0.0, MinNzB = 1.0;
        double SumSqC = 0.0, MinNzC = 1.0;
        double SumSqTrackA = 0.0, MinNzTrackA = 1.0;
        bool bAllFinite = true;
        bool bAllUnitNormals = true;

        // Sweep a curved multi-heading path approximating a 5,891 m Silverstone lap.
        double CurX = 0.0;
        double CurY = 0.0;
        for (int32 I = 0; I < SampleCount; ++I)
        {
            const double S = static_cast<double>(I) * StepM;
            const double Heading = 2.0 * UE_DOUBLE_PI * (S / Constants::SilverstoneLapLengthM)
                + 0.45 * FMath::Sin(4.0 * UE_DOUBLE_PI * S / Constants::SilverstoneLapLengthM);
            const FVector2D LongAxis(FMath::Cos(Heading), FMath::Sin(Heading));
            CurX += LongAxis.X * StepM;
            CurY += LongAxis.Y * StepM;

            const FRoughnessSample SA = EvaluateWorld(CurX, CurY, LongAxis, ESurfaceClass::ClassA, Cfg);
            const FRoughnessSample SB = EvaluateWorld(CurX, CurY, LongAxis, ESurfaceClass::ClassB, Cfg);
            const FRoughnessSample SC = EvaluateWorld(CurX, CurY, LongAxis, ESurfaceClass::ClassC, Cfg);
            const FRoughnessSample STrack = EvaluateTrack(S, 0.0, ESurfaceClass::ClassA, Cfg);

            if (!FMath::IsFinite(SA.HeightM) || !FMath::IsFinite(SA.dHdX) || !FMath::IsFinite(SA.dHdY)
                || !FMath::IsFinite(SA.Normal.Z) || !FMath::IsFinite(SA.SlopeRad)
                || !FMath::IsFinite(SB.HeightM) || !FMath::IsFinite(SC.HeightM))
            {
                bAllFinite = false;
            }
            if (FMath::Abs(SA.Normal.Size() - 1.0) > 1e-6 || FMath::Abs(SC.Normal.Size() - 1.0) > 1e-6)
            {
                bAllUnitNormals = false;
            }

            SumA += SA.HeightM;
            SumSqA += SA.HeightM * SA.HeightM;
            MaxAbsA = FMath::Max(MaxAbsA, FMath::Abs(SA.HeightM));
            MinNzA = FMath::Min(MinNzA, SA.Normal.Z);

            SumSqB += SB.HeightM * SB.HeightM;
            MinNzB = FMath::Min(MinNzB, SB.Normal.Z);

            SumSqC += SC.HeightM * SC.HeightM;
            MinNzC = FMath::Min(MinNzC, SC.Normal.Z);

            SumSqTrackA += STrack.HeightM * STrack.HeightM;
            MinNzTrackA = FMath::Min(MinNzTrackA, STrack.Normal.Z);
        }

        const double MeanAMm = (SumA / static_cast<double>(SampleCount)) * 1000.0;
        const double RmsAMm = FMath::Sqrt(SumSqA / static_cast<double>(SampleCount)) * 1000.0;
        const double RmsBMm = FMath::Sqrt(SumSqB / static_cast<double>(SampleCount)) * 1000.0;
        const double RmsCMm = FMath::Sqrt(SumSqC / static_cast<double>(SampleCount)) * 1000.0;
        const double RmsTrackAMm = FMath::Sqrt(SumSqTrackA / static_cast<double>(SampleCount)) * 1000.0;
        const double MaxAbsAMm = MaxAbsA * 1000.0;

        Print(FString::Printf(
            TEXT("5891m sweep: ClassA rms=%.3fmm (track=%.3fmm) mean=%.3fmm max=%.3fmm minNz=%.6f | ClassB rms=%.3fmm minNz=%.6f | ClassC rms=%.3fmm minNz=%.6f"),
            RmsAMm, RmsTrackAMm, MeanAMm, MaxAbsAMm, MinNzA, RmsBMm, MinNzB, RmsCMm, MinNzC));

        TestTrue(TEXT("All 58,911 Silverstone sweep samples are finite"), bAllFinite);
        TestTrue(TEXT("All returned roughness normals are unit length"), bAllUnitNormals);
        TestTrue(TEXT("ISO-8608 Class A RMS height is within realistic FIA tarmac bounds (1.0-3.5 mm)"),
            RmsAMm >= 1.0 && RmsAMm <= 3.5);
        TestTrue(TEXT("ISO-8608 Class A track-frame RMS is within FIA tarmac bounds (1.0-3.5 mm)"),
            RmsTrackAMm >= 1.0 && RmsTrackAMm <= 3.5);
        TestTrue(TEXT("ISO-8608 Class A sweep mean is near zero (|mean| < 0.25 mm)"),
            FMath::Abs(MeanAMm) < 0.25);
        TestTrue(TEXT("ISO-8608 Class A has zero extreme outliers (max |h| < 12 mm)"),
            MaxAbsAMm < 12.0);
        TestEqual(TEXT("Class B RMS is exact 2x Class A RMS"), RmsBMm, 2.0 * RmsAMm, 1e-6);
        TestEqual(TEXT("Class C RMS is exact 4x Class A RMS"), RmsCMm, 4.0 * RmsAMm, 1e-6);
        TestTrue(TEXT("Class A normals satisfy N.Z >= 0.99 across entire 5,891 m lap"),
            MinNzA >= 0.99 && MinNzTrackA >= 0.99);
        TestTrue(TEXT("Class B and Class C normals stay strictly above N.Z >= 0.99 and >= 0.94 steep gate"),
            MinNzB >= 0.99 && MinNzC >= 0.99 && MinNzC >= Constants::MinSafeNormalZ);
    }

    // 3. Exact C1 analytical derivative verification against central finite differences.
    {
        const FRoughnessConfig Cfg;
        constexpr double EpsM = 1.0e-5;
        const FVector2D TestPoints[] = {
            FVector2D(0.0, 0.0),
            FVector2D(123.45, -67.89),
            FVector2D(1448.936, -9895.595),
            FVector2D(-512.3, 2740.8)
        };
        const FVector2D TestHeadings[] = {
            FVector2D(1.0, 0.0),
            FVector2D(0.6, 0.8),
            FVector2D(-0.70710678, 0.70710678),
            FVector2D(0.0, -1.0)
        };

        double MaxDerivErr = 0.0;
        for (int32 Idx = 0; Idx < UE_ARRAY_COUNT(TestPoints); ++Idx)
        {
            const double X = TestPoints[Idx].X;
            const double Y = TestPoints[Idx].Y;
            const FVector2D Dir = TestHeadings[Idx];
            const FRoughnessSample Center = EvaluateWorld(X, Y, Dir, ESurfaceClass::ClassB, Cfg);
            const FRoughnessSample Xp = EvaluateWorld(X + EpsM, Y, Dir, ESurfaceClass::ClassB, Cfg);
            const FRoughnessSample Xm = EvaluateWorld(X - EpsM, Y, Dir, ESurfaceClass::ClassB, Cfg);
            const FRoughnessSample Yp = EvaluateWorld(X, Y + EpsM, Dir, ESurfaceClass::ClassB, Cfg);
            const FRoughnessSample Ym = EvaluateWorld(X, Y - EpsM, Dir, ESurfaceClass::ClassB, Cfg);

            const double FdX = (Xp.HeightM - Xm.HeightM) / (2.0 * EpsM);
            const double FdY = (Yp.HeightM - Ym.HeightM) / (2.0 * EpsM);
            MaxDerivErr = FMath::Max(MaxDerivErr, FMath::Abs(Center.dHdX - FdX));
            MaxDerivErr = FMath::Max(MaxDerivErr, FMath::Abs(Center.dHdY - FdY));
        }

        TestTrue(TEXT("Analytical dHdX/dHdY matches central finite differences within 1e-6 (C1 proof)"),
            MaxDerivErr < 1.0e-6);
        Print(FString::Printf(TEXT("C1 analytical slope max residual=%.3e"), MaxDerivErr));
    }

    // 4. Spatial determinism across arbitrary query order and 30/60/120/240 Hz cadences.
    {
        const FRoughnessConfig Cfg;
        constexpr double SpeedMps = 72.2222222222; // 260 km/h
        const int32 CadencesHz[] = { 30, 60, 120, 240 };

        // Shared timestamps t_k = k / 30 s (exact grid points across 30/60/120/240 Hz).
        constexpr int32 CheckPoints = 60;
        TArray<FRoughnessSample> RefSamples;
        RefSamples.Reserve(CheckPoints);
        for (int32 K = 0; K < CheckPoints; ++K)
        {
            const double T = static_cast<double>(K) / 30.0;
            const double S = SpeedMps * T;
            RefSamples.Add(EvaluateTrack(S, 0.835, ESurfaceClass::ClassA, Cfg));
        }

        bool bAllRatesBitIdentical = true;
        for (int32 RateHz : CadencesHz)
        {
            const int32 Stride = RateHz / 30;
            const int32 TotalTicks = CheckPoints * Stride;
            for (int32 Tick = 0; Tick < TotalTicks; ++Tick)
            {
                const double T = static_cast<double>(Tick) / static_cast<double>(RateHz);
                const double S = SpeedMps * T;
                const FRoughnessSample Sample = EvaluateTrack(S, 0.835, ESurfaceClass::ClassA, Cfg);
                if (Tick % Stride == 0)
                {
                    const FRoughnessSample& Ref = RefSamples[Tick / Stride];
                    if (Sample.HeightM != Ref.HeightM || Sample.dHdX != Ref.dHdX
                        || Sample.dHdY != Ref.dHdY || Sample.Normal != Ref.Normal)
                    {
                        bAllRatesBitIdentical = false;
                    }
                }
            }
        }
        TestTrue(TEXT("Roughness is bit-identical across 30/60/120/240 Hz at 260 km/h"),
            bAllRatesBitIdentical);

        // Reverse and scrambled query order yields bit-identical results.
        bool bOrderInvariant = true;
        for (int32 K = CheckPoints - 1; K >= 0; --K)
        {
            const int32 Scrambled = (K * 17 + 5) % CheckPoints;
            const double S = SpeedMps * (static_cast<double>(Scrambled) / 30.0);
            const FRoughnessSample Rev = EvaluateTrack(S, 0.835, ESurfaceClass::ClassA, Cfg);
            if (Rev.HeightM != RefSamples[Scrambled].HeightM
                || Rev.dHdX != RefSamples[Scrambled].dHdX
                || Rev.dHdY != RefSamples[Scrambled].dHdY)
            {
                bOrderInvariant = false;
            }
        }
        TestTrue(TEXT("Roughness is bit-identical under arbitrary / reversed query order"),
            bOrderInvariant);
    }

    // 5. Wheel-footprint 27 cm contact-patch low-pass filter & left/right cross-track coherence.
    {
        // High-frequency band (0.30-0.60 m): 27 cm patch filter must measurably attenuate RMS.
        FRoughnessConfig HighFreqFiltered;
        HighFreqFiltered.MinWavelengthM = 0.30;
        HighFreqFiltered.MaxWavelengthM = 0.60;
        HighFreqFiltered.PatchLengthM = Constants::DefaultPatchLengthM;
        HighFreqFiltered.PatchWidthM = Constants::DefaultPatchWidthM;

        FRoughnessConfig HighFreqUnfiltered = HighFreqFiltered;
        HighFreqUnfiltered.PatchLengthM = 0.0;
        HighFreqUnfiltered.PatchWidthM = 0.0;

        // Long-wavelength band (5.0-20.0 m): 27 cm patch filter must preserve >98% RMS.
        FRoughnessConfig LowFreqFiltered;
        LowFreqFiltered.MinWavelengthM = 5.0;
        LowFreqFiltered.MaxWavelengthM = 20.0;
        LowFreqFiltered.PatchLengthM = Constants::DefaultPatchLengthM;
        LowFreqFiltered.PatchWidthM = Constants::DefaultPatchWidthM;

        FRoughnessConfig LowFreqUnfiltered = LowFreqFiltered;
        LowFreqUnfiltered.PatchLengthM = 0.0;
        LowFreqUnfiltered.PatchWidthM = 0.0;

        const FSpectrum HighSpec = FSpectrum::Build(HighFreqFiltered);
        const FSpectrum LowSpec = FSpectrum::Build(LowFreqFiltered);

        double HfFiltSq = 0.0, HfRawSq = 0.0, LfFiltSq = 0.0, LfRawSq = 0.0;
        constexpr int32 N = 4000;
        for (int32 I = 0; I < N; ++I)
        {
            const double S = static_cast<double>(I) * 0.05;
            const double HfF = EvaluateWorld(S, 0.0, FVector2D(1.0, 0.0), ESurfaceClass::ClassA, HighFreqFiltered, HighSpec).HeightM;
            const double HfR = EvaluateWorld(S, 0.0, FVector2D(1.0, 0.0), ESurfaceClass::ClassA, HighFreqUnfiltered, HighSpec).HeightM;
            const double LfF = EvaluateWorld(S, 0.0, FVector2D(1.0, 0.0), ESurfaceClass::ClassA, LowFreqFiltered, LowSpec).HeightM;
            const double LfR = EvaluateWorld(S, 0.0, FVector2D(1.0, 0.0), ESurfaceClass::ClassA, LowFreqUnfiltered, LowSpec).HeightM;
            HfFiltSq += HfF * HfF;
            HfRawSq += HfR * HfR;
            LfFiltSq += LfF * LfF;
            LfRawSq += LfR * LfR;
        }
        const double HfRatio = FMath::Sqrt(HfFiltSq / FMath::Max(1e-18, HfRawSq));
        const double LfRatio = FMath::Sqrt(LfFiltSq / FMath::Max(1e-18, LfRawSq));
        TestTrue(TEXT("27 cm wheel-footprint filter attenuates 0.30-0.60 m wavelengths (< 0.70x)"),
            HfRatio < 0.70 && HfRatio > 0.05);
        TestTrue(TEXT("27 cm wheel-footprint filter preserves 5-20 m wavelengths (> 0.98x)"),
            LfRatio > 0.98 && LfRatio <= 1.0 + 1e-6);

        // Cross-track coherence across GT3 1.67 m track width: partial positive coherence (heave + roll).
        const FRoughnessConfig DefCfg;
        constexpr double Gt3HalfTrackM = 0.835;
        double SumLL = 0.0, SumRR = 0.0, SumLR = 0.0;
        for (int32 I = 0; I < 5000; ++I)
        {
            const double S = static_cast<double>(I) * 0.5;
            const double Hl = EvaluateTrack(S, -Gt3HalfTrackM, ESurfaceClass::ClassA, DefCfg).HeightM;
            const double Hr = EvaluateTrack(S, +Gt3HalfTrackM, ESurfaceClass::ClassA, DefCfg).HeightM;
            SumLL += Hl * Hl;
            SumRR += Hr * Hr;
            SumLR += Hl * Hr;
        }
        const double CrossCorr = SumLR / FMath::Sqrt(FMath::Max(1e-18, SumLL * SumRR));
        TestTrue(TEXT("Left/right wheel tracks (1.67 m apart) show realistic partial coherence"),
            CrossCorr > 0.25 && CrossCorr < 0.98);
        Print(FString::Printf(TEXT("patch low-pass: hfRatio=%.3f lfRatio=%.4f lrCorr=%.3f"),
            HfRatio, LfRatio, CrossCorr));
    }

    // 6. Disable gates (-TourStraight, flat benchmarks, compat, kerbs) & NaN sanitization.
    {
        FRoughnessEnvironment Env;
        TestTrue(TEXT("Circuit active mode enables road roughness"), ShouldEnableRoadRoughness(Env));

        FRoughnessEnvironment StraightEnv = Env;
        StraightEnv.bStraightMode = true;
        TestFalse(TEXT("-TourStraight disables road roughness"), ShouldEnableRoadRoughness(StraightEnv));

        FRoughnessEnvironment FlatEnv = Env;
        FlatEnv.bFlatBenchmark = true;
        TestFalse(TEXT("Flat benchmark disables road roughness"), ShouldEnableRoadRoughness(FlatEnv));

        FRoughnessEnvironment CompatEnv = Env;
        CompatEnv.bPhysicsCompat = true;
        TestFalse(TEXT("Physics compat disables road roughness"), ShouldEnableRoadRoughness(CompatEnv));

        // Disabled config returns exact 0.0 perturbation.
        FRoughnessConfig DisabledCfg;
        DisabledCfg.bEnabled = false;
        const FRoughnessSample DisabledSample = EvaluateTrack(420.5, 1.2, ESurfaceClass::ClassA, DisabledCfg);
        TestEqual(TEXT("Disabled config height is exact 0.0"), DisabledSample.HeightM, 0.0, 0.0);
        TestEqual(TEXT("Disabled config dHdX is exact 0.0"), DisabledSample.dHdX, 0.0, 0.0);
        TestEqual(TEXT("Disabled config dHdY is exact 0.0"), DisabledSample.dHdY, 0.0, 0.0);
        TestEqual(TEXT("Disabled config normal Z is exact 1.0"), DisabledSample.Normal.Z, 1.0, 0.0);

        // Surface kind mapping: asphalt -> ClassA, off-track asphalt -> ClassB, kerb -> Flat, grass -> ClassC.
        TestTrue(TEXT("Asphalt on-track maps to ISO Class A"),
            SurfaceClassFromTrackKind(0, false) == ESurfaceClass::ClassA);
        TestTrue(TEXT("Asphalt off-track apron maps to ISO Class B"),
            SurfaceClassFromTrackKind(0, true) == ESurfaceClass::ClassB);
        TestTrue(TEXT("Physical 3D kerb maps to Flat (no double-count)"),
            SurfaceClassFromTrackKind(2, true) == ESurfaceClass::Flat);
        TestTrue(TEXT("Grass verge maps to ISO Class C"),
            SurfaceClassFromTrackKind(3, true) == ESurfaceClass::ClassC);

        const FRoughnessSample KerbSample = EvaluateTrack(420.5, 1.2, SurfaceClassFromTrackKind(2, true));
        TestEqual(TEXT("Kerb surface roughness perturbation is exact 0.0"), KerbSample.HeightM, 0.0, 0.0);

        // Non-finite input sanitization.
        const double NaN = std::numeric_limits<double>::quiet_NaN();
        const FRoughnessSample NanSample = EvaluateWorld(NaN, NaN, FVector2D(NaN, NaN), ESurfaceClass::ClassA);
        TestTrue(TEXT("NaN query inputs sanitize to finite height and unit normal"),
            FMath::IsFinite(NanSample.HeightM) && FMath::IsFinite(NanSample.Normal.Z)
            && FMath::Abs(NanSample.Normal.Size() - 1.0) < 1e-6);
    }

    return true;
}
#endif
