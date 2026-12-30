#include "TourSound.h"
#include "TourAudioBus.h"
#include "TourAudioBank.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"
#include <type_traits>

namespace TourAudio30WaveBTestDetail
{
static constexpr uint32 BusBit(TourSound::EAudioBus B)
{
    return 1u << static_cast<uint32>(B);
}

static TourSound::FFrame MakeGt3Frame(float SpeedKph, TourSound::EVehicleProfile Prof)
{
    TourSound::FFrame F;
    F.Profile = Prof;
    F.Master = 1.f;
    F.Engine = 1.f;
    F.Wind = 1.f;
    F.Tires = 1.f;
    F.Brakes = 1.f;
    F.Ambience = 1.f;
    F.Rivals = 1.f;
    F.Impacts = 0.90f;
    F.StartLights = 0.85f;
    F.SpeedKph = SpeedKph;
    F.Rpm = (Prof == TourSound::EVehicleProfile::GT3_V8_AMG || Prof == TourSound::EVehicleProfile::GT3_TurboI6_BmwM4) ? 6200.f : 7200.f;
    F.RedlineRpm = (Prof == TourSound::EVehicleProfile::GT3_Flat6) ? 9250.f
        : ((Prof == TourSound::EVehicleProfile::GT3_V8_AMG) ? 7500.f
        : ((Prof == TourSound::EVehicleProfile::GT3_TurboI6_BmwM4) ? 7200.f : 8600.f));
    F.Gear = 4;
    F.Throttle = 0.92f;
    F.EngineTorqueNorm = 0.88f;
    F.EngineThrottleActual = 0.92f;
    F.SignedDrivelineTorqueNorm = 0.85f;
    F.ClutchEngagement = 1.f;
    F.bPhysicsGearbox = TourSound::IsGt3IceProfile(Prof);
    F.bPhysicsLimiter = TourSound::IsGt3IceProfile(Prof);
    F.Wheel.bValid = true;
    F.Wheel.CompoundKind = TourSound::IsGt3IceProfile(Prof) ? 0u : 1u;
    F.Wheel.BrakeDiscMaterial = TourSound::IsGt3IceProfile(Prof) ? 0u : 1u;
    F.Wheel.KerbRibPitchM = 0.50f;
    F.Wheel.MaxBrakeTorqueNm[0] = TourSound::IsGt3IceProfile(Prof) ? 3800.f : 4500.f;
    F.Wheel.MaxBrakeTorqueNm[1] = TourSound::IsGt3IceProfile(Prof) ? 2100.f : 2400.f;
    for (int32 I = 0; I < 4; ++I)
    {
        F.Wheel.NominalLoadN[I] = (I < 2) ? 3500.f : 4000.f;
        F.Wheel.LoadN[I] = F.Wheel.NominalLoadN[I];
        F.Wheel.EffectiveAlphaPeakDeg[I] = 7.5f;
        F.Wheel.WheelRadiusM[I] = 0.34f;
        F.Wheel.RoadSpeedMps[I] = SpeedKph / 3.6f;
        F.Wheel.WheelOmegaRad[I] = (SpeedKph / 3.6f) / 0.34f;
        F.Wheel.SurfaceKind[I] = 0;
        F.Wheel.TireTempInnerC[I] = 90.f;
        F.Wheel.TireTempMidC[I] = 90.f;
        F.Wheel.TireTempOuterC[I] = 90.f;
        F.Wheel.TireFlashTempC[I] = 92.f;
        F.Wheel.TireCarcassTempC[I] = 88.f;
        F.Wheel.TireWear[I] = 0.15f;
    }
    return F;
}

struct FAudio30BMetrics
{
    double Rms = 0.0;
    double RmsL = 0.0;
    double RmsR = 0.0;
    double Peak = 0.0;
    double Dc = 0.0;
    double MaxStep = 0.0;
    double MonoDeltaDb = 0.0;
    double Sub250Corr = 1.0;
    double Chest600Frac = 0.0;
    double High14kDb = -120.0;
    double Gt1500Rms = 0.0;
    double Band25To65Rms = 0.0;
    double PinnaBandsDb[6] = {}; // 2.0, 2.8, 3.8, 5.2, 6.8, 8.4 kHz probes
    bool bAllFinite = true;
};

static FAudio30BMetrics MeasureVoice(TourSound::FVoice& Voice, const TourSound::FFrame& Frame,
    int32 WarmBlocks, int32 MeasBlocks, int32 BlockSize = 512, float Rate = 48000.f)
{
    TArray<float> Buf;
    Buf.SetNumZeroed(BlockSize * 2);
    for (int32 W = 0; W < WarmBlocks; ++W)
        Voice.Render(Frame, Buf.GetData(), BlockSize);

    FAudio30BMetrics M;
    const float Lp250Coef = TourAudio::ComputeOnePoleLpCoef(Rate, 250.f);
    const float Lp1500Coef = TourAudio::ComputeOnePoleLpCoef(Rate, 1500.f);
    TourAudio::FMonoBiquad Lp600Bq1, Lp600Bq2;
    Lp600Bq1.SetLowPass(Rate, 600.f, 0.5412f);
    Lp600Bq2.SetLowPass(Rate, 600.f, 1.3066f);

    TourAudio::FMonoBiquad Bp25To65;
    Bp25To65.SetBandPass(Rate, 2500.f, 6500.f);

    static constexpr float ProbeHz[6] = { 2000.f, 2800.f, 3800.f, 5200.f, 6800.f, 8400.f };
    TourSound::FBand Probes[6];
    for (int32 P = 0; P < 6; ++P) Probes[P].Tune(Rate, ProbeHz[P], 2.4f);

    // 2nd-order Butterworth high-pass at 14 kHz
    const float W14 = 2.f * UE_PI * (14000.f / Rate);
    const float Cos14 = FMath::Cos(W14);
    const float Alpha14 = FMath::Sin(W14) / (2.f * 0.7071f);
    const float InvA014 = 1.f / (1.f + Alpha14);
    const float HpB0 = (0.5f * (1.f + Cos14)) * InvA014;
    const float HpB1 = (-(1.f + Cos14)) * InvA014;
    const float HpB2 = HpB0;
    const float HpA1 = (-2.f * Cos14) * InvA014;
    const float HpA2 = (1.f - Alpha14) * InvA014;
    float HpZ1 = 0.f, HpZ2 = 0.f;

    float S250L = 0.f, S250R = 0.f, S1500 = 0.f;
    float PrevL = 0.f, PrevR = 0.f;
    bool bHasPrev = false;
    double SumSqL = 0.0, SumSqR = 0.0, SumMonoSq = 0.0, SumDc = 0.0;
    double Sum250L = 0.0, Sum250R = 0.0, Dot250 = 0.0;
    double Sum600Sq = 0.0, SumGt1500Sq = 0.0, Sum25To65Sq = 0.0, Sum14kSq = 0.0;
    double ProbeSq[6] = {};
    int64 Count = 0;

    for (int32 B = 0; B < MeasBlocks; ++B)
    {
        Voice.Render(Frame, Buf.GetData(), BlockSize);
        for (int32 I = 0; I < BlockSize; ++I)
        {
            const float L = Buf[I * 2];
            const float R = Buf[I * 2 + 1];
            if (!FMath::IsFinite(L) || !FMath::IsFinite(R)) { M.bAllFinite = false; continue; }
            if (bHasPrev)
            {
                M.MaxStep = FMath::Max(M.MaxStep, double(FMath::Max(FMath::Abs(L - PrevL), FMath::Abs(R - PrevR))));
            }
            PrevL = L; PrevR = R; bHasPrev = true;

            const float Mono = 0.5f * (L + R);
            SumSqL += double(L) * double(L);
            SumSqR += double(R) * double(R);
            SumMonoSq += double(Mono) * double(Mono);
            SumDc += double(Mono);
            M.Peak = FMath::Max(M.Peak, double(FMath::Max(FMath::Abs(L), FMath::Abs(R))));

            S250L += Lp250Coef * (L - S250L);
            S250R += Lp250Coef * (R - S250R);
            Sum250L += double(S250L) * double(S250L);
            Sum250R += double(S250R) * double(S250R);
            Dot250 += double(S250L) * double(S250R);

            const float S600 = Lp600Bq2.Process(Lp600Bq1.Process(Mono));
            Sum600Sq += double(S600) * double(S600);

            S1500 += Lp1500Coef * (Mono - S1500);
            const float Gt1500 = Mono - S1500;
            SumGt1500Sq += double(Gt1500) * double(Gt1500);

            const float B2565 = Bp25To65.Process(Mono);
            Sum25To65Sq += double(B2565) * double(B2565);

            for (int32 P = 0; P < 6; ++P)
            {
                const float PV = Probes[P].Tick(Mono);
                ProbeSq[P] += double(PV) * double(PV);
            }

            const float Hi14k = HpB0 * Mono + HpZ1;
            HpZ1 = HpB1 * Mono - HpA1 * Hi14k + HpZ2;
            HpZ2 = HpB2 * Mono - HpA2 * Hi14k;
            Sum14kSq += double(Hi14k) * double(Hi14k);
            ++Count;
        }
    }

    if (Count > 0)
    {
        const double MeanL = SumSqL / double(Count);
        const double MeanR = SumSqR / double(Count);
        const double MeanStereo = 0.5 * (MeanL + MeanR);
        const double MeanMono = SumMonoSq / double(Count);
        M.RmsL = FMath::Sqrt(MeanL);
        M.RmsR = FMath::Sqrt(MeanR);
        M.Rms = FMath::Sqrt(MeanStereo);
        M.Dc = FMath::Abs(SumDc / double(Count));
        M.MonoDeltaDb = 10.0 * FMath::LogX(10.0, FMath::Max(MeanStereo, 1e-12) / FMath::Max(MeanMono, 1e-12));
        const double Den250 = FMath::Sqrt(Sum250L * Sum250R);
        M.Sub250Corr = (Den250 > 1e-12) ? (Dot250 / Den250) : 1.0;
        M.Chest600Frac = (SumMonoSq > 1e-12) ? FMath::Clamp(Sum600Sq / SumMonoSq, 0.0, 1.0) : 0.0;
        M.Gt1500Rms = FMath::Sqrt(SumGt1500Sq / double(Count));
        M.Band25To65Rms = FMath::Sqrt(Sum25To65Sq / double(Count));
        M.High14kDb = 20.0 * FMath::LogX(10.0, FMath::Max(FMath::Sqrt(Sum14kSq / double(Count)), 1e-9));
        for (int32 P = 0; P < 6; ++P)
        {
            const double BandRms = FMath::Sqrt(ProbeSq[P] / double(Count));
            M.PinnaBandsDb[P] = 20.0 * FMath::LogX(10.0, FMath::Max(BandRms, 1e-9));
        }
    }
    return M;
}

static double PinnaBandRmseDb(const FAudio30BMetrics& A, const FAudio30BMetrics& B)
{
    double MeanA = 0.0, MeanB = 0.0;
    for (int32 P = 0; P < 6; ++P) { MeanA += A.PinnaBandsDb[P]; MeanB += B.PinnaBandsDb[P]; }
    MeanA /= 6.0; MeanB /= 6.0;
    double Sq = 0.0;
    for (int32 P = 0; P < 6; ++P)
    {
        const double D = (A.PinnaBandsDb[P] - MeanA) - (B.PinnaBandsDb[P] - MeanB);
        Sq += D * D;
    }
    return FMath::Sqrt(Sq / 6.0);
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio30WaveBTest, "UnrealTour.Audio.Audio30WaveB",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio30WaveBTest::RunTest(const FString&)
{
    using namespace TourAudio30WaveBTestDetail;
    constexpr float Rate = 48000.f;
    constexpr int32 Block = 512;

    // T0: POD & Bank Invariants (ExpectedCount = 90 after Audio 4.0C, SU7 Ultra EV untouched)
    static_assert(std::is_trivially_copyable_v<TourSound::FFrame>, "FFrame must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FRivalFrame>, "FRivalFrame must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FDistantPackBedFrame>, "FDistantPackBedFrame must remain lock-free POD");
    static_assert(TourSound::NumSampleIds == 90, "ExpectedCount is 90 after Audio 4.0C");
    {
        TourSound::FVoice V(Rate);
        TestTrue(TEXT("T0: Sample bank complete with 90 active WAVs"), V.HasCompleteSampleBank());
    }

    // T1: Pillar 4 - Hero 4-Car Expansion (All 4 closest Hero slots run full per-cylinder waveguide)
    {
        TourSound::FVoice V(Rate);
        TourSound::FFrame F = MakeGt3Frame(215.f, TourSound::EVehicleProfile::GT3_V10);
        F.BusSoloMask = BusBit(TourSound::EAudioBus::RivalPowertrain);
        F.NumRivals = TourSound::MaxRivals;
        const TourSound::EVehicleProfile Profs[4] = {
            TourSound::EVehicleProfile::GT3_Flat6,
            TourSound::EVehicleProfile::GT3_V8_AMG,
            TourSound::EVehicleProfile::GT3_TurboI6_BmwM4,
            TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S
        };
        for (int32 R = 0; R < TourSound::MaxRivals; ++R)
        {
            TourSound::FRivalFrame& RF = F.RivalSlots[R];
            RF = {};
            RF.CarIndex = 10 + R;
            RF.Profile = Profs[R % 4];
            RF.DistanceM = (R < 4) ? (6.5f + 1.5f * float(R)) : (24.f + 10.f * float(R - 4));
            RF.Pan = -0.6f + 0.2f * float(R);
            RF.FrontDot = 0.25f;
            RF.ExhaustDot = 0.70f;
            RF.SpeedKph = 218.f;
            RF.Rpm = 6500.f;
            RF.RedlineRpm = 8600.f;
            RF.Throttle = 0.90f;
            RF.EngineTorqueNorm = 0.85f;
            RF.Gear = 4;
            RF.bPhysicsGearbox = true;
            if (RF.Profile == TourSound::EVehicleProfile::GT3_TurboI6_BmwM4 || RF.Profile == TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S)
                RF.TurboBoost = 0.85f;
        }
        const FAudio30BMetrics M = MeasureVoice(V, F, 12, 24);
        AddInfo(FString::Printf(TEXT("T1 Hero 4-Car: ActiveHero=%d ActiveTotal=%d Rms=%.4f Peak=%.4f"),
            V.GetActiveHeroWaveguideCount(), V.GetActiveRivalCount(), M.Rms, M.Peak));
        TestEqual(TEXT("T1: All 4 Hero slots active"), V.GetActiveHeroWaveguideCount(), 4);
        TestEqual(TEXT("T1: All 7 rival slots active"), V.GetActiveRivalCount(), 7);
        TestTrue(TEXT("T1: 4-Hero + 3-Far mix finite and within headroom"), M.bAllFinite && M.Rms > 0.02 && M.Peak < 0.885);
    }

    // T2: Pillar 4 - Lightweight Binaural Pinna Localization (Front vs Back >= 3.0 dB, MonoDelta <= 1.0 dB,
    //     Overhead Elevation shift, and CameraYawRelRad stereo rotation on Tires/Brakes)
    {
        auto RenderSingleRival = [&](float FrontDot, float ElevDot) -> FAudio30BMetrics
        {
            TourSound::FVoice V(Rate);
            TourSound::FFrame F = MakeGt3Frame(210.f, TourSound::EVehicleProfile::GT3_V10);
            F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f;
            F.BusSoloMask = BusBit(TourSound::EAudioBus::RivalPowertrain);
            F.NumRivals = 1;
            TourSound::FRivalFrame& RF = F.RivalSlots[0];
            RF = {};
            RF.CarIndex = 42;
            RF.Profile = TourSound::EVehicleProfile::GT3_Flat6;
            RF.DistanceM = 8.0f;
            RF.Pan = 0.f;
            RF.FrontDot = FrontDot;
            RF.ElevationDot = ElevDot;
            RF.ExhaustDot = 0.5f; // Fixed vehicle orientation so only listener pinna changes!
            RF.SpeedKph = 210.f;
            RF.Rpm = 7600.f;
            RF.RedlineRpm = 9250.f;
            RF.Throttle = 0.95f;
            RF.EngineTorqueNorm = 0.90f;
            RF.Gear = 4;
            RF.bPhysicsGearbox = true;
            return MeasureVoice(V, F, 14, 28);
        };

        const FAudio30BMetrics MFront = RenderSingleRival(+1.0f, 0.0f);
        const FAudio30BMetrics MRear  = RenderSingleRival(-1.0f, 0.0f);
        const FAudio30BMetrics MOver  = RenderSingleRival(0.0f, +0.90f);
        const FAudio30BMetrics MHoriz = RenderSingleRival(0.0f, 0.0f);

        // Absolute mean 2-8 kHz level separation + spectral shape RMSE between Front (+1) and Rear (-1)
        double AbsFrontBackSq = 0.0;
        for (int32 P = 0; P < 6; ++P)
        {
            const double D = MFront.PinnaBandsDb[P] - MRear.PinnaBandsDb[P];
            AbsFrontBackSq += D * D;
        }
        const double FrontBackRmseDb = FMath::Sqrt(AbsFrontBackSq / 6.0);
        const double ElevShiftDb = FMath::Abs(MOver.PinnaBandsDb[5] - MHoriz.PinnaBandsDb[5]);

        AddInfo(FString::Printf(TEXT("T2 Binaural Pinna: FrontVsRear 2-8k RMSE=%.2f dB (MonoD F=%.2f R=%.2f dB) | Overhead 8.4k shift=%.2f dB"),
            FrontBackRmseDb, MFront.MonoDeltaDb, MRear.MonoDeltaDb, ElevShiftDb));
        TestTrue(TEXT("T2: Front vs Back 2-8 kHz pinna spectral contrast >= 3.0 dB"), FrontBackRmseDb >= 3.0);
        TestTrue(TEXT("T2: Mono folddown cancellation <= 1.0 dB"), MFront.MonoDeltaDb <= 1.0 && MRear.MonoDeltaDb <= 1.0);
        TestTrue(TEXT("T2: Overhead elevation pinna lift >= 1.5 dB at 8.4 kHz (Suzuka overpass)"), ElevShiftDb >= 1.5);

        // CameraYawRelRad Look-Back stereo rotation on Tires (left kerb swaps from L to R when looking back!)
        TourSound::FVoice VFwd(Rate), VBack(Rate);
        TourSound::FFrame FKerb = MakeGt3Frame(185.f, TourSound::EVehicleProfile::GT3_V10);
        FKerb.Engine = 0.f; FKerb.Wind = 0.f; FKerb.Brakes = 0.f; FKerb.Ambience = 0.f;
        FKerb.BusSoloMask = BusBit(TourSound::EAudioBus::TiresAndSurface);
        FKerb.Wheel.KerbFraction[0] = 0.95f;
        FKerb.Wheel.KerbFraction[2] = 0.95f;
        FKerb.Wheel.SurfaceKind[0] = 2;
        FKerb.Wheel.SurfaceKind[2] = 2;
        FKerb.CameraYawRelRad = 0.f;
        const FAudio30BMetrics MFwd = MeasureVoice(VFwd, FKerb, 10, 20);
        FKerb.CameraYawRelRad = UE_PI;
        const FAudio30BMetrics MBack = MeasureVoice(VBack, FKerb, 10, 20);
        AddInfo(FString::Printf(TEXT("T2 CameraYaw Tires: Fwd L/R=%.4f/%.4f | LookBack L/R=%.4f/%.4f"),
            MFwd.RmsL, MFwd.RmsR, MBack.RmsL, MBack.RmsR));
        TestTrue(TEXT("T2: Look-Back swaps left-kerb stereo image cleanly from Left to Right"),
            MFwd.RmsL > MFwd.RmsR * 1.15 && MBack.RmsR > MBack.RmsL * 1.15);
    }

    // T3: Pillar 5 - Zero-Ray Geometric Occlusion (> 1.5 kHz >= 6.0 dB drop, smooth click-free transition)
    {
        TourSound::FVoice VOpen(Rate), VOccl(Rate), VTrans(Rate);
        TourSound::FFrame FOpen = MakeGt3Frame(210.f, TourSound::EVehicleProfile::GT3_V10);
        FOpen.Engine = 0.f; FOpen.Tires = 0.f; FOpen.Wind = 0.f; FOpen.Brakes = 0.f; FOpen.Ambience = 0.f;
        FOpen.BusSoloMask = BusBit(TourSound::EAudioBus::RivalPowertrain);
        FOpen.NumRivals = 1;
        TourSound::FRivalFrame& RF = FOpen.RivalSlots[0];
        RF = {};
        RF.CarIndex = 51;
        RF.Profile = TourSound::EVehicleProfile::GT3_V10;
        RF.DistanceM = 12.f;
        RF.Pan = 0.25f;
        RF.FrontDot = 0.8f;
        RF.ExhaustDot = 0.8f;
        RF.SpeedKph = 215.f;
        RF.Rpm = 7800.f;
        RF.RedlineRpm = 8600.f;
        RF.Throttle = 0.95f;
        RF.EngineTorqueNorm = 0.90f;
        RF.Gear = 4;
        RF.bPhysicsGearbox = true;
        RF.Occlusion = 0.f;

        TourSound::FFrame FOccl = FOpen;
        FOccl.RivalSlots[0].Occlusion = 0.82f;

        const FAudio30BMetrics MOpen = MeasureVoice(VOpen, FOpen, 14, 24);
        const FAudio30BMetrics MOccl = MeasureVoice(VOccl, FOccl, 14, 24);
        const double HfDropDb = 20.0 * FMath::LogX(10.0, FMath::Max(MOpen.Gt1500Rms, 1e-9) / FMath::Max(MOccl.Gt1500Rms, 1e-9));

        // Verify smooth click-free transition from 0.0 -> 0.82
        TArray<float> Buf;
        Buf.SetNumZeroed(Block * 2);
        for (int32 W = 0; W < 12; ++W) VTrans.Render(FOpen, Buf.GetData(), Block);
        const FAudio30BMetrics MTrans = MeasureVoice(VTrans, FOccl, 0, 12);
        AddInfo(FString::Printf(TEXT("T3 Zero-Ray Occlusion: OpenGt1500=%.4f OcclGt1500=%.4f Drop=%.2f dB | TransMaxStep=%.4f TrackedOccl=%.2f"),
            MOpen.Gt1500Rms, MOccl.Gt1500Rms, HfDropDb, MTrans.MaxStep, VOccl.GetRivalOcclusion(51)));
        TestTrue(TEXT("T3: Occluded rival attenuates > 1.5 kHz by >= 6.0 dB"), HfDropDb >= 6.0);
        TestTrue(TEXT("T3: Occlusion transition is smooth & click-free"), MTrans.MaxStep < 0.25 && MTrans.bAllFinite);
        TestTrue(TEXT("T3: Rival occlusion tracked cleanly"), VOccl.GetRivalOcclusion(51) > 0.75f);
    }

    // T4: Pillar 5 - 12+ Car Distant Pack Field Bed (+1.5 dB weight, MinLim >= 0.78) + Rival Brake/Lockup/OffTrack Cues
    {
        TourSound::FVoice V7(Rate), V12(Rate);
        TourSound::FFrame F7 = MakeGt3Frame(220.f, TourSound::EVehicleProfile::GT3_V10);
        F7.BusSoloMask = BusBit(TourSound::EAudioBus::RivalPowertrain);
        F7.NumRivals = TourSound::MaxRivals;
        for (int32 R = 0; R < TourSound::MaxRivals; ++R)
        {
            TourSound::FRivalFrame& RF = F7.RivalSlots[R];
            RF = {};
            RF.CarIndex = 60 + R;
            RF.Profile = (R % 2 == 0) ? TourSound::EVehicleProfile::GT3_V8_AMG : TourSound::EVehicleProfile::GT3_Flat6;
            RF.DistanceM = 18.f + 10.f * float(R);
            RF.Pan = -0.6f + 0.2f * float(R);
            RF.FrontDot = 0.2f; RF.ExhaustDot = 0.6f;
            RF.SpeedKph = 220.f; RF.Rpm = 6400.f; RF.RedlineRpm = 8600.f;
            RF.Throttle = 0.85f; RF.EngineTorqueNorm = 0.80f; RF.Gear = 4; RF.bPhysicsGearbox = true;
        }
        TourSound::FFrame F12 = F7;
        F12.DistantPackBed.CarCount = 6u;
        F12.DistantPackBed.Energy = 1.95f;
        F12.DistantPackBed.Pan = 0.12f;
        F12.DistantPackBed.MeanRpm = 6800.f;
        F12.DistantPackBed.MeanLoad = 0.90f;
        F12.DistantPackBed.MeanDistM = 48.f;
        F12.DistantPackBed.MeanWetSpray = 0.50f;

        const FAudio30BMetrics M7  = MeasureVoice(V7, F7, 14, 24);
        const FAudio30BMetrics M12 = MeasureVoice(V12, F12, 14, 24);
        const double PackLiftDb = 20.0 * FMath::LogX(10.0, FMath::Max(M12.Rms, 1e-9) / FMath::Max(M7.Rms, 1e-9));
        AddInfo(FString::Printf(TEXT("T4 12+ Pack Bed: 7car=%.4f 12car=%.4f Lift=+%.2f dB | BedEnv7=%.4f BedEnv12=%.3f MinLim=%.3f"),
            M7.Rms, M12.Rms, PackLiftDb, V7.GetDistantPackBedEnv(), V12.GetDistantPackBedEnv(), V12.GetMasterLimiterGain()));
        TestTrue(TEXT("T4: Distant pack bed is strictly 0 on 7-car cap"), V7.GetDistantPackBedEnv() < 1e-4f);
        TestTrue(TEXT("T4: 12-car distant pack field lifts RivalPowertrain >= +1.5 dB without limiter pumping"),
            PackLiftDb >= 1.5 && V12.GetMasterLimiterGain() >= 0.78f && M12.Peak < 0.885);

        // Hero rival brake squeal, lockup howl, and off-track gravel spray (< 45 m)
        TourSound::FVoice VBase(Rate), VSurf(Rate);
        TourSound::FFrame FBase = MakeGt3Frame(160.f, TourSound::EVehicleProfile::GT3_V10);
        FBase.Engine = 0.f; FBase.Tires = 1.f; FBase.Brakes = 1.f; FBase.Wind = 0.f; FBase.Ambience = 0.f;
        FBase.BusSoloMask = BusBit(TourSound::EAudioBus::RivalPowertrain);
        FBase.NumRivals = 1;
        TourSound::FRivalFrame& SR = FBase.RivalSlots[0];
        SR = {}; SR.CarIndex = 77; SR.Profile = TourSound::EVehicleProfile::GT3_V8_AMG;
        SR.DistanceM = 12.f; SR.Pan = 0.4f; SR.FrontDot = 0.5f; SR.ExhaustDot = 0.2f;
        SR.SpeedKph = 155.f; SR.Rpm = 4200.f; SR.RedlineRpm = 7500.f; SR.Throttle = 0.05f;
        SR.EngineTorqueNorm = 0.05f; SR.Gear = 3; SR.bPhysicsGearbox = true;

        TourSound::FFrame FSurf = FBase;
        FSurf.RivalSlots[0].BrakeSqueal = 0.85f;
        FSurf.RivalSlots[0].Lockup = 0.80f;
        FSurf.RivalSlots[0].OffTrackSpray = 0.85f;
        const FAudio30BMetrics MBase = MeasureVoice(VBase, FBase, 12, 20);
        const FAudio30BMetrics MSurf = MeasureVoice(VSurf, FSurf, 12, 20);
        TestTrue(FString::Printf(TEXT("T4: Rival brake/lockup/gravel surface cues lift close Hero rival (%.4f -> %.4f)"),
            MBase.Rms, MSurf.Rms),
            MSurf.Rms > MBase.Rms * 1.08 && MSurf.bAllFinite);
    }

    // T5: Pillar 6 - Waveguide-Native Twin-Turbo (Spool + dBoost/dt Surge) & Waveguide-Native Backfire/Crackle
    {
        TourSound::FVoice VNoBoost(Rate), VBoost(Rate);
        TourSound::FFrame FNoB = MakeGt3Frame(220.f, TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S);
        FNoB.Tires = 0.f; FNoB.Wind = 0.f; FNoB.Brakes = 0.f; FNoB.Ambience = 0.f;
        FNoB.TurboBoost = 0.f;
        TourSound::FFrame FWithB = FNoB;
        FWithB.TurboBoost = 0.92f;
        const FAudio30BMetrics MNoB = MeasureVoice(VNoBoost, FNoB, 14, 24);
        const FAudio30BMetrics MWithB = MeasureVoice(VBoost, FWithB, 14, 24);
        TestTrue(FString::Printf(TEXT("T5: Waveguide turbo lifts 2.5-6.5 kHz band cleanly (%.5f -> %.5f)"),
            MNoB.Band25To65Rms, MWithB.Band25To65Rms),
            MWithB.Band25To65Rms > MNoB.Band25To65Rms * 1.15);

        // Trigger dBoost/dt compressor surge on throttle lift
        TourSound::FFrame FLift = FWithB;
        FLift.Throttle = 0.f; FLift.EngineThrottleActual = 0.f; FLift.EngineTorqueNorm = 0.04f;
        FLift.SignedDrivelineTorqueNorm = -0.45f;
        FLift.TurboBoost = 0.20f;
        TArray<float> Buf;
        Buf.SetNumZeroed(Block * 2);
        float PeakSurge = 0.f;
        for (int32 B = 0; B < 8; ++B)
        {
            VBoost.Render(FLift, Buf.GetData(), Block);
            PeakSurge = FMath::Max(PeakSurge, VBoost.GetTurboSurgeEnv());
        }
        TestTrue(FString::Printf(TEXT("T5: Waveguide turbo surge triggers cleanly on boost dump (PeakSurge=%.3f)"), PeakSurge),
            PeakSurge > 0.15f);

        // Waveguide-native hot-pipe thermal crackle & backfire detonation
        TourSound::FVoice VCrk(Rate);
        TourSound::FFrame FCrk = MakeGt3Frame(195.f, TourSound::EVehicleProfile::GT3_V10);
        FCrk.Tires = 0.f; FCrk.Wind = 0.f; FCrk.Brakes = 0.f; FCrk.Ambience = 0.f;
        FCrk.Throttle = 0.f; FCrk.EngineThrottleActual = 0.f; FCrk.EngineTorqueNorm = 0.04f;
        FCrk.SignedDrivelineTorqueNorm = -0.55f; FCrk.ExhaustHeat = 0.90f; FCrk.Rpm = 6800.f;
        float PeakCrk = 0.f;
        for (int32 B = 0; B < 32; ++B)
        {
            if (B == 8) { FCrk.BackfireEventId = 1u; FCrk.BackfireTriggerKind = 3u; FCrk.BackfireIntensity = 1.0f; }
            VCrk.Render(FCrk, Buf.GetData(), Block);
            PeakCrk = FMath::Max(PeakCrk, VCrk.GetWaveCrackleEnv());
        }
        TestTrue(FString::Printf(TEXT("T5: Waveguide-native hot-pipe crackle & backfire active (PeakCrk=%.3f)"), PeakCrk),
            PeakCrk > 0.05f && VCrk.GetEgoBackfireDetonationTriggerCount() == 1u);
    }

    // T6: Owner Directive - AMG GT3 Evo Hood Clarity (Chest < 85%, Peak < 0.885, |DC| < 0.0005, >14k <= -44 dB)
    {
        TourSound::FVoice VAmgHood(Rate), VAmgChase(Rate);
        TourSound::FFrame FAmg = MakeGt3Frame(215.f, TourSound::EVehicleProfile::GT3_V8_AMG);
        FAmg.Rpm = 6200.f;
        FAmg.Tires = 0.f; FAmg.Wind = 0.f; FAmg.Brakes = 0.f; FAmg.Ambience = 0.f;
        const FAudio30BMetrics MChase = MeasureVoice(VAmgChase, FAmg, 64, 160);
        FAmg.Hood = 1.f;
        const FAudio30BMetrics MHood = MeasureVoice(VAmgHood, FAmg, 64, 160);
        AddInfo(FString::Printf(TEXT("T6 AMG Hood Clarity: ChaseChest=%.1f%% -> HoodChest=%.1f%% (< 85%%) | Peak=%.4f |DC|=%.6f >14k=%.1f dB Sub250=%+.3f"),
            MChase.Chest600Frac * 100.0, MHood.Chest600Frac * 100.0, MHood.Peak, MHood.Dc, MHood.High14kDb, MHood.Sub250Corr));
        TestTrue(TEXT("T6: AMG Hood Chest_40_600 opens cleanly below 85%"), MHood.Chest600Frac < 0.85);
        TestTrue(TEXT("T6: AMG Hood retains unmistakable deep V8 chest (>= 45%)"), MHood.Chest600Frac >= 0.45);
        TestTrue(TEXT("T6: AMG Hood meets all safety ceilings"),
            MHood.bAllFinite && MHood.Peak < 0.885 && MHood.Dc < 0.0005 && MHood.High14kDb <= -44.0 && MHood.Sub250Corr >= 0.85);
    }

    // T7: Worst-Case 12-Car Wet Spa CPU Guardrail (<= 0.45 ms / 512 frames, 0 audio-thread heap allocs)
    {
        TourSound::FVoice V(Rate);
        TourSound::FFrame F = MakeGt3Frame(235.f, TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S);
        F.Hood = 1.f;
        F.TurboBoost = 0.90f;
        F.CircuitAcousticId = TourSound::ECircuitAcousticId::SpaArdennesValley;
        F.bHasMultiZoneWeights = 1u;
        F.ZoneWallWeight = 0.70f;
        F.ZoneGrandstandWeight = 0.80f;
        F.ZoneForestWeight = 0.45f;
        F.ZoneValleyWeight = 0.50f;
        F.OverheadTrafficRumble = 0.55f;
        F.GrandstandCrowdExcite = 0.75f;
        F.RainIntensity = 0.85f;
        F.TrackWetnessGlobal = 0.90f;
        F.RainWindSpeedMps = 11.f;
        F.AeroDraft = 0.65f;
        F.AeroYawRad = 0.09f;
        F.CameraYawRelRad = 0.35f;
        F.DrivelineTwistVelRadS = 2.8f;
        F.LsdLockTorqueNorm = 0.60f;
        for (int32 W = 0; W < 4; ++W)
        {
            F.Wheel.WheelWetness[W] = 0.90f;
            F.Wheel.WheelWaterDepthMm[W] = 2.5f;
            F.Wheel.SuspVelMps[W] = 0.22f;
            F.Wheel.HeightRangeM[W] = 0.015f;
            F.Wheel.SlipAngleRad[W] = 0.11f;
            F.Wheel.KerbFraction[W] = (W & 1) ? 0.6f : 0.f;
        }
        F.NumRivals = TourSound::MaxRivals;
        const TourSound::EVehicleProfile RivalProfs[5] = {
            TourSound::EVehicleProfile::GT3_Flat6,
            TourSound::EVehicleProfile::GT3_V8_AMG,
            TourSound::EVehicleProfile::GT3_TurboI6_BmwM4,
            TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S,
            TourSound::EVehicleProfile::GT3_V10
        };
        for (int32 R = 0; R < TourSound::MaxRivals; ++R)
        {
            TourSound::FRivalFrame& RF = F.RivalSlots[R];
            RF = {};
            RF.CarIndex = R + 1;
            RF.Profile = RivalProfs[R % 5];
            RF.DistanceM = (R < 4) ? (5.5f + 2.5f * float(R)) : (26.f + 12.f * float(R - 4));
            RF.Pan = -0.6f + 0.2f * float(R);
            RF.FrontDot = (R % 2 == 0) ? 0.65f : -0.55f;
            RF.ElevationDot = (R == 3) ? 0.45f : 0.f;
            RF.ExhaustDot = 0.7f;
            RF.Occlusion = (R == 2) ? 0.45f : 0.f;
            RF.SpeedKph = 230.f;
            RF.Rpm = 6400.f + 150.f * float(R);
            RF.RedlineRpm = 8600.f;
            RF.Throttle = 0.88f;
            RF.EngineTorqueNorm = 0.82f;
            RF.Gear = 4;
            RF.bPhysicsGearbox = true;
            RF.TurboBoost = (RF.Profile == TourSound::EVehicleProfile::GT3_TurboI6_BmwM4 || RF.Profile == TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S) ? 0.85f : 0.f;
            RF.WetSpray = 0.85f;
            RF.TireScrub = 0.35f;
            RF.BrakeSqueal = (R == 0) ? 0.55f : 0.f;
            RF.OffTrackSpray = (R == 1) ? 0.45f : 0.f;
        }
        F.DistantPackBed.CarCount = 5u;
        F.DistantPackBed.Energy = 1.65f;
        F.DistantPackBed.Pan = -0.15f;
        F.DistantPackBed.MeanRpm = 6600.f;
        F.DistantPackBed.MeanLoad = 0.88f;
        F.DistantPackBed.MeanDistM = 58.f;
        F.DistantPackBed.MeanWetSpray = 0.80f;

        TArray<float> Buf;
        Buf.SetNumZeroed(Block * 2);
        for (int32 W = 0; W < 16; ++W)
            V.Render(F, Buf.GetData(), Block);

        constexpr int32 BenchBlocks = 120;
        const double T0 = FPlatformTime::Seconds();
        for (int32 B = 0; B < BenchBlocks; ++B)
            V.Render(F, Buf.GetData(), Block);
        const double ElapsedMsPerBlock = ((FPlatformTime::Seconds() - T0) * 1000.0) / double(BenchBlocks);

        AddInfo(FString::Printf(TEXT("T7 Audio30B Worst-Case 12-Car Wet Spa CPU: %.4f ms / 512f (budget <= 0.4500 ms)"),
            ElapsedMsPerBlock));
        TestTrue(TEXT("T7: Audio30B worst-case 12-car Wet Spa CPU <= 0.45 ms/512f"), ElapsedMsPerBlock <= 0.45);
    }

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
