#include "TourSound.h"
#include "TourAudioBus.h"
#include "TourAudioCollision.h"
#include "TourAudioBank.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/FileManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"
#include "Misc/Paths.h"
#include <type_traits>

namespace TourAudio20WaveADetail
{
static constexpr uint32 BusBit(TourSound::EAudioBus B)
{
    return 1u << static_cast<uint32>(B);
}

static void WriteStereoWav48k(const FString& Path, const TArray<int16>& InterleavedPcm, int32 SampleRate)
{
    const uint32 DataBytes = uint32(InterleavedPcm.Num() * sizeof(int16));
    const uint32 RiffSize = 36u + DataBytes;
    const uint16 NumChannels = 2u;
    const uint16 BitsPerSample = 16u;
    const uint32 ByteRate = uint32(SampleRate) * NumChannels * (BitsPerSample / 8u);
    const uint16 BlockAlign = NumChannels * (BitsPerSample / 8u);

    TUniquePtr<FArchive> Ar(IFileManager::Get().CreateFileWriter(*Path));
    if (!Ar) return;
    auto WriteU32 = [&](uint32 V) { Ar->Serialize(&V, 4); };
    auto WriteU16 = [&](uint16 V) { Ar->Serialize(&V, 2); };
    Ar->Serialize(const_cast<char*>("RIFF"), 4); WriteU32(RiffSize);
    Ar->Serialize(const_cast<char*>("WAVE"), 4);
    Ar->Serialize(const_cast<char*>("fmt "), 4); WriteU32(16u); WriteU16(1u); WriteU16(NumChannels);
    WriteU32(uint32(SampleRate)); WriteU32(ByteRate); WriteU16(BlockAlign); WriteU16(BitsPerSample);
    Ar->Serialize(const_cast<char*>("data"), 4); WriteU32(DataBytes);
    if (DataBytes > 0u)
    {
        Ar->Serialize(const_cast<int16*>(InterleavedPcm.GetData()), int64(DataBytes));
    }
}

static TourSound::FFrame MakeBaseFrame(float SpeedKph, TourSound::EVehicleProfile Prof)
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
    F.Rpm = 6200.f;
    F.RedlineRpm = (Prof == TourSound::EVehicleProfile::GT3_Flat6) ? 9250.f
        : ((Prof == TourSound::EVehicleProfile::GT3_V8_AMG) ? 7500.f
        : ((Prof == TourSound::EVehicleProfile::GT3_TurboI6_BmwM4) ? 7200.f : 8600.f));
    F.Gear = 4;
    F.Throttle = 0.88f;
    F.EngineTorqueNorm = 0.85f;
    F.EngineThrottleActual = 0.88f;
    F.SignedDrivelineTorqueNorm = 0.82f;
    F.ClutchEngagement = 1.f;
    F.bPhysicsGearbox = TourSound::IsGt3IceProfile(Prof);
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
        F.Wheel.TireWear[I] = 0.18f;
    }
    return F;
}

struct FRenderMetrics
{
    double RmsL = 0.0;
    double RmsR = 0.0;
    double Rms = 0.0;
    double Peak = 0.0;
    double Dc = 0.0;
    double LowRms = 0.0;
    double MidRms = 0.0;
    double HighRms = 0.0;
    double HighRmsL = 0.0;
    double HighRmsR = 0.0;
    bool bAllFinite = true;
};

static FRenderMetrics MeasureRender(TourSound::FVoice& Voice, const TourSound::FFrame& Frame,
    int32 WarmBlocks, int32 MeasBlocks, int32 BlockSize = 512, float Rate = 48000.f)
{
    TArray<float> Buf;
    Buf.SetNumZeroed(BlockSize * 2);
    for (int32 W = 0; W < WarmBlocks; ++W)
        Voice.Render(Frame, Buf.GetData(), BlockSize);

    FRenderMetrics M;
    const float LowCoef = TourAudio::ComputeOnePoleLpCoef(Rate, 200.f);
    const float HiCoef = TourAudio::ComputeOnePoleLpCoef(Rate, 1500.f);
    float LpLow = 0.f, LpHiM = 0.f, LpHiL = 0.f, LpHiR = 0.f;
    double SumSqL = 0.0, SumSqR = 0.0, SumDc = 0.0;
    double SumLow = 0.0, SumMid = 0.0, SumHi = 0.0, SumHiL = 0.0, SumHiR = 0.0;
    int64 Count = 0;

    for (int32 B = 0; B < MeasBlocks; ++B)
    {
        Voice.Render(Frame, Buf.GetData(), BlockSize);
        for (int32 I = 0; I < BlockSize; ++I)
        {
            const float L = Buf[I * 2];
            const float R = Buf[I * 2 + 1];
            if (!FMath::IsFinite(L) || !FMath::IsFinite(R)) { M.bAllFinite = false; continue; }
            const float Mono = 0.5f * (L + R);
            SumSqL += double(L) * double(L);
            SumSqR += double(R) * double(R);
            SumDc += double(Mono);
            M.Peak = FMath::Max(M.Peak, double(FMath::Max(FMath::Abs(L), FMath::Abs(R))));

            LpLow += LowCoef * (Mono - LpLow);
            LpHiM += HiCoef * (Mono - LpHiM);
            LpHiL += HiCoef * (L - LpHiL);
            LpHiR += HiCoef * (R - LpHiR);
            const float Lo = LpLow;
            const float Hi = Mono - LpHiM;
            const float Mid = Mono - Lo - Hi;
            SumLow += double(Lo) * double(Lo);
            SumMid += double(Mid) * double(Mid);
            SumHi  += double(Hi) * double(Hi);
            const float HiL = L - LpHiL;
            const float HiR = R - LpHiR;
            SumHiL += double(HiL) * double(HiL);
            SumHiR += double(HiR) * double(HiR);
            ++Count;
        }
    }
    if (Count > 0)
    {
        M.RmsL = FMath::Sqrt(SumSqL / double(Count));
        M.RmsR = FMath::Sqrt(SumSqR / double(Count));
        M.Rms = FMath::Sqrt(0.5 * (SumSqL + SumSqR) / double(Count));
        M.Dc = FMath::Abs(SumDc / double(Count));
        M.LowRms = FMath::Sqrt(SumLow / double(Count));
        M.MidRms = FMath::Sqrt(SumMid / double(Count));
        M.HighRms = FMath::Sqrt(SumHi / double(Count));
        M.HighRmsL = FMath::Sqrt(SumHiL / double(Count));
        M.HighRmsR = FMath::Sqrt(SumHiR / double(Count));
    }
    return M;
}

static double NormalizedSampleCorr(const TourSound::FSample& A, const TourSound::FSample& B)
{
    const int32 N = FMath::Min(A.NumFrames, B.NumFrames);
    if (N < 64) return 0.0;
    double Dot = 0.0, Na = 0.0, Nb = 0.0;
    for (int32 I = 0; I < N; ++I)
    {
        const double x = A.Left[I];
        const double y = B.Left[I];
        Dot += x * y;
        Na += x * x;
        Nb += y * y;
    }
    return (Na > 1e-12 && Nb > 1e-12) ? (Dot / FMath::Sqrt(Na * Nb)) : 0.0;
}
}

// =============================================================================
// Audio 2.0 Wave 2.0-A Automated Verification Suite (T0..T10)
// =============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio20WaveATest, "UnrealTour.Audio.Audio20WaveA",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio20WaveATest::RunTest(const FString&)
{
    using namespace TourAudio20WaveADetail;
    constexpr float Rate = 48000.f;
    constexpr int32 Block = 512;

    // T0: POD & Contract Locks
    static_assert(std::is_trivially_copyable_v<TourSound::FFrame>, "FFrame must stay trivially copyable POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FRivalFrame>, "FRivalFrame must stay trivially copyable POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FWheelTelemetry>, "FWheelTelemetry must stay trivially copyable POD");
    static_assert(TourSound::NumSampleIds == 90, "ExpectedCount / NumSampleIds is 90 after Audio 4.0C");
    static_assert(TourAudio::FAudioMixerGraph::ReflectSize == 16384, "ReflectSize contract must remain 16384");

    // T1: Rebuilt 28 WAV Integrity & De-Correlation Check
    {
        TSharedRef<const TourSound::FSampleBank, ESPMode::ThreadSafe> Bank = TourSound::FSampleBank::Get();
        TestEqual(TEXT("T1: All 90 active samples loaded"), Bank->LoadedCount, Bank->ExpectedCount);
        const TourSound::FSample* Scrapes[4] = {
            &Bank->ScrapeArmcoLoop, &Bank->ScrapeConcreteLoop, &Bank->ScrapeDoorLoop, &Bank->ScrapeTyreLoop
        };
        for (int32 S = 0; S < 4; ++S)
        {
            TestTrue(FString::Printf(TEXT("T1: Rebuilt scrape %d extended >= 1.75 s (%d frames)"), S, Scrapes[S]->NumFrames),
                Scrapes[S]->bLoaded && Scrapes[S]->NumFrames >= 84000);
        }
        const TourSound::FSample* Groups[6][3] = {
            {&Bank->ImpactCar[0], &Bank->ImpactCar[1], &Bank->ImpactCar[2]},
            {&Bank->ImpactArmco[0], &Bank->ImpactArmco[1], &Bank->ImpactArmco[2]},
            {&Bank->ImpactConcrete[0], &Bank->ImpactConcrete[1], &Bank->ImpactConcrete[2]},
            {&Bank->ImpactTyre[0], &Bank->ImpactTyre[1], &Bank->ImpactTyre[2]},
            {&Bank->PropBoard[0], &Bank->PropBoard[1], &Bank->PropBoard[2]},
            {&Bank->PropCone[0], &Bank->PropCone[1], &Bank->PropCone[2]}
        };
        double MaxCorr = 0.0;
        for (int32 G = 0; G < 6; ++G)
        {
            for (int32 A = 0; A < 3; ++A)
                for (int32 B = A + 1; B < 3; ++B)
                    MaxCorr = FMath::Max(MaxCorr, FMath::Abs(NormalizedSampleCorr(*Groups[G][A], *Groups[G][B])));
        }
        TestTrue(FString::Printf(TEXT("T1: 18 rebuilt impact/prop WAV pairwise corr < 0.72 (max=%.3f)"), MaxCorr), MaxCorr < 0.72);
    }

    // T2: Physics 1.6 Aero Damage + Lowered Floor Scrape Threshold + Corner Suspension Damage
    {
        const TourSound::FScrapeContactState UndmgSkid = TourAudio::ComputeFloorSkidState(500.f, 220.f, TourSound::EVehicleProfile::GT3_V10, 0.f);
        const TourSound::FScrapeContactState DmgSkid   = TourAudio::ComputeFloorSkidState(500.f, 220.f, TourSound::EVehicleProfile::GT3_V10, 0.85f);
        TestFalse(TEXT("T2: Undamaged GT3 500 N stays below 650 N floor scrape threshold"), UndmgSkid.bActive);
        TestTrue(TEXT("T2: Damaged front aero lowers threshold (650->380 N) so 500 N triggers scrape"), DmgSkid.bActive && DmgSkid.Intensity > 0.02f);

        TourSound::FVoice VoiceUndmg(Rate), VoiceDmg(Rate);
        TourSound::FFrame FUndmg = MakeBaseFrame(230.f, TourSound::EVehicleProfile::GT3_V10);
        FUndmg.BusSoloMask = BusBit(TourSound::EAudioBus::AeroWind);
        TourSound::FFrame FDmg = FUndmg;
        FDmg.DamageFrontAero = 0.85f;
        FDmg.DamageRearAero = 0.70f;
        const FRenderMetrics MUndmg = MeasureRender(VoiceUndmg, FUndmg, 20, 40);
        const FRenderMetrics MDmg   = MeasureRender(VoiceDmg, FDmg, 20, 40);
        const double AeroHfGainDb = 20.0 * FMath::LogX(10.0, FMath::Max(MDmg.HighRms, 1e-7) / FMath::Max(MUndmg.HighRms, 1e-7));
        TestEqual(TEXT("T2: Undamaged aero damage env exact 0"), VoiceUndmg.GetAeroDamageEnv(), 0.f);
        TestTrue(FString::Printf(TEXT("T2: Aero damage raises HF vortex/flutter (env=%.3f, HF=+%.2f dB)"), VoiceDmg.GetAeroDamageEnv(), AeroHfGainDb),
            VoiceDmg.GetAeroDamageEnv() > 0.45f && AeroHfGainDb > 1.0);

        TourSound::FVoice VoiceSuspL(Rate), VoiceSuspR(Rate), VoiceSuspNone(Rate);
        TourSound::FFrame FSuspBase = MakeBaseFrame(160.f, TourSound::EVehicleProfile::GT3_V10);
        FSuspBase.BusSoloMask = BusBit(TourSound::EAudioBus::TiresAndSurface);
        for (int32 I = 0; I < 4; ++I) { FSuspBase.Wheel.KerbFraction[I] = 0.6f; FSuspBase.Wheel.SuspVelMps[I] = 0.85f; }
        TourSound::FFrame FSuspL = FSuspBase; FSuspL.DamageCornerSusp[0] = 0.90f; FSuspL.DamageCornerSusp[2] = 0.65f;
        TourSound::FFrame FSuspR = FSuspBase; FSuspR.DamageCornerSusp[1] = 0.90f; FSuspR.DamageCornerSusp[3] = 0.65f;
        const FRenderMetrics MSNone = MeasureRender(VoiceSuspNone, FSuspBase, 15, 35);
        const FRenderMetrics MSL    = MeasureRender(VoiceSuspL, FSuspL, 15, 35);
        const FRenderMetrics MSR    = MeasureRender(VoiceSuspR, FSuspR, 15, 35);
        TestEqual(TEXT("T2: Undamaged corner susp env exact 0"), VoiceSuspNone.GetSuspDamageEnv(), 0.f);
        TestTrue(FString::Printf(TEXT("T2: Directional damaged susp L/R pan (L:%.4f/%.4f R:%.4f/%.4f env=%.3f)"),
            MSL.RmsL, MSL.RmsR, MSR.RmsL, MSR.RmsR, VoiceSuspL.GetSuspDamageEnv()),
            MSL.RmsL > MSL.RmsR && MSR.RmsR > MSR.RmsL && VoiceSuspL.GetSuspDamageEnv() > 0.25f && MSL.Rms > MSNone.Rms);
    }

    // T3: Physics 1.6 Real Wind / Air Density / Standstill Wind + Activated AeroRideHeightFrontM
    {
        TourSound::FVoice VCalm(Rate), VHead(Rate), VTail(Rate), VDense(Rate), VAlt(Rate);
        TourSound::FFrame FCalm = MakeBaseFrame(180.f, TourSound::EVehicleProfile::GT3_Flat6);
        FCalm.BusSoloMask = BusBit(TourSound::EAudioBus::AeroWind);
        FCalm.RelativeAirSpeedMps = 50.f;
        TourSound::FFrame FHead = FCalm; FHead.RelativeAirSpeedMps = 68.f; FHead.WindGustAlpha = 0.65f;
        TourSound::FFrame FTail = FCalm; FTail.RelativeAirSpeedMps = 36.f;
        TourSound::FFrame FDense = FCalm; FDense.AirDensityRatio = 1.15f;
        TourSound::FFrame FAlt   = FCalm; FAlt.AirDensityRatio   = 0.84f;
        const FRenderMetrics MCalm  = MeasureRender(VCalm, FCalm, 18, 35);
        const FRenderMetrics MHead  = MeasureRender(VHead, FHead, 18, 35);
        const FRenderMetrics MTail  = MeasureRender(VTail, FTail, 18, 35);
        const FRenderMetrics MDense = MeasureRender(VDense, FDense, 18, 35);
        const FRenderMetrics MAlt   = MeasureRender(VAlt, FAlt, 18, 35);
        TestTrue(FString::Printf(TEXT("T3: Real RelativeAirSpeed ordering Tail(%.4f) < Calm(%.4f) < Head(%.4f)"), MTail.Rms, MCalm.Rms, MHead.Rms),
            MTail.Rms < MCalm.Rms * 0.85 && MHead.Rms > MCalm.Rms * 1.25);
        TestTrue(FString::Printf(TEXT("T3: AirDensityRatio scaling Alt(%.4f) < Dense(%.4f)"), MAlt.Rms, MDense.Rms),
            MDense.Rms > MAlt.Rms * 1.20);

        TourSound::FVoice VStillCalm(Rate), VStillWind(Rate);
        TourSound::FFrame FStillCalm = MakeBaseFrame(0.f, TourSound::EVehicleProfile::GT3_Flat6);
        FStillCalm.BusSoloMask = BusBit(TourSound::EAudioBus::AeroWind);
        FStillCalm.RelativeAirSpeedMps = 0.f;
        TourSound::FFrame FStillWind = FStillCalm;
        FStillWind.RelativeAirSpeedMps = 18.f; FStillWind.AmbientCrosswindMps = 18.f; FStillWind.WindGustAlpha = 0.80f;
        const FRenderMetrics MStillC = MeasureRender(VStillCalm, FStillCalm, 15, 30);
        const FRenderMetrics MStillW = MeasureRender(VStillWind, FStillWind, 15, 30);
        TestTrue(FString::Printf(TEXT("T3: Standstill strong wind howl > calm (%.5f vs %.5f)"), MStillW.Rms, MStillC.Rms),
            MStillW.Rms > MStillC.Rms * 2.0);

        TourSound::FVoice VRideHi(Rate), VRideLo(Rate);
        TourSound::FFrame FRideHi = MakeBaseFrame(240.f, TourSound::EVehicleProfile::GT3_Flat6);
        FRideHi.BusSoloMask = BusBit(TourSound::EAudioBus::AeroWind);
        FRideHi.AeroRideHeightFrontM = 0.080f;
        TourSound::FFrame FRideLo = FRideHi;
        FRideLo.AeroRideHeightFrontM = 0.018f;
        const FRenderMetrics MRHi = MeasureRender(VRideHi, FRideHi, 20, 35);
        const FRenderMetrics MRLo = MeasureRender(VRideLo, FRideLo, 20, 35);
        TestEqual(TEXT("T3: RideHeight 80 mm exact 0 floor-seal env"), VRideHi.GetGroundEffectSealEnv(), 0.f);
        TestTrue(FString::Printf(TEXT("T3: RideHeight 18 mm activates floor-seal surge (env=%.3f, LowRms %.4f vs %.4f)"),
            VRideLo.GetGroundEffectSealEnv(), MRLo.LowRms, MRHi.LowRms),
            VRideLo.GetGroundEffectSealEnv() > 0.55f && MRLo.LowRms > MRHi.LowRms * 1.15);
    }

    // T4: BackfireTriggerKind 4-State Differentiation
    {
        auto CaptureBackfire = [&](uint8 Kind, double& OutRms, double& OutHiRatio) -> uint8
        {
            TourSound::FVoice V(Rate);
            TourSound::FFrame F = MakeBaseFrame(190.f, TourSound::EVehicleProfile::GT3_V10);
            F.Engine = 1.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f;
            F.ExhaustHeat = 0.90f; F.Rpm = 6800.f;
            float Buf[Block * 2];
            for (int32 W = 0; W < 12; ++W) V.Render(F, Buf, Block);
            F.BackfireEventId = 1u;
            F.BackfireTriggerKind = Kind;
            F.BackfireIntensity = 1.0f;
            const FRenderMetrics M = MeasureRender(V, F, 0, 14);
            OutRms = M.Rms;
            OutHiRatio = M.HighRms / FMath::Max(M.LowRms, 1e-6);
            return V.GetLastBackfireTriggerKind();
        };
        double RmsUp = 0, HiUp = 0, RmsDn = 0, HiDn = 0, RmsLift = 0, HiLift = 0, RmsLim = 0, HiLim = 0;
        TestEqual(TEXT("T4: Kind=1 UpshiftCut tracked"), CaptureBackfire(1u, RmsUp, HiUp), uint8(1u));
        TestEqual(TEXT("T4: Kind=2 DownshiftBlip tracked"), CaptureBackfire(2u, RmsDn, HiDn), uint8(2u));
        TestEqual(TEXT("T4: Kind=3 LiftOffOverrun tracked"), CaptureBackfire(3u, RmsLift, HiLift), uint8(3u));
        TestEqual(TEXT("T4: Kind=4 LimiterCutPop tracked"), CaptureBackfire(4u, RmsLim, HiLim), uint8(4u));
        TestTrue(FString::Printf(TEXT("T4: Backfire 4-state differentiation (Up=%.4f Dn=%.4f LiftHi=%.3f LimHi=%.3f)"),
            RmsUp, RmsDn, HiLift, HiLim),
            RmsUp > RmsDn && HiLim > HiLift);
    }

    // T5: 8x8 Hadamard FDN Asymmetric Walls & Exact Silence Bypass
    {
        TourSound::FVoice VSil(Rate);
        TourSound::FFrame FSil;
        FSil.ResetId = 99u;
        FSil.Master = 1.f; FSil.Engine = 0.f; FSil.Wind = 0.f; FSil.Tires = 0.f; FSil.Brakes = 0.f; FSil.Rivals = 0.f; FSil.Ambience = 1.f;
        FSil.BusSoloMask = BusBit(TourSound::EAudioBus::AmbienceReverbBus);
        const FRenderMetrics MSil = MeasureRender(VSil, FSil, 2, 16);
        TestTrue(FString::Printf(TEXT("T5: FDN exact 0.0 on silence (pk=%.8f)"), MSil.Peak), MSil.Peak < 1e-6);

        TourSound::FVoice VLeft(Rate), VRight(Rate);
        TourSound::FFrame FLeft = MakeBaseFrame(230.f, TourSound::EVehicleProfile::GT3_Flat6);
        FLeft.BusSoloMask = BusBit(TourSound::EAudioBus::AmbienceReverbBus);
        FLeft.SpatialZone = TourSound::ESpatialZoneKind::ConcreteWall;
        FLeft.WallDistanceM = 1.6f; FLeft.WallPan = -0.9f;
        FLeft.LeftWallDistanceM = 1.5f; FLeft.RightWallDistanceM = 45.f;

        TourSound::FFrame FRight = FLeft;
        FRight.WallPan = 0.9f;
        FRight.LeftWallDistanceM = 45.f; FRight.RightWallDistanceM = 1.5f;

        const FRenderMetrics ML = MeasureRender(VLeft, FLeft, 24, 48);
        const FRenderMetrics MR = MeasureRender(VRight, FRight, 24, 48);
        TestTrue(FString::Printf(TEXT("T5: Asymmetric wall early reflection stereo flip (LWall L/R=%.4f/%.4f, RWall L/R=%.4f/%.4f)"),
            ML.RmsL, ML.RmsR, MR.RmsL, MR.RmsR),
            ML.RmsL > ML.RmsR * 1.12 && MR.RmsR > MR.RmsL * 1.12);
    }

    // T6: Wet Road Specular Reflection Cutoff Lift (4.2 -> 5.4 kHz) & HF Gain
    {
        TourSound::FVoice VDry(Rate), VWet(Rate);
        TourSound::FFrame FDry = MakeBaseFrame(220.f, TourSound::EVehicleProfile::GT3_V10);
        FDry.BusSoloMask = BusBit(TourSound::EAudioBus::AmbienceReverbBus);
        FDry.SpatialZone = TourSound::ESpatialZoneKind::Open;
        FDry.TrackWetnessGlobal = 0.f;
        FDry.LeftWallDistanceM = 3.5f; FDry.RightWallDistanceM = 3.5f;

        TourSound::FFrame FWet = FDry;
        FWet.TrackWetnessGlobal = 0.92f;
        const FRenderMetrics MDry = MeasureRender(VDry, FDry, 24, 48);
        const FRenderMetrics MWet = MeasureRender(VWet, FWet, 24, 48);
        TestTrue(FString::Printf(TEXT("T6: Wet specular lifts early cutoff (Dry=%.0f Hz -> Wet=%.0f Hz) and HF energy (%.5f -> %.5f)"),
            VDry.GetFdnEarlyCutoffHz(), VWet.GetFdnEarlyCutoffHz(), MDry.HighRms, MWet.HighRms),
            VWet.GetFdnEarlyCutoffHz() > VDry.GetFdnEarlyCutoffHz() + 800.f && MWet.HighRms > MDry.HighRms * 1.08);
    }

    // T7: Door-to-Door (< 6.0 m) Close Hero Near-Field Low Pressure & Far-Ear ILD Head Shadow
    {
        TourSound::FVoice VNear(Rate), VFar(Rate);
        TourSound::FFrame FBase = MakeBaseFrame(215.f, TourSound::EVehicleProfile::GT3_V10);
        FBase.BusSoloMask = BusBit(TourSound::EAudioBus::RivalPowertrain);
        FBase.NumRivals = 1;
        TourSound::FRivalFrame& RF = FBase.RivalSlots[0];
        RF = {}; RF.CarIndex = 42; RF.Profile = TourSound::EVehicleProfile::GT3_V8_AMG;
        RF.Pan = -0.88f; RF.FrontDot = 0.10f; RF.ExhaustDot = 0.40f;
        RF.SpeedKph = 218.f; RF.Rpm = 6600.f; RF.RedlineRpm = 7500.f; RF.Gear = 5;
        RF.Throttle = 0.95f; RF.EngineTorqueNorm = 0.92f; RF.bPhysicsGearbox = true;

        TourSound::FFrame FNear = FBase; FNear.RivalSlots[0].DistanceM = 2.4f;
        TourSound::FFrame FFar  = FBase; FFar.RivalSlots[0].DistanceM  = 6.4f; // >= 6.0 m strict bypass
        const FRenderMetrics MNear = MeasureRender(VNear, FNear, 24, 48);
        const FRenderMetrics MFar  = MeasureRender(VFar, FFar, 24, 48);
        const double NearLowRatio = MNear.LowRms / FMath::Max(MNear.Rms, 1e-6);
        const double FarLowRatio  = MFar.LowRms / FMath::Max(MFar.Rms, 1e-6);
        // Far ear is R because Pan = -0.88 (source on left); ILD reduces HighRmsR / RmsR more strongly when near.
        const double NearFarEarHfRatio = MNear.HighRmsR / FMath::Max(MNear.RmsR, 1e-6);
        const double FarFarEarHfRatio  = MFar.HighRmsR / FMath::Max(MFar.RmsR, 1e-6);
        TestTrue(FString::Printf(TEXT("T7: Door-to-door <6m low-end pressure (%.3f vs %.3f) and far-ear ILD (%.3f vs %.3f)"),
            NearLowRatio, FarLowRatio, NearFarEarHfRatio, FarFarEarHfRatio),
            NearLowRatio > FarLowRatio * 1.05 && NearFarEarHfRatio < FarFarEarHfRatio * 0.98);
    }

    // T8: 3-Band Psychoacoustic HDR Priority Sidechain (Surgical 1.5-3.0 dB, Solo Bypass)
    {
        TourSound::FVoice VHdr(Rate), VSolo(Rate);
        TourSound::FFrame FDense = MakeBaseFrame(228.f, TourSound::EVehicleProfile::GT3_V10);
        FDense.RainIntensity = 0.85f; FDense.TrackWetnessGlobal = 0.88f;
        FDense.NumRivals = TourSound::MaxRivals;
        for (int32 R = 0; R < TourSound::MaxRivals; ++R)
        {
            TourSound::FRivalFrame& RF = FDense.RivalSlots[R];
            RF = {}; RF.CarIndex = 20 + R;
            RF.Profile = (R % 2 == 0) ? TourSound::EVehicleProfile::GT3_V8_AMG : TourSound::EVehicleProfile::GT3_Flat6;
            RF.DistanceM = (R == 0) ? 2.8f : (8.f + 5.f * float(R));
            RF.Pan = (R == 0) ? -0.80f : (-0.6f + 0.2f * float(R));
            RF.FrontDot = 0.2f; RF.ExhaustDot = 0.6f;
            RF.SpeedKph = 230.f; RF.Rpm = 7200.f; RF.Gear = 5; RF.Throttle = 0.94f; RF.bPhysicsGearbox = true; RF.WetSpray = 0.8f;
        }
        float Buf[Block * 2];
        for (int32 W = 0; W < 16; ++W) VHdr.Render(FDense, Buf, Block);
        FDense.NumImpacts = 1;
        FDense.ImpactEvents[0] = {1u, TourSound::EImpactMaterial::CarToCar, 0.92f, -0.65f, 2.0f, 0.4f, 1300.f};
        FDense.BackfireEventId = 1u; FDense.BackfireTriggerKind = 1u; FDense.BackfireIntensity = 1.0f;
        float MaxSubDb = 0.f, MaxMidDb = 0.f, MaxPresDb = 0.f;
        for (int32 B = 0; B < 24; ++B)
        {
            if (B > 0) FDense.NumImpacts = 0;
            VHdr.Render(FDense, Buf, Block);
            MaxSubDb  = FMath::Max(MaxSubDb,  -VHdr.GetHdrSubDuckDb());
            MaxMidDb  = FMath::Max(MaxMidDb,  -VHdr.GetHdrMidDuckDb());
            MaxPresDb = FMath::Max(MaxPresDb, -VHdr.GetHdrPresDuckDb());
        }
        TestTrue(FString::Printf(TEXT("T8: 3-band HDR surgical ducking active & bounded (Sub=%.2f, Mid=%.2f, Pres=%.2f dB)"),
            MaxSubDb, MaxMidDb, MaxPresDb),
            MaxSubDb > 0.4f && MaxSubDb <= 3.1f && MaxMidDb > 0.4f && MaxMidDb <= 3.1f && MaxPresDb > 0.4f && MaxPresDb <= 3.1f);

        TourSound::FFrame FSolo = FDense;
        FSolo.BusSoloMask = BusBit(TourSound::EAudioBus::AeroWind);
        MeasureRender(VSolo, FSolo, 12, 16);
        TestTrue(TEXT("T8: HDR sidechain bypassed when soloing bus"),
            FMath::Abs(VSolo.GetHdrSubDuckDb()) < 0.01f && FMath::Abs(VSolo.GetHdrMidDuckDb()) < 0.01f && FMath::Abs(VSolo.GetHdrPresDuckDb()) < 0.01f);
    }

    // T9: SU7 EV Dry Baseline Neutrality & NaN/Inf Resilience
    {
        TourSound::FVoice VEv(Rate);
        TourSound::FFrame FEv = MakeBaseFrame(185.f, TourSound::EVehicleProfile::EV_SU7Ultra);
        FEv.MotorRpm = 14800.f; FEv.MotorLoad = 0.72f;
        const FRenderMetrics MEv = MeasureRender(VEv, FEv, 16, 32);
        TestTrue(TEXT("T9: SU7 EV dry finite & Wave 2.0-A damage/seal neutral"),
            MEv.bAllFinite && MEv.Peak < 0.885 && MEv.Dc < 0.001
            && VEv.GetAeroDamageEnv() == 0.f && VEv.GetSuspDamageEnv() == 0.f && VEv.GetGroundEffectSealEnv() == 0.f);

        TourSound::FVoice VNan(Rate);
        TourSound::FFrame FNan = MakeBaseFrame(210.f, TourSound::EVehicleProfile::GT3_V10);
        const float NanVal = std::numeric_limits<float>::quiet_NaN();
        const float InfVal = std::numeric_limits<float>::infinity();
        FNan.DamageFrontAero = NanVal; FNan.DamageRearAero = InfVal;
        for (int32 I = 0; I < 4; ++I) FNan.DamageCornerSusp[I] = (I & 1) ? NanVal : -InfVal;
        FNan.RelativeAirSpeedMps = NanVal; FNan.AmbientCrosswindMps = InfVal;
        FNan.AirDensityRatio = NanVal; FNan.LeftWallDistanceM = NanVal; FNan.RightWallDistanceM = InfVal;
        const FRenderMetrics MNan = MeasureRender(VNan, FNan, 12, 24);
        TestTrue(FString::Printf(TEXT("T9: NaN/Inf injection 100%% finite (pk=%.4f |dc|=%.6f)"), MNan.Peak, MNan.Dc),
            MNan.bAllFinite && MNan.Peak < 0.885 && MNan.Dc < 0.001);
    }

    // T10: Full-Load 8-Car Wet Spa CPU & Headroom Guardrail (<= 0.45 ms / 512 frames)
    {
        TourSound::FVoice VBench(Rate);
        TourSound::FFrame F = MakeBaseFrame(232.f, TourSound::EVehicleProfile::GT3_V10);
        F.Hood = 1.f; F.Rpm = 7850.f; F.Gear = 5; F.Throttle = 0.95f;
        F.RainIntensity = 0.88f; F.TrackWetnessGlobal = 0.90f; F.RainWindSpeedMps = 11.5f;
        F.DraftSprayExposure = 0.65f; F.WindGustAlpha = 0.55f;
        F.ExhaustHeat = 0.86f; F.ChassisStiffnessNorm = 30000.f / 35000.f;
        F.DrivelineTwistVelRadS = 0.65f;
        F.SpatialZone = TourSound::ESpatialZoneKind::ConcreteWall;
        F.WallDistanceM = 2.2f; F.WallPan = -0.82f; F.WallMaxDistM = 10.f;
        F.LeftWallDistanceM = 2.0f; F.RightWallDistanceM = 14.f;
        F.AeroDraft = 0.68f; F.AeroYawRad = 0.045f; F.AeroRideHeightFrontM = 0.022f;
        F.LsdLockTorqueNorm = 0.60f;
        F.DamageFrontAero = 0.45f; F.DamageCornerSusp[0] = 0.40f;
        F.RelativeAirSpeedMps = 72.f; F.AmbientCrosswindMps = 9.f; F.AirDensityRatio = 1.06f;
        F.bPerWheelWetnessAuthoritative = 1u;
        for (int32 I = 0; I < 4; ++I)
        {
            F.Wheel.SurfaceKind[I] = 1; F.Wheel.WheelWetness[I] = 0.90f; F.Wheel.WheelWaterDepthMm[I] = 3.2f;
            F.Wheel.LoadN[I] = 4400.f; F.Wheel.SlipAngleRad[I] = FMath::DegreesToRadians(0.85f * 7.5f);
            F.Wheel.CombinedSlipNorm[I] = 0.85f; F.Wheel.BumpStopForceN[I] = 3600.f; F.Wheel.SuspVelMps[I] = 0.72f;
        }
        static constexpr TourSound::EVehicleProfile Pack[7] = {
            TourSound::EVehicleProfile::GT3_Flat6, TourSound::EVehicleProfile::GT3_V8_AMG,
            TourSound::EVehicleProfile::GT3_TurboI6_BmwM4, TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S,
            TourSound::EVehicleProfile::GT3_V8_AMG, TourSound::EVehicleProfile::GT3_Flat6,
            TourSound::EVehicleProfile::EV_SU7Ultra
        };
        F.NumRivals = TourSound::MaxRivals;
        for (int32 R = 0; R < TourSound::MaxRivals; ++R)
        {
            TourSound::FRivalFrame& RF = F.RivalSlots[R];
            RF = {}; RF.CarIndex = 80 + R; RF.Profile = Pack[R];
            RF.DistanceM = (R == 0) ? 3.2f : (6.5f + 5.5f * float(R));
            RF.Pan = (R % 2) ? 0.68f : -0.68f;
            RF.FrontDot = (R == 0) ? 0.15f : 0.42f; RF.ExhaustDot = 0.78f;
            RF.SpeedKph = 234.f; RF.Rpm = 7650.f; RF.Gear = 5;
            RF.Throttle = 0.94f; RF.bPhysicsGearbox = TourSound::IsGt3IceProfile(Pack[R]);
            RF.MotorRpm = 18500.f; RF.MotorLoad = 0.85f; RF.TireScrub = 0.45f; RF.WetSpray = 0.82f; RF.PuddleDepthMm = 2.4f;
        }
        float Buf[Block * 2];
        for (int32 W = 0; W < 30; ++W) VBench.Render(F, Buf, Block);
        constexpr int32 BenchBlocks = 240;
        double Peak = 0.0, SumDc = 0.0;
        float MinLim = 1.f;
        const double T0 = FPlatformTime::Seconds();
        for (int32 B = 0; B < BenchBlocks; ++B)
        {
            F.DrivelineTwistVelRadS = 0.65f * FMath::Sin(float(B) * 0.4f);
            if ((B % 48) == 0) { F.BackfireEventId = uint32(B / 48 + 1); F.BackfireTriggerKind = uint8((B / 48) % 4 + 1); F.BackfireIntensity = 0.85f; }
            VBench.Render(F, Buf, Block);
            MinLim = FMath::Min(MinLim, VBench.GetMasterLimiterGain());
            for (int32 I = 0; I < Block; ++I)
            {
                Peak = FMath::Max(Peak, double(FMath::Max(FMath::Abs(Buf[I * 2]), FMath::Abs(Buf[I * 2 + 1]))));
                SumDc += 0.5 * (double(Buf[I * 2]) + double(Buf[I * 2 + 1]));
            }
        }
        const double ElapsedMs = (FPlatformTime::Seconds() - T0) * 1000.0;
        const double MsPerBlock = ElapsedMs / double(BenchBlocks);
        const double DcAbs = FMath::Abs(SumDc / double(BenchBlocks * Block));
        AddInfo(FString::Printf(TEXT("T10 Audio 2.0 Wave 2.0-A Full-Load 8-Car Wet Spa: %.3f ms / 512 frames (pk=%.4f, |dc|=%.6f, minLim=%.3f, hdr=%.2f/%.2f/%.2f dB)"),
            MsPerBlock, Peak, DcAbs, MinLim, VBench.GetHdrSubDuckDb(), VBench.GetHdrMidDuckDb(), VBench.GetHdrPresDuckDb()));
        TestTrue(FString::Printf(TEXT("T10: CPU <= 0.45 ms/512 (got %.3f ms)"), MsPerBlock), MsPerBlock <= 0.45);
        TestTrue(FString::Printf(TEXT("T10: Peak < 0.885 (got %.4f)"), Peak), Peak < 0.885);
        TestTrue(FString::Printf(TEXT("T10: |DC| < 0.001 (got %.6f)"), DcAbs), DcAbs < 0.001);
        TestTrue(FString::Printf(TEXT("T10: MinLim >= 0.78 (got %.3f)"), MinLim), MinLim >= 0.78f);
    }

    return true;
}

// =============================================================================
// Audio 2.0 Wave 2.0-A 10-Clip AFTER Audition Capture (Exact Parity with BEFORE)
// =============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio20WaveAAfterCaptureTest, "UnrealTour.Audio.Audio20WaveAAfterCapture",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio20WaveAAfterCaptureTest::RunTest(const FString&)
{
    using namespace TourAudio20WaveADetail;
    constexpr int32 Rate = 48000;
    constexpr int32 Block = 512;
    const FString OutDir = TEXT("C:/Users/suun/AppData/Roaming/orca/chat-scratch/842c5d966c8e8b331ba5cfd47e24daaf/audio20_wave2a_audition");
    IFileManager::Get().MakeDirectory(*OutDir, true);

    auto RenderClip = [&](const TCHAR* Name, double Seconds, TFunctionRef<void(TourSound::FFrame&, double)> Script)
    {
        TourSound::FVoice Voice{float(Rate)};
        TourSound::FFrame Frame;
        const int32 Total = int32(FMath::RoundToDouble(Seconds * Rate));
        TArray<int16> Pcm;
        Pcm.Reserve(Total * 2);
        float Buf[Block * 2];
        for (int32 W = 0; W < 12; ++W)
        {
            Script(Frame, 0.0);
            Voice.Render(Frame, Buf, Block);
        }
        float Peak = 0.f;
        for (int32 At = 0; At < Total; At += Block)
        {
            const int32 Chunk = FMath::Min(Block, Total - At);
            const double T = double(At) / double(Rate);
            Script(Frame, T);
            Voice.Render(Frame, Buf, Chunk);
            for (int32 I = 0; I < Chunk; ++I)
            {
                const float L = Buf[I * 2], R = Buf[I * 2 + 1];
                Peak = FMath::Max(Peak, FMath::Max(FMath::Abs(L), FMath::Abs(R)));
                Pcm.Add(int16(FMath::RoundToInt(FMath::Clamp(L, -1.f, 1.f) * 32767.f)));
                Pcm.Add(int16(FMath::RoundToInt(FMath::Clamp(R, -1.f, 1.f) * 32767.f)));
            }
        }
        const FString Path = FPaths::Combine(OutDir, FString(Name) + TEXT("_AFTER.wav"));
        WriteStereoWav48k(Path, Pcm, Rate);
        TestTrue(FString::Printf(TEXT("After %s saved (pk=%.4f)"), Name, Peak), Peak < 0.885f && IFileManager::Get().FileExists(*Path));
    };

    // 01: Physics 1.6 Aero Damage + Suspension Rattle + Lowered Floor Scrape Threshold
    RenderClip(TEXT("01_Physics16_AeroDamage_And_SuspRattle"), 7.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseFrame(225.f, TourSound::EVehicleProfile::GT3_V10);
        F.Hood = 1.f; F.Engine = 0.30f; F.Wind = 1.0f; F.Tires = 1.0f; F.Impacts = 1.0f; F.Ambience = 0.2f;
        F.Rpm = 6800.f; F.Gear = 5;
        F.DamageFrontAero = 0.85f;
        F.DamageRearAero = 0.60f;
        F.DamageCornerSusp[0] = 0.88f;
        F.DamageCornerSusp[3] = 0.72f;
        const bool bKerb = (T >= 2.0 && T < 3.0) || (T >= 4.5 && T < 5.3);
        const bool bBottom = (T >= 3.2 && T < 4.2);
        F.Wheel.FloorBottomingForceN = bBottom ? 520.f : 0.f;
        for (int32 I = 0; I < 4; ++I)
        {
            F.Wheel.KerbFraction[I] = bKerb ? ((I == 0 || I == 3) ? 0.90f : 0.25f) : 0.f;
            F.Wheel.SuspVelMps[I] = bKerb ? 0.78f : 0.05f;
            F.Wheel.BumpStopForceN[I] = bKerb ? 1200.f : 0.f;
        }
    });

    // 02: Physics 1.6 Real Wind / Crosswind / Density + AeroRideHeightFrontM Ground-Effect Seal
    RenderClip(TEXT("02_Physics16_RealWind_Crosswind_And_RideHeight"), 7.0, [](TourSound::FFrame& F, double T)
    {
        const float Kph = (T < 1.5) ? 0.f : FMath::Lerp(60.f, 265.f, FMath::Clamp(float((T - 1.5) / 5.0), 0.f, 1.f));
        F = MakeBaseFrame(Kph, TourSound::EVehicleProfile::GT3_Flat6);
        F.Hood = 1.f; F.Engine = 0.25f; F.Tires = 0.25f; F.Wind = 1.0f; F.Ambience = 0.2f;
        F.Rpm = 1400.f + Kph * 26.f; F.Gear = FMath::Clamp(1 + int32(Kph / 45.f), 1, 6);
        F.WindGustAlpha = 0.55f + 0.35f * FMath::Sin(float(T * 2.2));
        F.AeroYawRad = 0.02f;
        F.RelativeAirSpeedMps = (Kph / 3.6f) + 14.5f;
        F.AmbientCrosswindMps = 13.5f * FMath::Sin(float(T * 1.1) + 0.6f);
        F.AirDensityRatio = 1.10f;
        F.AeroRideHeightFrontM = (T >= 4.2 && T < 6.0) ? FMath::Lerp(0.048f, 0.015f, float((T - 4.2) / 1.8)) : 0.058f;
        F.Wheel.FloorBottomingForceN = (T >= 5.6 && T < 6.2) ? 950.f : 0.f;
    });

    // 03: BackfireTriggerKind 4-State Differentiation
    {
        uint32 Seq = 0u;
        RenderClip(TEXT("03_BackfireTriggerKind_4States_GT3"), 8.0, [&](TourSound::FFrame& F, double T)
        {
            const bool bAmg = (T >= 4.0);
            const double LocalT = bAmg ? (T - 4.0) : T;
            F = MakeBaseFrame(195.f, bAmg ? TourSound::EVehicleProfile::GT3_V8_AMG : TourSound::EVehicleProfile::GT3_V10);
            F.ResetId = bAmg ? 2u : 1u;
            F.Hood = 0.f; F.Engine = 0.65f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.35f;
            F.ExhaustHeat = 0.88f;
            const int32 Slot = FMath::Clamp(int32(LocalT / 0.95), 0, 3);
            const uint8 Kind = uint8(Slot + 1);
            F.Rpm = (Kind == 4u) ? (bAmg ? 7450.f : 8450.f) : (Kind == 3u ? 5800.f : 6900.f);
            F.Throttle = (Kind == 3u) ? 0.0f : 0.90f;
            F.EngineThrottleActual = F.Throttle;
            F.SignedDrivelineTorqueNorm = (Kind == 3u) ? -0.65f : 0.82f;
            const uint32 WantSeq = uint32((bAmg ? 4 : 0) + Slot + 1);
            const double SlotOff = LocalT - double(Slot) * 0.95;
            if (SlotOff >= 0.15 && Seq < WantSeq) { Seq = WantSeq; }
            F.BackfireEventId = Seq;
            F.BackfireTriggerKind = Kind;
            F.BackfireIntensity = 0.92f;
        });
    }

    // 04: 8x8 Hadamard FDN Asymmetric Walls & Multi-Zone Canyon Sweep
    RenderClip(TEXT("04_FDN8x8_AsymmetricWalls_CanyonSweep"), 8.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseFrame(235.f, TourSound::EVehicleProfile::GT3_Flat6);
        F.Hood = 0.f; F.Engine = 0.55f; F.Tires = 0.35f; F.Wind = 0.15f; F.Brakes = 0.f; F.Ambience = 1.0f;
        F.Rpm = 7900.f; F.Gear = 5; F.Throttle = 0.95f;
        if (T < 2.0)
        {
            F.SpatialZone = TourSound::ESpatialZoneKind::ConcreteWall;
            F.WallDistanceM = 1.6f; F.WallPan = -0.92f; F.WallMaxDistM = 10.f; F.UnderpassReverbBoost = 0.10f;
            F.LeftWallDistanceM = 1.6f; F.RightWallDistanceM = 36.f;
        }
        else if (T < 4.0)
        {
            F.SpatialZone = TourSound::ESpatialZoneKind::ArmcoBarrier;
            F.WallDistanceM = 1.9f; F.WallPan = 0.08f; F.WallMaxDistM = 10.f; F.UnderpassReverbBoost = 0.12f;
            F.LeftWallDistanceM = 2.0f; F.RightWallDistanceM = 2.3f;
        }
        else if (T < 6.0)
        {
            F.SpatialZone = TourSound::ESpatialZoneKind::Grandstand;
            F.WallDistanceM = 4.2f; F.WallPan = 0.78f; F.WallMaxDistM = 10.f; F.UnderpassReverbBoost = 0.16f;
            F.LeftWallDistanceM = 26.f; F.RightWallDistanceM = 4.2f;
        }
        else
        {
            F.SpatialZone = TourSound::ESpatialZoneKind::UnderpassBridge;
            F.WallDistanceM = 2.0f; F.WallPan = 0.f; F.WallMaxDistM = 12.f; F.UnderpassReverbBoost = 0.25f;
            F.LeftWallDistanceM = 2.0f; F.RightWallDistanceM = 2.0f;
        }
    });

    // 05: Wet Road Specular Early Reflection (Dry -> Wet TrackWetnessGlobal)
    RenderClip(TEXT("05_WetRoad_SpecularReflection_SpaRain"), 7.0, [](TourSound::FFrame& F, double T)
    {
        const bool bWet = (T >= 3.5);
        F = MakeBaseFrame(225.f, TourSound::EVehicleProfile::GT3_V10);
        F.Hood = 0.f; F.Far = 0.45f; F.Engine = 0.55f; F.Tires = 0.65f; F.Wind = 0.20f; F.Ambience = 1.0f;
        F.Rpm = 7400.f; F.Gear = 5;
        F.SpatialZone = TourSound::ESpatialZoneKind::ArmcoBarrier;
        F.WallDistanceM = 3.2f; F.WallPan = -0.65f; F.WallMaxDistM = 10.f;
        F.LeftWallDistanceM = 3.2f; F.RightWallDistanceM = 11.5f;
        F.TrackWetnessGlobal = bWet ? 0.92f : 0.f;
        F.RainIntensity = bWet ? 0.45f : 0.f;
        for (int32 I = 0; I < 4; ++I)
        {
            F.Wheel.SurfaceKind[I] = bWet ? 1 : 0;
            F.Wheel.WheelWetness[I] = bWet ? 0.92f : 0.f;
            F.Wheel.WheelWaterDepthMm[I] = bWet ? 2.2f : 0.f;
        }
    });

    // 06: Door-to-Door < 6 m Close Hero Rival Proximity Pressure + ILD Head Shadow
    RenderClip(TEXT("06_DoorToDoor_CloseHero_ProximityAndILD"), 7.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseFrame(215.f, TourSound::EVehicleProfile::GT3_V10);
        F.Hood = 1.f; F.Engine = 0.35f; F.Tires = 0.20f; F.Wind = 0.20f; F.Ambience = 0.35f; F.Rivals = 1.0f;
        F.Rpm = 6900.f; F.Gear = 5;
        F.NumRivals = 1;
        TourSound::FRivalFrame& RF = F.RivalSlots[0];
        RF = {};
        RF.CarIndex = 77;
        RF.Profile = (T < 3.5) ? TourSound::EVehicleProfile::GT3_V8_AMG : TourSound::EVehicleProfile::GT3_Flat6;
        const double LocalT = (T < 3.5) ? T : (T - 3.5);
        RF.DistanceM = (LocalT < 2.2) ? 2.4f : FMath::Lerp(2.4f, 9.5f, float((LocalT - 2.2) / 1.3));
        RF.Pan = FMath::Lerp(-0.92f, 0.92f, FMath::Clamp(float(LocalT / 2.2), 0.f, 1.f));
        RF.FrontDot = 0.12f; RF.ExhaustDot = 0.35f;
        RF.SpeedKph = 218.f; RF.Rpm = (T < 3.5) ? 6800.f : 8300.f; RF.RedlineRpm = (T < 3.5) ? 7500.f : 9250.f;
        RF.Gear = 5; RF.Throttle = 0.96f; RF.EngineTorqueNorm = 0.92f; RF.bPhysicsGearbox = true;
    });

    // 07: 3-Band HDR Priority Sidechain over Dense 8-Car Wet Mix
    {
        uint32 ImpSeq = 0u, BfSeq = 0u;
        RenderClip(TEXT("07_HDR_3Band_PrioritySidechain_DenseMix"), 7.0, [&](TourSound::FFrame& F, double T)
        {
            F = MakeBaseFrame(228.f, TourSound::EVehicleProfile::GT3_V10);
            F.Hood = 0.f; F.Rpm = 7600.f; F.Gear = 5;
            F.RainIntensity = 0.85f; F.TrackWetnessGlobal = 0.88f; F.RainWindSpeedMps = 11.f;
            F.DraftSprayExposure = 0.55f; F.WindGustAlpha = 0.45f;
            F.LeftWallDistanceM = 3.5f; F.RightWallDistanceM = 12.f;
            for (int32 I = 0; I < 4; ++I)
            {
                F.Wheel.SurfaceKind[I] = 1; F.Wheel.WheelWetness[I] = 0.88f; F.Wheel.WheelWaterDepthMm[I] = 2.6f;
                F.Wheel.KerbFraction[I] = (T >= 4.2 && T < 5.0) ? 0.90f : 0.f;
            }
            F.NumRivals = TourSound::MaxRivals;
            for (int32 R = 0; R < TourSound::MaxRivals; ++R)
            {
                TourSound::FRivalFrame& RF = F.RivalSlots[R];
                RF = {}; RF.CarIndex = 30 + R;
                RF.Profile = (R % 2 == 0) ? TourSound::EVehicleProfile::GT3_V8_AMG : TourSound::EVehicleProfile::GT3_Flat6;
                RF.DistanceM = (R == 0) ? 3.2f : (10.f + 7.f * float(R));
                RF.Pan = (R == 0) ? -0.82f : (-0.7f + 0.25f * float(R));
                RF.FrontDot = (R == 0) ? 0.15f : 0.45f; RF.ExhaustDot = 0.65f;
                RF.SpeedKph = 230.f; RF.Rpm = 7200.f; RF.Gear = 5; RF.Throttle = 0.92f;
                RF.bPhysicsGearbox = true; RF.WetSpray = 0.78f;
            }
            if (T >= 1.4 && ImpSeq < 1u)
            {
                ImpSeq = 1u; F.NumImpacts = 1;
                F.ImpactEvents[0] = {ImpSeq, TourSound::EImpactMaterial::CarToCar, 0.82f, -0.70f, 2.2f, 0.4f, 1300.f};
            }
            else if (T >= 5.5 && ImpSeq < 2u)
            {
                ImpSeq = 2u; F.NumImpacts = 1;
                F.ImpactEvents[0] = {ImpSeq, TourSound::EImpactMaterial::HardBarrier, 0.88f, 0.78f, 2.4f, 0.5f, 1300.f};
            }
            if (T >= 2.8 && BfSeq < 1u) { BfSeq = 1u; }
            F.BackfireEventId = BfSeq; F.BackfireTriggerKind = 1u; F.BackfireIntensity = 1.0f;
        });
    }

    // 08: Rebuilt 18 Stage 3 Collision & Prop One-Shots
    {
        uint32 ImpId = 0u, PropId = 0u;
        RenderClip(TEXT("08_RebuiltWAVs_ImpactsAndProps_NoMachineGun"), 8.0, [&](TourSound::FFrame& F, double T)
        {
            F = MakeBaseFrame(120.f, TourSound::EVehicleProfile::GT3_V10);
            F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Rivals = 0.f; F.Ambience = 0.25f; F.Impacts = 1.0f;
            const int32 Step = int32(T / 0.42);
            const double Local = T - double(Step) * 0.42;
            if (Local < 0.04)
            {
                if (Step < 12 && ImpId < uint32(Step + 1))
                {
                    ImpId = uint32(Step + 1);
                    static constexpr TourSound::EImpactMaterial Mats[4] = {
                        TourSound::EImpactMaterial::CarToCar, TourSound::EImpactMaterial::HardBarrier,
                        TourSound::EImpactMaterial::ConcreteWall, TourSound::EImpactMaterial::TyreBarrier
                    };
                    F.NumImpacts = 1;
                    F.ImpactEvents[0] = {ImpId, Mats[Step / 3], 0.82f, -0.35f + 0.35f * float(Step % 3), 2.2f, 0.35f, 1300.f};
                }
                else if (Step >= 12 && Step < 18 && PropId < uint32(Step - 11))
                {
                    PropId = uint32(Step - 11);
                    F.NumPropImpacts = 1;
                    F.PropImpactEvents[0] = {PropId, (Step < 15) ? TourSound::EPropMaterial::MarkerBoard : TourSound::EPropMaterial::Cone, 0.85f, -0.3f + 0.3f * float(Step % 3), 2.5f};
                }
            }
        });
    }

    // 09: Rebuilt 4 Scrapes + 2 Road Loops + 4 Low-RPM GT3 Loops
    RenderClip(TEXT("09_RebuiltWAVs_Scrapes_RoadLoops_And_LowRpmGT3"), 8.0, [](TourSound::FFrame& F, double T)
    {
        if (T < 3.2)
        {
            F = MakeBaseFrame(160.f, TourSound::EVehicleProfile::GT3_V10);
            F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.2f; F.Impacts = 1.0f;
            const int32 S = int32(T / 0.8);
            static constexpr TourSound::EImpactMaterial SMats[4] = {
                TourSound::EImpactMaterial::HardBarrier, TourSound::EImpactMaterial::ConcreteWall,
                TourSound::EImpactMaterial::CarToCar, TourSound::EImpactMaterial::TyreBarrier
            };
            F.ScrapeContacts[S % 3] = {SMats[S], 0.78f, 38.f, (S % 2) ? 0.65f : -0.65f, 1.8f, true};
        }
        else if (T < 5.2)
        {
            F = MakeBaseFrame(135.f, TourSound::EVehicleProfile::GT3_V10);
            F.Engine = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.1f; F.Tires = 1.0f;
            const bool bGrass = (T >= 4.2);
            for (int32 I = 0; I < 4; ++I)
            {
                F.Wheel.SurfaceKind[I] = bGrass ? 3 : 0;
                F.Wheel.GrassFraction[I] = bGrass ? 1.f : 0.f;
                F.Wheel.OffTrackFraction[I] = bGrass ? 1.f : 0.f;
            }
        }
        else
        {
            const int32 Car = FMath::Clamp(int32((T - 5.2) / 0.93), 0, 2);
            const TourSound::EVehicleProfile P = (Car == 0) ? TourSound::EVehicleProfile::GT3_V10
                : ((Car == 1) ? TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S : TourSound::EVehicleProfile::GT3_Flat6);
            F = MakeBaseFrame(75.f, P);
            F.ResetId = uint32(Car + 10);
            F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.1f; F.Engine = 1.0f;
            F.Gear = 2;
            F.Rpm = (Car == 0) ? 1480.f : ((Car == 1) ? 1420.f : 3000.f);
            F.Throttle = 0.45f; F.EngineThrottleActual = 0.45f; F.EngineTorqueNorm = 0.42f;
        }
    });

    // 10: Full-Load 8-Car Wet Spa Guardrail
    {
        uint32 BfSeq = 0u;
        RenderClip(TEXT("10_FullLoad_8Car_WetSpa_Wave2A_Guardrail"), 8.0, [&](TourSound::FFrame& F, double T)
        {
            F = MakeBaseFrame(232.f, TourSound::EVehicleProfile::GT3_V10);
            F.Hood = (T >= 4.0) ? 1.f : 0.f;
            F.Rpm = 7850.f; F.Gear = 5; F.Throttle = 0.95f;
            F.RainIntensity = 0.88f; F.TrackWetnessGlobal = 0.90f; F.RainWindSpeedMps = 11.5f;
            F.DraftSprayExposure = 0.65f; F.WindGustAlpha = 0.55f;
            F.ExhaustHeat = 0.86f; F.ChassisStiffnessNorm = 30000.f / 35000.f;
            F.DrivelineTwistVelRadS = 0.65f * FMath::Sin(float(T * 95.0));
            F.SpatialZone = (T < 4.0) ? TourSound::ESpatialZoneKind::ForestCorridor : TourSound::ESpatialZoneKind::ConcreteWall;
            F.WallDistanceM = (T < 4.0) ? 12.f : 2.2f; F.WallPan = -0.82f; F.WallMaxDistM = 10.f;
            F.LeftWallDistanceM = (T < 4.0) ? 12.f : 2.0f; F.RightWallDistanceM = (T < 4.0) ? 16.f : 14.f;
            F.AeroDraft = 0.68f; F.AeroYawRad = 0.045f; F.AeroRideHeightFrontM = 0.024f;
            F.LsdLockTorqueNorm = 0.60f;
            F.DamageFrontAero = 0.35f; F.DamageCornerSusp[0] = 0.30f;
            F.RelativeAirSpeedMps = 72.f; F.AmbientCrosswindMps = 8.f; F.AirDensityRatio = 1.05f;
            F.bPerWheelWetnessAuthoritative = 1u;
            for (int32 I = 0; I < 4; ++I)
            {
                F.Wheel.SurfaceKind[I] = 1; F.Wheel.WheelWetness[I] = 0.90f; F.Wheel.WheelWaterDepthMm[I] = 3.2f;
                F.Wheel.LoadN[I] = 4400.f; F.Wheel.SlipAngleRad[I] = FMath::DegreesToRadians(0.85f * 7.5f);
                F.Wheel.CombinedSlipNorm[I] = 0.85f; F.Wheel.BumpStopForceN[I] = 3600.f; F.Wheel.SuspVelMps[I] = 0.72f;
            }
            if (int32(T / 1.5) > int32(BfSeq)) { BfSeq = uint32(T / 1.5); }
            F.BackfireEventId = BfSeq; F.BackfireTriggerKind = uint8((BfSeq % 4u) + 1u); F.BackfireIntensity = 0.85f;

            static constexpr TourSound::EVehicleProfile Pack[7] = {
                TourSound::EVehicleProfile::GT3_Flat6, TourSound::EVehicleProfile::GT3_V8_AMG,
                TourSound::EVehicleProfile::GT3_TurboI6_BmwM4, TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S,
                TourSound::EVehicleProfile::GT3_V8_AMG, TourSound::EVehicleProfile::GT3_Flat6,
                TourSound::EVehicleProfile::EV_SU7Ultra
            };
            F.NumRivals = TourSound::MaxRivals;
            for (int32 R = 0; R < TourSound::MaxRivals; ++R)
            {
                TourSound::FRivalFrame& RF = F.RivalSlots[R];
                RF = {}; RF.CarIndex = 80 + R; RF.Profile = Pack[R];
                RF.DistanceM = (R == 0) ? 3.2f : (6.5f + 5.5f * float(R));
                RF.Pan = (R % 2) ? 0.68f : -0.68f;
                RF.FrontDot = (R == 0) ? 0.16f : 0.42f; RF.ExhaustDot = 0.78f;
                RF.SpeedKph = 234.f; RF.Rpm = 7650.f; RF.Gear = 5;
                RF.Throttle = 0.94f; RF.bPhysicsGearbox = TourSound::IsGt3IceProfile(Pack[R]);
                RF.MotorRpm = 18500.f; RF.MotorLoad = 0.85f; RF.TireScrub = 0.45f; RF.WetSpray = 0.82f; RF.PuddleDepthMm = 2.4f;
            }
        });
    }

    return true;
}
#endif
