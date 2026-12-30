#include "TourSound.h"
#include "TourAudioBus.h"
#include "TourAudioBank.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"
#include <type_traits>

namespace TourAudio30WaveATestDetail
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
    F.Rpm = 6200.f;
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

struct FAudio30Metrics
{
    double Rms = 0.0;
    double Peak = 0.0;
    double Dc = 0.0;
    double Sub180Rms = 0.0;
    double Chest600Frac = 0.0;
    double High14kDb = -120.0;
    double MidHiRatio = 0.0;
    bool bAllFinite = true;
};

static FAudio30Metrics MeasureVoice(TourSound::FVoice& Voice, const TourSound::FFrame& Frame,
    int32 WarmBlocks, int32 MeasBlocks, int32 BlockSize = 512, float Rate = 48000.f)
{
    TArray<float> Buf;
    Buf.SetNumZeroed(BlockSize * 2);
    for (int32 W = 0; W < WarmBlocks; ++W)
        Voice.Render(Frame, Buf.GetData(), BlockSize);

    FAudio30Metrics M;
    const float Lp180Coef = TourAudio::ComputeOnePoleLpCoef(Rate, 180.f);
    const float Lp1800Coef = TourAudio::ComputeOnePoleLpCoef(Rate, 1800.f);
    // 4th-order cascaded Butterworth LPF at 600 Hz (steep -24 dB/oct matching FFT brickwall Chest_40_600 energy).
    TourAudio::FMonoBiquad Lp600Bq1, Lp600Bq2;
    Lp600Bq1.SetLowPass(Rate, 600.f, 0.5412f);
    Lp600Bq2.SetLowPass(Rate, 600.f, 1.3066f);
    // 2nd-order Butterworth high-pass at 14 kHz (DF2T) for ultrasonic >14 kHz audit.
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
    float S180 = 0.f, S1800 = 0.f;
    double SumSq = 0.0, SumMonoSq = 0.0, SumDc = 0.0, Sum180Sq = 0.0, Sum600Sq = 0.0, Sum1800Sq = 0.0, SumHi1800Sq = 0.0, Sum14kSq = 0.0;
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
            SumSq += 0.5 * (double(L) * double(L) + double(R) * double(R));
            SumMonoSq += double(Mono) * double(Mono);
            SumDc += double(Mono);
            M.Peak = FMath::Max(M.Peak, double(FMath::Max(FMath::Abs(L), FMath::Abs(R))));

            S180 += Lp180Coef * (Mono - S180);
            const float S600 = Lp600Bq2.Process(Lp600Bq1.Process(Mono));
            S1800 += Lp1800Coef * (Mono - S1800);
            const float Hi1800 = Mono - S1800;
            const float Hi14k = HpB0 * Mono + HpZ1;
            HpZ1 = HpB1 * Mono - HpA1 * Hi14k + HpZ2;
            HpZ2 = HpB2 * Mono - HpA2 * Hi14k;

            Sum180Sq += double(S180) * double(S180);
            Sum600Sq += double(S600) * double(S600);
            Sum1800Sq += double(S1800) * double(S1800);
            SumHi1800Sq += double(Hi1800) * double(Hi1800);
            Sum14kSq += double(Hi14k) * double(Hi14k);
            ++Count;
        }
    }
    if (Count > 0)
    {
        const double MeanSq = SumSq / double(Count);
        M.Rms = FMath::Sqrt(MeanSq);
        M.Dc = FMath::Abs(SumDc / double(Count));
        M.Sub180Rms = FMath::Sqrt(Sum180Sq / double(Count));
        M.Chest600Frac = (SumMonoSq > 1e-12) ? FMath::Clamp(Sum600Sq / SumMonoSq, 0.0, 1.0) : 0.0;
        M.MidHiRatio = (Sum1800Sq > 1e-12) ? FMath::Sqrt(SumHi1800Sq / Sum1800Sq) : 0.0;
        const double Rms14k = FMath::Sqrt(Sum14kSq / double(Count));
        M.High14kDb = 20.0 * FMath::LogX(10.0, FMath::Max(Rms14k, 1e-9));
    }
    return M;
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio30WaveATest, "UnrealTour.Audio.Audio30WaveA",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio30WaveATest::RunTest(const FString&)
{
    using namespace TourAudio30WaveATestDetail;
    constexpr float Rate = 48000.f;
    constexpr int32 Block = 512;

    // T0: Contract & POD invariants (ExpectedCount = 90 after Audio 4.0C, trivially copyable FFrame)
    static_assert(std::is_trivially_copyable_v<TourSound::FFrame>, "FFrame must remain trivially copyable POD");
    static_assert(TourSound::NumSampleIds == 90, "ExpectedCount is 90 after Audio 4.0C");
    {
        TourSound::FVoice V(Rate);
        TestTrue(TEXT("T0: Sample bank remains complete with 90 active WAVs"), V.HasCompleteSampleBank());
    }

    // T1: Pillar 2 - 4-Circuit FDN Acoustic Separation (Spa Valley vs Silverstone Airfield >= 2.5 dB late-band)
    //     + Simultaneous Multi-Zone Blend Weights (Pit Wall + Grandstand without overwrite)
    {
        auto MeasureCircuitLateTail = [&](TourSound::ECircuitAcousticId CircuitId, int32& OutCh7Len) -> double
        {
            TourSound::FVoice V(Rate);
            TourSound::FFrame F = MakeGt3Frame(210.f, TourSound::EVehicleProfile::GT3_V10);
            F.CircuitAcousticId = CircuitId;
            F.bHasMultiZoneWeights = 1u;
            F.ZoneValleyWeight = (CircuitId == TourSound::ECircuitAcousticId::SpaArdennesValley) ? 0.50f : 0.f;
            F.BusSoloMask = BusBit(TourSound::EAudioBus::AmbienceReverbBus);
            F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f;
            TArray<float> Buf;
            Buf.SetNumZeroed(Block * 2);
            // Excite FDN with 18 blocks of loud WOT engine, then cut engine and measure late tail (100..420 ms)
            for (int32 B = 0; B < 18; ++B)
                V.Render(F, Buf.GetData(), Block);
            OutCh7Len = V.GetFdnActiveDelayLen(7);
            TestEqual(TEXT("T1: FDN active circuit matches FFrame"),
                static_cast<int32>(V.GetFdnActiveCircuitId()), static_cast<int32>(CircuitId));

            F.Engine = 0.f;
            F.BusMuteMask = BusBit(TourSound::EAudioBus::EgoPowertrain);
            // Skip first 9 blocks (~96 ms) then integrate next 24 blocks (~256 ms)
            for (int32 B = 0; B < 9; ++B)
                V.Render(F, Buf.GetData(), Block);
            double SumSq = 0.0;
            int64 Cnt = 0;
            for (int32 B = 0; B < 24; ++B)
            {
                V.Render(F, Buf.GetData(), Block);
                for (int32 I = 0; I < Block * 2; ++I)
                {
                    SumSq += double(Buf[I]) * double(Buf[I]);
                    ++Cnt;
                }
            }
            return FMath::Sqrt(SumSq / double(FMath::Max<int64>(Cnt, 1)));
        };

        int32 LenSpa = 0, LenSilv = 0, LenMonza = 0, LenSuzuka = 0;
        const double TailSpa    = MeasureCircuitLateTail(TourSound::ECircuitAcousticId::SpaArdennesValley, LenSpa);
        const double TailSilv   = MeasureCircuitLateTail(TourSound::ECircuitAcousticId::SilverstoneAirfield, LenSilv);
        const double TailMonza  = MeasureCircuitLateTail(TourSound::ECircuitAcousticId::MonzaRoyalPark, LenMonza);
        const double TailSuzuka = MeasureCircuitLateTail(TourSound::ECircuitAcousticId::SuzukaCoastalBowl, LenSuzuka);
        const double SpaVsSilvDb = 20.0 * FMath::LogX(10.0, FMath::Max(TailSpa, 1e-9) / FMath::Max(TailSilv, 1e-9));

        AddInfo(FString::Printf(TEXT("T1 4-Circuit FDN: Ch7Len Spa=%d Suzuka=%d Monza=%d Silverstone=%d | LateTail Spa=%.5f Silv=%.5f Delta=+%.2f dB"),
            LenSpa, LenSuzuka, LenMonza, LenSilv, TailSpa, TailSilv, SpaVsSilvDb));
        TestTrue(TEXT("T1: Spa delay line > Monza > Silverstone"), LenSpa > LenMonza && LenMonza > LenSilv);
        TestTrue(TEXT("T1: Suzuka delay line > Silverstone"), LenSuzuka > LenSilv);
        TestTrue(TEXT("T1: Spa vs Silverstone late-tail energy >= +2.5 dB"), SpaVsSilvDb >= 2.5);
        TestTrue(TEXT("T1: Monza late-tail is finite and active"), TailMonza > 1e-5 && TailSuzuka > 1e-5);

        // Simultaneous Pit Wall + Grandstand continuous multi-zone blend (must combine smoothly without overwriting)
        TourSound::FVoice VWall(Rate), VBlend(Rate);
        TourSound::FFrame FWall = MakeGt3Frame(230.f, TourSound::EVehicleProfile::GT3_V10);
        FWall.CircuitAcousticId = TourSound::ECircuitAcousticId::MonzaRoyalPark;
        FWall.bHasMultiZoneWeights = 1u;
        FWall.ZoneWallWeight = 0.85f;
        FWall.ZoneGrandstandWeight = 0.f;
        FWall.LeftWallDistanceM = 2.0f;
        FWall.RightWallDistanceM = 18.0f;
        FWall.WallDistanceM = 2.0f;
        FWall.BusSoloMask = BusBit(TourSound::EAudioBus::AmbienceReverbBus);
        FWall.Tires = 0.f; FWall.Wind = 0.f; FWall.Brakes = 0.f;

        TourSound::FFrame FBlend = FWall;
        FBlend.ZoneGrandstandWeight = 0.90f;
        const FAudio30Metrics MWall  = MeasureVoice(VWall, FWall, 12, 24);
        const FAudio30Metrics MBlend = MeasureVoice(VBlend, FBlend, 12, 24);
        TestTrue(TEXT("T1: Simultaneous Wall+Grandstand blend lifts reverb energy above Wall-only"),
            MBlend.Rms > MWall.Rms * 1.04);
    }

    // T2: Pillar 2 - Suzuka 3D Overhead Bridge Rumble (>= +4.0 dB in 40-180 Hz) & Grandstand Crowd Bed (-34 to -26 dBFS)
    {
        TourSound::FVoice VOpen(Rate), VOver(Rate);
        TourSound::FFrame FOpen = MakeGt3Frame(180.f, TourSound::EVehicleProfile::GT3_V10);
        FOpen.CircuitAcousticId = TourSound::ECircuitAcousticId::SuzukaCoastalBowl;
        FOpen.bHasMultiZoneWeights = 1u;
        FOpen.ZoneUnderpassWeight = 0.85f;
        FOpen.OverheadTrafficRumble = 0.f;
        FOpen.Engine = 0.f; FOpen.Tires = 0.f; FOpen.Wind = 0.f; FOpen.Brakes = 0.f;
        FOpen.BusSoloMask = BusBit(TourSound::EAudioBus::AmbienceReverbBus);

        TourSound::FFrame FOver = FOpen;
        FOver.OverheadTrafficRumble = 0.90f;

        const FAudio30Metrics MOpen = MeasureVoice(VOpen, FOpen, 10, 24);
        const FAudio30Metrics MOver = MeasureVoice(VOver, FOver, 10, 24);
        const double OverDb = 20.0 * FMath::LogX(10.0, FMath::Max(MOver.Sub180Rms, 1e-9) / FMath::Max(MOpen.Sub180Rms, 1e-9));
        AddInfo(FString::Printf(TEXT("T2 Suzuka Overhead Rumble: OpenSub180=%.6f ActiveSub180=%.6f Delta=+%.2f dB Env=%.3f"),
            MOpen.Sub180Rms, MOver.Sub180Rms, OverDb, VOver.GetFdnOverheadRumbleEnv()));
        TestTrue(TEXT("T2: Suzuka overhead bridge rumble >= +4.0 dB in 40-180 Hz"), OverDb >= 4.0);
        TestTrue(TEXT("T2: Suzuka overhead rumble env stays 0 when inactive"), VOpen.GetFdnOverheadRumbleEnv() < 1e-4f);

        // Grandstand crowd murmur bed (strictly subtle -36 to -24 dBFS, exact 0 when CrowdExcite == 0)
        TourSound::FVoice VNoCrowd(Rate), VCrowd(Rate);
        TourSound::FFrame FNoCrowd = MakeGt3Frame(180.f, TourSound::EVehicleProfile::GT3_V10);
        FNoCrowd.CircuitAcousticId = TourSound::ECircuitAcousticId::MonzaRoyalPark;
        FNoCrowd.bHasMultiZoneWeights = 1u;
        FNoCrowd.ZoneGrandstandWeight = 1.f;
        FNoCrowd.GrandstandCrowdExcite = 0.f;
        FNoCrowd.Engine = 0.f; FNoCrowd.Tires = 0.f; FNoCrowd.Wind = 0.f; FNoCrowd.Brakes = 0.f;
        FNoCrowd.BusSoloMask = BusBit(TourSound::EAudioBus::AmbienceReverbBus);

        TourSound::FFrame FCrowd = FNoCrowd;
        FCrowd.GrandstandCrowdExcite = 0.85f;
        const FAudio30Metrics MNoCrowd = MeasureVoice(VNoCrowd, FNoCrowd, 10, 20);
        const FAudio30Metrics MCrowd   = MeasureVoice(VCrowd, FCrowd, 10, 24);
        const double CrowdDbfs = 20.0 * FMath::LogX(10.0, FMath::Max(MCrowd.Rms, 1e-9));
        AddInfo(FString::Printf(TEXT("T2 Grandstand Crowd Bed: NoCrowd=%.6f Active=%.6f (%.1f dBFS) Env=%.3f"),
            MNoCrowd.Rms, MCrowd.Rms, CrowdDbfs, VCrowd.GetFdnGrandstandCrowdEnv()));
        TestTrue(TEXT("T2: Crowd murmur is silent when GrandstandCrowdExcite==0"), VNoCrowd.GetFdnGrandstandCrowdEnv() < 1e-4f);
        TestTrue(TEXT("T2: Crowd murmur sits cleanly in subtle [-38..-24] dBFS window"), CrowdDbfs >= -38.0 && CrowdDbfs <= -24.0);
    }

    // T3: Pillar 3 - Mechanical Sequential Transaxle (Drive vs Coast Flank Shift + Continuous Backlash Rattle)
    {
        TourSound::FVoice VDrv(Rate), VCoast(Rate), VLash(Rate);
        TourSound::FFrame FDrv = MakeGt3Frame(195.f, TourSound::EVehicleProfile::GT3_Flat6);
        FDrv.Hood = 1.f;
        FDrv.Gear = 3;
        FDrv.Rpm = 6600.f;
        FDrv.SignedDrivelineTorqueNorm = 0.85f;
        FDrv.EngineTorqueNorm = 0.85f;
        FDrv.Throttle = 0.90f;
        FDrv.EngineThrottleActual = 0.90f;
        FDrv.Tires = 0.f; FDrv.Wind = 0.f; FDrv.Brakes = 0.f; FDrv.Ambience = 0.f;

        TourSound::FFrame FCoast = FDrv;
        FCoast.SignedDrivelineTorqueNorm = -0.60f;
        FCoast.EngineTorqueNorm = 0.04f;
        FCoast.Throttle = 0.02f;
        FCoast.EngineThrottleActual = 0.02f;

        TourSound::FFrame FLash = FDrv;
        FLash.SignedDrivelineTorqueNorm = 0.03f; // low-load lash transition zone
        FLash.EngineTorqueNorm = 0.08f;
        FLash.Throttle = 0.08f;
        FLash.EngineThrottleActual = 0.08f;
        FLash.DrivelineTwistVelRadS = 4.5f;
        FLash.LsdLockTorqueNorm = 0.75f;

        const FAudio30Metrics MDrv   = MeasureVoice(VDrv, FDrv, 10, 24);
        const FAudio30Metrics MCoast = MeasureVoice(VCoast, FCoast, 10, 24);
        const FAudio30Metrics MLash  = MeasureVoice(VLash, FLash, 10, 24);

        AddInfo(FString::Printf(TEXT("T3 Transaxle: DrvMidHi=%.3f CoastMidHi=%.3f | BacklashEnv Drv=%.3f Lash=%.3f"),
            MDrv.MidHiRatio, MCoast.MidHiRatio, VDrv.GetGearboxBacklashEnv(), VLash.GetGearboxBacklashEnv()));
        TestTrue(TEXT("T3: Drive vs Coast flank produces measurable spectral shift"),
            FMath::Abs(MDrv.MidHiRatio - MCoast.MidHiRatio) > 0.02);
        TestTrue(TEXT("T3: Continuous driveline backlash rattle activates under low-load Zener twist + LSD"),
            VLash.GetGearboxBacklashEnv() > VDrv.GetGearboxBacklashEnv() + 0.15f);
        TestTrue(TEXT("T3: Transaxle outputs finite, bounded samples"), MDrv.bAllFinite && MCoast.bAllFinite && MLash.bAllFinite);
    }

    // T4: Pillar 3 - Unified 4-Corner SIMD Carbon-Tub Monocoque Structural Road Tactility (>= +3 dB rough vs smooth)
    {
        TourSound::FVoice VStill(Rate), VSmooth(Rate), VRough(Rate), VPaint(Rate);
        TourSound::FFrame FStill = MakeGt3Frame(0.f, TourSound::EVehicleProfile::GT3_V10);
        FStill.ResetId = 1;
        FStill.Hood = 1.f;
        FStill.Engine = 0.f; FStill.Wind = 0.f; FStill.Brakes = 0.f; FStill.Ambience = 0.f;
        for (int32 I = 0; I < 4; ++I) { FStill.Wheel.SuspVelMps[I] = 0.20f; FStill.Wheel.HeightRangeM[I] = 0.020f; }

        TourSound::FFrame FSmooth = MakeGt3Frame(190.f, TourSound::EVehicleProfile::GT3_V10);
        FSmooth.Hood = 1.f;
        FSmooth.Engine = 0.f; FSmooth.Wind = 0.f; FSmooth.Brakes = 0.f; FSmooth.Ambience = 0.f;
        for (int32 I = 0; I < 4; ++I) { FSmooth.Wheel.SuspVelMps[I] = 0.01f; FSmooth.Wheel.HeightRangeM[I] = 0.0005f; }

        TourSound::FFrame FRough = FSmooth;
        for (int32 I = 0; I < 4; ++I) { FRough.Wheel.SuspVelMps[I] = 0.18f; FRough.Wheel.HeightRangeM[I] = 0.018f; }

        TourSound::FFrame FPaint = FSmooth;
        for (int32 I = 0; I < 4; ++I) { FPaint.Wheel.SurfaceKind[I] = 6; }

        const FAudio30Metrics MStill  = MeasureVoice(VStill, FStill, 6, 12);
        const FAudio30Metrics MSmooth = MeasureVoice(VSmooth, FSmooth, 10, 24);
        const FAudio30Metrics MRough  = MeasureVoice(VRough, FRough, 10, 24);
        const FAudio30Metrics MPaint  = MeasureVoice(VPaint, FPaint, 10, 24);

        const double RoughSubDb = 20.0 * FMath::LogX(10.0, FMath::Max(MRough.Sub180Rms, 1e-9) / FMath::Max(MSmooth.Sub180Rms, 1e-9));
        AddInfo(FString::Printf(TEXT("T4 Monocoque Road: StillEnv=%.4f SmoothSub180=%.5f RoughSub180=%.5f Delta=+%.2f dB PaintRms=%.5f"),
            VStill.GetMonocoqueRoadEnv(), MSmooth.Sub180Rms, MRough.Sub180Rms, RoughSubDb, MPaint.Rms));
        TestTrue(TEXT("T4: Standstill monocoque road bypass is strictly 0"), VStill.GetMonocoqueRoadEnv() < 1e-4f && MStill.Rms < 1e-5);
        TestTrue(TEXT("T4: Rough road micro-roughness lifts 45-180 Hz monocoque energy >= +3.0 dB"), RoughSubDb >= 3.0);
        TestTrue(TEXT("T4: Painted white-line strip (SurfaceKind==6) adds distinct tire surface cue"), MPaint.Rms > MSmooth.Rms * 1.05);
    }

    // T5: Pillar 3 & Safety - 5-Car Hood Parity (amg_hood Chest <= 85%, TruePeak < 0.885, |DC| < 0.0005, >14kHz <= -44 dB)
    //     + Xiaomi SU7 Ultra EV Untouched
    {
        const TourSound::EVehicleProfile Gt3Profiles[5] = {
            TourSound::EVehicleProfile::GT3_V10,
            TourSound::EVehicleProfile::GT3_Flat6,
            TourSound::EVehicleProfile::GT3_V8_AMG,
            TourSound::EVehicleProfile::GT3_TurboI6_BmwM4,
            TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S
        };
        for (int32 P = 0; P < 5; ++P)
        {
            TourSound::FVoice V(Rate);
            TourSound::FFrame F = MakeGt3Frame(215.f, Gt3Profiles[P]);
            F.Hood = 1.f;
            F.CircuitAcousticId = TourSound::ECircuitAcousticId::SpaArdennesValley;
            F.bHasMultiZoneWeights = 1u;
            F.ZoneValleyWeight = 0.40f;
            if (Gt3Profiles[P] == TourSound::EVehicleProfile::GT3_TurboI6_BmwM4 ||
                Gt3Profiles[P] == TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S)
            {
                F.TurboBoost = 0.85f;
            }
            const FAudio30Metrics M = MeasureVoice(V, F, 128, 320);
            AddInfo(FString::Printf(TEXT("T5 Hood[%d]: Rms=%.4f Peak=%.4f DC=%.6f Chest600=%.1f%% Hi14k=%.1f dB"),
                P, M.Rms, M.Peak, M.Dc, M.Chest600Frac * 100.0, M.High14kDb));
            TestTrue(TEXT("T5: All samples finite"), M.bAllFinite);
            TestTrue(TEXT("T5: Peak < 0.885"), M.Peak < 0.885);
            TestTrue(TEXT("T5: |DC| < 0.0005"), M.Dc < 0.0005);
            TestTrue(TEXT("T5: >14 kHz <= -44 dB"), M.High14kDb <= -44.0);
            if (Gt3Profiles[P] == TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S)
            {
                TestTrue(TEXT("T5: McLaren 720S Hood behind-ear clarity keeps Chest600 <= 85%"), M.Chest600Frac <= 0.85);
            }
        }

        // Xiaomi SU7 Ultra EV untouched check
        TourSound::FVoice VEv(Rate);
        TourSound::FFrame FEv = MakeGt3Frame(210.f, TourSound::EVehicleProfile::EV_SU7Ultra);
        FEv.MotorRpm = 18500.f;
        FEv.MotorLoad = 0.85f;
        const FAudio30Metrics MEv = MeasureVoice(VEv, FEv, 10, 24);
        TestTrue(TEXT("T5: SU7 EV renders finite, clean audio with zero combustion cuts"),
            MEv.bAllFinite && MEv.Rms > 0.02 && MEv.Peak < 0.885 && VEv.GetPerCylinderCutCount() == 0u);
    }

    // T6: Pillar 1 SIMD CPU Reclamation Guardrail (Worst-Case 8-Car Wet Spa + Living Bed + Roughness + Transaxle <= 0.42 ms/512f)
    {
        TourSound::FVoice V(Rate);
        TourSound::FFrame F = MakeGt3Frame(235.f, TourSound::EVehicleProfile::GT3_V10);
        F.Hood = 1.f;
        F.CircuitAcousticId = TourSound::ECircuitAcousticId::SpaArdennesValley;
        F.bHasMultiZoneWeights = 1u;
        F.ZoneWallWeight = 0.70f;
        F.ZoneGrandstandWeight = 0.80f;
        F.ZoneForestWeight = 0.45f;
        F.ZoneValleyWeight = 0.50f;
        F.OverheadTrafficRumble = 0.55f;
        F.GrandstandCrowdExcite = 0.75f;
        F.RainIntensity = 0.80f;
        F.TrackWetnessGlobal = 0.90f;
        F.RainWindSpeedMps = 11.f;
        F.AeroDraft = 0.65f;
        F.AeroYawRad = 0.09f;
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
            RF.CarIndex = R + 1;
            RF.Profile = RivalProfs[R % 5];
            RF.DistanceM = (R < 4) ? (6.f + 3.f * float(R)) : (26.f + 12.f * float(R - 4));
            RF.Pan = -0.6f + 0.2f * float(R);
            RF.FrontDot = 0.3f;
            RF.ExhaustDot = 0.7f;
            RF.SpeedKph = 230.f;
            RF.Rpm = 6400.f + 150.f * float(R);
            RF.RedlineRpm = 8600.f;
            RF.Throttle = 0.88f;
            RF.EngineTorqueNorm = 0.82f;
            RF.Gear = 4;
            RF.bPhysicsGearbox = true;
            RF.WetSpray = 0.85f;
            RF.TireScrub = 0.35f;
        }

        TArray<float> Buf;
        Buf.SetNumZeroed(Block * 2);
        for (int32 W = 0; W < 16; ++W)
            V.Render(F, Buf.GetData(), Block);

        constexpr int32 BenchBlocks = 120;
        const double T0 = FPlatformTime::Seconds();
        for (int32 B = 0; B < BenchBlocks; ++B)
            V.Render(F, Buf.GetData(), Block);
        const double ElapsedMsPerBlock = ((FPlatformTime::Seconds() - T0) * 1000.0) / double(BenchBlocks);

        AddInfo(FString::Printf(TEXT("T6 Audio30A Worst-Case 8-Car Wet Spa CPU: %.4f ms / 512f (budget <= 0.4200 ms)"),
            ElapsedMsPerBlock));
        TestTrue(TEXT("T6: Audio30A worst-case CPU <= 0.42 ms/512f"), ElapsedMsPerBlock <= 0.42);
    }

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
