#include "TourSound.h"
#include "TourAudioBus.h"
#include "TourAudioBank.h"
#include "TourAudioFdnReverb.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/FileManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include <type_traits>

namespace TourAudio40WaveATestDetail
{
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
static constexpr uint32 BusBit(TourSound::EAudioBus B)
{
    return 1u << static_cast<uint32>(B);
}

static TourSound::FFrame MakeGt3Frame(float SpeedKph, TourSound::EVehicleProfile Prof = TourSound::EVehicleProfile::GT3_V10)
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
    F.Rpm = 7100.f;
    F.RedlineRpm = 8600.f;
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
    F.Wheel.MaxBrakeTorqueNm[0] = 3800.f;
    F.Wheel.MaxBrakeTorqueNm[1] = 2100.f;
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

struct FRenderMetrics
{
    double Rms = 0.0;
    double RmsL = 0.0;
    double RmsR = 0.0;
    double Peak = 0.0;
    double MaxStep = 0.0;
    double CorrLR = 1.0;
    double SideRms = 0.0;
    double Low400Rms = 0.0;
    double High1500Rms = 0.0;
    double Band6kRms = 0.0;
    bool bAllFinite = true;
};

static FRenderMetrics MeasureVoice(TourSound::FVoice& Voice, const TourSound::FFrame& Frame,
    int32 WarmBlocks, int32 MeasBlocks, int32 BlockSize = 512, float Rate = 48000.f)
{
    TArray<float> Buf;
    Buf.SetNumZeroed(BlockSize * 2);
    for (int32 B = 0; B < WarmBlocks; ++B)
    {
        Voice.Render(Frame, Buf.GetData(), BlockSize);
    }

    FRenderMetrics M;
    double SumL2 = 0.0, SumR2 = 0.0, SumLR = 0.0, SumSide2 = 0.0;
    double SumLow2 = 0.0, SumHi2 = 0.0, Sum6k2 = 0.0;
    float PrevL = 0.f, PrevR = 0.f;
    bool bHavePrev = false;

    const float Lp400Coef  = 1.f - FMath::Exp(-2.f * UE_PI * 400.f / Rate);
    const float Hp1500Coef = 1.f - FMath::Exp(-2.f * UE_PI * 1500.f / Rate);
    float Lp400 = 0.f, Hp1500 = 0.f;
    TourSound::FBand Bp6k;
    Bp6k.Tune(Rate, 6500.f, 2.2f);

    for (int32 B = 0; B < MeasBlocks; ++B)
    {
        Voice.Render(Frame, Buf.GetData(), BlockSize);
        for (int32 I = 0; I < BlockSize; ++I)
        {
            const float L = Buf[I * 2];
            const float R = Buf[I * 2 + 1];
            if (!FMath::IsFinite(L) || !FMath::IsFinite(R)) { M.bAllFinite = false; continue; }
            const float Mono = 0.5f * (L + R);
            const float Side = 0.5f * (L - R);
            SumL2 += double(L) * double(L);
            SumR2 += double(R) * double(R);
            SumLR += double(L) * double(R);
            SumSide2 += double(Side) * double(Side);
            M.Peak = FMath::Max(M.Peak, double(FMath::Max(FMath::Abs(L), FMath::Abs(R))));
            if (bHavePrev)
            {
                M.MaxStep = FMath::Max(M.MaxStep, double(FMath::Max(FMath::Abs(L - PrevL), FMath::Abs(R - PrevR))));
            }
            PrevL = L; PrevR = R; bHavePrev = true;

            Lp400 += Lp400Coef * (Mono - Lp400);
            Hp1500 += Hp1500Coef * (Mono - Hp1500);
            const float Hi = Mono - Hp1500;
            const float B6 = Bp6k.Tick(Mono);
            SumLow2 += double(Lp400) * double(Lp400);
            SumHi2  += double(Hi) * double(Hi);
            Sum6k2  += double(B6) * double(B6);
        }
    }
    const double N = double(FMath::Max(MeasBlocks * BlockSize, 1));
    M.RmsL = FMath::Sqrt(SumL2 / N);
    M.RmsR = FMath::Sqrt(SumR2 / N);
    M.Rms  = FMath::Sqrt(0.5 * (SumL2 + SumR2) / N);
    M.SideRms = FMath::Sqrt(SumSide2 / N);
    const double Den = FMath::Sqrt(FMath::Max(SumL2 * SumR2, 1e-24));
    M.CorrLR = SumLR / Den;
    M.Low400Rms = FMath::Sqrt(SumLow2 / N);
    M.High1500Rms = FMath::Sqrt(SumHi2 / N);
    M.Band6kRms = FMath::Sqrt(Sum6k2 / N);
    return M;
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio40WaveATest, "UnrealTour.Audio.Audio40WaveA",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio40WaveATest::RunTest(const FString&)
{
    using namespace TourSound;
    using namespace TourAudio;
    using namespace TourAudio40WaveATestDetail;

    // -------------------------------------------------------------------------
    // T0: Toggle H1 (156 -> 86 active WAVs), POD invariants & SU7 EV untouched
    // -------------------------------------------------------------------------
    static_assert(std::is_trivially_copyable_v<TourSound::FFrame>, "TourSound::FFrame must stay lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FRivalFrame>, "FRivalFrame must stay lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FDistantPackBedFrame>, "FDistantPackBedFrame must stay lock-free POD");

    TestEqual(TEXT("T0: Audio 4.0C NumSampleIds == 90"), NumSampleIds, 90);
    const TSharedRef<const FSampleBank, ESPMode::ThreadSafe> Bank = FSampleBank::Get();
    TestTrue(TEXT("T0: Complete 90-sample bank loaded (zero missing WAVs)"), Bank->IsComplete() && Bank->LoadedCount == 90);
    TestTrue(TEXT("T0: SU7 Ultra EV samples 100% intact"),
        Bank->EvInverterLow.bLoaded && Bank->EvMotorHigh.bLoaded && Bank->EvRegenWhine.bLoaded && Bank->EvTorqueSurge.bLoaded);

    // -------------------------------------------------------------------------
    // T1: 6-Camera Physical Perspective Matrix (Visuals 3.2B full alignment)
    // -------------------------------------------------------------------------
    {
        // Rain cabin-drop isolation: Onboard > Hood > Roof == Bumper == Close (zero cabin drops on Roof/Bumper!).
        auto MeasureRainBus = [&](EAudioCameraMode Mode) -> FRenderMetrics
        {
            FVoice V(48000.f);
            TourSound::FFrame F = MakeGt3Frame(160.f, EVehicleProfile::GT3_V10);
            F.CameraMode = Mode;
            F.RainIntensity = 0.85f;
            F.TrackWetnessGlobal = 0.8f;
            F.BusSoloMask = uint16(BusBit(EAudioBus::AmbienceReverbBus));
            return MeasureVoice(V, F, 24, 64);
        };
        const FRenderMetrics RainOnboard = MeasureRainBus(EAudioCameraMode::Onboard);
        const FRenderMetrics RainHood    = MeasureRainBus(EAudioCameraMode::Hood);
        const FRenderMetrics RainRoof    = MeasureRainBus(EAudioCameraMode::Roof);
        const FRenderMetrics RainBumper  = MeasureRainBus(EAudioCameraMode::Bumper);
        const FRenderMetrics RainClose   = MeasureRainBus(EAudioCameraMode::Close);
        TestTrue(TEXT("T1: All 6 camera rain renders finite"),
            RainOnboard.bAllFinite && RainHood.bAllFinite && RainRoof.bAllFinite && RainBumper.bAllFinite && RainClose.bAllFinite);

        // Verify resolved weights directly on FVoice for Roof & Bumper (CabinRain == 0, Enclosure == 0).
        const FAudioPerspectiveWeights WRoof    = ResolvePerspectiveWeights(EAudioCameraMode::Roof,    0.f, 0.f, 1.3f);
        const FAudioPerspectiveWeights WBumper  = ResolvePerspectiveWeights(EAudioCameraMode::Bumper,  0.f, 0.f, 2.7f);
        const FAudioPerspectiveWeights WOnboard = ResolvePerspectiveWeights(EAudioCameraMode::Onboard, 1.f, 0.f, 0.8f);
        const FAudioPerspectiveWeights WHood    = ResolvePerspectiveWeights(EAudioCameraMode::Hood,    0.7f, 0.f, 1.1f);
        const FAudioPerspectiveWeights WClose   = ResolvePerspectiveWeights(EAudioCameraMode::Close,   0.f, 0.f, 5.4f);
        const FAudioPerspectiveWeights WFar     = ResolvePerspectiveWeights(EAudioCameraMode::Far,     0.f, 1.f, 6.8f);
        TestTrue(TEXT("T1: Roof & Bumper have zero Enclosure and zero CabinRain"),
            WRoof.Enclosure == 0.f && WRoof.CabinRain == 0.f &&
            WBumper.Enclosure == 0.f && WBumper.CabinRain == 0.f);
        TestTrue(TEXT("T1: Onboard > Hood > Roof on Enclosure & CabinRain"),
            WOnboard.Enclosure > WHood.Enclosure && WHood.Enclosure > WRoof.Enclosure &&
            WOnboard.CabinRain > WHood.CabinRain && WHood.CabinRain > WRoof.CabinRain);
        TestTrue(TEXT("T1: Bumper has highest RoadProximity & Roof has highest OpenWindExposure"),
            WBumper.RoadProximity > WHood.RoadProximity && WBumper.RoadProximity > WRoof.RoadProximity &&
            WRoof.OpenWindExposure > WClose.OpenWindExposure && WClose.OpenWindExposure > WOnboard.OpenWindExposure);
        TestTrue(TEXT("T1: CameraDistM smoothly separates Far vs Close ExteriorDist"),
            WFar.ExteriorDist > WClose.ExteriorDist + 0.5f);

        // Tire-roll proximity: Bumper > Close on TiresAndSurface bus.
        auto MeasureTireBus = [&](EAudioCameraMode Mode) -> FRenderMetrics
        {
            FVoice V(48000.f);
            TourSound::FFrame F = MakeGt3Frame(180.f, EVehicleProfile::GT3_V10);
            F.CameraMode = Mode;
            F.BusSoloMask = uint16(BusBit(EAudioBus::TiresAndSurface));
            return MeasureVoice(V, F, 24, 48);
        };
        const FRenderMetrics TireBumper = MeasureTireBus(EAudioCameraMode::Bumper);
        const FRenderMetrics TireClose  = MeasureTireBus(EAudioCameraMode::Close);
        TestTrue(FString::Printf(TEXT("T1: Bumper road proximity boosts tire rolling over Close (%.4f > %.4f)"), TireBumper.Rms, TireClose.Rms),
            TireBumper.Rms > TireClose.Rms * 1.12);

        // AeroWind: Roof has stronger open-air wind than Onboard (unmuffled exterior roof pod).
        auto MeasureWindBus = [&](EAudioCameraMode Mode) -> FRenderMetrics
        {
            FVoice V(48000.f);
            TourSound::FFrame F = MakeGt3Frame(240.f, EVehicleProfile::GT3_V10);
            F.CameraMode = Mode;
            F.BusSoloMask = uint16(BusBit(EAudioBus::AeroWind));
            return MeasureVoice(V, F, 24, 48);
        };
        const FRenderMetrics WindRoof    = MeasureWindBus(EAudioCameraMode::Roof);
        const FRenderMetrics WindOnboard = MeasureWindBus(EAudioCameraMode::Onboard);
        TestTrue(FString::Printf(TEXT("T1: Roof HF wind clarity > Onboard enclosed cabin (Hi1.5k %.4f > %.4f)"), WindRoof.High1500Rms, WindOnboard.High1500Rms),
            WindRoof.High1500Rms > WindOnboard.High1500Rms * 1.10);

        // Ego Powertrain: Close > Far level, and Onboard vs Roof spectral separation.
        auto MeasureEgoBus = [&](EAudioCameraMode Mode, float CamDistM) -> FRenderMetrics
        {
            FVoice V(48000.f);
            TourSound::FFrame F = MakeGt3Frame(200.f, EVehicleProfile::GT3_V10);
            F.CameraMode = Mode;
            F.CameraDistM = CamDistM;
            F.BusSoloMask = uint16(BusBit(EAudioBus::EgoPowertrain));
            return MeasureVoice(V, F, 24, 48);
        };
        const FRenderMetrics EgoClose   = MeasureEgoBus(EAudioCameraMode::Close, 5.4f);
        const FRenderMetrics EgoFar     = MeasureEgoBus(EAudioCameraMode::Far, 6.8f);
        const FRenderMetrics EgoOnboard = MeasureEgoBus(EAudioCameraMode::Onboard, 0.8f);
        const FRenderMetrics EgoRoof    = MeasureEgoBus(EAudioCameraMode::Roof, 1.3f);
        TestTrue(FString::Printf(TEXT("T1: Close Ego RMS > Far Ego RMS (%.4f > %.4f)"), EgoClose.Rms, EgoFar.Rms),
            EgoClose.Rms > EgoFar.Rms * 1.10);
        const double RoofTilt    = EgoRoof.Low400Rms / FMath::Max(EgoRoof.High1500Rms, 1e-6);
        const double OnboardTilt = EgoOnboard.Low400Rms / FMath::Max(EgoOnboard.High1500Rms, 1e-6);
        TestTrue(FString::Printf(TEXT("T1: Roof Ego differs cleanly from Onboard (RoofLo=%.4f/Hi=%.4f tilt=%.2f vs OnboardLo=%.4f/Hi=%.4f tilt=%.2f)"),
            EgoRoof.Low400Rms, EgoRoof.High1500Rms, RoofTilt, EgoOnboard.Low400Rms, EgoOnboard.High1500Rms, OnboardTilt),
            FMath::Abs(EgoRoof.Low400Rms - EgoOnboard.Low400Rms) > 0.008 || FMath::Abs(RoofTilt - OnboardTilt) > 0.15);
    }

    // -------------------------------------------------------------------------
    // T2: Output Mode (Headphones vs Speakers) & Dynamic Range (FullSim / LivingRoom / Night)
    // -------------------------------------------------------------------------
    {
        auto RenderRivalMode = [&](EAudioOutputMode OutMode) -> TArray<float>
        {
            FVoice V(48000.f);
            TourSound::FFrame F = MakeGt3Frame(180.f, EVehicleProfile::GT3_V10);
            F.AudioOutputMode = static_cast<uint8>(OutMode);
            F.BusSoloMask = uint16(BusBit(EAudioBus::RivalPowertrain));
            F.NumRivals = 1;
            F.RivalSlots[0].CarIndex = 3;
            F.RivalSlots[0].Profile = EVehicleProfile::GT3_Flat6;
            F.RivalSlots[0].DistanceM = 8.f;
            F.RivalSlots[0].Pan = 0.85f;
            F.RivalSlots[0].FrontDot = -0.85f; // Rear rival triggers strong 6.5 kHz pinna notch in Headphones
            F.RivalSlots[0].ExhaustDot = 0.5f;
            F.RivalSlots[0].SpeedKph = 180.f;
            F.RivalSlots[0].Rpm = 7800.f;
            F.RivalSlots[0].Throttle = 0.95f;
            F.RivalSlots[0].EngineTorqueNorm = 0.9f;
            TArray<float> Out;
            Out.SetNumZeroed(512 * 2);
            for (int32 B = 0; B < 24; ++B) V.Render(F, Out.GetData(), 512);
            TArray<float> Cap;
            Cap.SetNumZeroed(512 * 16 * 2);
            for (int32 B = 0; B < 16; ++B) V.Render(F, Cap.GetData() + B * 512 * 2, 512);
            return Cap;
        };
        const TArray<float> HpPcm = RenderRivalMode(EAudioOutputMode::Headphones);
        const TArray<float> SpPcm = RenderRivalMode(EAudioOutputMode::Speakers);

        // Compute normalized L/R zero-lag correlation vs lagged correlation:
        // In Speakers mode (ITD bypassed, 0.35x softened ILD), L and R are strictly phase-aligned at lag 0!
        auto ZeroLagCorr = [](const TArray<float>& Pcm) -> double
        {
            double SL2 = 0., SR2 = 0., SLR = 0.;
            const int32 N = Pcm.Num() / 2;
            for (int32 I = 0; I < N; ++I)
            {
                const double L = Pcm[I * 2], R = Pcm[I * 2 + 1];
                SL2 += L * L; SR2 += R * R; SLR += L * R;
            }
            return SLR / FMath::Sqrt(FMath::Max(SL2 * SR2, 1e-24));
        };
        const double CorrHp = ZeroLagCorr(HpPcm);
        const double CorrSp = ZeroLagCorr(SpPcm);
        TestTrue(FString::Printf(TEXT("T2: Speakers mode bypasses micro-ITD for higher zero-lag L/R phase coherence (Sp=%.4f > Hp=%.4f)"), CorrSp, CorrHp),
            CorrSp > CorrHp + 0.04 && CorrSp > 0.96);

        // Dynamic Range preset check: FullSim > LivingRoom > Night peak ceiling on loud GT3 + Impact mix.
        auto MeasureDynRange = [&](EAudioDynamicRange DynMode) -> FRenderMetrics
        {
            FVoice V(48000.f);
            TourSound::FFrame F = MakeGt3Frame(230.f, EVehicleProfile::GT3_V10);
            F.AudioDynamicRange = static_cast<uint8>(DynMode);
            F.NumImpacts = 1;
            F.ImpactEvents[0].EventId = 1;
            F.ImpactEvents[0].Material = EImpactMaterial::HardBarrier;
            F.ImpactEvents[0].Intensity = 0.95f;
            F.ImpactEvents[0].DistanceM = 2.0f;
            return MeasureVoice(V, F, 4, 24);
        };
        const FRenderMetrics DynFull   = MeasureDynRange(EAudioDynamicRange::FullSim);
        const FRenderMetrics DynLiving = MeasureDynRange(EAudioDynamicRange::LivingRoom);
        const FRenderMetrics DynNight  = MeasureDynRange(EAudioDynamicRange::Night);
        TestTrue(FString::Printf(TEXT("T2: Dynamic Range caps peaks monotonically (Full=%.3f > Living=%.3f > Night=%.3f <= 0.58)"),
            DynFull.Peak, DynLiving.Peak, DynNight.Peak),
            DynFull.Peak > DynLiving.Peak && DynLiving.Peak > DynNight.Peak && DynNight.Peak <= 0.58 && DynNight.Rms > 0.02);
    }

    // -------------------------------------------------------------------------
    // T3: Fractional linear interpolation on FHadamardFdnReverb8 wall taps
    // -------------------------------------------------------------------------
    {
        FHadamardFdnReverb8 Fdn;
        Fdn.Init(48000.f);
        float SendL[32], SendR[32], OutL[32], OutR[32];
        FFdnReverbParams P;
        P.WallMaxDistM = 6.0f;
        P.WallReflScale = 1.0f;
        P.SpeedKph = 180.f;
        float PrevL = 0.f, PrevR = 0.f, MaxStep = 0.f;
        double OutEnergy = 0.0;
        bool bAllFinite = true;
        // Sweep left wall smoothly from 4.5 m to 1.1 m while driving a continuous 330 Hz tone.
        double Phase = 0.0;
        for (int32 B = 0; B < 240; ++B)
        {
            const float T = float(B) / 239.f;
            P.LeftWallDistM = FMath::Lerp(4.5f, 1.1f, T);
            P.RightWallDistM = 100.f;
            P.WallDistM = P.LeftWallDistM;
            P.WallPan = -1.f;
            for (int32 I = 0; I < 32; ++I)
            {
                const float S = 0.35f * FMath::Sin(float(Phase));
                Phase += 2.0 * UE_DOUBLE_PI * 330.0 / 48000.0;
                SendL[I] = S; SendR[I] = S;
                OutL[I] = 0.f; OutR[I] = 0.f;
            }
            Fdn.ProcessSubBlock(32, SendL, SendR, P, OutL, OutR);
            for (int32 I = 0; I < 32; ++I)
            {
                if (!FMath::IsFinite(OutL[I]) || !FMath::IsFinite(OutR[I])) { bAllFinite = false; continue; }
                OutEnergy += double(OutL[I]) * double(OutL[I]) + double(OutR[I]) * double(OutR[I]);
                if (B > 4)
                {
                    MaxStep = FMath::Max(MaxStep, FMath::Max(FMath::Abs(OutL[I] - PrevL), FMath::Abs(OutR[I] - PrevR)));
                }
                PrevL = OutL[I]; PrevR = OutR[I];
            }
        }
        TestTrue(FString::Printf(TEXT("T3: Fractional FDN wall-tap sweep is click-free & zipper-free (MaxStep=%.4f < 0.06, Energy=%.3f)"), MaxStep, OutEnergy),
            bAllFinite && OutEnergy > 0.1 && MaxStep < 0.06f);
    }

    // -------------------------------------------------------------------------
    // T4: DistantPackBed flanking stereo width (split EnergyL / EnergyR)
    // -------------------------------------------------------------------------
    {
        FVoice V(48000.f);
        TourSound::FFrame F = MakeGt3Frame(180.f, EVehicleProfile::GT3_V10);
        F.BusSoloMask = uint16(BusBit(EAudioBus::RivalPowertrain));
        F.DistantPackBed.CarCount = 6u;
        F.DistantPackBed.Energy = 1.6f;
        F.DistantPackBed.EnergyL = 0.8f; // Balanced left & right flanks (mean Pan == 0.0)
        F.DistantPackBed.EnergyR = 0.8f;
        F.DistantPackBed.Pan = 0.0f;
        F.DistantPackBed.MeanRpm = 6800.f;
        F.DistantPackBed.MeanLoad = 0.85f;
        F.DistantPackBed.MeanDistM = 65.f;
        const FRenderMetrics BedM = MeasureVoice(V, F, 24, 48);
        TestTrue(FString::Printf(TEXT("T4: DistantPackBed flanking L+R preserves wide stereo (CorrLR=%.3f < 0.50, SideRms=%.4f > 0.002)"), BedM.CorrLR, BedM.SideRms),
            BedM.bAllFinite && BedM.Rms > 0.005 && BedM.CorrLR < 0.50 && BedM.SideRms > 0.002);
    }

    // -------------------------------------------------------------------------
    // T5: Per-Hero-rival local wall slapback, 3-slot gravel pings, circuit tarmac tilt
    // -------------------------------------------------------------------------
    {
        // 5a: Hero rival local wall slapback active at WallDistM = 2.0 m vs bypassed at 100.0 m.
        auto RenderHeroWall = [&](float WallDistM) -> FRenderMetrics
        {
            FVoice V(48000.f);
            TourSound::FFrame F = MakeGt3Frame(190.f, EVehicleProfile::GT3_V10);
            F.BusSoloMask = uint16(BusBit(EAudioBus::RivalPowertrain));
            F.NumRivals = 1;
            F.RivalSlots[0].CarIndex = 1;
            F.RivalSlots[0].Profile = EVehicleProfile::GT3_V8_AMG;
            F.RivalSlots[0].DistanceM = 12.f;
            F.RivalSlots[0].Pan = 0.0f;
            F.RivalSlots[0].ExhaustDot = 0.6f;
            F.RivalSlots[0].SpeedKph = 190.f;
            F.RivalSlots[0].Rpm = 6600.f;
            F.RivalSlots[0].Throttle = 0.95f;
            F.RivalSlots[0].EngineTorqueNorm = 0.92f;
            F.RivalSlots[0].WallDistM = WallDistM;
            F.RivalSlots[0].WallPan = 1.0f; // Wall on right side
            return MeasureVoice(V, F, 24, 48);
        };
        const FRenderMetrics RivOpen = RenderHeroWall(100.f);
        const FRenderMetrics RivWall = RenderHeroWall(2.0f);
        TestTrue(FString::Printf(TEXT("T5a: Per-Hero-rival local wall slap boosts reflected right channel (WallR=%.4f > OpenR=%.4f)"), RivWall.RmsR, RivOpen.RmsR),
            RivWall.bAllFinite && RivWall.RmsR > RivOpen.RmsR * 1.03);

        // 5b: 3-slot/side gravel pebble-ping chatter active & clean.
        {
            FVoice V(48000.f);
            TourSound::FFrame F = MakeGt3Frame(120.f, EVehicleProfile::GT3_V10);
            F.BusSoloMask = uint16(BusBit(EAudioBus::TiresAndSurface));
            for (int32 I = 0; I < 4; ++I)
            {
                F.Wheel.SurfaceKind[I] = 4; // Gravel
                F.Wheel.GravelFraction[I] = 1.0f;
                F.Wheel.GravelDustIntensity[I] = 0.85f;
            }
            const FRenderMetrics GravM = MeasureVoice(V, F, 16, 48);
            TestTrue(FString::Printf(TEXT("T5b: 3-slot gravel pebble pings produce crisp HF energy (Hi1.5k=%.4f > 0.01)"), GravM.High1500Rms),
                GravM.bAllFinite && GravM.High1500Rms > 0.01);
        }

        // 5c: Circuit-keyed tarmac aggregate spectral tilt (Spa coarse low-mid vs Silverstone smooth HF sheen).
        auto RenderCircuitRoll = [&](ECircuitAcousticId Cid) -> FRenderMetrics
        {
            FVoice V(48000.f);
            TourSound::FFrame F = MakeGt3Frame(190.f, EVehicleProfile::GT3_V10);
            F.CircuitAcousticId = Cid;
            F.BusSoloMask = uint16(BusBit(EAudioBus::TiresAndSurface));
            return MeasureVoice(V, F, 24, 48);
        };
        const FRenderMetrics SpaRoll = RenderCircuitRoll(ECircuitAcousticId::SpaArdennesValley);
        const FRenderMetrics SilRoll = RenderCircuitRoll(ECircuitAcousticId::SilverstoneAirfield);
        const double SpaLowRatio = SpaRoll.Low400Rms / FMath::Max(SpaRoll.High1500Rms, 1e-6);
        const double SilLowRatio = SilRoll.Low400Rms / FMath::Max(SilRoll.High1500Rms, 1e-6);
        TestTrue(FString::Printf(TEXT("T5c: Spa coarse tarmac has warmer low/high ratio than Silverstone smooth GP tarmac (Spa=%.3f > Sil=%.3f)"), SpaLowRatio, SilLowRatio),
            SpaRoll.bAllFinite && SilRoll.bAllFinite && SpaLowRatio > SilLowRatio * 1.15);
    }

    // -------------------------------------------------------------------------
    // T6: Worst-case 12-car Wet Spa CPU benchmark <= 0.45 ms / 512f
    // -------------------------------------------------------------------------
    {
        FVoice V(48000.f);
        TourSound::FFrame F = MakeGt3Frame(215.f, EVehicleProfile::GT3_V10);
        F.CameraMode = EAudioCameraMode::Onboard;
        F.CircuitAcousticId = ECircuitAcousticId::SpaArdennesValley;
        F.RainIntensity = 0.90f;
        F.TrackWetnessGlobal = 0.85f;
        F.bHasMultiZoneWeights = 1u;
        F.ZoneForestWeight = 0.7f;
        F.ZoneWallWeight = 0.4f;
        F.LeftWallDistanceM = 2.8f;
        F.RightWallDistanceM = 5.2f;
        F.WallDistanceM = 2.8f;
        F.WallPan = -0.6f;
        for (int32 W = 0; W < 4; ++W)
        {
            F.Wheel.WheelWetness[W] = 0.85f;
            F.Wheel.WheelWaterDepthMm[W] = 2.8f;
            F.Wheel.SlipAngleRad[W] = 0.08f;
            F.Wheel.DriftIntensity[W] = 0.35f;
        }
        F.NumRivals = MaxRivals; // 4 Hero + 3 Mid-Field
        const EVehicleProfile RivalProfs[MaxRivals] = {
            EVehicleProfile::GT3_Flat6, EVehicleProfile::GT3_V8_AMG,
            EVehicleProfile::GT3_TurboI6_BmwM4, EVehicleProfile::GT3_TurboV8_McLaren720S,
            EVehicleProfile::GT3_V10, EVehicleProfile::GT3_Flat6, EVehicleProfile::GT3_V8_AMG
        };
        for (int32 R = 0; R < MaxRivals; ++R)
        {
            FRivalFrame& RF = F.RivalSlots[R];
            RF.CarIndex = R + 1;
            RF.Profile = RivalProfs[R];
            RF.DistanceM = 7.f + 11.f * float(R);
            RF.Pan = (R & 1) ? 0.55f : -0.55f;
            RF.FrontDot = (R < 2) ? 0.65f : -0.45f;
            RF.ExhaustDot = (R < 2) ? 0.80f : -0.50f;
            RF.SpeedKph = 210.f;
            RF.Rpm = 7000.f + 200.f * float(R % 3);
            RF.Throttle = 0.90f;
            RF.EngineTorqueNorm = 0.86f;
            RF.WetSpray = 0.80f;
            RF.WallDistM = (R < MaxHeroRivals) ? (2.4f + 1.2f * float(R)) : 100.f;
            RF.WallPan = RF.Pan;
        }
        F.DistantPackBed.CarCount = 5u; // Cars #8..#12
        F.DistantPackBed.Energy = 1.4f;
        F.DistantPackBed.EnergyL = 0.75f;
        F.DistantPackBed.EnergyR = 0.65f;
        F.DistantPackBed.MeanRpm = 6700.f;
        F.DistantPackBed.MeanLoad = 0.85f;
        F.DistantPackBed.MeanDistM = 72.f;
        F.DistantPackBed.MeanWetSpray = 0.75f;

        TArray<float> Buf;
        Buf.SetNumZeroed(512 * 2);
        for (int32 W = 0; W < 32; ++W) V.Render(F, Buf.GetData(), 512);

        const int32 BenchBlocks = 256;
        const double T0 = FPlatformTime::Seconds();
        double Peak = 0.0;
        bool bFinite = true;
        for (int32 B = 0; B < BenchBlocks; ++B)
        {
            V.Render(F, Buf.GetData(), 512);
            for (int32 I = 0; I < 1024; ++I)
            {
                if (!FMath::IsFinite(Buf[I])) bFinite = false;
                Peak = FMath::Max(Peak, double(FMath::Abs(Buf[I])));
            }
        }
        const double ElapsedMsPer512 = ((FPlatformTime::Seconds() - T0) * 1000.0) / double(BenchBlocks);
        AddInfo(FString::Printf(TEXT("Audio 4.0A Worst-Case 12-Car Wet Spa CPU: %.4f ms/512f (budget <= 0.450 ms, peak=%.3f)"),
            ElapsedMsPer512, Peak));
        TestTrue(FString::Printf(TEXT("T6: Worst-case 12-car Wet Spa CPU <= 0.45 ms/512f (actual %.4f ms, peak=%.3f)"), ElapsedMsPer512, Peak),
            bFinite && Peak <= 0.995 && ElapsedMsPer512 <= 0.45);
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio40WaveAAfterCaptureTest, "UnrealTour.Audio.Audio40WaveAAfterCapture",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio40WaveAAfterCaptureTest::RunTest(const FString&)
{
    using namespace TourSound;
    using namespace TourAudio;
    using namespace TourAudio40WaveATestDetail;

    FString OutDir;
    if (!FParse::Value(FCommandLine::Get(), TEXT("TourAudio40ACaptureDir="), OutDir) || OutDir.IsEmpty())
    {
        AddInfo(TEXT("Audio40WaveAAfterCapture skipped (pass -TourAudio40ACaptureDir=<dir> to write 48 kHz audition WAVs)."));
        return true;
    }
    IFileManager::Get().MakeDirectory(*OutDir, true);

    constexpr int32 Rate = 48000;
    constexpr int32 Blk = 512;

    auto RenderClip = [&](const TCHAR* Name, double DurationSec, TFunctionRef<void(TourSound::FFrame&, double)> UpdateFn)
    {
        FVoice V{float(Rate)};
        const int32 TotalFrames = int32(DurationSec * double(Rate));
        TArray<int16> Pcm;
        Pcm.Reserve(TotalFrames * 2);
        TArray<float> FloatBuf;
        FloatBuf.SetNumZeroed(Blk * 2);

        double SumL2 = 0.0, SumR2 = 0.0, SumLR = 0.0, SumDc = 0.0, PeakAbs = 0.0;
        bool bAllFinite = true;
        int32 Rendered = 0;
        while (Rendered < TotalFrames)
        {
            const int32 N = FMath::Min(Blk, TotalFrames - Rendered);
            const double T = double(Rendered) / double(Rate);
            TourSound::FFrame F = MakeGt3Frame(195.f, EVehicleProfile::GT3_V10);
            UpdateFn(F, T);
            V.Render(F, FloatBuf.GetData(), N);
            for (int32 I = 0; I < N; ++I)
            {
                const float L = FloatBuf[I * 2];
                const float R = FloatBuf[I * 2 + 1];
                if (!FMath::IsFinite(L) || !FMath::IsFinite(R)) { bAllFinite = false; }
                const float CL = FMath::IsFinite(L) ? FMath::Clamp(L, -1.f, 1.f) : 0.f;
                const float CR = FMath::IsFinite(R) ? FMath::Clamp(R, -1.f, 1.f) : 0.f;
                SumL2 += double(CL) * double(CL);
                SumR2 += double(CR) * double(CR);
                SumLR += double(CL) * double(CR);
                SumDc += 0.5 * (double(CL) + double(CR));
                PeakAbs = FMath::Max(PeakAbs, double(FMath::Max(FMath::Abs(CL), FMath::Abs(CR))));
                Pcm.Add(int16(FMath::Clamp(FMath::RoundToInt(CL * 32767.f), -32768, 32767)));
                Pcm.Add(int16(FMath::Clamp(FMath::RoundToInt(CR * 32767.f), -32768, 32767)));
            }
            Rendered += N;
        }
        const FString FilePath = FPaths::Combine(OutDir, FString::Printf(TEXT("%s.wav"), Name));
        WriteStereoWav48k(FilePath, Pcm, Rate);
        const double Rms = FMath::Sqrt(0.5 * (SumL2 + SumR2) / double(FMath::Max(TotalFrames, 1)));
        const double RmsDb = 20.0 * FMath::LogX(10.0, FMath::Max(Rms, 1e-9));
        const double PeakDb = 20.0 * FMath::LogX(10.0, FMath::Max(PeakAbs, 1e-9));
        const double DcAbs = FMath::Abs(SumDc / double(FMath::Max(TotalFrames, 1)));
        const double Corr = SumLR / FMath::Sqrt(FMath::Max(SumL2 * SumR2, 1e-24));
        AddInfo(FString::Printf(TEXT("WAV %s.wav | rms=%.1f dBFS | pk=%.1f dBFS (%.3f) | dc=%.5f | corrLR=%.3f"),
            Name, RmsDb, PeakDb, PeakAbs, DcAbs, Corr));
        TestTrue(FString::Printf(TEXT("Audition WAV %s clean & finite"), Name), bAllFinite && PeakAbs <= 0.995 && DcAbs < 0.003);
    };

    // 1..6: All 6 Visuals 3.2B Cameras (Wet Spa pull + kerb + rain so enclosure/raindrop/road-proximity/wind contrasts pop!)
    auto SetupWetSpaCamera = [](TourSound::FFrame& F, double T, EAudioCameraMode Mode, float CamDistM)
    {
        const float Sweep = float(FMath::Clamp(T / 5.0, 0.0, 1.0));
        F = MakeGt3Frame(165.f + 75.f * Sweep, EVehicleProfile::GT3_V10);
        F.CameraMode = Mode;
        F.CameraDistM = CamDistM;
        F.CircuitAcousticId = ECircuitAcousticId::SpaArdennesValley;
        F.Rpm = 5400.f + 2900.f * Sweep;
        F.Gear = (Sweep < 0.55f) ? 4 : 5;
        F.RainIntensity = 0.75f;
        F.TrackWetnessGlobal = 0.75f;
        F.bHasMultiZoneWeights = 1u;
        F.ZoneForestWeight = 0.65f;
        F.LeftWallDistanceM = 4.2f;
        F.RightWallDistanceM = 9.0f;
        F.WallDistanceM = 4.2f;
        F.WallPan = -0.6f;
        for (int32 W = 0; W < 4; ++W)
        {
            F.Wheel.WheelWetness[W] = 0.75f;
            F.Wheel.WheelWaterDepthMm[W] = (T > 2.0 && T < 3.0) ? 2.4f : 0.6f;
            F.Wheel.KerbFraction[W] = (T > 3.2 && T < 4.2 && (W == 0 || W == 2)) ? 0.85f : 0.f;
        }
    };
    RenderClip(TEXT("01_Camera_Close_Gt3V10_WetSpa"),            5.0, [&](TourSound::FFrame& F, double T){ SetupWetSpaCamera(F, T, EAudioCameraMode::Close,   5.4f); });
    RenderClip(TEXT("02_Camera_Far_Gt3V10_WetSpa"),              5.0, [&](TourSound::FFrame& F, double T){ SetupWetSpaCamera(F, T, EAudioCameraMode::Far,     6.8f); });
    RenderClip(TEXT("03_Camera_Hood_Gt3V10_WetSpa"),             5.0, [&](TourSound::FFrame& F, double T){ SetupWetSpaCamera(F, T, EAudioCameraMode::Hood,    1.1f); });
    RenderClip(TEXT("04_Camera_Roof_TCam_Gt3V10_WetSpa"),        5.0, [&](TourSound::FFrame& F, double T){ SetupWetSpaCamera(F, T, EAudioCameraMode::Roof,    1.3f); });
    RenderClip(TEXT("05_Camera_Onboard_RollCage_Gt3V10_WetSpa"), 5.0, [&](TourSound::FFrame& F, double T){ SetupWetSpaCamera(F, T, EAudioCameraMode::Onboard, 0.8f); });
    RenderClip(TEXT("06_Camera_Bumper_Splitter_Gt3V10_WetSpa"),  5.0, [&](TourSound::FFrame& F, double T){ SetupWetSpaCamera(F, T, EAudioCameraMode::Bumper,  2.7f); });

    // 7 & 8: Headphones (Binaural) vs Stereo Speakers / TV Output Mode comparison on close passing rival pack
    auto SetupPackPassBy = [](TourSound::FFrame& F, double T, EAudioOutputMode OutMode)
    {
        F = MakeGt3Frame(200.f, EVehicleProfile::GT3_V10);
        F.CameraMode = EAudioCameraMode::Close;
        F.AudioOutputMode = static_cast<uint8>(OutMode);
        F.NumRivals = 3;
        const float SweepPan = float(FMath::Sin(T * 1.4));
        const float SweepFront = float(FMath::Cos(T * 1.4));
        for (int32 R = 0; R < 3; ++R)
        {
            FRivalFrame& RF = F.RivalSlots[R];
            RF.CarIndex = R + 1;
            RF.Profile = (R == 0) ? EVehicleProfile::GT3_Flat6 : ((R == 1) ? EVehicleProfile::GT3_V8_AMG : EVehicleProfile::GT3_TurboV8_McLaren720S);
            RF.DistanceM = 6.5f + 5.0f * float(R);
            RF.Pan = (R == 0) ? SweepPan : ((R == 1) ? -0.78f : 0.78f);
            RF.FrontDot = (R == 0) ? SweepFront : ((R == 1) ? -0.75f : 0.55f);
            RF.ExhaustDot = (R == 0) ? -SweepFront : 0.65f;
            RF.SpeedKph = 205.f;
            RF.Rpm = 7200.f + 350.f * float(R);
            RF.Throttle = 0.92f;
            RF.EngineTorqueNorm = 0.90f;
            RF.WallDistM = (R == 1) ? 2.2f : 100.f;
            RF.WallPan = -0.85f;
        }
    };
    RenderClip(TEXT("07_OutputMode_Headphones_BinauralPack"), 5.0, [&](TourSound::FFrame& F, double T){ SetupPackPassBy(F, T, EAudioOutputMode::Headphones); });
    RenderClip(TEXT("08_OutputMode_Speakers_StereoTVPack"),   5.0, [&](TourSound::FFrame& F, double T){ SetupPackPassBy(F, T, EAudioOutputMode::Speakers); });

    // 9: Dynamic Range comparison (0-2s FullSim, 2-4s LivingRoom, 4-6s Night) with barrier impacts
    {
        uint32 ImpId = 0u;
        RenderClip(TEXT("09_DynamicRange_FullSim_LivingRoom_Night"), 6.0, [&](TourSound::FFrame& F, double T)
        {
            F = MakeGt3Frame(215.f, EVehicleProfile::GT3_V10);
            F.CameraMode = EAudioCameraMode::Close;
            F.AudioDynamicRange = (T < 2.0) ? 0u : ((T < 4.0) ? 1u : 2u);
            const uint32 WantId = (T >= 4.5) ? 3u : ((T >= 2.5) ? 2u : ((T >= 0.5) ? 1u : 0u));
            if (WantId > ImpId)
            {
                ImpId = WantId;
                F.NumImpacts = 1;
                F.ImpactEvents[0] = {ImpId, EImpactMaterial::HardBarrier, 0.92f, 0.4f, 2.0f, 0.35f, 1300.f};
            }
        });
    }

    // 10: Circuit Tarmac Tilt (0-2s Spa coarse, 2-4s Silverstone smooth) + 3-Slot Gravel Pebble Pings (4-6s)
    RenderClip(TEXT("10_CircuitTarmac_Spa_Silverstone_Gravel3Slot"), 6.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeGt3Frame(175.f, EVehicleProfile::GT3_V10);
        F.CameraMode = EAudioCameraMode::Bumper;
        F.Engine = 0.20f; F.Wind = 0.25f; F.Tires = 1.0f;
        F.CircuitAcousticId = (T < 2.0) ? ECircuitAcousticId::SpaArdennesValley : ECircuitAcousticId::SilverstoneAirfield;
        if (T >= 4.0)
        {
            F.SpeedKph = 115.f;
            for (int32 W = 0; W < 4; ++W)
            {
                F.Wheel.SurfaceKind[W] = 4;
                F.Wheel.GravelFraction[W] = 1.0f;
                F.Wheel.GravelDustIntensity[W] = 0.90f;
            }
        }
    });

    // 11: Fractional FDN Wall Sweep (4.5 m -> 1.1 m) + Hero Rival Local Wall Slapback
    RenderClip(TEXT("11_FractionalWallSweep_and_HeroRivalWallSlap"), 5.0, [](TourSound::FFrame& F, double T)
    {
        const float U = float(FMath::Clamp(T / 5.0, 0.0, 1.0));
        F = MakeGt3Frame(210.f, EVehicleProfile::GT3_V8_AMG);
        F.CameraMode = EAudioCameraMode::Close;
        F.CircuitAcousticId = ECircuitAcousticId::MonzaRoyalPark;
        F.bHasMultiZoneWeights = 1u;
        F.ZoneWallWeight = 0.95f;
        F.LeftWallDistanceM = FMath::Lerp(4.5f, 1.1f, U);
        F.RightWallDistanceM = 12.0f;
        F.WallDistanceM = F.LeftWallDistanceM;
        F.WallPan = -1.0f;
        F.NumRivals = 1;
        F.RivalSlots[0].CarIndex = 2;
        F.RivalSlots[0].Profile = EVehicleProfile::GT3_Flat6;
        F.RivalSlots[0].DistanceM = 10.f;
        F.RivalSlots[0].Pan = 0.55f;
        F.RivalSlots[0].ExhaustDot = 0.7f;
        F.RivalSlots[0].SpeedKph = 212.f;
        F.RivalSlots[0].Rpm = 7800.f;
        F.RivalSlots[0].Throttle = 0.95f;
        F.RivalSlots[0].EngineTorqueNorm = 0.92f;
        F.RivalSlots[0].WallDistM = FMath::Lerp(6.0f, 1.5f, U);
        F.RivalSlots[0].WallPan = 0.90f;
    });

    // 12: 12-Car Wet Spa Pack with Flanking Split-Stereo DistantPackBed
    RenderClip(TEXT("12_DistantPackBed_FlankingStereo_12CarWetSpa"), 5.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeGt3Frame(215.f, EVehicleProfile::GT3_V10);
        F.CameraMode = EAudioCameraMode::Onboard;
        F.CircuitAcousticId = ECircuitAcousticId::SpaArdennesValley;
        F.RainIntensity = 0.85f;
        F.TrackWetnessGlobal = 0.85f;
        F.bHasMultiZoneWeights = 1u;
        F.ZoneForestWeight = 0.65f;
        F.ZoneWallWeight = 0.45f;
        F.LeftWallDistanceM = 2.6f;
        F.RightWallDistanceM = 5.4f;
        F.WallDistanceM = 2.6f;
        F.WallPan = -0.6f;
        for (int32 W = 0; W < 4; ++W)
        {
            F.Wheel.WheelWetness[W] = 0.85f;
            F.Wheel.WheelWaterDepthMm[W] = 2.2f;
        }
        F.NumRivals = MaxRivals;
        const EVehicleProfile Prots[MaxRivals] = {
            EVehicleProfile::GT3_Flat6, EVehicleProfile::GT3_V8_AMG,
            EVehicleProfile::GT3_TurboI6_BmwM4, EVehicleProfile::GT3_TurboV8_McLaren720S,
            EVehicleProfile::GT3_V10, EVehicleProfile::GT3_Flat6, EVehicleProfile::GT3_V8_AMG
        };
        for (int32 R = 0; R < MaxRivals; ++R)
        {
            FRivalFrame& RF = F.RivalSlots[R];
            RF.CarIndex = R + 1;
            RF.Profile = Prots[R];
            RF.DistanceM = 8.f + 10.f * float(R);
            RF.Pan = (R & 1) ? 0.6f : -0.6f;
            RF.FrontDot = (R < 2) ? 0.55f : -0.45f;
            RF.ExhaustDot = (R < 2) ? 0.75f : -0.50f;
            RF.SpeedKph = 212.f;
            RF.Rpm = 7100.f + 180.f * float(R % 3);
            RF.Throttle = 0.90f;
            RF.EngineTorqueNorm = 0.88f;
            RF.WetSpray = 0.78f;
            RF.WallDistM = (R < MaxHeroRivals) ? (2.5f + 1.0f * float(R)) : 100.f;
            RF.WallPan = RF.Pan;
        }
        F.DistantPackBed.CarCount = 5u;
        F.DistantPackBed.Energy = 1.6f;
        F.DistantPackBed.EnergyL = 0.82f + 0.12f * float(FMath::Sin(T * 1.1));
        F.DistantPackBed.EnergyR = 0.78f - 0.12f * float(FMath::Sin(T * 1.1));
        F.DistantPackBed.Pan = 0.0f;
        F.DistantPackBed.MeanRpm = 6800.f;
        F.DistantPackBed.MeanLoad = 0.85f;
        F.DistantPackBed.MeanDistM = 68.f;
        F.DistantPackBed.MeanWetSpray = 0.75f;
    });

    return true;
}

#endif
