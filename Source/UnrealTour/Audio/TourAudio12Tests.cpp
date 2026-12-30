#include "TourSound.h"
#include "TourAudioTireProfile.h"
#include "TourAudioPackProfile.h"
#include "TourAudioChassisProfile.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/FileManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include <type_traits>

namespace TourAudio12TestDetail
{
struct FAudio12Metrics
{
    double Rms = 0.;
    double RmsL = 0.;
    double RmsR = 0.;
    double CentroidHz = 0.;
    double MaxSingleBinRatio = 0.;
    double Band12To48Rms = 0.;
    double Band42To95Rms = 0.;
    double Band45To115Rms = 0.;
    double Band75To220Rms = 0.;
    double Band110To380Rms = 0.;
    double Band140To420Rms = 0.;
    double Band280To680Rms = 0.;
    double Band600To2400Rms = 0.;
    double Band1200To7500Rms = 0.;
    double Band1500To7500Rms = 0.;
    double Band2800To7500Rms = 0.;
    double Band3400To12000Rms = 0.;
    double Band6000To16000Rms = 0.;
    double Dc = 0.;
    float Peak = 0.f;
    float MinLimiterGain = 1.f;
    bool bFinite = true;
};

static double ToDb(double Lin)
{
    return 20.0 * FMath::Loge(FMath::Max(Lin, 1e-9)) / 2.302585092994046;
}

static void WriteStereoWav48k(const FString& Path, const TArray<int16>& Samples, int32 Rate)
{
    TArray<uint8> Bytes;
    const int32 DataBytes = Samples.Num() * 2;
    Bytes.SetNumUninitialized(44 + DataBytes);
    auto Put16 = [&](int32 At, uint16 V) { Bytes[At] = uint8(V); Bytes[At + 1] = uint8(V >> 8); };
    auto Put32 = [&](int32 At, uint32 V)
    {
        Bytes[At] = uint8(V); Bytes[At + 1] = uint8(V >> 8);
        Bytes[At + 2] = uint8(V >> 16); Bytes[At + 3] = uint8(V >> 24);
    };
    Put32(0, 0x46464952u);
    Put32(4, uint32(36 + DataBytes));
    Put32(8, 0x45564157u);
    Put32(12, 0x20746d66u);
    Put32(16, 16);
    Put16(20, 1);
    Put16(22, 2);
    Put32(24, uint32(Rate));
    Put32(28, uint32(Rate * 4));
    Put16(32, 4);
    Put16(34, 16);
    Put32(36, 0x61746164u);
    Put32(40, uint32(DataBytes));
    for (int32 I = 0; I < Samples.Num(); ++I)
    {
        const uint16 V = uint16(Samples[I]);
        Bytes[44 + I * 2] = uint8(V);
        Bytes[45 + I * 2] = uint8(V >> 8);
    }
    IFileManager::Get().MakeDirectory(*FPaths::GetPath(Path), true);
    FFileHelper::SaveArrayToFile(Bytes, *Path);
}

static void ComputeFft16384(const TArray<double>& RealIn, TArray<double>& MagSqOut)
{
    constexpr int32 N = 16384;
    TArray<double> Re, Im;
    Re.SetNumZeroed(N);
    Im.SetNumZeroed(N);
    const int32 CopyN = FMath::Min(N, RealIn.Num());
    for (int32 I = 0; I < CopyN; ++I)
    {
        const double Win = 0.5 - 0.5 * FMath::Cos(2.0 * UE_DOUBLE_PI * double(I) / double(FMath::Max(CopyN - 1, 1)));
        Re[I] = RealIn[I] * Win;
    }
    for (int32 I = 1, J = 0; I < N; ++I)
    {
        int32 Bit = N >> 1;
        for (; J & Bit; Bit >>= 1) J ^= Bit;
        J ^= Bit;
        if (I < J) { Swap(Re[I], Re[J]); Swap(Im[I], Im[J]); }
    }
    for (int32 Len = 2; Len <= N; Len <<= 1)
    {
        const double Ang = -2.0 * UE_DOUBLE_PI / double(Len);
        const double WLenRe = FMath::Cos(Ang);
        const double WLenIm = FMath::Sin(Ang);
        for (int32 I = 0; I < N; I += Len)
        {
            double WRe = 1.0, WIm = 0.0;
            const int32 Half = Len >> 1;
            for (int32 J = 0; J < Half; ++J)
            {
                const double URe = Re[I + J], UIm = Im[I + J];
                const double VRe = Re[I + J + Half] * WRe - Im[I + J + Half] * WIm;
                const double VIm = Re[I + J + Half] * WIm + Im[I + J + Half] * WRe;
                Re[I + J] = URe + VRe;
                Im[I + J] = UIm + VIm;
                Re[I + J + Half] = URe - VRe;
                Im[I + J + Half] = UIm - VIm;
                const double NextRe = WRe * WLenRe - WIm * WLenIm;
                WIm = WRe * WLenIm + WIm * WLenRe;
                WRe = NextRe;
            }
        }
    }
    MagSqOut.SetNumUninitialized(N / 2 + 1);
    for (int32 K = 0; K <= N / 2; ++K)
    {
        MagSqOut[K] = Re[K] * Re[K] + Im[K] * Im[K];
    }
}

static FAudio12Metrics AnalyzeBuffer(const TArray<float>& Stereo, int32 Rate)
{
    FAudio12Metrics M;
    const int32 Frames = Stereo.Num() / 2;
    if (Frames < 64) return M;

    double SumSqL = 0., SumSqR = 0., SumDc = 0.;
    for (int32 I = 0; I < Frames; ++I)
    {
        const float L = Stereo[I * 2];
        const float R = Stereo[I * 2 + 1];
        M.bFinite &= FMath::IsFinite(L) && FMath::IsFinite(R);
        M.Peak = FMath::Max(M.Peak, FMath::Max(FMath::Abs(L), FMath::Abs(R)));
        SumSqL += double(L) * L;
        SumSqR += double(R) * R;
        SumDc += double(L) + double(R);
    }
    M.RmsL = FMath::Sqrt(SumSqL / double(Frames));
    M.RmsR = FMath::Sqrt(SumSqR / double(Frames));
    M.Rms = FMath::Sqrt((SumSqL + SumSqR) / (2.0 * double(Frames)));
    M.Dc = FMath::Abs(SumDc / (2.0 * double(Frames)));

    constexpr int32 FftN = 16384;
    constexpr int32 Hop = 8192;
    TArray<double> AvgSpec;
    AvgSpec.SetNumZeroed(FftN / 2 + 1);
    int32 Windows = 0;
    TArray<double> Chunk;
    Chunk.SetNumUninitialized(FftN);
    TArray<double> MagSq;
    for (int32 Off = 0; Off + FftN <= Frames; Off += Hop)
    {
        for (int32 I = 0; I < FftN; ++I)
            Chunk[I] = 0.5 * (double(Stereo[(Off + I) * 2]) + double(Stereo[(Off + I) * 2 + 1]));
        ComputeFft16384(Chunk, MagSq);
        for (int32 K = 0; K <= FftN / 2; ++K) AvgSpec[K] += MagSq[K];
        ++Windows;
    }
    if (Windows == 0)
    {
        Chunk.Init(0.0, FftN);
        for (int32 I = 0; I < FMath::Min(Frames, FftN); ++I)
            Chunk[I] = 0.5 * (double(Stereo[I * 2]) + double(Stereo[I * 2 + 1]));
        ComputeFft16384(Chunk, MagSq);
        AvgSpec = MagSq;
        Windows = 1;
    }

    const double BinHz = double(Rate) / double(FftN);
    double Tot = 0., CentNum = 0., MaxBin = 0.;
    double E12_48 = 0., E42_95 = 0., E45_115 = 0., E75_220 = 0., E110_380 = 0., E140_420 = 0.;
    double E280_680 = 0., E600_2400 = 0., E1200_7500 = 0., E1500_7500 = 0., E2800_7500 = 0., E3400_12000 = 0., E6000_16000 = 0.;
    for (int32 K = 1; K <= FftN / 2; ++K)
    {
        const double Hz = double(K) * BinHz;
        const double P = AvgSpec[K] / double(Windows);
        Tot += P;
        CentNum += Hz * P;
        if (P > MaxBin) MaxBin = P;
        if (Hz >= 12.   && Hz <= 48.)    E12_48      += P;
        if (Hz >= 42.   && Hz <= 95.)    E42_95      += P;
        if (Hz >= 45.   && Hz <= 115.)   E45_115     += P;
        if (Hz >= 75.   && Hz <= 220.)   E75_220     += P;
        if (Hz >= 110.  && Hz <= 380.)   E110_380    += P;
        if (Hz >= 140.  && Hz <= 420.)   E140_420    += P;
        if (Hz >= 280.  && Hz <= 680.)   E280_680    += P;
        if (Hz >= 600.  && Hz <= 2400.)  E600_2400   += P;
        if (Hz >= 1200. && Hz <= 7500.)  E1200_7500  += P;
        if (Hz >= 1500. && Hz <= 7500.)  E1500_7500  += P;
        if (Hz >= 2800. && Hz <= 7500.)  E2800_7500  += P;
        if (Hz >= 3400. && Hz <= 12000.) E3400_12000 += P;
        if (Hz >= 6000. && Hz <= 16000.) E6000_16000 += P;
    }
    const double SafeTot = FMath::Max(Tot, 1e-18);
    M.CentroidHz = CentNum / SafeTot;
    M.MaxSingleBinRatio = MaxBin / SafeTot;
    const double Scale = M.Rms / FMath::Sqrt(SafeTot);
    M.Band12To48Rms      = FMath::Sqrt(E12_48)      * Scale;
    M.Band42To95Rms      = FMath::Sqrt(E42_95)      * Scale;
    M.Band45To115Rms     = FMath::Sqrt(E45_115)     * Scale;
    M.Band75To220Rms     = FMath::Sqrt(E75_220)     * Scale;
    M.Band110To380Rms    = FMath::Sqrt(E110_380)    * Scale;
    M.Band140To420Rms    = FMath::Sqrt(E140_420)    * Scale;
    M.Band280To680Rms    = FMath::Sqrt(E280_680)    * Scale;
    M.Band600To2400Rms   = FMath::Sqrt(E600_2400)   * Scale;
    M.Band1200To7500Rms  = FMath::Sqrt(E1200_7500)  * Scale;
    M.Band1500To7500Rms  = FMath::Sqrt(E1500_7500)  * Scale;
    M.Band2800To7500Rms  = FMath::Sqrt(E2800_7500)  * Scale;
    M.Band3400To12000Rms = FMath::Sqrt(E3400_12000) * Scale;
    M.Band6000To16000Rms = FMath::Sqrt(E6000_16000) * Scale;
    return M;
}

static FAudio12Metrics AnalyzeVoice(const TourSound::FFrame& Frame, int32 Rate = 48000, int32 Blocks = 56, int32 Skip = 18)
{
    constexpr int32 Blk = 512;
    TourSound::FVoice Voice{float(Rate)};
    float Buf[Blk * 2];
    TArray<float> Out;
    Out.Reserve((Blocks - Skip) * Blk * 2);
    float MinLim = 1.f;
    for (int32 B = 0; B < Blocks; ++B)
    {
        Voice.Render(Frame, Buf, Blk);
        if (B >= Skip)
        {
            MinLim = FMath::Min(MinLim, Voice.GetMasterLimiterGain());
            Out.Append(Buf, Blk * 2);
        }
    }
    FAudio12Metrics M = AnalyzeBuffer(Out, Rate);
    M.MinLimiterGain = MinLim;
    return M;
}

static TourSound::FFrame MakeBaseFrame(float SpeedKph, TourSound::EVehicleProfile Prof = TourSound::EVehicleProfile::GT3_V10)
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
        : ((Prof == TourSound::EVehicleProfile::GT3_V8_AMG) ? 7500.f : 8600.f);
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

static void RenderAllAuditionClips(FAutomationTestBase& Test, const TCHAR* Suffix)
{
    constexpr int32 Rate = 48000;
    constexpr int32 Block = 512;
    const FString ScratchParent = TEXT("C:/Users/suun/AppData/Roaming/orca/chat-scratch/842c5d966c8e8b331ba5cfd47e24daaf");
    const FString OutDir = IFileManager::Get().DirectoryExists(*ScratchParent)
        ? FPaths::Combine(ScratchParent, TEXT("audio12_audition"))
        : FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("AudioEvidence"), TEXT("Audio12_Audition"));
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
        float MinLim = 1.f;
        bool bFinite = true;
        for (int32 At = 0; At < Total; At += Block)
        {
            const int32 Chunk = FMath::Min(Block, Total - At);
            const double T = double(At) / double(Rate);
            Script(Frame, T);
            Voice.Render(Frame, Buf, Chunk);
            MinLim = FMath::Min(MinLim, Voice.GetMasterLimiterGain());
            for (int32 I = 0; I < Chunk; ++I)
            {
                const float L = Buf[I * 2], R = Buf[I * 2 + 1];
                bFinite &= FMath::IsFinite(L) && FMath::IsFinite(R);
                Peak = FMath::Max(Peak, FMath::Max(FMath::Abs(L), FMath::Abs(R)));
                Pcm.Add(int16(FMath::RoundToInt(FMath::Clamp(L, -1.f, 1.f) * 32767.f)));
                Pcm.Add(int16(FMath::RoundToInt(FMath::Clamp(R, -1.f, 1.f) * 32767.f)));
            }
        }
        const FString Path = FPaths::Combine(OutDir, FString(Name) + FString(Suffix) + TEXT(".wav"));
        WriteStereoWav48k(Path, Pcm, Rate);
        Test.TestTrue(FString::Printf(TEXT("Audition %s%s finite & peak < 0.885 (pk=%.4f, minLim=%.3f)"), Name, Suffix, Peak, MinLim),
            bFinite && Peak < 0.885f && IFileManager::Get().FileExists(*Path));
    };

    // 01: 8-Car Grid Wall-of-Sound Start
    {
        uint32 ToneSeq = 0u;
        RenderClip(TEXT("01_8CarGrid_WallOfSound_Start"), 8.0, [&](TourSound::FFrame& F, double T)
        {
            const bool bLaunched = (T >= 1.8);
            const double RunT = FMath::Max(0.0, T - 1.8);
            int32 Gear = 1;
            float Rpm = 4800.f;
            float Kph = 0.f;
            bool bInCut = false;
            if (!bLaunched)
            {
                Rpm = 4400.f + 950.f * FMath::Sin(float(T * 5.2));
                Kph = 0.f; Gear = 1;
            }
            else if (RunT < 2.2)
            {
                const float U = float(RunT / 2.2);
                Gear = 1; Rpm = FMath::Lerp(4600.f, 8450.f, U); Kph = FMath::Lerp(0.f, 108.f, U);
                bInCut = (RunT >= 2.13);
            }
            else if (RunT < 4.3)
            {
                const float U = float((RunT - 2.2) / 2.1);
                Gear = 2; Rpm = FMath::Lerp(5900.f, 8450.f, U); Kph = FMath::Lerp(108.f, 168.f, U);
                bInCut = (RunT >= 4.23);
            }
            else
            {
                const float U = FMath::Clamp(float((RunT - 4.3) / 1.9), 0.f, 1.f);
                Gear = 3; Rpm = FMath::Lerp(6100.f, 8350.f, U); Kph = FMath::Lerp(168.f, 224.f, U);
            }
            F = MakeBaseFrame(Kph, TourSound::EVehicleProfile::GT3_V10);
            F.Gear = Gear; F.Rpm = Rpm;
            F.Throttle = bInCut ? 0.f : 0.98f;
            F.EngineTorqueNorm = bInCut ? 0.f : 0.95f;
            F.EngineThrottleActual = F.Throttle;
            F.SignedDrivelineTorqueNorm = bInCut ? 0.f : 0.92f;
            F.ClutchEngagement = bLaunched ? FMath::Clamp(float(RunT / 0.45), 0.25f, 1.f) : 0.f;
            F.PhysicsShiftCut = bInCut ? 1.f : 0.f;
            F.ShiftPhase = bInCut ? uint8(TourSound::EShiftPhase::UpshiftCut) : uint8(TourSound::EShiftPhase::None);
            F.ShiftEventCounter = (RunT >= 4.3) ? 2u : ((RunT >= 2.2) ? 1u : 0u);

            if (T >= 0.4 && T < 0.5 && ToneSeq < 1u) { ToneSeq = 1u; F.StartToneEvent = {1u, TourSound::EStartToneKind::RedLightBeep, 4, 0.85f}; }
            else if (T >= 1.1 && T < 1.2 && ToneSeq < 2u) { ToneSeq = 2u; F.StartToneEvent = {2u, TourSound::EStartToneKind::RedLightBeep, 5, 0.85f}; }
            else if (T >= 1.8 && T < 1.9 && ToneSeq < 3u) { ToneSeq = 3u; F.StartToneEvent = {3u, TourSound::EStartToneKind::LightsOutGo, 0, 0.90f}; }

            static constexpr TourSound::EVehicleProfile PackProf[7] = {
                TourSound::EVehicleProfile::GT3_V8_AMG,
                TourSound::EVehicleProfile::GT3_Flat6,
                TourSound::EVehicleProfile::GT3_TurboI6_BmwM4,
                TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S,
                TourSound::EVehicleProfile::GT3_V10,
                TourSound::EVehicleProfile::GT3_V8_AMG,
                TourSound::EVehicleProfile::GT3_Flat6
            };
            static constexpr float PackDist[7] = {5.5f, 7.2f, 10.5f, 13.8f, 17.5f, 22.0f, 27.5f};
            static constexpr float PackPan[7]  = {-0.75f, 0.72f, -0.45f, 0.48f, -0.30f, 0.32f, -0.18f};
            F.NumRivals = TourSound::MaxRivals;
            for (int32 R = 0; R < TourSound::MaxRivals; ++R)
            {
                TourSound::FRivalFrame& RF = F.RivalSlots[R];
                RF = {};
                RF.CarIndex = R + 1; RF.Profile = PackProf[R];
                RF.DistanceM = PackDist[R]; RF.Pan = PackPan[R];
                RF.FrontDot = (R < 2) ? 0.25f : 0.78f;
                RF.ExhaustDot = (R < 2) ? 0.55f : 0.88f;
                RF.SpeedKph = Kph * (0.96f + 0.02f * float(R & 1));
                const float ShiftOff = 0.14f * float(R);
                const bool bRivCut = bLaunched && ((RunT >= 2.0 + ShiftOff && RunT < 2.08 + ShiftOff) || (RunT >= 4.1 + ShiftOff && RunT < 4.18 + ShiftOff));
                RF.Rpm = FMath::Clamp(Rpm * (0.93f + 0.03f * float(R % 3)), 3200.f, 8900.f);
                RF.RedlineRpm = 8600.f; RF.Gear = Gear;
                RF.Throttle = bRivCut ? 0.f : 0.96f;
                RF.EngineTorqueNorm = bRivCut ? 0.f : 0.94f;
                RF.bPhysicsGearbox = true;
                RF.PhysicsShiftCut = bRivCut ? 1.f : 0.f;
                RF.ShiftPhase = bRivCut ? uint8(TourSound::EShiftPhase::UpshiftCut) : uint8(TourSound::EShiftPhase::None);
                RF.ShiftEventCounter = (RunT >= 4.18 + ShiftOff) ? 2u : ((RunT >= 2.08 + ShiftOff) ? 1u : 0u);
            }
        });
    }

    // 02: Close Pack Rival Shift Pop + Concrete Pit Wall Echo
    {
        uint32 BfCount[3] = {0u, 0u, 0u};
        RenderClip(TEXT("02_ClosePack_RivalShiftPop_WallEcho"), 7.0, [&](TourSound::FFrame& F, double T)
        {
            F = MakeBaseFrame(228.f, TourSound::EVehicleProfile::GT3_V10);
            F.SpatialZone = TourSound::ESpatialZoneKind::ConcreteWall;
            F.WallDistanceM = 2.2f; F.WallPan = -0.88f; F.WallMaxDistM = 10.f; F.WallReflScale = 1.20f;
            F.Rpm = 7100.f; F.Gear = 5; F.Throttle = 0.82f;
            F.NumRivals = 3;
            const TourSound::EVehicleProfile Profs[3] = {
                TourSound::EVehicleProfile::GT3_V8_AMG,
                TourSound::EVehicleProfile::GT3_Flat6,
                TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S
            };
            const float Pans[3] = {-0.78f, 0.72f, 0.28f};
            const float Dists[3] = {5.2f, 7.8f, 11.5f};
            for (int32 R = 0; R < 3; ++R)
            {
                TourSound::FRivalFrame& RF = F.RivalSlots[R];
                RF = {};
                RF.CarIndex = R + 10; RF.Profile = Profs[R];
                RF.DistanceM = Dists[R]; RF.Pan = Pans[R];
                RF.FrontDot = 0.30f; RF.ExhaustDot = 0.85f; RF.SpeedKph = 232.f;
                RF.Rpm = 7400.f + 350.f * float(R); RF.RedlineRpm = 8600.f; RF.Gear = 5; RF.bPhysicsGearbox = true;
                const double EventT = 1.1 + 1.8 * double(R);
                const bool bCutWin = (T >= EventT && T < EventT + 0.065);
                const bool bPopWin = (T >= EventT + 0.55 && T < EventT + 0.65);
                RF.Throttle = (bCutWin || bPopWin) ? 0.f : 0.96f;
                RF.EngineTorqueNorm = RF.Throttle;
                RF.PhysicsShiftCut = bCutWin ? 1.f : 0.f;
                RF.ShiftPhase = bCutWin ? uint8(TourSound::EShiftPhase::UpshiftCut) : uint8(TourSound::EShiftPhase::None);
                RF.ShiftEventCounter = (T >= EventT + 0.065) ? 1u : 0u;
                if (bPopWin && BfCount[R] == 0u) BfCount[R] = 1u;
                RF.BackfireEventId = BfCount[R];
            }
        });
    }

    // 03: Distant Grid Valley Echo + High-Speed Doppler Flyby
    RenderClip(TEXT("03_DistantGrid_ValleyEcho_Doppler"), 8.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseFrame(0.f, TourSound::EVehicleProfile::EV_SU7Ultra);
        F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f;
        F.Far = 1.f; F.bTvBroadcast = 1u; F.SpatialZone = TourSound::ESpatialZoneKind::Open;
        F.NumRivals = 3;
        const double PassT[3] = {2.0, 4.0, 5.8};
        const TourSound::EVehicleProfile Profs[3] = {
            TourSound::EVehicleProfile::GT3_V10,
            TourSound::EVehicleProfile::GT3_Flat6,
            TourSound::EVehicleProfile::GT3_V8_AMG
        };
        for (int32 R = 0; R < 3; ++R)
        {
            const float Along = float((T - PassT[R]) * 65.0);
            const float Lat = (R == 0) ? -14.f : ((R == 1) ? 28.f : -42.f);
            const float Dist = FMath::Sqrt(Along * Along + Lat * Lat);
            const float DirX = Along / FMath::Max(Dist, 1.f);
            TourSound::FRivalFrame& RF = F.RivalSlots[R];
            RF = {};
            RF.CarIndex = 20 + R; RF.Profile = Profs[R];
            RF.DistanceM = FMath::Clamp(Dist, 10.f, 145.f);
            RF.Pan = FMath::Clamp(Along / FMath::Max(Dist, 4.f), -1.f, 1.f);
            RF.FrontDot = -DirX; RF.ExhaustDot = DirX; RF.RadialVelMps = -65.f * DirX;
            RF.SpeedKph = 265.f; RF.Rpm = 8100.f; RF.RedlineRpm = 8600.f; RF.Gear = 6;
            RF.Throttle = 0.98f; RF.bPhysicsGearbox = true;
        }
    });

    // 04: Adaptive Mud-Carve (AMG V8 -> Porsche 992 Flat-6)
    RenderClip(TEXT("04_AdaptiveMudCarve_V8_vs_Flat6"), 8.0, [](TourSound::FFrame& F, double T)
    {
        const bool bFlat6 = (T >= 4.0);
        F = MakeBaseFrame(215.f, bFlat6 ? TourSound::EVehicleProfile::GT3_Flat6 : TourSound::EVehicleProfile::GT3_V8_AMG);
        F.ResetId = bFlat6 ? 2u : 1u;
        F.Rpm = bFlat6 ? 8300.f : 6800.f; F.Gear = 5; F.Throttle = 0.96f; F.EngineTorqueNorm = 0.94f;
        F.NumRivals = 4;
        for (int32 R = 0; R < 4; ++R)
        {
            TourSound::FRivalFrame& RF = F.RivalSlots[R];
            RF = {};
            RF.CarIndex = 30 + R;
            RF.Profile = (R % 2 == 0) ? TourSound::EVehicleProfile::GT3_V8_AMG : TourSound::EVehicleProfile::GT3_V10;
            RF.DistanceM = 6.5f + 3.5f * float(R); RF.Pan = (R % 2 == 0) ? -0.65f : 0.65f;
            RF.FrontDot = 0.35f; RF.ExhaustDot = 0.78f; RF.SpeedKph = 218.f;
            RF.Rpm = 6900.f + 250.f * float(R); RF.Gear = 5; RF.Throttle = 0.95f; RF.bPhysicsGearbox = true;
        }
    });

    // 05: Eau Rouge Cellasto Packer + Damper Thud
    RenderClip(TEXT("05_EauRouge_CellastoPacker_DamperThud"), 8.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseFrame(265.f, TourSound::EVehicleProfile::GT3_V10);
        F.Hood = (T >= 4.0) ? 1.f : 0.f;
        F.Rpm = 7850.f; F.Gear = 5; F.Throttle = 0.95f;
        const double LocalT = FMath::Fmod(T, 4.0);
        float BumpN = 0.f, Vcomp = 0.f;
        if (LocalT >= 1.0 && LocalT < 2.2)
        {
            const float Pulse = FMath::Sin(UE_PI * float((LocalT - 1.0) / 1.2));
            BumpN = 8200.f * Pulse * Pulse;
            Vcomp = 0.92f * FMath::Cos(UE_PI * float((LocalT - 1.0) / 1.2));
        }
        else if (LocalT >= 2.85 && LocalT < 3.12)
        {
            const float U = float((LocalT - 2.85) / 0.27);
            BumpN = 6400.f * FMath::Sin(UE_PI * U);
            Vcomp = 1.35f * FMath::Sin(UE_PI * U);
        }
        for (int32 I = 0; I < 4; ++I)
        {
            F.Wheel.LoadN[I] = (I < 2 ? 4200.f : 4800.f) + BumpN * 0.5f;
            F.Wheel.BumpStopForceN[I] = BumpN * ((I < 2) ? 1.0f : 0.85f);
            F.Wheel.SuspVelMps[I] = Vcomp;
            F.Wheel.SuspTravelM[I] = (BumpN > 100.f) ? 0.042f : 0.012f;
        }
    });

    // 06: Brakes — Cold GT3 CastIron (70C) -> Hot GT3 (480C) -> SU7 CarbonCeramic (280C)
    RenderClip(TEXT("06_Brakes_GT3Iron_ColdHotGroan_vs_SU7Ceramic"), 9.0, [](TourSound::FFrame& F, double T)
    {
        const int32 Seg = (T < 3.0) ? 0 : ((T < 6.0) ? 1 : 2);
        const float U = float(FMath::Fmod(T, 3.0) / 3.0);
        const float Kph = FMath::Lerp(45.f, 4.5f, U);
        const TourSound::EVehicleProfile Prof = (Seg == 2) ? TourSound::EVehicleProfile::EV_SU7Ultra : TourSound::EVehicleProfile::GT3_V10;
        F = MakeBaseFrame(Kph, Prof);
        F.ResetId = uint32(Seg + 1);
        F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Rivals = 0.f; F.Ambience = 0.f;
        F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::BrakesAndAssists));
        F.Wheel.BrakeDiscMaterial = (Seg == 2) ? 1u : 0u;
        const float DiscC = (Seg == 0) ? 70.f : ((Seg == 1) ? 480.f : 280.f);
        for (int32 I = 0; I < 4; ++I)
        {
            F.Wheel.BrakeFrictionTorqueNm[I] = (I < 2) ? 1350.f : 740.f;
            F.Wheel.BrakePressureBar[I] = (I < 2) ? 38.f : 28.f;
            F.Wheel.BrakeDiscTempC[I] = DiscC;
            F.Wheel.BrakePadTempC[I] = DiscC - 12.f;
        }
    });

    // 07: Splitter / Titanium Skid-Block Initial Slap + Sustained Scrape
    RenderClip(TEXT("07_SplitterPlank_InitialSlap_And_Skid"), 6.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseFrame(260.f, TourSound::EVehicleProfile::GT3_V10);
        F.Engine = 0.25f; F.Tires = 0.20f; F.Wind = 0.25f;
        F.Hood = (T >= 3.0) ? 1.f : 0.f;
        const double LocalT = FMath::Fmod(T, 3.0);
        const bool bBottom = (LocalT >= 0.8 && LocalT < 1.65);
        F.Wheel.FloorBottomingForceN = bBottom ? 4800.f : 0.f;
        F.AeroRideHeightFrontM = bBottom ? 0.012f : 0.055f;
    });

    // 08: Driveline Lash + Half-Clutch Chatter + Hood Monocoque Resonance
    RenderClip(TEXT("08_DrivelineLash_ClutchChatter_Monocoque"), 8.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseFrame(120.f, TourSound::EVehicleProfile::GT3_V10);
        F.Hood = 1.f; F.Tires = 0.f; F.Wind = 0.f;
        if (T < 2.4)
        {
            const float U = float(T / 2.4);
            F.Gear = 1; F.SpeedKph = FMath::Lerp(2.f, 55.f, U * U); F.Rpm = FMath::Lerp(4200.f, 5600.f, U);
            F.Throttle = 0.65f; F.EngineTorqueNorm = 0.58f;
            F.SignedDrivelineTorqueNorm = FMath::Lerp(0.18f, 0.72f, U);
            F.ClutchEngagement = FMath::Clamp(0.15f + 0.85f * U, 0.15f, 1.f);
        }
        else if (T < 5.2)
        {
            const bool bLift = (T >= 3.5);
            F.Gear = 2; F.SpeedKph = 115.f; F.Rpm = 7200.f;
            F.Throttle = bLift ? 0.f : 1.f; F.EngineTorqueNorm = bLift ? 0.f : 0.96f;
            F.SignedDrivelineTorqueNorm = bLift ? -0.68f : 0.94f;
            F.ClutchEngagement = 1.f; F.LsdLockTorqueNorm = bLift ? 0.55f : 0.85f;
        }
        else
        {
            const bool bLift = (T >= 6.4);
            F.Gear = 6; F.SpeedKph = 240.f; F.Rpm = 5400.f;
            F.Throttle = bLift ? 0.f : 0.28f; F.EngineTorqueNorm = bLift ? 0.f : 0.22f;
            F.SignedDrivelineTorqueNorm = bLift ? -0.14f : 0.20f;
            F.ClutchEngagement = 1.f; F.LsdLockTorqueNorm = 0.12f;
        }
    });

    // 09: Slipstream Dirty-Air Buffeting + Pull-Out Yaw Wind Shear
    RenderClip(TEXT("09_Slipstream_DirtyAirBuffet_PullOutShear"), 9.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseFrame(275.f, TourSound::EVehicleProfile::GT3_V10);
        F.Engine = 0.f; F.Tires = 0.f; F.Brakes = 0.f; F.Rivals = 0.f; F.Ambience = 0.f;
        F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::AeroWind));
        if (T < 2.8)
        {
            F.AeroDraft = 0.f; F.AeroYawRad = 0.f;
        }
        else if (T < 6.0)
        {
            F.AeroDraft = 0.88f; F.AeroYawRad = 0.008f * FMath::Sin(float(T * 4.0));
        }
        else
        {
            const float U = FMath::Clamp(float((T - 6.0) / 0.45), 0.f, 1.f);
            F.AeroDraft = 0.88f * (1.f - U);
            F.AeroYawRad = 0.075f * FMath::Sin(UE_PI * FMath::Clamp(float((T - 6.0) / 2.2), 0.f, 1.f));
        }
    });

    // 10: Full-Mix 8-Car Perspective (Chase 0-5s <-> Hood 5-10s)
    RenderClip(TEXT("10_FullMix_Perspective_And_CpuGuardrail"), 10.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseFrame(235.f, TourSound::EVehicleProfile::GT3_V10);
        F.Hood = (T >= 5.0) ? 1.f : 0.f;
        F.Rpm = 7800.f; F.Gear = 5; F.Throttle = 0.94f;
        F.AeroDraft = 0.65f; F.AeroYawRad = 0.04f; F.LsdLockTorqueNorm = 0.62f;
        F.SpatialZone = (FMath::Fmod(T, 5.0) >= 3.2) ? TourSound::ESpatialZoneKind::UnderpassBridge : TourSound::ESpatialZoneKind::ConcreteWall;
        F.WallDistanceM = 2.4f; F.WallPan = -0.75f; F.WallMaxDistM = 10.f;
        F.UnderpassReverbBoost = (F.SpatialZone == TourSound::ESpatialZoneKind::UnderpassBridge) ? TourSound::UnderpassReverbBoostMax : 0.f;
        for (int32 I = 0; I < 4; ++I)
        {
            F.Wheel.LoadN[I] = 4500.f;
            F.Wheel.SlipAngleRad[I] = FMath::DegreesToRadians(0.85f * 7.5f);
            F.Wheel.CombinedSlipNorm[I] = 0.85f;
            F.Wheel.BumpStopForceN[I] = (FMath::Fmod(T, 5.0) >= 1.5 && FMath::Fmod(T, 5.0) < 2.2) ? 5500.f : 0.f;
            F.Wheel.SuspVelMps[I] = (FMath::Fmod(T, 5.0) >= 1.5 && FMath::Fmod(T, 5.0) < 2.2) ? 0.85f : 0.f;
            F.Wheel.BrakeFrictionTorqueNm[I] = (FMath::Fmod(T, 5.0) >= 2.4 && FMath::Fmod(T, 5.0) < 3.0) ? ((I < 2) ? 1800.f : 950.f) : 0.f;
            F.Wheel.BrakePressureBar[I] = (F.Wheel.BrakeFrictionTorqueNm[I] > 0.f) ? 45.f : 0.f;
            F.Wheel.BrakeDiscTempC[I] = 240.f;
        }
        F.NumRivals = TourSound::MaxRivals;
        for (int32 R = 0; R < TourSound::MaxRivals; ++R)
        {
            TourSound::FRivalFrame& RF = F.RivalSlots[R];
            RF = {};
            RF.CarIndex = 40 + R;
            RF.Profile = (R == 3) ? TourSound::EVehicleProfile::EV_SU7Ultra : ((R % 2 == 0) ? TourSound::EVehicleProfile::GT3_Flat6 : TourSound::EVehicleProfile::GT3_V8_AMG);
            RF.DistanceM = 6.f + 7.f * float(R); RF.Pan = (R % 2 == 0) ? -0.68f : 0.68f;
            RF.FrontDot = 0.35f; RF.ExhaustDot = 0.78f; RF.SpeedKph = 238.f;
            RF.Rpm = 7600.f; RF.Gear = 5; RF.Throttle = 0.94f; RF.bPhysicsGearbox = true;
            RF.MotorRpm = 18000.f; RF.MotorLoad = 0.85f;
        }
    });
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio12OptionCTest, "UnrealTour.Audio.Audio12OptionC",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio12OptionCTest::RunTest(const FString&)
{
    using namespace TourAudio12TestDetail;
    constexpr int32 Rate = 48000;
    constexpr int32 Blk = 512;

    // Compile-time zero-heap lock-free POD contracts
    static_assert(std::is_trivially_copyable_v<TourSound::FWheelTelemetry>, "FWheelTelemetry must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FFrame>, "FFrame must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourAudio::PackAcoustics::FMudCarveProfile>, "FMudCarveProfile must be POD");
    static_assert(std::is_trivially_copyable_v<TourAudio::FBrakeMaterialAcousticProfile>, "FBrakeMaterialAcousticProfile must be POD");
    static_assert(std::is_trivially_copyable_v<TourAudio::FEvAudioProfile>, "FEvAudioProfile must be POD");
    static_assert(TourAudio::FAudioMixerGraph::ReflectSize == 16384, "AmbienceReverbBus ring must be fixed 16384 samples");

    // ------------------------------------------------------------------
    // T1: Option C Rebuilt Track WAVs Spectral Purity & ExpectedCount=90 (Audio 4.0C)
    // ------------------------------------------------------------------
    {
        const auto Bank = TourSound::FSampleBank::Get();
        TestTrue(TEXT("T1: SampleBank complete (ExpectedCount=90 preserved)"), Bank->IsComplete());

        auto AnalyzeSample = [&](const TourSound::FSample& S) -> FAudio12Metrics
        {
            TArray<float> Interleaved;
            Interleaved.SetNumUninitialized(S.NumFrames * 2);
            for (int32 I = 0; I < S.NumFrames; ++I)
            {
                Interleaved[I * 2] = S.Left[I];
                Interleaved[I * 2 + 1] = S.Right[I];
            }
            return AnalyzeBuffer(Interleaved, S.SampleRate);
        };

        const FAudio12Metrics BrakeM = AnalyzeSample(Bank->TrackBrakeBite);
        const FAudio12Metrics WindM  = AnalyzeSample(Bank->TrackAeroWind);
        const FAudio12Metrics SkidM  = AnalyzeSample(Bank->ScrapeSkidblockLoop);

        const double BrakeLowShare = (BrakeM.Band75To220Rms * BrakeM.Band75To220Rms) / FMath::Max(BrakeM.Rms * BrakeM.Rms, 1e-12);
        const double WindHiShare   = (WindM.Band1500To7500Rms * WindM.Band1500To7500Rms) / FMath::Max(WindM.Rms * WindM.Rms, 1e-12);
        const double SkidSparkShare= (SkidM.Band6000To16000Rms * SkidM.Band6000To16000Rms) / FMath::Max(SkidM.Rms * SkidM.Rms, 1e-12);

        TestTrue(FString::Printf(TEXT("T1a: Rebuilt track_brake_bite enriches 75-220 Hz body (%.1f%% >= 7%%, maxBin=%.4f < 0.04)"),
            BrakeLowShare * 100.0, BrakeM.MaxSingleBinRatio),
            BrakeM.bFinite && BrakeLowShare >= 0.07 && BrakeM.MaxSingleBinRatio < 0.04);
        TestTrue(FString::Printf(TEXT("T1b: Rebuilt track_aero_wind widens 1.5-7.5 kHz air (%.1f%% >= 18%%, maxBin=%.4f < 0.04)"),
            WindHiShare * 100.0, WindM.MaxSingleBinRatio),
            WindM.bFinite && WindHiShare >= 0.18 && WindM.MaxSingleBinRatio < 0.04);
        TestTrue(FString::Printf(TEXT("T1c: Rebuilt scrape_skidblock reinforces >6 kHz titanium sparks (%.1f%% >= 15%%, maxBin=%.4f < 0.04)"),
            SkidSparkShare * 100.0, SkidM.MaxSingleBinRatio),
            SkidM.bFinite && SkidSparkShare >= 0.15 && SkidM.MaxSingleBinRatio < 0.04);
    }

    // ------------------------------------------------------------------
    // T2: Pillar 1 — 8-Car Grid Acoustic Power Normalization & Limiter Headroom (>= 0.78)
    // ------------------------------------------------------------------
    {
        TourSound::FVoice V1{float(Rate)};
        TourSound::FVoice V7{float(Rate)};
        TourSound::FFrame F1 = MakeBaseFrame(110.f, TourSound::EVehicleProfile::GT3_V10);
        F1.Rpm = 7800.f; F1.Gear = 2; F1.Throttle = 1.f; F1.EngineTorqueNorm = 0.96f;
        F1.NumRivals = 1;
        F1.RivalSlots[0] = {};
        F1.RivalSlots[0].CarIndex = 1; F1.RivalSlots[0].Profile = TourSound::EVehicleProfile::GT3_V8_AMG;
        F1.RivalSlots[0].DistanceM = 6.f; F1.RivalSlots[0].Pan = -0.7f; F1.RivalSlots[0].ExhaustDot = 0.8f;
        F1.RivalSlots[0].SpeedKph = 112.f; F1.RivalSlots[0].Rpm = 7200.f; F1.RivalSlots[0].Gear = 2;
        F1.RivalSlots[0].Throttle = 1.f; F1.RivalSlots[0].bPhysicsGearbox = true;

        TourSound::FFrame F7 = F1;
        F7.NumRivals = TourSound::MaxRivals;
        for (int32 R = 0; R < TourSound::MaxRivals; ++R)
        {
            F7.RivalSlots[R] = F1.RivalSlots[0];
            F7.RivalSlots[R].CarIndex = R + 1;
            F7.RivalSlots[R].Profile = (R % 3 == 0) ? TourSound::EVehicleProfile::GT3_V8_AMG
                : ((R % 3 == 1) ? TourSound::EVehicleProfile::GT3_Flat6 : TourSound::EVehicleProfile::GT3_V10);
            F7.RivalSlots[R].DistanceM = 5.5f + 3.2f * float(R);
            F7.RivalSlots[R].Pan = (R % 2 == 0) ? -0.65f : 0.65f;
        }

        float Buf[Blk * 2];
        float MinLim7 = 1.f;
        float Peak7 = 0.f;
        for (int32 B = 0; B < 44; ++B)
        {
            V1.Render(F1, Buf, Blk);
            V7.Render(F7, Buf, Blk);
            if (B >= 16)
            {
                MinLim7 = FMath::Min(MinLim7, V7.GetMasterLimiterGain());
                for (float X : Buf) Peak7 = FMath::Max(Peak7, FMath::Abs(X));
            }
        }
        TestTrue(FString::Printf(TEXT("T2: Pack power normalization keeps 1-rival exact 1.0 (%.3f), normalizes 7-rival pack (%.3f < 0.72), MasterLimiterGain=%.3f >= 0.78, pk=%.4f < 0.885"),
            V1.GetPackPowerNormGain(), V7.GetPackPowerNormGain(), MinLim7, Peak7),
            FMath::IsNearlyEqual(V1.GetPackPowerNormGain(), 1.0f, 1e-3f) &&
            V7.GetPackPowerNormGain() < 0.72f &&
            MinLim7 >= 0.78f && Peak7 < 0.885f);
    }

    // ------------------------------------------------------------------
    // T3: Pillar 1 — 6-Vehicle Adaptive Mud-Carve Center Anchors
    // ------------------------------------------------------------------
    {
        auto CheckAnchor = [&](TourSound::EVehicleProfile Prof, float ExpectedHz)
        {
            TourSound::FVoice V{float(Rate)};
            TourSound::FFrame F = MakeBaseFrame(210.f, Prof);
            float Buf[Blk * 2];
            for (int32 B = 0; B < 4; ++B) V.Render(F, Buf, Blk);
            const float MeasHz = V.GetActiveMudCarveCenterHz();
            TestTrue(FString::Printf(TEXT("T3: Adaptive Mud-Carve profile %d center=%.0f Hz (expected %.0f Hz)"),
                int32(Prof), MeasHz, ExpectedHz),
                FMath::IsNearlyEqual(MeasHz, ExpectedHz, 0.5f));
        };
        CheckAnchor(TourSound::EVehicleProfile::GT3_V8_AMG,              185.f);
        CheckAnchor(TourSound::EVehicleProfile::GT3_V10,                 275.f);
        CheckAnchor(TourSound::EVehicleProfile::GT3_TurboI6_BmwM4,       295.f);
        CheckAnchor(TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S, 340.f);
        CheckAnchor(TourSound::EVehicleProfile::EV_SU7Ultra,             360.f);
        CheckAnchor(TourSound::EVehicleProfile::GT3_Flat6,               380.f);
    }

    // ------------------------------------------------------------------
    // T4: Pillar 1 — Rival Wall Echo, Mid-Field 5-7 Cut/ITD, 36/s Pan Alignment & 78-195 ms Valley Echo
    // ------------------------------------------------------------------
    {
        // 4a) Hero rival backfire reflects into AmbienceReverbBus when SpatialZone == ConcreteWall
        auto MeasureRivalWallEcho = [&](TourSound::ESpatialZoneKind Zone, float WallDist) -> double
        {
            TourSound::FVoice V{float(Rate)};
            TourSound::FFrame F = MakeBaseFrame(220.f, TourSound::EVehicleProfile::EV_SU7Ultra);
            F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Hood = 1.f;
            F.SpatialZone = Zone; F.WallDistanceM = WallDist; F.WallMaxDistM = 10.f;
            F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::AmbienceReverbBus));
            F.NumRivals = 1;
            F.RivalSlots[0] = {};
            F.RivalSlots[0].CarIndex = 11; F.RivalSlots[0].Profile = TourSound::EVehicleProfile::GT3_V8_AMG;
            F.RivalSlots[0].DistanceM = 6.f; F.RivalSlots[0].Pan = -0.8f; F.RivalSlots[0].ExhaustDot = 0.9f;
            F.RivalSlots[0].SpeedKph = 225.f; F.RivalSlots[0].Rpm = 7000.f; F.RivalSlots[0].Gear = 5;
            F.RivalSlots[0].Throttle = 0.95f; F.RivalSlots[0].bPhysicsGearbox = true;
            float Buf[Blk * 2];
            for (int32 B = 0; B < 20; ++B) V.Render(F, Buf, Blk);
            F.RivalSlots[0].BackfireEventId = 1u;
            double SumSq = 0.; int32 N = 0;
            for (int32 B = 0; B < 24; ++B)
            {
                V.Render(F, Buf, Blk);
                for (float X : Buf) { SumSq += double(X) * X; ++N; }
            }
            return FMath::Sqrt(SumSq / double(FMath::Max(N, 1)));
        };
        const double RivEchoOpen = MeasureRivalWallEcho(TourSound::ESpatialZoneKind::Open, 45.f);
        const double RivEchoWall = MeasureRivalWallEcho(TourSound::ESpatialZoneKind::ConcreteWall, 2.2f);
        TestTrue(FString::Printf(TEXT("T4a: Rival backfire reflects strongly off ConcreteWall (wall=%.4f > open=%.4f * 2.0)"),
            RivEchoWall, RivEchoOpen),
            RivEchoWall > RivEchoOpen * 2.0 && RivEchoWall > 0.008);

        // 4b) Far Track Valley Echo tail at 90..190 ms after dry cutoff in Far view
        {
            TourSound::FVoice V{float(Rate)};
            TourSound::FFrame F = MakeBaseFrame(230.f, TourSound::EVehicleProfile::GT3_V10);
            F.Engine = 1.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Far = 1.f; F.Hood = 0.f;
            F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::AmbienceReverbBus));
            float Buf[Blk * 2];
            for (int32 B = 0; B < 30; ++B) V.Render(F, Buf, Blk); // fill ring
            F.Engine = 0.f; F.PhysicsShiftCut = 1.f;
            // Skip 80 ms (~8 blocks) so legacy 51 ms taps have drained completely -> isolate 78-195 ms valley echo!
            for (int32 B = 0; B < 8; ++B) V.Render(F, Buf, Blk);
            double ValleySq = 0.; int32 VN = 0;
            for (int32 B = 0; B < 10; ++B) // 85..192 ms tail window
            {
                V.Render(F, Buf, Blk);
                for (float X : Buf) { ValleySq += double(X) * X; ++VN; }
            }
            const double ValleyTailRms = FMath::Sqrt(ValleySq / double(FMath::Max(VN, 1)));
            TestTrue(FString::Printf(TEXT("T4b: 16384-ring Far Valley Echo sustains 85-192 ms tail (rms=%.5f > 0.002)"),
                ValleyTailRms),
                ValleyTailRms > 0.002);
        }

        // 4c) Tier-2 Mid-Field rival (slot index 4) responds cleanly to UpshiftCut & directional nose/rear lobe
        {
            auto MeasureMidField = [&](bool bCut, float ExhaustDot) -> FAudio12Metrics
            {
                TourSound::FFrame F = MakeBaseFrame(210.f, TourSound::EVehicleProfile::EV_SU7Ultra);
                F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f;
                F.NumRivals = 5;
                for (int32 R = 0; R < 4; ++R)
                {
                    // Place 4 Hero cars far beyond cull distance so slot 4 (Tier-2 Mid-Field) is measured cleanly!
                    F.RivalSlots[R] = {};
                    F.RivalSlots[R].CarIndex = 100 + R; F.RivalSlots[R].DistanceM = 260.f;
                }
                TourSound::FRivalFrame& Mid = F.RivalSlots[4];
                Mid = {};
                Mid.CarIndex = 105; Mid.Profile = TourSound::EVehicleProfile::GT3_V10;
                Mid.DistanceM = 12.f; Mid.Pan = 0.85f; Mid.ExhaustDot = ExhaustDot;
                Mid.SpeedKph = 215.f; Mid.Rpm = 7600.f; Mid.Gear = 5;
                Mid.Throttle = bCut ? 0.f : 1.f; Mid.bPhysicsGearbox = true;
                Mid.PhysicsShiftCut = bCut ? 1.f : 0.f;
                Mid.ShiftPhase = bCut ? uint8(TourSound::EShiftPhase::UpshiftCut) : uint8(TourSound::EShiftPhase::None);
                return AnalyzeVoice(F, Rate, 36, 14);
            };
            const FAudio12Metrics MidWotRear  = MeasureMidField(false, +1.0f);
            const FAudio12Metrics MidCutRear  = MeasureMidField(true,  +1.0f);
            const FAudio12Metrics MidWotNose  = MeasureMidField(false, -1.0f);
            TestTrue(FString::Printf(TEXT("T4c: Tier-2 Mid-Field shift-cut drops RMS (wot=%.4f > cut=%.4f * 2.0) & directional lobe brightens rear vs nose (rear=%.0fHz > nose=%.0fHz)"),
                MidWotRear.Rms, MidCutRear.Rms, MidWotRear.CentroidHz, MidWotNose.CentroidHz),
                MidWotRear.Rms > MidCutRear.Rms * 2.0 && MidWotRear.CentroidHz > MidWotNose.CentroidHz * 1.10);
        }

        // 4d) 36/s Pan vs 40/s Doppler smoothing alignment (tau delta = 2.78 ms < 8 ms!)
        {
            const double PanTauMs = 1000.0 / double(TourAudio::PackAcoustics::SpatialTrackRateHz);
            const double DopTauMs = 1000.0 / double(TourAudio::PackAcoustics::DopplerTrackRateHz);
            const double LagDeltaMs = FMath::Abs(PanTauMs - DopTauMs);
            TestTrue(FString::Printf(TEXT("T4d: Pan/Doppler pass-by zero-crossing lag delta %.2f ms < 8.0 ms (pan=%.1f ms, dop=%.1f ms)"),
                LagDeltaMs, PanTauMs, DopTauMs),
                LagDeltaMs < 8.0);
        }
    }

    // ------------------------------------------------------------------
    // T5: Pillar 2 — Cellasto Packer 42-95 Hz Carbon-Monocoque Thud & Damper Valve Hiss
    // ------------------------------------------------------------------
    {
        auto MeasurePacker = [&](float BumpN, float VcompMps, float Hood) -> FAudio12Metrics
        {
            TourSound::FVoice V{float(Rate)};
            TourSound::FFrame F = MakeBaseFrame(255.f, TourSound::EVehicleProfile::GT3_V10);
            F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f; F.Hood = Hood;
            F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::ImpactsAndScrapes));
            float Buf[Blk * 2];
            for (int32 B = 0; B < 8; ++B) V.Render(F, Buf, Blk);
            for (int32 I = 0; I < 4; ++I)
            {
                F.Wheel.BumpStopForceN[I] = BumpN;
                F.Wheel.SuspVelMps[I] = VcompMps;
            }
            TArray<float> Out;
            Out.Reserve(28 * Blk * 2);
            for (int32 B = 0; B < 28; ++B)
            {
                // Irregular kerb/compression pulse schedule (avoids artificial periodic comb peaks in steady FFT)
                const bool bHit = (B == 0 || B == 7 || B == 16 || B == 23);
                const float Pulse = bHit ? BumpN : (BumpN * 0.55f);
                for (int32 I = 0; I < 4; ++I) F.Wheel.BumpStopForceN[I] = Pulse;
                V.Render(F, Buf, Blk);
                Out.Append(Buf, Blk * 2);
            }
            return AnalyzeBuffer(Out, Rate);
        };
        const FAudio12Metrics IdleM   = MeasurePacker(0.f, 0.f, 0.f);
        const FAudio12Metrics ChaseM  = MeasurePacker(8000.f, 0.95f, 0.f);
        const FAudio12Metrics HoodM   = MeasurePacker(8000.f, 0.95f, 1.f);
        const FAudio12Metrics DamperM = MeasurePacker(0.f, 1.30f, 0.f);

        TestTrue(FString::Printf(TEXT("T5: Cellasto packer 42-95 Hz thud active (idle=%.6f << chase=%.4f < hood=%.4f, pk=%.4f < 0.885, maxBin=%.4f < 0.06) & damper valve hiss active (%.4f)"),
            IdleM.Rms, ChaseM.Band42To95Rms, HoodM.Band42To95Rms, HoodM.Peak, HoodM.MaxSingleBinRatio, DamperM.Band600To2400Rms),
            IdleM.Rms < 1e-5 &&
            ChaseM.Band42To95Rms > 0.015 &&
            HoodM.Band42To95Rms > ChaseM.Band42To95Rms * 1.35 &&
            HoodM.Peak < 0.885f && HoodM.MaxSingleBinRatio < 0.06 &&
            DamperM.Band600To2400Rms > 0.008);
    }

    // ------------------------------------------------------------------
    // T6: Pillar 2 — Cast-Iron GT3 vs Carbon-Ceramic SU7 Brakes (Low Groan + Real Cold/Hot Squeal Window)
    // ------------------------------------------------------------------
    {
        auto MeasureBrake = [&](float Kph, float DiscC, uint8 DiscMat, TourSound::EVehicleProfile Prof) -> FAudio12Metrics
        {
            TourSound::FFrame F = MakeBaseFrame(Kph, Prof);
            F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Ambience = 0.f; F.Rivals = 0.f;
            F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::BrakesAndAssists));
            F.Wheel.BrakeDiscMaterial = DiscMat;
            for (int32 I = 0; I < 4; ++I)
            {
                F.Wheel.BrakeFrictionTorqueNm[I] = (I < 2) ? 1350.f : 740.f;
                F.Wheel.BrakePressureBar[I] = (I < 2) ? 38.f : 28.f;
                F.Wheel.BrakeDiscTempC[I] = DiscC;
                F.Wheel.BrakePadTempC[I] = DiscC - 10.f;
            }
            return AnalyzeVoice(F, Rate, 48, 16);
        };
        const FAudio12Metrics Gt3Cold70  = MeasureBrake(24.f,  70.f, 0u, TourSound::EVehicleProfile::GT3_V10);
        const FAudio12Metrics Gt3Hot480  = MeasureBrake(24.f, 480.f, 0u, TourSound::EVehicleProfile::GT3_V10);
        const FAudio12Metrics Gt3Fade720 = MeasureBrake(24.f, 720.f, 0u, TourSound::EVehicleProfile::GT3_V10);
        const FAudio12Metrics Su7Cer280  = MeasureBrake(24.f, 280.f, 1u, TourSound::EVehicleProfile::EV_SU7Ultra);

        TestTrue(FString::Printf(TEXT("T6a: Cast-Iron GT3 low-speed 75-220 Hz stick-slip groan rich (GT3=%.4f > SU7=%.4f * 1.4, maxBin=%.4f < 0.06)"),
            Gt3Cold70.Band75To220Rms, Su7Cer280.Band75To220Rms, Gt3Cold70.MaxSingleBinRatio),
            Gt3Cold70.Band75To220Rms > 0.018 &&
            Gt3Cold70.Band75To220Rms > Su7Cer280.Band75To220Rms * 1.4 &&
            Gt3Cold70.MaxSingleBinRatio < 0.06);
        TestTrue(FString::Printf(TEXT("T6b: Real GT3 thermal squeal window: Cold 70C (%.4f) > Hot 480C (%.4f), Overheat 720C rises (%.4f), SU7 Ceramic smooth (%.4f)"),
            Gt3Cold70.Band2800To7500Rms, Gt3Hot480.Band2800To7500Rms, Gt3Fade720.Band2800To7500Rms, Su7Cer280.Band2800To7500Rms),
            Gt3Cold70.Band2800To7500Rms > 0.015 &&
            Gt3Cold70.Band2800To7500Rms > Gt3Hot480.Band2800To7500Rms * 1.35 &&
            Gt3Fade720.Band2800To7500Rms > Gt3Hot480.Band2800To7500Rms * 1.25 &&
            Su7Cer280.Band2800To7500Rms < Gt3Cold70.Band2800To7500Rms * 0.25);
    }

    // ------------------------------------------------------------------
    // T7: Pillar 2 — Titanium Splitter / Skid-Block 1-12 ms Initial Slap Transient
    // ------------------------------------------------------------------
    {
        TourSound::FVoice V{float(Rate)};
        TourSound::FFrame F = MakeBaseFrame(260.f, TourSound::EVehicleProfile::GT3_V10);
        F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f;
        F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::ImpactsAndScrapes));
        F.Wheel.FloorBottomingForceN = 0.f;
        float Buf[Blk * 2];
        for (int32 B = 0; B < 10; ++B) V.Render(F, Buf, Blk);

        // Engage splitter bottoming! Capture first 16 ms (~1.5 blocks) vs steady-state (blocks 20..36)
        F.Wheel.FloorBottomingForceN = 4800.f;
        float InitialPeak = 0.f;
        for (int32 B = 0; B < 2; ++B)
        {
            V.Render(F, Buf, Blk);
            for (float X : Buf) InitialPeak = FMath::Max(InitialPeak, FMath::Abs(X));
        }
        for (int32 B = 2; B < 20; ++B) V.Render(F, Buf, Blk);
        double SteadySq = 0.; int32 SN = 0;
        for (int32 B = 0; B < 16; ++B)
        {
            V.Render(F, Buf, Blk);
            for (float X : Buf) { SteadySq += double(X) * X; ++SN; }
        }
        const double SteadyRms = FMath::Sqrt(SteadySq / double(FMath::Max(SN, 1)));
        const double SlapOverSteadyDb = ToDb(double(InitialPeak) / FMath::Max(SteadyRms, 1e-6));
        TestTrue(FString::Printf(TEXT("T7: Titanium splitter 1-12 ms initial slap peak (%.4f) exceeds steady scrape RMS (%.4f) by +%.1f dB (>= +4.0 dB)"),
            InitialPeak, SteadyRms, SlapOverSteadyDb),
            InitialPeak < 0.885f && SteadyRms > 0.015 && SlapOverSteadyDb >= 4.0);
    }

    // ------------------------------------------------------------------
    // T8: Pillar 2 — Torque-Proportional Driveline Lash, Half-Clutch Chatter & Hood Monocoque Resonance
    // ------------------------------------------------------------------
    {
        auto MeasureLashPeak = [&](int32 Gear, float PreDrv, float PostDrv) -> double
        {
            TourSound::FVoice V{float(Rate)};
            TourSound::FFrame F = MakeBaseFrame(130.f, TourSound::EVehicleProfile::GT3_V10);
            F.Engine = 1.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f; F.Hood = 1.f;
            F.Gear = Gear; F.Rpm = 6200.f; F.Throttle = 0.8f; F.EngineTorqueNorm = 0.8f;
            F.SignedDrivelineTorqueNorm = PreDrv; F.ClutchEngagement = 1.f;
            float BufA[Blk * 2], BufB[Blk * 2];
            for (int32 B = 0; B < 20; ++B) V.Render(F, BufA, Blk);

            // Fork baseline (no sign flip) vs lash flip on identical voice state
            TourSound::FVoice VNoFlip = V;
            TourSound::FFrame FFlip = F;
            FFlip.SignedDrivelineTorqueNorm = PostDrv;
            FFlip.Throttle = 0.f; FFlip.EngineTorqueNorm = 0.f;
            TourSound::FFrame FNoFlip = FFlip;
            FNoFlip.SignedDrivelineTorqueNorm = 0.02f; // avoids negative lash crossing

            double DiffSq = 0.; int32 DN = 0;
            for (int32 B = 0; B < 6; ++B)
            {
                V.Render(FFlip, BufA, Blk);
                VNoFlip.Render(FNoFlip, BufB, Blk);
                for (int32 I = 0; I < Blk * 2; ++I)
                {
                    const double D = double(BufA[I]) - double(BufB[I]);
                    DiffSq += D * D; ++DN;
                }
            }
            return FMath::Sqrt(DiffSq / double(FMath::Max(DN, 1)));
        };
        const double Lash2ndHard  = MeasureLashPeak(2, 0.94f, -0.68f);
        const double Lash6thLight = MeasureLashPeak(6, 0.18f, -0.12f);
        const double LashDiffDb = ToDb(Lash2ndHard / FMath::Max(Lash6thLight, 1e-6));
        TestTrue(FString::Printf(TEXT("T8a: 2nd-gear hard driveline lash (%.4f) > 6th-gear light lash (%.4f) by +%.1f dB (>= +6.0 dB)"),
            Lash2ndHard, Lash6thLight, LashDiffDb),
            LashDiffDb >= 6.0);

        // 8b) Half-clutch sintered carbon chatter (ClutchEngagement=0.42 vs 1.0)
        auto MeasureClutch = [&](float Clutch) -> FAudio12Metrics
        {
            TourSound::FFrame F = MakeBaseFrame(20.f, TourSound::EVehicleProfile::GT3_V10);
            F.Hood = 1.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f;
            F.Gear = 1; F.Rpm = 4600.f; F.Throttle = 0.65f; F.EngineTorqueNorm = 0.55f;
            F.SignedDrivelineTorqueNorm = 0.45f; F.ClutchEngagement = Clutch;
            return AnalyzeVoice(F, Rate, 40, 14);
        };
        const FAudio12Metrics ClutchLocked = MeasureClutch(1.0f);
        const FAudio12Metrics ClutchSlip   = MeasureClutch(0.42f);
        TestTrue(FString::Printf(TEXT("T8b: Half-clutch chatter adds 280-680 Hz carbon friction (slip=%.4f > locked=%.4f * 1.25)"),
            ClutchSlip.Band280To680Rms, ClutchLocked.Band280To680Rms),
            ClutchSlip.bFinite && ClutchSlip.Band280To680Rms > ClutchLocked.Band280To680Rms * 1.25 &&
            ClutchSlip.Band280To680Rms > 0.020 && ClutchSlip.Peak < 0.885f);

        // 8c) Hood 45-115 Hz carbon-monocoque resonance vs Chase
        TourSound::FFrame FChase = MakeBaseFrame(180.f, TourSound::EVehicleProfile::GT3_V10);
        FChase.Hood = 0.f; FChase.Tires = 0.f; FChase.Wind = 0.f; FChase.Brakes = 0.f; FChase.Ambience = 0.f;
        FChase.LsdLockTorqueNorm = 0.85f;
        TourSound::FFrame FHood = FChase;
        FHood.Hood = 1.f;
        const FAudio12Metrics MonoChase = AnalyzeVoice(FChase, Rate, 40, 14);
        const FAudio12Metrics MonoHood  = AnalyzeVoice(FHood,  Rate, 40, 14);
        TestTrue(FString::Printf(TEXT("T8c: Hood 45-115 Hz carbon monocoque chest resonance lifts over Chase (hood=%.4f > chase=%.4f)"),
            MonoHood.Band45To115Rms, MonoChase.Band45To115Rms),
            MonoHood.Band45To115Rms > MonoChase.Band45To115Rms * 1.15);
    }

    // ------------------------------------------------------------------
    // T9: Pillar 3 — 4-Layer Dynamic Aero Acoustics (Draft, Dirty Air, Yaw Shear, Perspective & Grid Floor)
    // ------------------------------------------------------------------
    {
        auto MakeAeroSolo = [&](float Kph, float Draft, float YawRad, float Hood)
        {
            TourSound::FFrame F = MakeBaseFrame(Kph, TourSound::EVehicleProfile::GT3_V10);
            F.Engine = 0.f; F.Tires = 0.f; F.Brakes = 0.f; F.Rivals = 0.f; F.Ambience = 0.f;
            F.AeroDraft = Draft; F.AeroYawRad = YawRad; F.Hood = Hood;
            F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::AeroWind));
            return F;
        };

        const FAudio12Metrics CleanM = AnalyzeVoice(MakeAeroSolo(275.f, 0.00f, 0.f, 0.f), Rate, 56, 18);
        const FAudio12Metrics DraftM = AnalyzeVoice(MakeAeroSolo(275.f, 0.88f, 0.f, 0.f), Rate, 56, 18);
        const double LaminarDropDb = ToDb(CleanM.Band1200To7500Rms / FMath::Max(DraftM.Band1200To7500Rms, 1e-6));
        const double BuffetLiftDb  = ToDb(DraftM.Band12To48Rms / FMath::Max(CleanM.Band12To48Rms, 1e-6));
        const double VortexLiftDb  = ToDb(DraftM.Band140To420Rms / FMath::Max(CleanM.Band140To420Rms, 1e-6));

        TestTrue(FString::Printf(TEXT("T9a: Slipstream drops clean >1.2 kHz laminar wind -%.1f dB (>= 3.5 dB) & lifts 12-48 Hz buffet +%.1f dB & 140-420 Hz vortex +%.1f dB (>= +8 dB)"),
            LaminarDropDb, BuffetLiftDb, VortexLiftDb),
            LaminarDropDb >= 3.5 && BuffetLiftDb >= 8.0 && VortexLiftDb >= 8.0);

        const FAudio12Metrics YawPosM = AnalyzeVoice(MakeAeroSolo(240.f, 0.f, +0.085f, 0.f), Rate, 48, 16);
        const FAudio12Metrics YawNegM = AnalyzeVoice(MakeAeroSolo(240.f, 0.f, -0.085f, 0.f), Rate, 48, 16);
        TestTrue(FString::Printf(TEXT("T9b: Crosswind yaw shear pans asymmetrically (+yaw R=%.4f>L=%.4f, -yaw L=%.4f>R=%.4f, 600-2400=%.4f)"),
            YawPosM.RmsR, YawPosM.RmsL, YawNegM.RmsL, YawNegM.RmsR, YawPosM.Band600To2400Rms),
            YawPosM.RmsR > YawPosM.RmsL * 1.25 && YawNegM.RmsL > YawNegM.RmsR * 1.25);

        const FAudio12Metrics AeroHoodM  = AnalyzeVoice(MakeAeroSolo(260.f, 0.f, 0.f, 1.f), Rate, 48, 16);
        const FAudio12Metrics AeroChaseM = AnalyzeVoice(MakeAeroSolo(260.f, 0.f, 0.f, 0.f), Rate, 48, 16);
        const double HoodHiShare  = AeroHoodM.Band3400To12000Rms / FMath::Max(AeroHoodM.Rms, 1e-6);
        const double ChaseHiShare = AeroChaseM.Band3400To12000Rms / FMath::Max(AeroChaseM.Rms, 1e-6);
        TestTrue(FString::Printf(TEXT("T9c: Hood enclosed wind boosts 110-380 Hz (%.4f > %.4f) & softens >3.4 kHz share (Hood=%.3f < Chase=%.3f)"),
            AeroHoodM.Band110To380Rms, AeroChaseM.Band110To380Rms, HoodHiShare, ChaseHiShare),
            AeroHoodM.Band110To380Rms > AeroChaseM.Band110To380Rms * 1.20 && HoodHiShare < ChaseHiShare * 0.85);

        // Layer D: Standstill -50 dBFS natural track air floor (strictly 0 when Wind == 0!)
        const FAudio12Metrics GridAirOn  = AnalyzeVoice(MakeAeroSolo(0.f, 0.f, 0.f, 0.f), Rate, 32, 10);
        TourSound::FFrame GridOffF = MakeAeroSolo(0.f, 0.f, 0.f, 0.f);
        GridOffF.ResetId = 1u;
        GridOffF.Wind = 0.f;
        const FAudio12Metrics GridAirOff = AnalyzeVoice(GridOffF, Rate, 32, 10);
        const double GridDb = ToDb(GridAirOn.Rms);
        TestTrue(FString::Printf(TEXT("T9d: Standstill track air floor %.1f dBFS in [-56..-44 dBFS] & exact 0 when Wind=0 (%.6f)"),
            GridDb, GridAirOff.Rms),
            GridDb >= -56.0 && GridDb <= -44.0 && GridAirOff.Rms < 1e-6);
    }

    // ------------------------------------------------------------------
    // T10: Pillar 4 — FEvAudioProfile SU7 EV Parity & NaN/Inf Resilience on All Audio 1.2 Fields
    // ------------------------------------------------------------------
    {
        TourSound::FFrame EvF = MakeBaseFrame(240.f, TourSound::EVehicleProfile::EV_SU7Ultra);
        EvF.MotorRpm = 20500.f; EvF.MotorLoad = 0.90f; EvF.Throttle = 0.95f;
        const FAudio12Metrics EvM = AnalyzeVoice(EvF, Rate, 40, 14);
        TestTrue(FString::Printf(TEXT("T10a: FEvAudioProfile SU7 Ultra EV renders cleanly (rms=%.4f, pk=%.4f < 0.885)"),
            EvM.Rms, EvM.Peak),
            EvM.bFinite && EvM.Rms > 0.04 && EvM.Peak < 0.885f);

        TourSound::FFrame NanF = MakeBaseFrame(220.f, TourSound::EVehicleProfile::GT3_V10);
        NanF.AeroDraft = NAN; NanF.AeroYawRad = INFINITY; NanF.AeroRideHeightFrontM = -INFINITY; NanF.LsdLockTorqueNorm = NAN;
        for (int32 I = 0; I < 4; ++I)
        {
            NanF.Wheel.BumpStopForceN[I] = NAN;
            NanF.Wheel.SuspVelMps[I] = INFINITY;
            NanF.Wheel.SuspTravelM[I] = -NAN;
        }
        const FAudio12Metrics NanM = AnalyzeVoice(NanF, Rate, 24, 6);
        TestTrue(TEXT("T10b: Non-finite Audio 1.2 telemetry never produces NaN/Inf audio"),
            NanM.bFinite && NanM.Peak < 0.885f);
    }

    // ------------------------------------------------------------------
    // T11: Zero-Cost Idle Bypass Verification (Defaults Produce 0 Contribution)
    // ------------------------------------------------------------------
    {
        TourSound::FFrame F = MakeBaseFrame(180.f, TourSound::EVehicleProfile::GT3_V10);
        F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f; F.Rivals = 0.f;
        F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::ImpactsAndScrapes));
        const FAudio12Metrics BypassM = AnalyzeVoice(F, Rate, 24, 8);
        TestTrue(FString::Printf(TEXT("T11: Idle packer/damper/floor branches bypass to exact 0.0 (rms=%.7f)"), BypassM.Rms),
            BypassM.bFinite && BypassM.Rms == 0.0);
    }

    // ------------------------------------------------------------------
    // T12: Full-Load Audio 1.2 Option C 8-Car Guardrail (< 0.45 ms / 512f, Peak < 0.885, |DC| < 0.002, Lim >= 0.78)
    // ------------------------------------------------------------------
    {
        TourSound::FVoice BenchV{float(Rate)};
        TourSound::FFrame BF = MakeBaseFrame(235.f, TourSound::EVehicleProfile::GT3_V10);
        BF.Rpm = 7950.f; BF.Gear = 5; BF.Throttle = 0.95f; BF.EngineTorqueNorm = 0.92f;
        BF.Hood = 0.f; BF.SpatialZone = TourSound::ESpatialZoneKind::ConcreteWall;
        BF.WallDistanceM = 2.4f; BF.WallPan = -0.8f; BF.WallMaxDistM = 10.f;
        BF.AeroDraft = 0.72f; BF.AeroYawRad = 0.055f; BF.LsdLockTorqueNorm = 0.65f;
        for (int32 I = 0; I < 4; ++I)
        {
            BF.Wheel.LoadN[I] = 4500.f;
            BF.Wheel.SlipAngleRad[I] = FMath::DegreesToRadians(0.95f * 7.5f);
            BF.Wheel.CombinedSlipNorm[I] = 0.95f;
            BF.Wheel.BumpStopForceN[I] = 4800.f;
            BF.Wheel.SuspVelMps[I] = 0.85f;
            BF.Wheel.BrakeFrictionTorqueNm[I] = (I < 2) ? 1400.f : 760.f;
            BF.Wheel.BrakePressureBar[I] = 36.f;
            BF.Wheel.BrakeDiscTempC[I] = 240.f;
        }
        BF.NumRivals = TourSound::MaxRivals;
        for (int32 R = 0; R < TourSound::MaxRivals; ++R)
        {
            BF.RivalSlots[R] = {};
            BF.RivalSlots[R].CarIndex = R + 1;
            BF.RivalSlots[R].Profile = (R == 3) ? TourSound::EVehicleProfile::EV_SU7Ultra : TourSound::EVehicleProfile::GT3_Flat6;
            BF.RivalSlots[R].DistanceM = 6.f + 7.f * float(R);
            BF.RivalSlots[R].Pan = (R % 2) ? 0.72f : -0.72f;
            BF.RivalSlots[R].FrontDot = 0.35f; BF.RivalSlots[R].ExhaustDot = 0.78f;
            BF.RivalSlots[R].SpeedKph = 238.f; BF.RivalSlots[R].Rpm = 7800.f; BF.RivalSlots[R].Gear = 5;
            BF.RivalSlots[R].Throttle = 0.94f; BF.RivalSlots[R].bPhysicsGearbox = true;
            BF.RivalSlots[R].MotorRpm = 18000.f; BF.RivalSlots[R].MotorLoad = 0.85f;
            BF.RivalSlots[R].TireScrub = 0.55f;
        }

        float Buf[Blk * 2];
        for (int32 B = 0; B < 24; ++B) BenchV.Render(BF, Buf, Blk);
        constexpr int32 BenchBlocks = 400;
        double TotalSec = 0.;
        float Peak = 0.f;
        float MinLim = 1.f;
        double DcSum = 0.;
        bool bFinite = true;
        for (int32 B = 0; B < BenchBlocks; ++B)
        {
            if (B % 80 == 0) { BF.BackfireEventId = uint32(B / 80 + 1); BF.BackfireIntensity = 0.85f; }
            const double T0 = FPlatformTime::Seconds();
            BenchV.Render(BF, Buf, Blk);
            TotalSec += FPlatformTime::Seconds() - T0;
            MinLim = FMath::Min(MinLim, BenchV.GetMasterLimiterGain());
            for (float X : Buf)
            {
                bFinite &= FMath::IsFinite(X);
                Peak = FMath::Max(Peak, FMath::Abs(X));
                DcSum += double(X);
            }
        }
        const double MeanMs = TotalSec * 1000.0 / double(BenchBlocks);
        const double Dc = FMath::Abs(DcSum / double(BenchBlocks * Blk * 2));
        TestTrue(FString::Printf(TEXT("T12: Full-load Audio 1.2 Option C 8-car DSP < 0.45 ms/512f (%.3f ms, pk=%.4f < 0.885, |dc|=%.6f < 0.002, minLim=%.3f >= 0.78)"),
            MeanMs, Peak, Dc, MinLim),
            bFinite && MeanMs < 0.45 && Peak < 0.885f && Dc < 0.002 && MinLim >= 0.78f);
        AddInfo(FString::Printf(TEXT("Audio 1.2 Option C Full-Load CPU: %.3f ms / 512 frames (pk=%.4f, |dc|=%.6f, minLim=%.3f, packNorm=%.3f)"),
            MeanMs, Peak, Dc, MinLim, BenchV.GetPackPowerNormGain()));
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio12AfterCaptureTest, "UnrealTour.Audio.Audio12AfterCapture",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio12AfterCaptureTest::RunTest(const FString&)
{
    TourAudio12TestDetail::RenderAllAuditionClips(*this, TEXT("_AFTER"));
    return true;
}
#endif
