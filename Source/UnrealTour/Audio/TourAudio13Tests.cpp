#include "TourSound.h"
#include "TourAudioPackProfile.h"
#include "TourAudioChassisProfile.h"
#include "TourAudioPowertrainProfile.h"
#include "TourAudioRainProfile.h"
#include "TourAudioImpactProfile.h"
#include "../Track/TourCircuitSurvey.h"
#include "../Track/CircuitLayout.h"
#include "../Track/SpaCircuitBuilder.h"
#include "../Track/SuzukaCircuitBuilder.h"
#include "../Track/MonzaCircuitBuilder.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/FileManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"
#include "Misc/Paths.h"

namespace TourAudio13TestDetail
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

static void RenderAllAuditionClips(FAutomationTestBase& Test, const TCHAR* Suffix)
{
    constexpr int32 Rate = 48000;
    constexpr int32 Block = 512;
    const FString ScratchParent = TEXT("C:/Users/suun/AppData/Roaming/orca/chat-scratch/842c5d966c8e8b331ba5cfd47e24daaf");
    const FString OutDir = IFileManager::Get().DirectoryExists(*ScratchParent)
        ? FPaths::Combine(ScratchParent, TEXT("audio13_audition"))
        : FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("AudioEvidence"), TEXT("Audio13_Audition"));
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

    // 01: 5-Car Straight-Cut Gearbox Whine 1->6 & Overrun Coast-Flank
    RenderClip(TEXT("01_5Car_StraightCut_Gearbox_Whine_1to6"), 8.0, [](TourSound::FFrame& F, double T)
    {
        static constexpr TourSound::EVehicleProfile Cars[5] = {
            TourSound::EVehicleProfile::GT3_V10,
            TourSound::EVehicleProfile::GT3_Flat6,
            TourSound::EVehicleProfile::GT3_V8_AMG,
            TourSound::EVehicleProfile::GT3_TurboI6_BmwM4,
            TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S
        };
        const int32 CarIdx = FMath::Clamp(int32(T / 1.6), 0, 4);
        const double LocalT = T - double(CarIdx) * 1.6;
        const bool bOverrun = (LocalT >= 1.15);
        const int32 Gear = bOverrun ? 4 : FMath::Clamp(1 + int32(LocalT / 0.22), 1, 6);
        const float Frac = float(FMath::Fmod(LocalT, 0.22) / 0.22);
        const float Kph = bOverrun ? FMath::Lerp(235.f, 165.f, float((LocalT - 1.15) / 0.45))
                                   : FMath::Lerp(68.f, 268.f, float(LocalT / 1.15));
        F = MakeBaseFrame(Kph, Cars[CarIdx]);
        F.ResetId = uint32(CarIdx + 1);
        F.Hood = 1.f;
        F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f;
        F.Gear = Gear;
        const float MaxRpm = (Cars[CarIdx] == TourSound::EVehicleProfile::GT3_Flat6) ? 8900.f
            : ((Cars[CarIdx] == TourSound::EVehicleProfile::GT3_V8_AMG) ? 7200.f
            : ((Cars[CarIdx] == TourSound::EVehicleProfile::GT3_TurboI6_BmwM4) ? 7000.f : 8100.f));
        F.Rpm = bOverrun ? (MaxRpm * FMath::Lerp(0.82f, 0.62f, float((LocalT - 1.15) / 0.45)))
                         : FMath::Lerp(MaxRpm * 0.64f, MaxRpm * 0.96f, Frac);
        F.Throttle = bOverrun ? 0.f : 0.95f;
        F.EngineThrottleActual = F.Throttle;
        F.EngineTorqueNorm = bOverrun ? 0.f : 0.92f;
        F.SignedDrivelineTorqueNorm = bOverrun ? -0.52f : 0.88f;
        F.DrivelineTwistVelRadS = bOverrun ? (-0.95f * FMath::Sin(float(LocalT * 96.0))) : (0.55f * FMath::Sin(float(LocalT * 92.0)));
    });

    // 02: Physics 1.4 Elastic Driveline Zener ODE (Kerb Landing + Shift Engage + TC Recovery)
    RenderClip(TEXT("02_Physics14_ElasticDriveline_KerbAndShift"), 7.0, [](TourSound::FFrame& F, double T)
    {
        const bool bCarbonMono = (T >= 3.5);
        F = MakeBaseFrame(165.f + 12.f * float(T),
            bCarbonMono ? TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S : TourSound::EVehicleProfile::GT3_V8_AMG);
        F.ResetId = bCarbonMono ? 2u : 1u;
        F.Hood = 1.f;
        F.Tires = 0.25f; F.Wind = 0.25f; F.Brakes = 0.f; F.Ambience = 0.2f;
        F.ChassisStiffnessNorm = bCarbonMono ? (45000.f / 35000.f) : (31000.f / 35000.f);
        const double LocalT = bCarbonMono ? (T - 3.5) : T;
        F.Gear = (LocalT < 1.6) ? 2 : ((LocalT < 2.6) ? 3 : 4);
        const bool bShiftCut = (LocalT >= 1.54 && LocalT < 1.60) || (LocalT >= 2.54 && LocalT < 2.60);
        F.Rpm = 5600.f + 1600.f * float(FMath::Fmod(LocalT, 1.1));
        F.Throttle = bShiftCut ? 0.f : 0.95f;
        F.EngineThrottleActual = F.Throttle;
        F.EngineTorqueNorm = bShiftCut ? 0.f : 0.90f;
        F.SignedDrivelineTorqueNorm = bShiftCut ? 0.f : 0.86f;
        F.PhysicsShiftCut = bShiftCut ? 1.f : 0.f;
        F.ShiftPhase = bShiftCut ? uint8(TourSound::EShiftPhase::UpshiftCut) : uint8(TourSound::EShiftPhase::None);
        F.ShiftEventCounter = (LocalT >= 2.60) ? 2u : ((LocalT >= 1.60) ? 1u : 0u);

        // Simulate realistic Physics 1.4 15.2 Hz Zener damped half-shaft twist velocity on kerb landing (0.6s) & shift engagement (1.6s, 2.6s)
        float TwistRad = 0.018f;
        float TwistVel = 0.f;
        const double Events[3] = {0.60, 1.60, 2.60};
        for (double EvT : Events)
        {
            if (LocalT >= EvT && LocalT < EvT + 0.35)
            {
                const float DtEv = float(LocalT - EvT);
                const float Env = FMath::Exp(-18.5f * DtEv);
                const float Omega = 2.f * UE_PI * 15.4f;
                TwistRad += 0.045f * Env * FMath::Sin(Omega * DtEv);
                TwistVel += 3.8f * Env * FMath::Cos(Omega * DtEv);
            }
        }
        F.DrivelineTwistRad = TwistRad;
        F.DrivelineTwistVelRadS = TwistVel;
        if (LocalT >= 0.55 && LocalT < 0.72)
        {
            for (int32 W = 0; W < 4; ++W) F.Wheel.KerbFraction[W] = 0.85f;
        }
    });

    // 03: Throttle-Snap Induction Burst & Auto-Blip across all 5 GT3s
    RenderClip(TEXT("03_ThrottleSnap_Induction_And_AutoBlip_5Cars"), 8.0, [](TourSound::FFrame& F, double T)
    {
        static constexpr TourSound::EVehicleProfile Cars[5] = {
            TourSound::EVehicleProfile::GT3_V8_AMG,
            TourSound::EVehicleProfile::GT3_V10,
            TourSound::EVehicleProfile::GT3_Flat6,
            TourSound::EVehicleProfile::GT3_TurboI6_BmwM4,
            TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S
        };
        const int32 CarIdx = FMath::Clamp(int32(T / 1.6), 0, 4);
        const double LocalT = T - double(CarIdx) * 1.6;
        F = MakeBaseFrame(145.f, Cars[CarIdx]);
        F.ResetId = uint32(CarIdx + 1);
        F.Hood = 1.f;
        F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.1f;
        // Repeated sharp throttle snaps + downshift auto-blip
        const bool bSnap1 = (LocalT >= 0.30 && LocalT < 0.65);
        const bool bBlip  = (LocalT >= 0.95 && LocalT < 1.12);
        const bool bSnap2 = (LocalT >= 1.25 && LocalT < 1.50);
        const float Thr = (bSnap1 || bSnap2) ? 0.98f : (bBlip ? 0.82f : 0.04f);
        F.Gear = (LocalT < 0.95) ? 4 : 3;
        F.Rpm = bBlip ? 6950.f : ((bSnap1 || bSnap2) ? 6200.f : 4800.f);
        F.Throttle = Thr;
        F.EngineThrottleActual = Thr;
        F.EngineTorqueNorm = (bSnap1 || bSnap2) ? 0.92f : (bBlip ? 0.65f : 0.0f);
        F.SignedDrivelineTorqueNorm = (bSnap1 || bSnap2) ? 0.88f : (bBlip ? 0.05f : -0.45f);
        F.PhysicsBlip = bBlip ? 0.90f : 0.f;
        F.ShiftPhase = bBlip ? uint8(TourSound::EShiftPhase::DownshiftBlip) : uint8(TourSound::EShiftPhase::None);
        F.TurboBoost = (Cars[CarIdx] == TourSound::EVehicleProfile::GT3_TurboI6_BmwM4 || Cars[CarIdx] == TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S)
            ? ((bSnap1 || bSnap2) ? 0.88f : 0.25f) : 0.f;
    });

    // 04: Thermal Overrun Cold (Heat=0.15) vs Hot (Heat=0.92) Crackle (AMG / 992 / V10)
    RenderClip(TEXT("04_ThermalOverrun_ColdVsHot_Crackle_AMG_992_V10"), 8.0, [](TourSound::FFrame& F, double T)
    {
        static constexpr TourSound::EVehicleProfile Cars[3] = {
            TourSound::EVehicleProfile::GT3_V8_AMG,
            TourSound::EVehicleProfile::GT3_Flat6,
            TourSound::EVehicleProfile::GT3_V10
        };
        const int32 CarIdx = FMath::Clamp(int32(T / 2.666), 0, 2);
        const double LocalT = T - double(CarIdx) * 2.666;
        const bool bHot = (LocalT >= 1.333);
        const double SegT = bHot ? (LocalT - 1.333) : LocalT;
        const bool bOnGas = (SegT < 0.28);
        F = MakeBaseFrame(185.f - 30.f * float(SegT), Cars[CarIdx]);
        F.ResetId = uint32(CarIdx * 2 + (bHot ? 2 : 1));
        F.Hood = 0.f;
        F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.15f;
        F.Gear = 3;
        F.Rpm = bOnGas ? 6900.f : FMath::Lerp(6800.f, 4100.f, FMath::Clamp(float((SegT - 0.28) / 1.05), 0.f, 1.f));
        F.Throttle = bOnGas ? 0.95f : 0.f;
        F.EngineThrottleActual = F.Throttle;
        F.EngineTorqueNorm = bOnGas ? 0.90f : 0.f;
        F.SignedDrivelineTorqueNorm = bOnGas ? 0.88f : -0.68f;
        F.ExhaustHeat = bHot ? 0.92f : 0.15f;
    });

    // 05: 8-Car Pack Hero Natural Formants + Close Gearbox/Overrun + Tier-2 Mid-Field Timbre Separation
    RenderClip(TEXT("05_8CarPack_HeroAndTier2_TimbreSeparation"), 8.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseFrame(215.f, TourSound::EVehicleProfile::GT3_V10);
        F.Engine = 0.42f; F.Tires = 0.20f; F.Wind = 0.20f; F.Brakes = 0.f; F.Ambience = 0.65f;
        F.Rpm = 6800.f; F.Gear = 5;
        static constexpr TourSound::EVehicleProfile Pack[7] = {
            TourSound::EVehicleProfile::GT3_V8_AMG,
            TourSound::EVehicleProfile::GT3_Flat6,
            TourSound::EVehicleProfile::GT3_TurboI6_BmwM4,
            TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S,
            TourSound::EVehicleProfile::GT3_V8_AMG,
            TourSound::EVehicleProfile::GT3_Flat6,
            TourSound::EVehicleProfile::GT3_V10
        };
        F.NumRivals = 7;
        for (int32 R = 0; R < 7; ++R)
        {
            TourSound::FRivalFrame& RF = F.RivalSlots[R];
            RF = {};
            RF.CarIndex = 50 + R;
            RF.Profile = Pack[R];
            // First 4s highlight Hero close battle (<14 m) with lift-off overrun; last 4s pull Tier-2 cars closer
            const bool bHighlightTier2 = (T >= 4.0);
            RF.DistanceM = (R < 4)
                ? (bHighlightTier2 ? (45.f + 10.f * float(R)) : (5.5f + 2.8f * float(R)))
                : (bHighlightTier2 ? (12.f + 4.f * float(R - 4)) : (24.f + 6.f * float(R - 4)));
            RF.Pan = -0.80f + 0.27f * float(R);
            RF.FrontDot = 0.45f;
            RF.ExhaustDot = (R % 2 == 0) ? 0.85f : -0.35f;
            RF.SpeedKph = 218.f;
            const bool bHeroLift = (!bHighlightTier2 && R < 4 && T >= 2.1 && T < 3.4);
            RF.Rpm = bHeroLift ? 6200.f : (6400.f + 350.f * float(R % 4));
            RF.RedlineRpm = 8600.f;
            RF.Gear = 5;
            RF.Throttle = bHeroLift ? 0.02f : 0.94f;
            RF.EngineTorqueNorm = bHeroLift ? 0.f : 0.90f;
            RF.bPhysicsGearbox = true;
            RF.TurboBoost = (Pack[R] == TourSound::EVehicleProfile::GT3_TurboI6_BmwM4 || Pack[R] == TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S)
                ? (bHeroLift ? 0.15f : 0.90f) : 0.f;
        }
    });

    // 06: 4-Circuit Spatial Zones (Spa ForestCorridor -> Eau Rouge Far Valley -> Silverstone Grandstand/PitWall -> Suzuka Underpass)
    RenderClip(TEXT("06_4Circuit_SpatialZones_PitWall_Grandstand_Forest"), 8.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseFrame(238.f, TourSound::EVehicleProfile::GT3_Flat6);
        F.Rpm = 7950.f; F.Gear = 5; F.Throttle = 0.96f;
        F.Tires = 0.25f; F.Wind = 0.20f; F.Brakes = 0.f; F.Ambience = 1.0f;
        F.Hood = 0.f;
        if (T < 2.0)
        {
            F.SpatialZone = TourSound::ESpatialZoneKind::ForestCorridor;
            F.Far = 0.35f; F.WallDistanceM = 14.f; F.UnderpassReverbBoost = 0.08f;
        }
        else if (T < 4.0)
        {
            F.SpatialZone = TourSound::ESpatialZoneKind::Open;
            F.Far = 1.0f; F.WallDistanceM = 28.f; F.UnderpassReverbBoost = 0.04f;
        }
        else if (T < 6.0)
        {
            F.SpatialZone = TourSound::ESpatialZoneKind::Grandstand;
            F.Far = 0.20f; F.WallDistanceM = 3.2f; F.WallPan = 0.85f; F.WallMaxDistM = 10.f; F.UnderpassReverbBoost = 0.14f;
        }
        else
        {
            F.SpatialZone = TourSound::ESpatialZoneKind::UnderpassBridge;
            F.Far = 0.f; F.WallDistanceM = 2.0f; F.WallPan = 0.f; F.WallMaxDistM = 12.f; F.UnderpassReverbBoost = 0.25f;
        }
    });

    // 07: Rain v2.1 Windshield Normal-Velocity Impact Law (0 -> 250 km/h Hood)
    RenderClip(TEXT("07_RainV21_WindshieldSpeed_0to250kph_Hood"), 8.0, [](TourSound::FFrame& F, double T)
    {
        const float Kph = FMath::Lerp(0.f, 250.f, FMath::Clamp(float(T / 7.5), 0.f, 1.f));
        F = MakeBaseFrame(Kph, TourSound::EVehicleProfile::GT3_V10);
        F.Engine = 0.18f; F.Tires = 0.15f; F.Wind = 0.20f; F.Brakes = 0.f; F.Ambience = 1.0f;
        F.Hood = 1.f;
        F.Rpm = 1400.f + Kph * 24.f;
        F.RainIntensity = 0.92f;
        F.TrackWetnessGlobal = 0.90f;
        F.RainWindSpeedMps = 11.f;
        F.WindGustAlpha = 0.35f + 0.35f * FMath::Sin(float(T * 1.4));
    });

    // 08: Rain v2.1 Wheel-Arch Carbon Water Drum & DraftSpray Slipstream -> Pull-Out
    RenderClip(TEXT("08_RainV21_WheelArch_WaterDrum_And_DraftSpray"), 7.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseFrame(220.f, TourSound::EVehicleProfile::GT3_V10);
        F.Engine = 0.22f; F.Tires = 1.0f; F.Wind = 0.55f; F.Brakes = 0.f; F.Ambience = 1.0f;
        F.Hood = 1.f;
        F.Rpm = 6800.f; F.Gear = 5;
        F.RainIntensity = 0.85f;
        F.TrackWetnessGlobal = 0.95f;
        F.RainWindSpeedMps = 12.f;
        F.bPerWheelWetnessAuthoritative = 1u;
        const bool bInDraft = (T < 3.4);
        F.AeroDraft = bInDraft ? 0.82f : 0.05f;
        F.DraftSprayExposure = bInDraft ? 0.90f : 0.05f;
        F.WindGustAlpha = bInDraft ? 0.75f : 0.20f;
        const bool bInPuddle = (T >= 4.2 && T < 5.9);
        for (int32 W = 0; W < 4; ++W)
        {
            F.Wheel.SurfaceKind[W] = 1;
            F.Wheel.WheelWetness[W] = 0.92f;
            F.Wheel.WheelWaterDepthMm[W] = bInPuddle ? ((W & 1) ? 5.2f : 3.8f) : 0.6f;
            F.Wheel.WheelAquaplaneRatio[W] = bInPuddle ? 0.32f : 0.02f;
        }
    });

    // 09: Rain v2.1 Underpass Instant Shelter + Portal Bleed + Exit Burst + Thunder Reverb
    {
        uint32 ThSeq = 0u;
        RenderClip(TEXT("09_RainV21_Underpass_InstantShelter_And_ThunderReverb"), 8.0, [&](TourSound::FFrame& F, double T)
        {
            F = MakeBaseFrame(238.f, TourSound::EVehicleProfile::GT3_V10);
            F.Engine = 0.22f; F.Tires = 0.35f; F.Wind = 0.20f; F.Brakes = 0.f; F.Ambience = 1.0f;
            F.Hood = 1.f;
            F.Rpm = 7200.f; F.Gear = 5;
            F.RainIntensity = 0.96f;
            F.TrackWetnessGlobal = 0.88f;
            F.RainWindSpeedMps = 13.f;
            const bool bUnderBridge = (T >= 2.2 && T < 4.6);
            F.EgoRainOcclusion = bUnderBridge ? 1.f : 0.f;
            F.ListenerRainOcclusion = bUnderBridge ? 1.f : 0.f;
            F.SpatialZone = bUnderBridge ? TourSound::ESpatialZoneKind::UnderpassBridge : TourSound::ESpatialZoneKind::ForestCorridor;
            F.UnderpassReverbBoost = bUnderBridge ? 0.25f : 0.08f;
            if (T >= 0.8 && T < 0.95 && ThSeq < 1u)
            {
                ThSeq = 1u;
                F.ThunderEventId = 1u; F.ThunderIntensity = 0.88f; F.ThunderPan = -0.55f;
            }
            else if (T >= 3.2 && T < 3.35 && ThSeq < 2u)
            {
                ThSeq = 2u;
                F.ThunderEventId = 2u; F.ThunderIntensity = 0.85f; F.ThunderPan = 0.45f;
            }
            else
            {
                F.ThunderEventId = ThSeq;
            }
        });
    }

    // 10: Full-Load 8-Car Wet Spa CPU & Limiter Guardrail
    {
        uint32 BfSeq = 0u;
        RenderClip(TEXT("10_FullLoad_8Car_WetSpa_CpuAndLimiterGuardrail"), 8.0, [&](TourSound::FFrame& F, double T)
        {
            F = MakeBaseFrame(232.f, TourSound::EVehicleProfile::GT3_V10);
            F.Hood = (T >= 4.0) ? 1.f : 0.f;
            F.Rpm = 7850.f; F.Gear = 5; F.Throttle = 0.95f;
            F.RainIntensity = 0.88f; F.TrackWetnessGlobal = 0.90f; F.RainWindSpeedMps = 11.5f;
            F.DraftSprayExposure = 0.65f; F.WindGustAlpha = 0.55f;
            F.ExhaustHeat = 0.86f; F.ChassisStiffnessNorm = 30000.f / 35000.f;
            F.DrivelineTwistVelRadS = 0.65f * FMath::Sin(float(T * 95.0));
            F.SpatialZone = (T < 4.0) ? TourSound::ESpatialZoneKind::ForestCorridor : TourSound::ESpatialZoneKind::ConcreteWall;
            F.WallDistanceM = (T < 4.0) ? 12.f : 2.6f; F.WallPan = -0.82f; F.WallMaxDistM = 10.f;
            F.AeroDraft = 0.68f; F.AeroYawRad = 0.045f; F.LsdLockTorqueNorm = 0.60f;
            F.bPerWheelWetnessAuthoritative = 1u;
            for (int32 I = 0; I < 4; ++I)
            {
                F.Wheel.SurfaceKind[I] = 1;
                F.Wheel.WheelWetness[I] = 0.90f;
                F.Wheel.WheelWaterDepthMm[I] = 3.2f;
                F.Wheel.LoadN[I] = 4400.f;
                F.Wheel.SlipAngleRad[I] = FMath::DegreesToRadians(0.85f * 7.5f);
                F.Wheel.CombinedSlipNorm[I] = 0.85f;
                F.Wheel.BumpStopForceN[I] = 3600.f;
                F.Wheel.SuspVelMps[I] = 0.72f;
            }
            if (int32(T / 1.5) > int32(BfSeq)) { BfSeq = uint32(T / 1.5); }
            F.BackfireEventId = BfSeq; F.BackfireIntensity = 0.82f;

            static constexpr TourSound::EVehicleProfile Pack[7] = {
                TourSound::EVehicleProfile::GT3_Flat6,
                TourSound::EVehicleProfile::GT3_V8_AMG,
                TourSound::EVehicleProfile::GT3_TurboI6_BmwM4,
                TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S,
                TourSound::EVehicleProfile::GT3_V8_AMG,
                TourSound::EVehicleProfile::GT3_Flat6,
                TourSound::EVehicleProfile::EV_SU7Ultra
            };
            F.NumRivals = TourSound::MaxRivals;
            for (int32 R = 0; R < TourSound::MaxRivals; ++R)
            {
                TourSound::FRivalFrame& RF = F.RivalSlots[R];
                RF = {};
                RF.CarIndex = 80 + R; RF.Profile = Pack[R];
                RF.DistanceM = 6.5f + 5.5f * float(R);
                RF.Pan = (R % 2) ? 0.68f : -0.68f;
                RF.FrontDot = 0.42f; RF.ExhaustDot = 0.78f;
                RF.SpeedKph = 234.f; RF.Rpm = 7650.f; RF.Gear = 5;
                RF.Throttle = 0.94f; RF.bPhysicsGearbox = TourSound::IsGt3IceProfile(Pack[R]);
                RF.MotorRpm = 18500.f; RF.MotorLoad = 0.85f;
                RF.TireScrub = 0.45f; RF.WetSpray = 0.82f; RF.PuddleDepthMm = 2.4f;
            }
        });
    }
}
struct FAudio13Metrics
{
    double Rms = 0.0;
    double RmsL = 0.0;
    double RmsR = 0.0;
    double CentroidHz = 0.0;
    double MaxSingleBinRatio = 0.0;
    double Top3BinRatio = 0.0;
    double Band160To950Rms = 0.0;
    double Band200To1200Rms = 0.0;
    double Band1200To5500Rms = 0.0;
    double Band2000To12000Share = 0.0;
    double Band2800To12000Share = 0.0;
    double DcAbs = 0.0;
    float Peak = 0.f;
    bool bFinite = true;
};

static double ToDb(double Linear)
{
    return 20.0 * FMath::LogX(10.0, FMath::Max(Linear, 1e-12));
}

static FAudio13Metrics AnalyzeBuffer(const TArray<float>& StereoInterleaved, int32 Rate = 48000)
{
    FAudio13Metrics M;
    const int32 Frames = StereoInterleaved.Num() / 2;
    if (Frames <= 0) return M;

    TArray<float> Mono;
    Mono.SetNumUninitialized(Frames);
    double SumL = 0.0, SumR = 0.0, DcSum = 0.0;
    for (int32 I = 0; I < Frames; ++I)
    {
        const float L = StereoInterleaved[I * 2];
        const float R = StereoInterleaved[I * 2 + 1];
        M.bFinite &= FMath::IsFinite(L) && FMath::IsFinite(R);
        M.Peak = FMath::Max(M.Peak, FMath::Max(FMath::Abs(L), FMath::Abs(R)));
        SumL += double(L) * L;
        SumR += double(R) * R;
        DcSum += double(L) + double(R);
        Mono[I] = 0.5f * (L + R);
    }
    M.RmsL = FMath::Sqrt(SumL / double(Frames));
    M.RmsR = FMath::Sqrt(SumR / double(Frames));
    M.Rms = FMath::Sqrt((SumL + SumR) / (2.0 * double(Frames)));
    M.DcAbs = FMath::Abs(DcSum / (2.0 * double(Frames)));

    int32 N = 4096;
    while (N > Frames && N > 256) N >>= 1;
    const int32 NumWin = FMath::Max(1, Frames / N);

    TArray<double> AvgPwr; AvgPwr.SetNumZeroed(N / 2 + 1);
    TArray<double> Re; Re.SetNumZeroed(N);
    TArray<double> Im; Im.SetNumZeroed(N);

    double WinSqSum = 0.0;
    for (int32 I = 0; I < N; ++I)
    {
        const double W = 0.5 * (1.0 - FMath::Cos(2.0 * UE_DOUBLE_PI * double(I) / double(N - 1)));
        WinSqSum += W * W;
    }
    const double NormScale = 2.0 / (double(N) * FMath::Max(WinSqSum, 1.0));

    for (int32 WIdx = 0; WIdx < NumWin; ++WIdx)
    {
        const int32 Base = WIdx * N;
        for (int32 I = 0; I < N; ++I)
        {
            const double W = 0.5 * (1.0 - FMath::Cos(2.0 * UE_DOUBLE_PI * double(I) / double(N - 1)));
            Re[I] = double((Base + I < Frames) ? Mono[Base + I] : 0.f) * W;
            Im[I] = 0.0;
        }
        for (int32 I = 1, J = 0; I < N; ++I)
        {
            int32 Bit = N >> 1;
            for (; J & Bit; Bit >>= 1) J ^= Bit;
            J ^= Bit;
            if (I < J) { Swap(Re[I], Re[J]); Swap(Im[I], Im[J]); }
        }
        for (int32 Step = 2; Step <= N; Step <<= 1)
        {
            const double Ang = -2.0 * UE_DOUBLE_PI / double(Step);
            const double WLenR = FMath::Cos(Ang), WLenI = FMath::Sin(Ang);
            for (int32 I = 0; I < N; I += Step)
            {
                double WR = 1.0, WI = 0.0;
                const int32 Half = Step >> 1;
                for (int32 J = 0; J < Half; ++J)
                {
                    const int32 U = I + J;
                    const int32 V = U + Half;
                    const double TR = Re[V] * WR - Im[V] * WI;
                    const double TI = Re[V] * WI + Im[V] * WR;
                    Re[V] = Re[U] - TR;
                    Im[V] = Im[U] - TI;
                    Re[U] += TR;
                    Im[U] += TI;
                    const double NextR = WR * WLenR - WI * WLenI;
                    WI = WR * WLenI + WI * WLenR;
                    WR = NextR;
                }
            }
        }
        for (int32 K = 1; K < N / 2; ++K)
        {
            AvgPwr[K] += (Re[K] * Re[K] + Im[K] * Im[K]) * NormScale;
        }
    }

    double TotalPwr = 0.0, FreqNum = 0.0;
    double Top3[3] = {0.0, 0.0, 0.0};
    double P160_950 = 0.0, P200_1200 = 0.0, P1200_5500 = 0.0, P2000_12000 = 0.0, P2800_12000 = 0.0;
    const double BinHz = double(Rate) / double(N);
    for (int32 K = 1; K < N / 2; ++K)
    {
        const double P = AvgPwr[K] / double(NumWin);
        const double Hz = double(K) * BinHz;
        TotalPwr += P;
        FreqNum += P * Hz;
        if (P > Top3[2])
        {
            if (P > Top3[0]) { Top3[2] = Top3[1]; Top3[1] = Top3[0]; Top3[0] = P; }
            else if (P > Top3[1]) { Top3[2] = Top3[1]; Top3[1] = P; }
            else { Top3[2] = P; }
        }
        if (Hz >= 160.0 && Hz <= 950.0)     P160_950    += P;
        if (Hz >= 200.0 && Hz <= 1200.0)    P200_1200   += P;
        if (Hz >= 1200.0 && Hz <= 5500.0)   P1200_5500  += P;
        if (Hz >= 2000.0 && Hz <= 12000.0)  P2000_12000 += P;
        if (Hz >= 2800.0 && Hz <= 12000.0)  P2800_12000 += P;
    }

    M.CentroidHz           = (TotalPwr > 1e-18) ? (FreqNum / TotalPwr) : 0.0;
    M.MaxSingleBinRatio    = (TotalPwr > 1e-18) ? (Top3[0] / TotalPwr) : 0.0;
    M.Top3BinRatio         = (TotalPwr > 1e-18) ? ((Top3[0] + Top3[1] + Top3[2]) / TotalPwr) : 0.0;
    M.Band160To950Rms      = FMath::Sqrt(P160_950);
    M.Band200To1200Rms     = FMath::Sqrt(P200_1200);
    M.Band1200To5500Rms    = FMath::Sqrt(P1200_5500);
    M.Band2000To12000Share = (TotalPwr > 1e-18) ? (P2000_12000 / TotalPwr) : 0.0;
    M.Band2800To12000Share = (TotalPwr > 1e-18) ? (P2800_12000 / TotalPwr) : 0.0;
    return M;
}

static FAudio13Metrics AnalyzeSampleAsset(const TourSound::FSample& S)
{
    TArray<float> Interleaved;
    Interleaved.SetNumUninitialized(S.NumFrames * 2);
    for (int32 I = 0; I < S.NumFrames; ++I)
    {
        Interleaved[I * 2] = S.Left[I];
        Interleaved[I * 2 + 1] = S.Right[I];
    }
    return AnalyzeBuffer(Interleaved, S.SampleRate);
}

static FAudio13Metrics AnalyzeVoice(const TourSound::FFrame& F, int32 Rate = 48000, int32 MeasBlocks = 40, int32 WarmBlocks = 16)
{
    constexpr int32 Blk = 512;
    TourSound::FVoice V{float(Rate)};
    float Tmp[Blk * 2];
    for (int32 B = 0; B < WarmBlocks; ++B) V.Render(F, Tmp, Blk);
    TArray<float> Out;
    Out.SetNumUninitialized(MeasBlocks * Blk * 2);
    for (int32 B = 0; B < MeasBlocks; ++B) V.Render(F, Out.GetData() + B * Blk * 2, Blk);
    return AnalyzeBuffer(Out, Rate);
}
} // namespace TourAudio13TestDetail

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio13OptionCTest, "UnrealTour.Audio.Audio13",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio13OptionCTest::RunTest(const FString&)
{
    using namespace TourAudio13TestDetail;
    constexpr int32 Rate = 48000;
    constexpr int32 Blk = 512;

    static_assert(std::is_trivially_copyable_v<TourSound::FFrame>, "FFrame must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FWheelTelemetry>, "FWheelTelemetry must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FRivalFrame>, "FRivalFrame must remain lock-free POD");

    // ------------------------------------------------------------------
    // T1: Rebuilt Powertrain WAV Spectral Contracts & ExpectedCount=156
    // ------------------------------------------------------------------
    {
        const TSharedRef<const TourSound::FSampleBank, ESPMode::ThreadSafe> Bank = TourSound::FSampleBank::Get();
        TestTrue(FString::Printf(TEXT("T1a: SampleBank complete (%d/%d == 156)"), Bank->LoadedCount, Bank->ExpectedCount),
            Bank->IsComplete() && Bank->ExpectedCount == 156);

        const TourSound::FSample* GbWavs[5] = {
            &Bank->Gt3Gearbox, &Bank->Gt3Flat6Gearbox, &Bank->Gt3V8AmgGearbox,
            &Bank->Gt3TurboI6Gearbox, &Bank->Gt3TurboV8Gearbox
        };
        for (int32 K = 0; K < 5; ++K)
        {
            const FAudio13Metrics M = AnalyzeSampleAsset(*GbWavs[K]);
            TestTrue(FString::Printf(TEXT("T1b: Gearbox[%d] non-sine spectral purity (maxBin=%.4f < 0.09, top3=%.4f < 0.24)"),
                K, M.MaxSingleBinRatio, M.Top3BinRatio),
                M.bFinite && M.MaxSingleBinRatio < 0.09 && M.Top3BinRatio < 0.24);
        }

        const FAudio13Metrics V10On2800 = AnalyzeSampleAsset(Bank->Gt3On[1]);
        TestTrue(FString::Printf(TEXT("T1c: gt3_v10_on_2800 single-bin peak reduced (maxBin=%.4f < 0.15)"), V10On2800.MaxSingleBinRatio),
            V10On2800.MaxSingleBinRatio < 0.15);

        const FAudio13Metrics AmgInHi = AnalyzeSampleAsset(Bank->Gt3V8AmgIntake[2]);
        TestTrue(FString::Printf(TEXT("T1d: AMG intake 6800 >2 kHz restored (share=%.1f%% >= 5.0%%)"), AmgInHi.Band2000To12000Share * 100.0),
            AmgInHi.Band2000To12000Share >= 0.05);

        const FAudio13Metrics M4Spool = AnalyzeSampleAsset(Bank->Gt3TurboI6TurboSpool);
        const FAudio13Metrics MacSpool = AnalyzeSampleAsset(Bank->Gt3TurboV8TurboSpool);
        TestTrue(FString::Printf(TEXT("T1e: Turbo spools non-sine (M4 maxBin=%.4f, 720S maxBin=%.4f < 0.07)"),
            M4Spool.MaxSingleBinRatio, MacSpool.MaxSingleBinRatio),
            M4Spool.MaxSingleBinRatio < 0.07 && MacSpool.MaxSingleBinRatio < 0.07);
    }

    // ------------------------------------------------------------------
    // T2: Pillar 1 — Physics 1.4 Zener Elastic Driveline ODE & Chassis Stiffness Monocoque Mode
    // ------------------------------------------------------------------
    {
        TourSound::FVoice V{float(Rate)};
        TourSound::FFrame F = MakeBaseFrame(160.f, TourSound::EVehicleProfile::GT3_V10);
        F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f; F.Hood = 1.f;
        float Buf[Blk * 2];
        for (int32 B = 0; B < 12; ++B) V.Render(F, Buf, Blk);
        const float IdleRebound = V.GetReboundEnv();

        // Inject Physics 1.4 Zener twist velocity (e.g., kerb landing without any gear shift!)
        F.DrivelineTwistRad = 0.042f;
        F.DrivelineTwistVelRadS = 3.2f;
        V.Render(F, Buf, Blk);
        const float ActiveRebound = V.GetReboundEnv();
        TestTrue(FString::Printf(TEXT("T2a: Live Zener DrivelineTwistVelRadS excites ReboundEnv (idle=%.4f -> active=%.4f > 0.45)"),
            IdleRebound, ActiveRebound),
            IdleRebound < 0.05f && ActiveRebound > 0.45f);

        TourSound::FVoice VAmg{float(Rate)};
        TourSound::FFrame FAmg = MakeBaseFrame(180.f, TourSound::EVehicleProfile::GT3_V8_AMG);
        FAmg.ChassisStiffnessNorm = 31000.f / 35000.f;
        VAmg.Render(FAmg, Buf, Blk);

        TourSound::FVoice VMac{float(Rate)};
        TourSound::FFrame FMac = MakeBaseFrame(180.f, TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S);
        FMac.ChassisStiffnessNorm = 45000.f / 35000.f;
        VMac.Render(FMac, Buf, Blk);

        TestTrue(FString::Printf(TEXT("T2b: ChassisStiffnessNorm differentiates MonoCage II 720S (%.1f Hz) > AMG aluminum frame (%.1f Hz)"),
            VMac.GetMonocoqueHz(), VAmg.GetMonocoqueHz()),
            VMac.GetMonocoqueHz() > VAmg.GetMonocoqueHz() + 12.f);
    }

    // ------------------------------------------------------------------
    // T3: Pillar 1 — Throttle-Snap Induction Burst & 6-Gear Straight-Cut Mesh Differentiation
    // ------------------------------------------------------------------
    {
        TourSound::FVoice V{float(Rate)};
        TourSound::FFrame F = MakeBaseFrame(140.f, TourSound::EVehicleProfile::GT3_Flat6);
        F.Hood = 1.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f;
        F.Throttle = 0.02f; F.EngineThrottleActual = 0.02f; F.EngineTorqueNorm = 0.f;
        float Buf[Blk * 2];
        for (int32 B = 0; B < 16; ++B) V.Render(F, Buf, Blk);
        const float PreSnap = V.GetThrottleSnapEnv();

        F.Throttle = 1.0f; F.EngineThrottleActual = 1.0f; F.EngineTorqueNorm = 0.90f;
        V.Render(F, Buf, Blk);
        const float PostSnap = V.GetThrottleSnapEnv();
        TestTrue(FString::Printf(TEXT("T3a: Sharp throttle-snap excites induction burst (pre=%.4f -> post=%.4f > 0.25)"),
            PreSnap, PostSnap),
            PreSnap < 0.02f && PostSnap > 0.25f);

        // 6-gear straight-cut input-shaft pitch distinct across gears 1..6 and coast-flank shift on overrun
        TourSound::FVoice VGb{float(Rate)};
        TourSound::FFrame FGb = MakeBaseFrame(140.f, TourSound::EVehicleProfile::GT3_V10);
        FGb.Rpm = 6800.f; FGb.Gear = 2; FGb.SignedDrivelineTorqueNorm = 0.85f;
        for (int32 B = 0; B < 8; ++B) VGb.Render(FGb, Buf, Blk);
        const float PitchG2Drive = VGb.GetGearboxInputShaftPitch();

        FGb.Gear = 5;
        for (int32 B = 0; B < 8; ++B) VGb.Render(FGb, Buf, Blk);
        const float PitchG5Drive = VGb.GetGearboxInputShaftPitch();

        FGb.SignedDrivelineTorqueNorm = -0.65f; FGb.Throttle = 0.f; FGb.EngineTorqueNorm = 0.f;
        for (int32 B = 0; B < 16; ++B) VGb.Render(FGb, Buf, Blk);
        const float PitchG5Coast = VGb.GetGearboxInputShaftPitch();
        TestTrue(FString::Printf(TEXT("T3b: 6-gear mesh distinguishes G2 (%.3f) != G5 (%.3f) & coast-flank shift (%.3f > %.3f)"),
            PitchG2Drive, PitchG5Drive, PitchG5Coast, PitchG5Drive),
            FMath::Abs(PitchG2Drive - PitchG5Drive) > 0.08f && PitchG5Coast > PitchG5Drive * 1.02f);
    }

    // ------------------------------------------------------------------
    // T4: Pillar 1 — ExhaustHeat Cold vs Hot Thermal Overrun Crackle (Zero BackfireEventId Duplication)
    // ------------------------------------------------------------------
    {
        auto MeasureOverrunHeat = [&](float Heat) -> FAudio13Metrics
        {
            TourSound::FFrame F = MakeBaseFrame(175.f, TourSound::EVehicleProfile::GT3_V10);
            F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f; F.Hood = 0.f;
            F.Rpm = 6400.f; F.Gear = 3; F.Throttle = 0.f; F.EngineThrottleActual = 0.f;
            F.EngineTorqueNorm = 0.f; F.SignedDrivelineTorqueNorm = -0.72f;
            F.ExhaustHeat = Heat;
            return AnalyzeVoice(F, Rate, 56, 16);
        };
        const FAudio13Metrics ColdM = MeasureOverrunHeat(0.15f);
        const FAudio13Metrics HotM  = MeasureOverrunHeat(0.92f);
        TestTrue(FString::Printf(TEXT("T4: Hot exhaust overrun (1.2-5.5k=%.4f) adds thermal crackle over cold pipe (%.4f)"),
            HotM.Band1200To5500Rms, ColdM.Band1200To5500Rms),
            HotM.bFinite && HotM.Band1200To5500Rms > ColdM.Band1200To5500Rms * 1.15 && HotM.Peak < 0.885f);
    }

    // ------------------------------------------------------------------
    // T5: Pillar 2 — Converged Rival Signature Formants (<= +/-8.5 dB) & Hero < 18 m Close Layer
    // ------------------------------------------------------------------
    {
        const TourSound::EVehicleProfile Gt3s[5] = {
            TourSound::EVehicleProfile::GT3_V10, TourSound::EVehicleProfile::GT3_Flat6,
            TourSound::EVehicleProfile::GT3_V8_AMG, TourSound::EVehicleProfile::GT3_TurboI6_BmwM4,
            TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S
        };
        float MaxAbsDb = 0.f;
        for (TourSound::EVehicleProfile P : Gt3s)
        {
            TourAudio::FFormantBand F0, F1;
            float Makeup = 1.f;
            TourAudio::GetRivalSignatureFormants(P, F0, F1, Makeup);
            MaxAbsDb = FMath::Max(MaxAbsDb, FMath::Max(FMath::Abs(F0.GainDb), FMath::Abs(F1.GainDb)));
        }
        TestTrue(FString::Printf(TEXT("T5a: All GetRivalSignatureFormants converged <= +/-8.5 dB (max=%.2f dB)"), MaxAbsDb),
            MaxAbsDb <= 8.51f);

        auto MeasureHeroAtDist = [&](float DistM) -> FAudio13Metrics
        {
            TourSound::FFrame F = MakeBaseFrame(210.f, TourSound::EVehicleProfile::EV_SU7Ultra);
            F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f;
            F.NumRivals = 1;
            F.RivalSlots[0] = {};
            F.RivalSlots[0].CarIndex = 41; F.RivalSlots[0].Profile = TourSound::EVehicleProfile::GT3_Flat6;
            F.RivalSlots[0].DistanceM = DistM; F.RivalSlots[0].ExhaustDot = 0.9f;
            F.RivalSlots[0].SpeedKph = 220.f; F.RivalSlots[0].Rpm = 7200.f; F.RivalSlots[0].Gear = 4;
            F.RivalSlots[0].Throttle = 0.f; F.RivalSlots[0].EngineTorqueNorm = 0.f;
            F.RivalSlots[0].bPhysicsGearbox = true;
            return AnalyzeVoice(F, Rate, 44, 16);
        };
        const FAudio13Metrics Close8M = MeasureHeroAtDist(8.f);
        const FAudio13Metrics Far24M  = MeasureHeroAtDist(24.f);
        TestTrue(FString::Printf(TEXT("T5b: Hero <18 m close gearbox/overrun layer active at 8 m (%.4f) vs bypassed at 24 m (%.4f)"),
            Close8M.Band1200To5500Rms, Far24M.Band1200To5500Rms),
            Close8M.bFinite && Close8M.Band1200To5500Rms > Far24M.Band1200To5500Rms * 1.8 && Close8M.Peak < 0.885f);
    }

    // ------------------------------------------------------------------
    // T6: Pillar 2 — Tier-2 Mid-Field (Slots 4-6) 2-Order Crank-Locked + Formant Differentiation
    // ------------------------------------------------------------------
    {
        auto MeasureTier2Profile = [&](TourSound::EVehicleProfile Prof, float Rpm) -> FAudio13Metrics
        {
            TourSound::FFrame F = MakeBaseFrame(210.f, TourSound::EVehicleProfile::EV_SU7Ultra);
            F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f;
            F.NumRivals = 5;
            for (int32 R = 0; R < 4; ++R)
            {
                F.RivalSlots[R] = {};
                F.RivalSlots[R].CarIndex = 200 + R; F.RivalSlots[R].DistanceM = 280.f;
            }
            TourSound::FRivalFrame& Mid = F.RivalSlots[4];
            Mid = {};
            Mid.CarIndex = 205; Mid.Profile = Prof;
            Mid.DistanceM = 14.f; Mid.Pan = 0.f; Mid.ExhaustDot = 0.9f;
            Mid.SpeedKph = 215.f; Mid.Rpm = Rpm; Mid.Gear = 5;
            Mid.Throttle = 0.96f; Mid.EngineTorqueNorm = 0.94f; Mid.bPhysicsGearbox = true;
            return AnalyzeVoice(F, Rate, 44, 16);
        };
        const FAudio13Metrics T2Amg = MeasureTier2Profile(TourSound::EVehicleProfile::GT3_V8_AMG, 6600.f);
        const FAudio13Metrics T2F6  = MeasureTier2Profile(TourSound::EVehicleProfile::GT3_Flat6, 8400.f);
        TestTrue(FString::Printf(TEXT("T6: Tier-2 Mid-Field differentiates 992 Flat-6 (%.0f Hz) vs AMG V8 (%.0f Hz)"),
            T2F6.CentroidHz, T2Amg.CentroidHz),
            T2Amg.bFinite && T2F6.bFinite && T2F6.CentroidHz > T2Amg.CentroidHz * 1.45);
    }

    // ------------------------------------------------------------------
    // T7: Pillar 2 — 4-Circuit 1D AcousticZones Coverage & ForestCorridor Foliage Absorption
    // ------------------------------------------------------------------
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Surveys[4] = {
            TourCircuit::BuildSilverstoneSurvey(),
            TourCircuit::BuildSpaSurvey(),
            TourCircuit::BuildSuzukaSurvey(),
            TourCircuit::BuildMonzaSurvey()
        };
        int32 ForestCircuits = 0;
        int32 GrandstandCircuits = 0;
        for (int32 C = 0; C < 4; ++C)
        {
            const TSharedRef<const TourCircuit::FTourCircuitSurvey>& Survey = Surveys[C];
            bool bHasForest = false, bHasGs = false;
            auto ScanZones = [&](const TArray<TourCircuit::FAcousticZone>& List)
            {
                for (const TourCircuit::FAcousticZone& Z : List)
                {
                    if (Z.Kind == TourCircuit::EAcousticZoneKind::ForestCorridor) bHasForest = true;
                    if (Z.Kind == TourCircuit::EAcousticZoneKind::Grandstand) bHasGs = true;
                }
            };
            ScanZones(Survey->AcousticZones);
            ScanZones(Survey->AmbientAcousticZones);
            if (bHasForest) ++ForestCircuits;
            if (bHasGs) ++GrandstandCircuits;
            const int32 TotalZones = Survey->AcousticZones.Num() + Survey->AmbientAcousticZones.Num();
            TestTrue(FString::Printf(TEXT("T7a: Circuit[%d] populates read-only AcousticZones (count=%d >= 4)"),
                C, TotalZones),
                TotalZones >= 4);
        }
        TestTrue(FString::Printf(TEXT("T7b: ForestCorridor in %d/4 circuits (>=3) & Grandstand in %d/4 circuits (==4)"),
            ForestCircuits, GrandstandCircuits),
            ForestCircuits >= 3 && GrandstandCircuits == 4);

        // ForestCorridor vs ArmcoBarrier spatial reflection spectrum on AmbienceReverbBus
        auto MeasureZoneAmb = [&](TourSound::ESpatialZoneKind Zone, float WallDistM) -> FAudio13Metrics
        {
            TourSound::FFrame F = MakeBaseFrame(230.f, TourSound::EVehicleProfile::GT3_Flat6);
            F.Rpm = 8000.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Hood = 0.f; F.Far = 0.f;
            F.SpatialZone = Zone; F.WallDistanceM = WallDistM; F.WallMaxDistM = 10.f;
            F.UnderpassReverbBoost = (Zone == TourSound::ESpatialZoneKind::ForestCorridor) ? 0.09f : 0.04f;
            F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::AmbienceReverbBus));
            return AnalyzeVoice(F, Rate, 44, 18);
        };
        const FAudio13Metrics ForestM = MeasureZoneAmb(TourSound::ESpatialZoneKind::ForestCorridor, 25.f);
        const FAudio13Metrics ArmcoM  = MeasureZoneAmb(TourSound::ESpatialZoneKind::ArmcoBarrier, 2.2f);
        TestTrue(FString::Printf(TEXT("T7c: ForestCorridor active (rms=%.4f) & softens >2.8 kHz foliage share (%.3f) vs Armco (%.3f)"),
            ForestM.Rms, ForestM.Band2800To12000Share, ArmcoM.Band2800To12000Share),
            ForestM.Rms > 0.008 && ForestM.Band2800To12000Share < ArmcoM.Band2800To12000Share);
    }

    // ------------------------------------------------------------------
    // T8: Pillar 3 — Windshield Normal-Velocity Impact Law (0->250 km/h) + DraftSpray/WindGust
    // ------------------------------------------------------------------
    {
        auto MeasureRainHood = [&](float Kph, float DraftSpray, float GustAlpha) -> FAudio13Metrics
        {
            TourSound::FFrame F = MakeBaseFrame(Kph, TourSound::EVehicleProfile::GT3_V10);
            F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Rivals = 0.f; F.Ambience = 1.f;
            F.Hood = 1.f; F.RainIntensity = 0.90f; F.RainWindSpeedMps = 8.f;
            F.DraftSprayExposure = DraftSpray; F.WindGustAlpha = GustAlpha;
            F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::AmbienceReverbBus));
            return AnalyzeVoice(F, Rate, 60, 20);
        };
        const FAudio13Metrics Rain0   = MeasureRainHood(0.f,   0.0f, 0.0f);
        const FAudio13Metrics Rain250 = MeasureRainHood(250.f, 0.0f, 0.0f);
        const FAudio13Metrics RainDraft = MeasureRainHood(220.f, 0.90f, 0.80f);
        const FAudio13Metrics RainClean = MeasureRainHood(220.f, 0.00f, 0.00f);

        TestTrue(FString::Printf(TEXT("T8a: Windshield v_n impact law raises Hood rain centroid 0->250 km/h (%.0f Hz -> %.0f Hz)"),
            Rain0.CentroidHz, Rain250.CentroidHz),
            Rain250.CentroidHz > Rain0.CentroidHz * 1.12);
        TestTrue(FString::Printf(TEXT("T8b: Rain v2.1 DraftSpray+WindGust surges Hood rain energy (draft=%.4f > clean=%.4f * 1.20)"),
            RainDraft.Rms, RainClean.Rms),
            RainDraft.Rms > RainClean.Rms * 1.20);
    }

    // ------------------------------------------------------------------
    // T9: Pillar 3 — Hood Wheel-Arch / Carbon-Floor Water Drum (Chase & Dry Zero-Cost Bypass)
    // ------------------------------------------------------------------
    {
        auto MeasureArch = [&](float Hood, float WaterMm, float Wetness) -> FAudio13Metrics
        {
            TourSound::FFrame F = MakeBaseFrame(210.f, TourSound::EVehicleProfile::GT3_V10);
            F.Engine = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f; F.Rivals = 0.f; F.Tires = 1.f;
            F.Hood = Hood; F.bPerWheelWetnessAuthoritative = 1u;
            for (int32 I = 0; I < 4; ++I)
            {
                F.Wheel.SurfaceKind[I] = (Wetness > 0.05f) ? 1 : 0;
                F.Wheel.WheelWetness[I] = Wetness;
                F.Wheel.WheelWaterDepthMm[I] = WaterMm;
            }
            F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::TiresAndSurface));
            return AnalyzeVoice(F, Rate, 44, 16);
        };
        const FAudio13Metrics HoodPuddle  = MeasureArch(1.f, 5.0f, 0.90f);
        const FAudio13Metrics HoodDamp    = MeasureArch(1.f, 0.0f, 0.90f);
        const FAudio13Metrics ChasePuddle = MeasureArch(0.f, 5.0f, 0.90f);

        // Verify Hood wheel-arch env is strictly 0 in Chase and on dry track
        TourSound::FVoice VCheck{float(Rate)};
        TourSound::FFrame FCheck = MakeBaseFrame(210.f, TourSound::EVehicleProfile::GT3_V10);
        FCheck.Hood = 0.f;
        for (int32 I = 0; I < 4; ++I) { FCheck.Wheel.WheelWetness[I] = 0.9f; FCheck.Wheel.WheelWaterDepthMm[I] = 5.0f; }
        float Buf[Blk * 2];
        for (int32 B = 0; B < 10; ++B) VCheck.Render(FCheck, Buf, Blk);
        const float ChaseArchEnv = VCheck.GetArchWaterDrumEnv();

        FCheck.Hood = 1.f;
        for (int32 I = 0; I < 4; ++I) { FCheck.Wheel.WheelWetness[I] = 0.f; FCheck.Wheel.WheelWaterDepthMm[I] = 0.f; }
        for (int32 B = 0; B < 12; ++B) VCheck.Render(FCheck, Buf, Blk);
        const float DryHoodArchEnv = VCheck.GetArchWaterDrumEnv();

        TestTrue(FString::Printf(TEXT("T9: Hood 5 mm puddle boosts 160-950 Hz carbon/arch drum (%.4f > damp %.4f, ChaseArch=%.5f, DryArch=%.5f)"),
            HoodPuddle.Band160To950Rms, HoodDamp.Band160To950Rms, ChaseArchEnv, DryHoodArchEnv),
            HoodPuddle.Band160To950Rms > HoodDamp.Band160To950Rms * 1.25 && ChaseArchEnv < 1e-4f && DryHoodArchEnv < 1e-4f);
    }

    // ------------------------------------------------------------------
    // T10: Pillar 3 — Bridge-Exit 120 ms Burst & Distant Thunder Sent Into AmbienceReverbBus Ring
    // ------------------------------------------------------------------
    {
        TourSound::FVoice V{float(Rate)};
        TourSound::FFrame F = MakeBaseFrame(220.f, TourSound::EVehicleProfile::GT3_V10);
        F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Rivals = 0.f; F.Ambience = 1.f;
        F.Hood = 1.f; F.RainIntensity = 0.95f; F.EgoRainOcclusion = 1.f; F.ListenerRainOcclusion = 1.f;
        float Buf[Blk * 2];
        for (int32 B = 0; B < 16; ++B) V.Render(F, Buf, Blk);

        // Exit underpass -> must trigger 120 ms exit burst!
        F.EgoRainOcclusion = 0.f; F.ListenerRainOcclusion = 0.f;
        V.Render(F, Buf, Blk);
        const float BurstRem = V.GetBridgeExitBurstSec();
        TestTrue(FString::Printf(TEXT("T10a: Exiting bridge underpass triggers 120 ms raindrop burst (rem=%.3f s > 0.08 s)"), BurstRem),
            BurstRem > 0.08f && BurstRem <= 0.125f);

        // Distant thunder in UnderpassBridge vs Open produces measurable spatial reverb energy
        auto MeasureThunderInZone = [&](TourSound::ESpatialZoneKind Zone) -> double
        {
            TourSound::FVoice VT{float(Rate)};
            TourSound::FFrame FT = MakeBaseFrame(120.f, TourSound::EVehicleProfile::GT3_V10);
            FT.Engine = 0.f; FT.Tires = 0.f; FT.Wind = 0.f; FT.Brakes = 0.f; FT.Rivals = 0.f; FT.Ambience = 1.f;
            FT.RainIntensity = 0.25f; FT.SpatialZone = Zone;
            FT.UnderpassReverbBoost = (Zone == TourSound::ESpatialZoneKind::UnderpassBridge) ? 0.25f : 0.f;
            FT.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::AmbienceReverbBus));
            for (int32 B = 0; B < 8; ++B) VT.Render(FT, Buf, Blk);
            FT.ThunderEventId = 1u; FT.ThunderIntensity = 0.95f; FT.ThunderPan = 0.f;
            TArray<float> Out; Out.SetNumUninitialized(40 * Blk * 2);
            for (int32 B = 0; B < 40; ++B) VT.Render(FT, Out.GetData() + B * Blk * 2, Blk);
            return AnalyzeBuffer(Out, Rate).Rms;
        };
        const double ThOpen = MeasureThunderInZone(TourSound::ESpatialZoneKind::Open);
        const double ThUnder = MeasureThunderInZone(TourSound::ESpatialZoneKind::UnderpassBridge);
        TestTrue(FString::Printf(TEXT("T10b: Thunder routed into AmbienceReverbBus ring active (open=%.4f, underpass=%.4f)"), ThOpen, ThUnder),
            ThOpen > 0.010 && ThUnder > 0.010);
    }

    // ------------------------------------------------------------------
    // T11: SU7 Ultra EV Dry Baseline Zero-Regression (< 1e-6) & NaN/Inf Resilience
    // ------------------------------------------------------------------
    {
        TourSound::FFrame EvA = MakeBaseFrame(230.f, TourSound::EVehicleProfile::EV_SU7Ultra);
        EvA.MotorRpm = 19500.f; EvA.MotorLoad = 0.88f; EvA.Throttle = 0.92f;
        TourSound::FFrame EvB = EvA;
        EvB.DrivelineTwistRad = 0.05f;
        EvB.DrivelineTwistVelRadS = 2.5f;
        EvB.ExhaustHeat = 0.90f;
        EvB.ChassisStiffnessNorm = 1.25f;
        EvB.DraftSprayExposure = 0.80f;
        EvB.WindGustAlpha = 0.75f;

        TourSound::FVoice VA{float(Rate)};
        TourSound::FVoice VB{float(Rate)};
        float BufA[Blk * 2], BufB[Blk * 2];
        double MaxDiff = 0.0;
        for (int32 B = 0; B < 32; ++B)
        {
            VA.Render(EvA, BufA, Blk);
            VB.Render(EvB, BufB, Blk);
            for (int32 I = 0; I < Blk * 2; ++I)
            {
                MaxDiff = FMath::Max(MaxDiff, double(FMath::Abs(BufA[I] - BufB[I])));
            }
        }
        TestTrue(FString::Printf(TEXT("T11a: SU7 EV dry baseline exact zero-regression (< 1e-6, actual=%.8f)"), MaxDiff),
            MaxDiff < 1e-6);

        TourSound::FFrame NanF = MakeBaseFrame(210.f, TourSound::EVehicleProfile::GT3_V10);
        NanF.DrivelineTwistRad = NAN; NanF.DrivelineTwistVelRadS = INFINITY;
        NanF.ExhaustHeat = -INFINITY; NanF.ChassisStiffnessNorm = NAN;
        NanF.DraftSprayExposure = NAN; NanF.WindGustAlpha = INFINITY;
        NanF.RainIntensity = 0.85f;
        const FAudio13Metrics NanM = AnalyzeVoice(NanF, Rate, 24, 6);
        TestTrue(TEXT("T11b: Non-finite Audio 1.3 fields produce 100% finite bounded output"),
            NanM.bFinite && NanM.Peak < 0.885f);
    }

    // ------------------------------------------------------------------
    // T12: Full-Load 8-Car Wet Spa CPU (< 0.45 ms, target <= 0.35 ms), Peak < 0.885, |DC| < 0.002, Lim >= 0.78
    // ------------------------------------------------------------------
    {
        TourSound::FVoice BenchV{float(Rate)};
        TourSound::FFrame BF = MakeBaseFrame(232.f, TourSound::EVehicleProfile::GT3_V10);
        BF.Hood = 1.f;
        BF.Rpm = 7850.f; BF.Gear = 5; BF.Throttle = 0.95f; BF.EngineTorqueNorm = 0.92f;
        BF.RainIntensity = 0.88f; BF.TrackWetnessGlobal = 0.90f; BF.RainWindSpeedMps = 11.5f;
        BF.DraftSprayExposure = 0.65f; BF.WindGustAlpha = 0.55f;
        BF.ExhaustHeat = 0.86f; BF.ChassisStiffnessNorm = 30000.f / 35000.f;
        BF.DrivelineTwistVelRadS = 1.25f;
        BF.SpatialZone = TourSound::ESpatialZoneKind::ForestCorridor;
        BF.WallDistanceM = 3.2f; BF.WallPan = -0.8f; BF.WallMaxDistM = 10.f;
        BF.AeroDraft = 0.68f; BF.AeroYawRad = 0.045f; BF.LsdLockTorqueNorm = 0.60f;
        BF.bPerWheelWetnessAuthoritative = 1u;
        for (int32 I = 0; I < 4; ++I)
        {
            BF.Wheel.SurfaceKind[I] = 1;
            BF.Wheel.WheelWetness[I] = 0.90f;
            BF.Wheel.WheelWaterDepthMm[I] = 3.4f;
            BF.Wheel.LoadN[I] = 4400.f;
            BF.Wheel.SlipAngleRad[I] = FMath::DegreesToRadians(0.85f * 7.5f);
            BF.Wheel.CombinedSlipNorm[I] = 0.85f;
            BF.Wheel.BumpStopForceN[I] = 3600.f;
            BF.Wheel.SuspVelMps[I] = 0.72f;
        }
        BF.NumRivals = TourSound::MaxRivals;
        for (int32 R = 0; R < TourSound::MaxRivals; ++R)
        {
            BF.RivalSlots[R] = {};
            BF.RivalSlots[R].CarIndex = R + 1;
            BF.RivalSlots[R].Profile = (R == 6) ? TourSound::EVehicleProfile::EV_SU7Ultra
                : ((R % 2 == 0) ? TourSound::EVehicleProfile::GT3_Flat6 : TourSound::EVehicleProfile::GT3_V8_AMG);
            BF.RivalSlots[R].DistanceM = 6.5f + 5.0f * float(R);
            BF.RivalSlots[R].Pan = (R % 2) ? 0.68f : -0.68f;
            BF.RivalSlots[R].FrontDot = 0.42f; BF.RivalSlots[R].ExhaustDot = 0.78f;
            BF.RivalSlots[R].SpeedKph = 234.f; BF.RivalSlots[R].Rpm = 7650.f; BF.RivalSlots[R].Gear = 5;
            BF.RivalSlots[R].Throttle = 0.94f; BF.RivalSlots[R].bPhysicsGearbox = TourSound::IsGt3IceProfile(BF.RivalSlots[R].Profile);
            BF.RivalSlots[R].MotorRpm = 18500.f; BF.RivalSlots[R].MotorLoad = 0.85f;
            BF.RivalSlots[R].TireScrub = 0.45f; BF.RivalSlots[R].WetSpray = 0.82f; BF.RivalSlots[R].PuddleDepthMm = 2.4f;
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
        TestTrue(FString::Printf(TEXT("T12: Full-load 8-car wet Spa CPU < 0.45 ms/512f (%.3f ms, pk=%.4f < 0.885, |dc|=%.6f < 0.002, minLim=%.3f >= 0.78)"),
            MeanMs, Peak, Dc, MinLim),
            bFinite && MeanMs < 0.45 && Peak < 0.885f && Dc < 0.002 && MinLim >= 0.78f);
        AddInfo(FString::Printf(TEXT("Audio 1.3 Option C Full-Load Wet Spa CPU: %.3f ms / 512 frames (pk=%.4f, |dc|=%.6f, minLim=%.3f, packNorm=%.3f)"),
            MeanMs, Peak, Dc, MinLim, BenchV.GetPackPowerNormGain()));
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio13AfterCaptureTest, "UnrealTour.Audio.Audio13AfterCapture",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio13AfterCaptureTest::RunTest(const FString&)
{
    TourAudio13TestDetail::RenderAllAuditionClips(*this, TEXT("_AFTER"));
    return true;
}
#endif
