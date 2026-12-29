#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"
#include "TourAudioBank.h"

// Audio 2.0 Wave 2.0-A: Extracted data-driven vehicle powertrain, EV, FIR & rival formant profiles
// (split out of TourAudioDsp.h for modularity; zero heap allocation, lock-free audio-thread read).
namespace TourAudio
{
inline constexpr float Gt3OnRpms[TourSound::FSampleBank::Gt3OnCount] = {1450.f, 2800.f, 4400.f, 6200.f, 7800.f};
inline constexpr float Gt3OffRpms[TourSound::FSampleBank::Gt3OffCount] = {2600.f, 4800.f, 7200.f};

// Crank-phase-locked 8-order combustion core recipe (720-deg 4-stroke cycle -> Order2x = int(Order * 2)).
struct FCombustionOrderSpec
{
    static constexpr int32 NumOrders = 8;
    // Huracan 5.2L NA V10 (54/90 odd-fire equal-length 5-into-1 collector): strong 2.5/5.0x low-mid chest
    // transitioning smoothly into screaming 7.5/10/12.5/15/25/30x F1 upper-harmonic howl near redline.
    uint8 Order2x[NumOrders] = { 5, 10, 15, 20, 25, 30, 50, 60 };
    float BaseWeight[NumOrders] = { 0.48f, 0.22f, 0.34f, 0.24f, 0.28f, 0.28f, 0.36f, 0.30f };
    float LowLoadScale[NumOrders] = { 0.78f, 0.66f, 0.16f, 0.12f, 0.09f, 0.07f, 0.05f, 0.04f };
    float RevBoost[NumOrders] = { 0.00f, -0.78f, 0.20f, 0.16f, 0.32f, 0.38f, 0.76f, 0.72f };
    uint32 PhaseOffset[NumOrders] = {
        0x00000000u, 0x1a3c0000u, 0x4e710000u, 0x82b40000u,
        0xb1290000u, 0xd84f0000u, 0x35920000u, 0x6f180000u
    };
    uint32 StereoPhaseDelta[NumOrders] = {
        0x04800000u, 0x09000000u, 0x0e000000u, 0x12000000u,
        0x16000000u, 0x19000000u, 0x1c000000u, 0x1e000000u
    };
};

struct FFormantBand
{
    float Hz = 1000.f;
    float Q = 1.2f;
    float GainDb = 0.f;
};

struct FEngineAudioProfile
{
    static constexpr int32 MaxOnBands     = 6;
    static constexpr int32 MaxOffBands    = 4;
    static constexpr int32 MaxIntakeBands = 3;
    static constexpr int32 NumFormants    = 3;

    int32 OnCount = TourSound::FSampleBank::Gt3OnCount;
    TourSound::ESampleId OnSamples[MaxOnBands] = {
        TourSound::ESampleId::Gt3On1450,
        TourSound::ESampleId::Gt3On2800,
        TourSound::ESampleId::Gt3On4400,
        TourSound::ESampleId::Gt3On6200,
        TourSound::ESampleId::Gt3On7800,
        TourSound::ESampleId::Gt3On7800
    };
    float OnRpms[MaxOnBands] = {1450.f, 2800.f, 4400.f, 6200.f, 7800.f, 7800.f};

    int32 OffCount = TourSound::FSampleBank::Gt3OffCount;
    TourSound::ESampleId OffSamples[MaxOffBands] = {
        TourSound::ESampleId::Gt3Off2600,
        TourSound::ESampleId::Gt3Off4800,
        TourSound::ESampleId::Gt3Off7200,
        TourSound::ESampleId::Gt3Off7200
    };
    float OffRpms[MaxOffBands] = {2600.f, 4800.f, 7200.f, 7200.f};

    int32 IntakeCount = TourSound::FSampleBank::Gt3IntakeCount;
    TourSound::ESampleId IntakeSamples[MaxIntakeBands] = {
        TourSound::ESampleId::Gt3Intake2400,
        TourSound::ESampleId::Gt3Intake5000,
        TourSound::ESampleId::Gt3Intake7600
    };
    float IntakeRpms[MaxIntakeBands] = {2400.f, 5000.f, 7600.f};
    float IntakeChaseGain = 0.20f;
    float IntakeHoodGain = 1.10f;
    float IntakeThrottleExp = 0.95f;
    float IntakeMinFloor = 0.02f;

    TourSound::ESampleId GearboxSample = TourSound::ESampleId::Gt3Gearbox;
    TourSound::ESampleGroup UpshiftBarkGroup = TourSound::ESampleGroup::Gt3UpshiftBark;
    TourSound::ESampleGroup DownshiftBlipGroup = TourSound::ESampleGroup::Gt3DownshiftBlip;
    TourSound::ESampleGroup ExhaustPopGroup = TourSound::ESampleGroup::Gt3ExhaustPop;

    float MinRpm = 900.f;
    float MaxRpm = 9200.f;
    float RevBaseRpm = 1200.f;
    float RevSpanRpm = 7400.f;
    float IdleFloorBase = 0.20f;
    float IdleFloorRise = 0.13f;
    float RpmBuildBase = 0.24f;
    float RpmBuildScale = 1.00f;
    float RpmBuildExp = 0.85f;
    float LoadBoostBase = 0.56f;
    float LoadBoostScale = 0.72f;
    float MasterEngineGain = 0.71f;
    float EgoFormantMakeupGain = 0.93f;
    float HoodMakeupGain = 0.82f;
    float SatDriveBase = 0.32f;
    float SatDriveRev = 0.68f;
    float SatAsym = 0.04f;
    float IntakePresence = 1.25f;

    float LimiterBaseHz = 15.5f;
    float LimiterRevHz = 4.0f;
    float LimiterDutyCycle = 0.50f;
    float LimiterCutDepth = 0.88f;
    float LimiterPopRate = 0.78f;
    float LimiterPopCooldownSec = 0.050f;
    float ExhaustPopProbScale = 1.0f;

    FFormantBand Formants[NumFormants] = {
        {245.f,  0.80f,  3.2f},
        {2650.f, 0.85f,  3.4f},
        {7400.f, 0.85f, -0.6f}
    };
    float ExhaustLpBaseHz = 8600.f;
    float ExhaustLpBoostDropHz = 0.f;
    float ExhaustLpQ = 0.7071f;

    FCombustionOrderSpec Orders{};
    float CoreMixWeight = 0.50f;
    float TextureMixWeight = 0.46f;
    float IntakeHelmholtzGain = 0.12f;
    float ShiftCutDepth = 0.900f;
    float TcCutPeriodSec = 0.021f;
    float ReboundHz = 16.0f;
    float OverrunEvacTauSec = 0.026f;
    float OverrunBurbleGain = 0.22f;
    float OverrunHollowHz = 340.f;
    float GearboxFinalBasePitch = 0.36f;
    float GearboxFinalSpeedSlope = 1.48f;
    float GearboxInputBasePitch = 0.40f;
    float GearboxInputRpmSlope = 0.96f;
    float GearboxCoastBrightness = 0.12f;

    float CabinLpHz = 5200.f;
    float CabinLpWet = 0.30f;
    float CabinResHz = 2150.f;
    float CabinResQ = 1.10f;
    float CabinResDb = 3.4f;
    float IntakeBandLoHz = 1250.f;
    float IntakeBandHiHz = 5200.f;
    float IntakeLoadBoost = 1.15f;
    float RearExhaustHoodAtten = 0.48f;

    float PrimaryFiringOrder = 5.0f;
    float RoughnessAmpDepth = 0.085f;
    float RoughnessPitchDepth = 0.0042f;
    float ThroatClosedHz = 480.f;
    float ThroatOpenHz = 11000.f;
    float OffLoadGainScale = 0.26f;

    float GearRatios[6] = {2.85f, 1.95f, 1.48f, 1.20f, 1.00f, 0.86f};
    float GearboxPitchBase = 0.38f;
    float GearboxPitchSpeed = 1.65f;
    float GearboxGearBase = 0.62f;
    float GearboxGearStep = 0.085f;
    float GearboxGainScale = 1.0f;
    float GearboxHoodBoost = 0.65f;

    bool bTurbocharged = false;
    TourSound::ESampleId TurboSpoolSample = TourSound::ESampleId::Count;
    TourSound::ESampleGroup WastegateFlutterGroup = TourSound::ESampleGroup::Gt3ExhaustPop;
    float TurboSpoolMinRpm = 2400.f;
    float TurboSpoolFullRpm = 5600.f;
    float TurboSpoolTauSec = 0.14f;
    float TurboDumpTauSec = 0.045f;
    float TurboPitchMin = 0.72f;
    float TurboPitchMax = 1.48f;
    float TurboSpoolGain = 0.34f;
    float TurboHoodBoost = 0.42f;
    float TurboFlutterGain = 0.66f;
    float TurboFlutterShiftGain = 0.36f;
    float TurboAirBandLoHz = 1800.f;
    float TurboAirBandHiHz = 5400.f;
    float TurboAirGain = 0.0f;
};

inline const FEngineAudioProfile& GetEngineAudioProfile(TourSound::EVehicleProfile Profile)
{
    static const FEngineAudioProfile HuracanV10{};
    static const FEngineAudioProfile Porsche992Flat6 = []()
    {
        FEngineAudioProfile P = HuracanV10;
        P.OnCount = TourSound::FSampleBank::Gt3Flat6OnCount;
        P.OnSamples[0] = TourSound::ESampleId::Gt3Flat6On1500;
        P.OnSamples[1] = TourSound::ESampleId::Gt3Flat6On3000;
        P.OnSamples[2] = TourSound::ESampleId::Gt3Flat6On4600;
        P.OnSamples[3] = TourSound::ESampleId::Gt3Flat6On6300;
        P.OnSamples[4] = TourSound::ESampleId::Gt3Flat6On7800;
        P.OnSamples[5] = TourSound::ESampleId::Gt3Flat6On9000;
        P.OnRpms[0] = 1500.f; P.OnRpms[1] = 3000.f; P.OnRpms[2] = 4600.f;
        P.OnRpms[3] = 6300.f; P.OnRpms[4] = 7800.f; P.OnRpms[5] = 9000.f;

        P.OffCount = TourSound::FSampleBank::Gt3Flat6OffCount;
        P.OffSamples[0] = TourSound::ESampleId::Gt3Flat6Off2400;
        P.OffSamples[1] = TourSound::ESampleId::Gt3Flat6Off4500;
        P.OffSamples[2] = TourSound::ESampleId::Gt3Flat6Off6800;
        P.OffSamples[3] = TourSound::ESampleId::Gt3Flat6Off8600;
        P.OffRpms[0] = 2400.f; P.OffRpms[1] = 4500.f; P.OffRpms[2] = 6800.f; P.OffRpms[3] = 8600.f;

        P.IntakeCount = TourSound::FSampleBank::Gt3IntakeCount;
        P.IntakeSamples[0] = TourSound::ESampleId::Gt3Flat6Intake2600;
        P.IntakeSamples[1] = TourSound::ESampleId::Gt3Flat6Intake5600;
        P.IntakeSamples[2] = TourSound::ESampleId::Gt3Flat6Intake8600;
        P.IntakeRpms[0] = 2600.f; P.IntakeRpms[1] = 5600.f; P.IntakeRpms[2] = 8600.f;
        P.IntakeChaseGain = 0.20f;
        P.IntakeHoodGain = 2.35f;
        P.IntakeThrottleExp = 0.95f;

        P.GearboxSample = TourSound::ESampleId::Gt3Flat6Gearbox;
        P.UpshiftBarkGroup = TourSound::ESampleGroup::Gt3Flat6UpshiftBark;
        P.DownshiftBlipGroup = TourSound::ESampleGroup::Gt3Flat6DownshiftBlip;
        P.ExhaustPopGroup = TourSound::ESampleGroup::Gt3Flat6ExhaustPop;

        P.MinRpm = 950.f; P.MaxRpm = 9600.f; P.RevBaseRpm = 1350.f; P.RevSpanRpm = 7900.f;
        P.IdleFloorBase = 0.14f; P.MasterEngineGain = 0.70f; P.EgoFormantMakeupGain = 0.92f;
        P.HoodMakeupGain = 0.94f; P.SatDriveBase = 0.36f; P.SatDriveRev = 0.78f;
        P.SatAsym = 0.19f; P.IntakePresence = 1.85f;

        P.LimiterBaseHz = 21.0f; P.LimiterRevHz = 5.5f; P.LimiterDutyCycle = 0.46f;
        P.LimiterCutDepth = 0.86f; P.LimiterPopRate = 0.74f; P.LimiterPopCooldownSec = 0.048f;
        P.ExhaustPopProbScale = 1.05f;

        P.Formants[0] = {300.f,  0.85f,  1.2f};
        P.Formants[1] = {1950.f, 0.95f,  2.4f};
        P.Formants[2] = {6200.f, 0.85f, -1.8f};
        P.ExhaustLpBaseHz = 9200.f; P.ExhaustLpBoostDropHz = 0.f;

        P.Orders.Order2x[0] = 6;  P.Orders.Order2x[1] = 12; P.Orders.Order2x[2] = 18; P.Orders.Order2x[3] = 24;
        P.Orders.Order2x[4] = 30; P.Orders.Order2x[5] = 36; P.Orders.Order2x[6] = 42; P.Orders.Order2x[7] = 48;
        P.Orders.BaseWeight[0] = 0.32f; P.Orders.BaseWeight[1] = 0.56f; P.Orders.BaseWeight[2] = 0.86f; P.Orders.BaseWeight[3] = 0.76f;
        P.Orders.BaseWeight[4] = 0.72f; P.Orders.BaseWeight[5] = 0.64f; P.Orders.BaseWeight[6] = 0.54f; P.Orders.BaseWeight[7] = 0.44f;
        P.Orders.LowLoadScale[0] = 0.68f; P.Orders.LowLoadScale[1] = 0.46f; P.Orders.LowLoadScale[2] = 0.24f; P.Orders.LowLoadScale[3] = 0.20f;
        P.Orders.LowLoadScale[4] = 0.16f; P.Orders.LowLoadScale[5] = 0.14f; P.Orders.LowLoadScale[6] = 0.12f; P.Orders.LowLoadScale[7] = 0.10f;
        P.Orders.RevBoost[0] = 0.00f; P.Orders.RevBoost[1] = 0.20f; P.Orders.RevBoost[2] = 0.48f; P.Orders.RevBoost[3] = 0.64f;
        P.Orders.RevBoost[4] = 0.76f; P.Orders.RevBoost[5] = 0.86f; P.Orders.RevBoost[6] = 0.86f; P.Orders.RevBoost[7] = 0.80f;
        P.CoreMixWeight = 0.78f; P.TextureMixWeight = 0.24f; P.IntakeHelmholtzGain = 0.22f;
        P.ShiftCutDepth = 0.911f; P.TcCutPeriodSec = 0.018f; P.ReboundHz = 17.5f;
        P.OverrunEvacTauSec = 0.022f; P.OverrunBurbleGain = 0.18f; P.OverrunHollowHz = 420.f;
        P.GearboxFinalBasePitch = 0.42f; P.GearboxFinalSpeedSlope = 1.62f;
        P.GearboxInputBasePitch = 0.46f; P.GearboxInputRpmSlope = 1.04f;

        P.CabinLpHz = 6200.f; P.CabinLpWet = 0.24f; P.CabinResHz = 2650.f;
        P.CabinResQ = 1.05f; P.CabinResDb = 3.2f; P.IntakeBandLoHz = 1450.f;
        P.IntakeBandHiHz = 6200.f; P.IntakeLoadBoost = 0.92f; P.RearExhaustHoodAtten = 0.56f;

        P.PrimaryFiringOrder = 3.0f; P.RoughnessAmpDepth = 0.080f; P.RoughnessPitchDepth = 0.0040f;
        P.ThroatClosedHz = 620.f; P.ThroatOpenHz = 12000.f; P.OffLoadGainScale = 0.18f;

        P.GearRatios[0] = 2.98f; P.GearRatios[1] = 2.08f; P.GearRatios[2] = 1.56f;
        P.GearRatios[3] = 1.24f; P.GearRatios[4] = 1.02f; P.GearRatios[5] = 0.85f;
        P.GearboxPitchBase = 0.44f; P.GearboxPitchSpeed = 1.78f; P.GearboxGearBase = 0.66f;
        P.GearboxGearStep = 0.095f; P.GearboxGainScale = 1.15f; P.GearboxHoodBoost = 1.35f;
        return P;
    }();
    static const FEngineAudioProfile MercedesAmgV8 = []()
    {
        FEngineAudioProfile P = HuracanV10;
        P.OnCount = TourSound::FSampleBank::Gt3V8AmgOnCount;
        P.OnSamples[0] = TourSound::ESampleId::Gt3V8AmgOn1250;
        P.OnSamples[1] = TourSound::ESampleId::Gt3V8AmgOn2400;
        P.OnSamples[2] = TourSound::ESampleId::Gt3V8AmgOn3600;
        P.OnSamples[3] = TourSound::ESampleId::Gt3V8AmgOn4900;
        P.OnSamples[4] = TourSound::ESampleId::Gt3V8AmgOn6100;
        P.OnSamples[5] = TourSound::ESampleId::Gt3V8AmgOn7300;
        P.OnRpms[0] = 1250.f; P.OnRpms[1] = 2400.f; P.OnRpms[2] = 3600.f;
        P.OnRpms[3] = 4900.f; P.OnRpms[4] = 6100.f; P.OnRpms[5] = 7300.f;

        P.OffCount = TourSound::FSampleBank::Gt3V8AmgOffCount;
        P.OffSamples[0] = TourSound::ESampleId::Gt3V8AmgOff2100;
        P.OffSamples[1] = TourSound::ESampleId::Gt3V8AmgOff3800;
        P.OffSamples[2] = TourSound::ESampleId::Gt3V8AmgOff5400;
        P.OffSamples[3] = TourSound::ESampleId::Gt3V8AmgOff7000;
        P.OffRpms[0] = 2100.f; P.OffRpms[1] = 3800.f; P.OffRpms[2] = 5400.f; P.OffRpms[3] = 7000.f;

        P.IntakeCount = TourSound::FSampleBank::Gt3IntakeCount;
        P.IntakeSamples[0] = TourSound::ESampleId::Gt3V8AmgIntake2000;
        P.IntakeSamples[1] = TourSound::ESampleId::Gt3V8AmgIntake4400;
        P.IntakeSamples[2] = TourSound::ESampleId::Gt3V8AmgIntake6800;
        P.IntakeRpms[0] = 2000.f; P.IntakeRpms[1] = 4400.f; P.IntakeRpms[2] = 6800.f;
        P.IntakeChaseGain = 0.05f; P.IntakeHoodGain = 1.25f; P.IntakeThrottleExp = 0.95f;

        P.GearboxSample = TourSound::ESampleId::Gt3V8AmgGearbox;
        P.UpshiftBarkGroup = TourSound::ESampleGroup::Gt3V8AmgUpshiftBark;
        P.DownshiftBlipGroup = TourSound::ESampleGroup::Gt3V8AmgDownshiftBlip;
        P.ExhaustPopGroup = TourSound::ESampleGroup::Gt3V8AmgExhaustPop;

        P.MinRpm = 850.f; P.MaxRpm = 7800.f; P.RevBaseRpm = 1100.f; P.RevSpanRpm = 6400.f;
        P.IdleFloorBase = 0.16f; P.IdleFloorRise = 0.10f; P.MasterEngineGain = 0.72f;
        P.EgoFormantMakeupGain = 0.92f; P.HoodMakeupGain = 0.64f; P.SatDriveBase = 0.40f;
        P.SatDriveRev = 0.76f; P.SatAsym = 0.24f; P.IntakePresence = 0.55f;

        P.LimiterBaseHz = 10.5f; P.LimiterRevHz = 2.0f; P.LimiterDutyCycle = 0.58f;
        P.LimiterCutDepth = 0.90f; P.LimiterPopRate = 0.94f; P.LimiterPopCooldownSec = 0.056f;
        P.ExhaustPopProbScale = 1.36f;

        P.Formants[0] = {105.f,  0.90f,  2.8f};
        P.Formants[1] = {860.f,  0.95f,  1.8f};
        P.Formants[2] = {3200.f, 0.80f, -2.8f};
        P.ExhaustLpBaseHz = 4800.f; P.ExhaustLpBoostDropHz = 0.f;

        P.Orders.Order2x[0] = 3;  P.Orders.Order2x[1] = 4;  P.Orders.Order2x[2] = 5;  P.Orders.Order2x[3] = 7;
        P.Orders.Order2x[4] = 8;  P.Orders.Order2x[5] = 12; P.Orders.Order2x[6] = 16; P.Orders.Order2x[7] = 20;
        P.Orders.BaseWeight[0] = 0.68f; P.Orders.BaseWeight[1] = 0.72f; P.Orders.BaseWeight[2] = 0.66f; P.Orders.BaseWeight[3] = 0.54f;
        P.Orders.BaseWeight[4] = 0.96f; P.Orders.BaseWeight[5] = 0.40f; P.Orders.BaseWeight[6] = 0.24f; P.Orders.BaseWeight[7] = 0.12f;
        P.Orders.LowLoadScale[0] = 0.76f; P.Orders.LowLoadScale[1] = 0.72f; P.Orders.LowLoadScale[2] = 0.62f; P.Orders.LowLoadScale[3] = 0.44f;
        P.Orders.LowLoadScale[4] = 0.56f; P.Orders.LowLoadScale[5] = 0.22f; P.Orders.LowLoadScale[6] = 0.16f; P.Orders.LowLoadScale[7] = 0.12f;
        P.Orders.RevBoost[0] = 0.08f; P.Orders.RevBoost[1] = 0.10f; P.Orders.RevBoost[2] = 0.14f; P.Orders.RevBoost[3] = 0.20f;
        P.Orders.RevBoost[4] = 0.26f; P.Orders.RevBoost[5] = 0.32f; P.Orders.RevBoost[6] = 0.26f; P.Orders.RevBoost[7] = 0.18f;
        P.CoreMixWeight = 0.76f; P.TextureMixWeight = 0.26f; P.IntakeHelmholtzGain = 0.08f;
        P.ShiftCutDepth = 0.888f; P.TcCutPeriodSec = 0.022f; P.ReboundHz = 14.5f;
        P.OverrunEvacTauSec = 0.030f; P.OverrunBurbleGain = 0.30f; P.OverrunHollowHz = 210.f;
        P.GearboxFinalBasePitch = 0.32f; P.GearboxFinalSpeedSlope = 1.32f;
        P.GearboxInputBasePitch = 0.35f; P.GearboxInputRpmSlope = 0.84f;

        P.CabinLpHz = 2800.f; P.CabinLpWet = 0.36f; P.CabinResHz = 420.f;
        P.CabinResQ = 1.15f; P.CabinResDb = 2.6f; P.IntakeBandLoHz = 340.f;
        P.IntakeBandHiHz = 2200.f; P.IntakeLoadBoost = 0.86f; P.RearExhaustHoodAtten = 0.54f;

        P.PrimaryFiringOrder = 4.0f; P.RoughnessAmpDepth = 0.135f; P.RoughnessPitchDepth = 0.0055f;
        P.ThroatClosedHz = 195.f; P.ThroatOpenHz = 6500.f; P.OffLoadGainScale = 0.40f;

        P.GearRatios[0] = 2.80f; P.GearRatios[1] = 1.94f; P.GearRatios[2] = 1.48f;
        P.GearRatios[3] = 1.20f; P.GearRatios[4] = 1.00f; P.GearRatios[5] = 0.86f;
        P.GearboxPitchBase = 0.34f; P.GearboxPitchSpeed = 1.48f; P.GearboxGearBase = 0.58f;
        P.GearboxGearStep = 0.080f; P.GearboxGainScale = 0.36f; P.GearboxHoodBoost = 0.20f;
        P.bTurbocharged = false;
        return P;
    }();
    static const FEngineAudioProfile BmwM4TurboI6 = []()
    {
        FEngineAudioProfile P = HuracanV10;
        P.OnCount = TourSound::FSampleBank::Gt3TurboI6OnCount;
        P.OnSamples[0] = TourSound::ESampleId::Gt3TurboI6On1300;
        P.OnSamples[1] = TourSound::ESampleId::Gt3TurboI6On2400;
        P.OnSamples[2] = TourSound::ESampleId::Gt3TurboI6On3600;
        P.OnSamples[3] = TourSound::ESampleId::Gt3TurboI6On4800;
        P.OnSamples[4] = TourSound::ESampleId::Gt3TurboI6On6000;
        P.OnSamples[5] = TourSound::ESampleId::Gt3TurboI6On7100;
        P.OnRpms[0] = 1300.f; P.OnRpms[1] = 2400.f; P.OnRpms[2] = 3600.f;
        P.OnRpms[3] = 4800.f; P.OnRpms[4] = 6000.f; P.OnRpms[5] = 7100.f;

        P.OffCount = TourSound::FSampleBank::Gt3TurboI6OffCount;
        P.OffSamples[0] = TourSound::ESampleId::Gt3TurboI6Off2200;
        P.OffSamples[1] = TourSound::ESampleId::Gt3TurboI6Off3700;
        P.OffSamples[2] = TourSound::ESampleId::Gt3TurboI6Off5300;
        P.OffSamples[3] = TourSound::ESampleId::Gt3TurboI6Off6900;
        P.OffRpms[0] = 2200.f; P.OffRpms[1] = 3700.f; P.OffRpms[2] = 5300.f; P.OffRpms[3] = 6900.f;

        P.IntakeCount = TourSound::FSampleBank::Gt3IntakeCount;
        P.IntakeSamples[0] = TourSound::ESampleId::Gt3TurboI6Intake2000;
        P.IntakeSamples[1] = TourSound::ESampleId::Gt3TurboI6Intake4300;
        P.IntakeSamples[2] = TourSound::ESampleId::Gt3TurboI6Intake6600;
        P.IntakeRpms[0] = 2000.f; P.IntakeRpms[1] = 4300.f; P.IntakeRpms[2] = 6600.f;
        P.IntakeChaseGain = 0.04f; P.IntakeHoodGain = 1.25f; P.IntakeThrottleExp = 0.95f;

        P.GearboxSample = TourSound::ESampleId::Gt3TurboI6Gearbox;
        P.UpshiftBarkGroup = TourSound::ESampleGroup::Gt3TurboI6UpshiftBark;
        P.DownshiftBlipGroup = TourSound::ESampleGroup::Gt3TurboI6DownshiftBlip;
        P.ExhaustPopGroup = TourSound::ESampleGroup::Gt3TurboI6ExhaustPop;

        P.MinRpm = 900.f; P.MaxRpm = 7600.f; P.RevBaseRpm = 1200.f; P.RevSpanRpm = 6100.f;
        P.IdleFloorBase = 0.16f; P.MasterEngineGain = 0.70f; P.EgoFormantMakeupGain = 0.92f;
        P.HoodMakeupGain = 0.66f; P.SatDriveBase = 0.34f; P.SatDriveRev = 0.70f;
        P.SatAsym = 0.16f; P.IntakePresence = 1.20f;

        P.LimiterBaseHz = 13.0f; P.LimiterRevHz = 3.0f; P.LimiterDutyCycle = 0.42f;
        P.LimiterCutDepth = 0.58f; P.LimiterPopRate = 0.82f; P.LimiterPopCooldownSec = 0.055f;
        P.ExhaustPopProbScale = 1.15f;

        P.Formants[0] = {185.f,  1.00f,  2.2f};
        P.Formants[1] = {780.f,  1.05f,  1.6f};
        P.Formants[2] = {3200.f, 0.80f, -2.6f};
        P.ExhaustLpBaseHz = 3400.f; P.ExhaustLpBoostDropHz = 550.f;

        P.Orders.Order2x[0] = 3;  P.Orders.Order2x[1] = 6;  P.Orders.Order2x[2] = 12; P.Orders.Order2x[3] = 18;
        P.Orders.Order2x[4] = 24; P.Orders.Order2x[5] = 30; P.Orders.Order2x[6] = 36; P.Orders.Order2x[7] = 42;
        P.Orders.BaseWeight[0] = 0.14f; P.Orders.BaseWeight[1] = 0.98f; P.Orders.BaseWeight[2] = 0.82f; P.Orders.BaseWeight[3] = 0.34f;
        P.Orders.BaseWeight[4] = 0.16f; P.Orders.BaseWeight[5] = 0.08f; P.Orders.BaseWeight[6] = 0.04f; P.Orders.BaseWeight[7] = 0.02f;
        P.Orders.LowLoadScale[0] = 0.58f; P.Orders.LowLoadScale[1] = 0.70f; P.Orders.LowLoadScale[2] = 0.42f; P.Orders.LowLoadScale[3] = 0.22f;
        P.Orders.LowLoadScale[4] = 0.14f; P.Orders.LowLoadScale[5] = 0.12f; P.Orders.LowLoadScale[6] = 0.10f; P.Orders.LowLoadScale[7] = 0.10f;
        P.Orders.RevBoost[0] = 0.04f; P.Orders.RevBoost[1] = 0.16f; P.Orders.RevBoost[2] = 0.28f; P.Orders.RevBoost[3] = 0.30f;
        P.Orders.RevBoost[4] = 0.20f; P.Orders.RevBoost[5] = 0.12f; P.Orders.RevBoost[6] = 0.08f; P.Orders.RevBoost[7] = 0.06f;
        P.CoreMixWeight = 0.78f; P.TextureMixWeight = 0.24f; P.IntakeHelmholtzGain = 0.16f;
        P.ShiftCutDepth = 0.850f; P.TcCutPeriodSec = 0.019f; P.ReboundHz = 15.0f;
        P.OverrunEvacTauSec = 0.028f; P.OverrunBurbleGain = 0.15f; P.OverrunHollowHz = 270.f;
        P.GearboxFinalBasePitch = 0.35f; P.GearboxFinalSpeedSlope = 1.42f;
        P.GearboxInputBasePitch = 0.38f; P.GearboxInputRpmSlope = 0.92f;

        P.CabinLpHz = 2400.f; P.CabinLpWet = 0.52f; P.CabinResHz = 195.f;
        P.CabinResQ = 1.15f; P.CabinResDb = 2.6f; P.IntakeBandLoHz = 320.f;
        P.IntakeBandHiHz = 1650.f; P.IntakeLoadBoost = 0.92f; P.RearExhaustHoodAtten = 0.54f;

        P.PrimaryFiringOrder = 3.0f; P.RoughnessAmpDepth = 0.058f; P.RoughnessPitchDepth = 0.0034f;
        P.ThroatClosedHz = 480.f; P.ThroatOpenHz = 6200.f; P.OffLoadGainScale = 0.50f;

        P.GearRatios[0] = 2.86f; P.GearRatios[1] = 1.97f; P.GearRatios[2] = 1.49f;
        P.GearRatios[3] = 1.21f; P.GearRatios[4] = 1.01f; P.GearRatios[5] = 0.85f;
        P.GearboxPitchBase = 0.37f; P.GearboxPitchSpeed = 1.62f; P.GearboxGearBase = 0.61f;
        P.GearboxGearStep = 0.085f; P.GearboxGainScale = 0.68f; P.GearboxHoodBoost = 0.85f;

        P.bTurbocharged = true;
        P.TurboSpoolSample = TourSound::ESampleId::Gt3TurboI6TurboSpool;
        P.WastegateFlutterGroup = TourSound::ESampleGroup::Gt3TurboI6WastegateFlutter;
        P.TurboSpoolMinRpm = 1600.f; P.TurboSpoolFullRpm = 2700.f;
        P.TurboSpoolTauSec = 0.14f; P.TurboDumpTauSec = 0.040f;
        P.TurboPitchMin = 0.76f; P.TurboPitchMax = 1.44f;
        P.TurboSpoolGain = 0.16f; P.TurboHoodBoost = 4.80f;
        P.TurboFlutterGain = 0.74f; P.TurboFlutterShiftGain = 0.44f;
        P.TurboAirBandLoHz = 1800.f; P.TurboAirBandHiHz = 4800.f; P.TurboAirGain = 0.05f;
        return P;
    }();
    static const FEngineAudioProfile McLaren720STurboV8 = []()
    {
        FEngineAudioProfile P = HuracanV10;
        P.OnCount = TourSound::FSampleBank::Gt3TurboV8OnCount;
        P.OnSamples[0] = TourSound::ESampleId::Gt3TurboV8On1400;
        P.OnSamples[1] = TourSound::ESampleId::Gt3TurboV8On2700;
        P.OnSamples[2] = TourSound::ESampleId::Gt3TurboV8On4100;
        P.OnSamples[3] = TourSound::ESampleId::Gt3TurboV8On5500;
        P.OnSamples[4] = TourSound::ESampleId::Gt3TurboV8On6900;
        P.OnSamples[5] = TourSound::ESampleId::Gt3TurboV8On8100;
        P.OnRpms[0] = 1400.f; P.OnRpms[1] = 2700.f; P.OnRpms[2] = 4100.f;
        P.OnRpms[3] = 5500.f; P.OnRpms[4] = 6900.f; P.OnRpms[5] = 8100.f;

        P.OffCount = TourSound::FSampleBank::Gt3TurboV8OffCount;
        P.OffSamples[0] = TourSound::ESampleId::Gt3TurboV8Off2400;
        P.OffSamples[1] = TourSound::ESampleId::Gt3TurboV8Off4300;
        P.OffSamples[2] = TourSound::ESampleId::Gt3TurboV8Off6200;
        P.OffSamples[3] = TourSound::ESampleId::Gt3TurboV8Off7900;
        P.OffRpms[0] = 2400.f; P.OffRpms[1] = 4300.f; P.OffRpms[2] = 6200.f; P.OffRpms[3] = 7900.f;

        P.IntakeCount = TourSound::FSampleBank::Gt3IntakeCount;
        P.IntakeSamples[0] = TourSound::ESampleId::Gt3TurboV8Intake2200;
        P.IntakeSamples[1] = TourSound::ESampleId::Gt3TurboV8Intake4800;
        P.IntakeSamples[2] = TourSound::ESampleId::Gt3TurboV8Intake7600;
        P.IntakeRpms[0] = 2200.f; P.IntakeRpms[1] = 4800.f; P.IntakeRpms[2] = 7600.f;
        P.IntakeChaseGain = 0.05f; P.IntakeHoodGain = 1.25f; P.IntakeThrottleExp = 0.95f;

        P.GearboxSample = TourSound::ESampleId::Gt3TurboV8Gearbox;
        P.UpshiftBarkGroup = TourSound::ESampleGroup::Gt3TurboV8UpshiftBark;
        P.DownshiftBlipGroup = TourSound::ESampleGroup::Gt3TurboV8DownshiftBlip;
        P.ExhaustPopGroup = TourSound::ESampleGroup::Gt3TurboV8ExhaustPop;

        P.MinRpm = 950.f; P.MaxRpm = 8500.f; P.RevBaseRpm = 1300.f; P.RevSpanRpm = 6900.f;
        P.IdleFloorBase = 0.15f; P.RpmBuildScale = 0.96f; P.MasterEngineGain = 0.70f;
        P.EgoFormantMakeupGain = 0.92f; P.HoodMakeupGain = 0.82f; P.SatDriveBase = 0.35f;
        P.SatDriveRev = 0.74f; P.SatAsym = 0.15f; P.IntakePresence = 0.90f;

        P.LimiterBaseHz = 16.5f; P.LimiterRevHz = 3.5f; P.LimiterDutyCycle = 0.44f;
        P.LimiterCutDepth = 0.64f; P.LimiterPopRate = 0.76f; P.LimiterPopCooldownSec = 0.052f;
        P.ExhaustPopProbScale = 1.24f;

        P.Formants[0] = {225.f,  0.85f,  2.0f};
        P.Formants[1] = {1220.f, 1.00f,  2.2f};
        P.Formants[2] = {4200.f, 0.80f, -2.6f};
        P.ExhaustLpBaseHz = 4400.f; P.ExhaustLpBoostDropHz = 650.f;

        P.Orders.Order2x[0] = 8;  P.Orders.Order2x[1] = 16; P.Orders.Order2x[2] = 24; P.Orders.Order2x[3] = 32;
        P.Orders.Order2x[4] = 40; P.Orders.Order2x[5] = 48; P.Orders.Order2x[6] = 56; P.Orders.Order2x[7] = 64;
        P.Orders.BaseWeight[0] = 0.56f; P.Orders.BaseWeight[1] = 1.00f; P.Orders.BaseWeight[2] = 0.44f; P.Orders.BaseWeight[3] = 0.24f;
        P.Orders.BaseWeight[4] = 0.10f; P.Orders.BaseWeight[5] = 0.06f; P.Orders.BaseWeight[6] = 0.03f; P.Orders.BaseWeight[7] = 0.02f;
        P.Orders.LowLoadScale[0] = 1.00f; P.Orders.LowLoadScale[1] = 0.95f; P.Orders.LowLoadScale[2] = 0.24f; P.Orders.LowLoadScale[3] = 0.16f;
        P.Orders.LowLoadScale[4] = 0.12f; P.Orders.LowLoadScale[5] = 0.10f; P.Orders.LowLoadScale[6] = 0.10f; P.Orders.LowLoadScale[7] = 0.10f;
        P.Orders.RevBoost[0] = 0.10f; P.Orders.RevBoost[1] = 0.34f; P.Orders.RevBoost[2] = 0.38f; P.Orders.RevBoost[3] = 0.28f;
        P.Orders.RevBoost[4] = 0.16f; P.Orders.RevBoost[5] = 0.10f; P.Orders.RevBoost[6] = 0.06f; P.Orders.RevBoost[7] = 0.04f;
        P.CoreMixWeight = 0.80f; P.TextureMixWeight = 0.22f; P.IntakeHelmholtzGain = 0.16f;
        P.ShiftCutDepth = 0.859f; P.TcCutPeriodSec = 0.018f; P.ReboundHz = 16.5f;
        P.OverrunEvacTauSec = 0.024f; P.OverrunBurbleGain = 0.19f; P.OverrunHollowHz = 380.f;
        P.GearboxFinalBasePitch = 0.38f; P.GearboxFinalSpeedSlope = 1.54f;
        P.GearboxInputBasePitch = 0.42f; P.GearboxInputRpmSlope = 0.98f;

        P.CabinLpHz = 2600.f; P.CabinLpWet = 0.46f; P.CabinResHz = 310.f;
        P.CabinResQ = 1.15f; P.CabinResDb = 2.4f; P.IntakeBandLoHz = 780.f;
        P.IntakeBandHiHz = 3800.f; P.IntakeLoadBoost = 0.88f; P.RearExhaustHoodAtten = 0.52f;

        P.PrimaryFiringOrder = 4.0f; P.RoughnessAmpDepth = 0.062f; P.RoughnessPitchDepth = 0.0036f;
        P.ThroatClosedHz = 1200.f; P.ThroatOpenHz = 6800.f; P.OffLoadGainScale = 0.56f;

        P.GearRatios[0] = 3.08f; P.GearRatios[1] = 2.00f; P.GearRatios[2] = 1.52f;
        P.GearRatios[3] = 1.23f; P.GearRatios[4] = 1.02f; P.GearRatios[5] = 0.86f;
        P.GearboxPitchBase = 0.40f; P.GearboxPitchSpeed = 1.72f; P.GearboxGearBase = 0.64f;
        P.GearboxGearStep = 0.090f; P.GearboxGainScale = 0.44f; P.GearboxHoodBoost = 1.50f;

        P.bTurbocharged = true;
        P.TurboSpoolSample = TourSound::ESampleId::Gt3TurboV8TurboSpool;
        P.WastegateFlutterGroup = TourSound::ESampleGroup::Gt3TurboV8WastegateFlutter;
        P.TurboSpoolMinRpm = 2000.f; P.TurboSpoolFullRpm = 3600.f;
        P.TurboSpoolTauSec = 0.12f; P.TurboDumpTauSec = 0.038f;
        P.TurboPitchMin = 0.80f; P.TurboPitchMax = 1.54f;
        P.TurboSpoolGain = 0.22f; P.TurboHoodBoost = 2.80f;
        P.TurboFlutterGain = 0.72f; P.TurboFlutterShiftGain = 0.46f;
        P.TurboAirBandLoHz = 2300.f; P.TurboAirBandHiHz = 6200.f; P.TurboAirGain = 0.13f;
        return P;
    }();
    switch (Profile)
    {
    case TourSound::EVehicleProfile::GT3_Flat6:               return Porsche992Flat6;
    case TourSound::EVehicleProfile::GT3_V8_AMG:              return MercedesAmgV8;
    case TourSound::EVehicleProfile::GT3_TurboI6_BmwM4:       return BmwM4TurboI6;
    case TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S: return McLaren720STurboV8;
    case TourSound::EVehicleProfile::GT3_V10:
    default:                                                  return HuracanV10;
    }
}

struct FEvAudioProfile
{
    static constexpr int32 NumFormants = FEngineAudioProfile::NumFormants;

    FFormantBand HousingFormants[NumFormants] = {
        {420.0f,  1.85f, 2.2f},
        {2100.0f, 1.45f, 3.2f},
        {4800.0f, 1.35f, 3.2f}
    };
    float HousingLpHz          = 12000.0f;
    float CabinResHz           = 420.0f;
    float CabinResQ            = 1.40f;
    float CabinResMaxDb        = 3.8f;
    float CabinBoostHood       = 0.24f;
    float MaxMotorRpm          = 27200.0f;
    float RefMaxSpeedKph       = 350.0f;
    float SicCarrierLoHz       = 3400.0f;
    float SicCarrierMidHz      = 4600.0f;
    float SicCarrierHiHz       = 5800.0f;
    float SicMidThresholdNorm  = 0.30f;
    float SicHiThresholdNorm   = 0.65f;
    float SicSpreadLoHz        = 220.0f;
    float SicSpreadHiHz        = 540.0f;
    float SicHighSpdAttenMax   = 0.45f;
    float SicSweepRateHz       = 9.5f;
    float SicWanderLpHz        = 140.0f;
    float MotorDriftLpHz       = 45.0f;
    float HighSpdBeatDepth     = 0.008f;
    float StatorBaseHz         = 380.0f;
    float StatorSpanHz         = 240.0f;
    float StatorGrowlGain      = 0.030f;
    float SicBaseGain          = 0.014f;
    float SicLoadGain          = 0.032f;
    float StereoSideKeep       = 0.42f;
    float ReverbParityScale    = 0.584f;
};

inline const FEvAudioProfile& GetEvAudioProfile()
{
    static const FEvAudioProfile Su7UltraEv{};
    return Su7UltraEv;
}

// Item 555 Clean Fusion: 128-tap Chase (2.67 ms tailpipe dispersion + asphalt ground-bounce)
// and 256-tap Cockpit/Hood (5.33 ms carbon-monocoque 85 Hz chest resonance + natural bulkhead occlusion) FIR IR.
struct FShortFirSpec
{
    static constexpr int32 ChaseTaps = 128;
    static constexpr int32 CockpitTaps = 256;
    static constexpr int32 NumTaps = CockpitTaps;
    static constexpr int32 NumReflections = 10;

    struct FTap
    {
        int32 Delay;
        float Gain;
        int32 StereoShift;
    };

    int32 ActiveTaps;
    float WetStrength;
    float TailLpCoef;
    float Dispersion;
    float MonocoqueHz;
    float MonocoqueGain;
    FTap Taps[NumReflections];
};

inline const FShortFirSpec& GetVehicleFirSpec(TourSound::EVehicleProfile Profile, bool bHood)
{
    // Chase IRs (128 taps = 2.67 ms): tailpipe dispersion (0.2-0.8 ms) + rear diffuser & asphalt ground-bounce (1.2-2.5 ms).
    // Cockpit/Hood IRs (256 taps = 5.33 ms): coherent mono 85 Hz carbon-monocoque chest + bulkhead/windshield early reflections.
    static constexpr FShortFirSpec HuracanChase = {
        128, 0.30f, 0.24f, 0.18f, 0.f, 0.f,
        {{6, 0.52f, 1}, {13, -0.42f, -1}, {22, 0.36f, 1}, {34, -0.30f, -1}, {48, 0.24f, 2},
         {64, -0.20f, -1}, {80, 0.18f, 2}, {95, -0.15f, -2}, {109, 0.12f, 1}, {121, -0.09f, -1}}
    };
    static constexpr FShortFirSpec HuracanHood = {
        256, 0.36f, 0.32f, 0.22f, 84.f, 0.16f,
        {{9, -0.42f, 1}, {19, 0.44f, -1}, {33, -0.36f, 1}, {52, 0.30f, -2}, {76, -0.24f, 1},
         {104, 0.20f, -1}, {138, -0.16f, 2}, {172, 0.13f, -2}, {208, -0.10f, 1}, {238, 0.08f, -1}}
    };
    static constexpr FShortFirSpec PorscheChase = {
        128, 0.32f, 0.14f, 0.14f, 0.f, 0.f,
        {{4, 0.58f, 1}, {10, -0.48f, -1}, {18, 0.38f, 1}, {28, -0.30f, -1}, {42, 0.24f, 1},
         {58, -0.20f, -2}, {74, 0.17f, 2}, {90, -0.14f, -1}, {106, 0.11f, 1}, {120, -0.08f, -1}}
    };
    static constexpr FShortFirSpec PorscheHood = {
        256, 0.34f, 0.24f, 0.18f, 92.f, 0.14f,
        {{7, 0.48f, 1}, {16, -0.40f, -1}, {29, 0.34f, 1}, {46, -0.28f, -1}, {68, 0.23f, 2},
         {96, -0.18f, -2}, {128, 0.15f, 1}, {164, -0.12f, -1}, {200, 0.09f, 2}, {236, -0.07f, -1}}
    };
    static constexpr FShortFirSpec AmgChase = {
        128, 0.34f, 0.52f, 0.26f, 0.f, 0.f,
        {{12, 0.54f, 1}, {23, 0.42f, -1}, {36, -0.34f, 1}, {50, 0.28f, -2}, {66, -0.22f, 1},
         {81, 0.19f, -1}, {94, -0.16f, 2}, {105, 0.13f, -1}, {115, -0.10f, 1}, {123, 0.08f, -1}}
    };
    static constexpr FShortFirSpec AmgHood = {
        256, 0.40f, 0.56f, 0.30f, 76.f, 0.22f,
        {{16, 0.48f, 1}, {31, 0.38f, -1}, {49, -0.32f, 1}, {72, 0.26f, -1}, {98, -0.22f, 2},
         {126, 0.18f, -2}, {158, -0.14f, 1}, {188, 0.12f, -1}, {218, -0.09f, 1}, {244, 0.07f, -1}}
    };
    static constexpr FShortFirSpec BmwChase = {
        128, 0.32f, 0.42f, 0.22f, 0.f, 0.f,
        {{10, 0.50f, 1}, {20, -0.40f, -1}, {32, 0.34f, 1}, {46, -0.28f, -1}, {62, 0.22f, 2},
         {77, -0.18f, -1}, {91, 0.15f, 1}, {103, -0.12f, -2}, {114, 0.10f, 1}, {122, -0.07f, -1}}
    };
    static constexpr FShortFirSpec BmwHood = {
        256, 0.38f, 0.48f, 0.26f, 82.f, 0.19f,
        {{14, 0.46f, 1}, {27, -0.38f, -1}, {44, 0.32f, 1}, {66, -0.26f, -1}, {92, 0.21f, 2},
         {120, -0.17f, -2}, {152, 0.14f, 1}, {184, -0.11f, -1}, {214, 0.09f, 1}, {242, -0.07f, -1}}
    };
    static constexpr FShortFirSpec McLarenChase = {
        128, 0.33f, 0.26f, 0.16f, 0.f, 0.f,
        {{7, 0.54f, 1}, {15, -0.44f, -1}, {25, 0.36f, 1}, {38, -0.28f, -1}, {54, 0.22f, 2},
         {70, -0.18f, -1}, {85, 0.15f, 1}, {99, -0.12f, -2}, {111, 0.10f, 1}, {121, -0.08f, -1}}
    };
    static constexpr FShortFirSpec McLarenHood = {
        256, 0.38f, 0.30f, 0.20f, 88.f, 0.17f,
        {{10, 0.50f, 1}, {22, 0.40f, -1}, {36, -0.34f, 1}, {56, 0.28f, -2}, {82, -0.23f, 1},
         {112, 0.18f, -1}, {144, -0.15f, 2}, {178, 0.12f, -2}, {212, -0.09f, 1}, {240, 0.07f, -1}}
    };
    static constexpr FShortFirSpec EvChase = {
        128, 0.20f, 0.16f, 0.12f, 0.f, 0.f,
        {{11, 0.52f, 0}, {20, -0.42f, 1}, {31, 0.32f, 0}, {43, -0.24f, -1}, {54, 0.16f, 0},
         {64, -0.11f, 0}, {76, 0.08f, 0}, {89, -0.06f, 1}, {104, 0.05f, 0}, {118, -0.04f, -1}}
    };
    static constexpr FShortFirSpec EvHood = {
        256, 0.28f, 0.30f, 0.18f, 86.f, 0.10f,
        {{14, 0.50f, 0}, {24, 0.38f, 1}, {35, -0.30f, 0}, {46, 0.22f, -1}, {58, -0.16f, 0},
         {78, 0.12f, 0}, {108, -0.09f, 1}, {142, 0.07f, 0}, {182, -0.05f, -1}, {222, 0.04f, 0}}
    };

    switch (Profile)
    {
    case TourSound::EVehicleProfile::GT3_Flat6:               return bHood ? PorscheHood : PorscheChase;
    case TourSound::EVehicleProfile::GT3_V8_AMG:              return bHood ? AmgHood : AmgChase;
    case TourSound::EVehicleProfile::GT3_TurboI6_BmwM4:       return bHood ? BmwHood : BmwChase;
    case TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S: return bHood ? McLarenHood : McLarenChase;
    case TourSound::EVehicleProfile::EV_SU7Ultra:             return bHood ? EvHood : EvChase;
    case TourSound::EVehicleProfile::GT3_V10:
    default:                                                  return bHood ? HuracanHood : HuracanChase;
    }
}

inline void BuildFirKernelFromSpec(const FShortFirSpec& Spec, float OutL[FShortFirSpec::NumTaps], float OutR[FShortFirSpec::NumTaps])
{
    constexpr int32 N = FShortFirSpec::NumTaps;
    const int32 ActiveN = FMath::Clamp(Spec.ActiveTaps, 16, N);
    float TailL[N] = {};
    float TailR[N] = {};

    auto AddScatteredTap = [&](float* Tail, int32 Center, float Gain)
    {
        if (Center >= 1 && Center < ActiveN) Tail[Center] += Gain;
        const float Wing = Gain * Spec.Dispersion;
        if (Center - 1 >= 1 && Center - 1 < ActiveN) Tail[Center - 1] += Wing;
        if (Center + 1 >= 1 && Center + 1 < ActiveN) Tail[Center + 1] += Wing;
    };

    for (int32 T = 0; T < FShortFirSpec::NumReflections; ++T)
    {
        const FShortFirSpec::FTap& Tap = Spec.Taps[T];
        if (Tap.Delay >= ActiveN - 1) continue;
        AddScatteredTap(TailL, FMath::Clamp(Tap.Delay, 2, ActiveN - 2), Tap.Gain);
        AddScatteredTap(TailR, FMath::Clamp(Tap.Delay + Tap.StereoShift, 2, ActiveN - 2), Tap.Gain);
    }

    // Coherent mono carbon-monocoque structural chest resonance (85 Hz band, Cockpit/Hood only).
    if (Spec.MonocoqueGain > 0.001f && Spec.MonocoqueHz > 20.f)
    {
        const float Omega = 2.f * UE_PI * Spec.MonocoqueHz / 48000.f;
        const float DecayInv = 1.f / 135.f;
        for (int32 K = 1; K < ActiveN; ++K)
        {
            const float MonoMode = Spec.MonocoqueGain * FMath::Exp(-float(K) * DecayInv) * FMath::Cos(Omega * float(K));
            TailL[K] += MonoMode;
            TailR[K] += MonoMode;
        }
    }

    const float Damp = FMath::Clamp(Spec.TailLpCoef, 0.f, 0.80f);
    if (Damp > 0.001f)
    {
        float PrevL = 0.f, PrevR = 0.f;
        const float Keep = 1.f - Damp;
        for (int32 K = 1; K < ActiveN; ++K)
        {
            PrevL = Keep * TailL[K] + Damp * PrevL;
            PrevR = Keep * TailR[K] + Damp * PrevR;
            TailL[K] = PrevL;
            TailR[K] = PrevR;
        }
    }

    auto FinalizeChannel = [&](float* Tail, float* Out)
    {
        double Mean = 0.0;
        for (int32 K = 1; K < ActiveN; ++K) Mean += double(Tail[K]);
        Mean /= double(ActiveN - 1);
        double TailEnergy = 0.0;
        for (int32 K = 1; K < ActiveN; ++K)
        {
            Tail[K] = float(double(Tail[K]) - Mean);
            TailEnergy += double(Tail[K]) * double(Tail[K]);
        }
        const float Wet = FMath::Clamp(Spec.WetStrength, 0.f, 0.46f);
        const float Direct = FMath::Sqrt(FMath::Max(1.f - Wet * Wet, 0.01f));
        const float TailScale = (TailEnergy > 1e-12) ? (Wet / float(FMath::Sqrt(TailEnergy))) : 0.f;

        Out[0] = Direct;
        double TotalEnergy = double(Out[0]) * double(Out[0]);
        for (int32 K = 1; K < ActiveN; ++K)
        {
            Out[K] = Tail[K] * TailScale;
            TotalEnergy += double(Out[K]) * double(Out[K]);
        }
        for (int32 K = ActiveN; K < N; ++K)
        {
            Out[K] = 0.f;
        }
        const float InvNorm = (TotalEnergy > 1e-12) ? float(1.0 / FMath::Sqrt(TotalEnergy)) : 1.f;
        for (int32 K = 0; K < ActiveN; ++K) Out[K] *= InvNorm;
    };

    FinalizeChannel(TailL, OutL);
    FinalizeChannel(TailR, OutR);
}

inline void BuildVehicleFirKernel(TourSound::EVehicleProfile Profile, float HoodAmt,
    float OutL[FShortFirSpec::NumTaps], float OutR[FShortFirSpec::NumTaps])
{
    constexpr int32 N = FShortFirSpec::NumTaps;
    const float H = FMath::Clamp(HoodAmt, 0.f, 1.f);
    if (H <= 0.001f)
    {
        BuildFirKernelFromSpec(GetVehicleFirSpec(Profile, false), OutL, OutR);
        return;
    }
    if (H >= 0.999f)
    {
        BuildFirKernelFromSpec(GetVehicleFirSpec(Profile, true), OutL, OutR);
        return;
    }

    float ChaseL[N], ChaseR[N], HoodL[N], HoodR[N];
    BuildFirKernelFromSpec(GetVehicleFirSpec(Profile, false), ChaseL, ChaseR);
    BuildFirKernelFromSpec(GetVehicleFirSpec(Profile, true), HoodL, HoodR);

    double EnergyL = 0.0, EnergyR = 0.0;
    for (int32 K = 0; K < N; ++K)
    {
        OutL[K] = FMath::Lerp(ChaseL[K], HoodL[K], H);
        OutR[K] = FMath::Lerp(ChaseR[K], HoodR[K], H);
        EnergyL += double(OutL[K]) * double(OutL[K]);
        EnergyR += double(OutR[K]) * double(OutR[K]);
    }
    const float InvL = (EnergyL > 1e-12) ? float(1.0 / FMath::Sqrt(EnergyL)) : 1.f;
    const float InvR = (EnergyR > 1e-12) ? float(1.0 / FMath::Sqrt(EnergyR)) : 1.f;
    for (int32 K = 0; K < N; ++K)
    {
        OutL[K] *= InvL;
        OutR[K] *= InvR;
    }
}

// Gentle physical rival exhaust signature trims (<= +/-2.6 dB; zero +/-8.5 dB mosquito scoops!).
inline void GetRivalSignatureFormants(TourSound::EVehicleProfile Profile, FFormantBand& Out0, FFormantBand& Out1, float& OutRearMakeup)
{
    switch (Profile)
    {
    case TourSound::EVehicleProfile::GT3_Flat6:
        Out0 = {320.f,  0.90f,  1.2f};
        Out1 = {2250.f, 0.90f,  2.4f};
        OutRearMakeup = 0.94f;
        break;
    case TourSound::EVehicleProfile::GT3_V8_AMG:
        Out0 = {105.f,  0.90f,  2.6f};
        Out1 = {880.f,  0.90f,  1.8f};
        OutRearMakeup = 0.92f;
        break;
    case TourSound::EVehicleProfile::GT3_TurboI6_BmwM4:
        Out0 = {210.f,  1.00f,  2.0f};
        Out1 = {2800.f, 0.85f, -2.2f};
        OutRearMakeup = 0.95f;
        break;
    case TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S:
        Out0 = {240.f,  0.95f,  1.6f};
        Out1 = {1280.f, 1.00f,  2.2f};
        OutRearMakeup = 0.94f;
        break;
    case TourSound::EVehicleProfile::GT3_V10:
    default:
        Out0 = {360.f,  1.00f,  2.4f};
        Out1 = {1750.f, 1.00f,  1.8f};
        OutRearMakeup = 0.94f;
        break;
    }
}
}
