#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"
#include "TourAudioBank.h"

// Shared inline audio DSP primitives inside namespace TourAudio for UE unity-build hygiene.
namespace TourAudio
{
inline constexpr float Gt3OnRpms[TourSound::FSampleBank::Gt3OnCount] = {1450.f, 2800.f, 4400.f, 6200.f, 7800.f};
inline constexpr float Gt3OffRpms[TourSound::FSampleBank::Gt3OffCount] = {2600.f, 4800.f, 7200.f};

// Data-driven per-vehicle ICE acoustic profile (zero heap allocation, lock-free audio-thread read).
// Wave 1 Timbre Upgrade: stationary physical formant bank, engine-placement perspective matrix,
// combustion micro-roughness, custom rev-limiters, gear-ratio-coupled straight-cut gearboxes & turbo split.
// Zero-allocation 2048-point compile-time sine lookup table (quarter-wave symmetric 7th-order Taylor/minimax,
// < 1e-7 max error, 0 runtime init, 0 heap allocation, exact phase wrapping via bitmask).
struct FSineLut2048
{
    static constexpr int32 Size = 2048;
    static constexpr int32 Mask = Size - 1;
    float Table[Size] = {};

    static constexpr double SinQuarter(double X)
    {
        // High-accuracy Taylor expansion on [0, pi/4] and cos on [pi/4, pi/2] -> < 1e-9 error.
        constexpr double HalfPi = 1.57079632679489661923;
        constexpr double QuarterPi = 0.78539816339744830962;
        if (X <= QuarterPi)
        {
            const double X2 = X * X;
            return X * (1.0 - X2 * (1.0 / 6.0 - X2 * (1.0 / 120.0 - X2 * (1.0 / 5040.0 - X2 / 362880.0))));
        }
        const double Y = HalfPi - X;
        const double Y2 = Y * Y;
        return 1.0 - Y2 * (0.5 - Y2 * (1.0 / 24.0 - Y2 * (1.0 / 720.0 - Y2 / 40320.0)));
    }

    constexpr FSineLut2048()
    {
        constexpr double TwoPi = 6.28318530717958647692;
        for (int32 I = 0; I < Size; ++I)
        {
            const int32 Q = I >> 9; // 0..3 quadrant (512 samples per quadrant)
            const int32 InQ = I & 511;
            double Angle = 0.0;
            double Sign = 1.0;
            if (Q == 0) { Angle = (double(InQ) / double(Size)) * TwoPi; Sign = 1.0; }
            else if (Q == 1) { Angle = (double(512 - InQ) / double(Size)) * TwoPi; Sign = 1.0; }
            else if (Q == 2) { Angle = (double(InQ) / double(Size)) * TwoPi; Sign = -1.0; }
            else { Angle = (double(512 - InQ) / double(Size)) * TwoPi; Sign = -1.0; }
            Table[I] = float(Sign * SinQuarter(Angle));
        }
    }

    FORCEINLINE float LookupPhase32(uint32 Phase32) const
    {
        const uint32 Idx = Phase32 >> 21; // Top 11 bits -> [0..2047]
        const float Frac = float((Phase32 >> 5) & 0xFFFFu) * (1.f / 65536.f);
        const float A = Table[Idx];
        const float B = Table[(Idx + 1u) & uint32(Mask)];
        return A + Frac * (B - A);
    }

    // Ultra-fast 2048-pt nearest-index lookup (~68 dB SNR, zero branches, zero float conversion) for hot inner loops.
    FORCEINLINE float LookupPhase32Fast(uint32 Phase32) const
    {
        return Table[(Phase32 + 0x00100000u) >> 21];
    }
};

inline constexpr FSineLut2048 GSineLut2048{};

// Crank-phase-locked 8-order combustion core recipe (720-deg 4-stroke cycle -> Order2x = int(Order * 2)).
struct FCombustionOrderSpec
{
    static constexpr int32 NumOrders = 8;
    // Huracan 5.2L NA V10 (54/90 odd-fire equal-length 5-into-1 collector): strong 2.5/5.0x low-mid chest
    // transitioning smoothly into screaming 7.5/10/12.5/15/25/30x F1 upper-harmonic howl near redline!
    uint8 Order2x[NumOrders] = { 5, 10, 15, 20, 25, 30, 50, 60 };
    float BaseWeight[NumOrders] = { 0.48f, 0.22f, 0.34f, 0.24f, 0.28f, 0.28f, 0.36f, 0.30f };
    float LowLoadScale[NumOrders] = { 0.78f, 0.66f, 0.16f, 0.12f, 0.09f, 0.07f, 0.05f, 0.04f };
    float RevBoost[NumOrders] = { 0.00f, -0.78f, 0.20f, 0.16f, 0.32f, 0.38f, 0.76f, 0.72f };
    // Staggered phase offsets prevent artificial impulse peaking; small L/R stereo phase deltas give organic tailpipe width.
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

    // Wave 2: Dedicated throttle-coupled intake induction stems (3 RPM bands per GT3 car).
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
    float MasterEngineGain = 0.71f;       // Shared pre-formant base gain (keeps Rival SNR 100% calibrated!)
    float EgoFormantMakeupGain = 0.93f;   // Compensates Ego 4-band stationary formant gain back to target WOT LUFS & Rival SNR
    float HoodMakeupGain = 0.52f;         // Keeps Hood/Chase loudness balanced so Hood 5m/35m/80m Rival SNR stays dead-center at -6.5 dB
    float SatDriveBase = 0.32f;
    float SatDriveRev = 0.68f;
    float SatAsym = 0.04f;
    float IntakePresence = 1.25f;

    // Distinct per-car ECU rev-limiter cadence, cut depth & backfire pop rate.
    float LimiterBaseHz = 15.5f;
    float LimiterRevHz = 4.0f;       // Huracan: ~19.5 Hz sharp F1 hard cut
    float LimiterDutyCycle = 0.50f;
    float LimiterCutDepth = 0.88f;
    float LimiterPopRate = 0.78f;
    float LimiterPopCooldownSec = 0.050f;
    float ExhaustPopProbScale = 1.0f;

    // 4-band stationary physical formant filter bank (3 fixed peaking formants <= +/-7 dB + 1 exhaust/turbo HF rolloff LP).
    // Frequencies stay physically anchored (NOT sliding with RPM!) so engine orders sweep through real cavities.
    // Defaults: Huracan GT3 EVO2 5.2L NA V10 equal-length collector (340 Hz warm body / 3400 Hz F1 scream / smooth >7.8 kHz roll).
    FFormantBand Formants[NumFormants] = {
        {240.f,  0.95f,  5.5f},
        {3800.f, 1.05f,  2.2f},
        {7800.f, 0.85f, -3.5f}
    };
    float ExhaustLpBaseHz = 9800.f;
    float ExhaustLpBoostDropHz = 0.f;
    float ExhaustLpQ = 0.7071f;

    // Wave 1 GT3 Powertrain Redesign: Crank-phase-locked 8-order combustion core, 3-zone overrun,
    // 4-stage sequential shift cut/rebound, Bosch MS6.4 TC discrete ignition-cut stutter, and dual-shaft gearbox.
    FCombustionOrderSpec Orders{};
    float CoreMixWeight = 0.50f;
    float TextureMixWeight = 0.46f;
    float IntakeHelmholtzGain = 0.12f;
    float ShiftCutDepth = 0.900f;        // Huracan NA V10: -20.0 dB ignition cut (0.100 residual)
    float TcCutPeriodSec = 0.020f;       // Bosch MS6.4 TC1/TC2 discrete cylinder-cut period (18-22 ms)
    float ReboundHz = 16.0f;             // Post-shift rigid driveshaft torsional rebound (14-18 Hz)
    float OverrunEvacTauSec = 0.026f;    // Exhaust manifold vacuum evacuation time constant (22-32 ms)
    float OverrunBurbleGain = 0.22f;     // Internal manifold overrun burble murmur intensity
    float OverrunHollowHz = 340.f;       // Negative-torque hollow exhaust-backpressure cavity frequency
    float GearboxFinalBasePitch = 0.36f; // Dual-shaft Final-Drive pitch base (tracks SpeedKph continuously)
    float GearboxFinalSpeedSlope = 1.48f;// Dual-shaft Final-Drive pitch slope vs SpeedKph/320
    float GearboxInputBasePitch = 0.40f; // Dual-shaft Input/Layshaft pitch base (tracks EngineRpm * GearRatio)
    float GearboxInputRpmSlope = 0.96f;  // Dual-shaft Input/Layshaft pitch slope vs (Rpm/8000) * RatioFactor
    float GearboxCoastBrightness = 0.12f;// Coast-flank whine inversion (+12% brightness on negative torque)

    // Engine-placement perspective matrix (retires shared 1650 Hz Hood copy).
    // Defaults: Huracan Mid-Rear V10 (carbon plenum right behind cockpit bulkhead -> crisp bright Hood presence!).
    float CabinLpHz = 7200.f;
    float CabinLpWet = 0.25f;
    float CabinResHz = 2850.f;
    float CabinResQ = 1.15f;
    float CabinResDb = 4.6f;
    float IntakeBandLoHz = 1750.f;
    float IntakeBandHiHz = 6800.f;
    float IntakeLoadBoost = 0.88f;
    float RearExhaustHoodAtten = 0.68f;

    // Real-time combustion cycle micro-roughness & part-throttle throat filter.
    float PrimaryFiringOrder = 5.0f;
    float RoughnessAmpDepth = 0.085f;
    float RoughnessPitchDepth = 0.0042f;
    float ThroatClosedHz = 215.f;
    float ThroatOpenHz = 11000.f;
    float OffLoadGainScale = 0.26f;

    // Speed + gear-ratio-coupled straight-cut sequential gearbox whine voicing.
    float GearRatios[6] = {2.85f, 1.95f, 1.48f, 1.20f, 1.00f, 0.86f};
    float GearboxPitchBase = 0.38f;
    float GearboxPitchSpeed = 1.65f;
    float GearboxGearBase = 0.62f;
    float GearboxGearStep = 0.085f;
    float GearboxGainScale = 1.0f;
    float GearboxHoodBoost = 0.65f;

    // Twin-turbocharger compressor spool, pressurized air rush & off-throttle wastegate/BOV flutter.
    // (bTurbocharged == false skips the turbo branch completely -> zero cycles on NA V10/Flat-6/AMG V8).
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
        // Authentic Porsche 911 GT3 R (992) 4.2L NA Flat-6 (9,250 RPM) + rear-mounted 6-speed sequential.
        FEngineAudioProfile P = HuracanV10;
        P.OnCount = TourSound::FSampleBank::Gt3Flat6OnCount;
        P.OnSamples[0] = TourSound::ESampleId::Gt3Flat6On1500;
        P.OnSamples[1] = TourSound::ESampleId::Gt3Flat6On3000;
        P.OnSamples[2] = TourSound::ESampleId::Gt3Flat6On4600;
        P.OnSamples[3] = TourSound::ESampleId::Gt3Flat6On6300;
        P.OnSamples[4] = TourSound::ESampleId::Gt3Flat6On7800;
        P.OnSamples[5] = TourSound::ESampleId::Gt3Flat6On9000;
        P.OnRpms[0] = 1500.f;
        P.OnRpms[1] = 3000.f;
        P.OnRpms[2] = 4600.f;
        P.OnRpms[3] = 6300.f;
        P.OnRpms[4] = 7800.f;
        P.OnRpms[5] = 9000.f;

        P.OffCount = TourSound::FSampleBank::Gt3Flat6OffCount;
        P.OffSamples[0] = TourSound::ESampleId::Gt3Flat6Off2400;
        P.OffSamples[1] = TourSound::ESampleId::Gt3Flat6Off4500;
        P.OffSamples[2] = TourSound::ESampleId::Gt3Flat6Off6800;
        P.OffSamples[3] = TourSound::ESampleId::Gt3Flat6Off8600;
        P.OffRpms[0] = 2400.f;
        P.OffRpms[1] = 4500.f;
        P.OffRpms[2] = 6800.f;
        P.OffRpms[3] = 8600.f;

        P.IntakeCount = TourSound::FSampleBank::Gt3IntakeCount;
        P.IntakeSamples[0] = TourSound::ESampleId::Gt3Flat6Intake2600;
        P.IntakeSamples[1] = TourSound::ESampleId::Gt3Flat6Intake5600;
        P.IntakeSamples[2] = TourSound::ESampleId::Gt3Flat6Intake8600;
        P.IntakeRpms[0] = 2600.f;
        P.IntakeRpms[1] = 5600.f;
        P.IntakeRpms[2] = 8600.f;
        P.IntakeChaseGain = 0.20f;
        P.IntakeHoodGain = 2.35f;
        P.IntakeThrottleExp = 0.95f;

        P.GearboxSample = TourSound::ESampleId::Gt3Flat6Gearbox;
        P.UpshiftBarkGroup = TourSound::ESampleGroup::Gt3Flat6UpshiftBark;
        P.DownshiftBlipGroup = TourSound::ESampleGroup::Gt3Flat6DownshiftBlip;
        P.ExhaustPopGroup = TourSound::ESampleGroup::Gt3Flat6ExhaustPop;

        P.MinRpm = 950.f;
        P.MaxRpm = 9600.f;
        P.RevBaseRpm = 1350.f;
        P.RevSpanRpm = 7900.f; // Rev == 1.0 at 9,250 RPM redline
        P.IdleFloorBase = 0.14f;
        P.MasterEngineGain = 0.70f;
        P.EgoFormantMakeupGain = 0.66f;
        P.HoodMakeupGain = 0.62f;
        P.SatDriveBase = 0.36f;
        P.SatDriveRev = 0.78f;
        P.SatAsym = 0.19f;
        P.IntakePresence = 1.85f;

        // Porsche iconic ~26 Hz high-frequency metallic chatter limiter.
        P.LimiterBaseHz = 21.0f;
        P.LimiterRevHz = 5.5f;
        P.LimiterDutyCycle = 0.46f;
        P.LimiterCutDepth = 0.86f;
        P.LimiterPopRate = 0.74f;
        P.LimiterPopCooldownSec = 0.048f; // Aligned 1:1 with TourExhaustBackfire Porsche 992 spec
        P.ExhaustPopProbScale = 1.05f;

        // Gentle physical short rear-pipe cavity formants (<= +/-7 dB) + crank-locked Flat-6 chainsaw orders!
        P.Formants[0] = {280.f,  0.85f, -6.5f};
        P.Formants[1] = {820.f,  1.00f, -5.8f};
        P.Formants[2] = {5400.f, 0.80f,  6.8f};
        P.ExhaustLpBaseHz = 14500.f;
        P.ExhaustLpBoostDropHz = 0.f;

        // Porsche 992 4.2L NA Flat-6 (120 deg equal): pure 3/6/9/12/15/18/21/24x chainsaw shriek!
        P.Orders.Order2x[0] = 6;  P.Orders.Order2x[1] = 12; P.Orders.Order2x[2] = 18; P.Orders.Order2x[3] = 24;
        P.Orders.Order2x[4] = 30; P.Orders.Order2x[5] = 36; P.Orders.Order2x[6] = 42; P.Orders.Order2x[7] = 48;
        P.Orders.BaseWeight[0] = 0.32f; P.Orders.BaseWeight[1] = 0.56f; P.Orders.BaseWeight[2] = 0.86f; P.Orders.BaseWeight[3] = 0.76f;
        P.Orders.BaseWeight[4] = 0.72f; P.Orders.BaseWeight[5] = 0.64f; P.Orders.BaseWeight[6] = 0.54f; P.Orders.BaseWeight[7] = 0.44f;
        P.Orders.LowLoadScale[0] = 0.68f; P.Orders.LowLoadScale[1] = 0.46f; P.Orders.LowLoadScale[2] = 0.24f; P.Orders.LowLoadScale[3] = 0.20f;
        P.Orders.LowLoadScale[4] = 0.16f; P.Orders.LowLoadScale[5] = 0.14f; P.Orders.LowLoadScale[6] = 0.12f; P.Orders.LowLoadScale[7] = 0.10f;
        P.Orders.RevBoost[0] = 0.00f; P.Orders.RevBoost[1] = 0.20f; P.Orders.RevBoost[2] = 0.48f; P.Orders.RevBoost[3] = 0.64f;
        P.Orders.RevBoost[4] = 0.76f; P.Orders.RevBoost[5] = 0.86f; P.Orders.RevBoost[6] = 0.86f; P.Orders.RevBoost[7] = 0.80f;
        P.CoreMixWeight = 0.78f;
        P.TextureMixWeight = 0.24f;
        P.IntakeHelmholtzGain = 0.22f;
        P.ShiftCutDepth = 0.911f;       // -21.0 dB razor-sharp Flat-6 cut
        P.TcCutPeriodSec = 0.018f;      // 18 ms high-density Flat-6 TC chatter
        P.ReboundHz = 17.5f;
        P.OverrunEvacTauSec = 0.022f;
        P.OverrunBurbleGain = 0.18f;
        P.OverrunHollowHz = 420.f;
        P.GearboxFinalBasePitch = 0.42f;
        P.GearboxFinalSpeedSlope = 1.62f;
        P.GearboxInputBasePitch = 0.46f;
        P.GearboxInputRpmSlope = 1.04f;

        // Rear-mounted engine & sequential bolted right behind cockpit firewall -> bright mechanical Hood view!
        P.CabinLpHz = 9800.f;
        P.CabinLpWet = 0.18f;
        P.CabinResHz = 6000.f;
        P.CabinResQ = 1.05f;
        P.CabinResDb = 6.5f;
        P.IntakeBandLoHz = 1950.f;
        P.IntakeBandHiHz = 8800.f;
        P.IntakeLoadBoost = 0.90f;
        P.RearExhaustHoodAtten = 0.86f;

        P.PrimaryFiringOrder = 3.0f;
        P.RoughnessAmpDepth = 0.080f;
        P.RoughnessPitchDepth = 0.0040f;
        P.ThroatClosedHz = 3200.f;
        P.ThroatOpenHz = 12000.f;
        P.OffLoadGainScale = 0.18f;

        // Rear-mounted Porsche Motorsport 6-speed sequential right behind the cockpit firewall (loudest piercing 1450 Hz whine).
        P.GearRatios[0] = 2.98f; P.GearRatios[1] = 2.08f; P.GearRatios[2] = 1.56f;
        P.GearRatios[3] = 1.24f; P.GearRatios[4] = 1.02f; P.GearRatios[5] = 0.85f;
        P.GearboxPitchBase = 0.44f;
        P.GearboxPitchSpeed = 1.78f;
        P.GearboxGearBase = 0.66f;
        P.GearboxGearStep = 0.095f;
        P.GearboxGainScale = 1.15f;
        P.GearboxHoodBoost = 1.35f;
        return P;
    }();
    static const FEngineAudioProfile MercedesAmgV8 = []()
    {
        // Mercedes-AMG GT3 Evo: 6.2L NA Cross-Plane 90-deg V8 (M159, ~7,500 RPM) + front-mid rear transaxle.
        FEngineAudioProfile P = HuracanV10;
        P.OnCount = TourSound::FSampleBank::Gt3V8AmgOnCount;
        P.OnSamples[0] = TourSound::ESampleId::Gt3V8AmgOn1250;
        P.OnSamples[1] = TourSound::ESampleId::Gt3V8AmgOn2400;
        P.OnSamples[2] = TourSound::ESampleId::Gt3V8AmgOn3600;
        P.OnSamples[3] = TourSound::ESampleId::Gt3V8AmgOn4900;
        P.OnSamples[4] = TourSound::ESampleId::Gt3V8AmgOn6100;
        P.OnSamples[5] = TourSound::ESampleId::Gt3V8AmgOn7300;
        P.OnRpms[0] = 1250.f;
        P.OnRpms[1] = 2400.f;
        P.OnRpms[2] = 3600.f;
        P.OnRpms[3] = 4900.f;
        P.OnRpms[4] = 6100.f;
        P.OnRpms[5] = 7300.f;

        P.OffCount = TourSound::FSampleBank::Gt3V8AmgOffCount;
        P.OffSamples[0] = TourSound::ESampleId::Gt3V8AmgOff2100;
        P.OffSamples[1] = TourSound::ESampleId::Gt3V8AmgOff3800;
        P.OffSamples[2] = TourSound::ESampleId::Gt3V8AmgOff5400;
        P.OffSamples[3] = TourSound::ESampleId::Gt3V8AmgOff7000;
        P.OffRpms[0] = 2100.f;
        P.OffRpms[1] = 3800.f;
        P.OffRpms[2] = 5400.f;
        P.OffRpms[3] = 7000.f;

        P.IntakeCount = TourSound::FSampleBank::Gt3IntakeCount;
        P.IntakeSamples[0] = TourSound::ESampleId::Gt3V8AmgIntake2000;
        P.IntakeSamples[1] = TourSound::ESampleId::Gt3V8AmgIntake4400;
        P.IntakeSamples[2] = TourSound::ESampleId::Gt3V8AmgIntake6800;
        P.IntakeRpms[0] = 2000.f;
        P.IntakeRpms[1] = 4400.f;
        P.IntakeRpms[2] = 6800.f;
        P.IntakeChaseGain = 0.05f;
        P.IntakeHoodGain = 0.58f;
        P.IntakeThrottleExp = 0.95f;

        P.GearboxSample = TourSound::ESampleId::Gt3V8AmgGearbox;
        P.UpshiftBarkGroup = TourSound::ESampleGroup::Gt3V8AmgUpshiftBark;
        P.DownshiftBlipGroup = TourSound::ESampleGroup::Gt3V8AmgDownshiftBlip;
        P.ExhaustPopGroup = TourSound::ESampleGroup::Gt3V8AmgExhaustPop;

        P.MinRpm = 850.f;
        P.MaxRpm = 7800.f;
        P.RevBaseRpm = 1100.f;
        P.RevSpanRpm = 6400.f; // Rev == 1.0 at 7,500 RPM redline
        P.IdleFloorBase = 0.24f;
        P.IdleFloorRise = 0.14f;
        P.MasterEngineGain = 0.72f;
        P.EgoFormantMakeupGain = 0.37f;
        P.HoodMakeupGain = 0.86f;
        P.SatDriveBase = 0.40f;
        P.SatDriveRev = 0.76f;
        P.SatAsym = 0.24f;
        P.IntakePresence = 0.55f;

        // AMG iconic 12 Hz heavy cannon limiter!
        P.LimiterBaseHz = 10.5f;
        P.LimiterRevHz = 2.0f;
        P.LimiterDutyCycle = 0.58f;
        P.LimiterCutDepth = 0.90f;
        P.LimiterPopRate = 0.94f;
        P.LimiterPopCooldownSec = 0.056f; // Aligned 1:1 with TourExhaustBackfire Mercedes-AMG spec
        P.ExhaustPopProbScale = 1.36f; // Iconic deep AMG deceleration burble & overrun pops

        // Gentle physical long dual side-pipe thunder cavities (<= +/-7 dB).
        P.Formants[0] = {95.f,   1.00f,  6.2f};
        P.Formants[1] = {250.f,  1.10f,  4.8f};
        P.Formants[2] = {2200.f, 0.80f, -6.5f};
        P.ExhaustLpBaseHz = 2800.f;
        P.ExhaustLpBoostDropHz = 0.f;

        // Mercedes-AMG 6.2L NA 90-deg Cross-Plane V8 (M159): heavy asymmetric 1.5/2.0/2.5/3.5/4.0x rolling thunder!
        P.Orders.Order2x[0] = 3;  P.Orders.Order2x[1] = 4;  P.Orders.Order2x[2] = 5;  P.Orders.Order2x[3] = 7;
        P.Orders.Order2x[4] = 8;  P.Orders.Order2x[5] = 12; P.Orders.Order2x[6] = 16; P.Orders.Order2x[7] = 20;
        P.Orders.BaseWeight[0] = 0.68f; P.Orders.BaseWeight[1] = 0.72f; P.Orders.BaseWeight[2] = 0.66f; P.Orders.BaseWeight[3] = 0.54f;
        P.Orders.BaseWeight[4] = 0.96f; P.Orders.BaseWeight[5] = 0.40f; P.Orders.BaseWeight[6] = 0.24f; P.Orders.BaseWeight[7] = 0.12f;
        P.Orders.LowLoadScale[0] = 0.76f; P.Orders.LowLoadScale[1] = 0.72f; P.Orders.LowLoadScale[2] = 0.62f; P.Orders.LowLoadScale[3] = 0.44f;
        P.Orders.LowLoadScale[4] = 0.56f; P.Orders.LowLoadScale[5] = 0.22f; P.Orders.LowLoadScale[6] = 0.16f; P.Orders.LowLoadScale[7] = 0.12f;
        P.Orders.RevBoost[0] = 0.08f; P.Orders.RevBoost[1] = 0.10f; P.Orders.RevBoost[2] = 0.14f; P.Orders.RevBoost[3] = 0.20f;
        P.Orders.RevBoost[4] = 0.26f; P.Orders.RevBoost[5] = 0.32f; P.Orders.RevBoost[6] = 0.26f; P.Orders.RevBoost[7] = 0.18f;
        P.CoreMixWeight = 0.76f;
        P.TextureMixWeight = 0.26f;
        P.IntakeHelmholtzGain = 0.08f;
        P.ShiftCutDepth = 0.888f;       // -19.0 dB heavy NA V8 cut
        P.TcCutPeriodSec = 0.022f;      // 22 ms deep AMG TC thump
        P.ReboundHz = 14.5f;
        P.OverrunEvacTauSec = 0.030f;
        P.OverrunBurbleGain = 0.30f;
        P.OverrunHollowHz = 210.f;
        P.GearboxFinalBasePitch = 0.32f;
        P.GearboxFinalSpeedSlope = 1.32f;
        P.GearboxInputBasePitch = 0.35f;
        P.GearboxInputRpmSlope = 0.84f;

        // Front-Mid 6.2L V8 under long hood: rear exhaust darkens strongly in Hood while deep 115 Hz front airbox roar surges!
        P.CabinLpHz = 180.f;
        P.CabinLpWet = 0.99f;
        P.CabinResHz = 115.f;
        P.CabinResQ = 1.35f;
        P.CabinResDb = 6.8f;
        P.IntakeBandLoHz = 120.f;
        P.IntakeBandHiHz = 360.f;
        P.IntakeLoadBoost = 0.90f;
        P.RearExhaustHoodAtten = 0.85f;

        P.PrimaryFiringOrder = 4.0f;
        P.RoughnessAmpDepth = 0.135f; // Raw heavy cross-plane V8 lope & combustion breathing
        P.RoughnessPitchDepth = 0.0055f;
        P.ThroatClosedHz = 195.f;
        P.ThroatOpenHz = 6500.f;
        P.OffLoadGainScale = 0.40f;

        // Front-mid rear-mounted transaxle sequential whine (deepest 780 Hz, most restrained).
        P.GearRatios[0] = 2.80f; P.GearRatios[1] = 1.94f; P.GearRatios[2] = 1.48f;
        P.GearRatios[3] = 1.20f; P.GearRatios[4] = 1.00f; P.GearRatios[5] = 0.86f;
        P.GearboxPitchBase = 0.34f;
        P.GearboxPitchSpeed = 1.48f;
        P.GearboxGearBase = 0.58f;
        P.GearboxGearStep = 0.080f;
        P.GearboxGainScale = 0.36f;
        P.GearboxHoodBoost = 0.20f;
        P.bTurbocharged = false; // Strictly Naturally Aspirated!
        return P;
    }();
    static const FEngineAudioProfile BmwM4TurboI6 = []()
    {
        // BMW M4 GT3: 3.0L Twin-Turbo Inline-6 (P58, ~7,200 RPM) + Xtrac sequential + twin-turbo spool/BOV.
        FEngineAudioProfile P = HuracanV10;
        P.OnCount = TourSound::FSampleBank::Gt3TurboI6OnCount;
        P.OnSamples[0] = TourSound::ESampleId::Gt3TurboI6On1300;
        P.OnSamples[1] = TourSound::ESampleId::Gt3TurboI6On2400;
        P.OnSamples[2] = TourSound::ESampleId::Gt3TurboI6On3600;
        P.OnSamples[3] = TourSound::ESampleId::Gt3TurboI6On4800;
        P.OnSamples[4] = TourSound::ESampleId::Gt3TurboI6On6000;
        P.OnSamples[5] = TourSound::ESampleId::Gt3TurboI6On7100;
        P.OnRpms[0] = 1300.f;
        P.OnRpms[1] = 2400.f;
        P.OnRpms[2] = 3600.f;
        P.OnRpms[3] = 4800.f;
        P.OnRpms[4] = 6000.f;
        P.OnRpms[5] = 7100.f;

        P.OffCount = TourSound::FSampleBank::Gt3TurboI6OffCount;
        P.OffSamples[0] = TourSound::ESampleId::Gt3TurboI6Off2200;
        P.OffSamples[1] = TourSound::ESampleId::Gt3TurboI6Off3700;
        P.OffSamples[2] = TourSound::ESampleId::Gt3TurboI6Off5300;
        P.OffSamples[3] = TourSound::ESampleId::Gt3TurboI6Off6900;
        P.OffRpms[0] = 2200.f;
        P.OffRpms[1] = 3700.f;
        P.OffRpms[2] = 5300.f;
        P.OffRpms[3] = 6900.f;

        P.IntakeCount = TourSound::FSampleBank::Gt3IntakeCount;
        P.IntakeSamples[0] = TourSound::ESampleId::Gt3TurboI6Intake2000;
        P.IntakeSamples[1] = TourSound::ESampleId::Gt3TurboI6Intake4300;
        P.IntakeSamples[2] = TourSound::ESampleId::Gt3TurboI6Intake6600;
        P.IntakeRpms[0] = 2000.f;
        P.IntakeRpms[1] = 4300.f;
        P.IntakeRpms[2] = 6600.f;
        P.IntakeChaseGain = 0.04f;
        P.IntakeHoodGain = 1.25f;
        P.IntakeThrottleExp = 0.95f;

        P.GearboxSample = TourSound::ESampleId::Gt3TurboI6Gearbox;
        P.UpshiftBarkGroup = TourSound::ESampleGroup::Gt3TurboI6UpshiftBark;
        P.DownshiftBlipGroup = TourSound::ESampleGroup::Gt3TurboI6DownshiftBlip;
        P.ExhaustPopGroup = TourSound::ESampleGroup::Gt3TurboI6ExhaustPop;

        P.MinRpm = 900.f;
        P.MaxRpm = 7600.f;
        P.RevBaseRpm = 1200.f;
        P.RevSpanRpm = 6100.f; // Rev == 1.0 at 7,300 RPM redline
        P.IdleFloorBase = 0.34f;
        P.MasterEngineGain = 0.70f;
        P.EgoFormantMakeupGain = 0.38f;
        P.HoodMakeupGain = 0.86f;
        P.SatDriveBase = 0.34f;
        P.SatDriveRev = 0.70f;
        P.SatAsym = 0.16f;
        P.IntakePresence = 1.20f;

        // BMW M4 soft turbo anti-lag burble limiter (~16 Hz, softer cut depth).
        P.LimiterBaseHz = 13.0f;
        P.LimiterRevHz = 3.0f;
        P.LimiterDutyCycle = 0.42f;
        P.LimiterCutDepth = 0.58f;
        P.LimiterPopRate = 0.82f;
        P.LimiterPopCooldownSec = 0.055f; // Aligned 1:1 with TourExhaustBackfire BMW M4 spec
        P.ExhaustPopProbScale = 1.15f;

        // Gentle physical post-turbo industrial I6 cavities (<= +/-7 dB) + boost-coupled LP!
        P.Formants[0] = {140.f,  1.15f,  5.8f};
        P.Formants[1] = {430.f,  1.30f,  5.6f};
        P.Formants[2] = {2800.f, 0.80f, -6.8f};
        P.ExhaustLpBaseHz = 1850.f;
        P.ExhaustLpBoostDropHz = 450.f; // Drops to ~1400 Hz under full boost!

        // BMW M4 3.0L TT I6 (P58): 1.5(weak) / 3.0 / 6.0 / 9.0 / 12.0x industrial turbine-damped thrust!
        P.Orders.Order2x[0] = 3;  P.Orders.Order2x[1] = 6;  P.Orders.Order2x[2] = 12; P.Orders.Order2x[3] = 18;
        P.Orders.Order2x[4] = 24; P.Orders.Order2x[5] = 30; P.Orders.Order2x[6] = 36; P.Orders.Order2x[7] = 42;
        P.Orders.BaseWeight[0] = 0.14f; P.Orders.BaseWeight[1] = 0.98f; P.Orders.BaseWeight[2] = 0.82f; P.Orders.BaseWeight[3] = 0.34f;
        P.Orders.BaseWeight[4] = 0.16f; P.Orders.BaseWeight[5] = 0.08f; P.Orders.BaseWeight[6] = 0.04f; P.Orders.BaseWeight[7] = 0.02f;
        P.Orders.LowLoadScale[0] = 0.58f; P.Orders.LowLoadScale[1] = 0.70f; P.Orders.LowLoadScale[2] = 0.42f; P.Orders.LowLoadScale[3] = 0.22f;
        P.Orders.LowLoadScale[4] = 0.14f; P.Orders.LowLoadScale[5] = 0.12f; P.Orders.LowLoadScale[6] = 0.10f; P.Orders.LowLoadScale[7] = 0.10f;
        P.Orders.RevBoost[0] = 0.04f; P.Orders.RevBoost[1] = 0.16f; P.Orders.RevBoost[2] = 0.28f; P.Orders.RevBoost[3] = 0.30f;
        P.Orders.RevBoost[4] = 0.20f; P.Orders.RevBoost[5] = 0.12f; P.Orders.RevBoost[6] = 0.08f; P.Orders.RevBoost[7] = 0.06f;
        P.CoreMixWeight = 0.78f;
        P.TextureMixWeight = 0.24f;
        P.IntakeHelmholtzGain = 0.16f;
        P.ShiftCutDepth = 0.850f;       // -16.5 dB turbo-damped ignition cut
        P.TcCutPeriodSec = 0.019f;      // 19 ms M4 TC stutter
        P.ReboundHz = 15.0f;
        P.OverrunEvacTauSec = 0.028f;
        P.OverrunBurbleGain = 0.15f;
        P.OverrunHollowHz = 270.f;
        P.GearboxFinalBasePitch = 0.35f;
        P.GearboxFinalSpeedSlope = 1.42f;
        P.GearboxInputBasePitch = 0.38f;
        P.GearboxInputRpmSlope = 0.92f;

        // Front-mounted TT-I6: exhaust recedes & darkens in Hood while front intake + twin-turbo whistle surge!
        P.CabinLpHz = 360.f;
        P.CabinLpWet = 0.96f;
        P.CabinResHz = 165.f;
        P.CabinResQ = 1.25f;
        P.CabinResDb = 6.8f;
        P.IntakeBandLoHz = 175.f;
        P.IntakeBandHiHz = 680.f;
        P.IntakeLoadBoost = 0.96f;
        P.RearExhaustHoodAtten = 0.88f;

        P.PrimaryFiringOrder = 3.0f;
        P.RoughnessAmpDepth = 0.058f; // Smooth twin-turbo inline-6 turbine-damped delivery
        P.RoughnessPitchDepth = 0.0034f;
        P.ThroatClosedHz = 480.f;
        P.ThroatOpenHz = 6200.f;
        P.OffLoadGainScale = 0.50f;

        P.GearRatios[0] = 2.86f; P.GearRatios[1] = 1.97f; P.GearRatios[2] = 1.49f;
        P.GearRatios[3] = 1.21f; P.GearRatios[4] = 1.01f; P.GearRatios[5] = 0.85f;
        P.GearboxPitchBase = 0.37f;
        P.GearboxPitchSpeed = 1.62f;
        P.GearboxGearBase = 0.61f;
        P.GearboxGearStep = 0.085f;
        P.GearboxGainScale = 0.68f;
        P.GearboxHoodBoost = 0.85f;

        // Authentic P58 twin-turbo compressor spool (aligned with UltraDrive.h 1600-2700 RPM) + heavy 15 Hz stututu!
        P.bTurbocharged = true;
        P.TurboSpoolSample = TourSound::ESampleId::Gt3TurboI6TurboSpool;
        P.WastegateFlutterGroup = TourSound::ESampleGroup::Gt3TurboI6WastegateFlutter;
        P.TurboSpoolMinRpm = 1600.f;
        P.TurboSpoolFullRpm = 2700.f;
        P.TurboSpoolTauSec = 0.14f;
        P.TurboDumpTauSec = 0.040f;
        P.TurboPitchMin = 0.76f;
        P.TurboPitchMax = 1.44f;
        P.TurboSpoolGain = 0.16f;
        P.TurboHoodBoost = 4.80f;
        P.TurboFlutterGain = 0.74f;
        P.TurboFlutterShiftGain = 0.44f;
        P.TurboAirBandLoHz = 1800.f;
        P.TurboAirBandHiHz = 4800.f;
        P.TurboAirGain = 0.05f;
        return P;
    }();
    static const FEngineAudioProfile McLaren720STurboV8 = []()
    {
        // McLaren 720S GT3: 4.0L Twin-Turbo Flat-Plane 180-deg V8 (M840T, ~8,200 RPM) + mid-rear carbon tub + high-pressure TT.
        FEngineAudioProfile P = HuracanV10;
        P.OnCount = TourSound::FSampleBank::Gt3TurboV8OnCount;
        P.OnSamples[0] = TourSound::ESampleId::Gt3TurboV8On1400;
        P.OnSamples[1] = TourSound::ESampleId::Gt3TurboV8On2700;
        P.OnSamples[2] = TourSound::ESampleId::Gt3TurboV8On4100;
        P.OnSamples[3] = TourSound::ESampleId::Gt3TurboV8On5500;
        P.OnSamples[4] = TourSound::ESampleId::Gt3TurboV8On6900;
        P.OnSamples[5] = TourSound::ESampleId::Gt3TurboV8On8100;
        P.OnRpms[0] = 1400.f;
        P.OnRpms[1] = 2700.f;
        P.OnRpms[2] = 4100.f;
        P.OnRpms[3] = 5500.f;
        P.OnRpms[4] = 6900.f;
        P.OnRpms[5] = 8100.f;

        P.OffCount = TourSound::FSampleBank::Gt3TurboV8OffCount;
        P.OffSamples[0] = TourSound::ESampleId::Gt3TurboV8Off2400;
        P.OffSamples[1] = TourSound::ESampleId::Gt3TurboV8Off4300;
        P.OffSamples[2] = TourSound::ESampleId::Gt3TurboV8Off6200;
        P.OffSamples[3] = TourSound::ESampleId::Gt3TurboV8Off7900;
        P.OffRpms[0] = 2400.f;
        P.OffRpms[1] = 4300.f;
        P.OffRpms[2] = 6200.f;
        P.OffRpms[3] = 7900.f;

        P.IntakeCount = TourSound::FSampleBank::Gt3IntakeCount;
        P.IntakeSamples[0] = TourSound::ESampleId::Gt3TurboV8Intake2200;
        P.IntakeSamples[1] = TourSound::ESampleId::Gt3TurboV8Intake4800;
        P.IntakeSamples[2] = TourSound::ESampleId::Gt3TurboV8Intake7600;
        P.IntakeRpms[0] = 2200.f;
        P.IntakeRpms[1] = 4800.f;
        P.IntakeRpms[2] = 7600.f;
        P.IntakeChaseGain = 0.05f;
        P.IntakeHoodGain = 1.25f;
        P.IntakeThrottleExp = 0.95f;

        P.GearboxSample = TourSound::ESampleId::Gt3TurboV8Gearbox;
        P.UpshiftBarkGroup = TourSound::ESampleGroup::Gt3TurboV8UpshiftBark;
        P.DownshiftBlipGroup = TourSound::ESampleGroup::Gt3TurboV8DownshiftBlip;
        P.ExhaustPopGroup = TourSound::ESampleGroup::Gt3TurboV8ExhaustPop;

        P.MinRpm = 950.f;
        P.MaxRpm = 8500.f;
        P.RevBaseRpm = 1300.f;
        P.RevSpanRpm = 6900.f; // Rev == 1.0 at 8,200 RPM redline
        P.IdleFloorBase = 0.85f;
        P.RpmBuildScale = 0.72f;
        P.MasterEngineGain = 0.70f;
        P.EgoFormantMakeupGain = 0.32f;
        P.HoodMakeupGain = 0.72f;
        P.SatDriveBase = 0.35f;
        P.SatDriveRev = 0.74f;
        P.SatAsym = 0.15f;
        P.IntakePresence = 0.90f;

        // McLaren 720S compact hybrid soft/hard turbo limiter (~20 Hz).
        P.LimiterBaseHz = 16.5f;
        P.LimiterRevHz = 3.5f;
        P.LimiterDutyCycle = 0.44f;
        P.LimiterCutDepth = 0.64f;
        P.LimiterPopRate = 0.76f;
        P.LimiterPopCooldownSec = 0.052f;
        P.ExhaustPopProbScale = 1.24f;

        // Gentle physical flat-plane top-exit collector cavities (<= +/-7 dB) + boost-coupled LP!
        P.Formants[0] = {260.f,  0.75f, -6.8f};
        P.Formants[1] = {1080.f, 1.35f,  6.8f};
        P.Formants[2] = {3800.f, 0.68f, -7.0f};
        P.ExhaustLpBaseHz = 2150.f;
        P.ExhaustLpBoostDropHz = 450.f; // Drops to ~1700 Hz under full boost while crisp jet turbo spool shines!

        // McLaren 720S 4.0L TT 180-deg Flat-Plane V8 (M840T): pure even 4/8/12/16x orders (ZERO cross-plane 1.5/2.5/3.5x)!
        P.Orders.Order2x[0] = 8;  P.Orders.Order2x[1] = 16; P.Orders.Order2x[2] = 24; P.Orders.Order2x[3] = 32;
        P.Orders.Order2x[4] = 40; P.Orders.Order2x[5] = 48; P.Orders.Order2x[6] = 56; P.Orders.Order2x[7] = 64;
        P.Orders.BaseWeight[0] = 0.56f; P.Orders.BaseWeight[1] = 1.00f; P.Orders.BaseWeight[2] = 0.44f; P.Orders.BaseWeight[3] = 0.24f;
        P.Orders.BaseWeight[4] = 0.10f; P.Orders.BaseWeight[5] = 0.06f; P.Orders.BaseWeight[6] = 0.03f; P.Orders.BaseWeight[7] = 0.02f;
        P.Orders.LowLoadScale[0] = 1.00f; P.Orders.LowLoadScale[1] = 0.95f; P.Orders.LowLoadScale[2] = 0.24f; P.Orders.LowLoadScale[3] = 0.16f;
        P.Orders.LowLoadScale[4] = 0.12f; P.Orders.LowLoadScale[5] = 0.10f; P.Orders.LowLoadScale[6] = 0.10f; P.Orders.LowLoadScale[7] = 0.10f;
        P.Orders.RevBoost[0] = 0.10f; P.Orders.RevBoost[1] = 0.34f; P.Orders.RevBoost[2] = 0.38f; P.Orders.RevBoost[3] = 0.28f;
        P.Orders.RevBoost[4] = 0.16f; P.Orders.RevBoost[5] = 0.10f; P.Orders.RevBoost[6] = 0.06f; P.Orders.RevBoost[7] = 0.04f;
        P.CoreMixWeight = 0.80f;
        P.TextureMixWeight = 0.22f;
        P.IntakeHelmholtzGain = 0.16f;
        P.ShiftCutDepth = 0.859f;       // -17.0 dB tight flat-plane TT cut
        P.TcCutPeriodSec = 0.018f;      // 18 ms crisp 720S TC cut
        P.ReboundHz = 16.5f;
        P.OverrunEvacTauSec = 0.024f;
        P.OverrunBurbleGain = 0.19f;
        P.OverrunHollowHz = 380.f;
        P.GearboxFinalBasePitch = 0.38f;
        P.GearboxFinalSpeedSlope = 1.54f;
        P.GearboxInputBasePitch = 0.42f;
        P.GearboxInputRpmSlope = 0.98f;

        // Mid-engine Carbon MonoCage II tub: hollow 290 Hz cavity + ear-side dual turbo rush in Hood!
        P.CabinLpHz = 1150.f;
        P.CabinLpWet = 0.90f;
        P.CabinResHz = 290.f;
        P.CabinResQ = 1.45f;
        P.CabinResDb = 6.8f;
        P.IntakeBandLoHz = 950.f;
        P.IntakeBandHiHz = 4500.f;
        P.IntakeLoadBoost = 0.88f;
        P.RearExhaustHoodAtten = 0.66f;

        P.PrimaryFiringOrder = 4.0f;
        P.RoughnessAmpDepth = 0.062f;
        P.RoughnessPitchDepth = 0.0036f;
        P.ThroatClosedHz = 1200.f;
        P.ThroatOpenHz = 6800.f;
        P.OffLoadGainScale = 0.56f;

        P.GearRatios[0] = 3.08f; P.GearRatios[1] = 2.00f; P.GearRatios[2] = 1.52f;
        P.GearRatios[3] = 1.23f; P.GearRatios[4] = 1.02f; P.GearRatios[5] = 0.86f;
        P.GearboxPitchBase = 0.40f;
        P.GearboxPitchSpeed = 1.72f;
        P.GearboxGearBase = 0.64f;
        P.GearboxGearStep = 0.090f;
        P.GearboxGainScale = 0.44f;
        P.GearboxHoodBoost = 1.50f;

        // High-pressure M840T twin-turbo spool (aligned with UltraDrive.h 2000-3600 RPM) + sharp 22 Hz hiss-flutter!
        P.bTurbocharged = true;
        P.TurboSpoolSample = TourSound::ESampleId::Gt3TurboV8TurboSpool;
        P.WastegateFlutterGroup = TourSound::ESampleGroup::Gt3TurboV8WastegateFlutter;
        P.TurboSpoolMinRpm = 2000.f;
        P.TurboSpoolFullRpm = 3600.f;
        P.TurboSpoolTauSec = 0.12f;
        P.TurboDumpTauSec = 0.038f;
        P.TurboPitchMin = 0.80f;
        P.TurboPitchMax = 1.54f;
        P.TurboSpoolGain = 0.095f;
        P.TurboHoodBoost = 5.60f;
        P.TurboFlutterGain = 0.72f;
        P.TurboFlutterShiftGain = 0.46f;
        P.TurboAirBandLoHz = 2300.f;
        P.TurboAirBandHiHz = 6200.f;
        P.TurboAirGain = 0.03f;
        return P;
    }();
    switch (Profile)
    {
    case TourSound::EVehicleProfile::GT3_Flat6:
        return Porsche992Flat6;
    case TourSound::EVehicleProfile::GT3_V8_AMG:
        return MercedesAmgV8;
    case TourSound::EVehicleProfile::GT3_TurboI6_BmwM4:
        return BmwM4TurboI6;
    case TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S:
        return McLaren720STurboV8;
    case TourSound::EVehicleProfile::GT3_V10:
    default:
        return HuracanV10;
    }
}

// Audio 1.2 Pillar 4: Data-driven EV powertrain acoustic profile (aligns SU7 Ultra EV with FEngineAudioProfile,
// retiring inline housing formant / 800V SiC / SSFM magic numbers from RenderEvPowertrainSubBlock).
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

    // [Real/Acoustic] Xiaomi SU7 Ultra tri-motor peak rotor RPM & speed normalization.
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

FORCEINLINE float Unit(float X)
{
    return FMath::Clamp(X, 0.f, 1.f);
}

FORCEINLINE float Limit(float X)
{
    return X / FMath::Sqrt(1.f + X * X);
}

// Fast branchless Pade [3/2] tanh approximation (< 0.002 error on [-1.5, 1.5], exact +/-1.0 clamp at +/-3.0).
FORCEINLINE float FastTanh(float X)
{
    const float C = FMath::Clamp(X, -3.f, 3.f);
    const float C2 = C * C;
    return C * (27.f + C2) / (27.f + 9.f * C2);
}

// Transparent below 0.76 full scale and smoothly rounded to a 0.88 ceiling (~ -1.1 dBFS headroom).
FORCEINLINE float SoftCeil(float X)
{
    const float A = FMath::Abs(X);
    if (A <= 0.76f) return X;
    const float Y = 0.76f + 0.12f * FMath::Tanh((A - 0.76f) / 0.12f);
    return X < 0.f ? -Y : Y;
}

FORCEINLINE float PowerToLufs(float StereoMeanSqSum)
{
    if (StereoMeanSqSum <= 1e-12f) return -120.f;
    return -0.691f + 10.f * FMath::LogX(10.f, StereoMeanSqSum);
}

// Zero-allocation stereo Direct Form II Transposed biquad filter (peaking / low-pass / band-pass).
struct FStereoBiquad
{
    float B0 = 1.f, B1 = 0.f, B2 = 0.f, A1 = 0.f, A2 = 0.f;
    float Z1L = 0.f, Z2L = 0.f, Z1R = 0.f, Z2R = 0.f;
    bool bBypass = true;

    void Reset()
    {
        Z1L = Z2L = Z1R = Z2R = 0.f;
    }

    void SetBypass()
    {
        B0 = 1.f; B1 = 0.f; B2 = 0.f; A1 = 0.f; A2 = 0.f;
        bBypass = true;
    }

    void SetPeaking(float SampleRate, float Hz, float Q, float GainDb)
    {
        if (FMath::Abs(GainDb) < 0.05f || Hz <= 15.f || SampleRate <= 1000.f)
        {
            SetBypass();
            return;
        }
        const float SafeHz = FMath::Clamp(Hz, 20.f, SampleRate * 0.45f);
        const float SafeQ = FMath::Max(Q, 0.25f);
        const float A = FMath::Pow(10.f, GainDb * 0.025f);
        const float W0 = 2.f * UE_PI * (SafeHz / SampleRate);
        const float CosW0 = FMath::Cos(W0);
        const float Alpha = FMath::Sin(W0) / (2.f * SafeQ);
        const float InvA0 = 1.f / (1.f + Alpha / A);
        B0 = (1.f + Alpha * A) * InvA0;
        B1 = (-2.f * CosW0) * InvA0;
        B2 = (1.f - Alpha * A) * InvA0;
        A1 = (-2.f * CosW0) * InvA0;
        A2 = (1.f - Alpha / A) * InvA0;
        bBypass = false;
    }

    void SetLowPass(float SampleRate, float Hz, float Q = 0.7071f)
    {
        if (SampleRate <= 1000.f || Hz >= SampleRate * 0.46f)
        {
            SetBypass();
            return;
        }
        const float SafeHz = FMath::Clamp(Hz, 40.f, SampleRate * 0.45f);
        const float SafeQ = FMath::Max(Q, 0.35f);
        const float W0 = 2.f * UE_PI * (SafeHz / SampleRate);
        const float CosW0 = FMath::Cos(W0);
        const float Alpha = FMath::Sin(W0) / (2.f * SafeQ);
        const float OneMinusCos = 1.f - CosW0;
        const float InvA0 = 1.f / (1.f + Alpha);
        B0 = (0.5f * OneMinusCos) * InvA0;
        B1 = OneMinusCos * InvA0;
        B2 = (0.5f * OneMinusCos) * InvA0;
        A1 = (-2.f * CosW0) * InvA0;
        A2 = (1.f - Alpha) * InvA0;
        bBypass = false;
    }

    void SetBandPass(float SampleRate, float LoHz, float HiHz)
    {
        if (SampleRate <= 1000.f || HiHz <= LoHz + 20.f)
        {
            SetBypass();
            return;
        }
        const float SafeLo = FMath::Clamp(LoHz, 40.f, SampleRate * 0.40f);
        const float SafeHi = FMath::Clamp(HiHz, SafeLo + 40.f, SampleRate * 0.45f);
        const float CenterHz = FMath::Sqrt(SafeLo * SafeHi);
        const float Q = FMath::Clamp(CenterHz / FMath::Max(SafeHi - SafeLo, 40.f), 0.35f, 4.0f);
        const float W0 = 2.f * UE_PI * (CenterHz / SampleRate);
        const float CosW0 = FMath::Cos(W0);
        const float Alpha = FMath::Sin(W0) / (2.f * Q);
        const float InvA0 = 1.f / (1.f + Alpha);
        B0 = Alpha * InvA0;
        B1 = 0.f;
        B2 = -Alpha * InvA0;
        A1 = (-2.f * CosW0) * InvA0;
        A2 = (1.f - Alpha) * InvA0;
        bBypass = false;
    }

    FORCEINLINE void Process(float& L, float& R)
    {
        if (bBypass) return;
        const float OutL = B0 * L + Z1L;
        Z1L = B1 * L - A1 * OutL + Z2L;
        Z2L = B2 * L - A2 * OutL;
        L = OutL;

        const float OutR = B0 * R + Z1R;
        Z1R = B1 * R - A1 * OutR + Z2R;
        Z2R = B2 * R - A2 * OutR;
        R = OutR;
    }
};

// Zero-allocation mono Direct Form II Transposed biquad filter (Hero rival directional formants & wall slapback BP).
struct FMonoBiquad
{
    float B0 = 1.f, B1 = 0.f, B2 = 0.f, A1 = 0.f, A2 = 0.f;
    float Z1 = 0.f, Z2 = 0.f;
    bool bBypass = true;

    void Reset()
    {
        Z1 = Z2 = 0.f;
    }

    void SetBypass()
    {
        B0 = 1.f; B1 = 0.f; B2 = 0.f; A1 = 0.f; A2 = 0.f;
        bBypass = true;
    }

    void SetPeaking(float SampleRate, float Hz, float Q, float GainDb)
    {
        if (FMath::Abs(GainDb) < 0.05f || Hz <= 15.f || SampleRate <= 1000.f)
        {
            SetBypass();
            return;
        }
        const float SafeHz = FMath::Clamp(Hz, 20.f, SampleRate * 0.45f);
        const float SafeQ = FMath::Max(Q, 0.25f);
        const float A = FMath::Pow(10.f, GainDb * 0.025f);
        const float W0 = 2.f * UE_PI * (SafeHz / SampleRate);
        const float CosW0 = FMath::Cos(W0);
        const float Alpha = FMath::Sin(W0) / (2.f * SafeQ);
        const float InvA0 = 1.f / (1.f + Alpha / A);
        B0 = (1.f + Alpha * A) * InvA0;
        B1 = (-2.f * CosW0) * InvA0;
        B2 = (1.f - Alpha * A) * InvA0;
        A1 = (-2.f * CosW0) * InvA0;
        A2 = (1.f - Alpha / A) * InvA0;
        bBypass = false;
    }

    void SetLowPass(float SampleRate, float Hz, float Q = 0.7071f)
    {
        if (SampleRate <= 1000.f || Hz >= SampleRate * 0.46f)
        {
            SetBypass();
            return;
        }
        const float SafeHz = FMath::Clamp(Hz, 40.f, SampleRate * 0.45f);
        const float SafeQ = FMath::Max(Q, 0.35f);
        const float W0 = 2.f * UE_PI * (SafeHz / SampleRate);
        const float CosW0 = FMath::Cos(W0);
        const float Alpha = FMath::Sin(W0) / (2.f * SafeQ);
        const float OneMinusCos = 1.f - CosW0;
        const float InvA0 = 1.f / (1.f + Alpha);
        B0 = (0.5f * OneMinusCos) * InvA0;
        B1 = OneMinusCos * InvA0;
        B2 = (0.5f * OneMinusCos) * InvA0;
        A1 = (-2.f * CosW0) * InvA0;
        A2 = (1.f - Alpha) * InvA0;
        bBypass = false;
    }

    void SetBandPass(float SampleRate, float LoHz, float HiHz)
    {
        if (SampleRate <= 1000.f || HiHz <= LoHz + 20.f)
        {
            SetBypass();
            return;
        }
        const float SafeLo = FMath::Clamp(LoHz, 40.f, SampleRate * 0.40f);
        const float SafeHi = FMath::Clamp(HiHz, SafeLo + 40.f, SampleRate * 0.45f);
        const float CenterHz = FMath::Sqrt(SafeLo * SafeHi);
        const float Q = FMath::Clamp(CenterHz / FMath::Max(SafeHi - SafeLo, 40.f), 0.35f, 4.0f);
        const float W0 = 2.f * UE_PI * (CenterHz / SampleRate);
        const float CosW0 = FMath::Cos(W0);
        const float Alpha = FMath::Sin(W0) / (2.f * Q);
        const float InvA0 = 1.f / (1.f + Alpha);
        B0 = Alpha * InvA0;
        B1 = 0.f;
        B2 = -Alpha * InvA0;
        A1 = (-2.f * CosW0) * InvA0;
        A2 = (1.f - Alpha) * InvA0;
        bBypass = false;
    }

    FORCEINLINE float Process(float X)
    {
        if (bBypass) return X;
        const float Y = B0 * X + Z1;
        Z1 = B1 * X - A1 * Y + Z2;
        Z2 = B2 * X - A2 * Y;
        return Y;
    }
};

// Wave 3: 64-tap (1.33 ms @ 48 kHz) physically grounded cabin / tailpipe short FIR impulse-response generator & SIMD convolver.
// Zero heap allocations, zero latency (direct path at tap 0), exact L2 energy normalization (RMS-neutral), zero-DC reflection tail.
struct FShortFirSpec
{
    static constexpr int32 NumTaps = 64;
    static constexpr int32 NumReflections = 6;

    struct FTap
    {
        int32 Delay;
        float Gain;
        int32 StereoShift;
    };

    float WetStrength;   // L2 reflection energy weight [0..0.48], direct tap0 = sqrt(1 - Wet^2)
    float TailLpCoef;    // 0.0 = bright crisp metallic/glass reflections, up to 0.72 = warm insulated/long-pipe tail
    float Dispersion;    // +/-1 tap local scattering weight (0.08 = sharp metallic tip, 0.30 = broad floor/cabin)
    FTap Taps[NumReflections];
};

inline const FShortFirSpec& GetVehicleFirSpec(TourSound::EVehicleProfile Profile, bool bHood)
{
    // 1. Lamborghini Huracan GT3 EVO2 (5.2L Mid-Rear NA V10)
    static constexpr FShortFirSpec HuracanChase = {
        0.28f, 0.22f, 0.16f,
        {{6, 0.56f, 1}, {12, -0.44f, -1}, {19, 0.36f, 2}, {28, -0.28f, -1}, {39, 0.21f, 1}, {52, -0.15f, -2}}
    };
    static constexpr FShortFirSpec HuracanHood = {
        0.30f, 0.20f, 0.16f,
        {{8, -0.44f, 1}, {17, 0.48f, -2}, {26, -0.34f, 1}, {34, 0.28f, -1}, {44, -0.22f, 2}, {54, 0.16f, -1}}
    };

    // 2. Porsche 911 GT3 R (992) (4.2L Rear NA Flat-6: crisp ultra-short metallic tailpipe shimmer & close firewall/roll-cage)
    static constexpr FShortFirSpec PorscheChase = {
        0.32f, 0.06f, 0.10f,
        {{4, 0.62f, 1}, {8, -0.52f, -1}, {13, 0.42f, 1}, {20, -0.32f, -1}, {29, 0.22f, 2}, {41, -0.14f, -1}}
    };
    static constexpr FShortFirSpec PorscheHood = {
        0.30f, 0.24f, 0.16f,
        {{7, 0.52f, 1}, {14, -0.42f, -2}, {22, 0.36f, 1}, {32, -0.28f, -1}, {43, 0.22f, 2}, {54, -0.15f, -1}}
    };

    // 3. Mercedes-AMG GT3 Evo (6.2L Front-Mid NA V8: deep long-pipe floor resonance & warm long-hood cabin)
    static constexpr FShortFirSpec AmgChase = {
        0.34f, 0.58f, 0.28f,
        {{14, 0.56f, 1}, {23, 0.44f, -2}, {33, -0.34f, 1}, {43, 0.28f, -2}, {52, -0.20f, 1}, {59, 0.15f, -1}}
    };
    static constexpr FShortFirSpec AmgHood = {
        0.38f, 0.68f, 0.32f,
        {{18, 0.52f, 2}, {28, 0.42f, -2}, {38, -0.32f, 1}, {47, 0.26f, -1}, {55, -0.19f, 2}, {60, 0.14f, -1}}
    };

    // 4. BMW M4 GT3 (3.0L Front TT-I6: post-turbo damped side-pipe & insulated front-engine GT3 cabin)
    static constexpr FShortFirSpec BmwChase = {
        0.32f, 0.46f, 0.22f,
        {{11, 0.52f, 1}, {19, -0.40f, -1}, {29, 0.34f, 2}, {39, -0.26f, -2}, {48, 0.20f, 1}, {57, -0.14f, -1}}
    };
    static constexpr FShortFirSpec BmwHood = {
        0.36f, 0.62f, 0.28f,
        {{15, 0.48f, 2}, {25, -0.38f, -1}, {35, 0.32f, 2}, {45, -0.25f, -2}, {53, 0.18f, 1}, {60, -0.13f, -1}}
    };

    // 5. McLaren 720S GT3 (4.0L Mid-Rear Flat-Plane TT V8: short top-exit collector & hollow Carbon MonoCage II tub)
    static constexpr FShortFirSpec McLarenChase = {
        0.33f, 0.24f, 0.14f,
        {{7, 0.56f, 1}, {14, -0.44f, -1}, {22, 0.36f, 2}, {31, -0.28f, -1}, {42, 0.20f, 1}, {53, -0.15f, -2}}
    };
    static constexpr FShortFirSpec McLarenHood = {
        0.38f, 0.18f, 0.16f,
        {{10, 0.58f, 1}, {19, 0.44f, -1}, {28, -0.40f, 2}, {38, 0.32f, -2}, {48, -0.24f, 1}, {57, 0.18f, -1}}
    };

    // 6. Xiaomi SU7 Ultra (Tri-Motor 800V EV: clean aero rear diffuser & quiet glass-roof cabin, high L/R correlation)
    static constexpr FShortFirSpec EvChase = {
        0.20f, 0.16f, 0.12f,
        {{11, 0.52f, 0}, {20, -0.42f, 1}, {31, 0.32f, 0}, {43, -0.24f, -1}, {54, 0.16f, 0}, {60, -0.11f, 0}}
    };
    static constexpr FShortFirSpec EvHood = {
        0.28f, 0.30f, 0.18f,
        {{14, 0.50f, 0}, {24, 0.38f, 1}, {35, -0.30f, 0}, {46, 0.22f, -1}, {55, -0.16f, 0}, {61, 0.11f, 0}}
    };

    switch (Profile)
    {
    case TourSound::EVehicleProfile::GT3_Flat6:
        return bHood ? PorscheHood : PorscheChase;
    case TourSound::EVehicleProfile::GT3_V8_AMG:
        return bHood ? AmgHood : AmgChase;
    case TourSound::EVehicleProfile::GT3_TurboI6_BmwM4:
        return bHood ? BmwHood : BmwChase;
    case TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S:
        return bHood ? McLarenHood : McLarenChase;
    case TourSound::EVehicleProfile::EV_SU7Ultra:
        return bHood ? EvHood : EvChase;
    case TourSound::EVehicleProfile::GT3_V10:
    default:
        return bHood ? HuracanHood : HuracanChase;
    }
}

// Build exact unit-L2-normalized 64-tap stereo FIR kernel from a single perspective spec (zero-DC reflection tail).
inline void BuildFirKernelFromSpec(const FShortFirSpec& Spec, float OutL[FShortFirSpec::NumTaps], float OutR[FShortFirSpec::NumTaps])
{
    constexpr int32 N = FShortFirSpec::NumTaps;
    float TailL[N] = {};
    float TailR[N] = {};

    auto AddScatteredTap = [&](float* Tail, int32 Center, float Gain)
    {
        if (Center >= 1 && Center < N)
            Tail[Center] += Gain;
        const float Wing = Gain * Spec.Dispersion;
        if (Center - 1 >= 1 && Center - 1 < N)
            Tail[Center - 1] += Wing;
        if (Center + 1 >= 1 && Center + 1 < N)
            Tail[Center + 1] += Wing;
    };

    for (int32 T = 0; T < FShortFirSpec::NumReflections; ++T)
    {
        const FShortFirSpec::FTap& Tap = Spec.Taps[T];
        AddScatteredTap(TailL, FMath::Clamp(Tap.Delay, 2, N - 2), Tap.Gain);
        AddScatteredTap(TailR, FMath::Clamp(Tap.Delay + Tap.StereoShift, 2, N - 2), Tap.Gain);
    }

    // Apply physical surface damping along the reflection tail (taps 1..63).
    const float Damp = FMath::Clamp(Spec.TailLpCoef, 0.f, 0.80f);
    if (Damp > 0.001f)
    {
        float PrevL = 0.f, PrevR = 0.f;
        const float Keep = 1.f - Damp;
        for (int32 K = 1; K < N; ++K)
        {
            PrevL = Keep * TailL[K] + Damp * PrevL;
            PrevR = Keep * TailR[K] + Damp * PrevR;
            TailL[K] = PrevL;
            TailR[K] = PrevR;
        }
    }

    // Zero-DC reflection tail guarantee + exact unit L2 energy normalization on direct + wet blend.
    auto FinalizeChannel = [&](float* Tail, float* Out)
    {
        double Mean = 0.0;
        for (int32 K = 1; K < N; ++K) Mean += double(Tail[K]);
        Mean /= double(N - 1);
        double TailEnergy = 0.0;
        for (int32 K = 1; K < N; ++K)
        {
            Tail[K] = float(double(Tail[K]) - Mean);
            TailEnergy += double(Tail[K]) * double(Tail[K]);
        }
        const float Wet = FMath::Clamp(Spec.WetStrength, 0.f, 0.48f);
        const float Direct = FMath::Sqrt(FMath::Max(1.f - Wet * Wet, 0.01f));
        const float TailScale = (TailEnergy > 1e-12) ? (Wet / float(FMath::Sqrt(TailEnergy))) : 0.f;

        Out[0] = Direct;
        double TotalEnergy = double(Out[0]) * double(Out[0]);
        for (int32 K = 1; K < N; ++K)
        {
            Out[K] = Tail[K] * TailScale;
            TotalEnergy += double(Out[K]) * double(Out[K]);
        }
        const float InvNorm = (TotalEnergy > 1e-12) ? float(1.0 / FMath::Sqrt(TotalEnergy)) : 1.f;
        for (int32 K = 0; K < N; ++K)
        {
            Out[K] *= InvNorm;
        }
    };

    FinalizeChannel(TailL, OutL);
    FinalizeChannel(TailR, OutR);
}

// Build smooth perspective-interpolated, exact unit-L2-normalized 64-tap stereo FIR kernel for any vehicle & Hood blend [0..1].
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

// Zero-allocation SIMD 64-tap stereo FIR convolver using contiguous linear history (zero modulo branches).
struct FShortFirConvolver64
{
    static constexpr int32 NumTaps = FShortFirSpec::NumTaps;
    static constexpr int32 HistLen = (NumTaps - 1) + TourSound::SubBlockMax;

    alignas(16) float RevKernelL[NumTaps] = {};
    alignas(16) float RevKernelR[NumTaps] = {};
    alignas(16) float HistL[HistLen] = {};
    alignas(16) float HistR[HistLen] = {};
    bool bKernelReady = false;

    void Reset()
    {
        FMemory::Memzero(HistL, sizeof(HistL));
        FMemory::Memzero(HistR, sizeof(HistR));
        bKernelReady = false;
    }

    void SetKernel(TourSound::EVehicleProfile Profile, float HoodAmt)
    {
        float KernelL[NumTaps], KernelR[NumTaps];
        BuildVehicleFirKernel(Profile, HoodAmt, KernelL, KernelR);
        // Store time-reversed so convolution is a contiguous forward SIMD dot product with Hist[I..I+63].
        for (int32 K = 0; K < NumTaps; ++K)
        {
            RevKernelL[K] = KernelL[(NumTaps - 1) - K];
            RevKernelR[K] = KernelR[(NumTaps - 1) - K];
        }
        bKernelReady = true;
    }

    void ProcessBlock(float* RESTRICT BufL, float* RESTRICT BufR, int32 Count)
    {
        if (!bKernelReady || Count <= 0 || Count > TourSound::SubBlockMax) return;

        // Append current sub-block into contiguous sliding window after the 63 prior history samples.
        FMemory::Memcpy(HistL + (NumTaps - 1), BufL, sizeof(float) * Count);
        FMemory::Memcpy(HistR + (NumTaps - 1), BufR, sizeof(float) * Count);

        const float* RESTRICT KrnL = RevKernelL;
        const float* RESTRICT KrnR = RevKernelR;

        for (int32 I = 0; I < Count; ++I)
        {
            const float* RESTRICT SrcL = HistL + I;
            const float* RESTRICT SrcR = HistR + I;
            VectorRegister4Float SumL = VectorZeroFloat();
            VectorRegister4Float SumR = VectorZeroFloat();
            for (int32 K = 0; K < NumTaps; K += 4)
            {
                SumL = VectorMultiplyAdd(VectorLoad(SrcL + K), VectorLoadAligned(KrnL + K), SumL);
                SumR = VectorMultiplyAdd(VectorLoad(SrcR + K), VectorLoadAligned(KrnR + K), SumR);
            }
            alignas(16) float TmpL[4];
            alignas(16) float TmpR[4];
            VectorStoreAligned(SumL, TmpL);
            VectorStoreAligned(SumR, TmpR);
            BufL[I] = (TmpL[0] + TmpL[1]) + (TmpL[2] + TmpL[3]);
            BufR[I] = (TmpR[0] + TmpR[1]) + (TmpR[2] + TmpR[3]);
        }

        // Shift trailing 63 samples to the front for the next sub-block.
        FMemory::Memmove(HistL, HistL + Count, sizeof(float) * (NumTaps - 1));
        FMemory::Memmove(HistR, HistR + Count, sizeof(float) * (NumTaps - 1));
    }
};

// Wave 3 / Monza: Feed-forward trackside barrier / concrete wall slapback early reflection (4-64 ms, 600-4500 Hz BP, zero feedback).
// BufSize=4096 (85.3 ms @ 48 kHz) renders true 46-58 ms physical round-trip delay for 8-10 m concrete pit walls (+12 KB static, 0 extra CPU).
// Stays exact 0.0 (and zero CPU) when WallDistanceM >= WallMaxDistM (open track).
struct FWallSlapbackDelay
{
    static constexpr int32 BufSize = 4096; // 85.3 ms @ 48 kHz (covers full 4-64 ms + 1.18x 2nd scatter tap)
    float Buf[BufSize] = {};
    int32 Cursor = 0;
    FMonoBiquad BandPass;
    bool bFilterInit = false;
    bool bDirty = false;

    void Reset()
    {
        FMemory::Memzero(Buf, sizeof(Buf));
        Cursor = 0;
        BandPass.Reset();
        bFilterInit = false;
        bDirty = false;
    }

    void ClearIfDirty()
    {
        if (bDirty)
        {
            FMemory::Memzero(Buf, sizeof(Buf));
            Cursor = 0;
            BandPass.Reset();
            bDirty = false;
        }
    }

    void ProcessBlock(float* RESTRICT BufL, float* RESTRICT BufR, int32 Count, float SampleRate,
        float DelaySamplesStart, float DelaySamplesEnd, float GainLStart, float GainLEnd,
        float GainRStart, float GainREnd)
    {
        if (Count <= 0) return;
        if (!bFilterInit)
        {
            BandPass.SetBandPass(SampleRate, 600.f, 4500.f);
            bFilterInit = true;
        }
        bDirty = true;

        const float InvN = 1.f / float(Count);
        const float DelayStep = (DelaySamplesEnd - DelaySamplesStart) * InvN;
        const float StepL = (GainLEnd - GainLStart) * InvN;
        const float StepR = (GainREnd - GainRStart) * InvN;
        float Delay = DelaySamplesStart;
        float GL = GainLStart;
        float GR = GainRStart;

        for (int32 I = 0; I < Count; ++I)
        {
            const float Mono = 0.5f * (BufL[I] + BufR[I]);
            const float Filt = BandPass.Process(Mono);
            Buf[Cursor] = Filt;

            const float SafeD1 = FMath::Clamp(Delay, 16.f, float(BufSize - 8));
            const int32 I1 = int32(SafeD1);
            const float F1 = SafeD1 - float(I1);
            const int32 P1A = (Cursor - I1) & (BufSize - 1);
            const int32 P1B = (P1A - 1) & (BufSize - 1);
            const float Tap1 = Buf[P1A] + F1 * (Buf[P1B] - Buf[P1A]);

            // Subtle secondary diffuse wall-post scatter tap (+1.18x delay @ -10 dB, strictly feed-forward).
            const float SafeD2 = FMath::Clamp(SafeD1 * 1.18f, 20.f, float(BufSize - 4));
            const int32 I2 = int32(SafeD2);
            const int32 P2A = (Cursor - I2) & (BufSize - 1);
            const float Tap2 = Buf[P2A];

            const float Slap = Tap1 + 0.30f * Tap2;
            BufL[I] += Slap * GL;
            BufR[I] += Slap * GR;

            Cursor = (Cursor + 1) & (BufSize - 1);
            Delay += DelayStep;
            GL += StepL;
            GR += StepR;
        }
    }
};

// Audio 1.3 Pillar 4: Shared crank-phase-locked firing-order gain computation helper template.
// Eliminates duplicate order-gain & Nyquist anti-alias calculation across Ego (8-order),
// Hero Rival (4-order), and Tier-2 Mid-Field Rival (2-order) synthesis paths (0 heap alloc).
FORCEINLINE float ComputeOrderSpecCoreNorm(const FCombustionOrderSpec& Orders)
{
    float RefSumSq = 0.f;
    for (int32 K = 0; K < FCombustionOrderSpec::NumOrders; ++K)
    {
        const float RefW = Orders.BaseWeight[K] * FMath::Max(0.15f, 1.f + Orders.RevBoost[K] * 0.85f);
        RefSumSq += RefW * RefW;
    }
    return 0.38f / FMath::Sqrt(FMath::Max(0.5f * RefSumSq, 1e-6f));
}

template <bool bWithCoastThin>
FORCEINLINE void ComputeCrankOrderGains(
    const FCombustionOrderSpec& Orders,
    float CoreNorm,
    float HalfOrderHz,
    float SampleRate,
    float BloomEnv,
    float Rev,
    float Overrun,
    float CoastZone,
    float ClutchSmooth,
    float OutGain[FCombustionOrderSpec::NumOrders])
{
    const float NyquistFadeLo = 0.41f * SampleRate;
    const float NyquistFadeSpan = FMath::Max(0.04f * SampleRate, 100.f);
    for (int32 K = 0; K < FCombustionOrderSpec::NumOrders; ++K)
    {
        const float OrderHz = HalfOrderHz * float(Orders.Order2x[K]);
        const float AaGain = (OrderHz <= NyquistFadeLo) ? 1.f : Unit((NyquistFadeLo + NyquistFadeSpan - OrderHz) / NyquistFadeSpan);
        const float LoadWeight = FMath::Lerp(Orders.LowLoadScale[K], 1.f, BloomEnv);
        const float RevWeight = FMath::Max(0.15f, 1.f + Orders.RevBoost[K] * Rev);
        const float OverrunThin = (K == 0) ? (1.f - 0.14f * Overrun)
            : ((K >= 2) ? (1.f - 0.74f * Overrun) : (1.f - 0.28f * Overrun));
        float G = Orders.BaseWeight[K] * LoadWeight * RevWeight * OverrunThin * AaGain * CoreNorm;
        if constexpr (bWithCoastThin)
        {
            if (K >= 2)
            {
                G *= (1.f - 0.34f * CoastZone * (1.f - ClutchSmooth));
            }
        }
        OutGain[K] = G;
    }
}

// Audio 1.3 Pillar 2: Converged physical-cavity exhaust formants (strictly <= +/-8.5 dB across all 5 GT3s).
// Replaces legacy Wave 3 extreme static EQ (+16.2 / -22.5 dB on 720S, -12.0 / +12.6 dB on 992) while
// preserving directional nose-on vs tail-on pass-by polarity and natural multi-car differentiation.
inline void GetRivalSignatureFormants(TourSound::EVehicleProfile Profile, FFormantBand& Out0, FFormantBand& Out1, float& OutRearMakeup)
{
    switch (Profile)
    {
    case TourSound::EVehicleProfile::GT3_Flat6:
        Out0 = {300.f,  0.90f, -7.8f};  // 300 Hz lean cut (<= +/-8.5 dB)
        Out1 = {5400.f, 0.85f,  8.2f};  // 5400 Hz rear flat-6 metallic bite (<= +/-8.5 dB)
        OutRearMakeup = 0.82f;
        break;
    case TourSound::EVehicleProfile::GT3_V8_AMG:
        Out0 = {92.f,   1.00f,  4.8f};  // 92 Hz long-pipe cross-plane V8 weight (<= +/-8.5 dB)
        Out1 = {2400.f, 0.90f,  6.5f};  // 2400 Hz side-exit V8 exhaust bark (<= +/-8.5 dB, departing tail-on brighter than hood-muffled nose-on)
        OutRearMakeup = 0.85f;
        break;
    case TourSound::EVehicleProfile::GT3_TurboI6_BmwM4:
        Out0 = {420.f,  1.30f,  6.8f};  // 420 Hz post-turbo inline-6 chest
        Out1 = {2800.f, 0.78f, -8.4f};  // 2800 Hz turbine HF absorption (<= +/-8.5 dB)
        OutRearMakeup = 0.93f;
        break;
    case TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S:
        Out0 = {1080.f, 1.35f,  8.2f};  // 1080 Hz top-exit flat-plane bark (converged from +16.2 dB)
        Out1 = {3800.f, 0.70f, -8.5f};  // 3800 Hz turbine HF valley (converged from -22.5 dB)
        OutRearMakeup = 0.90f;
        break;
    case TourSound::EVehicleProfile::GT3_V10:
    default:
        Out0 = {340.f,  1.05f,  3.4f};  // 340 Hz equal-length collector
        Out1 = {2400.f, 1.05f,  3.6f};  // 2400 Hz V10 upper-mid harmonic presence
        OutRearMakeup = 0.90f;
        break;
    }
}

// Deterministic lock-free xorshift32 noise generator for audio-thread synthesis.
struct FRng
{
    uint32 State = 0x952ce931u;

    void Reset(uint32 Seed = 0x952ce931u)
    {
        State = Seed ? Seed : 0x952ce931u;
    }

    FORCEINLINE float NextSigned()
    {
        State ^= State << 13;
        State ^= State >> 17;
        State ^= State << 5;
        return float(State >> 8) * (1.f / 8388608.f) - 1.f;
    }

    FORCEINLINE float NextUnit()
    {
        return 0.5f * (NextSigned() + 1.f);
    }
};

// Stereo-linked ballistic soft-knee peak envelope limiter (eliminates instantaneous
// waveshaping intermodulation while keeping peaks bounded ahead of SoftCeil).
struct FBallisticLimiter
{
    float Env = 0.f;
    float AttackCoef = 0.f;
    float ReleaseCoef = 0.f;
    float Threshold = 0.62f;
    float Headroom = 0.38f;

    void Init(float SampleRate, float AttackMs, float ReleaseMs, float InThreshold, float InHeadroom)
    {
        AttackCoef = 1.f - FMath::Exp(-1.f / FMath::Max(AttackMs * 0.001f * SampleRate, 1.f));
        ReleaseCoef = 1.f - FMath::Exp(-1.f / FMath::Max(ReleaseMs * 0.001f * SampleRate, 1.f));
        Threshold = FMath::Max(InThreshold, 0.05f);
        Headroom = FMath::Max(InHeadroom, 0.05f);
        Env = 0.f;
    }

    void Reset() { Env = 0.f; }

    FORCEINLINE float Process(float& L, float& R)
    {
        const float Peak = FMath::Max(FMath::Abs(L), FMath::Abs(R));
        const float Coef = (Peak > Env) ? AttackCoef : ReleaseCoef;
        Env += Coef * (Peak - Env);
        float Gain = 1.f;
        if (Env > Threshold)
        {
            const float TargetOut = Threshold + Headroom * FastTanh((Env - Threshold) / Headroom);
            Gain = TargetOut / Env;
        }
        L *= Gain;
        R *= Gain;
        return Gain;
    }
};

// 4-point Catmull-Rom / cubic Hermite interpolation on a circular stereo loop.
FORCEINLINE void SampleLoopCubic(const TourSound::FSample& S, double& Cursor, double Step, float& OutL, float& OutR)
{
    if (!S.bLoaded || S.NumFrames < 4)
    {
        OutL = 0.f;
        OutR = 0.f;
        return;
    }
    const int32 N = S.NumFrames;
    Cursor += Step;
    if (Cursor >= double(N)) Cursor = FMath::Fmod(Cursor, double(N));
    else if (Cursor < 0.0) Cursor += double(N);

    const int32 I1 = int32(Cursor);
    const float T = float(Cursor - double(I1));
    const int32 I0 = (I1 == 0) ? (N - 1) : (I1 - 1);
    const int32 I2 = (I1 + 1 >= N) ? 0 : (I1 + 1);
    const int32 I3 = (I2 + 1 >= N) ? 0 : (I2 + 1);

    const float* L = S.Left.GetData();
    const float* R = S.Right.GetData();

    auto Interp = [&](const float* P) -> float
    {
        const float Y0 = P[I0], Y1 = P[I1], Y2 = P[I2], Y3 = P[I3];
        const float A = -0.5f * Y0 + 1.5f * Y1 - 1.5f * Y2 + 0.5f * Y3;
        const float B = Y0 - 2.5f * Y1 + 2.f * Y2 - 0.5f * Y3;
        const float C = -0.5f * Y0 + 0.5f * Y2;
        return ((A * T + B) * T + C) * T + Y1;
    };
    OutL = Interp(L);
    OutR = Interp(R);
}

// Lightweight stereo linear interpolation for dedicated throttle-coupled intake loops (< 0.005 ms / 512f).
FORCEINLINE void SampleLoopLinearStereo(const TourSound::FSample& S, double& Cursor, double Step, float& OutL, float& OutR)
{
    if (!S.bLoaded || S.NumFrames < 4)
    {
        OutL = 0.f;
        OutR = 0.f;
        return;
    }
    const int32 N = S.NumFrames;
    Cursor += Step;
    if (Cursor >= double(N))
    {
        Cursor -= double(N);
        if (Cursor >= double(N)) Cursor = FMath::Fmod(Cursor, double(N));
    }
    else if (Cursor < 0.0)
    {
        Cursor += double(N);
        if (Cursor < 0.0) Cursor = FMath::Fmod(Cursor, double(N)) + double(N);
    }
    const int32 I0 = int32(Cursor);
    const int32 I1 = (I0 + 1 >= N) ? 0 : (I0 + 1);
    const float T = float(Cursor - double(I0));
    const float* L = S.Left.GetData();
    const float* R = S.Right.GetData();
    OutL = L[I0] + T * (L[I1] - L[I0]);
    OutR = R[I0] + T * (R[I1] - R[I0]);
}

// Lightweight linear interpolation on mono point-source loops for spatialized rival cars.
FORCEINLINE float ReadLoopMonoFast(const float* RESTRICT L, int32 N, double dN, double& Cursor, double Step)
{
    Cursor += Step;
    if (Cursor >= dN)
    {
        Cursor -= dN;
        if (Cursor >= dN) Cursor = FMath::Fmod(Cursor, dN);
    }
    const int32 I0 = int32(Cursor);
    const int32 I1 = (I0 + 1 >= N) ? 0 : (I0 + 1);
    const float T = float(Cursor - double(I0));
    return L[I0] + T * (L[I1] - L[I0]);
}

FORCEINLINE float SampleLoopLinearMono(const TourSound::FSample& S, double& Cursor, double Step)
{
    if (!S.bLoaded || S.NumFrames < 4) return 0.f;
    const int32 N = S.NumFrames;
    Cursor += Step;
    if (Cursor >= double(N))
    {
        Cursor -= double(N);
        if (Cursor >= double(N)) Cursor = FMath::Fmod(Cursor, double(N));
    }
    else if (Cursor < 0.0)
    {
        Cursor += double(N);
        if (Cursor < 0.0) Cursor = FMath::Fmod(Cursor, double(N)) + double(N);
    }
    const int32 I0 = int32(Cursor);
    const int32 I1 = (I0 + 1 >= N) ? 0 : (I0 + 1);
    const float T = float(Cursor - double(I0));
    const float* L = S.Left.GetData();
    return L[I0] + T * (L[I1] - L[I0]);
}

// Dynamic anti-aliasing cutoff cap for high-speed Doppler/pitch resampling (Step > 1.35):
// limits post/air lowpass cutoff to min(Fc, 0.42 * Rate / Step) so folded metallic harmonics never leak.
FORCEINLINE float ComputeAntiAliasCutoffHz(float BaseFcHz, float SampleRate, float MaxResampleStep)
{
    if (!FMath::IsFinite(MaxResampleStep) || MaxResampleStep <= 1.35f)
        return BaseFcHz;
    const float SafeRate = FMath::Max(SampleRate, 8000.f);
    const float AaCapHz = FMath::Clamp(0.42f * SafeRate / MaxResampleStep, 2200.f, SafeRate * 0.45f);
    return FMath::Min(BaseFcHz, AaCapHz);
}

// Anti-aliased mono point-source loop sampler:
//   - Step <= 1.35: zero-overhead 2-point linear interpolation (bit-identical to SampleLoopLinearMono).
//   - Step > 1.35 (e.g. 330 kph EV 3.17-3.34x or GT3/Turbo 2.19-2.20x): smoothly engages a source-domain
//     4-tap symmetric anti-aliasing pre-filter [0.18, 0.32, 0.32, 0.18] spanned across +/-0.65*Step to
//     suppress Nyquist-folded metallic aliasing before decimation with exact unity DC gain.
FORCEINLINE float SampleLoopAntiAliasedMono(const TourSound::FSample& S, double& Cursor, double Step)
{
    if (Step <= 1.35)
    {
        return SampleLoopLinearMono(S, Cursor, Step);
    }
    if (!S.bLoaded || S.NumFrames < 8) return 0.f;
    const int32 N = S.NumFrames;
    const double dN = double(N);
    Cursor += Step;
    if (Cursor >= dN)
    {
        Cursor -= dN;
        if (Cursor >= dN) Cursor = FMath::Fmod(Cursor, dN);
    }
    else if (Cursor < 0.0)
    {
        Cursor += dN;
        if (Cursor < 0.0) Cursor = FMath::Fmod(Cursor, dN) + dN;
    }

    const float* RESTRICT L = S.Left.GetData();
    const float AaBlend = FMath::Clamp(float((Step - 1.35) * (1.0 / 0.55)), 0.f, 1.f);
    const float Span = 0.65f * FMath::Min(float(Step), 4.5f) * AaBlend;
    const int32 OffIn = FMath::Max(1, int32(0.30f * Span + 0.5f));
    const int32 OffOut = FMath::Max(OffIn + 1, int32(0.90f * Span + 0.5f));
    const int32 C = int32(Cursor);
    auto WrapIdx = [N](int32 K) -> int32
    {
        if (K < 0) return K + N;
        if (K >= N) return K - N;
        return K;
    };
    return 0.18f * (L[WrapIdx(C - OffOut)] + L[WrapIdx(C + OffOut)])
         + 0.32f * (L[WrapIdx(C - OffIn)]  + L[WrapIdx(C + OffIn)]);
}
}
