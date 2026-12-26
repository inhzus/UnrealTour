#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"
#include "TourAudioBank.h"
#include "TourAudioDsp.h"
#include "TourAudioSpatial.h"
#include "TourAudioBus.h"
#include "TourAudioVoices.h"

namespace TourSound
{
// Sample-driven multi-profile stereo racing voice with lock-free 8-bus submix graph,
// Unified Dual-Anchor 3D spatial rival pool, 12-voice hybrid priority-stealing one-shot pool,
// and 4-channel continuous contact scrape pool. Fixed-size state only: zero runtime heap
// allocation or locking inside Render().
class FVoice
{
public:
    explicit FVoice(float SampleRate);
    void Render(const FFrame& Target, float* Stereo, int32 Frames);

    float GetRpm() const { return State.Rpm; }
    int32 GetGear() const { return State.Gear; }
    float GetShiftCut() const { return Cut; }
    float GetLimiterCut() const { return LimiterCut; }
    float GetReflectWet() const;
    EVehicleProfile GetProfile() const { return State.Profile; }
    bool HasCompleteSampleBank() const { return Bank->IsComplete(); }
    int32 GetActiveRivalCount() const;
    int32 GetActiveHeroRivalCount() const;
    int32 GetActiveImpactCount() const;
    int32 GetActiveOneShotCount() const { return OneShotPool.GetActiveCount(); }
    int32 GetActiveScrapeCount() const { return ScrapePool.GetActiveCount(); }
    bool IsStartToneActive() const { return StartToneVoice.IsActive(); }
    float GetMudCarveDb() const { return Mixer.GetLastMudCarveDb(); }
    float GetMasterLimiterGain() const { return Mixer.GetMasterLimiterGain(); }
    const FAudioMetersSnapshot& GetBusMetersSnapshot() const { return Meters; }
    static float DetuneForCar(int32 CarIndex);

    // Direct pool accessors for Stage 1+ unit tests & hybrid WAV+procedural verification.
    TourAudio::FHybridOneShotPool& GetOneShotPool() { return OneShotPool; }
    const TourAudio::FHybridOneShotPool& GetOneShotPool() const { return OneShotPool; }
    TourAudio::FAudioMixerGraph& GetMixerGraph() { return Mixer; }
    const TourAudio::FAudioMixerGraph& GetMixerGraph() const { return Mixer; }

private:
    static constexpr int32 MaxRivalOneShots = 2;

    struct FRivalOneShot
    {
        const FSample* Sample = nullptr;
        double Cursor = 0.0;
        float Pitch = 1.0f;
        float Gain = 0.0f;
        bool bActive = false;
    };

    struct FRivalVoice
    {
        int32 CarIndex = -1;
        EVehicleProfile Profile = EVehicleProfile::GT3_V10;
        bool bActive = false;
        bool bReleasing = false;
        bool bHeroTier = true;
        float SlotEnv = 0.f;
        float Detune = 1.f;
        float TimbreTilt = 0.f;

        // Smoothed kinematic & powertrain state.
        float Rpm = 950.f, SpeedKph = 0.f, Throttle = 0.f;
        float PrevThrottle = 0.f, Lift = 0.f, PopCooldown = 0.f;
        float LoadSmooth = 0.f, Overrun = 0.f;
        float MotorRpm = 0.f, MotorLoad = 0.f, RegenLoad = 0.f;
        float TireScrub = 0.f, Kerb = 0.f;
        float DistanceM = 100.f, Pan = 0.f, FrontDot = 0.f, ExhaustDot = 0.f;
        float Doppler = 1.f;
        float Cut = 0.f, Blip = 0.f;
        int32 Gear = 0;
        bool bCutEngaged = false;
        bool bBlipEngaged = false;

        // Playback cursors (mono point-source lookup).
        double Gt3OnPos[FSampleBank::Gt3OnCount] = {};
        double Gt3OffPos[FSampleBank::Gt3OffCount] = {};
        double EvLowPos = 0.0, EvHighPos = 0.0, EvRegenPos = 0.0;
        double SquealPos = 0.0, KerbPos = 0.0;
        FRivalOneShot OneShots[MaxRivalOneShots] = {};

        // Spatial filters: 1-pole air-absorption LPF + unified micro-ITD delay line.
        float AirLp = 0.f;
        float PrevGainL = 0.f, PrevGainR = 0.f, PrevRefGain = 0.f;
        TourAudio::FMicroItdDelay Itd;

        // Cached frame snapshot used while releasing after leaving the top-N pool.
        FRivalFrame LastTarget;

        void Reset();
        void BindNewCar(const FRivalFrame& Target, bool bInHeroTier);
        void TriggerOneShot(const FSample& Sample, float Pitch, float Gain);
    };

    void ResetVoiceState(const FFrame& Target);
    void SelectGear(const FFrame& Target);
    void TriggerEgoOneShot(ESampleGroup Group, float Pitch, float Gain, float Priority);
    void IngestImpactEvents(const FFrame& Target);
    void IngestPropImpactEvents(const FFrame& Target);
    void IngestStartToneEvent(const FFrame& Target);

    // Modular 32-sample sub-block DSP processors (implemented in TourAudio*.cpp).
    void RenderEgoPowertrainSubBlock(int32 Count);
    void RenderGt3PowertrainSubBlock(int32 Count);
    void RenderEvPowertrainSubBlock(int32 Count);
    void RenderTiresAndBrakesSubBlock(int32 Count);
    void RenderTiresAndBrakesLegacySubBlock(int32 Count);
    void RenderAeroWindSubBlock(int32 Count);
    void UpdateRivalSlots(const FFrame& Target);
    void RenderRivalSubBlock(int32 Count);
    void RenderSingleSubBlock(const FFrame& Target, int32 SubCount, float* OutStereo, bool bResetFadeOnly);

    // Stage 2 per-side stereo tire, surface & multi-layer GT3/SU7 brake DSP state (zero heap allocation).
    struct FTiresBrakesDsp
    {
        // Staggered independent L/R sample cursors so symmetric corners maintain stereo width.
        double TireRollPosL = 0.0, TireRollPosR = 15319.0;
        double TireScrubPosL = 0.0, TireScrubPosR = 19733.0;
        double TireSquealPosL = 0.0, TireSquealPosR = 23171.0;
        double KerbPosL = 0.0, KerbPosR = 11321.0;
        double GrassPosL = 0.0, GrassPosR = 17449.0;
        double GravelPosL = 0.0, GravelPosR = 21883.0;
        double BrakeBitePosL = 0.0, BrakeBitePosR = 14923.0;

        // Smoothed per-side gains (eliminates zipper noise & clicks on sudden lockup/kerb/ABS).
        float RollGainL = 0.f, RollGainR = 0.f;
        float ScrubGainL = 0.f, ScrubGainR = 0.f;
        float SquealGainL = 0.f, SquealGainR = 0.f;
        float LockupGainL = 0.f, LockupGainR = 0.f;
        float KerbGainL = 0.f, KerbGainR = 0.f;
        float GrassGainL = 0.f, GrassGainR = 0.f;
        float GravelGainL = 0.f, GravelGainR = 0.f;
        float WetSprayGainL = 0.f, WetSprayGainR = 0.f;
        float BrakeBiteGainL = 0.f, BrakeBiteGainR = 0.f;
        float BrakeGroanGainL = 0.f, BrakeGroanGainR = 0.f;
        float BrakeSquealGainL = 0.f, BrakeSquealGainR = 0.f;
        float BrakeWhirGainL = 0.f, BrakeWhirGainR = 0.f;

        // Tone-shaping & procedural oscillators.
        float ScrubLpL = 0.f, ScrubLpR = 0.f;
        float LockPhaseL = 0.f, LockPhaseR = 0.f;
        float LockFlutterPhaseL = 0.f, LockFlutterPhaseR = 0.f;
        float WetHpLpL = 0.f, WetHpLpR = 0.f;
        float WetBandLpL = 0.f, WetBandLpR = 0.f;

        // Stochastic gravel wheelwell pebble-ping resonators (1.6-5.8 kHz).
        float PingEnvL = 0.f, PingEnvR = 0.f;
        float PingPhaseL = 0.f, PingPhaseR = 0.f;
        float PingFreqL = 2800.f, PingFreqR = 3400.f;
        float PingDecayL = 0.992f, PingDecayR = 0.992f;

        // GT3 racing brake squeal (2.8-7.5 kHz 3-mode harmonic stick-slip resonator).
        float BrkSqPhaseL[3] = {0.f, 0.f, 0.f};
        float BrkSqPhaseR[3] = {0.21f, 0.47f, 0.73f};
        float BrkSqModPhase = 0.f;

        // Speed-locked slotted-disc whir (300-900 Hz) & caliper groan low-pass.
        float DiscWhirPhaseL = 0.f, DiscWhirPhaseR = 0.19f;
        float DiscGroanLpL = 0.f, DiscGroanLpR = 0.f;

        // Bosch M5 ABS hydraulic solenoid chatter (8-16 Hz) synced to ValveState & Duty.
        float AbsCyclePhaseL = 0.f, AbsCyclePhaseR = 0.03f;
        float AbsPulseEnvL = 0.f, AbsPulseEnvR = 0.f;
        float AbsClickEnvL = 0.f, AbsClickEnvR = 0.f;
        float AbsThumpPhaseL = 0.f, AbsThumpPhaseR = 0.f;
        float AbsClickPhaseL = 0.f, AbsClickPhaseR = 0.f;
        uint8 PrevValveState[NumWheels] = {0, 0, 0, 0};

        void Reset()
        {
            *this = FTiresBrakesDsp{};
        }
    };

    TSharedRef<const FSampleBank, ESPMode::ThreadSafe> Bank;
    FFrame State;
    float Rate = 48000.f;
    float Dt = 1.f / 48000.f;
    TourAudio::FRng Rng;

    // 8-Bus Lock-Free Submix Graph (consolidates AmbienceReverbBus + limiters + mud-carve EQ + meters).
    TourAudio::FAudioMixerGraph Mixer;
    TourAudio::FHybridOneShotPool OneShotPool;
    TourAudio::FContinuousScrapePool ScrapePool;
    TourAudio::FStartToneVoice StartToneVoice;

    // Round-robin variation cursors for sample groups.
    uint32 GroupCursors[NumSampleGroups] = {};

    // Loop playback cursors (double precision for drift-free long sessions).
    double Gt3OnPos[FSampleBank::Gt3OnCount] = {};
    double Gt3OffPos[FSampleBank::Gt3OffCount] = {};
    double Gt3GearboxPos = 0.0;

    double EvLowPos = 0.0;
    double EvHighPos = 0.0;
    double EvRegenPos = 0.0;
    double EvTorquePos = 0.0;

    double TireRollPos = 0.0;
    double TireScrubPos = 0.0;
    double TireSquealPos = 0.0;
    double KerbPos = 0.0;
    double GrassPos = 0.0;
    double GravelPos = 0.0;
    double WindPos = 0.0;
    double BrakePos = 0.0;
    FTiresBrakesDsp TiresBrakes;

    // Drive envelopes and event detectors.
    float ShiftTime = 0.f, Cut = 0.f, Blip = 0.f, Lift = 0.f;
    float Overrun = 0.f, LoadSmooth = 0.f;
    float RawTach = 950.f, RawThrottle = 0.f;
    float LimiterPhase = 0.f, LimiterCut = 0.f;
    float PopCooldown = 0.f;
    float GustPhase = 0.f;
    bool bLimiterCutting = false;
    bool bCutEngaged = false;
    bool bBlipEngaged = false;

    // Perspective / intake presence filter.
    float HoodLpL = 0.f, HoodLpR = 0.f;
    float HoodLpCoef = 0.f;

    // Multi-car 3D spatial rival pool (4 Hero + 3 Mid-Field).
    FRivalVoice RivalVoices[MaxRivals];

    // Monotonic event dedupers.
    uint32 LastConsumedImpactId = 0;
    uint32 LastConsumedPropImpactId = 0;
    uint32 LastConsumedStartToneId = 0;

    // Lock-free telemetry & CPU cost tracking.
    FAudioMetersSnapshot Meters;
    double TotalRenderSec = 0.0;
};
}
