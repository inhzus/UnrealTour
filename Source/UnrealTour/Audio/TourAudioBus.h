#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"
#include "TourAudioDsp.h"

namespace TourAudio
{
// Reusable lock-free, zero-allocation submix bus strip with fader, mute/solo, stereo width,
// optional peaking EQ hook, optional stereo-linked ballistic limiter, wet reverb send, and
// per-bus RMS / Peak / Momentary LUFS metering.
struct FAudioBusStrip
{
    float BufL[TourSound::SubBlockMax] = {};
    float BufR[TourSound::SubBlockMax] = {};

    float Fader = 1.f;
    float PrevFader = 1.f;
    float StereoWidth = 1.f;
    float ReverbSend = 0.f;
    bool bMuted = false;
    bool bSolo = false;

    // Optional peaking/bandpass EQ hook (used e.g. for dynamic mud-carve).
    bool bEnableEq = false;
    TourSound::FBand EqBandL;
    TourSound::FBand EqBandR;
    float EqGainK = 0.f;

    // Optional stereo-linked ballistic limiter.
    bool bEnableLimiter = false;
    FBallisticLimiter Limiter;
    float LastLimiterGain = 1.f;

    // Per-bus metering state (updated lock-free per 32-sample sub-block).
    float MeterRmsL = 0.f;
    float MeterRmsR = 0.f;
    float MeterPeakL = 0.f;
    float MeterPeakR = 0.f;
    float LufsPower = 0.f;

    void Init(float SampleRate);
    void Reset();
    void ClearSubBlock(int32 Count);
    void ConfigureLimiter(float SampleRate, float AttackMs, float ReleaseMs, float Threshold, float Headroom);
    void ConfigureEq(float SampleRate, float CenterHz, float Q);

    // Apply fader, mute, stereo width, optional EQ, optional limiter, reverb send, and update meters.
    void ProcessSubBlock(int32 Count, float SampleRate, float* ReverbSendAccum);
    TourSound::FBusMeterSnapshot ReadMeter() const;
};

// 8-Bus Lock-Free Submix Graph:
//   Master <- { EgoPowertrain, RivalPowertrain, TiresAndSurface, BrakesAndAssists,
//               ImpactsAndScrapes, AeroWind, AmbienceReverbBus, UIAndRaceSignals (post-vehicle-limiter) }
class FAudioMixerGraph
{
public:
    static constexpr int32 ReflectSize = 4096;

    void Init(float SampleRate);
    void Reset();
    void BeginSubBlock(int32 Count);

    FORCEINLINE FAudioBusStrip& Bus(TourSound::EAudioBus Id)
    {
        return Strips[static_cast<int32>(Id)];
    }

    FORCEINLINE const FAudioBusStrip& Bus(TourSound::EAudioBus Id) const
    {
        return Strips[static_cast<int32>(Id)];
    }

    FORCEINLINE float* GetReverbSendBuffer() { return ReverbSendBuf; }

    // Set bus faders, mute/solo bitmasks, and per-bus trims from the smoothed audio state.
    void ConfigureFromState(const TourSound::FFrame& SmoothedState, uint16 MuteMask, uint16 SoloMask, const float (&Trim)[TourSound::NumAudioBuses]);

    // Mix all 8 buses through the consolidated AmbienceReverbBus, ego-driven 220 Hz mud-carve
    // Dynamic EQ on RivalPowertrain, vehicle DC blocker + optional warm post-finish LPF + ballistic
    // HDR limiter, post-limiter UIAndRaceSignals sum, output DC blocker, and SoftCeil ceiling.
    void MixSubBlock(int32 Count, float MasterStart, float MasterEnd, float* OutStereo, float VehicleLpfAlpha = 0.f);

    float GetLastMudCarveDb() const { return LastMudCarveDb; }
    float GetMasterLimiterGain() const { return LastMasterLimGain; }
    void PopulateMeters(TourSound::FAudioMetersSnapshot& Out) const;

private:
    FAudioBusStrip Strips[TourSound::NumAudioBuses];
    float ReverbSendBuf[TourSound::SubBlockMax] = {};

    // Single consolidated open-track early-reflection reverb buffer (AmbienceReverbBus).
    float Reflect[ReflectSize] = {};
    int32 ReflectCursor = 0;
    float RefLpL = 0.f, RefLpR = 0.f;
    float RefCoef = 0.f;
    int32 TapL[4] = {629, 1042, 1603, 2266};
    int32 TapR[4] = {763, 1214, 1766, 2453};

    // 2-band ego-low-mid-driven mud carve (~220 Hz peaking dip up to -4.5 dB on RivalPowertrain).
    TourSound::FBand EgoLowMidBand;
    TourSound::FBand RivalMudBandL;
    TourSound::FBand RivalMudBandR;
    float EgoLowMidEnv = 0.f;
    float LastMudCarveDb = 0.f;

    // Master vehicle bus DC blocker, ballistic HDR limiter, output DC blocker & Master meters.
    FBallisticLimiter MasterLimiter;
    float LastMasterLimGain = 1.f;
    float DcLpL = 0.f, DcLpR = 0.f;
    float DcOutL = 0.f, DcOutR = 0.f;
    float WarmLpL = 0.f, WarmLpR = 0.f;
    float DcCoef = 0.f;
    float FastCoef = 0.f;
    float SlowCoef = 0.f;
    float Rate = 48000.f;
    uint16 ActiveSoloMask = 0;

    float MasterRmsL = 0.f;
    float MasterRmsR = 0.f;
    float MasterPeakL = 0.f;
    float MasterPeakR = 0.f;
    float MasterLufsPower = 0.f;
};
}
