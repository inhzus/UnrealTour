#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"
#include "TourAudioDsp.h"
#include "TourAudioPackProfile.h"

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
    // Audio 1.2: Expanded fixed-size 16384-sample ring (341.3 ms @ 48 kHz, 0 heap alloc)
    // supporting Open, Armco/Concrete wall slapback, Grandstand, Underpass, and 78-195 ms Far Valley Echo.
    static constexpr int32 ReflectSize = 16384;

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

    // Set bus faders, mute/solo bitmasks, per-bus trims, and adaptive Mud-Carve profile from smoothed state.
    void ConfigureFromState(const TourSound::FFrame& SmoothedState, uint16 MuteMask, uint16 SoloMask, const float (&Trim)[TourSound::NumAudioBuses]);

    // Mix all 8 buses through the consolidated AmbienceReverbBus (including 78-195 ms valley echo),
    // vehicle-adaptive mud-carve Dynamic EQ on RivalPowertrain, vehicle DC blocker + optional warm
    // post-finish LPF + ballistic HDR limiter, post-limiter UIAndRaceSignals sum, output DC blocker, and SoftCeil.
    void MixSubBlock(int32 Count, float MasterStart, float MasterEnd, float* OutStereo, float VehicleLpfAlpha = 0.f);

    float GetLastMudCarveDb() const { return LastMudCarveDb; }
    float GetActiveMudCarveCenterHz() const { return ActiveMudCarveHz; }
    float GetMasterLimiterGain() const { return LastMasterLimGain; }
    void PopulateMeters(TourSound::FAudioMetersSnapshot& Out) const;

private:
    FAudioBusStrip Strips[TourSound::NumAudioBuses];
    float ReverbSendBuf[TourSound::SubBlockMax] = {};

    // Single consolidated multi-zone early-reflection & far track valley echo processor (AmbienceReverbBus, 0 heap alloc).
    float Reflect[ReflectSize] = {};
    int32 ReflectCursor = 0;
    float RefLpL = 0.f, RefLpR = 0.f;
    float ValleyLpL = 0.f, ValleyLpR = 0.f;
    float RefFbLp = 0.f;
    float RefCoef = 0.f;
    float ValleyAirCoef = 0.f;
    float RefFbLpCoef = 0.f;
    int32 TapL[4] = {629, 1042, 1603, 2266};
    int32 TapR[4] = {763, 1214, 1766, 2453};
    int32 GrandstandTapL[4] = {1075, 1670, 2381, 3230};
    int32 GrandstandTapR[4] = {1205, 1834, 2563, 3446};
    int32 UnderpassTapL[4]  = {374, 686, 1195, 1882};
    int32 UnderpassTapR[4]  = {437, 792, 1325, 2054};
    int32 ForestTapL[4]     = {2218, 3158, 4147, 5122};
    int32 ForestTapR[4]     = {2462, 3432, 4459, 5270};
    int32 ValleyTapL[4]     = {3763, 5482, 7325, 9350};
    int32 ValleyTapR[4]     = {4037, 5842, 7742, 9581};

    // Audio 1.1 + 1.2 + 1.3 multi-zone reflection state (Armco/Concrete slapback, Grandstand, Underpass, ForestCorridor, Far Valley Echo).
    TourSound::ESpatialZoneKind ActiveSpatialZone = TourSound::ESpatialZoneKind::Open;
    float SpatialWallDistM = 100.f;
    float SpatialWallPan = 0.f;
    float SpatialWallMaxDistM = TourSound::WallSlapbackMaxDistM;
    float SpatialWallReflScale = 1.f;
    float SpatialUnderpassBoost = 0.f;
    float SpatialHoodAmt = 0.f;
    float SpatialFarAmt = 0.f;
    bool bSpatialHasRivals = false;
    float WallSlapSmoothL = 0.f;
    float WallSlapSmoothR = 0.f;
    float WallDelaySamplesSmooth = 288.f;
    float GrandstandBlendSmooth = 0.f;
    float UnderpassBlendSmooth = 0.f;
    float ForestBlendSmooth = 0.f;
    float ValleyBlendSmooth = 0.f;
    float ZoneFeedbackSmooth = 0.f;
    float ForestLpL = 0.f, ForestLpR = 0.f;
    float ForestAirCoef = 0.f;
    FRng ZoneContourRng = { 0x3b81d4a7u };
    float ZoneContourLpL = 0.f, ZoneContourLpR = 0.f;
    bool bReflectDirty = false;

    // Vehicle-adaptive ego-low-mid-driven mud carve Dynamic EQ on RivalPowertrain.
    TourSound::FBand EgoLowMidBand;
    TourSound::FBand RivalMudBandL;
    TourSound::FBand RivalMudBandR;
    TourSound::EVehicleProfile ActiveMudProfile = TourSound::EVehicleProfile::Count;
    float ActiveMudCarveHz = 275.f;
    float ActiveMudMaxCutDb = 4.5f;
    float ActiveMudMaxCutK = -0.4043f;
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
