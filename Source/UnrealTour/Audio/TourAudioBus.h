#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"
#include "TourAudioDsp.h"
#include "TourAudioPackProfile.h"
#include "TourAudioFdnReverb.h"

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

    bool bEnableEq = false;
    TourSound::FBand EqBandL;
    TourSound::FBand EqBandR;
    float EqGainK = 0.f;

    bool bEnableLimiter = false;
    FBallisticLimiter Limiter;
    float LastLimiterGain = 1.f;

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
    void ProcessSubBlock(int32 Count, float SampleRate, float* ReverbSendAccumL, float* ReverbSendAccumR = nullptr);
    TourSound::FBusMeterSnapshot ReadMeter() const;
};

// 8-Bus Lock-Free Submix Graph (Audio 2.0 Wave 2.0-A):
//   - Pillar III: Zero-heap-alloc 8x8 Hadamard FDN + asymmetric L/R wall early reflections + wet road specular
//   - Pillar IV : Psychoacoustic 3-Band HDR Priority Sidechain (Sub <180 / Mid 180-1200 / Presence 1.2-5.5 kHz)
//                 + vehicle-adaptive Ego->Rival Mud-Carve + Master ballistic HDR limiter + post-limiter UI bus
class FAudioMixerGraph
{
public:
    // Preserved compile-time constant for Audio 1.2 contract compatibility.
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

    FORCEINLINE float* GetReverbSendBufferL() { return ReverbSendBufL; }
    FORCEINLINE float* GetReverbSendBufferR() { return ReverbSendBufR; }
    FORCEINLINE float* GetReverbSendBuffer()  { return ReverbSendBufL; }
    FORCEINLINE float* GetFarRivalBufL()      { return FarRivalBufL; }
    FORCEINLINE float* GetFarRivalBufR()      { return FarRivalBufR; }
    FORCEINLINE void MarkCloseRivalActive()   { bCloseRivalActive = true; }
    FORCEINLINE void MarkFarRivalActive()     { bFarRivalActive = true; }

    void ConfigureFromState(const TourSound::FFrame& SmoothedState, uint16 MuteMask, uint16 SoloMask, const float (&Trim)[TourSound::NumAudioBuses],
        const TourSound::FAudioPerspectiveWeights* OverridePersp = nullptr);

    void MixSubBlock(int32 Count, float MasterStart, float MasterEnd, float* OutStereo, float VehicleLpfAlpha = 0.f);

    float GetLastMudCarveDb() const { return LastMudCarveDb; }
    float GetActiveMudCarveCenterHz() const { return ActiveMudCarveHz; }
    float GetHdrSubDuckDb() const { return LastHdrSubDuckDb; }
    float GetHdrMidDuckDb() const { return LastHdrMidDuckDb; }
    float GetHdrPresDuckDb() const { return LastHdrPresDuckDb; }
    float GetFdnEarlyCutoffHz() const { return FdnReverb.GetActiveEarlyCutoffHz(); }
    float GetFdnPortalSlapEnv() const { return FdnReverb.GetPortalSlapEnv(); }
    float GetFdnOverheadRumbleEnv() const { return FdnReverb.GetOverheadRumbleEnv(); }
    float GetFdnGrandstandCrowdEnv() const { return FdnReverb.GetGrandstandCrowdEnv(); }
    TourSound::ECircuitAcousticId GetFdnActiveCircuitId() const { return FdnReverb.GetActiveCircuitId(); }
    int32 GetFdnActiveDelayLen(int32 Ch) const { return FdnReverb.GetActiveDelayLen(Ch); }
    float GetMasterLimiterGain() const { return LastMasterLimGain; }
    void PopulateMeters(TourSound::FAudioMetersSnapshot& Out) const;

private:
    FAudioBusStrip Strips[TourSound::NumAudioBuses];
    float ReverbSendBufL[TourSound::SubBlockMax] = {};
    float ReverbSendBufR[TourSound::SubBlockMax] = {};
    // Audio 2.1 Pillar C: Split Close-Hero (RivalPowertrain.Buf) vs Far-Pack (FarRivalBuf) for 3-band HDR.
    float FarRivalBufL[TourSound::SubBlockMax] = {};
    float FarRivalBufR[TourSound::SubBlockMax] = {};
    TourSound::FBand RivalMudBandFarL;
    TourSound::FBand RivalMudBandFarR;
    float FarRivalLpL = 0.f;
    float FarRivalLpR = 0.f;
    float FarRivalLpCoef = 0.72f;
    float FarRivalPrevFader = 1.f;
    bool bCloseRivalActive = false;
    bool bFarRivalActive = false;

    // Pillar III: Zero-heap-allocation 8x8 Hadamard FDN + asymmetric L/R walls + wet road specular.
    FHadamardFdnReverb8 FdnReverb;
    FFdnReverbParams FdnParams;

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

    // Pillar IV: Psychoacoustic 3-Band HDR Priority Sidechain (Sub <180 / Mid 180-1200 / Presence 1.2-5.5 kHz).
    float HdrSubSplitCoef = 0.f;
    float HdrMidSplitCoef = 0.f;
    float HdrPresSplitCoef = 0.f;
    float HdrSubAtkCoef = 0.f, HdrSubRelCoef = 0.f;
    float HdrMidAtkCoef = 0.f, HdrMidRelCoef = 0.f;
    float HdrPresAtkCoef = 0.f, HdrPresRelCoef = 0.f;
    float HdrDetSubLp = 0.f, HdrDetMidLp = 0.f, HdrDetPresLp = 0.f;
    float HdrBedSubLpL = 0.f, HdrBedSubLpR = 0.f;
    float HdrBedMidLpL = 0.f, HdrBedMidLpR = 0.f;
    float HdrBedPresLpL = 0.f, HdrBedPresLpR = 0.f;
    float HdrEnvSub = 0.f, HdrEnvMid = 0.f, HdrEnvPres = 0.f;
    float LastHdrSubDuckDb = 0.f;
    float LastHdrMidDuckDb = 0.f;
    float LastHdrPresDuckDb = 0.f;
    bool bHdrHasCloseHeroRival = false;
    bool bHdrKerbPriority = false;
    bool bHdrShiftOrBackfireActive = false;

    // Master vehicle bus DC blocker, ballistic HDR limiter, output DC blocker & Master meters.
    // Audio 3.0 Wave 3.0A Pillar 1: 4-wide SIMD ultrasonic AA LPFs (TireL/R+WindL/R & EgoL/R+AmbL/R)
    // and elliptical <255 Hz GT3 mono-maker.
    FBiquad4Simd EgoAmbUltrasonicLp4;
    FBiquad4Simd TireWindUltrasonicLp4;
    FStereoBiquad RivalUltrasonicLp;
    float SubMonoSideLp1 = 0.f;
    float SubMonoHpCoef = 0.f;
    float SubMonoHpCoefDry = 0.f;
    float SubMonoHpCoefWet = 0.f;
    FBallisticLimiter MasterLimiter;
    float LastMasterLimGain = 1.f;
    // Audio 4.0 Wave 4.0A: Master Dynamic Range preset (0=FullSim default, 1=LivingRoom, 2=Night) & Output Mode.
    uint8 ActiveDynamicRange = 0u;
    float DynamicRangeMakeup = 1.f;
    float DynamicRangeCeil = 1.f;
    float DcLpL = 0.f, DcLpR = 0.f;
    float DcOutL = 0.f, DcOutR = 0.f;
    float WarmLpL = 0.f, WarmLpR = 0.f;
    float DcCoef = 0.f;
    float FastCoef = 0.f;
    float SlowCoef = 0.f;
    float Rate = PackAcoustics::NominalSampleRateHz;
    uint16 ActiveSoloMask = 0;

    float MasterRmsL = 0.f;
    float MasterRmsR = 0.f;
    float MasterPeakL = 0.f;
    float MasterPeakR = 0.f;
    float MasterLufsPower = 0.f;
};
}
