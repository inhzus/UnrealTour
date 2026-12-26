#pragma once

#include "CoreMinimal.h"

namespace TourSound
{
static constexpr int32 MaxHeroRivals = 4;
static constexpr int32 MaxMidFieldRivals = 3;
static constexpr int32 MaxRivals = MaxHeroRivals + MaxMidFieldRivals;
static constexpr int32 MaxImpactEvents = 4;

enum class EVehicleProfile : uint8
{
    GT3_V10 = 0,     // Lamborghini Huracan GT3 EVO2 (5.2L NA V10 + straight-cut 6-spd sequential)
    EV_SU7Ultra = 1  // Xiaomi SU7 Ultra (tri-motor track EV + inverter + regen)
};

enum class EImpactMaterial : uint8
{
    CarToCar = 0,    // Metallic bodywork crunch + carbon chassis thump + door scrape
    HardBarrier = 1, // Armco/concrete sharp slap + metallic resonance + rail scrape
    TyreBarrier = 2  // Deep rubber tyre-stack low-frequency thud + muted bounce
};

enum class EStartToneKind : uint8
{
    None = 0,
    RedLightBeep = 1, // FIA red-light cadence beep: 660 Hz fundamental (148 ms)
    LightsOutGo = 2   // FIA lights-out launch chime: 1320 Hz fundamental (433 ms)
};

// Lock-free standing-start cue event delivered through the frame triple buffer.
struct FStartToneEvent
{
    uint32 EventId = 0; // Monotonic deduplication ID
    EStartToneKind Kind = EStartToneKind::None;
    uint8 LightIndex = 0; // 1..5 for RedLightBeep, 0 for LightsOutGo
    float Gain = 0.85f;
};

// Accumulate per-wheel contributions on the game thread. A miss contributes nothing.
struct FRoad
{
    float Contact=0, Scrub=0, Turf=0, TurfSlip=0, Loose=0, Kerb=0;
    // Independent brake weight feeds the brake texture layer.
    float BrakeLoad=0;
    void AddWheel(float LoadRatio, float SlipRad, float Brake, float BeyondEdgeCm, float KerbWeight, float SlipRatio=-1.f);
};

// Spatialized collision impact event delivered lock-free through the frame triple buffer.
struct FImpactEvent
{
    uint32 EventId=0;
    EImpactMaterial Material=EImpactMaterial::CarToCar;
    float Intensity=0.f;  // Normalized severity [0..1]
    float Pan=0.f;        // Listener-relative lateral pan [-1 = left, +1 = right]
    float DistanceM=0.f;  // 3D distance from listener camera (m)
    float Scrape=0.f;     // Tangential sliding scrape intensity [0..1]
};

// Listener-relative telemetry for a single nearby rival car in the closest-N spatial pool.
struct FRivalFrame
{
    int32 CarIndex=-1;
    EVehicleProfile Profile=EVehicleProfile::GT3_V10;
    float DistanceM=1000.f;   // 3D distance from active camera (m)
    float Pan=0.f;            // Right projection in [-1, +1]
    float FrontDot=0.f;       // ListenerForward dot DirToRival in [-1, +1] (+1 ahead, -1 behind)
    float ExhaustDot=0.f;     // RivalForward dot DirToRival in [-1, +1] (+1 behind exhaust, -1 facing nose)
    float RadialVelMps=0.f;   // Closing velocity (m/s): >0 approaching, <0 receding
    float SpeedKph=0.f;
    float Rpm=950.f;
    float RedlineRpm=8200.f;
    float Throttle=0.f;
    int32 Gear=0;
    bool bPhysicsGearbox=false;
    float PhysicsShiftCut=0.f;
    float PhysicsBlip=0.f;
    bool bPhysicsLimiter=false;
    float MotorRpm=0.f;
    float MotorLoad=0.f;
    float RegenLoad=0.f;
    float TireScrub=0.f;
    float Kerb=0.f;
};

struct FFrame
{
    FRoad Road;
    EVehicleProfile Profile=EVehicleProfile::GT3_V10;
    float SpeedKph=0, Rpm=950, Throttle=0, ForwardG=0;
    float RedlineRpm=8200.f;
    int32 Gear=0;
    float Hood=0, Far=0;
    float Master=1, Engine=1, Wind=1, Tires=1;
    float Rivals=1.0f, Impacts=0.90f, StartLights=0.85f;
    uint32 ResetId=0;
    // Physics-driven GT3 gearbox/limiter state (false on legacy/presentation timing).
    bool bPhysicsGearbox=false;
    float PhysicsShiftCut=0.f;
    float PhysicsBlip=0.f;
    bool bPhysicsLimiter=false;
    // Live EV tri-motor telemetry (used by EV_SU7Ultra profile).
    float MotorRpm=0.f;    // Mean tri-motor rotor RPM (0..27200)
    float MotorLoad=0.f;   // Normalized traction power [0..1]
    float RegenLoad=0.f;   // Normalized regenerative braking power [0..1]
    // Multi-car 3D spatial rival pool (closest N non-focused cars) & collision impact queue.
    uint8 NumRivals=0;
    FRivalFrame RivalSlots[MaxRivals];
    uint8 NumImpacts=0;
    FImpactEvent ImpactEvents[MaxImpactEvents];
    FStartToneEvent StartToneEvent;
};

// A constant-peak bandpass. Coefficients depend only on the device sample rate.
struct FBand
{
    float A=0, B=0, C=0, X1=0, X2=0, Y1=0, Y2=0;
    void Tune(float Rate, float Hz, float Q);
    void Reset() { X1=X2=Y1=Y2=0.f; }
    float Tick(float Input)
    {
        const float Y=A*(Input-X2)+B*Y1+C*Y2;
        X2=X1;
        X1=Input;
        Y2=Y1;
        Y1=Y;
        return Y;
    }
};

// Immutable stereo PCM sample loaded once from Content/Audio/Samples/*.wav.
struct FSample
{
    TArray<float> Left;
    TArray<float> Right;
    int32 SampleRate=48000;
    int32 NumFrames=0;
    bool bLoaded=false;
};

// Shared immutable sample bank (thread-safe read on audio thread, zero runtime allocation).
struct FSampleBank
{
    static constexpr int32 Gt3OnCount=5;
    static constexpr int32 Gt3OffCount=3;

    FSample Gt3On[Gt3OnCount];     // 1450, 2800, 4400, 6200, 7800 RPM
    FSample Gt3Off[Gt3OffCount];   // 2600, 4800, 7200 RPM
    FSample Gt3Gearbox;
    FSample Gt3UpshiftBark;
    FSample Gt3DownshiftBlip;
    FSample Gt3ExhaustPop;

    FSample EvInverterLow;
    FSample EvMotorHigh;
    FSample EvRegenWhine;
    FSample EvTorqueSurge;

    FSample TrackTireRoll;
    FSample TrackTireScrub;
    FSample TrackTireSqueal;
    FSample TrackKerbRumble;
    FSample TrackGrassTurf;
    FSample TrackGravelLoose;
    FSample TrackAeroWind;
    FSample TrackBrakeBite;

    int32 LoadedCount=0;
    int32 ExpectedCount=24;

    static TSharedRef<const FSampleBank, ESPMode::ThreadSafe> Get();
    bool IsComplete() const { return LoadedCount == ExpectedCount; }
};

// Sample-driven multi-profile stereo racing voice with integrated 3D spatial rival pool
// and material-aware collision impact voices. Fixed-size state only: zero allocation
// or locking inside Render.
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
    bool IsStartToneActive() const { return StartToneVoice.bActive; }
    float GetMudCarveDb() const { return LastMudCarveDb; }
    float GetMasterLimiterGain() const { return LastMasterLimGain; }
    static float DetuneForCar(int32 CarIndex);

private:
    static constexpr int32 ReflectSize=4096;
    static constexpr int32 RivalReflectSize=2048;
    static constexpr int32 MaxOneShots=6;
    static constexpr int32 MaxRivalOneShots=2;
    static constexpr int32 ItdBufSize=32;
    static constexpr int32 MaxImpactVoices=4;
    static constexpr int32 SubBlockMax=32;

    struct FOneShot
    {
        const FSample* Sample=nullptr;
        double Cursor=0.0;
        float Pitch=1.0f;
        float Gain=0.0f;
        bool bActive=false;
    };

    struct FRivalVoice
    {
        int32 CarIndex=-1;
        EVehicleProfile Profile=EVehicleProfile::GT3_V10;
        bool bActive=false;
        bool bReleasing=false;
        bool bHeroTier=true;
        float SlotEnv=0.f;
        float Detune=1.f;
        float TimbreTilt=0.f;

        // Smoothed kinematic & powertrain state.
        float Rpm=950.f, SpeedKph=0.f, Throttle=0.f;
        float PrevThrottle=0.f, Lift=0.f, PopCooldown=0.f;
        float LoadSmooth=0.f, Overrun=0.f;
        float MotorRpm=0.f, MotorLoad=0.f, RegenLoad=0.f;
        float TireScrub=0.f, Kerb=0.f;
        float DistanceM=100.f, Pan=0.f, FrontDot=0.f, ExhaustDot=0.f;
        float Doppler=1.f;
        float Cut=0.f, Blip=0.f;
        int32 Gear=0;
        bool bCutEngaged=false;
        bool bBlipEngaged=false;

        // Playback cursors (mono point-source lookup).
        double Gt3OnPos[FSampleBank::Gt3OnCount]={};
        double Gt3OffPos[FSampleBank::Gt3OffCount]={};
        double EvLowPos=0.0, EvHighPos=0.0, EvRegenPos=0.0;
        double SquealPos=0.0, KerbPos=0.0;
        FOneShot OneShots[MaxRivalOneShots]={};

        // Spatial filters: 1-pole air-absorption LPF + 32-sample micro-ITD ring buffer.
        float AirLp=0.f;
        float PrevGainL=0.f, PrevGainR=0.f, PrevRefGain=0.f;
        float ItdBuf[ItdBufSize]={};
        int32 ItdCursor=0;

        // Cached frame snapshot used while releasing after leaving the top-N pool.
        FRivalFrame LastTarget;

        void Reset();
        void BindNewCar(const FRivalFrame& Target, bool bInHeroTier);
        void TriggerOneShot(const FSample& Sample, float Pitch, float Gain);
    };

    // Stereo-linked ballistic soft-knee peak envelope limiter (eliminates instantaneous
    // waveshaping intermodulation while keeping peaks bounded ahead of SoftCeil).
    struct FBallisticLimiter
    {
        float Env=0.f;
        float AttackCoef=0.f;
        float ReleaseCoef=0.f;
        float Threshold=0.62f;
        float Headroom=0.38f;

        void Init(float SampleRate, float AttackMs, float ReleaseMs, float InThreshold, float InHeadroom);
        void Reset() { Env=0.f; }
        float Process(float& L, float& R);
    };

    struct FImpactVoice
    {
        bool bActive=false;
        EImpactMaterial Material=EImpactMaterial::CarToCar;
        float Time=0.f, Duration=0.f;
        float Gain=0.f, PanL=0.707f, PanR=0.707f;
        float AirCoef=0.5f, AirLp=0.f;
        float SubPhase=0.f, RingPhase1=0.f, RingPhase2=0.f;
        float SubFreq0=120.f, SubFreq1=42.f, SubDecay=18.f;
        float RingFreq1=430.f, RingFreq2=1180.f, RingDecay=8.f, RingMix=0.f;
        float NoiseDecay=22.f, NoiseMix=0.f, ScrapeMix=0.f, ScrapeDecay=7.f;
        float BounceDelay=0.f, BounceMix=0.f;
        FBand CrunchBp;
        FBand ScrapeBp;
    };

    struct FStartToneVoice
    {
        bool bActive=false;
        EStartToneKind Kind=EStartToneKind::None;
        float Time=0.f;
        float AttackS=0.003f;
        float HoldS=0.110f;
        float ReleaseS=0.035f;
        float DurationS=0.148f;
        float BaseFreqHz=660.f;
        float HarmFreqHz=1320.f;
        float BaseWeight=0.82f;
        float HarmWeight=0.18f;
        float Amplitude=0.36f;
        float Gain=0.85f;
        double Phase1=0.0;
        double Phase2=0.0;
    };

    float Noise();
    void ResetVoiceState(const FFrame& Target);
    void TriggerOneShot(const FSample& Sample, float Pitch, float Gain);
    void RenderOneShots(float& OutL, float& OutR);
    void Gt3EngineSample(float& OutL, float& OutR);
    void EvPowertrainSample(float& OutL, float& OutR);
    void RoadSample(float& OutL, float& OutR);
    void WindSample(float& OutL, float& OutR);
    void UpdateRivalSlots(const FFrame& Target);
    void RenderRivalSubBlock(const FFrame& Target, float* OutL, float* OutR, int32 Count);
    void IngestImpactEvents(const FFrame& Target);
    void TriggerImpactVoice(const FImpactEvent& Event);
    void RenderImpactsSample(float& OutL, float& OutR);
    void IngestStartToneEvent(const FFrame& Target);
    void TriggerStartToneVoice(const FStartToneEvent& Event);
    float RenderStartToneSample();
    void Mix(float* Stereo, float RivalInL=0.f, float RivalInR=0.f);
    void SelectGear(const FFrame& Target);

    TSharedRef<const FSampleBank, ESPMode::ThreadSafe> Bank;
    FFrame State;
    float Rate, Dt, Fast, Slow;
    uint32 Random=0x952ce931;

    // Loop playback cursors (double precision for drift-free long sessions).
    double Gt3OnPos[FSampleBank::Gt3OnCount]={};
    double Gt3OffPos[FSampleBank::Gt3OffCount]={};
    double Gt3GearboxPos=0.0;

    double EvLowPos=0.0;
    double EvHighPos=0.0;
    double EvRegenPos=0.0;
    double EvTorquePos=0.0;

    double TireRollPos=0.0;
    double TireScrubPos=0.0;
    double TireSquealPos=0.0;
    double KerbPos=0.0;
    double GrassPos=0.0;
    double GravelPos=0.0;
    double WindPos=0.0;
    double BrakePos=0.0;

    FOneShot OneShots[MaxOneShots]={};

    // Drive envelopes and event detectors.
    float ShiftTime=0.f, Cut=0.f, Blip=0.f, Lift=0.f;
    float Overrun=0.f, LoadSmooth=0.f;
    float RawTach=950.f, RawThrottle=0.f;
    float LimiterPhase=0.f, LimiterCut=0.f;
    float PopCooldown=0.f;
    float GustPhase=0.f;
    float EgoLowMidEnv=0.f;
    float LastMudCarveDb=0.f;
    float LastMasterLimGain=1.f;
    bool bLimiterCutting=false;
    bool bCutEngaged=false;
    bool bBlipEngaged=false;

    // 2-band ego-low-mid-driven mud carve (~220 Hz) + stereo-linked ballistic HDR limiters.
    FBand EgoLowMidBand;
    FBand RivalMudBandL;
    FBand RivalMudBandR;
    FBallisticLimiter RivalLimiter;
    FBallisticLimiter MasterLimiter;

    // Perspective / presence shaping and short open-track reflections.
    float HoodLpL=0.f, HoodLpR=0.f;
    float HoodLpCoef=0.f;
    float Reflect[ReflectSize]={};
    int32 ReflectCursor=0;
    float RefLpL=0.f, RefLpR=0.f, RefCoef=0.f;
    float DcLpL=0.f, DcLpR=0.f, DcOutL=0.f, DcOutR=0.f, DcCoef=0.f;

    // Multi-car 3D spatial rival pool + shared early reflection bus.
    FRivalVoice RivalVoices[MaxRivals];
    float RivalReflect[RivalReflectSize]={};
    int32 RivalReflectCursor=0;
    float RivalRefLpL=0.f, RivalRefLpR=0.f;

    // Spatialized collision impact voice pool + monotonic event deduper.
    FImpactVoice ImpactVoices[MaxImpactVoices];
    uint32 LastConsumedImpactId=0;

    // Procedural FIA standing-start cue voice + monotonic event deduper.
    FStartToneVoice StartToneVoice;
    uint32 LastConsumedStartToneId=0;
};
}
