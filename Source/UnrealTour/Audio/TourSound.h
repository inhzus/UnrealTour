#pragma once

#include "CoreMinimal.h"

namespace TourSound
{
enum class EVehicleProfile : uint8
{
    GT3_V10 = 0,     // Lamborghini Huracan GT3 EVO2 (5.2L NA V10 + straight-cut 6-spd sequential)
    EV_SU7Ultra = 1  // Xiaomi SU7 Ultra (tri-motor track EV + inverter + regen)
};

// Accumulate per-wheel contributions on the game thread. A miss contributes nothing.
struct FRoad
{
    float Contact=0, Scrub=0, Turf=0, TurfSlip=0, Loose=0, Kerb=0;
    // Independent brake weight feeds the brake texture layer.
    float BrakeLoad=0;
    void AddWheel(float LoadRatio, float SlipRad, float Brake, float BeyondEdgeCm, float KerbWeight, float SlipRatio=-1.f);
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
};

// A constant-peak bandpass. Coefficients depend only on the device sample rate.
struct FBand
{
    float A=0, B=0, C=0, X1=0, X2=0, Y1=0, Y2=0;
    void Tune(float Rate, float Hz, float Q);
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

// Sample-driven multi-profile stereo racing voice. Fixed-size state only:
// no allocation or locking happens inside Render.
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

private:
    static constexpr int32 ReflectSize=4096;
    static constexpr int32 MaxOneShots=6;

    struct FOneShot
    {
        const FSample* Sample=nullptr;
        double Cursor=0.0;
        float Pitch=1.0f;
        float Gain=0.0f;
        bool bActive=false;
    };

    float Noise();
    void TriggerOneShot(const FSample& Sample, float Pitch, float Gain);
    void RenderOneShots(float& OutL, float& OutR);
    void Gt3EngineSample(float& OutL, float& OutR);
    void EvPowertrainSample(float& OutL, float& OutR);
    void RoadSample(float& OutL, float& OutR);
    void WindSample(float& OutL, float& OutR);
    void Mix(float* Stereo);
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
    bool bLimiterCutting=false;
    bool bCutEngaged=false;
    bool bBlipEngaged=false;

    // Perspective / presence shaping and short open-track reflections.
    float HoodLpL=0.f, HoodLpR=0.f;
    float HoodLpCoef=0.f;
    float Reflect[ReflectSize]={};
    int32 ReflectCursor=0;
    float RefLpL=0.f, RefLpR=0.f, RefCoef=0.f;
    float DcLpL=0.f, DcLpR=0.f, DcOutL=0.f, DcOutR=0.f, DcCoef=0.f;
};
}
