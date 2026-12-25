#pragma once

#include "CoreMinimal.h"

namespace TourSound
{
// Accumulate per-wheel contributions on the game thread. A miss contributes nothing.
struct FRoad
{
    float Contact=0, Scrub=0, Turf=0, Loose=0, Kerb=0;
    // Independent brake weight feeds the brake texture layer.
    float BrakeLoad=0;
    void AddWheel(float LoadRatio, float SlipRad, float Brake, float BeyondEdgeCm, float KerbWeight, float SlipRatio=-1.f);
};

struct FFrame
{
    FRoad Road;
    float SpeedKph=0, Rpm=950, Throttle=0, ForwardG=0;
    float RedlineRpm=8200.f;
    int32 Gear=0;
    float Hood=0, Far=0;
    float Master=1, Engine=1, Wind=1, Tires=1;
    uint32 ResetId=0;
    // Step 4: physics-driven GT3 gearbox/limiter state (false on EV preserves
    // the legacy presentation-derived audio timing).
    bool bPhysicsGearbox=false;
    float PhysicsShiftCut=0.f;
    float PhysicsBlip=0.f;
    bool bPhysicsLimiter=false;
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

// A single stereo racing-six voice. Fixed-size state only: no allocation or
// locking happens inside Render. All layers share the same firing model so
// engine, induction, mechanical, turbo and overrun events stay phase-locked.
class FVoice
{
public:
    explicit FVoice(float SampleRate);
    void Render(const FFrame& Target, float* Stereo, int32 Frames);
    float GetRpm() const { return State.Rpm; }
    int32 GetGear() const { return State.Gear; }
    float GetShiftCut() const { return Cut; }
    float GetLimiterCut() const { return LimiterCut; }

private:
    static constexpr int32 ExhaustModes=7;
    static constexpr int32 IntakeModes=5;
    static constexpr int32 ReflectSize=4096;

    float Noise();
    void Fire(int32 Bank);
    void EngineSample(float N, float& OutL, float& OutR);
    void RoadSample(float NL, float NR, float& OutL, float& OutR);
    float WindSample(int32 Side, float N);
    void Mix(float* Stereo);
    void SelectGear(const FFrame& Target);

    FFrame State;
    float Rate, Dt, Fast, Slow, Release;
    uint32 Random=0x952ce931;

    // Firing phases and per-bank combustion pulse state.
    float BankPhase[2]={0.f,.5f};
    float BankGain[2]={1.f,1.f}, BankAttack[2]={.012f,.012f};
    float BankInvW[2]={7.f,7.f}, BankEndD[2]={0.f,0.f}, BankNorm[2]={1.f,1.f};
    int32 NextCyl[2]={0,1};
    float CylinderJitter=0.f, Wander=0.f;

    // Drive envelopes and one-shot triggers.
    float ShiftTime=0, Cut=0, Blip=0, Lift=0;
    float PopEnv=0, PopSnap=0;
    float ClunkEnv=0, ClunkHi=0, ClunkPhase=0, ClunkPitch=150.f;
    bool bCutEngaged=false;
    float BlowEnv=0, BlowPhase=0;
    float TurboPhase=0, WhinePhase=0;
    float ValveEnv=0, ValvePhase1=0, ValvePhase2=0;
    float LimiterPhase=0, LimiterCut=0;
    bool bLimiterCutting=false;
    float Overrun=0, LoadSmooth=0;
    float RawTach=950.f, RawThrottle=0.f;
    float ValveDecay=0, PopDecay=0, PopSnapDecay=0, ClunkDecay=0, ClunkHiDecay=0;
    float BlowDecay=0, DcCoef=0, RefCoef=0;

    // Exhaust, induction, mechanical, turbo and transient filters.
    FBand ExhaustA[ExhaustModes], ExhaustB[ExhaustModes];
    FBand SubBand;
    FBand IntakeBand[IntakeModes];
    FBand IntakeAir[2];
    FBand ExhaustAir[3];
    FBand ValveBand[2];
    FBand PopLow, PopMid, PopHigh;
    FBand BlowBand[2];
    FBand SpoolBand;
    FBand ClunkBand[2];

    // Short open-track reflection taps and bus conditioning.
    float Reflect[ReflectSize]={};
    int32 ReflectCursor=0;
    float RefLpL=0, RefLpR=0, DcLpL=0, DcLpR=0, DcOutL=0, DcOutR=0;

    // Road, tyre, kerb and wind layers.
    float KerbPhase=0, Stone=0, SkidPhase=0, SkidPhase2=0, Flutter=0;
    FBand TreadLow, Tread, TreadL, TreadR, TreadHissL, TreadHissR;
    FBand Drumming, GrassRustle, Gravel, GravelHi;
    FBand RibsLow, Ribs, RibsHi;
    FBand Rubber, Rubber2, SquealNoiseBand;
    FBand BrakeBand, BrakeHiss;
    FBand Air[2], AirMid[2], Hiss[2], AirHigh[2], Gust;
};
}
