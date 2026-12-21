#pragma once

#include "CoreMinimal.h"

namespace TourSound
{
// Accumulate per-wheel contributions on the game thread. A miss contributes nothing.
struct FRoad
{
    float Contact=0, Scrub=0, Turf=0, Loose=0, Kerb=0;
    void AddWheel(float LoadRatio, float SlipRad, float Brake, float BeyondEdgeCm, float KerbWeight, float SlipRatio=-1.f);
};

struct FFrame
{
    FRoad Road;
    float SpeedKph=0, Rpm=950, Throttle=0, ForwardG=0;
    int32 Gear=0;
    float Hood=0, Far=0;
    float Master=1, Engine=1, Wind=1, Tires=1;
    uint32 ResetId=0;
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

class FVoice
{
public:
    explicit FVoice(float SampleRate);
    void Render(const FFrame& Target, float* Stereo, int32 Frames);
    float GetRpm() const { return State.Rpm; }
    int32 GetGear() const { return State.Gear; }
    float GetShiftCut() const { return Cut; }

private:
    float Noise();
    float Motor(float NoiseSample);
    float RoadBed(float NoiseSample);
    void Mix(float* Stereo);
    void SelectGear(const FFrame& Target);
    FFrame State;
    float Rate, Dt, Fast, Slow, Release;
    uint32 Random=0x952ce931;
    float Phase=0, PulseTime=1, PulseGain=0, Wander=0, Jitter=0;
    int32 Cylinder=0;
    float ReturnWave[1024]={};
    int32 Delay=0, Cursor=0;
    float ShiftTime=0, Cut=0, Blip=0, Lift=0, Pop=0;
    float KerbPhase=0, Stone=0, SkidPhase=0, Flutter=0;
    FBand Collector, Pipe, Intake, Valves, Bark;
    FBand Tread, Gravel, Drumming, Ribs, Rubber, Air[2], Hiss[2], Gust;
};
}
