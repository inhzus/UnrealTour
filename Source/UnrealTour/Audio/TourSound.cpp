#include "TourSound.h"

namespace TourSound
{
namespace
{
float Unit(float X) { return FMath::Clamp(X,0.f,1.f); }

float Limit(float X)
{
    return X/FMath::Sqrt(1.f+X*X);
}
}

void FRoad::AddWheel(float LoadRatio, float SlipRad, float Brake, float BeyondEdgeCm, float KerbWeight, float SlipRatio)
{
    const float Weight=.25f*FMath::Sqrt(FMath::Clamp(LoadRatio,0.f,1.6f));
    const float Soft=FMath::SmoothStep(207.f,260.f,BeyondEdgeCm);
    const float Slip=FMath::SmoothStep(.035f,.16f,FMath::Abs(SlipRad));
    // Use modeled longitudinal slip where available. Legacy only has brake demand.
    const float Demand=SlipRatio>=0.f ? .38f*FMath::SmoothStep(.055f,.10f,SlipRatio) :
        .30f*FMath::SmoothStep(.68f,1.f,Brake);
    Contact+=Weight;
    Turf+=Weight*Soft;
    Loose+=Weight*FMath::SmoothStep(320.f,650.f,BeyondEdgeCm);
    Kerb+=Weight*KerbWeight;
    Scrub+=Weight*Unit(Slip+Demand)*(1.f-Soft);
}

void FBand::Tune(float Rate, float Hz, float Q)
{
    const float W=2.f*UE_PI*FMath::Min(Hz/Rate,.45f);
    const float Alpha=FMath::Sin(W)/(2.f*Q);
    A=Alpha/(1.f+Alpha);
    B=2.f*FMath::Cos(W)/(1.f+Alpha);
    C=(Alpha-1.f)/(Alpha+1.f);
}

FVoice::FVoice(float SampleRate)
    : Rate(FMath::Max(SampleRate,8000.f)), Dt(1.f/Rate),
      Fast(1.f-FMath::Exp(-Dt*140.f)), Slow(1.f-FMath::Exp(-Dt*24.f)), Release(FMath::Exp(-Dt*220.f))
{
    State.Master=0;
    Delay=FMath::Clamp(FMath::RoundToInt(.0047f*Rate),1,1024);
    Collector.Tune(Rate,112,1.45f);
    Pipe.Tune(Rate,305,1.8f);
    Intake.Tune(Rate,730,2.1f);
    Valves.Tune(Rate,3250,1.8f);
    Bark.Tune(Rate,1480,2.4f);
    Tread.Tune(Rate,485,.8f);
    Drumming.Tune(Rate,89,2.f);
    Gravel.Tune(Rate,2750,1.45f);
    Ribs.Tune(Rate,175,2.4f);
    Rubber.Tune(Rate,1160,4.8f);
    Gust.Tune(Rate,4,.65f);
    for (int32 I=0; I<2; ++I)
    {
        Air[I].Tune(Rate,240,.55f);
        Hiss[I].Tune(Rate,1900,.75f);
    }
}

float FVoice::Noise()
{
    Random^=Random<<13;
    Random^=Random>>17;
    Random^=Random<<5;
    return float(Random>>8)*(1.f/8388608.f)-1.f;
}

void FVoice::SelectGear(const FFrame& Target)
{
    // Signed forward speed and shift hysteresis are resolved by the dash.
    // Lateral speed belongs to the wind and tire mix, never the gearbox.
    const int32 Next=Target.Gear;
    if (Next!=State.Gear && Next>0 && State.Gear>0)
    {
        ShiftTime=.135f;
        Blip=Next<State.Gear ? 1.f : 0.f;
        Pop=.48f*State.Throttle;
    }
    State.Gear=Next;
}

float FVoice::Motor(float N)
{
    // Four-stroke six, alternating collectors. One 720-degree cycle per six firings.
    // Keep fixed-time exhaust pressure pulses as speed rises. Their spacing and
    // overlap drive the spectrum, with no pitch-shifted samples or loop boundaries.
    Wander+=Slow*(Jitter-Wander);
    const float Rpm=State.Rpm+Wander*(State.Rpm<1600.f ? 45.f : 19.f);
    const float Rev=Rpm/8200.f;
    const float Overrun=Unit((Rev-.2f)*2.f)*Unit(1.f-5.f*State.Throttle);
    const float Load=Unit((State.Throttle*(.82f+.24f*State.ForwardG)+.72f*Blip)*(1.f-Cut));
    Phase+=Rpm*Dt/20.f;
    if (Phase>=1.f)
    {
        Phase-=1.f;
        Cylinder=(Cylinder+1)%6;
        Jitter=Noise();
        PulseTime=Phase*20.f/Rpm;
        constexpr float Balance[]={1.1f,.56f,.85f,.84f,1.18f,.64f};
        PulseGain=Balance[Cylinder]*(1.f+.23f*Jitter);
        if (Overrun>.1f && Noise()>.88f) Pop=Lift*(.55f+.45f*Noise());
    }
    PulseTime+=Dt;
    const float T=Unit(PulseTime*(520.f+360.f*Load));
    const float Puff=PulseGain*16.f*T*T*(1.f-T)*(1.f-T);
    const float Tap=Unit(1.f-2250.f*PulseTime);
    const float Growl=FMath::Sin(UE_PI*(Phase+(Cylinder&1)));
    const float Fire=FMath::Sin(2.f*UE_PI*Phase);
    // A reflected pressure wave from a short open exhaust. The changing
    // relationship between flight time and firing interval moves the harmonics.
    const float Pressure=Puff*(1.f+.36f*N)+.14f*Growl+.08f*Fire-.48f*ReturnWave[Cursor];
    ReturnWave[Cursor]=Pressure;
    if (++Cursor==Delay) Cursor=0;
    const float Exhaust=1.35f*Collector.Tick(Pressure)+.86f*Pipe.Tick(Pressure);
    const float Breath=Intake.Tick(Pressure+.29f*Load*N);
    const float Mechanical=Valves.Tick(Tap+(.07f+.11f*Rev)*N);
    const float Crack=Bark.Tick(Tap*PulseGain+.69f*N*Pop);
    const float Gain=(.37f+.63f*Load+.12f*Overrun)*(1.f-.65f*Cut);
    const float Rear=(.70f*Limit(Exhaust*2.2f)+.06f*Fire+.105f*Growl)*Gain;
    const float Front=Breath*(.22f+1.18f*Load)+Crack*(.16f+.71f*Load+1.4f*Pop)+Mechanical*.42f;
    Pop*=1.f-63.f*Dt;
    Lift*=1.f-2.9f*Dt;
    Blip*=1.f-19.f*Dt;
    return Rear*(1.f-.43f*State.Hood)+Front*(.77f+.56f*State.Hood);
}

float FVoice::RoadBed(float N)
{
    const FRoad& Road=State.Road;
    const float Speed=State.SpeedKph/350.f;
    const float Moving=Unit(State.SpeedKph*.11f);
    const float Roll=Moving*(.24f+.76f*FMath::Sqrt(Speed));
    const float Hard=Road.Contact-Road.Turf;
    const float Asphalt=Tread.Tick(N)*Hard*.76f;
    const float Grass=Drumming.Tick(N)*Road.Turf*3.f;
    if (Noise()>1.f-.016f*Speed) Stone=1.f;
    Stone*=Release;
    const float Debris=Gravel.Tick(N)*(.21f*Road.Turf+Stone*Road.Loose*1.5f);

    // A rib roughly every half metre, with a decaying body resonance.
    KerbPhase+=State.SpeedKph*Dt/1.8f;
    if (KerbPhase>=1.f) KerbPhase-=1.f;
    const float Rib=Ribs.Tick(Unit(1.f-KerbPhase*7.f)+N*.23f)*Road.Kerb*2.3f;

    // Rubber squeal has both a wandering tonal mode and broad friction noise.
    Flutter+=Fast*(N-Flutter);
    SkidPhase+=Dt*(735.f+265.f*Road.Scrub+128.f*Speed+490.f*Flutter);
    if (SkidPhase>=1.f) SkidPhase-=1.f;
    const float Slide=Rubber.Tick(N)*1.65f+.22f*FMath::Sin(2.f*UE_PI*SkidPhase);
    return Roll*(Asphalt+Grass+Debris+Rib)+Moving*Road.Scrub*Slide;
}

void FVoice::Render(const FFrame& Target, float* Stereo, int32 Frames)
{
    // Fade briefly before clearing the filters, even if reset and a new tick
    // arrive in the same callback. The reset counter survives dropped snapshots.
    if (State.ResetId!=Target.ResetId)
    {
        while (Frames>0 && State.Master>.001f)
        {
            State.Master*=1.f-900.f*Dt;
            Mix(Stereo);
            Stereo+=2;
            --Frames;
        }
        if (!Frames) return;
        *this=FVoice(Rate);
        State.ResetId=Target.ResetId;
    }
    SelectGear(Target);
    if (State.Throttle>.5f && Target.Throttle<.12f) Lift=1.f;
    const float Tach=Target.Rpm;
    const float Speed=FMath::Clamp(Target.SpeedKph,0.f,350.f);
    for (int32 I=0; I<Frames; ++I)
    {
        ShiftTime=FMath::Max(0.f,ShiftTime-Dt);
        Cut+=Fast*((ShiftTime>.058f ? 1.f : 0.f)-Cut);
        State.Rpm+=Slow*(FMath::Clamp(Tach+Blip*480.f,950.f,8200.f)-State.Rpm);
        State.Throttle+=Slow*(Target.Throttle-State.Throttle);
        State.ForwardG+=Slow*(Target.ForwardG-State.ForwardG);
        State.SpeedKph+=Slow*(Speed-State.SpeedKph);
        State.Hood+=Slow*(Target.Hood-State.Hood);
        State.Far+=Slow*(Target.Far-State.Far);
        State.Engine+=Slow*(Target.Engine-State.Engine);
        State.Wind+=Slow*(Target.Wind-State.Wind);
        State.Tires+=Slow*(Target.Tires-State.Tires);
        State.Master+=Slow*(Target.Master-State.Master);
        State.Road.Contact+=Fast*(Target.Road.Contact-State.Road.Contact);
        State.Road.Scrub+=Fast*(Target.Road.Scrub-State.Road.Scrub);
        State.Road.Kerb+=Fast*(Target.Road.Kerb-State.Road.Kerb);
        State.Road.Turf+=Fast*(Target.Road.Turf-State.Road.Turf);
        State.Road.Loose+=Fast*(Target.Road.Loose-State.Road.Loose);

        Mix(Stereo);
        Stereo+=2;
    }
}

void FVoice::Mix(float* Stereo)
{
    const float Engine=Motor(Noise())*State.Engine*(1.f-.24f*State.Far);
    const float Road=RoadBed(Noise())*State.Tires;
    const float V=State.SpeedKph/350.f;
    const float Gusts=FMath::Clamp(1.f+12.f*Gust.Tick(Noise()),.62f,1.38f);
    const float Wind=State.Wind*V*(.8f+.65f*V)*Gusts*(1.f+.2f*State.Hood);
    for (int32 Side=0; Side<2; ++Side)
    {
        const float N=Noise();
        const float Rush=Air[Side].Tick(N)*1.55f+Hiss[Side].Tick(N)*(.23f+.32f*V);
        *Stereo++=.49f*State.Master*Limit(.86f*Engine+Road+Wind*Rush);
    }
}
}
