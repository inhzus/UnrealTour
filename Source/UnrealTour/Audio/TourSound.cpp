#include "TourSound.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

namespace TourSound
{
namespace
{
constexpr float Gt3OnRpms[FSampleBank::Gt3OnCount]={1450.f, 2800.f, 4400.f, 6200.f, 7800.f};
constexpr float Gt3OffRpms[FSampleBank::Gt3OffCount]={2600.f, 4800.f, 7200.f};

FORCEINLINE float Unit(float X) { return FMath::Clamp(X,0.f,1.f); }

FORCEINLINE float Limit(float X)
{
    return X/FMath::Sqrt(1.f+X*X);
}

// Fast branchless Padé [3/2] tanh approximation (< 0.002 error on [-1.5, 1.5], exact ±1.0 clamp at ±3.0).
FORCEINLINE float FastTanh(float X)
{
    const float C=FMath::Clamp(X,-3.f,3.f);
    const float C2=C*C;
    return C*(27.f+C2)/(27.f+9.f*C2);
}

// Transparent below 0.76 full scale and smoothly rounded to a 0.88 ceiling (~ -1.1 dBFS headroom).
FORCEINLINE float SoftCeil(float X)
{
    const float A=FMath::Abs(X);
    if (A<=.76f) return X;
    const float Y=.76f+.12f*FMath::Tanh((A-.76f)/.12f);
    return X<0.f ? -Y : Y;
}

// 4-point Catmull-Rom / cubic Hermite interpolation on a circular stereo loop.
FORCEINLINE void SampleLoopCubic(const FSample& S, double& Cursor, double Step, float& OutL, float& OutR)
{
    if (!S.bLoaded || S.NumFrames<4)
    {
        OutL=0.f;
        OutR=0.f;
        return;
    }
    const int32 N=S.NumFrames;
    Cursor+=Step;
    if (Cursor>=double(N)) Cursor=FMath::Fmod(Cursor,double(N));
    else if (Cursor<0.0) Cursor+=double(N);

    const int32 I1=int32(Cursor);
    const float T=float(Cursor-double(I1));
    const int32 I0=(I1==0) ? (N-1) : (I1-1);
    const int32 I2=(I1+1>=N) ? 0 : (I1+1);
    const int32 I3=(I2+1>=N) ? 0 : (I2+1);

    const float T2=T*T;
    const float T3=T2*T;
    const float* L=S.Left.GetData();
    const float* R=S.Right.GetData();

    auto Interp=[&](const float* P)->float
    {
        const float Y0=P[I0], Y1=P[I1], Y2=P[I2], Y3=P[I3];
        const float A=-.5f*Y0+1.5f*Y1-1.5f*Y2+.5f*Y3;
        const float B=Y0-2.5f*Y1+2.f*Y2-.5f*Y3;
        const float C=-.5f*Y0+.5f*Y2;
        return ((A*T+B)*T+C)*T+Y1;
    };
    OutL=Interp(L);
    OutR=Interp(R);
}

// Lightweight linear interpolation on mono point-source loops for spatialized rival cars.
FORCEINLINE float SampleLoopLinearMono(const FSample& S, double& Cursor, double Step)
{
    if (!S.bLoaded || S.NumFrames<4) return 0.f;
    const int32 N=S.NumFrames;
    Cursor+=Step;
    if (Cursor>=double(N))
    {
        Cursor-=double(N);
        if (Cursor>=double(N)) Cursor=FMath::Fmod(Cursor,double(N));
    }
    else if (Cursor<0.0)
    {
        Cursor+=double(N);
        if (Cursor<0.0) Cursor=FMath::Fmod(Cursor,double(N))+double(N);
    }
    const int32 I0=int32(Cursor);
    const int32 I1=(I0+1>=N) ? 0 : (I0+1);
    const float T=float(Cursor-double(I0));
    const float* L=S.Left.GetData();
    return L[I0]+T*(L[I1]-L[I0]);
}

bool LoadWav16(const FString& Path, FSample& Out)
{
    TArray<uint8> Bytes;
    if (!FFileHelper::LoadFileToArray(Bytes,*Path) || Bytes.Num()<44) return false;
    auto U16=[&](int32 At)->uint16 { return uint16(Bytes[At])|(uint16(Bytes[At+1])<<8); };
    auto U32=[&](int32 At)->uint32
    {
        return uint32(Bytes[At])|(uint32(Bytes[At+1])<<8)|(uint32(Bytes[At+2])<<16)|(uint32(Bytes[At+3])<<24);
    };
    if (U32(0)!=0x46464952u || U32(8)!=0x45564157u) return false; // RIFF / WAVE

    int32 Channels=0, Rate=48000, Bits=0;
    int32 DataOffset=-1, DataSize=0;
    int32 Pos=12;
    while (Pos+8<=Bytes.Num())
    {
        const uint32 Id=U32(Pos);
        const uint32 Size=U32(Pos+4);
        Pos+=8;
        if (Pos+int32(Size)>Bytes.Num()) break;
        if (Id==0x20746d66u && Size>=16) // fmt
        {
            const uint16 Format=U16(Pos);
            if (Format!=1) return false; // PCM only
            Channels=U16(Pos+2);
            Rate=int32(U32(Pos+4));
            Bits=U16(Pos+14);
        }
        else if (Id==0x61746164u) // data
        {
            DataOffset=Pos;
            DataSize=int32(Size);
        }
        Pos+=int32(Size)+(Size&1);
    }
    if (DataOffset<0 || Bits!=16 || (Channels!=1 && Channels!=2) || Rate<8000) return false;
    const int32 FrameBytes=Channels*2;
    const int32 Frames=DataSize/FrameBytes;
    if (Frames<16) return false;

    Out.SampleRate=Rate;
    Out.NumFrames=Frames;
    Out.Left.SetNumUninitialized(Frames);
    Out.Right.SetNumUninitialized(Frames);
    const int16* Pcm=reinterpret_cast<const int16*>(Bytes.GetData()+DataOffset);
    constexpr float Inv=1.f/32768.f;
    if (Channels==2)
    {
        for (int32 I=0; I<Frames; ++I)
        {
            Out.Left[I]=float(Pcm[I*2])*Inv;
            Out.Right[I]=float(Pcm[I*2+1])*Inv;
        }
    }
    else
    {
        for (int32 I=0; I<Frames; ++I)
        {
            const float V=float(Pcm[I])*Inv;
            Out.Left[I]=V;
            Out.Right[I]=V;
        }
    }
    Out.bLoaded=true;
    return true;
}

TSharedRef<const FSampleBank, ESPMode::ThreadSafe> BuildSampleBank()
{
    TSharedRef<FSampleBank, ESPMode::ThreadSafe> B=MakeShared<FSampleBank, ESPMode::ThreadSafe>();
    const FString Dir=FPaths::Combine(FPaths::ProjectContentDir(),TEXT("Audio"),TEXT("Samples"));
    auto Load=[&](const TCHAR* Name, FSample& Dest)
    {
        if (LoadWav16(FPaths::Combine(Dir,Name),Dest)) ++B->LoadedCount;
    };

    Load(TEXT("gt3_v10_on_1450.wav"), B->Gt3On[0]);
    Load(TEXT("gt3_v10_on_2800.wav"), B->Gt3On[1]);
    Load(TEXT("gt3_v10_on_4400.wav"), B->Gt3On[2]);
    Load(TEXT("gt3_v10_on_6200.wav"), B->Gt3On[3]);
    Load(TEXT("gt3_v10_on_7800.wav"), B->Gt3On[4]);

    Load(TEXT("gt3_v10_off_2600.wav"), B->Gt3Off[0]);
    Load(TEXT("gt3_v10_off_4800.wav"), B->Gt3Off[1]);
    Load(TEXT("gt3_v10_off_7200.wav"), B->Gt3Off[2]);

    Load(TEXT("gt3_gearbox_whine.wav"),  B->Gt3Gearbox);
    Load(TEXT("gt3_upshift_bark.wav"),   B->Gt3UpshiftBark);
    Load(TEXT("gt3_downshift_blip.wav"), B->Gt3DownshiftBlip);
    Load(TEXT("gt3_exhaust_pop.wav"),    B->Gt3ExhaustPop);

    Load(TEXT("ev_su7_inverter_low.wav"), B->EvInverterLow);
    Load(TEXT("ev_su7_motor_high.wav"),   B->EvMotorHigh);
    Load(TEXT("ev_su7_regen_whine.wav"),  B->EvRegenWhine);
    Load(TEXT("ev_su7_torque_surge.wav"), B->EvTorqueSurge);

    Load(TEXT("track_tire_roll.wav"),    B->TrackTireRoll);
    Load(TEXT("track_tire_scrub.wav"),   B->TrackTireScrub);
    Load(TEXT("track_tire_squeal.wav"),  B->TrackTireSqueal);
    Load(TEXT("track_kerb_rumble.wav"),  B->TrackKerbRumble);
    Load(TEXT("track_grass_turf.wav"),   B->TrackGrassTurf);
    Load(TEXT("track_gravel_loose.wav"), B->TrackGravelLoose);
    Load(TEXT("track_aero_wind.wav"),    B->TrackAeroWind);
    Load(TEXT("track_brake_bite.wav"),   B->TrackBrakeBite);

    return B;
}
}

TSharedRef<const FSampleBank, ESPMode::ThreadSafe> FSampleBank::Get()
{
    static TSharedRef<const FSampleBank, ESPMode::ThreadSafe> Instance=BuildSampleBank();
    return Instance;
}

void FRoad::AddWheel(float LoadRatio, float SlipRad, float Brake, float BeyondEdgeCm, float KerbWeight, float SlipRatio)
{
    const float Weight=.25f*FMath::Sqrt(FMath::Clamp(LoadRatio,0.f,1.6f));
    const float Soft=FMath::SmoothStep(207.f,260.f,BeyondEdgeCm);
    const float AbsSlip=FMath::Abs(SlipRad);
    const float Lateral=FMath::SmoothStep(.035f,.16f,AbsSlip);
    // Use modeled longitudinal slip where available. Legacy only has brake demand.
    const float LongSlip=SlipRatio>=0.f ? FMath::SmoothStep(.055f,.10f,SlipRatio) : 0.f;
    const float Demand=SlipRatio>=0.f ? .38f*LongSlip : .30f*FMath::SmoothStep(.68f,1.f,Brake);
    Contact+=Weight;
    Turf+=Weight*Soft;
    TurfSlip+=Weight*Soft*FMath::SmoothStep(.025f,.22f,AbsSlip);
    Loose+=Weight*FMath::SmoothStep(320.f,650.f,BeyondEdgeCm);
    Kerb+=Weight*KerbWeight;
    Scrub+=Weight*Unit(Lateral+Demand)*(1.f-Soft);
    BrakeLoad+=Weight*Unit(Brake)*(1.f-Soft);
}

void FBand::Tune(float Rate, float Hz, float Q)
{
    const float W=2.f*UE_PI*FMath::Min(Hz/Rate,.45f);
    const float Alpha=FMath::Sin(W)/(2.f*Q);
    A=Alpha/(1.f+Alpha);
    B=2.f*FMath::Cos(W)/(1.f+Alpha);
    C=(Alpha-1.f)/(Alpha+1.f);
}

float FVoice::DetuneForCar(int32 CarIndex)
{
    static constexpr float Table[8]={
        1.000f, 1.018f, 0.984f, 1.029f,
        0.973f, 1.011f, 0.991f, 1.023f
    };
    return Table[uint32(FMath::Max(CarIndex,0))&7u];
}

void FVoice::FBallisticLimiter::Init(float SampleRate, float AttackMs, float ReleaseMs, float InThreshold, float InHeadroom)
{
    AttackCoef=1.f-FMath::Exp(-1.f/FMath::Max(AttackMs*.001f*SampleRate,1.f));
    ReleaseCoef=1.f-FMath::Exp(-1.f/FMath::Max(ReleaseMs*.001f*SampleRate,1.f));
    Threshold=FMath::Max(InThreshold,.05f);
    Headroom=FMath::Max(InHeadroom,.05f);
    Env=0.f;
}

float FVoice::FBallisticLimiter::Process(float& L, float& R)
{
    const float Peak=FMath::Max(FMath::Abs(L),FMath::Abs(R));
    const float Coef=(Peak>Env) ? AttackCoef : ReleaseCoef;
    Env+=Coef*(Peak-Env);
    float Gain=1.f;
    if (Env>Threshold)
    {
        const float TargetOut=Threshold+Headroom*FastTanh((Env-Threshold)/Headroom);
        Gain=TargetOut/Env;
    }
    L*=Gain;
    R*=Gain;
    return Gain;
}

void FVoice::FRivalVoice::Reset()
{
    CarIndex=-1;
    Profile=EVehicleProfile::GT3_V10;
    bActive=false;
    bReleasing=false;
    bHeroTier=true;
    SlotEnv=0.f;
    Detune=1.f;
    TimbreTilt=0.f;
    Rpm=950.f; SpeedKph=0.f; Throttle=0.f;
    PrevThrottle=0.f; Lift=0.f; PopCooldown=0.f;
    LoadSmooth=0.f; Overrun=0.f;
    MotorRpm=0.f; MotorLoad=0.f; RegenLoad=0.f;
    TireScrub=0.f; Kerb=0.f;
    DistanceM=100.f; Pan=0.f; FrontDot=0.f; ExhaustDot=0.f;
    Doppler=1.f;
    Cut=0.f; Blip=0.f;
    Gear=0;
    bCutEngaged=false;
    bBlipEngaged=false;
    for (int32 I=0; I<FSampleBank::Gt3OnCount; ++I) Gt3OnPos[I]=0.0;
    for (int32 I=0; I<FSampleBank::Gt3OffCount; ++I) Gt3OffPos[I]=0.0;
    EvLowPos=EvHighPos=EvRegenPos=SquealPos=KerbPos=0.0;
    for (int32 I=0; I<MaxRivalOneShots; ++I) OneShots[I]={};
    AirLp=0.f;
    PrevGainL=PrevGainR=PrevRefGain=0.f;
    FMemory::Memzero(ItdBuf,sizeof(ItdBuf));
    ItdCursor=0;
    LastTarget={};
}

void FVoice::FRivalVoice::BindNewCar(const FRivalFrame& Target, bool bInHeroTier)
{
    Reset();
    CarIndex=Target.CarIndex;
    Profile=Target.Profile;
    bActive=true;
    bReleasing=false;
    bHeroTier=bInHeroTier;
    SlotEnv=0.f;
    Detune=DetuneForCar(CarIndex);
    static constexpr float Tilts[8]={0.f, .09f, -.08f, .12f, -.11f, .06f, -.05f, .08f};
    TimbreTilt=Tilts[uint32(FMath::Max(CarIndex,0))&7u];

    // Snap kinematics & powertrain state immediately while SlotEnv==0 so newly entering
    // rivals never pitch-swoop from idle or trigger false shift barks.
    Rpm=FMath::Clamp(FMath::IsFinite(Target.Rpm) ? Target.Rpm : 950.f,900.f,9200.f);
    SpeedKph=FMath::Clamp(FMath::IsFinite(Target.SpeedKph) ? Target.SpeedKph : 0.f,0.f,360.f);
    Throttle=Unit(FMath::IsFinite(Target.Throttle) ? Target.Throttle : 0.f);
    PrevThrottle=Throttle;
    Lift=0.f;
    PopCooldown=0.f;
    const float Rev=Unit((Rpm-1200.f)/7400.f);
    LoadSmooth=(Profile==EVehicleProfile::EV_SU7Ultra) ? Unit(Target.MotorLoad) : Unit(Throttle*.92f);
    Overrun=(Profile==EVehicleProfile::EV_SU7Ultra) ? Unit(Target.RegenLoad) : Unit((Rev-.12f)*1.9f)*Unit(1.f-3.8f*Throttle);
    MotorRpm=FMath::Clamp(FMath::IsFinite(Target.MotorRpm) ? Target.MotorRpm : 0.f,0.f,32000.f);
    MotorLoad=Unit(FMath::IsFinite(Target.MotorLoad) ? Target.MotorLoad : 0.f);
    RegenLoad=Unit(FMath::IsFinite(Target.RegenLoad) ? Target.RegenLoad : 0.f);
    TireScrub=FMath::Clamp(FMath::IsFinite(Target.TireScrub) ? Target.TireScrub : 0.f,0.f,2.f);
    Kerb=FMath::Clamp(FMath::IsFinite(Target.Kerb) ? Target.Kerb : 0.f,0.f,2.f);
    DistanceM=FMath::Max(FMath::IsFinite(Target.DistanceM) ? Target.DistanceM : 100.f,0.5f);
    Pan=FMath::Clamp(FMath::IsFinite(Target.Pan) ? Target.Pan : 0.f,-1.f,1.f);
    FrontDot=FMath::Clamp(FMath::IsFinite(Target.FrontDot) ? Target.FrontDot : 0.f,-1.f,1.f);
    ExhaustDot=FMath::Clamp(FMath::IsFinite(Target.ExhaustDot) ? Target.ExhaustDot : 0.f,-1.f,1.f);
    const float Closing=FMath::Clamp(FMath::IsFinite(Target.RadialVelMps) ? Target.RadialVelMps : 0.f,-95.f,95.f);
    Doppler=FMath::Clamp(343.f/(343.f-Closing),.72f,1.38f);
    Gear=Target.Gear;
    Cut=Unit(Target.PhysicsShiftCut);
    Blip=Unit(Target.PhysicsBlip);
    bCutEngaged=Cut>.48f;
    bBlipEngaged=Blip>.35f;

    // Deterministic per-car loop phase stagger prevents identical GT3/EV cars from comb-filtering.
    const uint32 Seed=uint32(FMath::Max(CarIndex,0)+1);
    for (int32 I=0; I<FSampleBank::Gt3OnCount; ++I) Gt3OnPos[I]=double(Seed*7919u+uint32(I)*2311u);
    for (int32 I=0; I<FSampleBank::Gt3OffCount; ++I) Gt3OffPos[I]=double(Seed*6131u+uint32(I)*1997u);
    EvLowPos=double(Seed*5381u);
    EvHighPos=double(Seed*4219u);
    EvRegenPos=double(Seed*3571u);
    SquealPos=double(Seed*2903u);
    KerbPos=double(Seed*1789u);
    LastTarget=Target;
}

void FVoice::FRivalVoice::TriggerOneShot(const FSample& Sample, float Pitch, float Gain)
{
    if (!Sample.bLoaded || Sample.NumFrames<16 || Gain<=.002f) return;
    int32 Slot=0;
    double BestCursor=-1.0;
    for (int32 I=0; I<MaxRivalOneShots; ++I)
    {
        if (!OneShots[I].bActive) { Slot=I; break; }
        if (OneShots[I].Cursor>BestCursor) { BestCursor=OneShots[I].Cursor; Slot=I; }
    }
    OneShots[Slot]={&Sample, 0.0, FMath::Clamp(Pitch,.55f,1.9f), Gain, true};
}

FVoice::FVoice(float SampleRate)
    : Bank(FSampleBank::Get()),
      Rate(FMath::Max(SampleRate,8000.f)),
      Dt(1.f/Rate),
      Fast(1.f-FMath::Exp(-Dt*140.f)),
      Slow(1.f-FMath::Exp(-Dt*26.f))
{
    State.Master=0.f;
    DcCoef=1.f-FMath::Exp(-2.f*UE_PI*22.f*Dt);
    RefCoef=1.f-FMath::Exp(-2.f*UE_PI*4200.f*Dt);
    HoodLpCoef=1.f-FMath::Exp(-2.f*UE_PI*1650.f*Dt);
    EgoLowMidBand.Tune(Rate,220.f,.85f);
    RivalMudBandL.Tune(Rate,220.f,1.0f);
    RivalMudBandR.Tune(Rate,220.f,1.0f);
    RivalLimiter.Init(Rate,3.f,140.f,.62f,.38f);
    MasterLimiter.Init(Rate,3.f,160.f,.62f,.38f);

    // Offset initial loop phases slightly so layers never align mechanically.
    for (int32 I=0; I<FSampleBank::Gt3OnCount; ++I) Gt3OnPos[I]=double(I*1733);
    for (int32 I=0; I<FSampleBank::Gt3OffCount; ++I) Gt3OffPos[I]=double(I*2111);
    for (int32 I=0; I<MaxRivals; ++I) RivalVoices[I].Reset();
}

void FVoice::ResetVoiceState(const FFrame& Target)
{
    // Reset in-place (avoiding a ~27 KB audio-thread stack temporary) and snap
    // continuous telemetry while Master==0 so focus cuts never pitch-swoop.
    const uint32 SavedImpactId=LastConsumedImpactId;
    const uint32 SavedStartToneId=LastConsumedStartToneId;
    State={};
    State.ResetId=Target.ResetId;
    State.Profile=Target.Profile;
    State.Master=0.f;
    State.RedlineRpm=Target.RedlineRpm;
    State.bPhysicsGearbox=Target.bPhysicsGearbox;
    State.bPhysicsLimiter=Target.bPhysicsLimiter;
    State.Gear=Target.Gear;
    State.Rpm=FMath::Clamp(FMath::IsFinite(Target.Rpm) ? Target.Rpm : 950.f,950.f,9000.f);
    State.SpeedKph=FMath::Clamp(FMath::IsFinite(Target.SpeedKph) ? Target.SpeedKph : 0.f,0.f,360.f);
    State.Throttle=Unit(FMath::IsFinite(Target.Throttle) ? Target.Throttle : 0.f);
    State.ForwardG=FMath::IsFinite(Target.ForwardG) ? Target.ForwardG : 0.f;
    State.MotorRpm=FMath::Clamp(FMath::IsFinite(Target.MotorRpm) ? Target.MotorRpm : 0.f,0.f,32000.f);
    State.MotorLoad=Unit(FMath::IsFinite(Target.MotorLoad) ? Target.MotorLoad : 0.f);
    State.RegenLoad=Unit(FMath::IsFinite(Target.RegenLoad) ? Target.RegenLoad : 0.f);
    State.Hood=Unit(Target.Hood);
    State.Far=Unit(Target.Far);
    State.Engine=Unit(Target.Engine);
    State.Wind=Unit(Target.Wind);
    State.Tires=Unit(Target.Tires);
    State.Rivals=Unit(Target.Rivals);
    State.Impacts=Unit(Target.Impacts);
    State.StartLights=Unit(FMath::IsFinite(Target.StartLights) ? Target.StartLights : 0.f);
    State.Road=Target.Road;

    for (int32 I=0; I<FSampleBank::Gt3OnCount; ++I) Gt3OnPos[I]=double(I*1733);
    for (int32 I=0; I<FSampleBank::Gt3OffCount; ++I) Gt3OffPos[I]=double(I*2111);
    Gt3GearboxPos=EvLowPos=EvHighPos=EvRegenPos=EvTorquePos=0.0;
    TireRollPos=TireScrubPos=TireSquealPos=KerbPos=GrassPos=GravelPos=WindPos=BrakePos=0.0;
    for (int32 I=0; I<MaxOneShots; ++I) OneShots[I]={};

    ShiftTime=0.f;
    Cut=Target.bPhysicsGearbox ? Unit(Target.PhysicsShiftCut) : 0.f;
    Blip=Target.bPhysicsGearbox ? Unit(Target.PhysicsBlip) : 0.f;
    Lift=0.f;
    const float Rev=Unit((State.Rpm-1200.f)/7400.f);
    LoadSmooth=(State.Profile==EVehicleProfile::EV_SU7Ultra) ? State.MotorLoad : Unit(State.Throttle*.90f+.78f*Blip);
    Overrun=(State.Profile==EVehicleProfile::EV_SU7Ultra) ? State.RegenLoad : Unit((Rev-.12f)*1.9f)*Unit(1.f-3.8f*State.Throttle);
    RawTach=State.Rpm;
    RawThrottle=State.Throttle;
    LimiterPhase=0.f; LimiterCut=0.f;
    PopCooldown=0.f;
    GustPhase=0.f;
    EgoLowMidEnv=0.f;
    LastMudCarveDb=0.f;
    LastMasterLimGain=1.f;
    bLimiterCutting=false;
    bCutEngaged=Cut>.48f;
    bBlipEngaged=Blip>.35f;

    HoodLpL=HoodLpR=0.f;
    FMemory::Memzero(Reflect,sizeof(Reflect));
    ReflectCursor=0;
    RefLpL=RefLpR=0.f;
    DcLpL=DcLpR=DcOutL=DcOutR=0.f;
    EgoLowMidBand.Reset();
    RivalMudBandL.Reset();
    RivalMudBandR.Reset();
    RivalLimiter.Reset();
    MasterLimiter.Reset();

    for (int32 I=0; I<MaxRivals; ++I) RivalVoices[I].Reset();
    FMemory::Memzero(RivalReflect,sizeof(RivalReflect));
    RivalReflectCursor=0;
    RivalRefLpL=RivalRefLpR=0.f;
    for (int32 I=0; I<MaxImpactVoices; ++I) ImpactVoices[I]={};
    LastConsumedImpactId=SavedImpactId;
    StartToneVoice={};
    LastConsumedStartToneId=SavedStartToneId;
}

int32 FVoice::GetActiveRivalCount() const
{
    int32 Count=0;
    for (int32 I=0; I<MaxRivals; ++I) if (RivalVoices[I].bActive) ++Count;
    return Count;
}

int32 FVoice::GetActiveHeroRivalCount() const
{
    int32 Count=0;
    for (int32 I=0; I<MaxRivals; ++I) if (RivalVoices[I].bActive && RivalVoices[I].bHeroTier) ++Count;
    return Count;
}

int32 FVoice::GetActiveImpactCount() const
{
    int32 Count=0;
    for (int32 I=0; I<MaxImpactVoices; ++I) if (ImpactVoices[I].bActive) ++Count;
    return Count;
}

float FVoice::GetReflectWet() const
{
    const float DryHood=1.f-Unit(State.Hood);
    if (State.Profile==EVehicleProfile::EV_SU7Ultra)
        return DryHood*(.07f+.45f*Unit(State.Far));
    return DryHood*(.08f+.48f*Unit(State.Far));
}

float FVoice::Noise()
{
    Random^=Random<<13;
    Random^=Random>>17;
    Random^=Random<<5;
    return float(Random>>8)*(1.f/8388608.f)-1.f;
}

void FVoice::TriggerOneShot(const FSample& Sample, float Pitch, float Gain)
{
    if (!Sample.bLoaded || Sample.NumFrames<16 || Gain<=.001f) return;
    int32 Slot=0;
    double BestCursor=-1.0;
    for (int32 I=0; I<MaxOneShots; ++I)
    {
        if (!OneShots[I].bActive) { Slot=I; break; }
        if (OneShots[I].Cursor>BestCursor) { BestCursor=OneShots[I].Cursor; Slot=I; }
    }
    OneShots[Slot]={&Sample, 0.0, FMath::Clamp(Pitch,.5f,2.0f), Gain, true};
}

void FVoice::RenderOneShots(float& OutL, float& OutR)
{
    OutL=0.f;
    OutR=0.f;
    for (int32 I=0; I<MaxOneShots; ++I)
    {
        FOneShot& OS=OneShots[I];
        if (!OS.bActive || !OS.Sample) continue;
        const FSample& S=*OS.Sample;
        const int32 Idx=int32(OS.Cursor);
        if (Idx>=S.NumFrames-1)
        {
            OS.bActive=false;
            continue;
        }
        const float Frac=float(OS.Cursor-double(Idx));
        const float L=S.Left[Idx]+Frac*(S.Left[Idx+1]-S.Left[Idx]);
        const float R=S.Right[Idx]+Frac*(S.Right[Idx+1]-S.Right[Idx]);
        OutL+=L*OS.Gain;
        OutR+=R*OS.Gain;
        OS.Cursor+=double(OS.Pitch)*(double(S.SampleRate)/double(Rate));
    }
}

void FVoice::SelectGear(const FFrame& Target)
{
    const int32 Next=Target.Gear;
    if (State.Profile==EVehicleProfile::GT3_V10 && Next!=State.Gear && Next>0 && State.Gear>0)
    {
        ShiftTime=.135f;
        const bool bDown=Next<State.Gear;
        if (!Target.bPhysicsGearbox)
        {
            Blip=bDown ? 1.f : 0.f;
            if (bDown)
                TriggerOneShot(Bank->Gt3DownshiftBlip, .94f+.10f*Unit(State.Rpm/8600.f), .72f);
            else
                TriggerOneShot(Bank->Gt3UpshiftBark, .95f+.12f*Unit(State.Throttle), .78f);
        }
    }
    State.Gear=Next;
}

void FVoice::Gt3EngineSample(float& OutL, float& OutR)
{
    const float Rpm=FMath::Clamp(State.Rpm,900.f,9200.f);
    const float Rev=Unit((Rpm-1200.f)/7400.f);
    const float Thr=Unit(State.Throttle);
    const float TargetLoad=Unit(Thr*(.88f+.20f*FMath::Max(State.ForwardG,0.f))+.78f*Blip);
    LoadSmooth+=Slow*(TargetLoad-LoadSmooth);
    const float OverrunWant=Unit((Rev-.12f)*1.9f)*Unit(1.f-3.8f*Thr);
    Overrun+=Slow*(OverrunWant-Overrun);
    const float RateScale=48000.f/Rate;

    // Hard ignition-cut limiter (physics-driven on GT3, presentation fallback on legacy).
    const bool bLimWant=State.bPhysicsGearbox ? State.bPhysicsLimiter :
        (RawTach>=State.RedlineRpm-120.f && RawThrottle>.55f);
    if (bLimWant)
    {
        LimiterPhase+=Dt*(16.f+7.f*Rev);
        if (LimiterPhase>=1.f) LimiterPhase-=1.f;
        const bool bCut=LimiterPhase<.50f;
        if (bCut!=bLimiterCutting && PopCooldown<=0.f)
        {
            TriggerOneShot(Bank->Gt3ExhaustPop, 1.05f+.12f*Noise(), .65f);
            PopCooldown=.065f;
        }
        bLimiterCutting=bCut;
    }
    else
    {
        LimiterPhase=0.f;
        bLimiterCutting=false;
    }
    LimiterCut+=Fast*((bLimiterCutting ? 1.f : 0.f)-LimiterCut);

    // Physics-driven shift cut & auto-blip one-shot triggers.
    if (Cut>.48f) bCutEngaged=true;
    else if (bCutEngaged && Cut<.22f)
    {
        bCutEngaged=false;
        if (State.bPhysicsGearbox)
            TriggerOneShot(Bank->Gt3UpshiftBark, .94f+.14f*Rev, .82f);
        else if (Thr>.25f)
            TriggerOneShot(Bank->Gt3ExhaustPop, .98f+.10f*Noise(), .58f);
    }

    if (State.bPhysicsGearbox)
    {
        if (Blip>.35f && !bBlipEngaged)
        {
            bBlipEngaged=true;
            TriggerOneShot(Bank->Gt3DownshiftBlip, .92f+.14f*Rev, .78f);
        }
        else if (Blip<.12f)
        {
            bBlipEngaged=false;
        }
    }

    // Occasional overrun exhaust pops on high-RPM lift-off.
    PopCooldown=FMath::Max(0.f,PopCooldown-Dt);
    if (Overrun>.22f && Thr<.18f && PopCooldown<=0.f)
    {
        const float Prob=(.65f+2.2f*Overrun+1.6f*Lift)*Dt;
        if (.5f*(Noise()+1.f)<Prob)
        {
            TriggerOneShot(Bank->Gt3ExhaustPop, .86f+.28f*Rev+.08f*Noise(), .42f+.28f*Overrun);
            PopCooldown=.11f+.14f*FMath::Abs(Noise());
        }
    }
    Lift*=1.f-2.8f*Dt;

    // 1) Multi-RPM-band ON-THROTTLE 5.2L V10 crossfade (adjacent bands equal-power blend).
    float OnL=0.f, OnR=0.f;
    {
        int32 HiIdx=FSampleBank::Gt3OnCount-1;
        for (int32 I=0; I<FSampleBank::Gt3OnCount; ++I)
        {
            if (Rpm<=Gt3OnRpms[I]) { HiIdx=I; break; }
        }
        const int32 LoIdx=FMath::Max(0,HiIdx-1);
        const float Span=FMath::Max(Gt3OnRpms[HiIdx]-Gt3OnRpms[LoIdx],1.f);
        const float Alpha=(LoIdx==HiIdx) ? 0.f : Unit((Rpm-Gt3OnRpms[LoIdx])/Span);
        const float WLo=FMath::Cos(Alpha*.5f*UE_PI);
        const float WHi=FMath::Sin(Alpha*.5f*UE_PI);

        float L0=0.f, R0=0.f, L1=0.f, R1=0.f;
        const double Pitch0=double(FMath::Clamp(Rpm/Gt3OnRpms[LoIdx],.55f,1.45f))*double(RateScale);
        SampleLoopCubic(Bank->Gt3On[LoIdx],Gt3OnPos[LoIdx],Pitch0,L0,R0);
        if (HiIdx!=LoIdx)
        {
            const double Pitch1=double(FMath::Clamp(Rpm/Gt3OnRpms[HiIdx],.55f,1.45f))*double(RateScale);
            SampleLoopCubic(Bank->Gt3On[HiIdx],Gt3OnPos[HiIdx],Pitch1,L1,R1);
            OnL=L0*WLo+L1*WHi;
            OnR=R0*WLo+R1*WHi;
        }
        else
        {
            OnL=L0;
            OnR=R0;
        }
    }

    // 2) Multi-RPM-band OFF-THROTTLE overrun/deceleration V10 crossfade.
    float OffL=0.f, OffR=0.f;
    if (Overrun>.01f || LoadSmooth<.75f)
    {
        int32 HiIdx=FSampleBank::Gt3OffCount-1;
        for (int32 I=0; I<FSampleBank::Gt3OffCount; ++I)
        {
            if (Rpm<=Gt3OffRpms[I]) { HiIdx=I; break; }
        }
        const int32 LoIdx=FMath::Max(0,HiIdx-1);
        const float Span=FMath::Max(Gt3OffRpms[HiIdx]-Gt3OffRpms[LoIdx],1.f);
        const float Alpha=(LoIdx==HiIdx) ? 0.f : Unit((Rpm-Gt3OffRpms[LoIdx])/Span);
        const float WLo=FMath::Cos(Alpha*.5f*UE_PI);
        const float WHi=FMath::Sin(Alpha*.5f*UE_PI);

        float L0=0.f, R0=0.f, L1=0.f, R1=0.f;
        const double Pitch0=double(FMath::Clamp(Rpm/Gt3OffRpms[LoIdx],.55f,1.45f))*double(RateScale);
        SampleLoopCubic(Bank->Gt3Off[LoIdx],Gt3OffPos[LoIdx],Pitch0,L0,R0);
        if (HiIdx!=LoIdx)
        {
            const double Pitch1=double(FMath::Clamp(Rpm/Gt3OffRpms[HiIdx],.55f,1.45f))*double(RateScale);
            SampleLoopCubic(Bank->Gt3Off[HiIdx],Gt3OffPos[HiIdx],Pitch1,L1,R1);
            OffL=L0*WLo+L1*WHi;
            OffR=R0*WLo+R1*WHi;
        }
        else
        {
            OffL=L0;
            OffR=R0;
        }
    }

    // Blend ON-throttle load roar vs OFF-throttle hollow overrun.
    const float OffMix=Unit(Overrun*.88f+(1.f-LoadSmooth)*.28f*Unit((Rpm-1800.f)/2000.f));
    const float OnWeight=FMath::Cos(OffMix*.5f*UE_PI);
    const float OffWeight=FMath::Sin(OffMix*.5f*UE_PI);

    // Dynamic envelope: warm close idle surging dramatically into a visceral redline scream.
    const float IdleFloor=.22f+.14f*FMath::SmoothStep(900.f,1800.f,Rpm);
    const float RpmBuild=.26f+1.04f*FMath::Pow(Rev,.85f);
    const float LoadBoost=.64f+.64f*LoadSmooth;
    const float CutMul=(1.f-.68f*Cut)*(1.f-.82f*LimiterCut);
    const float V10Gain=(IdleFloor+RpmBuild*LoadBoost)*CutMul*.71f;

    float EngL=(OnL*OnWeight+OffL*OffWeight)*V10Gain;
    float EngR=(OnR*OnWeight+OffR*OffWeight)*V10Gain;

    // Load-coupled asymmetric race-exhaust saturation: adds close-mic bite and
    // upper-harmonic punch under throttle while remaining clean at idle/cruise.
    const float SatDrive=1.f+LoadSmooth*(.32f+.68f*Rev);
    const float SatAsym=.14f*LoadSmooth*(.40f+.60f*Rev);
    const float SatNorm=1.f/(1.f+.36f*(SatDrive-1.f));
    auto ExhaustSat=[&](float X)->float
    {
        const float D=X*SatDrive;
        return FMath::Tanh(D+SatAsym*D*D)*SatNorm;
    };
    EngL=ExhaustSat(EngL);
    EngR=ExhaustSat(EngR);

    // 3) Straight-cut sequential gearbox whine (authentic GT3 cockpit/race transmission).
    float GbL=0.f, GbR=0.f;
    if (State.Gear>0 && State.SpeedKph>4.f)
    {
        const float SpeedNorm=Unit(State.SpeedKph/280.f);
        const float GearRatioFactor=FMath::Clamp(.62f+.085f*float(State.Gear),.65f,1.18f);
        const float GbPitch=FMath::Clamp((.38f+1.65f*SpeedNorm)*GearRatioFactor,.35f,2.35f);
        SampleLoopCubic(Bank->Gt3Gearbox,Gt3GearboxPos,double(GbPitch)*double(RateScale),GbL,GbR);
        // Stronger under load and coasting deceleration, louder inside Hood/cockpit view.
        const float GbLoad=.32f+.68f*FMath::Max(LoadSmooth,Overrun*.85f);
        const float GbGain=Unit(State.SpeedKph/28.f)*(.16f+.28f*SpeedNorm)*GbLoad*(1.f+.60f*State.Hood);
        GbL*=GbGain;
        GbR*=GbGain;
    }

    // 4) Crisp shift/overrun one-shots.
    float ShotL=0.f, ShotR=0.f;
    RenderOneShots(ShotL,ShotR);

    // Perspective shaping: Close chase delivers full dry rear V10 exhaust roar;
    // Hood trims sub-rear boom while bringing forward crisp close-mic intake & mechanical presence.
    HoodLpL+=HoodLpCoef*(EngL-HoodLpL);
    HoodLpR+=HoodLpCoef*(EngR-HoodLpR);
    const float IntakeHiL=EngL-HoodLpL;
    const float IntakeHiR=EngR-HoodLpR;
    const float RearPersp=1.f-.18f*State.Hood;
    const float IntakePresence=.36f*State.Hood;
    float L=EngL*RearPersp+IntakeHiL*IntakePresence+GbL+ShotL*(1.f-.18f*State.Hood);
    float R=EngR*RearPersp+IntakeHiR*IntakePresence+GbR+ShotR*(1.f-.18f*State.Hood);

    // Open-track early reflections: bone-dry in Hood (0.0), minimal close air in Close chase (0.08),
    // and natural open-track ambiance only in Far/external camera views (0.56).
    const float Send=.5f*(L+R);
    Reflect[ReflectCursor]=Send;
    auto Tap=[&](float Ms)->float
    {
        const int32 D=FMath::Clamp(FMath::RoundToInt(Ms*.001f*Rate),1,ReflectSize-2);
        int32 Idx=ReflectCursor-D;
        if (Idx<0) Idx+=ReflectSize;
        return Reflect[Idx];
    };
    const float WetL=.13f*Tap(13.1f)+.10f*Tap(21.7f)+.07f*Tap(33.4f)+.05f*Tap(47.2f);
    const float WetR=.12f*Tap(15.9f)+.10f*Tap(25.3f)+.07f*Tap(36.8f)+.05f*Tap(51.1f);
    if (++ReflectCursor>=ReflectSize) ReflectCursor=0;
    RefLpL+=RefCoef*(WetL-RefLpL);
    RefLpR+=RefCoef*(WetR-RefLpR);
    const float Wet=GetReflectWet();
    const float FarRoll=1.f-.18f*State.Far;
    OutL=(L+RefLpL*Wet*FarRoll)*FarRoll;
    OutR=(R+RefLpR*Wet*FarRoll)*FarRoll;
}

void FVoice::EvPowertrainSample(float& OutL, float& OutR)
{
    const float SpeedKph=FMath::Clamp(State.SpeedKph,0.f,360.f);
    const float SpeedNorm=Unit(SpeedKph/350.f);
    // Use real tri-motor RPM if provided, otherwise derive smoothly from vehicle speed (27,200 RPM @ 350 km/h).
    const float MotorRpm=(State.MotorRpm>10.f) ? State.MotorRpm : (SpeedNorm*27200.f);
    const float MotorNorm=Unit(MotorRpm/27200.f);
    const float DriveLoad=FMath::Clamp(
        (State.MotorLoad>.001f) ? State.MotorLoad : (Unit(State.Throttle)*(.35f+.65f*Unit(SpeedKph/18.f))),
        0.f,1.f);
    const float RegenLoad=FMath::Clamp(
        (State.RegenLoad>.001f) ? State.RegenLoad : (Unit(-State.ForwardG*.85f)*Unit(SpeedKph/20.f)),
        0.f,1.f);
    LoadSmooth+=Slow*(DriveLoad-LoadSmooth);
    Overrun+=Slow*(RegenLoad-Overrun);
    const float RateScale=48000.f/Rate;

    // 1) Low/mid-speed 800V SiC inverter hum (scales from standstill pre-charge or creep to ~180 km/h).
    float LowL=0.f, LowR=0.f;
    const float LowPitch=FMath::Clamp(.42f+1.85f*FMath::Pow(MotorNorm,.75f),.40f,2.35f);
    SampleLoopCubic(Bank->EvInverterLow,EvLowPos,double(LowPitch)*double(RateScale),LowL,LowR);
    const float LowPresence=FMath::Max(Unit(SpeedKph/6.f),Unit(MotorRpm/3500.f)*.75f)
        *(1.f-.55f*FMath::SmoothStep(.45f,.95f,MotorNorm));
    const float LowGain=(.07f+.58f*LowPresence)*(.45f+.55f*FMath::Max(LoadSmooth,Overrun));

    // 2) High-speed tri-motor rotor whine (futuristic Formula-E / hyper-EV harmonic sweep).
    float HiL=0.f, HiR=0.f;
    const float HiPitch=FMath::Clamp(.40f+1.95f*FMath::Pow(MotorNorm,.85f),.38f,2.40f);
    SampleLoopCubic(Bank->EvMotorHigh,EvHighPos,double(HiPitch)*double(RateScale),HiL,HiR);
    const float HiFade=FMath::SmoothStep(.04f,.35f,MotorNorm);
    const float HiGain=HiFade*(.52f+1.26f*MotorNorm)*(.44f+.82f*LoadSmooth);

    // 3) Electromagnetic torque surge resonance under heavy acceleration (1,330 kW push!).
    float TqL=0.f, TqR=0.f;
    const float TqPitch=FMath::Clamp(.50f+1.55f*MotorNorm,.48f,2.10f);
    SampleLoopCubic(Bank->EvTorqueSurge,EvTorquePos,double(TqPitch)*double(RateScale),TqL,TqR);
    const float TqGain=LoadSmooth*LoadSmooth*(.26f+.88f*Unit(SpeedKph/25.f));

    // 4) Regenerative braking inverted harmonic whine (unmistakable pitch/timbre shift on lift/brake!).
    float RgL=0.f, RgR=0.f;
    const float RgPitch=FMath::Clamp(.52f+1.65f*MotorNorm*(1.f-.08f*Overrun),.45f,2.20f);
    SampleLoopCubic(Bank->EvRegenWhine,EvRegenPos,double(RgPitch)*double(RateScale),RgL,RgR);
    const float RgGain=Overrun*Unit(SpeedKph/12.f)*(.88f+.56f*MotorNorm);

    // Crisp cabin/close-chase EV presence with zero distant wash.
    const float CabinBoost=1.f+.26f*State.Hood;
    const float FarRoll=1.f-.18f*State.Far;
    float L=(LowL*LowGain+HiL*HiGain+TqL*TqGain+RgL*RgGain)*CabinBoost;
    float R=(LowR*LowGain+HiR*HiGain+TqR*TqGain+RgR*RgGain)*CabinBoost;

    // Gentle center-weighted stereo blend keeps tri-motor chorus lush while mono-compatible.
    const float Mid=.5f*(L+R);
    const float Side=.5f*(L-R);
    L=Mid+.42f*Side;
    R=Mid-.42f*Side;

    // Minimal early reflections in Close chase (0.07), dry in Hood (0.0), open-track ambiance in Far (0.52).
    const float Send=.5f*(L+R);
    Reflect[ReflectCursor]=Send;
    auto Tap=[&](float Ms)->float
    {
        const int32 D=FMath::Clamp(FMath::RoundToInt(Ms*.001f*Rate),1,ReflectSize-2);
        int32 Idx=ReflectCursor-D;
        if (Idx<0) Idx+=ReflectSize;
        return Reflect[Idx];
    };
    const float WetL=.09f*Tap(14.5f)+.06f*Tap(26.0f);
    const float WetR=.09f*Tap(17.1f)+.06f*Tap(29.4f);
    if (++ReflectCursor>=ReflectSize) ReflectCursor=0;
    RefLpL+=RefCoef*(WetL-RefLpL);
    RefLpR+=RefCoef*(WetR-RefLpR);
    const float Wet=GetReflectWet();

    OutL=(L+RefLpL*Wet*FarRoll)*FarRoll;
    OutR=(R+RefLpR*Wet*FarRoll)*FarRoll;
}

void FVoice::RoadSample(float& OutL, float& OutR)
{
    const FRoad& Road=State.Road;
    const float Speed=FMath::Clamp(State.SpeedKph/350.f,0.f,1.2f);
    const float Moving=Unit(State.SpeedKph*.11f);
    const float Roll=Moving*(.22f+.78f*FMath::Sqrt(FMath::Max(Speed,0.f)));
    const float Hard=FMath::Max(Road.Contact-Road.Turf,0.f);
    const float RateScale=48000.f/Rate;

    // 1) Asphalt tire-tread rolling bed.
    float RollL=0.f, RollR=0.f;
    if (Hard>.001f && Moving>.001f)
    {
        const float RollPitch=FMath::Clamp(.75f+.60f*Speed,.70f,1.45f);
        SampleLoopCubic(Bank->TrackTireRoll,TireRollPos,double(RollPitch)*double(RateScale),RollL,RollR);
        const float G=Roll*Hard*.34f;
        RollL*=G;
        RollR*=G;
    }

    // 2) Progressive tire scrub & slip-angle squeal (silent when gripping cleanly!).
    float SlipL=0.f, SlipR=0.f;
    if (Road.Scrub>.002f && Moving>.001f)
    {
        const float ScrubAmt=FMath::SmoothStep(.02f,.55f,Road.Scrub);
        const float SquealAmt=FMath::SmoothStep(.28f,.95f,Road.Scrub);
        float ScL=0.f, ScR=0.f, SqL=0.f, SqR=0.f;
        const float ScPitch=FMath::Clamp(.85f+.35f*Speed+.18f*Road.Scrub,.80f,1.45f);
        SampleLoopCubic(Bank->TrackTireScrub,TireScrubPos,double(ScPitch)*double(RateScale),ScL,ScR);
        if (SquealAmt>.001f)
        {
            const float SqPitch=FMath::Clamp(.88f+.26f*Speed+.22f*Road.Scrub,.82f,1.48f);
            SampleLoopCubic(Bank->TrackTireSqueal,TireSquealPos,double(SqPitch)*double(RateScale),SqL,SqR);
        }
        SlipL=Moving*(ScL*ScrubAmt*.62f+SqL*SquealAmt*.78f);
        SlipR=Moving*(ScR*ScrubAmt*.62f+SqR*SquealAmt*.78f);
    }

    // 3) Serrated kerb rumble / thump (playback rate locked to speed -> real rib cadence!).
    float KerbL=0.f, KerbR=0.f;
    if (Road.Kerb>.001f && Moving>.001f)
    {
        // Reference sample has 30 ribs/sec (~54 km/h for 0.5m ribs). Scale proportionally with speed.
        const float KerbPitch=FMath::Clamp(State.SpeedKph/54.f,.35f,3.2f);
        SampleLoopCubic(Bank->TrackKerbRumble,KerbPos,double(KerbPitch)*double(RateScale),KerbL,KerbR);
        const float G=Moving*Road.Kerb*(.75f+.45f*Speed)*1.15f;
        KerbL*=G;
        KerbR*=G;
    }

    // 4) Off-track grass/turf rolling rumble: strictly speed-gated (0 at <=3 km/h),
    // warm low-mid soil/turf thrum with ZERO harsh high-frequency hiss, subtly modulated by slip.
    float GrassL=0.f, GrassR=0.f;
    const float TurfSpeed=FMath::SmoothStep(3.f,22.f,State.SpeedKph);
    if (Road.Turf>.001f && TurfSpeed>.001f)
    {
        const float TurfPitch=FMath::Clamp(.70f+.55f*Speed,.68f,1.35f);
        SampleLoopCubic(Bank->TrackGrassTurf,GrassPos,double(TurfPitch)*double(RateScale),GrassL,GrassR);
        const float SlipMod=1.f+.35f*Unit(Road.TurfSlip);
        const float G=TurfSpeed*(.38f+.62f*FMath::Sqrt(FMath::Max(Speed,0.f)))*Road.Turf*SlipMod*.52f;
        GrassL*=G;
        GrassR*=G;
    }

    // 5) Distinct gravel trap texture: strictly speed-gated, crisp discrete pebble pings.
    float GravelL=0.f, GravelR=0.f;
    const float LooseSpeed=FMath::SmoothStep(4.f,26.f,State.SpeedKph);
    if (Road.Loose>.001f && LooseSpeed>.001f)
    {
        const float GrPitch=FMath::Clamp(.80f+.55f*Speed,.75f,1.50f);
        SampleLoopCubic(Bank->TrackGravelLoose,GravelPos,double(GrPitch)*double(RateScale),GravelL,GravelR);
        const float G=LooseSpeed*(.40f+.60f*FMath::Sqrt(FMath::Max(Speed,0.f)))*Road.Loose*.92f;
        GravelL*=G;
        GravelR*=G;
    }

    // 6) Subtle cast-iron / carbon race brake bite & pad friction.
    float BrkL=0.f, BrkR=0.f;
    if (Road.BrakeLoad>.005f && Moving>.001f)
    {
        const float BrkPitch=FMath::Clamp(.80f+.45f*Speed,.75f,1.35f);
        SampleLoopCubic(Bank->TrackBrakeBite,BrakePos,double(BrkPitch)*double(RateScale),BrkL,BrkR);
        const float G=Roll*Road.BrakeLoad*(.24f+.42f*Speed);
        BrkL*=G;
        BrkR*=G;
    }

    OutL=(RollL+SlipL+KerbL+GrassL+GravelL+BrkL)*.72f;
    OutR=(RollR+SlipR+KerbR+GrassR+GravelR+BrkR)*.72f;
}

void FVoice::WindSample(float& OutL, float& OutR)
{
    const float V=FMath::Clamp(State.SpeedKph/350.f,0.f,1.2f);
    if (V<.005f)
    {
        OutL=0.f;
        OutR=0.f;
        return;
    }
    const float RateScale=48000.f/Rate;
    const float Pitch=FMath::Clamp(.72f+.65f*V,.70f,1.50f);
    float WL=0.f, WR=0.f;
    SampleLoopCubic(Bank->TrackAeroWind,WindPos,double(Pitch)*double(RateScale),WL,WR);

    // Subtle organic aerodynamic turbulence modulation.
    GustPhase+=Dt*(1.8f+2.4f*V);
    if (GustPhase>=1.f) GustPhase-=1.f;
    const float Gust=1.f+.14f*FMath::Sin(2.f*UE_PI*GustPhase);
    const float Gain=.58f*V*(.55f+.85f*V)*(1.f+.22f*State.Hood)*Gust;
    OutL=WL*Gain;
    OutR=WR*Gain;
}

void FVoice::UpdateRivalSlots(const FFrame& Target)
{
    const int32 Num=FMath::Clamp(int32(Target.NumRivals),0,MaxRivals);
    bool bMatchedTarget[MaxRivals]={};

    // 1) Keep existing rival voice slots matched to the same CarIndex for click-free tracking.
    for (int32 V=0; V<MaxRivals; ++V)
    {
        FRivalVoice& RV=RivalVoices[V];
        if (!RV.bActive) continue;
        int32 FoundIdx=INDEX_NONE;
        for (int32 T=0; T<Num; ++T)
        {
            if (Target.RivalSlots[T].CarIndex==RV.CarIndex && Target.RivalSlots[T].CarIndex>=0 && !bMatchedTarget[T])
            {
                FoundIdx=T;
                break;
            }
        }
        if (FoundIdx!=INDEX_NONE)
        {
            bMatchedTarget[FoundIdx]=true;
            const FRivalFrame& RF=Target.RivalSlots[FoundIdx];
            if (RF.Profile!=RV.Profile)
            {
                // Profile changed on same slot: release cleanly before rebinding.
                RV.bReleasing=true;
            }
            else
            {
                RV.bReleasing=false;
                RV.bHeroTier=(FoundIdx<MaxHeroRivals);
                RV.LastTarget=RF;
            }
        }
        else
        {
            RV.bReleasing=true;
        }
    }

    // 2) Assign any newly entered rival in the closest-N pool to a free voice slot.
    for (int32 T=0; T<Num; ++T)
    {
        if (bMatchedTarget[T] || Target.RivalSlots[T].CarIndex<0) continue;
        int32 FreeSlot=INDEX_NONE;
        for (int32 V=0; V<MaxRivals; ++V)
        {
            if (!RivalVoices[V].bActive)
            {
                FreeSlot=V;
                break;
            }
        }
        if (FreeSlot!=INDEX_NONE)
        {
            RivalVoices[FreeSlot].BindNewCar(Target.RivalSlots[T],T<MaxHeroRivals);
            bMatchedTarget[T]=true;
        }
    }
}

void FVoice::RenderRivalSubBlock(const FFrame& Target, float* OutL, float* OutR, int32 Count)
{
    FMemory::Memzero(OutL,sizeof(float)*Count);
    FMemory::Memzero(OutR,sizeof(float)*Count);
    float RefIn[SubBlockMax]={};

    const float SubDt=Dt*float(Count);
    const float InvCount=1.f/float(FMath::Max(Count,1));
    const float SubSlow=1.f-FMath::Exp(-SubDt*22.f);
    const float SubDoppler=1.f-FMath::Exp(-SubDt*18.f);
    const float SubFast=1.f-FMath::Exp(-SubDt*95.f);
    const float AttackStep=1.f-FMath::Exp(-SubDt*42.f);  // ~24 ms smooth fade-in
    const float ReleaseStep=1.f-FMath::Exp(-SubDt*32.f); // ~31 ms smooth fade-out
    const float RateScale=48000.f/Rate;
    const float HoodTrim=Unit(State.Hood);
    const float FarTrim=Unit(State.Far);
    constexpr float MonoPanRmsComp=1.41421356f; // +3.01 dB mono-pan-vs-stereo-ego RMS parity
    constexpr float BaseCloseCalib=.77f;        // Calibrated -3.5 dB Close Chase rival-vs-ego SNR @ 5 m
    bool bAnyActive=false;

    for (int32 V=0; V<MaxRivals; ++V)
    {
        FRivalVoice& RV=RivalVoices[V];
        if (!RV.bActive) continue;

        const FRivalFrame& Src=RV.LastTarget;
        const float TargetEnv=RV.bReleasing ? 0.f : 1.f;
        RV.SlotEnv+=(RV.bReleasing ? ReleaseStep : AttackStep)*(TargetEnv-RV.SlotEnv);
        if (RV.bReleasing && RV.SlotEnv<.0015f)
        {
            RV.Reset();
            continue;
        }
        bAnyActive=true;

        // Smooth powertrain & 3D spatial kinematics once per 32-sample sub-block (1.5 kHz control rate).
        const float TargetRpm=FMath::Clamp(FMath::IsFinite(Src.Rpm) ? Src.Rpm : 950.f,900.f,9200.f);
        const float TargetSpeed=FMath::Clamp(FMath::IsFinite(Src.SpeedKph) ? Src.SpeedKph : 0.f,0.f,360.f);
        const float TargetThr=Unit(FMath::IsFinite(Src.Throttle) ? Src.Throttle : 0.f);
        const float TargetDist=FMath::Max(FMath::IsFinite(Src.DistanceM) ? Src.DistanceM : 120.f,.5f);
        const float TargetPan=FMath::Clamp(FMath::IsFinite(Src.Pan) ? Src.Pan : 0.f,-1.f,1.f);
        const float TargetFront=FMath::Clamp(FMath::IsFinite(Src.FrontDot) ? Src.FrontDot : 0.f,-1.f,1.f);
        const float TargetExhaust=FMath::Clamp(FMath::IsFinite(Src.ExhaustDot) ? Src.ExhaustDot : 0.f,-1.f,1.f);
        const float Closing=FMath::Clamp(FMath::IsFinite(Src.RadialVelMps) ? Src.RadialVelMps : 0.f,-95.f,95.f);
        const float TargetDoppler=FMath::Clamp(343.f/(343.f-Closing),.72f,1.38f);

        RV.Rpm+=SubSlow*(TargetRpm-RV.Rpm);
        RV.SpeedKph+=SubSlow*(TargetSpeed-RV.SpeedKph);
        RV.Throttle+=SubSlow*(TargetThr-RV.Throttle);
        RV.DistanceM+=SubSlow*(TargetDist-RV.DistanceM);
        RV.Pan+=SubSlow*(TargetPan-RV.Pan);
        RV.FrontDot+=SubSlow*(TargetFront-RV.FrontDot);
        RV.ExhaustDot+=SubSlow*(TargetExhaust-RV.ExhaustDot);
        RV.Doppler+=SubDoppler*(TargetDoppler-RV.Doppler);

        const bool bHero=RV.bHeroTier;
        if (bHero)
        {
            RV.TireScrub+=SubFast*(FMath::Clamp(FMath::IsFinite(Src.TireScrub) ? Src.TireScrub : 0.f,0.f,2.f)-RV.TireScrub);
            RV.Kerb+=SubFast*(FMath::Clamp(FMath::IsFinite(Src.Kerb) ? Src.Kerb : 0.f,0.f,2.f)-RV.Kerb);
        }

        if (RV.Profile==EVehicleProfile::GT3_V10)
        {
            const float Rev=Unit((RV.Rpm-1200.f)/7400.f);
            if (bHero)
            {
                const float TargetCut=Src.bPhysicsGearbox ? Unit(Src.PhysicsShiftCut) : 0.f;
                const float TargetBlip=Src.bPhysicsGearbox ? Unit(Src.PhysicsBlip) : 0.f;
                RV.Cut+=SubFast*(TargetCut-RV.Cut);
                RV.Blip+=SubFast*(TargetBlip-RV.Blip);
                const float TargetLoad=Unit(RV.Throttle*.92f+.75f*RV.Blip);
                const float TargetOverrun=Unit((Rev-.12f)*1.9f)*Unit(1.f-3.8f*RV.Throttle);
                RV.LoadSmooth+=SubSlow*(TargetLoad-RV.LoadSmooth);
                RV.Overrun+=SubSlow*(TargetOverrun-RV.Overrun);

                // Detect rival upshift bark, downshift blip, and high-RPM overrun pops for Tier-1 Hero parity.
                RV.PopCooldown=FMath::Max(0.f,RV.PopCooldown-SubDt);
                if (RV.PrevThrottle>.50f && TargetThr<.15f)
                {
                    RV.Lift=1.f;
                    if (RV.PopCooldown<=0.f && RV.Rpm>3400.f && RV.DistanceM<65.f)
                    {
                        RV.TriggerOneShot(Bank->Gt3ExhaustPop,(.94f+.16f*Unit(RV.Rpm/8600.f))*RV.Detune*RV.Doppler,.52f);
                        RV.PopCooldown=.14f;
                    }
                }
                RV.PrevThrottle=TargetThr;
                if (RV.Overrun>.22f && RV.Throttle<.18f && RV.PopCooldown<=0.f && RV.DistanceM<55.f)
                {
                    const float Prob=(.55f+1.9f*RV.Overrun+1.4f*RV.Lift)*SubDt;
                    if (.5f*(Noise()+1.f)<Prob)
                    {
                        RV.TriggerOneShot(Bank->Gt3ExhaustPop,(.88f+.26f*Rev+.06f*Noise())*RV.Detune*RV.Doppler,.40f+.26f*RV.Overrun);
                        RV.PopCooldown=.14f+.16f*FMath::Abs(Noise());
                    }
                }
                RV.Lift*=FMath::Max(0.f,1.f-2.8f*SubDt);

                if (Src.bPhysicsGearbox)
                {
                    if (RV.Cut>.48f) RV.bCutEngaged=true;
                    else if (RV.bCutEngaged && RV.Cut<.22f)
                    {
                        RV.bCutEngaged=false;
                        RV.TriggerOneShot(Bank->Gt3UpshiftBark,(.94f+.14f*Rev)*RV.Detune*RV.Doppler,.78f);
                    }
                    if (RV.Blip>.35f && !RV.bBlipEngaged)
                    {
                        RV.bBlipEngaged=true;
                        RV.TriggerOneShot(Bank->Gt3DownshiftBlip,(.92f+.14f*Rev)*RV.Detune*RV.Doppler,.74f);
                    }
                    else if (RV.Blip<.12f)
                    {
                        RV.bBlipEngaged=false;
                    }
                }
                else if (Src.Gear!=RV.Gear && Src.Gear>0 && RV.Gear>0)
                {
                    if (Src.Gear<RV.Gear)
                        RV.TriggerOneShot(Bank->Gt3DownshiftBlip,(.94f+.10f*Rev)*RV.Detune*RV.Doppler,.72f);
                    else
                        RV.TriggerOneShot(Bank->Gt3UpshiftBark,(.95f+.12f*RV.Throttle)*RV.Detune*RV.Doppler,.76f);
                }
            }
            else
            {
                // Tier-2 Mid-Field: lightweight load smoothing without one-shot triggers.
                RV.LoadSmooth+=SubSlow*(Unit(RV.Throttle*.92f)-RV.LoadSmooth);
                RV.Cut=0.f;
                RV.Blip=0.f;
                RV.PrevThrottle=TargetThr;
            }
            RV.Gear=Src.Gear;
        }
        else
        {
            const float SpeedNorm=Unit(RV.SpeedKph/350.f);
            const float TargetMotorRpm=(Src.MotorRpm>10.f) ? Src.MotorRpm : (SpeedNorm*27200.f);
            const float TargetDrive=(Src.MotorLoad>.001f) ? Unit(Src.MotorLoad) : (RV.Throttle*(.35f+.65f*Unit(RV.SpeedKph/18.f)));
            const float TargetRegen=Unit(Src.RegenLoad);
            RV.MotorRpm+=SubSlow*(FMath::Clamp(TargetMotorRpm,0.f,32000.f)-RV.MotorRpm);
            RV.MotorLoad+=SubSlow*(TargetDrive-RV.MotorLoad);
            RV.RegenLoad+=SubSlow*(TargetRegen-RV.RegenLoad);
        }

        // Gameplay-readable 3-region hybrid distance attenuation:
        //   0..7.0 m plateau (0 dB flat), (7.0/d)^0.70 mid-field (~ -4.2 dB/doubling),
        //   120..200 m smooth cull.
        const float Dist=FMath::Max(RV.DistanceM,.5f);
        const float DistAtten=(Dist<=7.0f) ? 1.0f : FMath::Pow(7.0f/Dist,.70f);
        const float Cull=1.f-FMath::SmoothStep(120.f,200.f,Dist);
        const float Directivity=(RV.Profile==EVehicleProfile::GT3_V10)
            ? (1.f+.24f*FMath::Clamp(RV.ExhaustDot,-1.f,1.f))
            : (1.f+.10f*FMath::Clamp(RV.ExhaustDot,-1.f,1.f));
        // Calibrated perspective trims: Far Chase (-2.0 dB) > Close Chase (-3.5 dB) > Hood (-6.5 dB).
        const float PerspMul=BaseCloseCalib*(1.f-.24f*FarTrim)*(1.f-.25f*HoodTrim);
        const float SpatialGain=MonoPanRmsComp*PerspMul*DistAtten*Cull*Directivity*RV.SlotEnv;

        // Distance-coupled air absorption with gentle EV protection (< 45 m) and Hood ~6.5 kHz windscreen LPF.
        float Fc=14000.f;
        if (RV.Profile==EVehicleProfile::EV_SU7Ultra)
        {
            const float NearSlope=.024f*FMath::Min(FMath::Max(0.f,Dist-4.f),41.f);
            const float FarSlope=.058f*FMath::Max(0.f,Dist-45.f);
            Fc=FMath::Clamp(15000.f/(1.f+NearSlope+FarSlope),2200.f,15000.f);
            Fc*=1.f+.16f*FMath::Min(RV.FrontDot,0.f);
            Fc*=1.f+.06f*FMath::Max(RV.ExhaustDot,0.f)+RV.TimbreTilt;
        }
        else
        {
            Fc=FMath::Clamp(14000.f/(1.f+.065f*FMath::Max(0.f,Dist-4.f)),1600.f,14000.f);
            Fc*=1.f+.24f*FMath::Min(RV.FrontDot,0.f);
            Fc*=1.f+.12f*FMath::Max(RV.ExhaustDot,0.f)+RV.TimbreTilt;
        }
        const float HoodCapFc=FMath::Lerp(16000.f,6500.f,HoodTrim);
        Fc=FMath::Min(Fc,HoodCapFc);
        const float AirCoef=1.f-FMath::Exp(-2.f*UE_PI*FMath::Clamp(Fc,900.f,16000.f)*Dt);

        // Constant-power 3D stereo panning (0.90 spread keeps >18 dB L/R separation with natural crossfeed).
        const float PanClamped=FMath::Clamp(RV.Pan,-1.f,1.f)*.90f;
        const float Theta=(PanClamped+1.f)*.25f*UE_PI;
        const float TargetGainL=SpatialGain*FMath::Cos(Theta);
        const float TargetGainR=SpatialGain*FMath::Sin(Theta);
        const float TargetRefGain=SpatialGain*FMath::Clamp(.18f+.42f*Unit((Dist-6.f)/40.f),.14f,.60f);

        const float StepGainL=(TargetGainL-RV.PrevGainL)*InvCount;
        const float StepGainR=(TargetGainR-RV.PrevGainR)*InvCount;
        const float StepRefGain=(TargetRefGain-RV.PrevRefGain)*InvCount;
        float GainL=RV.PrevGainL;
        float GainR=RV.PrevGainR;
        float RefGain=RV.PrevRefGain;
        RV.PrevGainL=TargetGainL;
        RV.PrevGainR=TargetGainR;
        RV.PrevRefGain=TargetRefGain;

        // Precompute powertrain sample playback rates & layer gains once per sub-block.
        // Rival powertrain gain is decoupled from Player State.Engine (owned by State.Rivals * State.Master).
        const float PitchMul=RV.Detune*RV.Doppler*RateScale;
        const float Moving=Unit(RV.SpeedKph*.11f);
        const float SpeedNorm=Unit(RV.SpeedKph/350.f);

        if (bHero)
        {
            // Micro-ITD delay (up to ~0.42 ms on farther ear for crisp Tier-1 Hero lateralization).
            const float ItdDelay=FMath::Clamp(FMath::Abs(RV.Pan)*.00042f*Rate,0.f,float(ItdBufSize-4));
            const int32 ItdInt=int32(ItdDelay);
            const float ItdFrac=ItdDelay-float(ItdInt);
            const bool bDelayLeft=(RV.Pan>0.f);

            // Rival tire squeal & kerb still respect State.Tires.
            const float ScrubAmt=FMath::SmoothStep(.06f,.65f,RV.TireScrub);
            const float SquealAmt=FMath::SmoothStep(.26f,.95f,RV.TireScrub);
            const float RivalTireGain=Moving*(ScrubAmt*.35f+SquealAmt*.72f)*State.Tires;
            const double TireStep=double(FMath::Clamp(.88f+.26f*SpeedNorm+.20f*RV.TireScrub,.75f,1.55f)*RV.Doppler*RateScale);
            const float KerbGain=Moving*Unit(RV.Kerb)*(.65f+.40f*SpeedNorm)*.85f*State.Tires;
            const double KerbStep=double(FMath::Clamp(RV.SpeedKph/54.f,.35f,3.2f)*RV.Doppler*RateScale);

            if (RV.Profile==EVehicleProfile::GT3_V10)
            {
                const float Rpm=FMath::Clamp(RV.Rpm,900.f,9200.f);
                const float Rev=Unit((Rpm-1200.f)/7400.f);
                int32 OnHi=FSampleBank::Gt3OnCount-1;
                for (int32 I=0; I<FSampleBank::Gt3OnCount; ++I) { if (Rpm<=Gt3OnRpms[I]) { OnHi=I; break; } }
                const int32 OnLo=FMath::Max(0,OnHi-1);
                const float OnSpan=FMath::Max(Gt3OnRpms[OnHi]-Gt3OnRpms[OnLo],1.f);
                const float OnAlpha=(OnLo==OnHi) ? 0.f : Unit((Rpm-Gt3OnRpms[OnLo])/OnSpan);
                const float OnWLo=FMath::Cos(OnAlpha*.5f*UE_PI);
                const float OnWHi=FMath::Sin(OnAlpha*.5f*UE_PI);
                const double OnStep0=double(FMath::Clamp(Rpm/Gt3OnRpms[OnLo],.50f,1.55f)*PitchMul);
                const double OnStep1=double(FMath::Clamp(Rpm/Gt3OnRpms[OnHi],.50f,1.55f)*PitchMul);

                int32 OffHi=FSampleBank::Gt3OffCount-1;
                for (int32 I=0; I<FSampleBank::Gt3OffCount; ++I) { if (Rpm<=Gt3OffRpms[I]) { OffHi=I; break; } }
                const int32 OffLo=FMath::Max(0,OffHi-1);
                const float OffSpan=FMath::Max(Gt3OffRpms[OffHi]-Gt3OffRpms[OffLo],1.f);
                const float OffAlpha=(OffLo==OffHi) ? 0.f : Unit((Rpm-Gt3OffRpms[OffLo])/OffSpan);
                const float OffWLo=FMath::Cos(OffAlpha*.5f*UE_PI);
                const float OffWHi=FMath::Sin(OffAlpha*.5f*UE_PI);
                const double OffStep0=double(FMath::Clamp(Rpm/Gt3OffRpms[OffLo],.50f,1.55f)*PitchMul);
                const double OffStep1=double(FMath::Clamp(Rpm/Gt3OffRpms[OffHi],.50f,1.55f)*PitchMul);

                const float OffMix=Unit(RV.Overrun*.88f+(1.f-RV.LoadSmooth)*.28f*Unit((Rpm-1800.f)/2000.f));
                const float OnWeight=FMath::Cos(OffMix*.5f*UE_PI);
                const float OffWeight=FMath::Sin(OffMix*.5f*UE_PI);
                const float IdleFloor=.22f+.14f*FMath::SmoothStep(900.f,1800.f,Rpm);
                const float RpmBuild=.26f+1.04f*FMath::Pow(Rev,.85f);
                const float LoadBoost=.64f+.64f*RV.LoadSmooth;
                const float CutMul=1.f-.68f*RV.Cut;
                const float V10Gain=(IdleFloor+RpmBuild*LoadBoost)*CutMul*.71f;
                const bool bUseOff=(OffWeight>.02f);

                // Load-coupled soft exhaust saturation matching ego V10 upper-harmonic density.
                const float SatDrive=1.f+RV.LoadSmooth*(.32f+.68f*Rev);
                const float SatAsym=.14f*RV.LoadSmooth*(.40f+.60f*Rev);
                const float SatNorm=1.f/(1.f+.36f*(SatDrive-1.f));

                for (int32 I=0; I<Count; ++I)
                {
                    GainL+=StepGainL;
                    GainR+=StepGainR;
                    RefGain+=StepRefGain;

                    float OnS=SampleLoopLinearMono(Bank->Gt3On[OnLo],RV.Gt3OnPos[OnLo],OnStep0)*OnWLo;
                    if (OnHi!=OnLo) OnS+=SampleLoopLinearMono(Bank->Gt3On[OnHi],RV.Gt3OnPos[OnHi],OnStep1)*OnWHi;
                    float OffS=0.f;
                    if (bUseOff)
                    {
                        OffS=SampleLoopLinearMono(Bank->Gt3Off[OffLo],RV.Gt3OffPos[OffLo],OffStep0)*OffWLo;
                        if (OffHi!=OffLo) OffS+=SampleLoopLinearMono(Bank->Gt3Off[OffHi],RV.Gt3OffPos[OffHi],OffStep1)*OffWHi;
                    }
                    const float EngRaw=(OnS*OnWeight+OffS*OffWeight)*V10Gain;
                    const float D=EngRaw*SatDrive;
                    float Mono=FastTanh(D+SatAsym*D*D)*SatNorm;

                    for (int32 K=0; K<MaxRivalOneShots; ++K)
                    {
                        FOneShot& OS=RV.OneShots[K];
                        if (!OS.bActive || !OS.Sample) continue;
                        const FSample& S=*OS.Sample;
                        const int32 Idx=int32(OS.Cursor);
                        if (Idx>=S.NumFrames-1) { OS.bActive=false; continue; }
                        const float Frac=float(OS.Cursor-double(Idx));
                        Mono+=(S.Left[Idx]+Frac*(S.Left[Idx+1]-S.Left[Idx]))*OS.Gain;
                        OS.Cursor+=double(OS.Pitch)*(double(S.SampleRate)/double(Rate));
                    }
                    if (RivalTireGain>.002f)
                        Mono+=SampleLoopLinearMono(Bank->TrackTireSqueal,RV.SquealPos,TireStep)*RivalTireGain;
                    if (KerbGain>.002f)
                        Mono+=SampleLoopLinearMono(Bank->TrackKerbRumble,RV.KerbPos,KerbStep)*KerbGain;

                    RV.AirLp+=AirCoef*(Mono-RV.AirLp);
                    const float Filt=RV.AirLp;
                    RV.ItdBuf[RV.ItdCursor]=Filt;
                    const int32 D0=(RV.ItdCursor-ItdInt)&(ItdBufSize-1);
                    const int32 D1=(D0-1)&(ItdBufSize-1);
                    const float Delayed=RV.ItdBuf[D0]+ItdFrac*(RV.ItdBuf[D1]-RV.ItdBuf[D0]);
                    RV.ItdCursor=(RV.ItdCursor+1)&(ItdBufSize-1);

                    OutL[I]+=(bDelayLeft ? Delayed : Filt)*GainL;
                    OutR[I]+=(bDelayLeft ? Filt : Delayed)*GainR;
                    RefIn[I]+=Filt*RefGain;
                }
            }
            else
            {
                const float MotorNorm=Unit(RV.MotorRpm/27200.f);
                const double LowStep=double(FMath::Clamp(.42f+1.85f*FMath::Pow(MotorNorm,.75f),.38f,2.45f)*PitchMul);
                const double HiStep=double(FMath::Clamp(.40f+1.95f*FMath::Pow(MotorNorm,.85f),.36f,2.50f)*PitchMul);
                const double RgStep=double(FMath::Clamp(.52f+1.65f*MotorNorm,.42f,2.30f)*PitchMul);
                const float LowPresence=FMath::Max(Unit(RV.SpeedKph/6.f),Unit(RV.MotorRpm/3500.f)*.75f)
                    *(1.f-.55f*FMath::SmoothStep(.45f,.95f,MotorNorm));
                const float LowGain=(.07f+.58f*LowPresence)*(.45f+.55f*FMath::Max(RV.MotorLoad,RV.RegenLoad));
                const float HiGain=FMath::SmoothStep(.04f,.35f,MotorNorm)*(.52f+1.26f*MotorNorm)*(.44f+.82f*RV.MotorLoad);
                const float RgGain=RV.RegenLoad*Unit(RV.SpeedKph/12.f)*(.88f+.56f*MotorNorm);

                for (int32 I=0; I<Count; ++I)
                {
                    GainL+=StepGainL;
                    GainR+=StepGainR;
                    RefGain+=StepRefGain;

                    float Mono=SampleLoopLinearMono(Bank->EvInverterLow,RV.EvLowPos,LowStep)*LowGain;
                    if (HiGain>.002f)
                        Mono+=SampleLoopLinearMono(Bank->EvMotorHigh,RV.EvHighPos,HiStep)*HiGain;
                    if (RgGain>.002f)
                        Mono+=SampleLoopLinearMono(Bank->EvRegenWhine,RV.EvRegenPos,RgStep)*RgGain;
                    if (RivalTireGain>.002f)
                        Mono+=SampleLoopLinearMono(Bank->TrackTireSqueal,RV.SquealPos,TireStep)*RivalTireGain;
                    if (KerbGain>.002f)
                        Mono+=SampleLoopLinearMono(Bank->TrackKerbRumble,RV.KerbPos,KerbStep)*KerbGain;

                    RV.AirLp+=AirCoef*(Mono-RV.AirLp);
                    const float Filt=RV.AirLp;
                    RV.ItdBuf[RV.ItdCursor]=Filt;
                    const int32 D0=(RV.ItdCursor-ItdInt)&(ItdBufSize-1);
                    const int32 D1=(D0-1)&(ItdBufSize-1);
                    const float Delayed=RV.ItdBuf[D0]+ItdFrac*(RV.ItdBuf[D1]-RV.ItdBuf[D0]);
                    RV.ItdCursor=(RV.ItdCursor+1)&(ItdBufSize-1);

                    OutL[I]+=(bDelayLeft ? Delayed : Filt)*GainL;
                    OutR[I]+=(bDelayLeft ? Filt : Delayed)*GainR;
                    RefIn[I]+=Filt*RefGain;
                }
            }
        }
        else
        {
            // Tier-2 Mid-Field simplified mono engine-only voice (ranks 5..7 on an 8-car grid):
            // zero tire/kerb/one-shot/saturation/ITD overhead while guaranteeing zero silent cars.
            if (RV.Profile==EVehicleProfile::GT3_V10)
            {
                const float Rpm=FMath::Clamp(RV.Rpm,900.f,9200.f);
                const float Rev=Unit((Rpm-1200.f)/7400.f);
                int32 OnHi=FSampleBank::Gt3OnCount-1;
                for (int32 I=0; I<FSampleBank::Gt3OnCount; ++I) { if (Rpm<=Gt3OnRpms[I]) { OnHi=I; break; } }
                const int32 OnLo=FMath::Max(0,OnHi-1);
                const float OnSpan=FMath::Max(Gt3OnRpms[OnHi]-Gt3OnRpms[OnLo],1.f);
                const float OnAlpha=(OnLo==OnHi) ? 0.f : Unit((Rpm-Gt3OnRpms[OnLo])/OnSpan);
                const float OnWLo=FMath::Cos(OnAlpha*.5f*UE_PI);
                const float OnWHi=FMath::Sin(OnAlpha*.5f*UE_PI);
                const double OnStep0=double(FMath::Clamp(Rpm/Gt3OnRpms[OnLo],.50f,1.55f)*PitchMul);
                const double OnStep1=double(FMath::Clamp(Rpm/Gt3OnRpms[OnHi],.50f,1.55f)*PitchMul);

                const float IdleFloor=.22f+.14f*FMath::SmoothStep(900.f,1800.f,Rpm);
                const float RpmBuild=.26f+1.04f*FMath::Pow(Rev,.85f);
                const float LoadBoost=.64f+.64f*RV.LoadSmooth;
                const float V10Gain=(IdleFloor+RpmBuild*LoadBoost)*.71f;

                for (int32 I=0; I<Count; ++I)
                {
                    GainL+=StepGainL;
                    GainR+=StepGainR;
                    RefGain+=StepRefGain;

                    float OnS=SampleLoopLinearMono(Bank->Gt3On[OnLo],RV.Gt3OnPos[OnLo],OnStep0)*OnWLo;
                    if (OnHi!=OnLo) OnS+=SampleLoopLinearMono(Bank->Gt3On[OnHi],RV.Gt3OnPos[OnHi],OnStep1)*OnWHi;
                    RV.AirLp+=AirCoef*(OnS*V10Gain-RV.AirLp);
                    const float Filt=RV.AirLp;
                    OutL[I]+=Filt*GainL;
                    OutR[I]+=Filt*GainR;
                    RefIn[I]+=Filt*RefGain;
                }
            }
            else
            {
                const float MotorNorm=Unit(RV.MotorRpm/27200.f);
                const double LowStep=double(FMath::Clamp(.42f+1.85f*FMath::Pow(MotorNorm,.75f),.38f,2.45f)*PitchMul);
                const double HiStep=double(FMath::Clamp(.40f+1.95f*FMath::Pow(MotorNorm,.85f),.36f,2.50f)*PitchMul);
                const float LowPresence=FMath::Max(Unit(RV.SpeedKph/6.f),Unit(RV.MotorRpm/3500.f)*.75f)
                    *(1.f-.55f*FMath::SmoothStep(.45f,.95f,MotorNorm));
                const float LowGain=(.07f+.58f*LowPresence)*(.45f+.55f*FMath::Max(RV.MotorLoad,RV.RegenLoad));
                const float HiGain=FMath::SmoothStep(.04f,.35f,MotorNorm)*(.52f+1.26f*MotorNorm)*(.44f+.82f*RV.MotorLoad);

                for (int32 I=0; I<Count; ++I)
                {
                    GainL+=StepGainL;
                    GainR+=StepGainR;
                    RefGain+=StepRefGain;

                    float Mono=SampleLoopLinearMono(Bank->EvInverterLow,RV.EvLowPos,LowStep)*LowGain;
                    if (HiGain>.002f)
                        Mono+=SampleLoopLinearMono(Bank->EvMotorHigh,RV.EvHighPos,HiStep)*HiGain;
                    RV.AirLp+=AirCoef*(Mono-RV.AirLp);
                    const float Filt=RV.AirLp;
                    OutL[I]+=Filt*GainL;
                    OutR[I]+=Filt*GainR;
                    RefIn[I]+=Filt*RefGain;
                }
            }
        }
    }

    if (!bAnyActive) return;

    // Shared rival early reflections + ballistic stereo-linked rival pack limiter.
    const int32 TapL1=FMath::Clamp(FMath::RoundToInt(.0142f*Rate),1,RivalReflectSize-2);
    const int32 TapL2=FMath::Clamp(FMath::RoundToInt(.0287f*Rate),1,RivalReflectSize-2);
    const int32 TapR1=FMath::Clamp(FMath::RoundToInt(.0173f*Rate),1,RivalReflectSize-2);
    const int32 TapR2=FMath::Clamp(FMath::RoundToInt(.0331f*Rate),1,RivalReflectSize-2);
    const float RivalWet=(.12f+.28f*FarTrim)*(1.f-.50f*HoodTrim);
    const float SubGain=Unit(State.Rivals);

    for (int32 I=0; I<Count; ++I)
    {
        RivalReflect[RivalReflectCursor]=RefIn[I];
        const float WL=.14f*RivalReflect[(RivalReflectCursor-TapL1)&(RivalReflectSize-1)]
                      +.09f*RivalReflect[(RivalReflectCursor-TapL2)&(RivalReflectSize-1)];
        const float WR=.14f*RivalReflect[(RivalReflectCursor-TapR1)&(RivalReflectSize-1)]
                      +.09f*RivalReflect[(RivalReflectCursor-TapR2)&(RivalReflectSize-1)];
        RivalReflectCursor=(RivalReflectCursor+1)&(RivalReflectSize-1);
        RivalRefLpL+=RefCoef*(WL-RivalRefLpL);
        RivalRefLpR+=RefCoef*(WR-RivalRefLpR);

        float RL=(OutL[I]+RivalRefLpL*RivalWet)*SubGain;
        float RR=(OutR[I]+RivalRefLpR*RivalWet)*SubGain;
        RivalLimiter.Process(RL,RR);
        OutL[I]=RL;
        OutR[I]=RR;
    }
}

void FVoice::IngestImpactEvents(const FFrame& Target)
{
    const int32 Count=FMath::Clamp(int32(Target.NumImpacts),0,MaxImpactEvents);
    for (int32 I=0; I<Count; ++I)
    {
        const FImpactEvent& Ev=Target.ImpactEvents[I];
        if (Ev.EventId>LastConsumedImpactId && Ev.EventId!=0u)
        {
            LastConsumedImpactId=Ev.EventId;
            TriggerImpactVoice(Ev);
        }
    }
}

void FVoice::TriggerImpactVoice(const FImpactEvent& Event)
{
    if (!FMath::IsFinite(Event.Intensity) || !FMath::IsFinite(Event.Pan) ||
        !FMath::IsFinite(Event.DistanceM) || !FMath::IsFinite(Event.Scrape))
        return;
    const float Intensity=Unit(Event.Intensity);
    if (Intensity<=.01f) return;
    const float Dist=FMath::Max(Event.DistanceM,0.f);
    if (Dist>145.f) return;

    // Pick free voice or steal oldest active impact voice.
    int32 Slot=0;
    float Oldest=-1.f;
    for (int32 I=0; I<MaxImpactVoices; ++I)
    {
        if (!ImpactVoices[I].bActive) { Slot=I; break; }
        if (ImpactVoices[I].Time>Oldest) { Oldest=ImpactVoices[I].Time; Slot=I; }
    }

    FImpactVoice& IV=ImpactVoices[Slot];
    IV={};
    IV.bActive=true;
    IV.Material=Event.Material;
    IV.Time=0.f;

    const float InvDist=6.f/(6.f+FMath::Max(0.f,Dist-5.f));
    const float Cull=1.f-FMath::SmoothStep(100.f,145.f,Dist);
    const float BaseGain=(.28f+.68f*FMath::Pow(Intensity,.78f))*InvDist*Cull;
    IV.Gain=BaseGain;

    const float PanClamped=FMath::Clamp(Event.Pan,-1.f,1.f)*.88f;
    const float Theta=(PanClamped+1.f)*.25f*UE_PI;
    IV.PanL=FMath::Cos(Theta);
    IV.PanR=FMath::Sin(Theta);

    const float AirFc=FMath::Clamp(13000.f/(1.f+.065f*FMath::Max(0.f,Dist-4.f)),1400.f,13000.f);
    IV.AirCoef=1.f-FMath::Exp(-2.f*UE_PI*AirFc*Dt);

    const float Scrape=Unit(Event.Scrape);
    const float Jitter=1.f+.06f*Noise();

    if (Event.Material==EImpactMaterial::TyreBarrier)
    {
        // Soft rubber tyre-wall thud: deep low-end compression + muted secondary bounce, zero metallic clang.
        IV.Duration=.34f;
        IV.SubFreq0=88.f*Jitter;
        IV.SubFreq1=34.f;
        IV.SubDecay=11.5f;
        IV.NoiseMix=.36f;
        IV.NoiseDecay=18.f;
        IV.RingMix=0.f;
        IV.ScrapeMix=.08f*Scrape;
        IV.ScrapeDecay=9.f;
        IV.BounceDelay=.062f;
        IV.BounceMix=.32f;
        IV.CrunchBp.Tune(Rate,210.f,1.1f);
        IV.ScrapeBp.Tune(Rate,420.f,1.2f);
    }
    else if (Event.Material==EImpactMaterial::HardBarrier)
    {
        // Hard Armco/concrete barrier hit: sharp slap + metallic rail ring + debris scrape.
        IV.Duration=.38f;
        IV.SubFreq0=118.f*Jitter;
        IV.SubFreq1=40.f;
        IV.SubDecay=14.f;
        IV.NoiseMix=.72f;
        IV.NoiseDecay=22.f;
        IV.RingFreq1=445.f*Jitter;
        IV.RingFreq2=1280.f*(1.f-.04f*Noise());
        IV.RingDecay=9.5f;
        IV.RingMix=.36f*(.55f+.45f*Intensity);
        IV.ScrapeMix=.48f*FMath::Max(Scrape,.22f*Intensity);
        IV.ScrapeDecay=6.5f;
        IV.CrunchBp.Tune(Rate,1150.f,1.5f);
        IV.ScrapeBp.Tune(Rate,2250.f,1.7f);
    }
    else
    {
        // Car-to-car contact: taut carbon/metallic bodywork crunch + chassis mass thump + door rub.
        IV.Duration=.30f;
        IV.SubFreq0=136.f*Jitter;
        IV.SubFreq1=46.f;
        IV.SubDecay=17.f;
        IV.NoiseMix=.65f;
        IV.NoiseDecay=24.f;
        IV.RingFreq1=640.f*Jitter;
        IV.RingFreq2=1720.f*(1.f+.04f*Noise());
        IV.RingDecay=13.f;
        IV.RingMix=.24f*(.50f+.50f*Intensity);
        IV.ScrapeMix=.42f*Scrape;
        IV.ScrapeDecay=8.f;
        IV.CrunchBp.Tune(Rate,780.f,1.4f);
        IV.ScrapeBp.Tune(Rate,1850.f,1.6f);
    }
}

void FVoice::RenderImpactsSample(float& OutL, float& OutR)
{
    OutL=0.f;
    OutR=0.f;
    for (int32 I=0; I<MaxImpactVoices; ++I)
    {
        FImpactVoice& IV=ImpactVoices[I];
        if (!IV.bActive) continue;
        const float T=IV.Time;
        if (T>=IV.Duration)
        {
            IV.bActive=false;
            continue;
        }
        IV.Time+=Dt;

        // Smooth 1.5 ms attack ramp prevents any single-sample step click while keeping onset punchy.
        const float Attack=FMath::Min(T/.0015f,1.f);
        const float SubEnv=FMath::Exp(-IV.SubDecay*T);
        const float SubHz=IV.SubFreq1+(IV.SubFreq0-IV.SubFreq1)*FMath::Exp(-28.f*T);
        IV.SubPhase+=SubHz*Dt;
        if (IV.SubPhase>=1.f) IV.SubPhase-=1.f;
        float Mono=FMath::Sin(2.f*UE_PI*IV.SubPhase)*SubEnv*.68f;

        // Secondary low rubber bounce for tyre barriers.
        if (IV.BounceMix>0.f && T>IV.BounceDelay)
        {
            const float BT=T-IV.BounceDelay;
            const float BEnv=FMath::Exp(-18.f*BT)*FMath::Min(BT/.004f,1.f);
            Mono+=FMath::Sin(2.f*UE_PI*(IV.SubPhase*.85f))*BEnv*IV.BounceMix;
        }

        // Bandpassed panel crunch & tangential scrape transients.
        const float N=Noise();
        const float NoiseEnv=FMath::Exp(-IV.NoiseDecay*T);
        Mono+=IV.CrunchBp.Tick(N)*NoiseEnv*IV.NoiseMix*1.8f;
        if (IV.ScrapeMix>.005f)
        {
            const float ScrapeEnv=FMath::Exp(-IV.ScrapeDecay*T)*FMath::Min(T/.008f,1.f);
            Mono+=IV.ScrapeBp.Tick(N)*ScrapeEnv*IV.ScrapeMix*1.4f;
        }

        // Damped metallic modes (Armco / car bodywork).
        if (IV.RingMix>.005f)
        {
            const float REnv=FMath::Exp(-IV.RingDecay*T);
            IV.RingPhase1+=IV.RingFreq1*Dt;
            if (IV.RingPhase1>=1.f) IV.RingPhase1-=1.f;
            IV.RingPhase2+=IV.RingFreq2*Dt;
            if (IV.RingPhase2>=1.f) IV.RingPhase2-=1.f;
            const float Ring=.62f*FMath::Sin(2.f*UE_PI*IV.RingPhase1)+.38f*FMath::Sin(2.f*UE_PI*IV.RingPhase2);
            Mono+=Ring*REnv*IV.RingMix;
        }

        // Tail fade out cleanly over final 18 ms.
        const float Tail=Unit((IV.Duration-T)/.018f);
        Mono=.78f*Limit(Mono*Attack*Tail*IV.Gain/.78f);
        IV.AirLp+=IV.AirCoef*(Mono-IV.AirLp);

        OutL+=IV.AirLp*IV.PanL;
        OutR+=IV.AirLp*IV.PanR;
    }
    const float ImpGain=Unit(State.Impacts);
    OutL*=ImpGain;
    OutR*=ImpGain;
}

void FVoice::IngestStartToneEvent(const FFrame& Target)
{
    const FStartToneEvent& Ev=Target.StartToneEvent;
    if (Ev.EventId>LastConsumedStartToneId && Ev.EventId!=0u)
    {
        LastConsumedStartToneId=Ev.EventId;
        TriggerStartToneVoice(Ev);
    }
}

void FVoice::TriggerStartToneVoice(const FStartToneEvent& Event)
{
    if (Event.Kind==EStartToneKind::None || !FMath::IsFinite(Event.Gain))
        return;
    const float ClampedGain=Unit(Event.Gain);
    if (ClampedGain<=.001f)
        return;

    FStartToneVoice& TV=StartToneVoice;
    TV={};
    TV.bActive=true;
    TV.Kind=Event.Kind;
    TV.Gain=ClampedGain;
    if (Event.Kind==EStartToneKind::RedLightBeep)
    {
        // FIA/GT7 660 Hz electronic red-light cue: 3 ms attack + 110 ms hold + 35 ms release (148 ms).
        TV.AttackS=.003f;
        TV.HoldS=.110f;
        TV.ReleaseS=.035f;
        TV.DurationS=TV.AttackS+TV.HoldS+TV.ReleaseS;
        TV.BaseFreqHz=660.f;
        TV.HarmFreqHz=1320.f;
        TV.BaseWeight=.82f;
        TV.HarmWeight=.18f;
        TV.Amplitude=.36f;
    }
    else
    {
        // FIA/GT7 1320 Hz lights-out launch chime: 3 ms attack + 320 ms hold + 110 ms release (433 ms).
        TV.AttackS=.003f;
        TV.HoldS=.320f;
        TV.ReleaseS=.110f;
        TV.DurationS=TV.AttackS+TV.HoldS+TV.ReleaseS;
        TV.BaseFreqHz=1320.f;
        TV.HarmFreqHz=1980.f;
        TV.BaseWeight=.76f;
        TV.HarmWeight=.24f;
        TV.Amplitude=.40f;
    }
}

float FVoice::RenderStartToneSample()
{
    FStartToneVoice& TV=StartToneVoice;
    if (!TV.bActive)
        return 0.f;
    const float T=TV.Time;
    if (T>=TV.DurationS)
    {
        TV.bActive=false;
        return 0.f;
    }
    TV.Time+=Dt;

    // Click-free C1 raised-cosine attack and release around a flat sustain plateau.
    float Env=1.f;
    if (T<TV.AttackS)
    {
        const float U=T/FMath::Max(TV.AttackS,1e-6f);
        Env=.5f*(1.f-FMath::Cos(UE_PI*U));
    }
    else if (T>TV.AttackS+TV.HoldS)
    {
        const float U=FMath::Clamp((T-(TV.AttackS+TV.HoldS))/FMath::Max(TV.ReleaseS,1e-6f),0.f,1.f);
        Env=.5f*(1.f+FMath::Cos(UE_PI*U));
    }

    const float Sig=TV.BaseWeight*FMath::Sin(float(2.0*UE_DOUBLE_PI*TV.Phase1))
        +TV.HarmWeight*FMath::Sin(float(2.0*UE_DOUBLE_PI*TV.Phase2));
    TV.Phase1+=double(TV.BaseFreqHz)*double(Dt);
    if (TV.Phase1>=1.0) TV.Phase1-=1.0;
    TV.Phase2+=double(TV.HarmFreqHz)*double(Dt);
    if (TV.Phase2>=1.0) TV.Phase2-=1.0;

    return Sig*Env*TV.Amplitude*TV.Gain*Unit(State.StartLights);
}

void FVoice::Render(const FFrame& Target, float* Stereo, int32 Frames)
{
    // Fade briefly before clearing state on reset (or vehicle profile swap).
    if (State.ResetId!=Target.ResetId || State.Profile!=Target.Profile)
    {
        while (Frames>0 && State.Master>.001f)
        {
            State.Master*=1.f-900.f*Dt;
            Mix(Stereo,0.f,0.f);
            Stereo+=2;
            --Frames;
        }
        if (!Frames) return;
        ResetVoiceState(Target);
    }
    State.RedlineRpm=Target.RedlineRpm;
    State.bPhysicsGearbox=Target.bPhysicsGearbox;
    State.bPhysicsLimiter=Target.bPhysicsLimiter;
    SelectGear(Target);
    if (State.Profile==EVehicleProfile::GT3_V10 && State.Throttle>.5f && Target.Throttle<.12f)
    {
        Lift=1.f;
        if (PopCooldown<=0.f && State.Rpm>3400.f)
        {
            TriggerOneShot(Bank->Gt3ExhaustPop, .94f+.16f*Unit(State.Rpm/8600.f), .52f);
            PopCooldown=.12f;
        }
    }
    UpdateRivalSlots(Target);
    IngestImpactEvents(Target);
    IngestStartToneEvent(Target);

    const float Tach=FMath::IsFinite(Target.Rpm) ? Target.Rpm : 950.f;
    const float Speed=FMath::Clamp(FMath::IsFinite(Target.SpeedKph) ? Target.SpeedKph : 0.f,0.f,360.f);
    RawThrottle=Unit(FMath::IsFinite(Target.Throttle) ? Target.Throttle : 0.f);
    const bool bHasRivals=(Target.NumRivals>0) || (GetActiveRivalCount()>0);

    float RivalBufL[SubBlockMax];
    float RivalBufR[SubBlockMax];

    int32 Offset=0;
    while (Offset<Frames)
    {
        const int32 SubCount=FMath::Min(SubBlockMax,Frames-Offset);
        if (bHasRivals)
            RenderRivalSubBlock(Target,RivalBufL,RivalBufR,SubCount);

        for (int32 I=0; I<SubCount; ++I)
        {
            ShiftTime=FMath::Max(0.f,ShiftTime-Dt);
            if (Target.bPhysicsGearbox)
            {
                Cut+=Fast*(FMath::Clamp(Target.PhysicsShiftCut,0.f,1.f)-Cut);
                Blip+=Fast*(FMath::Clamp(Target.PhysicsBlip,0.f,1.f)-Blip);
            }
            else if (State.Profile==EVehicleProfile::GT3_V10)
            {
                Cut+=Fast*((ShiftTime>.058f ? 1.f : 0.f)-Cut);
            }
            else
            {
                Cut=0.f;
                Blip=0.f;
            }
            const float RpmTarget=FMath::Clamp(Target.bPhysicsGearbox ? Tach : (Tach+Blip*480.f),950.f,9000.f);
            RawTach=RpmTarget;
            State.Rpm+=Slow*(RpmTarget-State.Rpm);
            State.Throttle+=Slow*(RawThrottle-State.Throttle);
            State.ForwardG+=Slow*(Target.ForwardG-State.ForwardG);
            State.SpeedKph+=Slow*(Speed-State.SpeedKph);
            State.MotorRpm+=Slow*(Target.MotorRpm-State.MotorRpm);
            State.MotorLoad+=Slow*(Target.MotorLoad-State.MotorLoad);
            State.RegenLoad+=Slow*(Target.RegenLoad-State.RegenLoad);
            State.Hood+=Slow*(Target.Hood-State.Hood);
            State.Far+=Slow*(Target.Far-State.Far);
            State.Engine+=Slow*(Target.Engine-State.Engine);
            State.Wind+=Slow*(Target.Wind-State.Wind);
            State.Tires+=Slow*(Target.Tires-State.Tires);
            State.Rivals+=Slow*(Target.Rivals-State.Rivals);
            State.Impacts+=Slow*(Target.Impacts-State.Impacts);
            const float TargetStartLights=Unit(FMath::IsFinite(Target.StartLights) ? Target.StartLights : 0.f);
            State.StartLights+=Slow*(TargetStartLights-State.StartLights);
            State.Master+=Slow*(Target.Master-State.Master);
            State.Road.Contact+=Fast*(Target.Road.Contact-State.Road.Contact);
            State.Road.Scrub+=Fast*(Target.Road.Scrub-State.Road.Scrub);
            State.Road.Kerb+=Fast*(Target.Road.Kerb-State.Road.Kerb);
            State.Road.Turf+=Fast*(Target.Road.Turf-State.Road.Turf);
            State.Road.TurfSlip+=Fast*(Target.Road.TurfSlip-State.Road.TurfSlip);
            State.Road.Loose+=Fast*(Target.Road.Loose-State.Road.Loose);
            State.Road.BrakeLoad+=Fast*(Target.Road.BrakeLoad-State.Road.BrakeLoad);
            Mix(Stereo,bHasRivals ? RivalBufL[I] : 0.f,bHasRivals ? RivalBufR[I] : 0.f);
            Stereo+=2;
        }
        Offset+=SubCount;
    }
}

void FVoice::Mix(float* Stereo, float RivalInL, float RivalInR)
{
    float EL=0.f, ER=0.f;
    if (State.Profile==EVehicleProfile::EV_SU7Ultra)
        EvPowertrainSample(EL,ER);
    else
        Gt3EngineSample(EL,ER);

    const float EngineScale=State.Engine*(1.f-.22f*State.Far);
    EL*=EngineScale;
    ER*=EngineScale;

    // 2-band ego-low-mid-driven mud carve (~220 Hz peaking dip up to -4.5 dB on the rival bus):
    // keeps rival 1.5-4.5 kHz exhaust bite 100% un-ducked and prevents EV ego from unnecessarily
    // ducking GT3 low-end.
    const float EgoLowMid=EgoLowMidBand.Tick(.5f*(EL+ER));
    const float EgoLowMidAbs=FMath::Abs(EgoLowMid);
    const float CarveCoef=(EgoLowMidAbs>EgoLowMidEnv) ? Fast : Slow;
    EgoLowMidEnv+=CarveCoef*(EgoLowMidAbs-EgoLowMidEnv);
    const float CarveDepth=Unit((EgoLowMidEnv-.012f)/.13f);
    const float CarveK=-.4043f*CarveDepth; // 10^(-4.5/20) - 1 = -0.4043 (-4.5 dB peak dip at 220 Hz)
    LastMudCarveDb=-4.5f*CarveDepth;

    float CarvedRivalL=RivalInL;
    float CarvedRivalR=RivalInR;
    if (RivalInL!=0.f || RivalInR!=0.f || RivalMudBandL.Y1!=0.f || RivalMudBandR.Y1!=0.f)
    {
        CarvedRivalL+=CarveK*RivalMudBandL.Tick(RivalInL);
        CarvedRivalR+=CarveK*RivalMudBandR.Tick(RivalInR);
    }

    float RL=0.f, RR=0.f;
    RoadSample(RL,RR);
    RL*=State.Tires;
    RR*=State.Tires;

    float WL=0.f, WR=0.f;
    WindSample(WL,WR);
    WL*=State.Wind;
    WR*=State.Wind;

    float IL=0.f, IR=0.f;
    if (ImpactVoices[0].bActive || ImpactVoices[1].bActive || ImpactVoices[2].bActive || ImpactVoices[3].bActive)
        RenderImpactsSample(IL,IR);

    float L=EL+RL+WL+CarvedRivalL+IL;
    float R=ER+RR+WR+CarvedRivalR+IR;

    // Remove DC and sub-sonic rumble before the ballistic bus limiter.
    DcLpL+=DcCoef*(L-DcLpL);
    DcLpR+=DcCoef*(R-DcLpR);
    L-=DcLpL;
    R-=DcLpR;

    // Stereo-linked ballistic HDR bus limiter (attack ~3 ms, release ~160 ms, soft knee > 0.62)
    // eliminates instantaneous waveshaping intermodulation while keeping active WOT at -16..-18 LUFS.
    LastMasterLimGain=MasterLimiter.Process(L,R);
    const float Bus=.66f*State.Master;
    L*=Bus;
    R*=Bus;

    // Sum standing-start FIA cues post-vehicle-bus limiter (pre-SoftCeil) so they cut
    // cleanly above an 8-car revving grid without engine intermodulation or clipping.
    if (StartToneVoice.bActive)
    {
        const float Tone=RenderStartToneSample()*State.Master;
        L+=Tone;
        R+=Tone;
    }

    DcOutL+=DcCoef*(L-DcOutL);
    DcOutR+=DcCoef*(R-DcOutR);
    *Stereo++=SoftCeil(L-DcOutL);
    *Stereo++=SoftCeil(R-DcOutR);
}
}
