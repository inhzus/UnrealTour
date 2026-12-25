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

    // Offset initial loop phases slightly so layers never align mechanically.
    for (int32 I=0; I<FSampleBank::Gt3OnCount; ++I) Gt3OnPos[I]=double(I*1733);
    for (int32 I=0; I<FSampleBank::Gt3OffCount; ++I) Gt3OffPos[I]=double(I*2111);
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

    // 1) Low/mid-speed 800V SiC inverter hum (scales smoothly from standstill creep to ~180 km/h).
    float LowL=0.f, LowR=0.f;
    const float LowPitch=FMath::Clamp(.42f+1.85f*FMath::Pow(MotorNorm,.75f),.40f,2.35f);
    SampleLoopCubic(Bank->EvInverterLow,EvLowPos,double(LowPitch)*double(RateScale),LowL,LowR);
    const float LowPresence=Unit(SpeedKph/6.f)*(1.f-.55f*FMath::SmoothStep(.45f,.95f,MotorNorm));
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

void FVoice::Render(const FFrame& Target, float* Stereo, int32 Frames)
{
    // Fade briefly before clearing state on reset (or vehicle profile swap).
    if (State.ResetId!=Target.ResetId || State.Profile!=Target.Profile)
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
        State.Profile=Target.Profile;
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
    const float Tach=Target.Rpm;
    const float Speed=FMath::Clamp(Target.SpeedKph,0.f,360.f);
    RawThrottle=Target.Throttle;
    for (int32 I=0; I<Frames; ++I)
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
        State.Throttle+=Slow*(Target.Throttle-State.Throttle);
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
        State.Master+=Slow*(Target.Master-State.Master);
        State.Road.Contact+=Fast*(Target.Road.Contact-State.Road.Contact);
        State.Road.Scrub+=Fast*(Target.Road.Scrub-State.Road.Scrub);
        State.Road.Kerb+=Fast*(Target.Road.Kerb-State.Road.Kerb);
        State.Road.Turf+=Fast*(Target.Road.Turf-State.Road.Turf);
        State.Road.TurfSlip+=Fast*(Target.Road.TurfSlip-State.Road.TurfSlip);
        State.Road.Loose+=Fast*(Target.Road.Loose-State.Road.Loose);
        State.Road.BrakeLoad+=Fast*(Target.Road.BrakeLoad-State.Road.BrakeLoad);
        Mix(Stereo);
        Stereo+=2;
    }
}

void FVoice::Mix(float* Stereo)
{
    float EL=0.f, ER=0.f;
    if (State.Profile==EVehicleProfile::EV_SU7Ultra)
        EvPowertrainSample(EL,ER);
    else
        Gt3EngineSample(EL,ER);

    const float EngineScale=State.Engine*(1.f-.22f*State.Far);
    EL*=EngineScale;
    ER*=EngineScale;

    float RL=0.f, RR=0.f;
    RoadSample(RL,RR);
    RL*=State.Tires;
    RR*=State.Tires;

    float WL=0.f, WR=0.f;
    WindSample(WL,WR);
    WL*=State.Wind;
    WR*=State.Wind;

    float L=EL+RL+WL;
    float R=ER+RR+WR;

    // Remove DC and sub-sonic rumble before the bus limiter.
    DcLpL+=DcCoef*(L-DcLpL);
    DcLpR+=DcCoef*(R-DcLpR);
    L-=DcLpL;
    R-=DcLpR;

    const float Bus=.72f*State.Master;
    L=Bus*Limit(L);
    R=Bus*Limit(R);

    DcOutL+=DcCoef*(L-DcOutL);
    DcOutR+=DcCoef*(R-DcOutR);
    *Stereo++=SoftCeil(L-DcOutL);
    *Stereo++=SoftCeil(R-DcOutR);
}
}
