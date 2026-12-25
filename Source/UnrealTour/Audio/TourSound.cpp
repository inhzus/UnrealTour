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

// Rational tanh approximation, accurate to about 1e-3 on [-3, 3] and free of
// libm calls on the audio thread.
float FastTanh(float X)
{
    X=FMath::Clamp(X,-3.f,3.f);
    const float X2=X*X;
    return X*(27.f+X2)/(27.f+9.f*X2);
}

// Transparent below 0.40 full scale and smoothly rounded to a 0.47 ceiling.
float SoftCeil(float X)
{
    const float A=FMath::Abs(X);
    if (A<=.40f) return X;
    const float Y=.40f+.07f*FMath::Tanh((A-.40f)/.07f);
    return X<0.f ? -Y : Y;
}

float Wrap(float Phase)
{
    return Phase-FMath::FloorToFloat(Phase);
}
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
    : Rate(FMath::Max(SampleRate,8000.f)), Dt(1.f/Rate),
      Fast(1.f-FMath::Exp(-Dt*140.f)), Slow(1.f-FMath::Exp(-Dt*24.f)), Release(FMath::Exp(-Dt*220.f))
{
    State.Master=0;
    ValveDecay=FMath::Exp(-Dt*240.f);
    PopDecay=FMath::Exp(-Dt*46.f);
    PopSnapDecay=FMath::Exp(-Dt*210.f);
    ClunkDecay=FMath::Exp(-Dt*42.f);
    ClunkHiDecay=FMath::Exp(-Dt*160.f);
    BlowDecay=FMath::Exp(-Dt*10.f);
    DcCoef=1.f-FMath::Exp(-2.f*UE_PI*22.f*Dt);
    RefCoef=1.f-FMath::Exp(-2.f*UE_PI*3800.f*Dt);

    static constexpr float ExFreqA[ExhaustModes]={86,172,330,610,1150,2150,3900};
    static constexpr float ExFreqB[ExhaustModes]={99,194,372,695,1310,2430,4400};
    static constexpr float ExQ[ExhaustModes]={1.25f,1.35f,1.45f,1.55f,1.65f,1.45f,1.15f};
    for (int32 I=0; I<ExhaustModes; ++I)
    {
        ExhaustA[I].Tune(Rate,ExFreqA[I],ExQ[I]);
        ExhaustB[I].Tune(Rate,ExFreqB[I],ExQ[I]);
    }
    SubBand.Tune(Rate,58,1.1f);

    static constexpr float InFreq[IntakeModes]={240,470,880,1550,2600};
    static constexpr float InQ[IntakeModes]={1.10f,1.35f,1.45f,1.35f,1.05f};
    for (int32 I=0; I<IntakeModes; ++I) IntakeBand[I].Tune(Rate,InFreq[I],InQ[I]);
    IntakeAir[0].Tune(Rate,900,.55f);
    IntakeAir[1].Tune(Rate,2500,.65f);
    ExhaustAir[0].Tune(Rate,500,.70f);
    ExhaustAir[1].Tune(Rate,1650,.80f);
    ExhaustAir[2].Tune(Rate,3900,.90f);
    ValveBand[0].Tune(Rate,1200,1.35f);
    ValveBand[1].Tune(Rate,2700,1.25f);
    PopLow.Tune(Rate,120,.9f);
    PopMid.Tune(Rate,620,1.1f);
    PopHigh.Tune(Rate,2600,1.4f);
    BlowBand[0].Tune(Rate,3000,1.1f);
    BlowBand[1].Tune(Rate,5600,1.0f);
    SpoolBand.Tune(Rate,2200,.8f);
    ClunkBand[0].Tune(Rate,1800,1.2f);
    ClunkBand[1].Tune(Rate,4200,1.2f);

    TreadLow.Tune(Rate,110,1.0f);
    Tread.Tune(Rate,420,.80f);
    TreadL.Tune(Rate,690,.85f);
    TreadR.Tune(Rate,760,.85f);
    TreadHissL.Tune(Rate,1900,.65f);
    TreadHissR.Tune(Rate,2200,.65f);
    Drumming.Tune(Rate,89,2.0f);
    GrassRustle.Tune(Rate,1300,.80f);
    Gravel.Tune(Rate,2750,1.45f);
    GravelHi.Tune(Rate,4600,1.2f);
    RibsLow.Tune(Rate,95,1.2f);
    Ribs.Tune(Rate,620,1.5f);
    RibsHi.Tune(Rate,2300,1.2f);
    Rubber.Tune(Rate,1200,4.0f);
    Rubber2.Tune(Rate,880,5.0f);
    SquealNoiseBand.Tune(Rate,1650,1.0f);
    BrakeBand.Tune(Rate,1450,2.4f);
    BrakeHiss.Tune(Rate,3400,.90f);
    Air[0].Tune(Rate,205,.55f);
    Air[1].Tune(Rate,225,.55f);
    AirMid[0].Tune(Rate,620,.60f);
    AirMid[1].Tune(Rate,680,.60f);
    Hiss[0].Tune(Rate,2050,.65f);
    Hiss[1].Tune(Rate,2300,.65f);
    AirHigh[0].Tune(Rate,5100,.60f);
    AirHigh[1].Tune(Rate,5500,.60f);
    Gust.Tune(Rate,3.5f,.65f);

    // Seed per-bank pulse parameters so the voice is ready on the first sample.
    Fire(0);
    Fire(1);
    ValveEnv=PopEnv=PopSnap=0.f;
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
        ClunkEnv=Next<State.Gear ? 1.15f : .95f;
        ClunkHi=1.f;
        ClunkPhase=0.f;
        ClunkPitch=Next<State.Gear ? 124.f : 158.f;
        if (State.Throttle>.35f) BlowEnv=FMath::Max(BlowEnv,.45f*State.Throttle);
    }
    State.Gear=Next;
}

void FVoice::Fire(int32 Bank)
{
    static constexpr float Balance[6]={1.07f,.93f,1.02f,.94f,1.06f,.98f};
    const int32 C=NextCyl[Bank];
    NextCyl[Bank]=(C+2)%6;
    const float Rpm=State.Rpm;
    const float Load=Unit(State.Throttle*(.86f+.22f*State.ForwardG)+.72f*Blip);
    CylinderJitter=Noise();
    float Var=1.f+.035f*Noise();
    if (Rpm<1900.f)
    {
        const float M=Noise();
        if (M>.52f) Var*=.80f+.24f*(M-.52f);
    }
    if (Overrun>.08f) Var*=.84f+.30f*Noise();
    if (Cut>.15f) Var*=.34f+.26f*Noise();
    if (LimiterCut>.1f) Var*=.30f;
    BankGain[Bank]=FMath::Clamp(Balance[C]*Var,.22f,1.5f);
    const float Width=FMath::Clamp((.085f+.105f*Load)*(1.f+.07f*Noise()),.055f,.26f);
    BankInvW[Bank]=1.f/Width;
    BankEndD[Bank]=FMath::Exp(-1.f/Width);
    BankNorm[Bank]=1.f/FMath::Max(1.f-BankEndD[Bank],.05f);
    const float Sharp=FMath::Clamp(.012f-.0000007f*Rpm,.006f,.012f);
    BankAttack[Bank]=Sharp*(Bank==0 ? .90f : 1.05f)*(1.f+.18f*Noise());

    // Every firing opens and closes valves; a small percentage become overrun
    // pops or rev-limiter backfires.
    ValveEnv=FMath::Max(ValveEnv,.55f+.45f*Noise());
    if (Overrun>.12f && State.Throttle<.22f)
    {
        const float PopRate=(.007f+.015f*Overrun)*(1.f+.5f*Lift);
        if (Noise()>1.f-PopRate)
        {
            PopEnv=FMath::Max(PopEnv,.55f+.45f*Noise());
            PopSnap=FMath::Max(PopSnap,.65f+.35f*Noise());
        }
    }
    if (LimiterCut>.55f && Noise()>.72f)
    {
        PopEnv=FMath::Max(PopEnv,.5f+.3f*Noise());
        PopSnap=FMath::Max(PopSnap,.8f);
    }
}

void FVoice::EngineSample(float N, float& OutL, float& OutR)
{
    const float Rpm=State.Rpm;
    const float Rev=Unit((Rpm-950.f)/7250.f);
    const float Thr=Unit(State.Throttle);
    Wander+=Slow*(CylinderJitter-Wander);
    const float FireRpm=FMath::Max(650.f,Rpm+Wander*(Rpm<1700.f ? 48.f : 16.f));
    const float TargetLoad=Unit(Thr*(.86f+.22f*State.ForwardG)+.72f*Blip);
    LoadSmooth+=Slow*(TargetLoad-LoadSmooth);
    const float OverrunWant=Unit((Rev-.10f)*1.8f)*Unit(1.f-4.f*Thr);
    Overrun+=Slow*(OverrunWant-Overrun);

    // Hard ignition-cut limiter with a short on/off cycle and edge backfires.
    const bool bLimWant=State.bPhysicsGearbox ? State.bPhysicsLimiter :
        (RawTach>=State.RedlineRpm-120.f && RawThrottle>.55f);
    if (bLimWant)
    {
        LimiterPhase+=Dt*(15.f+8.f*Rev);
        if (LimiterPhase>=1.f) LimiterPhase-=1.f;
        const bool bCut=LimiterPhase<.52f;
        if (bCut!=bLimiterCutting)
        {
            if (bLimiterCutting && !bCut) { PopEnv=FMath::Max(PopEnv,.9f); PopSnap=1.f; }
            else if (!bLimiterCutting && bCut) { PopEnv=FMath::Max(PopEnv,.55f); PopSnap=.75f; }
        }
        bLimiterCutting=bCut;
    }
    else
    {
        LimiterPhase=0.f;
        bLimiterCutting=false;
    }
    LimiterCut+=Fast*((bLimiterCutting ? 1.f : 0.f)-LimiterCut);

    // Per-bank 4-stroke combustion pulse rate: (CylindersPerBank / 2) * (RPM / 60).
    // [Real] Huracan GT3 5.2L V10: 5 cyl/bank -> RPM/24 Hz; 6-cyl racing voice: 3 cyl/bank -> RPM/40 Hz.
    constexpr float V10BankDivisor=24.f;
    constexpr float SixBankDivisor=40.f;
    const float PulseRate=FireRpm*Dt/(State.bPhysicsGearbox ? V10BankDivisor : SixBankDivisor);
    float Raw[2];
    for (int32 B=0; B<2; ++B)
    {
        BankPhase[B]+=PulseRate;
        if (BankPhase[B]>=1.f)
        {
            BankPhase[B]-=1.f;
            Fire(B);
        }
        const float P=BankPhase[B];
        const float Attack=P/(P+BankAttack[B]);
        const float Tail=FMath::Max(FMath::Exp(-P*BankInvW[B])-BankEndD[B],0.f)*BankNorm[B];
        Raw[B]=Attack*Tail*BankGain[B];
    }
    const float Drive=1.25f+2.1f*LoadSmooth+.85f*Rev;
    const float Bias=.17f*Drive;
    const float Rest=FastTanh(-Bias);
    float Shape[2];
    for (int32 B=0; B<2; ++B)
    {
        const float X=Raw[B]*Drive;
        Shape[B]=FastTanh(X+.10f*X*X-Bias)-Rest;
    }

    // Two three-into-one exhaust banks with slightly different pipe resonances.
    static constexpr float ExWeight[ExhaustModes]={.45f,.82f,.94f,.94f,1.18f,1.14f,.62f};
    float ExA=0.f, ExB=0.f;
    // The exhaust gets leaner in the lows and much brighter in the upper
    // resonances as the engine climbs toward redline.
    const float TiltLow=.96f-.16f*Rev;
    const float TiltMid=.94f+.18f*Rev;
    const float TiltHigh=.90f+.80f*Rev;
    for (int32 I=0; I<ExhaustModes; ++I)
    {
        const float W=ExWeight[I]*(I<3 ? TiltLow : I==3 ? TiltMid : TiltHigh);
        ExA+=W*ExhaustA[I].Tick(Shape[0]);
        ExB+=W*ExhaustB[I].Tick(Shape[1]);
    }
    const float Sub=SubBand.Tick(.5f*(Shape[0]+Shape[1]));

    // Firing-order reinforcement keeps the note locked to RPM.
    const float FP=Wrap(BankPhase[0]*2.f);
    const float FireTone=FMath::Sin(2.f*UE_PI*FP);
    const float Fire2=FMath::Sin(4.f*UE_PI*FP);
    const float Half0=FMath::Sin(2.f*UE_PI*BankPhase[0]);
    const float Half1=FMath::Sin(2.f*UE_PI*BankPhase[1]);
    const float Tone=(.055f*FireTone+.035f*Fire2+.060f*(BankGain[0]*Half0+BankGain[1]*Half1)*.5f)
        *(.35f+.65f*LoadSmooth);

    // Induction honk and air.
    const float IntakeExcite=Shape[0]+Shape[1];
    static constexpr float InWeight[IntakeModes]={.62f,.88f,.94f,.86f,.62f};
    float Intake=0.f;
    for (int32 I=0; I<IntakeModes; ++I) Intake+=InWeight[I]*IntakeBand[I].Tick(IntakeExcite);
    const float AirIn=IntakeAir[0].Tick(N)*.9f+IntakeAir[1].Tick(N)*.7f;

    // Exhaust turbulence, gated by combustion pulses.
    const float Flow=(.10f+.90f*LoadSmooth)*(.22f+.78f*Rev)*(1.f-.25f*Cut);
    const float Mod=.78f+.22f*Unit(Raw[0]+Raw[1]);
    const float ExhAir=(ExhaustAir[0].Tick(N)*.55f+ExhaustAir[1].Tick(N)*.80f+ExhaustAir[2].Tick(N)*.38f)
        *Flow*Mod;

    // Valve train taps.
    ValveEnv*=ValveDecay;
    ValvePhase1+=Dt*(1800.f+400.f*Rev); if (ValvePhase1>=1.f) ValvePhase1-=1.f;
    ValvePhase2+=Dt*(3300.f+500.f*Rev); if (ValvePhase2>=1.f) ValvePhase2-=1.f;
    const float ValveTick=ValveEnv*(.65f*FMath::Sin(2.f*UE_PI*ValvePhase1)+.45f*FMath::Sin(2.f*UE_PI*ValvePhase2));
    const float ValveNoise=ValveBand[0].Tick(N*ValveEnv)+ValveBand[1].Tick(N*.25f*ValveEnv+N*.03f*Rev*LoadSmooth);
    const float Valves=ValveTick*.75f+ValveNoise*.45f;

    // Straight-cut gear mesh whine.
    float Whine=0.f;
    if (State.Gear>0)
    {
        const float Teeth=26.f+2.f*FMath::Clamp(State.Gear,1,7);
        WhinePhase=Wrap(WhinePhase+Dt*(Rpm/60.f)*Teeth);
        const float S1=FMath::Sin(2.f*UE_PI*WhinePhase);
        const float S2=FMath::Sin(4.f*UE_PI*WhinePhase);
        const float GearTone=FMath::Clamp(1.f+.10f*(4-State.Gear),.7f,1.25f);
        Whine=(S1+.35f*S2)*GearTone*Unit(State.SpeedKph*.05f)*(.35f+.65f*LoadSmooth)*(.3f+.7f*Rev);
    }

    // Turbo spool and lift-off flutter.
    const float TurboFreq=1200.f+3900.f*Rev*(.35f+.65f*LoadSmooth);
    TurboPhase=Wrap(TurboPhase+Dt*TurboFreq);
    const float TurboTone=(FMath::Sin(2.f*UE_PI*TurboPhase)+.30f*FMath::Sin(4.f*UE_PI*TurboPhase))
        *LoadSmooth*(.25f+.75f*Rev);
    const float Spool=SpoolBand.Tick(N)*(.35f+.65f*Rev)*LoadSmooth;
    BlowEnv*=BlowDecay;
    BlowPhase=Wrap(BlowPhase+Dt*32.f);
    const float BlowFlutter=.60f+.40f*FMath::Sin(2.f*UE_PI*BlowPhase);
    const float Blow=(BlowBand[0].Tick(N)*.85f+BlowBand[1].Tick(N)*.65f)*BlowEnv*BlowFlutter;

    // Overrun pops, afterfires and the shift cut re-engagement bang.
    PopEnv*=PopDecay;
    PopSnap*=PopSnapDecay;
    const float PopSrc=N*PopEnv+.85f*PopSnap;
    const float Pops=PopLow.Tick(PopSrc)*1.25f+PopMid.Tick(PopSrc)*.95f+PopHigh.Tick(PopSrc*.7f)*.65f;
    Lift*=1.f-2.9f*Dt;

    // Shift clunk.
    ClunkEnv*=ClunkDecay;
    ClunkHi*=ClunkHiDecay;
    ClunkPhase=Wrap(ClunkPhase+Dt*(ClunkPitch*(1.f+.35f*ClunkEnv)));
    const float Clunk=ClunkEnv*FMath::Sin(2.f*UE_PI*ClunkPhase)*.8f
        +ClunkBand[0].Tick(N*ClunkHi)*1.3f+ClunkBand[1].Tick(N*ClunkHi)*.8f;

    if (Cut>.55f) bCutEngaged=true;
    else if (bCutEngaged && Cut<.32f)
    {
        bCutEngaged=false;
        if (Thr>.25f) { PopEnv=FMath::Max(PopEnv,.75f); PopSnap=1.f; }
    }

    // Layer gain staging. Master remains a post-limiter linear trim.
    const float Dyn=((1.62f-.65f*FMath::SmoothStep(0.f,.25f,LoadSmooth)+.13f*LoadSmooth)+.12f*Overrun)
        *(1.f-.66f*Cut)*(1.f-.82f*LimiterCut);
    const float ExGain=.46f*Dyn;
    const float SubGain=.34f*Dyn;
    const float ToneGain=.64f*Dyn;
    const float ExhaustAirGain=1.00f;
    const float IntakeGain=.44f*(.35f+.95f*LoadSmooth)*(.70f+.45f*Rev)*(1.f-.45f*Cut);
    const float IntakeAirGain=.16f*(.06f+.45f*LoadSmooth)*(.25f+.75f*Rev);
    const float ValveGain=.075f*(.55f+.45f*Rev)*(.70f+.30f*LoadSmooth);
    const float WhineGain=.020f;
    const float TurboGain=.016f;
    const float SpoolGain=.065f;
    const float BlowGain=.30f;
    const float PopGain=1.15f;
    const float ClunkGain=.21f;

    const float RearL=ExA*ExGain+Sub*SubGain*.75f+Tone*ToneGain*.60f;
    const float RearR=ExB*ExGain+Sub*SubGain*.75f+Tone*ToneGain*.60f;
    const float RearShared=ExhAir*ExhaustAirGain+Pops*PopGain+Sub*SubGain*.25f+Tone*ToneGain*.40f;
    const float FrontShared=Intake*IntakeGain+AirIn*IntakeAirGain;
    const float Mechs=Valves*ValveGain+Whine*WhineGain+TurboTone*TurboGain+Spool*SpoolGain
        +Blow*BlowGain+Clunk*ClunkGain;

    const float Hood=State.Hood, Far=State.Far;
    const float RearPersp=1.f-.43f*Hood;
    const float FrontPersp=.77f+.56f*Hood;
    float L=RearL*RearPersp*.82f+RearR*RearPersp*.28f+RearShared*RearPersp*.62f
        +(FrontShared+Mechs)*FrontPersp;
    float R=RearL*RearPersp*.28f+RearR*RearPersp*.82f+RearShared*RearPersp*.62f
        +(FrontShared+Mechs)*FrontPersp;

    // Short open-track early reflections: inexpensive, decorrelated per side and
    // low enough to add depth without smearing the exhaust transient.
    const float Send=(L+R)*.5f;
    Reflect[ReflectCursor]=Send;
    auto Tap=[&](float Ms)->float
    {
        const int32 D=FMath::Clamp(FMath::RoundToInt(Ms*.001f*Rate),1,ReflectSize-2);
        int32 Idx=ReflectCursor-D;
        if (Idx<0) Idx+=ReflectSize;
        return Reflect[Idx];
    };
    const float WetL=.125f*Tap(13.1f)+.100f*Tap(21.7f)+.075f*Tap(33.4f)+.052f*Tap(47.2f);
    const float WetR=.119f*Tap(15.9f)+.100f*Tap(25.3f)+.075f*Tap(36.8f)+.052f*Tap(51.1f);
    if (++ReflectCursor>=ReflectSize) ReflectCursor=0;
    RefLpL+=RefCoef*(WetL-RefLpL);
    RefLpR+=RefCoef*(WetR-RefLpR);
    const float Wet=(1.f-.58f*Hood)*(1.f+.28f*Far);
    const float FarRoll=1.f-.08f*Far;
    L=(L+RefLpL*Wet*FarRoll)*FarRoll;
    R=(R+RefLpR*Wet*FarRoll)*FarRoll;
    OutL=L;
    OutR=R;
}

void FVoice::RoadSample(float NL, float NR, float& OutL, float& OutR)
{
    const FRoad& Road=State.Road;
    const float Speed=State.SpeedKph/350.f;
    const float Moving=Unit(State.SpeedKph*.11f);
    const float Roll=Moving*(.24f+.76f*FMath::Sqrt(FMath::Max(Speed,0.f)));
    const float Hard=FMath::Max(Road.Contact-Road.Turf,0.f);
    const float SharedN=Noise();

    const float Rumble=TreadLow.Tick(SharedN)*Hard*(.35f+.85f*Speed);
    const float Mid=Tread.Tick(SharedN)*Hard*.72f;
    const float RoarL=TreadL.Tick(NL)*Hard*.48f;
    const float RoarR=TreadR.Tick(NR)*Hard*.48f;
    const float HissL=TreadHissL.Tick(NL)*Hard*(.08f+.30f*Speed)*.60f;
    const float HissR=TreadHissR.Tick(NR)*Hard*(.08f+.30f*Speed)*.60f;

    const float Grass=Drumming.Tick(SharedN)*Road.Turf*2.6f
        +GrassRustle.Tick(NL)*Road.Turf*(.5f+.9f*Speed)*1.1f;
    if (Noise()>1.f-.016f*Speed) Stone=1.f;
    Stone*=Release;
    const float Debris=Gravel.Tick(SharedN)*(.20f*Road.Turf+Stone*Road.Loose*1.35f)
        +GravelHi.Tick(NR)*(Stone*Road.Loose*.85f);

    // Kerb ribs about every half metre: low thump, mid knock, top rattle.
    KerbPhase+=State.SpeedKph*Dt/1.8f;
    if (KerbPhase>=1.f) KerbPhase-=1.f;
    const float RibPulse=Unit(1.f-KerbPhase*6.f);
    const float RibEnv=RibPulse*RibPulse;
    const float RibL=RibsLow.Tick(RibEnv+SharedN*.15f)*2.6f;
    const float RibM=Ribs.Tick(RibEnv+SharedN*.30f)*2.2f;
    const float RibH=RibsHi.Tick(RibEnv*.7f+NL*.20f)*1.4f;
    const float Rib=(RibL+RibM+RibH)*Road.Kerb;

    // Rubber squeal: two wandering tonal modes plus broad friction noise.
    Flutter+=Fast*(NR-Flutter);
    SkidPhase+=Dt*(720.f+250.f*Road.Scrub+135.f*Speed+500.f*Flutter);
    if (SkidPhase>=1.f) SkidPhase-=1.f;
    SkidPhase2+=Dt*(1010.f+300.f*Road.Scrub+165.f*Speed+430.f*Flutter);
    if (SkidPhase2>=1.f) SkidPhase2-=1.f;
    const float SquealTone=.62f*FMath::Sin(2.f*UE_PI*SkidPhase)+.34f*FMath::Sin(2.f*UE_PI*SkidPhase2);
    const float SquealNoise=Rubber.Tick(NL)*1.85f+Rubber2.Tick(NR)*1.05f+SquealNoiseBand.Tick(NL)*.20f;
    const float Slide=SquealNoise+SquealTone*(.12f+.08f*Road.Scrub);

    const float BrakeLayer=(BrakeBand.Tick(NR)*.08f+BrakeHiss.Tick(NL)*.16f)
        *Road.BrakeLoad*(.25f+.75f*Speed);

    const float SideL=Rumble+Mid+RoarL+HissL;
    const float SideR=Rumble+Mid+RoarR+HissR;
    OutL=Roll*(SideL+Grass+Debris+Rib+BrakeLayer)+Moving*Road.Scrub*Slide;
    OutR=Roll*(SideR+Grass*.72f+Debris+Rib+BrakeLayer)+Moving*Road.Scrub*Slide;
}

float FVoice::WindSample(int32 Side, float N)
{
    const float V=State.SpeedKph/350.f;
    const float Base=.94f*V*(.72f+.68f*V);
    const float Rush=Air[Side].Tick(N)*1.25f+AirMid[Side].Tick(N)*.95f
        +Hiss[Side].Tick(N)*(.22f+.32f*V)+AirHigh[Side].Tick(N)*(.05f+.22f*V);
    return Base*Rush*(1.f+.2f*State.Hood);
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
    State.RedlineRpm=Target.RedlineRpm;
    State.bPhysicsGearbox=Target.bPhysicsGearbox;
    State.bPhysicsLimiter=Target.bPhysicsLimiter;
    SelectGear(Target);
    if (State.Throttle>.5f && Target.Throttle<.12f)
    {
        Lift=1.f;
        BlowEnv=FMath::Max(BlowEnv,.85f*State.Throttle);
        PopEnv=FMath::Max(PopEnv,.55f);
        PopSnap=FMath::Max(PopSnap,.45f);
    }
    const float Tach=Target.Rpm;
    const float Speed=FMath::Clamp(Target.SpeedKph,0.f,350.f);
    RawThrottle=Target.Throttle;
    for (int32 I=0; I<Frames; ++I)
    {
        ShiftTime=FMath::Max(0.f,ShiftTime-Dt);
        if (Target.bPhysicsGearbox)
        {
            Cut+=Fast*(FMath::Clamp(Target.PhysicsShiftCut,0.f,1.f)-Cut);
            Blip+=Fast*(FMath::Clamp(Target.PhysicsBlip,0.f,1.f)-Blip);
        }
        else
        {
            Cut+=Fast*((ShiftTime>.058f ? 1.f : 0.f)-Cut);
        }
        // On physics-driven GT3 gearbox, Tach IS already true crankshaft RPM
        // (including physical rev-match blips), so do not add a synthetic blip offset.
        const float RpmTarget=FMath::Clamp(Target.bPhysicsGearbox ? Tach : (Tach+Blip*480.f),950.f,9000.f);
        RawTach=RpmTarget;
        State.Rpm+=Slow*(RpmTarget-State.Rpm);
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
        State.Road.BrakeLoad+=Fast*(Target.Road.BrakeLoad-State.Road.BrakeLoad);
        Mix(Stereo);
        Stereo+=2;
    }
}

void FVoice::Mix(float* Stereo)
{
    float EL, ER;
    EngineSample(Noise(),EL,ER);
    const float EngineScale=State.Engine*(1.f-.24f*State.Far);
    EL*=EngineScale;
    ER*=EngineScale;
    float RL, RR;
    RoadSample(Noise(),Noise(),RL,RR);
    RL*=State.Tires;
    RR*=State.Tires;
    const float Gusts=FMath::Clamp(1.f+11.f*Gust.Tick(Noise()),.62f,1.38f);
    const float WL=WindSample(0,Noise())*State.Wind*Gusts;
    const float WR=WindSample(1,Noise())*State.Wind*Gusts;
    float L=EL+RL+WL;
    float R=ER+RR+WR;
    // Remove DC and sub-sonic rumble before the bus limiter.
    DcLpL+=DcCoef*(L-DcLpL);
    DcLpR+=DcCoef*(R-DcLpR);
    L-=DcLpL;
    R-=DcLpR;
    const float Bus=.405f*State.Master;
    L=Bus*Limit(L);
    R=Bus*Limit(R);
    // The asymmetric exhaust bus can be driven into the smooth limiter, which
    // shifts its mean slightly; remove that DC again after the limiter.
    DcOutL+=DcCoef*(L-DcOutL);
    DcOutR+=DcCoef*(R-DcOutR);
    *Stereo++=SoftCeil(L-DcOutL);
    *Stereo++=SoftCeil(R-DcOutR);
}
}
