#include "TourSound.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "../TourDisplay.h"
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSoundTest,"UnrealTour.Audio.Drive",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourSoundTest::RunTest(const FString&)
{
    constexpr int32 Frames=512;
    float Stereo[Frames*2];
    TourSound::FVoice Voice(48000);
    TourSound::FFrame Input;
    FTourTelemetry Dash;
    double Cost=0.;
    int32 Blocks=0;
    float Peak=0;
    bool bFinite=true;
    auto Render=[&](int32 Count)
    {
        double Energy=0.;
        for (int32 Block=0; Block<Count; ++Block)
        {
            const double Start=FPlatformTime::Seconds();
            Voice.Render(Input,Stereo,Frames);
            Cost+=FPlatformTime::Seconds()-Start;
            ++Blocks;
            for (float X : Stereo)
            {
                bFinite &= FMath::IsFinite(X);
                Peak=FMath::Max(Peak,FMath::Abs(X));
                if (Block>=Count/2) Energy+=X*X;
            }
        }
        return FMath::Sqrt(Energy/((Count-Count/2)*Frames*2));
    };
    auto Drive=[&](float Kph, float Throttle)
    {
        Dash.UpdateGear(Kph,Throttle);
        Input.SpeedKph=FMath::Abs(Kph);
        Input.Rpm=Dash.Rpm;
        Input.Gear=Dash.Gear;
        Input.Throttle=Throttle;
    };
    auto Contact=[&](float Slip, float Brake, float Edge, float Kerb)
    {
        Input.Road={};
        for (int32 I=0; I<4; ++I) Input.Road.AddWheel(1.f,Slip,Brake,Edge,Kerb);
    };

    const double Idle=Render(100);
    float Prior[Frames*2];
    FMemory::Memcpy(Prior,Stereo,sizeof(Prior));
    Render(100);
    TestTrue(TEXT("Idle varies across blocks"),FMemory::Memcmp(Prior,Stereo,sizeof(Prior))!=0);
    TestTrue(TEXT("Idle is audible"),Idle>.004 && Idle<.08);
    Contact(0,0,0,0);
    int32 Shifts=0;
    bool bAligned=true;
    Input.ForwardG=.85f;
    for (int32 Step=0; Step<=1400; ++Step)
    {
        const int32 Last=Voice.GetGear();
        Drive(Step*.25f,1.f);
        Render(1);
        bAligned &= Voice.GetGear()==Dash.Gear;
        if (Last>0 && Voice.GetGear()>Last && Voice.GetShiftCut()>.5f) ++Shifts;
    }
    TestEqual(TEXT("Six torque cuts through 350 km/h"),Shifts,6);
    TestTrue(TEXT("Audio follows every HUD shift from 0 to 350 km/h"),bAligned);
    const double Top=Render(100);
    TestTrue(TEXT("Seventh settles at the displayed RPM"),Voice.GetGear()==7 &&
        FMath::Abs(Voice.GetRpm()-Dash.Rpm)<1. && Top>Idle);
    Input.Hood=1;
    Input.ForwardG=-1;
    Contact(.22f,1,50,1);
    const double Stress=Render(120);
    Drive(265,0);
    Render(10);
    TestEqual(TEXT("No seventh gear hunting"),Voice.GetGear(),7);
    Drive(242,0);
    Render(10);
    TestEqual(TEXT("Downshift under braking"),Voice.GetGear(),6);
    Input.SpeedKph=300.f;
    Render(100);
    TestEqual(TEXT("Lateral motion cannot force seventh"),Voice.GetGear(),Dash.Gear);

    // Feed the same samples and load into each perspective. Only the
    // player's camera and gain differ, so measurement is repeatable.
    auto Perspective=[](float Far,float Hood,float Gain)
    {
        TourSound::FVoice TestVoice(48000);
        TourSound::FFrame Frame;
        Frame.Throttle=1;
        Frame.Gear=3;
        Frame.Rpm=5600;
        Frame.Far=Far;
        Frame.Hood=Hood;
        Frame.Master=Gain;
        float Output[1024];
        double Sum=0.;
        for (int32 Block=0;Block<100;++Block)
        {
            TestVoice.Render(Frame,Output,512);
            if (Block>=50) for (float Value : Output) Sum+=Value*Value;
        }
        return FMath::Sqrt(Sum/(50.*1024));
    };
    const double Close=Perspective(0,0,1), Far=Perspective(1,0,1), Hood=Perspective(0,1,1);
    TestTrue(TEXT("Far attenuates and hood changes the engine"),Far<Close && Hood>0. && FMath::Abs(Hood-Close)>.001);
    TestTrue(TEXT("Half gain scales both channels"),FMath::IsNearlyEqual(Perspective(0,0,.5f)/Close,.5,.001));
    AddInfo(FString::Printf(TEXT("Engine RMS close %.4f far %.4f hood %.4f"),Close,Far,Hood));

    Input={};
    Input.ResetId=1;
    Render(80);
    TestTrue(TEXT("Reset returns to neutral idle"),Voice.GetGear()==0 && Voice.GetRpm()==950.f);
    Drive(110,0);
    Input.Engine=0;
    Input.Wind=0;
    Contact(0,0,0,0);
    const double Roll=Render(100);
    Contact(0,1,0,0);
    const double Braking=Render(100);
    Contact(.2f,0,0,0);
    const double Slide=Render(100);
    Contact(.2f,0,50,1);
    const double Kerb=Render(100);
    Contact(.2f,0,300,0);
    const double Turf=Render(100);
    TestEqual(TEXT("Soft ground suppresses pavement squeal"),Input.Road.Scrub,0.f);
    Contact(.2f,0,800,0);
    const double Loose=Render(100);
    TestTrue(TEXT("Brake, slip and kerb change the tire bed"),
        Roll>.003 && Braking>Roll && Slide>Braking && Kerb>Slide);
    TestTrue(TEXT("Stones over grass"),Turf>.003 && Loose>Turf);
    Input.Road={};
    Input.Road.AddWheel(0,.3f,1,800,1);
    TestTrue(TEXT("Zero wheel load kills all tire layers"),Render(100)<.00001);

    Input.Wind=1;
    const double Breeze=Render(100);
    Drive(300,0);
    const double Fast=Render(100);
    Drive(350,0);
    const double MaxWind=Render(100);
    TestTrue(TEXT("Air rush grows through 350 km/h in flight"),Breeze>.002 && Fast>Breeze && MaxWind>Fast);
    Input.Master=0;
    TestTrue(TEXT("Mute fades to silence"),Render(100)<.00001);
    TestTrue(TEXT("Finite mix with six dB headroom"),bFinite && Peak<.50f);
    TestTrue(TEXT("Smooth ceiling keeps extra headroom"),Peak<.48f);
    AddInfo(FString::Printf(TEXT("Stereo RMS idle %.4f, 350 %.4f, stress %.4f, roll %.4f, brake %.4f, skid %.4f, kerb %.4f, turf %.4f, loose %.4f, wind 110/300/350 %.4f/%.4f/%.4f, peak %.4f, mean %.3f ms/512 frames over %d blocks"),
        Idle,Top,Stress,Roll,Braking,Slide,Kerb,Turf,Loose,Breeze,Fast,MaxWind,Peak,Cost*1000./Blocks,Blocks));
    TestTrue(TEXT("DSP stays within the 0.5 ms per 512 frame budget"),Cost*1000./Blocks<.5);

    // Layered GT character checks on fresh voices: RPM brightness, stereo
    // width, DC, overrun and the ignition-cut limiter.
    struct FSteady
    {
        double Rms=0, High=0, Low=0, Mid=0, Side=0, Mean=0;
        float Peak=0;
        bool bFinite=true;
    };
    auto MeasureSteady=[](float Rpm, float Throttle, float Seconds)
    {
        TourSound::FVoice V(48000);
        TourSound::FFrame F;
        F.Engine=1; F.Wind=0; F.Tires=0; F.Gear=4;
        F.Rpm=Rpm; F.SpeedKph=Rpm/8200.f*184.f; F.Throttle=Throttle; F.ForwardG=.85f;
        TourSound::FBand High, Low;
        High.Tune(48000,2600,0.9f);
        Low.Tune(48000,260,1.2f);
        float Buffer[512*2];
        FSteady Out;
        const int32 Blocks=FMath::Max(2,FMath::RoundToInt(Seconds*48000.f/512.f));
        double SumSq=0, SumHigh=0, SumLow=0, SumMid=0, SumSide=0, Sum=0;
        int32 Samples=0;
        for (int32 Block=0; Block<Blocks; ++Block)
        {
            V.Render(F,Buffer,512);
            const bool bCount=Block>=Blocks/2;
            for (int32 I=0; I<512; ++I)
            {
                const float L=Buffer[I*2], R=Buffer[I*2+1];
                Out.bFinite&=FMath::IsFinite(L)&&FMath::IsFinite(R);
                Out.Peak=FMath::Max(Out.Peak,FMath::Max(FMath::Abs(L),FMath::Abs(R)));
                const float Mid=.5f*(L+R), Side=.5f*(L-R);
                const float H=High.Tick(Mid), Lo=Low.Tick(Mid);
                if (bCount)
                {
                    SumSq+=double(L)*L+double(R)*R;
                    SumHigh+=double(H)*H; SumLow+=double(Lo)*Lo;
                    SumMid+=double(Mid)*Mid; SumSide+=double(Side)*Side;
                    Sum+=L+R; ++Samples;
                }
            }
        }
        Out.Rms=FMath::Sqrt(SumSq/(2.*Samples));
        Out.High=FMath::Sqrt(SumHigh/Samples);
        Out.Low=FMath::Sqrt(SumLow/Samples);
        Out.Mid=FMath::Sqrt(SumMid/Samples);
        Out.Side=FMath::Sqrt(SumSide/Samples);
        Out.Mean=Sum/(2.*Samples);
        return Out;
    };
    const FSteady LowRpm=MeasureSteady(2000,1,1.6f);
    const FSteady HighRpm=MeasureSteady(7800,1,1.6f);
    const FSteady Coast=MeasureSteady(6500,0,1.6f);
    TestTrue(TEXT("Full-load level builds toward redline"),HighRpm.Rms>LowRpm.Rms*1.4);
    TestTrue(TEXT("High RPM is brighter than low RPM"),
        HighRpm.High/FMath::Max(HighRpm.Low,1e-9)>LowRpm.High/FMath::Max(LowRpm.Low,1e-9)*1.15 &&
        HighRpm.High>LowRpm.High*2.4);
    TestTrue(TEXT("Engine has upper-mid and presence content at high RPM"),HighRpm.High>.004 && HighRpm.High/HighRpm.Mid>.04);
    TestTrue(TEXT("Engine is stereo yet mono compatible"),HighRpm.Side>HighRpm.Mid*.06 && HighRpm.Side<HighRpm.Mid*.8);
    TestTrue(TEXT("Layered mix has no DC offset"),FMath::Abs(HighRpm.Mean)<.002 && FMath::Abs(Coast.Mean)<.002);
    TestTrue(TEXT("Overrun remains audible but lighter than full load"),Coast.Rms>.008 && Coast.Rms<HighRpm.Rms*.95);
    TestTrue(TEXT("Steady layered voice stays finite under ceiling"),HighRpm.bFinite && HighRpm.Peak<.48f);

    TourSound::FVoice LimitVoice(48000);
    TourSound::FFrame LimitFrame;
    LimitFrame.Engine=1; LimitFrame.Wind=0; LimitFrame.Tires=0; LimitFrame.Gear=6;
    LimitFrame.Rpm=8200; LimitFrame.SpeedKph=310; LimitFrame.Throttle=1; LimitFrame.ForwardG=.85f;
    float LimitMax=0, LimitPeak=0;
    float LimitBuffer[512*2];
    for (int32 Block=0; Block<30; ++Block)
    {
        LimitVoice.Render(LimitFrame,LimitBuffer,512);
        LimitMax=FMath::Max(LimitMax,LimitVoice.GetLimiterCut());
        for (float Value : LimitBuffer) LimitPeak=FMath::Max(LimitPeak,FMath::Abs(Value));
    }
    TestTrue(TEXT("Rev limiter pulses ignition cut and backfires"),LimitMax>.5f && LimitPeak<.48f);
    TourSound::FVoice RaceVoice(48000);
    LimitFrame.RedlineRpm=8600.f;
    for (int32 Block=0; Block<30; ++Block)
        RaceVoice.Render(LimitFrame,LimitBuffer,512);
    TestTrue(TEXT("GT3 limiter stays clear of the 8200 rpm power band"),RaceVoice.GetLimiterCut()==0.f);
    AddInfo(FString::Printf(TEXT("Layered steady: 2k RMS %.4f high %.4f low %.4f ratio %.3f | 7.8k RMS %.4f high %.4f low %.4f ratio %.3f high/mid %.3f side/mid %.3f peak %.4f | coast RMS %.4f | limiter cut %.2f"),
        LowRpm.Rms,LowRpm.High,LowRpm.Low,LowRpm.High/FMath::Max(LowRpm.Low,1e-9),
        HighRpm.Rms,HighRpm.High,HighRpm.Low,HighRpm.High/FMath::Max(HighRpm.Low,1e-9),
        HighRpm.High/FMath::Max(HighRpm.Mid,1e-9),HighRpm.Side/FMath::Max(HighRpm.Mid,1e-9),HighRpm.Peak,
        Coast.Rms,LimitMax));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudioSampleBankAndProfilesTest,"UnrealTour.Audio.SampleBankAndProfiles",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourAudioSampleBankAndProfilesTest::RunTest(const FString&)
{
    const auto Bank=TourSound::FSampleBank::Get();
    TestEqual(TEXT("All 24 processed audio samples loaded"),Bank->LoadedCount,Bank->ExpectedCount);
    TestTrue(TEXT("Sample bank reports complete"),Bank->IsComplete());

    auto CheckSample=[&](const TCHAR* Name, const TourSound::FSample& S, bool bLoop)
    {
        TestTrue(FString::Printf(TEXT("%s loaded"),Name),S.bLoaded && S.NumFrames>=1000 && S.SampleRate==48000);
        if (!S.bLoaded || S.NumFrames<16) return;
        float Peak=0.f;
        double SumL=0., SumR=0.;
        bool bFinite=true;
        for (int32 I=0; I<S.NumFrames; ++I)
        {
            const float L=S.Left[I], R=S.Right[I];
            bFinite &= FMath::IsFinite(L) && FMath::IsFinite(R);
            Peak=FMath::Max(Peak,FMath::Max(FMath::Abs(L),FMath::Abs(R)));
            SumL+=L;
            SumR+=R;
        }
        const double Dc=FMath::Max(FMath::Abs(SumL),FMath::Abs(SumR))/double(S.NumFrames);
        TestTrue(FString::Printf(TEXT("%s finite and under peak ceiling"),Name),bFinite && Peak>.05f && Peak<.92f);
        TestTrue(FString::Printf(TEXT("%s has negligible DC offset"),Name),Dc<.002);
        if (bLoop)
        {
            const int32 N=S.NumFrames;
            const float PredL=2.f*S.Left[N-1]-S.Left[N-2];
            const float PredR=2.f*S.Right[N-1]-S.Right[N-2];
            const float Seam=FMath::Max(FMath::Abs(S.Left[0]-PredL),FMath::Abs(S.Right[0]-PredR));
            TestTrue(FString::Printf(TEXT("%s has seamless loop wrap (%.5f)"),Name,Seam),Seam<.04f);
        }
    };

    for (int32 I=0; I<TourSound::FSampleBank::Gt3OnCount; ++I)
        CheckSample(*FString::Printf(TEXT("Gt3On[%d]"),I),Bank->Gt3On[I],true);
    for (int32 I=0; I<TourSound::FSampleBank::Gt3OffCount; ++I)
        CheckSample(*FString::Printf(TEXT("Gt3Off[%d]"),I),Bank->Gt3Off[I],true);
    CheckSample(TEXT("Gt3Gearbox"),Bank->Gt3Gearbox,true);
    CheckSample(TEXT("Gt3UpshiftBark"),Bank->Gt3UpshiftBark,false);
    CheckSample(TEXT("Gt3DownshiftBlip"),Bank->Gt3DownshiftBlip,false);
    CheckSample(TEXT("Gt3ExhaustPop"),Bank->Gt3ExhaustPop,false);

    CheckSample(TEXT("EvInverterLow"),Bank->EvInverterLow,true);
    CheckSample(TEXT("EvMotorHigh"),Bank->EvMotorHigh,true);
    CheckSample(TEXT("EvRegenWhine"),Bank->EvRegenWhine,true);
    CheckSample(TEXT("EvTorqueSurge"),Bank->EvTorqueSurge,true);

    CheckSample(TEXT("TrackTireRoll"),Bank->TrackTireRoll,true);
    CheckSample(TEXT("TrackTireScrub"),Bank->TrackTireScrub,true);
    CheckSample(TEXT("TrackTireSqueal"),Bank->TrackTireSqueal,true);
    CheckSample(TEXT("TrackKerbRumble"),Bank->TrackKerbRumble,true);
    CheckSample(TEXT("TrackGrassTurf"),Bank->TrackGrassTurf,true);
    CheckSample(TEXT("TrackGravelLoose"),Bank->TrackGravelLoose,true);
    CheckSample(TEXT("TrackAeroWind"),Bank->TrackAeroWind,true);
    CheckSample(TEXT("TrackBrakeBite"),Bank->TrackBrakeBite,true);

    // Compare Huracan GT3 V10 vs Xiaomi SU7 Ultra EV spectral profiles at 180 km/h full load.
    auto MeasureProfile=[](TourSound::FFrame Frame)
    {
        TourSound::FVoice V(48000);
        TourSound::FBand Low, High;
        Low.Tune(48000,220.f,1.0f);
        High.Tune(48000,1400.f,0.8f);
        float Buf[512*2];
        double SumSq=0., SumLo=0., SumHi=0.;
        float Peak=0.f;
        int32 Samples=0;
        for (int32 B=0; B<80; ++B)
        {
            V.Render(Frame,Buf,512);
            for (int32 I=0; I<512; ++I)
            {
                const float L=Buf[I*2], R=Buf[I*2+1];
                const float M=.5f*(L+R);
                const float Lo=Low.Tick(M), Hi=High.Tick(M);
                if (B>=40)
                {
                    Peak=FMath::Max(Peak,FMath::Max(FMath::Abs(L),FMath::Abs(R)));
                    SumSq+=double(L)*L+double(R)*R;
                    SumLo+=double(Lo)*Lo;
                    SumHi+=double(Hi)*Hi;
                    ++Samples;
                }
            }
        }
        struct FStats { double Rms, Lo, Hi; float Peak; };
        return FStats{FMath::Sqrt(SumSq/(2.*Samples)),FMath::Sqrt(SumLo/Samples),FMath::Sqrt(SumHi/Samples),Peak};
    };

    TourSound::FFrame Gt3Frame;
    Gt3Frame.Profile=TourSound::EVehicleProfile::GT3_V10;
    Gt3Frame.Engine=1; Gt3Frame.Wind=0; Gt3Frame.Tires=0;
    Gt3Frame.SpeedKph=180.f; Gt3Frame.Rpm=6800.f; Gt3Frame.Gear=4;
    Gt3Frame.Throttle=1.f; Gt3Frame.ForwardG=.85f; Gt3Frame.bPhysicsGearbox=true;

    TourSound::FFrame EvFrame;
    EvFrame.Profile=TourSound::EVehicleProfile::EV_SU7Ultra;
    EvFrame.Engine=1; EvFrame.Wind=0; EvFrame.Tires=0;
    EvFrame.SpeedKph=180.f; EvFrame.MotorRpm=14000.f; EvFrame.MotorLoad=.85f;
    EvFrame.Throttle=1.f; EvFrame.ForwardG=.95f;

    const auto Gt3=MeasureProfile(Gt3Frame);
    const auto Ev=MeasureProfile(EvFrame);
    TestTrue(TEXT("GT3 V10 is audible and stays under ceiling"),Gt3.Rms>.03 && Gt3.Peak<.48f);
    TestTrue(TEXT("SU7 Ultra EV is audible and stays under ceiling"),Ev.Rms>.02 && Ev.Peak<.48f);
    const double Gt3HiLo=Gt3.Hi/FMath::Max(Gt3.Lo,1e-9);
    const double EvHiLo=Ev.Hi/FMath::Max(Ev.Lo,1e-9);
    TestTrue(TEXT("GT3 V10 and SU7 Ultra EV have distinct spectral balance"),
        FMath::Abs(EvHiLo-Gt3HiLo)>.25);

    // SU7 Ultra regenerative braking produces distinct audible regen whine vs zero-load coast.
    TourSound::FFrame EvCoast=EvFrame;
    EvCoast.Throttle=0.f; EvCoast.MotorLoad=0.f; EvCoast.RegenLoad=0.f; EvCoast.ForwardG=0.f;
    TourSound::FFrame EvRegen=EvCoast;
    EvRegen.RegenLoad=.85f; EvRegen.ForwardG=-.55f;
    const auto CoastEv=MeasureProfile(EvCoast);
    const auto RegenEv=MeasureProfile(EvRegen);
    TestTrue(TEXT("SU7 Ultra regenerative braking increases EV powertrain presence"),RegenEv.Rms>CoastEv.Rms*1.15);

    // GT3 physics shift cut & downshift auto-blip stay finite and under ceiling.
    TourSound::FVoice ShiftVoice(48000);
    float ShiftBuf[512*2];
    float ShiftPeak=0.f;
    for (int32 B=0; B<30; ++B)
    {
        TourSound::FFrame F=Gt3Frame;
        if (B>=8 && B<=10) F.PhysicsShiftCut=.9f;
        if (B>=18 && B<=21) { F.Gear=3; F.Throttle=0.f; F.PhysicsBlip=.85f; }
        ShiftVoice.Render(F,ShiftBuf,512);
        for (float X : ShiftBuf) ShiftPeak=FMath::Max(ShiftPeak,FMath::Abs(X));
    }
    TestTrue(TEXT("GT3 physics upshift cut and downshift blip stay under ceiling"),ShiftPeak>.04f && ShiftPeak<.48f);

    // Owner grass feedback checks:
    // 1) Grass is completely silent at 0 km/h (strictly speed-gated).
    // 2) Rolling on grass is warm low-mid turf rumble (no harsh high-frequency hiss).
    // 3) Returning to asphalt cleanly fades out grass sound back to normal asphalt roll.
    TourSound::FFrame GrassStopped;
    GrassStopped.Engine=0; GrassStopped.Wind=0; GrassStopped.Tires=1; GrassStopped.SpeedKph=0.f;
    for (int32 I=0; I<4; ++I) GrassStopped.Road.AddWheel(1.f,.1f,0.f,300.f,0.f);
    const auto GrassZero=MeasureProfile(GrassStopped);
    TestTrue(TEXT("Grass sound drops to silence at 0 km/h"),GrassZero.Rms<1e-5 && GrassZero.Peak<1e-5f);

    TourSound::FFrame GrassRoll=GrassStopped;
    GrassRoll.SpeedKph=95.f;
    const auto GrassMoving=MeasureProfile(GrassRoll);
    TestTrue(TEXT("Grass rolling sound is audible and warm low-mid without bright hiss"),
        GrassMoving.Rms>.008 && GrassMoving.Lo>GrassMoving.Hi*4.0);

    // Verify clean fade-out when wheels return from grass to asphalt on the SAME voice.
    TourSound::FVoice ReturnVoice(48000);
    float RetBuf[512*2];
    for (int32 B=0; B<40; ++B) ReturnVoice.Render(GrassRoll,RetBuf,512);
    TourSound::FFrame AsphaltReturn;
    AsphaltReturn.Engine=0; AsphaltReturn.Wind=0; AsphaltReturn.Tires=1; AsphaltReturn.SpeedKph=95.f;
    for (int32 I=0; I<4; ++I) AsphaltReturn.Road.AddWheel(1.f,0.f,0.f,0.f,0.f);
    double SumAsphalt=0.;
    for (int32 B=0; B<60; ++B)
    {
        ReturnVoice.Render(AsphaltReturn,RetBuf,512);
        if (B>=30) for (float X : RetBuf) SumAsphalt+=double(X)*X;
    }
    const double AsphaltRms=FMath::Sqrt(SumAsphalt/(30.*1024.));
    const auto PureAsphalt=MeasureProfile(AsphaltReturn);
    TestTrue(TEXT("Grass sound cleanly fades out on asphalt return"),
        FMath::Abs(AsphaltRms-PureAsphalt.Rms)<.0025);

    AddInfo(FString::Printf(TEXT("Profiles: GT3 RMS=%.4f hi/lo=%.2f | EV RMS=%.4f hi/lo=%.2f | EV coast=%.4f regen=%.4f | GT3 shift peak=%.4f | Grass 0kph=%.6f 95kph=%.4f lo/hi=%.1f asphaltReturn=%.4f/%.4f"),
        Gt3.Rms,Gt3HiLo,Ev.Rms,EvHiLo,CoastEv.Rms,RegenEv.Rms,ShiftPeak,
        GrassZero.Rms,GrassMoving.Rms,GrassMoving.Lo/FMath::Max(GrassMoving.Hi,1e-9),AsphaltRms,PureAsphalt.Rms));
    return true;
}
#endif
