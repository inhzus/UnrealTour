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
    TestTrue(TEXT("Finite mix with clean anti-clipping headroom"),bFinite && Peak<.92f);
    TestTrue(TEXT("Smooth ceiling keeps anti-clipping headroom"),Peak<.90f);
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
    TestTrue(TEXT("Steady layered voice stays finite under ceiling"),HighRpm.bFinite && HighRpm.Peak<.90f);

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
    TestTrue(TEXT("Rev limiter pulses ignition cut and backfires"),LimitMax>.5f && LimitPeak<.90f);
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
    TestTrue(TEXT("GT3 V10 is audible and stays under ceiling"),Gt3.Rms>.08 && Gt3.Peak<.90f);
    TestTrue(TEXT("SU7 Ultra EV is audible and stays under ceiling"),Ev.Rms>.08 && Ev.Peak<.90f);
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
    TestTrue(TEXT("GT3 physics upshift cut and downshift blip stay under ceiling"),ShiftPeak>.08f && ShiftPeak<.90f);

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

    // Spectral regression gates (Step 5):
    // 1) Monotonic V10 5-band on-throttle and 3-band off-throttle spectral centroids (no 4400 RPM inversion).
    // 2) Screaming close-mic 1.5-6 kHz & 3-8 kHz energy at high RPM (sample + live FVoice WOT).
    // 3) Close-camera low reverb (dry Hood, minimal Close early reflection, ambient Far).
    // 4) SU7 Ultra EV loudness & crisp 2.5-7 kHz 800V SiC inverter metallic presence.
    struct FSpectrumMetrics
    {
        double CentroidHz=0.;
        double Frac1To3k=0.;
        double Frac3To8k=0.;
        double Frac15To6k=0.;
        double Frac25To7k=0.;
        double Rms=0.;
        float Peak=0.f;
        bool bFinite=true;
    };
    auto ComputeSpectrum=[](const float* Mono, int32 Count, int32 SampleRate)->FSpectrumMetrics
    {
        // Radix-2 Cooley-Tukey FFT on a 4096-sample Hann-windowed slice for fast, exact band energy.
        constexpr int32 N=4096;
        TArray<double> Re, Im;
        Re.SetNumZeroed(N);
        Im.SetNumZeroed(N);
        FSpectrumMetrics Out;
        double SumSq=0.;
        const int32 Start=FMath::Max(0,(Count-N)/2);
        const int32 Len=FMath::Min(N,Count);
        for (int32 I=0; I<Len; ++I)
        {
            const float X=Mono[Start+I];
            Out.bFinite &= FMath::IsFinite(X);
            Out.Peak=FMath::Max(Out.Peak,FMath::Abs(X));
            SumSq+=double(X)*X;
            const double W=0.5*(1.0-FMath::Cos(2.0*UE_DOUBLE_PI*double(I)/double(N-1)));
            Re[I]=double(X)*W;
        }
        Out.Rms=FMath::Sqrt(SumSq/double(FMath::Max(Len,1)));

        // Bit-reversal permutation
        for (int32 I=1, J=0; I<N; ++I)
        {
            int32 Bit=N>>1;
            for (; J&Bit; Bit>>=1) J^=Bit;
            J^=Bit;
            if (I<J) { Swap(Re[I],Re[J]); Swap(Im[I],Im[J]); }
        }
        for (int32 Step=2; Step<=N; Step<<=1)
        {
            const double Ang=-2.0*UE_DOUBLE_PI/double(Step);
            const double WLenR=FMath::Cos(Ang), WLenI=FMath::Sin(Ang);
            for (int32 I=0; I<N; I+=Step)
            {
                double WR=1.0, WI=0.0;
                const int32 Half=Step>>1;
                for (int32 J=0; J<Half; ++J)
                {
                    const double UR=Re[I+J], UI=Im[I+J];
                    const double VR=Re[I+J+Half]*WR-Im[I+J+Half]*WI;
                    const double VI=Re[I+J+Half]*WI+Im[I+J+Half]*WR;
                    Re[I+J]=UR+VR; Im[I+J]=UI+VI;
                    Re[I+J+Half]=UR-VR; Im[I+J+Half]=UI-VI;
                    const double NextWR=WR*WLenR-WI*WLenI;
                    WI=WR*WLenI+WI*WLenR;
                    WR=NextWR;
                }
            }
        }
        double Total=1e-18, NumCent=0., E13=0., E38=0., E156=0., E257=0.;
        const double BinHz=double(SampleRate)/double(N);
        for (int32 K=1; K<=N/2; ++K)
        {
            const double F=double(K)*BinHz;
            const double P=Re[K]*Re[K]+Im[K]*Im[K];
            Total+=P;
            NumCent+=F*P;
            if (F>=1000. && F<3000.) E13+=P;
            if (F>=3000. && F<8000.) E38+=P;
            if (F>=1500. && F<6000.) E156+=P;
            if (F>=2500. && F<7000.) E257+=P;
        }
        Out.CentroidHz=NumCent/Total;
        Out.Frac1To3k=E13/Total;
        Out.Frac3To8k=E38/Total;
        Out.Frac15To6k=E156/Total;
        Out.Frac25To7k=E257/Total;
        return Out;
    };
    auto SampleSpec=[&](const TourSound::FSample& S)->FSpectrumMetrics
    {
        TArray<float> Mono;
        Mono.SetNumUninitialized(S.NumFrames);
        for (int32 I=0; I<S.NumFrames; ++I) Mono[I]=.5f*(S.Left[I]+S.Right[I]);
        return ComputeSpectrum(Mono.GetData(),Mono.Num(),S.SampleRate);
    };
    auto VoiceSpec=[&](TourSound::FFrame Frame)->FSpectrumMetrics
    {
        TourSound::FVoice V(48000);
        constexpr int32 Blocks=60;
        constexpr int32 Blk=512;
        float Buf[Blk*2];
        TArray<float> Mono;
        Mono.Reserve((Blocks/2)*Blk);
        float Peak=0.f;
        bool bFinite=true;
        double SumSq=0.;
        int32 Samples=0;
        for (int32 B=0; B<Blocks; ++B)
        {
            V.Render(Frame,Buf,Blk);
            for (int32 I=0; I<Blk; ++I)
            {
                const float L=Buf[I*2], R=Buf[I*2+1];
                bFinite &= FMath::IsFinite(L) && FMath::IsFinite(R);
                Peak=FMath::Max(Peak,FMath::Max(FMath::Abs(L),FMath::Abs(R)));
                if (B>=Blocks/2)
                {
                    Mono.Add(.5f*(L+R));
                    SumSq+=double(L)*L+double(R)*R;
                    ++Samples;
                }
            }
        }
        FSpectrumMetrics M=ComputeSpectrum(Mono.GetData(),Mono.Num(),48000);
        M.Rms=FMath::Sqrt(SumSq/(2.*FMath::Max(Samples,1)));
        M.Peak=Peak;
        M.bFinite=bFinite && M.bFinite;
        return M;
    };

    FSpectrumMetrics OnSpec[TourSound::FSampleBank::Gt3OnCount];
    for (int32 I=0; I<TourSound::FSampleBank::Gt3OnCount; ++I) OnSpec[I]=SampleSpec(Bank->Gt3On[I]);
    for (int32 I=1; I<TourSound::FSampleBank::Gt3OnCount; ++I)
    {
        TestTrue(FString::Printf(TEXT("GT3 V10 on-throttle centroid climbs monotonically [%d]=%.1fHz > [%d]=%.1fHz"),
            I,OnSpec[I].CentroidHz,I-1,OnSpec[I-1].CentroidHz),
            OnSpec[I].CentroidHz>OnSpec[I-1].CentroidHz*1.15);
    }
    TestTrue(TEXT("GT3 V10 7800 RPM sample has strong screaming 1.5-6 kHz and 3-8 kHz energy"),
        OnSpec[4].CentroidHz>1400. && OnSpec[4].Frac15To6k>.25 && OnSpec[4].Frac3To8k>.10);

    FSpectrumMetrics OffSpec[TourSound::FSampleBank::Gt3OffCount];
    for (int32 I=0; I<TourSound::FSampleBank::Gt3OffCount; ++I) OffSpec[I]=SampleSpec(Bank->Gt3Off[I]);
    TestTrue(TEXT("GT3 V10 off-throttle centroids climb monotonically"),
        OffSpec[1].CentroidHz>OffSpec[0].CentroidHz*1.2 && OffSpec[2].CentroidHz>OffSpec[1].CentroidHz*1.2);

    // Live FVoice WOT checks at 8200 RPM (GT3) and 250 km/h (SU7 Ultra EV).
    TourSound::FFrame Gt3Wot=Gt3Frame;
    Gt3Wot.Rpm=8200.f; Gt3Wot.SpeedKph=240.f; Gt3Wot.Gear=5; Gt3Wot.Throttle=1.f;
    const FSpectrumMetrics Gt3WotSpec=VoiceSpec(Gt3Wot);
    TestTrue(TEXT("GT3 8200 RPM WOT lands in racing-sim loudness band with screaming 1.5-6 kHz presence and zero clipping"),
        Gt3WotSpec.bFinite && Gt3WotSpec.Peak<.90f && Gt3WotSpec.Rms>.17 && Gt3WotSpec.Rms<.27 &&
        Gt3WotSpec.Frac15To6k>.25 && Gt3WotSpec.Frac3To8k>.10);

    TourSound::FFrame EvWot=EvFrame;
    EvWot.SpeedKph=250.f; EvWot.MotorRpm=19400.f; EvWot.MotorLoad=.92f;
    const FSpectrumMetrics EvWotSpec=VoiceSpec(EvWot);
    const FSpectrumMetrics EvHiSampleSpec=SampleSpec(Bank->EvMotorHigh);
    TestTrue(TEXT("SU7 Ultra EV WOT matches loudness target with crisp 2.5-7 kHz SiC presence and zero clipping"),
        EvWotSpec.bFinite && EvWotSpec.Peak<.90f && EvWotSpec.Rms>.14 && EvWotSpec.Rms<.26 &&
        EvHiSampleSpec.Frac25To7k>.10 && EvWotSpec.Frac25To7k>.18);

    // Close-view low reverb regression gate:
    // Verify exact Reflect wet mix per camera (Hood=0.0, Close=0.06..0.10, Far>=0.35) AND measure
    // early-reflection tail retention during block 1 (10.7..21.3 ms) right after a physics shift cut.
    auto MeasureCameraReverb=[&](float Hood, float Far, float& OutWet)->double
    {
        TourSound::FVoice V(48000);
        TourSound::FFrame F=Gt3Wot;
        F.Gear=0; F.SpeedKph=0.f; F.Rpm=7200.f; F.Throttle=0.f; F.Engine=.25f;
        F.Hood=Hood; F.Far=Far; F.PhysicsShiftCut=0.f; F.bPhysicsLimiter=false;
        float Buf[512*2];
        double PreSq=0., TailSq=0.;
        int32 PreN=0, TailN=0;
        for (int32 B=0; B<60; ++B)
        {
            V.Render(F,Buf,512);
            if (B>=45) for (float X : Buf) { PreSq+=double(X)*X; ++PreN; }
        }
        OutWet=V.GetReflectWet();
        // Cut dry V10 via physics shift cut; measure block 1 (10.7..21.3 ms) while all Reflect taps still hold pre-cut audio.
        F.PhysicsShiftCut=1.f;
        for (int32 B=0; B<2; ++B)
        {
            V.Render(F,Buf,512);
            if (B==1) for (float X : Buf) { TailSq+=double(X)*X; ++TailN; }
        }
        return FMath::Sqrt(TailSq/double(TailN))/FMath::Max(FMath::Sqrt(PreSq/double(PreN)),1e-9);
    };
    float HoodWet=0.f, CloseWet=0.f, FarWet=0.f;
    const double HoodTail=MeasureCameraReverb(1.f,0.f,HoodWet);
    const double CloseTail=MeasureCameraReverb(0.f,0.f,CloseWet);
    const double FarTail=MeasureCameraReverb(0.f,1.f,FarWet);
    TestTrue(TEXT("Close and Hood views stay dry while Far retains ambient reflection"),
        HoodWet<.001f && CloseWet>=.05f && CloseWet<=.11f && FarWet>=.35f &&
        CloseTail<FarTail && FMath::Abs(CloseTail-HoodTail)<.015);

    // Hood perspective preserves close intake/mechanical high-frequency presence (never muffled).
    TourSound::FFrame Gt3Hood=Gt3Wot;
    Gt3Hood.Hood=1.f;
    const FSpectrumMetrics Gt3HoodSpec=VoiceSpec(Gt3Hood);
    TestTrue(TEXT("Hood view maintains crisp close intake/mechanical presence"),
        Gt3HoodSpec.CentroidHz>=Gt3WotSpec.CentroidHz*.98 && Gt3HoodSpec.Frac15To6k>=Gt3WotSpec.Frac15To6k*.98);

    AddInfo(FString::Printf(TEXT("Profiles: GT3 RMS=%.4f hi/lo=%.2f | EV RMS=%.4f hi/lo=%.2f | EV coast=%.4f regen=%.4f | GT3 shift peak=%.4f | Grass 0kph=%.6f 95kph=%.4f lo/hi=%.1f asphaltReturn=%.4f/%.4f"),
        Gt3.Rms,Gt3HiLo,Ev.Rms,EvHiLo,CoastEv.Rms,RegenEv.Rms,ShiftPeak,
        GrassZero.Rms,GrassMoving.Rms,GrassMoving.Lo/FMath::Max(GrassMoving.Hi,1e-9),AsphaltRms,PureAsphalt.Rms));
    AddInfo(FString::Printf(TEXT("Spectral gates: OnCent=%.0f/%.0f/%.0f/%.0f/%.0f Hz | GT3 8.2k WOT rms=%.4f cent=%.0fHz 1-3k=%.1f%% 3-8k=%.1f%% 1.5-6k=%.1f%% pk=%.4f | EV WOT rms=%.4f 2.5-7k=%.1f%% | CutTail Hood=%.3f Close=%.3f Far=%.3f"),
        OnSpec[0].CentroidHz,OnSpec[1].CentroidHz,OnSpec[2].CentroidHz,OnSpec[3].CentroidHz,OnSpec[4].CentroidHz,
        Gt3WotSpec.Rms,Gt3WotSpec.CentroidHz,Gt3WotSpec.Frac1To3k*100.,Gt3WotSpec.Frac3To8k*100.,Gt3WotSpec.Frac15To6k*100.,Gt3WotSpec.Peak,
        EvWotSpec.Rms,EvWotSpec.Frac25To7k*100.,HoodTail,CloseTail,FarTail));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSpatialRivalsAndImpactsTest,"UnrealTour.Audio.SpatialRivalsAndImpacts",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourSpatialRivalsAndImpactsTest::RunTest(const FString&)
{
    constexpr int32 Rate=48000;
    constexpr int32 Blk=512;

    auto ComputeCentroidHz=[](const TArray<float>& Mono)->double
    {
        constexpr int32 N=4096;
        TArray<double> Re, Im;
        Re.SetNumZeroed(N);
        Im.SetNumZeroed(N);
        const int32 Start=FMath::Max(0,(Mono.Num()-N)/2);
        const int32 Len=FMath::Min(N,Mono.Num());
        for (int32 I=0; I<Len; ++I)
        {
            const double W=0.5*(1.0-FMath::Cos(2.0*UE_DOUBLE_PI*double(I)/double(N-1)));
            Re[I]=double(Mono[Start+I])*W;
        }
        for (int32 I=1, J=0; I<N; ++I)
        {
            int32 Bit=N>>1;
            for (; J&Bit; Bit>>=1) J^=Bit;
            J^=Bit;
            if (I<J) { Swap(Re[I],Re[J]); Swap(Im[I],Im[J]); }
        }
        for (int32 Step=2; Step<=N; Step<<=1)
        {
            const double Ang=-2.0*UE_DOUBLE_PI/double(Step);
            const double WLenR=FMath::Cos(Ang), WLenI=FMath::Sin(Ang);
            for (int32 I=0; I<N; I+=Step)
            {
                double WR=1.0, WI=0.0;
                const int32 Half=Step>>1;
                for (int32 J=0; J<Half; ++J)
                {
                    const double UR=Re[I+J], UI=Im[I+J];
                    const double VR=Re[I+J+Half]*WR-Im[I+J+Half]*WI;
                    const double VI=Re[I+J+Half]*WI+Im[I+J+Half]*WR;
                    Re[I+J]=UR+VR; Im[I+J]=UI+VI;
                    Re[I+J+Half]=UR-VR; Im[I+J+Half]=UI-VI;
                    const double NextWR=WR*WLenR-WI*WLenI;
                    WI=WR*WLenI+WI*WLenR;
                    WR=NextWR;
                }
            }
        }
        double Total=1e-18, NumCent=0.;
        const double BinHz=double(Rate)/double(N);
        for (int32 K=1; K<=N/2; ++K)
        {
            const double P=Re[K]*Re[K]+Im[K]*Im[K];
            Total+=P;
            NumCent+=double(K)*BinHz*P;
        }
        return NumCent/Total;
    };

    struct FSpatialMetrics
    {
        double RmsL=0., RmsR=0., Rms=0., CentroidHz=0.;
        float Peak=0.f;
        bool bFinite=true;
    };

    // Helper: quiet EV primary at standstill so rival / impact energy is measured cleanly.
    auto MakeQuietHostFrame=[]()
    {
        TourSound::FFrame F;
        F.Profile=TourSound::EVehicleProfile::EV_SU7Ultra;
        F.SpeedKph=0.f; F.MotorRpm=0.f; F.MotorLoad=0.f; F.Throttle=0.f;
        F.Master=1.f; F.Engine=1.f; F.Wind=0.f; F.Tires=1.f;
        F.Rivals=0.85f; F.Impacts=0.95f;
        return F;
    };

    auto MakeGt3Rival=[](int32 CarIdx, float DistM, float Pan, float ExhaustDot, float RadialVelMps, float Rpm=6800.f)
    {
        TourSound::FRivalFrame R;
        R.CarIndex=CarIdx;
        R.Profile=TourSound::EVehicleProfile::GT3_V10;
        R.DistanceM=DistM;
        R.Pan=Pan;
        R.FrontDot=.5f;
        R.ExhaustDot=ExhaustDot;
        R.RadialVelMps=RadialVelMps;
        R.SpeedKph=210.f;
        R.Rpm=Rpm;
        R.Throttle=1.f;
        R.Gear=4;
        R.bPhysicsGearbox=true;
        return R;
    };

    auto MeasureFrame=[&](const TourSound::FFrame& Frame, int32 Blocks=40, int32 SkipBlocks=16)->FSpatialMetrics
    {
        TourSound::FVoice V(Rate);
        float Buf[Blk*2];
        FSpatialMetrics M;
        TArray<float> Mono;
        Mono.Reserve((Blocks-SkipBlocks)*Blk);
        double SumL=0., SumR=0.;
        int32 Samples=0;
        for (int32 B=0; B<Blocks; ++B)
        {
            V.Render(Frame,Buf,Blk);
            for (int32 I=0; I<Blk; ++I)
            {
                const float L=Buf[I*2], R=Buf[I*2+1];
                M.bFinite &= FMath::IsFinite(L) && FMath::IsFinite(R);
                M.Peak=FMath::Max(M.Peak,FMath::Max(FMath::Abs(L),FMath::Abs(R)));
                if (B>=SkipBlocks)
                {
                    SumL+=double(L)*L;
                    SumR+=double(R)*R;
                    Mono.Add(.5f*(L+R));
                    ++Samples;
                }
            }
        }
        M.RmsL=FMath::Sqrt(SumL/double(FMath::Max(Samples,1)));
        M.RmsR=FMath::Sqrt(SumR/double(FMath::Max(Samples,1)));
        M.Rms=FMath::Sqrt((SumL+SumR)/(2.*double(FMath::Max(Samples,1))));
        M.CentroidHz=ComputeCentroidHz(Mono);
        return M;
    };

    // 1) 3D Stereo Panning (Left vs Right energy separation).
    TourSound::FFrame LeftFrame=MakeQuietHostFrame();
    LeftFrame.NumRivals=1;
    LeftFrame.RivalSlots[0]=MakeGt3Rival(1,8.f,-.95f,.5f,0.f);
    const FSpatialMetrics LeftM=MeasureFrame(LeftFrame);

    TourSound::FFrame RightFrame=MakeQuietHostFrame();
    RightFrame.NumRivals=1;
    RightFrame.RivalSlots[0]=MakeGt3Rival(1,8.f,+.95f,.5f,0.f);
    const FSpatialMetrics RightM=MeasureFrame(RightFrame);

    TestTrue(TEXT("Left-panned rival concentrates energy in left channel"),
        LeftM.bFinite && LeftM.RmsL>LeftM.RmsR*2.5 && LeftM.RmsL>.04);
    TestTrue(TEXT("Right-panned rival concentrates energy in right channel"),
        RightM.bFinite && RightM.RmsR>RightM.RmsL*2.5 && RightM.RmsR>.04);

    // 2) Physical 1/r Distance Attenuation + Air-Absorption HF LPF + Cull Floor.
    TourSound::FFrame NearF=MakeQuietHostFrame();
    NearF.NumRivals=1; NearF.RivalSlots[0]=MakeGt3Rival(1,6.f,0.f,.5f,0.f);
    TourSound::FFrame MidF=NearF;  MidF.RivalSlots[0].DistanceM=25.f;
    TourSound::FFrame FarF=NearF;  FarF.RivalSlots[0].DistanceM=75.f;
    TourSound::FFrame CullF=NearF; CullF.RivalSlots[0].DistanceM=160.f;

    const FSpatialMetrics BaseQuietM=MeasureFrame(MakeQuietHostFrame());
    const FSpatialMetrics NearM=MeasureFrame(NearF);
    const FSpatialMetrics MidM=MeasureFrame(MidF);
    const FSpatialMetrics FarM=MeasureFrame(FarF);
    const FSpatialMetrics CullM=MeasureFrame(CullF);

    TestTrue(TEXT("1/r distance attenuation rolls off monotonically from 6m -> 25m -> 75m"),
        NearM.Rms>MidM.Rms*2.0 && MidM.Rms>FarM.Rms*1.8 && FarM.Rms>BaseQuietM.Rms+.002);
    TestTrue(TEXT("High-frequency air-absorption LPF darkens distant rival vs close rival"),
        NearM.CentroidHz>FarM.CentroidHz*1.15);
    TestTrue(TEXT("Rivals beyond 145 m cull cleanly to silence"),FMath::Abs(CullM.Rms-BaseQuietM.Rms)<1e-4);

    // 3) Rear exhaust directivity lobe (behind tailpipes louder than facing nose).
    TourSound::FFrame BehindExh=NearF; BehindExh.RivalSlots[0].DistanceM=10.f; BehindExh.RivalSlots[0].ExhaustDot=1.f;
    TourSound::FFrame FrontNose=BehindExh; FrontNose.RivalSlots[0].ExhaustDot=-1.f;
    const FSpatialMetrics ExhM=MeasureFrame(BehindExh);
    const FSpatialMetrics NoseM=MeasureFrame(FrontNose);
    TestTrue(TEXT("Rival exhaust rear lobe is louder than front grille approach"),
        ExhM.Rms>NoseM.Rms*1.25);

    // 4) Doppler shift polarity: approaching > static > receding spectral pitch.
    TourSound::FFrame DopApp=NearF; DopApp.RivalSlots[0]=MakeGt3Rival(1,12.f,0.f,.5f,+55.f,5200.f);
    TourSound::FFrame DopMid=NearF; DopMid.RivalSlots[0]=MakeGt3Rival(1,12.f,0.f,.5f,0.f,5200.f);
    TourSound::FFrame DopRec=NearF; DopRec.RivalSlots[0]=MakeGt3Rival(1,12.f,0.f,.5f,-55.f,5200.f);
    const FSpatialMetrics AppM=MeasureFrame(DopApp);
    const FSpatialMetrics StaM=MeasureFrame(DopMid);
    const FSpatialMetrics RecM=MeasureFrame(DopRec);
    TestTrue(TEXT("Doppler raises pitch on approach and lowers pitch while receding"),
        AppM.CentroidHz>StaM.CentroidHz*1.08 && StaM.CentroidHz>RecM.CentroidHz*1.08);

    // 5) Per-car detuning prevents phase cancellation across identical GT3 V10s.
    bool bDistinctDetunes=true;
    for (int32 A=1; A<=4; ++A)
    {
        const float DA=TourSound::FVoice::DetuneForCar(A);
        bDistinctDetunes &= (DA>=.96f && DA<=1.04f);
        for (int32 B=A+1; B<=4; ++B)
            bDistinctDetunes &= FMath::Abs(DA-TourSound::FVoice::DetuneForCar(B))>.005f;
    }
    TestTrue(TEXT("Per-car detune ratios are distinct and realistic"),bDistinctDetunes);

    TourSound::FFrame TwoIdentical=NearF;
    TwoIdentical.NumRivals=2;
    TwoIdentical.RivalSlots[0]=MakeGt3Rival(1,10.f,0.f,.5f,0.f,6800.f);
    TwoIdentical.RivalSlots[1]=MakeGt3Rival(2,10.f,0.f,.5f,0.f,6800.f);
    TourSound::FFrame OneIdentical=NearF;
    OneIdentical.NumRivals=1;
    OneIdentical.RivalSlots[0]=MakeGt3Rival(1,10.f,0.f,.5f,0.f,6800.f);
    const FSpatialMetrics OneM=MeasureFrame(OneIdentical);
    const FSpatialMetrics TwoM=MeasureFrame(TwoIdentical);
    TestTrue(TEXT("Two identical GT3 V10 rivals sum incoherently without phase cancellation"),
        TwoM.Rms>OneM.Rms*1.15 && TwoM.Peak<.90f);

    // 6) Rival tire squeal & kerb rumble spatialized cleanly.
    TourSound::FFrame RivalTireF=MakeQuietHostFrame();
    RivalTireF.Engine=0.f; RivalTireF.Tires=1.f;
    RivalTireF.NumRivals=1;
    RivalTireF.RivalSlots[0]=MakeGt3Rival(3,8.f,.9f,0.f,0.f,5500.f);
    RivalTireF.RivalSlots[0].TireScrub=.85f;
    RivalTireF.RivalSlots[0].Kerb=.90f;
    const FSpatialMetrics RivalTireM=MeasureFrame(RivalTireF);
    TestTrue(TEXT("Rival tire squeal and kerb rumble render audibly on right channel"),
        RivalTireM.bFinite && RivalTireM.RmsR>.008 && RivalTireM.RmsR>RivalTireM.RmsL*2.0);

    // 7) Focus switch (SetFocusCar) & rival pool voice stealing: zero clicks, zero NaNs, zero pitch swoop.
    {
        TourSound::FVoice SwitchVoice(Rate);
        TourSound::FFrame F;
        F.Profile=TourSound::EVehicleProfile::GT3_V10;
        F.Engine=1.f; F.Tires=1.f; F.Wind=1.f; F.Master=1.f; F.Rivals=.8f;
        F.SpeedKph=95.f; F.Rpm=2800.f; F.Gear=2; F.Throttle=.4f; F.bPhysicsGearbox=true;
        F.NumRivals=4;
        for (int32 I=0; I<4; ++I)
            F.RivalSlots[I]=MakeGt3Rival(I+1,10.f+5.f*I,I%2 ? .6f : -.6f,.4f,12.f,7000.f);
        float Buf[Blk*2];
        for (int32 B=0; B<20; ++B) SwitchVoice.Render(F,Buf,Blk);
        TestEqual(TEXT("All 4 rival voice slots active prior to switch"),SwitchVoice.GetActiveRivalCount(),4);

        // Simulate SetFocusCar to a fast car at 7200 RPM, Gear 5, plus rival pool swap (Car 4 out, Car 5 in).
        F.ResetId=1;
        F.Rpm=7200.f; F.SpeedKph=235.f; F.Gear=5; F.Throttle=1.f;
        F.RivalSlots[3]=MakeGt3Rival(5,9.f,-.7f,.8f,-18.f,7400.f);
        bool bSwitchFinite=true;
        float SwitchPeak=0.f, MaxStep=0.f;
        float PrevL=Buf[(Blk-1)*2], PrevR=Buf[(Blk-1)*2+1];
        float RpmRightAfterReset=0.f;
        for (int32 B=0; B<16; ++B)
        {
            SwitchVoice.Render(F,Buf,Blk);
            if (B==1) RpmRightAfterReset=SwitchVoice.GetRpm();
            for (int32 I=0; I<Blk; ++I)
            {
                const float L=Buf[I*2], R=Buf[I*2+1];
                bSwitchFinite &= FMath::IsFinite(L) && FMath::IsFinite(R);
                SwitchPeak=FMath::Max(SwitchPeak,FMath::Max(FMath::Abs(L),FMath::Abs(R)));
                MaxStep=FMath::Max(MaxStep,FMath::Max(FMath::Abs(L-PrevL),FMath::Abs(R-PrevR)));
                PrevL=L; PrevR=R;
            }
        }
        TestTrue(TEXT("Focus switch is finite, click-free, and snaps directly to target RPM without idle swoop"),
            bSwitchFinite && SwitchPeak<.90f && MaxStep<.35f &&
            FMath::Abs(RpmRightAfterReset-7200.f)<150.f && SwitchVoice.GetGear()==5);
    }

    // 8) Collision impact audio: impulse scaling, material contrast, spatial pan, dedup, and NaN resilience.
    auto MeasureImpact=[&](TourSound::EImpactMaterial Mat, float Intensity, float Pan, float DistM, float Scrape)
    {
        TourSound::FVoice V(Rate);
        TourSound::FFrame F=MakeQuietHostFrame();
        F.Engine=0.f; F.Tires=0.f; F.Wind=0.f; F.Rivals=0.f; F.Impacts=1.f;
        float Buf[Blk*2];
        // Prime Master to 1.0 before triggering impact.
        for (int32 B=0; B<20; ++B) V.Render(F,Buf,Blk);

        F.NumImpacts=1;
        F.ImpactEvents[0]={1u, Mat, Intensity, Pan, DistM, Scrape};
        FSpatialMetrics M;
        TArray<float> Mono;
        Mono.Reserve(24*Blk);
        double SumL=0., SumR=0.;
        int32 Samples=0;
        for (int32 B=0; B<24; ++B)
        {
            V.Render(F,Buf,Blk);
            for (int32 I=0; I<Blk; ++I)
            {
                const float L=Buf[I*2], R=Buf[I*2+1];
                M.bFinite &= FMath::IsFinite(L) && FMath::IsFinite(R);
                M.Peak=FMath::Max(M.Peak,FMath::Max(FMath::Abs(L),FMath::Abs(R)));
                SumL+=double(L)*L;
                SumR+=double(R)*R;
                Mono.Add(.5f*(L+R));
                ++Samples;
            }
        }
        M.RmsL=FMath::Sqrt(SumL/double(Samples));
        M.RmsR=FMath::Sqrt(SumR/double(Samples));
        M.Rms=FMath::Sqrt((SumL+SumR)/(2.*double(Samples)));
        M.CentroidHz=ComputeCentroidHz(Mono);
        // After 50 blocks (~533 ms) with the same EventId repeated, impact must have decayed (no machine-gun retrigger!).
        double TailSq=0.;
        for (int32 B=0; B<30; ++B)
        {
            V.Render(F,Buf,Blk);
            if (B>=24) for (float X : Buf) TailSq+=double(X)*X;
        }
        TestTrue(TEXT("Repeated EventId does not retrigger impact voice"),FMath::Sqrt(TailSq/(6.*Blk*2))<.0005);
        return M;
    };

    const FSpatialMetrics SoftCar=MeasureImpact(TourSound::EImpactMaterial::CarToCar,.22f,0.f,4.f,.1f);
    const FSpatialMetrics HardCar=MeasureImpact(TourSound::EImpactMaterial::CarToCar,.95f,0.f,4.f,.7f);
    const FSpatialMetrics TyreHit=MeasureImpact(TourSound::EImpactMaterial::TyreBarrier,.85f,0.f,4.f,.1f);
    const FSpatialMetrics WallHit=MeasureImpact(TourSound::EImpactMaterial::HardBarrier,.85f,0.f,4.f,.6f);
    const FSpatialMetrics LeftHit=MeasureImpact(TourSound::EImpactMaterial::CarToCar,.80f,-.9f,5.f,.3f);
    const FSpatialMetrics RightHit=MeasureImpact(TourSound::EImpactMaterial::CarToCar,.80f,+.9f,5.f,.3f);

    TestTrue(TEXT("Collision impact scales cleanly with velocity/impulse intensity"),
        HardCar.bFinite && SoftCar.bFinite && HardCar.Rms>SoftCar.Rms*1.6 && HardCar.Peak<.90f);
    TestTrue(TEXT("Hard metallic barrier impact is spectrally brighter than soft rubber tyre wall"),
        WallHit.bFinite && TyreHit.bFinite && WallHit.CentroidHz>TyreHit.CentroidHz*1.5 && TyreHit.Rms>.03);
    TestTrue(TEXT("Collision impact audio pans accurately to left and right impact side"),
        LeftHit.RmsL>LeftHit.RmsR*2.0 && RightHit.RmsR>RightHit.RmsL*2.0);

    // NaN / Inf guard check on rival and impact inputs.
    {
        TourSound::FVoice GuardVoice(Rate);
        TourSound::FFrame Bad;
        Bad.Rpm=NAN; Bad.SpeedKph=INFINITY; Bad.Throttle=NAN;
        Bad.NumRivals=1;
        Bad.RivalSlots[0].CarIndex=2;
        Bad.RivalSlots[0].DistanceM=NAN;
        Bad.RivalSlots[0].Pan=INFINITY;
        Bad.RivalSlots[0].RadialVelMps=NAN;
        Bad.NumImpacts=1;
        Bad.ImpactEvents[0]={99u, TourSound::EImpactMaterial::HardBarrier, NAN, INFINITY, NAN, NAN};
        float Buf[Blk*2];
        bool bGuardFinite=true;
        for (int32 B=0; B<6; ++B)
        {
            GuardVoice.Render(Bad,Buf,Blk);
            for (float X : Buf) bGuardFinite &= FMath::IsFinite(X);
        }
        TestTrue(TEXT("Non-finite rival and impact telemetry never produce NaN audio"),bGuardFinite);
    }

    // 9) Full-load 512-frame DSP benchmark: Player GT3 WOT + Tires + Wind + 4 Active Rivals + Impact (< 0.5 ms!).
    {
        TourSound::FVoice BenchVoice(Rate);
        TourSound::FFrame Bench;
        Bench.Profile=TourSound::EVehicleProfile::GT3_V10;
        Bench.Master=1.f; Bench.Engine=1.f; Bench.Wind=1.f; Bench.Tires=1.f;
        Bench.Rivals=.78f; Bench.Impacts=.90f;
        Bench.SpeedKph=248.f; Bench.Rpm=8000.f; Bench.Gear=5; Bench.Throttle=1.f; Bench.ForwardG=.75f;
        Bench.bPhysicsGearbox=true;
        for (int32 W=0; W<4; ++W) Bench.Road.AddWheel(1.f,.09f,0.f,0.f,.5f,.05f);
        Bench.NumRivals=4;
        Bench.RivalSlots[0]=MakeGt3Rival(1,6.f,-.85f,.9f,+22.f,7600.f);
        Bench.RivalSlots[0].TireScrub=.75f; Bench.RivalSlots[0].Kerb=.6f;
        Bench.RivalSlots[1]=MakeGt3Rival(2,12.f,+.75f,.6f,-18.f,7100.f);
        Bench.RivalSlots[1].TireScrub=.55f;
        Bench.RivalSlots[2]=MakeGt3Rival(3,22.f,-.40f,-.5f,+35.f,6500.f);
        Bench.RivalSlots[3]=MakeGt3Rival(4,16.f,+.35f,.2f,+10.f,5500.f);
        Bench.RivalSlots[3].Profile=TourSound::EVehicleProfile::EV_SU7Ultra;
        Bench.RivalSlots[3].MotorRpm=19500.f; Bench.RivalSlots[3].MotorLoad=.90f; Bench.RivalSlots[3].SpeedKph=252.f;

        float Buf[Blk*2];
        // Warmup 20 blocks so all 4 rivals are fully active.
        for (int32 B=0; B<20; ++B) BenchVoice.Render(Bench,Buf,Blk);

        constexpr int32 BenchBlocks=400;
        double TotalSec=0.;
        float BenchPeak=0.f;
        bool bBenchFinite=true;
        uint32 NextEvId=1;
        for (int32 B=0; B<BenchBlocks; ++B)
        {
            // Periodically fire spatialized impacts during the benchmark so impact DSP is exercised too.
            if (B%40==0)
            {
                Bench.NumImpacts=1;
                Bench.ImpactEvents[0]={NextEvId++, TourSound::EImpactMaterial::CarToCar, .75f, (B%80==0)?-.7f:.7f, 5.f, .5f};
            }
            const double Start=FPlatformTime::Seconds();
            BenchVoice.Render(Bench,Buf,Blk);
            TotalSec+=FPlatformTime::Seconds()-Start;
            for (float X : Buf)
            {
                bBenchFinite &= FMath::IsFinite(X);
                BenchPeak=FMath::Max(BenchPeak,FMath::Abs(X));
            }
        }
        const double MeanMs=TotalSec*1000./double(BenchBlocks);
        TestTrue(TEXT("Player + 4 active spatial rivals + impacts stay finite and under headroom ceiling"),
            bBenchFinite && BenchPeak<.90f);
        TestTrue(FString::Printf(TEXT("Multi-car DSP (1 player + 4 rivals + impact) stays under 0.5 ms/512 frames (%.3f ms)"),MeanMs),
            MeanMs<.5);
        AddInfo(FString::Printf(TEXT("Spatial Rivals: Pan L(%.4f/%.4f) R(%.4f/%.4f) | Dist 6/25/75m=%.4f/%.4f/%.4f Cent 6/75m=%.0f/%.0fHz | Exh/Nose=%.4f/%.4f | Doppler App/Sta/Rec=%.0f/%.0f/%.0fHz | Impacts CarSoft/Hard=%.4f/%.4f Tyre/WallCent=%.0f/%.0fHz | MultiCar 1+4+Impact mean %.3f ms/512 frames peak %.4f"),
            LeftM.RmsL,LeftM.RmsR,RightM.RmsL,RightM.RmsR,
            NearM.Rms,MidM.Rms,FarM.Rms,NearM.CentroidHz,FarM.CentroidHz,
            ExhM.Rms,NoseM.Rms,AppM.CentroidHz,StaM.CentroidHz,RecM.CentroidHz,
            SoftCar.Rms,HardCar.Rms,TyreHit.CentroidHz,WallHit.CentroidHz,
            MeanMs,BenchPeak));
    }

    return true;
}
#endif
