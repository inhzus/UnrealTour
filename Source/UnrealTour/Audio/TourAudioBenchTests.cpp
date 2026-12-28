#include "TourSound.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "../TourDisplay.h"
#include "HAL/FileManager.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

// Deterministic offline renders of the production voice. This exercises the
// exact DSP used by UTourAudioComponent without the device or mixer, and
// writes 48 kHz stereo 16-bit WAVs for audition and spectral analysis.
namespace TourAudioBench
{
void WriteWav(const FString& Path, const TArray<int16>& Samples, int32 Rate)
{
    TArray<uint8> Bytes;
    const int32 DataBytes=Samples.Num()*2;
    Bytes.SetNumUninitialized(44+DataBytes);
    auto Put16=[&](int32 At, uint16 Value) { Bytes[At]=uint8(Value); Bytes[At+1]=uint8(Value>>8); };
    auto Put32=[&](int32 At, uint32 Value)
    {
        Bytes[At]=uint8(Value); Bytes[At+1]=uint8(Value>>8);
        Bytes[At+2]=uint8(Value>>16); Bytes[At+3]=uint8(Value>>24);
    };
    Put32(0,0x46464952u); // RIFF
    Put32(4,uint32(36+DataBytes));
    Put32(8,0x45564157u); // WAVE
    Put32(12,0x20746d66u); // fmt
    Put32(16,16);
    Put16(20,1); // PCM
    Put16(22,2); // stereo
    Put32(24,uint32(Rate));
    Put32(28,uint32(Rate*4));
    Put16(32,4);
    Put16(34,16);
    Put32(36,0x61746164u); // data
    Put32(40,uint32(DataBytes));
    for (int32 I=0; I<Samples.Num(); ++I)
    {
        const uint16 V=uint16(Samples[I]);
        Bytes[44+I*2]=uint8(V);
        Bytes[45+I*2]=uint8(V>>8);
    }
    IFileManager::Get().MakeDirectory(*FPaths::GetPath(Path),true);
    FFileHelper::SaveArrayToFile(Bytes,*Path);
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudioBenchTest,"UnrealTour.Audio.Bench",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourAudioBenchTest::RunTest(const FString&)
{
    constexpr int32 Rate=48000;
    constexpr int32 Block=512;
    const FString Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("AudioEvidence"),TEXT("Latest"));
    IFileManager::Get().MakeDirectory(*Dir,true);

    struct FResult { float Peak=0; double Rms=0; double Dc=0; int32 Frames=0; };
    auto Render=[&](const TCHAR* Name, double Seconds, TFunctionRef<void(TourSound::FFrame&, double)> Script)->FResult
    {
        TourSound::FVoice Voice(Rate);
        TourSound::FFrame Frame;
        Frame.Engine=1;
        const int32 Total=int32(FMath::RoundToDouble(Seconds*Rate));
        TArray<int16> Pcm;
        Pcm.Reserve(Total*2);
        float Buffer[Block*2];
        FResult Out;
        double SumSq=0., Sum=0.;
        for (int32 At=0; At<Total; At+=Block)
        {
            const double T=double(At)/Rate;
            Script(Frame,T);
            Voice.Render(Frame,Buffer,Block);
            for (int32 I=0; I<Block; ++I)
            {
                const float L=Buffer[I*2], R=Buffer[I*2+1];
                Out.Peak=FMath::Max(Out.Peak,FMath::Max(FMath::Abs(L),FMath::Abs(R)));
                SumSq+=double(L)*L+double(R)*R;
                Sum+=L+R;
                Pcm.Add(int16(FMath::RoundToInt(FMath::Clamp(L,-1.f,1.f)*32767.f)));
                Pcm.Add(int16(FMath::RoundToInt(FMath::Clamp(R,-1.f,1.f)*32767.f)));
            }
        }
        Out.Frames=Total;
        Out.Rms=FMath::Sqrt(SumSq/(2.*Total));
        Out.Dc=Sum/(2.*Total);
        TourAudioBench::WriteWav(FPaths::Combine(Dir,FString(Name)+TEXT(".wav")),Pcm,Rate);
        const double PeakDb=20.*FMath::Loge(FMath::Max(double(Out.Peak),1e-9))/2.302585092994046;
        const double RmsDb=20.*FMath::Loge(FMath::Max(Out.Rms,1e-9))/2.302585092994046;
        AddInfo(FString::Printf(TEXT("%s: %.2f sec, peak %.4f (%.2f dBFS), rms %.4f (%.2f dBFS), dc %.6f"),
            Name,Seconds,double(Out.Peak),PeakDb,Out.Rms,RmsDb,Out.Dc));
        return Out;
    };
    auto Stem=[&](TourSound::FFrame& Frame)
    {
        Frame.Engine=1; Frame.Wind=0; Frame.Tires=0; Frame.Hood=0; Frame.Far=0;
        Frame.Road={};
    };
    // 1. Idle with two neutral rev blips.
    FTourTelemetry DashIdle;
    Render(TEXT("Engine_Idle"),6.0,[&](TourSound::FFrame& F, double T)
    {
        Stem(F);
        float Kph=0, Thr=0;
        if (T>=4.0 && T<4.45) { Thr=.35f; }
        if (T>=5.0 && T<5.55) { Thr=.75f; }
        DashIdle.UpdateGear(Kph,Thr);
        F.SpeedKph=Kph; F.Rpm=DashIdle.Rpm; F.Gear=DashIdle.Gear; F.Throttle=Thr; F.ForwardG=0;
    });

    // 2. Part throttle through the gears.
    FTourTelemetry DashPart;
    Render(TEXT("Engine_PartThrottle"),6.0,[&](TourSound::FFrame& F, double T)
    {
        Stem(F);
        const float Kph=55.f+105.f*float(T/6.0);
        const float Thr=.28f+.14f*FMath::Sin(float(T*2.1));
        DashPart.UpdateGear(Kph,Thr);
        F.SpeedKph=Kph; F.Rpm=DashPart.Rpm; F.Gear=DashPart.Gear; F.Throttle=Thr; F.ForwardG=.15f;
    });

    // 3. Full throttle sweep through all seven gears.
    FTourTelemetry DashSweep;
    Render(TEXT("Engine_FullThrottleSweep"),16.0,[&](TourSound::FFrame& F, double T)
    {
        Stem(F);
        const float Kph=355.f*FMath::Pow(float(T/16.0),.55f);
        DashSweep.UpdateGear(Kph,1.f);
        F.SpeedKph=Kph; F.Rpm=DashSweep.Rpm; F.Gear=DashSweep.Gear; F.Throttle=1.f; F.ForwardG=.85f;
    });

    // 4. Fast sequence of six upshifts and six downshifts.
    FTourTelemetry DashShifts;
    Render(TEXT("Engine_Gearshifts"),10.5,[&](TourSound::FFrame& F, double T)
    {
        Stem(F);
        float Kph=50; float Thr=1.f; F.ForwardG=.85f;
        if (T>=.5 && T<1.2) Kph=66;
        else if (T>=1.2 && T<1.9) Kph=106;
        else if (T>=1.9 && T<2.6) Kph=148;
        else if (T>=2.6 && T<3.3) Kph=189;
        else if (T>=3.3 && T<4.0) Kph=231;
        else if (T>=4.0 && T<4.8) Kph=280;
        else if (T>=4.8 && T<5.5) { Kph=240; Thr=0; }
        else if (T>=5.5 && T<6.2) { Kph=197; Thr=0; }
        else if (T>=6.2 && T<6.9) { Kph=159; Thr=0; }
        else if (T>=6.9 && T<7.6) { Kph=123; Thr=0; }
        else if (T>=7.6 && T<8.3) { Kph=85; Thr=0; }
        else if (T>=8.3) { Kph=50; Thr=0; }
        DashShifts.UpdateGear(Kph,Thr);
        F.SpeedKph=Kph; F.Rpm=DashShifts.Rpm; F.Gear=DashShifts.Gear; F.Throttle=Thr; F.ForwardG=Thr>0?F.ForwardG:0.f;
    });

    // 5. High RPM lift-off, overrun crackle and a downshift.
    FTourTelemetry DashOverrun;
    Render(TEXT("Engine_Overrun"),7.5,[&](TourSound::FFrame& F, double T)
    {
        Stem(F);
        float Kph=265; float Thr=0;
        if (T<.9) { Kph=265; Thr=1; }
        else if (T<4.2) { Kph=float(265-28*(T-.9)); Thr=0; }
        else if (T<6.0) { Kph=float(236-14*(T-4.2)); Thr=.18f; }
        else { Kph=float(224-30*(T-6.0)); Thr=0; }
        DashOverrun.UpdateGear(Kph,Thr);
        F.SpeedKph=Kph; F.Rpm=DashOverrun.Rpm; F.Gear=DashOverrun.Gear; F.Throttle=Thr; F.ForwardG=Thr>.5f?.85f:-.25f;
    });

    // 6. Four steady-RPM full-load steps (2 s each) for spectral tilt checks.
    Render(TEXT("Engine_SteadyRpm"),8.0,[&](TourSound::FFrame& F, double T)
    {
        Stem(F);
        const int32 Step=FMath::Clamp(int32(T/2.0),0,3);
        static const float Rpm[4]={2000.f,4000.f,6200.f,8000.f};
        F.Rpm=Rpm[Step];
        F.SpeedKph=Rpm[Step]/8200.f*184.f;
        F.Gear=4; F.Throttle=1.f; F.ForwardG=.85f;
    });

    // 7. Complete scripted lap excerpt: launch, seven gears, lift, brake with
    // downshifts, corner with slip and kerb, part-throttle exit and idle.
    FTourTelemetry DashDemo;
    Render(TEXT("Mix_GT_Demo"),24.0,[&](TourSound::FFrame& F, double T)
    {
        float Kph=0, Thr=0, Brake=0, Slip=0, Kerb=0, Edge=0, FwdG=0;
        F.Engine=1; F.Wind=1; F.Tires=1; F.Hood=0; F.Far=0; F.Road={};
        if (T<1.5f)
        {
            Kph=0; Thr=0; FwdG=0;
        }
        else if (T<15.5)
        {
            const float U=float((T-1.5)/14.0);
            Kph=350.f*FMath::Pow(U,.55f);
            Thr=1; FwdG=.85f;
            if (T>11 && T<13) F.Hood=1;
        }
        else if (T<19.0)
        {
            const float U=float((T-15.5)/3.5);
            Kph=350.f-205.f*FMath::Pow(U,.75f);
            Thr=0; Brake=1.f; FwdG=-.9f;
        }
        else if (T<22.0)
        {
            const float U=float((T-19.0)/3.0);
            Kph=145.f-25.f*U;
            Thr=.22f+.22f*FMath::Sin(float((T-19.0)*2.2));
            Slip=.05f+.085f*FMath::Sin(float((T-19.0)*1.7));
            if (T>19.8 && T<20.6) Kerb=.85f;
            if (T>20.7 && T<21.1) Edge=520.f;
            F.Far=1;
        }
        else if (T<23.5)
        {
            const float U=float((T-22.0)/1.5);
            Kph=120.f+95.f*U;
            Thr=.85f; FwdG=.6f;
        }
        else
        {
            Kph=215.f; Thr=0; FwdG=-.3f;
        }
        DashDemo.UpdateGear(Kph,Thr);
        F.SpeedKph=Kph; F.Rpm=DashDemo.Rpm; F.Gear=DashDemo.Gear; F.Throttle=Thr; F.ForwardG=FwdG;
        // Four loaded wheels, with modeled longitudinal slip under braking and cornering.
        const float SlipRatio=(Brake>.5f) ? .085f : (Slip>.08f ? .075f : .015f);
        for (int32 I=0; I<4; ++I)
            F.Road.AddWheel(1.f,Slip,Brake,Edge,Kerb,SlipRatio);
    });

    // 8. Xiaomi SU7 Ultra tri-motor EV sweep + regenerative braking excerpt.
    Render(TEXT("EV_SU7_Sweep"),12.0,[&](TourSound::FFrame& F, double T)
    {
        Stem(F);
        F.Profile=TourSound::EVehicleProfile::EV_SU7Ultra;
        if (T<7.5)
        {
            const float U=float(T/7.5);
            F.SpeedKph=340.f*FMath::Pow(U,.65f);
            F.MotorRpm=F.SpeedKph/350.f*27200.f;
            F.Throttle=1.f;
            F.MotorLoad=.92f;
            F.RegenLoad=0.f;
            F.ForwardG=.95f;
        }
        else
        {
            const float U=float((T-7.5)/4.5);
            F.SpeedKph=FMath::Max(0.f,340.f*(1.f-U));
            F.MotorRpm=F.SpeedKph/350.f*27200.f;
            F.Throttle=0.f;
            F.MotorLoad=0.f;
            F.RegenLoad=F.SpeedKph>15.f ? .85f : 0.f;
            F.ForwardG=-.55f;
        }
    });

    // 9. Multi-car GT3 spatial rival overtake (Doppler flyby from rear-left to front-left + door rub).
    Render(TEXT("Mix_MultiCar_Rivals"),8.0,[&](TourSound::FFrame& F, double T)
    {
        F.Profile=TourSound::EVehicleProfile::GT3_V10;
        F.Engine=1.f; F.Wind=1.f; F.Tires=1.f; F.Rivals=1.0f; F.Impacts=.92f;
        F.SpeedKph=215.f; F.Rpm=6900.f; F.Gear=4; F.Throttle=.88f; F.ForwardG=.45f; F.bPhysicsGearbox=true;
        F.Road={};
        for (int32 W=0; W<4; ++W) F.Road.AddWheel(1.f,.02f,0.f,0.f,0.f,.015f);

        // Rival 1 passes on the left from -45m behind to +45m ahead (closing +22 m/s -> receding -22 m/s).
        const float Along1=float((T-3.2)*22.0);
        const float Lat1=-3.6f;
        const float Dist1=FMath::Sqrt(Along1*Along1+Lat1*Lat1);
        const float DirX1=Along1/FMath::Max(Dist1,.5f);
        F.NumRivals=2;
        TourSound::FRivalFrame& R1=F.RivalSlots[0];
        R1={};
        R1.CarIndex=1; R1.Profile=TourSound::EVehicleProfile::GT3_V10;
        R1.DistanceM=Dist1;
        R1.Pan=FMath::Clamp(Lat1/FMath::Max(Dist1,1.5f),-1.f,1.f);
        R1.FrontDot=DirX1;
        R1.ExhaustDot=DirX1;
        R1.RadialVelMps=-22.f*DirX1;
        R1.SpeedKph=255.f; R1.Rpm=7700.f; R1.Gear=5; R1.Throttle=1.f; R1.bPhysicsGearbox=true;
        if (T>3.8 && T<3.92) R1.PhysicsShiftCut=.9f;

        // Rival 2 battles close on the right door with slight tire scrub.
        TourSound::FRivalFrame& R2=F.RivalSlots[1];
        R2={};
        R2.CarIndex=2; R2.Profile=TourSound::EVehicleProfile::GT3_V10;
        R2.DistanceM=7.5f; R2.Pan=.78f; R2.FrontDot=.35f; R2.ExhaustDot=.35f; R2.RadialVelMps=2.f;
        R2.SpeedKph=218.f; R2.Rpm=7100.f; R2.Gear=4; R2.Throttle=.95f; R2.bPhysicsGearbox=true;
        R2.TireScrub=(T>5.0 && T<6.2) ? .65f : .05f;

        F.NumImpacts=0;
        if (T>=3.15 && T<3.35)
        {
            F.NumImpacts=1;
            F.ImpactEvents[0]={1u, TourSound::EImpactMaterial::CarToCar, .62f, -.82f, 4.2f, .55f};
        }
        else if (T>=6.10 && T<6.30)
        {
            F.NumImpacts=1;
            F.ImpactEvents[0]={2u, TourSound::EImpactMaterial::TyreBarrier, .78f, .75f, 6.0f, .15f};
        }
    });

    // 9b. Porsche 911 GT3 R (992) 4.2L NA Flat-6 steady-RPM & full-throttle 9,250 RPM sweep.
    Render(TEXT("Engine_V10_8000RPM"), 2.5, [&](TourSound::FFrame& F, double)
    {
        Stem(F);
        F.Profile = TourSound::EVehicleProfile::GT3_V10;
        F.bPhysicsGearbox = true;
        F.Rpm = 8000.f; F.RedlineRpm = 8600.f; F.SpeedKph = 232.f; F.Gear = 5; F.Throttle = 1.f; F.ForwardG = 0.65f;
    });

    Render(TEXT("Engine_Porsche992_8800RPM"), 2.5, [&](TourSound::FFrame& F, double)
    {
        Stem(F);
        F.Profile = TourSound::EVehicleProfile::GT3_Flat6;
        F.bPhysicsGearbox = true;
        F.Rpm = 8800.f; F.RedlineRpm = 9250.f; F.SpeedKph = 248.f; F.Gear = 5; F.Throttle = 1.f; F.ForwardG = 0.65f;
    });

    Render(TEXT("Engine_Porsche992_Sweep"), 10.0, [&](TourSound::FFrame& F, double T)
    {
        Stem(F);
        F.Profile = TourSound::EVehicleProfile::GT3_Flat6;
        F.bPhysicsGearbox = true;
        F.RedlineRpm = 9250.f;
        if (T < 7.2)
        {
            const int32 GearIdx = FMath::Clamp(int32(T / 1.2), 0, 5);
            const float LocalT = float(FMath::Fmod(T, 1.2)) / 1.2f;
            F.Gear = GearIdx + 1;
            F.Rpm = 5600.f + 3650.f * LocalT;
            F.SpeedKph = 55.f + 38.f * float(GearIdx) + 34.f * LocalT;
            F.Throttle = (LocalT > 0.94f) ? 0.f : 1.f;
            F.PhysicsShiftCut = (LocalT > 0.94f) ? 0.92f : 0.f;
            F.PhysicsBlip = 0.f;
            F.ForwardG = 0.75f;
        }
        else
        {
            const float Bt = float(T - 7.2);
            const int32 Step = FMath::Clamp(int32(Bt / 0.7), 0, 3);
            const float LocalT = float(FMath::Fmod(Bt, 0.7)) / 0.7f;
            F.Gear = FMath::Max(2, 6 - Step);
            F.Rpm = FMath::Clamp(8600.f - 2400.f * LocalT + (LocalT < 0.18f ? 1100.f : 0.f), 4200.f, 9200.f);
            F.SpeedKph = FMath::Max(90.f, 275.f - 62.f * Bt);
            F.Throttle = 0.f;
            F.PhysicsShiftCut = 0.f;
            F.PhysicsBlip = (LocalT < 0.16f) ? 0.85f : 0.f;
            F.ForwardG = -1.45f;
        }
    });

    // 9c. Wave 1C 8-second rev-pull + upshift + lift-off flutter + downshift audition clips
    //     for Mercedes-AMG GT3 Evo (NA Cross-Plane V8), BMW M4 GT3 (TT Inline-6), and McLaren 720S GT3 (Flat-Plane TT V8).
    auto RenderWave1CAudition = [&](const TCHAR* Name, TourSound::EVehicleProfile Prof, float IdleRpm, float RedlineRpm)
    {
        Render(Name, 8.0, [&](TourSound::FFrame& F, double T)
        {
            Stem(F);
            F.Profile = Prof;
            F.bPhysicsGearbox = true;
            F.RedlineRpm = RedlineRpm;
            if (T < 0.8)
            {
                // Idle + quick launch rev
                F.Gear = 1;
                F.Rpm = IdleRpm + (T > 0.55 ? float((T - 0.55) / 0.25) * 1800.f : 0.f);
                F.SpeedKph = 0.f;
                F.Throttle = (T > 0.55) ? 0.85f : 0.f;
                F.ForwardG = 0.f;
            }
            else if (T < 5.0)
            {
                // Hard WOT pull across gears 1 -> 4 with crisp ignition-cut upshifts
                const double Pt = T - 0.8;
                const int32 GearIdx = FMath::Clamp(int32(Pt / 1.05), 0, 3);
                const float LocalT = float(FMath::Fmod(Pt, 1.05)) / 1.05f;
                F.Gear = GearIdx + 1;
                const float LowRpm = FMath::Lerp(IdleRpm + 1400.f, RedlineRpm * 0.68f, GearIdx > 0 ? 1.f : 0.f);
                F.Rpm = FMath::Lerp(LowRpm, RedlineRpm - 120.f, LocalT);
                F.SpeedKph = 35.f + 46.f * float(GearIdx) + 42.f * LocalT;
                F.Throttle = (LocalT > 0.93f) ? 0.f : 1.f;
                F.PhysicsShiftCut = (LocalT > 0.93f) ? 0.92f : 0.f;
                F.PhysicsBlip = 0.f;
                F.ForwardG = 0.82f;
            }
            else
            {
                // Sudden high-boost throttle lift (triggers wastegate flutter on TT cars + burble on AMG) & 3 downshift blips
                const double Bt = T - 5.0;
                const int32 Step = FMath::Clamp(int32(Bt / 0.75), 0, 3);
                const float LocalT = float(FMath::Fmod(Bt, 0.75)) / 0.75f;
                F.Gear = FMath::Max(1, 4 - Step);
                const float BaseRpm = FMath::Lerp(RedlineRpm * 0.90f, RedlineRpm * 0.52f, LocalT);
                F.Rpm = FMath::Clamp(BaseRpm + ((Step > 0 && LocalT < 0.16f) ? 950.f : 0.f), IdleRpm, RedlineRpm);
                F.SpeedKph = FMath::Max(55.f, 225.f - 52.f * float(Bt));
                F.Throttle = 0.f;
                F.PhysicsShiftCut = 0.f;
                F.PhysicsBlip = (Step > 0 && LocalT < 0.16f) ? 0.86f : 0.f;
                F.ForwardG = -1.40f;
            }
        });
    };
    RenderWave1CAudition(TEXT("Engine_AMG_GT3_V8_Preview"), TourSound::EVehicleProfile::GT3_V8_AMG, 1250.f, 7500.f);
    RenderWave1CAudition(TEXT("Engine_BMW_M4_GT3_TTI6_Preview"), TourSound::EVehicleProfile::GT3_TurboI6_BmwM4, 1300.f, 7200.f);
    RenderWave1CAudition(TEXT("Engine_McLaren_720S_GT3_TTV8_Preview"), TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S, 1400.f, 8200.f);

    // 9d. Wave 1 Front-Mid (AMG) vs Rear (Porsche 992) Hood perspective audition clips.
    auto RenderHoodCompare = [&](const TCHAR* Name, TourSound::EVehicleProfile Prof, float Rpm, float Redline)
    {
        Render(Name, 3.0, [&](TourSound::FFrame& F, double)
        {
            Stem(F);
            F.Profile = Prof;
            F.bPhysicsGearbox = true;
            F.Hood = 1.f;
            F.Gear = 5;
            F.Rpm = Rpm;
            F.RedlineRpm = Redline;
            F.SpeedKph = 235.f;
            F.Throttle = 1.f;
            F.ForwardG = 0.65f;
        });
    };
    RenderHoodCompare(TEXT("Wave1_AMG_V8_Hood"), TourSound::EVehicleProfile::GT3_V8_AMG, 6600.f, 7500.f);
    RenderHoodCompare(TEXT("Wave1_Porsche992_Hood"), TourSound::EVehicleProfile::GT3_Flat6, 8400.f, 9250.f);

    // 9e. Wave 2 5-GT3 Throttle-Snap Intake + Pull Blind-Test Audition Clips (Chase -> Hood).
    auto RenderWave2BlindClip = [&](const TCHAR* Name, TourSound::EVehicleProfile Prof, float MidRpm, float Redline)
    {
        Render(Name, 4.0, [&](TourSound::FFrame& F, double T)
        {
            Stem(F);
            F.Profile = Prof;
            F.bPhysicsGearbox = true;
            F.RedlineRpm = Redline;
            F.Gear = 4;
            F.Hood = (T >= 2.0) ? 1.f : 0.f;
            const double Local = (T >= 2.0) ? (T - 2.0) : T;
            if (Local < 0.55)
            {
                F.Rpm = MidRpm; F.SpeedKph = 145.f; F.Throttle = 0.10f; F.ForwardG = -0.10f;
            }
            else if (Local < 1.55)
            {
                const float U = float((Local - 0.55) / 1.0);
                F.Rpm = FMath::Lerp(MidRpm, Redline - 220.f, U);
                F.SpeedKph = 145.f + 95.f * U;
                F.Throttle = 1.0f; F.ForwardG = 0.78f;
            }
            else
            {
                F.Rpm = Redline - 900.f; F.SpeedKph = 215.f; F.Throttle = 0.0f; F.ForwardG = -0.75f;
            }
        });
    };
    RenderWave2BlindClip(TEXT("Wave2_Huracan_V10_BlindTest"), TourSound::EVehicleProfile::GT3_V10, 4800.f, 8600.f);
    RenderWave2BlindClip(TEXT("Wave2_Porsche_992_BlindTest"), TourSound::EVehicleProfile::GT3_Flat6, 5200.f, 9250.f);
    RenderWave2BlindClip(TEXT("Wave2_AMG_V8_BlindTest"), TourSound::EVehicleProfile::GT3_V8_AMG, 4200.f, 7500.f);
    RenderWave2BlindClip(TEXT("Wave2_BMW_M4_TTI6_BlindTest"), TourSound::EVehicleProfile::GT3_TurboI6_BmwM4, 4100.f, 7200.f);
    RenderWave2BlindClip(TEXT("Wave2_McLaren_720S_BlindTest"), TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S, 4600.f, 8200.f);

    // 9f. Wave 3 Standardized 6-Car A/B Blind-Test Audition Pack (12-sec Chase + Hood per car + 18-sec 6-car medley).
    //     Written strictly OUTSIDE the git repo into the owner scratch audition folder when present.
    {
        const FString ScratchParent = TEXT("C:/Users/suun/AppData/Roaming/orca/chat-scratch/842c5d966c8e8b331ba5cfd47e24daaf");
        const FString AuditionDir = IFileManager::Get().DirectoryExists(*ScratchParent)
            ? FPaths::Combine(ScratchParent, TEXT("audio_wave3_audition"))
            : FPaths::Combine(Dir, TEXT("Wave3Audition"));
        IFileManager::Get().MakeDirectory(*AuditionDir, true);

        struct FAuditionCar
        {
            const TCHAR* Slug;
            TourSound::EVehicleProfile Prof;
            float IdleRpm;
            float RedlineRpm;
            bool bEv;
        };
        const FAuditionCar All6[6] = {
            { TEXT("01_huracan_v10"),       TourSound::EVehicleProfile::GT3_V10,                 1350.f, 8600.f, false },
            { TEXT("02_porsche_992_flat6"), TourSound::EVehicleProfile::GT3_Flat6,               1450.f, 9250.f, false },
            { TEXT("03_amg_gt3_v8"),        TourSound::EVehicleProfile::GT3_V8_AMG,              1200.f, 7500.f, false },
            { TEXT("04_bmw_m4_tti6"),       TourSound::EVehicleProfile::GT3_TurboI6_BmwM4,       1250.f, 7300.f, false },
            { TEXT("05_mclaren_720s_ttv8"), TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S, 1350.f, 8200.f, false },
            { TEXT("06_su7_ultra_ev"),      TourSound::EVehicleProfile::EV_SU7Ultra,              950.f, 8200.f, true  },
        };

        auto Script12s = [&](const FAuditionCar& Car, float Hood, TourSound::FFrame& F, double T)
        {
            Stem(F);
            F.Profile = Car.Prof;
            F.Hood = Hood;
            F.bPhysicsGearbox = !Car.bEv;
            F.RedlineRpm = Car.RedlineRpm;
            F.WallDistanceM = 100.f;
            F.WallPan = 0.f;

            if (Car.bEv)
            {
                // Standardized 12s EV track script: 2 launch precharge blips -> WOT pull -> heavy regen -> corner exit.
                F.Gear = 1;
                if (T < 2.20)
                {
                    const bool bBlip1 = (T >= 0.45 && T < 0.85);
                    const bool bBlip2 = (T >= 1.20 && T < 1.70);
                    const float Pulse = bBlip1 ? 0.52f : (bBlip2 ? 0.84f : 0.f);
                    F.SpeedKph = Pulse * 26.f;
                    F.MotorRpm = Pulse * 8200.f;
                    F.Throttle = Pulse;
                    F.MotorLoad = Pulse * 0.85f;
                    F.RegenLoad = 0.f;
                    F.ForwardG = Pulse * 0.45f;
                }
                else if (T < 6.80)
                {
                    const float U = float((T - 2.20) / 4.60);
                    F.SpeedKph = 25.f + 245.f * FMath::Pow(U, 0.72f);
                    F.MotorRpm = F.SpeedKph / 350.f * 27200.f;
                    F.Throttle = 1.f;
                    F.MotorLoad = 0.96f;
                    F.RegenLoad = 0.f;
                    F.ForwardG = 0.95f;
                    if (T >= 4.20 && T < 6.40) { F.WallDistanceM = 2.4f; F.WallPan = -0.85f; }
                }
                else if (T < 9.60)
                {
                    const float U = float((T - 6.80) / 2.80);
                    F.SpeedKph = FMath::Max(75.f, 270.f - 195.f * U);
                    F.MotorRpm = F.SpeedKph / 350.f * 27200.f;
                    F.Throttle = 0.f;
                    F.MotorLoad = 0.f;
                    F.RegenLoad = 0.90f;
                    F.ForwardG = -1.35f;
                }
                else
                {
                    const float U = float((T - 9.60) / 2.40);
                    F.SpeedKph = 75.f + 115.f * U;
                    F.MotorRpm = F.SpeedKph / 350.f * 27200.f;
                    F.Throttle = FMath::Lerp(0.28f, 0.92f, U);
                    F.MotorLoad = FMath::Lerp(0.32f, 0.90f, U);
                    F.RegenLoad = 0.f;
                    F.ForwardG = 0.55f;
                }
                return;
            }

            // Standardized 12s GT3 track script:
            //   0.0-2.2s : Idle + 2 neutral rev blips
            //   2.2-6.8s : 1st -> 4th WOT redline upshifts (with pit-wall slapback pass at 4.2-6.4s)
            //   6.8-9.6s : Abrupt off-throttle heavy-brake triple downshift pops / turbo wastegate flutter
            //   9.6-12.0s: Part-throttle corner-exit pull (2nd -> 3rd gear)
            F.PhysicsShiftCut = 0.f;
            F.PhysicsBlip = 0.f;
            if (T < 2.20)
            {
                F.Gear = 1;
                F.SpeedKph = 0.f;
                float BlipRev = 0.f;
                float Thr = 0.f;
                if (T >= 0.45 && T < 0.85)
                {
                    const float U = float((T - 0.45) / 0.40);
                    BlipRev = FMath::Sin(U * UE_PI) * 0.52f;
                    Thr = (U < 0.55f) ? 0.65f : 0.f;
                }
                else if (T >= 1.20 && T < 1.75)
                {
                    const float U = float((T - 1.20) / 0.55);
                    BlipRev = FMath::Sin(U * UE_PI) * 0.82f;
                    Thr = (U < 0.55f) ? 0.92f : 0.f;
                }
                F.Rpm = FMath::Lerp(Car.IdleRpm, Car.RedlineRpm - 250.f, BlipRev);
                F.Throttle = Thr;
                F.ForwardG = 0.f;
            }
            else if (T < 6.80)
            {
                const double Pt = T - 2.20;
                const int32 GearIdx = FMath::Clamp(int32(Pt / 1.15), 0, 3);
                const float LocalT = float(FMath::Fmod(Pt, 1.15)) / 1.15f;
                F.Gear = GearIdx + 1;
                const float StartRpm = (GearIdx == 0) ? (Car.IdleRpm + 1400.f) : (Car.RedlineRpm * 0.69f);
                F.Rpm = FMath::Lerp(StartRpm, Car.RedlineRpm - 90.f, LocalT);
                F.SpeedKph = 40.f + 48.f * float(GearIdx) + 44.f * LocalT;
                const bool bCut = (LocalT > 0.935f);
                F.Throttle = bCut ? 0.f : 1.f;
                F.PhysicsShiftCut = bCut ? 0.92f : 0.f;
                F.ForwardG = 0.85f;
                // Pit-wall straightaway slapback pass on 3rd & 4th gear WOT pull.
                if (T >= 4.20 && T < 6.40) { F.WallDistanceM = 2.4f; F.WallPan = -0.85f; }
            }
            else if (T < 9.60)
            {
                const double Bt = T - 6.80;
                const int32 Step = FMath::Clamp(int32(Bt / 0.70), 0, 3);
                const float LocalT = float(FMath::Fmod(Bt, 0.70)) / 0.70f;
                F.Gear = FMath::Max(1, 4 - Step);
                const float BaseRpm = FMath::Lerp(Car.RedlineRpm * 0.91f, Car.RedlineRpm * 0.52f, LocalT);
                const bool bDoBlip = (Step > 0 && LocalT < 0.16f);
                F.Rpm = FMath::Clamp(BaseRpm + (bDoBlip ? 980.f : 0.f), Car.IdleRpm, Car.RedlineRpm);
                F.SpeedKph = FMath::Max(62.f, 232.f - 58.f * float(Bt));
                F.Throttle = 0.f;
                F.PhysicsBlip = bDoBlip ? 0.88f : 0.f;
                F.ForwardG = -1.45f;
            }
            else
            {
                const double Et = T - 9.60;
                const bool bThird = (Et >= 1.35);
                const float LocalT = bThird ? float((Et - 1.35) / 1.05) : float(Et / 1.35);
                F.Gear = bThird ? 3 : 2;
                const float StartRpm = bThird ? (Car.RedlineRpm * 0.66f) : (Car.RedlineRpm * 0.50f);
                const float EndRpm = bThird ? (Car.RedlineRpm * 0.93f) : (Car.RedlineRpm * 0.94f);
                F.Rpm = FMath::Lerp(StartRpm, EndRpm, LocalT);
                F.SpeedKph = 72.f + 48.f * float(Et);
                const bool bCut = (!bThird && LocalT > 0.94f);
                F.Throttle = bCut ? 0.f : FMath::Clamp(0.28f + 0.68f * float(Et / 2.40), 0.25f, 0.96f);
                F.PhysicsShiftCut = bCut ? 0.90f : 0.f;
                F.ForwardG = 0.58f;
            }
        };

        auto RenderToPath = [&](const FString& FullPath, const TCHAR* Label, double Seconds,
            TFunctionRef<void(TourSound::FFrame&, double)> Script)
        {
            TourSound::FVoice Voice(Rate);
            TourSound::FFrame Frame;
            const int32 Total = int32(FMath::RoundToDouble(Seconds * Rate));
            TArray<int16> Pcm;
            Pcm.Reserve(Total * 2);
            float Buffer[Block * 2];
            float Peak = 0.f;
            double SumSq = 0., Sum = 0.;
            bool bFinite = true;
            for (int32 At = 0; At < Total; At += Block)
            {
                const int32 Chunk = FMath::Min(Block, Total - At);
                const double T = double(At) / double(Rate);
                Script(Frame, T);
                Voice.Render(Frame, Buffer, Chunk);
                for (int32 I = 0; I < Chunk; ++I)
                {
                    const float L = Buffer[I * 2], R = Buffer[I * 2 + 1];
                    bFinite &= FMath::IsFinite(L) && FMath::IsFinite(R);
                    Peak = FMath::Max(Peak, FMath::Max(FMath::Abs(L), FMath::Abs(R)));
                    SumSq += double(L) * L + double(R) * R;
                    Sum += double(L) + double(R);
                    Pcm.Add(int16(FMath::RoundToInt(FMath::Clamp(L, -1.f, 1.f) * 32767.f)));
                    Pcm.Add(int16(FMath::RoundToInt(FMath::Clamp(R, -1.f, 1.f) * 32767.f)));
                }
            }
            const double Rms = FMath::Sqrt(SumSq / (2. * double(FMath::Max(Total, 1))));
            const double Dc = FMath::Abs(Sum / (2. * double(FMath::Max(Total, 1))));
            TourAudioBench::WriteWav(FullPath, Pcm, Rate);
            TestTrue(FString::Printf(TEXT("Wave3 Audition %s finite, peak < 0.885 (%.4f), |dc| < 0.002 (%.6f), active RMS > 0.03 (%.4f)"),
                Label, Peak, Dc, Rms),
                bFinite && Peak < 0.885f && Dc < 0.002 && Rms > 0.03);
            AddInfo(FString::Printf(TEXT("Wave3 Audition %s -> %s (pk=%.4f, rms=%.4f, dc=%.6f)"),
                Label, *FullPath, Peak, Rms, Dc));
        };

        for (int32 C = 0; C < 6; ++C)
        {
            const FAuditionCar& Car = All6[C];
            const FString ChaseName = FString::Printf(TEXT("%s_chase_12s.wav"), Car.Slug);
            const FString HoodName  = FString::Printf(TEXT("%s_hood_12s.wav"), Car.Slug);
            RenderToPath(FPaths::Combine(AuditionDir, ChaseName), *ChaseName, 12.0,
                [&](TourSound::FFrame& F, double T) { Script12s(Car, 0.f, F, T); });
            RenderToPath(FPaths::Combine(AuditionDir, HoodName), *HoodName, 12.0,
                [&](TourSound::FFrame& F, double T) { Script12s(Car, 1.f, F, T); });
        }

        // 18-second 6-car continuous 3-second medley WAV (all6_blind_test_medley.wav) with click-free 35 ms crossfades.
        {
            constexpr int32 SliceFrames = 3 * Rate;
            constexpr int32 FadeFrames = int32(0.035 * Rate); // 35 ms smooth raised-cosine splice
            constexpr int32 TotalMedleyFrames = 6 * SliceFrames;
            TArray<float> MedleyL, MedleyR;
            MedleyL.SetNumZeroed(TotalMedleyFrames);
            MedleyR.SetNumZeroed(TotalMedleyFrames);

            float Buffer[Block * 2];
            for (int32 C = 0; C < 6; ++C)
            {
                const FAuditionCar& Car = All6[C];
                TourSound::FVoice Voice(Rate);
                TourSound::FFrame Frame;
                // Warm up 0.25 s at start of WOT 3rd-gear pull so each 3s medley slice hits with instant signature impact.
                for (int32 W = 0; W < 24; ++W)
                {
                    Script12s(Car, 0.f, Frame, 4.55);
                    Voice.Render(Frame, Buffer, Block);
                }
                const int32 BaseOut = C * SliceFrames;
                for (int32 At = 0; At < SliceFrames; At += Block)
                {
                    const int32 Chunk = FMath::Min(Block, SliceFrames - At);
                    const double LocalT = double(At) / double(Rate);
                    // Extract the most recognizable 3.0 s window (4.55s..7.55s: 3rd->4th WOT redline upshift + pit wall + abrupt lift/flutter/pop + 1st downshift!).
                    Script12s(Car, 0.f, Frame, 4.55 + LocalT);
                    Voice.Render(Frame, Buffer, Chunk);
                    for (int32 I = 0; I < Chunk; ++I)
                    {
                        const int32 Pos = At + I;
                        float Env = 1.f;
                        if (Pos < FadeFrames)
                            Env = 0.5f * (1.f - FMath::Cos(UE_PI * float(Pos) / float(FadeFrames)));
                        else if (Pos >= SliceFrames - FadeFrames)
                            Env = 0.5f * (1.f - FMath::Cos(UE_PI * float(SliceFrames - 1 - Pos) / float(FadeFrames)));
                        MedleyL[BaseOut + Pos] = Buffer[I * 2] * Env;
                        MedleyR[BaseOut + Pos] = Buffer[I * 2 + 1] * Env;
                    }
                }
            }

            TArray<int16> Pcm;
            Pcm.Reserve(TotalMedleyFrames * 2);
            float Peak = 0.f;
            double SumSq = 0., Sum = 0.;
            bool bFinite = true;
            for (int32 I = 0; I < TotalMedleyFrames; ++I)
            {
                const float L = MedleyL[I], R = MedleyR[I];
                bFinite &= FMath::IsFinite(L) && FMath::IsFinite(R);
                Peak = FMath::Max(Peak, FMath::Max(FMath::Abs(L), FMath::Abs(R)));
                SumSq += double(L) * L + double(R) * R;
                Sum += double(L) + double(R);
                Pcm.Add(int16(FMath::RoundToInt(FMath::Clamp(L, -1.f, 1.f) * 32767.f)));
                Pcm.Add(int16(FMath::RoundToInt(FMath::Clamp(R, -1.f, 1.f) * 32767.f)));
            }
            const double Rms = FMath::Sqrt(SumSq / (2. * double(TotalMedleyFrames)));
            const double Dc = FMath::Abs(Sum / (2. * double(TotalMedleyFrames)));
            const FString MedleyPath = FPaths::Combine(AuditionDir, TEXT("all6_blind_test_medley.wav"));
            TourAudioBench::WriteWav(MedleyPath, Pcm, Rate);
            TestTrue(FString::Printf(TEXT("Wave3 18s 6-car medley finite, peak < 0.885 (%.4f), |dc| < 0.002 (%.6f), RMS > 0.04 (%.4f)"),
                Peak, Dc, Rms),
                bFinite && Peak < 0.885f && Dc < 0.002 && Rms > 0.04);
            AddInfo(FString::Printf(TEXT("Wave3 Audition Medley -> %s (18.0s, pk=%.4f, rms=%.4f, dc=%.6f)"),
                *MedleyPath, Peak, Rms, Dc));
        }
    }

    // 9g. Item 424 GT3 Powertrain Audio Redesign Standardized 16-Second 4-State Audition WAV Pack (Chase & Hood).
    //     4 States per 16s clip (full Wave 0 960 Hz telemetry contract):
    //       0.0-4.0 s : State 1 - Normal Accel Climb (1st->2nd across old 1.45x freeze zones) + Bosch MS6.4 TC Stutter
    //       4.0-8.0 s : State 2 - WOT Redline Upshifts (2->3->4->5, 36ms UpshiftCut -> UpshiftEngage + Torque Bite + Pit Wall)
    //       8.0-12.0s : State 3 - High-RPM Lift-Off Overrun + Driveline Lash + TT BOV (-dBoost/dt) + 5->2 Downshifts + Option A Backfire
    //       12.0-16.0s: State 4 - Neutral Open-Clutch Rev Blips vs 4th-Gear Loaded Corner-Exit Pull
    {
        const FString ScratchParent = TEXT("C:/Users/suun/AppData/Roaming/orca/chat-scratch/842c5d966c8e8b331ba5cfd47e24daaf");
        const FString RedesignDir = IFileManager::Get().DirectoryExists(*ScratchParent)
            ? FPaths::Combine(ScratchParent, TEXT("audio_redesign_audition"))
            : FPaths::Combine(Dir, TEXT("RedesignAudition"));
        IFileManager::Get().MakeDirectory(*RedesignDir, true);

        struct FRedesignCar
        {
            const TCHAR* Slug;
            TourSound::EVehicleProfile Prof;
            float IdleRpm;
            float RedlineRpm;
            float CutDurS;
            bool bTurbo;
        };
        const FRedesignCar Gt3Cars[5] = {
            { TEXT("01_huracan_v10"),       TourSound::EVehicleProfile::GT3_V10,                 1350.f, 8600.f, 0.036f, false },
            { TEXT("02_porsche_992_flat6"), TourSound::EVehicleProfile::GT3_Flat6,               1450.f, 9250.f, 0.032f, false },
            { TEXT("03_amg_gt3_v8"),        TourSound::EVehicleProfile::GT3_V8_AMG,              1200.f, 7500.f, 0.038f, false },
            { TEXT("04_bmw_m4_tti6"),       TourSound::EVehicleProfile::GT3_TurboI6_BmwM4,       1250.f, 7300.f, 0.034f, true  },
            { TEXT("05_mclaren_720s_ttv8"), TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S, 1350.f, 8200.f, 0.033f, true  },
        };

        auto Script16s = [&](const FRedesignCar& Car, float Hood, TourSound::FFrame& F, double T, uint32& ShiftCnt, uint32& BfId)
        {
            Stem(F);
            F.Profile = Car.Prof;
            F.Hood = Hood;
            F.bPhysicsGearbox = true;
            F.RedlineRpm = Car.RedlineRpm;
            F.WallDistanceM = 100.f;
            F.WallPan = 0.f;
            F.PhysicsShiftCut = 0.f;
            F.PhysicsBlip = 0.f;
            F.ShiftPhase = uint8(TourSound::EShiftPhase::None);
            F.ShiftPhaseProgress = 0.f;
            F.bTcIgnitionCutPulse = 0u;
            F.TcDriveCut = 0.f;
            F.ClutchEngagement = 1.f;
            F.TurboBoost = Car.bTurbo ? 0.f : -1.f;
            F.RpmRatePerSec = 0.f;

            const float Span = Car.RedlineRpm - Car.IdleRpm;
            if (T < 4.0)
            {
                // State 1 (0.0-4.0 s): Normal 1st->2nd accel climb from 1500 RPM + Bosch MS6.4 TC stutter burst (1.15-1.65s).
                if (T < 2.20)
                {
                    const float U = float(T / 2.20);
                    F.Gear = 1;
                    F.Rpm = FMath::Lerp(1500.f, Car.RedlineRpm * 0.96f, U);
                    F.SpeedKph = 24.f + 86.f * U;
                    F.RpmRatePerSec = (Car.RedlineRpm * 0.96f - 1500.f) / 2.20f;
                    F.Throttle = 1.f; F.EngineThrottleActual = 1.f;
                    F.EngineTorqueNorm = FMath::Clamp(0.55f + 0.42f * U, 0.f, 1.f);
                    F.SignedDrivelineTorqueNorm = F.EngineTorqueNorm * 0.94f;
                    F.ForwardG = 0.92f;
                    if (Car.bTurbo) F.TurboBoost = FMath::SmoothStep(0.15f, 0.65f, U);
                    if (T >= 1.15 && T < 1.65)
                    {
                        F.bTcIgnitionCutPulse = 1u;
                        F.TcDriveCut = 0.78f;
                    }
                }
                else if (T < 2.20 + double(Car.CutDurS))
                {
                    const float U = float((T - 2.20) / double(Car.CutDurS));
                    F.Gear = 1;
                    F.Rpm = FMath::Lerp(Car.RedlineRpm * 0.96f, Car.RedlineRpm * 0.68f, U);
                    F.SpeedKph = 110.f;
                    F.ShiftPhase = uint8(TourSound::EShiftPhase::UpshiftCut);
                    F.ShiftPhaseProgress = U;
                    F.PhysicsShiftCut = 1.f;
                    F.Throttle = 0.f; F.EngineThrottleActual = 0.f;
                    F.EngineTorqueNorm = 0.f; F.SignedDrivelineTorqueNorm = 0.f;
                    if (Car.bTurbo) F.TurboBoost = 0.78f;
                }
                else
                {
                    if (ShiftCnt < 1u) ShiftCnt = 1u;
                    const float Local = float(T - (2.20 + double(Car.CutDurS)));
                    const float U = FMath::Clamp(Local / 1.76f, 0.f, 1.f);
                    F.Gear = 2;
                    F.Rpm = FMath::Lerp(Car.RedlineRpm * 0.68f, Car.RedlineRpm * 0.97f, U);
                    F.ShaftRpm = Car.RedlineRpm * 0.66f;
                    F.SpeedKph = 110.f + 56.f * U;
                    F.RpmRatePerSec = (Car.RedlineRpm * 0.29f) / 1.76f;
                    if (Local < 0.060f)
                    {
                        F.ShiftPhase = uint8(TourSound::EShiftPhase::UpshiftEngage);
                        F.ShiftPhaseProgress = Local / 0.060f;
                    }
                    F.Throttle = 1.f; F.EngineThrottleActual = 1.f;
                    F.EngineTorqueNorm = 0.94f; F.SignedDrivelineTorqueNorm = 0.90f;
                    F.ForwardG = 0.85f;
                    if (Car.bTurbo) F.TurboBoost = 0.94f;
                }
            }
            else if (T < 8.0)
            {
                // State 2 (4.0-8.0 s): WOT redline upshifts 2->3->4->5 with exact UpshiftCut -> UpshiftEngage + pit wall!
                const double Pt = T - 4.0;
                const int32 Seg = FMath::Clamp(int32(Pt / 1.333), 0, 2); // 3 upshifts (2->3, 3->4, 4->5)
                const double Local = Pt - double(Seg) * 1.333;
                const int32 GearNum = 3 + Seg;
                const uint32 TargetShiftCnt = uint32(2 + Seg);
                if (Local < double(Car.CutDurS))
                {
                    const float U = float(Local / double(Car.CutDurS));
                    F.Gear = GearNum - 1;
                    F.Rpm = FMath::Lerp(Car.RedlineRpm * 0.98f, Car.RedlineRpm * 0.72f, U);
                    F.SpeedKph = 166.f + 38.f * float(Seg);
                    F.ShiftPhase = uint8(TourSound::EShiftPhase::UpshiftCut);
                    F.ShiftPhaseProgress = U;
                    F.PhysicsShiftCut = 1.f;
                    F.Throttle = 0.f; F.EngineThrottleActual = 0.f;
                    F.EngineTorqueNorm = 0.f; F.SignedDrivelineTorqueNorm = 0.f;
                    if (Car.bTurbo) F.TurboBoost = 0.80f;
                }
                else
                {
                    if (ShiftCnt < TargetShiftCnt)
                    {
                        ShiftCnt = TargetShiftCnt;
                        // Option A realistic hot subset: fire external detonation on 3->4 (Seg==1)
                        if (Seg == 1 && BfId < 1u) { BfId = 1u; F.BackfireIntensity = 0.95f; }
                    }
                    const float Post = float(Local - double(Car.CutDurS));
                    const float U = FMath::Clamp(Post / 1.29f, 0.f, 1.f);
                    F.Gear = GearNum;
                    F.Rpm = FMath::Lerp(Car.RedlineRpm * 0.72f, Car.RedlineRpm * 0.98f, U);
                    F.ShaftRpm = Car.RedlineRpm * 0.69f;
                    F.SpeedKph = 166.f + 38.f * float(Seg) + 36.f * U;
                    F.RpmRatePerSec = (Car.RedlineRpm * 0.26f) / 1.29f;
                    if (Post < 0.060f)
                    {
                        F.ShiftPhase = uint8(TourSound::EShiftPhase::UpshiftEngage);
                        F.ShiftPhaseProgress = Post / 0.060f;
                    }
                    F.Throttle = 1.f; F.EngineThrottleActual = 1.f;
                    F.EngineTorqueNorm = 0.96f; F.SignedDrivelineTorqueNorm = 0.92f;
                    F.ForwardG = 0.72f;
                    if (Car.bTurbo) F.TurboBoost = 0.96f;
                }
                if (T >= 5.6 && T < 7.8) { F.WallDistanceM = 2.6f; F.WallPan = +0.88f; }
            }
            else if (T < 12.0)
            {
                // State 3 (8.0-12.0 s): Abrupt lift-off overrun (+0.92 -> -0.68 lash clunk + TT BOV dump + 5->4->3->2 downshifts)
                const double Bt = T - 8.0;
                if (Bt < 1.15)
                {
                    // Pure high-RPM off-throttle overrun + rapid boost dump (triggers physical -d(Boost)/dt BOV on M4/720S!)
                    const float U = float(Bt / 1.15);
                    F.Gear = 5;
                    F.Rpm = FMath::Lerp(Car.RedlineRpm * 0.95f, Car.RedlineRpm * 0.72f, U);
                    F.SpeedKph = FMath::Lerp(276.f, 224.f, U);
                    F.Throttle = 0.f; F.EngineThrottleActual = 0.f;
                    F.EngineTorqueNorm = 0.04f; F.SignedDrivelineTorqueNorm = -0.68f;
                    F.ForwardG = -1.35f;
                    if (Car.bTurbo) F.TurboBoost = FMath::Max(0.f, 0.96f * FMath::Exp(-float(Bt) / 0.055f));
                }
                else
                {
                    // Three crisp downshifts: 5->4, 4->3, 3->2 (0.85 s each)
                    const double Dt3 = Bt - 1.15;
                    const int32 Step = FMath::Clamp(int32(Dt3 / 0.85), 0, 2);
                    const double Local = Dt3 - double(Step) * 0.85;
                    const int32 GearNum = 4 - Step;
                    const uint32 TargetShiftCnt = uint32(5 + Step);
                    F.Gear = GearNum;
                    F.SpeedKph = FMath::Max(82.f, 224.f - 48.f * float(Dt3));
                    F.ForwardG = -1.45f;
                    if (Local < 0.078)
                    {
                        const float U = float(Local / 0.078);
                        F.ShiftPhase = uint8(TourSound::EShiftPhase::DownshiftBlip);
                        F.ShiftPhaseProgress = U;
                        F.PhysicsBlip = 0.88f;
                        F.ClutchEngagement = 0.10f;
                        F.Throttle = 0.f; F.EngineThrottleActual = 0.85f;
                        F.EngineTorqueNorm = 0.65f; F.SignedDrivelineTorqueNorm = 0.f;
                        F.Rpm = FMath::Lerp(Car.RedlineRpm * 0.64f, Car.RedlineRpm * 0.88f, U);
                        F.RpmRatePerSec = (Car.RedlineRpm * 0.24f) / 0.078f;
                        if (ShiftCnt < TargetShiftCnt)
                        {
                            ShiftCnt = TargetShiftCnt;
                            // Option A realistic downshift subset: fire external detonation on 5->4 and 3->2
                            if ((Step == 0 || Step == 2) && BfId < uint32(2 + Step))
                            {
                                BfId = uint32(2 + Step);
                                F.BackfireIntensity = 0.92f;
                            }
                        }
                    }
                    else
                    {
                        const float U = FMath::Clamp(float((Local - 0.078) / 0.77), 0.f, 1.f);
                        if (Local < 0.258)
                        {
                            F.ShiftPhase = uint8(TourSound::EShiftPhase::DownshiftSync);
                            F.ShiftPhaseProgress = float((Local - 0.078) / 0.18);
                        }
                        F.ClutchEngagement = 1.f;
                        F.Throttle = 0.f; F.EngineThrottleActual = 0.f;
                        F.EngineTorqueNorm = 0.04f; F.SignedDrivelineTorqueNorm = -0.65f;
                        F.Rpm = FMath::Lerp(Car.RedlineRpm * 0.88f, Car.RedlineRpm * 0.60f, U);
                    }
                }
            }
            else
            {
                // State 4 (12.0-16.0 s): Neutral open-clutch rev blips (12.0-13.8 s) vs 3rd->4th loaded corner-exit pull (13.8-16.0 s)
                const double St = T - 12.0;
                if (St < 1.80)
                {
                    F.Gear = 0;
                    F.SpeedKph = 0.f;
                    F.ClutchEngagement = 0.f;
                    F.SignedDrivelineTorqueNorm = 0.f;
                    F.ForwardG = 0.f;
                    float BlipU = 0.f;
                    float Thr = 0.f;
                    if (St >= 0.25 && St < 0.75)
                    {
                        const float U = float((St - 0.25) / 0.50);
                        BlipU = FMath::Sin(U * UE_PI) * 0.58f;
                        Thr = (U < 0.52f) ? 0.75f : 0.f;
                    }
                    else if (St >= 1.00 && St < 1.65)
                    {
                        const float U = float((St - 1.00) / 0.65);
                        BlipU = FMath::Sin(U * UE_PI) * 0.85f;
                        Thr = (U < 0.52f) ? 0.95f : 0.f;
                    }
                    F.Rpm = Car.IdleRpm + Span * BlipU;
                    F.Throttle = Thr; F.EngineThrottleActual = Thr;
                    F.EngineTorqueNorm = 0.10f + 0.18f * Thr;
                    if (Car.bTurbo) F.TurboBoost = 0.12f * Thr;
                }
                else
                {
                    const double Et = St - 1.80; // 2.20 s corner exit pull (3rd -> 4th)
                    if (Et < 1.05)
                    {
                        const float U = float(Et / 1.05);
                        F.Gear = 3;
                        F.SpeedKph = 115.f + 58.f * U;
                        F.Rpm = FMath::Lerp(Car.RedlineRpm * 0.54f, Car.RedlineRpm * 0.95f, U);
                        F.RpmRatePerSec = (Car.RedlineRpm * 0.41f) / 1.05f;
                        F.Throttle = FMath::Clamp(0.45f + 0.55f * U, 0.45f, 1.f);
                        F.EngineThrottleActual = F.Throttle;
                        F.EngineTorqueNorm = FMath::Clamp(0.58f + 0.38f * U, 0.f, 1.f);
                        F.SignedDrivelineTorqueNorm = F.EngineTorqueNorm * 0.94f;
                        F.ForwardG = 0.76f;
                        if (Car.bTurbo) F.TurboBoost = FMath::SmoothStep(0.05f, 0.50f, U);
                    }
                    else if (Et < 1.05 + double(Car.CutDurS))
                    {
                        const float U = float((Et - 1.05) / double(Car.CutDurS));
                        F.Gear = 3; F.SpeedKph = 173.f;
                        F.Rpm = FMath::Lerp(Car.RedlineRpm * 0.95f, Car.RedlineRpm * 0.72f, U);
                        F.ShiftPhase = uint8(TourSound::EShiftPhase::UpshiftCut);
                        F.ShiftPhaseProgress = U;
                        F.PhysicsShiftCut = 1.f;
                        F.Throttle = 0.f; F.EngineThrottleActual = 0.f;
                        F.EngineTorqueNorm = 0.f; F.SignedDrivelineTorqueNorm = 0.f;
                        if (Car.bTurbo) F.TurboBoost = 0.80f;
                    }
                    else
                    {
                        if (ShiftCnt < 8u) ShiftCnt = 8u;
                        const float Post = float(Et - (1.05 + double(Car.CutDurS)));
                        const float U = FMath::Clamp(Post / 1.11f, 0.f, 1.f);
                        F.Gear = 4; F.SpeedKph = 173.f + 45.f * U;
                        F.Rpm = FMath::Lerp(Car.RedlineRpm * 0.72f, Car.RedlineRpm * 0.96f, U);
                        F.ShaftRpm = Car.RedlineRpm * 0.70f;
                        F.RpmRatePerSec = (Car.RedlineRpm * 0.24f) / 1.11f;
                        if (Post < 0.060f)
                        {
                            F.ShiftPhase = uint8(TourSound::EShiftPhase::UpshiftEngage);
                            F.ShiftPhaseProgress = Post / 0.060f;
                        }
                        F.Throttle = 1.f; F.EngineThrottleActual = 1.f;
                        F.EngineTorqueNorm = 0.96f; F.SignedDrivelineTorqueNorm = 0.92f;
                        F.ForwardG = 0.70f;
                        if (Car.bTurbo) F.TurboBoost = 0.96f;
                    }
                }
            }
            F.ShiftEventCounter = ShiftCnt;
            F.BackfireEventId = BfId;
        };

        for (int32 C = 0; C < 5; ++C)
        {
            const FRedesignCar& Car = Gt3Cars[C];
            for (int32 Persp = 0; Persp < 2; ++Persp)
            {
                const float HoodVal = (Persp == 1) ? 1.f : 0.f;
                const FString WavName = FString::Printf(TEXT("%s_%s_16s.wav"), Car.Slug, (Persp == 1) ? TEXT("hood") : TEXT("chase"));
                const FString FullPath = FPaths::Combine(RedesignDir, WavName);

                TourSound::FVoice Voice(Rate);
                TourSound::FFrame Frame;
                uint32 ShiftCnt = 0u, BfId = 0u;
                constexpr int32 Total = 16 * Rate;
                TArray<int16> Pcm;
                Pcm.Reserve(Total * 2);
                float Buffer[Block * 2];
                float Peak = 0.f;
                double SumSq = 0., Sum = 0.;
                bool bFinite = true;
                for (int32 At = 0; At < Total; At += Block)
                {
                    const int32 Chunk = FMath::Min(Block, Total - At);
                    const double T = double(At) / double(Rate);
                    Script16s(Car, HoodVal, Frame, T, ShiftCnt, BfId);
                    Voice.Render(Frame, Buffer, Chunk);
                    for (int32 I = 0; I < Chunk; ++I)
                    {
                        const float L = Buffer[I * 2], R = Buffer[I * 2 + 1];
                        bFinite &= FMath::IsFinite(L) && FMath::IsFinite(R);
                        Peak = FMath::Max(Peak, FMath::Max(FMath::Abs(L), FMath::Abs(R)));
                        SumSq += double(L) * L + double(R) * R;
                        Sum += double(L) + double(R);
                        Pcm.Add(int16(FMath::RoundToInt(FMath::Clamp(L, -1.f, 1.f) * 32767.f)));
                        Pcm.Add(int16(FMath::RoundToInt(FMath::Clamp(R, -1.f, 1.f) * 32767.f)));
                    }
                }
                const double Rms = FMath::Sqrt(SumSq / (2. * double(Total)));
                const double Dc = FMath::Abs(Sum / (2. * double(Total)));
                TourAudioBench::WriteWav(FullPath, Pcm, Rate);
                TestTrue(FString::Printf(TEXT("Redesign 16s Audition %s finite, pk<0.885 (%.4f), |dc|<0.002 (%.6f), rms>0.03 (%.4f)"),
                    *WavName, Peak, Dc, Rms),
                    bFinite && Peak < 0.885f && Dc < 0.002 && Rms > 0.03);
                AddInfo(FString::Printf(TEXT("Redesign 16s Audition %s -> %s (pk=%.4f, rms=%.4f, dc=%.6f)"),
                    *WavName, *FullPath, Peak, Rms, Dc));
            }
        }
    }

    // 10. Stage 1 full-load 8-bus + mixed-GT3 7-rival (V10 + Flat-6 + SU7) + impacts + 4-scrape CPU & metering benchmark (< 0.5 ms / 512 frames).
    {
        TourSound::FVoice BenchVoice(Rate);
        TourSound::FFrame F;
        F.Profile = TourSound::EVehicleProfile::GT3_Flat6;
        F.Master = 1.f; F.Engine = 1.f; F.Rivals = 1.f; F.Tires = 1.f; F.Brakes = 1.f;
        F.Impacts = 0.90f; F.Wind = 1.f; F.Ambience = 1.f; F.StartLights = 0.85f;
        F.Far = 0.5f;
        F.SpeedKph = 248.f; F.Rpm = 8800.f; F.RedlineRpm = 9250.f; F.Gear = 5; F.Throttle = 1.f; F.ForwardG = 0.72f;
        F.bPhysicsGearbox = true;
        for (int32 W = 0; W < 4; ++W) F.Road.AddWheel(1.f, 0.11f, 0.35f, 0.f, 0.45f, 0.06f);
        F.NumRivals = TourSound::MaxRivals;
        for (int32 R = 0; R < TourSound::MaxRivals; ++R)
        {
            TourSound::FRivalFrame& RF = F.RivalSlots[R];
            RF = {};
            RF.CarIndex = R + 1;
            if (R == 3)
                RF.Profile = TourSound::EVehicleProfile::EV_SU7Ultra;
            else if (R % 2 == 0)
                RF.Profile = TourSound::EVehicleProfile::GT3_V10;
            else
                RF.Profile = TourSound::EVehicleProfile::GT3_Flat6;
            RF.DistanceM = 6.f + 9.f * float(R);
            RF.Pan = (R % 2) ? 0.65f : -0.65f;
            RF.FrontDot = 0.4f;
            RF.ExhaustDot = 0.8f;
            RF.RadialVelMps = (R % 2) ? -14.f : 18.f;
            RF.SpeedKph = 240.f;
            RF.Rpm = (RF.Profile == TourSound::EVehicleProfile::GT3_Flat6) ? (8400.f + 140.f * float(R)) : (7200.f + 120.f * float(R));
            RF.RedlineRpm = (RF.Profile == TourSound::EVehicleProfile::GT3_Flat6) ? 9250.f : 8600.f;
            RF.Gear = 5;
            RF.Throttle = 0.95f;
            RF.bPhysicsGearbox = true;
            RF.MotorRpm = 19000.f;
            RF.MotorLoad = 0.88f;
            RF.TireScrub = (R < 2) ? 0.65f : 0.f;
            RF.Kerb = (R == 0) ? 0.5f : 0.f;
        }
        F.ScrapeContacts[0] = {TourSound::EImpactMaterial::HardBarrier, 0.55f, 40.f, -0.85f, 2.f, true};
        F.ScrapeContacts[2] = {TourSound::EImpactMaterial::CarToCar, 0.45f, 18.f, 0.65f, 2.5f, true};

        float Buffer[Block * 2];
        for (int32 B = 0; B < 24; ++B) BenchVoice.Render(F, Buffer, Block);

        constexpr int32 BenchBlocks = 400;
        double TotalSec = 0.;
        float Peak = 0.f;
        bool bFinite = true;
        uint32 NextEvId = 1;
        for (int32 B = 0; B < BenchBlocks; ++B)
        {
            if (B % 40 == 0)
            {
                F.NumImpacts = 1;
                F.ImpactEvents[0] = {NextEvId++, TourSound::EImpactMaterial::CarToCar, 0.72f, (B % 80 == 0) ? -0.7f : 0.7f, 5.f, 0.45f};
            }
            const double T0 = FPlatformTime::Seconds();
            BenchVoice.Render(F, Buffer, Block);
            TotalSec += FPlatformTime::Seconds() - T0;
            for (float X : Buffer)
            {
                bFinite &= FMath::IsFinite(X);
                Peak = FMath::Max(Peak, FMath::Abs(X));
            }
        }
        const double MeanMs = TotalSec * 1000.0 / double(BenchBlocks);
        const TourSound::FAudioMetersSnapshot Snap = BenchVoice.GetBusMetersSnapshot();
        TestTrue(TEXT("Stage1 8-bus + 7-rival + impacts + scrapes stays finite and under peak ceiling"),
            bFinite && Peak < 0.90f && Snap.ActiveRivals == 7 && Snap.ActiveHeroRivals == 4);
        TestTrue(FString::Printf(TEXT("Stage1 8-bus + 7-rival + impacts + scrapes + metering stays under 0.5 ms/512 frames (%.3f ms)"), MeanMs),
            MeanMs < 0.5);
        AddInfo(FString::Printf(TEXT("Stage1 8-Bus Bench: %.3f ms/512 frames (snapshot avg %.1f us, pk %.1f us) | Master %.1f LUFS pk %.4f lim %.2f | Ego %.1f Riv %.1f Tire %.1f Brk %.1f Imp %.1f Wind %.1f Amb %.1f LUFS"),
            MeanMs, Snap.AvgBlockCpuUs, Snap.PeakBlockCpuUs,
            Snap.Master.MomentaryLufs, Peak, Snap.MasterLimiterGain,
            Snap.Bus[0].MomentaryLufs, Snap.Bus[1].MomentaryLufs, Snap.Bus[2].MomentaryLufs,
            Snap.Bus[3].MomentaryLufs, Snap.Bus[4].MomentaryLufs, Snap.Bus[5].MomentaryLufs,
            Snap.Bus[6].MomentaryLufs));
    }
    return true;
}
#endif
