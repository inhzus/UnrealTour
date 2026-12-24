#include "TourBrakes.h"
#include "TourContact.h"
#include "UltraDrive.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Stage 5 production braking integration acceptance: TourBrakes wired into
// TourUltra::Step (compatibility default preserves the calibrated stop,
// bBrakeV2 enables ABS/fade/bias/lag) and persistent brake telemetry.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeIntegrationTest,"UnrealTour.Drive.BrakeIntegration",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourBrakeIntegrationTest::RunTest(const FString&)
{
    using namespace TourUltra;
    const auto Print=[](const FString& Text){ UE_LOG(LogTemp,Display,TEXT("TOUR BRAKEINT %s"),*Text); };
    const double Dt=1./120.;
    auto Flat=[](FVector,double& Beyond){ Beyond=-1.; return 0.; };
    auto MakeBody=[](double Kph)
    {
        TourContact::FBody B;
        B.X=FVector(0.,0.,.50);
        B.V=FVector(Kph/3.6,0.,0.);
        B.W=FVector::ZeroVector;
        B.R=FQuat::Identity;
        const double M=FSpec::Mass;
        B.Moment=FVector(M*(1.96*1.96+.66*.66)/12.,M*(4.88*4.88+.66*.66)/12.,
            M*(4.88*4.88+1.96*1.96)/12.);
        B.Gravity=-9.81;
        return B;
    };
    struct FResult
    {
        double Distance=0., MaxDisc=0., MinFade=1., MaxAbsScale=1., PeakTemp=0.;
        int32 AbsSteps=0;
    };
    auto RunBrake=[&](FVehicleState* State,double StartKph,bool bTrackTelemetry)
    {
        FResult Out;
        TourContact::FBody Body=MakeBody(StartKph);
        FBattery Pack;
        FVehicleState* VS=State;
        if (!State)
        {
            // True stateless production path (Solve with Vehicle=nullptr).
        }
        const double X0=Body.X.X;
        TourContact::FControls C;
        C.Brake=1.;
        for (int32 K=0; K<1200 && Body.V.X>.05; ++K)
        {
            TourContact::FResult R;
            TourContact::Solve(Body,C,Pack,Dt,8,Flat,
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                R,VS);
            if (bTrackTelemetry)
            {
                for (int32 I=0; I<4; ++I)
                {
                    const auto& W=R.Power.Wheel[I];
                    Out.MaxDisc=FMath::Max(Out.MaxDisc,W.DiscTempC);
                    Out.PeakTemp=FMath::Max(Out.PeakTemp,W.TempC);
                    Out.MinFade=FMath::Min(Out.MinFade,W.BrakeFade);
                    Out.MaxAbsScale=FMath::Max(Out.MaxAbsScale,W.AbsScale);
                    if (W.bAbsActive) ++Out.AbsSteps;
                }
            }
            Body.Advance(R.Force,R.Torque,Dt);
        }
        Out.Distance=Body.X.X-X0;
        return Out;
    };
    auto EnableV2=[](FVehicleState& VS)
    {
        VS.bBrakeV2=true;
        VS.BrakeSpec=TourBrakes::FBrakeSpec();
        TourBrakes::ResetState(VS.BrakeState,VS.BrakeSpec);
        VS.BrakeSpec.InitialDiscC=40.;
    };

    // 1. Compatibility path (default spec) matches the existing stop.
    {
        FVehicleState VS;
        VS.ResetCompat();
        const auto Stateless=RunBrake(nullptr,100.,false);
        const auto Compat=RunBrake(&VS,100.,true);
        Print(FString::Printf(TEXT("compat stateless100_m=%.4f stateful100_m=%.4f max_disc_C=%.2f fade_min=%.4f abs_steps=%d"),
            Stateless.Distance,Compat.Distance,Compat.MaxDisc,Compat.MinFade,Compat.AbsSteps));
        TestTrue(TEXT("Compatibility brake distance in calibrated band"),
            Compat.Distance>31.5&&Compat.Distance<33.0);
        TestTrue(TEXT("Stateful compatibility matches stateless stop"),
            FMath::Abs(Compat.Distance-Stateless.Distance)<.05);
        TestTrue(TEXT("Compatibility handles full-pedal straight stop"),Compat.MaxDisc>=40.&&Compat.MaxDisc<=200.);
    }

    // 2. v2 spec (ABS, thermal fade, pedal curve, release lag) in production.
    {
        FVehicleState VS;
        VS.ResetCompat();
        EnableV2(VS);
        const auto V2=RunBrake(&VS,100.,true);
        Print(FString::Printf(TEXT("v2 stop100_m=%.4f max_disc_C=%.2f peak_tire_C=%.2f fade_min=%.4f max_abs_scale=%.3f abs_steps=%d"),
            V2.Distance,V2.MaxDisc,V2.PeakTemp,V2.MinFade,V2.MaxAbsScale,V2.AbsSteps));
        TestTrue(TEXT("v2 stop finite and inside calibrated tolerance"),
            FMath::IsFinite(V2.Distance)&&V2.Distance>29.&&V2.Distance<37.);
        TestTrue(TEXT("v2 brakes heat the discs and keep fade bounded"),
            V2.MaxDisc>50.&&V2.MinFade<=1.001&&V2.MinFade>0.2);
        TestTrue(TEXT("v2 ABS telemetry is populated"),V2.MaxAbsScale<=1.001&&V2.AbsSteps>0);
    }

    // 3. Repeated v2 stops accumulate brake temperature and fade/recover.
    {
        FVehicleState VS;
        VS.ResetCompat();
        EnableV2(VS);
        double First=0.,Last=0.,PeakDisc=0.,MinFade=1.;
        for (int32 Stop=0; Stop<10; ++Stop)
        {
            const auto R=RunBrake(&VS,100.,true);
            if (Stop==0) First=R.Distance;
            Last=R.Distance;
            PeakDisc=FMath::Max(PeakDisc,R.MaxDisc);
            MinFade=FMath::Min(MinFade,R.MinFade);
            // 2 s cooldown at 60 m/s.
            TourContact::FBody Body=MakeBody(60.);
            FBattery Pack;
            TourContact::FControls C;
            for (int32 K=0; K<240; ++K)
            {
                TourContact::FResult Rc;
                TourContact::Solve(Body,C,Pack,Dt,8,Flat,
                    [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                    Rc,&VS);
                Body.Advance(Rc.Force,Rc.Torque,Dt);
            }
        }
        Print(FString::Printf(TEXT("v2 repeated stops first_m=%.3f last_m=%.3f peak_disc_C=%.2f min_fade=%.4f"),
            First,Last,PeakDisc,MinFade));
        TestTrue(TEXT("Repeated stops heat the brakes"),PeakDisc>120.&&PeakDisc<=1400.);
        TestTrue(TEXT("Repeated stops stay finite and valid"),
            FMath::IsFinite(First)&&FMath::IsFinite(Last)&&Last>First&&Last<45.);
        TestTrue(TEXT("Repeated stops reduce fade factor"),MinFade<1.&&MinFade>0.2);
        // Long cooldown recovers fade (180 s at 35 m/s).
        TourContact::FBody Body=MakeBody(35.);
        FBattery Pack;
        TourContact::FControls C;
        for (int32 K=0; K<180*120; ++K)
        {
            TourContact::FResult Rc;
            TourContact::Solve(Body,C,Pack,Dt,8,Flat,
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                Rc,&VS);
            Body.Advance(Rc.Force,Rc.Torque,Dt);
        }
        const double Recovered=TourBrakes::FadeFactor(VS.BrakeState.DiscTempC[0],VS.BrakeSpec);
        Print(FString::Printf(TEXT("cooldown disc_C=%.2f fade=%.4f"),VS.BrakeState.DiscTempC[0],Recovered));
        TestTrue(TEXT("Cooldown recovers fade"),Recovered>=MinFade-.001&&Recovered>.95);
    }

    // 4. Brake telemetry is finite in the stateless path too.
    {
        FContact C[4];
        for (int32 I=0; I<4; ++I)
        {
            C[I]=FContact{};
            C[I].LoadN=4000.;
            C[I].SpeedMps=20.;
            C[I].Asphalt=true;
            C[I].GripScale=1.;
        }
        FBattery Pack;
        const auto O=Step(C,20.,0.,1.,Pack,1./120.);
        TestTrue(TEXT("Stateless brake telemetry is finite"),
            FMath::IsFinite(O.Wheel[0].DiscTempC)&&FMath::IsFinite(O.Wheel[0].BrakeFade)&&
            O.Wheel[0].AbsScale>=0.&&O.Wheel[0].AbsScale<=1.001&&
            FMath::IsFinite(O.BrakePressureFront)&&O.BrakeRegenEnergyJ>=0.);
        TestTrue(TEXT("Stateless full brake keeps force identity"),
            FMath::Abs(O.DriveN-O.BrakeN-O.RollingN-
                (O.Wheel[0].Fx+O.Wheel[1].Fx+O.Wheel[2].Fx+O.Wheel[3].Fx))<.01);
    }
    return true;
}
#endif
