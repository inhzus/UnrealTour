#include "TourTire.h"
#include "UltraDrive.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Production integration acceptance for the canonical TourTire module:
// persistent state plumbing through TourUltra::Step, calibrated compatibility,
// lateral relaxation transients, surface overrides, thermal telemetry and the
// optional FrictionEllipse/longitudinal-transient mode. Module-level tire and
// brake physics are covered by TireModelV2/TireThermalState/Braking/TireBrakeSim.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTireProductionTest,"UnrealTour.Drive.TireProduction",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourTireProductionTest::RunTest(const FString&)
{
    using namespace TourTire;
    const auto Print=[](const FString& Text){ UE_LOG(LogTemp,Display,TEXT("TOUR TIREPROD %s"),*Text); };
    const auto Deg=[](double D){ return FMath::DegreesToRadians(D); };

    // 1. Compatibility and persistent state plumbing.
    {
        const double Speed=30.;
        TourUltra::FContact C[4];
        for (int32 I=0; I<4; ++I)
        {
            C[I]=TourUltra::FContact{};
            C[I].LoadN=4000.;
            C[I].SpeedMps=Speed;
            C[I].SlipAngleRad=Deg(2.);
            C[I].Asphalt=true;
            C[I].GripScale=1.;
            C[I].MeanGripN=-1.;
        }
        TourUltra::FBattery PA,PB;
        TourUltra::FVehicleState VS;
        VS.ResetCompat();
        const auto Stateless=TourUltra::Step(C,Speed,0.,0.,PA,1./120.);
        const auto First=TourUltra::Step(C,Speed,0.,0.,PB,&VS,1./120.);
        TestTrue(TEXT("First stateful step matches stateless compatibility"),
            FMath::Abs(Stateless.Wheel[0].LateralN-First.Wheel[0].LateralN)<1e-6);
        TestTrue(TEXT("Persistent tire state initialises"),
            VS.Tire[0].bInitialized&&FMath::IsFinite(VS.Tire[0].TreadC)&&FMath::IsFinite(VS.Tire[0].PressureKPa));
        // Lateral relaxation lags a step then converges to the steady force.
        C[0].SlipAngleRad=Deg(5.);
        TourUltra::FBattery PC;
        const auto Steady=TourUltra::Step(C,Speed,0.,0.,PC,1./120.);
        auto Lag=TourUltra::Step(C,Speed,0.,0.,PB,&VS,1./120.);
        const double FirstFy=Lag.Wheel[0].LateralN;
        for (int32 K=0; K<120; ++K) Lag=TourUltra::Step(C,Speed,0.,0.,PB,&VS,1./120.);
        Print(FString::Printf(TEXT("relax steady=%.2f first=%.2f settled=%.2f temp=%.2f mu=%.4f"),
            Steady.Wheel[0].LateralN,FirstFy,Lag.Wheel[0].LateralN,Lag.Wheel[0].TempC,Lag.Wheel[0].MuScale));
        TestTrue(TEXT("Lateral relaxation lags a slip step"),
            FMath::Abs(FirstFy)<FMath::Abs(Steady.Wheel[0].LateralN)-1.&&FMath::Abs(FirstFy)>1.);
        TestTrue(TEXT("Relaxation converges to the steady force"),
            FMath::Abs(Lag.Wheel[0].LateralN-Steady.Wheel[0].LateralN)<5.);
        TestTrue(TEXT("Tire telemetry is finite and physical"),
            FMath::IsFinite(Lag.Wheel[0].TempC)&&FMath::IsFinite(Lag.Wheel[0].Wear)&&
            Lag.Wheel[0].MuScale>0.&&Lag.Wheel[0].MuScale<=1.001);
        // Stateless path stays exactly steady-state for repeated calls.
        TourUltra::FBattery P1,P2;
        const auto Rep=TourUltra::Step(C,Speed,0.,0.,P1,1./120.);
        const auto Rep2=TourUltra::Step(C,Speed,0.,0.,P2,1./120.);
        TestTrue(TEXT("Stateless compatibility calls are repeatable"),
            FMath::Abs(Rep.Wheel[0].LateralN-Rep2.Wheel[0].LateralN)<1e-9);
    }

    // 2. Surface override ordering in production.
    {
        TourUltra::FContact C[4];
        for (int32 I=0; I<4; ++I)
        {
            C[I]=TourUltra::FContact{};
            C[I].LoadN=4000.;
            C[I].SpeedMps=30.;
            C[I].SlipAngleRad=Deg(5.);
            C[I].Asphalt=true;
            C[I].GripScale=1.;
            C[I].MeanGripN=-1.;
        }
        auto GripFor=[&](int32 Kind)
        {
            TourUltra::FContact Sample[4];
            for (int32 I=0; I<4; ++I) { Sample[I]=C[I]; Sample[I].SurfaceKind=Kind; }
            TourUltra::FBattery P;
            return TourUltra::Step(Sample,30.,0.,0.,P,1./120.).Wheel[0].GripN;
        };
        const double Dry=GripFor(int32(ESurface::DryAsphalt));
        const double Kerb=GripFor(int32(ESurface::Kerb));
        const double Wet=GripFor(int32(ESurface::WetAsphalt));
        const double Gravel=GripFor(int32(ESurface::Gravel));
        const double Grass=GripFor(int32(ESurface::Grass));
        Print(FString::Printf(TEXT("surface dry=%.1f kerb=%.1f wet=%.1f gravel=%.1f grass=%.1f"),
            Dry,Kerb,Wet,Gravel,Grass));
        TestTrue(TEXT("Production surface ordering"),Dry>Kerb&&Kerb>Wet&&Wet>Gravel&&Gravel>Grass);
        TestTrue(TEXT("Production grass/dry ratio preserved"),
            FMath::Abs(Grass/Dry-.50/1.22)<1e-6);
        TourUltra::FBattery PW;
        TourUltra::FContact WetC[4];
        for (int32 I=0; I<4; ++I) { WetC[I]=C[I]; WetC[I].SurfaceKind=int32(ESurface::WetAsphalt); }
        const auto WetOut=TourUltra::Step(WetC,30.,0.,0.,PW,1./120.);
        TestTrue(TEXT("Wet surface lowers production grip"),WetOut.Wheel[0].GripN<Dry*.8&&WetOut.Wheel[0].GripN>1.);
    }

    // 3. Optional FrictionEllipse mode and longitudinal transient.
    {
        const double Speed=30.;
        TourUltra::FContact C[4];
        for (int32 I=0; I<4; ++I)
        {
            C[I]=TourUltra::FContact{};
            C[I].LoadN=4500.;
            C[I].SpeedMps=Speed;
            C[I].SlipAngleRad=Deg(5.);
            C[I].Asphalt=true;
            C[I].GripScale=1.;
            C[I].MeanGripN=-1.;
        }
        TourUltra::FVehicleState VS;
        VS.Combined=TourTire::ECombinedMode::FrictionEllipse;
        VS.bLongitudinalTransient=true;
        TourUltra::FBattery P;
        double MaxUtil=0.,MinFy=1.e9,MaxFy=0.;
        for (int32 K=0; K<60; ++K)
        {
            const auto O=TourUltra::Step(C,Speed,1.,0.,P,&VS,1./60.);
            const auto& W=O.Wheel[0];
            MaxUtil=FMath::Max(MaxUtil,W.CombinedG);
            MinFy=FMath::Min(MinFy,W.LateralN);
            MaxFy=FMath::Max(MaxFy,W.LateralN);
            TestTrue(TEXT("FrictionEllipse production force is finite"),
                FMath::IsFinite(W.Fx)&&FMath::IsFinite(W.LateralN)&&FMath::IsFinite(W.CombinedG));
        }
        Print(FString::Printf(TEXT("ellipse max_util=%.5f fy_range=%.1f..%.1f"),MaxUtil,MinFy,MaxFy));
        TestTrue(TEXT("FrictionEllipse production stays inside the grip circle"),MaxUtil<=1.01);
        TestTrue(TEXT("FrictionEllipse produces lateral force"),MaxFy-MinFy>1.&&MinFy<-100.);
    }

    // 4. Long high-speed straight run keeps the calibrated thermal profile
    // inside the flat grip window and keeps telemetry finite.
    {
        TourUltra::FContact C[4];
        for (int32 I=0; I<4; ++I)
        {
            C[I]=TourUltra::FContact{};
            C[I].LoadN=6000.;
            C[I].SpeedMps=90.;
            C[I].SlipAngleRad=0.;
            C[I].Asphalt=true;
            C[I].GripScale=1.;
            C[I].MeanGripN=-1.;
        }
        TourUltra::FVehicleState VS;
        TourUltra::FBattery P;
        auto Last=TourUltra::Step(C,90.,1.,0.,P,&VS,1./60.);
        for (int32 K=0; K<30*60; ++K) Last=TourUltra::Step(C,90.,1.,0.,P,&VS,1./60.);
        Print(FString::Printf(TEXT("long_run temp=%.2f wear=%.6f mu_scale=%.5f speed=%.1f"),
            Last.Wheel[0].TempC,Last.Wheel[0].Wear,Last.Wheel[0].MuScale,90.));
        TestTrue(TEXT("Long straight tire temperature stays bounded"),
            FMath::IsFinite(Last.Wheel[0].TempC)&&Last.Wheel[0].TempC<110.&&Last.Wheel[0].TempC>25.);
        TestTrue(TEXT("Long straight grip scale stays in the calibrated window"),
            Last.Wheel[0].MuScale>.995&&Last.Wheel[0].MuScale<=1.001);
    }
    return true;
}
#endif
