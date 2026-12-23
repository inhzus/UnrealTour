#include "TourAssists.h"
#include "TourDrivetrain.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Stage 7 acceptance: mode presets, torque-cut traction control, ESC yaw and
// sideslip correction with brake-based vectoring, launch ramp/abort and an
// exactly neutral Off mode. Prints TOUR ASSISTS rows.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAssistsTest,"UnrealTour.Drive.Assists",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourAssistsTest::RunTest(const FString&)
{
    using namespace TourAssists;
    using TourDrivetrain::EDriveMode;
    const auto Print=[](const FString& Text){ UE_LOG(LogTemp,Display,TEXT("TOUR ASSISTS %s"),*Text); };
    const double Dt=1./120.;

    // 1. Mode presets and ordering.
    {
        const FConfig Off=FConfig::ForMode(EDriveMode::Off);
        const FConfig Comfort=FConfig::ForMode(EDriveMode::Comfort);
        const FConfig Sport=FConfig::ForMode(EDriveMode::Sport);
        const FConfig Race=FConfig::ForMode(EDriveMode::Race);
        const FConfig Wet=FConfig::ForMode(EDriveMode::Wet);
        Print(FString::Printf(TEXT("modes tc=[%.2f %.2f %.2f %.2f %.2f] esc=[%.2f %.2f %.2f %.2f %.2f] vec=[%.2f %.2f %.2f %.2f %.2f]"),
            Wet.TcLevel,Comfort.TcLevel,Sport.TcLevel,Race.TcLevel,Off.TcLevel,
            Wet.EscLevel,Comfort.EscLevel,Sport.EscLevel,Race.EscLevel,Off.EscLevel,
            Wet.VectorLevel,Comfort.VectorLevel,Sport.VectorLevel,Race.VectorLevel,Off.VectorLevel));
        TestTrue(TEXT("TC level ordering Wet>Comfort>Sport>Race>Off"),
            Wet.TcLevel>Comfort.TcLevel&&Comfort.TcLevel>Sport.TcLevel&&Sport.TcLevel>Race.TcLevel&&Race.TcLevel>Off.TcLevel&&Off.TcLevel==0.);
        TestTrue(TEXT("ESC level ordering Wet>Comfort>Sport>Race>Off"),
            Wet.EscLevel>Comfort.EscLevel&&Comfort.EscLevel>Sport.EscLevel&&Sport.EscLevel>Race.EscLevel&&Race.EscLevel>Off.EscLevel&&Off.EscLevel==0.);
        TestTrue(TEXT("Vector level ordering Wet>Comfort>Sport>Race>Off"),
            Wet.VectorLevel>Comfort.VectorLevel&&Comfort.VectorLevel>Sport.VectorLevel&&
            Sport.VectorLevel>Race.VectorLevel&&Race.VectorLevel>Off.VectorLevel&&Off.VectorLevel==0.);
        TestTrue(TEXT("Target slip ordering Wet<Comfort<Sport<Race"),
            Wet.TcTargetSlipRatio<Comfort.TcTargetSlipRatio&&Comfort.TcTargetSlipRatio<Sport.TcTargetSlipRatio&&
            Sport.TcTargetSlipRatio<Race.TcTargetSlipRatio);
        TestTrue(TEXT("Launch enabled on Comfort/Sport/Race, not Wet/Off"),
            Comfort.LaunchLevel>0.&&Sport.LaunchLevel>0.&&Race.LaunchLevel>0.&&Wet.LaunchLevel==0.&&Off.LaunchLevel==0.);
        TestTrue(TEXT("Mode tags are stored"),Off.Mode==int32(EDriveMode::Off)&&Wet.Mode==int32(EDriveMode::Wet));
    }

    // 2. Off mode is exactly neutral under extreme inputs.
    {
        FState S;
        FConfig C=FConfig::ForMode(EDriveMode::Off);
        FInput In;
        In.SpeedMps=40.;
        In.SteerRad=.4;
        In.YawRateRad=-.5;
        In.SideslipRad=.25;
        In.Throttle=1.;
        In.Dt=Dt;
        for (int32 I=0; I<4; ++I) In.WheelSlipRatio[I]=.5;
        auto O=Step(S,C,In);
        for (int32 K=0; K<60; ++K) O=Step(S,C,In);
        TestTrue(TEXT("Off mode has zero drive cut and neutral launch"),
            O.DriveCut[0]==0.&&O.DriveCut[1]==0.&&O.DriveCut[2]==0.&&O.DriveCut[3]==0.&&
            O.LaunchScale==1.&&O.YawMomentRequestNm==0.);
        TestTrue(TEXT("Off mode has zero brake delta and flags"),
            O.BrakeDeltaNm[0]==0.&&O.BrakeDeltaNm[1]==0.&&O.BrakeDeltaNm[2]==0.&&O.BrakeDeltaNm[3]==0.&&
            !O.bTcActive&&!O.bEscActive&&!O.bLaunchActive);
        const auto H=O.ToHandshake();
        TestTrue(TEXT("Off handshake is neutral"),H.LaunchScale==1.&&H.YawMomentRequestNm==0.&&H.DriveCut[0]==0.&&H.BrakeDeltaNm[0]==0.);
    }

    // 3. Yaw-rate target and understeer gradient.
    {
        FConfig C=FConfig::ForMode(EDriveMode::Race);
        TestTrue(TEXT("Zero steer gives zero yaw target"),YawRateTarget(30.,0.,C)==0.);
        TestTrue(TEXT("Positive steer gives positive target"),YawRateTarget(30.,.05,C)>0.);
        TestTrue(TEXT("Understeer gradient reduces high-speed target"),
            YawRateTarget(40.,.05,C)<YawRateTarget(15.,.05,C)*40./15.);
        Print(FString::Printf(TEXT("yaw_target 30mps=%.4f rad_s"),YawRateTarget(30.,.05,C)));
    }

    // 4. Traction control: slew-limited cut, release, brake/speed gates.
    {
        FConfig C=FConfig::ForMode(EDriveMode::Sport);
        FState S;
        FInput In;
        In.SpeedMps=20.;
        In.Throttle=1.;
        In.Dt=Dt;
        In.bDrivenWheel[0]=false;
        In.bDrivenWheel[1]=false;
        for (int32 I=0; I<4; ++I) In.WheelSlipRatio[I]=.20;
        double MaxStep=0.,Prev=0.;
        FOutput O;
        for (int32 K=0; K<60; ++K)
        {
            O=Step(S,C,In);
            MaxStep=FMath::Max(MaxStep,FMath::Abs(O.TcCut-Prev));
            Prev=O.TcCut;
        }
        Print(FString::Printf(TEXT("tc cut=%.3f max_step=%.4f events=%d front_cut=%.3f"),
            O.TcCut,MaxStep,S.TcEvents,O.DriveCut[0]));
        TestTrue(TEXT("TC cuts driven wheels on slip exceedance"),O.TcCut>.1&&O.TcCut<=C.TcMaxCut&&O.bTcActive);
        TestTrue(TEXT("TC slew rate is bounded"),MaxStep<=C.TcSlewUpPerS*Dt+1e-6);
        TestTrue(TEXT("Non-driven wheels stay uncut"),O.DriveCut[0]==0.&&O.DriveCut[1]==0.);
        // Recovery above target reduces the cut.
        In.WheelSlipRatio[2]=In.WheelSlipRatio[3]=0.;
        for (int32 K=0; K<120; ++K) O=Step(S,C,In);
        TestTrue(TEXT("TC releases when slip recovers"),O.TcCut<.02&&!O.bTcActive);
        // Brake disables TC even with slip.
        In.WheelSlipRatio[2]=In.WheelSlipRatio[3]=.2;
        In.Brake=.2;
        for (int32 K=0; K<20; ++K) O=Step(S,C,In);
        TestTrue(TEXT("Braking disables traction cut"),O.TcCut==0.);
        In.Brake=0.;
        In.SpeedMps=1.;
        for (int32 K=0; K<20; ++K) O=Step(S,C,In);
        TestTrue(TEXT("Low-speed gate disables traction cut"),O.TcCut==0.);
    }

    // 5. ESC yaw/sideslip correction, saturation and brake vectoring.
    {
        FConfig C=FConfig::ForMode(EDriveMode::Comfort);
        FState S;
        FInput In;
        In.SpeedMps=30.;
        In.SteerRad=.05;
        In.Throttle=.8;
        In.Dt=Dt;
        // Yaw rate zero: understeer error positive -> positive right-turn moment.
        FOutput O;
        for (int32 K=0; K<30; ++K) O=Step(S,C,In);
        Print(FString::Printf(TEXT("esc understeer moment=%.1f target=%.4f err=%.4f brake=[%.1f %.1f %.1f %.1f]"),
            O.YawMomentRequestNm,O.YawRateTargetRad,O.YawRateErrorRad,
            O.BrakeDeltaNm[0],O.BrakeDeltaNm[1],O.BrakeDeltaNm[2],O.BrakeDeltaNm[3]));
        TestTrue(TEXT("Understeer requests positive yaw moment"),O.YawMomentRequestNm>0.&&O.bEscActive);
        TestTrue(TEXT("Positive yaw moment brakes right wheels only"),
            O.BrakeDeltaNm[1]>0.&&O.BrakeDeltaNm[3]>0.&&O.BrakeDeltaNm[0]==0.&&O.BrakeDeltaNm[2]==0.);
        TestTrue(TEXT("ESC yaw moment is bounded"),FMath::Abs(O.YawMomentRequestNm)<=C.EscMaxYawMomentNm+1e-6);
        // Sideslip-only event with yaw on target -> negative (corrective) moment.
        FConfig CR=FConfig::ForMode(EDriveMode::Race);
        FState SR;
        FInput IR;
        IR.SpeedMps=30.;
        IR.SteerRad=.05;
        IR.YawRateRad=YawRateTarget(30.,.05,CR);
        IR.SideslipRad=.15;
        IR.Throttle=.8;
        IR.Dt=Dt;
        FOutput OR;
        for (int32 K=0; K<80; ++K) OR=Step(SR,CR,IR);
        Print(FString::Printf(TEXT("esc sideslip moment=%.1f cut=%.3f"),OR.YawMomentRequestNm,OR.TcCut));
        TestTrue(TEXT("Positive sideslip requests positive corrective moment"),OR.YawMomentRequestNm>0.);
        TestTrue(TEXT("Oversteer also trims drive torque"),OR.DriveCut[2]>0.);
        // Make sure brake vectoring mirrors for negative moment.
        const bool bBrakesRight=OR.BrakeDeltaNm[1]>0.&&OR.BrakeDeltaNm[3]>0.&&OR.BrakeDeltaNm[0]==0.&&OR.BrakeDeltaNm[2]==0.;
        TestTrue(TEXT("Positive sideslip yaw moment brakes right wheels"),bBrakesRight||OR.YawMomentRequestNm==0.);
        // Deadband: small yaw error and zero sideslip -> no intervention.
        FConfig CD=FConfig::ForMode(EDriveMode::Race);
        FState SD;
        FInput ID;
        ID.SpeedMps=30.;
        ID.SteerRad=.01;
        ID.YawRateRad=YawRateTarget(30.,.01,CD);
        ID.Dt=Dt;
        FOutput OD;
        for (int32 K=0; K<60; ++K) OD=Step(SD,CD,ID);
        TestTrue(TEXT("ESC stays idle inside the deadband"),FMath::Abs(OD.YawMomentRequestNm)<1e-9&&!OD.bEscActive);
    }

    // 6. Launch ramp, repeatability and abort.
    {
        FConfig C=FConfig::ForMode(EDriveMode::Race);
        auto RunLaunch=[](const FConfig& Cfg,bool bArmed,double Slip)
        {
            FState S;
            FInput In;
            In.Throttle=1.;
            In.Dt=1./120.;
            In.bLaunchArmed=bArmed;
            for (int32 I=0; I<4; ++I) In.WheelSlipRatio[I]=Slip;
            FOutput O;
            for (int32 K=0; K<30; ++K)
            {
                In.SpeedMps=K*.05;
                O=Step(S,Cfg,In);
            }
            return O;
        };
        const auto A=RunLaunch(C,true,0.);
        const auto B=RunLaunch(C,true,0.);
        const auto Unarmed=RunLaunch(C,false,0.);
        const auto Off=RunLaunch(FConfig::ForMode(EDriveMode::Off),true,.5);
        Print(FString::Printf(TEXT("launch scale=%.4f repeat=%.5f unarmed=%.4f off=%.4f"),A.LaunchScale,FMath::Abs(A.LaunchScale-B.LaunchScale),Unarmed.LaunchScale,Off.LaunchScale));
        TestTrue(TEXT("Armed launch ramps torque scale"),A.LaunchScale>=C.LaunchInitialScale&&A.LaunchScale<1.&&A.bLaunchActive);
        TestTrue(TEXT("Launch ramp is deterministic"),FMath::Abs(A.LaunchScale-B.LaunchScale)<1e-9);
        TestTrue(TEXT("Unarmed launch is inert"),FMath::Abs(Unarmed.LaunchScale-1.)<1e-9&&!Unarmed.bLaunchActive);
        TestTrue(TEXT("Off mode launch is inert"),Off.LaunchScale==1.&&!Off.bLaunchActive);
        FState SA;
        FInput IA;
        IA.Throttle=1.;
        IA.Dt=Dt;
        IA.SpeedMps=.5;
        IA.bLaunchArmed=true;
        for (int32 I=0; I<4; ++I) IA.WheelSlipRatio[I]=.6;
        FOutput OA;
        for (int32 K=0; K<40; ++K) OA=Step(SA,C,IA);
        TestTrue(TEXT("Sustained launch overslip aborts"),SA.LaunchAborts>=1&&!OA.bLaunchActive&&OA.LaunchScale==1.);
        TestTrue(TEXT("Aborted launch latches"),SA.bLaunchAborted&&SA.LaunchAborts>=1);
        // Completed launch deactivates above end speed.
        FState SE;
        FInput IE;
        IE.Throttle=1.;
        IE.Dt=Dt;
        IE.bLaunchArmed=true;
        IE.SpeedMps=0.;
        FOutput OE;
        for (int32 K=0; K<20; ++K) OE=Step(SE,C,IE);
        IE.SpeedMps=35.;
        OE=Step(SE,C,IE);
        TestTrue(TEXT("Launch completes above end speed"),!OE.bLaunchActive&&OE.LaunchScale==1.);
    }
    return true;
}
#endif
