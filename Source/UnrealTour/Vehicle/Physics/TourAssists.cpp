#include "TourAssists.h"
#include "TourDrivetrain.h"

namespace TourAssists
{
namespace
{
inline double FiniteOr(double V,double Fallback) { return FMath::IsFinite(V) ? V : Fallback; }
inline double Clamp(double V,double Lo,double Hi) { return FMath::Clamp(FiniteOr(V,Lo),Lo,Hi); }
}

FConfig FConfig::ForMode(TourDrivetrain::EDriveMode Mode)
{
    const TourDrivetrain::FDriveModeConfig P=TourDrivetrain::Preset(Mode);
    FConfig C;
    C.Mode=int32(Mode);
    C.TcLevel=P.TcLevel;
    C.TcTargetSlipRatio=P.TcTargetSlipRatio;
    C.VectorLevel=P.VectorLevel;
    C.LaunchLevel=P.bLaunchEnabled ? 1. : 0.;
    C.LaunchInitialScale=P.LaunchInitialScale;
    C.LaunchRampSeconds=P.LaunchRampSeconds;
    C.LaunchAbortSlipRatio=P.LaunchAbortSlipRatio;
    switch (Mode)
    {
    case TourDrivetrain::EDriveMode::Comfort: C.EscLevel=.80; break;
    case TourDrivetrain::EDriveMode::Sport: C.EscLevel=.45; break;
    case TourDrivetrain::EDriveMode::Race: C.EscLevel=.20; break;
    case TourDrivetrain::EDriveMode::Wet: C.EscLevel=.95; break;
    case TourDrivetrain::EDriveMode::Off:
    default: C.EscLevel=0.; C.TcLevel=0.; C.VectorLevel=0.; C.LaunchLevel=0.; break;
    }
    return C;
}

FConfig FConfig::ProductionGT()
{
    // Subtle modern GT behaviour: TC only trims combined-slip excursions
    // (target > the calibrated 0.10 peak so straight-line acceleration is
    // preserved), ESC intervenes above a ~4 degree sideslip / yaw deadband
    // with bounded yaw moment and brake-based vectoring, and launch control
    // arms with a neutral ramp so the calibrated 0-100/400 m envelope holds.
    FConfig C;
    C.Mode=int32(TourDrivetrain::EDriveMode::Sport);
    C.TcLevel=.25;
    C.TcTargetSlipRatio=.11;
    C.TcSlewUpPerS=12.;
    C.TcSlewDownPerS=5.;
    C.TcMaxCut=.60;
    C.TcMinSpeedMps=2.;
    C.EscLevel=.35;
    C.EscYawGainNmPerRadS=900.;
    C.EscSideslipGainNmPerRad=1800.;
    C.EscMaxYawMomentNm=900.;
    C.EscFilteredYawTau=.04;
    C.EscSideslipThresholdRad=.075;
    C.EscMinSpeedMps=8.;
    C.EscYawDeadbandRad=.02;
    C.EscBrakeShare=.55;
    C.EscBrakeFrontShare=.55;
    C.EscMaxDriveCut=.35;
    C.UndersteerGradient=.0022;
    C.WheelbaseM=3.0;
    C.TrackM=1.70;
    C.LaunchLevel=1.;
    C.LaunchInitialScale=1.;
    C.LaunchRampSeconds=.5;
    C.LaunchAbortSlipRatio=.45;
    C.LaunchAbortSeconds=.15;
    C.LaunchEndSpeedMps=28.;
    C.VectorLevel=.30;
    return C;
}

TourDrivetrain::FAssistHandshake FOutput::ToHandshake() const
{
    TourDrivetrain::FAssistHandshake H;
    for (int32 I=0; I<4; ++I)
    {
        H.DriveCut[I]=DriveCut[I];
        H.BrakeDeltaNm[I]=BrakeDeltaNm[I];
    }
    H.LaunchScale=LaunchScale;
    H.YawMomentRequestNm=YawMomentRequestNm;
    H.RegenScale=1.;
    return H;
}

void FState::Reset()
{
    *this=FState{};
}

double YawRateTarget(double SpeedMps,double SteerRad,const FConfig& C)
{
    const double V=FMath::Max(0.,FiniteOr(SpeedMps,0.));
    const double S=FMath::Clamp(FiniteOr(SteerRad,0.),-.6,.6);
    const double Wb=FMath::Max(.5,FiniteOr(C.WheelbaseM,3.));
    const double K=FMath::Clamp(FiniteOr(C.UndersteerGradient,0.),0.,.05);
    return V*FMath::Tan(S)/FMath::Max(.5,Wb+K*V*V);
}

FOutput Step(FState& S,const FConfig& C,const FInput& In)
{
    FOutput Out;
    const double Dt=FiniteOr(In.Dt,0.);
    if (!FMath::IsFinite(Dt) || !(Dt>0.)) return Out;
    const double Speed=FMath::Max(0.,FiniteOr(In.SpeedMps,0.));
    const double Throttle=Clamp(In.Throttle,0.,1.);
    const double Brake=Clamp(In.Brake,0.,1.);
    const double Steer=FiniteOr(In.SteerRad,0.);
    const double YawRate=FiniteOr(In.YawRateRad,0.);
    const double Sideslip=FiniteOr(In.SideslipRad,0.);
    Out.YawRateTargetRad=YawRateTarget(Speed,Steer,C);

    // --- Traction control: slip-target per-wheel torque cut -----------------
    const bool bTcAllowed=C.TcLevel>1.e-6 && Brake<.05 && Speed>=C.TcMinSpeedMps;
    double MaxSlipCut=0.;
    for (int32 I=0; I<4; ++I)
    {
        double Cut=0.;
        if (bTcAllowed && In.bDrivenWheel[I])
        {
            const double Slip=FiniteOr(In.WheelSlipRatio[I],0.);
            const double Target=FMath::Max(.01,C.TcTargetSlipRatio);
            const double Excess=(Slip-Target)/Target;
            const double Desired=Excess>0. ?
                FMath::Clamp(C.TcLevel*Excess*C.TcMaxCut,0.,C.TcMaxCut) : 0.;
            const double Old=Clamp(S.TcCut[I],0.,C.TcMaxCut);
            const double StepRate=Desired>Old ? C.TcSlewUpPerS*Dt : C.TcSlewDownPerS*Dt;
            Cut=Old+FMath::Clamp(Desired-Old,-StepRate,StepRate);
            Cut=Clamp(Cut,0.,C.TcMaxCut);
            if (Cut>.02&&Old<=.02) ++S.TcEvents;
        }
        S.TcCut[I]=Cut;
        Out.DriveCut[I]=Cut;
        MaxSlipCut=FMath::Max(MaxSlipCut,Cut);
    }
    Out.TcCut=MaxSlipCut;
    Out.bTcActive=MaxSlipCut>.001;

    // --- Stability control: yaw-rate + sideslip feedback ---------------------
    const double FilterAlpha=1.-FMath::Exp(-Dt/FMath::Max(.01,C.EscFilteredYawTau));
    S.EscFilteredYawRate+=(YawRate-S.EscFilteredYawRate)*FilterAlpha;
    Out.YawRateErrorRad=Out.YawRateTargetRad-S.EscFilteredYawRate;
    const bool bEscAllowed=C.EscLevel>1.e-6 && Speed>=C.EscMinSpeedMps;
    if (bEscAllowed)
    {
        const double SideslipExcess=FMath::Max(0.,FMath::Abs(Sideslip)-C.EscSideslipThresholdRad);
        const double YawExcess=FMath::Max(0.,FMath::Abs(Out.YawRateErrorRad)-C.EscYawDeadbandRad);
        if (YawExcess>0.||SideslipExcess>0.)
        {
            // Positive moment = right-turn yaw. Both yaw-rate error and body
            // sideslip (velocity to the right of the nose) are corrected by a
            // moment in their own sign direction (right turn target with
            // understeer -> positive moment; oversteer right turn -> negative
            // sideslip and yaw overshoot -> negative moment).
            double Moment=C.EscLevel*(C.EscYawGainNmPerRadS*(YawExcess*FMath::Sign(Out.YawRateErrorRad))
                +C.EscSideslipGainNmPerRad*Sideslip*FMath::Clamp(SideslipExcess/FMath::Max(.01,C.EscSideslipThresholdRad),0.,3.));
            Moment=Clamp(Moment,-FMath::Abs(C.EscMaxYawMomentNm),FMath::Abs(C.EscMaxYawMomentNm));
            Out.YawMomentRequestNm=Moment;
            Out.bEscActive=FMath::Abs(Moment)>1.;
            if (Out.bEscActive && FMath::Abs(S.LastYawMoment)<=1.) ++S.EscEvents;
            // Brake-based yaw moment: braking the right wheels (y = +track/2)
            // produces a positive right-turn yaw moment; braking the left
            // wheels produces a negative left-turn moment. Front/rear split
            // is configurable; per-wheel delta is bounded.
            const double ForceDelta=FMath::Abs(Moment)/FMath::Max(.5,C.TrackM);
            const double TorqueDelta=ForceDelta*.35;
            const double Sign=Moment>=0. ? 1. : -1.;
            const double Front=TorqueDelta*C.EscBrakeFrontShare;
            const double Rear=TorqueDelta*(1.-C.EscBrakeFrontShare);
            Out.BrakeDeltaNm[0]=Sign>0. ? 0. : -Sign*Front; // FL
            Out.BrakeDeltaNm[1]=Sign>0. ? Sign*Front : 0.; // FR
            Out.BrakeDeltaNm[2]=Sign>0. ? 0. : -Sign*Rear;  // RL
            Out.BrakeDeltaNm[3]=Sign>0. ? Sign*Rear : 0.;  // RR
            for (int32 I=0; I<4; ++I)
                Out.BrakeDeltaNm[I]=Clamp(Out.BrakeDeltaNm[I],-C.EscMaxYawMomentNm*.35,C.EscMaxYawMomentNm*.35);
            // Oversteer/sideslip also trims drive torque on driven wheels.
            const double DriveCut=C.EscLevel*C.EscMaxDriveCut*
                FMath::Clamp(SideslipExcess/FMath::Max(.01,C.EscSideslipThresholdRad),0.,1.);
            if (DriveCut>0.)
                for (int32 I=0; I<4; ++I)
                    if (In.bDrivenWheel[I])
                        Out.DriveCut[I]=FMath::Max(Out.DriveCut[I],DriveCut);
        }
    }
    S.LastYawMoment=Out.YawMomentRequestNm;

    // --- Launch control: armed standstill ramp -------------------------------
    if (C.LaunchLevel>1.e-6)
    {
        if (!S.bLaunchActive && !S.bLaunchArmed && In.bLaunchArmed && Throttle>.9 && Brake<.05 && Speed<1.)
        {
            S.bLaunchActive=true;
            S.bLaunchArmed=true;
            S.bLaunchAborted=false;
            S.LaunchTimer=0.;
            S.LaunchAbortTime=0.;
            ++S.LaunchRuns;
        }
        if (Speed<1. && !In.bLaunchArmed && Throttle<.1) { S.bLaunchArmed=false; S.bLaunchAborted=false; }
        if (S.bLaunchActive)
        {
            const double Slip=FMath::Max(0.,FMath::Max(FMath::Max(FiniteOr(In.WheelSlipRatio[0],0.),FiniteOr(In.WheelSlipRatio[1],0.)),
                FMath::Max(FiniteOr(In.WheelSlipRatio[2],0.),FiniteOr(In.WheelSlipRatio[3],0.))));
            S.LaunchTimer+=Dt;
            const double Ramp=C.LaunchRampSeconds>1.e-6 ?
                FMath::Clamp(S.LaunchTimer/C.LaunchRampSeconds,0.,1.) : 1.;
            const double Initial=FMath::Clamp(C.LaunchInitialScale,.05,1.);
            Out.LaunchScale=FMath::Lerp(Initial,1.,FMath::SmoothStep(0.,1.,Ramp));
            // Launch traction limit keeps wheelspin near the TC target.
            const double Target=FMath::Max(.01,C.TcTargetSlipRatio);
            for (int32 I=0; I<4; ++I)
            {
                if (!In.bDrivenWheel[I]) continue;
                const double SlipI=FiniteOr(In.WheelSlipRatio[I],0.);
                const double Over=(SlipI-Target)/Target;
                if (Over>0.)
                {
                    const double Cut=FMath::Clamp(Over*.8,.0,C.TcMaxCut);
                    Out.DriveCut[I]=FMath::Max(Out.DriveCut[I],Cut);
                }
            }
            if (Slip>C.LaunchAbortSlipRatio)
            {
                S.LaunchAbortTime+=Dt;
                if (S.LaunchAbortTime>=C.LaunchAbortSeconds)
                {
                    S.bLaunchActive=false;
                    S.bLaunchAborted=true;
                    ++S.LaunchAborts;
                    Out.bLaunchAborted=true;
                    Out.LaunchScale=1.;
                }
            }
            else S.LaunchAbortTime=0.;
            if (Speed>C.LaunchEndSpeedMps||S.LaunchTimer>C.LaunchRampSeconds+10.)
                S.bLaunchActive=false;
        }
    }
    Out.bLaunchActive=S.bLaunchActive;
    if (!Out.bLaunchActive) Out.LaunchScale=1.;
    Out.Mode=C.Mode;
    for (int32 I=0; I<4; ++I) Out.DriveCut[I]=Clamp(Out.DriveCut[I],0.,1.);
    return Out;
}
}
