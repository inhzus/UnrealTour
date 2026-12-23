#include "TourDrivetrain.h"

namespace TourDrivetrain
{
FTorqueCurve FTorqueCurve::Analytic(double InStallNm,double InMaxRpm,double InPeakW,double InPowerFalloff)
{
    FTorqueCurve C;
    C.bAnalytic=true;
    C.NumPoints=0;
    C.StallNm=InStallNm;
    C.MaxRpm=InMaxRpm;
    C.PeakW=InPeakW;
    C.PowerFalloff=InPowerFalloff;
    return C;
}

FTorqueCurve FTorqueCurve::FromPoints(const FPoint* InPoints,int32 Count)
{
    FTorqueCurve C;
    C.bAnalytic=false;
    C.NumPoints=FMath::Clamp(Count,0,MaxPoints);
    double PeakW=0.;
    for (int32 I=0; I<C.NumPoints; ++I)
    {
        C.Points[I]=InPoints[I];
        PeakW=FMath::Max(PeakW,InPoints[I].TorqueNm*FMath::Abs(InPoints[I].Rpm)*UE_DOUBLE_PI/30.);
    }
    C.PeakW=PeakW;
    return C;
}

double FTorqueCurve::TorqueAt(double Rpm) const
{
    if (!FMath::IsFinite(Rpm)) return 0.;
    if (bAnalytic)
    {
        const double Speed=FMath::Abs(Rpm);
        const double Taper=1.-FMath::SmoothStep(.97*MaxRpm,MaxRpm,Speed);
        const double Omega=Speed*UE_DOUBLE_PI/30.;
        const double AboveBase=FMath::Max(0.,Omega*StallNm/PeakW-1.);
        const double AvailableW=PeakW/(1.+PowerFalloff*AboveBase);
        return Taper*FMath::Min(StallNm,AvailableW/FMath::Max(1.,Omega));
    }
    if (NumPoints<=0) return 0.;
    if (Rpm<=Points[0].Rpm) return Points[0].TorqueNm;
    for (int32 I=1; I<NumPoints; ++I)
    {
        if (Rpm<=Points[I].Rpm)
        {
            const double Span=Points[I].Rpm-Points[I-1].Rpm;
            const double T=Span>1.e-9 ? (Rpm-Points[I-1].Rpm)/Span : 0.;
            return FMath::Lerp(Points[I-1].TorqueNm,Points[I].TorqueNm,T);
        }
    }
    return Points[NumPoints-1].TorqueNm;
}

double FTorqueCurve::PowerAt(double Rpm) const
{
    return TorqueAt(Rpm)*FMath::Abs(Rpm)*UE_DOUBLE_PI/30.;
}

void FShiftState::Reset()
{
    Gear=0;
    PendingGear=-1;
    CutRemaining=0.;
    BlipRemaining=0.;
    Shifts=0;
}

double GearRatio(const FShiftConfig& C,int32 Gear)
{
    const int32 Count=FMath::Clamp(C.NumGears,0,FShiftConfig::MaxGears);
    if (Count<=0) return 1.;
    const int32 Index=FMath::Clamp(Gear,0,Count-1);
    return C.Ratios[Index]*C.FinalDrive;
}

double MotorRpmFromWheel(double WheelRpm,const FShiftConfig& C,int32 Gear)
{
    return WheelRpm*GearRatio(C,Gear);
}

double WheelRpmFromMotor(double MotorRpm,const FShiftConfig& C,int32 Gear)
{
    return MotorRpm/FMath::Max(1.e-6,GearRatio(C,Gear));
}

FShiftOutput StepGearbox(FShiftState& S,const FShiftConfig& C,double MotorRpm,double Throttle,
    double Dt,bool bUpshift,bool bDownshift)
{
    FShiftOutput Out;
    const int32 Count=FMath::Clamp(C.NumGears,1,FShiftConfig::MaxGears);
    S.Gear=FMath::Clamp(S.Gear,0,Count-1);
    Out.Gear=S.Gear;
    if (!FMath::IsFinite(Dt) || !(Dt>0.)) return Out;
    if (S.CutRemaining>0.)
    {
        S.CutRemaining=FMath::Max(0.,S.CutRemaining-Dt);
        Out.bShifting=true;
        Out.TorqueScale=0.;
        if (S.CutRemaining<=0. && S.PendingGear>=0)
        {
            S.Gear=FMath::Clamp(S.PendingGear,0,Count-1);
            S.PendingGear=-1;
            ++S.Shifts;
        }
    }
    else
    {
        int32 Target=-1;
        if (bUpshift && S.Gear<Count-1) Target=S.Gear+1;
        else if (bDownshift && S.Gear>0) Target=S.Gear-1;
        else if (C.bAuto)
        {
            if (MotorRpm>=C.UpRpm && S.Gear<Count-1) Target=S.Gear+1;
            else if (MotorRpm<=C.DownRpm && S.Gear>0) Target=S.Gear-1;
        }
        if (Target>=0)
        {
            S.PendingGear=Target;
            S.CutRemaining=FMath::Max(1.e-6,C.CutSeconds);
            if (Target<S.Gear) S.BlipRemaining=FMath::Max(0.,C.RevMatchSeconds);
            Out.bShifting=true;
            Out.TorqueScale=0.;
        }
    }
    if (S.BlipRemaining>0.)
    {
        Out.BlipTorqueNm=C.RevMatchBlipNm;
        S.BlipRemaining=FMath::Max(0.,S.BlipRemaining-Dt);
    }
    Out.Gear=S.Gear;
    return Out;
}

FDifferentialOutput SplitAxle(const FDifferentialConfig& C,double TotalTorqueNm,
    double LeftSpeedMps,double RightSpeedMps,bool bDriving)
{
    FDifferentialOutput Out;
    Out.LeftNm=TotalTorqueNm*.5;
    Out.RightNm=TotalTorqueNm*.5;
    if (!FMath::IsFinite(TotalTorqueNm)) { Out.LeftNm=Out.RightNm=0.; return Out; }
    const double Left=LeftSpeedMps,Right=RightSpeedMps;
    auto ApplyDelta=[&](double Delta)
    {
        // Positive delta transfers torque to the right wheel (slower/loaded),
        // negative towards the left; total axle torque is preserved.
        double L=TotalTorqueNm*.5-Delta;
        if (TotalTorqueNm>=0.) L=FMath::Clamp(L,0.,TotalTorqueNm);
        else L=FMath::Clamp(L,TotalTorqueNm,0.);
        Out.LeftNm=L;
        Out.RightNm=TotalTorqueNm-L;
    };
    switch (C.Mode)
    {
    case EDiffMode::Open:
        break;
    case EDiffMode::Locked:
        if (Left>Right+1.e-9) ApplyDelta(TotalTorqueNm*.5);
        else if (Right>Left+1.e-9) ApplyDelta(-TotalTorqueNm*.5);
        Out.LockNm=FMath::Abs(Out.RightNm-Out.LeftNm)*.5;
        break;
    case EDiffMode::Lsd:
    {
        if (!FMath::IsFinite(Left) || !FMath::IsFinite(Right)) break;
        const double SpeedDiff=Left-Right;
        const double Gain=bDriving ? C.PowerLock : C.CoastLock;
        double Lock=Gain*SpeedDiff;
        if (FMath::Abs(SpeedDiff)>1.e-9)
            Lock+=C.PreloadNm*FMath::Sign(SpeedDiff);
        Lock=FMath::Clamp(Lock,-FMath::Abs(C.MaxLockNm),FMath::Abs(C.MaxLockNm));
        Out.LockNm=Lock;
        ApplyDelta(Lock);
        break;
    }
    case EDiffMode::Vectoring:
    {
        const double V=FMath::Clamp(C.VectorTorqueNm,-FMath::Abs(TotalTorqueNm),FMath::Abs(TotalTorqueNm));
        Out.VectorNm=V;
        ApplyDelta(V);
        break;
    }
    }
    return Out;
}

double FEnergyState::AvailableW(const FEnergyConfig& C,double Dt) const
{
    if (!FMath::IsFinite(Dt) || !(Dt>0.)) return 0.;
    const double Peak=FMath::Lerp(C.LowSocPeakW,C.PeakW,FMath::Clamp((Soc-C.MinSoc)/.70,0.,1.))
        *FMath::Clamp(Soc/FMath::Max(1.e-6,C.MinSoc),0.,1.);
    return FMath::Min3(Peak,C.RatedW+BoostJ/Dt,Soc*C.UsableJ/Dt);
}

FEnergyOutput StepEnergy(FEnergyState& S,const FEnergyConfig& C,double RequestedDriveW,
    double RequestedRegenW,double SpeedMps,double Dt)
{
    FEnergyOutput Out;
    if (!FMath::IsFinite(Dt) || !(Dt>0.)) return Out;
    Out.LimitW=S.AvailableW(C,Dt);
    const double Aux=FMath::Min(C.AuxW,Out.LimitW);
    const double WheelBudget=FMath::Max(0.,Out.LimitW-Aux)*C.InverterEfficiency*C.GearEfficiency;
    Out.DriveW=FMath::Clamp(FMath::IsFinite(RequestedDriveW) ? RequestedDriveW : 0.,0.,WheelBudget);
    const double Charge=FMath::Clamp((1.-S.Soc)/FMath::Max(1.e-6,C.ChargeTaperSpan),0.,1.);
    Out.RegenLimitW=FMath::Min(C.RegenPeakW*Charge,
        (1.-S.Soc)*C.UsableJ/(Dt*FMath::Max(1.e-6,C.RegenEfficiency)));
    Out.RegenBlend=FMath::SmoothStep(0.,C.LowSpeedRegenMps,FMath::Abs(FMath::IsFinite(SpeedMps) ? SpeedMps : 0.));
    const double RegenWanted=FMath::Max(0.,FMath::IsFinite(RequestedRegenW) ? RequestedRegenW : 0.);
    Out.RegenW=FMath::Min(RegenWanted,FMath::Max(0.,Out.RegenLimitW))*Out.RegenBlend;
    Out.DcWatts=Aux+Out.DriveW/(C.GearEfficiency*C.InverterEfficiency)-Out.RegenW*C.RegenEfficiency;
    S.Soc=FMath::Clamp(S.Soc-Out.DcWatts*Dt/C.UsableJ,0.,1.);
    S.BoostJ=FMath::Clamp(S.BoostJ+FMath::Min(C.BurstRecoveryW,C.RatedW-Out.DcWatts)*Dt,0.,C.BurstJ);
    return Out;
}

double FrictionFillN(double BrakeRequestN,double RegenForceN,double CapacityN)
{
    const double Cap=FMath::Max(0.,FMath::IsFinite(CapacityN) ? CapacityN : 0.);
    const double Request=FMath::Clamp(FMath::IsFinite(BrakeRequestN) ? BrakeRequestN : 0.,0.,Cap);
    const double Regen=FMath::Clamp(FMath::IsFinite(RegenForceN) ? RegenForceN : 0.,0.,Cap);
    return FMath::Clamp(Request-FMath::Min(Request,Regen),0.,Cap);
}

void FLaunchState::Reset()
{
    bActive=false;
    bArmed=false;
    bAborted=false;
    Timer=0.;
    AbortTime=0.;
    MaxSlip=0.;
    Runs=0;
    Aborts=0;
}

FLaunchOutput StepLaunch(FLaunchState& S,const FLaunchConfig& C,double Throttle,
    double SlipRatio,double SpeedMps,double Dt)
{
    FLaunchOutput Out;
    if (!FMath::IsFinite(Dt) || !(Dt>0.)) return Out;
    const double Slip=FMath::IsFinite(SlipRatio) ? FMath::Max(0.,SlipRatio) : 0.;
    const double Speed=FMath::IsFinite(SpeedMps) ? FMath::Max(0.,SpeedMps) : 0.;
    if (!C.bEnabled)
    {
        S.bActive=false;
        return Out;
    }
    if (!S.bActive && !S.bArmed && Speed<1. && Throttle>.8)
    {
        S.bActive=true;
        S.bArmed=true;
        S.AbortTime=0.;
        S.Timer=0.;
        S.MaxSlip=0.;
        ++S.Runs;
    }
    if (Speed<1. && Throttle<.1)
    {
        S.bArmed=false;
    }
    if (!S.bActive)
    {
        if (S.bAborted && Speed<1. && Throttle<.1) S.bAborted=false;
        return Out;
    }
    S.Timer+=Dt;
    S.MaxSlip=FMath::Max(S.MaxSlip,Slip);
    const double Ramp=C.RampSeconds>1.e-6 ? FMath::Clamp(S.Timer/C.RampSeconds,0.,1.) : 1.;
    Out.TargetSlip=FMath::Lerp(C.StartSlipRatio,C.TargetSlipRatio,Ramp);
    const double Over=Slip-Out.TargetSlip;
    Out.TorqueScale=Over>0. ? FMath::Clamp(1.-Over*C.SlipGain,C.MinScale,1.) : 1.;
    if (Slip>C.AbortSlipRatio)
    {
        S.AbortTime+=Dt;
        if (S.AbortTime>=C.AbortSeconds)
        {
            S.bActive=false;
            S.bAborted=true;
            ++S.Aborts;
            Out.bAborted=true;
            Out.TorqueScale=1.;
        }
    }
    else S.AbortTime=0.;
    if (Speed>C.EndSpeedMps || S.Timer>C.RampSeconds+8.)
    {
        S.bActive=false;
    }
    Out.bActive=S.bActive;
    return Out;
}

void FState::Reset()
{
    Shift.Reset();
    Energy=FEnergyState();
    Launch.Reset();
    DiffMode=0;
}

FFrameOutput StepState(FState& S,const FConfig& C,double FrontRpm,double RearRpm,
    double Throttle,double SlipRatio,double SpeedMps,double Dt)
{
    FFrameOutput Out;
    const FShiftOutput Shift=StepGearbox(S.Shift,C.Gearbox,FrontRpm,Throttle,Dt);
    const FLaunchOutput Launch=StepLaunch(S.Launch,C.Launch,Throttle,SlipRatio,SpeedMps,Dt);
    Out.ShiftCut=Shift.TorqueScale;
    Out.BlipTorqueNm=Shift.BlipTorqueNm;
    Out.Gear=Shift.Gear+1;
    Out.bShiftActive=Shift.bShifting;
    Out.LaunchScale=Launch.TorqueScale;
    Out.bLaunchActive=Launch.bActive;
    Out.DiffMode=int32(C.RearDiff.Mode);
    S.DiffMode=Out.DiffMode;
    (void)RearRpm;
    return Out;
}
}
