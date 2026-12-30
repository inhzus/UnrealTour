#include "TourChaseCamera.h"
#include "../Track/CircuitLayout.h"
#include "../Track/TourTrackRegistry.h"

double FTourChaseCamera::FSpring::Advance(double Target, double Frequency, double Dt)
{
    // Exact critically damped step for a constant target, stable through frame hitches.
    const double Error=Value-Target;
    const double C=Rate+Frequency*Error;
    const double Decay=FMath::Exp(-Frequency*Dt);
    Rate=(Rate-Frequency*C*Dt)*Decay;
    Value=Target+(Error+C*Dt)*Decay;
    return Value;
}

void FTourChaseCamera::FDampedOscillator::Advance(double OmegaN, double Zeta, double Dt)
{
    if (!FMath::IsFinite(Dt) || Dt<=0.0 || OmegaN<=0.0) return;
    const double ClampedZeta=FMath::Clamp(Zeta,0.05,0.999);
    const double Sigma=ClampedZeta*OmegaN;
    const double OmegaD=OmegaN*FMath::Sqrt(1.0-ClampedZeta*ClampedZeta);
    const double CoeffA=Value;
    const double CoeffB=(Velocity+Sigma*Value)/OmegaD;
    const double Decay=FMath::Exp(-Sigma*Dt);
    const double CosT=FMath::Cos(OmegaD*Dt);
    const double SinT=FMath::Sin(OmegaD*Dt);
    Value=Decay*(CoeffA*CosT+CoeffB*SinT);
    Velocity=Decay*((CoeffB*OmegaD-CoeffA*Sigma)*CosT-(CoeffA*OmegaD+CoeffB*Sigma)*SinT);
}

double FTourChaseCamera::FDampedOscillator::PredictPeakAbs(double OmegaN, double Zeta) const
{
    const double ClampedZeta=FMath::Clamp(Zeta,0.05,0.999);
    const double Sigma=ClampedZeta*OmegaN;
    const double OmegaD=OmegaN*FMath::Sqrt(1.0-ClampedZeta*ClampedZeta);
    const double CoeffA=Value;
    const double CoeffB=(Velocity+Sigma*Value)/OmegaD;
    double PeakAbs=FMath::Abs(Value);
    const double Num=CoeffB*OmegaD-CoeffA*Sigma;
    const double Den=CoeffA*OmegaD+CoeffB*Sigma;
    if (FMath::Abs(Num)>1.0e-12 || FMath::Abs(Den)>1.0e-12)
    {
        double PhaseT=FMath::Atan2(Num,Den);
        if (PhaseT<0.0) PhaseT+=UE_DOUBLE_PI;
        const double PeakT=PhaseT/OmegaD;
        const double ValAtPeak=FMath::Exp(-Sigma*PeakT)
            *(CoeffA*FMath::Cos(PhaseT)+CoeffB*FMath::Sin(PhaseT));
        PeakAbs=FMath::Max(PeakAbs,FMath::Abs(ValAtPeak));
    }
    return PeakAbs;
}

namespace TourChaseCameraShockInternal
{
    // Exact velocity impulse needed from rest (x=0) so an underdamped oscillator
    // (OmegaN, Zeta) reaches peak displacement == 1.0 at its first extremum.
    double ImpulseVelocityForUnitPeak(double OmegaN, double Zeta)
    {
        const double ClampedZeta=FMath::Clamp(Zeta,0.05,0.999);
        const double SqrtTerm=FMath::Sqrt(1.0-ClampedZeta*ClampedZeta);
        const double PeakFactor=FMath::Exp(-(ClampedZeta/SqrtTerm)*FMath::Acos(ClampedZeta));
        return OmegaN/FMath::Max(1.0e-6,PeakFactor);
    }

    FVector EvaluateDualSineShudderCm(double AmpCm, double ElapsedS)
    {
        if (AmpCm<=0.0 || ElapsedS<0.0 || ElapsedS>=FTourChaseCamera::CollisionShockShudderDurationS)
        {
            return FVector::ZeroVector;
        }
        const double ExpEnv=FMath::Exp(-ElapsedS/FTourChaseCamera::CollisionShockShudderTauS);
        const double TailFade=1.0-FMath::SmoothStep(
            FTourChaseCamera::CollisionShockShudderFadeStartS,
            FTourChaseCamera::CollisionShockShudderDurationS,
            ElapsedS);
        const double EnvCm=AmpCm*ExpEnv*TailFade;
        const double Phase1=2.0*UE_DOUBLE_PI*FTourChaseCamera::CollisionShockShudderFreq1Hz*ElapsedS;
        const double Phase2=2.0*UE_DOUBLE_PI*FTourChaseCamera::CollisionShockShudderFreq2Hz*ElapsedS;
        // Quadrature (sin, cos) dual-sine guarantees sqrt(Y^2 + Z^2) <= EnvCm via triangle inequality.
        const double WaveY=FTourChaseCamera::CollisionShockShudderWeight1*FMath::Sin(Phase1)
            +FTourChaseCamera::CollisionShockShudderWeight2*FMath::Sin(Phase2);
        const double WaveZ=FTourChaseCamera::CollisionShockShudderWeight1*FMath::Cos(Phase1)
            +FTourChaseCamera::CollisionShockShudderWeight2*FMath::Cos(Phase2);
        return FVector(0.0,EnvCm*WaveY,EnvCm*WaveZ);
    }
}

void FTourChaseCamera::ResetCollisionShock()
{
    ShockPosX={};
    ShockPosY={};
    ShockPosZ={};
    ShockAnglePitch={};
    ShockAngleRoll={};
    ShockShudderAmpCm=0.0;
    ShockShudderElapsedS=0.0;
    ShockShudderCm=FVector::ZeroVector;
    ShockOffsetCm=FVector::ZeroVector;
    ShockPitchDeg=0.0;
    ShockRollDeg=0.0;
    bCollisionShockActive=false;
}

void FTourChaseCamera::NotifyCollision(const FVector& LocalDeltaVMps, double LateralSideSign)
{
    if (!FMath::IsFinite(LocalDeltaVMps.X) || !FMath::IsFinite(LocalDeltaVMps.Y) || !FMath::IsFinite(LocalDeltaVMps.Z))
    {
        return;
    }
    const double DeltaVMag=LocalDeltaVMps.Size();
    if (!FMath::IsFinite(DeltaVMag) || DeltaVMag<CollisionShockMinDeltaVMps)
    {
        return;
    }

    const double Intensity=FMath::SmoothStep(CollisionShockSmoothMinMps,CollisionShockSmoothMaxMps,DeltaVMag);
    const double OnsetRamp=FMath::SmoothStep(CollisionShockMinDeltaVMps,CollisionShockAngleOnsetMaxMps,DeltaVMag);
    const double VelPerUnitPeak=TourChaseCameraShockInternal::ImpulseVelocityForUnitPeak(
        CollisionShockOmegaNRadS,CollisionShockZeta);

    // Camera lurches opposite to chassis DeltaV due to inertia (e.g. frontal impact DeltaV.X < 0
    // drives camera +X forward toward the car; left-side hit DeltaV.Y > 0 kicks camera -Y left).
    FVector PunchDir(-LocalDeltaVMps.X,-LocalDeltaVMps.Y,-LocalDeltaVMps.Z*CollisionShockVerticalPunchScale);
    const double PunchDirLen=PunchDir.Size();
    if (PunchDirLen>1.0e-9)
    {
        PunchDir/=PunchDirLen;
    }
    const double TargetPunchCm=CollisionShockMaxPunchCm*Intensity;
    if (TargetPunchCm>0.0)
    {
        ShockPosX.Velocity+=PunchDir.X*TargetPunchCm*VelPerUnitPeak;
        ShockPosY.Velocity+=PunchDir.Y*TargetPunchCm*VelPerUnitPeak;
        ShockPosZ.Velocity+=PunchDir.Z*TargetPunchCm*VelPerUnitPeak;

        // Bound combined 3D predicted peak strictly <= CollisionShockMaxPunchCm even on multi-frame scrapes.
        const double PredX=ShockPosX.PredictPeakAbs(CollisionShockOmegaNRadS,CollisionShockZeta);
        const double PredY=ShockPosY.PredictPeakAbs(CollisionShockOmegaNRadS,CollisionShockZeta);
        const double PredZ=ShockPosZ.PredictPeakAbs(CollisionShockOmegaNRadS,CollisionShockZeta);
        const double PredNorm=FMath::Sqrt(PredX*PredX+PredY*PredY+PredZ*PredZ);
        if (PredNorm>CollisionShockMaxPunchCm && PredNorm>1.0e-9)
        {
            const double Scale=CollisionShockMaxPunchCm/PredNorm;
            ShockPosX.Value*=Scale; ShockPosX.Velocity*=Scale;
            ShockPosY.Value*=Scale; ShockPosY.Velocity*=Scale;
            ShockPosZ.Value*=Scale; ShockPosZ.Velocity*=Scale;
        }
    }

    // Horizon pitch/roll knock: frontal hit (DeltaV.X < 0) pitches nose down (< 0);
    // left-side hit (DeltaV.Y > 0, SideSign = -1) rolls camera cleanly left (< 0).
    const double SafeSideSign=FMath::IsFinite(LateralSideSign) ? FMath::Clamp(LateralSideSign,-1.0,1.0) : 0.0;
    double PitchDir=FMath::Clamp(LocalDeltaVMps.X/DeltaVMag,-1.0,1.0);
    const double LatFrac=FMath::Clamp(-LocalDeltaVMps.Y/DeltaVMag,-1.0,1.0);
    double RollDir=FMath::Clamp(
        LatFrac+CollisionShockCornerRollBias*SafeSideSign*(1.0-FMath::Abs(LatFrac)),
        -1.0,1.0);
    const double AngleDirNorm=FMath::Sqrt(PitchDir*PitchDir+RollDir*RollDir);
    if (AngleDirNorm>1.0)
    {
        PitchDir/=AngleDirNorm;
        RollDir/=AngleDirNorm;
    }

    const double TargetAngleDeg=FMath::Lerp(CollisionShockMinAngleDeg,CollisionShockMaxAngleDeg,Intensity)*OnsetRamp;
    if (TargetAngleDeg>0.0)
    {
        ShockAnglePitch.Velocity+=PitchDir*TargetAngleDeg*VelPerUnitPeak;
        ShockAngleRoll.Velocity+=RollDir*TargetAngleDeg*VelPerUnitPeak;

        const double PredPitch=ShockAnglePitch.PredictPeakAbs(CollisionShockOmegaNRadS,CollisionShockZeta);
        const double PredRoll=ShockAngleRoll.PredictPeakAbs(CollisionShockOmegaNRadS,CollisionShockZeta);
        const double PredAngleNorm=FMath::Sqrt(PredPitch*PredPitch+PredRoll*PredRoll);
        if (PredAngleNorm>CollisionShockMaxAngleDeg && PredAngleNorm>1.0e-9)
        {
            const double Scale=CollisionShockMaxAngleDeg/PredAngleNorm;
            ShockAnglePitch.Value*=Scale; ShockAnglePitch.Velocity*=Scale;
            ShockAngleRoll.Value*=Scale;  ShockAngleRoll.Velocity*=Scale;
        }
    }

    // High-frequency chassis shudder (22 Hz + 37 Hz dual-sine, Tau = 0.16 s).
    const double TargetShudderCm=FMath::Lerp(CollisionShockShudderMinCm,CollisionShockShudderMaxCm,Intensity)*OnsetRamp;
    const double CurrentShudderEnvCm=(ShockShudderAmpCm>0.0 && ShockShudderElapsedS<CollisionShockShudderDurationS)
        ? ShockShudderAmpCm*FMath::Exp(-ShockShudderElapsedS/CollisionShockShudderTauS)
        : 0.0;
    if (TargetShudderCm>=CurrentShudderEnvCm)
    {
        ShockShudderAmpCm=FMath::Min(CollisionShockShudderMaxCm,TargetShudderCm);
        ShockShudderElapsedS=0.0;
    }
    bCollisionShockActive=true;
}

void FTourChaseCamera::AdvanceCollisionShock(double Dt)
{
    if (!bCollisionShockActive) return;
    if (!FMath::IsFinite(Dt) || Dt<=0.0) return;

    ShockPosX.Advance(CollisionShockOmegaNRadS,CollisionShockZeta,Dt);
    ShockPosY.Advance(CollisionShockOmegaNRadS,CollisionShockZeta,Dt);
    ShockPosZ.Advance(CollisionShockOmegaNRadS,CollisionShockZeta,Dt);
    ShockAnglePitch.Advance(CollisionShockOmegaNRadS,CollisionShockZeta,Dt);
    ShockAngleRoll.Advance(CollisionShockOmegaNRadS,CollisionShockZeta,Dt);

    if (ShockShudderAmpCm>0.0)
    {
        ShockShudderElapsedS+=Dt;
        if (ShockShudderElapsedS>=CollisionShockShudderDurationS)
        {
            ShockShudderAmpCm=0.0;
            ShockShudderElapsedS=0.0;
            ShockShudderCm=FVector::ZeroVector;
        }
        else
        {
            ShockShudderCm=TourChaseCameraShockInternal::EvaluateDualSineShudderCm(
                ShockShudderAmpCm,ShockShudderElapsedS);
        }
    }
    else
    {
        ShockShudderCm=FVector::ZeroVector;
    }

    const bool bPosSettled=
        FMath::Abs(ShockPosX.Value)<CollisionShockSettleEpsilonPosCm &&
        FMath::Abs(ShockPosY.Value)<CollisionShockSettleEpsilonPosCm &&
        FMath::Abs(ShockPosZ.Value)<CollisionShockSettleEpsilonPosCm &&
        FMath::Abs(ShockPosX.Velocity)<CollisionShockSettleEpsilonVelCmS &&
        FMath::Abs(ShockPosY.Velocity)<CollisionShockSettleEpsilonVelCmS &&
        FMath::Abs(ShockPosZ.Velocity)<CollisionShockSettleEpsilonVelCmS;
    const bool bAngleSettled=
        FMath::Abs(ShockAnglePitch.Value)<CollisionShockSettleEpsilonAngleDeg &&
        FMath::Abs(ShockAngleRoll.Value)<CollisionShockSettleEpsilonAngleDeg &&
        FMath::Abs(ShockAnglePitch.Velocity)<CollisionShockSettleEpsilonAngleRateDegS &&
        FMath::Abs(ShockAngleRoll.Velocity)<CollisionShockSettleEpsilonAngleRateDegS;
    const bool bShudderSettled=(ShockShudderAmpCm<=0.0);

    if (bPosSettled && bAngleSettled && bShudderSettled)
    {
        ResetCollisionShock();
    }
}

void FTourChaseCamera::SetVehicle(ETourVehicleId InVehicleId)
{
    if (VehicleRig.VehicleId==InVehicleId && bHasUpdated) return;
    if (VehicleRig.VehicleId!=InVehicleId)
    {
        ResetCollisionShock();
    }
    VehicleRig=FVehicleRig::ForVehicle(InVehicleId);
    if (!bHasUpdated)
    {
        ComposePose(Speed.Value,LastLag,LastVibration,AppliedHeightOffsetCm,AppliedFovOffsetDeg);
    }
}

void FTourChaseCamera::CycleView()
{
    switch (View)
    {
    case EView::Close:   View = EView::Far; break;
    case EView::Far:     View = EView::Hood; break;
    case EView::Hood:    View = EView::Roof; break;
    case EView::Roof:    View = EView::Onboard; break;
    case EView::Onboard: View = EView::Bumper; break;
    case EView::Bumper:
    default:             View = EView::Close; break;
    }
    ResetCollisionShock();
}

void FTourChaseCamera::Reset()
{
    const EView Selected=View;
    const FTuning SavedTuning=Tuning;
    const FVehicleRig SavedRig=VehicleRig;
    *this=FTourChaseCamera();
    View=Selected;
    Tuning=SavedTuning;
    VehicleRig=SavedRig;
    ComposePose(0.,0.,0.,0.,0.);
}

double FTourChaseCamera::KerbAt(const TourCircuit::FTourCircuitSurvey& Survey, double Station, double SignedOffset, double HalfWidth)
{
    return Survey.KerbRumbleAt(Station, SignedOffset, HalfWidth);
}

double FTourChaseCamera::KerbAt(double Station, double SignedOffset, double HalfWidth)
{
    static const TSharedRef<const TourCircuit::FTourCircuitSurvey> DefaultSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    return DefaultSurvey->KerbRumbleAt(Station, SignedOffset, HalfWidth);
}

double FTourChaseCamera::VerticalFovDeg(double HorizontalFovDeg, double AspectRatio)
{
    const double SafeAspect=FMath::Max(0.5,AspectRatio);
    const double TanHalfH=FMath::Tan(FMath::DegreesToRadians(FMath::Clamp(HorizontalFovDeg,10.,170.)*0.5));
    return 2.0*FMath::RadiansToDegrees(FMath::Atan(TanHalfH/SafeAspect));
}

double FTourChaseCamera::ProjectLocalPointScreenY(const FVector& CamOffsetCm, double AimPitchDeg,
    double HorizontalFovDeg, const FVector& PointLocalCm, double AspectRatio)
{
    const double SafeAspect=FMath::Max(0.5,AspectRatio);
    const double TanHalfV=FMath::Tan(FMath::DegreesToRadians(FMath::Clamp(HorizontalFovDeg,10.,170.)*0.5))/SafeAspect;
    const double Dx=FMath::Max(1.0,PointLocalCm.X-CamOffsetCm.X);
    const double Dz=CamOffsetCm.Z-PointLocalCm.Z; // positive downward
    const double DepressionRad=FMath::Atan2(Dz,Dx);
    const double PitchDownRad=FMath::DegreesToRadians(-AimPitchDeg);
    const double AngleBelowAxisRad=DepressionRad-PitchDownRad;
    return 0.5+0.5*(FMath::Tan(AngleBelowAxisRad)/FMath::Max(1e-6,TanHalfV));
}

double FTourChaseCamera::ComputeOverTopElevationDeg() const
{
    const double DxRoof=FMath::Max(1.0,VehicleRig.RoofTopXCm-Offset.X);
    const double DzRoof=Offset.Z-VehicleRig.RoofTopZCm;
    const double PhiRoof=FMath::RadiansToDegrees(FMath::Atan2(DzRoof,DxRoof));

    const double DxWing=FMath::Max(1.0,VehicleRig.WingTopXCm-Offset.X);
    const double DzWing=Offset.Z-VehicleRig.WingTopZCm;
    const double PhiWing=FMath::RadiansToDegrees(FMath::Atan2(DzWing,DxWing));

    return FMath::Min(PhiRoof,PhiWing);
}

double FTourChaseCamera::ComputeBumperScreenY() const
{
    return ProjectLocalPointScreenY(Offset,Aim.Pitch,Fov,
        FVector(VehicleRig.RearBumperXCm,0.0,VehicleRig.RearBumperZCm),Tuning.ReferenceAspectRatio);
}

double FTourChaseCamera::ComputeHorizonScreenY() const
{
    const double TanHalfV=FMath::Tan(FMath::DegreesToRadians(FMath::Clamp(Fov,10.,170.)*0.5))
        /FMath::Max(0.5,Tuning.ReferenceAspectRatio);
    const double PitchDownRad=FMath::DegreesToRadians(-Aim.Pitch);
    return 0.5-0.5*(FMath::Tan(PitchDownRad)/FMath::Max(1e-6,TanHalfV));
}

double FTourChaseCamera::ComputeTopSilhouetteScreenY() const
{
    const double RoofY=ProjectLocalPointScreenY(Offset,Aim.Pitch,Fov,
        FVector(VehicleRig.RoofTopXCm,0.0,VehicleRig.RoofTopZCm),Tuning.ReferenceAspectRatio);
    const double WingY=ProjectLocalPointScreenY(Offset,Aim.Pitch,Fov,
        FVector(VehicleRig.WingTopXCm,0.0,VehicleRig.WingTopZCm),Tuning.ReferenceAspectRatio);
    // Smaller screen Y is higher on screen (the highest visible silhouette edge).
    return FMath::Min(RoofY,WingY);
}

double FTourChaseCamera::ComputeForwardTrackBand() const
{
    return ComputeTopSilhouetteScreenY()-ComputeHorizonScreenY();
}

void FTourChaseCamera::ComposePose(double Pace, double Lag, double Vibration, double HeightOffsetCm, double FovOffsetDeg,
    double FinishSweepAlpha, double FinishOrbitDeg,
    double FinishExtraArmCm, double FinishExtraHeightCm, double FinishTargetFovDeg)
{
    if (bHasUpdated && AppliedView!=View)
    {
        ResetCollisionShock();
    }
    AppliedHeightOffsetCm=HeightOffsetCm;
    AppliedFovOffsetDeg=FovOffsetDeg;
    AppliedView=View;
    const double ClampedFinishSweep=(FMath::IsFinite(FinishSweepAlpha) && FinishSweepAlpha>1.e-6)
        ? FMath::Clamp(FinishSweepAlpha,0.0,1.0) : 0.0;
    LastFinishSweepAlpha=ClampedFinishSweep;

    const double PaceBlend=FMath::SmoothStep(0.,1.,Pace);
    if (IsMountedView(View))
    {
        double MountXCm = VehicleRig.HoodXCm;
        double MountYCm = 0.0;
        double MountZCm = VehicleRig.HoodZCm;
        double BaseFovDeg = Tuning.HoodFovBaseDeg;
        double SpeedFovDeg = Tuning.HoodFovSpeedAddDeg;
        double BasePitchDeg = Tuning.HoodPitchDeg;
        double MicroScale = 1.0;
        double ApexScale = 0.85;
        double SurgeBackCmPerG = 3.0;
        double SurgePitchDegPerG = 0.75;

        if (View == EView::Roof)
        {
            MountXCm = VehicleRig.RoofXCm;
            MountZCm = VehicleRig.RoofZCm;
            BaseFovDeg = Tuning.RoofFovBaseDeg;
            SpeedFovDeg = Tuning.RoofFovSpeedAddDeg;
            BasePitchDeg = Tuning.RoofPitchDeg;
            MicroScale = 0.55;
            ApexScale = 0.90;
            SurgeBackCmPerG = 2.0;
            SurgePitchDegPerG = 0.50;
        }
        else if (View == EView::Onboard)
        {
            MountXCm = VehicleRig.OnboardXCm;
            MountYCm = VehicleRig.OnboardYCm;
            MountZCm = VehicleRig.OnboardZCm;
            BaseFovDeg = Tuning.OnboardFovBaseDeg;
            SpeedFovDeg = Tuning.OnboardFovSpeedAddDeg;
            BasePitchDeg = Tuning.OnboardPitchDeg;
            MicroScale = 0.70;
            ApexScale = 1.00;
            SurgeBackCmPerG = 2.4;
            SurgePitchDegPerG = 0.65;
        }
        else if (View == EView::Bumper)
        {
            MountXCm = VehicleRig.BumperXCm;
            MountZCm = VehicleRig.BumperZCm;
            BaseFovDeg = Tuning.BumperFovBaseDeg;
            SpeedFovDeg = Tuning.BumperFovSpeedAddDeg;
            BasePitchDeg = Tuning.BumperPitchDeg;
            MicroScale = 0.60;
            ApexScale = 0.75;
            SurgeBackCmPerG = 1.5;
            SurgePitchDegPerG = 0.40;
        }

        const double BaseFov = BaseFovDeg + SpeedFovDeg * PaceBlend;
        Fov = FMath::Clamp(BaseFov + FovOffsetDeg, 35.0, 110.0);
        const double ActiveMicroZ = HoodMicroVibrationZCm * MicroScale;
        const FVector BaseMount(
            MountXCm - SurgeBackCmPerG * LongitudinalG,
            MountYCm,
            MountZCm + HeightOffsetCm + ActiveMicroZ);
        // Follow 70% of smooth road grade so uphill/downhill cowl/onboard sightlines stay aligned.
        Offset = FRotator(SlopePitchDeg, 0., 0.).RotateVector(BaseMount);
        const double MountedApexYaw = LastLookToApexMounted * ApexScale;
        LookToApexYawDeg = MountedApexYaw;
        Aim = FRotator(
            BasePitchDeg + SlopePitchDeg + SurgePitchDegPerG * LongitudinalG + LastHoodMicroPitchDeg * MicroScale,
            Lag * Tuning.HoodYawLagScale + MountedApexYaw,
            Tuning.HoodAimRollDegPerG * LateralG + LastHoodMicroRollDeg * MicroScale);
        if (bCollisionShockActive)
        {
            FVector HoodShock(
                ShockPosX.Value*CollisionShockHoodPunchScale,
                ShockPosY.Value*CollisionShockHoodPunchScale,
                ShockPosZ.Value*CollisionShockHoodPunchScale);
            HoodShock+=ShockShudderCm*CollisionShockHoodShudderScale;
            const double MaxHoodShockCm=CollisionShockMaxPunchCm*CollisionShockHoodPunchScale;
            const double HoodShockLen=HoodShock.Size();
            if (HoodShockLen>MaxHoodShockCm && HoodShockLen>1.0e-9)
            {
                HoodShock*=(MaxHoodShockCm/HoodShockLen);
            }
            // Prevent cowl/mounted camera from ever dipping downward into the painted hood/road mesh.
            HoodShock.Z=FMath::Max(HoodShock.Z,-CollisionShockHoodMaxDownCm);
            const double HoodPitchShock=FMath::Clamp(
                ShockAnglePitch.Value*CollisionShockHoodAngleScale,
                -CollisionShockMaxAngleDeg*CollisionShockHoodAngleScale,
                CollisionShockMaxAngleDeg*CollisionShockHoodAngleScale);
            const double HoodRollShock=FMath::Clamp(
                ShockAngleRoll.Value*CollisionShockHoodAngleScale,
                -CollisionShockMaxAngleDeg*CollisionShockHoodAngleScale,
                CollisionShockMaxAngleDeg*CollisionShockHoodAngleScale);
            ShockOffsetCm=HoodShock;
            ShockPitchDeg=HoodPitchShock;
            ShockRollDeg=HoodRollShock;
            Offset+=HoodShock;
            Aim.Pitch+=HoodPitchShock;
            Aim.Roll+=HoodRollShock;
        }
        else
        {
            ShockOffsetCm=FVector::ZeroVector;
            ShockPitchDeg=0.0;
            ShockRollDeg=0.0;
        }
        if (ClampedFinishSweep>0.0)
        {
            // Smoothly pull out of mounted views into the 3/4 glory chase orbit without any camera cut.
            const double ExitBlend=FMath::SmoothStep(0.0,0.45,ClampedFinishSweep);
            const double SafeOrbit=FMath::IsFinite(FinishOrbitDeg) ? FinishOrbitDeg : 0.0;
            const double GloryArm=VehicleRig.CloseArmCm+FinishExtraArmCm*ClampedFinishSweep;
            const double GloryHeight=VehicleRig.CloseHeightCm+HeightOffsetCm+FinishExtraHeightCm*ClampedFinishSweep;
            const double GloryFov=FMath::Clamp(FMath::Lerp(Fov,FinishTargetFovDeg,ClampedFinishSweep),35.0,110.0);
            const double GloryOrbit=Lag+SafeOrbit;
            const FVector GloryOffset=FRotator(SlopePitchDeg,GloryOrbit,0.).RotateVector(FVector(-GloryArm,0.,GloryHeight));
            const double GloryPitch=-FMath::RadiansToDegrees(FMath::Atan2(GloryHeight-25.0,FMath::Max(120.0,GloryArm)))+SlopePitchDeg;
            const FRotator GloryAim(GloryPitch,GloryOrbit,0.0);
            Offset=FMath::Lerp(Offset,GloryOffset,ExitBlend);
            Aim=FRotator(
                FMath::Lerp(Aim.Pitch,GloryAim.Pitch,ExitBlend),
                FMath::Lerp(Aim.Yaw,GloryAim.Yaw,ExitBlend),
                FMath::Lerp(Aim.Roll,GloryAim.Roll,ExitBlend));
            Fov=FMath::Lerp(Fov,GloryFov,ExitBlend);
        }
        return;
    }

    const bool Far=View==EView::Far;
    const double BaseFov=(Far ? Tuning.FarFovBaseDeg : Tuning.CloseFovBaseDeg)
        +(Far ? Tuning.FarFovSpeedAddDeg : Tuning.CloseFovSpeedAddDeg)*PaceBlend;
    const double StockFov=FMath::Clamp(BaseFov+FovOffsetDeg,35.0,110.0);
    Fov=(ClampedFinishSweep>0.0)
        ? FMath::Clamp(FMath::Lerp(StockFov,FinishTargetFovDeg,ClampedFinishSweep),35.0,110.0)
        : StockFov;

    const double BaseArm=Far ? VehicleRig.FarArmCm : VehicleRig.CloseArmCm;
    const double SpeedPullIn=Far ? VehicleRig.FarSpeedPullInCm : VehicleRig.CloseSpeedPullInCm;
    const double BaseHeight=Far ? VehicleRig.FarHeightCm : VehicleRig.CloseHeightCm;
    const double SpeedLift=Far ? VehicleRig.FarSpeedLiftCm : VehicleRig.CloseSpeedLiftCm;

    const double Arm=BaseArm-SpeedPullIn*Pace+FinishExtraArmCm*ClampedFinishSweep;
    // Bug fix #2: Apply user HeightOffsetCm BEFORE bumper-anchor pitch calculation so raising
    // camera height in Settings elevates the over-roof sightline without pushing the car into HUD.
    const double Height=BaseHeight+SpeedLift*Pace+HeightOffsetCm+FinishExtraHeightCm*ClampedFinishSweep;

    // Bug fix #1: True-VFOV bumper-anchor pitch formula (converting HFOV via 16:9 MaintainYFOV
    // reference aspect instead of passing HFOV into 0.37 * tan(Fov/2)). Locks each car's rear
    // bumper/diffuser bottom cleanly above the unified 768x126 bottom HUD (y = 927/1080 = 85.83%).
    const double SafeAspect=FMath::Max(0.5,Tuning.ReferenceAspectRatio);
    const double TanHalfVfov=FMath::Tan(FMath::DegreesToRadians(Fov*0.5))/SafeAspect;
    const double TargetBottomY=Far ? Tuning.FarBumperAnchorScreenY : Tuning.CloseBumperAnchorScreenY;
    const double BottomNdcDown=2.0*TargetBottomY-1.0;
    const double BumperHorizDistCm=FMath::Max(60.0,Arm+VehicleRig.RearBumperXCm);
    const double BumperDropCm=Height-VehicleRig.RearBumperZCm;
    double PitchDownDeg=FMath::RadiansToDegrees(
        FMath::Atan2(BumperDropCm,BumperHorizDistCm)
        -FMath::Atan(BottomNdcDown*TanHalfVfov));
    if (ClampedFinishSweep>0.0)
    {
        const double GloryPitchDownDeg=FMath::RadiansToDegrees(FMath::Atan2(Height-25.0,FMath::Max(120.0,Arm)));
        PitchDownDeg=FMath::Lerp(PitchDownDeg,GloryPitchDownDeg,ClampedFinishSweep);
    }

    // Keep longitudinal surge outside static bumper-anchor compensation so braking/accel reads as
    // tactile momentum, while clamping arm clearance so hard braking never clips bumper or wing.
    const double MinArmCm=FMath::Abs(VehicleRig.RearBumperXCm)+Tuning.MinArmBehindBumperCm;
    const double DynamicArm=FMath::Max(MinArmCm,Arm+Tuning.BoomSurgeStretchCmPerG*LongitudinalG*(1.0-0.65*ClampedFinishSweep));
    const double DynamicHeight=Height+Tuning.BoomSurgeLiftCmPerG*LongitudinalG*(1.0-0.65*ClampedFinishSweep)+Vibration*(1.0-0.75*ClampedFinishSweep);

    const double SafeFinishOrbit=(ClampedFinishSweep>0.0 && FMath::IsFinite(FinishOrbitDeg)) ? FinishOrbitDeg : 0.0;
    const double Orbit=Lag-Tuning.OrbitLateralDegPerG*LateralG*(1.0-ClampedFinishSweep)+SafeFinishOrbit;
    const double ChaseApexYaw=LastLookToApexChase*(1.0-ClampedFinishSweep);
    LookToApexYawDeg=ChaseApexYaw;
    // Rotate the chase boom by SlopePitchDeg (70% smooth road grade) + Orbit yaw so uphill climbs
    // (e.g. Spa Eau Rouge +16.8%) keep the crest readable and the rear bumper above the HUD.
    Offset=FRotator(SlopePitchDeg,Orbit,0.).RotateVector(FVector(-DynamicArm,0.,DynamicHeight));
    Aim=FRotator(
        -PitchDownDeg+SlopePitchDeg+Tuning.AimSurgePitchDegPerG*LongitudinalG*(1.0-0.65*ClampedFinishSweep)+.025*Vibration*(1.0-0.75*ClampedFinishSweep),
        Orbit+Tuning.AimLateralLeadDegPerG*LateralG*(1.0-ClampedFinishSweep)+ChaseApexYaw,
        (Tuning.AimRollDegPerG*LateralG+.038*Vibration)*(1.0-ClampedFinishSweep));

    if (bCollisionShockActive)
    {
        FVector ChaseShock(ShockPosX.Value,ShockPosY.Value,ShockPosZ.Value);
        ChaseShock+=ShockShudderCm;
        const double ChaseShockLen=ChaseShock.Size();
        if (ChaseShockLen>CollisionShockMaxPunchCm && ChaseShockLen>1.0e-9)
        {
            ChaseShock*=(CollisionShockMaxPunchCm/ChaseShockLen);
        }
        const FVector BaseChaseOffset=Offset;
        const double BaseChasePitch=Aim.Pitch;

        Offset+=ChaseShock;
        // Strict safety guard: never violate MinArmBehindBumperCm even under combined -1.4g braking + crash.
        if (Offset.X>-MinArmCm)
        {
            Offset.X=-MinArmCm;
        }
        const double ClampedPitchShock=FMath::Clamp(
            ShockAnglePitch.Value,-CollisionShockMaxAngleDeg,CollisionShockMaxAngleDeg);
        const double ClampedRollShock=FMath::Clamp(
            ShockAngleRoll.Value,-CollisionShockMaxAngleDeg,CollisionShockMaxAngleDeg);
        Aim.Pitch+=ClampedPitchShock;
        Aim.Roll+=ClampedRollShock;

        // Strict HUD clearance guard: never push rear bumper downward into the 768x126 bottom HUD.
        const FVector BumperLocalCm(VehicleRig.RearBumperXCm,0.0,VehicleRig.RearBumperZCm);
        const double BumperY=ProjectLocalPointScreenY(Offset,Aim.Pitch,Fov,BumperLocalCm,SafeAspect);
        if (BumperY>CollisionShockMaxBumperScreenY)
        {
            const double Dx=FMath::Max(1.0,BumperLocalCm.X-Offset.X);
            const double Dz=Offset.Z-BumperLocalCm.Z;
            const double DepressionRad=FMath::Atan2(Dz,Dx);
            const double MaxAngleBelowAxisRad=FMath::Atan((2.0*CollisionShockMaxBumperScreenY-1.0)*TanHalfVfov);
            const double MinPitchDownDeg=FMath::RadiansToDegrees(DepressionRad-MaxAngleBelowAxisRad);
            Aim.Pitch=FMath::Min(Aim.Pitch,-MinPitchDownDeg);
        }

        ShockOffsetCm=Offset-BaseChaseOffset;
        ShockPitchDeg=Aim.Pitch-BaseChasePitch;
        ShockRollDeg=ClampedRollShock;
    }
    else
    {
        ShockOffsetCm=FVector::ZeroVector;
        ShockPitchDeg=0.0;
        ShockRollDeg=0.0;
    }
}

void FTourChaseCamera::ReapplySettingsOffsets(double HeightOffsetCm, double FovOffsetDeg)
{
    ComposePose(Speed.Value,LastLag,LastVibration,HeightOffsetCm,FovOffsetDeg);
    if (IsOrbiting() || (IsMountedView(View) && (LastGlance!=FTourLookInput::EGlance::None || LookYaw.Value!=0. || LookPitch.Value!=0.)))
    {
        FTourLookInput HoldInput;
        HoldInput.Glance=LastGlance;
        HoldInput.bDragging=(LastGlance==FTourLookInput::EGlance::None);
        ApplyLook(0.,HoldInput);
    }
}

void FTourChaseCamera::ApplyLook(double Dt, const FTourLookInput& Input)
{
    using EGlance=FTourLookInput::EGlance;
    bGlanceCut=LastGlance!=Input.Glance;
    LastGlance=Input.Glance;

    // Mouse deltas already span the frame. The stick is a turn rate, with
    // a radial dead zone so a resting controller allows the spring to settle.
    const double Magnitude=Input.Stick.Size();
    constexpr double DeadZone=.14;
    const bool Active=Input.bDragging || Magnitude>DeadZone;
    if (Active && Input.Glance==EGlance::None)
    {
        const FVector2D Step=Input.bDragging ? Input.MouseDelta*FVector2D(.22,.15) :
            Input.Stick*FVector2D(190.,82.)*(FMath::Min(1.,(Magnitude-DeadZone)/(1.-DeadZone))*Dt/Magnitude);
        LookYaw={FRotator::NormalizeAxis(LookYaw.Value+Step.X),0.};
        LookPitch={FMath::Clamp(LookPitch.Value+Step.Y,-30.,38.),0.};
    }
    else if (!Active && Dt>0.)
    {
        // Normalized yaw always takes the shorter route home, even after
        // more than one revolution. Stop at exact zero for the stock view.
        for (FSpring* Axis : {&LookYaw,&LookPitch})
            if (FMath::Abs(Axis->Advance(0.,15.,Dt))<.002) *Axis={};
    }
    double Yaw=LookYaw.Value, Pitch=LookPitch.Value;
    if (Input.Glance!=EGlance::None)
    {
        Yaw=Input.Glance==EGlance::Rear ? 180. : Input.Glance==EGlance::Left ? -90. : 90.;
        Pitch=0.;
    }
    if (!IsMountedView(View))
    {
        // Rotate the whole chase arm about a point in the cabin. Store
        // only reachable angles so reversing at a limit responds immediately.
        const FVector Pivot(0,0,15);
        const FVector Arm=Offset-Pivot;
        const FRotator Direction=Arm.Rotation();
        LookPitch.Value=FMath::Clamp(LookPitch.Value,2.-Direction.Pitch,48.-Direction.Pitch);
        if (Input.Glance==EGlance::None) Pitch=LookPitch.Value;
        if (Yaw==0. && Pitch==0.) return;
        Offset=Pivot+FRotator(Direction.Pitch+Pitch,Direction.Yaw+Yaw,0).Vector()*Arm.Size();
        Aim.Yaw+=Yaw;
        Aim.Pitch-=Pitch;
        return;
    }

    // Keep mounted cameras fixed horizontally. Raise the sightline over the roof when
    // facing aft on low mounts (Hood/Onboard/Bumper); Roof-Pod already clears the roofline.
    Aim.Yaw+=Yaw;
    const double Rear=FMath::SmoothStep(95.,155.,FMath::Abs(Yaw));
    const double AftLiftCm=(View==EView::Roof) ? 12.0 : VehicleRig.HoodRearSightlineLiftCm;
    Offset.Z+=AftLiftCm*Rear;
    Aim.Pitch=FMath::Max(Aim.Pitch+Pitch,FMath::Lerp(-29.,3.,Rear));
}

void FTourChaseCamera::Update(double Dt, const FVector& VelocityMps, double Heading, double YawRateDeg,
                             double Kerb, const FTourLookInput& Look, const FContext& Context)
{
    const bool bWasUpdated=bHasUpdated;
    bHasUpdated=true;
    const double Kph=VelocityMps.Size2D()*3.6;
    // Velocity is sampled pre-physics. The change belongs to the preceding step.
    const FVector Acceleration=PreviousDt>0. ? (VelocityMps-PreviousVelocity)/(9.81*PreviousDt) : FVector::ZeroVector;
    PreviousVelocity=VelocityMps;
    PreviousDt=Dt;
    const FVector LocalG=FRotator(0,Heading,0).UnrotateVector(Acceleration);
    LongitudinalG=Surge.Advance(FMath::Clamp(LocalG.X,Tuning.MinLongitudinalG,Tuning.MaxLongitudinalG),Tuning.SurgeFreqRadS,Dt);
    LateralG=Sway.Advance(FMath::Clamp(LocalG.Y,-Tuning.MaxLateralG,Tuning.MaxLateralG),Tuning.LateralFreqRadS,Dt);
    const double Pace=Speed.Advance(FMath::Clamp(Kph/Tuning.SpeedRefKph,0.,1.),Tuning.SpeedFreqRadS,Dt);
    const double Moving=FMath::SmoothStep(0.,Tuning.MovingBlendEndKph,Kph);
    const double Lag=YawLag.Advance(FMath::Clamp(-YawRateDeg*Tuning.YawLagGainSec,-Tuning.YawLagMaxDeg,Tuning.YawLagMaxDeg)*Moving,
        Tuning.YawLagFreqRadS,Dt);
    // Visuals 3.2B: Physics-grounded look-to-apex yaw anticipation (positive yaw rate = right turn -> +yaw into apex).
    // Clamp targets BEFORE advancing the matched 22 rad/s critically damped springs (identical to YawLag/Sway)
    // so post-release decay shares the exact same e^(-22t)(1+22t) envelope -> 0.000 deg phase drift & 0 overshoot.
    const double ChaseApexTarget = (Tuning.LookToApexGainSec > 0.0 && Tuning.LookToApexMaxDeg > 0.0)
        ? FMath::Clamp(YawRateDeg * Tuning.LookToApexGainSec, -Tuning.LookToApexMaxDeg, Tuning.LookToApexMaxDeg) * Moving
        : 0.0;
    const double MountedApexTarget = (Tuning.MountedLookToApexGainSec > 0.0 && Tuning.MountedLookToApexMaxDeg > 0.0)
        ? FMath::Clamp(YawRateDeg * Tuning.MountedLookToApexGainSec, -Tuning.MountedLookToApexMaxDeg, Tuning.MountedLookToApexMaxDeg) * Moving
        : 0.0;
    LastLookToApexChase = LookToApex.Advance(ChaseApexTarget, Tuning.YawLagFreqRadS, Dt);
    LastLookToApexMounted = LookToApexMounted.Advance(MountedApexTarget, Tuning.YawLagFreqRadS, Dt);
    const double Bump=Rumble.Advance(FMath::Clamp(Kerb,0.,1.),Tuning.RumbleFreqRadS,Dt);
    Phase=FMath::Fmod(Phase+2.*UE_DOUBLE_PI*(8.+6.*Pace)*Dt,200.*UE_DOUBLE_PI);
    const double Vibration=(.16*Pace+1.1*Bump*Moving)*(.65*FMath::Sin(Phase)+.35*FMath::Sin(Phase*1.37));
    // Visuals 3.2B: Decoupled high-frequency Hood/mounted micro-vibration (19 Hz + 31 Hz incommensurate dual-sine),
    // strictly gated by Moving so stationary == exact 0.0 (RenderStability <= 1.40 untouched).
    if (Moving > 1.e-6)
    {
        HoodMicroPhase1=FMath::Fmod(HoodMicroPhase1+2.*UE_DOUBLE_PI*Tuning.HoodMicroVibFreq1Hz*(0.85+0.30*Pace)*Dt,200.*UE_DOUBLE_PI);
        HoodMicroPhase2=FMath::Fmod(HoodMicroPhase2+2.*UE_DOUBLE_PI*Tuning.HoodMicroVibFreq2Hz*(0.85+0.30*Pace)*Dt,200.*UE_DOUBLE_PI);
        const double MicroAmp = Moving * FMath::Clamp(0.28 * Pace + 0.72 * Bump, 0.0, 1.0);
        const double WaveZ = 0.62 * FMath::Sin(HoodMicroPhase1) + 0.38 * FMath::Sin(HoodMicroPhase2);
        const double WaveP = 0.58 * FMath::Cos(HoodMicroPhase1) + 0.42 * FMath::Sin(HoodMicroPhase2);
        const double WaveR = 0.55 * FMath::Sin(HoodMicroPhase1 + 1.1) + 0.45 * FMath::Cos(HoodMicroPhase2);
        HoodMicroVibrationZCm = Tuning.HoodMicroVibMaxZCm * MicroAmp * WaveZ;
        LastHoodMicroPitchDeg = Tuning.HoodMicroVibMaxPitchDeg * MicroAmp * WaveP;
        LastHoodMicroRollDeg  = Tuning.HoodMicroVibMaxRollDeg * MicroAmp * WaveR;
    }
    else
    {
        HoodMicroVibrationZCm = 0.0;
        LastHoodMicroPitchDeg = 0.0;
        LastHoodMicroRollDeg  = 0.0;
    }

    // Critically-damped 70% road-slope pitch follower (4.0 rad/s), safely clamped so sudden
    // grade spikes never jolt the horizon while 3D uphill climbs (Spa Eau Rouge +16.8%) stay open.
    const double SafeGrade=FMath::IsFinite(Context.RoadGrade) ? Context.RoadGrade : 0.0;
    const double ClampedRoadPitchDeg=FMath::Clamp(
        FMath::RadiansToDegrees(FMath::Atan(SafeGrade)),
        -Tuning.SlopeMaxRoadPitchDeg,Tuning.SlopeMaxRoadPitchDeg);
    SlopePitchDeg=SlopePitch.Advance(ClampedRoadPitchDeg*Tuning.SlopeFollowGain,Tuning.SlopeFreqRadS,Dt);

    LastLag=Lag;
    LastVibration=Vibration;

    // Small additive motion on top of the actual suspension. Positive UE roll
    // lowers the right sill, so a right turn loads the left side.
    BodyLean=FRotator(.95*LongitudinalG,0,-1.25*LateralG);
    BodyHeave=.65*Vibration;

    if (bWasUpdated && AppliedView!=View)
    {
        ResetCollisionShock();
    }
    AdvanceCollisionShock(Dt);
    ComposePose(Pace,Lag,Vibration,Context.HeightOffsetCm,Context.FovOffsetDeg,
        Context.FinishSweepAlpha,Context.FinishOrbitDeg,
        Context.FinishExtraArmCm,Context.FinishExtraHeightCm,Context.FinishTargetFovDeg);
    ApplyLook(Dt,Look);
}

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourLookChecks,"UnrealTour.Camera.Look",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourLookChecks::RunTest(const FString&)
{
    using EGlance=FTourLookInput::EGlance;
    for (int Hz : {30,60,120})
    {
        FTourChaseCamera Rig;
        auto Tick=[&](FTourLookInput Input) { Rig.Update(1./Hz,FVector::ZeroVector,0.,0.,0.,Input); };
        Tick({});
        const FVector Home=Rig.Offset;
        FTourLookInput Drag;
        Drag.bDragging=true;
        Drag.MouseDelta={2000.,1000.};
        Tick(Drag);
        TestTrue(TEXT("Mouse wraps beyond 360 and clamps pitch"), FMath::IsNearlyEqual(Rig.Aim.Yaw,80.)
            && Rig.Offset.Z>380. && Rig.Offset.Z<530.);
        const FVector High=Rig.Offset;
        Drag.MouseDelta=FVector2D::ZeroVector;
        Tick(Drag);
        TestTrue(TEXT("Holding without moving stays in orbit"),Rig.Offset.Equals(High,.01));
        Drag.Glance=EGlance::Rear;
        Tick(Drag);
        TestTrue(TEXT("Rear cut is instant"),Rig.bGlanceCut && Rig.Offset.X>480.);
        Tick(Drag);
        TestFalse(TEXT("No repeated cuts while held"),Rig.bGlanceCut);
        Drag.Glance=EGlance::None;
        Tick(Drag);
        TestTrue(TEXT("Held mouse restores the previous orbit"),Rig.Offset.Equals(High,.01));
        Tick({});
        TestTrue(TEXT("Release begins smooth return"),Rig.Aim.Yaw>60. && Rig.Aim.Yaw<80.);
        FTourLookInput Pad;
        Pad.Stick={.06,-.04};
        for (int I=0; I<Hz; ++I) Tick(Pad);
        TestTrue(TEXT("Stick drift permits return"),Rig.Offset.Equals(Home,.01));
        Rig.CycleView();
        Pad.Stick={1.,0.};
        for (int I=0; I<Hz; ++I) Tick(Pad);
        TestTrue(TEXT("Stick rate and yaw wrapping are frame independent"),
            FMath::IsNearlyEqual(Rig.Aim.Yaw,-170.,.001) && Rig.Offset.X>600.);
        Tick({});
        TestTrue(TEXT("Spring takes short way back"),Rig.Aim.Yaw>-170. && Rig.Aim.Yaw<-140.);
        Rig.Reset();
        Tick({EGlance::Left});
        TestTrue(TEXT("Far left"),Rig.Offset.Y>620. && Rig.Aim.Yaw==-90.);
        Tick({EGlance::Right});
        TestTrue(TEXT("Far right"),Rig.Offset.Y<-620. && Rig.Aim.Yaw==90.);
        Rig.CycleView();
        Tick({});
        const FVector Hood=Rig.Offset;
        Tick({EGlance::Rear});
        TestTrue(TEXT("Rear hood sightline clears roof"),
            FMath::IsNearlyEqual(Rig.Offset.X,Hood.X,.01) &&
            FMath::IsNearlyEqual(Rig.Offset.Y,Hood.Y,.01) &&
            Rig.Offset.Z>Hood.Z+90. && Rig.Aim.Pitch>0.);
        Tick(Pad);
        TestTrue(TEXT("Stick turns head without moving hood camera"),
            FMath::IsNearlyEqual(Rig.Offset.X,Hood.X,.01) &&
            FMath::IsNearlyEqual(Rig.Offset.Y,Hood.Y,.01) &&
            Rig.Aim.Yaw>0.);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourChaseChecks,"UnrealTour.Camera.Response",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourChaseChecks::RunTest(const FString&)
{
    FTourChaseCamera Rig;
    for (int Hz : {30,60,120})
    {
        Rig.Reset();
        for (int I=0; I<=Hz; ++I)
            Rig.Update(1./Hz,FVector(75.-8.*I/Hz,7.*I/Hz,0),0,25.,0.);
        TestTrue(TEXT("FOV reaches its limit"),Rig.Fov>77.9 && Rig.Fov<=78.01);
        TestTrue(TEXT("Braking dives the nose"),Rig.BodyLean.Pitch<-.7);
        TestTrue(TEXT("Right turn loads the left and banks into the corner"),
            Rig.BodyLean.Roll<0. && Rig.Aim.Roll>0. && Rig.Aim.Yaw<0. && Rig.Offset.Y>0.);
    }
    Rig.Reset();
    Rig.Update(.1,FVector::ZeroVector,0,0,1.);
    TestTrue(TEXT("Stationary and level after reset"),Rig.BodyLean.IsZero() && Rig.BodyHeave==0. && FMath::IsNearlyEqual(Rig.Fov,75.,1e-6));
    Rig.CycleView();
    Rig.Update(.1,FVector::ZeroVector,0,0,0.);
    TestTrue(TEXT("Far view lengthens the boom"),Rig.Offset.X<-640. && Rig.Offset.X>-760.);
    Rig.CycleView();
    Rig.Update(.1,FVector::ZeroVector,0,0,0.);
    TestTrue(TEXT("Hood is forward"),Rig.Offset.X>0.);
    Rig.CycleView();
    TestTrue(TEXT("Cycle advances to Roof"),Rig.View==FTourChaseCamera::EView::Roof);
    Rig.CycleView();
    TestTrue(TEXT("Cycle advances to Onboard"),Rig.View==FTourChaseCamera::EView::Onboard);
    Rig.CycleView();
    TestTrue(TEXT("Cycle advances to Bumper"),Rig.View==FTourChaseCamera::EView::Bumper);
    Rig.CycleView();
    TestTrue(TEXT("Cycle restores chase"),Rig.View==FTourChaseCamera::EView::Close);
    const auto Bend=TourCircuit::FLayout().Bends[0];
    const double Inside=FMath::Sign(Bend.SignedAngle)*(TourCircuit::Edge+51.);
    TestTrue(TEXT("Rumble only on raised bands"),
        Rig.KerbAt((Bend.Entry+Bend.Exit)*.5,Inside,TourCircuit::Edge)>.99 &&
        Rig.KerbAt(0.,Inside,TourCircuit::Edge)==0.);

    // Quantitative BEFORE (Legacy) vs AFTER corner + steering-release transient
    // across 80, 140, 200 km/h and 30, 60, 120 Hz.
    struct FCamMetrics
    {
        double PeakOrbitDeg=0., PeakOffsetYCm=0., PeakAimYawDeg=0., PeakCarShiftDeg=0., PeakRollDeg=0.;
        double SettleAim05Ms=0., SettleOrbit05Ms=0., PostReleaseOvershootDeg=0., MaxPhaseDriftDeg=0.;
    };
    auto MeasureCornerRelease=[](const FTourChaseCamera::FTuning& Tuning, double Kph, int32 Hz)
    {
        FTourChaseCamera Cam;
        Cam.Tuning=Tuning;
        Cam.Reset();
        const double Dt=1./double(Hz);
        const double V=Kph/3.6;
        // Realistic GT3 cornering lateral acceleration at 80/140/200 km/h (m/s^2).
        const double LatG=Kph<=90. ? 1.40 : (Kph<=160. ? 1.60 : 1.80);
        const double YawRateRadS=(LatG*9.81)/V;
        const int32 HoldSteps=FMath::RoundToInt32(1.5*Hz);
        const int32 TotalSteps=FMath::RoundToInt32(3.0*Hz);
        double HeadingRad=0.;
        FCamMetrics M;
        double ReleaseAimYaw=0., ReleaseOrbit=0.;
        for (int32 K=0; K<TotalSteps; ++K)
        {
            const bool bTurning=K<HoldSteps;
            const double YrRad=bTurning ? YawRateRadS : 0.;
            HeadingRad+=YrRad*Dt;
            const FVector Vel(V*FMath::Cos(HeadingRad),V*FMath::Sin(HeadingRad),0.);
            Cam.Update(Dt,Vel,FMath::RadiansToDegrees(HeadingRad),FMath::RadiansToDegrees(YrRad),0.);
            const double OrbitDeg=FMath::RadiansToDegrees(FMath::Atan2(-Cam.Offset.Y,-Cam.Offset.X));
            const double AimYawDeg=Cam.Aim.Yaw;
            const double CarShiftDeg=AimYawDeg-OrbitDeg;
            M.PeakOrbitDeg=FMath::Max(M.PeakOrbitDeg,FMath::Abs(OrbitDeg));
            M.PeakOffsetYCm=FMath::Max(M.PeakOffsetYCm,FMath::Abs(Cam.Offset.Y));
            M.PeakAimYawDeg=FMath::Max(M.PeakAimYawDeg,FMath::Abs(AimYawDeg));
            M.PeakCarShiftDeg=FMath::Max(M.PeakCarShiftDeg,FMath::Abs(CarShiftDeg));
            M.PeakRollDeg=FMath::Max(M.PeakRollDeg,FMath::Abs(Cam.Aim.Roll));
            if (K==HoldSteps-1)
            {
                ReleaseAimYaw=AimYawDeg;
                ReleaseOrbit=OrbitDeg;
            }
            else if (K>=HoldSteps)
            {
                const double ElapsedMs=double(K-HoldSteps+1)*Dt*1000.;
                if (FMath::Abs(AimYawDeg)>.5) M.SettleAim05Ms=ElapsedMs;
                if (FMath::Abs(OrbitDeg)>.5) M.SettleOrbit05Ms=ElapsedMs;
                // Reversal past zero relative to cornering sign.
                if (ReleaseAimYaw<0. && AimYawDeg>0.)
                    M.PostReleaseOvershootDeg=FMath::Max(M.PostReleaseOvershootDeg,AimYawDeg);
                // Differential phase drift between normalized Aim.Yaw and Orbit decay envelopes.
                if (FMath::Abs(ReleaseOrbit)>.1 && FMath::Abs(ReleaseAimYaw)>.1)
                {
                    const double NormOrbit=OrbitDeg/ReleaseOrbit;
                    const double NormAim=AimYawDeg/ReleaseAimYaw;
                    M.MaxPhaseDriftDeg=FMath::Max(M.MaxPhaseDriftDeg,
                        FMath::Abs(NormAim-NormOrbit)*FMath::Abs(ReleaseOrbit));
                }
            }
        }
        return M;
    };
    for (double Kph : {80., 140., 200.})
    {
        double MinSettle=1e9, MaxSettle=0.;
        for (int32 Hz : {30, 60, 120})
        {
            const FCamMetrics Before=MeasureCornerRelease(FTourChaseCamera::FTuning::Legacy(),Kph,Hz);
            const FCamMetrics After=MeasureCornerRelease(FTourChaseCamera::FTuning{},Kph,Hz);
            MinSettle=FMath::Min(MinSettle,After.SettleAim05Ms);
            MaxSettle=FMath::Max(MaxSettle,After.SettleAim05Ms);
            if (Hz==60)
            {
                UE_LOG(LogTemp,Display,
                    TEXT("TOUR CAM %.0fkph@%dHz BEFORE orbit=%.2fdeg(%.1fcm) aim=%.2fdeg shift=%.2fdeg roll=%.2fdeg settleAim=%.0fms settleOrb=%.0fms phaseDrift=%.3fdeg | AFTER orbit=%.2fdeg(%.1fcm) aim=%.2fdeg shift=%.2fdeg roll=%.2fdeg settleAim=%.0fms settleOrb=%.0fms phaseDrift=%.3fdeg over=%.4fdeg"),
                    Kph,Hz,
                    Before.PeakOrbitDeg,Before.PeakOffsetYCm,Before.PeakAimYawDeg,Before.PeakCarShiftDeg,Before.PeakRollDeg,Before.SettleAim05Ms,Before.SettleOrbit05Ms,Before.MaxPhaseDriftDeg,
                    After.PeakOrbitDeg,After.PeakOffsetYCm,After.PeakAimYawDeg,After.PeakCarShiftDeg,After.PeakRollDeg,After.SettleAim05Ms,After.SettleOrbit05Ms,After.MaxPhaseDriftDeg,After.PostReleaseOvershootDeg);
            }
            TestTrue(FString::Printf(TEXT("Chase cam %.0fkph@%dHz tightens boom/heading/roll and cuts settle time with zero reversal"),Kph,Hz),
                After.PeakOrbitDeg<Before.PeakOrbitDeg*.45 &&
                After.PeakAimYawDeg<Before.PeakAimYawDeg*.48 &&
                After.PeakCarShiftDeg<1.0 &&
                After.PeakRollDeg<.55 &&
                After.SettleAim05Ms<=150. &&
                After.SettleAim05Ms<Before.SettleAim05Ms*.55 &&
                After.PostReleaseOvershootDeg<1e-6 &&
                After.MaxPhaseDriftDeg<Before.MaxPhaseDriftDeg*.40);
        }
        // Frame-rate invariance across 30/60/120 Hz (within one 30 Hz tick = 33.4 ms).
        TestTrue(FString::Printf(TEXT("Chase cam %.0fkph settle time is frame-rate consistent across 30/60/120 Hz"),Kph),
            (MaxSettle-MinSettle)<=34.);
    }
    return true;
}
#endif
