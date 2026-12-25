#include "TourChaseCamera.h"
#include "../Track/CircuitLayout.h"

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

void FTourChaseCamera::CycleView()
{
    View=View==EView::Close ? EView::Far : View==EView::Far ? EView::Hood : EView::Close;
}

void FTourChaseCamera::Reset()
{
    const EView Selected=View;
    const FTuning SavedTuning=Tuning;
    *this=FTourChaseCamera();
    View=Selected;
    Tuning=SavedTuning;
}

double FTourChaseCamera::KerbAt(double Station, double SignedOffset, double HalfWidth)
{
    // The contact plane is flat. Match the 103 cm painted bands and bend
    // intervals in CircuitRoad, ignoring straight shoulders and runoff.
    const double Across=FMath::Abs(SignedOffset)-HalfWidth;
    if (Across<=0. || Across>=103.) return 0.;
    static const TourCircuit::FLayout Course;
    for (const auto& Bend : Course.Bends)
    {
        const bool Inside=SignedOffset*Bend.SignedAngle>0.;
        const double Start=Inside ? Bend.Entry+600. : (Bend.Entry+Bend.Exit)*.5+500.;
        const double End=Inside ? Bend.Exit-600. : Bend.Exit+1650.;
        const double Blend=Inside ? 650. : 800.;
        if (Station>Start-Blend && Station<End+Blend)
            return FMath::SmoothStep(Start-Blend,Start,Station)*(1.-FMath::SmoothStep(End,End+Blend,Station))
                * FMath::Sin(UE_DOUBLE_PI*Across/103.);
    }
    return 0.;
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
    else if (!Active)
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
    if (View!=EView::Hood)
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

    // Keep the hood mount fixed. Raise the sightline over the roof when
    // facing aft, instead of pointing into the windscreen.
    Aim.Yaw+=Yaw;
    const double Rear=FMath::SmoothStep(95.,155.,FMath::Abs(Yaw));
    Aim.Pitch=FMath::Max(Aim.Pitch+Pitch,FMath::Lerp(-29.,3.,Rear));
}

void FTourChaseCamera::Update(double Dt, const FVector& VelocityMps, double Heading, double YawRateDeg,
                             double Kerb, const FTourLookInput& Look)
{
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
    const double Bump=Rumble.Advance(FMath::Clamp(Kerb,0.,1.),Tuning.RumbleFreqRadS,Dt);
    Phase=FMath::Fmod(Phase+2.*UE_DOUBLE_PI*(8.+6.*Pace)*Dt,200.*UE_DOUBLE_PI);
    const double Vibration=(.16*Pace+1.1*Bump*Moving)*(.65*FMath::Sin(Phase)+.35*FMath::Sin(Phase*1.37));

    // Small additive motion on top of the actual suspension. Positive UE roll
    // lowers the right sill, so a right turn loads the left side.
    BodyLean=FRotator(.95*LongitudinalG,0,-1.25*LateralG);
    BodyHeave=.65*Vibration;
    Fov=58.+14.*FMath::SmoothStep(0.,1.,Pace);
    if (View==EView::Hood)
    {
        Offset=FVector(86.-3.*LongitudinalG,0,79.+.4*Vibration);
        Aim=FRotator(-4.+.75*LongitudinalG,Lag*Tuning.HoodYawLagScale,Tuning.HoodAimRollDegPerG*LateralG);
        Fov+=12.;
        ApplyLook(Dt,Look);
        return;
    }

    const bool Far=View==EView::Far;
    const double Arm=(Far ? 1110. : 905.)-105.*Pace;
    const double Height=(Far ? 265. : 176.)+8.*Pace;
    // Anchor the lower bumper above the instruments as the lens widens.
    // Leave longitudinal response outside that compensation so it reads as movement.
    const double Pitch=FMath::RadiansToDegrees(FMath::Atan2(Height+43.,Arm-210.)
        -FMath::Atan(.37*FMath::Tan(FMath::DegreesToRadians(Fov*.5))));
    const double Orbit=Lag-Tuning.OrbitLateralDegPerG*LateralG;
    Offset=FRotator(0,Orbit,0).RotateVector(FVector(-Arm-Tuning.BoomSurgeStretchCmPerG*LongitudinalG,0,
        Height+Tuning.BoomSurgeLiftCmPerG*LongitudinalG+Vibration));
    Aim=FRotator(-Pitch+Tuning.AimSurgePitchDegPerG*LongitudinalG+.025*Vibration,
        Orbit+Tuning.AimLateralLeadDegPerG*LateralG,Tuning.AimRollDegPerG*LateralG+.038*Vibration);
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
            && Rig.Offset.Z>600. && Rig.Offset.Z<710.);
        const FVector High=Rig.Offset;
        Drag.MouseDelta=FVector2D::ZeroVector;
        Tick(Drag);
        TestTrue(TEXT("Holding without moving stays in orbit"),Rig.Offset.Equals(High,.01));
        Drag.Glance=EGlance::Rear;
        Tick(Drag);
        TestTrue(TEXT("Rear cut is instant"),Rig.bGlanceCut && Rig.Offset.X>900.);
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
            FMath::IsNearlyEqual(Rig.Aim.Yaw,-170.,.001) && Rig.Offset.X>1000.);
        Tick({});
        TestTrue(TEXT("Spring takes short way back"),Rig.Aim.Yaw>-170. && Rig.Aim.Yaw<-140.);
        Rig.Reset();
        Tick({EGlance::Left});
        TestTrue(TEXT("Far left"),Rig.Offset.Y>1100. && Rig.Aim.Yaw==-90.);
        Tick({EGlance::Right});
        TestTrue(TEXT("Far right"),Rig.Offset.Y<-1100. && Rig.Aim.Yaw==90.);
        Rig.CycleView();
        Tick({});
        const FVector Hood=Rig.Offset;
        Tick({EGlance::Rear});
        TestTrue(TEXT("Rear hood sightline clears roof"),Rig.Offset.Equals(Hood) && Rig.Aim.Pitch>0.);
        Tick(Pad);
        TestTrue(TEXT("Stick turns head without moving hood camera"),Rig.Offset.Equals(Hood) && Rig.Aim.Yaw>0.);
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
        TestTrue(TEXT("FOV reaches its limit"),Rig.Fov>71.9 && Rig.Fov<=72.);
        TestTrue(TEXT("Braking dives the nose"),Rig.BodyLean.Pitch<-.7);
        TestTrue(TEXT("Right turn loads the left and banks into the corner"),
            Rig.BodyLean.Roll<0. && Rig.Aim.Roll>0. && Rig.Aim.Yaw<0. && Rig.Offset.Y>0.);
    }
    Rig.Reset();
    Rig.Update(.1,FVector::ZeroVector,0,0,1.);
    TestTrue(TEXT("Stationary and level after reset"),Rig.BodyLean.IsZero() && Rig.BodyHeave==0. && Rig.Fov==58.);
    Rig.CycleView();
    Rig.Update(.1,FVector::ZeroVector,0,0,0.);
    TestTrue(TEXT("Far view lengthens the boom"),Rig.Offset.X<-1000.);
    Rig.CycleView();
    Rig.Update(.1,FVector::ZeroVector,0,0,0.);
    TestTrue(TEXT("Hood is forward"),Rig.Offset.X>0.);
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
