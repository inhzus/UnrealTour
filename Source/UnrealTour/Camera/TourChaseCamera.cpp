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
    *this=FTourChaseCamera();
    View=Selected;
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

void FTourChaseCamera::Update(double Dt, const FVector& VelocityMps, double Heading, double YawRateDeg, double Kerb)
{
    const double Kph=VelocityMps.Size2D()*3.6;
    // Velocity is sampled pre-physics. The change belongs to the preceding step.
    const FVector Acceleration=PreviousDt>0. ? (VelocityMps-PreviousVelocity)/(9.81*PreviousDt) : FVector::ZeroVector;
    PreviousVelocity=VelocityMps;
    PreviousDt=Dt;
    const FVector LocalG=FRotator(0,Heading,0).UnrotateVector(Acceleration);
    LongitudinalG=Surge.Advance(FMath::Clamp(LocalG.X,-1.4,1.),19.,Dt);
    LateralG=Sway.Advance(FMath::Clamp(LocalG.Y,-1.4,1.4),16.,Dt);
    const double Pace=Speed.Advance(FMath::Clamp(Kph/240.,0.,1.),7.,Dt);
    const double Moving=FMath::SmoothStep(0.,35.,Kph);
    const double Lag=YawLag.Advance(FMath::Clamp(-YawRateDeg*.19,-7.,7.)*Moving,13.,Dt);
    const double Bump=Rumble.Advance(FMath::Clamp(Kerb,0.,1.),40.,Dt);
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
        Aim=FRotator(-4.+.75*LongitudinalG,Lag*.12,.45*LateralG);
        Fov+=12.;
        return;
    }

    const bool Far=View==EView::Far;
    const double Arm=(Far ? 1110. : 905.)-105.*Pace;
    const double Height=(Far ? 265. : 176.)+8.*Pace;
    // Anchor the lower bumper above the instruments as the lens widens.
    // Leave longitudinal response outside that compensation so it reads as movement.
    const double Pitch=FMath::RadiansToDegrees(FMath::Atan2(Height+43.,Arm-210.)
        -FMath::Atan(.37*FMath::Tan(FMath::DegreesToRadians(Fov*.5))));
    const double Orbit=Lag-2.6*LateralG;
    Offset=FRotator(0,Orbit,0).RotateVector(FVector(-Arm-39.*LongitudinalG,0,
        Height+8.*LongitudinalG+Vibration));
    Aim=FRotator(-Pitch+.35*LongitudinalG+.025*Vibration,Orbit+2.4*LateralG,.95*LateralG+.038*Vibration);
}

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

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
    return true;
}
#endif
