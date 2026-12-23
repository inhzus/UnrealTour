#include "TourSteering.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Stage 8 acceptance: Ackermann geometry, steering-wheel/rack mapping,
// self-aligning torque and FFB basis, progressive input/pedal curves and
// motion feel hooks. Prints TOUR STEER rows.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSteeringPhysicsTest,"UnrealTour.Drive.SteeringPhysics",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourSteeringPhysicsTest::RunTest(const FString&)
{
    using namespace TourSteering;
    const auto Print=[](const FString& Text){ UE_LOG(LogTemp,Display,TEXT("TOUR STEER %s"),*Text); };
    FSteerGeometry G;

    // 1. Ackermann geometry.
    {
        const FAnglePair Zero=Ackermann(0.,G);
        TestTrue(TEXT("Zero centre angle gives zero wheel angles"),Zero.InnerRad==0.&&Zero.OuterRad==0.);
        const FAnglePair A=Ackermann(FMath::DegreesToRadians(20.),G);
        const double Wb=G.WheelbaseM,Track=G.TrackM;
        const double R=Wb/FMath::Tan(FMath::DegreesToRadians(20.));
        const double InnerRef=FMath::Atan2(Wb,R-Track*.5);
        const double OuterRef=FMath::Atan2(Wb,R+Track*.5);
        Print(FString::Printf(TEXT("ackermann20 inner_deg=%.4f outer_deg=%.4f ref=%.4f/%.4f"),
            FMath::RadiansToDegrees(A.InnerRad),FMath::RadiansToDegrees(A.OuterRad),
            FMath::RadiansToDegrees(InnerRef),FMath::RadiansToDegrees(OuterRef)));
        TestTrue(TEXT("Inner wheel steers more than outer"),A.InnerRad>A.OuterRad&&A.OuterRad>0.);
        TestTrue(TEXT("Ackermann matches closed-form geometry"),
            FMath::Abs(A.InnerRad-InnerRef)<1e-9&&FMath::Abs(A.OuterRad-OuterRef)<1e-9);
        TestTrue(TEXT("Average is near the centre angle"),
            FMath::Abs(.5*(A.InnerRad+A.OuterRad)-FMath::DegreesToRadians(20.))<.02);
        const FAnglePair L=Ackermann(FMath::DegreesToRadians(-20.),G);
        TestTrue(TEXT("Ackermann mirrors left/right"),
            FMath::Abs(L.InnerRad+A.InnerRad)<1e-9&&FMath::Abs(L.OuterRad+A.OuterRad)<1e-9);
        G.AckermannFactor=0.;
        const FAnglePair P=Ackermann(FMath::DegreesToRadians(20.),G);
        TestTrue(TEXT("Parallel steering gives equal wheel angles"),
            FMath::Abs(P.InnerRad-P.OuterRad)<1e-9&&FMath::Abs(P.InnerRad-FMath::DegreesToRadians(20.))<1e-9);
        G.AckermannFactor=1.;
    }

    // 2. Steering wheel ratio and lock.
    {
        const double SwMax=SteeringWheelFromCenterAngle(G.MaxSteerRad,G);
        TestTrue(TEXT("Steering wheel angle scales by ratio"),
            FMath::Abs(SwMax-G.MaxSteerRad*G.SteeringRatio)<1e-9);
        TestTrue(TEXT("Centre angle is limited by lock"),
            FMath::Abs(CenterAngleFromSteeringWheel(SwMax*2.,G)-G.MaxSteerRad)<1e-9);
        TestTrue(TEXT("Steering mapping is antisymmetric"),
            FMath::Abs(CenterAngleFromSteeringWheel(-SwMax*.5,G)+CenterAngleFromSteeringWheel(SwMax*.5,G))<1e-9);
    }

    // 3. Self-aligning torque / FFB basis.
    {
        FSteerGeometry S=G;
        const auto Zero=FeedbackFromTire(0.,0.,0.,S);
        TestTrue(TEXT("Zero force gives zero torque and FFB"),Zero.KingpinMomentNm==0.&&Zero.FfbNormalized==0.);
        const auto Pos=FeedbackFromTire(-4000.,-45.,.08,S);
        const auto Neg=FeedbackFromTire(4000.,45.,-.08,S);
        TestTrue(TEXT("Feedback reverses with lateral force"),Pos.FfbNormalized*Neg.FfbNormalized<0.);
        TestTrue(TEXT("FFB is bounded in [-1,1]"),FMath::Abs(Pos.FfbNormalized)<=1.&&FMath::Abs(Neg.FfbNormalized)<=1.);
        const auto Huge=FeedbackFromTire(-30000.,-500.,.2,S);
        TestTrue(TEXT("Servo clamps extreme wheel torque and saturates FFB"),
            FMath::Abs(Huge.SteeringWheelTorqueNm)<=35.+1e-9&&Huge.FfbNormalized>=-1.&&Huge.FfbNormalized<=1.);
        // Increasing lateral force increases wheel torque monotonically up to servo limit.
        double Prev=0.;
        bool bMono=true;
        for (double F=100.; F<=5000.; F+=500.)
        {
            const auto R=FeedbackFromTire(-F,-F*.012,.06,S);
            if (FMath::Abs(R.SteeringWheelTorqueNm)<Prev-1e-9) bMono=false;
            Prev=FMath::Abs(R.SteeringWheelTorqueNm);
        }
        TestTrue(TEXT("Wheel torque rises monotonically with lateral force"),bMono&&Prev>0.);
        // Aligning torque contribution sign opposes tire slip direction.
        const auto AlignOnly=FeedbackFromTire(0.,-45.,.06,S);
        TestTrue(TEXT("Tire aligning torque contributes with its sign"),AlignOnly.KingpinMomentNm<0.);
        Print(FString::Printf(TEXT("ffb pos=%.4f neg=%.4f wheel_torque=%.3fNm sat=%.2f"),
            Pos.FfbNormalized,Neg.FfbNormalized,Pos.SteeringWheelTorqueNm,Huge.FfbNormalized));
    }

    // 4. Input and pedal curves.
    {
        FInputFilter F;
        F.Deadzone=.10;
        F.CurveExponent=1.5;
        TestTrue(TEXT("Stick inside deadzone is neutral"),ApplyCurve(.08,F)==0.);
        TestTrue(TEXT("Full stick maps to one"),FMath::IsNearlyEqual(ApplyCurve(1.,F),1.,1e-9));
        TestTrue(TEXT("Negative stick mirrors"),FMath::IsNearlyEqual(ApplyCurve(-.6,F),-ApplyCurve(.6,F),1e-9));
        double Prev=-1.;
        bool bMono=true;
        for (int32 K=0; K<=100; ++K)
        {
            const double V=ApplyCurve(K/100.,F);
            if (V<Prev-1e-9) bMono=false;
            Prev=V;
        }
        TestTrue(TEXT("Steering curve is monotonic"),bMono);
        TestTrue(TEXT("Curve is progressive"),ApplyCurve(.55,F)<.55&&ApplyCurve(.55,F)>.1);
        TestTrue(TEXT("Pedal deadzone and exponent behave"),
            ApplyPedalCurve(.05,1.5,.1)==0.&&FMath::IsNearlyEqual(ApplyPedalCurve(1.,1.5,.1),1.,1e-9)&&
            ApplyPedalCurve(.55,1.5,.1)<.55);
        FInputFilter Lin;
        Lin.Deadzone=0.;
        Lin.CurveExponent=1.;
        TestTrue(TEXT("Linear filter is identity in range"),
            FMath::IsNearlyEqual(ApplyCurve(.42,Lin),.42,1e-9)&&ApplyCurve(1.4,Lin)==1.);
    }

    // 5. Progressive steering filter: tap, release, reversal, rate independence.
    {
        FInputFilter F;
        F.DigitalRatePerS=5.25;
        F.ReturnRatePerS=11.;
        F.ReverseRatePerS=13.;
        auto Run=[&](double Dt,double Seconds,bool bDigital)
        {
            FSteerState S;
            const int32 Steps=FMath::RoundToInt32(Seconds/Dt);
            for (int32 K=0; K<Steps; ++K)
            {
                const double T=K*Dt;
                const double Target=T<.10 ? 1. : (T<.30 ? 0. : -1.);
                StepSteer(S,Target,Dt,bDigital,F);
            }
            return S.AngleRad;
        };
        double Tap30,Tap120,Release,Hold;
        {
            FSteerState S;
            for (int32 K=0; K<12; ++K) StepSteer(S,1.,1./120.,true,F);
            Tap120=S.AngleRad;
            for (int32 K=0; K<24; ++K) StepSteer(S,0.,1./120.,true,F);
            Release=S.AngleRad;
        }
        {
            FSteerState S;
            for (int32 K=0; K<120; ++K) StepSteer(S,1.,1./120.,true,F);
            Hold=S.AngleRad;
        }
        Tap30=Run(1./30.,.10,true);
        Print(FString::Printf(TEXT("steer tap100ms=%.4f tap30=%.4f release200ms=%.4f hold1s=%.4f"),Tap120,Tap30,Release,Hold));
        TestTrue(TEXT("100 ms key tap gives partial lock"),Tap120>.3&&Tap120<.55);
        TestTrue(TEXT("Release decays quickly"),Release<.05);
        TestTrue(TEXT("Full hold approaches target"),Hold>.99);
        TestTrue(TEXT("Tap is frame-rate consistent"),FMath::Abs(Tap120-Tap30)<.02);
        FSteerState A,B;
        for (int32 K=0; K<60; ++K) { StepSteer(A,1.,1./60.,false,F); StepSteer(B,1.,1./120.,false,F); StepSteer(B,1.,1./120.,false,F); }
        TestTrue(TEXT("Analog filter is consistent across substeps"),FMath::Abs(A.AngleRad-B.AngleRad)<1e-3);
        FSteerState R;
        for (int32 K=0; K<120; ++K) StepSteer(R,1.,1./120.,true,F);
        for (int32 K=0; K<12; ++K) StepSteer(R,-1.,1./120.,true,F);
        TestTrue(TEXT("Reversal crosses zero within 100 ms"),R.AngleRad<-.2);
    }

    // 6. Motion-feel hooks.
    {
        FFeelInput In;
        In.SpeedMps=30.;
        In.LateralG=1.1;
        In.LongitudinalG=-.6;
        In.RollRad=FMath::DegreesToRadians(1.5);
        In.PitchRad=FMath::DegreesToRadians(-1.0);
        In.HeaveM=.02;
        In.KerbImpulse=.5;
        const auto O0=EvaluateFeel(FFeelInput{},1.);
        const auto O=EvaluateFeel(In,1.);
        Print(FString::Printf(TEXT("feel fov=%.3f roll=%.3f pitch=%.3f heave=%.4f shake=%.3f"),
            O.FovOffsetDeg,O.HorizonRollDeg,O.BoomPitchDeg,O.HeaveOffsetM,O.ShakeAmplitude));
        TestTrue(TEXT("Motion feel hooks are finite and bounded"),
            FMath::IsFinite(O.FovOffsetDeg)&&FMath::Abs(O.HorizonRollDeg)<=6.&&FMath::Abs(O.BoomPitchDeg)<=4.&&
            FMath::Abs(O.HeaveOffsetM)<=.08&&O.ShakeAmplitude>=0.&&O.ShakeAmplitude<=1.5);
        TestTrue(TEXT("Empty input produces zero output"),O0.FovOffsetDeg==0.&&O0.ShakeAmplitude==0.);
        TestTrue(TEXT("Shake increases with lateral/kerb input"),O.ShakeAmplitude>=O0.ShakeAmplitude);
        const auto O2=EvaluateFeel(In,2.);
        TestTrue(TEXT("Motion scale scales bounded response"),FMath::Abs(O2.HorizonRollDeg)>=FMath::Abs(O.HorizonRollDeg)-1e-9);
    }
    return true;
}
#endif
