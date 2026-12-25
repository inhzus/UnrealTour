#include "TourSteering.h"
#include "TourContact.h"
#include "../TourVehicleRegistry.h"
#include "../../Camera/TourChaseCamera.h"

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

    // 7. Steering return & reversal BEFORE (11/13/11) vs AFTER (18/22/16) across
    //    keyboard, gamepad, and wheel at 30, 60, and 120 Hz.
    {
        FInputFilter LegacyKb;
        LegacyKb.DigitalRatePerS=5.25; LegacyKb.ReturnRatePerS=11.; LegacyKb.ReverseRatePerS=13.; LegacyKb.WheelRatePerS=11.;
        FInputFilter LegacyPad=LegacyKb; LegacyPad.QuadraticMix=.48;
        FInputFilter LegacyWhl=LegacyKb; LegacyWhl.Deadzone=0.; LegacyWhl.WheelRatePerS=18.; LegacyWhl.ReturnRatePerS=18.;

        FInputFilter AfterKb; // default 5.25 / 18.0 / 22.0 / 16.0
        FInputFilter AfterPad; AfterPad.QuadraticMix=.48;
        FInputFilter AfterWhl; AfterWhl.Deadzone=0.; AfterWhl.WheelRatePerS=18.; AfterWhl.ReturnRatePerS=18.;

        struct FReturnMetrics { double Ret95To05Ms=0., Ret95To01Ms=0., RevZeroMs=0., Tap100=0., Rel200=0., Rev100=0.; bool bOvershoot=false; };
        auto MeasureReturn=[](const FInputFilter& F, bool bDigital, int32 Hz)
        {
            const double Dt=1./double(Hz);
            FReturnMetrics M;
            // 95% -> 5% and 95% -> 1% return to center.
            FSteerState S; S.AngleRad=.95;
            for (int32 K=1; K<=Hz*2; ++K)
            {
                StepSteer(S,0.,Dt,bDigital,F);
                if (S.AngleRad<-1e-9) M.bOvershoot=true;
                if (M.Ret95To05Ms==0. && S.AngleRad<=.05) M.Ret95To05Ms=K*Dt*1000.;
                if (M.Ret95To01Ms==0. && S.AngleRad<=.01) M.Ret95To01Ms=K*Dt*1000.;
            }
            // Full lock +1 -> -1 reversal zero-crossing time and 100 ms position.
            FSteerState Rev; Rev.AngleRad=1.;
            for (int32 K=1; K<=Hz; ++K)
            {
                StepSteer(Rev,-1.,Dt,bDigital,F);
                if (M.RevZeroMs==0. && Rev.AngleRad<=0.) M.RevZeroMs=K*Dt*1000.;
                if (K==Hz/10) M.Rev100=Rev.AngleRad;
            }
            // 100 ms tap + 200 ms release (TourManualChecks contract).
            FSteerState Tap;
            for (int32 K=0; K<Hz/10; ++K) StepSteer(Tap,1.,Dt,bDigital,F);
            M.Tap100=Tap.AngleRad;
            for (int32 K=0; K<Hz/5; ++K) StepSteer(Tap,0.,Dt,bDigital,F);
            M.Rel200=Tap.AngleRad;
            return M;
        };

        struct FPath { const TCHAR* Name; bool bDigital; FInputFilter Before; FInputFilter After; };
        const FPath Paths[]={
            {TEXT("keyboard"), true,  LegacyKb,  AfterKb},
            {TEXT("gamepad"),  false, LegacyPad, AfterPad},
            {TEXT("wheel"),    false, LegacyWhl, AfterWhl},
        };
        for (const auto& P : Paths)
        {
            double MinRet05=1e9, MaxRet05=0.;
            for (int32 Hz : {30, 60, 120})
            {
                const FReturnMetrics B=MeasureReturn(P.Before,P.bDigital,Hz);
                const FReturnMetrics A=MeasureReturn(P.After,P.bDigital,Hz);
                MinRet05=FMath::Min(MinRet05,A.Ret95To05Ms);
                MaxRet05=FMath::Max(MaxRet05,A.Ret95To05Ms);
                if (Hz==60)
                {
                    Print(FString::Printf(
                        TEXT("return path=%s@%dHz BEFORE 95->5=%.0fms 95->1=%.0fms rev0=%.0fms rel200=%.4f rev100=%.3f | AFTER 95->5=%.0fms 95->1=%.0fms rev0=%.0fms tap100=%.4f rel200=%.4f rev100=%.3f"),
                        P.Name,Hz,B.Ret95To05Ms,B.Ret95To01Ms,B.RevZeroMs,B.Rel200,B.Rev100,
                        A.Ret95To05Ms,A.Ret95To01Ms,A.RevZeroMs,A.Tap100,A.Rel200,A.Rev100));
                }
                TestTrue(FString::Printf(TEXT("%s@%dHz steering return is crisp (<185ms 95->5%%, <275ms 95->1%%) with zero overshoot"),P.Name,Hz),
                    !A.bOvershoot && A.Ret95To05Ms<=185. && A.Ret95To01Ms<=275. && A.RevZeroMs<=55.);
                if (P.bDigital)
                {
                    // Must preserve all TourManualChecks contracts with new defaults.
                    TestTrue(FString::Printf(TEXT("Digital@%dHz new defaults preserve TourManualChecks tap/release/reversal"),Hz),
                        A.Tap100>.40 && A.Tap100<.42 && A.Rel200<.02 && A.Rev100<-.25 &&
                        A.Ret95To05Ms<B.Ret95To05Ms*.68);
                }
            }
            TestTrue(FString::Printf(TEXT("%s return time is frame-rate consistent across 30/60/120 Hz"),P.Name),
                (MaxRet05-MinRet05)<=34.);
        }
    }

    // 8. Speed-sensitive high-speed manual steering authority (SpeedScaledDemand)
    //    with backward-compatible PhysicalSteerLimitDeg and full countersteer unlock.
    {
        const double Wb=2.65, MaxLock=26., PeakAlpha=7.16, MaxAy=2.05*9.81;
        // Backward compatibility with GT3GearboxAndStep4.
        FSteerEnvelopeParams DefEnv, LowResEnv;
        LowResEnv.SlipAngleReserveScale=.90;
        const double Lock36=PhysicalSteerLimitDeg(10.,Wb,MaxLock,PeakAlpha,MaxAy,DefEnv);
        const double Lock144=PhysicalSteerLimitDeg(40.,Wb,MaxLock,PeakAlpha,MaxAy,DefEnv);
        const double Lock252=PhysicalSteerLimitDeg(70.,Wb,MaxLock,PeakAlpha,MaxAy,DefEnv);
        const double Lock252Low=PhysicalSteerLimitDeg(70.,Wb,MaxLock,PeakAlpha,MaxAy,LowResEnv);
        TestTrue(TEXT("Default PhysicalSteerLimitDeg remains backward compatible for GT3GearboxAndStep4"),
            Lock36>=24. && Lock36<=26.01 && Lock144>8. && Lock144<Lock36 &&
            Lock252>=7.16 && Lock252<Lock144 && Lock252>Lock252Low+1.0);

        const double Kphs[]={30., 80., 120., 140., 200., 250.};
        double PrevEff=99.;
        double Eff120=0., Eff200=0., Eff250=0., Counter200=0., Counter250=0.;
        for (double Kph : Kphs)
        {
            const double V=Kph/3.6;
            const double RawLim=PhysicalSteerLimitDeg(V,Wb,MaxLock,PeakAlpha,MaxAy);
            const double TurnDemand=SpeedScaledDemand(1.,V,0.20,-0.02); // steering into right turn
            const double EffDeg=TurnDemand*RawLim;
            // Countersteer against right oversteer (Yaw=+0.40 rad/s, Slip=-0.12 rad, Demand=-1.0).
            const double CounterDeg=FMath::Abs(SpeedScaledDemand(-1.,V,0.40,-0.12))*RawLim;
            Print(FString::Printf(TEXT("hs_authority %.0fkph rawLim=%.2fdeg scaledLim=%.2fdeg (scale=%.3f) counterLim=%.2fdeg"),
                Kph,RawLim,EffDeg,TurnDemand,CounterDeg));
            TestTrue(FString::Printf(TEXT("Effective manual steer limit %.0fkph decreases monotonically"),Kph),
                EffDeg<=PrevEff+1e-9);
            PrevEff=EffDeg;
            if (Kph==120.) Eff120=EffDeg;
            if (Kph==200.) { Eff200=EffDeg; Counter200=CounterDeg; }
            if (Kph==250.) { Eff250=EffDeg; Counter250=CounterDeg; }
        }
        TestTrue(TEXT("Low/medium speed (<=120 km/h) keeps 100% authority, 200-250 km/h tapers to 4.5-6.0 deg"),
            FMath::IsNearlyEqual(Eff120,PhysicalSteerLimitDeg(120./3.6,Wb,MaxLock,PeakAlpha,MaxAy),1e-6) &&
            Eff200>=4.5 && Eff200<=6.0 && Eff250>=4.5 && Eff250<=6.0);
        TestTrue(TEXT("High-speed countersteer unlocks 100% of PhysicalSteerLimitDeg"),
            FMath::IsNearlyEqual(Counter200,PhysicalSteerLimitDeg(200./3.6,Wb,MaxLock,PeakAlpha,MaxAy),1e-6) &&
            FMath::IsNearlyEqual(Counter250,PhysicalSteerLimitDeg(250./3.6,Wb,MaxLock,PeakAlpha,MaxAy),1e-6));
        // Mirror symmetry and NaN safety.
        const double RightTurn=SpeedScaledDemand(.65,60.,.25,-.04);
        const double LeftTurn=SpeedScaledDemand(-.65,60.,-.25,.04);
        TestTrue(TEXT("SpeedScaledDemand is antisymmetric and finite on NaN"),
            FMath::IsNearlyEqual(RightTurn,-LeftTurn,1e-9) &&
            FMath::IsFinite(SpeedScaledDemand(NAN,NAN,NAN,NAN)));
    }

    // 9. Coupled GT3 corner + steering-release exit feel (BEFORE vs AFTER:
    //    TourContact chassis + TourSteering filter + TourChaseCamera) at 80/140/200 km/h.
    {
        using namespace TourUltra;
        const FVehicleProfile Gt3Prof=TourVehicleRegistry::MakeProfile(
            TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
        auto Flat=[](FVector,double& Beyond){ Beyond=-1.; return 0.; };
        const double PeakAlphaDeg=FMath::RadiansToDegrees(TourTire::FParams{}.PeakSlipAngle);

        struct FCoupledMetrics
        {
            double PeakOrbitDeg=0., PeakAimYawDeg=0., PeakRollDeg=0., PeakYawDps=0., PeakSteerDeg=0.;
            double CamSettle05Ms=0., SteerUnwind05Ms=0., YawSettle2DpsMs=0., CamOvershootDeg=0.;
        };
        auto RunCoupledExit=[&](bool bAfter, double Kph, int32 Hz)
        {
            const double Dt=1./double(Hz);
            const int32 SubN=FMath::Clamp(FMath::CeilToInt32(960./double(Hz)),8,32);
            FVehicleState VS; VS.ApplyProfile(Gt3Prof);
            VS.Gear=(Kph<110.) ? 2 : (Kph<165. ? 3 : 4);
            VS.PendingGear=VS.Gear; VS.ClutchEngagement=1.; VS.EngineRpm=6200.;
            TourContact::FBody B;
            B.X=FVector(0.,0.,.50); B.V=FVector(Kph/3.6,0.,0.);
            B.W=FVector::ZeroVector; B.R=FQuat::Identity;
            B.Moment=FVector(472.3,2331.3,2725.7); B.Gravity=-9.81; B.MassKg=Gt3Prof.MassKg;
            FBattery Pack;

            FInputFilter Filter;
            if (!bAfter) { Filter.DigitalRatePerS=5.25; Filter.ReturnRatePerS=11.; Filter.ReverseRatePerS=13.; Filter.WheelRatePerS=11.; }
            FSteerState SteerState;
            FTourChaseCamera Cam;
            Cam.Tuning=bAfter ? FTourChaseCamera::FTuning{} : FTourChaseCamera::FTuning::Legacy();
            Cam.Reset();

            // 0.2s straight -> 1.0s steady corner input -> 1.5s released (Target=0)
            const double RelTimeS=1.20;
            const int32 TotalSteps=FMath::RoundToInt32(2.70*Hz);
            const double RawSteerCmd=(Kph<110.) ? .55 : (Kph<165. ? .55 : .55);
            FCoupledMetrics M;
            double RelAimYaw=0., RelSteer=0.;
            bool bCapturedRelease=false;
            for (int32 K=0; K<TotalSteps; ++K)
            {
                const double T=K*Dt;
                const double SpeedMps=B.V.Size2D();
                const double LimDeg=PhysicalSteerLimitDeg(SpeedMps,Gt3Prof.WheelbaseM,26.,PeakAlphaDeg,2.05*9.81);
                const FVector Fwd=B.R.GetForwardVector(), Right=B.R.GetRightVector();
                const double SlipRad=FMath::Atan2(B.V|Right,FMath::Max(1.,FMath::Abs(B.V|Fwd.GetSafeNormal2D())));
                const double RawTarget=(T>=.20 && T<RelTimeS) ? RawSteerCmd : 0.;
                const double Target=bAfter ? SpeedScaledDemand(RawTarget,SpeedMps,B.W.Z,SlipRad) : RawTarget;
                const double Norm=StepSteer(SteerState,Target,Dt,true,Filter);
                const double SteerDeg=Norm*LimDeg;

                TourContact::FControls C;
                C.Pedal=FMath::Clamp(.35+(Kph/3.6-SpeedMps)*.08,0.,.85);
                C.Steer=SteerDeg;
                TourContact::FResult Res;
                TourContact::Solve(B,C,Pack,Dt,SubN,Flat,
                    [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                    Res,&VS);
                B.Advance(Res.Force,Res.Torque,Dt);

                const double HeadingDeg=FMath::RadiansToDegrees(FMath::Atan2(B.R.GetForwardVector().Y,B.R.GetForwardVector().X));
                const double YawDps=FMath::RadiansToDegrees(B.W.Z);
                Cam.Update(Dt,B.V,HeadingDeg,YawDps,0.);

                const double OrbitDeg=FMath::RadiansToDegrees(FMath::Atan2(-Cam.Offset.Y,-Cam.Offset.X));
                M.PeakOrbitDeg=FMath::Max(M.PeakOrbitDeg,FMath::Abs(OrbitDeg));
                M.PeakAimYawDeg=FMath::Max(M.PeakAimYawDeg,FMath::Abs(Cam.Aim.Yaw));
                M.PeakRollDeg=FMath::Max(M.PeakRollDeg,FMath::Abs(Cam.Aim.Roll));
                M.PeakYawDps=FMath::Max(M.PeakYawDps,FMath::Abs(YawDps));
                M.PeakSteerDeg=FMath::Max(M.PeakSteerDeg,FMath::Abs(SteerDeg));

                if (T>=RelTimeS)
                {
                    if (!bCapturedRelease) { RelAimYaw=Cam.Aim.Yaw; RelSteer=SteerDeg; bCapturedRelease=true; }
                    const double ElapsedMs=(T-RelTimeS)*1000.;
                    if (FMath::Abs(Cam.Aim.Yaw)>.5) M.CamSettle05Ms=ElapsedMs;
                    if (FMath::Abs(RelSteer)>.1 && FMath::Abs(SteerDeg)>FMath::Abs(RelSteer)*.05) M.SteerUnwind05Ms=ElapsedMs;
                    if (FMath::Abs(YawDps)>2.0) M.YawSettle2DpsMs=ElapsedMs;
                    if (RelAimYaw<0. && Cam.Aim.Yaw>0.)
                        M.CamOvershootDeg=FMath::Max(M.CamOvershootDeg,Cam.Aim.Yaw);
                }
            }
            return M;
        };

        for (double Kph : {80., 140., 200.})
        {
            const FCoupledMetrics B=RunCoupledExit(false,Kph,60);
            const FCoupledMetrics A=RunCoupledExit(true,Kph,60);
            Print(FString::Printf(
                TEXT("exit_coupled %.0fkph@60Hz BEFORE steer=%.2fdeg yaw=%.1fdps orbit=%.2fdeg aim=%.2fdeg roll=%.2fdeg unwind=%.0fms yawSettle=%.0fms camSettle=%.0fms | AFTER steer=%.2fdeg yaw=%.1fdps orbit=%.2fdeg aim=%.2fdeg roll=%.2fdeg unwind=%.0fms yawSettle=%.0fms camSettle=%.0fms over=%.3fdeg"),
                Kph,B.PeakSteerDeg,B.PeakYawDps,B.PeakOrbitDeg,B.PeakAimYawDeg,B.PeakRollDeg,B.SteerUnwind05Ms,B.YawSettle2DpsMs,B.CamSettle05Ms,
                A.PeakSteerDeg,A.PeakYawDps,A.PeakOrbitDeg,A.PeakAimYawDeg,A.PeakRollDeg,A.SteerUnwind05Ms,A.YawSettle2DpsMs,A.CamSettle05Ms,A.CamOvershootDeg));
            TestTrue(FString::Printf(TEXT("Coupled GT3 %.0fkph corner exit cuts steer unwind, camera boom/lag, and total post-release settle time"),Kph),
                A.SteerUnwind05Ms<B.SteerUnwind05Ms*.70 &&
                A.PeakOrbitDeg<B.PeakOrbitDeg*.45 &&
                A.PeakAimYawDeg<B.PeakAimYawDeg*.48 &&
                A.CamSettle05Ms<B.CamSettle05Ms*.65 &&
                A.CamOvershootDeg<.15);
        }
    }
    return true;
}
#endif
