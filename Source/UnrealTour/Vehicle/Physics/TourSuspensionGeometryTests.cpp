#include "TourSuspensionGeometry.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Stage 4 acceptance: double-wishbone kinematics (camber/toe/caster/scrub/
// trail/motion ratio/roll centre/anti-dive/anti-squat), 3D inertia and
// unsprung wheel-hop dynamics. Prints TOUR SUSPGEO rows for calibration.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSuspensionGeometryTest,"UnrealTour.Drive.SuspensionGeometry",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourSuspensionGeometryTest::RunTest(const FString&)
{
    using namespace TourSuspension;
    const auto Print=[](const FString& Text){ UE_LOG(LogTemp,Display,TEXT("TOUR SUSPGEO %s"),*Text); };
    const FVehicleGeometry G=FVehicleGeometry::MakeSU7();
    const FKinematics S=G.Kinematics(0,0.);
    const FKinematics Bump=G.Kinematics(0,.08);
    const FKinematics Droop=G.Kinematics(0,-.06);
    Print(FString::Printf(TEXT("static camber_deg=%.4f toe_deg=%.4f caster_deg=%.3f scrub_m=%.4f trail_m=%.4f mr=%.4f rc_m=%.4f anti_dive=%.2f anti_squat=%.2f"),
        FMath::RadiansToDegrees(S.CamberRad),FMath::RadiansToDegrees(S.ToeRad),FMath::RadiansToDegrees(S.CasterRad),
        S.ScrubRadiusM,S.TrailM,S.MotionRatio,S.RollCenterHeightM,S.AntiDivePct,S.AntiSquatPct));
    Print(FString::Printf(TEXT("bump_8cm camber_deg=%.4f toe_deg=%.4f track_change_m=%.4f mr=%.4f rc_m=%.4f"),
        FMath::RadiansToDegrees(Bump.CamberRad),FMath::RadiansToDegrees(Bump.ToeRad),Bump.TrackChangeM,
        Bump.MotionRatio,Bump.RollCenterHeightM));
    Print(FString::Printf(TEXT("droop_6cm camber_deg=%.4f toe_deg=%.4f"),
        FMath::RadiansToDegrees(Droop.CamberRad),FMath::RadiansToDegrees(Droop.ToeRad)));
    // Static geometry sanity.
    TestTrue(TEXT("Static kinematics are finite"),
        FMath::IsFinite(S.CamberRad)&&FMath::IsFinite(S.ToeRad)&&FMath::IsFinite(S.ScrubRadiusM)&&
        FMath::IsFinite(S.RollCenterHeightM)&&FMath::IsFinite(S.MotionRatio)&&S.MotionRatio>0.);
    TestTrue(TEXT("Static camber and toe are zero at design ride height"),
        FMath::Abs(S.CamberRad)<1e-6&&FMath::Abs(S.ToeRad)<1e-6);
    TestTrue(TEXT("Caster is positive and in a road-car range"),
        FMath::RadiansToDegrees(S.CasterRad)>1.5&&FMath::RadiansToDegrees(S.CasterRad)<8.);
    TestTrue(TEXT("Scrub radius and trail are plausible"),
        FMath::Abs(S.ScrubRadiusM)>.005&&FMath::Abs(S.ScrubRadiusM)<.08&&
        FMath::Abs(S.TrailM)>.002&&FMath::Abs(S.TrailM)<.06);
    TestTrue(TEXT("Motion ratio and wheel-rate scale are plausible"),
        S.MotionRatio>.2&&S.MotionRatio<1.2&&S.WheelRateScale>0.&&S.WheelRateScale<1.5);
    TestTrue(TEXT("Static roll centre is in a plausible range"),
        S.RollCenterHeightM>.03&&S.RollCenterHeightM<.20);
    TestTrue(TEXT("Front anti-dive and anti-squat are positive and bounded"),
        S.AntiDivePct>5.&&S.AntiDivePct<120.&&S.AntiSquatPct>5.&&S.AntiSquatPct<150.);
    // Bump/droop kinematics.
    Print(FString::Printf(TEXT("rear_rc_m=%.4f"),G.Kinematics(2,0.).RollCenterHeightM));
    TestTrue(TEXT("Bump gains negative camber"),
        Bump.CamberRad<-0.002&&Bump.CamberRad>-0.15);
    TestTrue(TEXT("Droop gains positive camber"),Droop.CamberRad>0.0005&&Droop.CamberRad<0.15);
    TestTrue(TEXT("Bump steer stays bounded"),FMath::Abs(FMath::RadiansToDegrees(Bump.ToeRad))<.70);
    TestTrue(TEXT("Bump track change stays bounded"),FMath::Abs(Bump.TrackChangeM)<.10);
    double Prev=1.e9;
    for (double T=-.08; T<=.0801; T+=.02)
    {
        const FKinematics K=G.Kinematics(0,T);
        TestTrue(TEXT("Camber gain is monotonic in bump"),K.CamberRad<=Prev+1e-6);
        TestTrue(TEXT("Kinematics stay finite across travel"),
            FMath::IsFinite(K.CamberRad)&&FMath::IsFinite(K.ToeRad)&&FMath::IsFinite(K.MotionRatio));
        Prev=K.CamberRad;
    }
    TestTrue(TEXT("All corners are finite and mirrored"),
        FMath::IsNearlyEqual(G.Kinematics(0,.05).CamberRad,G.Kinematics(1,.05).CamberRad,1e-9)&&
        FMath::IsFinite(G.Kinematics(2,.05).RollCenterHeightM)&&
        FMath::IsFinite(G.Kinematics(3,-.05).ToeRad));
    const double RCFront=G.AxleRollCenterHeight(true,.04,-.03);
    TestTrue(TEXT("Axle roll centre height averages corners"),FMath::IsFinite(RCFront)&&RCFront>0.);

    // 3D rigid-body inertia.
    {
        const FVector Box=ComputeBoxInertia(2435.,4.88,1.96,.66);
        TestTrue(TEXT("Box inertia is positive and physically ordered"),
            Box.X>0.&&Box.Y>Box.X&&Box.Z>Box.Y);
        const FMatrix I0=ComputeInertiaTensor(2435.,FVector(2.44,.98,.33),FVector::ZeroVector);
        TestTrue(TEXT("Inertia tensor is diagonal and symmetric"),
            FMath::IsNearlyEqual(I0.M[0][1],0.,1e-12)&&FMath::IsNearlyEqual(I0.M[1][2],0.,1e-12)&&
            I0.M[0][0]>0.&&I0.M[1][1]>0.&&I0.M[2][2]>0.);
        const FMatrix I1=ComputeInertiaTensor(2435.,FVector(2.44,.98,.33),FVector(0.,0.,.30));
        TestTrue(TEXT("Elevated CG increases pitch/roll inertia via parallel axis"),
            I1.M[0][0]>I0.M[0][0]&&I1.M[1][1]>I0.M[1][1]&&
            FMath::IsNearlyEqual(I1.M[2][2],I0.M[2][2],1e-6));
        Print(FString::Printf(TEXT("inertia Ixx=%.1f Iyy=%.1f Izz=%.1f shifted_Ixx=%.1f"),
            I0.M[0][0],I0.M[1][1],I0.M[2][2],I1.M[0][0]));
    }

    // Unsprung corner dynamics: 4 cm raised-cosine bump at 120 Hz.
    {
        FUnsprungParams P;
        FUnsprungState State;
        State.Reset();
        double PeakZ=0.,PeakLoad=0.,MinLoad=1.e9,MaxAbsV=0.;
        const double Dt=1./120.;
        for (int32 K=0; K<240; ++K)
        {
            const double T=K*Dt;
            const double Road=T<.05 ? 0. : T<.35 ? .02*(1.-FMath::Cos(2.*UE_DOUBLE_PI*(T-.05)/.30)) : 0.;
            StepUnsprung(State,Road,0.,0.,P,Dt);
            PeakZ=FMath::Max(PeakZ,State.Z);
            PeakLoad=FMath::Max(PeakLoad,State.LoadN);
            MinLoad=FMath::Min(MinLoad,State.LoadN);
            MaxAbsV=FMath::Max(MaxAbsV,FMath::Abs(State.Vz));
        }
        Print(FString::Printf(TEXT("unsprung bump peak_z=%.4f peak_load=%.1f min_load=%.1f final_z=%.5f vz=%.5f"),
            PeakZ,PeakLoad,MinLoad,State.Z,State.Vz));
        TestTrue(TEXT("Unsprung bump lifts the wheel"),PeakZ>.01&&PeakZ<=P.BumpTravelM+.021);
        TestTrue(TEXT("Unsprung load never goes negative"),MinLoad>=0.&&PeakLoad>P.StaticLoadN);
        TestTrue(TEXT("Unsprung hop settles after the bump"),
            FMath::Abs(State.Z)<.006&&FMath::Abs(State.Vz)<.05);
        TestTrue(TEXT("Unsprung response stays finite"),FMath::IsFinite(PeakLoad)&&FMath::IsFinite(MaxAbsV));
    }
    return true;
}
#endif
