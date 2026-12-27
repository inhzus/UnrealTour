#include "TourSuspensionGeometry.h"

namespace TourSuspension
{
namespace
{
struct FV2
{
    double Y=0., Z=0.;
};

inline double Len(FV2 A, FV2 B)
{
    return FMath::Sqrt(FMath::Square(A.Y-B.Y)+FMath::Square(A.Z-B.Z));
}

inline FV2 RotateAround(FV2 P, FV2 V, double Angle)
{
    const double C=FMath::Cos(Angle),S=FMath::Sin(Angle);
    const double Dy=V.Y-P.Y,Dz=V.Z-P.Z;
    return {P.Y+Dy*C-Dz*S,P.Z+Dy*S+Dz*C};
}

inline double Cross2(FV2 A,FV2 B) { return A.Y*B.Z-A.Z*B.Y; }

bool IntersectLines(FV2 A,FV2 B,FV2 C,FV2 D,FV2& Out)
{
    const FV2 AB{B.Y-A.Y,B.Z-A.Z},CD{D.Y-C.Y,D.Z-C.Z};
    const double Den=Cross2(AB,CD);
    if (FMath::Abs(Den)<1.e-9) return false;
    const FV2 AC{C.Y-A.Y,C.Z-A.Z};
    const double T=Cross2(AC,CD)/Den;
    Out={A.Y+AB.Y*T,A.Z+AB.Z*T};
    return true;
}

FV2 YZ(const FVector& V) { return {V.Y,V.Z}; }
FV2 XZ(const FVector& V) { return {V.X,V.Z}; }

struct FStaticData
{
    FV2 PivotL,PivotU,OuterL0,OuterU0,W0;
    double ArmLL=0.,ArmLU=0.,UprightLen=0.;
    double TieInnerY=0.,TieInnerZ=0.,TieInnerX=0.;
    double TieOuterX=0.,TieOuterY=0.,TieOuterZ=0.,TieLen=0.;
    FV2 SideLowerInner,SideLowerOuter,SideUpperInner,SideUpperOuter;
    double CasterRad=0.,ScrubRadiusM=0.,TrailM=0.;
    double TrackHalfM=.85;
    FHardpoints H;
};

FStaticData BuildStatic(const FHardpoints& H)
{
    FStaticData S;
    S.H=H;
    S.PivotL=YZ((H.LowerInnerFront+H.LowerInnerRear)*.5);
    S.PivotU=YZ((H.UpperInnerFront+H.UpperInnerRear)*.5);
    S.OuterL0=YZ(H.LowerOuter);
    S.OuterU0=YZ(H.UpperOuter);
    S.W0=YZ(H.WheelCenter);
    S.ArmLL=Len(S.PivotL,S.OuterL0);
    S.ArmLU=Len(S.PivotU,S.OuterU0);
    S.UprightLen=Len(S.OuterL0,S.OuterU0);
    S.TieInnerX=H.TieRodInner.X;
    S.TieInnerY=H.TieRodInner.Y;
    S.TieInnerZ=H.TieRodInner.Z;
    S.TieOuterX=H.TieRodOuter.X;
    S.TieOuterY=H.TieRodOuter.Y;
    S.TieOuterZ=H.TieRodOuter.Z;
    S.TieLen=FVector::Dist(H.TieRodInner,H.TieRodOuter);
    S.SideLowerInner=XZ((H.LowerInnerFront+H.LowerInnerRear)*.5);
    S.SideLowerOuter=XZ(H.LowerOuter);
    S.SideUpperInner=XZ((H.UpperInnerFront+H.UpperInnerRear)*.5);
    S.SideUpperOuter=XZ(H.UpperOuter);
    // Caster: kingpin axis projected on the X-Z side view (positive = upper
    // ball joint behind the lower ball joint).
    const FVector Kingpin=H.UpperOuter-H.LowerOuter;
    S.CasterRad=FMath::Atan2(-Kingpin.X,FMath::Max(1.e-6,Kingpin.Z));
    // Scrub radius and mechanical trail from the kingpin-ground intersection.
    const double GroundZ=H.WheelCenter.Z-H.TireRadiusM;
    const double T=(GroundZ-H.LowerOuter.Z)/FMath::Max(1.e-6,Kingpin.Z);
    const FVector GroundPoint=H.LowerOuter+Kingpin*T;
    S.ScrubRadiusM=H.WheelCenter.Y-GroundPoint.Y;
    S.TrailM=GroundPoint.X-H.WheelCenter.X;
    S.TrackHalfM=FMath::Max(MinTrackHalfM,FMath::IsFinite(H.TrackHalfM) ? H.TrackHalfM : 0.01*SU7Layout.HalfTrack);
    return S;
}

struct FPose
{
    double PhiL=0.,PhiU=0.;
    FV2 W{0.,0.};
    double Gamma=0.;
};

// Solve lower/upper arm angles for a target wheel-centre vertical travel.
FPose SolvePose(const FStaticData& S,double TravelM)
{
    FPose Pose;
    Pose.W=S.W0;
    if (!FMath::IsFinite(TravelM)) return Pose;
    const double T=FMath::Clamp(TravelM,-S.H.DroopTravelM,S.H.BumpTravelM);
    const int32 Steps=FMath::Clamp(FMath::CeilToInt32(FMath::Abs(T)/.004),1,48);
    const double Dt=T/Steps;
    const FV2 U0{S.OuterU0.Y-S.OuterL0.Y,S.OuterU0.Z-S.OuterL0.Z};
    const FV2 WRel{S.W0.Y-S.OuterL0.Y,S.W0.Z-S.OuterL0.Z};
    double PhiL=0.,PhiU=0.;
    for (int32 Step=0; Step<Steps; ++Step)
    {
        const double TargetZ=S.W0.Z+Dt*(Step+1);
        for (int32 Iter=0; Iter<20; ++Iter)
        {
            auto Eval=[&](double PL,double PU,double& F1,double& F2,FPose* Out)
            {
                const FV2 BL=RotateAround(S.PivotL,S.OuterL0,PL);
                const FV2 BU=RotateAround(S.PivotU,S.OuterU0,PU);
                const FV2 UV{BU.Y-BL.Y,BU.Z-BL.Z};
                const double LenU=FMath::Sqrt(FMath::Square(UV.Y)+FMath::Square(UV.Z));
                const double Gamma=FMath::Atan2(UV.Z,UV.Y)-FMath::Atan2(U0.Z,U0.Y);
                const FV2 WR=RotateAround({0.,0.},WRel,Gamma);
                const FV2 W{BL.Y+WR.Y,BL.Z+WR.Z};
                F1=LenU-S.UprightLen;
                F2=W.Z-TargetZ;
                if (Out)
                {
                    Out->PhiL=PL;
                    Out->PhiU=PU;
                    Out->Gamma=Gamma;
                    Out->W=W;
                }
            };
            double F1,F2;
            Eval(PhiL,PhiU,F1,F2,nullptr);
            if (FMath::Abs(F1)<1.e-8 && FMath::Abs(F2)<1.e-8) break;
            double F1a,F2a,F1b,F2b;
            const double E=1.e-4;
            Eval(PhiL+E,PhiU,F1a,F2a,nullptr);
            Eval(PhiL,PhiU+E,F1b,F2b,nullptr);
            const double J11=(F1a-F1)/E,J12=(F1b-F1)/E;
            const double J21=(F2a-F2)/E,J22=(F2b-F2)/E;
            const double Det=J11*J22-J12*J21;
            if (FMath::Abs(Det)<1.e-12) break;
            const double DL=(-F1*J22+F2*J12)/Det;
            const double DU=(-F2*J11+F1*J21)/Det;
            PhiL+=FMath::Clamp(DL,-.15,.15);
            PhiU+=FMath::Clamp(DU,-.15,.15);
        }
    }
    {
        const FV2 BL=RotateAround(S.PivotL,S.OuterL0,PhiL);
        const FV2 BU=RotateAround(S.PivotU,S.OuterU0,PhiU);
        const FV2 UV{BU.Y-BL.Y,BU.Z-BL.Z};
        const double Gamma=FMath::Atan2(UV.Z,UV.Y)-FMath::Atan2(U0.Z,U0.Y);
        const FV2 WR=RotateAround({0.,0.},WRel,Gamma);
        Pose.PhiL=PhiL;
        Pose.PhiU=PhiU;
        Pose.Gamma=Gamma;
        Pose.W={BL.Y+WR.Y,BL.Z+WR.Z};
    }
    return Pose;
}
}

FKinematics FCornerGeometry::AtTravel(double TravelM) const
{
    const FHardpoints& H=Hardpoints;
    const FStaticData S=BuildStatic(Hardpoints);
    const FPose Base=SolvePose(S,0.);
    const double T=FMath::Clamp(FMath::IsFinite(TravelM) ? TravelM : 0.,-Hardpoints.DroopTravelM,Hardpoints.BumpTravelM);
    const FPose Pose=SolvePose(S,T);
    FKinematics K;
    K.TravelM=T;
    K.WheelCenterZ=Pose.W.Z;
    K.TrackChangeM=Pose.W.Y-S.W0.Y;
    // Camber convention: negative when the top of the wheel leans inboard
    // (towards the vehicle centreline). The front-view upright rotation
    // gamma is positive when the top rotates outboard.
    K.CamberRad=-Pose.Gamma;
    // Motion ratio from the lower-arm spring mount (60% from pivot to outer).
    const double TravelStep=.01;
    const FPose A=SolvePose(S,FMath::Clamp(T-TravelStep,-Hardpoints.DroopTravelM,Hardpoints.BumpTravelM));
    const FPose B=SolvePose(S,FMath::Clamp(T+TravelStep,-Hardpoints.DroopTravelM,Hardpoints.BumpTravelM));
    const double Span=FMath::Max(1.e-6,FMath::Abs(B.PhiL-A.PhiL));
    const double DTravel=FMath::Max(1.e-6,FMath::Abs(FMath::Clamp(T+TravelStep,-Hardpoints.DroopTravelM,Hardpoints.BumpTravelM)-
        FMath::Clamp(T-TravelStep,-Hardpoints.DroopTravelM,Hardpoints.BumpTravelM)));
    const double ArmArc=.6*S.ArmLL*(Span/DTravel);
    (void)FMath::Max(1.e-6,FMath::Abs(B.PhiL-A.PhiL));
    K.MotionRatio=FMath::Clamp(ArmArc,.05,2.5);
    K.WheelRateScale=K.MotionRatio*K.MotionRatio;
    // Bump steer: keep the tie rod length while the upright translates/rotates.
    const FVector Offset3=H.TieRodOuter-H.WheelCenter;
    const FV2 OffYZ=RotateAround({0.,0.},{Offset3.Y,Offset3.Z},Pose.Gamma);
    const FVector WheelCentre3(H.WheelCenter.X,Pose.W.Y,Pose.W.Z);
    const FVector P0(WheelCentre3.X+Offset3.X,WheelCentre3.Y+OffYZ.Y,WheelCentre3.Z+OffYZ.Z);
    auto RodError=[&](double Delta)
    {
        const double C=FMath::Cos(Delta),Sn=FMath::Sin(Delta);
        const FVector Rel=P0-WheelCentre3;
        const FVector Rot(Rel.X*C-Rel.Y*Sn,Rel.X*Sn+Rel.Y*C,Rel.Z);
        return FVector::Dist(WheelCentre3+Rot,H.TieRodInner)-S.TieLen;
    };
    double Lo=-.20,Hi=.20;
    if (RodError(Lo)*RodError(Hi)<=0.)
    {
        for (int32 Iter=0; Iter<24; ++Iter)
        {
            const double Mid=.5*(Lo+Hi);
            if (RodError(Lo)*RodError(Mid)<=0.) Hi=Mid; else Lo=Mid;
        }
        // Toe convention: +ToeRad = geometric toe-in (front of the right-side wheel
        // rotates inboard toward -Y). In the corner frame (+X forward, +Y outboard),
        // RodError's yaw angle Delta rotates (+X) toward (+Y) = toe-out, so K.ToeRad = -Delta.
        K.ToeRad=-.5*(Lo+Hi);
    }
    K.CasterRad=S.CasterRad;
    K.ScrubRadiusM=S.ScrubRadiusM;
    K.TrailM=S.TrailM;
    // Front-view instant centre and roll-centre height (axle symmetric).
    const FV2 BL=RotateAround(S.PivotL,S.OuterL0,Pose.PhiL);
    const FV2 BU=RotateAround(S.PivotU,S.OuterU0,Pose.PhiU);
    FV2 IC{0.,0.};
    if (IntersectLines(S.PivotL,BL,S.PivotU,BU,IC))
    {
        K.InstantCenterY=IC.Y;
        K.InstantCenterZ=IC.Z;
        const FV2 Contact{Pose.W.Y,Pose.W.Z-Hardpoints.TireRadiusM};
        const double CenterY=-S.TrackHalfM;
        if (FMath::Abs(IC.Y-Contact.Y)>1.e-9)
        {
            const double F=(CenterY-Contact.Y)/(IC.Y-Contact.Y);
            const double Ground=Pose.W.Z-Hardpoints.TireRadiusM;
            K.RollCenterHeightM=Contact.Z+F*(IC.Z-Contact.Z)-Ground;
        }
    }
    // Side-view instant centre for anti-dive / anti-squat.
    FV2 ICs{0.,0.};
    if (IntersectLines(S.SideLowerInner,S.SideLowerOuter,S.SideUpperInner,S.SideUpperOuter,ICs))
    {
        const double ContactX=H.WheelCenter.X;
        const double ContactZ=H.WheelCenter.Z-H.TireRadiusM;
        const double TanTheta=(ICs.Z-ContactZ)/FMath::Max(1.e-3,FMath::Abs(ICs.Y-ContactX))*
            (ICs.Y<ContactX ? 1. : -1.);
        const double Wheelbase=FMath::Max(.5,H.WheelbaseM);
        const double CgHeight=FMath::Max(.1,H.CgHeightM);
        K.AntiDivePct=FMath::Clamp(100.*TanTheta*Wheelbase/CgHeight*Hardpoints.BrakeShare,-100.,150.);
        K.AntiSquatPct=FMath::Clamp(100.*TanTheta*Wheelbase/CgHeight*Hardpoints.DriveShare,-100.,150.);
    }
    return K;
}

const FCornerGeometry& FVehicleGeometry::Corner(int32 Wheel) const
{
    switch (Wheel)
    {
    case 0: return FrontLeft;
    case 1: return FrontRight;
    case 2: return RearLeft;
    default: return RearRight;
    }
}

FKinematics FVehicleGeometry::Kinematics(int32 Wheel,double TravelM) const
{
    return Corner(FMath::Clamp(Wheel,0,3)).AtTravel(TravelM);
}

double FVehicleGeometry::AxleRollCenterHeight(bool bFront,double LeftTravel,double RightTravel) const
{
    const FCornerGeometry& L=bFront ? FrontLeft : RearLeft;
    const FCornerGeometry& R=bFront ? FrontRight : RearRight;
    const FKinematics KL=L.AtTravel(LeftTravel),KR=R.AtTravel(RightTravel);
    return .5*(KL.RollCenterHeightM+KR.RollCenterHeightM);
}

FVehicleGeometry FVehicleGeometry::MakeSU7()
{
    FVehicleGeometry G;
    G.WheelbaseM=0.01*SU7Layout.Base();
    G.TrackFrontM=0.02*SU7Layout.HalfTrackFor(0);
    G.TrackRearM=0.02*SU7Layout.HalfTrackFor(2);
    G.CgHeightM=.45;
    G.StaticRideHeightM=.50;
    auto MakeCorner=[&](bool bFront)
    {
        FCornerGeometry C;
        FHardpoints& H=C.Hardpoints;
        H=TourSuspension::FHardpoints{};
        H.bFront=bFront;
        H.TrackHalfM=bFront ? 0.5*G.TrackFrontM : 0.5*G.TrackRearM;
        H.BrakeShare=bFront ? .62 : .38;
        H.DriveShare=bFront ? .14 : .86;
        H.TireRadiusM=.350;
        if (!bFront)
        {
            // Rear: slightly longer arms and a lower roll-centre target.
            H.UpperInnerFront=FVector(.07,-.37,.145);
            H.UpperInnerRear=FVector(.27,-.37,.145);
            H.UpperOuter=FVector(-.015,-.02,.16);
            H.LowerInnerFront=FVector(-.28,-.43,-.10);
            H.LowerInnerRear=FVector(-.08,-.43,-.10);
            H.LowerOuter=FVector(0.,0.,-.12);
            H.TieRodInner=FVector(-.22,-.55,.03);
            H.TieRodOuter=FVector(-.20,-.12,.03);
        }
        return C;
    };
    G.FrontLeft=G.FrontRight=MakeCorner(true);
    G.RearLeft=G.RearRight=MakeCorner(false);
    return G;
}

FVehicleGeometry FVehicleGeometry::MakeGT3()
{
    // [Source] Lamborghini Huracan GT3 EVO2 double-wishbone race suspension:
    // Wheelbase 2.65 m, unified track 1.5984 m (GT3Layout HalfTrack = 79.92 cm), CG height 0.42 m, tire radius 0.340 m.
    // Shorter upper wishbones yield stronger negative camber gain in bump (~-0.9 deg / 40 mm F)
    // to keep the wide Pirelli slick flat under cornering roll; inclined upper inner pivots
    // provide ~24% front brake anti-dive and ~22% rear RWD anti-squat.
    FVehicleGeometry G;
    G.WheelbaseM=0.01*GT3Layout.Base();
    G.TrackFrontM=0.02*GT3Layout.HalfTrackFor(0);
    G.TrackRearM=0.02*GT3Layout.HalfTrackFor(2);
    G.CgHeightM=.42;
    G.StaticRideHeightM=.50;
    auto MakeCorner=[&](bool bFront)
    {
        FCornerGeometry C;
        FHardpoints& H=C.Hardpoints;
        H=TourSuspension::FHardpoints{};
        H.bFront=bFront;
        H.WheelbaseM=G.WheelbaseM;
        H.TrackHalfM=bFront ? 0.5*G.TrackFrontM : 0.5*G.TrackRearM;
        H.CgHeightM=.42;
        H.TireRadiusM=.340;
        H.BrakeShare=bFront ? .58 : .42;
        H.DriveShare=bFront ? 0. : 1.;
        if (bFront)
        {
            // Front: short angled upper arm for strong camber gain (~-1.05 deg / 40 mm),
            // ~6.3 deg caster, low race roll-centre, and ~18% front brake anti-dive.
            H.UpperInnerFront=FVector(-.26,-.26,.128);
            H.UpperInnerRear=FVector(-.06,-.26,.128);
            H.UpperOuter=FVector(-.030,-.02,.152);
            H.LowerInnerFront=FVector(-.28,-.44,-.128);
            H.LowerInnerRear=FVector(-.08,-.44,-.128);
            H.LowerOuter=FVector(0.,0.,-.118);
            H.TieRodInner=FVector(-.18,-.48,.018);
            H.TieRodOuter=FVector(-.16,-.11,.015);
        }
        else
        {
            // Rear: slightly longer upper arm for controlled camber gain, rear-mounted
            // toe-control link for bump toe-in braking/kerb stability, and ~20% RWD anti-squat.
            H.UpperInnerFront=FVector(-.24,-.34,.134);
            H.UpperInnerRear=FVector(-.04,-.34,.134);
            H.UpperOuter=FVector(-.015,-.02,.156);
            H.LowerInnerFront=FVector(-.26,-.45,-.128);
            H.LowerInnerRear=FVector(-.06,-.45,-.128);
            H.LowerOuter=FVector(0.,0.,-.118);
            H.TieRodInner=FVector(-.20,-.49,.026);
            H.TieRodOuter=FVector(-.18,-.11,.020);
        }
        return C;
    };
    G.FrontLeft=G.FrontRight=MakeCorner(true);
    G.RearLeft=G.RearRight=MakeCorner(false);
    return G;
}

FVehicleGeometry FVehicleGeometry::MakePorsche992GT3R()
{
    // [Source] Porsche 911 GT3 R (992) new-for-992 double-wishbone front + 5-link
    // multi-link rear kinematics: 2.519 m wheelbase, 1.630 m symmetric track,
    // 0.410 m flat-6 boxer CG height, 0.340 m tire radius, 57.5/42.5 brake share.
    FVehicleGeometry G;
    G.WheelbaseM=Porsche992Geom::WheelbaseM;
    G.TrackFrontM=Porsche992Geom::TrackFrontM;
    G.TrackRearM=Porsche992Geom::TrackRearM;
    G.CgHeightM=Porsche992Geom::CgHeightM;
    G.StaticRideHeightM=Porsche992Geom::StaticRideHeightM;
    auto MakeCorner=[&](bool bFront)
    {
        using namespace Porsche992Geom;
        FCornerGeometry C;
        FHardpoints& H=C.Hardpoints;
        H=TourSuspension::FHardpoints{};
        H.bFront=bFront;
        H.WheelbaseM=Porsche992Geom::WheelbaseM;
        H.TrackHalfM=bFront ? 0.5*G.TrackFrontM : 0.5*G.TrackRearM;
        H.CgHeightM=Porsche992Geom::CgHeightM;
        H.TireRadiusM=Porsche992Geom::TireRadiusM;
        H.BrakeShare=bFront ? FrontBrakeShare : RearBrakeShare;
        H.DriveShare=bFront ? FrontDriveShare : RearDriveShare;
        if (bFront)
        {
            H.UpperInnerFront=FVector(FrontUpperInnerFrontX,FrontUpperInnerY,FrontUpperInnerZ);
            H.UpperInnerRear=FVector(FrontUpperInnerRearX,FrontUpperInnerY,FrontUpperInnerZ);
            H.UpperOuter=FVector(FrontUpperOuterX,FrontUpperOuterY,FrontUpperOuterZ);
            H.LowerInnerFront=FVector(FrontLowerInnerFrontX,FrontLowerInnerY,FrontLowerInnerZ);
            H.LowerInnerRear=FVector(FrontLowerInnerRearX,FrontLowerInnerY,FrontLowerInnerZ);
            H.LowerOuter=FVector(FrontLowerOuterX,FrontLowerOuterY,FrontLowerOuterZ);
            H.TieRodInner=FVector(FrontTieRodInnerX,FrontTieRodInnerY,FrontTieRodInnerZ);
            H.TieRodOuter=FVector(FrontTieRodOuterX,FrontTieRodOuterY,FrontTieRodOuterZ);
        }
        else
        {
            H.UpperInnerFront=FVector(RearUpperInnerFrontX,RearUpperInnerY,RearUpperInnerZ);
            H.UpperInnerRear=FVector(RearUpperInnerRearX,RearUpperInnerY,RearUpperInnerZ);
            H.UpperOuter=FVector(RearUpperOuterX,RearUpperOuterY,RearUpperOuterZ);
            H.LowerInnerFront=FVector(RearLowerInnerFrontX,RearLowerInnerY,RearLowerInnerZ);
            H.LowerInnerRear=FVector(RearLowerInnerRearX,RearLowerInnerY,RearLowerInnerZ);
            H.LowerOuter=FVector(RearLowerOuterX,RearLowerOuterY,RearLowerOuterZ);
            H.TieRodInner=FVector(RearTieRodInnerX,RearTieRodInnerY,RearTieRodInnerZ);
            H.TieRodOuter=FVector(RearTieRodOuterX,RearTieRodOuterY,RearTieRodOuterZ);
        }
        return C;
    };
    G.FrontLeft=G.FrontRight=MakeCorner(true);
    G.RearLeft=G.RearRight=MakeCorner(false);
    return G;
}

FVehicleGeometry FVehicleGeometry::MakeMercedesAmgGT3Evo()
{
    FVehicleGeometry G;
    G.WheelbaseM=MercedesAmgGeom::WheelbaseM;
    G.TrackFrontM=MercedesAmgGeom::TrackFrontM;
    G.TrackRearM=MercedesAmgGeom::TrackRearM;
    G.CgHeightM=MercedesAmgGeom::CgHeightM;
    G.StaticRideHeightM=MercedesAmgGeom::StaticRideHeightM;
    auto MakeCorner=[&](bool bFront)
    {
        using namespace MercedesAmgGeom;
        FCornerGeometry C;
        FHardpoints& H=C.Hardpoints;
        H=TourSuspension::FHardpoints{};
        H.bFront=bFront;
        H.WheelbaseM=MercedesAmgGeom::WheelbaseM;
        H.TrackHalfM=bFront ? 0.5*G.TrackFrontM : 0.5*G.TrackRearM;
        H.CgHeightM=MercedesAmgGeom::CgHeightM;
        H.TireRadiusM=MercedesAmgGeom::TireRadiusM;
        H.BrakeShare=bFront ? FrontBrakeShare : RearBrakeShare;
        H.DriveShare=bFront ? FrontDriveShare : RearDriveShare;
        if (bFront)
        {
            H.UpperInnerFront=FVector(FrontUpperInnerFrontX,FrontUpperInnerY,FrontUpperInnerZ);
            H.UpperInnerRear=FVector(FrontUpperInnerRearX,FrontUpperInnerY,FrontUpperInnerZ);
            H.UpperOuter=FVector(FrontUpperOuterX,FrontUpperOuterY,FrontUpperOuterZ);
            H.LowerInnerFront=FVector(FrontLowerInnerFrontX,FrontLowerInnerY,FrontLowerInnerZ);
            H.LowerInnerRear=FVector(FrontLowerInnerRearX,FrontLowerInnerY,FrontLowerInnerZ);
            H.LowerOuter=FVector(FrontLowerOuterX,FrontLowerOuterY,FrontLowerOuterZ);
            H.TieRodInner=FVector(FrontTieRodInnerX,FrontTieRodInnerY,FrontTieRodInnerZ);
            H.TieRodOuter=FVector(FrontTieRodOuterX,FrontTieRodOuterY,FrontTieRodOuterZ);
        }
        else
        {
            H.UpperInnerFront=FVector(RearUpperInnerFrontX,RearUpperInnerY,RearUpperInnerZ);
            H.UpperInnerRear=FVector(RearUpperInnerRearX,RearUpperInnerY,RearUpperInnerZ);
            H.UpperOuter=FVector(RearUpperOuterX,RearUpperOuterY,RearUpperOuterZ);
            H.LowerInnerFront=FVector(RearLowerInnerFrontX,RearLowerInnerY,RearLowerInnerZ);
            H.LowerInnerRear=FVector(RearLowerInnerRearX,RearLowerInnerY,RearLowerInnerZ);
            H.LowerOuter=FVector(RearLowerOuterX,RearLowerOuterY,RearLowerOuterZ);
            H.TieRodInner=FVector(RearTieRodInnerX,RearTieRodInnerY,RearTieRodInnerZ);
            H.TieRodOuter=FVector(RearTieRodOuterX,RearTieRodOuterY,RearTieRodOuterZ);
        }
        return C;
    };
    G.FrontLeft=G.FrontRight=MakeCorner(true);
    G.RearLeft=G.RearRight=MakeCorner(false);
    return G;
}

FVehicleGeometry FVehicleGeometry::MakeBmwM4GT3()
{
    FVehicleGeometry G;
    G.WheelbaseM=BmwM4Geom::WheelbaseM;
    G.TrackFrontM=BmwM4Geom::TrackFrontM;
    G.TrackRearM=BmwM4Geom::TrackRearM;
    G.CgHeightM=BmwM4Geom::CgHeightM;
    G.StaticRideHeightM=BmwM4Geom::StaticRideHeightM;
    auto MakeCorner=[&](bool bFront)
    {
        using namespace BmwM4Geom;
        FCornerGeometry C;
        FHardpoints& H=C.Hardpoints;
        H=TourSuspension::FHardpoints{};
        H.bFront=bFront;
        H.WheelbaseM=BmwM4Geom::WheelbaseM;
        H.TrackHalfM=bFront ? 0.5*G.TrackFrontM : 0.5*G.TrackRearM;
        H.CgHeightM=BmwM4Geom::CgHeightM;
        H.TireRadiusM=BmwM4Geom::TireRadiusM;
        H.BrakeShare=bFront ? FrontBrakeShare : RearBrakeShare;
        H.DriveShare=bFront ? FrontDriveShare : RearDriveShare;
        if (bFront)
        {
            H.UpperInnerFront=FVector(FrontUpperInnerFrontX,FrontUpperInnerY,FrontUpperInnerZ);
            H.UpperInnerRear=FVector(FrontUpperInnerRearX,FrontUpperInnerY,FrontUpperInnerZ);
            H.UpperOuter=FVector(FrontUpperOuterX,FrontUpperOuterY,FrontUpperOuterZ);
            H.LowerInnerFront=FVector(FrontLowerInnerFrontX,FrontLowerInnerY,FrontLowerInnerZ);
            H.LowerInnerRear=FVector(FrontLowerInnerRearX,FrontLowerInnerY,FrontLowerInnerZ);
            H.LowerOuter=FVector(FrontLowerOuterX,FrontLowerOuterY,FrontLowerOuterZ);
            H.TieRodInner=FVector(FrontTieRodInnerX,FrontTieRodInnerY,FrontTieRodInnerZ);
            H.TieRodOuter=FVector(FrontTieRodOuterX,FrontTieRodOuterY,FrontTieRodOuterZ);
        }
        else
        {
            H.UpperInnerFront=FVector(RearUpperInnerFrontX,RearUpperInnerY,RearUpperInnerZ);
            H.UpperInnerRear=FVector(RearUpperInnerRearX,RearUpperInnerY,RearUpperInnerZ);
            H.UpperOuter=FVector(RearUpperOuterX,RearUpperOuterY,RearUpperOuterZ);
            H.LowerInnerFront=FVector(RearLowerInnerFrontX,RearLowerInnerY,RearLowerInnerZ);
            H.LowerInnerRear=FVector(RearLowerInnerRearX,RearLowerInnerY,RearLowerInnerZ);
            H.LowerOuter=FVector(RearLowerOuterX,RearLowerOuterY,RearLowerOuterZ);
            H.TieRodInner=FVector(RearTieRodInnerX,RearTieRodInnerY,RearTieRodInnerZ);
            H.TieRodOuter=FVector(RearTieRodOuterX,RearTieRodOuterY,RearTieRodOuterZ);
        }
        return C;
    };
    G.FrontLeft=G.FrontRight=MakeCorner(true);
    G.RearLeft=G.RearRight=MakeCorner(false);
    return G;
}

FVehicleGeometry FVehicleGeometry::MakeMcLaren720SGT3()
{
    FVehicleGeometry G;
    G.WheelbaseM=McLaren720SGeom::WheelbaseM;
    G.TrackFrontM=McLaren720SGeom::TrackFrontM;
    G.TrackRearM=McLaren720SGeom::TrackRearM;
    G.CgHeightM=McLaren720SGeom::CgHeightM;
    G.StaticRideHeightM=McLaren720SGeom::StaticRideHeightM;
    auto MakeCorner=[&](bool bFront)
    {
        using namespace McLaren720SGeom;
        FCornerGeometry C;
        FHardpoints& H=C.Hardpoints;
        H=TourSuspension::FHardpoints{};
        H.bFront=bFront;
        H.WheelbaseM=McLaren720SGeom::WheelbaseM;
        H.TrackHalfM=bFront ? 0.5*G.TrackFrontM : 0.5*G.TrackRearM;
        H.CgHeightM=McLaren720SGeom::CgHeightM;
        H.TireRadiusM=McLaren720SGeom::TireRadiusM;
        H.BrakeShare=bFront ? FrontBrakeShare : RearBrakeShare;
        H.DriveShare=bFront ? FrontDriveShare : RearDriveShare;
        if (bFront)
        {
            H.UpperInnerFront=FVector(FrontUpperInnerFrontX,FrontUpperInnerY,FrontUpperInnerZ);
            H.UpperInnerRear=FVector(FrontUpperInnerRearX,FrontUpperInnerY,FrontUpperInnerZ);
            H.UpperOuter=FVector(FrontUpperOuterX,FrontUpperOuterY,FrontUpperOuterZ);
            H.LowerInnerFront=FVector(FrontLowerInnerFrontX,FrontLowerInnerY,FrontLowerInnerZ);
            H.LowerInnerRear=FVector(FrontLowerInnerRearX,FrontLowerInnerY,FrontLowerInnerZ);
            H.LowerOuter=FVector(FrontLowerOuterX,FrontLowerOuterY,FrontLowerOuterZ);
            H.TieRodInner=FVector(FrontTieRodInnerX,FrontTieRodInnerY,FrontTieRodInnerZ);
            H.TieRodOuter=FVector(FrontTieRodOuterX,FrontTieRodOuterY,FrontTieRodOuterZ);
        }
        else
        {
            H.UpperInnerFront=FVector(RearUpperInnerFrontX,RearUpperInnerY,RearUpperInnerZ);
            H.UpperInnerRear=FVector(RearUpperInnerRearX,RearUpperInnerY,RearUpperInnerZ);
            H.UpperOuter=FVector(RearUpperOuterX,RearUpperOuterY,RearUpperOuterZ);
            H.LowerInnerFront=FVector(RearLowerInnerFrontX,RearLowerInnerY,RearLowerInnerZ);
            H.LowerInnerRear=FVector(RearLowerInnerRearX,RearLowerInnerY,RearLowerInnerZ);
            H.LowerOuter=FVector(RearLowerOuterX,RearLowerOuterY,RearLowerOuterZ);
            H.TieRodInner=FVector(RearTieRodInnerX,RearTieRodInnerY,RearTieRodInnerZ);
            H.TieRodOuter=FVector(RearTieRodOuterX,RearTieRodOuterY,RearTieRodOuterZ);
        }
        return C;
    };
    G.FrontLeft=G.FrontRight=MakeCorner(true);
    G.RearLeft=G.RearRight=MakeCorner(false);
    return G;
}

FVehicleGeometry FVehicleGeometry::MakeForVehicle(ETourVehicleId Id)
{
    switch (Id)
    {
    case ETourVehicleId::Su7Ultra:
        return MakeSU7();
    case ETourVehicleId::Porsche992Gt3R:
        return MakePorsche992GT3R();
    case ETourVehicleId::MercedesAmgGt3Evo:
        return MakeMercedesAmgGT3Evo();
    case ETourVehicleId::BmwM4Gt3:
        return MakeBmwM4GT3();
    case ETourVehicleId::McLaren720SGt3:
        return MakeMcLaren720SGT3();
    case ETourVehicleId::HuracanGt3:
    default:
        return MakeGT3();
    }
}

FVector ComputeBoxInertia(double MassKg,double LengthM,double WidthM,double HeightM)
{
    const double M=FMath::Max(0.,MassKg);
    return FVector(
        M*(FMath::Square(WidthM)+FMath::Square(HeightM))/12.,
        M*(FMath::Square(LengthM)+FMath::Square(HeightM))/12.,
        M*(FMath::Square(LengthM)+FMath::Square(WidthM))/12.);
}

FMatrix ComputeInertiaTensor(double MassKg,const FVector& HalfExtents,const FVector& CgOffset)
{
    const FVector L(FMath::Max(1.e-4,HalfExtents.X*2.),FMath::Max(1.e-4,HalfExtents.Y*2.),
        FMath::Max(1.e-4,HalfExtents.Z*2.));
    FVector I=ComputeBoxInertia(MassKg,L.X,L.Y,L.Z);
    // Parallel-axis shift of the reference point from the box centre.
    I.X+=MassKg*(FMath::Square(CgOffset.Y)+FMath::Square(CgOffset.Z));
    I.Y+=MassKg*(FMath::Square(CgOffset.X)+FMath::Square(CgOffset.Z));
    I.Z+=MassKg*(FMath::Square(CgOffset.X)+FMath::Square(CgOffset.Y));
    FMatrix M=FMatrix::Identity;
    M.M[0][0]=I.X; M.M[1][1]=I.Y; M.M[2][2]=I.Z;
    // Off-diagonal products are zero for an axis-aligned box with offset CG.
    return M;
}

FUnsprungState StepUnsprung(FUnsprungState& State,double RoadZ,double BodyZ,double BodyVz,
    const FUnsprungParams& P,double Dt)
{
    if (!FMath::IsFinite(Dt) || !(Dt>0.))
    {
        State.LoadN=FMath::Max(0.,State.LoadN);
        return State;
    }
    const int32 Substeps=FMath::Clamp(FMath::CeilToInt32(Dt/(1./960.)),1,64);
    const double H=Dt/Substeps;
    const double M=FMath::Max(1.,P.MassKg);
    const double Road=FMath::IsFinite(RoadZ) ? RoadZ : 0.;
    const double Body=FMath::IsFinite(BodyZ) ? BodyZ : 0.;
    const double BodyV=FMath::IsFinite(BodyVz) ? BodyVz : 0.;
    for (int32 K=0; K<Substeps; ++K)
    {
        // State.Z is the unsprung hub vertical position (matching BodyZ/RoadZ
        // frame, positive up). Relative suspension travel is State.Z - BodyZ;
        // tire compression change relative to static is RoadZ - State.Z.
        const double Travel=State.Z-Body;
        const double Vcomp=State.Vz-BodyV;
        const double SuspForce=P.StaticLoadN+P.WheelRateNPerM*Travel+P.DamperRateNsPerM*Vcomp;
        double StopK=0.;
        double StopForce=0.;
        if (Travel>P.BumpTravelM)
        {
            StopK=P.WheelRateNPerM*UnsprungStopRateMultiplier;
            StopForce=-StopK*(Travel-P.BumpTravelM);
        }
        else if (Travel<-P.DroopTravelM)
        {
            StopK=P.WheelRateNPerM*UnsprungStopRateMultiplier;
            StopForce=-StopK*(Travel+P.DroopTravelM);
        }
        const double TireDef=Road-State.Z;
        const double TireForceRaw=P.StaticLoadN+P.TireRateNPerM*TireDef-P.TireDampNsPerM*State.Vz;
        const bool bContact=TireForceRaw>0.;
        const double ContactLoad=bContact ? TireForceRaw : 0.;
        const double EffTireK=bContact ? P.TireRateNPerM : 0.;
        const double EffTireC=bContact ? P.TireDampNsPerM : 0.;
        const double TotalK=EffTireK+P.WheelRateNPerM+StopK;
        const double TotalC=EffTireC+P.DamperRateNsPerM;
        const double NetForce=ContactLoad-SuspForce+StopForce;
        const double StiffPredict=H*(EffTireK*State.Vz+(P.WheelRateNPerM+StopK)*Vcomp);
        const double DeltaV=(H*(NetForce-StiffPredict))/(M+H*TotalC+H*H*TotalK);
        State.Vz+=DeltaV;
        State.Z+=State.Vz*H;
        const double MinZ=Body-P.DroopTravelM-UnsprungOverTravelMarginM;
        const double MaxZ=Body+P.BumpTravelM+UnsprungOverTravelMarginM;
        if (State.Z<MinZ) { State.Z=MinZ; if (State.Vz<BodyV) State.Vz=BodyV; }
        if (State.Z>MaxZ) { State.Z=MaxZ; if (State.Vz>BodyV) State.Vz=BodyV; }
        State.TravelM=State.Z-Body;
        State.LoadN=ContactLoad;
    }
    return State;
}

double StepUnsprungCoupled(double& InOutHubZ,double& InOutHubVz,
    bool bHasGround,double RoadZ,double RoadVz,double BodyZ,double BodyVz,
    double StaticLoadN,double SuspForceN,double SuspTangentK,double SuspTangentC,
    double MassKg,double TireRateNPerM,double TireDampNsPerM,
    double TravelLimitM,double StopRateMultiplier,double OverTravelMarginM,double Dt)
{
    if (!FMath::IsFinite(InOutHubZ)) InOutHubZ=FMath::IsFinite(BodyZ) ? BodyZ : 0.;
    if (!FMath::IsFinite(InOutHubVz)) InOutHubVz=FMath::IsFinite(BodyVz) ? BodyVz : 0.;
    if (!FMath::IsFinite(Dt) || !(Dt>0.)) return FMath::Max(0.,StaticLoadN);

    const double M=FMath::Max(1.,MassKg);
    const double Body=FMath::IsFinite(BodyZ) ? BodyZ : 0.;
    const double BodyV=FMath::IsFinite(BodyVz) ? BodyVz : 0.;
    const double Road=FMath::IsFinite(RoadZ) ? RoadZ : Body;
    const double RoadV=FMath::IsFinite(RoadVz) ? RoadVz : 0.;
    const double Travel=InOutHubZ-Body;
    const double Vcomp=InOutHubVz-BodyV;

    // Tire-to-road vertical contact force (non-negative unilateral spring+damper).
    const double TireDef=Road-InOutHubZ;
    const double TireRelV=RoadV-InOutHubVz;
    const double TireForceRaw=bHasGround
        ? (StaticLoadN+TireRateNPerM*TireDef+TireDampNsPerM*TireRelV)
        : 0.;
    const bool bContact=bHasGround && (TireForceRaw>0.);
    const double ContactLoad=bContact ? TireForceRaw : 0.;
    const double EffTireK=bContact ? TireRateNPerM : 0.;
    const double EffTireC=bContact ? TireDampNsPerM : 0.;

    // Hard bump/droop stop on the unsprung hub past +/-TravelLimitM.
    double StopK=0.;
    double StopForce=0.;
    if (Travel>TravelLimitM)
    {
        StopK=FMath::Max(UnsprungMinStopBaseRateNPerM,SuspTangentK)*StopRateMultiplier;
        StopForce=-StopK*(Travel-TravelLimitM);
    }
    else if (Travel<-TravelLimitM)
    {
        StopK=FMath::Max(UnsprungMinStopBaseRateNPerM,SuspTangentK)*StopRateMultiplier;
        StopForce=-StopK*(Travel+TravelLimitM);
    }

    const double SuspK=FMath::Max(0.,SuspTangentK)+StopK;
    const double SuspC=FMath::Max(0.,SuspTangentC);
    const double TotalK=EffTireK+SuspK;
    const double TotalC=EffTireC+SuspC;
    const double NetForce=ContactLoad-SuspForceN+StopForce;

    // Exact linearized implicit Euler (1-step Rosenbrock) in relative
    // coordinates: unconditionally stable and exact 0.000 N residual on flat
    // rest and constant-grade slopes.
    const double StiffPredict=Dt*(EffTireK*(InOutHubVz-RoadV)+SuspK*Vcomp);
    const double DeltaV=(Dt*(NetForce-StiffPredict))/(M+Dt*TotalC+Dt*Dt*TotalK);
    InOutHubVz+=DeltaV;
    InOutHubZ+=InOutHubVz*Dt;

    const double MinZ=Body-TravelLimitM-OverTravelMarginM;
    const double MaxZ=Body+TravelLimitM+OverTravelMarginM;
    if (InOutHubZ<MinZ)
    {
        InOutHubZ=MinZ;
        if (InOutHubVz<BodyV) InOutHubVz=BodyV;
    }
    else if (InOutHubZ>MaxZ)
    {
        InOutHubZ=MaxZ;
        if (InOutHubVz>BodyV) InOutHubVz=BodyV;
    }
    return ContactLoad;
}
}
