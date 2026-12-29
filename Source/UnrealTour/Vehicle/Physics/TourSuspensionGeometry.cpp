#include "TourSuspensionGeometry.h"

namespace TourSuspension
{
namespace
{
// Named SI solver tolerances and kinematic geometry constants (zero inline magic numbers).
inline constexpr double SolverTravelStepM = 0.004;        // m (4 mm), [Tuned] continuation step for wishbone angle solver
inline constexpr int32 SolverMaxContinuationSteps = 48;   // count, [Tuned] upper bound on continuation substeps
inline constexpr int32 SolverMaxNewtonIters = 20;         // count, [Tuned] max Newton-Raphson iterations per substep
inline constexpr double SolverResidualTolM = 1.e-8;       // m, [Tuned] Newton convergence tolerance on upright/Z residuals
inline constexpr double SolverFiniteDiffEpsRad = 1.e-4;   // rad, [Tuned] finite-difference perturbation for 2x2 Jacobian
inline constexpr double SolverDetMin = 1.e-12;            // dimensionless, [Tuned] singular Jacobian guard
inline constexpr double SolverMaxAngleStepRad = 0.15;     // rad, [Tuned] per-iteration wishbone angle clamp
inline constexpr double MotionRatioTravelStepM = 0.01;    // m (10 mm), [Tuned] central-difference travel step for motion ratio
inline constexpr double LowerArmSpringMountFrac = 0.60;   // dimensionless, [Estimated] spring mount fraction along lower wishbone
inline constexpr double MinMotionRatio = 0.05;            // dimensionless, [Tuned] lower safety clamp on motion ratio
inline constexpr double MaxMotionRatio = 2.50;            // dimensionless, [Tuned] upper safety clamp on motion ratio
inline constexpr double TieRodBisectBoundRad = 0.20;      // rad, [Tuned] symmetric bisection bracket for bump-steer toe solve
inline constexpr int32 TieRodBisectIters = 24;            // count, [Tuned] bisection iterations (~2.4e-8 rad resolution)
inline constexpr double MinWheelbaseM = 0.50;             // m, [Tuned] denominator safety floor for anti-dive/squat wheelbase
inline constexpr double MinCgHeightM = 0.10;              // m, [Tuned] denominator safety floor for anti-dive/squat CG height
inline constexpr double AntiGeomMinPct = -100.0;          // %, [Tuned] lower safety clamp on anti-dive / anti-squat percentage
inline constexpr double AntiGeomMaxPct = 150.0;           // %, [Tuned] upper safety clamp on anti-dive / anti-squat percentage
inline constexpr double UnsprungMaxStepDtS = 1.0 / 960.0; // s, [Real] internal 960 Hz substep ceiling for StepUnsprung
inline constexpr int32 UnsprungMaxSubsteps = 64;          // count, [Tuned] substep cap for StepUnsprung
inline constexpr double LineIntersectEps = 1.0e-9;        // dimensionless, [Tuned] parallel-line denominator guard
inline constexpr double GeomDenomEps = 1.0e-6;            // m/rad, [Tuned] kingpin/span denominator safety floor
inline constexpr double SideViewIcMinArmM = 1.0e-3;       // m, [Tuned] side-view instant-center horizontal arm floor
inline constexpr double PercentScale = 100.0;             // %, [Real] fraction-to-percentage multiplier
inline constexpr double BoxInertiaDivisor = 12.0;         // dimensionless, [Real] solid cuboid moment-of-inertia factor (1/12)
inline constexpr double MinInertiaExtentM = 1.0e-4;       // m, [Tuned] minimum rigid-body box extent for positive-definite tensor

// Named SI Lamborghini Huracan GT3 EVO2 double-wishbone hardpoints (single source for table row 0).
namespace HuracanGeom
{
    inline constexpr double WheelbaseM = 0.01 * (GT3Layout.Front + GT3Layout.Rear); // m (2.650 m), [Real]
    inline constexpr double TrackFrontM = 0.02 * GT3Layout.HalfTrack;               // m (1.5984 m), [Real]
    inline constexpr double TrackRearM = 0.02 * GT3Layout.HalfTrack;                // m (1.5984 m), [Real]
    inline constexpr double CgHeightM = 0.42;                                       // m, [Real/Estimated] V10 CG height
    inline constexpr double StaticRideHeightM = 0.50;                               // m, [Real] chassis origin above ground
    inline constexpr double TireRadiusM = 0.340;                                    // m, [Real] normalized GT3 slick rolling radius
    inline constexpr double FrontBrakeShare = 0.610;                                // dimensionless, [Real] Huracan brake bias (aligned to FGt3BrakeTable)
    inline constexpr double RearBrakeShare = 0.390;                                 // dimensionless, [Real] Huracan rear brake bias (1 - FrontBrakeShare)
    inline constexpr double FrontDriveShare = 0.0;                                  // dimensionless, [Real] RWD
    inline constexpr double RearDriveShare = 1.0;                                   // dimensionless, [Real] RWD

    inline constexpr double FrontUpperInnerFrontX = -0.26;  // m, [Estimated/Tuned]
    inline constexpr double FrontUpperInnerRearX  = -0.06;  // m, [Estimated/Tuned]
    inline constexpr double FrontUpperInnerY      = -0.26;  // m, [Estimated/Tuned]
    inline constexpr double FrontUpperInnerZ      =  0.128; // m, [Estimated/Tuned]
    inline constexpr double FrontUpperOuterX      = -0.030; // m, [Estimated/Tuned]
    inline constexpr double FrontUpperOuterY      = -0.02;  // m, [Estimated/Tuned]
    inline constexpr double FrontUpperOuterZ      =  0.152; // m, [Estimated/Tuned]
    inline constexpr double FrontLowerInnerFrontX = -0.28;  // m, [Estimated/Tuned]
    inline constexpr double FrontLowerInnerRearX  = -0.08;  // m, [Estimated/Tuned]
    inline constexpr double FrontLowerInnerY      = -0.44;  // m, [Estimated/Tuned]
    inline constexpr double FrontLowerInnerZ      = -0.128; // m, [Estimated/Tuned]
    inline constexpr double FrontLowerOuterX      =  0.0;   // m, [Estimated/Tuned]
    inline constexpr double FrontLowerOuterY      =  0.0;   // m, [Estimated/Tuned]
    inline constexpr double FrontLowerOuterZ      = -0.118; // m, [Estimated/Tuned]
    inline constexpr double FrontTieRodInnerX     = -0.18;  // m, [Estimated/Tuned]
    inline constexpr double FrontTieRodInnerY     = -0.48;  // m, [Estimated/Tuned]
    inline constexpr double FrontTieRodInnerZ     =  0.018; // m, [Estimated/Tuned]
    inline constexpr double FrontTieRodOuterX     = -0.16;  // m, [Estimated/Tuned]
    inline constexpr double FrontTieRodOuterY     = -0.11;  // m, [Estimated/Tuned]
    inline constexpr double FrontTieRodOuterZ     =  0.015; // m, [Estimated/Tuned]

    inline constexpr double RearUpperInnerFrontX  = -0.24;  // m, [Estimated/Tuned]
    inline constexpr double RearUpperInnerRearX   = -0.04;  // m, [Estimated/Tuned]
    inline constexpr double RearUpperInnerY       = -0.34;  // m, [Estimated/Tuned]
    inline constexpr double RearUpperInnerZ       =  0.134; // m, [Estimated/Tuned]
    inline constexpr double RearUpperOuterX       = -0.015; // m, [Estimated/Tuned]
    inline constexpr double RearUpperOuterY       = -0.02;  // m, [Estimated/Tuned]
    inline constexpr double RearUpperOuterZ       =  0.156; // m, [Estimated/Tuned]
    inline constexpr double RearLowerInnerFrontX  = -0.26;  // m, [Estimated/Tuned]
    inline constexpr double RearLowerInnerRearX   = -0.06;  // m, [Estimated/Tuned]
    inline constexpr double RearLowerInnerY       = -0.45;  // m, [Estimated/Tuned]
    inline constexpr double RearLowerInnerZ       = -0.128; // m, [Estimated/Tuned]
    inline constexpr double RearLowerOuterX       =  0.0;   // m, [Estimated/Tuned]
    inline constexpr double RearLowerOuterY       =  0.0;   // m, [Estimated/Tuned]
    inline constexpr double RearLowerOuterZ       = -0.118; // m, [Estimated/Tuned]
    inline constexpr double RearTieRodInnerX      = -0.20;  // m, [Estimated/Tuned]
    inline constexpr double RearTieRodInnerY      = -0.49;  // m, [Estimated/Tuned]
    inline constexpr double RearTieRodInnerZ      =  0.026; // m, [Estimated/Tuned]
    inline constexpr double RearTieRodOuterX      = -0.18;  // m, [Estimated/Tuned]
    inline constexpr double RearTieRodOuterY      = -0.11;  // m, [Estimated/Tuned]
    inline constexpr double RearTieRodOuterZ      =  0.020; // m, [Estimated/Tuned]
}

// Named SI Xiaomi SU7 Ultra rear suspension hardpoints (100% bit-identical to pre-Physics 1.0 baseline).
namespace Su7Geom
{
    inline constexpr double CgHeightM = 0.45;             // m, [Real/Estimated] SU7 EV low battery-pack CG height
    inline constexpr double StaticRideHeightM = 0.50;     // m, [Real] chassis origin above ground
    inline constexpr double TireRadiusM = 0.350;          // m, [Real] SU7 21" tire rolling radius
    inline constexpr double FrontBrakeShare = 0.62;       // dimensionless, [Real] SU7 front brake bias
    inline constexpr double RearBrakeShare = 0.38;        // dimensionless, [Real] SU7 rear brake bias
    inline constexpr double FrontDriveShare = 0.14;       // dimensionless, [Real] SU7 tri-motor front drive share
    inline constexpr double RearDriveShare = 0.86;        // dimensionless, [Real] SU7 tri-motor rear drive share
    inline constexpr double RearUpperInnerFrontX =  0.07; // m, [Estimated/Tuned]
    inline constexpr double RearUpperInnerRearX  =  0.27; // m, [Estimated/Tuned]
    inline constexpr double RearUpperInnerY      = -0.37; // m, [Estimated/Tuned]
    inline constexpr double RearUpperInnerZ      =  0.145;// m, [Estimated/Tuned]
    inline constexpr double RearUpperOuterX      = -0.015;// m, [Estimated/Tuned]
    inline constexpr double RearUpperOuterY      = -0.02; // m, [Estimated/Tuned]
    inline constexpr double RearUpperOuterZ      =  0.16; // m, [Estimated/Tuned]
    inline constexpr double RearLowerInnerFrontX = -0.28; // m, [Estimated/Tuned]
    inline constexpr double RearLowerInnerRearX  = -0.08; // m, [Estimated/Tuned]
    inline constexpr double RearLowerInnerY      = -0.43; // m, [Estimated/Tuned]
    inline constexpr double RearLowerInnerZ      = -0.10; // m, [Estimated/Tuned]
    inline constexpr double RearLowerOuterX      =  0.0;  // m, [Estimated/Tuned]
    inline constexpr double RearLowerOuterY      =  0.0;  // m, [Estimated/Tuned]
    inline constexpr double RearLowerOuterZ      = -0.12; // m, [Estimated/Tuned]
    inline constexpr double RearTieRodInnerX     = -0.22; // m, [Estimated/Tuned]
    inline constexpr double RearTieRodInnerY     = -0.55; // m, [Estimated/Tuned]
    inline constexpr double RearTieRodInnerZ     =  0.03; // m, [Estimated/Tuned]
    inline constexpr double RearTieRodOuterX     = -0.20; // m, [Estimated/Tuned]
    inline constexpr double RearTieRodOuterY     = -0.12; // m, [Estimated/Tuned]
    inline constexpr double RearTieRodOuterZ     =  0.03; // m, [Estimated/Tuned]
}

// Compile-time POD axle hardpoint descriptor for table-driven GT3 suspension geometry factory.
struct FAxleHardpointRow
{
    double UpperInnerFrontX, UpperInnerRearX, UpperInnerY, UpperInnerZ;
    double UpperOuterX, UpperOuterY, UpperOuterZ;
    double LowerInnerFrontX, LowerInnerRearX, LowerInnerY, LowerInnerZ;
    double LowerOuterX, LowerOuterY, LowerOuterZ;
    double TieRodInnerX, TieRodInnerY, TieRodInnerZ;
    double TieRodOuterX, TieRodOuterY, TieRodOuterZ;
};

struct FGt3GeometryRow
{
    double WheelbaseM;
    double TrackFrontM;
    double TrackRearM;
    double CgHeightM;
    double StaticRideHeightM;
    double TireRadiusM;
    double FrontBrakeShare;
    double RearBrakeShare;
    double FrontDriveShare;
    double RearDriveShare;
    FAxleHardpointRow Front;
    FAxleHardpointRow Rear;
};

#define TOUR_MAKE_GT3_GEOM_ROW(Ns) \
    { \
        Ns::WheelbaseM, Ns::TrackFrontM, Ns::TrackRearM, Ns::CgHeightM, Ns::StaticRideHeightM, \
        Ns::TireRadiusM, Ns::FrontBrakeShare, Ns::RearBrakeShare, Ns::FrontDriveShare, Ns::RearDriveShare, \
        { \
            Ns::FrontUpperInnerFrontX, Ns::FrontUpperInnerRearX, Ns::FrontUpperInnerY, Ns::FrontUpperInnerZ, \
            Ns::FrontUpperOuterX, Ns::FrontUpperOuterY, Ns::FrontUpperOuterZ, \
            Ns::FrontLowerInnerFrontX, Ns::FrontLowerInnerRearX, Ns::FrontLowerInnerY, Ns::FrontLowerInnerZ, \
            Ns::FrontLowerOuterX, Ns::FrontLowerOuterY, Ns::FrontLowerOuterZ, \
            Ns::FrontTieRodInnerX, Ns::FrontTieRodInnerY, Ns::FrontTieRodInnerZ, \
            Ns::FrontTieRodOuterX, Ns::FrontTieRodOuterY, Ns::FrontTieRodOuterZ \
        }, \
        { \
            Ns::RearUpperInnerFrontX, Ns::RearUpperInnerRearX, Ns::RearUpperInnerY, Ns::RearUpperInnerZ, \
            Ns::RearUpperOuterX, Ns::RearUpperOuterY, Ns::RearUpperOuterZ, \
            Ns::RearLowerInnerFrontX, Ns::RearLowerInnerRearX, Ns::RearLowerInnerY, Ns::RearLowerInnerZ, \
            Ns::RearLowerOuterX, Ns::RearLowerOuterY, Ns::RearLowerOuterZ, \
            Ns::RearTieRodInnerX, Ns::RearTieRodInnerY, Ns::RearTieRodInnerZ, \
            Ns::RearTieRodOuterX, Ns::RearTieRodOuterY, Ns::RearTieRodOuterZ \
        } \
    }

// Table-driven constexpr POD registry for all 5 FIA GT3 double-wishbone/multi-link geometries.
inline constexpr FGt3GeometryRow Gt3GeometryTable[5] = {
    TOUR_MAKE_GT3_GEOM_ROW(HuracanGeom),     // [0] ETourVehicleId::HuracanGt3
    TOUR_MAKE_GT3_GEOM_ROW(Porsche992Geom),  // [1] ETourVehicleId::Porsche992Gt3R
    TOUR_MAKE_GT3_GEOM_ROW(MercedesAmgGeom), // [2] ETourVehicleId::MercedesAmgGt3Evo
    TOUR_MAKE_GT3_GEOM_ROW(BmwM4Geom),       // [3] ETourVehicleId::BmwM4Gt3
    TOUR_MAKE_GT3_GEOM_ROW(McLaren720SGeom), // [4] ETourVehicleId::McLaren720SGt3
};

#undef TOUR_MAKE_GT3_GEOM_ROW

FVehicleGeometry MakeFromHardpoints(const FGt3GeometryRow& Row)
{
    FVehicleGeometry G;
    G.WheelbaseM = Row.WheelbaseM;
    G.TrackFrontM = Row.TrackFrontM;
    G.TrackRearM = Row.TrackRearM;
    G.CgHeightM = Row.CgHeightM;
    G.StaticRideHeightM = Row.StaticRideHeightM;

    auto MakeCorner = [&](bool bFront) -> FCornerGeometry
    {
        const FAxleHardpointRow& A = bFront ? Row.Front : Row.Rear;
        FCornerGeometry C;
        FHardpoints& H = C.Hardpoints;
        H = TourSuspension::FHardpoints{};
        H.bFront = bFront;
        H.WheelbaseM = Row.WheelbaseM;
        H.TrackHalfM = bFront ? 0.5 * Row.TrackFrontM : 0.5 * Row.TrackRearM;
        H.CgHeightM = Row.CgHeightM;
        H.TireRadiusM = Row.TireRadiusM;
        H.BrakeShare = bFront ? Row.FrontBrakeShare : Row.RearBrakeShare;
        H.DriveShare = bFront ? Row.FrontDriveShare : Row.RearDriveShare;
        H.UpperInnerFront = FVector(A.UpperInnerFrontX, A.UpperInnerY, A.UpperInnerZ);
        H.UpperInnerRear  = FVector(A.UpperInnerRearX,  A.UpperInnerY, A.UpperInnerZ);
        H.UpperOuter      = FVector(A.UpperOuterX,      A.UpperOuterY, A.UpperOuterZ);
        H.LowerInnerFront = FVector(A.LowerInnerFrontX, A.LowerInnerY, A.LowerInnerZ);
        H.LowerInnerRear  = FVector(A.LowerInnerRearX,  A.LowerInnerY, A.LowerInnerZ);
        H.LowerOuter      = FVector(A.LowerOuterX,      A.LowerOuterY, A.LowerOuterZ);
        H.TieRodInner     = FVector(A.TieRodInnerX,     A.TieRodInnerY, A.TieRodInnerZ);
        H.TieRodOuter     = FVector(A.TieRodOuterX,     A.TieRodOuterY, A.TieRodOuterZ);
        return C;
    };

    G.FrontLeft = G.FrontRight = MakeCorner(true);
    G.RearLeft = G.RearRight = MakeCorner(false);
    return G;
}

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

// 3D Rodrigues rotation of Point around a unit axis passing through Pivot.
// For a pure +X wishbone hinge axis (Axis = (1, 0, 0)), this matches RotateAround
// in Y-Z bit-for-bit while preserving true 3D ball-joint X migration for inclined pivots.
inline FVector RotateAroundAxis3D(const FVector& Pivot, const FVector& UnitAxis, const FVector& Point, double AngleRad)
{
    if (AngleRad == 0.) return Point;
    const FVector Rel = Point - Pivot;
    const double C = FMath::Cos(AngleRad), S = FMath::Sin(AngleRad);
    const double AxisDot = UnitAxis | Rel;
    return Pivot + Rel * C + (UnitAxis ^ Rel) * S + UnitAxis * (AxisDot * (1. - C));
}

inline FVector MakeForwardAlignedAxis(const FVector& A, const FVector& B)
{
    FVector Dir = A - B;
    if (Dir.X < 0.) Dir = -Dir;
    const FVector Unit = Dir.GetSafeNormal();
    return Unit.IsNearlyZero() ? FVector::ForwardVector : Unit;
}

inline double Cross2(FV2 A,FV2 B) { return A.Y*B.Z-A.Z*B.Y; }

bool IntersectLines(FV2 A,FV2 B,FV2 C,FV2 D,FV2& Out)
{
    const FV2 AB{B.Y-A.Y,B.Z-A.Z},CD{D.Y-C.Y,D.Z-C.Z};
    const double Den=Cross2(AB,CD);
    if (FMath::Abs(Den)<LineIntersectEps) return false;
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
    double CasterRad=0.,KingpinInclRad=0.,ScrubRadiusM=0.,TrailM=0.;
    double TrackHalfM=Constants::CmToM*SU7Layout.HalfTrack;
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
    // Caster & KPI: kingpin axis projected on X-Z side view (positive = upper ball joint
    // behind lower) and Y-Z front view (positive = upper ball joint inboard -Y of lower).
    const FVector Kingpin=H.UpperOuter-H.LowerOuter;
    S.CasterRad=FMath::Atan2(-Kingpin.X,FMath::Max(GeomDenomEps,Kingpin.Z));
    S.KingpinInclRad=FMath::Atan2(-Kingpin.Y,FMath::Max(GeomDenomEps,Kingpin.Z));
    // Scrub radius and mechanical trail from the kingpin-ground intersection.
    const double GroundZ=H.WheelCenter.Z-H.TireRadiusM;
    const double T=(GroundZ-H.LowerOuter.Z)/FMath::Max(GeomDenomEps,Kingpin.Z);
    const FVector GroundPoint=H.LowerOuter+Kingpin*T;
    S.ScrubRadiusM=H.WheelCenter.Y-GroundPoint.Y;
    S.TrailM=GroundPoint.X-H.WheelCenter.X;
    S.TrackHalfM=FMath::Max(MinTrackHalfM,FMath::IsFinite(H.TrackHalfM) ? H.TrackHalfM : Constants::CmToM*SU7Layout.HalfTrack);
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
    const int32 Steps=FMath::Clamp(FMath::CeilToInt32(FMath::Abs(T)/SolverTravelStepM),1,SolverMaxContinuationSteps);
    const double Dt=T/Steps;
    const FV2 U0{S.OuterU0.Y-S.OuterL0.Y,S.OuterU0.Z-S.OuterL0.Z};
    const FV2 WRel{S.W0.Y-S.OuterL0.Y,S.W0.Z-S.OuterL0.Z};
    double PhiL=0.,PhiU=0.;
    for (int32 Step=0; Step<Steps; ++Step)
    {
        const double TargetZ=S.W0.Z+Dt*(Step+1);
        for (int32 Iter=0; Iter<SolverMaxNewtonIters; ++Iter)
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
            if (FMath::Abs(F1)<SolverResidualTolM && FMath::Abs(F2)<SolverResidualTolM) break;
            double F1a,F2a,F1b,F2b;
            Eval(PhiL+SolverFiniteDiffEpsRad,PhiU,F1a,F2a,nullptr);
            Eval(PhiL,PhiU+SolverFiniteDiffEpsRad,F1b,F2b,nullptr);
            const double J11=(F1a-F1)/SolverFiniteDiffEpsRad,J12=(F1b-F1)/SolverFiniteDiffEpsRad;
            const double J21=(F2a-F2)/SolverFiniteDiffEpsRad,J22=(F2b-F2)/SolverFiniteDiffEpsRad;
            const double Det=J11*J22-J12*J21;
            if (FMath::Abs(Det)<SolverDetMin) break;
            const double DL=(-F1*J22+F2*J12)/Det;
            const double DU=(-F2*J11+F1*J21)/Det;
            PhiL+=FMath::Clamp(DL,-SolverMaxAngleStepRad,SolverMaxAngleStepRad);
            PhiU+=FMath::Clamp(DU,-SolverMaxAngleStepRad,SolverMaxAngleStepRad);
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
    const double TLo=FMath::Clamp(T-MotionRatioTravelStepM,-Hardpoints.DroopTravelM,Hardpoints.BumpTravelM);
    const double THi=FMath::Clamp(T+MotionRatioTravelStepM,-Hardpoints.DroopTravelM,Hardpoints.BumpTravelM);
    const FPose A=SolvePose(S,TLo);
    const FPose B=SolvePose(S,THi);
    const double Span=FMath::Max(GeomDenomEps,FMath::Abs(B.PhiL-A.PhiL));
    const double DTravel=FMath::Max(GeomDenomEps,FMath::Abs(THi-TLo));
    const double ArmArc=LowerArmSpringMountFrac*S.ArmLL*(Span/DTravel);
    K.MotionRatio=FMath::Clamp(ArmArc,MinMotionRatio,MaxMotionRatio);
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
    double Lo=-TieRodBisectBoundRad,Hi=TieRodBisectBoundRad;
    if (RodError(Lo)*RodError(Hi)<=0.)
    {
        for (int32 Iter=0; Iter<TieRodBisectIters; ++Iter)
        {
            const double Mid=.5*(Lo+Hi);
            if (RodError(Lo)*RodError(Mid)<=0.) Hi=Mid; else Lo=Mid;
        }
        // Toe convention: +ToeRad = geometric toe-in (front of the right-side wheel
        // rotates inboard toward -Y). In the corner frame (+X forward, +Y outboard),
        // RodError's yaw angle Delta rotates (+X) toward (+Y) = toe-out, so K.ToeRad = -Delta.
        K.ToeRad=-.5*(Lo+Hi);
    }
    // Physics 1.4 Pillar 2A: Full-travel 3D suspension kinematics from displaced
    // ball joints (BL3, BU3) and upright rotation Pose.Gamma (exact 0-ULP match at T == 0).
    const double GroundZ = (T == 0.) ? (H.WheelCenter.Z - H.TireRadiusM) : (Pose.W.Z - H.TireRadiusM);
    FVector WheelCentreDyn3 = H.WheelCenter;
    if (T == 0.)
    {
        K.CasterRad = S.CasterRad;
        K.KingpinInclRad = S.KingpinInclRad;
        K.ScrubRadiusM = S.ScrubRadiusM;
        K.TrailM = S.TrailM;
    }
    else
    {
        const FVector PivotL3 = (H.LowerInnerFront + H.LowerInnerRear) * .5;
        const FVector PivotU3 = (H.UpperInnerFront + H.UpperInnerRear) * .5;
        const FVector AxisL3 = MakeForwardAlignedAxis(H.LowerInnerFront, H.LowerInnerRear);
        const FVector AxisU3 = MakeForwardAlignedAxis(H.UpperInnerFront, H.UpperInnerRear);
        const FVector BL3 = RotateAroundAxis3D(PivotL3, AxisL3, H.LowerOuter, Pose.PhiL);
        const FVector BU3 = RotateAroundAxis3D(PivotU3, AxisU3, H.UpperOuter, Pose.PhiU);
        WheelCentreDyn3 = FVector(H.WheelCenter.X + (BL3.X - H.LowerOuter.X), Pose.W.Y, Pose.W.Z);
        const FVector Kingpin3 = BU3 - BL3;
        K.CasterRad = FMath::Atan2(-Kingpin3.X, FMath::Max(GeomDenomEps, Kingpin3.Z));
        K.KingpinInclRad = FMath::Atan2(-Kingpin3.Y, FMath::Max(GeomDenomEps, Kingpin3.Z));
        const double KingpinGroundT = (GroundZ - BL3.Z) / FMath::Max(GeomDenomEps, Kingpin3.Z);
        const FVector GroundPoint3 = BL3 + Kingpin3 * KingpinGroundT;
        K.ScrubRadiusM = Pose.W.Y - GroundPoint3.Y;
        K.TrailM = GroundPoint3.X - WheelCentreDyn3.X;
    }
    // Front-view instant centre and roll-centre height (axle symmetric).
    const FV2 BL=RotateAround(S.PivotL,S.OuterL0,Pose.PhiL);
    const FV2 BU=RotateAround(S.PivotU,S.OuterU0,Pose.PhiU);
    FV2 IC{0.,0.};
    if (IntersectLines(S.PivotL,BL,S.PivotU,BU,IC))
    {
        K.InstantCenterY=IC.Y;
        K.InstantCenterZ=IC.Z;
        const FV2 Contact{Pose.W.Y,GroundZ};
        const double CenterY=-S.TrackHalfM;
        if (FMath::Abs(IC.Y-Contact.Y)>LineIntersectEps)
        {
            const double F=(CenterY-Contact.Y)/(IC.Y-Contact.Y);
            K.RollCenterHeightM=Contact.Z+F*(IC.Z-Contact.Z)-GroundZ;
        }
    }
    // Side-view instant centre for dynamic anti-dive / anti-squat across wheel travel:
    // chassis-fixed wishbone hinge-plane SVIC paired with the displaced tire contact patch
    // (exact 0-ULP match at T == 0; progressive reduction in bump compression).
    FV2 ICs{0.,0.};
    if (IntersectLines(S.SideLowerInner,S.SideLowerOuter,S.SideUpperInner,S.SideUpperOuter,ICs))
    {
        const double ContactX=WheelCentreDyn3.X;
        const double ContactZ=GroundZ;
        const double TanTheta=(ICs.Z-ContactZ)/FMath::Max(SideViewIcMinArmM,FMath::Abs(ICs.Y-ContactX))*
            (ICs.Y<ContactX ? 1. : -1.);
        const double Wheelbase=FMath::Max(MinWheelbaseM,H.WheelbaseM);
        const double CgHeight=FMath::Max(MinCgHeightM,H.CgHeightM);
        K.AntiDivePct=FMath::Clamp(PercentScale*TanTheta*Wheelbase/CgHeight*Hardpoints.BrakeShare,AntiGeomMinPct,AntiGeomMaxPct);
        K.AntiSquatPct=FMath::Clamp(PercentScale*TanTheta*Wheelbase/CgHeight*Hardpoints.DriveShare,AntiGeomMinPct,AntiGeomMaxPct);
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
    G.WheelbaseM=Constants::CmToM*SU7Layout.Base();
    G.TrackFrontM=Constants::HalfTrackCmToTrackM*SU7Layout.HalfTrackFor(0);
    G.TrackRearM=Constants::HalfTrackCmToTrackM*SU7Layout.HalfTrackFor(2);
    G.CgHeightM=Su7Geom::CgHeightM;
    G.StaticRideHeightM=Su7Geom::StaticRideHeightM;
    auto MakeCorner=[&](bool bFront)
    {
        FCornerGeometry C;
        FHardpoints& H=C.Hardpoints;
        H=TourSuspension::FHardpoints{};
        H.bFront=bFront;
        H.TrackHalfM=bFront ? 0.5*G.TrackFrontM : 0.5*G.TrackRearM;
        H.BrakeShare=bFront ? Su7Geom::FrontBrakeShare : Su7Geom::RearBrakeShare;
        H.DriveShare=bFront ? Su7Geom::FrontDriveShare : Su7Geom::RearDriveShare;
        H.TireRadiusM=Su7Geom::TireRadiusM;
        if (!bFront)
        {
            H.UpperInnerFront=FVector(Su7Geom::RearUpperInnerFrontX,Su7Geom::RearUpperInnerY,Su7Geom::RearUpperInnerZ);
            H.UpperInnerRear=FVector(Su7Geom::RearUpperInnerRearX,Su7Geom::RearUpperInnerY,Su7Geom::RearUpperInnerZ);
            H.UpperOuter=FVector(Su7Geom::RearUpperOuterX,Su7Geom::RearUpperOuterY,Su7Geom::RearUpperOuterZ);
            H.LowerInnerFront=FVector(Su7Geom::RearLowerInnerFrontX,Su7Geom::RearLowerInnerY,Su7Geom::RearLowerInnerZ);
            H.LowerInnerRear=FVector(Su7Geom::RearLowerInnerRearX,Su7Geom::RearLowerInnerY,Su7Geom::RearLowerInnerZ);
            H.LowerOuter=FVector(Su7Geom::RearLowerOuterX,Su7Geom::RearLowerOuterY,Su7Geom::RearLowerOuterZ);
            H.TieRodInner=FVector(Su7Geom::RearTieRodInnerX,Su7Geom::RearTieRodInnerY,Su7Geom::RearTieRodInnerZ);
            H.TieRodOuter=FVector(Su7Geom::RearTieRodOuterX,Su7Geom::RearTieRodOuterY,Su7Geom::RearTieRodOuterZ);
        }
        return C;
    };
    G.FrontLeft=G.FrontRight=MakeCorner(true);
    G.RearLeft=G.RearRight=MakeCorner(false);
    return G;
}

FVehicleGeometry FVehicleGeometry::MakeGT3()               { return MakeFromHardpoints(Gt3GeometryTable[0]); }
FVehicleGeometry FVehicleGeometry::MakePorsche992GT3R()    { return MakeFromHardpoints(Gt3GeometryTable[1]); }
FVehicleGeometry FVehicleGeometry::MakeMercedesAmgGT3Evo() { return MakeFromHardpoints(Gt3GeometryTable[2]); }
FVehicleGeometry FVehicleGeometry::MakeBmwM4GT3()          { return MakeFromHardpoints(Gt3GeometryTable[3]); }
FVehicleGeometry FVehicleGeometry::MakeMcLaren720SGT3()    { return MakeFromHardpoints(Gt3GeometryTable[4]); }

FVehicleGeometry FVehicleGeometry::MakeForVehicle(ETourVehicleId Id)
{
    if (Id == ETourVehicleId::Su7Ultra)
    {
        return MakeSU7();
    }
    const int32 RawIdx = static_cast<int32>(Id) - 1;
    const int32 RowIdx = (RawIdx >= 0 && RawIdx < UE_ARRAY_COUNT(Gt3GeometryTable)) ? RawIdx : 0;
    return MakeFromHardpoints(Gt3GeometryTable[RowIdx]);
}

FVector ComputeBoxInertia(double MassKg,double LengthM,double WidthM,double HeightM)
{
    const double M=FMath::Max(0.,MassKg);
    return FVector(
        M*(FMath::Square(WidthM)+FMath::Square(HeightM))/BoxInertiaDivisor,
        M*(FMath::Square(LengthM)+FMath::Square(HeightM))/BoxInertiaDivisor,
        M*(FMath::Square(LengthM)+FMath::Square(WidthM))/BoxInertiaDivisor);
}

FMatrix ComputeInertiaTensor(double MassKg,const FVector& HalfExtents,const FVector& CgOffset)
{
    const FVector L(FMath::Max(MinInertiaExtentM,HalfExtents.X*2.),FMath::Max(MinInertiaExtentM,HalfExtents.Y*2.),
        FMath::Max(MinInertiaExtentM,HalfExtents.Z*2.));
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
    const int32 Substeps=FMath::Clamp(FMath::CeilToInt32(Dt/UnsprungMaxStepDtS),1,UnsprungMaxSubsteps);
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
