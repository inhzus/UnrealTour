#pragma once
#include "TourRoute.h"
#include "Vehicle/Physics/TourSteering.h"

class ATourDriver;
namespace TourBrakePlanner { struct FBrakeEnvelope; struct FRouteBrakePlan; struct FBendWindow; }
namespace TourDrive
{
struct FManualInput
{
    float Keys=0, Stick=0, Throttle=0, Brake=0;
    float Demand(const TourSteering::FInputFilter& Filter) const
    {
        // User steering sensitivity scales keyboard targets too; the default
        // filter (1.0) reproduces the original Demand() law exactly.
        return FMath::Clamp(Keys*float(Filter.LinearScale)+float(TourSteering::ApplyCurve(Stick,Filter)),-1.f,1.f);
    }
    float Demand() const
    {
        // Canonical TourSteering input curve: .11 deadzone plus the historical
        // linear+quadratic stick response (identical outputs to the old law).
        TourSteering::FInputFilter Filter;
        Filter.Deadzone=.11;
        Filter.CurveExponent=1.;
        Filter.LinearScale=1.;
        Filter.QuadraticMix=.48;
        return Demand(Filter);
    }
};

// A short key tap uses less lock than a hold. Unwind faster and integrate
// across zero so reversing lock does not depend on the render step.
inline float ManualSteer(float Current,float Target,float Dt,bool Digital,const TourSteering::FInputFilter& Filter)
{
    TourSteering::FSteerState State;
    State.AngleRad=Current;
    return float(TourSteering::StepSteer(State,Target,Dt,Digital,Filter));
}
inline float ManualSteer(float Current,float Target,float Dt,bool Digital)
{
    TourSteering::FInputFilter Filter;
    Filter.DigitalRatePerS=5.25;
    Filter.ReturnRatePerS=11.;
    Filter.ReverseRatePerS=13.;
    Filter.WheelRatePerS=11.;
    return ManualSteer(Current,Target,Dt,Digital,Filter);
}

struct FBrakeCueConfig
{
    // [Rationale] Visual anticipation lead time (s) for a driver already watching the Prepare
    // countdown bar; matches TourBrakePlanner::BrakeCueCalibration::DefaultLeadTimeS (0.05 s)
    // so Margin=0 aligns +4..+10 m ahead of real physical optimal braking.
    double ReactionTimeS=.05;          // seconds
    // [Rationale] 93% of live tire+aero lateral grip matching the shared 3D player reference plan
    // (TourBrakePlanner::BrakeCueCalibration::PlanLateralUse).
    double LateralUse=.93;             // dimensionless fraction of peak lateral grip
    // [Rationale] 93% of live tire+aero+brake deceleration capacity matching the shared 3D player
    // reference plan (TourBrakePlanner::BrakeCueCalibration::PlanBrakeUse).
    double BrakeUse=.93;               // dimensionless fraction of peak braking decel
    // [Source/Rationale] Circular-arc outside-inside-outside racing line widening:
    // on a ~15 m track, ~4.2 m usable half-width enlarges effective corner radius
    // by DeltaR = min(R * MaxGain, w / (1 - cos(theta/2))), matching Silverstone
    // Abbey (R_ctr=61.3 m -> R_line~94 m) and Loop (21.2 -> 27.0 m).
    double RacingLineHalfWidthM=4.2;   // metres of usable track half-width
    double MaxRacingLineRadiusGain=.55;// dimensionless cap on DeltaR / R_center
    // Legacy stateless zero-aero fallback (only when caller omits VehicleEnv).
    double LegacyReactionTimeS=.45;    // seconds
    double LegacyLateralUse=.72;       // dimensionless
    double LegacyBrakeUse=.75;         // dimensionless
};

struct FBrakeCue
{
    int32 Turn=0;
    bool bRight=false, bBrake=false;
    double TargetKph=0., MarginM=0., DistanceToCornerM=0.;
    double BrakePointStationM=0., ApexStationM=0., PrepareHorizonM=0.;
    bool bSharedPlanActive=false;
    void Update(double Station,double Length,double OffsetM,double SpeedMps,double Grip,double Accel,
        const TourBrakePlanner::FBrakeEnvelope* VehicleEnv=nullptr,
        const FBrakeCueConfig& Config=FBrakeCueConfig{},
        const TourBrakePlanner::FRouteBrakePlan* SharedPlan=nullptr,
        const TArray<TourBrakePlanner::FBendWindow>* CircuitBends=nullptr);
};

struct FManualLog
{
    TUniquePtr<FArchive> File;
    FTransform At;
    float Pending=0.f;
    double YawRate=0.;
    int32 Hits=0, Resets=0;
    FVector Impact=FVector::ZeroVector;
    double Next=0., LastContact=-1.;
    bool bReplay=false;
    FString Scenario=TEXT("live");
    void Open(bool Replay);
    void Write(const FString& Line,bool Flush);
};

#if WITH_DEV_AUTOMATION_TESTS
struct FManualReplay
{
    FManualInput Held;
    double Start=0., Next=0., Warned=-1., GoalKph=0.;
    int32 Test=0, StartLap=0;
    void Read(ATourDriver& Car,const FProjection& Road,double Time,float Limit,FManualInput& Input);
};
#endif
}
