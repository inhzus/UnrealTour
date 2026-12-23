#pragma once
#include "CoreMinimal.h"

// Braking-distance and corner-entry planner for the overhauled grip, brake and
// active-aero envelope. Used by AutoDrive (TourRacingDriver), the manual brake
// cue (TourManual) and the stop-test validation gates. It deliberately applies
// configurable use factors below the theoretical limit so the car has margin
// for transients, combined slip and driver reaction.
namespace TourBrakePlanner
{
    struct FBrakeEnvelope
    {
        double MassKg = 2435.;
        double Gravity = 9.81;
        double AirDensity = 1.225;
        double Mu = 1.44;
        double LoadRefN = 6600.;
        double LoadSlope = .06;
        double LoadClampMin = .74;
        double LoadClampMax = 1.08;
        double BaseClA = .48;
        double BaseCdA = .72;
        double BrakeDeltaClA = .95;
        double BrakeDeltaCdA = .10;
        double BrakeFrontShare = .44;
        double Crr = .013;
        double CgHeightM = .45;
        double WheelbaseM = 3.0;
        double StaticFrontShare = .40;
        double BrakeTorqueFrontNm = 7300.;
        double BrakeTorqueRearNm = 3660.;
        double BrakeUse = .92;
        double LateralUse = .88;
        double DownforceUse = .85;
        double ReactionTimeS = .60;

        static FBrakeEnvelope GT3Race();
        static FBrakeEnvelope RoadLegacy();
    };

    struct FDecelBreakdown
    {
        double SpeedMps = 0.;
        double DownforceN = 0.;
        double DragN = 0.;
        double FrontLoadN = 0.;
        double RearLoadN = 0.;
        double FrontTireN = 0.;
        double RearTireN = 0.;
        double TorqueLimitN = 0.;
        double TotalN = 0.;
        double DecelMps2 = 0.;
        double DecelG = 0.;
        double DownforceUsed = 0.;
    };

    FDecelBreakdown DecelAtSpeed(const FBrakeEnvelope& Env, double SpeedMps,
        double BrakeDeploy = 1., double SurfaceMuScale = 1., double GradientDeg = 0.);
    double StopDistanceM(const FBrakeEnvelope& Env, double V0Mps, double V1Mps,
        double BrakeDeploy = 1., double SurfaceMuScale = 1., double GradientDeg = 0.);
    double CornerSpeedMps(const FBrakeEnvelope& Env, double RadiusM, double LateralUseScale = 1.);
    double LateralAccelG(const FBrakeEnvelope& Env, double SpeedMps, double LateralUseScale = 1.);
    double ReactionDistanceM(const FBrakeEnvelope& Env, double SpeedMps, double ReactionTimeS = -1.);
    double BrakePointDistanceM(const FBrakeEnvelope& Env, double V0Mps, double VCornerMps,
        double SurfaceMuScale = 1., double ReactionTimeS = -1.);
    double MaxSpeedForDistanceM(const FBrakeEnvelope& Env, double AvailableDistanceM,
        double VCornerMps, double SurfaceMuScale = 1., double ReactionTimeS = -1.);
    double EstimateLapTimeDeltaS(const FBrakeEnvelope& OldEnv, const FBrakeEnvelope& NewEnv,
        double StraightLengthM, int32 CornerCount = 10);
}
