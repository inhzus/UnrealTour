#pragma once
#include "CoreMinimal.h"

// Braking surface, gradient, wetness, kerb, off-track debris and lockup
// flat-spot model. Pure SI helper layer used by the controller/planner and
// validated independently; the production tire surface table remains in
// TourTire and is scaled through these factors when conditions are active.
namespace TourBrakeSurface
{
    enum class EBrakeSurface : uint8
    {
        DryAsphalt = 0,
        WetAsphalt = 1,
        StandingWater = 2,
        Kerb = 3,
        Painted = 4,
        Gravel = 5,
        Grass = 6,
        Debris = 7
    };
    inline constexpr int32 SurfaceCount = 8;

    struct FSurfaceBrakeSpec
    {
        double MuScale = 1.;
        double Rolling = .013;
        double WetnessDerate = .85;
        double HydroplaneSpeedMps = 80.;
        double KerbRumbleAmp = 0.;
        double KerbFreqHzPerMps = .6;
        double DebrisGainPerS = 0.;
        double CoolingScale = 1.;
        double LockFrictionLoss = 0.;
        double FlatspotRatePerS = 0.;
        double RecoveryPerS = 0.;
    };

    const FSurfaceBrakeSpec& Lookup(EBrakeSurface Surface);
    const TCHAR* SurfaceName(EBrakeSurface Surface);

    struct FEnvironment
    {
        double Wetness = 0.;
        double TrackTempC = 25.;
        double GradientDeg = 0.;
        double CrossSlopeDeg = 0.;
        double Debris = 0.;
        int32 Surface[4] = {0, 0, 0, 0};
        double Kerb[4] = {0., 0., 0., 0.};
        double Flatspot[4] = {0., 0., 0., 0.};
    };

    struct FEnvironmentOutput
    {
        double MuScale[4] = {1., 1., 1., 1.};
        double SurfaceMu[4] = {1., 1., 1., 1.};
        double Rolling[4] = {.013, .013, .013, .013};
        double NormalLoadScale = 1.;
        double GradeAccelMps2 = 0.;
        double LateralGradeAccelMps2 = 0.;
        double WaterFilm = 0.;
        double DebrisCoolingScale = 1.;
        double DebrisGripScale = 1.;
        double FlatspotGripScale[4] = {1., 1., 1., 1.};
        double KerbRumbleForceN[4] = {};
        bool bHydroplaning = false;
        bool bDebrisWarning = false;
        bool bFlatspotWarning = false;
        bool bKerb[4] = {false, false, false, false};
    };

    struct FState
    {
        double Debris = 0.;
        double Flatspot[4] = {0., 0., 0., 0.};
        double LockTime[4] = {0., 0., 0., 0.};
        double Spread = 0.; // left/right mu difference from split-mu/kerb
        bool bInitialized = false;
    };

    struct FStepInput
    {
        double SpeedMps = 0.;
        double Dt = 0.;
        double LoadN[4] = {};
        double SlipRatio[4] = {};
        int32 Surface[4] = {0, 0, 0, 0};
        double Kerb[4] = {0., 0., 0., 0.};
        double Wetness = 0.;
        double GradientDeg = 0.;
        double CrossSlopeDeg = 0.;
        double SurfaceTempC = 25.;
    };

    void ResetState(FState& State);
    double SurfaceMuFor(EBrakeSurface Surface, double Wetness, double SpeedMps, bool& bOutHydroplane);
    FEnvironmentOutput Evaluate(const FEnvironment& Env, double SpeedMps, const double LoadN[4]);
    FEnvironmentOutput Step(FState& State, const FStepInput& In);
    double GradientAccelMps2(double GradientDeg, double CrossSlopeDeg = 0.);
    double BrakingDistanceOnSurfaceM(double V0Mps, double V1Mps, double Mu, double Wetness,
        double GradientDeg, double MassKg, double Crr = .013, double DownArea = .48, double CdA = .72);
}
