#pragma once
#include "CoreMinimal.h"
#include "TourTire.h"
#include "TourBrakes.h"
#include "TourContact.h"

// Pure-physics 4-wheel integration harness for Tire Model v2 + Braking System v2.
// It mirrors the production TourContact::Solve pose/substep/load/ARB loop on a
// flat surface so the calibrated envelope can be compared directly:
//   * ProductionCompat: reproduces TourUltra/TourContact braking forces using
//     the TourTire compatibility profile and TourBrakes::ProductionCompat().
//   * TireV2: uses TourTire::StepWheel + TourBrakes::Step with relaxation,
//     thermal/wear state, friction-ellipse combined slip and optional ABS.
// The harness is deterministic and has no world/UObject dependencies; tests and
// the benchmark/telemetry harness drive it directly.
namespace TourTireBrakeSim
{
enum class ESimMode : uint8
{
    ProductionCompat = 0,
    TireV2 = 1
};

struct FSimConfig
{
    ESimMode Mode = ESimMode::TireV2;
    TourTire::ECombinedMode Combined = TourTire::ECombinedMode::FrictionEllipse;
    TourTire::ESurface Surface = TourTire::ESurface::DryAsphalt;
    double Wetness = 0.;
    double GripScale = 1.;
    double CamberRad = 0.;
    double ToeRad = 0.;
    bool bAbs = true;
    bool bHandbrakeAbs = false;
    TourTire::FParams TireParams;
    TourBrakes::FBrakeSpec BrakeSpec;
    // Simple drive model used for launch and speed-hold cornering tests only.
    double MaxDriveTorqueFrontNm = 900.; // per wheel
    double MaxDriveTorqueRearNm = 1400.; // per wheel
    double WheelInertiaKgM2 = 1.2;
    double SpeedHoldKp = 2500.;
    double SpeedHoldKi = 350.;
    double AvailableRegenTorqueNm = 0.;
    double RegenAvailablePerWheel[4] = {0., 0., 0., 0.};
    double EscTorqueDeltaNm[4] = {0., 0., 0., 0.};

    static FSimConfig ProductionCompat();
    static FSimConfig TireV2();
};

struct FSimControls
{
    double Pedal = 0.;
    double Brake = 0.;
    double SteerDeg = 0.;
    double Handbrake = 0.;
    // If >= 0, overrides pedal with a PI speed-hold drive torque.
    double SpeedHoldMps = -1.;
};

struct FWheelTelemetry
{
    double LoadN = 0.;
    double SlipAngleRad = 0.;
    double SlipRatio = 0.;
    double SlipRatioMeasured = 0.;
    double Fx = 0.;
    double Fy = 0.;
    double GripN = 0.;
    double Mu = 0.;
    double Utilization = 0.;
    double ThermalScale = 1.;
    double WearScale = 1.;
    double PressureScale = 1.;
    double AlignTorqueNm = 0.;
    double SlipPowerW = 0.;
    double TempC = 85.;
    double Wear = 0.;
    double Grain = 0.;
    double PressureKPa = 210.;
    double Omega = 0.;
    double WheelSpeedMps = 0.;
    double BrakeTorqueNm = 0.;
    double RegenTorqueNm = 0.;
    double DiscTempC = 40.;
    double Fade = 1.;
    double AbsScale = 1.;
    double EscTorqueNm = 0.;
    bool bLocked = false;
    bool bAbsActive = false;
    bool bSupported = false;
};

struct FSimStepOutput
{
    FVector Force = FVector::ZeroVector;
    FVector Torque = FVector::ZeroVector;
    FWheelTelemetry Wheel[4];
    double SpeedMps = 0.;
    double FrontLoadShare = 0.;
    double TotalBrakeTorqueNm = 0.;
    double TotalRegenTorqueNm = 0.;
    double RegenPowerW = 0.;
};

struct FSimState
{
    TourContact::FBody Body;
    TourTire::FWheelDynamicsState Wheels[4];
    TourBrakes::FBrakeState Brakes;
    double Time = 0.;
    double Distance = 0.;
    double SpeedIntegral = 0.;
    double Spin[4] = {};
};

struct FStraightBrakeResult
{
    double DistanceM = 0.;
    double TimeS = 0.;
    double PeakFrontShare = 0., MinFrontShare = 1.;
    double PeakPitchDeg = 0.;
    double PeakLoadN = 0., MinLoadN = 1.e9;
    double PeakDiscTempC = 0.;
    double MinFade = 1.;
    double MaxBrakePowerW = 0.;
    double MaxSlipMove = 0.;
    double MinOmegaRatioMove = 1.;
    double MeanSlipMove = 0.;
    int32 SlipSamples = 0;
    bool bLockedMove = false;
    bool bAbsActive = false;
    bool bFinite = true;
};

struct FCornerResult
{
    double AvgAyG = 0.;
    double PeakAyG = 0.;
    double AvgYawDps = 0.;
    double AvgBodySlipDeg = 0.;
    double AvgFrontSlipDeg = 0.;
    double AvgRearSlipDeg = 0.;
    double PeakLoadN = 0.;
    double MaxRollDeg = 0.;
    double MaxPitchDeg = 0.;
    double AvgSpeedMps = 0.;
    double MaxUtilization = 0.;
    bool bFinite = true;
};

void InitSimState(FSimState& State, const FSimConfig& Config, double SpeedMps = 0.,
    double HeightM = .50);

// Runs one outer physics step including body integration. Uses the production
// substep count in compatibility mode and a 1/960 s inner-step target for v2.
FSimStepOutput StepSim(FSimState& State, const FSimConfig& Config,
    const FSimControls& Controls, double Dt);

// Convenience deterministic runs used by tests and the benchmark harness.
FStraightBrakeResult RunStraightBrake(double StartKph, double Hz, const FSimConfig& Config,
    const FSimControls& Controls, double MaxSeconds = 20.);

FCornerResult RunSteadyCorner(const FSimConfig& Config, double SpeedMps, double SteerDeg,
    double Seconds, double Hz);
}
