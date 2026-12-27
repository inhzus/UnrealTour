#pragma once

#include "CoreMinimal.h"
#include "TourAIDriverProfile.h"
#include "../Vehicle/Physics/TourBrakePlanner.h"

namespace TourAI
{
    // Pure-SI physical vehicle inputs consumed by Layer 1 Self-Calibration
    // (zero per-car IDs, zero per-class magic multipliers, zero heap allocations).
    struct FVehiclePhysicsInput
    {
        double MassKg = 1300.0;                  // [Physical] kg, total vehicle curb+driver mass
        double WheelbaseM = 2.65;                // [Physical] m, front-to-rear axle wheelbase L
        double HalfTrackM = 0.85;                // [Physical] m, half track width (T / 2)
        double StaticCgHeightM = 0.42;           // [Physical] m, static CG height above road plane
        double StaticFrontShare = 0.42;          // [Physical] dimensionless, static front axle weight fraction (b / L)
        double FrontAeroBalance = 0.39;          // [Physical] dimensionless, front downforce share
        double BaseClA = 2.40;                   // [Physical] m^2, base aerodynamic downforce area C_L * A
        double LateralMu = 1.58;                 // [Physical] dimensionless, nominal tire peak lateral mu
        double PeakSlipAngleRad = 0.122;         // [Physical] rad, tire peak lateral slip angle alpha_peak
        double PeakSlipRatio = 0.10;             // [Physical] dimensionless, tire peak longitudinal slip kappa_peak

        // Optional explicit axle cornering stiffnesses (N/rad) from MF6.2 PKy1/PKy2;
        // <= 0 derives analytically from LateralMu * F_z / PeakSlipAngleRad.
        double FrontCorneringStiffNPerRad = 0.0; // [Physical] N/rad, front axle total cornering stiffness C_f
        double RearCorneringStiffNPerRad = 0.0;  // [Physical] N/rad, rear axle total cornering stiffness C_r

        // Physical brake hydraulic & Bosch M5 ABS parameters (from TourBrakeController::FControllerConfig).
        bool bAbsEnabled = true;                 // [Physical] bool, active wheel-slip ABS
        double BrakeAttackTauS = 0.030;          // [Physical] s, hydraulic line pressure attack time constant
        double AbsTargetSlip = 0.071;            // [Physical] dimensionless, regulated ABS slip target
        double AbsLowSlip = 0.059;               // [Physical] dimensionless, ABS re-apply slip floor
        double AbsHighSlip = 0.108;              // [Physical] dimensionless, ABS dump onset ceiling
        double AbsApplyRatePerS = 12.5;          // [Physical] s^-1, ABS valve re-apply slew rate
        double AbsReleaseRatePerS = 32.0;        // [Physical] s^-1, ABS solenoid dump slew rate
        double AbsHighSpeedSlipReduction = 0.015;// [Physical] dimensionless, target slip drop at HighSpeedRefMps
        double AbsHighSpeedRefMps = 90.0;        // [Physical] m/s, speed reference for high-speed ABS slip taper
    };

    // Derived vehicle dynamics calibration outputs (all SI or dimensionless, strictly POD).
    struct FVehicleCalibrationResult
    {
        double DynamicCgHeightM = 0.38;          // [Derived] m, aero-squat-adjusted dynamic CG height
        double YawInertiaKgM2 = 1850.0;          // [Derived] kg*m^2, estimated chassis yaw moment of inertia I_z
        double FrontCorneringStiffNPerRad = 166000.0; // [Derived] N/rad, front axle cornering stiffness C_f
        double RearCorneringStiffNPerRad = 241000.0;  // [Derived] N/rad, rear axle cornering stiffness C_r
        double YawTimeConstantS = 0.052;         // [Derived] s, yaw inertia response time constant sqrt(I_z / (C_f a^2 + C_r b^2))
        double RollTimeConstantS = 0.054;        // [Derived] s, sprung roll/load-transfer time constant
        double TransientLatTauS = 0.075;         // [Derived] s, combined lateral transient bandwidth time constant
        double AbsEfficiency = 0.94;             // [Derived] dimensionless, sustained ABS braking modulation efficiency
        double AbsHighSpeedSlipLoss = 0.02;      // [Derived] dimensionless, additional ABS slip-curve loss at 90 m/s
        double BrakeAnticipationBaseS = 0.085;   // [Derived] s, hydraulic + controller latency compensation tau_hyd + 0.5*dt
        double UndersteerGradientRadPerMps2 = 0.0028; // [Derived] rad/(m/s^2), analytical bicycle-model understeer gradient K_us
        double LookaheadTimeS = 0.38;            // [Derived] s, velocity preview time constant derived from chassis bandwidth
        double MinLookaheadM = 7.5;              // [Derived] m, minimum preview horizon (~2.8 * L)
        double MaxLookaheadM = 30.0;             // [Derived] m, maximum preview horizon (~11.0 * L)
    };

    // Output diagnostics from the deterministic 1D Brent Iso-Pace Solver.
    struct FIsoPaceSolveResult
    {
        double UtilizationTrim = 1.0;            // [Derived] dimensionless, solved friction-circle trim alpha_iso
        double TargetLapTimeS = 0.0;             // [Derived] s, target clean-air lap time T_base * (1 + delta_dna)
        double SolvedLapTimeS = 0.0;             // [Derived] s, achieved solved plan lap time
        double ResidualS = 0.0;                  // [Derived] s, SolvedLapTimeS - TargetLapTimeS
        int32 IterationsUsed = 0;                // count, Brent iterations executed
        bool bConverged = false;                 // true if |ResidualS| <= ToleranceS or bracket hit physical ceiling
    };

    // AI 4.0 Wave 1 — Layer 1 Track & Vehicle Physics Self-Calibration Engine.
    // Replaces all per-track (AiBrakeUseScale, bSteep3DCircuit, NarrowCurvyCorridor) and
    // per-car (!bGT3 0.945/0.940/0.930, hardcoded 0.38 m Huracan CG, IsoPaceTrimScale)
    // magic crutches with pure-SI vehicle dynamics and deterministic 1D Brent root-finding.
    class FTourAIPhysicsCalibrator
    {
    public:
        // Compute Pacejka MF6.2 axle cornering stiffness C_axle = 2 * K_yalpha(F_z_wheel) [N/rad]
        // directly from MF6.2 PKy1, PKy2, PKy4, and F_z0 at static per-wheel vertical load.
        static double ComputeMf62AxleCorneringStiffNPerRad(
            double StaticWheelLoadN,
            double NominalLoadN,
            double PKy1,
            double PKy2,
            double PKy4 = 2.0);

        // Derive all Layer 1 vehicle dynamic envelopes, ABS efficiency, yaw/roll transient lag,
        // analytical bicycle-model understeer gradient, and preview bounds from pure SI inputs.
        static FVehicleCalibrationResult CalibrateVehicle(const FVehiclePhysicsInput& In);

        // Compute deterministic dimensionless clean-air pace offset fraction delta_target(DNA)
        // directly from the 6 orthogonal Driver DNA axes (zero lookup tables; Balanced == 0.0).
        static double ComputeDnaTargetPaceOffsetFrac(const FDriverDNA& DNA);

        // Compute exact kinematic lap time integral (s) along a closed-loop FRouteBrakePlan.
        static double IntegratePlanLapTimeS(const TourBrakePlanner::FRouteBrakePlan& Plan);

        // Compute exact kinematic lap time integral (s) from solved line points and speed array.
        static double IntegrateSpeedProfileLapTimeS(
            const TArray<FVector2D>& LinePointsM,
            const TArray<double>& SpeedMps);

        // Deterministic 1D Brent's method root-finder solving for the dimensionless utilization
        // trim alpha_iso in [MinTrim, MaxTrim] such that EvalLapTimeS(alpha_iso) == TargetLapTimeS.
        // Strictly bounded, zero heap allocations, deterministic IEEE-754 double arithmetic.
        static FIsoPaceSolveResult SolveIsoPaceTrimBrent(
            double TargetLapTimeS,
            TFunctionRef<double(double)> EvalLapTimeS,
            double MinTrim = 0.945,
            double MaxTrim = 1.040,
            double ToleranceS = 0.005,
            int32 MaxIterations = 10);
    };
}
