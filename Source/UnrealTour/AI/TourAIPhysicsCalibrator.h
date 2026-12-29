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

    // AI 4.5 Pillar 1: Pure-SI Coupled Dual-Axle Friction-Circle Cornering Input/Output.
    // Directly consumes TourTireMF62 staggered axle load sensitivity (FrontLoadRefN / RearLoadRefN / LoadSlope),
    // TourAero (incl. Physics 1.3 circuit trim & asymmetric dirty-air downforce loss), 3D road banking/grade/vertical
    // curvature, per-wheel L/R wet mu (TourWetPhysics), and Physics 1.3 per-axle thermal/wear/blister state.
    struct FDualAxleCornerInput
    {
        TourBrakePlanner::FBrakeEnvelope Env;
        double SpeedMps = 30.0;                 // [Physical] m/s, evaluation speed
        double SignedCurvInvM = 0.0;            // [Physical] 1/m, + = right turn (left wheels outer), - = left turn
        double GradeRad = 0.0;                  // [Physical] rad, road longitudinal slope (+ uphill)
        double CamberRad = 0.0;                 // [Physical] rad, road transverse banking (+ right edge lower)
        double VerticalCurvInvM = 0.0;          // [Physical] 1/m, + valley compression, - crest unloading
        double WetMuScaleLeft = 1.0;            // [Physical] dimensionless, left wheel-track mu scale vs Env.Mu
        double WetMuScaleRight = 1.0;           // [Physical] dimensionless, right wheel-track mu scale vs Env.Mu
        double FrontThermalGripScale = 1.0;     // [Physical] dimensionless, front axle thermal + wear + blister mu scale
        double RearThermalGripScale = 1.0;      // [Physical] dimensionless, rear axle thermal + wear + blister mu scale
        double FrontAeroDirtyScale = 1.0;       // [Physical] dimensionless, front aero downforce retention in wake [0..1]
        double RearAeroDirtyScale = 1.0;        // [Physical] dimensionless, rear aero downforce retention in wake [0..1]
    };

    struct FDualAxleCornerResult
    {
        double FrontAxleLatMps2 = 0.0;          // [Derived] m/s^2, front axle tire lateral limit F_y,max,F / (m * f_F)
        double RearAxleLatMps2 = 0.0;           // [Derived] m/s^2, rear axle tire lateral limit F_y,max,R / (m * f_R)
        double TireLimitingLatMps2 = 0.0;       // [Derived] m/s^2, min(FrontAxleLatMps2, RearAxleLatMps2)
        double CombinedLatMps2 = 0.0;           // [Derived] m/s^2, 3D banked road-plane limiting lateral acceleration
        double FrontAxleLoadN = 0.0;            // [Derived] N, total front axle vertical load F_z,F
        double RearAxleLoadN = 0.0;             // [Derived] N, total rear axle vertical load F_z,R
        double NormalGScale = 1.0;              // [Derived] dimensionless, 3D normal acceleration ratio g_norm / g
        bool bFrontLimited = false;             // true when front axle saturates before rear axle
    };

    // AI 4.0 Wave 1 + AI 4.5 Pillar 1 — Layer 1 Track & Vehicle Physics Self-Calibration Engine.
    // Replaces all per-track (AiBrakeUseScale, bSteep3DCircuit, NarrowCurvyCorridor) and
    // per-car (!bGT3 0.945/0.940/0.930, hardcoded 0.38 m Huracan CG, IsoPaceTrimScale)
    // magic crutches with pure-SI vehicle dynamics and deterministic 1D Brent root-finding.
    class FTourAIPhysicsCalibrator
    {
    public:
        // Compute effective per-axle grip scale from Physics 1.3 thermal + wear + irreversible blistering
        // without double-counting when GripScale already includes blister loss.
        static double ResolveEffectiveAxleThermalGrip(double AxleGripScale, double AxleBlister, bool bValid);

        // Compute Physics 1.3 tread-thinning adjusted rear flash onset temperature (C).
        static double ResolveThinnedFlashOnsetC(double BaseFlashOnsetC, double ZoneWearMax);

        // Evaluate exact quasi-steady dual-axle lateral acceleration limit (m/s^2) on a 3D banked road
        // with staggered MF6.2 load sensitivity, per-wheel outer/inner lateral load transfer & L/R wet mu,
        // roll-camber compliance, and front/rear aero & thermal/blister balance. Zero heap allocations.
        static FDualAxleCornerResult EvaluateDualAxleLateralLimit(const FDualAxleCornerInput& In);

        // Solve coupled 3D dual-axle cornering speed v_lim(s) satisfying v^2 * |k| = a_y,max(s, v)
        // via fixed-point iteration. Strictly 0 heap allocations.
        static double SolveDualAxleCornerSpeedMps(
            FDualAxleCornerInput In,
            double MaxSpeedMps,
            FDualAxleCornerResult* OutDiag = nullptr);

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
