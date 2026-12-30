#pragma once

#include "CoreMinimal.h"
#include "TourAIMultiLaneAtlas.h"
#include "../TourAIRacecraftTypes.h"
#include "../../Vehicle/Physics/TourDamage.h"

namespace TourDrive
{
    struct FAIDifficultyProfile;
    struct FRacecraftInput;
    struct FVehicleEnvelope;
    struct FRoute;
}

namespace TourWetness
{
    struct FTrackWetnessFieldView;
}

// ============================================================================
// AI 5.0 SimAtlas — Layer 2: Energy-Based Calibrated Limit-Tracker
// ============================================================================
// Replaces the legacy AccelPlan early-braking trap and caliper-vs-tire pedal
// mismatch with:
//   1. O(1) Real-Time Physics 1.6 Perturbation Bridge (Wind, Air Density,
//      Collision Damage + Steer-Pull Cancellation, Brake Fade, Fuel Mass)
//   2. Exact Kinetic-Energy Lookahead Braking: a_req = min((v_i^2 - V^2)/(2*ds_i))
//   3. Exact Caliper-Torque + Pedal-Gamma Inverse + Bosch M5 Slip Regulation
//   4. Single-Envelope Friction-Ellipse Exit Throttle (<= 0.25 s apex-to-WOT)
//   5. 30/60 fps Invariant Exponential-Integrator 2-DOF + Stanley + alpha_peak(Fz)
//      Lateral Limit-Tracker with thin non-intrusive edge guard
//
// Strictly pure C++, POD state, 0 heap allocations per tick, 100% deterministic.
namespace TourAI
{
    // Real-time Physics 1.6 environment & mechanical state fed O(1) per tick from TourModeDrive/Race.
    struct FPhysics16LiveContext
    {
        FVector2D WindWorldMps = FVector2D::ZeroVector; // World 2D ambient wind vector (m/s)
        double AirDensityKgM3 = 1.225;                  // Live ISA altitude/temperature air density (kg/m^3)
        TourDamage::FState DamageState;                 // Exact Physics 1.6 collision damage POD state
        double BrakeFadeScale = 1.0;                    // Live min/mean pad+disc thermal fade [0.45..1.0]
        double LiveMassKg = 0.0;                        // 0 = use Car.Mass; >0 = live FuelStint.EffectiveMassKg
        double WheelSlipRatio[4] = { 0.0, 0.0, 0.0, 0.0 }; // Live FL, FR, RL, RR longitudinal slip ratios
        double SideAreaM2 = 2.10;                       // Vehicle side profile area for crosswind FF (m^2)
        double SideForceCoeff = 1.58;                   // Vehicle lateral aero side-force coefficient
        double CpBehindCgM = 0.075;                     // Aero center-of-pressure behind CG (m)
        bool bHasWheelSlip = false;
        bool bValid = false;
    };

    // Persistent per-car POD state for FTourAILimitTracker (0 heap allocations).
    struct FSimAtlasTrackerState
    {
        double FilteredSteerRad = 0.0;
        double FilteredAccelMps2 = 0.0;
        double PrevSpeedMps = 0.0;
        double PrevThrottle = 0.0;
        double PrevBrake = 0.0;
        double CurrentLateralOffsetM = 0.0;
        double CurrentTrackLatM = 0.0;
        double TotalDistanceM = 0.0;
        double SteadyBrakeTimeS = 0.0;
        double BrakeSlipTrim = 0.0;
        double FilteredLatAccelMps2 = 0.0;
        double FilteredYawRateRadS = 0.0;
        double OnlineGripTrim = 1.0; // Bounded [0.92..1.03] online model-vs-960Hz grip adaptation
        bool bInitialized = false;

        void Reset()
        {
            FilteredSteerRad = 0.0;
            FilteredAccelMps2 = 0.0;
            PrevSpeedMps = 0.0;
            PrevThrottle = 0.0;
            PrevBrake = 0.0;
            CurrentLateralOffsetM = 0.0;
            CurrentTrackLatM = 0.0;
            TotalDistanceM = 0.0;
            SteadyBrakeTimeS = 0.0;
            BrakeSlipTrim = 0.0;
            FilteredLatAccelMps2 = 0.0;
            FilteredYawRateRadS = 0.0;
            OnlineGripTrim = 1.0;
            bInitialized = false;
        }
    };

    struct FSimAtlasTrackerInput
    {
        double Dt = 1.0 / 60.0;
        int32 RoadEdge = 0;
        double CenterStationM = 0.0;
        double CenterLatM = 0.0;
        FVector2D PositionCm = FVector2D::ZeroVector;
        FVector2D Forward = FVector2D(1.0, 0.0);
        FVector2D VelocityMps = FVector2D::ZeroVector;
        FVector2D RoadTangent = FVector2D(1.0, 0.0);
        double YawRateRadS = 0.0;
        double MeasuredSlipRad = 0.0;
        double RearM = 1.45;
        double WheelbaseM = 2.65;
        double SteerLimitDeg = 14.0;
        double Confidence = 1.0;
        double TargetLateralOffsetM = 0.0;
        double LateralBlendRateMps = 2.5;
        double LocalWetMuRatio = 1.0;
        double LocalHydroScale = 1.0;
        double LocalWaterDragN = 0.0;
        double LocalSplitMuDelta = 0.0;
        double PerceivedWetness = 0.0;
        double ActiveGravelFrac = 0.0;
        double ActiveMaxTireDebris = 0.0;
        bool bShiftActive = false;

        const FTourAIMultiLaneAtlas* Atlas = nullptr;
        const TourDrive::FRoute* CenterLine = nullptr;
        const TourDrive::FVehicleEnvelope* Car = nullptr;
        const TourDrive::FAIDifficultyProfile* Profile = nullptr;
        const TourDrive::FRacecraftInput* Racecraft = nullptr;
        const FAITireThermalSnapshot* Thermal = nullptr;
        const FPhysics16LiveContext* Physics16 = nullptr;
        const TourWetness::FTrackWetnessFieldView* WetnessField = nullptr;
    };

    // 3-Tier Track-Limit Feedback Hierarchy (owner directive):
    //   0 = OnAsphalt       (all 4 wheels inside white line -> 0 feedback)
    //   1 = KerbRiding      (outer wheels on legal kerb -> weak corrective feedback)
    //   2 = PartialOffTrack (outer wheels beyond legal kerb -> clear negative feedback & barrier braking)
    //   3 = AllFourOffTrack (all 4 wheels outside white line -> very strong negative feedback / hard deterrence)
    enum class ESimAtlasTrackLimitTier : uint8
    {
        OnAsphalt = 0,
        KerbRiding = 1,
        PartialOffTrack = 2,
        AllFourOffTrack = 3
    };

    struct FSimAtlasTrackerOutput
    {
        float SteeringNorm = 0.0f;
        float Throttle = 0.0f;
        float Brake = 0.0f;
        double TargetSpeedKph = 0.0;
        double PlannedSpeedMps = 0.0;
        double GoalSpeedMps = 0.0;
        double LateralUtilRatio = 0.0;
        double TrailBrakeShare = 1.0;
        double RearSlipRad = 0.0;
        double FrontSlipRad = 0.0;
        double CountersteerRad = 0.0;
        double LateralOffsetM = 0.0;
        double CurvatureInvM = 0.0;
        double CrosswindSteerFfRad = 0.0;
        double DamageSteerFfRad = 0.0;
        double LiveCornerSpeedScale = 1.0;
        double RequiredTrackAccelMps2 = 0.0;
        double TrackLimitFeedback = 0.0;
        uint8 TrackLimitTier = 0;
        bool bTrailBraking = false;
    };

    class FTourAILimitTracker
    {
    public:
        // Exact analytical inverse of TourBrakeController::MapPedal(Raw, Deadzone, Exponent).
        static double InvertBrakePedalMap(double DesiredEffectivePedal, double Deadzone, double Exponent);

        // Compute load-dependent Pacejka MF6.2 peak front/rear slip angle alpha_peak(Fz) (rad).
        static double ComputeDynamicPeakSlipRad(double WheelLoadN, double NominalLoadN, bool bFront,
            double BasePeakSlipRad = -1.0);

        // 3-Tier Track-Limit Feedback Hierarchy evaluation (pure-math, O(1)):
        //   Tier 0 (OnAsphalt)       -> cost 0.0
        //   Tier 1 (KerbRiding)      -> weak penalty [0.4 .. 2.0]
        //   Tier 2 (PartialOffTrack) -> clear negative penalty [25.0 .. 120.0]
        //   Tier 3 (AllFourOffTrack) -> very strong hard deterrence [1000.0+]
        static ESimAtlasTrackLimitTier EvaluateTrackLimitTier(
            double AbsCenterLatM, double TrackHalfWidthM, double CarHalfWidthM, double LegalKerbAllowanceM);
        static double EvaluateTrackLimitCost(
            double AbsCenterLatM, double TrackHalfWidthM, double CarHalfWidthM, double LegalKerbAllowanceM);

        // Pure-SI O(1) evaluation of Physics 1.6 wind, air density, damage & fade scaling factors.
        struct FPhysics16Factors
        {
            double CornerSpeedScale = 1.0;
            double BrakeCapScale = 1.0;
            double AeroDragExtraN = 0.0;
            double RollingExtraN = 0.0;
            double EffectiveMassKg = 1300.0;
            double CrosswindSteerFfRad = 0.0;
            double DamageSteerFfRad = 0.0;
        };

        static FPhysics16Factors EvaluatePhysics16Factors(
            const TourDrive::FVehicleEnvelope& Car,
            const FPhysics16LiveContext& Phys16,
            const FVector2D& Forward,
            const FVector2D& VelocityMps);

        // Execute one deterministic tick (30/60/120 Hz invariant, 0 heap allocs).
        static FSimAtlasTrackerOutput Step(
            const FSimAtlasTrackerInput& In,
            FSimAtlasTrackerState& InOutState);
    };
}
