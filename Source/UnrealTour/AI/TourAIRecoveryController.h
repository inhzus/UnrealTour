#pragma once

#include "CoreMinimal.h"
#include "TourAIRacecraftTypes.h"

namespace TourAI
{
    // AI 4.3 Wave 1 (P0-02): 3-Stage Physics-Grounded AI Track Recovery State Machine.
    // Replaces the empty-shell bRecovering flag for both GT3 (ManualShift = -1 reverse gear)
    // and SU7 EV (negative-torque reverse), with rear-traffic TTC verification and safe
    // traffic-clear teleport fallback. Pure C++, zero heap allocations, deterministic.
    enum class EAIRecoveryPhase : uint8
    {
        None = 0,
        UnstickReverse = 1,       // Phase 1: full-lock reverse 3.5-5.0 m & counter-steer to |delta_psi| < 35 deg
        SafeRejoin = 2,           // Phase 2: scan rear 160 m TTC > 3.5 s, shallow < 18 deg edge merge + 2 s yield
        SafeTeleportFallback = 3  // Phase 3: flipped / wedged / > 6.5 s / below floor -> traffic-clear [-35, +20] m reset
    };

    namespace RecoveryCal
    {
        // [Physical] Trigger thresholds.
        inline constexpr double OffTrackSlowSpeedMps      = 8.0;    // m/s (~29 kph): off-track gravel/runoff slow trigger
        inline constexpr double OffTrackSlowDwellS        = 1.2;    // s: sustained dwell before entering recovery
        inline constexpr double OffTrackEdgePadM          = 0.50;   // m: clearance past white line qualifying off-track
        inline constexpr double GravelTriggerFrac         = 0.25;   // dimensionless: gravel patch fraction qualifying off-track
        inline constexpr double WrongHeadingAngleRad      = 85.0 * (UE_DOUBLE_PI / 180.0); // rad (85 deg)
        inline constexpr double WrongHeadingSpeedMps      = 10.0;   // m/s (~36 kph)
        inline constexpr double WrongHeadingDwellS        = 0.35;   // s: reject 1-tick spin transients
        inline constexpr double StallTriggerS             = 2.5;    // s: stalled trigger
        inline constexpr double OverturnedUpZ             = 0.55;   // cos(~56.6 deg): flipped chassis

        // [Physical] Phase 1: UnstickReverse parameters.
        inline constexpr double ReverseMinDistM           = 3.5;    // m: minimum reverse backing clearance from barrier
        inline constexpr double ReverseMaxDistM           = 5.0;    // m: maximum reverse backing distance
        inline constexpr double ReverseAlignedHeadingRad  = 35.0 * (UE_DOUBLE_PI / 180.0); // rad (35 deg)
        inline constexpr double ReverseMaxSpeedMps        = 4.5;    // m/s (~16 kph) controlled reverse speed
        inline constexpr double ReverseShiftSpeedCeilingMps = 2.4;  // m/s (< 2.5 m/s UltraDrive reverse engage limit)
        inline constexpr double ReversePhaseTimeoutS      = 3.2;    // s: max Phase 1 duration before advancing
        inline constexpr double ReverseThrottleGt3        = 0.42;   // dimensionless: GT3 steady reverse throttle
        inline constexpr double ReverseThrottleEv         = 0.28;   // dimensionless: SU7 EV smooth negative-torque throttle

        // [Physical] Phase 2: SafeRejoin parameters.
        inline constexpr double RearTrafficScanWindowM    = 160.0;  // m: rear traffic scan range
        inline constexpr double RearTrafficMinTtcS        = 3.5;    // s: minimum safe TTC before merging onto asphalt
        inline constexpr double RearTrafficOverlapFrontM  = 14.0;   // m: immediate front overlap exclusion
        inline constexpr double RearTrafficSameHalfPadM   = 1.0;    // m: opposite-half-width clearance tolerance
        inline constexpr double RejoinMaxAngleRad         = 18.0 * (UE_DOUBLE_PI / 180.0); // rad (18 deg shallow merge)
        inline constexpr double RejoinEdgeInsetM          = 0.85;   // m: target same-side edge inset inside white line
        inline constexpr double RejoinMaxSpeedMps         = 22.0;   // m/s (~79 kph) rejoin merge speed ceiling
        inline constexpr double RejoinRefSpeedFrac        = 0.75;   // dimensionless: gentle yield until 75% ref speed
        inline constexpr double RejoinGentleYieldS        = 2.0;    // s: post-merge gentle yield duration
        inline constexpr double RejoinDoneHeadingRad      = 22.0 * (UE_DOUBLE_PI / 180.0); // rad

        // [Physical] Phase 3: SafeTeleportFallback parameters.
        inline constexpr double TeleportFallbackTimeoutS  = 6.5;    // s: total recovery duration triggering fallback
        inline constexpr double TeleportClearRearM        = 35.0;   // m: rear traffic-clear safety window
        inline constexpr double TeleportClearFrontM       = 20.0;   // m: front traffic-clear safety window
    }

    struct FAIRecoveryInput
    {
        double Dt = 1.0 / 60.0;
        double SpeedMps = 0.0;
        double SignedForwardSpeedMps = 0.0; // Velocity dot CarForward (negative when reversing)
        double HeadingErrorRad = 0.0;       // Signed angle from TrackTangent to CarForward (+ = pointing right)
        double LateralM = 0.0;              // Signed track centerline lateral offset (+ = right)
        double TrackHalfWidthM = 7.2;
        double CarHalfWidthM = 1.0;
        double GravelFraction = 0.0;
        double PositionZCm = 50.0;
        double FallOutFloorZCm = -1500.0;
        double ActorUpZ = 1.0;
        double StalledSeconds = 0.0;
        double RefSpeedMps = 40.0;
        double StationM = 0.0;
        double TrackLengthM = 5800.0;
        int32 CurrentGear = 1;
        int32 EgoCarIndex = 0;
        bool bIsGT3 = true;
        bool bStartHold = false;
        const FCarKinematicInput* AllCars = nullptr;
        int32 NumCars = 0;
    };

    struct FAIRecoveryState
    {
        EAIRecoveryPhase Phase = EAIRecoveryPhase::None;
        double PhaseTimerS = 0.0;
        double TotalRecoveryS = 0.0;
        double OffTrackLowSpeedDwellS = 0.0;
        double WrongHeadingDwellS = 0.0;
        double ReverseDistM = 0.0;
        double RejoinGentleTimerS = 0.0;
        int32 RejoinSideSign = 1;
        bool bWaitingForTraffic = false;
        bool bHasReversedEnough = false;
        int32 RecoveriesCompleted = 0;
        int32 TeleportsExecuted = 0;

        void Reset()
        {
            Phase = EAIRecoveryPhase::None;
            PhaseTimerS = 0.0;
            TotalRecoveryS = 0.0;
            OffTrackLowSpeedDwellS = 0.0;
            WrongHeadingDwellS = 0.0;
            ReverseDistM = 0.0;
            RejoinGentleTimerS = 0.0;
            RejoinSideSign = 1;
            bWaitingForTraffic = false;
            bHasReversedEnough = false;
        }
    };

    struct FAIRecoveryOutput
    {
        EAIRecoveryPhase Phase = EAIRecoveryPhase::None;
        bool bOverrideControls = false;
        bool bRecovering = false;
        bool bReleaseGravelSteerClamp = false;
        bool bGentleRejoinYield = false;
        bool bWaitingForTraffic = false;
        bool bRequestSafeTeleport = false;
        float SteerNorm = 0.0f;
        float Throttle = 0.0f;
        float Brake = 0.0f;
        int32 ShiftRequest = 0; // -1 engage reverse, +1 return to 1st/Drive
        double MinRearTrafficTtcS = 99.0;
        double RejoinTargetLatM = 0.0;
        double RejoinSpeedCapMps = 0.0;
    };

    class FTourAIRecoveryController
    {
    public:
        // Evaluate minimum rear traffic TTC (s) on the target rejoin half-width within 160 m.
        // Returns 99.0 when no approaching traffic threatens the rejoin edge.
        static double ComputeMinRearTrafficTtcS(
            double StationM,
            double EgoSpeedMps,
            int32 RejoinSideSign,
            double TrackLengthM,
            const FCarKinematicInput* AllCars,
            int32 NumCars,
            int32 EgoCarIndex);

        // Returns true ONLY when no other car occupies [-35 m, +20 m] around StationM.
        static bool IsTeleportWindowClear(
            double StationM,
            double TrackLengthM,
            const FCarKinematicInput* AllCars,
            int32 NumCars,
            int32 EgoCarIndex);

        // Advance the 3-stage TrackRecovery state machine by one tick (pure C++, zero heap).
        static FAIRecoveryOutput Step(const FAIRecoveryInput& In, FAIRecoveryState& State);
    };
}
