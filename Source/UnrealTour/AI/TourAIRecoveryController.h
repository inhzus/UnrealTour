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

    // Consolidated physical configuration for 3-stage AI track recovery (Item 355 RFC cleanup).
    struct FRecoveryConfig
    {
        // Trigger thresholds
        double OffTrackSlowSpeedMps;
        double OffTrackSlowDwellS;
        double OffTrackEdgePadM;
        double GravelTriggerFrac;
        double WrongHeadingAngleRad;
        double WrongHeadingSpeedMps;
        double WrongHeadingDwellS;
        double StallTriggerS;
        double OverturnedUpZ;
        // Phase 1: UnstickReverse
        double ReverseMinDistM;
        double ReverseMaxDistM;
        double ReverseAlignedHeadingRad;
        double ReverseMaxSpeedMps;
        double ReverseShiftSpeedCeilingMps;
        double ReversePhaseTimeoutS;
        double ReverseThrottleGt3;
        double ReverseThrottleEv;
        double ReverseStopSpeedMps;
        double ReverseSteerGain;
        double ReverseMinSteerAbs;
        double ReverseFallbackSteer;
        double ReverseTaperSpanMps;
        float ReverseStopBrake;
        float ReverseShiftBrake;
        float ReversePreShiftBrake;
        float ReverseHoldBrake;
        // Phase 2: SafeRejoin
        double RearTrafficScanWindowM;
        double RearTrafficMinTtcS;
        double RearTrafficOverlapRearM;
        double RearTrafficOverlapFrontM;
        double RearTrafficSameHalfPadM;
        double RearTrafficCarLenM;
        double RejoinMaxAngleRad;
        double RejoinEdgeInsetM;
        double RejoinMaxSpeedMps;
        double RejoinMinSpeedMps;
        double RejoinRefSpeedFrac;
        double RejoinGentleYieldS;
        double RejoinDoneHeadingRad;
        double RejoinLatToHeadingGain;
        double RejoinHeadingSteerGain;
        double RejoinThrottleBase;
        double RejoinThrottleErrGain;
        double RejoinThrottleMax;
        float RejoinWaitBrake;
        float RejoinOverspeedBrake;
        // Phase 3: SafeTeleportFallback
        double TeleportFallbackTimeoutS;
        double TeleportClearRearM;
        double TeleportClearFrontM;
        float TeleportHoldBrake;
    };

    inline constexpr FRecoveryConfig RecoveryCfg = {
        .OffTrackSlowSpeedMps        = 8.0,
        .OffTrackSlowDwellS          = 1.2,
        .OffTrackEdgePadM            = 0.50,
        .GravelTriggerFrac           = 0.25,
        .WrongHeadingAngleRad        = 85.0 * (UE_DOUBLE_PI / 180.0),
        .WrongHeadingSpeedMps        = 10.0,
        .WrongHeadingDwellS          = 0.35,
        .StallTriggerS               = 2.5,
        .OverturnedUpZ               = 0.55,
        .ReverseMinDistM             = 3.5,
        .ReverseMaxDistM             = 5.0,
        .ReverseAlignedHeadingRad    = 35.0 * (UE_DOUBLE_PI / 180.0),
        .ReverseMaxSpeedMps          = 4.5,
        .ReverseShiftSpeedCeilingMps = 2.4,
        .ReversePhaseTimeoutS        = 3.2,
        .ReverseThrottleGt3          = 0.42,
        .ReverseThrottleEv           = 0.28,
        .ReverseStopSpeedMps         = 1.2,
        .ReverseSteerGain            = 1.45,
        .ReverseMinSteerAbs          = 0.35,
        .ReverseFallbackSteer        = 0.85,
        .ReverseTaperSpanMps         = 1.5,
        .ReverseStopBrake            = 0.70f,
        .ReverseShiftBrake           = 0.35f,
        .ReversePreShiftBrake        = 0.75f,
        .ReverseHoldBrake            = 0.25f,
        .RearTrafficScanWindowM      = 160.0,
        .RearTrafficMinTtcS          = 3.5,
        .RearTrafficOverlapRearM     = 12.0,
        .RearTrafficOverlapFrontM    = 14.0,
        .RearTrafficSameHalfPadM     = 1.0,
        .RearTrafficCarLenM          = 4.6,
        .RejoinMaxAngleRad           = 18.0 * (UE_DOUBLE_PI / 180.0),
        .RejoinEdgeInsetM            = 0.85,
        .RejoinMaxSpeedMps           = 22.0,
        .RejoinMinSpeedMps           = 12.0,
        .RejoinRefSpeedFrac          = 0.75,
        .RejoinGentleYieldS          = 2.0,
        .RejoinDoneHeadingRad        = 22.0 * (UE_DOUBLE_PI / 180.0),
        .RejoinLatToHeadingGain      = 0.14,
        .RejoinHeadingSteerGain      = 1.85,
        .RejoinThrottleBase          = 0.32,
        .RejoinThrottleErrGain       = 0.04,
        .RejoinThrottleMax           = 0.62,
        .RejoinWaitBrake             = 0.65f,
        .RejoinOverspeedBrake        = 0.15f,
        .TeleportFallbackTimeoutS    = 6.5,
        .TeleportClearRearM          = 35.0,
        .TeleportClearFrontM         = 20.0,
        .TeleportHoldBrake           = 0.85f
    };

    struct FAIRecoveryInput
    {
        double Dt = 1.0 / 60.0;
        double SpeedMps = 0.0;
        double SignedForwardSpeedMps = 0.0; // Velocity dot CarForward (negative when reversing)
        double HeadingErrorRad = 0.0;       // Signed angle from TrackTangent to CarForward (+ = pointing right)
        double LateralM = 0.0;              // Signed track centerline lateral offset (+ = right)
        double TrackHalfWidthM = PhysConst.DefaultTrackHalfWidthM;
        double CarHalfWidthM = PhysConst.DefaultCarHalfWidthM;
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
