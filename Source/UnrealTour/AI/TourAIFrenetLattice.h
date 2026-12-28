#pragma once

#include "CoreMinimal.h"
#include "Containers/StaticArray.h"
#include "TourAIRacecraftTypes.h"
#include "TourAIDriverProfile.h"
#include "TourAISpatialField.h"
#include "TourAITacticalPlanner.h"

namespace TourAI
{
    // Fixed zero-heap capacities for the AI 4.0 Wave 2 Unified C^2 Frenet Lattice & Hard CBF Filter.
    inline constexpr int32 MaxLatticeCandidates = 9;
    inline constexpr int32 LatticeHorizonNodes = 8;

    // 9 canonical Frenet lateral trajectory candidates evaluated in a single track-centerline frame.
    enum class ELatticeCandidateId : uint8
    {
        NominalRacingLine = 0,     // C0: DNA V/Base/U optimal racing line
        InsideAttack = 1,          // C1: Inside overtake / late-pull / dive / dummy feint
        OutsideSweep = 2,          // C2: Outside momentum sweep / linked-corner handover
        LeftZipperOrTwoWide = 3,   // C3: Left 2-wide parallel corridor / Lap 1 left zipper column
        RightZipperOrTwoWide = 4,  // C4: Right 2-wide parallel corridor / Lap 1 right zipper column
        DefensiveCover = 5,        // C5: FIA-legal proactive inside / mid-track / mirror / exit defense
        CleanAirWakeEscape = 6,    // C6: Clean-air wake escape in high-speed aero sweepers
        SwitchbackCutback = 7,     // C7: Over-under switchback wide entry -> inside apex cutback
        HoldCurrentCorridor = 8,   // C8: Zero-jerk current-corridor anchor (always FIA-safe fallback)
        Count = 9
    };

    // Named dimensionless / physical constants for Layer 3 Frenet Lattice & Hard CBF (RFC Section 2.3 & 2.4.1).
    // Strictly <= 6 top-level dimensionless cost weights; zero per-circuit or per-car branches.
    namespace FrenetLatticeCal
    {
        // [Dimensionless] 6 top-level normalized physical cost functional weights J(T) (Item 328 Wave 3).
        // Raised WeightTimeProgress = 2.40 so an unobstructed faster car on C1/C2 decisively beats
        // sitting passively behind a slower/braking car on C0!
        inline constexpr double WeightTimeProgress = 2.40;
        inline constexpr double WeightSmoothness   = 0.14;
        inline constexpr double WeightEdgeMargin   = 0.36;
        inline constexpr double WeightCarClearance = 1.65;
        inline constexpr double WeightIntentDNA    = 0.85;
        inline constexpr double WeightHysteresis   = 0.10;

        // [Physical] Wave 3 hard feasibility constraints & unified cost-functional SI constants (Item 328):
        // 1.50 s curved-road transition feasibility window (replaces legacy 3.50 s / ~220 m rollout).
        inline constexpr double CandidateFeasibilityHorizonS  = 1.50; // s
        inline constexpr double CandidateMinDoorClearanceM    = 0.45; // m: immediate non-target clearance over 1.50 s
        inline constexpr double CandidateMinNonTargetTtcS     = 1.15; // s: immediate non-target TTC floor over 1.50 s
        inline constexpr double CandidateRearQuarterGuardM    = 4.50; // m: immediate blind-spot lane-change guard
        inline constexpr double ThreeWideNarrowCornerPadM     = 2.40; // m: min road width 3*W_car + 2.4 m for 3-wide
        inline constexpr double Lap1DoorClearanceMarginM      = 0.85; // m: Lap 1 speed-proportional door margin
        // Traffic-blocked time-progress J_time(T) parameters.
        inline constexpr double TrafficBlockLookaheadM        = 32.0; // m: straight-line inline blockage distance
        inline constexpr double TrafficBlockCornerLookM       = 18.0; // m: corner inline blockage distance (avoids false Becketts/Esses trigger)
        inline constexpr double TrafficBlockLatPadM           = 0.65; // m: inline blockage width CombW + 0.65 m
        inline constexpr double TrafficBlockSpeedThreshMps    = 0.15; // m/s: single-spec V_free_tow blocking detection threshold (Item 351 Wave 2)
        inline constexpr double SlipstreamFreeSpeedMaxGainMps = 3.20; // m/s: unobstructed slipstream tow gain DeltaV_tow
        inline constexpr double OutBrakeTimeGainBaseS         = 0.16; // s: nominal braking-zone out-braking gain DeltaT_brake
        inline constexpr double OutBrakeTimeGainMaxS          = 0.26; // s: pull-out-window out-braking gain when gap <= 14 m (Item 351 Wave 2)
        inline constexpr double OutBrakePullOutMaxGapM        = 14.0; // m: close gap engaging elevated pull-out out-braking gain
        inline constexpr double OutBrakePullOutBaseAdv        = 0.35; // dimensionless: base late-braking advantage inside pull-out window
        inline constexpr double OutBrakeRealZoneMaxApexMps    = 40.0; // m/s (~144 kph): genuine braking-zone apex ceiling (excludes flat sweepers)
        inline constexpr double OutBrakeRealZoneMinEnergyJ    = 350.0;// J/kg: minimum corner braking energy qualifying for elevated out-brake gain
        inline constexpr double HighGCornerEntryMinSpeedMps   = 36.0; // m/s (~130 kph): speed floor for high-G aero corner entry guard
        inline constexpr double HighGCornerEntryCurvInvM      = 0.0038;// 1/m (R < 263 m): immediate near-curvature entry guard
        inline constexpr double HighGCornerEntryDistM         = 30.0; // m: generic high-G entry proximity guard
        inline constexpr double HighGAeroSweeperDistM         = 95.0; // m (~1.5 s at 225 kph): prevents suicidal 225 kph pull-outs into Degner 1 / Eau Rouge
        inline constexpr double HighGAeroSweeperMinApexMps    = 36.0; // m/s (~130 kph): excludes true heavy braking zones (< 130 kph)
        inline constexpr double HighGCornerEntryLatG          = 1.25; // g: high-aero lateral load threshold
        inline constexpr double HairpinSoftPenLap1            = 0.95; // dimensionless: Lap 1 hairpin survival caution cost
        inline constexpr double HairpinSoftPenPostLap1        = 0.12; // dimensionless: L2+ hairpin overtake soft penalty (Item 351 Wave 2)
        inline constexpr double TwoWideExitReleaseMaxCurvInvM = 0.0120;// 1/m (R > 83 m): unwind past tight hairpin apex before 32 m/s^2 cap release
        inline constexpr double AttackEvalMaxGapM             = 24.0; // m: tactical proximity range evaluating C1/C2/C7
        inline constexpr double MidCornerInitCurvOnsetInvM    = 0.0038; // m^-1: onset of continuous mid-corner off-line initiation cost
        inline constexpr double MidCornerInitCurvFullInvM     = 0.0080; // m^-1: full mid-corner off-line initiation cost
        inline constexpr double MidCornerInitCostWeight       = 1.45; // dimensionless: continuous J_tactical cost preventing mid-corner washouts
        inline constexpr double MidCornerMidCurvCostWeight    = 0.70; // dimensionless: secondary curvature cost in tight linked esses
        inline constexpr double LowPassZoneCostWeight         = 0.80; // dimensionless: continuous cost discouraging attacks in non-passing esses
        inline constexpr double CornerPassEdgeExtraInsetM     = 1.15; // m: smooth extra corner edge inset keeping off-line passes inside white line
        inline constexpr double AttackCommitMaxInitCurvInvM   = 0.0050; // m^-1: max curvature to latch a fresh 2.2 s attack commitment
        inline constexpr double SweeperTwoWideYieldDropMps    = 3.50; // m/s: clean single-file slot-in drop before high-speed aero sweepers (Eau Rouge)
        // Smooth straight-line slingshot tow-stay tactical term J_tactical(T) (Item 351 AI 4.2 Wave 2):
        // Holds wake core down to 5.2 m on long straights, then smoothly ramps C0TowStayBonus to 0.0 over
        // 15 m once entering DistToBrakeM <= PullOutDistBeforeBrakeM + 35 m OR (gap <= 5.5 m && Closing >= 1.2 m/s).
        inline constexpr double TowStayWindowLeadM            = 35.0; // m: DistToBrakeM <= D_pullout + 35 m starts 15 m pull-out ramp
        inline constexpr double TowStayWindowRampM            = 15.0; // m: smooth 15 m ramp distance fading tow-stay to 0
        inline constexpr double TowStayMinGapM                = 5.2;  // m: hold tow core down to 5.2 m before slingshot
        inline constexpr double TowStayGapRampM               = 2.0;  // m: smooth gap fade band around TowStayMinGapM
        inline constexpr double TowStayFastCloseGapM          = 5.5;  // m: close-range slingshot release gap trigger
        inline constexpr double TowStayFastCloseMps           = 1.2;  // m/s: closing speed releasing tow-stay at <= 5.5 m
        inline constexpr double TowStayFastCloseFadeMps       = 0.6;  // m/s: smooth ramp width on close slingshot release
        inline constexpr double TowStayHugeClosingStartMps    = 1.35; // m/s: strong closing speed starting smooth wake pull-out before inline follower drags
        inline constexpr double TowStayHugeClosingEndMps      = 2.05; // m/s: strong closing speed (+7.4 kph) fully releasing tow-stay for pass completion
        inline constexpr double TowStayBonusWeight            = 0.62; // dimensionless: -0.62 * DraftFactor on C0 while holding tow
        inline constexpr double TowStayAttackSuppressScale    = 0.85; // dimensionless: suppresses premature C1/C2 pull-out utility while holding tow
        inline constexpr double TowStayPullOutWakeLossFrac    = 0.75; // dimensionless: wake-speed loss when stepping out of tow 400 m early
        // Stateful attack commitment hysteresis (Item 328 Wave 3 + Item 351 AI 4.2 Wave 2 later commitment).
        inline constexpr double AttackCommitDurationS         = 2.20; // s: explicit commitment latch duration
        inline constexpr double AttackCommitMinLatOffsetM     = 1.50; // m: |n_ego - n_lead| >= 1.5 m to latch
        inline constexpr double AttackCommitMaxGapM           = 22.0; // m: gap <= 22 m to latch
        inline constexpr double AttackCommitCostBonus         = -0.65;// dimensionless: strong J_commit on committed side
        inline constexpr double AttackHoldOverlapGapM         = 1.20; // m: overlap threshold at DistToApexM <= 25 m
        inline constexpr double AttackHoldTurnInDistM         = 25.0; // m: apex turn-in distance for SBS hold
        inline constexpr double AttackGracefulAbortDistM      = 18.0; // m: later turn-in commitment distance before graceful yield
        inline constexpr double AttackGracefulAbortGapM       = 3.40; // m: gap ceiling allowing clean late dive alongside before yield
        // Faster 2-wide exit acceleration release (Item 351 AI 4.2 Wave 2).
        inline constexpr double TwoWideExitReleaseDistM       = 25.0; // m: DistToExitM threshold releasing 2-wide off-line cap at 32 m/s^2
        inline constexpr double TwoWideExitStraightCurvInvM   = 0.0035; // 1/m: post-exit straight curvature sustaining fast 32 m/s^2 release
        // FIA Rule 3 true turn-in anti-dive-bomb parameters (Item 328 Wave 3).
        inline constexpr double FiaRule3TurnInApexDistM       = 22.0; // m: true turn-in distance to apex
        inline constexpr double FiaRule3TurnInCurvInvM        = 0.0085;// m^-1: fallback curvature turn-in threshold
        inline constexpr double FiaRule3NoOverlapGapM         = 2.20; // m: genuine no-overlap lunge gap
        inline constexpr double FiaRule3FarBehindGapM         = 4.20; // m: >1 car-length lunge gap even off-line
        inline constexpr double FiaRule3InlineLatPadM         = 0.20; // m: |n_ego - n_lead| < CombW + 0.2 m
        // Smooth inside-apex defense blending (C5) & side-by-side speed preservation (Item 328 Wave 3).
        inline constexpr double DefenseApexBlendStartDistM    = 32.0; // m: DistToApex where C5 blends to inside apex
        inline constexpr double DefenseApexReleaseExitDistM   = 8.0;  // m: DistToExit where C5 unwinds to exit kerb
        inline constexpr double DefenseApexBlendRateMps       = 1.60; // m/s: smooth inside-apex arc blend rate
        inline constexpr double DefenseInsideApexOffsetM      = 2.15; // m: nominal inside-apex offset from plan
        // [Physical] Inside-defense geometric exit cost & genuine C7 Over-Under switchback (Item 352 AI 4.2 Wave 3):
        // Gates physical inside-defense radius tightening past standing start (>= 260 m) and gives C7 a
        // decisive late-apex Over-Under utility bonus + post-apex exit traction speed advantage when lead defends inside!
        inline constexpr double DefenseInsideCostMinProgressM = 260.0; // m: post-standing-start progress floor
        inline constexpr double SwitchbackDefendMaxGapM       = 15.0;  // m: close gap unlocking Over-Under utility bonus
        inline constexpr double SwitchbackDefendMaxEntryDistM = 115.0; // m: corner-entry distance unlocking Over-Under bonus
        inline constexpr double SwitchbackDefendBonus         = 0.95;  // dimensionless: Over-Under utility bonus vs inside defender
        inline constexpr double SwitchbackExitPhaseDistM      = 20.0;  // m: apex distance starting inside cutback phase
        inline constexpr double SwitchbackExitSpeedGainMps    = 1.60;  // m/s (~5.8 kph): squared-off late-apex exit traction gain in J_time(T)
        inline constexpr double SwitchbackExitGainStartTimeS  = 1.00;  // s: horizon node time onset for post-apex switchback exit traction gain
        inline constexpr double TwoWideCleanDoorPadM          = 0.45; // m: AbsDnSide >= SideCombW + 0.45 m clean 2-wide
        inline constexpr double SqueezeYieldMinSpeedFrac      = 0.82; // dimensionless: min 2-wide squeeze speed floor
        inline constexpr double SqueezeYieldMaxDropMps        = 1.50; // m/s: max 2-wide squeeze speed drop
        inline constexpr double SqueezeDoorContactPadM        = 0.15; // m: imminent door-rub clearance threshold
        inline constexpr double SqueezeDoorContactDropMps     = 2.40; // m/s: separation yield drop on imminent door rub
        inline constexpr double SafeRejoinRearGapM            = 6.50; // m: rear-gap window holding lane after pass completion
        inline constexpr double SideBySideHairpinExtraClearM  = 0.62; // m: swept-body clearance for 2-wide hairpins (|K| > 0.012)
        inline constexpr double SideBySideCornerExtraClearM   = 0.28; // m: swept-body clearance for 2-wide corners (|K| > 0.0055)
        // [Physical] 2-wide lateral closing-velocity stopping-distance door buffer (Item 329 Wave 4C):
        // Prevents corner-exit side-swipes (Rivage, Suzuka Esses, Luffield) when racing line swings rapidly across
        // an overlapped rival, while adding strictly 0.000 m when cars run cleanly parallel (SideClosingLatMps == 0).
        inline constexpr double SideBySideLatDecelMps2        = 7.0;  // m/s^2: lateral arrest authority for door stopping buffer
        inline constexpr double SideBySideClosingTimeS        = 0.22; // s: preview horizon for lateral closing velocity
        inline constexpr double SideBySideMaxClosingPadM      = 1.60; // m: cap on dynamic lateral closing door buffer
        inline constexpr double CornerSideSwipeMinCurvInvM    = 0.0045;// 1/m: corner curvature onset for closing-velocity door buffer
        inline constexpr double CornerSideSwipeMaxCurvInvM    = 0.0190;// 1/m: exclude tight hairpins (Village/La Source > 0.020, already covered by SideBySideHairpinExtraClearM)
        inline constexpr double CornerSideSwipeMinSpeedMps    = 22.0;  // m/s (~79 kph): speed floor for momentum-driven corner-exit side-swipes
        inline constexpr double CornerSideSwipeMinProgressM   = 450.0; // m: post-T1 launch progress engaging closing-velocity door buffer
        // [Physical] Universal post-launch straight & corner-exit 2-wide convergence door buffer (Item 350 AI 4.2 Wave 1):
        // Unbinds predictive LatStopPadM from MaxCornerKNow >= 0.0045 to all post-launch overlapped convergence
        // (TotalProgressM >= 260 m && SideClosingLatMps > 0.45 m/s, e.g. Spa L3 La Source exit), while staying
        // strictly 0.000 m when running parallel (preserving StandingStartAI 0/0/0).
        inline constexpr double SideBySideConvergenceMinProgressM  = 260.0; // m: post-standing-start-grid progress floor
        inline constexpr double SideBySideConvergenceMinClosingMps = 0.45;  // m/s: lateral closing deadband (0.000 m when parallel)
        // [Physical] Lap 1 tight-hairpin 2-wide/3-wide exit asphalt margin (Spa La Source <= 90 kph apex; Item 329 Wave 4C).
        inline constexpr double Lap1HairpinOuterInsetM        = 0.90; // m: exit asphalt inset inside white line
        inline constexpr double Lap1TightHairpinMaxApexMps    = 25.0; // m/s (~90 kph): excludes fast sweeping Lap 1 T1s (Suzuka T1)
        inline constexpr double Lap1HairpinExitMinProgressM   = 180.0;// m: past standing-start launch grid before applying exit inset
        inline constexpr double Lap1HairpinExitMaxProgressM   = 450.0;// m: Lap 1 post-apex exit coverage through La Source exit
        inline constexpr double Lap1HairpinExitMaxSpeedMps    = 32.0; // m/s (~115 kph): tight hairpin exit speed cap
        inline constexpr double Lap1HairpinExitMinCurvInvM    = 0.014;// 1/m: true tight-hairpin curvature (excludes Abbey 0.004 / Suzuka T1 0.006)
        // [Physical] All-lap tight-hairpin 2-wide/3-wide safe outer inset (Item 350 AI 4.2 Wave 1):
        // Extends outer white-line protection past Lap 1 < 450 m to all laps on Village, Loop, Suzuka Hairpin,
        // and Lap 2+ Rivage (|K| >= 0.0135 || MinApex <= 25.0 m/s), keeping standing-start grid < 180 m untouched.
        inline constexpr double HairpinOuterInsetM            = 0.78;   // m: all-lap tight-hairpin outer asphalt inset
        inline constexpr double TightHairpinInsetMinCurvInvM  = 0.0135; // 1/m (R <= 74 m): tight-hairpin curvature onset
        inline constexpr double TightHairpinInsetMaxApexMps   = 25.0;   // m/s (~90 kph): tight-hairpin apex speed ceiling
        inline constexpr double TightHairpinInsetMaxDistM     = 110.0;  // m: entry-to-exit lookahead window for tight hairpin
        // [Physical] Inside-apex white-line CBF gentle nudge bounds (Item 329 Wave 4C):
        // On the inside apex of a corner (CurCenterLatM * LocalSignedCurvInvM > 0), never yank +2.85 m outward,
        // kill 100% corner curvature feedforward, or slam -16 m/s^2 brakes (which launches cars off the outside of Maggotts!).
        inline constexpr double InsideCornerCbfMinCurvInvM         = 0.0020; // 1/m: corner curvature threshold
        inline constexpr double InsideCornerCbfMaxPullM            = 0.55;   // m: gentle outward kerb-clearance nudge (while on asphalt/kerb)
        inline constexpr double InsideCornerCbfMaxFfFade           = 0.25;   // dimensionless: preserve >= 75% corner curvature FF on asphalt/kerb
        inline constexpr double InsideCornerCbfPastAsphaltTrimStartM = 0.45; // m: only trim throttle if deeply past inside edge
        // [Physical] Progressive return-to-asphalt escalation when cutting deeply past inside kerb (Item 350 AI 4.2 Wave 1):
        // Strictly 0.0 across the full 0..0.85 m legal inside apex kerb (zero false outward yanks on Maggotts,
        // Degner 2, The Loop, Stavelot), escalating smoothly across [0.85 m, 1.45 m] past the inside white line!
        inline constexpr double InsideCornerCbfEscalateStartM      = 0.72;   // m past inside white line (past kerb) starting escalation (Item 352 Pass 3)
        inline constexpr double InsideCornerCbfEscalateFullM       = 1.18;   // m past inside white line reaching full return pull
        inline constexpr double InsideCornerCbfEscalateMaxPullM    = 1.65;   // m: max return-to-asphalt pull on deep inside cuts
        inline constexpr double InsideCornerCbfEscalateMaxFfFade   = 0.55;   // dimensionless: max FF fade on deep inside cuts

        // [Physical] m/s^3 reference lateral jerk normalization for dimensionless C^2 smoothness cost
        // (calibrated to crisp 3.0 m / 1.55 s GT3 quintic lane change RMS jerk ~20 m/s^3).
        inline constexpr double RefLateralJerkMps3 = 28.0;

        // [Derived] s: horizon evaluation times matching FSpatialField corridor slices (0.25..3.0 s).
        inline constexpr double HorizonTimesS[LatticeHorizonNodes] = {
            0.25, 0.50, 0.75, 1.00, 1.50, 2.00, 2.50, 3.00
        };

        // [Dimensionless] CBF forward-invariance decay rates gamma (s^-1).
        inline constexpr double CbfTrackGammaPerS = 4.2;
        inline constexpr double CbfCarGammaPerS   = 3.4;

        // [Physical] m: mandatory FIA door clearance margin and kerb-lip inward asphalt buffer.
        inline constexpr double FiaMandatoryDoorMarginM    = 0.65;
        // [Physical] m: strict door clearance width (W_eff = CombW + 0.35 m) for longitudinal CBF
        // when committed to an open parallel passing corridor (Item 327 Wave 2).
        inline constexpr double CbfParallelPassDoorMarginM = 0.35;
        inline constexpr double KerbLipCbfMarginM          = 0.23;
        inline constexpr double FreeAirWhiteLineMarginM    = 0.04;

        // [Physical] Vehicle-specific CBF braking & lateral ceiling bounds (Item 327 Wave 2):
        // PeakBrakeDecelMps2 derived from Car.BrakeCapacityN(V)/Car.Mass * 0.94 (~19.2-20.4 m/s^2 GT3).
        inline constexpr double CbfBrakeCapacitySafetyScale = 0.94;  // dimensionless usable brake margin
        inline constexpr double CbfBrakeDecelMinMps2        = 11.0;  // m/s^2 lower safety clamp
        inline constexpr double CbfBrakeDecelMaxMps2        = 20.5;  // m/s^2 upper GT3 aero-brake clamp
        inline constexpr double CbfFallbackBrakeDecelMps2   = 15.0;  // m/s^2 legacy synthetic fallback when preview lacks envelope
        inline constexpr double CbfLatAccelMinMps2          = 10.0;  // m/s^2 lower lateral capacity clamp
        inline constexpr double CbfLatAccelMaxMps2          = 24.0;  // m/s^2 upper GT3 aero-cornering clamp
        inline constexpr double CbfFallbackLatAccelMps2     = 16.0;  // m/s^2 legacy synthetic fallback when preview lacks envelope

        // [FIA Rule 1] Corner-safe straight-line braking zone bounds (Wave 1 Item 326):
        // Restricts moving-under-braking enforcement strictly to straight-line braking zones
        // BEFORE corner turn-in so normal apex turn-in is never frozen mid-corner.
        // [Physical] m^-1: maximum road curvature for straight-line braking zone (R > 238 m).
        inline constexpr double FiaRule1MaxStraightCurvInvM      = 0.0042;
        // [Physical] m: minimum distance ahead of corner entry before turn-in begins.
        inline constexpr double FiaRule1MinDistToEntryM          = 14.0;
        // [Physical] m/s^2: straight-line braking deceleration threshold for reactive move guard.
        inline constexpr double FiaRule1HardBrakeAccelMps2       = -2.5;
        // [Physical] m/s^2: braking deceleration threshold for active defensive plays before turn-in.
        inline constexpr double FiaRule1DefendBrakeAccelMps2     = -1.2;
        // [Physical] m: rear challenger proximity window for FIA Rule 1.
        inline constexpr double FiaRule1RearRivalMaxGapM         = 22.0;
        // [Physical] m: lateral tolerance within which holding an established line is strictly straight.
        inline constexpr double FiaRule1StraightHoldTolM         = 0.05;
        // [Physical] m/s: blend rate threshold at or below which a hold command is strictly straight (no lateral slew).
        inline constexpr double FiaRule1StraightHoldBlendRateMps = 1.e-3;
        // [Physical] m: minimum lateral shift toward a rear rival to count as a blocking move.
        inline constexpr double FiaRule1MinMoveTowardRivalM  = 0.15;
        // [Physical] m: minimum off-line deviation from planned racing line for reactive move-away guard.
        inline constexpr double FiaRule1MinOffLineOffsetM    = 0.35;
        // [Physical] m: minimum outward increase in |lat - PlannedLineLat| confirming movement away from racing line.
        inline constexpr double FiaRule1MoveAwayFromPlanTolM = 0.10;

        // [Physical] m: unified track-centerline frame entry/exit proximity hysteresis (Item 329 Wave 4).
        inline constexpr double UnifiedCenterlineRangeM     = 35.0;
        inline constexpr double UnifiedCenterlineExitRangeM = 45.0;

        // [Physical] P1-06 Human Car 0 wheel-to-wheel door cushion & early turn-in graceful abort.
        inline constexpr double HumanDoorSafetyCushionM     = 0.25; // m: extra lateral door safety cushion vs human
        inline constexpr double HumanTurnInLatVelThreshMps  = 0.60; // m/s: LateralVelMps * InsideSign turn-in onset
        inline constexpr double HumanTurnInEarlyAbortDistM  = 6.00; // m: earlier GracefulAbort trigger vs turning-in human

        // [Tuned] P1-05 EAIDifficulty racecraft scaling (100% neutral 1.0 / 0.0 on High tier).
        inline constexpr double MediumAttackUtilityScale        = 0.78;
        inline constexpr double LowAttackUtilityScale           = 0.55;
        inline constexpr double MediumAttackCostPenalty         = 0.18;
        inline constexpr double LowAttackCostPenalty            = 0.42;
        inline constexpr double MediumDefenseAssertivenessScale = 0.72;
        inline constexpr double LowDefenseAssertivenessScale    = 0.45;
    }

    // FQuinticLateralPoly is declared in TourAIRacecraftTypes.h (shared POD) and implemented in TourAIFrenetLattice.cpp.

    // Single evaluated candidate trajectory inside the 9-candidate Frenet lattice (strictly POD).
    struct FLatticeCandidate
    {
        ELatticeCandidateId Id = ELatticeCandidateId::NominalRacingLine;
        EManeuverType Maneuver = EManeuverType::Clear;
        ELaneSlot LaneSlot = ELaneSlot::None;
        FQuinticLateralPoly Poly;

        double TargetTrackLatM = 0.0;
        double BlendRateMps = 2.0;
        double HorizonTimeS = 3.0;
        double PredictedExitSpeedMps = 50.0;
        double MinCarClearanceM = 99.0;
        double MinTtcS = 99.0;
        double WorstEdgeMarginM = 99.0;

        double CostTime = 0.0;
        double CostSmooth = 0.0;
        double CostEdge = 0.0;
        double CostCar = 0.0;
        double CostIntent = 0.0;
        double CostHysteresis = 0.0;
        double TotalCost = 1.e9;

        int32 PassSign = 0;
        int32 PrimaryOpponentIndex = INDEX_NONE;
        double DefendShiftAppliedM = 0.0;
        uint8 FiaBlockFlags = 0;
        bool bUseCenterlineLat = true;
        bool bCutbackSetupCap = false;
        bool bMasked = false;
        bool bValid = false;
    };

    // Persistent zero-heap lattice continuity memory (embedded inside FManeuverMemory / FRacecraftMemory).
    struct FLatticeMemory
    {
        ELatticeCandidateId LastWinner = ELatticeCandidateId::NominalRacingLine;
        double LastLatCurvInvM = 0.0;
        double SideBySideDurationS = 0.0;
        int32 SideBySideRivalIndex = INDEX_NONE;
        double DeadlockYieldTimerS = 0.0;
        int32 DeadlockYieldRivalIndex = INDEX_NONE;
    };

    // Input bundle for unified 9-candidate C^2 Frenet lattice evaluation (pure POD, zero heap).
    struct FLatticeEvalInput
    {
        FCarKinematicInput Ego;
        const FCarKinematicInput* AllCars = nullptr;
        int32 NumCars = 0;
        double TrackLengthM = 0.0;
        double SafeHalfWidthM = 4.15;
        double RawHalfWidthM = 7.2;
        double PlannedLineLatM = 0.0;
        double UpcomingSignedCurvInvM = 0.0;
        double NearCurvAbs = 0.0;
        double MidCurvAbs = 0.0;
        double GridLateralOffsetM = 0.0;
        double RaceElapsedS = 0.0;
        double TotalProgressM = 0.0;
        int32 LapCount = 0;
        double Dt = 1.0 / 60.0;
        bool bHasTrackSamples = false;

        double FollowingGapTimeS = 0.55;
        double MinFollowGapM = 7.5;
        double OvertakeCommitThresholdMps = 0.90;
        double InsideDiveBias = 0.0;
        double DefenseAssertiveness = 0.55;
        double SideBySideClearanceM = 1.05;

        FDriverDNA DriverDNA;
        const FSpatialField* SpatialField = nullptr;
        const FTacticalHorizonPlan* Horizon = nullptr;
        const FTrackPreviewView* TrackPreview = nullptr;

        // Tactical hysteresis state from FManeuverMemory (passed by value / POD).
        int32 PrevChosenPassSign = 0;
        int32 PrevTargetCarIndex = INDEX_NONE;
        double PrevHoldTimerS = 0.0;
        double PrevAttackCommitTimerS = 0.0;
        int32 PrevCommittedPassSign = 0;
        int32 PrevCommittedTargetId = INDEX_NONE;
        double PrevDefendHoldTimerS = 0.0;
        double PrevDefendShiftM = 0.0;
        double PrevLastDesiredOffsetM = 0.0;
        int32 DefendMovesUsedThisStraight = 0;
        EManeuverType PrevActiveManeuver = EManeuverType::Clear;
        double PrevDummyFeintTimerS = 0.0;
        int32 PrevDummyFeintSign = 0;
        int32 PrevDummyFeintTargetCar = INDEX_NONE;
        int32 DummyFeintsUsedThisStraight = 0;
        double PrevSwitchbackArmedTimerS = 0.0;
        int32 PrevSwitchbackTargetCar = INDEX_NONE;
        double PrevExitProtectTimerS = 0.0;
        // AI 4.3 Wave 2 (P1-02 / P1-03 / P1-04 / P1-05): Difficulty tier (0=Low,1=Med,2=High) & yield/cooldown guards.
        uint8 DifficultyTier = 2;
        bool bBlueFlagYieldActive = false;
        bool bDisableAttackDefense = false;
    };

    // Output of unified 9-candidate C^2 Frenet lattice evaluation (pure POD, zero heap).
    struct FLatticeEvalOutput
    {
        int32 WinnerIndex = 0;
        ELatticeCandidateId WinnerId = ELatticeCandidateId::NominalRacingLine;
        EManeuverType Maneuver = EManeuverType::Clear;
        ELaneSlot LaneSlot = ELaneSlot::None;
        double TargetTrackLatM = 0.0;
        FQuinticLateralPoly WinningPoly;
        double NextTickLatM = 0.0;
        double NextTickSlope = 0.0;
        double NextTickCurvInvM = 0.0;
        bool bHasQuinticPoly = false;
        double BlendRateMps = 2.0;
        double UtilityScore = 0.0;
        double DefendShiftAppliedM = 0.0;
        int32 PassSign = 0;
        int32 PrimaryOpponentIndex = INDEX_NONE;
        uint8 FiaMaskFlags = 0;
        bool bUseCenterlineLat = false;
        bool bSideBySide = false;
        bool bTriggered3WideLift = false;
        bool bCutbackSetupCap = false;
        bool bInLaunchZipper = false;
        bool bActive = false;
        bool bThreatenedDefenseApproach = false;
        bool bDeadlockResolved = false;
        bool bAttackLeadingDuel = false;
        bool bGracefulTurnInAbort = false;
        bool bCommittedHold = false;

        TStaticArray<FLatticeCandidate, MaxLatticeCandidates> Candidates;
    };

    // =========================================================================
    // HARD CONTROL BARRIER FUNCTION (CBF) & FIA SAFETY FILTER (POD, ZERO HEAP)
    // =========================================================================

    // Input for planning-layer pairwise rival + track-boundary CBF filter.
    struct FCbfPlanFilterInput
    {
        FCarKinematicInput Ego;
        const FSpatialField* SpatialField = nullptr;
        double TrackHalfWidthM = 7.2;
        double SafeHalfWidthM = 4.15;
        double PlannedLineLatM = 0.0;
        double UpcomingAbsCurvInvM = 0.0;
        double MaxLatAccelMps2 = 16.0;
        double MaxBrakeDecelMps2 = 15.0;
        double Dt = 1.0 / 60.0;
        bool bPreserveExactPlannedLine = false;
        bool bIsSideBySide = false;
        bool bCommittedParallelPass = false;
    };

    // Output of planning-layer CBF safety projection.
    struct FCbfPlanFilterOutput
    {
        double SafeTrackLatM = 0.0;
        double CbfMaxAccelMps2 = 100.0;       // Upper bound on longitudinal acceleration (100 = unconstrained)
        double CbfSpeedCapMps = 0.0;          // 0 = unconstrained
        double TrackBarrierH = 1.0;           // h_track(n, n_dot) >= 0 when strictly inside FIA corridor
        double MinCarBarrierH = 1.0;          // min_j h_ij >= 0 when outside rival stopping-distance ellipsoid
        bool bTrackBarrierActive = false;
        bool bCarBarrierActive = false;
        bool bLongitudinalCbfActive = false;
        int32 BlockingCarIndex = INDEX_NONE;
    };

    // Input for execution-layer steering & pedal CBF filter inside FRacingDriver::Drive().
    struct FCbfDriveFilterInput
    {
        double CurCenterLatM = 0.0;           // Car CG lateral coordinate from track centerline (m, + = right)
        double LatVelMps = 0.0;               // Car lateral velocity perpendicular to centerline (m/s, + = right)
        double SpeedMps = 0.0;                // Car forward speed (m/s)
        double TrackHalfWidthM = 7.2;         // Local paved asphalt half-width (m)
        double CarHalfWidthM = 1.0;           // Car half-width (m)
        double LocalSignedCurvInvM = 0.0;     // Signed road curvature (+ right, - left)
        double PeakLatAccelMps2 = 16.0;       // Live friction-circle peak lateral acceleration (m/s^2)
        double PeakBrakeAccelMps2 = 16.0;     // Live peak longitudinal braking deceleration (m/s^2)
        double CurrentLatAccelMps2 = 0.0;     // Measured/filtered lateral acceleration magnitude (m/s^2)
        double InwardEdgeMarginM = 0.05;      // FIA corridor inward margin (m)
        bool bRacecraftOffLine = false;       // True when running an off-line / 2-wide racecraft trajectory
        bool bMistakeWideActive = false;      // True when pressure-gated wide apex drift is active
    };

    // Output of execution-layer CBF filter (minimal corrective intervention; strictly 0 in clean interior).
    struct FCbfDriveFilterOutput
    {
        double TrackBarrierH = 1.0;           // h_track(n, n_dot) >= 0 inside safe invariant set
        double InwardAimPullM = 0.0;          // Signed lateral aim-point correction (m) toward track interior
        double SteerFeedforwardFade = 0.0;    // [0..1] fade out open-loop curvature FF when arresting edge drift
        double ThrottleScale = 1.0;           // [0.10..1.0] smooth CBF throttle trim arresting outward spin/drift
        double CbfBrakeFloor = 0.0;           // [0.0..0.55] minimal friction-circle-safe CBF braking on severe edge breach
        double FrictionCircleBrakeCap = 1.0;  // [0..1] friction-circle longitudinal/lateral CBF budget
        bool bEdgeCbfTriggered = false;
        bool bKerbLipCbfTriggered = false;
    };

    // Unified 9-Candidate C^2 Quintic Frenet Lateral Lattice Planner (Layer 3B).
    class FTourAIFrenetLattice
    {
    public:
        // Evaluate all 9 C^2 quintic Frenet candidates over the 3.0 s predictive horizon,
        // apply FIA pre-selection masking, score with the single dimensionless physical cost J(T),
        // and return the optimal feasible trajectory (strictly 0 heap allocations, deterministic).
        static FLatticeEvalOutput EvaluateLattice(
            const FLatticeEvalInput& Input,
            FLatticeMemory& InOutLatticeMem);
    };

    // Non-Bypassable Hard Control Barrier Function & FIA Track-Limits Safety Filter (Layer 3C).
    class FTourAISafetyCBF
    {
    public:
        // Evaluate Track-Boundary CBF scalar h_track(n, n_dot):
        //   h_track = (HalfWidth - CarHalfWidth - Margin) - |n| - max(0, sgn(n)*n_dot)^2 / (2 * a_y_avail)
        static double ComputeTrackBoundaryBarrier(
            double CenterLatM,
            double LatVelMps,
            double TrackHalfWidthM,
            double CarHalfWidthM,
            double MarginM,
            double AvailLatAccelMps2);

        // Evaluate Pairwise Car-to-Car Elliptical Stopping-Distance CBF scalar h_ij:
        //   h_ij = (ds / L_eff)^2 + (dn / W_eff)^2 - 1
        static double ComputePairwiseCarBarrier(
            double DsM,
            double DnM,
            double ClosingSpeedMps,
            double CombHalfLenM,
            double CombHalfWidthM,
            double DoorMarginM,
            double MaxBrakeDecelMps2);

        // Planning-layer non-bypassable CBF projection on target lateral coordinate & longitudinal ceiling.
        static FCbfPlanFilterOutput FilterPlan(
            const FCbfPlanFilterInput& Input,
            double ProposedTrackLatM,
            double ProposedAccelMps2,
            double ProposedSpeedCapMps);

        // Execution-layer non-bypassable Track-Boundary + Kerb-Lip + Friction-Circle CBF filter.
        static FCbfDriveFilterOutput FilterDriveExecution(const FCbfDriveFilterInput& Input);
    };
}
