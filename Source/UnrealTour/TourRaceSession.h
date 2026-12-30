#pragma once

#include "CoreMinimal.h"
#include "AI/TourAIRacecraftTypes.h"
#include "AI/TourAIFrenetLattice.h"
#include "AI/TourAIDriverProfile.h"
#include "AI/TourAIManeuverEngine.h"
#include "Menu/TourMenuModel.h"
#include "TourRacingDriver.h"
#include "TourRoute.h"
#include "Track/TourTrackRegistry.h"

namespace TourSettings { struct FTourSettings; }

// Pure-C++ multi-car race session model, staggered Silverstone grid builder,
// live standings/gap solver, personality telemetry accumulator, and multi-car
// racecraft perception & passing/defending engine.
// Decoupled from UObject/World so UI (Item 90) and unit tests consume it directly.
namespace TourRace
{
    enum class ECarRole : uint8
    {
        Human = 0,
        AI = 1
    };

    enum class ERacecraftState : uint8
    {
        FreeAir = 0,
        Drafting = 1,
        Overtaking = 2,
        Defending = 3,
        SideBySide = 4,
        Yielding = 5
    };

    const TCHAR* RacecraftStateName(ERacecraftState State);

    struct FDriverIdentity
    {
        int32 CarIndex = 0;
        int32 GridSlot = 0;
        FString DisplayName = TEXT("Player");
        FString DisplayNameZh;
        FString ShortCode = TEXT("PLY");
        FString ShortCodeZh;
        ECarRole Role = ECarRole::Human;
        TourDrive::EAIPersonality Personality = TourDrive::EAIPersonality::Balanced;
        TourAI::EDriverArchetype Archetype = TourAI::EDriverArchetype::Balanced;
        TourAI::FDriverDNA DriverDNA = TourAI::FDriverDNA::ForArchetype(TourAI::EDriverArchetype::Balanced);
        bool bCustomDriverDNA = false;
        FString VehicleId = TEXT("su7-ultra");
        FString PaintId = TEXT("lightning-yellow");
        FLinearColor AccentColor = FLinearColor(0.91f, 0.21f, 0.11f, 1.f);
    };

    struct FGridSlotSpec
    {
        FDriverIdentity Identity;
        // Signed longitudinal offset along track centerline from start/finish (m; <= 0 = behind stripe).
        double StationOffsetM = 0.0;
        // Signed lateral offset from track centerline (m; + = right, - = left).
        double LateralOffsetM = 0.0;
        // AI 4.3 Wave 2 (P1-03): Per-slot staggered release delay (s; e.g. 4.0 s for Qualifying 1-AI).
        double ReleaseDelayS = 0.0;
    };

    // AI 4.3 Wave 2 (P1-03 / P1-05): Unified per-car launch hold check combining global 5-red-lights,
    // Qualifying 1-AI staggered release (4.0 s or >= 120 m gap), and difficulty+DNA standing-start reaction delay.
    inline bool IsCarStaggeredLaunchHoldActive(
        bool bGlobalStartHold,
        bool bStartSequenceEnabled,
        double RaceElapsedS,
        double SlotReleaseDelayS,
        double PlayerGapAheadM,
        bool bIsAiCar,
        bool bMultiCarSession,
        TourDrive::EAIDifficulty Difficulty,
        int32 CarIndex,
        const TourAI::FDriverDNA& DNA)
    {
        if (bGlobalStartHold) return true;
        if (SlotReleaseDelayS > 0.0)
        {
            if (RaceElapsedS < SlotReleaseDelayS && PlayerGapAheadM < TourAI::BlueFlagCal::QualiStaggerGapM)
                return true;
        }
        if (bStartSequenceEnabled && bIsAiCar && bMultiCarSession)
        {
            const double ReactDelayS = TourDrive::ComputeLaunchReactionDelayS(Difficulty, CarIndex, DNA);
            if (RaceElapsedS < ReactDelayS)
                return true;
        }
        return false;
    }

    // Staggered FIA-style grid spacing constants on Silverstone GP start/finish straight.
    // [Source/Rationale] Silverstone start/finish width is ~14.4 m (half-width ~7.2 m);
    // 8.0 m longitudinal stagger matches FIA GT3/F1 grid boxes and +/-2.2 m lateral stagger
    // provides 4.4 m center-to-center (2.4 m clear door-to-door) separation and >3.8 m wall margin.
    inline constexpr double GridLongitudinalSpacingM = 8.0;
    inline constexpr double GridLateralStaggerM = 2.2;

    // Build grid slots for Solo, Race (Player + N AI), or Spectate (2..N AI).
    // Optional CliGridSpec supports comma-separated "Vehicle:Paint:Personality" overrides
    // (e.g. "GT3:abissale:PrecisionPace,GT3:iron-dames-83:ApexHunter").
    // Optional Survey pins multi-car slot coordinates 1:1 to that circuit's painted FIA
    // starting grid boxes (defaults to the circuit selected in MenuState).
    TArray<FGridSlotSpec> BuildGrid(const TourMenu::FMenuState& MenuState,
        const FString& CliGridSpec = FString(),
        const TourCircuit::FTourCircuitSurvey* Survey = nullptr,
        const TourSettings::FTourSettings* Settings = nullptr);

    // Authentic AI driver identities for slot ordinal [0..AiSlotCount-1] (shared with AI Lineup UI & HUD).
    inline constexpr int32 AiSlotCount = 8;
    const TCHAR* AiSlotDisplayName(int32 AiOrdinal);
    const TCHAR* AiSlotDisplayNameZh(int32 AiOrdinal);
    const TCHAR* AiSlotShortCode(int32 AiOrdinal);
    const TCHAR* AiSlotShortCodeZh(int32 AiOrdinal);
    int32 AiSlotRacingNumber(int32 AiOrdinal);
    FString AiSlotLocalizedDisplayName(int32 AiOrdinal);
    FString AiSlotLocalizedShortCode(int32 AiOrdinal);
    FString ResolveLocalizedAiDisplayName(const FString& DisplayName);
    FString FormatAiSlotDisplayName(int32 AiOrdinal, TourAI::EDriverArchetype EffectiveArchetype, bool bIsDefault);

    // Compute world-space spawn transform on the circuit centerline + lateral offset.
    FTransform ComputeGridTransform(const TourDrive::FRoute& Route, const FGridSlotSpec& Slot, double BaseZCm = 51.0);

    struct FCarTrackState
    {
        int32 CarIndex = 0;
        double StationM = 0.0;
        double LateralM = 0.0;
        double SpeedMps = 0.0;
        double AccelMps2 = 0.0;
        double FilteredAccelMps2 = 0.0;
        double GridLateralOffsetM = 0.0;
        double RaceElapsedS = 0.0;
        double HalfWidthM = 1.0;
        double HalfLengthM = 2.3;
        // [Real] m, explicit asymmetric CG-to-nose (+X) and CG-to-tail (-X magnitude) hull extents.
        // Default 0.0 falls back to HalfLengthM for backwards compatibility with legacy callers/tests.
        double FrontOverhangM = 0.0;
        double RearOverhangM = 0.0;
        double EffectiveFrontOverhangM() const { return FrontOverhangM > 0.0 ? FrontOverhangM : HalfLengthM; }
        double EffectiveRearOverhangM() const  { return RearOverhangM > 0.0 ? RearOverhangM : HalfLengthM; }
        int32 LapCount = 0;
        int32 LapGoal = 0;
        int32 LapsBehind = 0;
        double LapProgressM = 0.0;
        double TotalProgressM = 0.0;
        double TotalPenaltyS = 0.0;
        int32 TrackLimitWarnings = 0;
        bool bFinishedRace = false;
        double RawFinishTimeS = 0.0;
        double BestCleanLapS = 0.0;
        bool bLapValid = true;
        bool bRecovering = false;
        bool bStartHold = false;
        bool bHighDifficulty = false;
        // AI 4.3 Wave 2 (P1-03 / P1-05): Qualifying timed flying-lap status & difficulty tier (0=Low,1=Med,2=High).
        bool bOnTimedFlyingLap = true;
        uint8 DifficultyTier = 2;
        ETourVehicleId VehicleId = ETourVehicleId::Su7Ultra;
        bool bHasVehicleId = false;
        bool bHasFilteredAccel = false;
        bool bIsHuman = false;
        ERacecraftState RacecraftState = ERacecraftState::FreeAir;
        TourAI::FAITireThermalSnapshot Thermal;
    };

    struct FCarStanding
    {
        int32 CarIndex = 0;
        int32 Rank = 1; // 1-based live race position
        int32 LapCount = 0;
        int32 LapsBehind = 0; // Full laps behind P1 (0 when on lead lap)
        double StationM = 0.0;
        double TotalProgressM = 0.0;
        double GapToLeaderM = 0.0;
        double GapToLeaderS = 0.0;
        double SpeedKph = 0.0;
        double TotalPenaltyS = 0.0;
        int32 TrackLimitWarnings = 0;
        bool bFinishedRace = false;
        double RawFinishTimeS = 0.0;
        double BestCleanLapS = 0.0;
        bool bValid = true;
        bool bRecovering = false;
        bool bHasFastestLap = false;
        double GapTrendSecPerSec = 0.0; // Damped 1.5 s d(IntervalToAhead)/dt (< 0 closing, > 0 opening)
        bool bHasGapTrend = false;
        ETourVehicleId VehicleId = ETourVehicleId::Su7Ultra;
        ERacecraftState RacecraftState = ERacecraftState::FreeAir;
        FDriverIdentity Identity;
    };

    // Fixed-capacity zero-heap POD ring buffer recording the race leader's monotonic
    // (TotalProgressM, RaceElapsedS) trajectory for broadcast-accurate FIA time-gap interpolation.
    // Replaces instantaneous-speed division (GapM / RefSpeedMps), eliminating hairpin HUD spikes.
    struct FLeaderTimingSample
    {
        double ProgressM = 0.0;
        double TimeS = 0.0;
    };

    struct FLeaderTimingBuffer
    {
        // [Telemetry] 2048 entries @ 5.0 m spatial spacing spans >10.2 km (>1.4 laps of Spa) with 0 heap allocs.
        static constexpr int32 Capacity = 2048;
        static constexpr int32 CapacityMask = Capacity - 1;
        // [Telemetry] m: spatial recording step giving <0.002 s linear interpolation error even in heavy braking.
        static constexpr double MinSampleProgressStepM = 5.0;
        // [Telemetry] s: 10 Hz temporal recording step during low-speed standing starts and slow hairpins.
        static constexpr double MinSampleTimeStepS = 0.10;
        // [Telemetry] m: minimum progress advance guaranteeing strict monotonicity for O(log N) binary search.
        static constexpr double MinProgressAdvanceM = 0.05;
        // [Telemetry] m/s: safe fallback speed floor before a trailing car reaches P1's starting station.
        static constexpr double FallbackMinRefSpeedMps = 15.0;

        TStaticArray<FLeaderTimingSample, Capacity> Samples;
        int32 HeadIndex = 0;
        int32 SampleCount = 0;
        double CurrentLeaderProgressM = 0.0;
        double CurrentLeaderTimeS = 0.0;
        bool bHasCurrent = false;

        void Reset()
        {
            HeadIndex = 0;
            SampleCount = 0;
            CurrentLeaderProgressM = 0.0;
            CurrentLeaderTimeS = 0.0;
            bHasCurrent = false;
        }

        int32 Num() const { return SampleCount; }

        const FLeaderTimingSample& GetSample(int32 LogicalIndex) const
        {
            const int32 Base = (SampleCount < Capacity) ? 0 : HeadIndex;
            return Samples[(Base + LogicalIndex) & CapacityMask];
        }

        void RecordSample(double LeaderProgressM, double RaceElapsedS);
        bool TryLeaderTimeAtProgress(double TargetProgressM, double& OutLeaderTimeS) const;
        double ComputeGapSeconds(double CarProgressM, double LeaderProgressM, double RaceElapsedS,
            double LeaderSpeedMps, double CarSpeedMps) const;
    };

    // Rank all cars by TotalProgressM descending and compute live gap & laps behind P1.
    // When LeaderTiming is supplied, computes FIA progress-interpolated time gaps
    // (RaceElapsedS - LeaderTimeAtProgress(Row.TotalProgressM)) instead of speed division.
    void ComputeStandings(const TArray<FCarTrackState>& States, const TArray<FDriverIdentity>& Identities,
        TArray<FCarStanding>& OutStandings, double TrackLengthM = 0.0,
        FLeaderTimingBuffer* LeaderTiming = nullptr);

    // HUD 2.2 Wave 2.2A: Zero-heap POD live race awareness tracker (session overall Fastest Lap,
    // session-best S1/S2/S3 sectors, and 1.5 s damped interval-to-ahead gap trend).
    // Strictly read-only presentation output; zero impact on physics/AI determinism.
    struct FLiveRaceAwarenessTracker
    {
        static constexpr int32 MaxCars                = 16;
        static constexpr double GapTrendTauS          = 1.5;   // s, 1st-order LPF time constant on d(Interval)/dt
        static constexpr double GapTrendDisplayMinSps = 0.08;  // s/s, deadband threshold to display trend chevron
        static constexpr double GapTrendMaxRateSps    = 3.0;   // s/s, sanity clamp rejecting teleport/lap-wrap spikes
        static constexpr double MinValidLapTimeS      = 1.0;   // s, floor for valid clean lap/sector timing
        static constexpr double MinImprovementEpsS    = 0.001; // s, minimum improvement to fire new FL toast

        int32 OverallFastestLapCarIndex = INDEX_NONE;
        double OverallFastestLapS = 0.0;
        double SessionBestSectorS[3] = {0.0, 0.0, 0.0};
        int32 SessionBestSectorCarIndex[3] = {INDEX_NONE, INDEX_NONE, INDEX_NONE};
        double PrevIntervalS[MaxCars] = {};
        int32 PrevAheadCarIndex[MaxCars] = {};
        double DampedGapTrendSps[MaxCars] = {};
        bool bHasPrevInterval[MaxCars] = {};
        bool bHasGapTrend[MaxCars] = {};

        void Reset() { *this = FLiveRaceAwarenessTracker{}; }
    };

    UNREALTOUR_API void UpdateLiveRaceAwareness(
        FLiveRaceAwarenessTracker& Tracker,
        TArray<FCarStanding>& InOutStandings,
        double Dt,
        bool bGridHold,
        int32& OutNewFastestLapCarIndex,
        double& OutNewFastestLapS);

    UNREALTOUR_API void UpdateSessionBestSectors(
        FLiveRaceAwarenessTracker& Tracker,
        int32 CarIndex,
        const double (&CarBestSectorsS)[3]);

    // --- Two-Phase End-of-Race State Machine & Deterministic Classification (Item 227/230) ---
    enum class ERaceFinishPhase : uint8
    {
        Racing = 0,
        CheckeredBanner = 1, // Live 1.8 s post-finish cooldown cruise + checkered flag banner
        ResultsOverlay = 2   // World paused cleanly; post-race classification leaderboard active
    };

    enum class ERaceResultsAction : uint8
    {
        RaceAgain = 0,
        ReturnToMenu = 1
    };

    // Named SI constants for end-of-race banner, cooldown cruise, and finish projection.
    inline constexpr double CheckeredBannerDurationS = 1.8;        // [Design] s, live post-finish window before ResultsOverlay pause
    inline constexpr double CooldownCruiseSpeedMps   = 85.0 / 3.6; // [Design] m/s (~85 km/h) safe post-finish centerline cruise
    inline constexpr double MinProjectedPaceMps      = 38.0;       // [Tuned] m/s (~137 km/h) floor pace for unfinished car projection
    inline constexpr double FinalLapBannerDurationS  = 2.5;        // [Design] s, FINAL LAP HUD alert display duration

    struct FCarFinishInput
    {
        int32 CarIndex = 0;
        FDriverIdentity Identity;
        ETourVehicleId VehicleId = ETourVehicleId::Su7Ultra;
        int32 CompletedLaps = 0;
        double TotalProgressM = 0.0;
        double BestCleanLapS = 0.0;
        double TotalPenaltyS = 0.0;
        int32 WarningCount = 0;
        int32 PenaltyCount = 0;
        bool bFinished = false;
        double RawFinishTimeS = 0.0;
    };

    struct FCarRaceResult
    {
        int32 CarIndex = 0;
        int32 FinalPosition = 1;      // 1-based classified position (P1..PN) after time penalties
        int32 TrackFinishOrder = 1;   // 1-based physical crossing/projection order before penalties
        int32 CompletedLaps = 0;
        int32 LapsDown = 0;           // Full laps behind P1 if unfinished & lapped
        bool bIsPlayer = false;
        bool bFinishedOnTrack = false;
        bool bProjected = false;
        bool bHasFastestLap = false;  // Overall fastest clean lap across all classified cars
        bool bCleanRace = true;       // Zero warnings and zero time penalties
        double RawFinishTimeS = 0.0;
        double TotalPenaltyS = 0.0;
        double AdjustedTotalTimeS = 0.0; // RawFinishTimeS + TotalPenaltyS
        double GapToWinnerS = 0.0;       // AdjustedTotalTimeS - P1.AdjustedTotalTimeS
        double BestCleanLapS = 0.0;      // 0.0 when no clean lap completed
        int32 WarningCount = 0;
        int32 PenaltyCount = 0;
        FDriverIdentity Identity;
        ETourVehicleId VehicleId = ETourVehicleId::Su7Ultra;
        FString HudShortTag;             // From TourVehicleRegistry (SU7 / HUR / 992)
        FString HudModelName;            // From TourVehicleRegistry (HudModelLabel)
        FLinearColor HudAccentColor = FLinearColor::White;
    };

    // Deterministically project unfinished cars, apply penalties (AdjustedTotalTimeS = RawFinishTimeS + TotalPenaltyS),
    // sort P1..PN ascending (tie-break: RawFinishTimeS, GridSlot), flag overall Fastest Clean Lap,
    // and populate HudShortTag / HudModelName / HudAccentColor from TourVehicleRegistry.
    TArray<FCarRaceResult> ComputeFinalResults(
        const TArray<FCarFinishInput>& Inputs,
        int32 LapGoal,
        double TrackLengthM,
        double RaceElapsedS);

    // Per-car persistent hysteresis memory preventing passing-lane and defense oscillation.
    // Fixed-capacity POD (zero heap allocations per tick).
    struct FRacecraftMemory
    {
        int32 ChosenPassSign = 0; // -1 = left, +1 = right, 0 = none
        int32 TargetCarIndex = INDEX_NONE;
        double HoldTimerS = 0.0;
        double AttackCommitTimerS = 0.0;
        int32 CommittedPassSign = 0;
        int32 CommittedTargetId = INDEX_NONE;
        double DefendHoldTimerS = 0.0;
        double DefendShiftM = 0.0;
        double LastDesiredOffsetM = 0.0;
        int32 DefendMovesUsedThisStraight = 0;
        int32 LastDefenseResetCornerId = INDEX_NONE;
        TourAI::EManeuverType ActiveManeuver = TourAI::EManeuverType::Clear;
        TourAI::ELaneSlot ActiveLaneSlot = TourAI::ELaneSlot::None;
        double DummyFeintTimerS = 0.0;
        int32 DummyFeintSign = 0;
        int32 DummyFeintTargetCar = INDEX_NONE;
        int32 DummyFeintsUsedThisStraight = 0;
        int32 LastFeintResetCornerId = INDEX_NONE;
        double SwitchbackArmedTimerS = 0.0;
        int32 SwitchbackTargetCar = INDEX_NONE;
        double ExitProtectTimerS = 0.0;
        double BrakingLockedLatM = 0.0;
        bool bBrakingLatLocked = false;
        double FollowStateHoldS = 0.0;
        double PrevFollowCapMps = 0.0;
        bool bWasYielding = false;
        double SlowDeadlockTimerS = 0.0;
        bool bBlueFlagActive = false;
        int32 BlueFlagLeaderCarIndex = INDEX_NONE;
        int32 BlueFlagYieldSign = 0;
        double PrevEgoLateralM = 0.0;
        double EgoLateralVelMps = 0.0;
        bool bHasPrevEgoLat = false;
        uint32 TickCounter = 0;
        TStaticArray<TourAI::FTrackedRivalMotion, 16> RivalMotion;
        TourAI::FPressureMistakeState PressureState;
        TourAI::FLatticeMemory LatticeMem;
    };

    struct FRacecraftDecision
    {
        ERacecraftState State = ERacecraftState::FreeAir;
        TourAI::EManeuverType Maneuver = TourAI::EManeuverType::Clear;
        TourAI::ELaneSlot LaneSlot = TourAI::ELaneSlot::None;
        TourDrive::FRacecraftInput DriverInput;
        int32 PrimaryOpponentIndex = INDEX_NONE;
        double NearestGapM = 999.0;
        double MinTtcS = 99.0;
        double AeroDraft = 0.0; // Normalized slipstream wake [0..1] forwarded to TourAero (strictly 0 beyond 70 m)
        double DefendShiftAppliedM = 0.0;
        double ThermalPaceScale = 1.0;
        double ThermalGripConservatism = 1.0;
        TourAI::FPressureMistakeOutput MistakeOut;
        uint8 FiaFlags = 0;
        bool bSideBySide = false;
        bool bThreatenedDefenseApproach = false;
        uint8 LatticeWinnerId = 0;
        uint16 LatticeValidMask = 0;
        double NominalLineLatM = 0.0;
        TourAI::EAIDriverMode DriverMode = TourAI::EAIDriverMode::Racing;
    };

    // Wrap signed longitudinal separation (Other - Ego) onto [-TrackLengthM/2, +TrackLengthM/2).
    double WrapStationDeltaM(double EgoStationM, double OtherStationM, double TrackLengthM);

    // Pure-C++ multi-car perception & racecraft solver backed by TourAI::FTourAISpatialField.
    // Evaluates 360-degree dynamic occupancy, 2-4 s kinodynamic trajectory prediction, continuous TTC,
    // free corridor slices, realistic 65-70 m GT3 wake cone, and FIA-compliant overtaking/defending.
    FRacecraftDecision EvaluateRacecraft(
        const FCarTrackState& Ego,
        const TArray<FCarTrackState>& AllCars,
        double TrackLengthM,
        double TrackHalfWidthM,
        double PlannedLineLateralM,
        double UpcomingSignedCurvatureInvM,
        const TourDrive::FAIPersonalityProfile& Personality,
        double Dt,
        FRacecraftMemory& InOutMemory,
        const TourAI::FTrackPreviewView* TrackPreview = nullptr,
        const TourAI::FDriverDNA* DriverDNA = nullptr);

    // Live telemetry accumulator comparing personality signatures and racecraft events.
    struct FCarTelemetryStats
    {
        int32 Samples = 0;
        int32 TrailBrakeSamples = 0;
        int32 OffLineCompSamples = 0;
        int32 RacecraftActiveSamples = 0;
        int32 SideBySideSamples = 0;
        int32 OvertakeSamples = 0;
        int32 DefendSamples = 0;
        double PeakSpeedKph = 0.0;
        double MaxLateralOffsetAbsM = 0.0;
        double MaxRacecraftOffsetAbsM = 0.0;
        double TrailBrakeShareSum = 0.0;
        double BrakePedalSum = 0.0;
        double SteerRateSqSum = 0.0;
        double PrevSteer = 0.0;
        bool bHasPrevSteer = false;
        // First braking initiation station (m) in heavy Silverstone zones (Abbey, Brooklands, Stowe).
        double AbbeyBrakeStartM = -1.0;
        double BrooklandsBrakeStartM = -1.0;
        double StoweBrakeStartM = -1.0;
        // Minimum apex speed (km/h) and corner-exit speed (+60 m past apex) at Brooklands & Stowe.
        double BrooklandsMinKph = 999.0;
        double StoweMinKph = 999.0;
        double StoweExitKph = 0.0;
        int32 BrakeZoneLap = -1;

        // AI 3.0-B zero-heap maneuver, defense, side-by-side, pass, and FIA compliance telemetry.
        TStaticArray<int32, TourAI::ManeuverTypeCount> ManeuverSamples;
        TStaticArray<int32, TourAI::ManeuverTypeCount> ManeuverActivations;
        TourAI::EManeuverType PrevManeuver = TourAI::EManeuverType::Clear;
        int32 ThreatenedDefenseSamples = 0;
        int32 DefendShiftOver125Samples = 0;
        double MaxDefendShiftM = 0.0;
        double SideBySideSeconds = 0.0;
        int32 FiaMoveUnderBrakeBlocks = 0;
        int32 FiaSecondMoveBlocks = 0;
        int32 FiaDiveBombBlocks = 0;
        int32 Fia3WideLifts = 0;
        int32 FiaMovingUnderBrakingViolations = 0;
        int32 PrevRank = 0;
        int32 ConfirmedRank = 0;
        int32 PendingRank = 0;
        double PendingRankTimerS = 0.0;
        int32 CompletedPasses = 0;
        double LastPassTrackProgressM = -999.0;
        double PrevDecisionLateralM = 0.0;
        bool bHasPrevDecisionLat = false;

        // AI 3.0-C zero-heap pressure-mistake, sustained side-by-side, Step 13 thermal, and pack-wide telemetry.
        double ActiveSbsRunS = 0.0;
        int32 SustainedSbsBattles2s = 0;
        bool bCountedCurrentSbs2s = false;
        int32 PressureMistakesTriggered = 0;
        int32 CleanAirMistakesTriggered = 0;
        double PeakPressureLevel = 0.0;
        double PeakFrontFlashC = 0.0;
        double PeakRearFlashC = 0.0;
        double PeakFrontTreadC = 0.0;
        double PeakRearTreadC = 0.0;
        double MinThermalPaceScale = 1.0;
        int32 ThermalCouplingSamples = 0;

        static constexpr int32 PackLatDivNumBins = 32; // 0.10 m bins covering [0.0, 3.2 m]
        TStaticArray<int32, PackLatDivNumBins> PackLatDivBins;
        int32 PackLatDivTotalSamples = 0;
        int32 SingleFileCloseSamples = 0;
        int32 PackCloseTotalSamples = 0;
        double LineFamilyCornerSpreadMaxM = 0.0;
        double LineFamilyCornerSpreadMedianM = 0.0;
        double AiTickTimeSumMs = 0.0;
        int32 AiTickSamples = 0;

        // Corner pedal duty-cycle telemetry (zero-heap POD, purely observational).
        int32 CornerPedalSamples = 0;
        int32 CornerFullBrakeSamples = 0;
        int32 CornerTrailBrakeSamples = 0;
        int32 CornerCoastSamples = 0;
        int32 CornerThrottleSamples = 0;

        // Item 300 observational Frenet lattice & lateral offset distribution telemetry (zero-heap POD).
        int32 LatticePostLaunchSamples = 0;
        TStaticArray<int32, TourAI::MaxLatticeCandidates> LatticeWinSamples;
        int32 LatticeCloseSamples = 0;
        TStaticArray<int32, TourAI::MaxLatticeCandidates> LatticeCloseWinSamples;
        TStaticArray<int32, TourAI::MaxLatticeCandidates> LatticeCloseValidSamples;
        int32 CloseApproachSamples = 0;
        int32 CloseApproachActOff080Samples = 0;
        int32 CloseApproachActOff180Samples = 0;
        int32 CloseApproachActOff280Samples = 0;
        int32 CloseApproachCmdOff180Samples = 0;
        int32 CloseApproachCmdOff280Samples = 0;
        double CloseApproachActOffSumM = 0.0;
        double CloseApproachActOffMaxM = 0.0;
        double CloseApproachCmdOffMaxM = 0.0;

        // AI 4.0 Wave 0 zero-heap R9 Pack-Compression & FIA Timing Accuracy telemetry.
        // Purely observational POD arrays (0 heap allocations, zero impact on AI/physics determinism).
        static constexpr int32 PackMaxCars = 16;
        static constexpr int32 PackMilestoneCount = 256; // 100 m milestones up to 25.6 km (>3 laps of Spa)
        static constexpr double PackMilestoneStepM = 100.0;
        static constexpr double PackCornerMinLaunchProgressM = 150.0; // m: post-launch corner min-speed window

        bool bPackTelemetryInit = false;
        bool bCapturedT40 = false;
        double T40TrueGapS = 0.0;
        double T40HudGapS = 0.0;
        double EndLap1GapS = 0.0;
        double EndLap2GapS = 0.0;
        double HudVsTrueGapMaxErrS = 0.0;
        int32 HudVsTrueGapSamples = 0;
        int32 PackCarCountObserved = 0;
        double PackPrevElapsedS = -1.0;
        double PackPrevLeaderProgressM = -1.0;

        TStaticArray<double, PackMilestoneCount> LeaderMilestoneTimeS;
        TStaticArray<double, PackMaxCars> CarPrevProgressM;
        TStaticArray<double, PackMaxCars> CarPrevHudGapS;
        TStaticArray<double, PackMaxCars> CarMinCornerSpeedKph;
        TStaticArray<double, PackMaxCars> CarLap1FinishTimeS;
        TStaticArray<double, PackMaxCars> CarLap2FinishTimeS;

        void Reset();
        void Record(double Dt, int32 LapIndex, double StationM, double SpeedKph,
            float Throttle, float Brake, float Steer,
            const TourDrive::FDriverTelemetry& DriverTel, ERacecraftState State,
            const TourTrackRegistry::FTelemetryCornerZone* TrackZones = nullptr);
        void RecordRacecraftDecision(double Dt, const FRacecraftDecision& Decision,
            int32 CurrentRank, double TotalProgressM, double EgoLateralM, double EgoAccelMps2,
            bool bHasCloseRearThreat, double RearThreatLateralM,
            const TourAI::FPressureMistakeState* PressureState = nullptr,
            const TourAI::FAITireThermalSnapshot* Thermal = nullptr,
            bool bHasCloseRival25m = false,
            bool bStraightApproach = false);
        void RecordPackTick(const TArray<FCarTrackState>& AllCars, double TrackLengthM, double AiTickDurationMs,
            const TArray<FCarStanding>* Standings = nullptr,
            const FLeaderTimingBuffer* LeaderTiming = nullptr);
        void ComputePackCornerMinSpeedStats(int32 LeaderCarIndex,
            double& OutSlowestMinKph, double& OutLeaderMinKph, double& OutMinVRatio) const;
        double MedianPackLatDivergenceM() const;
        double SingleFileOccupancyFrac() const
        {
            return PackCloseTotalSamples > 0 ? double(SingleFileCloseSamples) / double(PackCloseTotalSamples) : 0.0;
        }
        double MeanAiTickMs() const { return AiTickSamples > 0 ? (AiTickTimeSumMs / double(AiTickSamples)) : 0.0; }
        int32 DistinctOffensivePlaysTriggered() const;
        int32 DistinctDefensivePlaysTriggered() const;
        int32 ManeuverActivationCount(TourAI::EManeuverType Type) const { return ManeuverActivations[uint8(Type)]; }
        int32 ManeuverSampleCount(TourAI::EManeuverType Type) const { return ManeuverSamples[uint8(Type)]; }
        double TrailBrakeFraction() const { return Samples > 0 ? double(TrailBrakeSamples) / Samples : 0.0; }
        double MeanTrailBrakeShare() const { return TrailBrakeSamples > 0 ? TrailBrakeShareSum / TrailBrakeSamples : 0.0; }
        double SteerRateRms() const { return Samples > 1 ? FMath::Sqrt(SteerRateSqSum / (Samples - 1)) : 0.0; }
    };
}
