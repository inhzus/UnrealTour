#pragma once

#include "CoreMinimal.h"
#include "TourAtmosphereTypes.h"
#include "TourStartSequence.h"
#include <type_traits>

// Single-source-of-truth pure-C++ live circuit signal contract (Scheme B: Core 3-Pack Wave 0).
// Zero UObject / UWorld / AActor dependencies, zero heap allocations per tick, and
// strictly read-only presentation output (never feeds back into Physics, Collision, or AI).
namespace TourCircuitSignals
{
    inline constexpr int32 SectorCount      = 3;
    inline constexpr int32 MaxActiveHazards = 4;  // Matches TourAI::MaxYellowFlagObstacles
    inline constexpr int32 MaxTrackedCars   = 16; // Fixed inline debounce slots (zero heap alloc)

    // Named SI / motorsport timing, spatial, wind, and optical constants.
    struct FConfig
    {
        // --- Start Gantry & Lights-Out Linkage ---
        static constexpr int32 PodCount            = TourStart::FStartSequenceConfig::TotalRedLights; // 5 FIA red pods
        static constexpr float GantryGreenHoldS    = 3.0f;   // s, 3D gantry green hold after lights-out (matches TourStartGantry)

        // --- Yellow / Double-Yellow Detection & Anti-Flicker Hysteresis ---
        static constexpr float YellowTriggerDwellS = 0.45f;  // s, continuous dwell required before hazard activates
        static constexpr float YellowReleaseHoldS  = 2.00f;  // s, hold duration after obstacle clears before releasing
        static constexpr float GreenClearToastS    = 1.80f;  // s, "GREEN FLAG · CLEAR" HUD toast after yellow clears
        static constexpr float HazardUpstreamWarnM = 350.0f; // m, upstream warning zone before accident
        static constexpr float HazardDownstreamClearM = 35.0f; // m, downstream buffer before immediate green recovery
        static constexpr float StartSuppressDistM  = 220.0f; // m, suppress accident yellow flags during launch pack acceleration

        // --- Obstacle Speed & Normal Corner Braking Discrimination ---
        static constexpr float NormalCornerMinSpeedMps    = 8.0f;    // m/s, normal heavy braking remains above this speed
        static constexpr float NormalCornerBrakeAccelMps2 = -2.0f;   // m/s^2, planned braking zone decel threshold
        static constexpr float NormalCornerCurvInvM       = 0.008f;  // 1/m, tight corner curvature threshold (R <= 125 m)
        static constexpr float DoubleYellowMinRefSpeedMps = 30.0f;   // m/s, high-speed track section reference floor
        static constexpr float DoubleYellowStopSpeedMps   = 8.0f;    // m/s, stopped/crawling on high-speed section
        static constexpr float YellowMinRefSpeedMps       = 18.0f;   // m/s, minimum reference speed for relative-slow yellow
        static constexpr float YellowSlowSpeedRatio       = 0.35f;   // ratio, Speed < 0.35 * RefSpeed triggers Yellow
        static constexpr float YellowMaxSpeedMps          = 18.0f;   // m/s, absolute ceiling for slow-car yellow
        static constexpr float StalledSpeedMps            = 2.0f;    // m/s, stalled car anywhere outside start hold

        // --- Slippery Surface Flag (Dry -> Damp/Wet/Soaked Transition) ---
        static constexpr float SlipperyToastDurationS = 3.0f;  // s, HUD "SLIPPERY SURFACE" toast on dry->wet transition
        static constexpr float SlipperyPanelDurationS = 15.0f; // s, 3D marshal panels show slippery stripes on dry->wet

        // --- Blue Flag (Lapped Traffic / Qualifying Out-Lap Yield) ---
        static constexpr float BlueFlagLappedProgressRatio = 0.85f;  // laps, matches TourAI::BlueFlagCal::Cfg
        static constexpr float BlueFlagApproachDistM       = 45.0f;  // m, race approach trigger distance behind focus car
        static constexpr float BlueFlagQualiApproachDistM  = 60.0f;  // m, qualifying flying-lap approach trigger distance
        static constexpr float BlueFlagClearAheadDistM     = 8.0f;   // m, clear-ahead hysteresis once leader passes
        static constexpr float BlueFlagSideBySideMarginM   = 0.80f;  // m, overlap margin while leader is alongside
        static constexpr float BlueFlagPanelAheadM         = 250.0f; // m, trackside panels ahead of focus car show Blue

        // --- Wind Speed Tiers & Discrete Windsock Cone Droop Angles (Zero WPO) ---
        static constexpr float WindCalmMaxMps     = 2.0f;  // < 2.0 m/s -> Calm (-32 deg droop)
        static constexpr float WindModerateMaxMps = 5.0f;  // [2.0, 5.0) m/s -> Moderate (-18 deg droop)
        static constexpr float WindStrongMaxMps   = 9.0f;  // [5.0, 9.0) m/s -> Strong (-6 deg droop); >= 9.0 -> Gale (0 deg)
        static constexpr float WindsockDroopCalmDeg     = -32.0f;
        static constexpr float WindsockDroopModerateDeg = -18.0f;
        static constexpr float WindsockDroopStrongDeg   = -6.0f;
        static constexpr float WindsockDroopGaleDeg     = 0.0f;

        // --- Unified 2 Hz Discrete Blink Pulse & Step Clamp ---
        static constexpr float BlinkFrequencyHz = 2.0f;  // Hz, 0.50 s full period (0.25 s high / 0.25 s low)
        static constexpr float BlinkPeriodS     = 1.0f / BlinkFrequencyHz;
        static constexpr float BlinkLowValue    = 0.25f;
        static constexpr float BlinkHighValue   = 1.0f;
        static constexpr float MaxStepDtS       = 0.25f; // s, clamp hitch Dt so dwell timers cannot be skipped

        // --- Pit-Exit Signal & 1 Hz FIA Timing Tower Contract (Track 2.0-C Wave 2) ---
        static constexpr float PitExitHazardAheadM    = 400.0f; // m, hazard ahead of S/F closes pit exit (Red)
        static constexpr int32 TimingTowerPodiumSlots = 3;      // P1, P2, P3 podium display rows

        static_assert(PodCount == 5, "FIA standing-start gantry must have exactly 5 pods.");
        static_assert(YellowTriggerDwellS > 0.f && YellowReleaseHoldS > YellowTriggerDwellS,
            "Yellow flag release hysteresis must exceed trigger dwell.");
        static_assert(HazardUpstreamWarnM > HazardDownstreamClearM && HazardDownstreamClearM > 0.f,
            "Hazard upstream warning range must exceed positive downstream clear buffer.");
        static_assert(WindCalmMaxMps < WindModerateMaxMps && WindModerateMaxMps < WindStrongMaxMps,
            "Wind speed tier thresholds must be strictly increasing.");
        static_assert(PitExitHazardAheadM > HazardDownstreamClearM,
            "Pit-exit hazard closure span must exceed downstream clear buffer.");
    };

    // Enum values 0..7 map 1:1 to M_MarshalLED_Dynamic PerInstanceCustomData[0].
    enum class EFiaFlagState : uint8
    {
        Off             = 0, // Standby / unlit (Menu showcase or standing-start red-light hold)
        Green           = 1, // Track clear / lights-out green / post-incident green recovery
        Yellow          = 2, // Single local yellow (slow / off-track obstacle)
        DoubleYellow    = 3, // Double local yellow (stopped/recovering obstacle or >=2 hazards in sector)
        SurfaceSlippery = 4, // Red-and-yellow vertical stripes (dry->wet transition or soaked track)
        Blue            = 5, // Faster lapping or qualifying flying-lap car approaching from behind
        Checkered       = 6, // Black-and-white checkered finish flag
        White           = 7  // Final lap white flag (start/finish straight panels)
    };

    // FIA pit-exit LED signal state (Track 2.0-C Wave 2: maps 1:1 to M_PitExitLight_Dynamic CustomData[0]).
    enum class EPitExitLightState : uint8
    {
        Off   = 0,
        Red   = 1,
        Green = 2
    };

    // Discrete 4-tier windsock cone droop selector (zero WPO).
    enum class EWindSpeedTier : uint8
    {
        Calm     = 0, // < 2.0 m/s  -> -32 deg droop
        Moderate = 1, // 2.0..5.0   -> -18 deg droop
        Strong   = 2, // 5.0..9.0   -> -6 deg droop
        Gale     = 3  // >= 9.0 m/s -> 0 deg horizontal
    };

    struct FTrackHazardZone
    {
        float StationM         = 0.f;                           // [0, TrackLengthM) incident station (m)
        float UpstreamWarnM    = FConfig::HazardUpstreamWarnM;  // m, upstream warning span (350 m)
        float DownstreamClearM = FConfig::HazardDownstreamClearM; // m, downstream buffer (35 m)
        uint8 SectorIndex      = 0;                             // 0=S1, 1=S2, 2=S3
        EFiaFlagState Severity = EFiaFlagState::Yellow;
        int32 SourceCarIndex   = INDEX_NONE;
    };

    // Single authoritative read-only snapshot broadcast from ATourDriver to 3D Track and 2D HUD.
    struct FLiveCircuitSignalSnapshot
    {
        // 1. Standing-start gantry state (aligned to TourStart::FTourStartSequenceState; no HUD "GO" text)
        TourStart::ETourStartPhase StartPhase = TourStart::ETourStartPhase::Active;
        uint8 LitRedPods       = 0;     // [0..5]
        bool  bGantryGreenLit  = false; // 3D overhead gantry 3.0 s green hold after lights-out
        bool  bStartHoldActive = false; // True during Staging / RedLights / AllRedHold

        // 2. Global & per-sector FIA flags (drives 3D trackside LED panels & HUD sector bars)
        EFiaFlagState GlobalFlag = EFiaFlagState::Off;
        EFiaFlagState SectorFlags[SectorCount] = {
            EFiaFlagState::Off, EFiaFlagState::Off, EFiaFlagState::Off
        };
        uint8 ActiveHazardCount = 0;
        FTrackHazardZone Hazards[MaxActiveHazards] = {};

        // 3. Focus-car HUD signal (same frame & source as 3D trackside panels)
        EFiaFlagState FocusCarFlag           = EFiaFlagState::Off;
        uint8         FocusCarFlagSector     = 0;   // 1..3 when Yellow/DoubleYellow active, else 0
        float         SlipperyToastRemainS   = 0.f; // 3.0 s HUD toast on dry->wet transition
        float         GreenClearToastRemainS = 0.f; // 1.8 s HUD toast when yellow clears
        bool          bFocusCarBlueFlag      = false;

        // 4. Pit-exit status light (Off in Menu/StartHold, Red on Checkered or pit-exit hazard, Green otherwise)
        EPitExitLightState PitExitLight = EPitExitLightState::Off;

        // 5. Live wind field (1:1 shared with Physics 1.6 FTourWeatherRuntimeTelemetry)
        FVector2f      WindWorldMps  = FVector2f::ZeroVector; // m/s, downwind blowing direction +WindWorldMps
        float          WindSpeedMps  = 0.f;
        float          WindYawDeg    = 0.f;                   // atan2(Y, X) in degrees [-180, 180]
        float          WindGustAlpha = 0.f;                   // [0..1]
        EWindSpeedTier WindTier      = EWindSpeedTier::Calm;

        // 6. Unified blink cadence & RenderStability freeze guard
        float BlinkPhase01           = FConfig::BlinkHighValue; // 2 Hz pulse (0.25 / 1.0); locked 1.0 when frozen
        bool  bRenderStabilityFreeze = false;                   // True on -TourStability / -TourSequence / MenuShowcase
        bool  bInMenuShowcase        = false;
        bool  bValid                 = false;

        // 7. Self-contained spatial context for pure ResolvePanelFlag() evaluation
        float TrackLengthM         = 0.f;
        float FocusCarStationM     = 0.f;
        float SlipperyPanelRemainS = 0.f;
        bool  bTrackSoaked         = false;
        bool  bFinalLapActive      = false;

        // 8. Live 1 Hz FIA timing tower ranking summary (1-based car numbers for P1..P3; 0 = unoccupied)
        uint8 LeaderCarNumbers[FConfig::TimingTowerPodiumSlots] = { 1, 2, 3 };
        uint8 CurrentLap          = 1;
        uint8 TotalLaps           = 0;
        bool  bHasLiveTimingOrder = false;
    };

    static_assert(std::is_trivially_copyable_v<FTrackHazardZone>,
        "FTrackHazardZone must remain trivially copyable with zero heap allocations.");
    static_assert(std::is_trivially_copyable_v<FLiveCircuitSignalSnapshot>,
        "FLiveCircuitSignalSnapshot must remain trivially copyable with zero heap allocations.");

    // Pure POD per-car input passed from ATourDriver::UpdateLiveCircuitSignals (zero UObject).
    struct FCarSignalInput
    {
        int32 CarIndex         = INDEX_NONE;
        float StationM         = 0.f;
        float TotalProgressM   = 0.f;
        float SpeedMps         = 0.f;
        float RefSpeedMps      = 0.f;   // 0 if no brake/speed plan available
        float RefAccelMps2     = 0.f;
        float AbsCurvatureInvM = 0.f;
        float HalfLengthM      = 2.3f;
        int32 LapsBehind       = 0;
        bool  bRecovering      = false;
        bool  bStartHold       = false;
        bool  bFinishedRace    = false;
        bool  bOnTimedFlyingLap = true;
        bool  bIsHuman         = false;
    };

    // Pure POD per-frame input bundle for deterministic evaluation & headless unit testing.
    struct FEvaluationInput
    {
        float Dt = 0.f;
        TourStart::FTourStartSequenceState StartSequence;
        bool  bAllowInstantGreenPulse = true;

        float TrackLengthM       = 0.f;
        float SectorFractions[2] = { 0.30f, 0.70f };
        bool  bMultiCarSession   = false;
        bool  bQualifyingMode    = true;
        bool  bFinalLapActive    = false;
        bool  bCheckeredActive   = false;
        bool  bInMenuShowcase    = false;
        bool  bRenderStabilityFreeze = false;

        int32 FocusCarIndex    = 0;
        float FocusCarStationM = 0.f;

        const FCarSignalInput* Cars = nullptr;
        int32 NumCars = 0;

        float     TrackWetness01 = 0.f;
        float     WaterDepthMm   = 0.f;
        FVector2f WindWorldMps   = FVector2f::ZeroVector;
        float     WindSpeedMps   = 0.f;
        float     WindGustAlpha  = 0.f;
    };

    struct FCarHazardDebounce
    {
        int32         CarIndex        = INDEX_NONE;
        float         TriggerDwellS   = 0.f;
        float         ReleaseRemainS  = 0.f;
        EFiaFlagState LatchedSeverity = EFiaFlagState::Off;
        float         LastStationM    = 0.f;
        uint8         LastSectorIndex = 0;
        bool          bActive         = false;
    };

    // Fixed-size POD hysteresis/debounce memory owned by ATourDriver (zero heap allocations).
    struct FEvaluatorState
    {
        FCarHazardDebounce CarDebounces[MaxTrackedCars] = {};
        bool  bHadActiveYellowForFocus = false;
        float GreenClearToastRemainS   = 0.f;

        ETourTrackWetnessTier PrevWetnessTier = ETourTrackWetnessTier::Dry;
        bool  bWetnessTierSeeded     = false;
        float SlipperyToastRemainS   = 0.f;
        float SlipperyPanelRemainS   = 0.f;

        bool  bPrevFocusBlueFlag     = false;
        int32 BlueFlagLeaderCarIndex = INDEX_NONE;

        float BlinkClockS = 0.f;

        FVector2f      FrozenWindWorldMps  = FVector2f::ZeroVector;
        float          FrozenWindSpeedMps  = 0.f;
        float          FrozenWindYawDeg    = 0.f;
        float          FrozenWindGustAlpha = 0.f;
        EWindSpeedTier FrozenWindTier      = EWindSpeedTier::Calm;
        bool           bHasFrozenWind      = false;

        void Reset()
        {
            *this = FEvaluatorState{};
        }
    };

    static_assert(std::is_trivially_copyable_v<FEvaluatorState>,
        "FEvaluatorState must remain trivially copyable with zero heap allocations.");

    // Pure helper functions (deterministic, zero UObject, zero heap allocation).
    UNREALTOUR_API float WrapStationM(float StationM, float TrackLengthM);
    UNREALTOUR_API float WrapSignedDeltaM(float FromStationM, float ToStationM, float TrackLengthM);
    UNREALTOUR_API uint8 ResolveSectorIndex(float StationM, float TrackLengthM, const float (&SectorFractions)[2]);
    UNREALTOUR_API EWindSpeedTier ClassifyWindTier(float WindSpeedMps);
    UNREALTOUR_API float GetWindsockDroopPitchDeg(EWindSpeedTier Tier);
    UNREALTOUR_API float ComputeWindYawDeg(FVector2f WindWorldMps);
    UNREALTOUR_API bool ShouldFreezeForCommandLine(const TCHAR* CmdLine);
    UNREALTOUR_API const TCHAR* FlagStateName(EFiaFlagState State);

    // Deterministic single-point evaluator advancing debounce/hysteresis state and filling OutSnapshot.
    UNREALTOUR_API void UpdateLiveSignals(
        FEvaluatorState& State,
        const FEvaluationInput& Input,
        FLiveCircuitSignalSnapshot& OutSnapshot);

    // Pure trackside panel flag resolver honoring strict FIA priority ladder and 350 m upstream / 35 m downstream zoning.
    UNREALTOUR_API EFiaFlagState ResolvePanelFlag(
        const FLiveCircuitSignalSnapshot& Snapshot,
        float PanelStationM,
        uint8 PanelSectorIndex,
        bool bStartStraightPanel = false);

    // Pure FIA pit-exit light resolver (Off in Menu/StartHold, Red on Checkered or pit-exit hazard, Green when clear).
    UNREALTOUR_API EPitExitLightState ResolvePitExitLightState(
        const FLiveCircuitSignalSnapshot& Snapshot);
}
