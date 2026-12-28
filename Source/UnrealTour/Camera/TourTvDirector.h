#pragma once

#include <type_traits>
#include "CoreMinimal.h"
#include "../Track/TourCircuitSurvey.h"
#include "../Track/TourTrackRegistry.h"
#include "../TourRaceSession.h"

// Broadcast TV shot archetypes modeled after FIA F1 / GT World Challenge television coverage.
enum class ETourTvShotType : uint8
{
    FrontApproach = 0, // Long-lens telephoto front-on compression (24-44 deg)
    ApexPan       = 1, // Mid-elevated corner apex pan & tilt tracking (32-46 deg)
    RearReceding  = 2, // Exit kerb / low-mid receding acceleration sweep (26-56 deg)
    ElevatedSweep = 3, // High crane / helicopter geographic anchor (38-52 deg, subtle drift)
    LowKerb       = 4  // Short-dwell low kerbside impact cut (44-58 deg)
};

// Trackside broadcast camera rig anchored in circuit station/lateral coordinates (or world override).
struct FTourTvCameraRig
{
    FName RigId = NAME_None;
    const TCHAR* HudZoneLabel = TEXT(""); // Strictly 100% English-only in-race HUD zone label
    ETourTvShotType ShotType = ETourTvShotType::ApexPan;

    // Active coverage interval in meters (supports S/F wrap when EnterStationM > ExitStationM).
    double EnterStationM = 0.0;
    double ExitStationM = 100.0;
    double PeakStationM = 50.0;

    // Anchor placement (default spline-relative so 3D relief tracks automatically).
    bool bUseWorldAnchor = false;
    double AnchorStationM = 50.0;
    double LateralOffsetM = 18.0;     // Signed meters from centerline (- Left, + Right)
    double HeightAboveRoadM = 4.5;    // Vertical meters above anchor road elevation
    FVector WorldAnchorCm = FVector::ZeroVector;

    // Optical zoom & gimbal tracking parameters.
    float MinFovDeg = 26.0f;          // Telephoto floor (deg HFOV at 16:9)
    float MaxFovDeg = 50.0f;          // Wide ceiling (deg HFOV at 16:9)
    double MaxRangeM = 220.0;         // Force cut if target distance exceeds this range (m)
    float PanDampingHz = 8.5f;        // Horizontal gimbal damping rate (rad/s)
    float TiltDampingHz = 7.5f;       // Vertical gimbal damping rate (rad/s)
    double LeadTimeSec = 0.22;        // Velocity lead-space lookahead (s)

    // Optional subtle crane / dolly drift (used on ElevatedSweep / RearReceding).
    FVector DriftVelMps = FVector::ZeroVector;
    double MaxDriftDistM = 6.0;

    // Priority, exclusion zones (e.g., Suzuka underpass), and emergency backup safety flag.
    float PriorityWeight = 1.0f;
    double ExcludeStartM = -1.0;      // Excluded station range start (m; < 0 disables)
    double ExcludeEndM = -1.0;        // Excluded station range end (m)
    bool bIsBackupSafe = false;       // High-visibility elevated rig preferred for occlusion escape
};

// Lightweight per-car kinematic snapshot consumed by the pure C++ TV Director.
struct FTourTvCarSnapshot
{
    int32 CarIndex = 0;
    FVector WorldPosCm = FVector::ZeroVector;
    FVector WorldVelMps = FVector::ZeroVector;
    FVector WorldForward = FVector::ForwardVector;
    double StationM = 0.0;
    double LateralM = 0.0;
    double SpeedMps = 0.0;
    double RoofHeightM = 1.30;
    TourRace::ERacecraftState RacecraftState = TourRace::ERacecraftState::FreeAir;

    // Wave 2 Auto-Battle racecraft & health metadata (defaults preserve Wave 1 callers).
    int32 Rank = 0;                     // 1-based race standing (0 = unknown/midfield fallback)
    bool bOffTrack = false;             // True if car is off asphalt/kerb / out of bounds
    bool bRecovering = false;           // True if car is actively recovering
    bool bRetiredOrFinished = false;    // True if retired or parked post-finish
};

// Zero-allocation, trivially-copyable read-only Replay / telemetry snapshot (Item 366 Wave 2).
struct FTourTvDirectorSnapshot
{
    FName ActiveRigId = NAME_None;
    TCHAR ZoneCode[32] = {};
    FVector CameraLocationCm = FVector::ZeroVector;
    FRotator CameraRotationDeg = FRotator::ZeroRotator;
    float FovDeg = 42.0f;
    int32 FocusCarIndex = INDEX_NONE;
    int32 SecondaryCarIndex = INDEX_NONE;
    float BattleHeatScore = 0.0f;
    bool bHardCutThisFrame = false;
    bool bAutoBattleEnabled = false;
    bool bManualOverrideHold = false;
    double TimestampSec = 0.0;
};
static_assert(std::is_trivially_copyable_v<FTourTvDirectorSnapshot>,
    "FTourTvDirectorSnapshot must be a trivially-copyable zero-allocation POD struct.");

// Pure deterministic Auto-Battle Director evaluation result (Item 366 Wave 2).
struct FTourTvAutoBattleDecision
{
    bool bAutoBattleEnabled = false;
    bool bManualOverrideHold = false;
    bool bShouldSwitchFocusCar = false;
    int32 RecommendedFocusCarIndex = INDEX_NONE;
    int32 SecondaryCarIndex = INDEX_NONE;
    double CurrentBattleHeatScore = 0.0;
    double BestBattleHeatScore = 0.0;
    double FocusDwellSeconds = 0.0;
    double ManualOverrideRemainingS = 0.0;
};

// Optional pre-check callback used on emergency occlusion cuts to confirm a candidate backup rig is clear.
struct FTourTvLosPrecheck
{
    using FnType = bool(*)(void* UserData, const FVector& CamPosCm, const FVector& TargetPosCm);
    FnType Fn = nullptr;
    void* UserData = nullptr;

    bool IsBound() const { return Fn != nullptr; }
    bool IsClear(const FVector& CamPosCm, const FVector& TargetPosCm) const
    {
        return !Fn || Fn(UserData, CamPosCm, TargetPosCm);
    }
};

struct FTourTvDirectorInput
{
    double Dt = 1.0 / 60.0;
    FTourTvCarSnapshot Focus;
    TArray<FTourTvCarSnapshot, TInlineAllocator<16>> Rivals;
    bool bStandingStartHold = false;
    bool bForceCutNextRig = false;
    bool bCurrentRigOccluded = false; // Layer-2 ECC_Visibility sweep result for active rig
    FTourTvLosPrecheck LosPrecheck;   // Optional pre-cut visibility check for backup candidates
};

struct FTourTvDirectorOutput
{
    FVector CamWorldPosCm = FVector::ZeroVector;
    FRotator CamWorldRot = FRotator::ZeroRotator;
    FVector CamWorldVelMps = FVector::ZeroVector;
    float HorizontalFovDeg = 42.0f;
    bool bCameraCutThisFrame = false;
    bool bValid = false;

    int32 ActiveRigIndex = INDEX_NONE;
    FName ActiveRigId = NAME_None;
    FString HudZoneLabel;
    ETourTvShotType ActiveShotType = ETourTvShotType::ApexPan;
    double DwellSeconds = 0.0;

    bool bTwoCarBattleActive = false;
    double BattleBlend = 0.0;
    int32 BattleRivalCarIndex = INDEX_NONE;
    FVector AimWorldPosCm = FVector::ZeroVector;
};

// Zero-UObject, deterministic FIA broadcast TV Director camera controller.
class UNREALTOUR_API FTourTvDirector
{
public:
    struct FTuning
    {
        double MinDwellS = 3.0;                   // Normal minimum shot hold (s)
        double LowKerbMinDwellS = 2.4;            // Shorter minimum hold for LowKerb impact cuts (s)
        double MaxDwellS = 9.0;                   // Maximum hold before decay encourages fresh angle (s)
        double EmergencyCutCooldownS = 0.65;      // Minimum gap even between emergency occlusion cuts (s)
        double OcclusionTriggerS = 0.20;          // Continuous LOS block duration before emergency cut (s)
        double BlacklistCooldownS = 3.0;          // Cooldown penalty after a rig is occluded (s)

        float GlobalMinFovDeg = 24.0f;            // Telephoto floor (deg HFOV)
        float GlobalSoloMaxFovDeg = 58.0f;        // Solo wide ceiling (deg HFOV)
        float GlobalBattleMaxFovDeg = 60.0f;      // 2-car battle expansion ceiling (deg HFOV)
        double ZoomSpringOmegaRadS = 4.5;         // Critically damped zoom servo frequency (rad/s)
        double MaxZoomSlewDegPerS = 38.0;         // Max zoom slew rate clamp (deg/s) eliminating braking FOV whiplash
        double TargetCarScreenFrac = 0.23;        // Target vertical car fill fraction [0.18..0.30]
        double ReferenceAspectRatio = 16.0 / 9.0; // 16:9 MaintainYFOV projection reference

        double BattleEnterDistM = 15.0;           // < 15 m engages 2-car battle midpoint framing
        double BattleExitDistM = 19.0;            // > 19 m releases battle framing (hysteresis)
        double BattleRiseTauS = 0.35;             // Smooth battle framing engage time constant (s)
        double BattleFallTauS = 0.55;             // Smooth battle framing release time constant (s)
        double BattleFocusWeight = 0.60;          // 60% focus car / 40% rival weighted aim
        double BattleRivalWeight = 0.40;
        double BattleRivalMinLockS = 0.60;        // Minimum secondary-rival lock preventing chicane accordion jitter (s)
        double BattleRivalStickinessM = 3.0;      // Hysteresis bonus favoring current secondary battle rival (m)
        double BattleMarginFrac = 0.14;           // Guaranteed 14% side margins ([14%, 86%] safe band)
        double BattleCarRadiusM = 2.60;           // Bounding sphere radius per car for framing math (m)

        double MaxLeadDistM = 8.0;                // Baseline velocity lead-space cap (m; scales up to 14 m at 315+ kph)
        double BridgeEarlyCutLeadS = 0.30;        // Analytical early-cut lookahead before underpass (s)
        double BridgeEarlyCutMinDistM = 60.0;     // High-speed bridge early-cut distance floor (m)
        double OverpassSoffitMarginCm = 45.0;     // Ceiling clearance below bridge soffit (cm)

        // Telephoto broadcast mic distance compression constants (RFC Section 4.2).
        double TelephotoMicPivotM = 16.0;
        double TelephotoMicSpanM = 36.0;
        double TelephotoMicScaleM = 75.0;

        // Wave 2 Auto-Battle Director tuning (BattleHeatScore, dwell lock, hysteresis, manual override).
        double AutoBattleMinDwellS = 6.0;              // Minimum focus-car dwell lock before auto-switch (s)
        double AutoBattleEarlyBreakMinDwellS = 2.0;    // Minimum dwell even on break-apart early switch (s)
        double AutoBattleChallengerMargin = 0.25;      // Challenger must exceed current battle heat by +25%
        double AutoBattleMinAbsoluteMargin = 6.0;      // Minimum absolute heat lead over stagnant noise
        double AutoBattleMinSwitchHeat = 18.0;         // Minimum heat required to switch away from healthy focus car
        double AutoBattleBreakApartGapM = 45.0;        // Current battle considered broken apart beyond 45 m
        double AutoBattleWheelToWheelMinHeat = 55.0;   // Wheel-to-wheel challenger threshold for early break-apart
        double ManualOverrideCooldownS = 12.0;         // Manual Prev/Next car switch holds focus for 12.0 s
        double BattlePeakGapM = 15.0;                  // Gap <= 15 m peaks longitudinal battle score
        double BattleDecayStartM = 35.0;               // Gap > 35 m decays smoothly toward zero
        double BattleZeroGapM = 65.0;                  // Gap >= 65 m yields zero longitudinal battle score
        double BattleTimeGapPeakS = 0.80;              // Time gap < 0.8 s receives high-speed slipstream bonus
        double StalledSpeedMps = 3.0;                  // Cars slower than 3.0 m/s penalized as stalled
        double HealthySpeedMps = 12.0;                 // Cars >= 12.0 m/s receive full health weight
    };

    FTuning Tuning;

    void ConfigureForCircuit(
        TourTrackRegistry::ETourCircuitId CircuitId,
        const TSharedPtr<const TourCircuit::FTourCircuitSurvey>& InSurvey);

    // Directly loads a custom rig table (useful for procedural fallback & deterministic unit tests).
    void ConfigureWithRigs(
        const TArray<FTourTvCameraRig>& InRigs,
        const TSharedPtr<const TourCircuit::FTourCircuitSurvey>& InSurvey);

    void Reset();
    void OnFocusCarChanged();

    // Wave 2 Auto-Battle Director controls & manual override protection.
    void SetAutoBattleEnabled(bool bEnabled);
    bool IsAutoBattleEnabled() const { return bAutoBattleEnabled; }
    void ToggleAutoBattle() { SetAutoBattleEnabled(!bAutoBattleEnabled); }
    void NotifyManualFocusOverride();
    bool IsManualOverrideHoldActive() const { return bAutoBattleEnabled && ManualOverrideCooldownRemainingS > 0.0; }
    double GetManualOverrideRemainingS() const { return ManualOverrideCooldownRemainingS; }
    double GetFocusCarDwellS() const { return FocusCarDwellS; }
    double GetCurrentBattleHeatScore() const { return CurrentBattleHeatScore; }

    // Evaluates all active car pairs on track and recommends a focus-car switch when hysteresis & dwell allow.
    FTourTvAutoBattleDecision EvaluateAutoBattle(
        double Dt,
        int32 CurrentFocusCarIndex,
        TArrayView<const FTourTvCarSnapshot> AllCars,
        bool bStandingStartHold = false);

    // Pure physics & racecraft BattleHeatScore helpers (directly unit-testable).
    static double ComputeCarHealthFactor(
        const FTourTvCarSnapshot& Car,
        const FTuning& InTuning,
        bool bStandingStartHold = false);
    static double ComputePositionStakesMultiplier(int32 RankA, int32 RankB);
    static double ComputePairBattleHeatScore(
        const FTourTvCarSnapshot& CarA,
        const FTourTvCarSnapshot& CarB,
        double TrackLenM,
        const FTuning& InTuning,
        const TourCircuit::FTourCircuitSurvey* InSurvey = nullptr,
        bool bStandingStartHold = false);
    static bool IsPairWheelToWheel(
        const FTourTvCarSnapshot& CarA,
        const FTourTvCarSnapshot& CarB,
        double TrackLenM);

    // Pure input & English-only HUD formatting helpers (directly unit-testable).
    static bool ShouldToggleAutoBattleOnInput(
        bool bMenuBlocking,
        bool bInspect,
        bool bTvBroadcastActive,
        bool bKeyBPressed,
        bool bGamepadTogglePressed);
    static FString FormatHudBadgeLabel(
        const FString& ZoneLabel,
        bool bAutoBattleEnabled,
        bool bManualOverrideHold);

    // Steps the TV Director FSM, gimbal tracking, optical zoom, and 2-car battle framing.
    FTourTvDirectorOutput Update(const FTourTvDirectorInput& In);

    // Forces an immediate zero-smear cut to a specific rig ID (used by deterministic visual captures).
    bool ForceSelectRigById(FName RigId, const FTourTvDirectorInput& In, FTourTvDirectorOutput& Out);

    // Pure procedural rig generator for future circuits (and backup safe rigs).
    static TArray<FTourTvCameraRig> GenerateProceduralRigs(const TourCircuit::FTourCircuitSurvey& Survey);
    static TArray<FTourTvCameraRig> GenerateBackupSafeRigs(const TourCircuit::FTourCircuitSurvey& Survey);

    // Pure analytical 3D safety & audio distance helpers (directly unit-testable).
    static bool DoesSegmentIntersectCrossoverBridge(
        const TourCircuit::FCrossoverZone& Crossover,
        const FVector& SegmentACm,
        const FVector& SegmentBCm);
    static bool DoesSegmentIntersectOverheadStructure(
        const TourCircuit::FOverheadStructureZone& Zone,
        const FVector& SegmentACm,
        const FVector& SegmentBCm);
    static bool ClampCameraUnderBridgeSoffit(
        const TourCircuit::FCrossoverZone& Crossover,
        double FocusStationM,
        FVector& InOutCamPosCm,
        double MarginCm = 45.0);
    static bool ClampCameraUnderOverheadSoffit(
        const TourCircuit::FOverheadStructureZone& Zone,
        double FocusStationM,
        FVector& InOutCamPosCm,
        double MarginCm = 45.0,
        double TrackLenM = 0.0);
    static double CompressBroadcastAudioDistanceM(double RawDistM);

    // Geometry projection helpers for verification & framing tests (16:9 MaintainYFOV).
    static bool ProjectWorldPointToViewportUV(
        const FVector& CamPosCm,
        const FRotator& CamRot,
        float HorizontalFovDeg,
        const FVector& WorldPointCm,
        FVector2D& OutUV,
        double AspectRatio = 16.0 / 9.0);

    // Read-only accessors.
    bool IsConfigured() const { return Survey.IsValid() && !Rigs.IsEmpty(); }
    int32 GetRigCount() const { return Rigs.Num(); }
    const TArray<FTourTvCameraRig>& GetRigs() const { return RigSpecs; }
    FVector GetRigBaseWorldPosCm(int32 Index) const
    {
        return Rigs.IsValidIndex(Index) ? Rigs[Index].BaseAnchorWorldCm : FVector::ZeroVector;
    }
    int32 GetActiveRigIndex() const { return ActiveRigIndex; }
    const FTourTvDirectorOutput& GetLastOutput() const { return LastOutput; }
    const FTourTvDirectorSnapshot& GetTvDirectorSnapshot() const { return LastSnapshot; }
    const FString& GetActiveHudZoneLabel() const { return LastOutput.HudZoneLabel; }
    bool IsRigBlacklisted(int32 RigIndex) const;
    double GetRigBlacklistRemainingS(int32 RigIndex) const;

private:
    struct FResolvedRig
    {
        FTourTvCameraRig Spec;
        FVector BaseAnchorWorldCm = FVector::ZeroVector;
        FVector DriftWorldVelMps = FVector::ZeroVector;
        double RoadZCm = 0.0;
        double TrackSideSign = 1.0; // -1 left, +1 right
        bool bIsUnderpassRig = false;
    };

    struct FCritSpring
    {
        double Value = 42.0;
        double Velocity = 0.0;

        void Snap(double InValue)
        {
            Value = InValue;
            Velocity = 0.0;
        }

        double Advance(double Target, double OmegaRadS, double Dt);
    };

    TSharedPtr<const TourCircuit::FTourCircuitSurvey> Survey;
    TourTrackRegistry::ETourCircuitId ActiveCircuitId = TourTrackRegistry::ETourCircuitId::SilverstoneGP;
    TArray<FTourTvCameraRig> RigSpecs;
    TArray<FResolvedRig> Rigs;
    TArray<double> BlacklistUntilS;

    int32 ActiveRigIndex = INDEX_NONE;
    double ClockS = 0.0;
    double DwellS = 0.0;
    double TimeSinceLastCutS = 100.0;
    double OccludedAccumS = 0.0;
    double DriftElapsedS = 0.0;
    double LastScreenDirSign = 0.0;
    bool bPendingFocusCut = false;
    bool bHasAim = false;

    // Smoothed gimbal & battle state.
    FVector SmoothedAimDir = FVector::ForwardVector;
    FCritSpring ZoomFovSpring;
    double BattleBlend = 0.0;
    int32 ActiveBattleRivalIndex = INDEX_NONE;
    double BattleRivalLockRemainingS = 0.0;
    bool bBattleLatched = false;

    // Wave 2 Auto-Battle Director & zero-allocation Replay snapshot state.
    bool bAutoBattleEnabled = false;
    double FocusCarDwellS = 0.0;
    double ManualOverrideCooldownRemainingS = 0.0;
    int32 TrackedFocusCarIndex = INDEX_NONE;
    double CurrentBattleHeatScore = 0.0;
    int32 AutoBattleSecondaryCarIndex = INDEX_NONE;

    FTourTvDirectorOutput LastOutput;
    FTourTvDirectorSnapshot LastSnapshot;

    void SyncSnapshot(const FTourTvDirectorInput& In, const FTourTvDirectorOutput& Out, const TCHAR* ZoneLiteral);

    void BuildResolvedRigs(const TArray<FTourTvCameraRig>& InSpecs);
    FVector EvaluateRigPositionCm(int32 RigIdx, double ElapsedDriftS, double FocusStationM, FVector& OutVelMps) const;
    bool IsStationInInterval(double StationM, double StartM, double EndM, double TrackLenM) const;
    double DistanceToExitM(double StationM, double EnterM, double ExitM, double TrackLenM) const;
    double CircularDeltaM(double FromM, double ToM, double TrackLenM) const;
    bool IsAnalyticalLosBlocked(int32 RigIdx, const FVector& CamPosCm, const FTourTvCarSnapshot& Focus, double LookaheadS) const;
    double ComputeRigScore(
        int32 RigIdx,
        const FTourTvDirectorInput& In,
        bool bBattleNearby,
        bool bStandingStartHold,
        bool bIsCurrentRig,
        double TrackLenM,
        bool bEmergencyOcclusion = false) const;
    int32 SelectBestRig(
        const FTourTvDirectorInput& In,
        bool bBattleNearby,
        bool bEmergencyOcclusion,
        int32 ExcludeRigIdx,
        double TrackLenM) const;
    void CommitRigCut(int32 NewRigIdx, const FTourTvDirectorInput& In, double TrackLenM);
    void UpdateBattleTracking(const FTourTvDirectorInput& In, double Dt, double TrackLenM, const FTourTvCarSnapshot*& OutRival);
    double ComputeTargetFovDeg(
        const FResolvedRig& Rig,
        const FVector& CamPosCm,
        const FVector& CamFwd,
        const FVector& CamRight,
        const FVector& CamUp,
        const FTourTvCarSnapshot& Focus,
        const FTourTvCarSnapshot* Rival,
        double CurBattleBlend) const;
};
