#pragma once

#include "CoreMinimal.h"
#include "../TourCircuitSignals.h"

class ATourTrack;
class UInstancedStaticMeshComponent;
class USceneComponent;

// Wave 1A Track-side 3D live circuit signal runtime (Scheme B: Core 3-Pack).
// Drives all 4 circuits' FIA trackside LED flag panels (88 panels across 4 tracks via
// PerInstanceCustomData[0..1] on shared M_MarshalLED_Dynamic) and 20 split FIA windsocks
// (static shadow-casting mast + shadowless discrete yaw/droop cone ISM).
// Strictly zero WPO, zero dynamic lights, zero Chaos collision, zero physics/AI feedback.
namespace TourTrackLiveSignals
{
    struct FConfig
    {
        // --- FIA Marshal LED Panel ISM & CustomData Contract ---
        static constexpr int32 PanelCustomDataFloats           = 2;     // [0]=FlagCode 0..7, [1]=BlinkPhase
        static constexpr int32 FlagCodeCustomDataIndex         = 0;
        static constexpr int32 BlinkPhaseCustomDataIndex       = 1;
        static constexpr int32 FixedFunctionWpoDisableDistCm   = 1;     // 1 cm locks fixed-function raster (zero WPO)
        static constexpr float BlinkPhaseTolerance             = 1.e-3f;
        static constexpr int32 StartStraightPanelMaxCount      = 2;     // 2 panels nearest S/F show Final Lap White
        static constexpr float StartStraightMaxDistM           = 650.0f;

        // UE 5.9 Nanite ISM fallback switch: if GPU verification detects Nanite ISM runtime
        // CustomData upload anomalies or VSM jitter, setting true disables Nanite only on the
        // ~24-tri LED panel ISM (< 600 tris per circuit, zero visual/perf risk).
        static constexpr bool bDisallowNaniteOnDynamicPanels   = false;

        // --- Split FIA Windsock Mast & Cone Contract ---
        static constexpr double WindsockSwivelHeightCm         = 554.0; // cm, cone pivot height on mast top
        static constexpr float  WindsockYawDeadzoneDeg         = 5.0f;  // deg, deadzone prevents micro-jitter
        static constexpr float  WindsockDroopToleranceDeg      = 0.1f;  // deg, discrete tier change threshold
        static constexpr double WindsockMinUpdateIntervalSec   = 0.5;   // s, max 2 Hz cone transform updates
        static constexpr float  DefaultInitialWindsockDroopDeg = -18.0f;// deg, moderate breeze initial static pose

        // --- Shared Asset & Slot Identifiers ---
        static inline const TCHAR* DynamicMarshalLedMatPath   = TEXT("/Game/Track/ArchKit/Materials/M_MarshalLED_Dynamic.M_MarshalLED_Dynamic");
        static inline const TCHAR* WindsockMastMeshPath       = TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_WindsockMast.SM_ArchKit_FIA_WindsockMast");
        static inline const TCHAR* WindsockConeMeshPath       = TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_WindsockCone.SM_ArchKit_FIA_WindsockCone");
        static inline const TCHAR* MarshalLedMaterialSlotName = TEXT("MarshalLED");

        // --- FIA Pit-Exit Light ISM & CustomData Contract (Track 2.0-C Wave 2) ---
        static constexpr int32 PitExitCustomDataFloats        = 2; // [0]=StateCode 0..2, [1]=BlinkPhase
        static constexpr int32 PitExitStateCustomDataIndex    = 0;
        static constexpr int32 PitExitBlinkCustomDataIndex    = 1;
        static inline const TCHAR* PitExitLightMeshPath       = TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_PitExitLight.SM_ArchKit_FIA_PitExitLight");
        static inline const TCHAR* DynamicPitExitMatPath      = TEXT("/Game/Track/ArchKit/Materials/M_PitExitLight_Dynamic.M_PitExitLight_Dynamic");
        static inline const TCHAR* PitExitMaterialSlotName    = TEXT("PitExitLightFace");

        // --- 1 Hz FIA Timing Tower ISM & CustomData Contract (Track 2.0-C Wave 2) ---
        static constexpr int32  TimingTowerCustomDataFloats     = 5;   // [0..2]=P1..P3, [3]=Lap, [4]=FlagCode
        static constexpr double TimingTowerMinUpdateIntervalSec = 1.0; // s, max 1 Hz updates
        static inline const TCHAR* TimingTowerMeshPath          = TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_TimingTower.SM_ArchKit_FIA_TimingTower");
        static inline const TCHAR* DynamicTimingTowerMatPath    = TEXT("/Game/Track/ArchKit/Materials/M_TimingTowerLED_Dynamic.M_TimingTowerLED_Dynamic");
        static inline const TCHAR* TimingTowerMaterialSlotName  = TEXT("TimingTowerLED");

        // --- 4-Circuit Dusk & Weather Static Emissive Venue Lighting MPC Contract (0 Dynamic Lights) ---
        static inline const TCHAR* VenueLightingMpcPath         = TEXT("/Game/Track/ArchKit/Materials/MPC_TrackVenueLighting.MPC_TrackVenueLighting");
        static inline const TCHAR* DuskEmissiveWeightParamName  = TEXT("DuskEmissiveWeight");
        static constexpr float DuskWeightNoon                   = 0.0f;
        static constexpr float DuskWeightMorning                = 0.15f;
        static constexpr float DuskWeightDusk                   = 1.0f;
        static constexpr float WeatherWeightClear               = 0.0f;
        static constexpr float WeatherWeightCloudy              = 0.0f;
        static constexpr float WeatherWeightOvercast            = 0.35f;
        static constexpr float WeatherWeightLightRain           = 0.50f;
        static constexpr float WeatherWeightHeavyRain           = 0.65f;
        static constexpr float DuskWeightTolerance              = 1.e-3f;

        static_assert(PanelCustomDataFloats == 2, "M_MarshalLED_Dynamic requires exactly 2 custom data floats.");
        static_assert(PitExitCustomDataFloats == 2, "M_PitExitLight_Dynamic requires exactly 2 custom data floats.");
        static_assert(TimingTowerCustomDataFloats == 5, "M_TimingTowerLED_Dynamic requires exactly 5 custom data floats.");
        static_assert(FixedFunctionWpoDisableDistCm == 1, "Fixed-function WPO disable distance must be 1 cm.");
        static_assert(WindsockYawDeadzoneDeg >= 5.0f, "Windsock yaw deadzone must be at least 5 degrees.");
        static_assert(WindsockMinUpdateIntervalSec >= 0.5, "Windsock update throttle must be <= 2 Hz.");
        static_assert(TimingTowerMinUpdateIntervalSec >= 1.0, "Timing tower update throttle must be <= 1 Hz.");
    };

    struct FMarshalPanelMetadata
    {
        float StationM            = 0.f;
        uint8 SectorIndex         = 0;
        bool  bStartStraightPanel = false;
    };

    struct FMarshalPanelVisualState
    {
        TourCircuitSignals::EFiaFlagState FlagState = TourCircuitSignals::EFiaFlagState::Off;
        float BlinkPhase                            = 1.0f;
    };

    struct FWindsockMount
    {
        FVector SwivelWorldPos = FVector::ZeroVector;
        FVector Scale3D        = FVector::OneVector;
        float   InitialYawDeg  = 0.f;
    };

    struct FTimingTowerVisualState
    {
        uint8 LeaderCarNumbers[TourCircuitSignals::FConfig::TimingTowerPodiumSlots] = { 0, 0, 0 };
        uint8 CurrentLap = 0;
        TourCircuitSignals::EFiaFlagState FlagState = TourCircuitSignals::EFiaFlagState::Off;

        bool operator==(const FTimingTowerVisualState& Other) const
        {
            return LeaderCarNumbers[0] == Other.LeaderCarNumbers[0]
                && LeaderCarNumbers[1] == Other.LeaderCarNumbers[1]
                && LeaderCarNumbers[2] == Other.LeaderCarNumbers[2]
                && CurrentLap == Other.CurrentLap
                && FlagState == Other.FlagState;
        }
        bool operator!=(const FTimingTowerVisualState& Other) const
        {
            return !(*this == Other);
        }
    };

    // Per-track runtime cache & dirty-check telemetry owned by ATourTrack (zero per-tick heap allocations).
    struct FRuntimeState
    {
        TArray<FMarshalPanelMetadata>    PanelMeta;
        TArray<FMarshalPanelVisualState> AppliedPanelStates;
        bool  bPanelsInitialized      = false;
        int32 PanelUploadCount        = 0; // Number of MarkRenderInstancesDirty() flushes
        int32 PanelInstanceWriteCount = 0; // Cumulative dirty panel instance writes

        TArray<FWindsockMount> WindsockMounts;
        TArray<FTransform>     ScratchConeTransforms;
        float  AppliedWindYawDeg         = 0.f;
        float  AppliedDroopPitchDeg      = FConfig::DefaultInitialWindsockDroopDeg;
        bool   bWindsocksInitialized     = false;
        double LastWindsockUpdateTimeSec = -1.0;
        int32  WindsockUpdateCount       = 0;

        // Pit-exit light dirty-checked runtime cache (0 GPU uploads in steady state).
        TourCircuitSignals::EPitExitLightState AppliedPitExitState = TourCircuitSignals::EPitExitLightState::Off;
        float AppliedPitExitBlink = 1.0f;
        bool  bPitExitInitialized = false;
        int32 PitExitUploadCount  = 0;

        // 1 Hz FIA timing tower dirty-checked runtime cache (0 updates when frozen or < 1.0 s).
        FTimingTowerVisualState AppliedTimingTowerState;
        bool   bTimingTowerInitialized      = false;
        double LastTimingTowerUpdateTimeSec = -1.0;
        int32  TimingTowerUploadCount       = 0;

        // 4-circuit Dusk static emissive MPC dirty-checked cache (0 writes when ToD unchanged).
        float AppliedVenueDuskWeight = -1.0f;
        int32 VenueDuskWriteCount    = 0;

        // Optional deterministic clock override for headless unit testing.
        bool   bHasTimeOverride = false;
        double TimeOverrideSec  = 0.0;

        void Reset()
        {
            PanelMeta.Reset();
            AppliedPanelStates.Reset();
            bPanelsInitialized = false;
            PanelUploadCount = 0;
            PanelInstanceWriteCount = 0;

            WindsockMounts.Reset();
            ScratchConeTransforms.Reset();
            AppliedWindYawDeg = 0.f;
            AppliedDroopPitchDeg = FConfig::DefaultInitialWindsockDroopDeg;
            bWindsocksInitialized = false;
            LastWindsockUpdateTimeSec = -1.0;
            WindsockUpdateCount = 0;

            AppliedPitExitState = TourCircuitSignals::EPitExitLightState::Off;
            AppliedPitExitBlink = 1.0f;
            bPitExitInitialized = false;
            PitExitUploadCount = 0;

            AppliedTimingTowerState = FTimingTowerVisualState{};
            bTimingTowerInitialized = false;
            LastTimingTowerUpdateTimeSec = -1.0;
            TimingTowerUploadCount = 0;

            AppliedVenueDuskWeight = -1.0f;
            VenueDuskWriteCount = 0;

            bHasTimeOverride = false;
            TimeOverrideSec = 0.0;
        }
    };

    // Pure deterministic helpers (zero UObject dependencies).
    UNREALTOUR_API bool FlagStateUsesBlink(TourCircuitSignals::EFiaFlagState State);
    UNREALTOUR_API float ResolveEffectivePanelBlink(
        TourCircuitSignals::EFiaFlagState FlagState,
        float SnapshotBlinkPhase01);
    UNREALTOUR_API void TagStartStraightPanels(
        TArray<FMarshalPanelMetadata>& InOutPanels,
        float TrackLengthM);
    UNREALTOUR_API bool ShouldUpdateWindsocks(
        bool bInitialized,
        float AppliedYawDeg,
        float AppliedDroopDeg,
        double LastUpdateTimeSec,
        double CurrentTimeSec,
        float TargetYawDeg,
        float TargetDroopDeg,
        bool bRenderStabilityFreeze);
    UNREALTOUR_API FTransform ComputeWindsockConeWorldTransform(
        const FWindsockMount& Mount,
        float WindYawDeg,
        float DroopPitchDeg);
    UNREALTOUR_API float ResolveVenueEmissiveWeight(
        ETourResolvedTimeOfDay TimeOfDay,
        ETourResolvedWeatherState WeatherState);
    UNREALTOUR_API float ResolveVenueDuskEmissiveWeight(ETourResolvedTimeOfDay TimeOfDay);
    UNREALTOUR_API float ResolveEffectivePitExitBlink(
        TourCircuitSignals::EPitExitLightState State,
        float SnapshotBlinkPhase01);
    UNREALTOUR_API FTimingTowerVisualState BuildTimingTowerVisualState(
        const TourCircuitSignals::FLiveCircuitSignalSnapshot& Snapshot);
    UNREALTOUR_API bool ShouldUpdateTimingTower(
        bool bInitialized,
        const FTimingTowerVisualState& AppliedState,
        double LastUpdateTimeSec,
        double CurrentTimeSec,
        const FTimingTowerVisualState& TargetState,
        bool bRenderStabilityFreeze);

    // Trackside ISM publishers called during circuit scenery build.
    UNREALTOUR_API UInstancedStaticMeshComponent* PublishDynamicMarshalPanelsISM(
        ATourTrack& Track,
        USceneComponent* Parent,
        const TCHAR* MeshAssetPath,
        const TArray<FTransform>& Transforms,
        const TArray<float>& PanelStationsM,
        int32 StartCullCm,
        int32 EndCullCm,
        const TCHAR* LogContext);

    UNREALTOUR_API void PublishDynamicWindsocks(
        ATourTrack& Track,
        USceneComponent* Parent,
        const TArray<FTransform>& MastTransforms,
        int32 StartCullCm,
        int32 EndCullCm,
        const TCHAR* LogContext);

    UNREALTOUR_API UInstancedStaticMeshComponent* PublishDynamicPitExitLightsISM(
        ATourTrack& Track,
        USceneComponent* Parent,
        const TArray<FTransform>& Transforms,
        int32 StartCullCm,
        int32 EndCullCm,
        const TCHAR* LogContext);

    UNREALTOUR_API UInstancedStaticMeshComponent* PublishDynamicTimingTowersISM(
        ATourTrack& Track,
        USceneComponent* Parent,
        const TArray<FTransform>& Transforms,
        int32 StartCullCm,
        int32 EndCullCm,
        const TCHAR* LogContext);

    // Dirty-checked ToD + Weather -> MPC_TrackVenueLighting sync (0 dynamic lights, 0 writes when unchanged).
    UNREALTOUR_API bool SyncVenueDuskLighting(
        UWorld* World,
        FRuntimeState& Runtime,
        ETourResolvedTimeOfDay TimeOfDay,
        ETourResolvedWeatherState WeatherState = ETourResolvedWeatherState::Clear);

    // Dirty-checked per-frame sink called from ATourTrack::SyncLiveCircuitSignals.
    UNREALTOUR_API void SyncTrackLiveSignals(
        FRuntimeState& Runtime,
        UInstancedStaticMeshComponent* PanelsISM,
        UInstancedStaticMeshComponent* WindsockConesISM,
        const TourCircuitSignals::FLiveCircuitSignalSnapshot& Snapshot,
        double CurrentTimeSec,
        UInstancedStaticMeshComponent* PitExitLightsISM = nullptr,
        UInstancedStaticMeshComponent* TimingTowersISM = nullptr);

#if WITH_DEV_AUTOMATION_TESTS
    // Optional CLI-gated (-TourLiveSignalsPhoto) close-up GPU screenshot harness for Wave 1A visual audit.
    UNREALTOUR_API void MaybeInstallLiveSignalsPhotoCapture(ATourTrack& Track);
    // Optional CLI-gated (-TourWave2VenuePhoto) 4K capture harness for Track 2.0-C Wave 2 proof.
    UNREALTOUR_API void MaybeInstallWave2VenuePhotoCapture(ATourTrack& Track);
#endif
} // namespace TourTrackLiveSignals
