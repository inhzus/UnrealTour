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

        static_assert(PanelCustomDataFloats == 2, "M_MarshalLED_Dynamic requires exactly 2 custom data floats.");
        static_assert(FixedFunctionWpoDisableDistCm == 1, "Fixed-function WPO disable distance must be 1 cm.");
        static_assert(WindsockYawDeadzoneDeg >= 5.0f, "Windsock yaw deadzone must be at least 5 degrees.");
        static_assert(WindsockMinUpdateIntervalSec >= 0.5, "Windsock update throttle must be <= 2 Hz.");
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

    // Dirty-checked per-frame sink called from ATourTrack::SyncLiveCircuitSignals.
    UNREALTOUR_API void SyncTrackLiveSignals(
        FRuntimeState& Runtime,
        UInstancedStaticMeshComponent* PanelsISM,
        UInstancedStaticMeshComponent* WindsockConesISM,
        const TourCircuitSignals::FLiveCircuitSignalSnapshot& Snapshot,
        double CurrentTimeSec);

#if WITH_DEV_AUTOMATION_TESTS
    // Optional CLI-gated (-TourLiveSignalsPhoto) close-up GPU screenshot harness for Wave 1A/2 visual audit.
    UNREALTOUR_API void MaybeInstallLiveSignalsPhotoCapture(ATourTrack& Track);
#endif
} // namespace TourTrackLiveSignals
