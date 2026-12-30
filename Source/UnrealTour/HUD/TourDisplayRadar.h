#pragma once

#include "CoreMinimal.h"
#include "../TourDisplay.h"

// =========================================================================
// Option A: Bottom HUD Integrated Proximity Radar
//   - 3-Way Perimeter LED Alert Rails (Left / Right / Rear sliding beacon)
//     separated from the 920x152 bottom instrument strip by a 4 px #090909
//     isolation trough so wine-red BrakeCue tint never bleeds into alerts.
//   - Flush Auto-Show Right Micro-Radar Dock (112x152 @ 1448, 904), matching
//     Item 281 opaque #151517 + #414144 square style, Alpha=0 when clear.
//   - ZERO obstruction above y=904 (eliminating SpectateFocusBadge overlap).
// Zero UObject / World / physics dependencies so unit tests exercise exact
// runtime math & layout contracts deterministically.
// =========================================================================
namespace TourRadar
{
    // 1920x1080 design-space Option A layout geometry (scaled by DesignToSlate = 5/6).
    // Strictly outside Bottom Instrument Strip (x=500..1420, y=904..1056),
    // TV CAM pill (x<=476), and SpectateFocusBadge (y=862..896).
    inline constexpr float TroughDesignW = 4.f;

    // Left Alert Rail (8x152 @ 488..496, 904..1056) + 4 px trough (496..500) + chevron (478..486).
    inline constexpr float LeftRailCoreDesignX = 488.f;
    inline constexpr float LeftRailDesignY = TourHudLayout::StripDesignY;         // 904.f
    inline constexpr float LeftRailCoreDesignW = 8.f;
    inline constexpr float LeftRailDesignH = TourHudLayout::StripDesignH;         // 152.f
    inline constexpr float LeftChevronDesignMinX = 478.f;                         // 2 px clear of TV CAM (<=476)
    inline constexpr float LeftRailFootprintDesignX = LeftChevronDesignMinX;      // 478.f
    inline constexpr float LeftRailFootprintDesignW = TourHudLayout::StripDesignX - LeftChevronDesignMinX; // 22.f (478..500)

    // Right Alert Rail (8x152 @ 1424..1432, 904..1056) + 4 px trough (1420..1424) + chevron (1434..1442).
    inline constexpr float RightTroughDesignX = TourHudLayout::StripDesignX + TourHudLayout::StripDesignW; // 1420.f
    inline constexpr float RightRailCoreDesignX = 1424.f;
    inline constexpr float RightRailDesignY = TourHudLayout::StripDesignY;        // 904.f
    inline constexpr float RightRailCoreDesignW = 8.f;
    inline constexpr float RightRailDesignH = TourHudLayout::StripDesignH;        // 152.f
    inline constexpr float RightChevronDesignMaxX = 1442.f;                       // 6 px clear of Micro-Dock (1448)
    inline constexpr float RightRailFootprintDesignX = RightTroughDesignX;        // 1420.f
    inline constexpr float RightRailFootprintDesignW = RightChevronDesignMaxX - RightTroughDesignX; // 22.f (1420..1442)

    // Bottom Rear Sliding-Beacon Rail (640x8 @ 640..1280, 1060..1068) + 4 px trough (1056..1060) + chevron (1070..1076).
    inline constexpr float RearRailDesignX = 640.f;
    inline constexpr float RearTroughDesignY = TourHudLayout::StripDesignY + TourHudLayout::StripDesignH; // 1056.f
    inline constexpr float RearRailDesignY = 1060.f;
    inline constexpr float RearRailDesignW = 640.f;
    inline constexpr float RearRailDesignH = 8.f;
    inline constexpr float RearChevronDesignMaxY = 1076.f;                        // 4 px inside 1080p bottom edge
    inline constexpr float RearRailFootprintDesignY = RearTroughDesignY;          // 1056.f
    inline constexpr float RearRailFootprintDesignH = RearChevronDesignMaxY - RearTroughDesignY; // 20.f (1056..1076)

    // Flush Auto-Show Right Micro-Radar Dock (112x152 @ 1448..1560, 904..1056).
    inline constexpr float DockDesignX = 1448.f;
    inline constexpr float DockDesignY = TourHudLayout::StripDesignY;             // 904.f
    inline constexpr float DockDesignW = 112.f;
    inline constexpr float DockDesignH = TourHudLayout::StripDesignH;             // 152.f
    inline constexpr float DockHeaderDesignH = 20.f;
    inline constexpr float DockCenterDesignX = DockDesignX + DockDesignW * 0.5f;  // 1504.f
    inline constexpr float DockCenterDesignY = DockDesignY + DockHeaderDesignH + 62.f; // 986.f (62 px fwd / 70 px rear)
    inline constexpr float DockPxPerMDesign = 2.55f;

    // Range rings & detection envelope (meters).
    inline constexpr float InnerRingM = 8.f;
    inline constexpr float MidRingM = 16.f;
    inline constexpr float OuterRangeM = 26.f;

    // Dynamic hotspot mapping spans (meters) for [-1, +1] rail bias.
    inline constexpr double RearBeaconLateralSpanM = 8.0;
    inline constexpr double FlankLongitudinalSpanM = 14.0;

    // Auto-show detection envelope & release hysteresis (meters).
    inline constexpr double DetectRearMaxM = 26.0;
    inline constexpr double DetectFrontMaxM = 18.0;
    inline constexpr double DetectLateralMaxM = 14.0;
    inline constexpr double DetectRadialMaxM = 26.0;
    inline constexpr double HysteresisMarginM = 2.5;

    // Smooth auto-show fade & arc response timings (seconds).
    inline constexpr float FadeInDurationS = 0.18f;
    inline constexpr float ReleaseHoldS = 0.15f;
    inline constexpr float FadeOutDurationS = 0.55f;
    inline constexpr float ArcRiseTauS = 0.07f;
    inline constexpr float ArcDecayTauS = 0.18f;
    inline constexpr float BeaconPosTauS = 0.08f;

    // Proximity escalation thresholds (meters & m/s).
    inline constexpr double NearRangeM = 10.0;
    inline constexpr double RapidClosingSpeedMps = 4.0;
    inline constexpr double RapidClosingRangeM = 16.0;
    inline constexpr double SideOverlapLatMaxM = 5.5;
    inline constexpr double SideOverlapLongPadM = 0.6;
    inline constexpr double ImminentBumperGapM = 1.5;
    inline constexpr double ImminentBumperLatMaxM = 3.5;

    // Standing-start post-lights-out low-speed straight-launch desensitization (HUD 2.3A).
    // Suppresses noisy 3-way grid-box alerts during the first 1.5 s straight launch or < 25 km/h
    // while immediately restoring radar if the driver steers laterally (> 10 deg) above 25 km/h.
    inline constexpr double LaunchSuppressDurationS   = 1.5;   // s, post-lights-out launch window
    inline constexpr double LaunchSuppressSpeedKph    = 25.0;  // km/h, low-speed grid launch floor
    inline constexpr double LaunchSuppressMaxSteerDeg = 10.0;  // deg, straight-launch steering tolerance

    inline constexpr double DefaultCarLengthM = 4.68;
    inline constexpr double DefaultCarWidthM = 2.04;

    // Strictly English-only in-race HUD micro-dock header tokens (ZERO CJK under any locale).
    inline constexpr const TCHAR* DockHeaderLabel = TEXT("PROX");
    inline constexpr const TCHAR* DockRangeLabel = TEXT("26M");

    enum class EThreatTier : uint8
    {
        None = 0,
        Approaching = 1, // 10..26 m: Rear Electric Cyan (#38BDF8) / Flank Ice Blue (#7DD3FC @ 45%)
        Closing = 2,     // <= 10 m or rapid rear approach: Warm Amber (#FFAD2E rear / #FF9F1C flank)
        Danger = 3       // side-by-side overlap or imminent bumper (<1.5 m): Signal Red (#FF2430)
    };

    struct FCarPoseInput
    {
        FVector WorldPosCm = FVector::ZeroVector;
        FVector WorldForward = FVector(1.0, 0.0, 0.0);
        FVector WorldVelCmps = FVector::ZeroVector;
        double LengthM = DefaultCarLengthM;
        double WidthM = DefaultCarWidthM;
    };

    struct FRivalBlip
    {
        double ForwardM = 0.0;        // + ahead, - behind (ego-local meters)
        double RightM = 0.0;          // + right, - left (ego-local meters)
        double DistanceM = 0.0;       // 2D center-to-center distance (meters)
        double RelativeYawRad = 0.0;  // + clockwise (turning right relative to ego)
        double ClosingSpeedMps = 0.0; // + closing toward ego
        double LengthM = DefaultCarLengthM;
        double WidthM = DefaultCarWidthM;
        float RimAlpha = 1.0f;        // Smooth edge fade near OuterRangeM
        EThreatTier Tier = EThreatTier::Approaching;
        bool bSideBySide = false;
    };

    struct FDirectionalArc
    {
        EThreatTier Tier = EThreatTier::None;
        float TargetIntensity = 0.f;
        float SmoothedIntensity = 0.f;
        EThreatTier DisplayTier = EThreatTier::None;
    };

    struct FOptionALayoutRects
    {
        FTourHudRect LeftRail;      // Full left rail footprint incl. chevron + trough (design 478..500, 904..1056)
        FTourHudRect LeftRailCore;  // Left LED bar core (design 488..496, 904..1056)
        FTourHudRect RightRail;     // Full right rail footprint incl. trough + chevron (design 1420..1442, 904..1056)
        FTourHudRect RightRailCore; // Right LED bar core (design 1424..1432, 904..1056)
        FTourHudRect RearRail;      // Full rear rail footprint incl. trough + chevron (design 640..1280, 1056..1076)
        FTourHudRect RearRailCore;  // Rear LED bar core (design 640..1280, 1060..1068)
        FTourHudRect MicroDock;     // Flush auto-show right micro-radar dock (design 1448..1560, 904..1056)
    };

    struct FRuntimeState
    {
        bool bEngaged = false;        // Hysteresis latch (true while rival inside entry/hold envelope)
        float Alpha = 0.f;            // Master visibility alpha [0..1]
        float ReleaseHoldTimerS = 0.f;
        double EgoLengthM = DefaultCarLengthM;
        double EgoWidthM = DefaultCarWidthM;
        FDirectionalArc LeftArc;
        FDirectionalArc RightArc;
        FDirectionalArc RearArc;

        // Dynamic rail hotspot & vertical glow bias coordinates in [-1, +1].
        float ClosestRearRightNorm = 0.f;     // -1 = left-rear, 0 = dead-rear, +1 = right-rear
        float ClosestLeftForwardNorm = 0.f;   // -1 = rear-left, 0 = door-to-door, +1 = front-left
        float ClosestRightForwardNorm = 0.f;  // -1 = rear-right, 0 = door-to-door, +1 = front-right
        float ClosestRearDistM = OuterRangeM;
        bool bHasRearThreat = false;
        bool bHasLeftThreat = false;
        bool bHasRightThreat = false;

        TArray<FRivalBlip> Blips;

        bool IsVisible() const { return Alpha > 0.005f; }
        bool HasDangerThreat() const
        {
            return LeftArc.DisplayTier == EThreatTier::Danger
                || RightArc.DisplayTier == EThreatTier::Danger
                || RearArc.DisplayTier == EThreatTier::Danger;
        }

        void Reset()
        {
            bEngaged = false;
            Alpha = 0.f;
            ReleaseHoldTimerS = 0.f;
            EgoLengthM = DefaultCarLengthM;
            EgoWidthM = DefaultCarWidthM;
            LeftArc = {};
            RightArc = {};
            RearArc = {};
            ClosestRearRightNorm = 0.f;
            ClosestLeftForwardNorm = 0.f;
            ClosestRightForwardNorm = 0.f;
            ClosestRearDistM = OuterRangeM;
            bHasRearThreat = false;
            bHasLeftThreat = false;
            bHasRightThreat = false;
            Blips.Reset();
        }
    };

    // Pure 1600x900 Slate-space bounding box contracts (matches TourHudLayout convention).
    UNREALTOUR_API bool IsLaunchRadarSuppressed(
        bool bStandingStartEnabled,
        double RaceElapsedS,
        double FocusSpeedKph,
        double AbsSteerDeg = 0.0);

    UNREALTOUR_API bool ShouldUpdateProximityRadar(
        bool bParticipantCar,
        bool bHudVisible,
        bool bRadarEnabled,
        bool bInMenu,
        bool bSettingsOpen,
        bool bPauseOpen,
        bool bResultsOpen,
        bool bFinishBlocking,
        bool bInspect,
        bool bHasRoute,
        bool bMultiCarSession,
        bool bStartHoldActive,
        bool bSpectateBroadcastActive,
        bool bTvBroadcastCameraActive,
        bool bStandingStartEnabled = false,
        double RaceElapsedS = 999.0,
        double FocusSpeedKph = 999.0,
        double AbsSteerDeg = 0.0);

    UNREALTOUR_API FTourHudRect ComputeRadarRect(
        bool bHudVisible, bool bRadarEnabled,
        bool bInMenu, bool bSettingsOpen, bool bPauseOpen, bool bResultsOpen, bool bInspect);

    UNREALTOUR_API FOptionALayoutRects ComputeOptionALayoutRects(
        bool bHudVisible, bool bRadarEnabled,
        bool bInMenu, bool bSettingsOpen, bool bPauseOpen, bool bResultsOpen, bool bInspect);

    // Pure Option A color escalation & rear sliding-beacon mapping helpers (shared by renderer & tests).
    UNREALTOUR_API FLinearColor ResolveRearRailColor(EThreatTier Tier);
    UNREALTOUR_API FLinearColor ResolveFlankRailColor(EThreatTier Tier);
    UNREALTOUR_API float ComputeRearBeaconCenterDesignX(float ClosestRearRightNorm, float HalfBeaconWidthDesign);

    // Pure world-to-ego-local 2D projection & relative yaw calculation (yaw-wraparound safe).
    UNREALTOUR_API void ProjectRivalToEgoLocal(
        const FCarPoseInput& Focus,
        const FCarPoseInput& Rival,
        double& OutForwardM,
        double& OutRightM,
        double& OutRelativeYawRad,
        double& OutClosingSpeedMps);

    // Pure frame update: projects all rivals, classifies tiers, directional arcs & dynamic
    // beacon offsets, and advances smooth fade-in / hysteresis fade-out state.
    UNREALTOUR_API void UpdateState(
        FRuntimeState& State,
        float Dt,
        bool bAllowed,
        const FCarPoseInput& Focus,
        TArrayView<const FCarPoseInput> Rivals);
}
