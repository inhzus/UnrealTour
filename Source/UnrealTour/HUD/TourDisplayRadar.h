#pragma once

#include "CoreMinimal.h"
#include "../TourDisplay.h"

// =========================================================================
// Bot Item 318: GT7-Style Racing Proximity Radar
// Pure car-local projection, alert tier escalation, directional warning arcs,
// and smooth auto-show / fade-out hysteresis state machine.
// Zero UObject / World / physics dependencies so unit tests exercise exact
// runtime math deterministically.
// =========================================================================
namespace TourRadar
{
    // 1920x1080 design-space placement: dead-center horizontally (x=960),
    // cleanly above the unified 920x152 bottom instrument strip (y=904..1056)
    // with 20 px clearance (bounding box y=668..884, x=852..1068).
    inline constexpr float CenterDesignX = 960.f;
    inline constexpr float CenterDesignY = 776.f;
    inline constexpr float DialRadiusDesign = 100.f;      // 26 m outer perimeter ring
    inline constexpr float OuterHaloRadiusDesign = 108.f; // Includes outer directional glow halo
    inline constexpr float InnerRingM = 8.f;
    inline constexpr float MidRingM = 16.f;
    inline constexpr float OuterRangeM = 26.f;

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

    // GT7 proximity escalation thresholds (meters & m/s).
    inline constexpr double NearRangeM = 10.0;
    inline constexpr double RapidClosingSpeedMps = 4.0;
    inline constexpr double RapidClosingRangeM = 16.0;
    inline constexpr double SideOverlapLatMaxM = 5.5;
    inline constexpr double SideOverlapLongPadM = 0.6;
    inline constexpr double ImminentBumperGapM = 1.5;
    inline constexpr double ImminentBumperLatMaxM = 3.5;

    inline constexpr double DefaultCarLengthM = 4.68;
    inline constexpr double DefaultCarWidthM = 2.04;

    enum class EThreatTier : uint8
    {
        None = 0,
        Approaching = 1, // > 10 m up to outer range: crisp cool white/silver
        Closing = 2,     // <= 10 m or rapid closing from behind: warm amber
        Danger = 3       // side-by-side overlap or imminent bumper danger: vivid GT7 red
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
            Blips.Reset();
        }
    };

    // Pure 1600x900 Slate-space bounding box contract (matches TourHudLayout convention).
    UNREALTOUR_API FTourHudRect ComputeRadarRect(
        bool bHudVisible, bool bRadarEnabled,
        bool bInMenu, bool bSettingsOpen, bool bPauseOpen, bool bResultsOpen, bool bInspect);

    // Pure world-to-ego-local 2D projection & relative yaw calculation (yaw-wraparound safe).
    UNREALTOUR_API void ProjectRivalToEgoLocal(
        const FCarPoseInput& Focus,
        const FCarPoseInput& Rival,
        double& OutForwardM,
        double& OutRightM,
        double& OutRelativeYawRad,
        double& OutClosingSpeedMps);

    // Pure frame update: projects all rivals, classifies GT7 tiers & directional arcs,
    // and advances smooth fade-in / hysteresis fade-out state.
    UNREALTOUR_API void UpdateState(
        FRuntimeState& State,
        float Dt,
        bool bAllowed,
        const FCarPoseInput& Focus,
        TArrayView<const FCarPoseInput> Rivals);
}
