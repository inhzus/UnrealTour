#pragma once

#include "CoreMinimal.h"
#include "InputCoreTypes.h"

class APlayerController;
class FCanvas;
namespace TourUI { struct FPanel; }

// Live active input device driving dynamic single-device button prompts across
// Slate menus, Settings, In-Game Pause Menu, and In-Race HUD (Item 219).
enum class ETourInputDevice : uint8
{
    KeyboardMouse = 0,
    Gamepad = 1
};

// AAA graphic button glyph identifiers. Strictly partitioned into Gamepad vs
// Keyboard/Mouse sets so screens never mix prompts from both devices.
enum class ETourGlyph : uint8
{
    // Gamepad Face Buttons (colored circles with specular rim + crisp bold letter)
    PadA = 0,
    PadB,
    PadX,
    PadY,
    // Gamepad Shoulder Bumpers (wide low-profile asymmetric bumper capsules)
    PadLB,
    PadRB,
    // Gamepad Triggers (taller notched/tapered trigger housings with top accent lip)
    PadLT,
    PadRT,
    // Gamepad Sticks, D-Pad & Menu
    PadLS,
    PadRS,
    PadDPad,
    PadStart,

    // Keyboard / Mouse Mechanical Keycaps (crisp 1px rim + 2px bottom key-wall depth)
    KeyEnter,
    KeyEsc,
    KeyTab,
    KeySpace,
    KeyQ,
    KeyE,
    KeyR,
    KeyF,
    KeyG,
    KeyV,
    KeyN,
    KeyH,
    KeyF1,
    KeyLeft,
    KeyRight,
    KeyLeftRight,
    KeyUpDown,
    KeyArrows,
    MouseDrag,

    Count
};

namespace TourInput
{
    // Pure-math active input device state machine (100% unit-testable with zero
    // OS window or hardware dependency).
    struct UNREALTOUR_API FDeviceTracker
    {
        static constexpr float AnalogDeadzone = 0.22f;
        static constexpr float MouseMoveThresholdPx = 6.0f;

        ETourInputDevice ActiveDevice = ETourInputDevice::KeyboardMouse;
        FVector2D MouseAnchorOffset = FVector2D::ZeroVector;
        FVector2D LastMousePos = FVector2D::ZeroVector;
        bool bHasMousePos = false;

        void Reset(ETourInputDevice InitialDevice = ETourInputDevice::KeyboardMouse);
        void SetDevice(ETourInputDevice Device);
        ETourInputDevice GetDevice() const { return ActiveDevice; }

        // Returns true if the active device changed.
        bool NotifyKey(const FKey& Key);
        bool NotifyAnalog(const FKey& Key, float Value);
        bool NotifyMouseClick();
        bool NotifyMouseDelta(const FVector2D& DeltaPx);
        bool NotifyMousePosition(const FVector2D& PosPx);
    };

    struct FPromptItem
    {
        ETourGlyph Glyph = ETourGlyph::PadA;
        ETourGlyph SecondaryGlyph = ETourGlyph::Count;
        FString Label;
        bool bHighlighted = false;
    };

    // Global active input device state (hot-swaps live on real user input).
    // Supports CLI hook -TourInputDevice=gamepad | kbm for deterministic captures & tests.
    UNREALTOUR_API void SetActiveDevice(ETourInputDevice Device);
    UNREALTOUR_API ETourInputDevice GetActiveDevice();
    inline bool IsGamepad() { return GetActiveDevice() == ETourInputDevice::Gamepad; }
    inline bool IsKeyboardMouse() { return GetActiveDevice() == ETourInputDevice::KeyboardMouse; }

    UNREALTOUR_API bool TryParseDevice(const FString& Raw, ETourInputDevice& OutDevice);
    UNREALTOUR_API const TCHAR* DeviceKey(ETourInputDevice Device);
    UNREALTOUR_API void ResetActiveDeviceTracker(ETourInputDevice InitialDevice = ETourInputDevice::KeyboardMouse);

    // Slate IInputProcessor registration + PlayerController fallback sampler so live
    // hardware input AND headless automation injections switch immediately.
    UNREALTOUR_API void EnsureInputPreprocessorRegistered();
    UNREALTOUR_API void SamplePlayerController(const APlayerController* PC);

    // Glyph metadata & measurement.
    UNREALTOUR_API bool IsGamepadGlyph(ETourGlyph Glyph);
    UNREALTOUR_API const TCHAR* GlyphTextToken(ETourGlyph Glyph);
    UNREALTOUR_API FVector2D MeasureGlyphSlate(ETourGlyph Glyph, float Scale = 1.f);

    // Slate vector / rounded-box glyph renderer (1600x900 safe frame; pass Scale = 5/6
    // when drawing inside 1920x1080 HUD/Pause design-coordinate panels).
    UNREALTOUR_API void DrawGlyphSlate(
        const TourUI::FPanel& Panel,
        ETourGlyph Glyph,
        float CenterX,
        float CenterY,
        float Scale = 1.f,
        bool bOnLightSurface = false,
        bool bHighlighted = false,
        int32 Depth = 2);

    // Matching Canvas HUD glyph renderer for FCanvas / UCanvas callers.
    UNREALTOUR_API void DrawGlyphCanvas(
        FCanvas* Canvas,
        ETourGlyph Glyph,
        float CenterX,
        float CenterY,
        float Scale = 1.f,
        bool bOnLightSurface = false,
        bool bHighlighted = false);

    // Inline prompt item & horizontal prompt-strip layout helpers (zero text walls).
    UNREALTOUR_API float MeasurePromptItemSlate(
        const TourUI::FPanel& Panel,
        const FPromptItem& Item,
        float FontSize = 11.f,
        float GlyphScale = 0.88f);

    UNREALTOUR_API float DrawPromptItemSlate(
        const TourUI::FPanel& Panel,
        const FPromptItem& Item,
        float LeftX,
        float CenterY,
        FLinearColor TextColor,
        float FontSize = 11.f,
        float GlyphScale = 0.88f,
        bool bOnLightSurface = false,
        int32 Depth = 2);

    UNREALTOUR_API float DrawPromptStripSlate(
        const TourUI::FPanel& Panel,
        TArrayView<const FPromptItem> Items,
        float LeftX,
        float CenterY,
        float MaxWidth,
        FLinearColor TextColor,
        float FontSize = 11.f,
        float GlyphScale = 0.88f,
        float ItemGap = 16.f,
        bool bCenterInMaxWidth = false,
        bool bOnLightSurface = false,
        int32 Depth = 2);

    // Single-source-of-truth contextual prompt builders & device-specific text helpers
    // (shared by Menu/Settings/Pause/HUD renderers and automated zero-mixing tests).
    UNREALTOUR_API TArray<FPromptItem> BuildMenuFooterItems(int32 PageIndex, bool bMultiTrack, ETourInputDevice Device);
    UNREALTOUR_API TArray<FPromptItem> BuildSettingsFooterItems(bool bInMenu, bool bIsCredits, ETourInputDevice Device,
        bool bIsBindings = false, bool bBindingsGamepadView = true);
    UNREALTOUR_API TArray<FPromptItem> BuildPauseFooterItems(ETourInputDevice Device);
    UNREALTOUR_API TArray<FPromptItem> BuildQuitConfirmFooterItems(ETourInputDevice Device);
    UNREALTOUR_API TArray<FPromptItem> BuildRaceResultsFooterItems(ETourInputDevice Device);
    UNREALTOUR_API TArray<FPromptItem> BuildAILineupFooterItems(ETourInputDevice Device);

    UNREALTOUR_API FString SettingsDefaultHint(bool bDirty, ETourInputDevice Device);
    UNREALTOUR_API FString SettingsResetStagedStatus(ETourInputDevice Device);
    UNREALTOUR_API FString PauseFooterHintText(ETourInputDevice Device);
    UNREALTOUR_API FString RecoverToTrackHintText(ETourInputDevice Device);
    UNREALTOUR_API FString QuitConfirmFooterText(ETourInputDevice Device);
    UNREALTOUR_API FString RaceResultsFooterText(ETourInputDevice Device);
    UNREALTOUR_API FString AILineupFooterText(ETourInputDevice Device);
}
