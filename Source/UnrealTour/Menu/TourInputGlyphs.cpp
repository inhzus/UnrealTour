#include "TourInputGlyphs.h"
#include "TourLocalization.h"
#include "../HUD/TourDisplayInternal.h"
#include "CanvasItem.h"
#include "CanvasTypes.h"
#include "RenderUtils.h"
#include "Framework/Application/IInputProcessor.h"
#include "Framework/Application/SlateApplication.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/PlayerInput.h"
#include "Misc/CommandLine.h"
#include "Misc/CoreDelegates.h"
#include "Misc/Parse.h"
#include <atomic>

namespace TourInput
{
namespace
{
    FDeviceTracker GTracker;
    std::atomic<uint8> GActiveDeviceAtomic{static_cast<uint8>(ETourInputDevice::KeyboardMouse)};
    bool GCliInitialized = false;
    bool GCliLocked = false;

    void PublishTrackerDevice()
    {
        GActiveDeviceAtomic.store(static_cast<uint8>(GTracker.GetDevice()), std::memory_order_relaxed);
    }

    void EnsureCliInitialized()
    {
        if (GCliInitialized) return;
        GCliInitialized = true;
        FString Raw;
        if (FParse::Value(FCommandLine::Get(), TEXT("TourInputDevice="), Raw) && !Raw.IsEmpty())
        {
            ETourInputDevice Parsed = ETourInputDevice::KeyboardMouse;
            if (TryParseDevice(Raw, Parsed))
            {
                GTracker.SetDevice(Parsed);
                PublishTrackerDevice();
                // Lock ambient OS jitter when an explicit CLI device was requested for captures/tests.
                GCliLocked = true;
            }
        }
    }

    bool IsKeyboardKey(const FKey& Key)
    {
        if (!Key.IsValid()) return false;
        if (Key.IsGamepadKey() || Key.IsMouseButton() || Key.IsTouch() || Key.IsGesture()) return false;
        if (Key == EKeys::MouseX || Key == EKeys::MouseY || Key == EKeys::Mouse2D ||
            Key == EKeys::MouseWheelAxis || Key == EKeys::Invalid)
        {
            return false;
        }
        return true;
    }

    class FTourSlateInputPreprocessor final : public IInputProcessor
    {
    public:
        virtual void Tick(const float, FSlateApplication&, TSharedRef<ICursor>) override {}

        virtual bool HandleKeyDownEvent(FSlateApplication&, const FKeyEvent& InKeyEvent) override
        {
            EnsureCliInitialized();
            if (!GCliLocked)
            {
                if (GTracker.NotifyKey(InKeyEvent.GetKey()))
                {
                    PublishTrackerDevice();
                }
            }
            return false;
        }

        virtual bool HandleAnalogInputEvent(FSlateApplication&, const FAnalogInputEvent& InAnalogInputEvent) override
        {
            EnsureCliInitialized();
            if (!GCliLocked)
            {
                if (GTracker.NotifyAnalog(InAnalogInputEvent.GetKey(), InAnalogInputEvent.GetAnalogValue()))
                {
                    PublishTrackerDevice();
                }
            }
            return false;
        }

        virtual bool HandleMouseMoveEvent(FSlateApplication&, const FPointerEvent& MouseEvent) override
        {
            EnsureCliInitialized();
            if (!GCliLocked)
            {
                const FVector2D Delta = MouseEvent.GetCursorDelta();
                if (!Delta.IsNearlyZero())
                {
                    if (GTracker.NotifyMouseDelta(Delta))
                    {
                        PublishTrackerDevice();
                    }
                }
            }
            return false;
        }

        virtual bool HandleMouseButtonDownEvent(FSlateApplication&, const FPointerEvent&) override
        {
            EnsureCliInitialized();
            if (!GCliLocked)
            {
                if (GTracker.NotifyMouseClick())
                {
                    PublishTrackerDevice();
                }
            }
            return false;
        }

        virtual bool HandleMouseButtonDoubleClickEvent(FSlateApplication&, const FPointerEvent&) override
        {
            EnsureCliInitialized();
            if (!GCliLocked)
            {
                if (GTracker.NotifyMouseClick())
                {
                    PublishTrackerDevice();
                }
            }
            return false;
        }

        virtual bool HandleMouseWheelOrGestureEvent(FSlateApplication&, const FPointerEvent&, const FPointerEvent*) override
        {
            EnsureCliInitialized();
            if (!GCliLocked)
            {
                if (GTracker.NotifyMouseClick())
                {
                    PublishTrackerDevice();
                }
            }
            return false;
        }
    };

    TSharedPtr<FTourSlateInputPreprocessor> GInputPreprocessor;

    void UnregisterInputPreprocessor()
    {
        if (GInputPreprocessor.IsValid())
        {
            if (FSlateApplication::IsInitialized())
            {
                FSlateApplication::Get().UnregisterInputPreProcessor(GInputPreprocessor);
            }
            GInputPreprocessor.Reset();
        }
    }

    // Visual palette for AAA motorsport button glyphs (dark-glass theme).
    using C = TourUI::C;
    using V = TourUI::V;

    struct FFaceColors
    {
        C Fill;
        C Rim;
        C Letter;
        const TCHAR* Text;
    };

    FFaceColors GetFaceButtonColors(ETourGlyph Glyph)
    {
        switch (Glyph)
        {
            case ETourGlyph::PadA:
                // Emerald Green (#15803D rich fill + #4ADE80 vibrant ring + pure white A)
                return {TourUI::RGB(0x147a3b, 0.98f), TourUI::RGB(0x4ade80, 1.f), TourUI::RGB(0xffffff, 1.f), TEXT("A")};
            case ETourGlyph::PadB:
                // Crimson Red (#B91C1C rich fill + #F87171 vibrant ring + pure white B)
                return {TourUI::RGB(0xb41d24, 0.98f), TourUI::RGB(0xf87171, 1.f), TourUI::RGB(0xffffff, 1.f), TEXT("B")};
            case ETourGlyph::PadX:
                // Cobalt Blue (#1D4ED8 rich fill + #60A5FA vibrant ring + pure white X)
                return {TourUI::RGB(0x1d4ed8, 0.98f), TourUI::RGB(0x60a5fa, 1.f), TourUI::RGB(0xffffff, 1.f), TEXT("X")};
            case ETourGlyph::PadY:
            default:
                // Amber Gold (#B45309 rich fill + #FBBF24 vibrant ring + pure white Y)
                return {TourUI::RGB(0xb45309, 0.98f), TourUI::RGB(0xfbbf24, 1.f), TourUI::RGB(0xffffff, 1.f), TEXT("Y")};
        }
    }

    const TCHAR* KeycapDisplayLabel(ETourGlyph Glyph)
    {
        switch (Glyph)
        {
            case ETourGlyph::KeyEnter: return TEXT("ENTER");
            case ETourGlyph::KeyEsc:   return TEXT("ESC");
            case ETourGlyph::KeyTab:   return TEXT("TAB");
            case ETourGlyph::KeySpace: return TEXT("SPACE");
            case ETourGlyph::KeyQ:     return TEXT("Q");
            case ETourGlyph::KeyE:     return TEXT("E");
            case ETourGlyph::KeyR:     return TEXT("R");
            case ETourGlyph::KeyF:     return TEXT("F");
            case ETourGlyph::KeyG:     return TEXT("G");
            case ETourGlyph::KeyV:     return TEXT("V");
            case ETourGlyph::KeyN:     return TEXT("N");
            case ETourGlyph::KeyH:     return TEXT("H");
            case ETourGlyph::KeyF1:    return TEXT("F1");
            default:                   return TEXT("");
        }
    }

    void DrawCanvasRoundedRect(FCanvas* Canvas, float X, float Y, float W, float H, const FLinearColor& Fill, const FLinearColor& Border, float BorderW = 1.5f)
    {
        if (!Canvas) return;
        FCanvasTileItem Tile(FVector2D(X, Y), FVector2D(W, H), Fill);
        Tile.BlendMode = SE_BLEND_Translucent;
        Canvas->DrawItem(Tile);

        if (Border.A > 0.01f && BorderW > 0.f)
        {
            auto Line = [&](float X0, float Y0, float X1, float Y1)
            {
                FCanvasLineItem L(FVector2D(X0, Y0), FVector2D(X1, Y1));
                L.SetColor(Border);
                L.LineThickness = BorderW;
                Canvas->DrawItem(L);
            };
            Line(X, Y, X + W, Y);
            Line(X + W, Y, X + W, Y + H);
            Line(X + W, Y + H, X, Y + H);
            Line(X, Y + H, X, Y);
        }
    }

    void DrawCanvasCenteredText(FCanvas* Canvas, float Cx, float Cy, const FString& Str, float FontPt, const FLinearColor& Color)
    {
        if (!Canvas || Str.IsEmpty()) return;
        const FSlateFontInfo FontInfo = TourLoc::MakeCanvasFontInfo(FontPt, true);
        FCanvasTextItem Item(FVector2D(Cx, Cy), FText::FromString(Str), FontInfo, Color);
        Item.bCentreX = true;
        Item.bCentreY = true;
        Item.EnableShadow(FLinearColor(0.f, 0.f, 0.f, 0.45f), FVector2D(0.f, 1.f));
        Canvas->DrawItem(Item);
    }
}

void FDeviceTracker::Reset(ETourInputDevice InitialDevice)
{
    ActiveDevice = InitialDevice;
    MouseAnchorOffset = FVector2D::ZeroVector;
    LastMousePos = FVector2D::ZeroVector;
    bHasMousePos = false;
}

void FDeviceTracker::SetDevice(ETourInputDevice Device)
{
    ActiveDevice = Device;
    MouseAnchorOffset = FVector2D::ZeroVector;
}

bool FDeviceTracker::NotifyKey(const FKey& Key)
{
    if (!Key.IsValid()) return false;
    if (Key.IsGamepadKey())
    {
        const bool bChanged = (ActiveDevice != ETourInputDevice::Gamepad);
        ActiveDevice = ETourInputDevice::Gamepad;
        MouseAnchorOffset = FVector2D::ZeroVector;
        return bChanged;
    }
    if (Key.IsMouseButton() || IsKeyboardKey(Key))
    {
        const bool bChanged = (ActiveDevice != ETourInputDevice::KeyboardMouse);
        ActiveDevice = ETourInputDevice::KeyboardMouse;
        MouseAnchorOffset = FVector2D::ZeroVector;
        return bChanged;
    }
    return false;
}

bool FDeviceTracker::NotifyAnalog(const FKey& Key, float Value)
{
    if (!Key.IsValid() || !Key.IsGamepadKey()) return false;
    if (FMath::Abs(Value) > AnalogDeadzone)
    {
        const bool bChanged = (ActiveDevice != ETourInputDevice::Gamepad);
        ActiveDevice = ETourInputDevice::Gamepad;
        MouseAnchorOffset = FVector2D::ZeroVector;
        return bChanged;
    }
    return false;
}

bool FDeviceTracker::NotifyMouseClick()
{
    const bool bChanged = (ActiveDevice != ETourInputDevice::KeyboardMouse);
    ActiveDevice = ETourInputDevice::KeyboardMouse;
    MouseAnchorOffset = FVector2D::ZeroVector;
    return bChanged;
}

bool FDeviceTracker::NotifyMouseDelta(const FVector2D& DeltaPx)
{
    if (!FMath::IsFinite(DeltaPx.X) || !FMath::IsFinite(DeltaPx.Y)) return false;
    if (ActiveDevice == ETourInputDevice::KeyboardMouse)
    {
        MouseAnchorOffset = FVector2D::ZeroVector;
        return false;
    }
    // Displacement from anchor rejects desk vibration (+/-1..2 px) while immediately
    // switching on any intentional >6 px pointer swipe.
    MouseAnchorOffset += DeltaPx;
    if (MouseAnchorOffset.Size() > double(MouseMoveThresholdPx))
    {
        ActiveDevice = ETourInputDevice::KeyboardMouse;
        MouseAnchorOffset = FVector2D::ZeroVector;
        return true;
    }
    return false;
}

bool FDeviceTracker::NotifyMousePosition(const FVector2D& PosPx)
{
    if (!FMath::IsFinite(PosPx.X) || !FMath::IsFinite(PosPx.Y)) return false;
    if (!bHasMousePos)
    {
        LastMousePos = PosPx;
        bHasMousePos = true;
        return false;
    }
    const FVector2D Delta = PosPx - LastMousePos;
    LastMousePos = PosPx;
    if (Delta.IsNearlyZero()) return false;
    return NotifyMouseDelta(Delta);
}

void SetActiveDevice(ETourInputDevice Device)
{
    EnsureCliInitialized();
    GTracker.SetDevice(Device);
    PublishTrackerDevice();
}

ETourInputDevice GetActiveDevice()
{
    EnsureCliInitialized();
    return GActiveDeviceAtomic.load(std::memory_order_relaxed) == static_cast<uint8>(ETourInputDevice::Gamepad)
        ? ETourInputDevice::Gamepad
        : ETourInputDevice::KeyboardMouse;
}

bool TryParseDevice(const FString& Raw, ETourInputDevice& OutDevice)
{
    const FString Trimmed = Raw.TrimStartAndEnd();
    if (Trimmed.Equals(TEXT("gamepad"), ESearchCase::IgnoreCase) ||
        Trimmed.Equals(TEXT("pad"), ESearchCase::IgnoreCase) ||
        Trimmed.Equals(TEXT("controller"), ESearchCase::IgnoreCase))
    {
        OutDevice = ETourInputDevice::Gamepad;
        return true;
    }
    if (Trimmed.Equals(TEXT("kbm"), ESearchCase::IgnoreCase) ||
        Trimmed.Equals(TEXT("keyboard"), ESearchCase::IgnoreCase) ||
        Trimmed.Equals(TEXT("mouse"), ESearchCase::IgnoreCase) ||
        Trimmed.Equals(TEXT("keyboardmouse"), ESearchCase::IgnoreCase))
    {
        OutDevice = ETourInputDevice::KeyboardMouse;
        return true;
    }
    return false;
}

const TCHAR* DeviceKey(ETourInputDevice Device)
{
    return Device == ETourInputDevice::Gamepad ? TEXT("gamepad") : TEXT("kbm");
}

void ResetActiveDeviceTracker(ETourInputDevice InitialDevice)
{
    GCliInitialized = true;
    GCliLocked = false;
    GTracker.Reset(InitialDevice);
    PublishTrackerDevice();
}

void EnsureInputPreprocessorRegistered()
{
    EnsureCliInitialized();
    if (GInputPreprocessor.IsValid() || !FSlateApplication::IsInitialized()) return;
    GInputPreprocessor = MakeShared<FTourSlateInputPreprocessor>();
    FSlateApplication::Get().RegisterInputPreProcessor(GInputPreprocessor, 0);
    FCoreDelegates::OnPreExit.AddStatic(&UnregisterInputPreprocessor);
}

void SamplePlayerController(const APlayerController* PC)
{
    EnsureCliInitialized();
    EnsureInputPreprocessorRegistered();
    if (!PC || GCliLocked) return;

    auto Pressed = [PC](const FKey& Key) { return PC->WasInputKeyJustPressed(Key); };
    auto RawAxis = [PC](const FKey& Key) -> float
    {
        return PC->PlayerInput ? PC->PlayerInput->GetRawKeyValue(Key) : PC->GetInputAnalogKeyState(Key);
    };

    // 1. Gamepad buttons & analog axes (>0.22 deadzone).
    static const FKey GamepadButtons[] = {
        EKeys::Gamepad_FaceButton_Bottom, EKeys::Gamepad_FaceButton_Right,
        EKeys::Gamepad_FaceButton_Left,   EKeys::Gamepad_FaceButton_Top,
        EKeys::Gamepad_LeftShoulder,      EKeys::Gamepad_RightShoulder,
        EKeys::Gamepad_LeftTrigger,       EKeys::Gamepad_RightTrigger,
        EKeys::Gamepad_DPad_Up,           EKeys::Gamepad_DPad_Down,
        EKeys::Gamepad_DPad_Left,         EKeys::Gamepad_DPad_Right,
        EKeys::Gamepad_Special_Right,     EKeys::Gamepad_Special_Left,
        EKeys::Gamepad_LeftThumbstick,    EKeys::Gamepad_RightThumbstick
    };
    for (const FKey& K : GamepadButtons)
    {
        if (Pressed(K))
        {
            if (GTracker.NotifyKey(K)) PublishTrackerDevice();
            return;
        }
    }

    static const FKey GamepadAxes[] = {
        EKeys::Gamepad_LeftX, EKeys::Gamepad_LeftY,
        EKeys::Gamepad_RightX, EKeys::Gamepad_RightY,
        EKeys::Gamepad_LeftTriggerAxis, EKeys::Gamepad_RightTriggerAxis
    };
    for (const FKey& Axis : GamepadAxes)
    {
        const float Val = RawAxis(Axis);
        if (FMath::Abs(Val) > FDeviceTracker::AnalogDeadzone)
        {
            if (GTracker.NotifyAnalog(Axis, Val)) PublishTrackerDevice();
            return;
        }
    }

    // 2. Keyboard keys & mouse buttons.
    static const FKey KbmKeys[] = {
        EKeys::LeftMouseButton, EKeys::RightMouseButton, EKeys::MiddleMouseButton,
        EKeys::MouseScrollUp, EKeys::MouseScrollDown,
        EKeys::Enter, EKeys::SpaceBar, EKeys::Escape, EKeys::Tab,
        EKeys::Up, EKeys::Down, EKeys::Left, EKeys::Right,
        EKeys::W, EKeys::A, EKeys::S, EKeys::D,
        EKeys::Q, EKeys::E, EKeys::R, EKeys::F, EKeys::V, EKeys::N, EKeys::H, EKeys::G, EKeys::M, EKeys::C, EKeys::Y, EKeys::L,
        EKeys::LeftBracket, EKeys::RightBracket, EKeys::PageUp, EKeys::PageDown,
        EKeys::One, EKeys::Two, EKeys::Three, EKeys::F1, EKeys::LeftShift, EKeys::LeftControl
    };
    for (const FKey& K : KbmKeys)
    {
        if (Pressed(K))
        {
            if (GTracker.NotifyKey(K)) PublishTrackerDevice();
            return;
        }
    }

    // 3. Meaningful cursor movement (>6 px cumulative displacement when cursor is visible).
    if (PC->bShowMouseCursor)
    {
        float MX = 0.f, MY = 0.f;
        if (PC->GetMousePosition(MX, MY))
        {
            if (GTracker.NotifyMousePosition(FVector2D(MX, MY)))
            {
                PublishTrackerDevice();
            }
        }
    }
}

bool IsGamepadGlyph(ETourGlyph Glyph)
{
    return uint8(Glyph) <= uint8(ETourGlyph::PadStart);
}

const TCHAR* GlyphTextToken(ETourGlyph Glyph)
{
    switch (Glyph)
    {
        case ETourGlyph::PadA:        return TEXT("A");
        case ETourGlyph::PadB:        return TEXT("B");
        case ETourGlyph::PadX:        return TEXT("X");
        case ETourGlyph::PadY:        return TEXT("Y");
        case ETourGlyph::PadLB:       return TEXT("LB");
        case ETourGlyph::PadRB:       return TEXT("RB");
        case ETourGlyph::PadLT:       return TEXT("LT");
        case ETourGlyph::PadRT:       return TEXT("RT");
        case ETourGlyph::PadLS:       return TEXT("LS");
        case ETourGlyph::PadRS:       return TEXT("RS");
        case ETourGlyph::PadDPad:     return TEXT("D-PAD");
        case ETourGlyph::PadStart:    return TEXT("START");
        case ETourGlyph::KeyEnter:    return TEXT("ENTER");
        case ETourGlyph::KeyEsc:      return TEXT("ESC");
        case ETourGlyph::KeyTab:      return TEXT("TAB");
        case ETourGlyph::KeySpace:    return TEXT("SPACE");
        case ETourGlyph::KeyQ:        return TEXT("Q");
        case ETourGlyph::KeyE:        return TEXT("E");
        case ETourGlyph::KeyR:        return TEXT("R");
        case ETourGlyph::KeyF:        return TEXT("F");
        case ETourGlyph::KeyG:        return TEXT("G");
        case ETourGlyph::KeyV:        return TEXT("V");
        case ETourGlyph::KeyN:        return TEXT("N");
        case ETourGlyph::KeyH:        return TEXT("H");
        case ETourGlyph::KeyF1:       return TEXT("F1");
        case ETourGlyph::KeyLeft:     return TEXT("LEFT");
        case ETourGlyph::KeyRight:    return TEXT("RIGHT");
        case ETourGlyph::KeyLeftRight:return TEXT("LEFT/RIGHT");
        case ETourGlyph::KeyUpDown:   return TEXT("UP/DOWN");
        case ETourGlyph::KeyArrows:   return TEXT("ARROWS");
        case ETourGlyph::MouseDrag:   return TEXT("MOUSE");
        default:                      return TEXT("");
    }
}

FVector2D MeasureGlyphSlate(ETourGlyph Glyph, float Scale)
{
    const float S = FMath::Max(0.4f, Scale);
    switch (Glyph)
    {
        case ETourGlyph::PadA:
        case ETourGlyph::PadB:
        case ETourGlyph::PadX:
        case ETourGlyph::PadY:
            return FVector2D(22.f * S, 22.f * S);
        case ETourGlyph::PadLB:
        case ETourGlyph::PadRB:
            return FVector2D(36.f * S, 20.f * S);
        case ETourGlyph::PadLT:
        case ETourGlyph::PadRT:
            return FVector2D(28.f * S, 24.f * S);
        case ETourGlyph::PadLS:
        case ETourGlyph::PadRS:
        case ETourGlyph::PadDPad:
            return FVector2D(23.f * S, 23.f * S);
        case ETourGlyph::PadStart:
            return FVector2D(44.f * S, 20.f * S);
        case ETourGlyph::KeyEnter:
            return FVector2D(48.f * S, 22.f * S);
        case ETourGlyph::KeySpace:
            return FVector2D(50.f * S, 22.f * S);
        case ETourGlyph::KeyEsc:
        case ETourGlyph::KeyTab:
            return FVector2D(34.f * S, 22.f * S);
        case ETourGlyph::KeyF1:
            return FVector2D(28.f * S, 22.f * S);
        case ETourGlyph::KeyQ:
        case ETourGlyph::KeyE:
        case ETourGlyph::KeyR:
        case ETourGlyph::KeyF:
        case ETourGlyph::KeyG:
        case ETourGlyph::KeyV:
        case ETourGlyph::KeyN:
        case ETourGlyph::KeyH:
        case ETourGlyph::KeyLeft:
        case ETourGlyph::KeyRight:
            return FVector2D(23.f * S, 22.f * S);
        case ETourGlyph::KeyLeftRight:
        case ETourGlyph::KeyUpDown:
            return FVector2D(34.f * S, 22.f * S);
        case ETourGlyph::KeyArrows:
            return FVector2D(30.f * S, 22.f * S);
        case ETourGlyph::MouseDrag:
            return FVector2D(24.f * S, 24.f * S);
        default:
            return FVector2D(22.f * S, 22.f * S);
    }
}

void DrawGlyphSlate(
    const TourUI::FPanel& Panel,
    ETourGlyph Glyph,
    float CenterX,
    float CenterY,
    float Scale,
    bool bOnLightSurface,
    bool bHighlighted,
    int32 Depth)
{
    const float S = FMath::Max(0.4f, Scale);
    const FVector2D Size = MeasureGlyphSlate(Glyph, S);
    const float W = float(Size.X);
    const float H = float(Size.Y);
    const float Left = CenterX - W * 0.5f;
    const float Top = CenterY - H * 0.5f;

    auto DrawCenteredGlyphText = [&](const TCHAR* Str, float PtSize, C Color, float OffsetY = 0.f)
    {
        if (!Str || !*Str) return;
        const FSlateFontInfo Font = TourLoc::MakeSlateFont(FMath::Max(6.5f, PtSize), FName(TEXT("Bold")));
        const FVector2D Ext = Panel.Measure->Measure(Str, Font);
        FSlateDrawElement::MakeText(
            Panel.List,
            Panel.Z + Depth + 3,
            Panel.At(CenterX - float(Ext.X) * 0.5f, CenterY + OffsetY - float(Ext.Y) * 0.5f, float(Ext.X), float(Ext.Y)),
            Str,
            Font,
            ESlateDrawEffect::None,
            Color);
    };

    // 1. Colored circular Gamepad Face Buttons (A / B / X / Y).
    if (Glyph == ETourGlyph::PadA || Glyph == ETourGlyph::PadB ||
        Glyph == ETourGlyph::PadX || Glyph == ETourGlyph::PadY)
    {
        const FFaceColors FC = GetFaceButtonColors(Glyph);
        const float R = W * 0.5f;
        // Grounded drop shadow (or dark halo bezel on bright Lime/White CTA buttons).
        if (bOnLightSurface)
        {
            Panel.BoxF(Left - 1.5f * S, Top - 1.5f * S, W + 3.f * S, H + 3.f * S,
                TourUI::RGB(0x09101a, 0.92f), R + 1.5f * S, Depth);
        }
        else
        {
            Panel.BoxF(Left, Top + 1.4f * S, W, H, TourUI::RGB(0x000000, 0.48f), R, Depth);
        }
        // Main vibrant colored circular disc with bright specular rim.
        const C RimCol = bHighlighted ? TourUI::MenuA2::InkPrimary : FC.Rim;
        Panel.StrokeBoxF(Left, Top, W, H, FC.Fill, R, RimCol, FMath::Max(1.25f, 1.65f * S), Depth + 1);
        // Subtle top inner glass specular sheen.
        Panel.BoxF(CenterX - W * 0.28f, Top + 2.2f * S, W * 0.56f, FMath::Max(1.2f, 2.0f * S),
            TourUI::RGB(0xffffff, 0.24f), 1.5f * S, Depth + 2);
        // Crisp centered letter.
        DrawCenteredGlyphText(FC.Text, 11.2f * S, FC.Letter, -0.3f * S);
        return;
    }

    // 2. Shaped Gamepad Shoulder Bumpers (LB / RB — wide low-profile asymmetric capsules).
    if (Glyph == ETourGlyph::PadLB || Glyph == ETourGlyph::PadRB)
    {
        const bool bLeft = (Glyph == ETourGlyph::PadLB);
        const FVector4 Radii = bLeft
            ? FVector4(8.f * S, 2.f * S, 2.f * S, 2.f * S)
            : FVector4(2.f * S, 8.f * S, 2.f * S, 2.f * S);
        const C Fill = TourUI::RGB(0x181f2b, 0.96f);
        const C Border = bHighlighted ? TourUI::MenuA2::CrimsonHi : TourUI::RGB(0xffffff, 0.28f);
        Panel.RoundedBox4(Left, Top + 1.4f * S, W, H, TourUI::RGB(0x05080d, 0.72f), Radii,
            TourUI::RGB(0x000000, 0.f), 0.f, Depth);
        Panel.RoundedBox4(Left, Top, W, H, Fill, Radii, Border, FMath::Max(1.f, 1.2f * S), Depth + 1);
        DrawCenteredGlyphText(bLeft ? TEXT("LB") : TEXT("RB"), 9.8f * S,
            bHighlighted ? TourUI::MenuA2::InkPrimary : TourUI::MenuA2::InkPrimary, 0.2f * S);
        return;
    }

    // 3. Shaped Gamepad Triggers (LT / RT — taller notched/angled trigger silhouette + brass lip bar).
    if (Glyph == ETourGlyph::PadLT || Glyph == ETourGlyph::PadRT)
    {
        const bool bLeft = (Glyph == ETourGlyph::PadLT);
        const FVector4 OuterRadii = bLeft
            ? FVector4(9.f * S, 2.f * S, 4.f * S, 2.f * S)
            : FVector4(2.f * S, 9.f * S, 2.f * S, 4.f * S);
        const C Fill = TourUI::RGB(0x121720, 0.97f);
        const C Border = bHighlighted ? TourUI::MenuA2::CrimsonHi : TourUI::RGB(0xffffff, 0.28f);
        const C LipAccent = bHighlighted ? TourUI::MenuA2::CrimsonHi : TourUI::MenuA2::Brass;

        Panel.RoundedBox4(Left, Top + 1.6f * S, W, H, TourUI::RGB(0x04070c, 0.78f), OuterRadii,
            TourUI::RGB(0x000000, 0.f), 0.f, Depth);
        Panel.RoundedBox4(Left, Top, W, H, Fill, OuterRadii, Border, FMath::Max(1.1f, 1.25f * S), Depth + 1);
        const float LipW = W * 0.56f;
        const float LipX = bLeft ? (Left + W * 0.32f) : (Left + W * 0.12f);
        Panel.BoxF(LipX, Top + 2.0f * S, LipW, FMath::Max(1.6f, 2.0f * S), LipAccent, 1.f * S, Depth + 2);
        DrawCenteredGlyphText(bLeft ? TEXT("LT") : TEXT("RT"), 9.6f * S,
            TourUI::MenuA2::InkPrimary, 1.5f * S);
        return;
    }

    // 4. Gamepad Thumbsticks (LS / RS — concentric machined circular stick cap).
    if (Glyph == ETourGlyph::PadLS || Glyph == ETourGlyph::PadRS)
    {
        const float R = W * 0.5f;
        const C RimCol = bHighlighted ? TourUI::MenuA2::CrimsonHi : TourUI::RGB(0xffffff, 0.28f);
        Panel.BoxF(Left, Top + 1.4f * S, W, H, TourUI::RGB(0x000000, 0.50f), R, Depth);
        Panel.StrokeBoxF(Left, Top, W, H, TourUI::RGB(0x181f2b, 0.96f), R, RimCol, FMath::Max(1.f, 1.25f * S), Depth + 1);
        const float Inset = 2.8f * S;
        Panel.StrokeBoxF(Left + Inset, Top + Inset, W - Inset * 2.f, H - Inset * 2.f,
            TourUI::RGB(0x0d1118, 0.96f), R - Inset, TourUI::RGB(0xffffff, 0.14f), 1.f, Depth + 2);
        DrawCenteredGlyphText(Glyph == ETourGlyph::PadLS ? TEXT("LS") : TEXT("RS"), 8.8f * S,
            TourUI::MenuA2::InkPrimary, 0.f);
        return;
    }

    // 5. Gamepad D-Pad (machined circular socket + crisp vector '+' cross).
    if (Glyph == ETourGlyph::PadDPad)
    {
        const float R = W * 0.5f;
        const C RimCol = bHighlighted ? TourUI::MenuA2::CrimsonHi : TourUI::RGB(0xffffff, 0.26f);
        Panel.BoxF(Left, Top + 1.4f * S, W, H, TourUI::RGB(0x000000, 0.48f), R, Depth);
        Panel.StrokeBoxF(Left, Top, W, H, TourUI::RGB(0x141a24, 0.96f), R, RimCol, FMath::Max(1.f, 1.2f * S), Depth + 1);
        const C CrossCol = TourUI::MenuA2::InkPrimary;
        const float ArmLen = W * 0.58f;
        const float ArmThick = FMath::Max(3.f, 4.2f * S);
        Panel.BoxF(CenterX - ArmLen * 0.5f, CenterY - ArmThick * 0.5f, ArmLen, ArmThick, CrossCol, 1.f * S, Depth + 2);
        Panel.BoxF(CenterX - ArmThick * 0.5f, CenterY - ArmLen * 0.5f, ArmThick, ArmLen, CrossCol, 1.f * S, Depth + 2);
        Panel.BoxF(CenterX - 1.5f * S, CenterY - 1.5f * S, 3.f * S, 3.f * S, TourUI::RGB(0x0a0d13, 0.72f), 1.5f * S, Depth + 3);
        return;
    }

    // 6. Gamepad START machined badge.
    if (Glyph == ETourGlyph::PadStart)
    {
        const float R = 2.5f * S;
        const C RimCol = bHighlighted ? TourUI::MenuA2::CrimsonHi : TourUI::RGB(0xffffff, 0.26f);
        Panel.BoxF(Left, Top + 1.4f * S, W, H, TourUI::RGB(0x000000, 0.50f), R, Depth);
        Panel.StrokeBoxF(Left, Top, W, H, TourUI::RGB(0x181f2b, 0.96f), R, RimCol, FMath::Max(1.f, 1.2f * S), Depth + 1);
        DrawCenteredGlyphText(TEXT("START"), 8.6f * S, TourUI::MenuA2::InkPrimary, 0.1f * S);
        return;
    }

    // 7. Mouse Drag Orbit Icon (clean monochrome machined mouse silhouette + side drag chevrons).
    if (Glyph == ETourGlyph::MouseDrag)
    {
        const float MW = 13.f * S;
        const float MH = 19.f * S;
        const float MX = CenterX - MW * 0.5f;
        const float MY = CenterY - MH * 0.5f;
        const C RimCol = bHighlighted ? TourUI::MenuA2::CrimsonHi : TourUI::RGB(0xffffff, 0.42f);
        Panel.BoxF(MX, MY + 1.2f * S, MW, MH, TourUI::RGB(0x000000, 0.45f), MW * 0.48f, Depth);
        Panel.StrokeBoxF(MX, MY, MW, MH, TourUI::RGB(0x181f2b, 0.96f), MW * 0.48f, RimCol, FMath::Max(1.f, 1.2f * S), Depth + 1);
        Panel.BoxF(CenterX - 1.1f * S, MY + 3.6f * S, 2.2f * S, 4.4f * S,
            bHighlighted ? TourUI::MenuA2::CrimsonHi : TourUI::MenuA2::Brass, 1.1f * S, Depth + 2);
        Panel.Path({V(MX + 1.5f * S, MY + 9.2f * S), V(MX + MW - 1.5f * S, MY + 9.2f * S)},
            TourUI::RGB(0xffffff, 0.22f), 1.f * S, Depth + 2);
        const C ArrowCol = TourUI::MenuA2::InkSub;
        const float Ax = MW * 0.5f + 2.8f * S;
        Panel.Path({V(CenterX - Ax - 1.8f * S, CenterY), V(CenterX - Ax + 0.8f * S, CenterY - 2.4f * S)}, ArrowCol, 1.2f * S, Depth + 2);
        Panel.Path({V(CenterX - Ax - 1.8f * S, CenterY), V(CenterX - Ax + 0.8f * S, CenterY + 2.4f * S)}, ArrowCol, 1.2f * S, Depth + 2);
        Panel.Path({V(CenterX + Ax + 1.8f * S, CenterY), V(CenterX + Ax - 0.8f * S, CenterY - 2.4f * S)}, ArrowCol, 1.2f * S, Depth + 2);
        Panel.Path({V(CenterX + Ax + 1.8f * S, CenterY), V(CenterX + Ax - 0.8f * S, CenterY + 2.4f * S)}, ArrowCol, 1.2f * S, Depth + 2);
        return;
    }

    // 8. Monochrome Machined Keyboard Keycaps (Scheme A2: crisp 2px corners, matte #181F2B, ceramic white ink).
    const float Radius = 2.0f * S;
    const float KeyWallH = FMath::Max(1.4f, 1.8f * S);
    const float FaceH = H - KeyWallH;
    const float FaceTop = Top;

    const C BaseCol = TourUI::RGB(0x090c12, 0.95f);
    const C BaseRim = TourUI::RGB(0x283244, 0.72f);
    const C FaceFill = bOnLightSurface ? TourUI::RGB(0x121720, 0.96f) : TourUI::RGB(0x181f2b, 0.94f);
    const C FaceRim = bHighlighted
        ? TourUI::MenuA2::CrimsonHi
        : (bOnLightSurface ? TourUI::RGB(0xffffff, 0.22f) : TourUI::RGB(0xffffff, 0.26f));
    const C InkCol = TourUI::MenuA2::InkPrimary;

    Panel.StrokeBoxF(Left, FaceTop + KeyWallH, W, FaceH, BaseCol, Radius, BaseRim, 1.f, Depth + 1);
    Panel.StrokeBoxF(Left, FaceTop, W, FaceH, FaceFill, Radius, FaceRim, FMath::Max(1.f, 1.1f * S), Depth + 2);

    const float FaceCenterY = FaceTop + FaceH * 0.5f;

    // Vector arrow keycap icons (razor-sharp at 1080p and 4K regardless of font metrics).
    auto DrawArrowStroke = [&](float Ax, float Ay, float DirX, float DirY, float Len)
    {
        const float Half = Len * 0.5f;
        const float Head = Len * 0.38f;
        const V Start(Ax - DirX * Half, Ay - DirY * Half);
        const V Tip(Ax + DirX * Half, Ay + DirY * Half);
        const V Perp(-DirY, DirX);
        Panel.Path({Start, Tip}, InkCol, FMath::Max(1.3f, 1.5f * S), Depth + 3);
        Panel.Path({Tip - V(DirX, DirY) * Head + Perp * (Head * 0.85f), Tip,
                    Tip - V(DirX, DirY) * Head - Perp * (Head * 0.85f)},
            InkCol, FMath::Max(1.3f, 1.5f * S), Depth + 3);
    };

    if (Glyph == ETourGlyph::KeyLeft)
    {
        DrawArrowStroke(CenterX, FaceCenterY, -1.f, 0.f, 7.6f * S);
        return;
    }
    if (Glyph == ETourGlyph::KeyRight)
    {
        DrawArrowStroke(CenterX, FaceCenterY, 1.f, 0.f, 7.6f * S);
        return;
    }
    if (Glyph == ETourGlyph::KeyLeftRight)
    {
        DrawArrowStroke(CenterX - 6.8f * S, FaceCenterY, -1.f, 0.f, 6.2f * S);
        DrawArrowStroke(CenterX + 6.8f * S, FaceCenterY, 1.f, 0.f, 6.2f * S);
        return;
    }
    if (Glyph == ETourGlyph::KeyUpDown)
    {
        DrawArrowStroke(CenterX - 5.5f * S, FaceCenterY, 0.f, -1.f, 7.2f * S);
        DrawArrowStroke(CenterX + 5.5f * S, FaceCenterY, 0.f, 1.f, 7.2f * S);
        return;
    }
    if (Glyph == ETourGlyph::KeyArrows)
    {
        // Compact 4-way directional icon inside keycap.
        const float O = 4.6f * S;
        const float Hw = 2.2f * S;
        // Up
        Panel.Path({V(CenterX - Hw, FaceCenterY - O + Hw), V(CenterX, FaceCenterY - O), V(CenterX + Hw, FaceCenterY - O + Hw)}, InkCol, 1.25f * S, Depth + 3);
        // Down
        Panel.Path({V(CenterX - Hw, FaceCenterY + O - Hw), V(CenterX, FaceCenterY + O), V(CenterX + Hw, FaceCenterY + O - Hw)}, InkCol, 1.25f * S, Depth + 3);
        // Left
        Panel.Path({V(CenterX - O - 1.5f * S + Hw, FaceCenterY - Hw), V(CenterX - O - 1.5f * S, FaceCenterY), V(CenterX - O - 1.5f * S + Hw, FaceCenterY + Hw)}, InkCol, 1.25f * S, Depth + 3);
        // Right
        Panel.Path({V(CenterX + O + 1.5f * S - Hw, FaceCenterY - Hw), V(CenterX + O + 1.5f * S, FaceCenterY), V(CenterX + O + 1.5f * S - Hw, FaceCenterY + Hw)}, InkCol, 1.25f * S, Depth + 3);
        return;
    }

    const TCHAR* KeyStr = KeycapDisplayLabel(Glyph);
    const float FontPt = (FCString::Strlen(KeyStr) >= 4) ? (8.6f * S)
        : (FCString::Strlen(KeyStr) >= 2) ? (9.4f * S)
        : (10.5f * S);
    const FSlateFontInfo Font = TourLoc::MakeSlateFont(FMath::Max(6.5f, FontPt), FName(TEXT("Bold")));
    const FVector2D Ext = Panel.Measure->Measure(KeyStr, Font);
    FSlateDrawElement::MakeText(
        Panel.List,
        Panel.Z + Depth + 3,
        Panel.At(CenterX - float(Ext.X) * 0.5f, FaceCenterY - float(Ext.Y) * 0.5f, float(Ext.X), float(Ext.Y)),
        KeyStr,
        Font,
        ESlateDrawEffect::None,
        InkCol);
}

void DrawGlyphCanvas(
    FCanvas* Canvas,
    ETourGlyph Glyph,
    float CenterX,
    float CenterY,
    float Scale,
    bool bOnLightSurface,
    bool bHighlighted)
{
    if (!Canvas) return;
    const float S = FMath::Max(0.4f, Scale);
    const FVector2D Size = MeasureGlyphSlate(Glyph, S);
    const float W = float(Size.X);
    const float H = float(Size.Y);
    const float Left = CenterX - W * 0.5f;
    const float Top = CenterY - H * 0.5f;

    if (Glyph == ETourGlyph::PadA || Glyph == ETourGlyph::PadB ||
        Glyph == ETourGlyph::PadX || Glyph == ETourGlyph::PadY)
    {
        const FFaceColors FC = GetFaceButtonColors(Glyph);
        const float R = W * 0.5f;
        // Draw filled polygon circle + bright specular ring on Canvas.
        constexpr int32 Segs = 24;
        const FVector2D Center(CenterX, CenterY);
        const FLinearColor RimCol = bHighlighted ? TourUI::Lime : FC.Rim;
        for (int32 I = 0; I < Segs; ++I)
        {
            const float A0 = (float(I) / float(Segs)) * 2.f * UE_PI;
            const float A1 = (float(I + 1) / float(Segs)) * 2.f * UE_PI;
            const FVector2D P0(CenterX + R * FMath::Cos(A0), CenterY + R * FMath::Sin(A0));
            const FVector2D P1(CenterX + R * FMath::Cos(A1), CenterY + R * FMath::Sin(A1));
            FCanvasTriangleItem Tri(Center, P0, P1, GWhiteTexture);
            Tri.SetColor(FC.Fill);
            Tri.BlendMode = SE_BLEND_Translucent;
            Canvas->DrawItem(Tri);

            FCanvasLineItem Rim(P0, P1);
            Rim.SetColor(RimCol);
            Rim.LineThickness = FMath::Max(1.4f, 1.7f * S);
            Canvas->DrawItem(Rim);
        }
        DrawCanvasCenteredText(Canvas, CenterX, CenterY, FC.Text, 11.2f * S, FC.Letter);
        return;
    }

    const FLinearColor Fill = bOnLightSurface ? TourUI::RGB(0x141d29, 0.98f) : TourUI::RGB(0x1b2432, 0.96f);
    const FLinearColor Rim = bHighlighted ? TourUI::Lime : TourUI::RGB(0x94a3b8, 0.72f);
    DrawCanvasRoundedRect(Canvas, Left, Top + 2.f * S, W, H - 2.f * S, TourUI::RGB(0x070c14, 0.95f), TourUI::RGB(0x334155, 0.75f), 1.f);
    DrawCanvasRoundedRect(Canvas, Left, Top, W, H - 2.f * S, Fill, Rim, FMath::Max(1.1f, 1.3f * S));
    if (Glyph == ETourGlyph::PadLT || Glyph == ETourGlyph::PadRT)
    {
        DrawCanvasRoundedRect(Canvas, Left + W * 0.22f, Top + 2.f * S, W * 0.56f, 2.2f * S,
            TourUI::RGB(0xdcff39, 0.85f), FLinearColor::Transparent, 0.f);
    }
    const TCHAR* Token = GlyphTextToken(Glyph);
    DrawCanvasCenteredText(Canvas, CenterX, Top + (H - 2.f * S) * 0.5f, Token, 9.2f * S,
        bHighlighted ? TourUI::Lime : TourUI::RGB(0xf8fafc, 1.f));
}

float MeasurePromptItemSlate(
    const TourUI::FPanel& Panel,
    const FPromptItem& Item,
    float FontSize,
    float GlyphScale)
{
    const float S = FMath::Max(0.4f, GlyphScale);
    float Total = float(MeasureGlyphSlate(Item.Glyph, S).X);
    if (Item.SecondaryGlyph != ETourGlyph::Count)
    {
        Total += 3.5f * S + float(MeasureGlyphSlate(Item.SecondaryGlyph, S).X);
    }
    if (!Item.Label.IsEmpty())
    {
        const FSlateFontInfo Font = TourLoc::MakeSlateFont(FontSize, FName(TEXT("Bold")));
        Total += 7.f * S + float(Panel.Measure->Measure(Item.Label, Font).X);
    }
    return Total;
}

float DrawPromptItemSlate(
    const TourUI::FPanel& Panel,
    const FPromptItem& Item,
    float LeftX,
    float CenterY,
    FLinearColor TextColor,
    float FontSize,
    float GlyphScale,
    bool bOnLightSurface,
    int32 Depth)
{
    const float S = FMath::Max(0.4f, GlyphScale);
    float CursorX = LeftX;

    const FVector2D G1 = MeasureGlyphSlate(Item.Glyph, S);
    DrawGlyphSlate(Panel, Item.Glyph, CursorX + float(G1.X) * 0.5f, CenterY, S, bOnLightSurface, Item.bHighlighted, Depth);
    CursorX += float(G1.X);

    if (Item.SecondaryGlyph != ETourGlyph::Count)
    {
        CursorX += 3.5f * S;
        const FVector2D G2 = MeasureGlyphSlate(Item.SecondaryGlyph, S);
        DrawGlyphSlate(Panel, Item.SecondaryGlyph, CursorX + float(G2.X) * 0.5f, CenterY, S, bOnLightSurface, Item.bHighlighted, Depth);
        CursorX += float(G2.X);
    }

    if (!Item.Label.IsEmpty())
    {
        CursorX += 7.f * S;
        const FSlateFontInfo Font = TourLoc::MakeSlateFont(FontSize, FName(TEXT("Bold")));
        const FVector2D Ext = Panel.Measure->Measure(Item.Label, Font);
        FSlateDrawElement::MakeText(
            Panel.List,
            Panel.Z + Depth + 1,
            Panel.At(CursorX, CenterY - float(Ext.Y) * 0.5f, float(Ext.X), float(Ext.Y)),
            Item.Label,
            Font,
            ESlateDrawEffect::None,
            Item.bHighlighted ? TourUI::MenuA2::InkPrimary : TextColor);
        CursorX += float(Ext.X);
    }

    return CursorX - LeftX;
}

float DrawPromptStripSlate(
    const TourUI::FPanel& Panel,
    TArrayView<const FPromptItem> Items,
    float LeftX,
    float CenterY,
    float MaxWidth,
    FLinearColor TextColor,
    float FontSize,
    float GlyphScale,
    float ItemGap,
    bool bCenterInMaxWidth,
    bool bOnLightSurface,
    int32 Depth)
{
    if (Items.IsEmpty()) return 0.f;

    auto MeasureAll = [&](float TestFont, float TestGlyphScale, float TestGap) -> float
    {
        float Total = 0.f;
        for (int32 I = 0; I < Items.Num(); ++I)
        {
            if (I > 0) Total += TestGap;
            Total += MeasurePromptItemSlate(Panel, Items[I], TestFont, TestGlyphScale);
        }
        return Total;
    };

    float ChosenFont = FontSize;
    float ChosenGlyphScale = GlyphScale;
    float ChosenGap = ItemGap;
    float TotalW = MeasureAll(ChosenFont, ChosenGlyphScale, ChosenGap);

    if (MaxWidth > 0.f && TotalW > MaxWidth && TotalW > 1.f)
    {
        const float Ratio = FMath::Clamp(MaxWidth / TotalW, 0.72f, 1.f);
        ChosenFont = FMath::Max(8.5f, FontSize * Ratio);
        ChosenGlyphScale = FMath::Max(0.68f, GlyphScale * Ratio);
        ChosenGap = FMath::Max(8.f, ItemGap * Ratio);
        TotalW = MeasureAll(ChosenFont, ChosenGlyphScale, ChosenGap);
    }

    float CursorX = bCenterInMaxWidth && MaxWidth > 0.f
        ? (LeftX + FMath::Max(0.f, (MaxWidth - TotalW) * 0.5f))
        : LeftX;

    for (int32 I = 0; I < Items.Num(); ++I)
    {
        if (I > 0) CursorX += ChosenGap;
        CursorX += DrawPromptItemSlate(Panel, Items[I], CursorX, CenterY, TextColor, ChosenFont, ChosenGlyphScale, bOnLightSurface, Depth);
    }

    return TotalW;
}

TArray<FPromptItem> BuildMenuFooterItems(int32 PageIndex, bool bMultiTrack, ETourInputDevice Device)
{
    TArray<FPromptItem> Out;
    const bool bPad = (Device == ETourInputDevice::Gamepad);
    if (PageIndex == 0) // HOME
    {
        if (bPad)
        {
            Out.Add({ETourGlyph::PadLB, ETourGlyph::PadRB, TourLoc::Pick(TEXT("Pages"), TEXT("\u5207\u6362\u9875\u9762"))});
            Out.Add({ETourGlyph::PadDPad, ETourGlyph::PadLS, TourLoc::Pick(TEXT("Navigate"), TEXT("\u5BFC\u822A"))});
            Out.Add({ETourGlyph::PadA, ETourGlyph::Count, TourLoc::Pick(TEXT("Select"), TEXT("\u786E\u8BA4"))});
            Out.Add({ETourGlyph::PadY, ETourGlyph::Count, TourLoc::Pick(TEXT("Mode"), TEXT("\u5207\u6A21\u5F0F"))});
            Out.Add({ETourGlyph::PadRS, ETourGlyph::Count, TourLoc::Pick(TEXT("Orbit"), TEXT("\u65CB\u8F6C"))});
        }
        else
        {
            Out.Add({ETourGlyph::KeyQ, ETourGlyph::KeyE, TourLoc::Pick(TEXT("Pages"), TEXT("\u5207\u6362\u9875\u9762"))});
            Out.Add({ETourGlyph::KeyArrows, ETourGlyph::Count, TourLoc::Pick(TEXT("Navigate"), TEXT("\u5BFC\u822A"))});
            Out.Add({ETourGlyph::KeyEnter, ETourGlyph::Count, TourLoc::Pick(TEXT("Select"), TEXT("\u786E\u8BA4"))});
            Out.Add({ETourGlyph::KeyR, ETourGlyph::Count, TourLoc::Pick(TEXT("Mode"), TEXT("\u5207\u6A21\u5F0F"))});
            Out.Add({ETourGlyph::MouseDrag, ETourGlyph::Count, TourLoc::Pick(TEXT("Orbit"), TEXT("\u65CB\u8F6C"))});
        }
    }
    else if (PageIndex == 1) // GARAGE
    {
        if (bPad)
        {
            Out.Add({ETourGlyph::PadLB, ETourGlyph::PadRB, TourLoc::Pick(TEXT("Pages"), TEXT("\u5207\u6362\u9875\u9762"))});
            Out.Add({ETourGlyph::PadDPad, ETourGlyph::PadLS, TourLoc::Pick(TEXT("Car & Paint"), TEXT("\u9009\u8F66\u4E0E\u8F66\u6F06"))});
            Out.Add({ETourGlyph::PadX, ETourGlyph::Count, TourLoc::Pick(TEXT("Specs"), TEXT("\u6280\u672F\u6570\u636E"))});
            Out.Add({ETourGlyph::PadRS, ETourGlyph::Count, TourLoc::Pick(TEXT("Orbit"), TEXT("\u65CB\u8F6C"))});
        }
        else
        {
            Out.Add({ETourGlyph::KeyQ, ETourGlyph::KeyE, TourLoc::Pick(TEXT("Pages"), TEXT("\u5207\u6362\u9875\u9762"))});
            Out.Add({ETourGlyph::KeyArrows, ETourGlyph::Count, TourLoc::Pick(TEXT("Car & Paint"), TEXT("\u9009\u8F66\u4E0E\u8F66\u6F06"))});
            Out.Add({ETourGlyph::KeyTab, ETourGlyph::Count, TourLoc::Pick(TEXT("Specs"), TEXT("\u6280\u672F\u6570\u636E"))});
            Out.Add({ETourGlyph::MouseDrag, ETourGlyph::Count, TourLoc::Pick(TEXT("Orbit"), TEXT("\u65CB\u8F6C"))});
        }
    }
    else // CIRCUIT
    {
        if (bPad)
        {
            Out.Add({ETourGlyph::PadLB, ETourGlyph::PadRB, TourLoc::Pick(TEXT("Pages"), TEXT("\u5207\u6362\u9875\u9762"))});
            if (bMultiTrack)
            {
                Out.Add({ETourGlyph::PadLT, ETourGlyph::PadRT, TourLoc::Pick(TEXT("Circuit"), TEXT("\u5207\u8D5B\u9053"))});
            }
            Out.Add({ETourGlyph::PadY, ETourGlyph::Count, TourLoc::Pick(TEXT("Camera"), TEXT("\u5207\u673A\u4F4D"))});
            Out.Add({ETourGlyph::PadX, ETourGlyph::Count, TourLoc::Pick(TEXT("Guide"), TEXT("\u8D5B\u9053\u6307\u5357"))});
        }
        else
        {
            Out.Add({ETourGlyph::KeyQ, ETourGlyph::KeyE, TourLoc::Pick(TEXT("Pages"), TEXT("\u5207\u6362\u9875\u9762"))});
            if (bMultiTrack)
            {
                Out.Add({ETourGlyph::KeyLeftRight, ETourGlyph::Count, TourLoc::Pick(TEXT("Circuit"), TEXT("\u5207\u8D5B\u9053"))});
            }
            Out.Add({ETourGlyph::KeyV, ETourGlyph::Count, TourLoc::Pick(TEXT("Camera"), TEXT("\u5207\u673A\u4F4D"))});
            Out.Add({ETourGlyph::KeyTab, ETourGlyph::Count, TourLoc::Pick(TEXT("Guide"), TEXT("\u8D5B\u9053\u6307\u5357"))});
        }
    }
    return Out;
}

TArray<FPromptItem> BuildSettingsFooterItems(bool bInMenu, bool bIsCredits, ETourInputDevice Device,
    bool bIsBindings, bool bBindingsGamepadView)
{
    TArray<FPromptItem> Out;
    const bool bPad = (Device == ETourInputDevice::Gamepad);
    if (bPad)
    {
        if (bInMenu)
        {
            Out.Add({ETourGlyph::PadLB, ETourGlyph::PadRB, TourLoc::Pick(TEXT("Pages"), TEXT("\u5207\u6362\u9875\u9762"))});
        }
        Out.Add({ETourGlyph::PadLT, ETourGlyph::PadRT, TourLoc::Pick(TEXT("Category"), TEXT("\u5207\u5206\u7C7B"))});
        if (bIsBindings)
        {
            Out.Add({ETourGlyph::PadDPad, ETourGlyph::PadLS, TourLoc::Pick(TEXT("Gamepad / Keyboard"), TEXT("\u5207\u6362\u624B\u67C4 / \u952E\u76D8"))});
            if (bBindingsGamepadView)
            {
                Out.Add({ETourGlyph::PadX, ETourGlyph::Count, TourLoc::Pick(TEXT("Driving / Spectate"), TEXT("\u5207\u6362\u9A7E\u9A76 / \u89C2\u6218"))});
            }
        }
        else if (!bIsCredits)
        {
            Out.Add({ETourGlyph::PadDPad, ETourGlyph::PadLS, TourLoc::Pick(TEXT("Navigate & Adjust"), TEXT("\u5BFC\u822A\u4E0E\u8C03\u8282"))});
            Out.Add({ETourGlyph::PadA, ETourGlyph::Count, TourLoc::Pick(TEXT("Select"), TEXT("\u786E\u8BA4"))});
            Out.Add({ETourGlyph::PadX, ETourGlyph::Count, TourLoc::Pick(TEXT("Reset"), TEXT("\u91CD\u7F6E"))});
            Out.Add({ETourGlyph::PadY, ETourGlyph::Count, TourLoc::Pick(TEXT("Save"), TEXT("\u4FDD\u5B58"))});
        }
    }
    else
    {
        if (bInMenu)
        {
            Out.Add({ETourGlyph::KeyQ, ETourGlyph::KeyE, TourLoc::Pick(TEXT("Pages"), TEXT("\u5207\u6362\u9875\u9762"))});
        }
        else
        {
            Out.Add({ETourGlyph::KeyQ, ETourGlyph::KeyE, TourLoc::Pick(TEXT("Category"), TEXT("\u5207\u5206\u7C7B"))});
        }
        if (bIsBindings)
        {
            Out.Add({ETourGlyph::KeyLeftRight, ETourGlyph::Count, TourLoc::Pick(TEXT("Gamepad / Keyboard"), TEXT("\u5207\u6362\u624B\u67C4 / \u952E\u76D8"))});
            if (bBindingsGamepadView)
            {
                Out.Add({ETourGlyph::KeyTab, ETourGlyph::Count, TourLoc::Pick(TEXT("Driving / Spectate"), TEXT("\u5207\u6362\u9A7E\u9A76 / \u89C2\u6218"))});
            }
        }
        else if (!bIsCredits)
        {
            Out.Add({ETourGlyph::KeyArrows, ETourGlyph::Count, TourLoc::Pick(TEXT("Navigate & Adjust"), TEXT("\u5BFC\u822A\u4E0E\u8C03\u8282"))});
            Out.Add({ETourGlyph::KeyEnter, ETourGlyph::Count, TourLoc::Pick(TEXT("Select"), TEXT("\u786E\u8BA4"))});
            Out.Add({ETourGlyph::KeyR, ETourGlyph::Count, TourLoc::Pick(TEXT("Reset"), TEXT("\u91CD\u7F6E"))});
            Out.Add({ETourGlyph::KeyF, ETourGlyph::Count, TourLoc::Pick(TEXT("Save"), TEXT("\u4FDD\u5B58"))});
        }
    }
    return Out;
}

TArray<FPromptItem> BuildPauseFooterItems(ETourInputDevice Device)
{
    TArray<FPromptItem> Out;
    if (Device == ETourInputDevice::Gamepad)
    {
        Out.Add({ETourGlyph::PadB, ETourGlyph::Count, TourLoc::Pick(TEXT("RESUME"), TEXT("\u7EE7\u7EED"))});
        Out.Add({ETourGlyph::PadA, ETourGlyph::Count, TourLoc::Pick(TEXT("SELECT"), TEXT("\u786E\u8BA4"))});
    }
    else
    {
        Out.Add({ETourGlyph::KeyEsc, ETourGlyph::Count, TourLoc::Pick(TEXT("RESUME"), TEXT("\u7EE7\u7EED"))});
        Out.Add({ETourGlyph::KeyEnter, ETourGlyph::Count, TourLoc::Pick(TEXT("SELECT"), TEXT("\u786E\u8BA4"))});
    }
    return Out;
}

TArray<FPromptItem> BuildQuitConfirmFooterItems(ETourInputDevice Device)
{
    TArray<FPromptItem> Out;
    if (Device == ETourInputDevice::Gamepad)
    {
        Out.Add({ETourGlyph::PadDPad, ETourGlyph::PadLS, TourLoc::Pick(TEXT("Choose"), TEXT("\u9009\u62E9"))});
        Out.Add({ETourGlyph::PadA, ETourGlyph::Count, TourLoc::Pick(TEXT("Confirm"), TEXT("\u786E\u8BA4"))});
        Out.Add({ETourGlyph::PadB, ETourGlyph::Count, TourLoc::Pick(TEXT("Cancel"), TEXT("\u53D6\u6D88"))});
    }
    else
    {
        Out.Add({ETourGlyph::KeyLeftRight, ETourGlyph::Count, TourLoc::Pick(TEXT("Choose"), TEXT("\u9009\u62E9"))});
        Out.Add({ETourGlyph::KeyEnter, ETourGlyph::Count, TourLoc::Pick(TEXT("Confirm"), TEXT("\u786E\u8BA4"))});
        Out.Add({ETourGlyph::KeyEsc, ETourGlyph::Count, TourLoc::Pick(TEXT("Cancel"), TEXT("\u53D6\u6D88"))});
    }
    return Out;
}

TArray<FPromptItem> BuildRaceResultsFooterItems(ETourInputDevice Device)
{
    TArray<FPromptItem> Out;
    if (Device == ETourInputDevice::Gamepad)
    {
        Out.Add({ETourGlyph::PadDPad, ETourGlyph::PadLS, TourLoc::Pick(TEXT("Select"), TEXT("\u9009\u62E9"))});
        Out.Add({ETourGlyph::PadA, ETourGlyph::Count, TourLoc::Pick(TEXT("Confirm"), TEXT("\u786E\u8BA4"))});
        Out.Add({ETourGlyph::PadB, ETourGlyph::Count, TourLoc::Pick(TEXT("Menu"), TEXT("\u8FD4\u56DE\u83DC\u5355"))});
    }
    else
    {
        Out.Add({ETourGlyph::KeyLeftRight, ETourGlyph::Count, TourLoc::Pick(TEXT("Select"), TEXT("\u9009\u62E9"))});
        Out.Add({ETourGlyph::KeyEnter, ETourGlyph::Count, TourLoc::Pick(TEXT("Confirm"), TEXT("\u786E\u8BA4"))});
        Out.Add({ETourGlyph::KeyEsc, ETourGlyph::Count, TourLoc::Pick(TEXT("Menu"), TEXT("\u8FD4\u56DE\u83DC\u5355"))});
    }
    return Out;
}

TArray<FPromptItem> BuildAILineupFooterItems(ETourInputDevice Device)
{
    TArray<FPromptItem> Out;
    if (Device == ETourInputDevice::Gamepad)
    {
        Out.Add({ETourGlyph::PadLB, ETourGlyph::PadRB, TourLoc::Pick(TEXT("Pages"), TEXT("\u5207\u6362\u9875\u9762"))});
        Out.Add({ETourGlyph::PadDPad, ETourGlyph::PadLS, TourLoc::Pick(TEXT("Navigate & Step"), TEXT("\u5BFC\u822A\u4E0E\u8C03\u6574"))});
        Out.Add({ETourGlyph::PadLT, ETourGlyph::PadRT, TourLoc::Pick(TEXT("Personality"), TEXT("\u5207\u6362\u6027\u683C"))});
        Out.Add({ETourGlyph::PadX, ETourGlyph::Count, TourLoc::Pick(TEXT("Tune Radar"), TEXT("\u5FAE\u8C03\u96F7\u8FBE"))});
        Out.Add({ETourGlyph::PadY, ETourGlyph::Count, TourLoc::Pick(TEXT("Random Fill"), TEXT("\u968F\u673A\u91CD\u586B"))});
        Out.Add({ETourGlyph::PadB, ETourGlyph::Count, TourLoc::Pick(TEXT("Back"), TEXT("\u8FD4\u56DE"))});
    }
    else
    {
        Out.Add({ETourGlyph::KeyQ, ETourGlyph::KeyE, TourLoc::Pick(TEXT("Pages"), TEXT("\u5207\u6362\u9875\u9762"))});
        Out.Add({ETourGlyph::KeyArrows, ETourGlyph::Count, TourLoc::Pick(TEXT("Navigate & Step"), TEXT("\u5BFC\u822A\u4E0E\u8C03\u6574"))});
        Out.Add({ETourGlyph::KeyTab, ETourGlyph::Count, TourLoc::Pick(TEXT("Tune Radar"), TEXT("\u5FAE\u8C03\u96F7\u8FBE"))});
        Out.Add({ETourGlyph::KeyR, ETourGlyph::Count, TourLoc::Pick(TEXT("Random Fill"), TEXT("\u968F\u673A\u91CD\u586B"))});
        Out.Add({ETourGlyph::KeyEsc, ETourGlyph::Count, TourLoc::Pick(TEXT("Back"), TEXT("\u8FD4\u56DE"))});
    }
    return Out;
}

FString SettingsDefaultHint(bool bDirty, ETourInputDevice Device)
{
    if (Device == ETourInputDevice::Gamepad)
    {
        if (bDirty)
        {
            return TourLoc::Pick(
                TEXT("Unsaved changes staged \u2014 press Y to Apply & Save."),
                TEXT("\u66F4\u6539\u5DF2\u6682\u5B58 \u2014 \u6309 Y \u5E94\u7528\u5E76\u4FDD\u5B58\u3002"));
        }
        return TourLoc::Pick(
            TEXT("Press X to stage factory defaults, or B to return."),
            TEXT("\u6309 X \u6062\u590D\u9ED8\u8BA4\u8BBE\u7F6E\uFF0C\u6216\u6309 B \u8FD4\u56DE\u3002"));
    }
    if (bDirty)
    {
        return TourLoc::Pick(
            TEXT("Unsaved changes staged \u2014 click Apply & Save or press F."),
            TEXT("\u66F4\u6539\u5DF2\u6682\u5B58 \u2014 \u70B9\u51FB\u201C\u5E94\u7528\u5E76\u4FDD\u5B58\u201D\u6216\u6309 F \u952E\u751F\u6548\u3002"));
    }
    return TourLoc::Pick(
        TEXT("Press R to stage factory defaults, or ESC to return."),
        TEXT("\u6309 R \u952E\u6062\u590D\u9ED8\u8BA4\u8BBE\u7F6E\uFF0C\u6216\u6309 ESC \u8FD4\u56DE\u3002"));
}

FString SettingsResetStagedStatus(ETourInputDevice Device)
{
    if (Device == ETourInputDevice::Gamepad)
    {
        return TourLoc::Pick(
            TEXT("Defaults staged \u2014 press Y to Apply & Save"),
            TEXT("\u5DF2\u6682\u5B58\u9ED8\u8BA4\u8BBE\u7F6E \u2014 \u6309 Y \u5E94\u7528\u5E76\u4FDD\u5B58"));
    }
    return TourLoc::Pick(
        TEXT("Defaults staged \u2014 press F to Apply & Save"),
        TEXT("\u5DF2\u6682\u5B58\u9ED8\u8BA4\u8BBE\u7F6E \u2014 \u6309 F \u5E94\u7528\u5E76\u4FDD\u5B58"));
}

FString PauseFooterHintText(ETourInputDevice Device)
{
    if (Device == ETourInputDevice::Gamepad)
    {
        return TourLoc::Pick(
            TEXT("B  RESUME   \u00B7   A  SELECT"),
            TEXT("B  \u7EE7\u7EED   \u00B7   A  \u786E\u8BA4"));
    }
    return TourLoc::Pick(
        TEXT("ESC  RESUME   \u00B7   ENTER  SELECT"),
        TEXT("ESC  \u7EE7\u7EED   \u00B7   ENTER  \u786E\u8BA4"));
}

FString RecoverToTrackHintText(ETourInputDevice Device)
{
    if (Device == ETourInputDevice::Gamepad)
    {
        return TourLoc::Pick(
            TEXT("Y   RECOVER TO TRACK"),
            TEXT("Y   \u653E\u56DE\u8D5B\u9053"));
    }
    return TourLoc::Pick(
        TEXT("R   RECOVER TO TRACK"),
        TEXT("R   \u653E\u56DE\u8D5B\u9053"));
}

FString QuitConfirmFooterText(ETourInputDevice Device)
{
    if (Device == ETourInputDevice::Gamepad)
    {
        return TourLoc::Pick(
            TEXT("D-PAD / LS  Choose   \u00B7   A  Confirm   \u00B7   B  Cancel"),
            TEXT("\u65B9\u5411\u952E / LS \u9009\u62E9   \u00B7   A \u786E\u8BA4   \u00B7   B \u53D6\u6D88"));
    }
    return TourLoc::Pick(
        TEXT("ARROWS  Choose   \u00B7   ENTER  Confirm   \u00B7   ESC  Cancel"),
        TEXT("\u65B9\u5411\u952E \u9009\u62E9   \u00B7   ENTER \u786E\u8BA4   \u00B7   ESC \u53D6\u6D88"));
}

FString RaceResultsFooterText(ETourInputDevice Device)
{
    if (Device == ETourInputDevice::Gamepad)
    {
        return TourLoc::Pick(
            TEXT("D-PAD / LS  Select   \u00B7   A  Confirm   \u00B7   B  Menu"),
            TEXT("\u65B9\u5411\u952E / LS \u9009\u62E9   \u00B7   A \u786E\u8BA4   \u00B7   B \u8FD4\u56DE\u83DC\u5355"));
    }
    return TourLoc::Pick(
        TEXT("LEFT/RIGHT  Select   \u00B7   ENTER  Confirm   \u00B7   ESC  Menu"),
        TEXT("\u65B9\u5411\u952E \u9009\u62E9   \u00B7   ENTER \u786E\u8BA4   \u00B7   ESC \u8FD4\u56DE\u83DC\u5355"));
}

FString AILineupFooterText(ETourInputDevice Device)
{
    if (Device == ETourInputDevice::Gamepad)
    {
        return TourLoc::Pick(
            TEXT("LB / RB  Pages   \u00B7   D-PAD / LS  Navigate   \u00B7   LT / RT  Personality   \u00B7   X  Tune Radar   \u00B7   Y  Random Fill   \u00B7   B  Back"),
            TEXT("LB / RB \u5207\u6362\u9875\u9762   \u00B7   \u65B9\u5411\u952E / LS \u5BFC\u822A   \u00B7   LT / RT \u5207\u6362\u6027\u683C   \u00B7   X \u5FAE\u8C03\u96F7\u8FBE   \u00B7   Y \u968F\u673A\u91CD\u586B   \u00B7   B \u8FD4\u56DE"));
    }
    return TourLoc::Pick(
        TEXT("Q / E  Pages   \u00B7   ARROWS  Navigate   \u00B7   TAB Tune Radar   \u00B7   R  Random Fill   \u00B7   ESC  Back"),
        TEXT("Q / E \u5207\u6362\u9875\u9762   \u00B7   \u65B9\u5411\u952E \u5BFC\u822A   \u00B7   TAB \u5FAE\u8C03\u96F7\u8FBE   \u00B7   R \u968F\u673A\u91CD\u586B   \u00B7   ESC \u8FD4\u56DE"));
}
}
