#pragma once

#include "CoreMinimal.h"
#include "TourLocalization.h"

// Read-only authoritative input binding definitions for Scheme A2 Settings -> 06 BINDINGS.
// Every entry maps 1:1 to real live engine input handlers (zero invented Handbrake/Boost).
// Structured cleanly around FTourBindingEntry so future custom rebinding can bind to this
// schema with zero UI skeleton rewrite (no UserSettings.ini persistence in this read-only pass).
namespace TourBindings
{
    enum class EBindingGroup : uint8
    {
        Driving = 0,
        Camera = 1,
        Spectate = 2,
        SystemDebug = 3
    };

    enum class EBindingContext : uint8
    {
        All = 0,
        DrivingOnly = 1,
        SpectateOnly = 2,
        MenuOnly = 3
    };

    enum class EBindingViewTab : uint8
    {
        Gamepad = 0,
        Keyboard = 1
    };

    enum class EBindingPadContext : uint8
    {
        Driving = 0,
        Spectate = 1
    };

    enum class ECalloutZone : uint8
    {
        TopLeft = 0,
        TopRight = 1,
        LeftCol = 2,
        RightCol = 3,
        BottomCenter = 4
    };

    enum class ECalloutAccent : uint8
    {
        Crimson = 0,
        Brass = 1,
        Muted = 2
    };

    struct FTourBindingEntry
    {
        EBindingGroup Group = EBindingGroup::Driving;
        EBindingContext Context = EBindingContext::All;
        const TCHAR* ActionEn = TEXT("");
        const TCHAR* ActionZh = TEXT("");
        const TCHAR* NoteEn = TEXT("");
        const TCHAR* NoteZh = TEXT("");
        const TCHAR* PadToken = nullptr;                // e.g. "RT", "RB", "VIEW", nullptr if keyboard-only
        const TCHAR* KeyTokens[2] = {nullptr, nullptr}; // e.g. {"L-SHIFT", nullptr} or {"R", "Y"}
        FVector2f PadAnchorNorm = FVector2f(0.5f, 0.5f);// Normalized [0..1] anchor on T_UT_GamepadDiagram (1024x640)
    };

    // Normalized [0..1] button centers & callout anchor points synchronized 1:1 with
    // Tools/UI/BuildGamepadDiagram.py (SVG viewBox 1120x510 centered at (560,264), scale 1.92 into 1024x640).
    namespace PadAnchors
    {
        // Button centers (used for dynamic Slate vector typography on the textless diagram)
        inline const FVector2f CenterLT   {0.282500f, 0.116000f};
        inline const FVector2f CenterRT   {0.717500f, 0.116000f};
        inline const FVector2f CenterLB   {0.286250f, 0.209000f};
        inline const FVector2f CenterRB   {0.713750f, 0.209000f};
        inline const FVector2f CenterView {0.421250f, 0.422000f};
        inline const FVector2f CenterMenu {0.578750f, 0.422000f};
        inline const FVector2f CenterLS   {0.290000f, 0.434000f};
        inline const FVector2f CenterDPad {0.383750f, 0.626000f};
        inline const FVector2f CenterRS   {0.601250f, 0.626000f};
        inline const FVector2f CenterY    {0.702500f, 0.344000f};
        inline const FVector2f CenterB    {0.755000f, 0.428000f};
        inline const FVector2f CenterA    {0.702500f, 0.512000f};
        inline const FVector2f CenterX    {0.650000f, 0.428000f};

        // Callout leader-line anchor points on the button rims (zero crossings)
        inline const FVector2f AnchorLT   {0.230000f, 0.104000f};
        inline const FVector2f AnchorRT   {0.770000f, 0.104000f};
        inline const FVector2f AnchorLB   {0.211250f, 0.209000f};
        inline const FVector2f AnchorRB   {0.788750f, 0.209000f};
        inline const FVector2f AnchorView {0.421250f, 0.389000f};
        inline const FVector2f AnchorMenu {0.578750f, 0.389000f};
        inline const FVector2f AnchorLS   {0.239375f, 0.434000f};
        inline const FVector2f AnchorDPad {0.338750f, 0.626000f};
        inline const FVector2f AnchorRS   {0.601250f, 0.707000f};
        inline const FVector2f AnchorY    {0.726875f, 0.344000f};
        inline const FVector2f AnchorB    {0.779375f, 0.428000f};
        inline const FVector2f AnchorA    {0.726875f, 0.512000f};
        inline const FVector2f AnchorX    {0.650000f, 0.428000f};
    }

    // Master verified read-only bindings table (100% real live engine bindings, zero handbrake/boost).
    inline TArrayView<const FTourBindingEntry> GetAllBindings()
    {
        static const FTourBindingEntry Entries[] = {
            // --- 01. Driving & Shifting ---
            {
                EBindingGroup::Driving, EBindingContext::DrivingOnly,
                TEXT("Throttle"), TEXT("\u6CB9\u95E8"),
                TEXT("Analog trigger / Full acceleration"), TEXT("\u7EBF\u6027\u6A21\u62DF\u6273\u673A \u00B7 \u5168\u6CB9\u95E8\u52A0\u901F"),
                TEXT("RT"), {TEXT("W"), nullptr}, PadAnchors::AnchorRT
            },
            {
                EBindingGroup::Driving, EBindingContext::DrivingOnly,
                TEXT("Brake / Reverse"), TEXT("\u5239\u8F66 / \u5012\u8F66"),
                TEXT("Analog trigger / Brake or reverse from stop"), TEXT("\u7EBF\u6027\u6A21\u62DF\u6273\u673A \u00B7 \u5236\u52A8\u6216\u9759\u6B62\u540E\u5012\u8F66"),
                TEXT("LT"), {TEXT("S"), nullptr}, PadAnchors::AnchorLT
            },
            {
                EBindingGroup::Driving, EBindingContext::DrivingOnly,
                TEXT("Steer Left / Right"), TEXT("\u5DE6\u53F3\u8F6C\u5411"),
                TEXT("Tuned by sensitivity, curve & deadzone"), TEXT("\u53D7\u64CD\u63A7\u9875\u7075\u654F\u5EA6 / \u66F2\u7EBF / \u6B7B\u533A\u8C03\u8282"),
                TEXT("LS"), {TEXT("A"), TEXT("D")}, PadAnchors::AnchorLS
            },
            {
                EBindingGroup::Driving, EBindingContext::DrivingOnly,
                TEXT("Shift Up (GT3)"), TEXT("\u624B\u52A8\u5347\u6321\uFF08GT3\uFF09"),
                TEXT("Sequential box only; wheel paddles supported"), TEXT("\u4EC5 FIA GT3 \u5E8F\u5217\u5F0F\u53D8\u901F\u7BB1\uFF1B\u652F\u6301\u65B9\u5411\u76D8\u62E8\u7247"),
                TEXT("RB"), {TEXT("L-SHIFT"), nullptr}, PadAnchors::AnchorRB
            },
            {
                EBindingGroup::Driving, EBindingContext::DrivingOnly,
                TEXT("Shift Down (GT3)"), TEXT("\u624B\u52A8\u964D\u6321\uFF08GT3\uFF09"),
                TEXT("Sequential box only (N/A on SU7 EV)"), TEXT("\u4EC5 FIA GT3 \u5E8F\u5217\u5F0F\u53D8\u901F\u7BB1\uFF08\u7EAF\u7535\u8F66\u578B\u4E0D\u9002\u7528\uFF09"),
                TEXT("LB"), {TEXT("L-CTRL"), nullptr}, PadAnchors::AnchorLB
            },
            {
                EBindingGroup::Driving, EBindingContext::DrivingOnly,
                TEXT("Recover to Track"), TEXT("\u590D\u4F4D\u653E\u56DE\u8D5B\u9053"),
                TEXT("Off-track, flipped, or stuck only"), TEXT("\u4EC5\u9A76\u79BB\u8D5B\u9053\u3001\u7FFB\u8F66\u6216\u5361\u4F4F\u65F6\u751F\u6548"),
                TEXT("Y"), {TEXT("R"), TEXT("Y")}, PadAnchors::AnchorY
            },
            {
                EBindingGroup::Driving, EBindingContext::DrivingOnly,
                TEXT("Brake Cue Toggle"), TEXT("\u5239\u8F66\u63D0\u793A\u5F00\u5173"),
                TEXT("Toggle corner braking cue HUD live"), TEXT("\u8D5B\u4E2D\u5B9E\u65F6\u663E\u9690\u5165\u5F2F\u5239\u8F66\u6307\u5F15 HUD"),
                nullptr, {TEXT("B"), nullptr}, FVector2f(0.5f, 0.5f)
            },
            {
                EBindingGroup::Driving, EBindingContext::DrivingOnly,
                TEXT("MFD Live Tuning (BB / TC / ABS)"), TEXT("\u8D5B\u4E2D MFD \u5B9E\u65F6\u8C03\u53C2\uFF08BB / TC / ABS\uFF09"),
                TEXT("Up/Down select row; Left/Right or [ ] tune live"), TEXT("\u4E0A\u4E0B\u9009\u884C \u00B7 \u5DE6\u53F3\u6216 [ ] \u5B9E\u65F6\u8C03\u8282\u5239\u8F66\u504F\u7F6E / TC / ABS"),
                TEXT("D-PAD"), {TEXT("ARROWS"), TEXT("[ / ]")}, PadAnchors::AnchorDPad
            },
            {
                EBindingGroup::Driving, EBindingContext::DrivingOnly,
                TEXT("Cycle MFD Page"), TEXT("\u5207\u6362 MFD \u9875\u9762"),
                TEXT("Electronics \u00B7 Tyres & Brakes \u00B7 Relative \u00B7 Stint \u00B7 Off"), TEXT("\u7535\u63A7 \u00B7 \u8F6E\u80CE\u5239\u8F66 \u00B7 \u76F8\u5BF9\u8F66\u8DDD \u00B7 \u5708\u901F\u8F66\u51B5 \u00B7 \u9690\u85CF"),
                TEXT("L3"), {TEXT("N"), nullptr}, PadAnchors::AnchorLS
            },

            // --- 02. Camera & Inspect ---
            {
                EBindingGroup::Camera, EBindingContext::All,
                TEXT("Switch Driving Camera"), TEXT("\u5207\u6362\u9A7E\u9A76\u89C6\u89D2"),
                TEXT("Close Chase \u00B7 Far Chase \u00B7 Hood"), TEXT("\u8FD1\u666F\u8FFD\u5C3E \u00B7 \u8FDC\u666F\u8FFD\u5C3E \u00B7 \u673A\u76D6\u89C6\u89D2"),
                TEXT("VIEW"), {TEXT("V"), nullptr}, PadAnchors::AnchorView
            },
            {
                EBindingGroup::Camera, EBindingContext::All,
                TEXT("Free Look Orbit"), TEXT("\u81EA\u7531\u73AF\u987E\u89C6\u89D2"),
                TEXT("Hold & drag / RS; spring recenter on release"), TEXT("RS \u6216\u6309\u4F4F\u53F3\u952E\u62D6\u52A8\uFF0C\u677E\u5F00\u5F39\u7C27\u56DE\u6B63"),
                TEXT("RS"), {TEXT("RMB DRAG"), nullptr}, PadAnchors::AnchorRS
            },
            {
                EBindingGroup::Camera, EBindingContext::All,
                TEXT("Rear / Side Glance"), TEXT("\u5411\u540E\u770B / \u5DE6\u53F3\u4FA7\u89C6"),
                TEXT("Hold R3 or C (rear), Q/E (side glance)"), TEXT("\u6309\u4F4F R3 / C \u540E\u89C6\uFF0CQ/E \u4FA7\u89C6\uFF0C\u677E\u5F00\u6062\u590D"),
                TEXT("R3"), {TEXT("C"), TEXT("Q / E")}, PadAnchors::AnchorRS
            },
            {
                EBindingGroup::Camera, EBindingContext::All,
                TEXT("Car Inspect Camera"), TEXT("\u8F66\u8F86\u68C0\u89C6\u955C\u5934"),
                TEXT("Toggle orbit inspect (Arrows + PgUp/PgDn)"), TEXT("\u5F00\u5173\u81EA\u7531\u68C0\u89C6\uFF08\u65B9\u5411\u952E\u65CB\u8F6C \u00B7 PgUp/Dn \u7F29\u653E\uFF09"),
                TEXT("B"), {TEXT("I"), nullptr}, PadAnchors::AnchorB
            },

            // --- 03. Spectate & Finish ---
            {
                EBindingGroup::Spectate, EBindingContext::SpectateOnly,
                TEXT("Next Focus Car"), TEXT("\u5207\u6362\u4E0B\u4E00\u8F86\u7126\u70B9\u8F66"),
                TEXT("Multi-car spectate (or click standings)"), TEXT("\u89C2\u6218\u591A\u8F66\u8D5B\u4E8B\u5207\u955C\uFF08\u4EA6\u53EF\u70B9\u51FB\u5DE6\u4FA7\u6392\u540D\uFF09"),
                TEXT("RB"), {TEXT("TAB"), TEXT("]")}, PadAnchors::AnchorRB
            },
            {
                EBindingGroup::Spectate, EBindingContext::SpectateOnly,
                TEXT("Previous Focus Car"), TEXT("\u5207\u6362\u4E0A\u4E00\u8F86\u7126\u70B9\u8F66"),
                TEXT("Multi-car spectate previous rival"), TEXT("\u89C2\u6218\u591A\u8F66\u8D5B\u4E8B\u5207\u56DE\u4E0A\u4E00\u8F86\u7126\u70B9\u8F66"),
                TEXT("LB"), {TEXT("["), nullptr}, PadAnchors::AnchorLB
            },
            {
                EBindingGroup::Spectate, EBindingContext::SpectateOnly,
                TEXT("Jump to Car Slot"), TEXT("\u76F4\u8FBE\u6307\u5B9A\u8F66\u4F4D"),
                TEXT("Direct focus switch in multi-car spectate"), TEXT("\u89C2\u6218\u591A\u8F66\u8D5B\u4E8B\u6309\u8F66\u4F4D\u5FEB\u901F\u5207\u955C"),
                nullptr, {TEXT("1 - 9"), nullptr}, FVector2f(0.5f, 0.5f)
            },
            {
                EBindingGroup::Spectate, EBindingContext::SpectateOnly,
                TEXT("Broadcast HUD Mode"), TEXT("\u8F6C\u64AD / \u9A7E\u9A76\u89C6\u56FE\u5207\u6362"),
                TEXT("Toggle GTWC Lower-Third vs full telemetry strip"), TEXT("\u5728 GTWC \u8F6C\u64AD\u4E0B\u4E09\u5206\u4E4B\u4E00\u6761\u4E0E\u5B8C\u6574\u9A7E\u9A76\u9065\u6D4B\u95F4\u5207\u6362"),
                TEXT("Y"), {TEXT("K"), nullptr}, PadAnchors::AnchorY
            },
            {
                EBindingGroup::Spectate, EBindingContext::All,
                TEXT("Finish Skip / Results"), TEXT("\u51B2\u7EBF\u5FEB\u8FDB / \u7ED3\u7B97\u699C\u5355"),
                TEXT("0.8s after line, manual cooldown, or spectate end"), TEXT("\u51B2\u7EBF 0.8s \u540E\u3001\u624B\u52A8\u51B7\u5374\u5708\u6216\u89C2\u6218\u5934\u8F66\u5B8C\u8D5B\u53EF\u7528"),
                TEXT("A"), {TEXT("ENTER"), TEXT("SPACE")}, PadAnchors::AnchorA
            },

            // --- 04. System, Menu & Debug ---
            {
                EBindingGroup::SystemDebug, EBindingContext::All,
                TEXT("Pause Menu / Back"), TEXT("\u6682\u505C\u83DC\u5355 / \u8FD4\u56DE"),
                TEXT("Pause in-race; close Settings / go back"), TEXT("\u8D5B\u4E2D\u6682\u505C\uFF1B\u83DC\u5355\u4E0E\u8BBE\u7F6E\u5185\u8FD4\u56DE"),
                TEXT("MENU"), {TEXT("ESC"), nullptr}, PadAnchors::AnchorMenu
            },
            {
                EBindingGroup::SystemDebug, EBindingContext::All,
                TEXT("Toggle Settings"), TEXT("\u76F4\u8FBE\u8BBE\u7F6E\u9875"),
                TEXT("Open/close anytime in menu, pause, or race"), TEXT("\u4E3B\u83DC\u5355 / \u6682\u505C / \u8D5B\u4E2D\u968F\u65F6\u5F00\u5173\u8BBE\u7F6E"),
                nullptr, {TEXT("F1"), nullptr}, FVector2f(0.5f, 0.5f)
            },
            {
                EBindingGroup::SystemDebug, EBindingContext::All,
                TEXT("Quick Return to Menu"), TEXT("\u5FEB\u901F\u8FD4\u56DE\u4E3B\u83DC\u5355"),
                TEXT("Exit active drive or spectate session"), TEXT("\u8D5B\u4E2D\u4E00\u952E\u9000\u51FA\u5F53\u524D\u8D5B\u4E8B"),
                nullptr, {TEXT("M"), nullptr}, FVector2f(0.5f, 0.5f)
            },
            {
                EBindingGroup::SystemDebug, EBindingContext::MenuOnly,
                TEXT("Menu Navigation & Tuning"), TEXT("\u83DC\u5355\u5BFC\u822A\u4E0E\u53C2\u6570\u8C03\u8282"),
                TEXT("Unbound on track; Menu / Settings / Pause only"), TEXT("\u8D5B\u4E2D\u672A\u7ED1\u5B9A \u00B7 \u4EC5\u4E3B\u83DC\u5355 / \u8BBE\u7F6E / \u6682\u505C"),
                TEXT("D-PAD"), {TEXT("ARROWS"), TEXT("WASD")}, PadAnchors::AnchorDPad
            },
            {
                EBindingGroup::SystemDebug, EBindingContext::MenuOnly,
                TEXT("Pages / Settings Tabs"), TEXT("\u5207\u6362\u9875\u9762 / \u8BBE\u7F6E\u5206\u7C7B"),
                TEXT("Menu Q/E pages; Settings [/] tabs"), TEXT("\u4E3B\u83DC\u5355 Q/E \u5207\u9875 \u00B7 \u8BBE\u7F6E [/] \u5207\u5206\u7C7B"),
                nullptr, {TEXT("Q / E"), TEXT("[ / ]")}, FVector2f(0.5f, 0.5f)
            },
            {
                EBindingGroup::SystemDebug, EBindingContext::MenuOnly,
                TEXT("Reset / Apply & Save"), TEXT("\u8BBE\u7F6E\u91CD\u7F6E / \u5E94\u7528\u4FDD\u5B58"),
                TEXT("Editable Settings tabs only (X menu-only)"), TEXT("\u4EC5\u53EF\u7F16\u8F91\u8BBE\u7F6E\u5206\u7C7B\u751F\u6548\uFF08X \u4EC5\u83DC\u5355\u529F\u80FD\uFF09"),
                TEXT("X"), {TEXT("R"), TEXT("F")}, PadAnchors::AnchorX
            },
            {
                EBindingGroup::SystemDebug, EBindingContext::All,
                TEXT("Standings GAP / INT"), TEXT("\u6392\u540D\u699C GAP / INT \u5207\u6362"),
                TEXT("Toggle gap-to-leader vs interval-to-car-ahead (L3 in Spectate)"), TEXT("\u5207\u6362\u8DDD\u5934\u8F66\u65F6\u5DEE\uFF08GAP\uFF09\u4E0E\u8DDD\u524D\u8F66\u95F4\u9694\uFF08INT\uFF09\uFF08\u89C2\u6218 L3\uFF09"),
                TEXT("L3"), {TEXT("G"), nullptr}, PadAnchors::AnchorLS
            },
            {
                EBindingGroup::SystemDebug, EBindingContext::All,
                TEXT("Perf Overlay Cycle"), TEXT("\u6027\u80FD\u76D1\u63A7\u9762\u677F\u5FAA\u73AF"),
                TEXT("Off \u00B7 Compact \u00B7 Detailed"), TEXT("\u5173\u95ED \u00B7 \u7CBE\u7B80 \u00B7 \u8BE6\u7EC6"),
                nullptr, {TEXT("F3"), nullptr}, FVector2f(0.5f, 0.5f)
            },
            {
                EBindingGroup::SystemDebug, EBindingContext::All,
                TEXT("Physics Debug Overlay"), TEXT("\u7269\u7406\u8C03\u8BD5\u9762\u677F\u5F00\u5173"),
                TEXT("Live in-race engineering telemetry"), TEXT("\u8D5B\u4E2D\u5B9E\u65F6\u7269\u7406\u9065\u6D4B\u53E0\u52A0\u5C42"),
                nullptr, {TEXT("F6"), nullptr}, FVector2f(0.5f, 0.5f)
            },
            {
                EBindingGroup::SystemDebug, EBindingContext::All,
                TEXT("Physics Debug Compact"), TEXT("\u7269\u7406\u8C03\u8BD5\u7CBE\u7B80\u5207\u6362"),
                TEXT("Expand or collapse telemetry layout"), TEXT("\u5C55\u5F00\u6216\u6298\u53E0\u8BE6\u7EC6\u9065\u6D4B\u9762\u677F"),
                nullptr, {TEXT("F7"), TEXT("SHIFT+F6")}, FVector2f(0.5f, 0.5f)
            }
        };
        return MakeArrayView(Entries, UE_ARRAY_COUNT(Entries));
    }

    // 12 architectural Gamepad schematic callouts (zero leader-line crossings, context-aware Driving vs Spectate).
    struct FGamepadCalloutSpec
    {
        ECalloutZone Zone = ECalloutZone::LeftCol;
        int32 SlotIndex = 0; // Order within LeftCol (0..3) or RightCol (0..4)
        const TCHAR* Token = TEXT("");
        const TCHAR* SecondaryToken = nullptr; // e.g. "R3" alongside "RS"
        bool bCircleToken = false;
        bool bTriggerLip = false;
        bool bDashedLeader = false;
        FVector2f AnchorNorm = FVector2f(0.5f, 0.5f);
        // Driving context text & accent
        const TCHAR* DriveActionEn = TEXT("");
        const TCHAR* DriveActionZh = TEXT("");
        const TCHAR* DriveNoteEn = TEXT("");
        const TCHAR* DriveNoteZh = TEXT("");
        ECalloutAccent DriveAccent = ECalloutAccent::Brass;
        // Spectate context text & accent
        const TCHAR* SpecActionEn = TEXT("");
        const TCHAR* SpecActionZh = TEXT("");
        const TCHAR* SpecNoteEn = TEXT("");
        const TCHAR* SpecNoteZh = TEXT("");
        ECalloutAccent SpecAccent = ECalloutAccent::Brass;
        bool bDimInSpectate = false;
    };

    inline TArrayView<const FGamepadCalloutSpec> GetGamepadCallouts()
    {
        static const FGamepadCalloutSpec Callouts[] = {
            // Top Center (2 cards): VIEW & MENU
            {
                ECalloutZone::TopLeft, 0, TEXT("VIEW"), nullptr, false, false, false, PadAnchors::AnchorView,
                TEXT("Switch Driving Camera"), TEXT("\u5207\u6362\u9A7E\u9A76\u89C6\u89D2"),
                TEXT("Close \u00B7 Far \u00B7 Hood"), TEXT("\u8FD1\u666F\u8FFD\u5C3E \u00B7 \u8FDC\u666F\u8FFD\u5C3E \u00B7 \u673A\u76D6"),
                ECalloutAccent::Brass,
                TEXT("Switch Spectate Camera"), TEXT("\u5207\u6362\u89C2\u6218\u673A\u4F4D"),
                TEXT("TV Broadcast \u00B7 Close \u00B7 Far \u00B7 Hood"), TEXT("TV \u8F6C\u64AD \u00B7 \u8FD1\u666F \u00B7 \u8FDC\u666F \u00B7 \u673A\u76D6"),
                ECalloutAccent::Brass, false
            },
            {
                ECalloutZone::TopRight, 0, TEXT("MENU"), nullptr, false, false, false, PadAnchors::AnchorMenu,
                TEXT("Pause Menu"), TEXT("\u6682\u505C\u83DC\u5355"),
                TEXT("In-race pause \u00B7 Close in Settings"), TEXT("\u8D5B\u4E2D\u6682\u505C \u00B7 \u8BBE\u7F6E\u5185\u6309\u6B64\u5173\u95ED"),
                ECalloutAccent::Brass,
                TEXT("Pause Menu"), TEXT("\u6682\u505C\u83DC\u5355"),
                TEXT("In-race pause \u00B7 Close in Settings"), TEXT("\u8D5B\u4E2D\u6682\u505C \u00B7 \u8BBE\u7F6E\u5185\u6309\u6B64\u5173\u95ED"),
                ECalloutAccent::Brass, false
            },

            // Left Column (4 cards): LT, LB, LS, D-PAD
            {
                ECalloutZone::LeftCol, 0, TEXT("LT"), nullptr, false, true, false, PadAnchors::AnchorLT,
                TEXT("Brake / Reverse"), TEXT("\u5239\u8F66 / \u5012\u8F66"),
                TEXT("Analog trigger \u00B7 Prev Settings tab"), TEXT("\u7EBF\u6027\u6A21\u62DF\u6273\u673A \u00B7 \u8BBE\u7F6E\u5185\u4E0A\u4E00\u5206\u7C7B"),
                ECalloutAccent::Crimson,
                TEXT("Unbound in Spectate"), TEXT("\u89C2\u6218\u672A\u7ED1\u5B9A"),
                TEXT("Brake in Drive \u00B7 Prev Settings tab"), TEXT("\u9A7E\u9A76\u6A21\u5F0F\u4E3A\u5239\u8F66 \u00B7 \u8BBE\u7F6E\u5185\u4E0A\u4E00\u5206\u7C7B"),
                ECalloutAccent::Muted, true
            },
            {
                ECalloutZone::LeftCol, 1, TEXT("LB"), nullptr, false, false, false, PadAnchors::AnchorLB,
                TEXT("Shift Down (GT3)"), TEXT("\u624B\u52A8\u964D\u6321\uFF08GT3\uFF09"),
                TEXT("Sequential box \u00B7 Spectate prev car"), TEXT("\u5E8F\u5217\u5F0F\u53D8\u901F\u7BB1 \u00B7 \u89C2\u6218\u5207\u4E0A\u4E00\u8F66"),
                ECalloutAccent::Brass,
                TEXT("Previous Focus Car"), TEXT("\u5207\u6362\u4E0A\u4E00\u8F86\u7126\u70B9\u8F66"),
                TEXT("Spectate focus \u00B7 Prev menu page"), TEXT("\u89C2\u6218\u4E13\u5C5E \u00B7 \u83DC\u5355\u4E2D\u5207\u4E0A\u4E00\u9875"),
                ECalloutAccent::Crimson, false
            },
            {
                ECalloutZone::LeftCol, 2, TEXT("LS"), TEXT("L3"), true, false, false, PadAnchors::AnchorLS,
                TEXT("Steer  \u00B7  Press L3 MFD Page"), TEXT("\u5DE6\u53F3\u8F6C\u5411  \u00B7  \u6309 L3 \u5207 MFD \u9875"),
                TEXT("Tuned in Controls \u00B7 L3 cycles MFD"), TEXT("\u53D7\u64CD\u63A7\u9875\u66F2\u7EBF\u8C03\u8282 \u00B7 L3 \u5FAA\u73AF\u5207\u6362 MFD \u9875\u9762"),
                ECalloutAccent::Crimson,
                TEXT("Press L3 Standings GAP / INT"), TEXT("\u6309 L3 \u5207\u6362 GAP / INT"),
                TEXT("Leader gap vs interval \u00B7 Menu nav"), TEXT("\u5207\u6362\u8DDD\u5934\u8F66/\u524D\u8F66\u65F6\u5DEE \u00B7 \u83DC\u5355\u5BFC\u822A"),
                ECalloutAccent::Brass, false
            },
            {
                ECalloutZone::LeftCol, 3, TEXT("D-PAD"), nullptr, false, false, true, PadAnchors::AnchorDPad,
                TEXT("MFD Live Tuning (BB/TC/ABS)"), TEXT("\u8D5B\u4E2D MFD \u5B9E\u65F6\u8C03\u53C2"),
                TEXT("Up/Down row \u00B7 Left/Right tune \u00B7 Menu nav"), TEXT("\u4E0A\u4E0B\u9009\u884C \u00B7 \u5DE6\u53F3\u8C03 BB/TC/ABS \u00B7 \u83DC\u5355\u5BFC\u822A"),
                ECalloutAccent::Brass,
                TEXT("Menu Navigation & Tuning"), TEXT("\u83DC\u5355\u5BFC\u822A\u4E0E\u53C2\u6570\u8C03\u8282"),
                TEXT("Unbound in Spectate \u00B7 Menu / Settings / Pause"), TEXT("\u89C2\u6218\u672A\u7ED1\u5B9A \u00B7 \u4EC5\u4E3B\u83DC\u5355 / \u8BBE\u7F6E / \u6682\u505C"),
                ECalloutAccent::Muted, true
            },

            // Right Column (5 cards): RT, RB, Y, B, A (+ X menu-only notation)
            {
                ECalloutZone::RightCol, 0, TEXT("RT"), nullptr, false, true, false, PadAnchors::AnchorRT,
                TEXT("Throttle"), TEXT("\u6CB9\u95E8"),
                TEXT("Analog trigger \u00B7 Next Settings tab"), TEXT("\u7EBF\u6027\u6A21\u62DF\u6273\u673A \u00B7 \u8BBE\u7F6E\u5185\u4E0B\u4E00\u5206\u7C7B"),
                ECalloutAccent::Crimson,
                TEXT("Unbound in Spectate"), TEXT("\u89C2\u6218\u672A\u7ED1\u5B9A"),
                TEXT("Throttle in Drive \u00B7 Next Settings tab"), TEXT("\u9A7E\u9A76\u6A21\u5F0F\u4E3A\u6CB9\u95E8 \u00B7 \u8BBE\u7F6E\u5185\u4E0B\u4E00\u5206\u7C7B"),
                ECalloutAccent::Muted, true
            },
            {
                ECalloutZone::RightCol, 1, TEXT("RB"), nullptr, false, false, false, PadAnchors::AnchorRB,
                TEXT("Shift Up (GT3)"), TEXT("\u624B\u52A8\u5347\u6321\uFF08GT3\uFF09"),
                TEXT("Sequential box \u00B7 Spectate next car"), TEXT("\u5E8F\u5217\u5F0F\u53D8\u901F\u7BB1 \u00B7 \u89C2\u6218\u5207\u4E0B\u4E00\u8F66"),
                ECalloutAccent::Brass,
                TEXT("Next Focus Car"), TEXT("\u5207\u6362\u4E0B\u4E00\u8F86\u7126\u70B9\u8F66"),
                TEXT("Spectate focus \u00B7 Next menu page"), TEXT("\u89C2\u6218\u4E13\u5C5E \u00B7 \u83DC\u5355\u4E2D\u5207\u4E0B\u4E00\u9875"),
                ECalloutAccent::Crimson, false
            },
            {
                ECalloutZone::RightCol, 2, TEXT("Y"), nullptr, true, false, false, PadAnchors::AnchorY,
                TEXT("Recover to Track"), TEXT("\u590D\u4F4D\u653E\u56DE\u8D5B\u9053"),
                TEXT("Off-track / flipped / stuck only"), TEXT("\u4EC5\u51FA\u754C / \u7FFB\u8F66 / \u5361\u4F4F\u65F6\u751F\u6548"),
                ECalloutAccent::Brass,
                TEXT("Broadcast HUD Mode"), TEXT("\u8F6C\u64AD / \u9A7E\u9A76\u89C6\u56FE\u5207\u6362"),
                TEXT("GTWC Lower-Third vs telemetry strip"), TEXT("GTWC \u8F6C\u64AD\u6761\u4E0E\u5B8C\u6574\u9065\u6D4B\u95F4\u5207\u6362"),
                ECalloutAccent::Crimson, false
            },
            {
                ECalloutZone::RightCol, 3, TEXT("B"), nullptr, true, false, false, PadAnchors::AnchorB,
                TEXT("Car Inspect Camera"), TEXT("\u8F66\u8F86\u68C0\u89C6\u955C\u5934"),
                TEXT("Toggle orbit inspect \u00B7 Back in menus"), TEXT("\u5F00\u5173\u81EA\u7531\u68C0\u89C6 \u00B7 \u83DC\u5355\u5185\u8FD4\u56DE"),
                ECalloutAccent::Brass,
                TEXT("Car Inspect Camera"), TEXT("\u8F66\u8F86\u68C0\u89C6\u955C\u5934"),
                TEXT("Toggle orbit inspect \u00B7 Back in menus"), TEXT("\u5F00\u5173\u81EA\u7531\u68C0\u89C6 \u00B7 \u83DC\u5355\u5185\u8FD4\u56DE"),
                ECalloutAccent::Brass, false
            },
            {
                ECalloutZone::RightCol, 4, TEXT("A"), nullptr, true, false, false, PadAnchors::AnchorA,
                TEXT("Finish Skip / Cooldown"), TEXT("\u51B2\u7EBF\u5FEB\u8FDB / \u51B7\u5374\u5708\u7ED3\u7B97"),
                TEXT("0.8s after line \u00B7 X menu-only"), TEXT("\u51B2\u7EBF 0.8s \u540E\u53EF\u7528 \u00B7 X \u4EC5\u83DC\u5355\u529F\u80FD"),
                ECalloutAccent::Brass,
                TEXT("Open Race Results"), TEXT("\u6253\u5F00\u8D5B\u540E\u7ED3\u7B97\u699C\u5355"),
                TEXT("Leader finish wait \u00B7 X TV Auto-Battle"), TEXT("\u5934\u8F66\u5B8C\u8D5B\u7B49\u5F85 \u00B7 X TV \u81EA\u52A8\u5BF9\u51B3"),
                ECalloutAccent::Crimson, false
            },

            // Bottom Center (1 wide card): RS + R3
            {
                ECalloutZone::BottomCenter, 0, TEXT("RS"), TEXT("R3"), true, false, false, PadAnchors::AnchorRS,
                TEXT("Free Look  \u00B7  Press R3 Rear Glance"), TEXT("\u81EA\u7531\u73AF\u987E\u89C6\u89D2  \u00B7  \u6309\u4E0B R3 \u5411\u540E\u770B"),
                TEXT("Spring recenter \u00B7 Inspect orbit \u00B7 Showroom orbit"), TEXT("\u9A7E\u9A76\u677E\u5F00\u81EA\u52A8\u56DE\u6B63 \u00B7 \u68C0\u89C6\u6A21\u5F0F\u65CB\u8F6C \u00B7 \u5C55\u5385\u65CB\u8F6C\u8F66\u8F86"),
                ECalloutAccent::Brass,
                TEXT("Free Look  \u00B7  Press R3 Rear Glance"), TEXT("\u81EA\u7531\u73AF\u987E\u89C6\u89D2  \u00B7  \u6309\u4E0B R3 \u5411\u540E\u770B"),
                TEXT("Spring recenter \u00B7 Inspect orbit \u00B7 Showroom orbit"), TEXT("\u9A7E\u9A76\u677E\u5F00\u81EA\u52A8\u56DE\u6B63 \u00B7 \u68C0\u89C6\u6A21\u5F0F\u65CB\u8F6C \u00B7 \u5C55\u5385\u65CB\u8F6C\u8F66\u8F86"),
                ECalloutAccent::Brass, false
            }
        };
        return MakeArrayView(Callouts, UE_ARRAY_COUNT(Callouts));
    }

    // Categorized 3-column Keyboard Matrix entries (single screen, zero scroll).
    struct FKeyboardMatrixRow
    {
        int32 SectionIndex = 0; // 0=Driving(Col0), 1=Camera(Col1), 2=Spectate(Col1), 3=System(Col2), 4=Telemetry(Col2)
        const TCHAR* ActionEn = TEXT("");
        const TCHAR* ActionZh = TEXT("");
        const TCHAR* NoteEn = TEXT("");
        const TCHAR* NoteZh = TEXT("");
        const TCHAR* KeysEn[4] = {nullptr, nullptr, nullptr, nullptr}; // Up to 4 chips or separator "/" / "-"
        const TCHAR* KeysZh[4] = {nullptr, nullptr, nullptr, nullptr}; // Optional zh override (e.g. RMB DRAG)
        bool bPrimaryAccent = false;
    };

    inline TArrayView<const FKeyboardMatrixRow> GetKeyboardMatrixRows()
    {
        static const FKeyboardMatrixRow Rows[] = {
            // Section 0: 01 / DRIVING & SHIFTING (Column 0, 7 rows)
            {
                0, TEXT("Throttle"), TEXT("\u6CB9\u95E8"),
                TEXT("Full acceleration"), TEXT("\u5168\u6CB9\u95E8\u52A0\u901F"),
                {TEXT("W"), nullptr, nullptr, nullptr}, {nullptr, nullptr, nullptr, nullptr}, true
            },
            {
                0, TEXT("Brake / Reverse"), TEXT("\u5239\u8F66 / \u5012\u8F66"),
                TEXT("Brake or reverse from stop"), TEXT("\u5236\u52A8\u6216\u9759\u6B62\u540E\u5012\u8F66"),
                {TEXT("S"), nullptr, nullptr, nullptr}, {nullptr, nullptr, nullptr, nullptr}, true
            },
            {
                0, TEXT("Steer Left / Right"), TEXT("\u5411\u5DE6 / \u5411\u53F3\u8F6C\u5411"),
                TEXT("Tuned by sensitivity & speed decay"), TEXT("\u53D7\u8F6C\u5411\u7075\u654F\u5EA6\u4E0E\u901F\u5EA6\u8870\u51CF\u8C03\u8282"),
                {TEXT("A"), TEXT("D"), nullptr, nullptr}, {nullptr, nullptr, nullptr, nullptr}, true
            },
            {
                0, TEXT("Shift Up (GT3)"), TEXT("\u624B\u52A8\u5347\u6321\uFF08GT3\uFF09"),
                TEXT("Sequential box \u00B7 Auto override"), TEXT("\u5E8F\u5217\u5F0F\u53D8\u901F\u7BB1 \u00B7 \u81EA\u52A8\u6321\u53EF\u4E34\u65F6\u5E72\u9884"),
                {TEXT("L-SHIFT"), nullptr, nullptr, nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },
            {
                0, TEXT("Shift Down (GT3)"), TEXT("\u624B\u52A8\u964D\u6321\uFF08GT3\uFF09"),
                TEXT("Sequential box (N/A on EV)"), TEXT("\u5E8F\u5217\u5F0F\u53D8\u901F\u7BB1\uFF08\u7EAF\u7535\u8F66\u578B\u4E0D\u9002\u7528\uFF09"),
                {TEXT("L-CTRL"), nullptr, nullptr, nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },
            {
                0, TEXT("Recover to Track"), TEXT("\u590D\u4F4D\u653E\u56DE\u8D5B\u9053"),
                TEXT("Off-track, flipped, or stuck only"), TEXT("\u4EC5\u9A76\u79BB\u8D5B\u9053\u3001\u7FFB\u8F66\u6216\u5361\u4F4F\u65F6\u751F\u6548"),
                {TEXT("R"), TEXT("/"), TEXT("Y"), nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },
            {
                0, TEXT("Brake Cue Toggle"), TEXT("\u5239\u8F66\u63D0\u793A\u5F00\u5173"),
                TEXT("Toggle corner braking cue HUD"), TEXT("\u8D5B\u4E2D\u5B9E\u65F6\u663E\u9690\u5165\u5F2F\u5239\u8F66\u6307\u5F15"),
                {TEXT("B"), nullptr, nullptr, nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },
            {
                0, TEXT("MFD Live Tuning"), TEXT("MFD \u5B9E\u65F6\u8C03\u53C2"),
                TEXT("Row Up/Dn \u00B7 BB/TC/ABS Left/Right"), TEXT("\u4E0A\u4E0B\u9009\u884C \u00B7 \u5DE6\u53F3\u6216 [ ] \u8C03 BB/TC/ABS"),
                {TEXT("ARROWS"), TEXT("/"), TEXT("[ ]"), nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },
            {
                0, TEXT("Cycle MFD Page"), TEXT("\u5207\u6362 MFD \u9875\u9762"),
                TEXT("Elec \u00B7 Tyres \u00B7 Relative \u00B7 Stint \u00B7 Off"), TEXT("\u7535\u63A7 \u00B7 \u8F6E\u80CE \u00B7 \u76F8\u5BF9\u8F66\u8DDD \u00B7 \u5708\u901F \u00B7 \u9690\u85CF"),
                {TEXT("N"), nullptr, nullptr, nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },

            // Section 1: 02 / CAMERA & INSPECT (Column 1 top, 4 rows)
            {
                1, TEXT("Switch Driving Camera"), TEXT("\u5207\u6362\u9A7E\u9A76\u89C6\u89D2"),
                TEXT("Close \u00B7 Far \u00B7 Hood"), TEXT("\u8FD1\u666F\u8FFD\u5C3E \u00B7 \u8FDC\u666F\u8FFD\u5C3E \u00B7 \u673A\u76D6"),
                {TEXT("V"), nullptr, nullptr, nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },
            {
                1, TEXT("Rear / Side Glance"), TEXT("\u5411\u540E\u770B / \u5DE6\u53F3\u4FA7\u89C6"),
                TEXT("Hold to glance, release to return"), TEXT("\u6309\u4F4F\u89E6\u53D1\uFF0C\u677E\u5F00\u5373\u65F6\u6062\u590D"),
                {TEXT("C"), TEXT("/"), TEXT("Q"), TEXT("E")}, {nullptr, nullptr, nullptr, nullptr}, false
            },
            {
                1, TEXT("Free Look Orbit"), TEXT("\u81EA\u7531\u73AF\u987E\u89C6\u89D2"),
                TEXT("Hold drag; spring recenter"), TEXT("\u6309\u4F4F\u62D6\u52A8\uFF0C\u677E\u5F00\u5F39\u7C27\u56DE\u6B63"),
                {TEXT("RMB DRAG"), nullptr, nullptr, nullptr}, {TEXT("\u53F3\u952E\u62D6\u52A8"), nullptr, nullptr, nullptr}, false
            },
            {
                1, TEXT("Car Inspect Mode"), TEXT("\u8F66\u8F86\u68C0\u89C6\u6A21\u5F0F"),
                TEXT("Arrows orbit \u00B7 PgUp/PgDn zoom"), TEXT("\u65B9\u5411\u952E\u65CB\u8F6C \u00B7 PgUp/PgDn \u7F29\u653E"),
                {TEXT("I"), nullptr, nullptr, nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },

            // Section 2: 03 / SPECTATE & FINISH (Column 1 bottom, 3 rows)
            {
                2, TEXT("Cycle Focus Car"), TEXT("\u5207\u6362\u7126\u70B9\u8F66"),
                TEXT("Prev / Next (or click standings)"), TEXT("\u4E0A\u4E00\u8F86 / \u4E0B\u4E00\u8F86\uFF08\u4EA6\u652F\u6301\u70B9\u51FB\u6392\u540D\uFF09"),
                {TEXT("["), TEXT("]"), TEXT("/"), TEXT("TAB")}, {nullptr, nullptr, nullptr, nullptr}, false
            },
            {
                2, TEXT("Jump to Car Slot"), TEXT("\u76F4\u8FBE\u6307\u5B9A\u8F66\u4F4D"),
                TEXT("Quick switch in multi-car spectate"), TEXT("\u89C2\u6218\u591A\u8F66\u8D5B\u4E8B\u5FEB\u901F\u5207\u955C"),
                {TEXT("1"), TEXT("\u2013"), TEXT("9"), nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },
            {
                2, TEXT("Finish Skip / Results"), TEXT("\u51B2\u7EBF\u5FEB\u8FDB / \u7ED3\u7B97\u699C\u5355"),
                TEXT("0.8s after finish or manual cooldown"), TEXT("\u51B2\u7EBF 0.8s \u540E\u6216\u624B\u52A8\u51B7\u5374\u5708\u53EF\u7528"),
                {TEXT("ENTER"), TEXT("/"), TEXT("SPACE"), nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },
            {
                2, TEXT("Broadcast HUD View"), TEXT("\u8F6C\u64AD / \u9A7E\u9A76\u89C6\u56FE\u5207\u6362"),
                TEXT("GTWC Lower-Third vs driving strip"), TEXT("GTWC \u8F6C\u64AD\u6761\u4E0E\u5B8C\u6574\u9065\u6D4B\u95F4\u5207\u6362"),
                {TEXT("K"), nullptr, nullptr, nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },

            // Section 3: 04 / SYSTEM & MENU (Column 2 top, 5 rows)
            {
                3, TEXT("Pause Menu / Back"), TEXT("\u6682\u505C\u83DC\u5355 / \u8FD4\u56DE"),
                TEXT("Pause in-race; back in menus"), TEXT("\u8D5B\u4E2D\u6682\u505C\uFF1B\u83DC\u5355\u5185\u8FD4\u56DE\u4E0A\u7EA7"),
                {TEXT("ESC"), nullptr, nullptr, nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },
            {
                3, TEXT("Toggle Settings"), TEXT("\u76F4\u8FBE\u8BBE\u7F6E\u9875"),
                TEXT("Open/close anytime in menu or race"), TEXT("\u4E3B\u83DC\u5355 / \u6682\u505C / \u8D5B\u4E2D\u968F\u65F6\u5F00\u5173"),
                {TEXT("F1"), nullptr, nullptr, nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },
            {
                3, TEXT("Quick Return to Menu"), TEXT("\u5FEB\u901F\u8FD4\u56DE\u4E3B\u83DC\u5355"),
                TEXT("Exit active session immediately"), TEXT("\u8D5B\u4E2D\u4E00\u952E\u9000\u51FA\u5F53\u524D\u8D5B\u4E8B"),
                {TEXT("M"), nullptr, nullptr, nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },
            {
                3, TEXT("Pages / Settings Tabs"), TEXT("\u5207\u6362\u9875\u9762 / \u8BBE\u7F6E\u5206\u7C7B"),
                TEXT("Menu Q/E pages \u00B7 Settings [/] tabs"), TEXT("\u4E3B\u83DC\u5355 Q/E \u5207\u9875 \u00B7 \u8BBE\u7F6E [/] \u5207\u5206\u7C7B"),
                {TEXT("Q"), TEXT("E"), TEXT("/"), TEXT("[ ]")}, {nullptr, nullptr, nullptr, nullptr}, false
            },
            {
                3, TEXT("Reset / Apply & Save"), TEXT("\u8BBE\u7F6E\u91CD\u7F6E / \u5E94\u7528\u4FDD\u5B58"),
                TEXT("Editable Settings tabs only"), TEXT("\u4EC5\u53EF\u7F16\u8F91\u8BBE\u7F6E\u5206\u7C7B\u751F\u6548"),
                {TEXT("R"), TEXT("/"), TEXT("F"), nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },

            // Section 4: 05 / TELEMETRY & DEBUG (Column 2 bottom, 4 rows)
            {
                4, TEXT("Standings GAP / INT"), TEXT("\u6392\u540D\u699C GAP / INT"),
                TEXT("Leader gap vs car-ahead interval"), TEXT("\u8DDD\u5934\u8F66\u65F6\u5DEE / \u8DDD\u524D\u8F66\u95F4\u9694\u5207\u6362"),
                {TEXT("G"), nullptr, nullptr, nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },
            {
                4, TEXT("Perf Overlay Cycle"), TEXT("\u6027\u80FD\u76D1\u63A7\u9762\u677F\u5FAA\u73AF"),
                TEXT("Off \u00B7 Compact \u00B7 Detailed"), TEXT("\u5173\u95ED \u00B7 \u7CBE\u7B80 \u00B7 \u8BE6\u7EC6"),
                {TEXT("F3"), nullptr, nullptr, nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },
            {
                4, TEXT("Physics Debug Overlay"), TEXT("\u7269\u7406\u8C03\u8BD5\u9762\u677F\u5F00\u5173"),
                TEXT("Live physics telemetry overlay"), TEXT("\u8D5B\u4E2D\u5B9E\u65F6\u7269\u7406\u9065\u6D4B\u53E0\u52A0\u5C42"),
                {TEXT("F6"), nullptr, nullptr, nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            },
            {
                4, TEXT("Physics Debug Compact"), TEXT("\u7269\u7406\u8C03\u8BD5\u7CBE\u7B80\u5207\u6362"),
                TEXT("Expand or collapse telemetry view"), TEXT("\u5C55\u5F00\u6216\u6298\u53E0\u8BE6\u7EC6\u9065\u6D4B\u9762\u677F"),
                {TEXT("F7"), TEXT("/"), TEXT("SHIFT+F6"), nullptr}, {nullptr, nullptr, nullptr, nullptr}, false
            }
        };
        return MakeArrayView(Rows, UE_ARRAY_COUNT(Rows));
    }

    // Pure geometry descriptors for 1600x900 Gamepad schematic callout layout & zero-overlap verification.
    struct FCalloutRect
    {
        float X = 0.f;
        float Y = 0.f;
        float W = 0.f;
        float H = 0.f;

        bool Intersects(const FCalloutRect& O) const
        {
            return X < O.X + O.W && X + W > O.X && Y < O.Y + O.H && Y + H > O.Y;
        }
        bool Inside(float BX, float BY, float BW, float BH) const
        {
            return X >= BX && Y >= BY && (X + W) <= (BX + BW) && (Y + H) <= (BY + BH);
        }
    };

    inline FCalloutRect ComputePadDiagramRect(float WorkspaceX, float WorkspaceW)
    {
        // Exact 1024x640 (8:5 = 1.6) aspect ratio centered horizontally in the workspace.
        const float CX = WorkspaceX + WorkspaceW * 0.5f;
        constexpr float PadW = 544.f;
        constexpr float PadH = 340.f;
        return FCalloutRect{CX - PadW * 0.5f, 332.f, PadW, PadH};
    }

    inline FCalloutRect ComputeCalloutCardRect(const FGamepadCalloutSpec& Spec, float WorkspaceX, float WorkspaceW)
    {
        const float CX = WorkspaceX + WorkspaceW * 0.5f;
        constexpr float SideCardW = 330.f;
        constexpr float SideOffset = 338.f;
        switch (Spec.Zone)
        {
        case ECalloutZone::TopLeft:
            return FCalloutRect{CX - 292.f, 238.f, 280.f, 58.f};
        case ECalloutZone::TopRight:
            return FCalloutRect{CX + 12.f, 238.f, 280.f, 58.f};
        case ECalloutZone::LeftCol:
        {
            // 4 cards: Y = 330, 414, 498, 582 (H = 68, Gap = 16)
            return FCalloutRect{CX - SideOffset - SideCardW, 330.f + float(Spec.SlotIndex) * 84.f, SideCardW, 68.f};
        }
        case ECalloutZone::RightCol:
        {
            // 5 cards: Y = 326, 406, 486, 566, 646 (H = 68, Gap = 12)
            return FCalloutRect{CX + SideOffset, 326.f + float(Spec.SlotIndex) * 80.f, SideCardW, 68.f};
        }
        case ECalloutZone::BottomCenter:
        default:
            return FCalloutRect{CX - 260.f, 724.f, 520.f, 62.f};
        }
    }

    inline TArray<FVector2D> ComputeCalloutLeaderPoints(const FGamepadCalloutSpec& Spec, float WorkspaceX, float WorkspaceW)
    {
        const float CX = WorkspaceX + WorkspaceW * 0.5f;
        const FCalloutRect PadR = ComputePadDiagramRect(WorkspaceX, WorkspaceW);
        const FCalloutRect CardR = ComputeCalloutCardRect(Spec, WorkspaceX, WorkspaceW);
        const FVector2D Anchor(
            double(PadR.X + Spec.AnchorNorm.X * PadR.W),
            double(PadR.Y + Spec.AnchorNorm.Y * PadR.H));

        TArray<FVector2D> Pts;
        switch (Spec.Zone)
        {
        case ECalloutZone::TopLeft:
        case ECalloutZone::TopRight:
            Pts.Add(FVector2D(Anchor.X, double(CardR.Y + CardR.H)));
            Pts.Add(Anchor);
            break;
        case ECalloutZone::LeftCol:
        {
            static constexpr float ElbowOffs[4] = {294.f, 280.f, 266.f, 252.f};
            const float ElbowX = CX - ElbowOffs[FMath::Clamp(Spec.SlotIndex, 0, 3)];
            const double CardY = double(CardR.Y + CardR.H * 0.5f);
            Pts.Add(FVector2D(double(CardR.X + CardR.W), CardY));
            Pts.Add(FVector2D(double(ElbowX), CardY));
            Pts.Add(FVector2D(double(ElbowX), Anchor.Y));
            Pts.Add(Anchor);
            break;
        }
        case ECalloutZone::RightCol:
        {
            static constexpr float ElbowOffs[5] = {294.f, 280.f, 266.f, 252.f, 238.f};
            const float ElbowX = CX + ElbowOffs[FMath::Clamp(Spec.SlotIndex, 0, 4)];
            const double CardY = double(CardR.Y + CardR.H * 0.5f);
            Pts.Add(FVector2D(double(CardR.X), CardY));
            Pts.Add(FVector2D(double(ElbowX), CardY));
            Pts.Add(FVector2D(double(ElbowX), Anchor.Y));
            Pts.Add(Anchor);
            break;
        }
        case ECalloutZone::BottomCenter:
        default:
            Pts.Add(FVector2D(Anchor.X, double(CardR.Y)));
            Pts.Add(Anchor);
            break;
        }
        return Pts;
    }
}
