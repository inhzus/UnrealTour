#include "CoreMinimal.h"
#include "TourInputGlyphs.h"
#include "TourLocalization.h"
#include "../TourDisplay.h"
#include "../HUD/TourSlatePauseMenu.h"
#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
    struct FScopedInputAndLangRestore
    {
        ETourInputDevice SavedDevice;
        ETourLanguage SavedLang;
        FScopedInputAndLangRestore()
            : SavedDevice(TourInput::GetActiveDevice())
            , SavedLang(TourLoc::GetLanguage())
        {
        }
        ~FScopedInputAndLangRestore()
        {
            TourInput::ResetActiveDeviceTracker(SavedDevice);
            TourLoc::SetLanguage(SavedLang);
        }
    };

    bool ContainsAnyToken(const FString& Str, std::initializer_list<const TCHAR*> Forbidden)
    {
        for (const TCHAR* Tok : Forbidden)
        {
            if (Str.Contains(Tok, ESearchCase::CaseSensitive))
            {
                return true;
            }
        }
        return false;
    }
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMenuInputGlyphsTest, "UnrealTour.Menu.InputGlyphs",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourMenuInputGlyphsTest::RunTest(const FString&)
{
    FScopedInputAndLangRestore Guard;

    // 1. Live active input device tracker: instant switching + >6 px mouse jitter rejection + 0.22 analog deadzone.
    {
        TourInput::FDeviceTracker Tracker;
        Tracker.Reset(ETourInputDevice::KeyboardMouse);
        TestEqual(TEXT("Tracker defaults to KeyboardMouse"), Tracker.GetDevice(), ETourInputDevice::KeyboardMouse);

        // Sub-deadzone gamepad stick/trigger movement must NOT switch away from KB/M.
        TestFalse(TEXT("Analog stick at 0.21 stays on KeyboardMouse"), Tracker.NotifyAnalog(EKeys::Gamepad_LeftX, 0.21f));
        TestFalse(TEXT("Analog stick at -0.22 stays on KeyboardMouse"), Tracker.NotifyAnalog(EKeys::Gamepad_LeftY, -0.22f));
        TestEqual(TEXT("Still KeyboardMouse below deadzone"), Tracker.GetDevice(), ETourInputDevice::KeyboardMouse);

        // Analog stick/trigger past 0.22 deadzone switches instantly to Gamepad.
        TestTrue(TEXT("Analog stick at 0.25 switches to Gamepad"), Tracker.NotifyAnalog(EKeys::Gamepad_LeftX, 0.25f));
        TestEqual(TEXT("Now Gamepad after analog input"), Tracker.GetDevice(), ETourInputDevice::Gamepad);

        // Desk vibration / micro mouse jitter MUST NOT flicker back to KB/M.
        for (int32 I = 0; I < 10; ++I)
        {
            TestFalse(TEXT("Desk jitter +2px stays Gamepad"), Tracker.NotifyMouseDelta(FVector2D(2.0, 1.0)));
            TestFalse(TEXT("Desk jitter -2px stays Gamepad"), Tracker.NotifyMouseDelta(FVector2D(-2.0, -1.0)));
        }
        TestFalse(TEXT("Small 5.5px drift stays Gamepad"), Tracker.NotifyMouseDelta(FVector2D(5.5, 0.0)));
        TestEqual(TEXT("Gamepad survives desk jitter & <=6px drift"), Tracker.GetDevice(), ETourInputDevice::Gamepad);

        // Crossing >6px cumulative displacement switches cleanly to KeyboardMouse.
        TestTrue(TEXT("Crossing >6px mouse movement switches to KeyboardMouse"), Tracker.NotifyMouseDelta(FVector2D(1.5, 0.0)));
        TestEqual(TEXT("Now KeyboardMouse after >6px pointer movement"), Tracker.GetDevice(), ETourInputDevice::KeyboardMouse);

        // Any Gamepad button switches immediately back to Gamepad.
        TestTrue(TEXT("Gamepad A switches back to Gamepad"), Tracker.NotifyKey(EKeys::Gamepad_FaceButton_Bottom));
        TestEqual(TEXT("Now Gamepad after button press"), Tracker.GetDevice(), ETourInputDevice::Gamepad);

        // Mouse position sampling: first sample establishes anchor without switching; >6px delta switches.
        TestFalse(TEXT("First mouse position sample anchors without switching"), Tracker.NotifyMousePosition(FVector2D(500.0, 300.0)));
        TestFalse(TEXT("3px move stays Gamepad"), Tracker.NotifyMousePosition(FVector2D(503.0, 300.0)));
        TestTrue(TEXT("8px total move switches to KeyboardMouse"), Tracker.NotifyMousePosition(FVector2D(508.0, 300.0)));
        TestEqual(TEXT("Now KeyboardMouse after position move"), Tracker.GetDevice(), ETourInputDevice::KeyboardMouse);

        // Gamepad trigger axis past deadzone switches to Gamepad; keyboard key or click switches back.
        TestTrue(TEXT("Trigger axis 0.30 switches to Gamepad"), Tracker.NotifyAnalog(EKeys::Gamepad_RightTriggerAxis, 0.30f));
        TestTrue(TEXT("Escape key switches to KeyboardMouse"), Tracker.NotifyKey(EKeys::Escape));
        TestTrue(TEXT("Gamepad LB switches to Gamepad"), Tracker.NotifyKey(EKeys::Gamepad_LeftShoulder));
        TestTrue(TEXT("Mouse click switches to KeyboardMouse"), Tracker.NotifyMouseClick());

        // CLI device string parsing round-trip.
        ETourInputDevice Parsed = ETourInputDevice::KeyboardMouse;
        TestTrue(TEXT("Parse gamepad"), TourInput::TryParseDevice(TEXT("gamepad"), Parsed) && Parsed == ETourInputDevice::Gamepad);
        TestTrue(TEXT("Parse kbm"), TourInput::TryParseDevice(TEXT("kbm"), Parsed) && Parsed == ETourInputDevice::KeyboardMouse);
        TestFalse(TEXT("Reject unknown device"), TourInput::TryParseDevice(TEXT("joystick99"), Parsed));
    }

    // 2. Glyph silhouette geometry & metadata invariants (circular ABXY, distinct LB/RB vs LT/RT).
    {
        for (uint8 Raw = 0; Raw < uint8(ETourGlyph::Count); ++Raw)
        {
            const ETourGlyph G = ETourGlyph(Raw);
            const FVector2D Sz = TourInput::MeasureGlyphSlate(G, 1.f);
            TestTrue(*FString::Printf(TEXT("Glyph %d has positive dimensions"), Raw), Sz.X > 10.0 && Sz.Y > 10.0);
            TestTrue(*FString::Printf(TEXT("Glyph %d has non-empty token"), Raw), FCString::Strlen(TourInput::GlyphTextToken(G)) > 0);
        }

        const FVector2D SzA = TourInput::MeasureGlyphSlate(ETourGlyph::PadA, 1.f);
        const FVector2D SzB = TourInput::MeasureGlyphSlate(ETourGlyph::PadB, 1.f);
        const FVector2D SzX = TourInput::MeasureGlyphSlate(ETourGlyph::PadX, 1.f);
        const FVector2D SzY = TourInput::MeasureGlyphSlate(ETourGlyph::PadY, 1.f);
        TestTrue(TEXT("ABXY face buttons are true circles (W == H)"),
            FMath::IsNearlyEqual(SzA.X, SzA.Y) && FMath::IsNearlyEqual(SzB.X, SzB.Y) &&
            FMath::IsNearlyEqual(SzX.X, SzX.Y) && FMath::IsNearlyEqual(SzY.X, SzY.Y));

        const FVector2D SzLB = TourInput::MeasureGlyphSlate(ETourGlyph::PadLB, 1.f);
        const FVector2D SzLT = TourInput::MeasureGlyphSlate(ETourGlyph::PadLT, 1.f);
        TestTrue(TEXT("LB bumper is wider & lower-profile than taller LT trigger"),
            SzLB.X > SzLT.X && SzLT.Y > SzLB.Y);
    }

    // 3. Zero mixed-device prompts across ALL screens in BOTH Gamepad and KeyboardMouse AND BOTH EN & zh-CN!
    const ETourLanguage Langs[2] = {ETourLanguage::English, ETourLanguage::SimplifiedChinese};
    const ETourInputDevice Devices[2] = {ETourInputDevice::Gamepad, ETourInputDevice::KeyboardMouse};

    for (ETourLanguage Lang : Langs)
    {
        TourLoc::SetLanguage(Lang);
        for (ETourInputDevice Dev : Devices)
        {
            TourInput::SetActiveDevice(Dev);
            const bool bPad = (Dev == ETourInputDevice::Gamepad);
            const TCHAR* Tag = (Lang == ETourLanguage::English)
                ? (bPad ? TEXT("EN/Gamepad") : TEXT("EN/KBM"))
                : (bPad ? TEXT("ZH/Gamepad") : TEXT("ZH/KBM"));

            // Check every prompt strip item belongs strictly to the active device.
            auto VerifyStrip = [&](const TCHAR* Name, const TArray<TourInput::FPromptItem>& Items)
            {
                TestTrue(*FString::Printf(TEXT("[%s] %s non-empty"), Tag, Name), Items.Num() > 0);
                for (const TourInput::FPromptItem& It : Items)
                {
                    TestEqual(*FString::Printf(TEXT("[%s] %s primary glyph matches active device"), Tag, Name),
                        TourInput::IsGamepadGlyph(It.Glyph), bPad);
                    if (It.SecondaryGlyph != ETourGlyph::Count)
                    {
                        TestEqual(*FString::Printf(TEXT("[%s] %s secondary glyph matches active device"), Tag, Name),
                            TourInput::IsGamepadGlyph(It.SecondaryGlyph), bPad);
                    }
                    TestFalse(*FString::Printf(TEXT("[%s] %s label has no mixed slash tokens"), Tag, Name),
                        ContainsAnyToken(It.Label, {TEXT("ESC / B"), TEXT("ENTER / A"), TEXT("Y / V"), TEXT("Y / R"), TEXT("X/R"), TEXT("Y/F"), TEXT("TAB / X")}));
                }
            };

            VerifyStrip(TEXT("HomeFooter"), TourInput::BuildMenuFooterItems(0, true, Dev));
            VerifyStrip(TEXT("GarageFooter"), TourInput::BuildMenuFooterItems(1, true, Dev));
            VerifyStrip(TEXT("CircuitFooter"), TourInput::BuildMenuFooterItems(2, true, Dev));
            VerifyStrip(TEXT("SettingsMenuFooter"), TourInput::BuildSettingsFooterItems(true, false, Dev));
            VerifyStrip(TEXT("SettingsDriveFooter"), TourInput::BuildSettingsFooterItems(false, false, Dev));
            VerifyStrip(TEXT("BindingsGamepadFooter"), TourInput::BuildSettingsFooterItems(true, false, Dev, true, true));
            VerifyStrip(TEXT("BindingsKeyboardFooter"), TourInput::BuildSettingsFooterItems(true, false, Dev, true, false));
            VerifyStrip(TEXT("CreditsFooter"), TourInput::BuildSettingsFooterItems(true, true, Dev));
            VerifyStrip(TEXT("PauseFooter"), TourInput::BuildPauseFooterItems(Dev));
            VerifyStrip(TEXT("QuitConfirmFooter"), TourInput::BuildQuitConfirmFooterItems(Dev));
            VerifyStrip(TEXT("RaceResultsFooter"), TourInput::BuildRaceResultsFooterItems(Dev));
            VerifyStrip(TEXT("AILineupFooter"), TourInput::BuildAILineupFooterItems(Dev));

            // Check every device-aware string helper for strict zero mixing.
            const TArray<FString> Strings = {
                TourInput::SettingsDefaultHint(false, Dev),
                TourInput::SettingsDefaultHint(true, Dev),
                TourInput::SettingsResetStagedStatus(Dev),
                TourInput::PauseFooterHintText(Dev),
                TourInput::RecoverToTrackHintText(Dev),
                TourInput::QuitConfirmFooterText(Dev),
                TourInput::RaceResultsFooterText(Dev),
                TourInput::AILineupFooterText(Dev),
                FString(TourPauseMenu::FooterHintLabel())
            };

            for (int32 Idx = 0; Idx < Strings.Num(); ++Idx)
            {
                const FString& S = Strings[Idx];
                TestFalse(*FString::Printf(TEXT("[%s] String %d non-empty"), Tag, Idx), S.IsEmpty());
                if (bPad)
                {
                    TestFalse(*FString::Printf(TEXT("[%s] Gamepad string %d contains zero KB/M tokens: %s"), Tag, Idx, *S),
                        ContainsAnyToken(S, {TEXT("ESC"), TEXT("ENTER"), TEXT("TAB"), TEXT("F1"),
                            TEXT("press F"), TEXT("Press R"), TEXT("press R"), TEXT("R   "), TEXT("F \u952E"), TEXT("R \u952E"),
                            TEXT("Y / R"), TEXT("Y / F"), TEXT("X / R"), TEXT("ESC / B")}));
                }
                else
                {
                    TestFalse(*FString::Printf(TEXT("[%s] KBM string %d contains zero Gamepad tokens: %s"), Tag, Idx, *S),
                        ContainsAnyToken(S, {TEXT("LB"), TEXT("RB"), TEXT("LT"), TEXT("RT"), TEXT("L1"), TEXT("R1"),
                            TEXT("D-PAD"), TEXT("START"), TEXT("LS"), TEXT("RS"),
                            TEXT("press Y"), TEXT("Press X"), TEXT("or B"), TEXT("Y   "), TEXT("B  "), TEXT("A  "),
                            TEXT("\u6309 Y"), TEXT("\u6309 X"), TEXT("\u6309 B"),
                            TEXT("Y / R"), TEXT("Y / F"), TEXT("X / R"), TEXT("ESC / B")}));
                }
            }
        }
    }

    // 4. Owner rule: in-race HUD Recover-to-Track action stays English-only under zh-CN menu language,
    //    while menu/helper RecoverToTrackHintText remains bilingual and device-consistent.
    TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
    TestEqual(TEXT("ZH menu keeps English-only Recover action"), FString(TourHudLayout::RecoverToTrackActionLabel()), FString(TEXT("RECOVER TO TRACK")));
    TestEqual(TEXT("ZH bilingual Gamepad Recover hint"), TourInput::RecoverToTrackHintText(ETourInputDevice::Gamepad), FString(TEXT("Y   \u653E\u56DE\u8D5B\u9053")));
    TestEqual(TEXT("ZH bilingual KBM Recover hint"), TourInput::RecoverToTrackHintText(ETourInputDevice::KeyboardMouse), FString(TEXT("R   \u653E\u56DE\u8D5B\u9053")));

    return !HasAnyErrors();
}

#endif
