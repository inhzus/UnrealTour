#include "TourMode.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "HAL/FileManager.h"
#include "Input/Events.h"
#include "Misc/AutomationTest.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "Slate/SceneViewport.h"
#include "UnrealClient.h"

namespace
{
    struct FSettingsUiHarness
    {
        UWorld* World=nullptr;
        APlayerController* PC=nullptr;
        ATourDriver* Car=nullptr;
        ATourDisplay* Hud=nullptr;
        UGameViewportClient* Client=nullptr;
        FSceneViewport* Viewport=nullptr;
        FGeometry Geometry;
        FIntPoint Size=FIntPoint::ZeroValue;
    };

    bool FindSettingsUiHarness(FSettingsUiHarness& Out)
    {
        if (!GEngine) return false;
        for (const FWorldContext& Context : GEngine->GetWorldContexts())
        {
            if (Context.WorldType==EWorldType::Game && Context.World())
            {
                Out.World=Context.World();
                break;
            }
        }
        if (!Out.World) return false;
        Out.PC=Out.World->GetFirstPlayerController();
        if (!Out.PC) return false;
        Out.Car=Cast<ATourDriver>(Out.PC->GetPawn());
        Out.Hud=Cast<ATourDisplay>(Out.PC->GetHUD());
        Out.Client=Out.World->GetGameViewport();
        Out.Viewport=Out.Client ? Out.Client->GetGameViewport() : nullptr;
        if (!Out.Car || !Out.Hud || !Out.Viewport) return false;
        Out.Size=Out.Viewport->GetSizeXY();
        Out.Geometry=Out.Viewport->GetCachedGeometry();
        return Out.Size.X>0 && Out.Size.Y>0 && Out.Geometry.GetLocalSize().X>0.f && Out.Geometry.GetLocalSize().Y>0.f;
    }

    void SendViewportKey(const FSettingsUiHarness& H, FKey Key, bool bDown)
    {
        const FKeyEvent Event(Key, FModifierKeysState(), 0, false, 0, 0);
        if (bDown) H.Viewport->OnKeyDown(H.Geometry, Event);
        else H.Viewport->OnKeyUp(H.Geometry, Event);
    }

    void SendViewportAnalog(const FSettingsUiHarness& H, FKey Key, float Value)
    {
        const FAnalogInputEvent Event(Key, FModifierKeysState(), 0, false, 0, 0, Value);
        H.Viewport->OnAnalogValueChanged(H.Geometry, Event);
    }

    class FVerifySettingsUiCommand : public IAutomationLatentCommand
    {
    public:
        explicit FVerifySettingsUiCommand(FAutomationTestBase* InTest)
            : Test(InTest), StartedAt(FPlatformTime::Seconds())
        {
        }

        virtual bool Update() override
        {
            if (FPlatformTime::Seconds()-StartedAt > 35.0)
                return Fail(TEXT("Timed out waiting for the settings UI workflow"));

            FSettingsUiHarness H;
            if (Stage>0 && !FindSettingsUiHarness(H))
                return Fail(TEXT("Lost the game harness during the settings UI workflow"));

            if (bKeyHeld)
            {
                SendViewportKey(H, HeldKey, false);
                bKeyHeld=false;
                WaitFrames=2;
                return false;
            }
            if (WaitFrames>0)
            {
                --WaitFrames;
                return false;
            }
            if (!FindSettingsUiHarness(H)) return false;
            if (H.Car->bAutoDrive)
                return Fail(TEXT("Settings UI test expects a normal manual session"));

            auto CheckText = [&](const TCHAR* Name, bool bCondition) -> bool
            {
                if (!bCondition) return Fail(Name);
                return true;
            };

            auto CheckLitView = [&](const TCHAR* Context) -> bool
            {
                if (!H.Client || H.Client->ViewModeIndex != int32(VMI_Lit) ||
                    H.Client->EngineShowFlags.Wireframe || !H.Client->EngineShowFlags.Lighting)
                {
                    return Fail(*FString::Printf(
                        TEXT("Viewport left Lit mode at %s (ViewModeIndex=%d Wireframe=%d Lighting=%d)"),
                        Context, H.Client ? H.Client->ViewModeIndex : -1,
                        (H.Client && H.Client->EngineShowFlags.Wireframe) ? 1 : 0,
                        (H.Client && H.Client->EngineShowFlags.Lighting) ? 1 : 0));
                }
                return true;
            };

            switch (Stage)
            {
            case 0:
                if (H.World->TimeSeconds < 0.7 || H.Hud->LastHUDRenderTime <= 0.f) return false;
                if (!CheckText(TEXT("Expected defaults before UI test (delete Saved/Settings/UiTest.ini)"),
                    !H.Car->Settings.bBrakeAssist &&
                    !H.Car->SettingsMenu.bOpen && !IsEngineExitRequested()))
                    return true;
                if (!CheckLitView(TEXT("initial"))) return true;
                if (!H.Car->SettingsPath.EndsWith(TEXT("UiTest.ini")))
                    return Fail(TEXT("UI test must be launched with -TourSettingsFile=Saved/Settings/UiTest.ini"));
                Tap(H, EKeys::F1, 1);
                return false;
            case 1:
                if (!CheckText(TEXT("F1 opens the Settings menu without quitting"),
                    H.Car->SettingsMenu.bOpen && H.Car->SettingsMenu.Category==0 &&
                    H.Car->SettingsMenu.SelectedId()==TourSettings::ESettingId::Language &&
                    !IsEngineExitRequested())) return true;
                if (!CheckLitView(TEXT("after F1 open"))) return true;
                // Row 0 is Language: verify live hot-swap English -> Simplified Chinese -> English.
                Tap(H, EKeys::Right, 11);
                return false;
            case 11:
                if (!CheckText(TEXT("Right on Row 0 hot-swaps Language to Simplified Chinese immediately"),
                    H.Car->SettingsMenu.Draft.Language==ETourLanguage::SimplifiedChinese &&
                    TourLoc::IsChinese() && H.Car->SettingsMenu.bDirty)) return true;
                Tap(H, EKeys::Left, 12);
                return false;
            case 12:
                if (!CheckText(TEXT("Left on Row 0 hot-swaps Language back to English immediately"),
                    H.Car->SettingsMenu.Draft.Language==ETourLanguage::English &&
                    !TourLoc::IsChinese())) return true;
                // Verify Tab 0 row count (SU7 hides Gearbox -> 7 rows, GT3 -> 8 rows; wheel hides Countersteer).
                {
                    const int32 ExpectedRows = 1 + (H.Car->IsGT3() ? 1 : 0) + 5 + (H.Car->IsHardwareWheelConnected() ? 0 : 1);
                    if (!CheckText(TEXT("Tab 0 exposes Essentials-Only rows + DamageMode with auto-hidden Gearbox on SU7 EV"),
                        H.Car->SettingsMenu.RowCount()==ExpectedRows &&
                        H.Car->SettingsMenu.RowCount()<=8 &&
                        (H.Car->IsGT3() || H.Car->SettingsMenu.RowId(1)==TourSettings::ESettingId::AbsMode)))
                        return true;
                }
                // Verify Tab 0 last row is Damage Mode (Off / Light Auto-Repair / Realistic) with bilingual labels,
                // and Tab 4 Controls exposes FFB Road Detail slider (0..150%, default 100%).
                {
                    const int32 LastTab0Idx = H.Car->SettingsMenu.RowCount() - 1;
                    if (!CheckText(TEXT("Tab 0 last row is DamageMode with bilingual label & Light default"),
                        H.Car->SettingsMenu.RowId(LastTab0Idx) == TourSettings::ESettingId::DamageMode &&
                        H.Car->SettingsMenu.Draft.DamageMode == TourSettings::ETourDamageMode::Light &&
                        FString(TourSettings::OptionLabel(TourSettings::ESettingId::DamageMode)) == TEXT("Damage Mode") &&
                        TourSettings::ValueText(H.Car->SettingsMenu.Draft, TourSettings::ESettingId::DamageMode) == TEXT("Light (Auto-Repair)")))
                        return true;
                    const TArray<TourSettings::ESettingId> CtrlRows =
                        TourSettings::CategoryOptions(TourSettings::ECategory::Controls, H.Car->SettingsMenu.Context);
                    if (!CheckText(TEXT("Tab 4 Controls exposes FfbRoadDetail slider at default 100%"),
                        CtrlRows.Contains(TourSettings::ESettingId::FfbRoadDetail) &&
                        FMath::IsNearlyEqual(H.Car->SettingsMenu.Draft.FfbRoadDetail, 1.0, 1.e-6) &&
                        FString(TourSettings::OptionLabel(TourSettings::ESettingId::FfbRoadDetail)) == TEXT("FFB Road Detail") &&
                        TourSettings::ValueText(H.Car->SettingsMenu.Draft, TourSettings::ESettingId::FfbRoadDetail) == TEXT("100%")))
                        return true;
                }
                // Move down to Braking Aid (penultimate row of Tab 0, before DamageMode) for discrete choice/save/reset checks.
                H.Car->SettingsMenu.MoveSelection(H.Car->SettingsMenu.RowCount() - 2);
                Stage = 13;
                WaitFrames = 2;
                return false;
            case 13:
                if (!CheckText(TEXT("Penultimate row of Tab 0 is unified Braking Aid (default HUD Cue)"),
                    H.Car->SettingsMenu.SelectedId()==TourSettings::ESettingId::BrakingAid &&
                    H.Car->SettingsMenu.Draft.GetBrakingAid()==TourSettings::EBrakingAid::HudCue)) return true;
                Tap(H, EKeys::Right, 2);
                return false;
            case 2:
                if (!CheckText(TEXT("Right advances Braking Aid from HUD Cue to Auto-Brake and marks dirty"),
                    H.Car->SettingsMenu.SelectedId()==TourSettings::ESettingId::BrakingAid &&
                    H.Car->SettingsMenu.Draft.GetBrakingAid()==TourSettings::EBrakingAid::AutoBrake &&
                    H.Car->SettingsMenu.Draft.bBrakeAssist && H.Car->SettingsMenu.Draft.bCornerAdvice &&
                    H.Car->SettingsMenu.bDirty)) return true;
                // Cycle through all 7 categories with E and verify wrap back to 0.
                LoopKey=EKeys::E;
                LoopCount=7;
                Stage=3;
                return false;
            case 3:
                if (LoopCount>0)
                {
                    --LoopCount;
                    Tap(H, LoopKey, 3);
                    return false;
                }
                Stage=4;
                return false;
            case 4:
                if (!CheckText(TEXT("Q/E cycles all 7 categories cleanly and wraps to 0"),
                    H.Car->SettingsMenu.Category==0 && H.Car->SettingsMenu.Selection==0 &&
                    H.Car->SettingsMenu.bDirty)) return true;
                // Unified Apply & Save hotkey (F) works directly from any editable tab.
                Tap(H, EKeys::F, 5);
                return false;
            case 5:
            {
                FString FileText;
                const bool bRead=FFileHelper::LoadFileToString(FileText, *H.Car->SettingsPath);
                if (!CheckText(TEXT("Apply & Save (F) commits Braking Aid Auto-Brake and writes UserSettings.ini"),
                    H.Car->Settings.bBrakeAssist && H.Car->Settings.bCornerAdvice && H.Car->bShowCue &&
                    H.Car->SettingsMenu.bDirty==false && !H.Car->SettingsStatus.IsEmpty() &&
                    bRead && FileText.Contains(TEXT("[Brakes]")) && FileText.Contains(TEXT("BrakingAid=auto_brake"))))
                    return true;
                // Unified Reset Defaults hotkey (R) stages factory defaults from any editable tab.
                Tap(H, EKeys::R, 6);
                return false;
            }
            case 6:
                if (!CheckText(TEXT("Reset Defaults (R) stages default Braking Aid (HUD Cue) and marks dirty"),
                    !H.Car->SettingsMenu.Draft.bBrakeAssist && H.Car->SettingsMenu.Draft.bCornerAdvice &&
                    H.Car->SettingsMenu.Draft.GetBrakingAid()==TourSettings::EBrakingAid::HudCue &&
                    H.Car->SettingsMenu.bDirty)) return true;
                Tap(H, EKeys::F, 7);
                return false;
            case 7:
            {
                FString FileText;
                const bool bRead=FFileHelper::LoadFileToString(FileText, *H.Car->SettingsPath);
                if (!CheckText(TEXT("Reset Defaults + Apply & Save (F) persists default BrakingAid=hud_cue"),
                    !H.Car->Settings.bBrakeAssist && H.Car->Settings.bCornerAdvice &&
                    !H.Car->SettingsMenu.bDirty && bRead && FileText.Contains(TEXT("BrakingAid=hud_cue"))))
                    return true;
                Tap(H, EKeys::Escape, 8);
                return false;
            }
            case 8:
                if (!CheckText(TEXT("Escape closes menu without quitting the game"),
                    !H.Car->SettingsMenu.bOpen && !IsEngineExitRequested())) return true;
                Tap(H, EKeys::Gamepad_Special_Right, 9);
                return false;
            case 9:
                if (!CheckText(TEXT("Gamepad Start opens Pause Menu"), H.Car->IsPauseMenuOpen() && !H.Car->SettingsMenu.bOpen)) return true;
                Tap(H, EKeys::Gamepad_DPad_Down, 90);
                return false;
            case 90:
                if (!CheckText(TEXT("Gamepad D-Pad Down highlights Restart Race in Pause Menu"),
                    H.Car->GetPauseMenuState().SelectedOption() == TourPauseMenu::EOption::Restart)) return true;
                Tap(H, EKeys::Gamepad_DPad_Down, 91);
                return false;
            case 91:
                if (!CheckText(TEXT("Second Gamepad D-Pad Down highlights Settings in Pause Menu"),
                    H.Car->GetPauseMenuState().SelectedOption() == TourPauseMenu::EOption::Settings)) return true;
                Tap(H, EKeys::Gamepad_FaceButton_Bottom, 92);
                return false;
            case 92:
                if (!CheckText(TEXT("Gamepad A opens Settings from Pause Menu"), H.Car->SettingsMenu.bOpen)) return true;
                // Verify LT/RT category cycling and Left Stick discrete row navigation in Settings.
                Tap(H, EKeys::Gamepad_RightTrigger, 100);
                return false;
            case 100:
                if (!CheckText(TEXT("Gamepad RT advances Settings category"),
                    H.Car->SettingsMenu.Category==1)) return true;
                Tap(H, EKeys::Gamepad_LeftTrigger, 101);
                return false;
            case 101:
                if (!CheckText(TEXT("Gamepad LT returns Settings category to 0"),
                    H.Car->SettingsMenu.Category==0 && H.Car->SettingsMenu.Selection==0)) return true;
                SendViewportAnalog(H, EKeys::Gamepad_LeftY, -0.70f);
                WaitFrames=2;
                Stage=102;
                return false;
            case 102:
                if (!CheckText(TEXT("Gamepad Left Stick Down moves Settings row selection"),
                    H.Car->SettingsMenu.Selection==1)) return true;
                SendViewportAnalog(H, EKeys::Gamepad_LeftY, 0.0f);
                WaitFrames=2;
                Stage=103;
                return false;
            case 103:
                SendViewportAnalog(H, EKeys::Gamepad_LeftY, 0.70f);
                WaitFrames=2;
                Stage=104;
                return false;
            case 104:
                if (!CheckText(TEXT("Gamepad Left Stick Up returns Settings selection to row 0 (Language)"),
                    H.Car->SettingsMenu.Selection==0 &&
                    H.Car->SettingsMenu.SelectedId()==TourSettings::ESettingId::Language)) return true;
                SendViewportAnalog(H, EKeys::Gamepad_LeftY, 0.0f);
                Tap(H, EKeys::Gamepad_DPad_Down, 105);
                return false;
            case 105:
            {
                const TourSettings::ESettingId ExpectedRow1 = H.Car->IsGT3()
                    ? TourSettings::ESettingId::ManualShiftMode
                    : TourSettings::ESettingId::AbsMode;
                if (!CheckText(TEXT("Gamepad D-pad Down selects Row 1 (ABS on SU7 EV / Gearbox on GT3)"),
                    H.Car->SettingsMenu.Selection==1 &&
                    H.Car->SettingsMenu.SelectedId()==ExpectedRow1)) return true;
                Tap(H, EKeys::Gamepad_DPad_Right, 10);
                return false;
            }
            case 10:
                if (!CheckText(TEXT("Gamepad D-pad adjusts staged Row 1 assist and marks dirty"),
                    H.Car->SettingsMenu.bDirty &&
                    (H.Car->IsGT3()
                        ? H.Car->SettingsMenu.Draft.bManualShiftMode
                        : (H.Car->SettingsMenu.Draft.AbsMode == TEXT("strong"))))) return true;
                Tap(H, EKeys::Gamepad_FaceButton_Right, 110);
                return false;
            case 110:
                if (!CheckText(TEXT("Gamepad B closes Settings back to Pause Menu and discards unsaved edits"),
                    !H.Car->SettingsMenu.bOpen && H.Car->IsPauseMenuOpen() && !IsEngineExitRequested() &&
                    H.Car->Settings.AbsMode == TEXT("default") && !H.Car->Settings.bManualShiftMode)) return true;
                Tap(H, EKeys::Gamepad_FaceButton_Right, 111);
                return false;
            case 111:
                if (!CheckText(TEXT("Gamepad B closes Pause Menu cleanly"),
                    !H.Car->IsPauseMenuOpen() && !H.Car->SettingsMenu.bOpen && !IsEngineExitRequested())) return true;
                Tap(H, EKeys::F1, 120);
                return false;
            case 120:
            {
                if (!CheckText(TEXT("F1 re-opens Settings for DLSS/Upscaling UI check"),
                    H.Car->SettingsMenu.bOpen)) return true;
                const bool bApplied = H.Car->ApplyUpscalingQuickControl(TourSettings::ESettingId::Upscaler, 1);
                FString FileText;
                const bool bRead = FFileHelper::LoadFileToString(FileText, *H.Car->SettingsPath);
                if (!CheckText(TEXT("Interactive Upscaler quick-control applies live and persists to INI"),
                    bApplied &&
                    H.Car->SettingsMenu.Category == int32(TourSettings::ECategory::CameraDisplay) &&
                    H.Car->Settings.Upscaler == TourSettings::EUpscaler::TsrQuality &&
                    H.Car->LastUpscalingApply.AppliedMode == TourSettings::EUpscaler::TsrQuality &&
                    !H.Car->SettingsMenu.bDirty && bRead &&
                    FileText.Contains(TEXT("[Upscaling]")) && FileText.Contains(TEXT("Mode=tsr_quality"))))
                    return true;
                const bool bRrBlocked = !H.Car->AdjustSettingsDraft(TourSettings::ESettingId::RayReconstruction, 1, true);
                if (!CheckText(TEXT("Ray Reconstruction is gated with reason while TSR is active"),
                    bRrBlocked && !H.Car->SettingsMenu.Draft.bRayReconstruction && !H.Car->SettingsStatus.IsEmpty()))
                    return true;
                // Restore Native upscaler cleanly before exiting test.
                H.Car->ApplyUpscalingQuickControl(TourSettings::ESettingId::Upscaler, -1);
                if (!CheckText(TEXT("Restoring Upscaler to Native succeeds cleanly"),
                    H.Car->Settings.Upscaler == TourSettings::EUpscaler::Native &&
                    H.Car->LastUpscalingApply.AppliedMode == TourSettings::EUpscaler::Native))
                    return true;
                Tap(H, EKeys::Escape, 130);
                return false;
            }
            case 130:
                if (!CheckText(TEXT("Escape closes Settings after Upscaling check"),
                    !H.Car->SettingsMenu.bOpen && !IsEngineExitRequested())) return true;
                if (!CheckLitView(TEXT("after F1+Upscaling+Escape"))) return true;
                if (!CheckText(TEXT("PerfOverlay defaults to Compact in-race"),
                    H.Car->Settings.PerfOverlay == TourSettings::EPerfOverlayMode::Compact)) return true;
                Tap(H, EKeys::F3, 14);
                return false;
            case 14:
                if (!CheckText(TEXT("F3 cycles PerfOverlay Compact -> Detailed"),
                    H.Car->Settings.PerfOverlay == TourSettings::EPerfOverlayMode::Detailed)) return true;
                if (!CheckLitView(TEXT("after F3 PerfOverlay"))) return true;
                Tap(H, EKeys::F3, 15);
                return false;
            case 15:
                if (!CheckText(TEXT("F3 cycles PerfOverlay Detailed -> Off"),
                    H.Car->Settings.PerfOverlay == TourSettings::EPerfOverlayMode::Off)) return true;
                Tap(H, EKeys::F3, 16);
                return false;
            case 16:
                if (!CheckText(TEXT("F3 cycles PerfOverlay Off -> Compact"),
                    H.Car->Settings.PerfOverlay == TourSettings::EPerfOverlayMode::Compact)) return true;
                Tap(H, EKeys::F3, 17);
                return false;
            case 17:
                if (!CheckText(TEXT("F3 cycles to Detailed before Settings sync check"),
                    H.Car->Settings.PerfOverlay == TourSettings::EPerfOverlayMode::Detailed)) return true;
                Tap(H, EKeys::F1, 18);
                return false;
            case 18:
                if (!CheckText(TEXT("Opening F1 Settings syncs Draft.PerfOverlay with F3 state"),
                    H.Car->SettingsMenu.bOpen &&
                    H.Car->SettingsMenu.Draft.PerfOverlay == TourSettings::EPerfOverlayMode::Detailed)) return true;
                // Navigate to Audio tab (Category 3) and verify Opponent Volume (AudioRivals) slider + persistence.
                H.Car->SettingsMenu.MoveCategory(int32(TourSettings::ECategory::Audio) - H.Car->SettingsMenu.Category);
                if (!CheckText(TEXT("Audio tab exposes 8 rows including Opponent Volume, Menu Music, Output Mode, and Dynamic Range"),
                    H.Car->SettingsMenu.Category == int32(TourSettings::ECategory::Audio) &&
                    H.Car->SettingsMenu.RowCount() == 8 &&
                    H.Car->SettingsMenu.RowId(2) == TourSettings::ESettingId::AudioRivals &&
                    H.Car->SettingsMenu.RowId(5) == TourSettings::ESettingId::AudioMenuMusic &&
                    H.Car->SettingsMenu.RowId(6) == TourSettings::ESettingId::AudioOutputMode &&
                    H.Car->SettingsMenu.RowId(7) == TourSettings::ESettingId::AudioDynamicRange &&
                    FMath::IsNearlyEqual(H.Car->SettingsMenu.Draft.RivalVolume, 1.0, 1e-6))) return true;
                H.Car->SettingsMenu.MoveSelection(2);
                Tap(H, EKeys::Left, 19);
                return false;
            case 19:
                if (!CheckText(TEXT("Left decrements Opponent Volume slider to 95% and marks dirty"),
                    H.Car->SettingsMenu.SelectedId() == TourSettings::ESettingId::AudioRivals &&
                    FMath::IsNearlyEqual(H.Car->SettingsMenu.Draft.RivalVolume, 0.95, 1e-6) &&
                    H.Car->SettingsMenu.bDirty)) return true;
                Tap(H, EKeys::F, 20);
                return false;
            case 20:
            {
                FString FileText;
                const bool bRead = FFileHelper::LoadFileToString(FileText, *H.Car->SettingsPath);
                if (!CheckText(TEXT("Apply & Save (F) persists Opponent Volume (Rivals=0.9500) to UserSettings.ini"),
                    FMath::IsNearlyEqual(H.Car->Settings.RivalVolume, 0.95, 1e-6) &&
                    !H.Car->SettingsMenu.bDirty && bRead &&
                    FileText.Contains(TEXT("[Audio]")) && FileText.Contains(TEXT("Rivals=0.9500"))))
                    return true;
                Tap(H, EKeys::R, 21);
                return false;
            }
            case 21:
                if (!CheckText(TEXT("Reset Defaults (R) restores Opponent Volume to 100%"),
                    FMath::IsNearlyEqual(H.Car->SettingsMenu.Draft.RivalVolume, 1.0, 1e-6) &&
                    H.Car->SettingsMenu.bDirty)) return true;
                Tap(H, EKeys::F, 22);
                return false;
            case 22:
                if (!CheckText(TEXT("Apply & Save (F) persists restored Opponent Volume default"),
                    FMath::IsNearlyEqual(H.Car->Settings.RivalVolume, 1.0, 1e-6) &&
                    !H.Car->SettingsMenu.bDirty)) return true;
                Tap(H, EKeys::Escape, 23);
                return false;
            case 23:
                if (!CheckText(TEXT("Escape closes Settings after Opponent Volume Audio tab check"),
                    !H.Car->SettingsMenu.bOpen && !IsEngineExitRequested())) return true;
                // Item 199: Pure-Gamepad-Only Settings Walkthrough (Zero Mouse Clicks!):
                // Open via Gamepad Start -> Pause -> Settings, navigate CategoryBar via Up+Left/Right,
                // scroll all rows, test slider hold-repeat on AudioRivals, navigate Actions -> Apply/Reset/Back!
                Tap(H, EKeys::Gamepad_Special_Right, 200);
                return false;
            case 200:
                if (!CheckText(TEXT("Gamepad Start opens Pause Menu for pure-gamepad Settings walkthrough"),
                    H.Car->IsPauseMenuOpen())) return true;
                Tap(H, EKeys::Gamepad_DPad_Down, 2001);
                return false;
            case 2001:
                Tap(H, EKeys::Gamepad_DPad_Down, 201);
                return false;
            case 201:
                Tap(H, EKeys::Gamepad_FaceButton_Bottom, 202);
                return false;
            case 202:
                if (!CheckText(TEXT("Gamepad A opens Settings on Options zone row 0"),
                    H.Car->SettingsMenu.bOpen &&
                    H.Car->SettingsMenu.FocusZone == TourSettings::ESettingsFocusZone::Options &&
                    H.Car->SettingsMenu.Selection == 0)) return true;
                // D-Pad Up from row 0 enters CategoryBar; D-Pad Right cycles Audio (Category 3).
                Tap(H, EKeys::Gamepad_DPad_Up, 203);
                return false;
            case 203:
                if (!CheckText(TEXT("D-Pad Up from row 0 focuses CategoryBar"),
                    H.Car->SettingsMenu.FocusZone == TourSettings::ESettingsFocusZone::CategoryBar)) return true;
                Tap(H, EKeys::Gamepad_DPad_Right, 204);
                return false;
            case 204:
                if (!CheckText(TEXT("D-Pad Right on CategoryBar switches to category 1"),
                    H.Car->SettingsMenu.FocusZone == TourSettings::ESettingsFocusZone::CategoryBar &&
                    H.Car->SettingsMenu.Category == 1)) return true;
                Tap(H, EKeys::Gamepad_DPad_Right, 205);
                return false;
            case 205:
                Tap(H, EKeys::Gamepad_DPad_Right, 206);
                return false;
            case 206:
                if (!CheckText(TEXT("D-Pad Right on CategoryBar reaches Audio category (3)"),
                    H.Car->SettingsMenu.Category == int32(TourSettings::ECategory::Audio))) return true;
                // D-Pad Down enters Options row 0, then 2x Down selects AudioRivals (row 2).
                Tap(H, EKeys::Gamepad_DPad_Down, 207);
                return false;
            case 207:
                if (!CheckText(TEXT("D-Pad Down from CategoryBar enters Options row 0"),
                    H.Car->SettingsMenu.FocusZone == TourSettings::ESettingsFocusZone::Options &&
                    H.Car->SettingsMenu.Selection == 0)) return true;
                Tap(H, EKeys::Gamepad_DPad_Down, 208);
                return false;
            case 208:
                Tap(H, EKeys::Gamepad_DPad_Down, 209);
                return false;
            case 209:
                if (!CheckText(TEXT("D-Pad Down selects Opponent Volume slider (AudioRivals)"),
                    H.Car->SettingsMenu.SelectedId() == TourSettings::ESettingId::AudioRivals)) return true;
                // Test controlled hold-repeat on continuous slider: press & hold DPad_Left and advance SettingsInputClock.
                SendViewportKey(H, EKeys::Gamepad_DPad_Left, true);
                WaitFrames = 2;
                Stage = 210;
                return false;
            case 210:
                if (!CheckText(TEXT("Initial D-Pad Left steps AudioRivals to 95%"),
                    FMath::IsNearlyEqual(H.Car->SettingsMenu.Draft.RivalVolume, 0.95, 1e-6))) return true;
                // Advance clock past initial repeat delay (0.38s) while still holding DPad_Left.
                H.Car->SettingsInputClock += 0.45;
                WaitFrames = 2;
                Stage = 211;
                return false;
            case 211:
            {
                const double AfterHold = H.Car->SettingsMenu.Draft.RivalVolume;
                SendViewportKey(H, EKeys::Gamepad_DPad_Left, false);
                if (!CheckText(TEXT("Held D-Pad Left smoothly hold-repeats continuous slider below 95%"),
                    AfterHold <= 0.90 + 1e-6 && H.Car->SettingsMenu.bDirty)) return true;
                // Navigate Down past last Audio row (row 2 -> 3 -> 4 -> 5 -> 6 -> 7 -> Actions!)
                Tap(H, EKeys::Gamepad_DPad_Down, 212);
                return false;
            }
            case 212:
                Tap(H, EKeys::Gamepad_DPad_Down, 213);
                return false;
            case 213:
                Tap(H, EKeys::Gamepad_DPad_Down, 2131);
                return false;
            case 2131:
                Tap(H, EKeys::Gamepad_DPad_Down, 2132);
                return false;
            case 2132:
                Tap(H, EKeys::Gamepad_DPad_Down, 2133);
                return false;
            case 2133:
                Tap(H, EKeys::Gamepad_DPad_Down, 214);
                return false;
            case 214:
                if (!CheckText(TEXT("D-Pad Down past last row enters Actions focused on ApplyAndSave"),
                    H.Car->SettingsMenu.FocusZone == TourSettings::ESettingsFocusZone::Actions &&
                    H.Car->SettingsMenu.ActionButton == TourSettings::ESettingsActionButton::ApplyAndSave)) return true;
                // Press Gamepad A to Apply & Save!
                Tap(H, EKeys::Gamepad_FaceButton_Bottom, 215);
                return false;
            case 215:
                if (!CheckText(TEXT("Gamepad A on ApplyAndSave persists slider change and moves focus to Back"),
                    !H.Car->SettingsMenu.bDirty &&
                    H.Car->Settings.RivalVolume <= 0.90 + 1e-6 &&
                    H.Car->SettingsMenu.FocusZone == TourSettings::ESettingsFocusZone::Actions &&
                    H.Car->SettingsMenu.ActionButton == TourSettings::ESettingsActionButton::Back)) return true;
                // D-Pad Left selects ResetDefaults, Gamepad A stages defaults!
                Tap(H, EKeys::Gamepad_DPad_Left, 216);
                return false;
            case 216:
                if (!CheckText(TEXT("D-Pad Left in Actions selects ResetDefaults"),
                    H.Car->SettingsMenu.ActionButton == TourSettings::ESettingsActionButton::ResetDefaults)) return true;
                Tap(H, EKeys::Gamepad_FaceButton_Bottom, 217);
                return false;
            case 217:
                if (!CheckText(TEXT("Gamepad A on ResetDefaults stages factory defaults"),
                    H.Car->SettingsMenu.bDirty &&
                    FMath::IsNearlyEqual(H.Car->SettingsMenu.Draft.RivalVolume, 1.0, 1e-6))) return true;
                // D-Pad Right selects ApplyAndSave, Gamepad A saves restored defaults!
                Tap(H, EKeys::Gamepad_DPad_Right, 218);
                return false;
            case 218:
                if (!CheckText(TEXT("D-Pad Right in Actions selects ApplyAndSave"),
                    H.Car->SettingsMenu.ActionButton == TourSettings::ESettingsActionButton::ApplyAndSave)) return true;
                Tap(H, EKeys::Gamepad_FaceButton_Bottom, 219);
                return false;
            case 219:
                if (!CheckText(TEXT("Gamepad A saves restored defaults and focuses Back"),
                    !H.Car->SettingsMenu.bDirty &&
                    FMath::IsNearlyEqual(H.Car->Settings.RivalVolume, 1.0, 1e-6) &&
                    H.Car->SettingsMenu.ActionButton == TourSettings::ESettingsActionButton::Back)) return true;
                // Gamepad A on Back closes Settings back to Pause Menu!
                Tap(H, EKeys::Gamepad_FaceButton_Bottom, 220);
                return false;
            case 220:
                if (!CheckText(TEXT("Gamepad A on Back closes Settings cleanly to Pause Menu"),
                    !H.Car->SettingsMenu.bOpen && H.Car->IsPauseMenuOpen())) return true;
                Tap(H, EKeys::Gamepad_FaceButton_Right, 221);
                return false;
            case 221:
                if (!CheckText(TEXT("Gamepad B resumes Drive from Pause Menu cleanly"),
                    !H.Car->IsPauseMenuOpen() && !H.Car->SettingsMenu.bOpen && !IsEngineExitRequested())) return true;
                if (!CheckLitView(TEXT("final after pure-gamepad Settings walkthrough"))) return true;
                UE_LOG(LogTemp,Display,TEXT("TOUR VERIFY SettingsUI PASS"));
                return true;
            default:
                return Fail(TEXT("Invalid settings UI stage"));
            }
        }

    private:
        void Tap(const FSettingsUiHarness& H, FKey Key, int32 NextStage)
        {
            SendViewportKey(H, Key, true);
            HeldKey=Key;
            bKeyHeld=true;
            Stage=NextStage;
        }

        bool Fail(const TCHAR* Message)
        {
            UE_LOG(LogTemp,Error,TEXT("TOUR VERIFY SettingsUI FAIL: %s"),Message);
            Test->AddError(Message);
            FPlatformMisc::RequestExitWithStatus(false, 1);
            return true;
        }

        FAutomationTestBase* Test=nullptr;
        double StartedAt=0.0;
        int32 Stage=0;
        int32 WaitFrames=0;
        int32 LoopCount=0;
        FKey LoopKey=EKeys::Invalid;
        FKey HeldKey=EKeys::Invalid;
        bool bKeyHeld=false;
    };

    class FVerifyRenderIntegrityCommand : public IAutomationLatentCommand
    {
    public:
        explicit FVerifyRenderIntegrityCommand(FAutomationTestBase* InTest)
            : Test(InTest), StartedAt(FPlatformTime::Seconds())
        {
            FParse::Value(FCommandLine::Get(), TEXT("TourWireframeShotDir="), ShotDir, false);
            bCaptureOnly = FParse::Param(FCommandLine::Get(), TEXT("TourCaptureOnly"));
        }

        virtual bool Update() override
        {
            if (FPlatformTime::Seconds() - StartedAt > 60.0)
                return Fail(TEXT("Timed out waiting for Settings/DLSS render integrity verification"));

            FSettingsUiHarness H;
            if (Stage > 0 && !FindSettingsUiHarness(H))
                return Fail(TEXT("Lost the game harness during Settings/DLSS render integrity test"));

            if (bKeyHeld)
            {
                SendViewportKey(H, HeldKey, false);
                bKeyHeld = false;
                WaitFrames = 2;
                return false;
            }
            if (WaitFrames > 0)
            {
                --WaitFrames;
                return false;
            }
            if (!FindSettingsUiHarness(H)) return false;

            switch (Stage)
            {
            case 0:
                if (H.World->TimeSeconds < 1.0 || H.Hud->LastHUDRenderTime <= 0.f) return false;
                if (!CheckLit(H, TEXT("initial"))) return true;
                RequestShot(TEXT("01-initial"));
                WaitFrames = 8;
                Stage = 1;
                return false;
            case 1:
                // Open Settings via Gamepad Start -> Pause Menu -> Settings (no F1) to isolate DLSS switching from F1 hotkey.
                Tap(H, EKeys::Gamepad_Special_Right, 201);
                return false;
            case 201:
                if (!H.Car->IsPauseMenuOpen()) return Fail(TEXT("Gamepad Start failed to open Pause Menu"));
                Tap(H, EKeys::Gamepad_DPad_Down, 2011);
                return false;
            case 2011:
                Tap(H, EKeys::Gamepad_DPad_Down, 202);
                return false;
            case 202:
                Tap(H, EKeys::Gamepad_FaceButton_Bottom, 2);
                return false;
            case 2:
                if (!H.Car->IsSettingsOpen()) return Fail(TEXT("Pause Menu Settings option failed to open Settings"));
                {
                    const auto& Caps = H.Car->CachedUpscalingCaps;
                    UE_LOG(LogTemp, Display, TEXT("TOUR RENDER INTEGRITY caps nvidia=%d dlss=%d rr=%d reflex=%d fg=%d"),
                        Caps.bNvidiaPluginsCompiled ? 1 : 0, Caps.bDlssAvailable ? 1 : 0,
                        Caps.bRayReconstructionAvailable ? 1 : 0, Caps.bReflexAvailable ? 1 : 0,
                        Caps.bFrameGenerationAvailable ? 1 : 0);
                    H.Car->SettingsMenu.Draft.Upscaler = Caps.bDlssAvailable
                        ? TourSettings::EUpscaler::DlssQuality : TourSettings::EUpscaler::TsrQuality;
                    H.Car->SettingsMenu.Draft.bRayReconstruction = false;
                    H.Car->SettingsMenu.bDirty = true;
                    H.Car->SaveAndApplySettings();
                }
                Tap(H, EKeys::Escape, 301);
                return false;
            case 301:
                if (H.Car->IsSettingsOpen() || !H.Car->IsPauseMenuOpen()) return Fail(TEXT("Escape failed to return from Settings to Pause Menu"));
                Tap(H, EKeys::Escape, 3);
                return false;
            case 3:
                if (H.Car->IsSettingsOpen() || H.Car->IsPauseMenuOpen()) return Fail(TEXT("Escape failed to close Pause Menu after DLSS Quality"));
                WaitFrames = 12;
                Stage = 4;
                return false;
            case 4:
                if (!CheckLit(H, TEXT("after-dlss-quality"))) return true;
                RequestShot(TEXT("02-after-dlss-quality"));
                WaitFrames = 8;
                Stage = 5;
                return false;
            case 5:
                Tap(H, EKeys::Gamepad_Special_Right, 501);
                return false;
            case 501:
                Tap(H, EKeys::Gamepad_DPad_Down, 5011);
                return false;
            case 5011:
                Tap(H, EKeys::Gamepad_DPad_Down, 502);
                return false;
            case 502:
                Tap(H, EKeys::Gamepad_FaceButton_Bottom, 6);
                return false;
            case 6:
                if (!H.Car->IsSettingsOpen()) return Fail(TEXT("Pause Menu failed to reopen Settings for DLSS-RR"));
                {
                    const auto& Caps = H.Car->CachedUpscalingCaps;
                    if (Caps.bDlssAvailable)
                    {
                        H.Car->SettingsMenu.Draft.Upscaler = TourSettings::EUpscaler::DlssQuality;
                        H.Car->SettingsMenu.Draft.bRayReconstruction = Caps.bRayReconstructionAvailable;
                    }
                    else
                    {
                        H.Car->SettingsMenu.Draft.Upscaler = TourSettings::EUpscaler::TsrBalanced;
                    }
                    H.Car->SettingsMenu.bDirty = true;
                    H.Car->SaveAndApplySettings();
                }
                Tap(H, EKeys::Escape, 701);
                return false;
            case 701:
                Tap(H, EKeys::Escape, 7);
                return false;
            case 7:
                WaitFrames = 12;
                Stage = 8;
                return false;
            case 8:
                if (!CheckLit(H, TEXT("after-dlss-rr"))) return true;
                RequestShot(TEXT("03-after-dlss-rr"));
                WaitFrames = 8;
                Stage = 9;
                return false;
            case 9:
                Tap(H, EKeys::Gamepad_Special_Right, 901);
                return false;
            case 901:
                Tap(H, EKeys::Gamepad_DPad_Down, 902);
                return false;
            case 902:
                Tap(H, EKeys::Gamepad_FaceButton_Bottom, 10);
                return false;
            case 10:
                if (!H.Car->IsSettingsOpen()) return Fail(TEXT("Pause Menu failed to reopen Settings for DLSS sweep"));
                {
                    const auto& Caps = H.Car->CachedUpscalingCaps;
                    if (Caps.bDlssAvailable)
                    {
                        H.Car->SettingsMenu.Draft.Upscaler = TourSettings::EUpscaler::DlssBalanced;
                        H.Car->SettingsMenu.Draft.bRayReconstruction = false;
                        H.Car->SaveAndApplySettings();
                        H.Car->SettingsMenu.Draft.Upscaler = TourSettings::EUpscaler::DlssPerformance;
                        H.Car->SaveAndApplySettings();
                    }
                    H.Car->SettingsMenu.Draft.Upscaler = TourSettings::EUpscaler::Native;
                    H.Car->SettingsMenu.Draft.bRayReconstruction = false;
                    H.Car->SettingsMenu.bDirty = true;
                    H.Car->SaveAndApplySettings();
                }
                Tap(H, EKeys::Escape, 1101);
                return false;
            case 1101:
                Tap(H, EKeys::Escape, 11);
                return false;
            case 11:
                WaitFrames = 12;
                Stage = 12;
                return false;
            case 12:
                if (!CheckLit(H, TEXT("after-tsr-restore"))) return true;
                RequestShot(TEXT("04-after-tsr-restore"));
                WaitFrames = 8;
                Stage = 13;
                return false;
            case 13:
                // Now test F1 open -> Escape close (must NEVER flip viewport to Wireframe!).
                Tap(H, EKeys::F1, 14);
                return false;
            case 14:
                if (!H.Car->IsSettingsOpen()) return Fail(TEXT("F1 failed to open Settings"));
                if (!CheckLit(H, TEXT("during-f1-settings"))) return true;
                Tap(H, EKeys::Escape, 15);
                return false;
            case 15:
                if (H.Car->IsSettingsOpen()) return Fail(TEXT("Escape failed to close F1 Settings"));
                WaitFrames = 12;
                Stage = 16;
                return false;
            case 16:
                if (!CheckLit(H, TEXT("after-f1-settings"))) return true;
                RequestShot(TEXT("05-after-f1-settings"));
                WaitFrames = 8;
                Stage = 17;
                return false;
            case 17:
                // Also test F1 open -> F1 close toggle.
                Tap(H, EKeys::F1, 18);
                return false;
            case 18:
                if (!H.Car->IsSettingsOpen()) return Fail(TEXT("Second F1 failed to open Settings"));
                Tap(H, EKeys::F1, 19);
                return false;
            case 19:
                if (H.Car->IsSettingsOpen()) return Fail(TEXT("Second F1 failed to close Settings"));
                if (!CheckLit(H, TEXT("after-f1-toggle-close"))) return true;
                // Verify F2 / F3 / F4 / F5 cannot hijack ViewMode (Unlit / DetailLighting / ShaderComplexity).
                Tap(H, EKeys::F2, 20);
                return false;
            case 20:
                if (!CheckLit(H, TEXT("after-f2"))) return true;
                Tap(H, EKeys::F3, 21);
                return false;
            case 21:
                if (!CheckLit(H, TEXT("after-f3"))) return true;
                Tap(H, EKeys::F4, 22);
                return false;
            case 22:
                if (!CheckLit(H, TEXT("after-f4"))) return true;
                Tap(H, EKeys::F5, 23);
                return false;
            case 23:
                if (!CheckLit(H, TEXT("after-f5"))) return true;
                WaitFrames = 8;
                Stage = 24;
                return false;
            case 24:
                RequestShot(TEXT("06-after-f2-f5"));
                WaitFrames = 8;
                Stage = 25;
                return false;
            case 25:
                UE_LOG(LogTemp, Display, TEXT("TOUR VERIFY RenderIntegrity PASS violations=%d"), Violations);
                return true;
            default:
                return Fail(TEXT("Invalid RenderIntegrity stage"));
            }
        }

    private:
        void Tap(const FSettingsUiHarness& H, FKey Key, int32 NextStage)
        {
            SendViewportKey(H, Key, true);
            HeldKey = Key;
            bKeyHeld = true;
            Stage = NextStage;
        }

        void RequestShot(const TCHAR* Name) const
        {
            if (ShotDir.IsEmpty()) return;
            const FString FullDir = FPaths::IsRelative(ShotDir) ? (FPaths::ProjectDir() / ShotDir) : ShotDir;
            IFileManager::Get().MakeDirectory(*FullDir, true);
            const FString Path = FullDir / (FString(Name) + TEXT(".png"));
            FScreenshotRequest::RequestScreenshot(Path, true, false);
            UE_LOG(LogTemp, Display, TEXT("TOUR RENDER INTEGRITY shot %s"), *Path);
        }

        bool CheckLit(const FSettingsUiHarness& H, const TCHAR* Label)
        {
            const int32 Vmi = H.Client ? H.Client->ViewModeIndex : -1;
            const bool bWireframe = H.Client && H.Client->EngineShowFlags.Wireframe;
            const bool bLighting = H.Client && H.Client->EngineShowFlags.Lighting;
            const auto& U = H.Car->LastUpscalingApply;
            UE_LOG(LogTemp, Display,
                TEXT("TOUR RENDER INTEGRITY [%s] viewmode=%d wireframe=%d lighting=%d dlss=%d rr=%d scale=%.1f status=%s"),
                Label, Vmi, bWireframe ? 1 : 0, bLighting ? 1 : 0,
                U.bDlssActive ? 1 : 0, U.bRayReconstructionActive ? 1 : 0, U.AppliedScreenPercentage, *U.StatusMessage);
            if (Vmi != int32(VMI_Lit) || bWireframe || !bLighting)
            {
                ++Violations;
                const FString Msg = FString::Printf(
                    TEXT("Render integrity violated at [%s]: ViewModeIndex=%d (expected VMI_Lit=%d) Wireframe=%d Lighting=%d"),
                    Label, Vmi, int32(VMI_Lit), bWireframe ? 1 : 0, bLighting ? 1 : 0);
                if (!bCaptureOnly) return !Fail(*Msg);
                UE_LOG(LogTemp, Warning, TEXT("TOUR RENDER INTEGRITY (capture-only): %s"), *Msg);
            }
            return true;
        }

        bool Fail(const TCHAR* Message)
        {
            UE_LOG(LogTemp, Error, TEXT("TOUR VERIFY RenderIntegrity FAIL: %s"), Message);
            Test->AddError(Message);
            FPlatformMisc::RequestExitWithStatus(false, 1);
            return true;
        }

        FAutomationTestBase* Test = nullptr;
        double StartedAt = 0.0;
        int32 Stage = 0;
        int32 WaitFrames = 0;
        int32 Violations = 0;
        FKey HeldKey = EKeys::Invalid;
        bool bKeyHeld = false;
        bool bCaptureOnly = false;
        FString ShotDir;
    };

    // Item 503 Offscreen GPU Visual Proof Harness (invoked explicitly via -TourItem503ShotDir=).
    // Captures live in-race HUD (under zh-CN to prove 0-CJK enforcement on minimap wind compass & damage HUD)
    // and bilingual Settings pages (EN + zh-CN focused on DamageMode in Tab 0 and FfbRoadDetail in Tab 4).
    class FVerifyItem503VisualProofCommand : public IAutomationLatentCommand
    {
    public:
        explicit FVerifyItem503VisualProofCommand(FAutomationTestBase* InTest)
            : Test(InTest), StartedAt(FPlatformTime::Seconds())
        {
            FParse::Value(FCommandLine::Get(), TEXT("TourItem503ShotDir="), ShotDir, false);
            FParse::Value(FCommandLine::Get(), TEXT("TourItem503Prefix="), ShotPrefix, false);
            bCaptureSettings = !FParse::Param(FCommandLine::Get(), TEXT("TourItem503SkipSettings"));
        }

        virtual bool Update() override
        {
            if (FPlatformTime::Seconds() - StartedAt > 60.0)
            {
                return Fail(TEXT("Timed out waiting for Item 503 visual proof capture"));
            }

            FSettingsUiHarness H;
            if (Stage > 0 && !FindSettingsUiHarness(H))
            {
                return Fail(TEXT("Lost game harness during Item 503 visual proof capture"));
            }

            if (bKeyHeld)
            {
                SendViewportKey(H, HeldKey, false);
                bKeyHeld = false;
                WaitFrames = 3;
                return false;
            }
            if (WaitFrames > 0)
            {
                --WaitFrames;
                return false;
            }
            if (!FindSettingsUiHarness(H)) return false;

            switch (Stage)
            {
            case 0:
                // Wait for scene + HUD to render live frames (verifying STourInvalidationPanel live offscreen refresh).
                if (H.World->TimeSeconds < 1.5 || H.Hud->LastHUDRenderTime <= 0.f) return false;
                // Set UI language to Simplified Chinese during in-race HUD capture to visually prove 0-CJK HUD redline.
                TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
                WaitFrames = 6;
                Stage = 1;
                return false;
            case 1:
                RequestShot(TEXT("hud_inrace_zhlocale"));
                WaitFrames = 8;
                Stage = bCaptureSettings ? 2 : 99;
                return false;
            case 2:
                // Open Settings (F1), focus Damage Mode (last row of Tab 0) in English.
                TourLoc::SetLanguage(ETourLanguage::English);
                Tap(H, EKeys::F1, 3);
                return false;
            case 3:
                if (!H.Car->IsSettingsOpen()) return Fail(TEXT("F1 failed to open Settings"));
                H.Car->SettingsMenu.Draft.Language = ETourLanguage::English;
                H.Car->SettingsMenu.MoveCategory(0 - H.Car->SettingsMenu.Category);
                H.Car->SettingsMenu.FocusZone = TourSettings::ESettingsFocusZone::Options;
                H.Car->SettingsMenu.MoveSelection(H.Car->SettingsMenu.RowCount() - 1 - H.Car->SettingsMenu.Selection);
                if (H.Car->SettingsMenu.SelectedId() != TourSettings::ESettingId::DamageMode)
                {
                    return Fail(TEXT("Expected Tab 0 last row to be DamageMode"));
                }
                WaitFrames = 6;
                Stage = 4;
                return false;
            case 4:
                RequestShot(TEXT("settings_en_damage"));
                WaitFrames = 8;
                Stage = 5;
                return false;
            case 5:
                // Live hot-swap to Simplified Chinese on Tab 0 focused on Damage Mode (车损模式).
                TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
                H.Car->SettingsMenu.Draft.Language = ETourLanguage::SimplifiedChinese;
                WaitFrames = 6;
                Stage = 6;
                return false;
            case 6:
                RequestShot(TEXT("settings_zh_damage"));
                WaitFrames = 8;
                Stage = 7;
                return false;
            case 7:
                // Switch to Tab 4 Controls and focus FfbRoadDetail (FFB 路感细节) in zh-CN.
                H.Car->SettingsMenu.MoveCategory(int32(TourSettings::ECategory::Controls) - H.Car->SettingsMenu.Category);
                H.Car->SettingsMenu.FocusZone = TourSettings::ESettingsFocusZone::Options;
                for (int32 I = 0; I < H.Car->SettingsMenu.RowCount(); ++I)
                {
                    if (H.Car->SettingsMenu.RowId(I) == TourSettings::ESettingId::FfbRoadDetail)
                    {
                        H.Car->SettingsMenu.MoveSelection(I - H.Car->SettingsMenu.Selection);
                        break;
                    }
                }
                if (H.Car->SettingsMenu.SelectedId() != TourSettings::ESettingId::FfbRoadDetail)
                {
                    return Fail(TEXT("Expected Tab 4 Controls to expose FfbRoadDetail"));
                }
                WaitFrames = 6;
                Stage = 8;
                return false;
            case 8:
                RequestShot(TEXT("settings_zh_ffb"));
                WaitFrames = 8;
                Stage = 9;
                return false;
            case 9:
                // Switch back to English on Tab 4 Controls focused on FFB Road Detail.
                TourLoc::SetLanguage(ETourLanguage::English);
                H.Car->SettingsMenu.Draft.Language = ETourLanguage::English;
                WaitFrames = 6;
                Stage = 10;
                return false;
            case 10:
                RequestShot(TEXT("settings_en_ffb"));
                WaitFrames = 8;
                Stage = 99;
                return false;
            case 99:
                TourLoc::SetLanguage(ETourLanguage::English);
                UE_LOG(LogTemp, Display, TEXT("TOUR VERIFY Item503VisualProof PASS"));
                return true;
            default:
                return Fail(TEXT("Invalid Item503VisualProof stage"));
            }
        }

    private:
        void Tap(const FSettingsUiHarness& H, FKey Key, int32 NextStage)
        {
            SendViewportKey(H, Key, true);
            HeldKey = Key;
            bKeyHeld = true;
            Stage = NextStage;
        }

        void RequestShot(const TCHAR* Name) const
        {
            if (ShotDir.IsEmpty()) return;
            const FString FullDir = FPaths::IsRelative(ShotDir) ? (FPaths::ProjectDir() / ShotDir) : ShotDir;
            IFileManager::Get().MakeDirectory(*FullDir, true);
            const FString FileBase = ShotPrefix.IsEmpty()
                ? FString(Name)
                : (ShotPrefix + TEXT("_") + FString(Name));
            const FString Path = FullDir / (FileBase + TEXT(".png"));
            FScreenshotRequest::RequestScreenshot(Path, true, false);
            UE_LOG(LogTemp, Display, TEXT("TOUR ITEM503 PROOF shot %s"), *Path);
        }

        bool Fail(const TCHAR* Message)
        {
            UE_LOG(LogTemp, Error, TEXT("TOUR VERIFY Item503VisualProof FAIL: %s"), Message);
            Test->AddError(Message);
            FPlatformMisc::RequestExitWithStatus(false, 1);
            return true;
        }

        FAutomationTestBase* Test = nullptr;
        double StartedAt = 0.0;
        int32 Stage = 0;
        int32 WaitFrames = 0;
        FKey HeldKey = EKeys::Invalid;
        bool bKeyHeld = false;
        bool bCaptureSettings = true;
        FString ShotDir;
        FString ShotPrefix;
    };
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSettingsUiTest,"UnrealTour.Settings.UI",
    EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)
bool FTourSettingsUiTest::RunTest(const FString&)
{
    ADD_LATENT_AUTOMATION_COMMAND(FVerifySettingsUiCommand(this));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSettingsRenderIntegrityTest,"UnrealTour.Settings.RenderIntegrity",
    EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)
bool FTourSettingsRenderIntegrityTest::RunTest(const FString&)
{
    ADD_LATENT_AUTOMATION_COMMAND(FVerifyRenderIntegrityCommand(this));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourItem503VisualProofTest,"UnrealTour.Settings.Item503VisualProof",
    EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)
bool FTourItem503VisualProofTest::RunTest(const FString&)
{
    ADD_LATENT_AUTOMATION_COMMAND(FVerifyItem503VisualProofCommand(this));
    return true;
}
#endif
