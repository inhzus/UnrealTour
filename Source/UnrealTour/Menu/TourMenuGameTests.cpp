#include "../TourMode.h"
#include "../TourDisplay.h"
#include "../HUD/TourSlatePauseMenu.h"
#include "TourMenuUI.h"
#include "TourLocalization.h"
#include "TourInputGlyphs.h"
#include "TourMenuStage.h"
#include "TourMenuSafeFrame.h"
#include "TourMenuModel.h"
#include "TourCircuitDiagram.h"
#include "../Vehicle/TourCarBody.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Camera/PlayerCameraManager.h"
#include "Components/RectLightComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/HUDHitBox.h"
#include "GameFramework/PlayerController.h"
#include "HAL/FileManager.h"
#include "Input/Events.h"
#include "Misc/AutomationTest.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "Slate/SceneViewport.h"
#include "UnrealClient.h"

namespace
{
    struct FMenuHarness
    {
        UWorld* World = nullptr;
        APlayerController* PC = nullptr;
        ATourDriver* Car = nullptr;
        ATourDisplay* Hud = nullptr;
        FSceneViewport* Viewport = nullptr;
        FGeometry Geometry;
        FIntPoint Size = FIntPoint::ZeroValue;
    };

    bool FindMenuHarness(FMenuHarness& Out)
    {
        if (!GEngine) return false;
        for (const FWorldContext& Context : GEngine->GetWorldContexts())
        {
            if (Context.WorldType == EWorldType::Game && Context.World())
            {
                Out.World = Context.World();
                break;
            }
        }
        if (!Out.World) return false;
        Out.PC = Out.World->GetFirstPlayerController();
        if (!Out.PC) return false;
        Out.Car = Cast<ATourDriver>(Out.PC->GetPawn());
        Out.Hud = Cast<ATourDisplay>(Out.PC->GetHUD());
        UGameViewportClient* Client = Out.World->GetGameViewport();
        Out.Viewport = Client ? Client->GetGameViewport() : nullptr;
        if (!Out.Car || !Out.Hud || !Out.Viewport) return false;
        Out.Size = Out.Viewport->GetSizeXY();
        Out.Geometry = Out.Viewport->GetCachedGeometry();
        return Out.Size.X > 0 && Out.Size.Y > 0 && Out.Geometry.GetLocalSize().X > 0.f && Out.Geometry.GetLocalSize().Y > 0.f;
    }

    FVector2D ViewportPixelToScreen(const FMenuHarness& H, FVector2D Pixel)
    {
        const FVector2D Normalized(Pixel.X / double(H.Size.X), Pixel.Y / double(H.Size.Y));
        return H.Geometry.LocalToAbsolute(Normalized * FVector2D(H.Geometry.GetLocalSize()));
    }

    void DispatchKey(const FMenuHarness& H, FKey Key, bool bDown)
    {
        const FKeyEvent Event(Key, FModifierKeysState(), 0, false, 0, 0);
        if (bDown) H.Viewport->OnKeyDown(H.Geometry, Event);
        else H.Viewport->OnKeyUp(H.Geometry, Event);
    }

    void DispatchKeyDown(const FMenuHarness& H, FKey Key)
    {
        DispatchKey(H, Key, true);
        DispatchKey(H, Key, false);
    }

    void DispatchAnalog(const FMenuHarness& H, FKey Key, float Value)
    {
        const FAnalogInputEvent Event(Key, FModifierKeysState(), 0, false, 0, 0, Value);
        H.Viewport->OnAnalogValueChanged(H.Geometry, Event);
    }

    void DispatchLeftClick(const FMenuHarness& H, FVector2D Pixel)
    {
        const FVector2D ScreenPos = ViewportPixelToScreen(H, Pixel);
        TSet<FKey> Pressed;
        Pressed.Add(EKeys::LeftMouseButton);
        const FPointerEvent Event(0, ScreenPos, ScreenPos, Pressed, EKeys::LeftMouseButton, 0.f, FModifierKeysState());
        H.Viewport->OnMouseButtonDown(H.Geometry, Event);
    }

    int32 CountCarBodies(UWorld* World)
    {
        int32 Count = 0;
        for (TActorIterator<ATourCarBody> It(World); It; ++It) ++Count;
        return Count;
    }

    class FTourMenuFlowCommand : public IAutomationLatentCommand
    {
    public:
        explicit FTourMenuFlowCommand(FAutomationTestBase* InTest)
            : Test(InTest), StartedAt(FPlatformTime::Seconds())
        {
            BuildSteps();
        }

        virtual bool Update() override
        {
            if (FPlatformTime::Seconds() - StartedAt > 210.0)
            {
                Fail(TEXT("Timed out waiting for menu flow"));
                return true;
            }
            if (IsEngineExitRequested())
            {
                UE_LOG(LogTemp, Display, TEXT("TOUR VERIFY MenuFlow PASS"));
                return true;
            }
            FMenuHarness H;
            if (!FindMenuHarness(H)) return false;
            if (!bReady)
            {
                // Wait for the HUD, stage and perspective showroom to be live.
                if (!H.Car->IsInMenu() || H.Hud->LastHUDRenderTime <= 0.f || H.World->TimeSeconds < 0.35f) return false;
                ATourMenuStage* Stage = H.Car->MenuStage;
                if (!Stage || !Stage->IsInitialized() || Stage->GetBuiltTrackId().IsEmpty()) return false;
                if (!H.PC->PlayerCameraManager) return false;
                const FMinimalViewInfo POV = H.PC->PlayerCameraManager->GetCameraCacheView();
                if (POV.ProjectionMode != ECameraProjectionMode::Perspective || POV.FOV < 30.f || POV.FOV > 65.f) return false;
                if (FVector::Dist(POV.Location, Stage->GetShowroomView().GetLocation()) > 1.) return false;
                if (Stage->GetStageClock() < 0.2) return false;
                bReady = true;
            }
            if (bWaitingForExit)
            {
                if (++ExitFrames > 90)
                {
                    Fail(TEXT("Escape in started drive did not request engine exit"));
                    return true;
                }
                return false;
            }
            if (bWaitingForHeavyCooldown)
            {
                if (H.Car->IsMenuHeavySwitchCoolingDown()) return false;
                bWaitingForHeavyCooldown = false;
            }
            if (Cooldown > 0)
            {
                --Cooldown;
                return false;
            }
            if (StepIndex >= Steps.Num())
            {
                Fail(TEXT("Menu flow ran past the scripted steps"));
                return true;
            }
            Steps[StepIndex++](H);
            if (bFailed) return true;
            Cooldown = 4;
            return false;
        }

    private:
        void BuildSteps()
        {
            auto Check = [this](TFunction<void(const FMenuHarness&)> Fn)
            {
                Steps.Add(MoveTemp(Fn));
            };
            auto Key = [this](FKey InKey)
            {
                Steps.Add([InKey](const FMenuHarness& H) { DispatchKeyDown(H, InKey); });
            };
            auto Click = [this](FVector2D ReferencePoint, const TCHAR* HitName)
            {
                Steps.Add([this, ReferencePoint, HitName](const FMenuHarness& H)
                {
                    const float S = FMath::Min(H.Size.X / 1600.f, H.Size.Y / 900.f);
                    const FVector2D Pixel = ReferencePoint*S + FVector2D((H.Size.X-1600*S)/2,(H.Size.Y-900*S)/2);
                    const FHUDHitBox* Box = H.Hud->GetHitBoxWithName(FName(HitName));
                    if (!Box) return Fail(TEXT("Expected menu hitbox missing on click"));
                    if (!Box->Contains(Pixel)) return Fail(TEXT("Computed click point falls outside its hitbox"));
                    DispatchLeftClick(H, Pixel);
                });
            };

            // Initial state and live 3D background.
            Check([this](const FMenuHarness& H)
            {
                const TourMenu::FMenuState& Menu = H.Car->Menu;
                if (!H.Car->IsInMenu()) return Fail(TEXT("Expected runtime menu state"));
                if (TourHudLayout::ComputePerfOverlayRect(TourHudLayout::SafeFrameW, TourHudLayout::SafeFrameH,
                    H.Car->Settings.PerfOverlay, H.Car->Settings.bHud, false, H.Car->IsInMenu(), H.Car->IsSettingsOpen(), H.Car->bInspect).bVisible)
                    return Fail(TEXT("PerfOverlay must remain hidden in Main Menu"));
                if (!H.PC->bShowMouseCursor || !H.PC->bEnableClickEvents) return Fail(TEXT("Menu did not enable mouse cursor and click events"));
                if (Menu.Focus != int32(TourMenu::EFocus::Start)) return Fail(TEXT("Default focus is not Start"));
                if (Menu.Vehicle != 0 || Menu.Paint != 0 || Menu.Track != 0 || Menu.Variation != 0 || Menu.MapView != TourMenu::EMapView::Orbit)
                    return Fail(TEXT("Default menu selections are wrong"));
                ATourMenuStage* Stage = H.Car->MenuStage;
                if (!Stage) return Fail(TEXT("Menu stage is missing"));
                if (Stage->GetMapMesh().TriangleCount() != 0) return Fail(TEXT("Unused runtime track relief mesh should not be built"));
                if (Stage->GetRebuildCount() < 1 || Stage->GetBuiltTrackId() != TEXT("silverstone-2024-gp")) return Fail(TEXT("MenuStage did not track Silverstone state"));
                if (FVector::Dist(Stage->GetShowroomView().GetLocation(),Stage->GetPreviewCarLocation()) < 500. || !Stage->HasPreviewCar()) return Fail(TEXT("3D showroom preview is not live"));
                if (!Stage->IsShowroomVisible() || !FMath::IsNearlyZero(Stage->GetShowroomFocalDistance()))
                    return Fail(TEXT("Wave B-1: Showroom should be visible with DOF focal distance disabled on Home"));
                for (TActorIterator<AActor> It(H.World); It; ++It)
                {
                    if (const USkyLightComponent* Sky = It->FindComponentByClass<USkyLightComponent>())
                    {
                        if (Sky->bCloudAmbientOcclusion != 0)
                            return Fail(TEXT("Wave B-1: SkyLight bCloudAmbientOcclusion leaked enabled inside Showroom"));
                    }
                }
                const FMinimalViewInfo POV = H.PC->PlayerCameraManager->GetCameraCacheView();
                if (POV.ProjectionMode != ECameraProjectionMode::Perspective || POV.FOV < 30.f || POV.FOV > 65.f)
                    return Fail(TEXT("Menu camera is not framed on the live showroom"));
                for (const TCHAR* Name : {TEXT("MenuStart"), TEXT("MenuSettings"), TEXT("MenuQuit"),
                     TEXT("MenuVehiclePrev"), TEXT("MenuVehicleNext"), TEXT("TrackCard"),
                     TEXT("MenuTrackPrev"), TEXT("MenuTrackNext"),
                     TEXT("RaceMode0"), TEXT("RaceMode1"), TEXT("RaceMode2"),
                     TEXT("LessLaps"), TEXT("MoreLaps"),
                     TEXT("LessAI"), TEXT("MoreAI"),
                     TEXT("OpenAILineup"), TEXT("HomeAILineupRow"),
                     TEXT("DiffPrev"), TEXT("DiffNext"),
                     TEXT("MenuTimeOfDayPrev"), TEXT("MenuTimeOfDayNext"),
                     TEXT("MenuWeatherPrev"), TEXT("MenuWeatherNext"),
                     TEXT("MenuTireCompoundPrev"), TEXT("MenuTireCompoundNext"),
                     TEXT("MenuPaint0"), TEXT("MenuPaint1"), TEXT("MenuPaint2"), TEXT("MenuPaint3"), TEXT("MenuPaint4")})
                {
                    if (!H.Hud->GetHitBoxWithName(FName(Name))) return Fail(TEXT("Expected menu hitbox missing"));
                }
                if (Menu.RaceMode != TourMenu::ERaceMode::Race || Menu.AICount != TourMenu::DefaultRaceAICount || Menu.LapCount != TourMenu::DefaultLapCount)
                    return Fail(TEXT("Default HOME session is not Race (7 AI, 3 Laps)"));
                // Context-inappropriate camera-angle buttons and single-variation arrows must not exist on Home.
                for (const TCHAR* Removed : {TEXT("MenuMapViewPrev"), TEXT("MenuMapViewNext"),
                     TEXT("View0"), TEXT("View1"), TEXT("View2"), TEXT("CycleView"),
                     TEXT("MenuVariationPrev"), TEXT("MenuVariationNext")})
                {
                    if (H.Hud->GetHitBoxWithName(FName(Removed))) return Fail(TEXT("Removed or disabled hitbox still present on Home"));
                }
                DispatchKeyDown(H, EKeys::V);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.MapView != TourMenu::EMapView::Orbit)
                    return Fail(TEXT("V key on Home must not switch Circuit camera views"));
                // Item 241: G on Home with AI > 0 opens AI Lineup modal overlay; Esc closes cleanly.
                DispatchKeyDown(H, EKeys::G);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsAILineupOpen() || H.Hud->GetHitBoxWithName(TEXT("MenuStart")) != nullptr)
                    return Fail(TEXT("G on Home (Race, 7 AI) did not open AI Lineup overlay exclusively"));
                DispatchKeyDown(H, EKeys::Escape);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsAILineupOpen())
                    return Fail(TEXT("Esc did not close AI Lineup overlay"));
                TourMenu::SetSettingsHook([this](ATourDriver&)
                {
                    bHookCalled = true;
                    return true;
                });
                DispatchKeyDown(H, EKeys::F1);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!bHookCalled) return Fail(TEXT("Settings hook was not invoked from the menu"));
                TourMenu::SetSettingsHook(TourMenu::FSettingsHook());
                DispatchKeyDown(H, EKeys::F1);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsSettingsOpen() || !H.Car->bMenuOverlay || H.Hud->GetHitBoxWithName(TEXT("MenuStart")))
                    return Fail(TEXT("Settings did not take exclusive control"));
                if (UGameViewportClient* Client = H.World->GetGameViewport())
                {
                    if (Client->ViewModeIndex != int32(VMI_Lit) || Client->EngineShowFlags.Wireframe)
                        return Fail(TEXT("F1 in Main Menu switched viewport out of Lit / into Wireframe"));
                }
                if (H.Car->GetUpscalingCapsQueryCount() != 1)
                    return Fail(TEXT("First OpenSettings did not query upscaling capabilities once"));
                DispatchKeyDown(H,EKeys::Escape);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsInMenu() || H.Car->IsSettingsOpen() || H.Car->bMenuOverlay ||
                    H.Car->Menu.Focus!=int32(TourMenu::EFocus::Start) || !H.Hud->GetHitBoxWithName(TEXT("MenuStart")))
                    return Fail(TEXT("Closing Settings lost home focus or menu input"));
                DispatchKeyDown(H, EKeys::Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Settings)) return Fail(TEXT("Down did not move focus to Settings"));
                DispatchKeyDown(H, EKeys::Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Quit)) return Fail(TEXT("Down did not move focus to Quit"));
                DispatchKeyDown(H, EKeys::Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Settings)) return Fail(TEXT("Up did not move focus to Settings"));
                DispatchKeyDown(H, EKeys::Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Start)) return Fail(TEXT("Up did not return focus to Start"));
                DispatchKeyDown(H, EKeys::Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::TireCompound)) return Fail(TEXT("Up from Start in Race did not focus TireCompound"));
                DispatchKeyDown(H, EKeys::Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Weather)) return Fail(TEXT("Up from TireCompound did not focus Weather"));
                DispatchKeyDown(H, EKeys::Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::TimeOfDay)) return Fail(TEXT("Up from Weather did not focus TimeOfDay"));
                DispatchKeyDown(H, EKeys::Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Difficulty)) return Fail(TEXT("Up from TimeOfDay in Race did not focus Difficulty"));
                DispatchKeyDown(H, EKeys::Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::AILineup)) return Fail(TEXT("Up from Difficulty did not focus AILineup"));
                DispatchKeyDown(H, EKeys::Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::AICount)) return Fail(TEXT("Up from AILineup did not focus AICount"));
                DispatchKeyDown(H, EKeys::Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::LapCount)) return Fail(TEXT("Up from AICount in Race did not focus LapCount"));
                DispatchKeyDown(H, EKeys::Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::RaceMode)) return Fail(TEXT("Up from LapCount did not focus Session Mode (RaceMode)"));
                DispatchKeyDown(H, EKeys::Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Track)) return Fail(TEXT("Up from RaceMode did not skip removed MapView/single-variation and focus Track"));
                DispatchKeyDown(H, EKeys::Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Paint)) return Fail(TEXT("Up did not move focus to Paint"));
                DispatchKeyDown(H, EKeys::Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Paint != 1) return Fail(TEXT("Right did not cycle the paint variant"));
                DispatchKeyDown(H, EKeys::Left);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Paint != 0) return Fail(TEXT("Left did not return to the first paint"));
            });
            // Lap count selector + 3-segment session mode + Weather/TireCompound + Qualifying auto-upgrade toast on Home.
            const auto HomeStepPt = [](const TourMenuSafeFrame::FRect& Row, bool bNext) -> FVector2D
            {
                return FVector2D(
                    TourMenuSafeFrame::HomeStepperX + TourMenuSafeFrame::HomeStepperW * (bNext ? 0.75f : 0.25f),
                    Row.Y + Row.H * 0.5f);
            };
            const auto ModeSegPt = [](int32 SegIdx) -> FVector2D
            {
                const float SegW = (TourMenuSafeFrame::HomeRaceModeBar.W - 12.f) / 3.f;
                return FVector2D(
                    TourMenuSafeFrame::HomeRaceModeBar.X + 4.f + float(SegIdx) * (SegW + 2.f) + SegW * 0.5f,
                    TourMenuSafeFrame::HomeRaceModeBar.Y + TourMenuSafeFrame::HomeRaceModeBar.H * 0.5f);
            };
            Click(HomeStepPt(TourMenuSafeFrame::HomeRowWeather, true), TEXT("MenuWeatherNext"));
            Click(HomeStepPt(TourMenuSafeFrame::HomeRowTireCompound, true), TEXT("MenuTireCompoundNext"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Weather != ETourWeather::Cloudy)
                    return Fail(TEXT("MenuWeatherNext on Home did not advance Clear -> Cloudy"));
                if (H.Car->Menu.TireCompound != ETourTireCompoundSetting::Slick ||
                    H.Car->GetSessionTireCompoundSetting() != ETourTireCompoundSetting::Slick)
                    return Fail(TEXT("MenuTireCompoundNext on Home did not advance Auto -> Slick"));
            });
            Click(HomeStepPt(TourMenuSafeFrame::HomeRowWeather, false), TEXT("MenuWeatherPrev"));
            Click(HomeStepPt(TourMenuSafeFrame::HomeRowTireCompound, false), TEXT("MenuTireCompoundPrev"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Weather != ETourWeather::Clear || H.Car->Menu.TireCompound != ETourTireCompoundSetting::Auto)
                    return Fail(TEXT("MenuWeatherPrev/MenuTireCompoundPrev on Home did not restore Clear/Auto"));
            });
            Click(HomeStepPt(TourMenuSafeFrame::HomeRowLaps, true), TEXT("MoreLaps"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.LapCount != 5) return Fail(TEXT("MoreLaps on Home did not step 3 -> 5"));
            });
            Click(HomeStepPt(TourMenuSafeFrame::HomeRowLaps, false), TEXT("LessLaps"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.LapCount != 3) return Fail(TEXT("LessLaps on Home did not step 5 -> 3"));
            });
            Click(ModeSegPt(1), TEXT("RaceMode1"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.RaceMode != TourMenu::ERaceMode::Qualifying || H.Car->Menu.AICount != 0)
                    return Fail(TEXT("RaceMode1 did not switch Race -> Qualifying (0 AI)"));
                if (H.Hud->GetHitBoxWithName(TEXT("LessLaps")) || H.Hud->GetHitBoxWithName(TEXT("MoreLaps")) ||
                    H.Hud->GetHitBoxWithName(TEXT("DiffPrev")) || H.Hud->GetHitBoxWithName(TEXT("DiffNext")))
                    return Fail(TEXT("Laps or Difficulty hitboxes remained active in Qualifying (0 AI)"));
                if (!H.Hud->GetHitBoxWithName(TEXT("LessAI")) || !H.Hud->GetHitBoxWithName(TEXT("MoreAI")))
                    return Fail(TEXT("Opponents hitboxes must stay active in Qualifying to select 1 AI or auto-upgrade"));
            });
            Click(HomeStepPt(TourMenuSafeFrame::HomeRowAICount, true), TEXT("MoreAI"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.RaceMode != TourMenu::ERaceMode::Qualifying || H.Car->Menu.AICount != 1)
                    return Fail(TEXT("MoreAI in Qualifying did not step 0 -> 1 AI"));
                if (!H.Hud->GetHitBoxWithName(TEXT("DiffPrev")) || !H.Hud->GetHitBoxWithName(TEXT("DiffNext")))
                    return Fail(TEXT("Difficulty hitboxes did not activate for 1 AI Qualifying"));
            });
            Click(HomeStepPt(TourMenuSafeFrame::HomeRowAICount, true), TEXT("MoreAI"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.RaceMode != TourMenu::ERaceMode::Race || H.Car->Menu.AICount != 2)
                    return Fail(TEXT("MoreAI at 1 AI in Qualifying did not auto-upgrade to Race (2 AI)"));
                if (!TourMenu::HasStatus(H.Car->Menu))
                    return Fail(TEXT("Qualifying -> Race auto-upgrade did not display status toast"));
                if (!H.Hud->GetHitBoxWithName(TEXT("LessLaps")) || !H.Hud->GetHitBoxWithName(TEXT("MoreLaps")))
                    return Fail(TEXT("Laps hitboxes did not re-enable after auto-upgrading to Race"));
            });
            // Verify Race / Laps / AI / Difficulty / Spectate on Home right session column.
            Click(HomeStepPt(TourMenuSafeFrame::HomeRowLaps, true), TEXT("MoreLaps"));
            Click(HomeStepPt(TourMenuSafeFrame::HomeRowAICount, true), TEXT("MoreAI"));
            Click(HomeStepPt(TourMenuSafeFrame::HomeRowDifficulty, true), TEXT("DiffNext"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.RaceMode!=TourMenu::ERaceMode::Race || H.Car->Menu.LapCount!=5 ||
                    H.Car->Menu.AICount!=3)
                    return Fail(TEXT("Home session controls did not change laps and grid"));
            });
            Click(ModeSegPt(2), TEXT("RaceMode2"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.RaceMode!=TourMenu::ERaceMode::Spectate || TourMenu::TotalGridCars(H.Car->Menu)!=3)
                    return Fail(TEXT("Spectator grid included a human player"));
                // Restore Difficulty & Laps cleanly and switch to Qualifying (0 AI) for single-car flow.
                H.Car->CycleMenuDifficulty(-1);
                H.Car->MenuSetLapCount(3);
            });
            Click(ModeSegPt(1), TEXT("RaceMode1"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.RaceMode != TourMenu::ERaceMode::Qualifying)
                    return Fail(TEXT("RaceMode1 did not switch to Qualifying"));
                if (H.Car->Menu.AICount > 0) H.Car->MenuSetAICount(0);
            });
            Click({54,218},TEXT("OpenVehicle"));
            Click({239,698},TEXT("MenuPaint1"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->MenuPage!=TourMenu::EPage::Vehicle || H.Car->Menu.Paint!=1)
                    return Fail(TEXT("Showroom preview did not follow the pointer"));
            });
            Click({495,698},TEXT("MenuPaint5"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->MenuPage!=TourMenu::EPage::Vehicle || H.Car->Menu.Paint!=5 ||
                    TourMenu::GetPaint(H.Car->Menu).Id != TEXT("rosso-corsa-clean"))
                    return Fail(TEXT("Garage swatch 6 did not select Rosso Corsa"));
                DispatchKeyDown(H,EKeys::Gamepad_FaceButton_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->MenuPage!=TourMenu::EPage::Home || H.Car->Menu.Paint!=0)
                    return Fail(TEXT("Back did not restore the original paint"));
            });
            Click({54,300},TEXT("OpenTrack"));
            Check([this](const FMenuHarness& H)
            {
                // Scheme A2: Circuit page exposes all 3 camera view pills + CycleView button + all visible TrackTabs (TrackTab0..3).
                for (const TCHAR* ViewHit : {TEXT("View0"), TEXT("View1"), TEXT("View2"), TEXT("CycleView")})
                    if (!H.Hud->GetHitBoxWithName(FName(ViewHit))) return Fail(TEXT("Camera view hitbox missing on Circuit page"));
                const int32 NumTracks = TourMenu::Tracks().Num();
                const int32 CurTrack = TourMenu::WrapIndex(H.Car->Menu.Track, NumTracks);
                if (NumTracks < 4) return Fail(TEXT("Expected at least 4 circuits registered on Circuit page"));
                for (int32 TIdx = 0; TIdx < NumTracks; ++TIdx)
                {
                    if (!TourMenuSafeFrame::ComputeCircuitTabRect(NumTracks, CurTrack, TIdx).bVisible) continue;
                    const FName TabName(*FString::Printf(TEXT("TrackTab%d"), TIdx));
                    if (!H.Hud->GetHitBoxWithName(TabName))
                        return Fail(*FString::Printf(TEXT("Circuit track tab hitbox %s missing"), *TabName.ToString()));
                }
                SavedOrbitCamLoc = H.PC->PlayerCameraManager->GetCameraCacheView().Location;
            });
            // Mouse clicks on all 3 Silverstone camera pills + CycleView button.
            Click({444,797},TEXT("View1"));
            Check([this](const FMenuHarness& H)
            {
                const TourMenu::FTrackEntry& Track = TourMenu::GetTrack(H.Car->Menu);
                const FVector CamLoc = H.PC->PlayerCameraManager->GetCameraCacheView().Location;
                if (H.Car->Menu.MapView != TourMenu::EMapView::TopDown ||
                    TourMenu::MapViewLocationCaption(H.Car->Menu.MapView, &Track) != TEXT("SILVERSTONE GP VENUE"))
                    return Fail(TEXT("View1 click did not select Silverstone Helicopter Overview"));
                if (CamLoc.Z < SavedOrbitCamLoc.Z + 15000.0)
                    return Fail(TEXT("Silverstone Overview camera did not elevate above Aerial"));
            });
            Click({608,797},TEXT("View2"));
            Check([this](const FMenuHarness& H)
            {
                const TourMenu::FTrackEntry& Track = TourMenu::GetTrack(H.Car->Menu);
                const FVector CamLoc = H.PC->PlayerCameraManager->GetCameraCacheView().Location;
                if (H.Car->Menu.MapView != TourMenu::EMapView::Cinematic ||
                    TourMenu::MapViewLocationCaption(H.Car->Menu.MapView, &Track) != TEXT("MAGGOTTS & BECKETTS"))
                    return Fail(TEXT("View2 click did not select Silverstone Trackside Sweep"));
                if (FVector::Dist(CamLoc, SavedOrbitCamLoc) < 10000.0)
                    return Fail(TEXT("Silverstone Trackside camera did not cut to Maggotts & Becketts"));
            });
            Click({280,797},TEXT("View0"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.MapView != TourMenu::EMapView::Orbit)
                    return Fail(TEXT("View0 click did not return to Silverstone Hero Aerial"));
            });
            Click({170,797},TEXT("CycleView"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.MapView != TourMenu::EMapView::TopDown)
                    return Fail(TEXT("CycleView footer click did not advance to Overview"));
                // Keyboard V cycles TopDown -> Cinematic -> Orbit.
                DispatchKeyDown(H, EKeys::V);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.MapView != TourMenu::EMapView::Cinematic)
                    return Fail(TEXT("V key on Circuit did not advance to Trackside"));
                DispatchKeyDown(H, EKeys::V);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.MapView != TourMenu::EMapView::Orbit)
                    return Fail(TEXT("V key on Circuit did not wrap back to Aerial"));
                // Direct number keys 2 -> 3 -> 1.
                DispatchKeyDown(H, EKeys::Two);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.MapView != TourMenu::EMapView::TopDown)
                    return Fail(TEXT("Key 2 on Circuit did not select Overview"));
                DispatchKeyDown(H, EKeys::Three);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.MapView != TourMenu::EMapView::Cinematic)
                    return Fail(TEXT("Key 3 on Circuit did not select Trackside"));
                DispatchKeyDown(H, EKeys::One);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.MapView != TourMenu::EMapView::Orbit)
                    return Fail(TEXT("Key 1 on Circuit did not select Aerial"));
                // Gamepad Y cycles views cleanly on Circuit.
                DispatchKeyDown(H, EKeys::Gamepad_FaceButton_Top);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.MapView != TourMenu::EMapView::TopDown)
                    return Fail(TEXT("Gamepad Y on Circuit did not advance to Overview"));
                DispatchKeyDown(H, EKeys::Gamepad_FaceButton_Top);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.MapView != TourMenu::EMapView::Cinematic)
                    return Fail(TEXT("Gamepad Y on Circuit did not advance to Trackside"));
                DispatchKeyDown(H, EKeys::Gamepad_FaceButton_Top);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.MapView != TourMenu::EMapView::Orbit)
                    return Fail(TEXT("Gamepad Y on Circuit did not wrap back to Aerial"));
            });
            Click({1262,797},TEXT("Details"));
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->bMenuDetails)
                    return Fail(TEXT("Circuit guide toggle failed"));
                DispatchKeyDown(H,EKeys::F1);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsSettingsOpen() || H.Hud->GetHitBoxWithName(TEXT("Confirm")))
                    return Fail(TEXT("Settings failed to suspend the circuit page"));
                if (H.Car->GetUpscalingCapsQueryCount() != 1)
                    return Fail(TEXT("Second OpenSettings re-queried upscaling capabilities instead of using session cache"));
                DispatchKeyDown(H,EKeys::Gamepad_Special_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsSettingsOpen() || H.Car->MenuPage!=TourMenu::EPage::Track ||
                    !H.Car->bMenuDetails)
                    return Fail(TEXT("Start did not close Settings and restore the circuit page"));
            });
            Click({1455,797},TEXT("Confirm"));
            Click({54,464},TEXT("MenuSettings"));
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsSettingsOpen() || H.Car->MenuPage!=TourMenu::EPage::Home)
                    return Fail(TEXT("Settings click or circuit confirmation failed"));
                if (H.Car->GetUpscalingCapsQueryCount() != 1)
                    return Fail(TEXT("Third OpenSettings re-queried upscaling capabilities instead of using session cache"));
                DispatchKeyDown(H,EKeys::Gamepad_FaceButton_Right);
            });
            Click(FVector2D(303, 796), TEXT("MenuPaint2"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Paint != 2) return Fail(TEXT("Paint swatch click did not select the third paint"));
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Paint)) return Fail(TEXT("Paint swatch click did not focus Paint"));
            });
            // Click Start Drive: the menu closes and the real drive session begins on the grid.
            Click(FVector2D(1356, 783), TEXT("MenuStart"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsInMenu()) return Fail(TEXT("Start Drive did not close the menu"));
                if (!TourHudLayout::ComputePerfOverlayRect(TourHudLayout::SafeFrameW, TourHudLayout::SafeFrameH,
                    H.Car->Settings.PerfOverlay, H.Car->Settings.bHud, false, H.Car->IsInMenu(), H.Car->IsSettingsOpen(), H.Car->bInspect).bVisible)
                    return Fail(TEXT("PerfOverlay should become visible in-race after Start Drive"));
                if (H.Car->MenuStage) return Fail(TEXT("Menu stage was not torn down on drive start"));
                for (TActorIterator<AActor> It(H.World); It; ++It)
                {
                    if (const USkyLightComponent* Sky = It->FindComponentByClass<USkyLightComponent>())
                    {
                        if (Sky->bCloudAmbientOcclusion == 0)
                            return Fail(TEXT("Wave B-1: SkyLight bCloudAmbientOcclusion was not restored on drive start"));
                    }
                }
                if (CountCarBodies(H.World) != 1) return Fail(TEXT("Drive body was not spawned exactly once"));
                if (H.Car->Route.Length < 580000.) return Fail(TEXT("Drive route was not initialised"));
                if (!FMath::IsNearlyZero(H.Car->ThrottleInput) || !FMath::IsNearlyZero(H.Car->BrakeInput) || !FMath::IsNearlyZero(H.Car->SteeringInput))
                    return Fail(TEXT("Menu start produced non-zero control inputs"));
                if (H.Car->Speed >= 1.0) return Fail(TEXT("Car moved on menu start without input"));
                if (H.PC->bShowMouseCursor) return Fail(TEXT("Drive start left the mouse cursor visible"));
                if (H.Car->Menu.Paint != 2) return Fail(TEXT("Selected paint was not applied to the drive"));
                const FMinimalViewInfo POV = H.PC->PlayerCameraManager->GetCameraCacheView();
                if (POV.ProjectionMode != ECameraProjectionMode::Perspective) return Fail(TEXT("Drive camera did not restore perspective"));
                if (H.Hud->GetHitBoxWithName(TEXT("MenuStart")) != nullptr) return Fail(TEXT("Menu hitboxes survived into the drive"));
                H.Car->MenuSetFocus(TourMenu::EFocus::Start);
                DispatchKeyDown(H, EKeys::M);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsInMenu()) return Fail(TEXT("M did not return to the main menu from driving"));
                if (!H.Car->MenuStage || !H.Car->MenuStage->IsInitialized()) return Fail(TEXT("Menu stage was not restored by M"));
                if (!H.PC->bShowMouseCursor) return Fail(TEXT("Returning to the menu did not restore the mouse cursor"));
                if (H.Car->Menu.Paint != 2) return Fail(TEXT("Menu paint selection was lost after returning to the menu"));
                if (CountCarBodies(H.World) != 1) return Fail(TEXT("Showroom preview car was not respawned"));
            });
            // Item 130 + Item 159 (P1 Hotfix): Track switches on HOME update metadata/minimap without
            // rebuilding the hidden ATourTrack; Nav() hold-repeat never cascades Track or Vehicle swaps;
            // CIRCUIT showcase and StartDriveFromMenu() lazily load the selected track accurately.
            Check([this](const FMenuHarness& H)
            {
                SavedTrackActor = H.Car->GetActiveTrackActor();
                if (!SavedTrackActor || H.Car->ActiveTrackId() != TourTrackRegistry::ETourCircuitId::SilverstoneGP)
                    return Fail(TEXT("Expected Silverstone ATourTrack before Home track switch"));
            });
            Click({1538, 144}, TEXT("MenuTrackNext"));
            Check([this](const FMenuHarness& H)
            {
                const TourMenu::FTrackEntry& Track = TourMenu::GetTrack(H.Car->Menu);
                if (Track.CircuitId != TourTrackRegistry::ETourCircuitId::SpaFrancorchamps ||
                    Track.Id != TEXT("spa-francorchamps-gp"))
                    return Fail(TEXT("MenuTrackNext on Home did not select Spa-Francorchamps"));
                if (H.Car->GetActiveTrackActor() != SavedTrackActor ||
                    H.Car->ActiveTrackId() != TourTrackRegistry::ETourCircuitId::SilverstoneGP)
                    return Fail(TEXT("Switching track on Home must not destroy or rebuild hidden ATourTrack"));
                if (!H.Car->MenuStage || H.Car->MenuStage->GetBuiltTrackId() != TEXT("spa-francorchamps-gp"))
                    return Fail(TEXT("MenuStage did not update metadata for Spa-Francorchamps"));
                if (TourMenu::DiagramPoints(Track.CircuitId).Num() < 1000 ||
                    TourMenu::DiagramLandmarks(Track.CircuitId).Num() < 9)
                    return Fail(TEXT("Spa 2D diagram/landmarks missing"));
                // Keyboard Left on Home Track focus returns to Silverstone without rebuilding ATourTrack.
                DispatchKeyDown(H, EKeys::Left);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetActiveTrackActor() != SavedTrackActor ||
                    TourMenu::GetTrack(H.Car->Menu).Id != TEXT("silverstone-2024-gp"))
                    return Fail(TEXT("Keyboard Left on Home Track focus did not return to Silverstone without rebuilding ATourTrack"));
                // Hold Right down on Track focus: must switch once to Spa and never hold-repeat cascade.
                DispatchKey(H, EKeys::Right, true);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetActiveTrackActor() != SavedTrackActor ||
                    TourMenu::GetTrack(H.Car->Menu).Id != TEXT("spa-francorchamps-gp"))
                    return Fail(TEXT("Keyboard Right on Home Track focus did not switch to Spa without rebuilding ATourTrack"));
                H.Car->Menu.Clock += 0.65;
            });
            Check([this](const FMenuHarness& H)
            {
                const bool bStillSpa = (TourMenu::GetTrack(H.Car->Menu).Id == TEXT("spa-francorchamps-gp"));
                DispatchKey(H, EKeys::Right, false);
                if (!bStillSpa || H.Car->GetActiveTrackActor() != SavedTrackActor)
                    return Fail(TEXT("Nav() hold-repeat cascaded Track selection while Right was held"));
            });
            // Open CIRCUIT tab with Spa selected: lazily loads Spa ATourTrack and shows circuit tabs/guide.
            Click({54, 300}, TEXT("OpenTrack"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->MenuPage != TourMenu::EPage::Track) return Fail(TEXT("Did not open Circuit tab for Spa"));
                if (!H.Hud->GetHitBoxWithName(TEXT("TrackTab0")) || !H.Hud->GetHitBoxWithName(TEXT("TrackTab1")))
                    return Fail(TEXT("Circuit tab missing TrackTab0/TrackTab1 pills"));
                for (const TCHAR* ViewHit : {TEXT("View0"), TEXT("View1"), TEXT("View2"), TEXT("CycleView")})
                    if (!H.Hud->GetHitBoxWithName(FName(ViewHit)))
                        return Fail(TEXT("Spa Circuit tab missing camera view hitbox"));
                if (H.Car->ActiveTrackId() != TourTrackRegistry::ETourCircuitId::SpaFrancorchamps ||
                    H.Car->GetActiveTrackActor() == SavedTrackActor)
                    return Fail(TEXT("Opening Circuit tab did not lazily load Spa ATourTrack"));
                if (!H.Car->MenuStage || H.Car->MenuStage->IsShowroomVisible())
                    return Fail(TEXT("Wave B-1: SetShowroomVisible(false) was not applied on Circuit tab"));
                {
                    TInlineComponentArray<URectLightComponent*> StageLights;
                    H.Car->MenuStage->GetComponents<URectLightComponent>(StageLights);
                    for (const URectLightComponent* L : StageLights)
                    {
                        if (L->IsVisible() || L->CastShadows)
                            return Fail(TEXT("Wave B-1: Studio RectLight leaked visible/shadowing onto Circuit tab"));
                    }
                    if (const UStaticMeshComponent* Gallery = H.Car->MenuStage->FindComponentByClass<UStaticMeshComponent>())
                    {
                        if (Gallery->IsVisible() || Gallery->CastShadow)
                            return Fail(TEXT("Wave B-1: ShowroomGallery leaked visible/shadowing onto Circuit tab"));
                    }
                    for (TActorIterator<AActor> It(H.World); It; ++It)
                    {
                        if (const USkyLightComponent* Sky = It->FindComponentByClass<USkyLightComponent>())
                        {
                            if (Sky->bCloudAmbientOcclusion == 0)
                                return Fail(TEXT("Wave B-1: SkyLight bCloudAmbientOcclusion was not restored on Circuit tab"));
                        }
                    }
                }
                SavedOrbitCamLoc = H.PC->PlayerCameraManager->GetCameraCacheView().Location;
            });
            // Verify Spa-Francorchamps 3-view camera switching (mouse + keyboard V + gamepad Y).
            Click({444, 797}, TEXT("View1"));
            Check([this](const FMenuHarness& H)
            {
                const TourMenu::FTrackEntry& Track = TourMenu::GetTrack(H.Car->Menu);
                const FVector CamLoc = H.PC->PlayerCameraManager->GetCameraCacheView().Location;
                if (H.Car->Menu.MapView != TourMenu::EMapView::TopDown ||
                    TourMenu::MapViewLocationCaption(H.Car->Menu.MapView, &Track) != TEXT("SPA-FRANCORCHAMPS"))
                    return Fail(TEXT("View1 click did not select Spa Helicopter Overview"));
                if (CamLoc.Z < SavedOrbitCamLoc.Z + 30000.0)
                    return Fail(TEXT("Spa Overview camera did not elevate above Eau Rouge Aerial"));
                DispatchKeyDown(H, EKeys::V);
            });
            Check([this](const FMenuHarness& H)
            {
                const TourMenu::FTrackEntry& Track = TourMenu::GetTrack(H.Car->Menu);
                if (H.Car->Menu.MapView != TourMenu::EMapView::Cinematic ||
                    TourMenu::MapViewLocationCaption(H.Car->Menu.MapView, &Track) != TEXT("POUHON DOUBLE APEX"))
                    return Fail(TEXT("V key on Spa Circuit did not select Pouhon Trackside Sweep"));
                DispatchKeyDown(H, EKeys::Gamepad_FaceButton_Top);
            });
            Check([this](const FMenuHarness& H)
            {
                const TourMenu::FTrackEntry& Track = TourMenu::GetTrack(H.Car->Menu);
                if (H.Car->Menu.MapView != TourMenu::EMapView::Orbit ||
                    TourMenu::MapViewLocationCaption(H.Car->Menu.MapView, &Track) != TEXT("EAU ROUGE & RAIDILLON"))
                    return Fail(TEXT("Gamepad Y on Spa Circuit did not wrap back to Eau Rouge Aerial"));
                // Leave Spa on Trackside so switching to Silverstone verifies reset to Orbit.
                DispatchKeyDown(H, EKeys::Three);
            });
            Click({1262, 797}, TEXT("Details"));
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->bMenuDetails || TourMenu::GetTrack(H.Car->Menu).Highlights.Num() != 6)
                    return Fail(TEXT("Spa Circuit Guide did not open with 6 corner highlights"));
                if (H.Car->Menu.MapView != TourMenu::EMapView::Cinematic)
                    return Fail(TEXT("Spa MapView did not remain Trackside with Circuit Guide open"));
                bWaitingForHeavyCooldown = true;
            });
            // Switch Spa -> Silverstone via TrackTab0 pill on CIRCUIT tab (using single-source ComputeCircuitTabRect),
            // verify reset to Orbit & cooldown debounce, then TrackTab1 back to Spa.
            const auto TabCenter = [](int32 SelectedIdx, int32 TabIdx) -> FVector2D
            {
                const TourMenuSafeFrame::FCircuitTabRect R =
                    TourMenuSafeFrame::ComputeCircuitTabRect(TourMenu::Tracks().Num(), SelectedIdx, TabIdx);
                return FVector2D(R.CenterX(), R.CenterY());
            };
            Click(TabCenter(1, 0), TEXT("TrackTab0"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->ActiveTrackId() != TourTrackRegistry::ETourCircuitId::SilverstoneGP ||
                    !H.Car->MenuStage || H.Car->MenuStage->GetBuiltTrackId() != TEXT("silverstone-2024-gp"))
                    return Fail(TEXT("TrackTab0 on Circuit tab did not swap live to Silverstone"));
                if (H.Car->Menu.MapView != TourMenu::EMapView::Orbit)
                    return Fail(TEXT("Switching circuit Spa -> Silverstone did not reset MapView to Orbit"));
                bWaitingForHeavyCooldown = true;
            });
            Click(TabCenter(0, 1), TEXT("TrackTab1"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->ActiveTrackId() != TourTrackRegistry::ETourCircuitId::SpaFrancorchamps ||
                    !H.Car->MenuStage || H.Car->MenuStage->GetBuiltTrackId() != TEXT("spa-francorchamps-gp"))
                    return Fail(TEXT("TrackTab1 on Circuit tab did not swap live back to Spa"));
                // Verify immediate follow-up swap during heavy cooldown is debounced.
                if (H.Car->IsMenuHeavySwitchCoolingDown())
                {
                    H.Car->MenuSetFocus(TourMenu::EFocus::Track);
                    H.Car->MenuAdjust(-1);
                    if (H.Car->ActiveTrackId() != TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
                        return Fail(TEXT("Heavy track switch cooldown failed to debounce immediate cascade"));
                }
                bWaitingForHeavyCooldown = true;
            });
            // Switch Spa -> Silverstone on CIRCUIT then Cancel (Esc): restores Spa on HOME without rebuilding ATourTrack.
            Click(TabCenter(1, 0), TEXT("TrackTab0"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->ActiveTrackId() != TourTrackRegistry::ETourCircuitId::SilverstoneGP)
                    return Fail(TEXT("Pre-cancel Circuit switch to Silverstone failed"));
                SavedTrackActor = H.Car->GetActiveTrackActor();
                DispatchKeyDown(H, EKeys::Escape);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->MenuPage != TourMenu::EPage::Home ||
                    TourMenu::GetTrack(H.Car->Menu).Id != TEXT("spa-francorchamps-gp"))
                    return Fail(TEXT("Cancel on Circuit tab did not restore Spa selection on Home"));
                if (H.Car->GetActiveTrackActor() != SavedTrackActor ||
                    H.Car->ActiveTrackId() != TourTrackRegistry::ETourCircuitId::SilverstoneGP)
                    return Fail(TEXT("Cancel from Circuit to Home must not synchronously rebuild hidden ATourTrack"));
            });
            // Launch drive on Spa-Francorchamps from HOME while hidden ATourTrack was Silverstone:
            // verifies StartDriveFromMenu() accurately loads Spa (7.004 km route, Spa sectors, 3D S/F grid).
            Click(FVector2D(1356, 783), TEXT("MenuStart"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsInMenu()) return Fail(TEXT("Start Drive on Spa did not close the menu"));
                if (H.Car->ActiveTrackId() != TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
                    return Fail(TEXT("Start Drive on Spa did not load Spa active track"));
                if (H.Car->Route.Length < 695000. || H.Car->Route.Length > 706000.)
                    return Fail(TEXT("Spa drive route length out of expected 7.004 km range"));
                if (H.Car->Instruments.GetSplitOne() != 189 || H.Car->Instruments.GetSplitTwo() != 444)
                    return Fail(TEXT("Spa sector fractions were not configured on HUD telemetry"));
                if (H.Car->GetActorLocation().Z < 3000.)
                    return Fail(TEXT("Spa car did not spawn on 3D S/F grid (~36 m Z)"));
                if (CountCarBodies(H.World) != 1) return Fail(TEXT("Spa drive body count wrong"));
                if (!TourHudLayout::ComputePerfOverlayRect(TourHudLayout::SafeFrameW, TourHudLayout::SafeFrameH,
                    H.Car->Settings.PerfOverlay, H.Car->Settings.bHud, false, H.Car->IsInMenu(), H.Car->IsSettingsOpen(), H.Car->bInspect).bVisible)
                    return Fail(TEXT("PerfOverlay should be visible in-race on Spa"));
                // Return to Main Menu cleanly from Spa.
                DispatchKeyDown(H, EKeys::M);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsInMenu()) return Fail(TEXT("M did not return to Main Menu from Spa"));
                if (H.Car->ActiveTrackId() != TourTrackRegistry::ETourCircuitId::SpaFrancorchamps ||
                    TourMenu::GetTrack(H.Car->Menu).Id != TEXT("spa-francorchamps-gp"))
                    return Fail(TEXT("Returning to Main Menu from Spa lost Spa selection"));
                if (!H.Car->MenuStage || !H.Car->MenuStage->IsInitialized())
                    return Fail(TEXT("MenuStage not restored after Spa return"));
                SavedTrackActor = H.Car->GetActiveTrackActor();
            });
            // Switch back from Spa to Silverstone GP on Home: must NOT rebuild hidden ATourTrack yet.
            Click({1498, 144}, TEXT("MenuTrackPrev"));
            Check([this](const FMenuHarness& H)
            {
                if (TourMenu::GetTrack(H.Car->Menu).Id != TEXT("silverstone-2024-gp"))
                    return Fail(TEXT("Switching back from Spa to Silverstone on Home failed"));
                if (H.Car->GetActiveTrackActor() != SavedTrackActor ||
                    H.Car->ActiveTrackId() != TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
                    return Fail(TEXT("Switching Spa -> Silverstone on Home must not rebuild hidden ATourTrack"));
                // Hold Right on Vehicle focus: must swap once to GT3 and never hold-repeat cascade.
                H.Car->MenuSetFocus(TourMenu::EFocus::Vehicle);
                DispatchKey(H, EKeys::Right, true);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Vehicle != 1)
                    return Fail(TEXT("Keyboard Right on Home Vehicle focus did not switch to GT3"));
                bWaitingForHeavyCooldown = true;
            });
            Check([this](const FMenuHarness& H)
            {
                H.Car->Menu.Clock += 0.65;
            });
            Check([this](const FMenuHarness& H)
            {
                const bool bStillGt3 = (H.Car->Menu.Vehicle == 1);
                DispatchKey(H, EKeys::Right, false);
                if (!bStillGt3)
                    return Fail(TEXT("Nav() hold-repeat cascaded Vehicle selection while Right was held"));
            });
            Click({54,218},TEXT("OpenVehicle"));
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Vehicle != 1 || H.Car->Menu.Paint != 0 ||
                    H.Car->Menu.Focus != int32(TourMenu::EFocus::Vehicle))
                    return Fail(TEXT("GT3 Garage did not open focused on Vehicle with original livery"));
                // Move focus Down to Paint swatches, then Left wraps to last GT3 paint ('volt').
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Paint))
                    return Fail(TEXT("D-Pad Down in Garage did not move focus from Vehicle to Paint"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Left);
            });
            Check([this](const FMenuHarness& H)
            {
                if (TourMenu::GetPaint(H.Car->Menu).Id != TEXT("nero-nemesis"))
                    return Fail(TEXT("D-pad Left on Paint did not wrap to the last GT3 paint"));
                DispatchKeyDown(H, EKeys::Gamepad_FaceButton_Bottom);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->MenuPage != TourMenu::EPage::Home)
                    return Fail(TEXT("Gamepad confirmation failed"));

                // --- Item 160 + Item 199: Complete Pure-Gamepad-Only Walkthrough (Zero Mouse Clicks!) ---
                // 1) HOME Quit Confirmation Dialog: B opens modal defaulting to Cancel; Left/Right selects Cancel vs Quit;
                //    A on Cancel cancels cleanly; second B cancels cleanly.
                H.Car->MenuSetFocus(TourMenu::EFocus::Start);
                DispatchKeyDown(H, EKeys::Gamepad_FaceButton_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsInMenu() || IsEngineExitRequested() ||
                    H.Car->MenuPage != TourMenu::EPage::Home ||
                    H.Car->Menu.Focus != int32(TourMenu::EFocus::Quit) ||
                    !H.Car->bMenuQuitConfirm || H.Car->bMenuQuitConfirmSelectQuit)
                    return Fail(TEXT("B on Home must open Quit Confirm modal defaulting safely to Cancel"));
                if (!H.Hud->GetHitBoxWithName(TEXT("QuitConfirmCancel")) || !H.Hud->GetHitBoxWithName(TEXT("QuitConfirmQuit")) ||
                    H.Hud->GetHitBoxWithName(TEXT("MenuStart")) != nullptr)
                    return Fail(TEXT("Quit Confirm modal hitboxes missing or background MenuStart leaked"));
                // D-Pad Right highlights Quit; D-Pad Left returns to Cancel; A on Cancel dismisses safely.
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->bMenuQuitConfirm || !H.Car->bMenuQuitConfirmSelectQuit)
                    return Fail(TEXT("D-Pad Right in Quit Confirm did not select Quit"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Left);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->bMenuQuitConfirm || H.Car->bMenuQuitConfirmSelectQuit)
                    return Fail(TEXT("D-Pad Left in Quit Confirm did not select Cancel"));
                DispatchKeyDown(H, EKeys::Gamepad_FaceButton_Bottom);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsInMenu() || IsEngineExitRequested() ||
                    H.Car->bMenuQuitConfirm ||
                    H.Car->Menu.Focus != int32(TourMenu::EFocus::Start))
                    return Fail(TEXT("A on Cancel in Quit Confirm did not dismiss safely back to Start"));
                // Also verify B -> B cancel path remains intact.
                DispatchKeyDown(H, EKeys::Gamepad_FaceButton_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->bMenuQuitConfirm) return Fail(TEXT("Second B-open of Quit Confirm failed"));
                DispatchKeyDown(H, EKeys::Gamepad_FaceButton_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsInMenu() || IsEngineExitRequested() ||
                    H.Car->bMenuQuitConfirm ||
                    H.Car->Menu.Focus != int32(TourMenu::EFocus::Start))
                    return Fail(TEXT("B cancel in Quit Confirm failed"));
                // 1b) Pure-Gamepad HOME Session Mode / Laps / Opponents / Difficulty / Atmosphere / Tire navigation!
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::TireCompound))
                    return Fail(TEXT("D-Pad Up from Start in Qualifying did not focus TireCompound"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Weather))
                    return Fail(TEXT("D-Pad Up from TireCompound did not focus Weather"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::TimeOfDay))
                    return Fail(TEXT("D-Pad Up from Weather did not focus TimeOfDay"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::AICount))
                    return Fail(TEXT("D-Pad Up from TimeOfDay in Qualifying (0 AI) did not skip disabled Difficulty to AICount"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::RaceMode))
                    return Fail(TEXT("D-Pad Up from AICount in Qualifying did not skip disabled LapCount to RaceMode"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Left);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.RaceMode != TourMenu::ERaceMode::Race)
                    return Fail(TEXT("D-Pad Left on Home RaceMode did not switch Qualifying -> Race"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::LapCount))
                    return Fail(TEXT("D-Pad Down from RaceMode in Race did not focus LapCount"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.LapCount != 5)
                    return Fail(TEXT("D-Pad Right on Home LapCount did not step 3 -> 5"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Left);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.LapCount != 3)
                    return Fail(TEXT("D-Pad Left on Home LapCount did not step 5 -> 3"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::AICount))
                    return Fail(TEXT("D-Pad Down from LapCount in Race did not focus Opponents (AICount)"));
                SavedAiCount = H.Car->Menu.AICount;
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.AICount == SavedAiCount)
                    return Fail(TEXT("D-Pad Right on Home AICount did not change opponents count"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::AILineup))
                    return Fail(TEXT("D-Pad Down from AICount did not focus AILineup"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Difficulty))
                    return Fail(TEXT("D-Pad Down from AILineup did not focus AI Difficulty"));
                SavedDifficulty = H.Car->Settings.AiDifficulty;
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Settings.AiDifficulty == SavedDifficulty)
                    return Fail(TEXT("D-Pad Right on Home Difficulty did not cycle AI difficulty"));
                // Restore Difficulty & return to Qualifying (0 AI) cleanly before continuing.
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Left);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Settings.AiDifficulty != SavedDifficulty)
                    return Fail(TEXT("D-Pad Left on Home Difficulty did not step back"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Up);
            });
            Check([this](const FMenuHarness& H)
            {
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Up);
            });
            Check([this](const FMenuHarness& H)
            {
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Up);
            });
            Check([this](const FMenuHarness& H)
            {
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::RaceMode))
                    return Fail(TEXT("D-Pad Up 4x did not return to RaceMode"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.RaceMode != TourMenu::ERaceMode::Qualifying)
                    return Fail(TEXT("D-Pad Right on RaceMode did not return to Qualifying"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::AICount))
                    return Fail(TEXT("D-Pad Down from RaceMode in Qualifying did not skip disabled LapCount to AICount"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::TimeOfDay))
                    return Fail(TEXT("D-Pad Down from AICount in Qualifying (0 AI) did not skip disabled Difficulty to TimeOfDay"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Weather))
                    return Fail(TEXT("D-Pad Down from TimeOfDay did not focus Weather"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::TireCompound))
                    return Fail(TEXT("D-Pad Down from Weather did not focus TireCompound"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Start))
                    return Fail(TEXT("D-Pad Down from TireCompound did not focus Start"));
                // 2) Global L1/R1 5-tab cycling forward: HOME -> GARAGE -> CIRCUIT -> AI LINEUP -> SETTINGS -> HOME.
                SavedTrackActor = H.Car->GetActiveTrackActor();
                DispatchKeyDown(H, EKeys::Gamepad_RightShoulder);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->MenuPage != TourMenu::EPage::Vehicle || H.Car->IsSettingsOpen() ||
                    H.Car->GetMenuHeaderTabIndex() != 1 ||
                    H.Car->Menu.Focus != int32(TourMenu::EFocus::Vehicle))
                    return Fail(TEXT("R1 from Home did not open Garage with Vehicle focus"));
                if (H.Car->GetActiveTrackActor() != SavedTrackActor)
                    return Fail(TEXT("R1 Home -> Garage must not rebuild hidden ATourTrack"));
                bWaitingForHeavyCooldown = true;
            });
            // Inside GARAGE: D-Pad Right cycles across all registered vehicles back to SU7 Ultra cleanly!
            const int32 TotalGarageVehicles = TourMenu::Vehicles().Num();
            for (int32 VehStep = 1; VehStep < TotalGarageVehicles; ++VehStep)
            {
                const int32 ExpectedIdx = (1 + VehStep) % TotalGarageVehicles;
                Check([this](const FMenuHarness& H)
                {
                    DispatchKeyDown(H, EKeys::Gamepad_DPad_Right);
                });
                Check([this, ExpectedIdx](const FMenuHarness& H)
                {
                    if (H.Car->Menu.Vehicle != ExpectedIdx)
                        return Fail(TEXT("D-Pad Right on Garage Vehicle focus did not advance to next vehicle"));
                    if (ExpectedIdx != 0)
                    {
                        bWaitingForHeavyCooldown = true;
                    }
                    else
                    {
                        if (TourMenu::GetVehicle(H.Car->Menu).Id != TEXT("su7-ultra"))
                            return Fail(TEXT("Garage vehicle wrap did not return to SU7 Ultra"));
                        // Move focus Down to Paint swatches and pick SU7 Space Silver via pure D-Pad!
                        DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
                    }
                });
            }
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Paint))
                    return Fail(TEXT("D-Pad Down in Garage did not focus SU7 Paint swatches"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                // Advance to Space Silver (index 4 from 2 -> 3 -> 4).
                if (H.Car->Menu.Paint != 3)
                    return Fail(TEXT("D-Pad Right on SU7 Paint did not advance paint swatch"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (TourMenu::GetPaint(H.Car->Menu).Id != TEXT("space-silver-clean"))
                    return Fail(TEXT("D-Pad Right on SU7 Paint did not reach Space Silver swatch"));
                // Verify Right Stick X orbits the 3D showroom car cleanly!
                SavedShowroomYaw = H.Car->MenuStage ? H.Car->MenuStage->GetPreviewYaw() : 0.f;
                DispatchAnalog(H, EKeys::Gamepad_RightX, 0.85f);
            });
            Check([this](const FMenuHarness& H)
            {
                DispatchAnalog(H, EKeys::Gamepad_RightX, 0.0f);
                const float NewYaw = H.Car->MenuStage ? H.Car->MenuStage->GetPreviewYaw() : SavedShowroomYaw;
                if (FMath::Abs(NewYaw - SavedShowroomYaw) < 0.25f)
                    return Fail(TEXT("Right Stick X in Garage did not orbit showroom car"));
                // Verify Down moves focus to Start Drive on Garage, then Up returns to Paint.
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Start))
                    return Fail(TEXT("D-Pad Down from Paint in Garage did not focus Start Drive"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Paint))
                    return Fail(TEXT("D-Pad Up from Start in Garage did not return to Paint"));
                bWaitingForHeavyCooldown = true;
            });
            // Analog RT cycles Vehicle from ANY row (SU7 -> GT3 with nero-nemesis paint), held RT never cascades!
            Check([this](const FMenuHarness& H)
            {
                DispatchAnalog(H, EKeys::Gamepad_RightTriggerAxis, 0.75f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Vehicle != 1 || TourMenu::GetPaint(H.Car->Menu).Id != TEXT("nero-nemesis"))
                    return Fail(TEXT("Analog RT in Garage did not cycle SU7 -> GT3 preserving nero-nemesis paint"));
                DispatchAnalog(H, EKeys::Gamepad_RightTriggerAxis, 0.85f);
                bWaitingForHeavyCooldown = true;
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Vehicle != 1)
                    return Fail(TEXT("Held analog RT in Garage cascaded Vehicle swap"));
                DispatchAnalog(H, EKeys::Gamepad_RightTriggerAxis, 0.0f);
            });
            Check([this](const FMenuHarness& H)
            {
                // Digital LT returns to SU7 (preserving Space Silver), then RT back to GT3.
                DispatchKeyDown(H, EKeys::Gamepad_LeftTrigger);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Vehicle != 0 || TourMenu::GetPaint(H.Car->Menu).Id != TEXT("space-silver-clean"))
                    return Fail(TEXT("LT in Garage did not return to SU7 preserving Space Silver"));
                bWaitingForHeavyCooldown = true;
            });
            Check([this](const FMenuHarness& H)
            {
                DispatchKeyDown(H, EKeys::Gamepad_RightTrigger);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Vehicle != 1 || TourMenu::GetPaint(H.Car->Menu).Id != TEXT("nero-nemesis"))
                    return Fail(TEXT("RT in Garage did not return to GT3 with nero-nemesis paint"));
                // Left Stick X threshold test inside GARAGE (Paint focus): 0.50 ignored, 0.65 wraps nero-nemesis -> index 0, held never repeats.
                DispatchAnalog(H, EKeys::Gamepad_LeftX, 0.50f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (TourMenu::GetPaint(H.Car->Menu).Id != TEXT("nero-nemesis"))
                    return Fail(TEXT("Left Stick below 0.55 threshold moved Garage paint"));
                DispatchAnalog(H, EKeys::Gamepad_LeftX, 0.65f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Paint != 0)
                    return Fail(TEXT("Left Stick Right >= 0.55 on Paint did not wrap paint to index 0"));
                DispatchAnalog(H, EKeys::Gamepad_LeftX, 0.85f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Paint != 0)
                    return Fail(TEXT("Held Left Stick in Garage repeated paint change"));
                DispatchAnalog(H, EKeys::Gamepad_LeftX, 0.30f);
            });
            Check([this](const FMenuHarness& H)
            {
                // Still >= 0.25 re-arm: pushing back to 0.75 must NOT fire again.
                DispatchAnalog(H, EKeys::Gamepad_LeftX, 0.75f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Paint != 0)
                    return Fail(TEXT("Left Stick re-triggered without dipping below 0.25 re-arm"));
                DispatchAnalog(H, EKeys::Gamepad_LeftX, 0.0f);
            });
            Check([this](const FMenuHarness& H)
            {
                // Re-armed below 0.25: push Left (-0.65) to wrap back to nero-nemesis paint.
                DispatchAnalog(H, EKeys::Gamepad_LeftX, -0.65f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (TourMenu::GetPaint(H.Car->Menu).Id != TEXT("nero-nemesis"))
                    return Fail(TEXT("Re-armed Left Stick Left in Garage did not wrap paint back to nero-nemesis"));
                DispatchAnalog(H, EKeys::Gamepad_LeftX, 0.0f);
                bWaitingForHeavyCooldown = true;
            });
            // R1: GARAGE -> CIRCUIT (lazily loads Silverstone GP, focused on Track).
            Check([this](const FMenuHarness& H)
            {
                DispatchKeyDown(H, EKeys::Gamepad_RightShoulder);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->MenuPage != TourMenu::EPage::Track || H.Car->IsSettingsOpen() ||
                    H.Car->GetMenuHeaderTabIndex() != 2 ||
                    H.Car->Menu.Focus != int32(TourMenu::EFocus::Track) ||
                    H.Car->ActiveTrackId() != TourTrackRegistry::ETourCircuitId::SilverstoneGP)
                    return Fail(TEXT("R1 from Garage did not open Circuit tab focused on Track with Silverstone"));
                bWaitingForHeavyCooldown = true;
            });
            // Inside CIRCUIT: BOTH Left/Right on Track focus AND RT/LT switch Silverstone <-> Spa!
            Check([this](const FMenuHarness& H)
            {
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->ActiveTrackId() != TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
                    return Fail(TEXT("D-Pad Right on Circuit Track focus did not switch Silverstone -> Spa"));
                bWaitingForHeavyCooldown = true;
            });
            Check([this](const FMenuHarness& H)
            {
                DispatchAnalog(H, EKeys::Gamepad_LeftTriggerAxis, 0.75f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->ActiveTrackId() != TourTrackRegistry::ETourCircuitId::SilverstoneGP)
                    return Fail(TEXT("Analog LT on Circuit tab did not switch back to Silverstone"));
                DispatchAnalog(H, EKeys::Gamepad_LeftTriggerAxis, 0.85f);
                bWaitingForHeavyCooldown = true;
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->ActiveTrackId() != TourTrackRegistry::ETourCircuitId::SilverstoneGP)
                    return Fail(TEXT("Held analog LT on Circuit tab cascaded track swap"));
                DispatchAnalog(H, EKeys::Gamepad_LeftTriggerAxis, 0.0f);
                // D-Pad Down -> Camera View (MapView): Left/Right selects AERIAL -> OVERVIEW -> TRACKSIDE -> AERIAL!
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::MapView))
                    return Fail(TEXT("D-Pad Down from Track on Circuit did not focus Camera View (MapView)"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.MapView != TourMenu::EMapView::TopDown)
                    return Fail(TEXT("D-Pad Right on Circuit MapView did not select OVERVIEW"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.MapView != TourMenu::EMapView::Cinematic)
                    return Fail(TEXT("D-Pad Right on Circuit MapView did not select TRACKSIDE"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.MapView != TourMenu::EMapView::Orbit)
                    return Fail(TEXT("D-Pad Right on Circuit MapView did not wrap to AERIAL"));
                // Scheme A2 Circuit: D-Pad Down from MapView goes TimeOfDay -> Weather -> Start.
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::TimeOfDay))
                    return Fail(TEXT("D-Pad Down from MapView on Circuit did not focus TimeOfDay"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Weather))
                    return Fail(TEXT("D-Pad Down from TimeOfDay on Circuit did not focus Weather"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Start))
                    return Fail(TEXT("D-Pad Down from Weather on Circuit did not focus Start"));
                // R1: CIRCUIT(2) -> AI LINEUP(3).
                DispatchKeyDown(H, EKeys::Gamepad_RightShoulder);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsAILineupOpen() || H.Car->GetMenuHeaderTabIndex() != 3)
                    return Fail(TEXT("R1 from Circuit did not open top-level AI Lineup tab (3)"));
                // R1: AI LINEUP(3) -> SETTINGS(4).
                DispatchKeyDown(H, EKeys::Gamepad_RightShoulder);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsSettingsOpen() || !H.Car->bMenuOverlay ||
                    H.Car->GetMenuHeaderTabIndex() != 4 ||
                    H.Car->SettingsMenu.Category != 0)
                    return Fail(TEXT("R1 from AI Lineup did not open Settings tab (4)"));
                if (H.Car->GetUpscalingCapsQueryCount() != 1)
                    return Fail(TEXT("R1 into Settings re-queried upscaling caps instead of using cache"));
                // Inside SETTINGS: RT/LT cycle Settings sub-categories, Left Stick moves row selection.
                DispatchKeyDown(H, EKeys::Gamepad_RightTrigger);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->SettingsMenu.Category != 1)
                    return Fail(TEXT("RT in Settings did not advance to category 1"));
                DispatchAnalog(H, EKeys::Gamepad_RightTriggerAxis, 0.75f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->SettingsMenu.Category != 2)
                    return Fail(TEXT("Analog RT in Settings did not advance to category 2"));
                DispatchAnalog(H, EKeys::Gamepad_RightTriggerAxis, 0.0f);
            });
            Check([this](const FMenuHarness& H)
            {
                DispatchKeyDown(H, EKeys::Gamepad_LeftTrigger);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->SettingsMenu.Category != 1)
                    return Fail(TEXT("LT in Settings did not step back to category 1"));
                DispatchAnalog(H, EKeys::Gamepad_LeftY, -0.70f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->SettingsMenu.Selection != 1)
                    return Fail(TEXT("Left Stick Down in Settings did not move selection to row 1"));
                DispatchAnalog(H, EKeys::Gamepad_LeftY, 0.0f);
            });
            Check([this](const FMenuHarness& H)
            {
                DispatchAnalog(H, EKeys::Gamepad_LeftY, 0.70f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->SettingsMenu.Selection != 0)
                    return Fail(TEXT("Left Stick Up in Settings did not move selection back to row 0"));
                DispatchAnalog(H, EKeys::Gamepad_LeftY, 0.0f);
                // R1: SETTINGS(4) -> wraps back to HOME(0) with deterministic focus restoration.
                DispatchKeyDown(H, EKeys::Gamepad_RightShoulder);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsSettingsOpen() || H.Car->bMenuOverlay ||
                    H.Car->MenuPage != TourMenu::EPage::Home ||
                    H.Car->GetMenuHeaderTabIndex() != 0 ||
                    H.Car->Menu.Focus != int32(TourMenu::EFocus::Start))
                    return Fail(TEXT("R1 from Settings did not wrap cleanly back to Home"));
                // 3) Reverse L1 full 5-tab cycle: HOME(0) -> SETTINGS(4) -> AI LINEUP(3) -> CIRCUIT(2) -> GARAGE(1) -> HOME(0).
                DispatchKeyDown(H, EKeys::Gamepad_LeftShoulder);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsSettingsOpen() || H.Car->GetMenuHeaderTabIndex() != 4)
                    return Fail(TEXT("L1 from Home did not wrap to Settings (4)"));
                DispatchKeyDown(H, EKeys::Gamepad_LeftShoulder);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsSettingsOpen() || !H.Car->IsAILineupOpen() ||
                    H.Car->GetMenuHeaderTabIndex() != 3)
                    return Fail(TEXT("L1 from Settings did not switch to AI Lineup (3)"));
                DispatchKeyDown(H, EKeys::Gamepad_LeftShoulder);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsAILineupOpen() || H.Car->MenuPage != TourMenu::EPage::Track ||
                    H.Car->GetMenuHeaderTabIndex() != 2)
                    return Fail(TEXT("L1 from AI Lineup did not switch to Circuit (2)"));
                DispatchKeyDown(H, EKeys::Gamepad_LeftShoulder);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->MenuPage != TourMenu::EPage::Vehicle || H.Car->GetMenuHeaderTabIndex() != 1)
                    return Fail(TEXT("L1 from Circuit did not switch to Garage"));
                DispatchKeyDown(H, EKeys::Gamepad_LeftShoulder);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->MenuPage != TourMenu::EPage::Home || H.Car->GetMenuHeaderTabIndex() != 0 ||
                    H.Car->Menu.Focus != int32(TourMenu::EFocus::Start))
                    return Fail(TEXT("L1 from Garage did not return to Home with restored focus"));
                // 4) Left Stick discrete navigation on HOME + zero Track hold-repeat cascade.
                SavedTrackActor = H.Car->GetActiveTrackActor();
                H.Car->MenuSetFocus(TourMenu::EFocus::AICount);
                DispatchAnalog(H, EKeys::Gamepad_LeftY, 0.70f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::RaceMode))
                    return Fail(TEXT("Left Stick Up on Home did not move focus from AICount to RaceMode"));
                DispatchAnalog(H, EKeys::Gamepad_LeftY, 0.0f);
            });
            Check([this](const FMenuHarness& H)
            {
                DispatchAnalog(H, EKeys::Gamepad_LeftY, 0.70f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::Track))
                    return Fail(TEXT("Second Left Stick Up on Home did not move focus from RaceMode to Track"));
                DispatchAnalog(H, EKeys::Gamepad_LeftY, 0.0f);
            });
            Check([this](const FMenuHarness& H)
            {
                DispatchAnalog(H, EKeys::Gamepad_LeftX, 0.70f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (TourMenu::GetTrack(H.Car->Menu).Id != TEXT("spa-francorchamps-gp") ||
                    H.Car->GetActiveTrackActor() != SavedTrackActor)
                    return Fail(TEXT("Left Stick Right on Home Track did not switch metadata to Spa without rebuilding ATourTrack"));
                // Hold stick right & advance clock: must never hold-repeat cascade Track.
                DispatchAnalog(H, EKeys::Gamepad_LeftX, 0.85f);
                H.Car->Menu.Clock += 0.65;
            });
            Check([this](const FMenuHarness& H)
            {
                if (TourMenu::GetTrack(H.Car->Menu).Id != TEXT("spa-francorchamps-gp"))
                    return Fail(TEXT("Held Left Stick on Home Track cascaded Track swap"));
                DispatchAnalog(H, EKeys::Gamepad_LeftX, 0.0f);
            });
            Check([this](const FMenuHarness& H)
            {
                DispatchAnalog(H, EKeys::Gamepad_LeftX, -0.70f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (TourMenu::GetTrack(H.Car->Menu).Id != TEXT("silverstone-2024-gp"))
                    return Fail(TEXT("Left Stick Left on Home Track did not return to Silverstone"));
                DispatchAnalog(H, EKeys::Gamepad_LeftX, 0.0f);
            });
            Check([this](const FMenuHarness& H)
            {
                DispatchAnalog(H, EKeys::Gamepad_LeftY, -0.70f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::RaceMode))
                    return Fail(TEXT("Left Stick Down on Home did not move focus from Track to RaceMode"));
                DispatchAnalog(H, EKeys::Gamepad_LeftY, 0.0f);
            });
            Check([this](const FMenuHarness& H)
            {
                DispatchAnalog(H, EKeys::Gamepad_LeftY, -0.70f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::AICount))
                    return Fail(TEXT("Second Left Stick Down on Home did not move focus from RaceMode to AICount"));
                DispatchAnalog(H, EKeys::Gamepad_LeftY, 0.0f);
            });
            Check([this](const FMenuHarness& H)
            {
                DispatchAnalog(H, EKeys::Gamepad_LeftY, -0.70f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->Menu.Focus != int32(TourMenu::EFocus::TimeOfDay))
                    return Fail(TEXT("Third Left Stick Down on Home did not move focus from AICount to TimeOfDay"));
                DispatchAnalog(H, EKeys::Gamepad_LeftY, 0.0f);
                H.Car->MenuSetFocus(TourMenu::EFocus::Start);
                // Verify Start Drive directly from GARAGE via Gamepad Start button (Item 199)!
                DispatchKeyDown(H, EKeys::Gamepad_RightShoulder);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->MenuPage != TourMenu::EPage::Vehicle)
                    return Fail(TEXT("R1 did not open Garage before direct Start Drive test"));
                DispatchKeyDown(H, EKeys::Gamepad_Special_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsInMenu()) return Fail(TEXT("Enter did not start the drive after returning to the menu"));
                if (H.Car->ActiveTrackId() != TourTrackRegistry::ETourCircuitId::SilverstoneGP)
                    return Fail(TEXT("Restarted drive did not restore Silverstone active track"));
                if (H.Car->Route.Length < 580000. || H.Car->Route.Length > 600000.)
                    return Fail(TEXT("Restarted Silverstone drive route length wrong"));
                if (H.Car->Instruments.GetSplitOne() != FTourTelemetry::SplitOne)
                    return Fail(TEXT("Silverstone sector split was not restored after Spa"));
                if (CountCarBodies(H.World) != 1) return Fail(TEXT("Restarted drive body count is wrong"));
                if (!H.Car->IsGT3() || TourMenu::GetPaint(H.Car->Menu).Id != TEXT("nero-nemesis"))
                    return Fail(TEXT("Race lost the selected GT3 finish"));
                DispatchKeyDown(H, EKeys::M);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsInMenu() || TourMenu::GetPaint(H.Car->Menu).Id != TEXT("nero-nemesis"))
                    return Fail(TEXT("GT3 paint lost on return to showroom"));
                H.Car->MenuSetFocus(TourMenu::EFocus::Start);
                DispatchKeyDown(H, EKeys::Enter);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsInMenu() || !H.Car->IsGT3() || TourMenu::GetPaint(H.Car->Menu).Id != TEXT("nero-nemesis"))
                    return Fail(TEXT("GT3 paint lost on drive restart"));
                // Manual Esc in active drive opens the in-game Pause Menu rather than quitting immediately.
                DispatchKeyDown(H, EKeys::Escape);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsPauseMenuOpen() || IsEngineExitRequested() || !H.World->IsPaused())
                    return Fail(TEXT("Escape in started drive did not open Pause Menu and pause simulation"));
                // Navigate Up (wraps Resume -> Exit Game) and confirm Enter to exercise the clean exit path.
                DispatchKeyDown(H, EKeys::Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetPauseMenuState().SelectedOption() != TourPauseMenu::EOption::ExitGame)
                    return Fail(TEXT("Up in Pause Menu did not wrap focus from Resume to Exit Game"));
                DispatchKeyDown(H, EKeys::Enter);
                bWaitingForExit = true;
            });
        }

        void Fail(const TCHAR* Message)
        {
            if (bFailed) return;
            bFailed = true;
            UE_LOG(LogTemp, Error, TEXT("TOUR VERIFY MenuFlow FAIL: %s"), Message);
            Test->AddError(Message);
            FPlatformMisc::RequestExitWithStatus(false, 1);
        }

        FAutomationTestBase* Test = nullptr;
        TArray<TFunction<void(const FMenuHarness&)>> Steps;
        int32 StepIndex = 0;
        int32 Cooldown = 0;
        int32 ExitFrames = 0;
        bool bReady = false;
        bool bWaitingForExit = false;
        bool bWaitingForHeavyCooldown = false;
        bool bHookCalled = false;
        bool bFailed = false;
        const ATourTrack* SavedTrackActor = nullptr;
        FVector SavedOrbitCamLoc = FVector::ZeroVector;
        int32 SavedAiCount = 0;
        TourSettings::EAIDifficulty SavedDifficulty = TourSettings::EAIDifficulty::Medium;
        float SavedShowroomYaw = 0.f;
        double StartedAt = 0.0;
    };
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMenuFlowTest, "UnrealTour.Menu.Flow",
    EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)
bool FTourMenuFlowTest::RunTest(const FString&)
{
    ADD_LATENT_AUTOMATION_COMMAND(FTourMenuFlowCommand(this));
    return true;
}

namespace
{
    class FTourPauseMenuFlowCommand : public IAutomationLatentCommand
    {
    public:
        explicit FTourPauseMenuFlowCommand(FAutomationTestBase* InTest)
            : Test(InTest), StartedAt(FPlatformTime::Seconds())
        {
            FParse::Value(FCommandLine::Get(), TEXT("TourPauseShotDir="), ShotDir, false);
            BuildSteps();
        }

        virtual bool Update() override
        {
            if (FPlatformTime::Seconds() - StartedAt > 90.0)
            {
                Fail(TEXT("Timed out waiting for Pause Menu flow"));
                return true;
            }
            FMenuHarness H;
            if (!FindMenuHarness(H)) return false;
            if (!bReady)
            {
                if (H.Hud->LastHUDRenderTime <= 0.f || H.World->TimeSeconds < 0.5f) return false;
                if (H.Car->IsInMenu())
                {
                    H.Car->StartDriveFromMenu();
                    return false;
                }
                if (H.Car->Route.Length < 500000.) return false;
                bReady = true;
            }
            if (Cooldown > 0)
            {
                --Cooldown;
                return false;
            }
            if (StepIndex >= Steps.Num())
            {
                TourPauseMenu::SetExitHook(TourPauseMenu::FExitHook());
                UE_LOG(LogTemp, Display, TEXT("TOUR VERIFY PauseMenu PASS"));
                return true;
            }
            Steps[StepIndex++](H);
            if (bFailed)
            {
                TourPauseMenu::SetExitHook(TourPauseMenu::FExitHook());
                return true;
            }
            Cooldown = NextCooldown;
            NextCooldown = 3;
            return false;
        }

    private:
        void RequestShot(const TCHAR* FileName) const
        {
            if (ShotDir.IsEmpty()) return;
            const FString FullDir = FPaths::IsRelative(ShotDir) ? (FPaths::ProjectDir() / ShotDir) : ShotDir;
            IFileManager::Get().MakeDirectory(*FullDir, true);
            const FString Path = FullDir / (FString(FileName) + TEXT(".png"));
            FScreenshotRequest::RequestScreenshot(Path, true, false);
            UE_LOG(LogTemp, Display, TEXT("TOUR PAUSE SHOT %s"), *Path);
        }

        void ClickSlatePoint(const FMenuHarness& H, FVector2D SlatePt)
        {
            const float S = FMath::Min(H.Size.X / 1600.f, H.Size.Y / 900.f);
            const FVector2D Pixel = SlatePt * S + FVector2D((H.Size.X - 1600.f * S) * 0.5f, (H.Size.Y - 900.f * S) * 0.5f);
            DispatchLeftClick(H, Pixel);
        }

        void ClickPauseOption(const FMenuHarness& H, TourPauseMenu::EOption Opt)
        {
            const FTourHudRect R = TourPauseMenu::ComputeRowRectSlate(int32(Opt));
            const FName HitName = TourPauseMenu::OptionHitBoxName(Opt);
            const FHUDHitBox* Box = H.Hud->GetHitBoxWithName(HitName);
            if (!Box) { Fail(TEXT("Expected Pause Menu hitbox missing on click")); return; }
            const float S = FMath::Min(H.Size.X / 1600.f, H.Size.Y / 900.f);
            const FVector2D SlateCenter(R.X + R.W * 0.5f, R.Y + R.H * 0.5f);
            const FVector2D Pixel = SlateCenter * S + FVector2D((H.Size.X - 1600.f * S) * 0.5f, (H.Size.Y - 900.f * S) * 0.5f);
            if (!Box->Contains(Pixel)) { Fail(TEXT("Computed Pause Menu click point falls outside its hitbox")); return; }
            DispatchLeftClick(H, Pixel);
        }

        void BuildSteps()
        {
            using TourPauseMenu::EOption;
            auto Check = [this](TFunction<void(const FMenuHarness&)> Fn)
            {
                Steps.Add(MoveTemp(Fn));
            };

            // 1. Open Pause Menu with ESC in active drive & verify simulation pauses cleanly.
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsInMenu() || H.Car->IsPauseMenuOpen() || H.Car->IsSettingsOpen() || H.World->IsPaused())
                    return Fail(TEXT("Expected unpaused active drive at PauseMenu test start"));
                DispatchKeyDown(H, EKeys::Escape);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsPauseMenuOpen() || H.Car->IsSettingsOpen() || IsEngineExitRequested())
                    return Fail(TEXT("Escape in-game did not open Pause Menu cleanly"));
                if (!H.World->IsPaused() || !H.Car->IsPauseWorldActive())
                    return Fail(TEXT("Pause Menu did not pause world simulation"));
                if (!H.PC->bShowMouseCursor)
                    return Fail(TEXT("Pause Menu did not show mouse cursor"));
                if (H.Car->GetPauseMenuState().SelectedOption() != EOption::Resume)
                    return Fail(TEXT("Pause Menu did not default selection to Resume"));
                for (int32 I = 0; I < TourPauseMenu::OptionCount; ++I)
                {
                    if (!H.Hud->GetHitBoxWithName(TourPauseMenu::OptionHitBoxName(EOption(I))))
                        return Fail(TEXT("Expected Pause Menu option hitbox missing"));
                }
                if (H.Hud->GetHitBoxWithName(TEXT("ExitAutoDrive")) != nullptr)
                    return Fail(TEXT("In-race HUD hitbox leaked while Pause Menu is open"));
                PausedSimTime = H.World->GetTimeSeconds();
                PausedPos = H.Car->GetActorLocation();
                RequestShot(TEXT("pause-menu-resume"));
                NextCooldown = 8;
            });
            // 2. Verify frozen simulation while paused + keyboard navigation across all 5 rows (Down / S / Up / W + wrap).
            Check([this](const FMenuHarness& H)
            {
                if (FMath::Abs(H.World->GetTimeSeconds() - PausedSimTime) > 1.e-4)
                    return Fail(TEXT("World simulation time advanced while Pause Menu was open"));
                if (FVector::Dist(H.Car->GetActorLocation(), PausedPos) > 1.0)
                    return Fail(TEXT("Car moved while Pause Menu was open"));
                DispatchKeyDown(H, EKeys::Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetPauseMenuState().SelectedOption() != EOption::Restart)
                    return Fail(TEXT("Down did not move focus from Resume to Restart Race"));
                DispatchKeyDown(H, EKeys::Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetPauseMenuState().SelectedOption() != EOption::Settings)
                    return Fail(TEXT("Down did not move focus from Restart Race to Settings"));
                DispatchKeyDown(H, EKeys::S);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetPauseMenuState().SelectedOption() != EOption::ReturnToMenu)
                    return Fail(TEXT("S did not move focus to Return to Menu"));
                DispatchKeyDown(H, EKeys::Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetPauseMenuState().SelectedOption() != EOption::ExitGame)
                    return Fail(TEXT("Down did not move focus to Exit Game"));
                RequestShot(TEXT("pause-menu-exit-focus"));
                NextCooldown = 6;
            });
            Check([this](const FMenuHarness& H)
            {
                DispatchKeyDown(H, EKeys::Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetPauseMenuState().SelectedOption() != EOption::Resume)
                    return Fail(TEXT("Down did not wrap from Exit Game to Resume"));
                DispatchKeyDown(H, EKeys::Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetPauseMenuState().SelectedOption() != EOption::ExitGame)
                    return Fail(TEXT("Up did not wrap from Resume to Exit Game"));
                DispatchKeyDown(H, EKeys::W);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetPauseMenuState().SelectedOption() != EOption::ReturnToMenu)
                    return Fail(TEXT("W did not move focus up to Return to Menu"));
                // 3. Gamepad D-Pad & discrete Left Stick Y (>=0.55 trigger, <0.25 re-arm).
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Up);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetPauseMenuState().SelectedOption() != EOption::Settings)
                    return Fail(TEXT("Gamepad D-Pad Up did not move focus to Settings"));
                DispatchAnalog(H, EKeys::Gamepad_LeftY, -0.50f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetPauseMenuState().SelectedOption() != EOption::Settings)
                    return Fail(TEXT("Left Stick below 0.55 threshold moved Pause Menu focus"));
                DispatchAnalog(H, EKeys::Gamepad_LeftY, -0.70f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetPauseMenuState().SelectedOption() != EOption::ReturnToMenu)
                    return Fail(TEXT("Left Stick Down >= 0.55 did not move focus to Return to Menu"));
                // Hold stick down: must NOT repeat.
                DispatchAnalog(H, EKeys::Gamepad_LeftY, -0.85f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetPauseMenuState().SelectedOption() != EOption::ReturnToMenu)
                    return Fail(TEXT("Held Left Stick Down repeated Pause Menu selection"));
                // Dip to -0.30 (>= 0.25): must NOT re-arm.
                DispatchAnalog(H, EKeys::Gamepad_LeftY, -0.30f);
            });
            Check([this](const FMenuHarness& H)
            {
                DispatchAnalog(H, EKeys::Gamepad_LeftY, -0.75f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetPauseMenuState().SelectedOption() != EOption::ReturnToMenu)
                    return Fail(TEXT("Left Stick re-triggered without dipping below 0.25 re-arm"));
                DispatchAnalog(H, EKeys::Gamepad_LeftY, 0.0f);
            });
            Check([this](const FMenuHarness& H)
            {
                DispatchAnalog(H, EKeys::Gamepad_LeftY, 0.70f);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetPauseMenuState().SelectedOption() != EOption::Settings)
                    return Fail(TEXT("Re-armed Left Stick Up did not move focus back to Settings"));
                DispatchAnalog(H, EKeys::Gamepad_LeftY, 0.0f);
                // Gamepad B resumes cleanly.
                DispatchKeyDown(H, EKeys::Gamepad_FaceButton_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsPauseMenuOpen() || H.World->IsPaused() || H.Car->IsPauseWorldActive())
                    return Fail(TEXT("Gamepad B did not close Pause Menu and unpause simulation"));
                if (H.PC->bShowMouseCursor)
                    return Fail(TEXT("Resume left mouse cursor visible in manual drive"));
                NextCooldown = 8;
            });
            // 4. Verify simulation clock resumed, then open via Gamepad Start + Settings round-trip.
            Check([this](const FMenuHarness& H)
            {
                if (H.World->GetTimeSeconds() <= PausedSimTime + 0.02)
                    return Fail(TEXT("Simulation clock did not advance after resuming from Pause Menu"));
                DispatchKeyDown(H, EKeys::Gamepad_Special_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsPauseMenuOpen() || !H.World->IsPaused())
                    return Fail(TEXT("Gamepad Start did not open Pause Menu"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetPauseMenuState().SelectedOption() != EOption::Restart)
                    return Fail(TEXT("D-Pad Down did not select Restart Race"));
                DispatchKeyDown(H, EKeys::Gamepad_DPad_Down);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->GetPauseMenuState().SelectedOption() != EOption::Settings)
                    return Fail(TEXT("Second D-Pad Down did not select Settings"));
                DispatchKeyDown(H, EKeys::Gamepad_FaceButton_Bottom);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsSettingsOpen() || !H.Car->IsPauseMenuOpen() || !H.World->IsPaused())
                    return Fail(TEXT("Selecting Settings from Pause Menu did not open Settings while paused"));
                if (H.Car->SettingsMenu.Category != 0 ||
                    H.Car->SettingsMenu.SelectedId() != TourSettings::ESettingId::Language)
                    return Fail(TEXT("Settings opened from Pause Menu did not land on Row 0 (Language)"));
                bSavedPauseLangWasZh = TourLoc::IsChinese();
                // Hot-swap Language directly from Pause -> Settings -> Row 0 and verify immediate Pause/HUD update.
                DispatchKeyDown(H, EKeys::Right);
            });
            Check([this](const FMenuHarness& H)
            {
                const bool bExpectedZh = !bSavedPauseLangWasZh;
                if (TourLoc::IsChinese() != bExpectedZh)
                    return Fail(TEXT("Changing Language inside Settings-from-Pause did not hot-swap TourLoc immediately"));
                const FString ExpectedResume = bExpectedZh ? FString(TEXT("\u7EE7\u7EED\u6E38\u620F")) : FString(TEXT("RESUME"));
                if (FString(TourPauseMenu::OptionLabel(EOption::Resume)) != ExpectedResume ||
                    FString(TourHudLayout::RecoverToTrackActionLabel()) != FString(TEXT("RECOVER TO TRACK")))
                    return Fail(TEXT("Hot-swapping Language from Pause -> Settings did not immediately update Pause Menu & HUD strings"));
                // Restore original language before closing Settings so test does not alter launch language.
                DispatchKeyDown(H, EKeys::Left);
            });
            Check([this](const FMenuHarness& H)
            {
                if (TourLoc::IsChinese() != bSavedPauseLangWasZh)
                    return Fail(TEXT("Restoring Language inside Settings-from-Pause failed"));
                DispatchKeyDown(H, EKeys::Escape);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsSettingsOpen() || !H.Car->IsPauseMenuOpen() || !H.World->IsPaused() || IsEngineExitRequested())
                    return Fail(TEXT("Escape inside Settings-from-Pause did not return cleanly to Pause Menu"));
                DispatchKeyDown(H, EKeys::Escape);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsPauseMenuOpen() || H.World->IsPaused())
                    return Fail(TEXT("Escape in Pause Menu did not resume Drive"));
                // 5. Preserve direct F1-to-Settings compatibility.
                DispatchKeyDown(H, EKeys::F1);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsSettingsOpen() || H.Car->IsPauseMenuOpen())
                    return Fail(TEXT("Direct F1 did not open Settings without Pause Menu"));
                DispatchKeyDown(H, EKeys::Escape);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsSettingsOpen() || H.Car->IsPauseMenuOpen() || H.World->IsPaused())
                    return Fail(TEXT("Escape from direct F1 Settings did not return cleanly to Drive"));
                // 6. Mouse click verification across all 4 Pause Menu options (with Exit intercepted safely).
                DispatchKeyDown(H, EKeys::Escape);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsPauseMenuOpen()) return Fail(TEXT("Escape failed to reopen Pause Menu for mouse test"));
                // Clicking outside card must not close or leak click-through.
                ClickSlatePoint(H, FVector2D(40.f, 40.f));
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsPauseMenuOpen() || H.Car->IsSettingsOpen())
                    return Fail(TEXT("Click outside Pause Menu card unexpectedly changed state"));
                ClickPauseOption(H, EOption::Settings);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsSettingsOpen() || !H.Car->IsPauseMenuOpen())
                    return Fail(TEXT("Mouse click on Settings row did not open Settings"));
                DispatchKeyDown(H, EKeys::Gamepad_FaceButton_Right);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsSettingsOpen() || !H.Car->IsPauseMenuOpen())
                    return Fail(TEXT("B from Settings did not return to Pause Menu"));
                ClickPauseOption(H, EOption::Resume);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsPauseMenuOpen() || H.World->IsPaused() || H.PC->bShowMouseCursor)
                    return Fail(TEXT("Mouse click on Resume did not cleanly resume Drive"));
                // 6b. Verify Pause Menu -> RESTART RACE (mouse click) cleanly resets position, velocity, and lap.
                const FVector Fwd = H.Car->GetActorForwardVector();
                H.Car->SetActorLocation(H.Car->GetActorLocation() + Fwd * 2400.0, false, nullptr, ETeleportType::TeleportPhysics);
                H.Car->Lap.Elapsed = 14.5;
                DispatchKeyDown(H, EKeys::Escape);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsPauseMenuOpen()) return Fail(TEXT("Escape failed to reopen Pause Menu for Restart click"));
                // Wave 1/2 inline two-step Restart confirmation: first click arms confirmation without closing Pause Menu.
                ClickPauseOption(H, EOption::Restart);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsPauseMenuOpen() || !H.Car->GetPauseMenuState().bRestartConfirmPending)
                    return Fail(TEXT("First click on Restart Race did not arm inline confirmation inside Pause Menu"));
                // Pressing ESC while confirmation is armed cancels confirmation without closing Pause Menu.
                DispatchKeyDown(H, EKeys::Escape);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsPauseMenuOpen() || H.Car->GetPauseMenuState().bRestartConfirmPending)
                    return Fail(TEXT("ESC during Restart confirmation did not cancel confirmation while keeping Pause Menu open"));
                // Re-arm and click a second time to confirm Restart Race.
                ClickPauseOption(H, EOption::Restart);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsPauseMenuOpen() || !H.Car->GetPauseMenuState().bRestartConfirmPending)
                    return Fail(TEXT("Second Restart arm click failed to enter confirmation state"));
                ClickPauseOption(H, EOption::Restart);
                NextCooldown = 8;
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsPauseMenuOpen() || H.World->IsPaused() || H.PC->bShowMouseCursor)
                    return Fail(TEXT("Mouse click on Restart Race did not cleanly unpause and hide cursor"));
                if (H.Car->Speed > 1.5 || H.Car->Lap.Elapsed > 2.0)
                    return Fail(TEXT("Restart Race did not reset car velocity and lap clock cleanly"));
                const double DistFromStart = FVector::Dist2D(H.Car->GetActorLocation(), PausedPos);
                if (DistFromStart > 250.0)
                    return Fail(TEXT("Restart Race did not return car back to the start grid"));
                DispatchKeyDown(H, EKeys::Escape);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsPauseMenuOpen()) return Fail(TEXT("Escape failed to reopen Pause Menu for Exit/Menu clicks"));
                bExitHookTriggered = false;
                TourPauseMenu::SetExitHook([this](ATourDriver&)
                {
                    bExitHookTriggered = true;
                    return true;
                });
                ClickPauseOption(H, EOption::ExitGame);
            });
            Check([this](const FMenuHarness& H)
            {
                TourPauseMenu::SetExitHook(TourPauseMenu::FExitHook());
                if (!bExitHookTriggered || IsEngineExitRequested())
                    return Fail(TEXT("Mouse click on Exit Game did not invoke exit path cleanly"));
                ClickPauseOption(H, EOption::ReturnToMenu);
            });
            // 7. Verify Return to Menu state, Main Menu ESC Quit Guard (Item 160), and clean race re-entry.
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsInMenu() || H.Car->MenuPage != TourMenu::EPage::Home)
                    return Fail(TEXT("Return to Menu did not enter Main Menu HOME"));
                if (H.Car->IsPauseMenuOpen() || H.Car->IsPauseWorldActive() || H.World->IsPaused())
                    return Fail(TEXT("Return to Menu left pause flag or world pause stuck"));
                if (!H.PC->bShowMouseCursor || !H.Car->MenuStage || !H.Car->MenuStage->IsInitialized())
                    return Fail(TEXT("Return to Menu did not restore menu cursor or MenuStage"));
                // Item 160 Main Menu ESC Quit Confirmation Guard remains 100% intact.
                H.Car->MenuSetFocus(TourMenu::EFocus::Start);
                DispatchKeyDown(H, EKeys::Escape);
            });
            Check([this](const FMenuHarness& H)
            {
                if (!H.Car->IsInMenu() || IsEngineExitRequested() ||
                    !H.Car->bMenuQuitConfirm || H.Car->Menu.Focus != int32(TourMenu::EFocus::Quit))
                    return Fail(TEXT("Main Menu ESC quit confirmation guard (Item 160) broken"));
                DispatchKeyDown(H, EKeys::Escape);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->bMenuQuitConfirm || H.Car->Menu.Focus != int32(TourMenu::EFocus::Start))
                    return Fail(TEXT("Second ESC on Main Menu did not cancel quit confirm"));
                // Clean re-entry into another drive session.
                DispatchKeyDown(H, EKeys::Enter);
            });
            Check([this](const FMenuHarness& H)
            {
                if (H.Car->IsInMenu() || H.Car->IsPauseMenuOpen() || H.World->IsPaused())
                    return Fail(TEXT("Clean re-entry into drive after Return to Menu failed"));
                if (CountCarBodies(H.World) != 1 || H.Car->Route.Length < 580000.)
                    return Fail(TEXT("Re-entered drive body or route invalid"));
            });
        }

        void Fail(const TCHAR* Message)
        {
            if (bFailed) return;
            bFailed = true;
            TourPauseMenu::SetExitHook(TourPauseMenu::FExitHook());
            UE_LOG(LogTemp, Error, TEXT("TOUR VERIFY PauseMenu FAIL: %s"), Message);
            Test->AddError(Message);
            FPlatformMisc::RequestExitWithStatus(false, 1);
        }

        FAutomationTestBase* Test = nullptr;
        TArray<TFunction<void(const FMenuHarness&)>> Steps;
        int32 StepIndex = 0;
        int32 Cooldown = 0;
        int32 NextCooldown = 3;
        bool bReady = false;
        bool bFailed = false;
        bool bExitHookTriggered = false;
        bool bSavedPauseLangWasZh = false;
        double PausedSimTime = 0.0;
        FVector PausedPos = FVector::ZeroVector;
        double StartedAt = 0.0;
        FString ShotDir;
    };
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPauseMenuFlowTest, "UnrealTour.Menu.PauseMenu",
    EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)
bool FTourPauseMenuFlowTest::RunTest(const FString&)
{
    ADD_LATENT_AUTOMATION_COMMAND(FTourPauseMenuFlowCommand(this));
    return true;
}

namespace
{
    class FTourMenuClickAndRepaintProofCommand : public IAutomationLatentCommand
    {
    public:
        explicit FTourMenuClickAndRepaintProofCommand(FAutomationTestBase* InTest)
            : Test(InTest)
            , StartedAt(FPlatformTime::Seconds())
            , ShotDir(FPaths::ProjectSavedDir() / TEXT("ClickProof"))
        {
            FString CliDir;
            if (FParse::Value(FCommandLine::Get(), TEXT("TourClickProofDir="), CliDir, false) && !CliDir.IsEmpty())
            {
                ShotDir = FPaths::IsRelative(CliDir) ? (FPaths::ProjectDir() / CliDir) : CliDir;
            }
        }

        virtual bool Update() override
        {
            if (FPlatformTime::Seconds() - StartedAt > 120.0)
            {
                return Fail(TEXT("Timed out waiting for ClickAndRepaintProof"));
            }
            FMenuHarness H;
            if (!FindMenuHarness(H)) return false;

            if (WaitFrames > 0)
            {
                --WaitFrames;
                return false;
            }

            switch (Stage)
            {
            case 0:
            {
                if (!H.Car->IsInMenu() || H.Hud->LastHUDRenderTime <= 0.f || H.World->TimeSeconds < 0.4f) return false;
                if (!H.Car->MenuStage || !H.Car->MenuStage->IsInitialized()) return false;
                InitialTrack = H.Car->Menu.Track;
                RequestShot(TEXT("01_home"));
                WaitFrames = 8;
                Stage = 1;
                return false;
            }
            case 1:
            {
                if (!ClickHitBox(H, FVector2D(1538.f, 140.f), TEXT("MenuTrackNext"))) return true;
                WaitFrames = 10;
                Stage = 2;
                return false;
            }
            case 2:
            {
                if (H.Car->IsMenuHeavySwitchCoolingDown()) return false;
                if (H.Car->Menu.Track == InitialTrack)
                {
                    return Fail(TEXT("Clicking MenuTrackNext did not change Menu.Track"));
                }
                RequestShot(TEXT("02_home_track_changed"));
                WaitFrames = 8;
                Stage = 3;
                return false;
            }
            case 3:
            {
                if (!ClickHitBox(H, FVector2D(54.f, 291.f), TEXT("OpenTrack"))) return true;
                WaitFrames = 10;
                Stage = 4;
                return false;
            }
            case 4:
            {
                if (H.Car->IsMenuHeavySwitchCoolingDown()) return false;
                if (H.Car->MenuPage != TourMenu::EPage::Track)
                {
                    return Fail(TEXT("Clicking OpenTrack did not switch to Circuit page"));
                }
                RequestShot(TEXT("03_track_select"));
                WaitFrames = 8;
                Stage = 5;
                return false;
            }
            case 5:
            {
                if (!ClickHitBox(H, FVector2D(54.f, 464.f), TEXT("MenuSettings"))) return true;
                WaitFrames = 10;
                Stage = 6;
                return false;
            }
            case 6:
            {
                if (!H.Car->IsSettingsOpen())
                {
                    return Fail(TEXT("Clicking MenuSettings did not open Settings"));
                }
                RequestShot(TEXT("04_settings"));
                WaitFrames = 8;
                Stage = 7;
                return false;
            }
            case 7:
            {
                // Click the Left Rail HOME tab (X=54, Y=127 in 1600x900 safe frame) from inside Settings.
                const float S = FMath::Min(H.Size.X / 1600.f, H.Size.Y / 900.f);
                const FVector2D Offset((H.Size.X - 1600.f * S) * 0.5f, (H.Size.Y - 900.f * S) * 0.5f);
                DispatchLeftClick(H, Offset + FVector2D(54.f, 127.f) * S);
                WaitFrames = 10;
                Stage = 8;
                return false;
            }
            case 8:
            {
                if (H.Car->IsSettingsOpen() || H.Car->MenuPage != TourMenu::EPage::Home)
                {
                    return Fail(TEXT("Clicking Left Rail HOME tab from Settings did not return to Home Menu"));
                }
                const auto& StartR = TourMenuSafeFrame::HomeStartCta;
                if (!ClickHitBox(H, FVector2D(StartR.X + StartR.W * 0.5f, StartR.Y + StartR.H * 0.5f), TEXT("MenuStart"))) return true;
                WaitFrames = 6;
                Stage = 9;
                return false;
            }
            case 9:
            {
                if (H.Car->IsInMenu() || H.Car->Route.Length < 100000.0)
                {
                    return false;
                }
                WaitFrames = 12;
                Stage = 10;
                return false;
            }
            case 10:
            {
                if (H.Car->IsInMenu() || H.Car->IsSettingsOpen() || H.Car->IsPauseMenuOpen())
                {
                    return Fail(TEXT("Entering Race did not clear menu/settings state"));
                }
                RequestShot(TEXT("05_in_race"));
                WaitFrames = 10;
                Stage = 11;
                return false;
            }
            case 11:
            default:
                UE_LOG(LogTemp, Display, TEXT("TOUR VERIFY ClickAndRepaintProof PASS dir=%s"), *ShotDir);
                return true;
            }
        }

    private:
        bool ClickHitBox(const FMenuHarness& H, FVector2D ReferencePoint, const TCHAR* Name)
        {
            const float S = FMath::Min(H.Size.X / 1600.f, H.Size.Y / 900.f);
            const FVector2D Pixel = ReferencePoint * S + FVector2D((H.Size.X - 1600.f * S) * 0.5f, (H.Size.Y - 900.f * S) * 0.5f);
            const FHUDHitBox* Box = H.Hud->GetHitBoxWithName(FName(Name));
            if (!Box)
            {
                Fail(*FString::Printf(TEXT("Missing hitbox %s"), Name));
                return false;
            }
            if (!Box->Contains(Pixel))
            {
                Fail(*FString::Printf(TEXT("Computed click point falls outside hitbox %s"), Name));
                return false;
            }
            DispatchLeftClick(H, Pixel);
            return true;
        }

        void RequestShot(const TCHAR* Name)
        {
            IFileManager::Get().MakeDirectory(*ShotDir, true);
            const FString Path = ShotDir / (FString(Name) + TEXT(".png"));
            FScreenshotRequest::RequestScreenshot(Path, true, false);
            UE_LOG(LogTemp, Display, TEXT("TOUR CLICK PROOF SHOT %s"), *Path);
        }

        bool Fail(const TCHAR* Message)
        {
            UE_LOG(LogTemp, Error, TEXT("TOUR VERIFY ClickAndRepaintProof FAIL: %s"), Message);
            Test->AddError(Message);
            FPlatformMisc::RequestExitWithStatus(false, 1);
            return true;
        }

        FAutomationTestBase* Test = nullptr;
        double StartedAt = 0.0;
        FString ShotDir;
        int32 Stage = 0;
        int32 WaitFrames = 0;
        int32 InitialTrack = 0;
    };
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMenuClickAndRepaintProofTest, "UnrealTour.Menu.ClickAndRepaintProof",
    EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)
bool FTourMenuClickAndRepaintProofTest::RunTest(const FString&)
{
    ADD_LATENT_AUTOMATION_COMMAND(FTourMenuClickAndRepaintProofCommand(this));
    return true;
}

#endif
