#include "TourMode.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/HUDHitBox.h"
#include "GameFramework/PlayerController.h"
#include "Input/Events.h"
#include "Misc/AutomationTest.h"
#include "Slate/SceneViewport.h"

namespace
{
    struct FGameHarness
    {
        UWorld* World=nullptr;
        APlayerController* PC=nullptr;
        ATourDriver* Car=nullptr;
        ATourDisplay* Hud=nullptr;
        FSceneViewport* Viewport=nullptr;
        FGeometry Geometry;
        FIntPoint Size=FIntPoint::ZeroValue;
    };

    bool FindGameHarness(FGameHarness& Out)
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
        UGameViewportClient* Client=Out.World->GetGameViewport();
        Out.Viewport=Client ? Client->GetGameViewport() : nullptr;
        if (!Out.Car || !Out.Hud || !Out.Viewport) return false;
        Out.Size=Out.Viewport->GetSizeXY();
        Out.Geometry=Out.Viewport->GetCachedGeometry();
        return Out.Size.X>0 && Out.Size.Y>0 && Out.Geometry.GetLocalSize().X>0.f && Out.Geometry.GetLocalSize().Y>0.f;
    }

    FVector2D ViewportPixelToScreen(const FGameHarness& H, FVector2D Pixel)
    {
        const FVector2D Normalized(Pixel.X/double(H.Size.X), Pixel.Y/double(H.Size.Y));
        return H.Geometry.LocalToAbsolute(Normalized*FVector2D(H.Geometry.GetLocalSize()));
    }

    void DispatchViewportKeyTap(const FGameHarness& H, FKey Key)
    {
        const FKeyEvent Event(Key, FModifierKeysState(), 0, false, 0, 0);
        H.Viewport->OnKeyDown(H.Geometry, Event);
        H.Viewport->OnKeyUp(H.Geometry, Event);
    }

    void DispatchViewportLeftClick(const FGameHarness& H, FVector2D Pixel)
    {
        const FVector2D ScreenPos=ViewportPixelToScreen(H, Pixel);
        TSet<FKey> Pressed;
        Pressed.Add(EKeys::LeftMouseButton);
        const FPointerEvent Event(0, ScreenPos, ScreenPos, Pressed, EKeys::LeftMouseButton, 0.f, FModifierKeysState());
        H.Viewport->OnMouseButtonDown(H.Geometry, Event);
    }

    enum class EVerifyMode : uint8
    {
        ExitEsc,
        ExitButton,
        ManualStartup
    };

    class FVerifyAutoDriveCommand : public IAutomationLatentCommand
    {
    public:
        FVerifyAutoDriveCommand(FAutomationTestBase* InTest, EVerifyMode InMode)
            : Test(InTest), Mode(InMode), StartedAt(FPlatformTime::Seconds())
        {
        }

        virtual bool Update() override
        {
            if (FPlatformTime::Seconds()-StartedAt > 25.0)
            {
                return Fail(TEXT("Timed out waiting for offscreen game harness or exit request"));
            }

            if (bSentInput)
            {
                if (IsEngineExitRequested())
                {
                    UE_LOG(LogTemp,Display,TEXT("TOUR VERIFY %s PASS"),ModeName());
                    return true;
                }
                if (PauseExitStage == 1)
                {
                    FGameHarness H;
                    if (FindGameHarness(H) && H.Car->IsPauseMenuOpen())
                    {
                        DispatchViewportKeyTap(H, EKeys::Up);
                        PauseExitStage = 2;
                        FramesAfterInput = 0;
                        return false;
                    }
                }
                else if (PauseExitStage == 2)
                {
                    FGameHarness H;
                    if (FindGameHarness(H) && H.Car->GetPauseMenuState().SelectedOption() == TourPauseMenu::EOption::ExitGame)
                    {
                        DispatchViewportKeyTap(H, EKeys::Enter);
                        PauseExitStage = 3;
                        FramesAfterInput = 0;
                        return false;
                    }
                }
                if (++FramesAfterInput > 60)
                {
                    return Fail(TEXT("Input was dispatched through SceneViewport but engine exit was not requested"));
                }
                return false;
            }

            FGameHarness H;
            if (!FindGameHarness(H)) return false;

            if (Mode==EVerifyMode::ManualStartup)
            {
                if (H.World->TimeSeconds < 0.25 || H.Hud->LastHUDRenderTime <= 0.f) return false;
                if (H.Car->bAutoDrive) return Fail(TEXT("Normal startup unexpectedly enabled AutoDrive"));
                if (!FMath::IsNearlyZero(H.Car->ThrottleInput) || !FMath::IsNearlyZero(H.Car->BrakeInput) || !FMath::IsNearlyZero(H.Car->SteeringInput))
                    return Fail(TEXT("Normal startup produced non-zero control inputs without user input"));
                if (H.Car->Speed >= 1.0) return Fail(TEXT("Car moved during normal startup without user input"));
                if (H.PC->bShowMouseCursor || H.PC->bEnableClickEvents)
                    return Fail(TEXT("Normal startup unexpectedly enabled AI mouse cursor or click events"));
                if (H.Hud->GetHitBoxWithName(TEXT("ExitAutoDrive")) != nullptr)
                    return Fail(TEXT("Normal startup registered the AI ExitAutoDrive HUD hitbox"));

                H.Car->ExitAutoDrive(TEXT("manual_guard"));
                if (IsEngineExitRequested())
                    return Fail(TEXT("ExitAutoDrive guard failed to block exit in manual mode"));

                DispatchViewportKeyTap(H, EKeys::Escape);
                PauseExitStage = 1;
                bSentInput=true;
                return false;
            }

            if (!H.Car->bAutoDrive)
            {
                if (H.World->TimeSeconds > 1.0)
                    return Fail(TEXT("Expected -TourAI to enable AutoDrive in standalone game mode"));
                return false;
            }

            const FHUDHitBox* ExitBox=H.Hud->GetHitBoxWithName(TEXT("ExitAutoDrive"));
            if (!ExitBox || H.Car->Speed <= 1.0 || !H.PC->bShowMouseCursor || !H.PC->bEnableClickEvents)
            {
                return false;
            }

            if (Mode==EVerifyMode::ExitEsc)
            {
                DispatchViewportKeyTap(H, EKeys::Escape);
                PauseExitStage = 1;
                bSentInput=true;
                return false;
            }

            const float S=FMath::Min(H.Size.X/1600.f, H.Size.Y/900.f);
            const FVector2D Offset((H.Size.X-1600.f*S)*0.5f, (H.Size.Y-900.f*S)*0.5f);
            const FTourHudRect Footer=TourHudLayout::ComputeLeftFooterRect(
                H.Car->Settings.bHud, H.Car->IsMultiCarSession(), H.Car->GetStandings().Num(),
                true, false, false, false);
            const FVector2D ButtonCenter=Offset+FVector2D((Footer.X+Footer.W*0.5f)*S, (Footer.Y+Footer.H*0.5f)*S);
            const FVector2D OutsidePoint(H.Size.X*0.5, H.Size.Y*0.5);
            if (!ExitBox->Contains(ButtonCenter))
                return Fail(TEXT("ExitAutoDrive hitbox does not cover expected drawn button center"));
            if (ExitBox->Contains(OutsidePoint))
                return Fail(TEXT("ExitAutoDrive hitbox unexpectedly covers viewport center"));

            DispatchViewportLeftClick(H, OutsidePoint);
            if (IsEngineExitRequested())
                return Fail(TEXT("Clicking outside the EXIT button unexpectedly requested exit"));

            DispatchViewportLeftClick(H, ButtonCenter);
            bSentInput=true;
            if (IsEngineExitRequested())
            {
                UE_LOG(LogTemp,Display,TEXT("TOUR VERIFY %s PASS"),ModeName());
                return true;
            }
            return false;
        }

    private:
        const TCHAR* ModeName() const
        {
            switch (Mode)
            {
                case EVerifyMode::ExitEsc: return TEXT("ExitEsc");
                case EVerifyMode::ExitButton: return TEXT("ExitButton");
                case EVerifyMode::ManualStartup: return TEXT("ManualStartup");
            }
            return TEXT("Unknown");
        }

        bool Fail(const TCHAR* Message)
        {
            UE_LOG(LogTemp,Error,TEXT("TOUR VERIFY %s FAIL: %s"),ModeName(),Message);
            Test->AddError(Message);
            FPlatformMisc::RequestExitWithStatus(false, 1);
            return true;
        }

        FAutomationTestBase* Test=nullptr;
        EVerifyMode Mode=EVerifyMode::ExitEsc;
        double StartedAt=0.0;
        bool bSentInput=false;
        int32 PauseExitStage=0;
        int32 FramesAfterInput=0;
    };
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAutoDriveExitEscTest, "UnrealTour.AutoDrive.ExitEsc",
    EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)
bool FTourAutoDriveExitEscTest::RunTest(const FString&)
{
    ADD_LATENT_AUTOMATION_COMMAND(FVerifyAutoDriveCommand(this, EVerifyMode::ExitEsc));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAutoDriveExitButtonTest, "UnrealTour.AutoDrive.ExitButton",
    EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)
bool FTourAutoDriveExitButtonTest::RunTest(const FString&)
{
    ADD_LATENT_AUTOMATION_COMMAND(FVerifyAutoDriveCommand(this, EVerifyMode::ExitButton));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAutoDriveManualStartupTest, "UnrealTour.AutoDrive.ManualStartup",
    EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)
bool FTourAutoDriveManualStartupTest::RunTest(const FString&)
{
    ADD_LATENT_AUTOMATION_COMMAND(FVerifyAutoDriveCommand(this, EVerifyMode::ManualStartup));
    return true;
}
#endif
