#include "TourMenuUI.h"
#include "TourMenuModel.h"
#include "../TourDisplay.h"
#include "../TourMode.h"
#include "../HUD/TourSlateAIGrid.h"
#include "GameFramework/PlayerController.h"

namespace
{
    const FName HitStart(TEXT("MenuStart"));
    const FName HitSettings(TEXT("MenuSettings"));
    const FName HitQuit(TEXT("MenuQuit"));
    const FName HitVehiclePrev(TEXT("MenuVehiclePrev"));
    const FName HitVehicleNext(TEXT("MenuVehicleNext"));
    const FName HitTrackPrev(TEXT("MenuTrackPrev"));
    const FName HitTrackNext(TEXT("MenuTrackNext"));
    const FName HitVariationPrev(TEXT("MenuVariationPrev"));
    const FName HitVariationNext(TEXT("MenuVariationNext"));
    const FName HitTimeOfDayPrev(TEXT("MenuTimeOfDayPrev"));
    const FName HitTimeOfDayNext(TEXT("MenuTimeOfDayNext"));
    const FName HitWeatherPrev(TEXT("MenuWeatherPrev"));
    const FName HitWeatherNext(TEXT("MenuWeatherNext"));
    const FName HitTireCompoundPrev(TEXT("MenuTireCompoundPrev"));
    const FName HitTireCompoundNext(TEXT("MenuTireCompoundNext"));

    TFunction<bool(ATourDriver&)>& SettingsHookStorage()
    {
        static TFunction<bool(ATourDriver&)> Hook;
        return Hook;
    }
}

namespace TourMenu
{
    void SetSettingsHook(FSettingsHook Hook)
    {
        SettingsHookStorage() = MoveTemp(Hook);
    }

    bool OpenSettings(ATourDriver& Owner)
    {
        if (TFunction<bool(ATourDriver&)>& Hook = SettingsHookStorage())
        {
            if (Hook(Owner)) return true;
        }
        if (!Owner.MenuSettingsCommand.IsEmpty())
        {
            if (APlayerController* PC = Cast<APlayerController>(Owner.GetController()))
            {
                PC->ConsoleCommand(Owner.MenuSettingsCommand);
                return true;
            }
        }
        Owner.OpenSettings();
        return Owner.IsSettingsOpen();
    }
}

bool ATourDisplay::HandleMenuHitBox(FName BoxName)
{
    ATourDriver* Car = Cast<ATourDriver>(GetOwningPawn());
    if (!Car || !Car->IsInMenu()) return false;
    if (Car->bMenuOverlay) return false;
    auto Select = [&](TourMenu::EFocus Focus, int32 Delta)
    {
        Car->MenuSetFocus(Focus);
        Car->MenuAdjust(Delta);
    };
    using namespace TourMenu;
    if (Car->bMenuQuitConfirm)
    {
        if (BoxName == TEXT("QuitConfirmCancel")) { Car->HandleQuitConfirmChoice(false); return true; }
        if (BoxName == TEXT("QuitConfirmQuit")) { Car->HandleQuitConfirmChoice(true); return true; }
        return false;
    }
    // Left Slim Vertical Rail navigation works from ALL menu pages (including AI Lineup!).
    if (BoxName == TEXT("Home")) { Car->SwitchMenuHeaderTab(0); return true; }
    if (BoxName == TEXT("OpenVehicle")) { Car->SwitchMenuHeaderTab(1); return true; }
    if (BoxName == TEXT("OpenTrack")) { Car->SwitchMenuHeaderTab(2); return true; }
    if (BoxName == TourAIGrid::TriggerHitBoxName() || BoxName == TEXT("HomeAILineupRow"))
    {
        Car->SwitchMenuHeaderTab(3);
        return true;
    }
    if (BoxName == HitSettings) { Car->SwitchMenuHeaderTab(4); return true; }
    if (BoxName == HitQuit || BoxName == TEXT("MenuQuitFooter"))
    {
        if (Car->IsAILineupOpen()) Car->CloseAILineupOverlay();
        if (Car->MenuPage != EPage::Home) Car->FinishMenuPage(true);
        Car->OpenMenuQuitConfirm(false);
        return true;
    }

    if (Car->IsAILineupOpen())
    {
        return TourAIGrid::HandleHitBox(*Car, BoxName);
    }

    const FString Action = BoxName.ToString();
    if (Action.StartsWith(TEXT("RaceMode")))
    {
        Car->MenuSetFocus(EFocus::RaceMode);
        Car->MenuSetRaceMode(ERaceMode(FCString::Atoi(*Action.Mid(8))));
        return true;
    }
    if (Action.StartsWith(TEXT("VehicleCard")))
    {
        Select(EFocus::Vehicle, FCString::Atoi(*Action.Mid(11)) - Car->Menu.Vehicle);
        Car->MenuSetFocus(EFocus::Vehicle);
        return true;
    }
    if (Action.StartsWith(TEXT("TrackTab")))
    {
        const int32 TargetTrack = FCString::Atoi(*Action.Mid(8));
        const int32 Delta = TargetTrack - Car->Menu.Track;
        if (Delta != 0)
        {
            Select(EFocus::Track, Delta);
        }
        Car->MenuSetFocus(EFocus::Track);
        return true;
    }
    if (BoxName == TEXT("ModePrev")) { Car->MenuSetFocus(EFocus::RaceMode); Car->MenuMoveRaceMode(-1); return true; }
    if (BoxName == TEXT("ModeNext") || BoxName == TEXT("Mode")) { Car->MenuSetFocus(EFocus::RaceMode); Car->MenuMoveRaceMode(1); return true; }
    if (BoxName == TEXT("LessLaps")) { Car->MenuSetFocus(EFocus::LapCount); Car->MenuStepLapCount(-1); return true; }
    if (BoxName == TEXT("MoreLaps")) { Car->MenuSetFocus(EFocus::LapCount); Car->MenuStepLapCount(1); return true; }
    if (BoxName == TEXT("LessAI")) { Car->MenuSetFocus(EFocus::AICount); Car->MenuMoveAICount(-1); return true; }
    if (BoxName == TEXT("MoreAI")) { Car->MenuSetFocus(EFocus::AICount); Car->MenuMoveAICount(1); return true; }
    if (BoxName == TEXT("DiffPrev")) { Car->MenuSetFocus(EFocus::Difficulty); Car->CycleMenuDifficulty(-1); return true; }
    if (BoxName == TEXT("DiffNext") || BoxName == TEXT("Difficulty")) { Car->MenuSetFocus(EFocus::Difficulty); Car->CycleMenuDifficulty(1); return true; }
    if (BoxName == TEXT("GarageCard"))
    {
        Car->MenuSetFocus(EFocus::Vehicle);
        Car->SwitchMenuHeaderTab(1);
        return true;
    }
    if (BoxName == TEXT("TrackCard"))
    {
        Car->MenuSetFocus(EFocus::Track);
        Car->SwitchMenuHeaderTab(2);
        return true;
    }
    if (BoxName == TEXT("CycleLayout")) { Select(EFocus::Variation, 1); return true; }
    if (BoxName == TEXT("Details") || BoxName == TEXT("DetailsClose")) { Car->bMenuDetails = !Car->bMenuDetails; return true; }
    if (BoxName == TEXT("Confirm")) { Car->FinishMenuPage(true); return true; }
    if (BoxName == TEXT("PageBack")) { Car->FinishMenuPage(false); return true; }
    if (Car->MenuPage == EPage::Track)
    {
        if (BoxName == TEXT("CycleView"))
        {
            Car->MenuSetFocus(EFocus::MapView);
            Car->MenuSetMapView(EMapView(WrapIndex(int32(Car->Menu.MapView) + 1, int32(EMapView::Count))));
            return true;
        }
        if (Action.StartsWith(TEXT("View")))
        {
            const FString Suffix = Action.Mid(4);
            if (!Suffix.IsEmpty() && Suffix.IsNumeric())
            {
                Car->MenuSetFocus(EFocus::MapView);
                Car->MenuSetMapView(EMapView(FCString::Atoi(*Suffix)));
                return true;
            }
        }
    }
    if (BoxName == HitStart)
    {
        Car->MenuSetFocus(TourMenu::EFocus::Start);
        Car->MenuActivate();
        return true;
    }
    if (BoxName == HitVehiclePrev) { Select(TourMenu::EFocus::Vehicle, -1); return true; }
    if (BoxName == HitVehicleNext) { Select(TourMenu::EFocus::Vehicle, 1); return true; }
    if (BoxName == HitTrackPrev) { Select(TourMenu::EFocus::Track, -1); return true; }
    if (BoxName == HitTrackNext) { Select(TourMenu::EFocus::Track, 1); return true; }
    if (BoxName == HitVariationPrev) { Select(TourMenu::EFocus::Variation, -1); return true; }
    if (BoxName == HitVariationNext) { Select(TourMenu::EFocus::Variation, 1); return true; }
    if (BoxName == HitTimeOfDayPrev) { Car->MenuSetFocus(TourMenu::EFocus::TimeOfDay); Car->MenuMoveTimeOfDay(-1); return true; }
    if (BoxName == HitTimeOfDayNext) { Car->MenuSetFocus(TourMenu::EFocus::TimeOfDay); Car->MenuMoveTimeOfDay(1); return true; }
    if (BoxName == HitWeatherPrev) { Car->MenuSetFocus(TourMenu::EFocus::Weather); Car->MenuMoveWeather(-1); return true; }
    if (BoxName == HitWeatherNext) { Car->MenuSetFocus(TourMenu::EFocus::Weather); Car->MenuMoveWeather(1); return true; }
    if (BoxName == HitTireCompoundPrev) { Select(TourMenu::EFocus::TireCompound, -1); return true; }
    if (BoxName == HitTireCompoundNext) { Select(TourMenu::EFocus::TireCompound, 1); return true; }
    const FString Name = BoxName.ToString();
    if (Name.StartsWith(TEXT("MenuPaint")))
    {
        const int32 Index = FCString::Atoi(*Name.Mid(9));
        Car->MenuSetFocus(TourMenu::EFocus::Paint);
        Car->MenuSelectPaint(Index);
        return true;
    }
    return false;
}
