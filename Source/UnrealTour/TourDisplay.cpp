#include "TourDisplay.h"

#include "TourMode.h"
#include "HUD/TourSlateRaceResults.h"
#include "Engine/Engine.h"
#include "GameFramework/HUDHitBox.h"
#include "GameFramework/PlayerController.h"

namespace
{
    const FName ExitButton(TEXT("ExitAutoDrive"));

}

void ATourDisplay::NotifyHitBoxClick(FName BoxName)
{
    Super::NotifyHitBoxClick(BoxName);
    if (HandleMenuHitBox(BoxName)) return;
    if (auto* Car=Cast<ATourDriver>(GetOwningPawn()))
    {
        if (TourRaceResults::HandleHitBox(*Car, BoxName)) return;
    }
    if (HandlePauseMenuHitBox(BoxName)) return;
    if (auto* Car=Cast<ATourDriver>(GetOwningPawn()))
    {
        if (Car->IsSpectatorSession() && (BoxName=="PrevCar" || BoxName=="NextCar"))
        {
            Car->CycleFocusCar(BoxName=="PrevCar"?-1:1);
            return;
        }
        if (BoxName==ExitButton)
        {
            Car->ExitAutoDrive(TEXT("button"));
            return;
        }
        const FString NameStr=BoxName.ToString();
        if (NameStr.StartsWith(TEXT("SpectateCar")) && Car->IsSpectatorSession())
        {
            const int32 TargetIdx=FCString::Atoi(*NameStr.Mid(11));
            Car->SetFocusCar(TargetIdx);
        }
    }
}
