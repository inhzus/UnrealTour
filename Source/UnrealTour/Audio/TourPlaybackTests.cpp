#include "TourAudioComponent.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "../TourMode.h"
#include "AudioMixerBlueprintLibrary.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "GenericPlatform/GenericPlatformInputDeviceMapper.h"
#include "Misc/AutomationTest.h"
#include "UnrealClient.h"

namespace
{
// Standalone only. Drive the normal controller and capture the game's main
// submix, leaving the OS device, its volume and other applications alone.
class FTourPlayback : public IAutomationLatentCommand
{
public:
    explicit FTourPlayback(FAutomationTestBase* InTest) : Test(InTest) {}

    bool Update() override
    {
        UWorld* World=GEngine->GameViewport ? GEngine->GameViewport->GetWorld() : nullptr;
        auto* PC=World ? World->GetFirstPlayerController() : nullptr;
        auto* Driver=PC ? Cast<ATourDriver>(PC->GetPawn()) : nullptr;
        if (!Driver || !(Driver->IsManualDrive() || Driver->IsInteractiveAutoDrive()))
        {
            Test->AddError(TEXT("Use Play.cmd or DriveAI.cmd for Audio.Playback"));
            return true;
        }
        auto* Audio=Driver->FindComponentByClass<UTourAudioComponent>();
        if (FParse::Param(FCommandLine::Get(),TEXT("NoTourAudio")) || FParse::Param(FCommandLine::Get(),TEXT("nosound")))
        {
            Test->TestNull(TEXT("No driving synth in silent mode"),Audio);
            return true;
        }
        if (!Audio || !Audio->IsPlaying())
        {
            Test->AddError(TEXT("Expected the player driving synth to be running"));
            return true;
        }
        const auto Key=[PC](FKey Button,bool Down)
        {
            const auto Device=IPlatformInputDeviceMapper::Get().GetDefaultInputDevice();
            PC->InputKey(FInputKeyEventArgs(nullptr,Device,Button,Down?IE_Pressed:IE_Released,
                Down?1.f:0.f,false,FPlatformTime::Cycles64()));
        };
        // Use simulation time for the offline mixer. Release each view key
        // on the next tick so the normal WasInputKeyJustPressed path runs.
        if (Pending.IsValid()) { Key(Pending,false); Pending=EKeys::Invalid; }
        const bool Manual=Driver->IsManualDrive();
        const bool Runway=Manual && Driver->bStraight && Driver->bUltra;
        // The calibrated high-RPM envelope reaches 350 after about 23 s
        // under power. Leave enough room for the plateau and a reset.
        const int32 BrakeAt=Runway ? 33 : 5;
        if (Stage==0)
        {
            Start=World->GetTimeSeconds();
            Name=Runway ? TEXT("SU7-Ultra") : Manual ? TEXT("SU7-Manual") : TEXT("SU7-AutoDrive");
            UAudioMixerBlueprintLibrary::StartRecordingOutput(Driver,BrakeAt+4.f);
            ++Stage;
        }
        const double Time=World->GetTimeSeconds()-Start;
        if (Time<Stage) return false;
        UE_LOG(LogTemp,Display,TEXT("TOUR AUDIO %s t=%.2f speed=%.1f gear=%d rpm=%.0f"),*Name,
            Time,Driver->Speed,Driver->Instruments.Gear,Driver->Instruments.Rpm);
        if (FParse::Param(FCommandLine::Get(),TEXT("TourLookShots")) && FApp::CanEverRender() &&
            (Stage==2 || Stage==4 || Stage==6 || Stage==BrakeAt-1 || Stage==BrakeAt+1))
            FScreenshotRequest::RequestScreenshot(false);
        const int32 Second=Stage++;
        if (Second==1 && Manual) Key(EKeys::W,true);
        if (Second==2 || Second==4 || Second==6)
        {
            Pending=EKeys::V;
            Key(Pending,true);
        }
        if (Runway && Second==BrakeAt-1)
            Test->TestTrue(TEXT("Full throttle reaches seventh on the runway"),
                Driver->Speed>350. && Driver->Instruments.Gear==7 &&
                Driver->Instruments.Rpm>7800. && Driver->Instruments.Rpm<=FTourTelemetry::Redline);
        switch (Second-BrakeAt)
        {
            case 0:
                Test->TestTrue(TEXT("Driving under load"),Driver->Speed>1.);
                if (Manual) { Key(EKeys::W,false); Key(EKeys::S,true); }
                break;
            case 2:
                if (Manual)
                {
                    Key(EKeys::S,false);
                    Pending=EKeys::R;
                    Key(Pending,true);
                }
                break;
            case 3:
                if (Manual) Test->TestTrue(TEXT("Neutral after reset"),Driver->Speed<1. && Driver->Instruments.Gear==0);
                UAudioMixerBlueprintLibrary::StopRecordingOutput(Driver,EAudioRecordingExportType::WavFile,Name,TEXT(""));
                break;
            case 4: return true; // Allow the asynchronous WAV writer to finish.
        }
        return false;
    }
private:
    FAutomationTestBase* Test;
    int32 Stage=0;
    double Start=0.;
    FString Name;
    FKey Pending;
};
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPlaybackTest,"UnrealTour.Audio.Playback",
    EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)
bool FTourPlaybackTest::RunTest(const FString&)
{
    ADD_LATENT_AUTOMATION_COMMAND(FTourPlayback(this));
    return true;
}
#endif
