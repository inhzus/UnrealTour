#include "CoreMinimal.h"
#if WITH_DEV_AUTOMATION_TESTS
#if TOUR_WITH_NVIDIA
#include "StreamlineLibraryDLSSG.h"
#endif
#include "SceneViewExtension.h"
#include "FXRenderingUtils.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "GenericPlatform/GenericPlatformInputDeviceMapper.h"
#include "UnrealClient.h"
#include "../TourMode.h"

// Read the renderer's actual primary view, independent of resolution quality,
// TSR history allocation, screen percentage cvars and padded texture extents.
class FTourDisplayProbe final : public FSceneViewExtensionBase
{
public:
    explicit FTourDisplayProbe(const FAutoRegister& AutoRegister) : FSceneViewExtensionBase(AutoRegister) {}
    void PreRenderView_RenderThread(FRDGBuilder&, FSceneView& View) override
    {
        if (!View.bIsViewInfo || View.bIsSceneCapture || View.bIsReflectionCapture || !View.bIsGameView) return;
        const FIntPoint Scene=UE::FXRenderingUtils::GetRawViewRectUnsafe(View).Size();
        const FIntPoint Output=View.UnscaledViewRect.Size();
        if (++Frames!=60 && Scene==LastScene && Output==LastOutput) return;
        LastScene=Scene;
        LastOutput=Output;
        const auto& PP=View.FinalPostProcessSettings;
        UE_LOG(LogTemp,Display,TEXT("TOUR PIXELS scene=%dx%d output=%dx%d secondary=%.3f AA=%d blur=%.2f fringe=%.2f focalDistance=%.2f"),
            Scene.X,Scene.Y,Output.X,Output.Y,View.Family->SecondaryViewFraction,int32(View.AntiAliasingMethod),
            PP.MotionBlurAmount,PP.SceneFringeIntensity,PP.DepthOfFieldFocalDistance);
    }
private:
    int32 Frames=0;
    FIntPoint LastScene=FIntPoint::ZeroValue, LastOutput=FIntPoint::ZeroValue;
};

void StartDisplayProbe(ATourDriver& Driver)
{
    const bool Sequence=FParse::Param(FCommandLine::Get(),TEXT("TourSequence"));
    const bool Measure=FParse::Param(FCommandLine::Get(),TEXT("TourMeasure"));
    const bool HudShot=FParse::Param(FCommandLine::Get(),TEXT("TourHudShot"));
    if (!Sequence && !Measure && !HudShot && !FParse::Param(FCommandLine::Get(),TEXT("TourDisplayInfo"))) return;
    static auto Probe=FSceneViewExtensions::NewExtension<FTourDisplayProbe>();
    if (!Sequence && !Measure && !HudShot) return;
    const bool Stability=FParse::Param(FCommandLine::Get(),TEXT("TourStability"));
    FString HudShotTag=TEXT("default");
    if (HudShot)
    {
        FParse::Value(FCommandLine::Get(),TEXT("TourHudShotTag="),HudShotTag);
        IFileManager::Get().MakeDirectory(*(FPaths::ProjectSavedDir()/TEXT("HudShots")),true);
    }
    if (Stability && !Measure)
        IFileManager::Get().MakeDirectory(*(FPaths::ProjectSavedDir()/TEXT("Rendering")),true);
    FCoreDelegates::OnBeginFrame.AddWeakLambda(&Driver,[&Driver,Measure,Stability,HudShot,HudShotTag,Frame=0,Start=0.,bGotNormal=false,bGotBrake=false,bGotShift=false,DoneFrame=0]() mutable
    {
        auto* PC=Cast<APlayerController>(Driver.GetController());
        if (!PC) return;
        ++Frame;
        const auto Key=[&](FKey Button, bool Down)
        {
            const auto Device=IPlatformInputDeviceMapper::Get().GetDefaultInputDevice();
            PC->InputKey(FInputKeyEventArgs(nullptr,Device,Button,Down?IE_Pressed:IE_Released,
                Down?1.f:0.f,false,FPlatformTime::Cycles64()));
        };
        if (HudShot)
        {
            if (Driver.IsSpectatorSession())
            {
                if (Frame==165)
                    FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir()/TEXT("HudShots")/(HudShotTag+TEXT("-normal.png")),true,false);
                if (Frame>=180) FPlatformMisc::RequestExit(false);
                return;
            }
            if (Frame==30) Key(EKeys::W,true);
            const auto& P=Driver.Powertrain;
            const auto& Cue=Driver.Cue;
            const auto& Inst=Driver.Instruments;
            if (!bGotShift && Driver.IsGT3() && P.ShiftCut<.5)
            {
                bGotShift=true;
                UE_LOG(LogTemp,Display,TEXT("TOUR HUDSHOT_SHIFT tag=%s frame=%d speed=%.1f phys_rpm=%.0f hud_rpm=%.0f phys_gear=%d hud_gear=%d phys_cut=%.2f hud_cut=%.2f lim=%d"),
                    *HudShotTag,Frame,Driver.Speed,P.EngineRpm,Inst.Rpm,P.Gear,Inst.Gear,P.ShiftCut,Inst.ShiftCut,int32(P.bLimiterActive));
            }
            if (!bGotNormal && Frame>=90 && Driver.Speed>70. && !Cue.bBrake && (Cue.Turn>0 || !Driver.bShowCue))
            {
                bGotNormal=true;
                const FString Path=FPaths::ProjectSavedDir()/TEXT("HudShots")/FString::Printf(TEXT("%s-normal.png"),*HudShotTag);
                FScreenshotRequest::RequestScreenshot(Path,true,false);
                UE_LOG(LogTemp,Display,TEXT("TOUR HUDSHOT tag=%s state=normal frame=%d speed=%.1f phys_rpm=%.0f hud_rpm=%.0f gear=%d/%d cue_show=%d cue_turn=%d cue_kph=%.1f cue_margin=%.1f cue_brake=%d path=%s"),
                    *HudShotTag,Frame,Driver.Speed,P.EngineRpm,Inst.Rpm,P.Gear,Inst.Gear,int32(Driver.bShowCue),Cue.Turn,Cue.TargetKph,Cue.MarginM,int32(Cue.bBrake),*Path);
                if (!Driver.bShowCue) DoneFrame=Frame+15;
            }
            if (bGotNormal && !bGotBrake && Driver.bShowCue && Cue.bBrake)
            {
                bGotBrake=true;
                const FString Path=FPaths::ProjectSavedDir()/TEXT("HudShots")/FString::Printf(TEXT("%s-brake.png"),*HudShotTag);
                FScreenshotRequest::RequestScreenshot(Path,true,false);
                UE_LOG(LogTemp,Display,TEXT("TOUR HUDSHOT tag=%s state=brake frame=%d speed=%.1f phys_rpm=%.0f hud_rpm=%.0f gear=%d/%d cue_show=%d cue_turn=%d cue_kph=%.1f cue_margin=%.1f cue_brake=%d path=%s"),
                    *HudShotTag,Frame,Driver.Speed,P.EngineRpm,Inst.Rpm,P.Gear,Inst.Gear,int32(Driver.bShowCue),Cue.Turn,Cue.TargetKph,Cue.MarginM,int32(Cue.bBrake),*Path);
                DoneFrame=Frame+15;
            }
            if ((DoneFrame>0 && Frame>=DoneFrame) || Frame>=780)
            {
                Key(EKeys::W,false);
                FPlatformMisc::RequestExit(false);
            }
            return;
        }
        if (Frame==50)
        {
            for (const TCHAR* CVar : {TEXT("r.ScreenPercentage"),TEXT("r.MaxAnisotropy"),TEXT("r.Tonemapper.Sharpen"),
                 TEXT("r.TSR.History.ScreenPercentage"),TEXT("r.TSR.History.SampleCount"),
                 TEXT("sg.ShadowQuality"),TEXT("r.DepthOfFieldQuality")})
                PC->ConsoleCommand(CVar,true);
        }
        if (Measure)
        {
            if (Frame==100) Start=FPlatformTime::Seconds();
#if TOUR_WITH_NVIDIA
            if (Frame>=100 && Frame<400 && Frame%30==0 && UStreamlineLibraryDLSSG::IsDLSSGSupported())
            {
                float Hz = 0;
                int32 Presented = 0;
                UStreamlineLibraryDLSSG::GetDLSSGFrameTiming(Hz, Presented);
                UE_LOG(LogTemp, Display, TEXT("TOUR Streamline presented=%d"), Presented);
            }
#endif
            if (Frame==80 && FParse::Param(FCommandLine::Get(), TEXT("TourScaleShot")))
                FScreenshotRequest::RequestScreenshot(FPaths::ProjectDir()/TEXT("Saved/Upscale.png"),false,false);
            if (Frame==400)
            {
                UE_LOG(LogTemp,Display,TEXT("TOUR PERFORMANCE %.2f FPS 300 frames"),300./(FPlatformTime::Seconds()-Start));
                FPlatformMisc::RequestExit(false);
            }
            return;
        }

        // -TourSequence -TourStability uses the same chase view at rest and under power.
        // Hold brake on frames 1..154 so sloped starting grids (Spa, Suzuka) remain genuinely at rest.
        if (Stability)
        {
            if (Frame==1)   Key(EKeys::S,true);
            if (Frame==155) Key(EKeys::S,false);
            if (Frame==160) Key(EKeys::W,true);
            if ((Frame>=128 && Frame<144) || (Frame>=360 && Frame<376))
            {
                UE_LOG(LogTemp,Display,TEXT("TOUR STABILITY frame=%d speed=%.2f"),Frame,Driver.Speed);
                FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir()/TEXT("Rendering")/
                    FString::Printf(TEXT("frame-%03d.png"),Frame),false,false);
            }
            if (Frame==380) FPlatformMisc::RequestExit(false);
            return;
        }

        // Drive from rest using the actual throttle and glance keys, without
        // changing physics, camera transforms, wheel phase or temporal history.
        switch (Frame)
        {
            case 95: Key(EKeys::Q,true); break;
            case 125: Key(EKeys::Q,false); Key(EKeys::E,true); break;
            case 160: Key(EKeys::W,true); break;
            case 220: Key(EKeys::E,false); Key(EKeys::Q,true); break;
            case 250: Key(EKeys::Q,false); break;
            case 454: Key(EKeys::Q,true); break;
            case 486: Key(EKeys::Q,false); Key(EKeys::E,true); break;
            case 519: Key(EKeys::E,false); break;
            case 570: FPlatformMisc::RequestExit(false); return;
        }
        if (Frame==90 || Frame==120 || Frame==150 || Frame==400 || Frame==548 ||
            (Frame>=210 && Frame<216) || (Frame>=240 && Frame<246) ||
            (Frame>=476 && Frame<482) || (Frame>=508 && Frame<514))
        {
            UE_LOG(LogTemp,Display,TEXT("TOUR SEQUENCE frame=%d speed=%.2f"),Frame,Driver.Speed);
            FScreenshotRequest::RequestScreenshot(FPaths::ScreenShotDir()/FString::Printf(TEXT("frame-%03d.png"),Frame),false,false);
        }
    });
}
#endif
