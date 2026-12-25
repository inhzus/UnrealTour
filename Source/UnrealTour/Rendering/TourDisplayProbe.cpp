#include "CoreMinimal.h"
#if WITH_DEV_AUTOMATION_TESTS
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
    if (!Sequence && !Measure && !FParse::Param(FCommandLine::Get(),TEXT("TourDisplayInfo"))) return;
    static auto Probe=FSceneViewExtensions::NewExtension<FTourDisplayProbe>();
    if (!Sequence && !Measure) return;
    const bool Stability=FParse::Param(FCommandLine::Get(),TEXT("TourStability"));
    if (Stability && !Measure)
        IFileManager::Get().MakeDirectory(*(FPaths::ProjectSavedDir()/TEXT("Rendering")),true);
    FCoreDelegates::OnBeginFrame.AddWeakLambda(&Driver,[&Driver,Measure,Stability,Frame=0,Start=0.]() mutable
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
            if (Frame==400)
            {
                UE_LOG(LogTemp,Display,TEXT("TOUR PERFORMANCE %.2f FPS 300 frames"),300./(FPlatformTime::Seconds()-Start));
                FPlatformMisc::RequestExit(false);
            }
            return;
        }

        // -TourSequence -TourStability uses the same chase view at rest and under power.
        if (Stability)
        {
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
