#include "../TourDisplay.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

namespace
{
    struct FBox2F
    {
        float X, Y, W, H;
        bool Intersects(const FBox2F& Other) const
        {
            return X < Other.X + Other.W && X + W > Other.X &&
                Y < Other.Y + Other.H && Y + H > Other.Y;
        }
    };
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPerfOverlayLayoutTest, "UnrealTour.Display.PerfOverlayLayout",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourPerfOverlayLayoutTest::RunTest(const FString&)
{
    using TourSettings::EPerfOverlayMode;
    using namespace TourHudLayout;

    // F3 mode cycle contract: Compact -> Detailed -> Off -> Compact.
    TestEqual(TEXT("Compact -> Detailed"), NextPerfOverlayMode(EPerfOverlayMode::Compact), EPerfOverlayMode::Detailed);
    TestEqual(TEXT("Detailed -> Off"), NextPerfOverlayMode(EPerfOverlayMode::Detailed), EPerfOverlayMode::Off);
    TestEqual(TEXT("Off -> Compact"), NextPerfOverlayMode(EPerfOverlayMode::Off), EPerfOverlayMode::Compact);

    // Unified In-Race HUD regions on the 1600x900 safe frame.
    const FTourHudRect Order8 = ComputeOrderRect(true, true, 8, false, false, false);
    const FTourHudRect Footer8 = ComputeLeftFooterRect(true, true, 8, true, false, false, false);
    const FBox2F StandingsBox{Order8.X, Order8.Y, Order8.W, Order8.H};
    const FBox2F FooterBox{Footer8.X, Footer8.Y, Footer8.W, Footer8.H};
    const FBox2F StartLightsBox{StartLightsX, StartLightsY, StartLightsW, StartLightsH};
    const FBox2F AlertBox{AlertBannerX, AlertBannerY, AlertBannerW, AlertBannerH};
    const FBox2F TimingBox{TimingX, TimingY, TimingW, TimingH};
    const FBox2F MinimapBox{MinimapX, MinimapY, MinimapW, MinimapH};
    const FBox2F StripBox{StripX, StripY, StripW, StripH};

    struct FResCase { const TCHAR* Name; float ResX, ResY; };
    const FResCase Resolutions[] = {
        {TEXT("720p"),  1280.f, 720.f},
        {TEXT("1080p"), 1920.f, 1080.f},
        {TEXT("1440p"), 2560.f, 1440.f},
        {TEXT("16:10"), 1920.f, 1200.f},
        {TEXT("4K"),    3840.f, 2160.f},
    };

    for (const FResCase& Res : Resolutions)
    {
        const float Scale = FMath::Min(Res.ResX / SafeFrameW, Res.ResY / SafeFrameH);
        const float VirtualW = Res.ResX / Scale;
        const float VirtualH = Res.ResY / Scale;

        for (EPerfOverlayMode Mode : {EPerfOverlayMode::Compact, EPerfOverlayMode::Detailed})
        {
            for (bool bMultiCar : {false, true})
            {
                for (bool bFooter : {false, true})
                {
                    const FTourPerfOverlayRect R = ComputePerfOverlayRect(
                        VirtualW, VirtualH, Mode, /*bHudVisible=*/true, bMultiCar,
                        /*bInMenu=*/false, /*bSettingsOpen=*/false, /*bInspect=*/false,
                        bMultiCar ? 8 : 0, bFooter);
                    TestTrue(*FString::Printf(TEXT("%s visible in-race"), Res.Name), R.bVisible);
                    TestTrue(*FString::Printf(TEXT("%s fits inside 1600x900 safe frame"), Res.Name),
                        R.X >= 0.f && R.Y >= 0.f && R.X + R.W <= SafeFrameW && R.Y + R.H <= SafeFrameH);
                    TestTrue(*FString::Printf(TEXT("%s anchored on left rail x=36 design"), Res.Name),
                        FMath::IsNearlyEqual(R.X, LeftRailX, 1.e-3f) &&
                        FMath::IsNearlyEqual(R.W, LeftRailW, 1.e-3f));

                    const FBox2F Box{R.X, R.Y, R.W, R.H};
                    if (bMultiCar)
                    {
                        TestFalse(*FString::Printf(TEXT("%s no overlap 8-car Standings"), Res.Name), Box.Intersects(StandingsBox));
                        if (bFooter)
                            TestFalse(*FString::Printf(TEXT("%s no overlap LeftFooter"), Res.Name), Box.Intersects(FooterBox));
                    }
                    TestFalse(*FString::Printf(TEXT("%s no overlap StartLights"), Res.Name), Box.Intersects(StartLightsBox));
                    TestFalse(*FString::Printf(TEXT("%s no overlap AlertSlot"), Res.Name), Box.Intersects(AlertBox));
                    TestFalse(*FString::Printf(TEXT("%s no overlap Timing"), Res.Name), Box.Intersects(TimingBox));
                    TestFalse(*FString::Printf(TEXT("%s no overlap Minimap"), Res.Name), Box.Intersects(MinimapBox));
                    TestFalse(*FString::Printf(TEXT("%s no overlap BottomCluster"), Res.Name), Box.Intersects(StripBox));
                }
            }

            // Hidden HUD (bHudVisible=false) snaps PerfOverlay to top-left (36, 36 design).
            const FTourPerfOverlayRect HudOff = ComputePerfOverlayRect(
                VirtualW, VirtualH, Mode, /*bHudVisible=*/false, /*bMultiCar=*/true,
                /*bInMenu=*/false, /*bSettingsOpen=*/false, /*bInspect=*/false, 8, true);
            TestTrue(*FString::Printf(TEXT("%s HUD-off PerfOverlay visible at top-left"), Res.Name),
                HudOff.bVisible && FMath::IsNearlyEqual(HudOff.X, LeftRailX) && FMath::IsNearlyEqual(HudOff.Y, LeftRailTopY));
        }

        // Hidden rules: MainMenu, Settings, Inspect, and Off mode must all report bVisible == false.
        TestFalse(TEXT("Hidden in Main Menu"),
            ComputePerfOverlayRect(VirtualW, VirtualH, EPerfOverlayMode::Compact, true, false, true, false, false).bVisible);
        TestFalse(TEXT("Hidden in Main Menu (Detailed)"),
            ComputePerfOverlayRect(VirtualW, VirtualH, EPerfOverlayMode::Detailed, true, true, true, false, false).bVisible);
        TestFalse(TEXT("Hidden when F1 Settings open"),
            ComputePerfOverlayRect(VirtualW, VirtualH, EPerfOverlayMode::Detailed, true, true, false, true, false).bVisible);
        TestFalse(TEXT("Hidden in Inspect mode"),
            ComputePerfOverlayRect(VirtualW, VirtualH, EPerfOverlayMode::Compact, true, false, false, false, true).bVisible);
        TestFalse(TEXT("Hidden when PerfOverlay == Off"),
            ComputePerfOverlayRect(VirtualW, VirtualH, EPerfOverlayMode::Off, true, true, false, false, false).bVisible);
    }

    return true;
}
#endif
