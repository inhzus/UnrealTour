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

    // Stage 2 Broadcast HUD obstacles on the 1600x900 safe frame.
    const FBox2F RaceTowerHeader{TowerX, TowerY, TowerW, TowerH};                  // [48,396] x [39,97]
    const FBox2F Standings8Car{48.f, 108.f, 348.f, 8.f * 43.f - 3.f};              // [48,396] x [108,449]
    const FBox2F ExitSpectateBtn{48.f, 121.f + 43.f * 8.f, 190.f, 40.f};           // [48,238] x [465,505]
    const FBox2F ExitSoloAiBtn{48.f, 111.f, 190.f, 40.f};                          // [48,238] x [111,151]
    const FBox2F AlertBanner{AlertBannerX, AlertBannerY, AlertBannerW, AlertBannerH}; // [700,900] x [47,91]
    const FBox2F TopRightLapTimer{1190.f, 39.f, 362.f, 109.f};                     // [1190,1552] x [39,148]
    const FBox2F Minimap{48.f, 596.f, 226.f, 169.f};                               // [48,274] x [596,765]
    const FBox2F SpectateBar{SpectateBarX, SpectateBarY, SpectateBarW, SpectateBarH}; // [492,1107] x [668,752]
    const FBox2F DriveBar{DriveBarX, DriveBarY, DriveBarW, DriveBarH};             // [48,456] x [774,858]
    const FBox2F InstrumentStrip{StripX, StripY, StripW, StripH};                  // [480,1120] x [773.33,876.67]
    const FBox2F WarningsBox{WarningsBoxX, WarningsBoxY, WarningsBoxW, WarningsBoxH}; // [1140,1552] x [774,858]

    // Test matrix across 720p, 1080p, 16:10 (1920x1200), and 4K (3840x2160) virtual canvases.
    struct FResCase { const TCHAR* Name; float ResX, ResY; };
    const FResCase Resolutions[] = {
        {TEXT("720p"),  1280.f, 720.f},
        {TEXT("1080p"), 1920.f, 1080.f},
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
                const FTourPerfOverlayRect R = ComputePerfOverlayRect(
                    VirtualW, VirtualH, Mode, /*bHudVisible=*/true, bMultiCar,
                    /*bInMenu=*/false, /*bSettingsOpen=*/false, /*bInspect=*/false);
                TestTrue(*FString::Printf(TEXT("%s visible in-race"), Res.Name), R.bVisible);
                TestTrue(*FString::Printf(TEXT("%s fits inside 1600x900 safe frame"), Res.Name),
                    R.X >= 0.f && R.Y >= 0.f && R.X + R.W <= SafeFrameW && R.Y + R.H <= SafeFrameH);

                const FBox2F Box{R.X, R.Y, R.W, R.H};
                TestFalse(*FString::Printf(TEXT("%s no overlap RaceTowerHeader"), Res.Name), Box.Intersects(RaceTowerHeader));
                TestFalse(*FString::Printf(TEXT("%s no overlap 8-car Standings"), Res.Name), Box.Intersects(Standings8Car));
                TestFalse(*FString::Printf(TEXT("%s no overlap ExitSpectate"), Res.Name), Box.Intersects(ExitSpectateBtn));
                TestFalse(*FString::Printf(TEXT("%s no overlap ExitSoloAI"), Res.Name), Box.Intersects(ExitSoloAiBtn));
                TestFalse(*FString::Printf(TEXT("%s no overlap AlertBanner (LAP INVALID)"), Res.Name), Box.Intersects(AlertBanner));
                TestFalse(*FString::Printf(TEXT("%s no overlap TopRightLapTimer"), Res.Name), Box.Intersects(TopRightLapTimer));
                TestFalse(*FString::Printf(TEXT("%s no overlap Minimap"), Res.Name), Box.Intersects(Minimap));
                TestFalse(*FString::Printf(TEXT("%s no overlap SpectateBar"), Res.Name), Box.Intersects(SpectateBar));
                TestFalse(*FString::Printf(TEXT("%s no overlap DriveBar"), Res.Name), Box.Intersects(DriveBar));
                TestFalse(*FString::Printf(TEXT("%s no overlap InstrumentStrip"), Res.Name), Box.Intersects(InstrumentStrip));
                TestFalse(*FString::Printf(TEXT("%s no overlap WarningsBox"), Res.Name), Box.Intersects(WarningsBox));
            }

            // Hidden HUD (bHudVisible=false) still shows PerfOverlay snapped to pure top-left corner.
            const FTourPerfOverlayRect HudOff = ComputePerfOverlayRect(
                VirtualW, VirtualH, Mode, /*bHudVisible=*/false, /*bMultiCar=*/false,
                /*bInMenu=*/false, /*bSettingsOpen=*/false, /*bInspect=*/false);
            TestTrue(*FString::Printf(TEXT("%s HUD-off PerfOverlay visible at top-left"), Res.Name),
                HudOff.bVisible && FMath::IsNearlyEqual(HudOff.X, TowerX) && FMath::IsNearlyEqual(HudOff.Y, TowerY));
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
