#include "../TourDisplay.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

namespace
{
    struct FStartLightsBox2F
    {
        float X, Y, W, H;
        bool Intersects(const FStartLightsBox2F& Other) const
        {
            return X < Other.X + Other.W && X + W > Other.X &&
                Y < Other.Y + Other.H && Y + H > Other.Y;
        }
    };
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourStartLightsLayoutTest, "UnrealTour.Display.StartLightsLayout",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourStartLightsLayoutTest::RunTest(const FString&)
{
    using TourSettings::EPerfOverlayMode;
    using TourStart::ETourStartPhase;
    using TourStart::FTourStartSequenceState;
    using namespace TourHudLayout;

    // Stage 2 Broadcast HUD obstacles on the 1600x900 safe frame.
    const FStartLightsBox2F RaceTowerHeader{TowerX, TowerY, TowerW, TowerH};                   // [48,396] x [39,97]
    const FStartLightsBox2F Standings8Car{48.f, 108.f, 348.f, 8.f * 43.f - 3.f};               // [48,396] x [108,449]
    const FStartLightsBox2F ExitSpectateBtn{48.f, 121.f + 43.f * 8.f, 190.f, 40.f};            // [48,238] x [465,505]
    const FStartLightsBox2F ExitSoloAiBtn{48.f, 111.f, 190.f, 40.f};                           // [48,238] x [111,151]
    const FStartLightsBox2F AlertBanner{AlertBannerX, AlertBannerY, AlertBannerW, AlertBannerH}; // [700,900] x [47,91]
    const FStartLightsBox2F TopRightLapTimer{1190.f, 39.f, 362.f, 109.f};                      // [1190,1552] x [39,148]
    const FStartLightsBox2F Minimap{48.f, 596.f, 226.f, 169.f};                                // [48,274] x [596,765]
    const FStartLightsBox2F SpectateBar{SpectateBarX, SpectateBarY, SpectateBarW, SpectateBarH}; // [492,1107] x [668,752]
    const FStartLightsBox2F DriveBar{DriveBarX, DriveBarY, DriveBarW, DriveBarH};              // [48,456] x [774,858]
    const FStartLightsBox2F InstrumentStrip{StripX, StripY, StripW, StripH};                   // [480,1120] x [773.33,876.67]
    const FStartLightsBox2F WarningsBox{WarningsBoxX, WarningsBoxY, WarningsBoxW, WarningsBoxH}; // [1140,1552] x [774,858]

    struct FResCase { const TCHAR* Name; float ResX, ResY; };
    const FResCase Resolutions[] = {
        {TEXT("720p"),      1280.f,  720.f},
        {TEXT("1080p"),     1920.f, 1080.f},
        {TEXT("1440p"),     2560.f, 1440.f},
        {TEXT("16:10"),     1920.f, 1200.f},
        {TEXT("Ultrawide"), 2560.f, 1080.f},
        {TEXT("4K"),        3840.f, 2160.f},
    };

    const ETourStartPhase VisiblePhases[] = {
        ETourStartPhase::Staging,
        ETourStartPhase::RedLights,
        ETourStartPhase::AllRedHold,
        ETourStartPhase::GoBanner,
    };

    for (const FResCase& Res : Resolutions)
    {
        const float Scale = FMath::Min(Res.ResX / SafeFrameW, Res.ResY / SafeFrameH);
        const float VirtualW = Res.ResX / Scale;
        const float VirtualH = Res.ResY / Scale;

        for (ETourStartPhase Phase : VisiblePhases)
        {
            const FTourStartLightsRect R = ComputeStartLightsRect(
                VirtualW, VirtualH, Phase, /*bInMenu=*/false, /*bSettingsOpen=*/false, /*bInspect=*/false);
            TestTrue(*FString::Printf(TEXT("%s visible during active countdown phase %d"), Res.Name, int32(Phase)), R.bVisible);

            // Strict RFC zero-overlap safe-zone anchor: [570, 1030] x [128, 236].
            TestTrue(*FString::Printf(TEXT("%s exact RFC safe-zone anchor"), Res.Name),
                FMath::IsNearlyEqual(R.X, 570.f) && FMath::IsNearlyEqual(R.Y, 128.f) &&
                FMath::IsNearlyEqual(R.W, 460.f) && FMath::IsNearlyEqual(R.H, 108.f));
            TestTrue(*FString::Printf(TEXT("%s fits inside 1600x900 safe frame"), Res.Name),
                R.X >= 0.f && R.Y >= 0.f && R.X + R.W <= SafeFrameW && R.Y + R.H <= SafeFrameH);

            const FStartLightsBox2F Box{R.X, R.Y, R.W, R.H};

            // Zero overlap with PerfOverlay (both Compact and Detailed, HUD on and HUD off).
            for (EPerfOverlayMode PerfMode : {EPerfOverlayMode::Compact, EPerfOverlayMode::Detailed})
            {
                for (bool bHudVisible : {true, false})
                {
                    const FTourPerfOverlayRect Perf = ComputePerfOverlayRect(
                        VirtualW, VirtualH, PerfMode, bHudVisible, /*bMultiCar=*/true,
                        /*bInMenu=*/false, /*bSettingsOpen=*/false, /*bInspect=*/false);
                    TestTrue(*FString::Printf(TEXT("%s PerfOverlay visible"), Res.Name), Perf.bVisible);
                    const FStartLightsBox2F PerfBox{Perf.X, Perf.Y, Perf.W, Perf.H};
                    TestFalse(*FString::Printf(TEXT("%s no overlap PerfOverlay (mode=%d hud=%d)"),
                        Res.Name, int32(PerfMode), int32(bHudVisible)), Box.Intersects(PerfBox));
                    TestTrue(*FString::Printf(TEXT("%s >= 13px vertical clearance below PerfOverlay"), Res.Name),
                        R.Y - (Perf.Y + Perf.H) >= 13.f - 0.01f);
                }
            }

            // Zero overlap with all Stage 2 Broadcast HUD modules.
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

            // Strict clearances to adjacent top-half widgets.
            TestTrue(*FString::Printf(TEXT("%s >= 37px below LAP INVALID banner"), Res.Name),
                R.Y - (AlertBanner.Y + AlertBanner.H) >= 37.f - 0.01f);
            TestTrue(*FString::Printf(TEXT("%s >= 174px right of 8-car standings"), Res.Name),
                R.X - (Standings8Car.X + Standings8Car.W) >= 174.f - 0.01f);
            TestTrue(*FString::Printf(TEXT("%s >= 160px left of TopRightLapTimer"), Res.Name),
                TopRightLapTimer.X - (R.X + R.W) >= 160.f - 0.01f);

            // Hidden in Main Menu, F1 Settings, and Inspect camera for every countdown phase.
            TestFalse(*FString::Printf(TEXT("%s hidden in Main Menu (phase=%d)"), Res.Name, int32(Phase)),
                ComputeStartLightsRect(VirtualW, VirtualH, Phase, /*bInMenu=*/true, false, false).bVisible);
            TestFalse(*FString::Printf(TEXT("%s hidden when Settings open (phase=%d)"), Res.Name, int32(Phase)),
                ComputeStartLightsRect(VirtualW, VirtualH, Phase, false, /*bSettingsOpen=*/true, false).bVisible);
            TestFalse(*FString::Printf(TEXT("%s hidden in Inspect mode (phase=%d)"), Res.Name, int32(Phase)),
                ComputeStartLightsRect(VirtualW, VirtualH, Phase, false, false, /*bInspect=*/true).bVisible);
        }

        // Hidden during Active racing / skipped countdown.
        TestFalse(*FString::Printf(TEXT("%s hidden during Active racing"), Res.Name),
            ComputeStartLightsRect(VirtualW, VirtualH, ETourStartPhase::Active, false, false, false).bVisible);
    }

    // End-to-end phase visibility transitions driven by FTourStartSequenceState.
    FTourStartSequenceState Seq;
    Seq.Reset(/*bInEnabled=*/false);
    TestFalse(TEXT("Skipped countdown hides start lights immediately"),
        ComputeStartLightsRect(SafeFrameW, SafeFrameH, Seq.Phase, false, false, false).bVisible);

    Seq.Reset(/*bInEnabled=*/true);
    TestEqual(TEXT("Reset(true) enters Staging"), Seq.Phase, ETourStartPhase::Staging);
    TestTrue(TEXT("Visible at T=0.0s Staging"),
        ComputeStartLightsRect(SafeFrameW, SafeFrameH, Seq.Phase, false, false, false).bVisible);

    auto AdvanceTo = [&](double TargetS)
    {
        const double Dt = 1.0 / 60.0;
        while (Seq.ElapsedS + 1.e-6 < TargetS)
        {
            Seq.Advance(FMath::Min(Dt, TargetS - Seq.ElapsedS), false);
        }
    };

    AdvanceTo(2.5);
    TestEqual(TEXT("T=2.5s is Staging"), Seq.Phase, ETourStartPhase::Staging);
    TestEqual(TEXT("T=2.5s has 0 red lights"), Seq.LitRedLights, 0);
    TestTrue(TEXT("Visible at T=2.5s Staging"),
        ComputeStartLightsRect(SafeFrameW, SafeFrameH, Seq.Phase, false, false, false).bVisible);

    AdvanceTo(7.3);
    TestEqual(TEXT("T=7.3s is RedLights"), Seq.Phase, ETourStartPhase::RedLights);
    TestEqual(TEXT("T=7.3s has 3 red lights"), Seq.LitRedLights, 3);
    TestTrue(TEXT("Visible at T=7.3s 3-Red-Lights"),
        ComputeStartLightsRect(SafeFrameW, SafeFrameH, Seq.Phase, false, false, false).bVisible);

    AdvanceTo(9.4);
    TestEqual(TEXT("T=9.4s is AllRedHold"), Seq.Phase, ETourStartPhase::AllRedHold);
    TestEqual(TEXT("T=9.4s has 5 red lights"), Seq.LitRedLights, 5);
    TestTrue(TEXT("Visible at T=9.4s All-Red-Hold"),
        ComputeStartLightsRect(SafeFrameW, SafeFrameH, Seq.Phase, false, false, false).bVisible);

    AdvanceTo(10.3);
    TestEqual(TEXT("T=10.3s is GoBanner"), Seq.Phase, ETourStartPhase::GoBanner);
    TestEqual(TEXT("T=10.3s red lights snap out to 0"), Seq.LitRedLights, 0);
    TestTrue(TEXT("T=10.3s GO banner full opacity"), FMath::IsNearlyEqual(Seq.GoBannerAlpha, 1.f, 0.01f));
    TestTrue(TEXT("Visible at T=10.3s Lights-Out GO!"),
        ComputeStartLightsRect(SafeFrameW, SafeFrameH, Seq.Phase, false, false, false).bVisible);

    AdvanceTo(11.25);
    TestEqual(TEXT("T=11.25s is GoBanner fade"), Seq.Phase, ETourStartPhase::GoBanner);
    TestTrue(TEXT("T=11.25s GO banner fading smoothly"), Seq.GoBannerAlpha > 0.2f && Seq.GoBannerAlpha < 0.8f);
    TestTrue(TEXT("Visible during GO fade-out"),
        ComputeStartLightsRect(SafeFrameW, SafeFrameH, Seq.Phase, false, false, false).bVisible);

    AdvanceTo(11.6);
    TestEqual(TEXT("T=11.6s transitions to Active"), Seq.Phase, ETourStartPhase::Active);
    TestEqual(TEXT("T=11.6s GO alpha is 0"), Seq.GoBannerAlpha, 0.f);
    TestFalse(TEXT("Hidden cleanly during Active racing"),
        ComputeStartLightsRect(SafeFrameW, SafeFrameH, Seq.Phase, false, false, false).bVisible);

    return true;
}
#endif
