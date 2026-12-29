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

    // Unified In-Race HUD regions on the 1600x900 safe frame.
    const FTourHudRect Order8 = ComputeOrderRect(true, true, 8, false, false, false);
    const FTourHudRect Footer8 = ComputeLeftFooterRect(true, true, 8, true, false, false, false);
    const FStartLightsBox2F StandingsBox{Order8.X, Order8.Y, Order8.W, Order8.H};
    const FStartLightsBox2F FooterBox{Footer8.X, Footer8.Y, Footer8.W, Footer8.H};
    const FStartLightsBox2F AlertBox{AlertBannerX, AlertBannerY, AlertBannerW, AlertBannerH};
    const FStartLightsBox2F TimingBox{TimingX, TimingY, TimingW, TimingH};
    const FStartLightsBox2F MinimapBox{MinimapX, MinimapY, MinimapW, MinimapH};
    const FStartLightsBox2F StripBox{StripX, StripY, StripW, StripH};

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

            // Exact unified frame contract anchor: (750, 32, 420, 96) design -> (625, 26.6667, 350, 80) Slate.
            TestTrue(*FString::Printf(TEXT("%s exact unified safe-zone anchor"), Res.Name),
                FMath::IsNearlyEqual(R.X, StartLightsX) && FMath::IsNearlyEqual(R.Y, StartLightsY) &&
                FMath::IsNearlyEqual(R.W, StartLightsW) && FMath::IsNearlyEqual(R.H, StartLightsH));
            TestTrue(*FString::Printf(TEXT("%s fits inside 1600x900 safe frame"), Res.Name),
                R.X >= 0.f && R.Y >= 0.f && R.X + R.W <= SafeFrameW && R.Y + R.H <= SafeFrameH);

            const FStartLightsBox2F Box{R.X, R.Y, R.W, R.H};

            // Zero overlap with PerfOverlay (Compact and Detailed, HUD on and HUD off).
            for (EPerfOverlayMode PerfMode : {EPerfOverlayMode::Compact, EPerfOverlayMode::Detailed})
            {
                for (bool bHudVisible : {true, false})
                {
                    const FTourPerfOverlayRect Perf = ComputePerfOverlayRect(
                        VirtualW, VirtualH, PerfMode, bHudVisible, /*bMultiCar=*/true,
                        /*bInMenu=*/false, /*bSettingsOpen=*/false, /*bInspect=*/false, 8, true);
                    TestTrue(*FString::Printf(TEXT("%s PerfOverlay visible"), Res.Name), Perf.bVisible);
                    const FStartLightsBox2F PerfBox{Perf.X, Perf.Y, Perf.W, Perf.H};
                    TestFalse(*FString::Printf(TEXT("%s no overlap PerfOverlay (mode=%d hud=%d)"),
                        Res.Name, int32(PerfMode), int32(bHudVisible)), Box.Intersects(PerfBox));
                }
            }

            // Zero overlap with all simultaneously visible unified HUD regions.
            TestFalse(*FString::Printf(TEXT("%s no overlap 8-car Standings"), Res.Name), Box.Intersects(StandingsBox));
            TestFalse(*FString::Printf(TEXT("%s no overlap LeftFooter"), Res.Name), Box.Intersects(FooterBox));
            TestFalse(*FString::Printf(TEXT("%s no overlap Timing"), Res.Name), Box.Intersects(TimingBox));
            TestFalse(*FString::Printf(TEXT("%s no overlap Minimap"), Res.Name), Box.Intersects(MinimapBox));
            TestFalse(*FString::Printf(TEXT("%s no overlap BottomCluster"), Res.Name), Box.Intersects(StripBox));

            // Strict mutual-exclusion coordination: StartLights suppresses Alert & Checkered banners while active.
            TestFalse(*FString::Printf(TEXT("%s suppresses AlertBanner while StartLights visible"), Res.Name),
                ComputeAlertBannerRect(true, true, R.bVisible, false, false, false, false, false).bVisible);
            TestFalse(*FString::Printf(TEXT("%s suppresses CheckeredBanner while StartLights visible"), Res.Name),
                ComputeCheckeredBannerRect(true, true, false, false, false, R.bVisible, false).bVisible);

            // Strict clearances to adjacent top-half widgets (design px).
            TestTrue(*FString::Printf(TEXT("%s >= 450 design px right of Standings"), Res.Name),
                (R.X - (StandingsBox.X + StandingsBox.W)) / DesignToSlate >= 450.f - 0.01f);
            TestTrue(*FString::Printf(TEXT("%s >= 358 design px left of Combined Right Panel"), Res.Name),
                (TimingBox.X - (R.X + R.W)) / DesignToSlate >= 358.f - 0.01f);

            // Hidden in Main Menu, F1 Settings, and Inspect camera for every countdown phase.
            TestFalse(*FString::Printf(TEXT("%s hidden in Main Menu (phase=%d)"), Res.Name, int32(Phase)),
                ComputeStartLightsRect(VirtualW, VirtualH, Phase, /*bInMenu=*/true, false, false).bVisible);
            TestFalse(*FString::Printf(TEXT("%s hidden when Settings open (phase=%d)"), Res.Name, int32(Phase)),
                ComputeStartLightsRect(VirtualW, VirtualH, Phase, false, /*bSettingsOpen=*/true, false).bVisible);
            TestFalse(*FString::Printf(TEXT("%s hidden in Inspect mode (phase=%d)"), Res.Name, int32(Phase)),
                ComputeStartLightsRect(VirtualW, VirtualH, Phase, false, false, /*bInspect=*/true).bVisible);
        }

        // Hidden during Active racing / skipped countdown; AlertBanner becomes eligible cleanly.
        TestFalse(*FString::Printf(TEXT("%s hidden during Active racing"), Res.Name),
            ComputeStartLightsRect(VirtualW, VirtualH, ETourStartPhase::Active, false, false, false).bVisible);
        const FTourHudRect ActiveAlert = ComputeAlertBannerRect(true, true, false, false, false, false, false, false);
        TestTrue(*FString::Printf(TEXT("%s AlertBanner visible during Active racing with zero overlap"), Res.Name),
            ActiveAlert.bVisible &&
            !FStartLightsBox2F{ActiveAlert.X, ActiveAlert.Y, ActiveAlert.W, ActiveAlert.H}.Intersects(StandingsBox) &&
            !FStartLightsBox2F{ActiveAlert.X, ActiveAlert.Y, ActiveAlert.W, ActiveAlert.H}.Intersects(TimingBox) &&
            !FStartLightsBox2F{ActiveAlert.X, ActiveAlert.Y, ActiveAlert.W, ActiveAlert.H}.Intersects(MinimapBox) &&
            !FStartLightsBox2F{ActiveAlert.X, ActiveAlert.Y, ActiveAlert.W, ActiveAlert.H}.Intersects(StripBox));
        TestTrue(*FString::Printf(TEXT("%s AlertBox nominal anchor matches (770, 70, 380, 56)"), Res.Name),
            FMath::IsNearlyEqual(AlertBox.X, AlertBannerX) && FMath::IsNearlyEqual(AlertBox.Y, AlertBannerY));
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
    TestTrue(TEXT("T=10.3s lights-out gantry full opacity"), FMath::IsNearlyEqual(Seq.GoBannerAlpha, 1.f, 0.01f));
    TestTrue(TEXT("Visible at T=10.3s Lights-Out"),
        ComputeStartLightsRect(SafeFrameW, SafeFrameH, Seq.Phase, false, false, false).bVisible);

    AdvanceTo(11.25);
    TestEqual(TEXT("T=11.25s is GoBanner fade"), Seq.Phase, ETourStartPhase::GoBanner);
    TestTrue(TEXT("T=11.25s lights-out gantry fading smoothly"), Seq.GoBannerAlpha > 0.2f && Seq.GoBannerAlpha < 0.8f);
    TestTrue(TEXT("Visible during lights-out fade-out"),
        ComputeStartLightsRect(SafeFrameW, SafeFrameH, Seq.Phase, false, false, false).bVisible);

    AdvanceTo(11.6);
    TestEqual(TEXT("T=11.6s transitions to Active"), Seq.Phase, ETourStartPhase::Active);
    TestEqual(TEXT("T=11.6s lights-out alpha is 0"), Seq.GoBannerAlpha, 0.f);
    TestFalse(TEXT("Hidden cleanly during Active racing"),
        ComputeStartLightsRect(SafeFrameW, SafeFrameH, Seq.Phase, false, false, false).bVisible);

    return true;
}
#endif
