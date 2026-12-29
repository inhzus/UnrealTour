#include "TourDisplayInternal.h"

namespace TourHudLayout
{
FTourStartLightsRect ComputeStartLightsRect(
    float VirtualW, float VirtualH,
    TourStart::ETourStartPhase Phase,
    bool bInMenu, bool bSettingsOpen, bool bInspect)
{
    FTourStartLightsRect Out;
    if (Phase == TourStart::ETourStartPhase::Active || bInMenu || bSettingsOpen || bInspect)
    {
        return Out;
    }
    if (VirtualW < SafeFrameW || VirtualH < SafeFrameH)
    {
        VirtualW = FMath::Max(VirtualW, SafeFrameW);
        VirtualH = FMath::Max(VirtualH, SafeFrameH);
    }

    Out.X = StartLightsX;
    Out.Y = StartLightsY;
    Out.W = StartLightsW;
    Out.H = StartLightsH;
    Out.bVisible = true;
    return Out;
}
}

namespace TourStartLightsDetail
{
struct FVisualState
{
    bool bVisible = false;
    float Alpha = 0.f;
    int32 PodCount = TourStart::FStartSequenceConfig::TotalRedLights; // 5
    int32 LitCount = 0;
};

static FVisualState EvaluateVisualState(
    const TourStart::FTourStartSequenceState& Seq,
    bool bInMenu, bool bSettingsOpen, bool bInspect,
    const TourCircuitSignals::FLiveCircuitSignalSnapshot* LiveSignals = nullptr)
{
    using TourStart::ETourStartPhase;
    FVisualState Out;
    const bool bUseLive = (LiveSignals != nullptr) && LiveSignals->bValid;
    if (bUseLive && LiveSignals->bInMenuShowcase)
    {
        return Out;
    }

    const ETourStartPhase EffectivePhase = bUseLive ? LiveSignals->StartPhase : Seq.Phase;
    const FTourStartLightsRect R = TourHudLayout::ComputeStartLightsRect(
        TourHudLayout::SafeFrameW, TourHudLayout::SafeFrameH,
        EffectivePhase, bInMenu, bSettingsOpen, bInspect);
    if (!R.bVisible)
    {
        return Out;
    }

    const bool bRedLights = (EffectivePhase == ETourStartPhase::RedLights);
    const bool bAllRed = (EffectivePhase == ETourStartPhase::AllRedHold);
    const bool bLightsOut = (EffectivePhase == ETourStartPhase::GoBanner);

    const float Alpha = bLightsOut ? FMath::Clamp(Seq.GoBannerAlpha, 0.f, 1.f) : 1.f;
    if (Alpha <= 0.01f)
    {
        return Out;
    }

    Out.bVisible = true;
    Out.Alpha = Alpha;
    if (bLightsOut)
    {
        // Pure FIA lights-out style (68d4c4a1): all 5 lenses extinguish synchronously, zero "GO" text.
        Out.LitCount = 0;
    }
    else if (bUseLive)
    {
        Out.LitCount = LiveSignals->bStartHoldActive
            ? FMath::Clamp(int32(LiveSignals->LitRedPods), 0, Out.PodCount)
            : 0;
    }
    else
    {
        Out.LitCount = bAllRed
            ? Out.PodCount
            : bRedLights
                ? FMath::Clamp(Seq.LitRedLights, 0, Out.PodCount)
                : 0;
    }
    return Out;
}
}

namespace TourUI
{
void FPanel::DrawStartLights(const ATourDriver& Car) const
{
    const TourStartLightsDetail::FVisualState State = TourStartLightsDetail::EvaluateVisualState(
        Car.GetStartSequence(), Car.IsInMenu(), Car.IsSettingsOpen(), Car.bInspect,
        &Car.GetLiveCircuitSignals());
    if (!State.bVisible)
    {
        return;
    }

    constexpr float K = TourHudLayout::DesignToSlate;
    constexpr float PanelX = TourHudLayout::StartLightsDesignX; // 750
    constexpr float PanelY = TourHudLayout::StartLightsDesignY; // 32
    constexpr float PanelW = TourHudLayout::StartLightsDesignW; // 420
    constexpr float PanelH = TourHudLayout::StartLightsDesignH; // 96

    // P1.2-C: Fixed-width 420x96 start lights box with strictly bounded pods; redundant FScopedClip pruned.
    // FIA/GT3 broadcast style: at lights-out (GoBanner), all five red lenses extinguish simultaneously
    // with no arcade "GO" text; the dark 5-pod gantry lingers briefly and smoothly fades out via State.Alpha.
    HudBox(PanelX, PanelY, PanelW, PanelH, ScaleAlpha(RaceHud::Surface, State.Alpha), 0);
    HudRuleH(PanelX, PanelY, PanelW, ScaleAlpha(RaceHud::Rule, State.Alpha), 1);

    // Five dark circular sockets centered at x = 804 + 78*i, y = PanelY + 48 (80); socket r=30, lens r=25.
    for (int32 I = 0; I < State.PodCount; ++I)
    {
        const float Cx = (804.f + 78.f * float(I)) * K;
        const float Cy = (PanelY + 48.f) * K;
        CircleFill(Cx, Cy, 30.f * K, ScaleAlpha(RaceHud::Socket, State.Alpha), 1);
        CircleStroke(Cx, Cy, 30.f * K, ScaleAlpha(RaceHud::Rule, State.Alpha), 1.f * K, 36, 2);
        if (I < State.LitCount)
        {
            CircleFill(Cx, Cy, 25.f * K, ScaleAlpha(RaceHud::StartRedLens, State.Alpha), 3);
        }
    }
}
}

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourStartLightsLightsOutTest, "UnrealTour.Display.StartLightsLightsOut",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourStartLightsLightsOutTest::RunTest(const FString&)
{
    using TourStart::ETourStartPhase;
    using TourStart::FTourStartSequenceState;
    using TourStartLightsDetail::EvaluateVisualState;
    using TourStartLightsDetail::FVisualState;

    FTourStartSequenceState Seq;
    Seq.Reset(/*bInEnabled=*/true);

    // Staging: 5 unlit dark sockets at full opacity.
    {
        const FVisualState S = EvaluateVisualState(Seq, false, false, false);
        TestTrue(TEXT("Staging visible"), S.bVisible);
        TestEqual(TEXT("Staging pod count is 5"), S.PodCount, 5);
        TestEqual(TEXT("Staging lit count is 0"), S.LitCount, 0);
        TestTrue(TEXT("Staging full opacity"), FMath::IsNearlyEqual(S.Alpha, 1.f, 0.001f));
    }

    auto AdvanceTo = [&](double TargetS)
    {
        const double Dt = 1.0 / 60.0;
        while (Seq.ElapsedS + 1.e-6 < TargetS)
        {
            Seq.Advance(FMath::Min(Dt, TargetS - Seq.ElapsedS), false);
        }
    };

    // RedLights (T=7.3s): 3 of 5 red lenses illuminated.
    AdvanceTo(7.3);
    {
        const FVisualState S = EvaluateVisualState(Seq, false, false, false);
        TestTrue(TEXT("RedLights visible"), S.bVisible);
        TestEqual(TEXT("RedLights pod count is 5"), S.PodCount, 5);
        TestEqual(TEXT("RedLights 3 lenses lit"), S.LitCount, 3);
        TestTrue(TEXT("RedLights full opacity"), FMath::IsNearlyEqual(S.Alpha, 1.f, 0.001f));
    }

    // AllRedHold (T=9.4s): all 5 red lenses illuminated.
    AdvanceTo(9.4);
    {
        const FVisualState S = EvaluateVisualState(Seq, false, false, false);
        TestTrue(TEXT("AllRedHold visible"), S.bVisible);
        TestEqual(TEXT("AllRedHold pod count is 5"), S.PodCount, 5);
        TestEqual(TEXT("AllRedHold 5 lenses lit"), S.LitCount, 5);
        TestTrue(TEXT("AllRedHold full opacity"), FMath::IsNearlyEqual(S.Alpha, 1.f, 0.001f));
    }

    // Lights-Out hold (T=10.3s, GoBanner phase): all 5 lenses extinguish synchronously, dark gantry lingers at alpha=1.
    AdvanceTo(10.3);
    {
        const FVisualState S = EvaluateVisualState(Seq, false, false, false);
        TestEqual(TEXT("T=10.3s phase is GoBanner"), Seq.Phase, ETourStartPhase::GoBanner);
        TestTrue(TEXT("Lights-Out hold gantry stays visible"), S.bVisible);
        TestEqual(TEXT("Lights-Out hold renders all 5 dark pods"), S.PodCount, 5);
        TestEqual(TEXT("Lights-Out hold extinguishes all 5 red lenses"), S.LitCount, 0);
        TestTrue(TEXT("Lights-Out hold full opacity"), FMath::IsNearlyEqual(S.Alpha, 1.f, 0.01f));
    }

    // Defensive check: even if LitRedLights were non-zero during GoBanner, Lights-Out always draws 0 lit lenses.
    {
        FTourStartSequenceState DirtyGo = Seq;
        DirtyGo.LitRedLights = 5;
        const FVisualState S = EvaluateVisualState(DirtyGo, false, false, false);
        TestTrue(TEXT("Defensive GoBanner visible"), S.bVisible);
        TestEqual(TEXT("Defensive GoBanner forces 0 lit lenses"), S.LitCount, 0);
    }

    // Lights-Out fade (T=11.25s): dark 5-pod gantry smoothly fades out.
    AdvanceTo(11.25);
    {
        const FVisualState S = EvaluateVisualState(Seq, false, false, false);
        TestTrue(TEXT("Lights-Out fade gantry visible"), S.bVisible);
        TestEqual(TEXT("Lights-Out fade renders all 5 dark pods"), S.PodCount, 5);
        TestEqual(TEXT("Lights-Out fade keeps 0 red lenses"), S.LitCount, 0);
        TestTrue(TEXT("Lights-Out fade alpha smoothly decaying"), S.Alpha > 0.2f && S.Alpha < 0.8f);
    }

    // Near-zero alpha cutoff hides gantry cleanly.
    {
        FTourStartSequenceState NearZero = Seq;
        NearZero.GoBannerAlpha = 0.01f;
        TestFalse(TEXT("Alpha <= 0.01 hides gantry"), EvaluateVisualState(NearZero, false, false, false).bVisible);
    }

    // Hidden in Menu, Settings, and Inspect camera during Lights-Out.
    TestFalse(TEXT("Hidden in Menu during Lights-Out"), EvaluateVisualState(Seq, true, false, false).bVisible);
    TestFalse(TEXT("Hidden in Settings during Lights-Out"), EvaluateVisualState(Seq, false, true, false).bVisible);
    TestFalse(TEXT("Hidden in Inspect during Lights-Out"), EvaluateVisualState(Seq, false, false, true).bVisible);

    // Active (T=11.6s): hidden cleanly.
    AdvanceTo(11.6);
    TestFalse(TEXT("Hidden during Active racing"), EvaluateVisualState(Seq, false, false, false).bVisible);

    // Wave 1B LiveCircuitSignals contract alignment (pure FIA lights-out, zero "GO" text):
    {
        TourCircuitSignals::FLiveCircuitSignalSnapshot Live;
        Live.bValid = true;

        Seq.Reset(/*bInEnabled=*/true);
        AdvanceTo(7.3); // RedLights: 3 pods
        Live.StartPhase = ETourStartPhase::RedLights;
        Live.bStartHoldActive = true;
        Live.LitRedPods = 3;
        const FVisualState S3 = EvaluateVisualState(Seq, false, false, false, &Live);
        TestTrue(TEXT("LiveSignals RedLights visible"), S3.bVisible);
        TestEqual(TEXT("LiveSignals RedLights lights 3 pods"), S3.LitCount, 3);

        AdvanceTo(10.3); // GoBanner lights-out: 0 pods even if LitRedPods dirty
        Live.StartPhase = ETourStartPhase::GoBanner;
        Live.bStartHoldActive = false;
        Live.LitRedPods = 5;
        const FVisualState SOut = EvaluateVisualState(Seq, false, false, false, &Live);
        TestTrue(TEXT("LiveSignals Lights-Out stays visible as dark 5-pod gantry"), SOut.bVisible && SOut.PodCount == 5);
        TestEqual(TEXT("LiveSignals Lights-Out strictly extinguishes all 5 red lenses"), SOut.LitCount, 0);

        Live.bInMenuShowcase = true;
        TestFalse(TEXT("LiveSignals MenuShowcase hides start lights"),
            EvaluateVisualState(Seq, false, false, false, &Live).bVisible);
    }

    return true;
}
#endif
