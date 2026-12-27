#include "TourDisplayRadar.h"
#include "../TourDisplay.h"
#include "../TourSettings.h"
#include "../Menu/TourLocalization.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

namespace
{
    TourRadar::FCarPoseInput MakePoseDeg(
        double PosXM, double PosYM, double YawDeg,
        double VelXMps = 0.0, double VelYMps = 0.0,
        double LenM = TourRadar::DefaultCarLengthM,
        double WidM = TourRadar::DefaultCarWidthM)
    {
        const double Rad = FMath::DegreesToRadians(YawDeg);
        TourRadar::FCarPoseInput Pose;
        Pose.WorldPosCm = FVector(PosXM * 100.0, PosYM * 100.0, 50.0);
        Pose.WorldForward = FVector(FMath::Cos(Rad), FMath::Sin(Rad), 0.0);
        Pose.WorldVelCmps = FVector(VelXMps * 100.0, VelYMps * 100.0, 0.0);
        Pose.LengthM = LenM;
        Pose.WidthM = WidM;
        return Pose;
    }

    // Place a rival relative to Focus in Focus's ego-local (ForwardM, RightM, RelYawDeg).
    TourRadar::FCarPoseInput MakeRelativeRival(
        const TourRadar::FCarPoseInput& Focus,
        double ForwardM, double RightM, double RelYawDeg,
        double ClosingSpeedAheadMps = 0.0)
    {
        FVector2D Fwd(Focus.WorldForward.X, Focus.WorldForward.Y);
        Fwd.Normalize();
        const FVector2D Right(-Fwd.Y, Fwd.X);
        const FVector2D PosM = FVector2D(Focus.WorldPosCm.X, Focus.WorldPosCm.Y) * 0.01
            + Fwd * ForwardM + Right * RightM;
        const double FocusYawDeg = FMath::RadiansToDegrees(FMath::Atan2(Fwd.Y, Fwd.X));
        const double RivalYawDeg = FocusYawDeg + RelYawDeg;
        const FVector2D FocusVelMps = FVector2D(Focus.WorldVelCmps.X, Focus.WorldVelCmps.Y) * 0.01;
        const FVector2D RivalVelMps = FocusVelMps + Fwd * ClosingSpeedAheadMps;
        return MakePoseDeg(PosM.X, PosM.Y, RivalYawDeg, RivalVelMps.X, RivalVelMps.Y);
    }

    struct FRadarRect2F
    {
        const TCHAR* Name;
        float X, Y, W, H;
        bool Intersects(const FRadarRect2F& Other) const
        {
            return X < Other.X + Other.W && X + W > Other.X
                && Y < Other.Y + Other.H && Y + H > Other.Y;
        }
    };
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayProximityRadarTest, "UnrealTour.HUD.ProximityRadar",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourDisplayProximityRadarTest::RunTest(const FString&)
{
    using namespace TourRadar;

    // -------------------------------------------------------------------------
    // 1. Arbitrary Heading Car-Local Projection & Relative Yaw (0, 90, -135 deg)
    // -------------------------------------------------------------------------
    const double TestHeadingsDeg[] = {0.0, 90.0, -135.0, 178.0};
    for (double HeadingDeg : TestHeadingsDeg)
    {
        const FCarPoseInput Focus = MakePoseDeg(120.0, -45.0, HeadingDeg, 50.0, 0.0);
        // Rival 12.5 m behind, 3.2 m to the left, yawed +25 deg clockwise relative to Focus.
        const FCarPoseInput RivalL = MakeRelativeRival(Focus, -12.5, -3.2, 25.0);
        double FwdM = 0.0, RightM = 0.0, RelYawRad = 0.0, CloseMps = 0.0;
        ProjectRivalToEgoLocal(Focus, RivalL, FwdM, RightM, RelYawRad, CloseMps);

        TestTrue(*FString::Printf(TEXT("Heading %.0f deg: ForwardM == -12.5"), HeadingDeg),
            FMath::IsNearlyEqual(FwdM, -12.5, 1.e-3));
        TestTrue(*FString::Printf(TEXT("Heading %.0f deg: RightM == -3.2"), HeadingDeg),
            FMath::IsNearlyEqual(RightM, -3.2, 1.e-3));
        TestTrue(*FString::Printf(TEXT("Heading %.0f deg: RelYaw == +25 deg"), HeadingDeg),
            FMath::IsNearlyEqual(FMath::RadiansToDegrees(RelYawRad), 25.0, 1.e-2));

        // Rival 4.0 m ahead, 2.8 m to the right, yawed -30 deg counter-clockwise relative to Focus.
        const FCarPoseInput RivalR = MakeRelativeRival(Focus, 4.0, 2.8, -30.0);
        ProjectRivalToEgoLocal(Focus, RivalR, FwdM, RightM, RelYawRad, CloseMps);
        TestTrue(*FString::Printf(TEXT("Heading %.0f deg: ForwardM == +4.0"), HeadingDeg),
            FMath::IsNearlyEqual(FwdM, 4.0, 1.e-3));
        TestTrue(*FString::Printf(TEXT("Heading %.0f deg: RightM == +2.8"), HeadingDeg),
            FMath::IsNearlyEqual(RightM, 2.8, 1.e-3));
        TestTrue(*FString::Printf(TEXT("Heading %.0f deg: RelYaw == -30 deg"), HeadingDeg),
            FMath::IsNearlyEqual(FMath::RadiansToDegrees(RelYawRad), -30.0, 1.e-2));
    }

    // -------------------------------------------------------------------------
    // 2. Out-of-Range Clean Air -> Completely Hidden (alpha == 0)
    // -------------------------------------------------------------------------
    {
        FRuntimeState State;
        const FCarPoseInput Focus = MakePoseDeg(0.0, 0.0, 0.0, 55.0, 0.0);
        const FCarPoseInput FarRival = MakeRelativeRival(Focus, -40.0, 0.0, 0.0);
        const TArray<FCarPoseInput> Rivals = {FarRival};
        for (int32 I = 0; I < 30; ++I)
        {
            UpdateState(State, 1.f / 60.f, true, Focus, Rivals);
        }
        TestFalse(TEXT("Out-of-range (40 m behind) keeps radar unengaged"), State.bEngaged);
        TestTrue(TEXT("Out-of-range keeps alpha == 0"), FMath::IsNearlyZero(State.Alpha, 1.e-6f));
        TestFalse(TEXT("Out-of-range IsVisible is false"), State.IsVisible());
        TestEqual(TEXT("Out-of-range produces 0 blips"), State.Blips.Num(), 0);
        TestEqual(TEXT("Out-of-range LeftArc None"), State.LeftArc.DisplayTier, EThreatTier::None);
        TestEqual(TEXT("Out-of-range RightArc None"), State.RightArc.DisplayTier, EThreatTier::None);
        TestEqual(TEXT("Out-of-range RearArc None"), State.RearArc.DisplayTier, EThreatTier::None);
    }

    // -------------------------------------------------------------------------
    // 3. Rear Approach (18 m behind -> White / Approaching, visible, no warning arcs)
    // -------------------------------------------------------------------------
    {
        FRuntimeState State;
        const FCarPoseInput Focus = MakePoseDeg(0.0, 0.0, 90.0, 0.0, 50.0);
        const FCarPoseInput Rear18 = MakeRelativeRival(Focus, -18.0, 0.4, 0.0, 1.0);
        const TArray<FCarPoseInput> Rivals = {Rear18};
        for (int32 I = 0; I < 20; ++I)
        {
            UpdateState(State, 1.f / 60.f, true, Focus, Rivals);
        }
        TestTrue(TEXT("18 m behind engages radar"), State.bEngaged);
        TestTrue(TEXT("18 m behind fades to full alpha == 1 after 0.33 s"), FMath::IsNearlyEqual(State.Alpha, 1.f, 1.e-3f));
        TestEqual(TEXT("18 m behind produces 1 blip"), State.Blips.Num(), 1);
        TestEqual(TEXT("18 m behind tier is Approaching (White)"), State.Blips[0].Tier, EThreatTier::Approaching);
        TestEqual(TEXT("18 m behind keeps RearArc inactive"), State.RearArc.Tier, EThreatTier::None);
        TestEqual(TEXT("18 m behind keeps LeftArc inactive"), State.LeftArc.Tier, EThreatTier::None);
        TestEqual(TEXT("18 m behind keeps RightArc inactive"), State.RightArc.Tier, EThreatTier::None);
    }

    // -------------------------------------------------------------------------
    // 4. Closing Rear (7 m behind -> Amber + Rear Amber Arc; and 5.5 m -> Red + Rear Red Arc)
    // -------------------------------------------------------------------------
    {
        FRuntimeState State;
        const FCarPoseInput Focus = MakePoseDeg(0.0, 0.0, -135.0, -35.0, -35.0);
        const FCarPoseInput Rear7 = MakeRelativeRival(Focus, -7.0, 0.2, 0.0, 2.0);
        const TArray<FCarPoseInput> Rivals7 = {Rear7};
        for (int32 I = 0; I < 20; ++I)
        {
            UpdateState(State, 1.f / 60.f, true, Focus, Rivals7);
        }
        TestTrue(TEXT("7 m behind radar visible"), State.IsVisible() && State.Alpha > 0.99f);
        TestEqual(TEXT("7 m behind tier is Closing (Amber)"), State.Blips[0].Tier, EThreatTier::Closing);
        TestEqual(TEXT("7 m behind activates RearArc Closing (Amber)"), State.RearArc.DisplayTier, EThreatTier::Closing);
        TestTrue(TEXT("7 m behind RearArc intensity strong"), State.RearArc.SmoothedIntensity > 0.5f);
        TestEqual(TEXT("7 m behind LeftArc stays None"), State.LeftArc.DisplayTier, EThreatTier::None);
        TestEqual(TEXT("7 m behind RightArc stays None"), State.RightArc.DisplayTier, EThreatTier::None);

        // Escalate to imminent bumper distance (5.5 m center-to-center = ~0.82 m bumper gap -> Red + Rear Red Arc).
        const FCarPoseInput Rear55 = MakeRelativeRival(Focus, -5.5, 0.0, 0.0, 3.0);
        const TArray<FCarPoseInput> Rivals55 = {Rear55};
        for (int32 I = 0; I < 15; ++I)
        {
            UpdateState(State, 1.f / 60.f, true, Focus, Rivals55);
        }
        TestEqual(TEXT("5.5 m behind escalates to Danger (Red)"), State.Blips[0].Tier, EThreatTier::Danger);
        TestEqual(TEXT("5.5 m behind escalates RearArc to Danger (Red)"), State.RearArc.DisplayTier, EThreatTier::Danger);
    }

    // -------------------------------------------------------------------------
    // 5. Left, Right & 3-Wide Simultaneous Side-by-Side Overlap (Red + Independent Arcs)
    // -------------------------------------------------------------------------
    {
        FRuntimeState State;
        const FCarPoseInput Focus = MakePoseDeg(10.0, 20.0, 0.0, 60.0, 0.0);

        // Left side-by-side only.
        const FCarPoseInput LeftCar = MakeRelativeRival(Focus, -0.5, -3.1, 0.0);
        for (int32 I = 0; I < 20; ++I)
        {
            UpdateState(State, 1.f / 60.f, true, Focus, TArray<FCarPoseInput>{LeftCar});
        }
        TestEqual(TEXT("Left side-by-side tier is Danger (Red)"), State.Blips[0].Tier, EThreatTier::Danger);
        TestTrue(TEXT("Left side-by-side flags bSideBySide"), State.Blips[0].bSideBySide);
        TestEqual(TEXT("Left side-by-side activates LeftArc Danger"), State.LeftArc.DisplayTier, EThreatTier::Danger);
        TestEqual(TEXT("Left side-by-side leaves RightArc None"), State.RightArc.DisplayTier, EThreatTier::None);

        // Right side-by-side only (fresh state).
        State.Reset();
        const FCarPoseInput RightCar = MakeRelativeRival(Focus, 0.8, 3.4, 2.0);
        for (int32 I = 0; I < 20; ++I)
        {
            UpdateState(State, 1.f / 60.f, true, Focus, TArray<FCarPoseInput>{RightCar});
        }
        TestEqual(TEXT("Right side-by-side tier is Danger (Red)"), State.Blips[0].Tier, EThreatTier::Danger);
        TestEqual(TEXT("Right side-by-side activates RightArc Danger"), State.RightArc.DisplayTier, EThreatTier::Danger);
        TestEqual(TEXT("Right side-by-side leaves LeftArc None"), State.LeftArc.DisplayTier, EThreatTier::None);

        // 3-wide: simultaneous Left AND Right side-by-side cars -> BOTH arcs independently Red!
        State.Reset();
        const TArray<FCarPoseInput> ThreeWide = {LeftCar, RightCar};
        for (int32 I = 0; I < 20; ++I)
        {
            UpdateState(State, 1.f / 60.f, true, Focus, ThreeWide);
        }
        TestEqual(TEXT("3-wide tracks both rival blips"), State.Blips.Num(), 2);
        TestEqual(TEXT("3-wide blip 0 Danger"), State.Blips[0].Tier, EThreatTier::Danger);
        TestEqual(TEXT("3-wide blip 1 Danger"), State.Blips[1].Tier, EThreatTier::Danger);
        TestEqual(TEXT("3-wide lights LeftArc Danger"), State.LeftArc.DisplayTier, EThreatTier::Danger);
        TestEqual(TEXT("3-wide lights RightArc Danger"), State.RightArc.DisplayTier, EThreatTier::Danger);
        TestTrue(TEXT("3-wide LeftArc & RightArc both intense"),
            State.LeftArc.SmoothedIntensity > 0.7f && State.RightArc.SmoothedIntensity > 0.7f);
    }

    // -------------------------------------------------------------------------
    // 6. Smooth Fade-In / Spatial Hysteresis / Smooth Fade-Out (Zero Flicker)
    // -------------------------------------------------------------------------
    {
        FRuntimeState State;
        const FCarPoseInput Focus = MakePoseDeg(0.0, 0.0, 0.0, 50.0, 0.0);
        const FCarPoseInput JustInside = MakeRelativeRival(Focus, -25.0, 0.0, 0.0);
        const FCarPoseInput InHysteresisBand = MakeRelativeRival(Focus, -27.2, 0.0, 0.0);
        const FCarPoseInput ClearOutside = MakeRelativeRival(Focus, -35.0, 0.0, 0.0);

        // Step 0.09 s (halfway through 0.18 s fade-in): alpha should be mid-ramp (~0.5).
        UpdateState(State, 0.09f, true, Focus, TArray<FCarPoseInput>{JustInside});
        TestTrue(TEXT("Fade-in ramps smoothly (~0.5 at 0.09 s)"),
            State.bEngaged && State.Alpha > 0.35f && State.Alpha < 0.65f);

        // Finish fade-in.
        UpdateState(State, 0.12f, true, Focus, TArray<FCarPoseInput>{JustInside});
        TestTrue(TEXT("Fade-in reaches 1.0 cleanly"), FMath::IsNearlyEqual(State.Alpha, 1.f, 1.e-4f));

        // Hover at 27.2 m (outside 26 m entry, inside 28.5 m hysteresis hold): MUST stay engaged with alpha == 1.0!
        for (int32 I = 0; I < 60; ++I)
        {
            UpdateState(State, 1.f / 60.f, true, Focus, TArray<FCarPoseInput>{InHysteresisBand});
        }
        TestTrue(TEXT("Spatial hysteresis holds radar steady at 27.2 m without flicker"),
            State.bEngaged && FMath::IsNearlyEqual(State.Alpha, 1.f, 1.e-4f));

        // Move cleanly outside (35 m): holds during ReleaseHoldS (0.15 s), then fades smoothly over 0.55 s.
        UpdateState(State, 0.10f, true, Focus, TArray<FCarPoseInput>{ClearOutside});
        TestTrue(TEXT("Brief release hold preserves alpha == 1.0 at 0.10 s"),
            State.bEngaged && FMath::IsNearlyEqual(State.Alpha, 1.f, 1.e-4f));

        // After hold expires + half fade-out (~0.35 s later), alpha is smoothly mid-fade.
        for (int32 I = 0; I < 20; ++I)
        {
            UpdateState(State, 0.018f, true, Focus, TArray<FCarPoseInput>{ClearOutside});
        }
        TestFalse(TEXT("Radar disengages cleanly after hold"), State.bEngaged);
        TestTrue(TEXT("Fade-out is smoothly mid-transition (not instant pop)"),
            State.Alpha > 0.15f && State.Alpha < 0.85f);

        // Complete fade-out to exact 0.0.
        for (int32 I = 0; I < 40; ++I)
        {
            UpdateState(State, 0.02f, true, Focus, TArray<FCarPoseInput>{ClearOutside});
        }
        TestTrue(TEXT("Fade-out settles to exact alpha == 0"), FMath::IsNearlyZero(State.Alpha, 1.e-6f));
        TestFalse(TEXT("Radar completely hidden in clean air"), State.IsVisible());
    }

    // -------------------------------------------------------------------------
    // 7. Visibility Gating, Settings Bilingual Labels & Zero-Overlap Layout Proof
    // -------------------------------------------------------------------------
    {
        using namespace TourHudLayout;
        const FTourHudRect Radar = ComputeRadarRect(true, true, false, false, false, false, false);
        TestTrue(TEXT("Radar visible in active race when enabled"), Radar.bVisible);
        TestFalse(TEXT("Radar hidden when HUD off"), ComputeRadarRect(false, true, false, false, false, false, false).bVisible);
        TestFalse(TEXT("Radar hidden when ProximityRadar setting off"), ComputeRadarRect(true, false, false, false, false, false, false).bVisible);
        TestFalse(TEXT("Radar hidden in Main Menu"), ComputeRadarRect(true, true, true, false, false, false, false).bVisible);
        TestFalse(TEXT("Radar hidden in Settings"), ComputeRadarRect(true, true, false, true, false, false, false).bVisible);
        TestFalse(TEXT("Radar hidden in Pause Menu"), ComputeRadarRect(true, true, false, false, true, false, false).bVisible);
        TestFalse(TEXT("Radar hidden in Post-Race Results"), ComputeRadarRect(true, true, false, false, false, true, false).bVisible);
        TestFalse(TEXT("Radar hidden in Inspect mode"), ComputeRadarRect(true, true, false, false, false, false, true).bVisible);

        // Pairwise zero-overlap verification against ALL simultaneously visible HUD panels.
        const FTourHudRect Order8 = ComputeOrderRect(true, true, 8, false, false, false);
        const FTourHudRect Footer8 = ComputeLeftFooterRect(true, true, 8, true, false, false, false);
        const FTourPerfOverlayRect PerfDet = ComputePerfOverlayRect(SafeFrameW, SafeFrameH,
            TourSettings::EPerfOverlayMode::Detailed, true, true, false, false, false, 8, true);
        const FTourStartLightsRect Lights = ComputeStartLightsRect(SafeFrameW, SafeFrameH,
            TourStart::ETourStartPhase::AllRedHold, false, false, false);
        const FTourHudStripRect Strip = ComputeInstrumentStripRect(SafeFrameW, SafeFrameH, true, false, false, false);

        const FRadarRect2F RadarBox{TEXT("ProximityRadar"), Radar.X, Radar.Y, Radar.W, Radar.H};
        TestTrue(TEXT("Radar centered horizontally on 1600x900 safe frame"),
            FMath::IsNearlyEqual(Radar.X + Radar.W * 0.5f, SafeFrameW * 0.5f, 1.e-3f));
        TestTrue(TEXT("Radar stays strictly inside 1600x900 safe frame"),
            Radar.X >= 0.f && Radar.Y >= 0.f && Radar.X + Radar.W <= SafeFrameW && Radar.Y + Radar.H <= SafeFrameH);
        TestTrue(TEXT("Radar has >= 20 design px clearance above bottom instrument strip"),
            (Strip.Y - (Radar.Y + Radar.H)) / DesignToSlate >= 19.9f);

        const FRadarRect2F OtherPanels[] = {
            {TEXT("Order8"),      Order8.X, Order8.Y, Order8.W, Order8.H},
            {TEXT("LeftFooter"),  Footer8.X, Footer8.Y, Footer8.W, Footer8.H},
            {TEXT("PerfDet"),     PerfDet.X, PerfDet.Y, PerfDet.W, PerfDet.H},
            {TEXT("StartLights"), Lights.X, Lights.Y, Lights.W, Lights.H},
            {TEXT("AlertSlot"),   AlertBannerX, AlertBannerY, AlertBannerW, AlertBannerH},
            {TEXT("Timing"),      TimingX, TimingY, TimingW, TimingH},
            {TEXT("Minimap"),     MinimapX, MinimapY, MinimapW, MinimapH},
            {TEXT("BottomStrip"), Strip.X, Strip.Y, Strip.W, Strip.H},
        };
        for (const FRadarRect2F& Panel : OtherPanels)
        {
            TestFalse(*FString::Printf(TEXT("Zero overlap: ProximityRadar vs %s"), Panel.Name),
                RadarBox.Intersects(Panel));
        }

        // Bilingual EN / zh-CN Settings label verification.
        const ETourLanguage SavedLang = TourLoc::GetLanguage();
        TourLoc::SetLanguage(ETourLanguage::English);
        TestEqual(TEXT("English Settings label"), FString(TourSettings::OptionLabel(TourSettings::ESettingId::ProximityRadar)),
            FString(TEXT("Proximity Radar")));
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        TestEqual(TEXT("Simplified Chinese Settings label"), FString(TourSettings::OptionLabel(TourSettings::ESettingId::ProximityRadar)),
            FString(TEXT("\u8FD1\u8F66\u96F7\u8FBE")));
        TourLoc::SetLanguage(SavedLang);
    }

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
