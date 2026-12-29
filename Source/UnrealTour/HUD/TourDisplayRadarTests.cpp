#include "TourDisplayRadar.h"
#include "TourDisplayInternal.h"
#include "TourDisplayPhysicsDebug.h"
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

    bool HasCjkChar(const FString& Text)
    {
        for (TCHAR Ch : Text)
        {
            const uint32 Code = static_cast<uint32>(Ch);
            if ((Code >= 0x4E00 && Code <= 0x9FFF) || (Code >= 0x3400 && Code <= 0x4DBF)
                || (Code >= 0x3000 && Code <= 0x303F) || (Code >= 0xFF00 && Code <= 0xFFEF))
            {
                return true;
            }
        }
        return false;
    }

    bool ColorMatchesHex(const FLinearColor& Actual, uint32 ExpectedHex, float ExpectedAlpha, float AlphaTol = 0.02f)
    {
        const FColor C = Actual.ToFColor(true);
        const uint8 ExpR = uint8((ExpectedHex >> 16) & 0xFF);
        const uint8 ExpG = uint8((ExpectedHex >> 8) & 0xFF);
        const uint8 ExpB = uint8(ExpectedHex & 0xFF);
        return FMath::Abs(int32(C.R) - int32(ExpR)) <= 1
            && FMath::Abs(int32(C.G) - int32(ExpG)) <= 1
            && FMath::Abs(int32(C.B) - int32(ExpB)) <= 1
            && FMath::IsNearlyEqual(Actual.A, ExpectedAlpha, AlphaTol);
    }
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayProximityRadarTest, "UnrealTour.HUD.ProximityRadar",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourDisplayProximityRadarTest::RunTest(const FString&)
{
    using namespace TourRadar;

    // -------------------------------------------------------------------------
    // 1. Arbitrary Heading Car-Local Projection & Relative Yaw (0, 90, -135, 178 deg)
    // -------------------------------------------------------------------------
    const double TestHeadingsDeg[] = {0.0, 90.0, -135.0, 178.0};
    for (double HeadingDeg : TestHeadingsDeg)
    {
        const FCarPoseInput Focus = MakePoseDeg(120.0, -45.0, HeadingDeg, 50.0, 0.0);
        const FCarPoseInput RivalL = MakeRelativeRival(Focus, -12.5, -3.2, 25.0);
        double FwdM = 0.0, RightM = 0.0, RelYawRad = 0.0, CloseMps = 0.0;
        ProjectRivalToEgoLocal(Focus, RivalL, FwdM, RightM, RelYawRad, CloseMps);

        TestTrue(*FString::Printf(TEXT("Heading %.0f deg: ForwardM == -12.5"), HeadingDeg),
            FMath::IsNearlyEqual(FwdM, -12.5, 1.e-3));
        TestTrue(*FString::Printf(TEXT("Heading %.0f deg: RightM == -3.2"), HeadingDeg),
            FMath::IsNearlyEqual(RightM, -3.2, 1.e-3));
        TestTrue(*FString::Printf(TEXT("Heading %.0f deg: RelYaw == +25 deg"), HeadingDeg),
            FMath::IsNearlyEqual(FMath::RadiansToDegrees(RelYawRad), 25.0, 1.e-2));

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
    // 2. Out-of-Range Clean Air -> Completely Hidden (Alpha == 0, Micro-Dock Hidden)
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
        TestTrue(TEXT("Out-of-range resets ClosestRearRightNorm == 0"), FMath::IsNearlyZero(State.ClosestRearRightNorm, 1.e-5f));
    }

    // -------------------------------------------------------------------------
    // 3. Option A Early Approaching Output (10..26 m) on Rear, Left, Right + Bias Norms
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
        TestEqual(TEXT("18 m behind tier is Approaching"), State.Blips[0].Tier, EThreatTier::Approaching);
        TestEqual(TEXT("18 m behind activates subtle RearArc Approaching (Electric Cyan)"), State.RearArc.DisplayTier, EThreatTier::Approaching);
        TestTrue(TEXT("18 m behind RearArc TargetIntensity in [0.35, 0.55]"),
            State.RearArc.TargetIntensity >= 0.35f && State.RearArc.TargetIntensity <= 0.55f);
        TestTrue(TEXT("18 m behind RearArc SmoothedIntensity rises into subtle range"),
            State.RearArc.SmoothedIntensity >= 0.30f && State.RearArc.SmoothedIntensity <= 0.56f);
        TestEqual(TEXT("18 m centered behind keeps LeftArc inactive"), State.LeftArc.Tier, EThreatTier::None);
        TestEqual(TEXT("18 m centered behind keeps RightArc inactive"), State.RightArc.Tier, EThreatTier::None);

        // Front-left & rear-right Approaching flank traffic drive LeftArc/RightArc Approaching + vertical bias norms!
        State.Reset();
        const FCarPoseInput FrontLeft14 = MakeRelativeRival(Focus, +11.0, -7.0, 0.0);  // Dist ~13.04 m -> Approaching
        const FCarPoseInput RearRight15 = MakeRelativeRival(Focus, -11.0, +9.0, 0.0);  // Dist ~14.21 m -> Approaching (LatRatio > 0.68 -> Right flank)
        const TArray<FCarPoseInput> FlankRivals = {FrontLeft14, RearRight15};
        for (int32 I = 0; I < 20; ++I)
        {
            UpdateState(State, 1.f / 60.f, true, Focus, FlankRivals);
        }
        TestEqual(TEXT("Front-left 13 m activates LeftArc Approaching"), State.LeftArc.DisplayTier, EThreatTier::Approaching);
        TestTrue(TEXT("LeftArc Approaching intensity in [0.35, 0.55]"),
            State.LeftArc.TargetIntensity >= 0.35f && State.LeftArc.TargetIntensity <= 0.55f);
        TestTrue(TEXT("Front-left biases ClosestLeftForwardNorm > +0.5"), State.ClosestLeftForwardNorm > 0.5f);

        TestEqual(TEXT("Rear-right 14 m activates RightArc Approaching"), State.RightArc.DisplayTier, EThreatTier::Approaching);
        TestTrue(TEXT("RightArc Approaching intensity in [0.35, 0.55]"),
            State.RightArc.TargetIntensity >= 0.35f && State.RightArc.TargetIntensity <= 0.55f);
        TestTrue(TEXT("Rear-right biases ClosestRightForwardNorm < -0.5"), State.ClosestRightForwardNorm < -0.5f);
    }

    // -------------------------------------------------------------------------
    // 4. Rear Sliding Beacon Mapping & Closing -> Danger Escalation
    // -------------------------------------------------------------------------
    {
        FRuntimeState State;
        const FCarPoseInput Focus = MakePoseDeg(0.0, 0.0, -135.0, -35.0, -35.0);

        // Rear-right rival at (-12 m, +4 m) -> ClosestRearRightNorm == +0.5.
        const FCarPoseInput RearRight = MakeRelativeRival(Focus, -12.0, +4.0, 0.0, 1.0);
        UpdateState(State, 1.f / 60.f, true, Focus, TArray<FCarPoseInput>{RearRight});
        TestTrue(TEXT("Rear-right (-12, +4) maps ClosestRearRightNorm to +0.5"),
            FMath::IsNearlyEqual(State.ClosestRearRightNorm, 0.5f, 0.02f));
        const float BeaconRightX = ComputeRearBeaconCenterDesignX(State.ClosestRearRightNorm, 52.f);
        TestTrue(TEXT("Rear-right beacon X shifts right of 960 inside [640..1280]"),
            BeaconRightX > 960.f + 100.f && BeaconRightX <= RearRailDesignX + RearRailDesignW - 52.f);

        // Rear-left rival at (-12 m, -4 m) on fresh state -> ClosestRearRightNorm == -0.5.
        State.Reset();
        const FCarPoseInput RearLeft = MakeRelativeRival(Focus, -12.0, -4.0, 0.0, 1.0);
        UpdateState(State, 1.f / 60.f, true, Focus, TArray<FCarPoseInput>{RearLeft});
        TestTrue(TEXT("Rear-left (-12, -4) maps ClosestRearRightNorm to -0.5"),
            FMath::IsNearlyEqual(State.ClosestRearRightNorm, -0.5f, 0.02f));
        const float BeaconLeftX = ComputeRearBeaconCenterDesignX(State.ClosestRearRightNorm, 52.f);
        TestTrue(TEXT("Rear-left beacon X shifts left of 960 inside [640..1280]"),
            BeaconLeftX < 960.f - 100.f && BeaconLeftX >= RearRailDesignX + 52.f);

        // Center & clamping bounds checks.
        TestTrue(TEXT("Beacon center maps norm 0.0 -> 960.0"),
            FMath::IsNearlyEqual(ComputeRearBeaconCenterDesignX(0.f, 52.f), 960.f, 1.e-3f));
        TestTrue(TEXT("Beacon clamps norm -2.0 cleanly inside left edge"),
            FMath::IsNearlyEqual(ComputeRearBeaconCenterDesignX(-2.f, 52.f), RearRailDesignX + 52.f, 1.e-3f));
        TestTrue(TEXT("Beacon clamps norm +2.0 cleanly inside right edge"),
            FMath::IsNearlyEqual(ComputeRearBeaconCenterDesignX(+2.f, 52.f), RearRailDesignX + RearRailDesignW - 52.f, 1.e-3f));

        // Closing rear (7 m behind -> Amber + Rear Amber Rail) -> Danger (5.5 m -> Signal Red).
        State.Reset();
        const FCarPoseInput Rear7 = MakeRelativeRival(Focus, -7.0, 0.2, 0.0, 2.0);
        for (int32 I = 0; I < 20; ++I)
        {
            UpdateState(State, 1.f / 60.f, true, Focus, TArray<FCarPoseInput>{Rear7});
        }
        TestTrue(TEXT("7 m behind radar visible"), State.IsVisible() && State.Alpha > 0.99f);
        TestEqual(TEXT("7 m behind tier is Closing (Amber)"), State.Blips[0].Tier, EThreatTier::Closing);
        TestEqual(TEXT("7 m behind activates RearArc Closing (Amber)"), State.RearArc.DisplayTier, EThreatTier::Closing);
        TestTrue(TEXT("7 m behind RearArc intensity strong"), State.RearArc.SmoothedIntensity > 0.5f);
        TestEqual(TEXT("7 m behind LeftArc stays None"), State.LeftArc.DisplayTier, EThreatTier::None);
        TestEqual(TEXT("7 m behind RightArc stays None"), State.RightArc.DisplayTier, EThreatTier::None);

        const FCarPoseInput Rear55 = MakeRelativeRival(Focus, -5.5, 0.0, 0.0, 3.0);
        for (int32 I = 0; I < 15; ++I)
        {
            UpdateState(State, 1.f / 60.f, true, Focus, TArray<FCarPoseInput>{Rear55});
        }
        TestEqual(TEXT("5.5 m behind escalates to Danger (Red)"), State.Blips[0].Tier, EThreatTier::Danger);
        TestEqual(TEXT("5.5 m behind escalates RearArc to Danger (Red)"), State.RearArc.DisplayTier, EThreatTier::Danger);
    }

    // -------------------------------------------------------------------------
    // 5. Left, Right & 3-Wide Simultaneous Side-by-Side Overlap (Red + Independent Rails)
    // -------------------------------------------------------------------------
    {
        FRuntimeState State;
        const FCarPoseInput Focus = MakePoseDeg(10.0, 20.0, 0.0, 60.0, 0.0);

        const FCarPoseInput LeftCar = MakeRelativeRival(Focus, -0.5, -3.1, 0.0);
        for (int32 I = 0; I < 20; ++I)
        {
            UpdateState(State, 1.f / 60.f, true, Focus, TArray<FCarPoseInput>{LeftCar});
        }
        TestEqual(TEXT("Left side-by-side tier is Danger (Red)"), State.Blips[0].Tier, EThreatTier::Danger);
        TestTrue(TEXT("Left side-by-side flags bSideBySide"), State.Blips[0].bSideBySide);
        TestEqual(TEXT("Left side-by-side activates LeftArc Danger"), State.LeftArc.DisplayTier, EThreatTier::Danger);
        TestEqual(TEXT("Left side-by-side leaves RightArc None"), State.RightArc.DisplayTier, EThreatTier::None);

        State.Reset();
        const FCarPoseInput RightCar = MakeRelativeRival(Focus, 0.8, 3.4, 2.0);
        for (int32 I = 0; I < 20; ++I)
        {
            UpdateState(State, 1.f / 60.f, true, Focus, TArray<FCarPoseInput>{RightCar});
        }
        TestEqual(TEXT("Right side-by-side tier is Danger (Red)"), State.Blips[0].Tier, EThreatTier::Danger);
        TestEqual(TEXT("Right side-by-side activates RightArc Danger"), State.RightArc.DisplayTier, EThreatTier::Danger);
        TestEqual(TEXT("Right side-by-side leaves LeftArc None"), State.LeftArc.DisplayTier, EThreatTier::None);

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

        UpdateState(State, 0.09f, true, Focus, TArray<FCarPoseInput>{JustInside});
        TestTrue(TEXT("Fade-in ramps smoothly (~0.5 at 0.09 s)"),
            State.bEngaged && State.Alpha > 0.35f && State.Alpha < 0.65f);

        UpdateState(State, 0.12f, true, Focus, TArray<FCarPoseInput>{JustInside});
        TestTrue(TEXT("Fade-in reaches 1.0 cleanly"), FMath::IsNearlyEqual(State.Alpha, 1.f, 1.e-4f));

        for (int32 I = 0; I < 60; ++I)
        {
            UpdateState(State, 1.f / 60.f, true, Focus, TArray<FCarPoseInput>{InHysteresisBand});
        }
        TestTrue(TEXT("Spatial hysteresis holds radar steady at 27.2 m without flicker"),
            State.bEngaged && FMath::IsNearlyEqual(State.Alpha, 1.f, 1.e-4f));

        UpdateState(State, 0.10f, true, Focus, TArray<FCarPoseInput>{ClearOutside});
        TestTrue(TEXT("Brief release hold preserves alpha == 1.0 at 0.10 s"),
            State.bEngaged && FMath::IsNearlyEqual(State.Alpha, 1.f, 1.e-4f));

        for (int32 I = 0; I < 20; ++I)
        {
            UpdateState(State, 0.018f, true, Focus, TArray<FCarPoseInput>{ClearOutside});
        }
        TestFalse(TEXT("Radar disengages cleanly after hold"), State.bEngaged);
        TestTrue(TEXT("Fade-out is smoothly mid-transition (not instant pop)"),
            State.Alpha > 0.15f && State.Alpha < 0.85f);

        for (int32 I = 0; I < 40; ++I)
        {
            UpdateState(State, 0.02f, true, Focus, TArray<FCarPoseInput>{ClearOutside});
        }
        TestTrue(TEXT("Fade-out settles to exact alpha == 0"), FMath::IsNearlyZero(State.Alpha, 1.e-6f));
        TestFalse(TEXT("Radar completely hidden in clean air"), State.IsVisible());
    }

    // -------------------------------------------------------------------------
    // 7. Option A Color Escalation Contract (Rear vs Left/Right Rails)
    // -------------------------------------------------------------------------
    {
        TestTrue(TEXT("Rear Approaching == Electric Cyan #38BDF8"),
            ColorMatchesHex(ResolveRearRailColor(EThreatTier::Approaching), 0x38BDF8, 1.0f));
        TestTrue(TEXT("Rear Closing == Warm Amber #FFAD2E"),
            ColorMatchesHex(ResolveRearRailColor(EThreatTier::Closing), 0xFFAD2E, 1.0f));
        TestTrue(TEXT("Rear Danger == Signal Red #FF2430"),
            ColorMatchesHex(ResolveRearRailColor(EThreatTier::Danger), 0xFF2430, 1.0f));

        TestTrue(TEXT("Flank Approaching == Ice Blue #7DD3FC @ 45%"),
            ColorMatchesHex(ResolveFlankRailColor(EThreatTier::Approaching), 0x7DD3FC, 0.45f));
        TestTrue(TEXT("Flank Closing == Blind-Spot Amber #FF9F1C"),
            ColorMatchesHex(ResolveFlankRailColor(EThreatTier::Closing), 0xFF9F1C, 1.0f));
        TestTrue(TEXT("Flank Danger == Signal Red #FF2430"),
            ColorMatchesHex(ResolveFlankRailColor(EThreatTier::Danger), 0xFF2430, 1.0f));
    }

    // -------------------------------------------------------------------------
    // 8. Option A Visibility Gating, Exact Geometry, Zero-Overlap Proof & English-Only HUD
    // -------------------------------------------------------------------------
    {
        using namespace TourHudLayout;
        const FOptionALayoutRects OptA = ComputeOptionALayoutRects(true, true, false, false, false, false, false);
        const FTourHudRect Radar = ComputeRadarRect(true, true, false, false, false, false, false);
        TestTrue(TEXT("Radar visible in active race when enabled"), Radar.bVisible && OptA.MicroDock.bVisible);
        TestFalse(TEXT("Radar hidden when HUD off"), ComputeRadarRect(false, true, false, false, false, false, false).bVisible);
        TestFalse(TEXT("Radar hidden when ProximityRadar setting off"), ComputeRadarRect(true, false, false, false, false, false, false).bVisible);
        TestFalse(TEXT("Radar hidden in Main Menu"), ComputeRadarRect(true, true, true, false, false, false, false).bVisible);
        TestFalse(TEXT("Radar hidden in Settings"), ComputeRadarRect(true, true, false, true, false, false, false).bVisible);
        TestFalse(TEXT("Radar hidden in Pause Menu"), ComputeRadarRect(true, true, false, false, true, false, false).bVisible);
        TestFalse(TEXT("Radar hidden in Post-Race Results"), ComputeRadarRect(true, true, false, false, false, true, false).bVisible);
        TestFalse(TEXT("Radar hidden in Inspect mode"), ComputeRadarRect(true, true, false, false, false, false, true).bVisible);

        // Exact 1920x1080 design-coordinate contract checks.
        const FTourHudStripRect Strip = ComputeInstrumentStripRect(SafeFrameW, SafeFrameH, true, false, false, false);
        TestTrue(TEXT("Left rail core exact design rect 488..496, 904..1056 (8x152)"),
            FMath::IsNearlyEqual(OptA.LeftRailCore.X / DesignToSlate, 488.f, 1.e-3f)
            && FMath::IsNearlyEqual(OptA.LeftRailCore.Y / DesignToSlate, 904.f, 1.e-3f)
            && FMath::IsNearlyEqual(OptA.LeftRailCore.W / DesignToSlate, 8.f, 1.e-3f)
            && FMath::IsNearlyEqual(OptA.LeftRailCore.H / DesignToSlate, 152.f, 1.e-3f));
        TestTrue(TEXT("Left rail has exact 4 px trough before InstrumentCluster (x=500)"),
            FMath::IsNearlyEqual((Strip.X - (OptA.LeftRailCore.X + OptA.LeftRailCore.W)) / DesignToSlate, 4.f, 1.e-3f));

        TestTrue(TEXT("Right rail core exact design rect 1424..1432, 904..1056 (8x152)"),
            FMath::IsNearlyEqual(OptA.RightRailCore.X / DesignToSlate, 1424.f, 1.e-3f)
            && FMath::IsNearlyEqual(OptA.RightRailCore.Y / DesignToSlate, 904.f, 1.e-3f)
            && FMath::IsNearlyEqual(OptA.RightRailCore.W / DesignToSlate, 8.f, 1.e-3f)
            && FMath::IsNearlyEqual(OptA.RightRailCore.H / DesignToSlate, 152.f, 1.e-3f));
        TestTrue(TEXT("Right rail has exact 4 px trough after InstrumentCluster (x=1420)"),
            FMath::IsNearlyEqual((OptA.RightRailCore.X - (Strip.X + Strip.W)) / DesignToSlate, 4.f, 1.e-3f));

        TestTrue(TEXT("Rear rail core exact design rect 640..1280, 1060..1068 (640x8)"),
            FMath::IsNearlyEqual(OptA.RearRailCore.X / DesignToSlate, 640.f, 1.e-3f)
            && FMath::IsNearlyEqual(OptA.RearRailCore.Y / DesignToSlate, 1060.f, 1.e-3f)
            && FMath::IsNearlyEqual(OptA.RearRailCore.W / DesignToSlate, 640.f, 1.e-3f)
            && FMath::IsNearlyEqual(OptA.RearRailCore.H / DesignToSlate, 8.f, 1.e-3f));
        TestTrue(TEXT("Rear rail leaves exact 12 px bottom safety margin (1068..1080)"),
            FMath::IsNearlyEqual(DesignRefH - ((OptA.RearRailCore.Y + OptA.RearRailCore.H) / DesignToSlate), 12.f, 1.e-3f));

        TestTrue(TEXT("Micro-Radar dock exact design rect 1448..1560, 904..1056 (112x152 flush with strip)"),
            FMath::IsNearlyEqual(OptA.MicroDock.X / DesignToSlate, 1448.f, 1.e-3f)
            && FMath::IsNearlyEqual(OptA.MicroDock.Y / DesignToSlate, 904.f, 1.e-3f)
            && FMath::IsNearlyEqual(OptA.MicroDock.W / DesignToSlate, 112.f, 1.e-3f)
            && FMath::IsNearlyEqual(OptA.MicroDock.H / DesignToSlate, 152.f, 1.e-3f));

        // Zero obstruction above y=904 across ALL Option A sub-rects.
        const FRadarRect2F OptionARects[] = {
            {TEXT("OptA.LeftRail"),  OptA.LeftRail.X,  OptA.LeftRail.Y,  OptA.LeftRail.W,  OptA.LeftRail.H},
            {TEXT("OptA.RightRail"), OptA.RightRail.X, OptA.RightRail.Y, OptA.RightRail.W, OptA.RightRail.H},
            {TEXT("OptA.RearRail"),  OptA.RearRail.X,  OptA.RearRail.Y,  OptA.RearRail.W,  OptA.RearRail.H},
            {TEXT("OptA.MicroDock"), OptA.MicroDock.X, OptA.MicroDock.Y, OptA.MicroDock.W, OptA.MicroDock.H},
        };
        for (const FRadarRect2F& Sub : OptionARects)
        {
            TestTrue(*FString::Printf(TEXT("%s strictly inside 1600x900 safe frame"), Sub.Name),
                Sub.X >= 0.f && Sub.Y >= 0.f && Sub.X + Sub.W <= SafeFrameW && Sub.Y + Sub.H <= SafeFrameH);
            TestTrue(*FString::Printf(TEXT("%s has ZERO obstruction above y=904"), Sub.Name),
                Sub.Y / DesignToSlate >= StripDesignY - 1.e-3f);
        }

        // Pairwise zero overlap among Option A's own sub-rects.
        for (int32 I = 0; I < UE_ARRAY_COUNT(OptionARects); ++I)
        {
            for (int32 J = I + 1; J < UE_ARRAY_COUNT(OptionARects); ++J)
            {
                TestFalse(*FString::Printf(TEXT("Zero self-overlap: %s vs %s"), OptionARects[I].Name, OptionARects[J].Name),
                    OptionARects[I].Intersects(OptionARects[J]));
            }
        }

        // Pairwise zero-overlap verification across ALL simultaneously visible HUD panels
        // (12-Panel + 4 Option A Radar Gate: including WeatherStrip, TourPhysicsDebug Compact Y=412,
        // SpectateFocusBadge nominal & max 540 px, and max-width TV CAM pill x<=476).
        const FTourHudRect Order8 = ComputeOrderRect(true, true, 8, false, false, false);
        const FTourHudRect Footer8 = ComputeLeftFooterRect(true, true, 8, true, false, false, false);
        const FTourPerfOverlayRect PerfDet = ComputePerfOverlayRect(SafeFrameW, SafeFrameH,
            TourSettings::EPerfOverlayMode::Detailed, true, true, false, false, false, 8, true);
        const FTourStartLightsRect Lights = ComputeStartLightsRect(SafeFrameW, SafeFrameH,
            TourStart::ETourStartPhase::AllRedHold, false, false, false);
        const FTourHudRect SpecBadge = ComputeSpectateFocusBadgeRect(true, true, true, false, false, false, false);
        FTourWeatherRuntimeTelemetry RainWx;
        RainWx.SelectedPreset = ETourWeather::HeavyRain;
        RainWx.CurrentState = ETourResolvedWeatherState::HeavyRain;
        RainWx.TrackWetness = 0.92f;
        RainWx.WaterDepthMm = 2.6f;
        RainWx.bValid = true;
        const FTourHudRect WeatherStrip = TourUI::ComputeWeatherStripRect(true, RainWx, false, false, false);
        TestTrue(TEXT("WeatherStrip visible under HeavyRain"), WeatherStrip.bVisible);
        const TourPhysicsDebug::FPanelRect PhysDebugCompact = TourPhysicsDebug::ComputePanelRect(
            SafeFrameW, SafeFrameH, true, true, false, false, false);
        TestTrue(TEXT("TourPhysicsDebug Compact visible at Y=412"), PhysDebugCompact.bVisible);

        // Max-width SpectateFocusBadge (540 px centered at x=960 -> 690..1230, y=862..896).
        const FRadarRect2F SpecBadgeMax{
            TEXT("SpectateFocusBadgeMax"),
            (960.f - 270.f) * DesignToSlate, SpectateFocusDesignY * DesignToSlate,
            540.f * DesignToSlate, SpectateFocusDesignH * DesignToSlate};
        // Max-width TV CAM pill (x=32..476, y=1022..1056).
        const FRadarRect2F TvCamPillMax{
            TEXT("TvCamPillMax"),
            LeftRailDesignX * DesignToSlate, (StripDesignY + StripDesignH - 34.f) * DesignToSlate,
            444.f * DesignToSlate, 34.f * DesignToSlate};

        const FRadarRect2F OtherPanels[] = {
            {TEXT("StandingsTower"),        Order8.X, Order8.Y, Order8.W, Order8.H},
            {TEXT("LeftFooter"),            Footer8.X, Footer8.Y, Footer8.W, Footer8.H},
            {TEXT("PerfDet"),               PerfDet.X, PerfDet.Y, PerfDet.W, PerfDet.H},
            {TEXT("StartLights"),           Lights.X, Lights.Y, Lights.W, Lights.H},
            {TEXT("AlertSlot"),             AlertBannerX, AlertBannerY, AlertBannerW, AlertBannerH},
            {TEXT("Timing"),                TimingX, TimingY, TimingW, TimingH},
            {TEXT("Minimap"),               MinimapX, MinimapY, MinimapW, MinimapH},
            {TEXT("WeatherStrip"),          WeatherStrip.X, WeatherStrip.Y, WeatherStrip.W, WeatherStrip.H},
            {TEXT("PhysicsDebugCompact"),   PhysDebugCompact.X, PhysDebugCompact.Y, PhysDebugCompact.W, PhysDebugCompact.H},
            {TEXT("InstrumentCluster"),     Strip.X, Strip.Y, Strip.W, Strip.H},
            {TEXT("SpectateFocusBadge"),    SpecBadge.X, SpecBadge.Y, SpecBadge.W, SpecBadge.H},
            SpecBadgeMax,
            TvCamPillMax,
        };
        for (const FRadarRect2F& Sub : OptionARects)
        {
            for (const FRadarRect2F& Panel : OtherPanels)
            {
                TestFalse(*FString::Printf(TEXT("Zero overlap: %s vs %s"), Sub.Name, Panel.Name),
                    Sub.Intersects(Panel));
            }
        }
        // Full pairwise zero-overlap across all simultaneously visible right-rail & top/bottom panels
        // (StartLights vs AlertSlot and SpectateFocusBadge vs SpectateFocusBadgeMax are mutually exclusive).
        for (int32 I = 0; I < UE_ARRAY_COUNT(OtherPanels); ++I)
        {
            for (int32 J = I + 1; J < UE_ARRAY_COUNT(OtherPanels); ++J)
            {
                const bool bMutuallyExclusive =
                    (FCString::Strcmp(OtherPanels[I].Name, TEXT("StartLights")) == 0 && FCString::Strcmp(OtherPanels[J].Name, TEXT("AlertSlot")) == 0)
                    || (FCString::Strcmp(OtherPanels[I].Name, TEXT("SpectateFocusBadge")) == 0 && FCString::Strcmp(OtherPanels[J].Name, TEXT("SpectateFocusBadgeMax")) == 0);
                if (bMutuallyExclusive) continue;
                TestFalse(*FString::Printf(TEXT("12-panel pairwise zero overlap: %s vs %s"), OtherPanels[I].Name, OtherPanels[J].Name),
                    OtherPanels[I].Intersects(OtherPanels[J]));
            }
        }
        // Embedded Left-Wing TireCompound badge 18 px clear of Option A Radar LeftRail (X=500).
        const float TireBadgeLeftDesignX = TourUI::WeatherHud::TireBadgeDesignX;
        const float LeftRailRightDesignX = (OptA.LeftRail.X + OptA.LeftRail.W) / DesignToSlate;
        TestTrue(TEXT("Embedded TireCompound badge is exact 18 px clear of Option A Radar LeftRail"),
            FMath::IsNearlyEqual(TireBadgeLeftDesignX - LeftRailRightDesignX, 18.f, 1.e-3f));

        // Item 549 (Option A): Minimap 28 px Weather/Wind Footer & Left-Wing Damage HUD stay strictly isolated from Option A Proximity Radar.
        const TourUI::FMinimapWindView WindMonza = TourUI::EvaluateMinimapWindView(
            TourTrackRegistry::ETourCircuitId::MonzaGP, RainWx);
        const FRadarRect2F WindFooterSlate{
            TEXT("MinimapWindFooter"),
            WindMonza.FooterRectDesign.X * DesignToSlate, WindMonza.FooterRectDesign.Y * DesignToSlate,
            WindMonza.FooterRectDesign.W * DesignToSlate, WindMonza.FooterRectDesign.H * DesignToSlate};
        const FRadarRect2F DamageChipSlate{
            TEXT("DamageChip"),
            TourUI::DamageHud::ChipDesignX * DesignToSlate, TourUI::DamageHud::ChipDesignY * DesignToSlate,
            TourUI::DamageHud::ChipDesignW * DesignToSlate, TourUI::DamageHud::ChipDesignH * DesignToSlate};
        for (const FRadarRect2F& Sub : OptionARects)
        {
            TestFalse(*FString::Printf(TEXT("Zero overlap: %s vs MinimapWindFooter"), Sub.Name),
                Sub.Intersects(WindFooterSlate));
            TestFalse(*FString::Printf(TEXT("Zero overlap: %s vs DamageChip"), Sub.Name),
                Sub.Intersects(DamageChipSlate));
        }
        TestTrue(TEXT("DamageChip is exact 18 px clear of Option A Radar LeftRail"),
            FMath::IsNearlyEqual(TourUI::DamageHud::ChipDesignX - LeftRailRightDesignX, 18.f, 1.e-3f));

        // Dry-Clear auto-hide check.
        FTourWeatherRuntimeTelemetry DryClearWx;
        DryClearWx.SelectedPreset = ETourWeather::Clear;
        DryClearWx.CurrentState = ETourResolvedWeatherState::Clear;
        DryClearWx.bDynamicActive = false;
        DryClearWx.TrackWetness = 0.f;
        DryClearWx.bValid = true;
        TestFalse(TEXT("WeatherStrip auto-hides on Dry Clear"),
            TourUI::ComputeWeatherStripRect(true, DryClearWx, false, false, false).bVisible);

        // Strictly English-only in-race Micro-Dock label check (ZERO CJK even under zh-CN)
        // + Bilingual Settings label verification.
        const ETourLanguage SavedLang = TourLoc::GetLanguage();
        TourLoc::SetLanguage(ETourLanguage::English);
        TestEqual(TEXT("In-race Micro-Dock header is PROX (EN)"), FString(DockHeaderLabel), FString(TEXT("PROX")));
        TestFalse(TEXT("In-race Micro-Dock header has zero CJK (EN)"), HasCjkChar(DockHeaderLabel));
        TestFalse(TEXT("In-race Micro-Dock range has zero CJK (EN)"), HasCjkChar(DockRangeLabel));
        TestEqual(TEXT("English Settings label"), FString(TourSettings::OptionLabel(TourSettings::ESettingId::ProximityRadar)),
            FString(TEXT("Proximity Radar")));

        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        TestEqual(TEXT("In-race Micro-Dock header stays PROX under zh-CN"), FString(DockHeaderLabel), FString(TEXT("PROX")));
        TestFalse(TEXT("In-race Micro-Dock header has zero CJK under zh-CN"), HasCjkChar(DockHeaderLabel));
        TestFalse(TEXT("In-race Micro-Dock range has zero CJK under zh-CN"), HasCjkChar(DockRangeLabel));
        TestEqual(TEXT("Simplified Chinese Settings label"), FString(TourSettings::OptionLabel(TourSettings::ESettingId::ProximityRadar)),
            FString(TEXT("\u8FD1\u8F66\u96F7\u8FBE")));
        TourLoc::SetLanguage(SavedLang);
    }

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
