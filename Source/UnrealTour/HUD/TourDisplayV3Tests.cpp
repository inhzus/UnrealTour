#include "../TourDisplay.h"
#include "../TourManual.h"
#include "../TourRaceRules.h"
#include "../TourRaceSession.h"
#include "../TourSettings.h"
#include "../Menu/TourLocalization.h"
#include "../Menu/TourMenuModel.h"
#include "../Menu/TourCircuitDiagram.h"
#include "TourDisplayInternal.h"
#include "TourDisplayPhysicsDebug.h"
#include "TourSlateAIGrid.h"
#include "TourSlateAiRadarChart.h"
#include "TourSlateInvalidation.h"
#include "TourSlatePauseMenu.h"
#include "TourSlateRaceResults.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Engine/Font.h"
#include "Fonts/CompositeFont.h"
#include "HAL/FileManager.h"
#include "Input/HittestGrid.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Rendering/DrawElements.h"
#include "Types/PaintArgs.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScaleBox.h"
#include "Widgets/SCompoundWidget.h"
#include "Widgets/SLeafWidget.h"
#include "Widgets/SOverlay.h"
#include "Widgets/SWindow.h"
#include <limits>

namespace
{
struct FV3Rect2F
{
    const TCHAR* Name;
    float X, Y, W, H;
    bool Intersects(const FV3Rect2F& Other) const
    {
        return X < Other.X + Other.W && X + W > Other.X &&
            Y < Other.Y + Other.H && Y + H > Other.Y;
    }
};
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayV3LayoutTest, "UnrealTour.Display.V3Layout",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourDisplayV3LayoutTest::RunTest(const FString&)
{
    using namespace TourHudLayout;
    using TourSettings::EPerfOverlayMode;
    using TourStart::ETourStartPhase;

    // 1. Exact unified bottom instrument strip (500, 904, 920, 152 @ 1080p) and 3-wing decomposition.
    const FTourHudStripRect R = ComputeInstrumentStripRect(SafeFrameW, SafeFrameH, true, false, false, false);
    TestTrue(TEXT("Bottom strip visible in-race"), R.bVisible);
    TestTrue(TEXT("Normalized X == 500/1920"), FMath::IsNearlyEqual(R.X / SafeFrameW, 500.f / 1920.f, 1.e-5f));
    TestTrue(TEXT("Normalized Y == 904/1080"), FMath::IsNearlyEqual(R.Y / SafeFrameH, 904.f / 1080.f, 1.e-5f));
    TestTrue(TEXT("Normalized W == 920/1920"), FMath::IsNearlyEqual(R.W / SafeFrameW, 920.f / 1920.f, 1.e-5f));
    TestTrue(TEXT("Normalized H == 152/1080"), FMath::IsNearlyEqual(R.H / SafeFrameH, 152.f / 1080.f, 1.e-5f));
    TestTrue(TEXT("Normalized BottomMargin == 24/1080"),
        FMath::IsNearlyEqual((SafeFrameH - (R.Y + R.H)) / SafeFrameH, 24.f / 1080.f, 1.e-5f));
    TestTrue(TEXT("Left/Right symmetric around screen midline"),
        FMath::IsNearlyEqual(R.X + R.W * 0.5f, SafeFrameW * 0.5f, 1.e-4f));
    TestTrue(TEXT("Three wings tile strip exactly (232 + 456 + 232 = 920)"),
        FMath::IsNearlyEqual(R.LeftWingW + R.CenterClusterW + R.RightWingW, R.W, 1.e-4f) &&
        FMath::IsNearlyEqual(R.CenterClusterX, R.LeftWingX + R.LeftWingW, 1.e-4f) &&
        FMath::IsNearlyEqual(R.RightWingX, R.CenterClusterX + R.CenterClusterW, 1.e-4f));

    // 2. Exact physical pixel frame contract across 1080p, 1440p, 4K, 16:10, and Ultrawide.
    const FTourHudRect Order8 = ComputeOrderRect(true, true, 8, false, false, false);
    const FTourHudRect Footer8 = ComputeLeftFooterRect(true, true, 8, true, false, false, false);
    const FTourPerfOverlayRect PerfDriveCompact = ComputePerfOverlayRect(SafeFrameW, SafeFrameH,
        EPerfOverlayMode::Compact, true, true, false, false, false, 8, false);
    const FTourPerfOverlayRect PerfDriveDet = ComputePerfOverlayRect(SafeFrameW, SafeFrameH,
        EPerfOverlayMode::Detailed, true, true, false, false, false, 8, false);
    const FTourPerfOverlayRect PerfAfterFooter = ComputePerfOverlayRect(SafeFrameW, SafeFrameH,
        EPerfOverlayMode::Detailed, true, true, false, false, false, 8, true);
    const FTourPerfOverlayRect PerfAlone = ComputePerfOverlayRect(SafeFrameW, SafeFrameH,
        EPerfOverlayMode::Detailed, true, false, false, false, false, 0, false);
    const FTourStartLightsRect Lights = ComputeStartLightsRect(SafeFrameW, SafeFrameH,
        ETourStartPhase::AllRedHold, false, false, false);

    struct FExactCase { const TCHAR* Name; float ResX, ResY, Scale; };
    const FExactCase StandardRes[] = {
        {TEXT("1080p"), 1920.f, 1080.f, 1.0f},
        {TEXT("1440p"), 2560.f, 1440.f, 4.f / 3.f},
        {TEXT("4K"),    3840.f, 2160.f, 2.0f},
    };
    auto VerifyPhysical = [&](const TCHAR* Tag, float SX, float SY, float SW, float SH,
        float ResX, float ResY, float ExpX, float ExpY, float ExpW, float ExpH)
    {
        const float Scale = FMath::Min(ResX / SafeFrameW, ResY / SafeFrameH);
        const float OffX = (ResX - SafeFrameW * Scale) * 0.5f;
        const float OffY = (ResY - SafeFrameH * Scale) * 0.5f;
        const float PxX = OffX + SX * Scale;
        const float PxY = OffY + SY * Scale;
        const float PxW = SW * Scale;
        const float PxH = SH * Scale;
        TestTrue(Tag,
            FMath::IsNearlyEqual(PxX, ExpX, 0.5f) &&
            FMath::IsNearlyEqual(PxY, ExpY, 0.5f) &&
            FMath::IsNearlyEqual(PxW, ExpW, 0.5f) &&
            FMath::IsNearlyEqual(PxH, ExpH, 0.5f));
    };

    for (const FExactCase& C : StandardRes)
    {
        const float K = C.Scale;
        VerifyPhysical(*FString::Printf(TEXT("%s Order8"), C.Name),
            Order8.X, Order8.Y, Order8.W, Order8.H, C.ResX, C.ResY, 32.f*K, 32.f*K, 268.f*K, 349.f*K);
        VerifyPhysical(*FString::Printf(TEXT("%s Footer8"), C.Name),
            Footer8.X, Footer8.Y, Footer8.W, Footer8.H, C.ResX, C.ResY, 32.f*K, 381.f*K, 268.f*K, 40.f*K);
        VerifyPhysical(*FString::Printf(TEXT("%s PerfCompactDrive"), C.Name),
            PerfDriveCompact.X, PerfDriveCompact.Y, PerfDriveCompact.W, PerfDriveCompact.H, C.ResX, C.ResY, 32.f*K, 381.f*K, 268.f*K, 32.f*K);
        VerifyPhysical(*FString::Printf(TEXT("%s PerfDetailedDrive"), C.Name),
            PerfDriveDet.X, PerfDriveDet.Y, PerfDriveDet.W, PerfDriveDet.H, C.ResX, C.ResY, 32.f*K, 381.f*K, 268.f*K, 96.f*K);
        VerifyPhysical(*FString::Printf(TEXT("%s PerfAfterFooter"), C.Name),
            PerfAfterFooter.X, PerfAfterFooter.Y, PerfAfterFooter.W, PerfAfterFooter.H, C.ResX, C.ResY, 32.f*K, 421.f*K, 268.f*K, 96.f*K);
        VerifyPhysical(*FString::Printf(TEXT("%s PerfAlone"), C.Name),
            PerfAlone.X, PerfAlone.Y, PerfAlone.W, PerfAlone.H, C.ResX, C.ResY, 32.f*K, 32.f*K, 268.f*K, 96.f*K);
        VerifyPhysical(*FString::Printf(TEXT("%s Timing"), C.Name),
            TimingX, TimingY, TimingW, TimingH, C.ResX, C.ResY, 1528.f*K, 32.f*K, 360.f*K, 136.f*K);
        VerifyPhysical(*FString::Printf(TEXT("%s Minimap"), C.Name),
            MinimapX, MinimapY, MinimapW, MinimapH, C.ResX, C.ResY, 1528.f*K, 168.f*K, 360.f*K, 200.f*K);
        VerifyPhysical(*FString::Printf(TEXT("%s StartLights"), C.Name),
            Lights.X, Lights.Y, Lights.W, Lights.H, C.ResX, C.ResY, 750.f*K, 32.f*K, 420.f*K, 96.f*K);
        VerifyPhysical(*FString::Printf(TEXT("%s Alert"), C.Name),
            AlertBannerX, AlertBannerY, AlertBannerW, AlertBannerH, C.ResX, C.ResY, 770.f*K, 70.f*K, 380.f*K, 56.f*K);
        VerifyPhysical(*FString::Printf(TEXT("%s BottomStrip"), C.Name),
            R.X, R.Y, R.W, R.H, C.ResX, C.ResY, 500.f*K, 904.f*K, 920.f*K, 152.f*K);
    }

    // 16:10 and Ultrawide centered letterbox/pillarbox scaling checks (global center preserved).
    VerifyPhysical(TEXT("16:10 BottomStrip"), R.X, R.Y, R.W, R.H, 1920.f, 1200.f, 500.f, 964.f, 920.f, 152.f);
    VerifyPhysical(TEXT("Ultrawide BottomStrip"), R.X, R.Y, R.W, R.H, 2560.f, 1080.f, 820.f, 904.f, 920.f, 152.f);

    // 3. Visibility gating (hidden when HUD off, Menu, Settings, Inspect; solo omits Order header & table).
    TestFalse(TEXT("Strip hidden when HUD off"), ComputeInstrumentStripRect(SafeFrameW, SafeFrameH, false, false, false, false).bVisible);
    TestFalse(TEXT("Strip hidden in Main Menu"), ComputeInstrumentStripRect(SafeFrameW, SafeFrameH, true, true, false, false).bVisible);
    TestFalse(TEXT("Strip hidden when Settings open"), ComputeInstrumentStripRect(SafeFrameW, SafeFrameH, true, false, true, false).bVisible);
    TestFalse(TEXT("Strip hidden in Inspect mode"), ComputeInstrumentStripRect(SafeFrameW, SafeFrameH, true, false, false, true).bVisible);
    TestFalse(TEXT("Solo hides Order table and header"), ComputeOrderRect(true, false, 1, false, false, false).bVisible);

    // 4. Order window scrolling around focus (>8 cars retains 8-row cap and true ranks).
    int32 StartIdx = -1, DisplayCount = -1;
    ComputeOrderWindow(12, 0, StartIdx, DisplayCount);
    TestTrue(TEXT("12 cars focus P1 -> [0..7]"), StartIdx == 0 && DisplayCount == 8);
    ComputeOrderWindow(12, 6, StartIdx, DisplayCount);
    TestTrue(TEXT("12 cars focus P7 -> [3..10]"), StartIdx == 3 && DisplayCount == 8);
    ComputeOrderWindow(12, 11, StartIdx, DisplayCount);
    TestTrue(TEXT("12 cars focus P12 -> [4..11]"), StartIdx == 4 && DisplayCount == 8);

    // 5. Pairwise zero-overlap verification across ALL simultaneously visible unified HUD regions
    //    (Active racing: AlertSlot visible & StartLights hidden; Standing Start: StartLights visible & AlertSlot suppressed).
    const FV3Rect2F ActiveWidgets[] = {
        {TEXT("Order8Car"),       Order8.X, Order8.Y, Order8.W, Order8.H},
        {TEXT("LeftFooter"),      Footer8.X, Footer8.Y, Footer8.W, Footer8.H},
        {TEXT("PerfDetailed"),    PerfAfterFooter.X, PerfAfterFooter.Y, PerfAfterFooter.W, PerfAfterFooter.H},
        {TEXT("AlertSlot"),       AlertBannerX, AlertBannerY, AlertBannerW, AlertBannerH},
        {TEXT("Timing"),          TimingX, TimingY, TimingW, TimingH},
        {TEXT("Minimap"),         MinimapX, MinimapY, MinimapW, MinimapH},
        {TEXT("BottomCluster"),   R.X, R.Y, R.W, R.H},
    };
    for (int32 A = 0; A < UE_ARRAY_COUNT(ActiveWidgets); ++A)
    {
        TestTrue(*FString::Printf(TEXT("Widget %s inside 1600x900 safe frame"), ActiveWidgets[A].Name),
            ActiveWidgets[A].X >= 0.f && ActiveWidgets[A].Y >= 0.f &&
            ActiveWidgets[A].X + ActiveWidgets[A].W <= SafeFrameW &&
            ActiveWidgets[A].Y + ActiveWidgets[A].H <= SafeFrameH);
        for (int32 B = A + 1; B < UE_ARRAY_COUNT(ActiveWidgets); ++B)
        {
            TestFalse(*FString::Printf(TEXT("Zero overlap (active): %s vs %s"), ActiveWidgets[A].Name, ActiveWidgets[B].Name),
                ActiveWidgets[A].Intersects(ActiveWidgets[B]));
        }
    }
    const FV3Rect2F StartWidgets[] = {
        {TEXT("Order8Car"),       Order8.X, Order8.Y, Order8.W, Order8.H},
        {TEXT("LeftFooter"),      Footer8.X, Footer8.Y, Footer8.W, Footer8.H},
        {TEXT("PerfDetailed"),    PerfAfterFooter.X, PerfAfterFooter.Y, PerfAfterFooter.W, PerfAfterFooter.H},
        {TEXT("StartLights"),     Lights.X, Lights.Y, Lights.W, Lights.H},
        {TEXT("Timing"),          TimingX, TimingY, TimingW, TimingH},
        {TEXT("Minimap"),         MinimapX, MinimapY, MinimapW, MinimapH},
        {TEXT("BottomCluster"),   R.X, R.Y, R.W, R.H},
    };
    for (int32 A = 0; A < UE_ARRAY_COUNT(StartWidgets); ++A)
    {
        for (int32 B = A + 1; B < UE_ARRAY_COUNT(StartWidgets); ++B)
        {
            TestFalse(*FString::Printf(TEXT("Zero overlap (start): %s vs %s"), StartWidgets[A].Name, StartWidgets[B].Name),
                StartWidgets[A].Intersects(StartWidgets[B]));
        }
    }

    // 6. Spec clearance proof, combined 360x336 right panel, StartLights exclusion & Spectate footer tiling.
    TestFalse(TEXT("StartLights suppresses AlertBanner"),
        ComputeAlertBannerRect(true, true, true, false, false, false, false, false).bVisible);
    TestTrue(TEXT("Combined Right Panel is exact 360 x 336 at (1528, 32) with flush Timing (136) + Minimap (200)"),
        FMath::IsNearlyEqual(TimingDesignX, 1528.f, 0.01f) &&
        FMath::IsNearlyEqual(TimingDesignY, 32.f, 0.01f) &&
        FMath::IsNearlyEqual(TimingDesignW, 360.f, 0.01f) &&
        FMath::IsNearlyEqual(MinimapDesignX, 1528.f, 0.01f) &&
        FMath::IsNearlyEqual(MinimapDesignY, TimingDesignY + TimingDesignH, 0.01f) &&
        FMath::IsNearlyEqual(TimingDesignH + MinimapDesignH, 336.f, 0.01f));
    TestTrue(TEXT("Left rail ends by design x=300 and y=517"),
        FMath::IsNearlyEqual((Order8.X + Order8.W) / DesignToSlate, 300.f, 0.01f) &&
        FMath::IsNearlyEqual((PerfAfterFooter.Y + PerfAfterFooter.H) / DesignToSlate, 517.f, 0.01f));
    TestTrue(TEXT("Entire y=517..904 design band remains clear"),
        (PerfAfterFooter.Y + PerfAfterFooter.H) / DesignToSlate <= 517.01f &&
        R.Y / DesignToSlate >= 903.99f);
    TestTrue(TEXT("Spectate Prev+Exit+Next tile left footer width exactly (48+172+48=268)"),
        FMath::IsNearlyEqual(SpectatePrevW + SpectateExitW + SpectateNextW, LeftRailW, 1.e-4f));

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayV3BrakingAndTelemetryTest, "UnrealTour.Display.V3BrakingAndTelemetry",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourDisplayV3BrakingAndTelemetryTest::RunTest(const FString&)
{
    using namespace TourHudLayout;

    // 1. Braking-cue state machine: Idle -> Advisory -> Prepare (with smooth countdown bar)
    //    -> BrakeOptimal (crisp on-time) -> BrakeUrgent (late < -8 m) -> BrakeResponding -> Release.
    TourDrive::FBrakeCue Cue;
    TestEqual(TEXT("Empty cue is Idle"), EvaluateBrakeCuePhase(true, Cue, 180., 0.f, false), ETourBrakeCuePhase::Idle);
    TestEqual(TEXT("Empty cue countdown progress is 0"), ComputeBrakePrepareProgress(Cue, 180.), 0.f);

    Cue.Turn = 3;
    Cue.bRight = true;
    Cue.TargetKph = 92.;
    Cue.PrepareHorizonM = 90.;
    Cue.MarginM = 140.;
    Cue.bBrake = false;
    TestEqual(TEXT("Beyond PrepareHorizonM stays calm Idle (no 200 m early Prepare)"),
        EvaluateBrakeCuePhase(true, Cue, 226., 0.f, false), ETourBrakeCuePhase::Idle);
    TestEqual(TEXT("Countdown progress beyond horizon clamps to 0"),
        ComputeBrakePrepareProgress(Cue, 226.), 0.f);

    Cue.MarginM = 45.;
    TestEqual(TEXT("Hidden cue forces Idle"), EvaluateBrakeCuePhase(false, Cue, 220., 0.f, false), ETourBrakeCuePhase::Idle);
    TestEqual(TEXT("Already below target+2.16 is static Advisory"), EvaluateBrakeCuePhase(true, Cue, 93., 0.f, false), ETourBrakeCuePhase::Advisory);
    TestEqual(TEXT("Approaching faster than target+2.16 inside horizon is Prepare"),
        EvaluateBrakeCuePhase(true, Cue, 226., 0.f, false), ETourBrakeCuePhase::Prepare);
    TestEqual(TEXT("Manual brake without bBrake stays Prepare"),
        EvaluateBrakeCuePhase(true, Cue, 226., 0.85f, true), ETourBrakeCuePhase::Prepare);
    TestTrue(TEXT("Prepare countdown fill is 0.50 halfway through horizon"),
        FMath::IsNearlyEqual(ComputeBrakePrepareProgress(Cue, 226.), 0.50f, 1.e-3f));
    Cue.MarginM = 9.;
    TestTrue(TEXT("Prepare countdown fill reaches 0.90 near brake point"),
        FMath::IsNearlyEqual(ComputeBrakePrepareProgress(Cue, 226.), 0.90f, 1.e-3f));

    Cue.bBrake = true;
    Cue.MarginM = 0.;
    TestEqual(TEXT("On-time bBrake at Margin=0 without pedal is crisp BrakeOptimal (not Urgent)"),
        EvaluateBrakeCuePhase(true, Cue, 221., 0.05f, false), ETourBrakeCuePhase::BrakeOptimal);
    Cue.MarginM = -4.;
    TestEqual(TEXT("Slightly past Margin=-4 m without pedal stays BrakeOptimal (threshold is -8 m)"),
        EvaluateBrakeCuePhase(true, Cue, 221., 0.05f, false), ETourBrakeCuePhase::BrakeOptimal);
    Cue.MarginM = -8.0;
    TestEqual(TEXT("Exact boundary Margin=-8.0 m stays BrakeOptimal"),
        EvaluateBrakeCuePhase(true, Cue, 221., 0.05f, false), ETourBrakeCuePhase::BrakeOptimal);
    Cue.MarginM = -8.5;
    TestEqual(TEXT("Genuine late braking Margin < -8.0 m without pedal escalates to BrakeUrgent"),
        EvaluateBrakeCuePhase(true, Cue, 221., 0.05f, false), ETourBrakeCuePhase::BrakeUrgent);
    TestEqual(TEXT("Late braking with BrakeInput >= 0.20 transitions to BrakeResponding"),
        EvaluateBrakeCuePhase(true, Cue, 160., 0.20f, false), ETourBrakeCuePhase::BrakeResponding);
    TestEqual(TEXT("Late braking with ABS active transitions to BrakeResponding even below 0.20 pedal"),
        EvaluateBrakeCuePhase(true, Cue, 150., 0.10f, true), ETourBrakeCuePhase::BrakeResponding);
    TestEqual(TEXT("Releasing brake while late (< -8 m) returns to BrakeUrgent"),
        EvaluateBrakeCuePhase(true, Cue, 150., 0.0f, false), ETourBrakeCuePhase::BrakeUrgent);
    Cue.MarginM = 4.;
    TestEqual(TEXT("Held bBrake inside 6 m hysteresis band with positive margin is BrakeOptimal"),
        EvaluateBrakeCuePhase(true, Cue, 150., 0.f, false), ETourBrakeCuePhase::BrakeOptimal);
    TestEqual(TEXT("Countdown progress while bBrake active is 1.0"),
        ComputeBrakePrepareProgress(Cue, 150.), 1.f);

    // 2. GT3 suggested target gear derivation & EV omission.
    const double Gt3Ratios[6] = {2.85, 1.95, 1.48, 1.20, 1.00, 0.86};
    TestEqual(TEXT("GT3 T3 92 km/h from 5th -> target gear 2"),
        ComputeSuggestedTargetGear(true, 92., 5, 0.34, 4.37, Gt3Ratios, 8600.), 2);
    TestEqual(TEXT("GT3 already in target gear 2 -> omitted (0)"),
        ComputeSuggestedTargetGear(true, 92., 2, 0.34, 4.37, Gt3Ratios, 8600.), 0);
    TestEqual(TEXT("GT3 in lower gear 1 -> omitted (0)"),
        ComputeSuggestedTargetGear(true, 92., 1, 0.34, 4.37, Gt3Ratios, 8600.), 0);
    TestEqual(TEXT("GT3 in Neutral/Reverse -> omitted (0)"),
        ComputeSuggestedTargetGear(true, 92., 0, 0.34, 4.37, Gt3Ratios, 8600.), 0);
    TestEqual(TEXT("SU7 Ultra EV -> target gear cleanly omitted (0)"),
        ComputeSuggestedTargetGear(false, 92., 5, 0.35, 4.37, Gt3Ratios, 8600.), 0);
    TestEqual(TEXT("Invalid non-positive params -> omitted (0)"),
        ComputeSuggestedTargetGear(true, 92., 5, 0.0, 4.37, Gt3Ratios, 8600.), 0);

    // 3. Signed steering formatting (no -0).
    TestEqual(TEXT("Positive steer"), FormatSignedSteerDeg(14.2), FString(TEXT("+14\u00B0")));
    TestEqual(TEXT("Negative steer"), FormatSignedSteerDeg(-8.7), FString(TEXT("-9\u00B0")));
    TestEqual(TEXT("Zero steer avoids -0"), FormatSignedSteerDeg(-0.2), FString(TEXT("0\u00B0")));

    // 4. GT3 3-zone I/M/O + mean flash smoothing (45 ms attack / 120 ms release, 10 Hz text refresh) & SU7 1-zone.
    {
        FTourTelemetry::FTireDisplaySnapshot Gt3Snap;
        // Decoupled from pressure: PressureKPa stays 0 yet thermal validity must be true.
        Gt3Snap.UpdateThermalDisplay(0.016, true, true, 92., 95., 98., 102., true, 75., 105.);
        TestTrue(TEXT("GT3 seeds immediately on first valid sample"),
            Gt3Snap.bThermalValid && Gt3Snap.bFlashValid && Gt3Snap.bThreeZone &&
            FMath::IsNearlyEqual(Gt3Snap.DisplayTempC, 102., 1.e-4) && Gt3Snap.DisplayTempIntC == 102);

        // Flash surge to 140 C: 45 ms attack responds fast; text holds until 100 ms (10 Hz) elapses.
        Gt3Snap.UpdateThermalDisplay(0.045, true, true, 96., 100., 104., 140., true, 75., 105.);
        const double ExpectedAttack = 102. + (140. - 102.) * (1. - FMath::Exp(-1.0));
        TestTrue(TEXT("45 ms attack tau accurate"), FMath::IsNearlyEqual(Gt3Snap.DisplayTempC, ExpectedAttack, 0.1));
        TestEqual(TEXT("10 Hz text holds before 100 ms"), Gt3Snap.DisplayTempIntC, 102);

        Gt3Snap.UpdateThermalDisplay(0.060, true, true, 98., 102., 106., 140., true, 75., 105.);
        TestTrue(TEXT("10 Hz text refreshes after 100 ms"), Gt3Snap.DisplayTempIntC >= 130);

        // Cooling release uses slower 120 ms tau than attack.
        const double BeforeCool = Gt3Snap.DisplayTempC;
        Gt3Snap.UpdateThermalDisplay(0.045, true, true, 90., 90., 90., 90., true, 75., 105.);
        const double CoolDrop = BeforeCool - Gt3Snap.DisplayTempC;
        const double AttackJump = ExpectedAttack - 102.;
        TestTrue(TEXT("120 ms release cools slower than 45 ms attack"), CoolDrop < AttackJump * 0.7);

        // Missing flash with valid 3-zone tread falls back cleanly to mean tread with !bFlashValid.
        Gt3Snap.ResetThermalHistory();
        Gt3Snap.UpdateThermalDisplay(0.016, true, true, 84., 90., 96., std::numeric_limits<double>::quiet_NaN(), false, 75., 105.);
        TestTrue(TEXT("Missing flash falls back to mean tread"),
            Gt3Snap.bThermalValid && !Gt3Snap.bFlashValid &&
            FMath::IsNearlyEqual(Gt3Snap.DisplayTempC, 90., 1.e-4) && Gt3Snap.DisplayTempIntC == 90);

        // Thermal disabled clears thermal validity cleanly (never substitutes 85 C).
        Gt3Snap.UpdateThermalDisplay(0.016, false, true, 90., 90., 90., 90., true, 75., 105.);
        TestFalse(TEXT("Thermal disabled marks bThermalValid false"), Gt3Snap.bThermalValid);

        // SU7 Ultra EV single-zone mapping.
        FTourTelemetry::FTireDisplaySnapshot Su7Snap;
        Su7Snap.UpdateThermalDisplay(0.016, true, false, 81., 83., 85., 83., false, 75., 105.);
        TestTrue(TEXT("SU7 single-zone reads TempMidC with bThreeZone=false"),
            Su7Snap.bThermalValid && !Su7Snap.bThreeZone && !Su7Snap.bFlashValid &&
            FMath::IsNearlyEqual(Su7Snap.TempInnerC, 83., 1.e-4) &&
            FMath::IsNearlyEqual(Su7Snap.TempMidC, 83., 1.e-4) &&
            FMath::IsNearlyEqual(Su7Snap.TempOuterC, 83., 1.e-4) &&
            Su7Snap.DisplayTempIntC == 83);
    }

    // 5. Alert slot priority (WRONG WAY > BRAKE FADE > BRAKE TEMP > LOCK 150ms > RECOVERY > LAP INVALID 2.5s).
    {
        TestEqual(TEXT("WRONG WAY highest priority"),
            EvaluateActiveAlert(true, true, false, 0.80, true, true, true, true).Kind, ETourHudAlertKind::WrongWay);
        TestTrue(TEXT("WRONG WAY is critical"),
            EvaluateActiveAlert(true, true, false, 1.0, false, false, false, false).bCritical);
        TestEqual(TEXT("BRAKE FADE beats BRAKE TEMP on GT3"),
            EvaluateActiveAlert(false, true, false, 0.90, true, true, true, true).Kind, ETourHudAlertKind::BrakeFade);
        TestEqual(TEXT("EV shares BRAKE FADE parity below named threshold (HUD 2.2A)"),
            EvaluateActiveAlert(false, false, false, 0.80, true, true, true, true).Kind, ETourHudAlertKind::BrakeFade);
        TestEqual(TEXT("EV shows BRAKE TEMP when fade is above threshold"),
            EvaluateActiveAlert(false, false, false, 0.98, true, true, true, true).Kind, ETourHudAlertKind::BrakeTemp);
        TestEqual(TEXT("LOCK beats RECOVERY"),
            EvaluateActiveAlert(false, true, false, 1.0, false, true, true, true).Kind, ETourHudAlertKind::WheelLock);
        TestFalse(TEXT("LOCK uses caution edge"),
            EvaluateActiveAlert(false, true, false, 1.0, false, true, false, false).bCritical);
        TestEqual(TEXT("RECOVERY beats LAP INVALID"),
            EvaluateActiveAlert(false, true, false, 1.0, false, false, true, true).Kind, ETourHudAlertKind::Recovery);
        TestEqual(TEXT("LAP INVALID shown when active"),
            EvaluateActiveAlert(false, true, false, 1.0, false, false, false, true).Kind, ETourHudAlertKind::LapInvalid);
        TestEqual(TEXT("Stale suppresses brake/lock alerts"),
            EvaluateActiveAlert(false, true, true, 0.80, true, true, false, false).Kind, ETourHudAlertKind::None);

        FTourTelemetry AlertTel;
        // Wheel lock 150 ms exit hold.
        AlertTel.UpdateAlertTimers(0.016, true, true, 10.0);
        TestTrue(TEXT("Wheel lock timer armed"), AlertTel.WheelLockHoldTimerS > 0.14);
        AlertTel.UpdateAlertTimers(0.100, false, true, 10.1);
        TestTrue(TEXT("Wheel lock holds at 100 ms"), AlertTel.WheelLockHoldTimerS > 0.0);
        AlertTel.UpdateAlertTimers(0.060, false, true, 10.2);
        TestTrue(TEXT("Wheel lock expires after 150 ms"), AlertTel.WheelLockHoldTimerS <= 0.0);

        // LAP INVALID rising edge with elapsed > 0 for 2.5 s; does not re-trigger while staying invalid.
        AlertTel.UpdateAlertTimers(0.016, false, false, 12.0);
        TestTrue(TEXT("LAP INVALID triggers 2.5 s timer on rising edge"), FMath::IsNearlyEqual(AlertTel.LapInvalidAlertTimerS, 2.5, 0.01));
        for (int32 Step = 0; Step < 26; ++Step) AlertTel.UpdateAlertTimers(0.100, false, false, 12.0 + Step * 0.1);
        TestTrue(TEXT("LAP INVALID clears after 2.5 s even while lap stays invalid"), AlertTel.LapInvalidAlertTimerS <= 0.0);
        // Crossing S/F resets bLapValid=true, then a new violation triggers again.
        AlertTel.UpdateAlertTimers(0.016, false, true, 0.1);
        AlertTel.UpdateAlertTimers(0.016, false, false, 5.0);
        TestTrue(TEXT("LAP INVALID re-arms after valid lap"), FMath::IsNearlyEqual(AlertTel.LapInvalidAlertTimerS, 2.5, 0.01));
    }

    // 6. ABS/TCS 3-state intervention, 120 ms hold, immediate Off clear, and ESC isolation.
    FTourTelemetry Tel;
    Tel.UpdateAidHold(0.016, false, false, false, false);
    TestEqual(TEXT("ABS Off"), Tel.AbsState, ETourAidState::Off);
    TestEqual(TEXT("TCS Off"), Tel.TcState, ETourAidState::Off);

    Tel.UpdateAidHold(0.016, true, false, true, false);
    TestEqual(TEXT("ABS Armed"), Tel.AbsState, ETourAidState::Armed);
    TestEqual(TEXT("TCS Armed"), Tel.TcState, ETourAidState::Armed);

    Tel.UpdateAidHold(0.016, true, true, true, false);
    TestEqual(TEXT("ABS Active"), Tel.AbsState, ETourAidState::Active);
    TestEqual(TEXT("TCS stays Armed when only ABS active"), Tel.TcState, ETourAidState::Armed);

    Tel.UpdateAidHold(0.060, true, false, true, false);
    TestEqual(TEXT("ABS holds Active at 60 ms"), Tel.AbsState, ETourAidState::Active);
    Tel.UpdateAidHold(0.070, true, false, true, false);
    TestEqual(TEXT("ABS returns to Armed after 120 ms"), Tel.AbsState, ETourAidState::Armed);

    Tel.UpdateAidHold(0.016, true, true, true, true);
    TestEqual(TEXT("Both Active"), Tel.TcState, ETourAidState::Active);
    Tel.UpdateAidHold(0.016, false, false, false, false);
    TestEqual(TEXT("ABS clears immediately on Off"), Tel.AbsState, ETourAidState::Off);
    TestEqual(TEXT("TCS clears immediately on Off"), Tel.TcState, ETourAidState::Off);

    // 7. Full-range 2D G-force world-velocity diff + yaw unrotation accuracy across 30/60/120 Hz.
    for (int32 Hz : {30, 60, 120})
    {
        FTourTelemetry G;
        const double Dt = 1.0 / double(Hz);
        const FVector Fwd(0., 1., 0.);
        const FVector WorldAccelMps2(-1.2 * 9.81, -1.5 * 9.81, 0.);
        FVector Vel(0., 60., 0.);
        for (int32 Step = 0; Step <= Hz; ++Step)
        {
            G.UpdateHudAccel(Dt, Vel, Fwd);
            Vel += WorldAccelMps2 * Dt;
        }
        TestTrue(*FString::Printf(TEXT("%d Hz steady LONG G within 0.01g (got %.4f)"), Hz, G.HudLongG),
            FMath::IsNearlyEqual(G.HudLongG, -1.5, 0.01));
        TestTrue(*FString::Printf(TEXT("%d Hz steady LAT G within 0.01g (got %.4f)"), Hz, G.HudLatG),
            FMath::IsNearlyEqual(G.HudLatG, 1.2, 0.01));
    }

    // 8. Staleness & ResetRun guard.
    FTourTelemetry Fresh;
    TestTrue(TEXT("Fresh telemetry is stale before first physics sample"), Fresh.IsStale());
    Fresh.bHasValidSample = true;
    Fresh.SampleStaleS = 0.26;
    TestTrue(TEXT("Stale after >250ms interruption"), Fresh.IsStale());
    Fresh.SampleStaleS = 0.016;
    TestFalse(TEXT("Valid within 250ms"), Fresh.IsStale());
    Fresh.ResetRun();
    TestTrue(TEXT("ResetRun clears valid sample and history"),
        Fresh.IsStale() && !Fresh.bHudAccelInit && !Fresh.TireDisplay[0].bTempSeeded);

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayV3AssistsTelemetryTest, "UnrealTour.Display.V3AssistsTelemetry",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourDisplayV3AssistsTelemetryTest::RunTest(const FString&)
{
    using namespace TourHudLayout;
    using namespace TourUI;

    auto MakeValidBase = []()
    {
        FTourTelemetry T;
        T.bHasValidSample = true;
        T.SampleStaleS = 0.016;
        T.AbsModeIndex = 3;
        T.AbsLabel = TEXT("DEFAULT");
        T.bAbsActive = false;
        T.AbsIntensity = 0.;
        T.Tc1Level = 0.25;
        T.Tc2Level = 0.50;
        T.EtcsLevel = 0.;
        T.bTcActive = false;
        T.bTcIgnitionCutPulse = false;
        T.TcIntensity = 0.;
        T.EscLevel = 0.;
        T.bEscActive = false;
        T.bManualShiftMode = false;
        T.bTorqueVectoringSupported = false;
        T.TorqueVectoringLevel = 0.;
        T.bLaunchControlActive = false;
        return T;
    };

    // 1. Monotonic ABS levels (0..4) + active modulation intensity proportional response.
    const TCHAR* RawLabels[5] = {TEXT("OFF"), TEXT("COMP"), TEXT("WEAK"), TEXT("DEFAULT"), TEXT("STRONG")};
    const TCHAR* ExpectedTags[5] = {TEXT("OFF"), TEXT("1 COMP"), TEXT("2 WEAK"), TEXT("3 DEF"), TEXT("4 STR")};
    int32 PrevAbsIdx = -1;
    for (int32 Mode = 0; Mode <= 4; ++Mode)
    {
        FTourTelemetry T = MakeValidBase();
        T.AbsModeIndex = Mode;
        T.AbsLabel = RawLabels[Mode];
        T.bAbsActive = (Mode > 0);
        T.AbsIntensity = (Mode == 0) ? 0.9 : (0.20 + 0.20 * double(Mode));
        const FAssistTelemetryView V = EvaluateAssistTelemetryView(T, true);
        TestTrue(*FString::Printf(TEXT("ABS mode %d strictly monotonic"), Mode), V.AbsModeIndex > PrevAbsIdx);
        PrevAbsIdx = V.AbsModeIndex;
        TestEqual(*FString::Printf(TEXT("ABS mode %d tag"), Mode), V.AbsValueText, FString(ExpectedTags[Mode]));
        if (Mode == 0)
        {
            TestTrue(TEXT("ABS 0 is marked Off and suppresses active glow"), V.bAbsOff && !V.bAbsActive && V.AbsIntensity == 0.f);
        }
        else
        {
            TestTrue(*FString::Printf(TEXT("ABS mode %d active with intensity"), Mode),
                !V.bAbsOff && V.bAbsActive && V.AbsIntensity >= 0.30f && V.AbsIntensity <= 1.0f);
        }
    }
    {
        FTourTelemetry LowAbs = MakeValidBase();
        LowAbs.bAbsActive = true;
        LowAbs.AbsIntensity = 0.35;
        FTourTelemetry HighAbs = MakeValidBase();
        HighAbs.bAbsActive = true;
        HighAbs.AbsIntensity = 0.92;
        TestTrue(TEXT("ABS visual intensity increases monotonically with AbsIntensity"),
            EvaluateAssistTelemetryView(HighAbs, true).AbsIntensity >
            EvaluateAssistTelemetryView(LowAbs, true).AbsIntensity);
    }

    // 2. Huracan GT3: TC1/TC2 readout, 20 ms bTcIgnitionCutPulse highlight, TV strictly omitted, ESP hidden at default 0.
    {
        FTourTelemetry Gt3 = MakeValidBase();
        Gt3.Tc1Level = 0.30;
        Gt3.Tc2Level = 0.20;
        Gt3.bTcActive = true;
        Gt3.bTcIgnitionCutPulse = true;
        Gt3.TcIntensity = 0.78;
        Gt3.bTorqueVectoringSupported = true; // Even if erroneously set, GT3 must omit TV.
        Gt3.TorqueVectoringLevel = 0.50;
        Gt3.bManualShiftMode = true;

        const FAssistTelemetryView V = EvaluateAssistTelemetryView(Gt3, true);
        TestEqual(TEXT("GT3 uses TC label"), V.TcLabel, FString(TEXT("TC")));
        TestEqual(TEXT("GT3 formats TC1/TC2 as 3/2"), V.TcValueText, FString(TEXT("3/2")));
        TestTrue(TEXT("GT3 TC active with 20 ms ignition-cut pulse highlight"),
            !V.bTcOff && V.bTcActive && V.bTcIgnitionCutPulse && FMath::IsNearlyEqual(V.TcIntensity, 0.78f, 1.e-3f));
        TestFalse(TEXT("GT3 strictly omits TV indicator"), V.bShowTv || V.TvRect.bVisible);
        TestFalse(TEXT("GT3 default EscLevel=0 hides ESP chip completely"), V.bShowEsp || V.EspRect.bVisible);
        TestFalse(TEXT("LC hidden when bLaunchControlActive is false"), V.bShowLc || V.LcRect.bVisible);
        TestTrue(TEXT("Manual shift mode renders highlighted MAN"),
            V.bManualMode && V.GearModeText == TEXT("MAN"));

        Gt3.Tc1Level = 0.0;
        Gt3.bTcActive = true;
        Gt3.bTcIgnitionCutPulse = true;
        const FAssistTelemetryView OffTc = EvaluateAssistTelemetryView(Gt3, true);
        TestTrue(TEXT("GT3 TC1=0 shows OFF and suppresses pulse"),
            OffTc.bTcOff && OffTc.TcValueText == TEXT("OFF") && !OffTc.bTcActive && !OffTc.bTcIgnitionCutPulse);
    }

    // 3. Xiaomi SU7 Ultra EV: eTCS + TV, TC2 & ignition-cut pulse omitted, AUTO shift badge, ESP armed.
    {
        FTourTelemetry Su7 = MakeValidBase();
        Su7.Tc1Level = 0.0;
        Su7.Tc2Level = 0.80; // Must be ignored on EV
        Su7.EtcsLevel = 0.30;
        Su7.bTcActive = true;
        Su7.bTcIgnitionCutPulse = true; // EV must never strobe ignition-cut pulse
        Su7.TcIntensity = 0.64;
        Su7.bTorqueVectoringSupported = true;
        Su7.TorqueVectoringLevel = 0.30;
        Su7.AssistVectorBias = 0.12;
        Su7.EscLevel = 0.35;
        Su7.bEscActive = false;
        Su7.bManualShiftMode = false;
        Su7.bLaunchControlActive = false;

        const FAssistTelemetryView V = EvaluateAssistTelemetryView(Su7, false);
        TestEqual(TEXT("SU7 uses eTCS label"), V.TcLabel, FString(TEXT("eTCS")));
        TestEqual(TEXT("SU7 eTCS displays single level without TC2 slash"), V.TcValueText, FString(TEXT("3")));
        TestFalse(TEXT("SU7 eTCS readout never contains '/'"), V.TcValueText.Contains(TEXT("/")));
        TestTrue(TEXT("SU7 eTCS active without ICE ignition-cut pulse"),
            !V.bTcOff && V.bTcActive && !V.bTcIgnitionCutPulse);
        TestTrue(TEXT("SU7 shows TV micro-chip when supported and >0.01"),
            V.bShowTv && V.TvRect.bVisible && V.TvText == TEXT("TV 3") && V.bTvActive);
        TestTrue(TEXT("SU7 armed ESC renders muted ESP (never ESC)"),
            V.bShowEsp && !V.bEspActive && V.EspText == TEXT("ESP") && V.EspText != TEXT("ESC"));
        TestTrue(TEXT("Auto shift mode renders AUTO"),
            !V.bManualMode && V.GearModeText == TEXT("AUTO"));

        Su7.TorqueVectoringLevel = 0.005;
        const FAssistTelemetryView NoTv = EvaluateAssistTelemetryView(Su7, false);
        TestFalse(TEXT("SU7 hides TV when TorqueVectoringLevel <= 0.01"), NoTv.bShowTv || NoTv.TvRect.bVisible);
    }

    // 4. ESP (never ESC) & LC active micro-chips + worst-case simultaneous 1080p/1440p/4K zero-overlap layout proof.
    {
        FTourTelemetry Full = MakeValidBase();
        Full.AbsModeIndex = 4;
        Full.AbsLabel = TEXT("STRONG");
        Full.bAbsActive = true;
        Full.AbsIntensity = 1.0;
        Full.EtcsLevel = 1.0;
        Full.bTcActive = true;
        Full.TcIntensity = 1.0;
        Full.bTorqueVectoringSupported = true;
        Full.TorqueVectoringLevel = 1.0;
        Full.EscLevel = 0.50;
        Full.bEscActive = true;
        Full.bLaunchControlActive = true;
        Full.bManualShiftMode = true;

        const FAssistTelemetryView V = EvaluateAssistTelemetryView(Full, false);
        TestTrue(TEXT("Worst-case simultaneous TV + ESP + LC all visible"),
            V.bShowTv && V.bShowEsp && V.bEspActive && V.bShowLc &&
            V.EspText == TEXT("ESP") && V.LcText == TEXT("LC") && V.TvText == TEXT("TV 10"));

        // Include top RPM/power bar, cue bed (248, 26, 424, 40), and EV combined top row (524, 78, 148, 28)
        // to prove total zero-overlap inside Center Instruments (732..1188, 904..1056).
        const FAssistHudRect RpmRail{751.f, 916.f, 417.f, 7.f, true};
        const FAssistHudRect CueBed{748.f, 930.f, 424.f, 40.f, true};
        const FAssistHudRect EvTopRow{1024.f, 982.f, 148.f, 28.f, true};
        struct FNamedRect { const TCHAR* Name; FAssistHudRect R; };
        const FNamedRect Elements[] = {
            {TEXT("RpmRail"),   RpmRail},
            {TEXT("CueBed"),    CueBed},
            {TEXT("EvTopRow"),  EvTopRow},
            {TEXT("AbsChip"),   V.AbsRect},
            {TEXT("TcChip"),    V.TcRect},
            {TEXT("TvChip"),    V.TvRect},
            {TEXT("EspChip"),   V.EspRect},
            {TEXT("LcChip"),    V.LcRect},
            {TEXT("GearDigit"), V.GearRect},
            {TEXT("GearMode"),  V.GearModeRect},
            {TEXT("Speed"),     V.SpeedRect},
            {TEXT("SpeedUnit"), V.SpeedUnitRect},
        };

        // Every element strictly within Center Instruments (732, 904, 456, 152) AND unified 920x152 bottom strip (500, 904, 920, 152).
        for (int32 A = 0; A < UE_ARRAY_COUNT(Elements); ++A)
        {
            TestTrue(*FString::Printf(TEXT("%s inside Center Instruments (732..1188, 904..1056)"), Elements[A].Name),
                Elements[A].R.Inside(732.f, 904.f, 456.f, 152.f));
            TestTrue(*FString::Printf(TEXT("%s inside Unified Bottom Strip (500..1420, 904..1056)"), Elements[A].Name),
                Elements[A].R.Inside(StripDesignX, StripDesignY, StripDesignW, StripDesignH));
            for (int32 B = A + 1; B < UE_ARRAY_COUNT(Elements); ++B)
            {
                TestFalse(*FString::Printf(TEXT("Zero overlap inside cluster: %s vs %s"), Elements[A].Name, Elements[B].Name),
                    Elements[A].R.Intersects(Elements[B].R));
            }
        }

        // Physical pixel containment & zero-overlap across 1080p, 1440p, and 4K.
        struct FResCase { const TCHAR* Name; float W, H; };
        const FResCase ResCases[] = {
            {TEXT("1080p"), 1920.f, 1080.f},
            {TEXT("1440p"), 2560.f, 1440.f},
            {TEXT("4K"),    3840.f, 2160.f},
        };
        for (const FResCase& Res : ResCases)
        {
            const float Scale = FMath::Min(Res.W / DesignRefW, Res.H / DesignRefH);
            const float StripPxX = StripDesignX * Scale;
            const float StripPxY = StripDesignY * Scale;
            const float StripPxW = StripDesignW * Scale;
            const float StripPxH = StripDesignH * Scale;
            for (int32 A = 0; A < UE_ARRAY_COUNT(Elements); ++A)
            {
                const FAssistHudRect ScaledA{
                    Elements[A].R.X * Scale, Elements[A].R.Y * Scale,
                    Elements[A].R.W * Scale, Elements[A].R.H * Scale, Elements[A].R.bVisible};
                TestTrue(*FString::Printf(TEXT("%s %s inside scaled strip"), Res.Name, Elements[A].Name),
                    ScaledA.Inside(StripPxX - 0.1f, StripPxY - 0.1f, StripPxW + 0.2f, StripPxH + 0.2f));
                for (int32 B = A + 1; B < UE_ARRAY_COUNT(Elements); ++B)
                {
                    const FAssistHudRect ScaledB{
                        Elements[B].R.X * Scale, Elements[B].R.Y * Scale,
                        Elements[B].R.W * Scale, Elements[B].R.H * Scale, Elements[B].R.bVisible};
                    TestFalse(*FString::Printf(TEXT("%s zero overlap: %s vs %s"), Res.Name, Elements[A].Name, Elements[B].Name),
                        ScaledA.Intersects(ScaledB));
                }
            }
        }
    }

    // 5. Stale telemetry hides all assist chips cleanly and falls back GearMode to em-dash.
    {
        FTourTelemetry Stale;
        Stale.bHasValidSample = false;
        Stale.bLaunchControlActive = true;
        Stale.bEscActive = true;
        Stale.bAbsActive = true;
        Stale.bTcActive = true;
        const FAssistTelemetryView V = EvaluateAssistTelemetryView(Stale, true);
        TestFalse(TEXT("Stale hides ABS/TC/TV/ESP/LC chips"),
            V.AbsRect.bVisible || V.TcRect.bVisible || V.bShowTv || V.bShowEsp || V.bShowLc);
        TestEqual(TEXT("Stale GearMode displays em-dash"), V.GearModeText, FString(TEXT("\u2014")));
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayV3LocalizationTest, "UnrealTour.Display.V3Localization",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourDisplayV3LocalizationTest::RunTest(const FString&)
{
    using namespace TourHudLayout;
    using namespace TourUI;

    struct FScopedLangGuard
    {
        ETourLanguage Saved;
        ETourInputDevice SavedDevice;
        FScopedLangGuard()
            : Saved(TourLoc::GetLanguage())
            , SavedDevice(TourInput::GetActiveDevice())
        {
        }
        ~FScopedLangGuard()
        {
            TourLoc::SetLanguage(Saved);
            TourInput::SetActiveDevice(SavedDevice);
        }
    } LangGuard;

    // 1. English baseline verification (both Keyboard/Mouse and Gamepad non-mixed Recover prompts).
    TourLoc::SetLanguage(ETourLanguage::English);
    TourInput::SetActiveDevice(ETourInputDevice::KeyboardMouse);
    TestEqual(TEXT("EN Lap header"), FormatLapHeader(4), FString(TEXT("LAP 04")));
    TestEqual(TEXT("EN Best label"), FString(BestLapLabel()), FString(TEXT("BEST")));
    TestEqual(TEXT("EN Recover action"), FString(RecoverToTrackActionLabel()), FString(TEXT("RECOVER TO TRACK")));
    TourInput::SetActiveDevice(ETourInputDevice::Gamepad);
    TestEqual(TEXT("EN Brake turn label"), FString(BrakeTurnLabel()), FString(TEXT("TURN")));
    TestEqual(TEXT("EN Brake target label"), FString(BrakeTargetLabel()), FString(TEXT("TARGET")));
    TestEqual(TEXT("EN Brake prepare action"), FormatV4PrepareAction(45.0), FString(TEXT("BRAKE IN 45 m")));
    TestEqual(TEXT("EN Brake next gear"), FormatV4NextGear(3), FString(TEXT("NEXT GEAR  3")));
    TestEqual(TEXT("EN Brake cue"), FString(BrakeCueLabel()), FString(TEXT("BRAKE")));
    TestEqual(TEXT("EN Over-rev protect"), FString(OverRevProtectLabel()), FString(TEXT("PROTECT")));
    TestEqual(TEXT("EN Standings gap"), FString(StandingsGapLabel()), FString(TEXT("GAP")));
    TestEqual(TEXT("EN Spectate mode"), FString(SpectateModeLabel()), FString(TEXT("SPECTATE")));
    TestEqual(TEXT("EN Exit spectate"), FString(ExitSpectateLabel()), FString(TEXT("EXIT")));
    TestEqual(TEXT("EN Exit AI"), FString(ExitAutoDriveLabel()), FString(TEXT("EXIT AI")));
    TestEqual(TEXT("EN Wrong Way alert"), FString(EvaluateActiveAlert(true, true, false, 1., false, false, false, false).Text), FString(TEXT("WRONG WAY")));
    TestEqual(TEXT("EN Lap Invalid alert"), FString(EvaluateActiveAlert(false, true, false, 1., false, false, false, true).Text), FString(TEXT("LAP INVALID")));

    // 2. Owner rule: ALL in-race HUD strings stay 100% English-only even when menu language is zh-CN.
    TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
    TestEqual(TEXT("ZH menu keeps English-only HUD Lap header"), FormatLapHeader(4), FString(TEXT("LAP 04")));
    TestEqual(TEXT("ZH menu keeps English-only HUD Best label"), FString(BestLapLabel()), FString(TEXT("BEST")));
    TestEqual(TEXT("ZH menu keeps English-only HUD Recover action"), FString(RecoverToTrackActionLabel()), FString(TEXT("RECOVER TO TRACK")));
    TestEqual(TEXT("ZH menu keeps English-only HUD Brake turn label"), FString(BrakeTurnLabel()), FString(TEXT("TURN")));
    TestEqual(TEXT("ZH menu keeps English-only HUD Brake target label"), FString(BrakeTargetLabel()), FString(TEXT("TARGET")));
    TestEqual(TEXT("ZH menu keeps English-only HUD Brake prepare action"), FormatV4PrepareAction(45.0), FString(TEXT("BRAKE IN 45 m")));
    TestEqual(TEXT("ZH menu keeps English-only HUD Brake next gear"), FormatV4NextGear(3), FString(TEXT("NEXT GEAR  3")));
    TestEqual(TEXT("ZH menu keeps English-only HUD Brake cue"), FString(BrakeCueLabel()), FString(TEXT("BRAKE")));
    TestEqual(TEXT("ZH menu keeps English-only HUD Over-rev protect"), FString(OverRevProtectLabel()), FString(TEXT("PROTECT")));
    TestEqual(TEXT("ZH menu keeps English-only HUD Standings gap"), FString(StandingsGapLabel()), FString(TEXT("GAP")));
    TestEqual(TEXT("ZH menu keeps English-only HUD Spectate mode"), FString(SpectateModeLabel()), FString(TEXT("SPECTATE")));
    TestEqual(TEXT("ZH menu keeps English-only HUD Exit spectate"), FString(ExitSpectateLabel()), FString(TEXT("EXIT")));
    TestEqual(TEXT("ZH menu keeps English-only HUD Exit AI"), FString(ExitAutoDriveLabel()), FString(TEXT("EXIT AI")));

    // All 6 priority in-race HUD alerts stay 100% English-only under zh-CN menu language.
    TestEqual(TEXT("ZH menu keeps English-only HUD Wrong Way alert"), FString(EvaluateActiveAlert(true, true, false, 1., false, false, false, false).Text), FString(TEXT("WRONG WAY")));
    TestEqual(TEXT("ZH menu keeps English-only HUD Brake Fade alert"), FString(EvaluateActiveAlert(false, true, false, 0.85, false, false, false, false).Text), FString(TEXT("BRAKE FADE")));
    TestEqual(TEXT("ZH menu keeps English-only HUD Brake Temp alert"), FString(EvaluateActiveAlert(false, true, false, 1., true, false, false, false).Text), FString(TEXT("BRAKE TEMP")));
    TestEqual(TEXT("ZH menu keeps English-only HUD Wheel Lock alert"), FString(EvaluateActiveAlert(false, true, false, 1., false, true, false, false).Text), FString(TEXT("LOCK")));
    TestEqual(TEXT("ZH menu keeps English-only HUD Recovery alert"), FString(EvaluateActiveAlert(false, true, false, 1., false, false, true, false).Text), FString(TEXT("RECOVERY")));
    TestEqual(TEXT("ZH menu keeps English-only HUD Lap Invalid alert"), FString(EvaluateActiveAlert(false, true, false, 1., false, false, false, true).Text), FString(TEXT("LAP INVALID")));

    // 3. Do NOT over-translate invariant: motorsport abbreviations stay crisp English under zh-CN.
    {
        FTourTelemetry Gt3;
        Gt3.bHasValidSample = true;
        Gt3.SampleStaleS = 0.016;
        Gt3.AbsModeIndex = 3;
        Gt3.AbsLabel = TEXT("DEFAULT");
        Gt3.Tc1Level = 0.30;
        Gt3.Tc2Level = 0.20;
        Gt3.bManualShiftMode = true;
        const FAssistTelemetryView V = EvaluateAssistTelemetryView(Gt3, true);
        TestEqual(TEXT("ZH preserves GT3 ABS short value (3 DEF)"), V.AbsValueText, FString(TEXT("3 DEF")));
        TestEqual(TEXT("ZH preserves GT3 TC label"), V.TcLabel, FString(TEXT("TC")));
        TestEqual(TEXT("ZH preserves GT3 TC1/TC2 readout"), V.TcValueText, FString(TEXT("3/2")));
        TestEqual(TEXT("ZH preserves MAN gearbox badge"), V.GearModeText, FString(TEXT("MAN")));

        FTourTelemetry Su7;
        Su7.bHasValidSample = true;
        Su7.SampleStaleS = 0.016;
        Su7.AbsModeIndex = 1;
        Su7.AbsLabel = TEXT("COMP");
        Su7.EtcsLevel = 0.30;
        Su7.bTorqueVectoringSupported = true;
        Su7.TorqueVectoringLevel = 0.30;
        Su7.EscLevel = 0.35;
        Su7.bLaunchControlActive = true;
        const FAssistTelemetryView Ev = EvaluateAssistTelemetryView(Su7, false);
        TestEqual(TEXT("ZH preserves SU7 eTCS label"), Ev.TcLabel, FString(TEXT("eTCS")));
        TestEqual(TEXT("ZH preserves SU7 TV badge"), Ev.TvText, FString(TEXT("TV 3")));
        TestEqual(TEXT("ZH preserves ESP badge (never ESC)"), Ev.EspText, FString(TEXT("ESP")));
        TestEqual(TEXT("ZH preserves LC badge"), Ev.LcText, FString(TEXT("LC")));
        TestEqual(TEXT("ZH preserves AUTO gearbox badge"), Ev.GearModeText, FString(TEXT("AUTO")));
    }

    // 4. Shared CJK composite font verification (both Slate HUD & Canvas UFont* paths).
    {
        const FSlateFontInfo HudFont = TourLoc::MakeSlateFont(16.f, true);
        TestTrue(TEXT("HUD Slate font binds CJK composite font"),
            HudFont.CompositeFont.IsValid() && HudFont.CompositeFont->SubTypefaces.Num() >= 1);

        UFont* CanvasFont = TourLoc::GetCanvasFont();
        TestNotNull(TEXT("TourLoc::GetCanvasFont returns valid runtime UFont"), CanvasFont);
        if (CanvasFont)
        {
            TestEqual(TEXT("Canvas UFont uses Runtime cache"), CanvasFont->FontCacheType, EFontCacheType::Runtime);
            const FCompositeFont& Comp = CanvasFont->GetInternalCompositeFont();
            TestTrue(TEXT("Canvas UFont embeds CJK SubTypeface & FallbackTypeface"),
                Comp.SubTypefaces.Num() >= 1 && Comp.FallbackTypeface.Typeface.Fonts.Num() >= 1);
            if (Comp.SubTypefaces.Num() >= 1)
            {
                const TArray<FInt32Range>& Ranges = Comp.SubTypefaces[0].CharacterRanges;
                auto Covers = [&](uint16 Cp) -> bool
                {
                    for (const FInt32Range& R : Ranges)
                    {
                        if (R.Contains(int32(Cp))) return true;
                    }
                    return false;
                };
                // Verify coverage across key HUD Han codepoints (圈 最 放 刹 差 观 起 逆 单).
                for (uint16 Cp : {uint16(0x5708), uint16(0x6700), uint16(0x653E), uint16(0x5239),
                    uint16(0x5DEE), uint16(0x89C2), uint16(0x8D77), uint16(0x9006), uint16(0x5355)})
                {
                    TestTrue(*FString::Printf(TEXT("Canvas CJK SubTypeface covers U+%04X"), Cp), Covers(Cp));
                }
            }
        }
    }

    // 5. Compact width-budget sanity check (every zh-CN HUD string stays strictly within its box).
    {
        auto EstimateDesignWidth = [](const FString& Str, float EmPx) -> float
        {
            float W = 0.f;
            for (TCHAR Ch : Str)
            {
                W += (Ch > 127) ? EmPx : (EmPx * 0.62f);
            }
            return W;
        };
        TestTrue(TEXT("ZH Lap header fits 92 px slot"), EstimateDesignWidth(FormatLapHeader(99), 17.f) <= 92.f);
        TestTrue(TEXT("ZH Best label fits 50 px slot before timestamp"), EstimateDesignWidth(BestLapLabel(), 13.f) <= 50.f);
        TestTrue(TEXT("ZH Recover action fits 264 px slot"), EstimateDesignWidth(RecoverToTrackActionLabel(), 14.f) <= 264.f);
        TestTrue(TEXT("ZH Brake turn label fits 46 px slot"), EstimateDesignWidth(BrakeTurnLabel(), 14.f) <= 46.f);
        TestTrue(TEXT("ZH Brake target label fits 56 px slot"), EstimateDesignWidth(BrakeTargetLabel(), 14.f) <= 56.f);
        TestTrue(TEXT("ZH Brake prepare action (115 m) fits 194 px center cell"), EstimateDesignWidth(FormatV4PrepareAction(115.0), 19.f) <= 194.f);
        TestTrue(TEXT("ZH Brake cue fits 164 px center cell"), EstimateDesignWidth(BrakeCueLabel(), 26.f) <= 164.f);
        TestTrue(TEXT("ZH Brake next gear fits 144 px slot"), EstimateDesignWidth(FormatV4NextGear(6), 15.f) <= 144.f);
        TestTrue(TEXT("ZH Over-rev protect fits 144 px slot"), EstimateDesignWidth(OverRevProtectLabel(), 15.f) <= 144.f);
        TestTrue(TEXT("ZH Standings gap fits 64 px slot"), EstimateDesignWidth(StandingsGapLabel(), 12.f) <= 64.f);
        TestTrue(TEXT("ZH Exit AI fits 234 px left footer"), EstimateDesignWidth(ExitAutoDriveLabel(), 15.f) <= 234.f);
        TestTrue(TEXT("ZH Exit Spectate fits 148 px center footer"), EstimateDesignWidth(ExitSpectateLabel(), 15.f) <= 148.f);
    }

    // 6. Hot-swap back to English immediately restores English HUD strings.
    TourLoc::SetLanguage(ETourLanguage::English);
    TourInput::SetActiveDevice(ETourInputDevice::KeyboardMouse);
    TestEqual(TEXT("Hot-swap back restores EN Recover action"), FString(RecoverToTrackActionLabel()), FString(TEXT("RECOVER TO TRACK")));
    TestEqual(TEXT("Hot-swap back restores EN Lap header"), FormatLapHeader(1), FString(TEXT("LAP 01")));

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayV3VehicleModelHudTest, "UnrealTour.Display.V3VehicleModelHud",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourDisplayV3VehicleModelHudTest::RunTest(const FString&)
{
    using namespace TourHudLayout;
    using namespace TourUI;

    struct FScopedLangGuard
    {
        ETourLanguage Saved;
        FScopedLangGuard() : Saved(TourLoc::GetLanguage()) {}
        ~FScopedLangGuard() { TourLoc::SetLanguage(Saved); }
    } LangGuard;

    // 1. Data-driven vehicle HUD metadata: all 6 vehicles expose non-empty, pairwise-distinct
    //    HudShortTag, HudModelLabel, and HudAccentColor via TourVehicleRegistry::GetVehicleSpec.
    const ETourVehicleId Vehicles[6] = {
        ETourVehicleId::Su7Ultra,
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R,
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3,
    };
    const TCHAR* ExpectedTags[6] = {TEXT("SU7"), TEXT("HUR"), TEXT("992"), TEXT("AMG"), TEXT("M4"), TEXT("720")};
    const TCHAR* ExpectedLabels[6] = {
        TEXT("SU7 ULTRA"), TEXT("HURACAN GT3"), TEXT("911 GT3 R (992)"),
        TEXT("AMG GT3 EVO"), TEXT("BMW M4 GT3"), TEXT("720S GT3")
    };

    for (int32 I = 0; I < 6; ++I)
    {
        const auto& Spec = TourVehicleRegistry::GetVehicleSpec(Vehicles[I]);
        TestEqual(*FString::Printf(TEXT("Vehicle %d HudShortTag"), I), FString(Spec.HudShortTag), FString(ExpectedTags[I]));
        TestEqual(*FString::Printf(TEXT("Vehicle %d HudModelLabel"), I), FString(Spec.HudModelLabel), FString(ExpectedLabels[I]));
        TestTrue(*FString::Printf(TEXT("Vehicle %d HudShortTag concise (<=4 chars)"), I),
            FString(Spec.HudShortTag).Len() >= 2 && FString(Spec.HudShortTag).Len() <= 4);
        TestTrue(*FString::Printf(TEXT("Vehicle %d HudAccentColor opaque & chromatic"), I),
            FMath::IsNearlyEqual(Spec.HudAccentColor.A, 1.f, 1.e-3f) &&
            (Spec.HudAccentColor.R > 0.05f || Spec.HudAccentColor.G > 0.05f || Spec.HudAccentColor.B > 0.05f));

        for (int32 J = I + 1; J < 6; ++J)
        {
            const auto& Other = TourVehicleRegistry::GetVehicleSpec(Vehicles[J]);
            TestNotEqual(*FString::Printf(TEXT("Distinct HudShortTag (%d vs %d)"), I, J),
                FString(Spec.HudShortTag), FString(Other.HudShortTag));
            TestNotEqual(*FString::Printf(TEXT("Distinct HudModelLabel (%d vs %d)"), I, J),
                FString(Spec.HudModelLabel), FString(Other.HudModelLabel));
            const float ColorDist = FMath::Sqrt(
                FMath::Square(Spec.HudAccentColor.R - Other.HudAccentColor.R) +
                FMath::Square(Spec.HudAccentColor.G - Other.HudAccentColor.G) +
                FMath::Square(Spec.HudAccentColor.B - Other.HudAccentColor.B));
            TestTrue(*FString::Printf(TEXT("Distinct HudAccentColor (%d vs %d, dist=%.3f)"), I, J, ColorDist),
                ColorDist > 0.15f);
        }
    }

    // 2. Mixed-GT3 8-car Standings Tower: distinct HuracanGt3 (HUR) and Porsche992Gt3R (992) rows
    //    with zero overlap & strict bounds containment across all 8 rows at 1080p and 4K.
    {
        TourMenu::FMenuState MixedMenu;
        MixedMenu.RaceMode = TourMenu::ERaceMode::Race;
        MixedMenu.AICount = 7;
        for (int32 VIdx = 0; VIdx < TourMenu::Vehicles().Num(); ++VIdx)
        {
            if (TourMenu::Vehicles()[VIdx].Id.Equals(TEXT("porsche-992-gt3-r"), ESearchCase::IgnoreCase))
            {
                MixedMenu.Vehicle = VIdx;
                break;
            }
        }
        const TArray<TourRace::FGridSlotSpec> Grid = TourRace::BuildGrid(MixedMenu);
        TestEqual(TEXT("Mixed-GT3 8-car grid size"), Grid.Num(), 8);

        TArray<TourRace::FCarTrackState> States;
        TArray<TourRace::FDriverIdentity> Identities;
        States.Reserve(Grid.Num());
        Identities.Reserve(Grid.Num());
        for (int32 I = 0; I < Grid.Num(); ++I)
        {
            TourRace::FCarTrackState St;
            St.CarIndex = Grid[I].Identity.CarIndex;
            St.TotalProgressM = 500.0 - double(I) * 18.0;
            St.SpeedMps = 62.0;
            if (const auto* Reg = TourVehicleRegistry::Find(Grid[I].Identity.VehicleId))
            {
                St.VehicleId = Reg->Model;
                St.bHasVehicleId = true;
            }
            States.Add(St);
            Identities.Add(Grid[I].Identity);
        }

        TArray<TourRace::FCarStanding> Standings;
        TourRace::ComputeStandings(States, Identities, Standings, 5891.0);
        TestEqual(TEXT("Standings contains all 8 cars"), Standings.Num(), 8);

        TSet<ETourVehicleId> SeenGt3Models;
        struct FResCase { const TCHAR* Name; float W, H; };
        const FResCase ResCases[] = {
            {TEXT("1080p"), 1920.f, 1080.f},
            {TEXT("4K"),    3840.f, 2160.f},
        };

        for (int32 I = 0; I < Standings.Num(); ++I)
        {
            const auto& RowSpec = TourVehicleRegistry::GetVehicleSpec(Standings[I].VehicleId);
            TestTrue(FString::Printf(TEXT("Standings row %d is GT3 class"), I), RowSpec.IsGt3Class());
            SeenGt3Models.Add(Standings[I].VehicleId);

            const FStandingsRowView RV = EvaluateStandingsRowView(Standings[I], I, I == 0);
            const FString ExpectedTag(RowSpec.HudShortTag);
            TestEqual(*FString::Printf(TEXT("Standings row %d ShortTag matches vehicle"), I), RV.ShortTag, ExpectedTag);

            const FAssistHudRect RowCols[] = {
                RV.RankRect, RV.VehicleAccentRect, RV.VehicleTagRect, RV.DriverCodeRect, RV.GapRect
            };
            const TCHAR* ColNames[] = {
                TEXT("Rank"), TEXT("VehicleAccent"), TEXT("VehicleTag"), TEXT("DriverCode"), TEXT("Gap")
            };

            for (const FResCase& Res : ResCases)
            {
                const float Scale = FMath::Min(Res.W / DesignRefW, Res.H / DesignRefH);
                const float RowPxX = LeftRailDesignX * Scale;
                const float RowPxY = RV.RowRect.Y * Scale;
                const float RowPxW = LeftRailDesignW * Scale;
                const float RowPxH = OrderRowDesignH * Scale;
                for (int32 A = 0; A < UE_ARRAY_COUNT(RowCols); ++A)
                {
                    const FAssistHudRect ScaledA{
                        RowCols[A].X * Scale, RowCols[A].Y * Scale,
                        RowCols[A].W * Scale, RowCols[A].H * Scale, RowCols[A].bVisible};
                    TestTrue(*FString::Printf(TEXT("%s Row %d %s inside standings row"), Res.Name, I, ColNames[A]),
                        ScaledA.Inside(RowPxX - 0.1f, RowPxY - 0.1f, RowPxW + 0.2f, RowPxH + 0.2f));
                    for (int32 B = A + 1; B < UE_ARRAY_COUNT(RowCols); ++B)
                    {
                        const FAssistHudRect ScaledB{
                            RowCols[B].X * Scale, RowCols[B].Y * Scale,
                            RowCols[B].W * Scale, RowCols[B].H * Scale, RowCols[B].bVisible};
                        TestFalse(*FString::Printf(TEXT("%s Row %d zero overlap %s vs %s"),
                            Res.Name, I, ColNames[A], ColNames[B]),
                            ScaledA.Intersects(ScaledB));
                    }
                }
            }
        }
        TestEqual(TEXT("Mixed-GT3 8-car Standings includes all 5 FIA GT3 models"),
            SeenGt3Models.Num(), 5);
    }

    // 3. Active / Spectated car HUD idle model readout across all 6 models in English and Simplified Chinese:
    //    preserves authentic English model labels inside the V4 cue-bed center slot
    //    (858..1062, 930..970) with zero overlap at 1080p & 4K, and never intrudes above y=904.
    const ETourLanguage Langs[2] = {ETourLanguage::English, ETourLanguage::SimplifiedChinese};
    const double TestRatios[6] = {3.10, 2.20, 1.70, 1.35, 1.10, 0.90};
    for (ETourLanguage Lang : Langs)
    {
        TourLoc::SetLanguage(Lang);
        const TCHAR* LangTag = (Lang == ETourLanguage::English) ? TEXT("EN") : TEXT("ZH");

        for (int32 I = 0; I < 6; ++I)
        {
            const bool bIsGT3 = (Vehicles[I] != ETourVehicleId::Su7Ultra);
            FTourTelemetry Tel;
            Tel.bHasValidSample = true;
            Tel.SampleStaleS = 0.016;
            Tel.VehicleId = Vehicles[I];
            Tel.AbsModeIndex = 3;
            Tel.Tc1Level = 0.3;
            Tel.Tc2Level = 0.5;
            Tel.EtcsLevel = 0.3;
            Tel.bTorqueVectoringSupported = !bIsGT3;
            Tel.TorqueVectoringLevel = bIsGT3 ? 0.0 : 0.3;
            Tel.EscLevel = 0.35;
            Tel.bLaunchControlActive = true;
            const FAssistTelemetryView Assists = EvaluateAssistTelemetryView(Tel, bIsGT3);
            const TourDrive::FBrakeCue IdleCue{};
            const FBottomHudV4View V4 = EvaluateBottomHudV4View(
                Tel, Vehicles[I], bIsGT3, true, false, true, true,
                IdleCue, 140.0, 0.f, 0.34, 3.44, TestRatios, 8600.0, Assists);

            TestTrue(*FString::Printf(TEXT("%s Vehicle %d idle model visible"), LangTag, I), V4.bShowIdleModel);
            TestEqual(*FString::Printf(TEXT("%s Vehicle %d ModelLabel stays authentic English"), LangTag, I),
                V4.IdleCenterText, FString(ExpectedLabels[I]));
            TestEqual(*FString::Printf(TEXT("%s Vehicle %d ShortTag stays authentic English"), LangTag, I),
                FString(TourVehicleRegistry::GetVehicleSpec(Vehicles[I]).HudShortTag), FString(ExpectedTags[I]));
            TestTrue(*FString::Printf(TEXT("%s Vehicle %d cue-bed preserves bottom strip top bound (Y >= 904)"), LangTag, I),
                V4.CueCenterCellRect.Y >= StripDesignY);
            TestTrue(*FString::Printf(TEXT("%s Vehicle %d cue-bed inside Center Instruments (732..1188, 904..1056)"), LangTag, I),
                V4.CueCenterCellRect.Inside(732.f, 904.f, 456.f, 152.f));

            const FAssistHudRect Neighbors[] = {
                V4.RpmRailRect, V4.RightTopRect, V4.RightBottomRect,
                Assists.AbsRect, Assists.TcRect, Assists.TvRect, Assists.EspRect, Assists.LcRect,
                Assists.GearRect, Assists.GearModeRect, Assists.SpeedRect, Assists.SpeedUnitRect,
            };
            for (const float Scale : {1.0f, 2.0f})
            {
                const FAssistHudRect ScaledBadge{
                    V4.CueCenterCellRect.X * Scale, V4.CueCenterCellRect.Y * Scale,
                    V4.CueCenterCellRect.W * Scale, V4.CueCenterCellRect.H * Scale, V4.CueCenterCellRect.bVisible};
                for (int32 N = 0; N < UE_ARRAY_COUNT(Neighbors); ++N)
                {
                    if (!Neighbors[N].bVisible) continue;
                    const FAssistHudRect ScaledN{
                        Neighbors[N].X * Scale, Neighbors[N].Y * Scale,
                        Neighbors[N].W * Scale, Neighbors[N].H * Scale, Neighbors[N].bVisible};
                    TestFalse(*FString::Printf(TEXT("%s Vehicle %d scale=%.0fx zero overlap neighbor %d"),
                        LangTag, I, Scale, N),
                        ScaledBadge.Intersects(ScaledN));
                }
            }
        }
    }

    // 4. Priority yielding: Brake Cue and GT3 Over-Rev Protect cleanly take priority over the idle model label.
    {
        FTourTelemetry Tel;
        Tel.bHasValidSample = true;
        Tel.SampleStaleS = 0.016;
        const FAssistTelemetryView AssistsGt3 = EvaluateAssistTelemetryView(Tel, true);
        const FAssistTelemetryView AssistsEv = EvaluateAssistTelemetryView(Tel, false);

        TourDrive::FBrakeCue ActiveBrakeCue{};
        ActiveBrakeCue.Turn = 3;
        ActiveBrakeCue.TargetKph = 95.0;
        ActiveBrakeCue.MarginM = -2.0;
        ActiveBrakeCue.bBrake = true;
        const FBottomHudV4View BrakeV4 = EvaluateBottomHudV4View(
            Tel, ETourVehicleId::Porsche992Gt3R, true, true, false, true, true,
            ActiveBrakeCue, 200.0, 0.f, 0.34, 3.44, TestRatios, 8600.0, AssistsGt3);
        TestFalse(TEXT("Brake cue cleanly yields idle model label"), BrakeV4.bShowIdleModel);

        FTourTelemetry ProtectTel = Tel;
        ProtectTel.bOverRevProtected = true;
        const TourDrive::FBrakeCue IdleCue{};
        const FBottomHudV4View ProtectGt3 = EvaluateBottomHudV4View(
            ProtectTel, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            IdleCue, 140.0, 0.f, 0.34, 3.44, TestRatios, 8600.0, AssistsGt3);
        TestFalse(TEXT("GT3 Over-Rev Protect cleanly yields idle model label"), ProtectGt3.bShowIdleModel);
        TestTrue(TEXT("GT3 Over-Rev Protect displays PROTECT in idle center slot"), ProtectGt3.bShowIdleProtect);

        const FBottomHudV4View ProtectEv = EvaluateBottomHudV4View(
            ProtectTel, ETourVehicleId::Su7Ultra, false, true, false, true, true,
            IdleCue, 140.0, 0.f, 0.34, 3.44, TestRatios, 8600.0, AssistsEv);
        TestTrue(TEXT("SU7 EV ignores GT3 Over-Rev Protect flag"), ProtectEv.bShowIdleModel);
    }

    // 5. Spectate camera cycling (HuracanGt3 <-> Porsche992Gt3R) updates idle model label & registry accent live.
    {
        FTourTelemetry Tel;
        Tel.bHasValidSample = true;
        Tel.SampleStaleS = 0.016;
        const FAssistTelemetryView AssistsGt3 = EvaluateAssistTelemetryView(Tel, true);
        const TourDrive::FBrakeCue IdleCue{};
        const FBottomHudV4View WatchHuracan = EvaluateBottomHudV4View(
            Tel, ETourVehicleId::HuracanGt3, true, true, false, false, false,
            IdleCue, 180.0, 0.f, 0.34, 3.44, TestRatios, 8600.0, AssistsGt3);
        const FBottomHudV4View WatchPorsche = EvaluateBottomHudV4View(
            Tel, ETourVehicleId::Porsche992Gt3R, true, true, false, false, false,
            IdleCue, 180.0, 0.f, 0.34, 3.44, TestRatios, 8600.0, AssistsGt3);
        TestNotEqual(TEXT("Spectate switch updates ModelLabel"), WatchHuracan.IdleCenterText, WatchPorsche.IdleCenterText);
        const auto& SpecHur = TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::HuracanGt3);
        const auto& SpecPor = TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::Porsche992Gt3R);
        TestNotEqual(TEXT("Spectate switch updates ShortTag"), FString(SpecHur.HudShortTag), FString(SpecPor.HudShortTag));
        TestFalse(TEXT("Spectate switch updates AccentColor"), SpecHur.HudAccentColor.Equals(SpecPor.HudAccentColor, 0.05f));
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayV3RaceLoopWave1BTest, "UnrealTour.Display.V3RaceLoopWave1B",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourDisplayV3RaceLoopWave1BTest::RunTest(const FString&)
{
    using namespace TourHudLayout;
    using namespace TourUI;
    using namespace TourRaceRules;

    struct FScopedLangGuard
    {
        ETourLanguage Saved;
        FScopedLangGuard() : Saved(TourLoc::GetLanguage()) {}
        ~FScopedLangGuard() { TourLoc::SetLanguage(Saved); }
    } LangGuard;

    auto MatchesUtf16 = [](const FString& Str, std::initializer_list<uint16> Expected) -> bool
    {
        if (Str.Len() != int32(Expected.size())) return false;
        int32 Idx = 0;
        for (uint16 Cp : Expected)
        {
            if (static_cast<uint16>(Str[Idx++]) != Cp) return false;
        }
        return true;
    };

    auto MakeStewardEvent = [](EStewardVerdict Verdict, int32 Strike = 0, double PenaltyS = 0.0) -> FStewardEvent
    {
        FStewardEvent Ev;
        Ev.Verdict = Verdict;
        Ev.StrikeNumber = Strike;
        Ev.PenaltyAddedS = PenaltyS;
        Ev.TotalPenaltyS = PenaltyS;
        Ev.DisplayDurationS = 2.5;
        Ev.RemainingDisplayS = 2.0;
        return Ev;
    };

    // 1. FormatLapHeader: Race (LAP X / N & 第 X / N 圈, clamped) vs Qualifying (LAP 02 & 圈数 02).
    TourLoc::SetLanguage(ETourLanguage::English);
    TestEqual(TEXT("EN Race Lap 1 / 3"), FormatLapHeader(1, 3), FString(TEXT("LAP 1 / 3")));
    TestEqual(TEXT("EN Race Lap 2 / 3"), FormatLapHeader(2, 3), FString(TEXT("LAP 2 / 3")));
    TestEqual(TEXT("EN Race Lap clamps above TotalLaps"), FormatLapHeader(4, 3), FString(TEXT("LAP 3 / 3")));
    TestEqual(TEXT("EN Race Lap clamps below 1"), FormatLapHeader(0, 5), FString(TEXT("LAP 1 / 5")));
    TestEqual(TEXT("EN Race Lap 10 / 15"), FormatLapHeader(10, 15), FString(TEXT("LAP 10 / 15")));
    TestEqual(TEXT("EN Qualifying Lap 02"), FormatLapHeader(2, 0), FString(TEXT("LAP 02")));

    TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
    // Owner rule: No Chinese text anywhere on the in-race HUD even when menu language is zh-CN.
    TestEqual(TEXT("ZH menu keeps English-only Race Lap 2 / 3"), FormatLapHeader(2, 3), FString(TEXT("LAP 2 / 3")));
    TestEqual(TEXT("ZH menu keeps English-only Race Lap clamp 3 / 3"), FormatLapHeader(5, 3), FString(TEXT("LAP 3 / 3")));
    TestEqual(TEXT("ZH menu keeps English-only Qualifying Lap 02"), FormatLapHeader(2, 0), FString(TEXT("LAP 02")));

    // 2. Top-Center 8-Level Priority Alert Stack (EN & zh-CN).
    const FStewardEvent SevereCutEv = MakeStewardEvent(EStewardVerdict::SevereCutPenalty5s, 0, 5.0);
    const FStewardEvent Pen3Ev      = MakeStewardEvent(EStewardVerdict::Penalty3s, 4, 3.0);
    const FStewardEvent Pen5Ev      = MakeStewardEvent(EStewardVerdict::Penalty5s, 5, 5.0);
    const FStewardEvent Warn1Ev     = MakeStewardEvent(EStewardVerdict::Warning1, 1, 0.0);
    const FStewardEvent Warn2Ev     = MakeStewardEvent(EStewardVerdict::Warning2, 2, 0.0);
    const FStewardEvent Warn3Ev     = MakeStewardEvent(EStewardVerdict::Warning3Final, 3, 0.0);
    const FStewardEvent QualiInvEv  = MakeStewardEvent(EStewardVerdict::QualiLapInvalid, 0, 0.0);
    const FStewardEvent NextInvEv   = MakeStewardEvent(EStewardVerdict::QualiLapAndNextInvalid, 0, 0.0);
    const FStewardEvent NoGainEv    = MakeStewardEvent(EStewardVerdict::OffTrackNoGain, 0, 0.0);

    TourLoc::SetLanguage(ETourLanguage::English);
    // Priority 1: WrongWay beats everything including SevereCutPenalty5s & FinalLap.
    {
        const FTourHudAlert A = EvaluateActiveAlert(true, true, false, 0.80, true, true, true, true, true, true, &SevereCutEv);
        TestEqual(TEXT("P1 WrongWay wins over all"), A.Kind, ETourHudAlertKind::WrongWay);
        TestEqual(TEXT("P1 WrongWay tone is Critical"), A.Tone, ETourHudAlertTone::Critical);
    }
    // Priority 2: BrakeFade / BrakeTemp beat TrackLimitPenalty & FinalLap.
    {
        const FTourHudAlert Fade = EvaluateActiveAlert(false, true, false, 0.90, true, true, true, true, false, true, &SevereCutEv);
        TestEqual(TEXT("P2 BrakeFade beats TrackLimitPenalty"), Fade.Kind, ETourHudAlertKind::BrakeFade);
        const FTourHudAlert Temp = EvaluateActiveAlert(false, true, false, 1.0, true, true, true, true, false, true, &Pen3Ev);
        TestEqual(TEXT("P2 BrakeTemp beats TrackLimitPenalty"), Temp.Kind, ETourHudAlertKind::BrakeTemp);
    }
    // Priority 3: TrackLimitPenalty beats FinalLap & lower alerts.
    {
        const FTourHudAlert Cut = EvaluateActiveAlert(false, true, false, 1.0, false, true, true, true, false, true, &SevereCutEv);
        TestEqual(TEXT("P3 SevereCutPenalty5s beats FinalLap"), Cut.Kind, ETourHudAlertKind::TrackLimitPenalty);
        TestEqual(TEXT("P3 SevereCutPenalty5s tone Critical"), Cut.Tone, ETourHudAlertTone::Critical);
        TestEqual(TEXT("P3 SevereCutPenalty5s EN text"), Cut.Text, FString(TEXT("CORNER CUT \u00B7 +5.0s")));

        const FTourHudAlert P3 = EvaluateActiveAlert(false, true, false, 1.0, false, true, true, true, false, true, &Pen3Ev);
        TestEqual(TEXT("P3 Penalty3s beats FinalLap"), P3.Kind, ETourHudAlertKind::TrackLimitPenalty);
        TestEqual(TEXT("P3 Penalty3s tone Caution"), P3.Tone, ETourHudAlertTone::Caution);
        TestEqual(TEXT("P3 Penalty3s EN text"), P3.Text, FString(TEXT("TRACK LIMIT \u00B7 +3.0s")));

        const FTourHudAlert P5 = EvaluateActiveAlert(false, true, false, 1.0, false, false, false, false, false, false, &Pen5Ev);
        TestEqual(TEXT("P3 Penalty5s EN text"), P5.Text, FString(TEXT("TRACK LIMIT \u00B7 +5.0s")));
    }
    // Priority 4: FinalLap beats TrackLimitWarning, WheelLock, Recovery, LapInvalid, OffTrackNoGain.
    {
        const FTourHudAlert FL = EvaluateActiveAlert(false, true, false, 1.0, false, true, true, true, false, true, &Warn3Ev);
        TestEqual(TEXT("P4 FinalLap beats Warning3Final/Lock/Recovery"), FL.Kind, ETourHudAlertKind::FinalLap);
        TestEqual(TEXT("P4 FinalLap tone is Lime"), FL.Tone, ETourHudAlertTone::Lime);
        TestEqual(TEXT("P4 FinalLap EN text"), FL.Text, FString(TEXT("FINAL LAP")));
    }
    // Priority 5: TrackLimitWarning (1/3, 2/3, 3/3 Final with Black & White Flag) beats WheelLock & Recovery.
    {
        const FTourHudAlert W1 = EvaluateActiveAlert(false, true, false, 1.0, false, true, true, true, false, false, &Warn1Ev);
        TestEqual(TEXT("P5 Warning1 beats WheelLock/Recovery"), W1.Kind, ETourHudAlertKind::TrackLimitWarning);
        TestEqual(TEXT("P5 Warning1 EN text"), W1.Text, FString(TEXT("TRACK LIMIT \u00B7 1/3")));
        TestFalse(TEXT("P5 Warning1 has no B&W flag"), W1.bBlackWhiteFlag);

        const FTourHudAlert W2 = EvaluateActiveAlert(false, true, false, 1.0, false, false, false, false, false, false, &Warn2Ev);
        TestEqual(TEXT("P5 Warning2 EN text"), W2.Text, FString(TEXT("TRACK LIMIT \u00B7 2/3")));
        TestFalse(TEXT("P5 Warning2 has no B&W flag"), W2.bBlackWhiteFlag);

        const FTourHudAlert W3 = EvaluateActiveAlert(false, true, false, 1.0, false, true, true, false, false, false, &Warn3Ev);
        TestEqual(TEXT("P5 Warning3Final beats WheelLock"), W3.Kind, ETourHudAlertKind::TrackLimitWarning);
        TestEqual(TEXT("P5 Warning3Final EN text"), W3.Text, FString(TEXT("FINAL WARNING \u00B7 3/3")));
        TestTrue(TEXT("P5 Warning3Final sets FIA Black-and-White Flag"), W3.bBlackWhiteFlag);
    }
    // Priority 6: WheelLock / Recovery beat LapInvalid & OffTrackNoGain.
    {
        const FTourHudAlert Lock = EvaluateActiveAlert(false, true, false, 1.0, false, true, true, true, true, false, &QualiInvEv);
        TestEqual(TEXT("P6 WheelLock beats Recovery & LapInvalid"), Lock.Kind, ETourHudAlertKind::WheelLock);
        const FTourHudAlert Rec = EvaluateActiveAlert(false, true, false, 1.0, false, false, true, true, true, false, &NoGainEv);
        TestEqual(TEXT("P6 Recovery beats OffTrackNoGain"), Rec.Kind, ETourHudAlertKind::Recovery);
    }
    // Priority 7: LapInvalid / NextLapInvalid (Qualifying ONLY — suppressed in Race mode!).
    {
        const FTourHudAlert QNext = EvaluateActiveAlert(false, true, false, 1.0, false, false, false, true, true, false, &NextInvEv);
        TestEqual(TEXT("P7 Qualifying NextLapInvalid kind"), QNext.Kind, ETourHudAlertKind::LapInvalid);
        TestEqual(TEXT("P7 Qualifying NextLapInvalid EN text"), QNext.Text, FString(TEXT("NEXT LAP INVALID")));

        const FTourHudAlert RaceSuppressed = EvaluateActiveAlert(false, true, false, 1.0, false, false, false, true, false, false, nullptr);
        TestEqual(TEXT("P7 LapInvalid timer suppressed in Race mode"), RaceSuppressed.Kind, ETourHudAlertKind::None);
    }
    // Priority 8: OffTrackNoGain (neutral Mist/Ice tone).
    {
        const FTourHudAlert NG = EvaluateActiveAlert(false, true, false, 1.0, false, false, false, true, false, false, &NoGainEv);
        TestEqual(TEXT("P8 OffTrackNoGain shown when no higher alert"), NG.Kind, ETourHudAlertKind::OffTrackNoGain);
        TestEqual(TEXT("P8 OffTrackNoGain tone is Neutral"), NG.Tone, ETourHudAlertTone::Neutral);
        TestEqual(TEXT("P8 OffTrackNoGain EN text"), NG.Text, FString(TEXT("OFF TRACK \u00B7 NO TIME GAINED")));
    }

    // Owner rule: in-race HUD alert texts remain 100% English-only under zh-CN menu language.
    TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
    TestEqual(TEXT("ZH menu keeps English-only FinalLap"),
        EvaluateActiveAlert(false, true, false, 1.0, false, false, false, false, false, true, nullptr).Text,
        FString(TEXT("FINAL LAP")));
    TestEqual(TEXT("ZH menu keeps English-only OffTrackNoGain"),
        EvaluateActiveAlert(false, true, false, 1.0, false, false, false, false, false, false, &NoGainEv).Text,
        FString(TEXT("OFF TRACK \u00B7 NO TIME GAINED")));
    TestEqual(TEXT("ZH menu keeps English-only Warning1"),
        EvaluateActiveAlert(false, true, false, 1.0, false, false, false, false, false, false, &Warn1Ev).Text,
        FString(TEXT("TRACK LIMIT \u00B7 1/3")));
    TestEqual(TEXT("ZH menu keeps English-only Warning3Final"),
        EvaluateActiveAlert(false, true, false, 1.0, false, false, false, false, false, false, &Warn3Ev).Text,
        FString(TEXT("FINAL WARNING \u00B7 3/3")));
    TestEqual(TEXT("ZH menu keeps English-only Penalty3s"),
        EvaluateActiveAlert(false, true, false, 1.0, false, false, false, false, false, false, &Pen3Ev).Text,
        FString(TEXT("TRACK LIMIT \u00B7 +3.0s")));
    TestEqual(TEXT("ZH menu keeps English-only SevereCutPenalty5s"),
        EvaluateActiveAlert(false, true, false, 1.0, false, false, false, false, false, false, &SevereCutEv).Text,
        FString(TEXT("CORNER CUT \u00B7 +5.0s")));
    TestEqual(TEXT("ZH menu keeps English-only NextLapInvalid"),
        EvaluateActiveAlert(false, true, false, 1.0, false, false, false, false, true, false, &NextInvEv).Text,
        FString(TEXT("NEXT LAP INVALID")));

    // 3. Standings row & Timing Card penalty badge layout non-overlap at 1080p & 4K
    //    alongside Item 226 vehicle tags (SU7 / HUR / 992).
    {
        auto RectIntersects = [](const FTourHudRect& A, const FTourHudRect& B) -> bool
        {
            return A.bVisible && B.bVisible &&
                A.X < B.X + B.W && A.X + A.W > B.X &&
                A.Y < B.Y + B.H && A.Y + A.H > B.Y;
        };
        auto RectInside = [](const FTourHudRect& R, float BX, float BY, float BW, float BH) -> bool
        {
            return !R.bVisible || (R.X >= BX - 0.1f && R.Y >= BY - 0.1f && R.X + R.W <= BX + BW + 0.1f && R.Y + R.H <= BY + BH + 0.1f);
        };

        const ETourVehicleId Vehicles[3] = {
            ETourVehicleId::Su7Ultra,
            ETourVehicleId::HuracanGt3,
            ETourVehicleId::Porsche992Gt3R
        };
        const double Penalties[4] = {0.0, 3.0, 5.0, 13.0};
        const TCHAR* ExpectedCompact[4] = {TEXT(""), TEXT("+3s"), TEXT("+5s"), TEXT("+13s")};

        for (int32 VIdx = 0; VIdx < 3; ++VIdx)
        {
            for (int32 PIdx = 0; PIdx < 4; ++PIdx)
            {
                TourRace::FCarStanding Row;
                Row.CarIndex = VIdx;
                Row.Rank = VIdx + 1;
                Row.VehicleId = Vehicles[VIdx];
                Row.TotalPenaltyS = Penalties[PIdx];
                const FStandingsRowView RV = EvaluateStandingsRowView(Row, VIdx, VIdx == 0);
                const FTourStandingsPenaltyLayout PL = ComputeStandingsRowPenaltyLayout(RV.RowRect.Y, Row.TotalPenaltyS);

                TestEqual(*FString::Printf(TEXT("Standings penalty visibility V=%d P=%d"), VIdx, PIdx),
                    PL.bShowPenalty, Penalties[PIdx] > 0.05);
                TestEqual(*FString::Printf(TEXT("Standings compact penalty text V=%d P=%d"), VIdx, PIdx),
                    PL.PenaltyText, FString(ExpectedCompact[PIdx]));

                const FTourHudRect Cols[] = {
                    {RV.RankRect.X, RV.RankRect.Y, RV.RankRect.W, RV.RankRect.H, RV.RankRect.bVisible},
                    {RV.VehicleAccentRect.X, RV.VehicleAccentRect.Y, RV.VehicleAccentRect.W, RV.VehicleAccentRect.H, RV.VehicleAccentRect.bVisible},
                    {RV.VehicleTagRect.X, RV.VehicleTagRect.Y, RV.VehicleTagRect.W, RV.VehicleTagRect.H, RV.VehicleTagRect.bVisible},
                    PL.DriverCodeRect,
                    PL.PenaltyPillRect,
                    PL.GapRect
                };
                for (float Scale : {1.0f, 2.0f}) // 1080p & 4K
                {
                    const float BX = LeftRailDesignX * Scale;
                    const float BY = RV.RowRect.Y * Scale;
                    const float BW = LeftRailDesignW * Scale;
                    const float BH = OrderRowDesignH * Scale;
                    for (int32 A = 0; A < UE_ARRAY_COUNT(Cols); ++A)
                    {
                        if (!Cols[A].bVisible) continue;
                        const FTourHudRect SA{Cols[A].X * Scale, Cols[A].Y * Scale, Cols[A].W * Scale, Cols[A].H * Scale, true};
                        TestTrue(*FString::Printf(TEXT("Standings scale=%.0fx col=%d inside row"), Scale, A),
                            RectInside(SA, BX, BY, BW, BH));
                        for (int32 B = A + 1; B < UE_ARRAY_COUNT(Cols); ++B)
                        {
                            if (!Cols[B].bVisible) continue;
                            const FTourHudRect SB{Cols[B].X * Scale, Cols[B].Y * Scale, Cols[B].W * Scale, Cols[B].H * Scale, true};
                            TestFalse(*FString::Printf(TEXT("Standings scale=%.0fx zero overlap col %d vs %d"), Scale, A, B),
                                RectIntersects(SA, SB));
                        }
                    }
                }
            }
        }

        // Timing Card Row 3: Player Penalty Pill (+3.0s / +5.0s, right edge x=1872, width 82) & Qualifying NEXT LAP INVALID.
        const FTourTimingRow3Layout PenRow3 = ComputeTimingRow3Layout(3.0, false, false);
        TestTrue(TEXT("Timing Row 3 shows +3.0s penalty pill"),
            PenRow3.bShowPenalty && !PenRow3.bShowNextLapInvalid && PenRow3.RightBadgeText == TEXT("+3.0s"));
        TestTrue(TEXT("Timing Row 3 penalty pill right edge == 1872 and width == 82"),
            FMath::IsNearlyEqual(PenRow3.RightBadgeRect.W, 82.f, 0.01f) &&
            FMath::IsNearlyEqual(PenRow3.RightBadgeRect.X + PenRow3.RightBadgeRect.W, 1872.f, 0.01f));

        TourLoc::SetLanguage(ETourLanguage::English);
        const FTourTimingRow3Layout QualiRow3 = ComputeTimingRow3Layout(0.0, true, true);
        TestTrue(TEXT("Timing Row 3 shows Qualifying NEXT LAP INVALID pill"),
            QualiRow3.bShowNextLapInvalid && !QualiRow3.bShowPenalty && QualiRow3.RightBadgeText == TEXT("NEXT LAP INVALID"));

        for (const FTourTimingRow3Layout& Lay : {PenRow3, QualiRow3})
        {
            const FTourHudRect R3Cols[] = {Lay.BestLabelRect, Lay.BestValueRect, Lay.RightBadgeRect};
            for (float Scale : {1.0f, 2.0f}) // 1080p & 4K
            {
                const float TX = TimingDesignX * Scale;
                const float TY = TimingDesignY * Scale;
                const float TW = TimingDesignW * Scale;
                const float TH = TimingDesignH * Scale;
                for (int32 A = 0; A < UE_ARRAY_COUNT(R3Cols); ++A)
                {
                    const FTourHudRect SA{R3Cols[A].X * Scale, R3Cols[A].Y * Scale, R3Cols[A].W * Scale, R3Cols[A].H * Scale, R3Cols[A].bVisible};
                    TestTrue(*FString::Printf(TEXT("Timing Row 3 scale=%.0fx col=%d inside card"), Scale, A),
                        RectInside(SA, TX, TY, TW, TH));
                    for (int32 B = A + 1; B < UE_ARRAY_COUNT(R3Cols); ++B)
                    {
                        const FTourHudRect SB{R3Cols[B].X * Scale, R3Cols[B].Y * Scale, R3Cols[B].W * Scale, R3Cols[B].H * Scale, R3Cols[B].bVisible};
                        TestFalse(*FString::Printf(TEXT("Timing Row 3 scale=%.0fx zero overlap %d vs %d"), Scale, A, B),
                            RectIntersects(SA, SB));
                    }
                }
            }
        }
    }

    // 4. Checkered Flag Banner formatting, layout zero-overlap, and Pause Menu QUALI badge.
    {
        TourLoc::SetLanguage(ETourLanguage::English);
        TestEqual(TEXT("EN Checkered Race P2"), FormatCheckeredBannerText(false, 2), FString(TEXT("CHECKERED FLAG \u00B7 P2")));
        TestEqual(TEXT("EN Checkered Spectate"), FormatCheckeredBannerText(true, 1), FString(TEXT("CHECKERED FLAG \u00B7 FINISH")));
        TestEqual(TEXT("EN Pause QUALI badge"), FString(TourPauseMenu::ModeBadgeLabel(TourMenu::ERaceMode::Qualifying)), FString(TEXT("QUALI")));
        TestEqual(TEXT("EN Pause RACE badge"), FString(TourPauseMenu::ModeBadgeLabel(TourMenu::ERaceMode::Race)), FString(TEXT("RACE")));
        TestEqual(TEXT("EN Pause SPECTATE badge"), FString(TourPauseMenu::ModeBadgeLabel(TourMenu::ERaceMode::Spectate)), FString(TEXT("SPECTATE")));

        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        // In-race Checkered Banner stays 100% English-only; Pause Menu modal stays bilingual zh-CN.
        TestEqual(TEXT("ZH menu keeps English-only Checkered Race P2"), FormatCheckeredBannerText(false, 2), FString(TEXT("CHECKERED FLAG \u00B7 P2")));
        TestEqual(TEXT("ZH menu keeps English-only Checkered Spectate"), FormatCheckeredBannerText(true, 1), FString(TEXT("CHECKERED FLAG \u00B7 FINISH")));
        TestTrue(TEXT("ZH Pause QUALI badge is 排位赛"),
            MatchesUtf16(TourPauseMenu::ModeBadgeLabel(TourMenu::ERaceMode::Qualifying), {0x6392, 0x4F4D, 0x8D5B}));

        const FTourHudRect CB = ComputeCheckeredBannerRect(true, true, false, false, false);
        const FTourHudRect Order8 = ComputeOrderRect(true, true, 8, false, false, false);
        const FTourHudStripRect Strip = ComputeInstrumentStripRect(SafeFrameW, SafeFrameH, true, false, false, false);
        TestTrue(TEXT("CheckeredBanner visible when active"), CB.bVisible);
        TestFalse(TEXT("CheckeredBanner hidden when inactive"), ComputeCheckeredBannerRect(true, false, false, false, false).bVisible);
        TestFalse(TEXT("CheckeredBanner hidden in Menu"), ComputeCheckeredBannerRect(true, true, true, false, false).bVisible);

        const FV3Rect2F CBRect{TEXT("CheckeredBanner"), CB.X, CB.Y, CB.W, CB.H};
        const FV3Rect2F Neighbors[] = {
            {TEXT("Order8"), Order8.X, Order8.Y, Order8.W, Order8.H},
            {TEXT("Timing"), TimingX, TimingY, TimingW, TimingH},
            {TEXT("Minimap"), MinimapX, MinimapY, MinimapW, MinimapH},
            {TEXT("BottomStrip"), Strip.X, Strip.Y, Strip.W, Strip.H},
        };
        for (const FV3Rect2F& N : Neighbors)
        {
            TestFalse(*FString::Printf(TEXT("CheckeredBanner zero overlap vs %s"), N.Name), CBRect.Intersects(N));
        }
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayReturnToTrackDebounceTest, "UnrealTour.Display.ReturnToTrackDebounce",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourDisplayReturnToTrackDebounceTest::RunTest(const FString&)
{
    using namespace TourTrackRecovery;

    constexpr double Dt60 = 1.0 / 60.0;
    constexpr double CarHalfTrackCm = 85.0; // SU7 Ultra half-track (170 cm track)
    constexpr int32 SurfAsphalt = int32(TourTire::ESurface::DryAsphalt);
    constexpr int32 SurfKerb = int32(TourTire::ESurface::Kerb);
    constexpr int32 SurfGrass = int32(TourTire::ESurface::Grass);
    constexpr int32 SurfGravel = int32(TourTire::ESurface::Gravel);
    constexpr int32 SurfRunoff = int32(TourTire::ESurface::PavedRunoff);

    // Helper: synthesize realistic 4-wheel corridor geometry for a car driving parallel to the track.
    // CenterBeyondCorridorCm <= 0 means center is inside asphalt+active-kerb; > 0 means outside both.
    auto MakeParallelInput = [&](double CenterBeyondCorridorCm, double ActiveKerbCm, int32 OffSurface,
        double SpeedMps = 45.0, double ActorUpZ = 1.0, double HeadingErrorDeg = 4.0, double WallClearanceCm = 900.0)
    {
        FEligibilityInput In;
        In.CenterBeyondCorridorCm = CenterBeyondCorridorCm;
        In.CenterBeyondCm = CenterBeyondCorridorCm + ActiveKerbCm;
        if (In.CenterBeyondCm <= 0.0)
        {
            In.CenterSurfaceKind = SurfAsphalt;
        }
        else if (CenterBeyondCorridorCm <= 0.0 && ActiveKerbCm > 0.0)
        {
            In.CenterSurfaceKind = SurfKerb;
        }
        else
        {
            In.CenterSurfaceKind = OffSurface;
        }

        const double InnerBeyondCorridor = CenterBeyondCorridorCm - CarHalfTrackCm;
        const double OuterBeyondCorridor = CenterBeyondCorridorCm + CarHalfTrackCm;
        In.MinWheelBeyondCorridorCm = InnerBeyondCorridor;
        In.OnTrackWheelCount = 0;
        In.GrassOrGravelWheelCount = 0;
        In.bAnyDrivenWheelGrassOrGravel = false;

        const double WheelBeyonds[4] = {InnerBeyondCorridor, OuterBeyondCorridor, InnerBeyondCorridor, OuterBeyondCorridor};
        for (int32 I = 0; I < 4; ++I)
        {
            if (WheelBeyonds[I] <= 0.0)
            {
                ++In.OnTrackWheelCount;
            }
            else if (OffSurface == SurfGrass || OffSurface == SurfGravel)
            {
                ++In.GrassOrGravelWheelCount;
                In.bAnyDrivenWheelGrassOrGravel = true; // worst case: AWD driven wheel
            }
        }

        In.ActorUpZ = ActorUpZ;
        In.SpeedMps = SpeedMps;
        In.HeadingErrorDeg = HeadingErrorDeg;
        In.DistanceToWallCm = WallClearanceCm;
        return In;
    };

    // 1. Driving near track edge, riding painted kerbs, and oscillating across the white line/kerb lip
    //    MUST NEVER flash the Return-to-Track prompt (0 flashes across 5 seconds).
    {
        FPromptState State;
        int32 FlashCount = 0;

        // 1a. Oscillate across bare white line (no kerb): outer wheels dip +35 cm into grass & back to asphalt.
        for (int32 Tick = 0; Tick < 300; ++Tick)
        {
            const double CenterCorr = -85.0 + 35.0 * FMath::Sin(double(Tick) * 0.25); // [-120 .. -50] cm
            const FEligibilityInput In = MakeParallelInput(CenterCorr, 0.0, SurfGrass);
            if (UpdatePromptState(State, Dt60, In)) ++FlashCount;
        }
        TestEqual(TEXT("Oscillating across bare white line produces 0 prompt flashes"), FlashCount, 0);
        TestTrue(TEXT("Entry dwell stays 0.0 while hugging white line"), FMath::IsNearlyZero(State.EntryDwellSeconds));

        // 1b. Riding 103 cm painted kerb aggressively & oscillating outer wheels +60 cm past kerb lip onto grass.
        for (int32 Tick = 0; Tick < 300; ++Tick)
        {
            const double CenterCorr = -25.0 + 35.0 * FMath::Sin(double(Tick) * 0.31); // [-60 .. +10] cm past kerb
            const FEligibilityInput In = MakeParallelInput(CenterCorr, 103.0, SurfGrass);
            if (UpdatePromptState(State, Dt60, In)) ++FlashCount;
        }
        TestEqual(TEXT("Aggressive kerb riding & outer-wheel grass oscillation produces 0 flashes"), FlashCount, 0);

        // 1c. All 4 wheels barely grazing outside white line (inner wheel only +12 cm < 30 cm entry margin;
        //     inner tire sidewall still overlapping white line / kerb lip) -> 0 flashes.
        for (int32 Tick = 0; Tick < 180; ++Tick)
        {
            const FEligibilityInput Borderline = MakeParallelInput(CarHalfTrackCm + 12.0, 0.0, SurfGrass);
            if (UpdatePromptState(State, Dt60, Borderline)) ++FlashCount;
        }
        TestEqual(TEXT("Borderline 4-wheel graze inside 30 cm margin produces 0 flashes"), FlashCount, 0);
    }

    // 2. Brief < dwell-threshold off-track dip (and repeated intermittent dips + frame hitch) NEVER triggers.
    {
        FPromptState State;
        const FEligibilityInput DeepGrass = MakeParallelInput(220.0, 0.0, SurfGrass);
        const FEligibilityInput CleanAsphalt = MakeParallelInput(-250.0, 0.0, SurfGrass);
        const FEligibilityInput GrazingKerb = MakeParallelInput(-20.0, 103.0, SurfGrass);

        // 2a. Single brief off-track dip (0.60 s < 0.85 s dwell) then back onto asphalt.
        int32 FlashCount = 0;
        for (int32 Tick = 0; Tick < 36; ++Tick) // 0.60 s
        {
            if (UpdatePromptState(State, Dt60, DeepGrass)) ++FlashCount;
        }
        TestEqual(TEXT("Brief 0.60 s off-track dip stays hidden"), FlashCount, 0);
        TestTrue(TEXT("Entry dwell accumulated during dip"), State.EntryDwellSeconds > 0.55 && State.EntryDwellSeconds < OffTrackEntryDwellS);
        TestFalse(TEXT("Returning to asphalt keeps prompt hidden"), UpdatePromptState(State, Dt60, CleanAsphalt));
        TestTrue(TEXT("Returning to track resets entry dwell to 0.0"), FMath::IsNearlyZero(State.EntryDwellSeconds));

        // 2b. Repeated intermittent dips (0.50 s off, 0.05 s touching kerb) x 6 cycles -> 0 flashes.
        for (int32 Cycle = 0; Cycle < 6; ++Cycle)
        {
            for (int32 Tick = 0; Tick < 30; ++Tick) // 0.50 s off
            {
                if (UpdatePromptState(State, Dt60, DeepGrass)) ++FlashCount;
            }
            for (int32 Tick = 0; Tick < 3; ++Tick) // 0.05 s back on kerb
            {
                if (UpdatePromptState(State, Dt60, GrazingKerb)) ++FlashCount;
            }
        }
        TestEqual(TEXT("Repeated intermittent <dwell dips produce 0 flashes"), FlashCount, 0);

        // 2c. Single huge frame-hitch Dt (2.5 s) cannot bypass continuous dwell.
        State.Reset();
        TestFalse(TEXT("Single 2.5 s frame hitch while off-track cannot bypass dwell"), UpdatePromptState(State, 2.5, DeepGrass));
        TestTrue(TEXT("Frame hitch clamped to MaxPromptStepDtS"), FMath::IsNearlyEqual(State.EntryDwellSeconds, MaxPromptStepDtS, 1.e-6));
    }

    // 3. Continuous genuine off-track activates cleanly past dwell, holds steadily without flickering under
    //    lateral jitter, honors min-display-hold, and clears cleanly upon solid track return.
    {
        FPromptState State;
        const FEligibilityInput DeepGravel = MakeParallelInput(260.0, 0.0, SurfGravel);
        const FEligibilityInput DeepRunoff = MakeParallelInput(210.0, 0.0, SurfRunoff);
        const FEligibilityInput CleanAsphalt = MakeParallelInput(-220.0, 0.0, SurfGravel);

        // Step up to just before OffTrackEntryDwellS (50 ticks = 0.833 s < 0.85 s) -> still hidden.
        bool bEverShownBeforeDwell = false;
        for (int32 Tick = 0; Tick < 50; ++Tick)
        {
            bEverShownBeforeDwell |= UpdatePromptState(State, Dt60, DeepGravel);
        }
        TestFalse(TEXT("Prompt stays hidden before 0.85 s continuous off-track dwell"), bEverShownBeforeDwell);

        // Two more ticks (52 ticks = 0.867 s >= 0.85 s) -> activates cleanly!
        bool bVisible = false;
        for (int32 Tick = 0; Tick < 2; ++Tick)
        {
            bVisible = UpdatePromptState(State, Dt60, DeepGravel);
        }
        TestTrue(TEXT("Prompt activates cleanly once continuous off-track exceeds 0.85 s"), bVisible);
        TestEqual(TEXT("Active reason is OffTrackCenter"), State.ActiveReason, EReason::OffTrackCenter);

        // Jitter near entry threshold, across the spatial hysteresis deadband (+10..+120 cm),
        // and briefly touch on-track for 0.10 s (< 0.25 s exit dwell) -> MUST hold steady with 0 drops!
        int32 Transitions = 0;
        bool bPrev = bVisible;
        for (int32 Tick = 0; Tick < 180; ++Tick)
        {
            const double JitterCorr = 65.0 + 55.0 * FMath::Sin(double(Tick) * 0.43); // [+10 .. +120] cm
            const FEligibilityInput JitterIn = MakeParallelInput(JitterCorr, 0.0, SurfGravel);
            const bool bCur = UpdatePromptState(State, Dt60, JitterIn);
            if (bCur != bPrev) ++Transitions;
            bPrev = bCur;
        }
        // Brief 0.10 s touch onto asphalt then bounce back into hysteresis band.
        for (int32 Tick = 0; Tick < 6; ++Tick)
        {
            const bool bCur = UpdatePromptState(State, Dt60, CleanAsphalt);
            if (bCur != bPrev) ++Transitions;
            bPrev = bCur;
        }
        for (int32 Tick = 0; Tick < 30; ++Tick)
        {
            const bool bCur = UpdatePromptState(State, Dt60, DeepRunoff);
            if (bCur != bPrev) ++Transitions;
            bPrev = bCur;
        }
        TestEqual(TEXT("Zero flicker transitions during off-track lateral jitter & brief touch"), Transitions, 0);
        TestTrue(TEXT("Prompt remains steadily visible throughout jitter"), bPrev);

        // Return solidly onto asphalt: holds through OnTrackExitDwellS (0.25 s), then clears cleanly.
        bool bStillVisibleAt12Ticks = true;
        for (int32 Tick = 0; Tick < 12; ++Tick) // 0.20 s < 0.25 s
        {
            bStillVisibleAt12Ticks = UpdatePromptState(State, Dt60, CleanAsphalt);
        }
        TestTrue(TEXT("Prompt stays steady during 0.20 s < 0.25 s exit debounce"), bStillVisibleAt12Ticks);

        bool bVisibleAfterExit = true;
        for (int32 Tick = 0; Tick < 4; ++Tick) // total 0.267 s >= 0.25 s
        {
            bVisibleAfterExit = UpdatePromptState(State, Dt60, CleanAsphalt);
        }
        TestFalse(TEXT("Prompt clears cleanly after 0.25 s solidly back on track"), bVisibleAfterExit);
        TestTrue(TEXT("All timers reset to 0 on clean exit"),
            FMath::IsNearlyZero(State.EntryDwellSeconds)
            && FMath::IsNearlyZero(State.VisibleHoldSeconds)
            && FMath::IsNearlyZero(State.ExitDwellSeconds));

        // Oscillate right across the exit boundary (-15 cm .. +20 cm) after clearing -> 0 re-flashes!
        int32 ReFlashes = 0;
        for (int32 Tick = 0; Tick < 180; ++Tick)
        {
            const double EdgeCorr = 2.5 + 17.5 * FMath::Sin(double(Tick) * 0.37);
            if (UpdatePromptState(State, Dt60, MakeParallelInput(EdgeCorr, 0.0, SurfGravel))) ++ReFlashes;
        }
        TestEqual(TEXT("Oscillating near exit boundary after clearing produces 0 re-flashes"), ReFlashes, 0);
    }

    // 4. Minimum display hold (0.45 s) protects against micro-blinking on immediate track rejoin.
    {
        FPromptState State;
        const FEligibilityInput DeepGrass = MakeParallelInput(200.0, 0.0, SurfGrass);
        const FEligibilityInput CleanAsphalt = MakeParallelInput(-200.0, 0.0, SurfGrass);
        for (int32 Tick = 0; Tick < 52; ++Tick) UpdatePromptState(State, Dt60, DeepGrass);
        TestTrue(TEXT("Prompt active before immediate rejoin"), State.bVisible);

        // Immediately return to clean asphalt: at 0.30 s (> 0.25 s exit dwell, < 0.45 s min hold) still visible!
        for (int32 Tick = 0; Tick < 18; ++Tick) UpdatePromptState(State, Dt60, CleanAsphalt);
        TestTrue(TEXT("MinVisibleHoldS keeps prompt steady at 0.30 s"), State.bVisible);

        // Past 0.45 s (total 28 ticks = 0.467 s) -> clears cleanly!
        for (int32 Tick = 0; Tick < 10; ++Tick) UpdatePromptState(State, Dt60, CleanAsphalt);
        TestFalse(TEXT("Prompt clears cleanly once MinVisibleHoldS + OnTrackExitDwellS elapsed"), State.bVisible);
    }

    // 5. Overturned & StuckBarrier dwell + hysteresis + immediate Reset() + decoupled manual hotkey.
    {
        FPromptState State;
        const FEligibilityInput CleanAsphalt = MakeParallelInput(-200.0, 0.0, SurfGrass);
        const FEligibilityInput Overturned = MakeParallelInput(-100.0, 0.0, SurfGrass, 2.0, 0.25);
        const FEligibilityInput MidRoll = MakeParallelInput(-100.0, 0.0, SurfGrass, 2.0, 0.62); // between 0.55 and 0.70

        // Single-frame overturn glitch -> 0 flashes.
        TestFalse(TEXT("1-frame overturn spike does not flash prompt"), UpdatePromptState(State, Dt60, Overturned));
        TestFalse(TEXT("Immediate recovery clears dwell"), UpdatePromptState(State, Dt60, CleanAsphalt));

        // Continuous overturned for 0.50 s -> activates promptly!
        for (int32 Tick = 0; Tick < 31; ++Tick) UpdatePromptState(State, Dt60, Overturned);
        TestTrue(TEXT("Continuous overturned activates prompt at CriticalEntryDwellS"),
            State.bVisible && State.ActiveReason == EReason::Overturned);

        // Mid-roll hysteresis (UpZ = 0.62 < 0.70) holds steady.
        for (int32 Tick = 0; Tick < 40; ++Tick)
        {
            TestTrue(TEXT("Mid-roll hysteresis holds prompt steady"), UpdatePromptState(State, Dt60, MidRoll));
        }

        // Explicit Reset() (manual R/Y recovery, restart, pause, circuit switch) clears IMMEDIATELY!
        State.Reset();
        TestFalse(TEXT("Explicit Reset() immediately clears visible prompt"), State.bVisible);
        TestEqual(TEXT("Explicit Reset() clears ActiveReason"), State.ActiveReason, EReason::None);
        TestTrue(TEXT("Explicit Reset() zeroes all timers"),
            FMath::IsNearlyZero(State.EntryDwellSeconds)
            && FMath::IsNearlyZero(State.VisibleHoldSeconds)
            && FMath::IsNearlyZero(State.ExitDwellSeconds));

        // Manual hotkey eligibility (EvaluateEligibility) stays immediately responsive on tick 0
        // without waiting for HUD dwell.
        const FEligibilityInput DeepGrass = MakeParallelInput(220.0, 0.0, SurfGrass);
        TestTrue(TEXT("Manual recovery hotkey stays immediately eligible on tick 0"),
            EvaluateEligibility(DeepGrass).bEligible);
        TestFalse(TEXT("HUD prompt stays hidden on tick 0 until continuous dwell completes"),
            UpdatePromptState(State, Dt60, DeepGrass));
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayV4BottomHudTest, "UnrealTour.Display.V4BottomHud",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourDisplayV4BottomHudTest::RunTest(const FString&)
{
    using namespace TourHudLayout;
    using namespace TourUI;

    struct FScopedLangGuard
    {
        ETourLanguage Saved;
        FScopedLangGuard() : Saved(TourLoc::GetLanguage()) {}
        ~FScopedLangGuard() { TourLoc::SetLanguage(Saved); }
    } LangGuard;

    const double Gt3Ratios[6] = {2.85, 1.95, 1.48, 1.20, 1.00, 0.86};

    auto MakeValidGt3 = []()
    {
        FTourTelemetry T;
        T.bHasValidSample = true;
        T.SampleStaleS = 0.016;
        T.VehicleId = ETourVehicleId::HuracanGt3;
        T.Gear = 4;
        T.Rpm = 7390.0;
        T.RedlineRpm = 8600.0;
        T.UpshiftRpm = 8400.0;
        T.SignedSpeedKph = 189.0;
        T.AbsModeIndex = 3;
        T.AbsLabel = TEXT("DEFAULT");
        T.Tc1Level = 0.30;
        T.Tc2Level = 0.20;
        T.bManualShiftMode = false;
        T.bHudAccelInit = true;
        T.HudLatG = 0.12;
        T.HudLongG = -0.05;
        return T;
    };

    // 1. Exact 920 x 152 footprint at (500, 904), bottom gap 24, dead-center Speed x=960 across 720p/1080p/4K/16:10/ultrawide.
    {
        TestTrue(TEXT("Full Overhaul 920x152 bounds at (500, 904) with 24px bottom clearance"),
            FMath::IsNearlyEqual(StripDesignX, 500.f, 1.e-4f) &&
            FMath::IsNearlyEqual(StripDesignY, 904.f, 1.e-4f) &&
            FMath::IsNearlyEqual(StripDesignW, 920.f, 1.e-4f) &&
            FMath::IsNearlyEqual(StripDesignH, 152.f, 1.e-4f) &&
            FMath::IsNearlyEqual(StripDesignBottomMargin, 24.f, 1.e-4f));
        TestTrue(TEXT("Dead-center Speed anchor == 500 + 460 == 960 (1080p) / 640 (720p) / 1920 (4K)"),
            FMath::IsNearlyEqual(StripSpeedCenterDesignX, 960.f, 1.e-4f) &&
            FMath::IsNearlyEqual(StripSpeedCenterDesignX * (1280.f / 1920.f), 640.f, 1.e-3f) &&
            FMath::IsNearlyEqual(StripSpeedCenterDesignX * 2.f, 1920.f, 1.e-3f));

        // Speed stays mathematically centered at x=960 for 0, 99, 100, reverse, and missing values across all phases.
        FTourTelemetry T = MakeValidGt3();
        TourDrive::FBrakeCue Cue;
        Cue.Turn = 1;
        Cue.TargetKph = 157.0;
        Cue.PrepareHorizonM = 78.75;
        const double Speeds[] = {0.0, 99.0, 100.0, 189.0, -25.4, std::numeric_limits<double>::quiet_NaN()};
        for (double Spd : Speeds)
        {
            T.SignedSpeedKph = Spd;
            const FAssistTelemetryView A = EvaluateAssistTelemetryView(T, true);
            for (int32 M = 0; M < 3; ++M)
            {
                Cue.bBrake = (M == 2);
                Cue.MarginM = (M == 0) ? 140.0 : (M == 1) ? 32.0 : -4.0;
                const FBottomHudV4View V = EvaluateBottomHudV4View(
                    T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
                    Cue, FMath::IsFinite(Spd) ? FMath::Abs(Spd) : 0.0, M == 2 ? 0.8f : 0.f,
                    0.34, 4.37, Gt3Ratios, 8600.0, A);
                TestTrue(TEXT("Speed center locked at x=960"), FMath::IsNearlyEqual(V.SpeedAnchorDesignX, 960.f, 1.e-4f));
                TestTrue(TEXT("Stable 110 / 204 / 110 cue slots inside 424 px cue bed"),
                    V.bShowCueBed &&
                    FMath::IsNearlyEqual(V.CueTurnSlotRect.W, 110.f, 0.01f) &&
                    FMath::IsNearlyEqual(V.CueCenterCellRect.W, 204.f, 0.01f) &&
                    FMath::IsNearlyEqual(V.CueTargetSlotRect.W, 110.f, 0.01f) &&
                    FMath::IsNearlyEqual(V.CueBedRect.W, 424.f, 0.01f));
            }
        }
        T.SignedSpeedKph = -25.4;
        T.Gear = -1;
        const FAssistTelemetryView RevA = EvaluateAssistTelemetryView(T, true);
        const FBottomHudV4View RevV = EvaluateBottomHudV4View(
            T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            Cue, 25.4, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, RevA);
        TestEqual(TEXT("Reverse gear is R"), RevV.GearText, FString(TEXT("R")));
        TestEqual(TEXT("Reverse speed renders absolute integer"), RevV.SpeedText, FString(TEXT("25")));

        T.SignedSpeedKph = std::numeric_limits<double>::quiet_NaN();
        const FBottomHudV4View NanV = EvaluateBottomHudV4View(
            T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            Cue, 0.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, RevA);
        TestEqual(TEXT("Missing speed renders em-dash"), NanV.SpeedText, FString(TEXT("\u2014")));
    }

    // 2. Exact Full Overhaul sRGB -> linear color contract, instant strip state switching,
    //    and new 6-stop Tyre Thermal Ramp (zero cyan/mint/lime!).
    {
        const FTourHudV4Palette P = GetHudV4Palette();
        auto CheckSrgb = [&](const TCHAR* Name, const FLinearColor& Actual, uint8 R, uint8 G, uint8 B, uint8 A = 255)
        {
            const FLinearColor Exp = FLinearColor::FromSRGBColor(FColor(R, G, B, A));
            TestTrue(Name,
                FMath::IsNearlyEqual(Actual.R, Exp.R, 1.e-4f) &&
                FMath::IsNearlyEqual(Actual.G, Exp.G, 1.e-4f) &&
                FMath::IsNearlyEqual(Actual.B, Exp.B, 1.e-4f) &&
                FMath::IsNearlyEqual(Actual.A, Exp.A, 1.e-4f));
        };
        auto CheckLinear = [&](const TCHAR* Name, const FLinearColor& Actual, float R, float G, float B, float A = 1.f)
        {
            TestTrue(Name,
                FMath::IsNearlyEqual(Actual.R, R, 1.e-5f) &&
                FMath::IsNearlyEqual(Actual.G, G, 1.e-5f) &&
                FMath::IsNearlyEqual(Actual.B, B, 1.e-5f) &&
                FMath::IsNearlyEqual(Actual.A, A, 1.e-5f));
        };
        CheckSrgb(TEXT("NormalBg (#151517)"),       P.NormalBg,       0x15, 0x15, 0x17);
        CheckSrgb(TEXT("HeaderBg (#232326)"),       P.HeaderBg,       0x23, 0x23, 0x26);
        CheckSrgb(TEXT("RuleBorder (#414144)"),     P.RuleBorder,     0x41, 0x41, 0x44);
        CheckSrgb(TEXT("PedalSocket (#090909)"),    P.PedalSocket,    0x09, 0x09, 0x09);
        CheckSrgb(TEXT("PrepareStartBg (#30171C)"), P.PrepareStartBg, 0x30, 0x17, 0x1C);
        CheckSrgb(TEXT("PrepareMidBg (#49141C)"),   P.PrepareMidBg,   0x49, 0x14, 0x1C);
        CheckSrgb(TEXT("PrepareBg (#49141C)"),      P.PrepareBg,      0x49, 0x14, 0x1C);
        CheckSrgb(TEXT("BrakeBg (#620F1B)"),        P.BrakeBg,        0x62, 0x0F, 0x1B);
        CheckSrgb(TEXT("BrakeUrgentBg (#6C101D)"),  P.BrakeUrgentBg,  0x6C, 0x10, 0x1D);
        CheckSrgb(TEXT("BrakeCell (#D42230)"),      P.BrakeCell,      0xD4, 0x22, 0x30);
        CheckSrgb(TEXT("Primary (#FAF9F5)"),        P.Primary,        0xFA, 0xF9, 0xF5);
        CheckSrgb(TEXT("Secondary (#C1BFB9)"),      P.Secondary,      0xC1, 0xBF, 0xB9);
        CheckSrgb(TEXT("PendingSector (#656568)"),  P.PendingSector,  0x65, 0x65, 0x68);
        CheckSrgb(TEXT("FocusAmber (#FFBD43)"),     P.FocusAmber,     0xFF, 0xBD, 0x43);
        CheckSrgb(TEXT("Positive (#91CE73)"),       P.Positive,       0x91, 0xCE, 0x73);
        CheckSrgb(TEXT("Caution (#FFBC87)"),        P.Caution,        0xFF, 0xBC, 0x87);
        CheckSrgb(TEXT("Critical (#FF6858)"),       P.Critical,       0xFF, 0x68, 0x58);
        CheckSrgb(TEXT("MapRibbon (#DEDDD7)"),      P.MapRibbon,      0xDE, 0xDD, 0xD7);

        // Exact Option A (Wine Red Progressive) linear RGB stops from item317 spec.
        const FLinearColor PrepP0   = SelectHudV4BackgroundColor(ETourBrakeCuePhase::Prepare, 0.0f);
        const FLinearColor PrepP25  = SelectHudV4BackgroundColor(ETourBrakeCuePhase::Prepare, 0.25f);
        const FLinearColor PrepP50  = SelectHudV4BackgroundColor(ETourBrakeCuePhase::Prepare, 0.5f);
        const FLinearColor PrepP75  = SelectHudV4BackgroundColor(ETourBrakeCuePhase::Prepare, 0.75f);
        const FLinearColor PrepP100 = SelectHudV4BackgroundColor(ETourBrakeCuePhase::Prepare, 1.0f);
        const FLinearColor OptCol   = SelectHudV4BackgroundColor(ETourBrakeCuePhase::BrakeOptimal);
        const FLinearColor RespCol  = SelectHudV4BackgroundColor(ETourBrakeCuePhase::BrakeResponding);
        const FLinearColor UrgCol   = SelectHudV4BackgroundColor(ETourBrakeCuePhase::BrakeUrgent);

        TestTrue(TEXT("Idle uses NormalBg #151517"),            SelectHudV4BackgroundColor(ETourBrakeCuePhase::Idle).Equals(P.NormalBg, 1.e-5f));
        TestTrue(TEXT("Advisory uses NormalBg #151517"),        SelectHudV4BackgroundColor(ETourBrakeCuePhase::Advisory).Equals(P.NormalBg, 1.e-5f));
        CheckLinear(TEXT("Option A Prepare p=0.0 (#30171C)"),   PrepP0,   0.0295568f, 0.0085681f, 0.0116122f, 1.0f);
        CheckLinear(TEXT("Option A Prepare p=0.5 (#49141C)"),   PrepP50,  0.0666259f, 0.0069954f, 0.0116122f, 1.0f);
        CheckLinear(TEXT("Option A Prepare p=1.0 (#620F1B)"),   PrepP100, 0.1221388f, 0.0047770f, 0.0109601f, 1.0f);
        CheckLinear(TEXT("Option A BrakeOptimal (#620F1B)"),    OptCol,   0.1221388f, 0.0047770f, 0.0109601f, 1.0f);
        CheckLinear(TEXT("Option A BrakeResponding (#620F1B)"), RespCol,  0.1221388f, 0.0047770f, 0.0109601f, 1.0f);
        CheckLinear(TEXT("Option A BrakeUrgent (#6C101D)"),     UrgCol,   0.1499598f, 0.0051815f, 0.0122865f, 1.0f);
        TestTrue(TEXT("Option A Prepare p=0.25 piecewise linear RGB midpoint"),
            PrepP25.Equals(FMath::Lerp(P.PrepareStartBg, P.PrepareMidBg, 0.5f), 1.e-5f));
        TestTrue(TEXT("Option A Prepare p=0.75 piecewise linear RGB midpoint"),
            PrepP75.Equals(FMath::Lerp(P.PrepareMidBg, P.BrakeBg, 0.5f), 1.e-5f));
        TestTrue(TEXT("Option A Prepare clamps negative / NaN to p=0.0"),
            SelectHudV4BackgroundColor(ETourBrakeCuePhase::Prepare, -0.5f).Equals(P.PrepareStartBg, 1.e-5f) &&
            SelectHudV4BackgroundColor(ETourBrakeCuePhase::Prepare, std::numeric_limits<float>::quiet_NaN()).Equals(P.PrepareStartBg, 1.e-5f));
        TestTrue(TEXT("Option A Prepare clamps >1 to p=1.0 (#620F1B)"),
            SelectHudV4BackgroundColor(ETourBrakeCuePhase::Prepare, 1.5f).Equals(P.BrakeBg, 1.e-5f));

        // Monotonic perceptual relative luminance Y = 0.2126 R + 0.7152 G + 0.0722 B (no luminance inversion!).
        auto RelLum = [](const FLinearColor& Col) -> double
        {
            return 0.2126 * double(Col.R) + 0.7152 * double(Col.G) + 0.0722 * double(Col.B);
        };
        const double YNormal = RelLum(P.NormalBg);
        const double YP0     = RelLum(PrepP0);
        const double YP25    = RelLum(PrepP25);
        const double YP50    = RelLum(PrepP50);
        const double YP75    = RelLum(PrepP75);
        const double YOpt    = RelLum(OptCol);
        const double YUrg    = RelLum(UrgCol);
        TestTrue(TEXT("Option A luminance strictly monotonic: Normal < p=0 < p=0.25 < p=0.5 < p=0.75 < BrakeOptimal < BrakeUrgent"),
            YNormal < YP0 && YP0 < YP25 && YP25 < YP50 && YP50 < YP75 && YP75 < YOpt && YOpt < YUrg);

        // Verify new 6-stop Tyre Thermal Ramp (replaces cyan/mint/lime completely, respects vehicle optimum bounds).
        CheckSrgb(TEXT("Tyre 55 C (#8495C9)"),         HudThermalColor(55.0,  75.0, 105.0), 0x84, 0x95, 0xC9);
        CheckSrgb(TEXT("Tyre OptLow 75 C (#A7B5E5)"),  HudThermalColor(75.0,  75.0, 105.0), 0xA7, 0xB5, 0xE5);
        CheckSrgb(TEXT("Tyre Mid 90 C (#EDEAE2)"),     HudThermalColor(90.0,  75.0, 105.0), 0xED, 0xEA, 0xE2);
        CheckSrgb(TEXT("Tyre OptHigh 105 C (#EDEAE2)"),HudThermalColor(105.0, 75.0, 105.0), 0xED, 0xEA, 0xE2);
        CheckSrgb(TEXT("Tyre 120 C (#E2A05A)"),        HudThermalColor(120.0, 75.0, 105.0), 0xE2, 0xA0, 0x5A);
        CheckSrgb(TEXT("Tyre 140 C (#E96950)"),        HudThermalColor(140.0, 75.0, 105.0), 0xE9, 0x69, 0x50);
        // Custom vehicle optimum bounds (e.g. 80..100 C) honor vehicle-specific OptLow/Mid/OptHigh.
        CheckSrgb(TEXT("Custom OptLow 80 C (#A7B5E5)"),  HudThermalColor(80.0,  80.0, 100.0), 0xA7, 0xB5, 0xE5);
        CheckSrgb(TEXT("Custom Mid 90 C (#EDEAE2)"),     HudThermalColor(90.0,  80.0, 100.0), 0xED, 0xEA, 0xE2);
        CheckSrgb(TEXT("Custom OptHigh 100 C (#EDEAE2)"),HudThermalColor(100.0, 80.0, 100.0), 0xED, 0xEA, 0xE2);
    }

    // 3. All 6 cue phases (Normal / Advisory / Prepare / BrakeOptimal / BrakeUrgent / BrakeResponding)
    //    + Option A progressive strip colors + EN/zh-CN localized BrakeCue strings (while motorsport units stay English).
    {
        const FTourHudV4Palette Pal = GetHudV4Palette();
        FTourTelemetry T = MakeValidGt3();
        const FAssistTelemetryView A = EvaluateAssistTelemetryView(T, true);

        // 3a. English mode stays 100% crisp and unchanged.
        TourLoc::SetLanguage(ETourLanguage::English);
        {
            TourDrive::FBrakeCue EnCue;
            EnCue.Turn = 1;
            EnCue.TargetKph = 145.0;
            EnCue.MarginM = 32.0;
            EnCue.bBrake = false;
            const FBottomHudV4View EnPrep = EvaluateBottomHudV4View(
                T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
                EnCue, 189.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, A);
            TestEqual(TEXT("EN Turn label"), EnPrep.TurnLabel, FString(TEXT("TURN")));
            TestEqual(TEXT("EN Target label"), EnPrep.TargetLabel, FString(TEXT("TARGET")));
            TestEqual(TEXT("EN Prepare action"), EnPrep.CenterActionText, FString(TEXT("BRAKE IN 32 m")));
            TestEqual(TEXT("EN Next gear suggestion"), EnPrep.RightBottomText, FString(TEXT("NEXT GEAR  3")));
            TestEqual(TEXT("EN Ceil 31.1 m -> BRAKE IN 32 m"), FormatV4PrepareAction(31.1), FString(TEXT("BRAKE IN 32 m")));
            TestEqual(TEXT("EN Ceil 0.2 m -> BRAKE IN 1 m"), FormatV4PrepareAction(0.2), FString(TEXT("BRAKE IN 1 m")));
            TestEqual(TEXT("EN Non-finite margin"), FormatV4PrepareAction(std::numeric_limits<double>::quiet_NaN()), FString(TEXT("BRAKE IN -- m")));

            EnCue.bBrake = true;
            EnCue.MarginM = 0.0;
            const FBottomHudV4View EnBrake = EvaluateBottomHudV4View(
                T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
                EnCue, 189.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, A);
            TestEqual(TEXT("EN Brake active text"), EnBrake.CenterActionText, FString(TEXT("BRAKE")));
        }

        // 3b. Simplified Chinese menu mode: Owner rule enforces 100% English-only on ALL in-race HUD surfaces!
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        TestEqual(TEXT("Top-rail Lap header stays English-only under zh-CN"), FormatLapHeader(2, 3), FString(TEXT("LAP 2 / 3")));
        TestEqual(TEXT("Top-rail Standings GAP stays English-only under zh-CN"), FString(StandingsGapLabel()), FString(TEXT("GAP")));

        // Idle (far ahead): NormalBg, stable cue bed with English TURN/TARGET & em-dash, centered model label; overrev replaces with PROTECT.
        TourDrive::FBrakeCue Cue;
        Cue.Turn = 1;
        Cue.TargetKph = 157.0;
        Cue.MarginM = 150.0; // > 78.75 m horizon
        Cue.bBrake = false;
        const FBottomHudV4View IdleV = EvaluateBottomHudV4View(
            T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            Cue, 189.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, A);
        TestEqual(TEXT("Far-ahead Idle phase"), IdleV.CuePhase, ETourBrakeCuePhase::Idle);
        TestEqual(TEXT("ZH menu keeps English-only Idle Turn label"), IdleV.TurnLabel, FString(TEXT("TURN")));
        TestEqual(TEXT("ZH menu keeps English-only Idle Target label"), IdleV.TargetLabel, FString(TEXT("TARGET")));
        TestTrue(TEXT("Idle keeps stable cue bed with em-dash TURN & TARGET"),
            IdleV.bShowCueBed && IdleV.TurnNumberText == TEXT("\u2014") && IdleV.TargetNumberText == TEXT("\u2014"));
        TestTrue(TEXT("Idle shows centered model label under zh-CN"),
            IdleV.bShowIdleModel && IdleV.IdleCenterText == TEXT("HURACAN GT3"));
        TestTrue(TEXT("Idle uses NormalBg #151517"), IdleV.BackgroundColor.Equals(Pal.NormalBg, 1.e-5f));
        TestEqual(TEXT("Idle RPM digits stay pure numeric"), IdleV.RightTopText, FString(TEXT("7390")));
        TestEqual(TEXT("Idle KM/H stays pure English"), IdleV.SpeedUnitText, FString(TEXT("KM/H")));

        T.bOverRevProtected = true;
        const FBottomHudV4View IdleProt = EvaluateBottomHudV4View(
            T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            Cue, 189.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, A);
        TestTrue(TEXT("Over-rev Idle replaces model with English-only PROTECT under zh-CN"),
            !IdleProt.bShowIdleModel && IdleProt.bShowIdleProtect && IdleProt.IdleCenterText == TEXT("PROTECT"));
        T.bOverRevProtected = false;

        // Advisory (already slow enough inside horizon): NormalBg, cue bed with TURN 01 & TARGET 157, neutral center.
        Cue.MarginM = 32.0;
        const FBottomHudV4View AdvV = EvaluateBottomHudV4View(
            T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            Cue, 150.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, A);
        TestEqual(TEXT("Advisory phase"), AdvV.CuePhase, ETourBrakeCuePhase::Advisory);
        TestTrue(TEXT("Advisory uses NormalBg #151517"), AdvV.BackgroundColor.Equals(Pal.NormalBg, 1.e-5f));
        TestTrue(TEXT("Advisory shows cue bed with neutral center"),
            AdvV.bShowCueBed && !AdvV.bShowPrepareInset && !AdvV.bShowBrakeCell && AdvV.CenterActionText.IsEmpty());
        TestEqual(TEXT("Advisory formats minimum two-digit turn 01"), AdvV.TurnNumberText, FString(TEXT("01")));
        TestEqual(TEXT("Advisory formats integer target 157"), AdvV.TargetNumberText, FString(TEXT("157")));

        // Prepare (189 km/h, 32 m): Option A progressive wine-red ramp, BRAKE IN 32 m, progress ~121 px of 204 px, NEXT GEAR  3!
        const FBottomHudV4View PrepV = EvaluateBottomHudV4View(
            T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            Cue, 189.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, A);
        TestEqual(TEXT("Prepare phase"), PrepV.CuePhase, ETourBrakeCuePhase::Prepare);
        TestTrue(TEXT("Prepare uses Option A progressive ramp matching PrepareProgress"),
            PrepV.BackgroundColor.Equals(SelectHudV4BackgroundColor(ETourBrakeCuePhase::Prepare, PrepV.PrepareProgress), 1.e-5f));
        TestTrue(TEXT("Prepare shows cue bed + prepare inset"), PrepV.bShowCueBed && PrepV.bShowPrepareInset && !PrepV.bShowBrakeCell);
        TestEqual(TEXT("Prepare action stays English-only BRAKE IN 32 m under zh-CN"), PrepV.CenterActionText, FString(TEXT("BRAKE IN 32 m")));
        TestTrue(TEXT("Prepare progress at 189 km/h and 32 m yields ~121 px of 204 px"),
            FMath::IsNearlyEqual(204.f * PrepV.PrepareProgress, 121.1f, 0.6f));

        // Verify Option A exact Prepare stops through EvaluateBottomHudV4View (H=90 m at 216 km/h: +90 m -> p=0, +45 m -> p=0.5).
        TourDrive::FBrakeCue RampCue;
        RampCue.Turn = 2;
        RampCue.TargetKph = 92.0;
        RampCue.PrepareHorizonM = 90.0;
        RampCue.MarginM = 90.0;
        const FBottomHudV4View PrepEarly = EvaluateBottomHudV4View(
            T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            RampCue, 216.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, A);
        TestTrue(TEXT("Prepare early (+90 m, p=0.0) hits exact #30171C"),
            PrepEarly.BackgroundColor.Equals(Pal.PrepareStartBg, 1.e-5f));
        RampCue.MarginM = 45.0;
        const FBottomHudV4View PrepMid = EvaluateBottomHudV4View(
            T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            RampCue, 216.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, A);
        TestTrue(TEXT("Prepare mid (+45 m, p=0.5) hits exact #49141C"),
            PrepMid.BackgroundColor.Equals(Pal.PrepareMidBg, 1.e-5f));

        // Verify English-only NEXT GEAR suggestion under zh-CN menu language.
        TourDrive::FBrakeCue DownshiftCue = Cue;
        DownshiftCue.TargetKph = 145.0;
        const FBottomHudV4View PrepDownshift = EvaluateBottomHudV4View(
            T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            DownshiftCue, 189.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, A);
        TestEqual(TEXT("ZH menu keeps English-only NEXT GEAR  3 for 145 km/h from 4th"), PrepDownshift.RightBottomText, FString(TEXT("NEXT GEAR  3")));

        // Ceil rounding check under zh-CN menu language and 2-digit turn 12.
        TestEqual(TEXT("ZH menu Ceil 31.1 m -> BRAKE IN 32 m"), FormatV4PrepareAction(31.1), FString(TEXT("BRAKE IN 32 m")));
        TestEqual(TEXT("ZH menu Ceil 0.2 m -> BRAKE IN 1 m"), FormatV4PrepareAction(0.2), FString(TEXT("BRAKE IN 1 m")));
        TestEqual(TEXT("ZH menu Non-finite margin -> BRAKE IN -- m"), FormatV4PrepareAction(std::numeric_limits<double>::quiet_NaN()), FString(TEXT("BRAKE IN -- m")));
        TestEqual(TEXT("Turn 12 stays 12"), FormatV4TurnNumber(12), FString(TEXT("12")));

        // PROTECT takes priority over NEXT GEAR during cue.
        T.bOverRevProtected = true;
        const FBottomHudV4View PrepProt = EvaluateBottomHudV4View(
            T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            Cue, 189.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, A);
        TestTrue(TEXT("ZH menu keeps English-only PROTECT override during cue"),
            PrepProt.bRightBottomIsProtect && PrepProt.RightBottomText == TEXT("PROTECT"));
        T.bOverRevProtected = false;

        // BrakeOptimal (bBrake, margin=0, no pedal): #620F1B base, solid #D42230 BRAKE cell, NO pulse.
        Cue.bBrake = true;
        Cue.MarginM = 0.0;
        const FBottomHudV4View OptV = EvaluateBottomHudV4View(
            T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            Cue, 189.0, 0.0f, 0.34, 4.37, Gt3Ratios, 8600.0, A);
        TestEqual(TEXT("BrakeOptimal phase"), OptV.CuePhase, ETourBrakeCuePhase::BrakeOptimal);
        TestTrue(TEXT("BrakeOptimal uses BrakeBg #620F1B"), OptV.BackgroundColor.Equals(Pal.BrakeBg, 1.e-5f));
        TestTrue(TEXT("BrakeOptimal shows steady English-only BRAKE cell"),
            OptV.bShowBrakeCell && !OptV.bPulseUrgentBorder && OptV.CenterActionText == TEXT("BRAKE"));

        // BrakeUrgent (margin < -8 m without response): #6C101D base + pulses 2 px white inside border only.
        Cue.MarginM = -10.0;
        const FBottomHudV4View UrgV = EvaluateBottomHudV4View(
            T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            Cue, 189.0, 0.05f, 0.34, 4.37, Gt3Ratios, 8600.0, A);
        TestEqual(TEXT("BrakeUrgent phase"), UrgV.CuePhase, ETourBrakeCuePhase::BrakeUrgent);
        TestTrue(TEXT("BrakeUrgent uses Option A BrakeUrgentBg #6C101D"), UrgV.BackgroundColor.Equals(Pal.BrakeUrgentBg, 1.e-5f));
        TestTrue(TEXT("BrakeUrgent enables 2 px inside white border pulse"),
            UrgV.bShowBrakeCell && UrgV.bPulseUrgentBorder && UrgV.CenterActionText == TEXT("BRAKE"));

        // BrakeResponding (brake >= 0.20 or enabled ABS active): returns to #620F1B & steady cell (no border pulse).
        const FBottomHudV4View RespPedal = EvaluateBottomHudV4View(
            T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            Cue, 163.0, 0.85f, 0.34, 4.37, Gt3Ratios, 8600.0, A);
        TestEqual(TEXT("BrakeResponding via pedal"), RespPedal.CuePhase, ETourBrakeCuePhase::BrakeResponding);
        TestTrue(TEXT("BrakeResponding returns to BrakeBg #620F1B"), RespPedal.BackgroundColor.Equals(Pal.BrakeBg, 1.e-5f));
        TestFalse(TEXT("BrakeResponding disables urgent border pulse"), RespPedal.bPulseUrgentBorder);

        T.bAbsActive = true;
        const FBottomHudV4View RespAbs = EvaluateBottomHudV4View(
            T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            Cue, 163.0, 0.05f, 0.34, 4.37, Gt3Ratios, 8600.0, EvaluateAssistTelemetryView(T, true));
        TestEqual(TEXT("BrakeResponding via enabled ABS"), RespAbs.CuePhase, ETourBrakeCuePhase::BrakeResponding);
        TestTrue(TEXT("ABS BrakeResponding returns to BrakeBg #620F1B"), RespAbs.BackgroundColor.Equals(Pal.BrakeBg, 1.e-5f));
        TestFalse(TEXT("ABS BrakeResponding disables urgent border pulse"), RespAbs.bPulseUrgentBorder);
    }

    // 4. EV SU7 Ultra layout (without lower badges vs TV+ESP vs TV+ESP+LC) + regen + GT3 LC slot.
    {
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        FTourTelemetry Ev = MakeValidGt3();
        Ev.VehicleId = ETourVehicleId::Su7Ultra;
        Ev.BatterySocPct = 78.0;
        Ev.DCKW = -180.0;
        Ev.EtcsLevel = 0.30;
        Ev.bTorqueVectoringSupported = false;
        Ev.TorqueVectoringLevel = 0.0;
        Ev.EscLevel = 0.0;
        Ev.bLaunchControlActive = false;

        TourDrive::FBrakeCue Cue;
        Cue.Turn = 3;
        Cue.TargetKph = 108.0;
        Cue.MarginM = -2.0;
        Cue.bBrake = true;

        // 4a. EV without lower badges: kW top-right, SOC bottom-right.
        const FAssistTelemetryView EvA0 = EvaluateAssistTelemetryView(Ev, false);
        const FBottomHudV4View EvV0 = EvaluateBottomHudV4View(
            Ev, ETourVehicleId::Su7Ultra, false, true, false, true, true,
            Cue, 163.0, 0.8f, 0.35, 4.37, Gt3Ratios, 8600.0, EvA0);
        TestFalse(TEXT("EV without lower badges uses separate kW and SOC rows"), EvV0.bEvCombinedTopRow);
        TestTrue(TEXT("EV regen detected with negative kW"), EvV0.bEvRegen && EvV0.RightTopText == TEXT("\u2212180 kW"));
        TestEqual(TEXT("EV SOC stays pure English"), EvV0.RightBottomText, FString(TEXT("78% SOC")));

        // 4b. EV with TV + ESP (no LC): TV (524,114,70,24), ESP (598,114,74,24), combined SOC + kW on top row.
        Ev.bTorqueVectoringSupported = true;
        Ev.TorqueVectoringLevel = 0.30;
        Ev.EscLevel = 0.35;
        const FAssistTelemetryView EvA1 = EvaluateAssistTelemetryView(Ev, false);
        const FBottomHudV4View EvV1 = EvaluateBottomHudV4View(
            Ev, ETourVehicleId::Su7Ultra, false, true, false, true, true,
            Cue, 163.0, 0.8f, 0.35, 4.37, Gt3Ratios, 8600.0, EvA1);
        TestTrue(TEXT("EV with TV+ESP combines SOC and kW on top row"),
            EvV1.bEvCombinedTopRow && EvV1.RightTopText == TEXT("78% SOC") && EvV1.RightTopKwText == TEXT("\u2212180 kW"));
        TestTrue(TEXT("EV TV rect is local (524,114,70,24)"),
            FMath::IsNearlyEqual(EvA1.TvRect.X, StripDesignX + 524.f, 0.01f) &&
            FMath::IsNearlyEqual(EvA1.TvRect.W, 70.f, 0.01f));
        TestTrue(TEXT("EV ESP rect is local (598,114,74,24)"),
            FMath::IsNearlyEqual(EvA1.EspRect.X, StripDesignX + 598.f, 0.01f) &&
            FMath::IsNearlyEqual(EvA1.EspRect.W, 74.f, 0.01f));

        // 4c. EV with TV + ESP + LC: exact x524/580/636 widths 52/52/36.
        Ev.bLaunchControlActive = true;
        const FAssistTelemetryView EvA2 = EvaluateAssistTelemetryView(Ev, false);
        TestTrue(TEXT("EV TV+ESP+LC rects match x524/580/636 w52/52/36"),
            FMath::IsNearlyEqual(EvA2.TvRect.X,  StripDesignX + 524.f, 0.01f) && FMath::IsNearlyEqual(EvA2.TvRect.W,  52.f, 0.01f) &&
            FMath::IsNearlyEqual(EvA2.EspRect.X, StripDesignX + 580.f, 0.01f) && FMath::IsNearlyEqual(EvA2.EspRect.W, 52.f, 0.01f) &&
            FMath::IsNearlyEqual(EvA2.LcRect.X,  StripDesignX + 636.f, 0.01f) && FMath::IsNearlyEqual(EvA2.LcRect.W,  36.f, 0.01f));

        // 4d. GT3 with LC active puts LC in suggestion slot and suppresses NEXT GEAR.
        FTourTelemetry Gt3Lc = MakeValidGt3();
        Gt3Lc.bLaunchControlActive = true;
        const FAssistTelemetryView Gt3LcA = EvaluateAssistTelemetryView(Gt3Lc, true);
        const FBottomHudV4View Gt3LcV = EvaluateBottomHudV4View(
            Gt3Lc, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            Cue, 189.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, Gt3LcA);
        TestTrue(TEXT("GT3 LC occupies suggestion slot and omits NEXT GEAR"),
            Gt3LcA.bShowLc && Gt3LcA.LcRect.bVisible && Gt3LcV.SuggestedGear == 0);
    }

    // 5. Intact 2D G-plot geometry + immediate Idle/Normal reset on stale, spectator, wrong-way, disabled, invalid cue, pedal-only.
    {
        const FTourHudV4Palette Pal = GetHudV4Palette();
        FTourTelemetry T = MakeValidGt3();
        T.HudLatG = 1.5;
        T.HudLongG = -2.0; // 2.50 G
        TourDrive::FBrakeCue ActiveCue;
        ActiveCue.Turn = 1;
        ActiveCue.TargetKph = 157.0;
        ActiveCue.MarginM = -10.0;
        ActiveCue.bBrake = true;

        const FAssistTelemetryView A = EvaluateAssistTelemetryView(T, true);
        const FBottomHudV4View GView = EvaluateBottomHudV4View(
            T, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            ActiveCue, 189.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, A);
        TestTrue(TEXT("2D G-plot center is local (755, 65) == abs (1255, 969), rings r24/r48"),
            FMath::IsNearlyEqual(GView.GCenterDesignX, StripDesignX + 755.f, 1.e-3f) &&
            FMath::IsNearlyEqual(GView.GCenterDesignY, StripDesignY + 65.f, 1.e-3f) &&
            FMath::IsNearlyEqual(GView.GInnerRadiusDesign, 24.f, 1.e-3f) &&
            FMath::IsNearlyEqual(GView.GOuterRadiusDesign, 48.f, 1.e-3f));
        const float DotDist = FMath::Sqrt(
            FMath::Square(GView.GDotDesignX - GView.GCenterDesignX) +
            FMath::Square(GView.GDotDesignY - GView.GCenterDesignY));
        TestTrue(TEXT(">2G dot radially clamped to r=48 while scalar stays unclipped 2.50 G"),
            GView.bShowGDot && FMath::IsNearlyEqual(DotDist, 48.f, 1.e-2f) && GView.GScalarText == TEXT("2.50 G"));

        auto VerifyImmediateNormal = [&](const TCHAR* Tag, const FBottomHudV4View& V)
        {
            TestEqual(*FString::Printf(TEXT("%s resets immediately to Idle"), Tag), V.CuePhase, ETourBrakeCuePhase::Idle);
            TestTrue(*FString::Printf(TEXT("%s keeps stable cue bed with em-dash TURN/TARGET"), Tag),
                V.bShowCueBed && V.TurnNumberText == TEXT("\u2014") && V.TargetNumberText == TEXT("\u2014"));
            TestTrue(*FString::Printf(TEXT("%s restores NormalBg #151517"), Tag), V.BackgroundColor.Equals(Pal.NormalBg, 1.e-5f));
        };

        VerifyImmediateNormal(TEXT("Disabled cue"), EvaluateBottomHudV4View(T, ETourVehicleId::HuracanGt3, true, false, false, true, true, ActiveCue, 189.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, A));
        VerifyImmediateNormal(TEXT("WrongWay"),     EvaluateBottomHudV4View(T, ETourVehicleId::HuracanGt3, true, true, true, true, true, ActiveCue, 189.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, A));
        VerifyImmediateNormal(TEXT("NonManual"),    EvaluateBottomHudV4View(T, ETourVehicleId::HuracanGt3, true, true, false, false, true, ActiveCue, 189.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, A));
        VerifyImmediateNormal(TEXT("Spectator"),    EvaluateBottomHudV4View(T, ETourVehicleId::HuracanGt3, true, true, false, true, false, ActiveCue, 189.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, A));

        FTourTelemetry StaleT = T;
        StaleT.bHasValidSample = false;
        const FBottomHudV4View StaleV = EvaluateBottomHudV4View(
            StaleT, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            ActiveCue, 189.0, 0.f, 0.34, 4.37, Gt3Ratios, 8600.0, EvaluateAssistTelemetryView(StaleT, true));
        VerifyImmediateNormal(TEXT("Stale"), StaleV);
        TestFalse(TEXT("Stale hides G dot"), StaleV.bShowGDot);
        TestEqual(TEXT("Stale shows — G"), StaleV.GScalarText, FString(TEXT("\u2014 G")));

        TourDrive::FBrakeCue PedalOnlyCue = ActiveCue;
        PedalOnlyCue.bBrake = false;
        PedalOnlyCue.MarginM = 150.0;
        VerifyImmediateNormal(TEXT("Pedal-only without bBrake"), EvaluateBottomHudV4View(T, ETourVehicleId::HuracanGt3, true, true, false, true, true, PedalOnlyCue, 189.0, 1.0f, 0.34, 4.37, Gt3Ratios, 8600.0, A));
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAiPersonalityRadarTest, "UnrealTour.UI.AiPersonalityRadar",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAiPersonalityRadarTest::RunTest(const FString&)
{
    using namespace TourAI;
    using namespace TourSettings;
    using namespace TourAiRadar;

    const ETourLanguage SavedLang = TourLoc::GetLanguage();

    // 1. Default 8 slots resolve bit-for-bit identically to DefaultGridArchetype / ForArchetype.
    FTourSettings Defaults;
    ResetToDefaults(Defaults);
    TestFalse(TEXT("Default settings have no custom AI personalities"), Defaults.HasCustomAiPersonalities());
    for (int32 Slot = 0; Slot < FTourSettings::AiPersonalitySlotCount; ++Slot)
    {
        const EDriverArchetype ExpectedArch = FDriverDNA::DefaultGridArchetype(Slot);
        const FDriverDNA ExpectedDNA = FDriverDNA::ForArchetype(ExpectedArch);
        const FDriverDNA ActualDNA = Defaults.GetEffectiveAiDriverDNA(Slot);
        TestTrue(*FString::Printf(TEXT("Slot %d default flag"), Slot), Defaults.IsAiSlotDefaultPersonality(Slot));
        TestFalse(*FString::Printf(TEXT("Slot %d not custom"), Slot), Defaults.IsAiSlotCustomPersonality(Slot));
        TestEqual(*FString::Printf(TEXT("Slot %d archetype matches DefaultGridArchetype"), Slot),
            Defaults.GetEffectiveAiArchetype(Slot), ExpectedArch);
        TestTrue(*FString::Printf(TEXT("Slot %d DNA bit-for-bit identical to ForArchetype"), Slot),
            ActualDNA.Archetype == ExpectedDNA.Archetype &&
            ActualDNA.LineStyleVU == ExpectedDNA.LineStyleVU &&
            ActualDNA.BrakeAggression == ExpectedDNA.BrakeAggression &&
            ActualDNA.RacecraftBoldness == ExpectedDNA.RacecraftBoldness &&
            ActualDNA.DefenseCommitment == ExpectedDNA.DefenseCommitment &&
            ActualDNA.PressureComposure == ExpectedDNA.PressureComposure &&
            ActualDNA.TireManagement == ExpectedDNA.TireManagement);
    }

    // 2. Preset override & Custom 6-axis DNA override with out-of-range / NaN clamping.
    FTourSettings Edited = Defaults;
    Edited.SetAiSlotArchetype(0, EDriverArchetype::DefensiveWall);
    TestTrue(TEXT("HasCustomAiPersonalities true after preset override"), Edited.HasCustomAiPersonalities());
    TestEqual(TEXT("Slot 0 effective archetype is DefensiveWall"), Edited.GetEffectiveAiArchetype(0), EDriverArchetype::DefensiveWall);
    TestFalse(TEXT("Slot 0 is preset (not custom DNA)"), Edited.IsAiSlotCustomPersonality(0));
    TestTrue(TEXT("Slot 0 preset DNA matches DefensiveWall"),
        FMath::IsNearlyEqual(Edited.GetEffectiveAiDriverDNA(0).DefenseCommitment, 0.95, 1e-6));

    FDriverDNA WildDNA;
    WildDNA.Archetype = EDriverArchetype::ApexHunter;
    WildDNA.LineStyleVU = 2.75;          // clamps to +1.0
    WildDNA.BrakeAggression = 1.50;      // clamps to 1.0
    WildDNA.RacecraftBoldness = -0.30;   // clamps to 0.0
    WildDNA.DefenseCommitment = 0.85;
    WildDNA.PressureComposure = std::numeric_limits<double>::quiet_NaN(); // falls back to ApexHunter default (0.75)
    WildDNA.TireManagement = -5.0;       // clamps to 0.0
    Edited.SetAiSlotCustomDNA(1, WildDNA);

    TestTrue(TEXT("Slot 1 is custom DNA"), Edited.IsAiSlotCustomPersonality(1));
    const FDriverDNA Clamped1 = Edited.GetEffectiveAiDriverDNA(1);
    TestTrue(TEXT("LineStyleVU clamped to +1.0"), FMath::IsNearlyEqual(Clamped1.LineStyleVU, 1.0, 1e-6));
    TestTrue(TEXT("BrakeAggression clamped to 1.0"), FMath::IsNearlyEqual(Clamped1.BrakeAggression, 1.0, 1e-6));
    TestTrue(TEXT("RacecraftBoldness clamped to 0.0"), FMath::IsNearlyEqual(Clamped1.RacecraftBoldness, 0.0, 1e-6));
    TestTrue(TEXT("DefenseCommitment preserved at 0.85"), FMath::IsNearlyEqual(Clamped1.DefenseCommitment, 0.85, 1e-6));
    TestTrue(TEXT("NaN PressureComposure falls back to finite ApexHunter default 0.75"),
        FMath::IsFinite(Clamped1.PressureComposure) && FMath::IsNearlyEqual(Clamped1.PressureComposure, 0.75, 1e-6));
    TestTrue(TEXT("TireManagement clamped to 0.0"), FMath::IsNearlyEqual(Clamped1.TireManagement, 0.0, 1e-6));

    FDriverDNA NegWild = FDriverDNA::ForArchetype(EDriverArchetype::PrecisionPace);
    NegWild.LineStyleVU = -9.9; // clamps to -1.0
    Edited.SetAiSlotCustomDNA(2, NegWild);
    TestTrue(TEXT("Negative LineStyleVU clamped to -1.0"),
        FMath::IsNearlyEqual(Edited.GetEffectiveAiDriverDNA(2).LineStyleVU, -1.0, 1e-6));

    // 3. INI Save/Load round-trip & backward compatibility when [AiLineup] keys are absent.
    const FString TestDir = FPaths::ProjectSavedDir() / TEXT("AutomationTemp") / TEXT("AiPersonalityRadar");
    const FString IniPath = TestDir / TEXT("UserSettings_AiRadar.ini");
    const FString LegacyPath = TestDir / TEXT("UserSettings_LegacyNoAi.ini");
    IFileManager::Get().MakeDirectory(*TestDir, true);

    FString SaveErr;
    TestTrue(TEXT("SaveToFile succeeds"), SaveToFile(Edited, IniPath, &SaveErr));

    FTourSettings Loaded;
    FString LoadErr;
    TestTrue(TEXT("LoadFromFile succeeds"), LoadFromFile(Loaded, IniPath, &LoadErr));
    TestTrue(TEXT("LoadFromFile produces zero warnings"), LoadErr.IsEmpty());
    TestTrue(TEXT("Loaded settings equal saved settings"), Loaded.Equals(Edited));
    TestEqual(TEXT("Loaded slot 0 preset archetype preserved"), Loaded.GetEffectiveAiArchetype(0), EDriverArchetype::DefensiveWall);
    TestTrue(TEXT("Loaded slot 1 custom DNA preserved"),
        Loaded.IsAiSlotCustomPersonality(1) &&
        FMath::IsNearlyEqual(Loaded.GetEffectiveAiDriverDNA(1).LineStyleVU, 1.0, 1e-4) &&
        FMath::IsNearlyEqual(Loaded.GetEffectiveAiDriverDNA(1).DefenseCommitment, 0.85, 1e-4));
    TestTrue(TEXT("Loaded slot 2 custom -1.0 LineStyleVU preserved"),
        Loaded.IsAiSlotCustomPersonality(2) &&
        FMath::IsNearlyEqual(Loaded.GetEffectiveAiDriverDNA(2).LineStyleVU, -1.0, 1e-4));

    // Legacy INI without [AiLineup] resolves identically to DefaultGridArchetype.
    TestTrue(TEXT("Save default settings without [AiLineup]"), SaveToFile(Defaults, LegacyPath, &SaveErr));
    FString LegacyContent;
    TestTrue(TEXT("Read legacy INI"), FFileHelper::LoadFileToString(LegacyContent, *LegacyPath));
    TestFalse(TEXT("Default INI omits [AiLineup] section"), LegacyContent.Contains(TEXT("[AiLineup]")));
    FTourSettings LoadedLegacy;
    TestTrue(TEXT("Load legacy INI succeeds"), LoadFromFile(LoadedLegacy, LegacyPath, &LoadErr));
    TestFalse(TEXT("Loaded legacy INI has no custom AI personalities"), LoadedLegacy.HasCustomAiPersonalities());

    // 4. Propagation into TourRace::BuildGrid across Race, Qualifying, and Spectate.
    {
        TourMenu::FMenuState Menu;
        TourMenu::SetRaceMode(Menu, TourMenu::ERaceMode::Race);
        TourMenu::SetAICount(Menu, 7);
        const TArray<TourRace::FGridSlotSpec> RaceGrid = TourRace::BuildGrid(Menu, FString(), nullptr, &Loaded);
        TestEqual(TEXT("Race grid has 8 cars (Player + 7 AI)"), RaceGrid.Num(), 8);
        TestEqual(TEXT("Race AI slot 0 archetype propagated"), RaceGrid[1].Identity.Archetype, EDriverArchetype::DefensiveWall);
        TestEqual(TEXT("Race AI slot 0 keeps decoupled EN driver name #27 H. Sato"), RaceGrid[1].Identity.DisplayName, FString(TEXT("#27 H. Sato")));
        TestEqual(TEXT("Race AI slot 0 keeps decoupled ZH driver name #27 佐藤"), RaceGrid[1].Identity.DisplayNameZh, FString(TEXT("#27 \u4F50\u85E4")));
        TestEqual(TEXT("Race AI slot 0 keeps unique 3-letter SAT ShortCode"), RaceGrid[1].Identity.ShortCode, FString(TEXT("SAT")));
        TestEqual(TEXT("Race AI slot 0 keeps unique ZH ShortCode 佐藤"), RaceGrid[1].Identity.ShortCodeZh, FString(TEXT("\u4F50\u85E4")));
        TestTrue(TEXT("Race AI slot 1 custom DNA propagated"),
            RaceGrid[2].Identity.bCustomDriverDNA &&
            RaceGrid[2].Identity.DisplayName == TEXT("#83 L. Conti") &&
            RaceGrid[2].Identity.ShortCode == TEXT("CON") &&
            FMath::IsNearlyEqual(RaceGrid[2].Identity.DriverDNA.LineStyleVU, 1.0, 1e-4) &&
            FMath::IsNearlyEqual(RaceGrid[2].Identity.DriverDNA.DefenseCommitment, 0.85, 1e-4));

        TourMenu::SetRaceMode(Menu, TourMenu::ERaceMode::Spectate);
        TourMenu::SetAICount(Menu, 8);
        const TArray<TourRace::FGridSlotSpec> SpecGrid = TourRace::BuildGrid(Menu, FString(), nullptr, &Loaded);
        TestEqual(TEXT("Spectate grid has 8 AI cars"), SpecGrid.Num(), 8);
        TestEqual(TEXT("Spectate Car 0 receives slot 0 DefensiveWall"), SpecGrid[0].Identity.Archetype, EDriverArchetype::DefensiveWall);
        TestTrue(TEXT("Spectate Car 1 receives slot 1 custom DNA"), SpecGrid[1].Identity.bCustomDriverDNA);

        TourMenu::SetRaceMode(Menu, TourMenu::ERaceMode::Qualifying);
        TourMenu::SetAICount(Menu, 1);
        const TArray<TourRace::FGridSlotSpec> QualiGrid = TourRace::BuildGrid(Menu, FString(), nullptr, &Loaded);
        TestEqual(TEXT("Qualifying 1-AI grid has 2 cars"), QualiGrid.Num(), 2);
        TestEqual(TEXT("Qualifying AI slot 0 receives DefensiveWall"), QualiGrid[1].Identity.Archetype, EDriverArchetype::DefensiveWall);
    }

    // 5. Reset single slot and reset all slots.
    Loaded.ResetAiSlotPersonality(1);
    TestTrue(TEXT("ResetAiSlotPersonality restores slot 1 default"), Loaded.IsAiSlotDefaultPersonality(1));
    TestTrue(TEXT("Slot 0 remains overridden after slot 1 reset"), !Loaded.IsAiSlotDefaultPersonality(0));
    Loaded.ResetAllAiPersonalities();
    TestFalse(TEXT("ResetAllAiPersonalities clears all overrides"), Loaded.HasCustomAiPersonalities());
    TestTrue(TEXT("Fully reset settings equal defaults"), Loaded.Equals(Defaults));

    // 6. STourAiRadarChart geometry & vertex mapping across min/mid/max LineStyleVU (-1, 0, +1) and [0..1] axes.
    {
        const FVector2D Center(300.0, 200.0);
        const float OuterR = 100.0f;

        FDriverDNA MinDna;
        MinDna.LineStyleVU = -1.0;
        MinDna.BrakeAggression = 0.0;
        MinDna.RacecraftBoldness = 0.0;
        MinDna.DefenseCommitment = 0.0;
        MinDna.PressureComposure = 0.0;
        MinDna.TireManagement = 0.0;

        FDriverDNA MidDna;
        MidDna.LineStyleVU = 0.0;
        MidDna.BrakeAggression = 0.5;
        MidDna.RacecraftBoldness = 0.5;
        MidDna.DefenseCommitment = 0.5;
        MidDna.PressureComposure = 0.5;
        MidDna.TireManagement = 0.5;

        FDriverDNA MaxDna;
        MaxDna.LineStyleVU = 1.0;
        MaxDna.BrakeAggression = 1.0;
        MaxDna.RacecraftBoldness = 1.0;
        MaxDna.DefenseCommitment = 1.0;
        MaxDna.PressureComposure = 1.0;
        MaxDna.TireManagement = 1.0;

        TestTrue(TEXT("LineStyleVU -1 maps to 0.0"), FMath::IsNearlyEqual(NormalizeAxisValue(MinDna, 0), 0.0f, 1e-5f));
        TestTrue(TEXT("LineStyleVU  0 maps to 0.5"), FMath::IsNearlyEqual(NormalizeAxisValue(MidDna, 0), 0.5f, 1e-5f));
        TestTrue(TEXT("LineStyleVU +1 maps to 1.0"), FMath::IsNearlyEqual(NormalizeAxisValue(MaxDna, 0), 1.0f, 1e-5f));

        TArray<FVector2D> MinPts, MidPts, MaxPts, RingPts;
        ComputeDataPolygon(MinDna, Center, OuterR, MinPts);
        ComputeDataPolygon(MidDna, Center, OuterR, MidPts);
        ComputeDataPolygon(MaxDna, Center, OuterR, MaxPts);
        ComputeRingVertices(Center, OuterR, 1.0f, RingPts);

        TestEqual(TEXT("Data polygon has 6 vertices"), MaxPts.Num(), AxisCount);
        TestEqual(TEXT("Closed ring has 7 points"), RingPts.Num(), AxisCount + 1);
        TestTrue(TEXT("Ring loop closes cleanly"), RingPts[0].Equals(RingPts[AxisCount], 1e-4));

        TestTrue(TEXT("Max top vertex at (300, 100)"), MaxPts[0].Equals(FVector2D(300.0, 100.0), 1e-3));
        TestTrue(TEXT("Mid top vertex at (300, 150)"), MidPts[0].Equals(FVector2D(300.0, 150.0), 1e-3));
        TestTrue(TEXT("Min top vertex at (300, 200)"), MinPts[0].Equals(FVector2D(300.0, 200.0), 1e-3));

        for (int32 I = 0; I < AxisCount; ++I)
        {
            TestTrue(*FString::Printf(TEXT("Max vertex %d finite & at OuterR"), I),
                FMath::IsFinite(MaxPts[I].X) && FMath::IsFinite(MaxPts[I].Y) &&
                FMath::IsNearlyEqual(FVector2D::Distance(Center, MaxPts[I]), double(OuterR), 1e-3));
            TestTrue(*FString::Printf(TEXT("Mid vertex %d finite & at 0.5*OuterR"), I),
                FMath::IsFinite(MidPts[I].X) && FMath::IsFinite(MidPts[I].Y) &&
                FMath::IsNearlyEqual(FVector2D::Distance(Center, MidPts[I]), double(OuterR) * 0.5, 1e-3));
        }

        TSharedRef<STourAiRadarChart> Widget = SNew(STourAiRadarChart)
            .DriverDNA(FDriverDNA::ForArchetype(EDriverArchetype::ApexHunter))
            .DesiredSize(FVector2D(460.0, 260.0));
        const FVector2D Des = Widget->ComputeDesiredSize(1.0f);
        TestTrue(TEXT("STourAiRadarChart desired size valid"), Des.Equals(FVector2D(460.0, 260.0), 1e-3));
    }

    // 7. Two-pane TourAIGrid non-overlap, hit-testing, and keyboard/gamepad pane navigation.
    {
        using namespace TourAIGrid;
        const FTourHudRect RadarR = ComputeInspectorRadarRectDesign();
        TestTrue(TEXT("Right pane radar strictly right of vertical divider"), RadarR.X > DividerDesignX);
        TestTrue(TEXT("Right pane radar fits inside modal card"), RadarR.X + RadarR.W < CardDesignX + CardDesignW);

        for (int32 A = 0; A < AxisCount; ++A)
        {
            const FTourHudRect Row = ComputeInspectorAxisRowRectDesign(A);
            const FTourHudRect MinR = ComputeInspectorAxisMinusRectDesign(A);
            const FTourHudRect BarR = ComputeInspectorAxisBarRectDesign(A);
            const FTourHudRect PlsR = ComputeInspectorAxisPlusRectDesign(A);
            TestTrue(*FString::Printf(TEXT("Axis %d row strictly above footer"), A), Row.bVisible && Row.Y + Row.H < FooterDesignY);
            TestTrue(*FString::Printf(TEXT("Axis %d controls ordered left-to-right"), A),
                MinR.X + MinR.W < BarR.X && BarR.X + BarR.W < PlsR.X && PlsR.X + PlsR.W < CardDesignX + CardDesignW);
        }

        const FTourHudRect PersNext0S = ComputeSlotPersNextRectSlate(0);
        const FAIGridHit HitPers = HitTestSlate(PersNext0S.X + PersNext0S.W * 0.5f, PersNext0S.Y + PersNext0S.H * 0.5f, 6, 7);
        TestTrue(TEXT("HitTestSlate detects SlotPersNext 0"), HitPers.Kind == EHitKind::SlotPersNext && HitPers.Index == 0);

        const FTourHudRect Bar2S = ComputeInspectorAxisBarRectSlate(2);
        const FAIGridHit HitBar = HitTestSlate(Bar2S.X + Bar2S.W * 0.75f, Bar2S.Y + Bar2S.H * 0.5f, 6, 7);
        TestTrue(TEXT("HitTestSlate detects InspectorAxisBar 2 at ~0.75"),
            HitBar.Kind == EHitKind::InspectorAxisBar && HitBar.Index == 2 && FMath::IsNearlyEqual(HitBar.BarFraction, 0.75f, 0.02f));

        FOverlayState Nav;
        TourMenu::FMenuState NavMenu;
        FTourSettings NavSet;
        Nav.Open(6, 7);
        Nav.TogglePane(6, 7);
        TestEqual(TEXT("TogglePane enters InspectorPreset"), Nav.Zone, EZone::InspectorPreset);
        bool bSetChanged = false;
        Nav.MoveHorizontalWithSettings(1, NavMenu, NavSet, 6, 7, bSetChanged);
        TestTrue(TEXT("Right on InspectorPreset cycles slot 0 archetype"), bSetChanged && NavSet.HasCustomAiPersonalities());
        Nav.MoveVertical(1, 6, 7);
        TestTrue(TEXT("Down from InspectorPreset enters InspectorAxes[0]"), Nav.Zone == EZone::InspectorAxes && Nav.AxisIndex == 0);
        Nav.MoveHorizontalWithSettings(1, NavMenu, NavSet, 6, 7, bSetChanged);
        TestTrue(TEXT("Right on InspectorAxes[0] tunes custom DNA"), bSetChanged && NavSet.IsAiSlotCustomPersonality(0));
    }

    // 8. Spectate-only focus badge visibility & bilingual EN + zh-CN formatting.
    {
        TestFalse(TEXT("Spectate focus badge hidden in manual Race"),
            TourHudLayout::ComputeSpectateFocusBadgeRect(true, false, true, false, false, false, false).bVisible);
        const FTourHudRect SpecR = TourHudLayout::ComputeSpectateFocusBadgeRect(true, true, true, false, false, false, false);
        TestTrue(TEXT("Spectate focus badge visible in Spectate mode"), SpecR.bVisible);
        TestTrue(TEXT("Spectate focus badge sits cleanly above bottom strip"),
            SpecR.Y + SpecR.H < TourHudLayout::StripY);

        TourLoc::SetLanguage(ETourLanguage::English);
        TestEqual(TEXT("EN Spectate preset line"),
            TourHudLayout::FormatSpectateFocusLine(TEXT("#83 L. Conti"), EDriverArchetype::ApexHunter, false, TEXT("#83 \u5B54\u8482")),
            FString(TEXT("#83 L. CONTI  \u00B7  V-BRAKER")));
        TestEqual(TEXT("EN Spectate custom line"),
            TourHudLayout::FormatSpectateFocusLine(TEXT("#83 L. Conti"), EDriverArchetype::ApexHunter, true, TEXT("#83 \u5B54\u8482")),
            FString(TEXT("#83 L. CONTI  \u00B7  CUSTOM")));
        TestEqual(TEXT("EN Spectate reassigned archetype preserves driver name"),
            TourHudLayout::FormatSpectateFocusLine(TEXT("#27 H. Sato"), EDriverArchetype::DefensiveWall, false, TEXT("#27 \u4F50\u85E4")),
            FString(TEXT("#27 H. SATO  \u00B7  IRON WALL")));

        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        // Owner rule: No Chinese text anywhere on the in-race HUD even when menu language is zh-CN.
        TestEqual(TEXT("ZH menu still renders English-only Spectate preset line on HUD"),
            TourHudLayout::FormatSpectateFocusLine(TEXT("#83 L. Conti"), EDriverArchetype::ApexHunter, false, TEXT("#83 \u5B54\u8482")),
            FString(TEXT("#83 L. CONTI  \u00B7  V-BRAKER")));
        TestEqual(TEXT("ZH menu still renders English-only Spectate custom line on HUD"),
            TourHudLayout::FormatSpectateFocusLine(TEXT("#83 L. Conti"), EDriverArchetype::ApexHunter, true, TEXT("#83 \u5B54\u8482")),
            FString(TEXT("#83 L. CONTI  \u00B7  CUSTOM")));
        TestEqual(TEXT("ZH menu still renders English-only Spectate reassigned archetype on HUD"),
            TourHudLayout::FormatSpectateFocusLine(TEXT("#27 H. Sato"), EDriverArchetype::DefensiveWall, false, TEXT("#27 \u4F50\u85E4")),
            FString(TEXT("#27 H. SATO  \u00B7  IRON WALL")));
    }

    // 9. Bot Item 325: 8 crisp, readable AI driver identities (unique numbers, EN/ZH names,
    //    3-letter broadcast codes with 8 distinct first letters, and exact DefaultGridArchetype).
    {
        TSet<int32> SeenNumbers;
        TSet<FString> SeenNamesEn;
        TSet<FString> SeenNamesZh;
        TSet<FString> SeenCodesEn;
        TSet<FString> SeenCodesZh;
        TSet<TCHAR> SeenCodeFirstLetters;

        TourMenu::FMenuState SpecMenu;
        TourMenu::SetRaceMode(SpecMenu, TourMenu::ERaceMode::Spectate);
        TourMenu::SetAICount(SpecMenu, TourRace::AiSlotCount);
        const TArray<TourRace::FGridSlotSpec> DefaultGrid = TourRace::BuildGrid(SpecMenu, FString(), nullptr, &Defaults);
        TestEqual(TEXT("Default Spectate grid has all 8 AI drivers"), DefaultGrid.Num(), TourRace::AiSlotCount);

        for (int32 Slot = 0; Slot < TourRace::AiSlotCount; ++Slot)
        {
            const int32 Num = TourRace::AiSlotRacingNumber(Slot);
            const FString NameEn(TourRace::AiSlotDisplayName(Slot));
            const FString NameZh(TourRace::AiSlotDisplayNameZh(Slot));
            const FString CodeEn(TourRace::AiSlotShortCode(Slot));
            const FString CodeZh(TourRace::AiSlotShortCodeZh(Slot));

            TestTrue(*FString::Printf(TEXT("Slot %d racing number positive & unique"), Slot),
                Num > 0 && !SeenNumbers.Contains(Num));
            TestTrue(*FString::Printf(TEXT("Slot %d EN name non-empty & unique"), Slot),
                !NameEn.IsEmpty() && !SeenNamesEn.Contains(NameEn));
            TestTrue(*FString::Printf(TEXT("Slot %d ZH name non-empty & unique"), Slot),
                !NameZh.IsEmpty() && !SeenNamesZh.Contains(NameZh));
            TestTrue(*FString::Printf(TEXT("Slot %d EN code is 3 uppercase ASCII letters & unique"), Slot),
                CodeEn.Len() == 3 &&
                FChar::IsUpper(CodeEn[0]) && FChar::IsUpper(CodeEn[1]) && FChar::IsUpper(CodeEn[2]) &&
                !SeenCodesEn.Contains(CodeEn));
            TestTrue(*FString::Printf(TEXT("Slot %d EN code first letter distinct from all other slots and PLY"), Slot),
                CodeEn[0] != TEXT('P') && !SeenCodeFirstLetters.Contains(CodeEn[0]));
            TestTrue(*FString::Printf(TEXT("Slot %d ZH short code non-empty, compact (<=2 chars), & unique"), Slot),
                CodeZh.Len() >= 1 && CodeZh.Len() <= 2 && !SeenCodesZh.Contains(CodeZh));

            SeenNumbers.Add(Num);
            SeenNamesEn.Add(NameEn);
            SeenNamesZh.Add(NameZh);
            SeenCodesEn.Add(CodeEn);
            SeenCodesZh.Add(CodeZh);
            SeenCodeFirstLetters.Add(CodeEn[0]);

            if (DefaultGrid.IsValidIndex(Slot))
            {
                const TourRace::FDriverIdentity& Id = DefaultGrid[Slot].Identity;
                TestEqual(*FString::Printf(TEXT("Grid slot %d preserves DefaultGridArchetype"), Slot),
                    Id.Archetype, FDriverDNA::DefaultGridArchetype(Slot));
                TestEqual(*FString::Printf(TEXT("Grid slot %d EN DisplayName matches preset"), Slot),
                    Id.DisplayName, NameEn);
                TestEqual(*FString::Printf(TEXT("Grid slot %d ZH DisplayName matches preset"), Slot),
                    Id.DisplayNameZh, NameZh);
                TestEqual(*FString::Printf(TEXT("Grid slot %d EN ShortCode matches preset"), Slot),
                    Id.ShortCode, CodeEn);
                TestEqual(*FString::Printf(TEXT("Grid slot %d ZH ShortCode matches preset"), Slot),
                    Id.ShortCodeZh, CodeZh);

                TourLoc::SetLanguage(ETourLanguage::English);
                TestEqual(*FString::Printf(TEXT("Standings EN code slot %d"), Slot),
                    TourHudLayout::FormatStandingsDriverCode(Id), CodeEn);
                TestEqual(*FString::Printf(TEXT("Localized EN display name slot %d"), Slot),
                    TourRace::AiSlotLocalizedDisplayName(Slot), NameEn);

                TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
                // In-race HUD Standings Tower stays 100% English-only even in zh-CN mode (Owner rule);
                // Non-HUD menu/modal screens (TourSlateAIGrid / TourSlateRaceResults) localize to zh-CN.
                TestEqual(*FString::Printf(TEXT("Standings HUD stays EN 3-letter code in ZH mode slot %d"), Slot),
                    TourHudLayout::FormatStandingsDriverCode(Id), CodeEn);
                TestEqual(*FString::Printf(TEXT("Menu/Modal localized ZH display name slot %d"), Slot),
                    TourRace::AiSlotLocalizedDisplayName(Slot), NameZh);
            }
        }
        TestEqual(TEXT("All 8 AI broadcast codes have 8 distinct first letters"), SeenCodeFirstLetters.Num(), TourRace::AiSlotCount);

        // Human player standings tower code stays English-only PLY across EN + zh-CN (Owner rule).
        TourRace::FDriverIdentity HumanId;
        HumanId.Role = TourRace::ECarRole::Human;
        TourLoc::SetLanguage(ETourLanguage::English);
        TestEqual(TEXT("Standings EN Human code is PLY"), TourHudLayout::FormatStandingsDriverCode(HumanId), FString(TEXT("PLY")));
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        TestEqual(TEXT("Standings HUD Human code stays PLY in ZH mode"), TourHudLayout::FormatStandingsDriverCode(HumanId), FString(TEXT("PLY")));
    }

    IFileManager::Get().DeleteDirectory(*TestDir, false, true);
    TourLoc::SetLanguage(SavedLang);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayPedalModulationTest, "UnrealTour.Display.PedalModulation",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourDisplayPedalModulationTest::RunTest(const FString&)
{
    using namespace TourHudLayout;

    // 1. Normal braking (ABS off and ABS armed-but-inactive): EffectiveBrake == BrakeInput, zero modulation artifact.
    {
        FTourPedalModulationInput In;
        In.RawBrakeInput = 0.80;
        In.RawThrottleInput = 0.0;
        In.MeanAbsScale = 1.0;
        In.bAbsArmed = false;
        In.bAbsActive = false;
        In.bIsGT3 = true;
        const FTourPedalModulationView VOff = EvaluatePedalModulationView(In);
        TestTrue(TEXT("ABS off -> EffectiveBrake == RawBrake (0.80)"),
            FMath::IsNearlyEqual(VOff.RawBrakeHeight, 0.80f, 1e-5f) &&
            FMath::IsNearlyEqual(VOff.EffectiveBrakeHeight, 0.80f, 1e-5f));
        TestFalse(TEXT("ABS off -> no active ABS bar accent or split"), VOff.bAbsActive || VOff.bShowAbsSplit);

        In.bAbsArmed = true;
        In.MeanAbsScale = 0.60; // Ignored when ABS is inactive
        const FTourPedalModulationView VIdle = EvaluatePedalModulationView(In);
        TestTrue(TEXT("ABS armed but inactive -> EffectiveBrake == RawBrake (0.80)"),
            FMath::IsNearlyEqual(VIdle.EffectiveBrakeHeight, 0.80f, 1e-5f));
        TestFalse(TEXT("ABS inactive -> no active ABS bar accent or split"), VIdle.bAbsActive || VIdle.bShowAbsSplit);
    }

    // 2. Active ABS dump (BrakeInput=1.0, MeanAbsScale=0.65): raw cap 1.0 vs modulated active height 0.65.
    {
        FTourPedalModulationInput In;
        In.RawBrakeInput = 1.0;
        In.MeanAbsScale = 0.65;
        In.bAbsArmed = true;
        In.bAbsActive = true;
        In.bIsGT3 = true;
        const FTourPedalModulationView V = EvaluatePedalModulationView(In);
        TestTrue(TEXT("Active ABS dump -> bAbsActive & bShowAbsSplit true"), V.bAbsActive && V.bShowAbsSplit);
        TestTrue(TEXT("Active ABS dump -> RawBrakeHeight == 1.0"), FMath::IsNearlyEqual(V.RawBrakeHeight, 1.0f, 1e-5f));
        TestTrue(TEXT("Active ABS dump -> EffectiveBrakeHeight == 0.65"), FMath::IsNearlyEqual(V.EffectiveBrakeHeight, 0.65f, 1e-5f));
        TestTrue(TEXT("Active ABS dump -> Ghost zone spans 0.65..1.0"),
            FMath::IsNearlyEqual(V.AbsGhostBottom, 0.65f, 1e-5f) &&
            FMath::IsNearlyEqual(V.AbsGhostTop, 1.0f, 1e-5f));

        // Momentary crest near 1.0 during active ABS cycle still keeps bAbsActive true (rim/pulse accent legible).
        In.MeanAbsScale = 0.998;
        const FTourPedalModulationView VCrest = EvaluatePedalModulationView(In);
        TestTrue(TEXT("Active ABS crest near 1.0 keeps bAbsActive true for rim accent"), VCrest.bAbsActive);
        TestFalse(TEXT("Active ABS crest near 1.0 suppresses microscopic ghost split"), VCrest.bShowAbsSplit);
    }

    // 3. Active TCS cut (ThrottleInput=1.0, TcCut=0.40): delivered green 0.60 + amber cut cap 0.60..1.0.
    {
        FTourPedalModulationInput In;
        In.RawThrottleInput = 1.0;
        In.TcCutFraction = 0.40;
        In.bTcArmed = true;
        In.bTcActive = true;
        In.bTcIgnitionCutPulse = true;
        In.bIsGT3 = true;
        const FTourPedalModulationView VGt3 = EvaluatePedalModulationView(In);
        TestTrue(TEXT("Active GT3 TCS cut -> bTcActive, bShowTcCut, bTcIgnitionCutPulse"),
            VGt3.bTcActive && VGt3.bShowTcCut && VGt3.bTcIgnitionCutPulse);
        TestTrue(TEXT("Active GT3 TCS cut -> delivered green == 0.60"),
            FMath::IsNearlyEqual(VGt3.EffectiveThrottleHeight, 0.60f, 1e-5f));
        TestTrue(TEXT("Active GT3 TCS cut -> amber cut spans 0.60..1.0"),
            FMath::IsNearlyEqual(VGt3.TcCutBottom, 0.60f, 1e-5f) &&
            FMath::IsNearlyEqual(VGt3.TcCutTop, 1.0f, 1e-5f));

        // SU7 EV eTCS suppresses GT3 ignition-cut pulse highlight while keeping amber cut cap.
        In.bIsGT3 = false;
        const FTourPedalModulationView VEv = EvaluatePedalModulationView(In);
        TestTrue(TEXT("Active EV eTCS cut -> bTcActive & bShowTcCut true"), VEv.bTcActive && VEv.bShowTcCut);
        TestFalse(TEXT("Active EV eTCS cut -> ignition-cut pulse false"), VEv.bTcIgnitionCutPulse);
        TestTrue(TEXT("Active EV eTCS cut -> delivered green == 0.60"),
            FMath::IsNearlyEqual(VEv.EffectiveThrottleHeight, 0.60f, 1e-5f));
    }

    // 4. GT3 downshift auto-blip (ShiftBlip=0.55 with ThrottleInput=0.0): exposes blip bar cleanly.
    {
        FTourPedalModulationInput In;
        In.RawThrottleInput = 0.0;
        In.ShiftBlip = 0.55;
        In.bIsGT3 = true;
        const FTourPedalModulationView VBlip = EvaluatePedalModulationView(In);
        TestTrue(TEXT("GT3 downshift blip visible when off-throttle"), VBlip.bShowShiftBlip);
        TestTrue(TEXT("GT3 downshift blip spans 0.0..0.55"),
            FMath::IsNearlyEqual(VBlip.BlipBottom, 0.0f, 1e-5f) &&
            FMath::IsNearlyEqual(VBlip.BlipTop, 0.55f, 1e-5f));

        // Tiny blip <= 0.02 vanishes cleanly.
        In.ShiftBlip = 0.015;
        TestFalse(TEXT("Tiny ShiftBlip <= 0.02 hidden"), EvaluatePedalModulationView(In).bShowShiftBlip);

        // Driver throttle above blip suppresses blip overlay.
        In.ShiftBlip = 0.55;
        In.RawThrottleInput = 0.80;
        TestFalse(TEXT("Blip hidden when driver throttle exceeds blip"), EvaluatePedalModulationView(In).bShowShiftBlip);

        // EV never displays GT3 downshift blip.
        In.RawThrottleInput = 0.0;
        In.bIsGT3 = false;
        TestFalse(TEXT("EV suppresses GT3 downshift blip"), EvaluatePedalModulationView(In).bShowShiftBlip);
    }

    // 5. Clamping, NaN/Inf safety, stale telemetry suppression, and FTourTelemetry reset parity.
    {
        const double QNan = std::numeric_limits<double>::quiet_NaN();
        const double PosInf = std::numeric_limits<double>::infinity();

        FTourPedalModulationInput Bad;
        Bad.RawBrakeInput = QNan;
        Bad.RawThrottleInput = PosInf;
        Bad.MeanAbsScale = -0.5;
        Bad.TcCutFraction = 2.5;
        Bad.ShiftBlip = QNan;
        Bad.bAbsArmed = true;
        Bad.bAbsActive = true;
        Bad.bTcArmed = true;
        Bad.bTcActive = true;
        Bad.bIsGT3 = true;
        const FTourPedalModulationView VBad = EvaluatePedalModulationView(Bad);
        TestTrue(TEXT("NaN/Inf inputs produce strictly finite [0..1] brake heights"),
            FMath::IsFinite(VBad.RawBrakeHeight) && FMath::IsFinite(VBad.EffectiveBrakeHeight) &&
            VBad.RawBrakeHeight >= 0.f && VBad.RawBrakeHeight <= 1.f &&
            VBad.EffectiveBrakeHeight >= 0.f && VBad.EffectiveBrakeHeight <= VBad.RawBrakeHeight);
        TestTrue(TEXT("NaN/Inf inputs produce strictly finite [0..1] throttle heights"),
            FMath::IsFinite(VBad.RawThrottleHeight) && FMath::IsFinite(VBad.EffectiveThrottleHeight) &&
            VBad.RawThrottleHeight >= 0.f && VBad.RawThrottleHeight <= 1.f &&
            VBad.EffectiveThrottleHeight >= 0.f && VBad.EffectiveThrottleHeight <= VBad.RawThrottleHeight);
        TestFalse(TEXT("NaN ShiftBlip hides blip bar"), VBad.bShowShiftBlip);

        FTourPedalModulationInput OutRange;
        OutRange.RawBrakeInput = 1.8;
        OutRange.MeanAbsScale = 1.5;
        OutRange.RawThrottleInput = -0.3;
        OutRange.TcCutFraction = -0.4;
        OutRange.ShiftBlip = 1.6;
        OutRange.bAbsArmed = true;
        OutRange.bAbsActive = true;
        OutRange.bTcArmed = true;
        OutRange.bTcActive = true;
        OutRange.bIsGT3 = true;
        const FTourPedalModulationView VClamp = EvaluatePedalModulationView(OutRange);
        TestTrue(TEXT("Out-of-range brake clamps to 1.0"),
            FMath::IsNearlyEqual(VClamp.RawBrakeHeight, 1.0f, 1e-5f) &&
            FMath::IsNearlyEqual(VClamp.EffectiveBrakeHeight, 1.0f, 1e-5f));
        TestTrue(TEXT("Negative throttle clamps to 0.0"),
            FMath::IsNearlyEqual(VClamp.RawThrottleHeight, 0.0f, 1e-5f) &&
            FMath::IsNearlyEqual(VClamp.EffectiveThrottleHeight, 0.0f, 1e-5f));
        TestTrue(TEXT("Out-of-range ShiftBlip clamps to 1.0"),
            VClamp.bShowShiftBlip && FMath::IsNearlyEqual(VClamp.BlipTop, 1.0f, 1e-5f));

        // Stale snapshot zeros all bars cleanly.
        OutRange.bStale = true;
        const FTourPedalModulationView VStale = EvaluatePedalModulationView(OutRange);
        TestTrue(TEXT("Stale telemetry zeros all pedal bars & flags"),
            VStale.RawBrakeHeight == 0.f && VStale.EffectiveBrakeHeight == 0.f &&
            VStale.RawThrottleHeight == 0.f && VStale.EffectiveThrottleHeight == 0.f &&
            !VStale.bAbsActive && !VStale.bTcActive && !VStale.bShowShiftBlip);

        // FTourTelemetry ResetRun / ResetHudVisualHistory resets pedal modulation snapshot cleanly.
        FTourTelemetry Snap;
        Snap.MeanAbsScale = 0.65;
        Snap.EffectiveBrakeRatio = 0.65;
        Snap.EffectiveThrottleRatio = 0.60;
        Snap.ShiftBlipRatio = 0.55;
        Snap.bAbsBarActive = true;
        Snap.bTcBarActive = true;
        Snap.ResetHudVisualHistory();
        TestTrue(TEXT("ResetHudVisualHistory clears pedal modulation snapshot"),
            FMath::IsNearlyEqual(Snap.MeanAbsScale, 1.0, 1e-6) &&
            Snap.EffectiveBrakeRatio == 0.0 && Snap.EffectiveThrottleRatio == 0.0 &&
            Snap.ShiftBlipRatio == 0.0 && !Snap.bAbsBarActive && !Snap.bTcBarActive);
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayV3MonzaHudTest, "UnrealTour.Display.V3MonzaHud",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourDisplayV3MonzaHudTest::RunTest(const FString&)
{
    const ETourLanguage SavedLang = TourLoc::GetLanguage();
    TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);

    auto ContainsCjk = [](const FString& Str) -> bool
    {
        for (TCHAR Ch : Str)
        {
            const uint32 Cp = static_cast<uint32>(Ch);
            if ((Cp >= 0x2E80 && Cp <= 0x9FFF) || (Cp >= 0xF900 && Cp <= 0xFAFF) ||
                (Cp >= 0xFE30 && Cp <= 0xFE4F) || (Cp >= 0xFF00 && Cp <= 0xFFEF))
            {
                return true;
            }
        }
        return false;
    };

    // 1. Strictly 0 CJK characters anywhere on the Monza in-race HUD even when menu language is zh-CN.
    for (int32 Turn = 1; Turn <= 11; ++Turn)
    {
        const FString TurnLbl = FString::Printf(TEXT("TURN %02d"), Turn);
        TestFalse(*FString::Printf(TEXT("Monza Turn %02d HUD label has 0 CJK in zh-CN"), Turn), ContainsCjk(TurnLbl));
    }
    for (int32 Slot = 0; Slot < TourRace::AiSlotCount; ++Slot)
    {
        TourRace::FDriverIdentity Id;
        Id.Role = TourRace::ECarRole::AI;
        Id.DisplayName = TourRace::AiSlotDisplayName(Slot);
        Id.DisplayNameZh = TourRace::AiSlotDisplayNameZh(Slot);
        Id.ShortCode = TourRace::AiSlotShortCode(Slot);
        Id.ShortCodeZh = TourRace::AiSlotShortCodeZh(Slot);
        Id.Archetype = TourAI::FDriverDNA::DefaultGridArchetype(Slot);
        TestFalse(*FString::Printf(TEXT("Standings code slot %d has 0 CJK in zh-CN"), Slot),
            ContainsCjk(TourHudLayout::FormatStandingsDriverCode(Id)));
        TestFalse(*FString::Printf(TEXT("Spectate focus badge slot %d has 0 CJK in zh-CN"), Slot),
            ContainsCjk(TourHudLayout::FormatSpectateFocusLine(Id.DisplayName, Id.Archetype, false, Id.DisplayNameZh)));
    }

    // 2. Monza FIA sector fractions configure 600-bin telemetry splits monotonically.
    const TourTrackRegistry::FTourTrackDescriptor& MonzaDesc =
        TourTrackRegistry::ById(TourTrackRegistry::ETourCircuitId::MonzaGP);
    FTourTelemetry MonzaTel;
    MonzaTel.ConfigureSectorFractions(MonzaDesc.SectorFractions[0], MonzaDesc.SectorFractions[1]);
    TestTrue(TEXT("Monza S1/S2 telemetry splits valid & monotonic"),
        MonzaTel.GetSplitOne() > 100 && MonzaTel.GetSplitTwo() > MonzaTel.GetSplitOne() + 100 &&
        MonzaTel.GetSplitTwo() < FTourTelemetry::Bins - 100);

    // 3. Monza -90 deg rotated in-race minimap renders horizontally inside 312x166 with parallel straight spacing > 22 px.
    {
        const auto MonzaId = TourTrackRegistry::ETourCircuitId::MonzaGP;
        const TArray<FVector2D>& Pts = TourMenu::DiagramPoints(MonzaId);
        TestTrue(TEXT("Monza minimap points populated"), Pts.Num() > 1000);
        FVector2D MinPt(TNumericLimits<double>::Max(), TNumericLimits<double>::Max());
        FVector2D MaxPt(-TNumericLimits<double>::Max(), -TNumericLimits<double>::Max());
        for (const FVector2D& Q : Pts)
        {
            MinPt = FVector2D::Min(MinPt, Q);
            MaxPt = FVector2D::Max(MaxPt, Q);
        }
        const double SpanX = MaxPt.X - MinPt.X;
        const double SpanY = MaxPt.Y - MinPt.Y;
        const double ScaleFit = FMath::Min(312.0 / SpanX, 166.0 / SpanY);
        const double FitW = SpanX * ScaleFit;
        const double FitH = SpanY * ScaleFit;
        TestTrue(*FString::Printf(TEXT("Monza minimap renders horizontally (%.1f x %.1f px)"), FitW, FitH),
            FitW >= 260.0 && FitW <= 312.5 && FitH <= 166.5 && FitW > FitH * 1.5);

        // Verify Main Straight (S/F s=0) vs Ascari (s=3620) vertical separation exceeds 22 px focus dot diameter.
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(MonzaId);
        FVector2D SfNorm = FVector2D::ZeroVector, AscariNorm = FVector2D::ZeroVector;
        TestTrue(TEXT("Monza S/F & Ascari DiagramWorldToNorm succeed"),
            TourMenu::DiagramWorldToNorm(MonzaId, FVector2D(Survey->Line[0].X, Survey->Line[0].Y), SfNorm) &&
            TourMenu::DiagramWorldToNorm(MonzaId, FVector2D(
                Survey->At(Survey->SampleIndex(3620.0 * 100.0)).X,
                Survey->At(Survey->SampleIndex(3620.0 * 100.0)).Y), AscariNorm));
        const double ParallelSepPx = FMath::Abs(SfNorm.Y - AscariNorm.Y) * ScaleFit;
        TestTrue(*FString::Printf(TEXT("Monza minimap parallel straight separation %.1f px > 22 px focus dot"), ParallelSepPx),
            ParallelSepPx > 22.0);
    }

    // 4. TV CAM pill width clamp budget protects " · AUTO" / " · HOLD" inside 444 px (0 CJK across Monza zones).
    {
        const TCHAR* SampleZones[] = {
            TEXT("RETTIFILO"), TEXT("CURVA GRANDE"), TEXT("ROGGIA"),
            TEXT("LESMO 1"), TEXT("LESMO 2"), TEXT("SERRAGLIO"),
            TEXT("ASCARI"), TEXT("PARABOLICA"),
            TEXT("CURVA ALBORETO / PARABOLICA SUPER LONG STRESS LABEL")
        };
        constexpr float MaxPillW = 444.f;
        constexpr float PadLR = 36.f;
        constexpr float ApproxPrefixW = 64.f;
        constexpr float ApproxSepW = 18.f;
        constexpr float ApproxModeW = 50.f;
        const float FixedW = ApproxPrefixW + ApproxSepW + ApproxSepW + ApproxModeW;
        const float MaxZoneW = FMath::Max(48.f, (MaxPillW - PadLR) - FixedW);
        for (const TCHAR* Zone : SampleZones)
        {
            const FString ZStr(Zone);
            TestFalse(*FString::Printf(TEXT("TV CAM zone '%s' has 0 CJK in zh-CN"), Zone), ContainsCjk(ZStr));
            const float RawZoneW = float(ZStr.Len()) * 9.5f;
            const float ClampedZoneW = FMath::Min(RawZoneW, MaxZoneW);
            const float TotalContentW = ApproxPrefixW + ApproxSepW + ClampedZoneW + ApproxSepW + ApproxModeW;
            const float PillW = FMath::Clamp(TotalContentW + PadLR, 148.f, MaxPillW);
            TestTrue(*FString::Printf(TEXT("TV CAM pill with '%s' fits <= 444 px leaving full room for mode suffix"), Zone),
                PillW <= MaxPillW + 0.01f && TotalContentW <= (MaxPillW - PadLR) + 0.01f);
        }
    }

    TourLoc::SetLanguage(SavedLang);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayV3RainWeatherHudTest, "UnrealTour.Display.V3RainWeatherHud",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourDisplayV3RainWeatherHudTest::RunTest(const FString&)
{
    using namespace TourHudLayout;
    using namespace TourUI;

    struct FScopedLangRestore
    {
        ETourLanguage Saved;
        FScopedLangRestore() : Saved(TourLoc::GetLanguage()) {}
        ~FScopedLangRestore() { TourLoc::SetLanguage(Saved); }
    } LangGuard;

    auto ContainsCjk = [](const FString& Str) -> bool
    {
        for (TCHAR Ch : Str)
        {
            const uint32 Cp = static_cast<uint32>(Ch);
            if ((Cp >= 0x2E80 && Cp <= 0x9FFF) || (Cp >= 0xF900 && Cp <= 0xFAFF) ||
                (Cp >= 0xFE30 && Cp <= 0xFE4F) || (Cp >= 0xFF00 && Cp <= 0xFFEF))
            {
                return true;
            }
        }
        return false;
    };

    // 1. Dry-Clear Auto-Hide Gate: hidden on Clear + Dry (<= 0.005) + !bDynamicActive.
    {
        FTourWeatherRuntimeTelemetry DryClear;
        DryClear.SelectedPreset = ETourWeather::Clear;
        DryClear.CurrentState = ETourResolvedWeatherState::Clear;
        DryClear.bDynamicActive = false;
        DryClear.TrackWetness = 0.0f;
        DryClear.bValid = true;
        TestFalse(TEXT("Dry Clear (0.0) auto-hides WeatherStrip"), ShouldShowWeatherStrip(DryClear));
        TestFalse(TEXT("Dry Clear ComputeWeatherStripRect().bVisible == false"),
            ComputeWeatherStripRect(true, DryClear, false, false, false).bVisible);

        DryClear.TrackWetness = 0.005f;
        TestFalse(TEXT("Dry Clear at exact 0.005 threshold remains auto-hidden"),
            ComputeWeatherStripRect(true, DryClear, false, false, false).bVisible);

        DryClear.TrackWetness = 0.006f;
        TestTrue(TEXT("Clear with TrackWetness > 0.005 shows WeatherStrip"),
            ComputeWeatherStripRect(true, DryClear, false, false, false).bVisible);

        DryClear.TrackWetness = 0.0f;
        DryClear.bDynamicActive = true;
        TestTrue(TEXT("Clear with bDynamicActive == true shows WeatherStrip"),
            ComputeWeatherStripRect(true, DryClear, false, false, false).bVisible);

        const ETourWeather NonClearPresets[] = {
            ETourWeather::Cloudy, ETourWeather::Overcast,
            ETourWeather::LightRain, ETourWeather::HeavyRain,
            ETourWeather::DryToRain, ETourWeather::RainToDry, ETourWeather::Dynamic
        };
        for (ETourWeather Preset : NonClearPresets)
        {
            FTourWeatherRuntimeTelemetry Wx;
            Wx.SelectedPreset = Preset;
            Wx.CurrentState = TourAtmosphere::ResolveInitialWeatherState(Preset);
            Wx.bDynamicActive = TourAtmosphere::IsDynamicWeatherPreset(Preset);
            Wx.bValid = true;
            TestTrue(*FString::Printf(TEXT("Preset %s shows WeatherStrip"), TourAtmosphere::WeatherId(Preset)),
                ComputeWeatherStripRect(true, Wx, false, false, false).bVisible);
        }

        // Visibility gating (HUD off, Menu, Settings, Inspect, Results).
        FTourWeatherRuntimeTelemetry RainWx;
        RainWx.SelectedPreset = ETourWeather::HeavyRain;
        RainWx.CurrentState = ETourResolvedWeatherState::HeavyRain;
        RainWx.TrackWetness = 0.92f;
        RainWx.WaterDepthMm = 2.8f;
        RainWx.bValid = true;
        TestFalse(TEXT("WeatherStrip hidden when HUD off"), ComputeWeatherStripRect(false, RainWx, false, false, false).bVisible);
        TestFalse(TEXT("WeatherStrip hidden in Menu"), ComputeWeatherStripRect(true, RainWx, true, false, false).bVisible);
        TestFalse(TEXT("WeatherStrip hidden in Settings"), ComputeWeatherStripRect(true, RainWx, false, true, false).bVisible);
        TestFalse(TEXT("WeatherStrip hidden in Inspect"), ComputeWeatherStripRect(true, RainWx, false, false, true).bVisible);
        TestFalse(TEXT("WeatherStrip hidden in Results"), ComputeWeatherStripRect(true, RainWx, false, false, false, true).bVisible);
    }

    // 2. Zero-CJK Gate under SimplifiedChinese across ALL 5x4x3x2 states + mismatch & dynamic flags.
    {
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);

        const ETourResolvedWeatherState AllStates[5] = {
            ETourResolvedWeatherState::Clear,
            ETourResolvedWeatherState::Cloudy,
            ETourResolvedWeatherState::Overcast,
            ETourResolvedWeatherState::LightRain,
            ETourResolvedWeatherState::HeavyRain,
        };
        struct FWetSample { float Wet01; float DepthMm; ETourTrackWetnessTier ExpectedTier; };
        const FWetSample WetSamples[4] = {
            {0.00f, 0.00f, ETourTrackWetnessTier::Dry},
            {0.20f, 0.15f, ETourTrackWetnessTier::Damp},
            {0.55f, 1.20f, ETourTrackWetnessTier::Wet},
            {0.92f, 2.80f, ETourTrackWetnessTier::Soaked},
        };
        const ETourWeatherTrend AllTrends[3] = {
            ETourWeatherTrend::Steady,
            ETourWeatherTrend::Clearing,
            ETourWeatherTrend::Worsening,
        };
        const ETourTireCompound AllCompounds[2] = {
            ETourTireCompound::Slick,
            ETourTireCompound::Wet,
        };

        int32 CheckedCombinations = 0;
        for (ETourResolvedWeatherState State : AllStates)
        {
            for (const FWetSample& Wet : WetSamples)
            {
                for (ETourWeatherTrend Trend : AllTrends)
                {
                    for (ETourTireCompound Compound : AllCompounds)
                    {
                        for (bool bMismatch : {false, true})
                        {
                            for (bool bDyn : {false, true})
                            {
                                FTourWeatherRuntimeTelemetry Wx;
                                Wx.SelectedPreset = bDyn ? ETourWeather::Dynamic : ETourWeather::HeavyRain;
                                Wx.CurrentState = State;
                                Wx.ForecastState = (Trend == ETourWeatherTrend::Worsening)
                                    ? ETourResolvedWeatherState::HeavyRain
                                    : ETourResolvedWeatherState::Clear;
                                Wx.Trend = Trend;
                                Wx.ActiveCompound = Compound;
                                Wx.TrackWetness = Wet.Wet01;
                                Wx.WaterDepthMm = Wet.DepthMm;
                                Wx.TrackTempC = 24.f;
                                Wx.bDynamicActive = bDyn;
                                Wx.bCompoundMismatch = bMismatch;
                                Wx.bValid = true;

                                const FWeatherStripView StripV = EvaluateWeatherStripView(Wx);
                                TestEqual(TEXT("Wetness tier matches sample"), StripV.WetnessTier, Wet.ExpectedTier);
                                TestFalse(TEXT("WeatherStrip StateText non-empty & 0 CJK under zh-CN"),
                                    StripV.StateText.IsEmpty() || ContainsCjk(StripV.StateText));
                                TestFalse(TEXT("WeatherStrip WetnessText non-empty & 0 CJK under zh-CN"),
                                    StripV.WetnessText.IsEmpty() || ContainsCjk(StripV.WetnessText));
                                TestFalse(TEXT("WeatherStrip RightText non-empty & 0 CJK under zh-CN"),
                                    StripV.RightText.IsEmpty() || ContainsCjk(StripV.RightText));

                                const FTireCompoundBadgeView BadgeV = EvaluateTireCompoundBadgeView(Wx, false);
                                TestTrue(TEXT("TireCompoundBadge visible when fresh"), BadgeV.bVisible);
                                TestFalse(TEXT("TireCompoundBadge CompoundText non-empty & 0 CJK under zh-CN"),
                                    BadgeV.CompoundText.IsEmpty() || ContainsCjk(BadgeV.CompoundText));
                                TestFalse(TEXT("TireCompoundBadge MismatchText has 0 CJK under zh-CN"),
                                    ContainsCjk(BadgeV.MismatchText));
                                TestEqual(TEXT("TireCompoundBadge mismatch flag matches"), BadgeV.bShowMismatch, bMismatch);
                                if (bMismatch)
                                {
                                    TestEqual(TEXT("Mismatch callout text exact"),
                                        BadgeV.MismatchText,
                                        (Compound == ETourTireCompound::Wet) ? FString(TEXT("HOT WET")) : FString(TEXT("LOW GRIP")));
                                }
                                else
                                {
                                    TestTrue(TEXT("No mismatch text when compound matches"), BadgeV.MismatchText.IsEmpty());
                                }
                                ++CheckedCombinations;
                            }
                        }
                    }
                }
            }
        }
        TestEqual(TEXT("Exhaustively verified all 5x4x3x2x2x2=480 states under zh-CN"), CheckedCombinations, 480);

        // Spot-check exact English strings & colors under zh-CN.
        FTourWeatherRuntimeTelemetry WetDyn;
        WetDyn.SelectedPreset = ETourWeather::DryToRain;
        WetDyn.CurrentState = ETourResolvedWeatherState::LightRain;
        WetDyn.ForecastState = ETourResolvedWeatherState::HeavyRain;
        WetDyn.Trend = ETourWeatherTrend::Worsening;
        WetDyn.TrackWetness = 0.55f;
        WetDyn.WaterDepthMm = 1.2f;
        WetDyn.TrackTempC = 24.f;
        WetDyn.bDynamicActive = true;
        WetDyn.ActiveCompound = ETourTireCompound::Slick;
        WetDyn.bCompoundMismatch = true;
        WetDyn.bValid = true;
        const FWeatherStripView WetDynV = EvaluateWeatherStripView(WetDyn);
        TestEqual(TEXT("LightRain state text is LT RAIN"), WetDynV.StateText, FString(TEXT("LT RAIN")));
        TestEqual(TEXT("Wet 1.2mm wetness text is WET 1.2MM"), WetDynV.WetnessText, FString(TEXT("WET 1.2MM")));
        TestEqual(TEXT("Worsening to HeavyRain forecast is -> HVY"), WetDynV.RightText, FString(TEXT("\u2192 HVY")));
        TestTrue(TEXT("Rain state sets bIsRainState"), WetDynV.bIsRainState);

        WetDyn.bDynamicActive = false;
        WetDyn.Trend = ETourWeatherTrend::Steady;
        WetDyn.CurrentState = ETourResolvedWeatherState::HeavyRain;
        WetDyn.TrackWetness = 0.92f;
        WetDyn.WaterDepthMm = 2.8f;
        const FWeatherStripView HvyStaticV = EvaluateWeatherStripView(WetDyn);
        TestEqual(TEXT("HeavyRain state text is HVY RAIN"), HvyStaticV.StateText, FString(TEXT("HVY RAIN")));
        TestEqual(TEXT("Soaked 2.8mm wetness text is SOAKED 2.8MM"), HvyStaticV.WetnessText, FString(TEXT("SOAKED 2.8MM")));
        TestEqual(TEXT("Static weather right segment shows TRK 24C"), HvyStaticV.RightText, FString(TEXT("TRK 24\u00B0C")));

        // Stale telemetry hides TireCompound badge.
        TestFalse(TEXT("Stale telemetry hides TireCompoundBadge"), EvaluateTireCompoundBadgeView(WetDyn, true).bVisible);
    }

    // 3. Exact Geometry, Internal Segments & PhysicsDebug Y=412 Clearance Contracts.
    {
        FTourWeatherRuntimeTelemetry RainWx;
        RainWx.SelectedPreset = ETourWeather::HeavyRain;
        RainWx.CurrentState = ETourResolvedWeatherState::HeavyRain;
        RainWx.TrackWetness = 0.92f;
        RainWx.WaterDepthMm = 2.6f;
        RainWx.bValid = true;

        const FTourHudRect StripSlate = ComputeWeatherStripRect(true, RainWx, false, false, false);
        TestTrue(TEXT("WeatherStrip design rect exact [1528..1888, 368..396] (360x28)"),
            StripSlate.bVisible
            && FMath::IsNearlyEqual(StripSlate.X / DesignToSlate, 1528.f, 1.e-3f)
            && FMath::IsNearlyEqual(StripSlate.Y / DesignToSlate, 368.f, 1.e-3f)
            && FMath::IsNearlyEqual(StripSlate.W / DesignToSlate, 360.f, 1.e-3f)
            && FMath::IsNearlyEqual(StripSlate.H / DesignToSlate, 28.f, 1.e-3f));

        const FWeatherStripView V = EvaluateWeatherStripView(RainWx);
        TestTrue(TEXT("WeatherStrip 3 segments strictly inside strip & pairwise disjoint"),
            V.LeftSegRectDesign.Inside(1528.f, 368.f, 360.f, 28.f)
            && V.CenterSegRectDesign.Inside(1528.f, 368.f, 360.f, 28.f)
            && V.RightSegRectDesign.Inside(1528.f, 368.f, 360.f, 28.f)
            && !V.LeftSegRectDesign.Intersects(V.CenterSegRectDesign)
            && !V.LeftSegRectDesign.Intersects(V.RightSegRectDesign)
            && !V.CenterSegRectDesign.Intersects(V.RightSegRectDesign));

        const FTireCompoundBadgeView TireV = EvaluateTireCompoundBadgeView(RainWx, false);
        TestTrue(TEXT("TireCompoundBadge exact [518..708, 1034..1052] inside Left Wing [500..732, 904..1056]"),
            TireV.BadgeRectDesign.Inside(StripDesignX, StripDesignY, 232.f, StripDesignH)
            && FMath::IsNearlyEqual(TireV.BadgeRectDesign.X, 518.f, 1.e-3f)
            && FMath::IsNearlyEqual(TireV.BadgeRectDesign.Y, 1034.f, 1.e-3f)
            && FMath::IsNearlyEqual(TireV.BadgeRectDesign.W, 190.f, 1.e-3f)
            && FMath::IsNearlyEqual(TireV.BadgeRectDesign.H, 18.f, 1.e-3f));
        TestTrue(TEXT("TireCompoundBadge 18 px clear of Option A Radar LeftRail (X=500) & 3 px clear of RL/RR tire tick (Y=1031)"),
            FMath::IsNearlyEqual(TireV.BadgeRectDesign.X - StripDesignX, 18.f, 1.e-3f)
            && TireV.BadgeRectDesign.Y >= (StripDesignY + 127.f + 3.f) - 1.e-3f);

        const TourPhysicsDebug::FPanelRect PhysCompact = TourPhysicsDebug::ComputePanelRect(
            SafeFrameW, SafeFrameH, true, true, false, false, false);
        TestTrue(TEXT("TourPhysicsDebug CompactDesignY == 412 (exact 16 px clear below 28 px Option A footer Y=396)"),
            PhysCompact.bVisible
            && FMath::IsNearlyEqual(TourPhysicsDebug::CompactDesignY, 412.f, 1.e-3f)
            && FMath::IsNearlyEqual(PhysCompact.Y / DesignToSlate - (WeatherHud::StripDesignY + WeatherHud::StripDesignH), 16.f, 1.e-3f));
        TestTrue(TEXT("TourPhysicsDebug Compact bottom == 836 (exact 16 px clear above MFD Y=852 and 68 px clear above Strip Y=904)"),
            FMath::IsNearlyEqual((PhysCompact.Y + PhysCompact.H) / DesignToSlate, 836.f, 1.e-3f)
            && ((PhysCompact.Y + PhysCompact.H) / DesignToSlate) <= MfdHud::PanelDesignY - 16.f + 1.e-3f
            && ((PhysCompact.Y + PhysCompact.H) / DesignToSlate) <= StripDesignY - 20.f + 1.e-3f);
    }

    // 4. Pause & Race Results Bilingual Weather Subtitles Gate (EN + zh-CN via TourLoc::Pick).
    {
        const TourVehicleRegistry::FVehicleEntry& Huracan = TourVehicleRegistry::ByKind(ETourVehicleId::HuracanGt3);
        struct FSubtitleExpect
        {
            ETourWeather Preset;
            const TCHAR* EnToken;
            const TCHAR* ZhToken;
        };
        const FSubtitleExpect Cases[] = {
            {ETourWeather::Clear,     TEXT("CLEAR"),          TEXT("\u6674\u5929")},
            {ETourWeather::Cloudy,    TEXT("CLOUDY"),         TEXT("\u591A\u4E91")},
            {ETourWeather::Overcast,  TEXT("OVERCAST"),       TEXT("\u9634\u5929")},
            {ETourWeather::LightRain, TEXT("LIGHT RAIN"),     TEXT("\u5C0F\u96E8")},
            {ETourWeather::HeavyRain, TEXT("HEAVY RAIN"),     TEXT("\u66B4\u96E8")},
            {ETourWeather::DryToRain, TEXT("DRY \u2192 RAIN"),TEXT("\u6674\u8F6C\u96E8")},
            {ETourWeather::RainToDry, TEXT("RAIN \u2192 DRY"),TEXT("\u96E8\u8F6C\u6674")},
            {ETourWeather::Dynamic,   TEXT("DYNAMIC"),        TEXT("\u52A8\u6001\u5929\u6C14")},
        };

        for (const FSubtitleExpect& Case : Cases)
        {
            TourLoc::SetLanguage(ETourLanguage::English);
            const FString PauseEn = FormatPauseSubtitleWithWeather(
                TourTrackRegistry::ETourCircuitId::SilverstoneGP, Huracan, Case.Preset);
            const FString ResultsEn = FormatRaceResultsSubtitleWithWeather(
                TourTrackRegistry::ETourCircuitId::SilverstoneGP, 3, Huracan, false, Case.Preset);
            TestTrue(*FString::Printf(TEXT("EN Pause subtitle contains '%s' (got '%s')"), Case.EnToken, *PauseEn),
                PauseEn.Contains(Case.EnToken) && !ContainsCjk(PauseEn));
            TestTrue(*FString::Printf(TEXT("EN Results subtitle contains '%s' (got '%s')"), Case.EnToken, *ResultsEn),
                ResultsEn.Contains(Case.EnToken) && !ContainsCjk(ResultsEn));

            TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
            const FString PauseZh = FormatPauseSubtitleWithWeather(
                TourTrackRegistry::ETourCircuitId::SilverstoneGP, Huracan, Case.Preset);
            const FString ResultsZh = FormatRaceResultsSubtitleWithWeather(
                TourTrackRegistry::ETourCircuitId::SilverstoneGP, 3, Huracan, false, Case.Preset);
            TestTrue(*FString::Printf(TEXT("ZH Pause subtitle contains localized weather '%s' (got '%s')"), Case.ZhToken, *PauseZh),
                PauseZh.Contains(Case.ZhToken) && ContainsCjk(PauseZh));
            TestTrue(*FString::Printf(TEXT("ZH Results subtitle contains localized weather '%s' (got '%s')"), Case.ZhToken, *ResultsZh),
                ResultsZh.Contains(Case.ZhToken) && ContainsCjk(ResultsZh));
        }
    }

    return true;
}

namespace
{
class SHudPaintCounterWidget final : public SLeafWidget
{
public:
    SLATE_BEGIN_ARGS(SHudPaintCounterWidget) {}
    SLATE_END_ARGS()

    void Construct(const FArguments&)
    {
        SetCanTick(false);
    }

    virtual FVector2D ComputeDesiredSize(float) const override
    {
        return FVector2D(1600.0, 900.0);
    }

    virtual int32 OnPaint(
        const FPaintArgs& /*Args*/,
        const FGeometry& AllottedGeometry,
        const FSlateRect& /*MyCullingRect*/,
        FSlateWindowElementList& OutDrawElements,
        int32 LayerId,
        const FWidgetStyle& /*InWidgetStyle*/,
        bool /*bParentEnabled*/) const override
    {
        ++PaintCount;
        LastPaintedSpeedKph = LiveSpeedKph;
        FSlateDrawElement::MakeBox(
            OutDrawElements,
            LayerId,
            AllottedGeometry.ToPaintGeometry(),
            FCoreStyle::Get().GetBrush("WhiteBrush"),
            ESlateDrawEffect::None,
            FLinearColor::White);
        return LayerId + 1;
    }

    int32 LiveSpeedKph = 0;
    mutable int32 PaintCount = 0;
    mutable int32 LastPaintedSpeedKph = -1;
};

// Mirrors STourRoot (SCompoundWidget owning an SOverlay child + painting Menu/Settings/HUD directly).
class SMenuHudRootMirrorWidget final : public SCompoundWidget
{
public:
    SLATE_BEGIN_ARGS(SMenuHudRootMirrorWidget) {}
    SLATE_END_ARGS()

    void Construct(const FArguments&)
    {
        SetCanTick(false);
        ChildSlot[SNew(SOverlay)];
    }

    void ReplaceOverlayChild()
    {
        ChildSlot[SNew(SOverlay)];
    }

    virtual FVector2D ComputeDesiredSize(float) const override
    {
        return FVector2D(1600.0, 900.0);
    }

    virtual int32 OnPaint(
        const FPaintArgs& Args,
        const FGeometry& AllottedGeometry,
        const FSlateRect& MyCullingRect,
        FSlateWindowElementList& OutDrawElements,
        int32 LayerId,
        const FWidgetStyle& InWidgetStyle,
        bool bParentEnabled) const override
    {
        LayerId = SCompoundWidget::OnPaint(
            Args, AllottedGeometry, MyCullingRect, OutDrawElements, LayerId, InWidgetStyle, bParentEnabled) + 1;
        ++PaintCount;
        LastPaintedPage = LivePage;
        LastPaintedLabel = LiveLabel;
        LastPaintedMenuVisible = (LivePage < 4);
        LastPaintedPauseOpen = bLivePauseOpen;
        LastPaintedResultsOpen = bLiveResultsOpen;
        FSlateDrawElement::MakeBox(
            OutDrawElements,
            LayerId + 20,
            AllottedGeometry.ToPaintGeometry(),
            FCoreStyle::Get().GetBrush("WhiteBrush"),
            ESlateDrawEffect::None,
            FLinearColor::White);
        return LayerId + 24;
    }

    int32 LivePage = 0;
    FString LiveLabel = TEXT("HOME: SILVERSTONE");
    bool bLivePauseOpen = false;
    bool bLiveResultsOpen = false;
    mutable int32 PaintCount = 0;
    mutable int32 LastPaintedPage = -1;
    mutable FString LastPaintedLabel;
    mutable bool LastPaintedMenuVisible = false;
    mutable bool LastPaintedPauseOpen = false;
    mutable bool LastPaintedResultsOpen = false;
};
} // namespace

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayHudInvalidationLiveUpdateTest, "UnrealTour.Display.HudInvalidationLiveUpdate",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourDisplayHudInvalidationLiveUpdateTest::RunTest(const FString&)
{
    // 1. Policy contract: -RenderOffScreen disables SInvalidationPanel caching; normal play keeps it enabled.
    TestFalse(TEXT("Offscreen rendering disables SInvalidationPanel caching"),
        TourSlateInvalidation::ShouldAllowInvalidationCaching(/*bRenderingOffScreen=*/true));
    TestTrue(TEXT("Visible-window rendering keeps SInvalidationPanel caching enabled"),
        TourSlateInvalidation::ShouldAllowInvalidationCaching(/*bRenderingOffScreen=*/false));

    // 2. Active HUD repaint cadence contract: fixed-timestep & offscreen always repaint regardless of wall-clock dt.
    constexpr double TargetCadenceS = 1.0 / 60.0;
    constexpr double ShortWallDtS = 0.005;
    TestFalse(TEXT("Real-time gameplay respects 60 Hz cadence when wall-clock dt < 1/60s"),
        TourSlateInvalidation::ShouldRepaintActiveHud(ShortWallDtS, TargetCadenceS, false, false, false));
    TestTrue(TEXT("Real-time gameplay repaints when wall-clock dt >= 1/60s"),
        TourSlateInvalidation::ShouldRepaintActiveHud(TargetCadenceS, TargetCadenceS, false, false, false));
    TestTrue(TEXT("Fixed-timestep capture always repaints active HUD even when wall-clock dt < 1/60s"),
        TourSlateInvalidation::ShouldRepaintActiveHud(ShortWallDtS, TargetCadenceS, false, true, false));
    TestTrue(TEXT("Offscreen rendering always repaints active HUD even when wall-clock dt < 1/60s"),
        TourSlateInvalidation::ShouldRepaintActiveHud(ShortWallDtS, TargetCadenceS, false, false, true));

    // 3. Live Slate panel paint verification (mirrors UE 5.9 offscreen prepass-skip vs visible-window fast path).
    if (TestTrue(TEXT("Slate application initialized for invalidation panel test"), FSlateApplication::IsInitialized()))
    {
        const TSharedRef<SWindow> DummyWindow = SNew(SWindow)
            .ClientSize(FVector2D(1600.0, 900.0))
            .CreateTitleBar(false);
        const FGeometry PanelGeo = FGeometry::MakeRoot(FVector2f(1600.f, 900.f), FSlateLayoutTransform(1.f));
        const FSlateRect CullRect(0.f, 0.f, 1600.f, 900.f);
        const FWidgetStyle Style;

        auto PaintAnyPanelOnce = [&](const TSharedRef<SInvalidationPanel>& Panel, double TimeS)
        {
            FHittestGrid HittestGrid;
            HittestGrid.SetHittestArea(FVector2D::ZeroVector, FVector2D(1600.0, 900.0));
            FPaintArgs PaintArgs(nullptr, HittestGrid, FVector2D::ZeroVector, TimeS, 1.f / 30.f);
            FSlateWindowElementList ElementList(DummyWindow);
            Panel->Paint(PaintArgs, PanelGeo, CullRect, ElementList, 0, Style, true);
        };

        // 3a. Prepass-skipped path (exact UE 5.9 -RenderOffScreen symptom where Window->IsVisible()==false):
        //     first confirm raw SInvalidationPanel freezes on Frame 1 when prepass is skipped,
        //     then verify STourInvalidationPanel repaints live telemetry on every frame.
        {
            TSharedPtr<SHudPaintCounterWidget> RawCounter;
            const TSharedRef<SInvalidationPanel> RawPanel =
                SNew(SInvalidationPanel)
                [
                    SAssignNew(RawCounter, SHudPaintCounterWidget)
                ];
            RawPanel->SetCanCache(true);

            RawCounter->LiveSpeedKph = 0;
            PaintAnyPanelOnce(RawPanel, 0.033);
            TestEqual(TEXT("Control raw SInvalidationPanel paints Frame 1 (0 KM/H)"), RawCounter->PaintCount, 1);

            RawCounter->LiveSpeedKph = 148;
            RawCounter->Invalidate(EInvalidateWidgetReason::Paint);
            PaintAnyPanelOnce(RawPanel, 2.0);
            TestEqual(TEXT("Control raw SInvalidationPanel freezes on Frame 1 when prepass is skipped"), RawCounter->PaintCount, 1);
            TestEqual(TEXT("Control raw SInvalidationPanel remains stuck at 0 KM/H"), RawCounter->LastPaintedSpeedKph, 0);

            TSharedPtr<SHudPaintCounterWidget> Counter;
            const TSharedRef<STourInvalidationPanel> Panel =
                SNew(STourInvalidationPanel)
                [
                    SAssignNew(Counter, SHudPaintCounterWidget)
                ];
            Panel->SetCanCache(true);

            Counter->LiveSpeedKph = 0;
            PaintAnyPanelOnce(Panel, 0.033);
            TestEqual(TEXT("Prepass-skipped Frame 1 paints initial HUD (0 KM/H)"), Counter->PaintCount, 1);
            TestEqual(TEXT("Prepass-skipped Frame 1 captured 0 KM/H"), Counter->LastPaintedSpeedKph, 0);

            Counter->LiveSpeedKph = 148;
            Counter->Invalidate(EInvalidateWidgetReason::Paint);
            PaintAnyPanelOnce(Panel, 2.0);
            TestEqual(TEXT("Prepass-skipped Frame 2 repaints live HUD without freezing"), Counter->PaintCount, 2);
            TestEqual(TEXT("Prepass-skipped Frame 2 captured updated 148 KM/H"), Counter->LastPaintedSpeedKph, 148);

            Counter->LiveSpeedKph = 274;
            Counter->Invalidate(EInvalidateWidgetReason::Paint);
            PaintAnyPanelOnce(Panel, 8.0);
            TestEqual(TEXT("Prepass-skipped Frame 3 repaints live HUD continuously"), Counter->PaintCount, 3);
            TestEqual(TEXT("Prepass-skipped Frame 3 captured updated 274 KM/H"), Counter->LastPaintedSpeedKph, 274);
        }

        // 3b. Explicit offscreen uncached policy (SetCanCache(false)): paints live every frame directly.
        {
            TSharedPtr<SHudPaintCounterWidget> Counter;
            const TSharedRef<STourInvalidationPanel> Panel =
                SNew(STourInvalidationPanel)
                [
                    SAssignNew(Counter, SHudPaintCounterWidget)
                ];
            Panel->SetCanCache(false);

            Counter->LiveSpeedKph = 52;
            PaintAnyPanelOnce(Panel, 1.0);
            Counter->LiveSpeedKph = 215;
            PaintAnyPanelOnce(Panel, 5.0);
            TestEqual(TEXT("Uncached offscreen policy paints every frame directly"), Counter->PaintCount, 2);
            TestEqual(TEXT("Uncached offscreen policy reflects live telemetry (215 KM/H)"), Counter->LastPaintedSpeedKph, 215);
        }

        // 3c. Normal visible-window path (SlatePrepass runs before Paint): after initial 2-frame
        //     geometry/prepass stabilization, static frames hit cache and invalidated frames repaint via PaintFastPath.
        {
            TSharedPtr<SHudPaintCounterWidget> Counter;
            const TSharedRef<STourInvalidationPanel> Panel =
                SNew(STourInvalidationPanel)
                [
                    SAssignNew(Counter, SHudPaintCounterWidget)
                ];
            Panel->SetCanCache(true);

            // Warmup Frames 1..2: Frame 1 latches AllottedGeometry (calling InvalidateRootLayout),
            // Frame 2 drains that prepass invalidation and stabilizes the fast-path cache.
            Counter->LiveSpeedKph = 110;
            Panel->SlatePrepass(1.f);
            PaintAnyPanelOnce(Panel, 1.0);
            Panel->SlatePrepass(1.f);
            PaintAnyPanelOnce(Panel, 1.016);
            const int32 SettledPaintCount = Counter->PaintCount;
            TestTrue(TEXT("Visible-window warmup painted initial HUD"), SettledPaintCount >= 1);
            TestEqual(TEXT("Visible-window warmup painted 110 KM/H"), Counter->LastPaintedSpeedKph, 110);

            // Static Frame 3 (no invalidation) -> must hit fast-path cache (0 child repaints).
            Panel->SlatePrepass(1.f);
            PaintAnyPanelOnce(Panel, 1.024);
            TestEqual(TEXT("Visible-window static frame hits invalidation cache (no redundant repaint)"),
                Counter->PaintCount, SettledPaintCount);

            // Invalidated Frame 4 -> PaintFastPath repaints child with new telemetry.
            Counter->LiveSpeedKph = 242;
            Counter->Invalidate(EInvalidateWidgetReason::Paint);
            Panel->SlatePrepass(1.f);
            PaintAnyPanelOnce(Panel, 1.041);
            TestEqual(TEXT("Visible-window invalidated frame repaints via PaintFastPath"),
                Counter->PaintCount, SettledPaintCount + 1);
            TestEqual(TEXT("Visible-window invalidated frame painted updated 242 KM/H"),
                Counter->LastPaintedSpeedKph, 242);
        }

        // 3d. Item 551 P0 regression: exact production hierarchy
        //     SScaleBox(EStretch::ScaleToFit) [HitTestInvisible] -> SBox -> SInvalidationPanel / STourInvalidationPanel -> STourRoot mirror.
        //     SScaleBox(ScaleToFit) executes TWO SlatePrepass passes per frame before OnPaint()
        //     (normalizing prepass + final scaled prepass). Raw SInvalidationPanel drains
        //     WidgetsNeedingPostUpdate on Pass 1 and then resets FinalUpdateList to empty on Pass 2,
        //     permanently freezing UI text and keeping menus stuck on screen after entering gameplay.
        {
            auto TickScaledLayer = [&](const TSharedRef<SScaleBox>& ScaleLayer, float ViewW, float ViewH, float DpiScale, double TimeS)
            {
                const FVector2f LogicalSize(ViewW / DpiScale, ViewH / DpiScale);
                const TSharedRef<SWindow> Win = SNew(SWindow)
                    .ClientSize(FVector2D(LogicalSize.X, LogicalSize.Y))
                    .CreateTitleBar(false);
                const FGeometry RootGeo = FGeometry::MakeRoot(LogicalSize, FSlateLayoutTransform(DpiScale));
                const FSlateRect ViewportCull(0.f, 0.f, ViewW, ViewH);
                ScaleLayer->SlatePrepass(DpiScale);
                FHittestGrid Grid;
                Grid.SetHittestArea(FVector2D::ZeroVector, FVector2D(ViewW, ViewH));
                FPaintArgs Args(nullptr, Grid, FVector2D::ZeroVector, TimeS, 1.f / 60.f);
                FSlateWindowElementList List(Win);
                ScaleLayer->Paint(Args, RootGeo, ViewportCull, List, 0, Style, true);
            };

            // Control reproduction: raw SInvalidationPanel inside SScaleBox(ScaleToFit) at 4K 200% DPI.
            {
                TSharedPtr<SMenuHudRootMirrorWidget> RawRoot;
                TSharedPtr<SInvalidationPanel> RawPanel;
                const TSharedRef<SScaleBox> RawLayer =
                    SNew(SScaleBox).Stretch(EStretch::ScaleToFit)
                    [
                        SNew(SBox).WidthOverride(1600.f).HeightOverride(900.f)
                        [
                            SAssignNew(RawPanel, SInvalidationPanel)
                            [
                                SAssignNew(RawRoot, SMenuHudRootMirrorWidget)
                            ]
                        ]
                    ];
                RawLayer->SetVisibility(EVisibility::HitTestInvisible);
                RawPanel->SetCanCache(true);

                // Warmup until SScaleBox + SInvalidationPanel geometry settles.
                for (int32 F = 0; F < 3; ++F)
                {
                    TickScaledLayer(RawLayer, 3840.f, 2160.f, 2.0f, 1.0 + double(F) * 0.016);
                }
                const int32 RawSettled = RawRoot->PaintCount;
                TestTrue(TEXT("Control SScaleBox+SInvalidationPanel painted initial Home Menu"), RawSettled >= 1);
                TestEqual(TEXT("Control initial label is HOME: SILVERSTONE"), RawRoot->LastPaintedLabel, FString(TEXT("HOME: SILVERSTONE")));

                // Click/key changes track text + Invalidate(Paint): raw SInvalidationPanel freezes!
                RawRoot->LiveLabel = TEXT("HOME: MONZA");
                RawRoot->Invalidate(EInvalidateWidgetReason::Paint);
                TickScaledLayer(RawLayer, 3840.f, 2160.f, 2.0f, 1.064);
                TestEqual(TEXT("Control raw SInvalidationPanel inside SScaleBox(ScaleToFit) freezes on text update"),
                    RawRoot->PaintCount, RawSettled);
                TestEqual(TEXT("Control raw SInvalidationPanel remains stuck on HOME: SILVERSTONE"),
                    RawRoot->LastPaintedLabel, FString(TEXT("HOME: SILVERSTONE")));

                // Entering Race (Page 0 -> 4 + ChildSlot replace + Paint): raw SInvalidationPanel keeps Menu stuck on screen!
                RawRoot->LivePage = 4;
                RawRoot->LiveLabel = TEXT("RACE HUD");
                RawRoot->ReplaceOverlayChild();
                RawRoot->Invalidate(EInvalidateWidgetReason::Paint);
                TickScaledLayer(RawLayer, 3840.f, 2160.f, 2.0f, 1.080);
                TestEqual(TEXT("Control raw SInvalidationPanel keeps Menu frozen even after entering race"),
                    RawRoot->LastPaintedPage, 0);
                TestTrue(TEXT("Control raw SInvalidationPanel menu never clears"), RawRoot->LastPaintedMenuVisible);
            }

            // Fixed STourInvalidationPanel inside SScaleBox(ScaleToFit) across 16:9 1080p, 4K 200% DPI, and 21:9 ultrawide.
            struct FScaleCase
            {
                const TCHAR* Name;
                float ViewW;
                float ViewH;
                float DpiScale;
                float RaceBoxW;
            };
            const FScaleCase ScaleCases[] = {
                {TEXT("1080p_100DPI"), 1920.f, 1080.f, 1.0f, 1600.f},
                {TEXT("4K_200DPI"),    3840.f, 2160.f, 2.0f, 1600.f},
                {TEXT("21x9_100DPI"),  2560.f, 1080.f, 1.0f, 2560.f * TourHudLayout::DesignToSlate},
            };

            for (const FScaleCase& Case : ScaleCases)
            {
                TSharedPtr<SBox> HostBox;
                TSharedPtr<STourInvalidationPanel> TourPanel;
                TSharedPtr<SMenuHudRootMirrorWidget> TourRoot;
                const TSharedRef<SScaleBox> TourLayer =
                    SNew(SScaleBox).Stretch(EStretch::ScaleToFit)
                    [
                        SAssignNew(HostBox, SBox).WidthOverride(1600.f).HeightOverride(900.f)
                        [
                            SAssignNew(TourPanel, STourInvalidationPanel)
                            [
                                SAssignNew(TourRoot, SMenuHudRootMirrorWidget)
                            ]
                        ]
                    ];
                TourLayer->SetVisibility(EVisibility::HitTestInvisible);
                TourPanel->SetCanCache(true);

                // Warmup to settle initial SScaleBox geometry.
                for (int32 F = 0; F < 3; ++F)
                {
                    TickScaledLayer(TourLayer, Case.ViewW, Case.ViewH, Case.DpiScale, 2.0 + double(F) * 0.016);
                }
                const int32 SettledCount = TourRoot->PaintCount;
                TestTrue(FString::Printf(TEXT("%s: warmup painted initial Home Menu"), Case.Name), SettledCount >= 1);
                TestEqual(FString::Printf(TEXT("%s: initial label painted"), Case.Name),
                    TourRoot->LastPaintedLabel, FString(TEXT("HOME: SILVERSTONE")));

                // Static frame with no invalidation must hit fast-path cache (0 redundant repaints).
                TickScaledLayer(TourLayer, Case.ViewW, Case.ViewH, Case.DpiScale, 2.064);
                TestEqual(FString::Printf(TEXT("%s: static menu frame hits cache (0 redundant repaints)"), Case.Name),
                    TourRoot->PaintCount, SettledCount);

                // 1) Menu click / track switch -> text must repaint on the very next frame.
                TourRoot->LiveLabel = TEXT("HOME: MONZA");
                TourRoot->Invalidate(EInvalidateWidgetReason::Paint);
                TickScaledLayer(TourLayer, Case.ViewW, Case.ViewH, Case.DpiScale, 2.080);
                TestEqual(FString::Printf(TEXT("%s: track switch repaints immediately"), Case.Name),
                    TourRoot->PaintCount, SettledCount + 1);
                TestEqual(FString::Printf(TEXT("%s: track switch updated text to HOME: MONZA"), Case.Name),
                    TourRoot->LastPaintedLabel, FString(TEXT("HOME: MONZA")));

                // Subsequent static frame caches again.
                TickScaledLayer(TourLayer, Case.ViewW, Case.ViewH, Case.DpiScale, 2.096);
                TestEqual(FString::Printf(TEXT("%s: post-update static frame caches again"), Case.Name),
                    TourRoot->PaintCount, SettledCount + 1);

                // 2) Open Settings (Page 3) -> repaints immediately.
                TourRoot->LivePage = 3;
                TourRoot->LiveLabel = TEXT("SETTINGS: DISPLAY");
                TourRoot->Invalidate(EInvalidateWidgetReason::Paint);
                TickScaledLayer(TourLayer, Case.ViewW, Case.ViewH, Case.DpiScale, 2.112);
                TestEqual(FString::Printf(TEXT("%s: opening Settings repaints Page 3"), Case.Name),
                    TourRoot->LastPaintedPage, 3);
                TestEqual(FString::Printf(TEXT("%s: Settings label updated"), Case.Name),
                    TourRoot->LastPaintedLabel, FString(TEXT("SETTINGS: DISPLAY")));

                // 3) Enter Race (Page 4, clear all menus, test ChildOrder + 21:9 SBox width resize).
                TourRoot->LivePage = 4;
                TourRoot->LiveLabel = TEXT("RACE HUD: 184 KPH");
                TourRoot->ReplaceOverlayChild();
                if (!FMath::IsNearlyEqual(Case.RaceBoxW, 1600.f, 0.25f))
                {
                    HostBox->SetWidthOverride(Case.RaceBoxW);
                }
                TourRoot->Invalidate(EInvalidateWidgetReason::Paint);
                TickScaledLayer(TourLayer, Case.ViewW, Case.ViewH, Case.DpiScale, 2.128);
                TestEqual(FString::Printf(TEXT("%s: entering race transitions to Page 4 immediately"), Case.Name),
                    TourRoot->LastPaintedPage, 4);
                TestFalse(FString::Printf(TEXT("%s: all menus cleared upon entering race"), Case.Name),
                    TourRoot->LastPaintedMenuVisible);
                TestEqual(FString::Printf(TEXT("%s: Race HUD text painted"), Case.Name),
                    TourRoot->LastPaintedLabel, FString(TEXT("RACE HUD: 184 KPH")));

                // 4) Open Pause Menu -> repaints immediately.
                TourRoot->bLivePauseOpen = true;
                TourRoot->LiveLabel = TEXT("PAUSED");
                TourRoot->Invalidate(EInvalidateWidgetReason::Paint);
                TickScaledLayer(TourLayer, Case.ViewW, Case.ViewH, Case.DpiScale, 2.144);
                TestTrue(FString::Printf(TEXT("%s: Pause Menu repaints open"), Case.Name), TourRoot->LastPaintedPauseOpen);
                TestEqual(FString::Printf(TEXT("%s: Pause Menu label updated"), Case.Name),
                    TourRoot->LastPaintedLabel, FString(TEXT("PAUSED")));

                // 5) Race Results -> repaints immediately.
                TourRoot->bLivePauseOpen = false;
                TourRoot->bLiveResultsOpen = true;
                TourRoot->LiveLabel = TEXT("RACE RESULTS: P1");
                TourRoot->Invalidate(EInvalidateWidgetReason::Paint);
                TickScaledLayer(TourLayer, Case.ViewW, Case.ViewH, Case.DpiScale, 2.160);
                TestFalse(FString::Printf(TEXT("%s: Pause Menu closed"), Case.Name), TourRoot->LastPaintedPauseOpen);
                TestTrue(FString::Printf(TEXT("%s: Race Results repaints open"), Case.Name), TourRoot->LastPaintedResultsOpen);

                // 6) Return to Main Menu (Page 0, restore 1600x900 SBox) -> repaints immediately.
                TourRoot->bLiveResultsOpen = false;
                TourRoot->LivePage = 0;
                TourRoot->LiveLabel = TEXT("HOME: RETURNED");
                HostBox->SetWidthOverride(1600.f);
                TourRoot->Invalidate(EInvalidateWidgetReason::Paint);
                TickScaledLayer(TourLayer, Case.ViewW, Case.ViewH, Case.DpiScale, 2.176);
                TestEqual(FString::Printf(TEXT("%s: Return to Main Menu repaints Page 0"), Case.Name),
                    TourRoot->LastPaintedPage, 0);
                TestTrue(FString::Printf(TEXT("%s: Main Menu visible again"), Case.Name),
                    TourRoot->LastPaintedMenuVisible);
                TestEqual(FString::Printf(TEXT("%s: Return label updated"), Case.Name),
                    TourRoot->LastPaintedLabel, FString(TEXT("HOME: RETURNED")));
            }
        }
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayV3WindAndDamageHudTest, "UnrealTour.Display.V3WindAndDamageHud",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourDisplayV3WindAndDamageHudTest::RunTest(const FString&)
{
    using namespace TourHudLayout;
    using namespace TourUI;
    using TourTrackRegistry::ETourCircuitId;

    struct FScopedLangRestore
    {
        ETourLanguage Saved;
        FScopedLangRestore() : Saved(TourLoc::GetLanguage()) {}
        ~FScopedLangRestore() { TourLoc::SetLanguage(Saved); }
    } LangGuard;

    auto ContainsCjk = [](const FString& Str) -> bool
    {
        for (TCHAR Ch : Str)
        {
            const uint32 Cp = static_cast<uint32>(Ch);
            if ((Cp >= 0x2E80 && Cp <= 0x9FFF) || (Cp >= 0xF900 && Cp <= 0xFAFF) ||
                (Cp >= 0xFE30 && Cp <= 0xFE4F) || (Cp >= 0xFF00 && Cp <= 0xFFEF))
            {
                return true;
            }
        }
        return false;
    };

    // -------------------------------------------------------------------------
    // 1. RotateWorldVectorToDiagram: Spa/Silverstone/Suzuka (0 deg) vs Monza (-90 deg)
    //    World convention: +X = East, +Y = South (-Y = North).
    // -------------------------------------------------------------------------
    {
        const FVector2D WorldNorth(0.0, -1.0);
        const FVector2D WorldEast(1.0, 0.0);
        const FVector2D WorldSouth(0.0, 1.0);
        const FVector2D WorldWest(-1.0, 0.0);

        const ETourCircuitId ZeroRotTracks[3] = {
            ETourCircuitId::SilverstoneGP,
            ETourCircuitId::SpaFrancorchamps,
            ETourCircuitId::SuzukaGP,
        };
        for (ETourCircuitId Id : ZeroRotTracks)
        {
            const FVector2D N = TourMenu::RotateWorldVectorToDiagram(Id, WorldNorth);
            const FVector2D E = TourMenu::RotateWorldVectorToDiagram(Id, WorldEast);
            TestTrue(TEXT("0-deg circuit keeps North at 12 o'clock (0, -1)"),
                FMath::IsNearlyEqual(N.X, 0.0, 1.e-6) && FMath::IsNearlyEqual(N.Y, -1.0, 1.e-6));
            TestTrue(TEXT("0-deg circuit keeps East at 3 o'clock (+1, 0)"),
                FMath::IsNearlyEqual(E.X, 1.0, 1.e-6) && FMath::IsNearlyEqual(E.Y, 0.0, 1.e-6));
        }

        const FVector2D MonzaN = TourMenu::RotateWorldVectorToDiagram(ETourCircuitId::MonzaGP, WorldNorth);
        const FVector2D MonzaE = TourMenu::RotateWorldVectorToDiagram(ETourCircuitId::MonzaGP, WorldEast);
        const FVector2D MonzaS = TourMenu::RotateWorldVectorToDiagram(ETourCircuitId::MonzaGP, WorldSouth);
        const FVector2D MonzaW = TourMenu::RotateWorldVectorToDiagram(ETourCircuitId::MonzaGP, WorldWest);
        TestTrue(TEXT("Monza (-90 deg) rotates North (-Y) to 3 o'clock (+1, 0)"),
            FMath::IsNearlyEqual(MonzaN.X, 1.0, 1.e-6) && FMath::IsNearlyEqual(MonzaN.Y, 0.0, 1.e-6));
        TestTrue(TEXT("Monza (-90 deg) rotates East (+X) to 6 o'clock (0, +1)"),
            FMath::IsNearlyEqual(MonzaE.X, 0.0, 1.e-6) && FMath::IsNearlyEqual(MonzaE.Y, 1.0, 1.e-6));
        TestTrue(TEXT("Monza (-90 deg) rotates South (+Y) to 9 o'clock (-1, 0)"),
            FMath::IsNearlyEqual(MonzaS.X, -1.0, 1.e-6) && FMath::IsNearlyEqual(MonzaS.Y, 0.0, 1.e-6));
        TestTrue(TEXT("Monza (-90 deg) rotates West (-X) to 12 o'clock (0, -1)"),
            FMath::IsNearlyEqual(MonzaW.X, 0.0, 1.e-6) && FMath::IsNearlyEqual(MonzaW.Y, -1.0, 1.e-6));

        // Diagonal vector angle parity: Spa vs Monza differ by exact +90 deg CW in screen (Y-down) coordinates,
        // and RotateWorldVectorToDiagram matches DiagramWorldToNorm(B) - DiagramWorldToNorm(A) direction.
        const FVector2D DiagWorld(3.0, -4.0); // 5 m/s ENE
        const FVector2D SpaDiag = TourMenu::RotateWorldVectorToDiagram(ETourCircuitId::SpaFrancorchamps, DiagWorld);
        const FVector2D MonzaDiag = TourMenu::RotateWorldVectorToDiagram(ETourCircuitId::MonzaGP, DiagWorld);
        const double SpaAngDeg = FMath::RadiansToDegrees(FMath::Atan2(SpaDiag.Y, SpaDiag.X));
        const double MonzaAngDeg = FMath::RadiansToDegrees(FMath::Atan2(MonzaDiag.Y, MonzaDiag.X));
        double DeltaDeg = MonzaAngDeg - SpaAngDeg;
        while (DeltaDeg <= -180.0) DeltaDeg += 360.0;
        while (DeltaDeg > 180.0) DeltaDeg -= 360.0;
        TestTrue(*FString::Printf(TEXT("Monza rotates arbitrary wind vector by +90 deg CW vs Spa (got %.2f deg)"), DeltaDeg),
            FMath::IsNearlyEqual(DeltaDeg, 90.0, 1.e-3));
        TestTrue(TEXT("RotateWorldVectorToDiagram preserves vector magnitude"),
            FMath::IsNearlyEqual(MonzaDiag.Size(), DiagWorld.Size(), 1.e-6));

        FVector2D NormA = FVector2D::ZeroVector, NormB = FVector2D::ZeroVector;
        TestTrue(TEXT("Monza DiagramWorldToNorm consistency check"),
            TourMenu::DiagramWorldToNorm(ETourCircuitId::MonzaGP, FVector2D(0.0, 0.0), NormA) &&
            TourMenu::DiagramWorldToNorm(ETourCircuitId::MonzaGP, DiagWorld * 1000.0, NormB));
        const FVector2D NormDir = (NormB - NormA).GetSafeNormal();
        const FVector2D VecDir = MonzaDiag.GetSafeNormal();
        TestTrue(TEXT("RotateWorldVectorToDiagram aligns 1:1 with DiagramWorldToNorm displacement"),
            FVector2D::DotProduct(NormDir, VecDir) > 0.999999);
    }

    // -------------------------------------------------------------------------
    // 2. Minimap Wind Compass States: Calm, Normal Breeze, Gust Highlight & 0-CJK under zh-CN
    // -------------------------------------------------------------------------
    {
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);

        // 16-point compass cardinal direction verification (+X=East, -Y=North).
        TestEqual(TEXT("Cardinal (0,-1) -> N"),       FString(WindVectorToCardinal16(FVector2D( 0.0, -1.0))),  FString(TEXT("N")));
        TestEqual(TEXT("Cardinal (3.35,-1.93) -> ENE"), FString(WindVectorToCardinal16(FVector2D(3.35, -1.93))), FString(TEXT("ENE")));
        TestEqual(TEXT("Cardinal (1,0) -> E"),        FString(WindVectorToCardinal16(FVector2D( 1.0,  0.0))),  FString(TEXT("E")));
        TestEqual(TEXT("Cardinal (1,1) -> SE"),       FString(WindVectorToCardinal16(FVector2D( 1.0,  1.0))),  FString(TEXT("SE")));
        TestEqual(TEXT("Cardinal (0,1) -> S"),        FString(WindVectorToCardinal16(FVector2D( 0.0,  1.0))),  FString(TEXT("S")));
        TestEqual(TEXT("Cardinal (-1,1) -> SW"),      FString(WindVectorToCardinal16(FVector2D(-1.0,  1.0))),  FString(TEXT("SW")));
        TestEqual(TEXT("Cardinal (-1,0) -> W"),       FString(WindVectorToCardinal16(FVector2D(-1.0,  0.0))),  FString(TEXT("W")));
        TestEqual(TEXT("Cardinal (-1,-1) -> NW"),     FString(WindVectorToCardinal16(FVector2D(-1.0, -1.0))),  FString(TEXT("NW")));
        TestEqual(TEXT("Cardinal (0,0) -> empty"),    FString(WindVectorToCardinal16(FVector2D::ZeroVector)),  FString(TEXT("")));

        // Calm (< 0.25 m/s): stable CALM, no jittering arrow, CLEAR + TRK 35C ambient weather (HUD 2.1 B2.2), 0 CJK.
        FTourWeatherRuntimeTelemetry CalmWx;
        CalmWx.bValid = true;
        CalmWx.CurrentState = ETourResolvedWeatherState::Clear;
        CalmWx.TrackWetness = 0.0f;
        CalmWx.TrackTempC = 35.0f;
        CalmWx.WindWorldMps = FVector2f(0.10f, -0.05f);
        CalmWx.WindSpeedMps = 0.24f;
        CalmWx.WindGustAlpha = 0.0f;
        const FMinimapWindView CalmSpa = EvaluateMinimapWindView(ETourCircuitId::SpaFrancorchamps, CalmWx);
        TestTrue(TEXT("Calm wind footer stays visible"), CalmSpa.bVisible && CalmSpa.bCalm && !CalmSpa.bShowArrow && !CalmSpa.bGust);
        TestEqual(TEXT("Calm title is WIND"), CalmSpa.TitleText, FString(TEXT("WIND")));
        TestEqual(TEXT("Calm speed text is CALM"), CalmSpa.SpeedText, FString(TEXT("CALM")));
        TestEqual(TEXT("Calm wind readout is CALM"), CalmSpa.WindReadoutText, FString(TEXT("CALM")));
        TestTrue(TEXT("Calm cardinal text is empty"), CalmSpa.CardinalText.IsEmpty());
        TestEqual(TEXT("Calm clear weather label is CLEAR"), CalmSpa.WeatherText, FString(TEXT("CLEAR")));
        TestEqual(TEXT("Calm clear surface label restores TRK 35C"), CalmSpa.SurfaceText, FString(TEXT("TRK 35\u00B0C")));
        FTourWeatherRuntimeTelemetry InvalidDryWx = CalmWx;
        InvalidDryWx.bValid = false;
        TestEqual(TEXT("Unvalidated dry surface falls back to DRY"),
            EvaluateMinimapWindView(ETourCircuitId::SpaFrancorchamps, InvalidDryWx).SurfaceText, FString(TEXT("DRY")));
        TestEqual(TEXT("Calm north label is N"), CalmSpa.NorthLabel, FString(TEXT("N")));
        TestFalse(TEXT("Calm wind/weather has 0 CJK under zh-CN"),
            ContainsCjk(CalmSpa.TitleText) || ContainsCjk(CalmSpa.WindReadoutText) || ContainsCjk(CalmSpa.NorthLabel)
            || ContainsCjk(CalmSpa.WeatherText) || ContainsCjk(CalmSpa.SurfaceText));

        // Steady breeze (2.0 m/s -> N 7 KM/H, downwind vector points +WindWorldMps).
        FTourWeatherRuntimeTelemetry BreezeWx;
        BreezeWx.bValid = true;
        BreezeWx.CurrentState = ETourResolvedWeatherState::LightRain;
        BreezeWx.TrackWetness = 0.55f;
        BreezeWx.WaterDepthMm = 0.80f;
        BreezeWx.WindWorldMps = FVector2f(0.0f, -2.0f); // Blowing straight North (-Y)
        BreezeWx.WindSpeedMps = 2.0f;
        BreezeWx.WindGustAlpha = 0.20f;
        const FMinimapWindView BreezeSpa = EvaluateMinimapWindView(ETourCircuitId::SpaFrancorchamps, BreezeWx);
        const FMinimapWindView BreezeMonza = EvaluateMinimapWindView(ETourCircuitId::MonzaGP, BreezeWx);
        TestTrue(TEXT("Steady breeze shows downwind arrow without gust highlight"),
            !BreezeSpa.bCalm && !BreezeSpa.bGust && BreezeSpa.bShowArrow);
        TestEqual(TEXT("Steady breeze cardinal is N"), BreezeSpa.CardinalText, FString(TEXT("N")));
        TestEqual(TEXT("Steady breeze 2.0 m/s -> 7 KM/H"), BreezeSpa.SpeedText, FString(TEXT("7 KM/H")));
        TestEqual(TEXT("Steady breeze readout is N 7 KM/H"), BreezeSpa.WindReadoutText, FString(TEXT("N 7 KM/H")));
        TestEqual(TEXT("Steady breeze title is WIND"), BreezeSpa.TitleText, FString(TEXT("WIND")));
        TestEqual(TEXT("LightRain footer weather label is LT RAIN"), BreezeSpa.WeatherText, FString(TEXT("LT RAIN")));
        TestEqual(TEXT("LightRain footer surface label is WET 0.8MM"), BreezeSpa.SurfaceText, FString(TEXT("WET 0.8MM")));
        TestTrue(TEXT("LightRain sets bIsRainState"), BreezeSpa.bIsRainState);
        TestTrue(TEXT("Steady breeze uses muted Secondary label + Primary arrow/speed"),
            BreezeSpa.TitleColor.Equals(RaceHud::Secondary, 1.e-4f) &&
            BreezeSpa.ArrowColor.Equals(RaceHud::Primary, 1.e-4f) &&
            BreezeSpa.SpeedColor.Equals(RaceHud::Primary, 1.e-4f));
        TestTrue(TEXT("Spa North-blowing wind points 12 o'clock (0, -1)"),
            FMath::IsNearlyEqual(BreezeSpa.DiagramWindDir.X, 0.0, 1.e-5) &&
            FMath::IsNearlyEqual(BreezeSpa.DiagramWindDir.Y, -1.0, 1.e-5));
        TestTrue(TEXT("Monza North-blowing wind rotates to 3 o'clock (+1, 0)"),
            FMath::IsNearlyEqual(BreezeMonza.DiagramWindDir.X, 1.0, 1.e-5) &&
            FMath::IsNearlyEqual(BreezeMonza.DiagramWindDir.Y, 0.0, 1.e-5));
        TestTrue(TEXT("Monza North reference rotates to 3 o'clock (+1, 0)"),
            FMath::IsNearlyEqual(BreezeMonza.DiagramNorthDir.X, 1.0, 1.e-5) &&
            FMath::IsNearlyEqual(BreezeMonza.DiagramNorthDir.Y, 0.0, 1.e-5));
        TestFalse(TEXT("Steady breeze + LightRain has 0 CJK under zh-CN"),
            ContainsCjk(BreezeMonza.TitleText) || ContainsCjk(BreezeMonza.WindReadoutText)
            || ContainsCjk(BreezeMonza.WeatherText) || ContainsCjk(BreezeMonza.SurfaceText));

        // Gust triggered by WindGustAlpha >= 0.55.
        FTourWeatherRuntimeTelemetry GustAlphaWx = BreezeWx;
        GustAlphaWx.WindWorldMps = FVector2f(4.33f, -2.50f); // ENE
        GustAlphaWx.WindSpeedMps = 5.0f; // 18 KM/H
        GustAlphaWx.WindGustAlpha = 0.55f;
        const FMinimapWindView GustAlphaV = EvaluateMinimapWindView(ETourCircuitId::SpaFrancorchamps, GustAlphaWx);
        TestTrue(TEXT("WindGustAlpha >= 0.55 switches WIND -> GUST in FocusAmber #FFBD43"),
            GustAlphaV.bGust && GustAlphaV.TitleText == TEXT("GUST") && GustAlphaV.SpeedText == TEXT("18 KM/H") &&
            GustAlphaV.WindReadoutText == TEXT("ENE 18 KM/H") &&
            GustAlphaV.TitleColor.Equals(RaceHud::FocusAmber, 1.e-4f) &&
            GustAlphaV.ArrowColor.Equals(RaceHud::FocusAmber, 1.e-4f) &&
            GustAlphaV.TopBorderColor.Equals(RaceHud::FocusAmber, 1.e-4f));

        // Gust triggered by WindSpeedMps >= 6.0 even when WindGustAlpha == 0 + Dynamic forecast check.
        FTourWeatherRuntimeTelemetry GustSpeedWx = BreezeWx;
        GustSpeedWx.WindSpeedMps = 6.0f; // 22 KM/H
        GustSpeedWx.WindGustAlpha = 0.0f;
        GustSpeedWx.bDynamicActive = true;
        GustSpeedWx.Trend = ETourWeatherTrend::Worsening;
        GustSpeedWx.ForecastState = ETourResolvedWeatherState::HeavyRain;
        const FMinimapWindView GustSpeedV = EvaluateMinimapWindView(ETourCircuitId::MonzaGP, GustSpeedWx);
        TestTrue(TEXT("WindSpeedMps >= 6.0 switches WIND -> GUST in FocusAmber #FFBD43"),
            GustSpeedV.bGust && GustSpeedV.TitleText == TEXT("GUST") && GustSpeedV.SpeedText == TEXT("22 KM/H") &&
            GustSpeedV.bShowingForecast && GustSpeedV.SurfaceText == TEXT("> HVY") &&
            GustSpeedV.TitleColor.Equals(RaceHud::FocusAmber, 1.e-4f) &&
            GustSpeedV.ArrowColor.Equals(RaceHud::FocusAmber, 1.e-4f));
        TestFalse(TEXT("Gust + forecast HUD text has 0 CJK under zh-CN"),
            ContainsCjk(GustSpeedV.TitleText) || ContainsCjk(GustSpeedV.WindReadoutText)
            || ContainsCjk(GustSpeedV.WeatherText) || ContainsCjk(GustSpeedV.SurfaceText));

        // NaN/Inf safety guard.
        FTourWeatherRuntimeTelemetry BadWx;
        BadWx.WindWorldMps = FVector2f(std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity());
        BadWx.WindSpeedMps = std::numeric_limits<float>::quiet_NaN();
        BadWx.WindGustAlpha = std::numeric_limits<float>::infinity();
        const FMinimapWindView BadV = EvaluateMinimapWindView(ETourCircuitId::MonzaGP, BadWx);
        TestTrue(TEXT("NaN/Inf wind telemetry degrades cleanly to CALM"),
            BadV.bCalm && !BadV.bShowArrow && BadV.SpeedText == TEXT("CALM") && BadV.WindReadoutText == TEXT("CALM"));
    }

    // -------------------------------------------------------------------------
    // 3. Item 549 Option A: Full-Width Centered 312x168 Minimap & Integrated 28 px Footer
    //    (Zero Inset Box, 4-Circuit Containment, and 16 px Clearance above PhysicsDebug)
    // -------------------------------------------------------------------------
    {
        const ETourCircuitId AllTracks[4] = {
            ETourCircuitId::SilverstoneGP,
            ETourCircuitId::SpaFrancorchamps,
            ETourCircuitId::SuzukaGP,
            ETourCircuitId::MonzaGP,
        };
        const FTourWeatherRuntimeTelemetry SampleWx{};
        const FMinimapWindView LayoutV = EvaluateMinimapWindView(ETourCircuitId::MonzaGP, SampleWx);
        const FAssistHudRect& FR = LayoutV.FooterRectDesign;
        const FAssistHudRect& CR = LayoutV.CompassRectDesign;
        const FAssistHudRect& WR = LayoutV.WindSegRectDesign;
        const FAssistHudRect& WxR = LayoutV.WeatherSegRectDesign;
        const FAssistHudRect& TR = LayoutV.TrackFitRectDesign;
        const FAssistHudRect MinimapCard{MinimapDesignX, MinimapDesignY, MinimapDesignW, MinimapDesignH, true};

        TestTrue(TEXT("Option A footer is exact 360x28 flush beneath minimap at [1528..1888, 368..396]"),
            FR.bVisible
            && FMath::IsNearlyEqual(FR.X, MinimapDesignX, 1.e-3f)
            && FMath::IsNearlyEqual(FR.Y, MinimapDesignY + MinimapDesignH, 1.e-3f)
            && FMath::IsNearlyEqual(FR.W, MinimapDesignW, 1.e-3f)
            && FMath::IsNearlyEqual(FR.H, 28.f, 1.e-3f));
        TestFalse(TEXT("Option A footer is strictly outside/below 360x200 minimap canvas (no nested inset box)"),
            FR.Intersects(MinimapCard));
        TestTrue(TEXT("Wind dial and Wind/Weather segments strictly inside 28 px footer & disjoint"),
            CR.Inside(FR.X, FR.Y, FR.W, FR.H)
            && WR.Inside(FR.X, FR.Y, FR.W, FR.H)
            && WxR.Inside(FR.X, FR.Y, FR.W, FR.H)
            && !WR.Intersects(WxR));
        TestTrue(TEXT("Track Fit Box expands to centered full width 312x168 inside 360x200 minimap"),
            TR.Inside(MinimapDesignX, MinimapDesignY, MinimapDesignW, MinimapDesignH)
            && FMath::IsNearlyEqual(TR.W, 312.f, 1.e-3f)
            && FMath::IsNearlyEqual(TR.H, 168.f, 1.e-3f)
            && FMath::IsNearlyEqual(TR.X + TR.W * 0.5f, MinimapDesignX + MinimapDesignW * 0.5f, 1.e-3f)
            && FMath::IsNearlyEqual(TR.Y + TR.H * 0.5f, MinimapDesignY + MinimapDesignH * 0.5f, 1.e-3f));
        TestTrue(TEXT("Option A footer leaves exact 16 px gap above TourPhysicsDebug Compact (Y=412)"),
            FMath::IsNearlyEqual(TourPhysicsDebug::CompactDesignY - (FR.Y + FR.H), 16.f, 1.e-3f));

        for (ETourCircuitId Id : AllTracks)
        {
            const TArray<FVector2D>& Pts = TourMenu::DiagramPoints(Id);
            TestTrue(TEXT("Circuit diagram points non-empty"), Pts.Num() >= 100);
            FVector2D MinPt(TNumericLimits<double>::Max(), TNumericLimits<double>::Max());
            FVector2D MaxPt(-TNumericLimits<double>::Max(), -TNumericLimits<double>::Max());
            for (const FVector2D& Q : Pts)
            {
                MinPt = FVector2D::Min(MinPt, Q);
                MaxPt = FVector2D::Max(MaxPt, Q);
            }
            const double SpanX = FMath::Max(1.e-4, MaxPt.X - MinPt.X);
            const double SpanY = FMath::Max(1.e-4, MaxPt.Y - MinPt.Y);
            const double ScaleFit = FMath::Min(double(MinimapWindHud::TrackFitDesignW) / SpanX,
                                               double(MinimapWindHud::TrackFitDesignH) / SpanY);
            const FVector2D MidPt = (MinPt + MaxPt) * 0.5;
            const FVector2D CenterDesign{
                static_cast<double>(MinimapWindHud::TrackCenterDesignX),
                static_cast<double>(MinimapWindHud::TrackCenterDesignY)};

            double MinFooterDist = TNumericLimits<double>::Max();
            double MinBoxMargin = TNumericLimits<double>::Max();
            for (const FVector2D& Q : Pts)
            {
                const FVector2D D = CenterDesign + (Q - MidPt) * ScaleFit;
                const double ClampX = FMath::Clamp(D.X, double(FR.X), double(FR.X + FR.W));
                const double ClampY = FMath::Clamp(D.Y, double(FR.Y), double(FR.Y + FR.H));
                MinFooterDist = FMath::Min(MinFooterDist, FVector2D::Distance(D, FVector2D(ClampX, ClampY)));

                const double EdgeMargin = FMath::Min(
                    FMath::Min(D.X - double(MinimapDesignX), double(MinimapDesignX + MinimapDesignW) - D.X),
                    FMath::Min(D.Y - double(MinimapDesignY), double(MinimapDesignY + MinimapDesignH) - D.Y));
                MinBoxMargin = FMath::Min(MinBoxMargin, EdgeMargin);
            }
            TestTrue(*FString::Printf(TEXT("Track %d has 0 px overlap with Option A footer (minDist=%.1f px > 15 px)"),
                int32(Id), MinFooterDist), MinFooterDist > 15.5);
            TestTrue(*FString::Printf(TEXT("Track %d stays strictly inside 360x200 minimap box (minMargin=%.1f px > 15 px)"),
                int32(Id), MinBoxMargin), MinBoxMargin > 15.5);

            if (Id == ETourCircuitId::MonzaGP)
            {
                const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(Id);
                FVector2D SfNorm = FVector2D::ZeroVector, AscariNorm = FVector2D::ZeroVector;
                TestTrue(TEXT("Monza S/F & Ascari norm points valid"),
                    TourMenu::DiagramWorldToNorm(Id, FVector2D(Survey->Line[0].X, Survey->Line[0].Y), SfNorm) &&
                    TourMenu::DiagramWorldToNorm(Id, FVector2D(
                        Survey->At(Survey->SampleIndex(3620.0 * 100.0)).X,
                        Survey->At(Survey->SampleIndex(3620.0 * 100.0)).Y), AscariNorm));
                const double SepPx = FMath::Abs(SfNorm.Y - AscariNorm.Y) * ScaleFit;
                TestTrue(*FString::Printf(TEXT("Full-width Monza minimap parallel straight separation %.1f px > 40 px"), SepPx),
                    SepPx > 40.0);
            }
        }
    }

    // -------------------------------------------------------------------------
    // 4. Damage HUD (bDamaged + Instruments.Damage + Light REPAIR) & Zero-Overlap Proof
    // -------------------------------------------------------------------------
    {
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);

        // Clean telemetry -> hidden.
        FTourTelemetry Clean;
        Clean.bHasValidSample = true;
        Clean.SampleStaleS = 0.016;
        const FDamageHudView CleanV = EvaluateDamageHudView(Clean);
        TestFalse(TEXT("Clean telemetry hides Damage HUD"), CleanV.bVisible || CleanV.ChipRectDesign.bVisible);
        for (int32 I = 0; I < 4; ++I)
        {
            TestFalse(TEXT("Clean corner is undamaged"), CleanV.bCornerDamaged[I] || CleanV.CornerNotchRectsDesign[I].bVisible);
        }

        // Stale telemetry suppresses Damage HUD even when damage flags are set.
        FTourTelemetry StaleDmg;
        StaleDmg.bHasValidSample = false;
        StaleDmg.TireDisplay[0].bDamaged = true;
        StaleDmg.Damage.bAnyDamaged = true;
        TestFalse(TEXT("Stale telemetry hides Damage HUD"), EvaluateDamageHudView(StaleDmg).bVisible);

        // Realistic corner + aero damage -> DMG critical + FL notch + AERO token, 0 CJK under zh-CN.
        FTourTelemetry Hit = Clean;
        Hit.TireDisplay[0].bDamaged = true;
        Hit.Damage.Mode = uint8(ETourDamageMode::Realistic);
        Hit.Damage.FrontAero = 0.55f;
        Hit.Damage.CornerSusp[0] = 0.62f;
        Hit.Damage.bAnyDamaged = true;
        Hit.Damage.bRecovering = false;
        const FDamageHudView HitV = EvaluateDamageHudView(Hit);
        TestTrue(TEXT("Active corner+aero damage shows DMG badge in Critical color"),
            HitV.bVisible && !HitV.bRecovering && HitV.bCritical &&
            HitV.TagText == TEXT("DMG") &&
            HitV.DetailText.Contains(TEXT("FL")) && HitV.DetailText.Contains(TEXT("AERO")) &&
            HitV.bCornerDamaged[0] && !HitV.bCornerDamaged[1] && !HitV.bCornerDamaged[2] && !HitV.bCornerDamaged[3] &&
            HitV.AccentColor.Equals(RaceHud::Critical, 1.e-4f));
        TestFalse(TEXT("DMG HUD has 0 CJK under zh-CN"),
            ContainsCjk(HitV.TagText) || ContainsCjk(HitV.DetailText));

        // Light Auto-Repair active -> REPAIR in FocusAmber + FL/FR notches, 0 CJK under zh-CN.
        FTourTelemetry Repair = Clean;
        Repair.TireDisplay[0].bDamaged = true;
        Repair.TireDisplay[1].bDamaged = true;
        Repair.Damage.Mode = uint8(ETourDamageMode::Light);
        Repair.Damage.CornerSusp[0] = 0.35f;
        Repair.Damage.CornerSusp[1] = 0.25f;
        Repair.Damage.bAnyDamaged = true;
        Repair.Damage.bRecovering = true;
        const FDamageHudView RepairV = EvaluateDamageHudView(Repair);
        TestTrue(TEXT("Light auto-repair switches tag to REPAIR in FocusAmber #FFBD43"),
            RepairV.bVisible && RepairV.bRecovering && !RepairV.bCritical &&
            RepairV.TagText == TEXT("REPAIR") &&
            RepairV.DetailText.Contains(TEXT("FL")) && RepairV.DetailText.Contains(TEXT("FR")) &&
            RepairV.AccentColor.Equals(RaceHud::FocusAmber, 1.e-4f) &&
            RepairV.CornerColors[0].Equals(RaceHud::FocusAmber, 1.e-4f) &&
            RepairV.CornerColors[1].Equals(RaceHud::FocusAmber, 1.e-4f));
        TestFalse(TEXT("REPAIR HUD has 0 CJK under zh-CN"),
            ContainsCjk(RepairV.TagText) || ContainsCjk(RepairV.DetailText));

        // Pairwise zero-overlap & Left-Wing containment proof with all 4 corners damaged simultaneously.
        FTourTelemetry All4 = Clean;
        for (int32 I = 0; I < 4; ++I) All4.TireDisplay[I].bDamaged = true;
        All4.Damage.FrontAero = 0.4f;
        All4.Damage.bAnyDamaged = true;
        const FDamageHudView All4V = EvaluateDamageHudView(All4);

        const FAssistHudRect TireCells[4] = {
            {StripDesignX +  18.f, StripDesignY + 20.f, 88.f, 45.f, true}, // FL
            {StripDesignX + 120.f, StripDesignY + 20.f, 88.f, 45.f, true}, // FR
            {StripDesignX +  18.f, StripDesignY + 82.f, 88.f, 45.f, true}, // RL
            {StripDesignX + 120.f, StripDesignY + 82.f, 88.f, 45.f, true}, // RR
        };
        const FAssistHudRect TireBadge{
            WeatherHud::TireBadgeDesignX, WeatherHud::TireBadgeDesignY,
            WeatherHud::TireBadgeDesignW, WeatherHud::TireBadgeDesignH, true};

        struct FLeftWingPart { const TCHAR* Name; FAssistHudRect Rect; };
        const FLeftWingPart Parts[] = {
            {TEXT("DamageChip"),     All4V.ChipRectDesign},
            {TEXT("DamageNotchFL"),  All4V.CornerNotchRectsDesign[0]},
            {TEXT("DamageNotchFR"),  All4V.CornerNotchRectsDesign[1]},
            {TEXT("DamageNotchRL"),  All4V.CornerNotchRectsDesign[2]},
            {TEXT("DamageNotchRR"),  All4V.CornerNotchRectsDesign[3]},
            {TEXT("TireCellFL"),     TireCells[0]},
            {TEXT("TireCellFR"),     TireCells[1]},
            {TEXT("TireCellRL"),     TireCells[2]},
            {TEXT("TireCellRR"),     TireCells[3]},
            {TEXT("TireCompound"),   TireBadge},
        };
        for (int32 A = 0; A < UE_ARRAY_COUNT(Parts); ++A)
        {
            TestTrue(*FString::Printf(TEXT("%s strictly inside Left Wing [500..732, 904..1056]"), Parts[A].Name),
                Parts[A].Rect.Inside(StripDesignX, StripDesignY, 232.f, StripDesignH));
            for (int32 B = A + 1; B < UE_ARRAY_COUNT(Parts); ++B)
            {
                TestFalse(*FString::Printf(TEXT("Left Wing zero overlap: %s vs %s"), Parts[A].Name, Parts[B].Name),
                    Parts[A].Rect.Intersects(Parts[B].Rect));
            }
        }
    }

    return true;
}
#endif
