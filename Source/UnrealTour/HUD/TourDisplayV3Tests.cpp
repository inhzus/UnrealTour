#include "../TourDisplay.h"
#include "../TourManual.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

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

    // 1. Exact 768x124 @ 1080p normalized bounds and 3-wing decomposition.
    const FTourHudStripRect R = ComputeInstrumentStripRect(SafeFrameW, SafeFrameH, true, false, false, false);
    TestTrue(TEXT("V3 Strip visible in-race"), R.bVisible);
    TestTrue(TEXT("Normalized X == 0.300000"), FMath::IsNearlyEqual(R.X / SafeFrameW, 0.300000f, 1.e-5f));
    TestTrue(TEXT("Normalized Y == 0.859259"), FMath::IsNearlyEqual(R.Y / SafeFrameH, 928.f / 1080.f, 1.e-5f));
    TestTrue(TEXT("Normalized W == 0.400000"), FMath::IsNearlyEqual(R.W / SafeFrameW, 0.400000f, 1.e-5f));
    TestTrue(TEXT("Normalized H == 0.114815"), FMath::IsNearlyEqual(R.H / SafeFrameH, 124.f / 1080.f, 1.e-5f));
    TestTrue(TEXT("Normalized BottomMargin == 0.025926"),
        FMath::IsNearlyEqual((SafeFrameH - (R.Y + R.H)) / SafeFrameH, 28.f / 1080.f, 1.e-5f));
    TestTrue(TEXT("Left/Right symmetric around screen midline"),
        FMath::IsNearlyEqual(R.X + R.W * 0.5f, SafeFrameW * 0.5f, 1.e-4f));
    TestTrue(TEXT("Three wings tile strip exactly (200 + 368 + 200 = 768)"),
        FMath::IsNearlyEqual(R.LeftWingW + R.CenterClusterW + R.RightWingW, R.W, 1.e-4f) &&
        FMath::IsNearlyEqual(R.CenterClusterX, R.LeftWingX + R.LeftWingW, 1.e-4f) &&
        FMath::IsNearlyEqual(R.RightWingX, R.CenterClusterX + R.CenterClusterW, 1.e-4f));

    // 2. Resolution scaling check: 1080p, 1440p, 4K, 16:10, ultrawide.
    struct FResCase { const TCHAR* Name; float ResX, ResY; float ExpX, ExpY, ExpW, ExpH, ExpMargin; };
    const FResCase Cases[] = {
        {TEXT("1080p"),     1920.f, 1080.f,  576.f,  928.f,  768.f, 124.f, 28.f},
        {TEXT("1440p"),     2560.f, 1440.f,  768.f, 1237.3333f, 1024.f, 165.3333f, 37.3333f},
        {TEXT("4K"),        3840.f, 2160.f, 1152.f, 1856.f, 1536.f, 248.f, 56.f},
        {TEXT("16:10"),     1920.f, 1200.f,  576.f,  988.f,  768.f, 124.f, 88.f},
        {TEXT("Ultrawide"), 2560.f, 1080.f,  896.f,  928.f,  768.f, 124.f, 28.f},
    };
    for (const FResCase& C : Cases)
    {
        const float Scale = FMath::Min(C.ResX / SafeFrameW, C.ResY / SafeFrameH);
        const float OffX = (C.ResX - SafeFrameW * Scale) * 0.5f;
        const float OffY = (C.ResY - SafeFrameH * Scale) * 0.5f;
        const float PxX = OffX + R.X * Scale;
        const float PxY = OffY + R.Y * Scale;
        const float PxW = R.W * Scale;
        const float PxH = R.H * Scale;
        const float PxMargin = C.ResY - (PxY + PxH);
        TestTrue(*FString::Printf(TEXT("%s physical strip bounds within <=0.5px"), C.Name),
            FMath::IsNearlyEqual(PxX, C.ExpX, 0.5f) &&
            FMath::IsNearlyEqual(PxY, C.ExpY, 0.5f) &&
            FMath::IsNearlyEqual(PxW, C.ExpW, 0.5f) &&
            FMath::IsNearlyEqual(PxH, C.ExpH, 0.5f) &&
            FMath::IsNearlyEqual(PxMargin, C.ExpMargin, 0.5f));
        TestTrue(*FString::Printf(TEXT("%s strip centered horizontally"), C.Name),
            FMath::IsNearlyEqual(PxX + PxW * 0.5f, C.ResX * 0.5f, 0.5f));
    }

    // 3. Visibility gating (hidden when HUD off, Menu, Settings, Inspect).
    TestFalse(TEXT("Hidden when HUD off"), ComputeInstrumentStripRect(SafeFrameW, SafeFrameH, false, false, false, false).bVisible);
    TestFalse(TEXT("Hidden in Main Menu"), ComputeInstrumentStripRect(SafeFrameW, SafeFrameH, true, true, false, false).bVisible);
    TestFalse(TEXT("Hidden when Settings open"), ComputeInstrumentStripRect(SafeFrameW, SafeFrameH, true, false, true, false).bVisible);
    TestFalse(TEXT("Hidden in Inspect mode"), ComputeInstrumentStripRect(SafeFrameW, SafeFrameH, true, false, false, true).bVisible);

    // 4. Pairwise zero-overlap verification across ALL simultaneously visible HUD modules.
    const FTourPerfOverlayRect PerfDet = ComputePerfOverlayRect(SafeFrameW, SafeFrameH, EPerfOverlayMode::Detailed, true, true, false, false, false);
    const FTourStartLightsRect Lights = ComputeStartLightsRect(SafeFrameW, SafeFrameH, ETourStartPhase::AllRedHold, false, false, false);

    // Drive mode visible widgets (DriveBar + Minimap + Strip + Warnings + Top widgets).
    const FV3Rect2F DriveWidgets[] = {
        {TEXT("RaceTowerHeader"), TowerX, TowerY, TowerW, TowerH},
        {TEXT("Standings8Car"),   48.f, 108.f, 348.f, 8.f * 43.f - 3.f},
        {TEXT("ExitSpectateBtn"), 48.f, 121.f + 43.f * 8.f, 190.f, 40.f},
        {TEXT("PerfDetailed"),    PerfDet.X, PerfDet.Y, PerfDet.W, PerfDet.H},
        {TEXT("AlertBanner"),     AlertBannerX, AlertBannerY, AlertBannerW, AlertBannerH},
        {TEXT("TopRightLap"),     1190.f, 39.f, 362.f, 109.f},
        {TEXT("StartLights"),     Lights.X, Lights.Y, Lights.W, Lights.H},
        {TEXT("Minimap"),         48.f, 596.f, 226.f, 169.f},
        {TEXT("DriveBar"),        DriveBarX, DriveBarY, DriveBarW, DriveBarH},
        {TEXT("InstrumentStrip"), R.X, R.Y, R.W, R.H},
        {TEXT("WarningsBox"),     WarningsBoxX, WarningsBoxY, WarningsBoxW, WarningsBoxH},
    };
    for (int32 A = 0; A < UE_ARRAY_COUNT(DriveWidgets); ++A)
    {
        TestTrue(*FString::Printf(TEXT("Drive widget %s inside 1600x900 safe frame"), DriveWidgets[A].Name),
            DriveWidgets[A].X >= 0.f && DriveWidgets[A].Y >= 0.f &&
            DriveWidgets[A].X + DriveWidgets[A].W <= SafeFrameW &&
            DriveWidgets[A].Y + DriveWidgets[A].H <= SafeFrameH);
        for (int32 B = A + 1; B < UE_ARRAY_COUNT(DriveWidgets); ++B)
        {
            TestFalse(*FString::Printf(TEXT("Zero overlap: %s vs %s"), DriveWidgets[A].Name, DriveWidgets[B].Name),
                DriveWidgets[A].Intersects(DriveWidgets[B]));
        }
    }

    // Spectate mode visible widgets (SpectateBar replaces DriveBar & Minimap).
    const FV3Rect2F SpectateWidgets[] = {
        {TEXT("RaceTowerHeader"), TowerX, TowerY, TowerW, TowerH},
        {TEXT("Standings8Car"),   48.f, 108.f, 348.f, 8.f * 43.f - 3.f},
        {TEXT("ExitSpectateBtn"), 48.f, 121.f + 43.f * 8.f, 190.f, 40.f},
        {TEXT("PerfDetailed"),    PerfDet.X, PerfDet.Y, PerfDet.W, PerfDet.H},
        {TEXT("AlertBanner"),     AlertBannerX, AlertBannerY, AlertBannerW, AlertBannerH},
        {TEXT("TopRightLap"),     1190.f, 39.f, 362.f, 109.f},
        {TEXT("StartLights"),     Lights.X, Lights.Y, Lights.W, Lights.H},
        {TEXT("SpectateBar"),     SpectateBarX, SpectateBarY, SpectateBarW, SpectateBarH},
        {TEXT("InstrumentStrip"), R.X, R.Y, R.W, R.H},
        {TEXT("WarningsBox"),     WarningsBoxX, WarningsBoxY, WarningsBoxW, WarningsBoxH},
    };
    for (int32 A = 0; A < UE_ARRAY_COUNT(SpectateWidgets); ++A)
    {
        for (int32 B = A + 1; B < UE_ARRAY_COUNT(SpectateWidgets); ++B)
        {
            TestFalse(*FString::Printf(TEXT("Spectate zero overlap: %s vs %s"), SpectateWidgets[A].Name, SpectateWidgets[B].Name),
                SpectateWidgets[A].Intersects(SpectateWidgets[B]));
        }
    }

    // 5. Explicit V3 clearance & hitbox relocation checks.
    TestTrue(TEXT("DriveBar right clearance >= 24px left of InstrumentStrip"),
        (R.X - (DriveBarX + DriveBarW)) >= 24.f - 0.01f);
    TestTrue(TEXT("WarningsBox left clearance >= 20px right of InstrumentStrip"),
        (WarningsBoxX - (R.X + R.W)) >= 20.f - 0.01f);
    TestTrue(TEXT("SpectateBar bottom clearance >= 21px above InstrumentStrip"),
        (R.Y - (SpectateBarY + SpectateBarH)) >= 21.f - 0.01f);
    TestTrue(TEXT("PrevCar hitbox inside relocated SpectateBar"),
        FMath::IsNearlyEqual(SpectatePrevHitX, 492.f) && FMath::IsNearlyEqual(SpectatePrevHitY, 668.f) &&
        FMath::IsNearlyEqual(SpectatePrevHitW, 120.f) && FMath::IsNearlyEqual(SpectatePrevHitH, 84.f));
    TestTrue(TEXT("NextCar hitbox inside relocated SpectateBar"),
        FMath::IsNearlyEqual(SpectateNextHitX, 962.f) && FMath::IsNearlyEqual(SpectateNextHitY, 668.f) &&
        FMath::IsNearlyEqual(SpectateNextHitW, 145.f) && FMath::IsNearlyEqual(SpectateNextHitH, 84.f));
    const FV3Rect2F OldPrevHit{TEXT("OldPrev"), 48.f, 774.f, 120.f, 84.f};
    const FV3Rect2F NewPrevHit{TEXT("NewPrev"), SpectatePrevHitX, SpectatePrevHitY, SpectatePrevHitW, SpectatePrevHitH};
    TestFalse(TEXT("Relocated PrevCar hitbox does not overlap old position"), OldPrevHit.Intersects(NewPrevHit));

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayV3BrakingAndTelemetryTest, "UnrealTour.Display.V3BrakingAndTelemetry",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourDisplayV3BrakingAndTelemetryTest::RunTest(const FString&)
{
    using namespace TourHudLayout;

    // 1. Braking-cue state machine: Idle -> Advisory -> Prepare -> BrakeUrgent -> BrakeResponding -> Release -> Idle.
    TourDrive::FBrakeCue Cue;
    TestEqual(TEXT("Empty cue is Idle"), EvaluateBrakeCuePhase(true, Cue, 180., 0.f, false), ETourBrakeCuePhase::Idle);

    Cue.Turn = 3;
    Cue.bRight = true;
    Cue.TargetKph = 92.;
    Cue.MarginM = 42.;
    Cue.bBrake = false;
    TestEqual(TEXT("Hidden cue forces Idle"), EvaluateBrakeCuePhase(false, Cue, 220., 0.f, false), ETourBrakeCuePhase::Idle);
    TestEqual(TEXT("Already below target+2.16 is static Advisory"), EvaluateBrakeCuePhase(true, Cue, 93., 0.f, false), ETourBrakeCuePhase::Advisory);
    TestEqual(TEXT("Approaching faster than target+2.16 with +Margin is Prepare"),
        EvaluateBrakeCuePhase(true, Cue, 226., 0.f, false), ETourBrakeCuePhase::Prepare);
    // Pressing brake pedal alone when !bBrake must NEVER fabricate a red braking prompt.
    TestEqual(TEXT("Manual brake without bBrake stays Prepare"),
        EvaluateBrakeCuePhase(true, Cue, 226., 0.85f, true), ETourBrakeCuePhase::Prepare);

    Cue.bBrake = true;
    Cue.MarginM = -4.;
    TestEqual(TEXT("bBrake without pedal response is BrakeUrgent"),
        EvaluateBrakeCuePhase(true, Cue, 221., 0.05f, false), ETourBrakeCuePhase::BrakeUrgent);
    TestEqual(TEXT("bBrake with BrakeInput >= 0.20 is BrakeResponding"),
        EvaluateBrakeCuePhase(true, Cue, 160., 0.20f, false), ETourBrakeCuePhase::BrakeResponding);
    TestEqual(TEXT("bBrake with ABS active is BrakeResponding even below 0.20 pedal"),
        EvaluateBrakeCuePhase(true, Cue, 150., 0.10f, true), ETourBrakeCuePhase::BrakeResponding);
    TestEqual(TEXT("Releasing brake while bBrake holds returns to BrakeUrgent"),
        EvaluateBrakeCuePhase(true, Cue, 150., 0.0f, false), ETourBrakeCuePhase::BrakeUrgent);
    // Same-turn hysteresis: positive margin while bBrake stays true remains red BRAKE.
    Cue.MarginM = 5.;
    TestEqual(TEXT("Positive margin with held bBrake stays BrakeUrgent"),
        EvaluateBrakeCuePhase(true, Cue, 150., 0.f, false), ETourBrakeCuePhase::BrakeUrgent);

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

    // 3. Signed margin & pressure bar formatting (no -0 m, single-round bar).
    TestEqual(TEXT("Positive margin"), FormatSignedMarginM(41.6), FString(TEXT("+42 m")));
    TestEqual(TEXT("Negative margin"), FormatSignedMarginM(-4.2), FString(TEXT("-4 m")));
    TestEqual(TEXT("Near-zero negative avoids -0 m"), FormatSignedMarginM(-0.2), FString(TEXT("0 m")));
    TestEqual(TEXT("186 kPa -> 1.86"), FormatPressureBar(186.0), FString(TEXT("1.86")));
    TestEqual(TEXT("185.6 kPa -> 1.86"), FormatPressureBar(185.6), FString(TEXT("1.86")));
    TestEqual(TEXT("Non-positive pressure -> --"), FormatPressureBar(0.0), FString(TEXT("--")));

    // 4. ABS/TCS 3-state intervention, 120 ms hold, immediate Off clear, and ESC isolation.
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

    // Release raw ABS: must hold Active for 120 ms, then return to Armed.
    Tel.UpdateAidHold(0.060, true, false, true, false);
    TestEqual(TEXT("ABS holds Active at 60 ms"), Tel.AbsState, ETourAidState::Active);
    Tel.UpdateAidHold(0.070, true, false, true, false);
    TestEqual(TEXT("ABS returns to Armed after 120 ms"), Tel.AbsState, ETourAidState::Armed);

    // Turning ABS off during active hold clears immediately.
    Tel.UpdateAidHold(0.016, true, true, true, true);
    TestEqual(TEXT("Both Active"), Tel.TcState, ETourAidState::Active);
    Tel.UpdateAidHold(0.016, false, false, false, false);
    TestEqual(TEXT("ABS clears immediately on Off"), Tel.AbsState, ETourAidState::Off);
    TestEqual(TEXT("TCS clears immediately on Off"), Tel.TcState, ETourAidState::Off);

    // 5. Full-range 2D G-force world-velocity diff + yaw unrotation accuracy across 30/60/120 Hz.
    for (int32 Hz : {30, 60, 120})
    {
        FTourTelemetry G;
        const double Dt = 1.0 / double(Hz);
        // Car heading +90 deg (+Y world): straight braking (-1.5g along +Y) + right turn (+1.2g along -X).
        // Forward = (0, 1, 0), Right = (-1, 0, 0) in UE left-handed Z-up? Wait: FRotator(0,90,0):
        // Forward = (0,1,0), Right = (-1,0,0) -> wait: Cross(Up(0,0,1), Fwd(0,1,0)) = (-1,0,0) in RH,
        // in UE LH: FRotator(0,90,0).RotateVector(0,1,0) = (-1,0,0). UnrotateVector((-1,0,0)) = (0,1,0) (+Y = LAT!).
        const FVector Fwd(0., 1., 0.);
        const FVector WorldAccelMps2(-1.2 * 9.81, -1.5 * 9.81, 0.); // Local LONG = -1.5g, Local LAT = +1.2g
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
        TestTrue(*FString::Printf(TEXT("%d Hz G trail populated"), Hz), G.GTrailCount == FTourTelemetry::GTrailCapacity);
        TestTrue(*FString::Printf(TEXT("%d Hz 1s peak vector captures steady vector"), Hz),
            FMath::IsNearlyEqual(G.PeakGVec.Size(), FMath::Sqrt(1.2 * 1.2 + 1.5 * 1.5), 0.02));
    }

    // 6. Staleness & ResetRun guard (default-initialized telemetry must be stale before first valid physics sample).
    FTourTelemetry Fresh;
    TestTrue(TEXT("Fresh telemetry is stale before first physics sample"), Fresh.IsStale());
    Fresh.bHasValidSample = true;
    Fresh.SampleStaleS = 0.26;
    TestTrue(TEXT("Stale after >250ms interruption"), Fresh.IsStale());
    Fresh.SampleStaleS = 0.016;
    TestFalse(TEXT("Valid within 250ms"), Fresh.IsStale());
    Fresh.ResetRun();
    TestTrue(TEXT("ResetRun clears valid sample and history"), Fresh.IsStale() && Fresh.GTrailCount == 0 && !Fresh.bHudAccelInit);

    return true;
}
#endif
