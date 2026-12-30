#include "TourDisplayInternal.h"
#include "../TourDisplay.h"
#include "../TourManual.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourInstrumentChecks,"UnrealTour.Display.Telemetry",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourInstrumentChecks::RunTest(const FString&)
{
    FTourTelemetry Data;
    Data.UpdateGear(-10.,0.f);
    TestEqual(TEXT("Reverse"),Data.Gear,-1);
    Data.UpdateGear(0.,0.f);
    TestEqual(TEXT("Neutral"),Data.Gear,0);
    Data.UpdateGear(240.,1.f);
    TestEqual(TEXT("Sixth gear"),Data.Gear,6);
    Data.UpdateGear(225.,0.f);
    TestEqual(TEXT("Hysteresis holds gear"),Data.Gear,6);
    Data.UpdateGear(274.99,1.f);
    TestEqual(TEXT("Below final upshift"),Data.Gear,6);
    Data.UpdateGear(275.,1.f);
    TestEqual(TEXT("Seventh begins at 275"),Data.Gear,7);
    Data.UpdateGear(350.,1.f);
    TestTrue(TEXT("Tach still below limiter at 350"),Data.Gear==7 && FMath::IsNearlyEqual(Data.Rpm,7863.,1.));
    Data.UpdateGear(245.,0.f);
    TestEqual(TEXT("Holds seventh at 245"),Data.Gear,7);
    Data.UpdateGear(244.99,0.f);
    TestEqual(TEXT("Returns to sixth below 245"),Data.Gear,6);
    TourDrive::FLap Lap;
    for (int I=1; I<=600; ++I)
    {
        Lap.Advance(.1,(I%600)*500.,300000.,true);
        Data.UpdateSplit(Lap,300000.);
        if (I==599) TestFalse(TEXT("No reference until finish"),Data.Delta.IsSet());
    }
    for (int I=1; I<=250; ++I)
    {
        Lap.Advance(.095,I*500.,300000.,true);
        Data.UpdateSplit(Lap,300000.);
    }
    TestEqual(TEXT("Second sector"),Data.Sector,2);
    TestTrue(TEXT("Delta resets at sector boundaries"),FMath::IsNearlyEqual(Data.Delta.Get(0.),-.36,.001));
    Lap.Advance(.1,125500.,300000.,false);
    Data.UpdateSplit(Lap,300000.);
    TestFalse(TEXT("Invalid lap suppresses split"),Data.Delta.IsSet());

    // Unified HUD PerfOverlay placement, zero-overlap, mode cycling, and menu-hidden checks.
    using TourSettings::EPerfOverlayMode;
    using namespace TourHudLayout;
    TestEqual(TEXT("F3 cycle Compact -> Detailed"), NextPerfOverlayMode(EPerfOverlayMode::Compact), EPerfOverlayMode::Detailed);
    TestEqual(TEXT("F3 cycle Detailed -> Off"), NextPerfOverlayMode(EPerfOverlayMode::Detailed), EPerfOverlayMode::Off);
    TestEqual(TEXT("F3 cycle Off -> Compact"), NextPerfOverlayMode(EPerfOverlayMode::Off), EPerfOverlayMode::Compact);

    const FTourPerfOverlayRect CompactInRace = ComputePerfOverlayRect(SafeFrameW, SafeFrameH,
        EPerfOverlayMode::Compact, true, true, false, false, false, 8, false);
    const FTourPerfOverlayRect DetailedInRace = ComputePerfOverlayRect(SafeFrameW, SafeFrameH,
        EPerfOverlayMode::Detailed, true, true, false, false, false, 8, false);
    const FTourHudRect Order8 = ComputeOrderRect(true, true, 8, false, false, false);
    TestTrue(TEXT("Compact PerfOverlay visible in-race with unified spec size"),
        CompactInRace.bVisible && FMath::IsNearlyEqual(CompactInRace.W, CompactW) && FMath::IsNearlyEqual(CompactInRace.H, CompactH));
    TestTrue(TEXT("Detailed PerfOverlay visible in-race with unified spec size"),
        DetailedInRace.bVisible && FMath::IsNearlyEqual(DetailedInRace.W, DetailedW) && FMath::IsNearlyEqual(DetailedInRace.H, DetailedH));
    TestTrue(TEXT("PerfOverlay anchored cleanly below 8-car Standings on left rail"),
        FMath::IsNearlyEqual(DetailedInRace.X, LeftRailX) &&
        FMath::IsNearlyEqual(DetailedInRace.Y, Order8.Y + Order8.H + LeftRailGap));
    TestFalse(TEXT("PerfOverlay hidden in Main Menu"),
        ComputePerfOverlayRect(SafeFrameW, SafeFrameH, EPerfOverlayMode::Compact, true, false, true, false, false).bVisible);
    TestFalse(TEXT("PerfOverlay hidden when Settings open"),
        ComputePerfOverlayRect(SafeFrameW, SafeFrameH, EPerfOverlayMode::Detailed, true, false, false, true, false).bVisible);
    TestFalse(TEXT("PerfOverlay hidden in Inspect mode"),
        ComputePerfOverlayRect(SafeFrameW, SafeFrameH, EPerfOverlayMode::Compact, true, false, false, false, true).bVisible);
    TestFalse(TEXT("PerfOverlay hidden when Off"),
        ComputePerfOverlayRect(SafeFrameW, SafeFrameH, EPerfOverlayMode::Off, true, false, false, false, false).bVisible);
    const FTourPerfOverlayRect HiddenHudRect = ComputePerfOverlayRect(SafeFrameW, SafeFrameH,
        EPerfOverlayMode::Compact, false, false, false, false, false);
    TestTrue(TEXT("PerfOverlay snaps to top-left when HUD hidden"),
        HiddenHudRect.bVisible && FMath::IsNearlyEqual(HiddenHudRect.X, LeftRailX) && FMath::IsNearlyEqual(HiddenHudRect.Y, LeftRailTopY));
    return true;
}
#endif
