#include "TourCircuitSignals.h"
#include "TourDisplay.h"
#include "Track/TourTrack.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Misc/AutomationTest.h"
#include <limits>

namespace
{
    TourCircuitSignals::FEvaluationInput MakeBaseInput()
    {
        TourCircuitSignals::FEvaluationInput In;
        In.Dt = 1.f / 60.f;
        In.StartSequence.SkipImmediate();
        In.StartSequence.RaceElapsedS = 20.0;
        In.bAllowInstantGreenPulse = true;
        In.TrackLengthM = 6000.f;
        In.SectorFractions[0] = 0.30f; // S1: [0, 1800)
        In.SectorFractions[1] = 0.70f; // S2: [1800, 4200), S3: [4200, 6000)
        In.bMultiCarSession = true;
        In.bQualifyingMode = false;
        In.FocusCarIndex = 0;
        In.FocusCarStationM = 500.f;
        return In;
    }

    TourCircuitSignals::FCarSignalInput MakeHealthyCar(int32 CarIdx, float StationM, float SpeedMps = 55.f)
    {
        TourCircuitSignals::FCarSignalInput C;
        C.CarIndex = CarIdx;
        C.StationM = StationM;
        C.TotalProgressM = 1000.f + StationM;
        C.SpeedMps = SpeedMps;
        C.RefSpeedMps = 60.f;
        C.RefAccelMps2 = 0.f;
        C.AbsCurvatureInvM = 0.001f;
        C.HalfLengthM = 2.3f;
        return C;
    }

    void StepSignals(
        TourCircuitSignals::FEvaluatorState& State,
        TourCircuitSignals::FEvaluationInput& In,
        TourCircuitSignals::FLiveCircuitSignalSnapshot& Snap,
        float TotalSeconds,
        float Dt = 0.05f)
    {
        float Remaining = TotalSeconds;
        while (Remaining > 1.e-5f)
        {
            In.Dt = FMath::Min(Dt, Remaining);
            TourCircuitSignals::UpdateLiveSignals(State, In, Snap);
            Remaining -= In.Dt;
        }
    }
} // namespace

// 1. Standing-start gantry & panel linkage (pure FIA lights-out, no "GO" text) + strict panel priority ladder.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCircuitSignalsStartAndPriorityTest,
    "UnrealTour.CircuitSignals.StartLightsAndPriorityLadder",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCircuitSignalsStartAndPriorityTest::RunTest(const FString&)
{
    using namespace TourCircuitSignals;

    FEvaluatorState State;
    FLiveCircuitSignalSnapshot Snap;
    FEvaluationInput In = MakeBaseInput();

    // Menu showcase locks all flags Off, gantry Off, PitExit Off, and freezes RenderStability.
    In.bInMenuShowcase = true;
    In.StartSequence.Reset(true);
    UpdateLiveSignals(State, In, Snap);
    TestTrue(TEXT("Menu snapshot valid"), Snap.bValid);
    TestTrue(TEXT("Menu forces RenderStabilityFreeze"), Snap.bRenderStabilityFreeze);
    TestEqual(TEXT("Menu BlinkPhase locked 1.0"), Snap.BlinkPhase01, 1.0f);
    TestEqual(TEXT("Menu GlobalFlag Off"), Snap.GlobalFlag, EFiaFlagState::Off);
    TestEqual(TEXT("Menu LitRedPods 0"), int32(Snap.LitRedPods), 0);
    TestFalse(TEXT("Menu GantryGreen false"), Snap.bGantryGreenLit);
    TestEqual(TEXT("Menu PitExit Off"), Snap.PitExitLight, EPitExitLightState::Off);
    TestEqual(TEXT("Menu panel resolves Off"), ResolvePanelFlag(Snap, 100.f, 0, true), EFiaFlagState::Off);

    // Standing start: Staging -> 1..5 red pods -> Lights out (T=10.0 s) -> 3.0 s gantry green -> Active.
    State.Reset();
    In.bInMenuShowcase = false;
    In.StartSequence.Reset(true);
    In.Dt = 0.05f;

    // Staging at T=2.0 s: 0 red, hold active, panels strictly Off.
    In.StartSequence.Advance(2.0, false);
    UpdateLiveSignals(State, In, Snap);
    TestTrue(TEXT("Staging holds start"), Snap.bStartHoldActive);
    TestEqual(TEXT("Staging 0 red pods"), int32(Snap.LitRedPods), 0);
    TestFalse(TEXT("Staging gantry green false"), Snap.bGantryGreenLit);
    TestEqual(TEXT("Staging GlobalFlag Off"), Snap.GlobalFlag, EFiaFlagState::Off);
    TestEqual(TEXT("Staging trackside panel Off"), ResolvePanelFlag(Snap, 250.f, 0, true), EFiaFlagState::Off);

    // RedLights at T=7.2 s: 3 red pods lit, trackside panels remain Off.
    In.StartSequence.Advance(5.2, false);
    UpdateLiveSignals(State, In, Snap);
    TestTrue(TEXT("RedLights holds start"), Snap.bStartHoldActive);
    TestEqual(TEXT("RedLights 3 red pods"), int32(Snap.LitRedPods), 3);
    TestEqual(TEXT("RedLights trackside panel Off"), ResolvePanelFlag(Snap, 250.f, 0, false), EFiaFlagState::Off);

    // AllRedHold at T=9.5 s: 5 red pods lit, trackside panels remain Off.
    In.StartSequence.Advance(2.3, false);
    UpdateLiveSignals(State, In, Snap);
    TestTrue(TEXT("AllRedHold holds start"), Snap.bStartHoldActive);
    TestEqual(TEXT("AllRedHold 5 red pods"), int32(Snap.LitRedPods), 5);
    TestEqual(TEXT("AllRedHold trackside panel Off"), ResolvePanelFlag(Snap, 250.f, 0, true), EFiaFlagState::Off);

    // Lights out at T=10.1 s: 0 red pods, 3D gantry green lit, trackside panels immediately switch to Green.
    In.StartSequence.Advance(0.6, false);
    UpdateLiveSignals(State, In, Snap);
    TestFalse(TEXT("Lights-out clears start hold"), Snap.bStartHoldActive);
    TestEqual(TEXT("Lights-out 0 red pods"), int32(Snap.LitRedPods), 0);
    TestTrue(TEXT("Lights-out 3D gantry green lit"), Snap.bGantryGreenLit);
    TestEqual(TEXT("Lights-out GlobalFlag Green"), Snap.GlobalFlag, EFiaFlagState::Green);
    TestEqual(TEXT("Lights-out trackside panel Green"), ResolvePanelFlag(Snap, 250.f, 0, true), EFiaFlagState::Green);

    // Post 3.0 s gantry green hold (T=13.2 s): gantry green extinguishes, trackside panels stay Green.
    In.StartSequence.Advance(3.1, false);
    UpdateLiveSignals(State, In, Snap);
    TestFalse(TEXT("Gantry green turns off after 3.0 s"), Snap.bGantryGreenLit);
    TestEqual(TEXT("Trackside panel stays Green after gantry green hold"), ResolvePanelFlag(Snap, 250.f, 0, false), EFiaFlagState::Green);

    // Direct ResolvePanelFlag priority ladder verification:
    // Off > Checkered > DoubleYellow > Yellow > Blue > SurfaceSlippery > White > Green.
    FLiveCircuitSignalSnapshot P;
    P.bValid = true;
    P.TrackLengthM = 6000.f;
    P.FocusCarStationM = 400.f;
    P.GlobalFlag = EFiaFlagState::Green;
    P.bFinalLapActive = true;
    P.SlipperyPanelRemainS = 10.f;
    P.bFocusCarBlueFlag = true;
    P.ActiveHazardCount = 2;
    P.Hazards[0] = { 600.f, 350.f, 35.f, 0, EFiaFlagState::Yellow, 1 };
    P.Hazards[1] = { 620.f, 350.f, 35.f, 0, EFiaFlagState::DoubleYellow, 2 };

    // Start hold wins over everything including Checkered.
    P.GlobalFlag = EFiaFlagState::Checkered;
    P.bStartHoldActive = true;
    TestEqual(TEXT("Priority 1: StartHold Off beats Checkered"), ResolvePanelFlag(P, 500.f, 0, true), EFiaFlagState::Off);

    // Checkered beats DoubleYellow.
    P.bStartHoldActive = false;
    TestEqual(TEXT("Priority 2: Checkered beats DoubleYellow"), ResolvePanelFlag(P, 500.f, 0, true), EFiaFlagState::Checkered);

    // DoubleYellow beats Yellow/Blue/Slippery/White.
    P.GlobalFlag = EFiaFlagState::DoubleYellow;
    TestEqual(TEXT("Priority 3: DoubleYellow beats Yellow/Blue/Slippery/White"), ResolvePanelFlag(P, 500.f, 0, true), EFiaFlagState::DoubleYellow);

    // Remove DoubleYellow -> Yellow beats Blue/Slippery/White.
    P.ActiveHazardCount = 1;
    TestEqual(TEXT("Priority 4: Yellow beats Blue/Slippery/White"), ResolvePanelFlag(P, 500.f, 0, true), EFiaFlagState::Yellow);

    // Remove Yellow -> Blue (panel 100 m ahead of focus car at 400 m) beats Slippery/White.
    P.ActiveHazardCount = 0;
    TestEqual(TEXT("Priority 5: Blue beats Slippery/White"), ResolvePanelFlag(P, 500.f, 0, true), EFiaFlagState::Blue);

    // Clear Blue -> SurfaceSlippery beats White/Green.
    P.bFocusCarBlueFlag = false;
    TestEqual(TEXT("Priority 6: SurfaceSlippery beats White/Green"), ResolvePanelFlag(P, 500.f, 0, true), EFiaFlagState::SurfaceSlippery);

    // Clear Slippery -> White on start-straight panel during final lap beats Green.
    P.SlipperyPanelRemainS = 0.f;
    P.bTrackSoaked = false;
    TestEqual(TEXT("Priority 7: Final lap White on start-straight panel"), ResolvePanelFlag(P, 500.f, 0, true), EFiaFlagState::White);
    TestEqual(TEXT("Priority 8: Non-start-straight panel falls back to Green"), ResolvePanelFlag(P, 500.f, 0, false), EFiaFlagState::Green);

    return true;
}

// 2. Yellow flag 0.45 s debounce, 2.0 s release hysteresis, corner-braking rejection, same-sector escalation & green clear toast.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCircuitSignalsYellowDebounceTest,
    "UnrealTour.CircuitSignals.YellowFlagDebounceAndHysteresis",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCircuitSignalsYellowDebounceTest::RunTest(const FString&)
{
    using namespace TourCircuitSignals;

    // A. Single-car Qualifying never raises accident yellow flags.
    {
        FEvaluatorState State;
        FLiveCircuitSignalSnapshot Snap;
        FEvaluationInput In = MakeBaseInput();
        In.bMultiCarSession = false;
        In.bQualifyingMode = true;
        FCarSignalInput SoloCar = MakeHealthyCar(0, 1200.f, 0.f);
        SoloCar.bRecovering = true;
        In.Cars = &SoloCar;
        In.NumCars = 1;
        StepSignals(State, In, Snap, 1.0f);
        TestEqual(TEXT("Solo qualifying suppresses yellow hazards"), int32(Snap.ActiveHazardCount), 0);
        TestEqual(TEXT("Solo qualifying stays Green"), Snap.GlobalFlag, EFiaFlagState::Green);
    }

    // B. Launch suppression (< 220 m progress) & normal corner braking rejection.
    {
        FEvaluatorState State;
        FLiveCircuitSignalSnapshot Snap;
        FEvaluationInput In = MakeBaseInput();
        FCarSignalInput Cars[2] = { MakeHealthyCar(0, 100.f, 12.f), MakeHealthyCar(1, 150.f, 5.f) };
        Cars[0].TotalProgressM = 100.f;
        Cars[1].TotalProgressM = 150.f;
        In.Cars = Cars;
        In.NumCars = 2;
        StepSignals(State, In, Snap, 1.0f);
        TestEqual(TEXT("Launch pack < 220 m suppresses yellow"), int32(Snap.ActiveHazardCount), 0);

        // Normal heavy corner braking (Speed=10 m/s >= 8, RefAccel=-6 m/s^2 < -2) must not false-trigger.
        Cars[0] = MakeHealthyCar(0, 2000.f, 50.f);
        Cars[1] = MakeHealthyCar(1, 2200.f, 10.f);
        Cars[1].RefSpeedMps = 45.f;
        Cars[1].RefAccelMps2 = -6.0f;
        Cars[1].AbsCurvatureInvM = 0.012f;
        StepSignals(State, In, Snap, 1.0f);
        TestEqual(TEXT("Normal corner braking does not trigger yellow"), int32(Snap.ActiveHazardCount), 0);
    }

    // C. 0.45 s debounce & 2.0 s release hysteresis + 1.8 s GreenClear toast.
    {
        FEvaluatorState State;
        FLiveCircuitSignalSnapshot Snap;
        FEvaluationInput In = MakeBaseInput();
        In.FocusCarStationM = 2000.f;
        FCarSignalInput Cars[2] = { MakeHealthyCar(0, 2000.f, 55.f), MakeHealthyCar(1, 2200.f, 12.f) };
        Cars[1].RefSpeedMps = 55.f; // 12 < 0.35*55=19.25 and 12 < 18 -> Single Yellow
        In.Cars = Cars;
        In.NumCars = 2;

        // 0.30 s spike -> must NOT activate (< 0.45 s).
        StepSignals(State, In, Snap, 0.30f);
        TestEqual(TEXT("0.30 s slow spike rejected by 0.45 s debounce"), int32(Snap.ActiveHazardCount), 0);

        // Brief recovery resets dwell timer cleanly.
        Cars[1].SpeedMps = 55.f;
        StepSignals(State, In, Snap, 0.05f);
        Cars[1].SpeedMps = 12.f;
        StepSignals(State, In, Snap, 0.35f);
        TestEqual(TEXT("Reset dwell still inactive at 0.35 s"), int32(Snap.ActiveHazardCount), 0);

        // Crossing 0.45 s activates Yellow in Sector 2 (1-based S2).
        StepSignals(State, In, Snap, 0.15f);
        TestEqual(TEXT("Yellow activates after >= 0.45 s dwell"), int32(Snap.ActiveHazardCount), 1);
        TestEqual(TEXT("Hazard severity is Yellow"), Snap.Hazards[0].Severity, EFiaFlagState::Yellow);
        TestEqual(TEXT("Sector 2 flag is Yellow"), Snap.SectorFlags[1], EFiaFlagState::Yellow);
        TestEqual(TEXT("FocusCarFlag is Yellow"), Snap.FocusCarFlag, EFiaFlagState::Yellow);
        TestEqual(TEXT("FocusCarFlagSector is 2 (S2)"), int32(Snap.FocusCarFlagSector), 2);

        // Obstacle clears -> must hold for 2.0 s hysteresis before releasing!
        Cars[1].SpeedMps = 55.f;
        StepSignals(State, In, Snap, 1.80f);
        TestEqual(TEXT("Hazard held during 2.0 s release hysteresis (at 1.80 s)"), int32(Snap.ActiveHazardCount), 1);
        TestEqual(TEXT("FocusCarFlag stays Yellow at 1.80 s"), Snap.FocusCarFlag, EFiaFlagState::Yellow);

        // Cross 2.0 s -> releases and fires 1.8 s GREEN FLAG CLEAR toast.
        StepSignals(State, In, Snap, 0.25f);
        TestEqual(TEXT("Hazard releases after 2.0 s hysteresis"), int32(Snap.ActiveHazardCount), 0);
        TestEqual(TEXT("GlobalFlag returns to Green"), Snap.GlobalFlag, EFiaFlagState::Green);
        TestEqual(TEXT("FocusCarFlag shows Green clear toast"), Snap.FocusCarFlag, EFiaFlagState::Green);
        TestTrue(TEXT("GreenClearToastRemainS near 1.8 s"), Snap.GreenClearToastRemainS > 1.5f);

        // Toast expires after 1.8 s -> FocusCarFlag returns to Off.
        StepSignals(State, In, Snap, 1.90f);
        TestEqual(TEXT("GreenClearToast expires cleanly"), Snap.GreenClearToastRemainS, 0.f);
        TestEqual(TEXT("FocusCarFlag returns to Off after toast"), Snap.FocusCarFlag, EFiaFlagState::Off);
    }

    // D. Two single-yellow cars in same sector escalate to DoubleYellow; focus car self-excluded from own HUD yellow.
    {
        FEvaluatorState State;
        FLiveCircuitSignalSnapshot Snap;
        FEvaluationInput In = MakeBaseInput();
        In.FocusCarStationM = 2000.f;
        FCarSignalInput Cars[3] = {
            MakeHealthyCar(0, 2000.f, 55.f),
            MakeHealthyCar(1, 2150.f, 12.f),
            MakeHealthyCar(2, 2250.f, 12.f)
        };
        Cars[1].RefSpeedMps = 55.f;
        Cars[2].RefSpeedMps = 55.f;
        In.Cars = Cars;
        In.NumCars = 3;

        StepSignals(State, In, Snap, 0.50f);
        TestEqual(TEXT("Two hazards tracked"), int32(Snap.ActiveHazardCount), 2);
        TestEqual(TEXT("Same sector >=2 hazards escalates sector to DoubleYellow"),
            Snap.SectorFlags[1], EFiaFlagState::DoubleYellow);
        TestEqual(TEXT("FocusCarFlag escalates to DoubleYellow"), Snap.FocusCarFlag, EFiaFlagState::DoubleYellow);

        // Self-exclusion check: if only focus car (Car 0) is recovering, FocusCarFlag does not yellow itself,
        // while upstream trackside panels still warn approaching rivals.
        State.Reset();
        FCarSignalInput SelfCars[2] = { MakeHealthyCar(0, 2500.f, 0.f), MakeHealthyCar(1, 4500.f, 55.f) };
        SelfCars[0].bRecovering = true;
        In.FocusCarIndex = 0;
        In.FocusCarStationM = 2500.f;
        In.Cars = SelfCars;
        In.NumCars = 2;
        StepSignals(State, In, Snap, 0.50f);
        TestEqual(TEXT("Stopped focus car creates track hazard for rivals"), int32(Snap.ActiveHazardCount), 1);
        TestEqual(TEXT("FocusCar HUD excludes self hazard"), Snap.FocusCarFlag, EFiaFlagState::Off);
        TestEqual(TEXT("Upstream trackside panel still warns approaching traffic"),
            ResolvePanelFlag(Snap, 2300.f, 1, false), EFiaFlagState::DoubleYellow);
    }

    return true;
}

// 3. Upstream 350 m / Downstream 35 m spatial zoning & start/finish wrap-around.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCircuitSignalsSpatialZoningTest,
    "UnrealTour.CircuitSignals.UpstreamDownstreamPanelZoning",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCircuitSignalsSpatialZoningTest::RunTest(const FString&)
{
    using namespace TourCircuitSignals;

    FLiveCircuitSignalSnapshot Snap;
    Snap.bValid = true;
    Snap.TrackLengthM = 6000.f;
    Snap.GlobalFlag = EFiaFlagState::DoubleYellow;
    Snap.SectorFlags[0] = EFiaFlagState::Green;
    Snap.SectorFlags[1] = EFiaFlagState::DoubleYellow;
    Snap.SectorFlags[2] = EFiaFlagState::Green;
    Snap.ActiveHazardCount = 1;
    Snap.Hazards[0] = { 2000.f, 350.f, 35.f, 1, EFiaFlagState::DoubleYellow, 1 };

    // Upstream 340 m (station 1660 m in S1, across sector boundary) -> DoubleYellow!
    TestEqual(TEXT("340 m upstream across S1/S2 boundary gets DoubleYellow"),
        ResolvePanelFlag(Snap, 1660.f, 0, false), EFiaFlagState::DoubleYellow);

    // Upstream 360 m (station 1640 m in S1, outside 350 m and different sector) -> Green!
    TestEqual(TEXT("360 m upstream in previous sector stays Green"),
        ResolvePanelFlag(Snap, 1640.f, 0, false), EFiaFlagState::Green);

    // Same sector upstream beyond 350 m (e.g., hazard at 2400 m in S2, panel at 1900 m in S2 -> +500 m upstream) -> Yellow warning.
    Snap.Hazards[0].StationM = 2400.f;
    TestEqual(TEXT("Same-sector upstream beyond 350 m shows single Yellow warning"),
        ResolvePanelFlag(Snap, 1900.f, 1, false), EFiaFlagState::Yellow);
    TestEqual(TEXT("Inside 350 m upstream shows DoubleYellow"),
        ResolvePanelFlag(Snap, 2100.f, 1, false), EFiaFlagState::DoubleYellow);

    // Downstream <= 35 m (2430 m, +30 m past hazard) -> stays DoubleYellow.
    TestEqual(TEXT("30 m downstream stays in incident buffer"),
        ResolvePanelFlag(Snap, 2430.f, 1, false), EFiaFlagState::DoubleYellow);

    // Downstream > 35 m (2440 m, +40 m past hazard, STILL in S2) -> immediately recovers to Green!
    TestEqual(TEXT("40 m downstream immediately recovers to Green"),
        ResolvePanelFlag(Snap, 2440.f, 1, false), EFiaFlagState::Green);

    // Wrap-around across Start/Finish line: hazard at 100 m (S1) warns panel at 5800 m (S3, 300 m upstream)
    // and clears panel at 140 m (S1, 40 m downstream).
    Snap.Hazards[0] = { 100.f, 350.f, 35.f, 0, EFiaFlagState::Yellow, 2 };
    TestEqual(TEXT("Wrap-around 300 m upstream (5800 m -> 100 m) gets Yellow"),
        ResolvePanelFlag(Snap, 5800.f, 2, false), EFiaFlagState::Yellow);
    TestEqual(TEXT("Wrap-around 400 m upstream (5700 m -> 100 m) stays Green"),
        ResolvePanelFlag(Snap, 5700.f, 2, false), EFiaFlagState::Green);
    TestEqual(TEXT("Wrap-around 40 m downstream (140 m) recovers to Green"),
        ResolvePanelFlag(Snap, 140.f, 0, false), EFiaFlagState::Green);

    return true;
}

// 4. Dry->Wet slippery surface flag, Blue flag, Final Lap White flag & Checkered finish flag.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCircuitSignalsSlipperyBlueCheckeredTest,
    "UnrealTour.CircuitSignals.SlipperyBlueCheckeredAndWhite",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCircuitSignalsSlipperyBlueCheckeredTest::RunTest(const FString&)
{
    using namespace TourCircuitSignals;

    // A. Dry -> Wet transition triggers 3.0 s HUD toast & 15.0 s 3D panel slippery flag.
    {
        FEvaluatorState State;
        FLiveCircuitSignalSnapshot Snap;
        FEvaluationInput In = MakeBaseInput();
        In.TrackWetness01 = 0.0f;
        In.WaterDepthMm = 0.0f;
        UpdateLiveSignals(State, In, Snap);
        TestEqual(TEXT("Dry start has 0 slippery toast"), Snap.SlipperyToastRemainS, 0.f);
        TestEqual(TEXT("Dry start panel is Green"), ResolvePanelFlag(Snap, 1000.f, 0, false), EFiaFlagState::Green);

        // Transition to Damp/Wet.
        In.TrackWetness01 = 0.45f;
        In.WaterDepthMm = 0.50f;
        UpdateLiveSignals(State, In, Snap);
        TestTrue(TEXT("Dry->Wet triggers 3.0 s HUD toast"), FMath::IsNearlyEqual(Snap.SlipperyToastRemainS, 3.0f, 0.05f));
        TestTrue(TEXT("Dry->Wet triggers 15.0 s panel timer"), FMath::IsNearlyEqual(Snap.SlipperyPanelRemainS, 15.0f, 0.05f));
        TestEqual(TEXT("FocusCarFlag is SurfaceSlippery"), Snap.FocusCarFlag, EFiaFlagState::SurfaceSlippery);
        TestEqual(TEXT("Panel resolves to SurfaceSlippery"), ResolvePanelFlag(Snap, 1000.f, 0, false), EFiaFlagState::SurfaceSlippery);

        // After 3.2 s: HUD toast expires, 3D panels remain slippery until 15 s.
        StepSignals(State, In, Snap, 3.2f);
        TestEqual(TEXT("HUD slippery toast expires after 3.0 s"), Snap.SlipperyToastRemainS, 0.f);
        TestEqual(TEXT("FocusCarFlag returns Off after toast"), Snap.FocusCarFlag, EFiaFlagState::Off);
        TestTrue(TEXT("3D panel slippery remains active before 15 s"), Snap.SlipperyPanelRemainS > 10.f);
        TestEqual(TEXT("Panel stays SurfaceSlippery at 3.2 s"), ResolvePanelFlag(Snap, 1000.f, 0, false), EFiaFlagState::SurfaceSlippery);

        // After another 12.2 s (total 15.4 s) in non-soaked Wet: 3D panels return to Green.
        StepSignals(State, In, Snap, 12.2f);
        TestEqual(TEXT("3D panel slippery expires after 15.0 s when not Soaked"), Snap.SlipperyPanelRemainS, 0.f);
        TestEqual(TEXT("Panel returns to Green after 15 s"), ResolvePanelFlag(Snap, 1000.f, 0, false), EFiaFlagState::Green);

        // Soaked track (WaterDepth >= 2.0 mm): 3D panels stay SurfaceSlippery without permanently hijacking HUD toast.
        In.TrackWetness01 = 0.92f;
        In.WaterDepthMm = 2.60f;
        UpdateLiveSignals(State, In, Snap);
        TestTrue(TEXT("Soaked track flagged"), Snap.bTrackSoaked);
        TestEqual(TEXT("Soaked panels show SurfaceSlippery"), ResolvePanelFlag(Snap, 1000.f, 0, false), EFiaFlagState::SurfaceSlippery);
        TestEqual(TEXT("Soaked without dry->wet transition does not hijack HUD toast"), Snap.SlipperyToastRemainS, 0.f);
    }

    // B. Blue flag (lapped car approached from behind + qualifying out-lap yield).
    {
        FEvaluatorState State;
        FLiveCircuitSignalSnapshot Snap;
        FEvaluationInput In = MakeBaseInput();
        In.FocusCarIndex = 0;
        In.FocusCarStationM = 1500.f;

        FCarSignalInput Cars[2] = {
            MakeHealthyCar(0, 1500.f, 50.f),
            MakeHealthyCar(1, 1470.f, 60.f) // 30 m behind focus car
        };
        Cars[0].LapsBehind = 1;
        Cars[1].LapsBehind = 0;
        Cars[0].TotalProgressM = 1500.f;
        Cars[1].TotalProgressM = 7470.f;
        In.Cars = Cars;
        In.NumCars = 2;

        UpdateLiveSignals(State, In, Snap);
        TestTrue(TEXT("Lapped focus car receives Blue flag at 30 m gap"), Snap.bFocusCarBlueFlag);
        TestEqual(TEXT("FocusCarFlag is Blue"), Snap.FocusCarFlag, EFiaFlagState::Blue);
        TestEqual(TEXT("Panel 180 m ahead of focus car resolves Blue"),
            ResolvePanelFlag(Snap, 1680.f, 0, false), EFiaFlagState::Blue);
        TestEqual(TEXT("Panel 300 m ahead (> 250 m) stays Green"),
            ResolvePanelFlag(Snap, 1800.f, 1, false), EFiaFlagState::Green);

        // Once leader passes >= 8 m ahead (bumper gap > 8 m, Ds = +16 m -> gap ~11.4 m), Blue clears.
        Cars[1].StationM = 1516.f;
        UpdateLiveSignals(State, In, Snap);
        TestFalse(TEXT("Blue flag clears once leader is > 8 m ahead"), Snap.bFocusCarBlueFlag);

        // Qualifying out-lap vs flying-lap car 50 m behind (< 60 m Quali threshold) activates Blue flag.
        In.bQualifyingMode = true;
        Cars[0].LapsBehind = 0;
        Cars[0].bOnTimedFlyingLap = false;
        Cars[1].bOnTimedFlyingLap = true;
        Cars[1].StationM = 1450.f; // 50 m behind
        UpdateLiveSignals(State, In, Snap);
        TestTrue(TEXT("Qualifying out-lap triggers Blue flag within 60 m"), Snap.bFocusCarBlueFlag);
    }

    // C. Final Lap White flag & Checkered finish override.
    {
        FEvaluatorState State;
        FLiveCircuitSignalSnapshot Snap;
        FEvaluationInput In = MakeBaseInput();
        In.bFinalLapActive = true;
        UpdateLiveSignals(State, In, Snap);
        TestEqual(TEXT("Final lap start-straight panel shows White"),
            ResolvePanelFlag(Snap, 100.f, 0, true), EFiaFlagState::White);
        TestEqual(TEXT("Final lap mid-track panel shows Green"),
            ResolvePanelFlag(Snap, 2500.f, 1, false), EFiaFlagState::Green);

        In.bCheckeredActive = true;
        UpdateLiveSignals(State, In, Snap);
        TestEqual(TEXT("Checkered GlobalFlag"), Snap.GlobalFlag, EFiaFlagState::Checkered);
        TestEqual(TEXT("Checkered FocusCarFlag"), Snap.FocusCarFlag, EFiaFlagState::Checkered);
        TestEqual(TEXT("Checkered overrides start-straight panel"),
            ResolvePanelFlag(Snap, 100.f, 0, true), EFiaFlagState::Checkered);
        TestEqual(TEXT("Checkered overrides mid-track panel"),
            ResolvePanelFlag(Snap, 2500.f, 1, false), EFiaFlagState::Checkered);
    }

    return true;
}

// 5. Wind yaw / 4-tier droop mapping, 2 Hz blink cadence & RenderStability freeze protection.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCircuitSignalsWindAndFreezeTest,
    "UnrealTour.CircuitSignals.WindMappingAndRenderStabilityFreeze",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCircuitSignalsWindAndFreezeTest::RunTest(const FString&)
{
    using namespace TourCircuitSignals;

    // 4-tier wind classification & discrete droop angles.
    TestEqual(TEXT("0.0 m/s is Calm"), ClassifyWindTier(0.0f), EWindSpeedTier::Calm);
    TestEqual(TEXT("1.99 m/s is Calm"), ClassifyWindTier(1.99f), EWindSpeedTier::Calm);
    TestEqual(TEXT("2.0 m/s is Moderate"), ClassifyWindTier(2.0f), EWindSpeedTier::Moderate);
    TestEqual(TEXT("4.99 m/s is Moderate"), ClassifyWindTier(4.99f), EWindSpeedTier::Moderate);
    TestEqual(TEXT("5.0 m/s is Strong"), ClassifyWindTier(5.0f), EWindSpeedTier::Strong);
    TestEqual(TEXT("8.99 m/s is Strong"), ClassifyWindTier(8.99f), EWindSpeedTier::Strong);
    TestEqual(TEXT("9.0 m/s is Gale"), ClassifyWindTier(9.0f), EWindSpeedTier::Gale);
    TestEqual(TEXT("16.0 m/s is Gale"), ClassifyWindTier(16.0f), EWindSpeedTier::Gale);

    TestEqual(TEXT("Calm droop -32 deg"), GetWindsockDroopPitchDeg(EWindSpeedTier::Calm), -32.f);
    TestEqual(TEXT("Moderate droop -18 deg"), GetWindsockDroopPitchDeg(EWindSpeedTier::Moderate), -18.f);
    TestEqual(TEXT("Strong droop -6 deg"), GetWindsockDroopPitchDeg(EWindSpeedTier::Strong), -6.f);
    TestEqual(TEXT("Gale droop 0 deg"), GetWindsockDroopPitchDeg(EWindSpeedTier::Gale), 0.f);

    // Wind yaw atan2(Y, X) mapping & NaN sanitization.
    TestTrue(TEXT("+X wind yaw is 0 deg"), FMath::IsNearlyEqual(ComputeWindYawDeg(FVector2f(4.f, 0.f)), 0.f, 0.01f));
    TestTrue(TEXT("+Y wind yaw is +90 deg"), FMath::IsNearlyEqual(ComputeWindYawDeg(FVector2f(0.f, 4.f)), 90.f, 0.01f));
    TestTrue(TEXT("-Y wind yaw is -90 deg"), FMath::IsNearlyEqual(ComputeWindYawDeg(FVector2f(0.f, -4.f)), -90.f, 0.01f));
    TestTrue(TEXT("NaN wind sanitized to 0 deg"),
        FMath::IsNearlyEqual(ComputeWindYawDeg(FVector2f(std::numeric_limits<float>::quiet_NaN(), 3.f)), 90.f, 0.01f));

    // CLI RenderStability freeze detection.
    TestTrue(TEXT("-TourStability enables freeze"), ShouldFreezeForCommandLine(TEXT("-TourTrack=Spa -TourStability")));
    TestTrue(TEXT("-TourSequence enables freeze"), ShouldFreezeForCommandLine(TEXT("-TourSequence -TourPhoto")));
    TestFalse(TEXT("Normal CLI does not freeze"), ShouldFreezeForCommandLine(TEXT("-TourTrack=Silverstone -TourRaceMode=race")));

    // Live 2 Hz blink pulse alternates 1.0 / 0.25 when unfrozen.
    FEvaluatorState State;
    FLiveCircuitSignalSnapshot Snap;
    FEvaluationInput In = MakeBaseInput();
    In.WindWorldMps = FVector2f(3.0f, 4.0f); // 5.0 m/s -> Strong, ~53.13 deg
    In.WindSpeedMps = 5.0f;
    In.WindGustAlpha = 0.4f;
    In.Dt = 0.05f;

    UpdateLiveSignals(State, In, Snap);
    TestEqual(TEXT("Unfrozen initial blink high"), Snap.BlinkPhase01, FConfig::BlinkHighValue);
    TestEqual(TEXT("Live wind tier Strong"), Snap.WindTier, EWindSpeedTier::Strong);
    TestTrue(TEXT("Live wind speed 5.0 m/s"), FMath::IsNearlyEqual(Snap.WindSpeedMps, 5.0f, 0.01f));

    StepSignals(State, In, Snap, 0.25f); // BlinkClock = 0.30 s -> low half of 0.50 s period
    TestEqual(TEXT("Unfrozen 2 Hz blink drops to 0.25"), Snap.BlinkPhase01, FConfig::BlinkLowValue);

    // Engage RenderStability freeze: BlinkPhase locks 1.0 and wind stays frozen despite input changes!
    In.bRenderStabilityFreeze = true;
    const FVector2f ExpectedFrozenVec = Snap.WindWorldMps;
    const float ExpectedFrozenYaw = Snap.WindYawDeg;
    const EWindSpeedTier ExpectedFrozenTier = Snap.WindTier;

    In.WindWorldMps = FVector2f(-12.0f, 0.0f); // Gale blowing -X
    In.WindSpeedMps = 12.0f;
    In.WindGustAlpha = 0.95f;
    for (int32 Step = 0; Step < 20; ++Step)
    {
        UpdateLiveSignals(State, In, Snap);
        TestTrue(TEXT("Frozen snapshot marks bRenderStabilityFreeze"), Snap.bRenderStabilityFreeze);
        TestEqual(TEXT("Frozen BlinkPhase locked 1.0"), Snap.BlinkPhase01, 1.0f);
        TestTrue(TEXT("Frozen wind vector unchanged"), Snap.WindWorldMps.Equals(ExpectedFrozenVec, 1.e-4f));
        TestTrue(TEXT("Frozen wind yaw unchanged"), FMath::IsNearlyEqual(Snap.WindYawDeg, ExpectedFrozenYaw, 1.e-3f));
        TestEqual(TEXT("Frozen wind tier unchanged"), Snap.WindTier, ExpectedFrozenTier);
    }

    return true;
}

// 6. ATourTrack::SyncLiveCircuitSignals minimal shell & Wave 0 TourDisplay contract check.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCircuitSignalsTrackAndDisplayContractTest,
    "UnrealTour.CircuitSignals.TrackSyncShellAndDisplayContract",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCircuitSignalsTrackAndDisplayContractTest::RunTest(const FString&)
{
    using namespace TourCircuitSignals;

    // Verify TourDisplay.h Wave 0 extensions preserve existing 11-arg EvaluateActiveAlert behavior & defaults.
    {
        const FTourHudAlert DefaultAlert;
        TestEqual(TEXT("Default FTourHudAlert FiaFlagIcon is Off"), DefaultAlert.FiaFlagIcon, EFiaFlagState::Off);
        TestEqual(TEXT("Default FTourHudAlert BlinkPhase01 is 1.0"), DefaultAlert.BlinkPhase01, 1.0f);
        TestEqual(TEXT("ETourHudAlertKind YellowFlag enum value"), uint8(ETourHudAlertKind::YellowFlag), uint8(11));
        TestEqual(TEXT("ETourHudAlertKind DoubleYellowFlag enum value"), uint8(ETourHudAlertKind::DoubleYellowFlag), uint8(12));
        TestEqual(TEXT("ETourHudAlertKind BlueFlag enum value"), uint8(ETourHudAlertKind::BlueFlag), uint8(13));
        TestEqual(TEXT("ETourHudAlertKind SlipperySurface enum value"), uint8(ETourHudAlertKind::SlipperySurface), uint8(14));
        TestEqual(TEXT("ETourHudAlertKind GreenFlagClear enum value"), uint8(ETourHudAlertKind::GreenFlagClear), uint8(15));

        const FTourHudAlert Legacy = TourHudLayout::EvaluateActiveAlert(
            true, true, false, 1.0, false, false, false, false);
        TestEqual(TEXT("Legacy 8-arg EvaluateActiveAlert still resolves unambiguously"),
            Legacy.Kind, ETourHudAlertKind::WrongWay);
    }

    // Verify ATourTrack::SyncLiveCircuitSignals caches snapshot & forwards gantry lights with dirty check.
    UWorld::InitializationValues IVS;
    IVS.InitializeScenes(true)
       .AllowAudioPlayback(false)
       .RequiresHitProxies(false)
       .CreatePhysicsScene(true)
       .CreateNavigation(false)
       .CreateAISystem(false)
       .ShouldSimulatePhysics(false)
       .EnableTraceCollision(false);

    UWorld* World = UWorld::CreateWorld(EWorldType::Game, false, TEXT("CircuitSignalsTrackShellWorld"),
                                        nullptr, false, ERHIFeatureLevel::Num, &IVS);
    if (!TestNotNull(TEXT("Test world created"), World))
    {
        return false;
    }

    FWorldContext& Context = GEngine->CreateNewWorldContext(EWorldType::Game);
    Context.SetCurrentWorld(World);
    FURL URL;
    World->InitializeActorsForPlay(URL);
    World->BeginPlay();

    ATourTrack* Track = World->SpawnActorDeferred<ATourTrack>(ATourTrack::StaticClass(), FTransform::Identity);
    if (Track)
    {
        Track->SetTrackId(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        Track->SetDeferGeometryBuild(true); // Fast shell check without heavy full-venue mesh build
        Track->FinishSpawning(FTransform::Identity);
    }

    if (TestNotNull(TEXT("Track spawned"), Track))
    {
        FLiveCircuitSignalSnapshot Snap;
        Snap.bValid = true;
        Snap.bStartHoldActive = true;
        Snap.LitRedPods = 4;
        Snap.bGantryGreenLit = false;
        Snap.GlobalFlag = EFiaFlagState::Off;
        Snap.WindSpeedMps = 6.2f;
        Snap.WindTier = EWindSpeedTier::Strong;

        Track->SyncLiveCircuitSignals(Snap);
        TestEqual(TEXT("Sync count incremented to 1"), Track->GetLiveCircuitSignalSyncCount(), 1);
        TestEqual(TEXT("Cached snapshot LitRedPods == 4"), int32(Track->GetLastLiveCircuitSignals().LitRedPods), 4);
        TestEqual(TEXT("Cached snapshot WindTier == Strong"), Track->GetLastLiveCircuitSignals().WindTier, EWindSpeedTier::Strong);
        TestEqual(TEXT("Track gantry state synced to 4 red pods"), Track->GetStartLightsState().LitRedPods, 4);
        TestFalse(TEXT("Track gantry green false"), Track->GetStartLightsState().bGreenLit);

        const int32 UpdateCountAfterFirst = Track->GetStartLightUpdateCount();
        Track->SyncLiveCircuitSignals(Snap);
        TestEqual(TEXT("Sync count incremented to 2"), Track->GetLiveCircuitSignalSyncCount(), 2);
        TestEqual(TEXT("Steady-state sync performs 0 redundant gantry MID updates"),
            Track->GetStartLightUpdateCount(), UpdateCountAfterFirst);

        // Transition to lights-out green.
        Snap.bStartHoldActive = false;
        Snap.LitRedPods = 0;
        Snap.bGantryGreenLit = true;
        Snap.GlobalFlag = EFiaFlagState::Green;
        Track->SyncLiveCircuitSignals(Snap);
        TestEqual(TEXT("Track gantry cleared red pods"), Track->GetStartLightsState().LitRedPods, 0);
        TestTrue(TEXT("Track gantry green lit"), Track->GetStartLightsState().bGreenLit);
    }

    GEngine->DestroyWorldContext(World);
    World->DestroyWorld(false);
    return true;
}
#endif
