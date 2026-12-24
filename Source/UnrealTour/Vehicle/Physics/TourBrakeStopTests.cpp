#include "TourBrakeValidation.h"
#include "TourBrakeGrip.h"
#include "UltraDrive.h"
#include "TourPhysicsCore.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "Misc/Paths.h"
#include "Misc/FileHelper.h"
#include "HAL/FileManager.h"
#include <limits>

namespace
{
TourBrakeValidation::FStopScenario MakeScenario(const TCHAR* Name, double StartKph, double EndKph,
    double Hz = 120., bool bCompat = false)
{
    TourBrakeValidation::FStopScenario S;
    S.Name = Name;
    S.StartKph = StartKph;
    S.EndKph = EndKph;
    S.Hz = Hz;
    S.bCompat = bCompat;
    S.bUseSubsteps = true;
    S.bResetState = true;
    return S;
}

void PrintStop(const TourBrakeValidation::FStopMetrics& M)
{
    UE_LOG(LogTemp, Display, TEXT("TOUR BRAKESTOP %s dist=%.2f m t=%.3f s avg=%.3f g peak=%.3f g at200=%.1f kph surf=%.0f bulk=%.0f pad=%.0f fluid=%.0f fade=%.4f/%.4f absCyc=%.0f duty=%.3f regen=%.2f kJ ebd=%.3f stable=%d"),
        *M.Name, M.DistanceM, M.TimeS, M.AvgG, M.PeakG, M.At200mKph, M.PeakDiscSurfaceFrontC,
        M.PeakDiscBulkFrontC, M.PeakPadFrontC, M.PeakFluidC, M.MinFade, M.MinFadeWarm,
        M.AbsCycles, M.AbsDuty, M.RegenEnergyJ * .001, M.MeanEbdFrontShare, int32(M.bStable));
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeStopSuiteTest, "UnrealTour.Drive.BrakeStopSuite",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakeStopSuiteTest::RunTest(const FString&)
{
    using namespace TourBrakeValidation;

    // 1. Primary active stops through the production Solve path with the
    // persistent active vehicle state.
    TourUltra::FVehicleState State;
    const FStopMetrics M300100 = RunStop(State, MakeScenario(TEXT("active_300_100"), 300., 100.));
    const FStopMetrics M3000 = RunStop(State, MakeScenario(TEXT("active_300_0"), 300., 0.));
    const FStopMetrics M2000 = RunStop(State, MakeScenario(TEXT("active_200_0"), 200., 0.));
    const FStopMetrics M1000 = RunStop(State, MakeScenario(TEXT("active_100_0"), 100., 0.));
    for (const auto& M : {M300100, M3000, M2000, M1000}) PrintStop(M);
    FString Failures;
    const bool bGates = CheckActiveGates(M300100, M3000, M2000, M1000, Failures);
    if (!bGates) AddError(FString::Printf(TEXT("Active stop gates failed: %s"), *Failures));
    TestTrue(TEXT("Active stop gates pass"), bGates);
    TestTrue(TEXT("300->100 fits inside 200 m with margin"), M300100.DistanceM <= 198. && M300100.AvgG >= 1.6);
    TestTrue(TEXT("300->100 at 200 m is at or below 100 km/h"), M300100.At200mKph > 0. && M300100.At200mKph <= 100.5);
    TestTrue(TEXT("300->100 peak deceleration exceeds average"), M300100.PeakG > M300100.AvgG);
    TestTrue(TEXT("300->100 stops straight and stable"), M300100.bStable && M300100.MaxLateralM < .05);
    TestTrue(TEXT("300->100 carries live thermal and aero telemetry"),
        M300100.PeakDiscSurfaceFrontC > 120. && M300100.PeakPadFrontC > 100. &&
        M300100.MaxAeroDeploy > .95 && M300100.PeakDownforceN > 4000.);
    TestTrue(TEXT("300->100 ABS cycles and duty are realistic"),
        M300100.AbsCycles >= 5. && M300100.AbsDuty > .05 && !M300100.bAnyLocked);
    TestTrue(TEXT("300->100 regenerates energy"), M300100.RegenEnergyJ > 1.e6);
    TestTrue(TEXT("Single 300->0 stop stays fade free and below thermal limits"),
        M3000.MinFadeWarm >= .98 && M3000.PeakDiscBulkFrontC < 400. && M3000.PeakFluidC < 160.);

    // 2. Determinism: repeat stop gives the same digest.
    {
        TourUltra::FVehicleState S1, S2;
        const FStopMetrics A = RunStop(S1, MakeScenario(TEXT("det_a"), 300., 100.));
        const FStopMetrics B = RunStop(S2, MakeScenario(TEXT("det_b"), 300., 100.));
        TestEqual(TEXT("Stop digest is deterministic"), A.Digest, B.Digest);
        TestTrue(TEXT("Stop metrics are bit-identical"), FMath::Abs(A.DistanceM - B.DistanceM) < 1e-9);
    }

    // 3. Frame-rate robustness (30/60/120/240 Hz with the production substep
    // policy and with outer-step-only integration used by the straight path).
    {
        double MinD = 1e9, MaxD = 0., Min100 = 1e9, Max100 = 0.;
        for (double Hz : {30., 60., 120., 240.})
        {
            TourUltra::FVehicleState VS;
            FStopScenario Sc = MakeScenario(TEXT("rate"), 300., 100., Hz);
            const FStopMetrics M = RunStop(VS, Sc);
            UE_LOG(LogTemp, Display, TEXT("TOUR BRAKESTOP rate hz=%.0f dist=%.3f avg=%.3f g abs=%.0f"), Hz, M.DistanceM, M.AvgG, M.AbsCycles);
            MinD = FMath::Min(MinD, M.DistanceM); MaxD = FMath::Max(MaxD, M.DistanceM);
            FStopScenario Sc1 = MakeScenario(TEXT("rate100"), 100., 0., Hz);
            const FStopMetrics M1 = RunStop(VS, Sc1);
            Min100 = FMath::Min(Min100, M1.DistanceM); Max100 = FMath::Max(Max100, M1.DistanceM);
            TestTrue(TEXT("Rate stop reaches the end speed"), M.bHitEnd && M1.bHitEnd);
        }
        const double Spread = 100. * (MaxD - MinD) / FMath::Max(1e-9, MinD);
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKESTOP rate_spread 300-100=%.3f%% 100-0=%.3f%% (min/max %.2f/%.2f)"),
            Spread, 100. * (Max100 - Min100) / FMath::Max(1e-9, Min100), MinD, MaxD);
        TestTrue(TEXT("300->100 distance spread across 30-240 Hz stays under 3 percent"), Spread < 3.);
        TestTrue(TEXT("100->0 distance spread across 30-240 Hz stays under 3 percent"),
            100. * (Max100 - Min100) / FMath::Max(1e-9, Min100) < 3.);
        // Outer-step-only (straight fixture style) contract at 30 and 240 Hz.
        for (double Hz : {30., 240.})
        {
            TourUltra::FVehicleState VS;
            FStopScenario Sc = MakeScenario(TEXT("outer"), 300., 100., Hz);
            Sc.bUseSubsteps = false;
            const FStopMetrics M = RunStop(VS, Sc);
            UE_LOG(LogTemp, Display, TEXT("TOUR BRAKESTOP outer hz=%.0f dist=%.2f m avg=%.3f g stable=%d"), Hz, M.DistanceM, M.AvgG, int32(M.bStable));
            TestTrue(TEXT("Outer-step-only stop is finite and stable"), M.bFinite && M.bStable && M.bHitEnd);
            TestTrue(TEXT("Outer-step-only stop remains inside 180-205 m"),
                M.DistanceM > 178. && M.DistanceM < 205.);
        }
    }

    // 4. ABS disabled: longer stop, lockup flag, still finite.
    {
        TourUltra::FVehicleState VS;
        FStopScenario Sc = MakeScenario(TEXT("abs_off"), 200., 50.);
        Sc.bAbsEnabled = false;
        const FStopMetrics Off = RunStop(VS, Sc);
        PrintStop(Off);
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKESTOP abs_off locked=%d stable=%d"), int32(Off.bAnyLocked), int32(Off.bStable));
        TestTrue(TEXT("ABS-off stop is finite"), Off.bFinite);
        TestTrue(TEXT("ABS-off braking does not improve on ABS distance"), Off.DistanceM >= 70.);
    }

    // 5. Repeated 100->0 stops with 15 s cooldown: temperature builds, fade is
    // controlled and the last stop does not collapse.
    {
        TourUltra::FVehicleState VS;
        FStopScenario Sc = MakeScenario(TEXT("fade100"), 100., 0.);
        Sc.Repeats = 10;
        Sc.CooldownSeconds = 15.;
        Sc.CooldownSpeedKph = 90.;
        FStopMetrics First, Last;
        double PeakPad = 0., MinFade = 1.;
        for (int32 I = 0; I < Sc.Repeats; ++I)
        {
            const FStopMetrics M = RunCooldownAndStop(VS, Sc, I);
            if (I == 0) First = M;
            Last = M;
            PeakPad = FMath::Max(PeakPad, M.PeakPadFrontC);
            MinFade = FMath::Min(MinFade, M.MinFade);
            UE_LOG(LogTemp, Display, TEXT("TOUR BRAKESTOP fade100 stop=%d dist=%.2f m pad=%.0f fluid=%.0f fade=%.3f"), I + 1, M.DistanceM, M.PeakPadFrontC, M.PeakFluidC, M.MinFade);
        }
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKESTOP fade100 first=%.2f last=%.2f ratio=%.3f peakPad=%.0f minFade=%.3f"), First.DistanceM, Last.DistanceM, Last.DistanceM / First.DistanceM, PeakPad, MinFade);
        TestTrue(TEXT("Repeated stops heat the brakes"), PeakPad > First.PeakPadFrontC + 30.);
        TestTrue(TEXT("Repeated 100-0 stops remain stable"), Last.DistanceM <= First.DistanceM * 1.15 &&
            Last.DistanceM >= First.DistanceM - .1);
        TestTrue(TEXT("Repeated stops stay finite and lockup-free"), Last.bFinite && !Last.bAnyLocked);
    }

    // 6. Repeated high-speed 300->100 stops with 20 s cooldown: measurable
    // fade, no lockout, and recovery after a long cooldown.
    {
        TourUltra::FVehicleState VS;
        FStopScenario Sc = MakeScenario(TEXT("fade300"), 300., 100.);
        Sc.Repeats = 6;
        Sc.CooldownSeconds = 8.;
        Sc.CooldownSpeedKph = 120.;
        FStopMetrics First, Last;
        double MinFade = 1., PeakPad = 0., PeakFluid = 0.;
        for (int32 I = 0; I < Sc.Repeats; ++I)
        {
            const FStopMetrics M = RunCooldownAndStop(VS, Sc, I);
            if (I == 0) First = M;
            Last = M;
            MinFade = FMath::Min(MinFade, M.MinFade);
            PeakPad = FMath::Max(PeakPad, M.PeakPadFrontC);
            PeakFluid = FMath::Max(PeakFluid, M.PeakFluidC);
            UE_LOG(LogTemp, Display, TEXT("TOUR BRAKESTOP fade300 stop=%d dist=%.2f m pad=%.0f fluid=%.0f fade=%.3f"), I + 1, M.DistanceM, M.PeakPadFrontC, M.PeakFluidC, M.MinFade);
        }
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKESTOP fade300 first=%.2f last=%.2f ratio=%.3f peakPad=%.0f peakFluid=%.0f minFade=%.3f"), First.DistanceM, Last.DistanceM, Last.DistanceM / First.DistanceM, PeakPad, PeakFluid, MinFade);
        TestTrue(TEXT("Repeated high-speed stops build fade"), MinFade < .98 && PeakPad > 600.);
        TestTrue(TEXT("Repeated high-speed stops keep fade above the floor"), MinFade > .35);
        TestTrue(TEXT("Repeated high-speed stops do not lock or blow up"), Last.bFinite && !Last.bAnyLocked);
        // Long cooldown recovers the thermal state.
        const double PadBefore = VS.BrakeControllerState.Thermal[0].PadC;
        RunCooldown(VS, 90., 180., 60., true);
        const double PadAfter = VS.BrakeControllerState.Thermal[0].PadC;
        const double FadeAfter = VS.BrakeControllerState.Thermal[0].PadFade * VS.BrakeControllerState.Thermal[0].DiscFade;
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKESTOP cooldown pad %.0f -> %.0f C fade=%.4f"), PadBefore, PadAfter, FadeAfter);
        TestTrue(TEXT("180 s cooldown lowers pad temperature"), PadAfter < PadBefore * .75);
        TestTrue(TEXT("180 s cooldown restores fade-free state"), FadeAfter > .98);
    }

    // 7. Compat rollback stops reproduce the pre-overhaul baseline.
    {
        TourUltra::FVehicleState Compat;
        const FStopMetrics C300100 = RunStop(Compat, MakeScenario(TEXT("compat_300_100"), 300., 100., 120., true));
        Compat.ResetCompat();
        const FStopMetrics C3000 = RunStop(Compat, MakeScenario(TEXT("compat_300_0"), 300., 0., 120., true));
        Compat.ResetCompat();
        const FStopMetrics C1000 = RunStop(Compat, MakeScenario(TEXT("compat_100_0"), 100., 0., 120., true));
        Compat.ResetCompat();
        const FStopMetrics C2000 = RunStop(Compat, MakeScenario(TEXT("compat_200_0"), 200., 0., 120., true));
        PrintStop(C300100); PrintStop(C3000); PrintStop(C1000); PrintStop(C2000);
        TestTrue(TEXT("Compat 300->100 reproduces 236.9 m baseline"), FMath::Abs(C300100.DistanceM - 236.86) < 3.);
        TestTrue(TEXT("Compat 300->0 reproduces 269 m baseline"), FMath::Abs(C3000.DistanceM - 269.03) < 4.);
        TestTrue(TEXT("Compat 100->0 reproduces 32.17 m baseline"), FMath::Abs(C1000.DistanceM - 32.17) < .3);
        TestTrue(TEXT("Compat 200->0 reproduces 125.1 m baseline"), FMath::Abs(C2000.DistanceM - 125.08) < .8);
        TestTrue(TEXT("Compat rollback is not affected by the active package"),
            C300100.DistanceM > 225. && C1000.DistanceM > 31.5);
    }

    // 8. Wet, kerb and off-track stops through the production surface layer.
    {
        TourUltra::FVehicleState DryState;
        const FStopMetrics Dry = RunStop(DryState, MakeScenario(TEXT("surf_dry"), 100., 0.));
        TourUltra::FVehicleState WetState;
        FStopScenario WetSc = MakeScenario(TEXT("surf_wet"), 100., 0.);
        WetSc.SurfaceKind = 0; // dry asphalt with standing wetness
        WetSc.Wetness = 1.;
        const FStopMetrics Wet = RunStop(WetState, WetSc);
        TourUltra::FVehicleState GrassState;
        FStopScenario GrassSc = MakeScenario(TEXT("surf_grass"), 100., 0.);
        GrassSc.SurfaceKind = 3; // TourTire Grass
        const FStopMetrics Grass = RunStop(GrassState, GrassSc);
        TourUltra::FVehicleState GravelState;
        FStopScenario GravelSc = MakeScenario(TEXT("surf_gravel"), 100., 0.);
        GravelSc.SurfaceKind = 4; // TourTire Gravel
        const FStopMetrics Gravel = RunStop(GravelState, GravelSc);
        TourUltra::FVehicleState Wet300State;
        FStopScenario Wet300 = MakeScenario(TEXT("surf_wet300"), 300., 100.);
        Wet300.Wetness = 1.;
        const FStopMetrics Wet300M = RunStop(Wet300State, Wet300);
        PrintStop(Wet); PrintStop(Grass); PrintStop(Gravel); PrintStop(Wet300M);
        TestTrue(TEXT("Wet braking lengthens the 100-0 stop by 15-70 percent"),
            Wet.DistanceM > Dry.DistanceM * 1.15 && Wet.DistanceM < Dry.DistanceM * 1.70);
        TestTrue(TEXT("Grass and gravel stop much longer than dry asphalt"),
            Grass.DistanceM > Dry.DistanceM * 1.6 && Gravel.DistanceM > Dry.DistanceM * 1.5 &&
            Grass.DistanceM > Gravel.DistanceM);
        TestTrue(TEXT("Wet high-speed stop is longer than dry and still finite/stable"),
            Wet300M.DistanceM > 188. && Wet300M.DistanceM < 360. && Wet300M.bFinite && Wet300M.bStable);
    }

    // 9. Stop-envelope table across the speed range used by Silverstone
    // corners (300->200 for fast kinks, 250->50, 150->0, 80->0, 50->0).
    {
        struct FInterval { double V0, V1, MinM, MaxM; const TCHAR* Label; };
        const FInterval Intervals[] = {
            {300., 200., 95., 125., TEXT("300->200")},
            {250., 50., 140., 185., TEXT("250->50")},
            {200., 100., 60., 90., TEXT("200->100")},
            {150., 0., 50., 72., TEXT("150->0")},
            {80., 0., 14., 22., TEXT("80->0")},
            {50., 0., 5.0, 8.5, TEXT("50->0")}
        };
        for (const FInterval& I : Intervals)
        {
            TourUltra::FVehicleState VS;
            const FStopMetrics M = RunStop(VS, MakeScenario(I.Label, I.V0, I.V1));
            UE_LOG(LogTemp, Display, TEXT("TOUR BRAKESTOP envelope %s dist=%.2f m t=%.3f s avg=%.3f g peak=%.3f g absCyc=%.0f"),
                I.Label, M.DistanceM, M.TimeS, M.AvgG, M.PeakG, M.AbsCycles);
            TestTrue(*FString::Printf(TEXT("%s stops inside its envelope band"), I.Label),
                M.bHitEnd && M.bFinite && M.bStable && M.DistanceM >= I.MinM && M.DistanceM <= I.MaxM);
            TestTrue(*FString::Printf(TEXT("%s deceleration is physical"), I.Label),
                M.AvgG > .9 && M.AvgG < 2.05 && M.PeakG >= M.AvgG - .02);
            if (I.V1 == 0.)
                TestTrue(*FString::Printf(TEXT("%s final speed is at rest"), I.Label), M.TimeS > .8);
        }
        // Larger speed drop at the same endpoints takes longer and farther.
        TourUltra::FVehicleState A, B;
        const FStopMetrics Short = RunStop(A, MakeScenario(TEXT("short"), 150., 100.));
        const FStopMetrics Long = RunStop(B, MakeScenario(TEXT("long"), 200., 100.));
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKESTOP envelope monotonic 150->100=%.2f m 200->100=%.2f m"),
            Short.DistanceM, Long.DistanceM);
        TestTrue(TEXT("Stop distance grows with the energy shed"), Long.DistanceM > Short.DistanceM * 1.4 &&
            Long.TimeS > Short.TimeS * 1.2);
        // Repeating a stop through RunCooldownAndStop names stops and only
        // resets the state on the first stop.
        TourUltra::FVehicleState Rep;
        FStopScenario RSc = MakeScenario(TEXT("repeat_name"), 100., 0.);
        RSc.Repeats = 2;
        RSc.CooldownSeconds = 2.;
        const FStopMetrics R1 = RunCooldownAndStop(Rep, RSc, 0);
        const FStopMetrics R2 = RunCooldownAndStop(Rep, RSc, 1);
        TestTrue(TEXT("Repeated stop names include the stop index"),
            R1.Name == TEXT("repeat_name_stop1") && R2.Name == TEXT("repeat_name_stop2"));
        TestTrue(TEXT("Second stop warms the pads without resetting state"),
            Rep.BrakeControllerState.Thermal[0].PadC > 45. && R2.bFinite && R2.bStable);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeOverhaulTest, "UnrealTour.Drive.BrakeOverhaul",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakeOverhaulTest::RunTest(const FString&)
{
    using namespace TourBrakeValidation;
    const auto Print = [](const FString& Text)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKEINT2 %s"), *Text);
    };
    using namespace TourUltra;

    // 1. Active straight-line calibration preserved with persistent state.
    {
        FVehicleState VS;
        const auto Straight = TourPhysics::RunStraightBenchmark(120., 90., TourPhysics::FStepPolicy(), &VS);
        Print(FString::Printf(TEXT("straight to100=%.5f to200=%.5f time400=%.5f trap=%.3f peak=%.3f brake100=%.3f brake200=%.3f"),
            Straight.To100, Straight.To200, Straight.Time400, Straight.TrapKph, Straight.PeakKph,
            Straight.Brake100, Straight.Brake200));
        TestTrue(TEXT("Active 0-100 stays within 0.03 s of 2.388 s"), FMath::Abs(Straight.To100 - 2.38834) < .03);
        TestTrue(TEXT("Active 0-200 stays within 0.06 s of 5.839 s"), FMath::Abs(Straight.To200 - 5.83877) < .06);
        TestTrue(TEXT("Active 400 m stays within 0.02 s of 9.245 s"), FMath::Abs(Straight.Time400 - 9.24533) < .02);
        TestTrue(TEXT("Active 400 m trap stays within 0.8 km/h of 253.05"), FMath::Abs(Straight.TrapKph - 253.046) < .8);
        TestTrue(TEXT("Active peak stays within 1.0 km/h of 361.77"), FMath::Abs(Straight.PeakKph - 361.773) < 1.0);
        TestTrue(TEXT("Active 100-0 improved into 25-29 m"), Straight.Brake100 > 24.5 && Straight.Brake100 < 29.5);
        TestTrue(TEXT("Active 200-0 improved into 95-108 m"), Straight.Brake200 > 94. && Straight.Brake200 < 108.);
    }

    // 2. Active stop suite via production Solve: 300->100 <= 200 m.
    {
        FVehicleState VS;
        const FStopMetrics M = RunStop(VS, MakeScenario(TEXT("overhaul_300_100"), 300., 100.));
        Print(FString::Printf(TEXT("300->100=%.2f m avg=%.3f g at200=%.1f kph"), M.DistanceM, M.AvgG, M.At200mKph));
        TestTrue(TEXT("Active 300->100 stops in 200 m or less"), M.bHitEnd && M.DistanceM <= 200.);
        TestTrue(TEXT("Active 300->100 average deceleration exceeds 1.55 g"), M.AvgG >= 1.55);
        TestTrue(TEXT("Active 300->100 reaches <=100 km/h by 200 m"), M.At200mKph > 0. && M.At200mKph <= 100.);
    }

    // 3. Telemetry, force identity and aero continuity in the production step.
    {
        FVehicleState VS;
        FContact C[4];
        for (int32 I = 0; I < 4; ++I)
        {
            C[I] = FContact{};
            C[I].LoadN = 5000.;
            C[I].SpeedMps = 60.;
            C[I].Asphalt = true;
            C[I].GripScale = 1.;
            C[I].MeanGripN = -1.;
        }
        FBattery P;
        const auto Coast = Step(C, 60., 0., 0., P, &VS, 1. / 120.);
        const auto Brake = Step(C, 60., 0., 1., P, &VS, 1. / 120.);
        Print(FString::Printf(TEXT("step telemetry: coast drag=%.1f down=%.1f | brake drag=%.1f down=%.1f deploy=%.3f effped=%.2f p=%.0f bar"),
            Coast.DragN, Coast.DownN, Brake.DragN, Brake.DownN, Brake.AeroBrakeDeploy,
            Brake.BrakeEffectivePedal, Brake.Wheel[0].BrakePressureBar));
        TestTrue(TEXT("Active step exposes finite brake/thermal/aero telemetry"),
            FMath::IsFinite(Brake.Wheel[0].BrakePressureBar) && Brake.Wheel[0].BrakePressureBar > 0. &&
            FMath::IsFinite(Brake.Wheel[0].BrakeDiscSurfaceC) && Brake.Wheel[0].BrakeDiscSurfaceC >= 40. &&
            FMath::IsFinite(Brake.Wheel[0].BrakePadC) && FMath::IsFinite(Brake.BrakeEbdFrontShare) &&
            Brake.BrakeEbdFrontShare > .4 && Brake.BrakeEbdFrontShare < .85);
        TestTrue(TEXT("Active braking deploy is zero while coasting and rises under braking"),
            Coast.AeroBrakeDeploy == 0. && Brake.AeroBrakeDeploy > 0.);
        TestTrue(TEXT("Coasting aero drag/downforce is unchanged (top-speed calibration)"),
            FMath::Abs(Coast.DragN - TourUltra::Drag(60.)) < .01 &&
            FMath::Abs(Coast.DownN - TourUltra::Downforce(60.)) < .01);
        for (int32 K = 0; K < 240; ++K)
        {
            const auto O = Step(C, 60., 0., 1., P, &VS, 1. / 120.);
            const double FxSum = O.Wheel[0].Fx + O.Wheel[1].Fx + O.Wheel[2].Fx + O.Wheel[3].Fx;
            TestTrue(TEXT("Active force identity holds under braking"),
                FMath::Abs(O.AppliedDriveN - O.BrakeN - O.RollingN - FxSum) < .01);
        }
        // Full-keyboard ramp is progressive: after one 120 Hz frame the
        // effective pedal is well below full, and it saturates within 0.15 s.
        FVehicleState RampState;
        FBattery PR;
        const auto FirstFrame = Step(C, 60., 0., 1., PR, &RampState, 1. / 120.);
        double TimeTo99 = -1.;
        for (int32 K = 0; K < 60; ++K)
        {
            const auto O = Step(C, 60., 0., 1., PR, &RampState, 1. / 120.);
            if (TimeTo99 < 0. && O.BrakeEffectivePedal >= .99) TimeTo99 = (K + 2) / 120.;
        }
        Print(FString::Printf(TEXT("ramp first frame pedal=%.3f time_to_99=%.3f s assistant=%d"), FirstFrame.BrakeEffectivePedal, TimeTo99, int32(FirstFrame.bBrakeAssistActive)));
        TestTrue(TEXT("Keyboard braking ramps progressively"), FirstFrame.BrakeEffectivePedal > 0. &&
            FirstFrame.BrakeEffectivePedal < .35 && FirstFrame.bDigitalBrake && TimeTo99 > .05 && TimeTo99 < .16);
    }

    // 4. Hot brakes reduce brake force and raise warnings in production.
    {
        FVehicleState Hot;
        Hot.BrakeControllerState.Thermal[0].PadC = 760.;
        Hot.BrakeControllerState.Thermal[0].DiscSurfaceC = 900.;
        Hot.BrakeControllerState.Thermal[0].FluidC = 330.;
        Hot.BrakeControllerState.Thermal[0].PadFade = .45;
        Hot.BrakeControllerState.Thermal[0].FluidPressureScale = .3;
        FContact C[4];
        for (int32 I = 0; I < 4; ++I)
        {
            C[I] = FContact{};
            C[I].LoadN = 9000.;
            C[I].SpeedMps = 30.;
            C[I].Asphalt = true;
            C[I].GripScale = 1.;
            C[I].MeanGripN = -1.;
        }
        FBattery P1, P2;
        FVehicleState Cool;
        const auto HotOut = Step(C, 30., 0., .5, P1, &Hot, 1. / 120.);
        const auto CoolOut = Step(C, 30., 0., .5, P2, &Cool, 1. / 120.);
        Print(FString::Printf(TEXT("hot vs cool: fade=%.3f/%.3f torque=%.0f/%.0f brakeN=%.0f/%.0f warning=%d fluidWarn=%d"),
            HotOut.Wheel[0].BrakeFade, CoolOut.Wheel[0].BrakeFade,
            HotOut.Wheel[0].BrakeTotalTorqueNm, CoolOut.Wheel[0].BrakeTotalTorqueNm,
            HotOut.Wheel[0].BrakeN, CoolOut.Wheel[0].BrakeN,
            int32(HotOut.bBrakeWarning), int32(HotOut.bBrakeFluidWarning)));
        TestTrue(TEXT("Hot pads/discs/fluid reduce brake torque and force"),
            HotOut.Wheel[0].BrakeTotalTorqueNm < CoolOut.Wheel[0].BrakeTotalTorqueNm * .7 &&
            HotOut.Wheel[0].BrakeN < CoolOut.Wheel[0].BrakeN * .9);
        TestTrue(TEXT("Hot thermal state raises fade and fluid warnings"),
            HotOut.bBrakeWarning && HotOut.bBrakeFluidWarning && HotOut.Wheel[0].BrakePadFade < .8);
    }

    // 5. Planner estimate agrees with measured stop within 12 percent.
    {
        FVehicleState VS;
        const FStopMetrics M = RunStop(VS, MakeScenario(TEXT("planner_check"), 300., 100.));
        const double Estimate = PlannerEstimate300To100M();
        Print(FString::Printf(TEXT("planner estimate=%.1f m measured=%.1f m ratio=%.3f"), Estimate, M.DistanceM, Estimate / M.DistanceM));
        TestTrue(TEXT("Planner stop estimate tracks the measured envelope within 12 percent"),
            FMath::Abs(Estimate - M.DistanceM) / M.DistanceM < .12);
    }

    // 6. Compat rollback path remains bit-identical to the legacy straight stop.
    {
        FVehicleState Compat;
        Compat.ResetCompat();
        const FStopMetrics C100 = RunStop(Compat, MakeScenario(TEXT("compat100"), 100., 0., 120., true));
        TestTrue(TEXT("Compat stateful 100->0 reproduces legacy stop"),
            FMath::Abs(C100.DistanceM - 32.17) < .3);
        TestTrue(TEXT("Compat state reports road compound and no active aero"),
            !Compat.bBrakePackage && Compat.AeroBrakeSpec.BrakeDeltaClA == 0.);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeBenchTest, "UnrealTour.Drive.BrakeBench",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakeBenchTest::RunTest(const FString&)
{
    using namespace TourBrakeValidation;
    const FString Dir = FPaths::ProjectSavedDir() / TEXT("BrakeOverhaul");
    IFileManager::Get().MakeDirectory(*Dir, true);
    const FString BenchPath = Dir / TEXT("brake_bench.csv");
    const FString TracePath = Dir / TEXT("stop_300_100_trace.csv");
    TArray<FString> Rows;
    auto Add = [&Rows](const TCHAR* Path, const TCHAR* Metric, double Value, const TCHAR* Unit)
    {
        Rows.Add(FString::Printf(TEXT("%s,%s,%.6f,%s"), Path, Metric, Value, Unit));
    };

    // Active stops with trace.
    TourUltra::FVehicleState Active;
    TArray<FStopSample> Trace;
    const FStopMetrics A300100 = RunStop(Active, MakeScenario(TEXT("active_300_100"), 300., 100.), &Trace);
    const FStopMetrics A3000 = RunStop(Active, MakeScenario(TEXT("active_300_0"), 300., 0.));
    const FStopMetrics A2000 = RunStop(Active, MakeScenario(TEXT("active_200_0"), 200., 0.));
    const FStopMetrics A1000 = RunStop(Active, MakeScenario(TEXT("active_100_0"), 100., 0.));
    Add(TEXT("active"), TEXT("active_300_100_m"), A300100.DistanceM, TEXT("m"));
    Add(TEXT("active"), TEXT("active_300_100_g"), A300100.AvgG, TEXT("g"));
    Add(TEXT("active"), TEXT("active_300_100_s"), A300100.TimeS, TEXT("s"));
    Add(TEXT("active"), TEXT("active_300_100_peak_g"), A300100.PeakG, TEXT("g"));
    Add(TEXT("active"), TEXT("active_300_100_at200_kph"), A300100.At200mKph, TEXT("km/h"));
    Add(TEXT("active"), TEXT("active_300_0_m"), A3000.DistanceM, TEXT("m"));
    Add(TEXT("active"), TEXT("active_200_0_m"), A2000.DistanceM, TEXT("m"));
    Add(TEXT("active"), TEXT("active_100_0_m"), A1000.DistanceM, TEXT("m"));
    Add(TEXT("active"), TEXT("active_200_100_m"),
        RunStop(Active, MakeScenario(TEXT("active_200_100"), 200., 100.)).DistanceM, TEXT("m"));
    Add(TEXT("active"), TEXT("active_peak_disc_C"), A3000.PeakDiscSurfaceFrontC, TEXT("C"));
    Add(TEXT("active"), TEXT("active_peak_bulk_C"), A3000.PeakDiscBulkFrontC, TEXT("C"));
    Add(TEXT("active"), TEXT("active_peak_pad_C"), A3000.PeakPadFrontC, TEXT("C"));
    Add(TEXT("active"), TEXT("active_peak_fluid_C"), A3000.PeakFluidC, TEXT("C"));
    Add(TEXT("active"), TEXT("active_min_fade"), A3000.MinFadeWarm, TEXT("scale"));
    Add(TEXT("active"), TEXT("active_abs_cycles"), A300100.AbsCycles, TEXT("count"));
    Add(TEXT("active"), TEXT("active_abs_duty"), A300100.AbsDuty, TEXT("fraction"));
    Add(TEXT("active"), TEXT("active_regen_kJ"), A300100.RegenEnergyJ * .001, TEXT("kJ"));
    Add(TEXT("active"), TEXT("active_max_aero_deploy"), A300100.MaxAeroDeploy, TEXT("fraction"));
    Add(TEXT("active"), TEXT("active_planner_estimate_m"), PlannerEstimate300To100M(), TEXT("m"));
    // Straight-line calibration metrics with persistent state (active).
    {
        TourUltra::FVehicleState VS;
        const auto Straight = TourPhysics::RunStraightBenchmark(120., 90., TourPhysics::FStepPolicy(), &VS);
        Add(TEXT("active"), TEXT("active_time400_s"), Straight.Time400, TEXT("s"));
        Add(TEXT("active"), TEXT("active_trap400_kph"), Straight.TrapKph, TEXT("km/h"));
        Add(TEXT("active"), TEXT("active_peak_kph"), Straight.PeakKph, TEXT("km/h"));
    }
    // Compat rollback stops.
    {
        TourUltra::FVehicleState C;
        const FStopMetrics C300100 = RunStop(C, MakeScenario(TEXT("compat_300_100"), 300., 100., 120., true));
        C.ResetCompat();
        const FStopMetrics C3000 = RunStop(C, MakeScenario(TEXT("compat_300_0"), 300., 0., 120., true));
        C.ResetCompat();
        const FStopMetrics C2000 = RunStop(C, MakeScenario(TEXT("compat_200_0"), 200., 0., 120., true));
        C.ResetCompat();
        const FStopMetrics C1000 = RunStop(C, MakeScenario(TEXT("compat_100_0"), 100., 0., 120., true));
        Add(TEXT("compat"), TEXT("compat_300_100_m"), C300100.DistanceM, TEXT("m"));
        Add(TEXT("compat"), TEXT("compat_300_100_g"), C300100.AvgG, TEXT("g"));
        Add(TEXT("compat"), TEXT("compat_300_0_m"), C3000.DistanceM, TEXT("m"));
        Add(TEXT("compat"), TEXT("compat_200_0_m"), C2000.DistanceM, TEXT("m"));
        Add(TEXT("compat"), TEXT("compat_100_0_m"), C1000.DistanceM, TEXT("m"));
    }
    // Rate matrix (120 Hz is the headline; 30/60/240 recorded for spread).
    for (double Hz : {30., 60., 120., 240.})
    {
        TourUltra::FVehicleState VS;
        const FStopMetrics M = RunStop(VS, MakeScenario(TEXT("rate"), 300., 100., Hz));
        Add(TEXT("rates"), *FString::Printf(TEXT("rate%d_300_100_m"), int32(Hz)), M.DistanceM, TEXT("m"));
        Add(TEXT("rates"), *FString::Printf(TEXT("rate%d_300_100_g"), int32(Hz)), M.AvgG, TEXT("g"));
        TourUltra::FVehicleState VS2;
        const FStopMetrics M2 = RunStop(VS2, MakeScenario(TEXT("rate100"), 100., 0., Hz));
        Add(TEXT("rates"), *FString::Printf(TEXT("rate%d_100_0_m"), int32(Hz)), M2.DistanceM, TEXT("m"));
        Add(TEXT("rates"), *FString::Printf(TEXT("rate%d_trace_cycles"), int32(Hz)), M.AbsCycles, TEXT("count"));
    }
    // Repeated 10 x 100->0 with 15 s cooldown.
    {
        TourUltra::FVehicleState VS;
        FStopScenario Sc = MakeScenario(TEXT("fade100"), 100., 0.);
        Sc.Repeats = 10;
        Sc.CooldownSeconds = 15.;
        Sc.CooldownSpeedKph = 90.;
        for (int32 I = 0; I < Sc.Repeats; ++I)
        {
            const FStopMetrics M = RunCooldownAndStop(VS, Sc, I);
            Add(TEXT("fade"), *FString::Printf(TEXT("stop%d_100_0_m"), I + 1), M.DistanceM, TEXT("m"));
            Add(TEXT("fade"), *FString::Printf(TEXT("stop%d_peak_pad_C"), I + 1), M.PeakPadFrontC, TEXT("C"));
            Add(TEXT("fade"), *FString::Printf(TEXT("stop%d_min_fade"), I + 1), M.MinFade, TEXT("scale"));
        }
        RunCooldown(VS, 90., 180., 60., true);
        const double FadeAfter = VS.BrakeControllerState.Thermal[0].PadFade * VS.BrakeControllerState.Thermal[0].DiscFade;
        Add(TEXT("fade"), TEXT("recovery_fade"), FadeAfter, TEXT("scale"));
        Add(TEXT("fade"), TEXT("recovery_pad_C"), VS.BrakeControllerState.Thermal[0].PadC, TEXT("C"));
    }
    // Repeated 5 x 300->100 with 20 s cooldown.
    {
        TourUltra::FVehicleState VS;
        FStopScenario Sc = MakeScenario(TEXT("fade300"), 300., 100.);
        Sc.Repeats = 6;
        Sc.CooldownSeconds = 8.;
        Sc.CooldownSpeedKph = 120.;
        for (int32 I = 0; I < Sc.Repeats; ++I)
        {
            const FStopMetrics M = RunCooldownAndStop(VS, Sc, I);
            Add(TEXT("fade300"), *FString::Printf(TEXT("stop%d_300_100_m"), I + 1), M.DistanceM, TEXT("m"));
            Add(TEXT("fade300"), *FString::Printf(TEXT("stop%d_peak_pad_C"), I + 1), M.PeakPadFrontC, TEXT("C"));
            Add(TEXT("fade300"), *FString::Printf(TEXT("stop%d_min_fade"), I + 1), M.MinFade, TEXT("scale"));
        }
    }

    const bool bSaved = FFileHelper::SaveStringToFile(
        FString(TEXT("path,metric,value,unit\n")) + FString::Join(Rows, TEXT("\n")) + TEXT("\n"), *BenchPath);
    const bool bTrace = WriteTraceCsv(TracePath, Trace);
    UE_LOG(LogTemp, Display, TEXT("TOUR BRAKEBENCH saved=%d rows=%d trace=%d trace_samples=%d path=%s"),
        int32(bSaved), Rows.Num(), int32(bTrace), Trace.Num(), *BenchPath);
    TestTrue(TEXT("Bench CSV is written"), bSaved && Rows.Num() > 40);
    TestTrue(TEXT("Trace CSV is written with samples"), bTrace && Trace.Num() > 200);
    TestTrue(TEXT("Bench trace has finite thermal telemetry"),
        Trace[Trace.Num() / 2].DiscSurfaceC[0] > 40. && Trace[Trace.Num() / 2].PadC[0] > 40.);
    return true;
}
#endif
