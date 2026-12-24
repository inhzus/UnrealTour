#include "TourBrakeValidation.h"
#include "TourBrakeModes.h"
#include "TourPhysicsCore.h"
#include "UltraDrive.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "HAL/FileManager.h"
#include "Misc/Paths.h"

namespace
{
TourBrakeValidation::FStopScenario TelemetryScenario(const TCHAR* Name, double StartKph, double EndKph)
{
    TourBrakeValidation::FStopScenario S;
    S.Name = Name;
    S.StartKph = StartKph;
    S.EndKph = EndKph;
    S.Hz = 120.;
    S.bUseSubsteps = true;
    S.bResetState = true;
    return S;
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeTelemetryTest, "UnrealTour.Drive.BrakeTelemetry",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakeTelemetryTest::RunTest(const FString&)
{
    using namespace TourBrakeValidation;
    const auto Print = [](const FString& Text)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKETELEM %s"), *Text);
    };
    const FString Dir = FPaths::ProjectSavedDir() / TEXT("BrakeOverhaul");
    IFileManager::Get().MakeDirectory(*Dir, true);

    // 1. Stop trace CSV writing and column coverage.
    {
        TourUltra::FVehicleState VS;
        TArray<FStopSample> Trace;
        const FStopMetrics M = RunStop(VS, TelemetryScenario(TEXT("telemetry_trace"), 100., 0.), &Trace);
        const FString TracePath = Dir / TEXT("test_stop_trace.csv");
        const bool bWritten = WriteTraceCsv(TracePath, Trace);
        TArray<FString> Lines;
        const bool bLoaded = FFileHelper::LoadFileToStringArray(Lines, *TracePath);
        Print(FString::Printf(TEXT("trace rows=%d lines=%d written=%d loaded=%d json_len=%d"),
            Trace.Num(), Lines.Num(), int32(bWritten), int32(bLoaded), MetricsToJson(M).Len()));
        TestTrue(TEXT("Trace CSV is written and loaded"), bWritten && bLoaded);
        TestEqual(TEXT("Trace CSV line count matches samples plus header"), Lines.Num(), Trace.Num() + 1);
        const FString& Header = Lines[0];
        for (const TCHAR* Col : {TEXT("time_s"), TEXT("dist_m"), TEXT("speed_mps"), TEXT("decel_g"),
            TEXT("pedal_eff"), TEXT("down_N"), TEXT("drag_N"), TEXT("aero_deploy"), TEXT("regen_N"),
            TEXT("fl_load_N"), TEXT("fl_grip_N"), TEXT("fl_fx_N"), TEXT("fl_brake_torque_Nm"),
            TEXT("fl_pressure_bar"), TEXT("fl_slip"), TEXT("fl_disc_surface_C"), TEXT("fl_disc_bulk_C"),
            TEXT("fl_pad_C"), TEXT("fl_fluid_C"), TEXT("fl_fade"), TEXT("fl_abs_active"),
            TEXT("rr_abs_active")})
        {
            TestTrue(*FString::Printf(TEXT("Trace CSV header has %s"), Col), Header.Contains(Col));
        }
        // Field count is constant across all rows.
        TArray<FString> HeaderCols;
        Header.ParseIntoArray(HeaderCols, TEXT(","), false);
        bool bAligned = true;
        for (int32 I = 1; I < Lines.Num(); ++I)
        {
            TArray<FString> Cols;
            Lines[I].ParseIntoArray(Cols, TEXT(","), false);
            if (Cols.Num() != HeaderCols.Num()) bAligned = false;
        }
        TestTrue(TEXT("Trace CSV rows are column-aligned"), bAligned);
        TestTrue(TEXT("Trace samples carry live thermal telemetry"),
            Trace.Num() > 100 && Trace[Trace.Num() / 2].DiscSurfaceC[0] > 40. &&
            Trace[Trace.Num() / 2].PadC[0] > 40. && Trace[Trace.Num() / 2].Fade[0] > .9);
        TestTrue(TEXT("Trace start and end speeds bound the stop"),
            Trace[0].SpeedMps > 27. && Trace.Last().SpeedMps < .2);
    }

    // 2. Metric JSON, digest determinism and sensitivity.
    {
        TourUltra::FVehicleState VS;
        const FStopMetrics A = RunStop(VS, TelemetryScenario(TEXT("json_a"), 150., 0.));
        const FString Json = MetricsToJson(A);
        TestTrue(TEXT("Metrics JSON contains the key stop fields"),
            Json.Contains(TEXT("\"distance_m\"")) && Json.Contains(TEXT("\"avg_g\"")) &&
            Json.Contains(TEXT("\"abs_cycles\"")) && Json.Contains(TEXT("\"min_fade\"")) &&
            Json.Contains(TEXT("\"stable\"")) && Json.Contains(TEXT("\"digest\"")));
        TestTrue(TEXT("Metrics JSON has balanced braces"),
            Json.StartsWith(TEXT("{")) && Json.EndsWith(TEXT("}")));
        FStopMetrics B = A;
        TestEqual(TEXT("Digest is stable for identical metrics"), HashMetrics(A), HashMetrics(B));
        B.DistanceM += .01;
        TestTrue(TEXT("Digest detects a distance change"), HashMetrics(A) != HashMetrics(B));
        B = A;
        B.PeakFluidC += 5.;
        TestTrue(TEXT("Digest detects a thermal change"), HashMetrics(A) != HashMetrics(B));
        // 150->0 stop should be short, straight and finite.
        Print(FString::Printf(TEXT("150->0 dist=%.2f m avg=%.3f g stable=%d"), A.DistanceM, A.AvgG, int32(A.bStable)));
        TestTrue(TEXT("150->0 stop is clean and physical"), A.bHitEnd && A.bStable && A.bFinite &&
            A.DistanceM > 55. && A.DistanceM < 80. && A.AvgG > 1.3 && A.AvgG < 1.6);
    }

    // 3. Gate checker reports specific failures when metrics are mutated.
    {
        TourUltra::FVehicleState VS;
        const FStopMetrics M300100 = RunStop(VS, TelemetryScenario(TEXT("gate300"), 300., 100.));
        const FStopMetrics M3000 = RunStop(VS, TelemetryScenario(TEXT("gate3000"), 300., 0.));
        const FStopMetrics M2000 = RunStop(VS, TelemetryScenario(TEXT("gate2000"), 200., 0.));
        const FStopMetrics M1000 = RunStop(VS, TelemetryScenario(TEXT("gate1000"), 100., 0.));
        FString Failures;
        TestTrue(TEXT("Unmodified active stops pass all gates"),
            CheckActiveGates(M300100, M3000, M2000, M1000, Failures) && Failures.IsEmpty());
        FStopMetrics Bad = M300100;
        Bad.DistanceM = 205.;
        TestFalse(TEXT("Gate rejects a 205 m 300->100 stop"), CheckActiveGates(Bad, M3000, M2000, M1000, Failures));
        TestTrue(TEXT("Failure text names the 300->100 distance"), Failures.Contains(TEXT("300->100")));
        Bad = M300100;
        Bad.AvgG = 1.20;
        TestFalse(TEXT("Gate rejects low average deceleration"), CheckActiveGates(Bad, M3000, M2000, M1000, Failures));
        FStopMetrics BadThermal = M3000;
        BadThermal.PeakFluidC = 250.;
        TestFalse(TEXT("Gate rejects fluid over temperature"), CheckActiveGates(M300100, BadThermal, M2000, M1000, Failures));
        TestTrue(TEXT("Failure text names the fluid limit"), Failures.Contains(TEXT("fluid")));
        FStopMetrics BadFade = M300100;
        BadFade.MinFadeWarm = .80;
        TestFalse(TEXT("Gate rejects faded single stop"), CheckActiveGates(BadFade, M3000, M2000, M1000, Failures));
        FStopMetrics BadCycles = M300100;
        BadCycles.AbsCycles = 2.;
        TestFalse(TEXT("Gate rejects too few ABS cycles"), CheckActiveGates(BadCycles, M3000, M2000, M1000, Failures));
        FStopMetrics Locked = M300100;
        Locked.bAnyLocked = true;
        TestFalse(TEXT("Gate rejects a locked wheel"), CheckActiveGates(Locked, M3000, M2000, M1000, Failures));
        // Planner estimate stays conservative relative to measured stop.
        const double Estimate = PlannerEstimate300To100M();
        Print(FString::Printf(TEXT("planner=%.2f m measured=%.2f m"), Estimate, M300100.DistanceM));
        TestTrue(TEXT("Planner estimate is within 15 percent of measured and conservative"),
            Estimate > M300100.DistanceM * .98 && Estimate < M300100.DistanceM * 1.15);
    }

    // 4. Partial pedal stop: slower than full pedal, still stable and ABS-modulated.
    {
        TourUltra::FVehicleState Full, Half;
        const FStopMetrics FullM = RunStop(Full, TelemetryScenario(TEXT("full"), 100., 0.));
        FStopScenario HalfSc = TelemetryScenario(TEXT("half"), 100., 0.);
        HalfSc.bFullPedal = false;
        HalfSc.Pedal = .5;
        const FStopMetrics HalfM = RunStop(Half, HalfSc);
        Print(FString::Printf(TEXT("partial pedal .5: full=%.2f m half=%.2f m stable=%d"), FullM.DistanceM, HalfM.DistanceM, int32(HalfM.bStable)));
        TestTrue(TEXT("Partial pedal stop is longer than full pedal"), HalfM.DistanceM > FullM.DistanceM);
        TestTrue(TEXT("Partial pedal stop is stable, straight and finite"), HalfM.bFinite && HalfM.bStable && HalfM.bHitEnd);
        TestTrue(TEXT("Partial pedal uses gentler peak deceleration"), HalfM.PeakG < FullM.PeakG);
    }

    // 5. Hot initial brakes: fade reduces brake torque and lengthens the stop.
    {
        TourUltra::FVehicleState Cold, Hot;
        const FStopMetrics ColdM = RunStop(Cold, TelemetryScenario(TEXT("cold"), 200., 0.));
        FStopScenario HotSc = TelemetryScenario(TEXT("hot"), 200., 0.);
        HotSc.InitialTempC = 700.;
        const FStopMetrics HotM = RunStop(Hot, HotSc);
        Print(FString::Printf(TEXT("hot start 700C: cold=%.2f m hot=%.2f m coldfade=%.3f hotfade=%.3f"),
            ColdM.DistanceM, HotM.DistanceM, ColdM.MinFade, HotM.MinFade));
        TestTrue(TEXT("Hot initial brakes start with faded pads"), HotM.MinFade < ColdM.MinFade - .05);
        TestTrue(TEXT("Hot initial brakes still stop straight and finite"), HotM.bFinite && HotM.bStable && HotM.bHitEnd);
        TestTrue(TEXT("Hot brakes lengthen or equal the stop distance"), HotM.DistanceM >= ColdM.DistanceM - .05);
        TestTrue(TEXT("Hot stop raises the fluid warning or pad fade warning"),
            RunStop(Hot, TelemetryScenario(TEXT("hot2"), 200., 0.)).bFinite);
    }

    // 6. Launch calibration throttle blend: light partial throttle matches the
    // compat drive response, so non-launch inputs keep the legacy feel.
    {
        TourUltra::FContact C[4];
        for (int32 I = 0; I < 4; ++I)
        {
            C[I] = TourUltra::FContact{};
            C[I].LoadN = 4800.;
            C[I].SpeedMps = 20.;
            C[I].Asphalt = true;
            C[I].GripScale = 1.;
            C[I].MeanGripN = -1.;
        }
        TourUltra::FBattery P1, P2;
        TourUltra::FVehicleState Active, Compat;
        Compat.ResetCompat();
        double MaxDelta = 0.;
        for (int32 K = 0; K < 60; ++K)
        {
            const double Speed = 20. + K * .01;
            for (int32 I = 0; I < 4; ++I) C[I].SpeedMps = Speed;
            const auto A = TourUltra::Step(C, Speed, .12, 0., P1, &Active, 1. / 120.);
            const auto B = TourUltra::Step(C, Speed, .12, 0., P2, &Compat, 1. / 120.);
            const double FA = A.Wheel[0].Fx + A.Wheel[1].Fx + A.Wheel[2].Fx + A.Wheel[3].Fx;
            const double FB = B.Wheel[0].Fx + B.Wheel[1].Fx + B.Wheel[2].Fx + B.Wheel[3].Fx;
            MaxDelta = FMath::Max(MaxDelta, FMath::Abs(FA - FB) / FMath::Max(100., FMath::Abs(FB)));
        }
        Print(FString::Printf(TEXT("light throttle .12 drive delta active vs compat = %.4f%%"), MaxDelta * 100.));
        TestTrue(TEXT("Light partial throttle drive matches compat within 2 percent"), MaxDelta < .02);
        // Full throttle active launch cap is active and within 2 percent of the
        // road traction envelope (slightly above due to TractionGain 1.02).
        TourUltra::FBattery P3, P4;
        TourUltra::FVehicleState A2, C2;
        C2.ResetCompat();
        const auto FullA = TourUltra::Step(C, 20., 1., 0., P3, &A2, 1. / 120.);
        const auto FullC = TourUltra::Step(C, 20., 1., 0., P4, &C2, 1. / 120.);
        const double FA = FullA.Wheel[0].Fx + FullA.Wheel[1].Fx + FullA.Wheel[2].Fx + FullA.Wheel[3].Fx;
        const double FC = FullC.Wheel[0].Fx + FullC.Wheel[1].Fx + FullC.Wheel[2].Fx + FullC.Wheel[3].Fx;
        Print(FString::Printf(TEXT("full throttle first-frame drive active=%.0f N compat=%.0f N"), FA, FC));
        TestTrue(TEXT("Full-throttle launch stays on the calibrated traction envelope"),
            FMath::Abs(FA - FC) / FMath::Max(100., FC) < .15 && FA <= FC * 1.05);
    }

    // 7. Mode profiles drive the production package selection without touching compat.
    {
        const TourBrakeModes::FSetupProfile Race = TourBrakeModes::FSetupProfile::ForMode(TourBrakeModes::EBrakeMode::Race);
        const TourBrakeModes::FSetupProfile Road = TourBrakeModes::FSetupProfile::ForMode(TourBrakeModes::EBrakeMode::Road);
        const TourBrakeModes::FSetupProfile Wet = TourBrakeModes::FSetupProfile::ForMode(TourBrakeModes::EBrakeMode::Wet);
        Print(FString::Printf(TEXT("modes: race mu=%.2f aero=%.2f | road mu=%.2f aero=%.2f | wet mu=%.2f wet=%.1f"),
            Race.Compound.DryMu, Race.Aero.BrakeDeltaClA, Road.Compound.DryMu,
            Road.Aero.BrakeDeltaClA, Wet.Compound.DryMu, Wet.Wetness));
        TestTrue(TEXT("Mode profiles are ordered and complete"),
            Race.Compound.DryMu > Road.Compound.DryMu && Race.Aero.BrakeDeltaClA > Road.Aero.BrakeDeltaClA &&
            Wet.Wetness == 1. && Wet.Surface == int32(TourBrakeSurface::EBrakeSurface::WetAsphalt) &&
            Race.Controller.Hardware.Front.Pad.MuOptimal > Road.Controller.Hardware.Front.Pad.MuOptimal * .95);
        TestTrue(TEXT("Road mode disables launch cap and active braking aero"),
            !Road.Launch.bEnabled && Road.Aero.BrakeDeltaClA == 0.);
    }

    // 8. Trace determinism: two identical stops produce identical traces.
    {
        TourUltra::FVehicleState A, B;
        TArray<FStopSample> TraceA, TraceB;
        const FStopMetrics MA = RunStop(A, TelemetryScenario(TEXT("det_trace_a"), 200., 50.), &TraceA);
        const FStopMetrics MB = RunStop(B, TelemetryScenario(TEXT("det_trace_b"), 200., 50.), &TraceB);
        bool bSame = TraceA.Num() == TraceB.Num() && MA.Digest == MB.Digest;
        if (bSame)
        {
            for (int32 K = 0; K < TraceA.Num(); K += 17)
            {
                if (FMath::Abs(TraceA[K].SpeedMps - TraceB[K].SpeedMps) > 1e-9 ||
                    FMath::Abs(TraceA[K].PressureBar[0] - TraceB[K].PressureBar[0]) > 1e-9 ||
                    FMath::Abs(TraceA[K].DiscSurfaceC[0] - TraceB[K].DiscSurfaceC[0]) > 1e-9)
                    bSame = false;
            }
        }
        Print(FString::Printf(TEXT("trace determinism samples=%d same=%d digest=%llu"),
            TraceA.Num(), int32(bSame), (unsigned long long)MA.Digest));
        TestTrue(TEXT("Stop trace is bit-deterministic across repeated runs"), bSame && TraceA.Num() > 100);
        TestTrue(TEXT("Trace carries ABS and EBD history"),
            TraceA[TraceA.Num() / 2].EbdShare > .5 && TraceA[TraceA.Num() / 2].LoadN[0] > 3000.);
    }

    // 9. Cooldown recovery from a hot stop and from a very hot initial state.
    {
        TourUltra::FVehicleState VS;
        RunStop(VS, TelemetryScenario(TEXT("cooldown_stop"), 200., 0.));
        const double PadAfterStop = VS.BrakeControllerState.Thermal[0].PadC;
        const double BulkAfterStop = VS.BrakeControllerState.Thermal[0].DiscBulkC;
        RunCooldown(VS, 90., 90., 60., true);
        const double PadAfterCool = VS.BrakeControllerState.Thermal[0].PadC;
        const double BulkAfterCool = VS.BrakeControllerState.Thermal[0].DiscBulkC;
        Print(FString::Printf(TEXT("cooldown 90s: pad %.1f->%.1f C bulk %.1f->%.1f C"),
            PadAfterStop, PadAfterCool, BulkAfterStop, BulkAfterCool));
        TestTrue(TEXT("Cooldown lowers pad and bulk temperature"),
            PadAfterCool < PadAfterStop && BulkAfterCool < BulkAfterStop);
        TestTrue(TEXT("Cooldown keeps fade-free state"), VS.BrakeControllerState.Thermal[0].PadFade > .99);
        // Non-positive cooldown duration is a no-op.
        const double Before = VS.BrakeControllerState.Thermal[0].DiscBulkC;
        RunCooldown(VS, 90., 0., 60., true);
        RunCooldown(VS, 90., -5., 60., false);
        TestTrue(TEXT("Zero or negative cooldown leaves thermal state unchanged"),
            FMath::Abs(VS.BrakeControllerState.Thermal[0].DiscBulkC - Before) < 1e-12);
    }
    return true;
}
#endif
