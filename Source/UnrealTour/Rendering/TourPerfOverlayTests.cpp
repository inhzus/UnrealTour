#include "TourPerfOverlay.h"
#include "TourLookDev.h"
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"

#include <cmath>
#include <limits>

#if WITH_DEV_AUTOMATION_TESTS

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPerfOverlayCollectorTest, "UnrealTour.PerfOverlay.Collector",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPerfOverlayCollectorTest::RunTest(const FString&)
{
    using namespace TourPerf;
    using TourLookDev::FTourUpscalingState;
    using TourSettings::EUpscaler;

    // 1. FormatUpscalingTag coverage (all modes, fallbacks, suffixes, small buffer safety).
    {
        TCHAR Buf[48];
        FTourUpscalingState St;
        FormatUpscalingTag(St, Buf, UE_ARRAY_COUNT(Buf));
        TestEqual(TEXT("Default Native TSR tag"), FString(Buf), FString(TEXT("TSR 100%")));

        St.ScreenPercentage = 85.0f;
        FormatUpscalingTag(St, Buf, UE_ARRAY_COUNT(Buf));
        TestEqual(TEXT("External ScreenPercentage Native TSR tag"), FString(Buf), FString(TEXT("TSR 85%")));

        St = {};
        St.ResolvedMode = EUpscaler::TsrQuality;
        St.ScreenPercentage = 75.0f;
        FormatUpscalingTag(St, Buf, UE_ARRAY_COUNT(Buf));
        TestEqual(TEXT("TSR Quality tag"), FString(Buf), FString(TEXT("TSR Q 75%")));

        St = {};
        St.ResolvedMode = EUpscaler::TsrBalanced;
        St.ScreenPercentage = 67.0f;
        FormatUpscalingTag(St, Buf, UE_ARRAY_COUNT(Buf));
        TestEqual(TEXT("TSR Balanced tag"), FString(Buf), FString(TEXT("TSR B 67%")));

        St = {};
        St.ResolvedMode = EUpscaler::DlssQuality;
        St.bActiveDlss = true;
        St.bRayReconstruction = true;
        St.FrameGenMultiplier = 2;
        FormatUpscalingTag(St, Buf, UE_ARRAY_COUNT(Buf));
        TestEqual(TEXT("DLSS Q + RR + FG 2x tag"), FString(Buf), FString(TEXT("DLSS Q \u00B7 RR \u00B7 FG 2x")));

        St = {};
        St.ResolvedMode = EUpscaler::DlssQuality;
        St.bActiveDlss = true;
        St.bReflex = true;
        FormatUpscalingTag(St, Buf, UE_ARRAY_COUNT(Buf));
        TestEqual(TEXT("DLSS Q + Reflex tag"), FString(Buf), FString(TEXT("DLSS Q \u00B7 RFLX")));

        St = {};
        St.ResolvedMode = EUpscaler::DlssBalanced;
        St.bActiveDlss = true;
        St.bReflex = true;
        St.FrameGenMultiplier = 3;
        FormatUpscalingTag(St, Buf, UE_ARRAY_COUNT(Buf));
        TestEqual(TEXT("DLSS B + Reflex + FG 3x tag"), FString(Buf), FString(TEXT("DLSS B \u00B7 RFLX \u00B7 FG 3x")));

        St = {};
        St.ResolvedMode = EUpscaler::DlssPerformance;
        St.bActiveDlss = true;
        St.bRayReconstruction = true;
        St.bReflex = true;
        St.FrameGenMultiplier = 4;
        FormatUpscalingTag(St, Buf, UE_ARRAY_COUNT(Buf));
        TestEqual(TEXT("DLSS P + RR + RFLX + FG 4x tag"), FString(Buf), FString(TEXT("DLSS P \u00B7 RR \u00B7 RFLX \u00B7 FG 4x")));

        // Requested DLSS that fell back to TSR (bActiveDlss == false) displays as TSR.
        St = {};
        St.ResolvedMode = EUpscaler::DlssQuality;
        St.bActiveDlss = false;
        St.ScreenPercentage = 100.0f;
        FormatUpscalingTag(St, Buf, UE_ARRAY_COUNT(Buf));
        TestEqual(TEXT("Inactive DLSS fallback displays as TSR"), FString(Buf), FString(TEXT("TSR 100%")));

        // Small buffer never overflows and remains null-terminated.
        TCHAR Tiny[8];
        St.bActiveDlss = true;
        St.bRayReconstruction = true;
        St.FrameGenMultiplier = 4;
        FormatUpscalingTag(St, Tiny, UE_ARRAY_COUNT(Tiny));
        TestTrue(TEXT("Tiny buffer null-terminated"), Tiny[7] == TEXT('\0'));
    }

    // 2. Warmup threshold (<4 frames), 333 ms publish throttle, and exact mean + p99 1% Low math.
    {
        FTourPerfOverlayCollector Collector(/*bEnableHardwareWorker=*/false);
        Collector.SetEnabled(true);

        FTourUpscalingState Upscaling;
        Upscaling.ResolvedMode = EUpscaler::DlssQuality;
        Upscaling.bActiveDlss = true;
        Upscaling.ScreenPercentage = 66.7f;
        Upscaling.bReflex = true;
        Upscaling.FrameGenMultiplier = 2;

        // First 3 frames must stay in warmup (bHasValidTiming == false).
        for (int32 I = 0; I < 3; ++I)
        {
            FFrameSampleInput In;
            In.WallTimeSec = 1.0 + I * 0.010;
            In.FrameTimeMs = 10.0f;
            In.GameThreadMs = 3.0f;
            In.RenderThreadMs = 5.0f;
            In.RhiThreadMs = 1.0f;
            In.GpuTimeMs = 7.5f;
            Collector.RecordSample(In, Upscaling);
            TestFalse(TEXT("Warmup < 4 frames not yet valid"), Collector.GetStats().bHasValidTiming);
        }

        // 4th frame triggers first publish.
        {
            FFrameSampleInput In;
            In.WallTimeSec = 1.030;
            In.FrameTimeMs = 10.0f;
            In.GameThreadMs = 3.0f;
            In.RenderThreadMs = 5.0f;
            In.RhiThreadMs = 1.0f;
            In.GpuTimeMs = 7.5f;
            Collector.RecordSample(In, Upscaling);
        }
        const FTourPerfOverlayStats First = Collector.GetStats();
        TestTrue(TEXT("4th frame publishes valid timing"), First.bHasValidTiming);
        TestTrue(TEXT("4-frame mean FPS == 100"), FMath::IsNearlyEqual(First.FpsSmoothed, 100.0f, 0.05f));
        TestTrue(TEXT("4-frame 1% low FPS == 100"), FMath::IsNearlyEqual(First.FpsOnePercentLow, 100.0f, 0.05f));
        TestTrue(TEXT("Sub-timings averaged accurately"),
            FMath::IsNearlyEqual(First.GameThreadMs, 3.0f, 0.05f) &&
            FMath::IsNearlyEqual(First.RenderThreadMs, 5.0f, 0.05f) &&
            FMath::IsNearlyEqual(First.RhiThreadMs, 1.0f, 0.05f) &&
            FMath::IsNearlyEqual(First.GpuTimeMs, 7.5f, 0.05f));
        TestTrue(TEXT("FG output FPS estimate == 2x rendered in offline test"),
            First.FrameGenMultiplier == 2 && FMath::IsNearlyEqual(First.OutputFpsEstimate, 200.0f, 0.1f));
        TestEqual(TEXT("Published ModeTag"), FString(First.ModeTag), FString(TEXT("DLSS Q \u00B7 RFLX \u00B7 FG 2x")));

        // Samples within < 333 ms must NOT mutate Published (throttle stability).
        for (int32 I = 0; I < 10; ++I)
        {
            FFrameSampleInput In;
            In.WallTimeSec = 1.030 + 0.020 * (I + 1); // up to 1.230 (delta 0.200 < 0.333)
            In.FrameTimeMs = 20.0f;
            Collector.RecordSample(In, Upscaling);
        }
        TestTrue(TEXT("Published snapshot frozen within 333 ms throttle window"),
            FMath::IsNearlyEqual(Collector.GetStats().FpsSmoothed, 100.0f, 0.05f) &&
            FMath::IsNearlyEqual(Collector.GetStats().LastPublishWallSec, 1.030, 1e-6));

        // Feed full 180-frame deterministic distribution: 177 frames at 10.0 ms + 3 spikes at 25.0 ms.
        // Sorted indices 0..176 = 10.0, indices 177..179 = 25.0 -> p99 idx = floor(0.99 * 179) = 177 -> 25.0 ms -> 40.0 FPS.
        Collector.Reset();
        TestFalse(TEXT("Reset clears bHasValidTiming"), Collector.GetStats().bHasValidTiming);

        double T = 10.0;
        for (int32 I = 0; I < 180; ++I)
        {
            const bool bSpike = (I >= 177);
            const float Ms = bSpike ? 25.0f : 10.0f;
            T += 0.010;
            // Force a publish on the final frame (I == 179) by ensuring >= 0.333 s elapsed.
            if (I == 179) T += 0.500;
            FFrameSampleInput In;
            In.WallTimeSec = T;
            In.FrameTimeMs = Ms;
            In.GameThreadMs = 2.5f;
            In.RenderThreadMs = 4.5f;
            In.RhiThreadMs = 0.8f;
            In.GpuTimeMs = 8.0f;
            Collector.RecordSample(In, Upscaling);
        }
        const FTourPerfOverlayStats Dist = Collector.GetStats();
        TestEqual(TEXT("Ring buffer saturates at 180 samples"), Dist.SampleCount, 180u);
        TestTrue(TEXT("p99 1% Low FPS == 40.0 within 0.05"),
            FMath::IsNearlyEqual(Dist.FpsOnePercentLow, 40.0f, 0.05f));
    }

    // 3. NaN / Inf / zero / huge frame-time clamping and sanitization.
    {
        FTourPerfOverlayCollector Collector(false);
        Collector.SetEnabled(true);
        FTourUpscalingState NativeState;

        const float NaN = std::numeric_limits<float>::quiet_NaN();
        const float Inf = std::numeric_limits<float>::infinity();

        // NaN and Inf samples must be ignored completely.
        Collector.RecordSample({1.00, NaN, NaN, Inf, -5.0f, NaN}, NativeState);
        Collector.RecordSample({1.02, Inf, 1.0f, 1.0f, 1.0f, 1.0f}, NativeState);
        TestEqual(TEXT("NaN/Inf samples dropped"), Collector.GetStats().SampleCount, 0u);

        // Zero/negative clamps to 0.1 ms, huge clamps to 2000.0 ms.
        Collector.RecordSample({1.04, 0.0f, -1.0f, 5000.0f, NaN, Inf}, NativeState);
        Collector.RecordSample({1.06, -10.0f, 0.0f, 0.0f, 0.0f, 0.0f}, NativeState);
        Collector.RecordSample({1.08, 99999.0f, 0.0f, 0.0f, 0.0f, 0.0f}, NativeState);
        Collector.RecordSample({1.50, 10.0f, 0.0f, 0.0f, 0.0f, 0.0f}, NativeState);

        const FTourPerfOverlayStats San = Collector.GetStats();
        TestTrue(TEXT("Sanitized stats remain finite"),
            San.bHasValidTiming &&
            FMath::IsFinite(San.FpsSmoothed) && FMath::IsFinite(San.FpsOnePercentLow) &&
            FMath::IsFinite(San.FrameTimeMs) && FMath::IsFinite(San.GameThreadMs) &&
            FMath::IsFinite(San.RenderThreadMs) && FMath::IsFinite(San.RhiThreadMs) &&
            FMath::IsFinite(San.GpuTimeMs));
        // Mean of (0.1 + 0.1 + 2000.0 + 10.0) / 4 = 502.55 ms
        TestTrue(TEXT("Clamped frame times match [0.1, 2000] bounds"),
            FMath::IsNearlyEqual(San.FrameTimeMs, 502.55f, 0.1f));
        // Sub-timings clamped to [0, 2000]: RenderThread mean = 2000 / 4 = 500 ms
        TestTrue(TEXT("Sub-timings clamped to [0, 2000]"),
            FMath::IsNearlyEqual(San.RenderThreadMs, 500.0f, 0.1f) &&
            FMath::IsNearlyZero(San.GameThreadMs) &&
            FMath::IsNearlyZero(San.RhiThreadMs) &&
            FMath::IsNearlyZero(San.GpuTimeMs));
    }

    // 4. Headless / NullRHI safe N/A fallback, lifecycle toggle, fast Stop (< 50 ms), and GT cost (< 0.05 ms/frame).
    {
        const double T0 = FPlatformTime::Seconds();
        {
            FTourPerfOverlayCollector Collector(/*bEnableHardwareWorker=*/true);
            Collector.SetEnabled(true);
            TestTrue(TEXT("Collector enabled"), Collector.IsEnabled());

            FTourUpscalingState St;
            const double BenchStart = FPlatformTime::Seconds();
            for (int32 I = 0; I < 2000; ++I)
            {
                Collector.RecordSample({100.0 + I * 0.016, 16.0f, 2.0f, 4.0f, 1.0f, 8.0f}, St);
            }
            const double AvgMs = ((FPlatformTime::Seconds() - BenchStart) * 1000.0) / 2000.0;
            TestTrue(FString::Printf(TEXT("Collector GT cost %.5f ms < 0.05 ms"), AvgMs), AvgMs < 0.05);

            const FTourPerfOverlayStats& Hw = Collector.GetStats();
            TestTrue(TEXT("Headless/automation falls back to safe N/A hardware telemetry"),
                !Hw.bGpuUtilValid && Hw.GpuUtilPercent < 0.0f &&
                !Hw.bVramValid && Hw.VramUsedMb < 0.0f && Hw.VramBudgetMb < 0.0f &&
                Hw.GpuUtilSource == EGpuUtilSource::None);

            const double StopStart = FPlatformTime::Seconds();
            Collector.SetEnabled(false);
            const double StopMs = (FPlatformTime::Seconds() - StopStart) * 1000.0;
            TestTrue(FString::Printf(TEXT("SetEnabled(false) stops in %.2f ms (< 50 ms)"), StopMs), StopMs < 50.0);
        }
        const double TotalMs = (FPlatformTime::Seconds() - T0) * 1000.0;
        TestTrue(FString::Printf(TEXT("Collector lifecycle + destructor %.2f ms (< 250 ms)"), TotalMs), TotalMs < 250.0);
    }

    // 5. FTourLookDev::GetActiveUpscalingState tracks ApplyUpscaling fallback state.
    {
        FTourLookDev::ApplyUpscaling({EUpscaler::TsrQuality, false, false, 0}, false);
        const FTourUpscalingState Active = FTourLookDev::GetActiveUpscalingState();
        TestTrue(TEXT("Active upscaling state tracks TSR Quality 75%"),
            Active.ResolvedMode == EUpscaler::TsrQuality && !Active.bActiveDlss &&
            FMath::IsNearlyEqual(Active.ScreenPercentage, 75.0f, 0.1f));
        FTourLookDev::ApplyUpscaling({EUpscaler::Native, false, false, 0}, false);
    }

    return true;
}

#endif
