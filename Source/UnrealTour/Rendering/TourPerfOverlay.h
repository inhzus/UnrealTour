#pragma once

#include "CoreMinimal.h"
#include "TourLookDev.h"

namespace TourPerf
{
    enum class EGpuUtilSource : uint8
    {
        None = 0, // Headless / NullRHI / unavailable -> UI shows N/A
        Nvml = 1, // NVIDIA nvml.dll (matched via DXGI Adapter VendorId/DeviceId)
        Pdh  = 2  // Windows PDH GPU Engine 3D (matched via DXGI Adapter LUID)
    };

    // Pure POD / fixed stack-buffer snapshot: zero per-frame heap allocation.
    // Sole read-only data contract from performance -> ui (ATourDisplay / future Slate STourPerfOverlay).
    struct FTourPerfOverlayStats
    {
        // Frame rate & timings (ms), throttled at ~3 Hz (333 ms) for readable digits
        float FpsSmoothed = 0.0f;       // Window-mean rendered FPS (1000 / FrameTimeMs)
        float FpsOnePercentLow = 0.0f;  // 1% Low FPS (1000 / p99 frame time over last 180 frames)
        float FrameTimeMs = 0.0f;       // Wall-clock frame time (ms)
        float GameThreadMs = 0.0f;      // GGameThreadTime (ms)
        float RenderThreadMs = 0.0f;    // GRenderThreadTime (ms)
        float RhiThreadMs = 0.0f;       // GRHIThreadTime (ms)
        float GpuTimeMs = 0.0f;         // RHIGetGPUFrameCycles(0) (ms)

        // Windows hardware telemetry (2 Hz async worker; < 0 means unavailable -> UI renders "N/A")
        float GpuUtilPercent = -1.0f;   // 0.0 .. 100.0
        float VramUsedMb = -1.0f;       // DXGI CurrentUsage (MiB)
        float VramBudgetMb = -1.0f;     // DXGI Budget (MiB)
        EGpuUtilSource GpuUtilSource = EGpuUtilSource::None;

        // Upscaler / Reflex / RR / FG active runtime state
        int32 FrameGenMultiplier = 0;   // 0, 2, 3, 4
        float OutputFpsEstimate = 0.0f; // Estimated presented FPS when FG active (0 when off)
        float ScreenPercentage = 100.0f;
        TCHAR ModeTag[48] = TEXT("TSR 100%"); // e.g. "DLSS Q · RR · FG 2x" / "TSR Q 75%" / "TSR 100%"

        bool bHasValidTiming = false;   // True once >= 4 valid frames have been collected
        bool bGpuUtilValid = false;
        bool bVramValid = false;
        uint32 SampleCount = 0;         // Valid samples in ring buffer (0..180)
        double LastPublishWallSec = 0.0;
    };

    // Single-frame sample input (supports deterministic synthetic unit tests without live RHI)
    struct FFrameSampleInput
    {
        double WallTimeSec = 0.0;
        float FrameTimeMs = 0.0f;
        float GameThreadMs = 0.0f;
        float RenderThreadMs = 0.0f;
        float RhiThreadMs = 0.0f;
        float GpuTimeMs = 0.0f;
    };

    // Formats ModeTag into a fixed stack buffer (zero heap allocations).
    UNREALTOUR_API void FormatUpscalingTag(const TourLookDev::FTourUpscalingState& State, TCHAR* OutBuf, int32 BufChars);

    class FHardwareSamplerWorker;

    class UNREALTOUR_API FTourPerfOverlayCollector
    {
    public:
        explicit FTourPerfOverlayCollector(bool bEnableHardwareWorker = true);
        ~FTourPerfOverlayCollector();

        FTourPerfOverlayCollector(const FTourPerfOverlayCollector&) = delete;
        FTourPerfOverlayCollector& operator=(const FTourPerfOverlayCollector&) = delete;

        // Starts/stops background GPU polling: zero background overhead when PerfOverlay == Off.
        void SetEnabled(bool bInEnabled);
        bool IsEnabled() const { return bEnabled; }

        // Called once per frame on the Game Thread (strict O(1), zero heap alloc, non-blocking).
        void RecordFrameFromEngine(float FallbackDeltaSeconds);
        // Deterministic injection hook for unit tests.
        void RecordSample(const FFrameSampleInput& Sample, const TourLookDev::FTourUpscalingState& Upscaling);
        void Reset();

        const FTourPerfOverlayStats& GetStats() const { return Published; }

    private:
        void StartWorkerIfNeeded();
        void StopWorker();
        void PublishSnapshot(double WallTimeSec, const TourLookDev::FTourUpscalingState& Upscaling);

        static constexpr int32 RingCapacity = 180;
        static constexpr int32 MinWarmupSamples = 4;
        static constexpr double PublishIntervalSec = 0.333;

        float FrameRing[RingCapacity] = {};
        int32 RingHead = 0;
        int32 RingCount = 0;

        double SumFrameMs = 0.0;
        double SumGameThreadMs = 0.0;
        double SumRenderThreadMs = 0.0;
        double SumRhiThreadMs = 0.0;
        double SumGpuTimeMs = 0.0;
        int32 WindowSamples = 0;

        double LastWallSec = 0.0;
        bool bHasLastWallSec = false;
        double LastPublishSec = -1.0;

        bool bAllowHardwareWorker = true;
        bool bEnabled = false;
        FTourPerfOverlayStats Published;
        TUniquePtr<FHardwareSamplerWorker> Worker;
    };
}
