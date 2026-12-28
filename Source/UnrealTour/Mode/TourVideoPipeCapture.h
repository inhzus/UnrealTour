#pragma once

#include "CoreMinimal.h"
#include "HAL/CriticalSection.h"
#include "HAL/PlatformProcess.h"
#include "HAL/Runnable.h"
#include "PixelFormat.h"
#include "Templates/Atomic.h"
#include "Templates/UniquePtr.h"

class FEvent;
class FRunnableThread;
class FRHIGPUTextureReadback;
class ISlateViewportProvider;
class SWindow;

namespace TourCapture
{
    // --- Named Pipeline Constants (unit + rationale; zero raw magic numbers) ---

    // Fixed-timestep default showcase frame rate (fps).
    inline constexpr int32 DefaultVideoFps = 30;
    inline constexpr int32 MinVideoFps = 1;
    inline constexpr int32 MaxVideoFps = 240;

    // Bounded producer-consumer ring buffer depth (slots).
    // At 4K BGRA (3840x2160x4 = 33.18 MB/frame), 6 slots caps peak RAM at ~199 MB
    // while absorbing NVENC / OS pipe jitter with zero unbounded growth.
    inline constexpr int32 DefaultRingBufferSlotCount = 6;
    inline constexpr int32 MinRingBufferSlotCount = 2;
    inline constexpr int32 MaxRingBufferSlotCount = 8;

    // Triple-buffered RHI staging readback ring (textures).
    // Lets GPU render frame N+1 while DMA copies frame N and CPU reads frame N-1.
    inline constexpr int32 GpuReadbackRingCount = 3;

    // Packed 8-bit BGRA rawvideo pixel stride (bytes/pixel).
    inline constexpr int32 BytesPerBgraPixel = 4;

    // Chunk size per WritePipe call (256 KiB) to avoid monolithic blocking pipe writes
    // and allow responsive error/shutdown checks.
    inline constexpr int32 PipeWriteChunkBytes = 256 * 1024;

    // Bounded wait slice (ms) for ring-buffer event waits so shutdown/abort is responsive.
    inline constexpr uint32 PipeRingWaitSliceMs = 5u;

    // NVENC 1-frame hardware encoder probe parameters (px, fps, s).
    // 256x256 exceeds NVIDIA NVENC's minimum H.264 frame dimension (145x49) across all GPU generations.
    inline constexpr int32 NvencProbeWidthPx = 256;
    inline constexpr int32 NvencProbeHeightPx = 256;
    inline constexpr int32 NvencProbeFps = 30;
    inline constexpr double NvencProbeTimeoutSec = 10.0;

    // Generous flush/finalization budget after closing ffmpeg stdin EOF (seconds).
    inline constexpr double FfmpegShutdownTimeoutSec = 120.0;

    // Poll sleep (seconds) while waiting for ffmpeg to flush and exit.
    inline constexpr float FfmpegPollSleepSec = 0.01f;

    // Default encoder quality, VBV bitrate cap, & H.264 level thresholds.
    // VBV cap keeps heavy-rain 4K NVENC showcases crisp (~250-450 MB) instead of spiking
    // to 65+ Mbps / 1.4+ GB on high-frequency rain streaks, ensuring fast Google Drive uploads.
    inline constexpr int32 DefaultNvencCq = 19;
    inline constexpr int32 DefaultX264Crf = 20;
    inline constexpr int32 NvencMaxBitrateUhdMbps = 24;
    inline constexpr int32 NvencBufSizeUhdMbps = 48;
    inline constexpr int32 NvencMaxBitrateHdMbps = 14;
    inline constexpr int32 NvencBufSizeHdMbps = 28;
    inline constexpr int32 MinQualityValue = 1;
    inline constexpr int32 MaxQualityValue = 51;
    inline constexpr int32 H264Level42MaxWidthPx = 1920;
    inline constexpr int32 H264Level42MaxHeightPx = 1080;
    inline constexpr int64 H264Level51MaxPixelsPerSec = 3840LL * 2160LL * 30LL;

    // Showcase capture timing invariants (preserves legacy v5 determinism).
    inline constexpr int32 CaptureWarmupTickCount = 2;
    inline constexpr double CapturePostCrossingTailSec = 1.5;
    inline constexpr double CaptureLapTimeoutSecPerLap = 420.0;
    inline constexpr double CaptureTotalTimeoutSecPerLap = 450.0;

    // Cap retained ffmpeg stderr bytes so verbose warnings never bloat RAM.
    inline constexpr int32 MaxRetainedStderrChars = 8192;

    enum class EVideoCodecPreference : uint8
    {
        Auto = 0,
        H264Nvenc = 1,
        LibX264 = 2
    };

    enum class EVideoEncoderKind : uint8
    {
        H264Nvenc = 0,
        LibX264 = 1
    };

    struct FVideoCaptureConfig
    {
        bool bEnabled = false;
        FString OutputVideoPath;
        FString FfmpegExecutablePath;
        EVideoCodecPreference CodecPreference = EVideoCodecPreference::Auto;
        FString EncoderPreset;
        int32 QualityValue = 0; // 0 => encoder default (19 for NVENC CQ, 20 for libx264 CRF)
        int32 TargetFps = DefaultVideoFps;
        int32 RingBufferSlots = DefaultRingBufferSlotCount;
        int32 MaxFrames = 0; // 0 => unlimited (governed by lap goal or exit)
    };

    struct FVideoCaptureStats
    {
        bool bSucceeded = false;
        EVideoEncoderKind EncoderUsed = EVideoEncoderKind::H264Nvenc;
        FString OutputVideoPath;
        int32 Width = 0;
        int32 Height = 0;
        int32 Fps = 0;
        int32 FramesRequested = 0;
        int32 FramesCaptured = 0;
        int32 FramesWritten = 0;
        int32 BackpressureStalls = 0;
        int32 FfmpegExitCode = -1;
        int64 OutputFileBytes = 0;
        double TotalReadbackMs = 0.0;
        double TotalPipeWriteMs = 0.0;
        double TotalWallSec = 0.0;
        FString LastError;
    };

    // Pure helpers (unit-tested in TourVideoPipeCaptureTests.cpp).
    FVideoCaptureConfig ParseVideoCaptureConfigFromCmdLine(const TCHAR* InCmdLine, const FString& InProjectDir);
    const TCHAR* VideoEncoderName(EVideoEncoderKind InEncoder);
    const TCHAR* DefaultPresetForEncoder(EVideoEncoderKind InEncoder);
    int32 DefaultQualityForEncoder(EVideoEncoderKind InEncoder);
    FString ComputeH264Level(int32 InWidth, int32 InHeight, int32 InFps);
    FString BuildFfmpegArgs(
        EVideoEncoderKind InEncoder,
        int32 InWidth,
        int32 InHeight,
        int32 InFps,
        const FString& InPresetOverride,
        int32 InQualityOverride,
        const FString& InOutputPath);
    FString ResolveFfmpegExecutable(const FString& InExplicitPath);
    bool ProbeNvencEncoder(const FString& InFfmpegPath, FString& OutDiagnostics);
    EVideoEncoderKind ResolveEncoderKind(
        EVideoCodecPreference InPreference,
        const FString& InFfmpegPath,
        FString& OutProbeDiagnostics);

    // Converts packed 4-byte-per-pixel staging rows in place to canonical 8-bit BGRA
    // (identical to FColor layout on little-endian x64) for ffmpeg -pix_fmt bgra.
    bool ConvertSlotPixelsToBgraInPlace(uint8* InOutBytes, int32 InWidth, int32 InHeight, EPixelFormat InSourceFormat);

    // Bounded fixed-capacity SPSC/MPMC ring buffer with zero per-frame allocations.
    class FRawFrameRingBuffer
    {
    public:
        struct FFrameSlot
        {
            TArray<uint8> Bytes;
            EPixelFormat SourceFormat = PF_B8G8R8A8;
            int32 FrameIndex = INDEX_NONE;
        };

        FRawFrameRingBuffer();
        ~FRawFrameRingBuffer();

        FRawFrameRingBuffer(const FRawFrameRingBuffer&) = delete;
        FRawFrameRingBuffer& operator=(const FRawFrameRingBuffer&) = delete;

        bool Initialize(int32 InSlotCount, int32 InFrameByteCount);
        void Shutdown();

        // Producer API: blocks with bounded backpressure when full (zero dropped frames).
        FFrameSlot* AcquireWriteSlot(int32& OutBackpressureStallDelta);
        void CommitWriteSlot();

        // Consumer API: blocks until a slot is available or EOF/abort is signaled.
        FFrameSlot* AcquireReadSlot();
        void ReleaseReadSlot();

        void SignalEndOfStream();
        void SignalAbort();

        int32 GetCapacity() const { return Capacity; }
        int32 GetFrameByteCount() const { return FrameByteCount; }
        bool IsAborted() const;

    private:
        FCriticalSection Mutex;
        FEvent* SpaceAvailableEvent = nullptr;
        FEvent* DataAvailableEvent = nullptr;
        TArray<FFrameSlot> Slots;
        int32 Capacity = 0;
        int32 FrameByteCount = 0;
        int32 Head = 0;
        int32 Tail = 0;
        int32 Count = 0;
        bool bClosed = false;
        bool bAborted = false;
    };

    // Background writer thread + ffmpeg child process stdin pipe manager.
    // Usable standalone for synthetic/headless tests and owned by FAsyncVideoPipeCapturer in live runs.
    class FAsyncVideoPipeWriter
    {
    public:
        FAsyncVideoPipeWriter() = default;
        ~FAsyncVideoPipeWriter();

        FAsyncVideoPipeWriter(const FAsyncVideoPipeWriter&) = delete;
        FAsyncVideoPipeWriter& operator=(const FAsyncVideoPipeWriter&) = delete;

        bool Start(
            const FString& InFfmpegPath,
            EVideoEncoderKind InEncoder,
            int32 InWidth,
            int32 InHeight,
            int32 InFps,
            const FString& InPresetOverride,
            int32 InQualityOverride,
            int32 InRingBufferSlots,
            const FString& InOutputPath);

        // Producer calls (Render Thread in live mode, test thread in unit tests).
        FRawFrameRingBuffer::FFrameSlot* AcquireFrameSlot(int32& OutBackpressureStallDelta);
        void CommitFrameSlot();

        // Signals EOF, drains all queued slots, closes ffmpeg stdin, waits for clean exit.
        bool FinishAndWait(FVideoCaptureStats& OutStats);

        bool IsRunning() const { return bStarted; }
        bool HasFailed() const { return bPipeFailed.Load(); }
        int32 GetWidth() const { return StreamWidth; }
        int32 GetHeight() const { return StreamHeight; }
        EVideoEncoderKind GetEncoderKind() const { return ActiveEncoder; }

    private:
        friend class FVideoPipeWriterRunnable;
        uint32 RunWriterLoop();
        void DrainFfmpegStderr();
        bool WriteFrameBytesToPipe(const uint8* InData, int32 InByteCount);

        FRawFrameRingBuffer RingBuffer;
        TUniquePtr<FRunnable> Runnable;
        FRunnableThread* WriterThread = nullptr;

        FString FfmpegPath;
        FString OutputPath;
        EVideoEncoderKind ActiveEncoder = EVideoEncoderKind::H264Nvenc;
        int32 StreamWidth = 0;
        int32 StreamHeight = 0;
        int32 StreamFps = DefaultVideoFps;

        FProcHandle FfmpegProc;
        void* StdInWritePipe = nullptr;
        void* StdErrReadPipe = nullptr;

        TAtomic<bool> bPipeFailed{ false };
        TAtomic<int32> FramesWritten{ 0 };
        TAtomic<int32> FfmpegExitCode{ -1 };
        double TotalPipeWriteMs = 0.0;
        FString CapturedStderr;
        FString FailureReason;
        bool bStarted = false;
    };

    // Live Slate backbuffer capturer: hooks OnBackBufferReadyToPresent on Render Thread,
    // overlaps GPU->CPU staging readback via a triple-buffered FRHIGPUTextureReadback ring,
    // and hands packed raw frames through FRawFrameRingBuffer to FAsyncVideoPipeWriter.
    class FAsyncVideoPipeCapturer
    {
    public:
        FAsyncVideoPipeCapturer() = default;
        ~FAsyncVideoPipeCapturer();

        FAsyncVideoPipeCapturer(const FAsyncVideoPipeCapturer&) = delete;
        FAsyncVideoPipeCapturer& operator=(const FAsyncVideoPipeCapturer&) = delete;

        bool Initialize(const FVideoCaptureConfig& InConfig);

        // Called from Game Thread once per captured tick (in lockstep with audio capture).
        void RequestCaptureFrame(int32 InFrameIndex, SWindow* InTargetWindow);

        // Flushes all in-flight GPU readbacks in exact FIFO order, drains the ring buffer,
        // closes ffmpeg stdin EOF, waits for ffmpeg exit, and fills OutStats.
        FVideoCaptureStats Finalize();

        bool IsActive() const { return bInitialized; }
        int32 GetFramesRequested() const { return FramesRequestedCount; }
        const FVideoCaptureConfig& GetConfig() const { return Config; }
        EVideoEncoderKind GetResolvedEncoder() const { return ResolvedEncoder; }

    private:
        struct FGpuReadbackSlot
        {
            TUniquePtr<FRHIGPUTextureReadback> Readback;
            int32 FrameIndex = INDEX_NONE;
            int32 Width = 0;
            int32 Height = 0;
            int32 AllocatedWidth = 0;
            int32 AllocatedHeight = 0;
            EPixelFormat Format = PF_Unknown;
            EPixelFormat AllocatedFormat = PF_Unknown;
            bool bInFlight = false;
        };

        void OnBackBufferReadyToPresent_RenderThread(SWindow& InWindow, ISlateViewportProvider& InViewportProvider);
        void HarvestOldestReadback_RenderThread();
        void DrainAllReadbacks_RenderThread();
        bool EnsureWriterStarted_RenderThread(int32 InWidth, int32 InHeight);

        FVideoCaptureConfig Config;
        FString ResolvedFfmpegPath;
        EVideoEncoderKind ResolvedEncoder = EVideoEncoderKind::H264Nvenc;

        FDelegateHandle BackBufferDelegateHandle;
        bool bInitialized = false;
        double CaptureStartWallSec = 0.0;
        int32 FramesRequestedCount = 0;

        // Render-thread owned state.
        TArray<int32> RenderThreadPendingFrames;
        SWindow* RenderThreadTargetWindow = nullptr;
        FGpuReadbackSlot ReadbackRing[GpuReadbackRingCount];
        int32 ReadbackWriteIdx = 0;
        int32 ReadbackReadIdx = 0;
        int32 InFlightReadbacks = 0;
        int32 FramesCapturedOnRt = 0;
        int32 TotalBackpressureStalls = 0;
        double TotalReadbackMsOnRt = 0.0;
        bool bWriterStartFailed = false;
        FString RtErrorMessage;

        FAsyncVideoPipeWriter PipeWriter;
    };
}
