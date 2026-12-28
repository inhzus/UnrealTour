#include "TourVideoPipeCapture.h"

#include "Framework/Application/SlateApplication.h"
#include "HAL/Event.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformTime.h"
#include "HAL/RunnableThread.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "Misc/ScopeLock.h"
#include "RHICommandList.h"
#include "RHIGPUReadback.h"
#include "RHISurfaceDataConversion.h"
#include "Rendering/SlateRenderer.h"
#include "RenderingThread.h"
#include "Slate/SlateViewportProvider.h"
#include "Widgets/SWindow.h"

#if PLATFORM_WINDOWS
#include "Windows/AllowWindowsPlatformTypes.h"
#include <windows.h>
#include "Windows/HideWindowsPlatformTypes.h"
#endif

namespace TourCapture
{
    namespace
    {
        FString QuoteCliPath(const FString& InPath)
        {
            return FString::Printf(TEXT("\"%s\""), *InPath);
        }

        void AppendCappedStderr(FString& InOutAccum, const FString& InChunk)
        {
            if (InChunk.IsEmpty() || InOutAccum.Len() >= MaxRetainedStderrChars)
            {
                return;
            }
            const int32 Remaining = MaxRetainedStderrChars - InOutAccum.Len();
            if (InChunk.Len() <= Remaining)
            {
                InOutAccum.Append(InChunk);
            }
            else
            {
                InOutAccum.Append(InChunk.Left(Remaining));
            }
        }
    }

    FVideoCaptureConfig ParseVideoCaptureConfigFromCmdLine(const TCHAR* InCmdLine, const FString& InProjectDir)
    {
        FVideoCaptureConfig Cfg;
        if (!InCmdLine || !*InCmdLine)
        {
            return Cfg;
        }

        FString VideoOutArg;
        if (FParse::Value(InCmdLine, TEXT("TourCaptureVideoOut="), VideoOutArg, false) && !VideoOutArg.IsEmpty())
        {
            Cfg.OutputVideoPath = FPaths::IsRelative(VideoOutArg)
                ? (InProjectDir / VideoOutArg)
                : VideoOutArg;
            FPaths::NormalizeFilename(Cfg.OutputVideoPath);
            Cfg.bEnabled = true;
        }

        FString CodecArg;
        if (FParse::Value(InCmdLine, TEXT("TourCaptureVideoCodec="), CodecArg, false) && !CodecArg.IsEmpty())
        {
            const FString Norm = CodecArg.TrimStartAndEnd().ToLower();
            if (Norm == TEXT("h264_nvenc") || Norm == TEXT("nvenc"))
            {
                Cfg.CodecPreference = EVideoCodecPreference::H264Nvenc;
            }
            else if (Norm == TEXT("libx264") || Norm == TEXT("x264") || Norm == TEXT("cpu"))
            {
                Cfg.CodecPreference = EVideoCodecPreference::LibX264;
            }
            else
            {
                Cfg.CodecPreference = EVideoCodecPreference::Auto;
            }
        }

        FString PresetArg;
        if (FParse::Value(InCmdLine, TEXT("TourCaptureVideoPreset="), PresetArg, false) && !PresetArg.IsEmpty())
        {
            Cfg.EncoderPreset = PresetArg.TrimStartAndEnd();
        }

        int32 ParsedQuality = 0;
        if (FParse::Value(InCmdLine, TEXT("TourCaptureVideoCq="), ParsedQuality) && ParsedQuality > 0)
        {
            Cfg.QualityValue = FMath::Clamp(ParsedQuality, MinQualityValue, MaxQualityValue);
        }

        int32 ParsedFps = 0;
        if (FParse::Value(InCmdLine, TEXT("TourCaptureVideoFps="), ParsedFps) && ParsedFps > 0)
        {
            Cfg.TargetFps = FMath::Clamp(ParsedFps, MinVideoFps, MaxVideoFps);
        }
        else if (FParse::Value(InCmdLine, TEXT("FPS="), ParsedFps) && ParsedFps > 0)
        {
            Cfg.TargetFps = FMath::Clamp(ParsedFps, MinVideoFps, MaxVideoFps);
        }

        int32 ParsedSlots = 0;
        if (FParse::Value(InCmdLine, TEXT("TourCaptureRingSlots="), ParsedSlots) && ParsedSlots > 0)
        {
            Cfg.RingBufferSlots = FMath::Clamp(ParsedSlots, MinRingBufferSlotCount, MaxRingBufferSlotCount);
        }

        int32 ParsedMaxFrames = 0;
        if (FParse::Value(InCmdLine, TEXT("TourCaptureMaxFrames="), ParsedMaxFrames) && ParsedMaxFrames > 0)
        {
            Cfg.MaxFrames = ParsedMaxFrames;
        }

        FString FfmpegArg;
        if (FParse::Value(InCmdLine, TEXT("TourCaptureFfmpeg="), FfmpegArg, false) && !FfmpegArg.IsEmpty())
        {
            Cfg.FfmpegExecutablePath = FfmpegArg;
        }

        return Cfg;
    }

    const TCHAR* VideoEncoderName(EVideoEncoderKind InEncoder)
    {
        return (InEncoder == EVideoEncoderKind::H264Nvenc) ? TEXT("h264_nvenc") : TEXT("libx264");
    }

    const TCHAR* DefaultPresetForEncoder(EVideoEncoderKind InEncoder)
    {
        return (InEncoder == EVideoEncoderKind::H264Nvenc) ? TEXT("p4") : TEXT("medium");
    }

    int32 DefaultQualityForEncoder(EVideoEncoderKind InEncoder)
    {
        return (InEncoder == EVideoEncoderKind::H264Nvenc) ? DefaultNvencCq : DefaultX264Crf;
    }

    FString ComputeH264Level(int32 InWidth, int32 InHeight, int32 InFps)
    {
        const int64 PixelsPerSec = int64(FMath::Max(1, InWidth))
            * int64(FMath::Max(1, InHeight))
            * int64(FMath::Max(1, InFps));
        if (PixelsPerSec > H264Level51MaxPixelsPerSec)
        {
            return TEXT("5.2");
        }
        if (InWidth > H264Level42MaxWidthPx || InHeight > H264Level42MaxHeightPx)
        {
            return TEXT("5.1");
        }
        return TEXT("4.2");
    }

    FString BuildFfmpegArgs(
        EVideoEncoderKind InEncoder,
        int32 InWidth,
        int32 InHeight,
        int32 InFps,
        const FString& InPresetOverride,
        int32 InQualityOverride,
        const FString& InOutputPath)
    {
        const int32 SafeW = FMath::Max(2, InWidth);
        const int32 SafeH = FMath::Max(2, InHeight);
        const int32 SafeFps = FMath::Clamp(InFps, MinVideoFps, MaxVideoFps);
        const FString Preset = !InPresetOverride.IsEmpty()
            ? InPresetOverride
            : FString(DefaultPresetForEncoder(InEncoder));
        const int32 Quality = (InQualityOverride > 0)
            ? FMath::Clamp(InQualityOverride, MinQualityValue, MaxQualityValue)
            : DefaultQualityForEncoder(InEncoder);
        const FString Level = ComputeH264Level(SafeW, SafeH, SafeFps);

        if (InEncoder == EVideoEncoderKind::H264Nvenc)
        {
            const bool bIsUhd = (SafeW > H264Level42MaxWidthPx || SafeH > H264Level42MaxHeightPx);
            const int32 MaxRateMbps = bIsUhd ? NvencMaxBitrateUhdMbps : NvencMaxBitrateHdMbps;
            const int32 BufSizeMbps = bIsUhd ? NvencBufSizeUhdMbps : NvencBufSizeHdMbps;
            return FString::Printf(
                TEXT("-y -hide_banner -loglevel warning -f rawvideo -pix_fmt bgra -s %dx%d -r %d -i pipe:0 -an -c:v h264_nvenc -preset %s -rc vbr -cq %d -b:v 0 -pix_fmt yuv420p -profile:v high -level:v %s -maxrate %dM -bufsize %dM -movflags +faststart %s"),
                SafeW, SafeH, SafeFps, *Preset, Quality, *Level, MaxRateMbps, BufSizeMbps, *QuoteCliPath(InOutputPath));
        }

        return FString::Printf(
            TEXT("-y -hide_banner -loglevel warning -f rawvideo -pix_fmt bgra -s %dx%d -r %d -i pipe:0 -an -c:v libx264 -preset %s -crf %d -pix_fmt yuv420p -profile:v high -level:v %s -movflags +faststart %s"),
            SafeW, SafeH, SafeFps, *Preset, Quality, *Level, *QuoteCliPath(InOutputPath));
    }

    FString ResolveFfmpegExecutable(const FString& InExplicitPath)
    {
        if (!InExplicitPath.IsEmpty() && FPaths::FileExists(InExplicitPath))
        {
            return InExplicitPath;
        }

#if PLATFORM_WINDOWS
        TCHAR FoundPath[MAX_PATH] = {};
        const DWORD Len = ::SearchPathW(nullptr, TEXT("ffmpeg.exe"), nullptr, MAX_PATH, FoundPath, nullptr);
        if (Len > 0 && Len < MAX_PATH)
        {
            return FString(FoundPath);
        }
#endif

        return InExplicitPath.IsEmpty() ? FString(TEXT("ffmpeg")) : InExplicitPath;
    }

    bool ProbeNvencEncoder(const FString& InFfmpegPath, FString& OutDiagnostics)
    {
        OutDiagnostics.Reset();
        if (InFfmpegPath.IsEmpty() || !FPaths::FileExists(InFfmpegPath))
        {
            OutDiagnostics = FString::Printf(TEXT("ffmpeg executable not found: %s"), *InFfmpegPath);
            return false;
        }

        void* StdErrRead = nullptr;
        void* StdErrWrite = nullptr;
        if (!FPlatformProcess::CreatePipe(StdErrRead, StdErrWrite, /*bWritePipeLocal=*/false))
        {
            OutDiagnostics = TEXT("CreatePipe failed for NVENC probe");
            return false;
        }

        const FString ProbeArgs = FString::Printf(
            TEXT("-y -hide_banner -loglevel error -f lavfi -i color=c=black:s=%dx%d:r=%d:d=0.1 -frames:v 1 -c:v h264_nvenc -preset %s -rc vbr -cq %d -b:v 0 -pix_fmt yuv420p -profile:v high -level:v 5.1 -f null -"),
            NvencProbeWidthPx, NvencProbeHeightPx, NvencProbeFps,
            DefaultPresetForEncoder(EVideoEncoderKind::H264Nvenc),
            DefaultNvencCq);

        uint32 ProbePid = 0;
        FProcHandle Proc = FPlatformProcess::CreateProc(
            *InFfmpegPath,
            *ProbeArgs,
            /*bLaunchDetached=*/false,
            /*bLaunchHidden=*/true,
            /*bLaunchReallyHidden=*/true,
            &ProbePid,
            /*PriorityModifier=*/0,
            nullptr,
            StdErrWrite,
            nullptr,
            StdErrWrite);

        // Close child-side write pipe in parent so ReadPipe hits EOF when child exits.
        FPlatformProcess::ClosePipe(nullptr, StdErrWrite);
        StdErrWrite = nullptr;

        if (!Proc.IsValid())
        {
            FPlatformProcess::ClosePipe(StdErrRead, nullptr);
            OutDiagnostics = FString::Printf(TEXT("CreateProc failed for NVENC probe: %s"), *InFfmpegPath);
            return false;
        }

        const double StartSec = FPlatformTime::Seconds();
        bool bTimedOut = false;
        while (FPlatformProcess::IsProcRunning(Proc))
        {
            AppendCappedStderr(OutDiagnostics, FPlatformProcess::ReadPipe(StdErrRead));
            if ((FPlatformTime::Seconds() - StartSec) > NvencProbeTimeoutSec)
            {
                bTimedOut = true;
                FPlatformProcess::TerminateProc(Proc, true);
                break;
            }
            FPlatformProcess::Sleep(FfmpegPollSleepSec);
        }
        AppendCappedStderr(OutDiagnostics, FPlatformProcess::ReadPipe(StdErrRead));

        int32 ExitCode = -1;
        if (!bTimedOut)
        {
            FPlatformProcess::GetProcReturnCode(Proc, &ExitCode);
        }
        else
        {
            OutDiagnostics = TEXT("NVENC probe timed out");
        }

        FPlatformProcess::CloseProc(Proc);
        FPlatformProcess::ClosePipe(StdErrRead, nullptr);
        return (!bTimedOut && ExitCode == 0);
    }

    EVideoEncoderKind ResolveEncoderKind(
        EVideoCodecPreference InPreference,
        const FString& InFfmpegPath,
        FString& OutProbeDiagnostics)
    {
        OutProbeDiagnostics.Reset();
        if (InPreference == EVideoCodecPreference::LibX264)
        {
            return EVideoEncoderKind::LibX264;
        }

        if (ProbeNvencEncoder(InFfmpegPath, OutProbeDiagnostics))
        {
            return EVideoEncoderKind::H264Nvenc;
        }

        UE_LOG(LogTemp, Warning,
            TEXT("TOUR CAPTURE VIDEO PIPE h264_nvenc probe failed (%s); falling back to libx264 (CRF %d)."),
            OutProbeDiagnostics.IsEmpty() ? TEXT("unavailable") : *OutProbeDiagnostics.TrimStartAndEnd(),
            DefaultX264Crf);
        return EVideoEncoderKind::LibX264;
    }

    bool ConvertSlotPixelsToBgraInPlace(uint8* InOutBytes, int32 InWidth, int32 InHeight, EPixelFormat InSourceFormat)
    {
        if (!InOutBytes || InWidth <= 0 || InHeight <= 0)
        {
            return false;
        }

        const int64 PixelCount = int64(InWidth) * int64(InHeight);
        if (InSourceFormat == PF_B8G8R8A8)
        {
            return true;
        }

        if (InSourceFormat == PF_R8G8B8A8)
        {
            for (int64 Idx = 0; Idx < PixelCount; ++Idx)
            {
                uint8* Px = InOutBytes + Idx * BytesPerBgraPixel;
                Swap(Px[0], Px[2]);
            }
            return true;
        }

        if (InSourceFormat == PF_A2B10G10R10)
        {
            static_assert(sizeof(FRHIR10G10B10A2) == BytesPerBgraPixel, "FRHIR10G10B10A2 must be 4 bytes for in-place conversion");
            static_assert(sizeof(FColor) == BytesPerBgraPixel, "FColor must be 4 bytes for in-place conversion");
            FRHIR10G10B10A2* SrcPtr = reinterpret_cast<FRHIR10G10B10A2*>(InOutBytes);
            FColor* DstPtr = reinterpret_cast<FColor*>(InOutBytes);
            for (int64 Idx = 0; Idx < PixelCount; ++Idx)
            {
                const FRHIR10G10B10A2 Src = SrcPtr[Idx];
                DstPtr[Idx] = FColor::MakeRequantizeFrom1010102(Src.R, Src.G, Src.B, Src.A);
            }
            return true;
        }

        return false;
    }

    // =========================================================================
    // FRawFrameRingBuffer
    // =========================================================================

    FRawFrameRingBuffer::FRawFrameRingBuffer() = default;

    FRawFrameRingBuffer::~FRawFrameRingBuffer()
    {
        Shutdown();
    }

    bool FRawFrameRingBuffer::Initialize(int32 InSlotCount, int32 InFrameByteCount)
    {
        Shutdown();
        if (InSlotCount < MinRingBufferSlotCount || InFrameByteCount <= 0)
        {
            return false;
        }

        Capacity = FMath::Clamp(InSlotCount, MinRingBufferSlotCount, MaxRingBufferSlotCount);
        FrameByteCount = InFrameByteCount;
        Head = 0;
        Tail = 0;
        Count = 0;
        bClosed = false;
        bAborted = false;

        Slots.SetNum(Capacity);
        for (FFrameSlot& Slot : Slots)
        {
            Slot.Bytes.SetNumUninitialized(FrameByteCount);
            Slot.SourceFormat = PF_B8G8R8A8;
            Slot.FrameIndex = INDEX_NONE;
        }

        SpaceAvailableEvent = FPlatformProcess::GetSynchEventFromPool(/*bIsManualReset=*/false);
        DataAvailableEvent = FPlatformProcess::GetSynchEventFromPool(/*bIsManualReset=*/false);
        return (SpaceAvailableEvent != nullptr && DataAvailableEvent != nullptr);
    }

    void FRawFrameRingBuffer::Shutdown()
    {
        {
            FScopeLock Lock(&Mutex);
            bClosed = true;
            bAborted = true;
        }
        if (SpaceAvailableEvent)
        {
            SpaceAvailableEvent->Trigger();
            FPlatformProcess::ReturnSynchEventToPool(SpaceAvailableEvent);
            SpaceAvailableEvent = nullptr;
        }
        if (DataAvailableEvent)
        {
            DataAvailableEvent->Trigger();
            FPlatformProcess::ReturnSynchEventToPool(DataAvailableEvent);
            DataAvailableEvent = nullptr;
        }
        Slots.Reset();
        Capacity = 0;
        FrameByteCount = 0;
        Head = 0;
        Tail = 0;
        Count = 0;
    }

    FRawFrameRingBuffer::FFrameSlot* FRawFrameRingBuffer::AcquireWriteSlot(int32& OutBackpressureStallDelta)
    {
        OutBackpressureStallDelta = 0;
        while (true)
        {
            {
                FScopeLock Lock(&Mutex);
                if (bClosed || bAborted || Capacity <= 0)
                {
                    return nullptr;
                }
                if (Count < Capacity)
                {
                    return &Slots[Head];
                }
            }
            if (OutBackpressureStallDelta == 0)
            {
                OutBackpressureStallDelta = 1;
            }
            if (SpaceAvailableEvent)
            {
                SpaceAvailableEvent->Wait(PipeRingWaitSliceMs);
            }
        }
    }

    void FRawFrameRingBuffer::CommitWriteSlot()
    {
        {
            FScopeLock Lock(&Mutex);
            if (Capacity <= 0)
            {
                return;
            }
            Head = (Head + 1) % Capacity;
            ++Count;
        }
        if (DataAvailableEvent)
        {
            DataAvailableEvent->Trigger();
        }
    }

    FRawFrameRingBuffer::FFrameSlot* FRawFrameRingBuffer::AcquireReadSlot()
    {
        while (true)
        {
            {
                FScopeLock Lock(&Mutex);
                if (bAborted || Capacity <= 0)
                {
                    return nullptr;
                }
                if (Count > 0)
                {
                    return &Slots[Tail];
                }
                if (bClosed)
                {
                    return nullptr;
                }
            }
            if (DataAvailableEvent)
            {
                DataAvailableEvent->Wait(PipeRingWaitSliceMs);
            }
        }
    }

    void FRawFrameRingBuffer::ReleaseReadSlot()
    {
        {
            FScopeLock Lock(&Mutex);
            if (Capacity <= 0 || Count <= 0)
            {
                return;
            }
            Tail = (Tail + 1) % Capacity;
            --Count;
        }
        if (SpaceAvailableEvent)
        {
            SpaceAvailableEvent->Trigger();
        }
    }

    void FRawFrameRingBuffer::SignalEndOfStream()
    {
        {
            FScopeLock Lock(&Mutex);
            bClosed = true;
        }
        if (DataAvailableEvent)
        {
            DataAvailableEvent->Trigger();
        }
        if (SpaceAvailableEvent)
        {
            SpaceAvailableEvent->Trigger();
        }
    }

    void FRawFrameRingBuffer::SignalAbort()
    {
        {
            FScopeLock Lock(&Mutex);
            bAborted = true;
            bClosed = true;
        }
        if (DataAvailableEvent)
        {
            DataAvailableEvent->Trigger();
        }
        if (SpaceAvailableEvent)
        {
            SpaceAvailableEvent->Trigger();
        }
    }

    bool FRawFrameRingBuffer::IsAborted() const
    {
        FScopeLock Lock(const_cast<FCriticalSection*>(&Mutex));
        return bAborted;
    }

    // =========================================================================
    // FAsyncVideoPipeWriter
    // =========================================================================

    class FVideoPipeWriterRunnable final : public FRunnable
    {
    public:
        explicit FVideoPipeWriterRunnable(FAsyncVideoPipeWriter* InOwner)
            : Owner(InOwner)
        {
        }

        uint32 Run() override
        {
            return Owner ? Owner->RunWriterLoop() : 0u;
        }

    private:
        FAsyncVideoPipeWriter* Owner = nullptr;
    };

    FAsyncVideoPipeWriter::~FAsyncVideoPipeWriter()
    {
        if (bStarted)
        {
            FVideoCaptureStats DummyStats;
            FinishAndWait(DummyStats);
        }
    }

    bool FAsyncVideoPipeWriter::Start(
        const FString& InFfmpegPath,
        EVideoEncoderKind InEncoder,
        int32 InWidth,
        int32 InHeight,
        int32 InFps,
        const FString& InPresetOverride,
        int32 InQualityOverride,
        int32 InRingBufferSlots,
        const FString& InOutputPath)
    {
        if (bStarted || InWidth <= 0 || InHeight <= 0 || InOutputPath.IsEmpty())
        {
            FailureReason = TEXT("Invalid video pipe writer parameters");
            return false;
        }

        const FString ParentDir = FPaths::GetPath(InOutputPath);
        if (!ParentDir.IsEmpty())
        {
            IFileManager::Get().MakeDirectory(*ParentDir, true);
        }

        FfmpegPath = ResolveFfmpegExecutable(InFfmpegPath);
        if (!FPaths::FileExists(FfmpegPath))
        {
            FailureReason = FString::Printf(TEXT("ffmpeg executable not found: %s"), *FfmpegPath);
            return false;
        }

        const int64 FrameBytes64 = int64(InWidth) * int64(InHeight) * int64(BytesPerBgraPixel);
        if (FrameBytes64 <= 0 || FrameBytes64 > MAX_int32)
        {
            FailureReason = TEXT("Frame byte count out of supported int32 bounds");
            return false;
        }

        if (!RingBuffer.Initialize(InRingBufferSlots, int32(FrameBytes64)))
        {
            FailureReason = TEXT("Failed to allocate bounded raw-frame ring buffer");
            return false;
        }

        void* StdInReadChild = nullptr;
        void* StdErrWriteChild = nullptr;
        if (!FPlatformProcess::CreatePipe(StdInReadChild, StdInWritePipe, /*bWritePipeLocal=*/true))
        {
            FailureReason = TEXT("CreatePipe failed for ffmpeg stdin");
            RingBuffer.Shutdown();
            return false;
        }
        if (!FPlatformProcess::CreatePipe(StdErrReadPipe, StdErrWriteChild, /*bWritePipeLocal=*/false))
        {
            FailureReason = TEXT("CreatePipe failed for ffmpeg stderr");
            FPlatformProcess::ClosePipe(StdInReadChild, StdInWritePipe);
            StdInWritePipe = nullptr;
            RingBuffer.Shutdown();
            return false;
        }

        const FString Args = BuildFfmpegArgs(
            InEncoder, InWidth, InHeight, InFps, InPresetOverride, InQualityOverride, InOutputPath);

        uint32 Pid = 0;
        FfmpegProc = FPlatformProcess::CreateProc(
            *FfmpegPath,
            *Args,
            /*bLaunchDetached=*/false,
            /*bLaunchHidden=*/true,
            /*bLaunchReallyHidden=*/true,
            &Pid,
            /*PriorityModifier=*/0,
            nullptr,
            StdErrWriteChild,
            StdInReadChild,
            StdErrWriteChild);

        // Immediately close child-owned pipe ends in parent so EOF and broken-pipe propagate cleanly.
        FPlatformProcess::ClosePipe(StdInReadChild, StdErrWriteChild);
        StdInReadChild = nullptr;
        StdErrWriteChild = nullptr;

        if (!FfmpegProc.IsValid())
        {
            FailureReason = FString::Printf(TEXT("CreateProc failed launching ffmpeg (%s)"), *FfmpegPath);
            FPlatformProcess::ClosePipe(StdErrReadPipe, StdInWritePipe);
            StdErrReadPipe = nullptr;
            StdInWritePipe = nullptr;
            RingBuffer.Shutdown();
            return false;
        }

        OutputPath = InOutputPath;
        ActiveEncoder = InEncoder;
        StreamWidth = InWidth;
        StreamHeight = InHeight;
        StreamFps = FMath::Clamp(InFps, MinVideoFps, MaxVideoFps);
        bPipeFailed.Store(false);
        FramesWritten.Store(0);
        FfmpegExitCode.Store(-1);
        TotalPipeWriteMs = 0.0;
        CapturedStderr.Reset();
        FailureReason.Reset();

        Runnable = MakeUnique<FVideoPipeWriterRunnable>(this);
        WriterThread = FRunnableThread::Create(
            Runnable.Get(),
            TEXT("TourVideoPipeWriter"),
            /*InStackSize=*/0,
            TPri_Normal);

        if (!WriterThread)
        {
            FailureReason = TEXT("Failed to spawn TourVideoPipeWriter thread");
            FPlatformProcess::ClosePipe(StdErrReadPipe, StdInWritePipe);
            StdErrReadPipe = nullptr;
            StdInWritePipe = nullptr;
            FPlatformProcess::TerminateProc(FfmpegProc, true);
            FPlatformProcess::CloseProc(FfmpegProc);
            Runnable.Reset();
            RingBuffer.Shutdown();
            return false;
        }

        bStarted = true;
        UE_LOG(LogTemp, Display,
            TEXT("TOUR CAPTURE VIDEO PIPE started encoder=%s res=%dx%d fps=%d slots=%d out=%s"),
            VideoEncoderName(ActiveEncoder), StreamWidth, StreamHeight, StreamFps, RingBuffer.GetCapacity(), *OutputPath);
        return true;
    }

    FRawFrameRingBuffer::FFrameSlot* FAsyncVideoPipeWriter::AcquireFrameSlot(int32& OutBackpressureStallDelta)
    {
        OutBackpressureStallDelta = 0;
        if (!bStarted || bPipeFailed.Load())
        {
            return nullptr;
        }
        return RingBuffer.AcquireWriteSlot(OutBackpressureStallDelta);
    }

    void FAsyncVideoPipeWriter::CommitFrameSlot()
    {
        if (bStarted)
        {
            RingBuffer.CommitWriteSlot();
        }
    }

    void FAsyncVideoPipeWriter::DrainFfmpegStderr()
    {
        if (!StdErrReadPipe)
        {
            return;
        }
        const FString Chunk = FPlatformProcess::ReadPipe(StdErrReadPipe);
        if (!Chunk.IsEmpty())
        {
            AppendCappedStderr(CapturedStderr, Chunk);
        }
    }

    bool FAsyncVideoPipeWriter::WriteFrameBytesToPipe(const uint8* InData, int32 InByteCount)
    {
        int32 Offset = 0;
        while (Offset < InByteCount)
        {
            const int32 ChunkLen = FMath::Min(PipeWriteChunkBytes, InByteCount - Offset);
            int32 Written = 0;
            const bool bOk = FPlatformProcess::WritePipe(StdInWritePipe, InData + Offset, ChunkLen, &Written);
            if (!bOk || Written <= 0)
            {
                return false;
            }
            Offset += Written;
        }
        return true;
    }

    uint32 FAsyncVideoPipeWriter::RunWriterLoop()
    {
        const int32 ExpectedBytes = RingBuffer.GetFrameByteCount();
        while (FRawFrameRingBuffer::FFrameSlot* Slot = RingBuffer.AcquireReadSlot())
        {
            DrainFfmpegStderr();

            const double WriteStartSec = FPlatformTime::Seconds();
            bool bFrameOk = true;
            if (Slot->SourceFormat != PF_B8G8R8A8)
            {
                bFrameOk = ConvertSlotPixelsToBgraInPlace(
                    Slot->Bytes.GetData(), StreamWidth, StreamHeight, Slot->SourceFormat);
            }
            if (bFrameOk)
            {
                bFrameOk = WriteFrameBytesToPipe(Slot->Bytes.GetData(), ExpectedBytes);
            }
            TotalPipeWriteMs += (FPlatformTime::Seconds() - WriteStartSec) * 1000.0;

            RingBuffer.ReleaseReadSlot();

            if (!bFrameOk)
            {
                bPipeFailed.Store(true);
                FailureReason = TEXT("Failed writing raw frame to ffmpeg stdin pipe");
                RingBuffer.SignalAbort();
                break;
            }

            FramesWritten.IncrementExchange();
        }

        // Send clean EOF to ffmpeg stdin so NVENC/x264 flushes all buffered GOP/B-frames and writes moov atom.
        if (StdInWritePipe)
        {
            FPlatformProcess::ClosePipe(nullptr, StdInWritePipe);
            StdInWritePipe = nullptr;
        }

        if (FfmpegProc.IsValid())
        {
            const double WaitStartSec = FPlatformTime::Seconds();
            bool bTimedOut = false;
            while (FPlatformProcess::IsProcRunning(FfmpegProc))
            {
                DrainFfmpegStderr();
                if ((FPlatformTime::Seconds() - WaitStartSec) > FfmpegShutdownTimeoutSec)
                {
                    bTimedOut = true;
                    FailureReason = TEXT("Timed out waiting for ffmpeg to finalize MP4 after EOF");
                    FPlatformProcess::TerminateProc(FfmpegProc, true);
                    break;
                }
                FPlatformProcess::Sleep(FfmpegPollSleepSec);
            }
            DrainFfmpegStderr();

            int32 ReturnCode = -1;
            if (!bTimedOut && FPlatformProcess::GetProcReturnCode(FfmpegProc, &ReturnCode))
            {
                FfmpegExitCode.Store(ReturnCode);
            }
            if (bTimedOut || ReturnCode != 0)
            {
                bPipeFailed.Store(true);
                if (FailureReason.IsEmpty())
                {
                    FailureReason = FString::Printf(TEXT("ffmpeg exited with code %d"), ReturnCode);
                }
            }
            FPlatformProcess::CloseProc(FfmpegProc);
        }

        if (StdErrReadPipe)
        {
            FPlatformProcess::ClosePipe(StdErrReadPipe, nullptr);
            StdErrReadPipe = nullptr;
        }

        return 0u;
    }

    bool FAsyncVideoPipeWriter::FinishAndWait(FVideoCaptureStats& OutStats)
    {
        if (!bStarted)
        {
            return false;
        }

        RingBuffer.SignalEndOfStream();
        if (WriterThread)
        {
            WriterThread->WaitForCompletion();
            delete WriterThread;
            WriterThread = nullptr;
        }
        Runnable.Reset();
        RingBuffer.Shutdown();
        bStarted = false;

        const int64 FileBytes = FPaths::FileExists(OutputPath) ? IFileManager::Get().FileSize(*OutputPath) : 0;

        OutStats.EncoderUsed = ActiveEncoder;
        OutStats.OutputVideoPath = OutputPath;
        OutStats.Width = StreamWidth;
        OutStats.Height = StreamHeight;
        OutStats.Fps = StreamFps;
        OutStats.FramesWritten = FramesWritten.Load();
        OutStats.FfmpegExitCode = FfmpegExitCode.Load();
        OutStats.OutputFileBytes = FileBytes;
        OutStats.TotalPipeWriteMs = TotalPipeWriteMs;
        OutStats.bSucceeded = (!bPipeFailed.Load() && OutStats.FfmpegExitCode == 0 && FileBytes > 0);
        if (!OutStats.bSucceeded)
        {
            OutStats.LastError = FailureReason;
            if (!CapturedStderr.IsEmpty())
            {
                OutStats.LastError += FString::Printf(TEXT(" | ffmpeg stderr: %s"), *CapturedStderr.TrimStartAndEnd());
            }
        }
        else if (!CapturedStderr.IsEmpty())
        {
            UE_LOG(LogTemp, Display, TEXT("TOUR CAPTURE VIDEO PIPE ffmpeg stderr: %s"), *CapturedStderr.TrimStartAndEnd());
        }

        return OutStats.bSucceeded;
    }

    // =========================================================================
    // FAsyncVideoPipeCapturer
    // =========================================================================

    FAsyncVideoPipeCapturer::~FAsyncVideoPipeCapturer()
    {
        if (bInitialized)
        {
            Finalize();
        }
    }

    bool FAsyncVideoPipeCapturer::Initialize(const FVideoCaptureConfig& InConfig)
    {
        if (bInitialized || !InConfig.bEnabled || InConfig.OutputVideoPath.IsEmpty())
        {
            return false;
        }

        if (GUsingNullRHI || !FSlateApplication::IsInitialized() || !FSlateApplication::Get().GetRenderer())
        {
            UE_LOG(LogTemp, Warning, TEXT("TOUR CAPTURE VIDEO PIPE skipped (NullRHI or Slate renderer unavailable)."));
            return false;
        }

        Config = InConfig;
        ResolvedFfmpegPath = ResolveFfmpegExecutable(Config.FfmpegExecutablePath);
        if (!FPaths::FileExists(ResolvedFfmpegPath))
        {
            UE_LOG(LogTemp, Error, TEXT("TOUR CAPTURE VIDEO PIPE failed: ffmpeg not found (%s)."), *ResolvedFfmpegPath);
            return false;
        }

        FString ProbeDiag;
        ResolvedEncoder = ResolveEncoderKind(Config.CodecPreference, ResolvedFfmpegPath, ProbeDiag);

        CaptureStartWallSec = FPlatformTime::Seconds();
        FramesRequestedCount = 0;
        RenderThreadPendingFrames.Reset();
        RenderThreadTargetWindow = nullptr;
        ReadbackWriteIdx = 0;
        ReadbackReadIdx = 0;
        InFlightReadbacks = 0;
        FramesCapturedOnRt = 0;
        TotalBackpressureStalls = 0;
        TotalReadbackMsOnRt = 0.0;
        bWriterStartFailed = false;
        RtErrorMessage.Reset();

        BackBufferDelegateHandle = FSlateApplication::Get().GetRenderer()->OnBackBufferReadyToPresent().AddRaw(
            this, &FAsyncVideoPipeCapturer::OnBackBufferReadyToPresent_RenderThread);

        bInitialized = true;
        UE_LOG(LogTemp, Display,
            TEXT("TOUR CAPTURE VIDEO PIPE initialized encoder=%s fps=%d slots=%d maxFrames=%d out=%s ffmpeg=%s"),
            VideoEncoderName(ResolvedEncoder),
            Config.TargetFps,
            Config.RingBufferSlots,
            Config.MaxFrames,
            *Config.OutputVideoPath,
            *ResolvedFfmpegPath);
        return true;
    }

    void FAsyncVideoPipeCapturer::RequestCaptureFrame(int32 InFrameIndex, SWindow* InTargetWindow)
    {
        if (!bInitialized)
        {
            return;
        }
        ++FramesRequestedCount;
        ENQUEUE_RENDER_COMMAND(TourVideoPipe_RequestFrame)(
            [this, InFrameIndex, InTargetWindow](FRHICommandListImmediate& RHICmdList)
            {
                if (InTargetWindow)
                {
                    RenderThreadTargetWindow = InTargetWindow;
                }
                RenderThreadPendingFrames.Add(InFrameIndex);
            });
    }

    bool FAsyncVideoPipeCapturer::EnsureWriterStarted_RenderThread(int32 InWidth, int32 InHeight)
    {
        if (PipeWriter.IsRunning())
        {
            return true;
        }
        if (bWriterStartFailed)
        {
            return false;
        }

        const bool bOk = PipeWriter.Start(
            ResolvedFfmpegPath,
            ResolvedEncoder,
            InWidth,
            InHeight,
            Config.TargetFps,
            Config.EncoderPreset,
            Config.QualityValue,
            Config.RingBufferSlots,
            Config.OutputVideoPath);

        if (!bOk)
        {
            bWriterStartFailed = true;
            RtErrorMessage = TEXT("Failed to start async video pipe writer on first frame");
            UE_LOG(LogTemp, Error, TEXT("TOUR CAPTURE VIDEO PIPE error: %s"), *RtErrorMessage);
        }
        return bOk;
    }

    void FAsyncVideoPipeCapturer::HarvestOldestReadback_RenderThread()
    {
        if (InFlightReadbacks <= 0)
        {
            return;
        }

        FGpuReadbackSlot& Slot = ReadbackRing[ReadbackReadIdx];
        ReadbackReadIdx = (ReadbackReadIdx + 1) % GpuReadbackRingCount;
        --InFlightReadbacks;

        if (!Slot.bInFlight || !Slot.Readback)
        {
            Slot.bInFlight = false;
            return;
        }
        Slot.bInFlight = false;

        if (bWriterStartFailed || PipeWriter.HasFailed())
        {
            return;
        }

        const double LockStartSec = FPlatformTime::Seconds();
        int32 RowPitchInPixels = 0;
        int32 BufferHeight = 0;
        void* MappedData = Slot.Readback->Lock(RowPitchInPixels, &BufferHeight);

        if (MappedData && RowPitchInPixels > 0 && PipeWriter.IsRunning())
        {
            int32 StallDelta = 0;
            FRawFrameRingBuffer::FFrameSlot* RingSlot = PipeWriter.AcquireFrameSlot(StallDelta);
            TotalBackpressureStalls += StallDelta;

            if (RingSlot)
            {
                const int32 DstW = PipeWriter.GetWidth();
                const int32 DstH = PipeWriter.GetHeight();
                const int32 CopyW = FMath::Min(DstW, Slot.Width);
                const int32 CopyH = FMath::Min(DstH, Slot.Height);
                const int32 DstRowBytes = DstW * BytesPerBgraPixel;
                uint8* DstBytes = RingSlot->Bytes.GetData();

                if (CopyW < DstW || CopyH < DstH)
                {
                    FMemory::Memzero(DstBytes, SIZE_T(DstRowBytes) * SIZE_T(DstH));
                }

                const bool bIsFourByteDirect =
                    (Slot.Format == PF_B8G8R8A8 || Slot.Format == PF_R8G8B8A8 || Slot.Format == PF_A2B10G10R10);

                if (bIsFourByteDirect)
                {
                    const uint8* SrcBytes = static_cast<const uint8*>(MappedData);
                    const int32 SrcRowBytes = RowPitchInPixels * BytesPerBgraPixel;
                    const int32 CopyRowBytes = CopyW * BytesPerBgraPixel;
                    if (SrcRowBytes == DstRowBytes && CopyW == DstW && CopyH == DstH)
                    {
                        FMemory::Memcpy(DstBytes, SrcBytes, SIZE_T(DstRowBytes) * SIZE_T(DstH));
                    }
                    else
                    {
                        for (int32 Row = 0; Row < CopyH; ++Row)
                        {
                            FMemory::Memcpy(
                                DstBytes + SIZE_T(Row) * SIZE_T(DstRowBytes),
                                SrcBytes + SIZE_T(Row) * SIZE_T(SrcRowBytes),
                                SIZE_T(CopyRowBytes));
                        }
                    }
                    RingSlot->SourceFormat = Slot.Format;
                }
                else
                {
                    const uint32 BlockBytes = GPixelFormats[Slot.Format].BlockBytes;
                    const uint32 SrcPitchBytes = uint32(RowPitchInPixels) * BlockBytes;
                    ConvertRAWSurfaceDataToFColor(
                        Slot.Format,
                        uint32(CopyW),
                        uint32(CopyH),
                        static_cast<uint8*>(MappedData),
                        SrcPitchBytes,
                        reinterpret_cast<FColor*>(DstBytes),
                        FReadSurfaceDataFlags());
                    RingSlot->SourceFormat = PF_B8G8R8A8;
                }

                RingSlot->FrameIndex = Slot.FrameIndex;
                PipeWriter.CommitFrameSlot();
                ++FramesCapturedOnRt;
            }
        }

        Slot.Readback->Unlock();
        TotalReadbackMsOnRt += (FPlatformTime::Seconds() - LockStartSec) * 1000.0;
    }

    void FAsyncVideoPipeCapturer::OnBackBufferReadyToPresent_RenderThread(
        SWindow& InWindow,
        ISlateViewportProvider& InViewportProvider)
    {
        if (RenderThreadPendingFrames.IsEmpty())
        {
            return;
        }
        if (RenderThreadTargetWindow && &InWindow != RenderThreadTargetWindow)
        {
            return;
        }

        const int32 FrameIdx = RenderThreadPendingFrames[0];
        RenderThreadPendingFrames.RemoveAt(0, EAllowShrinking::No);

        if (bWriterStartFailed || PipeWriter.HasFailed())
        {
            return;
        }

        // Non-blockingly harvest any staging textures whose GPU DMA fence already completed.
        while (InFlightReadbacks > 0)
        {
            FGpuReadbackSlot& Oldest = ReadbackRing[ReadbackReadIdx];
            if (!Oldest.Readback || !Oldest.Readback->IsReady())
            {
                break;
            }
            HarvestOldestReadback_RenderThread();
        }

        // If all triple-buffered readbacks are still in flight, wait only on the oldest one.
        if (InFlightReadbacks >= GpuReadbackRingCount)
        {
            HarvestOldestReadback_RenderThread();
        }

        FRHITexture* BackBuffer = InViewportProvider.GetBackBufferResource();
        if (!BackBuffer)
        {
            return;
        }

        const int32 BackW = int32(BackBuffer->GetSizeX());
        const int32 BackH = int32(BackBuffer->GetSizeY());
        const EPixelFormat BackFmt = BackBuffer->GetFormat();
        if (BackW <= 0 || BackH <= 0)
        {
            return;
        }

        if (!EnsureWriterStarted_RenderThread(BackW, BackH))
        {
            return;
        }
        if (FramesCapturedOnRt == 0 && InFlightReadbacks == 0)
        {
            UE_LOG(LogTemp, Display,
                TEXT("TOUR CAPTURE VIDEO PIPE first backbuffer res=%dx%d format=%s"),
                BackW, BackH, GetPixelFormatString(BackFmt));
        }

        FGpuReadbackSlot& WriteSlot = ReadbackRing[ReadbackWriteIdx];
        if (!WriteSlot.Readback
            || WriteSlot.AllocatedWidth != BackW
            || WriteSlot.AllocatedHeight != BackH
            || WriteSlot.AllocatedFormat != BackFmt)
        {
            const FName ReadbackName(*FString::Printf(TEXT("TourVideoPipeReadback_%d"), ReadbackWriteIdx));
            WriteSlot.Readback = MakeUnique<FRHIGPUTextureReadback>(ReadbackName);
            WriteSlot.AllocatedWidth = BackW;
            WriteSlot.AllocatedHeight = BackH;
            WriteSlot.AllocatedFormat = BackFmt;
        }

        FRHICommandListImmediate& RHICmdList = FRHICommandListImmediate::Get();
        RHICmdList.Transition(FRHITransitionInfo(BackBuffer, ERHIAccess::Unknown, ERHIAccess::CopySrc));
        WriteSlot.Readback->EnqueueCopy(RHICmdList, BackBuffer);
        RHICmdList.Transition(FRHITransitionInfo(BackBuffer, ERHIAccess::CopySrc, ERHIAccess::SRVMask));

        WriteSlot.FrameIndex = FrameIdx;
        WriteSlot.Width = BackW;
        WriteSlot.Height = BackH;
        WriteSlot.Format = BackFmt;
        WriteSlot.bInFlight = true;

        ReadbackWriteIdx = (ReadbackWriteIdx + 1) % GpuReadbackRingCount;
        ++InFlightReadbacks;
    }

    void FAsyncVideoPipeCapturer::DrainAllReadbacks_RenderThread()
    {
        while (InFlightReadbacks > 0)
        {
            HarvestOldestReadback_RenderThread();
        }
        for (int32 Idx = 0; Idx < GpuReadbackRingCount; ++Idx)
        {
            ReadbackRing[Idx].Readback.Reset();
            ReadbackRing[Idx].bInFlight = false;
            ReadbackRing[Idx].AllocatedWidth = 0;
            ReadbackRing[Idx].AllocatedHeight = 0;
            ReadbackRing[Idx].AllocatedFormat = PF_Unknown;
        }
        RenderThreadPendingFrames.Reset();
    }

    FVideoCaptureStats FAsyncVideoPipeCapturer::Finalize()
    {
        FVideoCaptureStats Stats;
        Stats.EncoderUsed = ResolvedEncoder;
        Stats.OutputVideoPath = Config.OutputVideoPath;
        Stats.Fps = Config.TargetFps;
        Stats.FramesRequested = FramesRequestedCount;

        if (!bInitialized)
        {
            return Stats;
        }

        // First flush rendering commands so every already-rendered frame triggers OnBackBufferReadyToPresent.
        FlushRenderingCommands();

        // Unsubscribe from Slate present callback before draining final in-flight staging textures.
        if (BackBufferDelegateHandle.IsValid() && FSlateApplication::IsInitialized() && FSlateApplication::Get().GetRenderer())
        {
            FSlateApplication::Get().GetRenderer()->OnBackBufferReadyToPresent().Remove(BackBufferDelegateHandle);
        }
        BackBufferDelegateHandle.Reset();

        // Drain all remaining GPU readback textures in FIFO order and release staging RHI resources on RT.
        ENQUEUE_RENDER_COMMAND(TourVideoPipe_DrainReadbacks)(
            [this](FRHICommandListImmediate& RHICmdList)
            {
                DrainAllReadbacks_RenderThread();
            });
        FlushRenderingCommands();

        Stats.FramesCaptured = FramesCapturedOnRt;
        Stats.BackpressureStalls = TotalBackpressureStalls;
        Stats.TotalReadbackMs = TotalReadbackMsOnRt;

        if (PipeWriter.IsRunning())
        {
            PipeWriter.FinishAndWait(Stats);
        }
        else if (!RtErrorMessage.IsEmpty())
        {
            Stats.LastError = RtErrorMessage;
        }

        Stats.TotalWallSec = FMath::Max(0.0, FPlatformTime::Seconds() - CaptureStartWallSec);
        bInitialized = false;

        const double AvgReadbackMs = (Stats.FramesCaptured > 0)
            ? (Stats.TotalReadbackMs / double(Stats.FramesCaptured))
            : 0.0;
        const double AvgWallMs = (Stats.FramesWritten > 0)
            ? ((Stats.TotalWallSec * 1000.0) / double(Stats.FramesWritten))
            : 0.0;

        UE_LOG(LogTemp, Display,
            TEXT("TOUR CAPTURE VIDEO PIPE closed=%d encoder=%s path=%s res=%dx%d fps=%d framesRequested=%d framesCaptured=%d framesWritten=%d avgReadbackMs=%.2f avgWallMs=%.2f wallSec=%.2f stalls=%d bytes=%lld ffmpegExit=%d"),
            Stats.bSucceeded ? 1 : 0,
            VideoEncoderName(Stats.EncoderUsed),
            *Stats.OutputVideoPath,
            Stats.Width,
            Stats.Height,
            Stats.Fps,
            Stats.FramesRequested,
            Stats.FramesCaptured,
            Stats.FramesWritten,
            AvgReadbackMs,
            AvgWallMs,
            Stats.TotalWallSec,
            Stats.BackpressureStalls,
            static_cast<long long>(Stats.OutputFileBytes),
            Stats.FfmpegExitCode);

        if (!Stats.bSucceeded && !Stats.LastError.IsEmpty())
        {
            UE_LOG(LogTemp, Error, TEXT("TOUR CAPTURE VIDEO PIPE failure: %s"), *Stats.LastError);
        }

        return Stats;
    }
}
