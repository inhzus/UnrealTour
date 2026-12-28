#include "TourVideoPipeCapture.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/FileManager.h"
#include "HAL/Runnable.h"
#include "HAL/RunnableThread.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "RHISurfaceDataConversion.h"

namespace TourVideoPipeTestsInternal
{
    inline constexpr int32 SyntheticTestWidthPx = 128;
    inline constexpr int32 SyntheticTestHeightPx = 128;
    inline constexpr int32 SyntheticTestFps = 30;
    inline constexpr int32 SyntheticTestFrameCount = 15;
    inline constexpr int32 RingTestSlotCount = 4;
    inline constexpr int32 RingTestFrameCount = 24;
    inline constexpr int32 RingTestFrameBytes = 1024;

    class FRingConsumerRunnable final : public FRunnable
    {
    public:
        FRingConsumerRunnable(TourCapture::FRawFrameRingBuffer* InRing, TArray<int32>* InOutObservedIndices, bool* InOutPayloadOk)
            : Ring(InRing)
            , ObservedIndices(InOutObservedIndices)
            , bPayloadOk(InOutPayloadOk)
        {
        }

        uint32 Run() override
        {
            while (TourCapture::FRawFrameRingBuffer::FFrameSlot* Slot = Ring->AcquireReadSlot())
            {
                const int32 Idx = Slot->FrameIndex;
                ObservedIndices->Add(Idx);
                const uint8 ExpectedByte = uint8((Idx * 37 + 11) & 0xFF);
                for (int32 ByteIdx = 0; ByteIdx < Slot->Bytes.Num(); ++ByteIdx)
                {
                    if (Slot->Bytes[ByteIdx] != ExpectedByte)
                    {
                        *bPayloadOk = false;
                        break;
                    }
                }
                // Brief sleep to force producer backpressure on the 4-slot bounded ring.
                FPlatformProcess::Sleep(0.002f);
                Ring->ReleaseReadSlot();
            }
            return 0u;
        }

    private:
        TourCapture::FRawFrameRingBuffer* Ring = nullptr;
        TArray<int32>* ObservedIndices = nullptr;
        bool* bPayloadOk = nullptr;
    };
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourVideoPipeConfigAndCliTest,
    "UnrealTour.Capture.VideoPipeConfigAndCli",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourVideoPipeConfigAndCliTest::RunTest(const FString& Parameters)
{
    const FString ProjectDir = TEXT("C:/UnrealTourTestProj");

    // Disabled by default when -TourCaptureVideoOut= is omitted.
    {
        const TourCapture::FVideoCaptureConfig Cfg =
            TourCapture::ParseVideoCaptureConfigFromCmdLine(TEXT("-game -FPS=30 -TourCaptureMovieDir=Saved/Frames"), ProjectDir);
        TestFalse(TEXT("VideoPipe disabled when only legacy TourCaptureMovieDir is set"), Cfg.bEnabled);
        TestEqual(TEXT("TargetFps falls back to -FPS=30"), Cfg.TargetFps, 30);
    }

    // Full explicit CLI parse + clamping.
    {
        const TCHAR* Cmd = TEXT(
            "-game -FPS=30 -TourCaptureVideoOut=\"Saved/Showcase/raw.mp4\" "
            "-TourCaptureVideoCodec=h264_nvenc -TourCaptureVideoPreset=p4 "
            "-TourCaptureVideoCq=19 -TourCaptureRingSlots=6 -TourCaptureMaxFrames=180");
        const TourCapture::FVideoCaptureConfig Cfg =
            TourCapture::ParseVideoCaptureConfigFromCmdLine(Cmd, ProjectDir);
        TestTrue(TEXT("VideoPipe enabled"), Cfg.bEnabled);
        TestTrue(TEXT("Relative output path resolved under ProjectDir"),
            Cfg.OutputVideoPath.StartsWith(ProjectDir) && Cfg.OutputVideoPath.EndsWith(TEXT("Saved/Showcase/raw.mp4")));
        TestEqual(TEXT("Codec preference parsed as H264Nvenc"), Cfg.CodecPreference, TourCapture::EVideoCodecPreference::H264Nvenc);
        TestEqual(TEXT("Preset parsed as p4"), Cfg.EncoderPreset, FString(TEXT("p4")));
        TestEqual(TEXT("CQ parsed as 19"), Cfg.QualityValue, 19);
        TestEqual(TEXT("Ring slots parsed as 6"), Cfg.RingBufferSlots, 6);
        TestEqual(TEXT("MaxFrames parsed as 180"), Cfg.MaxFrames, 180);
    }

    // H.264 level calculation across 1080p@30, 4K@30, and 4K@60.
    TestEqual(TEXT("1080p@30 => L4.2"), TourCapture::ComputeH264Level(1920, 1080, 30), FString(TEXT("4.2")));
    TestEqual(TEXT("4K@30 => L5.1"), TourCapture::ComputeH264Level(3840, 2160, 30), FString(TEXT("5.1")));
    TestEqual(TEXT("4K@60 => L5.2"), TourCapture::ComputeH264Level(3840, 2160, 60), FString(TEXT("5.2")));

    // Verify exact NVENC CLI contract.
    {
        const FString NvencArgs = TourCapture::BuildFfmpegArgs(
            TourCapture::EVideoEncoderKind::H264Nvenc, 3840, 2160, 30, FString(), 0, TEXT("C:/out/test.mp4"));
        TestTrue(TEXT("NVENC rawvideo bgra pipe:0 input"),
            NvencArgs.Contains(TEXT("-f rawvideo -pix_fmt bgra -s 3840x2160 -r 30 -i pipe:0")));
        TestTrue(TEXT("NVENC exact encoder flags"),
            NvencArgs.Contains(TEXT("-c:v h264_nvenc -preset p4 -rc vbr -cq 19 -b:v 0 -pix_fmt yuv420p -profile:v high -level:v 5.1")));
        TestTrue(TEXT("NVENC UHD VBV bitrate cap"),
            NvencArgs.Contains(TEXT("-maxrate 24M -bufsize 48M")));
        TestTrue(TEXT("NVENC faststart flag"), NvencArgs.Contains(TEXT("-movflags +faststart")));
    }

    // Verify exact libx264 fallback CLI contract.
    {
        const FString X264Args = TourCapture::BuildFfmpegArgs(
            TourCapture::EVideoEncoderKind::LibX264, 3840, 2160, 30, FString(), 0, TEXT("C:/out/test.mp4"));
        TestTrue(TEXT("libx264 fallback exact flags"),
            X264Args.Contains(TEXT("-c:v libx264 -preset medium -crf 20 -pix_fmt yuv420p -profile:v high -level:v 5.1")));
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourVideoPipeRingAndPixelTest,
    "UnrealTour.Capture.RingBufferAndPixelConversion",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourVideoPipeRingAndPixelTest::RunTest(const FString& Parameters)
{
    using namespace TourVideoPipeTestsInternal;

    // 1. Bounded producer-consumer ring buffer stress test (24 frames through 4 slots).
    TourCapture::FRawFrameRingBuffer Ring;
    TestTrue(TEXT("RingBuffer initializes with 4 slots"), Ring.Initialize(RingTestSlotCount, RingTestFrameBytes));
    TestEqual(TEXT("RingBuffer capacity strictly bounded at 4"), Ring.GetCapacity(), RingTestSlotCount);

    TArray<int32> ObservedIndices;
    bool bPayloadOk = true;
    FRingConsumerRunnable ConsumerRunnable(&Ring, &ObservedIndices, &bPayloadOk);
    FRunnableThread* ConsumerThread = FRunnableThread::Create(&ConsumerRunnable, TEXT("TourRingTestConsumer"));
    TestNotNull(TEXT("Consumer thread started"), ConsumerThread);

    int32 TotalStalls = 0;
    for (int32 FrameIdx = 0; FrameIdx < RingTestFrameCount; ++FrameIdx)
    {
        int32 StallDelta = 0;
        TourCapture::FRawFrameRingBuffer::FFrameSlot* Slot = Ring.AcquireWriteSlot(StallDelta);
        TestNotNull(TEXT("Write slot acquired"), Slot);
        if (!Slot)
        {
            break;
        }
        TotalStalls += StallDelta;
        Slot->FrameIndex = FrameIdx;
        Slot->SourceFormat = PF_B8G8R8A8;
        const uint8 FillByte = uint8((FrameIdx * 37 + 11) & 0xFF);
        FMemory::Memset(Slot->Bytes.GetData(), FillByte, RingTestFrameBytes);
        Ring.CommitWriteSlot();
    }

    Ring.SignalEndOfStream();
    if (ConsumerThread)
    {
        ConsumerThread->WaitForCompletion();
        delete ConsumerThread;
        ConsumerThread = nullptr;
    }
    Ring.Shutdown();

    TestEqual(TEXT("Exact 24 frames received with zero drops"), ObservedIndices.Num(), RingTestFrameCount);
    TestTrue(TEXT("All frame payloads verified byte-exact"), bPayloadOk);
    TestTrue(TEXT("Backpressure engaged on bounded 4-slot ring"), TotalStalls > 0);
    for (int32 Idx = 0; Idx < FMath::Min(ObservedIndices.Num(), RingTestFrameCount); ++Idx)
    {
        TestEqual(TEXT("Strict FIFO frame order preserved"), ObservedIndices[Idx], Idx);
    }

    // 2. Pixel format conversions to canonical BGRA (FColor: B, G, R, A).
    {
        uint8 BgraPx[4] = { 10, 20, 30, 255 };
        TestTrue(TEXT("PF_B8G8R8A8 identity conversion"),
            TourCapture::ConvertSlotPixelsToBgraInPlace(BgraPx, 1, 1, PF_B8G8R8A8));
        TestEqual(TEXT("BGRA B preserved"), int32(BgraPx[0]), 10);
        TestEqual(TEXT("BGRA G preserved"), int32(BgraPx[1]), 20);
        TestEqual(TEXT("BGRA R preserved"), int32(BgraPx[2]), 30);
    }
    {
        uint8 RgbaPx[4] = { 200, 100, 50, 255 }; // R=200, G=100, B=50
        TestTrue(TEXT("PF_R8G8B8A8 to BGRA conversion"),
            TourCapture::ConvertSlotPixelsToBgraInPlace(RgbaPx, 1, 1, PF_R8G8B8A8));
        TestEqual(TEXT("RGBA->BGRA B=50"), int32(RgbaPx[0]), 50);
        TestEqual(TEXT("RGBA->BGRA G=100"), int32(RgbaPx[1]), 100);
        TestEqual(TEXT("RGBA->BGRA R=200"), int32(RgbaPx[2]), 200);
    }
    {
        FRHIR10G10B10A2 Raw10 = {};
        Raw10.R = 1023u;
        Raw10.G = 512u;
        Raw10.B = 0u;
        Raw10.A = 3u;
        uint8 Buf10[4] = {};
        FMemory::Memcpy(Buf10, &Raw10, 4);
        TestTrue(TEXT("PF_A2B10G10R10 to BGRA conversion"),
            TourCapture::ConvertSlotPixelsToBgraInPlace(Buf10, 1, 1, PF_A2B10G10R10));
        const FColor Expected = FColor::MakeRequantizeFrom1010102(1023u, 512u, 0u, 3u);
        const FColor* Actual = reinterpret_cast<const FColor*>(Buf10);
        TestEqual(TEXT("10-bit R matches"), int32(Actual->R), int32(Expected.R));
        TestEqual(TEXT("10-bit G matches"), int32(Actual->G), int32(Expected.G));
        TestEqual(TEXT("10-bit B matches"), int32(Actual->B), int32(Expected.B));
        TestEqual(TEXT("10-bit A matches"), int32(Actual->A), int32(Expected.A));
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourVideoPipeEndToEndSyntheticTest,
    "UnrealTour.Capture.AsyncPipeEndToEndSynthetic",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourVideoPipeEndToEndSyntheticTest::RunTest(const FString& Parameters)
{
    using namespace TourVideoPipeTestsInternal;

    // 1. Verify automatic fallback to libx264 when ffmpeg/NVENC probe cannot succeed.
    {
        FString ProbeDiag;
        const TourCapture::EVideoEncoderKind Fallback = TourCapture::ResolveEncoderKind(
            TourCapture::EVideoCodecPreference::Auto,
            TEXT("C:/NonExistentDir/missing_ffmpeg.exe"),
            ProbeDiag);
        TestEqual(TEXT("Unavailable NVENC falls back cleanly to LibX264"),
            Fallback, TourCapture::EVideoEncoderKind::LibX264);
        TestFalse(TEXT("Probe diagnostics reported on missing ffmpeg"), ProbeDiag.IsEmpty());
    }

    // 2. End-to-end synthetic pipe -> real ffmpeg (libx264, zero GPU load) -> valid MP4 on disk.
    const FString FfmpegExe = TourCapture::ResolveFfmpegExecutable(FString());
    TestTrue(TEXT("ffmpeg resolved on PATH"), FPaths::FileExists(FfmpegExe));
    if (!FPaths::FileExists(FfmpegExe))
    {
        return false;
    }

    const FString TempDir = FPaths::ProjectSavedDir() / TEXT("Temp");
    IFileManager::Get().MakeDirectory(*TempDir, true);
    const FString OutMp4 = TempDir / FString::Printf(TEXT("TourVideoPipeTest_%u.mp4"), FPlatformProcess::GetCurrentProcessId());
    IFileManager::Get().Delete(*OutMp4, false, true, true);

    TourCapture::FAsyncVideoPipeWriter Writer;
    const bool bStarted = Writer.Start(
        FfmpegExe,
        TourCapture::EVideoEncoderKind::LibX264,
        SyntheticTestWidthPx,
        SyntheticTestHeightPx,
        SyntheticTestFps,
        TEXT("ultrafast"),
        23,
        RingTestSlotCount,
        OutMp4);
    TestTrue(TEXT("Synthetic FAsyncVideoPipeWriter started"), bStarted);
    if (!bStarted)
    {
        return false;
    }

    for (int32 FrameIdx = 0; FrameIdx < SyntheticTestFrameCount; ++FrameIdx)
    {
        int32 StallDelta = 0;
        TourCapture::FRawFrameRingBuffer::FFrameSlot* Slot = Writer.AcquireFrameSlot(StallDelta);
        TestNotNull(TEXT("Acquired ring slot for synthetic frame"), Slot);
        if (!Slot)
        {
            break;
        }
        Slot->FrameIndex = FrameIdx;
        Slot->SourceFormat = PF_B8G8R8A8;
        FColor* Pixels = reinterpret_cast<FColor*>(Slot->Bytes.GetData());
        const uint8 Val = uint8((FrameIdx * 16) & 0xFF);
        for (int32 Y = 0; Y < SyntheticTestHeightPx; ++Y)
        {
            for (int32 X = 0; X < SyntheticTestWidthPx; ++X)
            {
                Pixels[Y * SyntheticTestWidthPx + X] = FColor(uint8((X + Val) & 0xFF), uint8((Y + Val) & 0xFF), Val, 255u);
            }
        }
        Writer.CommitFrameSlot();
    }

    TourCapture::FVideoCaptureStats Stats;
    const bool bFinished = Writer.FinishAndWait(Stats);
    TestTrue(TEXT("Synthetic pipe finished cleanly with EOF and exit 0"), bFinished);
    TestEqual(TEXT("Exact synthetic frame count written"), Stats.FramesWritten, SyntheticTestFrameCount);
    TestEqual(TEXT("ffmpeg exit code == 0"), Stats.FfmpegExitCode, 0);
    TestTrue(TEXT("Output MP4 file non-empty"), Stats.OutputFileBytes > 256);

    TArray<uint8> HeaderBytes;
    if (FFileHelper::LoadFileToArray(HeaderBytes, *OutMp4) && HeaderBytes.Num() >= 12)
    {
        const bool bHasFtyp = (HeaderBytes[4] == 'f' && HeaderBytes[5] == 't' && HeaderBytes[6] == 'y' && HeaderBytes[7] == 'p');
        TestTrue(TEXT("Output MP4 starts with ISO BMFF ftyp box"), bHasFtyp);
    }
    else
    {
        AddError(TEXT("Failed to read output MP4 header bytes"));
    }

    IFileManager::Get().Delete(*OutMp4, false, true, true);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourShowcasePipelineScriptContractTest,
    "UnrealTour.Capture.ShowcasePipelineScriptContract",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourShowcasePipelineScriptContractTest::RunTest(const FString& Parameters)
{
    const FString ScriptPath = FPaths::ProjectDir() / TEXT("Tools/PublishBuildShowcaseLap.ps1");
    FString ScriptText;
    TestTrue(TEXT("Tools/PublishBuildShowcaseLap.ps1 exists and loads"),
        FFileHelper::LoadFileToString(ScriptText, *ScriptPath));
    if (ScriptText.IsEmpty())
    {
        return false;
    }

    TestTrue(TEXT("Uses -TourCaptureVideoOut by default"), ScriptText.Contains(TEXT("-TourCaptureVideoOut=")));
    TestTrue(TEXT("Preserves legacy -TourCaptureMovieDir"), ScriptText.Contains(TEXT("-TourCaptureMovieDir=")));
    TestTrue(TEXT("Preserves -TourCaptureAudioWav sync"), ScriptText.Contains(TEXT("-TourCaptureAudioWav=")));
    TestTrue(TEXT("Preserves deterministic -UseFixedTimeStep"), ScriptText.Contains(TEXT("-UseFixedTimeStep")));
    TestTrue(TEXT("Uses -c:v copy fast remux"), ScriptText.Contains(TEXT("'-c:v', 'copy'")));
    TestTrue(TEXT("Supports h264_nvenc and libx264"), ScriptText.Contains(TEXT("h264_nvenc")) && ScriptText.Contains(TEXT("libx264")));
    TestTrue(TEXT("Preserves SampleFramesDir MP4 extraction"), ScriptText.Contains(TEXT("SampleFramesDir")));
    TestTrue(TEXT("Preserves GoogleDrive CloudId verification"), ScriptText.Contains(TEXT("CloudId")));
    TestTrue(TEXT("Preserves 8-state Weather passthrough"), ScriptText.Contains(TEXT("rain-to-dry")) && ScriptText.Contains(TEXT("-TourWeather=")));
    TestTrue(TEXT("Preserves Close Chase default camera"), ScriptText.Contains(TEXT("[string]$Camera = 'Close'")));
    TestTrue(TEXT("Preserves pure-GT3 8-car lineup"), ScriptText.Contains(TEXT("Build-ShowcaseGridSlots")));

    return true;
}

#endif
