#include "TourPerfOverlay.h"

#include "DynamicRHI.h"
#include "HAL/CriticalSection.h"
#include "HAL/Event.h"
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformTime.h"
#include "HAL/Runnable.h"
#include "HAL/RunnableThread.h"
#include "Misc/App.h"
#include "Misc/ScopeLock.h"
#include "RenderTimer.h"
#include "Templates/Atomic.h"

#if TOUR_WITH_NVIDIA
#include "StreamlineLibraryDLSSG.h"
#endif

#include <algorithm>

#if PLATFORM_WINDOWS
#include "Windows/AllowWindowsPlatformTypes.h"
#include <d3d12.h>
#include <dxgi1_4.h>
#include "Windows/HideWindowsPlatformTypes.h"
#endif

namespace TourPerf
{
namespace
{
    struct FHardwareSnapshot
    {
        float GpuUtilPercent = -1.0f;
        float VramUsedMb = -1.0f;
        float VramBudgetMb = -1.0f;
        EGpuUtilSource Source = EGpuUtilSource::None;
        bool bGpuUtilValid = false;
        bool bVramValid = false;
    };

    float SanitizeSubTimingMs(float Ms)
    {
        if (!FMath::IsFinite(Ms) || Ms < 0.0f) return 0.0f;
        return FMath::Clamp(Ms, 0.0f, 2000.0f);
    }

#if PLATFORM_WINDOWS
    // Dynamic NVML ABI declarations (loaded at runtime from nvml.dll; zero SDK compile/link dep).
    using FNvmlDevice = void*;
    struct FNvmlUtilization
    {
        unsigned int Gpu;
        unsigned int Memory;
    };
    struct FNvmlPciInfoV3
    {
        char BusIdLegacy[16];
        unsigned int Domain;
        unsigned int Bus;
        unsigned int Device;
        unsigned int PciDeviceId; // High 16 bits = PCI Device ID, low 16 bits = Vendor ID
        unsigned int PciSubSystemId;
        char BusId[32];
    };
    using FnNvmlInitV2 = int (*)(void);
    using FnNvmlShutdown = int (*)(void);
    using FnNvmlDeviceGetCountV2 = int (*)(unsigned int*);
    using FnNvmlDeviceGetHandleByIndexV2 = int (*)(unsigned int, FNvmlDevice*);
    using FnNvmlDeviceGetPciInfoV3 = int (*)(FNvmlDevice, FNvmlPciInfoV3*);
    using FnNvmlDeviceGetUtilizationRates = int (*)(FNvmlDevice, FNvmlUtilization*);

    // Dynamic PDH ABI declarations (loaded at runtime from pdh.dll; zero static link dep).
    using FPdhHandle = void*;
    constexpr uint32 PdhFmtDouble = 0x00000200u;
    constexpr uint32 PdhMoreData = 0x800007D2u;
    struct FPdhFmtCounterValue
    {
        uint32 CStatus;
        union
        {
            int32 LongValue;
            double DoubleValue;
            int64 LargeValue;
            const char* AnsiStringValue;
            const wchar_t* WideStringValue;
        };
    };
    struct FPdhFmtCounterValueItemW
    {
        wchar_t* SzName;
        FPdhFmtCounterValue FmtValue;
    };
    using FnPdhOpenQueryW = int32 (__stdcall*)(const wchar_t*, UPTRINT, FPdhHandle*);
    using FnPdhAddEnglishCounterW = int32 (__stdcall*)(FPdhHandle, const wchar_t*, UPTRINT, FPdhHandle*);
    using FnPdhCollectQueryData = int32 (__stdcall*)(FPdhHandle);
    using FnPdhGetFormattedCounterArrayW = int32 (__stdcall*)(FPdhHandle, uint32, uint32*, uint32*, FPdhFmtCounterValueItemW*);
    using FnPdhCloseQuery = int32 (__stdcall*)(FPdhHandle);

    bool TryGetD3D12AdapterLuid(LUID& OutLuid)
    {
        OutLuid = LUID{0, 0};
        if (!GDynamicRHI || RHIGetInterfaceType() != ERHIInterfaceType::D3D12)
        {
            return false;
        }
        ID3D12Device* Device = static_cast<ID3D12Device*>(GDynamicRHI->RHIGetNativeDevice());
        if (!Device)
        {
            return false;
        }
        OutLuid = Device->GetAdapterLuid();
        return (OutLuid.LowPart != 0 || OutLuid.HighPart != 0);
    }
#endif
} // namespace

void FormatUpscalingTag(const TourLookDev::FTourUpscalingState& State, TCHAR* OutBuf, int32 BufChars)
{
    if (!OutBuf || BufChars <= 0) return;
    OutBuf[0] = TEXT('\0');

    const int32 ScalePct = FMath::Clamp(FMath::RoundToInt(State.ScreenPercentage > 0.0f ? State.ScreenPercentage : 100.0f), 10, 200);
    int32 Written = 0;

    if (State.bActiveDlss)
    {
        const TCHAR* Tier = State.ResolvedMode == TourSettings::EUpscaler::DlssPerformance ? TEXT("DLSS P")
            : State.ResolvedMode == TourSettings::EUpscaler::DlssBalanced ? TEXT("DLSS B")
            : TEXT("DLSS Q");
        Written = FCString::Snprintf(OutBuf, BufChars, TEXT("%s"), Tier);
    }
    else if (State.bDynamicResolution)
    {
        if (State.DynamicResTargetFps >= 30.0f)
        {
            Written = FCString::Snprintf(OutBuf, BufChars, TEXT("TSR Dyn %dHz"), FMath::RoundToInt(State.DynamicResTargetFps));
        }
        else
        {
            Written = FCString::Snprintf(OutBuf, BufChars, TEXT("TSR Dyn %d%%"), ScalePct);
        }
    }
    else if (State.ResolvedMode == TourSettings::EUpscaler::TsrQuality)
    {
        Written = FCString::Snprintf(OutBuf, BufChars, TEXT("TSR Q %d%%"), ScalePct);
    }
    else if (State.ResolvedMode == TourSettings::EUpscaler::TsrBalanced)
    {
        Written = FCString::Snprintf(OutBuf, BufChars, TEXT("TSR B %d%%"), ScalePct);
    }
    else
    {
        Written = FCString::Snprintf(OutBuf, BufChars, TEXT("TSR %d%%"), ScalePct);
    }

    auto AppendPart = [&](const TCHAR* Part)
    {
        if (Written < 0 || Written >= BufChars - 1) return;
        const int32 Added = FCString::Snprintf(OutBuf + Written, BufChars - Written, TEXT(" \u00B7 %s"), Part);
        if (Added > 0) Written = FMath::Min(Written + Added, BufChars - 1);
    };

    if (State.bRayReconstruction)
    {
        AppendPart(TEXT("RR"));
    }
    if (State.bReflex)
    {
        AppendPart(TEXT("RFLX"));
    }
    if (State.FrameGenMultiplier >= 2 && State.FrameGenMultiplier <= 4)
    {
        TCHAR FgBuf[12];
        FCString::Snprintf(FgBuf, UE_ARRAY_COUNT(FgBuf), TEXT("FG %dx"), State.FrameGenMultiplier);
        AppendPart(FgBuf);
    }
    OutBuf[BufChars - 1] = TEXT('\0');
}

class FHardwareSamplerWorker final : public FRunnable
{
public:
#if PLATFORM_WINDOWS
    explicit FHardwareSamplerWorker(const LUID& InAdapterLuid, bool bInHasLuid)
        : AdapterLuid(InAdapterLuid)
        , bHasAdapterLuid(bInHasLuid)
#else
    FHardwareSamplerWorker()
#endif
    {
        WakeEvent = FPlatformProcess::GetSynchEventFromPool(false);
        Thread = FRunnableThread::Create(this, TEXT("TourPerfHardwareSampler"), 0, TPri_BelowNormal);
    }

    virtual ~FHardwareSamplerWorker() override
    {
        Stop();
        if (Thread)
        {
            Thread->WaitForCompletion();
            delete Thread;
            Thread = nullptr;
        }
        if (WakeEvent)
        {
            FPlatformProcess::ReturnSynchEventToPool(WakeEvent);
            WakeEvent = nullptr;
        }
    }

    virtual void Stop() override
    {
        bStopRequested.Store(true);
        if (WakeEvent)
        {
            WakeEvent->Trigger();
        }
    }

    bool TryReadSnapshot(FHardwareSnapshot& OutSnapshot) const
    {
        if (!SnapshotMutex.TryLock())
        {
            return false;
        }
        OutSnapshot = Snapshot;
        SnapshotMutex.Unlock();
        return true;
    }

    virtual uint32 Run() override
    {
#if PLATFORM_WINDOWS
        IDXGIFactory4* Factory4 = nullptr;
        IDXGIAdapter3* Adapter3 = nullptr;
        DXGI_ADAPTER_DESC1 AdapterDesc = {};
        bool bHaveAdapter = false;

        if (SUCCEEDED(CreateDXGIFactory1(IID_PPV_ARGS(&Factory4))) && Factory4)
        {
            if (bHasAdapterLuid)
            {
                if (SUCCEEDED(Factory4->EnumAdapterByLuid(AdapterLuid, IID_PPV_ARGS(&Adapter3))) && Adapter3)
                {
                    bHaveAdapter = SUCCEEDED(Adapter3->GetDesc1(&AdapterDesc));
                }
            }
            if (!bHaveAdapter)
            {
                // Fallback: enumerate adapters and match LUID if available, else pick first non-software adapter.
                IDXGIAdapter1* Candidate = nullptr;
                for (UINT Index = 0; Factory4->EnumAdapters1(Index, &Candidate) != DXGI_ERROR_NOT_FOUND; ++Index)
                {
                    DXGI_ADAPTER_DESC1 Desc = {};
                    if (SUCCEEDED(Candidate->GetDesc1(&Desc)))
                    {
                        const bool bMatchLuid = bHasAdapterLuid &&
                            Desc.AdapterLuid.LowPart == AdapterLuid.LowPart &&
                            Desc.AdapterLuid.HighPart == AdapterLuid.HighPart;
                        const bool bFallbackHardware = !bHasAdapterLuid && ((Desc.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) == 0);
                        if (bMatchLuid || bFallbackHardware)
                        {
                            if (SUCCEEDED(Candidate->QueryInterface(IID_PPV_ARGS(&Adapter3))) && Adapter3)
                            {
                                AdapterDesc = Desc;
                                bHaveAdapter = true;
                                Candidate->Release();
                                break;
                            }
                        }
                    }
                    Candidate->Release();
                    Candidate = nullptr;
                }
            }
        }

        // Priority 1: NVIDIA NVML when active adapter is NVIDIA (VendorId == 0x10DE).
        void* NvmlDll = nullptr;
        bool bNvmlInitialized = false;
        FNvmlDevice NvmlDev = nullptr;
        FnNvmlShutdown NvmlShutdownFn = nullptr;
        FnNvmlDeviceGetUtilizationRates NvmlGetUtilFn = nullptr;

        if (bHaveAdapter && AdapterDesc.VendorId == 0x10DEu)
        {
            NvmlDll = FPlatformProcess::GetDllHandle(TEXT("nvml.dll"));
            if (NvmlDll)
            {
                auto InitFn = reinterpret_cast<FnNvmlInitV2>(FPlatformProcess::GetDllExport(NvmlDll, TEXT("nvmlInit_v2")));
                NvmlShutdownFn = reinterpret_cast<FnNvmlShutdown>(FPlatformProcess::GetDllExport(NvmlDll, TEXT("nvmlShutdown")));
                auto CountFn = reinterpret_cast<FnNvmlDeviceGetCountV2>(FPlatformProcess::GetDllExport(NvmlDll, TEXT("nvmlDeviceGetCount_v2")));
                auto HandleFn = reinterpret_cast<FnNvmlDeviceGetHandleByIndexV2>(FPlatformProcess::GetDllExport(NvmlDll, TEXT("nvmlDeviceGetHandleByIndex_v2")));
                auto PciFn = reinterpret_cast<FnNvmlDeviceGetPciInfoV3>(FPlatformProcess::GetDllExport(NvmlDll, TEXT("nvmlDeviceGetPciInfo_v3")));
                if (!PciFn)
                {
                    PciFn = reinterpret_cast<FnNvmlDeviceGetPciInfoV3>(FPlatformProcess::GetDllExport(NvmlDll, TEXT("nvmlDeviceGetPciInfo_v2")));
                }
                NvmlGetUtilFn = reinterpret_cast<FnNvmlDeviceGetUtilizationRates>(FPlatformProcess::GetDllExport(NvmlDll, TEXT("nvmlDeviceGetUtilizationRates")));

                if (InitFn && NvmlShutdownFn && CountFn && HandleFn && NvmlGetUtilFn && InitFn() == 0)
                {
                    bNvmlInitialized = true;
                    unsigned int Count = 0;
                    if (CountFn(&Count) == 0 && Count > 0)
                    {
                        FNvmlDevice FallbackFirst = nullptr;
                        for (unsigned int Idx = 0; Idx < Count; ++Idx)
                        {
                            FNvmlDevice Cand = nullptr;
                            if (HandleFn(Idx, &Cand) != 0 || !Cand) continue;
                            if (Idx == 0) FallbackFirst = Cand;
                            if (PciFn)
                            {
                                FNvmlPciInfoV3 Pci = {};
                                if (PciFn(Cand, &Pci) == 0)
                                {
                                    const uint32 NvDeviceId = (Pci.PciDeviceId >> 16) & 0xFFFFu;
                                    if (NvDeviceId == AdapterDesc.DeviceId)
                                    {
                                        NvmlDev = Cand;
                                        break;
                                    }
                                }
                            }
                        }
                        if (!NvmlDev && Count == 1)
                        {
                            NvmlDev = FallbackFirst;
                        }
                    }
                }
                if (!NvmlDev)
                {
                    if (bNvmlInitialized && NvmlShutdownFn) NvmlShutdownFn();
                    bNvmlInitialized = false;
                    FPlatformProcess::FreeDllHandle(NvmlDll);
                    NvmlDll = nullptr;
                }
            }
        }

        // Priority 2: Windows PDH GPU Engine 3D filtered by Adapter LUID (non-NVIDIA or NVML fallback).
        void* PdhDll = nullptr;
        FPdhHandle PdhQuery = nullptr;
        FPdhHandle PdhCounter = nullptr;
        FnPdhCollectQueryData PdhCollectFn = nullptr;
        FnPdhGetFormattedCounterArrayW PdhGetArrayFn = nullptr;
        FnPdhCloseQuery PdhCloseFn = nullptr;
        bool bPdhPrimed = false;
        TArray<uint8> PdhScratch;

        if (!NvmlDev && bHaveAdapter)
        {
            PdhDll = FPlatformProcess::GetDllHandle(TEXT("pdh.dll"));
            if (PdhDll)
            {
                auto OpenFn = reinterpret_cast<FnPdhOpenQueryW>(FPlatformProcess::GetDllExport(PdhDll, TEXT("PdhOpenQueryW")));
                auto AddFn = reinterpret_cast<FnPdhAddEnglishCounterW>(FPlatformProcess::GetDllExport(PdhDll, TEXT("PdhAddEnglishCounterW")));
                PdhCollectFn = reinterpret_cast<FnPdhCollectQueryData>(FPlatformProcess::GetDllExport(PdhDll, TEXT("PdhCollectQueryData")));
                PdhGetArrayFn = reinterpret_cast<FnPdhGetFormattedCounterArrayW>(FPlatformProcess::GetDllExport(PdhDll, TEXT("PdhGetFormattedCounterArrayW")));
                PdhCloseFn = reinterpret_cast<FnPdhCloseQuery>(FPlatformProcess::GetDllExport(PdhDll, TEXT("PdhCloseQuery")));

                if (OpenFn && AddFn && PdhCollectFn && PdhGetArrayFn && PdhCloseFn && OpenFn(nullptr, 0, &PdhQuery) == 0)
                {
                    const FString CounterPath = FString::Printf(
                        TEXT("\\GPU Engine(*luid_0x%08X_0x%08X*engtype_3D)\\Utilization Percentage"),
                        uint32(AdapterDesc.AdapterLuid.HighPart), uint32(AdapterDesc.AdapterLuid.LowPart));
                    if (AddFn(PdhQuery, *CounterPath, 0, &PdhCounter) == 0 && PdhCollectFn(PdhQuery) == 0)
                    {
                        bPdhPrimed = true;
                    }
                    else
                    {
                        PdhCloseFn(PdhQuery);
                        PdhQuery = nullptr;
                        PdhCounter = nullptr;
                    }
                }
                if (!bPdhPrimed)
                {
                    FPlatformProcess::FreeDllHandle(PdhDll);
                    PdhDll = nullptr;
                }
            }
        }

        const EGpuUtilSource ActiveSource = NvmlDev ? EGpuUtilSource::Nvml
            : bPdhPrimed ? EGpuUtilSource::Pdh : EGpuUtilSource::None;
        UE_LOG(LogTemp, Display,
            TEXT("TOUR perf hardware sampler active source=%s vram=%d vendor=0x%04X device=0x%04X luid=0x%08X_0x%08X"),
            ActiveSource == EGpuUtilSource::Nvml ? TEXT("NVML") : ActiveSource == EGpuUtilSource::Pdh ? TEXT("PDH") : TEXT("None"),
            bHaveAdapter ? 1 : 0, uint32(AdapterDesc.VendorId), uint32(AdapterDesc.DeviceId),
            uint32(AdapterDesc.AdapterLuid.HighPart), uint32(AdapterDesc.AdapterLuid.LowPart));

        while (!bStopRequested.Load())
        {
            FHardwareSnapshot Local;
            Local.Source = ActiveSource;

            if (Adapter3)
            {
                DXGI_QUERY_VIDEO_MEMORY_INFO MemInfo = {};
                if (SUCCEEDED(Adapter3->QueryVideoMemoryInfo(0, DXGI_MEMORY_SEGMENT_GROUP_LOCAL, &MemInfo)))
                {
                    Local.VramUsedMb = float(double(MemInfo.CurrentUsage) / (1024.0 * 1024.0));
                    Local.VramBudgetMb = float(double(MemInfo.Budget) / (1024.0 * 1024.0));
                    Local.bVramValid = FMath::IsFinite(Local.VramUsedMb) && FMath::IsFinite(Local.VramBudgetMb) && Local.VramBudgetMb > 0.0f;
                }
            }

            if (NvmlDev && NvmlGetUtilFn)
            {
                FNvmlUtilization Util = {};
                if (NvmlGetUtilFn(NvmlDev, &Util) == 0)
                {
                    Local.GpuUtilPercent = FMath::Clamp(float(Util.Gpu), 0.0f, 100.0f);
                    Local.bGpuUtilValid = true;
                }
            }
            else if (bPdhPrimed && PdhQuery && PdhCounter && PdhCollectFn && PdhGetArrayFn)
            {
                if (PdhCollectFn(PdhQuery) == 0)
                {
                    uint32 BufSize = 0;
                    uint32 ItemCount = 0;
                    const uint32 SizeStatus = uint32(PdhGetArrayFn(PdhCounter, PdhFmtDouble, &BufSize, &ItemCount, nullptr));
                    if (SizeStatus == PdhMoreData && BufSize > 0 && ItemCount > 0)
                    {
                        if (PdhScratch.Num() < int32(BufSize))
                        {
                            PdhScratch.SetNumUninitialized(int32(BufSize));
                        }
                        auto* Items = reinterpret_cast<FPdhFmtCounterValueItemW*>(PdhScratch.GetData());
                        if (PdhGetArrayFn(PdhCounter, PdhFmtDouble, &BufSize, &ItemCount, Items) == 0)
                        {
                            double TotalUtil = 0.0;
                            for (uint32 I = 0; I < ItemCount; ++I)
                            {
                                if (Items[I].FmtValue.CStatus == 0 && FMath::IsFinite(Items[I].FmtValue.DoubleValue))
                                {
                                    TotalUtil += FMath::Max(0.0, Items[I].FmtValue.DoubleValue);
                                }
                            }
                            Local.GpuUtilPercent = FMath::Clamp(float(TotalUtil), 0.0f, 100.0f);
                            Local.bGpuUtilValid = true;
                        }
                    }
                }
            }

            {
                FScopeLock Lock(&SnapshotMutex);
                Snapshot = Local;
            }

            if (WakeEvent)
            {
                WakeEvent->Wait(500);
            }
            else
            {
                FPlatformProcess::Sleep(0.5f);
            }
        }

        if (PdhQuery && PdhCloseFn) PdhCloseFn(PdhQuery);
        if (PdhDll) FPlatformProcess::FreeDllHandle(PdhDll);
        if (bNvmlInitialized && NvmlShutdownFn) NvmlShutdownFn();
        if (NvmlDll) FPlatformProcess::FreeDllHandle(NvmlDll);
        if (Adapter3) Adapter3->Release();
        if (Factory4) Factory4->Release();
#endif
        return 0;
    }

private:
#if PLATFORM_WINDOWS
    LUID AdapterLuid = {0, 0};
    bool bHasAdapterLuid = false;
#endif
    FRunnableThread* Thread = nullptr;
    FEvent* WakeEvent = nullptr;
    TAtomic<bool> bStopRequested{false};
    mutable FCriticalSection SnapshotMutex;
    FHardwareSnapshot Snapshot;
};

FTourPerfOverlayCollector::FTourPerfOverlayCollector(bool bEnableHardwareWorker)
    : bAllowHardwareWorker(bEnableHardwareWorker)
{
}

FTourPerfOverlayCollector::~FTourPerfOverlayCollector()
{
    StopWorker();
}

void FTourPerfOverlayCollector::SetEnabled(bool bInEnabled)
{
    if (bEnabled == bInEnabled) return;
    bEnabled = bInEnabled;
    if (bEnabled)
    {
        StartWorkerIfNeeded();
    }
    else
    {
        StopWorker();
    }
}

void FTourPerfOverlayCollector::StartWorkerIfNeeded()
{
#if PLATFORM_WINDOWS
    if (!bAllowHardwareWorker || Worker || GUsingNullRHI || GIsAutomationTesting || !FApp::IsGame())
    {
        return;
    }
    LUID Luid = {0, 0};
    const bool bHasLuid = TryGetD3D12AdapterLuid(Luid);
    Worker = MakeUnique<FHardwareSamplerWorker>(Luid, bHasLuid);
#endif
}

void FTourPerfOverlayCollector::StopWorker()
{
    if (Worker)
    {
        Worker->Stop();
        Worker.Reset();
    }
}

void FTourPerfOverlayCollector::Reset()
{
    RingHead = 0;
    RingCount = 0;
    SumFrameMs = 0.0;
    SumGameThreadMs = 0.0;
    SumRenderThreadMs = 0.0;
    SumRhiThreadMs = 0.0;
    SumGpuTimeMs = 0.0;
    WindowSamples = 0;
    LastWallSec = 0.0;
    bHasLastWallSec = false;
    LastPublishSec = -1.0;
    Published = FTourPerfOverlayStats{};
}

void FTourPerfOverlayCollector::RecordFrameFromEngine(float FallbackDeltaSeconds)
{
    if (!bEnabled) return;

    const double NowSec = FPlatformTime::Seconds();
    float FrameMs = 0.0f;
    if (bHasLastWallSec)
    {
        FrameMs = float((NowSec - LastWallSec) * 1000.0);
    }
    else
    {
        FrameMs = FallbackDeltaSeconds * 1000.0f;
    }
    LastWallSec = NowSec;
    bHasLastWallSec = true;

    FFrameSampleInput Sample;
    Sample.WallTimeSec = NowSec;
    Sample.FrameTimeMs = FrameMs;
    Sample.GameThreadMs = FPlatformTime::ToMilliseconds(GGameThreadTime);
    Sample.RenderThreadMs = FPlatformTime::ToMilliseconds(GRenderThreadTime);
    Sample.RhiThreadMs = FPlatformTime::ToMilliseconds(GRHIThreadTime);
    Sample.GpuTimeMs = FPlatformTime::ToMilliseconds(RHIGetGPUFrameCycles(0));

    RecordSample(Sample, FTourLookDev::GetActiveUpscalingState());
}

void FTourPerfOverlayCollector::RecordSample(const FFrameSampleInput& Sample, const TourLookDev::FTourUpscalingState& Upscaling)
{
    if (!FMath::IsFinite(Sample.FrameTimeMs))
    {
        return;
    }
    const float ClampedFrameMs = FMath::Clamp(Sample.FrameTimeMs, 0.1f, 2000.0f);

    FrameRing[RingHead] = ClampedFrameMs;
    RingHead = (RingHead + 1) % RingCapacity;
    if (RingCount < RingCapacity) ++RingCount;

    SumFrameMs += double(ClampedFrameMs);
    SumGameThreadMs += double(SanitizeSubTimingMs(Sample.GameThreadMs));
    SumRenderThreadMs += double(SanitizeSubTimingMs(Sample.RenderThreadMs));
    SumRhiThreadMs += double(SanitizeSubTimingMs(Sample.RhiThreadMs));
    SumGpuTimeMs += double(SanitizeSubTimingMs(Sample.GpuTimeMs));
    ++WindowSamples;

    const bool bWarmupDone = (RingCount >= MinWarmupSamples);
    const bool bFirstPublish = bWarmupDone && !Published.bHasValidTiming;
    const bool bIntervalElapsed = bWarmupDone && LastPublishSec >= 0.0 &&
        (Sample.WallTimeSec - LastPublishSec) >= PublishIntervalSec;

    if (bFirstPublish || bIntervalElapsed)
    {
        PublishSnapshot(Sample.WallTimeSec, Upscaling);
    }
    else if (LastPublishSec < 0.0 && bWarmupDone)
    {
        PublishSnapshot(Sample.WallTimeSec, Upscaling);
    }
}

void FTourPerfOverlayCollector::PublishSnapshot(double WallTimeSec, const TourLookDev::FTourUpscalingState& Upscaling)
{
    if (RingCount <= 0 || WindowSamples <= 0) return;

    const float MeanFrameMs = float(SumFrameMs / double(WindowSamples));
    Published.FrameTimeMs = MeanFrameMs;
    Published.FpsSmoothed = 1000.0f / FMath::Max(MeanFrameMs, 0.1f);
    Published.GameThreadMs = float(SumGameThreadMs / double(WindowSamples));
    Published.RenderThreadMs = float(SumRenderThreadMs / double(WindowSamples));
    Published.RhiThreadMs = float(SumRhiThreadMs / double(WindowSamples));
    Published.GpuTimeMs = float(SumGpuTimeMs / double(WindowSamples));

    // Stack-only p99 calculation for 1% Low FPS (O(N), zero heap allocation).
    float Scratch[RingCapacity];
    FMemory::Memcpy(Scratch, FrameRing, sizeof(float) * size_t(RingCount));
    const int32 P99Index = FMath::Clamp(FMath::FloorToInt(0.99f * float(RingCount - 1)), 0, RingCount - 1);
    std::nth_element(Scratch, Scratch + P99Index, Scratch + RingCount);
    Published.FpsOnePercentLow = 1000.0f / FMath::Max(Scratch[P99Index], 0.1f);

    // Reset window accumulators for the next 333 ms publish window.
    SumFrameMs = 0.0;
    SumGameThreadMs = 0.0;
    SumRenderThreadMs = 0.0;
    SumRhiThreadMs = 0.0;
    SumGpuTimeMs = 0.0;
    WindowSamples = 0;

    // Active upscaler / Reflex / RR / FG metadata.
    Published.FrameGenMultiplier = Upscaling.FrameGenMultiplier;
    Published.ScreenPercentage = Upscaling.ScreenPercentage;
    FormatUpscalingTag(Upscaling, Published.ModeTag, UE_ARRAY_COUNT(Published.ModeTag));

    if (Upscaling.FrameGenMultiplier >= 2 && Upscaling.FrameGenMultiplier <= 4)
    {
        float OutputHz = 0.0f;
#if TOUR_WITH_NVIDIA
        if (!GUsingNullRHI && FApp::IsGame() && !GIsAutomationTesting)
        {
            int32 Presented = 0;
            UStreamlineLibraryDLSSG::GetDLSSGFrameTiming(OutputHz, Presented);
        }
#endif
        Published.OutputFpsEstimate = (FMath::IsFinite(OutputHz) && OutputHz > 0.0f)
            ? OutputHz
            : (Published.FpsSmoothed * float(Upscaling.FrameGenMultiplier));
    }
    else
    {
        Published.OutputFpsEstimate = 0.0f;
    }

    // Non-blocking hardware telemetry read (never stalls Game Thread).
    if (Worker)
    {
        FHardwareSnapshot Hw;
        if (Worker->TryReadSnapshot(Hw))
        {
            Published.GpuUtilPercent = Hw.bGpuUtilValid ? Hw.GpuUtilPercent : -1.0f;
            Published.VramUsedMb = Hw.bVramValid ? Hw.VramUsedMb : -1.0f;
            Published.VramBudgetMb = Hw.bVramValid ? Hw.VramBudgetMb : -1.0f;
            Published.GpuUtilSource = Hw.Source;
            Published.bGpuUtilValid = Hw.bGpuUtilValid;
            Published.bVramValid = Hw.bVramValid;
        }
    }
    else
    {
        Published.GpuUtilPercent = -1.0f;
        Published.VramUsedMb = -1.0f;
        Published.VramBudgetMb = -1.0f;
        Published.GpuUtilSource = EGpuUtilSource::None;
        Published.bGpuUtilValid = false;
        Published.bVramValid = false;
    }

    Published.bHasValidTiming = (RingCount >= MinWarmupSamples);
    Published.SampleCount = uint32(RingCount);
    Published.LastPublishWallSec = WallTimeSec;
    LastPublishSec = WallTimeSec;
}
} // namespace TourPerf
