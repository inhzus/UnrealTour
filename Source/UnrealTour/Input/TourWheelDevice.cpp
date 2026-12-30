#include "TourWheelDevice.h"
#include "HAL/CriticalSection.h"
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformTime.h"
#include "Misc/App.h"
#include "Misc/ScopeLock.h"

#if PLATFORM_WINDOWS
#include "Windows/AllowWindowsPlatformTypes.h"
#ifndef DIRECTINPUT_VERSION
#define DIRECTINPUT_VERSION 0x0800
#endif
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
#include <windows.h>
#include <dinput.h>
#include "Windows/HideWindowsPlatformTypes.h"
// Prevent Win32 wingdi.h macros from leaking into later unity-build TUs (e.g., Menu/TourSlate.cpp::RGB).
#ifdef RGB
#undef RGB
#endif
#endif

namespace
{
inline double FiniteOr(double Value, double Fallback)
{
    return FMath::IsFinite(Value) ? Value : Fallback;
}

bool ParseHex4AfterTag(const FString& UpperPath, const TCHAR* Tag, uint16& OutValue)
{
    const int32 Pos = UpperPath.Find(Tag, ESearchCase::CaseSensitive);
    if (Pos == INDEX_NONE)
    {
        return false;
    }
    const int32 Start = Pos + FCString::Strlen(Tag);
    if (Start + 4 > UpperPath.Len())
    {
        return false;
    }
    uint32 Parsed = 0u;
    for (int32 Offset = 0; Offset < 4; ++Offset)
    {
        const TCHAR Ch = UpperPath[Start + Offset];
        uint32 Nibble = 0u;
        if (Ch >= TEXT('0') && Ch <= TEXT('9'))
        {
            Nibble = static_cast<uint32>(Ch - TEXT('0'));
        }
        else if (Ch >= TEXT('A') && Ch <= TEXT('F'))
        {
            Nibble = static_cast<uint32>(10 + (Ch - TEXT('A')));
        }
        else
        {
            return false;
        }
        Parsed = (Parsed << 4u) | Nibble;
    }
    OutValue = static_cast<uint16>(Parsed & 0xFFFFu);
    return true;
}
} // namespace

bool ShouldEnableHardwareWheel(const FTourWheelEnvironment& Env)
{
    return Env.bIsManualDrive
        && !Env.bIsAutomationTesting
        && !Env.bIsUnattended
        && Env.bCanEverRender;
}

bool ShouldEnableHardwareWheel(bool bIsManualDrive)
{
    FTourWheelEnvironment Env;
    Env.bIsManualDrive = bIsManualDrive;
    Env.bIsAutomationTesting = GIsAutomationTesting;
    Env.bIsUnattended = FApp::IsUnattended();
    Env.bCanEverRender = FApp::CanEverRender();
    return ShouldEnableHardwareWheel(Env);
}

double ApplySoftFfbSaturation(double NormalizedForce, double Knee, double Slope)
{
    const double X = FiniteOr(NormalizedForce, 0.0);
    const double AbsX = FMath::Abs(X);
    const double SafeKnee = FMath::Clamp(FiniteOr(Knee, TourWheelConstants::SoftSatKnee), 0.1, 0.99);
    if (AbsX <= SafeKnee)
    {
        return X;
    }
    const double SafeSlope = FMath::Max(0.1, FiniteOr(Slope, TourWheelConstants::SoftSatSlope));
    const double Headroom = 1.0 - SafeKnee;
    const double Excess = AbsX - SafeKnee;
    const double Compressed = SafeKnee + Headroom * FMath::Tanh((Excess * SafeSlope) / Headroom);
    const double Sign = (X >= 0.0) ? 1.0 : -1.0;
    return Sign * FMath::Clamp(Compressed, 0.0, 1.0);
}

double EvaluateWheelFfbCommand(const FTourFfbSnapshot& Snap, double NowS,
    double WheelOmegaRadS, const FTourFfbWorkerConfig& Cfg, double& InOutWatchdogScale)
{
    if (Snap.bActive == 0)
    {
        InOutWatchdogScale = 0.0;
        return 0.0;
    }

    const double SafeNowS = FiniteOr(NowS, 0.0);
    const double SafeTimestampS = FiniteOr(Snap.TimestampS, SafeNowS);
    const double AgeS = FMath::Max(0.0, SafeNowS - SafeTimestampS);

    const double StaleS = FMath::Max(0.0, FiniteOr(Cfg.WatchdogStaleS, TourWheelConstants::WatchdogStaleS));
    const double DecayS = FMath::Max(1e-4, FiniteOr(Cfg.WatchdogDecayS, TourWheelConstants::WatchdogDecayS));

    if (AgeS <= StaleS)
    {
        InOutWatchdogScale = 1.0;
    }
    else
    {
        const double StaleElapsedS = AgeS - StaleS;
        InOutWatchdogScale = FMath::Clamp(1.0 - (StaleElapsedS / DecayS), 0.0, 1.0);
    }

    if (InOutWatchdogScale <= 0.0)
    {
        return 0.0;
    }

    const double PeakNm = FMath::Max(
        TourWheelConstants::MinPeakTorqueNm,
        FiniteOr(static_cast<double>(Snap.FfbPeakTorqueNm), TourFfbConstants::DefaultFfbPeakTorqueNm));

    const double KerbTauS = FiniteOr(Cfg.KerbDecayTauS, TourWheelConstants::KerbDecayTauS);
    const double KerbDecay = (KerbTauS > 1e-6) ? FMath::Exp(-AgeS / KerbTauS) : 1.0;

    const double CollisionTauS = FiniteOr(Cfg.CollisionDecayTauS, TourWheelConstants::CollisionDecayTauS);
    const double CollisionDecay = (CollisionTauS > 1e-6) ? FMath::Exp(-AgeS / CollisionTauS) : 1.0;
    const double RawCollisionNm = FMath::Clamp(
        FiniteOr(static_cast<double>(Snap.CollisionTorqueNm), 0.0),
        -TourWheelConstants::CollisionTorqueMaxNm,
        TourWheelConstants::CollisionTorqueMaxNm);

    const double RoadDetailGain = FMath::Clamp(
        FiniteOr(static_cast<double>(Snap.RoadDetailGain), static_cast<double>(TourFfbConstants::DefaultFfbRoadDetailGain)),
        0.0,
        TourWheelConstants::MaxFfbRoadDetailGain);

    const double SteeringTorqueNm = FiniteOr(static_cast<double>(Snap.SteeringWheelTorqueNm), 0.0);
    const double KerbTorqueNm = FiniteOr(static_cast<double>(Snap.KerbImpulseNm), 0.0) * KerbDecay;
    const double SurfaceTextureNm = FiniteOr(static_cast<double>(Snap.SurfaceTextureNm), 0.0);
    const double WheelModalNm = FiniteOr(static_cast<double>(Snap.WheelModalNm), 0.0);
    const double AbsTorqueNm = FiniteOr(static_cast<double>(Snap.AbsPulseNm), 0.0);
    const double CollisionTorqueNm = RawCollisionNm * CollisionDecay;
    const double TotalTorqueNm = SteeringTorqueNm + WheelModalNm
        + RoadDetailGain * (KerbTorqueNm + SurfaceTextureNm)
        + AbsTorqueNm + CollisionTorqueNm;
    const double BaseNorm = TotalTorqueNm / PeakNm;

    const double Damping = FMath::Clamp(
        FiniteOr(static_cast<double>(Snap.Damping), 0.0),
        0.0,
        TourWheelConstants::MaxFfbDamping);
    const double DampingRefRadS = FMath::Max(
        1e-3,
        FiniteOr(Cfg.DampingRefRadS, TourWheelConstants::DampingRefRadS));
    const double Omega = FiniteOr(WheelOmegaRadS, 0.0);
    const double DampNorm = -Damping * (Omega / DampingRefRadS);

    const double Gain = FMath::Clamp(
        FiniteOr(static_cast<double>(Snap.Gain), static_cast<double>(TourFfbConstants::DefaultFfbGain)),
        0.0,
        TourWheelConstants::MaxFfbGain);
    const double Polarity = (Snap.bInvert != 0) ? -1.0 : 1.0;

    // Physics 2.1 Pillar 4 (P3): Gain-staged soft saturation.
    // - For Gain > 1.0, apply Gain BEFORE ApplySoftFfbSaturation so boosting FFB up to 150%
    //   compresses peaks smoothly inside [SoftSatKnee, 1.0] instead of flat-top hard clipping.
    // - For Gain <= 1.0, saturate normalized torque then scale by Gain so reduced DD gain
    //   preserves an absolute wrist-safety ceiling (<= Gain) even under extreme spikes.
    const double RawNorm = BaseNorm + DampNorm;
    const double Shaped = (Gain > 1.0)
        ? ApplySoftFfbSaturation(RawNorm * Gain, Cfg.SoftSatKnee, Cfg.SoftSatSlope)
        : (ApplySoftFfbSaturation(RawNorm, Cfg.SoftSatKnee, Cfg.SoftSatSlope) * Gain);

    return FMath::Clamp(Shaped * Polarity * InOutWatchdogScale, -1.0, 1.0);
}

double NormalizeSteerAxis(int32 RawCount)
{
    return FMath::Clamp(
        static_cast<double>(RawCount) / static_cast<double>(TourWheelConstants::DirectInputSteerAxisMax),
        -1.0,
        1.0);
}

double SteeringWheelAngleRadFromNorm(double SteerNorm, double WheelRotationDeg)
{
    const double Norm = FMath::Clamp(FiniteOr(SteerNorm, 0.0), -1.0, 1.0);
    const double RotDeg = FMath::Clamp(
        FiniteOr(WheelRotationDeg, TourWheelConstants::DefaultWheelRotationDeg),
        TourWheelConstants::MinWheelRotationDeg,
        TourWheelConstants::MaxWheelRotationDeg);
    return Norm * 0.5 * FMath::DegreesToRadians(RotDeg);
}

double RoadWheelAngleRadFromNorm(double SteerNorm, double WheelRotationDeg,
    double SteeringRatio, double MaxRoadWheelRad)
{
    const double WheelRad = SteeringWheelAngleRadFromNorm(SteerNorm, WheelRotationDeg);
    const double SafeRatio = FMath::Max(0.5, FiniteOr(SteeringRatio, 13.5));
    const double SafeMaxRad = FMath::Max(0.05, FMath::Abs(FiniteOr(MaxRoadWheelRad, 0.55)));
    return FMath::Clamp(WheelRad / SafeRatio, -SafeMaxRad, SafeMaxRad);
}

double NormalizePedalAxis(int32 RawCount, bool bInverted, double Deadzone)
{
    const double Clamped = FMath::Clamp(
        static_cast<double>(RawCount) / static_cast<double>(TourWheelConstants::DirectInputPedalAxisMax),
        0.0,
        1.0);
    const double Linear = bInverted ? (1.0 - Clamped) : Clamped;
    const double Dz = FMath::Clamp(FiniteOr(Deadzone, TourWheelConstants::DefaultPedalDeadzone), 0.0, 0.25);
    if (Linear <= Dz)
    {
        return 0.0;
    }
    return FMath::Clamp((Linear - Dz) / (1.0 - Dz), 0.0, 1.0);
}

double FTourPedalAutoCal::ObserveAndNormalize(int32 RawCount, double Deadzone)
{
    if (!bCalibrated)
    {
        if (RawCount > TourWheelConstants::PedalInvertedRestThreshold)
        {
            bInverted = true;
            bCalibrated = true;
        }
        else if (RawCount < TourWheelConstants::PedalNonInvertedRestThreshold)
        {
            bInverted = false;
            bCalibrated = true;
        }
    }
    return NormalizePedalAxis(RawCount, bInverted, Deadzone);
}

int32 ForceToDirectInputMagnitude(double NormalizedForce)
{
    const double Clamped = FMath::Clamp(FiniteOr(NormalizedForce, 0.0), -1.0, 1.0);
    return FMath::Clamp(
        FMath::RoundToInt(Clamped * static_cast<double>(TourWheelConstants::DirectInputForceMax)),
        -TourWheelConstants::DirectInputForceMax,
        TourWheelConstants::DirectInputForceMax);
}

bool IsXInputDevicePath(const TCHAR* DevicePath, uint32& OutVidPid)
{
    OutVidPid = 0u;
    if (!DevicePath || DevicePath[0] == TEXT('\0'))
    {
        return false;
    }
    const FString UpperPath = FString(DevicePath).ToUpper();
    if (!UpperPath.Contains(TEXT("IG_"), ESearchCase::CaseSensitive))
    {
        return false;
    }
    uint16 Vid = 0u;
    uint16 Pid = 0u;
    if (ParseHex4AfterTag(UpperPath, TEXT("VID_"), Vid)
        && ParseHex4AfterTag(UpperPath, TEXT("PID_"), Pid))
    {
        OutVidPid = (static_cast<uint32>(Pid) << 16u) | static_cast<uint32>(Vid);
    }
    return true;
}

// ============================================================================
// FTourFfbWorker (400 Hz / 2.5 ms High-Resolution Waitable Timer Runnable)
// ============================================================================

FTourFfbWorker::FTourFfbWorker(TSharedRef<FTourFfbChannel> InChannel, ITourFfbSink* InSink,
    const FTourFfbWorkerConfig& InConfig)
    : Channel(MoveTemp(InChannel))
    , Sink(InSink)
    , Config(InConfig)
{
}

FTourFfbWorker::~FTourFfbWorker()
{
    StopAndJoin();
}

void FTourFfbWorker::Start()
{
    if (Thread != nullptr)
    {
        return;
    }
    bStopRequested.store(false, std::memory_order_release);
    TickCount.store(0ull, std::memory_order_relaxed);
    Thread = FRunnableThread::Create(
        this,
        TEXT("TourFfbWorker"),
        0,
        TPri_AboveNormal);
}

void FTourFfbWorker::StopAndJoin()
{
    bStopRequested.store(true, std::memory_order_release);
    if (Thread != nullptr)
    {
        Thread->WaitForCompletion();
        delete Thread;
        Thread = nullptr;
    }
    bRunning.store(false, std::memory_order_release);
}

uint32 FTourFfbWorker::Run()
{
    bRunning.store(true, std::memory_order_release);

    const double RateHz = FMath::Clamp(
        FiniteOr(Config.UpdateRateHz, TourWheelConstants::DefaultUpdateRateHz),
        TourWheelConstants::MinUpdateRateHz,
        TourWheelConstants::MaxUpdateRateHz);
    const double PeriodS = 1.0 / RateHz;

#if PLATFORM_WINDOWS
    HANDLE WaitTimer = ::CreateWaitableTimerExW(
        nullptr,
        nullptr,
        CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
        TIMER_ALL_ACCESS);
    if (WaitTimer == nullptr)
    {
        // Clean fallback on older Windows builds without high-resolution waitable timers.
        WaitTimer = ::CreateWaitableTimerW(nullptr, 1, nullptr);
    }
#endif

    FTourFfbSnapshot CachedSnap{};
    bool bHasSnapshot = false;
    double WatchdogScale = 0.0;
    double NextTickS = FPlatformTime::Seconds() + PeriodS;

    while (!bStopRequested.load(std::memory_order_acquire))
    {
        const double NowS = FPlatformTime::Seconds();

        FTourFfbSnapshot LatestSnap{};
        if (Channel->ReadLatest(LatestSnap))
        {
            CachedSnap = LatestSnap;
            bHasSnapshot = true;
        }

        if (Sink != nullptr && Sink->IsConnected())
        {
            double Command = 0.0;
            if (bHasSnapshot)
            {
                const double OmegaRadS = Sink->GetWheelAngularVelocityRadS();
                Command = EvaluateWheelFfbCommand(CachedSnap, NowS, OmegaRadS, Config, WatchdogScale);
            }
            Sink->SetConstantForce(Command);
        }

        TickCount.fetch_add(1ull, std::memory_order_relaxed);

        const double AfterWorkS = FPlatformTime::Seconds();
        const double RemainingS = NextTickS - AfterWorkS;
        if (RemainingS > 0.0001)
        {
#if PLATFORM_WINDOWS
            if (WaitTimer != nullptr)
            {
                LARGE_INTEGER DueTime{};
                DueTime.QuadPart = -static_cast<LONGLONG>(
                    RemainingS * TourWheelConstants::WaitableTimerTicksPerSecond);
                if (DueTime.QuadPart < 0 && ::SetWaitableTimer(WaitTimer, &DueTime, 0, nullptr, nullptr, 0))
                {
                    const DWORD TimeoutMs = static_cast<DWORD>(FMath::Max(1.0, RemainingS * 1000.0 + 10.0));
                    ::WaitForSingleObject(WaitTimer, TimeoutMs);
                }
                else
                {
                    FPlatformProcess::SleepNoStats(static_cast<float>(RemainingS));
                }
            }
            else
            {
                FPlatformProcess::SleepNoStats(static_cast<float>(RemainingS));
            }
#else
            FPlatformProcess::SleepNoStats(static_cast<float>(RemainingS));
#endif
        }

        const double WakeS = FPlatformTime::Seconds();
        NextTickS += PeriodS;
        if (NextTickS < WakeS - PeriodS)
        {
            // Prevent catch-up spin after a debugger break or OS suspend.
            NextTickS = WakeS + PeriodS;
        }
    }

    // Always leave hardware at zero torque on clean shutdown.
    if (Sink != nullptr && Sink->IsConnected())
    {
        Sink->SetConstantForce(0.0);
    }

#if PLATFORM_WINDOWS
    if (WaitTimer != nullptr)
    {
        ::CloseHandle(WaitTimer);
        WaitTimer = nullptr;
    }
#endif

    bRunning.store(false, std::memory_order_release);
    return 0u;
}

// ============================================================================
// FTourWheelDevice (Windows DirectInput8 Hardware Steering Wheel Pipeline)
// ============================================================================

struct FTourWheelDevice::FImpl
{
    FCriticalSection Mutex;
    FTourWheelAxisConfig AxisConfig;
    FTourPedalAutoCal ThrottleCal;
    FTourPedalAutoCal BrakeCal;
    FTourPedalAutoCal ClutchCal;

    double LastPollTimeS = 0.0;
    double LastAngleRad = 0.0;
    bool bHasLastAngle = false;
    double LastReacquireAttemptS = 0.0;
    int32 ConsecutiveLostPolls = 0;
    int32 LastSentMagnitude = 0;
    bool bHasSentMagnitude = false;

#if PLATFORM_WINDOWS
    IDirectInput8W* DirectInput = nullptr;
    IDirectInputDevice8W* Device = nullptr;
    IDirectInputEffect* ConstantForceEffect = nullptr;
    FString DeviceName;

    static TSet<uint32> BuildXInputVidPidSet()
    {
        TSet<uint32> Result;
        UINT DeviceCount = 0u;
        if (::GetRawInputDeviceList(nullptr, &DeviceCount, sizeof(RAWINPUTDEVICELIST)) != 0u || DeviceCount == 0u)
        {
            return Result;
        }
        TArray<RAWINPUTDEVICELIST> List;
        List.SetNumUninitialized(static_cast<int32>(DeviceCount));
        if (::GetRawInputDeviceList(List.GetData(), &DeviceCount, sizeof(RAWINPUTDEVICELIST)) == static_cast<UINT>(-1))
        {
            return Result;
        }
        for (UINT Index = 0u; Index < DeviceCount; ++Index)
        {
            if (List[Index].dwType != RIM_TYPEHID)
            {
                continue;
            }
            UINT NameChars = 0u;
            if (::GetRawInputDeviceInfoW(List[Index].hDevice, RIDI_DEVICENAME, nullptr, &NameChars) != 0u
                || NameChars == 0u)
            {
                continue;
            }
            TArray<WCHAR> NameBuf;
            NameBuf.SetNumZeroed(static_cast<int32>(NameChars) + 1);
            if (::GetRawInputDeviceInfoW(List[Index].hDevice, RIDI_DEVICENAME, NameBuf.GetData(), &NameChars)
                == static_cast<UINT>(-1))
            {
                continue;
            }
            uint32 VidPid = 0u;
            if (IsXInputDevicePath(NameBuf.GetData(), VidPid) && VidPid != 0u)
            {
                Result.Add(VidPid);
            }
        }
        return Result;
    }

    struct FEnumContext
    {
        IDirectInput8W* DirectInput = nullptr;
        const TSet<uint32>* XInputVidPids = nullptr;
        IDirectInputDevice8W* ChosenDevice = nullptr;
        FString ChosenName;
    };

    static BOOL CALLBACK EnumFfbDevicesCallback(LPCDIDEVICEINSTANCEW Instance, LPVOID Ref)
    {
        if (Instance == nullptr || Ref == nullptr)
        {
            return DIENUM_CONTINUE;
        }
        FEnumContext* Ctx = static_cast<FEnumContext*>(Ref);
        // Filter out XInput gamepads so Xbox controllers remain on UE's XInput haptics path.
        if (Ctx->XInputVidPids != nullptr && Ctx->XInputVidPids->Contains(static_cast<uint32>(Instance->guidProduct.Data1)))
        {
            return DIENUM_CONTINUE;
        }
        IDirectInputDevice8W* Candidate = nullptr;
        if (SUCCEEDED(Ctx->DirectInput->CreateDevice(Instance->guidInstance, &Candidate, nullptr))
            && Candidate != nullptr)
        {
            Ctx->ChosenDevice = Candidate;
            Ctx->ChosenName = FString(Instance->tszProductName);
            return DIENUM_STOP;
        }
        return DIENUM_CONTINUE;
    }

    static void ConfigureAxisRange(IDirectInputDevice8W* Dev, DWORD Offset, LONG MinVal, LONG MaxVal)
    {
        DIPROPRANGE Range{};
        Range.diph.dwSize = sizeof(DIPROPRANGE);
        Range.diph.dwHeaderSize = sizeof(DIPROPHEADER);
        Range.diph.dwHow = DIPH_BYOFFSET;
        Range.diph.dwObj = Offset;
        Range.lMin = MinVal;
        Range.lMax = MaxVal;
        Dev->SetProperty(DIPROP_RANGE, &Range.diph);
    }

    bool TryReacquireLocked(double NowS, std::atomic<bool>& OutConnected)
    {
        if (Device == nullptr)
        {
            OutConnected.store(false, std::memory_order_release);
            return false;
        }
        if ((NowS - LastReacquireAttemptS) < TourWheelConstants::ReacquireRetryIntervalS)
        {
            return false;
        }
        LastReacquireAttemptS = NowS;
        const HRESULT Hr = Device->Acquire();
        if (SUCCEEDED(Hr))
        {
            ConsecutiveLostPolls = 0;
            if (ConstantForceEffect != nullptr)
            {
                ConstantForceEffect->Start(1u, 0u);
            }
            return true;
        }
        ++ConsecutiveLostPolls;
        if (Hr == DIERR_UNPLUGGED || ConsecutiveLostPolls >= TourWheelConstants::MaxConsecutiveLostPolls)
        {
            UE_LOG(LogTemp, Warning, TEXT("TOUR WHEEL disconnected (hr=0x%08X); falling back to keyboard/gamepad"),
                static_cast<uint32>(Hr));
            OutConnected.store(false, std::memory_order_release);
        }
        return false;
    }

    void ReleaseComResourcesLocked()
    {
        // Strict reverse-order COM teardown: Effect -> Device -> DI8.
        if (ConstantForceEffect != nullptr)
        {
            DICONSTANTFORCE ZeroForce{};
            ZeroForce.lMagnitude = 0;
            DIEFFECT Eff{};
            Eff.dwSize = sizeof(DIEFFECT);
            Eff.dwFlags = DIEFF_CARTESIAN | DIEFF_OBJECTOFFSETS;
            Eff.cbTypeSpecificParams = sizeof(DICONSTANTFORCE);
            Eff.lpvTypeSpecificParams = &ZeroForce;
            ConstantForceEffect->SetParameters(&Eff, DIEP_TYPESPECIFICPARAMS | DIEP_NORESTART);
            ConstantForceEffect->Stop();
            ConstantForceEffect->Unload();
            ConstantForceEffect->Release();
            ConstantForceEffect = nullptr;
        }
        if (Device != nullptr)
        {
            Device->Unacquire();
            Device->Release();
            Device = nullptr;
        }
        if (DirectInput != nullptr)
        {
            DirectInput->Release();
            DirectInput = nullptr;
        }
        DeviceName.Empty();
        bHasSentMagnitude = false;
        LastSentMagnitude = 0;
        bHasLastAngle = false;
        ConsecutiveLostPolls = 0;
    }
#endif
};

FTourWheelDevice::FTourWheelDevice()
    : Impl(MakeUnique<FImpl>())
{
}

FTourWheelDevice::~FTourWheelDevice()
{
    Shutdown();
}

void FTourWheelDevice::SetAxisConfig(const FTourWheelAxisConfig& InAxisConfig)
{
    if (!Impl.IsValid())
    {
        return;
    }
    FScopeLock Lock(&Impl->Mutex);
    Impl->AxisConfig = InAxisConfig;
}

FTourWheelAxisConfig FTourWheelDevice::GetAxisConfig() const
{
    if (!Impl.IsValid())
    {
        return FTourWheelAxisConfig{};
    }
    FScopeLock Lock(&Impl->Mutex);
    return Impl->AxisConfig;
}

bool FTourWheelDevice::Initialize(void* NativeHwnd, TSharedRef<FTourFfbChannel> FfbChannel,
    bool bIsManualDrive, const FTourFfbWorkerConfig& WorkerConfig)
{
    Shutdown();

    // Headless / automation / non-manual guard: zero COM calls and zero worker threads.
    if (!ShouldEnableHardwareWheel(bIsManualDrive))
    {
        return false;
    }

#if PLATFORM_WINDOWS
    const double StartS = FPlatformTime::Seconds();

    IDirectInput8W* LocalDI8 = nullptr;
    const HRESULT CreateHr = ::DirectInput8Create(
        ::GetModuleHandleW(nullptr),
        DIRECTINPUT_VERSION,
        IID_IDirectInput8W,
        reinterpret_cast<LPVOID*>(&LocalDI8),
        nullptr);
    if (FAILED(CreateHr) || LocalDI8 == nullptr)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR WHEEL none detected; using keyboard/gamepad"));
        return false;
    }

    const TSet<uint32> XInputVidPids = FImpl::BuildXInputVidPidSet();
    FImpl::FEnumContext EnumCtx;
    EnumCtx.DirectInput = LocalDI8;
    EnumCtx.XInputVidPids = &XInputVidPids;

    LocalDI8->EnumDevices(
        DI8DEVCLASS_GAMECTRL,
        &FImpl::EnumFfbDevicesCallback,
        &EnumCtx,
        DIEDFL_ATTACHEDONLY | DIEDFL_FORCEFEEDBACK);

    if (EnumCtx.ChosenDevice == nullptr)
    {
        LocalDI8->Release();
        UE_LOG(LogTemp, Display, TEXT("TOUR WHEEL none detected; using keyboard/gamepad"));
        return false;
    }

    IDirectInputDevice8W* Dev = EnumCtx.ChosenDevice;
    HWND TargetHwnd = static_cast<HWND>(NativeHwnd);
    if (TargetHwnd == nullptr)
    {
        TargetHwnd = ::GetActiveWindow();
    }
    if (TargetHwnd == nullptr)
    {
        TargetHwnd = ::GetForegroundWindow();
    }

    if (FAILED(Dev->SetDataFormat(&c_dfDIJoystick2))
        || TargetHwnd == nullptr
        || FAILED(Dev->SetCooperativeLevel(TargetHwnd, DISCL_EXCLUSIVE | DISCL_BACKGROUND)))
    {
        Dev->Release();
        LocalDI8->Release();
        UE_LOG(LogTemp, Warning, TEXT("TOUR WHEEL failed DirectInput8 cooperative setup for %s; using keyboard/gamepad"),
            *EnumCtx.ChosenName);
        return false;
    }

    // Disable hardware autocenter spring so our physical 400 Hz torque drives the wheel cleanly.
    DIPROPDWORD AutoCenter{};
    AutoCenter.diph.dwSize = sizeof(DIPROPDWORD);
    AutoCenter.diph.dwHeaderSize = sizeof(DIPROPHEADER);
    AutoCenter.diph.dwHow = DIPH_DEVICE;
    AutoCenter.diph.dwObj = 0u;
    AutoCenter.dwData = DIPROPAUTOCENTER_OFF;
    Dev->SetProperty(DIPROP_AUTOCENTER, &AutoCenter.diph);

    // Explicit axis ranges matching NormalizeSteerAxis / NormalizePedalAxis.
    FImpl::ConfigureAxisRange(Dev, DIJOFS_X,
        -TourWheelConstants::DirectInputSteerAxisMax - 1,
        TourWheelConstants::DirectInputSteerAxisMax);
    FImpl::ConfigureAxisRange(Dev, DIJOFS_Y, 0, TourWheelConstants::DirectInputPedalAxisMax);
    FImpl::ConfigureAxisRange(Dev, DIJOFS_RZ, 0, TourWheelConstants::DirectInputPedalAxisMax);
    FImpl::ConfigureAxisRange(Dev, DIJOFS_SLIDER(0), 0, TourWheelConstants::DirectInputPedalAxisMax);
    FImpl::ConfigureAxisRange(Dev, DIJOFS_SLIDER(1), 0, TourWheelConstants::DirectInputPedalAxisMax);

    Dev->Acquire();

    DWORD Axes[1] = { DIJOFS_X };
    LONG Directions[1] = { 0 };
    DICONSTANTFORCE Cf{};
    Cf.lMagnitude = 0;

    DIEFFECT Eff{};
    Eff.dwSize = sizeof(DIEFFECT);
    Eff.dwFlags = DIEFF_CARTESIAN | DIEFF_OBJECTOFFSETS;
    Eff.dwDuration = INFINITE;
    Eff.dwSamplePeriod = 0u;
    Eff.dwGain = static_cast<DWORD>(TourWheelConstants::DirectInputForceMax);
    Eff.dwTriggerButton = DIEB_NOTRIGGER;
    Eff.dwTriggerRepeatInterval = 0u;
    Eff.cAxes = 1u;
    Eff.rgdwAxes = Axes;
    Eff.rglDirection = Directions;
    Eff.lpEnvelope = nullptr;
    Eff.cbTypeSpecificParams = sizeof(DICONSTANTFORCE);
    Eff.lpvTypeSpecificParams = &Cf;
    Eff.dwStartDelay = 0u;

    IDirectInputEffect* LocalEffect = nullptr;
    const HRESULT EffHr = Dev->CreateEffect(GUID_ConstantForce, &Eff, &LocalEffect, nullptr);
    if (FAILED(EffHr) || LocalEffect == nullptr)
    {
        Dev->Unacquire();
        Dev->Release();
        LocalDI8->Release();
        UE_LOG(LogTemp, Warning, TEXT("TOUR WHEEL GUID_ConstantForce creation failed for %s (hr=0x%08X); using keyboard/gamepad"),
            *EnumCtx.ChosenName, static_cast<uint32>(EffHr));
        return false;
    }

    LocalEffect->Start(1u, 0u);

    {
        FScopeLock Lock(&Impl->Mutex);
        Impl->DirectInput = LocalDI8;
        Impl->Device = Dev;
        Impl->ConstantForceEffect = LocalEffect;
        Impl->DeviceName = EnumCtx.ChosenName;
        Impl->ThrottleCal.Reset();
        Impl->BrakeCal.Reset();
        Impl->ClutchCal.Reset();
        Impl->bHasLastAngle = false;
        Impl->ConsecutiveLostPolls = 0;
        Impl->LastReacquireAttemptS = 0.0;
        Impl->LastSentMagnitude = 0;
        Impl->bHasSentMagnitude = true;
    }

    CachedOmegaRadS.store(0.0, std::memory_order_relaxed);
    bConnected.store(true, std::memory_order_release);

    Worker = MakeUnique<FTourFfbWorker>(FfbChannel, this, WorkerConfig);
    Worker->Start();

    const double InitMs = (FPlatformTime::Seconds() - StartS) * 1000.0;
    UE_LOG(LogTemp, Display, TEXT("TOUR WHEEL connected: %s (400 Hz DirectInput8 FFB ready in %.2f ms)"),
        *EnumCtx.ChosenName, InitMs);
    return true;
#else
    (void)NativeHwnd;
    (void)FfbChannel;
    (void)WorkerConfig;
    return false;
#endif
}

void FTourWheelDevice::Shutdown()
{
    // Stop and join the 400 Hz worker thread first before touching COM pointers.
    if (Worker.IsValid())
    {
        Worker->StopAndJoin();
        Worker.Reset();
    }

    bConnected.store(false, std::memory_order_release);
    CachedOmegaRadS.store(0.0, std::memory_order_relaxed);

#if PLATFORM_WINDOWS
    if (Impl.IsValid())
    {
        FScopeLock Lock(&Impl->Mutex);
        Impl->ReleaseComResourcesLocked();
    }
#endif
}

FTourWheelSample FTourWheelDevice::PollInput()
{
    FTourWheelSample Out;
    if (!bConnected.load(std::memory_order_acquire) || !Impl.IsValid())
    {
        return Out;
    }

#if PLATFORM_WINDOWS
    FScopeLock Lock(&Impl->Mutex);
    if (Impl->Device == nullptr)
    {
        bConnected.store(false, std::memory_order_release);
        return Out;
    }

    const double NowS = FPlatformTime::Seconds();
    HRESULT Hr = Impl->Device->Poll();
    if (Hr == DIERR_INPUTLOST || Hr == DIERR_NOTACQUIRED)
    {
        if (!Impl->TryReacquireLocked(NowS, bConnected))
        {
            return Out;
        }
        Hr = Impl->Device->Poll();
    }

    DIJOYSTATE2 State{};
    Hr = Impl->Device->GetDeviceState(sizeof(DIJOYSTATE2), &State);
    if (Hr == DIERR_INPUTLOST || Hr == DIERR_NOTACQUIRED)
    {
        Impl->TryReacquireLocked(NowS, bConnected);
        return Out;
    }
    if (FAILED(Hr))
    {
        ++Impl->ConsecutiveLostPolls;
        if (Hr == DIERR_UNPLUGGED || Impl->ConsecutiveLostPolls >= TourWheelConstants::MaxConsecutiveLostPolls)
        {
            UE_LOG(LogTemp, Warning, TEXT("TOUR WHEEL poll failed (hr=0x%08X); disconnecting cleanly"),
                static_cast<uint32>(Hr));
            bConnected.store(false, std::memory_order_release);
        }
        return Out;
    }

    Impl->ConsecutiveLostPolls = 0;

    Out.bConnected = true;
    Out.SteeringNorm = NormalizeSteerAxis(static_cast<int32>(State.lX));
    Out.SteeringAngleRad = SteeringWheelAngleRadFromNorm(Out.SteeringNorm, Impl->AxisConfig.WheelRotationDeg);

    // Update filtered wheel angular velocity for the 400 Hz FFB damper.
    if (Impl->bHasLastAngle)
    {
        const double DtS = NowS - Impl->LastPollTimeS;
        if (DtS > 1e-4 && DtS < 0.25)
        {
            const double RawOmega = FMath::Clamp(
                (Out.SteeringAngleRad - Impl->LastAngleRad) / DtS,
                -TourWheelConstants::WheelOmegaMaxRadS,
                TourWheelConstants::WheelOmegaMaxRadS);
            const double PrevOmega = CachedOmegaRadS.load(std::memory_order_relaxed);
            const double FilteredOmega = FMath::Lerp(
                PrevOmega,
                RawOmega,
                TourWheelConstants::WheelOmegaFilterAlpha);
            CachedOmegaRadS.store(FilteredOmega, std::memory_order_relaxed);
        }
    }
    Impl->LastAngleRad = Out.SteeringAngleRad;
    Impl->LastPollTimeS = NowS;
    Impl->bHasLastAngle = true;

    // Split/inverted pedal axes (lY = throttle, lRz = brake, rglSlider[0] = clutch).
    const double Dz = Impl->AxisConfig.PedalDeadzone;
    Out.Throttle = Impl->ThrottleCal.ObserveAndNormalize(static_cast<int32>(State.lY), Dz);
    Out.Brake = Impl->BrakeCal.ObserveAndNormalize(static_cast<int32>(State.lRz), Dz);
    Out.Clutch = Impl->ClutchCal.ObserveAndNormalize(static_cast<int32>(State.rglSlider[0]), Dz);

    const int32 UpIdx = Impl->AxisConfig.ShiftUpButtonIndex;
    const int32 DownIdx = Impl->AxisConfig.ShiftDownButtonIndex;
    if (UpIdx >= 0 && UpIdx < 128)
    {
        Out.bShiftUpPressed = (State.rgbButtons[UpIdx] & 0x80u) != 0u;
    }
    if (DownIdx >= 0 && DownIdx < 128)
    {
        Out.bShiftDownPressed = (State.rgbButtons[DownIdx] & 0x80u) != 0u;
    }
#endif
    return Out;
}

bool FTourWheelDevice::SetConstantForce(double NormalizedForce)
{
    if (!bConnected.load(std::memory_order_acquire) || !Impl.IsValid())
    {
        return false;
    }

#if PLATFORM_WINDOWS
    const int32 Magnitude = ForceToDirectInputMagnitude(NormalizedForce);

    FScopeLock Lock(&Impl->Mutex);
    if (Impl->ConstantForceEffect == nullptr || Impl->Device == nullptr)
    {
        bConnected.store(false, std::memory_order_release);
        return false;
    }

    DICONSTANTFORCE Cf{};
    Cf.lMagnitude = static_cast<LONG>(Magnitude);

    DIEFFECT Eff{};
    Eff.dwSize = sizeof(DIEFFECT);
    Eff.dwFlags = DIEFF_CARTESIAN | DIEFF_OBJECTOFFSETS;
    Eff.cbTypeSpecificParams = sizeof(DICONSTANTFORCE);
    Eff.lpvTypeSpecificParams = &Cf;

    HRESULT Hr = Impl->ConstantForceEffect->SetParameters(&Eff, DIEP_TYPESPECIFICPARAMS | DIEP_NORESTART);
    if (Hr == DIERR_INPUTLOST || Hr == DIERR_NOTACQUIRED)
    {
        const double NowS = FPlatformTime::Seconds();
        Impl->LastSentMagnitude = 0;
        if (Impl->TryReacquireLocked(NowS, bConnected))
        {
            Hr = Impl->ConstantForceEffect->SetParameters(&Eff, DIEP_TYPESPECIFICPARAMS | DIEP_NORESTART);
        }
    }

    if (FAILED(Hr))
    {
        ++Impl->ConsecutiveLostPolls;
        if (Hr == DIERR_UNPLUGGED || Impl->ConsecutiveLostPolls >= TourWheelConstants::MaxConsecutiveLostPolls)
        {
            UE_LOG(LogTemp, Warning, TEXT("TOUR WHEEL FFB SetParameters failed (hr=0x%08X); disconnecting cleanly"),
                static_cast<uint32>(Hr));
            bConnected.store(false, std::memory_order_release);
        }
        return false;
    }

    Impl->ConsecutiveLostPolls = 0;
    Impl->LastSentMagnitude = Magnitude;
    Impl->bHasSentMagnitude = true;
    return true;
#else
    (void)NormalizedForce;
    return false;
#endif
}
