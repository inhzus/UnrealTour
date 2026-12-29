#pragma once

#include "CoreMinimal.h"
#include "HAL/Runnable.h"
#include "HAL/RunnableThread.h"
#include "TourFfbChannel.h"
#include <atomic>

// Step 11B Track 2: Named SI constants for the 400 Hz FFB worker and Windows
// DirectInput8 steering-wheel hardware pipeline. Every constant carries its
// SI unit and [Real]/[Estimated]/[Tuned] provenance.
namespace TourWheelConstants
{
    // --- 400 Hz Worker Timing & Safety Watchdog ---
    // [Real] Matches iRacing (360 Hz) / ACC (400 Hz) USB HID FFB ceiling (2.5 ms period).
    inline constexpr double DefaultUpdateRateHz = 400.0; // Hz
    // [Tuned] Lower bound for worker update frequency sanity clamp.
    inline constexpr double MinUpdateRateHz = 60.0; // Hz
    // [Tuned] Upper bound matching 1 ms USB full-speed HID polling ceiling.
    inline constexpr double MaxUpdateRateHz = 1000.0; // Hz
    // [Real] Windows kernel waitable-timer tick resolution (100 ns intervals per second).
    inline constexpr double WaitableTimerTicksPerSecond = 10000000.0; // ticks/s (100 ns^-1)
    // [Tuned] Maximum snapshot age before safety ramp-down (~3 dropped 60 Hz frames).
    inline constexpr double WatchdogStaleS = 0.050; // s
    // [Tuned] Linear torque ramp-to-zero duration on stale snapshot (prevents DD snap).
    inline constexpr double WatchdogDecayS = 0.150; // s

    // --- High-Rate Torque Synthesis ---
    // [Estimated] Steering-wheel angular velocity reference for local 400 Hz damper
    // (~688 deg/s rapid countersteer catch rate).
    inline constexpr double DampingRefRadS = 12.0; // rad/s
    // [Tuned] Exponential decay time constant for transient kerb micro-impulse overlay.
    inline constexpr double KerbDecayTauS = 0.012; // s
    // [Tuned] Wave 2A exponential decay time constant for signed collision rim shock (55 ms).
    inline constexpr double CollisionDecayTauS = TourFfbConstants::CollisionDecayTauS; // s
    // [Tuned] Wave 2A hard safety ceiling on signed collision rim shock torque (10.0 N*m).
    inline constexpr double CollisionTorqueMaxNm = TourFfbConstants::CollisionTorqueMaxNm; // N*m
    // [Tuned] Normalized torque knee above which soft tanh saturation compresses peaks.
    inline constexpr double SoftSatKnee = 0.85; // dimensionless
    // [Tuned] Soft tanh compression slope above SoftSatKnee (Plan Section 3.1: 1.15).
    inline constexpr double SoftSatSlope = 1.15; // dimensionless
    // [Tuned] Master FFB gain upper clamp matching TourSettings::FfbGain (150%).
    inline constexpr double MaxFfbGain = 1.5; // dimensionless
    // [Tuned] Local velocity damper upper clamp matching TourSettings::FfbDamping (100%).
    inline constexpr double MaxFfbDamping = 1.0; // dimensionless
    // [Tuned] Road-detail channel gain upper clamp matching TourSettings::FfbRoadDetail (150%).
    inline constexpr double MaxFfbRoadDetailGain = 1.5; // dimensionless
    // [Tuned] Safety floor on FfbPeakTorqueNm preventing division-by-zero on bad inputs.
    inline constexpr double MinPeakTorqueNm = 1.0; // N*m

    // --- DirectInput8 Hardware & Axis Normalization ---
    // [Real] DirectInput8 DICONSTANTFORCE::lMagnitude full-scale ceiling (DI_FFNOMINALMAX).
    inline constexpr int32 DirectInputForceMax = 10000; // DI units
    // [Real] Signed 16-bit DIPROP_RANGE half-span configured on DIJOFS_X ([-32768, +32767]).
    inline constexpr int32 DirectInputSteerAxisMax = 32767; // counts
    // [Real] Unsigned 16-bit DIPROP_RANGE full-span configured on pedal axes ([0, 65535]).
    inline constexpr int32 DirectInputPedalAxisMax = 65535; // counts
    // [Real] Idle resting count above which a pedal axis is auto-detected as inverted
    // (Logitech G29/G923, Thrustmaster T300/TGT, Fanatec CSL/ClubSport, Moza R9/R12).
    inline constexpr int32 PedalInvertedRestThreshold = 48000; // counts
    // [Real] Idle resting count below which a pedal axis is auto-detected as non-inverted.
    inline constexpr int32 PedalNonInvertedRestThreshold = 16000; // counts
    // [Tuned] Default 2% foot-rest deadzone applied to throttle/brake/clutch pedals.
    inline constexpr double DefaultPedalDeadzone = 0.02; // dimensionless
    // [Real] Huracan GT3 EVO2 lock-to-lock steering-wheel rotation angle.
    inline constexpr double DefaultWheelRotationDeg = 540.0; // deg
    // [Real] Standard performance road-car lock-to-lock steering-wheel rotation (2.5 turns).
    inline constexpr double RoadCarWheelRotationDeg = 900.0; // deg
    // [Tuned] Lower clamp on supported hardware steering-wheel lock-to-lock angle.
    inline constexpr double MinWheelRotationDeg = 180.0; // deg
    // [Tuned] Upper clamp on supported hardware steering-wheel lock-to-lock angle.
    inline constexpr double MaxWheelRotationDeg = 1080.0; // deg
    // [Real] Standard right-paddle DirectInput button index (Logitech/Fanatec/Thrustmaster).
    inline constexpr int32 DefaultShiftUpButtonIndex = 4; // index
    // [Real] Standard left-paddle DirectInput button index (Logitech/Fanatec/Thrustmaster).
    inline constexpr int32 DefaultShiftDownButtonIndex = 5; // index
    // [Tuned] Rate-limit interval between IDirectInputDevice8::Acquire() retries on focus loss.
    inline constexpr double ReacquireRetryIntervalS = 0.500; // s
    // [Tuned] Consecutive unrecoverable device errors before marking wheel disconnected.
    inline constexpr int32 MaxConsecutiveLostPolls = 10; // polls
    // [Tuned] Single-pole low-pass filter blend on differentiated encoder angular velocity.
    inline constexpr double WheelOmegaFilterAlpha = 0.35; // dimensionless
    // [Estimated] Sanity clamp on differentiated steering-wheel angular velocity.
    inline constexpr double WheelOmegaMaxRadS = 40.0; // rad/s
}

struct FTourWheelEnvironment
{
    bool bIsManualDrive = true;
    bool bIsAutomationTesting = false;
    bool bIsUnattended = false;
    bool bCanEverRender = true;
};

struct FTourWheelAxisConfig
{
    double WheelRotationDeg = TourWheelConstants::DefaultWheelRotationDeg; // deg (540 GT3 / 900 road)
    double PedalDeadzone = TourWheelConstants::DefaultPedalDeadzone;        // dimensionless [0, 0.25]
    int32 ShiftUpButtonIndex = TourWheelConstants::DefaultShiftUpButtonIndex;
    int32 ShiftDownButtonIndex = TourWheelConstants::DefaultShiftDownButtonIndex;
};

struct FTourPedalAutoCal
{
    bool bCalibrated = false;
    bool bInverted = true; // default inverted matches Logitech/Thrustmaster/Fanatec/Moza

    // Observes raw DirectInput pedal count in [0, 65535], auto-calibrates polarity
    // on the first clear idle reading, and returns normalized [0, 1] pedal travel.
    double ObserveAndNormalize(int32 RawCount,
        double Deadzone = TourWheelConstants::DefaultPedalDeadzone);

    void Reset()
    {
        bCalibrated = false;
        bInverted = true;
    }
};

struct FTourWheelSample
{
    double SteeringNorm = 0.0;      // dimensionless [-1, +1] over WheelRotationDeg
    double SteeringAngleRad = 0.0;  // rad, physical steering-wheel angle (+ = right)
    double Throttle = 0.0;          // dimensionless [0, 1]
    double Brake = 0.0;             // dimensionless [0, 1]
    double Clutch = 0.0;            // dimensionless [0, 1]
    bool bShiftUpPressed = false;
    bool bShiftDownPressed = false;
    bool bConnected = false;
};

struct FTourFfbWorkerConfig
{
    double UpdateRateHz = TourWheelConstants::DefaultUpdateRateHz;   // Hz (400 Hz -> 2.5 ms period)
    double WatchdogStaleS = TourWheelConstants::WatchdogStaleS;      // s (50 ms stale threshold)
    double WatchdogDecayS = TourWheelConstants::WatchdogDecayS;      // s (150 ms smooth ramp to 0)
    double DampingRefRadS = TourWheelConstants::DampingRefRadS;      // rad/s local damper velocity scale
    double KerbDecayTauS = TourWheelConstants::KerbDecayTauS;        // s (12 ms kerb micro-impulse decay)
    double CollisionDecayTauS = TourWheelConstants::CollisionDecayTauS; // s (55 ms collision rim shock decay)
    double SoftSatKnee = TourWheelConstants::SoftSatKnee;            // dimensionless (0.85 soft knee)
    double SoftSatSlope = TourWheelConstants::SoftSatSlope;          // dimensionless (1.15 tanh slope)
};

// --- Pure Deterministic Helpers (Hardware-Free & Unit-Tested) ---

// Returns true iff hardware wheel discovery & worker thread creation are permitted.
bool ShouldEnableHardwareWheel(const FTourWheelEnvironment& Env);
// Queries UE runtime globals (GIsAutomationTesting, FApp::IsUnattended, FApp::CanEverRender).
bool ShouldEnableHardwareWheel(bool bIsManualDrive);

// Linear below |x| <= Knee; smooth odd-symmetric tanh compression into (-1, +1) above Knee.
double ApplySoftFfbSaturation(double NormalizedForce,
    double Knee = TourWheelConstants::SoftSatKnee,
    double Slope = TourWheelConstants::SoftSatSlope);

// Pure 400 Hz torque-synthesis step called by FTourFfbWorker (and directly by unit tests).
// Evaluates normalized torque, kerb impulse decay, ABS overlay, local velocity damping,
// soft tanh saturation, gain, polarity invert, 50 ms stale-snapshot watchdog, and [-1, +1] clamp.
double EvaluateWheelFfbCommand(const FTourFfbSnapshot& Snap, double NowS,
    double WheelOmegaRadS, const FTourFfbWorkerConfig& Cfg, double& InOutWatchdogScale);

// DirectInput8 axis & force conversion math.
double NormalizeSteerAxis(int32 RawCount);
double SteeringWheelAngleRadFromNorm(double SteerNorm,
    double WheelRotationDeg = TourWheelConstants::DefaultWheelRotationDeg);
double RoadWheelAngleRadFromNorm(double SteerNorm, double WheelRotationDeg,
    double SteeringRatio, double MaxRoadWheelRad);
double NormalizePedalAxis(int32 RawCount, bool bInverted,
    double Deadzone = TourWheelConstants::DefaultPedalDeadzone);
int32 ForceToDirectInputMagnitude(double NormalizedForce);

// Parses a Windows RawInput HID device path to detect XInput controllers ("IG_")
// and extract DirectInput8's matching guidProduct.Data1 = (PID << 16) | VID.
bool IsXInputDevicePath(const TCHAR* DevicePath, uint32& OutVidPid);

// Dedicated 400 Hz FFB worker thread decoupled from the 60 Hz UE game thread.
class FTourFfbWorker final : public FRunnable
{
public:
    FTourFfbWorker(TSharedRef<FTourFfbChannel> InChannel, ITourFfbSink* InSink,
        const FTourFfbWorkerConfig& InConfig = FTourFfbWorkerConfig{});
    virtual ~FTourFfbWorker() override;

    FTourFfbWorker(const FTourFfbWorker&) = delete;
    FTourFfbWorker& operator=(const FTourFfbWorker&) = delete;

    void Start();
    void StopAndJoin();

    virtual uint32 Run() override;
    virtual void Stop() override { bStopRequested.store(true, std::memory_order_release); }

    bool IsRunning() const noexcept { return bRunning.load(std::memory_order_acquire); }
    uint64 GetTickCount() const noexcept { return TickCount.load(std::memory_order_relaxed); }

private:
    TSharedRef<FTourFfbChannel> Channel;
    ITourFfbSink* Sink = nullptr;
    FTourFfbWorkerConfig Config;
    FRunnableThread* Thread = nullptr;
    std::atomic<bool> bStopRequested{false};
    std::atomic<bool> bRunning{false};
    std::atomic<uint64> TickCount{0ull};
};

// Windows DirectInput8 steering wheel + pedal reader + GUID_ConstantForce sink.
// Stays completely dormant (0 COM calls, 0 worker threads) in headless/automation/non-manual
// environments or when no FFB wheel is attached.
class FTourWheelDevice final : public ITourFfbSink
{
public:
    FTourWheelDevice();
    virtual ~FTourWheelDevice() override;

    FTourWheelDevice(const FTourWheelDevice&) = delete;
    FTourWheelDevice& operator=(const FTourWheelDevice&) = delete;

    bool Initialize(void* NativeHwnd, TSharedRef<FTourFfbChannel> FfbChannel,
        bool bIsManualDrive = true,
        const FTourFfbWorkerConfig& WorkerConfig = FTourFfbWorkerConfig{});
    void Shutdown();

    void SetAxisConfig(const FTourWheelAxisConfig& InAxisConfig);
    FTourWheelAxisConfig GetAxisConfig() const;

    FTourWheelSample PollInput();

    virtual bool IsConnected() const override { return bConnected.load(std::memory_order_acquire); }
    virtual bool SetConstantForce(double NormalizedForce) override;
    virtual double GetWheelAngularVelocityRadS() const override
    {
        return CachedOmegaRadS.load(std::memory_order_relaxed);
    }

    bool IsWorkerRunning() const noexcept { return Worker.IsValid() && Worker->IsRunning(); }

private:
    std::atomic<bool> bConnected{false};
    std::atomic<double> CachedOmegaRadS{0.0};
    TUniquePtr<FTourFfbWorker> Worker;
    // Opaque PIMPL keeps <dinput.h> and <windows.h> macros strictly inside TourWheelDevice.cpp.
    struct FImpl;
    TUniquePtr<FImpl> Impl;
};
