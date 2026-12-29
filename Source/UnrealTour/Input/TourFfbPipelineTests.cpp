#include "TourFfbChannel.h"
#include "TourWheelDevice.h"
#include "HAL/CriticalSection.h"
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformTime.h"
#include "HAL/Runnable.h"
#include "HAL/RunnableThread.h"
#include "Misc/ScopeLock.h"
#include <atomic>
#include <limits>

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

namespace
{
class FMockFfbSink final : public ITourFfbSink
{
public:
    std::atomic<bool> bConnected{true};
    std::atomic<double> WheelOmegaRadS{0.0};
    std::atomic<int64> CallCount{0};
    std::atomic<double> LastForce{0.0};
    mutable FCriticalSection HistoryMutex;
    TArray<double> ForceHistory;

    virtual bool IsConnected() const override
    {
        return bConnected.load(std::memory_order_acquire);
    }

    virtual bool SetConstantForce(double NormalizedForce) override
    {
        if (!bConnected.load(std::memory_order_acquire))
        {
            return false;
        }
        LastForce.store(NormalizedForce, std::memory_order_release);
        CallCount.fetch_add(1, std::memory_order_relaxed);
        FScopeLock Lock(&HistoryMutex);
        if (ForceHistory.Num() < 2048)
        {
            ForceHistory.Add(NormalizedForce);
        }
        return true;
    }

    virtual double GetWheelAngularVelocityRadS() const override
    {
        return WheelOmegaRadS.load(std::memory_order_relaxed);
    }

    TArray<double> CopyHistory() const
    {
        FScopeLock Lock(&HistoryMutex);
        return ForceHistory;
    }
};

class FSeqlockStressProducer final : public FRunnable
{
public:
    FSeqlockStressProducer(TSharedRef<FTourFfbChannel> InChannel, int32 InIterations)
        : Channel(MoveTemp(InChannel))
        , Iterations(InIterations)
    {
    }

    virtual uint32 Run() override
    {
        for (int32 K = 1; K <= Iterations; ++K)
        {
            FTourFfbSnapshot Snap{};
            Snap.TimestampS = static_cast<double>(K) * 0.001;
            Snap.SteeringWheelTorqueNm = static_cast<float>(K) * 0.25f;
            Snap.FfbPeakTorqueNm = static_cast<float>(TourFfbConstants::DefaultFfbPeakTorqueNm);
            Snap.KerbImpulseNm = -static_cast<float>(K) * 0.125f;
            Snap.SurfaceTextureNm = static_cast<float>((K % 17) - 8) * 0.25f;
            Snap.WheelModalNm = static_cast<float>((K % 13) - 6) * 0.25f;
            Snap.AbsPulseNm = static_cast<float>(K) * 0.0625f;
            Snap.SpeedMps = 10.0f + static_cast<float>(K) * 0.01f;
            Snap.Gain = 1.0f;
            Snap.Damping = 0.15f;
            Snap.RoadDetailGain = 1.0f;
            Snap.CollisionTorqueNm = static_cast<float>((K % 21) - 10) * 0.5f;
            Snap.bActive = static_cast<uint8>(K & 1);
            Snap.bInvert = static_cast<uint8>((K >> 1) & 1);
            Snap.Flags = static_cast<uint16>(K & 0xFFFF);
            Channel->Publish(Snap);
        }
        bDone.store(true, std::memory_order_release);
        return 0u;
    }

    TSharedRef<FTourFfbChannel> Channel;
    int32 Iterations = 100000;
    std::atomic<bool> bDone{false};
};
} // namespace

// Step 11B Track 2 deterministic hardware-free verification:
// lock-free 960 -> 400 Hz seqlock, 50 ms / 150 ms safety watchdog, torque
// synthesis (soft tanh saturation, damping sign, gain, invert, kerb decay),
// 540/900 deg steering & pedal normalization, XInput IG_ filtering, and
// headless/automation zero-thread dormancy.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourStep11BFfbPipelineTest, "UnrealTour.Drive.Step11BFfbPipeline",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourStep11BFfbPipelineTest::RunTest(const FString&)
{
    const auto Print = [](const FString& Msg)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR STEP11B_FFB %s"), *Msg);
    };

    // 1. Named SI constants, layout & provenance sanity checks.
    {
        TestEqual(TEXT("FTourFfbSnapshot size is one 64-byte cache line"),
            static_cast<int32>(sizeof(FTourFfbSnapshot)), static_cast<int32>(TourFfbConstants::CacheLineBytes));
        TestEqual(TEXT("FTourFfbSnapshot alignment is 64 bytes"),
            static_cast<int32>(alignof(FTourFfbSnapshot)), static_cast<int32>(TourFfbConstants::CacheLineBytes));
        TestEqual(TEXT("DefaultFfbPeakTorqueNm matches GT3 18.0 N*m reference"),
            TourFfbConstants::DefaultFfbPeakTorqueNm, 18.0, 1e-9);
        TestEqual(TEXT("DefaultUpdateRateHz is 400 Hz"),
            TourWheelConstants::DefaultUpdateRateHz, 400.0, 1e-9);
        TestEqual(TEXT("WatchdogStaleS is 50 ms"),
            TourWheelConstants::WatchdogStaleS, 0.050, 1e-9);
        TestEqual(TEXT("WatchdogDecayS is 150 ms"),
            TourWheelConstants::WatchdogDecayS, 0.150, 1e-9);
        TestEqual(TEXT("SoftSatKnee is 0.85"),
            TourWheelConstants::SoftSatKnee, 0.85, 1e-9);
        TestEqual(TEXT("SoftSatSlope is 1.15"),
            TourWheelConstants::SoftSatSlope, 1.15, 1e-9);
        TestEqual(TEXT("KerbDecayTauS is 12 ms"),
            TourWheelConstants::KerbDecayTauS, 0.012, 1e-9);
        TestEqual(TEXT("DampingRefRadS is 12 rad/s"),
            TourWheelConstants::DampingRefRadS, 12.0, 1e-9);
        TestEqual(TEXT("DirectInputForceMax is 10000"),
            TourWheelConstants::DirectInputForceMax, 10000);
        TestEqual(TEXT("DefaultWheelRotationDeg is 540 deg GT3 lock"),
            TourWheelConstants::DefaultWheelRotationDeg, 540.0, 1e-9);
        TestEqual(TEXT("RoadCarWheelRotationDeg is 900 deg road lock"),
            TourWheelConstants::RoadCarWheelRotationDeg, 900.0, 1e-9);
    }

    // 2. Seqlock single-thread & 2-thread SPSC concurrent stress consistency (zero torn snapshots).
    {
        TSharedRef<FTourFfbChannel> Channel = MakeShared<FTourFfbChannel>();
        FTourFfbSnapshot Out{};
        TestFalse(TEXT("Empty seqlock ReadLatest returns false"), Channel->ReadLatest(Out));
        TestEqual(TEXT("Empty seqlock sequence is 0"), Channel->GetSequence(), 0ull);

        FTourFfbSnapshot First{};
        First.TimestampS = 1.25;
        First.SteeringWheelTorqueNm = 7.5f;
        First.KerbImpulseNm = -2.0f;
        First.SurfaceTextureNm = 1.5f;
        First.WheelModalNm = -1.75f;
        First.AbsPulseNm = 1.25f;
        First.SpeedMps = 55.0f;
        First.Gain = 1.1f;
        First.Damping = 0.2f;
        First.RoadDetailGain = 1.25f;
        First.CollisionTorqueNm = -4.25f;
        First.bActive = 1;
        First.bInvert = 1;
        Channel->Publish(First);

        TestTrue(TEXT("Published seqlock ReadLatest succeeds"), Channel->ReadLatest(Out));
        TestEqual(TEXT("Sequence advances by 2 per publish"), Channel->GetSequence(), 2ull);
        TestEqual(TEXT("Round-trip TimestampS matches"), Out.TimestampS, 1.25, 1e-12);
        TestEqual(TEXT("Round-trip SteeringWheelTorqueNm matches"), static_cast<double>(Out.SteeringWheelTorqueNm), 7.5, 1e-6);
        TestEqual(TEXT("Round-trip KerbImpulseNm matches"), static_cast<double>(Out.KerbImpulseNm), -2.0, 1e-6);
        TestEqual(TEXT("Round-trip SurfaceTextureNm matches"), static_cast<double>(Out.SurfaceTextureNm), 1.5, 1e-6);
        TestEqual(TEXT("Round-trip WheelModalNm matches"), static_cast<double>(Out.WheelModalNm), -1.75, 1e-6);
        TestEqual(TEXT("Round-trip AbsPulseNm matches"), static_cast<double>(Out.AbsPulseNm), 1.25, 1e-6);
        TestEqual(TEXT("Round-trip RoadDetailGain matches"), static_cast<double>(Out.RoadDetailGain), 1.25, 1e-6);
        TestEqual(TEXT("Round-trip CollisionTorqueNm matches"), static_cast<double>(Out.CollisionTorqueNm), -4.25, 1e-6);
        TestEqual(TEXT("Round-trip bInvert matches"), Out.bInvert, static_cast<uint8>(1));

        Channel->Reset();
        TestTrue(TEXT("Reset publishes a consistent zero snapshot"), Channel->ReadLatest(Out));
        TestEqual(TEXT("Reset clears bActive to 0"), Out.bActive, static_cast<uint8>(0));
        TestEqual(TEXT("Reset clears SteeringWheelTorqueNm to 0"), static_cast<double>(Out.SteeringWheelTorqueNm), 0.0, 1e-6);

        // Concurrent 2-thread stress: 100,000 publishes while reader validates all correlated fields.
        TSharedRef<FTourFfbChannel> StressChan = MakeShared<FTourFfbChannel>();
        constexpr int32 TotalPublishes = 100000;
        FSeqlockStressProducer Producer(StressChan, TotalPublishes);
        FRunnableThread* ProducerThread = FRunnableThread::Create(
            &Producer, TEXT("TourSeqlockTestProducer"), 0, TPri_Normal);
        TestNotNull(TEXT("Stress producer thread created"), ProducerThread);

        int64 ValidReads = 0;
        int64 TornReads = 0;
        double LastTimestampS = -1.0;
        bool bMonotonic = true;

        while (!Producer.bDone.load(std::memory_order_acquire) || ValidReads == 0)
        {
            FTourFfbSnapshot Sample{};
            if (StressChan->ReadLatest(Sample))
            {
                const int32 K = FMath::RoundToInt(Sample.TimestampS * 1000.0);
                const bool bConsistent =
                    K >= 1 && K <= TotalPublishes
                    && FMath::Abs(Sample.TimestampS - static_cast<double>(K) * 0.001) < 1e-9
                    && FMath::Abs(static_cast<double>(Sample.SteeringWheelTorqueNm) - static_cast<double>(K) * 0.25) < 1e-3
                    && FMath::Abs(static_cast<double>(Sample.KerbImpulseNm) - (-static_cast<double>(K) * 0.125)) < 1e-3
                    && FMath::Abs(static_cast<double>(Sample.SurfaceTextureNm) - static_cast<double>((K % 17) - 8) * 0.25) < 1e-5
                    && FMath::Abs(static_cast<double>(Sample.WheelModalNm) - static_cast<double>((K % 13) - 6) * 0.25) < 1e-5
                    && FMath::Abs(static_cast<double>(Sample.AbsPulseNm) - static_cast<double>(K) * 0.0625) < 1e-3
                    && FMath::Abs(static_cast<double>(Sample.SpeedMps) - (10.0 + static_cast<double>(K) * 0.01)) < 1e-3
                    && FMath::Abs(static_cast<double>(Sample.CollisionTorqueNm) - static_cast<double>((K % 21) - 10) * 0.5) < 1e-5
                    && Sample.bActive == static_cast<uint8>(K & 1)
                    && Sample.bInvert == static_cast<uint8>((K >> 1) & 1)
                    && Sample.Flags == static_cast<uint16>(K & 0xFFFF);
                if (!bConsistent)
                {
                    ++TornReads;
                }
                if (Sample.TimestampS < LastTimestampS - 1e-12)
                {
                    bMonotonic = false;
                }
                LastTimestampS = Sample.TimestampS;
                ++ValidReads;
            }
        }

        if (ProducerThread != nullptr)
        {
            ProducerThread->WaitForCompletion();
            delete ProducerThread;
            ProducerThread = nullptr;
        }

        // Confirm final snapshot matches the last iteration.
        FTourFfbSnapshot FinalSample{};
        TestTrue(TEXT("Final stress snapshot readable"), StressChan->ReadLatest(FinalSample));
        TestEqual(TEXT("Final stress snapshot is K=100000"),
            static_cast<int32>(FMath::RoundToInt(FinalSample.TimestampS * 1000.0)), TotalPublishes);
        TestTrue(TEXT("Concurrent seqlock observed multiple live reads"), ValidReads > 0);
        TestEqual(TEXT("Concurrent seqlock observed zero torn snapshots"), TornReads, static_cast<int64>(0));
        TestTrue(TEXT("Concurrent seqlock timestamps are monotonic"), bMonotonic);
        Print(FString::Printf(TEXT("seqlock stress: publishes=%d validReads=%lld torn=%lld"),
            TotalPublishes, ValidReads, TornReads));
    }

    // 3. Soft tanh saturation, gain, invert, kerb decay, ABS pulse, NaN safety & damping sign proof.
    {
        // Linear below SoftSatKnee (0.85), exact continuity at 0.85, soft compression above 0.85.
        TestEqual(TEXT("Soft saturation is exact identity below knee (0.50)"),
            ApplySoftFfbSaturation(0.50), 0.50, 1e-12);
        TestEqual(TEXT("Soft saturation is exact identity below knee (-0.84)"),
            ApplySoftFfbSaturation(-0.84), -0.84, 1e-12);
        TestEqual(TEXT("Soft saturation is continuous at knee (0.85)"),
            ApplySoftFfbSaturation(0.85), 0.85, 1e-12);

        const double Sat10 = ApplySoftFfbSaturation(1.0);
        const double Sat15 = ApplySoftFfbSaturation(1.5);
        const double Sat50 = ApplySoftFfbSaturation(5.0);
        TestTrue(TEXT("Soft saturation compresses 1.0 smoothly into (0.85, 1.0)"),
            Sat10 > 0.85 && Sat10 < 1.0);
        TestTrue(TEXT("Soft saturation is strictly monotonic and bounded <= 1.0"),
            Sat10 < Sat15 && Sat15 <= Sat50 && Sat50 <= 1.0);
        TestEqual(TEXT("Soft saturation is odd-symmetric"),
            ApplySoftFfbSaturation(-1.25), -ApplySoftFfbSaturation(1.25), 1e-12);

        FTourFfbWorkerConfig Cfg;
        double WatchdogScale = 0.0;

        // Base linear torque: 9.0 Nm / 18.0 Nm = 0.50.
        FTourFfbSnapshot Snap{};
        Snap.TimestampS = 10.0;
        Snap.SteeringWheelTorqueNm = 9.0;
        Snap.FfbPeakTorqueNm = 18.0;
        Snap.Gain = 1.0f;
        Snap.Damping = 0.0f;
        Snap.bActive = 1;
        Snap.bInvert = 0;

        const double CmdBase = EvaluateWheelFfbCommand(Snap, 10.0, 0.0, Cfg, WatchdogScale);
        TestEqual(TEXT("Base torque 9/18 Nm produces 0.50"), CmdBase, 0.50, 1e-9);
        TestEqual(TEXT("Fresh snapshot keeps watchdog scale at 1.0"), WatchdogScale, 1.0, 1e-9);

        // Polarity invert flips sign identically.
        FTourFfbSnapshot InvSnap = Snap;
        InvSnap.bInvert = 1;
        const double CmdInv = EvaluateWheelFfbCommand(InvSnap, 10.0, 0.0, Cfg, WatchdogScale);
        TestEqual(TEXT("bInvert=1 negates FFB command"), CmdInv, -CmdBase, 1e-9);

        // Gain scaling & DD safety ceiling: Gain=0.40 caps even extreme 200 Nm spikes to <= 0.40.
        FTourFfbSnapshot LowGainSpike = Snap;
        LowGainSpike.SteeringWheelTorqueNm = 200.0;
        LowGainSpike.Gain = 0.40f;
        const double CmdCapped = EvaluateWheelFfbCommand(LowGainSpike, 10.0, 0.0, Cfg, WatchdogScale);
        TestTrue(TEXT("Gain=0.40 caps extreme spikes safely at <= 0.40"),
            CmdCapped > 0.39 && CmdCapped <= static_cast<double>(LowGainSpike.Gain) + 1e-6);

        // High gain (1.50) boosts linear torque and clamps peaks to [-1, +1].
        FTourFfbSnapshot HighGain = Snap;
        HighGain.SteeringWheelTorqueNm = 7.2f; // 0.40 base
        HighGain.Gain = 1.50f;
        TestEqual(TEXT("Gain=1.50 boosts 0.40 linear force to 0.60"),
            EvaluateWheelFfbCommand(HighGain, 10.0, 0.0, Cfg, WatchdogScale), 0.60, 1e-6);
        HighGain.SteeringWheelTorqueNm = 100.0f;
        TestEqual(TEXT("Extreme high-gain spike clamps cleanly to +1.0"),
            EvaluateWheelFfbCommand(HighGain, 10.0, 0.0, Cfg, WatchdogScale), 1.0, 1e-9);

        // Local velocity damping sign proof: opposes wheel angular velocity.
        FTourFfbSnapshot DampSnap{};
        DampSnap.TimestampS = 10.0;
        DampSnap.SteeringWheelTorqueNm = 0.0f;
        DampSnap.FfbPeakTorqueNm = 18.0f;
        DampSnap.Gain = 1.0f;
        DampSnap.Damping = 0.30f;
        DampSnap.bActive = 1;
        const double DampRight = EvaluateWheelFfbCommand(DampSnap, 10.0, +6.0, Cfg, WatchdogScale);
        const double DampLeft = EvaluateWheelFfbCommand(DampSnap, 10.0, -6.0, Cfg, WatchdogScale);
        TestEqual(TEXT("Positive wheel velocity (+6 rad/s) produces negative opposing damping (-0.15)"),
            DampRight, -0.15, 1e-6);
        TestEqual(TEXT("Negative wheel velocity (-6 rad/s) produces positive opposing damping (+0.15)"),
            DampLeft, +0.15, 1e-6);

        // Kerb micro-impulse exponential decay (tau = 12 ms) and ABS pulse overlay.
        FTourFfbSnapshot OverlaySnap{};
        OverlaySnap.TimestampS = 20.0;
        OverlaySnap.SteeringWheelTorqueNm = 0.0f;
        OverlaySnap.FfbPeakTorqueNm = 18.0f;
        OverlaySnap.KerbImpulseNm = 9.0f; // 0.50 at t=0
        OverlaySnap.AbsPulseNm = 1.8f;    // 0.10 constant during snapshot
        OverlaySnap.Gain = 1.0f;
        OverlaySnap.Damping = 0.0f;
        OverlaySnap.bActive = 1;
        const double CmdAt0 = EvaluateWheelFfbCommand(OverlaySnap, 20.000, 0.0, Cfg, WatchdogScale);
        const double CmdAtTau = EvaluateWheelFfbCommand(OverlaySnap, 20.012, 0.0, Cfg, WatchdogScale);
        TestEqual(TEXT("Kerb + ABS overlay at Age=0 is 0.50 + 0.10 = 0.60"), CmdAt0, 0.60, 1e-6);
        TestEqual(TEXT("Kerb overlay decays by 1/e at Age=12 ms while ABS remains"),
            CmdAtTau, 0.50 * FMath::Exp(-1.0) + 0.10, 1e-6);

        // Physics 1.6 5-channel decoupling proof: SurfaceTextureNm & WheelModalNm do NOT
        // suffer 12 ms KerbDecay, and RoadDetailGain scales Kerb + SurfaceTexture ONLY.
        {
            FTourFfbSnapshot Decoupled{};
            Decoupled.TimestampS = 30.0;
            Decoupled.FfbPeakTorqueNm = 18.0f;
            Decoupled.SteeringWheelTorqueNm = 3.6f; // 0.20
            Decoupled.KerbImpulseNm = 1.8f;         // 0.10 (12 ms decay, RoadDetail scaled)
            Decoupled.SurfaceTextureNm = 1.8f;      // 0.10 (no 12 ms decay, RoadDetail scaled)
            Decoupled.WheelModalNm = 1.8f;          // 0.10 (no 12 ms decay, NOT RoadDetail scaled)
            Decoupled.AbsPulseNm = 0.9f;            // 0.05 (no 12 ms decay, NOT RoadDetail scaled)
            Decoupled.CollisionTorqueNm = 1.8f;     // 0.10 (55 ms decay, NOT RoadDetail scaled)
            Decoupled.Gain = 1.0f;
            Decoupled.Damping = 0.0f;
            Decoupled.RoadDetailGain = 1.0f;
            Decoupled.bActive = 1;

            const double At0 = EvaluateWheelFfbCommand(Decoupled, 30.000, 0.0, Cfg, WatchdogScale);
            const double At12ms = EvaluateWheelFfbCommand(Decoupled, 30.012, 0.0, Cfg, WatchdogScale);
            const double ExpAt0 = (3.6 + 1.8 + 1.8 + 1.8 + 0.9 + 1.8) / 18.0; // 0.65 (linear < 0.85)
            const double ExpAt12ms = (3.6 + 1.8 + 1.8 * FMath::Exp(-1.0) + 1.8 + 0.9 + 1.8 * FMath::Exp(-0.012 / 0.055)) / 18.0;
            TestEqual(TEXT("5-channel decoupled sum at t=0 matches exact linear superposition (0.65)"),
                At0, ExpAt0, 1e-6);
            TestEqual(TEXT("At t=12ms only Kerb decays by 1/e and Collision by exp(-12/55); SurfaceTexture & WheelModal hold steady"),
                At12ms, ExpAt12ms, 1e-6);

            // RoadDetailGain = 0 mutes Kerb + SurfaceTexture while preserving Steering, WheelModal, ABS & Collision.
            Decoupled.RoadDetailGain = 0.0f;
            const double At0NoRoad = EvaluateWheelFfbCommand(Decoupled, 30.000, 0.0, Cfg, WatchdogScale);
            const double ExpNoRoad = (3.6 + 1.8 + 0.9 + 1.8) / 18.0; // 0.45
            TestEqual(TEXT("RoadDetailGain=0 mutes Kerb + SurfaceTexture only while keeping physical WheelModal/Steer/ABS/Collision"),
                At0NoRoad, ExpNoRoad, 1e-6);

            // RoadDetailGain = 1.5 boosts Kerb + SurfaceTexture only.
            Decoupled.RoadDetailGain = 1.5f;
            const double At0Boost = EvaluateWheelFfbCommand(Decoupled, 30.000, 0.0, Cfg, WatchdogScale);
            const double ExpBoost = (3.6 + 1.8 + 1.5 * (1.8 + 1.8) + 0.9 + 1.8) / 18.0; // 0.75
            TestEqual(TEXT("RoadDetailGain=1.5 boosts Kerb + SurfaceTexture cleanly to 0.75"),
                At0Boost, ExpBoost, 1e-6);
        }

        // Inactive & NaN sanitization proof.
        FTourFfbSnapshot InactiveSnap = Snap;
        InactiveSnap.bActive = 0;
        TestEqual(TEXT("bActive=0 forces immediate 0.0 output"),
            EvaluateWheelFfbCommand(InactiveSnap, 10.0, 5.0, Cfg, WatchdogScale), 0.0, 1e-12);
        TestEqual(TEXT("bActive=0 zeroes watchdog scale"), WatchdogScale, 0.0, 1e-12);

        FTourFfbSnapshot NanSnap = Snap;
        NanSnap.SteeringWheelTorqueNm = std::numeric_limits<float>::quiet_NaN();
        NanSnap.KerbImpulseNm = std::numeric_limits<float>::infinity();
        NanSnap.SurfaceTextureNm = std::numeric_limits<float>::quiet_NaN();
        NanSnap.WheelModalNm = -std::numeric_limits<float>::infinity();
        NanSnap.Gain = std::numeric_limits<float>::quiet_NaN();
        NanSnap.RoadDetailGain = std::numeric_limits<float>::quiet_NaN();
        const double CmdNan = EvaluateWheelFfbCommand(NanSnap, 10.0, std::numeric_limits<double>::quiet_NaN(), Cfg, WatchdogScale);
        TestTrue(TEXT("NaN/Inf snapshot produces finite clamped output"),
            FMath::IsFinite(CmdNan) && FMath::Abs(CmdNan) <= 1.0);
    }

    // 4. 50 ms stale-snapshot watchdog smooth ramp-to-zero over 150 ms (pure + live 400 Hz worker).
    {
        FTourFfbWorkerConfig Cfg;
        FTourFfbSnapshot Snap{};
        Snap.TimestampS = 100.0;
        Snap.SteeringWheelTorqueNm = 10.8f; // 0.60 normalized
        Snap.FfbPeakTorqueNm = 18.0f;
        Snap.Gain = 1.0f;
        Snap.Damping = 0.0f;
        Snap.bActive = 1;

        double Scale = 0.0;
        const double F49 = EvaluateWheelFfbCommand(Snap, 100.049, 0.0, Cfg, Scale);
        TestEqual(TEXT("At 49 ms age (<50 ms) torque stays at full 0.60"), F49, 0.60, 1e-6);
        TestEqual(TEXT("At 49 ms age watchdog scale is 1.0"), Scale, 1.0, 1e-9);

        const double F50 = EvaluateWheelFfbCommand(Snap, 100.050, 0.0, Cfg, Scale);
        TestEqual(TEXT("At exact 50 ms boundary torque is still 0.60"), F50, 0.60, 1e-6);

        const double F125 = EvaluateWheelFfbCommand(Snap, 100.125, 0.0, Cfg, Scale);
        TestEqual(TEXT("At 125 ms age (halfway through 150 ms decay) torque ramps to 0.30"), F125, 0.30, 1e-6);
        TestEqual(TEXT("At 125 ms age watchdog scale is 0.50"), Scale, 0.50, 1e-9);

        const double F200 = EvaluateWheelFfbCommand(Snap, 100.200, 0.0, Cfg, Scale);
        TestEqual(TEXT("At 200 ms age (50 ms + 150 ms) torque reaches exact 0.0"), F200, 0.0, 1e-12);
        TestEqual(TEXT("At 200 ms age watchdog scale is 0.0"), Scale, 0.0, 1e-12);

        const double F1000 = EvaluateWheelFfbCommand(Snap, 101.000, 0.0, Cfg, Scale);
        TestEqual(TEXT("Stale snapshot remains pinned at 0.0 indefinitely"), F1000, 0.0, 1e-12);

        // Live FTourFfbWorker + FMockFfbSink integration test (hardware-free).
        TSharedRef<FTourFfbChannel> WorkerChan = MakeShared<FTourFfbChannel>();
        FMockFfbSink MockSink;
        FTourFfbWorkerConfig LiveCfg;
        LiveCfg.UpdateRateHz = 400.0;
        LiveCfg.WatchdogStaleS = 0.050;
        LiveCfg.WatchdogDecayS = 0.150;

        FTourFfbWorker Worker(WorkerChan, &MockSink, LiveCfg);
        Worker.Start();

        // Publish fresh active torque for ~25 ms so the 400 Hz worker drives MockSink to ~0.50.
        double PeakObserved = 0.0;
        for (int32 StepIdx = 0; StepIdx < 6; ++StepIdx)
        {
            FTourFfbSnapshot LiveSnap{};
            LiveSnap.TimestampS = FPlatformTime::Seconds();
            LiveSnap.SteeringWheelTorqueNm = 9.0; // 0.50 normalized
            LiveSnap.FfbPeakTorqueNm = 18.0;
            LiveSnap.Gain = 1.0f;
            LiveSnap.Damping = 0.0f;
            LiveSnap.bActive = 1;
            WorkerChan->Publish(LiveSnap);
            FPlatformProcess::SleepNoStats(0.005f);
            PeakObserved = FMath::Max(PeakObserved, MockSink.LastForce.load(std::memory_order_acquire));
        }

        TestTrue(TEXT("400 Hz worker drove mock sink to target 0.50 force"),
            PeakObserved > 0.45 && PeakObserved <= 0.51);

        // Stop publishing to trigger the 50 ms watchdog + 150 ms ramp to 0.0.
        FPlatformProcess::SleepNoStats(0.260f);
        const double ForceAfterStale = MockSink.LastForce.load(std::memory_order_acquire);
        const uint64 TicksBeforeStop = Worker.GetTickCount();

        Worker.StopAndJoin();

        TestFalse(TEXT("FTourFfbWorker reports not running after StopAndJoin"), Worker.IsRunning());
        TestTrue(TEXT("400 Hz worker executed high-rate ticks"), TicksBeforeStop >= 30ull);
        TestEqual(TEXT("Live worker watchdog ramped stale torque cleanly to 0.0"),
            ForceAfterStale, 0.0, 1e-6);
        TestEqual(TEXT("Shutdown leaves mock sink at exact 0.0"),
            MockSink.LastForce.load(std::memory_order_acquire), 0.0, 1e-12);
        Print(FString::Printf(TEXT("live worker: ticks=%llu peak=%.3f afterStale=%.4f calls=%lld"),
            TicksBeforeStop, PeakObserved, ForceAfterStale, MockSink.CallCount.load()));
    }

    // 5. 540/900 deg steering lock, split/inverted pedal normalization, DirectInput magnitude & IG_ filter.
    {
        // Steering axis normalization (no deadzone on hardware wheel).
        TestEqual(TEXT("Steer axis center 0 -> 0.0"), NormalizeSteerAxis(0), 0.0, 1e-12);
        TestEqual(TEXT("Steer axis +32767 -> +1.0"), NormalizeSteerAxis(32767), 1.0, 1e-12);
        TestEqual(TEXT("Steer axis -32767 -> -1.0"), NormalizeSteerAxis(-32767), -1.0, 1e-12);
        TestEqual(TEXT("Steer axis -32768 clamps cleanly to -1.0"), NormalizeSteerAxis(-32768), -1.0, 1e-12);

        // 540 deg GT3 vs 900 deg road-car physical steering & road-wheel angles.
        const double Wheel540FullRad = SteeringWheelAngleRadFromNorm(1.0, 540.0);
        const double Wheel900FullRad = SteeringWheelAngleRadFromNorm(1.0, 900.0);
        const double Wheel900Match540Rad = SteeringWheelAngleRadFromNorm(0.6, 900.0);
        TestEqual(TEXT("540 deg lock at +1.0 is +270 deg"),
            FMath::RadiansToDegrees(Wheel540FullRad), 270.0, 1e-6);
        TestEqual(TEXT("900 deg lock at +1.0 is +450 deg"),
            FMath::RadiansToDegrees(Wheel900FullRad), 450.0, 1e-6);
        TestEqual(TEXT("900 deg lock at +0.6 equals 540 deg lock at +1.0 (+270 deg)"),
            Wheel900Match540Rad, Wheel540FullRad, 1e-9);

        const double Gt3MaxRoadRad = FMath::DegreesToRadians(26.0);
        const double Road540Deg = FMath::RadiansToDegrees(RoadWheelAngleRadFromNorm(1.0, 540.0, 13.5, Gt3MaxRoadRad));
        const double Road900Deg = FMath::RadiansToDegrees(RoadWheelAngleRadFromNorm(1.0, 900.0, 13.5, Gt3MaxRoadRad));
        TestEqual(TEXT("540 deg wheel at 13.5:1 reaches 20.0 deg road-wheel lock"), Road540Deg, 20.0, 1e-6);
        TestEqual(TEXT("900 deg wheel at 13.5:1 clamps cleanly to GT3 26.0 deg max lock"), Road900Deg, 26.0, 1e-6);

        // Auto-calibrating inverted pedal (Logitech/Thrustmaster/Fanatec/Moza).
        FTourPedalAutoCal InvPedal;
        TestEqual(TEXT("Inverted pedal resting at 65535 calibrates to 0.0"),
            InvPedal.ObserveAndNormalize(65535), 0.0, 1e-12);
        TestTrue(TEXT("Inverted pedal detected bInverted=true"), InvPedal.bCalibrated && InvPedal.bInverted);
        TestEqual(TEXT("Inverted pedal inside 2% foot-rest deadzone stays 0.0"),
            InvPedal.ObserveAndNormalize(64800), 0.0, 1e-12);
        const double InvHalf = InvPedal.ObserveAndNormalize(32768);
        TestTrue(TEXT("Inverted pedal at mid-travel is near 0.49"), InvHalf > 0.47 && InvHalf < 0.51);
        TestEqual(TEXT("Inverted pedal fully pressed at 0 reaches 1.0"),
            InvPedal.ObserveAndNormalize(0), 1.0, 1e-12);

        // Auto-calibrating non-inverted pedal.
        FTourPedalAutoCal StdPedal;
        TestEqual(TEXT("Non-inverted pedal resting at 0 calibrates to 0.0"),
            StdPedal.ObserveAndNormalize(0), 0.0, 1e-12);
        TestTrue(TEXT("Non-inverted pedal detected bInverted=false"), StdPedal.bCalibrated && !StdPedal.bInverted);
        TestEqual(TEXT("Non-inverted pedal inside 2% deadzone stays 0.0"),
            StdPedal.ObserveAndNormalize(500), 0.0, 1e-12);
        TestEqual(TEXT("Non-inverted pedal fully pressed at 65535 reaches 1.0"),
            StdPedal.ObserveAndNormalize(65535), 1.0, 1e-12);

        // DirectInput constant-force scaling [-10000, +10000].
        TestEqual(TEXT("DI magnitude 0.0 -> 0"), ForceToDirectInputMagnitude(0.0), 0);
        TestEqual(TEXT("DI magnitude +1.0 -> +10000"), ForceToDirectInputMagnitude(1.0), 10000);
        TestEqual(TEXT("DI magnitude -1.0 -> -10000"), ForceToDirectInputMagnitude(-1.0), -10000);
        TestEqual(TEXT("DI magnitude +0.5 -> +5000"), ForceToDirectInputMagnitude(0.5), 5000);
        TestEqual(TEXT("DI magnitude +2.5 clamps to +10000"), ForceToDirectInputMagnitude(2.5), 10000);
        TestEqual(TEXT("DI magnitude NaN sanitizes to 0"),
            ForceToDirectInputMagnitude(std::numeric_limits<double>::quiet_NaN()), 0);

        // XInput IG_ path filter proof.
        uint32 VidPid = 0u;
        TestTrue(TEXT("Xbox XInput HID path with IG_ is detected and VID/PID extracted"),
            IsXInputDevicePath(TEXT("\\\\?\\HID#VID_045E&PID_02FF&IG_00#7&123456&0&0000#{4d1e55b2}"), VidPid));
        TestEqual(TEXT("Extracted XInput VID/PID matches DirectInput guidProduct.Data1"),
            VidPid, 0x02FF045Eu);
        TestFalse(TEXT("Logitech G29 wheel path without IG_ is not filtered as XInput"),
            IsXInputDevicePath(TEXT("\\\\?\\HID#VID_046D&PID_C24F#7&123456&0&0000#{4d1e55b2}"), VidPid));
    }

    // 6. Headless / automation / non-manual dormancy proof (zero threads spawned, zero crashes).
    {
        FTourWheelEnvironment Env;
        Env.bIsManualDrive = true;
        Env.bIsAutomationTesting = false;
        Env.bIsUnattended = false;
        Env.bCanEverRender = true;
        TestTrue(TEXT("Manual interactive desktop session permits hardware wheel"),
            ShouldEnableHardwareWheel(Env));

        FTourWheelEnvironment AutoEnv = Env;
        AutoEnv.bIsAutomationTesting = true;
        TestFalse(TEXT("Automation testing disables hardware wheel"), ShouldEnableHardwareWheel(AutoEnv));

        FTourWheelEnvironment HeadlessEnv = Env;
        HeadlessEnv.bCanEverRender = false;
        TestFalse(TEXT("-nullrhi headless mode disables hardware wheel"), ShouldEnableHardwareWheel(HeadlessEnv));

        FTourWheelEnvironment UnattendedEnv = Env;
        UnattendedEnv.bIsUnattended = true;
        TestFalse(TEXT("Unattended CI mode disables hardware wheel"), ShouldEnableHardwareWheel(UnattendedEnv));

        FTourWheelEnvironment AiEnv = Env;
        AiEnv.bIsManualDrive = false;
        TestFalse(TEXT("-TourAI non-manual mode disables hardware wheel"), ShouldEnableHardwareWheel(AiEnv));

        // Live FTourWheelDevice inside automation test stays strictly dormant.
        TSharedRef<FTourFfbChannel> DormantChan = MakeShared<FTourFfbChannel>();
        FTourWheelDevice WheelDevice;
        TestFalse(TEXT("FTourWheelDevice::Initialize stays dormant in automation context"),
            WheelDevice.Initialize(nullptr, DormantChan, true));
        TestFalse(TEXT("Dormant wheel device reports IsConnected=false"), WheelDevice.IsConnected());
        TestFalse(TEXT("Dormant wheel device spawns zero worker threads"), WheelDevice.IsWorkerRunning());
        TestFalse(TEXT("Dormant wheel PollInput returns bConnected=false"), WheelDevice.PollInput().bConnected);
        TestFalse(TEXT("Dormant wheel SetConstantForce returns false safely"), WheelDevice.SetConstantForce(0.5));
        WheelDevice.Shutdown();
        WheelDevice.Shutdown(); // idempotent double shutdown safety
    }

    return true;
}
#endif
