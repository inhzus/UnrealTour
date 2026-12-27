#include "TourCollisionModel.h"
#include "TourHaptics.h"
#include "../../Input/TourFfbChannel.h"
#include "../../Input/TourWheelDevice.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"
#include <atomic>
#include <limits>
#include <type_traits>

namespace TourCollisionWave2ATestInternal
{
class FWave2AMockFfbSink final : public ITourFfbSink
{
public:
    std::atomic<bool> bConnected{true};
    std::atomic<double> LastForce{0.0};
    std::atomic<int64> CallCount{0};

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
        return true;
    }
};
} // namespace TourCollisionWave2ATestInternal

// ============================================================================
// Wave 2A Test 1: 400 Hz DirectInput8 FFB CollisionTorqueNm Channel
// Verifies 64-byte cache-line FTourFfbSnapshot invariants, signed L/R polarity,
// lever-arm asymmetry, dead-center symmetry, hard wrist-safe saturation ceiling,
// exponential tau=0.055 s decay (both PT helper & 400 Hz consumer), NaN safety,
// and live lock-free SPSC worker delivery.
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCollisionWave2AFfbTest, "UnrealTour.Physics.Collision.Wave2AFfbChannel",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCollisionWave2AFfbTest::RunTest(const FString&)
{
    const auto Print = [](const FString& Msg)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR WAVE2A_FFB %s"), *Msg);
    };

    // 1. FTourFfbSnapshot 64-byte cache-line size, alignment, POD & named SI constants.
    {
        TestTrue(TEXT("FTourFfbSnapshot is trivially copyable POD"),
            std::is_trivially_copyable_v<FTourFfbSnapshot>);
        TestEqual(TEXT("FTourFfbSnapshot sizeof == 64 bytes (single cache line)"),
            static_cast<int32>(sizeof(FTourFfbSnapshot)), static_cast<int32>(TourFfbConstants::CacheLineBytes));
        TestEqual(TEXT("FTourFfbSnapshot alignof == 64 bytes"),
            static_cast<int32>(alignof(FTourFfbSnapshot)), static_cast<int32>(TourFfbConstants::CacheLineBytes));
        TestEqual(TEXT("CollisionTorqueMaxNm == 10.0 N*m safety ceiling"),
            TourFfbConstants::CollisionTorqueMaxNm, 10.0, 1e-9);
        TestEqual(TEXT("CollisionDecayTauS == 0.055 s (55 ms)"),
            TourFfbConstants::CollisionDecayTauS, 0.055, 1e-9);
        TestEqual(TEXT("TourWheelConstants::CollisionDecayTauS synced at 0.055 s"),
            TourWheelConstants::CollisionDecayTauS, 0.055, 1e-9);
        TestEqual(TEXT("TourCollisionModel::FfbCollisionDecayTauS synced at 0.055 s"),
            TourCollisionModel::FfbCollisionDecayTauS, 0.055, 1e-9);
        TestEqual(TEXT("TourCollisionModel::FfbCollisionTorqueMaxNm synced at 10.0 N*m"),
            TourCollisionModel::FfbCollisionTorqueMaxNm, 10.0, 1e-9);
    }

    // 2. Sub-threshold silence, invalid & NaN/Inf safety.
    {
        FTourCollisionEvent InvalidEv;
        InvalidEv.bValid = false;
        InvalidEv.LocalDeltaVMps = FVector(-5.0, -5.0, 0.0);
        InvalidEv.LocalPointM = FVector(1.5, 0.9, 0.0);
        InvalidEv.ClosingVnMps = 5.0;
        TestEqual(TEXT("Invalid FTourCollisionEvent produces exact 0.0 N*m"),
            TourCollisionModel::ComputeCollisionFfbTorqueNm(InvalidEv), 0.0, 1e-12);

        FTourCollisionEvent MicroEv;
        MicroEv.bValid = true;
        MicroEv.LocalDeltaVMps = FVector(-0.10, -0.20, 0.0); // |dV|=0.224 < 0.35
        MicroEv.LocalPointM = FVector(1.0, 0.95, 0.0);
        MicroEv.ClosingVnMps = 0.30;                         // < 0.45
        TestEqual(TEXT("Sub-threshold micro-jitter produces exact 0.0 N*m"),
            TourCollisionModel::ComputeCollisionFfbTorqueNm(MicroEv), 0.0, 1e-12);

        FTourCollisionEvent BadEv;
        BadEv.bValid = true;
        BadEv.LocalDeltaVMps = FVector(std::numeric_limits<double>::quiet_NaN(), -3.0, 0.0);
        BadEv.LocalPointM = FVector(1.0, std::numeric_limits<double>::infinity(), 0.0);
        BadEv.ClosingVnMps = std::numeric_limits<double>::quiet_NaN();
        TestEqual(TEXT("Non-finite FTourCollisionEvent sanitizes safely to 0.0 N*m"),
            TourCollisionModel::ComputeCollisionFfbTorqueNm(BadEv), 0.0, 1e-12);
    }

    // 3. Signed L/R polarity, exact odd symmetry, lever-arm weighting & dead-center symmetry.
    {
        // Right-side oblique hit: wall on right (+Y) pushes car left (LocalDeltaVMps.Y < 0) & slows car (X < 0).
        FTourCollisionEvent RightHit;
        RightHit.bValid = true;
        RightHit.LocalPointM = FVector(1.80, +0.92, 0.0);
        RightHit.LocalDeltaVMps = FVector(-2.50, -3.00, 0.0);
        RightHit.ClosingVnMps = 3.20;
        RightHit.Material = static_cast<uint8>(TourCollisionModel::ECollisionSurface::ArmcoBarrier);

        // Exact mirrored left-side oblique hit: wall on left (-Y) pushes car right (LocalDeltaVMps.Y > 0).
        FTourCollisionEvent LeftHit = RightHit;
        LeftHit.LocalPointM.Y = -RightHit.LocalPointM.Y;
        LeftHit.LocalDeltaVMps.Y = -RightHit.LocalDeltaVMps.Y;

        const double RightNm = TourCollisionModel::ComputeCollisionFfbTorqueNm(RightHit);
        const double LeftNm = TourCollisionModel::ComputeCollisionFfbTorqueNm(LeftHit);
        Print(FString::Printf(TEXT("polarity right=%.3fNm left=%.3fNm"), RightNm, LeftNm));

        TestTrue(TEXT("Right-side impact yields positive (+) rightward rim torque"),
            RightNm > 2.0 && RightNm <= TourFfbConstants::CollisionTorqueMaxNm);
        TestTrue(TEXT("Left-side impact yields negative (-) leftward rim torque"),
            LeftNm < -2.0 && LeftNm >= -TourFfbConstants::CollisionTorqueMaxNm);
        TestEqual(TEXT("Mirrored L/R impacts are strictly odd-symmetric"),
            RightNm + LeftNm, 0.0, 1e-9);

        // Front-axle hit produces stronger rim kick than rear-axle hit of identical lateral DeltaV.
        FTourCollisionEvent FrontSideHit;
        FrontSideHit.bValid = true;
        FrontSideHit.LocalPointM = FVector(+2.00, +0.95, 0.0);
        FrontSideHit.LocalDeltaVMps = FVector(0.0, -2.50, 0.0);
        FrontSideHit.ClosingVnMps = 2.50;

        FTourCollisionEvent RearSideHit = FrontSideHit;
        RearSideHit.LocalPointM.X = -2.00;

        const double FrontNm = TourCollisionModel::ComputeCollisionFfbTorqueNm(FrontSideHit);
        const double RearNm = TourCollisionModel::ComputeCollisionFfbTorqueNm(RearSideHit);
        TestTrue(TEXT("Front-axle lateral impact produces stronger rim kick than rear-axle impact"),
            FrontNm > RearNm + 0.5 && RearNm > 0.0);

        // Off-center longitudinal corner snag (DeltaV.Y == 0, DeltaV.X < 0, Y > 0) pulls rim right (+).
        FTourCollisionEvent RightNoseSnag;
        RightNoseSnag.bValid = true;
        RightNoseSnag.LocalPointM = FVector(+2.30, +0.65, 0.0);
        RightNoseSnag.LocalDeltaVMps = FVector(-6.00, 0.0, 0.0);
        RightNoseSnag.ClosingVnMps = 6.00;
        const double SnagRightNm = TourCollisionModel::ComputeCollisionFfbTorqueNm(RightNoseSnag);
        FTourCollisionEvent LeftNoseSnag = RightNoseSnag;
        LeftNoseSnag.LocalPointM.Y = -0.65;
        const double SnagLeftNm = TourCollisionModel::ComputeCollisionFfbTorqueNm(LeftNoseSnag);
        TestTrue(TEXT("Off-center right/left longitudinal snags produce opposite signed rim torque"),
            SnagRightNm > 1.5 && SnagLeftNm < -1.5 && FMath::IsNearlyEqual(SnagRightNm, -SnagLeftNm, 1e-9));

        // Dead-center symmetric frontal hit produces exact 0.0 N*m (no spurious left/right snap).
        FTourCollisionEvent CenterFrontal;
        CenterFrontal.bValid = true;
        CenterFrontal.LocalPointM = FVector(+2.40, 0.0, 0.0);
        CenterFrontal.LocalDeltaVMps = FVector(-12.0, 0.0, 0.0);
        CenterFrontal.ClosingVnMps = 12.0;
        TestEqual(TEXT("Dead-center frontal impact produces exact 0.0 N*m rim torque"),
            TourCollisionModel::ComputeCollisionFfbTorqueNm(CenterFrontal), 0.0, 1e-12);
    }

    // 4. Hard wrist-safe saturation cap (+/-10.0 N*m) in both PT model and 400 Hz consumer.
    {
        FTourCollisionEvent ExtremeRightSlam;
        ExtremeRightSlam.bValid = true;
        ExtremeRightSlam.LocalPointM = FVector(+2.30, +1.00, 0.0);
        ExtremeRightSlam.LocalDeltaVMps = FVector(-45.0, -35.0, 0.0);
        ExtremeRightSlam.ClosingVnMps = 55.0;

        const double CapRightNm = TourCollisionModel::ComputeCollisionFfbTorqueNm(ExtremeRightSlam);
        TestEqual(TEXT("Extreme right slam clamps cleanly to +10.0 N*m hard safety cap"),
            CapRightNm, TourFfbConstants::CollisionTorqueMaxNm, 1e-9);

        FTourCollisionEvent ExtremeLeftSlam = ExtremeRightSlam;
        ExtremeLeftSlam.LocalPointM.Y = -1.00;
        ExtremeLeftSlam.LocalDeltaVMps.Y = +35.0;
        const double CapLeftNm = TourCollisionModel::ComputeCollisionFfbTorqueNm(ExtremeLeftSlam);
        TestEqual(TEXT("Extreme left slam clamps cleanly to -10.0 N*m hard safety cap"),
            CapLeftNm, -TourFfbConstants::CollisionTorqueMaxNm, 1e-9);

        // Multi-substep injection accumulation never exceeds +/-10.0 N*m.
        double StateTorqueNm = 0.0;
        TestTrue(TEXT("InjectCollisionFfbTorque reports non-zero injection"),
            TourCollisionModel::InjectCollisionFfbTorque(StateTorqueNm, ExtremeRightSlam));
        TourCollisionModel::InjectCollisionFfbTorque(StateTorqueNm, ExtremeRightSlam);
        TestEqual(TEXT("Multi-substep accumulation stays strictly clamped at +10.0 N*m"),
            StateTorqueNm, TourFfbConstants::CollisionTorqueMaxNm, 1e-9);

        // Defense-in-depth cap inside 400 Hz EvaluateWheelFfbCommand even if snapshot holds +/-500 N*m.
        FTourFfbWorkerConfig Cfg;
        double Watchdog = 0.0;
        FTourFfbSnapshot OverSnap{};
        OverSnap.TimestampS = 50.0;
        OverSnap.FfbPeakTorqueNm = 18.0;
        OverSnap.CollisionTorqueNm = 500.0f; // deliberately out-of-range
        OverSnap.Gain = 1.0f;
        OverSnap.Damping = 0.0f;
        OverSnap.bActive = 1;
        const double CmdClamped = EvaluateWheelFfbCommand(OverSnap, 50.0, 0.0, Cfg, Watchdog);
        const double ExpectedCapNorm = TourFfbConstants::CollisionTorqueMaxNm / 18.0; // 10 / 18 = 0.5556 (< 0.85 linear)
        TestEqual(TEXT("EvaluateWheelFfbCommand enforces +/-10.0 N*m ceiling on out-of-range snapshot"),
            CmdClamped, ExpectedCapNorm, 1e-6);

        OverSnap.CollisionTorqueNm = -500.0f;
        const double CmdNegClamped = EvaluateWheelFfbCommand(OverSnap, 50.0, 0.0, Cfg, Watchdog);
        TestEqual(TEXT("EvaluateWheelFfbCommand enforces -10.0 N*m floor on negative out-of-range snapshot"),
            CmdNegClamped, -ExpectedCapNorm, 1e-6);
    }

    // 5. Exponential decay tau = 0.055 s in both PT helper & 400 Hz EvaluateWheelFfbCommand.
    {
        // 5a. PT 960 Hz helper decay verification.
        double TorqueNm = 9.0;
        const double SubstepDt = 1.0 / 960.0;
        const int32 StepsFor1Tau = 53; // 53 / 960 = 0.0552083 s
        for (int32 K = 0; K < StepsFor1Tau; ++K)
        {
            TourCollisionModel::DecayCollisionFfbTorque(TorqueNm, SubstepDt);
        }
        const double ExpectedPt = 9.0 * FMath::Exp(-(static_cast<double>(StepsFor1Tau) * SubstepDt) / 0.055);
        TestEqual(TEXT("PT DecayCollisionFfbTorque tracks exact exp(-t/0.055) across 960 Hz substeps"),
            TorqueNm, ExpectedPt, 1e-4);

        // Decays cleanly to exact 0.0 after ~1.0 s (zero lingering denormals).
        for (int32 K = 0; K < 960; ++K)
        {
            TourCollisionModel::DecayCollisionFfbTorque(TorqueNm, SubstepDt);
        }
        TestEqual(TEXT("PT DecayCollisionFfbTorque snaps cleanly to exact 0.0 after 1 s"),
            TorqueNm, 0.0, 1e-12);

        // 5b. 400 Hz EvaluateWheelFfbCommand exponential decay at AgeS = 0, 27.5 ms, 55 ms, bInvert & NaN.
        FTourFfbWorkerConfig Cfg;
        Cfg.WatchdogStaleS = 0.200; // isolate pure collision decay past 55 ms without watchdog ramp
        double Watchdog = 0.0;
        FTourFfbSnapshot ColSnap{};
        ColSnap.TimestampS = 30.0;
        ColSnap.FfbPeakTorqueNm = 18.0;
        ColSnap.CollisionTorqueNm = 9.0f; // 9 / 18 = 0.500 (strictly inside linear < 0.85 knee)
        ColSnap.Gain = 1.0f;
        ColSnap.Damping = 0.0f;
        ColSnap.bActive = 1;

        const double Cmd0 = EvaluateWheelFfbCommand(ColSnap, 30.000, 0.0, Cfg, Watchdog);
        const double CmdHalfTau = EvaluateWheelFfbCommand(ColSnap, 30.0275, 0.0, Cfg, Watchdog);
        const double Cmd1Tau = EvaluateWheelFfbCommand(ColSnap, 30.055, 0.0, Cfg, Watchdog);
        const double Cmd2Tau = EvaluateWheelFfbCommand(ColSnap, 30.110, 0.0, Cfg, Watchdog);

        Print(FString::Printf(TEXT("decay400Hz t0=%.4f t0.5=%.4f t1=%.4f (exp=%.4f) t2=%.4f"),
            Cmd0, CmdHalfTau, Cmd1Tau, 0.50 * FMath::Exp(-1.0), Cmd2Tau));
        TestEqual(TEXT("400 Hz CollisionTorqueNm at Age=0 is exact 9/18 = 0.50"), Cmd0, 0.50, 1e-6);
        TestEqual(TEXT("400 Hz CollisionTorqueNm at Age=27.5 ms is exact 0.50*exp(-0.5)"),
            CmdHalfTau, 0.50 * FMath::Exp(-0.5), 1e-5);
        TestEqual(TEXT("400 Hz CollisionTorqueNm at Age=55 ms (1 tau) is exact 0.50*exp(-1)"),
            Cmd1Tau, 0.50 * FMath::Exp(-1.0), 1e-5);
        TestEqual(TEXT("400 Hz CollisionTorqueNm at Age=110 ms (2 tau) is exact 0.50*exp(-2)"),
            Cmd2Tau, 0.50 * FMath::Exp(-2.0), 1e-5);

        ColSnap.bInvert = 1;
        TestEqual(TEXT("bInvert=1 negates CollisionTorqueNm identically"),
            EvaluateWheelFfbCommand(ColSnap, 30.000, 0.0, Cfg, Watchdog), -Cmd0, 1e-6);

        ColSnap.bInvert = 0;
        ColSnap.CollisionTorqueNm = std::numeric_limits<float>::quiet_NaN();
        TestEqual(TEXT("NaN CollisionTorqueNm sanitizes cleanly to 0.0"),
            EvaluateWheelFfbCommand(ColSnap, 30.000, 0.0, Cfg, Watchdog), 0.0, 1e-12);
    }

    // 6. Live 400 Hz FTourFfbWorker + lock-free FTourFfbChannel collision pulse delivery.
    {
        TSharedRef<FTourFfbChannel> Chan = MakeShared<FTourFfbChannel>();
        TourCollisionWave2ATestInternal::FWave2AMockFfbSink MockSink;
        FTourFfbWorkerConfig WorkerCfg;
        WorkerCfg.UpdateRateHz = 400.0;
        FTourFfbWorker Worker(Chan, &MockSink, WorkerCfg);
        Worker.Start();

        FTourFfbSnapshot Pulse{};
        Pulse.TimestampS = FPlatformTime::Seconds();
        Pulse.FfbPeakTorqueNm = 18.0;
        Pulse.CollisionTorqueNm = -7.2f; // -0.40 normalized left-side hit
        Pulse.Gain = 1.0f;
        Pulse.Damping = 0.0f;
        Pulse.bActive = 1;
        Chan->Publish(Pulse);

        double PeakNegForce = 0.0;
        for (int32 K = 0; K < 8; ++K)
        {
            FPlatformProcess::SleepNoStats(0.004f);
            PeakNegForce = FMath::Min(PeakNegForce, MockSink.LastForce.load(std::memory_order_acquire));
        }

        // Wait ~120 ms without republishing (stays decaying under tau=55 ms + 50 ms watchdog).
        FPlatformProcess::SleepNoStats(0.120f);
        const double DecayedForce = MockSink.LastForce.load(std::memory_order_acquire);
        Worker.StopAndJoin();

        Print(FString::Printf(TEXT("live_worker collision peak=%.3f decayed=%.4f"), PeakNegForce, DecayedForce));
        TestTrue(TEXT("400 Hz worker delivers signed left CollisionTorqueNm pulse (-0.40.. -0.25)"),
            PeakNegForce < -0.25 && PeakNegForce >= -0.41);
        TestTrue(TEXT("400 Hz worker decays collision pulse cleanly toward 0.0"),
            FMath::Abs(DecayedForce) < FMath::Abs(PeakNegForce) * 0.35);
    }

    return true;
}

// ============================================================================
// Wave 2A Test 2: Directional L/R Gamepad Two-Stage Thud & Continuous Scrape
// Verifies 0.45 m/s sub-threshold silence, 75%/25% L/R motor bias on left vs
// right hits, 50%/50% center symmetry, two-stage punch+tail envelope, speed &
// mass scaling, continuous scrape speed/material/decay behavior, and 100% zero
// regression during clean non-collision driving.
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCollisionWave2AHapticsTest, "UnrealTour.Physics.Collision.Wave2AHaptics",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCollisionWave2AHapticsTest::RunTest(const FString&)
{
    using namespace TourHaptics;
    using TourCollisionModel::ECollisionSurface;

    const auto Print = [](const FString& Msg)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR WAVE2A_HAPTICS %s"), *Msg);
    };

    const double Dt = 1.0 / 120.0;
    FHapticsConfig Cfg;

    // 1. Named SI constants & directional weight function verification.
    {
        TestEqual(TEXT("CollisionOnsetVnMps == 0.45 m/s"), Defaults::CollisionOnsetVnMps, 0.45, 1e-9);
        TestEqual(TEXT("CollisionSidePrimaryShare == 0.75"), Defaults::CollisionSidePrimaryShare, 0.75, 1e-9);
        TestEqual(TEXT("CollisionSideOppositeShare == 0.25"), Defaults::CollisionSideOppositeShare, 0.25, 1e-9);
        TestEqual(TEXT("CollisionPunchTauS == 0.080 s"), Defaults::CollisionPunchTauS, 0.080, 1e-9);
        TestEqual(TEXT("CollisionTailTauS == 0.240 s"), Defaults::CollisionTailTauS, 0.240, 1e-9);
        TestEqual(TEXT("CollisionScrapeOnsetVtMps == 1.0 m/s"), Defaults::CollisionScrapeOnsetVtMps, 1.0, 1e-9);

        double LeftW = 0.0, RightW = 0.0;
        ComputeCollisionSideWeights(-0.95, LeftW, RightW);
        TestEqual(TEXT("Left hit weight share L/(L+R) == 0.75"), LeftW / (LeftW + RightW), 0.75, 1e-9);
        TestEqual(TEXT("Left hit weight share R/(L+R) == 0.25"), RightW / (LeftW + RightW), 0.25, 1e-9);

        ComputeCollisionSideWeights(+0.95, LeftW, RightW);
        TestEqual(TEXT("Right hit weight share R/(L+R) == 0.75"), RightW / (LeftW + RightW), 0.75, 1e-9);
        TestEqual(TEXT("Right hit weight share L/(L+R) == 0.25"), LeftW / (LeftW + RightW), 0.25, 1e-9);

        ComputeCollisionSideWeights(0.0, LeftW, RightW);
        TestEqual(TEXT("Center hit weight share L/(L+R) == 0.50"), LeftW / (LeftW + RightW), 0.50, 1e-9);
        TestEqual(TEXT("Center hit weight symmetry L == R"), LeftW, RightW, 1e-9);
    }

    // 2. Sub-threshold (< 0.45 m/s normal impact speed) silence.
    {
        const double SubThresholds[3] = { 0.0, 0.20, 0.44 };
        for (double Vn : SubThresholds)
        {
            FHapticsState State;
            FHapticsInput In;
            In.SpeedMps = 20.0;
            In.CollisionEvent.bValid = true;
            In.CollisionEvent.ClosingVnMps = Vn;
            In.CollisionEvent.LocalDeltaVMps = FVector(0.0, Vn, 0.0);
            In.CollisionEvent.LocalPointM = FVector(0.5, -0.95, 0.0);
            In.CollisionEvent.TangentialVtMps = 0.0;
            In.CollisionEvent.Material = static_cast<uint8>(ECollisionSurface::CarChassis);

            for (int32 K = 0; K < 12; ++K)
            {
                const FHapticsOutput Out = Step(In, Dt, Cfg, State);
                TestTrue(FString::Printf(TEXT("Sub-threshold Vn=%.2f m/s stays strictly silent"), Vn),
                    Out.LeftLarge == 0.f && Out.RightLarge == 0.f &&
                    Out.LeftSmall == 0.f && Out.RightSmall == 0.f);
            }
        }
    }

    // 3. Directional 75% / 25% L/R balance on left vs right hits & symmetric 50% / 50% on center hits.
    {
        auto RunImpact = [&](const FVector& LocalPointM, double ClosingVn, double MassKg)
        {
            FHapticsState S;
            FHapticsInput In;
            In.SpeedMps = 25.0;
            In.VehicleMassKg = MassKg;
            In.CollisionEvent.bValid = true;
            In.CollisionEvent.ClosingVnMps = ClosingVn;
            In.CollisionEvent.LocalDeltaVMps = FVector(-0.3 * ClosingVn, -FMath::Sign(LocalPointM.Y) * ClosingVn, 0.0);
            In.CollisionEvent.LocalPointM = LocalPointM;
            In.CollisionEvent.TangentialVtMps = 0.0;
            In.CollisionEvent.Material = static_cast<uint8>(ECollisionSurface::ArmcoBarrier);

            // Inject collision on tick 0, then step 2 more ticks so attack envelope builds cleanly.
            FHapticsOutput Peak;
            for (int32 K = 0; K < 4; ++K)
            {
                if (K > 0) In.CollisionEvent.Reset();
                const FHapticsOutput O = Step(In, Dt, Cfg, S);
                if (FMath::Max(O.LeftLarge, O.RightLarge) > FMath::Max(Peak.LeftLarge, Peak.RightLarge))
                {
                    Peak = O;
                }
            }
            return Peak;
        };

        const FHapticsOutput LeftHit = RunImpact(FVector(0.6, -0.95, 0.0), 5.0, 1300.0);
        const FHapticsOutput RightHit = RunImpact(FVector(0.6, +0.95, 0.0), 5.0, 1300.0);
        const FHapticsOutput FrontCenter = RunImpact(FVector(+2.4, 0.0, 0.0), 5.0, 1300.0);
        const FHapticsOutput RearCenter = RunImpact(FVector(-2.3, 0.0, 0.0), 5.0, 1300.0);

        const double LeftShareL = double(LeftHit.LeftLarge) / FMath::Max(1e-6, double(LeftHit.LeftLarge + LeftHit.RightLarge));
        const double LeftShareR = double(LeftHit.RightLarge) / FMath::Max(1e-6, double(LeftHit.LeftLarge + LeftHit.RightLarge));
        const double RightShareR = double(RightHit.RightLarge) / FMath::Max(1e-6, double(RightHit.LeftLarge + RightHit.RightLarge));
        const double RightShareL = double(RightHit.LeftLarge) / FMath::Max(1e-6, double(RightHit.LeftLarge + RightHit.RightLarge));

        Print(FString::Printf(TEXT("directional left=(L=%.3f,R=%.3f share=%.1f%%/%.1f%%) right=(L=%.3f,R=%.3f) front=(%.3f,%.3f) rear=(%.3f,%.3f)"),
            LeftHit.LeftLarge, LeftHit.RightLarge, LeftShareL * 100.0, LeftShareR * 100.0,
            RightHit.LeftLarge, RightHit.RightLarge,
            FrontCenter.LeftLarge, FrontCenter.RightLarge,
            RearCenter.LeftLarge, RearCenter.RightLarge));

        TestTrue(TEXT("Left hit biases LeftLarge/RightLarge at exact 75%/25%"),
            LeftHit.LeftLarge > 0.25f &&
            FMath::Abs(LeftShareL - 0.75) < 0.005 &&
            FMath::Abs(LeftShareR - 0.25) < 0.005);
        TestTrue(TEXT("Right hit biases RightLarge/LeftLarge at exact 75%/25% and mirrors left hit"),
            RightHit.RightLarge > 0.25f &&
            FMath::Abs(RightShareR - 0.75) < 0.005 &&
            FMath::Abs(RightShareL - 0.25) < 0.005 &&
            FMath::Abs(LeftHit.LeftLarge - RightHit.RightLarge) < 1e-5f &&
            FMath::Abs(LeftHit.RightLarge - RightHit.LeftLarge) < 1e-5f);
        TestTrue(TEXT("Dead-center frontal hit is symmetric 50%/50%"),
            FrontCenter.LeftLarge > 0.15f &&
            FMath::Abs(FrontCenter.LeftLarge - FrontCenter.RightLarge) < 1e-5f);
        TestTrue(TEXT("Dead-center rear hit is symmetric 50%/50%"),
            RearCenter.LeftLarge > 0.15f &&
            FMath::Abs(RearCenter.LeftLarge - RearCenter.RightLarge) < 1e-5f);
    }

    // 4. Two-stage impact thud envelope, speed scaling & vehicle mass scaling (GT3 vs SU7 Ultra).
    {
        auto MeasureThudProfile = [&](double ClosingVn, double MassKg,
            double& OutPeakLL, double& OutAt80Ms, double& OutAt240Ms, double& OutAt2000Ms,
            double& OutPunchAt240Ms, double& OutTailAt240Ms)
        {
            FHapticsState S;
            FHapticsInput In;
            In.SpeedMps = 25.0;
            In.VehicleMassKg = MassKg;
            In.CollisionEvent.bValid = true;
            In.CollisionEvent.ClosingVnMps = ClosingVn;
            In.CollisionEvent.LocalDeltaVMps = FVector(-0.2 * ClosingVn, ClosingVn, 0.0);
            In.CollisionEvent.LocalPointM = FVector(0.8, -0.95, 0.0);
            In.CollisionEvent.Material = static_cast<uint8>(ECollisionSurface::ConcreteWall);

            OutPeakLL = OutAt80Ms = OutAt240Ms = OutAt2000Ms = 0.0;
            OutPunchAt240Ms = OutTailAt240Ms = 0.0;

            const int32 TotalTicks = 240; // 2.0 s at 120 Hz
            for (int32 K = 0; K <= TotalTicks; ++K)
            {
                if (K > 0) In.CollisionEvent.Reset();
                const FHapticsOutput O = Step(In, Dt, Cfg, S);
                OutPeakLL = FMath::Max(OutPeakLL, double(O.LeftLarge));
                if (K == 10)  OutAt80Ms = double(O.LeftLarge);   // ~83 ms (~1 punch tau)
                if (K == 29)  { OutAt240Ms = double(O.LeftLarge); OutPunchAt240Ms = S.CollisionPunchEnv[0]; OutTailAt240Ms = S.CollisionTailEnv[0]; } // ~242 ms (~1 tail tau)
                if (K == 240) OutAt2000Ms = double(O.LeftLarge); // 2.0 s
            }
        };

        double PeakLow = 0.0, P80Low = 0.0, P240Low = 0.0, P2000Low = 0.0, PunchLow = 0.0, TailLow = 0.0;
        double PeakGt3 = 0.0, P80Gt3 = 0.0, P240Gt3 = 0.0, P2000Gt3 = 0.0, PunchGt3 = 0.0, TailGt3 = 0.0;
        double PeakHi  = 0.0, P80Hi  = 0.0, P240Hi  = 0.0, P2000Hi  = 0.0, PunchHi  = 0.0, TailHi  = 0.0;
        double PeakSu7 = 0.0, P80Su7 = 0.0, P240Su7 = 0.0, P2000Su7 = 0.0, PunchSu7 = 0.0, TailSu7 = 0.0;

        MeasureThudProfile(1.0,  1300.0, PeakLow, P80Low, P240Low, P2000Low, PunchLow, TailLow);
        MeasureThudProfile(5.0,  1300.0, PeakGt3, P80Gt3, P240Gt3, P2000Gt3, PunchGt3, TailGt3);
        MeasureThudProfile(11.0, 1300.0, PeakHi,  P80Hi,  P240Hi,  P2000Hi,  PunchHi,  TailHi);
        MeasureThudProfile(5.0,  2435.0, PeakSu7, P80Su7, P240Su7, P2000Su7, PunchSu7, TailSu7);

        Print(FString::Printf(TEXT("thud gt3(5mps): peak=%.3f @80ms=%.3f @240ms=%.3f (punch=%.3f tail=%.3f) @2s=%.5f | su7(5mps): peak=%.3f @240ms=%.3f"),
            PeakGt3, P80Gt3, P240Gt3, PunchGt3, TailGt3, P2000Gt3, PeakSu7, P240Su7));

        TestTrue(TEXT("Impact thud scales monotonically with impact speed (1.0 < 5.0 < 11.0 m/s)"),
            PeakLow > 0.08 && PeakGt3 > PeakLow + 0.15 && PeakHi > PeakGt3 + 0.15);
        TestTrue(TEXT("Two-stage thud exhibits sharp initial pulse followed by longer Stage 2 chassis settle tail"),
            PeakGt3 > P80Gt3 && P80Gt3 > P240Gt3 && P240Gt3 > 0.05 &&
            TailGt3 > PunchGt3 * 4.0);
        TestTrue(TEXT("Two-stage thud decays cleanly to near-zero by 2.0 s"),
            P2000Gt3 < 1e-3 && P2000Su7 < 1e-3);
        TestTrue(TEXT("Heavier 2,435 kg SU7 Ultra delivers heavier impact thud and longer chassis settle tail than 1,300 kg GT3"),
            PeakSu7 > PeakGt3 + 0.02 && P240Su7 > P240Gt3 * 1.20);
    }

    // 5. Continuous scrape channel: onset, tangential speed scaling, L/R bias, 4-surface material modulation & clean decay.
    {
        auto RunSteadyScrape = [&](ECollisionSurface Surface, double VtMps, double SideYM, FHapticsState& OutEndState)
        {
            OutEndState.Reset();
            FHapticsInput In;
            In.SpeedMps = FMath::Max(10.0, VtMps);
            In.CollisionEvent.bValid = true;
            In.CollisionEvent.ClosingVnMps = 0.0; // pure tangential scrape (no normal thud!)
            In.CollisionEvent.TangentialVtMps = VtMps;
            In.CollisionEvent.LocalPointM = FVector(0.2, SideYM, 0.0);
            In.CollisionEvent.Material = static_cast<uint8>(Surface);

            double SumLL = 0.0, SumRL = 0.0, SumLS = 0.0, SumRS = 0.0;
            int32 Samples = 0;
            // Run 0.5 s (60 ticks) and average the steady-state second half to smooth out carrier phase.
            for (int32 K = 0; K < 60; ++K)
            {
                const FHapticsOutput O = Step(In, Dt, Cfg, OutEndState);
                if (K >= 30)
                {
                    SumLL += O.LeftLarge;
                    SumRL += O.RightLarge;
                    SumLS += O.LeftSmall;
                    SumRS += O.RightSmall;
                    ++Samples;
                }
            }
            FHapticsOutput Avg;
            Avg.LeftLarge = float(SumLL / Samples);
            Avg.RightLarge = float(SumRL / Samples);
            Avg.LeftSmall = float(SumLS / Samples);
            Avg.RightSmall = float(SumRS / Samples);
            return Avg;
        };

        FHapticsState TmpState;
        // 5a. Sub-threshold tangential speed (< 1.0 m/s) stays strictly silent.
        const FHapticsOutput ScrapeSub = RunSteadyScrape(ECollisionSurface::ConcreteWall, 0.85, -0.95, TmpState);
        TestTrue(TEXT("Continuous scrape stays strictly silent below 1.0 m/s tangential onset"),
            ScrapeSub.IsZero(1e-6f));

        // 5b. Tangential speed monotonic scaling (2.0 < 10.0 < 22.0 m/s).
        const FHapticsOutput ScrapeSlow = RunSteadyScrape(ECollisionSurface::ArmcoBarrier, 2.0, -0.95, TmpState);
        const FHapticsOutput ScrapeMid  = RunSteadyScrape(ECollisionSurface::ArmcoBarrier, 10.0, -0.95, TmpState);
        const FHapticsOutput ScrapeFast = RunSteadyScrape(ECollisionSurface::ArmcoBarrier, 22.0, -0.95, TmpState);
        TestTrue(TEXT("Continuous scrape scales monotonically with tangential slide speed"),
            ScrapeSlow.LeftLarge > 0.04f &&
            ScrapeMid.LeftLarge > ScrapeSlow.LeftLarge + 0.08f &&
            ScrapeFast.LeftLarge > ScrapeMid.LeftLarge + 0.08f &&
            ScrapeFast.LeftSmall > ScrapeMid.LeftSmall + 0.08f);

        // 5c. Directional 75% / 25% L/R balance on left vs right wall scrape.
        const FHapticsOutput ScrapeRight = RunSteadyScrape(ECollisionSurface::ArmcoBarrier, 12.0, +0.95, TmpState);
        const FHapticsOutput ScrapeLeft  = RunSteadyScrape(ECollisionSurface::ArmcoBarrier, 12.0, -0.95, TmpState);
        const double ScrapeLShare = double(ScrapeLeft.LeftLarge) / FMath::Max(1e-6, double(ScrapeLeft.LeftLarge + ScrapeLeft.RightLarge));
        const double ScrapeRShare = double(ScrapeRight.RightLarge) / FMath::Max(1e-6, double(ScrapeRight.LeftLarge + ScrapeRight.RightLarge));
        TestTrue(TEXT("Continuous scrape preserves directional 75%/25% L/R balance on both heavy and light motors"),
            FMath::Abs(ScrapeLShare - 0.75) < 0.01 &&
            FMath::Abs(ScrapeRShare - 0.75) < 0.01 &&
            ScrapeLeft.LeftSmall > ScrapeLeft.RightSmall * 2.8f &&
            ScrapeRight.RightSmall > ScrapeRight.LeftSmall * 2.8f);

        // 5d. Distinct material modulation across Concrete / Armco / Tyre / CarChassis at identical Vt=14 m/s.
        FHapticsState ConcreteEndState;
        const FHapticsOutput ScrapeConcrete = RunSteadyScrape(ECollisionSurface::ConcreteWall, 14.0, -0.95, ConcreteEndState);
        const FHapticsOutput ScrapeArmco    = RunSteadyScrape(ECollisionSurface::ArmcoBarrier, 14.0, -0.95, TmpState);
        const FHapticsOutput ScrapeChassis  = RunSteadyScrape(ECollisionSurface::CarChassis,   14.0, -0.95, TmpState);
        const FHapticsOutput ScrapeTyre     = RunSteadyScrape(ECollisionSurface::TyreBarrier,  14.0, -0.95, TmpState);

        Print(FString::Printf(TEXT("scrape@14mps Concrete=(H=%.3f,L=%.3f) Armco=(H=%.3f,L=%.3f) Chassis=(H=%.3f,L=%.3f) Tyre=(H=%.3f,L=%.3f)"),
            ScrapeConcrete.LeftLarge, ScrapeConcrete.LeftSmall,
            ScrapeArmco.LeftLarge, ScrapeArmco.LeftSmall,
            ScrapeChassis.LeftLarge, ScrapeChassis.LeftSmall,
            ScrapeTyre.LeftLarge, ScrapeTyre.LeftSmall));

        TestTrue(TEXT("Concrete wall scrape produces highest heavy & light grit rumble"),
            ScrapeConcrete.LeftLarge > ScrapeArmco.LeftLarge + 0.03f &&
            ScrapeConcrete.LeftSmall > ScrapeArmco.LeftSmall + 0.03f);
        TestTrue(TEXT("Armco guardrail scrape is stronger than painted CarChassis door rub"),
            ScrapeArmco.LeftLarge > ScrapeChassis.LeftLarge + 0.03f &&
            ScrapeArmco.LeftSmall > ScrapeChassis.LeftSmall + 0.02f);
        TestTrue(TEXT("Tyre barrier scrape produces strong heavy rubber drag with muffled light-motor rasp"),
            ScrapeTyre.LeftLarge > ScrapeChassis.LeftLarge + 0.05f &&
            ScrapeTyre.LeftSmall < ScrapeChassis.LeftSmall * 0.55f);

        // 5e. Clean decay to exact 0.0 when wall contact ends.
        FHapticsInput ReleaseIn;
        ReleaseIn.SpeedMps = 20.0;
        ReleaseIn.CollisionEvent.Reset();
        FHapticsOutput FinalRelease;
        for (int32 K = 0; K < 180; ++K) // 1.5 s after pulling away from wall
        {
            FinalRelease = Step(ReleaseIn, Dt, Cfg, ConcreteEndState);
        }
        TestTrue(TEXT("Continuous scrape decays cleanly to exact 0.0 when contact ends"),
            FinalRelease.IsZero(1e-5f) &&
            ConcreteEndState.ScrapeHeavyEnv[0] == 0.0 &&
            ConcreteEndState.ScrapeLightEnv[0] == 0.0);
    }

    // 6. Zero regression during clean driving (kerb, front slip, ABS, TC, burnout, drift, gravel, floor, aero)
    //    plus instant silence & NaN/Inf sanitization safety.
    {
        FHapticsState StateBase, StateWave2A;
        FHapticsInput BaseIn;
        BaseIn.SpeedMps = 52.0;
        BaseIn.Contacts = 4;
        BaseIn.WheelLoadN[0] = 4200.0; BaseIn.WheelLoadN[1] = 3900.0;
        BaseIn.WheelLoadN[2] = 4600.0; BaseIn.WheelLoadN[3] = 4500.0;
        BaseIn.WheelHeightRangeM[0] = 0.032;
        BaseIn.WheelKerbFraction[0] = 0.75;
        BaseIn.WheelSlipAngleRad[0] = 0.14;
        BaseIn.WheelSlipAngleRad[1] = 0.11;
        BaseIn.bAbsActive = true;
        BaseIn.WheelAbsDuty[0] = BaseIn.WheelAbsDuty[1] = 0.55;
        BaseIn.bTcActive = true;
        BaseIn.AssistDriveCut = 0.25;
        BaseIn.FloorVerticalForceN = 2200.0;

        FHapticsInput NoColIn = BaseIn;
        NoColIn.CollisionEvent.Reset(); // bValid == false
        NoColIn.VehicleMassKg = 2435.0; // must have zero effect when no collision is active

        bool bBitIdentical = true;
        for (int32 K = 0; K < 40; ++K)
        {
            const FHapticsOutput OBase = Step(BaseIn, 1.0 / 60.0, Cfg, StateBase);
            const FHapticsOutput OWave = Step(NoColIn, 1.0 / 60.0, Cfg, StateWave2A);
            if (OBase.LeftLarge != OWave.LeftLarge || OBase.LeftSmall != OWave.LeftSmall ||
                OBase.RightLarge != OWave.RightLarge || OBase.RightSmall != OWave.RightSmall)
            {
                bBitIdentical = false;
                break;
            }
        }
        TestTrue(TEXT("Clean driving without active collision preserves 100% bit-identical existing haptics"),
            bBitIdentical);

        // NaN/Inf in CollisionEvent & VehicleMassKg + bSuppressOutput instant zeroing.
        const double QNan = std::numeric_limits<double>::quiet_NaN();
        const double Inf = std::numeric_limits<double>::infinity();
        FHapticsState BadState;
        FHapticsInput BadIn;
        BadIn.VehicleMassKg = QNan;
        BadIn.CollisionEvent.bValid = true;
        BadIn.CollisionEvent.ClosingVnMps = Inf;
        BadIn.CollisionEvent.TangentialVtMps = QNan;
        BadIn.CollisionEvent.LocalPointM = FVector(QNan, Inf, -Inf);
        BadIn.CollisionEvent.LocalDeltaVMps = FVector(Inf, QNan, QNan);
        const FHapticsOutput BadOut = Step(BadIn, Dt, Cfg, BadState);
        TestTrue(TEXT("Non-finite CollisionEvent & VehicleMassKg produce finite clamped output"),
            FMath::IsFinite(BadOut.LeftLarge) && FMath::IsFinite(BadOut.RightLarge) &&
            FMath::IsFinite(BadOut.LeftSmall) && FMath::IsFinite(BadOut.RightSmall));

        // Active collision immediately silenced by bSuppressOutput.
        FHapticsState SupState;
        FHapticsInput ActiveCol;
        ActiveCol.SpeedMps = 30.0;
        ActiveCol.CollisionEvent.bValid = true;
        ActiveCol.CollisionEvent.ClosingVnMps = 8.0;
        ActiveCol.CollisionEvent.TangentialVtMps = 15.0;
        ActiveCol.CollisionEvent.LocalPointM = FVector(1.0, -0.95, 0.0);
        ActiveCol.CollisionEvent.Material = static_cast<uint8>(ECollisionSurface::ConcreteWall);
        const FHapticsOutput ActiveOut = Step(ActiveCol, Dt, Cfg, SupState);
        ActiveCol.bSuppressOutput = true;
        const FHapticsOutput SupOut = Step(ActiveCol, Dt, Cfg, SupState);
        TestTrue(TEXT("bSuppressOutput immediately zeroes active collision thud and scrape state"),
            ActiveOut.LeftLarge > 0.1f && SupOut.IsZero(1e-6f) &&
            SupState.CollisionPunchEnv[0] == 0.0 && SupState.CollisionTailEnv[0] == 0.0 &&
            SupState.ScrapeHeavyEnv[0] == 0.0 && SupState.ScrapeLightEnv[0] == 0.0);
    }

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
