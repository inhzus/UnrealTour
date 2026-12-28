#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourBrakeController.h"
#include "TourContact.h"
#include "TourVehicle.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include <type_traits>

#if WITH_DEV_AUTOMATION_TESTS

// Bot Item 427 — Physics 1.0 Pillar A (physics-1) Deterministic Powertrain & Brake Table Unit Tests:
// Verifies every Physics 1.0 Pillar A deliverable and named SI constant across all 5 FIA GT3 cars:
//   1. Zero-allocation C^1 Fritsch-Carlson PCHIP torque curves (exact knot match, C^1 derivative
//      continuity at every interior knot, strict monotonicity & zero overshoot, BoP peak parity).
//   2. Bosch MS6.4 soft-retard + rhythmic 32 Hz FIA rev limiter (active VS.LimiterPhase,
//      30-33 Hz pulse frequency, 35-70 RPM in-gear ripple, free-rev overspeed cap, Wave 0 sync).
//   3. Per-car progressive DBW throttle maps (NA ITB/V10/V8 vs TT I6/V8 differentiation & tau)
//      and physically calibrated coast engine braking (mechanical friction + manifold pumping).
//   4. ShiftCutDurationS SSOT (zero ShiftTimeS silent truncation) & 3->2 downshift jerk <= 3.67 g/s.
//   5. Constexpr POD FGt3BrakeTable registry exact per-car equivalence & monotonic ApplyAbsMode.
//   6. Xiaomi SU7 Ultra EV untouched pedal/telemetry invariant.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics10PowertrainTest,
    "UnrealTour.Physics.Physics10PowertrainPillarA",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics10PowertrainTest::RunTest(const FString&)
{
    using namespace TourUltra;
    using namespace TourVehicleRegistry;

    // Compile-time POD guarantees (zero heap allocation inside 960 Hz Chaos callback).
    static_assert(std::is_trivially_copyable_v<FEngineTorqueCurve>, "FEngineTorqueCurve must remain trivially copyable POD");
    static_assert(std::is_trivially_copyable_v<FPowertrainCalibration>, "FPowertrainCalibration must remain trivially copyable POD");
    static_assert(std::is_trivially_copyable_v<FOutput>, "FOutput must remain trivially copyable POD");
    static_assert(std::is_trivially_copyable_v<TourBrakeController::FGt3BrakeProfile>, "FGt3BrakeProfile must remain trivially copyable POD");
    static_assert(TourBrakeController::FGt3BrakeTable::NumVehicles == 5, "FGt3BrakeTable must cover all 5 FIA GT3 vehicles");

    const ETourVehicleId AllGt3Ids[5] = {
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R,
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3,
    };

    const auto Print = [](const FString& Msg)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS10_PA %s"), *Msg);
    };

    auto RunPureStep = [](FVehicleState& VS, double SpeedMps, double Pedal, double Brake, double Dt) -> FOutput
    {
        FContact C[4];
        for (int32 I = 0; I < 4; ++I)
        {
            C[I] = FContact{};
            C[I].LoadN = 3300.;
            C[I].SpeedMps = SpeedMps;
            C[I].Asphalt = true;
            C[I].GripScale = 1.;
            C[I].MeanGripN = -1.;
        }
        FBattery Pack;
        return Step(C, SpeedMps, Pedal, Brake, Pack, &VS, Dt);
    };

    auto FlatRoad = [](FVector, double& Beyond) -> double
    {
        Beyond = -1.0;
        return 0.0;
    };
    auto NoOpObserve = [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {};
    auto MakeGt3Body = [](const FVehicleEntry& Entry, const FVehicleProfile& Prof, double SpeedMps) -> TourContact::FBody
    {
        TourContact::FBody B;
        B.X = FVector(0.0, 0.0, 0.50);
        B.V = FVector(SpeedMps, 0.0, 0.0);
        B.W = FVector::ZeroVector;
        B.R = FQuat::Identity;
        B.MassKg = Prof.MassKg;
        B.Gravity = -9.81;
        const FVector BoxI = TourSuspension::ComputeBoxInertia(Prof.MassKg, Entry.LengthM, Entry.WidthM, 0.64);
        const FVector Scale = TourVehicle::FSuspensionSpec::ForVehicle(Entry.VehicleId).InertiaTensorScale;
        B.Moment = FVector(BoxI.X * Scale.X, BoxI.Y * Scale.Y, BoxI.Z * Scale.Z);
        return B;
    };

    // =========================================================================
    // 1. Zero-Allocation C^1 Monotone PCHIP GT3 Torque Curves (All 5 GT3s)
    // =========================================================================
    {
        constexpr double RpmToRadS = 2.0 * UE_DOUBLE_PI / 60.0;
        for (const ETourVehicleId Id : AllGt3Ids)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FEngineTorqueCurve Curve = FEngineTorqueCurve::ForVehicle(Id);

            TestTrue(FString::Printf(TEXT("PCHIP %s slopes precomputed & valid"), Entry.Id),
                Curve.bSlopesValid && Curve.Count >= 12);

            // 1a. Exact knot interpolation and C^1 derivative continuity at every interior knot.
            int32 PeakKnotIdx = 0;
            for (int32 K = 0; K < Curve.Count; ++K)
            {
                const double ValAtKnot = Curve.Evaluate(Curve.Points[K].Rpm);
                TestTrue(FString::Printf(TEXT("PCHIP %s exact knot %d (%.0f RPM)"), Entry.Id, K, Curve.Points[K].Rpm),
                    FMath::IsNearlyEqual(ValAtKnot, Curve.Points[K].TorqueNm, 1.e-9));
                if (Curve.Points[K].TorqueNm > Curve.Points[PeakKnotIdx].TorqueNm)
                {
                    PeakKnotIdx = K;
                }
            }

            double MaxDerivJump = 0.0;
            double MaxFdErr = 0.0;
            constexpr double Eps = 1.e-3;
            for (int32 K = 1; K < Curve.Count - 1; ++K)
            {
                const double X = Curve.Points[K].Rpm;
                const double LeftDeriv = Curve.EvaluateDerivative(X - Eps);
                const double RightDeriv = Curve.EvaluateDerivative(X + Eps);
                const double Jump = FMath::Abs(RightDeriv - LeftDeriv);
                MaxDerivJump = FMath::Max(MaxDerivJump, Jump);

                const double FdSlope = (Curve.Evaluate(X + Eps) - Curve.Evaluate(X - Eps)) / (2.0 * Eps);
                MaxFdErr = FMath::Max(MaxFdErr, FMath::Abs(FdSlope - Curve.Slopes[K]));
            }
            TestTrue(FString::Printf(TEXT("PCHIP %s C^1 derivative continuous across all interior knots (maxJump=%.2e, maxFdErr=%.2e)"),
                    Entry.Id, MaxDerivJump, MaxFdErr),
                MaxDerivJump < 1.e-3 && MaxFdErr < 1.e-3);

            // 1b. Strict shape-preserving monotonicity (no overshoot above peak torque knot)
            //     and genuine cubic curvature vs legacy piecewise linear.
            const double PeakKnotTorque = Curve.Points[PeakKnotIdx].TorqueNm;
            const double PeakKnotRpm = Curve.Points[PeakKnotIdx].Rpm;
            bool bMonotoneRising = true;
            bool bMonotoneFalling = true;
            double MaxOvershoot = 0.0;
            double MaxDiffFromLinear = 0.0;

            double PrevTorque = Curve.Evaluate(Curve.Points[0].Rpm);
            for (int32 RpmInt = int32(Curve.Points[0].Rpm) + 10; RpmInt <= int32(Curve.Points[Curve.Count - 1].Rpm); RpmInt += 10)
            {
                const double Rpm = double(RpmInt);
                const double T = Curve.Evaluate(Rpm);
                if (T > PeakKnotTorque)
                {
                    MaxOvershoot = FMath::Max(MaxOvershoot, T - PeakKnotTorque);
                }
                if (Rpm <= PeakKnotRpm && T < PrevTorque - 1.e-9) bMonotoneRising = false;
                if (Rpm > PeakKnotRpm && T > PrevTorque + 1.e-9) bMonotoneFalling = false;
                PrevTorque = T;
            }
            for (int32 K = 0; K < Curve.Count - 1; ++K)
            {
                const double MidRpm = 0.5 * (Curve.Points[K].Rpm + Curve.Points[K + 1].Rpm);
                const double LinMid = 0.5 * (Curve.Points[K].TorqueNm + Curve.Points[K + 1].TorqueNm);
                MaxDiffFromLinear = FMath::Max(MaxDiffFromLinear, FMath::Abs(Curve.Evaluate(MidRpm) - LinMid));
            }

            // 1c. Verify BoP peak power matches registry PeakPowerW & PowerPeakRpm within +/- 0.5 kW / 50 RPM.
            double PeakPowerW = 0.0;
            double PeakPowerRpm = 0.0;
            for (int32 RpmInt = 1000; RpmInt <= int32(Entry.RedlineRpm) + 150; RpmInt += 50)
            {
                const double P = Curve.Evaluate(double(RpmInt)) * double(RpmInt) * RpmToRadS;
                if (P > PeakPowerW) { PeakPowerW = P; PeakPowerRpm = double(RpmInt); }
            }

            Print(FString::Printf(
                TEXT("pchip car=%s peakT=%.1f@%.0f peakP=%.2fkW@%.0f maxJump=%.2e maxLinDiff=%.2fNm"),
                Entry.Id, PeakKnotTorque, PeakKnotRpm, PeakPowerW * 0.001, PeakPowerRpm, MaxDerivJump, MaxDiffFromLinear));

            TestTrue(FString::Printf(TEXT("PCHIP %s strictly monotone with zero overshoot and smooth cubic curvature"), Entry.Id),
                bMonotoneRising && bMonotoneFalling && MaxOvershoot < 1.e-9 && MaxDiffFromLinear > 0.5);
            TestTrue(FString::Printf(TEXT("PCHIP %s BoP peak power %.2f kW @ %.0f RPM matches registry (%.2f kW @ %.0f RPM)"),
                    Entry.Id, PeakPowerW * 0.001, PeakPowerRpm, Entry.PeakPowerW * 0.001, Entry.PowerPeakRpm),
                FMath::IsNearlyEqual(PeakPowerW * 0.001, Entry.PeakPowerW * 0.001, 0.5) &&
                FMath::IsNearlyEqual(PeakPowerRpm, Entry.PowerPeakRpm, 50.0));
        }
    }

    // =========================================================================
    // 2. Bosch MS6.4 Soft-Retard + 32 Hz Rhythmic FIA Rev Limiter & Wave 0 Sync
    // =========================================================================
    {
        TestTrue(TEXT("Gt3LimiterFreqHz lies inside FIA Bosch MS6.4 30-33 Hz band"),
            Gt3LimiterFreqHz >= 30.0 && Gt3LimiterFreqHz <= 33.0);

        constexpr double Dt960 = 1.0 / 960.0;
        constexpr double Dt240 = 1.0 / 240.0;

        for (const ETourVehicleId Id : AllGt3Ids)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);

            // 2a. Soft-retard onset sits strictly above UpshiftRpm (zero BoP upshift loss),
            //     and smoothly attenuates combustion torque inside [Redline-90, Redline-10].
            TestTrue(FString::Printf(TEXT("Limiter %s soft-retard onset (%.0f) > UpshiftRpm (%.0f)"),
                    Entry.Id, Prof.RedlineRpm - Gt3LimiterSoftBandRpm, Prof.UpshiftRpm),
                Prof.RedlineRpm - Gt3LimiterSoftBandRpm > Prof.UpshiftRpm);

            {
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.bManualShiftMode = true;
                VS.Gear = 0; VS.PendingGear = 0;
                VS.EngineThrottle = 1.0;
                VS.TurboBoostNorm = 1.0;

                // Evaluate below soft band (UpshiftRpm) vs top of soft band (Redline - 15).
                VS.EngineRpm = Prof.UpshiftRpm;
                const FOutput OutClean = RunPureStep(VS, 40.0, 1.0, 0.0, Dt960);
                const double ExpectedCleanTq = Prof.EngineTorqueCurve.Evaluate(Prof.UpshiftRpm);

                VS.EngineRpm = Prof.RedlineRpm - 30.0;
                VS.bLimiterActive = false;
                VS.EngineThrottle = 1.0;
                VS.TurboBoostNorm = 1.0;
                const FOutput OutSoft = RunPureStep(VS, 40.0, 1.0, 0.0, Dt960);
                const double ExpectedFullAtSoft = Prof.EngineTorqueCurve.Evaluate(Prof.RedlineRpm - 30.0);

                TestTrue(FString::Printf(TEXT("Limiter %s soft-retard attenuates torque at Redline-30 (%.1f < %.1f) while bLimiterActive==false"),
                        Entry.Id, OutSoft.TorqueNm[0], ExpectedFullAtSoft),
                    !OutClean.bLimiterActive &&
                    FMath::IsNearlyEqual(OutClean.TorqueNm[0], ExpectedCleanTq, 2.0) &&
                    !OutSoft.bLimiterActive &&
                    OutSoft.TorqueNm[0] < ExpectedFullAtSoft * 0.96 &&
                    OutSoft.TorqueNm[0] >= ExpectedFullAtSoft * (Gt3LimiterSoftMinScale - 0.02));
            }

            // 2b. Verify active VS.LimiterPhase oscillation at exact 30-33 Hz while in hard cut.
            {
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.bManualShiftMode = true;
                VS.Gear = 0; VS.PendingGear = 0;
                VS.EngineRpm = Prof.RedlineRpm - 15.0;
                VS.EngineThrottle = 1.0;
                VS.TurboBoostNorm = 1.0;
                VS.bLimiterActive = true;
                VS.LimiterPhase = 0.0;

                int32 FirePulseEdges = 0;
                int32 CutSamples = 0;
                int32 FireSamples = 0;
                bool bPrevFiring = false;
                bool bPhaseWrapped = false;
                double PrevPhase = 0.0;

                constexpr int32 OneSecSteps = 960;
                for (int32 K = 0; K < OneSecSteps; ++K)
                {
                    // Pin crank speed inside rhythmic hard-cut zone to directly measure oscillator frequency.
                    VS.EngineRpm = Prof.RedlineRpm - 15.0;
                    VS.EngineThrottle = 1.0;
                    VS.TurboBoostNorm = 1.0;
                    const FOutput O = RunPureStep(VS, 40.0, 1.0, 0.0, Dt960);
                    TestTrue(TEXT("Wave 0 bLimiterActive mirrors VS.bLimiterActive during hard cut"),
                        O.bLimiterActive == VS.bLimiterActive && O.bLimiterActive);
                    if (VS.LimiterPhase < PrevPhase) bPhaseWrapped = true;
                    PrevPhase = VS.LimiterPhase;

                    const bool bFiringNow = (O.TorqueNm[0] > 10.0);
                    if (bFiringNow) ++FireSamples; else ++CutSamples;
                    if (bFiringNow && !bPrevFiring) ++FirePulseEdges;
                    bPrevFiring = bFiringNow;
                }

                TestTrue(FString::Printf(TEXT("Limiter %s oscillator runs at %d Hz in [30, 33] Hz (cut=%d fire=%d wrapped=%d)"),
                        Entry.Id, FirePulseEdges, CutSamples, FireSamples, bPhaseWrapped ? 1 : 0),
                    bPhaseWrapped && FirePulseEdges >= 30 && FirePulseEdges <= 33 &&
                    CutSamples > FireSamples && FireSamples > 150);
            }

            // 2c. Closed-loop 960 Hz 2nd-gear WOT on redline: verify smooth 35-70 RPM ripple
            //     (eliminating legacy 98-101 RPM bang-bang sawtooth) & Wave 0 telemetry cleanliness.
            {
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.bManualShiftMode = true;
                VS.Gear = 2;
                VS.PendingGear = 2;
                VS.ClutchEngagement = 1.0;
                const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
                const double TotalRatio2 = Prof.GearRatios[1] * Prof.FinalDrive;
                const double StartMps = ((Prof.RedlineRpm - 200.0) * (2.0 * UE_DOUBLE_PI / 60.0)) * RearR / TotalRatio2;
                VS.EngineRpm = Prof.RedlineRpm - 200.0;
                TourContact::FBody B = MakeGt3Body(Entry, Prof, StartMps);
                FBattery Pack;

                double LimMinRpm = 1.e9;
                double LimMaxRpm = 0.0;
                bool bSawLimiterActive = false;
                bool bTelemetryFinite = true;
                for (int32 K = 0; K < 360; ++K) // 1.50 s at 240 Hz (4 substeps = 960 Hz inner)
                {
                    TourContact::FControls C;
                    C.Pedal = 1.0;
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt240, 4, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt240);
                    if (Res.Power.bLimiterActive) bSawLimiterActive = true;
                    bTelemetryFinite = bTelemetryFinite &&
                        FMath::IsFinite(Res.Power.SignedDrivelineTorqueNm) &&
                        FMath::IsFinite(Res.Power.EngineThrottleActual) &&
                        FMath::IsFinite(Res.Power.ShaftRpm) &&
                        FMath::IsFinite(Res.Power.RpmRatePerSec);
                    if (K >= 120)
                    {
                        LimMinRpm = FMath::Min(LimMinRpm, VS.EngineRpm);
                        LimMaxRpm = FMath::Max(LimMaxRpm, VS.EngineRpm);
                    }
                }
                const double RippleRpm = LimMaxRpm - LimMinRpm;
                Print(FString::Printf(TEXT("limiter_2nd car=%s min=%.1f max=%.1f ripple=%.1f RPM"),
                    Entry.Id, LimMinRpm, LimMaxRpm, RippleRpm));
                TestTrue(FString::Printf(TEXT("Limiter %s 2nd-gear ripple %.1f RPM inside Physics 1.0 target [35, 70] RPM"),
                        Entry.Id, RippleRpm),
                    bSawLimiterActive && bTelemetryFinite &&
                    RippleRpm >= 35.0 && RippleRpm <= 70.0 &&
                    LimMaxRpm < Prof.RedlineRpm + 80.0);
            }

            // 2d. Standing-start free-rev (clutch open) stays bounded below Redline + 100 RPM.
            {
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.bStartHold = true;
                VS.EngineRpm = Prof.RedlineRpm - 300.0;
                double MaxFreeRevRpm = 0.0;
                bool bFreeRevLimited = false;
                for (int32 K = 0; K < 960; ++K)
                {
                    const FOutput O = RunPureStep(VS, 0.0, 1.0, 0.0, Dt960);
                    MaxFreeRevRpm = FMath::Max(MaxFreeRevRpm, O.EngineRpm);
                    if (O.bLimiterActive) bFreeRevLimited = true;
                }
                TestTrue(FString::Printf(TEXT("Limiter %s free-rev bounded (max=%.1f < redline+100=%.1f)"),
                        Entry.Id, MaxFreeRevRpm, Prof.RedlineRpm + 100.0),
                    bFreeRevLimited && MaxFreeRevRpm < Prof.RedlineRpm + 100.0);
            }
        }
    }

    // =========================================================================
    // 3. Per-Car Progressive DBW Throttle Maps & Physical Coast Engine Braking
    // =========================================================================
    {
        double MidDemand[5] = {};
        double Step30msThr[5] = {};
        double CoastTorque85[5] = {};

        for (int32 I = 0; I < 5; ++I)
        {
            const ETourVehicleId Id = AllGt3Ids[I];
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const FPowertrainCalibration& Cal = Prof.Powertrain;

            TestTrue(FString::Printf(TEXT("DBW %s calibrated & endpoints exact (0->0, 1->1)"), Entry.Id),
                Cal.bConfigured &&
                FMath::IsNearlyZero(Cal.EvaluateThrottleMap(0.0), 1.e-12) &&
                FMath::IsNearlyEqual(Cal.EvaluateThrottleMap(1.0), 1.0, 1.e-12));

            // Strict monotonicity of DBW curve across [0, 1].
            bool bDbwMonotone = true;
            double PrevD = -1.0;
            for (int32 S = 0; S <= 20; ++S)
            {
                const double D = Cal.EvaluateThrottleMap(S * 0.05);
                if (D <= PrevD) bDbwMonotone = false;
                PrevD = D;
            }
            TestTrue(FString::Printf(TEXT("DBW %s strictly monotone increasing"), Entry.Id), bDbwMonotone);

            MidDemand[I] = Cal.EvaluateThrottleMap(0.5);

            // Live 30 ms step response at 50% pedal through UltraDrive::Step (tests both map + ThrottleBodyTauS).
            {
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.bManualShiftMode = true;
                VS.Gear = 3; VS.PendingGear = 3;
                VS.ClutchEngagement = 1.0;
                VS.EngineRpm = 5000.0;
                FOutput O;
                for (int32 K = 0; K < 29; ++K) // ~30.2 ms @ 960 Hz
                {
                    O = RunPureStep(VS, 40.0, 0.50, 0.0, 1.0 / 960.0);
                }
                Step30msThr[I] = O.EngineThrottleActual;
            }

            // Physical coast engine braking: strictly increases with RPM, strictly decreases as throttle opens.
            const double DragIdle = Cal.EvaluateCoastDragNm(Prof.IdleRpm, 0.0);
            const double DragHighClosed = Cal.EvaluateCoastDragNm(Prof.RedlineRpm * 0.85, 0.0);
            const double DragHighHalf = Cal.EvaluateCoastDragNm(Prof.RedlineRpm * 0.85, 0.45);
            const double DragHighWot = Cal.EvaluateCoastDragNm(Prof.RedlineRpm * 0.85, 1.0);
            TestTrue(FString::Printf(TEXT("CoastDrag %s increases with RPM (%.1f < %.1f) and drops smoothly with throttle (%.1f > %.1f > %.1f > 5)"),
                    Entry.Id, DragIdle, DragHighClosed, DragHighClosed, DragHighHalf, DragHighWot),
                DragHighClosed > DragIdle + 15.0 &&
                DragHighClosed > DragHighHalf &&
                DragHighHalf > DragHighWot &&
                DragHighWot > 5.0);

            // Live overrun SignedDrivelineTorqueNm at 85% redline closed throttle.
            {
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.bManualShiftMode = true;
                VS.Gear = 3; VS.PendingGear = 3;
                VS.ClutchEngagement = 1.0;
                const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
                const double Rpm85 = Prof.RedlineRpm * 0.85;
                const double Speed85 = (Rpm85 * (2.0 * UE_DOUBLE_PI / 60.0)) * RearR / (Prof.GearRatios[2] * Prof.FinalDrive);
                VS.EngineRpm = Rpm85;
                FOutput O;
                for (int32 K = 0; K < 120; ++K)
                {
                    O = RunPureStep(VS, Speed85, 0.0, 0.0, 1.0 / 960.0);
                }
                CoastTorque85[I] = -O.SignedDrivelineTorqueNm; // positive magnitude of overrun braking torque
            }

            Print(FString::Printf(TEXT("dbw_coast car=%s mid50=%.3f tau=%.0fms step30ms=%.3f coastDrag85=%.1fNm liveOverrun=%.1fNm"),
                Entry.Id, MidDemand[I], Cal.ThrottleBodyTauS * 1000.0, Step30msThr[I], DragHighClosed, CoastTorque85[I]));
        }

        // Exact 5-GT3 DBW ordering: NA ITB 992 > NA V10 Huracan > NA V8 AMG > TT V8 McLaren > TT I6 BMW.
        TestTrue(TEXT("5-GT3 DBW 50% pedal map differentiates NA vs TT: 992 > Huracan > AMG > McLaren > BMW"),
            MidDemand[1] > MidDemand[0] &&
            MidDemand[0] > MidDemand[2] &&
            MidDemand[2] > MidDemand[4] &&
            MidDemand[4] > MidDemand[3]);

        // Live 30 ms step response confirms NA throttle crispness strictly exceeds TT cars.
        TestTrue(TEXT("5-GT3 live 30 ms throttle response: 992 > Huracan > AMG > McLaren > BMW"),
            Step30msThr[1] > Step30msThr[0] &&
            Step30msThr[0] > Step30msThr[2] &&
            Step30msThr[2] > Step30msThr[4] &&
            Step30msThr[4] > Step30msThr[3]);

        // Live closed-throttle coast engine braking differentiates displacement & NA vs TT:
        // AMG 6.2L V8 > Huracan 5.2L V10 > 992 4.2L Flat-6 > McLaren 4.0L TT V8 > BMW M4 3.0L TT I6.
        TestTrue(TEXT("5-GT3 live overrun engine braking: AMG 6.2 V8 > Huracan V10 > 992 Flat-6 > McLaren TT V8 > BMW TT I6"),
            CoastTorque85[2] > CoastTorque85[0] + 8.0 &&
            CoastTorque85[0] > CoastTorque85[1] + 5.0 &&
            CoastTorque85[1] > CoastTorque85[4] + 4.0 &&
            CoastTorque85[4] > CoastTorque85[3] + 4.0);
    }

    // =========================================================================
    // 4. ShiftCutDurationS SSOT (Zero Silent Truncation) & Shift Jerk <= 3.67 g/s
    // =========================================================================
    {
        constexpr double Dt960 = 1.0 / 960.0;
        constexpr double Dt60 = 1.0 / 60.0;
        constexpr double MaxDownshiftJerkGS = 3.67;

        for (const ETourVehicleId Id : AllGt3Ids)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);

            // SSOT check: ShiftTimeS equals ShiftTuning.ShiftCutDurationS exactly.
            TestTrue(FString::Printf(TEXT("Shift SSOT %s: Prof.ShiftTimeS (%.4f) == ShiftTuning.ShiftCutDurationS (%.4f)"),
                    Entry.Id, Prof.ShiftTimeS, Prof.ShiftTuning.ShiftCutDurationS),
                FMath::IsNearlyEqual(Prof.ShiftTimeS, Prof.ShiftTuning.ShiftCutDurationS, 1.e-9));

            // Measure exact upshift cut duration at 960 Hz.
            {
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.bManualShiftMode = true;
                VS.Gear = 3; VS.PendingGear = 3;
                VS.ClutchEngagement = 1.0;
                VS.EngineRpm = Prof.UpshiftRpm - 200.0;
                const double RearR = Prof.WheelRadiusForCorner(2);
                const double SpeedMps = (VS.EngineRpm * (2.0 * UE_DOUBLE_PI / 60.0)) * RearR / (Prof.GearRatios[2] * Prof.FinalDrive);
                VS.PendingShiftRequest = 1;

                int32 CutSteps = 0;
                for (int32 K = 0; K < 80; ++K)
                {
                    const FOutput O = RunPureStep(VS, SpeedMps, 1.0, 0.0, Dt960);
                    if (O.ShiftPhase == uint8(EShiftAudioPhase::UpshiftCut)) ++CutSteps;
                    if (O.Gear == 4) break;
                }
                const double MeasuredCutS = double(CutSteps) * Dt960;
                TestTrue(FString::Printf(TEXT("Shift SSOT %s: measured upshift cut %.4f s matches ShiftCutDurationS %.4f s (+/- 1.5 ms)"),
                        Entry.Id, MeasuredCutS, Prof.ShiftTuning.ShiftCutDurationS),
                    FMath::Abs(MeasuredCutS - Prof.ShiftTuning.ShiftCutDurationS) <= 0.0015);
            }

            // Corner 3->2 braking downshift jerk <= 3.67 g/s.
            {
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.bManualShiftMode = true;
                const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
                const double StartMps = 96.0 / 3.6;
                TourContact::FBody B = MakeGt3Body(Entry, Prof, StartMps);
                VS.Gear = 3; VS.PendingGear = 3;
                VS.ClutchEngagement = 1.0;
                VS.EngineRpm = (StartMps / RearR) * Prof.GearRatios[2] * Prof.FinalDrive * (60.0 / (2.0 * UE_DOUBLE_PI));
                FBattery Pack;

                double MaxRearJerkGS = 0.0;
                double MaxBodyJerkGS = 0.0;
                double PrevRearAxG = 0.0, PrevBodyAxG = 0.0;
                bool bHavePrev = false;
                bool bShifted = false;
                for (int32 K = 0; K < 70; ++K)
                {
                    TourContact::FControls C;
                    C.Steer = 3.8;
                    C.Brake = (K >= 18) ? 0.25 : 0.0;
                    C.Pedal = (K < 18) ? 0.12 : 0.0;
                    if (K == 26) C.ShiftRequest = -1;
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, 16, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);

                    const double BodyAxG = (Res.Force | B.R.GetForwardVector()) / (Prof.MassKg * FSpec::Gravity);
                    const double RearAxG = (Res.Power.Wheel[2].Fx + Res.Power.Wheel[3].Fx) / (Prof.MassKg * FSpec::Gravity);
                    if (VS.Gear == 2) bShifted = true;
                    if (K >= 26 && K <= 48 && bHavePrev)
                    {
                        MaxRearJerkGS = FMath::Max(MaxRearJerkGS, FMath::Abs(RearAxG - PrevRearAxG) / Dt60);
                        MaxBodyJerkGS = FMath::Max(MaxBodyJerkGS, FMath::Abs(BodyAxG - PrevBodyAxG) / Dt60);
                    }
                    PrevRearAxG = RearAxG;
                    PrevBodyAxG = BodyAxG;
                    bHavePrev = true;
                }
                TestTrue(FString::Printf(TEXT("ShiftJerk %s 3->2: rear=%.3f g/s body=%.3f g/s <= 3.67 g/s"),
                        Entry.Id, MaxRearJerkGS, MaxBodyJerkGS),
                    bShifted && MaxRearJerkGS <= MaxDownshiftJerkGS && MaxBodyJerkGS <= MaxDownshiftJerkGS);
            }
        }
    }

    // =========================================================================
    // 5. FGt3BrakeTable Constexpr POD Registry Exact Equivalence (All 5 GT3s)
    // =========================================================================
    {
        struct FExpectedBrakeRow
        {
            ETourVehicleId Id;
            double Cp;
            double FDiscR, RDiscR;
            double FPadR, RPadR;
            double FPistonD, RPistonD;
            double MaxBar, TauS;
            double ApplyRate, ReleaseRate;
            double TargetSlip, LowSlip, HighSlip, LatPen;
            double BaseShare, MinShare, MaxShare, RefShare;
        };
        static constexpr FExpectedBrakeRow Expected[5] = {
            { ETourVehicleId::HuracanGt3,        480.0, 0.190, 0.1775, 0.1425, 0.133, 0.0235, 0.0225, 112.0, 0.030, 12.5, 32.0, 0.071, 0.059, 0.108, 0.25, 0.610, 0.42, 0.78, 0.42 },
            { ETourVehicleId::Porsche992Gt3R,    460.0, 0.195, 0.1850, 0.1550, 0.145, 0.0240, 0.0235, 112.0, 0.028, 13.5, 34.0, 0.068, 0.056, 0.104, 0.22, 0.575, 0.40, 0.74, 0.39 },
            { ETourVehicleId::MercedesAmgGt3Evo, 475.0, 0.195, 0.1775, 0.1500, 0.133, 0.0242, 0.0222, 114.0, 0.029, 12.8, 32.5, 0.072, 0.060, 0.110, 0.24, 0.645, 0.48, 0.80, 0.51 },
            { ETourVehicleId::BmwM4Gt3,          475.0, 0.195, 0.1775, 0.1500, 0.134, 0.0240, 0.0224, 113.0, 0.029, 13.0, 33.0, 0.071, 0.059, 0.108, 0.23, 0.635, 0.46, 0.79, 0.50 },
            { ETourVehicleId::McLaren720SGt3,    470.0, 0.195, 0.1750, 0.1480, 0.132, 0.0236, 0.0226, 112.0, 0.028, 13.2, 33.5, 0.070, 0.058, 0.106, 0.24, 0.605, 0.42, 0.77, 0.42 },
        };

        for (const FExpectedBrakeRow& Ex : Expected)
        {
            const TourBrakeController::FControllerConfig Cfg = TourBrakeController::FControllerConfig::ForGt3Vehicle(Ex.Id);
            const TourBrakeController::FGt3BrakeProfile& Row = TourBrakeController::FGt3BrakeTable::Find(Ex.Id);

            TestTrue(FString::Printf(TEXT("FGt3BrakeTable id=%d exact hardware/ABS/EBD equivalence"), int32(Ex.Id)),
                Row.VehicleId == Ex.Id &&
                Cfg.Hardware.Front.Disc.Material == TourBrakeHardware::EDiscMaterial::CastIron &&
                Cfg.Hardware.Rear.Disc.Material == TourBrakeHardware::EDiscMaterial::CastIron &&
                FMath::IsNearlyEqual(Cfg.Hardware.Front.Disc.DensityKgM3, 7200.0, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Hardware.Front.Disc.SpecificHeatJPerKgK, Ex.Cp, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Hardware.Rear.Disc.SpecificHeatJPerKgK, Ex.Cp, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Hardware.Front.Disc.OuterRadiusM, Ex.FDiscR, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Hardware.Rear.Disc.OuterRadiusM, Ex.RDiscR, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Hardware.Front.Caliper.PadMeanRadiusM, Ex.FPadR, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Hardware.Rear.Caliper.PadMeanRadiusM, Ex.RPadR, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Hardware.Front.Caliper.PistonDiameterM, Ex.FPistonD, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Hardware.Rear.Caliper.PistonDiameterM, Ex.RPistonD, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Hardware.Master.MaxLinePressureBar, Ex.MaxBar, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Hardware.Master.AttackTauS, Ex.TauS, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Hardware.Master.ReleaseTauS, Ex.TauS, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Abs.ApplyRatePerS, Ex.ApplyRate, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Abs.ReleaseRatePerS, Ex.ReleaseRate, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Abs.TargetSlip, Ex.TargetSlip, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Abs.LowSlip, Ex.LowSlip, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Abs.HighSlip, Ex.HighSlip, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Abs.LateralSlipPenalty, Ex.LatPen, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Ebd.BaseFrontShare, Ex.BaseShare, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Ebd.MinFrontShare, Ex.MinShare, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Ebd.MaxFrontShare, Ex.MaxShare, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Ebd.ReferenceShare, Ex.RefShare, 1.e-9) &&
                FMath::IsNearlyEqual(Cfg.Hardware.Master.FrontShare, Ex.BaseShare, 1.e-9) &&
                !Cfg.Hardware.Master.bBrakeByWire &&
                !Cfg.Pedal.bBrakeAssist &&
                !Cfg.Regen.bEnabled);

            // Monotonic ApplyAbsMode table verification: Competition > Weak > Default > Strong.
            TourBrakeController::FAbsConfig Abs = Cfg.Abs;
            TourBrakeController::ApplyAbsMode(Abs, TourBrakeController::EAbsMode::Competition);
            const double SComp = Abs.TargetSlip;
            TourBrakeController::ApplyAbsMode(Abs, TourBrakeController::EAbsMode::Weak);
            const double SWeak = Abs.TargetSlip;
            TourBrakeController::ApplyAbsMode(Abs, TourBrakeController::EAbsMode::Default);
            const double SDef = Abs.TargetSlip;
            TourBrakeController::ApplyAbsMode(Abs, TourBrakeController::EAbsMode::Strong);
            const double SStrong = Abs.TargetSlip;
            TestTrue(FString::Printf(TEXT("ApplyAbsMode table monotonic for id=%d (%.4f > %.4f > %.4f > %.4f)"),
                    int32(Ex.Id), SComp, SWeak, SDef, SStrong),
                SComp > SWeak && SWeak > SDef && SDef > SStrong &&
                FMath::IsNearlyEqual(SDef, Ex.TargetSlip, 1.e-9));
        }

        // Unknown / non-GT3 fallback returns HuracanGt3 row cleanly.
        TestEqual(TEXT("FGt3BrakeTable::Find(Su7Ultra) defaults cleanly to HuracanGt3"),
            TourBrakeController::FGt3BrakeTable::Find(ETourVehicleId::Su7Ultra).VehicleId,
            ETourVehicleId::HuracanGt3);
    }

    // =========================================================================
    // 6. Xiaomi SU7 Ultra EV Untouched Pedal Curve & Zero ICE Telemetry Invariant
    // =========================================================================
    {
        TestTrue(TEXT("SU7 EV legacy progressive pedal constants untouched (0.4 + 0.6*p)"),
            FMath::IsNearlyEqual(PedalProgressLinear, 0.4, 1.e-12) &&
            FMath::IsNearlyEqual(PedalProgressQuadratic, 0.6, 1.e-12));

        FVehicleState EvVS;
        EvVS.ApplyProfile(MakeProfile(GetVehicleSpec(ETourVehicleId::Su7Ultra)));
        const FOutput EvOut = RunPureStep(EvVS, 30.0, 0.5, 0.0, 1.0 / 960.0);
        TestTrue(TEXT("SU7 EV stays strictly isolated from GT3 DBW / limiter / Wave 0 ICE telemetry"),
            EvOut.DriveN > 500.0 &&
            !EvOut.bLimiterActive &&
            EvOut.SignedDrivelineTorqueNm == 0.0 &&
            EvOut.EngineThrottleActual == 0.0 &&
            EvOut.ShiftPhase == 0u);
    }

    return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
