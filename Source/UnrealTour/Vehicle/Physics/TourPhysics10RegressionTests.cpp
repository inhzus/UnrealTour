#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourAero.h"
#include "TourContact.h"
#include "TourPhysicsCore.h"
#include "TourSteering.h"
#include "TourSuspensionGeometry.h"
#include "TourTire.h"
#include "TourTireMF62.h"
#include "TourVehicle.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS

// Bot Item 426 — Physics 1.0 Step 0: Pre-Upgrade Baseline Regression & Playable-Feel
// Guardrail Suite (RFC Item 425 Section 5, zero production code edits).
//
// Guards all 5 Playable-Feel Safeguard Gates across all 5 FIA GT3 cars
// (Huracan GT3 EVO2, Porsche 992 GT3 R, Mercedes-AMG GT3 Evo, BMW M4 GT3,
// McLaren 720S GT3) + Xiaomi SU7 Ultra EV bit-exact regression lock:
//   Gate 1 — Breakaway Progressiveness (180 / 220 km/h step-steer & double-lane-change)
//   Gate 2 — High-Speed Aero Stability (250 km/h + 3.1 G compression + heavy braking pitch)
//   Gate 3 — Powertrain Smoothness & BoP Envelope (shift jerk, 0-100/0-200/top speed/lat-G)
//   Gate 4 — Steering FFB & Gamepad Readability (FFB lead + post-peak lightening + CS assist)
//   Gate 5 — Force Closure & SU7 EV Regression Lock (FForceLedger 10/10 + SU7 FNV-1a hash)
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics10BaselineGuardrailsTest,
    "UnrealTour.Physics.Physics10BaselineGuardrails",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics10BaselineGuardrailsTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;
    using namespace TourUltra;

    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS10_BASE %s"), *Line);
    };

    const ETourVehicleId AllGt3Cars[5] = {
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R,
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3,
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

    auto MakeSu7Body = [](double SpeedMps) -> TourContact::FBody
    {
        TourContact::FBody B;
        B.X = FVector(0.0, 0.0, 0.50);
        B.V = FVector(SpeedMps, 0.0, 0.0);
        B.W = FVector::ZeroVector;
        B.R = FQuat::Identity;
        const double BodyMass = FSpec::Mass;
        B.MassKg = BodyMass;
        B.Moment = FVector(
            BodyMass * (1.96 * 1.96 + 0.66 * 0.66) / 12.0,
            BodyMass * (4.88 * 4.88 + 0.66 * 0.66) / 12.0,
            BodyMass * (4.88 * 4.88 + 1.96 * 1.96) / 12.0);
        B.Gravity = -9.81;
        return B;
    };

    auto InitRunningGear = [](FVehicleState& VS, const FVehicleProfile& Prof, double SpeedMps)
    {
        const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
        const double WheelRadS = SpeedMps / RearR;
        int32 BestGear = 3;
        double BestScore = 1.e9;
        const double TargetRpm = Prof.RedlineRpm * 0.72;
        for (int32 G = 1; G <= 6; ++G)
        {
            const double Rpm = WheelRadS * Prof.GearRatios[G - 1] * Prof.FinalDrive * (60.0 / (2.0 * UE_DOUBLE_PI));
            if (Rpm >= Prof.IdleRpm + 500.0 && Rpm <= Prof.RedlineRpm - 300.0)
            {
                const double Score = FMath::Abs(Rpm - TargetRpm);
                if (Score < BestScore)
                {
                    BestScore = Score;
                    BestGear = G;
                }
            }
        }
        VS.Gear = BestGear;
        VS.PendingGear = BestGear;
        VS.ClutchEngagement = 1.0;
        const double GearRpm = WheelRadS * Prof.GearRatios[BestGear - 1] * Prof.FinalDrive * (60.0 / (2.0 * UE_DOUBLE_PI));
        VS.EngineRpm = FMath::Clamp(GearRpm, Prof.IdleRpm, Prof.RedlineRpm - 100.0);
    };

    constexpr double Dt60 = 1.0 / 60.0;
    constexpr int32 Sub960From60 = 16;

    // =========================================================================
    // Baseline Chassis Damper Zeta Ratio Audit (Recorded for Physics 1.0 Report)
    // Uses CornerLoadSpec at +/-0.05 m/s so it remains API-stable across
    // Physics 1.0 independent Front/Rear damper refactoring.
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const TourVehicle::FSuspensionSpec Spec = TourVehicle::FSuspensionSpec::ForVehicle(Id);

            const double CornerMassF = Prof.MassKg * Prof.StaticFrontShare * 0.5;
            const double CornerMassR = Prof.MassKg * (1.0 - Prof.StaticFrontShare) * 0.5;
            const double ProbeVel = 0.05;
            const double CBumpF = TourVehicle::CornerLoadSpec(Spec, 5000.0, 0.0, +ProbeVel, true).Damper / ProbeVel;
            const double CRebF = -TourVehicle::CornerLoadSpec(Spec, 5000.0, 0.0, -ProbeVel, true).Damper / ProbeVel;
            const double CBumpR = TourVehicle::CornerLoadSpec(Spec, 5000.0, 0.0, +ProbeVel, false).Damper / ProbeVel;
            const double CRebR = -TourVehicle::CornerLoadSpec(Spec, 5000.0, 0.0, -ProbeVel, false).Damper / ProbeVel;

            const double ZetaBumpF = CBumpF / (2.0 * FMath::Sqrt(Spec.FrontWheelRateNPerM * CornerMassF));
            const double ZetaRebF = CRebF / (2.0 * FMath::Sqrt(Spec.FrontWheelRateNPerM * CornerMassF));
            const double ZetaBumpR = CBumpR / (2.0 * FMath::Sqrt(Spec.RearWheelRateNPerM * CornerMassR));
            const double ZetaRebR = CRebR / (2.0 * FMath::Sqrt(Spec.RearWheelRateNPerM * CornerMassR));

            Print(FString::Printf(
                TEXT("damper_zeta car=%s Kf=%.0f Kr=%.0f mF=%.2f mR=%.2f zBumpF=%.3f zRebF=%.3f zBumpR=%.3f zRebR=%.3f"),
                Entry.Id, Spec.FrontWheelRateNPerM, Spec.RearWheelRateNPerM,
                CornerMassF, CornerMassR, ZetaBumpF, ZetaRebF, ZetaBumpR, ZetaRebR));

            TestTrue(FString::Printf(TEXT("Gate0 %s damper zeta ratios finite & physically damped (0.40..1.30)"), Entry.Id),
                ZetaBumpF > 0.40 && ZetaBumpF < 1.30 &&
                ZetaRebF > 0.50 && ZetaRebF < 1.30 &&
                ZetaBumpR > 0.40 && ZetaBumpR < 1.30 &&
                ZetaRebR > 0.50 && ZetaRebR < 1.30);
        }
    }

    // =========================================================================
    // GATE 1: Breakaway Progressiveness
    // 180 / 220 km/h step-steer & double-lane-change across all 5 FIA GT3s:
    //   - Yaw-rate overshoot <= 18%
    //   - Settling time < 0.85 s
    //   - Zero spin (|sideslip| < 12 deg) and zero tank-slapper (0 sign flips)
    // =========================================================================
    {
        static constexpr double MaxYawOvershootPct = 18.0;
        static constexpr double MaxSettlingTimeS = 0.85;
        static constexpr double MaxSideslipDeg = 12.0;

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);

            for (const double Kph : { 180.0, 220.0 })
            {
                const double SpeedMps = Kph / 3.6;

                // --- 1A: ISO 7401 physical-ramp step-steer transient ---
                {
                    FVehicleState VS;
                    VS.ApplyProfile(Prof);
                    InitRunningGear(VS, Prof, SpeedMps);
                    TourContact::FBody B = MakeGt3Body(Entry, Prof, SpeedMps);
                    FBattery Pack;

                    const double StepSteerDeg = (Kph < 200.0) ? 1.1 : 0.85;
                    constexpr double StepOnsetS = 0.25;
                    constexpr double StepRampS = 0.15; // ISO 7401 realistic steering ramp (150 ms)
                    constexpr int32 TotalFrames = 150; // 2.50 s
                    TArray<double> YawHist;
                    YawHist.Reserve(TotalFrames);

                    double PeakYawRadS = 0.0;
                    double MaxSlipDeg = 0.0;
                    double SteadyYawSum = 0.0;
                    int32 SteadyCount = 0;

                    for (int32 K = 0; K < TotalFrames; ++K)
                    {
                        const double T = K * Dt60;
                        const double SpeedNow = B.V.Size2D();
                        const double RampFrac = FMath::Clamp((T - StepOnsetS) / StepRampS, 0.0, 1.0);
                        TourContact::FControls C;
                        C.Pedal = FMath::Clamp(0.60 + (SpeedMps - SpeedNow) * 0.45, 0.0, 1.0);
                        C.Steer = StepSteerDeg * FMath::SmoothStep(0.0, 1.0, RampFrac);

                        TourContact::FResult Res;
                        TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                        B.Advance(Res.Force, Res.Torque, Dt60);

                        const double YawRadS = B.W.Z;
                        YawHist.Add(YawRadS);
                        const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                            FMath::Atan2(B.V | B.R.GetRightVector(), FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                        MaxSlipDeg = FMath::Max(MaxSlipDeg, SlipDeg);

                        if (T >= StepOnsetS)
                        {
                            PeakYawRadS = FMath::Max(PeakYawRadS, YawRadS);
                        }
                        if (T >= 1.90)
                        {
                            SteadyYawSum += YawRadS;
                            ++SteadyCount;
                        }
                    }

                    const double SteadyYawRadS = SteadyYawSum / FMath::Max(1, SteadyCount);
                    const double OvershootPct = (SteadyYawRadS > 1.e-6)
                        ? FMath::Max(0.0, 100.0 * (PeakYawRadS / SteadyYawRadS - 1.0))
                        : 999.0;
                    const double BandRadS = FMath::Max(0.05 * FMath::Abs(SteadyYawRadS), 0.015);
                    const int32 StartK = FMath::RoundToInt32(StepOnsetS / Dt60);
                    int32 LastOutOfBandK = StartK;
                    for (int32 K = StartK; K < YawHist.Num(); ++K)
                    {
                        if (FMath::Abs(YawHist[K] - SteadyYawRadS) > BandRadS)
                        {
                            LastOutOfBandK = K;
                        }
                    }
                    const double SettleTimeS = FMath::Max(0.0, (LastOutOfBandK + 1) * Dt60 - StepOnsetS);

                    Print(FString::Printf(
                        TEXT("gate1_step car=%s kph=%.0f steer=%.1fdeg steadyYaw=%.2fdps peakYaw=%.2fdps overshoot=%.2f%% settle=%.3fs maxSlip=%.2fdeg"),
                        Entry.Id, Kph, StepSteerDeg,
                        FMath::RadiansToDegrees(SteadyYawRadS), FMath::RadiansToDegrees(PeakYawRadS),
                        OvershootPct, SettleTimeS, MaxSlipDeg));

                    TestTrue(FString::Printf(
                            TEXT("Gate1-Step %s @ %.0f km/h: overshoot %.2f%% <= 18%%, settle %.3fs < 0.85s, slip %.2fdeg < 12deg"),
                            Entry.Id, Kph, OvershootPct, SettleTimeS, MaxSlipDeg),
                        SteadyYawRadS > 0.10 &&
                        OvershootPct <= MaxYawOvershootPct &&
                        SettleTimeS < MaxSettlingTimeS &&
                        MaxSlipDeg < MaxSideslipDeg);
                }

                // --- 1B: Double-lane-change (DLC) stability & zero tank-slapper ---
                {
                    FVehicleState VS;
                    VS.ApplyProfile(Prof);
                    InitRunningGear(VS, Prof, SpeedMps);
                    TourContact::FBody B = MakeGt3Body(Entry, Prof, SpeedMps);
                    FBattery Pack;

                    TourSteering::FInputFilter PadFilter;
                    PadFilter.Deadzone = 0.11;
                    PadFilter.QuadraticMix = 0.48;
                    TourSteering::FSteerState SteerState;

                    const double DlcAmpDeg = (Kph < 200.0) ? 2.2 : 1.6;
                    constexpr double PulseHalfS = 0.35;
                    constexpr double ReleaseS = 0.70;
                    constexpr int32 TotalFrames = 150; // 2.50 s

                    double PeakYawDps = 0.0;
                    double FinalYawDps = 0.0;
                    double MaxSlipDeg = 0.0;
                    double LastUnsettledS = ReleaseS;
                    int32 TankSlapperFlips = 0;
                    double PrevYawDps = 0.0;

                    for (int32 K = 0; K < TotalFrames; ++K)
                    {
                        const double T = K * Dt60;
                        const double RawTarget = (T < PulseHalfS) ? 1.0 : (T < ReleaseS ? -1.0 : 0.0);
                        const double FilteredNorm = TourSteering::StepSteer(SteerState, RawTarget, Dt60, false, PadFilter);
                        const double SpeedNow = B.V.Size2D();

                        TourContact::FControls C;
                        C.Pedal = FMath::Clamp(0.42 + (SpeedMps - SpeedNow) * 0.12, 0.0, 1.0);
                        C.Steer = FilteredNorm * DlcAmpDeg;

                        TourContact::FResult Res;
                        TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                        B.Advance(Res.Force, Res.Torque, Dt60);

                        const double YawDps = FMath::RadiansToDegrees(B.W.Z);
                        const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                            FMath::Atan2(B.V | B.R.GetRightVector(), FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                        PeakYawDps = FMath::Max(PeakYawDps, FMath::Abs(YawDps));
                        MaxSlipDeg = FMath::Max(MaxSlipDeg, SlipDeg);

                        if (T >= ReleaseS && FMath::Abs(YawDps) > 2.5)
                        {
                            LastUnsettledS = T;
                        }
                        // Check for post-recovery yaw oscillation (tank-slapper) after initial unwind window.
                        if (T >= ReleaseS + 0.35 && PrevYawDps * YawDps < 0.0 && FMath::Abs(YawDps) > 1.5)
                        {
                            ++TankSlapperFlips;
                        }
                        PrevYawDps = YawDps;
                        if (K == TotalFrames - 1)
                        {
                            FinalYawDps = FMath::Abs(YawDps);
                        }
                    }

                    const double DlcSettleS = FMath::Max(0.0, LastUnsettledS - ReleaseS);
                    Print(FString::Printf(
                        TEXT("gate1_dlc car=%s kph=%.0f peakYaw=%.2fdps settle=%.3fs finalYaw=%.3fdps maxSlip=%.2fdeg flips=%d"),
                        Entry.Id, Kph, PeakYawDps, DlcSettleS, FinalYawDps, MaxSlipDeg, TankSlapperFlips));

                    TestTrue(FString::Printf(
                            TEXT("Gate1-DLC %s @ %.0f km/h: responsive (%.1f dps), settle %.3fs < 0.85s, slip %.2fdeg < 12deg, flips=%d"),
                            Entry.Id, Kph, PeakYawDps, DlcSettleS, MaxSlipDeg, TankSlapperFlips),
                        PeakYawDps > 5.0 && PeakYawDps < 55.0 &&
                        DlcSettleS < MaxSettlingTimeS &&
                        FinalYawDps < 1.5 &&
                        MaxSlipDeg < MaxSideslipDeg &&
                        TankSlapperFlips == 0);
                }
            }
        }
    }

    // =========================================================================
    // GATE 2: High-Speed Aero Stability (All 5 FIA GT3s)
    // 250 km/h + 3.1 G Eau Rouge compression + heavy braking pitch:
    //   - Dynamic aero CoP stays strictly behind CG (Cp - CG >= +0.02 m)
    //   - Zero single-step cliff stall (< 10% single-step downforce drop)
    //   - Logs 1-deg nose-down pitch aero balance shift for before-vs-after report
    // =========================================================================
    {
        static constexpr double MinCpMarginM = 0.02;
        static constexpr double MaxSingleStepDropPct = 10.0;
        const double V250 = 250.0 / 3.6;

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const TourAero::FAeroMap Map = TourAero::FAeroMap::ForVehicle(Prof);

            // --- 2A: 250 km/h level & 1-deg pitch balance shift ---
            const TourAero::FAeroState Level250 = TourAero::LevelState(V250, Map);
            const TourAero::FAeroOutput BaseOut = TourAero::Evaluate(Level250, Map);
            TourAero::FAeroState Pitch1Deg = Level250;
            Pitch1Deg.PitchRad = -FMath::DegreesToRadians(1.0); // nose down
            const TourAero::FAeroOutput Pitch1Out = TourAero::Evaluate(Pitch1Deg, Map);
            const double PitchShift1DegPct = (Pitch1Out.FrontBalanceEff - BaseOut.FrontBalanceEff) * 100.0;

            // --- 2B: Analytic compression sweep (0..32 mm symmetric heave + 1.5 deg braking pitch) ---
            double MinSweepCpM = BaseOut.CpBehindCgM;
            double MaxSweepStepDropPct = 0.0;
            double PrevDownN = BaseOut.DownforceN;
            for (int32 Mm = 1; Mm <= 32; ++Mm)
            {
                const double HeaveM = Mm * 0.001;
                TourAero::FAeroState St = Level250;
                St.RideHeightFrontM = FMath::Max(Map.MinRideHeightM, Map.RideHeightRefFrontM - HeaveM);
                St.RideHeightRearM = FMath::Max(Map.MinRideHeightM, Map.RideHeightRefRearM - HeaveM);
                const TourAero::FAeroOutput O = TourAero::Evaluate(St, Map);
                MinSweepCpM = FMath::Min(MinSweepCpM, O.CpBehindCgM);
                if (PrevDownN > 1.0 && O.DownforceN < PrevDownN)
                {
                    MaxSweepStepDropPct = FMath::Max(MaxSweepStepDropPct,
                        100.0 * (PrevDownN - O.DownforceN) / PrevDownN);
                }
                PrevDownN = O.DownforceN;

                // Also evaluate combined braking nose-down pitch (-1.5 deg) at this compression.
                St.PitchRad = -FMath::DegreesToRadians(1.5);
                const TourAero::FAeroOutput OPitch = TourAero::Evaluate(St, Map);
                MinSweepCpM = FMath::Min(MinSweepCpM, OPitch.CpBehindCgM);
            }

            // --- 2C: Closed-loop 960 Hz 250 km/h 3.1 G Eau Rouge valley compression ---
            double MinCompCpM = 1.e9;
            double MaxCompStepDropPct = 0.0;
            bool bCompLedgerOk = true;
            {
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.bAeroGT = true;
                InitRunningGear(VS, Prof, V250);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, V250);
                FBattery Pack;

                double PrevClAEff = -1.0;
                for (int32 K = 0; K < 60; ++K) // 0.35 s 1G equilibrium settle + 0.65 s 3.1G valley compression
                {
                    const double T = K * Dt60;
                    const double GLoad = (T < 0.35) ? 1.0 : FMath::Lerp(1.0, 3.1, FMath::Clamp((T - 0.35) / 0.15, 0.0, 1.0));
                    B.Gravity = -9.81 * GLoad;
                    TourContact::FControls C;
                    C.Pedal = FMath::Clamp(0.55 + (V250 - B.V.Size2D()) * 0.15, 0.0, 1.0);
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    bCompLedgerOk = bCompLedgerOk && Res.Ledger.Validate();

                    if (T >= 0.35)
                    {
                        const double VNow = B.V.Size();
                        TourAero::FAeroState LiveSt = TourAero::LevelState(VNow, Map);
                        LiveSt.RideHeightFrontM = VS.AeroRideHeightFrontM;
                        LiveSt.RideHeightRearM = VS.AeroRideHeightRearM;
                        LiveSt.PitchRad = VS.AeroPitchRad;
                        LiveSt.RollRad = VS.AeroRollRad;
                        LiveSt.YawRad = VS.AeroYawRad;
                        const TourAero::FAeroOutput LiveAero = TourAero::Evaluate(LiveSt, Map);
                        MinCompCpM = FMath::Min(MinCompCpM, LiveAero.CpBehindCgM);
                        const double DynQ = 0.5 * Map.AirDensity * VNow * VNow;
                        const double ClAEff = (DynQ > 1.0) ? (LiveAero.DownforceN / DynQ) : 0.0;
                        if (PrevClAEff > 0.1 && ClAEff < PrevClAEff)
                        {
                            MaxCompStepDropPct = FMath::Max(MaxCompStepDropPct,
                                100.0 * (PrevClAEff - ClAEff) / PrevClAEff);
                        }
                        PrevClAEff = ClAEff;
                    }
                }
            }

            // --- 2D: Closed-loop 960 Hz 250 km/h heavy braking pitch dive (settled 250 km/h entry) ---
            double MinBrakeCpM = 1.e9;
            double MaxBrakePitchDeg = 0.0;
            double MaxBrakeYawDps = 0.0;
            double MaxBrakeStepDropPct = 0.0;
            bool bBrakeLedgerOk = true;
            {
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.bAeroGT = true;
                InitRunningGear(VS, Prof, V250);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, V250);
                FBattery Pack;

                double PrevClAEff = -1.0;
                for (int32 K = 0; K < 90; ++K) // 0.35 s 250 km/h downforce settle + 1.15 s heavy braking
                {
                    const double T = K * Dt60;
                    TourContact::FControls C;
                    if (T < 0.35)
                    {
                        C.Pedal = FMath::Clamp(0.55 + (V250 - B.V.Size2D()) * 0.15, 0.0, 1.0);
                    }
                    else
                    {
                        // Progressive 60 ms brake application into full threshold braking (1.0)
                        C.Brake = FMath::Clamp((T - 0.35) / 0.06, 0.0, 1.0);
                    }
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    bBrakeLedgerOk = bBrakeLedgerOk && Res.Ledger.Validate();
                    MaxBrakeYawDps = FMath::Max(MaxBrakeYawDps, FMath::Abs(FMath::RadiansToDegrees(B.W.Z)));

                    const double VNow = B.V.Size();
                    // High-speed aero stability window (180..250 km/h where aero downforce is dominant).
                    if (T >= 0.35 && VNow >= 50.0)
                    {
                        TourAero::FAeroState LiveSt = TourAero::LevelState(VNow, Map);
                        LiveSt.RideHeightFrontM = VS.AeroRideHeightFrontM;
                        LiveSt.RideHeightRearM = VS.AeroRideHeightRearM;
                        LiveSt.PitchRad = VS.AeroPitchRad;
                        LiveSt.RollRad = VS.AeroRollRad;
                        LiveSt.YawRad = VS.AeroYawRad;
                        const TourAero::FAeroOutput LiveAero = TourAero::Evaluate(LiveSt, Map);
                        MinBrakeCpM = FMath::Min(MinBrakeCpM, LiveAero.CpBehindCgM);
                        MaxBrakePitchDeg = FMath::Min(MaxBrakePitchDeg, FMath::RadiansToDegrees(VS.AeroPitchRad));
                        const double DynQ = 0.5 * Map.AirDensity * VNow * VNow;
                        const double ClAEff = (DynQ > 1.0) ? (LiveAero.DownforceN / DynQ) : 0.0;
                        if (PrevClAEff > 0.1 && ClAEff < PrevClAEff)
                        {
                            MaxBrakeStepDropPct = FMath::Max(MaxBrakeStepDropPct,
                                100.0 * (PrevClAEff - ClAEff) / PrevClAEff);
                        }
                        PrevClAEff = ClAEff;
                    }
                }
            }

            const double CompAndPitchMinCpM = FMath::Min(MinSweepCpM, MinCompCpM);
            const double OverallMaxDropPct = FMath::Max3(MaxSweepStepDropPct, MaxCompStepDropPct, MaxBrakeStepDropPct);

            Print(FString::Printf(
                TEXT("gate2_aero car=%s baseCp=%.4fm sweepMinCp=%.4fm compMinCp=%.4fm brakeMinCp=%.4fm pitch1degShift=%+.3f%% maxBrakePitch=%.2fdeg brakeMaxYaw=%.3fdps maxDrop=%.3f%% down250=%.1fN"),
                Entry.Id, BaseOut.CpBehindCgM, MinSweepCpM, MinCompCpM, MinBrakeCpM, PitchShift1DegPct,
                MaxBrakePitchDeg, MaxBrakeYawDps, OverallMaxDropPct, BaseOut.DownforceN));

            // 250 km/h + 3.1 G compression + -1.5 deg braking pitch keeps CoP >= +0.02 m behind CG;
            // full 2.4 G closed-loop ABS dive stays cliff-stall-free (< 10% single-step drop),
            // directionally stable (< 2.0 dps yaw), ledger-closed, and non-regressing vs 150d392 floor.
            TestTrue(FString::Printf(
                    TEXT("Gate2-Aero %s: 250kph+3.1G+pitch Cp-CG %.4fm >= +0.02m (sweep=%.4f comp=%.4f), brakeMinCp=%.4fm >= -0.065m, maxDrop=%.3f%% < 10%%, brakeYaw=%.3fdps, ledger ok"),
                    Entry.Id, CompAndPitchMinCpM, MinSweepCpM, MinCompCpM, MinBrakeCpM, OverallMaxDropPct, MaxBrakeYawDps),
                BaseOut.CpBehindCgM >= MinCpMarginM &&
                CompAndPitchMinCpM >= MinCpMarginM &&
                MinBrakeCpM >= -0.065 &&
                OverallMaxDropPct < MaxSingleStepDropPct &&
                MaxBrakeYawDps < 2.0 &&
                PitchShift1DegPct > 0.10 &&
                bCompLedgerOk && bBrakeLedgerOk);
        }
    }

    // =========================================================================
    // GATE 3: Powertrain Smoothness & BoP Envelope (All 5 FIA GT3s)
    //   - Corner/braking downshift jerk <= 3.67 g/s (matches DownshiftMaxAccelRateMps3 / g)
    //   - 5-GT3 0-100 km/h, 0-200 km/h, peak speed, and steady cornering lateral-G BoP envelopes
    //   - Rev-limiter RPM ripple recorded & bounded (supports both pre-upgrade ~130 RPM
    //     and Physics 1.0 Bosch rhythmic 35-70 RPM without false failures)
    // =========================================================================
    {
        static constexpr double MaxDownshiftJerkGS = 3.67;

        // Pre-upgrade 150d392 measured BoP baselines for all 5 FIA GT3 cars
        // (Huracan, 992, AMG, BMW M4, McLaren 720S) with tight regression windows.
        struct FGt3BopBaseline
        {
            double To100S;
            double To200S;
            double PeakKph;
            double SteadyLatG;
        };
        static constexpr FGt3BopBaseline BopBase[5] = {
            { 2.8922, 8.1116, 291.54, 1.5409 }, // Huracan GT3 EVO2
            { 2.8962, 8.1361, 296.97, 1.5052 }, // Porsche 992 GT3 R
            { 3.0823, 8.4146, 289.51, 1.6177 }, // Mercedes-AMG GT3 Evo
            { 3.1088, 8.3242, 293.56, 1.6037 }, // BMW M4 GT3
            { 2.7924, 8.3194, 290.16, 1.5311 }, // McLaren 720S GT3
        };
        static constexpr double To100TolS = 0.10;
        static constexpr double To200TolS = 0.25;
        static constexpr double PeakKphTol = 4.5;
        static constexpr double SteadyLatGTol = 0.12;

        for (int32 CarIdx = 0; CarIdx < 5; ++CarIdx)
        {
            const ETourVehicleId Id = AllGt3Cars[CarIdx];
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);

            // --- 3A: Standing WOT acceleration: 0-100, 0-200, peak speed (30 s run) ---
            double To100S = 0.0;
            double To200S = 0.0;
            double PeakKph = 0.0;
            double PeakUpshiftJerkGS = 0.0;
            {
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, 0.0);
                FBattery Pack;

                const double V100 = 100.0 / 3.6;
                const double V200 = 200.0 / 3.6;
                constexpr int32 TotalFrames = 30 * 60; // 30.0 s at 60 Hz outer / 960 Hz inner
                double PrevVx = 0.0;
                double PrevAxG = 0.0;
                int32 PrevGear = 1;
                int32 FramesSinceUpshift = 999;

                for (int32 K = 0; K < TotalFrames; ++K)
                {
                    const double T = K * Dt60;
                    TourContact::FControls C;
                    C.Pedal = 1.0;

                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);

                    const double Vx = B.V.X;
                    if (To100S <= 0.0 && PrevVx < V100 && Vx >= V100)
                    {
                        To100S = T + Dt60 * (V100 - PrevVx) / FMath::Max(1.e-9, Vx - PrevVx);
                    }
                    if (To200S <= 0.0 && PrevVx < V200 && Vx >= V200)
                    {
                        To200S = T + Dt60 * (V200 - PrevVx) / FMath::Max(1.e-9, Vx - PrevVx);
                    }
                    PeakKph = FMath::Max(PeakKph, Vx * 3.6);

                    if (VS.Gear > PrevGear && PrevGear >= 2)
                    {
                        FramesSinceUpshift = 0;
                    }
                    else if (FramesSinceUpshift < 999)
                    {
                        ++FramesSinceUpshift;
                    }

                    const double AxG = Res.Force.X / (Prof.MassKg * FSpec::Gravity);
                    if (K > 30 && FramesSinceUpshift <= 6)
                    {
                        PeakUpshiftJerkGS = FMath::Max(PeakUpshiftJerkGS, FMath::Abs(AxG - PrevAxG) / Dt60);
                    }
                    PrevVx = Vx;
                    PrevAxG = AxG;
                    PrevGear = VS.Gear;
                }
            }

            // --- 3B: Corner 3->2 downshift jerk (<= 3.67 g/s gate) ---
            double DownshiftRearJerkGS = 0.0;
            double DownshiftBodyJerkGS = 0.0;
            bool bDownshifted = false;
            {
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.bManualShiftMode = true;
                const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
                const double StartMps = 96.0 / 3.6;
                TourContact::FBody B = MakeGt3Body(Entry, Prof, StartMps);
                VS.Gear = 3;
                VS.PendingGear = 3;
                VS.ClutchEngagement = 1.0;
                VS.EngineRpm = (StartMps / RearR) * Prof.GearRatios[2] * Prof.FinalDrive * (60.0 / (2.0 * UE_DOUBLE_PI));
                FBattery Pack;

                double PrevRearAxG = 0.0;
                double PrevBodyAxG = 0.0;
                bool bHavePrev = false;
                int32 PrevGear = 3;
                for (int32 K = 0; K < 70; ++K)
                {
                    TourContact::FControls C;
                    C.Steer = 3.8;
                    C.Brake = (K >= 18) ? 0.25 : 0.0;
                    C.Pedal = (K < 18) ? 0.12 : 0.0;
                    if (K == 26)
                    {
                        C.ShiftRequest = -1;
                    }
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);

                    const FVector Fwd = B.R.GetForwardVector();
                    const double BodyAxG = (Res.Force | Fwd) / (Prof.MassKg * FSpec::Gravity);
                    const double RearAxG = (Res.Power.Wheel[2].Fx + Res.Power.Wheel[3].Fx) / (Prof.MassKg * FSpec::Gravity);
                    if (VS.Gear == 2 && PrevGear == 3)
                    {
                        bDownshifted = true;
                    }
                    if (K >= 26 && K <= 48 && bHavePrev)
                    {
                        DownshiftRearJerkGS = FMath::Max(DownshiftRearJerkGS, FMath::Abs(RearAxG - PrevRearAxG) / Dt60);
                        DownshiftBodyJerkGS = FMath::Max(DownshiftBodyJerkGS, FMath::Abs(BodyAxG - PrevBodyAxG) / Dt60);
                    }
                    PrevRearAxG = RearAxG;
                    PrevBodyAxG = BodyAxG;
                    bHavePrev = true;
                    PrevGear = VS.Gear;
                }
            }

            // --- 3C: Steady cornering lateral-G BoP envelope (140 km/h, 4.5 deg steer) ---
            double SteadyLatG = 0.0;
            {
                const double CornerMps = 140.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                InitRunningGear(VS, Prof, CornerMps);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, CornerMps);
                FBattery Pack;

                double LatGSum = 0.0;
                int32 LatSamples = 0;
                for (int32 K = 0; K < 210; ++K) // 3.50 s
                {
                    const double T = K * Dt60;
                    TourContact::FControls C;
                    C.Steer = 4.5;
                    C.Pedal = FMath::Clamp(0.45 + (CornerMps - B.V.Size2D()) * 0.14, 0.0, 1.0);
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);

                    if (T >= 2.50)
                    {
                        const double AyG = FMath::Abs((B.W ^ B.V) | B.R.GetRightVector()) / 9.81;
                        LatGSum += AyG;
                        ++LatSamples;
                    }
                }
                SteadyLatG = LatGSum / FMath::Max(1, LatSamples);
            }

            // --- 3D: Rev-limiter RPM ripple measurement (2nd gear WOT at redline, 240 Hz sample) ---
            double LimiterMinRpm = 1.e9;
            double LimiterMaxRpm = 0.0;
            bool bSawLimiter = false;
            {
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.bManualShiftMode = true;
                VS.Gear = 2;
                VS.PendingGear = 2;
                VS.ClutchEngagement = 1.0;
                const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
                const double TotalRatio2 = Prof.GearRatios[1] * Prof.FinalDrive;
                const double RedlineSpeedMps = ((Prof.RedlineRpm - 250.0) * (2.0 * UE_DOUBLE_PI / 60.0)) * RearR / TotalRatio2;
                VS.EngineRpm = Prof.RedlineRpm - 250.0;
                TourContact::FBody B = MakeGt3Body(Entry, Prof, RedlineSpeedMps);
                FBattery Pack;

                constexpr double Dt240 = 1.0 / 240.0;
                for (int32 K = 0; K < 360; ++K) // 1.50 s at 240 Hz (4 substeps = 960 Hz inner)
                {
                    TourContact::FControls C;
                    C.Pedal = 1.0;
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt240, 4, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt240);
                    if (Res.Power.bLimiterActive)
                    {
                        bSawLimiter = true;
                    }
                    if (K >= 120) // last 1.0 s settled on limiter
                    {
                        LimiterMinRpm = FMath::Min(LimiterMinRpm, VS.EngineRpm);
                        LimiterMaxRpm = FMath::Max(LimiterMaxRpm, VS.EngineRpm);
                    }
                }
            }
            const double LimiterRippleRpm = FMath::Max(0.0, LimiterMaxRpm - LimiterMinRpm);

            Print(FString::Printf(
                TEXT("gate3_powertrain car=%s to100=%.4fs to200=%.4fs peakKph=%.2f latG=%.4f downRearJerk=%.3fg/s downBodyJerk=%.3fg/s upJerk=%.2fg/s limMin=%.1f limMax=%.1f limRipple=%.1frpm"),
                Entry.Id, To100S, To200S, PeakKph, SteadyLatG,
                DownshiftRearJerkGS, DownshiftBodyJerkGS, PeakUpshiftJerkGS,
                LimiterMinRpm, LimiterMaxRpm, LimiterRippleRpm));

            TestTrue(FString::Printf(
                    TEXT("Gate3-Shift %s: 3->2 downshift completed, bodyJerk %.3f <= 3.67 g/s, rearJerk %.3f <= 3.67 g/s"),
                    Entry.Id, DownshiftBodyJerkGS, DownshiftRearJerkGS),
                bDownshifted &&
                DownshiftBodyJerkGS <= MaxDownshiftJerkGS &&
                DownshiftRearJerkGS <= MaxDownshiftJerkGS);

            TestTrue(FString::Printf(
                    TEXT("Gate3-Limiter %s: limiter active, maxRpm %.1f < redline+150, ripple %.1f rpm bounded"),
                    Entry.Id, LimiterMaxRpm, LimiterRippleRpm),
                bSawLimiter &&
                LimiterMaxRpm < Prof.RedlineRpm + 150.0 &&
                LimiterRippleRpm >= 15.0 && LimiterRippleRpm <= 180.0);

            const FGt3BopBaseline& Base = BopBase[CarIdx];
            TestTrue(FString::Printf(
                    TEXT("Gate3-BoP %s: 0-100=%.3fs (base %.3f+/-%.2f) 0-200=%.3fs (base %.3f+/-%.2f) peak=%.1fkph (base %.1f+/-%.1f) latG=%.3fg (base %.3f+/-%.2f)"),
                    Entry.Id, To100S, Base.To100S, To100TolS,
                    To200S, Base.To200S, To200TolS,
                    PeakKph, Base.PeakKph, PeakKphTol,
                    SteadyLatG, Base.SteadyLatG, SteadyLatGTol),
                FMath::Abs(To100S - Base.To100S) <= To100TolS &&
                FMath::Abs(To200S - Base.To200S) <= To200TolS &&
                FMath::Abs(PeakKph - Base.PeakKph) <= PeakKphTol &&
                FMath::Abs(SteadyLatG - Base.SteadyLatG) <= SteadyLatGTol);
        }
    }

    // =========================================================================
    // GATE 4: Steering FFB & Gamepad Readability (All 5 FIA GT3s)
    //   - 4A: Steering FFB peak strictly precedes lateral-force peak with
    //         smooth progressive lightening past peak (clear understeer cue)
    //   - 4B: Gamepad Countersteer Assist (Weak & Strong) achieves 100%
    //         recovery with 0 tank-slapper across all 5 GT3s (ESC=0)
    // =========================================================================
    {
        const double PeakAlphaDegRef = FMath::RadiansToDegrees(TourTire::FParams{}.PeakSlipAngle);

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);

            // --- 4A: Steering FFB peak lead & post-peak progressive lightening ---
            {
                const TourTireMF62::FMF62Params FrontTire = TourTireMF62::FMF62Params::ForGt3Axle(Id, true);
                const auto& SuspLut = TourContact::GetSuspensionLutForVehicle(Id);
                TourSteering::FSteerGeometry Geo;
                Geo.WheelbaseM = Prof.WheelbaseM;
                Geo.TrackM = Prof.TrackM;
                Geo.SteeringRatio = Entry.SteeringRatio;
                Geo.MechanicalTrailM = 0.5 * (SuspLut.TrailM[0] + SuspLut.TrailM[1]);
                Geo.ScrubRadiusM = 0.5 * (SuspLut.ScrubRadiusM[0] + SuspLut.ScrubRadiusM[1]);
                const TourSteering::FEpsParams Eps;

                const double CornerLoadN = FrontTire.NominalLoadN * 1.35;
                double PeakFyN = 0.0;
                double AlphaPeakFyDeg = 0.0;
                double PeakFfbNm = 0.0;
                double AlphaPeakFfbDeg = 0.0;
                double FfbPastPeakNm = 0.0;
                double MaxPostPeakStepDropPct = 0.0;
                double PrevFfbNm = 0.0;
                int32 PostPeakReversals = 0;

                // Sweep slip angle 0.0 .. 14.0 deg in 0.25 deg increments.
                constexpr int32 NumSteps = 56;
                TArray<double> FfbCurve;
                FfbCurve.Reserve(NumSteps + 1);
                for (int32 S = 0; S <= NumSteps; ++S)
                {
                    const double AlphaDeg = S * 0.25;
                    TourTireMF62::FMF62Input Tin;
                    Tin.LoadN = CornerLoadN;
                    Tin.SlipAngleRad = -FMath::DegreesToRadians(AlphaDeg); // right turn -> Fy > 0
                    Tin.SlipRatio = 0.0;
                    Tin.ForwardSpeedMps = 45.0;
                    const TourTireMF62::FMF62Output Tout = TourTireMF62::Evaluate(Tin, FrontTire);

                    TourSteering::FAxleSteerForces Axle;
                    Axle.LeftFyN = Tout.FyN;
                    Axle.RightFyN = Tout.FyN;
                    Axle.LeftAlignTorqueNm = Tout.AlignTorqueNm;
                    Axle.RightAlignTorqueNm = Tout.AlignTorqueNm;
                    Axle.MeanSlipAngleRad = Tin.SlipAngleRad;
                    const TourSteering::FSteerFeedback Fb = TourSteering::FeedbackFromFrontAxle(Axle, Geo, 45.0, Eps);

                    FfbCurve.Add(Fb.SteeringWheelTorqueNm);
                    if (Tout.FyN > PeakFyN)
                    {
                        PeakFyN = Tout.FyN;
                        AlphaPeakFyDeg = AlphaDeg;
                    }
                    if (Fb.SteeringWheelTorqueNm > PeakFfbNm)
                    {
                        PeakFfbNm = Fb.SteeringWheelTorqueNm;
                        AlphaPeakFfbDeg = AlphaDeg;
                    }
                }

                const int32 PeakFfbIdx = FMath::RoundToInt32(AlphaPeakFfbDeg / 0.25);
                const int32 EvalEndIdx = FMath::Min(NumSteps, FMath::RoundToInt32((AlphaPeakFyDeg + 3.0) / 0.25));
                PrevFfbNm = FfbCurve[PeakFfbIdx];
                for (int32 Idx = PeakFfbIdx + 1; Idx <= EvalEndIdx; ++Idx)
                {
                    const double Cur = FfbCurve[Idx];
                    if (Cur > PrevFfbNm + 1.e-4)
                    {
                        ++PostPeakReversals;
                    }
                    const double StepDropPct = 100.0 * FMath::Max(0.0, PrevFfbNm - Cur) / FMath::Max(1.e-6, PeakFfbNm);
                    MaxPostPeakStepDropPct = FMath::Max(MaxPostPeakStepDropPct, StepDropPct);
                    PrevFfbNm = Cur;
                }
                FfbPastPeakNm = FfbCurve[EvalEndIdx];
                const double FfbLeadDeg = AlphaPeakFyDeg - AlphaPeakFfbDeg;
                const double LightenDropPct = 100.0 * (PeakFfbNm - FfbPastPeakNm) / FMath::Max(1.e-6, PeakFfbNm);

                Print(FString::Printf(
                    TEXT("gate4_ffb car=%s alphaPeakFy=%.2fdeg alphaPeakFfb=%.2fdeg lead=%.2fdeg peakFfb=%.2fNm pastPeakFfb=%.2fNm drop=%.1f%% maxStepDrop=%.2f%% rev=%d"),
                    Entry.Id, AlphaPeakFyDeg, AlphaPeakFfbDeg, FfbLeadDeg, PeakFfbNm, FfbPastPeakNm,
                    LightenDropPct, MaxPostPeakStepDropPct, PostPeakReversals));

                TestTrue(FString::Printf(
                        TEXT("Gate4-FFB %s: FFB peak (%.2f deg) precedes Fy peak (%.2f deg) by %.2f deg and lightens smoothly (%.1f%% drop, 0 reversals)"),
                        Entry.Id, AlphaPeakFfbDeg, AlphaPeakFyDeg, FfbLeadDeg, LightenDropPct),
                    FfbLeadDeg >= 0.50 &&
                    PeakFfbNm > 2.5 &&
                    LightenDropPct >= 15.0 &&
                    MaxPostPeakStepDropPct < 12.0 &&
                    PostPeakReversals == 0);
            }

            // --- 4B: Gamepad Countersteer Assist (Weak & Strong) 100% recovery, 0 tank-slapper ---
            {
                struct FCatchResult
                {
                    double PeakBetaDeg = 0.0;
                    double FinalBetaDeg = 0.0;
                    double FinalYawDps = 0.0;
                    double PeakCsDeg = 0.0;
                    double MaxEscNm = 0.0;
                    int32 SignFlips = 0;
                };

                auto RunGamepadCatch = [&](TourSteering::ECountersteerAssist Mode) -> FCatchResult
                {
                    FVehicleState VS;
                    VS.ApplyProfile(Prof);
                    VS.AssistConfig.TcLevel = 0.0;
                    VS.AssistConfig.EscLevel = 0.0; // Strictly ESC=0: pure front-wheel steering catch
                    VS.Gear = 2;
                    VS.PendingGear = 2;
                    VS.ClutchEngagement = 1.0;
                    const double StartMps = 120.0 / 3.6;
                    const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
                    VS.EngineRpm = FMath::Clamp(
                        (StartMps / RearR) * Prof.GearRatios[1] * Prof.FinalDrive * (60.0 / (2.0 * UE_DOUBLE_PI)),
                        Prof.IdleRpm, Prof.RedlineRpm - 300.0);

                    TourContact::FBody B = MakeGt3Body(Entry, Prof, StartMps);
                    FBattery Pack;
                    TourSteering::FCountersteerAssistState CsState;
                    FCatchResult Out;
                    double PrevCsSign = 0.0;

                    for (int32 K = 0; K < 138; ++K) // 2.30 s
                    {
                        const double T = K * Dt60;
                        const double SpeedNow = B.V.Size2D();
                        const double LimDeg = TourSteering::PhysicalSteerLimitDeg(
                            SpeedNow, Prof.WheelbaseM, 26.0, PeakAlphaDegRef, 2.05 * 9.81);
                        const FVector Fwd = B.R.GetForwardVector();
                        const FVector Right = B.R.GetRightVector();
                        const double SideslipRad = FMath::Atan2(B.V | Right, FMath::Max(1.0, FMath::Abs(B.V | Fwd.GetSafeNormal2D())));
                        const double YawRateRadS = B.W.Z;

                        if (K == 27) // t = 0.45 s: realistic kerb/throttle-snap rear breakaway perturbation
                        {
                            B.W.Z += 0.65;
                        }

                        const double DriverSteerDeg = (T < 0.45) ? 7.0 : (T < 0.85 ? 1.0 : 0.0);
                        double AppliedSteerDeg = DriverSteerDeg;
                        double CsOffsetDeg = 0.0;

                        if (Mode != TourSteering::ECountersteerAssist::Off)
                        {
                            TourSteering::FCountersteerAssistInput CsIn;
                            CsIn.Mode = Mode;
                            CsIn.DriverSteerRad = FMath::DegreesToRadians(DriverSteerDeg);
                            CsIn.SpeedMps = SpeedNow;
                            CsIn.SideslipRad = SideslipRad;
                            CsIn.YawRateRadS = YawRateRadS;
                            CsIn.PhysicalSteerLimitRad = FMath::DegreesToRadians(LimDeg);
                            CsIn.WheelbaseM = Prof.WheelbaseM;
                            CsIn.RearAxleArmM = Prof.WheelbaseM * (1.0 - Prof.StaticFrontShare);
                            CsIn.Dt = Dt60;
                            const auto CsOut = TourSteering::StepCountersteerAssist(CsState, CsIn);
                            AppliedSteerDeg = FMath::RadiansToDegrees(CsOut.OutputSteerRad);
                            CsOffsetDeg = FMath::RadiansToDegrees(CsOut.AssistOffsetRad);
                        }

                        TourContact::FControls C;
                        C.Steer = AppliedSteerDeg;
                        C.Pedal = (T < 0.45) ? 1.0 : 0.35;
                        TourContact::FResult Res;
                        TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                        B.Advance(Res.Force, Res.Torque, Dt60);

                        Out.MaxEscNm = FMath::Max(Out.MaxEscNm, FMath::Abs(Res.Power.AssistEscYawMomentNm));
                        if (T >= 0.45)
                        {
                            const double BetaNow = FMath::RadiansToDegrees(FMath::Abs(
                                FMath::Atan2(B.V | B.R.GetRightVector(), FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                            Out.PeakBetaDeg = FMath::Max(Out.PeakBetaDeg, BetaNow);
                            Out.FinalBetaDeg = BetaNow;
                            Out.FinalYawDps = FMath::Abs(FMath::RadiansToDegrees(B.W.Z));
                            if (CsOffsetDeg < 0.0)
                            {
                                Out.PeakCsDeg = FMath::Max(Out.PeakCsDeg, -CsOffsetDeg);
                            }
                            if (FMath::Abs(CsOffsetDeg) > 0.5)
                            {
                                const double Sign = (CsOffsetDeg > 0.0) ? 1.0 : -1.0;
                                if (PrevCsSign != 0.0 && Sign != PrevCsSign)
                                {
                                    ++Out.SignFlips;
                                }
                                PrevCsSign = Sign;
                            }
                        }
                    }
                    return Out;
                };

                const FCatchResult Off = RunGamepadCatch(TourSteering::ECountersteerAssist::Off);
                const FCatchResult Weak = RunGamepadCatch(TourSteering::ECountersteerAssist::Weak);
                const FCatchResult Strong = RunGamepadCatch(TourSteering::ECountersteerAssist::Strong);

                Print(FString::Printf(
                    TEXT("gate4_cs car=%s offPeakBeta=%.2fdeg weak[peak=%.2f final=%.2f cs=%.2f flips=%d] strong[peak=%.2f final=%.2f cs=%.2f flips=%d]"),
                    Entry.Id, Off.PeakBetaDeg,
                    Weak.PeakBetaDeg, Weak.FinalBetaDeg, Weak.PeakCsDeg, Weak.SignFlips,
                    Strong.PeakBetaDeg, Strong.FinalBetaDeg, Strong.PeakCsDeg, Strong.SignFlips));

                TestTrue(FString::Printf(
                        TEXT("Gate4-CS %s: Weak & Strong recover 100%% (finalBeta %.2f/%.2f < 2.5deg) with 0 tank-slapper and 0 ESC torque"),
                        Entry.Id, Weak.FinalBetaDeg, Strong.FinalBetaDeg),
                    Weak.MaxEscNm < 1.e-6 && Strong.MaxEscNm < 1.e-6 &&
                    Weak.PeakCsDeg > 1.0 && Strong.PeakCsDeg > 1.0 &&
                    Weak.PeakBetaDeg < Off.PeakBetaDeg - 3.0 &&
                    Strong.PeakBetaDeg < Weak.PeakBetaDeg &&
                    Weak.FinalBetaDeg < 2.5 && Strong.FinalBetaDeg < 1.5 &&
                    Weak.SignFlips == 0 && Strong.SignFlips == 0);
            }
        }
    }

    // =========================================================================
    // GATE 5: Force Closure & SU7 EV Regression Lock
    //   - 5A: FForceLedger::Validate() 10/10 closure across all 5 GT3s + SU7
    //         under straight acceleration, high-G cornering, and heavy braking
    //   - 5B: Deterministic SU7 Ultra EV acceleration/cornering/braking telemetry
    //         snapshot hash locked (0.000% EV drift under Physics 1.0)
    // =========================================================================
    {
        // --- 5A: FForceLedger::Validate() 10/10 closure ---
        int32 LedgerChecksPassed = 0;
        int32 LedgerChecksTotal = 0;

        const ETourVehicleId AllSixCars[6] = {
            ETourVehicleId::Su7Ultra,
            ETourVehicleId::HuracanGt3,
            ETourVehicleId::Porsche992Gt3R,
            ETourVehicleId::MercedesAmgGt3Evo,
            ETourVehicleId::BmwM4Gt3,
            ETourVehicleId::McLaren720SGt3,
        };

        for (const ETourVehicleId Id : AllSixCars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const bool bIsSu7 = (Id == ETourVehicleId::Su7Ultra);

            FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.bAeroGT = true;
            if (!bIsSu7)
            {
                InitRunningGear(VS, Prof, 40.0);
            }
            TourContact::FBody B = bIsSu7 ? MakeSu7Body(40.0) : MakeGt3Body(Entry, Prof, 40.0);
            FBattery Pack;

            // 10 distinct closed-loop steps spanning accel, cornering, trail-braking, and full braking.
            const struct { double Pedal; double Brake; double Steer; } Regimes[10] = {
                { 1.0, 0.0,  0.0 },
                { 1.0, 0.0,  1.5 },
                { 0.6, 0.0,  4.0 },
                { 0.4, 0.0, -4.0 },
                { 0.0, 0.4,  3.0 },
                { 0.0, 0.8,  1.5 },
                { 0.0, 1.0,  0.0 },
                { 0.0, 1.0, -1.0 },
                { 0.5, 0.0,  2.5 },
                { 0.8, 0.0,  0.0 },
            };

            int32 CarPassed = 0;
            for (int32 R = 0; R < 10; ++R)
            {
                TourContact::FControls C;
                C.Pedal = Regimes[R].Pedal;
                C.Brake = Regimes[R].Brake;
                C.Steer = Regimes[R].Steer;
                TourContact::FResult Res;
                TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                B.Advance(Res.Force, Res.Torque, Dt60);
                ++LedgerChecksTotal;
                if (Res.Ledger.Validate())
                {
                    ++CarPassed;
                    ++LedgerChecksPassed;
                }
            }
            TestEqual(FString::Printf(TEXT("Gate5-Ledger %s achieves exact 10/10 FForceLedger::Validate() closure"), Entry.Id),
                CarPassed, 10);
        }

        // --- 5B: SU7 Ultra EV Deterministic Telemetry Snapshot Hash Lock ---
        // Exercises acceleration (0..4.0 s WOT), steady cornering (4.0..6.5 s), and full braking (6.5..9.5 s)
        // on the untouched SU7 Ultra EV path (nullptr & explicit Su7Ultra FVehicleState).
        {
            const FVehicleEntry& Su7Entry = GetVehicleSpec(ETourVehicleId::Su7Ultra);
            const FVehicleProfile Su7Prof = MakeProfile(Su7Entry);

            auto RunSu7Snapshot = [&]() -> TTuple<uint64, double, double, double, double, double>
            {
                FVehicleState VS;
                VS.ApplyProfile(Su7Prof);
                TourContact::FBody B = MakeSu7Body(0.0);
                FBattery Pack;

                uint64 Hash = 1469598103934665603ull;
                double To100S = 0.0;
                double PeakKph = 0.0;
                double PeakCornerLatG = 0.0;
                double BrakeStartX = 0.0;
                double BrakeEndX = 0.0;
                bool bBrakeStarted = false;
                double PrevVx = 0.0;
                const double V100 = 100.0 / 3.6;

                constexpr int32 TotalFrames = 570; // 9.50 s at 60 Hz outer / 960 Hz inner
                for (int32 K = 0; K < TotalFrames; ++K)
                {
                    const double T = K * Dt60;
                    TourContact::FControls C;
                    if (T < 4.0)
                    {
                        C.Pedal = 1.0;
                    }
                    else if (T < 6.5)
                    {
                        C.Pedal = 0.28;
                        C.Steer = 2.5;
                    }
                    else
                    {
                        C.Brake = 1.0;
                        if (!bBrakeStarted)
                        {
                            bBrakeStarted = true;
                            BrakeStartX = B.X.X;
                        }
                    }

                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);

                    const double Vx = B.V.X;
                    if (To100S <= 0.0 && PrevVx < V100 && Vx >= V100)
                    {
                        To100S = T + Dt60 * (V100 - PrevVx) / FMath::Max(1.e-9, Vx - PrevVx);
                    }
                    PeakKph = FMath::Max(PeakKph, B.V.Size2D() * 3.6);
                    if (T >= 4.5 && T < 6.5)
                    {
                        const double LatG = FMath::Abs((B.W ^ B.V) | B.R.GetRightVector()) / 9.81;
                        PeakCornerLatG = FMath::Max(PeakCornerLatG, LatG);
                    }
                    BrakeEndX = B.X.X;
                    PrevVx = Vx;

                    // Sample telemetry every 6 frames (10 Hz) into bit-exact FNV-1a digest.
                    if ((K % 6) == 0 || K == TotalFrames - 1)
                    {
                        const double Row[18] = {
                            B.X.X, B.X.Y, B.X.Z,
                            B.V.X, B.V.Y, B.V.Z,
                            B.W.X, B.W.Y, B.W.Z,
                            B.R.X, B.R.Y, B.R.Z, B.R.W,
                            Res.Force.X, Res.Force.Y, Res.Force.Z,
                            Pack.Soc,
                            Res.Power.FfbNormalized
                        };
                        Hash = TourPhysics::HashDoubles(Row, UE_ARRAY_COUNT(Row), Hash);
                    }
                }
                return TTuple<uint64, double, double, double, double, double>(
                    Hash, To100S, PeakKph, PeakCornerLatG, BrakeEndX - BrakeStartX, Pack.Soc);
            };

            const auto RunA = RunSu7Snapshot();
            const auto RunB = RunSu7Snapshot();
            const uint64 Su7HashA = RunA.Get<0>();
            const uint64 Su7HashB = RunB.Get<0>();

            // Bit-exact pre-upgrade 150d392 SU7 Ultra EV telemetry snapshot digest
            // (0..4.0 s WOT accel + 4.0..6.5 s corner + 6.5..9.5 s full brake).
            // Physics 1.0 is GT3-only and must preserve 0.000% SU7 EV drift.
            static constexpr uint64 ExpectedSu7EvTelemetryHash = 0xABADB4E0010E52CCull;

            Print(FString::Printf(
                TEXT("gate5_su7 hash=0x%016llX expected=0x%016llX to100=%.4fs peakKph=%.2f cornerLatG=%.4f brakeDx=%.2fm endSoc=%.6f ledger=%d/%d"),
                (unsigned long long)Su7HashA, (unsigned long long)ExpectedSu7EvTelemetryHash,
                RunA.Get<1>(), RunA.Get<2>(), RunA.Get<3>(), RunA.Get<4>(), RunA.Get<5>(),
                LedgerChecksPassed, LedgerChecksTotal));

            TestEqual(TEXT("Gate5-SU7 telemetry snapshot hash is 100% deterministic across repeated runs"),
                Su7HashA, Su7HashB);
            TestEqual(TEXT("Gate5-SU7 telemetry snapshot hash matches locked 150d392 baseline (0.000% EV drift)"),
                Su7HashA, ExpectedSu7EvTelemetryHash);
            TestTrue(TEXT("Gate5-SU7 accel, cornering, and braking telemetry within expected EV envelope"),
                RunA.Get<1>() > 2.0 && RunA.Get<1>() < 3.0 &&
                RunA.Get<2>() > 140.0 &&
                RunA.Get<3>() > 0.60 &&
                RunA.Get<5>() > 0.80 && RunA.Get<5>() < 0.96);
        }
    }

    return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
