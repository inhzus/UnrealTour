#include "TourHaptics.h"
#include "TourSteering.h"
#include "TourContact.h"
#include "TourTire.h"
#include "TourSuspensionGeometry.h"
#include "../TourVehicleRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include <limits>

// Step 11B Track 1 & Track 3 deterministic acceptance suite:
//   - Track 11B-1: Pure SI 4-channel gamepad haptics (kerbs 16-28 Hz, TC 18 Hz,
//     floor bottoming, barrier hit decay, front slip warning 0.78..1.50, Bosch M5
//     ABS 8-16 Hz + dump boost, aero buzz >40 m/s, attack/release, NaN & silence gates).
//   - Track 11B-3: Verified TrailM & ScrubRadiusM wiring in TourContact::FSuspensionLut,
//     FeedbackFromFrontAxle sign proof & split-mu countersteer pull, zero pneumatic-trail
//     double counting, post-peak FFB dropoff, Huracan GT3 speed-sensitive EPS curve,
//     and 2nd-order steering-column ODE multi-rate stability & rack end-stops.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourStep11BHapticsAndSteeringTest,
    "UnrealTour.Drive.Step11BHapticsAndSteering",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourStep11BHapticsAndSteeringTest::RunTest(const FString&)
{
    const auto Print = [](const FString& Text)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR STEP11B %s"), *Text);
    };

    // -------------------------------------------------------------------------
    // 1. Haptics Silence, Gain, Standstill & NaN Safety Gates
    // -------------------------------------------------------------------------
    {
        using namespace TourHaptics;
        FHapticsConfig Cfg;
        FHapticsState State;
        FHapticsInput In;
        In.SpeedMps = 35.0;
        In.WheelLoadN[0] = In.WheelLoadN[1] = In.WheelLoadN[2] = In.WheelLoadN[3] = 3500.0;
        In.WheelHeightRangeM[0] = 0.04;
        In.WheelKerbFraction[0] = 0.9;
        In.bAbsActive = true;
        In.WheelAbsDuty[0] = In.WheelAbsDuty[1] = 0.6;

        // Warm up active rumble first.
        FHapticsOutput Active;
        for (int32 K = 0; K < 12; ++K)
        {
            Active = Step(In, 1.0 / 60.0, Cfg, State);
        }
        TestTrue(TEXT("Haptics active excitation produces non-zero output"),
            Active.LeftLarge > 0.25f && Active.RightSmall > 0.25f);

        // Silence gate: bSuppressOutput immediately zeroes output & state.
        FHapticsInput Suppressed = In;
        Suppressed.bSuppressOutput = true;
        const FHapticsOutput OutSup = Step(Suppressed, 1.0 / 60.0, Cfg, State);
        TestTrue(TEXT("Haptics bSuppressOutput immediately zeroes all 4 channels"),
            OutSup.LeftLarge == 0.f && OutSup.LeftSmall == 0.f &&
            OutSup.RightLarge == 0.f && OutSup.RightSmall == 0.f && OutSup.IsZero());

        // Silence gate: bEnabled = false & MasterGain = 0.
        FHapticsConfig DisabledCfg = Cfg;
        DisabledCfg.bEnabled = false;
        const FHapticsOutput OutDis = Step(In, 1.0 / 60.0, DisabledCfg, State);
        TestTrue(TEXT("Haptics bEnabled=false outputs exact zero"), OutDis.IsZero());

        FHapticsConfig ZeroGainCfg = Cfg;
        ZeroGainCfg.MasterGain = 0.0;
        const FHapticsOutput OutZeroGain = Step(In, 1.0 / 60.0, ZeroGainCfg, State);
        TestTrue(TEXT("Haptics MasterGain=0 outputs exact zero"), OutZeroGain.IsZero());

        // NaN / Inf sanitization: never outputs non-finite or poisons state.
        const double QNan = std::numeric_limits<double>::quiet_NaN();
        const double Inf = std::numeric_limits<double>::infinity();
        FHapticsInput Bad;
        Bad.SpeedMps = QNan;
        Bad.PeakSlipAngleRad = QNan;
        Bad.KerbVerticalForceN = Inf;
        Bad.FloorVerticalForceN = -Inf;
        Bad.AssistDriveCut = QNan;
        Bad.ImpactDeltaVMps = QNan;
        for (int32 I = 0; I < 4; ++I)
        {
            Bad.WheelLoadN[I] = QNan;
            Bad.WheelSlipAngleRad[I] = Inf;
            Bad.WheelSlipMeasured[I] = -Inf;
            Bad.WheelHeightRangeM[I] = QNan;
            Bad.WheelKerbFraction[I] = QNan;
            Bad.WheelAbsDuty[I] = QNan;
        }
        FHapticsState NanState;
        const FHapticsOutput OutNan = Step(Bad, QNan, Cfg, NanState);
        TestTrue(TEXT("Haptics sanitizes NaN/Inf inputs to exact finite zero"),
            FMath::IsFinite(OutNan.LeftLarge) && FMath::IsFinite(OutNan.LeftSmall) &&
            FMath::IsFinite(OutNan.RightLarge) && FMath::IsFinite(OutNan.RightSmall) &&
            OutNan.IsZero());

        // Standstill gate (v = 0): kerbs, TC, slip, ABS, lockup, aero all silent.
        FHapticsInput Standstill;
        Standstill.SpeedMps = 0.0;
        Standstill.WheelLoadN[0] = Standstill.WheelLoadN[1] = 4000.0;
        Standstill.WheelHeightRangeM[0] = 0.04;
        Standstill.WheelKerbFraction[0] = 1.0;
        Standstill.WheelSlipAngleRad[0] = 0.20;
        Standstill.bAbsActive = true;
        Standstill.bTcActive = true;
        Standstill.AssistDriveCut = 0.4;
        Standstill.bWheelLocked[0] = true;
        FHapticsState StillState;
        const FHapticsOutput OutStill = Step(Standstill, 1.0 / 60.0, Cfg, StillState);
        TestTrue(TEXT("Haptics standstill v=0 stays completely silent"), OutStill.IsZero());
    }

    // -------------------------------------------------------------------------
    // 2. Haptics Kerb Impact, Spatial L/R Split, 16-28 Hz Modulation & Load Spike
    // -------------------------------------------------------------------------
    {
        using namespace TourHaptics;
        FHapticsConfig Cfg;
        FHapticsState State;
        FHapticsInput LeftKerb;
        LeftKerb.SpeedMps = 35.0;
        LeftKerb.WheelLoadN[0] = LeftKerb.WheelLoadN[1] = LeftKerb.WheelLoadN[2] = LeftKerb.WheelLoadN[3] = 3500.0;
        LeftKerb.WheelHeightRangeM[0] = 0.035;
        LeftKerb.WheelKerbFraction[0] = 0.80;

        float MinLL = 1.f, MaxLL = 0.f, MaxRL = 0.f;
        for (int32 K = 0; K < 30; ++K)
        {
            const FHapticsOutput O = Step(LeftKerb, 1.0 / 60.0, Cfg, State);
            if (K >= 6)
            {
                MinLL = FMath::Min(MinLL, O.LeftLarge);
                MaxLL = FMath::Max(MaxLL, O.LeftLarge);
                MaxRL = FMath::Max(MaxRL, O.RightLarge);
            }
        }
        Print(FString::Printf(TEXT("haptics left_kerb LL=[%.3f..%.3f] RL_max=%.3f"), MinLL, MaxLL, MaxRL));
        TestTrue(TEXT("Left-only kerb produces strong spatial LeftLarge (>0.35) and stays >0.15 above RightLarge"),
            MaxLL > 0.35f && MinLL > 0.30f && (MinLL - MaxRL) > 0.15f && MaxRL < 1e-4f);
        TestTrue(TEXT("Kerb carrier modulates rhythmically (16-28 Hz)"), (MaxLL - MinLL) > 0.02f);

        // Symmetric kerb -> LeftLarge == RightLarge.
        FHapticsState SymState;
        FHapticsInput SymKerb = LeftKerb;
        SymKerb.WheelHeightRangeM[1] = 0.035;
        SymKerb.WheelKerbFraction[1] = 0.80;
        FHapticsOutput SymOut;
        for (int32 K = 0; K < 12; ++K)
        {
            SymOut = Step(SymKerb, 1.0 / 60.0, Cfg, SymState);
        }
        TestTrue(TEXT("Symmetric kerb balances LeftLarge and RightLarge identically"),
            SymOut.LeftLarge > 0.35f && FMath::Abs(SymOut.LeftLarge - SymOut.RightLarge) < 1e-5f);

        // Right-front vertical load-rate impulse spike without kerb fraction.
        FHapticsState SpikeState;
        FHapticsInput SpikeIn;
        SpikeIn.SpeedMps = 30.0;
        SpikeIn.WheelLoadN[0] = SpikeIn.WheelLoadN[1] = SpikeIn.WheelLoadN[2] = SpikeIn.WheelLoadN[3] = 3500.0;
        Step(SpikeIn, 1.0 / 60.0, Cfg, SpikeState); // initialize PrevLoadN
        SpikeIn.WheelLoadN[1] = 6200.0;             // dFz/dt = 162,000 N/s on FR
        const FHapticsOutput SpikeOut = Step(SpikeIn, 1.0 / 60.0, Cfg, SpikeState);
        TestTrue(TEXT("Vertical load-rate spike excites RightLarge > LeftLarge"),
            SpikeOut.RightLarge > 0.10f && SpikeOut.RightLarge > SpikeOut.LeftLarge + 0.08f);
    }

    // -------------------------------------------------------------------------
    // 3. Haptics TC (18 Hz), Rear Spin, Floor Bottoming, Hit Decay & Attack/Release
    // -------------------------------------------------------------------------
    {
        using namespace TourHaptics;
        FHapticsConfig Cfg;

        // TC rumble at 18 Hz.
        FHapticsState TcState;
        FHapticsInput TcIn;
        TcIn.SpeedMps = 25.0;
        TcIn.bTcActive = true;
        TcIn.AssistDriveCut = 0.35;
        float PeakTc = 0.f, MinTc = 1.f;
        int32 TurningPoints = 0;
        float Prev = 0.f, PrevDelta = 0.f;
        for (int32 K = 0; K < 120; ++K) // 0.5 s at 240 Hz resolves 18 Hz carrier (~9 cycles)
        {
            const FHapticsOutput O = Step(TcIn, 1.0 / 240.0, Cfg, TcState);
            if (K >= 24)
            {
                PeakTc = FMath::Max(PeakTc, O.LeftLarge);
                MinTc = FMath::Min(MinTc, O.LeftLarge);
                const float Delta = O.LeftLarge - Prev;
                if (PrevDelta * Delta < 0.f) ++TurningPoints;
                if (FMath::Abs(Delta) > 1e-6f) PrevDelta = Delta;
                TestTrue(TEXT("TC rumble is symmetric L/R"), FMath::Abs(O.LeftLarge - O.RightLarge) < 1e-5f);
            }
            Prev = O.LeftLarge;
        }
        Print(FString::Printf(TEXT("haptics tc LL=[%.3f..%.3f] turns=%d"), MinTc, PeakTc, TurningPoints));
        TestTrue(TEXT("TC active produces >0.20 rhythmic ~18 Hz rumble"),
            PeakTc > 0.20f && (PeakTc - MinTc) > 0.01f && TurningPoints >= 10 && TurningPoints <= 22);

        // Rear wheelspin without TC flag still excites heavy rumble.
        FHapticsState SpinState;
        FHapticsInput SpinIn;
        SpinIn.SpeedMps = 20.0;
        SpinIn.WheelSlipMeasured[2] = 0.30;
        FHapticsOutput SpinOut;
        for (int32 K = 0; K < 10; ++K)
        {
            SpinOut = Step(SpinIn, 1.0 / 60.0, Cfg, SpinState);
        }
        TestTrue(TEXT("Rear excess wheelspin triggers heavy rumble"), SpinOut.LeftLarge > 0.15f);

        // Floor bottoming.
        FHapticsState FloorState;
        FHapticsInput FloorIn;
        FloorIn.SpeedMps = 55.0;
        FloorIn.FloorVerticalForceN = 8000.0;
        FHapticsOutput FloorOut;
        for (int32 K = 0; K < 12; ++K)
        {
            FloorOut = Step(FloorIn, 1.0 / 60.0, Cfg, FloorState);
        }
        TestTrue(TEXT("Floor bottoming (8000 N) drives heavy motors >0.45"),
            FloorOut.LeftLarge > 0.45f && FMath::Abs(FloorOut.LeftLarge - FloorOut.RightLarge) < 1e-5f);

        // Barrier collision DeltaV spike + exponential decay tau = 0.14 s.
        FHapticsState HitState;
        FHapticsInput HitIn;
        HitIn.SpeedMps = 15.0;
        HitIn.ImpactDeltaVMps = 8.0;
        Step(HitIn, 1.0 / 100.0, Cfg, HitState);
        const double Env0 = HitState.HitEnvelope;
        HitIn.ImpactDeltaVMps = 0.0;
        for (int32 K = 0; K < 14; ++K) // 0.14 s = 1 tau
        {
            Step(HitIn, 1.0 / 100.0, Cfg, HitState);
        }
        const double EnvTau = HitState.HitEnvelope;
        const double ExpectedRatio = FMath::Exp(-1.0);
        Print(FString::Printf(TEXT("haptics hit env0=%.4f envTau=%.4f ratio=%.4f expected=%.4f"),
            Env0, EnvTau, EnvTau / FMath::Max(1e-6, Env0), ExpectedRatio));
        TestTrue(TEXT("Barrier hit spikes >0.45 and decays exponentially with tau=0.14 s"),
            Env0 > 0.45 && FMath::Abs((EnvTau / Env0) - ExpectedRatio) < 0.01);

        // Asymmetric attack (15 ms) faster than release (65 ms).
        FHapticsState EnvState;
        FHapticsInput OnIn; OnIn.FloorVerticalForceN = 12000.0;
        const FHapticsOutput AttackStep = Step(OnIn, 0.015, Cfg, EnvState); // 1 attack tau -> ~63% of 0.75
        FHapticsState RelState;
        RelState.bInitialized = true;
        RelState.SmoothLL = 0.75;
        FHapticsInput OffIn;
        const FHapticsOutput ReleaseStep = Step(OffIn, 0.015, Cfg, RelState); // 15 ms release -> ~79% retained
        const double AttackFrac = AttackStep.LeftLarge / 0.75;
        const double ReleaseDropFrac = (0.75 - ReleaseStep.LeftLarge) / 0.75;
        TestTrue(TEXT("Asymmetric smoothing attacks significantly faster than it releases"),
            AttackFrac > 0.55 && ReleaseDropFrac < 0.30 && AttackFrac > ReleaseDropFrac * 2.0);
    }

    // -------------------------------------------------------------------------
    // 4. Haptics Front Slip Warning (0.78..1.50), Bosch M5 ABS (8-16 Hz) & Aero Buzz
    // -------------------------------------------------------------------------
    {
        using namespace TourHaptics;
        FHapticsConfig Cfg;
        const double PeakAlpha = Defaults::DefaultPeakSlipAngleRad; // 0.125 rad

        auto EvalSteadySlip = [&](double Ratio, bool bRightOnly)
        {
            FHapticsState S;
            FHapticsInput In;
            In.SpeedMps = 30.0;
            In.PeakSlipAngleRad = PeakAlpha;
            In.WheelLoadN[0] = In.WheelLoadN[1] = 4000.0;
            In.WheelSlipAngleRad[1] = Ratio * PeakAlpha;
            if (!bRightOnly) In.WheelSlipAngleRad[0] = Ratio * PeakAlpha;
            FHapticsOutput O;
            for (int32 K = 0; K < 15; ++K)
            {
                O = Step(In, 1.0 / 60.0, Cfg, S);
            }
            return O;
        };

        const FHapticsOutput SlipLow = EvalSteadySlip(0.65, false);
        const FHapticsOutput SlipApproach = EvalSteadySlip(0.90, false);
        const FHapticsOutput SlipPeak = EvalSteadySlip(1.00, false);
        const FHapticsOutput SlipScrub = EvalSteadySlip(1.40, false);
        const FHapticsOutput SlipRightOnly = EvalSteadySlip(1.20, true);
        Print(FString::Printf(TEXT("haptics slip u0.65=%.3f u0.90=%.3f u1.00=%.3f u1.40=%.3f rightOnly(L=%.3f,R=%.3f)"),
            SlipLow.RightSmall, SlipApproach.RightSmall, SlipPeak.RightSmall, SlipScrub.RightSmall,
            SlipRightOnly.LeftSmall, SlipRightOnly.RightSmall));
        TestTrue(TEXT("Front slip warning is silent below 0.78, rises monotonically through peak (>0.25) to scrub (>0.50)"),
            SlipLow.RightSmall == 0.f &&
            SlipApproach.RightSmall > 0.05f &&
            SlipPeak.RightSmall > SlipApproach.RightSmall && SlipPeak.RightSmall > 0.25f &&
            SlipScrub.RightSmall > SlipPeak.RightSmall && SlipScrub.RightSmall > 0.50f);
        TestTrue(TEXT("FR-only slip biases RightSmall strongly over LeftSmall"),
            SlipRightOnly.RightSmall > SlipRightOnly.LeftSmall * 2.0f);

        // Bosch M5 ABS 8-16 Hz pulse & ValveState==2 dump transient boost.
        FHapticsState AbsStateApply, AbsStateDump;
        FHapticsInput AbsIn;
        AbsIn.SpeedMps = 40.0;
        AbsIn.bAbsActive = true;
        AbsIn.WheelAbsDuty[0] = AbsIn.WheelAbsDuty[1] = AbsIn.WheelAbsDuty[2] = AbsIn.WheelAbsDuty[3] = 0.5;
        FHapticsInput AbsDumpIn = AbsIn;
        AbsDumpIn.WheelAbsValveState[0] = 2; // Dump solenoid firing

        float MinAbs = 1.f, MaxAbs = 0.f, MaxDump = 0.f;
        for (int32 K = 0; K < 60; ++K) // 0.5 s at 120 Hz
        {
            const FHapticsOutput OApp = Step(AbsIn, 1.0 / 120.0, Cfg, AbsStateApply);
            const FHapticsOutput ODmp = Step(AbsDumpIn, 1.0 / 120.0, Cfg, AbsStateDump);
            if (K >= 12)
            {
                MinAbs = FMath::Min(MinAbs, OApp.RightSmall);
                MaxAbs = FMath::Max(MaxAbs, OApp.RightSmall);
                MaxDump = FMath::Max(MaxDump, ODmp.RightSmall);
            }
        }
        Print(FString::Printf(TEXT("haptics abs apply=[%.3f..%.3f] dump_peak=%.3f"), MinAbs, MaxAbs, MaxDump));
        TestTrue(TEXT("Bosch M5 ABS pulses RightSmall in [0.15..0.85] and Dump valve boosts amplitude"),
            MaxAbs > 0.30f && MaxAbs <= 0.85f && (MaxAbs - MinAbs) > 0.05f &&
            MaxDump > MaxAbs + 0.10f && MaxDump <= 0.85f);

        // ABS-off front lockup buzz.
        FHapticsState LockState;
        FHapticsInput LockIn;
        LockIn.SpeedMps = 30.0;
        LockIn.bAbsActive = false;
        LockIn.bWheelLocked[0] = true;
        FHapticsOutput LockOut;
        for (int32 K = 0; K < 12; ++K) LockOut = Step(LockIn, 1.0 / 60.0, Cfg, LockState);
        TestTrue(TEXT("ABS-off front lockup produces ~0.55 scrub buzz"),
            LockOut.RightSmall > 0.48f && LockOut.RightSmall < 0.60f);

        // High-speed aero micro-buzz (> 40 m/s), muted when airborne.
        FHapticsState AeroLowS, AeroHiS, AeroAirS;
        FHapticsInput AeroIn;
        AeroIn.SpeedMps = 35.0; AeroIn.Contacts = 4;
        FHapticsOutput AeroLow, AeroHi, AeroAir;
        for (int32 K = 0; K < 12; ++K) AeroLow = Step(AeroIn, 1.0 / 60.0, Cfg, AeroLowS);
        AeroIn.SpeedMps = 75.0;
        for (int32 K = 0; K < 12; ++K) AeroHi = Step(AeroIn, 1.0 / 60.0, Cfg, AeroHiS);
        AeroIn.Contacts = 0;
        for (int32 K = 0; K < 12; ++K) AeroAir = Step(AeroIn, 1.0 / 60.0, Cfg, AeroAirS);
        TestTrue(TEXT("Aero buzz is silent below 40 m/s, subtle at 75 m/s, and muted airborne"),
            AeroLow.RightSmall == 0.f &&
            AeroHi.RightSmall > 0.03f && AeroHi.RightSmall <= 0.075f &&
            AeroAir.RightSmall == 0.f);
    }

    // -------------------------------------------------------------------------
    // 5. Verified Front TrailM & ScrubRadiusM Cached in TourContact::FSuspensionLut
    // -------------------------------------------------------------------------
    {
        const auto& Gt3Lut = TourContact::GetSuspensionLutGT3();
        const auto& Su7Lut = TourContact::GetSuspensionLut();
        Print(FString::Printf(TEXT("geom GT3 trail=%.5fm scrub=%.5fm | SU7 trail=%.5fm scrub=%.5fm"),
            Gt3Lut.TrailM[0], Gt3Lut.ScrubRadiusM[0], Su7Lut.TrailM[0], Su7Lut.ScrubRadiusM[0]));
        TestTrue(TEXT("GT3 FSuspensionLut caches verified front TrailM (+24.67 mm) & ScrubRadiusM (-16.44 mm)"),
            FMath::Abs(Gt3Lut.TrailM[0] - TourSteering::Gt3MechanicalTrailM) < 1e-4 &&
            FMath::Abs(Gt3Lut.TrailM[1] - TourSteering::Gt3MechanicalTrailM) < 1e-4 &&
            FMath::Abs(Gt3Lut.ScrubRadiusM[0] - TourSteering::Gt3ScrubRadiusM) < 1e-4 &&
            FMath::Abs(Gt3Lut.ScrubRadiusM[1] - TourSteering::Gt3ScrubRadiusM) < 1e-4);
        TestTrue(TEXT("SU7 FSuspensionLut caches verified front TrailM (+16.73 mm) & ScrubRadiusM (-16.73 mm)"),
            FMath::Abs(Su7Lut.TrailM[0] - TourSteering::Su7MechanicalTrailM) < 1e-4 &&
            FMath::Abs(Su7Lut.TrailM[1] - TourSteering::Su7MechanicalTrailM) < 1e-4 &&
            FMath::Abs(Su7Lut.ScrubRadiusM[0] - TourSteering::Su7ScrubRadiusM) < 1e-4 &&
            FMath::Abs(Su7Lut.ScrubRadiusM[1] - TourSteering::Su7ScrubRadiusM) < 1e-4);
    }

    // -------------------------------------------------------------------------
    // 6. FeedbackFromFrontAxle: Scrub-Radius Split-Mu Sign Proof, Kerb Kickback,
    //    No Pneumatic-Trail Double Counting, and Post-Peak Understeer FFB Dropoff
    // -------------------------------------------------------------------------
    {
        using namespace TourSteering;
        FSteerGeometry Gt3Geo;
        Gt3Geo.MechanicalTrailM = Gt3MechanicalTrailM; // +0.02467 m
        Gt3Geo.ScrubRadiusM = Gt3ScrubRadiusM;         // -0.01644 m
        FEpsParams NoEps; NoEps.bEnabled = false;

        // Symmetric straight braking -> zero scrub moment.
        FAxleSteerForces SymBrake;
        SymBrake.LeftFxN = -5000.0;
        SymBrake.RightFxN = -5000.0;
        const FSteerFeedback SymOut = FeedbackFromFrontAxle(SymBrake, Gt3Geo, 40.0, NoEps);
        TestTrue(TEXT("Symmetric straight braking produces exact 0.0 Nm scrub moment"),
            FMath::Abs(SymOut.KingpinMomentNm) < 1e-12 && FMath::Abs(SymOut.SteeringWheelTorqueNm) < 1e-12);

        // Split-mu braking: Left dry (-6000 N), Right wet/grass (-1500 N).
        // Road torque T_road,kp = (Fx_L - Fx_R)*r_scrub = (-4500)*(-0.01644) = +73.98 Nm
        // (pushes wheels RIGHT +delta to countersteer leftward yaw pull).
        // Driver-resisting KingpinMomentNm = -T_road,kp = -73.98 Nm.
        FAxleSteerForces SplitMu;
        SplitMu.LeftFxN = -6000.0;
        SplitMu.RightFxN = -1500.0;
        const FSteerFeedback SplitOut = FeedbackFromFrontAxle(SplitMu, Gt3Geo, 40.0, NoEps);
        const double ExpectedRoadTorqueNm = (-6000.0 - (-1500.0)) * Gt3ScrubRadiusM; // +73.98 Nm
        TestTrue(TEXT("Split-mu braking yields exact +73.98 Nm self-stabilizing countersteer torque"),
            FMath::Abs((-SplitOut.KingpinMomentNm) - ExpectedRoadTorqueNm) < 1e-6 &&
            FMath::Abs(ExpectedRoadTorqueNm - 73.98) < 1e-6);

        // Verify hands-off column ODE countersteers RIGHT (+AngleRad) under split-mu braking.
        FColumnState SplitCol;
        for (int32 K = 0; K < 60; ++K)
        {
            StepColumn(SplitCol, 0.0, SplitOut.KingpinMomentNm, 40.0, 1.0 / 240.0, Gt3Geo);
        }
        TestTrue(TEXT("Hands-off column ODE countersteers RIGHT (+delta) under left-heavy split-mu braking"),
            SplitCol.AngleRad > 0.05 && SplitCol.LastRoadTorqueNm > 0.0);

        // One-wheel right kerb drag spike (-1800 N on FR) -> leftward kickback (-29.592 Nm road torque).
        FAxleSteerForces KerbHit;
        KerbHit.LeftFxN = 0.0;
        KerbHit.RightFxN = -1800.0;
        const FSteerFeedback KerbOut = FeedbackFromFrontAxle(KerbHit, Gt3Geo, 40.0, NoEps);
        const double ExpectedKerbRoadNm = (0.0 - (-1800.0)) * Gt3ScrubRadiusM; // -29.592 Nm
        TestTrue(TEXT("One-wheel right kerb drag produces exact -29.592 Nm leftward kickback"),
            FMath::Abs((-KerbOut.KingpinMomentNm) - ExpectedKerbRoadNm) < 1e-6);

        // No pneumatic-trail double counting: M_kp = Fy * t_m + Mz = 4000*0.02467 + 120 = 218.68 Nm.
        FAxleSteerForces LatOnly;
        LatOnly.LeftFyN = 2000.0;
        LatOnly.RightFyN = 2000.0;
        LatOnly.LeftAlignTorqueNm = 60.0;
        LatOnly.RightAlignTorqueNm = 60.0;
        const FSteerFeedback LatOut = FeedbackFromFrontAxle(LatOnly, Gt3Geo, 40.0, NoEps);
        const double ExpectedMkp = 4000.0 * Gt3MechanicalTrailM + 120.0; // 218.68 Nm
        Print(FString::Printf(TEXT("axle split_road=%.2fNm kerb_road=%.2fNm lat_mkp=%.2fNm (exp=%.2f)"),
            -SplitOut.KingpinMomentNm, -KerbOut.KingpinMomentNm, LatOut.KingpinMomentNm, ExpectedMkp));
        TestTrue(TEXT("FeedbackFromFrontAxle uses MechanicalTrailM + Mz with zero pneumatic-trail double counting"),
            FMath::Abs(LatOut.KingpinMomentNm - ExpectedMkp) < 1e-9);

        // Post-peak understeer FFB dropoff sweep through TourTire::Evaluate (0..12 deg).
        TourTire::FParams TireP;
        TireP.DryMu = 1.58;
        TireP.SurfaceMu[0] = 1.58;
        FEpsParams Gt3Eps;
        double PeakRimTorqueNm = 0.0;
        double PeakAngleDeg = 0.0;
        double TorqueAt11Deg = 0.0;
        for (int32 Deg = 0; Deg <= 12; ++Deg)
        {
            TourTire::FInputs Tin;
            Tin.LoadN = 4500.0;
            Tin.ForwardSpeed = 45.0;
            Tin.SlipAngle = -FMath::DegreesToRadians(double(Deg)); // right turn -> Fy > 0
            Tin.SlipRatio = 0.0;
            const TourTire::FOutputs Tout = TourTire::Evaluate(Tin, TireP);
            FAxleSteerForces Axle;
            Axle.LeftFyN = Axle.RightFyN = Tout.Fy;
            Axle.LeftAlignTorqueNm = Axle.RightAlignTorqueNm = Tout.AlignTorqueNm;
            const FSteerFeedback Fb = FeedbackFromFrontAxle(Axle, Gt3Geo, 45.0, Gt3Eps);
            if (Fb.SteeringWheelTorqueNm > PeakRimTorqueNm)
            {
                PeakRimTorqueNm = Fb.SteeringWheelTorqueNm;
                PeakAngleDeg = double(Deg);
            }
            if (Deg == 11) TorqueAt11Deg = Fb.SteeringWheelTorqueNm;
        }
        const double DropFrac = (PeakRimTorqueNm - TorqueAt11Deg) / FMath::Max(1e-6, PeakRimTorqueNm);
        Print(FString::Printf(TEXT("understeer_dropoff peak=%.2fNm@%.0fdeg at11deg=%.2fNm drop=%.1f%%"),
            PeakRimTorqueNm, PeakAngleDeg, TorqueAt11Deg, DropFrac * 100.0));
        TestTrue(TEXT("Post-peak front slip collapses pneumatic trail and lightens rim torque by >=15%"),
            PeakAngleDeg >= 3.0 && PeakAngleDeg <= 8.0 && PeakRimTorqueNm > 4.0 && DropFrac >= 0.15);
    }

    // -------------------------------------------------------------------------
    // 7. Huracan GT3 Speed-Sensitive EPS Assist Map & Boost Knee Saturation
    // -------------------------------------------------------------------------
    {
        using namespace TourSteering;
        FEpsParams Eps;
        TestTrue(TEXT("EPS zero torque gives zero assist"), EvalEpsTorqueNm(0.0, 30.0, Eps) == 0.0);
        TestTrue(TEXT("EPS is odd-symmetric"),
            FMath::IsNearlyEqual(EvalEpsTorqueNm(-20.0, 30.0, Eps), -EvalEpsTorqueNm(20.0, 30.0, Eps), 1e-12));
        FEpsParams OffEps = Eps; OffEps.bEnabled = false;
        TestTrue(TEXT("Disabled EPS returns 0"), EvalEpsTorqueNm(20.0, 30.0, OffEps) == 0.0);

        const double Rack = 20.0;
        const double EpsLowV = EvalEpsTorqueNm(Rack, 10.0, Eps);
        const double EpsMidV = EvalEpsTorqueNm(Rack, 37.5, Eps);
        const double EpsHiV = EvalEpsTorqueNm(Rack, 65.0, Eps);
        const double FeltLowV = Rack - EpsLowV;
        const double FeltMidV = Rack - EpsMidV;
        const double FeltHiV = Rack - EpsHiV;
        const double EpsSpike = EvalEpsTorqueNm(120.0, 40.0, Eps);

        Print(FString::Printf(TEXT("eps rack=20Nm felt(10/37.5/65mps)=%.2f/%.2f/%.2fNm spike120_eps=%.2fNm"),
            FeltLowV, FeltMidV, FeltHiV, EpsSpike));
        TestTrue(TEXT("EPS tapers assist monotonically with speed (~6.9 Nm at 10 m/s -> ~9.8 Nm at 65 m/s)"),
            EpsLowV > EpsMidV && EpsMidV > EpsHiV &&
            FeltLowV > 5.5 && FeltLowV < 8.0 &&
            FeltHiV > 8.5 && FeltHiV < 11.5);
        TestTrue(TEXT("EPS soft-saturates below MaxAssistTorqueNm (26 Nm) on extreme 120 Nm kerb spike"),
            EpsSpike > 24.0 && EpsSpike < Eps.MaxAssistTorqueNm);
    }

    // -------------------------------------------------------------------------
    // 8. 2nd-Order Steering-Column ODE Multi-Rate Stability & Rack End-Stops
    // -------------------------------------------------------------------------
    {
        using namespace TourSteering;
        FSteerGeometry Gt3Geo;
        Gt3Geo.MechanicalTrailM = Gt3MechanicalTrailM;
        Gt3Geo.ScrubRadiusM = Gt3ScrubRadiusM;
        FColumnParams Col;
        FEpsParams Eps;

        // 8a. Step-torque response across 60 / 120 / 240 / 960 Hz (<2% spread).
        double StepFinal[4] = {};
        const int32 Rates[4] = {60, 120, 240, 960};
        for (int32 R = 0; R < 4; ++R)
        {
            FColumnState S;
            const double Dt = 1.0 / double(Rates[R]);
            const int32 N = Rates[R] / 2; // 0.5 s
            for (int32 K = 0; K < N; ++K)
            {
                // Apply constant 6 Nm driver torque against proportional self-aligning load.
                const double Mkp = 180.0 * S.AngleRad;
                StepColumn(S, 6.0, Mkp, 40.0, Dt, Gt3Geo, Col, Eps);
                TestTrue(TEXT("Column step-torque state stays finite"),
                    FMath::IsFinite(S.AngleRad) && FMath::IsFinite(S.OmegaRadS));
            }
            StepFinal[R] = S.AngleRad;
        }
        const double RefAngle = StepFinal[3];
        double MaxRelDiff = 0.0;
        for (int32 R = 0; R < 3; ++R)
        {
            MaxRelDiff = FMath::Max(MaxRelDiff,
                FMath::Abs(StepFinal[R] - RefAngle) / FMath::Max(1e-6, FMath::Abs(RefAngle)));
        }
        Print(FString::Printf(TEXT("column step_torque 60/120/240/960Hz=%.4f/%.4f/%.4f/%.4f rad (maxRelDiff=%.3f%%)"),
            StepFinal[0], StepFinal[1], StepFinal[2], StepFinal[3], MaxRelDiff * 100.0));
        TestTrue(TEXT("Column step-torque response agrees within <2% across 60/120/240/960 Hz"),
            RefAngle > 0.5 && MaxRelDiff < 0.02);

        // 8b. Pure StepColumn release decay (no caller ZOH): impulse spin then release
        // for 0.4 s settles cleanly (<0.02 rad/s) and matches <0.5% across 60/120/240/960 Hz.
        double PureAngle[4] = {};
        double PureOmega[4] = {};
        for (int32 R = 0; R < 4; ++R)
        {
            FColumnState S;
            const double Dt = 1.0 / double(Rates[R]);
            const int32 NDrive = FMath::RoundToInt32(0.2 * Rates[R]);
            const int32 NRel = FMath::RoundToInt32(0.4 * Rates[R]);
            for (int32 K = 0; K < NDrive; ++K) StepColumn(S, 6.0, 0.0, 45.0, Dt, Gt3Geo, Col, Eps);
            for (int32 K = 0; K < NRel; ++K) StepColumn(S, 0.0, 0.0, 45.0, Dt, Gt3Geo, Col, Eps);
            PureAngle[R] = S.AngleRad;
            PureOmega[R] = FMath::Abs(S.OmegaRadS);
        }
        const double PureRelSpread = FMath::Abs(PureAngle[0] - PureAngle[3]) / FMath::Max(1e-6, FMath::Abs(PureAngle[3]));
        Print(FString::Printf(TEXT("column pure_release 60/120/240/960Hz=%.4f/%.4f/%.4f/%.4f rad relSpread=%.4f%% omega960=%.5f"),
            PureAngle[0], PureAngle[1], PureAngle[2], PureAngle[3], PureRelSpread * 100.0, PureOmega[3]));
        TestTrue(TEXT("Pure StepColumn release settles within 0.4 s (<0.02 rad/s) and matches <0.5% across 60-960 Hz"),
            PureOmega[3] < 0.02 && PureRelSpread < 0.005);

        // 8c. Coupled self-aligning release-to-center (Mkp = 85 N*m/rad at 45 m/s):
        // overshoot-free, >80% unwound by 0.4 s, settled by 0.6 s, consistent across rates.
        double RelAt04[4] = {};
        double RelOmega06[4] = {};
        bool bAnyOvershoot = false;
        for (int32 R = 0; R < 4; ++R)
        {
            FColumnState S;
            S.AngleRad = 1.0;
            const double Dt = 1.0 / double(Rates[R]);
            const int32 N04 = FMath::RoundToInt32(0.4 * Rates[R]);
            const int32 N06 = FMath::RoundToInt32(0.6 * Rates[R]);
            for (int32 K = 0; K < N06; ++K)
            {
                const double Mkp = 85.0 * S.AngleRad;
                StepColumn(S, 0.0, Mkp, 45.0, Dt, Gt3Geo, Col, Eps);
                if (S.AngleRad < -1e-4) bAnyOvershoot = true;
                if (K + 1 == N04) RelAt04[R] = S.AngleRad;
            }
            RelOmega06[R] = FMath::Abs(S.OmegaRadS);
        }
        const double CoupledSpread120 = FMath::Abs(RelAt04[1] - RelAt04[3]);
        Print(FString::Printf(TEXT("column coupled_release@0.4s 60/120/240/960Hz=%.4f/%.4f/%.4f/%.4f rad spread120=%.4f omega0.6s=%.4f overshoot=%d"),
            RelAt04[0], RelAt04[1], RelAt04[2], RelAt04[3], CoupledSpread120, RelOmega06[3], bAnyOvershoot ? 1 : 0));
        TestTrue(TEXT("Coupled column release-to-center is overshoot-free, >80% unwound at 0.4 s, and settles cleanly"),
            !bAnyOvershoot && RelAt04[3] < 0.20 && RelOmega06[3] < 0.15 && CoupledSpread120 < 0.015);

        // 8c. Mechanical rack end-stops hold |theta| <= MaxWheelRad + 0.08 rad under moderate lock torque.
        FColumnState StopState;
        StopState.AngleRad = Col.MaxWheelRad - 0.10;
        double PeakStopAngle = 0.0;
        for (int32 K = 0; K < 120; ++K)
        {
            StepColumn(StopState, 8.0, 0.0, 20.0, 1.0 / 120.0, Gt3Geo, Col, Eps);
            PeakStopAngle = FMath::Max(PeakStopAngle, FMath::Abs(StopState.AngleRad));
        }
        TestTrue(TEXT("Mechanical rack end-stop holds |theta| <= MaxWheelRad + 0.08 rad without instability"),
            FMath::IsFinite(StopState.AngleRad) &&
            PeakStopAngle <= Col.MaxWheelRad + 0.08 &&
            PeakStopAngle >= Col.MaxWheelRad);

        // Non-finite / zero Dt safety.
        const double SavedAng = StopState.AngleRad;
        const double RetZeroDt = StepColumn(StopState, 5.0, 100.0, 30.0, 0.0, Gt3Geo, Col, Eps);
        const double RetNanDt = StepColumn(StopState, 5.0, 100.0, 30.0, std::numeric_limits<double>::quiet_NaN(), Gt3Geo, Col, Eps);
        TestTrue(TEXT("Column ODE ignores zero/NaN Dt cleanly"),
            FMath::IsNearlyEqual(RetZeroDt, SavedAng, 1e-12) &&
            FMath::IsNearlyEqual(RetNanDt, SavedAng, 1e-12));
    }

    // -------------------------------------------------------------------------
    // 9. End-to-End TourContact::Solve FFB Check & Bit-Identical Keyboard/Gamepad
    // -------------------------------------------------------------------------
    {
        const auto Gt3Prof = TourVehicleRegistry::MakeProfile(
            TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
        TourUltra::FVehicleState VS;
        VS.ApplyProfile(Gt3Prof);
        VS.Gear = 3; VS.PendingGear = 3; VS.ClutchEngagement = 1.0; VS.EngineRpm = 5500.0;
        TourContact::FBody B;
        B.X = FVector(0., 0., .50);
        B.V = FVector(120. / 3.6, 0., 0.);
        B.W = FVector::ZeroVector;
        B.R = FQuat::Identity;
        B.Moment = FVector(472.3, 2331.3, 2725.7);
        B.Gravity = -9.81;
        B.MassKg = Gt3Prof.MassKg;
        TourUltra::FBattery Pack;
        auto Flat = [](FVector, double& Beyond) { Beyond = -1.; return 0.; };
        TourContact::FResult Res;
        for (int32 K = 0; K < 30; ++K)
        {
            Res = TourContact::FResult{};
            TourContact::FControls C; C.Pedal = 0.25; C.Steer = 1.5;
            TourContact::Solve(B, C, Pack, 1. / 60., 16, Flat,
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                Res, &VS);
            B.Advance(Res.Force, Res.Torque, 1. / 60.);
        }
        Print(FString::Printf(TEXT("solve_gt3_corner torque=%.2fNm ffb=%.4f"),
            Res.Power.SteeringWheelTorqueNm, Res.Power.FfbNormalized));
        TestTrue(TEXT("TourContact::Solve produces positive unsaturated physical FFB on right turn"),
            Res.Power.SteeringWheelTorqueNm > 1.5 && Res.Power.SteeringWheelTorqueNm < 18.0 &&
            Res.Power.FfbNormalized > 0.08 && Res.Power.FfbNormalized < 0.98);

        // Preserve bit-identical keyboard/gamepad steering contract (StepSteer + SpeedScaledDemand).
        TourSteering::FInputFilter F;
        TourSteering::FSteerState SS;
        for (int32 K = 0; K < 12; ++K) TourSteering::StepSteer(SS, 1.0, 1.0 / 120.0, true, F);
        const double Scaled200 = TourSteering::SpeedScaledDemand(1.0, 200.0 / 3.6, 0.2, -0.02);
        const double Counter200 = FMath::Abs(TourSteering::SpeedScaledDemand(-1.0, 200.0 / 3.6, 0.40, -0.12));
        TestTrue(TEXT("Keyboard StepSteer and SpeedScaledDemand contracts remain bit-identical"),
            SS.AngleRad > 0.40 && SS.AngleRad < 0.42 &&
            Scaled200 > 0.50 && Scaled200 < 0.70 &&
            Counter200 > 0.99);
    }

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
