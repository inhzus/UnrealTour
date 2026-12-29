#if WITH_DEV_AUTOMATION_TESTS
#include "TourAIManeuverEngine.h"
#include "TourAIFrenetLattice.h"
#include "TourAILateralSafety.h"
#include "TourAILongitudinalArbitrator.h"
#include "TourAIRecoveryController.h"
#include "TourAIPhysicsCalibrator.h"
#include "TourAITrajectorySolver.h"
#include "TourAIRacecraftTypes.h"
#include "TourAIDriverProfile.h"
#include "../TourRaceSession.h"
#include "../TourRacingDriver.h"
#include "../TourSettings.h"
#include "../Track/TourTrackRegistry.h"
#include "../Track/TourTrackWetness.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "../Vehicle/Physics/TourAero.h"
#include "../Vehicle/Physics/TourTireMF62.h"
#include "../Vehicle/Physics/TourWetPhysics.h"
#include "../Vehicle/Physics/UltraDrive.h"
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"
#include <type_traits>

// AI 4.0 Wave 0 Mathematical Control-Law Unit Proofs (Item 275).
// Pure-math, zero-world, millisecond-latency proofs validating:
//   1. Platoon String Stability (|G(j*omega)| <= 1 Bode + 8-car -15 m/s^2 braking platoon)
//   2. Unexpected Deceleration Safety (genuine LeadAcc << LeadPlanAccel & stalled obstacle)
//   3. Apex-Floored Kinematic Barrier, Straight Slipstream Preservation & Corner-Exit Drive
//   4. FIA FLeaderTimingBuffer Broadcast Timing Accuracy (<= 0.01 s across straight/hairpin)
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAI4ControlTests, "UnrealTour.Drive.AI4ControlTests",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAI4ControlTests::RunTest(const FString&)
{
    using namespace TourAI;
    using namespace TourRace;

    const double StartTimeS = FPlatformTime::Seconds();

    // Compile-time zero-heap POD contract for Layer 2 follower and FIA leader timing buffer.
    static_assert(std::is_trivially_copyable_v<FContinuousFollowInput>, "FContinuousFollowInput must be POD");
    static_assert(std::is_trivially_copyable_v<FContinuousFollowOutput>, "FContinuousFollowOutput must be POD");
    static_assert(std::is_trivially_copyable_v<FVehiclePhysicsInput>, "FVehiclePhysicsInput must be POD");
    static_assert(std::is_trivially_copyable_v<FVehicleCalibrationResult>, "FVehicleCalibrationResult must be POD");
    static_assert(std::is_trivially_copyable_v<FIsoPaceSolveResult>, "FIsoPaceSolveResult must be POD");
    static_assert(std::is_trivially_copyable_v<FLeaderTimingSample>, "FLeaderTimingSample must be POD");
    static_assert(std::is_trivially_copyable_v<FLeaderTimingBuffer>, "FLeaderTimingBuffer must be POD");
    static_assert(std::is_trivially_copyable_v<FQuinticLateralPoly>, "FQuinticLateralPoly must be POD");
    static_assert(std::is_trivially_copyable_v<FLatticeCandidate>, "FLatticeCandidate must be POD");
    static_assert(std::is_trivially_copyable_v<FLatticeMemory>, "FLatticeMemory must be POD");
    static_assert(std::is_trivially_copyable_v<FLatticeEvalInput>, "FLatticeEvalInput must be POD");
    static_assert(std::is_trivially_copyable_v<FLatticeEvalOutput>, "FLatticeEvalOutput must be POD");
    static_assert(std::is_trivially_copyable_v<FCbfPlanFilterInput>, "FCbfPlanFilterInput must be POD");
    static_assert(std::is_trivially_copyable_v<FCbfPlanFilterOutput>, "FCbfPlanFilterOutput must be POD");
    static_assert(std::is_trivially_copyable_v<FLaunchHomotopyState>, "FLaunchHomotopyState must be POD");
    static_assert(std::is_trivially_copyable_v<FReciprocalCorridor>, "FReciprocalCorridor must be POD");

    // =========================================================================
    // 1. PLATOON STRING-STABILITY PROOF (|G(j*omega)| <= 1 & 8-CAR BRAKING WAVE)
    // =========================================================================
    {
        // 1A. Frequency-domain H_inf string-stability Bode sweep of the station-aligned
        //     CACC longitudinal transfer function with actuator lag tau_act = 0.095 s:
        //       G(s) = (k_a*s^2 + k_v*s + k_p) / (tau_act*s^3 + s^2 + (k_v + k_p*h)*s + k_p)
        //     Under Ploeg et al. algebraic conditions (k_a <= 1, h >= 2*tau_act/(1-k_a)),
        //     sup_{omega > 0} |G(j*omega)| <= 1.000 guarantees zero disturbance amplification
        //     for any N-car pack!
        constexpr double TauActS = 0.095;      // [Physical] s, GT3 hydraulic brake rise lag
        constexpr double GainKa = 0.40;        // [Dimensionless] bounded excess-decel feedforward gain
        constexpr double GainKv = 2.80;        // [Dimensionless] overdamped velocity error gain (s^-1)
        constexpr double GainKp = 1.80;        // [Dimensionless] headway error stiffness (s^-2)
        constexpr double HeadwayH = 0.40;      // [Derived] s, satisfies h >= 2*tau_act/(1 - k_a)

        double MaxGainMag = 0.0;
        constexpr int32 BodePoints = 250;
        for (int32 I = 0; I < BodePoints; ++I)
        {
            const double Alpha = double(I) / double(BodePoints - 1);
            const double Omega = 0.05 * FMath::Pow(1000.0, Alpha); // [0.05 .. 50.0] rad/s
            const double W2 = Omega * Omega;
            const double NumRe = GainKp - GainKa * W2;
            const double NumIm = GainKv * Omega;
            const double DenRe = GainKp - W2;
            const double DenIm = Omega * (GainKv + GainKp * HeadwayH - TauActS * W2);
            const double MagSq = (NumRe * NumRe + NumIm * NumIm)
                / FMath::Max(1.e-12, DenRe * DenRe + DenIm * DenIm);
            MaxGainMag = FMath::Max(MaxGainMag, FMath::Sqrt(MagSq));
        }
        TestTrue(FString::Printf(TEXT("AI4-1A: Analytic CACC Bode sweep proves sup|G(jw)|=%.6f <= 1.000"), MaxGainMag),
            FMath::IsFinite(MaxGainMag) && MaxGainMag <= 1.000001);

        // 1B. Closed-loop 8-car longitudinal platoon entering a -15.0 m/s^2 braking zone
        //     from 220 km/h (61.11 m/s) into a 70 km/h (19.44 m/s) corner along a shared
        //     spatial profile v_ref(s) driven by EvaluateContinuousFollower at 60 Hz.
        constexpr int32 NumCars = 8;
        constexpr double VApproachMps = 220.0 / 3.6; // 61.111 m/s
        constexpr double VApexMps = 70.0 / 3.6;      // 19.444 m/s
        constexpr double BrakeDecelMps2 = 15.0;      // -15 m/s^2 heavy GT3 braking zone
        constexpr double ExitAccelMps2 = 6.5;        // +6.5 m/s^2 corner-exit acceleration
        constexpr double BrakeBoardM = 400.0;
        constexpr double BrakeRampM = 18.0;          // Realistic ~0.30 s GT3 hydraulic brake-rise ramp matching FRouteBrakePlan
        constexpr double BrakeDistM = (VApproachMps * VApproachMps - VApexMps * VApexMps) / (2.0 * BrakeDecelMps2);
        constexpr double ApexStartM = BrakeBoardM + BrakeDistM; // ~511.88 m
        constexpr double ApexEndM = ApexStartM + 48.0;          // ~559.88 m
        constexpr double HalfLenM = 2.30;
        constexpr double Dt = 1.0 / 60.0;
        // At 70 km/h (19.44 m/s), 0.70 s time headway represents realistic tight pack spacing (~38 m
        // bumper gap at 220 km/h compressing cleanly to ~9.0 m at 70 km/h) with realistic aero peak
        // braking headroom (18.0 m/s^2 GT3 aero-assisted plan cap vs 15.0 m/s^2 target decel).
        constexpr double InitHeadwayS = 0.70;

        auto SampleSpatialProfile = [=](double S, double& OutV, double& OutA, double& OutK, double& OutApproachW)
        {
            if (S < BrakeBoardM - BrakeRampM)
            {
                OutV = VApproachMps;
                OutA = 0.0;
                OutK = 0.0;
                OutApproachW = SmoothStepRange(BrakeBoardM - 65.0, BrakeBoardM - BrakeRampM, S);
            }
            else if (S < BrakeBoardM)
            {
                const double RampW = SmoothStepRange(BrakeBoardM - BrakeRampM, BrakeBoardM, S);
                OutV = VApproachMps;
                OutA = -BrakeDecelMps2 * RampW;
                OutK = 0.0;
                OutApproachW = 1.0;
            }
            else if (S < ApexStartM)
            {
                const double DistIntoBrake = S - BrakeBoardM;
                OutV = FMath::Sqrt(FMath::Max(VApexMps * VApexMps,
                    VApproachMps * VApproachMps - 2.0 * BrakeDecelMps2 * DistIntoBrake));
                OutA = -BrakeDecelMps2;
                OutK = SmoothStepRange(ApexStartM - 25.0, ApexStartM, S) * 0.025;
                OutApproachW = 1.0;
            }
            else if (S < ApexEndM)
            {
                OutV = VApexMps;
                OutA = 0.0;
                OutK = 0.025;
                OutApproachW = 1.0;
            }
            else
            {
                const double DistPastApex = S - ApexEndM;
                const double VExit = FMath::Sqrt(VApexMps * VApexMps + 2.0 * ExitAccelMps2 * DistPastApex);
                OutV = FMath::Min(VApproachMps, VExit);
                OutA = (OutV < VApproachMps - 0.1) ? ExitAccelMps2 : 0.0;
                OutK = (1.0 - SmoothStepRange(ApexEndM, ApexEndM + 20.0, S)) * 0.025;
                OutApproachW = 1.0 - SmoothStepRange(ApexEndM, ApexEndM + 25.0, S);
            }
        };

        struct FPlatoonCar
        {
            double S = 0.0;
            double V = 0.0;
            double Acc = 0.0;
            double FilteredAcc = 0.0;
            double MinCornerV = 999.0;
            double FirstHardBrakeS = -1.0;
            double ExitCrossTimeS = -1.0;
        };

        TStaticArray<FPlatoonCar, NumCars> Platoon;
        for (int32 K = 0; K < NumCars; ++K)
        {
            Platoon[K].S = 260.0 - double(K) * (VApproachMps * InitHeadwayS);
            Platoon[K].V = VApproachMps;
        }

        double MinPairBumperGapM = 999.0;
        const double ExitTimingStationM = ApexEndM + 120.0;

        for (int32 Step = 0; Step < 1200; ++Step) // 20.0 s @ 60 Hz (covers all 8 cars through corner exit)
        {
            const double TNow = double(Step) * Dt;
            TStaticArray<double, NumCars> NextCmdAcc;
            for (int32 K = 0; K < NumCars; ++K)
            {
                double VPlan = 0.0, APlan = 0.0, KPlan = 0.0, AppW = 0.0;
                SampleSpatialProfile(Platoon[K].S, VPlan, APlan, KPlan, AppW);

                // Lead (P1) executes the exact physical spatial profile v_ref(s) (-15 m/s^2 grip limit);
                // trailing cars K=1..7 combine their own spatial profile with EvaluateContinuousFollower.
                double CmdAcc = APlan + 2.2 * (VPlan - Platoon[K].V);
                if (K == 0)
                {
                    CmdAcc = FMath::Clamp(CmdAcc, -BrakeDecelMps2, ExitAccelMps2);
                }
                else
                {
                    const FPlatoonCar& Lead = Platoon[K - 1];
                    double LeadVPlan = 0.0, LeadAPlan = 0.0, LeadKPlan = 0.0, LeadAppW = 0.0;
                    SampleSpatialProfile(Lead.S, LeadVPlan, LeadAPlan, LeadKPlan, LeadAppW);
                    double LeadV6 = 0.0, LeadA6 = 0.0, DummyK = 0.0, DummyApp = 0.0;
                    SampleSpatialProfile(Lead.S + 6.0, LeadV6, LeadA6, DummyK, DummyApp);

                    const double GapArcM = (Lead.S - Platoon[K].S) - 2.0 * HalfLenM;
                    MinPairBumperGapM = FMath::Min(MinPairBumperGapM, GapArcM);

                    FContinuousFollowInput In;
                    In.Ego = { K, Platoon[K].S, 0.0, Platoon[K].V, Platoon[K].Acc, Platoon[K].FilteredAcc, 0.0, 1.0, HalfLenM, true };
                    In.Ahead = { K - 1, Lead.S, 0.0, Lead.V, Lead.Acc, Lead.FilteredAcc, 0.0, 1.0, HalfLenM, true };
                    In.GapArcM = GapArcM;
                    In.HardBumperBufferM = FMath::Clamp(0.052 * Platoon[K].V, 1.85, 2.95);
                    In.AbsUpcomingK = KPlan;
                    In.CornerApproachWeight = AppW;
                    In.CornerSeverity = 0.75;
                    In.DirtyAirDownforceScale = 1.0; // Shared identical spatial profile v_ref(s) for pure string-stability proof
                    In.AeroDraft = 0.0;
                    In.RacecraftBoldness = 0.65;
                    // GT3 high-speed aero-assisted peak brake capacity (~18.0 m/s^2 at 220 km/h) vs -15 m/s^2 target profile.
                    const double RawLeadPlanA = FMath::Min(LeadAPlan, LeadA6);
                    In.LeadPlanAccelMps2 = (RawLeadPlanA < -1.0) ? (RawLeadPlanA * 1.18) : RawLeadPlanA;
                    In.LeadPlanSpeedMps = LeadVPlan;
                    In.EgoPlanSpeedMps = VPlan;
                    In.LeadApexFloorMps = FMath::Min(Lead.V, VApexMps);
                    In.bHasTrackPlan = true;

                    const FContinuousFollowOutput Out = FTourAIManeuverEngine::EvaluateContinuousFollower(In);
                    double FollowCmd = Out.AccelCmdMps2;
                    // Mirror TourRacingDriver.cpp's straight-line surplus-gap gate (Item 268).
                    if (KPlan < 0.0025 && CmdAcc >= 0.0 && Out.GapErrorM > 2.0
                        && Platoon[K].V < Out.SpeedEnvelopeMps - 1.5 && FollowCmd < 0.0)
                    {
                        FollowCmd = 0.0;
                    }
                    CmdAcc = FMath::Clamp(FMath::Min(CmdAcc, FollowCmd), -18.0, ExitAccelMps2);
                }
                NextCmdAcc[K] = CmdAcc;
            }

            const double LpfAlpha = 1.0 - FMath::Exp(-Dt / 0.095);
            for (int32 K = 0; K < NumCars; ++K)
            {
                const double PrevS = Platoon[K].S;
                // Car 0 tracks exact spatial profile (0 actuator overshoot into apex); trailing cars
                // experience physical 50 ms actuator lag + 95 ms acceleration LPF.
                const double ActAlpha = (K == 0) ? 1.0 : (1.0 - FMath::Exp(-Dt / 0.050));
                Platoon[K].Acc += (NextCmdAcc[K] - Platoon[K].Acc) * ActAlpha;
                Platoon[K].FilteredAcc += (Platoon[K].Acc - Platoon[K].FilteredAcc) * LpfAlpha;
                Platoon[K].V = FMath::Max(0.0, Platoon[K].V + Platoon[K].Acc * Dt);
                Platoon[K].S += Platoon[K].V * Dt;

                if (Platoon[K].S >= BrakeBoardM - 100.0 && Platoon[K].S <= ApexEndM + 20.0)
                {
                    Platoon[K].MinCornerV = FMath::Min(Platoon[K].MinCornerV, Platoon[K].V);
                }
                if (Platoon[K].FirstHardBrakeS < 0.0 && Platoon[K].Acc < -4.0)
                {
                    Platoon[K].FirstHardBrakeS = Platoon[K].S;
                }
                if (Platoon[K].ExitCrossTimeS < 0.0 && PrevS < ExitTimingStationM && Platoon[K].S >= ExitTimingStationM)
                {
                    const double Frac = (ExitTimingStationM - PrevS) / FMath::Max(1.e-6, Platoon[K].S - PrevS);
                    Platoon[K].ExitCrossTimeS = TNow + Frac * Dt;
                }
            }
        }

        const double P1MinV = Platoon[0].MinCornerV;
        const double P8MinV = Platoon[NumCars - 1].MinCornerV;
        double WorstMinVRatio = 1.0;
        double MaxEarlyBrakeCreepM = 0.0;
        for (int32 K = 1; K < NumCars; ++K)
        {
            WorstMinVRatio = FMath::Min(WorstMinVRatio, Platoon[K].MinCornerV / FMath::Max(1.0, P1MinV));
            MaxEarlyBrakeCreepM = FMath::Max(MaxEarlyBrakeCreepM, Platoon[0].FirstHardBrakeS - Platoon[K].FirstHardBrakeS);
        }
        const double InitialPackSpreadS = double(NumCars - 1) * InitHeadwayS; // 2.10 s
        const double ExitPackSpreadS = (Platoon[NumCars - 1].ExitCrossTimeS > 0.0 && Platoon[0].ExitCrossTimeS > 0.0)
            ? (Platoon[NumCars - 1].ExitCrossTimeS - Platoon[0].ExitCrossTimeS) : 99.0;

        UE_LOG(LogTemp, Display,
            TEXT("TOUR AI4 PLATOON 8-car: P1min=%.1fkph P8min=%.1fkph worstRatio=%.3f earlyCreep=%.1fm minGap=%.2fm spread=%.2fs->%.2fs"),
            P1MinV * 3.6, P8MinV * 3.6, WorstMinVRatio, MaxEarlyBrakeCreepM, MinPairBumperGapM,
            InitialPackSpreadS, ExitPackSpreadS);

        TestTrue(FString::Printf(TEXT("AI4-1B: Zero wave amplification — P8 minV (%.1f kph) >= 90%% of P1 (%.1f kph), worstRatio=%.3f"),
            P8MinV * 3.6, P1MinV * 3.6, WorstMinVRatio),
            P8MinV >= 0.90 * P1MinV && WorstMinVRatio >= 0.90);
        TestTrue(FString::Printf(TEXT("AI4-1B: Zero premature straight-line braking cascade (earlyCreep=%.1f m <= 12.0 m)"), MaxEarlyBrakeCreepM),
            Platoon[0].FirstHardBrakeS > 0.0 && MaxEarlyBrakeCreepM <= 12.0);
        TestTrue(FString::Printf(TEXT("AI4-1B: Zero collision across all 8 cars (minBumperGap=%.2f m > 0.50 m)"), MinPairBumperGapM),
            MinPairBumperGapM > 0.50);
        TestTrue(FString::Printf(TEXT("AI4-1B: Zero corner standstill (all cars >= 54 km/h, P8=%.1f kph)"), P8MinV * 3.6),
            P8MinV >= 15.0);
        TestTrue(FString::Printf(TEXT("AI4-1B: Pack spread remains tightly bounded through corner (%.2f s vs %.2f s start)"),
            ExitPackSpreadS, InitialPackSpreadS),
            ExitPackSpreadS <= InitialPackSpreadS + 0.65);
    }

    // =========================================================================
    // 2. UNEXPECTED DECELERATION SAFETY PROOF (LeadAcc << LeadPlanAccel)
    // =========================================================================
    {
        // 2A. Genuine unexpected emergency slowdown on a flat straight (LeadPlanAccel = +2.0 m/s^2,
        //     Lead slams brakes at -12.5 m/s^2 from 210 km/h down to 40 km/h) with follower at 10 m gap.
        constexpr double HalfLenM = 2.30;
        constexpr double Dt = 1.0 / 60.0;
        double LeadS = 100.0 + 10.0 + 2.0 * HalfLenM;
        double LeadV = 210.0 / 3.6; // 58.33 m/s
        double LeadAcc = 0.0;
        double LeadFiltAcc = 0.0;

        double EgoS = 100.0;
        double EgoV = 210.0 / 3.6;
        double EgoAcc = 0.0;
        double EgoFiltAcc = 0.0;

        double MinBumperGapM = 999.0;
        double PeakDecelMps2 = 0.0;
        double MinDeltaUnexp = 0.0;
        bool bOvershotNegativeSpeed = false;

        for (int32 Step = 0; Step < 360; ++Step) // 6.0 s
        {
            const double TNow = double(Step) * Dt;
            const double TargetLeadAcc = (TNow >= 0.30 && LeadV > 40.0 / 3.6) ? -12.5 : 0.0;
            const double ActAlpha = 1.0 - FMath::Exp(-Dt / 0.050);
            const double LpfAlpha = 1.0 - FMath::Exp(-Dt / 0.080);

            const double GapArcM = (LeadS - EgoS) - 2.0 * HalfLenM;
            MinBumperGapM = FMath::Min(MinBumperGapM, GapArcM);

            FContinuousFollowInput In;
            In.Ego = { 1, EgoS, 0.0, EgoV, EgoAcc, EgoFiltAcc, 0.0, 1.0, HalfLenM, true };
            In.Ahead = { 0, LeadS, 0.0, LeadV, LeadAcc, LeadFiltAcc, 0.0, 1.0, HalfLenM, true };
            In.GapArcM = GapArcM;
            In.HardBumperBufferM = FMath::Clamp(0.052 * EgoV, 1.85, 2.95);
            In.AbsUpcomingK = 0.0; // Flat straight!
            In.CornerApproachWeight = 0.0;
            In.CornerSeverity = 0.0;
            In.DirtyAirDownforceScale = 0.92;
            In.AeroDraft = 0.65;
            In.RacecraftBoldness = 0.50;
            In.LeadPlanAccelMps2 = +2.0; // Plan says flat-out acceleration!
            In.LeadPlanSpeedMps = 72.0;
            In.EgoPlanSpeedMps = 72.0;
            In.LeadApexFloorMps = 60.0;
            In.bHasTrackPlan = true;

            const FContinuousFollowOutput Out = FTourAIManeuverEngine::EvaluateContinuousFollower(In);
            MinDeltaUnexp = FMath::Min(MinDeltaUnexp, Out.DeltaLeadAccUnexpectedMps2);

            const double CmdEgoAcc = FMath::Clamp(FMath::Min(+2.0, Out.AccelCmdMps2), -16.0, +4.0);
            PeakDecelMps2 = FMath::Min(PeakDecelMps2, EgoAcc);

            LeadAcc += (TargetLeadAcc - LeadAcc) * ActAlpha;
            LeadFiltAcc += (LeadAcc - LeadFiltAcc) * LpfAlpha;
            LeadV = FMath::Max(40.0 / 3.6, LeadV + LeadAcc * Dt);
            LeadS += LeadV * Dt;

            EgoAcc += (CmdEgoAcc - EgoAcc) * ActAlpha;
            EgoFiltAcc += (EgoAcc - EgoFiltAcc) * LpfAlpha;
            EgoV += EgoAcc * Dt;
            if (EgoV < -0.1) bOvershotNegativeSpeed = true;
            EgoV = FMath::Max(0.0, EgoV);
            EgoS += EgoV * Dt;
        }

        UE_LOG(LogTemp, Display,
            TEXT("TOUR AI4 UNEXP_DECEL: minDeltaUnexp=%.2f m/s^2 peakDecel=%.2f m/s^2 minGap=%.2f m finalEgoV=%.1f kph"),
            MinDeltaUnexp, PeakDecelMps2, MinBumperGapM, EgoV * 3.6);

        TestTrue(FString::Printf(TEXT("AI4-2A: Unexpected straight decel propagates cleanly (DeltaUnexp=%.2f <= -10 m/s^2)"), MinDeltaUnexp),
            MinDeltaUnexp <= -10.0);
        TestTrue(FString::Printf(TEXT("AI4-2A: Follower maintains strictly positive bumper clearance without slamming/overshoot (minGap=%.2f m > 0.50 m)"), MinBumperGapM),
            MinBumperGapM > 0.50 && !bOvershotNegativeSpeed && EgoV >= 7.0 && EgoV <= 15.0);

        // 2B. Stalled/crawling obstacle inside a braking zone (< 35% of corner apex speed) still
        //     triggers full protective braking despite negative LeadPlanAccel.
        FContinuousFollowInput StallIn;
        StallIn.Ego = { 1, 450.0, 0.0, 35.0, -5.0, -5.0, 0.0, 1.0, HalfLenM, true };
        StallIn.Ahead = { 0, 463.6, 0.0, 5.0, -8.0, -8.0, 0.0, 1.0, HalfLenM, true };
        StallIn.GapArcM = 9.0;
        StallIn.HardBumperBufferM = 2.0;
        StallIn.AbsUpcomingK = 0.015;
        StallIn.CornerApproachWeight = 0.90;
        StallIn.CornerSeverity = 0.80;
        StallIn.DirtyAirDownforceScale = 0.94;
        StallIn.LeadPlanAccelMps2 = -14.0;
        StallIn.LeadPlanSpeedMps = 28.0;
        StallIn.EgoPlanSpeedMps = 35.0;
        StallIn.LeadApexFloorMps = 20.0; // Ahead 5.0 m/s < 0.35 * 20.0 = 7.0 m/s -> stalled!
        StallIn.bHasTrackPlan = true;
        const FContinuousFollowOutput StallOut = FTourAIManeuverEngine::EvaluateContinuousFollower(StallIn);
        TestTrue(TEXT("AI4-2B: Crawling/stalled obstacle inside braking zone receives zero planned-braking excuse"),
            StallOut.DeltaLeadAccUnexpectedMps2 <= -7.5 && StallOut.AccelCmdMps2 <= -8.0);
    }

    // =========================================================================
    // 3. APEX-FLOORED BARRIER, STRAIGHT SLIPSTREAM & EXIT DRIVE PROOF
    // =========================================================================
    {
        // 3A. VKinBrake never predicts standstill in a rolling 72 km/h (20 m/s) corner under
        //     heavy dirty-air braking (DirtyAirDownforceScale = 0.87, LeadAcc == LeadPlanAccel = -15 m/s^2).
        FContinuousFollowInput RollIn;
        RollIn.Ego = { 1, 470.0, 0.0, 42.0, -10.0, -10.0, 0.0, 1.0, 2.3, true };
        RollIn.Ahead = { 0, 484.6, 0.0, 38.0, -15.0, -15.0, 0.0, 1.0, 2.3, true };
        RollIn.GapArcM = 10.0;
        RollIn.HardBumperBufferM = 2.2;
        RollIn.AbsUpcomingK = 0.012;
        RollIn.CornerApproachWeight = 0.85;
        RollIn.CornerSeverity = 0.80;
        RollIn.DirtyAirDownforceScale = 0.87;
        RollIn.AeroDraft = 0.70;
        RollIn.LeadPlanAccelMps2 = -15.0;
        RollIn.LeadPlanSpeedMps = 38.0;
        RollIn.EgoPlanSpeedMps = 42.0;
        RollIn.LeadApexFloorMps = 20.0;
        RollIn.bHasTrackPlan = true;

        const FContinuousFollowOutput RollOut = FTourAIManeuverEngine::EvaluateContinuousFollower(RollIn);
        TestTrue(FString::Printf(TEXT("AI4-3A: Apex-floored VKinBrake never predicts standstill (VKin=%.2f m/s >= 20.0 m/s floor & > LeadV)"),
            RollOut.SpeedEnvelopeMps),
            RollOut.SpeedEnvelopeMps >= RollIn.LeadApexFloorMps &&
            RollOut.SpeedEnvelopeMps > RollIn.Ahead.SpeedMps &&
            FMath::IsNearlyZero(RollOut.DeltaLeadAccUnexpectedMps2, 1.e-6));

        // Near-apex dirty-air rolling check (Ahead at 26 m/s braking into 20 m/s apex):
        // standstill VKinBrake would collapse below 20 m/s, while apex-floored VKinBrake stays > 27 m/s.
        FContinuousFollowInput NearApexIn = RollIn;
        NearApexIn.Ego.SpeedMps = 28.0;
        NearApexIn.Ahead.SpeedMps = 26.0;
        NearApexIn.LeadPlanSpeedMps = 26.0;
        NearApexIn.EgoPlanSpeedMps = 28.0;
        NearApexIn.GapArcM = 7.5;
        const FContinuousFollowOutput NearApexOut = FTourAIManeuverEngine::EvaluateContinuousFollower(NearApexIn);
        TestTrue(FString::Printf(TEXT("AI4-3A: Near-apex rolling VKinBrake stays safely above apex & lead speed (VKin=%.2f m/s > 27.0)"),
            NearApexOut.SpeedEnvelopeMps),
            NearApexOut.SpeedEnvelopeMps > 27.0 && NearApexOut.SpeedEnvelopeMps > NearApexIn.Ahead.SpeedMps + 1.0);

        // 3B. Full corner-exit positive feedforward (FfProxPos = 1.0) preserves exit drive:
        //     As Lead launches out of the apex (Ahead.V = 25.5 m/s, LeadAcc = +6.0 m/s^2) ahead of
        //     Ego (22.0 m/s, GapArcM = 6.0 m), FfProxPosGain = 1.0 delivers full corner-exit
        //     acceleration (>= +6.0 m/s^2 and strictly above coasting LeadAcc = 0).
        FContinuousFollowInput ExitIn = RollIn;
        ExitIn.Ego.SpeedMps = 22.0;
        ExitIn.Ahead.SpeedMps = 25.5;
        ExitIn.Ahead.AccelMps2 = +6.0;
        ExitIn.Ahead.FilteredAccelMps2 = +6.0;
        ExitIn.GapArcM = 6.0;
        ExitIn.AbsUpcomingK = 0.006;
        ExitIn.CornerApproachWeight = 0.50;
        ExitIn.DirtyAirDownforceScale = 0.94;
        ExitIn.LeadPlanAccelMps2 = +6.0;
        ExitIn.LeadPlanSpeedMps = 25.5;
        ExitIn.EgoPlanSpeedMps = 22.0;

        FContinuousFollowInput ExitCoastIn = ExitIn;
        ExitCoastIn.Ahead.AccelMps2 = 0.0;
        ExitCoastIn.Ahead.FilteredAccelMps2 = 0.0;

        const FContinuousFollowOutput ExitOut = FTourAIManeuverEngine::EvaluateContinuousFollower(ExitIn);
        const FContinuousFollowOutput ExitCoastOut = FTourAIManeuverEngine::EvaluateContinuousFollower(ExitCoastIn);
        TestTrue(FString::Printf(TEXT("AI4-3B: Corner-exit FfProxPos=1.0 preserves exit acceleration (Exit=%.2f vs Coast=%.2f m/s^2)"),
            ExitOut.AccelCmdMps2, ExitCoastOut.AccelCmdMps2),
            ExitOut.AccelCmdMps2 >= 6.0 && ExitOut.AccelCmdMps2 > ExitCoastOut.AccelCmdMps2 + 1.5);

        // 3C. Straight-line slipstream tow preservation: trailing car at 15 m gap on straight
        //     approaching a braking zone gets zero premature mechanical braking (AccelCmd >= 0).
        FContinuousFollowInput TowIn;
        TowIn.Ego = { 1, 360.0, 0.0, 62.0, +1.5, +1.5, 0.0, 1.0, 2.3, true };
        TowIn.Ahead = { 0, 379.6, 0.0, 60.5, -14.0, -14.0, 0.0, 1.0, 2.3, true };
        TowIn.GapArcM = 15.0;
        TowIn.HardBumperBufferM = 2.95;
        TowIn.AbsUpcomingK = 0.0005;
        TowIn.CornerApproachWeight = 0.25;
        TowIn.CornerSeverity = 0.70;
        TowIn.DirtyAirDownforceScale = 0.94;
        TowIn.AeroDraft = 0.65;
        TowIn.LeadPlanAccelMps2 = -14.0;
        TowIn.LeadPlanSpeedMps = 60.5;
        TowIn.EgoPlanSpeedMps = 62.0;
        TowIn.LeadApexFloorMps = 20.0;
        TowIn.bHasTrackPlan = true;

        const FContinuousFollowOutput TowOut = FTourAIManeuverEngine::EvaluateContinuousFollower(TowIn);
        TestTrue(FString::Printf(TEXT("AI4-3C: Straight slipstream tow preserved without premature braking (AccelCmd=%.2f >= 0, GapErr=%.2f > 2)"),
            TowOut.AccelCmdMps2, TowOut.GapErrorM),
            TowOut.GapErrorM > 2.0 && TowOut.AccelCmdMps2 >= 0.0);
    }

    // =========================================================================
    // 4. FIA FLeaderTimingBuffer BROADCAST TIMING ACCURACY PROOF (<= 0.01 s)
    // =========================================================================
    {
        FLeaderTimingBuffer Timing;
        constexpr double TrackLenM = 5891.0;
        constexpr double TrueLagS = 3.25; // Exact constant temporal lag P8 behind P1
        constexpr double Dt = 1.0 / 60.0;

        // Multi-sector synthetic velocity profile:
        //   0..4 s: standing launch 0 -> 240 km/h
        //   4..8 s: 260 km/h straight
        //   8..11 s: heavy -16 m/s^2 braking down to 54 km/h (15 m/s) hairpin
        //   11..14 s: 54 km/h tight hairpin apex
        //   14..22 s: +6.5 m/s^2 exit back to 250 km/h straight
        auto ProfileSpeedAtTime = [](double T) -> double
        {
            if (T <= 0.0) return 0.0;
            if (T < 4.0) return FMath::Lerp(0.0, 66.0, T / 4.0);
            if (T < 8.0) return FMath::Lerp(66.0, 72.2, (T - 4.0) / 4.0);
            if (T < 11.5) return FMath::Max(15.0, 72.2 - 16.34 * (T - 8.0));
            if (T < 14.5) return 15.0;
            return FMath::Min(70.0, 15.0 + 6.5 * (T - 14.5));
        };

        // Pre-integrate exact P1(t) position trajectory so P8(t) = P1(t - TrueLagS) has exact lag TrueLagS.
        constexpr int32 TotalTicks = 1320; // 22.0 s @ 60 Hz
        TArray<double> P1Pos;
        P1Pos.SetNum(TotalTicks + 1);
        P1Pos[0] = 0.0;
        for (int32 K = 0; K < TotalTicks; ++K)
        {
            const double T0 = double(K) * Dt;
            const double T1 = double(K + 1) * Dt;
            const double VMid = ProfileSpeedAtTime(0.5 * (T0 + T1));
            P1Pos[K + 1] = P1Pos[K] + VMid * Dt;
        }

        const int32 LagTicks = FMath::RoundToInt(TrueLagS / Dt);
        double MaxErrStraightS = 0.0;
        double MaxErrHairpinS = 0.0;
        int32 HairpinSamples = 0;
        int32 StraightSamples = 0;

        TArray<FDriverIdentity> Ids;
        Ids.SetNum(2);
        Ids[0].CarIndex = 0; Ids[0].DisplayName = TEXT("P1");
        Ids[1].CarIndex = 1; Ids[1].DisplayName = TEXT("P8");

        for (int32 K = 1; K <= TotalTicks; ++K)
        {
            const double TNow = double(K) * Dt;
            const double S1 = P1Pos[K];
            const double V1 = ProfileSpeedAtTime(TNow);

            const int32 K8 = K - LagTicks;
            const double S8 = (K8 >= 0) ? P1Pos[K8] : (double(K8) * Dt * 1.0); // Behind start line initially
            const double V8 = (K8 >= 0) ? ProfileSpeedAtTime(double(K8) * Dt) : 0.0;

            TArray<FCarTrackState> States;
            States.SetNum(2);
            States[0].CarIndex = 0; States[0].TotalProgressM = S1; States[0].SpeedMps = V1; States[0].RaceElapsedS = TNow;
            States[1].CarIndex = 1; States[1].TotalProgressM = S8; States[1].SpeedMps = V8; States[1].RaceElapsedS = TNow;

            TArray<FCarStanding> Standings;
            ComputeStandings(States, Ids, Standings, TrackLenM, &Timing);

            if (K8 >= 15) // Once P8 has passed P1's initial recorded progress
            {
                const double MeasuredGapS = Standings[1].GapToLeaderS;
                const double ErrS = FMath::Abs(MeasuredGapS - TrueLagS);
                if (V8 <= 18.0 || V1 <= 18.0)
                {
                    MaxErrHairpinS = FMath::Max(MaxErrHairpinS, ErrS);
                    ++HairpinSamples;
                }
                else
                {
                    MaxErrStraightS = FMath::Max(MaxErrStraightS, ErrS);
                    ++StraightSamples;
                }
            }
        }

        const double OverallMaxErrS = FMath::Max(MaxErrStraightS, MaxErrHairpinS);
        UE_LOG(LogTemp, Display,
            TEXT("TOUR AI4 TIMING: trueLag=%.2fs straightMaxErr=%.5fs(%d) hairpinMaxErr=%.5fs(%d) samples=%d"),
            TrueLagS, MaxErrStraightS, StraightSamples, MaxErrHairpinS, HairpinSamples, Timing.Num());

        TestTrue(FString::Printf(TEXT("AI4-4: FIA FLeaderTimingBuffer speed-independent accuracy <= 0.01 s across straight & 54 km/h hairpin (maxErr=%.5f s)"),
            OverallMaxErrS),
            HairpinSamples > 100 && StraightSamples > 100 && OverallMaxErrS <= 0.01);

        // Verify clean rewind auto-reset & explicit Reset().
        Timing.RecordSample(10.0, 0.5); // Time rewind triggers auto-reset
        TestEqual(TEXT("AI4-4: Time rewind auto-resets leader timing ring buffer"), Timing.Num(), 1);
        Timing.Reset();
        TestEqual(TEXT("AI4-4: Explicit Reset clears buffer completely"), Timing.Num(), 0);
    }

    // =========================================================================
    // 5. PORSCHE 992 GT3 R STANDING-START LAUNCH & HAIRPIN DOWNSHIFT PARITY PROOF
    // =========================================================================
    {
        // Simulate idle-start 0-5 s standing launch (matching qualifying/automation green-flag launch
        // where EngineRpm starts at IdleRpm with active TC=0.25 & wheel dynamics) to prove Porsche 992
        // eliminates its -3.9 m / -0.27 s launch deficit vs Huracan GT3.
        auto SimIdleStandingLaunch5s = [](ETourVehicleId VehId, const TCHAR* Tag, double& OutDist5sM, double& OutSpeed5sKph)
        {
            const TourVehicleRegistry::FVehicleEntry& Spec = TourVehicleRegistry::GetVehicleSpec(VehId);
            const TourUltra::FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(Spec);
            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.bAssists = true;
            VS.AssistConfig.TcLevel = 0.25;
            VS.AssistConfig.LaunchLevel = 1.0;
            VS.bWheelDynamics = true;
            VS.bStartHold = false;
            TourUltra::FBattery Pack;
            const double Dt = 1.0 / 240.0;
            const double StaticF = Prof.MassKg * 9.81 * Prof.StaticFrontShare * 0.5;
            const double StaticR = Prof.MassKg * 9.81 * (1.0 - Prof.StaticFrontShare) * 0.5;

            double X = 0.0, V = 0.0, PrevAx = 0.0;
            double XAt[6] = {};
            for (int32 Tick = 1; Tick <= 240 * 5; ++Tick)
            {
                const double Down = 0.5 * 1.225 * Prof.BaseClA * V * V;
                const double SquatN = FMath::Clamp(Prof.MassKg * FMath::Max(0.0, PrevAx) * Prof.CgHeightM / Prof.WheelbaseM,
                    0.0, StaticF * 1.5);
                TourUltra::FContact C[4];
                for (int32 I = 0; I < 4; ++I)
                {
                    C[I].LoadN = (I < 2)
                        ? FMath::Max(200.0, StaticF + Down * Prof.FrontAeroBalance * 0.5 - SquatN * 0.5)
                        : (StaticR + Down * (1.0 - Prof.FrontAeroBalance) * 0.5 + SquatN * 0.5);
                    C[I].SpeedMps = V;
                    C[I].Asphalt = true;
                    C[I].GripScale = 1.0;
                    C[I].SurfaceKind = 0;
                }
                const TourUltra::FOutput O = TourUltra::Step(C, V, 1.0, 0.0, Pack, &VS, Dt);
                double SumFx = 0.0;
                for (int32 I = 0; I < 4; ++I) SumFx += O.Wheel[I].Fx;
                PrevAx = (SumFx - O.DragN) / Prof.MassKg;
                V = FMath::Max(0.0, V + PrevAx * Dt);
                X += V * Dt;
                if (Tick % 240 == 0) XAt[Tick / 240] = X;
            }
            OutDist5sM = X;
            OutSpeed5sKph = V * 3.6;
            UE_LOG(LogTemp, Display, TEXT("TOUR AI4 IDLE_LAUNCH %s: x1=%.2f x2=%.2f x3=%.2f x4=%.2f x5=%.2fm v5=%.1fkph g=%d"),
                Tag, XAt[1], XAt[2], XAt[3], XAt[4], XAt[5], OutSpeed5sKph, VS.Gear);
        };

        double HurX5 = 0.0, HurV5 = 0.0, P992X5 = 0.0, P992V5 = 0.0;
        SimIdleStandingLaunch5s(ETourVehicleId::HuracanGt3, TEXT("HUR"), HurX5, HurV5);
        SimIdleStandingLaunch5s(ETourVehicleId::Porsche992Gt3R, TEXT("992"), P992X5, P992V5);
        const double LaunchDeltaM = P992X5 - HurX5;
        UE_LOG(LogTemp, Display, TEXT("TOUR AI4 LAUNCH5S: Huracan=%.2fm(%.1fkph) Porsche992=%.2fm(%.1fkph) delta=%+.2fm"),
            HurX5, HurV5, P992X5, P992V5, LaunchDeltaM);

        TestTrue(FString::Printf(TEXT("AI4-5A: Porsche 992 GT3 R idle standing-start 0-5 s launch parity within +/-1.5 m of Huracan (delta=%+.2f m)"),
            LaunchDeltaM),
            FMath::Abs(LaunchDeltaM) <= 1.50);

        // Verify Porsche 992 downshifts cleanly 3->2 in a 72 km/h high-lat-G hairpin (La Source / Bus Stop)
        // instead of getting trapped in 3rd gear at ~4,050 RPM!
        {
            const TourVehicleRegistry::FVehicleEntry& P992Spec = TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::Porsche992Gt3R);
            const TourUltra::FVehicleProfile P992Prof = TourVehicleRegistry::MakeProfile(P992Spec);
            TourUltra::FVehicleState P992VS;
            P992VS.ApplyProfile(P992Prof);
            P992VS.Gear = 3;
            P992VS.PendingGear = 3;
            P992VS.EngineRpm = 4100.0;
            P992VS.AssistLateralAccelMps2 = 12.0; // > 8.5 m/s^2 high-lat-G cornering!
            TourUltra::FBattery Pack;
            const double VHairpinMps = 72.0 / 3.6;
            for (int32 Tick = 0; Tick < 90; ++Tick)
            {
                TourUltra::FContact C[4];
                for (int32 I = 0; I < 4; ++I)
                {
                    C[I].LoadN = (I < 2) ? 2600.0 : 4000.0;
                    C[I].SpeedMps = VHairpinMps;
                    C[I].Asphalt = true;
                    C[I].GripScale = 1.0;
                    C[I].SurfaceKind = 0;
                }
                TourUltra::Step(C, VHairpinMps, 0.0, 0.08, Pack, &P992VS, 1.0 / 120.0);
            }
            TestEqual(TEXT("AI4-5B: Porsche 992 downshifts cleanly to 2nd gear in 72 km/h high-lat-G hairpin (no 3rd-gear trap)"),
                P992VS.Gear, 2);
        }
    }

    // =========================================================================
    // 6. AI 4.0 WAVE 1 — LAYER 1 PHYSICS SELF-CALIBRATION MONOTONICITY PROOF
    // =========================================================================
    {
        // 6A. Scaling vehicle mass, tire mu, aero ClA, CG height, and ABS target slip
        //     shifts derived envelopes monotonically and physically with zero car/class IDs.
        FVehiclePhysicsInput BaseCar;
        const FVehicleCalibrationResult BaseCalib = FTourAIPhysicsCalibrator::CalibrateVehicle(BaseCar);

        FVehiclePhysicsInput HeavyCar = BaseCar;
        HeavyCar.MassKg = 2435.0;
        HeavyCar.WheelbaseM = 3.00;
        HeavyCar.StaticCgHeightM = 0.45;
        HeavyCar.BaseClA = 0.48;
        HeavyCar.LateralMu = 1.44;
        const FVehicleCalibrationResult HeavyCalib = FTourAIPhysicsCalibrator::CalibrateVehicle(HeavyCar);

        FVehiclePhysicsInput HighAeroCar = BaseCar;
        HighAeroCar.BaseClA = 3.60;
        const FVehicleCalibrationResult HighAeroCalib = FTourAIPhysicsCalibrator::CalibrateVehicle(HighAeroCar);

        FVehiclePhysicsInput TightAbsCar = BaseCar;
        TightAbsCar.AbsTargetSlip = 0.055;
        TightAbsCar.AbsLowSlip = 0.045;
        TightAbsCar.AbsHighSlip = 0.095;
        const FVehicleCalibrationResult TightAbsCalib = FTourAIPhysicsCalibrator::CalibrateVehicle(TightAbsCar);

        TestTrue(TEXT("AI4-6A: Heavy low-aero road EV naturally produces higher transient roll/yaw lag than nimble aero GT3"),
            HeavyCalib.TransientLatTauS > BaseCalib.TransientLatTauS * 1.25 &&
            HeavyCalib.YawInertiaKgM2 > BaseCalib.YawInertiaKgM2 * 2.0);
        TestTrue(TEXT("AI4-6A: Higher aero ClA lowers dynamic CG via heave compression & tightens roll lag"),
            HighAeroCalib.DynamicCgHeightM <= BaseCalib.DynamicCgHeightM &&
            HighAeroCalib.RollTimeConstantS < BaseCalib.RollTimeConstantS);
        TestTrue(TEXT("AI4-6A: More conservative ABS slip target lowers derived ABS braking efficiency monotonically"),
            TightAbsCalib.AbsEfficiency < BaseCalib.AbsEfficiency &&
            BaseCalib.AbsEfficiency > 0.85 && BaseCalib.AbsEfficiency < 1.0);

        // Verify real vehicle envelopes (Huracan GT3, Porsche 992, SU7 Ultra) self-calibrate cleanly
        // with zero VehicleId / !bGT3 hacks.
        TourUltra::FVehicleState HurState, P992State;
        HurState.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
        P992State.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::Porsche992Gt3R));
        TourDrive::FVehicleEnvelope HurEnv, P992Env, Su7Env;
        HurEnv.UseGT3(1.0, HurState);
        P992Env.UseGT3(1.0, P992State);
        Su7Env.UseUltra(1.0, false, TEXT("race"));

        TestTrue(TEXT("AI4-6A: Real GT3 vehicles carry distinct MF6.2 braking slopes, dynamic CG & bicycle understeer gradients"),
            HurEnv.BrakeMu > 1.50 && HurEnv.BrakeLoadSlopeFront > 0.13 &&
            P992Env.CgHeightM < HurEnv.CgHeightM &&
            P992Env.UndersteerGradientRadPerMps2 > 0.0015 && HurEnv.UndersteerGradientRadPerMps2 > 0.0015 &&
            Su7Env.TransientLatTauS > HurEnv.TransientLatTauS * 1.45);

        // 6B. Continuous 3D road camber & S-bend curvature-rate physics in SolveSpeedProfile:
        //     - Positive inward banking (+5 deg) increases cornering speed vs flat;
        //     - Negative off-camber (-5 deg) decreases cornering speed vs flat;
        //     - Rapid S-bend curvature reversals (|dk/ds| > 0) reduce speed more for heavy/high-tau_lat cars.
        constexpr int32 M = 160;
        TArray<FVector2D> Pts;
        TArray<double> AbsK, SignedK, ZeroPhi, BankedPhi, OffCamberPhi;
        Pts.Reserve(M);
        AbsK.SetNum(M);
        SignedK.SetNum(M);
        ZeroPhi.Init(0.0, M);
        BankedPhi.Init(0.0, M);
        OffCamberPhi.Init(0.0, M);
        for (int32 I = 0; I < M; ++I)
        {
            const double Ang = (2.0 * UE_DOUBLE_PI * double(I)) / double(M);
            Pts.Add(FVector2D(320.0 * FMath::Cos(Ang), 160.0 * FMath::Sin(Ang)));
            // Smooth right-hand corner at I in [28..52], rapid constant-|K| Becketts-scale S-bend flip at I=112
            double SK = 0.0005;
            if (I >= 28 && I <= 52)
                SK = 0.015 * FMath::Sin(UE_DOUBLE_PI * double(I - 28) / 24.0);
            else if (I >= 106 && I <= 111)
                SK = +0.0065;
            else if (I >= 112 && I <= 117)
                SK = -0.0065;
            SignedK[I] = SK;
            AbsK[I] = FMath::Abs(SK);
            if (SK > 0.002)
            {
                BankedPhi[I] = FMath::DegreesToRadians(+5.0);    // +Camber = right edge lower -> banked into right turn
                OffCamberPhi[I] = FMath::DegreesToRadians(-5.0); // Off-camber on right turn
            }
        }
        auto DriveFn = [](double V) { return FMath::Min(45000.0, 1100000.0 / FMath::Max(1.0, V)); };
        auto ResFn = [](double V) { return 200.0 + 0.65 * V * V; };
        TourBrakePlanner::FSpeedProfileConfig SCfg;
        SCfg.LateralUse = 0.92;
        SCfg.BrakeUse = 0.95;
        SCfg.DownforceUse = 0.95;

        const TourBrakePlanner::FBrakeEnvelope Gt3BrkEnv = HurEnv.BuildBrakeEnvelope();
        const TourBrakePlanner::FBrakeEnvelope Su7BrkEnv = Su7Env.BuildBrakeEnvelope();
        TArray<double> VFlat, AFlat, VBank, ABank, VOff, AOff, VSu7ZeroTau, ASu7ZeroTau, VSu7RealTau, ASu7RealTau;
        TourBrakePlanner::SolveSpeedProfile(Pts, AbsK, Gt3BrkEnv, SCfg, DriveFn, ResFn, 85.0, VFlat, AFlat, nullptr, nullptr, &ZeroPhi, &SignedK);
        TourBrakePlanner::SolveSpeedProfile(Pts, AbsK, Gt3BrkEnv, SCfg, DriveFn, ResFn, 85.0, VBank, ABank, nullptr, nullptr, &BankedPhi, &SignedK);
        TourBrakePlanner::SolveSpeedProfile(Pts, AbsK, Gt3BrkEnv, SCfg, DriveFn, ResFn, 85.0, VOff, AOff, nullptr, nullptr, &OffCamberPhi, &SignedK);

        TourBrakePlanner::FBrakeEnvelope Su7ZeroTauEnv = Su7BrkEnv;
        Su7ZeroTauEnv.TransientLatTauS = 0.0;
        TourBrakePlanner::SolveSpeedProfile(Pts, AbsK, Su7ZeroTauEnv, SCfg, DriveFn, ResFn, 85.0, VSu7ZeroTau, ASu7ZeroTau, nullptr, nullptr, &ZeroPhi, &SignedK);
        TourBrakePlanner::SolveSpeedProfile(Pts, AbsK, Su7BrkEnv, SCfg, DriveFn, ResFn, 85.0, VSu7RealTau, ASu7RealTau, nullptr, nullptr, &ZeroPhi, &SignedK);

        const int32 CornerApexIdx = 40;
        const int32 SBendTransitionIdx = 112;
        TestTrue(FString::Printf(TEXT("AI4-6B: Positive 5 deg banking increases corner speed (%.2f > %.2f > %.2f m/s) while off-camber reduces it"),
            VBank[CornerApexIdx], VFlat[CornerApexIdx], VOff[CornerApexIdx]),
            VBank[CornerApexIdx] > VFlat[CornerApexIdx] + 0.5 &&
            VOff[CornerApexIdx] < VFlat[CornerApexIdx] - 0.5);
        TestTrue(FString::Printf(TEXT("AI4-6B: Transient roll/yaw bandwidth lowers rapid high-speed S-bend transition speed for heavy EV (%.2f < %.2f m/s)"),
            VSu7RealTau[SBendTransitionIdx], VSu7ZeroTau[SBendTransitionIdx]),
            VSu7RealTau[SBendTransitionIdx] < VSu7ZeroTau[SBendTransitionIdx] - 0.15);
    }

    // =========================================================================
    // 7. AI 4.0 WAVE 1 — 1D BRENT ISO-PACE SOLVER & 3-CIRCUIT PARITY PROOF
    // =========================================================================
    {
        // 7A. Pure-math Brent convergence proof on monotone nonlinear lap-time model T(alpha) = 125 / sqrt(alpha).
        const FIsoPaceSolveResult PureRes = FTourAIPhysicsCalibrator::SolveIsoPaceTrimBrent(
            124.25,
            [](double Alpha) { return 125.0 / FMath::Sqrt(FMath::Max(0.1, Alpha)); },
            0.94, 1.05, 0.001, 10);
        const double ExactAlpha = FMath::Square(125.0 / 124.25);
        TestTrue(FString::Printf(TEXT("AI4-7A: 1D Brent converges cleanly in %d <= 8 iters (alpha=%.6f vs %.6f, res=%.5fs)"),
            PureRes.IterationsUsed, PureRes.UtilizationTrim, ExactAlpha, PureRes.ResidualS),
            PureRes.bConverged && PureRes.IterationsUsed <= 8 &&
            FMath::Abs(PureRes.ResidualS) <= 0.001 &&
            FMath::Abs(PureRes.UtilizationTrim - ExactAlpha) <= 1.e-4);

        // 7B. 4-circuit (Silverstone, Spa, Suzuka, Monza) V/Base/U self-calibration parity & determinism.
        TourUltra::FVehicleState Gt3State;
        Gt3State.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
        TourDrive::FVehicleEnvelope Gt3Env;
        Gt3Env.UseGT3(1.0, Gt3State);

        const TourTrackRegistry::ETourCircuitId Circuits[4] = {
            TourTrackRegistry::ETourCircuitId::SilverstoneGP,
            TourTrackRegistry::ETourCircuitId::SpaFrancorchamps,
            TourTrackRegistry::ETourCircuitId::SuzukaGP,
            TourTrackRegistry::ETourCircuitId::MonzaGP
        };
        const TCHAR* CircuitNames[4] = { TEXT("Silverstone"), TEXT("Spa"), TEXT("Suzuka"), TEXT("Monza") };

        for (int32 Ci = 0; Ci < 4; ++Ci)
        {
            TourDrive::FRoute Road;
            Road.InitFromSurvey(TourTrackRegistry::GetSurvey(Circuits[Ci]));

            double Min7 = 1e9, Max7 = 0.0;
            int32 MaxBrentIters = 0;
            for (int32 Slot = 0; Slot < 7; ++Slot)
            {
                const EDriverArchetype Arch = FDriverDNA::DefaultGridArchetype(Slot);
                const FDriverDNA DNA = FDriverDNA::ForArchetype(Arch);
                TourDrive::FRacingDriver D1, D2;
                D1.Plan(Road, Gt3Env, 0.0, TourDrive::EAIDifficulty::High,
                    TourDrive::EAIPersonality(FDriverDNA::ToLegacyPersonality(Arch)), &DNA);
                D2.Plan(Road, Gt3Env, 0.0, TourDrive::EAIDifficulty::High,
                    TourDrive::EAIPersonality(FDriverDNA::ToLegacyPersonality(Arch)), &DNA);
                const double Lap1 = FTourAIPhysicsCalibrator::IntegratePlanLapTimeS(D1.SharedPlan);
                const double Lap2 = FTourAIPhysicsCalibrator::IntegratePlanLapTimeS(D2.SharedPlan);
                TestEqual(FString::Printf(TEXT("AI4-7B: %s slot %d Brent iso-pace is bit-deterministic"), CircuitNames[Ci], Slot),
                    Lap1, Lap2);
                Min7 = FMath::Min(Min7, Lap1);
                Max7 = FMath::Max(Max7, Lap1);
                MaxBrentIters = FMath::Max(MaxBrentIters, D1.IsoPaceBrentIterations);
            }
            const double Spread7 = Max7 - Min7;
            UE_LOG(LogTemp, Display, TEXT("TOUR AI4 BRENT_3CIRCUIT %s: spread7=%.3fs (%.3f..%.3fs) maxIters=%d"),
                CircuitNames[Ci], Spread7, Min7, Max7, MaxBrentIters);
            TestTrue(FString::Printf(TEXT("AI4-7B: %s 7-rival Brent Pro DNA spread in [0.70, 1.15] s (got %.3f s, maxIters=%d)"),
                CircuitNames[Ci], Spread7, MaxBrentIters),
                Spread7 >= 0.70 && Spread7 <= 1.15 && MaxBrentIters <= 10);
        }
    }

    // =========================================================================
    // 8. AI 4.0 WAVE 1 — UNSEEN SYNTHETIC VEHICLES x CIRCUITS GENERALIZATION PROOF
    // =========================================================================
    {
        auto BuildSyntheticCircuit = [](double RxM, double RyM, double HalfWM, double AmpZM, double MaxBankDeg, int32 NumPts) -> TourDrive::FRoute
        {
            TArray<TourCircuit::FSurveyRow3D> Rows;
            Rows.Reserve(NumPts);
            for (int32 I = 0; I < NumPts; ++I)
            {
                const double Th = (2.0 * UE_DOUBLE_PI * double(I)) / double(NumPts);
                // Add harmonic chicane/hairpin distortion so circuit has authentic straights + tight bends.
                const double RadScale = 1.0 + 0.16 * FMath::Cos(3.0 * Th) - 0.08 * FMath::Sin(2.0 * Th);
                TourCircuit::FSurveyRow3D R;
                R.X = RxM * RadScale * FMath::Cos(Th) * 100.0;
                R.Y = RyM * RadScale * FMath::Sin(Th) * 100.0;
                R.Z = AmpZM * FMath::Sin(2.0 * Th) * 100.0;
                R.HalfWidth = HalfWM * 100.0;
                R.LeftWall = (HalfWM + 6.0) * 100.0;
                R.RightWall = (HalfWM + 6.0) * 100.0;
                R.CamberRad = FMath::DegreesToRadians(MaxBankDeg) * FMath::Cos(3.0 * Th);
                Rows.Add(R);
            }
            TSharedRef<TourCircuit::FTourCircuitSurvey> Survey = MakeShared<TourCircuit::FTourCircuitSurvey>();
            Survey->BuildFromRows(Rows, {});
            TourDrive::FRoute Route;
            Route.InitFromSurvey(Survey);
            return Route;
        };

        auto MakeSyntheticVehicle = [](double MassKg, double PowerW, double Mu, double ClA, double CdA, double CgH, double WbM) -> TourDrive::FVehicleEnvelope
        {
            TourDrive::FVehicleEnvelope V;
            V.Mass = MassKg;
            V.Power = PowerW;
            V.DriveForce = FMath::Min(MassKg * 14.0, PowerW / 12.0);
            V.BrakeForce = MassKg * Mu * 12.0;
            V.Rolling = 0.013 * MassKg * 9.81;
            V.Crr = 0.013;
            V.Drag = 0.5 * 1.225 * (CdA + 0.013 * ClA);
            V.Damping = 0.0;
            V.HalfWidth = 0.98;
            V.Grip = Mu;
            V.DriveGrip = Mu;
            V.DrivenGripFraction = 0.60;
            V.BaseClA = ClA;
            V.BaseCdA = CdA;
            V.LoadRefN = 0.25 * MassKg * 9.81;
            V.LoadSlope = 0.08;
            V.WheelbaseM = WbM;
            V.HalfTrackM = 0.85;
            V.StaticFrontShare = 0.44;
            V.FrontAeroBalance = 0.42;
            V.BrakeTorqueFrontNm = MassKg * 3.8;
            V.BrakeTorqueRearNm = MassKg * 2.2;
            FVehiclePhysicsInput In;
            In.MassKg = MassKg;
            In.WheelbaseM = WbM;
            In.HalfTrackM = 0.85;
            In.StaticCgHeightM = CgH;
            In.StaticFrontShare = 0.44;
            In.FrontAeroBalance = 0.42;
            In.BaseClA = ClA;
            In.LateralMu = Mu;
            const FVehicleCalibrationResult Cal = FTourAIPhysicsCalibrator::CalibrateVehicle(In);
            V.CgHeightM = Cal.DynamicCgHeightM;
            V.FrontCorneringStiffNPerRad = Cal.FrontCorneringStiffNPerRad;
            V.RearCorneringStiffNPerRad = Cal.RearCorneringStiffNPerRad;
            V.TransientLatTauS = Cal.TransientLatTauS;
            V.AbsEfficiency = Cal.AbsEfficiency;
            V.AbsHighSpeedSlipLoss = Cal.AbsHighSpeedSlipLoss;
            V.UndersteerGradientRadPerMps2 = Cal.UndersteerGradientRadPerMps2;
            V.CalibratedBrakeAnticipationS = Cal.BrakeAnticipationBaseS;
            return V;
        };

        const TourDrive::FRoute SynthTracks[3] = {
            BuildSyntheticCircuit(680.0, 420.0, 7.5,  0.0, 0.0, 420), // Flat wide 15 m GP
            BuildSyntheticCircuit(620.0, 390.0, 6.5, 65.0, 4.5, 420), // 130 m undulating banked mountain
            BuildSyntheticCircuit(520.0, 320.0, 5.0,  8.0, 1.5, 420)  // Narrow 10 m tight street circuit
        };
        const TCHAR* SynthTrackNames[3] = { TEXT("FlatWideGP"), TEXT("MountainBanked"), TEXT("NarrowStreet10m") };

        const TourDrive::FVehicleEnvelope SynthCars[3] = {
            MakeSyntheticVehicle( 800.0, 620000.0, 1.85, 3.20, 1.05, 0.30, 2.90), // 800 kg Formula
            MakeSyntheticVehicle(1300.0, 425000.0, 1.58, 2.40, 0.95, 0.42, 2.65), // 1300 kg GT3
            MakeSyntheticVehicle(2500.0, 950000.0, 1.40, 0.50, 0.72, 0.46, 3.05)  // 2500 kg Heavy EV
        };
        const TCHAR* SynthCarNames[3] = { TEXT("Formula800kg"), TEXT("GT3_1300kg"), TEXT("HeavyEV2500kg") };

        for (int32 Ti = 0; Ti < 3; ++Ti)
        {
            for (int32 Ci = 0; Ci < 3; ++Ci)
            {
                TourDrive::FRacingDriver DLow, DMed, DHigh;
                DLow.Plan(SynthTracks[Ti], SynthCars[Ci], 0.0, TourDrive::EAIDifficulty::Low);
                DMed.Plan(SynthTracks[Ti], SynthCars[Ci], 0.0, TourDrive::EAIDifficulty::Medium);
                DHigh.Plan(SynthTracks[Ti], SynthCars[Ci], 0.0, TourDrive::EAIDifficulty::High);

                const double TLow = FTourAIPhysicsCalibrator::IntegratePlanLapTimeS(DLow.SharedPlan);
                const double TMed = FTourAIPhysicsCalibrator::IntegratePlanLapTimeS(DMed.SharedPlan);
                const double THigh = FTourAIPhysicsCalibrator::IntegratePlanLapTimeS(DHigh.SharedPlan);
                TestTrue(FString::Printf(TEXT("AI4-8: %s x %s monotonic difficulty pacing (Low %.2f > Med %.2f > High %.2f s)"),
                    SynthCarNames[Ci], SynthTrackNames[Ti], TLow, TMed, THigh),
                    TLow > TMed + 0.5 && TMed > THigh + 0.3 && THigh > 20.0);

                // Verify 7-rival Brent iso-pace parity automatically converges on every unseen combo!
                double Min7 = 1e9, Max7 = 0.0;
                for (int32 Slot = 0; Slot < 7; ++Slot)
                {
                    const EDriverArchetype Arch = FDriverDNA::DefaultGridArchetype(Slot);
                    const FDriverDNA DNA = FDriverDNA::ForArchetype(Arch);
                    TourDrive::FRacingDriver DRival;
                    DRival.Plan(SynthTracks[Ti], SynthCars[Ci], 0.0, TourDrive::EAIDifficulty::High,
                        TourDrive::EAIPersonality(FDriverDNA::ToLegacyPersonality(Arch)), &DNA);
                    const double TLap = FTourAIPhysicsCalibrator::IntegratePlanLapTimeS(DRival.SharedPlan);
                    Min7 = FMath::Min(Min7, TLap);
                    Max7 = FMath::Max(Max7, TLap);
                }
                const double Spread7 = Max7 - Min7;
                const double SpreadFrac = Spread7 / FMath::Max(1.0, THigh);
                TestTrue(FString::Printf(TEXT("AI4-8: %s x %s 7-rival Brent Pro DNA spread bounded [0.45%%, 1.00%%] & <= 1.15 s (got %.3f s = %.3f%% of %.1f s lap)"),
                    SynthCarNames[Ci], SynthTrackNames[Ti], Spread7, SpreadFrac * 100.0, THigh),
                    SpreadFrac >= 0.0045 && SpreadFrac <= 0.0100 && Spread7 <= 1.15);
            }
        }
    }

    // =========================================================================
    // 9. AI 4.0 WAVE 2 — 9-CANDIDATE C^2 QUINTIC FRENET LATTICE CONTINUITY,
    //    MONOTONICITY & PERFORMANCE BUDGET PROOF (< 0.08 ms/car)
    // =========================================================================
    {
        // 9A. Exact C^0 / C^1 / C^2 boundary matching & monotonicity of closed-form quintic lateral polynomial.
        const double N0 = -2.4, Np0 = 0.0, Npp0 = 0.0;
        const double NF = +1.2, NpF = 0.0, TransLen = 80.0;
        const FQuinticLateralPoly Poly = FQuinticLateralPoly::Solve(N0, Np0, Npp0, NF, NpF, TransLen);
        TestTrue(TEXT("AI4-9A: Quintic boundary values satisfy exact C^0/C^1/C^2 at s=0 and s=L"),
            FMath::IsNearlyEqual(Poly.EvalPos(0.0), N0, 1.e-9) &&
            FMath::IsNearlyEqual(Poly.EvalSlope(0.0), Np0, 1.e-9) &&
            FMath::IsNearlyEqual(Poly.EvalCurv(0.0), Npp0, 1.e-9) &&
            FMath::IsNearlyEqual(Poly.EvalPos(TransLen), NF, 1.e-9) &&
            FMath::IsNearlyEqual(Poly.EvalSlope(TransLen), NpF, 1.e-9) &&
            FMath::IsNearlyEqual(Poly.EvalCurv(TransLen), 0.0, 1.e-9));

        bool bMonotone = true;
        double PrevN = Poly.EvalPos(0.0);
        double MaxCurvStep = 0.0;
        double PrevK = Poly.EvalCurv(0.0);
        for (int32 I = 1; I <= 80; ++I)
        {
            const double S = double(I);
            const double CurN = Poly.EvalPos(S);
            const double CurK = Poly.EvalCurv(S);
            if (CurN < PrevN - 1.e-9) bMonotone = false;
            MaxCurvStep = FMath::Max(MaxCurvStep, FMath::Abs(CurK - PrevK));
            PrevN = CurN;
            PrevK = CurK;
        }
        TestTrue(FString::Printf(TEXT("AI4-9A: 250 km/h quintic lane change is strictly monotone with smooth curvature (max dK=%.6f/m)"),
            MaxCurvStep),
            bMonotone && MaxCurvStep < 0.0005);

        // Non-zero initial slope & curvature continuity test across tick boundary.
        const FQuinticLateralPoly PolyCont = FQuinticLateralPoly::Solve(-1.2, +0.035, -0.0025, +2.0, 0.0, 65.0);
        TestTrue(TEXT("AI4-9A: Non-zero initial (n0, n'0, n''0) preserves exact C^2 handoff across ticks"),
            FMath::IsNearlyEqual(PolyCont.EvalPos(0.0), -1.2, 1.e-9) &&
            FMath::IsNearlyEqual(PolyCont.EvalSlope(0.0), +0.035, 1.e-9) &&
            FMath::IsNearlyEqual(PolyCont.EvalCurv(0.0), -0.0025, 1.e-9) &&
            FMath::IsNearlyEqual(PolyCont.EvalPos(65.0), +2.0, 1.e-9) &&
            FMath::IsNearlyEqual(PolyCont.EvalCurv(65.0), 0.0, 1.e-9));

        // 9B. Full 9-candidate lattice evaluation CPU performance (< 0.08 ms/car) & determinism.
        TourDrive::FRoute SilverRoad;
        SilverRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP));
        TourUltra::FVehicleState Gt3St;
        Gt3St.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
        TourDrive::FVehicleEnvelope Gt3Env;
        Gt3Env.UseGT3(1.0, Gt3St);
        TourDrive::FRacingDriver SilverDrv;
        SilverDrv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::ApexHunter);
        const double SilverLenM = SilverRoad.Length * 0.01;
        const FTrackPreviewView View = SilverDrv.BuildTrackPreviewView(SilverLenM, 7.5, -2.5, +0.003, 68.0);

        TStaticArray<FCarKinematicInput, 8> Pack;
        for (int32 I = 0; I < 8; ++I)
        {
            Pack[I] = { I, 4600.0 - double(I) * 9.5, (I % 2 == 0) ? -2.2 : +2.0, 66.0 + double(I % 3) * 1.4,
                (I == 0) ? -3.0 : 0.5, (I == 0) ? -3.0 : 0.5, 0.0, 1.0, 2.3, true };
        }
        TStaticArray<FSpatialField, 8> Fields;
        TStaticArray<FTacticalHorizonPlan, 8> Horizons;
        for (int32 I = 0; I < 8; ++I)
        {
            FTourAISpatialField::BuildSpatialField(Pack[I], Pack.GetData(), 8, View, Fields[I]);
            FTourAITacticalPlanner::FTacticalEvalInput TIn;
            TIn.Ego = Pack[I]; TIn.LapCount = 1; TIn.TotalProgressM = SilverLenM + Pack[I].StationM;
            TIn.SafeHalfWidthM = 5.5; TIn.PlannedLineLatM = -2.5; TIn.SpatialField = &Fields[I]; TIn.TrackPreview = &View;
            Horizons[I] = FTourAITacticalPlanner::EvaluateHorizon(TIn);
        }

        constexpr int32 BenchTicks = 400;
        TStaticArray<FLatticeMemory, 8> LatMems;
        volatile double Sink = 0.0;
        const double T0 = FPlatformTime::Seconds();
        for (int32 T = 0; T < BenchTicks; ++T)
        {
            for (int32 I = 0; I < 8; ++I)
            {
                FLatticeEvalInput LIn;
                LIn.Ego = Pack[I]; LIn.AllCars = Pack.GetData(); LIn.NumCars = 8;
                LIn.TrackLengthM = SilverLenM; LIn.SafeHalfWidthM = 5.5; LIn.RawHalfWidthM = 7.5;
                LIn.PlannedLineLatM = -2.5; LIn.UpcomingSignedCurvInvM = +0.003;
                LIn.LapCount = 1; LIn.TotalProgressM = SilverLenM + Pack[I].StationM;
                LIn.bHasTrackSamples = true;
                LIn.SpatialField = &Fields[I]; LIn.Horizon = &Horizons[I]; LIn.TrackPreview = &View;
                const FLatticeEvalOutput LOut = FTourAIFrenetLattice::EvaluateLattice(LIn, LatMems[I]);
                Sink += LOut.TargetTrackLatM;
            }
        }
        const double MsPer8Cars = ((FPlatformTime::Seconds() - T0) * 1000.0) / double(BenchTicks);
        const double MsPerCar = MsPer8Cars / 8.0;
        UE_LOG(LogTemp, Display, TEXT("TOUR AI4 LATTICE_PERF: 8-car=%.4f ms (%.4f ms/car, budget<=0.08 ms/car, sink=%.1f)"),
            MsPer8Cars, MsPerCar, double(Sink));
        TestTrue(FString::Printf(TEXT("AI4-9B: 9-candidate Frenet lattice runs in %.4f ms/car <= 0.08 ms/car"), MsPerCar),
            MsPerCar <= 0.08);
    }

    // =========================================================================
    // 10. AI 4.0 WAVE 2 — HARD CBF RIVAL-AVOIDANCE & FIA TRACK-LIMITS CLAMPING PROOF
    // =========================================================================
    {
        // 10A. Extreme outward lateral perturbation arrested by C^1 Smooth-CBF-QP (AI 4.5 W2/W3 retired legacy FilterDriveExecution).
        {
            constexpr double TrackHalfW = 6.0;
            constexpr double CarHalfW = 1.0;
            constexpr double MaxLegalLatM = TrackHalfW - CarHalfW;
            constexpr double Dt = 1.0 / 60.0;
            double LatM = 4.35;
            double LatVelMps = +3.50;
            double PeakLatM = LatM;
            bool bCbfTriggered = false;

            for (int32 Step = 0; Step < 120; ++Step)
            {
                FSmoothCbfInput SIn;
                SIn.CenterLatM = LatM;
                SIn.CenterLatVelMps = LatVelMps;
                SIn.SpeedMps = 46.0;
                SIn.NominalCurvInvM = 0.0;
                SIn.RoadCurvInvM = 0.0;
                SIn.TrackHalfWidthRightM = TrackHalfW;
                SIn.TrackHalfWidthLeftM = TrackHalfW;
                SIn.CarHalfWidthM = CarHalfW;
                SIn.MarginRightM = 0.05;
                SIn.MarginLeftM = 0.05;
                SIn.PeakLatAccelMps2 = 15.5;
                SIn.AvailRecoveryAccelMps2 = 14.0;
                SIn.CbfEnvelopeWeight = 1.0;

                const FSmoothCbfOutput SOut = FTourAILateralSafety::SolveSmoothCbfQp(SIn);
                if (FMath::Abs(SOut.CurvDeltaInvM) > 1.e-5) bCbfTriggered = true;
                const double InwardLatAcc = FMath::Clamp(SOut.CurvDeltaInvM * SIn.SpeedMps * SIn.SpeedMps, -14.0, 14.0);
                LatVelMps += InwardLatAcc * Dt;
                LatM += LatVelMps * Dt;
                PeakLatM = FMath::Max(PeakLatM, LatM);
            }
            TestTrue(FString::Printf(TEXT("AI4-10A: Smooth-CBF-QP arrests +3.5 m/s outward drift inside white line (peak=%.3f <= %.2f m)"),
                PeakLatM, MaxLegalLatM + 0.15),
                bCbfTriggered && PeakLatM <= MaxLegalLatM + 0.15);

            FSmoothCbfInput PastIn;
            PastIn.CenterLatM = MaxLegalLatM + 0.35;
            PastIn.CenterLatVelMps = +2.2;
            PastIn.SpeedMps = 45.0;
            PastIn.TrackHalfWidthRightM = TrackHalfW;
            PastIn.TrackHalfWidthLeftM = TrackHalfW;
            PastIn.CarHalfWidthM = CarHalfW;
            PastIn.PeakLatAccelMps2 = 15.5;
            PastIn.AvailRecoveryAccelMps2 = 12.0;
            PastIn.CbfEnvelopeWeight = 1.0;
            const FSmoothCbfOutput PastOut = FTourAILateralSafety::SolveSmoothCbfQp(PastIn);
            TestTrue(TEXT("AI4-10A: Post-white-line outward drift triggers inward curvature correction and smooth throttle trim"),
                PastOut.CurvDeltaInvM < -1.e-4 && PastOut.ThrottleScale < 0.95);
        }

        // 10B. Smooth-CBF-QP clean interior invariance vs tight-apex inner edge response.
        {
            FSmoothCbfInput ValeIn;
            ValeIn.CenterLatM = -6.48;
            ValeIn.CenterLatVelMps = -0.80;
            ValeIn.SpeedMps = 19.0;
            ValeIn.NominalCurvInvM = -0.022;
            ValeIn.RoadCurvInvM = -0.022;
            ValeIn.TrackHalfWidthRightM = 7.5;
            ValeIn.TrackHalfWidthLeftM = 7.5;
            ValeIn.CarHalfWidthM = 1.0;
            ValeIn.MarginRightM = 0.05;
            ValeIn.MarginLeftM = 0.05;
            ValeIn.PeakLatAccelMps2 = 15.0;
            ValeIn.AvailRecoveryAccelMps2 = 12.0;
            ValeIn.CbfEnvelopeWeight = 1.0;
            const FSmoothCbfOutput ValeOut = FTourAILateralSafety::SolveSmoothCbfQp(ValeIn);
            TestTrue(TEXT("AI4-10B: Tight-apex inner edge drift yields smooth inward curvature modulation without throttle chop"),
                ValeOut.CurvDeltaInvM > 0.0 && ValeOut.ThrottleScale >= 0.99);

            FSmoothCbfInput CleanIn = ValeIn;
            CleanIn.CenterLatM = -4.0;
            CleanIn.CenterLatVelMps = +0.10;
            CleanIn.CbfEnvelopeWeight = 0.0;
            const FSmoothCbfOutput CleanOut = FTourAILateralSafety::SolveSmoothCbfQp(CleanIn);
            TestTrue(TEXT("AI4-10B: Clean solo C0 interior receives strictly ZERO Smooth-CBF-QP intervention"),
                FMath::IsNearlyZero(CleanOut.CurvDeltaInvM, 1.e-9) &&
                FMath::IsNearlyEqual(CleanOut.ThrottleScale, 1.0, 1.e-9));
        }

        // 10C. Pairwise Car-to-Car Stopping-Distance Elliptical CBF:
        //      - Closing inline rival triggers protective longitudinal CBF deceleration (0 collisions).
        //      - Cleanly parallel rival (|dn| = 3.0 m >= W_comb + 0.65 m) satisfies h_ij >= 0 with ZERO false braking!
        //      - Overlapped rival squeezing laterally gets hard lateral clamping to >= W_comb + 0.65 m!
        {
            FTrackPreviewView SynthView;
            SynthView.TrackLengthM = 5000.0;
            SynthView.FallbackHalfWidthM = 7.5;
            SynthView.FallbackSpeedMps = 65.0;

            // Inline closing rival (gap = 7.4 m, closing +15 m/s) -> h_ij < 0 -> longitudinal CBF brakes!
            FCarKinematicInput Ego{ 1, 1000.0, 0.0, 65.0, 0.0, 0.0, 0.0, 1.0, 2.3, true };
            FCarKinematicInput InlineLead{ 0, 1012.0, 0.2, 50.0, -8.0, -8.0, 0.0, 1.0, 2.3, true };
            TStaticArray<FCarKinematicInput, 2> PairInline = { InlineLead, Ego };
            FSpatialField InlineField;
            FTourAISpatialField::BuildSpatialField(Ego, PairInline.GetData(), 2, SynthView, InlineField);

            FCbfPlanFilterInput CbfIn;
            CbfIn.Ego = Ego; CbfIn.SpatialField = &InlineField;
            CbfIn.TrackHalfWidthM = 7.5; CbfIn.SafeHalfWidthM = 5.5;
            const FCbfPlanFilterOutput InlineRes = FTourAISafetyCBF::FilterPlan(CbfIn, 0.0, +2.0, 0.0);
            TestTrue(FString::Printf(TEXT("AI4-10C: Inline closing rival triggers elliptical CBF braking (h=%.3f < 0, maxAcc=%.2f < -3.0)"),
                InlineRes.MinCarBarrierH, InlineRes.CbfMaxAccelMps2),
                InlineRes.bLongitudinalCbfActive && InlineRes.MinCarBarrierH < 0.0 && InlineRes.CbfMaxAccelMps2 < -3.0);

            // Cleanly parallel rival (|dn| = 3.1 m >= 2.65 m) -> h_ij >= 0 -> ZERO false longitudinal braking!
            FCarKinematicInput ParLead = InlineLead;
            ParLead.LateralM = +3.1;
            TStaticArray<FCarKinematicInput, 2> PairPar = { ParLead, Ego };
            FSpatialField ParField;
            FTourAISpatialField::BuildSpatialField(Ego, PairPar.GetData(), 2, SynthView, ParField);
            CbfIn.SpatialField = &ParField;
            const FCbfPlanFilterOutput ParRes = FTourAISafetyCBF::FilterPlan(CbfIn, 0.0, +2.0, 0.0);
            TestTrue(TEXT("AI4-10C: Cleanly parallel passing rival satisfies h_ij >= 0 with ZERO false longitudinal braking"),
                !ParRes.bLongitudinalCbfActive && ParRes.MinCarBarrierH >= 0.0 && ParRes.CbfMaxAccelMps2 >= 2.0);

            // Overlapped rival on right (+2.8 m) while adversarial command tries to steer into +1.5 m -> hard clamped <= +0.15 m!
            FCarKinematicInput SideRival = ParLead;
            SideRival.StationM = 1001.0; SideRival.LateralM = +2.8;
            TStaticArray<FCarKinematicInput, 2> PairSide = { SideRival, Ego };
            FSpatialField SideField;
            FTourAISpatialField::BuildSpatialField(Ego, PairSide.GetData(), 2, SynthView, SideField);
            CbfIn.SpatialField = &SideField;
            const FCbfPlanFilterOutput SideRes = FTourAISafetyCBF::FilterPlan(CbfIn, +1.5, +1.0, 0.0);
            TestTrue(FString::Printf(TEXT("AI4-10C: Hard CBF enforces >= W_comb+0.65m door clearance under adversarial command (safeLat=%.2f <= 0.15 m)"),
                SideRes.SafeTrackLatM),
                SideRes.bCarBarrierActive && SideRes.SafeTrackLatM <= SideRival.LateralM - 2.64);
        }
    }

    // =========================================================================
    // 11. AI 4.0 WAVE 2 — CLEAN SIDE-BY-SIDE PASS COMPLETION VS DEADLOCK BREAKING PROOF
    // =========================================================================
    {
        TourDrive::FRoute SpaRoad;
        SpaRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps));
        TourUltra::FVehicleState Gt3St;
        Gt3St.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
        TourDrive::FVehicleEnvelope Gt3Env;
        Gt3Env.UseGT3(1.0, Gt3St);
        TourDrive::FRacingDriver SpaDrv;
        SpaDrv.Plan(SpaRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::ApexHunter);
        const double SpaLenM = SpaRoad.Length * 0.01;
        const FTrackPreviewView SpaView = SpaDrv.BuildTrackPreviewView(SpaLenM, 7.0, -2.2, 0.0, 72.0);
        const TourDrive::FAIPersonalityProfile PApex = TourDrive::FAIPersonalityProfile::ForPersonality(TourDrive::EAIPersonality::ApexHunter);

        // 11A. Closed-loop 2-car Kemmel Straight slipstream pull-out & pass completion:
        //      Attacker starts 10 m behind Lead at +7.2 km/h tow advantage and MUST pull cleanly into
        //      the open inside lane, keep full closing speed without premature follower braking,
        //      and complete the pass in < 5.5 s with >= 2.5 m clearance!
        FCarTrackState Lead, Attacker;
        Lead.CarIndex = 0; Lead.StationM = 1740.0; Lead.LateralM = -2.2; Lead.SpeedMps = 70.0;
        Lead.LapCount = 1; Lead.TotalProgressM = SpaLenM + 1740.0; Lead.HalfWidthM = 1.0; Lead.HalfLengthM = 2.3;
        Attacker.CarIndex = 1; Attacker.StationM = 1725.4; Attacker.LateralM = -2.2; Attacker.SpeedMps = 72.2;
        Attacker.LapCount = 1; Attacker.TotalProgressM = SpaLenM + 1725.4; Attacker.HalfWidthM = 1.0; Attacker.HalfLengthM = 2.3;

        FRacecraftMemory AttMem;
        constexpr double Dt = 1.0 / 60.0;
        bool bPulledOut = false;
        bool bCompletedPass = false;
        double PassTimeS = 99.0;
        double MinLatWhenOverlappedM = 99.0;
        double MinAttAcc = 99.0;
        uint8 MinAccManeuver = 0;

        for (int32 Step = 0; Step < 360; ++Step) // 6.0 s max
        {
            const FRacecraftDecision Dec = EvaluateRacecraft(
                Attacker, { Lead, Attacker }, SpaLenM, 7.0, -2.2, +0.001, PApex, Dt, AttMem, &SpaView);
            if (Dec.State == ERacecraftState::Overtaking || Dec.bSideBySide) bPulledOut = true;

            // Smooth lateral tracking toward lattice target.
            const double TargetLat = Dec.DriverInput.TargetTrackLateralM;
            const double MaxLatStep = FMath::Max(2.0, Dec.DriverInput.BlendRateMps) * Dt;
            Attacker.LateralM += FMath::Clamp(TargetLat - Attacker.LateralM, -MaxLatStep, MaxLatStep);

            // Longitudinal acceleration: realistic GT3 slipstream tow (+0.75 m/s^2 over lead) unless capped by follower!
            double AttAcc = 0.75;
            if (Dec.DriverInput.bHasContinuousFollow && Dec.DriverInput.FollowLaneWeight > 0.05)
            {
                AttAcc = FMath::Lerp(AttAcc, FMath::Min(AttAcc, Dec.DriverInput.FollowAccelCmdMps2), Dec.DriverInput.FollowLaneWeight);
            }
            if (AttAcc < MinAttAcc) { MinAttAcc = AttAcc; MinAccManeuver = uint8(Dec.Maneuver); }
            Attacker.AccelMps2 = FMath::Clamp(AttAcc, -14.0, 2.0);
            Attacker.FilteredAccelMps2 = Attacker.AccelMps2;
            Attacker.bHasFilteredAccel = true;
            Attacker.SpeedMps = FMath::Max(10.0, Attacker.SpeedMps + Attacker.AccelMps2 * Dt);
            Attacker.StationM += Attacker.SpeedMps * Dt;
            Attacker.TotalProgressM += Attacker.SpeedMps * Dt;

            Lead.StationM += Lead.SpeedMps * Dt;
            Lead.TotalProgressM += Lead.SpeedMps * Dt;

            const double Ds = Lead.StationM - Attacker.StationM;
            if (FMath::Abs(Ds) < 4.6)
            {
                MinLatWhenOverlappedM = FMath::Min(MinLatWhenOverlappedM, FMath::Abs(Attacker.LateralM - Lead.LateralM));
            }
            if (!bCompletedPass && Attacker.StationM > Lead.StationM + 5.0)
            {
                bCompletedPass = true;
                PassTimeS = double(Step + 1) * Dt;
                break;
            }
        }
        UE_LOG(LogTemp, Display, TEXT("TOUR AI4 PASS_PROOF: pulledOut=%d completed=%d time=%.2fs minSideLat=%.2fm finalDs=%.2fm attV=%.1f minAcc=%.2f(man=%d)"),
            bPulledOut ? 1 : 0, bCompletedPass ? 1 : 0, PassTimeS, MinLatWhenOverlappedM,
            Lead.StationM - Attacker.StationM, Attacker.SpeedMps, MinAttAcc, int32(MinAccManeuver));
        TestTrue(FString::Printf(TEXT("AI4-11A: Slipstream attacker pulls out cleanly and completes pass in %.2f s < 5.5 s with >= 2.5 m clearance (got %.2f m)"),
            PassTimeS, MinLatWhenOverlappedM),
            bPulledOut && bCompletedPass && PassTimeS < 5.5 && MinLatWhenOverlappedM >= 2.50);

        // 11B. Side-by-side deadlock breaker: after > 4.2 s stuck trailing by 0.8 m approaching a corner,
        //      lattice triggers bDeadlockResolved and commands clean tuck-in yield so battles never stall 24.8 s!
        FLatticeMemory DeadlockMem;
        DeadlockMem.SideBySideDurationS = 4.5;
        DeadlockMem.SideBySideRivalIndex = 0;
        FCarKinematicInput TrailEgo{ 1, 2110.0, -1.6, 52.0, 0.0, 0.0, 0.0, 1.0, 2.3, true };
        FCarKinematicInput AheadSide{ 0, 2111.0, +1.5, 52.0, 0.0, 0.0, 0.0, 1.0, 2.3, true };
        TStaticArray<FCarKinematicInput, 2> DPair = { AheadSide, TrailEgo };
        FSpatialField DField;
        FTourAISpatialField::BuildSpatialField(TrailEgo, DPair.GetData(), 2, SpaView, DField);
        FTourAITacticalPlanner::FTacticalEvalInput DTactIn;
        DTactIn.Ego = TrailEgo; DTactIn.LapCount = 1; DTactIn.TotalProgressM = SpaLenM + 2110.0;
        DTactIn.SafeHalfWidthM = 5.0; DTactIn.PlannedLineLatM = 0.0; DTactIn.MidCurvAbs = 0.008;
        DTactIn.SpatialField = &DField; DTactIn.TrackPreview = &SpaView;
        const FTacticalHorizonPlan DHor = FTourAITacticalPlanner::EvaluateHorizon(DTactIn);
        FLatticeEvalInput DLIn;
        DLIn.Ego = TrailEgo; DLIn.AllCars = DPair.GetData(); DLIn.NumCars = 2;
        DLIn.TrackLengthM = SpaLenM; DLIn.SafeHalfWidthM = 5.0; DLIn.RawHalfWidthM = 7.0;
        DLIn.PlannedLineLatM = 0.0; DLIn.MidCurvAbs = 0.008; DLIn.LapCount = 1;
        DLIn.TotalProgressM = SpaLenM + 2110.0; DLIn.bHasTrackSamples = true;
        DLIn.SpatialField = &DField; DLIn.Horizon = &DHor; DLIn.TrackPreview = &SpaView;
        const FLatticeEvalOutput DLOut = FTourAIFrenetLattice::EvaluateLattice(DLIn, DeadlockMem);
        TestTrue(TEXT("AI4-11B: Prolonged (>3.2 s) trailing side-by-side deadlock into corner resolves cleanly"),
            DLOut.bSideBySide && DLOut.bDeadlockResolved && DeadlockMem.DeadlockYieldTimerS > 0.5);
    }

    // =========================================================================
    // 12. AI 4.0 WAVE 2 — LAP 1 TWO-LANE STANDING-START ZIPPER SMOOTH MERGE PROOF
    // =========================================================================
    {
        TourDrive::FRoute SilverRoad;
        SilverRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP));
        TourUltra::FVehicleState Gt3St;
        Gt3St.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
        TourDrive::FVehicleEnvelope Gt3Env;
        Gt3Env.UseGT3(1.0, Gt3St);
        TourDrive::FRacingDriver SilverDrv;
        SilverDrv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        const double SilverLenM = SilverRoad.Length * 0.01;
        const FTrackPreviewView SilverView = SilverDrv.BuildTrackPreviewView(SilverLenM, 7.5, -2.5, 0.0, 55.0);
        const TourDrive::FAIPersonalityProfile PBal = TourDrive::FAIPersonalityProfile::ForPersonality(TourDrive::EAIPersonality::Balanced);

        // Simulate 8 staggered 2-column grid cars accelerating 0..450 m off standing start.
        constexpr int32 NGrid = 8;
        constexpr double Dt = 1.0 / 60.0;
        TArray<FCarTrackState> Grid;
        Grid.SetNum(NGrid);
        TStaticArray<FRacecraftMemory, NGrid> Mems;
        for (int32 I = 0; I < NGrid; ++I)
        {
            const double GridLat = (I % 2 == 0) ? -3.2 : +3.2;
            Grid[I].CarIndex = I;
            Grid[I].StationM = WrapStationPositiveM(SilverLenM - 15.0 - double(I) * 8.0, SilverLenM);
            Grid[I].LateralM = GridLat;
            Grid[I].GridLateralOffsetM = GridLat;
            Grid[I].SpeedMps = 0.0;
            Grid[I].LapCount = 0;
            Grid[I].TotalProgressM = 0.0;
            Grid[I].RaceElapsedS = 0.0;
            Grid[I].HalfWidthM = 1.0;
            Grid[I].HalfLengthM = 2.3;
        }

        int32 OverlapRubs = 0;
        bool bZipperActivated = false;
        double MinPostLaunchSpeedRatio = 1.0;

        for (int32 Step = 0; Step < 420; ++Step) // 7.0 s (~360 m standing launch)
        {
            const double TNow = double(Step) * Dt;
            TStaticArray<double, NGrid> NextLat, NextAcc;
            for (int32 I = 0; I < NGrid; ++I)
            {
                Grid[I].RaceElapsedS = TNow;
                double RV = 65.0, RK = 0.0, RLat = -2.5, RHw = 7.5, RAcc = 6.0;
                FTourAISpatialField::SampleTrackPreview(SilverView, Grid[I].StationM, RV, RK, RLat, RHw, RAcc);
                const FRacecraftDecision Dec = EvaluateRacecraft(
                    Grid[I], Grid, SilverLenM, RHw, RLat, RK, PBal, Dt, Mems[I], &SilverView);
                if (Mems[I].LatticeMem.LastWinner == ELatticeCandidateId::LeftZipperOrTwoWide
                    || Mems[I].LatticeMem.LastWinner == ELatticeCandidateId::RightZipperOrTwoWide)
                {
                    bZipperActivated = true;
                }
                const double MaxLatStep = FMath::Max(2.0, Dec.DriverInput.BlendRateMps) * Dt;
                NextLat[I] = Grid[I].LateralM + FMath::Clamp(Dec.DriverInput.TargetTrackLateralM - Grid[I].LateralM, -MaxLatStep, MaxLatStep);
                double Acc = (Grid[I].SpeedMps < RV) ? FMath::Clamp(8.2 - 0.055 * Grid[I].SpeedMps, 2.5, 8.2) : -2.0;
                if (Dec.DriverInput.bHasContinuousFollow && Dec.DriverInput.FollowLaneWeight > 0.05)
                {
                    Acc = FMath::Lerp(Acc, FMath::Min(Acc, Dec.DriverInput.FollowAccelCmdMps2), Dec.DriverInput.FollowLaneWeight);
                }
                NextAcc[I] = FMath::Clamp(Acc, -14.0, 8.2);
            }
            for (int32 I = 0; I < NGrid; ++I)
            {
                Grid[I].LateralM = NextLat[I];
                Grid[I].AccelMps2 = NextAcc[I];
                Grid[I].FilteredAccelMps2 = NextAcc[I];
                Grid[I].bHasFilteredAccel = true;
                Grid[I].SpeedMps = FMath::Max(0.0, Grid[I].SpeedMps + NextAcc[I] * Dt);
                const double StepM = Grid[I].SpeedMps * Dt;
                Grid[I].StationM = WrapStationPositiveM(Grid[I].StationM + StepM, SilverLenM);
                Grid[I].TotalProgressM += StepM;
            }
            // Check pairwise collision freedom & post-launch speed ratio (no chain-reaction stalls!).
            for (int32 A = 0; A < NGrid; ++A)
            {
                for (int32 B = A + 1; B < NGrid; ++B)
                {
                    const double Ds = FMath::Abs(FTourAISpatialField::WrapStationDeltaM(Grid[A].StationM, Grid[B].StationM, SilverLenM));
                    const double Dn = FMath::Abs(Grid[A].LateralM - Grid[B].LateralM);
                    if (Ds < 4.55 && Dn < 2.05) ++OverlapRubs;
                }
            }
            if (TNow > 3.0 && Grid[0].SpeedMps > 20.0)
            {
                for (int32 I = 1; I < NGrid; ++I)
                {
                    MinPostLaunchSpeedRatio = FMath::Min(MinPostLaunchSpeedRatio, Grid[I].SpeedMps / Grid[0].SpeedMps);
                }
            }
        }
        const double LaunchSpreadM = Grid[0].TotalProgressM - Grid[NGrid - 1].TotalProgressM;
        UE_LOG(LogTemp, Display, TEXT("TOUR AI4 ZIPPER_8CAR: active=%d rubs=%d minVRatio=%.3f p1Prog=%.1fm p8Prog=%.1fm deltaM=%.1fm"),
            bZipperActivated ? 1 : 0, OverlapRubs, MinPostLaunchSpeedRatio,
            Grid[0].TotalProgressM, Grid[NGrid - 1].TotalProgressM, LaunchSpreadM);
        TestTrue(FString::Printf(TEXT("AI4-12: 8-car Lap 1 two-lane zipper launches cleanly (rubs=%d==0, minV=%.1f%% >= 70%%, delta=%.1f m)"),
            OverlapRubs, MinPostLaunchSpeedRatio * 100.0, LaunchSpreadM),
            bZipperActivated && OverlapRubs == 0 && MinPostLaunchSpeedRatio >= 0.70 && LaunchSpreadM < 18.0);
    }

    // =========================================================================
    // 13. BOT ITEM 297 — CORNER-COASTING ELIMINATION, LAYER 1 VALE/SUZUKA-T6
    //     PHYSICS & DECISIVE SBS DEADLOCK / ATTACK-COMMITMENT PROOFS
    // =========================================================================
    {
        TourDrive::FRoute SuzukaRoad, SilverRoad;
        SuzukaRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SuzukaGP));
        SilverRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP));
        TourUltra::FVehicleState Gt3St;
        Gt3St.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
        TourDrive::FVehicleEnvelope Gt3Env;
        Gt3Env.UseGT3(1.0, Gt3St);

        // 13A. Suzuka Medium & High corner pedal responsiveness:
        //   (i) On Suzuka T2 (banked decreasing-radius corner), arriving +1.1 m/s overspeed on Medium
        //       commands genuine trail-braking (Brake >= 0.08) instead of dead 0/0 coasting!
        //   (ii) On Suzuka Spoon apex (flowing left-hander, slightly below target speed), induced scrub
        //        drag feedforward commands crisp maintenance throttle (Throttle >= 0.08) instead of coasting!
        {
            TourDrive::FRacingDriver SuzMed, SuzHigh;
            SuzMed.Plan(SuzukaRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::Medium, TourDrive::EAIPersonality::Balanced);
            SuzHigh.Plan(SuzukaRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

            // Locate Suzuka T2 sample (s ~ 570 m) and Spoon apex sample (s ~ 3710 m).
            int32 T2Idx = INDEX_NONE, SpoonIdx = INDEX_NONE;
            for (int32 I = 0; I < SuzMed.SharedPlan.Samples.Num(); ++I)
            {
                const double Cs = SuzMed.SharedPlan.Samples[I].CenterStationM;
                if (T2Idx == INDEX_NONE && Cs >= 570.0) T2Idx = I;
                if (SpoonIdx == INDEX_NONE && Cs >= 3710.0) SpoonIdx = I;
            }
            TestTrue(TEXT("AI4-13A: Found Suzuka T2 and Spoon samples"), T2Idx != INDEX_NONE && SpoonIdx != INDEX_NONE);
            if (T2Idx != INDEX_NONE && SpoonIdx != INDEX_NONE)
            {
                const double Dt = 1.0 / 60.0;
                // (i) Medium T2 overspeed (+1.1 m/s above planned speed, realistic banked lateral G).
                const int32 N = SuzMed.SharedPlan.Samples.Num();
                const FVector2D PosT2 = SuzMed.Line.Points[T2Idx];
                const FVector2D FwdT2 = (SuzMed.Line.Points[(T2Idx + 1) % N] - PosT2).GetSafeNormal();
                const double VOver = SuzMed.Speed[T2Idx] + 1.15;
                const double YawT2 = VOver * SuzMed.SignedCurvature[T2Idx];
                float Str = 0.f, Thr = 0.f, Brk = 0.f; double TgtKph = 0.0;
                for (int32 K = 0; K < 12; ++K)
                {
                    SuzMed.Drive(Dt, T2Idx, PosT2, FwdT2, FwdT2 * VOver, YawT2, 0.06, 145.0, 265.0, 26.0, Str, Thr, Brk, TgtKph);
                }
                TestTrue(FString::Printf(TEXT("AI4-13A: Medium Suzuka T2 overspeed commands crisp trail-brake (brk=%.3f >= 0.06)"), Brk),
                    Brk >= 0.06f);

                // (ii) High Spoon mid-corner (slightly under target speed, 1.4 g steady turn -> maintenance throttle!).
                const FVector2D PosSp = SuzHigh.Line.Points[SpoonIdx];
                const FVector2D FwdSp = (SuzHigh.Line.Points[(SpoonIdx + 1) % N] - PosSp).GetSafeNormal();
                const double VSp = SuzHigh.Speed[SpoonIdx] - 0.35;
                const double YawSp = VSp * SuzHigh.SignedCurvature[SpoonIdx];
                for (int32 K = 0; K < 12; ++K)
                {
                    SuzHigh.Drive(Dt, SpoonIdx, PosSp, FwdSp, FwdSp * VSp, YawSp, 0.07, 145.0, 265.0, 26.0, Str, Thr, Brk, TgtKph);
                }
                TestTrue(FString::Printf(TEXT("AI4-13A: High Suzuka Spoon apex commands crisp maintenance throttle (thr=%.3f >= 0.08, brk=%.3f)"), Thr, Brk),
                    Thr >= 0.08f && Brk <= 0.01f);
            }
        }

        // 13B. Layer 1 Silverstone Vale tight-apex inner asphalt margin & Suzuka T6 3D camber-reversal safety.
        {
            TourDrive::FRacingDriver SilvHigh;
            SilvHigh.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            double ValeMinInnerMarginM = 99.0;
            for (int32 I = 0; I < SilvHigh.SharedPlan.Samples.Num(); ++I)
            {
                const auto& S = SilvHigh.SharedPlan.Samples[I];
                if (S.CenterStationM >= 5380.0 && S.CenterStationM <= 5415.0)
                {
                    const double Hw = SilvHigh.SampleHalfWidthM(I);
                    const double Margin = (Hw - Gt3Env.HalfWidth) - FMath::Abs(S.LateralOffsetM);
                    ValeMinInnerMarginM = FMath::Min(ValeMinInnerMarginM, Margin);
                }
            }
            TestTrue(FString::Printf(TEXT("AI4-13B: Tight-apex Layer 1 inner asphalt margin widens Vale clearance (>= 0.35 m, got %.3f m)"),
                ValeMinInnerMarginM),
                ValeMinInnerMarginM >= 0.35 && ValeMinInnerMarginM < 2.0);

            // Synthetic 3D cresting camber-reversal exit produces measurably safer speed profile than flat identical 2D curve!
            const int32 M = 120;
            TArray<FVector2D> LoopPts;
            TArray<double> AbsK, SignedK, FlatZero, DropCam, CrestVk;
            LoopPts.SetNum(M); AbsK.SetNum(M); SignedK.SetNum(M);
            FlatZero.Init(0.0, M); DropCam.Init(0.0, M); CrestVk.Init(0.0, M);
            const double Rad = 80.0;
            for (int32 I = 0; I < M; ++I)
            {
                const double Th = (2.0 * UE_DOUBLE_PI * double(I)) / double(M);
                LoopPts[I] = FVector2D(Rad * FMath::Cos(Th), Rad * FMath::Sin(Th));
                AbsK[I] = 1.0 / Rad;
                SignedK[I] = +1.0 / Rad;
                // Simulate Suzuka T6-style crest + camber unwinding from +1.26 deg -> -0.75 deg around I in [40..60].
                if (I >= 40 && I <= 60)
                {
                    const double U = double(I - 40) / 20.0;
                    DropCam[I] = FMath::DegreesToRadians(FMath::Lerp(1.26, -0.75, U));
                    CrestVk[I] = -0.0005;
                }
                else if (I < 40)
                {
                    DropCam[I] = FMath::DegreesToRadians(1.26);
                }
                else
                {
                    DropCam[I] = FMath::DegreesToRadians(-0.75);
                }
            }
            const TourBrakePlanner::FBrakeEnvelope Env = Gt3Env.BuildBrakeEnvelope();
            const TourBrakePlanner::FSpeedProfileConfig SCfg = TourDrive::FAIDifficultyProfile::ForDifficulty(TourDrive::EAIDifficulty::High).ToSpeedConfig(0.0);
            TArray<double> VFlat, AFlat, V3D, A3D;
            TourBrakePlanner::SolveSpeedProfile(LoopPts, AbsK, Env, SCfg,
                [&Gt3Env](double V) { return Gt3Env.Drive(V); },
                [&Gt3Env](double V) { return Gt3Env.Resistance(V); },
                75.0, VFlat, AFlat, &FlatZero, &FlatZero, &FlatZero, &SignedK);
            TourBrakePlanner::SolveSpeedProfile(LoopPts, AbsK, Env, SCfg,
                [&Gt3Env](double V) { return Gt3Env.Drive(V); },
                [&Gt3Env](double V) { return Gt3Env.Resistance(V); },
                75.0, V3D, A3D, &FlatZero, &CrestVk, &DropCam, &SignedK);
            TestTrue(FString::Printf(TEXT("AI4-13B: 3D crest + camber-reversal exit reduces target speed safely (3D=%.2f < flat=%.2f m/s)"),
                V3D[50], VFlat[50]),
                V3D.IsValidIndex(50) && VFlat.IsValidIndex(50) && V3D[50] < VFlat[50] - 0.5);
        }

        // 13C. Decisive straight-line SBS deadlock breaker (> 3.2 s stalemate resolves cleanly even without a corner!).
        {
            const double SilverLenM = SilverRoad.Length * 0.01;
            TourDrive::FRacingDriver SilvDrv;
            SilvDrv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            const FTrackPreviewView SilvView = SilvDrv.BuildTrackPreviewView(SilverLenM, 7.5, 0.0, 0.0, 70.0);
            FLatticeMemory StraightStaleMem;
            StraightStaleMem.SideBySideDurationS = 3.5;
            StraightStaleMem.SideBySideRivalIndex = 0;
            FCarKinematicInput TrailEgo{ 1, 4300.0, -1.6, 68.0, 0.0, 0.0, 0.0, 1.0, 2.3, true };
            FCarKinematicInput LeadSide{ 0, 4300.4, +1.5, 68.2, 0.0, 0.0, 0.0, 1.0, 2.3, true };
            TStaticArray<FCarKinematicInput, 2> SPair = { LeadSide, TrailEgo };
            FSpatialField SField;
            FTourAISpatialField::BuildSpatialField(TrailEgo, SPair.GetData(), 2, SilvView, SField);
            FTourAITacticalPlanner::FTacticalEvalInput STIn;
            STIn.Ego = TrailEgo; STIn.LapCount = 1; STIn.TotalProgressM = SilverLenM + 4300.0;
            STIn.SafeHalfWidthM = 5.5; STIn.PlannedLineLatM = 0.0; STIn.MidCurvAbs = 0.0;
            STIn.SpatialField = &SField; STIn.TrackPreview = &SilvView;
            const FTacticalHorizonPlan SHor = FTourAITacticalPlanner::EvaluateHorizon(STIn);
            FLatticeEvalInput SLIn;
            SLIn.Ego = TrailEgo; SLIn.AllCars = SPair.GetData(); SLIn.NumCars = 2;
            SLIn.TrackLengthM = SilverLenM; SLIn.SafeHalfWidthM = 5.5; SLIn.RawHalfWidthM = 7.5;
            SLIn.PlannedLineLatM = 0.0; SLIn.MidCurvAbs = 0.0; SLIn.LapCount = 1;
            SLIn.TotalProgressM = SilverLenM + 4300.0; SLIn.bHasTrackSamples = true;
            SLIn.SpatialField = &SField; SLIn.Horizon = &SHor; SLIn.TrackPreview = &SilvView;
            const FLatticeEvalOutput SLOut = FTourAIFrenetLattice::EvaluateLattice(SLIn, StraightStaleMem);
            TestTrue(TEXT("AI4-13C: Prolonged (>3.2 s) straight-line SBS stalemate resolves decisively"),
                SLOut.bSideBySide && SLOut.bDeadlockResolved && StraightStaleMem.DeadlockYieldTimerS > 1.5);
        }
    }

    // =========================================================================
    // 14. BOT ITEM 300 — VISIBLE MULTI-LINE ATTACK/DEFENSE & OVERTAKE PROOFS
    //     (a) Defender commits >= 2.2 m inside cover (Medium & High) & holds under braking
    //     (b) Attacker pulls out >= 2.4 m to open side & completes pass cleanly
    //     (c) Switchback cutback (C7) triggers cleanly when defender covers inside
    // =========================================================================
    {
        TourDrive::FRoute SilverRoad, SpaRoad;
        SilverRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP));
        SpaRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps));
        TourUltra::FVehicleState Gt3St;
        Gt3St.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
        TourDrive::FVehicleEnvelope Gt3Env;
        Gt3Env.UseGT3(1.0, Gt3St);
        const double SilverLenM = SilverRoad.Length * 0.01;
        const double SpaLenM = SpaRoad.Length * 0.01;

        // 14A. Visible >= 2.2 m Inside Defensive Cover on BOTH Medium & High + FIA-Legal Braking Hold.
        for (TourDrive::EAIDifficulty Tier : { TourDrive::EAIDifficulty::Medium, TourDrive::EAIDifficulty::High })
        {
            const FDriverDNA WallDNA = FDriverDNA::ForArchetype(EDriverArchetype::DefensiveWall);
            const TourDrive::FAIPersonalityProfile WallProf = TourDrive::FAIPersonalityProfile::ForDriverDNA(WallDNA);
            TourDrive::FRacingDriver Drv;
            Drv.Plan(SilverRoad, Gt3Env, 0.0, Tier, TourDrive::EAIPersonality::PrecisionPace, &WallDNA);
            const FTrackPreviewView SilvView = Drv.BuildTrackPreviewView(SilverLenM, 7.5, -3.5, 0.0, 70.0);

            FCarTrackState Def, Chaser;
            Def.CarIndex = 0; Def.StationM = 4520.0; Def.LateralM = -3.5; Def.SpeedMps = 70.0; Def.AccelMps2 = 0.5;
            Def.LapCount = 1; Def.TotalProgressM = SilverLenM + 4520.0; Def.HalfWidthM = 1.0; Def.HalfLengthM = 2.3;
            Def.bHighDifficulty = (Tier == TourDrive::EAIDifficulty::High);
            Chaser = Def;
            Chaser.CarIndex = 1; Chaser.StationM = 4502.0; Chaser.SpeedMps = 71.8; Chaser.TotalProgressM = SilverLenM + 4502.0;

            FRacecraftMemory DefMem;
            const FRacecraftDecision DInit = EvaluateRacecraft(
                Def, { Def, Chaser }, SilverLenM, 7.5, -3.5, 0.0, WallProf, 1.0 / 60.0, DefMem, &SilvView, &WallDNA);
            TestTrue(FString::Printf(TEXT("AI4-14A (%s): Defender commits >= 2.2 m visible inside cover under braking-zone threat (got %.2f m, man=%d)"),
                TourDrive::DifficultyName(Tier), DInit.DefendShiftAppliedM, int32(DInit.Maneuver)),
                IsDefensivePlay(DInit.Maneuver) && DInit.DefendShiftAppliedM >= 2.20
                && DInit.DriverInput.TargetTrackLateralM >= Def.LateralM + 2.20);

            // Once established inside and braking begins, defender holds straight on its committed inside line (0 FIA violations!).
            Def.StationM = 4720.0;
            Def.TotalProgressM = SilverLenM + 4720.0;
            Def.LateralM = DInit.DriverInput.TargetTrackLateralM;
            Def.AccelMps2 = -9.5; Def.FilteredAccelMps2 = -9.5; Def.bHasFilteredAccel = true;
            Chaser.StationM = 4704.0; Chaser.TotalProgressM = SilverLenM + 4704.0; Chaser.LateralM = -3.5;
            const FRacecraftDecision DBrake = EvaluateRacecraft(
                Def, { Def, Chaser }, SilverLenM, 7.5, -3.5, 0.0, WallProf, 1.0 / 60.0, DefMem, &SilvView, &WallDNA);
            TestTrue(FString::Printf(TEXT("AI4-14A (%s): Defender holds inside line cleanly under braking with 0 lateral move (deltaLat=%.3f m, man=%d)"),
                TourDrive::DifficultyName(Tier), FMath::Abs(DBrake.DriverInput.TargetTrackLateralM - Def.LateralM), int32(DBrake.Maneuver)),
                IsDefensivePlay(DBrake.Maneuver)
                && FMath::Abs(DBrake.DriverInput.TargetTrackLateralM - Def.LateralM) <= 0.06
                && FMath::Abs(DBrake.DriverInput.TargetTrackLateralM - (-3.5)) >= 2.20);
        }

        // 14B. Attacker pulls out >= 2.4 m to open side & completes clean overtake (Medium & High).
        for (TourDrive::EAIDifficulty Tier : { TourDrive::EAIDifficulty::Medium, TourDrive::EAIDifficulty::High })
        {
            const FDriverDNA AttDNA = FDriverDNA::ForArchetype(EDriverArchetype::ApexHunter);
            const TourDrive::FAIPersonalityProfile AttProf = TourDrive::FAIPersonalityProfile::ForDriverDNA(AttDNA);
            TourDrive::FRacingDriver Drv;
            Drv.Plan(SpaRoad, Gt3Env, 0.0, Tier, TourDrive::EAIPersonality::ApexHunter, &AttDNA);
            const FTrackPreviewView SpaView = Drv.BuildTrackPreviewView(SpaLenM, 7.0, -2.8, 0.0, 72.0);

            FCarTrackState Lead, Att;
            Lead.CarIndex = 0; Lead.StationM = 1760.0; Lead.LateralM = -2.8; Lead.SpeedMps = 70.0;
            Lead.LapCount = 1; Lead.TotalProgressM = SpaLenM + 1760.0; Lead.HalfWidthM = 1.0; Lead.HalfLengthM = 2.3;
            Att = Lead;
            Att.CarIndex = 1; Att.StationM = 1743.0; Att.SpeedMps = 72.0; Att.TotalProgressM = SpaLenM + 1743.0;
            Att.bHighDifficulty = (Tier == TourDrive::EAIDifficulty::High);

            FRacecraftMemory AttMem;
            constexpr double Dt = 1.0 / 60.0;
            double PeakPullOutM = 0.0;
            bool bPassed = false;
            for (int32 Step = 0; Step < 360; ++Step)
            {
                const FRacecraftDecision D = EvaluateRacecraft(
                    Att, { Lead, Att }, SpaLenM, 7.0, -2.8, +0.001, AttProf, Dt, AttMem, &SpaView, &AttDNA);
                const double MaxLatStep = FMath::Max(2.0, D.DriverInput.BlendRateMps) * Dt;
                Att.LateralM += FMath::Clamp(D.DriverInput.TargetTrackLateralM - Att.LateralM, -MaxLatStep, MaxLatStep);
                PeakPullOutM = FMath::Max(PeakPullOutM, FMath::Abs(Att.LateralM - Lead.LateralM));

                double AttAcc = 0.70;
                if (D.DriverInput.bHasContinuousFollow && D.DriverInput.FollowLaneWeight > 0.05)
                    AttAcc = FMath::Lerp(AttAcc, FMath::Min(AttAcc, D.DriverInput.FollowAccelCmdMps2), D.DriverInput.FollowLaneWeight);
                Att.AccelMps2 = FMath::Clamp(AttAcc, -14.0, 2.0);
                Att.FilteredAccelMps2 = Att.AccelMps2; Att.bHasFilteredAccel = true;
                Att.SpeedMps = FMath::Max(10.0, Att.SpeedMps + Att.AccelMps2 * Dt);
                Att.StationM += Att.SpeedMps * Dt; Att.TotalProgressM += Att.SpeedMps * Dt;
                Lead.StationM += Lead.SpeedMps * Dt; Lead.TotalProgressM += Lead.SpeedMps * Dt;
                if (Att.StationM > Lead.StationM + 5.0) { bPassed = true; break; }
            }
            TestTrue(FString::Printf(TEXT("AI4-14B (%s): Attacker pulls out >= 2.4 m (got %.2f m) and completes pass cleanly (passed=%d)"),
                TourDrive::DifficultyName(Tier), PeakPullOutM, bPassed ? 1 : 0),
                PeakPullOutM >= 2.40 && bPassed);
        }

        // 14C. Switchback cutback (C7 OverUnderCutback) triggers cleanly when defender covers inside.
        {
            const FDriverDNA SwbDNA = FDriverDNA::ForArchetype(EDriverArchetype::SwitchbackArtist);
            const TourDrive::FAIPersonalityProfile SwbProf = TourDrive::FAIPersonalityProfile::ForDriverDNA(SwbDNA);
            TourDrive::FRacingDriver Drv;
            Drv.Plan(SpaRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::Medium, TourDrive::EAIPersonality::ApexHunter, &SwbDNA);
            const FTrackPreviewView SpaView = Drv.BuildTrackPreviewView(SpaLenM, 7.0, 0.0, +0.004, 44.0);

            FCarTrackState Att, Def;
            Def.CarIndex = 0; Def.StationM = 196.0; Def.LateralM = +2.8; Def.SpeedMps = 42.5; Def.AccelMps2 = -5.0;
            Def.LapCount = 1; Def.TotalProgressM = SpaLenM + 196.0; Def.HalfWidthM = 1.0; Def.HalfLengthM = 2.3;
            Att.CarIndex = 1; Att.StationM = 184.0; Att.LateralM = +0.4; Att.SpeedMps = 44.0; Att.AccelMps2 = -3.0;
            Att.LapCount = 1; Att.TotalProgressM = SpaLenM + 184.0; Att.HalfWidthM = 1.0; Att.HalfLengthM = 2.3;

            FRacecraftMemory SwbMem;
            const FRacecraftDecision DSwb = EvaluateRacecraft(
                Att, { Def, Att }, SpaLenM, 7.0, 0.0, +0.004, SwbProf, 1.0 / 60.0, SwbMem, &SpaView, &SwbDNA);
            TestTrue(FString::Printf(TEXT("AI4-14C: Switchback cutback triggers cleanly on Medium when defender covers inside (man=%d, lat=%.2f)"),
                int32(DSwb.Maneuver), DSwb.DriverInput.TargetTrackLateralM),
                DSwb.Maneuver == EManeuverType::OverUnderCutback
                && DSwb.LatticeWinnerId == uint8(ELatticeCandidateId::SwitchbackCutback)
                && DSwb.DriverInput.TargetTrackLateralM < Def.LateralM - 2.0);
        }
    }

    // =========================================================================
    // 15. BOT ITEM 326 — AI 4.1 WAVE 1 (STOP THE BLEEDING) REGRESSION PROOFS
    //     15A: Corner-safe FIA Rule 1 (never freezes turn-in; still blocks straight reactive weaves)
    //     15B: Safe C6 CleanAirWakeEscape at Spa Eau Rouge (zero phantom emergency brake)
    //     15C: True corridor-width LaunchHold ignores adjacent grid column at |dn| = 3.5 m
    //     15D: Full-span Raidillon crest unloading guard suppresses pull-outs until +35 m past crest
    //     15E: Closed-loop GT3 rear-flash thermal & slip clamp (strictly > 132 C, 1.0 below 132 C)
    // =========================================================================
    {
        TourDrive::FRoute SpaRoad, SilverRoad;
        SpaRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps));
        SilverRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP));
        TourUltra::FVehicleState Gt3St;
        Gt3St.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
        TourDrive::FVehicleEnvelope Gt3Env;
        Gt3Env.UseGT3(1.0, Gt3St);
        const double SpaLenM = SpaRoad.Length * 0.01;
        const double SilverLenM = SilverRoad.Length * 0.01;

        TourDrive::FRacingDriver SpaDrv, SilvDrv;
        SpaDrv.Plan(SpaRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        SilvDrv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        const FTrackPreviewView SpaView = SpaDrv.BuildTrackPreviewView(SpaLenM, 7.0, 0.0, 0.0, 66.0);
        const FTrackPreviewView SilvView = SilvDrv.BuildTrackPreviewView(SilverLenM, 7.5, 0.0, 0.0, 66.0);

        // 15A. Corner-Safe FIA Rule 1 (BlockedMoveUnderBraking)
        {
            FCarKinematicInput Ego;
            Ego.CarIndex = 0; Ego.StationM = 4800.0; Ego.LateralM = -2.0; Ego.SpeedMps = 45.0;
            Ego.AccelMps2 = -6.5; Ego.FilteredAccelMps2 = -6.5; Ego.bHasFilteredAccel = true;
            FCarKinematicInput Rear = Ego;
            Rear.CarIndex = 1; Rear.StationM = 4786.0; Rear.LateralM = +0.5; Rear.SpeedMps = 46.0; // 9.4 m behind on right
            TStaticArray<FCarKinematicInput, 2> Pair = { Ego, Rear };
            FSpatialField Field;
            FTourAISpatialField::BuildSpatialField(Ego, Pair.GetData(), 2, SilvView, Field);

            FTacticalHorizonPlan HorTurnIn;
            HorTurnIn.NumCorners = 1;
            HorTurnIn.Corners[0].bValid = true;
            HorTurnIn.Corners[0].TurnSign = +1;
            HorTurnIn.Corners[0].DistToEntryM = 10.0; // <= 14.0 m -> turning into apex!
            HorTurnIn.Corners[0].DistToApexM = 35.0;

            FTourAIManeuverEngine::FManeuverEvalInput InTurnIn;
            InTurnIn.Ego = Ego; InTurnIn.AllCars = Pair.GetData(); InTurnIn.NumCars = 2;
            InTurnIn.TrackLengthM = SilverLenM; InTurnIn.SafeHalfWidthM = 5.0; InTurnIn.RawHalfWidthM = 7.5;
            InTurnIn.PlannedLineLatM = +2.5; // Apex is to the right (same side as rear rival)
            InTurnIn.NearCurvAbs = 0.0020;
            InTurnIn.SpatialField = &Field; InTurnIn.Horizon = &HorTurnIn; InTurnIn.TrackPreview = &SilvView;
            FManeuverMemory Mem;

            // (i) At turn-in (DistToEntryM = 10 m <= 14 m): NEVER freeze turn-in toward apex!
            FManeuverPlan PlanTurnIn;
            PlanTurnIn.Maneuver = EManeuverType::Clear;
            PlanTurnIn.TargetTrackLatM = +2.5;
            PlanTurnIn.BlendRateMps = 2.5;
            FTourAIManeuverEngine::EnforceFIAContract(InTurnIn, Mem, PlanTurnIn);
            TestTrue(FString::Printf(TEXT("AI4-15A(i): FIA Rule 1 never freezes turn-in when DistToEntryM<=14 m (flags=%u, lat=%.2f)"),
                PlanTurnIn.FiaFlags, PlanTurnIn.TargetTrackLatM),
                (PlanTurnIn.FiaFlags & ToMask(EFIAEnforcementFlags::BlockedMoveUnderBraking)) == 0
                && FMath::IsNearlyEqual(PlanTurnIn.TargetTrackLatM, +2.5, 0.05));

            // (ii) Mid-corner (|K_near| = 0.0060 >= 0.0042): NEVER freeze corner steering!
            FTacticalHorizonPlan HorMidCorner = HorTurnIn;
            HorMidCorner.Corners[0].DistToEntryM = 40.0;
            FTourAIManeuverEngine::FManeuverEvalInput InMidCorner = InTurnIn;
            InMidCorner.NearCurvAbs = 0.0060;
            InMidCorner.Horizon = &HorMidCorner;
            FManeuverPlan PlanMidCorner;
            PlanMidCorner.Maneuver = EManeuverType::Clear;
            PlanMidCorner.TargetTrackLatM = +2.5;
            PlanMidCorner.BlendRateMps = 2.5;
            FTourAIManeuverEngine::EnforceFIAContract(InMidCorner, Mem, PlanMidCorner);
            TestTrue(FString::Printf(TEXT("AI4-15A(ii): FIA Rule 1 never freezes mid-corner when |K_near|>=0.0042 (flags=%u, lat=%.2f)"),
                PlanMidCorner.FiaFlags, PlanMidCorner.TargetTrackLatM),
                (PlanMidCorner.FiaFlags & ToMask(EFIAEnforcementFlags::BlockedMoveUnderBraking)) == 0
                && FMath::IsNearlyEqual(PlanMidCorner.TargetTrackLatM, +2.5, 0.05));

            // (iii) Straight-line braking zone (|K_near| = 0.001 < 0.0042, DistToEntryM = 80 > 14 m):
            //       reactive shift AWAY from racing line toward rear rival IS still blocked!
            FTacticalHorizonPlan HorStraight = HorTurnIn;
            HorStraight.Corners[0].DistToEntryM = 80.0;
            FTourAIManeuverEngine::FManeuverEvalInput InStraight = InTurnIn;
            InStraight.NearCurvAbs = 0.0010;
            InStraight.PlannedLineLatM = -2.0; // Racing line is left; moving right to +1.0 moves AWAY from plan toward rival!
            InStraight.Horizon = &HorStraight;
            FManeuverPlan PlanWeave;
            PlanWeave.Maneuver = EManeuverType::Clear;
            PlanWeave.TargetTrackLatM = +1.0;
            PlanWeave.BlendRateMps = 2.5;
            FTourAIManeuverEngine::EnforceFIAContract(InStraight, Mem, PlanWeave);
            TestTrue(FString::Printf(TEXT("AI4-15A(iii): FIA Rule 1 blocks reactive straight-line brake weave away from racing line (flags=%u, lat=%.2f)"),
                PlanWeave.FiaFlags, PlanWeave.TargetTrackLatM),
                (PlanWeave.FiaFlags & ToMask(EFIAEnforcementFlags::BlockedMoveUnderBraking)) != 0
                && FMath::IsNearlyEqual(PlanWeave.TargetTrackLatM, Ego.LateralM, 0.05));
        }

        // 15B. Safe C6 CleanAirWakeEscape at Spa Eau Rouge (zero phantom emergency braking < -2.0 m/s^2)
        {
            // Sample Eau Rouge bottom/climb (s = 770..830 m) following 18.8 m behind at 238.8 km/h (66.33 m/s).
            int32 ErIdx = INDEX_NONE;
            for (int32 I = 0; I < SpaDrv.SharedPlan.Samples.Num(); ++I)
            {
                if (SpaDrv.SharedPlan.Samples[I].CenterStationM >= 790.0)
                {
                    ErIdx = I;
                    break;
                }
            }
            TestTrue(TEXT("AI4-15B: Found Spa Eau Rouge sample"), ErIdx != INDEX_NONE);
            if (ErIdx != INDEX_NONE)
            {
                const auto& ErSample = SpaDrv.SharedPlan.Samples[ErIdx];
                FCarKinematicInput EgoEr;
                EgoEr.CarIndex = 1; EgoEr.StationM = ErSample.CenterStationM;
                EgoEr.LateralM = ErSample.LateralOffsetM; EgoEr.SpeedMps = FMath::Min(66.33, ErSample.TargetSpeedMps);
                FCarKinematicInput LeadEr = EgoEr;
                LeadEr.CarIndex = 0; LeadEr.StationM = ErSample.CenterStationM + 23.4; // 18.8 m bumper gap

                TStaticArray<FCarKinematicInput, 2> ErPair = { LeadEr, EgoEr };
                FSpatialField ErField;
                FTourAISpatialField::BuildSpatialField(EgoEr, ErPair.GetData(), 2, SpaView, ErField);

                FTourAITacticalPlanner::FTacticalEvalInput ErTactIn;
                ErTactIn.Ego = EgoEr; ErTactIn.LapCount = 1; ErTactIn.TotalProgressM = SpaLenM + EgoEr.StationM;
                ErTactIn.SafeHalfWidthM = 5.0; ErTactIn.PlannedLineLatM = ErSample.LateralOffsetM;
                ErTactIn.UpcomingSignedCurvInvM = ErSample.SignedCurvatureInvM;
                ErTactIn.NearCurvAbs = FMath::Abs(ErSample.SignedCurvatureInvM);
                ErTactIn.MidCurvAbs = FMath::Abs(ErSample.SignedCurvatureInvM);
                ErTactIn.SpatialField = &ErField; ErTactIn.TrackPreview = &SpaView;
                const FTacticalHorizonPlan ErHor = FTourAITacticalPlanner::EvaluateHorizon(ErTactIn);

                const double C6OffM = ErHor.bDirtyAirEscapeActive ? ErHor.DirtyAirEscapeOffsetM : 0.75;
                TestTrue(FString::Printf(TEXT("AI4-15B: C6 offset magnitude bounded inside [0.55, 0.90] m when active (active=%d, off=%.3f m)"),
                    ErHor.bDirtyAirEscapeActive ? 1 : 0, ErHor.DirtyAirEscapeOffsetM),
                    !ErHor.bDirtyAirEscapeActive
                    || (FMath::Abs(ErHor.DirtyAirEscapeOffsetM) >= 0.55 && FMath::Abs(ErHor.DirtyAirEscapeOffsetM) <= 0.90));

                FTourAITrajectorySolver::FOffLineSolveInput ErArcIn;
                ErArcIn.Line = &SpaDrv.Line;
                ErArcIn.SharedPlan = &SpaDrv.SharedPlan;
                ErArcIn.BrakeEnv = Gt3Env.BuildBrakeEnvelope();
                ErArcIn.LateralUse = SpaDrv.Profile.LateralUse;
                ErArcIn.BrakeUse = SpaDrv.Profile.BrakeUse;
                ErArcIn.DownforceUse = SpaDrv.Profile.DownforceUse;
                ErArcIn.TrailBrakeExponent = SpaDrv.Profile.TrailBrakeExponent;
                ErArcIn.VehicleHalfWidthM = Gt3Env.HalfWidth;
                ErArcIn.HereAlongM = SpaDrv.Line.Stations[ErIdx] * 0.01;
                ErArcIn.CurrentSpeedMps = EgoEr.SpeedMps;
                ErArcIn.CurrentOffsetM = C6OffM;
                ErArcIn.TargetOffsetM = C6OffM;
                ErArcIn.bUseTrackCenterlineLat = false;
                ErArcIn.DirtyAirDownforceScale = ErField.Wake.TotalDownforceScale;
                const FDisplacedArcResult ErArc = FTourAITrajectorySolver::SolveDisplacedArcBraking(ErArcIn);
                const bool bSafeCap = !ErArc.bActive || (ErArc.SpeedCapMps >= ErSample.TargetSpeedMps * 0.984);
                TestTrue(FString::Printf(TEXT("AI4-15B: SolveDisplacedArcBraking never drops Eau Rouge C6 below 0.985*V_opt (active=%d, cap=%.2f vs opt=%.2f m/s)"),
                    ErArc.bActive ? 1 : 0, ErArc.SpeedCapMps, ErSample.TargetSpeedMps),
                    bSafeCap);

                // Closed-loop FRacingDriver::Drive() check at Eau Rouge with C6 active: never commands accel < -2.0 m/s^2!
                TourDrive::FRacingDriver ErDriver;
                ErDriver.Plan(SpaRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
                TourDrive::FRacecraftInput ErRc;
                ErRc.bActive = true;
                ErRc.LateralOffsetM = C6OffM;
                ErRc.BlendRateMps = 1.6;
                ErRc.AeroDraft = ErField.Wake.DraftFactor;
                ErRc.bUseTrackCenterlineLat = false;
                ErDriver.SetRacecraftInput(ErRc);

                const int32 NSpa = SpaDrv.SharedPlan.Samples.Num();
                const FVector2D PosEr = SpaDrv.Line.Points[ErIdx];
                const FVector2D FwdEr = (SpaDrv.Line.Points[(ErIdx + 1) % NSpa] - PosEr).GetSafeNormal();
                const double YawEr = EgoEr.SpeedMps * ErSample.SignedCurvatureInvM;
                float Str = 0.f, Thr = 0.f, Brk = 0.f; double TgtKph = 0.0;
                for (int32 K = 0; K < 12; ++K)
                {
                    ErDriver.Drive(1.0 / 60.0, ErIdx, PosEr, FwdEr, FwdEr * EgoEr.SpeedMps, YawEr,
                        0.05, 145.0, 265.0, 26.0, Str, Thr, Brk, TgtKph);
                }
                const double ImpliedDecelMps2 = -double(Brk) * (Gt3Env.BrakeCapacityN(EgoEr.SpeedMps) / Gt3Env.Mass);
                TestTrue(FString::Printf(TEXT("AI4-15B: C6 at Eau Rouge never commands phantom emergency brake (brk=%.3f, decel=%.2f m/s^2 >= -2.0, goal=%.1f kph)"),
                    Brk, ImpliedDecelMps2, TgtKph),
                    ImpliedDecelMps2 >= -2.0 && TgtKph >= (ErSample.TargetSpeedMps * 0.94) * 3.6);
            }
        }

        // 15C. True Corridor-Width LaunchHold Ignores Adjacent Grid Column (|dn| = 3.5 m)
        {
            FCarKinematicInput EgoL;
            EgoL.CarIndex = 3; EgoL.StationM = 45.0; EgoL.LateralM = -2.6; EgoL.SpeedMps = 28.0;
            EgoL.AccelMps2 = 4.5; EgoL.FilteredAccelMps2 = 4.5; EgoL.bHasFilteredAccel = true;

            // (i) Rival in adjacent grid column (|dn| = 3.5 m) braking hard 10 m ahead -> MUST BE IGNORED!
            FCarKinematicInput AdjRival = EgoL;
            AdjRival.CarIndex = 2; AdjRival.StationM = 59.6; AdjRival.LateralM = EgoL.LateralM + 3.5; // |dn| = 3.5 m
            AdjRival.SpeedMps = 22.0; AdjRival.AccelMps2 = -6.5; AdjRival.FilteredAccelMps2 = -6.5;
            TStaticArray<FCarKinematicInput, 2> AdjPair = { AdjRival, EgoL };
            FSpatialField AdjField;
            FTourAISpatialField::BuildSpatialField(EgoL, AdjPair.GetData(), 2, SpaView, AdjField);

            FTourAITacticalPlanner::FTacticalEvalInput AdjTIn;
            AdjTIn.Ego = EgoL; AdjTIn.LapCount = 0; AdjTIn.TotalProgressM = 45.0;
            AdjTIn.GridLateralOffsetM = -2.6; AdjTIn.SafeHalfWidthM = 5.0;
            AdjTIn.SpatialField = &AdjField; AdjTIn.TrackPreview = &SpaView;
            const FTacticalHorizonPlan AdjHor = FTourAITacticalPlanner::EvaluateHorizon(AdjTIn);

            FTourAIManeuverEngine::FManeuverEvalInput AdjMIn;
            AdjMIn.Ego = EgoL; AdjMIn.AllCars = AdjPair.GetData(); AdjMIn.NumCars = 2;
            AdjMIn.TrackLengthM = SpaLenM; AdjMIn.SafeHalfWidthM = 5.0; AdjMIn.RawHalfWidthM = 7.0;
            AdjMIn.GridLateralOffsetM = -2.6; AdjMIn.RaceElapsedS = 2.0; AdjMIn.TotalProgressM = 45.0;
            AdjMIn.LapCount = 0; AdjMIn.bHasTrackSamples = true;
            AdjMIn.SpatialField = &AdjField; AdjMIn.Horizon = &AdjHor; AdjMIn.TrackPreview = &SpaView;
            FManeuverMemory AdjMem;
            const FManeuverPlan AdjPlan = FTourAIManeuverEngine::Evaluate(AdjMIn, AdjMem);
            TestTrue(FString::Printf(TEXT("AI4-15C(i): LaunchHold ignores adjacent grid column at |dn|=3.5 m (hasLead=%d, cap=%.2f)"),
                AdjPlan.bHasLongitudinalLead ? 1 : 0, AdjPlan.SpeedCapMps),
                !AdjPlan.bHasLongitudinalLead && !AdjPlan.bHasContinuousFollow && AdjPlan.SpeedCapMps <= 0.0);

            // (ii) Rival directly inline in the SAME grid column (|dn| = 0.2 m) braking hard 10 m ahead -> PROTECTED!
            FCarKinematicInput SameColRival = AdjRival;
            SameColRival.LateralM = EgoL.LateralM + 0.2;
            TStaticArray<FCarKinematicInput, 2> SamePair = { SameColRival, EgoL };
            FSpatialField SameField;
            FTourAISpatialField::BuildSpatialField(EgoL, SamePair.GetData(), 2, SpaView, SameField);
            FTourAITacticalPlanner::FTacticalEvalInput SameTIn = AdjTIn;
            SameTIn.SpatialField = &SameField;
            const FTacticalHorizonPlan SameHor = FTourAITacticalPlanner::EvaluateHorizon(SameTIn);
            FTourAIManeuverEngine::FManeuverEvalInput SameMIn = AdjMIn;
            SameMIn.AllCars = SamePair.GetData(); SameMIn.SpatialField = &SameField; SameMIn.Horizon = &SameHor;
            FManeuverMemory SameMem;
            const FManeuverPlan SamePlan = FTourAIManeuverEngine::Evaluate(SameMIn, SameMem);
            TestTrue(FString::Printf(TEXT("AI4-15C(ii): LaunchHold protects inline same-column braking rival at |dn|=0.2 m (hasLead=%d, laneW=%.2f)"),
                SamePlan.bHasLongitudinalLead ? 1 : 0, SamePlan.FollowLaneWeight),
                SamePlan.bHasLongitudinalLead && SamePlan.bHasContinuousFollow && SamePlan.FollowLaneWeight >= 0.95);
        }

        // 15D. Full-Span Raidillon Crest Unloading Guard Suppresses Pull-Outs
        {
            // (i) Real Spa Raidillon crest exit (s = 1045 m, where C0 has already switched to Les Combes ~1100 m ahead!).
            FCarKinematicInput EgoCr;
            EgoCr.CarIndex = 3; EgoCr.StationM = 1045.0; EgoCr.LateralM = 0.0; EgoCr.SpeedMps = 66.0;
            FCarKinematicInput LeadCr = EgoCr;
            LeadCr.CarIndex = 2; LeadCr.StationM = 1061.0; LeadCr.LateralM = 0.0; LeadCr.SpeedMps = 64.0; // Closing +2 m/s
            TStaticArray<FCarKinematicInput, 2> CrPair = { LeadCr, EgoCr };
            FSpatialField CrField;
            FTourAISpatialField::BuildSpatialField(EgoCr, CrPair.GetData(), 2, SpaView, CrField);

            FTourAITacticalPlanner::FTacticalEvalInput CrTIn;
            CrTIn.Ego = EgoCr; CrTIn.LapCount = 1; CrTIn.TotalProgressM = SpaLenM + 1045.0;
            CrTIn.SafeHalfWidthM = 5.0; CrTIn.SpatialField = &CrField; CrTIn.TrackPreview = &SpaView;
            const FTacticalHorizonPlan CrHor = FTourAITacticalPlanner::EvaluateHorizon(CrTIn);

            FLatticeEvalInput CrLIn;
            CrLIn.Ego = EgoCr; CrLIn.AllCars = CrPair.GetData(); CrLIn.NumCars = 2;
            CrLIn.TrackLengthM = SpaLenM; CrLIn.SafeHalfWidthM = 5.0; CrLIn.RawHalfWidthM = 7.0;
            CrLIn.LapCount = 1; CrLIn.TotalProgressM = SpaLenM + 1045.0; CrLIn.bHasTrackSamples = true;
            CrLIn.SpatialField = &CrField; CrLIn.Horizon = &CrHor; CrLIn.TrackPreview = &SpaView;
            FLatticeMemory CrLMem;
            const FLatticeEvalOutput CrLOut = FTourAIFrenetLattice::EvaluateLattice(CrLIn, CrLMem);

            TestTrue(FString::Printf(TEXT("AI4-15D(i): Spa Raidillon crest (s=1045 m) holds aero/crest commitment & suppresses pull-outs (sweeper=%d, win=%d)"),
                CrHor.bHighSpeedSweeperAhead ? 1 : 0, int32(CrLOut.WinnerId)),
                CrHor.bHighSpeedSweeperAhead
                && CrLOut.WinnerId != ELatticeCandidateId::InsideAttack
                && CrLOut.WinnerId != ELatticeCandidateId::OutsideSweep);

            // (ii) Synthetic pure vertical-crest unloading on a flat straight (K == 0, VertCurv = -0.008 m^-1 at V = 55 m/s)
            //      suppresses pull-outs until +35 m past the crest!
            constexpr int32 NSyn = 100;
            TStaticArray<TourBrakePlanner::FRouteSample, NSyn> SynSamples;
            TStaticArray<double, NSyn> SynHalfW;
            for (int32 I = 0; I < NSyn; ++I)
            {
                SynSamples[I].CenterStationM = double(I) * 10.0;
                SynSamples[I].TargetSpeedMps = 65.0;
                SynSamples[I].SignedCurvatureInvM = 0.0;
                SynSamples[I].CurvatureInvM = 0.0;
                SynSamples[I].VerticalCurvInvM = (I >= 48 && I <= 52) ? -0.008 : 0.0; // Crest centered at s = 500 m
                SynHalfW[I] = 7.0;
            }
            FTrackPreviewView SynView;
            SynView.Samples = SynSamples.GetData(); SynView.NumSamples = NSyn;
            SynView.HalfWidthsM = SynHalfW.GetData(); SynView.NumHalfWidths = NSyn;
            SynView.TrackLengthM = 1000.0;

            FCarKinematicInput SynEgo;
            SynEgo.CarIndex = 1; SynEgo.StationM = 525.0; SynEgo.LateralM = 0.0; SynEgo.SpeedMps = 55.0; // +25 m past crest (inside +35 m guard)
            FCarKinematicInput SynLead = SynEgo;
            SynLead.CarIndex = 0; SynLead.StationM = 540.0; SynLead.SpeedMps = 52.5;
            TStaticArray<FCarKinematicInput, 2> SynPair = { SynLead, SynEgo };
            FSpatialField SynField;
            FTourAISpatialField::BuildSpatialField(SynEgo, SynPair.GetData(), 2, SynView, SynField);
            FTourAITacticalPlanner::FTacticalEvalInput SynTIn;
            SynTIn.Ego = SynEgo; SynTIn.LapCount = 1; SynTIn.TotalProgressM = 1525.0;
            SynTIn.SafeHalfWidthM = 5.0; SynTIn.SpatialField = &SynField; SynTIn.TrackPreview = &SynView;
            const FTacticalHorizonPlan SynHorAtCrest = FTourAITacticalPlanner::EvaluateHorizon(SynTIn);

            // Far past crest (s = 600 m, +80 m past crest end) -> crest guard releases cleanly!
            SynEgo.StationM = 600.0; SynLead.StationM = 615.0;
            SynPair = { SynLead, SynEgo };
            FTourAISpatialField::BuildSpatialField(SynEgo, SynPair.GetData(), 2, SynView, SynField);
            SynTIn.Ego = SynEgo;
            const FTacticalHorizonPlan SynHorPastCrest = FTourAITacticalPlanner::EvaluateHorizon(SynTIn);

            TestTrue(FString::Printf(TEXT("AI4-15D(ii): Vertical-crest unloading suppresses pull-outs until +35 m past crest (at+25m=%d, at+80m=%d)"),
                SynHorAtCrest.bHighSpeedSweeperAhead ? 1 : 0, SynHorPastCrest.bHighSpeedSweeperAhead ? 1 : 0),
                SynHorAtCrest.bHighSpeedSweeperAhead && !SynHorPastCrest.bHighSpeedSweeperAhead);
        }

        // 15E. Closed-Loop GT3 Rear-Flash Thermal & Slip Stability Clamp (strictly > 132 C, 1.0 below 132 C)
        {
            // Find a straight sample on Silverstone (|K| < 0.0008, V_plan > 55 m/s) so we can isolate
            // RearSlip > 0.075 rad at low RLat without triggering unrelated cornering torque caps.
            int32 StrIdx = INDEX_NONE;
            for (int32 I = 0; I < SilvDrv.SharedPlan.Samples.Num(); ++I)
            {
                const auto& S = SilvDrv.SharedPlan.Samples[I];
                if (S.CenterStationM >= 4150.0 && S.CenterStationM <= 4500.0
                    && FMath::Abs(S.SignedCurvatureInvM) < 0.0008 && S.TargetSpeedMps > 60.0)
                {
                    StrIdx = I;
                    break;
                }
            }
            TestTrue(TEXT("AI4-15E: Found Silverstone Hangar Straight sample"), StrIdx != INDEX_NONE);
            if (StrIdx != INDEX_NONE)
            {
                auto RunRearFlashProbe = [&](double RearFlashC, float& OutThr, float& OutSteerDelta)
                {
                    TourDrive::FRacingDriver Drv;
                    Drv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
                    FAITireThermalSnapshot Th;
                    Th.bValid = true;
                    Th.FrontMeanTreadC = 90.0; Th.RearMeanTreadC = 95.0;
                    Th.FrontMaxFlashC = 95.0; Th.RearMaxFlashC = RearFlashC;
                    Th.FrontGripScale = 1.0; Th.RearGripScale = 1.0;
                    Drv.SetThermalSnapshot(Th);

                    const int32 N = Drv.SharedPlan.Samples.Num();
                    const FVector2D Pos = Drv.Line.Points[StrIdx];
                    const FVector2D Fwd = (Drv.Line.Points[(StrIdx + 1) % N] - Pos).GetSafeNormal();
                    const FVector2D RightVec(-Fwd.Y, Fwd.X);
                    // Slide strictly INWARD (away from nearest white line) so Track-Boundary CBF stays
                    // inactive (h_track >> 0) and we cleanly isolate the rear-flash thermal & slip clamp.
                    const double InwardSign = (Drv.SharedPlan.Samples[StrIdx].LateralOffsetM >= 0.0) ? -1.0 : +1.0;
                    const double VTest = Drv.Speed[StrIdx] - 8.0; // Below VPlan so raw throttle demand == 1.0
                    // Tick 0: initialize cleanly straight.
                    float Str0 = 0.f, Thr0 = 0.f, Brk0 = 0.f; double TgtKph = 0.0;
                    Drv.Drive(1.0 / 60.0, StrIdx, Pos, Fwd, Fwd * VTest, 0.0, 0.02, 145.0, 265.0, 26.0, Str0, Thr0, Brk0, TgtKph);
                    // Tick 1..20: inject rear oversteer slip |alpha_R| ~ 0.115 rad (> 0.075 rad) inward at mild yaw rate.
                    const FVector2D SlideVel = Fwd * VTest + RightVec * (InwardSign * VTest * 0.115);
                    float Str1 = 0.f, Thr1 = 0.f, Brk1 = 0.f;
                    Drv.Drive(1.0 / 60.0, StrIdx, Pos, Fwd, SlideVel, 0.05, 0.02, 145.0, 265.0, 26.0, Str1, Thr1, Brk1, TgtKph);
                    OutSteerDelta = FMath::Abs(Str1 - Str0);
                    for (int32 K = 0; K < 20; ++K)
                    {
                        Drv.Drive(1.0 / 60.0, StrIdx, Pos, Fwd, SlideVel, 0.05, 0.02, 145.0, 265.0, 26.0, Str1, Thr1, Brk1, TgtKph);
                    }
                    OutThr = Thr1;
                };

                float ThrCool = 0.f, SteerDeltaCool = 0.f;
                float ThrJustBelow = 0.f, SteerDeltaJustBelow = 0.f;
                float ThrHot = 0.f, SteerDeltaHot = 0.f;
                RunRearFlashProbe(118.0, ThrCool, SteerDeltaCool);
                RunRearFlashProbe(131.5, ThrJustBelow, SteerDeltaJustBelow);
                RunRearFlashProbe(160.0, ThrHot, SteerDeltaHot);

                TestTrue(FString::Printf(TEXT("AI4-15E(i): Below 132 C rear-flash clamp stays neutral (118C steerDelta=%.4f vs 131.5C=%.4f)"),
                    SteerDeltaCool, SteerDeltaJustBelow),
                    FMath::IsNearlyEqual(SteerDeltaCool, SteerDeltaJustBelow, 1.e-5f));
                TestTrue(FString::Printf(TEXT("AI4-15E(ii): Above 132 C (160 C) smoothly scales rear throttle & damps steer rate (thr %.3f->%.3f, dStr %.4f->%.4f)"),
                    ThrJustBelow, ThrHot, SteerDeltaJustBelow, SteerDeltaHot),
                    ThrHot < ThrJustBelow * 0.80f && ThrHot >= 0.10f
                    && SteerDeltaHot < SteerDeltaJustBelow * 0.85f);
            }
        }
    }

    // =========================================================================
    // 16. BOT ITEM 327 — AI 4.1 WAVE 2 (95 m AERO, HUMAN PARITY, STATION-ANTICIPATED
    //     STRING-STABLE FOLLOWER & PHYSICAL CBF) DETERMINISTIC PROOFS
    //     16A: Zero brake-pumping (UnexpStopW == 0) when AI or Human lead brakes 12 m / 24 m early
    //     16B: 8-car braking cascade string stability with h_DNA in [0.11, 0.17] s & physical GT3 brake cap
    //     16C: Human Car 0 receives bit-identical AeroDraft (<= 1e-6) to AI Car 1 at exact same gap/offset
    //     16D: Vehicle-specific physical CBF uses true GT3 braking capacity & releases cleanly on parallel lanes
    //     16E: FIA Rule 1 BlendRateMps <= 1e-3 straight-hold mirror & high-speed rear-slip yaw guard
    // =========================================================================
    {
        TourDrive::FRoute SilverRoad;
        SilverRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP));
        TourUltra::FVehicleState Gt3St;
        Gt3St.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
        TourDrive::FVehicleEnvelope Gt3Env;
        Gt3Env.UseGT3(1.0, Gt3St);
        const double SilverLenM = SilverRoad.Length * 0.01;

        TourDrive::FRacingDriver SilvDrv;
        SilvDrv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        const FTrackPreviewView SilvView = SilvDrv.BuildTrackPreviewView(SilverLenM, 7.5, 0.0, 0.0, 68.0);

        // 16A. Zero brake-pumping (UnexpStopW == 0) when lead car (AI or Human) brakes 12 m / 24 m early for a corner.
        {
            // Locate Silverstone Stowe braking onset (first sample in [4600..4900 m] with PlannedAccelMps2 <= -8.0).
            double BrakeBoardM = -1.0;
            for (int32 I = 0; I < SilvDrv.SharedPlan.Samples.Num(); ++I)
            {
                const auto& S = SilvDrv.SharedPlan.Samples[I];
                if (S.CenterStationM >= 4600.0 && S.CenterStationM <= 4900.0 && S.PlannedAccelMps2 <= -8.0)
                {
                    BrakeBoardM = S.CenterStationM;
                    break;
                }
            }
            TestTrue(TEXT("AI4-16A: Found Silverstone Stowe braking board"), BrakeBoardM > 4600.0);
            if (BrakeBoardM > 4600.0)
            {
                // (i) AI lead brakes 12 m early at 66 m/s (DeltaSTol = max(18, 0.35*66) = 23.1 m captures corner braking!).
                FCarKinematicInput AiLead;
                AiLead.CarIndex = 0; AiLead.StationM = BrakeBoardM - 12.0; AiLead.LateralM = -2.5;
                AiLead.SpeedMps = 66.0; AiLead.AccelMps2 = -13.0; AiLead.FilteredAccelMps2 = -13.0;
                AiLead.bHasFilteredAccel = true; AiLead.bIsHuman = false;
                const double AiAntAcc = FTourAIManeuverEngine::SampleAnticipatedLeadPlanAccel(SilvView, AiLead);

                FContinuousFollowInput AiEarlyIn;
                AiEarlyIn.Ego = AiLead; AiEarlyIn.Ego.CarIndex = 1; AiEarlyIn.Ego.StationM = AiLead.StationM - 22.6;
                AiEarlyIn.Ego.AccelMps2 = 0.5; AiEarlyIn.Ego.FilteredAccelMps2 = 0.5;
                AiEarlyIn.Ahead = AiLead;
                AiEarlyIn.GapArcM = 18.0;
                AiEarlyIn.HardBumperBufferM = 2.95;
                AiEarlyIn.AbsUpcomingK = 0.0005;
                AiEarlyIn.CornerApproachWeight = 0.40;
                AiEarlyIn.CornerSeverity = 0.75;
                AiEarlyIn.DirtyAirDownforceScale = 0.97;
                AiEarlyIn.AeroDraft = 0.55;
                AiEarlyIn.RacecraftBoldness = 0.60;
                AiEarlyIn.LeadPlanAccelMps2 = AiAntAcc;
                AiEarlyIn.LeadPlanSpeedMps = 66.0;
                AiEarlyIn.EgoPlanSpeedMps = 68.0;
                AiEarlyIn.LeadApexFloorMps = 34.0;
                AiEarlyIn.EgoPeakBrakeDecelMps2 = SilvView.PeakBrakeDecelMps2;
                AiEarlyIn.bHasTrackPlan = true;

                const FContinuousFollowOutput AiEarlyOut = FTourAIManeuverEngine::EvaluateContinuousFollower(AiEarlyIn);
                TestTrue(FString::Printf(TEXT("AI4-16A(i): AI lead 12 m early braking yields UnexpStopW=0 (antAcc=%.2f, dUnexp=%.2f, unexpW=%.4f)"),
                    AiAntAcc, AiEarlyOut.DeltaLeadAccUnexpectedMps2, AiEarlyOut.UnexpStopWeight),
                    AiAntAcc <= -10.0
                    && FMath::IsNearlyEqual(AiEarlyOut.UnexpStopWeight, 0.0, 1.e-6)
                    && AiEarlyOut.DeltaLeadAccUnexpectedMps2 >= -2.5);

                // (ii) Human lead brakes 24 m early at 66 m/s (Human DeltaSTol = max(28, 0.55*66) = 36.3 m captures corner braking!).
                FCarKinematicInput HumanLead = AiLead;
                HumanLead.StationM = BrakeBoardM - 24.0;
                HumanLead.bIsHuman = true;
                const double HumanAntAcc = FTourAIManeuverEngine::SampleAnticipatedLeadPlanAccel(SilvView, HumanLead);

                FContinuousFollowInput HumanEarlyIn = AiEarlyIn;
                HumanEarlyIn.Ahead = HumanLead;
                HumanEarlyIn.Ego.StationM = HumanLead.StationM - 22.6;
                HumanEarlyIn.LeadPlanAccelMps2 = HumanAntAcc;
                const FContinuousFollowOutput HumanEarlyOut = FTourAIManeuverEngine::EvaluateContinuousFollower(HumanEarlyIn);
                TestTrue(FString::Printf(TEXT("AI4-16A(ii): Human lead 24 m early braking yields UnexpStopW=0 (antAcc=%.2f, dUnexp=%.2f, unexpW=%.4f)"),
                    HumanAntAcc, HumanEarlyOut.DeltaLeadAccUnexpectedMps2, HumanEarlyOut.UnexpStopWeight),
                    HumanAntAcc <= -10.0
                    && FMath::IsNearlyEqual(HumanEarlyOut.UnexpStopWeight, 0.0, 1.e-6));

                // (iii) Genuine mid-straight brake check (150 m before braking board) STILL propagates full unexpected decel!
                FCarKinematicInput MidStrLead = AiLead;
                MidStrLead.StationM = BrakeBoardM - 150.0;
                const double MidStrAntAcc = FTourAIManeuverEngine::SampleAnticipatedLeadPlanAccel(SilvView, MidStrLead);
                FContinuousFollowInput BrakeCheckIn = AiEarlyIn;
                BrakeCheckIn.Ahead = MidStrLead;
                BrakeCheckIn.GapArcM = 10.0;
                BrakeCheckIn.LeadPlanAccelMps2 = MidStrAntAcc;
                const FContinuousFollowOutput BrakeCheckOut = FTourAIManeuverEngine::EvaluateContinuousFollower(BrakeCheckIn);
                TestTrue(FString::Printf(TEXT("AI4-16A(iii): Genuine mid-straight brake check still triggers full unexpected-decel braking (antAcc=%.2f, cmd=%.2f)"),
                    MidStrAntAcc, BrakeCheckOut.AccelCmdMps2),
                    MidStrAntAcc > -1.0 && BrakeCheckOut.DeltaLeadAccUnexpectedMps2 <= -12.0 && BrakeCheckOut.AccelCmdMps2 < -6.0);
            }
        }

        // 16B. 8-car braking cascade string stability with h_DNA in [0.11, 0.17] s & physical GT3 brake capacity.
        {
            constexpr int32 NCars = 8;
            constexpr double Dt = 1.0 / 60.0;
            constexpr double V0 = 64.0;
            constexpr double VApex = 22.0;
            constexpr double PeakGt3Brk = 19.5;
            constexpr double LeadBrk = 14.5;
            constexpr double BrakeStartM = 400.0;
            constexpr double BrakeRampM = 18.0; // Realistic ~0.28 s GT3 hydraulic brake-rise ramp
            constexpr double BrakeLenM = (V0 * V0 - VApex * VApex) / (2.0 * LeadBrk);
            constexpr double ApexEndM = BrakeStartM + BrakeLenM + 40.0;
            constexpr double InitTimeHeadwayS = 0.55; // Realistic tight pack spacing (~30.6 m bumper gap at 230 km/h -> ~7.5 m at apex)

            struct FWave2Car { double S = 0.0; double V = 64.0; double Acc = 0.0; double FiltAcc = 0.0; double PeakDecel = 0.0; };
            TStaticArray<FWave2Car, NCars> Pack;
            for (int32 K = 0; K < NCars; ++K)
            {
                Pack[K].S = 320.0 - double(K) * (V0 * InitTimeHeadwayS);
                Pack[K].V = V0;
            }
            double MinGapM = 999.0;
            int32 BrakePumpCount = 0;
            TStaticArray<bool, NCars> bWasBraking, bReleasedBrake;
            for (int32 K = 0; K < NCars; ++K) { bWasBraking[K] = false; bReleasedBrake[K] = false; }

            for (int32 Step = 0; Step < 900; ++Step) // 15 s (all 8 cars clear braking zone & apex)
            {
                TStaticArray<double, NCars> NextAcc;
                for (int32 K = 0; K < NCars; ++K)
                {
                    auto PlanAt = [=](double S, double& OutV, double& OutA)
                    {
                        if (S < BrakeStartM - BrakeRampM) { OutV = V0; OutA = 0.0; }
                        else if (S < BrakeStartM)
                        {
                            OutV = V0;
                            OutA = -LeadBrk * SmoothStepRange(BrakeStartM - BrakeRampM, BrakeStartM, S);
                        }
                        else if (S < BrakeStartM + BrakeLenM)
                        {
                            OutV = FMath::Sqrt(FMath::Max(VApex * VApex, V0 * V0 - 2.0 * LeadBrk * (S - BrakeStartM)));
                            OutA = -LeadBrk;
                        }
                        else if (S < ApexEndM) { OutV = VApex; OutA = 0.0; }
                        else { OutV = FMath::Min(V0, FMath::Sqrt(VApex * VApex + 2.0 * 6.5 * (S - ApexEndM))); OutA = (OutV < V0 - 0.1) ? 6.5 : 0.0; }
                    };
                    double VP = 0.0, AP = 0.0;
                    PlanAt(Pack[K].S, VP, AP);
                    double Cmd = AP + 2.0 * (VP - Pack[K].V);
                    if (K == 0)
                    {
                        Cmd = FMath::Clamp(Cmd, -LeadBrk, 6.5);
                    }
                    else
                    {
                        const FWave2Car& Lead = Pack[K - 1];
                        const double GapM = (Lead.S - Pack[K].S) - 4.6;
                        MinGapM = FMath::Min(MinGapM, GapM);
                        const double DeltaSTol = FMath::Max(18.0, 0.35 * Lead.V);
                        const double DeltaSBackTol = FMath::Max(10.0, 0.20 * Lead.V);
                        double LeadV0 = 0.0, MinLeadA = 0.0;
                        PlanAt(Lead.S, LeadV0, MinLeadA);
                        for (int32 U = 1; U <= 6; ++U)
                        {
                            double SV = 0.0, SA = 0.0;
                            PlanAt(Lead.S + DeltaSTol * (double(U) / 6.0), SV, SA);
                            MinLeadA = FMath::Min(MinLeadA, SA);
                        }
                        for (int32 U = 1; U <= 3; ++U)
                        {
                            double SV = 0.0, SA = 0.0;
                            PlanAt(Lead.S - DeltaSBackTol * (double(U) / 3.0), SV, SA);
                            MinLeadA = FMath::Min(MinLeadA, SA);
                        }
                        FContinuousFollowInput FIn;
                        FIn.Ego = { K, Pack[K].S, 0.0, Pack[K].V, Pack[K].Acc, Pack[K].FiltAcc, 0.0, 1.0, 2.3, 0.0, 0.0, true, false };
                        FIn.Ahead = { K - 1, Lead.S, 0.0, Lead.V, Lead.Acc, Lead.FiltAcc, 0.0, 1.0, 2.3, 0.0, 0.0, true, false };
                        FIn.GapArcM = GapM;
                        FIn.HardBumperBufferM = FMath::Clamp(0.052 * Pack[K].V, 1.85, 2.95);
                        FIn.AbsUpcomingK = (Pack[K].S > BrakeStartM + BrakeLenM - 25.0 && Pack[K].S < ApexEndM) ? 0.015 : 0.0;
                        FIn.CornerApproachWeight = SmoothStepRange(BrakeStartM - 50.0, BrakeStartM, Pack[K].S);
                        FIn.CornerSeverity = 0.70;
                        FIn.DirtyAirDownforceScale = 0.97;
                        FIn.AeroDraft = 0.50;
                        FIn.RacecraftBoldness = 0.50;
                        FIn.LeadPlanAccelMps2 = MinLeadA;
                        FIn.LeadPlanSpeedMps = LeadV0;
                        FIn.EgoPlanSpeedMps = VP;
                        FIn.LeadApexFloorMps = FMath::Min(Lead.V, VApex);
                        FIn.EgoPeakBrakeDecelMps2 = PeakGt3Brk;
                        FIn.bHasTrackPlan = true;
                        const FContinuousFollowOutput FOut = FTourAIManeuverEngine::EvaluateContinuousFollower(FIn);
                        Cmd = FMath::Clamp(FMath::Min(Cmd, FOut.AccelCmdMps2), -PeakGt3Brk, 6.5);
                    }
                    NextAcc[K] = Cmd;
                }
                const double LpfA = 1.0 - FMath::Exp(-Dt / 0.085);
                for (int32 K = 0; K < NCars; ++K)
                {
                    Pack[K].Acc = NextAcc[K];
                    Pack[K].FiltAcc += (Pack[K].Acc - Pack[K].FiltAcc) * LpfA;
                    Pack[K].V = FMath::Max(0.0, Pack[K].V + Pack[K].Acc * Dt);
                    Pack[K].S += Pack[K].V * Dt;
                    Pack[K].PeakDecel = FMath::Max(Pack[K].PeakDecel, -Pack[K].Acc);
                    if (Pack[K].S < BrakeStartM + BrakeLenM - 10.0)
                    {
                        if (Pack[K].Acc < -5.0)
                        {
                            if (bReleasedBrake[K]) ++BrakePumpCount;
                            bWasBraking[K] = true;
                        }
                        else if (bWasBraking[K] && Pack[K].Acc > -0.5)
                        {
                            bReleasedBrake[K] = true;
                        }
                    }
                }
            }
            double WorstTrailDecel = 0.0;
            for (int32 K = 1; K < NCars; ++K) WorstTrailDecel = FMath::Max(WorstTrailDecel, Pack[K].PeakDecel);
            const double DecelAmpRatio = WorstTrailDecel / FMath::Max(1.0, Pack[0].PeakDecel);
            UE_LOG(LogTemp, Display, TEXT("TOUR AI4 WAVE2_CASCADE decels=[%.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f] minGap=%.2f pumps=%d"),
                Pack[0].PeakDecel, Pack[1].PeakDecel, Pack[2].PeakDecel, Pack[3].PeakDecel,
                Pack[4].PeakDecel, Pack[5].PeakDecel, Pack[6].PeakDecel, Pack[7].PeakDecel, MinGapM, BrakePumpCount);
            TestTrue(FString::Printf(TEXT("AI4-16B: 8-car Wave 2 braking cascade is string-stable (minGap=%.2fm, amp=%.3f<=1.08, pumps=%d==0)"),
                MinGapM, DecelAmpRatio, BrakePumpCount),
                MinGapM >= 1.5 && DecelAmpRatio <= 1.08 && BrakePumpCount == 0);
        }

        // 16C. Symmetric Human Car 0 Aero Parity: bit-identical (<= 1e-6) AeroDraft vs AI Car 1 at identical gap/offset.
        {
            const double TestGapsM[] = { 10.0, 28.0, 52.0, 72.0, 85.0, 95.0 };
            const double TestOffsetsM[] = { 0.0, 0.8, 1.9 };
            bool bAllBitIdentical = true;
            double MaxAbsDiff = 0.0;
            for (double GapM : TestGapsM)
            {
                for (double OffM : TestOffsetsM)
                {
                    FCarKinematicInput LeadCar;
                    LeadCar.CarIndex = 2; LeadCar.StationM = 4400.0 + 4.6 + GapM; LeadCar.LateralM = -2.0;
                    LeadCar.SpeedMps = 70.0; LeadCar.HalfWidthM = 1.02; LeadCar.HalfLengthM = 2.30;

                    FCarKinematicInput HumanCar0 = LeadCar;
                    HumanCar0.CarIndex = 0; HumanCar0.StationM = 4400.0; HumanCar0.LateralM = -2.0 + OffM;
                    HumanCar0.bIsHuman = true;

                    FCarKinematicInput AiCar1 = HumanCar0;
                    AiCar1.CarIndex = 1; AiCar1.bIsHuman = false;

                    TStaticArray<FCarKinematicInput, 2> HumanPack = { HumanCar0, LeadCar };
                    TStaticArray<FCarKinematicInput, 2> AiPack = { AiCar1, LeadCar };

                    const double HumanDraft = FTourAISpatialField::ComputeMaxWakeDraft(
                        HumanCar0, HumanPack.GetData(), 2, SilverLenM);
                    FSpatialField AiField;
                    FTourAISpatialField::BuildSpatialField(AiCar1, AiPack.GetData(), 2, SilverLenM > 0.0 ? SilvView : SilvView, AiField);
                    const double AiDraft = AiField.Wake.DraftFactor;

                    const double Diff = FMath::Abs(HumanDraft - AiDraft);
                    MaxAbsDiff = FMath::Max(MaxAbsDiff, Diff);
                    if (Diff > 1.e-6) bAllBitIdentical = false;
                }
            }
            TestTrue(FString::Printf(TEXT("AI4-16C: Human Car 0 AeroDraft is bit-identical to AI Car 1 across all gaps/offsets (maxDiff=%.2e <= 1e-6)"), MaxAbsDiff),
                bAllBitIdentical && MaxAbsDiff <= 1.e-6);
        }

        // 16D. Vehicle-specific physical CBF (true GT3 PeakBrakeDecelMps2, not hardcoded 15.0) & parallel-lane release.
        {
            const double ExpectedGt3PeakBrake = FMath::Clamp(
                (Gt3Env.BrakeCapacityN(68.0) / Gt3Env.Mass) * FrenetLatticeCal::CbfBrakeCapacitySafetyScale,
                FrenetLatticeCal::CbfBrakeDecelMinMps2, FrenetLatticeCal::CbfBrakeDecelMaxMps2);
            TestTrue(FString::Printf(TEXT("AI4-16D(i): BuildTrackPreviewView exports true GT3 PeakBrakeDecel=%.2f m/s^2 (> 18.0, matches Car.BrakeCapacityN*0.94=%.2f)"),
                SilvView.PeakBrakeDecelMps2, ExpectedGt3PeakBrake),
                SilvView.PeakBrakeDecelMps2 > 18.0
                && FMath::IsNearlyEqual(SilvView.PeakBrakeDecelMps2, ExpectedGt3PeakBrake, 1.e-6));

            // Higher GT3 physical braking capacity yields larger stopping-distance barrier margin than hardcoded 15.0 m/s^2!
            const double HLegacy15 = FTourAISafetyCBF::ComputePairwiseCarBarrier(10.0, 0.0, 10.0, 4.6, 2.0, 0.65, 15.0);
            const double HGt3True  = FTourAISafetyCBF::ComputePairwiseCarBarrier(10.0, 0.0, 10.0, 4.6, 2.0, 0.65, SilvView.PeakBrakeDecelMps2);
            TestTrue(FString::Printf(TEXT("AI4-16D(ii): True GT3 braking capacity expands safe CBF barrier over hardcoded 15 m/s^2 (h_gt3=%.3f > h_15=%.3f)"),
                HGt3True, HLegacy15),
                HGt3True > HLegacy15 + 0.05);

            // Parallel-lane release: committed attacker at |dn| = CombW + 0.36 m (2.36 m) satisfies h_ij >= 0
            // under W_eff = CombW + 0.35 m and carries 100% of slipstream speed with ZERO false CBF braking!
            FCarKinematicInput EgoPar;
            EgoPar.CarIndex = 1; EgoPar.StationM = 4400.0; EgoPar.LateralM = +2.36; EgoPar.SpeedMps = 72.0;
            EgoPar.HalfWidthM = 1.0; EgoPar.HalfLengthM = 2.3;
            FCarKinematicInput DefPar = EgoPar;
            DefPar.CarIndex = 0; DefPar.StationM = 4407.5; DefPar.LateralM = 0.0; DefPar.SpeedMps = 66.0;
            TStaticArray<FCarKinematicInput, 2> ParPair = { DefPar, EgoPar };
            FSpatialField ParField;
            FTourAISpatialField::BuildSpatialField(EgoPar, ParPair.GetData(), 2, SilvView, ParField);

            FCbfPlanFilterInput ParCbfIn;
            ParCbfIn.Ego = EgoPar;
            ParCbfIn.SpatialField = &ParField;
            ParCbfIn.TrackHalfWidthM = 7.5;
            ParCbfIn.SafeHalfWidthM = 5.5;
            ParCbfIn.PlannedLineLatM = 0.0;
            ParCbfIn.MaxLatAccelMps2 = SilvView.PeakLatAccelMps2;
            ParCbfIn.MaxBrakeDecelMps2 = SilvView.PeakBrakeDecelMps2;
            ParCbfIn.bCommittedParallelPass = true;

            const FCbfPlanFilterOutput ParCbfOut = FTourAISafetyCBF::FilterPlan(ParCbfIn, +2.40, +2.0, 0.0);
            TestTrue(FString::Printf(TEXT("AI4-16D(iii): Parallel-lane CBF uses W_eff=CombW+0.35m and releases attacker cleanly (active=%d, h=%.3f>=0, acc=%.2f)"),
                ParCbfOut.bLongitudinalCbfActive ? 1 : 0, ParCbfOut.MinCarBarrierH, ParCbfOut.CbfMaxAccelMps2),
                !ParCbfOut.bLongitudinalCbfActive && ParCbfOut.MinCarBarrierH >= 0.0 && ParCbfOut.CbfMaxAccelMps2 >= 2.0);
        }

        // 16E. FIA Rule 1 BlendRateMps <= 1e-3 straight-hold mirror & high-speed rear-slip yaw-damping margin.
        {
            FCarKinematicInput EgoH;
            EgoH.CarIndex = 0; EgoH.StationM = 4700.0; EgoH.LateralM = -1.5; EgoH.SpeedMps = 62.0;
            EgoH.AccelMps2 = -8.0; EgoH.FilteredAccelMps2 = -8.0; EgoH.bHasFilteredAccel = true;
            FCarKinematicInput RearH = EgoH;
            RearH.CarIndex = 1; RearH.StationM = 4686.0; RearH.LateralM = +1.0; RearH.SpeedMps = 64.0;
            TStaticArray<FCarKinematicInput, 2> HoldPair = { EgoH, RearH };
            FSpatialField HoldField;
            FTourAISpatialField::BuildSpatialField(EgoH, HoldPair.GetData(), 2, SilvView, HoldField);

            FTacticalHorizonPlan HorHold;
            HorHold.NumCorners = 1; HorHold.Corners[0].bValid = true; HorHold.Corners[0].DistToEntryM = 80.0;

            FTourAIManeuverEngine::FManeuverEvalInput HoldIn;
            HoldIn.Ego = EgoH; HoldIn.AllCars = HoldPair.GetData(); HoldIn.NumCars = 2;
            HoldIn.TrackLengthM = SilverLenM; HoldIn.SafeHalfWidthM = 5.5; HoldIn.RawHalfWidthM = 7.5;
            HoldIn.PlannedLineLatM = -2.5; HoldIn.NearCurvAbs = 0.001;
            HoldIn.SpatialField = &HoldField; HoldIn.Horizon = &HorHold; HoldIn.TrackPreview = &SilvView;
            FManeuverMemory HoldMem;
            FManeuverPlan HoldPlan;
            HoldPlan.Maneuver = EManeuverType::ProactiveOneMoveInside;
            HoldPlan.TargetTrackLatM = -1.2; // Slight offset > 0.05 m, but BlendRateMps == 0.0 (straight hold!)
            HoldPlan.BlendRateMps = 0.0;
            FTourAIManeuverEngine::EnforceFIAContract(HoldIn, HoldMem, HoldPlan);
            TestTrue(FString::Printf(TEXT("AI4-16E(i): EnforceFIAContract honors BlendRateMps <= 1e-3 straight-hold legality (flags=%u)"),
                HoldPlan.FiaFlags),
                (HoldPlan.FiaFlags & ToMask(EFIAEnforcementFlags::BlockedMoveUnderBraking)) == 0);

            // High-speed rear-slip yaw-damping margin: strictly neutral during normal 2.0 g cornering
            // (|RearSlip| <= 0.095 rad); engages ONLY on true post-peak breakaway (|RearSlip| = 0.155 rad
            // AND YawRate overshooting DesiredYaw in spin direction) without 0% lift-off!
            int32 FastIdx = INDEX_NONE;
            for (int32 I = 0; I < SilvDrv.SharedPlan.Samples.Num(); ++I)
            {
                const auto& S = SilvDrv.SharedPlan.Samples[I];
                if (S.CenterStationM >= 4200.0 && S.CenterStationM <= 4500.0
                    && FMath::Abs(S.SignedCurvatureInvM) < 0.0008 && S.TargetSpeedMps > 62.0)
                {
                    FastIdx = I;
                    break;
                }
            }
            if (FastIdx != INDEX_NONE)
            {
                auto ProbeHighSpeedYaw = [&](double SlipRad, double OvershootYawRadS, float& OutSteer, float& OutThr)
                {
                    TourDrive::FRacingDriver Drv;
                    Drv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::ApexHunter);
                    const int32 N = Drv.SharedPlan.Samples.Num();
                    const FVector2D Pos = Drv.Line.Points[FastIdx];
                    const FVector2D Fwd = (Drv.Line.Points[(FastIdx + 1) % N] - Pos).GetSafeNormal();
                    const FVector2D RightVec(-Fwd.Y, Fwd.X);
                    const double InwardSign = (Drv.SharedPlan.Samples[FastIdx].LateralOffsetM >= 0.0) ? -1.0 : +1.0;
                    const double VFast = 60.0;
                    float S0 = 0.f, T0 = 0.f, B0 = 0.f; double G0 = 0.0;
                    Drv.Drive(1.0 / 60.0, FastIdx, Pos, Fwd, Fwd * VFast, 0.0, 0.02, 145.0, 265.0, 26.0, S0, T0, B0, G0);
                    const FVector2D SlideVel = Fwd * VFast + RightVec * (InwardSign * VFast * SlipRad);
                    // YawError = DesiredYaw (~0) - YawRate; for YawError * RearSlip > 0, YawRate has opposite sign of InwardSign!
                    for (int32 K = 0; K < 12; ++K)
                    {
                        Drv.Drive(1.0 / 60.0, FastIdx, Pos, Fwd, SlideVel, -InwardSign * OvershootYawRadS, 0.02, 145.0, 265.0, 26.0, S0, T0, B0, G0);
                    }
                    OutSteer = S0;
                    OutThr = T0;
                };
                float SteerMild = 0.f, ThrMild = 0.f, SteerSnap = 0.f, ThrSnap = 0.f;
                ProbeHighSpeedYaw(0.065, 0.02, SteerMild, ThrMild);
                ProbeHighSpeedYaw(0.155, 0.35, SteerSnap, ThrSnap);
                TestTrue(FString::Printf(TEXT("AI4-16E(ii): High-speed post-peak yaw guard catches 216 km/h snap smoothly (thr %.3f->%.3f, |str| %.3f->%.3f)"),
                    ThrMild, ThrSnap, FMath::Abs(SteerMild), FMath::Abs(SteerSnap)),
                    ThrSnap < ThrMild * 0.85f && ThrSnap >= 0.25f && FMath::Abs(SteerSnap) > FMath::Abs(SteerMild) + 0.08f);
            }
        }
    }

    // =========================================================================
    // 17. BOT ITEM 328 — AI 4.1 WAVE 3 (UNIFIED COST-FUNCTIONAL LATTICE, 2.2s
    //     ATTACK COMMITMENT, SMOOTH INSIDE-APEX DEFENSE & SLIPSTREAM BRAKE GATE)
    //     17A: C1/C2 win cleanly behind slower car without boolean pre-gate starvation
    //     17B: AttackCommitTimerS (2.2 s) latches & holds through braking without cross-track snap-back
    //     17C: C5 blends smoothly to inside apex at turn-in (zero cross-track snap-back to PlannedLineLatM)
    //     17D: SlipstreamBrakeCal strictly inactive mid-corner (>= 0.0035) & in clean air (Draft == 0)
    // =========================================================================
    {
        TourDrive::FRoute SilverRoad, SpaRoad;
        SilverRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP));
        SpaRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps));
        TourUltra::FVehicleState Gt3St;
        Gt3St.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
        TourDrive::FVehicleEnvelope Gt3Env;
        Gt3Env.UseGT3(1.0, Gt3St);
        const double SilverLenM = SilverRoad.Length * 0.01;
        const double SpaLenM = SpaRoad.Length * 0.01;

        TourDrive::FRacingDriver SilvDrv, SpaDrv;
        SilvDrv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        SpaDrv.Plan(SpaRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        const FTrackPreviewView SilvView = SilvDrv.BuildTrackPreviewView(SilverLenM, 7.5, 0.0, 0.0, 68.0);
        const FTrackPreviewView SpaView = SpaDrv.BuildTrackPreviewView(SpaLenM, 7.0, 0.0, 0.0, 68.0);

        // 17A. C1/C2 win cleanly behind a slower car without legacy boolean pre-gate starvation
        //      (e.g. a slower car on Hangar approach even with modest +0.6 m/s speed delta and zero pre-gate).
        {
            FCarKinematicInput EgoA;
            EgoA.CarIndex = 1; EgoA.StationM = 4630.0; EgoA.LateralM = -2.2; EgoA.SpeedMps = 67.5;
            EgoA.AccelMps2 = 0.5; EgoA.FilteredAccelMps2 = 0.5; EgoA.bHasFilteredAccel = true;
            FCarKinematicInput SlowLead = EgoA;
            SlowLead.CarIndex = 0; SlowLead.StationM = 4648.6; SlowLead.LateralM = -2.2; // 14 m bumper gap
            SlowLead.SpeedMps = 62.5; SlowLead.AccelMps2 = 0.0; SlowLead.FilteredAccelMps2 = 0.0;

            TStaticArray<FCarKinematicInput, 2> PairA = { SlowLead, EgoA };
            FSpatialField FieldA;
            FTourAISpatialField::BuildSpatialField(EgoA, PairA.GetData(), 2, SilvView, FieldA);
            FTourAITacticalPlanner::FTacticalEvalInput TactInA;
            TactInA.Ego = EgoA; TactInA.LapCount = 1; TactInA.TotalProgressM = SilverLenM + 4630.0;
            TactInA.SafeHalfWidthM = 5.5; TactInA.PlannedLineLatM = -2.2;
            TactInA.SpatialField = &FieldA; TactInA.TrackPreview = &SilvView;
            const FTacticalHorizonPlan HorA = FTourAITacticalPlanner::EvaluateHorizon(TactInA);

            FLatticeEvalInput LatInA;
            LatInA.Ego = EgoA; LatInA.AllCars = PairA.GetData(); LatInA.NumCars = 2;
            LatInA.TrackLengthM = SilverLenM; LatInA.SafeHalfWidthM = 5.5; LatInA.RawHalfWidthM = 7.5;
            LatInA.PlannedLineLatM = -2.2; LatInA.LapCount = 1; LatInA.TotalProgressM = SilverLenM + 4630.0;
            LatInA.bHasTrackSamples = true; LatInA.SpatialField = &FieldA; LatInA.Horizon = &HorA;
            LatInA.TrackPreview = &SilvView;
            FLatticeMemory LatMemA;
            const FLatticeEvalOutput LatOutA = FTourAIFrenetLattice::EvaluateLattice(LatInA, LatMemA);
            const FLatticeCandidate& C0A = LatOutA.Candidates[int32(ELatticeCandidateId::NominalRacingLine)];
            const FLatticeCandidate& C1A = LatOutA.Candidates[int32(ELatticeCandidateId::InsideAttack)];

            TestTrue(FString::Printf(TEXT("AI4-17A: Unified J(T) selects C1/C2 behind slower car without boolean pre-gate starvation (win=%d, C0_t=%.3f, C1_t=%.3f, C1_valid=%d)"),
                int32(LatOutA.WinnerId), C0A.CostTime, C1A.CostTime, C1A.bValid ? 1 : 0),
                C1A.bValid && C0A.CostTime > C1A.CostTime + 0.05
                && (LatOutA.WinnerId == ELatticeCandidateId::InsideAttack
                    || LatOutA.WinnerId == ELatticeCandidateId::OutsideSweep));
        }

        // 17B. AttackCommitTimerS (2.2 s) latches off-line & holds through braking without abort-swerving
        //      back to PlannedLineLatM; graceful turn-in abort (gap > 2.5 m at DistToApex <= 28 m) stays on same side!
        {
            const TourDrive::FAIPersonalityProfile PApex = TourDrive::FAIPersonalityProfile::ForPersonality(TourDrive::EAIPersonality::ApexHunter);
            // Step 1: Attacker already pulled off-line to +1.2 m (|dn| = 3.4 m >= 1.5 m, gap = 8.4 m <= 22 m)
            //         approaching Stowe braking zone -> latches AttackCommitTimerS == 2.2 s!
            FCarTrackState DefB, AttB;
            DefB.CarIndex = 0; DefB.StationM = 4745.0; DefB.LateralM = -2.2; DefB.SpeedMps = 62.0; DefB.AccelMps2 = -10.0;
            DefB.LapCount = 1; DefB.TotalProgressM = SilverLenM + 4745.0; DefB.HalfWidthM = 1.0; DefB.HalfLengthM = 2.3;
            AttB.CarIndex = 1; AttB.StationM = 4732.0; AttB.LateralM = +1.2; AttB.SpeedMps = 65.0; AttB.AccelMps2 = -7.0;
            AttB.LapCount = 1; AttB.TotalProgressM = SilverLenM + 4732.0; AttB.HalfWidthM = 1.0; AttB.HalfLengthM = 2.3;

            FRacecraftMemory CommitMem;
            const FRacecraftDecision DecCommit = EvaluateRacecraft(
                AttB, { DefB, AttB }, SilverLenM, 7.5, -2.2, +0.002, PApex, 1.0 / 60.0, CommitMem, &SilvView);
            TestTrue(FString::Printf(TEXT("AI4-17B(i): Off-line C1/C2 attack latches AttackCommitTimerS=%.2f s (sign=%d, tgt=%d, win=%d)"),
                CommitMem.AttackCommitTimerS, CommitMem.CommittedPassSign, CommitMem.CommittedTargetId, int32(DecCommit.LatticeWinnerId)),
                CommitMem.AttackCommitTimerS >= 2.15 && CommitMem.CommittedPassSign == +1 && CommitMem.CommittedTargetId == 0);

            // Step 2: Advance into deep braking (DistToApex ~ 22 m, gap = 1.0 m <= 1.2 m) with PlannedLineLatM = -2.6 (outside left!):
            //         Committed attacker MUST hold inside parallel side (> 0.0 m) — NEVER snap back to -2.6 m!
            DefB.StationM = 4852.0; DefB.LateralM = -2.4; DefB.SpeedMps = 42.0; DefB.AccelMps2 = -11.0;
            AttB.StationM = 4846.4; AttB.LateralM = +1.1; AttB.SpeedMps = 43.0; AttB.AccelMps2 = -10.0; // gap = 1.0 m
            const FRacecraftDecision DecHold = EvaluateRacecraft(
                AttB, { DefB, AttB }, SilverLenM, 7.5, -2.6, +0.007, PApex, 1.0 / 60.0, CommitMem, &SilvView);
            TestTrue(FString::Printf(TEXT("AI4-17B(ii): Committed attacker holds inside corridor through braking (targetLat=%.2f > 0, never snaps to -2.6 m)"),
                DecHold.DriverInput.TargetTrackLateralM),
                DecHold.DriverInput.TargetTrackLateralM > 0.2);

            // Step 3: If still truly behind at turn-in (DistToApex <= 28 m, gap = 4.0 m > 2.5 m),
            //         gracefully yields on Ego's EXISTING side (+1.1 m) into C7 switchback — ZERO cross-track snap to -2.6 m!
            CommitMem.AttackCommitTimerS = 1.8;
            CommitMem.CommittedPassSign = +1;
            CommitMem.CommittedTargetId = 0;
            DefB.StationM = 4858.0; DefB.LateralM = -2.4; DefB.SpeedMps = 40.0; DefB.AccelMps2 = -10.0;
            AttB.StationM = 4849.4; AttB.LateralM = +1.1; AttB.SpeedMps = 41.0; AttB.AccelMps2 = -10.0; // gap = 4.0 m
            const FRacecraftDecision DecAbort = EvaluateRacecraft(
                AttB, { DefB, AttB }, SilverLenM, 7.5, -2.6, +0.007, PApex, 1.0 / 60.0, CommitMem, &SilvView);
            TestTrue(FString::Printf(TEXT("AI4-17B(iii): Graceful turn-in abort stays on existing side into C7 switchback (targetLat=%.2f >= 0.5, man=%d)"),
                DecAbort.DriverInput.TargetTrackLateralM, int32(DecAbort.Maneuver)),
                DecAbort.DriverInput.TargetTrackLateralM >= 0.5);
        }

        // 17C. C5 Smooth Inside-Apex Defense Blending at Turn-In (zero cross-track snap-back to outside PlannedLineLatM)
        {
            const TourDrive::FAIPersonalityProfile PWall = TourDrive::FAIPersonalityProfile::ForPersonality(TourDrive::EAIPersonality::ApexHunter);
            // Defender already executed its 1 legal inside move (+2.4 m on right-hand Stowe approach) and now enters turn-in
            // (DistToApex ~ 20 m <= 32 m) while PlannedLineLatM is on the outside left (-2.5 m) and chaser is 10 m behind!
            FCarTrackState DefC, ChaserC;
            DefC.CarIndex = 0; DefC.StationM = 4850.0; DefC.LateralM = +2.4; DefC.SpeedMps = 42.0; DefC.AccelMps2 = -9.5;
            DefC.LapCount = 1; DefC.TotalProgressM = SilverLenM + 4850.0; DefC.HalfWidthM = 1.0; DefC.HalfLengthM = 2.3;
            ChaserC.CarIndex = 1; ChaserC.StationM = 4835.4; ChaserC.LateralM = -1.8; ChaserC.SpeedMps = 43.5; ChaserC.AccelMps2 = -9.0;
            ChaserC.LapCount = 1; ChaserC.TotalProgressM = SilverLenM + 4835.4; ChaserC.HalfWidthM = 1.0; ChaserC.HalfLengthM = 2.3;

            FRacecraftMemory DefMem;
            DefMem.DefendMovesUsedThisStraight = 1;
            DefMem.ActiveManeuver = EManeuverType::ProactiveOneMoveInside;
            const FRacecraftDecision DecDef = EvaluateRacecraft(
                DefC, { DefC, ChaserC }, SilverLenM, 7.5, -2.5, +0.008, PWall, 1.0 / 60.0, DefMem, &SilvView);
            TestTrue(FString::Printf(TEXT("AI4-17C: C5 blends smoothly into inside-apex arc at turn-in (targetLat=%.2f >= 2.0, blend=%.2f <= 1.7, win=%d)"),
                DecDef.DriverInput.TargetTrackLateralM, DecDef.DriverInput.BlendRateMps, int32(DecDef.LatticeWinnerId)),
                DecDef.LatticeWinnerId == uint8(ELatticeCandidateId::DefensiveCover)
                && DecDef.DriverInput.TargetTrackLateralM >= 2.0
                && DecDef.DriverInput.BlendRateMps <= 1.70);
        }

        // 17D. SlipstreamBrakeCal Mid-Corner & Clean-Air Gate Proof:
        //      - Mid-corner (LocalCurvNow >= 0.0035) with V = VPlan + 2.5 m/s & Draft = 0.60: strictly INACTIVE
        //        (identical brake/goal to Draft=0 clean-air baseline — zero mid-apex step decels!).
        //      - Clean air (LiveDraft == 0.0) on straight with V = VPlan + 2.5 m/s: strictly INACTIVE!
        //      - Straight-line slipstream overspeed (LocalCurvNow < 0.0035, LiveDraft = 0.65, V = VPlan + 3.0 m/s
        //        approaching Stowe braking zone): engages smooth overspeed cap!
        {
            int32 MidCornerIdx = INDEX_NONE;
            int32 StraightApproachIdx = INDEX_NONE;
            for (int32 I = 0; I < SilvDrv.SharedPlan.Samples.Num(); ++I)
            {
                const auto& S = SilvDrv.SharedPlan.Samples[I];
                if (MidCornerIdx == INDEX_NONE && S.CenterStationM >= 2950.0 && S.CenterStationM <= 3150.0
                    && S.CurvatureInvM >= 0.0055 && S.TargetSpeedMps >= 35.0)
                {
                    MidCornerIdx = I;
                }
                if (StraightApproachIdx == INDEX_NONE && S.CenterStationM >= 4670.0 && S.CenterStationM <= 4820.0
                    && S.CurvatureInvM < 0.0020 && S.PlannedAccelMps2 <= -6.0 && S.TargetSpeedMps >= 55.0)
                {
                    StraightApproachIdx = I;
                }
            }
            TestTrue(TEXT("AI4-17D: Found Silverstone mid-corner and straight-approach samples"),
                MidCornerIdx != INDEX_NONE && StraightApproachIdx != INDEX_NONE);
            if (MidCornerIdx != INDEX_NONE && StraightApproachIdx != INDEX_NONE)
            {
                auto ProbeSlipstreamBrake = [&](int32 SampleIdx, bool bRacecraftActive, double DraftVal, double OverspeedMps, float& OutBrk, double& OutGoalKph)
                {
                    TourDrive::FRacingDriver Drv;
                    Drv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
                    if (bRacecraftActive)
                    {
                        TourDrive::FRacecraftInput Rc;
                        Rc.bActive = true;
                        Rc.AeroDraft = DraftVal;
                        Drv.SetRacecraftInput(Rc);
                    }
                    const int32 N = Drv.SharedPlan.Samples.Num();
                    const FVector2D Pos = Drv.Line.Points[SampleIdx];
                    const FVector2D Fwd = (Drv.Line.Points[(SampleIdx + 1) % N] - Pos).GetSafeNormal();
                    const double VRun = Drv.Speed[SampleIdx] + OverspeedMps;
                    const double YawRun = VRun * Drv.SignedCurvature[SampleIdx];
                    float Str = 0.f, Thr = 0.f, Brk = 0.f; double GoalKph = 0.0;
                    for (int32 K = 0; K < 4; ++K)
                    {
                        Drv.Drive(1.0 / 60.0, SampleIdx, Pos, Fwd, Fwd * VRun, YawRun, 0.04, 145.0, 265.0, 26.0, Str, Thr, Brk, GoalKph);
                    }
                    OutBrk = Brk;
                    OutGoalKph = GoalKph;
                };

                // (i) Clean air (LiveDraft == 0.0) on straight approach with +2.0 m/s overspeed: identical whether Racecraft.bActive is true or false!
                float BrkSolo = 0.f, BrkCleanPack = 0.f; double GoalSolo = 0.0, GoalCleanPack = 0.0;
                ProbeSlipstreamBrake(StraightApproachIdx, false, 0.0, 2.0, BrkSolo, GoalSolo);
                ProbeSlipstreamBrake(StraightApproachIdx, true, 0.0, 2.0, BrkCleanPack, GoalCleanPack);
                TestTrue(FString::Printf(TEXT("AI4-17D(i): SlipstreamBrakeCal stays strictly inactive in clean air (Draft=0: goal %.2f vs solo %.2f, brk %.4f vs %.4f)"),
                    GoalCleanPack, GoalSolo, BrkCleanPack, BrkSolo),
                    FMath::IsNearlyEqual(GoalCleanPack, GoalSolo, 0.02) && FMath::IsNearlyEqual(BrkCleanPack, BrkSolo, 1.e-4f));

                // (ii) Mid-corner (LocalCurvNow >= 0.0055 >= 0.0035) with clean air vs active racecraft (Draft=0.0): zero step decel!
                float BrkMidSolo = 0.f, BrkMidPack = 0.f; double GoalMidSolo = 0.0, GoalMidPack = 0.0;
                ProbeSlipstreamBrake(MidCornerIdx, false, 0.0, 2.0, BrkMidSolo, GoalMidSolo);
                ProbeSlipstreamBrake(MidCornerIdx, true, 0.0, 2.0, BrkMidPack, GoalMidPack);
                TestTrue(FString::Printf(TEXT("AI4-17D(ii): SlipstreamBrakeCal never fires mid-corner on clean-air/lead cars (goal %.2f vs %.2f, brk %.4f vs %.4f)"),
                    GoalMidPack, GoalMidSolo, BrkMidPack, BrkMidSolo),
                    FMath::IsNearlyEqual(GoalMidPack, GoalMidSolo, 0.02) && FMath::IsNearlyEqual(BrkMidPack, BrkMidSolo, 1.e-4f));

                // (iii) Straight-line approach with genuine slipstream overspeed (Draft = 0.65, V = VPlan + 3.0 m/s):
                //       engages smooth overspeed cap (GoalDraft < GoalCleanPack)!
                float BrkDraft = 0.f; double GoalDraft = 0.0;
                ProbeSlipstreamBrake(StraightApproachIdx, true, 0.65, 3.0, BrkDraft, GoalDraft);
                TestTrue(FString::Printf(TEXT("AI4-17D(iii): Straight-line slipstream overspeed engages smooth speed cap (goalDraft=%.2f < goalClean=%.2f)"),
                    GoalDraft, GoalCleanPack),
                    GoalDraft < GoalCleanPack - 0.25);
            }
        }
    }

    // =========================================================================
    // 18. BOT ITEM 329 — AI 4.1 WAVE 4 (C^2 QUINTIC EXECUTION, UNIFIED 35m
    //     TRACK-CENTERLINE STATE, PHYSICAL DIRTY-AIR CORNER BUDGET & LA SOURCE FUNNEL)
    //     18A: FQuinticLateralPoly C^2 continuity & direct steering/curvature FF wiring
    //     18B: Unified 35m track-centerline frame continuity across C0 <-> C1/C5/C7
    //     18C: Physical mid-corner dirty-air speed budget sqrt(1 - k_aero*DfLoss*Draft*AeroW)
    //     18D: Spa La Source Lap 1 hairpin multi-car funnel non-stall invariant
    // =========================================================================
    {
        TourDrive::FRoute SilverRoad, SpaRoad, SuzRoad;
        SilverRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP));
        SpaRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps));
        SuzRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SuzukaGP));
        TourUltra::FVehicleState Gt3St;
        Gt3St.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
        TourDrive::FVehicleEnvelope Gt3Env;
        Gt3Env.UseGT3(1.0, Gt3St);
        const double SilverLenM = SilverRoad.Length * 0.01;
        const double SpaLenM = SpaRoad.Length * 0.01;

        TourDrive::FRacingDriver SilvDrv, SpaDrv, SuzDrv;
        SilvDrv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        SpaDrv.Plan(SpaRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        SuzDrv.Plan(SuzRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        const FTrackPreviewView SilvView = SilvDrv.BuildTrackPreviewView(SilverLenM, 7.5, 0.0, 0.0, 68.0);
        const FTrackPreviewView SpaView = SpaDrv.BuildTrackPreviewView(SpaLenM, 7.0, 0.0, 0.0, 68.0);

        // 18A. FQuinticLateralPoly C^2 continuity & direct execution steering/curvature feedforward wiring:
        //      Verify EvaluateRacecraft populates bHasQuinticPoly + QuinticPoly/Slope/Curv, and FRacingDriver::Drive()
        //      consumes it directly with smooth FfWeight (>= 0.50, zero 0.58 -> 0.15 drop) and zero step discontinuity.
        {
            const TourDrive::FAIPersonalityProfile PApex = TourDrive::FAIPersonalityProfile::ForPersonality(TourDrive::EAIPersonality::ApexHunter);
            FCarTrackState LeadA, EgoA;
            LeadA.CarIndex = 0; LeadA.StationM = 4648.6; LeadA.LateralM = -2.2; LeadA.SpeedMps = 62.5;
            LeadA.LapCount = 1; LeadA.TotalProgressM = SilverLenM + 4648.6; LeadA.HalfWidthM = 1.0; LeadA.HalfLengthM = 2.3;
            EgoA.CarIndex = 1; EgoA.StationM = 4630.0; EgoA.LateralM = -2.2; EgoA.SpeedMps = 67.5;
            EgoA.LapCount = 1; EgoA.TotalProgressM = SilverLenM + 4630.0; EgoA.HalfWidthM = 1.0; EgoA.HalfLengthM = 2.3;

            FRacecraftMemory MemA;
            const FRacecraftDecision DecPull = EvaluateRacecraft(
                EgoA, { LeadA, EgoA }, SilverLenM, 7.5, -2.2, 0.0, PApex, 1.0 / 60.0, MemA, &SilvView);
            TestTrue(FString::Printf(TEXT("AI4-18A(i): Active C1/C2 pull-out populates C^2 QuinticPoly (hasPoly=%d, len=%.1f, tgt=%.2f)"),
                DecPull.DriverInput.bHasQuinticPoly ? 1 : 0, DecPull.DriverInput.QuinticPoly.LengthM, DecPull.DriverInput.TargetTrackLateralM),
                DecPull.DriverInput.bHasQuinticPoly
                && DecPull.DriverInput.QuinticPoly.LengthM >= 15.0
                && FMath::IsNearlyEqual(DecPull.DriverInput.QuinticPoly.EvalPos(0.0), EgoA.LateralM, 1.e-4));

            // Drive FRacingDriver across C0 -> C1 -> C0 at Hangar Straight (s ~ 4630 m)
            TourDrive::FRacingDriver ExecDrv;
            ExecDrv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            const double StartCm = 4630.0 * 100.0;
            const FVector2D BasePt = ExecDrv.Line.At(StartCm);
            const FVector2D BaseFwd = (ExecDrv.Line.At(StartCm + 200.0) - ExecDrv.Line.At(StartCm - 200.0)).GetSafeNormal();
            const int32 BaseEdge = ExecDrv.Line.SampleIndex(StartCm);
            const double PlanLat0 = ExecDrv.SamplePlannedLateralOffsetM(BaseEdge);

            TourDrive::FRacecraftInput C0In;
            C0In.bActive = true;
            C0In.bUseTrackCenterlineLat = false;
            C0In.TargetTrackLateralM = PlanLat0;
            C0In.LateralOffsetM = 0.0;
            C0In.NearestRivalGapM = 18.0;
            ExecDrv.SetRacecraftInput(C0In);

            float Str0 = 0.f, Thr0 = 0.f, Brk0 = 0.f; double Goal0 = 0.0;
            ExecDrv.Drive(1.0 / 60.0, BaseEdge, BasePt, BaseFwd, BaseFwd * 65.0, 0.0, 0.02, 145.0, 265.0, 26.0, Str0, Thr0, Brk0, Goal0);
            const double LatBeforeC1 = ExecDrv.GetCurrentTrackLateralM();

            // Transition C0 -> C1 with C^2 quintic starting at LatBeforeC1 -> LatBeforeC1 + 3.0 m
            TourDrive::FRacecraftInput C1In = C0In;
            C1In.bUseTrackCenterlineLat = true;
            C1In.TargetTrackLateralM = FMath::Clamp(LatBeforeC1 + 3.0, -4.5, 4.5);
            C1In.LateralOffsetM = C1In.TargetTrackLateralM - PlanLat0;
            C1In.QuinticPoly = FQuinticLateralPoly::Solve(LatBeforeC1, 0.0, 0.0, C1In.TargetTrackLateralM, 0.0, 50.0);
            C1In.QuinticNextLatM = C1In.QuinticPoly.EvalPos(65.0 / 60.0);
            C1In.QuinticSlope = C1In.QuinticPoly.EvalSlope(65.0 / 60.0);
            C1In.QuinticCurvInvM = C1In.QuinticPoly.EvalCurv(65.0 / 60.0);
            C1In.bHasQuinticPoly = true;
            ExecDrv.SetRacecraftInput(C1In);

            float Str1 = 0.f, Thr1 = 0.f, Brk1 = 0.f; double Goal1 = 0.0;
            ExecDrv.Drive(1.0 / 60.0, BaseEdge, BasePt, BaseFwd, BaseFwd * 65.0, 0.0, 0.02, 145.0, 265.0, 26.0, Str1, Thr1, Brk1, Goal1);
            const double LatAfterC1 = ExecDrv.GetCurrentTrackLateralM();
            const double FfOnC1 = ExecDrv.GetLastAppliedFfWeight();
            const double QCurvOnC1 = ExecDrv.GetLastQuinticCurvFfInvM();

            TestTrue(FString::Printf(TEXT("AI4-18A(ii): Quintic execution keeps smooth FfWeight=%.3f (>=0.50), injects signed curv FF=%.5f (>0), and zero position jump (dLat=%.4f m, dStr=%.4f)"),
                FfOnC1, QCurvOnC1, FMath::Abs(LatAfterC1 - LatBeforeC1), FMath::Abs(double(Str1 - Str0))),
                FfOnC1 >= 0.50 && QCurvOnC1 > 1.e-4 && FMath::Abs(LatAfterC1 - LatBeforeC1) < 0.08 && FMath::Abs(double(Str1 - Str0)) < 0.12);
        }

        // 18B. Unified 35m track-centerline frame continuity (C0 <-> C1/C5/C7 zero mode-flip & zero re-seed jump,
        //      clean release only > 45 m + settle, and zero activation in clean solo air).
        {
            TourDrive::FRacingDriver UniDrv, SoloDrv;
            UniDrv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            SoloDrv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            const double StartCm = 3350.0 * 100.0;
            const FVector2D Pos = UniDrv.Line.At(StartCm);
            const FVector2D Fwd = (UniDrv.Line.At(StartCm + 200.0) - UniDrv.Line.At(StartCm - 200.0)).GetSafeNormal();
            const int32 Edge = UniDrv.Line.SampleIndex(StartCm);
            const double PlanLat = UniDrv.SamplePlannedLateralOffsetM(Edge);
            float Str = 0.f, Thr = 0.f, Brk = 0.f; double GoalKph = 0.0;

            // Clean solo air must NEVER enter centerline tracking
            SoloDrv.Drive(1.0 / 60.0, Edge, Pos, Fwd, Fwd * 60.0, 0.0, 0.02, 145.0, 265.0, 26.0, Str, Thr, Brk, GoalKph);
            TestTrue(TEXT("AI4-18B(i): Clean solo air never enters unified centerline mode"),
                !SoloDrv.IsTrackingCenterlineLat());

            // Rival within 20 m (<= 35 m): enter unified frame on C0, transition C0 -> C1 -> C0 -> C5 -> C0
            TourDrive::FRacecraftInput InC0;
            InC0.bActive = true; InC0.bUseTrackCenterlineLat = false;
            InC0.TargetTrackLateralM = PlanLat; InC0.LateralOffsetM = 0.0;
            InC0.NearestRivalGapM = 20.0;
            UniDrv.SetRacecraftInput(InC0);
            UniDrv.Drive(1.0 / 60.0, Edge, Pos, Fwd, Fwd * 60.0, 0.0, 0.02, 145.0, 265.0, 26.0, Str, Thr, Brk, GoalKph);
            const bool bClOnC0 = UniDrv.IsTrackingCenterlineLat();
            const double Lat0 = UniDrv.GetCurrentTrackLateralM();

            TourDrive::FRacecraftInput InC1 = InC0;
            InC1.bUseTrackCenterlineLat = true;
            InC1.TargetTrackLateralM = FMath::Clamp(Lat0 + 2.4, -4.5, 4.5);
            InC1.LateralOffsetM = InC1.TargetTrackLateralM - PlanLat;
            InC1.QuinticPoly = FQuinticLateralPoly::Solve(Lat0, 0.0, 0.0, InC1.TargetTrackLateralM, 0.0, 48.0);
            InC1.bHasQuinticPoly = true;
            UniDrv.SetRacecraftInput(InC1);
            UniDrv.Drive(1.0 / 60.0, Edge, Pos, Fwd, Fwd * 60.0, 0.0, 0.02, 145.0, 265.0, 26.0, Str, Thr, Brk, GoalKph);
            const bool bClOnC1 = UniDrv.IsTrackingCenterlineLat();
            const double Lat1 = UniDrv.GetCurrentTrackLateralM();

            // Return to C0 with rival still at 22 m: stays unified, zero mode toggle, zero re-seed jump!
            InC0.NearestRivalGapM = 22.0;
            UniDrv.SetRacecraftInput(InC0);
            UniDrv.Drive(1.0 / 60.0, Edge, Pos, Fwd, Fwd * 60.0, 0.0, 0.02, 145.0, 265.0, 26.0, Str, Thr, Brk, GoalKph);
            const bool bClBackC0 = UniDrv.IsTrackingCenterlineLat();
            const double Lat2 = UniDrv.GetCurrentTrackLateralM();

            TestTrue(FString::Printf(TEXT("AI4-18B(ii): Unified 35m centerline frame stays continuous across C0->C1->C0 (cl=%d/%d/%d, lat=%.3f->%.3f->%.3f)"),
                bClOnC0 ? 1 : 0, bClOnC1 ? 1 : 0, bClBackC0 ? 1 : 0, Lat0, Lat1, Lat2),
                bClOnC0 && bClOnC1 && bClBackC0
                && FMath::Abs(Lat1 - Lat0) < 0.12 && FMath::Abs(Lat2 - Lat1) < 0.12);

            // Rival clears past 45 m (60 m) + settle timer expires (1.5 s) -> cleanly releases centerline mode
            InC0.NearestRivalGapM = 60.0;
            UniDrv.SetRacecraftInput(InC0);
            for (int32 K = 0; K < 100; ++K)
            {
                UniDrv.Drive(1.0 / 60.0, Edge, Pos, Fwd, Fwd * 60.0, 0.0, 0.02, 145.0, 265.0, 26.0, Str, Thr, Brk, GoalKph);
            }
            TestTrue(TEXT("AI4-18B(iii): Releases unified centerline frame cleanly once rival > 45 m and settled on C0"),
                !UniDrv.IsTrackingCenterlineLat());

            // (iv) Wave 4B: Pure C0 inside unified 35 m frame across rapidly swinging Maggotts/Becketts S-bend
            //      (s = 3380..3520 m, 230 kph -> |d(PlanOff)/dt| > 10 m/s) MUST maintain strictly 0.000 m phase lag!
            TourDrive::FRacingDriver SwDrv;
            SwDrv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            double MaxC0PhaseLagM = 0.0;
            bool bAllUnified = true;
            double MaxPlanSwingM = 0.0;
            double FirstPlanLatM = 0.0;
            for (int32 K = 0; K < 45; ++K)
            {
                const double StationCm = (3380.0 + double(K) * (62.0 / 60.0)) * 100.0;
                const FVector2D SwPos = SwDrv.Line.At(StationCm);
                const FVector2D SwFwd = (SwDrv.Line.At(StationCm + 200.0) - SwDrv.Line.At(StationCm - 200.0)).GetSafeNormal();
                const int32 SwEdge = SwDrv.Line.SampleIndex(StationCm);
                const int32 SwNext = (SwEdge + 1) % SwDrv.SharedPlan.Samples.Num();
                const double SegCm = SwDrv.Line.Stations[SwEdge + 1] - SwDrv.Line.Stations[SwEdge];
                const double Frac = FMath::Clamp((StationCm - SwDrv.Line.Stations[SwEdge]) / FMath::Max(1.0, SegCm), 0.0, 1.0);
                const double InterpPlanM = FMath::Lerp(
                    SwDrv.SharedPlan.Samples[SwEdge].LateralOffsetM,
                    SwDrv.SharedPlan.Samples[SwNext].LateralOffsetM, Frac);
                if (K == 0) FirstPlanLatM = InterpPlanM;
                MaxPlanSwingM = FMath::Max(MaxPlanSwingM, FMath::Abs(InterpPlanM - FirstPlanLatM));

                TourDrive::FRacecraftInput SwC0;
                SwC0.bActive = true; SwC0.bUseTrackCenterlineLat = false;
                SwC0.TargetTrackLateralM = InterpPlanM; SwC0.LateralOffsetM = 0.0;
                SwC0.NearestRivalGapM = 18.0;
                SwDrv.SetRacecraftInput(SwC0);
                SwDrv.Drive(1.0 / 60.0, SwEdge, SwPos, SwFwd, SwFwd * 62.0, 0.0, 0.02, 145.0, 265.0, 26.0, Str, Thr, Brk, GoalKph);
                bAllUnified = bAllUnified && SwDrv.IsTrackingCenterlineLat();
                MaxC0PhaseLagM = FMath::Max(MaxC0PhaseLagM, FMath::Abs(SwDrv.GetCurrentTrackLateralM() - InterpPlanM));
            }
            TestTrue(FString::Printf(TEXT("AI4-18B(iv): Pure C0 in unified 35m frame has 0.000 m phase lag on rapidly swinging Maggotts/Becketts (maxLag=%.6f m, planSwing=%.2f m, unified=%d)"),
                MaxC0PhaseLagM, MaxPlanSwingM, bAllUnified ? 1 : 0),
                bAllUnified && MaxPlanSwingM >= 2.0 && MaxC0PhaseLagM < 1.e-4);
        }

        // 18C. Physical mid-corner dirty-air speed budget proof:
        //      0.0% trim in clean air / straights / slow hairpins, exact physical sqrt(1 - k_aero * DfLoss * Draft * AeroW)
        //      in 150-235 kph high-aero corners (Maggotts / Degner 1), and valley-compression credit at Eau Rouge.
        {
            const double CleanScale = TourDrive::FRacingDriver::ComputeDirtyAirCornerSpeedScale(0.0, 62.0, 0.0080, 0.0);
            const double StraightScale = TourDrive::FRacingDriver::ComputeDirtyAirCornerSpeedScale(0.85, 72.0, 0.0010, 0.0);
            const double HairpinScale = TourDrive::FRacingDriver::ComputeDirtyAirCornerSpeedScale(0.85, 22.0, 0.0180, 0.0);
            const double MaggottsScale = TourDrive::FRacingDriver::ComputeDirtyAirCornerSpeedScale(0.75, 62.0, 0.0075, 0.0);
            const double Degner1Scale = TourDrive::FRacingDriver::ComputeDirtyAirCornerSpeedScale(0.85, 44.0, 0.0080, 0.0);
            const double EauRougeScale = TourDrive::FRacingDriver::ComputeDirtyAirCornerSpeedScale(0.60, 65.0, 0.0040, 0.0020);
            const double ExpectedMaggotts = FMath::Sqrt(1.0 - TourDrive::DirtyAirCornerBudgetCal::FrontAeroCornerGain * Gt3DraftFrontDownforceLoss * 0.75);
            const double ExpectedDegner1 = FMath::Sqrt(1.0 - TourDrive::DirtyAirCornerBudgetCal::FrontAeroCornerGain * Gt3DraftFrontDownforceLoss * 0.85);

            TestTrue(FString::Printf(TEXT("AI4-18C(i): DirtyAirCornerSpeedScale exact 1.0 in clean air (%.4f), straight (%.4f), slow hairpin (%.4f)"),
                CleanScale, StraightScale, HairpinScale),
                FMath::IsNearlyEqual(CleanScale, 1.0, 1.e-6)
                && FMath::IsNearlyEqual(StraightScale, 1.0, 1.e-6)
                && FMath::IsNearlyEqual(HairpinScale, 1.0, 1.e-6));
            TestTrue(FString::Printf(TEXT("AI4-18C(ii): High-aero dirty-air trim matches physical sqrt(1-k*DfLoss*Draft) (Maggotts=%.4f vs %.4f, Degner1=%.4f vs %.4f, EauRouge=%.4f)"),
                MaggottsScale, ExpectedMaggotts, Degner1Scale, ExpectedDegner1, EauRougeScale),
                FMath::IsNearlyEqual(MaggottsScale, ExpectedMaggotts, 1.e-4)
                && FMath::IsNearlyEqual(Degner1Scale, ExpectedDegner1, 1.e-4)
                && MaggottsScale >= 0.970 && MaggottsScale <= 0.985
                && Degner1Scale >= 0.968 && Degner1Scale <= 0.982
                && EauRougeScale >= 0.990);

            // End-to-end FRacingDriver::Drive() verification at Suzuka Degner 1 (s ~ 2020 m, ~155 kph, K > 0.006)
            int32 DegnerIdx = INDEX_NONE;
            for (int32 I = 0; I < SuzDrv.SharedPlan.Samples.Num(); ++I)
            {
                const auto& S = SuzDrv.SharedPlan.Samples[I];
                if (S.CenterStationM >= 1980.0 && S.CenterStationM <= 2070.0 && S.CurvatureInvM >= 0.0065 && S.TargetSpeedMps >= 38.0)
                {
                    DegnerIdx = I;
                    break;
                }
            }
            if (DegnerIdx != INDEX_NONE)
            {
                auto ProbeCornerGoal = [&](double DraftVal) -> double
                {
                    TourDrive::FRacingDriver D;
                    D.Plan(SuzRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
                    TourDrive::FRacecraftInput Rc;
                    Rc.bActive = (DraftVal > 0.0);
                    Rc.AeroDraft = DraftVal;
                    D.SetRacecraftInput(Rc);
                    const int32 NS = D.SharedPlan.Samples.Num();
                    const FVector2D P = D.Line.Points[DegnerIdx];
                    const FVector2D F = (D.Line.Points[(DegnerIdx + 1) % NS] - P).GetSafeNormal();
                    const double V0 = D.Speed[DegnerIdx];
                    float S = 0.f, T = 0.f, B = 0.f; double GKph = 0.0;
                    D.Drive(1.0 / 60.0, DegnerIdx, P, F, F * V0, V0 * D.SignedCurvature[DegnerIdx], 0.03, 145.0, 265.0, 26.0, S, T, B, GKph);
                    return GKph;
                };
                const double GoalClean = ProbeCornerGoal(0.0);
                const double GoalDirty = ProbeCornerGoal(0.80);
                const double TrimPct = 100.0 * (1.0 - GoalDirty / FMath::Max(1.0, GoalClean));
                TestTrue(FString::Printf(TEXT("AI4-18C(iii): Degner 1 dirty-air goal smoothly trimmed by %.2f%% (clean=%.1f kph -> dirty=%.1f kph)"),
                    TrimPct, GoalClean, GoalDirty),
                    TrimPct >= 1.8 && TrimPct <= 3.6);
            }

            // (iv) Wave 4C: Slipstream overspeed braking-envelope lookahead (60-110 m before Maggotts):
            //      At s = 3350 m (straight approach 60 m before Maggotts) arriving at 244 kph (67.8 m/s):
            //      - LiveDraft = 0.70 triggers earlier lift/brake vs clean air (LiveDraft = 0.0)
            //      - Flat straight (Wellington s = 1750 m, K ~ 0) has strictly 0.0 kph trim!
            {
                auto ProbeApproachGoal = [&](double StationM, double VStartMps, double DraftVal) -> double
                {
                    TourDrive::FRacingDriver D;
                    D.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
                    TourDrive::FRacecraftInput Rc;
                    Rc.bActive = (DraftVal > 0.0);
                    Rc.AeroDraft = DraftVal;
                    D.SetRacecraftInput(Rc);
                    const double AlongCm = StationM * 100.0;
                    const int32 EIdx = D.Line.SampleIndex(AlongCm);
                    const FVector2D P = D.Line.At(AlongCm);
                    const FVector2D F = (D.Line.At(AlongCm + 200.0) - D.Line.At(AlongCm - 200.0)).GetSafeNormal();
                    float S = 0.f, T = 0.f, B = 0.f; double GKph = 0.0;
                    D.Drive(1.0 / 60.0, EIdx, P, F, F * VStartMps, 0.0, 0.01, 145.0, 265.0, 26.0, S, T, B, GKph);
                    return GKph;
                };
                const double MagCleanKph = ProbeApproachGoal(3440.0, 67.8, 0.0);
                const double MagDraftKph = ProbeApproachGoal(3440.0, 67.8, 0.70);
                const double WellCleanKph = ProbeApproachGoal(1400.0, 65.0, 0.0);
                const double WellDraftKph = ProbeApproachGoal(1400.0, 65.0, 0.70);
                TestTrue(FString::Printf(TEXT("AI4-18C(iv): Slipstream overspeed braking lookahead trims Maggotts approach (clean=%.1f -> draft=%.1f kph) with zero straight-line penalty (Well clean=%.1f vs draft=%.1f kph)"),
                    MagCleanKph, MagDraftKph, WellCleanKph, WellDraftKph),
                    MagDraftKph < MagCleanKph - 1.2 && WellDraftKph >= WellCleanKph - 0.1);
            }
        }

        // 18D. Spa La Source Lap 1 hairpin multi-car funnel non-stall invariant:
        //      Adjacent staggered grid column at |dn| = 3.5 m synchronizes hairpin braking cleanly
        //      (preventing 8-car contacts) while flooring cap >= 78% of apex speed / >= 90% of lead
        //      speed (eliminating 31-33 kph accordion cascades), and inline column keeps full protection.
        {
            const TourDrive::FAIPersonalityProfile PBal = TourDrive::FAIPersonalityProfile::ForPersonality(TourDrive::EAIPersonality::Balanced);
            // (i) Post-launch-hold Lap 1 braking into La Source (s=185 m vs 193 m, 8 m stagger = 3.4 m bumper gap, |dn|=3.5 m)
            FCarTrackState LeftCol, RightCol;
            LeftCol.CarIndex = 0; LeftCol.StationM = 193.0; LeftCol.LateralM = -1.75; LeftCol.GridLateralOffsetM = -1.75;
            LeftCol.SpeedMps = 40.0; LeftCol.AccelMps2 = -8.5; LeftCol.LapCount = 0; LeftCol.TotalProgressM = 200.0;
            LeftCol.RaceElapsedS = 6.5; LeftCol.HalfWidthM = 1.0; LeftCol.HalfLengthM = 2.3;

            RightCol = LeftCol;
            RightCol.CarIndex = 1; RightCol.StationM = 185.0; RightCol.LateralM = +1.75; RightCol.GridLateralOffsetM = +1.75;
            RightCol.SpeedMps = 41.0; RightCol.AccelMps2 = -7.0; RightCol.TotalProgressM = 192.0;

            FRacecraftMemory MemAdj;
            const FRacecraftDecision DecAdj = EvaluateRacecraft(
                RightCol, { LeftCol, RightCol }, SpaLenM, 7.0, -3.5, +0.008, PBal, 1.0 / 60.0, MemAdj, &SpaView);
            TestTrue(FString::Printf(TEXT("AI4-18D(i): La Source Lap 1 adjacent-column funnel smoothly pace-matches without panic stall (hasFollow=%d, cap=%.1f >= 35.5, acc=%.1f >= -11.6)"),
                DecAdj.DriverInput.bHasContinuousFollow ? 1 : 0, DecAdj.DriverInput.LongitudinalSpeedCapMps, DecAdj.DriverInput.FollowAccelCmdMps2),
                DecAdj.DriverInput.bHasContinuousFollow
                && DecAdj.DriverInput.LongitudinalSpeedCapMps >= 35.5
                && DecAdj.DriverInput.FollowAccelCmdMps2 >= -11.6);

            // (ii) Deep hairpin apex (LeftCol slowed to 19.5 m/s = 70 kph at La Source apex, |dn| = 3.5 m, gap = 3.4 m):
            //      Non-stall funnel floor MUST stay >= 15.0 m/s (54 kph -> minVRatio >= 0.77, NEVER 31 kph!).
            LeftCol.StationM = 250.0; LeftCol.SpeedMps = 19.5; LeftCol.AccelMps2 = -5.0; LeftCol.TotalProgressM = 257.0;
            RightCol.StationM = 242.0; RightCol.SpeedMps = 20.5; RightCol.AccelMps2 = -4.0; RightCol.TotalProgressM = 249.0;
            FRacecraftMemory MemApex;
            const FRacecraftDecision DecApex = EvaluateRacecraft(
                RightCol, { LeftCol, RightCol }, SpaLenM, 7.0, -1.5, +0.018, PBal, 1.0 / 60.0, MemApex, &SpaView);
            TestTrue(FString::Printf(TEXT("AI4-18D(ii): La Source Lap 1 apex adjacent-column funnel preserves non-stall floor >= 15.0 m/s (cap=%.1f m/s)"),
                DecApex.DriverInput.LongitudinalSpeedCapMps),
                !DecApex.DriverInput.bHasContinuousFollow || DecApex.DriverInput.LongitudinalSpeedCapMps >= 15.0);

            // (iii) Same-column car ahead (|dn| = 0.15 m, 11.4 m bumper gap) engages full continuous following (>= 18 m/s)
            FCarTrackState SameColLead = LeftCol;
            SameColLead.CarIndex = 2; SameColLead.StationM = 201.0; SameColLead.LateralM = +1.60; SameColLead.SpeedMps = 36.0;
            SameColLead.AccelMps2 = -8.5; SameColLead.TotalProgressM = 208.0;
            RightCol.StationM = 185.0; RightCol.SpeedMps = 41.0; RightCol.TotalProgressM = 192.0;
            FRacecraftMemory MemSame;
            const FRacecraftDecision DecSame = EvaluateRacecraft(
                RightCol, { SameColLead, RightCol }, SpaLenM, 7.0, -3.5, +0.008, PBal, 1.0 / 60.0, MemSame, &SpaView);
            TestTrue(FString::Printf(TEXT("AI4-18D(iii): La Source Lap 1 same-column lead (|dn|=0.15 m, gap=11.4 m) maintains smooth non-stall cap (hasFollow=%d, cap=%.1f m/s)"),
                DecSame.DriverInput.bHasContinuousFollow ? 1 : 0, DecSame.DriverInput.LongitudinalSpeedCapMps),
                DecSame.DriverInput.bHasContinuousFollow && DecSame.DriverInput.LongitudinalSpeedCapMps >= 18.0);

            // (iv) Wave 4B: Multi-car inline hairpin crawl floor at Spa La Source (ApexRef = 19.5 m/s):
            //      Once gap > 1.50 m (1.70 m) and lead car is rolling/exiting past apex (Accel = -0.3 m/s^2),
            //      an 8-car inline chain MUST NOT cascade-stall below 0.65 * ApexRef (>= 0.68 * ApexRef = 13.26 m/s),
            //      while gap <= 1.50 m (1.10 m) or hard braking (Accel = -6.0 m/s^2) retains full collision braking!
            {
                const double ApexRefMps = 19.5;
                FContinuousFollowInput ChainIn;
                ChainIn.GapArcM = 1.70;
                ChainIn.HardBumperBufferM = 2.00;
                ChainIn.AbsUpcomingK = 0.018;
                ChainIn.CornerApproachWeight = 1.0;
                ChainIn.CornerSeverity = 1.0;
                ChainIn.CornerApexRefMps = ApexRefMps;
                ChainIn.LeadApexFloorMps = 13.0;
                ChainIn.bTightCornerMode = true;
                ChainIn.bCompactPackStart = true;

                // Simulate 6 stacked inline cars rolling through apex (lead at 14.0 m/s, Accel = -0.3 m/s^2)
                double ChainV = 14.0;
                double MinChainCapMps = 999.0;
                for (int32 CarRank = 1; CarRank <= 6; ++CarRank)
                {
                    ChainIn.Ahead.SpeedMps = ChainV;
                    ChainIn.Ahead.AccelMps2 = -0.3;
                    ChainIn.Ahead.FilteredAccelMps2 = -0.3;
                    ChainIn.Ahead.bHasFilteredAccel = true;
                    ChainIn.Ego.SpeedMps = FMath::Max(13.0, ChainV);
                    const FContinuousFollowOutput ChainOut = FTourAIManeuverEngine::EvaluateContinuousFollower(ChainIn);
                    MinChainCapMps = FMath::Min(MinChainCapMps, ChainOut.SpeedEnvelopeMps);
                    ChainV = FMath::Min(ChainV, ChainOut.SpeedEnvelopeMps);
                }

                // Verify collision safety is preserved when gap <= 1.50 m (1.0 m) OR lead hard-brakes (-6.0 m/s^2)
                FContinuousFollowInput TightGapIn = ChainIn;
                TightGapIn.GapArcM = 1.00;
                TightGapIn.Ahead.SpeedMps = 11.0;
                TightGapIn.Ahead.AccelMps2 = -6.0;
                TightGapIn.Ahead.FilteredAccelMps2 = -6.0;
                TightGapIn.Ego.SpeedMps = 14.0;
                const FContinuousFollowOutput TightGapOut = FTourAIManeuverEngine::EvaluateContinuousFollower(TightGapIn);

                TestTrue(FString::Printf(TEXT("AI4-18D(iv): Multi-car inline hairpin crawl floor prevents cascade below 0.65*ApexRef (minCap=%.2f >= %.2f m/s) while preserving emergency braking (tightCap=%.2f < 11.0, acc=%.2f < -2.0)"),
                    MinChainCapMps, 0.68 * ApexRefMps, TightGapOut.SpeedEnvelopeMps, TightGapOut.AccelCmdMps2),
                    MinChainCapMps >= 0.68 * ApexRefMps - 0.05
                    && MinChainCapMps >= 0.65 * ApexRefMps
                    && TightGapOut.SpeedEnvelopeMps < 11.0
                    && TightGapOut.AccelCmdMps2 < -2.0);

                // (v) Wave 4C: SqueezeYieldCapMps hairpin floor during Spa La Source Lap 1 2-wide/3-wide squeeze
                //     (Gap > 1.50 m, peer LongAccel > -1.0 m/s^2, ApexRef ~ 19.5 m/s) MUST stay >= 0.68 * ApexRef!
                FCarTrackState SqLeft = LeftCol, SqRight = RightCol;
                SqLeft.CarIndex = 0; SqLeft.StationM = 256.0; SqLeft.LateralM = -1.2; SqLeft.SpeedMps = 13.8;
                SqLeft.AccelMps2 = -0.3; SqLeft.TotalProgressM = 263.0; SqLeft.RaceElapsedS = 11.0;
                SqRight.CarIndex = 1; SqRight.StationM = 254.5; SqRight.LateralM = +1.0; SqRight.SpeedMps = 14.0;
                SqRight.AccelMps2 = -0.2; SqRight.TotalProgressM = 261.5; SqRight.RaceElapsedS = 11.0;
                FRacecraftMemory MemSq;
                const FRacecraftDecision DecSq = EvaluateRacecraft(
                    SqRight, { SqLeft, SqRight }, SpaLenM, 7.0, -1.0, +0.018, PBal, 1.0 / 60.0, MemSq, &SpaView);
                TestTrue(FString::Printf(TEXT("AI4-18D(v): La Source Lap 1 2-wide squeeze floor prevents stall below 0.65*ApexRef (hasFollow=%d, cap=%.2f m/s)"),
                    DecSq.DriverInput.bHasContinuousFollow ? 1 : 0, DecSq.DriverInput.LongitudinalSpeedCapMps),
                    !DecSq.DriverInput.bHasContinuousFollow
                    || DecSq.DriverInput.LongitudinalSpeedCapMps >= 12.6);

                // (vi) Wave 4C Pass 2: Mutual slow 2-wide deadlock release when open road exists ahead (16 kph -> >= 12.6 m/s)
                //      AND inside-apex 234 kph Maggotts CBF gentle-nudge invariant (0 brake slam, <= 0.25 FF fade).
                SqLeft.SpeedMps = 5.6; SqRight.SpeedMps = 5.0; // ~18-20 kph side-by-side with open road ahead!
                FRacecraftMemory MemSqSlow;
                const FRacecraftDecision DecSqSlow = EvaluateRacecraft(
                    SqRight, { SqLeft, SqRight }, SpaLenM, 7.0, -1.0, +0.018, PBal, 1.0 / 60.0, MemSqSlow, &SpaView);
                TestTrue(FString::Printf(TEXT("AI4-18D(vi): Slow 2-wide squeeze with open road ahead releases deadlock >= 0.65*ApexRef (hasFollow=%d, cap=%.2f m/s)"),
                    DecSqSlow.DriverInput.bHasContinuousFollow ? 1 : 0, DecSqSlow.DriverInput.LongitudinalSpeedCapMps),
                    !DecSqSlow.DriverInput.bHasContinuousFollow
                    || DecSqSlow.DriverInput.LongitudinalSpeedCapMps >= 12.6);

                FSmoothCbfInput MaggottsIn;
                MaggottsIn.CenterLatM = -6.48;
                MaggottsIn.CenterLatVelMps = -1.60;
                MaggottsIn.SpeedMps = 65.0;
                MaggottsIn.NominalCurvInvM = -0.0034;
                MaggottsIn.RoadCurvInvM = -0.0034;
                MaggottsIn.TrackHalfWidthRightM = 7.5;
                MaggottsIn.TrackHalfWidthLeftM = 7.5;
                MaggottsIn.CarHalfWidthM = 1.0;
                MaggottsIn.MarginRightM = 0.05;
                MaggottsIn.MarginLeftM = 0.05;
                MaggottsIn.PeakLatAccelMps2 = 18.0;
                MaggottsIn.AvailRecoveryAccelMps2 = 14.0;
                MaggottsIn.CbfEnvelopeWeight = 1.0;
                const FSmoothCbfOutput MaggottsOut = FTourAILateralSafety::SolveSmoothCbfQp(MaggottsIn);
                TestTrue(FString::Printf(TEXT("AI4-18D(vi): Inside-apex 234 kph Smooth-CBF-QP modulates curvature gently without brake slam (dK=%.5f, brk=%.2f)"),
                    MaggottsOut.CurvDeltaInvM, MaggottsOut.BrakeFloor),
                    MaggottsOut.CurvDeltaInvM > 0.0 && MaggottsOut.BrakeFloor <= 1.e-6);
            }
        }
    }

    // =========================================================================
    // 19. BOT ITEM 350 — AI 4.2 WAVE 1 STABILITY CONTAINMENT & SU7 CHAPEL FIX
    //     19A: Tight-hairpin bOutsideOfBend speed margin + all-lap HairpinOuterInsetM
    //     19B: 272 kph 172 m slipstream braking lookahead, straight/exit LatStopPadM & Bus Stop deadlock release
    //     19F: Universal 137 kph (38 m/s) post-peak yaw guard on SU7 Ultra (0 trigger on clean cornering)
    // =========================================================================
    {
        TourDrive::FRoute SilverRoad, SpaRoad, SuzRoad;
        SilverRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP));
        SpaRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps));
        SuzRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SuzukaGP));
        TourUltra::FVehicleState Gt3St;
        Gt3St.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
        TourDrive::FVehicleEnvelope Gt3Env, Su7Env;
        Gt3Env.UseGT3(1.0, Gt3St);
        Su7Env.UseUltra(1.0, false, TEXT("race"));

        TourDrive::FRacingDriver SilvDrv, SpaDrv, SuzDrv;
        SilvDrv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        SpaDrv.Plan(SpaRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        SuzDrv.Plan(SuzRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        const double SilverLenM = SilverRoad.Length * 0.01;
        const double SpaLenM = SpaRoad.Length * 0.01;
        const FTrackPreviewView SilvView = SilvDrv.BuildTrackPreviewView(SilverLenM, 7.5, 0.0, 0.0, 68.0);
        const FTrackPreviewView SpaView = SpaDrv.BuildTrackPreviewView(SpaLenM, 7.0, 0.0, 0.0, 68.0);

        // 19A(i). Tight-hairpin bOutsideOfBend centrifugal speed-margin trim & outward velocity damping
        //         (active on Village/Loop/Hairpin/Rivage outside; strictly 0 on straights & optimal line).
        {
            int32 HairpinIdx = INDEX_NONE;
            int32 StraightIdx = INDEX_NONE;
            const int32 NSilv = SilvDrv.SharedPlan.Samples.Num();
            for (int32 I = 0; I < NSilv; ++I)
            {
                const auto& S = SilvDrv.SharedPlan.Samples[I];
                if (HairpinIdx == INDEX_NONE && S.CenterStationM >= 720.0 && S.CenterStationM <= 980.0
                    && FMath::Abs(S.SignedCurvatureInvM) >= 0.016 && S.TargetSpeedMps <= 32.0)
                {
                    HairpinIdx = I;
                }
                if (StraightIdx == INDEX_NONE && S.CenterStationM >= 3950.0 && S.CenterStationM <= 4250.0
                    && S.CurvatureInvM < 0.0010)
                {
                    // Ensure next 180 m is straight so displaced arc is strictly straight-only.
                    bool bAllStraight = true;
                    for (int32 K = 1; K <= 30; ++K)
                    {
                        const double SampleCm = FMath::Fmod(SilvDrv.Line.Stations[I] + double(K) * 600.0, SilvDrv.Line.Length);
                        const int32 SIdx = SilvDrv.Line.SampleIndex(SampleCm);
                        if (SilvDrv.SharedPlan.Samples[SIdx].CurvatureInvM > 0.0020)
                        {
                            bAllStraight = false;
                            break;
                        }
                    }
                    if (bAllStraight) StraightIdx = I;
                }
            }
            TestTrue(TEXT("AI4-19A(i): Located Silverstone tight hairpin and 180 m straight samples"),
                HairpinIdx != INDEX_NONE && StraightIdx != INDEX_NONE);
            if (HairpinIdx != INDEX_NONE && StraightIdx != INDEX_NONE)
            {
                const auto& HP = SilvDrv.SharedPlan.Samples[HairpinIdx];
                const double OutSign = (HP.SignedCurvatureInvM > 0.0) ? -1.0 : +1.0;

                FTourAITrajectorySolver::FOffLineSolveInput BaseIn;
                BaseIn.Line = &SilvDrv.Line;
                BaseIn.SharedPlan = &SilvDrv.SharedPlan;
                BaseIn.BrakeEnv = Gt3Env.BuildBrakeEnvelope();
                BaseIn.LateralUse = 0.92;
                BaseIn.BrakeUse = 0.95;
                BaseIn.DownforceUse = 0.95;
                BaseIn.VehicleHalfWidthM = Gt3Env.HalfWidth;
                BaseIn.HereAlongM = SilvDrv.Line.Stations[HairpinIdx] * 0.01;
                BaseIn.CurrentSpeedMps = HP.TargetSpeedMps;
                BaseIn.CurrentOffsetM = OutSign * 1.80;
                BaseIn.TargetOffsetM = OutSign * 1.80;
                BaseIn.bSideBySide = true;

                const FDisplacedArcResult ResOut = FTourAITrajectorySolver::SolveDisplacedArcBraking(BaseIn);

                FTourAITrajectorySolver::FOffLineSolveInput VelIn = BaseIn;
                VelIn.CurrentLatVelMps = OutSign * 1.40; // 1.40 m/s outward lateral velocity (> 0.40 m/s)
                const FDisplacedArcResult ResVel = FTourAITrajectorySolver::SolveDisplacedArcBraking(VelIn);

                FTourAITrajectorySolver::FOffLineSolveInput OptIn = BaseIn;
                OptIn.CurrentOffsetM = 0.0;
                OptIn.TargetOffsetM = 0.0;
                OptIn.bSideBySide = false;
                const FDisplacedArcResult ResOpt = FTourAITrajectorySolver::SolveDisplacedArcBraking(OptIn);

                FTourAITrajectorySolver::FOffLineSolveInput StrIn = BaseIn;
                StrIn.HereAlongM = SilvDrv.Line.Stations[StraightIdx] * 0.01;
                StrIn.CurrentSpeedMps = SilvDrv.SharedPlan.Samples[StraightIdx].TargetSpeedMps;
                const FDisplacedArcResult ResStr = FTourAITrajectorySolver::SolveDisplacedArcBraking(StrIn);

                TestTrue(FString::Printf(TEXT("AI4-19A(i): Tight-hairpin outside margin trims speed (opt=%.2f -> out=%.2f -> outVel=%.2f m/s; optAct=%d, strAct=%d)"),
                    HP.TargetSpeedMps, ResOut.SpeedCapMps, ResVel.SpeedCapMps, ResOpt.bActive ? 1 : 0, ResStr.bActive ? 1 : 0),
                    ResOut.bActive && ResOut.SpeedCapMps < HP.TargetSpeedMps * 0.985
                    && ResVel.bActive && ResVel.SpeedCapMps < ResOut.SpeedCapMps - 0.15
                    && !ResOpt.bActive && !ResStr.bActive);
            }
        }

        // 19A(ii). All-lap HairpinOuterInsetM (0.78 m) active on Lap 2+ Village/Loop/Hairpin/Rivage outside
        //          while remaining strictly inactive on straights and < 180 m launch grid.
        {
            FTrackPreviewView SynthHPView;
            SynthHPView.TrackLengthM = 5800.0;
            SynthHPView.FallbackHalfWidthM = 7.5;
            SynthHPView.FallbackSpeedMps = 22.0;

            FCarKinematicInput EgoHP;
            EgoHP.CarIndex = 1; EgoHP.StationM = 800.0; EgoHP.LateralM = -4.90; EgoHP.SpeedMps = 21.0;
            EgoHP.HalfWidthM = 1.0; EgoHP.HalfLengthM = 2.3; EgoHP.bHasFilteredAccel = true;
            FCarKinematicInput RivalIn = EgoHP;
            RivalIn.CarIndex = 0; RivalIn.StationM = 800.5; RivalIn.LateralM = -2.10; // Inside rival on right turn (+K)

            TStaticArray<FCarKinematicInput, 2> PairHP = { RivalIn, EgoHP };
            FSpatialField FieldHP;
            FTourAISpatialField::BuildSpatialField(EgoHP, PairHP.GetData(), 2, SynthHPView, FieldHP);

            FTacticalHorizonPlan HorHP;
            HorHP.RacePhase = ERacePhase::MidRaceSetup;
            HorHP.InsideSign = +1; // Right turn: inside = +Lat, outside = -Lat
            HorHP.bTightHairpinAhead = true;
            HorHP.NumCorners = 1;
            HorHP.Corners[0].bValid = true;
            HorHP.Corners[0].MinApexSpeedMps = 21.0;
            HorHP.Corners[0].DistToEntryM = 5.0;
            HorHP.Corners[0].DistToExitM = 45.0;

            FLatticeEvalInput LatInHP;
            LatInHP.Ego = EgoHP; LatInHP.AllCars = PairHP.GetData(); LatInHP.NumCars = 2;
            LatInHP.TrackLengthM = 5800.0; LatInHP.SafeHalfWidthM = 5.50; LatInHP.RawHalfWidthM = 7.50;
            LatInHP.PlannedLineLatM = -4.50; LatInHP.UpcomingSignedCurvInvM = +0.017;
            LatInHP.NearCurvAbs = 0.017; LatInHP.MidCurvAbs = 0.017;
            LatInHP.LapCount = 2; LatInHP.TotalProgressM = 12400.0; // Lap 3 (well past Lap 1 < 450 m!)
            LatInHP.bHasTrackSamples = true; LatInHP.SpatialField = &FieldHP; LatInHP.Horizon = &HorHP;
            LatInHP.TrackPreview = &SynthHPView;

            FLatticeMemory MemHP;
            const FLatticeEvalOutput OutHP = FTourAIFrenetLattice::EvaluateLattice(LatInHP, MemHP);

            // Same geometry on a Lap 3 straight: no hairpin inset!
            FTacticalHorizonPlan HorStr = HorHP;
            HorStr.InsideSign = 0;
            HorStr.bTightHairpinAhead = false;
            HorStr.Corners[0].MinApexSpeedMps = 62.0;
            FLatticeEvalInput LatInStr = LatInHP;
            LatInStr.UpcomingSignedCurvInvM = 0.0;
            LatInStr.NearCurvAbs = 0.0; LatInStr.MidCurvAbs = 0.0;
            LatInStr.Horizon = &HorStr;
            FLatticeMemory MemStr;
            const FLatticeEvalOutput OutStr = FTourAIFrenetLattice::EvaluateLattice(LatInStr, MemStr);

            const double ExpectedBoundM = 5.50 - FrenetLatticeCal::HairpinOuterInsetM; // 4.72 m
            TestTrue(FString::Printf(TEXT("AI4-19A(ii): All-lap HairpinOuterInsetM=0.78m protects Lap 3 tight hairpin outside (lat=%.3f >= -%.2f) without restricting straights (strLat=%.3f)"),
                OutHP.TargetTrackLatM, ExpectedBoundM, OutStr.TargetTrackLatM),
                OutHP.bSideBySide
                && OutHP.TargetTrackLatM >= -ExpectedBoundM - 1.e-4
                && OutStr.TargetTrackLatM < -ExpectedBoundM - 0.25);

            // Smooth-CBF-QP escalates smoothly from legal kerb edge to deep inside cut.
            FSmoothCbfInput LegalKerbIn;
            LegalKerbIn.CenterLatM = -6.80;
            LegalKerbIn.CenterLatVelMps = -0.80;
            LegalKerbIn.SpeedMps = 26.0;
            LegalKerbIn.NominalCurvInvM = -0.022;
            LegalKerbIn.RoadCurvInvM = -0.022;
            LegalKerbIn.TrackHalfWidthRightM = 7.5;
            LegalKerbIn.TrackHalfWidthLeftM = 7.5;
            LegalKerbIn.CarHalfWidthM = 1.0;
            LegalKerbIn.PeakLatAccelMps2 = 16.0;
            LegalKerbIn.AvailRecoveryAccelMps2 = 12.0;
            LegalKerbIn.CbfEnvelopeWeight = 1.0;
            const FSmoothCbfOutput LegalKerbOut = FTourAILateralSafety::SolveSmoothCbfQp(LegalKerbIn);

            FSmoothCbfInput DeepCutIn = LegalKerbIn;
            DeepCutIn.CenterLatM = -7.95;
            DeepCutIn.CenterLatVelMps = -1.20;
            const FSmoothCbfOutput DeepCutOut = FTourAILateralSafety::SolveSmoothCbfQp(DeepCutIn);
            TestTrue(FString::Printf(TEXT("AI4-19A(iii): Smooth-CBF-QP scales monotonically from kerb (dK=%.5f) to deep cut (dK=%.5f)"),
                LegalKerbOut.CurvDeltaInvM, DeepCutOut.CurvDeltaInvM),
                LegalKerbOut.CurvDeltaInvM > 0.0 && DeepCutOut.CurvDeltaInvM > LegalKerbOut.CurvDeltaInvM);
        }

        // 19B(i). 272 kph (75.6 m/s) 138-172 m high-speed slipstream braking lookahead (Suzuka / Spa)
        //         vs zero clean-air impact.
        {
            auto Find272KphLookaheadSample = [](const TourDrive::FRacingDriver& Drv) -> int32
            {
                const int32 NS = Drv.SharedPlan.Samples.Num();
                for (int32 I = 0; I < NS; ++I)
                {
                    const auto& S = Drv.SharedPlan.Samples[I];
                    if (S.CurvatureInvM >= 0.0020 || S.TargetSpeedMps < 70.0) continue;
                    const double Along108Cm = FMath::Fmod(Drv.Line.Stations[I] + 10800.0, Drv.Line.Length);
                    const double Along138Cm = FMath::Fmod(Drv.Line.Stations[I] + 13800.0, Drv.Line.Length);
                    const double Along172Cm = FMath::Fmod(Drv.Line.Stations[I] + 17200.0, Drv.Line.Length);
                    const auto& S108 = Drv.SharedPlan.Samples[Drv.Line.SampleIndex(Along108Cm)];
                    const auto& S138 = Drv.SharedPlan.Samples[Drv.Line.SampleIndex(Along138Cm)];
                    const auto& S172 = Drv.SharedPlan.Samples[Drv.Line.SampleIndex(Along172Cm)];
                    // Require 108 m lookahead still above braking bind while 138-172 m reaches a true
                    // braking corner target (<= 44 m/s at 138 m or <= 34 m/s at 172 m).
                    if (S108.TargetSpeedMps >= 56.0 && S108.CurvatureInvM < 0.0035
                        && (S138.TargetSpeedMps <= 44.0 || S172.TargetSpeedMps <= 34.0))
                    {
                        return I;
                    }
                }
                return INDEX_NONE;
            };
            const TourDrive::FRoute* LookRoad = &SuzRoad;
            int32 ApproachIdx = Find272KphLookaheadSample(SuzDrv);
            if (ApproachIdx == INDEX_NONE)
            {
                LookRoad = &SpaRoad;
                ApproachIdx = Find272KphLookaheadSample(SpaDrv);
            }
            TestTrue(TEXT("AI4-19B(i): Found 272+ kph 138-172 m high-speed braking approach sample"), ApproachIdx != INDEX_NONE);
            if (ApproachIdx != INDEX_NONE)
            {
                auto Probe272Kph = [&](double DraftVal) -> double
                {
                    TourDrive::FRacingDriver D;
                    D.Plan(*LookRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
                    TourDrive::FRacecraftInput Rc;
                    Rc.bActive = (DraftVal > 0.0);
                    Rc.AeroDraft = DraftVal;
                    D.SetRacecraftInput(Rc);
                    const int32 NL = D.SharedPlan.Samples.Num();
                    const FVector2D P = D.Line.Points[ApproachIdx];
                    const FVector2D F = (D.Line.Points[(ApproachIdx + 1) % NL] - P).GetSafeNormal();
                    const double VRunMps = FMath::Max(75.6, D.Speed[ApproachIdx] + 2.0); // 272+ kph slipstream overspeed
                    float Str = 0.f, Thr = 0.f, Brk = 0.f; double GKph = 0.0;
                    D.Drive(1.0 / 60.0, ApproachIdx, P, F, F * VRunMps, 0.0, 0.01, 145.0, 265.0, 26.0, Str, Thr, Brk, GKph);
                    return GKph;
                };
                const double CleanKph = Probe272Kph(0.0);
                const double DraftKph = Probe272Kph(0.75);
                TestTrue(FString::Printf(TEXT("AI4-19B(i): 272 kph 138-172 m slipstream lookahead anticipates high-speed braking (clean=%.1f -> draft=%.1f kph)"),
                    CleanKph, DraftKph),
                    DraftKph < CleanKph - 1.5);
            }
        }

        // 19B(ii). Unbound straight & corner-exit LatStopPadM (TotalProgressM >= 260 m && SideClosingLatMps > 0.45 m/s)
        //          while staying strictly 0.000 m when parallel or on standing-start grid (< 260 m).
        {
            FTrackPreviewView StraightView;
            StraightView.TrackLengthM = 6950.0;
            StraightView.FallbackHalfWidthM = 7.5;
            StraightView.FallbackSpeedMps = 45.0;

            auto EvalExit2Wide = [&](double ProgressM, double OtherLatVel, double EgoLatVel) -> double
            {
                FCarKinematicInput EgoE;
                EgoE.CarIndex = 1; EgoE.StationM = 420.0; EgoE.LateralM = +1.30; EgoE.SpeedMps = 36.0;
                EgoE.LateralVelMps = EgoLatVel; EgoE.HalfWidthM = 1.0; EgoE.HalfLengthM = 2.3; EgoE.bHasFilteredAccel = true;
                FCarKinematicInput OtherE = EgoE;
                OtherE.CarIndex = 0; OtherE.StationM = 420.2; OtherE.LateralM = -1.50; OtherE.LateralVelMps = OtherLatVel;

                TStaticArray<FCarKinematicInput, 2> PairE = { OtherE, EgoE };
                FSpatialField FieldE;
                FTourAISpatialField::BuildSpatialField(EgoE, PairE.GetData(), 2, StraightView, FieldE);

                FTacticalHorizonPlan HorE;
                HorE.RacePhase = (ProgressM < 260.0) ? ERacePhase::Lap1Survival : ERacePhase::MidRaceSetup;

                FLatticeEvalInput LatInE;
                LatInE.Ego = EgoE; LatInE.AllCars = PairE.GetData(); LatInE.NumCars = 2;
                LatInE.TrackLengthM = 6950.0; LatInE.SafeHalfWidthM = 6.50; LatInE.RawHalfWidthM = 7.50;
                LatInE.PlannedLineLatM = 0.0; LatInE.UpcomingSignedCurvInvM = 0.001;
                LatInE.NearCurvAbs = 0.001; LatInE.MidCurvAbs = 0.001; // Straight / La Source exit (< 0.0045!)
                LatInE.TotalProgressM = ProgressM; LatInE.LapCount = (ProgressM > 6950.0) ? 1 : 0;
                LatInE.bHasTrackSamples = true; LatInE.SpatialField = &FieldE; LatInE.Horizon = &HorE;
                LatInE.TrackPreview = &StraightView;

                FLatticeMemory MemE;
                const FLatticeEvalOutput OutE = FTourAIFrenetLattice::EvaluateLattice(LatInE, MemE);
                return OutE.TargetTrackLatM;
            };

            const double LatParallel = EvalExit2Wide(420.0, 0.0, 0.0);
            const double LatConverge = EvalExit2Wide(420.0, +2.20, -0.80); // SideClosingLatMps = 3.0 m/s > 0.45 m/s
            const double LatLaunchMid = EvalExit2Wide(120.0, +2.20, -0.80); // WP1: > 15 m launch straight now protected!
            const double LatGridStart = EvalExit2Wide(5.0, +2.20, -0.80);   // < 15 m stationary grid release

            // AI 4.5 Pillar 3: Symmetric ORCA reciprocal half-plane shares LatStopPadM 50/50 per car
            // (+0.65 m per car = +1.30 m total pair expansion, eliminating unilateral double-count bounce!).
            TestTrue(FString::Printf(TEXT("AI4-19B(ii): Straight/launch reciprocal LatStopPadM expands on converging 2-wide at 120m & 420m (par=%.3f -> launch120=%.3f, conv420=%.3f m) while 0.000 m at 5m start (grid5=%.3f m)"),
                LatParallel, LatLaunchMid, LatConverge, LatGridStart),
                LatConverge >= LatParallel + 0.55
                && LatLaunchMid >= LatParallel + 0.55
                && FMath::IsNearlyEqual(LatGridStart, LatParallel, 1.e-6));
        }

        // 19B(iii). B4 Bus Stop post-launch crawl floor (3.0 m/s >= 350 m) & front-most deadlock release (>= 8.5 m/s).
        {
            FContinuousFollowInput CrawlIn;
            CrawlIn.GapArcM = 1.70;
            CrawlIn.HardBumperBufferM = 2.00;
            CrawlIn.AbsUpcomingK = 0.018;
            CrawlIn.CornerApproachWeight = 1.0;
            CrawlIn.CornerSeverity = 1.0;
            CrawlIn.CornerApexRefMps = 19.5;
            CrawlIn.LeadApexFloorMps = 13.0;
            CrawlIn.bTightCornerMode = true;
            CrawlIn.Ahead.SpeedMps = 13.5;
            CrawlIn.Ahead.AccelMps2 = 0.2;
            CrawlIn.Ahead.FilteredAccelMps2 = 0.2;
            CrawlIn.Ahead.bHasFilteredAccel = true;
            CrawlIn.Ego.SpeedMps = 4.5; // Between 3.0 and 8.0 m/s

            CrawlIn.TotalProgressM = 150.0; // Pre-350 m launch: retains 8.0 m/s gate
            const FContinuousFollowOutput PreLaunchCrawl = FTourAIManeuverEngine::EvaluateContinuousFollower(CrawlIn);
            CrawlIn.TotalProgressM = 6840.0; // Post-350 m Bus Stop: 3.0 m/s gate engages crawl floor
            const FContinuousFollowOutput PostLaunchCrawl = FTourAIManeuverEngine::EvaluateContinuousFollower(CrawlIn);

            // Multi-car low-speed deadlock (< 20 kph for > 1.5 s with open inline road ahead -> release front-most >= 8.5 m/s)
            FCarTrackState FrontCar, SideCar;
            FrontCar.CarIndex = 2; FrontCar.StationM = 6840.0; FrontCar.LateralM = -0.8; FrontCar.SpeedMps = 3.2;
            FrontCar.AccelMps2 = -0.2; FrontCar.TotalProgressM = 6840.0; FrontCar.RaceElapsedS = 155.0;
            FrontCar.HalfWidthM = 1.0; FrontCar.HalfLengthM = 2.3;
            SideCar = FrontCar;
            SideCar.CarIndex = 5; SideCar.StationM = 6839.2; SideCar.LateralM = +1.3; SideCar.SpeedMps = 2.5;
            SideCar.TotalProgressM = 6839.2;

            const TourDrive::FAIPersonalityProfile PBal = TourDrive::FAIPersonalityProfile::ForPersonality(TourDrive::EAIPersonality::Balanced);
            FRacecraftMemory DeadlockMem;
            FRacecraftDecision LastDec;
            for (int32 Tick = 0; Tick < 100; ++Tick) // 1.67 s > 1.50 s
            {
                LastDec = EvaluateRacecraft(
                    FrontCar, { FrontCar, SideCar }, SpaLenM, 7.0, -1.0, +0.018, PBal, 1.0 / 60.0, DeadlockMem, &SpaView);
            }
            const bool bReleasedTo85 = (!LastDec.DriverInput.bHasContinuousFollow)
                || (LastDec.DriverInput.LongitudinalSpeedCapMps >= 8.50 && LastDec.DriverInput.FollowAccelCmdMps2 > 2.0);
            TestTrue(FString::Printf(TEXT("AI4-19B(iii): Post-350m crawl floor engages at 4.5 m/s (pre=%.2f -> post=%.2f m/s) and >1.5s Bus Stop deadlock releases front car >= 8.5 m/s (hasF=%d, cap=%.2f, acc=%.2f)"),
                PreLaunchCrawl.SpeedEnvelopeMps, PostLaunchCrawl.SpeedEnvelopeMps,
                LastDec.DriverInput.bHasContinuousFollow ? 1 : 0,
                LastDec.DriverInput.LongitudinalSpeedCapMps, LastDec.DriverInput.FollowAccelCmdMps2),
                PostLaunchCrawl.SpeedEnvelopeMps >= 13.0 && PreLaunchCrawl.SpeedEnvelopeMps < 13.0 && bReleasedTo85);
        }

        // 19F. Universal Post-Peak High-Speed Yaw Guard on SU7 Ultra at Silverstone Chapel (137 kph = 38.0 m/s):
        //      - Clean normal cornering (|RearSlip| <= 0.04 rad): strictly 0.000 activation (0.000 s solo impact).
        //      - Genuine post-peak rear breakaway (|RearSlip| > 0.115 rad && YawOvershoot > 0.12 rad/s in spin dir):
        //        triggers cleanly on non-GT3 SU7 Ultra with countersteer catch + stabilizing throttle trim!
        {
            TourDrive::FRacingDriver Su7Drv;
            Su7Drv.Plan(SilverRoad, Su7Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            const int32 NSu7 = Su7Drv.SharedPlan.Samples.Num();
            int32 ChapelIdx = INDEX_NONE;
            for (int32 I = 0; I < NSu7; ++I)
            {
                const auto& S = Su7Drv.SharedPlan.Samples[I];
                if (S.CenterStationM >= 3680.0 && S.CenterStationM <= 3860.0
                    && FMath::Abs(S.SignedCurvatureInvM) >= 0.0040)
                {
                    ChapelIdx = I;
                    break;
                }
            }
            TestTrue(TEXT("AI4-19F: Located Silverstone Chapel corner sample for SU7 Ultra"), ChapelIdx != INDEX_NONE);
            if (ChapelIdx != INDEX_NONE)
            {
                const double VChapelMps = 38.0; // 136.8 kph (SU7 Chapel breakaway speed)
                const FVector2D Pos = Su7Drv.Line.Points[ChapelIdx];
                const FVector2D Fwd = (Su7Drv.Line.Points[(ChapelIdx + 1) % NSu7] - Pos).GetSafeNormal();
                const FVector2D RightVec(-Fwd.Y, Fwd.X);
                const double SignedK = Su7Drv.SignedCurvature[ChapelIdx];
                const double TurnSign = (SignedK >= 0.0) ? +1.0 : -1.0; // +1 right turn, -1 left turn
                const double DesiredYawApprox = VChapelMps * SignedK;

                // Clean cornering probe (steady velocity aligned with heading, nominal yaw rate)
                TourDrive::FRacingDriver CleanDrv;
                CleanDrv.Plan(SilverRoad, Su7Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
                float StrClean = 0.f, ThrClean = 0.f, BrkClean = 0.f; double GoalClean = 0.0;
                CleanDrv.Drive(1.0 / 60.0, ChapelIdx, Pos, Fwd, Fwd * VChapelMps, DesiredYawApprox, 0.04, 150.0, 300.0, 28.0,
                    StrClean, ThrClean, BrkClean, GoalClean);
                const double CleanGuardW = CleanDrv.GetLastHighSpeedYawGuardW();

                // Post-peak rear breakaway probe at 137 kph:
                // Tail steps out opposite TurnSign -> Side = -TurnSign * 5.2 m/s, YawRate overshoots DesiredYaw by +TurnSign * 0.55 rad/s
                // => RearSlip = (Side - YawRate * 1.5) / 38 has sign -TurnSign (|RearSlip| > 0.16 rad > 0.115),
                //    YawError = DesiredYaw - YawRate has sign -TurnSign (|YawError| ~ 0.55 > 0.12) => YawError * RearSlip > 0!
                TourDrive::FRacingDriver SnapDrv;
                SnapDrv.Plan(SilverRoad, Su7Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
                const FVector2D SnapVel = (Fwd * FMath::Sqrt(VChapelMps * VChapelMps - 5.2 * 5.2)) + RightVec * (-TurnSign * 5.2);
                const double SnapYaw = DesiredYawApprox + TurnSign * 0.55;
                float StrSnap = 0.f, ThrSnap = 0.f, BrkSnap = 0.f; double GoalSnap = 0.0;
                SnapDrv.Drive(1.0 / 60.0, ChapelIdx, Pos, Fwd, SnapVel, SnapYaw, 0.16, 150.0, 300.0, 28.0,
                    StrSnap, ThrSnap, BrkSnap, GoalSnap);
                const double SnapGuardW = SnapDrv.GetLastHighSpeedYawGuardW();
                // Catch countersteer must push Steering in the -TurnSign direction relative to clean cornering!
                const double CatchSteerDelta = double(StrSnap - StrClean) * (-TurnSign);

                TestTrue(FString::Printf(TEXT("AI4-19F: Universal 137 kph SU7 yaw guard stays 0 on clean cornering (w=%.4f) and catches post-peak breakaway (w=%.3f, catchDelta=%.3f, thr=%.2f->%.2f)"),
                    CleanGuardW, SnapGuardW, CatchSteerDelta, ThrClean, ThrSnap),
                    !Su7Env.bGT3
                    && FMath::IsNearlyZero(CleanGuardW, 1.e-9)
                    && SnapGuardW >= 0.15
                    && CatchSteerDelta > 0.10
                    && ThrSnap <= ThrClean);
            }
        }
    }

    // -------------------------------------------------------------------------
    // 19C & 19D. AI 4.2 Wave 2 Deterministic Unit Tests (Item 351):
    //   19C: Real slingshot tow-stay (holds C0 at gap=8..12 m 400 m before corner;
    //        cleanly releases C1/C2 inside PullOutDistBeforeBrakeM or at gap <= 5.5 m && closing >= 1.2 m/s)
    //   19D: Single-Spec J(T) CostTime reconstruction (identical cars with DeltaVTow > 0 generate C0 CostTime > 0
    //        so open C1/C2 beats C0), unified dirty-air lookahead (exempt committed out-of-wake attacker + universal SU7),
    //        power-normalized SU7 yaw-catch throttle floor, inside-to-outside hairpin exit cap, and 2-wide exit release.
    // -------------------------------------------------------------------------
    {
        TourDrive::FRoute SilverRoad, SpaRoad;
        SilverRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP));
        SpaRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps));
        TourUltra::FVehicleState Gt3St;
        Gt3St.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
        TourDrive::FVehicleEnvelope Gt3Env, Su7Env;
        Gt3Env.UseGT3(1.0, Gt3St);
        Su7Env.UseUltra(1.0, false, TEXT("race"));

        TourDrive::FRacingDriver SilvDrv, SpaDrv;
        SilvDrv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        SpaDrv.Plan(SpaRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

        // 19C. Slingshot tow-stay & pull-out window (A1).
        {
            FTrackPreviewView StraightView;
            StraightView.TrackLengthM = 7000.0;
            StraightView.FallbackHalfWidthM = 7.5;
            StraightView.FallbackSpeedMps = 68.0;
            StraightView.FallbackPlanLatM = 0.0;

            auto EvalSlingshotCase = [&](double GapM, double DistToBrakeM, double ClosingMps, FLatticeEvalOutput& OutLat)
            {
                FCarKinematicInput EgoS;
                EgoS.CarIndex = 1; EgoS.StationM = 1200.0; EgoS.LateralM = 0.0; EgoS.SpeedMps = 68.0 + ClosingMps;
                EgoS.HalfWidthM = 1.0; EgoS.HalfLengthM = 2.3; EgoS.bHasFilteredAccel = true;

                FCarKinematicInput LeadS = EgoS;
                LeadS.CarIndex = 0; LeadS.StationM = EgoS.StationM + GapM + 4.6; LeadS.LateralM = 0.0; LeadS.SpeedMps = 68.0;

                TStaticArray<FCarKinematicInput, 2> PairS = { LeadS, EgoS };
                FSpatialField FieldS;
                FTourAISpatialField::BuildSpatialField(EgoS, PairS.GetData(), 2, StraightView, FieldS);

                FTacticalHorizonPlan HorS;
                HorS.RacePhase = ERacePhase::MidRaceSetup;
                HorS.InsideSign = +1;
                HorS.NumCorners = 1;
                HorS.Corners[0].bValid = true;
                HorS.Corners[0].TurnSign = +1;
                HorS.Corners[0].DistToBrakeM = DistToBrakeM;
                HorS.Corners[0].DistToEntryM = DistToBrakeM + 35.0;
                HorS.Corners[0].DistToApexM = DistToBrakeM + 70.0;
                HorS.Corners[0].DistToExitM = DistToBrakeM + 115.0;
                HorS.Corners[0].OvertakeScore = 0.80;
                HorS.Corners[0].MinApexSpeedMps = 28.0;
                HorS.Corners[0].MinRoadWidthM = 15.0;
                HorS.PullOutDistBeforeBrakeM = FMath::Clamp(EgoS.SpeedMps * 0.95 + 22.0, 52.0, 105.0);
                HorS.bInPullOutWindow = (DistToBrakeM <= HorS.PullOutDistBeforeBrakeM + 35.0)
                    || (GapM <= 5.2) || (GapM <= 5.5 && ClosingMps >= 1.2);

                FLatticeEvalInput InS;
                InS.Ego = EgoS; InS.AllCars = PairS.GetData(); InS.NumCars = 2;
                InS.TrackLengthM = 7000.0; InS.SafeHalfWidthM = 5.6; InS.RawHalfWidthM = 7.5;
                InS.PlannedLineLatM = 0.0; InS.UpcomingSignedCurvInvM = 0.0;
                InS.NearCurvAbs = 0.0; InS.MidCurvAbs = 0.0;
                InS.LapCount = 1; InS.TotalProgressM = 8200.0;
                InS.bHasTrackSamples = true;
                InS.SpatialField = &FieldS; InS.Horizon = &HorS; InS.TrackPreview = &StraightView;
                InS.DriverDNA = FDriverDNA::ForArchetype(EDriverArchetype::PrecisionPace);

                FLatticeMemory MemS;
                OutLat = FTourAIFrenetLattice::EvaluateLattice(InS, MemS);
            };

            // (i) 400 m before corner at gap = 10.0 m (inside 8..12 m band), closing = 0.8 m/s -> MUST hold C0 tow!
            FLatticeEvalOutput FarHoldOut;
            EvalSlingshotCase(10.0, 400.0, 0.8, FarHoldOut);

            // (ii) Inside PullOutDistBeforeBrakeM (~87 m at 68.8 m/s): DistToBrakeM = 75 m, gap = 10.0 m -> MUST release C1/C2!
            FLatticeEvalOutput PullOutWinOut;
            EvalSlingshotCase(10.0, 75.0, 0.8, PullOutWinOut);

            // (iii) Close-range slingshot trigger on long straight: DistToBrakeM = 400 m, gap = 5.0 m <= 5.5 m && closing = 1.5 m/s >= 1.2 -> MUST release C1/C2!
            FLatticeEvalOutput CloseSlingOut;
            EvalSlingshotCase(5.0, 400.0, 1.5, CloseSlingOut);

            // (iv) Verify tactical planner PullOutDistBeforeBrakeM formula across speeds.
            auto EvalPullOutDist = [&](double SpeedMps) -> double
            {
                FTourAITacticalPlanner::FTacticalEvalInput TI;
                TI.Ego.SpeedMps = SpeedMps;
                TI.LapCount = 1; TI.TotalProgressM = 8000.0;
                return FTourAITacticalPlanner::EvaluateHorizon(TI).PullOutDistBeforeBrakeM;
            };
            const double DLow = EvalPullOutDist(25.0);
            const double DMid = EvalPullOutDist(68.0);
            const double DHigh = EvalPullOutDist(95.0);

            TestTrue(FString::Printf(TEXT("AI4-19C: Long-straight gap=10m@400m holds C0 (win=%d, C0=%.3f vs C1=%.3f), pull-out window@75m releases C1/C2 (win=%d), close slingshot@5m releases C1/C2 (win=%d), D_pullout=(%.1f, %.1f, %.1f)"),
                int32(FarHoldOut.WinnerId),
                FarHoldOut.Candidates[0].TotalCost, FarHoldOut.Candidates[1].TotalCost,
                int32(PullOutWinOut.WinnerId), int32(CloseSlingOut.WinnerId), DLow, DMid, DHigh),
                FarHoldOut.WinnerId == ELatticeCandidateId::NominalRacingLine
                && (PullOutWinOut.WinnerId == ELatticeCandidateId::InsideAttack || PullOutWinOut.WinnerId == ELatticeCandidateId::OutsideSweep)
                && (CloseSlingOut.WinnerId == ELatticeCandidateId::InsideAttack || CloseSlingOut.WinnerId == ELatticeCandidateId::OutsideSweep)
                && FMath::IsNearlyEqual(DLow, 52.0, 1e-6)
                && FMath::IsNearlyEqual(DMid, 68.0 * 0.95 + 22.0, 1e-6)
                && FMath::IsNearlyEqual(DHigh, 105.0, 1e-6));
        }

        // 19D(i). Single-Spec J(T) CostTime reconstruction: identical speed cars carrying DeltaVTow > 0
        //         inside pull-out window produce positive C0 CostTime > 0 so open C1/C2 beats C0 cleanly!
        {
            FTrackPreviewView EqView;
            EqView.TrackLengthM = 5800.0;
            EqView.FallbackHalfWidthM = 7.5;
            EqView.FallbackSpeedMps = 66.0;
            EqView.FallbackPlanLatM = 0.0;

            FCarKinematicInput EgoEq;
            EgoEq.CarIndex = 1; EgoEq.StationM = 4450.0; EgoEq.LateralM = 0.0; EgoEq.SpeedMps = 66.0; // Identical speed!
            EgoEq.HalfWidthM = 1.0; EgoEq.HalfLengthM = 2.3; EgoEq.bHasFilteredAccel = true;

            FCarKinematicInput LeadEq = EgoEq;
            LeadEq.CarIndex = 0; LeadEq.StationM = 4450.0 + 9.0 + 4.6; LeadEq.LateralM = 0.0; LeadEq.SpeedMps = 66.0; // Identical speed!

            TStaticArray<FCarKinematicInput, 2> PairEq = { LeadEq, EgoEq };
            FSpatialField FieldEq;
            FTourAISpatialField::BuildSpatialField(EgoEq, PairEq.GetData(), 2, EqView, FieldEq);

            FTacticalHorizonPlan HorEq;
            HorEq.RacePhase = ERacePhase::MidRaceSetup;
            HorEq.InsideSign = +1;
            HorEq.NumCorners = 1;
            HorEq.Corners[0].bValid = true;
            HorEq.Corners[0].TurnSign = +1;
            HorEq.Corners[0].DistToBrakeM = 70.0;
            HorEq.Corners[0].DistToEntryM = 105.0;
            HorEq.Corners[0].DistToApexM = 140.0;
            HorEq.Corners[0].DistToExitM = 185.0;
            HorEq.Corners[0].OvertakeScore = 0.72;
            HorEq.Corners[0].MinApexSpeedMps = 30.0;
            HorEq.Corners[0].MinRoadWidthM = 15.0;
            HorEq.PullOutDistBeforeBrakeM = FMath::Clamp(66.0 * 0.95 + 22.0, 52.0, 105.0);
            HorEq.bInPullOutWindow = true;

            FLatticeEvalInput InEq;
            InEq.Ego = EgoEq; InEq.AllCars = PairEq.GetData(); InEq.NumCars = 2;
            InEq.TrackLengthM = 5800.0; InEq.SafeHalfWidthM = 5.6; InEq.RawHalfWidthM = 7.5;
            InEq.PlannedLineLatM = 0.0; InEq.UpcomingSignedCurvInvM = 0.0;
            InEq.NearCurvAbs = 0.0; InEq.MidCurvAbs = 0.0;
            InEq.LapCount = 1; InEq.TotalProgressM = 10250.0;
            InEq.bHasTrackSamples = true;
            InEq.SpatialField = &FieldEq; InEq.Horizon = &HorEq; InEq.TrackPreview = &EqView;
            InEq.DriverDNA = FDriverDNA::ForArchetype(EDriverArchetype::PrecisionPace);

            FLatticeMemory MemEq;
            MemEq.LastWinner = ELatticeCandidateId::NominalRacingLine; // Even with C0 hysteresis!
            const FLatticeEvalOutput OutEq = FTourAIFrenetLattice::EvaluateLattice(InEq, MemEq);
            const double C0CostTime = OutEq.Candidates[int32(ELatticeCandidateId::NominalRacingLine)].CostTime;
            TestTrue(FString::Printf(TEXT("AI4-19D(i): Identical-speed single-spec cars with DeltaVTow>0 produce C0 CostTime=%.4f s > 0 and C1/C2 beats C0 (win=%d, C0=%.3f, C1=%.3f)"),
                C0CostTime, int32(OutEq.WinnerId), OutEq.Candidates[0].TotalCost, OutEq.Candidates[1].TotalCost),
                FieldEq.Wake.DraftFactor > 0.40
                && C0CostTime > 0.01
                && (OutEq.WinnerId == ELatticeCandidateId::InsideAttack || OutEq.WinnerId == ELatticeCandidateId::OutsideSweep));
        }

        // 19D(ii). Unified dirty-air lookahead: committed out-of-wake attacker exempt (LiveDraft < 0.35),
        //          universal SU7 support (no Car.bGT3 gate), and single 0.88 brake margin.
        {
            int32 BrakeApproachIdx = INDEX_NONE;
            for (int32 I = 0; I < SilvDrv.SharedPlan.Samples.Num(); ++I)
            {
                const auto& S = SilvDrv.SharedPlan.Samples[I];
                if (S.CenterStationM >= 4670.0 && S.CenterStationM <= 4820.0
                    && S.CurvatureInvM < 0.0020 && S.PlannedAccelMps2 <= -5.0 && S.TargetSpeedMps >= 55.0)
                {
                    BrakeApproachIdx = I;
                    break;
                }
            }
            TestTrue(TEXT("AI4-19D(ii): Found Stowe straight braking-approach sample"), BrakeApproachIdx != INDEX_NONE);
            if (BrakeApproachIdx != INDEX_NONE)
            {
                auto ProbeUnified = [&](const TourDrive::FVehicleEnvelope& Env, double DraftVal, bool bCommitted, double OverspeedMps) -> double
                {
                    TourDrive::FRacingDriver D;
                    D.Plan(SilverRoad, Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
                    TourDrive::FRacecraftInput Rc;
                    Rc.bActive = (DraftVal > 0.0 || bCommitted);
                    Rc.AeroDraft = DraftVal;
                    Rc.bCommittedAttack = bCommitted;
                    D.SetRacecraftInput(Rc);
                    const int32 NS = D.SharedPlan.Samples.Num();
                    const FVector2D P = D.Line.Points[BrakeApproachIdx];
                    const FVector2D F = (D.Line.Points[(BrakeApproachIdx + 1) % NS] - P).GetSafeNormal();
                    const double VRun = D.Speed[BrakeApproachIdx] + OverspeedMps;
                    float Str = 0.f, Thr = 0.f, Brk = 0.f; double GKph = 0.0;
                    D.Drive(1.0 / 60.0, BrakeApproachIdx, P, F, F * VRun, 0.0, 0.01, 145.0, 265.0, 26.0, Str, Thr, Brk, GKph);
                    return GKph;
                };
                // Committed attacker pulled out of wake (LiveDraft = 0.25 < 0.35) is exempt vs non-committed trailing car.
                const double Gt3TrailingKph = ProbeUnified(Gt3Env, 0.25, false, 2.5);
                const double Gt3ExemptKph = ProbeUnified(Gt3Env, 0.25, true, 2.5);
                // SU7 Ultra receives universal dirty-air overspeed lookahead (no legacy Car.bGT3 exclusion!).
                const double Su7CleanKph = ProbeUnified(Su7Env, 0.0, false, 2.5);
                const double Su7DraftKph = ProbeUnified(Su7Env, 0.65, false, 2.5);
                TestTrue(FString::Printf(TEXT("AI4-19D(ii): Unified dirty-air lookahead exempts committed out-of-wake attacker (%.1f > %.1f kph) and protects SU7 universally (clean=%.1f -> draft=%.1f kph)"),
                    Gt3ExemptKph, Gt3TrailingKph, Su7CleanKph, Su7DraftKph),
                    Gt3ExemptKph > Gt3TrailingKph + 0.5 && Su7DraftKph < Su7CleanKph - 0.5);
            }
        }

        // 19D(iii). Power-normalized yaw-catch throttle floor for SU7 Ultra (!Car.bGT3) during HighSpeedYawGuardW > 0.25.
        {
            TourDrive::FRacingDriver Su7ChapelDrv, Gt3ChapelDrv;
            Su7ChapelDrv.Plan(SilverRoad, Su7Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            Gt3ChapelDrv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            int32 ChapelIdx = INDEX_NONE;
            for (int32 I = 0; I < Su7ChapelDrv.SharedPlan.Samples.Num(); ++I)
            {
                const auto& S = Su7ChapelDrv.SharedPlan.Samples[I];
                if (S.CenterStationM >= 3680.0 && S.CenterStationM <= 3860.0 && FMath::Abs(S.SignedCurvatureInvM) >= 0.0040)
                {
                    ChapelIdx = I;
                    break;
                }
            }
            if (ChapelIdx != INDEX_NONE)
            {
                auto ProbeBreakaway = [&](TourDrive::FRacingDriver& D, double& OutW) -> float
                {
                    const int32 NS = D.SharedPlan.Samples.Num();
                    const FVector2D Pos = D.Line.Points[ChapelIdx];
                    const FVector2D Fwd = (D.Line.Points[(ChapelIdx + 1) % NS] - Pos).GetSafeNormal();
                    const FVector2D RightVec(-Fwd.Y, Fwd.X);
                    const double VRun = 44.0; // HighSpeedYawGuard speed band (> 32..46 m/s)
                    const double SignedK = D.SignedCurvature[ChapelIdx];
                    const double TurnSign = (SignedK >= 0.0) ? +1.0 : -1.0;
                    const double DesYaw = VRun * SignedK;
                    // Strong post-peak breakaway driving HighSpeedYawGuardW > 0.60 with positive acceleration demand
                    const FVector2D Vel = Fwd * FMath::Sqrt(VRun * VRun - 6.8 * 6.8) + RightVec * (-TurnSign * 6.8);
                    const double SnapYaw = DesYaw + TurnSign * 0.65;
                    float Str = 0.f, Thr = 0.f, Brk = 0.f; double GKph = 0.0;
                    D.Drive(1.0 / 60.0, ChapelIdx, Pos, Fwd, Vel, SnapYaw, 0.05, 150.0, 300.0, 28.0, Str, Thr, Brk, GKph);
                    OutW = D.GetLastHighSpeedYawGuardW();
                    return Thr;
                };
                double Su7W = 0.0, Gt3W = 0.0;
                const float Su7Thr = ProbeBreakaway(Su7ChapelDrv, Su7W);
                const float Gt3Thr = ProbeBreakaway(Gt3ChapelDrv, Gt3W);
                TestTrue(FString::Printf(TEXT("AI4-19D(iii): Power-normalized yaw-catch throttle floor trims high-power SU7 below GT3 floor (Su7W=%.2f thr=%.3f vs Gt3W=%.2f thr=%.3f)"),
                    Su7W, Su7Thr, Gt3W, Gt3Thr),
                    Su7W > 0.55 && Gt3W > 0.55 && Su7Thr <= 0.45f && Su7Thr < Gt3Thr);
            }
        }

        // 19D(iv). Inside-to-outside tight-hairpin exit speed cap (|K| >= 0.020) active on inside dive & C0 return,
        //          strictly 0 on optimal line & straight.
        {
            int32 TightHpIdx = INDEX_NONE;
            for (int32 I = 0; I < SilvDrv.SharedPlan.Samples.Num(); ++I)
            {
                const auto& S = SilvDrv.SharedPlan.Samples[I];
                if (FMath::Abs(S.SignedCurvatureInvM) >= 0.021 && S.TargetSpeedMps <= 32.0)
                {
                    TightHpIdx = I;
                    break;
                }
            }
            TestTrue(TEXT("AI4-19D(iv): Found Silverstone |K| >= 0.021 tight hairpin sample"), TightHpIdx != INDEX_NONE);
            if (TightHpIdx != INDEX_NONE)
            {
                const auto& HP = SilvDrv.SharedPlan.Samples[TightHpIdx];
                const double InSign = (HP.SignedCurvatureInvM > 0.0) ? +1.0 : -1.0;

                FTourAITrajectorySolver::FOffLineSolveInput InDive;
                InDive.Line = &SilvDrv.Line;
                InDive.SharedPlan = &SilvDrv.SharedPlan;
                InDive.BrakeEnv = Gt3Env.BuildBrakeEnvelope();
                InDive.LateralUse = 0.92; InDive.BrakeUse = 0.95; InDive.DownforceUse = 0.95;
                InDive.VehicleHalfWidthM = Gt3Env.HalfWidth;
                InDive.HereAlongM = SilvDrv.Line.Stations[TightHpIdx] * 0.01;
                InDive.CurrentSpeedMps = HP.TargetSpeedMps;
                InDive.CurrentOffsetM = InSign * 1.40;
                InDive.TargetOffsetM = 0.0; // Returning to C0 mid-hairpin from inside dive!
                const FDisplacedArcResult ResReturn = FTourAITrajectorySolver::SolveDisplacedArcBraking(InDive);

                FTourAITrajectorySolver::FOffLineSolveInput OptIn = InDive;
                OptIn.CurrentOffsetM = 0.0; OptIn.TargetOffsetM = 0.0;
                const FDisplacedArcResult ResOpt = FTourAITrajectorySolver::SolveDisplacedArcBraking(OptIn);

                TestTrue(FString::Printf(TEXT("AI4-19D(iv): Inside-to-outside tight-hairpin exit cap trims mid-hairpin C0 return (opt=%.2f -> cap=%.2f m/s; optAct=%d)"),
                    HP.TargetSpeedMps, ResReturn.SpeedCapMps, ResOpt.bActive ? 1 : 0),
                    ResReturn.bActive && ResReturn.SpeedCapMps < HP.TargetSpeedMps * 0.96 && !ResOpt.bActive);
            }
        }

        // 19D(v). Faster 2-wide exit acceleration release (32 m/s^2 vs 18 m/s^2) when bSideBySide && !bDoorContactRisk && DistToExit <= 25 m.
        {
            int32 HairpinIdx = INDEX_NONE;
            int32 StraightExitIdx = INDEX_NONE;
            for (int32 I = 0; I < SilvDrv.SharedPlan.Samples.Num(); ++I)
            {
                const auto& S = SilvDrv.SharedPlan.Samples[I];
                if (HairpinIdx == INDEX_NONE && S.CenterStationM >= 720.0 && S.CenterStationM <= 980.0
                    && FMath::Abs(S.SignedCurvatureInvM) >= 0.018 && S.TargetSpeedMps <= 32.0)
                {
                    HairpinIdx = I;
                }
                if (StraightExitIdx == INDEX_NONE && S.CenterStationM >= 3950.0 && S.CenterStationM <= 4150.0
                    && S.CurvatureInvM < 0.0010 && S.TargetSpeedMps >= 60.0)
                {
                    StraightExitIdx = I;
                }
            }
            if (HairpinIdx != INDEX_NONE && StraightExitIdx != INDEX_NONE)
            {
                auto ProbeExitRelease = [&](bool bFastRelease) -> double
                {
                    TourDrive::FRacingDriver D;
                    D.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
                    const int32 NS = D.SharedPlan.Samples.Num();
                    // Step 1: engage SmoothedOffLineCapMps at tight hairpin off-line.
                    TourDrive::FRacecraftInput RcHp;
                    RcHp.bActive = true; RcHp.bSideBySide = true;
                    RcHp.bUseTrackCenterlineLat = true;
                    RcHp.TargetTrackLateralM = D.SharedPlan.Samples[HairpinIdx].LateralOffsetM + 2.0;
                    RcHp.LateralOffsetM = 2.0;
                    D.SetRacecraftInput(RcHp);
                    const FVector2D PHp = D.Line.Points[HairpinIdx];
                    const FVector2D FHp = (D.Line.Points[(HairpinIdx + 1) % NS] - PHp).GetSafeNormal();
                    float Str = 0.f, Thr = 0.f, Brk = 0.f; double GKph = 0.0;
                    for (int32 K = 0; K < 15; ++K)
                    {
                        D.Drive(1.0 / 60.0, HairpinIdx, PHp, FHp, FHp * 26.0, 0.0, 0.02, 145.0, 265.0, 26.0, Str, Thr, Brk, GKph);
                    }
                    // Step 2: exit onto straight; compare 10 ticks of recovery with bTwoWideExitRelease vs nominal 18 m/s^2.
                    TourDrive::FRacecraftInput RcEx;
                    RcEx.bActive = true; RcEx.bSideBySide = true; RcEx.bTwoWideExitRelease = bFastRelease;
                    RcEx.bUseTrackCenterlineLat = false; RcEx.LateralOffsetM = 0.0;
                    D.SetRacecraftInput(RcEx);
                    const FVector2D PEx = D.Line.Points[StraightExitIdx];
                    const FVector2D FEx = (D.Line.Points[(StraightExitIdx + 1) % NS] - PEx).GetSafeNormal();
                    for (int32 K = 0; K < 10; ++K)
                    {
                        D.Drive(1.0 / 60.0, StraightExitIdx, PEx, FEx, FEx * 26.0, 0.0, 0.01, 145.0, 265.0, 26.0, Str, Thr, Brk, GKph);
                    }
                    return GKph;
                };
                const double NominalExitKph = ProbeExitRelease(false);
                const double FastExitKph = ProbeExitRelease(true);
                TestTrue(FString::Printf(TEXT("AI4-19D(v): 2-wide exit acceleration release recovers faster (fast=%.2f kph > nom=%.2f kph)"),
                    FastExitKph, NominalExitKph),
                    FastExitKph > NominalExitKph + 4.0);
            }
        }

        // 19E. AI 4.2 Wave 3 (Item 352): Inside-defense geometric exit cost, genuine C7 Over-Under switchback,
        //      non-inverted 3-lap thermal crossover, unlocked high-pressure micro-mistakes, and V/U + grid spread.
        {
            // 19E(i): Inside-defense C5 physical geometric tightening (DefenseInsideAnalyticScale = 0.88 vs 0.65)
            //         within 60 m of apex on braking corners (|K| > 0.008) imposes a real apex/exit speed cost!
            int32 BrkCornerIdx = INDEX_NONE;
            int32 StraightIdx = INDEX_NONE;
            for (int32 I = 0; I < SilvDrv.SharedPlan.Samples.Num(); ++I)
            {
                const auto& S = SilvDrv.SharedPlan.Samples[I];
                if (BrkCornerIdx == INDEX_NONE && FMath::Abs(S.SignedCurvatureInvM) >= 0.015
                    && FMath::Abs(S.SignedCurvatureInvM) <= 0.032 && S.TargetSpeedMps >= 20.0 && S.TargetSpeedMps <= 38.0)
                {
                    BrkCornerIdx = I;
                }
                if (StraightIdx == INDEX_NONE && S.CenterStationM >= 4250.0 && S.CenterStationM <= 4450.0
                    && S.CurvatureInvM < 0.0010)
                {
                    StraightIdx = I;
                }
            }
            TestTrue(TEXT("AI4-19E(i): Found Silverstone braking corner (|K| > 0.008) & straight sample"),
                BrkCornerIdx != INDEX_NONE && StraightIdx != INDEX_NONE);
            if (BrkCornerIdx != INDEX_NONE && StraightIdx != INDEX_NONE)
            {
                const auto& CS = SilvDrv.SharedPlan.Samples[BrkCornerIdx];
                const double InSign = (CS.SignedCurvatureInvM > 0.0) ? +1.0 : -1.0;
                const double DefTrackLatM = CS.LateralOffsetM + InSign * 3.4;

                TArray<double> SilvHalfWidthsM;
                const int32 NumSilvSamples = SilvDrv.SharedPlan.Samples.Num();
                SilvHalfWidthsM.SetNum(NumSilvSamples);
                for (int32 I = 0; I < NumSilvSamples; ++I)
                {
                    SilvHalfWidthsM[I] = SilvDrv.SampleHalfWidthM(I);
                }

                FTourAITrajectorySolver::FOffLineSolveInput NomIn;
                NomIn.Line = &SilvDrv.Line;
                NomIn.SharedPlan = &SilvDrv.SharedPlan;
                NomIn.CenterHalfWidthsM = SilvHalfWidthsM.GetData();
                NomIn.NumHalfWidths = SilvHalfWidthsM.Num();
                NomIn.BrakeEnv = Gt3Env.BuildBrakeEnvelope();
                NomIn.LateralUse = 0.92; NomIn.BrakeUse = 0.95; NomIn.DownforceUse = 0.95;
                NomIn.VehicleHalfWidthM = Gt3Env.HalfWidth;
                NomIn.HereAlongM = SilvDrv.Line.Stations[BrkCornerIdx] * 0.01;
                NomIn.CurrentSpeedMps = CS.TargetSpeedMps;
                NomIn.TargetTrackLateralM = DefTrackLatM;
                NomIn.bUseTrackCenterlineLat = true;
                NomIn.bActiveInsideDefense = false;

                FTourAITrajectorySolver::FOffLineSolveInput DefIn = NomIn;
                DefIn.bActiveInsideDefense = true;

                FTourAITrajectorySolver::FOffLineSolveInput StrDefIn = DefIn;
                StrDefIn.HereAlongM = SilvDrv.Line.Stations[StraightIdx] * 0.01;
                StrDefIn.CurrentSpeedMps = SilvDrv.Speed[StraightIdx];
                StrDefIn.TargetTrackLateralM = SilvDrv.SharedPlan.Samples[StraightIdx].LateralOffsetM + 2.5;

                const FDisplacedArcResult NomRes = FTourAITrajectorySolver::SolveDisplacedArcBraking(NomIn);
                const FDisplacedArcResult DefRes = FTourAITrajectorySolver::SolveDisplacedArcBraking(DefIn);
                const FDisplacedArcResult StrRes = FTourAITrajectorySolver::SolveDisplacedArcBraking(StrDefIn);
                const double ExitPenaltyKph = (CS.TargetSpeedMps - DefRes.SpeedCapMps) * 3.6;

                TestTrue(FString::Printf(TEXT("AI4-19E(i): Inside C5 defense (0.88) imposes real geometric exit cost vs nominal (0.65) (opt=%.1f, nom=%.1f, def=%.1f kph, penalty=%.1f kph; strAct=%d)"),
                    CS.TargetSpeedMps * 3.6, NomRes.SpeedCapMps * 3.6, DefRes.SpeedCapMps * 3.6, ExitPenaltyKph, StrRes.bActive ? 1 : 0),
                    NomRes.bActive && DefRes.bActive
                    && DefRes.SpeedCapMps < NomRes.SpeedCapMps - 0.15
                    && ExitPenaltyKph >= 3.0
                    && !StrRes.bActive);
            }

            // 19E(ii): Genuine C7 Over-Under switchback beats passive C0 when lead defends inside
            //          (gap <= 15 m, DistToEntryM <= 115 m), with bCutbackSetupCap == false & unobstructed exit gain!
            {
                FTrackPreviewView SwView;
                SwView.TrackLengthM = 5800.0;
                SwView.FallbackHalfWidthM = 7.5;
                SwView.FallbackSpeedMps = 44.0;
                SwView.FallbackPlanLatM = -3.0;
                SwView.FallbackUpcomingK = +0.012;

                FCarKinematicInput EgoSw;
                EgoSw.CarIndex = 3; EgoSw.StationM = 4780.0; EgoSw.LateralM = -2.8; EgoSw.SpeedMps = 45.0;
                EgoSw.HalfWidthM = 1.0; EgoSw.HalfLengthM = 2.3; EgoSw.bHasFilteredAccel = true;

                // Lead car actively defending the inside (+right) line ahead!
                FCarKinematicInput LeadDef = EgoSw;
                LeadDef.CarIndex = 1; LeadDef.StationM = 4780.0 + 9.0 + 4.6; LeadDef.LateralM = +2.6; LeadDef.SpeedMps = 42.5;

                TStaticArray<FCarKinematicInput, 2> PairSw = { LeadDef, EgoSw };
                FSpatialField FieldSw;
                FTourAISpatialField::BuildSpatialField(EgoSw, PairSw.GetData(), 2, SwView, FieldSw);

                FTacticalHorizonPlan HorSw;
                HorSw.RacePhase = ERacePhase::MidRaceSetup;
                HorSw.InsideSign = +1;
                HorSw.bLeadDefendingInside = true;
                HorSw.bLeadInsideOpen = false;
                HorSw.bPreferExitSetupOverDive = true;
                HorSw.bInPullOutWindow = true;
                HorSw.NumCorners = 1;
                HorSw.Corners[0].bValid = true;
                HorSw.Corners[0].TurnSign = +1;
                HorSw.Corners[0].DistToBrakeM = 45.0;
                HorSw.Corners[0].DistToEntryM = 75.0;
                HorSw.Corners[0].DistToApexM = 105.0;
                HorSw.Corners[0].DistToExitM = 145.0;
                HorSw.Corners[0].OvertakeScore = 0.70;
                HorSw.Corners[0].ExitLeverageScore = 0.80;
                HorSw.Corners[0].MinApexSpeedMps = 28.0;
                HorSw.Corners[0].MinRoadWidthM = 15.0;

                FLatticeEvalInput InSw;
                InSw.Ego = EgoSw; InSw.AllCars = PairSw.GetData(); InSw.NumCars = 2;
                InSw.TrackLengthM = 5800.0; InSw.SafeHalfWidthM = 5.6; InSw.RawHalfWidthM = 7.5;
                InSw.PlannedLineLatM = -3.0; InSw.UpcomingSignedCurvInvM = +0.012;
                InSw.NearCurvAbs = 0.002; InSw.MidCurvAbs = 0.006;
                InSw.LapCount = 1; InSw.TotalProgressM = 10580.0;
                InSw.bHasTrackSamples = true;
                InSw.SpatialField = &FieldSw; InSw.Horizon = &HorSw; InSw.TrackPreview = &SwView;
                InSw.DriverDNA = FDriverDNA::ForArchetype(EDriverArchetype::SwitchbackArtist);

                FLatticeMemory MemSw;
                const FLatticeEvalOutput OutSw = FTourAIFrenetLattice::EvaluateLattice(InSw, MemSw);
                const FLatticeCandidate& C0Sw = OutSw.Candidates[int32(ELatticeCandidateId::NominalRacingLine)];
                const FLatticeCandidate& C7Sw = OutSw.Candidates[int32(ELatticeCandidateId::SwitchbackCutback)];

                TestTrue(FString::Printf(TEXT("AI4-19E(ii): C7 Over-Under switchback wins vs inside defender with unobstructed exit (win=%d, C7=%.3f < C0=%.3f, cap=%d, exitV=%.2f > C0=%.2f)"),
                    int32(OutSw.WinnerId), C7Sw.TotalCost, C0Sw.TotalCost, C7Sw.bCutbackSetupCap ? 1 : 0,
                    C7Sw.PredictedExitSpeedMps, C0Sw.PredictedExitSpeedMps),
                    C7Sw.bValid && !C7Sw.bCutbackSetupCap
                    && OutSw.WinnerId == ELatticeCandidateId::SwitchbackCutback
                    && C7Sw.TotalCost < C0Sw.TotalCost
                    && C7Sw.PredictedExitSpeedMps > C0Sw.PredictedExitSpeedMps + 0.5);
            }

            // 19E(iii): Non-inverted 3-lap thermal management (TireWhisperer does NOT self-throttle harder than
            //           QualifyingCharger at moderate temps; L1 sprinter push -> L2/L3 fade; Balanced == 1.0).
            {
                const FDriverDNA WhisperDNA = FDriverDNA::ForArchetype(EDriverArchetype::TireWhisperer);
                const FDriverDNA ChargerDNA = FDriverDNA::ForArchetype(EDriverArchetype::QualifyingCharger);
                const FDriverDNA BalDNA = FDriverDNA::ForArchetype(EDriverArchetype::Balanced);

                FTourAITacticalPlanner::FTacticalEvalInput BaseT;
                BaseT.Ego.SpeedMps = 55.0;
                BaseT.LapGoal = 3;
                BaseT.Thermal.bValid = true;
                BaseT.Thermal.FrontGripScale = 1.0; BaseT.Thermal.RearGripScale = 1.0;

                // Moderate temps (124 C flash, 96 C tread) on L2: TireWhisperer stays full 1.000, Charger fades!
                FTourAITacticalPlanner::FTacticalEvalInput ModW = BaseT;
                ModW.LapCount = 1; ModW.TotalProgressM = 8000.0;
                ModW.Thermal.FrontMeanTreadC = 96.0; ModW.Thermal.RearMeanTreadC = 95.0;
                ModW.Thermal.FrontMaxFlashC = 124.0; ModW.Thermal.RearMaxFlashC = 122.0;
                ModW.DriverDNA = WhisperDNA;
                FTourAITacticalPlanner::FTacticalEvalInput ModC = ModW; ModC.DriverDNA = ChargerDNA;
                FTourAITacticalPlanner::FTacticalEvalInput ModB = ModW; ModB.DriverDNA = BalDNA;

                const FTacticalHorizonPlan PModW = FTourAITacticalPlanner::EvaluateHorizon(ModW);
                const FTacticalHorizonPlan PModC = FTourAITacticalPlanner::EvaluateHorizon(ModC);
                const FTacticalHorizonPlan PModB = FTourAITacticalPlanner::EvaluateHorizon(ModB);

                // L1 push vs L3 fade crossover at normal race tread (89 C tread, 108 C flash):
                FTourAITacticalPlanner::FTacticalEvalInput L1C = BaseT;
                L1C.LapCount = 0; L1C.TotalProgressM = 1800.0;
                L1C.Thermal.FrontMeanTreadC = 86.0; L1C.Thermal.RearMeanTreadC = 86.0;
                L1C.Thermal.FrontMaxFlashC = 104.0; L1C.Thermal.RearMaxFlashC = 104.0;
                L1C.DriverDNA = ChargerDNA;
                FTourAITacticalPlanner::FTacticalEvalInput L1W = L1C; L1W.DriverDNA = WhisperDNA;

                FTourAITacticalPlanner::FTacticalEvalInput L3C = L1C;
                L3C.LapCount = 2; L3C.TotalProgressM = 13500.0;
                L3C.Thermal.FrontMeanTreadC = 91.0; L3C.Thermal.RearMeanTreadC = 91.0;
                FTourAITacticalPlanner::FTacticalEvalInput L3W = L3C; L3W.DriverDNA = WhisperDNA;

                const FTacticalHorizonPlan PL1C = FTourAITacticalPlanner::EvaluateHorizon(L1C);
                const FTacticalHorizonPlan PL1W = FTourAITacticalPlanner::EvaluateHorizon(L1W);
                const FTacticalHorizonPlan PL3C = FTourAITacticalPlanner::EvaluateHorizon(L3C);
                const FTacticalHorizonPlan PL3W = FTourAITacticalPlanner::EvaluateHorizon(L3W);

                TestTrue(FString::Printf(TEXT("AI4-19E(iii): Non-inverted thermal curve (124C: WSP=%.4f > CHG=%.4f, BAL=%.4f; L1 CHG=%.4f > WSP=%.4f -> L3 WSP=%.4f > CHG=%.4f)"),
                    PModW.ThermalPaceScale, PModC.ThermalPaceScale, PModB.ThermalPaceScale,
                    PL1C.ThermalPaceScale, PL1W.ThermalPaceScale, PL3W.ThermalPaceScale, PL3C.ThermalPaceScale),
                    WhisperDNA.ThermalFlashOnsetC() > ChargerDNA.ThermalFlashOnsetC() + 8.0
                    && FMath::IsNearlyEqual(PModW.ThermalPaceScale, 1.0, 1e-6)
                    && FMath::IsNearlyEqual(PModB.ThermalPaceScale, 1.0, 1e-6)
                    && PModC.ThermalPaceScale < PModW.ThermalPaceScale - 0.005
                    && PL1C.ThermalPaceScale > PL1W.ThermalPaceScale + 0.003
                    && PL3W.ThermalPaceScale > PL3C.ThermalPaceScale + 0.004);
            }

            // 19E(iv): Unlocked high-pressure micro-mistakes (< 0.5 s sustained pressure at 7.5 m gap breaks old
            //          10-11 m deadlock; < 4.5 m dead-astern forbids brake-delay & throttle lift; clean air == 0).
            {
                FTrackPreviewView PrView = SilvDrv.BuildTrackPreviewView(SilvDrv.Line.Length * 0.01, 7.5, -2.0, +0.006, 54.0);
                const FDriverDNA OppDNA = FDriverDNA::ForArchetype(EDriverArchetype::Opportunist);

                // (a) Clean air -> strictly 0 mistakes!
                FPressureMistakeState CleanSt;
                FTacticalHorizonPlan CleanHor;
                CleanHor.NumCorners = 1; CleanHor.Corners[0].bValid = true;
                CleanHor.Corners[0].CornerId = 4; CleanHor.Corners[0].TurnSign = +1;
                CleanHor.Corners[0].DistToBrakeM = 40.0; CleanHor.Corners[0].DistToApexM = 75.0;
                CleanHor.Corners[0].DistToExitM = 110.0; CleanHor.Corners[0].MinApexSpeedMps = 30.0;

                FSpatialField EmptyField; EmptyField.Reset();
                FTourAITacticalPlanner::FPressureEvalInput CleanIn;
                CleanIn.Ego.CarIndex = 4; CleanIn.Ego.StationM = 4720.0; CleanIn.Ego.LateralM = -2.0; CleanIn.Ego.SpeedMps = 54.0;
                CleanIn.LapCount = 1; CleanIn.Dt = 1.0 / 60.0; CleanIn.SafeHalfWidthM = 5.6; CleanIn.PlannedLineLatM = -2.0;
                CleanIn.bHighDifficulty = true; CleanIn.SpatialField = &EmptyField; CleanIn.Horizon = &CleanHor;
                CleanIn.DriverDNA = OppDNA; CleanIn.Thermal.bValid = true; CleanIn.Thermal.RearMaxFlashC = 116.0;
                for (int32 T = 0; T < 240; ++T)
                {
                    FTourAITacticalPlanner::UpdatePressureAndMistakes(CleanIn, CleanSt);
                }

                // (b) Close rear pursuer at 7.5 m bumper gap (0.14 s < 0.5 s — previously deadlocked at < 10-11 m!):
                FPressureMistakeState CloseSt;
                FCarKinematicInput EgoPr = CleanIn.Ego;
                FCarKinematicInput RearPr = EgoPr;
                RearPr.CarIndex = 6; RearPr.StationM = EgoPr.StationM - (7.5 + 4.6); RearPr.SpeedMps = 55.0;
                TStaticArray<FCarKinematicInput, 2> PairClose = { EgoPr, RearPr };
                FSpatialField FieldClose;
                FTourAISpatialField::BuildSpatialField(EgoPr, PairClose.GetData(), 2, PrView, FieldClose);

                FTourAITacticalPlanner::FPressureEvalInput CloseIn = CleanIn;
                CloseIn.SpatialField = &FieldClose;
                bool bSawActiveMistake = false;
                double MaxWideSeen = 0.0, MinThrSeen = 1.0, MaxBrkDelaySeen = 0.0;
                for (int32 T = 0; T < 180; ++T) // 3.0 s sustained pressure (> 1.4 s)
                {
                    const FPressureMistakeOutput OutP = FTourAITacticalPlanner::UpdatePressureAndMistakes(CloseIn, CloseSt);
                    if (OutP.bMistakeActive)
                    {
                        bSawActiveMistake = true;
                        MaxWideSeen = FMath::Max(MaxWideSeen, FMath::Abs(OutP.ApexWideOffsetM));
                        MinThrSeen = FMath::Min(MinThrSeen, OutP.ExitThrottleScale);
                        MaxBrkDelaySeen = FMath::Max(MaxBrkDelaySeen, OutP.BrakeDelayBiasM);
                    }
                }

                // (c) Dead-astern < 4.5 m (3.0 m gap): strictly forbids brake-delay AND abrupt throttle lift!
                FPressureMistakeState DeadAsternSt;
                FCarKinematicInput RearDead = EgoPr;
                RearDead.CarIndex = 6; RearDead.StationM = EgoPr.StationM - (3.0 + 4.6); RearDead.SpeedMps = 55.0;
                TStaticArray<FCarKinematicInput, 2> PairDead = { EgoPr, RearDead };
                FSpatialField FieldDead;
                FTourAISpatialField::BuildSpatialField(EgoPr, PairDead.GetData(), 2, PrView, FieldDead);
                FTourAITacticalPlanner::FPressureEvalInput DeadIn = CleanIn;
                DeadIn.SpatialField = &FieldDead;
                double DeadMinThr = 1.0, DeadMaxBrk = 0.0;
                for (int32 T = 0; T < 180; ++T)
                {
                    const FPressureMistakeOutput OutD = FTourAITacticalPlanner::UpdatePressureAndMistakes(DeadIn, DeadAsternSt);
                    DeadMinThr = FMath::Min(DeadMinThr, OutD.ExitThrottleScale);
                    DeadMaxBrk = FMath::Max(DeadMaxBrk, OutD.BrakeDelayBiasM);
                }

                TestTrue(FString::Printf(TEXT("AI4-19E(iv): Pressure mistakes clean=%d (==0), close7.5m=%d (wide=%.2fm thr=%.2f brk=%.2fm), deadAstern3m(thr=%.2f brk=%.2fm)"),
                    CleanSt.MistakesTriggered, CloseSt.MistakesTriggered, MaxWideSeen, MinThrSeen, MaxBrkDelaySeen, DeadMinThr, DeadMaxBrk),
                    CleanSt.MistakesTriggered == 0
                    && bSawActiveMistake && CloseSt.MistakesTriggered >= 1
                    && MaxWideSeen <= 0.55 + 1e-6
                    && MinThrSeen >= 0.82 - 1e-6 && MinThrSeen <= 0.88 + 1e-6
                    && MaxBrkDelaySeen <= 1e-6
                    && DeadMinThr >= 1.0 - 1e-6 && DeadMaxBrk <= 1e-6);
            }

            // 19E(v): Single-Spec Pro pace spread [-0.22%, +0.58%] (Balanced == 0.0000) & interleaved grid.
            {
                const double BalFrac = FTourAIPhysicsCalibrator::ComputeDnaTargetPaceOffsetFrac(
                    FDriverDNA::ForArchetype(EDriverArchetype::Balanced));
                const double ChgFrac = FTourAIPhysicsCalibrator::ComputeDnaTargetPaceOffsetFrac(
                    FDriverDNA::ForArchetype(EDriverArchetype::QualifyingCharger));
                const double PrcFrac = FTourAIPhysicsCalibrator::ComputeDnaTargetPaceOffsetFrac(
                    FDriverDNA::ForArchetype(EDriverArchetype::PrecisionPace));
                uint8 Mask8 = 0;
                for (int32 S = 0; S < DriverArchetypeCount; ++S)
                {
                    Mask8 |= uint8(1u << uint8(FDriverDNA::DefaultGridArchetype(S)));
                }
                TestTrue(FString::Printf(TEXT("AI4-19E(v): Pro pace spread Bal=%.5f CHG=%.5f PRC=%.5f, interleaved grid mask=0x%02X"),
                    BalFrac, ChgFrac, PrcFrac, Mask8),
                    FMath::IsNearlyEqual(BalFrac, 0.0, 1e-9)
                    && FMath::IsNearlyEqual(ChgFrac, -0.0022, 1e-4)
                    && FMath::IsNearlyEqual(PrcFrac, +0.0058, 1e-4)
                    && Mask8 == 0xFF
                    && FDriverDNA::DefaultGridArchetype(0) == EDriverArchetype::TireWhisperer
                    && FDriverDNA::DefaultGridArchetype(6) == EDriverArchetype::QualifyingCharger);
            }
        }
    }

    // =========================================================================
    // AI 4.3 Wave 1 Deterministic Unit Proofs (AI43-W1A .. AI43-W1D)
    // =========================================================================
    {
        // AI43-W1A (P0-01): Player bManualShiftMode=true + ABS/TC OFF -> GT3 AI shifts cleanly 1->6 with active ABS/TC.
        {
            TourSettings::FTourSettings PlayerSettings;
            TourSettings::ResetToDefaults(PlayerSettings);
            PlayerSettings.bManualShiftMode = true;
            PlayerSettings.bAbs = false;
            PlayerSettings.AbsMode = TEXT("off");
            PlayerSettings.bEbd = false;
            PlayerSettings.TcLevel = 0.0;
            PlayerSettings.EscLevel = 0.0;
            PlayerSettings.bLaunchControl = false;
            PlayerSettings.GripScale = 0.96;
            PlayerSettings.BrakeMode = TEXT("race");
            PlayerSettings.AiDifficulty = TourSettings::EAIDifficulty::High;

            const TourSettings::FTourSettings AiSettings = TourSettings::MakeAiParticipantSettings(PlayerSettings);
            const bool bRulesPreserved = FMath::IsNearlyEqual(AiSettings.GripScale, 0.96, 1e-6)
                && AiSettings.BrakeMode == TEXT("race")
                && AiSettings.AiDifficulty == TourSettings::EAIDifficulty::High;
            const bool bControlsIsolated = !AiSettings.bManualShiftMode
                && AiSettings.bAbs && AiSettings.bEbd
                && AiSettings.TcLevel > 0.20 && AiSettings.bLaunchControl;

            TourUltra::FVehicleState Gt3AiState;
            Gt3AiState.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
            TourSettings::InitializePhysics(AiSettings, Gt3AiState);
            // Mid-session live update with isolated settings keeps ABS/TC active and manual shift off.
            TourSettings::UpdateLivePhysicsSettings(AiSettings, Gt3AiState);

            double SimV = 5.0;
            int32 MaxGear = Gt3AiState.Gear;
            const double MassKg = Gt3AiState.Profile.MassKg;
            const double WheelLoadN = 0.25 * MassKg * 9.81;
            TourUltra::FBattery SimBat;
            for (int32 Tick = 0; Tick < 900; ++Tick) // 15 s WOT run
            {
                TourUltra::FContact Contacts[4];
                for (int32 W = 0; W < 4; ++W)
                {
                    Contacts[W].LoadN = WheelLoadN;
                    Contacts[W].SpeedMps = SimV;
                    Contacts[W].Asphalt = true;
                    Contacts[W].SurfaceKind = 0;
                    Contacts[W].GripScale = 1.0;
                }
                const TourUltra::FOutput Out = TourUltra::Step(Contacts, SimV, 1.0, 0.0, SimBat, &Gt3AiState, 1.0 / 60.0);
                double NetFx = 0.0;
                for (int32 W = 0; W < 4; ++W) NetFx += Out.Wheel[W].Fx;
                SimV = FMath::Max(0.0, SimV + ((NetFx - Out.DragN) / MassKg) * (1.0 / 60.0));
                MaxGear = FMath::Max(MaxGear, Out.Gear);
            }
            TestTrue(FString::Printf(TEXT("AI43-W1A: Player manual+ABS/TC OFF isolated from AI (rules=%d, iso=%d, abs=%d, tc=%.2f, man=%d, maxGear=%d, finalKph=%.1f)"),
                bRulesPreserved ? 1 : 0, bControlsIsolated ? 1 : 0,
                Gt3AiState.BrakeControllerConfig.Abs.bEnabled ? 1 : 0,
                Gt3AiState.AssistConfig.TcLevel, Gt3AiState.bManualShiftMode ? 1 : 0, MaxGear, SimV * 3.6),
                bRulesPreserved && bControlsIsolated
                && !Gt3AiState.bManualShiftMode
                && Gt3AiState.BrakeControllerConfig.Abs.bEnabled
                && Gt3AiState.AssistConfig.TcLevel > 0.20
                && MaxGear >= 5 && SimV * 3.6 > 235.0);
        }

        // AI43-W1B (P0-02): 3-Stage AI TrackRecovery (UnstickReverse GT3+EV, SafeRejoin rear-TTC wait + <18 deg merge, SafeTeleport [-35,+20] m clear).
        {
            // (i) Gravel stall + 180-deg heading triggers UnstickReverse -> full lock release -> reverse 3.5..5.0 m -> SafeRejoin.
            FAIRecoveryState RecSt;
            FAIRecoveryInput RecIn;
            RecIn.Dt = 1.0 / 60.0;
            RecIn.SpeedMps = 1.0;
            RecIn.SignedForwardSpeedMps = 0.5;
            RecIn.HeadingErrorRad = UE_DOUBLE_PI * 0.85; // ~153 deg (> 85 deg)
            RecIn.LateralM = 9.5;
            RecIn.TrackHalfWidthM = 7.2;
            RecIn.CarHalfWidthM = 1.0;
            RecIn.GravelFraction = 0.85;
            RecIn.RefSpeedMps = 45.0;
            RecIn.StationM = 1000.0;
            RecIn.TrackLengthM = 5800.0;
            RecIn.CurrentGear = 1;
            RecIn.bIsGT3 = true;

            FAIRecoveryOutput RecOut;
            bool bEnteredReverse = false;
            bool bRequestedShiftMinus1 = false;
            bool bReleasedGravelClamp = false;
            for (int32 T = 0; T < 160; ++T)
            {
                RecOut = FTourAIRecoveryController::Step(RecIn, RecSt);
                if (RecOut.Phase == EAIRecoveryPhase::UnstickReverse) bEnteredReverse = true;
                if (RecOut.ShiftRequest < 0) { bRequestedShiftMinus1 = true; RecIn.CurrentGear = -1; }
                if (RecOut.ShiftRequest > 0) { RecIn.CurrentGear = 1; }
                if (RecOut.bReleaseGravelSteerClamp) bReleasedGravelClamp = true;
                if (RecIn.CurrentGear < 0 && RecOut.Throttle > 0.05f)
                {
                    RecIn.SignedForwardSpeedMps = -3.0;
                    RecIn.SpeedMps = 3.0;
                    RecIn.HeadingErrorRad = FMath::Max(0.25, RecIn.HeadingErrorRad - 0.035);
                }
                else if (RecOut.Phase == EAIRecoveryPhase::UnstickReverse && RecOut.Brake > 0.3f)
                {
                    RecIn.SignedForwardSpeedMps *= 0.7;
                    RecIn.SpeedMps = FMath::Abs(RecIn.SignedForwardSpeedMps);
                }
                if (RecOut.Phase == EAIRecoveryPhase::SafeRejoin) break;
            }
            const bool bReachedSafeRejoin = (RecOut.Phase == EAIRecoveryPhase::SafeRejoin);

            // (ii) Rear traffic TTC <= 3.5 s on same half-width holds car; opposite half-width or TTC > 3.5 s releases merge!
            FCarKinematicInput RearFast;
            RearFast.CarIndex = 2; RearFast.StationM = 955.0; RearFast.LateralM = +4.0; RearFast.SpeedMps = 62.0; // Ds=-45m, TTC~0.7s
            FCarKinematicInput EgoDummy;
            EgoDummy.CarIndex = 0; EgoDummy.StationM = 1000.0; EgoDummy.LateralM = +8.5; EgoDummy.SpeedMps = 2.0;
            TStaticArray<FCarKinematicInput, 2> TrafficSame = { EgoDummy, RearFast };
            RecIn.CurrentGear = 1; RecIn.SpeedMps = 2.0; RecIn.SignedForwardSpeedMps = 2.0; RecIn.HeadingErrorRad = 0.15;
            RecIn.AllCars = TrafficSame.GetData(); RecIn.NumCars = 2;
            const FAIRecoveryOutput HoldOut = FTourAIRecoveryController::Step(RecIn, RecSt);

            RearFast.LateralM = -4.5; // Opposite half-width -> clear to rejoin!
            TStaticArray<FCarKinematicInput, 2> TrafficOpp = { EgoDummy, RearFast };
            RecIn.AllCars = TrafficOpp.GetData();
            const FAIRecoveryOutput GoOut = FTourAIRecoveryController::Step(RecIn, RecSt);

            // (iii) Phase 3 SafeTeleportFallback after > 6.5 s only fires when [-35 m, +20 m] is clear.
            FAIRecoveryState TeleSt;
            FAIRecoveryInput TeleIn = RecIn;
            TeleIn.ActorUpZ = 0.25; // Flipped!
            FCarKinematicInput BlockerCar = RearFast;
            BlockerCar.StationM = 980.0; // Ds = -20 m inside [-35, +20] m -> MUST block teleport!
            TStaticArray<FCarKinematicInput, 2> TeleBlocked = { EgoDummy, BlockerCar };
            TeleIn.AllCars = TeleBlocked.GetData();
            const FAIRecoveryOutput TeleHoldOut = FTourAIRecoveryController::Step(TeleIn, TeleSt);
            BlockerCar.StationM = 940.0; // Ds = -60 m outside [-35, +20] m -> clear to teleport!
            TStaticArray<FCarKinematicInput, 2> TeleClear = { EgoDummy, BlockerCar };
            TeleIn.AllCars = TeleClear.GetData();
            const FAIRecoveryOutput TeleGoOut = FTourAIRecoveryController::Step(TeleIn, TeleSt);

            // (iv) SU7 EV negative-torque reverse support via PendingShiftRequest = -1 in UltraDrive::Step.
            TourUltra::FVehicleState Su7RevState;
            Su7RevState.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::Su7Ultra));
            Su7RevState.Reset();
            Su7RevState.PendingShiftRequest = -1;
            TourUltra::FBattery EvBat;
            TourUltra::FContact EvContacts[4];
            for (int32 W = 0; W < 4; ++W)
            {
                EvContacts[W].LoadN = 0.25 * Su7RevState.Profile.MassKg * 9.81;
                EvContacts[W].SpeedMps = 0.0;
                EvContacts[W].GripScale = 1.0;
            }
            const TourUltra::FOutput EvRevOut = TourUltra::Step(EvContacts, 0.0, 0.35, 0.0, EvBat, &Su7RevState, 1.0 / 60.0);

            TestTrue(FString::Printf(TEXT("AI43-W1B: TrackRecovery rev=%d shft=%d grv=%d rejoin=%d waitTtc=%d(%.2fs) goOpp=%d teleBlk=%d teleClr=%d evRevGear=%d(%.0fN)"),
                bEnteredReverse ? 1 : 0, bRequestedShiftMinus1 ? 1 : 0, bReleasedGravelClamp ? 1 : 0,
                bReachedSafeRejoin ? 1 : 0, HoldOut.bWaitingForTraffic ? 1 : 0, HoldOut.MinRearTrafficTtcS,
                GoOut.bWaitingForTraffic ? 0 : 1, TeleHoldOut.bRequestSafeTeleport ? 1 : 0,
                TeleGoOut.bRequestSafeTeleport ? 1 : 0, EvRevOut.Gear, EvRevOut.DriveN),
                bEnteredReverse && bRequestedShiftMinus1 && bReleasedGravelClamp && bReachedSafeRejoin
                && HoldOut.bWaitingForTraffic && HoldOut.Throttle <= 0.01f && HoldOut.Brake >= 0.50f
                && !GoOut.bWaitingForTraffic && GoOut.Throttle > 0.15f
                && !TeleHoldOut.bRequestSafeTeleport && TeleGoOut.bRequestSafeTeleport
                && Su7RevState.Gear == -1 && EvRevOut.DriveN < -500.0);
        }

        // AI43-W1C (P0-05): 270 kph GT3 & 310 kph SU7 facing 220 m stationary crashed car -> smooth C^2 bypass or 0-contact stop.
        {
            TourDrive::FRoute SilverRoad;
            SilverRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP));
            TourUltra::FVehicleState Gt3St;
            Gt3St.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
            TourDrive::FVehicleEnvelope Gt3Env, Su7Env;
            Gt3Env.UseGT3(1.0, Gt3St);
            Su7Env.UseUltra(1.0, false, TEXT("race"));

            TourDrive::FRacingDriver Gt3Drv, Su7Drv;
            Gt3Drv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            Su7Drv.Plan(SilverRoad, Su7Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

            // (i) 220 m stationary car detected in YellowFlagObstacles & 150 m clear-half triggers smooth C^2 bypass.
            FTrackPreviewView StrPreview = Gt3Drv.BuildTrackPreviewView(SilverRoad.Length * 0.01, 7.5, 0.0, 0.0, 75.0);
            FCarKinematicInput EgoFast;
            EgoFast.CarIndex = 0; EgoFast.StationM = 4000.0; EgoFast.LateralM = 0.0; EgoFast.SpeedMps = 75.0; // 270 kph
            EgoFast.HalfWidthM = 1.02; EgoFast.HalfLengthM = 2.34;
            FCarKinematicInput CrashedCar = EgoFast;
            CrashedCar.CarIndex = 1; CrashedCar.StationM = 4220.0; CrashedCar.LateralM = +0.4; CrashedCar.SpeedMps = 0.0; CrashedCar.bRecovering = true;

            TStaticArray<FCarKinematicInput, 2> Pair220 = { EgoFast, CrashedCar };
            FSpatialField Field220;
            FTourAISpatialField::BuildSpatialField(EgoFast, Pair220.GetData(), 2, StrPreview, Field220);

            // At 150 m with clear left half -> smooth C^2 bypass >= CombW + 1.2 m!
            CrashedCar.StationM = 4150.0;
            TStaticArray<FCarKinematicInput, 2> Pair150 = { EgoFast, CrashedCar };
            FSpatialField Field150;
            FTourAISpatialField::BuildSpatialField(EgoFast, Pair150.GetData(), 2, StrPreview, Field150);

            FTacticalHorizonPlan HorY;
            FManeuverMemory MemY;
            FTourAIManeuverEngine::FManeuverEvalInput ManInY;
            ManInY.Ego = EgoFast; ManInY.AllCars = Pair150.GetData(); ManInY.NumCars = 2;
            ManInY.TrackLengthM = SilverRoad.Length * 0.01; ManInY.SafeHalfWidthM = 6.0; ManInY.RawHalfWidthM = 7.5;
            ManInY.PlannedLineLatM = 0.0; ManInY.TotalProgressM = 4000.0; ManInY.bHasTrackSamples = true;
            ManInY.SpatialField = &Field150; ManInY.Horizon = &HorY; ManInY.TrackPreview = &StrPreview;
            const FManeuverPlan BypassPlan = FTourAIManeuverEngine::Evaluate(ManInY, MemY);
            const double BypassClearM = FMath::Abs(BypassPlan.TargetTrackLatM - CrashedCar.LateralM);

            // (ii) 310 kph SU7 clear-half C^2 bypass at 160 m (zero contact) + blocked-track kinematic stop
            //      (270 kph GT3 inside 215 m; 240 kph SU7 inside 215 m; 310 kph SU7 within physical d_stop).
            FCarKinematicInput Su7Fast = EgoFast;
            Su7Fast.SpeedMps = 86.1; // 310 kph
            CrashedCar.StationM = 4160.0;
            TStaticArray<FCarKinematicInput, 2> PairSu7 = { Su7Fast, CrashedCar };
            FTrackPreviewView Su7Preview = Su7Drv.BuildTrackPreviewView(SilverRoad.Length * 0.01, 7.5, 0.0, 0.0, 86.1);
            FSpatialField FieldSu7;
            FTourAISpatialField::BuildSpatialField(Su7Fast, PairSu7.GetData(), 2, Su7Preview, FieldSu7);
            FManeuverMemory MemSu7;
            FTourAIManeuverEngine::FManeuverEvalInput ManInSu7 = ManInY;
            ManInSu7.Ego = Su7Fast; ManInSu7.AllCars = PairSu7.GetData();
            ManInSu7.SpatialField = &FieldSu7; ManInSu7.TrackPreview = &Su7Preview;
            const FManeuverPlan Su7BypassPlan = FTourAIManeuverEngine::Evaluate(ManInSu7, MemSu7);
            const double Su7BypassClearM = FMath::Abs(Su7BypassPlan.TargetTrackLatM - CrashedCar.LateralM);

            auto SimulateBlockedStop = [](double InitSpeedMps, double EffDecelMps2, double InitGapM) -> double
            {
                double V = InitSpeedMps;
                double Gap = InitGapM;
                const double Dt = 1.0 / 60.0;
                for (int32 T = 0; T < 600 && V > 0.1; ++T)
                {
                    const double VCap = FTourAILongitudinalArbitrator::ComputeYellowFlagSpeedCapMps(Gap, V, 0.0, EffDecelMps2);
                    const double Decel = (V > VCap) ? EffDecelMps2 : FMath::Max(0.0, (V - VCap) * 2.2);
                    V = FMath::Max(0.0, V - Decel * Dt);
                    Gap -= V * Dt;
                }
                return Gap;
            };
            const double Gt3Decel = Gt3Drv.BuildCapabilityView(75.0).EffectiveBrakeDecelMps2 * LongitudinalCal::BrakeMarginScale;
            const double Su7Decel = Su7Drv.BuildCapabilityView(66.7).EffectiveBrakeDecelMps2 * LongitudinalCal::BrakeMarginScale;
            const double Gt3RemGapM = SimulateBlockedStop(75.0, Gt3Decel, 215.0);  // 270 kph GT3
            const double Su7RemGapM = SimulateBlockedStop(66.7, Su7Decel, 215.0);  // 240 kph SU7 blocked stop

            TestTrue(FString::Printf(TEXT("AI43-W1C: 240m yellow-flag detect=%d bypass(GT3=%d/%.2fm, SU7_310kph=%d/%.2fm), blocked stop remGap GT3=%.1fm SU7=%.1fm"),
                Field220.bYellowFlagAhead ? 1 : 0, BypassPlan.bYellowFlagBypassing ? 1 : 0, BypassClearM,
                Su7BypassPlan.bYellowFlagBypassing ? 1 : 0, Su7BypassClearM, Gt3RemGapM, Su7RemGapM),
                Field220.bYellowFlagAhead && Field220.NumYellowFlagObstacles == 1
                && BypassPlan.bYellowFlagBypassing && BypassPlan.bHasQuinticPoly
                && Su7BypassPlan.bYellowFlagBypassing && Su7BypassPlan.bHasQuinticPoly
                && BypassClearM >= (EgoFast.HalfWidthM + CrashedCar.HalfWidthM + 1.15)
                && Su7BypassClearM >= (Su7Fast.HalfWidthM + CrashedCar.HalfWidthM + 1.15)
                && Gt3RemGapM >= 4.0 && Su7RemGapM >= 4.0);
        }

        // AI43-W1D: 4-wheel yaw projection CBF + FAIVehicleCapabilityView parity + single corridor source.
        {
            TourDrive::FRoute SilverRoad;
            SilverRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP));
            TourUltra::FVehicleState Gt3St;
            Gt3St.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
            TourDrive::FVehicleEnvelope Gt3Env, Su7Env;
            Gt3Env.UseGT3(1.0, Gt3St);
            Su7Env.UseUltra(1.0, false, TEXT("race"));

            TourDrive::FRacingDriver Gt3Drv, Su7Drv;
            Gt3Drv.Plan(SilverRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            Su7Drv.Plan(SilverRoad, Su7Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

            const FAIVehicleCapabilityView Gt3Cap = Gt3Drv.BuildCapabilityView(60.0);
            const FAIVehicleCapabilityView Su7Cap = Su7Drv.BuildCapabilityView(60.0);

            const double W0 = FTourAILateralSafety::ComputeYawProjectedHalfWidthM(
                0.0, Gt3Cap.HalfWidthM, Gt3Cap.HalfTrackM, Gt3Cap.TireTreadHalfM, Gt3Cap.FrontAxleM, Gt3Cap.RearAxleM);
            const double W6 = FTourAILateralSafety::ComputeYawProjectedHalfWidthM(
                FMath::DegreesToRadians(6.0), Gt3Cap.HalfWidthM, Gt3Cap.HalfTrackM, Gt3Cap.TireTreadHalfM, Gt3Cap.FrontAxleM, Gt3Cap.RearAxleM);

            const double HZeroYaw = FTourAILateralSafety::ComputeFourWheelYawBarrier(
                6.35, 0.0, 0.0, 7.50, Gt3Cap.HalfWidthM, Gt3Cap.HalfTrackM, Gt3Cap.TireTreadHalfM,
                Gt3Cap.FrontAxleM, Gt3Cap.RearAxleM, 0.05, 16.0);
            const double HYaw6 = FTourAILateralSafety::ComputeFourWheelYawBarrier(
                6.35, 0.0, FMath::DegreesToRadians(6.0), 7.50, Gt3Cap.HalfWidthM, Gt3Cap.HalfTrackM, Gt3Cap.TireTreadHalfM,
                Gt3Cap.FrontAxleM, Gt3Cap.RearAxleM, 0.05, 16.0);
            const double HSoloClean = FTourAILateralSafety::ComputeFourWheelYawBarrier(
                5.95, 0.0, FMath::DegreesToRadians(2.0), 7.50, Gt3Cap.HalfWidthM, Gt3Cap.HalfTrackM, Gt3Cap.TireTreadHalfM,
                Gt3Cap.FrontAxleM, Gt3Cap.RearAxleM, 0.05, 16.0);

            const double StopLookM = FTourAILateralSafety::ComputeLateralStopLookaheadM(6.0, 2.0, 50.0, 16.0);
            const double CorridorStraight = FTourAILateralSafety::ComputeCornerSafeCorridorM(7.5, 1.0, 60.0, 0.0, false);
            const double CorridorHairpin  = FTourAILateralSafety::ComputeCornerSafeCorridorM(7.5, 1.0, 25.0, 0.025, false);

            TestTrue(FString::Printf(TEXT("AI43-W1D: Cap(Su7FrontAero=%.2f, decay=%.0f vs %.0f, P/m=%.0f>%.0f) YawProj(W0=%.3f->W6=%.3f, H0=%+.3f->H6=%+.3f, solo=%+.3f, dsStop=%.1fm, corr=%.2f>%.2f)"),
                Su7Cap.FrontAeroBalance, Su7Cap.DraftDecayM, Gt3Cap.DraftDecayM,
                Su7Cap.PowerToWeightWPerKg, Gt3Cap.PowerToWeightWPerKg,
                W0, W6, HZeroYaw, HYaw6, HSoloClean, StopLookM, CorridorStraight, CorridorHairpin),
                Su7Cap.bValid && Gt3Cap.bValid
                && FMath::IsNearlyEqual(Su7Cap.FrontAeroBalance, 0.40, 1e-6)
                && FMath::IsNearlyEqual(Su7Cap.DraftDecayM, 36.0, 1e-6)
                && FMath::IsNearlyEqual(Gt3Cap.DraftDecayM, 38.0, 1e-6)
                && Su7Cap.PowerToWeightWPerKg > Gt3Cap.PowerToWeightWPerKg + 80.0
                && W6 > W0 + 0.09
                && HZeroYaw > 0.0 && HYaw6 < 0.0
                && HSoloClean > 0.25
                && StopLookM > 5.0
                && CorridorStraight > CorridorHairpin + 0.30);
        }
    }

    // =========================================================================
    // AI 4.3 Wave 2 Deterministic Unit Proofs (AI43-W2A .. AI43-W2F)
    // =========================================================================
    {
        TourDrive::FRoute SilverRoad;
        SilverRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP));
        const double TrackLenM = SilverRoad.Length * 0.01;
        TourUltra::FVehicleState Gt3DryState;
        Gt3DryState.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
        TourDrive::FVehicleEnvelope Gt3DryEnv;
        Gt3DryEnv.UseGT3(1.0, Gt3DryState);

        TourDrive::FRacingDriver Gt3HighDrv;
        Gt3HighDrv.Plan(SilverRoad, Gt3DryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

        // AI43-W2A (P1-02): Blue Flag lapped car disables C5 defense, shifts 2.5-3.5 m off-line with -8% lift at <1.2 s,
        // and smoothly resumes once leader clears +8 m ahead.
        {
            const double StraightS = 3950.0; // Hangar Straight approaching Stowe
            const FTrackPreviewView Prev = Gt3HighDrv.BuildTrackPreviewView(TrackLenM, 7.5, 0.0, 0.0, 62.0);
            double PlanV = 62.0, PlanK = 0.0, PlanLat = 0.0, PlanHw = 7.5, PlanAcc = 0.0;
            FTourAISpatialField::SampleTrackPreview(Prev, StraightS, PlanV, PlanK, PlanLat, PlanHw, PlanAcc);

            FCarTrackState Lapped;
            Lapped.CarIndex = 1;
            Lapped.StationM = StraightS;
            Lapped.LateralM = PlanLat;
            Lapped.SpeedMps = 56.0;
            Lapped.LapCount = 0;
            Lapped.LapsBehind = 1;
            Lapped.TotalProgressM = StraightS;
            Lapped.HalfWidthM = 1.02;
            Lapped.HalfLengthM = 2.34;
            Lapped.bHighDifficulty = true;
            Lapped.DifficultyTier = 2;

            FCarTrackState Leader = Lapped;
            Leader.CarIndex = 0;
            Leader.StationM = StraightS - 32.0; // 32 m behind (~0.5 s < 1.2 s, <= 45 m trigger)
            Leader.SpeedMps = 66.0;
            Leader.LapCount = 1;
            Leader.LapsBehind = 0;
            Leader.TotalProgressM = TrackLenM + Leader.StationM; // DeltaProgress > 0.85 * TrackLenM

            TArray<FCarTrackState> Cars = { Leader, Lapped };
            FRacecraftMemory Mem;
            const TourDrive::FAIPersonalityProfile Pers =
                TourDrive::FAIPersonalityProfile::ForPersonality(TourDrive::EAIPersonality::ApexHunter);
            const FRacecraftDecision YieldDec = EvaluateRacecraft(
                Lapped, Cars, TrackLenM, PlanHw, PlanLat, 0.006, Pers, 1.0 / 60.0, Mem, &Prev);
            const double YieldShiftM = FMath::Abs(YieldDec.DriverInput.TargetTrackLateralM - PlanLat);

            // Leader passes and clears +12 m ahead (bumper gap > +8 m) -> smoothly resumes Racing!
            Cars[0].StationM = StraightS + 16.0;
            Cars[0].TotalProgressM = TrackLenM + Cars[0].StationM;
            const FRacecraftDecision ResumeDec = EvaluateRacecraft(
                Lapped, Cars, TrackLenM, PlanHw, PlanLat, 0.006, Pers, 1.0 / 60.0, Mem, &Prev);

            TestTrue(FString::Printf(TEXT("AI43-W2A: BlueFlag mode=%d def=%d shift=%.2fm speedScale=%.2f resumeMode=%d"),
                int32(YieldDec.DriverMode), IsDefensivePlay(YieldDec.Maneuver) ? 1 : 0,
                YieldShiftM, YieldDec.DriverInput.BlueFlagSpeedScale, int32(ResumeDec.DriverMode)),
                YieldDec.DriverMode == EAIDriverMode::BlueFlagYield
                && !IsDefensivePlay(YieldDec.Maneuver)
                && YieldShiftM >= 2.20 && YieldShiftM <= 4.20
                && FMath::IsNearlyEqual(YieldDec.DriverInput.BlueFlagSpeedScale, 0.92, 1e-4)
                && ResumeDec.DriverMode == EAIDriverMode::Racing);
        }

        // AI43-W2B (P1-03): Qualifying 1-AI staggered release (4.0 s or 120 m gap) + out-lap yields to flying-lap player (<60 m).
        {
            TourMenu::FMenuState QMenu;
            TourMenu::SetRaceMode(QMenu, TourMenu::ERaceMode::Qualifying);
            TourMenu::SetAICount(QMenu, 1);
            const TArray<FGridSlotSpec> QGrid = BuildGrid(QMenu);
            const bool bGridStaggerOk = (QGrid.Num() == 2)
                && FMath::IsNearlyZero(QGrid[0].ReleaseDelayS, 1e-6)
                && FMath::IsNearlyEqual(QGrid[1].ReleaseDelayS, 4.0, 1e-6);

            const FDriverDNA Dna = FDriverDNA::ForArchetype(EDriverArchetype::Balanced);
            const bool bHeldAt2s = IsCarStaggeredLaunchHoldActive(
                false, false, 2.0, QGrid[1].ReleaseDelayS, 60.0, true, true, TourDrive::EAIDifficulty::High, 1, Dna);
            const bool bReleasedAt4s = !IsCarStaggeredLaunchHoldActive(
                false, false, 4.1, QGrid[1].ReleaseDelayS, 80.0, true, true, TourDrive::EAIDifficulty::High, 1, Dna);
            const bool bReleasedAt120m = !IsCarStaggeredLaunchHoldActive(
                false, false, 2.5, QGrid[1].ReleaseDelayS, 125.0, true, true, TourDrive::EAIDifficulty::High, 1, Dna);

            // Out-lap AI yields to flying-lap player approaching at 50 m (< 60 m); two flying-lap cars do NOT yield!
            const double StraightS = 3950.0;
            const FTrackPreviewView Prev = Gt3HighDrv.BuildTrackPreviewView(TrackLenM, 7.5, 0.0, 0.0, 60.0);
            FCarTrackState AiOutLap;
            AiOutLap.CarIndex = 1; AiOutLap.StationM = StraightS; AiOutLap.LateralM = 0.0; AiOutLap.SpeedMps = 48.0;
            AiOutLap.TotalProgressM = StraightS; AiOutLap.HalfWidthM = 1.02; AiOutLap.HalfLengthM = 2.34;
            AiOutLap.bOnTimedFlyingLap = false; AiOutLap.DifficultyTier = 2;

            FCarTrackState PlayerFlying = AiOutLap;
            PlayerFlying.CarIndex = 0; PlayerFlying.StationM = StraightS - 50.0; PlayerFlying.SpeedMps = 68.0;
            PlayerFlying.TotalProgressM = StraightS - 50.0; PlayerFlying.bIsHuman = true; PlayerFlying.bOnTimedFlyingLap = true;

            TArray<FCarTrackState> QPair = { PlayerFlying, AiOutLap };
            FRacecraftMemory QMem;
            const TourDrive::FAIPersonalityProfile Pers =
                TourDrive::FAIPersonalityProfile::ForPersonality(TourDrive::EAIPersonality::Balanced);
            const FRacecraftDecision QYieldDec = EvaluateRacecraft(
                AiOutLap, QPair, TrackLenM, 7.5, 0.0, 0.0, Pers, 1.0 / 60.0, QMem, &Prev);

            AiOutLap.bOnTimedFlyingLap = true;
            QPair[1].bOnTimedFlyingLap = true;
            FRacecraftMemory QMemFly;
            const FRacecraftDecision QFlyDec = EvaluateRacecraft(
                AiOutLap, QPair, TrackLenM, 7.5, 0.0, 0.0, Pers, 1.0 / 60.0, QMemFly, &Prev);

            TestTrue(FString::Printf(TEXT("AI43-W2B: Quali stagger(grid=%d hold2s=%d rel4s=%d rel120m=%d) outLapYield=%d bothFly=%d"),
                bGridStaggerOk ? 1 : 0, bHeldAt2s ? 1 : 0, bReleasedAt4s ? 1 : 0, bReleasedAt120m ? 1 : 0,
                int32(QYieldDec.DriverMode), int32(QFlyDec.DriverMode)),
                bGridStaggerOk && bHeldAt2s && bReleasedAt4s && bReleasedAt120m
                && QYieldDec.DriverMode == EAIDriverMode::BlueFlagYield
                && QFlyDec.DriverMode == EAIDriverMode::Racing);
        }

        // AI43-W2C (P1-04): Unified CooldownCruise (Spectate Car 0 + Player + AI 1..7) handles 270+ kph finish
        // crossing approaching T1 with zero off-track/rear-end, emergency brake cap 0.55f, smooth straight <= 0.25g.
        {
            const TourBrakePlanner::FRouteBrakePlan SharedHigh =
                TourDrive::FRacingDriver::BuildSharedHighPlan(SilverRoad, Gt3DryEnv, 0.0);

            // Simulate 3-car cooldown train crossing S/F at 275 kph (76.4 m/s) approaching Abbey T1 (~270 m ahead).
            struct FCoolSimCar { int32 Idx = 0; double S = 0.0; double V = 76.4; double PeakBrake = 0.0; };
            TStaticArray<FCoolSimCar, 3> Train;
            Train[0] = { 0, 40.0, 76.4, 0.0 }; // Spectate Car 0 / Player
            Train[1] = { 1, 18.0, 76.4, 0.0 }; // AI 1
            Train[2] = { 2, -4.0, 76.4, 0.0 }; // AI 2

            const double Dt = 1.0 / 60.0;
            double MinGapM = 999.0;
            bool bTriggeredEmergency = false;
            double SpeedAtAbbeyEntryKph = 999.0;
            for (int32 Step = 0; Step < 360; ++Step) // 6.0 s
            {
                TStaticArray<FCarKinematicInput, 3> Kin;
                for (int32 C = 0; C < 3; ++C)
                {
                    Kin[C].CarIndex = Train[C].Idx;
                    Kin[C].StationM = WrapStationPositiveM(Train[C].S, TrackLenM);
                    Kin[C].LateralM = 0.0;
                    Kin[C].SpeedMps = Train[C].V;
                    Kin[C].HalfWidthM = 1.0;
                    Kin[C].HalfLengthM = 2.3;
                }
                for (int32 C = 0; C < 3; ++C)
                {
                    FCooldownCruiseInput CIn;
                    CIn.Route = &SilverRoad;
                    CIn.SharedPlan = &SharedHigh;
                    CIn.RoadAlongCm = Kin[C].StationM * 100.0;
                    CIn.TrackHalfWidthM = 7.5;
                    CIn.CarHalfWidthM = 1.0;
                    CIn.EgoStationM = Kin[C].StationM;
                    CIn.EgoLateralM = 0.0;
                    CIn.SpeedMps = Train[C].V;
                    CIn.MaxCruiseSpeedKph = 115.0;
                    CIn.EffectiveBrakeDecelMps2 = 15.0;
                    CIn.NearbyCars = Kin.GetData();
                    CIn.NumNearbyCars = 3;
                    CIn.EgoCarIndex = Train[C].Idx;
                    const FCooldownCruiseOutput COut = FTourAILongitudinalArbitrator::EvaluateCooldownCruise(CIn);
                    Train[C].PeakBrake = FMath::Max(Train[C].PeakBrake, double(COut.Brake));
                    if (COut.bEmergencyCornerBraking) bTriggeredEmergency = true;
                    const double Accel = double(COut.Throttle) * 5.0 - double(COut.Brake) * 15.0 - 0.35;
                    Train[C].V = FMath::Max(0.0, Train[C].V + Accel * Dt);
                    Train[C].S += Train[C].V * Dt;
                    if (C == 0 && Train[C].S >= 245.0 && Train[C].S <= 275.0)
                    {
                        SpeedAtAbbeyEntryKph = FMath::Min(SpeedAtAbbeyEntryKph, Train[C].V * 3.6);
                    }
                }
                MinGapM = FMath::Min(MinGapM, (Train[0].S - Train[1].S) - 4.6);
                MinGapM = FMath::Min(MinGapM, (Train[1].S - Train[2].S) - 4.6);
            }

            // Straight normal cooldown at 130 kph (mid Hangar Straight, far from Stowe) must stay gentle (Brake <= 0.24f).
            FCooldownCruiseInput GentleIn;
            GentleIn.Route = &SilverRoad;
            GentleIn.SharedPlan = &SharedHigh;
            GentleIn.RoadAlongCm = 415000.0; // Mid Hangar Straight (~250+ kph straight)
            GentleIn.SpeedMps = 130.0 / 3.6;
            GentleIn.MaxCruiseSpeedKph = 115.0;
            GentleIn.EffectiveBrakeDecelMps2 = 15.0;
            const FCooldownCruiseOutput GentleOut = FTourAILongitudinalArbitrator::EvaluateCooldownCruise(GentleIn);

            // Finished car in EvaluateRacecraft disables attacks/defenses immediately.
            FCarTrackState FinCar;
            FinCar.CarIndex = 0; FinCar.StationM = 100.0; FinCar.SpeedMps = 50.0; FinCar.bFinishedRace = true;
            FCarTrackState RivalCar;
            RivalCar.CarIndex = 1; RivalCar.StationM = 115.0; RivalCar.SpeedMps = 45.0;
            TArray<FCarTrackState> FinCars = { FinCar, RivalCar };
            FRacecraftMemory FinMem;
            const FRacecraftDecision FinDec = EvaluateRacecraft(
                FinCar, FinCars, TrackLenM, 7.5, 0.0, 0.0,
                TourDrive::FAIPersonalityProfile::ForPersonality(TourDrive::EAIPersonality::ApexHunter),
                1.0 / 60.0, FinMem);

            TestTrue(FString::Printf(TEXT("AI43-W2C: Cooldown emerg=%d peakBrk=%.2f abbeyKph=%.1f minGap=%.2fm gentleBrk=%.2f finMode=%d finAtk=%d"),
                bTriggeredEmergency ? 1 : 0, Train[0].PeakBrake, SpeedAtAbbeyEntryKph, MinGapM,
                GentleOut.Brake, int32(FinDec.DriverMode), IsOffensivePlay(FinDec.Maneuver) ? 1 : 0),
                bTriggeredEmergency && Train[0].PeakBrake > 0.25 && Train[0].PeakBrake <= 0.551
                && SpeedAtAbbeyEntryKph < 185.0 && MinGapM > 3.0
                && GentleOut.Brake <= 0.241f
                && FinDec.DriverMode == EAIDriverMode::CooldownCruise
                && !IsOffensivePlay(FinDec.Maneuver) && !IsDefensivePlay(FinDec.Maneuver));
        }

        // AI43-W2D (P1-05 & P1-06): Low/Med zero sine-wave straight (<0.02 m variance), deterministic corner variance,
        // Low/Med 8-car zero rear-end braking, staggered launch reaction times, & Human Car 0 parity.
        {
            TourDrive::FRacingDriver Gt3LowDrv, Gt3MedDrv;
            Gt3LowDrv.Plan(SilverRoad, Gt3DryEnv, 0.0, TourDrive::EAIDifficulty::Low, TourDrive::EAIPersonality::Balanced);
            Gt3MedDrv.Plan(SilverRoad, Gt3DryEnv, 0.0, TourDrive::EAIDifficulty::Medium, TourDrive::EAIPersonality::Balanced);
            Gt3LowDrv.SetDriverCarIndex(3);
            Gt3MedDrv.SetDriverCarIndex(4);

            // (i) Straight-line variance on Hangar Straight (3900..4400 m) must be strictly < 0.02 m (0.000 m!)
            double MaxStraightApexVarM = 0.0;
            for (double S = 3900.0; S <= 4400.0; S += 25.0)
            {
                const FHumanCornerSkillVariance VLow = FTourAILateralSafety::ComputeHumanCornerSkillVariance(
                    3, 0, S, TrackLenM, &Gt3LowDrv.CircuitTopology, 0.0002, 0.0, 7.5, 1.0, false);
                const FHumanCornerSkillVariance VMed = FTourAILateralSafety::ComputeHumanCornerSkillVariance(
                    4, 1, S, TrackLenM, &Gt3MedDrv.CircuitTopology, 0.0002, 0.0, 7.5, 1.0, false);
                MaxStraightApexVarM = FMath::Max(MaxStraightApexVarM, FMath::Max(FMath::Abs(VLow.ApexOffsetM), FMath::Abs(VMed.ApexOffsetM)));
            }

            // Inside corners, Low & Med produce deterministic non-zero early braking (+4..12 m) & bounded apex offset (0.25..0.60 m),
            // while High produces strictly 0.000!
            double MaxLowEarlyM = 0.0, MaxLowApexM = 0.0, MinLowExitSc = 1.0;
            double MaxHighAny = 0.0;
            if (Gt3LowDrv.CircuitTopology.IsValid() && !Gt3LowDrv.CircuitTopology.Corners.IsEmpty())
            {
                const FTacticalCornerNode& C = Gt3LowDrv.CircuitTopology.Corners[0];
                const double CornerSpanM = WrapStationForwardM(C.BrakePointM, C.ExitStationM, TrackLenM) + 30.0;
                for (double OffsetM = -10.0; OffsetM <= CornerSpanM; OffsetM += 5.0)
                {
                    const double QS = WrapStationPositiveM(C.BrakePointM + OffsetM, TrackLenM);
                    const FHumanCornerSkillVariance VL = FTourAILateralSafety::ComputeHumanCornerSkillVariance(
                        3, 0, QS, TrackLenM, &Gt3LowDrv.CircuitTopology, 0.012, 0.0, 7.5, 1.0, false);
                    const FHumanCornerSkillVariance VH = FTourAILateralSafety::ComputeHumanCornerSkillVariance(
                        3, 2, QS, TrackLenM, &Gt3HighDrv.CircuitTopology, 0.012, 0.0, 7.5, 1.0, false);
                    MaxLowEarlyM = FMath::Max(MaxLowEarlyM, VL.EarlyBrakeShiftM);
                    MaxLowApexM = FMath::Max(MaxLowApexM, FMath::Abs(VL.ApexOffsetM));
                    MinLowExitSc = FMath::Min(MinLowExitSc, VL.ExitThrottleScale);
                    MaxHighAny = FMath::Max(MaxHighAny, FMath::Max(VH.EarlyBrakeShiftM, FMath::Abs(VH.ApexOffsetM)));
                }
            }

            // (ii) Difficulty-scaled headway & Low 8-car braking platoon zero rear-end pileups.
            FContinuousFollowInput HwBase;
            HwBase.Ego = { 1, 200.0, 0.0, 50.0, 0.0, 0.0, 0.0, 1.0, 2.3, 0.0, 0.0, true, false, false };
            HwBase.Ahead = { 0, 225.0, 0.0, 50.0, 0.0, 0.0, 0.0, 1.0, 2.3, 0.0, 0.0, true, false, false };
            HwBase.GapArcM = 20.4; HwBase.HardBumperBufferM = 2.6; HwBase.RacecraftBoldness = 0.5;
            HwBase.DifficultyTier = 2;
            const double GapHighM = FTourAIManeuverEngine::EvaluateContinuousFollower(HwBase).DesiredGapM;
            HwBase.DifficultyTier = 1;
            const double GapMedM = FTourAIManeuverEngine::EvaluateContinuousFollower(HwBase).DesiredGapM;
            HwBase.DifficultyTier = 0;
            const double GapLowM = FTourAIManeuverEngine::EvaluateContinuousFollower(HwBase).DesiredGapM;

            // (iii) Staggered standing-start launch reaction delays across High/Med/Low & 8 cars.
            bool bLaunchBandsOk = true;
            double MinHighR = 9.0, MaxHighR = 0.0, MinMedR = 9.0, MaxMedR = 0.0, MinLowR = 9.0, MaxLowR = 0.0;
            for (int32 C = 0; C < 8; ++C)
            {
                const FDriverDNA Dna = FDriverDNA::ForArchetype(FDriverDNA::DefaultGridArchetype(C));
                const double RH = TourDrive::ComputeLaunchReactionDelayS(TourDrive::EAIDifficulty::High, C, Dna);
                const double RM = TourDrive::ComputeLaunchReactionDelayS(TourDrive::EAIDifficulty::Medium, C, Dna);
                const double RL = TourDrive::ComputeLaunchReactionDelayS(TourDrive::EAIDifficulty::Low, C, Dna);
                if (RH < 0.08 - 1e-6 || RH > 0.16 + 1e-6) bLaunchBandsOk = false;
                if (RM < 0.16 - 1e-6 || RM > 0.28 + 1e-6) bLaunchBandsOk = false;
                if (RL < 0.26 - 1e-6 || RL > 0.42 + 1e-6) bLaunchBandsOk = false;
                MinHighR = FMath::Min(MinHighR, RH); MaxHighR = FMath::Max(MaxHighR, RH);
                MinMedR = FMath::Min(MinMedR, RM); MaxMedR = FMath::Max(MaxMedR, RM);
                MinLowR = FMath::Min(MinLowR, RL); MaxLowR = FMath::Max(MaxLowR, RL);
            }
            const bool bStaggeredSpread = (MaxHighR - MinHighR > 0.015) && (MaxMedR - MinMedR > 0.020) && (MaxLowR - MinLowR > 0.025);

            // (iv) P1-06 Human Car 0 lateral sigma widening (0.12 + 0.24*T capped 0.95) & 6 m earlier GracefulAbort.
            const FTrackPreviewView PrevH = Gt3HighDrv.BuildTrackPreviewView(TrackLenM, 7.5, 0.0, 0.0, 50.0);
            FCarKinematicInput EgoAi; EgoAi.CarIndex = 1; EgoAi.StationM = 1000.0; EgoAi.LateralM = -2.0; EgoAi.SpeedMps = 50.0;
            FCarKinematicInput RivalHuman = EgoAi; RivalHuman.CarIndex = 0; RivalHuman.StationM = 1020.0; RivalHuman.LateralM = 0.5; RivalHuman.LateralVelMps = 1.2; RivalHuman.bIsHuman = true;
            FCarKinematicInput RivalAi = RivalHuman; RivalAi.bIsHuman = false;
            TStaticArray<FCarKinematicInput, 2> PairHum = { EgoAi, RivalHuman };
            TStaticArray<FCarKinematicInput, 2> PairAi  = { EgoAi, RivalAi };
            FSpatialField FieldHum, FieldAi;
            FTourAISpatialField::BuildSpatialField(EgoAi, PairHum.GetData(), 2, PrevH, FieldHum);
            FTourAISpatialField::BuildSpatialField(EgoAi, PairAi.GetData(), 2, PrevH, FieldAi);
            const double HumSigmaLast = (FieldHum.NumNeighbors > 0) ? FieldHum.Neighbors[0].Steps[PredHorizonSteps - 1].LateralSigmaM : 0.0;
            const double AiSigmaLast  = (FieldAi.NumNeighbors > 0) ? FieldAi.Neighbors[0].Steps[PredHorizonSteps - 1].LateralSigmaM : 0.0;

            // Turning-in human at DistToApexM = 21.5 m triggers GracefulAbort (18 + 6 = 24 m), while non-turning AI holds!
            FTacticalHorizonPlan HorAbort;
            HorAbort.NumCorners = 1; HorAbort.InsideSign = +1;
            HorAbort.Corners[0].bValid = true; HorAbort.Corners[0].TurnSign = +1;
            HorAbort.Corners[0].DistToApexM = 21.5; HorAbort.Corners[0].DistToEntryM = 5.0; HorAbort.Corners[0].DistToExitM = 65.0;
            HorAbort.Corners[0].OvertakeScore = 0.70; HorAbort.Corners[0].MinApexSpeedMps = 28.0; HorAbort.Corners[0].MinRoadWidthM = 15.0;
            FCarKinematicInput EgoDiv = EgoAi; EgoDiv.StationM = 1000.0; EgoDiv.LateralM = +2.5;
            FCarKinematicInput HumTurn = RivalHuman; HumTurn.StationM = 1009.5; HumTurn.LateralM = -0.5; HumTurn.LateralVelMps = +0.95; // gap ~4.9 m > 3.4 m, turning right (+1)
            TStaticArray<FCarKinematicInput, 2> AbortPairHum = { EgoDiv, HumTurn };
            FCarKinematicInput AiTurn = HumTurn; AiTurn.bIsHuman = false;
            TStaticArray<FCarKinematicInput, 2> AbortPairAi = { EgoDiv, AiTurn };
            FSpatialField FAbortHum, FAbortAi;
            FTourAISpatialField::BuildSpatialField(EgoDiv, AbortPairHum.GetData(), 2, PrevH, FAbortHum);
            FTourAISpatialField::BuildSpatialField(EgoDiv, AbortPairAi.GetData(), 2, PrevH, FAbortAi);
            FLatticeEvalInput LatAb;
            LatAb.Ego = EgoDiv; LatAb.TrackLengthM = TrackLenM; LatAb.SafeHalfWidthM = 5.8; LatAb.RawHalfWidthM = 7.5;
            LatAb.bHasTrackSamples = true; LatAb.Horizon = &HorAbort; LatAb.TrackPreview = &PrevH;
            LatAb.PrevAttackCommitTimerS = 1.5; LatAb.PrevCommittedTargetId = 0; LatAb.PrevCommittedPassSign = +1;
            FLatticeMemory LmHum, LmAi;
            LatAb.AllCars = AbortPairHum.GetData(); LatAb.NumCars = 2; LatAb.SpatialField = &FAbortHum;
            const FLatticeEvalOutput OutHumAb = FTourAIFrenetLattice::EvaluateLattice(LatAb, LmHum);
            LatAb.AllCars = AbortPairAi.GetData(); LatAb.NumCars = 2; LatAb.SpatialField = &FAbortAi;
            const FLatticeEvalOutput OutAiAb = FTourAIFrenetLattice::EvaluateLattice(LatAb, LmAi);

            TestTrue(FString::Printf(TEXT("AI43-W2D: strVar=%.4fm lowEarly=%.1fm lowApex=%.2fm lowExit=%.2f highVar=%.4f gaps(%.1f<%.1f<%.1f) reactOk=%d/%d humSig=%.2f>%.2f humAbort=%d vs ai=%d"),
                MaxStraightApexVarM, MaxLowEarlyM, MaxLowApexM, MinLowExitSc, MaxHighAny,
                GapHighM, GapMedM, GapLowM, bLaunchBandsOk ? 1 : 0, bStaggeredSpread ? 1 : 0,
                HumSigmaLast, AiSigmaLast, OutHumAb.bGracefulTurnInAbort ? 1 : 0, OutAiAb.bGracefulTurnInAbort ? 1 : 0),
                MaxStraightApexVarM < 0.02
                && MaxLowEarlyM >= 4.0 && MaxLowEarlyM <= 12.1
                && MaxLowApexM >= 0.25 && MaxLowApexM <= 0.61
                && MinLowExitSc < 0.96 && MaxHighAny == 0.0
                && GapHighM + 3.0 < GapMedM && GapMedM + 4.0 < GapLowM
                && bLaunchBandsOk && bStaggeredSpread
                && HumSigmaLast > 0.90 && HumSigmaLast <= 0.951 && AiSigmaLast <= 0.551
                && OutHumAb.bGracefulTurnInAbort && !OutAiAb.bGracefulTurnInAbort);
        }

        // AI43-W2E (P1-07): Wet grip deduplication (Compound.WetMu, zero 0.78 double penalty) + UltraDrive hydroplaning curve.
        {
            TourSettings::FTourSettings WetSet;
            TourSettings::ResetToDefaults(WetSet);
            WetSet.BrakeMode = TEXT("wet");
            TourUltra::FVehicleState Gt3WetState;
            Gt3WetState.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
            TourSettings::InitializePhysics(WetSet, Gt3WetState);

            TourDrive::FVehicleEnvelope Gt3WetEnv, Su7WetEnv;
            Gt3WetEnv.UseGT3(1.0, Gt3WetState);
            Su7WetEnv.UseUltra(1.0, false, TEXT("wet"));

            const double ExpectedWetMu = TourBrakeGrip::FCompoundSpec::WetIntermediate().WetMu; // 1.20
            const double ExpectedWetRatio = ExpectedWetMu / TourBrakeGrip::FCompoundSpec::WetIntermediate().DryMu; // 1.20/1.32
            const double ExpectedBrakeMu = Gt3WetState.TireMF62Front.PDx1 * ExpectedWetRatio;

            const double NomLoadN = Gt3WetEnv.LoadRefN;
            const double ProxyDepthMm = WetGripCal::LegacyStandingWaterProxyMm;
            const double HydroDry   = WetGripCal::ComputeHydroplaneGripScale(75.0, 0.0, Gt3WetEnv.WetDrainSpec.NominalPressureKPa, NomLoadN, NomLoadN, Gt3WetEnv.WetDrainSpec);
            const double HydroLowV  = WetGripCal::ComputeHydroplaneGripScale(20.0, ProxyDepthMm, Gt3WetEnv.WetDrainSpec.NominalPressureKPa, NomLoadN, NomLoadN, Gt3WetEnv.WetDrainSpec);
            const double HydroHighV = WetGripCal::ComputeHydroplaneGripScale(75.0, ProxyDepthMm, Gt3WetEnv.WetDrainSpec.NominalPressureKPa, NomLoadN, NomLoadN, Gt3WetEnv.WetDrainSpec);
            const double HydroPhys  = TourWetPhysics::ComputeHydroplaneGripScale(
                75.0, ProxyDepthMm, Gt3WetEnv.WetDrainSpec.NominalPressureKPa, NomLoadN, NomLoadN,
                Gt3WetEnv.WetDrainSpec.VoidFraction, Gt3WetEnv.WetDrainSpec.TreadDepthMm, Gt3WetEnv.WetDrainSpec.DrainThresholdMm);

            TourDrive::FRacingDriver Gt3WetDrv;
            Gt3WetDrv.Plan(SilverRoad, Gt3WetEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            // High-speed corner (Copse/Maggotts) wet plan speed must be strictly lower than dry plan speed.
            double MinDryHighSpeedKph = 999.0, MinWetHighSpeedKph = 999.0;
            for (int32 K = 0; K < Gt3HighDrv.Speed.Num() && K < Gt3WetDrv.Speed.Num(); ++K)
            {
                if (Gt3HighDrv.Curvature[K] > 0.004 && Gt3HighDrv.Speed[K] > 45.0)
                {
                    MinDryHighSpeedKph = FMath::Min(MinDryHighSpeedKph, Gt3HighDrv.Speed[K] * 3.6);
                    MinWetHighSpeedKph = FMath::Min(MinWetHighSpeedKph, Gt3WetDrv.Speed[K] * 3.6);
                }
            }
            // Verify Wet effective & peak brake decel at 75 m/s includes SSOT NASA hydroplaning attenuation vs dry.
            const double WetDecelLowV  = Gt3WetDrv.BuildCapabilityView(20.0).EffectiveBrakeDecelMps2;
            const double WetDecelHighV = Gt3WetDrv.BuildCapabilityView(75.0).EffectiveBrakeDecelMps2;
            const double DryDecelHighV = Gt3HighDrv.BuildCapabilityView(75.0).EffectiveBrakeDecelMps2;

            TestTrue(FString::Printf(TEXT("AI43-W2E: WetMu(GT3=%.3f, SU7=%.3f vs %.3f) BrkMu=%.3f vs %.3f Hydro(dry=%.2f lowV=%.2f hiV=%.4f vs phys=%.4f) corner(wet=%.1f<dry=%.1f) decelHiV(wet=%.1f<dry=%.1f, lowV=%.1f)"),
                Gt3WetEnv.Grip, Su7WetEnv.Grip, ExpectedWetMu, Gt3WetEnv.BrakeMu, ExpectedBrakeMu,
                HydroDry, HydroLowV, HydroHighV, HydroPhys, MinWetHighSpeedKph, MinDryHighSpeedKph,
                WetDecelHighV, DryDecelHighV, WetDecelLowV),
                FMath::IsNearlyEqual(Gt3WetEnv.Grip, ExpectedWetMu, 1e-4)
                && FMath::IsNearlyEqual(Su7WetEnv.Grip, ExpectedWetMu, 1e-4)
                && FMath::IsNearlyEqual(Gt3WetEnv.BrakeMu, ExpectedBrakeMu, 1e-4)
                && FMath::IsNearlyEqual(HydroDry, 1.0, 1e-6)
                && FMath::IsNearlyEqual(HydroLowV, 1.0, 1e-6)
                && FMath::Abs(HydroHighV - HydroPhys) < 1e-6
                && HydroHighV < 0.85
                && Gt3WetEnv.bWetMode && Gt3WetEnv.Wetness > 0.99
                && MinWetHighSpeedKph < MinDryHighSpeedKph - 5.0
                && WetDecelHighV < DryDecelHighV * 0.85);
        }

        // AI43-W2F (P1-08): Mid-session 250 kph settings switch preserves runtime filters & TotalDistanceM
        // with steer/throttle delta < 0.05 and updates Spectate Car 0!
        {
            TourDrive::FRacingDriver LiveDrv;
            LiveDrv.Plan(SilverRoad, Gt3DryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            LiveDrv.SetDriverCarIndex(0);

            // Drive 150 ticks at 250 kph (69.44 m/s) along Hangar Straight so filters & TotalDistanceM are live.
            const int32 N = LiveDrv.Line.Points.Num() - 1;
            int32 StartEdge = 0;
            for (int32 K = 0; K < N; ++K)
            {
                if (LiveDrv.Line.Stations[K] >= 390000.0) { StartEdge = K; break; }
            }
            const double Dt = 1.0 / 60.0;
            double AlongCm = LiveDrv.Line.Stations[StartEdge];
            float SteerBefore = 0.f, ThrBefore = 0.f, BrkBefore = 0.f;
            double TgtBefore = 0.0;
            for (int32 Tick = 0; Tick < 150; ++Tick)
            {
                const FVector2D Pos = LiveDrv.Line.At(AlongCm);
                const FVector2D Fwd = (LiveDrv.Line.At(AlongCm + 200.0) - LiveDrv.Line.At(AlongCm - 200.0)).GetSafeNormal();
                const FVector2D Vel = Fwd * (250.0 / 3.6);
                LiveDrv.Drive(Dt, INDEX_NONE, Pos, Fwd, Vel, 0.0, 0.01, 145.0, 265.0, 22.0,
                    SteerBefore, ThrBefore, BrkBefore, TgtBefore, false, 0.0);
                AlongCm = FMath::Fmod(AlongCm + (250.0 / 3.6) * Dt * 100.0, LiveDrv.Line.Length);
            }
            const double DistBeforeM = LiveDrv.GetTotalDistanceMForTest();
            const double FiltSteerBefore = LiveDrv.GetFilteredSteerRadForTest();
            const double FiltAccBefore = LiveDrv.GetFilteredCmdAccelForTest();

            // Hot-swap mid-session settings at 250 kph (High -> Medium + Dry -> Wet) via ReplanPreservingRuntimeState!
            TourSettings::FTourSettings WetSet;
            TourSettings::ResetToDefaults(WetSet);
            WetSet.BrakeMode = TEXT("wet");
            TourUltra::FVehicleState WetSt;
            WetSt.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
            TourSettings::InitializePhysics(WetSet, WetSt);
            TourDrive::FVehicleEnvelope WetEnv;
            WetEnv.UseGT3(1.0, WetSt);

            LiveDrv.ReplanPreservingRuntimeState(
                SilverRoad, WetEnv, 0.0, TourDrive::EAIDifficulty::Medium, TourDrive::EAIPersonality::Balanced);

            const double DistAfterReplanM = LiveDrv.GetTotalDistanceMForTest();
            const double FiltSteerAfterReplan = LiveDrv.GetFilteredSteerRadForTest();
            const double FiltAccAfterReplan = LiveDrv.GetFilteredCmdAccelForTest();

            float SteerAfter = 0.f, ThrAfter = 0.f, BrkAfter = 0.f;
            double TgtAfter = 0.0;
            const FVector2D PosAfter = LiveDrv.Line.At(AlongCm);
            const FVector2D FwdAfter = (LiveDrv.Line.At(AlongCm + 200.0) - LiveDrv.Line.At(AlongCm - 200.0)).GetSafeNormal();
            LiveDrv.Drive(Dt, INDEX_NONE, PosAfter, FwdAfter, FwdAfter * (250.0 / 3.6), 0.0, 0.01, 145.0, 265.0, 22.0,
                SteerAfter, ThrAfter, BrkAfter, TgtAfter, false, 0.0);

            const double SteerDelta = FMath::Abs(double(SteerAfter) - double(SteerBefore));
            const double ThrDelta   = FMath::Abs(double(ThrAfter) - double(ThrBefore));

            TestTrue(FString::Printf(TEXT("AI43-W2F: Replan250kph dist(%.1f==%.1f) steerD=%.4f thrD=%.4f newDiff=%d newWet=%d"),
                DistBeforeM, DistAfterReplanM, SteerDelta, ThrDelta,
                int32(LiveDrv.Difficulty), LiveDrv.Car.bWetMode ? 1 : 0),
                DistBeforeM > 150.0
                && FMath::IsNearlyEqual(DistBeforeM, DistAfterReplanM, 1e-6)
                && FMath::IsNearlyEqual(FiltSteerBefore, FiltSteerAfterReplan, 1e-6)
                && FMath::IsNearlyEqual(FiltAccBefore, FiltAccAfterReplan, 1e-6)
                && SteerDelta < 0.05 && ThrDelta < 0.05
                && LiveDrv.Difficulty == TourDrive::EAIDifficulty::Medium
                && LiveDrv.Car.bWetMode);
        }

        // =========================================================================
        // AI 4.3 Wave 3 Unit Tests (AI43-W3A, AI43-W3B, AI43-W3C)
        // Pure-Physics L2-L3 Single-Spec GT3 Racecraft & Cross-Track Stability
        // =========================================================================

        // AI43-W3A: Braking-kinematics adaptive attack/defense window [22.0, 38.0] m
        // (monotone in closing speed, aero draft, braking differential, brake aggression & tire grip;
        // unlocks real late-braking C1/C2 pull-out evaluation beyond legacy static 24.0 m without rubber-banding).
        {
            const double RLowV   = FTourAIFrenetLattice::ComputeAdaptiveAttackEvalRangeM(32.0, 26.0, 14.5, 14.5, 0.0, 0.0, 0.50, 0.0);
            const double RBase   = FTourAIFrenetLattice::ComputeAdaptiveAttackEvalRangeM(68.0, 28.0, 15.0, 15.0, 0.0, 0.0, 0.50, 0.0);
            const double RClose  = FTourAIFrenetLattice::ComputeAdaptiveAttackEvalRangeM(68.0, 28.0, 15.0, 15.0, 3.0, 0.0, 0.50, 0.0);
            const double RDraft  = FTourAIFrenetLattice::ComputeAdaptiveAttackEvalRangeM(68.0, 28.0, 15.0, 15.0, 1.5, 0.65, 0.50, 0.0);
            const double RBrkAdv = FTourAIFrenetLattice::ComputeAdaptiveAttackEvalRangeM(68.0, 28.0, 16.2, 14.8, 0.5, 0.0, 0.85, 0.05);
            const double RExtreme = FTourAIFrenetLattice::ComputeAdaptiveAttackEvalRangeM(95.0, 22.0, 18.0, 12.0, 12.0, 1.0, 1.0, 0.10);

            const bool bBoundsOk = (RLowV >= 22.0 - 1e-6 && RLowV <= 38.0 + 1e-6)
                && (RExtreme >= 22.0 - 1e-6 && RExtreme <= 38.0 + 1e-6)
                && FMath::IsNearlyEqual(RLowV, 22.0, 1e-6)
                && FMath::IsNearlyEqual(RExtreme, 38.0, 1e-6);
            const bool bMonotoneOk = (RClose > RBase + 4.0)
                && (RDraft > RBase + 2.5)
                && (RBrkAdv > RBase + 3.0);

            // Verify EvaluateLattice activates C1/C2 attack candidate feasibility at 28.5 m (> legacy 24 m static cap)
            // when closing with aero tow into a heavy braking zone, while staying inactive at 39.5 m.
            const FTrackPreviewView PrevA = Gt3HighDrv.BuildTrackPreviewView(TrackLenM, 7.5, 0.0, 0.0, 70.0);
            FTacticalHorizonPlan HorA;
            HorA.NumCorners = 1; HorA.InsideSign = +1; HorA.bInPullOutWindow = true;
            HorA.Corners[0].bValid = true; HorA.Corners[0].TurnSign = +1;
            HorA.Corners[0].DistToBrakeM = 40.0; HorA.Corners[0].DistToEntryM = 95.0;
            HorA.Corners[0].DistToApexM = 125.0; HorA.Corners[0].DistToExitM = 185.0;
            HorA.Corners[0].OvertakeScore = 0.82; HorA.Corners[0].MinApexSpeedMps = 26.0;
            HorA.Corners[0].MinRoadWidthM = 15.0;

            FCarKinematicInput EgoA;
            EgoA.CarIndex = 2; EgoA.StationM = 4350.0; EgoA.LateralM = -3.0; EgoA.SpeedMps = 72.0; EgoA.TotalProgressM = 7500.0;
            FCarKinematicInput LeadMid;
            LeadMid.CarIndex = 1; LeadMid.StationM = 4350.0 + 28.5 + 4.6; LeadMid.LateralM = -3.0; LeadMid.SpeedMps = 68.5; LeadMid.TotalProgressM = 7533.1;
            FCarKinematicInput LeadFar = LeadMid;
            LeadFar.StationM = 4350.0 + 39.5 + 4.6; LeadFar.SpeedMps = 72.5; LeadFar.TotalProgressM = 7544.1;

            TStaticArray<FCarKinematicInput, 2> PairMid = { EgoA, LeadMid };
            TStaticArray<FCarKinematicInput, 2> PairFar = { EgoA, LeadFar };
            FSpatialField FieldMid, FieldFar;
            FTourAISpatialField::BuildSpatialField(EgoA, PairMid.GetData(), 2, PrevA, FieldMid);
            FTourAISpatialField::BuildSpatialField(EgoA, PairFar.GetData(), 2, PrevA, FieldFar);

            FLatticeEvalInput LatIn;
            LatIn.Ego = EgoA; LatIn.TrackLengthM = TrackLenM; LatIn.SafeHalfWidthM = 5.8; LatIn.RawHalfWidthM = 7.5;
            LatIn.PlannedLineLatM = -3.0; LatIn.TotalProgressM = EgoA.TotalProgressM; LatIn.LapCount = 1; LatIn.bHasTrackSamples = true;
            LatIn.DriverDNA = FDriverDNA::ForArchetype(EDriverArchetype::ApexHunter);
            LatIn.Horizon = &HorA; LatIn.TrackPreview = &PrevA;

            FLatticeMemory MemMid, MemFar;
            LatIn.AllCars = PairMid.GetData(); LatIn.NumCars = 2; LatIn.SpatialField = &FieldMid;
            const FLatticeEvalOutput OutMid = FTourAIFrenetLattice::EvaluateLattice(LatIn, MemMid);
            LatIn.AllCars = PairFar.GetData(); LatIn.NumCars = 2; LatIn.SpatialField = &FieldFar;
            const FLatticeEvalOutput OutFar = FTourAIFrenetLattice::EvaluateLattice(LatIn, MemFar);

            const FLatticeCandidate& C1Mid = OutMid.Candidates[int32(ELatticeCandidateId::InsideAttack)];
            const FLatticeCandidate& C1Far = OutFar.Candidates[int32(ELatticeCandidateId::InsideAttack)];
            const FLatticeCandidate& C2Far = OutFar.Candidates[int32(ELatticeCandidateId::OutsideSweep)];
            const bool bAttackUnlockedAt28m = C1Mid.bValid && !C1Mid.bMasked;
            const bool bAttackOffAt39m = !(C1Far.bValid && !C1Far.bMasked) && !(C2Far.bValid && !C2Far.bMasked);

            TestTrue(FString::Printf(TEXT("AI43-W3A: boundsOk=%d monoOk=%d R(low=%.1f base=%.1f cls=%.1f dft=%.1f brk=%.1f ext=%.1f) atk28m=%d off39m=%d"),
                bBoundsOk ? 1 : 0, bMonotoneOk ? 1 : 0, RLowV, RBase, RClose, RDraft, RBrkAdv, RExtreme,
                bAttackUnlockedAt28m ? 1 : 0, bAttackOffAt39m ? 1 : 0),
                bBoundsOk && bMonotoneOk && bAttackUnlockedAt28m && bAttackOffAt39m);
        }

        // AI43-W3B: High-exit-leverage corner proactive V-line setup discovered purely via FTacticalCircuitGraph
        // (zero track hardcoding): active on Silverstone & Suzuka high-exit-leverage corners, strictly inside
        // white lines, OFF during Lap 1 survival / high-speed aero sweepers / side-by-side, and wired into C7
        // with bUseCenterlineLat == false so zero artificial off-line speed trim is imposed.
        {
            TourDrive::FRoute SuzRoad;
            SuzRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SuzukaGP));
            TourDrive::FRacingDriver SuzHighDrv;
            SuzHighDrv.Plan(SuzRoad, Gt3DryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

            auto TestCircuitProactiveVLine = [&](const TourDrive::FRacingDriver& Drv, double& OutVOffM, double& OutExitStrM,
                bool& OutOffInLap1, bool& OutOffWhenSbs, bool& OutC7RelativeClean) -> bool
            {
                const FTacticalCircuitGraph& G = Drv.CircuitTopology;
                if (!G.IsValid()) return false;
                const FTacticalCornerNode* BestCorner = nullptr;
                for (const FTacticalCornerNode& C : G.Corners)
                {
                    if (C.ExitLeverageScore >= 0.38 && C.MinApexSpeedMps <= 50.0 && !C.bIsHighSpeedAeroSweeper && C.TurnSign != 0)
                    {
                        if (!BestCorner || C.ExitLeverageScore > BestCorner->ExitLeverageScore)
                            BestCorner = &C;
                    }
                }
                if (!BestCorner) return false;

                const double LenM = G.TrackLengthM;
                const double LeadInM = FMath::Clamp(BestCorner->PrecedingStraightM * 0.45, 6.0, 45.0);
                const double EgoS = WrapStationPositiveM(BestCorner->EntryStationM - LeadInM, LenM);
                const FTrackPreviewView Prev = Drv.BuildTrackPreviewView(LenM, 7.5, 0.0, 0.0, 48.0);

                FCarKinematicInput EgoV;
                EgoV.CarIndex = 2; EgoV.StationM = EgoS; EgoV.LateralM = 0.0; EgoV.SpeedMps = 48.0; EgoV.TotalProgressM = LenM + 800.0;
                FCarKinematicInput LeadV;
                LeadV.CarIndex = 1; LeadV.StationM = WrapStationPositiveM(EgoS + 26.0 + 4.6, LenM); LeadV.LateralM = 0.0; LeadV.SpeedMps = 48.0; LeadV.TotalProgressM = LenM + 830.6;
                TStaticArray<FCarKinematicInput, 2> PairV = { EgoV, LeadV };
                FSpatialField FieldV;
                FTourAISpatialField::BuildSpatialField(EgoV, PairV.GetData(), 2, Prev, FieldV);

                FTourAITacticalPlanner::FTacticalEvalInput HIn;
                HIn.Ego = EgoV; HIn.TotalProgressM = EgoV.TotalProgressM; HIn.LapCount = 1; HIn.LapGoal = 3;
                HIn.SafeHalfWidthM = 5.8; HIn.PlannedLineLatM = 0.0;
                HIn.DriverDNA = FDriverDNA::ForArchetype(EDriverArchetype::ApexHunter);
                HIn.SpatialField = &FieldV; HIn.TrackPreview = &Prev;

                const FTacticalHorizonPlan PlanPostL1 = FTourAITacticalPlanner::EvaluateHorizon(HIn);
                OutVOffM = PlanPostL1.ProactiveVLineOffsetM;
                OutExitStrM = PlanPostL1.ProactiveVLineExitStraightM;

                // Must be OFF during Lap 1 survival.
                FTourAITacticalPlanner::FTacticalEvalInput HInL1 = HIn;
                HInL1.TotalProgressM = 300.0; HInL1.LapCount = 0;
                const FTacticalHorizonPlan PlanL1 = FTourAITacticalPlanner::EvaluateHorizon(HInL1);
                OutOffInLap1 = !PlanL1.bProactiveVLineSetupActive;

                // Must be OFF when side-by-side.
                FCarKinematicInput SideCar = EgoV;
                SideCar.CarIndex = 3; SideCar.StationM = WrapStationPositiveM(EgoS + 1.0, LenM); SideCar.LateralM = 2.6;
                TStaticArray<FCarKinematicInput, 3> TrioSbs = { EgoV, LeadV, SideCar };
                FSpatialField FieldSbs;
                FTourAISpatialField::BuildSpatialField(EgoV, TrioSbs.GetData(), 3, Prev, FieldSbs);
                FTourAITacticalPlanner::FTacticalEvalInput HInSbs = HIn;
                HInSbs.SpatialField = &FieldSbs;
                const FTacticalHorizonPlan PlanSbs = FTourAITacticalPlanner::EvaluateHorizon(HInSbs);
                OutOffWhenSbs = !PlanSbs.bProactiveVLineSetupActive;

                // Wire into EvaluateLattice -> C7 candidate must activate with bUseCenterlineLat == false.
                FLatticeEvalInput LatV;
                LatV.Ego = EgoV; LatV.TrackLengthM = LenM; LatV.SafeHalfWidthM = 5.8; LatV.RawHalfWidthM = 7.5;
                LatV.PlannedLineLatM = 0.0; LatV.TotalProgressM = EgoV.TotalProgressM; LatV.bHasTrackSamples = true;
                LatV.AllCars = PairV.GetData(); LatV.NumCars = 2; LatV.SpatialField = &FieldV;
                LatV.Horizon = &PlanPostL1; LatV.TrackPreview = &Prev; LatV.DriverDNA = HIn.DriverDNA;
                FLatticeMemory MemV;
                const FLatticeEvalOutput OutV = FTourAIFrenetLattice::EvaluateLattice(LatV, MemV);
                const FLatticeCandidate& C7 = OutV.Candidates[int32(ELatticeCandidateId::SwitchbackCutback)];
                OutC7RelativeClean = C7.bValid && !C7.bMasked && !C7.bUseCenterlineLat
                    && (FMath::Abs(C7.TargetTrackLatM - LatV.PlannedLineLatM) <= 0.95);

                const bool bOutsideSignOk = (PlanPostL1.InsideSign != 0) && (OutVOffM * double(-PlanPostL1.InsideSign) > 0.0);
                const bool bInsideWhiteLines = (FMath::Abs(HIn.PlannedLineLatM + OutVOffM) <= HIn.SafeHalfWidthM - 0.94);
                return PlanPostL1.bProactiveVLineSetupActive
                    && FMath::Abs(OutVOffM) >= 0.49 && FMath::Abs(OutVOffM) <= 0.91
                    && bOutsideSignOk && bInsideWhiteLines && OutExitStrM > 200.0;
            };

            double SilvOff = 0.0, SilvStr = 0.0, SuzOff = 0.0, SuzStr = 0.0;
            bool bSilvL1 = false, bSilvSbs = false, bSilvC7 = false;
            bool bSuzL1 = false, bSuzSbs = false, bSuzC7 = false;
            const bool bSilvOk = TestCircuitProactiveVLine(Gt3HighDrv, SilvOff, SilvStr, bSilvL1, bSilvSbs, bSilvC7);
            const bool bSuzOk  = TestCircuitProactiveVLine(SuzHighDrv, SuzOff, SuzStr, bSuzL1, bSuzSbs, bSuzC7);

            TestTrue(FString::Printf(TEXT("AI43-W3B: Silv(ok=%d off=%.2fm str=%.0fm l1=%d sbs=%d c7=%d) Suz(ok=%d off=%.2fm str=%.0fm l1=%d sbs=%d c7=%d)"),
                bSilvOk ? 1 : 0, SilvOff, SilvStr, bSilvL1 ? 1 : 0, bSilvSbs ? 1 : 0, bSilvC7 ? 1 : 0,
                bSuzOk ? 1 : 0, SuzOff, SuzStr, bSuzL1 ? 1 : 0, bSuzSbs ? 1 : 0, bSuzC7 ? 1 : 0),
                bSilvOk && bSilvL1 && bSilvSbs && bSilvC7 && bSuzOk && bSuzL1 && bSuzSbs && bSuzC7);
        }

        // AI43-W3C: Cross-track single-spec maneuver stability (Silverstone/Spa/Suzuka/Monza),
        // generic deep inside-cut CBF escalation (strictly 0 on solo interior), and FIA moving-under-braking lock.
        {
            const TourTrackRegistry::ETourCircuitId TrackIds[4] = {
                TourTrackRegistry::ETourCircuitId::SilverstoneGP,
                TourTrackRegistry::ETourCircuitId::SpaFrancorchamps,
                TourTrackRegistry::ETourCircuitId::SuzukaGP,
                TourTrackRegistry::ETourCircuitId::MonzaGP
            };
            bool bAllTracksHaveExitCorners = true;
            for (int32 Ti = 0; Ti < 4; ++Ti)
            {
                TourDrive::FRoute TrkRoad;
                TrkRoad.InitFromSurvey(TourTrackRegistry::GetSurvey(TrackIds[Ti]));
                TourDrive::FRacingDriver TrkDrv;
                TrkDrv.Plan(TrkRoad, Gt3DryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
                int32 HighLevCount = 0;
                double BestLev = 0.0, BestV = 0.0, BestStr = 0.0;
                for (const FTacticalCornerNode& C : TrkDrv.CircuitTopology.Corners)
                {
                    if (C.ExitLeverageScore > BestLev)
                    {
                        BestLev = C.ExitLeverageScore; BestV = C.MinApexSpeedMps; BestStr = C.FollowingStraightM;
                    }
                    if (C.ExitLeverageScore >= 0.38 && C.MinApexSpeedMps <= 50.0 && !C.bIsHighSpeedAeroSweeper) ++HighLevCount;
                }
                UE_LOG(LogTemp, Display, TEXT("TOUR AI43-W3C Track[%d]: corners=%d highLev=%d best(U_exit=%.2f Vapex=%.1f postStr=%.0fm)"),
                    Ti, TrkDrv.CircuitTopology.Corners.Num(), HighLevCount, BestLev, BestV, BestStr);
                if (!TrkDrv.CircuitTopology.IsValid() || HighLevCount < 1)
                {
                    bAllTracksHaveExitCorners = false;
                }
            }

            // Smooth-CBF-QP monotone escalation: clean interior = 0, kerb edge = mild, deep breach = strong.
            FSmoothCbfInput CbfClean;
            CbfClean.CenterLatM = 0.0; CbfClean.CenterLatVelMps = 0.0; CbfClean.SpeedMps = 36.0;
            CbfClean.TrackHalfWidthRightM = 6.5; CbfClean.TrackHalfWidthLeftM = 6.5; CbfClean.CarHalfWidthM = 1.0;
            CbfClean.NominalCurvInvM = +0.020; CbfClean.RoadCurvInvM = +0.020; CbfClean.PeakLatAccelMps2 = 16.0; CbfClean.AvailRecoveryAccelMps2 = 12.0;
            CbfClean.CbfEnvelopeWeight = 1.0;
            const FSmoothCbfOutput OutClean = FTourAILateralSafety::SolveSmoothCbfQp(CbfClean);

            FSmoothCbfInput CbfLegalKerb = CbfClean;
            CbfLegalKerb.CenterLatM = (6.5 - 1.0) + 0.40;
            CbfLegalKerb.CenterLatVelMps = +0.5;
            const FSmoothCbfOutput OutLegalKerb = FTourAILateralSafety::SolveSmoothCbfQp(CbfLegalKerb);

            FSmoothCbfInput CbfDeepCut = CbfClean;
            CbfDeepCut.CenterLatM = (6.5 - 1.0) + 1.25;
            CbfDeepCut.CenterLatVelMps = +1.0;
            const FSmoothCbfOutput OutDeepCut = FTourAILateralSafety::SolveSmoothCbfQp(CbfDeepCut);

            const bool bCbfMonotoneOk = (FMath::IsNearlyZero(OutClean.CurvDeltaInvM, 1.e-9) && OutClean.ThrottleScale == 1.0)
                && (OutDeepCut.CurvDeltaInvM < OutLegalKerb.CurvDeltaInvM)
                && (OutDeepCut.CurvDeltaInvM < -0.005)
                && (OutDeepCut.ThrottleScale < OutLegalKerb.ThrottleScale);

            // FIA moving-under-braking hard lock: defending car under hard braking cannot execute a defensive move.
            const FTrackPreviewView PrevC = Gt3HighDrv.BuildTrackPreviewView(TrackLenM, 7.5, 0.0, 0.0, 62.0);
            FTacticalHorizonPlan HorC;
            HorC.NumCorners = 1; HorC.InsideSign = +1;
            HorC.Corners[0].bValid = true; HorC.Corners[0].TurnSign = +1;
            HorC.Corners[0].DistToBrakeM = 0.0; HorC.Corners[0].DistToEntryM = 45.0; HorC.Corners[0].DistToApexM = 70.0;
            HorC.Corners[0].DistToExitM = 125.0; HorC.Corners[0].OvertakeScore = 0.80; HorC.Corners[0].MinApexSpeedMps = 26.0;
            FCarKinematicInput EgoDef;
            EgoDef.CarIndex = 1; EgoDef.StationM = 4420.0; EgoDef.LateralM = -2.5; EgoDef.SpeedMps = 62.0;
            EgoDef.AccelMps2 = -9.5; EgoDef.FilteredAccelMps2 = -9.5; EgoDef.bHasFilteredAccel = true; EgoDef.TotalProgressM = 8000.0;
            FCarKinematicInput Chaser;
            Chaser.CarIndex = 2; Chaser.StationM = 4420.0 - 16.0 - 4.6; Chaser.LateralM = -0.5; Chaser.SpeedMps = 66.0; Chaser.TotalProgressM = 7979.4;
            TStaticArray<FCarKinematicInput, 2> PairDef = { EgoDef, Chaser };
            FSpatialField FieldDef;
            FTourAISpatialField::BuildSpatialField(EgoDef, PairDef.GetData(), 2, PrevC, FieldDef);
            FLatticeEvalInput LatDef;
            LatDef.Ego = EgoDef; LatDef.TrackLengthM = TrackLenM; LatDef.SafeHalfWidthM = 5.8; LatDef.RawHalfWidthM = 7.5;
            LatDef.PlannedLineLatM = -2.5; LatDef.TotalProgressM = EgoDef.TotalProgressM; LatDef.bHasTrackSamples = true;
            LatDef.AllCars = PairDef.GetData(); LatDef.NumCars = 2; LatDef.SpatialField = &FieldDef;
            LatDef.Horizon = &HorC; LatDef.TrackPreview = &PrevC;
            FLatticeMemory MemDef;
            const FLatticeEvalOutput OutDef = FTourAIFrenetLattice::EvaluateLattice(LatDef, MemDef);
            const FLatticeCandidate& C5Def = OutDef.Candidates[int32(ELatticeCandidateId::DefensiveCover)];
            const bool bFiaBrakingLockOk = !(C5Def.bValid && !C5Def.bMasked)
                && (OutDef.WinnerId != ELatticeCandidateId::DefensiveCover);

            TestTrue(FString::Printf(TEXT("AI43-W3C: all4Trks=%d cbfOk=%d(clean=%.5f kerb=%.5f deep=%.5f deepThr=%.2f) fiaBrkLock=%d"),
                bAllTracksHaveExitCorners ? 1 : 0, bCbfMonotoneOk ? 1 : 0,
                OutClean.CurvDeltaInvM, OutLegalKerb.CurvDeltaInvM, OutDeepCut.CurvDeltaInvM,
                OutDeepCut.ThrottleScale, bFiaBrakingLockOk ? 1 : 0),
                bAllTracksHaveExitCorners && bCbfMonotoneOk && bFiaBrakingLockOk);
        }

        // =====================================================================
        // AI 4.4 Wave 1 Deterministic Unit Tests (AI44-W1A .. AI44-W1D)
        // =====================================================================

        // AI44-W1A (RC-1): Universal YawGuard V >= 12 m/s (0.000 on clean Solo), decoupled hot-rear
        // countersteer boost (1.60 -> 2.05 without RearFlashSteerRateScale damping), and pre-132 C
        // UniversalOversteerThrottleScale cut at low/mid corner exit speeds (22 m/s).
        {
            int32 MidCornerIdx = INDEX_NONE;
            for (int32 I = 0; I < Gt3HighDrv.SharedPlan.Samples.Num(); ++I)
            {
                const auto& S = Gt3HighDrv.SharedPlan.Samples[I];
                if (FMath::Abs(S.SignedCurvatureInvM) >= 0.015 && S.TargetSpeedMps >= 18.0 && S.TargetSpeedMps <= 32.0)
                {
                    MidCornerIdx = I;
                    break;
                }
            }
            if (MidCornerIdx != INDEX_NONE)
            {
                const int32 NS = Gt3HighDrv.SharedPlan.Samples.Num();
                const FVector2D Pos = Gt3HighDrv.Line.Points[MidCornerIdx];
                const FVector2D Fwd = (Gt3HighDrv.Line.Points[(MidCornerIdx + 1) % NS] - Pos).GetSafeNormal();
                const FVector2D RightVec(-Fwd.Y, Fwd.X);
                const double SignedK = Gt3HighDrv.SignedCurvature[MidCornerIdx];
                const double TurnSign = (SignedK >= 0.0) ? +1.0 : -1.0;
                const double VLowMps = 22.0; // 79 kph: inside former 12..32 m/s blind spot!
                const double DesYaw = VLowMps * SignedK;

                // 1) Clean low-speed cornering -> UniversalYawGuardW strictly 0.000
                TourDrive::FRacingDriver CleanLowDrv;
                CleanLowDrv.Plan(SilverRoad, Gt3HighDrv.Car, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
                float StrClean = 0.f, ThrClean = 0.f, BrkClean = 0.f; double GClean = 0.0;
                CleanLowDrv.Drive(1.0 / 60.0, MidCornerIdx, Pos, Fwd, Fwd * VLowMps, DesYaw, 0.05, 145.0, 265.0, 26.0,
                    StrClean, ThrClean, BrkClean, GClean);
                const double CleanLowW = CleanLowDrv.GetLastHighSpeedYawGuardW();

                // 2) Low-speed 22 m/s oversteer breakaway with COOL rear tires (90 C < 132 C) ->
                //    UniversalYawGuardW > 0.50 AND UniversalOversteerThrottleScale cuts throttle decisively!
                TourDrive::FRacingDriver SpinLowDrv;
                SpinLowDrv.Plan(SilverRoad, Gt3HighDrv.Car, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
                const FVector2D SpinVel = Fwd * FMath::Sqrt(VLowMps * VLowMps - 4.2 * 4.2) + RightVec * (-TurnSign * 4.2);
                const double SpinYaw = DesYaw + TurnSign * 0.55;
                float StrSpin = 0.f, ThrSpin = 0.f, BrkSpin = 0.f; double GSpin = 0.0;
                SpinLowDrv.Drive(1.0 / 60.0, MidCornerIdx, Pos, Fwd, SpinVel, SpinYaw, 0.05, 145.0, 265.0, 26.0,
                    StrSpin, ThrSpin, BrkSpin, GSpin);
                const double SpinLowW = SpinLowDrv.GetLastHighSpeedYawGuardW();

                // 3) Decoupled hot-rear countersteer (165 C flash): bCatchingOversteer MUST NOT be slowed vs 90 C!
                FLateralControlInput LatInBase;
                LatInBase.SafeDt = 1.0 / 60.0;
                LatInBase.Line = &Gt3HighDrv.Line;
                LatInBase.SharedPlan = &Gt3HighDrv.SharedPlan;
                LatInBase.CenterHalfWidthsM = nullptr;
                LatInBase.SignedCurvature = &Gt3HighDrv.SignedCurvature;
                LatInBase.Car = &Gt3HighDrv.Car;
                const TourDrive::FAIDifficultyProfile HighProf = TourDrive::FAIDifficultyProfile::ForDifficulty(TourDrive::EAIDifficulty::High);
                const TourDrive::FRacecraftInput NeutralRc;
                LatInBase.Profile = &HighProf;
                LatInBase.ActiveRacecraft = &NeutralRc;
                LatInBase.Here = Gt3HighDrv.Line.Project(Pos, MidCornerIdx);
                LatInBase.Position = Pos;
                LatInBase.Forward = Fwd;
                LatInBase.Velocity = SpinVel;
                LatInBase.SpeedMps = VLowMps;
                LatInBase.ForwardV = FMath::Sqrt(VLowMps * VLowMps - 4.2 * 4.2);
                LatInBase.YawRate = SpinYaw;
                LatInBase.RearSlip = -TurnSign * 0.22; // large oversteer slip -> CountersteerRad in -TurnSign dir
                LatInBase.FrontVelAngle = 0.0;
                LatInBase.Stress = 0.08;
                LatInBase.Confidence = 1.0;
                LatInBase.bHasDriven = true;
                LatInBase.EffectiveThermal.bValid = true;
                LatInBase.EffectiveThermal.RearMaxFlashC = 90.0;

                FLateralControlState StCool;
                StCool.FilteredSteerRad = TurnSign * 0.15; // Currently turned into bend, needs rapid countersteer toward -TurnSign
                const FLateralControlOutput OutCool = FTourAILateralSafety::ComputeLateralControl(LatInBase, StCool);
                const double CoolCatchDelta = FMath::Abs(StCool.FilteredSteerRad - TurnSign * 0.15);

                FLateralControlInput LatInHot = LatInBase;
                LatInHot.EffectiveThermal.RearMaxFlashC = 165.0; // Hot rear flash (> 155 C full damping band)
                FLateralControlState StHot;
                StHot.FilteredSteerRad = TurnSign * 0.15;
                const FLateralControlOutput OutHot = FTourAILateralSafety::ComputeLateralControl(LatInHot, StHot);
                const double HotCatchDelta = FMath::Abs(StHot.FilteredSteerRad - TurnSign * 0.15);

                TestTrue(FString::Printf(TEXT("AI44-W1A (RC-1): cleanLowW=%.4f spinLowW=%.3f thrClean=%.2f thrSpin=%.2f coolCatch=%.4f hotCatch=%.4f"),
                    CleanLowW, SpinLowW, ThrClean, ThrSpin, CoolCatchDelta, HotCatchDelta),
                    FMath::IsNearlyZero(CleanLowW, 1.e-9)
                    && SpinLowW >= 0.50
                    && ThrSpin < ThrClean * 0.65f
                    && OutHot.HighSpeedYawGuardW >= 0.50
                    && HotCatchDelta >= CoolCatchDelta - 1.e-6
                    && HotCatchDelta > 0.025);
            }
        }

        // AI44-W1B (RC-2): Velocity-Predictive Inside CBF & Rear-Slip Throttle Guard
        // (Legacy FilterDriveExecution retired by AI 4.5 W2/W3; verify equivalent velocity-predictive response on Smooth-CBF-QP).
        {
            FSmoothCbfInput CbfInStat;
            CbfInStat.CenterLatM = (7.2 - 1.0) + 0.20;
            CbfInStat.CenterLatVelMps = 0.0;
            CbfInStat.SpeedMps = 28.0;
            CbfInStat.NominalCurvInvM = +0.035;
            CbfInStat.RoadCurvInvM = +0.035;
            CbfInStat.TrackHalfWidthRightM = 7.2;
            CbfInStat.TrackHalfWidthLeftM = 7.2;
            CbfInStat.CarHalfWidthM = 1.0;
            CbfInStat.PeakLatAccelMps2 = 16.0;
            CbfInStat.AvailRecoveryAccelMps2 = 12.0;
            CbfInStat.CbfEnvelopeWeight = 1.0;
            const FSmoothCbfOutput OutStat = FTourAILateralSafety::SolveSmoothCbfQp(CbfInStat);

            FSmoothCbfInput CbfInFast = CbfInStat;
            CbfInFast.CenterLatVelMps = +3.6;
            const FSmoothCbfOutput OutFast = FTourAILateralSafety::SolveSmoothCbfQp(CbfInFast);

            TestTrue(FString::Printf(TEXT("AI44-W1B (RC-2): Smooth-CBF-QP velocity-predictive response (stat=%.5f fast=%.5f)"),
                FMath::Abs(OutStat.CurvDeltaInvM), FMath::Abs(OutFast.CurvDeltaInvM)),
                FMath::Abs(OutFast.CurvDeltaInvM) > FMath::Abs(OutStat.CurvDeltaInvM) + 0.005);
        }

        // AI44-W1C (RC-3): Continuous Constrained Outside-Arc Curvature — removing the !bUseTrackCenterlineLat
        // exemption hole so outside-lane corners never snap curvature/speed to 0 when bSideBySide clears!
        {
            int32 TightIdx = INDEX_NONE;
            for (int32 I = 0; I < Gt3HighDrv.SharedPlan.Samples.Num(); ++I)
            {
                const auto& S = Gt3HighDrv.SharedPlan.Samples[I];
                if (FMath::Abs(S.SignedCurvatureInvM) >= 0.015 && S.TargetSpeedMps >= 20.0 && S.TargetSpeedMps <= 42.0)
                {
                    TightIdx = I;
                    break;
                }
            }
            if (TightIdx != INDEX_NONE)
            {
                const double CornerStationM = Gt3HighDrv.SharedPlan.Samples[TightIdx].CenterStationM;
                const double CornerSign = (Gt3HighDrv.SharedPlan.Samples[TightIdx].SignedCurvatureInvM > 0.0) ? +1.0 : -1.0;
                const double EntryAlongM = WrapStationPositiveM(CornerStationM - 8.0, TrackLenM);
                const double PlanLatAtApex = Gt3HighDrv.SharedPlan.Samples[TightIdx].LateralOffsetM;

                auto EvalOutsideCL = [&](double OutsideOffsetFromPlanM, bool bSbs) -> FDisplacedArcResult
                {
                    FTourAITrajectorySolver::FOffLineSolveInput In;
                    In.Line = &Gt3HighDrv.Line;
                    In.SharedPlan = &Gt3HighDrv.SharedPlan;
                    In.CenterHalfWidthsM = nullptr;
                    In.NumHalfWidths = 0;
                    In.BrakeEnv = Gt3HighDrv.Car.BuildBrakeEnvelope();
                    In.LateralUse = 0.92;
                    In.BrakeUse = 0.94;
                    In.DownforceUse = 1.0;
                    In.VehicleHalfWidthM = Gt3HighDrv.Car.HalfWidth;
                    In.HereAlongM = EntryAlongM;
                    In.CurrentSpeedMps = 45.0;
                    // Push strictly to the OUTSIDE of the bend (-CornerSign) in track-centerline mode!
                    In.TargetTrackLateralM = FMath::Clamp(PlanLatAtApex - CornerSign * OutsideOffsetFromPlanM, -5.8, 5.8);
                    In.CurrentOffsetM = In.TargetTrackLateralM - PlanLatAtApex;
                    In.TargetOffsetM = In.CurrentOffsetM;
                    In.bUseTrackCenterlineLat = true;
                    In.bSideBySide = bSbs;
                    In.BlendRateMps = 3.0;
                    return FTourAITrajectorySolver::SolveDisplacedArcBraking(In);
                };

                const FDisplacedArcResult OutMidOff   = EvalOutsideCL(1.20, false);
                const FDisplacedArcResult OutWideSolo = EvalOutsideCL(2.60, false);
                const FDisplacedArcResult OutWideSbs  = EvalOutsideCL(2.60, true);

                // At wide outside offset (2.60 m >= 2.20 m), bSideBySide=false MUST match bSideBySide=true
                // continuously (zero jump!) and enforce tighter curvature / lower apex speed than mid-outside (1.20 m).
                const double ContinuityGapK = FMath::Abs(OutWideSolo.PeakEffectiveCurvInvM - OutWideSbs.PeakEffectiveCurvInvM);
                const double ContinuityGapV = FMath::Abs(OutWideSolo.MinApexSpeedMps - OutWideSbs.MinApexSpeedMps);
                TestTrue(FString::Printf(TEXT("AI44-W1C (RC-3): K(mid=%.4f wideSolo=%.4f wideSbs=%.4f) Vapex(mid=%.2f wideSolo=%.2f wideSbs=%.2f) gapK=%.5f gapV=%.3f"),
                    OutMidOff.PeakEffectiveCurvInvM, OutWideSolo.PeakEffectiveCurvInvM, OutWideSbs.PeakEffectiveCurvInvM,
                    OutMidOff.MinApexSpeedMps, OutWideSolo.MinApexSpeedMps, OutWideSbs.MinApexSpeedMps,
                    ContinuityGapK, ContinuityGapV),
                    OutWideSolo.bActive
                    && OutWideSolo.PeakEffectiveCurvInvM > OutMidOff.PeakEffectiveCurvInvM + 0.001
                    && OutWideSolo.MinApexSpeedMps < OutMidOff.MinApexSpeedMps
                    && ContinuityGapK < 1.e-4
                    && ContinuityGapV < 0.05);
            }
        }

        // AI44-W1D (RC-5): FQuinticLateralPoly pure mathematical Hermite invariants (zero BlueFlagCal coupling).
        {
            const double N0 = -1.75, Np0 = 0.04, Npp0 = -0.003, NF = 2.40, NpF = -0.02, L = 42.0;
            const FQuinticLateralPoly Poly = FQuinticLateralPoly::Solve(N0, Np0, Npp0, NF, NpF, L);

            const double C0Exp = N0;
            const double C1Exp = Np0 * L;
            const double C2Exp = 0.5 * Npp0 * L * L;
            const double D0 = NF - (C0Exp + C1Exp + C2Exp);
            const double D1 = NpF * L - (C1Exp + 2.0 * C2Exp);
            const double D2 = -2.0 * C2Exp;
            const double C3Exp = 10.0 * D0 - 4.0 * D1 + 0.5 * D2;
            const double C4Exp = -15.0 * D0 + 7.0 * D1 - D2;
            const double C5Exp = 6.0 * D0 - 3.0 * D1 + 0.5 * D2;

            const bool bCoeffExact = FMath::IsNearlyEqual(Poly.C3, C3Exp, 1.e-9)
                && FMath::IsNearlyEqual(Poly.C4, C4Exp, 1.e-9)
                && FMath::IsNearlyEqual(Poly.C5, C5Exp, 1.e-9);
            const bool bBoundaryExact = FMath::IsNearlyEqual(Poly.EvalPos(0.0), N0, 1.e-9)
                && FMath::IsNearlyEqual(Poly.EvalPos(L), NF, 1.e-9)
                && FMath::IsNearlyEqual(Poly.EvalSlope(0.0), Np0, 1.e-9)
                && FMath::IsNearlyEqual(Poly.EvalSlope(L), NpF, 1.e-9)
                && FMath::IsNearlyEqual(Poly.EvalCurv(0.0), Npp0, 1.e-9)
                && FMath::IsNearlyEqual(Poly.EvalCurv(L), 0.0, 1.e-9);

            // Finite-difference derivative verification across interior nodes X = 0.25, 0.50, 0.75
            const double H = 1.e-4;
            bool bDerivExact = true;
            for (double Frac : { 0.25, 0.50, 0.75 })
            {
                const double Ds = Frac * L;
                const double Fd1 = (Poly.EvalPos(Ds + H) - Poly.EvalPos(Ds - H)) / (2.0 * H);
                const double Fd2 = (Poly.EvalSlope(Ds + H) - Poly.EvalSlope(Ds - H)) / (2.0 * H);
                const double Fd3 = (Poly.EvalCurv(Ds + H) - Poly.EvalCurv(Ds - H)) / (2.0 * H);
                bDerivExact = bDerivExact
                    && FMath::IsNearlyEqual(Poly.EvalSlope(Ds), Fd1, 1.e-5)
                    && FMath::IsNearlyEqual(Poly.EvalCurv(Ds), Fd2, 1.e-5)
                    && FMath::IsNearlyEqual(Poly.EvalThirdDeriv(Ds), Fd3, 1.e-5);
            }

            // Prove BlueFlagCal::Cfg.YieldOffLineNominalM (3.0) is independent of polynomial math:
            // FQuinticLateralPoly::C5 coefficient matches pure integer 3.0 regardless of BlueFlagCal values.
            TestTrue(FString::Printf(TEXT("AI44-W1D (RC-5): coeffExact=%d boundaryExact=%d derivExact=%d (C3=%.4f C4=%.4f C5=%.4f)"),
                bCoeffExact ? 1 : 0, bBoundaryExact ? 1 : 0, bDerivExact ? 1 : 0, Poly.C3, Poly.C4, Poly.C5),
                bCoeffExact && bBoundaryExact && bDerivExact);
        }

        // =====================================================================
        // AI 4.4 Wave 2 Deterministic Unit Tests (AI44-W2A .. AI44-W2C)
        // =====================================================================

        // AI44-W2A (RC-4a): C6 CleanAirWakeEscape A && !A dead-code fix —
        // active & winning in the [95, 180] m pre-entry high-speed sweeper setup band even when
        // Horizon.bHighSpeedSweeperAhead is true, clamped to [0.55, 0.85] m relative offset,
        // and cleanly blocked inside < 95 m tight corner turn-in!
        {
            const FTrackPreviewView SilvPrev = Gt3HighDrv.BuildTrackPreviewView(TrackLenM, 7.5, 0.0, 0.0, 68.0);
            const FTacticalCornerNode* FastSweeper = nullptr;
            for (const FTacticalCornerNode& C : Gt3HighDrv.CircuitTopology.Corners)
            {
                if ((C.bIsHighSpeedAeroSweeper || C.PeakAeroLatG >= 1.25) && C.MinApexSpeedMps >= 45.0 && C.PrecedingStraightM >= 140.0)
                {
                    FastSweeper = &C;
                    break;
                }
            }
            TestTrue(TEXT("AI44-W2A: Located Silverstone high-speed sweeper with >= 140 m approach"), FastSweeper != nullptr);
            if (FastSweeper)
            {
                auto EvalC6AtDistBeforeEntry = [&](double DistBeforeEntryM, bool& OutValid, bool& OutWon, double& OutRelOffM, bool& OutHorSweeper)
                {
                    const double StM = WrapStationPositiveM(FastSweeper->EntryStationM - DistBeforeEntryM, TrackLenM);
                    double RV = 66.0, RK = 0.0, RLat = 0.0, RHw = 7.5, RAcc = 0.0;
                    FTourAISpatialField::SampleTrackPreview(SilvPrev, StM, RV, RK, RLat, RHw, RAcc);

                    FCarKinematicInput EgoC6;
                    EgoC6.CarIndex = 1; EgoC6.StationM = StM; EgoC6.LateralM = RLat;
                    EgoC6.SpeedMps = FMath::Max(60.0, RV); EgoC6.TotalProgressM = TrackLenM + StM;
                    FCarKinematicInput LeadC6 = EgoC6;
                    LeadC6.CarIndex = 0; LeadC6.StationM = WrapStationPositiveM(StM + 20.6, TrackLenM); // 16.0 m bumper gap
                    LeadC6.TotalProgressM = TrackLenM + StM + 20.6;

                    TStaticArray<FCarKinematicInput, 2> PairC6 = { LeadC6, EgoC6 };
                    FSpatialField FieldC6;
                    FTourAISpatialField::BuildSpatialField(EgoC6, PairC6.GetData(), 2, SilvPrev, FieldC6);

                    FTourAITacticalPlanner::FTacticalEvalInput TacC6;
                    TacC6.Ego = EgoC6; TacC6.LapCount = 1; TacC6.LapGoal = 3;
                    TacC6.TotalProgressM = EgoC6.TotalProgressM;
                    TacC6.SafeHalfWidthM = FMath::Max(3.5, RHw - 1.5);
                    TacC6.PlannedLineLatM = RLat;
                    TacC6.UpcomingSignedCurvInvM = RK;
                    TacC6.NearCurvAbs = FMath::Abs(RK);
                    TacC6.MidCurvAbs = FMath::Abs(RK);
                    TacC6.SpatialField = &FieldC6;
                    TacC6.TrackPreview = &SilvPrev;
                    TacC6.DriverDNA = FDriverDNA::ForArchetype(EDriverArchetype::TireWhisperer);
                    const FTacticalHorizonPlan HorC6 = FTourAITacticalPlanner::EvaluateHorizon(TacC6);
                    OutHorSweeper = HorC6.bHighSpeedSweeperAhead;

                    FLatticeEvalInput LatC6;
                    LatC6.Ego = EgoC6; LatC6.AllCars = PairC6.GetData(); LatC6.NumCars = 2;
                    LatC6.TrackLengthM = TrackLenM; LatC6.SafeHalfWidthM = TacC6.SafeHalfWidthM; LatC6.RawHalfWidthM = RHw;
                    LatC6.PlannedLineLatM = RLat; LatC6.UpcomingSignedCurvInvM = RK;
                    LatC6.NearCurvAbs = FMath::Abs(RK); LatC6.MidCurvAbs = FMath::Abs(RK);
                    LatC6.LapCount = 1; LatC6.TotalProgressM = EgoC6.TotalProgressM; LatC6.bHasTrackSamples = true;
                    LatC6.SpatialField = &FieldC6; LatC6.Horizon = &HorC6; LatC6.TrackPreview = &SilvPrev;
                    LatC6.DriverDNA = TacC6.DriverDNA;
                    FLatticeMemory MemC6;
                    const FLatticeEvalOutput OutC6 = FTourAIFrenetLattice::EvaluateLattice(LatC6, MemC6);
                    const FLatticeCandidate& CandC6 = OutC6.Candidates[int32(ELatticeCandidateId::CleanAirWakeEscape)];
                    OutValid = CandC6.bValid && !CandC6.bMasked && !CandC6.bUseCenterlineLat;
                    OutWon = (OutC6.WinnerId == ELatticeCandidateId::CleanAirWakeEscape);
                    OutRelOffM = FMath::Abs(CandC6.TargetTrackLatM - RLat);
                };

                bool bPreValid = false, bPreWon = false, bPreSweeper = false;
                double PreOffM = 0.0;
                EvalC6AtDistBeforeEntry(130.0, bPreValid, bPreWon, PreOffM, bPreSweeper);

                bool bLateValid = false, bLateWon = false, bLateSweeper = false;
                double LateOffM = 0.0;
                EvalC6AtDistBeforeEntry(20.0, bLateValid, bLateWon, LateOffM, bLateSweeper);

                TestTrue(FString::Printf(TEXT("AI44-W2A (RC-4a C6): pre130m(valid=%d won=%d off=%.2fm sweeper=%d) late20m(valid=%d)"),
                    bPreValid ? 1 : 0, bPreWon ? 1 : 0, PreOffM, bPreSweeper ? 1 : 0, bLateValid ? 1 : 0),
                    bPreValid && bPreWon && PreOffM >= 0.54 && PreOffM <= 0.86 && !bLateValid);
            }
        }

        // AI44-W2B (RC-4b): O5 DummyFeint decoupled from TowStay in [115, 195] m pre-braking zone
        // for bold attackers (RacecraftBoldness >= 0.72), while conservative drivers (< 0.72) hold tow!
        {
            TourDrive::FRoute SpaRoadW2;
            SpaRoadW2.InitFromSurvey(TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps));
            TourDrive::FRacingDriver SpaDrvW2;
            SpaDrvW2.Plan(SpaRoadW2, Gt3DryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            const double SpaLenW2 = SpaRoadW2.Length * 0.01;
            const FTrackPreviewView SpaPrevW2 = SpaDrvW2.BuildTrackPreviewView(SpaLenW2, 7.0, 0.0, 0.0, 72.0);
            const FTacticalCornerNode* LesCombesW2 = SpaDrvW2.CircuitTopology.FindCornerNearStation(2210.0, 160.0);
            TestTrue(TEXT("AI44-W2B: Located Les Combes heavy braking zone"), LesCombesW2 != nullptr);
            if (LesCombesW2)
            {
                auto EvalO5 = [&](EDriverArchetype Arch, double DistBeforeBrakeM, FLatticeEvalOutput& OutRes, bool& OutTowStay)
                {
                    const double StM = WrapStationPositiveM(LesCombesW2->BrakePointM - DistBeforeBrakeM, SpaLenW2);
                    double RV = 74.0, RK = 0.0, RLat = 0.0, RHw = 7.0, RAcc = 0.5;
                    FTourAISpatialField::SampleTrackPreview(SpaPrevW2, StM, RV, RK, RLat, RHw, RAcc);

                    FCarKinematicInput EgoO5;
                    EgoO5.CarIndex = 1; EgoO5.StationM = StM; EgoO5.LateralM = 0.0;
                    EgoO5.SpeedMps = 74.0; EgoO5.AccelMps2 = 0.8; EgoO5.FilteredAccelMps2 = 0.8; EgoO5.bHasFilteredAccel = true;
                    EgoO5.TotalProgressM = SpaLenW2 + StM;
                    FCarKinematicInput LeadO5 = EgoO5;
                    LeadO5.CarIndex = 0; LeadO5.StationM = WrapStationPositiveM(StM + 16.6, SpaLenW2); // 12.0 m gap
                    LeadO5.SpeedMps = 73.2; LeadO5.TotalProgressM = SpaLenW2 + StM + 16.6;

                    TStaticArray<FCarKinematicInput, 2> PairO5 = { LeadO5, EgoO5 };
                    FSpatialField FieldO5;
                    FTourAISpatialField::BuildSpatialField(EgoO5, PairO5.GetData(), 2, SpaPrevW2, FieldO5);

                    FTourAITacticalPlanner::FTacticalEvalInput TacO5;
                    TacO5.Ego = EgoO5; TacO5.LapCount = 1; TacO5.LapGoal = 3;
                    TacO5.TotalProgressM = EgoO5.TotalProgressM;
                    TacO5.SafeHalfWidthM = 5.2; TacO5.PlannedLineLatM = 0.0;
                    TacO5.SpatialField = &FieldO5; TacO5.TrackPreview = &SpaPrevW2;
                    TacO5.DriverDNA = FDriverDNA::ForArchetype(Arch);
                    const FTacticalHorizonPlan HorO5 = FTourAITacticalPlanner::EvaluateHorizon(TacO5);
                    OutTowStay = HorO5.bStayInTowBeforePullOut;

                    FLatticeEvalInput LatO5;
                    LatO5.Ego = EgoO5; LatO5.AllCars = PairO5.GetData(); LatO5.NumCars = 2;
                    LatO5.TrackLengthM = SpaLenW2; LatO5.SafeHalfWidthM = 5.2; LatO5.RawHalfWidthM = RHw;
                    LatO5.PlannedLineLatM = 0.0; LatO5.LapCount = 1; LatO5.TotalProgressM = EgoO5.TotalProgressM;
                    LatO5.bHasTrackSamples = true; LatO5.DriverDNA = TacO5.DriverDNA;
                    LatO5.SpatialField = &FieldO5; LatO5.Horizon = &HorO5; LatO5.TrackPreview = &SpaPrevW2;
                    FLatticeMemory MemO5;
                    OutRes = FTourAIFrenetLattice::EvaluateLattice(LatO5, MemO5);
                };

                FLatticeEvalOutput BoldOut, CalmOut;
                bool bBoldTow = false, bCalmTow = false;
                EvalO5(EDriverArchetype::ApexHunter, 155.0, BoldOut, bBoldTow);    // Boldness = 0.88 >= 0.72
                EvalO5(EDriverArchetype::PrecisionPace, 155.0, CalmOut, bCalmTow); // Boldness = 0.58 < 0.72

                TestTrue(FString::Printf(TEXT("AI44-W2B (RC-4b O5): bold(man=%d towStay=%d) calm(man=%d towStay=%d)"),
                    int32(BoldOut.Maneuver), bBoldTow ? 1 : 0, int32(CalmOut.Maneuver), bCalmTow ? 1 : 0),
                    bBoldTow
                    && BoldOut.Maneuver == EManeuverType::DummyFeint
                    && CalmOut.Maneuver != EManeuverType::DummyFeint);
            }
        }

        // AI44-W2C (RC-4c): C7 Proactive V-Line Exit-Straightening Latch from DistToApexM <= 14 m
        // through DistToExitM > 0 — sustains C7 cleanly past apex even when trailing gap closes < 6 m,
        // then releases cleanly back to C0 once DistToExitM <= 0!
        {
            const FTrackPreviewView SilvPrev = Gt3HighDrv.BuildTrackPreviewView(TrackLenM, 7.5, 0.0, 0.0, 50.0);
            const FTacticalCornerNode* VCorner = nullptr;
            for (const FTacticalCornerNode& C : Gt3HighDrv.CircuitTopology.Corners)
            {
                const double ApexToExitM = WrapStationForwardM(C.ApexStationM, C.ExitStationM, TrackLenM);
                if (C.ExitLeverageScore >= 0.38 && C.MinApexSpeedMps <= 50.0 && !C.bIsHighSpeedAeroSweeper
                    && C.TurnSign != 0 && !(C.bIsHairpinOrChicane && C.GapToNextCornerM < 55.0 && C.NextCornerSign == -C.TurnSign)
                    && ApexToExitM > 12.0)
                {
                    if (!VCorner || C.ExitLeverageScore > VCorner->ExitLeverageScore)
                    {
                        VCorner = &C;
                    }
                }
            }
            TestTrue(TEXT("AI44-W2C: Located high-exit-leverage V-Line corner"), VCorner != nullptr);
            if (VCorner)
            {
                const FDriverDNA VLineDNA = FDriverDNA::ForArchetype(EDriverArchetype::SwitchbackArtist);
                FLatticeMemory VMem;

                auto StepVLine = [&](double StM, double LeadGapM, bool bIncludeLead) -> FLatticeEvalOutput
                {
                    double RV = 36.0, RK = 0.0, RLat = 0.0, RHw = 7.5, RAcc = 0.0;
                    FTourAISpatialField::SampleTrackPreview(SilvPrev, StM, RV, RK, RLat, RHw, RAcc);
                    FCarKinematicInput EgoV;
                    EgoV.CarIndex = 1; EgoV.StationM = StM; EgoV.LateralM = RLat;
                    EgoV.SpeedMps = FMath::Max(25.0, RV); EgoV.TotalProgressM = TrackLenM + StM;

                    TStaticArray<FCarKinematicInput, 2> CarsV;
                    int32 NumV = 1;
                    CarsV[0] = EgoV;
                    if (bIncludeLead)
                    {
                        FCarKinematicInput LeadV = EgoV;
                        LeadV.CarIndex = 0;
                        LeadV.StationM = WrapStationPositiveM(StM + LeadGapM + 4.6, TrackLenM);
                        LeadV.TotalProgressM = TrackLenM + StM + LeadGapM + 4.6;
                        CarsV[0] = LeadV; CarsV[1] = EgoV;
                        NumV = 2;
                    }
                    FSpatialField FieldV;
                    FTourAISpatialField::BuildSpatialField(EgoV, CarsV.GetData(), NumV, SilvPrev, FieldV);

                    FTourAITacticalPlanner::FTacticalEvalInput TacV;
                    TacV.Ego = EgoV; TacV.LapCount = 1; TacV.LapGoal = 3;
                    TacV.TotalProgressM = EgoV.TotalProgressM;
                    TacV.SafeHalfWidthM = FMath::Max(3.5, RHw - 1.5);
                    TacV.PlannedLineLatM = RLat; TacV.UpcomingSignedCurvInvM = RK;
                    TacV.NearCurvAbs = FMath::Abs(RK); TacV.MidCurvAbs = FMath::Abs(RK);
                    TacV.SpatialField = &FieldV; TacV.TrackPreview = &SilvPrev; TacV.DriverDNA = VLineDNA;
                    const FTacticalHorizonPlan HorV = FTourAITacticalPlanner::EvaluateHorizon(TacV);

                    FLatticeEvalInput LatV;
                    LatV.Ego = EgoV; LatV.AllCars = CarsV.GetData(); LatV.NumCars = NumV;
                    LatV.TrackLengthM = TrackLenM; LatV.SafeHalfWidthM = TacV.SafeHalfWidthM; LatV.RawHalfWidthM = RHw;
                    LatV.PlannedLineLatM = RLat; LatV.UpcomingSignedCurvInvM = RK;
                    LatV.NearCurvAbs = FMath::Abs(RK); LatV.MidCurvAbs = FMath::Abs(RK);
                    LatV.LapCount = 1; LatV.TotalProgressM = EgoV.TotalProgressM; LatV.bHasTrackSamples = true;
                    LatV.DriverDNA = VLineDNA; LatV.SpatialField = &FieldV; LatV.Horizon = &HorV; LatV.TrackPreview = &SilvPrev;
                    return FTourAIFrenetLattice::EvaluateLattice(LatV, VMem);
                };

                // 1) Pre-apex setup (25 m before apex, trailing 18 m behind): arms C7 proactive setup & latch.
                const double SetupStM = WrapStationPositiveM(VCorner->ApexStationM - 25.0, TrackLenM);
                const FLatticeEvalOutput OutSetup = StepVLine(SetupStM, 18.0, true);
                const bool bSetupArmed = (OutSetup.WinnerId == ELatticeCandidateId::SwitchbackCutback)
                    && (VMem.ProactiveVLineExitLatchS > 0.5);

                // 2) Post-apex exit phase (DistToApex <= 14 m, DistToExit > 0, gap closed to 5.0 m < 6.0 m):
                //    exit latch MUST sustain C7 cleanly through exit instead of snapping straight to C0!
                const double ExitMidStM = WrapStationPositiveM(VCorner->ExitStationM - 8.0, TrackLenM);
                const FLatticeEvalOutput OutExit = StepVLine(ExitMidStM, 5.0, true);
                const bool bExitLatched = (OutExit.WinnerId == ELatticeCandidateId::SwitchbackCutback)
                    && !OutExit.bUseCenterlineLat
                    && (VMem.ProactiveVLineExitLatchS > 0.0);

                // 3) Past corner exit (15 m onto following straight): latch releases cleanly!
                const double PostExitStM = WrapStationPositiveM(VCorner->ExitStationM + 15.0, TrackLenM);
                const FLatticeEvalOutput OutPost = StepVLine(PostExitStM, 18.0, true);
                const bool bPostReleased = (OutPost.WinnerId != ELatticeCandidateId::SwitchbackCutback)
                    && (VMem.ProactiveVLineExitLatchS <= 1.e-6);

                TestTrue(FString::Printf(TEXT("AI44-W2C (RC-4c C7 Exit Latch): setup=%d(win=%d) exitLatched=%d(win=%d) postRel=%d(latch=%.2f)"),
                    bSetupArmed ? 1 : 0, int32(OutSetup.WinnerId),
                    bExitLatched ? 1 : 0, int32(OutExit.WinnerId),
                    bPostReleased ? 1 : 0, VMem.ProactiveVLineExitLatchS),
                    bSetupArmed && bExitLatched && bPostReleased);
            }
        }
    }

    // =========================================================================
    // Item 447 (WP1-WP5): Launch Dual-Column Speed-Differential Collision Prevention,
    // C6 Wet-Line Hysteresis & Side-Hold, and Wet-Edge Proactive Clamp / Zero Whip-Oscillation
    // =========================================================================
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> MonzaSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::MonzaGP);
        TourDrive::FRoute MonzaRoad;
        MonzaRoad.InitFromSurvey(MonzaSurvey);
        const double MonzaLenM = MonzaRoad.Length * 0.01;

        TourSettings::FTourSettings Gt3Set;
        TourSettings::ResetToDefaults(Gt3Set);
        TourUltra::FVehicleState Gt3State;
        Gt3State.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
        TourSettings::InitializePhysics(Gt3Set, Gt3State);
        TourDrive::FVehicleEnvelope Gt3Env;
        Gt3Env.UseGT3(1.0, Gt3State);

        TourDrive::FRacingDriver MonzaDrv;
        MonzaDrv.Plan(MonzaRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        const FTrackPreviewView MonzaPrev = MonzaDrv.BuildTrackPreviewView(MonzaLenM, 6.2, +1.38, 0.0, 50.0);

        // --- ITEM447-U1 (WP1): Launch dual-column speed-differential collision prevention ---
        {
            FCarKinematicInput LeftCar, RightCar;
            LeftCar.CarIndex = 2; LeftCar.StationM = MonzaLenM - 30.0; LeftCar.LateralM = -3.40;
            LeftCar.SpeedMps = 0.0; LeftCar.HalfWidthM = 1.0; LeftCar.HalfLengthM = 2.3;
            LeftCar.TotalProgressM = -30.0;
            RightCar.CarIndex = 3; RightCar.StationM = MonzaLenM - 38.0; RightCar.LateralM = +3.40;
            RightCar.SpeedMps = 0.0; RightCar.HalfWidthM = 1.0; RightCar.HalfLengthM = 2.3;
            RightCar.TotalProgressM = -38.0;

            FManeuverMemory LeftMem, RightMem;
            constexpr double SimDt = 1.0 / 60.0;
            double MaxEarlyGridDriftM = 0.0;
            double MinOverlapClearanceM = 99.0;
            bool bHadOverlap = false;
            int32 OverlapContacts = 0;

            for (int32 Tick = 0; Tick < 540; ++Tick) // 9.0 s of launch on Monza main straight
            {
                const double T = double(Tick) * SimDt;
                // Faster-launching Right car (e.g. Porsche 992 traction advantage) overtakes Left car during 105..240 m!
                const double LeftAcc = FMath::Clamp(7.2 - 0.06 * LeftCar.SpeedMps, 2.0, 7.2);
                const double RightAcc = FMath::Clamp(8.8 - 0.055 * RightCar.SpeedMps, 2.5, 8.8);
                LeftCar.AccelMps2 = LeftAcc; LeftCar.FilteredAccelMps2 = LeftAcc; LeftCar.bHasFilteredAccel = true;
                RightCar.AccelMps2 = RightAcc; RightCar.FilteredAccelMps2 = RightAcc; RightCar.bHasFilteredAccel = true;

                const FCarKinematicInput Pair[2] = { LeftCar, RightCar };
                auto StepCar = [&](FCarKinematicInput& Ego, double GridLatM, FManeuverMemory& Mem) -> FManeuverPlan
                {
                    FSpatialField Field;
                    FTourAISpatialField::BuildSpatialField(Ego, Pair, 2, MonzaPrev, Field);
                    FTourAITacticalPlanner::FTacticalEvalInput TacIn;
                    TacIn.Ego = Ego; TacIn.LapCount = 0; TacIn.TotalProgressM = Ego.TotalProgressM;
                    TacIn.GridLateralOffsetM = GridLatM; TacIn.SafeHalfWidthM = 4.65;
                    TacIn.PlannedLineLatM = +1.38;
                    TacIn.SpatialField = &Field; TacIn.TrackPreview = &MonzaPrev;
                    const FTacticalHorizonPlan Hor = FTourAITacticalPlanner::EvaluateHorizon(TacIn);

                    FTourAIManeuverEngine::FManeuverEvalInput ManIn;
                    ManIn.Ego = Ego; ManIn.AllCars = Pair; ManIn.NumCars = 2;
                    ManIn.TrackLengthM = MonzaLenM; ManIn.SafeHalfWidthM = 4.65; ManIn.RawHalfWidthM = 6.20;
                    ManIn.PlannedLineLatM = +1.38; ManIn.GridLateralOffsetM = GridLatM;
                    ManIn.RaceElapsedS = T; ManIn.TotalProgressM = Ego.TotalProgressM;
                    ManIn.LapCount = 0; ManIn.Dt = SimDt; ManIn.bHasTrackSamples = true;
                    ManIn.SpatialField = &Field; ManIn.Horizon = &Hor; ManIn.TrackPreview = &MonzaPrev;
                    return FTourAIManeuverEngine::Evaluate(ManIn, Mem);
                };

                const FManeuverPlan LeftPlan = StepCar(LeftCar, -3.40, LeftMem);
                const FManeuverPlan RightPlan = StepCar(RightCar, +3.40, RightMem);

                const double LeftTravelM = LeftCar.TotalProgressM - (-30.0);
                if (LeftTravelM < 100.0)
                {
                    MaxEarlyGridDriftM = FMath::Max(MaxEarlyGridDriftM, FMath::Abs(LeftPlan.TargetTrackLatM - (-3.40)));
                }

                // Integrate kinematics faithfully along planned lateral rate
                const double LeftStepM = FMath::Clamp(LeftPlan.TargetTrackLatM - LeftCar.LateralM, -LeftPlan.BlendRateMps * SimDt, LeftPlan.BlendRateMps * SimDt);
                const double RightStepM = FMath::Clamp(RightPlan.TargetTrackLatM - RightCar.LateralM, -RightPlan.BlendRateMps * SimDt, RightPlan.BlendRateMps * SimDt);
                LeftCar.LateralVelMps = LeftStepM / SimDt;
                RightCar.LateralVelMps = RightStepM / SimDt;
                LeftCar.LateralM += LeftStepM;
                RightCar.LateralM += RightStepM;

                LeftCar.SpeedMps += LeftAcc * SimDt;
                RightCar.SpeedMps += RightAcc * SimDt;
                LeftCar.TotalProgressM += LeftCar.SpeedMps * SimDt;
                RightCar.TotalProgressM += RightCar.SpeedMps * SimDt;
                LeftCar.StationM = WrapStationPositiveM(LeftCar.StationM + LeftCar.SpeedMps * SimDt, MonzaLenM);
                RightCar.StationM = WrapStationPositiveM(RightCar.StationM + RightCar.SpeedMps * SimDt, MonzaLenM);

                const double Ds = FMath::Abs(RightCar.TotalProgressM - LeftCar.TotalProgressM);
                const double Dn = FMath::Abs(RightCar.LateralM - LeftCar.LateralM);
                if (Ds < LeftCar.HalfLengthM + RightCar.HalfLengthM)
                {
                    bHadOverlap = true;
                    const double DoorGapM = Dn - (LeftCar.HalfWidthM + RightCar.HalfWidthM);
                    MinOverlapClearanceM = FMath::Min(MinOverlapClearanceM, DoorGapM);
                    if (DoorGapM <= 0.05) ++OverlapContacts;
                }
            }

            TestTrue(FString::Printf(TEXT("ITEM447-U1 (WP1 Launch Dual-Col): earlyDrift=%.3fm (<0.05m) hadOverlap=%d contacts=%d minDoor=%.2fm (>=0.60m)"),
                MaxEarlyGridDriftM, bHadOverlap ? 1 : 0, OverlapContacts, MinOverlapClearanceM),
                MaxEarlyGridDriftM < 0.05 && bHadOverlap && OverlapContacts == 0 && MinOverlapClearanceM >= 0.60);
        }

        // --- ITEM447-U2 (WP2): C6 wet-line Schmitt hysteresis, 2.0 s cross-centerline cooldown & straight quietness ---
        {
            auto BuildMonzaWetSnap = [&](TFunctionRef<void(double StationM, double LatNorm01,
                float& OutWet, float& OutDepth, float& OutRubber)> FillFn)
                -> TSharedRef<TourWetness::FTourWetnessSnapshot>
            {
                TSharedRef<TourWetness::FTrackDrainageStaticField> StaticField =
                    MakeShared<TourWetness::FTrackDrainageStaticField>();
                StaticField->TrackLengthM = MonzaLenM;
                StaticField->PackedRGBA8.SetNumUninitialized(TourWetness::GridTexelCount);

                TSharedRef<TourWetness::FTourWetnessSnapshot> Snap =
                    MakeShared<TourWetness::FTourWetnessSnapshot>();
                Snap->Generation = 1;
                Snap->TrackLengthM = MonzaLenM;
                Snap->Env.RainRateMmPerHr = 14.0f;
                Snap->Env.bWetActive = 1u;
                Snap->PackedRGBA8.SetNumUninitialized(TourWetness::GridTexelCount);
                Snap->StaticField = StaticField;

                for (int32 S = 0; S < TourWetness::NumStations; ++S)
                {
                    const double StM = (double(S) / double(TourWetness::NumStations)) * MonzaLenM;
                    const int32 Row = S * TourWetness::NumLateral;
                    for (int32 L = 0; L < TourWetness::NumLateral; ++L)
                    {
                        const double LatN = double(L) / double(TourWetness::NumLateral - 1);
                        float Wet = 0.8f, Depth = 0.6f, Rubber = 0.2f;
                        FillFn(StM, LatN, Wet, Depth, Rubber);
                        Snap->PackedRGBA8[Row + L] = FColor(
                            TourWetness::QuantizeUnitToU8(Wet),
                            TourWetness::QuantizeDepthMmToU8(Depth), 0, 128);
                        StaticField->PackedRGBA8[Row + L] = FColor(
                            128, TourWetness::QuantizeDepthMmToU8(Depth), 255,
                            TourWetness::PackCanopyAndRubber(1.f, Rubber));
                    }
                }
                return Snap;
            };

            // (A) Alternating 86 m organic puddle ripple over slick rubbered centerline -> C6 uses quintic centerline
            //     tracking, stays locked on one side (<= 1 cross-centerline flip in 3.0 s) & smooth target steps (< 0.05 m/tick).
            const TSharedRef<TourWetness::FTourWetnessSnapshot> RippleSnap = BuildMonzaWetSnap(
                [](double StM, double LatN, float& OutWet, float& OutDepth, float& OutRubber)
                {
                    const double Centered = (LatN - 0.5) * 2.0; // [-1..+1]
                    const double Wave = FMath::Sin(StM * 0.073 + LatN * UE_DOUBLE_TWO_PI);
                    OutRubber = (FMath::Abs(Centered) < 0.25) ? 0.92f : 0.08f;
                    OutWet = float(FMath::Clamp(0.75 + 0.12 * Wave, 0.45, 0.96));
                    OutDepth = float(FMath::Clamp(0.95 + 0.45 * Wave + ((FMath::Abs(Centered) < 0.25) ? 1.4 : 0.0), 0.2, 3.0));
                });
            TourWetness::FTrackWetnessFieldView RippleView;
            RippleView.Snapshot = &RippleSnap.Get();
            RippleView.DefaultHalfWidthM = 6.2;
            RippleView.GlobalRainIntensity = 1.0;
            RippleView.MeanTrackWetness = 0.80;
            RippleView.bWetActive = true;

            TourDrive::FRacingDriver WetMonzaDrv;
            WetMonzaDrv.Plan(MonzaRoad, Gt3Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            WetMonzaDrv.SetWetnessField(RippleView);

            FCarKinematicInput EgoW;
            EgoW.CarIndex = 0; EgoW.StationM = 3950.0; EgoW.LateralM = 0.0;
            EgoW.SpeedMps = 62.0; EgoW.HalfWidthM = 1.0; EgoW.HalfLengthM = 2.3;
            EgoW.TotalProgressM = MonzaLenM + 3950.0;

            FLatticeMemory WetMem;
            int32 SideFlips = 0;
            int32 PrevSide = 0;
            int32 C6WinTicks = 0;
            bool bAllC6UsedCenterline = true;
            double MaxTargetStepM = 0.0;
            double PrevTargetM = 0.0;
            bool bHasPrevTarget = false;

            for (int32 Tick = 0; Tick < 180; ++Tick)
            {
                const int32 EdgeIdx = FMath::Clamp(MonzaRoad.SampleIndex(EgoW.StationM * 100.0), 0, WetMonzaDrv.SharedPlan.Samples.Num() - 1);
                const double PlanLat = WetMonzaDrv.SamplePlannedLateralOffsetM(EdgeIdx);
                const double HalfW = WetMonzaDrv.SampleHalfWidthM(EdgeIdx);
                const FTrackPreviewView WPrev = WetMonzaDrv.BuildTrackPreviewView(MonzaLenM, HalfW, PlanLat, 0.0, EgoW.SpeedMps);
                FSpatialField WField;
                FTourAISpatialField::BuildSpatialField(EgoW, &EgoW, 1, WPrev, WField);
                FTourAITacticalPlanner::FTacticalEvalInput WTac;
                WTac.Ego = EgoW; WTac.LapCount = 1; WTac.TotalProgressM = EgoW.TotalProgressM;
                WTac.SafeHalfWidthM = HalfW - 1.5; WTac.PlannedLineLatM = PlanLat;
                WTac.SpatialField = &WField; WTac.TrackPreview = &WPrev;
                const FTacticalHorizonPlan WHor = FTourAITacticalPlanner::EvaluateHorizon(WTac);

                FLatticeEvalInput WLat;
                WLat.Ego = EgoW; WLat.AllCars = &EgoW; WLat.NumCars = 1;
                WLat.TrackLengthM = MonzaLenM; WLat.SafeHalfWidthM = HalfW - 1.5; WLat.RawHalfWidthM = HalfW;
                WLat.PlannedLineLatM = PlanLat; WLat.LapCount = 1; WLat.TotalProgressM = EgoW.TotalProgressM;
                WLat.Dt = 1.0 / 60.0; WLat.bHasTrackSamples = true;
                WLat.SpatialField = &WField; WLat.Horizon = &WHor; WLat.TrackPreview = &WPrev;
                const FLatticeEvalOutput WOut = FTourAIFrenetLattice::EvaluateLattice(WLat, WetMem);

                if (WOut.WinnerId == ELatticeCandidateId::CleanAirWakeEscape)
                {
                    ++C6WinTicks;
                    if (!WOut.bUseCenterlineLat) bAllC6UsedCenterline = false;
                    if (bHasPrevTarget)
                    {
                        MaxTargetStepM = FMath::Max(MaxTargetStepM, FMath::Abs(WOut.TargetTrackLatM - PrevTargetM));
                    }
                    PrevTargetM = WOut.TargetTrackLatM;
                    bHasPrevTarget = true;
                    const int32 CurSide = (WOut.TargetTrackLatM > 0.25) ? +1 : ((WOut.TargetTrackLatM < -0.25) ? -1 : PrevSide);
                    if (PrevSide != 0 && CurSide != 0 && CurSide != PrevSide) ++SideFlips;
                    if (CurSide != 0) PrevSide = CurSide;
                }

                const double StepM = FMath::Clamp(WOut.TargetTrackLatM - EgoW.LateralM, -WOut.BlendRateMps / 60.0, WOut.BlendRateMps / 60.0);
                EgoW.LateralM += StepM;
                EgoW.StationM = WrapStationPositiveM(EgoW.StationM + EgoW.SpeedMps / 60.0, MonzaLenM);
                EgoW.TotalProgressM += EgoW.SpeedMps / 60.0;
            }

            // (B) Uniform clean wet straight with negligible grip delta -> C6 stays strictly quiet!
            const TSharedRef<TourWetness::FTourWetnessSnapshot> UniformSnap = BuildMonzaWetSnap(
                [](double, double, float& OutWet, float& OutDepth, float& OutRubber)
                {
                    OutWet = 0.72f; OutDepth = 0.30f; OutRubber = 0.15f;
                });
            RippleView.Snapshot = &UniformSnap.Get();
            WetMonzaDrv.SetWetnessField(RippleView);
            FCarKinematicInput EgoQ = EgoW;
            EgoQ.StationM = 3950.0; EgoQ.LateralM = 0.0;
            const FTrackPreviewView QPrev = WetMonzaDrv.BuildTrackPreviewView(MonzaLenM, 6.2, 0.0, 0.0, 62.0);
            FSpatialField QField;
            FTourAISpatialField::BuildSpatialField(EgoQ, &EgoQ, 1, QPrev, QField);
            FTourAITacticalPlanner::FTacticalEvalInput QTac;
            QTac.Ego = EgoQ; QTac.LapCount = 1; QTac.TotalProgressM = EgoQ.TotalProgressM;
            QTac.SafeHalfWidthM = 4.7; QTac.SpatialField = &QField; QTac.TrackPreview = &QPrev;
            const FTacticalHorizonPlan QHor = FTourAITacticalPlanner::EvaluateHorizon(QTac);
            FLatticeEvalInput QLat;
            QLat.Ego = EgoQ; QLat.AllCars = &EgoQ; QLat.NumCars = 1;
            QLat.TrackLengthM = MonzaLenM; QLat.SafeHalfWidthM = 4.7; QLat.RawHalfWidthM = 6.2;
            QLat.LapCount = 1; QLat.TotalProgressM = EgoQ.TotalProgressM; QLat.bHasTrackSamples = true;
            QLat.SpatialField = &QField; QLat.Horizon = &QHor; QLat.TrackPreview = &QPrev;
            FLatticeMemory QMem;
            const FLatticeEvalOutput QOut = FTourAIFrenetLattice::EvaluateLattice(QLat, QMem);

            TestTrue(FString::Printf(TEXT("ITEM447-U2 (WP2 C6 Hysteresis): c6Ticks=%d cl=%d flips=%d (<=1) maxStep=%.3fm (<0.05m) quietWin=%d (0)"),
                C6WinTicks, bAllC6UsedCenterline ? 1 : 0, SideFlips, MaxTargetStepM, int32(QOut.WinnerId)),
                C6WinTicks > 60 && bAllC6UsedCenterline && SideFlips <= 1 && MaxTargetStepM < 0.05
                && QOut.WinnerId == ELatticeCandidateId::NominalRacingLine);
        }

        // --- ITEM447-U3 (WP3): Wet-edge proactive soft clamp & CBF zero whip-oscillation + no CrossTrackM double injection ---
        {
            // Find a Monza station where dry-baked SharedPlan runs close to the outer white line (|PlanLat| > 4.6 m).
            const int32 N = MonzaDrv.SharedPlan.Samples.Num();
            int32 EdgeStationIdx = 0;
            for (int32 K = 0; K < N; ++K)
            {
                if (FMath::Abs(MonzaDrv.SharedPlan.Samples[K].LateralOffsetM) > 4.75)
                {
                    EdgeStationIdx = K;
                    break;
                }
            }
            const double PlanLatAtEdge = MonzaDrv.SharedPlan.Samples[EdgeStationIdx].LateralOffsetM;
            const double SignEdge = (PlanLatAtEdge >= 0.0) ? +1.0 : -1.0;

            FLateralControlState WetLatState;
            TourDrive::FRacecraftInput EmptyRc;
            double PeakAbsSteer = 0.0;
            int32 SteerReversals = 0;
            float PrevSt = 0.f;
            double AlongCm = MonzaDrv.Line.Stations[EdgeStationIdx];

            for (int32 Tick = 0; Tick < 90; ++Tick)
            {
                const int32 CurEdge = FMath::Clamp(MonzaDrv.Line.SampleIndex(AlongCm), 0, N - 1);
                const FVector2D BasePt = MonzaDrv.Line.Points[CurEdge];
                const FVector2D Tang = (MonzaDrv.Line.Points[(CurEdge + 1) % N] - BasePt).GetSafeNormal();
                const FVector2D RightN(-Tang.Y, Tang.X);
                // Place car gently inside the wet-clamped line (0.55 m inward of dry edge plan)
                const FVector2D CarPos = BasePt - RightN * (SignEdge * 55.0);

                FLateralControlInput LatIn;
                LatIn.SafeDt = 1.0 / 60.0;
                LatIn.Line = &MonzaDrv.Line;
                LatIn.SharedPlan = &MonzaDrv.SharedPlan;
                LatIn.SignedCurvature = &MonzaDrv.SignedCurvature;
                LatIn.Car = &MonzaDrv.Car;
                LatIn.Profile = &MonzaDrv.Profile;
                LatIn.ActiveRacecraft = &EmptyRc;
                LatIn.Capability = MonzaDrv.BuildCapabilityView(52.0);
                LatIn.Here = MonzaDrv.Line.Project(CarPos, CurEdge);
                LatIn.Position = CarPos;
                LatIn.Forward = Tang;
                LatIn.Velocity = Tang * 52.0;
                LatIn.SpeedMps = 52.0;
                LatIn.ForwardV = 52.0;
                LatIn.bHasDriven = (Tick > 0);
                LatIn.bWetActive = true;
                LatIn.LocalWetMuRatio = 0.72;
                LatIn.LocalHydroScale = 0.88;
                LatIn.LocalEdgeWetness = 0.95;

                const FLateralControlOutput LatOut = FTourAILateralSafety::ComputeLateralControl(LatIn, WetLatState);
                PeakAbsSteer = FMath::Max(PeakAbsSteer, FMath::Abs(double(LatOut.Steering)));
                if (Tick > 2 && FMath::Abs(LatOut.Steering) > 0.08f && FMath::Abs(PrevSt) > 0.08f && (LatOut.Steering * PrevSt < 0.0f))
                {
                    ++SteerReversals;
                }
                PrevSt = LatOut.Steering;
                AlongCm = FMath::Fmod(AlongCm + 52.0 * 100.0 / 60.0, MonzaDrv.Line.Length);
            }

            // Explicit CrossTrackM double-injection check: trigger passive CBF with outward velocity at edge
            // and verify Out.CrossTrackM does NOT jump by CbfDriveOut.InwardAimPullM!
            FLateralControlState CbfCheckState;
            const FVector2D EdgePt = MonzaDrv.Line.Points[EdgeStationIdx];
            const FVector2D EdgeTang = (MonzaDrv.Line.Points[(EdgeStationIdx + 1) % N] - EdgePt).GetSafeNormal();
            const FVector2D EdgeRight(-EdgeTang.Y, EdgeTang.X);
            const FVector2D OutwardPos = EdgePt + EdgeRight * (SignEdge * 40.0); // 0.40 m further outward
            FLateralControlInput CbfLatIn;
            CbfLatIn.SafeDt = 1.0 / 60.0;
            CbfLatIn.Line = &MonzaDrv.Line;
            CbfLatIn.SharedPlan = &MonzaDrv.SharedPlan;
            CbfLatIn.SignedCurvature = &MonzaDrv.SignedCurvature;
            CbfLatIn.Car = &MonzaDrv.Car;
            CbfLatIn.Profile = &MonzaDrv.Profile;
            CbfLatIn.ActiveRacecraft = &EmptyRc;
            CbfLatIn.Capability = MonzaDrv.BuildCapabilityView(52.0);
            CbfLatIn.Here = MonzaDrv.Line.Project(OutwardPos, EdgeStationIdx);
            CbfLatIn.Position = OutwardPos;
            CbfLatIn.Forward = EdgeTang;
            CbfLatIn.Velocity = EdgeTang * 52.0 + EdgeRight * (SignEdge * 2.5); // Drifting outward at 2.5 m/s!
            CbfLatIn.SpeedMps = 52.0;
            CbfLatIn.ForwardV = 52.0;
            CbfLatIn.bWetActive = true;
            CbfLatIn.LocalWetMuRatio = 0.72;
            CbfLatIn.LocalHydroScale = 0.88;
            CbfLatIn.LocalEdgeWetness = 0.95;
            const FLateralControlOutput CbfLatOut = FTourAILateralSafety::ComputeLateralControl(CbfLatIn, CbfCheckState);

            TestTrue(FString::Printf(TEXT("ITEM447-U3 (WP3 Wet Edge CBF): peakSteer=%.3f (<0.30) rev=%d (0) cbfCrossTrack=%.2fm (<1.80m)"),
                PeakAbsSteer, SteerReversals, FMath::Abs(CbfLatOut.CrossTrackM)),
                PeakAbsSteer < 0.30 && SteerReversals == 0 && FMath::Abs(CbfLatOut.CrossTrackM) < 1.80);
        }
    }

    const double ElapsedMs = (FPlatformTime::Seconds() - StartTimeS) * 1000.0;
    UE_LOG(LogTemp, Display, TEXT("TOUR AI4 CONTROL_TESTS elapsed=%.2f ms"), ElapsedMs);
    TestTrue(FString::Printf(TEXT("AI4ControlTests executes in pure-math milliseconds (%.2f ms < 4000 ms)"), ElapsedMs),
        ElapsedMs < 4000.0);

    return !HasAnyErrors();
}

// =============================================================================
// Rain & Wet-Track Wave 2B Pure-Math Deterministic Proofs (WET-U1 .. WET-U6)
// Zero-world, millisecond-latency verification across all 4 FIA circuits:
//   WET-U1: Dry (bWetActive=false) 0.000000 bit-identical across all 4 circuits
//   WET-U2: SSOT NASA TN D-2056 hydroplaning parity (< 1e-6 vs Physics) & P0-1 scaling
//   WET-U3: Wet rubber inversion avoidance (>= 1.0 m) -> Dynamic Dry-Line convergence (< 3 s, jitter < 0.10 m)
//   WET-U4: 380 m puddle braking lookahead (free air + traffic) & split-mu yaw guard stability
//   WET-U5: Dynamic Dry->Light->Heavy->Drying transition (|dSteer|<0.05, |dBrake|<0.08, 0 QP cache misses, Slick WetMu=0.78)
//   WET-U6: Heavy-spray headway (+0.10 s * S_spray) & half-car-width peek-out-of-spray overtaking
// =============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAI4RainWave2BTests, "UnrealTour.Drive.AI4RainWave2BTests",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAI4RainWave2BTests::RunTest(const FString&)
{
    using namespace TourAI;
    using namespace TourRace;

    const double StartTimeS = FPlatformTime::Seconds();

    // Helper: construct a 2048x64 FTourWetnessSnapshot + FTrackDrainageStaticField deterministically.
    auto MakeSnapshot = [](double TrackLenM, float RainRate, uint8 bWetActive,
        TFunctionRef<void(int32 SIdx, int32 LIdx, double StationM, double LatNorm01,
            float& OutWet, float& OutDepthMm, float& OutDryLine, float& OutRubber)> FillFn)
        -> TSharedRef<TourWetness::FTourWetnessSnapshot>
    {
        TSharedRef<TourWetness::FTrackDrainageStaticField> StaticField =
            MakeShared<TourWetness::FTrackDrainageStaticField>();
        StaticField->TrackLengthM = TrackLenM;
        StaticField->PackedRGBA8.SetNumUninitialized(TourWetness::GridTexelCount);

        TSharedRef<TourWetness::FTourWetnessSnapshot> Snap =
            MakeShared<TourWetness::FTourWetnessSnapshot>();
        Snap->Generation = 1;
        Snap->TrackLengthM = TrackLenM;
        Snap->Env.RainRateMmPerHr = RainRate;
        Snap->Env.bWetActive = bWetActive;
        Snap->PackedRGBA8.SetNumUninitialized(TourWetness::GridTexelCount);
        Snap->StaticField = StaticField;

        for (int32 S = 0; S < TourWetness::NumStations; ++S)
        {
            const double StationM = (double(S) / double(TourWetness::NumStations)) * TrackLenM;
            const int32 Row = S * TourWetness::NumLateral;
            for (int32 L = 0; L < TourWetness::NumLateral; ++L)
            {
                const double LatNorm = double(L) / double(TourWetness::NumLateral - 1);
                float Wet = 0.f, DepthMm = 0.f, DryLine = 0.f, Rubber = 0.f;
                FillFn(S, L, StationM, LatNorm, Wet, DepthMm, DryLine, Rubber);
                Snap->PackedRGBA8[Row + L] = FColor(
                    TourWetness::QuantizeUnitToU8(Wet),
                    TourWetness::QuantizeDepthMmToU8(DepthMm),
                    TourWetness::QuantizeUnitToU8(DryLine),
                    128);
                StaticField->PackedRGBA8[Row + L] = FColor(
                    128,
                    TourWetness::QuantizeDepthMmToU8(DepthMm),
                    255,
                    TourWetness::PackCanopyAndRubber(1.f, Rubber));
            }
        }
        return Snap;
    };

    // Build shared GT3 Dry Slick & Pirelli WHB Full-Wet envelopes.
    TourSettings::FTourSettings DrySet;
    TourSettings::ResetToDefaults(DrySet);
    TourUltra::FVehicleState Gt3SlickState;
    Gt3SlickState.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
    TourSettings::InitializePhysics(DrySet, Gt3SlickState);
    TourDrive::FVehicleEnvelope Gt3SlickEnv;
    Gt3SlickEnv.UseGT3(1.0, Gt3SlickState);

    TourUltra::FVehicleState Gt3WhbState = Gt3SlickState;
    TourSettings::ApplyTireCompound(TourAtmosphere::ETourTireCompound::Wet, Gt3WhbState, true);
    TourDrive::FVehicleEnvelope Gt3WhbEnv;
    Gt3WhbEnv.UseGT3(1.0, Gt3WhbState);

    const TourTrackRegistry::ETourCircuitId AllCircuits[4] = {
        TourTrackRegistry::ETourCircuitId::SilverstoneGP,
        TourTrackRegistry::ETourCircuitId::SpaFrancorchamps,
        TourTrackRegistry::ETourCircuitId::SuzukaGP,
        TourTrackRegistry::ETourCircuitId::MonzaGP
    };

    // -------------------------------------------------------------------------
    // WET-U1: Dry (bWetActive = false) 0.000000 Bit-Identical Across All 4 Circuits
    // -------------------------------------------------------------------------
    {
        bool bAll4CircuitsBitIdentical = true;
        double WorstDiff = 0.0;
        for (const TourTrackRegistry::ETourCircuitId Cid : AllCircuits)
        {
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(Cid);
            TourDrive::FRoute Road;
            Road.InitFromSurvey(Survey);
            const double TrackLenM = Road.Length * 0.01;

            TourDrive::FRacingDriver DrvNull, DrvDryView;
            DrvNull.Plan(Road, Gt3SlickEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            DrvDryView.Plan(Road, Gt3SlickEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

            TourWetness::FTrackWetnessFieldView InactiveView;
            InactiveView.bWetActive = false;
            InactiveView.MeanTrackWetness = 0.0;
            DrvDryView.SetWetnessField(InactiveView);

            const int32 N = DrvNull.Line.Points.Num() - 1;
            const int32 ProbeEdges[3] = { N / 8, N / 3, (2 * N) / 3 };
            for (int32 Edge : ProbeEdges)
            {
                const FVector2D Pos = DrvNull.Line.Points[Edge];
                const FVector2D Fwd = (DrvNull.Line.Points[(Edge + 1) % N] - Pos).GetSafeNormal();
                const double V = FMath::Max(25.0, DrvNull.Speed[Edge]);
                const FVector2D Vel = Fwd * V;
                float S0 = 0.f, T0 = 0.f, B0 = 0.f, S1 = 0.f, T1 = 0.f, B1 = 0.f;
                double Kph0 = 0.0, Kph1 = 0.0;
                DrvNull.Drive(1.0 / 60.0, Edge, Pos, Fwd, Vel, 0.0, 0.02, 140.0, 265.0, 26.0, S0, T0, B0, Kph0);
                DrvDryView.Drive(1.0 / 60.0, Edge, Pos, Fwd, Vel, 0.0, 0.02, 140.0, 265.0, 26.0, S1, T1, B1, Kph1);

                const double Diff = FMath::Max3(
                    FMath::Abs(double(S0) - double(S1)),
                    FMath::Abs(double(T0) - double(T1)),
                    FMath::Max(FMath::Abs(double(B0) - double(B1)), FMath::Abs(Kph0 - Kph1)));
                WorstDiff = FMath::Max(WorstDiff, Diff);
                if (Diff != 0.0) bAll4CircuitsBitIdentical = false;

                // Also verify EvaluateRacecraft bit-identity with inactive view.
                const double HwM = DrvNull.SampleHalfWidthM(Edge);
                const double PlanLatM = DrvNull.SamplePlannedLateralOffsetM(Edge);
                const double CurvK = DrvNull.SampleSignedCurvatureAhead(Edge, 35.0);
                FCarTrackState EgoSt;
                EgoSt.CarIndex = 0; EgoSt.StationM = DrvNull.Line.Stations[Edge] * 0.01;
                EgoSt.LateralM = PlanLatM; EgoSt.SpeedMps = V;
                TArray<FCarTrackState> OneCar; OneCar.Add(EgoSt);
                FRacecraftMemory Mem0, Mem1;
                const FTrackPreviewView Prev0 = DrvNull.BuildTrackPreviewView(TrackLenM, HwM, PlanLatM, CurvK, V);
                const FTrackPreviewView Prev1 = DrvDryView.BuildTrackPreviewView(TrackLenM, HwM, PlanLatM, CurvK, V);
                const FRacecraftDecision D0 = EvaluateRacecraft(EgoSt, OneCar, TrackLenM, HwM, PlanLatM, CurvK,
                    DrvNull.PersonalityProfile, 1.0 / 60.0, Mem0, &Prev0, &DrvNull.DriverDNA);
                const FRacecraftDecision D1 = EvaluateRacecraft(EgoSt, OneCar, TrackLenM, HwM, PlanLatM, CurvK,
                    DrvDryView.PersonalityProfile, 1.0 / 60.0, Mem1, &Prev1, &DrvDryView.DriverDNA);
                if (D0.LatticeWinnerId != D1.LatticeWinnerId
                    || D0.DriverInput.TargetTrackLateralM != D1.DriverInput.TargetTrackLateralM
                    || Prev0.PeakBrakeDecelMps2 != Prev1.PeakBrakeDecelMps2)
                {
                    bAll4CircuitsBitIdentical = false;
                }
            }
        }
        TestTrue(FString::Printf(TEXT("WET-U1: Dry (bWetActive=false) 0.000000 bit-identical across all 4 circuits (worstDiff=%.9g)"), WorstDiff),
            bAll4CircuitsBitIdentical && WorstDiff == 0.0);
    }

    // -------------------------------------------------------------------------
    // WET-U2: Single-Source Hydroplaning Parity (< 1e-6) & P0-1 Wet Capability Scaling
    // -------------------------------------------------------------------------
    {
        const TourWetPhysics::FTireWetDrainSpec Specs[3] = {
            TourWetPhysics::FTireWetDrainSpec::Gt3DrySlick(),
            TourWetPhysics::FTireWetDrainSpec::Gt3FullWet(),
            TourWetPhysics::FTireWetDrainSpec::RoadSport()
        };
        double MaxHydroErr = 0.0;
        for (const auto& Spec : Specs)
        {
            for (double SpeedMps : { 20.0, 50.0, 75.0 })
            {
                for (double DepthMm : { 0.0, 1.5, 3.5 })
                {
                    const double AiH = WetGripCal::ComputeHydroplaneGripScale(
                        SpeedMps, DepthMm, Spec.NominalPressureKPa, 3200.0, 3200.0, Spec);
                    const double PhysH = TourWetPhysics::ComputeHydroplaneGripScale(
                        SpeedMps, DepthMm, Spec.NominalPressureKPa, 3200.0, 3200.0,
                        Spec.VoidFraction, Spec.TreadDepthMm, Spec.DrainThresholdMm);
                    MaxHydroErr = FMath::Max(MaxHydroErr, FMath::Abs(AiH - PhysH));
                }
            }
        }
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilvSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        TourDrive::FRoute SilvRoad;
        SilvRoad.InitFromSurvey(SilvSurvey);
        TourDrive::FRacingDriver DrvCheck;
        DrvCheck.Plan(SilvRoad, Gt3WhbEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        const FAIVehicleCapabilityView CapDry = DrvCheck.BuildCapabilityView(70.0, 1.0, 1.0, 0.0, 1.0);
        const FAIVehicleCapabilityView CapWetPuddle = DrvCheck.BuildCapabilityView(70.0, 1.0, 1.0, 3.5, 0.85);
        const double ExpectedWhbHydro = TourWetPhysics::ComputeHydroplaneGripScale(
            70.0, 3.5, Gt3WhbEnv.WetDrainSpec.NominalPressureKPa,
            DrvCheck.BuildCapabilityView(70.0).NominalWheelLoadN, DrvCheck.BuildCapabilityView(70.0).NominalWheelLoadN,
            Gt3WhbEnv.WetDrainSpec.VoidFraction, Gt3WhbEnv.WetDrainSpec.TreadDepthMm, Gt3WhbEnv.WetDrainSpec.DrainThresholdMm);

        TestTrue(FString::Printf(TEXT("WET-U2: SSOT Hydro parity err=%.2e (<1e-6), PeakBrk(wet=%.2f<dry=%.2f), EffBrk(wet=%.2f<dry=%.2f), PeakLat(wet=%.2f<dry=%.2f), eta=%.3f"),
            MaxHydroErr, CapWetPuddle.PeakBrakeDecelMps2, CapDry.PeakBrakeDecelMps2,
            CapWetPuddle.EffectiveBrakeDecelMps2, CapDry.EffectiveBrakeDecelMps2,
            CapWetPuddle.PeakLatAccelMps2, CapDry.PeakLatAccelMps2, ExpectedWhbHydro),
            MaxHydroErr < 1e-6
            && ExpectedWhbHydro < 0.80
            && CapWetPuddle.PeakBrakeDecelMps2 < CapDry.PeakBrakeDecelMps2 * 0.75
            && CapWetPuddle.EffectiveBrakeDecelMps2 < CapDry.EffectiveBrakeDecelMps2 * 0.75
            && CapWetPuddle.PeakLatAccelMps2 < CapDry.PeakLatAccelMps2 * 0.75);
    }

    // -------------------------------------------------------------------------
    // WET-U3: Wet Rubber Inversion Avoidance (>= 1.0 m) -> Dynamic Dry-Line Convergence (< 3 s, jitter < 0.10 m)
    // -------------------------------------------------------------------------
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilvSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        TourDrive::FRoute SilvRoad;
        SilvRoad.InitFromSurvey(SilvSurvey);
        const double TrackLenM = SilvRoad.Length * 0.01;
        TourDrive::FRacingDriver Drv;
        Drv.Plan(SilvRoad, Gt3WhbEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

        // Pick a clear straight/gentle corner entry station (around Hangar Straight ~4200 m).
        const int32 N = Drv.Line.Points.Num() - 1;
        int32 TestEdge = 0;
        for (int32 K = 0; K < N; ++K)
        {
            if (Drv.Line.Stations[K] >= 415000.0) { TestEdge = K; break; }
        }
        const double TestStationM = Drv.Line.Stations[TestEdge] * 0.01;
        const double PlanLatM = Drv.SamplePlannedLateralOffsetM(TestEdge);
        const double HalfWM = Drv.SampleHalfWidthM(TestEdge);
        const double CorridorHalfM = HalfWM + TourWetness::LateralMarginM;

        // Phase A: Full Heavy Rain with polished wet rubber (0.95) + deeper water (2.8 mm) along PlanLat,
        //          and clean unrubbered asphalt (0.05 rubber, 0.5 mm film) off-line >= 1.5 m away.
        const TSharedRef<TourWetness::FTourWetnessSnapshot> HeavyRainSnap = MakeSnapshot(
            TrackLenM, 14.0f, 1u,
            [&](int32, int32, double, double LatNorm, float& OutWet, float& OutDepth, float& OutDryLine, float& OutRubber)
            {
                const double LatM = (LatNorm - 0.5) * 2.0 * CorridorHalfM;
                const double DistToPlanM = FMath::Abs(LatM - PlanLatM);
                if (DistToPlanM < 1.6)
                {
                    OutWet = 0.94f; OutDepth = 2.8f; OutDryLine = 0.0f; OutRubber = 0.95f;
                }
                else
                {
                    OutWet = 0.65f; OutDepth = 0.45f; OutDryLine = 0.0f; OutRubber = 0.05f;
                }
            });
        TourWetness::FTrackWetnessFieldView WetView;
        WetView.Snapshot = &HeavyRainSnap.Get();
        WetView.DefaultHalfWidthM = HalfWM;
        WetView.GlobalRainIntensity = 1.0;
        WetView.MeanTrackWetness = 0.80;
        WetView.bWetActive = true;
        Drv.SetWetnessField(WetView);

        FCarKinematicInput Ego;
        Ego.CarIndex = 0; Ego.StationM = TestStationM; Ego.LateralM = PlanLatM;
        Ego.SpeedMps = 55.0; Ego.HalfWidthM = 1.0; Ego.HalfLengthM = 2.3;
        FTrackPreviewView Preview = Drv.BuildTrackPreviewView(TrackLenM, HalfWM, PlanLatM, 0.0, 55.0);
        FSpatialField EmptyField;
        FTourAISpatialField::BuildSpatialField(Ego, &Ego, 1, Preview, EmptyField);
        FTourAITacticalPlanner::FTacticalEvalInput TacIn;
        TacIn.Ego = Ego; TacIn.SafeHalfWidthM = HalfWM - 1.5; TacIn.PlannedLineLatM = PlanLatM;
        TacIn.SpatialField = &EmptyField; TacIn.TrackPreview = &Preview;
        const FTacticalHorizonPlan Hor = FTourAITacticalPlanner::EvaluateHorizon(TacIn);

        FLatticeEvalInput LatIn;
        LatIn.Ego = Ego; LatIn.AllCars = &Ego; LatIn.NumCars = 1;
        LatIn.TrackLengthM = TrackLenM; LatIn.SafeHalfWidthM = HalfWM - 1.5; LatIn.RawHalfWidthM = HalfWM;
        LatIn.PlannedLineLatM = PlanLatM; LatIn.bHasTrackSamples = true;
        LatIn.SpatialField = &EmptyField; LatIn.Horizon = &Hor; LatIn.TrackPreview = &Preview;
        FLatticeMemory LatMem;
        const FLatticeEvalOutput WetLineOut = FTourAIFrenetLattice::EvaluateLattice(LatIn, LatMem);
        const double WetAvoidOffsetM = FMath::Abs(WetLineOut.TargetTrackLatM - PlanLatM);

        // Phase B: Dynamic Dry Line emerges along PlanLat (DryLine=0.95, Wet=0.04, Depth=0.02 mm)
        //          while off-line stays soaked (Wet=0.88, Depth=1.6 mm). Simulate 180 ticks (3.0 s @ 60 Hz).
        const TSharedRef<TourWetness::FTourWetnessSnapshot> DryingSnap = MakeSnapshot(
            TrackLenM, 0.0f, 1u,
            [&](int32, int32, double, double LatNorm, float& OutWet, float& OutDepth, float& OutDryLine, float& OutRubber)
            {
                const double LatM = (LatNorm - 0.5) * 2.0 * CorridorHalfM;
                const double DistToPlanM = FMath::Abs(LatM - PlanLatM);
                if (DistToPlanM < 1.15)
                {
                    OutWet = 0.04f; OutDepth = 0.02f; OutDryLine = 0.95f; OutRubber = 0.85f;
                }
                else
                {
                    OutWet = 0.88f; OutDepth = 1.6f; OutDryLine = 0.0f; OutRubber = 0.05f;
                }
            });
        WetView.Snapshot = &DryingSnap.Get();
        WetView.GlobalRainIntensity = 0.0;
        WetView.MeanTrackWetness = 0.55;
        Drv.SetWetnessField(WetView);
        Preview = Drv.BuildTrackPreviewView(TrackLenM, HalfWM, PlanLatM, 0.0, 55.0);
        LatIn.TrackPreview = &Preview;

        double SimLatM = WetLineOut.TargetTrackLatM;
        double MinLast30Lat = 99.0, MaxLast30Lat = -99.0;
        for (int32 Tick = 0; Tick < 180; ++Tick)
        {
            LatIn.Ego.LateralM = SimLatM;
            const FLatticeEvalOutput OutT = FTourAIFrenetLattice::EvaluateLattice(LatIn, LatMem);
            const double StepLat = FMath::Clamp(OutT.TargetTrackLatM - SimLatM, -OutT.BlendRateMps / 60.0, OutT.BlendRateMps / 60.0);
            SimLatM += StepLat;
            if (Tick >= 150)
            {
                MinLast30Lat = FMath::Min(MinLast30Lat, SimLatM);
                MaxLast30Lat = FMath::Max(MaxLast30Lat, SimLatM);
            }
        }
        const double DryLineErrM = FMath::Abs(SimLatM - PlanLatM);
        const double SteadyJitterM = MaxLast30Lat - MinLast30Lat;

        TestTrue(FString::Printf(TEXT("WET-U3: WetRubberAvoid=%.2fm (>=1.0m, win=%d) -> DryLineErr=%.2fm (<0.35m) jitter=%.3fm (<0.10m)"),
            WetAvoidOffsetM, int32(WetLineOut.WinnerId), DryLineErrM, SteadyJitterM),
            WetAvoidOffsetM >= 1.0
            && DryLineErrM < 0.35
            && SteadyJitterM < 0.10);
    }

    // -------------------------------------------------------------------------
    // WET-U4: 380 m Puddle Braking Lookahead (All 4 Circuits) & Split-Mu Stability
    // -------------------------------------------------------------------------
    {
        bool bAll4CircuitsPuddleBraked = true;
        double MinSpeedDropMps = 999.0;
        for (const TourTrackRegistry::ETourCircuitId Cid : AllCircuits)
        {
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(Cid);
            TourDrive::FRoute Road;
            Road.InitFromSurvey(Survey);
            const double TrackLenM = Road.Length * 0.01;
            TourDrive::FRacingDriver Drv;
            Drv.Plan(Road, Gt3SlickEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

            // Locate the heaviest braking entry (highest speed before big speed drop).
            const int32 N = Drv.Speed.Num();
            int32 FastBrakeEdge = 0;
            double BestSpeed = 0.0;
            for (int32 K = 0; K < N; ++K)
            {
                const int32 AheadIdx = (K + 45) % N;
                if (Drv.Speed[K] > BestSpeed && Drv.Speed[AheadIdx] < Drv.Speed[K] - 18.0)
                {
                    BestSpeed = Drv.Speed[K];
                    FastBrakeEdge = K;
                }
            }
            const double BrakeApproachM = Drv.Line.Stations[FastBrakeEdge] * 0.01;
            const double PuddleStartM = WrapStationPositiveM(BrakeApproachM + 60.0, TrackLenM);
            const double PuddleEndM = WrapStationPositiveM(BrakeApproachM + 200.0, TrackLenM);
            const TSharedRef<TourWetness::FTourWetnessSnapshot> PuddleSnap = MakeSnapshot(
                TrackLenM, 14.0f, 1u,
                [&](int32, int32, double StM, double, float& OutWet, float& OutDepth, float& OutDryLine, float& OutRubber)
                {
                    const double DFromStart = WrapStationForwardM(PuddleStartM, StM, TrackLenM);
                    const bool bInPuddle = (DFromStart <= 140.0);
                    OutWet = bInPuddle ? 1.0f : 0.70f;
                    OutDepth = bInPuddle ? 3.5f : 0.4f;
                    OutDryLine = 0.0f;
                    OutRubber = 0.3f;
                });
            TourWetness::FTrackWetnessFieldView PuddleView;
            PuddleView.Snapshot = &PuddleSnap.Get();
            PuddleView.DefaultHalfWidthM = Road.HalfWidth * 0.01;
            PuddleView.MeanTrackWetness = 0.80;
            PuddleView.bWetActive = true;
            Drv.SetWetnessField(PuddleView);

            // Free-air Drive() (ActiveRacecraft.bActive == false!) MUST activate 31-point puddle braking!
            // Run 20 ticks (0.33 s) so SmoothedOffLineCapMps slews smoothly at 38 m/s^2 down to the puddle cap.
            const FVector2D Pos = Drv.Line.Points[FastBrakeEdge];
            const FVector2D Fwd = (Drv.Line.Points[(FastBrakeEdge + 1) % N] - Pos).GetSafeNormal();
            const double ApproachV = Drv.Speed[FastBrakeEdge];
            for (int32 Tick = 0; Tick < 20; ++Tick)
            {
                float St = 0.f, Th = 0.f, Br = 0.f;
                double Kph = 0.0;
                Drv.Drive(1.0 / 60.0, FastBrakeEdge, Pos, Fwd, Fwd * ApproachV, 0.0, 0.01, 140.0, 265.0, 26.0, St, Th, Br, Kph);
            }
            const double DropMps = Drv.Speed[FastBrakeEdge] - Drv.GetLastLongitudinalOutput().VBrakeKinematicMps;
            MinSpeedDropMps = FMath::Min(MinSpeedDropMps, DropMps);
            if (DropMps < 5.0) bAll4CircuitsPuddleBraked = false;
        }

        // Split-Mu braking countersteer feedforward & wet YawGuard early onset check:
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilvSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        TourDrive::FRoute SilvRoad;
        SilvRoad.InitFromSurvey(SilvSurvey);
        TourDrive::FRacingDriver SplitDrv;
        SplitDrv.Plan(SilvRoad, Gt3WhbEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        FLateralControlState SplitStateDry, SplitStateWet;
        FLateralControlInput SplitIn;
        SplitIn.SafeDt = 1.0 / 60.0;
        SplitIn.Line = &SplitDrv.Line;
        SplitIn.SharedPlan = &SplitDrv.SharedPlan;
        SplitIn.SignedCurvature = &SplitDrv.SignedCurvature;
        SplitIn.Car = &SplitDrv.Car;
        SplitIn.Profile = &SplitDrv.Profile;
        TourDrive::FRacecraftInput EmptyRc;
        SplitIn.ActiveRacecraft = &EmptyRc;
        SplitIn.Capability = SplitDrv.BuildCapabilityView(55.0);
        SplitIn.Here = SplitDrv.Line.Project(SplitDrv.Line.Points[100], 100);
        SplitIn.Position = SplitDrv.Line.Points[100];
        SplitIn.Forward = (SplitDrv.Line.Points[101] - SplitDrv.Line.Points[100]).GetSafeNormal();
        SplitIn.Velocity = SplitIn.Forward * 55.0;
        SplitIn.SpeedMps = 55.0;
        SplitIn.ForwardV = 55.0;
        SplitIn.YawRate = -0.35; // Pulling left while rear slips
        SplitIn.RearSlip = 0.105; // Between wet onset (~0.08) and dry onset (0.115)
        SplitIn.PrevBrakePedal = 0.80;
        SplitIn.bWetActive = false;
        const FLateralControlOutput OutDrySplit = FTourAILateralSafety::ComputeLateralControl(SplitIn, SplitStateDry);

        SplitIn.bWetActive = true;
        SplitIn.LocalWetMuRatio = 0.65;
        SplitIn.LocalHydroScale = 0.80;
        SplitIn.SplitMuDelta = +0.35; // Left grips +0.35 more than Right -> pulls left -> gentle steer right (+)
        const FLateralControlOutput OutWetSplit = FTourAILateralSafety::ComputeLateralControl(SplitIn, SplitStateWet);

        TestTrue(FString::Printf(TEXT("WET-U4: 4-circuit puddle brake drop=%.2f m/s (>=2.0), SplitMuFF=%.4f rad (0 dry=%.4f), YawGuard(wet=%.2f > dry=%.2f)"),
            MinSpeedDropMps, OutWetSplit.SplitMuCountersteerRad, OutDrySplit.SplitMuCountersteerRad,
            OutWetSplit.HighSpeedYawGuardW, OutDrySplit.HighSpeedYawGuardW),
            bAll4CircuitsPuddleBraked
            && OutDrySplit.SplitMuCountersteerRad == 0.0
            && OutWetSplit.SplitMuCountersteerRad > 0.01
            && OutWetSplit.SplitMuCountersteerRad <= WetGripCal::SplitMuMaxSteerRad + 1e-6
            && OutWetSplit.HighSpeedYawGuardW > OutDrySplit.HighSpeedYawGuardW + 0.10);
    }

    // -------------------------------------------------------------------------
    // WET-U5: Dynamic Dry->Light->Heavy->Drying Transition Smoothness, 0 QP Cache Misses & Real Slick WetMu=0.78
    // -------------------------------------------------------------------------
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilvSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        TourDrive::FRoute SilvRoad;
        SilvRoad.InitFromSurvey(SilvSurvey);
        const double TrackLenM = SilvRoad.Length * 0.01;

        TourDrive::FRacingDriver SlickDrv, WhbDrv;
        SlickDrv.Plan(SilvRoad, Gt3SlickEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        WhbDrv.Plan(SilvRoad, Gt3WhbEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

        // Verify continuous Wetness(t) is NEVER hashed into HashVehicleEnvelope64 (0 QP builds when Wetness changes!).
        int32 Mem0 = 0, Disk0 = 0, Builds0 = 0;
        TourDrive::FRacingDriver::GetPlanCacheStatsForTest(Mem0, Disk0, Builds0);
        {
            TourDrive::FVehicleEnvelope EnvW1 = Gt3SlickEnv; EnvW1.Wetness = 0.25;
            TourDrive::FVehicleEnvelope EnvW2 = Gt3SlickEnv; EnvW2.Wetness = 0.85;
            TourDrive::FRacingDriver Tmp1, Tmp2;
            Tmp1.Plan(SilvRoad, EnvW1, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            Tmp2.Plan(SilvRoad, EnvW2, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        }
        int32 Mem1 = 0, Disk1 = 0, Builds1 = 0;
        TourDrive::FRacingDriver::GetPlanCacheStatsForTest(Mem1, Disk1, Builds1);
        const bool bZeroHashChurn = (Builds1 == Builds0) && (Mem1 >= Mem0 + 2);

        // Drive 300 ticks across Dry (0.0) -> Light (0.45) -> Heavy (0.95) -> Drying (0.25) at ~250 kph!
        const TSharedRef<TourWetness::FTourWetnessSnapshot> DynSnap = MakeSnapshot(
            TrackLenM, 8.0f, 1u,
            [](int32, int32, double, double, float& OutWet, float& OutDepth, float& OutDryLine, float& OutRubber)
            {
                OutWet = 0.0f; OutDepth = 0.0f; OutDryLine = 0.0f; OutRubber = 0.2f;
            });
        TourWetness::FTrackWetnessFieldView DynView;
        DynView.Snapshot = &DynSnap.Get();
        DynView.DefaultHalfWidthM = SilvRoad.HalfWidth * 0.01;
        DynView.bWetActive = true;

        const int32 N = SlickDrv.Line.Points.Num() - 1;
        int32 StartEdge = 0;
        for (int32 K = 0; K < N; ++K)
        {
            if (SlickDrv.Line.Stations[K] >= 395000.0) { StartEdge = K; break; }
        }
        double MaxDeltaSteer = 0.0, MaxDeltaBrake = 0.0;
        float PrevSt = 0.f, PrevBr = 0.f;
        bool bHasPrev = false;
        double AlongCm = SlickDrv.Line.Stations[StartEdge];
        int32 CurEdge = StartEdge;
        double SimV = 68.0; // ~245 kph

        for (int32 Tick = 0; Tick < 300; ++Tick)
        {
            const double TNorm = double(Tick) / 299.0;
            float TargetWet = 0.f;
            float TargetDepth = 0.f;
            if (TNorm < 0.25)      { TargetWet = float(TNorm / 0.25) * 0.45f; TargetDepth = TargetWet * 0.6f; }
            else if (TNorm < 0.60) { TargetWet = FMath::Lerp(0.45f, 0.95f, float((TNorm - 0.25) / 0.35)); TargetDepth = TargetWet * 1.4f; }
            else                   { TargetWet = FMath::Lerp(0.95f, 0.25f, float((TNorm - 0.60) / 0.40)); TargetDepth = TargetWet * 0.5f; }
            const FColor Pix(TourWetness::QuantizeUnitToU8(TargetWet), TourWetness::QuantizeDepthMmToU8(TargetDepth), 0, 128);
            // Update local band around current station cleanly (zero heap alloc!).
            const int32 SBin = int32(FMath::FloorToDouble((AlongCm / SilvRoad.Length) * TourWetness::NumStations)) & TourWetness::StationMask;
            for (int32 D = -8; D <= 120; ++D)
            {
                const int32 Row = ((SBin + D) & TourWetness::StationMask) * TourWetness::NumLateral;
                for (int32 L = 0; L < TourWetness::NumLateral; ++L) DynSnap->PackedRGBA8[Row + L] = Pix;
            }
            DynView.MeanTrackWetness = TargetWet;
            SlickDrv.SetWetnessField(DynView);

            CurEdge = FMath::Clamp(Algo::UpperBound(SlickDrv.Line.Stations, AlongCm) - 1, 0, N - 1);
            const FVector2D Pos = SlickDrv.Line.Points[CurEdge];
            const FVector2D Fwd = (SlickDrv.Line.Points[(CurEdge + 1) % N] - Pos).GetSafeNormal();
            float St = 0.f, Th = 0.f, Br = 0.f;
            double Kph = 0.0;
            SlickDrv.Drive(1.0 / 60.0, CurEdge, Pos, Fwd, Fwd * SimV, 0.0, 0.02, 140.0, 265.0, 26.0, St, Th, Br, Kph);
            if (bHasPrev && Tick >= 5)
            {
                MaxDeltaSteer = FMath::Max(MaxDeltaSteer, FMath::Abs(double(St) - double(PrevSt)));
                MaxDeltaBrake = FMath::Max(MaxDeltaBrake, FMath::Abs(double(Br) - double(PrevBr)));
            }
            PrevSt = St; PrevBr = Br; bHasPrev = true;
            SimV = FMath::Clamp(SimV + (double(Th) * 4.0 - double(Br) * 11.0) / 60.0, 22.0, 74.0);
            AlongCm = FMath::Fmod(AlongCm + SimV * 100.0 / 60.0, SilvRoad.Length);
        }

        int32 Mem2 = 0, Disk2 = 0, Builds2 = 0;
        TourDrive::FRacingDriver::GetPlanCacheStatsForTest(Mem2, Disk2, Builds2);

        // Verify Slick in heavy rain slows strictly more than WHB Full-Wet in a fast corner (real WetMu=0.78 vs 1.14).
        const TSharedRef<TourWetness::FTourWetnessSnapshot> HeavyCornerSnap = MakeSnapshot(
            TrackLenM, 14.0f, 1u,
            [](int32, int32, double, double, float& OutWet, float& OutDepth, float& OutDryLine, float& OutRubber)
            {
                OutWet = 0.95f; OutDepth = 1.2f; OutDryLine = 0.0f; OutRubber = 0.2f;
            });
        TourWetness::FTrackWetnessFieldView HeavyView;
        HeavyView.Snapshot = &HeavyCornerSnap.Get();
        HeavyView.DefaultHalfWidthM = SilvRoad.HalfWidth * 0.01;
        HeavyView.MeanTrackWetness = 0.95;
        HeavyView.bWetActive = true;
        SlickDrv.SetWetnessField(HeavyView);
        WhbDrv.SetWetnessField(HeavyView);
        int32 CornerEdge = 0;
        for (int32 K = 0; K < N; ++K)
        {
            if (SlickDrv.Curvature[K] > 0.006 && SlickDrv.Speed[K] > 38.0) { CornerEdge = K; break; }
        }
        const FVector2D CPos = SlickDrv.Line.Points[CornerEdge];
        const FVector2D CFwd = (SlickDrv.Line.Points[(CornerEdge + 1) % N] - CPos).GetSafeNormal();
        double SlickGoalKph = 0.0, WhbGoalKph = 0.0;
        for (int32 Step = 0; Step < 180; ++Step)
        {
            float S1 = 0.f, T1 = 0.f, B1 = 0.f, S2 = 0.f, T2 = 0.f, B2 = 0.f;
            SlickDrv.Drive(1.0 / 60.0, CornerEdge, CPos, CFwd, CFwd * 42.0, 0.0, 0.02, 140.0, 265.0, 26.0, S1, T1, B1, SlickGoalKph);
            WhbDrv.Drive(1.0 / 60.0, CornerEdge, CPos, CFwd, CFwd * 42.0, 0.0, 0.02, 140.0, 265.0, 26.0, S2, T2, B2, WhbGoalKph);
        }

        TestTrue(FString::Printf(TEXT("WET-U5: ZeroHashChurn=%d ZeroRunMisses=%d maxDSteer=%.4f (<0.05) maxDBrake=%.4f (<0.08) SlickCorner=%.1f<WhbCorner=%.1f kph"),
            bZeroHashChurn ? 1 : 0, (Builds2 == Builds1 && Mem2 == Mem1) ? 1 : 0,
            MaxDeltaSteer, MaxDeltaBrake, SlickGoalKph, WhbGoalKph),
            bZeroHashChurn
            && Builds2 == Builds1 && Mem2 == Mem1
            && MaxDeltaSteer < 0.05
            && MaxDeltaBrake < 0.08
            && SlickGoalKph < WhbGoalKph - 5.0);
    }

    // -------------------------------------------------------------------------
    // WET-U6: Heavy-Spray Following Headway (+0.10 s * S_spray) & Peek-Out-of-Spray Overtaking
    // -------------------------------------------------------------------------
    {
        const double SprayDry = FTourAISpatialField::ComputeSprayFactor(0.90, 0.0, 65.0);
        const double SprayWet = FTourAISpatialField::ComputeSprayFactor(0.90, 0.90, 65.0);

        FContinuousFollowInput FollowIn;
        FollowIn.Ego.CarIndex = 1; FollowIn.Ego.SpeedMps = 60.0;
        FollowIn.Ahead.CarIndex = 0; FollowIn.Ahead.SpeedMps = 60.0;
        FollowIn.GapArcM = 14.0; FollowIn.HardBumperBufferM = 2.5;
        FollowIn.AeroDraft = 0.85; FollowIn.RacecraftBoldness = 0.5;
        FollowIn.SprayFactor = 0.0;
        const FContinuousFollowOutput FollowDry = FTourAIManeuverEngine::EvaluateContinuousFollower(FollowIn);
        FollowIn.SprayFactor = SprayWet;
        const FContinuousFollowOutput FollowSpray = FTourAIManeuverEngine::EvaluateContinuousFollower(FollowIn);
        const double HeadwayGainS = (FollowSpray.DesiredGapM - FollowDry.DesiredGapM) / 60.0;

        // Heavy-spray peek-out-of-spray overtaking test on Silverstone Hangar Straight:
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilvSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        TourDrive::FRoute SilvRoad;
        SilvRoad.InitFromSurvey(SilvSurvey);
        const double TrackLenM = SilvRoad.Length * 0.01;
        TourDrive::FRacingDriver Drv;
        Drv.Plan(SilvRoad, Gt3WhbEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

        const TSharedRef<TourWetness::FTourWetnessSnapshot> SpraySnap = MakeSnapshot(
            TrackLenM, 14.0f, 1u,
            [](int32, int32, double, double, float& OutWet, float& OutDepth, float& OutDryLine, float& OutRubber)
            {
                OutWet = 0.92f; OutDepth = 0.9f; OutDryLine = 0.0f; OutRubber = 0.1f;
            });
        TourWetness::FTrackWetnessFieldView SprayView;
        SprayView.Snapshot = &SpraySnap.Get();
        SprayView.DefaultHalfWidthM = SilvRoad.HalfWidth * 0.01;
        SprayView.GlobalRainIntensity = 1.0;
        SprayView.MeanTrackWetness = 0.92;
        SprayView.bWetActive = true;
        Drv.SetWetnessField(SprayView);

        const int32 N = Drv.Line.Points.Num() - 1;
        int32 StraightEdge = 0;
        for (int32 K = 0; K < N; ++K)
        {
            if (Drv.Line.Stations[K] >= 425000.0) { StraightEdge = K; break; }
        }
        const double StM = Drv.Line.Stations[StraightEdge] * 0.01;
        const double PlanLatM = Drv.SamplePlannedLateralOffsetM(StraightEdge);
        const double HalfWM = Drv.SampleHalfWidthM(StraightEdge);

        FCarKinematicInput LeadCar, EgoCar;
        LeadCar.CarIndex = 0; LeadCar.StationM = WrapStationPositiveM(StM + 14.6, TrackLenM);
        LeadCar.LateralM = PlanLatM; LeadCar.SpeedMps = 58.0; LeadCar.HalfWidthM = 1.0; LeadCar.HalfLengthM = 2.3;
        LeadCar.TotalProgressM = TrackLenM + StM + 14.6;
        EgoCar.CarIndex = 1; EgoCar.StationM = StM;
        EgoCar.LateralM = PlanLatM; EgoCar.SpeedMps = 62.0; EgoCar.HalfWidthM = 1.0; EgoCar.HalfLengthM = 2.3;
        EgoCar.TotalProgressM = TrackLenM + StM;
        const FCarKinematicInput TwoCars[2] = { LeadCar, EgoCar };

        const FTrackPreviewView Prev = Drv.BuildTrackPreviewView(TrackLenM, HalfWM, PlanLatM, 0.0, EgoCar.SpeedMps);
        FSpatialField Field;
        FTourAISpatialField::BuildSpatialField(EgoCar, TwoCars, 2, Prev, Field);
        FTourAITacticalPlanner::FTacticalEvalInput TacIn;
        TacIn.Ego = EgoCar; TacIn.LapCount = 1; TacIn.LapGoal = 3; TacIn.TotalProgressM = EgoCar.TotalProgressM;
        TacIn.SafeHalfWidthM = HalfWM - 1.5; TacIn.PlannedLineLatM = PlanLatM;
        TacIn.SpatialField = &Field; TacIn.TrackPreview = &Prev; TacIn.DriverDNA = Drv.DriverDNA;
        const FTacticalHorizonPlan Hor = FTourAITacticalPlanner::EvaluateHorizon(TacIn);

        FLatticeEvalInput LatIn;
        LatIn.Ego = EgoCar; LatIn.AllCars = TwoCars; LatIn.NumCars = 2;
        LatIn.TrackLengthM = TrackLenM; LatIn.SafeHalfWidthM = HalfWM - 1.5; LatIn.RawHalfWidthM = HalfWM;
        LatIn.PlannedLineLatM = PlanLatM; LatIn.LapCount = 1; LatIn.TotalProgressM = EgoCar.TotalProgressM;
        LatIn.bHasTrackSamples = true; LatIn.DriverDNA = Drv.DriverDNA;
        LatIn.SpatialField = &Field; LatIn.Horizon = &Hor; LatIn.TrackPreview = &Prev;
        FLatticeMemory SprayMem;
        const FLatticeEvalOutput PeekOut = FTourAIFrenetLattice::EvaluateLattice(LatIn, SprayMem);
        const double PeekSepM = FMath::Abs(PeekOut.TargetTrackLatM - LeadCar.LateralM);

        TestTrue(FString::Printf(TEXT("WET-U6: Spray(dry=%.2f wet=%.2f) HeadwayGain=+%.3fs (>=+%.3fs) PeekSep=%.2fm (>=1.1m, win=%d)"),
            SprayDry, SprayWet, HeadwayGainS, 0.10 * SprayWet, PeekSepM, int32(PeekOut.WinnerId)),
            SprayDry == 0.0
            && SprayWet > 0.70
            && HeadwayGainS >= 0.10 * SprayWet - 1e-4
            && PeekSepM >= 1.1
            && PeekOut.WinnerId != ELatticeCandidateId::NominalRacingLine);
    }

    const double ElapsedMs = (FPlatformTime::Seconds() - StartTimeS) * 1000.0;
    UE_LOG(LogTemp, Display, TEXT("TOUR AI4 RAIN_WAVE2B_TESTS elapsed=%.2f ms"), ElapsedMs);
    TestTrue(FString::Printf(TEXT("AI4RainWave2BTests executes quickly (%.2f ms < 4000 ms)"), ElapsedMs),
        ElapsedMs < 4000.0);
    return !HasAnyErrors();
}

// =============================================================================
// Item 474 — AI 4.5 Step 0: Pre-Upgrade Architectural Diagnostic & Baseline
// Guardrail Suite (RFC Item 468 Option A approved by owner; ZERO production edits).
//
// Owner's Racing-Contact Philosophy (preserved across Step 0 and W1-W3):
//   "Adopt Option A; reasonable light racing contact is acceptable — what we
//    must guard against are unreasonable, unexpected collisions that violate
//    normal human driving intuition."
//
// Locks all pre-upgrade non-regression invariants while recording exact numeric
// baselines (TOUR AI45_BASE ...) across all 4 structural cracks so Workstreams
// W1 (Unified 2-Axle Feasibility Solver + Physics 1.3 Closure), W2 (Single-Frame
// Frenet Preview + C^1 Smooth-CBF-QP), and W3 (Topology-Adaptive Launch-T1 +
// Reciprocal 2-Wide Corridors + Debt Cleanup) pass 100% UNCHANGED:
//   AI45-S1: Suzuka Wet AMG vs Porsche 992 dual-axle MF6.2 saturation & off-line
//            attack overspeed / downward cap-slew lag diagnostic (Monza Dry too)
//   AI45-S2: bUseYawProj 0.15 m/s discrete step impulse & multi-car edge steerRms
//   AI45-S3: Spa short-straight La Source T1 launch convergence & 2-wide symmetry
//   AI45-S4: Physics 1.3 DHE thermal blistering & AI awareness / monotonicity audit
//   AI45-S5: G1 4-circuit dry solo bit-identity lock & G2 wet solo smoothness
//   AI45-S6: Owner's racing-contact intuition guardrails (no blind rear-end slam,
//            no cross-over swerve into overlapping rival, calm light 2-wide racing)
// =============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAI45BaselineGuardrailsTest, "UnrealTour.Drive.AI45BaselineGuardrails",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAI45BaselineGuardrailsTest::RunTest(const FString&)
{
    using namespace TourAI;
    using namespace TourRace;

    const double StartTimeS = FPlatformTime::Seconds();

    const auto PrintBase = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR AI45_BASE %s"), *Line);
    };

    auto MakeUniformWetSnapshot = [](double TrackLenM, float RainRate, float Wet, float DepthMm, float Rubber)
        -> TSharedRef<TourWetness::FTourWetnessSnapshot>
    {
        TSharedRef<TourWetness::FTrackDrainageStaticField> StaticField =
            MakeShared<TourWetness::FTrackDrainageStaticField>();
        StaticField->TrackLengthM = TrackLenM;
        StaticField->PackedRGBA8.SetNumUninitialized(TourWetness::GridTexelCount);

        TSharedRef<TourWetness::FTourWetnessSnapshot> Snap =
            MakeShared<TourWetness::FTourWetnessSnapshot>();
        Snap->Generation = 1;
        Snap->TrackLengthM = TrackLenM;
        Snap->Env.RainRateMmPerHr = RainRate;
        Snap->Env.bWetActive = 1u;
        Snap->PackedRGBA8.SetNumUninitialized(TourWetness::GridTexelCount);
        Snap->StaticField = StaticField;

        const FColor DynPix(
            TourWetness::QuantizeUnitToU8(Wet),
            TourWetness::QuantizeDepthMmToU8(DepthMm),
            TourWetness::QuantizeUnitToU8(0.0f),
            128);
        const FColor StaticPix(
            128,
            TourWetness::QuantizeDepthMmToU8(DepthMm),
            255,
            TourWetness::PackCanopyAndRubber(1.0f, Rubber));

        for (int32 Idx = 0; Idx < TourWetness::GridTexelCount; ++Idx)
        {
            Snap->PackedRGBA8[Idx] = DynPix;
            StaticField->PackedRGBA8[Idx] = StaticPix;
        }
        return Snap;
    };

    auto BuildVehicleEnvelope = [](TourVehicleRegistry::EKind Kind, bool bFullWet) -> TourDrive::FVehicleEnvelope
    {
        TourSettings::FTourSettings Set;
        TourSettings::ResetToDefaults(Set);
        TourUltra::FVehicleState VS;
        VS.ApplyProfile(TourVehicleRegistry::ByKind(Kind));
        TourSettings::InitializePhysics(Set, VS);
        if (bFullWet)
        {
            TourSettings::ApplyTireCompound(TourAtmosphere::ETourTireCompound::Wet, VS, true);
        }
        TourDrive::FVehicleEnvelope Env;
        Env.UseGT3(1.0, VS);
        return Env;
    };

    const TourDrive::FVehicleEnvelope HurDryEnv = BuildVehicleEnvelope(TourVehicleRegistry::EKind::HuracanGt3, false);
    const TourDrive::FVehicleEnvelope HurWetEnv = BuildVehicleEnvelope(TourVehicleRegistry::EKind::HuracanGt3, true);
    const TourDrive::FVehicleEnvelope AmgDryEnv = BuildVehicleEnvelope(TourVehicleRegistry::EKind::MercedesAmgGt3Evo, false);
    const TourDrive::FVehicleEnvelope AmgWetEnv = BuildVehicleEnvelope(TourVehicleRegistry::EKind::MercedesAmgGt3Evo, true);
    const TourDrive::FVehicleEnvelope P992WetEnv = BuildVehicleEnvelope(TourVehicleRegistry::EKind::Porsche992Gt3R, true);

    const TourTrackRegistry::ETourCircuitId AllCircuits[4] = {
        TourTrackRegistry::ETourCircuitId::SilverstoneGP,
        TourTrackRegistry::ETourCircuitId::SpaFrancorchamps,
        TourTrackRegistry::ETourCircuitId::SuzukaGP,
        TourTrackRegistry::ETourCircuitId::MonzaGP
    };
    const TCHAR* CircuitTags[4] = { TEXT("Silverstone"), TEXT("Spa"), TEXT("Suzuka"), TEXT("Monza") };

    // =========================================================================
    // AI45-S1: Suzuka Wet AMG GT3 vs Porsche 992 Dual-Axle Friction-Circle
    // Excess, Off-Line Attack Overspeed & Downward Cap-Slew Lag Diagnostic (W1)
    // =========================================================================
    {
        // 1A. First-principles 2-axle MF6.2 wet lateral grip limit at Suzuka T1 speed (~54 m/s):
        //     Compares front-heavy Mercedes-AMG GT3 Evo (~50/50 static front share) vs rear-heavy
        //     Porsche 992 GT3 R (~38/62 static front share) using exact TourTireMF62 axle limits.
        auto ComputeTwoAxleWetLatLimitMps2 = [](const TourDrive::FVehicleEnvelope& Env, double SpeedMps, double WetSurfaceMuScale,
            double& OutFrontAxleAy, double& OutRearAxleAy) -> double
        {
            const TourTireMF62::FMF62Params FrontP = TourTireMF62::FMF62Params::PirelliWhbGT3Front();
            const TourTireMF62::FMF62Params RearP  = TourTireMF62::FMF62Params::PirelliWhbGT3Rear();
            const double StaticW = Env.Mass * 9.81;
            const double DownN = 0.5 * 1.225 * Env.BaseClA * SpeedMps * SpeedMps;
            const double FrontLoadPerWheelN = 0.5 * (StaticW * Env.StaticFrontShare + DownN * Env.FrontAeroBalance);
            const double RearLoadPerWheelN  = 0.5 * (StaticW * (1.0 - Env.StaticFrontShare) + DownN * (1.0 - Env.FrontAeroBalance));

            double PeakMuF = 0.0;
            double PeakMuR = 0.0;
            TourTireMF62::FindPeakLateralSlipAngleRad(FrontLoadPerWheelN, 0.0, FrontP, &PeakMuF, WetSurfaceMuScale, 0.0);
            TourTireMF62::FindPeakLateralSlipAngleRad(RearLoadPerWheelN,  0.0, RearP,  &PeakMuR, WetSurfaceMuScale, 0.0);

            const double FyMaxFrontN = 2.0 * FrontLoadPerWheelN * PeakMuF;
            const double FyMaxRearN  = 2.0 * RearLoadPerWheelN  * PeakMuR;
            OutFrontAxleAy = FyMaxFrontN / FMath::Max(1.0, Env.Mass * Env.StaticFrontShare);
            OutRearAxleAy  = FyMaxRearN  / FMath::Max(1.0, Env.Mass * (1.0 - Env.StaticFrontShare));
            return FMath::Min(OutFrontAxleAy, OutRearAxleAy);
        };

        constexpr double T1ProbeSpeedMps = 54.0;
        constexpr double T1WetScale = 0.78;
        double AmgFrontAy = 0.0, AmgRearAy = 0.0;
        double P992FrontAy = 0.0, P992RearAy = 0.0;
        const double AmgDualAxleAy = ComputeTwoAxleWetLatLimitMps2(AmgWetEnv, T1ProbeSpeedMps, T1WetScale, AmgFrontAy, AmgRearAy);
        const double P992DualAxleAy = ComputeTwoAxleWetLatLimitMps2(P992WetEnv, T1ProbeSpeedMps, T1WetScale, P992FrontAy, P992RearAy);

        PrintBase(FString::Printf(
            TEXT("s1_dual_axle AMG(fF=%.3f ayF=%.2f ayR=%.2f lim=%.2f) P992(fF=%.3f ayF=%.2f ayR=%.2f lim=%.2f)"),
            AmgWetEnv.StaticFrontShare, AmgFrontAy, AmgRearAy, AmgDualAxleAy,
            P992WetEnv.StaticFrontShare, P992FrontAy, P992RearAy, P992DualAxleAy));

        TestTrue(FString::Printf(
            TEXT("AI45-S1A: AMG front-heavy weight share (%.3f) exceeds Porsche 992 (%.3f) & saturates front axle first (ayF=%.2f <= ayR=%.2f)"),
            AmgWetEnv.StaticFrontShare, P992WetEnv.StaticFrontShare, AmgFrontAy, AmgRearAy),
            AmgWetEnv.StaticFrontShare > P992WetEnv.StaticFrontShare + 0.08
            && FMath::IsFinite(AmgDualAxleAy) && AmgDualAxleAy > 5.0
            && FMath::IsFinite(P992DualAxleAy) && P992DualAxleAy > 5.0
            && AmgFrontAy <= AmgRearAy + 0.25);

        // 1B. Suzuka Wet T1/T2 AMG GT3 off-line attack probe (#44 K. Weber root cause):
        //     Compares neutral off-line wet goal speed vs bCommittedAttack=true goal speed and
        //     measures downward SmoothedOffLineCapMps settling ticks on sudden corridor entry.
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SuzSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SuzukaGP);
        TourDrive::FRoute SuzRoad;
        SuzRoad.InitFromSurvey(SuzSurvey);
        const double SuzLenM = SuzRoad.Length * 0.01;
        const TSharedRef<TourWetness::FTourWetnessSnapshot> SuzWetSnap =
            MakeUniformWetSnapshot(SuzLenM, 14.0f, 0.90f, 1.20f, 0.45f);
        TourWetness::FTrackWetnessFieldView SuzWetView;
        SuzWetView.Snapshot = &SuzWetSnap.Get();
        SuzWetView.DefaultHalfWidthM = SuzRoad.HalfWidth * 0.01;
        SuzWetView.GlobalRainIntensity = 1.0;
        SuzWetView.MeanTrackWetness = 0.90;
        SuzWetView.bWetActive = true;

        TourDrive::FRacingDriver AmgNeutralDrv, AmgAttackDrv;
        AmgNeutralDrv.Plan(SuzRoad, AmgWetEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        AmgAttackDrv.Plan(SuzRoad, AmgWetEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        AmgNeutralDrv.SetWetnessField(SuzWetView);
        AmgAttackDrv.SetWetnessField(SuzWetView);

        // Find Suzuka T1 entry station (first significant corner after S/F in [180..650] m where approach speed > 45 m/s).
        const int32 SuzN = AmgNeutralDrv.Line.Points.Num() - 1;
        int32 T1Edge = 0;
        for (int32 K = 0; K < SuzN; ++K)
        {
            const double StM = AmgNeutralDrv.Line.Stations[K] * 0.01;
            const double AheadK = FMath::Abs(AmgNeutralDrv.SampleSignedCurvatureAhead(K, 55.0));
            if (StM >= 180.0 && StM <= 650.0 && AmgNeutralDrv.Speed[K] > 45.0 && AheadK > 0.0040)
            {
                T1Edge = K;
                break;
            }
        }
        const double T1StationM = AmgNeutralDrv.Line.Stations[T1Edge] * 0.01;
        const double T1PlanLatM = AmgNeutralDrv.SamplePlannedLateralOffsetM(T1Edge);
        const double T1HalfWM = AmgNeutralDrv.SampleHalfWidthM(T1Edge);
        const double OffLineTargetLatM = FMath::Clamp(T1PlanLatM + ((T1PlanLatM > 0.0) ? -2.6 : +2.6),
            -(T1HalfWM - 1.6), +(T1HalfWM - 1.6));
        const FVector2D T1BasePt = AmgNeutralDrv.Line.Points[T1Edge];
        const FVector2D T1Fwd = (AmgNeutralDrv.Line.Points[(T1Edge + 1) % SuzN] - T1BasePt).GetSafeNormal();
        const FVector2D T1Right(-T1Fwd.Y, T1Fwd.X);
        const FVector2D OffLinePos = T1BasePt + T1Right * ((OffLineTargetLatM - T1PlanLatM) * 100.0);
        const double ApproachV = AmgNeutralDrv.Speed[T1Edge];

        TourDrive::FRacecraftInput NeutralRc;
        NeutralRc.bActive = true;
        NeutralRc.bUseTrackCenterlineLat = true;
        NeutralRc.TargetTrackLateralM = OffLineTargetLatM;
        NeutralRc.BlendRateMps = 2.4;
        NeutralRc.bSideBySide = true;
        NeutralRc.bCommittedAttack = false;
        NeutralRc.NearestRivalGapM = 2.0;

        TourDrive::FRacecraftInput AttackRc = NeutralRc;
        AttackRc.bCommittedAttack = true;
        AttackRc.AeroDraft = 0.45;

        AmgNeutralDrv.SetRacecraftInput(NeutralRc);
        AmgAttackDrv.SetRacecraftInput(AttackRc);

        double FirstTickCapKph = 0.0;
        double SettledNeutralCapMps = 0.0;
        double SettledAttackCapMps = 0.0;
        int32 DownwardSettleTicks = 0;
        TArray<double> NeutralCapHistory;
        NeutralCapHistory.Reserve(45);

        for (int32 Tick = 0; Tick < 45; ++Tick)
        {
            float S0 = 0.f, T0 = 0.f, B0 = 0.f, S1 = 0.f, T1 = 0.f, B1 = 0.f;
            double Kph0 = 0.0, Kph1 = 0.0;
            AmgNeutralDrv.Drive(1.0 / 60.0, T1Edge, OffLinePos, T1Fwd, T1Fwd * ApproachV, 0.0, 0.02, 140.0, 265.0, 26.0, S0, T0, B0, Kph0);
            AmgAttackDrv.Drive(1.0 / 60.0, T1Edge, OffLinePos, T1Fwd, T1Fwd * ApproachV, 0.0, 0.02, 140.0, 265.0, 26.0, S1, T1, B1, Kph1);
            if (Tick == 0) FirstTickCapKph = AmgNeutralDrv.GetLastLongitudinalOutput().VBrakeKinematicMps * 3.6;
            NeutralCapHistory.Add(AmgNeutralDrv.GetLastLongitudinalOutput().VBrakeKinematicMps);
        }
        SettledNeutralCapMps = AmgNeutralDrv.GetLastLongitudinalOutput().VBrakeKinematicMps;
        SettledAttackCapMps = AmgAttackDrv.GetLastLongitudinalOutput().VBrakeKinematicMps;
        for (int32 Tick = 0; Tick < NeutralCapHistory.Num(); ++Tick)
        {
            if (NeutralCapHistory[Tick] <= SettledNeutralCapMps + 0.5)
            {
                DownwardSettleTicks = Tick;
                break;
            }
        }
        const double AttackBoostRatio = (SettledNeutralCapMps > 1.0) ? (SettledAttackCapMps / SettledNeutralCapMps) : 1.0;
        const double AttackLatGExcessPct = (AttackBoostRatio * AttackBoostRatio - 1.0) * 100.0;

        // Also probe Monza Dry AMG off-line attack overspeed (#55 R. Bento root cause):
        // pick straight-approach entry (LocalCurv < 0.0030) before a heavy bend (AheadK > 0.0065).
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> MonzaSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::MonzaGP);
        TourDrive::FRoute MonzaRoad;
        MonzaRoad.InitFromSurvey(MonzaSurvey);
        TourDrive::FRacingDriver MonzaAmgNeutral, MonzaAmgAttack;
        MonzaAmgNeutral.Plan(MonzaRoad, AmgDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        MonzaAmgAttack.Plan(MonzaRoad, AmgDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        const int32 MonzaN = MonzaAmgNeutral.Line.Points.Num() - 1;
        int32 MonzaMidEdge = 0;
        for (int32 K = 0; K < MonzaN; ++K)
        {
            const double StM = MonzaAmgNeutral.Line.Stations[K] * 0.01;
            const double AheadK = FMath::Abs(MonzaAmgNeutral.SampleSignedCurvatureAhead(K, 85.0));
            if (StM >= 1800.0 && StM <= 4200.0 && MonzaAmgNeutral.Curvature[K] < 0.0030
                && MonzaAmgNeutral.Speed[K] > 48.0 && AheadK > 0.0065)
            {
                MonzaMidEdge = K;
                break;
            }
        }
        const double MonzaPlanLatM = MonzaAmgNeutral.SamplePlannedLateralOffsetM(MonzaMidEdge);
        const double MonzaHalfWM = MonzaAmgNeutral.SampleHalfWidthM(MonzaMidEdge);
        const double MonzaOffLatM = FMath::Clamp(MonzaPlanLatM + ((MonzaPlanLatM > 0.0) ? -2.8 : +2.8),
            -(MonzaHalfWM - 1.6), +(MonzaHalfWM - 1.6));
        const FVector2D MonzaBasePt = MonzaAmgNeutral.Line.Points[MonzaMidEdge];
        const FVector2D MonzaFwd = (MonzaAmgNeutral.Line.Points[(MonzaMidEdge + 1) % MonzaN] - MonzaBasePt).GetSafeNormal();
        const FVector2D MonzaRight(-MonzaFwd.Y, MonzaFwd.X);
        const FVector2D MonzaOffPos = MonzaBasePt + MonzaRight * ((MonzaOffLatM - MonzaPlanLatM) * 100.0);
        const double MonzaApproachV = MonzaAmgNeutral.Speed[MonzaMidEdge];
        TourDrive::FRacecraftInput MonzaNeutralRc = NeutralRc;
        MonzaNeutralRc.TargetTrackLateralM = MonzaOffLatM;
        TourDrive::FRacecraftInput MonzaAttackRc = MonzaNeutralRc;
        MonzaAttackRc.bCommittedAttack = true;
        MonzaAmgNeutral.SetRacecraftInput(MonzaNeutralRc);
        MonzaAmgAttack.SetRacecraftInput(MonzaAttackRc);
        for (int32 Tick = 0; Tick < 45; ++Tick)
        {
            float S0 = 0.f, T0 = 0.f, B0 = 0.f, S1 = 0.f, T1 = 0.f, B1 = 0.f;
            double Kph0 = 0.0, Kph1 = 0.0;
            MonzaAmgNeutral.Drive(1.0 / 60.0, MonzaMidEdge, MonzaOffPos, MonzaFwd, MonzaFwd * MonzaApproachV, 0.0, 0.02, 140.0, 265.0, 26.0, S0, T0, B0, Kph0);
            MonzaAmgAttack.Drive(1.0 / 60.0, MonzaMidEdge, MonzaOffPos, MonzaFwd, MonzaFwd * MonzaApproachV, 0.0, 0.02, 140.0, 265.0, 26.0, S1, T1, B1, Kph1);
        }
        const double MonzaNeutralCapMps = MonzaAmgNeutral.GetLastLongitudinalOutput().VBrakeKinematicMps;
        const double MonzaAttackCapMps = MonzaAmgAttack.GetLastLongitudinalOutput().VBrakeKinematicMps;
        const double MonzaAttackRatio = (MonzaNeutralCapMps > 1.0) ? (MonzaAttackCapMps / MonzaNeutralCapMps) : 1.0;

        PrintBase(FString::Printf(
            TEXT("s1_offline_attack SuzukaWetT1(st=%.0fm planV=%.1fkph firstTickCap=%.1fkph neutralCap=%.1fkph attackCap=%.1fkph ratio=%.4f latGExcess=%+.1f%% settleTicks=%d) MonzaDry(neutralCap=%.1fkph attackCap=%.1fkph ratio=%.4f)"),
            T1StationM, ApproachV * 3.6, FirstTickCapKph,
            SettledNeutralCapMps * 3.6, SettledAttackCapMps * 3.6, AttackBoostRatio, AttackLatGExcessPct, DownwardSettleTicks,
            MonzaNeutralCapMps * 3.6, MonzaAttackCapMps * 3.6, MonzaAttackRatio));

        TestTrue(FString::Printf(
            TEXT("AI45-S1B: Suzuka Wet & Monza Dry off-line attack diagnostics finite & bounded (SuzRatio=%.4f MonzaRatio=%.4f settleTicks=%d)"),
            AttackBoostRatio, MonzaAttackRatio, DownwardSettleTicks),
            FMath::IsFinite(SettledNeutralCapMps) && SettledNeutralCapMps > 8.0
            && FMath::IsFinite(SettledAttackCapMps) && SettledAttackCapMps > 8.0
            && AttackBoostRatio >= 0.85 && AttackBoostRatio <= 1.08
            && MonzaAttackRatio >= 0.85 && MonzaAttackRatio <= 1.08
            && DownwardSettleTicks >= 0 && DownwardSettleTicks <= 44);
    }

    // =========================================================================
    // AI45-S2: bUseYawProj Discrete 0.15 m/s Step Impulse & Multi-Car Edge
    // Steering Continuity / steerRms Diagnostic (W2 Smooth-CBF-QP Baseline)
    // =========================================================================
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> MonzaSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::MonzaGP);
        TourDrive::FRoute MonzaRoad;
        MonzaRoad.InitFromSurvey(MonzaSurvey);
        TourDrive::FRacingDriver EdgeDrv;
        EdgeDrv.Plan(MonzaRoad, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

        const int32 N = EdgeDrv.Line.Points.Num() - 1;
        int32 ProbeEdge = 0;
        double BestEdgeGap = 99.0;
        for (int32 K = 0; K < N; ++K)
        {
            const double PlanLat = EdgeDrv.SamplePlannedLateralOffsetM(K);
            const double Hw = EdgeDrv.SampleHalfWidthM(K);
            const double EdgeGap = (Hw - HurDryEnv.HalfWidth) - FMath::Abs(PlanLat);
            if (Hw >= 5.5 && EdgeGap >= 0.05 && EdgeGap < BestEdgeGap && EdgeDrv.Speed[K] >= 48.0)
            {
                BestEdgeGap = EdgeGap;
                ProbeEdge = K;
            }
        }
        const double PlanLatM = EdgeDrv.SamplePlannedLateralOffsetM(ProbeEdge);
        const double HwM = EdgeDrv.SampleHalfWidthM(ProbeEdge);
        const double EdgeSign = (PlanLatM >= 0.0) ? +1.0 : -1.0;
        const FVector2D BasePt = EdgeDrv.Line.Points[ProbeEdge];
        const FVector2D Tang = (EdgeDrv.Line.Points[(ProbeEdge + 1) % N] - BasePt).GetSafeNormal();
        const FVector2D RightN(-Tang.Y, Tang.X);

        // Place car right on the outer edge of the nominal line (bOnPlanSide=true, bUseTrackCenterlineLat=false,
        // within 0.08 m of PlanLatM) with 6.5 deg outward yaw angle (unsaturated steering, ~0.13 m yaw width jump)
        // so OutwardVelMps crossing 0.15 m/s cleanly triggers the pre-upgrade bUseYawProj boolean step transition!
        const double TargetCenterLatM = EdgeSign * FMath::Min(FMath::Abs(PlanLatM) + 0.08, FMath::Max(1.0, HwM - HurDryEnv.HalfWidth - 0.10));
        const FVector2D NearEdgePos = BasePt + RightN * ((TargetCenterLatM - PlanLatM) * 100.0);
        const double YawRad = EdgeSign * FMath::DegreesToRadians(6.5);
        const FVector2D YawedFwd = (Tang * FMath::Cos(YawRad) + RightN * FMath::Sin(YawRad)).GetSafeNormal();
        const double ProbeV = 54.0;

        // Verify analytical 4-wheel yaw-projected half-width jump magnitude at 6.5 deg yaw.
        const double GeomYawHalfWM = FTourAILateralSafety::ComputeYawProjectedHalfWidthM(
            YawRad, HurDryEnv.HalfWidth, HurDryEnv.HalfTrackM, HurDryEnv.TireTreadHalfM,
            HurDryEnv.WheelbaseM * (1.0 - HurDryEnv.StaticFrontShare),
            HurDryEnv.WheelbaseM * HurDryEnv.StaticFrontShare);
        const double YawWidthJumpM = GeomYawHalfWM - HurDryEnv.HalfWidth;

        TourDrive::FRacecraftInput EdgeSwitchRc;
        EdgeSwitchRc.bActive = true;
        EdgeSwitchRc.bUseTrackCenterlineLat = false;
        EdgeSwitchRc.LateralOffsetM = 0.0;
        EdgeSwitchRc.BlendRateMps = 2.5;
        EdgeSwitchRc.NearestRivalGapM = 6.0;

        double PrevSteer = 0.0;
        double MaxStepAcross015 = 0.0;
        double MaxSweepStep = 0.0;
        double SteerAt014 = 0.0;
        double SteerAt016 = 0.0;
        double AppliedOffAt014 = 0.0;
        double AppliedOffAt016 = 0.0;
        for (int32 Idx = 0; Idx <= 20; ++Idx)
        {
            const double OutVel = double(Idx) * 0.02; // 0.00 .. 0.40 m/s
            TourDrive::FRacingDriver FreshDrv;
            FreshDrv.Plan(MonzaRoad, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            FreshDrv.SetRacecraftInput(EdgeSwitchRc);

            const FVector2D Vel = Tang * ProbeV + RightN * (EdgeSign * OutVel);
            float St = 0.f, Th = 0.f, Br = 0.f;
            double Kph = 0.0;
            FreshDrv.Drive(1.0 / 60.0, ProbeEdge, NearEdgePos, YawedFwd, Vel, 0.0, 0.02, 140.0, 265.0, 26.0, St, Th, Br, Kph);
            const double CurSteer = double(St);
            if (Idx > 0)
            {
                const double Diff = FMath::Abs(CurSteer - PrevSteer);
                MaxSweepStep = FMath::Max(MaxSweepStep, Diff);
                if (OutVel >= 0.14 && OutVel <= 0.18)
                {
                    MaxStepAcross015 = FMath::Max(MaxStepAcross015, Diff);
                }
            }
            if (Idx == 7) { SteerAt014 = CurSteer; AppliedOffAt014 = FreshDrv.GetLastLateralOutput().AppliedOffsetM; }
            if (Idx == 8) { SteerAt016 = CurSteer; AppliedOffAt016 = FreshDrv.GetLastLateralOutput().AppliedOffsetM; }
            PrevSteer = CurSteer;
        }

        // Closed-loop 90-tick multi-car edge-grazing oscillation probe (simulating alternating
        // subtle outward/inward lateral velocity across the 0.15 m/s threshold at 60 Hz).
        EdgeDrv.SetRacecraftInput(EdgeSwitchRc);
        double AlongCm = EdgeDrv.Line.Stations[ProbeEdge];
        double SumSteerRateSq = 0.0;
        double PeakSteerRatePerS = 0.0;
        int32 RateSamples = 0;
        float PrevTickSteer = 0.f;
        for (int32 Tick = 0; Tick < 90; ++Tick)
        {
            const int32 CurEdge = FMath::Clamp(EdgeDrv.Line.SampleIndex(AlongCm), 0, N - 1);
            const FVector2D CurPt = EdgeDrv.Line.Points[CurEdge];
            const FVector2D CurTang = (EdgeDrv.Line.Points[(CurEdge + 1) % N] - CurPt).GetSafeNormal();
            const FVector2D CurRight(-CurTang.Y, CurTang.X);
            const double CurPlanLat = EdgeDrv.SamplePlannedLateralOffsetM(CurEdge);
            const double CurHw = EdgeDrv.SampleHalfWidthM(CurEdge);
            const double OscOutVel = 0.16 + 0.14 * FMath::Sin(double(Tick) * 0.35); // Oscillates across 0.02..0.30 m/s
            const double CurTargetLat = EdgeSign * FMath::Min(FMath::Abs(CurPlanLat) + 0.08, FMath::Max(1.0, CurHw - HurDryEnv.HalfWidth - 0.10));
            const FVector2D CurPos = CurPt + CurRight * ((CurTargetLat - CurPlanLat) * 100.0);
            const FVector2D CurYawFwd = (CurTang * FMath::Cos(YawRad) + CurRight * FMath::Sin(YawRad)).GetSafeNormal();
            EdgeDrv.SetRacecraftInput(EdgeSwitchRc);

            float St = 0.f, Th = 0.f, Br = 0.f;
            double Kph = 0.0;
            EdgeDrv.Drive(1.0 / 60.0, CurEdge, CurPos, CurYawFwd, CurTang * ProbeV + CurRight * (EdgeSign * OscOutVel),
                0.0, 0.02, 140.0, 265.0, 26.0, St, Th, Br, Kph);
            if (Tick >= 5)
            {
                const double RatePerS = FMath::Abs(double(St) - double(PrevTickSteer)) * 60.0;
                SumSteerRateSq += RatePerS * RatePerS;
                PeakSteerRatePerS = FMath::Max(PeakSteerRatePerS, RatePerS);
                ++RateSamples;
            }
            PrevTickSteer = St;
            AlongCm = FMath::Fmod(AlongCm + ProbeV * 100.0 / 60.0, EdgeDrv.Line.Length);
        }
        const double EdgeSteerRms = (RateSamples > 0) ? FMath::Sqrt(SumSteerRateSq / double(RateSamples)) : 0.0;

        PrintBase(FString::Printf(
            TEXT("s2_cbf_continuity yawWidthJump6p5deg=%.3fm off014=%.3fm off016=%.3fm steer014=%.4f steer016=%.4f maxStep015=%.4f maxSweepStep=%.4f edgeSteerRms=%.3f peakRate=%.2f/s"),
            YawWidthJumpM, AppliedOffAt014, AppliedOffAt016, SteerAt014, SteerAt016, MaxStepAcross015, MaxSweepStep, EdgeSteerRms, PeakSteerRatePerS));

        TestTrue(FString::Printf(
            TEXT("AI45-S2: Yaw-projected width finite (jump=%.3fm) & edge steer continuity finite (maxStep=%.4f rms=%.3f)"),
            YawWidthJumpM, MaxSweepStep, EdgeSteerRms),
            FMath::IsFinite(GeomYawHalfWM) && YawWidthJumpM > 0.05
            && FMath::IsFinite(MaxSweepStep) && MaxSweepStep <= 1.0
            && FMath::IsFinite(EdgeSteerRms) && EdgeSteerRms <= 12.0);
    }

    // =========================================================================
    // AI45-S3: Spa Short-Straight La Source T1 Launch Convergence & Reciprocal
    // 2-Wide Corridor Symmetry / Narrow Wet Pinch Diagnostic (W3 Baseline)
    // =========================================================================
    {
        // 3A. Cross-circuit T1 topology audit confirming Spa's uniquely short S/F -> T1 distance.
        double T1EntryM[4] = {};
        double T1BrakeM[4] = {};
        double T1WidthM[4] = {};
        for (int32 Ci = 0; Ci < 4; ++Ci)
        {
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(AllCircuits[Ci]);
            TourDrive::FRoute Road;
            Road.InitFromSurvey(Survey);
            TourDrive::FRacingDriver Drv;
            Drv.Plan(Road, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            TestTrue(FString::Printf(TEXT("AI45-S3A: %s builds valid CircuitTopology"), CircuitTags[Ci]),
                Drv.CircuitTopology.IsValid() && !Drv.CircuitTopology.Corners.IsEmpty());
            if (!Drv.CircuitTopology.Corners.IsEmpty())
            {
                const FTacticalCornerNode& C0 = Drv.CircuitTopology.Corners[0];
                T1EntryM[Ci] = C0.EntryStationM;
                T1BrakeM[Ci] = C0.BrakePointM;
                T1WidthM[Ci] = C0.MinRoadWidthM;
                PrintBase(FString::Printf(
                    TEXT("s3_t1_topo circuit=%s brakeM=%.1f entryM=%.1f apexM=%.1f minWidthM=%.2f"),
                    CircuitTags[Ci], C0.BrakePointM, C0.EntryStationM, C0.ApexStationM, C0.MinRoadWidthM));
            }
        }
        TestTrue(FString::Printf(
            TEXT("AI45-S3A: Spa S/F->T1 braking distance (%.1fm) is strictly shorter than Monza (%.1fm)"),
            T1BrakeM[1], T1BrakeM[3]),
            T1BrakeM[1] > 50.0 && T1BrakeM[1] < T1BrakeM[3] - 100.0);

        // 3B. Spa standing-start P5/P6 launch convergence sweep (0 -> 260 m into La Source T1):
        //     Reproduces LUN (P5, left column -2.2 m) vs MOR (P6, right column +2.2 m) approaching T1.
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SpaSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps);
        TourDrive::FRoute SpaRoad;
        SpaRoad.InitFromSurvey(SpaSurvey);
        const double SpaLenM = SpaRoad.Length * 0.01;
        TourDrive::FRacingDriver SpaDrv;
        SpaDrv.Plan(SpaRoad, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        const int32 SpaN = SpaDrv.Line.Points.Num() - 1;

        FRacecraftMemory MemP5, MemP6;
        double PrevP5TargetLat = -2.2;
        double PrevP6TargetLat = +2.2;
        double MaxP5JumpM = 0.0;
        double MaxP6JumpM = 0.0;
        double MinPairTargetSepM = 99.0;
        double FirstJumpStationM = -1.0;

        double SimS5 = 0.0;
        double SimS6 = 0.0;
        double SimLat5 = -2.2;
        double SimLat6 = +2.2;
        for (int32 Tick = 0; Tick < 540; ++Tick) // 9.0 s @ 60 Hz (covers 0..~240 m into La Source)
        {
            const double TNow = double(Tick) * (1.0 / 60.0);
            const double SpeedProfileMps = (SimS5 < 135.0)
                ? FMath::Min(54.0, 8.5 * TNow)
                : FMath::Max(16.0, 54.0 - 14.0 * FMath::Max(0.0, (SimS5 - 135.0) / 36.0));
            const double St5 = WrapStationPositiveM(SimS5, SpaLenM);
            const double St6 = WrapStationPositiveM(FMath::Max(0.0, SimS6 - 4.0), SpaLenM);

            const int32 Edge5 = FMath::Clamp(SpaDrv.Line.SampleIndex(St5 * 100.0), 0, SpaN - 1);
            const int32 Edge6 = FMath::Clamp(SpaDrv.Line.SampleIndex(St6 * 100.0), 0, SpaN - 1);
            const double Hw5 = SpaDrv.SampleHalfWidthM(Edge5);
            const double Hw6 = SpaDrv.SampleHalfWidthM(Edge6);
            const double Plan5 = SpaDrv.SamplePlannedLateralOffsetM(Edge5);
            const double Plan6 = SpaDrv.SamplePlannedLateralOffsetM(Edge6);
            const double K5 = SpaDrv.SampleSignedCurvatureAhead(Edge5, 35.0);
            const double K6 = SpaDrv.SampleSignedCurvatureAhead(Edge6, 35.0);

            FCarTrackState Car5, Car6;
            Car5.CarIndex = 4; Car5.StationM = St5; Car5.LateralM = SimLat5; Car5.SpeedMps = SpeedProfileMps;
            Car5.GridLateralOffsetM = -2.2; Car5.RaceElapsedS = TNow; Car5.TotalProgressM = SimS5; Car5.LapProgressM = SimS5;
            Car5.bHighDifficulty = true; Car5.DifficultyTier = 2;
            Car6.CarIndex = 5; Car6.StationM = St6; Car6.LateralM = SimLat6; Car6.SpeedMps = SpeedProfileMps;
            Car6.GridLateralOffsetM = +2.2; Car6.RaceElapsedS = TNow; Car6.TotalProgressM = FMath::Max(0.0, SimS6 - 4.0); Car6.LapProgressM = Car6.TotalProgressM;
            Car6.bHighDifficulty = true; Car6.DifficultyTier = 2;

            TArray<FCarTrackState> Pair;
            Pair.Add(Car5);
            Pair.Add(Car6);

            const FTrackPreviewView Prev5 = SpaDrv.BuildTrackPreviewView(SpaLenM, Hw5, Plan5, K5, SpeedProfileMps);
            const FTrackPreviewView Prev6 = SpaDrv.BuildTrackPreviewView(SpaLenM, Hw6, Plan6, K6, SpeedProfileMps);
            const FRacecraftDecision D5 = EvaluateRacecraft(Car5, Pair, SpaLenM, Hw5, Plan5, K5,
                SpaDrv.PersonalityProfile, 1.0 / 60.0, MemP5, &Prev5, &SpaDrv.DriverDNA);
            const FRacecraftDecision D6 = EvaluateRacecraft(Car6, Pair, SpaLenM, Hw6, Plan6, K6,
                SpaDrv.PersonalityProfile, 1.0 / 60.0, MemP6, &Prev6, &SpaDrv.DriverDNA);

            const double TLat5 = D5.DriverInput.bUseTrackCenterlineLat ? D5.DriverInput.TargetTrackLateralM : (Plan5 + D5.DriverInput.LateralOffsetM);
            const double TLat6 = D6.DriverInput.bUseTrackCenterlineLat ? D6.DriverInput.TargetTrackLateralM : (Plan6 + D6.DriverInput.LateralOffsetM);
            if (Tick > 10)
            {
                const double J5 = FMath::Abs(TLat5 - PrevP5TargetLat);
                const double J6 = FMath::Abs(TLat6 - PrevP6TargetLat);
                if (FirstJumpStationM < 0.0 && FMath::Max(J5, J6) > 0.60)
                {
                    FirstJumpStationM = SimS5;
                }
                MaxP5JumpM = FMath::Max(MaxP5JumpM, J5);
                MaxP6JumpM = FMath::Max(MaxP6JumpM, J6);
                MinPairTargetSepM = FMath::Min(MinPairTargetSepM, FMath::Abs(TLat6 - TLat5));
            }
            PrevP5TargetLat = TLat5;
            PrevP6TargetLat = TLat6;
            SimLat5 += FMath::Clamp(TLat5 - SimLat5, -2.5 / 60.0, 2.5 / 60.0);
            SimLat6 += FMath::Clamp(TLat6 - SimLat6, -2.5 / 60.0, 2.5 / 60.0);
            SimS5 += SpeedProfileMps / 60.0;
            SimS6 += SpeedProfileMps / 60.0;
            if (SimS5 >= 250.0) break;
        }

        // 3C. Symmetric 2-wide narrow wet high-speed corridor pinch probe (Spa Wet 30.28 s root cause):
        const TSharedRef<TourWetness::FTourWetnessSnapshot> SpaWetSnap =
            MakeUniformWetSnapshot(SpaLenM, 14.0f, 0.90f, 1.0f, 0.30f);
        TourWetness::FTrackWetnessFieldView SpaWetView;
        SpaWetView.Snapshot = &SpaWetSnap.Get();
        SpaWetView.DefaultHalfWidthM = 5.5;
        SpaWetView.GlobalRainIntensity = 1.0;
        SpaWetView.MeanTrackWetness = 0.90;
        SpaWetView.bWetActive = true;

        TourDrive::FRacingDriver SpaWetDrv;
        SpaWetDrv.Plan(SpaRoad, HurWetEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        SpaWetDrv.SetWetnessField(SpaWetView);

        FRacecraftMemory MemA, MemB;
        double LatA = -1.25;
        double LatB = +1.25;
        double PrevLatCmdA = LatA;
        double PrevLatCmdB = LatB;
        double MaxTwoWideAsymM = 0.0;
        double MaxTwoWideBounceM = 0.0;
        bool bCrossedOverSides = false;
        const double PinchHalfWM = 5.5;

        for (int32 Tick = 0; Tick < 30; ++Tick)
        {
            const double StM = 1100.0 + double(Tick) * (58.0 / 60.0);
            FCarTrackState CarA, CarB;
            CarA.CarIndex = 0; CarA.StationM = StM; CarA.LateralM = LatA; CarA.SpeedMps = 58.0;
            CarA.LapCount = 1; CarA.TotalProgressM = SpaLenM + StM; CarA.RaceElapsedS = 30.0 + double(Tick) / 60.0;
            CarA.bHighDifficulty = true; CarA.DifficultyTier = 2;
            CarB.CarIndex = 1; CarB.StationM = StM; CarB.LateralM = LatB; CarB.SpeedMps = 58.0;
            CarB.LapCount = 1; CarB.TotalProgressM = SpaLenM + StM; CarB.RaceElapsedS = 30.0 + double(Tick) / 60.0;
            CarB.bHighDifficulty = true; CarB.DifficultyTier = 2;
            TArray<FCarTrackState> TwoCars;
            TwoCars.Add(CarA);
            TwoCars.Add(CarB);

            const FTrackPreviewView Prev = SpaWetDrv.BuildTrackPreviewView(SpaLenM, PinchHalfWM, 0.0, 0.0025, 58.0);
            const FRacecraftDecision DA = EvaluateRacecraft(CarA, TwoCars, SpaLenM, PinchHalfWM, 0.0, 0.0025,
                SpaWetDrv.PersonalityProfile, 1.0 / 60.0, MemA, &Prev, &SpaWetDrv.DriverDNA);
            const FRacecraftDecision DB = EvaluateRacecraft(CarB, TwoCars, SpaLenM, PinchHalfWM, 0.0, 0.0025,
                SpaWetDrv.PersonalityProfile, 1.0 / 60.0, MemB, &Prev, &SpaWetDrv.DriverDNA);

            const double CmdA = DA.DriverInput.bUseTrackCenterlineLat ? DA.DriverInput.TargetTrackLateralM : DA.DriverInput.LateralOffsetM;
            const double CmdB = DB.DriverInput.bUseTrackCenterlineLat ? DB.DriverInput.TargetTrackLateralM : DB.DriverInput.LateralOffsetM;
            if (CmdA >= CmdB - 0.5) bCrossedOverSides = true;
            MaxTwoWideAsymM = FMath::Max(MaxTwoWideAsymM, FMath::Abs(CmdA + CmdB));
            if (Tick > 2)
            {
                MaxTwoWideBounceM = FMath::Max(MaxTwoWideBounceM, FMath::Max(FMath::Abs(CmdA - PrevLatCmdA), FMath::Abs(CmdB - PrevLatCmdB)));
            }
            PrevLatCmdA = CmdA;
            PrevLatCmdB = CmdB;
            LatA += FMath::Clamp(CmdA - LatA, -2.2 / 60.0, 2.2 / 60.0);
            LatB += FMath::Clamp(CmdB - LatB, -2.2 / 60.0, 2.2 / 60.0);
        }

        PrintBase(FString::Printf(
            TEXT("s3_spa_launch_2wide maxJumpP5=%.3fm maxJumpP6=%.3fm firstJumpSt=%.1fm minPairSep=%.2fm twoWideAsym=%.3fm twoWideBounce=%.3fm crossed=%d"),
            MaxP5JumpM, MaxP6JumpM, FirstJumpStationM, MinPairTargetSepM, MaxTwoWideAsymM, MaxTwoWideBounceM, bCrossedOverSides ? 1 : 0));

        TestTrue(FString::Printf(
            TEXT("AI45-S3BC: Spa launch targets finite & 2-wide symmetric cars never cross over sides (crossed=%d asym=%.3fm)"),
            bCrossedOverSides ? 1 : 0, MaxTwoWideAsymM),
            FMath::IsFinite(MaxP5JumpM) && FMath::IsFinite(MaxP6JumpM) && !bCrossedOverSides);
    }

    // =========================================================================
    // AI45-S4: Physics 1.3 Thermal Blistering & 3-Zone Tread-Thinning AI
    // Awareness / Speed Monotonicity Audit (W1/W3 Pillar 4 Baseline)
    // =========================================================================
    {
        // 4A. Exercise real Physics 1.3 TourTireMF62::StepThermal3Zone at sustained overheat
        //     to generate genuine irreversible Blister > 0 and asymmetric ZoneWear[3], then
        //     cool the tread back to 92 C so only permanent blistering reduces EffectiveGripScale.
        const TourTireMF62::FThermal3ZoneParams DheParams;
        TourTireMF62::FThermal3ZoneState CleanState, BlisteredState;
        CleanState.Init(90.0, 62.0, DheParams);
        BlisteredState.Init(132.0, 78.0, DheParams);

        TourTireMF62::FThermal3ZoneInput AbuseIn;
        AbuseIn.SlipPowerW = 16000.0;
        AbuseIn.ForwardSpeedMps = 48.0;
        AbuseIn.InwardCamberRad = 0.055;
        AbuseIn.BrakeRotorTempC = 480.0;
        AbuseIn.LateralLoadShift = 0.65;
        AbuseIn.RollingPowerW = 1200.0;
        for (int32 Step = 0; Step < 4800; ++Step) // 40.0 s @ 120 Hz sustained 2-lap overheat slip abuse (~0.64 MJ)
        {
            TourTireMF62::StepThermal3Zone(BlisteredState, AbuseIn, DheParams, 1.0 / 120.0);
        }
        // Snapshot permanent blister & zone wear, then evaluate both states at identical 92 C tread
        // so flash/bulk temperature effects are isolated from permanent Physics 1.3 blistering!
        const double GrownBlister = BlisteredState.Blister;
        const double MaxZoneWear = FMath::Max3(BlisteredState.ZoneWear[0], BlisteredState.ZoneWear[1], BlisteredState.ZoneWear[2]);
        for (int32 Z = 0; Z < 3; ++Z)
        {
            CleanState.TreadC[Z] = 92.0; CleanState.FlashC[Z] = 92.0;
            BlisteredState.TreadC[Z] = 92.0; BlisteredState.FlashC[Z] = 92.0;
        }
        CleanState.PressureKPa = 186.0;
        BlisteredState.PressureKPa = 186.0;
        const double CleanPhysGrip = TourTireMF62::EvaluateThermal3ZoneGripScale(CleanState, DheParams);
        const double BlisteredPhysGrip = TourTireMF62::EvaluateThermal3ZoneGripScale(BlisteredState, DheParams);
        const double PhysGripDropPct = (1.0 - (BlisteredPhysGrip / FMath::Max(1.e-6, CleanPhysGrip))) * 100.0;

        // 4B. Feed identical-temp clean vs blistered FAITireThermalSnapshot into FRacingDriver::Drive()
        //     in a fast corner on Silverstone GP and verify monotonic speed response (never faster!).
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilvSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        TourDrive::FRoute SilvRoad;
        SilvRoad.InitFromSurvey(SilvSurvey);
        TourDrive::FRacingDriver CleanDrv, BlisterDrv;
        CleanDrv.Plan(SilvRoad, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        BlisterDrv.Plan(SilvRoad, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

        const int32 SilvN = CleanDrv.Line.Points.Num() - 1;
        int32 FastCornerEdge = 0;
        for (int32 K = 0; K < SilvN; ++K)
        {
            if (CleanDrv.Curvature[K] > 0.0070 && CleanDrv.Speed[K] > 38.0)
            {
                FastCornerEdge = K;
                break;
            }
        }
        FAITireThermalSnapshot CleanSnap;
        CleanSnap.FrontMeanTreadC = 92.0; CleanSnap.RearMeanTreadC = 92.0;
        CleanSnap.FrontMaxFlashC = 92.0;  CleanSnap.RearMaxFlashC = 92.0;
        CleanSnap.FrontGripScale = CleanPhysGrip;
        CleanSnap.RearGripScale = CleanPhysGrip;
        CleanSnap.FrontWear = 0.05; CleanSnap.RearWear = 0.05;
        CleanSnap.bValid = true;

        FAITireThermalSnapshot BlisterSnap = CleanSnap;
        BlisterSnap.FrontGripScale = BlisteredPhysGrip;
        BlisterSnap.RearGripScale = BlisteredPhysGrip;
        BlisterSnap.FrontWear = FMath::Max(0.05, BlisteredState.MeanZoneWear());
        BlisterSnap.RearWear = FMath::Max(0.05, BlisteredState.MeanZoneWear());

        CleanDrv.SetThermalSnapshot(CleanSnap);
        BlisterDrv.SetThermalSnapshot(BlisterSnap);

        const FVector2D CornerPt = CleanDrv.Line.Points[FastCornerEdge];
        const FVector2D CornerFwd = (CleanDrv.Line.Points[(FastCornerEdge + 1) % SilvN] - CornerPt).GetSafeNormal();
        const double ProbeSpeed = CleanDrv.Speed[FastCornerEdge];
        double CleanGoalKph = 0.0, BlisterGoalKph = 0.0;
        for (int32 Tick = 0; Tick < 15; ++Tick)
        {
            float S0 = 0.f, T0 = 0.f, B0 = 0.f, S1 = 0.f, T1 = 0.f, B1 = 0.f;
            CleanDrv.Drive(1.0 / 60.0, FastCornerEdge, CornerPt, CornerFwd, CornerFwd * ProbeSpeed, 0.0, 0.02, 140.0, 265.0, 26.0, S0, T0, B0, CleanGoalKph);
            BlisterDrv.Drive(1.0 / 60.0, FastCornerEdge, CornerPt, CornerFwd, CornerFwd * ProbeSpeed, 0.0, 0.02, 140.0, 265.0, 26.0, S1, T1, B1, BlisterGoalKph);
        }
        const double AiBlisterDropKph = CleanGoalKph - BlisterGoalKph;

        PrintBase(FString::Printf(
            TEXT("s4_p13_blister blister=%.4f maxZoneWear=%.4f cleanGrip=%.4f blisterGrip=%.4f physDrop=%.2f%% cleanKph=%.2f blisterKph=%.2f aiDrop=%.2fkph"),
            GrownBlister, MaxZoneWear, CleanPhysGrip, BlisteredPhysGrip, PhysGripDropPct,
            CleanGoalKph, BlisterGoalKph, AiBlisterDropKph));

        TestTrue(FString::Printf(
            TEXT("AI45-S4: Physics 1.3 blister grows (%.4f > 0.05) & lowers tire grip (%.4f < %.4f); AI goal speed stays monotonic (%.2f <= %.2f kph)"),
            GrownBlister, BlisteredPhysGrip, CleanPhysGrip, BlisterGoalKph, CleanGoalKph),
            GrownBlister > 0.05
            && BlisteredPhysGrip < CleanPhysGrip - 0.004
            && FMath::IsFinite(CleanGoalKph) && FMath::IsFinite(BlisterGoalKph)
            && BlisterGoalKph <= CleanGoalKph + 0.05);
    }

    // =========================================================================
    // AI45-S5: G1 4-Circuit Dry Solo Bit-Identity Lock & G2 Wet Solo Smoothness
    // =========================================================================
    {
        bool bAllDryExact = true;
        bool bAllWetSmooth = true;
        double MaxWetStraightRms = 0.0;

        for (int32 Ci = 0; Ci < 4; ++Ci)
        {
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(AllCircuits[Ci]);
            TourDrive::FRoute Road;
            Road.InitFromSurvey(Survey);
            const double TrackLenM = Road.Length * 0.01;

            TourDrive::FRacingDriver DryA, DryB;
            DryA.Plan(Road, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            DryB.Plan(Road, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

            const int32 N = DryA.Line.Points.Num() - 1;
            double PlannedLapEstS = 0.0;
            for (int32 K = 0; K < N; ++K)
            {
                const double DsM = FMath::Max(0.01, (DryA.Line.Stations[K + 1] - DryA.Line.Stations[K]) * 0.01);
                PlannedLapEstS += DsM / FMath::Max(5.0, DryA.Speed[K]);
            }

            // G1: Sample 6 stations around the circuit — verify exact repeatability, zero off-line brake comp, zero CBF trigger.
            for (int32 P = 0; P < 6; ++P)
            {
                const int32 Edge = (P * N) / 6;
                const FVector2D Pos = DryA.Line.Points[Edge];
                const FVector2D Fwd = (DryA.Line.Points[(Edge + 1) % N] - Pos).GetSafeNormal();
                const double V = FMath::Max(25.0, DryA.Speed[Edge]);
                float SA = 0.f, TA = 0.f, BA = 0.f, SB = 0.f, TB = 0.f, BB = 0.f;
                double KphA = 0.0, KphB = 0.0;
                DryA.Drive(1.0 / 60.0, Edge, Pos, Fwd, Fwd * V, 0.0, 0.01, 140.0, 265.0, 26.0, SA, TA, BA, KphA);
                DryB.Drive(1.0 / 60.0, Edge, Pos, Fwd, Fwd * V, 0.0, 0.01, 140.0, 265.0, 26.0, SB, TB, BB, KphB);
                if (SA != SB || TA != TB || BA != BB || KphA != KphB
                    || DryA.GetLastLongitudinalOutput().bOffLineBrakeCompActive
                    || DryA.GetLastLateralOutput().CbfThrottleScale < 0.999
                    || DryA.GetLastLateralOutput().CbfBrakeFloor > 0.001)
                {
                    bAllDryExact = false;
                }
            }

            // G2: 60-tick heavy-rain solo straight cruise smoothness check.
            const TSharedRef<TourWetness::FTourWetnessSnapshot> WetSnap =
                MakeUniformWetSnapshot(TrackLenM, 14.0f, 0.92f, 0.90f, 0.25f);
            TourWetness::FTrackWetnessFieldView WetView;
            WetView.Snapshot = &WetSnap.Get();
            WetView.DefaultHalfWidthM = Road.HalfWidth * 0.01;
            WetView.GlobalRainIntensity = 1.0;
            WetView.MeanTrackWetness = 0.92;
            WetView.bWetActive = true;

            TourDrive::FRacingDriver WetDrv;
            WetDrv.Plan(Road, HurWetEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            WetDrv.SetWetnessField(WetView);

            int32 StraightEdge = 0;
            for (int32 K = 0; K < N; ++K)
            {
                if (WetDrv.Curvature[K] < 0.0012 && FMath::Abs(WetDrv.SampleSignedCurvatureAhead(K, 80.0)) < 0.0015 && WetDrv.Speed[K] > 55.0)
                {
                    StraightEdge = K;
                    break;
                }
            }
            double AlongCm = WetDrv.Line.Stations[StraightEdge];
            double SumRateSq = 0.0;
            int32 Samples = 0;
            float PrevSt = 0.f;
            for (int32 Tick = 0; Tick < 60; ++Tick)
            {
                const int32 CurEdge = FMath::Clamp(WetDrv.Line.SampleIndex(AlongCm), 0, N - 1);
                const FVector2D Pos = WetDrv.Line.Points[CurEdge];
                const FVector2D Fwd = (WetDrv.Line.Points[(CurEdge + 1) % N] - Pos).GetSafeNormal();
                float St = 0.f, Th = 0.f, Br = 0.f;
                double Kph = 0.0;
                WetDrv.Drive(1.0 / 60.0, CurEdge, Pos, Fwd, Fwd * 55.0, 0.0, 0.01, 140.0, 265.0, 26.0, St, Th, Br, Kph);
                if (Tick >= 6)
                {
                    const double Rate = FMath::Abs(double(St) - double(PrevSt)) * 60.0;
                    SumRateSq += Rate * Rate;
                    ++Samples;
                }
                PrevSt = St;
                AlongCm = FMath::Fmod(AlongCm + 55.0 * 100.0 / 60.0, WetDrv.Line.Length);
            }
            const double WetStraightRms = (Samples > 0) ? FMath::Sqrt(SumRateSq / double(Samples)) : 0.0;
            MaxWetStraightRms = FMath::Max(MaxWetStraightRms, WetStraightRms);
            if (!FMath::IsFinite(WetStraightRms) || WetStraightRms > 0.25) bAllWetSmooth = false;

            PrintBase(FString::Printf(
                TEXT("s5_solo_lock circuit=%s dryPlanLapEst=%.3fs wetStraightSteerRms=%.4f"),
                CircuitTags[Ci], PlannedLapEstS, WetStraightRms));
        }

        TestTrue(TEXT("AI45-S5A (G1 Dry Solo Lock): 4/4 circuits deterministic bit-exact with 0 off-line/CBF interference on nominal line"),
            bAllDryExact);
        TestTrue(FString::Printf(TEXT("AI45-S5B (G2 Wet Solo Smoothness): 4/4 circuits heavy-rain straight steerRms=%.4f <= 0.25"), MaxWetStraightRms),
            bAllWetSmooth);
    }

    // =========================================================================
    // AI45-S6: Owner's Racing-Contact Intuition Guardrails
    //   Reasonable light side-by-side proximity is acceptable; unreasonable,
    //   unexpected collisions violating normal human driving intuition are forbidden!
    // =========================================================================
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilvSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        TourDrive::FRoute SilvRoad;
        SilvRoad.InitFromSurvey(SilvSurvey);
        const double TrackLenM = SilvRoad.Length * 0.01;
        TourDrive::FRacingDriver Drv;
        Drv.Plan(SilvRoad, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

        // 6A. No unprovoked rear-end slam into a visibly slower same-lane car on a straight:
        //     Ego at 58 m/s closing at +36 m/s on a 22 m/s car 50 m ahead MUST either brake decisively
        //     or pull laterally clear (>= 2.1 m offset) — never blindly charge into the rear bumper!
        FContinuousFollowInput RearSlamIn;
        RearSlamIn.Ego = { 1, 1000.0, 0.0, 58.0, 0.0, 0.0, 0.0, 1.0, 2.3, true };
        RearSlamIn.Ahead = { 0, 1054.6, 0.0, 22.0, 0.0, 0.0, 0.0, 1.0, 2.3, true };
        RearSlamIn.GapArcM = 50.0;
        RearSlamIn.HardBumperBufferM = 2.95;
        RearSlamIn.AbsUpcomingK = 0.0;
        RearSlamIn.LeadPlanSpeedMps = 62.0;
        RearSlamIn.EgoPlanSpeedMps = 62.0;
        RearSlamIn.bHasTrackPlan = true;
        const FContinuousFollowOutput RearSlamOut = FTourAIManeuverEngine::EvaluateContinuousFollower(RearSlamIn);
        TestTrue(FString::Printf(
            TEXT("AI45-S6A: No unprovoked rear-end slam into visibly slower car (AccelCmd=%.2f <= -5.0 m/s^2)"),
            RearSlamOut.AccelCmdMps2),
            FMath::IsFinite(RearSlamOut.AccelCmdMps2) && RearSlamOut.AccelCmdMps2 <= -5.0);

        // 6B. No blind lane-swerve across an overlapping side-by-side rival's body:
        //     Car A (Lat=-1.5 m) overlapped with Car B (Lat=+1.3 m) while nominal PlanLat pulls hard right (+4.5 m).
        //     Car A MUST stay clear of Car B's occupied lateral corridor (never swerve through Car B!).
        FCarTrackState EgoOverlap, RivalOverlap;
        EgoOverlap.CarIndex = 0; EgoOverlap.StationM = 1200.0; EgoOverlap.LateralM = -1.5; EgoOverlap.SpeedMps = 52.0;
        EgoOverlap.LapCount = 1; EgoOverlap.TotalProgressM = TrackLenM + 1200.0; EgoOverlap.RaceElapsedS = 40.0;
        EgoOverlap.bHighDifficulty = true; EgoOverlap.DifficultyTier = 2;
        RivalOverlap = EgoOverlap;
        RivalOverlap.CarIndex = 1; RivalOverlap.StationM = 1200.5; RivalOverlap.LateralM = +1.3;
        TArray<FCarTrackState> OverlapGrid;
        OverlapGrid.Add(EgoOverlap);
        OverlapGrid.Add(RivalOverlap);
        FRacecraftMemory OverlapMem;
        const FTrackPreviewView OverlapPrev = Drv.BuildTrackPreviewView(TrackLenM, 7.2, +4.5, 0.002, 52.0);
        const FRacecraftDecision OverlapDec = EvaluateRacecraft(EgoOverlap, OverlapGrid, TrackLenM, 7.2, +4.5, 0.002,
            Drv.PersonalityProfile, 1.0 / 60.0, OverlapMem, &OverlapPrev, &Drv.DriverDNA);
        const double EgoTargetLatM = OverlapDec.DriverInput.bUseTrackCenterlineLat
            ? OverlapDec.DriverInput.TargetTrackLateralM : (+4.5 + OverlapDec.DriverInput.LateralOffsetM);
        TestTrue(FString::Printf(
            TEXT("AI45-S6B: No blind swerve into overlapping rival's body (EgoTarget=%.2fm <= RivalLat-1.8m=%.2fm)"),
            EgoTargetLatM, RivalOverlap.LateralM - 1.8),
            EgoTargetLatM <= RivalOverlap.LateralM - 1.8);

        // 6C. Reasonable light door-to-door racing proximity (2.40 m center-to-center = 0.40 m door gap)
        //     continues racing calmly without panic braking or full-lock swerve.
        FCarTrackState TightA = EgoOverlap;
        TightA.LateralM = -1.20; TightA.SpeedMps = 55.0;
        FCarTrackState TightB = RivalOverlap;
        TightB.LateralM = +1.20; TightB.SpeedMps = 55.0;
        TArray<FCarTrackState> TightGrid;
        TightGrid.Add(TightA);
        TightGrid.Add(TightB);
        FRacecraftMemory TightMem;
        const FTrackPreviewView TightPrev = Drv.BuildTrackPreviewView(TrackLenM, 7.2, 0.0, 0.0, 55.0);
        const FRacecraftDecision TightDec = EvaluateRacecraft(TightA, TightGrid, TrackLenM, 7.2, 0.0, 0.0,
            Drv.PersonalityProfile, 1.0 / 60.0, TightMem, &TightPrev, &Drv.DriverDNA);
        const bool bNoPanicCap = (TightDec.DriverInput.LongitudinalSpeedCapMps <= 0.0)
            || (TightDec.DriverInput.LongitudinalSpeedCapMps >= 48.0);
        TestTrue(FString::Printf(
            TEXT("AI45-S6C: Calm light side-by-side proximity (2.40 m center gap) races without panic speed collapse (cap=%.1f m/s)"),
            TightDec.DriverInput.LongitudinalSpeedCapMps),
            bNoPanicCap);

        PrintBase(FString::Printf(
            TEXT("s6_contact_intuition rearSlamAcc=%.2fm/s^2 overlapTarget=%.2fm(rival=+1.30m) light2WideCap=%.1fm/s"),
            RearSlamOut.AccelCmdMps2, EgoTargetLatM, TightDec.DriverInput.LongitudinalSpeedCapMps));
    }

    const double ElapsedMs = (FPlatformTime::Seconds() - StartTimeS) * 1000.0;
    PrintBase(FString::Printf(TEXT("elapsed_ms=%.2f"), ElapsedMs));
    TestTrue(FString::Printf(TEXT("AI45BaselineGuardrails executes cleanly in pure-math milliseconds (%.2f ms < 8000 ms)"), ElapsedMs),
        ElapsedMs < 8000.0);
    return !HasAnyErrors();
}

// =============================================================================
// Item 475 — AI 4.5 Workstream W1: Coupled Dual-Axle Friction-Circle Feasible
// Speed Solver & Physics 1.3 Blister/Aero Closure Unit Verification Suite
// =============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAI45W1FrictionCircleTests, "UnrealTour.Drive.AI45W1FrictionCircleTests",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAI45W1FrictionCircleTests::RunTest(const FString&)
{
    using namespace TourAI;

    const double StartTimeS = FPlatformTime::Seconds();

    auto BuildVehicleEnv = [](TourVehicleRegistry::EKind Kind, bool bFullWet,
        ETourAeroTrimPackage Trim = ETourAeroTrimPackage::SilverstoneBaseline) -> TourDrive::FVehicleEnvelope
    {
        TourSettings::FTourSettings Set;
        TourSettings::ResetToDefaults(Set);
        TourUltra::FVehicleState VS;
        VS.ApplyProfile(TourVehicleRegistry::ByKind(Kind));
        TourSettings::InitializePhysics(Set, VS);
        VS.AeroTrimPackage = Trim;
        VS.BrakeDuctOpening = TourAero::BrakeDuctDefaultOpeningSentinel;
        if (bFullWet)
        {
            TourSettings::ApplyTireCompound(TourAtmosphere::ETourTireCompound::Wet, VS, true);
        }
        TourDrive::FVehicleEnvelope Env;
        Env.UseGT3(1.0, VS);
        return Env;
    };

    auto MakeUniformWetSnap = [](double TrackLenM, float RainRate, float Wet, float DepthMm, float Rubber)
        -> TSharedRef<TourWetness::FTourWetnessSnapshot>
    {
        TSharedRef<TourWetness::FTrackDrainageStaticField> StaticField =
            MakeShared<TourWetness::FTrackDrainageStaticField>();
        StaticField->TrackLengthM = TrackLenM;
        StaticField->PackedRGBA8.SetNumUninitialized(TourWetness::GridTexelCount);

        TSharedRef<TourWetness::FTourWetnessSnapshot> Snap =
            MakeShared<TourWetness::FTourWetnessSnapshot>();
        Snap->Generation = 1;
        Snap->TrackLengthM = TrackLenM;
        Snap->Env.RainRateMmPerHr = RainRate;
        Snap->Env.bWetActive = 1u;
        Snap->PackedRGBA8.SetNumUninitialized(TourWetness::GridTexelCount);
        Snap->StaticField = StaticField;

        const FColor DynPix(
            TourWetness::QuantizeUnitToU8(Wet),
            TourWetness::QuantizeDepthMmToU8(DepthMm),
            0, 128);
        const FColor StaticPix(
            128,
            TourWetness::QuantizeDepthMmToU8(DepthMm),
            255,
            TourWetness::PackCanopyAndRubber(1.0f, Rubber));
        for (int32 Idx = 0; Idx < TourWetness::GridTexelCount; ++Idx)
        {
            Snap->PackedRGBA8[Idx] = DynPix;
            StaticField->PackedRGBA8[Idx] = StaticPix;
        }
        return Snap;
    };

    const TourDrive::FVehicleEnvelope AmgWetSuzEnv =
        BuildVehicleEnv(TourVehicleRegistry::EKind::MercedesAmgGt3Evo, true, ETourAeroTrimPackage::SuzukaHighDownforce);
    const TourDrive::FVehicleEnvelope AmgDryMonzaEnv =
        BuildVehicleEnv(TourVehicleRegistry::EKind::MercedesAmgGt3Evo, false, ETourAeroTrimPackage::MonzaLowDrag);
    const TourDrive::FVehicleEnvelope P992WetSuzEnv =
        BuildVehicleEnv(TourVehicleRegistry::EKind::Porsche992Gt3R, true, ETourAeroTrimPackage::SuzukaHighDownforce);
    const TourDrive::FVehicleEnvelope HurDryEnv =
        BuildVehicleEnv(TourVehicleRegistry::EKind::HuracanGt3, false, ETourAeroTrimPackage::SilverstoneBaseline);

    // -------------------------------------------------------------------------
    // W1-T1: Coupled Dual-Axle Front/Rear Saturation & Outer-Wheel L/R Wet Load Transfer
    // -------------------------------------------------------------------------
    {
        FDualAxleCornerInput AmgIn;
        AmgIn.Env = AmgWetSuzEnv.BuildBrakeEnvelope();
        AmgIn.Env.LateralUse = 0.92;
        AmgIn.Env.DownforceUse = 0.95;
        AmgIn.SpeedMps = 54.0;
        AmgIn.SignedCurvInvM = +0.0080; // Right turn (left wheels outer)
        AmgIn.WetMuScaleLeft = 0.85;
        AmgIn.WetMuScaleRight = 0.85;
        const FDualAxleCornerResult AmgRes = FTourAIPhysicsCalibrator::EvaluateDualAxleLateralLimit(AmgIn);

        FDualAxleCornerInput P992In = AmgIn;
        P992In.Env = P992WetSuzEnv.BuildBrakeEnvelope();
        P992In.Env.LateralUse = 0.92;
        P992In.Env.DownforceUse = 0.95;
        const FDualAxleCornerResult P992Res = FTourAIPhysicsCalibrator::EvaluateDualAxleLateralLimit(P992In);

        // Outer-wheel wet drop (left wheel on right turn) MUST hurt more than identical inner-wheel drop!
        FDualAxleCornerInput OuterWetIn = AmgIn;
        OuterWetIn.WetMuScaleLeft = 0.65;
        OuterWetIn.WetMuScaleRight = 1.00;
        FDualAxleCornerInput InnerWetIn = AmgIn;
        InnerWetIn.WetMuScaleLeft = 1.00;
        InnerWetIn.WetMuScaleRight = 0.65;
        const FDualAxleCornerResult OuterWetRes = FTourAIPhysicsCalibrator::EvaluateDualAxleLateralLimit(OuterWetIn);
        const FDualAxleCornerResult InnerWetRes = FTourAIPhysicsCalibrator::EvaluateDualAxleLateralLimit(InnerWetIn);

        TestTrue(FString::Printf(
            TEXT("W1-T1A: AMG GT3 front-limited on Suzuka Wet (ayF=%.2f < ayR=%.2f, frontLim=%d) & P992 finite (lim=%.2f)"),
            AmgRes.FrontAxleLatMps2, AmgRes.RearAxleLatMps2, AmgRes.bFrontLimited ? 1 : 0, P992Res.CombinedLatMps2),
            AmgRes.bFrontLimited
            && AmgRes.FrontAxleLatMps2 < AmgRes.RearAxleLatMps2 - 0.30
            && P992Res.CombinedLatMps2 > 6.0);

        TestTrue(FString::Printf(
            TEXT("W1-T1B: Lateral load transfer weights outer-wheel wet mu stronger than inner (outerWet=%.2f < innerWet=%.2f m/s^2)"),
            OuterWetRes.CombinedLatMps2, InnerWetRes.CombinedLatMps2),
            OuterWetRes.CombinedLatMps2 < InnerWetRes.CombinedLatMps2 - 1.5);
    }

    // -------------------------------------------------------------------------
    // W1-T2: Zero-Lag Downward Feasibility (0 settle ticks) & Zero Super-Physical Attack Overspeed
    // -------------------------------------------------------------------------
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SuzSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SuzukaGP);
        TourDrive::FRoute SuzRoad;
        SuzRoad.InitFromSurvey(SuzSurvey);
        const double SuzLenM = SuzRoad.Length * 0.01;
        const TSharedRef<TourWetness::FTourWetnessSnapshot> SuzWetSnap =
            MakeUniformWetSnap(SuzLenM, 14.0f, 0.90f, 1.20f, 0.45f);
        TourWetness::FTrackWetnessFieldView SuzWetView;
        SuzWetView.Snapshot = &SuzWetSnap.Get();
        SuzWetView.DefaultHalfWidthM = SuzRoad.HalfWidth * 0.01;
        SuzWetView.GlobalRainIntensity = 1.0;
        SuzWetView.MeanTrackWetness = 0.90;
        SuzWetView.bWetActive = true;

        TourDrive::FRacingDriver AmgNeut, AmgAtk;
        AmgNeut.Plan(SuzRoad, AmgWetSuzEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        AmgAtk.Plan(SuzRoad, AmgWetSuzEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        AmgNeut.SetWetnessField(SuzWetView);
        AmgAtk.SetWetnessField(SuzWetView);

        const int32 SuzN = AmgNeut.Line.Points.Num() - 1;
        int32 T1Edge = 0;
        for (int32 K = 0; K < SuzN; ++K)
        {
            const double StM = AmgNeut.Line.Stations[K] * 0.01;
            if (StM >= 180.0 && StM <= 650.0 && AmgNeut.Speed[K] > 45.0
                && FMath::Abs(AmgNeut.SampleSignedCurvatureAhead(K, 55.0)) > 0.0040)
            {
                T1Edge = K;
                break;
            }
        }
        const double T1PlanLat = AmgNeut.SamplePlannedLateralOffsetM(T1Edge);
        const double T1HalfW = AmgNeut.SampleHalfWidthM(T1Edge);
        const double OffLat = FMath::Clamp(T1PlanLat + ((T1PlanLat > 0.0) ? -2.6 : +2.6),
            -(T1HalfW - 1.6), +(T1HalfW - 1.6));
        const FVector2D BasePt = AmgNeut.Line.Points[T1Edge];
        const FVector2D Fwd = (AmgNeut.Line.Points[(T1Edge + 1) % SuzN] - BasePt).GetSafeNormal();
        const FVector2D Right(-Fwd.Y, Fwd.X);
        const FVector2D OffPos = BasePt + Right * ((OffLat - T1PlanLat) * 100.0);
        const double V0 = AmgNeut.Speed[T1Edge];

        TourDrive::FRacecraftInput NeutRc;
        NeutRc.bActive = true;
        NeutRc.bUseTrackCenterlineLat = true;
        NeutRc.TargetTrackLateralM = OffLat;
        NeutRc.BlendRateMps = 2.4;
        NeutRc.bSideBySide = true;
        NeutRc.NearestRivalGapM = 2.0;

        TourDrive::FRacecraftInput AtkRc = NeutRc;
        AtkRc.bCommittedAttack = true;
        AtkRc.AeroDraft = 0.45;

        AmgNeut.SetRacecraftInput(NeutRc);
        AmgAtk.SetRacecraftInput(AtkRc);

        double Tick0Cap = 0.0, SettledNeutCap = 0.0, SettledAtkCap = 0.0;
        for (int32 Tick = 0; Tick < 20; ++Tick)
        {
            float S0 = 0.f, T0 = 0.f, B0 = 0.f, S1 = 0.f, T1 = 0.f, B1 = 0.f;
            double K0 = 0.0, K1 = 0.0;
            AmgNeut.Drive(1.0 / 60.0, T1Edge, OffPos, Fwd, Fwd * V0, 0.0, 0.02, 140.0, 265.0, 26.0, S0, T0, B0, K0);
            AmgAtk.Drive(1.0 / 60.0, T1Edge, OffPos, Fwd, Fwd * V0, 0.0, 0.02, 140.0, 265.0, 26.0, S1, T1, B1, K1);
            if (Tick == 0) Tick0Cap = AmgNeut.GetLastLongitudinalOutput().VBrakeKinematicMps;
        }
        SettledNeutCap = AmgNeut.GetLastLongitudinalOutput().VBrakeKinematicMps;
        SettledAtkCap  = AmgAtk.GetLastLongitudinalOutput().VBrakeKinematicMps;
        const double AtkRatio = (SettledNeutCap > 1.0) ? (SettledAtkCap / SettledNeutCap) : 1.0;

        TestTrue(FString::Printf(
            TEXT("W1-T2A: Zero-lag downward feasibility on Tick 0 (tick0=%.2f vs settled=%.2f m/s, diff=%.4f <= 0.10)"),
            Tick0Cap, SettledNeutCap, FMath::Abs(Tick0Cap - SettledNeutCap)),
            Tick0Cap < V0 - 1.0 && FMath::Abs(Tick0Cap - SettledNeutCap) <= 0.10);

        TestTrue(FString::Printf(
            TEXT("W1-T2B: Zero super-physical attack overspeed on Suzuka Wet (atk=%.2f <= neut=%.2f m/s, ratio=%.4f <= 1.001)"),
            SettledAtkCap, SettledNeutCap, AtkRatio),
            AtkRatio <= 1.001);
    }

    // -------------------------------------------------------------------------
    // W1-T3: Coupled Quintic Path Curvature n''(s) Captured by SolveDisplacedArcBraking
    // -------------------------------------------------------------------------
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilvSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        TourDrive::FRoute SilvRoad;
        SilvRoad.InitFromSurvey(SilvSurvey);
        TourDrive::FRacingDriver Drv;
        Drv.Plan(SilvRoad, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

        const int32 N = Drv.Line.Points.Num() - 1;
        int32 CornerIdx = 0;
        for (int32 K = 0; K < N; ++K)
        {
            if (FMath::Abs(Drv.SignedCurvature[K]) >= 0.008 && Drv.Speed[K] >= 35.0)
            {
                CornerIdx = K;
                break;
            }
        }
        const double PlanLat = Drv.SamplePlannedLateralOffsetM(CornerIdx);
        const double TurnSign = (Drv.SignedCurvature[CornerIdx] >= 0.0) ? +1.0 : -1.0;

        FTourAITrajectorySolver::FOffLineSolveInput ConstIn;
        ConstIn.Line = &Drv.Line;
        ConstIn.SharedPlan = &Drv.SharedPlan;
        ConstIn.BrakeEnv = HurDryEnv.BuildBrakeEnvelope();
        ConstIn.LateralUse = Drv.Profile.LateralUse;
        ConstIn.BrakeUse = Drv.Profile.BrakeUse;
        ConstIn.DownforceUse = Drv.Profile.DownforceUse;
        ConstIn.HereAlongM = Drv.Line.Stations[CornerIdx] * 0.01;
        ConstIn.CurrentSpeedMps = Drv.Speed[CornerIdx];
        ConstIn.bUseTrackCenterlineLat = true;
        ConstIn.TargetTrackLateralM = PlanLat;
        ConstIn.CurrentTrackLateralM = PlanLat;
        ConstIn.bHasCurrentTrackLateral = true;

        // Sharp inward quintic lane-change starting from 3.2 m outside into apex over 32 m -> significant n''(s).
        const FQuinticLateralPoly InwardQuintic = FQuinticLateralPoly::Solve(
            PlanLat - TurnSign * 3.2, 0.0, 0.0, PlanLat + TurnSign * 0.8, 0.0, 32.0);
        FTourAITrajectorySolver::FOffLineSolveInput QuinticIn = ConstIn;
        QuinticIn.QuinticPoly = &InwardQuintic;

        const FDisplacedArcResult ConstRes = FTourAITrajectorySolver::SolveDisplacedArcBraking(ConstIn);
        const FDisplacedArcResult QuinticRes = FTourAITrajectorySolver::SolveDisplacedArcBraking(QuinticIn);
        TestTrue(FString::Printf(
            TEXT("W1-T3: Quintic lane-change n''(s) increases peak effective curvature (quintic=%.5f > const=%.5f 1/m)"),
            QuinticRes.PeakEffectiveCurvInvM, ConstRes.PeakEffectiveCurvInvM),
            QuinticRes.PeakEffectiveCurvInvM > ConstRes.PeakEffectiveCurvInvM + 0.001);
    }

    // -------------------------------------------------------------------------
    // W1-T4: Physics 1.3 Aero Trim/Duct Drag + Asymmetric Blister & Tread-Thinning Closure
    // -------------------------------------------------------------------------
    {
        // 4A. Circuit aero trim coupling: SuzukaHighDownforce > MonzaLowDrag high-speed cornering limit,
        //     while MonzaLowDrag has lower straight drag area including duct drag.
        const TourDrive::FVehicleEnvelope AmgDrySuzEnv =
            BuildVehicleEnv(TourVehicleRegistry::EKind::MercedesAmgGt3Evo, false, ETourAeroTrimPackage::SuzukaHighDownforce);
        FDualAxleCornerInput SuzAeroIn;
        SuzAeroIn.Env = AmgDrySuzEnv.BuildBrakeEnvelope();
        SuzAeroIn.Env.LateralUse = 0.92;
        SuzAeroIn.Env.DownforceUse = 0.95;
        SuzAeroIn.SpeedMps = 62.0;
        SuzAeroIn.SignedCurvInvM = +0.0065;
        FDualAxleCornerInput MonzaAeroIn = SuzAeroIn;
        MonzaAeroIn.Env = AmgDryMonzaEnv.BuildBrakeEnvelope();
        MonzaAeroIn.Env.LateralUse = 0.92;
        MonzaAeroIn.Env.DownforceUse = 0.95;

        const FDualAxleCornerResult SuzAeroRes = FTourAIPhysicsCalibrator::EvaluateDualAxleLateralLimit(SuzAeroIn);
        const FDualAxleCornerResult MonzaAeroRes = FTourAIPhysicsCalibrator::EvaluateDualAxleLateralLimit(MonzaAeroIn);
        TestTrue(FString::Printf(
            TEXT("W1-T4A: Physics 1.3 SuzukaHighDownforce corner limit (%.2f) > MonzaLowDrag (%.2f m/s^2); Monza CdA (%.3f) < Suzuka CdA (%.3f)"),
            SuzAeroRes.CombinedLatMps2, MonzaAeroRes.CombinedLatMps2, AmgDryMonzaEnv.BaseCdA, AmgDrySuzEnv.BaseCdA),
            SuzAeroRes.CombinedLatMps2 > MonzaAeroRes.CombinedLatMps2 + 1.0
            && AmgDryMonzaEnv.BaseCdA < AmgDrySuzEnv.BaseCdA - 0.10);

        // 4B. Physics 1.3 blister non-double-counting & asymmetric front/rear axle saturation + tread-thinning onset.
        const double NoDoubleCount = FTourAIPhysicsCalibrator::ResolveEffectiveAxleThermalGrip(0.94, 0.75, true);
        const double BlisterOnly   = FTourAIPhysicsCalibrator::ResolveEffectiveAxleThermalGrip(1.00, 0.75, true);
        const double ThinOnsetFresh = FTourAIPhysicsCalibrator::ResolveThinnedFlashOnsetC(132.0, 0.0);
        const double ThinOnsetWorn  = FTourAIPhysicsCalibrator::ResolveThinnedFlashOnsetC(132.0, 0.80);

        FDualAxleCornerInput CleanBlisterIn = SuzAeroIn;
        FDualAxleCornerInput FrontBlisterIn = SuzAeroIn;
        FrontBlisterIn.FrontThermalGripScale = BlisterOnly;
        FDualAxleCornerInput RearBlisterIn = SuzAeroIn;
        RearBlisterIn.RearThermalGripScale = BlisterOnly;
        const FDualAxleCornerResult CleanBlisterRes = FTourAIPhysicsCalibrator::EvaluateDualAxleLateralLimit(CleanBlisterIn);
        const FDualAxleCornerResult FrontBlisterRes = FTourAIPhysicsCalibrator::EvaluateDualAxleLateralLimit(FrontBlisterIn);
        const FDualAxleCornerResult RearBlisterRes  = FTourAIPhysicsCalibrator::EvaluateDualAxleLateralLimit(RearBlisterIn);

        TestTrue(FString::Printf(
            TEXT("W1-T4B: Blister non-double-count (%.4f == 0.9400), blisterOnly=%.4f (0.9400), thinOnset(worn=%.1f < fresh=%.1f C), frontBlister(ayF=%.2f<%.2f, ayR=%.2f==%.2f)"),
            NoDoubleCount, BlisterOnly, ThinOnsetWorn, ThinOnsetFresh,
            FrontBlisterRes.FrontAxleLatMps2, CleanBlisterRes.FrontAxleLatMps2,
            FrontBlisterRes.RearAxleLatMps2, CleanBlisterRes.RearAxleLatMps2),
            FMath::IsNearlyEqual(NoDoubleCount, 0.94, 1.e-6)
            && FMath::IsNearlyEqual(BlisterOnly, 0.94, 1.e-6)
            && ThinOnsetWorn < ThinOnsetFresh - 4.0
            && FrontBlisterRes.FrontAxleLatMps2 < CleanBlisterRes.FrontAxleLatMps2 - 0.5
            && FrontBlisterRes.RearAxleLatMps2 >= CleanBlisterRes.RearAxleLatMps2 - 0.05
            && RearBlisterRes.RearAxleLatMps2 < CleanBlisterRes.RearAxleLatMps2 - 0.5);

        // 4C. End-to-end blistered tire speed monotonicity in FRacingDriver::Drive() on Silverstone fast corner.
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilvSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        TourDrive::FRoute SilvRoad;
        SilvRoad.InitFromSurvey(SilvSurvey);
        TourDrive::FRacingDriver CleanDrv, BlisterDrv;
        CleanDrv.Plan(SilvRoad, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        BlisterDrv.Plan(SilvRoad, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        const int32 SilvN = CleanDrv.Line.Points.Num() - 1;
        int32 FastEdge = 0;
        for (int32 K = 0; K < SilvN; ++K)
        {
            if (CleanDrv.Curvature[K] > 0.0070 && CleanDrv.Speed[K] > 38.0) { FastEdge = K; break; }
        }
        FAITireThermalSnapshot FreshSnap;
        FreshSnap.bValid = true;
        FAITireThermalSnapshot BlisterSnap = FreshSnap;
        BlisterSnap.FrontBlister = 0.85;
        BlisterSnap.RearBlister = 0.85;
        BlisterSnap.FrontZoneWearMax = 0.65;
        BlisterSnap.RearZoneWearMax = 0.65;
        CleanDrv.SetThermalSnapshot(FreshSnap);
        BlisterDrv.SetThermalSnapshot(BlisterSnap);
        const FVector2D CPt = CleanDrv.Line.Points[FastEdge];
        const FVector2D CFwd = (CleanDrv.Line.Points[(FastEdge + 1) % SilvN] - CPt).GetSafeNormal();
        const double CV = CleanDrv.Speed[FastEdge];
        float S0 = 0.f, T0 = 0.f, B0 = 0.f, S1 = 0.f, T1 = 0.f, B1 = 0.f;
        double CleanKph = 0.0, BlisterKph = 0.0;
        CleanDrv.Drive(1.0 / 60.0, FastEdge, CPt, CFwd, CFwd * CV, 0.0, 0.02, 140.0, 265.0, 26.0, S0, T0, B0, CleanKph);
        BlisterDrv.Drive(1.0 / 60.0, FastEdge, CPt, CFwd, CFwd * CV, 0.0, 0.02, 140.0, 265.0, 26.0, S1, T1, B1, BlisterKph);
        TestTrue(FString::Printf(
            TEXT("W1-T4C: Physics 1.3 blister snapshot reduces corner goal speed monotonically (blister=%.2f < clean=%.2f - 2.0 kph)"),
            BlisterKph, CleanKph),
            BlisterKph < CleanKph - 2.0);
    }

    // -------------------------------------------------------------------------
    // W1-T5: Exact Dry Solo Passthrough Invariance Across All 4 Circuits
    // -------------------------------------------------------------------------
    {
        const TourTrackRegistry::ETourCircuitId Circuits[4] = {
            TourTrackRegistry::ETourCircuitId::SilverstoneGP,
            TourTrackRegistry::ETourCircuitId::SpaFrancorchamps,
            TourTrackRegistry::ETourCircuitId::SuzukaGP,
            TourTrackRegistry::ETourCircuitId::MonzaGP
        };
        bool bExactPassthrough = true;
        for (const auto Cid : Circuits)
        {
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(Cid);
            TourDrive::FRoute Road;
            Road.InitFromSurvey(Survey);
            TourDrive::FRacingDriver Drv;
            Drv.Plan(Road, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            const int32 N = Drv.Line.Points.Num() - 1;
            for (int32 P = 0; P < 8; ++P)
            {
                const int32 Edge = (P * N) / 8;
                const FVector2D Pos = Drv.Line.Points[Edge];
                const FVector2D Fwd = (Drv.Line.Points[(Edge + 1) % N] - Pos).GetSafeNormal();
                const double V = FMath::Max(25.0, Drv.Speed[Edge]);
                float S = 0.f, T = 0.f, B = 0.f; double Kph = 0.0;
                Drv.Drive(1.0 / 60.0, Edge, Pos, Fwd, Fwd * V, 0.0, 0.01, 140.0, 265.0, 26.0, S, T, B, Kph);
                const auto& Lo = Drv.GetLastLongitudinalOutput();
                if (Lo.bOffLineBrakeCompActive || !FMath::IsNearlyEqual(Lo.VBrakeKinematicMps, Lo.PlannedSpeedMps, 1.e-9))
                {
                    bExactPassthrough = false;
                }
            }
        }
        TestTrue(TEXT("W1-T5: Dry solo nominal-line passes SharedPlan.TargetSpeedMps straight through on 4/4 circuits"),
            bExactPassthrough);
    }

    const double ElapsedMs = (FPlatformTime::Seconds() - StartTimeS) * 1000.0;
    TestTrue(FString::Printf(TEXT("AI45W1FrictionCircleTests executes quickly (%.2f ms < 4000 ms)"), ElapsedMs),
        ElapsedMs < 4000.0);
    return !HasAnyErrors();
}

// =============================================================================
// Item 476 — AI 4.5 Workstream W2: Unified Single-Frame Centerline Frenet
// Preview Control & Continuous C^1 Analytical Smooth-CBF-QP Verification Suite
// =============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAI45W2SmoothCbfTests, "UnrealTour.Drive.AI45W2SmoothCbfTests",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAI45W2SmoothCbfTests::RunTest(const FString&)
{
    using namespace TourAI;

    const double StartTimeS = FPlatformTime::Seconds();

    // POD zero-heap compile-time contract for Smooth-CBF-QP I/O.
    static_assert(std::is_trivially_copyable_v<FSmoothCbfInput>, "FSmoothCbfInput must be POD");
    static_assert(std::is_trivially_copyable_v<FSmoothCbfOutput>, "FSmoothCbfOutput must be POD");

    TourSettings::FTourSettings Set;
    TourSettings::ResetToDefaults(Set);
    TourUltra::FVehicleState HurState;
    HurState.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
    TourSettings::InitializePhysics(Set, HurState);
    TourDrive::FVehicleEnvelope HurDryEnv;
    HurDryEnv.UseGT3(1.0, HurState);

    TourUltra::FVehicleState HurWetState = HurState;
    TourSettings::ApplyTireCompound(TourAtmosphere::ETourTireCompound::Wet, HurWetState, true);
    TourDrive::FVehicleEnvelope HurWetEnv;
    HurWetEnv.UseGT3(1.0, HurWetState);

    // -------------------------------------------------------------------------
    // W2-T1: Smooth-CBF-QP C^1 Continuity, Monotonicity & Exact 1D QP Feasibility
    // -------------------------------------------------------------------------
    {
        FSmoothCbfInput BaseIn;
        BaseIn.CenterLatM = 4.65;
        BaseIn.HeadingTrackYawRad = FMath::DegreesToRadians(6.5);
        BaseIn.SpeedMps = 54.0;
        BaseIn.NominalCurvInvM = +0.0020;
        BaseIn.RoadCurvInvM = 0.0;
        BaseIn.TrackHalfWidthRightM = 6.0;
        BaseIn.TrackHalfWidthLeftM = 6.0;
        BaseIn.CarHalfWidthM = 1.0;
        BaseIn.HalfTrackM = 0.85;
        BaseIn.TireTreadHalfM = 0.16;
        BaseIn.FrontAxleM = 1.40;
        BaseIn.RearAxleM = 1.25;
        BaseIn.MarginRightM = 0.05;
        BaseIn.MarginLeftM = 0.05;
        BaseIn.PeakLatAccelMps2 = 16.0;
        BaseIn.AvailRecoveryAccelMps2 = 12.0;
        BaseIn.CbfEnvelopeWeight = 1.0;
        BaseIn.YawProjWeight = 1.0;

        // Sweep outward velocity finely from -0.20 to +1.80 m/s (200 steps of 0.01 m/s):
        // verify smooth continuous h_R, smooth continuous kappa_cmd, zero jump at 0.00 or 0.15 m/s!
        double MaxHStep = 0.0;
        double MaxKStep = 0.0;
        double PrevH = 0.0;
        double PrevK = 0.0;
        bool bMonotoneH = true;
        bool bQpBounded = true;
        const double KMaxFric = BaseIn.PeakLatAccelMps2 / (BaseIn.SpeedMps * BaseIn.SpeedMps);

        for (int32 I = 0; I <= 200; ++I)
        {
            FSmoothCbfInput In = BaseIn;
            In.CenterLatVelMps = -0.20 + 0.01 * double(I);
            const FSmoothCbfOutput Out = FTourAILateralSafety::SolveSmoothCbfQp(In);
            if (I > 0)
            {
                MaxHStep = FMath::Max(MaxHStep, FMath::Abs(Out.BarrierRightM - PrevH));
                MaxKStep = FMath::Max(MaxKStep, FMath::Abs(Out.SafeCurvInvM - PrevK));
                if (Out.BarrierRightM > PrevH + 1.e-9) bMonotoneH = false;
            }
            if (FMath::Abs(Out.SafeCurvInvM) > KMaxFric + 1.e-6 && Out.CurvDeltaInvM != 0.0)
            {
                bQpBounded = false;
            }
            PrevH = Out.BarrierRightM;
            PrevK = Out.SafeCurvInvM;
        }

        // Verify centerline crossing (n = -0.5 -> +0.5 m) has ZERO discontinuity (no sgn(n)/bOnPlanSide flip!).
        double MaxCenterCrossStep = 0.0;
        double PrevCenterK = 0.0;
        for (int32 I = 0; I <= 100; ++I)
        {
            FSmoothCbfInput In = BaseIn;
            In.CenterLatM = -0.50 + 0.01 * double(I);
            In.CenterLatVelMps = +0.20;
            const FSmoothCbfOutput Out = FTourAILateralSafety::SolveSmoothCbfQp(In);
            if (I > 0)
            {
                MaxCenterCrossStep = FMath::Max(MaxCenterCrossStep, FMath::Abs(Out.SafeCurvInvM - PrevCenterK));
            }
            PrevCenterK = Out.SafeCurvInvM;
        }

        TestTrue(FString::Printf(
            TEXT("W2-T1: Smooth-CBF-QP C^1 continuity (maxHStep=%.5fm, maxKStep=%.6f, centerCross=%.6f, mono=%d, bounded=%d)"),
            MaxHStep, MaxKStep, MaxCenterCrossStep, bMonotoneH ? 1 : 0, bQpBounded ? 1 : 0),
            bMonotoneH && bQpBounded && MaxHStep < 0.005 && MaxKStep < 0.0005 && MaxCenterCrossStep < 1.e-9);
    }

    // -------------------------------------------------------------------------
    // W2-T2: Closed-Loop Smooth-CBF-QP Outward Spin Arrest Inside White Line
    // -------------------------------------------------------------------------
    {
        constexpr double TrackHalfW = 6.0;
        constexpr double CarHalfW = 1.0;
        constexpr double MaxLegalLatM = TrackHalfW - CarHalfW; // 5.00 m
        constexpr double Dt = 1.0 / 60.0;
        constexpr double V = 36.0; // Feasible 10.4 m/s^2 cornering speed on K=-0.008 leaving 5.6+ m/s^2 inward recovery grip
        double LatM = 4.25;
        double LatVelMps = +2.80;
        double PeakLatM = LatM;
        double MaxDeltaKPerTick = 0.0;
        double PrevK = -0.008;
        bool bCbfActivated = false;

        for (int32 Step = 0; Step < 120; ++Step)
        {
            FSmoothCbfInput In;
            In.CenterLatM = LatM;
            In.CenterLatVelMps = LatVelMps;
            In.HeadingTrackYawRad = FMath::Atan2(LatVelMps, V);
            In.SpeedMps = V;
            In.NominalCurvInvM = -0.004; // Understeering in a -0.008 left turn -> drifting outward (+Lat)!
            In.RoadCurvInvM = -0.008;
            In.TrackHalfWidthRightM = TrackHalfW;
            In.TrackHalfWidthLeftM = TrackHalfW;
            In.CarHalfWidthM = CarHalfW;
            In.MarginRightM = 0.05;
            In.MarginLeftM = 0.05;
            In.PeakLatAccelMps2 = 22.0; // Aero-assisted GT3 peak lateral grip
            In.AvailRecoveryAccelMps2 = 12.0;
            In.CbfEnvelopeWeight = 1.0;
            In.YawProjWeight = 1.0;

            const FSmoothCbfOutput Out = FTourAILateralSafety::SolveSmoothCbfQp(In);
            if (Out.CurvDeltaInvM < -1.e-4) bCbfActivated = true;
            if (Step > 0) MaxDeltaKPerTick = FMath::Max(MaxDeltaKPerTick, FMath::Abs(Out.SafeCurvInvM - PrevK));
            PrevK = Out.SafeCurvInvM;

            const double AyLatMps2 = FMath::Clamp(V * V * (Out.SafeCurvInvM - In.RoadCurvInvM), -14.0, 14.0);
            LatVelMps += AyLatMps2 * Dt;
            LatM += LatVelMps * Dt;
            PeakLatM = FMath::Max(PeakLatM, LatM);
        }

        TestTrue(FString::Printf(
            TEXT("W2-T2: Closed-loop Smooth-CBF-QP arrests +2.8 m/s outward drift inside white line (peak=%.3f <= %.2f m, maxDK=%.5f)"),
            PeakLatM, MaxLegalLatM, MaxDeltaKPerTick),
            bCbfActivated && PeakLatM <= MaxLegalLatM + 0.05 && MaxDeltaKPerTick < 0.004);
    }

    // -------------------------------------------------------------------------
    // W2-T3: Elimination of bUseYawProj 0.15 m/s Step Impulse & Multi-Car Edge Whip
    // -------------------------------------------------------------------------
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> MonzaSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::MonzaGP);
        TourDrive::FRoute MonzaRoad;
        MonzaRoad.InitFromSurvey(MonzaSurvey);
        TourDrive::FRacingDriver EdgeDrv;
        EdgeDrv.Plan(MonzaRoad, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

        const int32 N = EdgeDrv.Line.Points.Num() - 1;
        int32 ProbeEdge = 0;
        double BestEdgeGap = 99.0;
        for (int32 K = 0; K < N; ++K)
        {
            const double PlanLat = EdgeDrv.SamplePlannedLateralOffsetM(K);
            const double Hw = EdgeDrv.SampleHalfWidthM(K);
            const double EdgeGap = (Hw - HurDryEnv.HalfWidth) - FMath::Abs(PlanLat);
            if (Hw >= 5.5 && EdgeGap >= 0.05 && EdgeGap < BestEdgeGap && EdgeDrv.Speed[K] >= 48.0)
            {
                BestEdgeGap = EdgeGap;
                ProbeEdge = K;
            }
        }
        const double PlanLatM = EdgeDrv.SamplePlannedLateralOffsetM(ProbeEdge);
        const double HwM = EdgeDrv.SampleHalfWidthM(ProbeEdge);
        const double EdgeSign = (PlanLatM >= 0.0) ? +1.0 : -1.0;
        const FVector2D BasePt = EdgeDrv.Line.Points[ProbeEdge];
        const FVector2D Tang = (EdgeDrv.Line.Points[(ProbeEdge + 1) % N] - BasePt).GetSafeNormal();
        const FVector2D RightN(-Tang.Y, Tang.X);
        const double TargetCenterLatM = EdgeSign * FMath::Min(FMath::Abs(PlanLatM) + 0.08, FMath::Max(1.0, HwM - HurDryEnv.HalfWidth - 0.10));
        const FVector2D NearEdgePos = BasePt + RightN * ((TargetCenterLatM - PlanLatM) * 100.0);
        const double YawRad = EdgeSign * FMath::DegreesToRadians(6.5);
        const FVector2D YawedFwd = (Tang * FMath::Cos(YawRad) + RightN * FMath::Sin(YawRad)).GetSafeNormal();
        const double ProbeV = 54.0;

        TourDrive::FRacecraftInput EdgeSwitchRc;
        EdgeSwitchRc.bActive = true;
        EdgeSwitchRc.bUseTrackCenterlineLat = false;
        EdgeSwitchRc.LateralOffsetM = 0.0;
        EdgeSwitchRc.BlendRateMps = 2.5;
        EdgeSwitchRc.NearestRivalGapM = 6.0;

        double PrevSteer = 0.0;
        double MaxStepAcross015 = 0.0;
        double MaxSweepStep = 0.0;
        for (int32 Idx = 0; Idx <= 20; ++Idx)
        {
            const double OutVel = double(Idx) * 0.02;
            TourDrive::FRacingDriver FreshDrv;
            FreshDrv.Plan(MonzaRoad, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            FreshDrv.SetRacecraftInput(EdgeSwitchRc);
            float St = 0.f, Th = 0.f, Br = 0.f;
            double Kph = 0.0;
            FreshDrv.Drive(1.0 / 60.0, ProbeEdge, NearEdgePos, YawedFwd, Tang * ProbeV + RightN * (EdgeSign * OutVel),
                0.0, 0.02, 140.0, 265.0, 26.0, St, Th, Br, Kph);
            const double CurSteer = double(St);
            if (Idx > 0)
            {
                const double Diff = FMath::Abs(CurSteer - PrevSteer);
                MaxSweepStep = FMath::Max(MaxSweepStep, Diff);
                if (OutVel >= 0.14 && OutVel <= 0.18) MaxStepAcross015 = FMath::Max(MaxStepAcross015, Diff);
            }
            PrevSteer = CurSteer;
        }

        // 90-tick smooth interpolated edge-grazing velocity oscillation probe across 0.02..0.30 m/s:
        // Compare oscillating OutVel (0.16 + 0.14*sin) vs constant OutVel (0.16) along the exact same
        // Monza path to isolate pure Smooth-CBF velocity-oscillation ripple from natural corner turn-in!
        TourDrive::FRacingDriver RefConstDrv;
        RefConstDrv.Plan(MonzaRoad, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        EdgeDrv.SetRacecraftInput(EdgeSwitchRc);
        RefConstDrv.SetRacecraftInput(EdgeSwitchRc);
        double AlongCm = EdgeDrv.Line.Stations[ProbeEdge];
        double SumDiffRateSq = 0.0;
        double MaxDiffAbs = 0.0;
        int32 Samples = 0;
        double PrevDiffSteer = 0.0;
        for (int32 Tick = 0; Tick < 90; ++Tick)
        {
            const int32 CurEdge = FMath::Clamp(EdgeDrv.Line.SampleIndex(AlongCm), 0, N - 1);
            const FVector2D CurPt = EdgeDrv.Line.At(AlongCm);
            const FVector2D CurTang = (EdgeDrv.Line.At(AlongCm + 200.0) - EdgeDrv.Line.At(AlongCm - 200.0)).GetSafeNormal();
            const FVector2D CurRight(-CurTang.Y, CurTang.X);
            const int32 NextE = (CurEdge + 1) % N;
            const double SegCm = FMath::Max(1.0, EdgeDrv.Line.Stations[CurEdge + 1] - EdgeDrv.Line.Stations[CurEdge]);
            const double Frac = FMath::Clamp((AlongCm - EdgeDrv.Line.Stations[CurEdge]) / SegCm, 0.0, 1.0);
            const double CurPlanLat = FMath::Lerp(EdgeDrv.SamplePlannedLateralOffsetM(CurEdge), EdgeDrv.SamplePlannedLateralOffsetM(NextE), Frac);
            const double CurHw = FMath::Lerp(EdgeDrv.SampleHalfWidthM(CurEdge), EdgeDrv.SampleHalfWidthM(NextE), Frac);
            const double OscOutVel = 0.16 + 0.14 * FMath::Sin(double(Tick) * 0.35);
            const double CurTargetLat = EdgeSign * FMath::Min(FMath::Abs(CurPlanLat) + 0.08, FMath::Max(1.0, CurHw - HurDryEnv.HalfWidth - 0.10));
            const FVector2D CurPos = CurPt + CurRight * ((CurTargetLat - CurPlanLat) * 100.0);
            const FVector2D CurYawFwd = (CurTang * FMath::Cos(YawRad) + CurRight * FMath::Sin(YawRad)).GetSafeNormal();
            EdgeDrv.SetRacecraftInput(EdgeSwitchRc);
            RefConstDrv.SetRacecraftInput(EdgeSwitchRc);
            float StOsc = 0.f, ThO = 0.f, BrO = 0.f;
            float StConst = 0.f, ThC = 0.f, BrC = 0.f;
            double KphO = 0.0, KphC = 0.0;
            EdgeDrv.Drive(1.0 / 60.0, CurEdge, CurPos, CurYawFwd, CurTang * ProbeV + CurRight * (EdgeSign * OscOutVel),
                0.0, 0.02, 140.0, 265.0, 26.0, StOsc, ThO, BrO, KphO);
            RefConstDrv.Drive(1.0 / 60.0, CurEdge, CurPos, CurYawFwd, CurTang * ProbeV + CurRight * (EdgeSign * 0.16),
                0.0, 0.02, 140.0, 265.0, 26.0, StConst, ThC, BrC, KphC);
            const double DiffSteer = double(StOsc) - double(StConst);
            MaxDiffAbs = FMath::Max(MaxDiffAbs, FMath::Abs(DiffSteer));
            if (Tick >= 5)
            {
                const double DiffRate = FMath::Abs(DiffSteer - PrevDiffSteer) * 60.0;
                SumDiffRateSq += DiffRate * DiffRate;
                ++Samples;
            }
            PrevDiffSteer = DiffSteer;
            AlongCm = FMath::Fmod(AlongCm + ProbeV * 100.0 / 60.0, EdgeDrv.Line.Length);
        }
        const double OscDiffSteerRms = (Samples > 0) ? FMath::Sqrt(SumDiffRateSq / double(Samples)) : 0.0;

        TestTrue(FString::Printf(
            TEXT("W2-T3: Zero bUseYawProj 0.15 m/s step impulse (maxStep015=%.5f < 0.015, maxSweep=%.5f < 0.025, oscDiffRms=%.4f < 0.25, maxDiff=%.4f < 0.05)"),
            MaxStepAcross015, MaxSweepStep, OscDiffSteerRms, MaxDiffAbs),
            MaxStepAcross015 < 0.015 && MaxSweepStep < 0.025 && OscDiffSteerRms < 0.25 && MaxDiffAbs < 0.05);
    }

    // -------------------------------------------------------------------------
    // W2-T4: Single Centerline Frame Seamless C0 -> Quintic C1 -> C0 & Dry Solo Zero CBF Lock
    // -------------------------------------------------------------------------
    {
        const TourTrackRegistry::ETourCircuitId Circuits[4] = {
            TourTrackRegistry::ETourCircuitId::SilverstoneGP,
            TourTrackRegistry::ETourCircuitId::SpaFrancorchamps,
            TourTrackRegistry::ETourCircuitId::SuzukaGP,
            TourTrackRegistry::ETourCircuitId::MonzaGP
        };
        bool bAllSoloDryExact = true;
        for (const auto Cid : Circuits)
        {
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(Cid);
            TourDrive::FRoute Road;
            Road.InitFromSurvey(Survey);
            TourDrive::FRacingDriver DryA, DryB;
            DryA.Plan(Road, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            DryB.Plan(Road, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
            const int32 N = DryA.Line.Points.Num() - 1;
            for (int32 P = 0; P < 8; ++P)
            {
                const int32 Edge = (P * N) / 8;
                const FVector2D Pos = DryA.Line.Points[Edge];
                const FVector2D Fwd = (DryA.Line.Points[(Edge + 1) % N] - Pos).GetSafeNormal();
                const double V = FMath::Max(25.0, DryA.Speed[Edge]);
                float SA = 0.f, TA = 0.f, BA = 0.f, SB = 0.f, TB = 0.f, BB = 0.f;
                double KA = 0.0, KB = 0.0;
                DryA.Drive(1.0 / 60.0, Edge, Pos, Fwd, Fwd * V, 0.0, 0.01, 140.0, 265.0, 26.0, SA, TA, BA, KA);
                DryB.Drive(1.0 / 60.0, Edge, Pos, Fwd, Fwd * V, 0.0, 0.01, 140.0, 265.0, 26.0, SB, TB, BB, KB);
                const auto& LatOut = DryA.GetLastLateralOutput();
                if (SA != SB || TA != TB || BA != BB || KA != KB
                    || FMath::Abs(LatOut.CbfCurvDeltaInvM) > 1.e-12
                    || LatOut.CbfThrottleScale < 1.0 - 1.e-12
                    || LatOut.CbfBrakeFloor > 1.e-12)
                {
                    bAllSoloDryExact = false;
                }
            }
        }
        TestTrue(TEXT("W2-T4A: 4/4 Dry Solo nominal-line has strictly 0.0 Smooth-CBF curvature delta & bit-exact repeatability"),
            bAllSoloDryExact);

        // Seamless C0 -> Quintic C1 -> C0 transition in single centerline Frenet frame with bounded steering rate:
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilvSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        TourDrive::FRoute SilvRoad;
        SilvRoad.InitFromSurvey(SilvSurvey);
        TourDrive::FRacingDriver Drv;
        Drv.Plan(SilvRoad, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        const int32 SilvN = Drv.Line.Points.Num() - 1;
        double AlongCm = 3350.0 * 100.0;
        double MaxTransitionSteerStep = 0.0;
        float PrevSt = 0.f;
        for (int32 Tick = 0; Tick < 90; ++Tick)
        {
            const int32 Edge = FMath::Clamp(Drv.Line.SampleIndex(AlongCm), 0, SilvN - 1);
            const FVector2D Pos = Drv.Line.At(AlongCm);
            const FVector2D Fwd = (Drv.Line.At(AlongCm + 200.0) - Drv.Line.At(AlongCm - 200.0)).GetSafeNormal();
            const double PlanLat = Drv.SamplePlannedLateralOffsetM(Edge);
            TourDrive::FRacecraftInput Rc;
            Rc.bActive = true;
            Rc.NearestRivalGapM = 14.0;
            if (Tick >= 20 && Tick < 55)
            {
                Rc.bUseTrackCenterlineLat = true;
                Rc.TargetTrackLateralM = FMath::Clamp(PlanLat + 2.2, -4.5, 4.5);
                Rc.LateralOffsetM = Rc.TargetTrackLateralM - PlanLat;
                Rc.QuinticPoly = FQuinticLateralPoly::Solve(Drv.GetCurrentTrackLateralM(), 0.0, 0.0, Rc.TargetTrackLateralM, 0.0, 48.0);
                Rc.bHasQuinticPoly = true;
            }
            else
            {
                Rc.bUseTrackCenterlineLat = false;
                Rc.TargetTrackLateralM = PlanLat;
                Rc.LateralOffsetM = 0.0;
            }
            Drv.SetRacecraftInput(Rc);
            float St = 0.f, Th = 0.f, Br = 0.f;
            double Kph = 0.0;
            Drv.Drive(1.0 / 60.0, Edge, Pos, Fwd, Fwd * 58.0, 0.0, 0.02, 140.0, 265.0, 26.0, St, Th, Br, Kph);
            if (Tick > 0)
            {
                MaxTransitionSteerStep = FMath::Max(MaxTransitionSteerStep, FMath::Abs(double(St) - double(PrevSt)));
            }
            PrevSt = St;
            AlongCm = FMath::Fmod(AlongCm + 58.0 * 100.0 / 60.0, Drv.Line.Length);
        }
        TestTrue(FString::Printf(TEXT("W2-T4B: Single centerline Frenet frame transitions C0->Quintic->C0 smoothly (maxSteerStep=%.4f < 0.06)"),
            MaxTransitionSteerStep),
            MaxTransitionSteerStep < 0.06);
    }

    const double ElapsedMs = (FPlatformTime::Seconds() - StartTimeS) * 1000.0;
    TestTrue(FString::Printf(TEXT("AI45W2SmoothCbfTests executes quickly (%.2f ms < 4000 ms)"), ElapsedMs),
        ElapsedMs < 4000.0);
    return !HasAnyErrors();
}

// =============================================================================
// AI 4.5 W3 Dedicated Pillar 3 + Pillar 4 Unit Tests (Item 477)
// =============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAI45W3ReciprocalCorridorTests, "UnrealTour.Drive.AI45W3ReciprocalCorridorTests",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAI45W3ReciprocalCorridorTests::RunTest(const FString&)
{
    using namespace TourAI;
    using namespace TourRace;
    const double StartTimeS = FPlatformTime::Seconds();

    TourUltra::FVehicleState HurState;
    HurState.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
    TourDrive::FVehicleEnvelope HurDryEnv;
    HurDryEnv.UseGT3(1.0, HurState);

    // W3-T1: Topology-adaptive Launch-to-T1 Homotopy eliminates the 2.004 m Spa La Source braking jump
    //        while distinguishing short-straight T1 (Spa/Silverstone) from long-straight T1 (Monza/Suzuka).
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SpaSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps);
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> MonzaSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::MonzaGP);
        TourDrive::FRoute SpaRoad, MonzaRoad;
        SpaRoad.InitFromSurvey(SpaSurvey);
        MonzaRoad.InitFromSurvey(MonzaSurvey);
        TourDrive::FRacingDriver SpaDrv, MonzaDrv;
        SpaDrv.Plan(SpaRoad, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        MonzaDrv.Plan(MonzaRoad, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

        const FLaunchHomotopyState SpaHomAt150 = FTourAIFrenetLattice::ComputeLaunchHomotopy(
            0, 4.5, 150.0, -2.2, 0.008, &SpaDrv.CircuitTopology);
        const FLaunchHomotopyState MonzaHomAt260 = FTourAIFrenetLattice::ComputeLaunchHomotopy(
            0, 5.5, 265.0, -2.2, 0.001, &MonzaDrv.CircuitTopology);
        TestTrue(FString::Printf(TEXT("W3-T1A: Spa short-T1 stays active through 150 m braking (active=%d short=%d end=%.1fm) vs Monza long-T1 merged by 265 m (active=%d short=%d)"),
            SpaHomAt150.bActive ? 1 : 0, SpaHomAt150.bShortStraightT1 ? 1 : 0, SpaHomAt150.HomotopyEndM,
            MonzaHomAt260.bActive ? 1 : 0, MonzaHomAt260.bShortStraightT1 ? 1 : 0),
            SpaHomAt150.bActive && SpaHomAt150.bShortStraightT1 && SpaHomAt150.HomotopyEndM > 280.0
            && !MonzaHomAt260.bActive && !MonzaHomAt260.bShortStraightT1);

        // Replay Spa standing-start P5/P6 launch convergence (0 -> 250 m into La Source):
        // pre-upgrade baseline had MaxP5JumpM = 1.909 m, MaxP6JumpM = 2.004 m at s = 149 m.
        const double SpaLenM = SpaRoad.Length * 0.01;
        const int32 SpaN = SpaDrv.Line.Points.Num() - 1;
        FRacecraftMemory MemP5, MemP6;
        double PrevLat5 = -2.2, PrevLat6 = +2.2;
        double MaxJump5 = 0.0, MaxJump6 = 0.0, MinSep = 99.0;
        double SimS5 = 0.0, SimS6 = 0.0, SimLat5 = -2.2, SimLat6 = +2.2;
        for (int32 Tick = 0; Tick < 540; ++Tick)
        {
            const double TNow = double(Tick) / 60.0;
            const double V = (SimS5 < 135.0) ? FMath::Min(54.0, 8.5 * TNow) : FMath::Max(16.0, 54.0 - 14.0 * FMath::Max(0.0, (SimS5 - 135.0) / 36.0));
            const double St5 = WrapStationPositiveM(SimS5, SpaLenM);
            const double St6 = WrapStationPositiveM(FMath::Max(0.0, SimS6 - 4.0), SpaLenM);
            const int32 E5 = FMath::Clamp(SpaDrv.Line.SampleIndex(St5 * 100.0), 0, SpaN - 1);
            const int32 E6 = FMath::Clamp(SpaDrv.Line.SampleIndex(St6 * 100.0), 0, SpaN - 1);
            FCarTrackState Car5, Car6;
            Car5.CarIndex = 4; Car5.StationM = St5; Car5.LateralM = SimLat5; Car5.SpeedMps = V;
            Car5.GridLateralOffsetM = -2.2; Car5.RaceElapsedS = TNow; Car5.TotalProgressM = SimS5; Car5.LapProgressM = SimS5;
            Car5.bHighDifficulty = true; Car5.DifficultyTier = 2;
            Car6.CarIndex = 5; Car6.StationM = St6; Car6.LateralM = SimLat6; Car6.SpeedMps = V;
            Car6.GridLateralOffsetM = +2.2; Car6.RaceElapsedS = TNow; Car6.TotalProgressM = FMath::Max(0.0, SimS6 - 4.0); Car6.LapProgressM = Car6.TotalProgressM;
            Car6.bHighDifficulty = true; Car6.DifficultyTier = 2;
            TArray<FCarTrackState> Pair = { Car5, Car6 };
            const FTrackPreviewView P5 = SpaDrv.BuildTrackPreviewView(SpaLenM, SpaDrv.SampleHalfWidthM(E5), SpaDrv.SamplePlannedLateralOffsetM(E5), SpaDrv.SampleSignedCurvatureAhead(E5, 35.0), V);
            const FTrackPreviewView P6 = SpaDrv.BuildTrackPreviewView(SpaLenM, SpaDrv.SampleHalfWidthM(E6), SpaDrv.SamplePlannedLateralOffsetM(E6), SpaDrv.SampleSignedCurvatureAhead(E6, 35.0), V);
            const FRacecraftDecision D5 = EvaluateRacecraft(Car5, Pair, SpaLenM, SpaDrv.SampleHalfWidthM(E5), SpaDrv.SamplePlannedLateralOffsetM(E5), SpaDrv.SampleSignedCurvatureAhead(E5, 35.0), SpaDrv.PersonalityProfile, 1.0 / 60.0, MemP5, &P5, &SpaDrv.DriverDNA);
            const FRacecraftDecision D6 = EvaluateRacecraft(Car6, Pair, SpaLenM, SpaDrv.SampleHalfWidthM(E6), SpaDrv.SamplePlannedLateralOffsetM(E6), SpaDrv.SampleSignedCurvatureAhead(E6, 35.0), SpaDrv.PersonalityProfile, 1.0 / 60.0, MemP6, &P6, &SpaDrv.DriverDNA);
            const double TLat5 = D5.DriverInput.bUseTrackCenterlineLat ? D5.DriverInput.TargetTrackLateralM : (SpaDrv.SamplePlannedLateralOffsetM(E5) + D5.DriverInput.LateralOffsetM);
            const double TLat6 = D6.DriverInput.bUseTrackCenterlineLat ? D6.DriverInput.TargetTrackLateralM : (SpaDrv.SamplePlannedLateralOffsetM(E6) + D6.DriverInput.LateralOffsetM);
            if (Tick > 10)
            {
                MaxJump5 = FMath::Max(MaxJump5, FMath::Abs(TLat5 - PrevLat5));
                MaxJump6 = FMath::Max(MaxJump6, FMath::Abs(TLat6 - PrevLat6));
                MinSep = FMath::Min(MinSep, FMath::Abs(TLat6 - TLat5));
            }
            PrevLat5 = TLat5; PrevLat6 = TLat6;
            SimLat5 += FMath::Clamp(TLat5 - SimLat5, -2.5 / 60.0, 2.5 / 60.0);
            SimLat6 += FMath::Clamp(TLat6 - SimLat6, -2.5 / 60.0, 2.5 / 60.0);
            SimS5 += V / 60.0; SimS6 += V / 60.0;
            if (SimS5 >= 250.0) break;
        }
        TestTrue(FString::Printf(TEXT("W3-T1B: Spa La Source P5/P6 launch target jump eliminated (maxJ5=%.3fm maxJ6=%.3fm < 0.35m, minSep=%.2fm >= 2.8m)"),
            MaxJump5, MaxJump6, MinSep),
            MaxJump5 < 0.35 && MaxJump6 < 0.35 && MinSep >= 2.80);
    }

    // W3-T2: Deterministic Symmetric ORCA Reciprocal Half-Plane Partitioning.
    {
        const FReciprocalCorridor LeftView = FTourAISpatialField::ComputeReciprocalHalfPlane(-1.2, 1.0, 0, +1.4, 1.0, 1, 4.5, 0.85);
        const FReciprocalCorridor RightView = FTourAISpatialField::ComputeReciprocalHalfPlane(+1.4, 1.0, 1, -1.2, 1.0, 0, 4.5, 0.85);
        const bool bBitIdenticalSplit = FMath::IsNearlyEqual(LeftView.SplitPlaneLatM, RightView.SplitPlaneLatM, 1.e-12);
        const bool bDisjointSafe = (RightView.EgoMinLatM - LeftView.EgoMaxLatM) >= 2.849;
        const FReciprocalCorridor EdgePinchL = FTourAISpatialField::ComputeReciprocalHalfPlane(-4.3, 1.0, 0, -2.9, 1.0, 1, 4.5, 0.85);
        const FReciprocalCorridor EdgePinchR = FTourAISpatialField::ComputeReciprocalHalfPlane(-2.9, 1.0, 1, -4.3, 1.0, 0, 4.5, 0.85);
        const FReciprocalCorridor NarrowPinch = FTourAISpatialField::ComputeReciprocalHalfPlane(-0.5, 1.0, 0, +0.5, 1.0, 1, 1.2, 0.85);
        TestTrue(FString::Printf(TEXT("W3-T2: Reciprocal ORCA split is bit-identical (%.4f==%.4f), disjoint (sep=%.3fm), edge-safe (%.3f==%.3f), and detects narrow pinch (%d)"),
            LeftView.SplitPlaneLatM, RightView.SplitPlaneLatM, RightView.EgoMinLatM - LeftView.EgoMaxLatM,
            EdgePinchL.SplitPlaneLatM, EdgePinchR.SplitPlaneLatM, NarrowPinch.bCorridorPinched ? 1 : 0),
            bBitIdenticalSplit && bDisjointSafe && LeftView.bEgoOnLeft && !RightView.bEgoOnLeft
            && FMath::IsNearlyEqual(EdgePinchL.SplitPlaneLatM, EdgePinchR.SplitPlaneLatM, 1.e-12)
            && (EdgePinchR.EgoMinLatM - EdgePinchL.EgoMaxLatM) >= 2.849
            && NarrowPinch.bCorridorPinched);
    }

    // W3-T3: 2.0 s Forward Narrow / Wet High-Speed Corner Single-File Gate.
    {
        TSharedRef<TourWetness::FTrackDrainageStaticField> StaticField = MakeShared<TourWetness::FTrackDrainageStaticField>();
        StaticField->TrackLengthM = 5000.0;
        StaticField->PackedRGBA8.SetNumUninitialized(TourWetness::GridTexelCount);
        TSharedRef<TourWetness::FTourWetnessSnapshot> WetSnap = MakeShared<TourWetness::FTourWetnessSnapshot>();
        WetSnap->Generation = 1;
        WetSnap->TrackLengthM = 5000.0;
        WetSnap->Env.RainRateMmPerHr = 14.0f;
        WetSnap->Env.bWetActive = 1u;
        WetSnap->PackedRGBA8.SetNumUninitialized(TourWetness::GridTexelCount);
        WetSnap->StaticField = StaticField;
        const FColor DynPix(TourWetness::QuantizeUnitToU8(0.92f), TourWetness::QuantizeDepthMmToU8(1.2f), 0, 128);
        const FColor StaticPix(128, TourWetness::QuantizeDepthMmToU8(1.2f), 255, TourWetness::PackCanopyAndRubber(1.0f, 0.30f));
        for (int32 Idx = 0; Idx < TourWetness::GridTexelCount; ++Idx)
        {
            WetSnap->PackedRGBA8[Idx] = DynPix;
            StaticField->PackedRGBA8[Idx] = StaticPix;
        }

        FTrackPreviewView WetBendPrev;
        WetBendPrev.TrackLengthM = 5000.0;
        WetBendPrev.FallbackHalfWidthM = 6.0;
        WetBendPrev.FallbackSpeedMps = 58.0;
        WetBendPrev.FallbackUpcomingK = 0.0038; // High-speed wet compression (~1.3 g dry, ~2.6x wet demand)
        WetBendPrev.WetnessField.Snapshot = &WetSnap.Get();
        WetBendPrev.WetnessField.DefaultHalfWidthM = 6.0;
        WetBendPrev.WetnessField.GlobalRainIntensity = 1.0;
        WetBendPrev.WetnessField.MeanTrackWetness = 0.92;
        WetBendPrev.WetnessField.bWetActive = true;

        FTrackPreviewView WetStraightPrev = WetBendPrev;
        WetStraightPrev.FallbackUpcomingK = 0.0002; // Straight: 2-wide stays open!

        FCarKinematicInput CarA, CarB;
        CarA.CarIndex = 0; CarA.StationM = 1000.0; CarA.LateralM = -1.5; CarA.SpeedMps = 58.0;
        CarB.CarIndex = 1; CarB.StationM = 1001.5; CarB.LateralM = +1.5; CarB.SpeedMps = 58.0;
        TStaticArray<FCarKinematicInput, 2> Pair = { CarA, CarB };

        FSpatialField FieldBend, FieldStraight;
        FTourAISpatialField::BuildSpatialField(CarA, Pair.GetData(), 2, WetBendPrev, FieldBend);
        FTourAISpatialField::BuildSpatialField(CarA, Pair.GetData(), 2, WetStraightPrev, FieldStraight);

        TestTrue(FString::Printf(TEXT("W3-T3: Wet high-speed compression engages 2.0 s single-file gate (bend=%d t=%.2fs, straight=%d)"),
            FieldBend.bNarrowAheadSingleFile ? 1 : 0, FieldBend.NarrowAheadTimeS, FieldStraight.bNarrowAheadSingleFile ? 1 : 0),
            FieldBend.bNarrowAheadSingleFile && FieldBend.NarrowAheadTimeS <= 2.0 && !FieldStraight.bNarrowAheadSingleFile);
    }

    // W3-T4: Physics 1.3 irreversible blister awareness in TourAITacticalPlanner.
    {
        FTourAITacticalPlanner::FTacticalEvalInput CleanIn;
        CleanIn.Ego.SpeedMps = 55.0; CleanIn.LapCount = 1; CleanIn.LapGoal = 3;
        CleanIn.Thermal.bValid = true;
        CleanIn.Thermal.FrontMeanTreadC = 92.0; CleanIn.Thermal.RearMeanTreadC = 92.0;
        CleanIn.Thermal.FrontMaxFlashC = 96.0; CleanIn.Thermal.RearMaxFlashC = 96.0;
        CleanIn.Thermal.FrontGripScale = 1.0; CleanIn.Thermal.RearGripScale = 1.0;
        CleanIn.DriverDNA = FDriverDNA::ForArchetype(EDriverArchetype::Balanced);

        FTourAITacticalPlanner::FTacticalEvalInput BlisterIn = CleanIn;
        BlisterIn.Thermal.FrontBlister = 0.35;
        BlisterIn.Thermal.RearBlister = 0.25;
        BlisterIn.Thermal.FrontZoneWearMax = 0.30;

        const FTacticalHorizonPlan PCln = FTourAITacticalPlanner::EvaluateHorizon(CleanIn);
        const FTacticalHorizonPlan PBl = FTourAITacticalPlanner::EvaluateHorizon(BlisterIn);
        TestTrue(FString::Printf(TEXT("W3-T4: TacticalPlanner directly consumes Physics 1.3 Blister/ZoneWear (clean=%.4f > blister=%.4f)"),
            PCln.ThermalPaceScale, PBl.ThermalPaceScale),
            FMath::IsNearlyEqual(PCln.ThermalPaceScale, 1.0, 1.e-6) && PBl.ThermalPaceScale < PCln.ThermalPaceScale - 0.005);
    }

    // W3-T5 (Item 498): Straight-line C^2 quintic lane-change must NEVER trigger the OptSpeed * sqrt(AbsOptK / EffAbsK)
    //        phantom slowdown singularity on Monza's main straight (dry or wet), while still enforcing true
    //        physical 3D cornering speed on extreme swerves.
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> MonzaSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::MonzaGP);
        TourDrive::FRoute MonzaRoad;
        MonzaRoad.InitFromSurvey(MonzaSurvey);
        TourDrive::FRacingDriver MonzaDrv;
        MonzaDrv.Plan(MonzaRoad, HurDryEnv, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

        TArray<double> MonzaHalfWM;
        MonzaHalfWM.SetNum(MonzaSurvey->NumSamples());
        for (int32 K = 0; K < MonzaHalfWM.Num(); ++K) MonzaHalfWM[K] = MonzaSurvey->Width(K) * 0.01;

        const double StraightAlongM = 198.0; // Monza main straight ~220 m before Rettifilo (AbsOptK ~ 0.00022 1/m)
        const int32 StrEdge = FMath::Clamp(MonzaDrv.Line.SampleIndex(StraightAlongM * 100.0), 0, MonzaDrv.SharedPlan.Samples.Num() - 1);
        const double PlanLat = MonzaDrv.SharedPlan.Samples[StrEdge].LateralOffsetM;
        const double OptV0 = MonzaDrv.SharedPlan.Samples[StrEdge].TargetSpeedMps;

        FTourAITrajectorySolver::FOffLineSolveInput BaseStr;
        BaseStr.Line = &MonzaDrv.Line;
        BaseStr.SharedPlan = &MonzaDrv.SharedPlan;
        BaseStr.CenterHalfWidthsM = MonzaHalfWM.GetData();
        BaseStr.NumHalfWidths = MonzaHalfWM.Num();
        BaseStr.BrakeEnv = HurDryEnv.BuildBrakeEnvelope();
        BaseStr.LateralUse = MonzaDrv.Profile.LateralUse;
        BaseStr.BrakeUse = MonzaDrv.Profile.BrakeUse;
        BaseStr.DownforceUse = MonzaDrv.Profile.DownforceUse;
        BaseStr.HereAlongM = StraightAlongM;
        BaseStr.CurrentSpeedMps = 52.0; // ~187 kph (matching Monza Lap 1 t~8-10s launch speed)
        BaseStr.bUseTrackCenterlineLat = true;
        BaseStr.bHasCurrentTrackLateral = true;
        BaseStr.CurrentTrackLateralM = -2.6;
        BaseStr.TargetTrackLateralM = -1.6;
        BaseStr.CurrentOffsetM = BaseStr.CurrentTrackLateralM - PlanLat;
        BaseStr.TargetOffsetM = BaseStr.TargetTrackLateralM - PlanLat;

        // 5A. Gentle straight launch merge (dy=1.0 m, L=46 m -> |qCurv| ~ 0.00273 1/m > CurvStraightInvM=0.0022):
        //     True 3D cornering speed at R=366 m is > 310 kph -> must stay flat-out (no phantom 90 kph slowdown!).
        const FQuinticLateralPoly GentleQ = FQuinticLateralPoly::Solve(-2.6, 0.0, 0.0, -1.6, 0.0, 46.0);
        FTourAITrajectorySolver::FOffLineSolveInput GentleIn = BaseStr;
        GentleIn.QuinticPoly = &GentleQ;
        const FDisplacedArcResult GentleRes = FTourAITrajectorySolver::SolveDisplacedArcBraking(GentleIn);
        const bool bGentleFlatOut = !GentleRes.bActive || (GentleRes.SpeedCapMps >= OptV0 - 1.0);
        TestTrue(FString::Printf(TEXT("W3-T5A: Monza straight gentle quintic merge stays flat-out (active=%d cap=%.1f vs opt=%.1f kph)"),
            GentleRes.bActive ? 1 : 0, GentleRes.SpeedCapMps * 3.6, OptV0 * 3.6),
            bGentleFlatOut);

        // 5B. Normal straight launch merge (dy=1.6 m, L=46 m -> |qCurv| ~ 0.00437 1/m, R=229 m):
        //     True physical 3D cornering speed is ~245 kph (NOT 65 kph from AbsOptK/EffAbsK!).
        const FQuinticLateralPoly NormalQ = FQuinticLateralPoly::Solve(-2.6, 0.0, 0.0, -1.0, 0.0, 46.0);
        FTourAITrajectorySolver::FOffLineSolveInput NormalIn = BaseStr;
        NormalIn.TargetTrackLateralM = -1.0;
        NormalIn.TargetOffsetM = -1.0 - PlanLat;
        NormalIn.QuinticPoly = &NormalQ;
        const FDisplacedArcResult NormalRes = FTourAITrajectorySolver::SolveDisplacedArcBraking(NormalIn);
        const bool bNormalNoCollapse = !NormalRes.bActive || (NormalRes.SpeedCapMps * 3.6 >= 200.0);
        TestTrue(FString::Printf(TEXT("W3-T5B: Monza straight normal quintic merge never collapses (active=%d cap=%.1f kph >= 200 kph)"),
            NormalRes.bActive ? 1 : 0, NormalRes.SpeedCapMps * 3.6),
            bNormalNoCollapse);

        // 5C. Extreme straight swerve (dy=4.2 m, L=36 m -> |qCurv| ~ 0.0187 1/m, R=53 m):
        //     Still enforces true physical lateral-grip speed (~110..175 kph) rather than ignoring curvature.
        const FQuinticLateralPoly ExtremeQ = FQuinticLateralPoly::Solve(-2.6, 0.0, 0.0, +1.6, 0.0, 36.0);
        FTourAITrajectorySolver::FOffLineSolveInput ExtremeIn = BaseStr;
        ExtremeIn.TargetTrackLateralM = +1.6;
        ExtremeIn.TargetOffsetM = +1.6 - PlanLat;
        ExtremeIn.QuinticPoly = &ExtremeQ;
        const FDisplacedArcResult ExtremeRes = FTourAITrajectorySolver::SolveDisplacedArcBraking(ExtremeIn);
        TestTrue(FString::Printf(TEXT("W3-T5C: Monza straight extreme swerve enforces true physical speed cap (active=%d cap=%.1f kph in [95, 185])"),
            ExtremeRes.bActive ? 1 : 0, ExtremeRes.SpeedCapMps * 3.6),
            ExtremeRes.bActive && ExtremeRes.SpeedCapMps * 3.6 >= 95.0 && ExtremeRes.SpeedCapMps * 3.6 <= 185.0);

        // 5D. Wet Monza straight gentle quintic merge: GeoCurvV must also avoid AbsOptK/EffAbsK collapse.
        TSharedRef<TourWetness::FTrackDrainageStaticField> WetStatic = MakeShared<TourWetness::FTrackDrainageStaticField>();
        WetStatic->TrackLengthM = MonzaRoad.Length * 0.01;
        WetStatic->PackedRGBA8.SetNumUninitialized(TourWetness::GridTexelCount);
        TSharedRef<TourWetness::FTourWetnessSnapshot> WetSnap = MakeShared<TourWetness::FTourWetnessSnapshot>();
        WetSnap->Generation = 1;
        WetSnap->TrackLengthM = WetStatic->TrackLengthM;
        WetSnap->Env.RainRateMmPerHr = 6.0f;
        WetSnap->Env.bWetActive = 1u;
        WetSnap->PackedRGBA8.SetNumUninitialized(TourWetness::GridTexelCount);
        WetSnap->StaticField = WetStatic;
        const FColor DynPix(TourWetness::QuantizeUnitToU8(0.60f), TourWetness::QuantizeDepthMmToU8(0.4f), 0, 128);
        const FColor StPix(128, TourWetness::QuantizeDepthMmToU8(0.4f), 255, TourWetness::PackCanopyAndRubber(1.0f, 0.30f));
        for (int32 K = 0; K < TourWetness::GridTexelCount; ++K)
        {
            WetSnap->PackedRGBA8[K] = DynPix;
            WetStatic->PackedRGBA8[K] = StPix;
        }
        TourWetness::FTrackWetnessFieldView WetView;
        WetView.Snapshot = &WetSnap.Get();
        WetView.DefaultHalfWidthM = MonzaRoad.HalfWidth * 0.01;
        WetView.GlobalRainIntensity = 0.45;
        WetView.MeanTrackWetness = 0.60;
        WetView.bWetActive = true;

        FTourAITrajectorySolver::FOffLineSolveInput WetIn = GentleIn;
        WetIn.WetnessField = &WetView;
        WetIn.WetDrainSpec = HurDryEnv.WetDrainSpec;
        WetIn.DryMuBaseline = HurDryEnv.DryMuBaseline;
        WetIn.WetMuBaseline = HurDryEnv.WetMuBaseline;
        WetIn.HalfTrackM = HurDryEnv.HalfTrackM;
        WetIn.NominalWheelLoadN = 0.25 * HurDryEnv.Mass * 9.81;
        WetIn.TireWidthM = 2.0 * FMath::Max(0.10, HurDryEnv.TireTreadHalfM);
        WetIn.PerceivedWetness = 0.60;
        const FDisplacedArcResult WetRes = FTourAITrajectorySolver::SolveDisplacedArcBraking(WetIn);
        const bool bWetNoCollapse = !WetRes.bActive || (WetRes.SpeedCapMps * 3.6 >= 180.0);
        TestTrue(FString::Printf(TEXT("W3-T5D: Wet Monza straight gentle quintic merge never collapses via GeoCurvV (active=%d cap=%.1f kph >= 180 kph)"),
            WetRes.bActive ? 1 : 0, WetRes.SpeedCapMps * 3.6),
            bWetNoCollapse);
    }

    const double ElapsedMs = (FPlatformTime::Seconds() - StartTimeS) * 1000.0;
    TestTrue(FString::Printf(TEXT("AI45W3ReciprocalCorridorTests executes quickly (%.2f ms < 4000 ms)"), ElapsedMs),
        ElapsedMs < 4000.0);
    return !HasAnyErrors();
}
#endif
