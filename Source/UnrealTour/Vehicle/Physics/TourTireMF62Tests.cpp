#include "TourTireMF62.h"
#include "TourContact.h"
#include "TourSteering.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../Input/TourFfbChannel.h"
#include <limits>

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Step 13 Part 1 deterministic validation of the Huracan GT3 EVO2 Pirelli P Zero
// DHE Pacejka MF6.2 tire model: named SI constants, nominal mu ~1.58 & monotonic
// load sensitivity, load-dependent alpha_peak(F_z) migration, negative-camber
// thrust & outer-wheel peak grip gain, true pneumatic trail negative reversal
// (M_z peaking before F_y), smooth combined slip across 0-speed & +-90 deg, and
// 3-zone + flash-surface + brake-radiant rim-heat thermal dynamics.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourStep13TireMF62Test, "UnrealTour.Drive.Step13TireMF62",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourStep13TireMF62Test::RunTest(const FString&)
{
    using namespace TourTireMF62;
    const auto Print = [](const FString& Msg)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR STEP13_MF62 %s"), *Msg);
    };

    const FMF62Params Front = FMF62Params::PirelliDheGT3Front();
    const FMF62Params Rear = FMF62Params::PirelliDheGT3Rear();

    // 1. Named SI constants & GT3 Pirelli DHE preset checks.
    {
        TestEqual(TEXT("Front nominal load F_z0 = 2915 N"), Front.NominalLoadN, 2915.0, 1e-9);
        TestEqual(TEXT("Rear nominal load F_z0 = 3725 N"), Rear.NominalLoadN, 3725.0, 1e-9);
        TestEqual(TEXT("Pirelli DHE nominal lateral mu PDy1 = 1.58"), Front.PDy1, 1.58, 1e-9);
        TestEqual(TEXT("Pirelli DHE nominal longitudinal mu PDx1 = 1.56"), Front.PDx1, 1.56, 1e-9);
        TestTrue(TEXT("Lateral and longitudinal load sensitivity slopes are negative"),
            Front.PDy2 < 0.0 && Front.PDx2 < 0.0);
        TestTrue(TEXT("MF6.2 trail shape factor QCz1 > 1.0 enables negative reversal"),
            Front.QCz1 > 1.0);
        TestEqual(TEXT("Zero-slip pneumatic trail at F_z0 = 45.0 mm"),
            Front.QDz1 * Front.UnloadedRadiusM, 0.045, 1e-4);
    }

    // 2. Peak lateral mu (~1.58 at nominal load), monotonic load sensitivity, and load-dependent alpha_peak(F_z).
    {
        const double LoadsN[] = { 1500.0, 2915.0, 4500.0, 6000.0, 8000.0 };
        double PeakMu[UE_ARRAY_COUNT(LoadsN)] = {};
        double PeakAlphaDeg[UE_ARRAY_COUNT(LoadsN)] = {};
        double PeakFyN[UE_ARRAY_COUNT(LoadsN)] = {};

        for (int32 I = 0; I < UE_ARRAY_COUNT(LoadsN); ++I)
        {
            const double AlphaRad = FindPeakLateralSlipAngleRad(LoadsN[I], 0.0, Front, &PeakMu[I]);
            PeakAlphaDeg[I] = FMath::RadiansToDegrees(AlphaRad);
            PeakFyN[I] = PeakMu[I] * LoadsN[I];
        }

        double RearNomMu = 0.0;
        const double RearNomAlphaDeg = FMath::RadiansToDegrees(
            FindPeakLateralSlipAngleRad(Rear.NominalLoadN, 0.0, Rear, &RearNomMu));

        Print(FString::Printf(
            TEXT("lateral curve (front): 1500N(mu=%.3f,a=%.2fdeg) 2915N(mu=%.3f,a=%.2fdeg) 4500N(mu=%.3f,a=%.2fdeg) 6000N(mu=%.3f,a=%.2fdeg) 8000N(mu=%.3f,a=%.2fdeg) | rear 3725N(mu=%.3f,a=%.2fdeg)"),
            PeakMu[0], PeakAlphaDeg[0], PeakMu[1], PeakAlphaDeg[1],
            PeakMu[2], PeakAlphaDeg[2], PeakMu[3], PeakAlphaDeg[3],
            PeakMu[4], PeakAlphaDeg[4], RearNomMu, RearNomAlphaDeg));

        // Exact Pirelli DHE nominal mu match (~1.58 at 2915 N front and 3725 N rear).
        TestEqual(TEXT("Front nominal load (2915 N) peak lateral mu matches Pirelli DHE 1.58"),
            PeakMu[1], 1.58, 0.015);
        TestEqual(TEXT("Rear nominal load (3725 N) peak lateral mu matches Pirelli DHE 1.58"),
            RearNomMu, 1.58, 0.015);

        // Monotonic load sensitivity: mu decreases as F_z rises, while total Fy still rises.
        for (int32 I = 0; I + 1 < UE_ARRAY_COUNT(LoadsN); ++I)
        {
            TestTrue(TEXT("Peak lateral mu decreases monotonically with increasing vertical load"),
                PeakMu[I] > PeakMu[I + 1]);
            TestTrue(TEXT("Peak lateral force Fy increases monotonically with increasing vertical load"),
                PeakFyN[I] < PeakFyN[I + 1]);
        }

        // Load-dependent alpha_peak migration (not hardcoded 7.16 deg).
        TestTrue(TEXT("Nominal load alpha_peak sits near Pirelli DHE ~7.2 deg (6.5-8.0 deg)"),
            PeakAlphaDeg[1] >= 6.5 && PeakAlphaDeg[1] <= 8.0);
        for (int32 I = 0; I + 1 < UE_ARRAY_COUNT(LoadsN); ++I)
        {
            TestTrue(TEXT("alpha_peak migrates strictly upward with vertical load F_z"),
                PeakAlphaDeg[I + 1] > PeakAlphaDeg[I]);
        }
        TestTrue(TEXT("alpha_peak shifts by at least 3.0 deg from light (1500 N) to heavy (6000 N) load"),
            (PeakAlphaDeg[3] - PeakAlphaDeg[0]) >= 3.0);

        // Pure longitudinal peak mu match (~1.56 at nominal load) & load sensitivity.
        double BestLongMuNom = 0.0, BestLongMuHeavy = 0.0;
        for (int32 S = 1; S <= 300; ++S)
        {
            const double K = static_cast<double>(S) * 0.001;
            FMF62Input InNom;
            InNom.LoadN = Front.NominalLoadN;
            InNom.SlipRatio = K;
            InNom.ForwardSpeedMps = 40.0;
            BestLongMuNom = FMath::Max(BestLongMuNom, Evaluate(InNom, Front).FxN / InNom.LoadN);

            FMF62Input InHeavy = InNom;
            InHeavy.LoadN = 2.0 * Front.NominalLoadN;
            BestLongMuHeavy = FMath::Max(BestLongMuHeavy, Evaluate(InHeavy, Front).FxN / InHeavy.LoadN);
        }
        TestEqual(TEXT("Pure longitudinal peak mu at F_z0 matches ~1.56"), BestLongMuNom, 1.56, 0.015);
        TestTrue(TEXT("Pure longitudinal peak mu shows load sensitivity (heavy < nominal)"),
            BestLongMuHeavy < BestLongMuNom - 0.08);
    }

    // 3. Negative camber thrust, outer-wheel peak grip gain & exact L/R turn symmetry.
    {
        const double Camber3DegRad = FMath::DegreesToRadians(3.0);

        // Zero-slip camber thrust pushes toward lean direction (+Gamma -> +Fy, odd symmetric).
        FMF62Input ZeroSlipPos;
        ZeroSlipPos.LoadN = Front.NominalLoadN;
        ZeroSlipPos.CamberRad = +Camber3DegRad;
        ZeroSlipPos.ForwardSpeedMps = 40.0;
        const FMF62Output CamberThrustPos = Evaluate(ZeroSlipPos, Front);

        FMF62Input ZeroSlipNeg = ZeroSlipPos;
        ZeroSlipNeg.CamberRad = -Camber3DegRad;
        const FMF62Output CamberThrustNeg = Evaluate(ZeroSlipNeg, Front);

        TestTrue(TEXT("Positive camber (+3 deg) generates positive lateral camber thrust (> 80 N)"),
            CamberThrustPos.FyN > 80.0 && CamberThrustPos.FyN < 350.0);
        TestEqual(TEXT("Camber thrust is exact odd-symmetric with camber sign"),
            CamberThrustNeg.FyN, -CamberThrustPos.FyN, 1e-6);

        // Outer-wheel negative camber gain (leaning INTO right turn: Gamma = +3 deg, Alpha < 0).
        double MuFlat = 0.0, MuInward = 0.0, MuOutward = 0.0;
        FindPeakLateralSlipAngleRad(Front.NominalLoadN, 0.0, Front, &MuFlat);
        FindPeakLateralSlipAngleRad(Front.NominalLoadN, +Camber3DegRad, Front, &MuInward);
        FindPeakLateralSlipAngleRad(Front.NominalLoadN, -Camber3DegRad, Front, &MuOutward);

        Print(FString::Printf(TEXT("camber @ 2915N: thrust(+3deg)=%.1fN mu(0deg)=%.3f mu(inward 3deg)=%.3f (+%.1f%%) mu(outward 3deg)=%.3f"),
            CamberThrustPos.FyN, MuFlat, MuInward, 100.0 * (MuInward / MuFlat - 1.0), MuOutward));

        TestTrue(TEXT("Outer-wheel negative camber (+3 deg inward) increases peak lateral grip by 3-8%"),
            MuInward > MuFlat * 1.03 && MuInward < MuFlat * 1.09);
        TestTrue(TEXT("Wrong-way outward camber (-3 deg) reduces peak lateral grip below 0 deg"),
            MuOutward < MuFlat * 0.96);

        // Exact left/right symmetry: right turn (Alpha < 0, Gamma > 0) == negated left turn (Alpha > 0, Gamma < 0).
        FMF62Input RightTurn;
        RightTurn.LoadN = 4200.0;
        RightTurn.SlipAngleRad = -FMath::DegreesToRadians(6.0);
        RightTurn.CamberRad = +Camber3DegRad;
        RightTurn.ForwardSpeedMps = 45.0;

        FMF62Input LeftTurn = RightTurn;
        LeftTurn.SlipAngleRad = +FMath::DegreesToRadians(6.0);
        LeftTurn.CamberRad = -Camber3DegRad;

        const FMF62Output OutR = Evaluate(RightTurn, Front);
        const FMF62Output OutL = Evaluate(LeftTurn, Front);
        TestEqual(TEXT("Left/right cornering Fy is exact odd-symmetric"), OutL.FyN, -OutR.FyN, 1e-6);
        TestEqual(TEXT("Left/right cornering Mz is exact odd-symmetric"), OutL.AlignTorqueNm, -OutR.AlignTorqueNm, 1e-6);
        TestEqual(TEXT("Left/right cornering pneumatic trail is exact even-symmetric"),
            OutL.PneumaticTrailM, OutR.PneumaticTrailM, 1e-9);
    }

    // 4. Pneumatic trail negative sign reversal & M_z peaking BEFORE F_y peak.
    {
        double NomPeakMu = 0.0;
        const double AlphaPeakRad = FindPeakLateralSlipAngleRad(Front.NominalLoadN, 0.0, Front, &NomPeakMu);
        const double AlphaPeakDeg = FMath::RadiansToDegrees(AlphaPeakRad);

        // Zero-slip trail positive (~45 mm).
        FMF62Input ZeroIn;
        ZeroIn.LoadN = Front.NominalLoadN;
        ZeroIn.ForwardSpeedMps = 40.0;
        const double TrailZeroMm = Evaluate(ZeroIn, Front).PneumaticTrailM * 1000.0;
        TestEqual(TEXT("Zero-slip pneumatic trail at F_z0 is ~45 mm"), TrailZeroMm, 45.0, 0.5);

        double MaxMzNm = -1.0;
        double AlphaAtMaxMzDeg = 0.0;
        double TrailZeroCrossDeg = -1.0;
        double PrevTrail = 1.0;

        for (int32 Step = 1; Step <= 160; ++Step)
        {
            const double AlphaDeg = static_cast<double>(Step) * 0.1;
            FMF62Input In;
            In.LoadN = Front.NominalLoadN;
            In.SlipAngleRad = -FMath::DegreesToRadians(AlphaDeg);
            In.ForwardSpeedMps = 40.0;
            const FMF62Output O = Evaluate(In, Front);
            if (O.AlignTorqueNm > MaxMzNm)
            {
                MaxMzNm = O.AlignTorqueNm;
                AlphaAtMaxMzDeg = AlphaDeg;
            }
            if (TrailZeroCrossDeg < 0.0 && PrevTrail > 0.0 && O.PneumaticTrailM <= 0.0)
            {
                TrailZeroCrossDeg = AlphaDeg;
            }
            PrevTrail = O.PneumaticTrailM;
        }

        // Evaluate below peak (0.5x alpha_peak), past 1.2x alpha_peak, and at deep understeer (12 deg).
        FMF62Input BelowPeak;
        BelowPeak.LoadN = Front.NominalLoadN;
        BelowPeak.SlipAngleRad = -0.5 * AlphaPeakRad;
        BelowPeak.ForwardSpeedMps = 40.0;
        const FMF62Output OutBelow = Evaluate(BelowPeak, Front);

        FMF62Input PastPeak = BelowPeak;
        PastPeak.SlipAngleRad = -1.25 * AlphaPeakRad;
        const FMF62Output OutPast125 = Evaluate(PastPeak, Front);

        FMF62Input DeepSlide = BelowPeak;
        DeepSlide.SlipAngleRad = -FMath::DegreesToRadians(12.0);
        const FMF62Output OutDeep = Evaluate(DeepSlide, Front);

        // Also check heavy-load trail reversal (2x F_z0 = 5830 N).
        const double HeavyPeakRad = FindPeakLateralSlipAngleRad(2.0 * Front.NominalLoadN, 0.0, Front);
        FMF62Input HeavyPast;
        HeavyPast.LoadN = 2.0 * Front.NominalLoadN;
        HeavyPast.SlipAngleRad = -1.25 * HeavyPeakRad;
        HeavyPast.ForwardSpeedMps = 60.0;
        const FMF62Output OutHeavyPast = Evaluate(HeavyPast, Front);

        Print(FString::Printf(
            TEXT("pneumatic trail @ 2915N: t_p(0)=%.1fmm MzPeak=%.1fNm@%.2fdeg vs FyPeak@%.2fdeg | t_p zeroCross=%.2fdeg t_p(1.25*ap)=%.2fmm t_p(12deg)=%.2fmm Mz(12deg)=%.1fNm | heavy t_p(1.25*ap)=%.2fmm"),
            TrailZeroMm, MaxMzNm, AlphaAtMaxMzDeg, AlphaPeakDeg,
            TrailZeroCrossDeg, OutPast125.PneumaticTrailM * 1000.0,
            OutDeep.PneumaticTrailM * 1000.0, OutDeep.AlignTorqueNm,
            OutHeavyPast.PneumaticTrailM * 1000.0));

        TestTrue(TEXT("Pneumatic trail is strictly positive below peak slip (0.5x alpha_peak)"),
            OutBelow.PneumaticTrailM > 0.015);
        TestTrue(TEXT("Aligning torque M_z peaks strictly BEFORE lateral force F_y peak (>= 1.5 deg earlier)"),
            AlphaAtMaxMzDeg < AlphaPeakDeg - 1.5 && MaxMzNm > 60.0);
        TestTrue(TEXT("Pneumatic trail crosses zero near/past peak slip"),
            TrailZeroCrossDeg > AlphaAtMaxMzDeg && TrailZeroCrossDeg < 1.20 * AlphaPeakDeg);
        TestTrue(TEXT("Pneumatic trail turns NEGATIVE past 1.2x alpha_peak"),
            OutPast125.PneumaticTrailM < -0.001 && OutDeep.PneumaticTrailM < -0.005);
        TestTrue(TEXT("Aligning torque reverses sign at 12 deg understeer (steering goes light)"),
            OutDeep.AlignTorqueNm < 0.0);
        TestTrue(TEXT("Heavy-load (2x F_z0) pneumatic trail also reverses negative past 1.25x alpha_peak"),
            OutHeavyPast.PneumaticTrailM < 0.0);
    }

    // 5. Smooth combined slip across 0-speed and +-90 deg, friction-ellipse bound & NaN safety.
    {
        // Pure limits: GxAlpha == 1 at alpha=0, GyKappa == 1 at kappa=0.
        FMF62Input PureLong;
        PureLong.LoadN = 3500.0;
        PureLong.SlipRatio = -0.10;
        PureLong.SlipAngleRad = 0.0;
        PureLong.ForwardSpeedMps = 40.0;
        const FMF62Output OutPureLong = Evaluate(PureLong, Front);
        TestEqual(TEXT("Pure longitudinal has GxAlpha == 1.0"), OutPureLong.GxAlpha, 1.0, 1e-12);
        TestEqual(TEXT("Pure longitudinal Fx == FxPure"), OutPureLong.FxN, OutPureLong.FxPureN, 1e-9);

        FMF62Input PureLat;
        PureLat.LoadN = 3500.0;
        PureLat.SlipRatio = 0.0;
        PureLat.SlipAngleRad = -FMath::DegreesToRadians(6.0);
        PureLat.ForwardSpeedMps = 40.0;
        const FMF62Output OutPureLat = Evaluate(PureLat, Front);
        TestEqual(TEXT("Pure lateral has GyKappa == 1.0"), OutPureLat.GyKappa, 1.0, 1e-12);
        TestEqual(TEXT("Pure lateral Fy == FyPure"), OutPureLat.FyN, OutPureLat.FyPureN, 1e-9);

        // Trail braking reduces both Fx and Fy smoothly within the friction ellipse.
        FMF62Input TrailBrake = PureLat;
        TrailBrake.SlipRatio = -0.10;
        const FMF62Output OutTrail = Evaluate(TrailBrake, Front);
        TestTrue(TEXT("Trail braking reduces both longitudinal and lateral cosine weights (< 0.95)"),
            OutTrail.GxAlpha < 0.95 && OutTrail.GyKappa < 0.95);
        const double TrailEllipse = FMath::Sqrt(
            FMath::Square(OutTrail.FxN / OutTrail.PeakForceXN)
            + FMath::Square(OutTrail.FyN / OutTrail.PeakForceYN));
        TestTrue(TEXT("Trail braking stays inside friction ellipse (<= 1.0)"),
            TrailEllipse <= 1.0 + 1e-9);

        // Full wheel lockup (kappa = -1.0) collapses lateral grip (authentic lockup understeer).
        FMF62Input Lockup = PureLat;
        Lockup.SlipRatio = -1.0;
        const FMF62Output OutLockup = Evaluate(Lockup, Front);
        TestTrue(TEXT("Locked wheel (kappa=-1.0) collapses lateral force (< 25% of pure lateral)"),
            FMath::Abs(OutLockup.FyN) < 0.25 * FMath::Abs(OutPureLat.FyN));

        // Sweep 0-speed and full +-90 deg slip angles across kappa in {-1.5, -0.1, 0, +0.1, +1.5}: zero NaN/discontinuities.
        const double Kappas[] = { -1.5, -0.1, 0.0, 0.1, 1.5 };
        bool bAllFinite = true;
        bool bAllBounded = true;
        double MaxStepJumpN = 0.0;

        for (double K : Kappas)
        {
            double PrevFy = 0.0;
            bool bHasPrev = false;
            for (int32 Deg = -90; Deg <= 90; ++Deg)
            {
                FMF62Input In;
                In.LoadN = 3500.0;
                In.SlipRatio = K;
                In.SlipAngleRad = FMath::DegreesToRadians(static_cast<double>(Deg));
                In.CamberRad = FMath::DegreesToRadians(2.5);
                In.ForwardSpeedMps = 0.0; // zero-speed safety check
                const FMF62Output O = Evaluate(In, Front);

                if (!FMath::IsFinite(O.FxN) || !FMath::IsFinite(O.FyN)
                    || !FMath::IsFinite(O.PneumaticTrailM) || !FMath::IsFinite(O.AlignTorqueNm)
                    || !FMath::IsFinite(O.SlipPowerW))
                {
                    bAllFinite = false;
                }
                const double EMag = FMath::Sqrt(
                    FMath::Square(O.FxN / FMath::Max(1.0, O.PeakForceXN))
                    + FMath::Square(O.FyN / FMath::Max(1.0, O.PeakForceYN)));
                if (EMag > 1.0 + 1e-6)
                {
                    bAllBounded = false;
                }
                if (bHasPrev)
                {
                    MaxStepJumpN = FMath::Max(MaxStepJumpN, FMath::Abs(O.FyN - PrevFy));
                }
                PrevFy = O.FyN;
                bHasPrev = true;
            }
        }

        TestTrue(TEXT("Zero NaN/Inf across 0-speed and +-90 deg combined-slip sweep"), bAllFinite);
        TestTrue(TEXT("All +-90 deg combined-slip points remain inside friction ellipse"), bAllBounded);
        TestTrue(TEXT("No discontinuities in +-90 deg sweep (max 1-deg step < 1800 N)"),
            MaxStepJumpN < 1800.0);

        // Zero/negative/NaN load produces exact zero output safely.
        FMF62Input BadIn;
        BadIn.LoadN = std::numeric_limits<double>::quiet_NaN();
        BadIn.SlipAngleRad = 0.1;
        const FMF62Output BadOut = Evaluate(BadIn, Front);
        TestEqual(TEXT("NaN load produces exact 0 Fx"), BadOut.FxN, 0.0, 0.0);
        TestEqual(TEXT("NaN load produces exact 0 Fy"), BadOut.FyN, 0.0, 0.0);
    }

    // 6. 3-Zone (Inner/Middle/Outer) + Fast Flash-Surface + Brake-Radiant Rim-Heat Thermal Helper.
    {
        FThermal3ZoneParams TP;
        FThermal3ZoneState TS;
        TS.Init(85.0, 65.0, TP);

        // Straight-line with 3 deg inward negative camber heats Inner zone hotter than Outer zone.
        FThermal3ZoneInput CamberHeat;
        CamberHeat.SlipPowerW = 12000.0;
        CamberHeat.ForwardSpeedMps = 45.0;
        CamberHeat.InwardCamberRad = FMath::DegreesToRadians(3.0);
        CamberHeat.BrakeRotorTempC = 80.0;
        // 15 s Hangar-straight cruise (~675 m at 45 m/s) with 3 deg inward negative camber.
        for (int32 K = 0; K < 300; ++K)
        {
            StepThermal3Zone(TS, CamberHeat, TP, 0.05);
        }
        TestTrue(TEXT("Negative inward camber heats Inner tread zone hotter than Outer zone"),
            TS.TreadC[0] > TS.TreadC[2] + 1.5);

        // High-power lockup/spin burst spikes FlashC fast above bulk TreadC and penalizes grip transiently.
        FThermal3ZoneState FlashState;
        FlashState.Init(90.0, 70.0, TP);
        const double BaselineGrip = FlashState.EffectiveGripScale;
        FThermal3ZoneInput BurstIn;
        BurstIn.SlipPowerW = 80000.0; // heavy single-wheel lockup burst (4000 N x 20 m/s)
        BurstIn.ForwardSpeedMps = 20.0;
        BurstIn.BrakeRotorTempC = 350.0;
        StepThermal3Zone(FlashState, BurstIn, TP, 1.5);
        const double BurstFlashC = FlashState.MeanFlashC();
        const double BurstTreadC = FlashState.MeanTreadC();
        const double BurstGrip = FlashState.EffectiveGripScale;
        TestTrue(TEXT("Flash rubber skin heats faster than bulk tread during slip burst (> +10 C)"),
            BurstFlashC > BurstTreadC + 10.0);
        TestTrue(TEXT("Overheated flash surface transiently reduces effective grip scale"),
            BurstGrip < BaselineGrip - 0.03);

        // Cool cruise recovers flash temperature back toward bulk tread and restores grip.
        FThermal3ZoneInput CoolIn;
        CoolIn.SlipPowerW = 500.0;
        CoolIn.ForwardSpeedMps = 55.0;
        CoolIn.BrakeRotorTempC = 150.0;
        StepThermal3Zone(FlashState, CoolIn, TP, 6.0);
        TestTrue(TEXT("Flash surface cools back toward bulk tread and restores grip"),
            FlashState.MeanFlashC() < BurstFlashC - 15.0 && FlashState.EffectiveGripScale > BurstGrip);

        // Brake-radiant rim heat warms GasRimC and raises ideal-gas hot tire pressure.
        FThermal3ZoneState ColdBrake, HotBrake;
        ColdBrake.Init(80.0, 60.0, TP);
        HotBrake.Init(80.0, 60.0, TP);
        FThermal3ZoneInput ColdBrakeIn;
        ColdBrakeIn.SlipPowerW = 2000.0;
        ColdBrakeIn.ForwardSpeedMps = 40.0;
        ColdBrakeIn.BrakeRotorTempC = 60.0;
        FThermal3ZoneInput HotBrakeIn = ColdBrakeIn;
        HotBrakeIn.BrakeRotorTempC = 650.0; // FIA GT3 heavy braking rotor glow
        StepThermal3Zone(ColdBrake, ColdBrakeIn, TP, 30.0);
        StepThermal3Zone(HotBrake, HotBrakeIn, TP, 30.0);
        TestTrue(TEXT("Hot 650 C brake rotor heats rim/gas cavity and raises hot tire pressure"),
            HotBrake.GasRimC > ColdBrake.GasRimC + 5.0 && HotBrake.PressureKPa > ColdBrake.PressureKPa + 1.5);

        Print(FString::Printf(
            TEXT("thermal3zone: camber I/M/O=%.1f/%.1f/%.1fC | flashBurst=%.1fC vs tread=%.1fC grip=%.3f->%.3f | brakeRim gas=%.1f->%.1fC press=%.1f->%.1fkPa"),
            TS.TreadC[0], TS.TreadC[1], TS.TreadC[2],
            BurstFlashC, BurstTreadC, BurstGrip, FlashState.EffectiveGripScale,
            ColdBrake.GasRimC, HotBrake.GasRimC, ColdBrake.PressureKPa, HotBrake.PressureKPa));
    }

    // 7. Hard-physics audit checks: SolveSlipRatioForForce exact round-trip & Init() pressure consistency.
    {
        double PeakDx = 0.0;
        const double Fracs[] = { -0.99, -0.94, -0.80, -0.50, -0.25, 0.0, 0.25, 0.50, 0.80, 0.94, 0.99 };
        double MaxRelErr = 0.0;
        const double TestLoadN = 4800.0;
        const double TestCamber = FMath::DegreesToRadians(2.5);
        SolveSlipRatioForForce(0.0, TestLoadN, TestCamber, Constants::Gt3NominalPressureKPa, 1.0, Front, &PeakDx);
        for (double Frac : Fracs)
        {
            const double TargetFx = Frac * PeakDx;
            const double SolvedKappa = SolveSlipRatioForForce(
                TargetFx, TestLoadN, TestCamber, Constants::Gt3NominalPressureKPa, 1.0, Front);
            FMF62Input In;
            In.LoadN = TestLoadN;
            In.SlipRatio = SolvedKappa;
            In.SlipAngleRad = 0.0;
            In.CamberRad = TestCamber;
            In.ForwardSpeedMps = 45.0;
            In.PressureKPa = Constants::Gt3NominalPressureKPa;
            In.SurfaceMuScale = 1.0;
            const FMF62Output Out = Evaluate(In, Front);
            const double RelErr = FMath::Abs(Out.FxPureN - TargetFx) / FMath::Max(1.0, PeakDx);
            MaxRelErr = FMath::Max(MaxRelErr, RelErr);
        }
        TestTrue(TEXT("SolveSlipRatioForForce inverts MF6.2 pure longitudinal force to < 1e-4 relative error"),
            PeakDx > 6000.0 && MaxRelErr < 1.0e-4);

        // Init() and StepThermal3Zone() must use identical CavityGasRimWeight (zero initial pressure jump).
        FThermal3ZoneParams TP;
        FThermal3ZoneState SInit;
        SInit.Init(82.0, 66.0, TP);
        const double P0 = SInit.PressureKPa;
        FThermal3ZoneInput ZeroIn;
        ZeroIn.SlipPowerW = 0.0;
        ZeroIn.ForwardSpeedMps = 0.0;
        ZeroIn.BrakeRotorTempC = 66.0;
        StepThermal3Zone(SInit, ZeroIn, TP, 1.0e-4);
        TestTrue(TEXT("Thermal3Zone Init() matches StepThermal3Zone() cavity pressure formula (zero step jump)"),
            FMath::Abs(SInit.PressureKPa - P0) < 0.05);

        // Named GT3 static camber (Physics 1.1 SSOT), staggered front/rear sidewall stiffness, & cavity pressure constants match FIA GT3 Silverstone setup.
        TestEqual(TEXT("GT3 static front camber = -2.9 deg"), TourVehicle::Gt3Susp::StaticFrontCamberDeg, -2.9, 1e-9);
        TestEqual(TEXT("GT3 static rear camber = -2.6 deg"), TourVehicle::Gt3Susp::StaticRearCamberDeg, -2.6, 1e-9);
        TestEqual(TEXT("GT3 rear 325/705-18 PKy1 matches Gt3RearPKy1"), Rear.PKy1, Constants::Gt3RearPKy1, 1e-9);
        TestEqual(TEXT("GT3 rear 325/705-18 PKy2 matches Gt3RearPKy2"), Rear.PKy2, Constants::Gt3RearPKy2, 1e-9);
        TestEqual(TEXT("GT3 rear 325/705-18 PEy2 matches Gt3RearPEy2"), Rear.PEy2, Constants::Gt3RearPEy2, 1e-9);
        TestEqual(TEXT("Thermal3Zone CavityGasRimWeight = 0.65"), Constants::CavityGasRimWeight, 0.65, 1e-9);
        TestEqual(TEXT("GT3 shrouded wheel-arch convective tread cooling = 0.30 W/(K*m/s) per zone"), Constants::CoolSpeedZoneWPerKPerMps, 0.30, 1e-9);
        TestEqual(TEXT("GT3 shrouded wheel-arch convective carcass cooling = 0.16 W/(K*m/s)"), Constants::CarcassCoolSpeedWPerKPerMps, 0.16, 1e-9);
        TestEqual(TEXT("Low-mu surface shear compliance exponent = 1.0"), Constants::LowMuSurfaceStiffExponent, 1.0, 1e-9);

        // Low-mu off-asphalt shear compliance (e.g. grass SurfaceMuScale=0.30) must scale
        // zero-slip camber thrust and cornering stiffness proportionally while keeping dry asphalt exact.
        FMF62Input DryCamber;
        DryCamber.LoadN = Front.NominalLoadN;
        DryCamber.CamberRad = FMath::DegreesToRadians(3.0);
        DryCamber.ForwardSpeedMps = 40.0;
        DryCamber.SurfaceMuScale = 1.0;
        const FMF62Output DryOut = Evaluate(DryCamber, Front);
        FMF62Input GrassCamber = DryCamber;
        GrassCamber.SurfaceMuScale = 0.30;
        const FMF62Output GrassOut = Evaluate(GrassCamber, Front);
        TestTrue(TEXT("Off-asphalt low-mu surface scales camber thrust proportionally (no phantom grass thrust)"),
            GrassOut.FyN > 0.0 && FMath::IsNearlyEqual(GrassOut.FyN / FMath::Max(1.0, DryOut.FyN), 0.30, 0.03));
    }

    return true;
}

// Step 13 Production Integration Test: verifies Pacejka MF6.2 wired into the 960 Hz
// TourUltra / TourContact / TourSteering / FTourFfbChannel production loop:
//   1. Over-peak steering-lightening via pneumatic trail sign-reversal through Step 11B FFB;
//   2. Live 3-zone (Inner/Middle/Outer) + flash + brake-to-rim thermal evolution;
//   3. Straight-line camber symmetry & load-dependent alpha_peak(F_z) migration;
//   4. 30-240 Hz bit-identical determinism + SU7 Ultra & compat isolation.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourStep13TireIntegrationTest, "UnrealTour.Drive.Step13TireIntegration",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourStep13TireIntegrationTest::RunTest(const FString&)
{
    using namespace TourUltra;
    const FVehicleProfile Gt3Prof = TourVehicleRegistry::MakeProfile(
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
    const FVehicleProfile Su7Prof = TourVehicleRegistry::MakeProfile(
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::SU7Ultra));
    auto Flat = [](FVector, double& Beyond) { Beyond = -1.0; return 0.0; };
    auto MakeGt3Body = [&](double SpeedMps)
    {
        TourContact::FBody B;
        B.X = FVector(0.0, 0.0, 0.50);
        B.V = FVector(SpeedMps, 0.0, 0.0);
        B.W = FVector::ZeroVector;
        B.R = FQuat::Identity;
        B.Moment = FVector(472.3, 2331.3, 2725.7);
        B.Gravity = -9.81;
        B.MassKg = Gt3Prof.MassKg;
        return B;
    };
    auto Print = [](const FString& Msg)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR STEP13_INT %s"), *Msg);
    };

    // 1. Over-peak steering-lightening via pneumatic trail sign-reversal through 960 Hz FFB channel.
    {
        FTourFfbChannel FfbChan;
        double PeakRimNm = 0.0;
        double SteerAtPeakRimDeg = 0.0;
        double MinTrailMm = 1e9;
        double MaxTrailMm = -1e9;
        double UndersteerRimNm = 0.0;
        double UndersteerChannelRimNm = 0.0;
        double UndersteerTrailMm = 0.0;
        double AlphaAtPeakRimDeg = 0.0;
        double AlphaAtUndersteerDeg = 0.0;

        // Sweep steady turn-in from 1.0 deg up to 16.0 deg road-wheel steer at 140 km/h
        // so front tires pass cleanly from linear grip through peak slip into understeer.
        for (int32 SIdx = 1; SIdx <= 32; ++SIdx)
        {
            const double SteerDeg = 0.5 * static_cast<double>(SIdx);
            FVehicleState VS;
            VS.ApplyProfile(Gt3Prof);
            VS.AssistConfig.TcLevel = 0.0;
            VS.AssistConfig.EscLevel = 0.0;
            VS.Gear = 4; VS.PendingGear = 4; VS.ClutchEngagement = 1.0; VS.EngineRpm = 6200.0;
            TourContact::FBody B = MakeGt3Body(140.0 / 3.6);
            FBattery Pack;
            TourContact::FResult Res;
            // Short 0.25 s turn-in ramp at 120 Hz (8x 960 Hz substeps) captures true
            // high front slip angle understeer before speed decays away.
            for (int32 K = 0; K < 30; ++K)
            {
                TourContact::FControls C;
                C.Pedal = 0.35;
                C.Steer = SteerDeg;
                Res = TourContact::FResult{};
                TourContact::Solve(B, C, Pack, 1.0 / 120.0, 8, Flat,
                    [&](int32, double, const TourContact::FBody& StepB, const TourContact::FPoint*, const TourContact::FResult& StepR)
                    {
                        FTourFfbSnapshot Snap{};
                        Snap.bActive = 1;
                        Snap.SteeringWheelTorqueNm = StepR.Power.SteeringWheelTorqueNm;
                        Snap.FfbPeakTorqueNm = TourSteering::DefaultFfbPeakTorqueNm;
                        Snap.SpeedMps = StepB.V.Size2D();
                        FfbChan.Publish(Snap);
                    },
                    Res, &VS);
                B.Advance(Res.Force, Res.Torque, 1.0 / 120.0);
            }
            const double RimNm = Res.Power.SteeringWheelTorqueNm;
            const double OuterTrailMm = Res.Power.Wheel[0].PneumaticTrailM * 1000.0;
            const double MeanFrontAlphaDeg = FMath::Abs(FMath::RadiansToDegrees(
                0.5 * (Res.Power.Wheel[0].SlipAngleEffRad + Res.Power.Wheel[1].SlipAngleEffRad)));
            MaxTrailMm = FMath::Max(MaxTrailMm, OuterTrailMm);
            MinTrailMm = FMath::Min(MinTrailMm, OuterTrailMm);
            if (RimNm > PeakRimNm)
            {
                PeakRimNm = RimNm;
                SteerAtPeakRimDeg = SteerDeg;
                AlphaAtPeakRimDeg = MeanFrontAlphaDeg;
            }
            if (SIdx == 30) // 15.0 deg road-wheel steer -> deep front understeer
            {
                UndersteerRimNm = RimNm;
                UndersteerTrailMm = OuterTrailMm;
                AlphaAtUndersteerDeg = MeanFrontAlphaDeg;
                FTourFfbSnapshot ReadSnap{};
                FfbChan.ReadLatest(ReadSnap);
                UndersteerChannelRimNm = ReadSnap.SteeringWheelTorqueNm;
            }
        }
        const double LighteningRatio = (PeakRimNm - UndersteerRimNm) / FMath::Max(1e-6, PeakRimNm);
        Print(FString::Printf(
            TEXT("ffb_overpeak peak=%.2fNm@steer=%.1fdeg(alpha=%.2fdeg) understeer=%.2fNm(chan=%.2fNm)@alpha=%.2fdeg drop=%.1f%% trail=%.2f..%.2fmm(us=%.2fmm)"),
            PeakRimNm, SteerAtPeakRimDeg, AlphaAtPeakRimDeg,
            UndersteerRimNm, UndersteerChannelRimNm, AlphaAtUndersteerDeg,
            LighteningRatio * 100.0, MaxTrailMm, MinTrailMm, UndersteerTrailMm));
        TestTrue(TEXT("Front pneumatic trail starts > +20 mm and reverses strictly negative (< -2 mm) past peak slip"),
            MaxTrailMm > 20.0 && MinTrailMm < -2.0 && UndersteerTrailMm < -2.0);
        TestTrue(TEXT("960 Hz FFB steering-wheel torque lightens cleanly by >= 25% past peak slip during understeer while remaining self-centering (> 0 Nm)"),
            PeakRimNm > 5.0 && UndersteerRimNm > 0.5 && LighteningRatio >= 0.25 &&
            FMath::Abs(UndersteerChannelRimNm - UndersteerRimNm) < 0.25 &&
            AlphaAtUndersteerDeg > AlphaAtPeakRimDeg + 2.5);
    }

    // 2. Production 3-zone (I/M/O) + flash + brake-to-rim thermal coupling + straight camber symmetry.
    {
        // 2a. Straight-line cruise: static -3 deg camber is yaw-symmetric and heats Inner > Outer.
        FVehicleState VS;
        VS.ApplyProfile(Gt3Prof);
        VS.Gear = 4; VS.PendingGear = 4; VS.ClutchEngagement = 1.0; VS.EngineRpm = 6000.0;
        TourContact::FBody B = MakeGt3Body(50.0);
        FBattery Pack;
        TourContact::FResult Res;
        double MaxStraightYawDps = 0.0;
        double MaxStraightFfbNm = 0.0;
        for (int32 K = 0; K < 120; ++K)
        {
            TourContact::FControls C; C.Pedal = 0.30; C.Steer = 0.0;
            Res = TourContact::FResult{};
            TourContact::Solve(B, C, Pack, 1.0 / 60.0, 16, Flat,
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                Res, &VS);
            B.Advance(Res.Force, Res.Torque, 1.0 / 60.0);
            MaxStraightYawDps = FMath::Max(MaxStraightYawDps, FMath::Abs(FMath::RadiansToDegrees(B.W.Z)));
            MaxStraightFfbNm = FMath::Max(MaxStraightFfbNm, FMath::Abs(Res.Power.SteeringWheelTorqueNm));
        }
        TestTrue(TEXT("Static -3.0/-2.2 deg GT3 camber is perfectly symmetric on a straight line (zero yaw pull & zero FFB bias)"),
            MaxStraightYawDps < 0.05 && MaxStraightFfbNm < 0.05);

        // 2b. Sustained right-hand corner (Copse/Stowe proxy): outer FL heats hotter than inner FR,
        //     and high braking load migrates front EffectiveAlphaPeakDeg upward vs rear.
        FVehicleState VT;
        VT.ApplyProfile(Gt3Prof);
        VT.Gear = 4; VT.PendingGear = 4; VT.ClutchEngagement = 1.0; VT.EngineRpm = 6500.0;
        TourContact::FBody BT = MakeGt3Body(55.0);
        FBattery PackT;
        TourContact::FResult TurnRes;
        for (int32 K = 0; K < 300; ++K) // 5.0 s high-speed right-hander
        {
            TourContact::FControls C;
            C.Pedal = 0.45;
            C.Steer = 3.2; // right turn -> FL outer loaded, FR inner unloaded
            TurnRes = TourContact::FResult{};
            TourContact::Solve(BT, C, PackT, 1.0 / 60.0, 16, Flat,
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                TurnRes, &VT);
            BT.Advance(TurnRes.Force, TurnRes.Torque, 1.0 / 60.0);
        }
        const double FlTempC = TurnRes.Power.Wheel[0].TempC;
        const double FrTempC = TurnRes.Power.Wheel[1].TempC;
        const double FlAlphaPeak = TurnRes.Power.Wheel[0].EffectiveAlphaPeakDeg;
        const double FrAlphaPeak = TurnRes.Power.Wheel[1].EffectiveAlphaPeakDeg;
        TestTrue(TEXT("Sustained right-hand corner heats outer FL hotter than inner FR and migrates loaded FL alpha_peak upward"),
            FlTempC > FrTempC + 2.0 && FlAlphaPeak > FrAlphaPeak + 0.8);

        // 2c. Heavy braking heats cast-iron rotor -> warms TireGasRimC & raises TirePressureKPa.
        FVehicleState VB;
        VB.ApplyProfile(Gt3Prof);
        for (int32 I = 0; I < 4; ++I)
        {
            VB.BrakeControllerState.Thermal[I].DiscBulkC = 600.0;
            VB.BrakeControllerState.Thermal[I].DiscSurfaceC = 650.0;
        }
        const double InitGasRimC = VB.Thermal3Zone[0].GasRimC;
        const double InitPressKPa = VB.Thermal3Zone[0].PressureKPa;
        TourContact::FBody BB = MakeGt3Body(55.0);
        FBattery PackB;
        TourContact::FResult BrakeRes;
        for (int32 K = 0; K < 180; ++K) // 3.0 s hot-rotor soak
        {
            TourContact::FControls C; C.Pedal = 0.20;
            BrakeRes = TourContact::FResult{};
            TourContact::Solve(BB, C, PackB, 1.0 / 60.0, 16, Flat,
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                BrakeRes, &VB);
            BB.Advance(BrakeRes.Force, BrakeRes.Torque, 1.0 / 60.0);
        }
        Print(FString::Printf(
            TEXT("thermal_live straightYaw=%.4fdps | rightTurn FL=%.1fC(I/M/O=%.1f/%.1f/%.1f,aPk=%.2fdeg) vs FR=%.1fC(aPk=%.2fdeg) | brakeRim gas=%.1f->%.1fC press=%.1f->%.1fkPa"),
            MaxStraightYawDps, FlTempC,
            TurnRes.Power.Wheel[0].TireTempInnerC, TurnRes.Power.Wheel[0].TireTempMidC, TurnRes.Power.Wheel[0].TireTempOuterC,
            FlAlphaPeak, FrTempC, FrAlphaPeak,
            InitGasRimC, BrakeRes.Power.Wheel[0].TireGasRimC,
            InitPressKPa, BrakeRes.Power.Wheel[0].TirePressureKPa));
        TestTrue(TEXT("Hot 600 C cast-iron brake rotor warms rim/gas cavity and raises live hot tire pressure"),
            BrakeRes.Power.Wheel[0].TireGasRimC > InitGasRimC + 0.8 &&
            BrakeRes.Power.Wheel[0].TirePressureKPa > InitPressKPa + 0.25);
    }

    // 3. 30 / 60 / 120 / 240 Hz bit-identical determinism (960 Hz fixed inner step) + SU7/compat isolation.
    {
        const int32 Rates[] = { 30, 60, 120, 240 };
        uint64 Digests[4] = {};
        FVector FinalPos[4];
        double FinalTrail[4] = {};
        double FinalRimNm[4] = {};
        double FinalInnerC[4] = {};
        double FinalOuterC[4] = {};
        TourPhysics::FStepPolicy Policy;
        Policy.MaxSubstep = 1.0 / 960.0;
        Policy.MaxSubsteps = TourContact::MaxSubsteps;

        for (int32 R = 0; R < 4; ++R)
        {
            const int32 Hz = Rates[R];
            const double FrameDt = 1.0 / static_cast<double>(Hz);
            const TourPhysics::FSubstepPlan Plan = TourPhysics::PlanSubsteps(FrameDt, Policy);
            FVehicleState VS;
            VS.ApplyProfile(Gt3Prof);
            VS.bRoadRoughnessActive = true;
            VS.Gear = 4; VS.PendingGear = 4; VS.ClutchEngagement = 1.0; VS.EngineRpm = 6400.0;
            TourContact::FBody B = MakeGt3Body(50.0);
            FBattery Pack;
            TourContact::FResult LastRes;
            uint64 Hash = 14695981039346656037ull;
            for (int32 F = 0; F < Hz; ++F) // 1.0 s combined cornering + roughness
            {
                for (int32 S = 0; S < Plan.Substeps; ++S)
                {
                    TourContact::FControls C; C.Pedal = 0.40; C.Steer = 4.5;
                    LastRes = TourContact::FResult{};
                    TourContact::Solve(B, C, Pack, Plan.SubstepDt, 1, Flat,
                        [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                        LastRes, &VS);
                    B.Advance(LastRes.Force, LastRes.Torque, Plan.SubstepDt);
                    const double Vals[10] = {
                        B.X.X, B.X.Y, B.X.Z, B.V.X, B.V.Y,
                        LastRes.Power.Wheel[0].PneumaticTrailM,
                        LastRes.Power.SteeringWheelTorqueNm,
                        LastRes.Power.Wheel[0].TireTempInnerC,
                        LastRes.Power.Wheel[0].TireTempMidC,
                        LastRes.Power.Wheel[0].TireTempOuterC
                    };
                    Hash = TourPhysics::HashDoubles(Vals, UE_ARRAY_COUNT(Vals), Hash);
                }
            }
            Digests[R] = Hash;
            FinalPos[R] = B.X;
            FinalTrail[R] = LastRes.Power.Wheel[0].PneumaticTrailM;
            FinalRimNm[R] = LastRes.Power.SteeringWheelTorqueNm;
            FinalInnerC[R] = LastRes.Power.Wheel[0].TireTempInnerC;
            FinalOuterC[R] = LastRes.Power.Wheel[0].TireTempOuterC;
        }
        double MaxPosDiff = 0.0, MaxTrailDiff = 0.0, MaxRimDiff = 0.0, MaxTempDiff = 0.0;
        for (int32 R = 1; R < 4; ++R)
        {
            MaxPosDiff = FMath::Max(MaxPosDiff, (FinalPos[R] - FinalPos[0]).Size());
            MaxTrailDiff = FMath::Max(MaxTrailDiff, FMath::Abs(FinalTrail[R] - FinalTrail[0]));
            MaxRimDiff = FMath::Max(MaxRimDiff, FMath::Abs(FinalRimNm[R] - FinalRimNm[0]));
            MaxTempDiff = FMath::Max(MaxTempDiff, FMath::Max(
                FMath::Abs(FinalInnerC[R] - FinalInnerC[0]),
                FMath::Abs(FinalOuterC[R] - FinalOuterC[0])));
        }
        Print(FString::Printf(
            TEXT("determinism 30-240Hz digests=%llu/%llu/%llu/%llu maxPosDiff=%.3em maxTrailDiff=%.3em maxRimDiff=%.3eNm maxTempDiff=%.3eC"),
            Digests[0], Digests[1], Digests[2], Digests[3], MaxPosDiff, MaxTrailDiff, MaxRimDiff, MaxTempDiff));
        TestTrue(TEXT("Step 13 MF6.2 + 3-zone thermal + roughness is bit-identical across 30-240 Hz"),
            Digests[0] == Digests[1] && Digests[1] == Digests[2] && Digests[2] == Digests[3] &&
            MaxPosDiff == 0.0 && MaxTrailDiff == 0.0 && MaxRimDiff == 0.0 && MaxTempDiff == 0.0);

        // SU7 Ultra and -TourPhysicsCompat remain strictly isolated from GT3 MF6.2.
        FVehicleState Su7State, CompatState, Gt3State;
        Su7State.ApplyProfile(Su7Prof);
        CompatState.ResetCompat();
        Gt3State.ApplyProfile(Gt3Prof);
        TestTrue(TEXT("MF6.2 active for GT3 and disabled for SU7 Ultra and Compat rollback"),
            Gt3State.bUseTireMF62 && !Su7State.bUseTireMF62 && !CompatState.bUseTireMF62);
    }

    return true;
}
#endif
