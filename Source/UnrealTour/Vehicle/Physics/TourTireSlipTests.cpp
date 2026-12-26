#include "TourContact.h"
#include "TourContactSim.h"
#include "TourHaptics.h"
#include "TourBrakeController.h"
#include "TourTireMF62.h"
#include "TourWheelSlipTelemetry.h"
#include "../TourVehicleRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Item 202 — Unified Tire Slip / Burnout / Drift / Lockup Wave 1A + Item 206 Fix 1B
// Deterministic physics, thermal, visual-spin, FFB, haptics & Abs.Duty decay acceptance suite.
// Exercises every new/changed SI constant and RFC Item 198 Section 5.3 physics & haptics gate.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTireSlipWave1ATest,
    "UnrealTour.Drive.TireSlipWave1A",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTireSlipWave1ATest::RunTest(const FString&)
{
    const auto Print = [](const FString& Msg)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR TIRESLIP_W1A %s"), *Msg);
    };

    auto MakeActiveState = [](ETourVehicleId VehicleId, bool bTcOff, bool bAbsOff)
    {
        const TourVehicleRegistry::FVehicleEntry& Entry = TourVehicleRegistry::ByKind(VehicleId);
        const TourUltra::FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(Entry);
        TourUltra::FVehicleState VS;
        VS.ApplyProfile(Prof);
        VS.bContactFootprint = false;
        VS.bRoadRoughnessActive = false;
        VS.bUnsprungDynamics = false;
        VS.bWheelDynamics = true;
        VS.bSurfaceActive = true;
        VS.bSteeringActive = true;
        VS.bAeroGT = true;
        VS.bAssists = true;
        if (bTcOff)
        {
            VS.AssistConfig.TcLevel = 0.0;
            VS.AssistConfig.Tc2Level = 0.0;
            VS.AssistConfig.EscLevel = 0.0;
            VS.AssistConfig.LaunchLevel = 0.0;
        }
        if (bAbsOff)
        {
            TourBrakeController::ApplyAbsMode(VS.BrakeControllerConfig.Abs, TourBrakeController::EAbsMode::Off);
        }
        return VS;
    };

    auto MakeFlatBody = [](double MassKg, double SpeedMps, double YawAngleRad = 0.0)
    {
        TourContact::FBody B;
        B.X = FVector(0.0, 0.0, 0.50);
        // Velocity along +X, chassis rotated by YawAngleRad to create controlled sideslip.
        B.V = FVector(SpeedMps, 0.0, 0.0);
        B.W = FVector::ZeroVector;
        B.R = FQuat(FVector::UpVector, YawAngleRad);
        B.Moment = FVector(450.0, 1850.0, 2100.0);
        B.Gravity = -9.81;
        B.MassKg = MassKg;
        return B;
    };

    auto FlatSurface = [](FVector, double& Beyond) -> double
    {
        Beyond = -1.0;
        return 0.0;
    };

    // -------------------------------------------------------------------------
    // 1. Item 206 Fix 1B: Abs.Duty decays cleanly to 0.0 after abrupt brake release
    // -------------------------------------------------------------------------
    {
        using namespace TourBrakeController;
        FControllerConfig Cfg = FControllerConfig::ForGt3Vehicle(ETourVehicleId::HuracanGt3);
        FControllerState State;
        ResetState(State, Cfg, 120.0);

        FControllerInput In;
        In.SpeedMps = 50.0;
        In.WheelRadiusM = 0.340;
        In.Dt = 1.0 / 240.0;
        for (int32 I = 0; I < 4; ++I)
        {
            In.WheelSpeedMps[I] = 43.0;
            In.SlipRatio[I] = -0.14;
            In.TireCapacityN[I] = 4500.0;
            In.TireLoadN[I] = 3500.0;
            In.bAbsEnabled[I] = true;
        }

        // Apply full brake pedal so ABS engages and Abs.Duty rises well above 0.04.
        In.Pedal = 1.0;
        FControllerOutput OutBrake;
        for (int32 K = 0; K < 120; ++K) // 0.5 s
        {
            OutBrake = Step(State, Cfg, In);
        }
        const double PeakDuty = OutBrake.Wheel[0].AbsDuty;
        TestTrue(TEXT("ABS braking drives Abs.Duty > 0.40 before release"), PeakDuty > 0.40);

        // Abruptly release brake pedal (!bAbsAllowed) and verify smooth decay to exact 0.0.
        In.Pedal = 0.0;
        for (int32 I = 0; I < 4; ++I)
        {
            In.WheelSpeedMps[I] = 50.0;
            In.SlipRatio[I] = 0.0;
        }
        double PrevDuty = PeakDuty;
        bool bMonotoneDecay = true;
        bool bDecayStarted = false;
        FControllerOutput OutRel;
        for (int32 K = 0; K < 160; ++K) // ~0.67 s (tau = 1/20 = 50 ms -> <1e-4 by 0.46 s)
        {
            OutRel = Step(State, Cfg, In);
            if (!OutRel.bAnyAbsActive)
            {
                if (bDecayStarted && OutRel.Wheel[0].AbsDuty > PrevDuty + 1e-9)
                {
                    bMonotoneDecay = false;
                }
                bDecayStarted = true;
                PrevDuty = OutRel.Wheel[0].AbsDuty;
            }
        }
        Print(FString::Printf(TEXT("abs_duty peak=%.4f after_release=%.6f started=%d monotone=%d"),
            PeakDuty, OutRel.Wheel[0].AbsDuty, bDecayStarted ? 1 : 0, bMonotoneDecay ? 1 : 0));
        TestTrue(TEXT("Abs.Duty decays monotonically once !bAbsAllowed"), bDecayStarted && bMonotoneDecay);
        TestTrue(TEXT("Abs.Duty snaps cleanly to exact 0.0 after abrupt pedal release"),
            OutRel.Wheel[0].AbsDuty == 0.0 && OutRel.Wheel[1].AbsDuty == 0.0 &&
            OutRel.Wheel[2].AbsDuty == 0.0 && OutRel.Wheel[3].AbsDuty == 0.0 &&
            !OutRel.bAnyAbsActive);
    }

    // -------------------------------------------------------------------------
    // 2. High-Slip MF6.2 Tail (MaxWheelSpinEvalKappa = 1.50, MinCombinedWeightSpin = 0.14)
    // -------------------------------------------------------------------------
    {
        using namespace TourTireMF62;
        const FMF62Params RearP = FMF62Params::PirelliDheGT3Rear();

        // Check constants & bit-identical region boundary.
        TestEqual(TEXT("MaxWheelSpinEvalKappa == 1.50"), Constants::MaxWheelSpinEvalKappa, 1.50);
        TestEqual(TEXT("LegacyWheelSpinEvalKappa == 0.36"), Constants::LegacyWheelSpinEvalKappa, 0.36);
        TestEqual(TEXT("MinCombinedWeightSpin == 0.14"), Constants::MinCombinedWeightSpin, 0.14);

        FMF62Input In;
        In.LoadN = 3725.0;
        In.SlipAngleRad = -0.10; // ~5.7 deg right turn -> Fy > 0
        In.CamberRad = 0.0;
        In.ForwardSpeedMps = 25.0;
        In.PressureKPa = RearP.NominalPressureKPa;
        In.SurfaceMuScale = 1.0;

        // Normal racing kappa <= 0.36 stays well above MinCombinedWeightSpin (0.14).
        In.SlipRatio = 0.10;
        const FMF62Output OutPeak = Evaluate(In, RearP);
        In.SlipRatio = 0.36;
        const FMF62Output Out36 = Evaluate(In, RearP);
        In.SlipRatio = 0.90;
        const FMF62Output Out90 = Evaluate(In, RearP);
        In.SlipRatio = 1.50;
        const FMF62Output Out150 = Evaluate(In, RearP);
        // Braking lockup (negative kappa = -1.0) retains MinCombinedWeight (0.05) collapse.
        In.SlipRatio = -1.00;
        const FMF62Output OutLock = Evaluate(In, RearP);

        Print(FString::Printf(TEXT("mf62_tail Gy(0.10)=%.4f Gy(0.36)=%.4f Gy(0.90)=%.4f Gy(1.50)=%.4f Gy(-1.0)=%.4f Fx(1.50)/Dx=%.3f"),
            OutPeak.GyKappa, Out36.GyKappa, Out90.GyKappa, Out150.GyKappa, OutLock.GyKappa,
            Out150.FxN / FMath::Max(1.0, Out150.PeakForceXN)));
        TestTrue(TEXT("MF6.2 GyKappa decreases monotonically from peak to high-slip spin floor"),
            OutPeak.GyKappa > Out36.GyKappa && Out36.GyKappa > Out90.GyKappa && Out90.GyKappa >= Out150.GyKappa);
        TestTrue(TEXT("MF6.2 positive wheelspin floors smoothly at MinCombinedWeightSpin (0.14)"),
            FMath::IsNearlyEqual(Out150.GyKappa, Constants::MinCombinedWeightSpin, 1e-6) &&
            Out150.FyN > 0.0 && Out150.FxPureN > 0.55 * Out150.PeakForceXN && Out150.FxN > 0.50 * Out150.PeakForceXN);
        TestTrue(TEXT("MF6.2 braking lockup retains low lateral collapse (<= 0.10, below spin floor)"),
            OutLock.GyKappa < Constants::MinCombinedWeightSpin && OutLock.GyKappa >= Constants::MinCombinedWeight - 1e-9);
    }

    // -------------------------------------------------------------------------
    // 3. Standing WOT Burnout Rev-Flare, Thermal T_flash & Visual Spin (Huracan GT3 & Porsche 992)
    // -------------------------------------------------------------------------
    const ETourVehicleId BurnoutCars[2] = { ETourVehicleId::HuracanGt3, ETourVehicleId::Porsche992Gt3R };
    for (ETourVehicleId CarId : BurnoutCars)
    {
        TourUltra::FVehicleState VS = MakeActiveState(CarId, true /*bTcOff*/, false);
        TourUltra::FBattery Bat;
        const double RedlineRpm = VS.Profile.RedlineRpm;
        const double InitFlashC = VS.Thermal3Zone[2].MeanFlashC();

        // Stationary test bench (V=0 contacts) through TourContact::SolveClassified to test
        // pure standstill rev-flare, visual spin, auto-upshift hold, and 2.5 s T_flash rise.
        TourContact::FBody Body = MakeFlatBody(VS.Profile.MassKg, 0.0);
        TourContact::FControls Ctrl;
        Ctrl.Pedal = 1.0;
        Ctrl.Brake = 0.0;

        double PeakWheelOmega12 = 0.0;
        double PeakRpm12 = 0.0;
        float PeakBurnout12 = 0.0f;
        double PeakRearVisOmega12 = 0.0;
        double FrontVisOmegaAtLowSpeed = 0.0;
        bool bCapturedLowSpeedVisualParity = false;
        int32 GearAt12 = 0;
        double ClutchAt12 = 0.0;
        bool bAllLedgersValid = true;
        bool bAllFinite = true;

        constexpr double FrameDt = 1.0 / 60.0;
        for (int32 StepIdx = 0; StepIdx < 150; ++StepIdx) // 2.5 s total
        {
            const double T = double(StepIdx + 1) * FrameDt;
            // Pin horizontal chassis speed near 0 for clean standstill burnout check
            // while keeping full 4-wheel suspension/normal-load/contact physics live.
            Body.X.X = 0.0;
            Body.X.Y = 0.0;
            Body.V.X = 0.0;
            Body.V.Y = 0.0;
            Body.W = FVector::ZeroVector;

            TourContact::FResult Res;
            TourContact::SolveClassified(Body, Ctrl, Bat, FrameDt, 16, FlatSurface,
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                Res, &VS, [](const TourContact::FPoint&) { return int32(TourTire::ESurface::DryAsphalt); });

            if (!Res.Ledger.Validate(1e-5)) bAllLedgersValid = false;
            if (!FMath::IsFinite(VS.EngineRpm) || !FMath::IsFinite(VS.WheelOmega[2]) || !FMath::IsFinite(VS.WheelOmega[3]))
                bAllFinite = false;

            const double RearOmega = 0.5 * (Res.Power.Wheel[2].WheelOmegaRad + Res.Power.Wheel[3].WheelOmegaRad);
            const double RearVisOmega = 0.5 * (Res.Rotation[2] + Res.Rotation[3]) / FrameDt;
            const double FrontVisOmega = 0.5 * (FMath::Abs(Res.Rotation[0]) + FMath::Abs(Res.Rotation[1])) / FrameDt;
            const float BurnInt = FMath::Max(Res.SlipTelemetry.Wheel[2].BurnoutIntensity,
                Res.SlipTelemetry.Wheel[3].BurnoutIntensity);

            if (T <= 1.2 + 1e-6)
            {
                PeakWheelOmega12 = FMath::Max(PeakWheelOmega12, RearOmega);
                PeakRpm12 = FMath::Max(PeakRpm12, Res.Power.EngineRpm);
                PeakBurnout12 = FMath::Max(PeakBurnout12, BurnInt);
                PeakRearVisOmega12 = FMath::Max(PeakRearVisOmega12, RearVisOmega);
                GearAt12 = Res.Power.Gear;
                ClutchAt12 = Res.Power.ClutchEngagement;
                if (RearVisOmega >= 60.0 && !bCapturedLowSpeedVisualParity)
                {
                    FrontVisOmegaAtLowSpeed = FrontVisOmega;
                    bCapturedLowSpeedVisualParity = true;
                }
            }
        }

        const double FinalFlashC = 0.5 * (VS.Thermal3Zone[2].MeanFlashC() + VS.Thermal3Zone[3].MeanFlashC());
        const double DeltaFlashC = FinalFlashC - InitFlashC;
        const FString CarName = (CarId == ETourVehicleId::HuracanGt3) ? TEXT("HuracanGT3") : TEXT("Porsche992GT3R");
        Print(FString::Printf(TEXT("burnout_%s peakOmega1.2s=%.2f peakRpm1.2s=%.0f/%.0f burnInt=%.3f gear=%d clutch=%.2f visRear=%.1f visFront=%.2f dFlash=+%.1fC"),
            *CarName, PeakWheelOmega12, PeakRpm12, RedlineRpm, PeakBurnout12, GearAt12, ClutchAt12,
            PeakRearVisOmega12, FrontVisOmegaAtLowSpeed, DeltaFlashC));

        TestTrue(FString::Printf(TEXT("%s burnout finite & FForceLedger valid"), *CarName), bAllFinite && bAllLedgersValid);
        TestTrue(FString::Printf(TEXT("%s burnout WheelOmega > 65 rad/s within 1.2 s"), *CarName), PeakWheelOmega12 > 65.0);
        TestTrue(FString::Printf(TEXT("%s burnout EngineRpm flares within 300 RPM of redline within 1.2 s"), *CarName),
            PeakRpm12 >= RedlineRpm - 300.0);
        TestTrue(FString::Printf(TEXT("%s burnout BurnoutIntensity >= 0.80 within 1.2 s"), *CarName), PeakBurnout12 >= 0.80f);
        TestTrue(FString::Printf(TEXT("%s burnout holds 1st gear via slip-aware auto-upshift guard"), *CarName), GearAt12 == 1);
        TestTrue(FString::Printf(TEXT("%s burnout clutch reaches full lock (>= 0.95) at TC=0 WOT"), *CarName), ClutchAt12 >= 0.95);
        TestTrue(FString::Printf(TEXT("%s burnout visual wheel spin rear >= 60 rad/s & front <= 5 rad/s"), *CarName),
            bCapturedLowSpeedVisualParity && PeakRearVisOmega12 >= 60.0 && FrontVisOmegaAtLowSpeed <= 5.0);
        TestTrue(FString::Printf(TEXT("%s burnout T_flash rises >= +45 C within 2.5 s"), *CarName), DeltaFlashC >= 45.0);
    }

    // -------------------------------------------------------------------------
    // 4. Multi-Rate Stability (30 / 60 / 120 / 240 / 960 Hz) for 2-DOF Rev-Flare ODE
    // -------------------------------------------------------------------------
    {
        const int32 RatesHz[5] = { 30, 60, 120, 240, 960 };
        for (int32 Hz : RatesHz)
        {
            TourUltra::FVehicleState VS = MakeActiveState(ETourVehicleId::HuracanGt3, true, false);
            TourUltra::FBattery Bat;
            TourUltra::FContact C[4];
            for (int32 I = 0; I < 4; ++I)
            {
                C[I].LoadN = (I < 2) ? 2678.0 : 3698.0;
                C[I].SpeedMps = 0.0;
                C[I].Asphalt = true;
                C[I].SurfaceKind = int32(TourTire::ESurface::DryAsphalt);
            }
            const double Dt = 1.0 / double(Hz);
            const int32 Steps = FMath::RoundToInt(1.2 * double(Hz));
            double PeakRpm = 0.0;
            double PeakOmega = 0.0;
            bool bFinite = true;
            for (int32 K = 0; K < Steps; ++K)
            {
                const TourUltra::FOutput O = TourUltra::Step(C, 0.0, 1.0, 0.0, Bat, &VS, Dt);
                if (!FMath::IsFinite(O.EngineRpm) || !FMath::IsFinite(O.Wheel[2].WheelOmegaRad))
                {
                    bFinite = false;
                    break;
                }
                PeakRpm = FMath::Max(PeakRpm, O.EngineRpm);
                PeakOmega = FMath::Max(PeakOmega, O.Wheel[2].WheelOmegaRad);
            }
            Print(FString::Printf(TEXT("multirate_%dHz peakRpm=%.0f peakOmega=%.2f"), Hz, PeakRpm, PeakOmega));
            TestTrue(FString::Printf(TEXT("2-DOF rev-flare finite & reaches redline at %d Hz"), Hz),
                bFinite && PeakRpm >= VS.Profile.RedlineRpm - 300.0 && PeakOmega > 65.0);
        }
    }

    // -------------------------------------------------------------------------
    // 5. EV Su7Ultra Wheel-Coupled Rotor RPM Sync & TireWidthM Metadata Parity
    // -------------------------------------------------------------------------
    {
        TourUltra::FVehicleState VS = MakeActiveState(ETourVehicleId::Su7Ultra, true, false);
        TourUltra::FBattery Bat;
        TourUltra::FContact C[4];
        for (int32 I = 0; I < 4; ++I)
        {
            // Light rear load on low-grip wet/smooth patch so EV rear motors spin wheels at standstill.
            C[I].LoadN = 1800.0;
            C[I].SpeedMps = 0.0;
            C[I].Asphalt = true;
            C[I].GripScale = 0.35;
            C[I].SurfaceKind = int32(TourTire::ESurface::DryAsphalt);
        }
        TourUltra::FOutput OutEv;
        for (int32 K = 0; K < 120; ++K)
        {
            OutEv = TourUltra::Step(C, 0.0, 1.0, 0.0, Bat, &VS, 1.0 / 240.0);
        }
        const double ExpectedRearRpm = TourUltra::RearMotor.Rpm(OutEv.Wheel[2].WheelOmegaRad * VS.Profile.WheelRadiusM);
        Print(FString::Printf(TEXT("ev_su7 wheelOmegaRL=%.2f outRpmRL=%.0f expectedRpm=%.0f"),
            OutEv.Wheel[2].WheelOmegaRad, OutEv.Rpm[1], ExpectedRearRpm));
        TestTrue(TEXT("EV Su7Ultra Out.Rpm syncs with physical WheelOmega during wheelspin"),
            OutEv.Wheel[2].WheelOmegaRad > 20.0 && FMath::IsNearlyEqual(OutEv.Rpm[1], ExpectedRearRpm, 1.0));

        // Verify TireWidthMForCorner across all 3 vehicles.
        const auto Su7Prof = TourVehicleRegistry::MakeProfile(TourVehicleRegistry::ByKind(ETourVehicleId::Su7Ultra));
        const auto Gt3Prof = TourVehicleRegistry::MakeProfile(TourVehicleRegistry::ByKind(ETourVehicleId::HuracanGt3));
        const auto P992Prof = TourVehicleRegistry::MakeProfile(TourVehicleRegistry::ByKind(ETourVehicleId::Porsche992Gt3R));
        TestTrue(TEXT("Per-vehicle TireWidthM matches RFC Section 1.5 across all 3 cars"),
            FMath::IsNearlyEqual(Su7Prof.TireWidthMForCorner(0), 0.265, 1e-6) &&
            FMath::IsNearlyEqual(Su7Prof.TireWidthMForCorner(2), 0.305, 1e-6) &&
            FMath::IsNearlyEqual(Gt3Prof.TireWidthMForCorner(0), 0.305, 1e-6) &&
            FMath::IsNearlyEqual(Gt3Prof.TireWidthMForCorner(2), 0.325, 1e-6) &&
            FMath::IsNearlyEqual(P992Prof.TireWidthMForCorner(0), 0.318, 1e-6) &&
            FMath::IsNearlyEqual(P992Prof.TireWidthMForCorner(2), 0.358, 1e-6));
    }

    // -------------------------------------------------------------------------
    // 6. Standing-Start Hold (bStartHold == true): < 0.1 mm drift & 0.0 burnout intensity
    // -------------------------------------------------------------------------
    {
        TourUltra::FVehicleState VS = MakeActiveState(ETourVehicleId::HuracanGt3, true, false);
        TourUltra::FBattery Bat;
        TourContact::FBody Body = MakeFlatBody(VS.Profile.MassKg, 0.0);
        const FVector StartPos = Body.X;
        TourContact::FControls Ctrl;
        Ctrl.Pedal = 1.0;
        Ctrl.bStartHold = true;
        float MaxBurnout = 0.0f;
        double MaxRot = 0.0;
        for (int32 K = 0; K < 120; ++K) // 2.0 s under WOT hold
        {
            TourContact::FResult Res;
            TourContact::SolveClassified(Body, Ctrl, Bat, 1.0 / 60.0, 16, FlatSurface,
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                Res, &VS, [](const TourContact::FPoint&) { return int32(TourTire::ESurface::DryAsphalt); });
            Body.Advance(Res.Force, Res.Torque, 1.0 / 60.0);
            for (int32 I = 0; I < 4; ++I)
            {
                MaxBurnout = FMath::Max(MaxBurnout, Res.SlipTelemetry.Wheel[I].BurnoutIntensity);
                MaxRot = FMath::Max(MaxRot, FMath::Abs(Res.Rotation[I]));
            }
        }
        const double DriftMm = (Body.X - StartPos).Size2D() * 1000.0;
        Print(FString::Printf(TEXT("start_hold drift_mm=%.4f maxBurnout=%.4f maxRot=%.6f"), DriftMm, MaxBurnout, MaxRot));
        TestTrue(TEXT("Standing-start hold keeps < 0.1 mm drift, 0.0 burnout & 0.0 visual spin"),
            DriftMm < 0.1 && MaxBurnout == 0.0f && MaxRot == 0.0);
    }

    // -------------------------------------------------------------------------
    // 7. ABS-Off 150 km/h Front Lockup Visual Freeze (<= 1.0 rad/s) vs Bosch M5 ABS Cleanliness
    // -------------------------------------------------------------------------
    {
        // 7a. ABS OFF at 150 km/h (41.67 m/s): front rims freeze <= 1.0 rad/s & LockupIntensity >= 0.85.
        TourUltra::FVehicleState VSOff = MakeActiveState(ETourVehicleId::HuracanGt3, false, true /*bAbsOff*/);
        TourUltra::FBattery BatOff;
        TourContact::FBody BodyOff = MakeFlatBody(VSOff.Profile.MassKg, 41.67);
        TourContact::FControls CtrlBrake;
        CtrlBrake.Brake = 1.0;

        double MinFrontVisOmega = 1e9;
        float PeakFrontLockup = 0.0f;
        for (int32 K = 0; K < 45; ++K) // 0.75 s
        {
            TourContact::FResult Res;
            TourContact::SolveClassified(BodyOff, CtrlBrake, BatOff, 1.0 / 60.0, 16, FlatSurface,
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                Res, &VSOff, [](const TourContact::FPoint&) { return int32(TourTire::ESurface::DryAsphalt); });
            BodyOff.Advance(Res.Force, Res.Torque, 1.0 / 60.0);
            if (BodyOff.V.X > 10.0)
            {
                const double FrontVisOmega = 0.5 * (FMath::Abs(Res.Rotation[0]) + FMath::Abs(Res.Rotation[1])) * 60.0;
                MinFrontVisOmega = FMath::Min(MinFrontVisOmega, FrontVisOmega);
                PeakFrontLockup = FMath::Max(PeakFrontLockup,
                    FMath::Max(Res.SlipTelemetry.Wheel[0].LockupIntensity, Res.SlipTelemetry.Wheel[1].LockupIntensity));
            }
        }
        Print(FString::Printf(TEXT("abs_off_150kph minFrontVisOmega=%.3f peakFrontLockup=%.3f"),
            MinFrontVisOmega, PeakFrontLockup));
        TestTrue(TEXT("ABS-off 150 km/h front lockup freezes visual rim <= 1.0 rad/s & LockupIntensity >= 0.85"),
            MinFrontVisOmega <= 1.0 && PeakFrontLockup >= 0.85f);

        // 7b. Bosch M5 ABS Default from 250 -> 60 km/h (69.44 -> 16.67 m/s): LockupIntensity == 0.0 across all 4 wheels.
        for (ETourVehicleId CarId : BurnoutCars)
        {
            TourUltra::FVehicleState VSAbs = MakeActiveState(CarId, false, false /*ABS Default*/);
            TourUltra::FBattery BatAbs;
            TourContact::FBody BodyAbs = MakeFlatBody(VSAbs.Profile.MassKg, 69.44);
            float MaxAbsLockup = 0.0f;
            bool bAbsEngaged = false;
            for (int32 K = 0; K < 240 && BodyAbs.V.X > 16.67; ++K)
            {
                TourContact::FResult Res;
                TourContact::SolveClassified(BodyAbs, CtrlBrake, BatAbs, 1.0 / 60.0, 16, FlatSurface,
                    [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                    Res, &VSAbs, [](const TourContact::FPoint&) { return int32(TourTire::ESurface::DryAsphalt); });
                BodyAbs.Advance(Res.Force, Res.Torque, 1.0 / 60.0);
                if (Res.Power.bBrakeAbsActive) bAbsEngaged = true;
                for (int32 I = 0; I < 4; ++I)
                {
                    MaxAbsLockup = FMath::Max(MaxAbsLockup, Res.SlipTelemetry.Wheel[I].LockupIntensity);
                }
            }
            const FString CarName = (CarId == ETourVehicleId::HuracanGt3) ? TEXT("HuracanGT3") : TEXT("Porsche992GT3R");
            Print(FString::Printf(TEXT("bosch_m5_abs_%s engaged=%d maxLockup=%.5f endV=%.1f"),
                *CarName, bAbsEngaged ? 1 : 0, MaxAbsLockup, BodyAbs.V.X));
            TestTrue(FString::Printf(TEXT("%s Bosch M5 ABS 250->60 km/h keeps LockupIntensity == 0.0 across all 4 wheels"), *CarName),
                bAbsEngaged && MaxAbsLockup == 0.0f);
        }
    }

    // -------------------------------------------------------------------------
    // 8. Controlled 18-deg Drift (DriftIntensity >= 0.70) & Gravel / PavedRunoff Interop
    // -------------------------------------------------------------------------
    {
        // 8a. 18-deg yaw angle slide at 28 m/s.
        TourUltra::FVehicleState VSDrift = MakeActiveState(ETourVehicleId::HuracanGt3, true, false);
        TourUltra::FBattery BatDrift;
        const double YawRad = FMath::DegreesToRadians(18.0);
        TourContact::FBody BodyDrift = MakeFlatBody(VSDrift.Profile.MassKg, 28.0, YawRad);
        TourContact::FControls CtrlDrift;
        CtrlDrift.Pedal = 0.65;
        CtrlDrift.Steer = -14.0; // countersteer

        float PeakRearDrift = 0.0f;
        bool bLedgerOk = true;
        for (int32 K = 0; K < 20; ++K)
        {
            // Keep controlled 18 deg attitude to evaluate sustained steady drift telemetry.
            BodyDrift.V = FVector(28.0, 0.0, 0.0);
            BodyDrift.R = FQuat(FVector::UpVector, YawRad);
            BodyDrift.W = FVector::ZeroVector;
            TourContact::FResult Res;
            TourContact::SolveClassified(BodyDrift, CtrlDrift, BatDrift, 1.0 / 60.0, 16, FlatSurface,
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                Res, &VSDrift, [](const TourContact::FPoint&) { return int32(TourTire::ESurface::DryAsphalt); });
            if (!Res.Ledger.Validate(1e-5)) bLedgerOk = false;
            PeakRearDrift = FMath::Max(PeakRearDrift,
                FMath::Max(Res.SlipTelemetry.Wheel[2].DriftIntensity, Res.SlipTelemetry.Wheel[3].DriftIntensity));
        }
        Print(FString::Printf(TEXT("drift_18deg peakRearDrift=%.3f ledgerOk=%d"), PeakRearDrift, bLedgerOk ? 1 : 0));
        TestTrue(TEXT("Controlled 18-deg drift produces rear DriftIntensity >= 0.70 & valid ledger"),
            PeakRearDrift >= 0.70f && bLedgerOk);

        // 8b. Gravel Option B & PavedRunoff interop.
        TourUltra::FVehicleState VSGrav = MakeActiveState(ETourVehicleId::HuracanGt3, true, false);
        TourUltra::FBattery BatGrav;
        TourContact::FBody BodyGrav = MakeFlatBody(VSGrav.Profile.MassKg, 22.0);
        TourContact::FControls CtrlDrive;
        CtrlDrive.Pedal = 0.8;
        TourContact::FResult ResGrav;
        TourContact::SolveClassified(BodyGrav, CtrlDrive, BatGrav, 1.0 / 60.0, 16,
            [](FVector, double& Beyond) -> double { Beyond = 3.0; return 0.0; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
            ResGrav, &VSGrav, [](const TourContact::FPoint&) { return int32(TourTire::ESurface::Gravel); });
        TestTrue(TEXT("Gravel surface sets GravelDustIntensity > 0.50 & BurnoutIntensity == 0.0"),
            ResGrav.SlipTelemetry.Wheel[2].SurfaceKind == TourSlip::ESurfaceKind::Gravel &&
            ResGrav.SlipTelemetry.Wheel[2].GravelDustIntensity > 0.50f &&
            ResGrav.SlipTelemetry.Wheel[2].BurnoutIntensity == 0.0f);

        TourUltra::FVehicleState VSRunoff = MakeActiveState(ETourVehicleId::HuracanGt3, true, false);
        TourUltra::FBattery BatRunoff;
        TourContact::FResult ResRunoff;
        TourContact::SolveClassified(BodyGrav, CtrlDrive, BatRunoff, 1.0 / 60.0, 16,
            [](FVector, double& Beyond) -> double { Beyond = 3.0; return 0.0; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
            ResRunoff, &VSRunoff, [](const TourContact::FPoint&) { return int32(TourTire::ESurface::PavedRunoff); });
        TestTrue(TEXT("PavedRunoff surface sets SurfaceKind == PavedRunoff & GravelDustIntensity == 0.0"),
            ResRunoff.SlipTelemetry.Wheel[2].SurfaceKind == TourSlip::ESurfaceKind::PavedRunoff &&
            ResRunoff.SlipTelemetry.Wheel[2].GravelDustIntensity == 0.0f);
    }

    // -------------------------------------------------------------------------
    // 9. Upgraded Gamepad Haptics & DirectInput8 Front-Lockup FFB (RFC Section 4.2 & 5.3)
    // -------------------------------------------------------------------------
    {
        using namespace TourHaptics;
        FHapticsConfig Cfg;

        // 9a. Standstill burnout (SpeedMps == 0, BurnoutIntensity == 0.85) -> LeftLarge & RightLarge >= 0.30.
        FHapticsState BurnState;
        FHapticsInput BurnIn;
        BurnIn.SpeedMps = 0.0;
        BurnIn.WheelBurnout[2] = BurnIn.WheelBurnout[3] = 0.85;
        BurnIn.WheelVSlipLonMps[2] = BurnIn.WheelVSlipLonMps[3] = 20.0;
        BurnIn.WheelOmegaRad[2] = BurnIn.WheelOmegaRad[3] = 70.0;
        FHapticsOutput BurnOut;
        for (int32 K = 0; K < 18; ++K) BurnOut = Step(BurnIn, 1.0 / 60.0, Cfg, BurnState);
        Print(FString::Printf(TEXT("haptics_burnout LL=%.3f RL=%.3f LS=%.3f RS=%.3f"),
            BurnOut.LeftLarge, BurnOut.RightLarge, BurnOut.LeftSmall, BurnOut.RightSmall));
        TestTrue(TEXT("Standstill burnout drives LeftLarge & RightLarge >= 0.30"),
            BurnOut.LeftLarge >= 0.30f && BurnOut.RightLarge >= 0.30f);

        // 9b. Right-hand oversteer drift (RL loaded heavier than RR) -> LeftLarge > RightLarge * 1.25.
        FHapticsState DriftState;
        FHapticsInput DriftIn;
        DriftIn.SpeedMps = 28.0;
        DriftIn.WheelLoadN[0] = 3200.0; DriftIn.WheelLoadN[1] = 1600.0;
        DriftIn.WheelLoadN[2] = 5200.0; DriftIn.WheelLoadN[3] = 1800.0;
        DriftIn.WheelDrift[2] = 0.80; DriftIn.WheelDrift[3] = 0.80;
        FHapticsOutput DriftOut;
        for (int32 K = 0; K < 18; ++K) DriftOut = Step(DriftIn, 1.0 / 60.0, Cfg, DriftState);
        Print(FString::Printf(TEXT("haptics_drift_right LL=%.3f RL=%.3f ratio=%.3f"),
            DriftOut.LeftLarge, DriftOut.RightLarge,
            DriftOut.LeftLarge / FMath::Max(1e-5f, DriftOut.RightLarge)));
        TestTrue(TEXT("Right-hand oversteer drift drives LeftLarge > RightLarge * 1.25"),
            DriftOut.LeftLarge > DriftOut.RightLarge * 1.25f && DriftOut.LeftLarge > 0.15f);

        // 9c. ABS-off front-left lockup -> LeftSmall > RightSmall * 1.5 + heavy shudder bias.
        FHapticsState LockState;
        FHapticsInput LockIn;
        LockIn.SpeedMps = 35.0;
        LockIn.bAbsActive = false;
        LockIn.WheelLockup[0] = 0.90;
        FHapticsOutput LockOut;
        for (int32 K = 0; K < 18; ++K) LockOut = Step(LockIn, 1.0 / 60.0, Cfg, LockState);
        Print(FString::Printf(TEXT("haptics_fl_lock LS=%.3f RS=%.3f LL=%.3f RL=%.3f"),
            LockOut.LeftSmall, LockOut.RightSmall, LockOut.LeftLarge, LockOut.RightLarge));
        TestTrue(TEXT("ABS-off FL lockup drives LeftSmall > RightSmall * 1.5 and LeftLarge > RightLarge"),
            LockOut.LeftSmall > LockOut.RightSmall * 1.5f && LockOut.LeftSmall > 0.35f &&
            LockOut.LeftLarge > LockOut.RightLarge && LockOut.LeftLarge > 0.10f);

        // 9d. GravelDustIntensity alignment at low speed (wheelspin digging in gravel trap).
        FHapticsState GravState;
        FHapticsInput GravIn;
        GravIn.SpeedMps = 0.5;
        GravIn.WheelGravelDust[0] = GravIn.WheelGravelDust[2] = 0.80;
        FHapticsOutput GravOut;
        for (int32 K = 0; K < 18; ++K) GravOut = Step(GravIn, 1.0 / 60.0, Cfg, GravState);
        TestTrue(TEXT("GravelDustIntensity drives left-side gravel chatter even at low road speed"),
            GravOut.LeftLarge > 0.15f && GravOut.LeftSmall > 0.15f &&
            GravOut.RightLarge < 1e-4f && GravOut.RightSmall < 1e-4f);

        // 9e. DirectInput8 960 Hz front-lockup FFB chatter (<= 0.55 Nm, 22-32 Hz, 0 when ABS active).
        TestEqual(TEXT("Front-lockup FFB is 0.0 when ABS is active"),
            TourContactSim::ComputeFfbFrontLockupChatterNm(0.95, 0.95, true, 0.123), 0.0);
        TestEqual(TEXT("Front-lockup FFB is 0.0 at or below FfbFrontLockupOnset (0.25)"),
            TourContactSim::ComputeFfbFrontLockupChatterNm(0.25, 0.20, false, 0.123), 0.0);
        double PeakFfbLock = 0.0;
        int32 ZeroCrossings = 0;
        double PrevVal = 0.0;
        for (int32 K = 0; K < 480; ++K) // 0.5 s at 960 Hz (~32 Hz -> ~32 zero crossings)
        {
            const double Val = TourContactSim::ComputeFfbFrontLockupChatterNm(1.0, 0.0, false, double(K) / 960.0);
            PeakFfbLock = FMath::Max(PeakFfbLock, FMath::Abs(Val));
            if (K > 0 && PrevVal * Val < 0.0) ++ZeroCrossings;
            PrevVal = Val;
        }
        Print(FString::Printf(TEXT("ffb_front_lock peak=%.3fNm crossings_0.5s=%d"), PeakFfbLock, ZeroCrossings));
        TestTrue(TEXT("Front-lockup FFB is bounded <= 0.55 Nm and oscillates in 22-32 Hz band"),
            PeakFfbLock > 0.50 && PeakFfbLock <= TourContactSim::FfbFrontLockupMaxNm + 1e-9 &&
            ZeroCrossings >= 22 && ZeroCrossings <= 36);
    }

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
