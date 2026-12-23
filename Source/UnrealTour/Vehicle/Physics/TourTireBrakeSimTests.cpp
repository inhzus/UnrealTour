#include "TourTireBrakeSim.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

namespace
{
void PrintSim(const TCHAR* Group, const FString& Text)
{
    UE_LOG(LogTemp, Display, TEXT("TOUR TIREBRAKE %s %s"), Group, *Text);
}

FString BrakeSummary(const TourTireBrakeSim::FStraightBrakeResult& R)
{
    return FString::Printf(TEXT("dist_m=%.3f time_s=%.3f front_share_max=%.4f front_share_min=%.4f pitch_deg=%.3f "
        "peak_load_N=%.1f max_slip_move=%.3f mean_slip_move=%.3f min_omega_ratio=%.3f locked=%d abs_active=%d "
        "disc_C=%.1f min_fade=%.3f finite=%d"),
        R.DistanceM, R.TimeS, R.PeakFrontShare, R.MinFrontShare, R.PeakPitchDeg, R.PeakLoadN,
        R.MaxSlipMove, R.MeanSlipMove, R.MinOmegaRatioMove, R.bLockedMove ? 1 : 0, R.bAbsActive ? 1 : 0,
        R.PeakDiscTempC, R.MinFade, R.bFinite ? 1 : 0);
}

TourTireBrakeSim::FSimConfig V2Config()
{
    TourTireBrakeSim::FSimConfig C = TourTireBrakeSim::FSimConfig::TireV2();
    return C;
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTireBrakeSimTest, "UnrealTour.Drive.TireBrakeSim",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourTireBrakeSimTest::RunTest(const FString&)
{
    using namespace TourTireBrakeSim;

    // 1. Straight-line calibrated envelope: compatibility and TireV2/ABS paths.
    {
        FSimConfig Compat = FSimConfig::ProductionCompat();
        FSimControls Brake;
        Brake.Brake = 1.;
        const auto C100 = RunStraightBrake(100., 120., Compat, Brake);
        const auto C200 = RunStraightBrake(200., 120., Compat, Brake);
        PrintSim(TEXT("compat"), FString::Printf(TEXT("brake100 %s"), *BrakeSummary(C100)));
        PrintSim(TEXT("compat"), FString::Printf(TEXT("brake200 %s"), *BrakeSummary(C200)));
        TestTrue(TEXT("Compat 100-0 within calibrated envelope"), FMath::Abs(C100.DistanceM - 32.17) < .15);
        TestTrue(TEXT("Compat 200-0 within calibrated envelope"), FMath::Abs(C200.DistanceM - 125.08) < .5);
        TestTrue(TEXT("Compat brake runs stay finite"), C100.bFinite && C200.bFinite && C100.PeakFrontShare > .50 && C100.PeakFrontShare < .80
            && C100.MinFrontShare > .45 && C100.MinFrontShare < .60);

        FSimConfig V2 = V2Config();
        const auto V100 = RunStraightBrake(100., 120., V2, Brake);
        const auto V200 = RunStraightBrake(200., 120., V2, Brake);
        PrintSim(TEXT("v2"), FString::Printf(TEXT("brake100 %s"), *BrakeSummary(V100)));
        PrintSim(TEXT("v2"), FString::Printf(TEXT("brake200 %s"), *BrakeSummary(V200)));
        TestTrue(TEXT("TireV2 100-0 within calibrated envelope"), FMath::Abs(V100.DistanceM - 32.17) < .15);
        TestTrue(TEXT("TireV2 200-0 within calibrated envelope"), FMath::Abs(V200.DistanceM - 125.08) < .5);
        TestTrue(TEXT("TireV2 100-0 remains in the reference band"), V100.DistanceM > 29. && V100.DistanceM < 37.);
        TestTrue(TEXT("TireV2 200-0 remains in the reference band"), V200.DistanceM > 115. && V200.DistanceM < 140.);
        TestTrue(TEXT("TireV2 single stop stays fade-free"), V100.MinFade > .99 && V100.PeakDiscTempC > 80.);
        TestTrue(TEXT("TireV2 brake runs stay finite"), V100.bFinite && V200.bFinite);
        TestTrue(TEXT("TireV2 front load share remains plausible"), V100.PeakFrontShare > .50 && V100.PeakFrontShare < .80
            && V100.MinFrontShare > .45 && V100.MinFrontShare < .60);
    }

    // 2. Lockup vs ABS in the full vehicle.
    {
        FSimConfig Abs = V2Config();
        FSimControls Brake;
        Brake.Brake = 1.;
        const auto WithAbs = RunStraightBrake(100., 120., Abs, Brake);
        Abs.bAbs = false;
        const auto WithoutAbs = RunStraightBrake(100., 120., Abs, Brake);
        PrintSim(TEXT("abs"), FString::Printf(TEXT("with_abs %s"), *BrakeSummary(WithAbs)));
        PrintSim(TEXT("abs"), FString::Printf(TEXT("without_abs %s"), *BrakeSummary(WithoutAbs)));
        TestTrue(TEXT("ABS keeps wheels spinning and slip bounded while moving"),
            !WithAbs.bLockedMove && WithAbs.MinOmegaRatioMove > .5 && WithAbs.MaxSlipMove < .35 && WithAbs.bAbsActive);
        TestTrue(TEXT("ABS off locks the wheels"), WithoutAbs.bLockedMove && WithoutAbs.MinOmegaRatioMove < .05 && WithoutAbs.MaxSlipMove > .8);
        TestTrue(TEXT("ABS shortens the stop compared with lockup"), WithAbs.DistanceM < WithoutAbs.DistanceM - .5);
        TestTrue(TEXT("ABS and lockup remain finite"), WithAbs.bFinite && WithoutAbs.bFinite);
    }

    // 3. Surface friction changes in full braking.
    {
        FSimControls Brake;
        Brake.Brake = 1.;
        const TourTire::ESurface Order[] = {TourTire::ESurface::DryAsphalt, TourTire::ESurface::Kerb,
            TourTire::ESurface::WetAsphalt, TourTire::ESurface::Gravel, TourTire::ESurface::Grass};
        double Distances[5] = {};
        for (int32 I = 0; I < 5; ++I)
        {
            FSimConfig C = V2Config();
            C.Surface = Order[I];
            C.bAbs = true;
            Distances[I] = RunStraightBrake(100., 120., C, Brake).DistanceM;
        }
        PrintSim(TEXT("surface"), FString::Printf(TEXT("brake100 dry=%.2f kerb=%.2f wet=%.2f gravel=%.2f grass=%.2f"),
            Distances[0], Distances[1], Distances[2], Distances[3], Distances[4]));
        TestTrue(TEXT("Braking distance increases as surface grip drops"),
            Distances[0] < Distances[1] && Distances[1] < Distances[2] && Distances[2] < Distances[3] && Distances[3] < Distances[4]);
        TestTrue(TEXT("Grass stop is substantially longer than dry"), Distances[4] > Distances[0] * 1.5);
        FSimConfig Wet = V2Config();
        Wet.Wetness = 1.;
        const double W100 = RunStraightBrake(100., 120., Wet, Brake).DistanceM;
        TestTrue(TEXT("Wetness lengthens braking on dry asphalt"), W100 > Distances[0] + .5 && W100 < Distances[4]);
    }

    // 4. Steady-state cornering / skidpad lateral grip and mirror symmetry.
    {
        FSimConfig C = V2Config();
        const auto Right = RunSteadyCorner(C, 25., 2., 4., 120.);
        const auto Left = RunSteadyCorner(C, 25., -2., 4., 120.);
        PrintSim(TEXT("corner"), FString::Printf(TEXT("v2 speed=25 steer=2 ay_g=%.4f yaw_dps=%.3f body_slip=%.3f front_slip=%.3f rear_slip=%.3f "
            "roll_deg=%.3f peak_load=%.1f max_util=%.4f"), Right.AvgAyG, Right.AvgYawDps, Right.AvgBodySlipDeg,
            Right.AvgFrontSlipDeg, Right.AvgRearSlipDeg, Right.MaxRollDeg, Right.PeakLoadN, Right.MaxUtilization));
        PrintSim(TEXT("corner"), FString::Printf(TEXT("mirror right_ay=%.4f left_ay=%.4f right_yaw=%.3f left_yaw=%.3f"),
            Right.AvgAyG, Left.AvgAyG, Right.AvgYawDps, Left.AvgYawDps));
        TestTrue(TEXT("Steady cornering is finite and produces lateral acceleration"),
            Right.bFinite && Left.bFinite && FMath::Abs(Right.AvgAyG) > .15 && FMath::Abs(Right.AvgAyG) < 1.5);
        TestTrue(TEXT("Steady cornering mirrors left/right"),
            FMath::Abs(Right.AvgAyG + Left.AvgAyG) < .005 && FMath::Abs(Right.AvgYawDps + Left.AvgYawDps) < .1);
        TestTrue(TEXT("Cornering stays inside the friction limit"), Right.MaxUtilization <= 1.005 && Right.MaxUtilization > .2);
        TestTrue(TEXT("Steady cornering keeps speed near target"), FMath::Abs(Right.AvgSpeedMps - 25.) < .5);
        const auto Soft = RunSteadyCorner(C, 25., 3., 4., 120.);
        PrintSim(TEXT("corner"), FString::Printf(TEXT("v2 speed=25 steer=3 ay_g=%.4f yaw_dps=%.3f body_slip=%.3f front_slip=%.3f rear_slip=%.3f"),
            Soft.AvgAyG, Soft.AvgYawDps, Soft.AvgBodySlipDeg, Soft.AvgFrontSlipDeg, Soft.AvgRearSlipDeg));
        TestTrue(TEXT("Larger steer angle increases lateral grip"), FMath::Abs(Soft.AvgAyG) > FMath::Abs(Right.AvgAyG) && FMath::Abs(Soft.AvgAyG) > .3);
        TestTrue(TEXT("Higher lateral load produces bounded body slip"), FMath::Abs(Soft.AvgBodySlipDeg) < 6. && Soft.bFinite);
    }

    // 5. Combined braking in a corner: lateral grip is traded for braking in
    // FrictionEllipse mode while the car stays stable.
    {
        auto CornerBrakeStudy = [](const FSimConfig& Cfg, bool bBrake, double& OutAy, double& OutDecel, double& OutLatForce, bool& bFinite)
        {
            FSimState S;
            InitSimState(S, Cfg, 25.);
            FSimControls C;
            C.SteerDeg = 2.;
            if (bBrake) C.Brake = .8; else C.SpeedHoldMps = 25.;
            double SumAy = 0., SumLat = 0., V0 = S.Body.V.X;
            bool bOk = true;
            const int32 Steps = 120; // 0.25 s window, speed change small
            for (int32 K = 0; K < Steps; ++K)
            {
                const FSimStepOutput O = StepSim(S, Cfg, C, 1. / 480.);
                const double Ay = FMath::Abs(S.Body.W.Z * S.Body.V.Size2D());
                SumAy += Ay;
                double Lat = 0.;
                for (int32 I = 0; I < 4; ++I) Lat += FMath::Abs(O.Wheel[I].Fy);
                SumLat += Lat;
                if (!FMath::IsFinite(O.Force.X) || !FMath::IsFinite(O.Force.Y) || !FMath::IsFinite(S.Body.W.Z)) bOk = false;
            }
            OutAy = SumAy / Steps / 9.81;
            OutLatForce = SumLat / Steps;
            OutDecel = (V0 - S.Body.V.X) / (.25);
            bFinite = bOk;
        };
        FSimConfig C = V2Config();
        double CoastAy, CoastDecel, CoastLat, BrakeAy, BrakeDecel, BrakeLat;
        bool bCoastFinite, bBrakeFinite;
        CornerBrakeStudy(C, false, CoastAy, CoastDecel, CoastLat, bCoastFinite);
        CornerBrakeStudy(C, true, BrakeAy, BrakeDecel, BrakeLat, bBrakeFinite);
        PrintSim(TEXT("combined"), FString::Printf(TEXT("v2 coast ay_g=%.4f lat_N=%.1f brake ay_g=%.4f lat_N=%.1f decel_mps2=%.2f"),
            CoastAy, CoastLat, BrakeAy, BrakeLat, BrakeDecel));
        TestTrue(TEXT("Braking in a corner produces longitudinal deceleration"), BrakeDecel > 4. && BrakeDecel < 15.);
        TestTrue(TEXT("Friction-ellipse braking trades lateral force for braking"), BrakeLat < CoastLat * .85);
        TestTrue(TEXT("Corner braking stays finite"), bCoastFinite && bBrakeFinite);
        FSimConfig Compat = FSimConfig::ProductionCompat();
        double CCoastAy, CCoastDecel, CCoastLat, CBrakeAy, CBrakeDecel, CBrakeLat;
        bool bCF1, bCF2;
        CornerBrakeStudy(Compat, false, CCoastAy, CCoastDecel, CCoastLat, bCF1);
        CornerBrakeStudy(Compat, true, CBrakeAy, CBrakeDecel, CBrakeLat, bCF2);
        PrintSim(TEXT("combined"), FString::Printf(TEXT("compat coast lat_N=%.1f brake lat_N=%.1f decel_mps2=%.2f"), CCoastLat, CBrakeLat, CBrakeDecel));
        TestTrue(TEXT("Lateral-priority compatibility retains more lateral force under braking than friction-ellipse"),
            CBrakeLat > BrakeLat && bCF1 && bCF2);
    }

    // 6. Combined-slip loss of lateral capacity with a locked rear axle
    // (handbrake) compared with ABS-braked cornering.
    {
        FSimState S;
        InitSimState(S, V2Config(), 25.);
        FSimControls C;
        C.SteerDeg = 2.;
        C.Handbrake = 1.;
        bool bFinite = true;
        bool bRearLocked = false;
        double FrontOmega = 0., RearOmega = 0.;
        for (int32 K = 0; K < 120; ++K)
        {
            const FSimStepOutput O = StepSim(S, V2Config(), C, 1. / 120.);
            if (!FMath::IsFinite(O.Force.X) || !FMath::IsFinite(O.Force.Y)) bFinite = false;
            bRearLocked = bRearLocked || O.Wheel[2].bLocked || O.Wheel[3].bLocked;
            FrontOmega = O.Wheel[0].Omega;
            RearOmega = O.Wheel[2].Omega;
        }
        PrintSim(TEXT("handbrake"), FString::Printf(TEXT("rear_locked=%d front_omega=%.2f rear_omega=%.2f finite=%d yaw_dps=%.2f"),
            bRearLocked ? 1 : 0, FrontOmega, RearOmega, bFinite ? 1 : 0, FMath::RadiansToDegrees(S.Body.W.Z)));
        TestTrue(TEXT("Handbrake locks the rear wheels but not the fronts"),
            bRearLocked && FMath::Abs(RearOmega) < FMath::Abs(FrontOmega) * .2 && bFinite);
    }

    // 7. Low-speed / no-slip stability and pull-away.
    {
        FSimConfig C = V2Config();
        FSimState Low;
        InitSimState(Low, C, 4.);
        Low.Body.V = FVector(4., .4, 0.);
        FSimControls None;
        FSimStepOutput First;
        bool bFinite = true;
        for (int32 K = 0; K < 480; ++K)
        {
            First = StepSim(Low, C, None, 1. / 240.);
            if (!FMath::IsFinite(First.Force.X) || !FMath::IsFinite(First.Force.Y) || !FMath::IsFinite(First.Force.Z)) bFinite = false;
        }
        TestTrue(TEXT("Low-speed sideways motion is stable and finite"),
            bFinite && FMath::IsFinite(Low.Body.V.X) && FMath::Abs(Low.Body.V.Y) <= .4 + .02);
        PrintSim(TEXT("lowspeed"), FString::Printf(TEXT("vx=%.3f vy=%.3f finite=%d"), Low.Body.V.X, Low.Body.V.Y, bFinite ? 1 : 0));

        FSimState Launch;
        InitSimState(Launch, C, 0.);
        FSimControls Gas;
        Gas.Pedal = .25;
        for (int32 K = 0; K < 240; ++K)
        {
            const FSimStepOutput O = StepSim(Launch, C, Gas, 1. / 240.);
            if (!FMath::IsFinite(O.Force.X) || !FMath::IsFinite(Launch.Body.V.X)) bFinite = false;
        }
        PrintSim(TEXT("lowspeed"), FString::Printf(TEXT("launch vx=%.3f speed=%.3f finite=%d"), Launch.Body.V.X, Launch.Body.V.Size2D(), bFinite ? 1 : 0));
        TestTrue(TEXT("Pull-away from rest is finite and accelerates"), bFinite && Launch.Body.V.X > .2);
    }

    // 8. Repeatability, reset and frame-rate independence 30-240 Hz.
    {
        FSimConfig C = V2Config();
        FSimControls Brake;
        Brake.Brake = 1.;
        const auto A = RunStraightBrake(100., 120., C, Brake);
        const auto B = RunStraightBrake(100., 120., C, Brake);
        TestTrue(TEXT("Repeated run is bit-identical"), A.DistanceM == B.DistanceM && A.TimeS == B.TimeS
            && A.PeakDiscTempC == B.PeakDiscTempC && A.MaxSlipMove == B.MaxSlipMove);
        double MinD = 1.e9, MaxD = 0.;
        double Distances[4] = {};
        int32 Idx = 0;
        for (int32 Hz : {30, 60, 120, 240})
        {
            const auto R = RunStraightBrake(100., Hz, C, Brake);
            Distances[Idx++] = R.DistanceM;
            MinD = FMath::Min(MinD, R.DistanceM);
            MaxD = FMath::Max(MaxD, R.DistanceM);
            PrintSim(TEXT("rate"), FString::Printf(TEXT("hz=%d brake100_m=%.3f max_slip=%.3f min_omega_ratio=%.3f abs=%d"),
                Hz, R.DistanceM, R.MaxSlipMove, R.MinOmegaRatioMove, R.bAbsActive ? 1 : 0));
        }
        const double BrakeSpread = (MaxD - MinD) / FMath::Max(1.e-9, MinD);
        TestTrue(TEXT("V2 braking distance converges across 30-240 Hz"), BrakeSpread < .013);

        double MinAy = 1.e9, MaxAy = -1.e9;
        for (int32 Hz : {30, 60, 120, 240})
        {
            const auto R = RunSteadyCorner(C, 25., 2., 3., double(Hz));
            MinAy = FMath::Min(MinAy, R.AvgAyG);
            MaxAy = FMath::Max(MaxAy, R.AvgAyG);
            PrintSim(TEXT("rate"), FString::Printf(TEXT("hz=%d corner_ay_g=%.5f yaw_dps=%.3f finite=%d"), Hz, R.AvgAyG, R.AvgYawDps, R.bFinite ? 1 : 0));
            TestTrue(TEXT("V2 cornering remains finite across rates"), R.bFinite);
        }
        const double CornerSpread = (MaxAy - MinAy) / FMath::Max(1.e-9, FMath::Abs(MinAy));
        PrintSim(TEXT("rate"), FString::Printf(TEXT("spread brake_pct=%.3f corner_pct=%.4f"), 100. * BrakeSpread, 100. * CornerSpread));
        TestTrue(TEXT("V2 cornering lateral acceleration converges across 30-240 Hz"), CornerSpread < .005);
    }

    // 9. Repeated stop thermal fade is also covered in UnrealTour.Drive.Braking;
    // here verify one stop does not fade but warms the tires and discs.
    {
        FSimConfig C = V2Config();
        FSimControls Brake;
        Brake.Brake = 1.;
        FSimState S;
        InitSimState(S, C, 100. / 3.6);
        double MaxDisc = 0., MaxTire = 0.;
        for (int32 K = 0; K < 120 * 8 && FMath::Abs(S.Body.V.X) > .05; ++K)
        {
            const FSimStepOutput O = StepSim(S, C, Brake, 1. / 120.);
            for (int32 I = 0; I < 4; ++I)
            {
                MaxDisc = FMath::Max(MaxDisc, O.Wheel[I].DiscTempC);
                MaxTire = FMath::Max(MaxTire, O.Wheel[I].TempC);
            }
        }
        PrintSim(TEXT("thermal"), FString::Printf(TEXT("single_stop max_disc_C=%.1f max_tire_C=%.1f"), MaxDisc, MaxTire));
        TestTrue(TEXT("Single stop heats brakes and tires without fading"), MaxDisc > C.BrakeSpec.InitialDiscC + 30. && MaxTire > 85. && C.BrakeSpec.FadeStartC > MaxDisc);
    }
    return true;
}
#endif
