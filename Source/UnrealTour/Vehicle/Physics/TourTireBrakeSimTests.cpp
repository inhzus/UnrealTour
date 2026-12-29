#include "TourContact.h"
#include "TourTire.h"
#include "TourBrakes.h"
#include "UltraDrive.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

namespace
{
void PrintSim(const TCHAR* Group, const FString& Text)
{
    UE_LOG(LogTemp, Display, TEXT("TOUR TIREBRAKE %s %s"), Group, *Text);
}

TourContact::FBody MakeProdBody(double SpeedMps)
{
    TourContact::FBody B;
    B.X = FVector(0., 0., .50);
    B.V = FVector(SpeedMps, 0., 0.);
    B.W = FVector::ZeroVector;
    B.R = FQuat::Identity;
    const double M = TourUltra::FSpec::Mass;
    B.Moment = FVector(M * (1.96 * 1.96 + .66 * .66) / 12.,
        M * (4.88 * 4.88 + .66 * .66) / 12., M * (4.88 * 4.88 + 1.96 * 1.96) / 12.);
    B.Gravity = -9.81;
    return B;
}

struct FProdBrakeResult
{
    double DistanceM = 0.;
    double TimeS = 0.;
    double PeakFrontShare = 0., MinFrontShare = 1.;
    double PeakDiscTempC = 0.;
    double MinFade = 1.;
    bool bAbsActive = false;
    bool bFinite = true;
};

FProdBrakeResult RunProdStraightBrake(double StartKph, double Hz, bool bCompat,
    bool bAbsEnabled, int32 SurfaceKind = 0, double Wetness = 0.)
{
    FProdBrakeResult Out;
    TourUltra::FVehicleState VS;
    if (bCompat) VS.ResetCompat();
    else VS.Reset();
    VS.BrakeControllerConfig.Abs.bEnabled = bAbsEnabled;

    TourContact::FBody Body = MakeProdBody(StartKph / 3.6);
    TourUltra::FBattery Pack;
    TourContact::FControls C;
    C.Brake = 1.;
    C.Wetness = Wetness;
    const bool bOff = (SurfaceKind == int32(TourTire::ESurface::Kerb) ||
        SurfaceKind == int32(TourTire::ESurface::Grass) ||
        SurfaceKind == int32(TourTire::ESurface::Gravel));
    auto Height = [bOff](FVector, double& Beyond) { Beyond = bOff ? 1. : -1.; return 0.; };
    auto Classify = [SurfaceKind](const TourContact::FPoint&) { return SurfaceKind; };

    const double Dt = 1. / Hz;
    const int32 Substeps = FMath::Clamp(FMath::CeilToInt32(960. / Hz), 1, 32);
    const double X0 = Body.X.X;
    for (int32 K = 0; K < FMath::RoundToInt32(20. * Hz) && Body.V.X > .05; ++K)
    {
        TourContact::FResult R;
        TourContact::SolveClassified(Body, C, Pack, Dt, Substeps, Height,
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
            R, &VS, Classify);
        const double FrontLoad = R.Tires[0].LoadN + R.Tires[1].LoadN;
        const double TotalLoad = FrontLoad + R.Tires[2].LoadN + R.Tires[3].LoadN;
        if (TotalLoad > 100.)
        {
            const double Share = FrontLoad / TotalLoad;
            Out.PeakFrontShare = FMath::Max(Out.PeakFrontShare, Share);
            Out.MinFrontShare = FMath::Min(Out.MinFrontShare, Share);
        }
        for (int32 I = 0; I < 4; ++I)
        {
            Out.PeakDiscTempC = FMath::Max(Out.PeakDiscTempC, R.Power.Wheel[I].DiscTempC);
            Out.MinFade = FMath::Min(Out.MinFade, R.Power.Wheel[I].BrakeFade);
            if (R.Power.Wheel[I].bAbsActive) Out.bAbsActive = true;
        }
        Body.Advance(R.Force, R.Torque, Dt);
        if (!FMath::IsFinite(Body.X.X) || !FMath::IsFinite(Body.V.X))
        {
            Out.bFinite = false;
            break;
        }
        Out.TimeS = (K + 1) * Dt;
    }
    Out.DistanceM = Body.X.X - X0;
    return Out;
}

struct FProdCornerResult
{
    double AvgAyG = 0.;
    double AvgYawDps = 0.;
    double AvgSpeedMps = 0.;
    bool bFinite = true;
};

FProdCornerResult RunProdSteadyCorner(double SpeedMps, double SteerDeg, double Seconds, double Hz, bool bCompat = false)
{
    FProdCornerResult Out;
    TourUltra::FVehicleState VS;
    if (bCompat) VS.ResetCompat();
    else VS.Reset();
    TourContact::FBody Body = MakeProdBody(SpeedMps);
    TourUltra::FBattery Pack;
    const double Dt = 1. / Hz;
    const int32 Substeps = FMath::Clamp(FMath::CeilToInt32(960. / Hz), 1, 32);
    const int32 Steps = FMath::RoundToInt32(Seconds * Hz);
    const int32 Window = FMath::Max(1, FMath::RoundToInt32(Hz));
    double SumAy = 0., SumYaw = 0., SumV = 0.;
    int32 Count = 0;
    for (int32 K = 0; K < Steps; ++K)
    {
        TourContact::FControls C;
        C.Steer = SteerDeg;
        C.Pedal = float(FMath::Clamp(.05 + .25 * (SpeedMps - Body.V.Size2D()), 0., .60));
        TourContact::FResult R;
        TourContact::Solve(Body, C, Pack, Dt, Substeps,
            [](FVector, double& Beyond) { Beyond = -1.; return 0.; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
            R, &VS);
        Body.Advance(R.Force, R.Torque, Dt);
        if (!FMath::IsFinite(Body.V.X) || !FMath::IsFinite(Body.W.Z)) { Out.bFinite = false; break; }
        if (K >= Steps - Window)
        {
            SumAy += Body.W.Z * Body.V.Size2D();
            SumYaw += FMath::RadiansToDegrees(Body.W.Z);
            SumV += Body.V.Size2D();
            ++Count;
        }
    }
    if (Count > 0)
    {
        Out.AvgAyG = SumAy / Count / 9.81;
        Out.AvgYawDps = SumYaw / Count;
        Out.AvgSpeedMps = SumV / Count;
    }
    return Out;
}
}

// Migrated directly onto production TourContact::Solve / SolveClassified +
// TourTire::StepWheel / EvaluateStateful (zero offline TourTireBrakeSim).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTireBrakeSimTest, "UnrealTour.Drive.TireBrakeSim",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTireBrakeSimTest::RunTest(const FString&)
{
    // 1. Straight-line calibrated envelope: compat & active production paths.
    {
        const auto C100 = RunProdStraightBrake(100., 120., true, false);
        const auto C200 = RunProdStraightBrake(200., 120., true, false);
        PrintSim(TEXT("compat"), FString::Printf(TEXT("brake100=%.3f m brake200=%.3f m front_share=[%.3f..%.3f]"),
            C100.DistanceM, C200.DistanceM, C100.MinFrontShare, C100.PeakFrontShare));
        TestTrue(TEXT("Compat 100-0 within calibrated envelope"), FMath::Abs(C100.DistanceM - 32.17) < .30);
        TestTrue(TEXT("Compat 200-0 within calibrated envelope"), FMath::Abs(C200.DistanceM - 125.08) < .80);
        TestTrue(TEXT("Compat brake runs stay finite with plausible weight transfer"),
            C100.bFinite && C200.bFinite && C100.PeakFrontShare > .50 && C100.PeakFrontShare < .80);

        const auto A100 = RunProdStraightBrake(100., 120., false, true);
        const auto A200 = RunProdStraightBrake(200., 120., false, true);
        PrintSim(TEXT("active"), FString::Printf(TEXT("brake100=%.3f m brake200=%.3f m abs=%d disc_C=%.1f fade=%.4f"),
            A100.DistanceM, A200.DistanceM, int32(A100.bAbsActive), A100.PeakDiscTempC, A100.MinFade));
        TestTrue(TEXT("Active 100-0 inside target band"), A100.bFinite && A100.DistanceM > 23. && A100.DistanceM < 30.);
        TestTrue(TEXT("Active 200-0 inside target band"), A200.bFinite && A200.DistanceM > 88. && A200.DistanceM < 112.);
        TestTrue(TEXT("Active single stop activates ABS and stays fade-free"),
            A100.bAbsActive && A100.MinFade > .98 && A100.PeakDiscTempC > 45.);
    }

    // 2. Surface friction ordering through production SolveClassified.
    {
        const double Dry = RunProdStraightBrake(100., 120., false, true, int32(TourTire::ESurface::DryAsphalt), 0.).DistanceM;
        const double Wet = RunProdStraightBrake(100., 120., false, true, int32(TourTire::ESurface::DryAsphalt), 1.).DistanceM;
        const double Gravel = RunProdStraightBrake(100., 120., false, true, int32(TourTire::ESurface::Gravel), 0.).DistanceM;
        const double Grass = RunProdStraightBrake(100., 120., false, true, int32(TourTire::ESurface::Grass), 0.).DistanceM;
        PrintSim(TEXT("surface"), FString::Printf(TEXT("dry=%.2f wet=%.2f gravel=%.2f grass=%.2f"), Dry, Wet, Gravel, Grass));
        TestTrue(TEXT("Braking distance rises as surface grip drops"),
            Dry < Wet && Wet < Gravel && Gravel < Grass && Grass > Dry * 1.6);
    }

    // 3. Steady-state cornering and left/right mirror symmetry.
    {
        const auto Right = RunProdSteadyCorner(25., 2., 4., 120.);
        const auto Left = RunProdSteadyCorner(25., -2., 4., 120.);
        const auto Deeper = RunProdSteadyCorner(25., 3., 4., 120.);
        PrintSim(TEXT("corner"), FString::Printf(TEXT("right_ay=%.4f left_ay=%.4f steer3_ay=%.4f speed=%.2f"),
            Right.AvgAyG, Left.AvgAyG, Deeper.AvgAyG, Right.AvgSpeedMps));
        TestTrue(TEXT("Steady cornering finite with positive lateral g"),
            Right.bFinite && Left.bFinite && FMath::Abs(Right.AvgAyG) > .25 && FMath::Abs(Right.AvgAyG) < 1.8);
        TestTrue(TEXT("Steady cornering mirrors left/right"),
            FMath::Abs(Right.AvgAyG + Left.AvgAyG) < .005 && FMath::Abs(Right.AvgYawDps + Left.AvgYawDps) < .1);
        TestTrue(TEXT("Larger steer angle raises lateral g"), FMath::Abs(Deeper.AvgAyG) > FMath::Abs(Right.AvgAyG));
    }

    // 4. Combined-slip friction-ellipse lateral trade-off on TourTire::EvaluateStateful.
    {
        const TourTire::FParams P = TourTire::ProductionCompatParams();
        TourTire::FTireState FreeS, BrakeS;
        TourTire::InitState(FreeS, P);
        TourTire::InitState(BrakeS, P);
        TourTire::FInputs FreeIn;
        FreeIn.LoadN = 5000.; FreeIn.ForwardSpeed = 25.; FreeIn.SlipAngle = .10; FreeIn.SlipRatio = 0.;
        TourTire::FInputs BrakeIn = FreeIn;
        BrakeIn.SlipRatio = -.12;
        const auto FreeOut = TourTire::EvaluateStateful(FreeS, FreeIn, P, TourTire::ECombinedMode::FrictionEllipse, 1. / 480.);
        const auto BrakeOut = TourTire::EvaluateStateful(BrakeS, BrakeIn, P, TourTire::ECombinedMode::FrictionEllipse, 1. / 480.);
        const auto LatPriOut = TourTire::EvaluateStateful(BrakeS, BrakeIn, P, TourTire::ECombinedMode::LateralPriority, 1. / 480.);
        TestTrue(TEXT("Friction ellipse trades lateral force under heavy braking"),
            FMath::Abs(BrakeOut.Fy) < FMath::Abs(FreeOut.Fy) * .85 && BrakeOut.Fx < -1000.);
        TestTrue(TEXT("LateralPriority retains more lateral force than FrictionEllipse"),
            FMath::Abs(LatPriOut.Fy) > FMath::Abs(BrakeOut.Fy));
    }

    // 5. Low-speed stability, pull-away and 30-240 Hz rate convergence.
    {
        TourUltra::FVehicleState VS;
        TourContact::FBody Launch = MakeProdBody(0.);
        TourUltra::FBattery Pack;
        TourContact::FControls Gas;
        Gas.Pedal = .25;
        bool bFinite = true;
        for (int32 K = 0; K < 240; ++K)
        {
            TourContact::FResult R;
            TourContact::Solve(Launch, Gas, Pack, 1. / 240., 4,
                [](FVector, double& Beyond) { Beyond = -1.; return 0.; },
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                R, &VS);
            Launch.Advance(R.Force, R.Torque, 1. / 240.);
            if (!FMath::IsFinite(Launch.V.X)) bFinite = false;
        }
        TestTrue(TEXT("Pull-away from rest is finite and accelerates"), bFinite && Launch.V.X > .5);

        double MinD = 1e9, MaxD = 0., MinAy = 1e9, MaxAy = -1e9;
        for (int32 Hz : { 30, 60, 120, 240 })
        {
            const auto B = RunProdStraightBrake(100., double(Hz), false, true);
            const auto C = RunProdSteadyCorner(25., 2., 3., double(Hz));
            MinD = FMath::Min(MinD, B.DistanceM); MaxD = FMath::Max(MaxD, B.DistanceM);
            MinAy = FMath::Min(MinAy, C.AvgAyG); MaxAy = FMath::Max(MaxAy, C.AvgAyG);
            TestTrue(TEXT("Rate runs stay finite"), B.bFinite && C.bFinite);
        }
        const double BrakeSpread = (MaxD - MinD) / FMath::Max(1e-9, MinD);
        const double CornerSpread = (MaxAy - MinAy) / FMath::Max(1e-9, FMath::Abs(MinAy));
        PrintSim(TEXT("rate"), FString::Printf(TEXT("spread brake_pct=%.3f corner_pct=%.4f"),
            100. * BrakeSpread, 100. * CornerSpread));
        TestTrue(TEXT("Production braking converges across 30-240 Hz"), BrakeSpread < .03);
        TestTrue(TEXT("Production cornering converges across 30-240 Hz"), CornerSpread < .02);
    }
    return true;
}
#endif
