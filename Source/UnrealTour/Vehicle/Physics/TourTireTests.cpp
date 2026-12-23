#include "TourTire.h"
#include "UltraDrive.h"
#include <limits>

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

namespace
{
void PrintTire(const TCHAR* Group, const FString& Text)
{
    UE_LOG(LogTemp, Display, TEXT("TOUR TIRE %s %s"), Group, *Text);
}

TourTire::FInputs MakeTireInput(double Load, double Speed, double Kappa, double AlphaRad,
    double CamberRad = 0., double ToeRad = 0., double SteerRad = 0.,
    TourTire::ESurface Surface = TourTire::ESurface::DryAsphalt)
{
    TourTire::FInputs In;
    In.LoadN = Load;
    In.ForwardSpeed = Speed;
    In.SlipRatio = Kappa;
    In.SlipAngle = AlphaRad;
    In.CamberRad = CamberRad;
    In.ToeRad = ToeRad;
    In.SteerRad = SteerRad;
    In.Surface = Surface;
    In.GripScale = 1.;
    return In;
}

double ForceMag(const TourTire::FOutputs& O)
{
    return FMath::Sqrt(O.Fx * O.Fx + O.Fy * O.Fy);
}

// Runs a step response from zero slip to a target slip and returns the time at
// which the force reaches 63.2 % of the steady change (linear interpolation
// between samples). Also optionally stores the final state.
double RelaxStepTime(TourTire::ECombinedMode Mode, bool bLateral, double Target,
    const TourTire::FParams& Params, double Dt, double Seconds, TourTire::FTireState& StateOut)
{
    TourTire::FTireState State;
    TourTire::InitState(State, Params);
    const double Speed = 30.;
    TourTire::FInputs Zero = MakeTireInput(4000., Speed, 0., 0.);
    TourTire::EvaluateStateful(State, Zero, Params, Mode, 1.e-6);
    TourTire::FInputs TargetIn = MakeTireInput(4000., Speed, bLateral ? 0. : Target, bLateral ? Target : 0.);
    const TourTire::FOutputs Steady = TourTire::Evaluate(TargetIn, Params, Mode);
    const double SteadyValue = bLateral ? FMath::Abs(Steady.Fy) : FMath::Abs(Steady.Fx);
    if (!(SteadyValue > 1.)) { StateOut = State; return -1.; }
    double PreviousFraction = 0.;
    double PreviousTime = 0.;
    double Crossing = -1.;
    const int32 Steps = FMath::Max(1, FMath::CeilToInt32(Seconds / Dt));
    for (int32 K = 1; K <= Steps; ++K)
    {
        const TourTire::FOutputs O = TourTire::EvaluateStateful(State, TargetIn, Params, Mode, Dt);
        const double Value = bLateral ? FMath::Abs(O.Fy) : FMath::Abs(O.Fx);
        const double Fraction = Value / SteadyValue;
        if (Crossing < 0. && Fraction >= .632)
        {
            const double Span = FMath::Max(Fraction - PreviousFraction, 1.e-12);
            Crossing = PreviousTime + Dt * (.632 - PreviousFraction) / Span;
        }
        PreviousFraction = Fraction;
        PreviousTime = K * Dt;
        if (Crossing > 0.) break;
    }
    StateOut = State;
    return Crossing;
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTireModelV2Test, "UnrealTour.Drive.TireModelV2",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourTireModelV2Test::RunTest(const FString&)
{
    using namespace TourTire;
    const FParams P = ProductionCompatParams();

    // 1. Compatibility profile: grip, slip shape and the production tire table.
    for (double Load : {800., 1600., 3200., 4000., 6000., 8000., 12000.})
    {
        const double Dry = GripAtLoad(Load, ESurface::DryAsphalt, 0., P);
        const double Grass = GripAtLoad(Load, ESurface::Grass, 0., P);
        TestTrue(TEXT("Dry grip matches production Grip"), FMath::Abs(Dry - TourUltra::Grip(Load, true)) < 1.e-9);
        TestTrue(TEXT("Grass grip matches production Grip"), FMath::Abs(Grass - TourUltra::Grip(Load, false)) < 1.e-9);
    }
    for (double R : {0., .1, .5, 1., 1.5, 2.79, 4., 8.})
        TestTrue(TEXT("SlipShape matches production"), FMath::Abs(SlipShape(R, P) - TourUltra::SlipShape(R)) < 1.e-12);

    const double TestAngles[] = {0., 1., 2., 4., 5., 7.16, 10., 15., 20., 25.};
    double MaxTableError = 0.;
    for (double Deg : TestAngles)
    {
        const double Alpha = FMath::DegreesToRadians(Deg);
        TourUltra::FContact C[4];
        for (auto& Patch : C)
        {
            Patch = TourUltra::FContact{};
            Patch.LoadN = 4000.;
            Patch.SpeedMps = 30.;
            Patch.SlipAngleRad = Alpha;
            Patch.Asphalt = true;
            Patch.GripScale = 1.;
            Patch.MeanGripN = -1.;
        }
        TourUltra::FBattery Pack;
        const TourUltra::FOutput Out = TourUltra::Step(C, 30., 0., 0., Pack, 1. / 120.);
        const FOutputs Ours = Evaluate(MakeTireInput(4000., 30., 0., Alpha), P, ECombinedMode::LateralPriority);
        MaxTableError = FMath::Max(MaxTableError, FMath::Abs(Ours.Fy - Out.Wheel[0].LateralN));
        const FOutputs GrassOurs = Evaluate(MakeTireInput(4000., 30., 0., Alpha), P, ECombinedMode::LateralPriority);
        if (Deg == 7.16)
            PrintTire(TEXT("compat"), FString::Printf(TEXT("load_N=4000 angle_deg=%.2f fy_N=%.3f production_fy_N=%.3f"), Deg, Ours.Fy, Out.Wheel[0].LateralN));
    }
    TestTrue(TEXT("Compatibility lateral table matches production within 1e-6 N"), MaxTableError < 1.e-6);
    for (double Load : {1600., 3200., 4800., 8000.})
    {
        const double Alpha = FMath::DegreesToRadians(7.16);
        TourUltra::FContact C[4];
        for (auto& Patch : C)
        {
            Patch = TourUltra::FContact{};
            Patch.LoadN = Load;
            Patch.SpeedMps = 30.;
            Patch.SlipAngleRad = Alpha;
            Patch.Asphalt = true;
            Patch.GripScale = 1.;
            Patch.MeanGripN = -1.;
        }
        TourUltra::FBattery Pack;
        const TourUltra::FOutput Prod = TourUltra::Step(C, 30., 0., 0., Pack, 1. / 120.);
        const FOutputs Ours = Evaluate(MakeTireInput(Load, 30., 0., Alpha), P, ECombinedMode::LateralPriority);
        TestTrue(TEXT("Load table matches production"), FMath::Abs(Ours.Fy - Prod.Wheel[0].LateralN) < 1.e-5);
    }

    // Peak, post-peak and production CombinedForcesRequest equivalence.
    double Peak = 0., PeakDeg = 0.;
    for (int32 K = 0; K <= 3000; ++K)
    {
        const double Deg = K * .01;
        const FOutputs O = Evaluate(MakeTireInput(4000., 30., 0., FMath::DegreesToRadians(Deg)), P, ECombinedMode::LateralPriority);
        if (-O.Fy > Peak) { Peak = -O.Fy; PeakDeg = Deg; }
    }
    const FOutputs At20 = Evaluate(MakeTireInput(4000., 30., 0., FMath::DegreesToRadians(20.)), P, ECombinedMode::LateralPriority);
    const double SlideRatio = -At20.Fy / At20.GripN;
    PrintTire(TEXT("compat"), FString::Printf(TEXT("peak_angle_deg=%.4f peak_N=%.3f slide20_ratio=%.6f"), PeakDeg, Peak, SlideRatio));
    TestTrue(TEXT("Peak angle is near 7.16 degrees"), PeakDeg > 6.9 && PeakDeg < 7.4);
    TestTrue(TEXT("Post-peak slide ratio matches production"), FMath::Abs(SlideRatio - .85) < .01);
    double MaxCombinedError = 0.;
    for (double GripN : {2000., 5010.})
    for (double Qy : {-2.5, -1., -.5, 0., .5, 1., 2.5})
    for (double FxReq : {-9000., -3000., -400., 0., 400., 3000., 9000.})
    {
        double Qx1, Fx1, Fy1, G1, Qx2, Fx2, Fy2, G2;
        TourUltra::CombinedForces(GripN, Qy, FxReq, Qx1, Fx1, Fy1, G1);
        CombinedForcesRequest(GripN, Qy, FxReq, Qx2, Fx2, Fy2, G2, P);
        MaxCombinedError = FMath::Max(MaxCombinedError, FMath::Abs(Fx1 - Fx2));
        MaxCombinedError = FMath::Max(MaxCombinedError, FMath::Abs(Fy1 - Fy2));
        MaxCombinedError = FMath::Max(MaxCombinedError, FMath::Abs(Qx1 - Qx2));
        MaxCombinedError = FMath::Max(MaxCombinedError, FMath::Abs(G1 - G2));
    }
    TestTrue(TEXT("CombinedForcesRequest matches production"), MaxCombinedError < 1.e-9);

    // Lateral-priority contract: lateral force is unchanged by drive/brake.
    const double Alpha5 = FMath::DegreesToRadians(5.);
    const FOutputs Coast = Evaluate(MakeTireInput(4000., 30., 0., Alpha5), P, ECombinedMode::LateralPriority);
    const FOutputs Drive = Evaluate(MakeTireInput(4000., 30., .1, Alpha5), P, ECombinedMode::LateralPriority);
    const FOutputs Brake = Evaluate(MakeTireInput(4000., 30., -.1, Alpha5), P, ECombinedMode::LateralPriority);
    TestTrue(TEXT("Lateral priority keeps lateral grip under drive"), FMath::Abs(Drive.Fy - Coast.Fy) < 1.);
    TestTrue(TEXT("Lateral priority keeps lateral grip under brake"), FMath::Abs(Brake.Fy - Coast.Fy) < 1.);
    TestTrue(TEXT("Lateral priority drive force reaches the ellipse limit"), Drive.Utilization > .95 && Drive.Utilization <= 1.002);
    TestTrue(TEXT("Lateral priority brake force reaches the ellipse limit"), Brake.Utilization > .95 && Brake.Utilization <= 1.002);
    TestTrue(TEXT("Drive produces forward force"), Drive.Fx > 1000.);
    TestTrue(TEXT("Brake produces rearward force"), Brake.Fx < -1000.);

    // 2. Friction-ellipse combined slip grid, signs, monotonicity and mirroring.
    bool bGridFinite = true, bGridUtil = true;
    const double Kappas[] = {-1., -.5, -.1, 0., .1, .5, 1.};
    const double Alphas[] = {-40., -20., -10., -5., 0., 5., 10., 20., 40.};
    for (double Load : {0., 1200., 4000., 8000.})
    for (ESurface Surf : {ESurface::DryAsphalt, ESurface::WetAsphalt, ESurface::Kerb, ESurface::Grass, ESurface::Gravel})
    for (double Kappa : Kappas)
    for (double DegA : Alphas)
    {
        const FOutputs O = Evaluate(MakeTireInput(Load, 30., Kappa, FMath::DegreesToRadians(DegA), 0., 0., 0., Surf), P, ECombinedMode::FrictionEllipse);
        if (!FMath::IsFinite(O.Fx) || !FMath::IsFinite(O.Fy) || !FMath::IsFinite(O.AlignTorqueNm) || !FMath::IsFinite(O.GripN))
            bGridFinite = false;
        if (Load > 0. && O.GripN > 1.)
        {
            if (ForceMag(O) > O.GripN * 1.002 + 1.e-6) bGridUtil = false;
            if (Kappa > .05 && !(O.Fx > 0.)) bGridUtil = false;
            if (Kappa < -.05 && !(O.Fx < 0.)) bGridUtil = false;
            if (DegA > 1. && !(O.Fy < 0.)) bGridUtil = false;
            if (DegA < -1. && !(O.Fy > 0.)) bGridUtil = false;
        }
        if (Load <= 0. && (O.Fx != 0. || O.Fy != 0.)) bGridFinite = false;
    }
    TestTrue(TEXT("Friction-ellipse grid stays finite"), bGridFinite);
    TestTrue(TEXT("Friction-ellipse grid respects utilization and force signs"), bGridUtil);

    // Lateral force must fall monotonically as longitudinal slip demand rises.
    double PreviousFy = 1.e9;
    bool bMonotonic = true;
    for (double Kappa : {0., .01, .02, .05, .1, .2, .3, .5, .8, 1.2})
    {
        const FOutputs O = Evaluate(MakeTireInput(4000., 30., Kappa, Alpha5), P, ECombinedMode::FrictionEllipse);
        const double Mag = FMath::Abs(O.Fy);
        if (Mag > PreviousFy + 1.e-6) bMonotonic = false;
        PreviousFy = Mag;
    }
    TestTrue(TEXT("Lateral force decreases monotonically with longitudinal slip"), bMonotonic);
    const FOutputs FeCoast = Evaluate(MakeTireInput(4000., 30., 0., Alpha5), P, ECombinedMode::FrictionEllipse);
    const FOutputs FeBrake = Evaluate(MakeTireInput(4000., 30., -.1, Alpha5), P, ECombinedMode::FrictionEllipse);
    TestTrue(TEXT("Friction ellipse trades lateral grip for braking"), FMath::Abs(FeBrake.Fy) < FMath::Abs(FeCoast.Fy) * .75);
    TestTrue(TEXT("Friction ellipse combined utilization stays bounded"), FeBrake.Utilization <= 1.002 && FeBrake.Utilization > .8);
    const FOutputs MirrorA = Evaluate(MakeTireInput(4000., 30., .05, Alpha5), P, ECombinedMode::FrictionEllipse);
    const FOutputs MirrorB = Evaluate(MakeTireInput(4000., 30., .05, -Alpha5), P, ECombinedMode::FrictionEllipse);
    TestTrue(TEXT("Friction-ellipse mirror keeps Fx"), FMath::Abs(MirrorA.Fx - MirrorB.Fx) < 1.e-6);
    TestTrue(TEXT("Friction-ellipse mirror negates Fy"), FMath::Abs(MirrorA.Fy + MirrorB.Fy) < 1.e-6);
    TestTrue(TEXT("Aligning torque mirrors"), FMath::Abs(MirrorA.AlignTorqueNm + MirrorB.AlignTorqueNm) < 1.e-6);

    // 3. Non-finite and zero-load guards.
    {
        FInputs Bad = MakeTireInput(4000., 30., .1, .1);
        Bad.LoadN = NAN;
        const FOutputs NaNOut = Evaluate(Bad, P, ECombinedMode::FrictionEllipse);
        TestTrue(TEXT("NaN load produces zero finite force"), NaNOut.Fx == 0. && NaNOut.Fy == 0. && FMath::IsFinite(NaNOut.Utilization));
        Bad = MakeTireInput(4000., 30., .1, .1);
        Bad.SlipAngle = std::numeric_limits<double>::infinity();
        const FOutputs InfOut = Evaluate(Bad, P, ECombinedMode::FrictionEllipse);
        TestTrue(TEXT("Infinite slip produces zero force"), InfOut.Fx == 0. && InfOut.Fy == 0.);
        const FOutputs ZeroLoad = Evaluate(MakeTireInput(0., 30., .1, .1), P, ECombinedMode::FrictionEllipse);
        TestTrue(TEXT("Zero load produces zero force"), ZeroLoad.Fx == 0. && ZeroLoad.Fy == 0. && ZeroLoad.GripN == 0.);
        const FOutputs BigSlip = Evaluate(MakeTireInput(4000., 30., 1.e6, 1.e6), P, ECombinedMode::FrictionEllipse);
        TestTrue(TEXT("Huge slips are clamped and bounded"), ForceMag(BigSlip) <= BigSlip.GripN + 1.e-6 && FMath::IsFinite(BigSlip.Fx));
    }

    // 4. Relaxation length transients.
    {
        FParams PR = P;
        PR.HeatFraction = 0.;
        PR.CarcassHeatFraction = 0.;
        PR.WearRatePerMJ = 0.;
        PR.GrainColdRatePerMJ = 0.;
        FTireState StateOut;
        const double TauLat = PR.RelaxLatM / 30.;
        const double TauLong = PR.RelaxLongM / 30.;
        // Use small demands in the linear region of the slip curve so the
        // 63.2 % force time matches the slip relaxation time constant.
        const double TLat = RelaxStepTime(ECombinedMode::FrictionEllipse, true, .004, PR, 1.e-4, .2, StateOut);
        const double TLong = RelaxStepTime(ECombinedMode::FrictionEllipse, false, .004, PR, 1.e-4, .1, StateOut);
        PrintTire(TEXT("relax"), FString::Printf(TEXT("tau_lat_expected=%.5f measured=%.5f tau_long_expected=%.5f measured=%.5f"),
            TauLat, TLat, TauLong, TLong));
        TestTrue(TEXT("Lateral relaxation 63.2 percent time matches sigma/v"), FMath::Abs(TLat - TauLat) / TauLat < .05);
        TestTrue(TEXT("Longitudinal relaxation 63.2 percent time matches sigma/v"), FMath::Abs(TLong - TauLong) / TauLong < .05);

        // Fresh state first call is steady-state identical to Evaluate.
        FTireState Fresh;
        InitState(Fresh, P);
        const FInputs StepIn = MakeTireInput(4000., 30., .05, FMath::DegreesToRadians(5.));
        const FOutputs First = EvaluateStateful(Fresh, StepIn, P, ECombinedMode::FrictionEllipse, 1. / 120.);
        const FOutputs Steady = Evaluate(StepIn, P, ECombinedMode::FrictionEllipse);
        TestTrue(TEXT("First stateful call starts at steady state"),
            FMath::Abs(First.Fx - Steady.Fx) < FMath::Max(1., FMath::Abs(Steady.Fx)) * .001
            && FMath::Abs(First.Fy - Steady.Fy) < FMath::Max(1., FMath::Abs(Steady.Fy)) * .001);

        // Long run converges to steady Evaluate within 0.1 %.
        FTireState Conv;
        InitState(Conv, PR);
        const FInputs Zero = MakeTireInput(4000., 30., 0., 0.);
        EvaluateStateful(Conv, Zero, PR, ECombinedMode::FrictionEllipse, 1.e-6);
        const FInputs Target = MakeTireInput(4000., 30., .05, FMath::DegreesToRadians(5.));
        const FOutputs TargetSteady = Evaluate(Target, PR, ECombinedMode::FrictionEllipse);
        FOutputs Last = TargetSteady;
        for (int32 K = 0; K < 400; ++K)
            Last = EvaluateStateful(Conv, Target, PR, ECombinedMode::FrictionEllipse, .001); // 0.4 s > 30 tau
        TestTrue(TEXT("Relaxation converges to steady Evaluate"),
            FMath::Abs(Last.Fy - TargetSteady.Fy) < FMath::Abs(TargetSteady.Fy) * .001 + 1.e-6
            && FMath::Abs(Last.Fx - TargetSteady.Fx) < FMath::Abs(TargetSteady.Fx) * .001 + 1.e-6);

        // Frame-rate consistency 30/60/120/240 Hz over the same 0.1 s window.
        double MinFy = 1.e9, MaxFy = -1.e9;
        for (int32 Hz : {30, 60, 120, 240})
        {
            FTireState S;
            InitState(S, PR);
            EvaluateStateful(S, Zero, PR, ECombinedMode::FrictionEllipse, 1.e-6);
            const FInputs Step8 = MakeTireInput(4000., 30., 0., FMath::DegreesToRadians(8.));
            const int32 Steps = FMath::Max(1, FMath::RoundToInt32(.1 * Hz));
            FOutputs O;
            for (int32 K = 0; K < Steps; ++K)
                O = EvaluateStateful(S, Step8, PR, ECombinedMode::FrictionEllipse, 1. / Hz);
            MinFy = FMath::Min(MinFy, O.Fy);
            MaxFy = FMath::Max(MaxFy, O.Fy);
        }
        const double Spread = (MaxFy - MinFy) / FMath::Max(1.e-9, FMath::Abs(MinFy));
        TestTrue(TEXT("Relaxation response is consistent across 30-240 Hz"), Spread < .02);
    }

    // 5. Camber, toe/steer and aligning torque.
    {
        const FOutputs NoCam = Evaluate(MakeTireInput(4000., 30., 0., 0.), P, ECombinedMode::FrictionEllipse);
        const FOutputs PosCam = Evaluate(MakeTireInput(4000., 30., 0., 0., .05), P, ECombinedMode::FrictionEllipse);
        const FOutputs NegCam = Evaluate(MakeTireInput(4000., 30., 0., 0., -.05), P, ECombinedMode::FrictionEllipse);
        TestTrue(TEXT("Camber thrust points toward lean"), PosCam.Fy > 10. && NegCam.Fy < -10. && FMath::Abs(PosCam.Fy + NegCam.Fy) < 1.e-6);
        TestTrue(TEXT("Camber reduces peak grip"), PosCam.GripN < NoCam.GripN - 10.);
        TestTrue(TEXT("Camber thrust telemetry signed"), PosCam.CamberThrustN > 0. && NegCam.CamberThrustN < 0.);

        const FOutputs BrakeSteer = Evaluate(MakeTireInput(4000., 30., 0., 0., 0., 0., .05), P, ECombinedMode::FrictionEllipse);
        TestTrue(TEXT("Positive steer rotates wheel right and shifts slip negative"), FMath::Abs(BrakeSteer.SlipAngleEff + .05) < 1.e-9 && BrakeSteer.Fy > 0.);
        const FOutputs Toe = Evaluate(MakeTireInput(4000., 30., 0., 0., 0., .05, 0.), P, ECombinedMode::FrictionEllipse);
        TestTrue(TEXT("Toe offset follows the same slip convention"), FMath::Abs(Toe.SlipAngleEff + .05) < 1.e-9 && FMath::Abs(Toe.Fy - BrakeSteer.Fy) < 1.e-6);

        const FOutputs AlignPos = Evaluate(MakeTireInput(4000., 30., 0., FMath::DegreesToRadians(3.)), P, ECombinedMode::FrictionEllipse);
        const FOutputs AlignNeg = Evaluate(MakeTireInput(4000., 30., 0., FMath::DegreesToRadians(-3.)), P, ECombinedMode::FrictionEllipse);
        const FOutputs AlignBig = Evaluate(MakeTireInput(4000., 30., 0., FMath::DegreesToRadians(20.)), P, ECombinedMode::FrictionEllipse);
        TestTrue(TEXT("Aligning torque opposes slip sign"), AlignPos.AlignTorqueNm < -1. && AlignNeg.AlignTorqueNm > 1.);
        TestTrue(TEXT("Aligning torque is zero at zero slip"), FMath::Abs(Evaluate(MakeTireInput(4000., 30., 0., 0.), P, ECombinedMode::FrictionEllipse).AlignTorqueNm) < 1.e-9);
        TestTrue(TEXT("Aligning torque falls after peak slip"), FMath::Abs(AlignBig.AlignTorqueNm) < FMath::Abs(AlignPos.AlignTorqueNm));
        TestTrue(TEXT("Pneumatic trail shrinks with slip"), AlignBig.PneumaticTrailM < AlignPos.PneumaticTrailM && AlignPos.PneumaticTrailM <= P.PneumaticTrailM);
    }

    // 6. Wheel dynamics: spin, lockup, lateral loss and repeatability.
    {
        const double Speed = 10.;
        FWheelDynamicsState SpinA, SpinB;
        InitWheelState(SpinA, P, Speed, .35);
        InitWheelState(SpinB, P, Speed, .35);
        FInputs In = MakeTireInput(4000., Speed, 0., 0.);
        FOutputs OA, OB;
        for (int32 K = 0; K < 120; ++K)
        {
            OA = StepWheel(SpinA, 1.2, .35, In, 6000., 0., P, ECombinedMode::FrictionEllipse, 1. / 240.);
            OB = StepWheel(SpinB, 1.2, .35, In, 6000., 0., P, ECombinedMode::FrictionEllipse, 1. / 240.);
        }
        PrintTire(TEXT("wheel"), FString::Printf(TEXT("spin slip=%.4f omega=%.3f fx_N=%.2f util=%.4f"), OA.SlipRatioMeasured, SpinA.Omega, OA.Fx, OA.Utilization));
        TestTrue(TEXT("Full drive torque spins the wheel above the traction limit"),
            SpinA.Omega * .35 > Speed && OA.SlipRatioMeasured > P.PeakSlipRatio && OA.Fx > 1000.);
        TestTrue(TEXT("Wheel spin stays inside the friction limit"), OA.Utilization <= 1.002);
        TestTrue(TEXT("Wheel spin is deterministic"), SpinA.Omega == SpinB.Omega && OA.Fx == OB.Fx && SpinA.Omega > 0.);
        TestTrue(TEXT("Spin does not lock or produce NaN"), !SpinA.bLocked && FMath::IsFinite(SpinA.Omega) && FMath::IsFinite(OA.Fx));

        const double V = 100. / 3.6;
        FWheelDynamicsState LockA, LockB;
        InitWheelState(LockA, P, V, .35);
        InitWheelState(LockB, P, V, .35);
        FInputs LockIn = MakeTireInput(4000., V, 0., 0.);
        FOutputs LA, LB;
        for (int32 K = 0; K < 240; ++K)
        {
            LA = StepWheel(LockA, 1.2, .35, LockIn, 0., 6000., P, ECombinedMode::FrictionEllipse, 1. / 240.);
            LB = StepWheel(LockB, 1.2, .35, LockIn, 0., 6000., P, ECombinedMode::FrictionEllipse, 1. / 240.);
        }
        PrintTire(TEXT("wheel"), FString::Printf(TEXT("lock slip=%.4f omega=%.4f fx_N=%.2f locked=%d"), LA.SlipRatioMeasured, LockA.Omega, LA.Fx, LockA.bLocked ? 1 : 0));
        TestTrue(TEXT("Full brake torque locks the wheel"), LockA.bLocked && FMath::Abs(LockA.Omega) < .5 && LA.SlipRatioMeasured < -.9);
        TestTrue(TEXT("Locked wheel still transmits braking force"), LA.Fx < -1000.);
        TestTrue(TEXT("Lockup is deterministic"), LockA.Omega == LockB.Omega && LA.Fx == LB.Fx && LockA.Tire.TreadC == LockB.Tire.TreadC);
        const FOutputs LockedCorner = Evaluate(MakeTireInput(4000., 30., LA.SlipRatioMeasured, FMath::DegreesToRadians(5.)), P, ECombinedMode::FrictionEllipse);
        const FOutputs FreeCorner = Evaluate(MakeTireInput(4000., 30., 0., FMath::DegreesToRadians(5.)), P, ECombinedMode::FrictionEllipse);
        TestTrue(TEXT("Locked wheel loses lateral capacity in combined mode"),
            FMath::Abs(LockedCorner.Fy) < FMath::Abs(FreeCorner.Fy) * .5);

        // Low-speed / no-slip stability at rest and with a tiny drive torque.
        FWheelDynamicsState Rest;
        InitWheelState(Rest, P, 0., .35);
        FInputs RestIn = MakeTireInput(4000., 0., 0., 0.);
        FOutputs RestOut;
        for (int32 K = 0; K < 240; ++K)
            RestOut = StepWheel(Rest, 1.2, .35, RestIn, 0., 0., P, ECombinedMode::FrictionEllipse, 1. / 240.);
        TestTrue(TEXT("Resting wheel stays at rest with zero force"),
            FMath::Abs(Rest.Omega) < 1.e-9 && FMath::Abs(RestOut.Fx) < 1.e-6 && FMath::IsFinite(RestOut.Fy));
        RestOut = StepWheel(Rest, 1.2, .35, RestIn, 50., 0., P, ECombinedMode::FrictionEllipse, 1. / 240.);
        TestTrue(TEXT("Small drive torque accelerates a resting wheel finitely"),
            Rest.Omega > 0. && RestOut.Fx > 0. && FMath::IsFinite(RestOut.Fx));
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTireThermalStateTest, "UnrealTour.Drive.TireThermalState",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourTireThermalStateTest::RunTest(const FString&)
{
    using namespace TourTire;
    const FParams P = ProductionCompatParams();

    // 1. Grip window and grip scales.
    TestTrue(TEXT("Grip is flat inside the warm window"),
        ThermalGripScale(75., P) == 1. && ThermalGripScale(90., P) == 1. && ThermalGripScale(110., P) == 1.);
    TestTrue(TEXT("Cold grip falls below one"), FMath::Abs(ThermalGripScale(20., P) - .85) < 1.e-9 && ThermalGripScale(55., P) > .85 && ThermalGripScale(55., P) < 1.);
    TestTrue(TEXT("Hot grip falls below one"), FMath::Abs(ThermalGripScale(150., P) - .82) < 1.e-9 && ThermalGripScale(130., P) > .82 && ThermalGripScale(130., P) < 1.);
    TestTrue(TEXT("Friction increases monotonically cold to window"), ThermalGripScale(30., P) < ThermalGripScale(60., P));
        TestTrue(TEXT("Friction decreases monotonically after window"),
            ThermalGripScale(120., P) < ThermalGripScale(110., P) && ThermalGripScale(140., P) < ThermalGripScale(120., P));
        TestTrue(TEXT("Hot grip clamps at HotGrip"), FMath::Abs(ThermalGripScale(170., P) - P.HotGrip) < 1.e-9);

    // 2. Heating from slip, cooling dominance at high speed and bounded plateau.
    {
        FParams PT = P;
        FTireState S;
        InitState(S, PT);
        const double Initial = S.TreadC;
        const FInputs HotSlip = MakeTireInput(4000., 30., 0., FMath::DegreesToRadians(15.));
        double Earlier = S.TreadC;
        bool bMono = true;
        for (int32 K = 0; K < 1200; ++K) // 20 s at 60 Hz
        {
            EvaluateStateful(S, HotSlip, PT, ECombinedMode::FrictionEllipse, 1. / 60.);
            if (S.TreadC < Earlier - 1.e-9) bMono = false;
            Earlier = S.TreadC;
        }
        PrintTire(TEXT("thermal"), FString::Printf(TEXT("warmup start_C=%.2f end_C=%.2f energy_MJ=%.4f wear=%.6f"), Initial, S.TreadC, S.AccumulatedSlipEnergyJ * 1.e-6, S.Wear));
        TestTrue(TEXT("20 s of high slip raises tread temperature"), S.TreadC > Initial + 1.);
        TestTrue(TEXT("Temperature rises monotonically during heating"), bMono);
        TestTrue(TEXT("Slip energy and wear accumulate"), S.AccumulatedSlipEnergyJ > 1.e3 && S.Wear > 0.);
        TestTrue(TEXT("Pressure rises with temperature"), S.PressureKPa > PT.ColdPressureKPa);

        // Cooling after the slip stops at high speed.
        FTireState CoolState;
        InitState(CoolState, PT, 180.);
        const FInputs FreeRoll = MakeTireInput(4000., 100., 0., 0.);
        for (int32 K = 0; K < 600; ++K)
            EvaluateStateful(CoolState, FreeRoll, PT, ECombinedMode::FrictionEllipse, .05);
        TestTrue(TEXT("High-speed free rolling cools a hot tire"), CoolState.TreadC < 140. && CoolState.TreadC > PT.AmbientC);
        TestTrue(TEXT("Cooling never drops below ambient"), CoolState.TreadC >= PT.AmbientC - 1.e-6);

        // High-speed slip converges to a bounded plateau below the safety cap.
        FTireState Plateau;
        InitState(Plateau, PT, 180.);
        const FInputs FastSlip = MakeTireInput(4000., 100., 0., FMath::DegreesToRadians(8.));
        double At750 = 0., At800 = 0.;
        for (int32 K = 0; K < 16000; ++K)
        {
            EvaluateStateful(Plateau, FastSlip, PT, ECombinedMode::FrictionEllipse, .05);
            if (K == 14999) At750 = Plateau.TreadC;
            if (K == 15999) At800 = Plateau.TreadC;
        }
        PrintTire(TEXT("thermal"), FString::Printf(TEXT("plateau_100mps T750=%.3f T800=%.3f cap=%.1f"), At750, At800, PT.MaxTreadC));
        TestTrue(TEXT("High-speed tire temperature stays bounded"), Plateau.TreadC <= PT.MaxTreadC + 1.e-9 && Plateau.TreadC > PT.AmbientC);
        TestTrue(TEXT("High-speed tire reaches a plateau"), At800 > 40. && FMath::Abs(At800 - At750) < .25);
    }

    // 3. Wear accumulation, grip loss and reset.
    {
        FParams PW = P;
        PW.WearRatePerMJ = .5; // accelerate simplified wear for a deterministic check
        FTireState S;
        InitState(S, PW);
        const FInputs Slip = MakeTireInput(4000., 30., 0., FMath::DegreesToRadians(15.));
        FOutputs Fresh = EvaluateStateful(S, Slip, PW, ECombinedMode::FrictionEllipse, 1. / 120.);
        // First call initializes relaxation, so compare against a copy later.
        FTireState S0 = S;
        const FOutputs Before = EvaluateStateful(S, Slip, PW, ECombinedMode::FrictionEllipse, 1. / 120.);
        double PrevWear = S.Wear;
        bool bWearMono = true;
        for (int32 K = 0; K < 600; ++K)
        {
            EvaluateStateful(S, Slip, PW, ECombinedMode::FrictionEllipse, 1. / 60.);
            if (S.Wear < PrevWear - 1.e-12) bWearMono = false;
            PrevWear = S.Wear;
        }
        const FOutputs Worn = EvaluateStateful(S, Slip, PW, ECombinedMode::FrictionEllipse, 1. / 120.);
        const double WearScale = WearGripScale(S, PW);
        PrintTire(TEXT("wear"), FString::Printf(TEXT("wear=%.4f wear_scale=%.4f grip_before=%.2f grip_worn=%.2f"), S.Wear, WearScale, Before.GripN, Worn.GripN));
        TestTrue(TEXT("Wear increases monotonically"), bWearMono && S.Wear > .01);
        TestTrue(TEXT("Wear reduces grip scale and grip force"), WearScale < .99 && Worn.GripN < Before.GripN - 5.);
        TestTrue(TEXT("Worn tire reports lowered Mu"), Worn.Mu < Before.Mu);
        FTireState Reset = S;
        ResetState(Reset, PW);
        TestTrue(TEXT("Reset clears wear, grain, heat cycles and energy"),
            Reset.Wear == 0. && Reset.Grain == 0. && Reset.HeatCycles == 0 && Reset.AccumulatedSlipEnergyJ == 0. && Reset.TreadC == 85.);
        (void)Fresh; (void)S0;
    }

    // 4. Cold graining and recovery in the optimal window.
    {
        FParams PG = P;
        PG.HeatFraction = 0.; // keep the cold state cold while slip energy accumulates
        PG.CarcassHeatFraction = 0.;
        FTireState S;
        InitState(S, PG, 30.);
        const FInputs ColdSlip = MakeTireInput(4000., 30., 0., FMath::DegreesToRadians(12.));
        for (int32 K = 0; K < 600; ++K)
            EvaluateStateful(S, ColdSlip, PG, ECombinedMode::FrictionEllipse, 1. / 60.);
        const double GrainCold = S.Grain;
        const double ScaleCold = WearGripScale(S, PG);
        TestTrue(TEXT("Cold high slip raises graining"), GrainCold > .01 && ScaleCold < 1.);
        S.TreadC = 90.;
        S.CarcassC = 90.;
        const FInputs WarmFree = MakeTireInput(4000., 30., 0., 0.);
        for (int32 K = 0; K < 600; ++K)
            EvaluateStateful(S, WarmFree, PG, ECombinedMode::FrictionEllipse, 1. / 60.);
        const double GrainRecovered = S.Grain;
        PrintTire(TEXT("grain"), FString::Printf(TEXT("cold_grain=%.4f recovered=%.4f scale_cold=%.4f scale_warm=%.4f"), GrainCold, GrainRecovered, ScaleCold, WearGripScale(S, PG)));
        TestTrue(TEXT("Warm free rolling recovers graining"), GrainRecovered < GrainCold * .6);
        TestTrue(TEXT("Graining recovery restores grip scale"), WearGripScale(S, PG) > ScaleCold);
    }

    // 5. Heat cycles count once per cold -> hot crossing.
    {
        FParams PH = P;
        PH.HeatFraction = 1.;
        PH.CarcassHeatFraction = 0.;
        PH.TreadHeatCapacityJPerK = 2000.;
        PH.WearRatePerMJ = 0.;
        PH.GrainColdRatePerMJ = 0.;
        FTireState S;
        InitState(S, PH, 30.);
        TestTrue(TEXT("Cold initial state is not hot"), !S.bWasHot && S.HeatCycles == 0);
        const FInputs HotSlip = MakeTireInput(4000., 30., 0., FMath::DegreesToRadians(15.));
        bool bCountedHot = false;
        for (int32 K = 0; K < 600; ++K)
        {
            EvaluateStateful(S, HotSlip, PH, ECombinedMode::FrictionEllipse, 1. / 60.);
            if (S.TreadC >= PH.WindowLowC && S.HeatCycles == 1) bCountedHot = true;
        }
        TestTrue(TEXT("Cold to hot crossing counts one heat cycle"), bCountedHot && S.HeatCycles == 1 && S.bWasHot);
        // Continue hot: no extra cycles.
        for (int32 K = 0; K < 120; ++K)
            EvaluateStateful(S, HotSlip, PH, ECombinedMode::FrictionEllipse, 1. / 60.);
        TestTrue(TEXT("Staying hot does not add heat cycles"), S.HeatCycles == 1);
        // Cool below reset threshold at high speed with zero slip.
        const FInputs FreeCool = MakeTireInput(4000., 100., 0., 0.);
        for (int32 K = 0; K < 600; ++K)
            EvaluateStateful(S, FreeCool, PH, ECombinedMode::FrictionEllipse, .05);
        TestTrue(TEXT("Cooling below threshold re-arms the cycle counter"), S.TreadC < PH.HotResetC && !S.bWasHot && S.HeatCycles == 1);
        for (int32 K = 0; K < 600 && S.HeatCycles < 2; ++K)
            EvaluateStateful(S, HotSlip, PH, ECombinedMode::FrictionEllipse, 1. / 60.);
        PrintTire(TEXT("cycles"), FString::Printf(TEXT("heat_cycles=%d tread_C=%.2f"), S.HeatCycles, S.TreadC));
        TestTrue(TEXT("Second cold-to-hot crossing counts a second cycle"), S.HeatCycles == 2);
    }

    // 6. Surfaces: friction ordering, dry/grass preservation, wetness and rolling.
    {
        const double Dry = SurfaceMu(ESurface::DryAsphalt, 0., P);
        const double Kerb = SurfaceMu(ESurface::Kerb, 0., P);
        const double Wet = SurfaceMu(ESurface::WetAsphalt, 0., P);
        const double Gravel = SurfaceMu(ESurface::Gravel, 0., P);
        const double Grass = SurfaceMu(ESurface::Grass, 0., P);
        PrintTire(TEXT("surface"), FString::Printf(TEXT("mu dry=%.3f kerb=%.3f wet=%.3f gravel=%.3f grass=%.3f"), Dry, Kerb, Wet, Gravel, Grass));
        TestTrue(TEXT("Surface friction ordering"), Dry > Kerb && Kerb > Wet && Wet > Gravel && Gravel > Grass);
        TestTrue(TEXT("Dry 1.22 and grass 0.50 preserved"), FMath::Abs(Dry - 1.22) < 1.e-9 && FMath::Abs(Grass - .50) < 1.e-9);
        TestTrue(TEXT("Wetness blends dry asphalt toward wet"), FMath::Abs(SurfaceMu(ESurface::DryAsphalt, 1., P) - Wet) < 1.e-9
            && SurfaceMu(ESurface::DryAsphalt, .5, P) > Wet && SurfaceMu(ESurface::DryAsphalt, .5, P) < Dry);
        const double RDry = SurfaceRollingResistance(ESurface::DryAsphalt, 0., P);
        const double RKerb = SurfaceRollingResistance(ESurface::Kerb, 0., P);
        const double RWet = SurfaceRollingResistance(ESurface::WetAsphalt, 0., P);
        const double RGrass = SurfaceRollingResistance(ESurface::Grass, 0., P);
        const double RGravel = SurfaceRollingResistance(ESurface::Gravel, 0., P);
        TestTrue(TEXT("Rolling resistance increases off dry asphalt"), RDry < RKerb && RKerb < RWet && RWet < RGrass && RGrass < RGravel);
        TestTrue(TEXT("Wet surface raises rolling resistance"), SurfaceRollingResistance(ESurface::DryAsphalt, 1., P) > RDry);
        for (ESurface Surf : {ESurface::DryAsphalt, ESurface::WetAsphalt, ESurface::Kerb, ESurface::Grass, ESurface::Gravel})
        {
            const FOutputs O = Evaluate(MakeTireInput(4000., 30., 0., FMath::DegreesToRadians(7.16), 0., 0., 0., Surf), P, ECombinedMode::FrictionEllipse);
            TestTrue(TEXT("Surface force stays inside its grip"), ForceMag(O) <= O.GripN + 1.e-6 && O.GripN > 0.);
        }
        // Surface-specific grip ordering through the actual force evaluation.
        const double FyDry = FMath::Abs(Evaluate(MakeTireInput(4000., 30., 0., FMath::DegreesToRadians(7.16), 0., 0., 0., ESurface::DryAsphalt), P, ECombinedMode::FrictionEllipse).Fy);
        const double FyKerb = FMath::Abs(Evaluate(MakeTireInput(4000., 30., 0., FMath::DegreesToRadians(7.16), 0., 0., 0., ESurface::Kerb), P, ECombinedMode::FrictionEllipse).Fy);
        const double FyWet = FMath::Abs(Evaluate(MakeTireInput(4000., 30., 0., FMath::DegreesToRadians(7.16), 0., 0., 0., ESurface::WetAsphalt), P, ECombinedMode::FrictionEllipse).Fy);
        const double FyGrass = FMath::Abs(Evaluate(MakeTireInput(4000., 30., 0., FMath::DegreesToRadians(7.16), 0., 0., 0., ESurface::Grass), P, ECombinedMode::FrictionEllipse).Fy);
        TestTrue(TEXT("Actual lateral force follows surface ordering"), FyDry > FyKerb && FyKerb > FyWet && FyWet > FyGrass);
    }
    return true;
}
#endif
