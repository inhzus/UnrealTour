#include "TourContact.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Standing Start Phase 2A (Physics Team): validates 10.0 s road-plane static-friction
// grid pinning on flat Silverstone (0.00%) and sloped Spa-Francorchamps (+0.72%),
// Huracan GT3 EVO2 disengaged V10 free-revving & clutch launch release,
// Xiaomi SU7 Ultra stationary virtual pre-charge & electric launch release,
// and every named SI standing-start constant (RFC-StandingStart-FiveRedLights Gates S2/S3).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourStandingStartPhysicsTest, "UnrealTour.Drive.StandingStartPhysics",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

namespace
{
TourContact::FBody MakeGridBody(const TourUltra::FVehicleProfile& Prof, double SlopeGrade, double InitialZOffsetM = 0.)
{
    TourContact::FBody B;
    const double M = Prof.MassKg;
    // Match chassis box dimensions from TourMode.cpp / ForceGraphReport.py.
    const double Len = Prof.bGT3() ? 4.66 : 4.88;
    const double Wid = Prof.bGT3() ? 2.05 : 1.96;
    const double Hgt = 0.66;
    const double GroundAtZero = 0.;
    B.X = FVector(0., 0., GroundAtZero + 0.50 + InitialZOffsetM);
    B.V = FVector::ZeroVector;
    B.W = FVector::ZeroVector;
    // Pitch chassis parallel to longitudinal road grade (positive grade = nose up,
    // which is negative rotation about +Y in UE left-handed coordinates where +X=fwd, +Y=right, +Z=up).
    const double PitchRad = FMath::Atan(SlopeGrade);
    B.R = FQuat(FVector::RightVector, -PitchRad);
    B.Moment = FVector(M * (Wid * Wid + Hgt * Hgt) / 12.,
                       M * (Len * Len + Hgt * Hgt) / 12.,
                       M * (Len * Len + Wid * Wid) / 12.);
    B.Gravity = -9.81;
    B.MassKg = M;
    return B;
}

bool IsBodyFinite(const TourContact::FBody& B)
{
    return FMath::IsFinite(B.X.X) && FMath::IsFinite(B.X.Y) && FMath::IsFinite(B.X.Z)
        && FMath::IsFinite(B.V.X) && FMath::IsFinite(B.V.Y) && FMath::IsFinite(B.V.Z)
        && FMath::IsFinite(B.W.X) && FMath::IsFinite(B.W.Y) && FMath::IsFinite(B.W.Z)
        && FMath::IsFinite(B.R.X) && FMath::IsFinite(B.R.Y) && FMath::IsFinite(B.R.Z) && FMath::IsFinite(B.R.W);
}

struct FHoldAndLaunchMetrics
{
    double MaxDispMm = 0.;
    double MaxHoldSpeedKph = 0.;
    double MaxWheelRotRad = 0.;
    double MaxWearAfterHold = 0.;
    double PeakHoldRpm = 0.;
    double PeakHoldMotorRpm = 0.;
    double LaunchSpeedKphAt2p5s = 0.;
    double LaunchClutchAt2p5s = 0.;
    double SocDrainDuringHold = 0.;
    int32 HoldLostContacts = 0;
    int32 LaunchLostContacts = 0;
    int32 InvalidLedgers = 0;
    int32 NonFiniteSteps = 0;
    bool bLimiterTriggered = false;
};

FHoldAndLaunchMetrics SimulateGridHoldAndLaunch(
    const TourUltra::FVehicleProfile& Prof,
    double SlopeGrade,
    double SteerDegDuringHold)
{
    using namespace TourContact;
    FHoldAndLaunchMetrics M;
    FBody Body = MakeGridBody(Prof, SlopeGrade);
    const FVector StartX = Body.X;
    TourUltra::FVehicleState VS;
    VS.ApplyProfile(Prof);
    TourUltra::FBattery Battery;
    const double StartSoc = Battery.Soc;

    auto SurfaceHeight = [SlopeGrade](FVector P, double& Beyond) -> double
    {
        Beyond = -5.0; // well inside dry asphalt track
        return P.X * SlopeGrade;
    };
    auto ClassifyDry = [](const FPoint&) -> int32
    {
        return int32(TourTire::ESurface::DryAsphalt);
    };

    constexpr double FrameDt = 1. / 60.;
    constexpr int32 Substeps = 16; // 960 Hz exact production inner rate
    constexpr int32 HoldFrames = 600;   // 10.0 s standing-start countdown
    constexpr int32 LaunchFrames = 150; // 2.5 s post-release acceleration

    // Phase 1: 10.0 s full-throttle + steering-lock standing-start hold.
    for (int32 Frame = 0; Frame < HoldFrames; ++Frame)
    {
        FControls Ctl;
        Ctl.Pedal = 1.0;
        Ctl.Brake = 0.0;
        Ctl.Steer = SteerDegDuringHold;
        Ctl.Grip = 1.0;
        Ctl.bStartHold = true;
        // Inject shift requests during hold to verify GT3 locks 1st gear.
        if (Frame == 60) Ctl.ShiftRequest = 1;
        if (Frame == 120) Ctl.ShiftRequest = -1;

        FResult Res;
        SolveClassified(Body, Ctl, Battery, FrameDt, Substeps, SurfaceHeight,
            [&](int32, double HStep, const FBody& StepBody, const FPoint* Pts, const FResult& StepRes)
            {
                for (int32 I = 0; I < 4; ++I)
                    if (!Pts[I].Supported) ++M.HoldLostContacts;
                M.PeakHoldRpm = FMath::Max(M.PeakHoldRpm, StepRes.Power.EngineRpm);
                M.PeakHoldMotorRpm = FMath::Max(M.PeakHoldMotorRpm, StepRes.Power.Rpm[0]);
                if (StepRes.Power.bLimiterActive) M.bLimiterTriggered = true;
                (void)HStep;
                (void)StepBody;
            },
            Res, &VS, ClassifyDry);

        // Advance outer rigid body with averaged step force/torque (matches Chaos Commit).
        Body.Advance(Res.Force, Res.Torque, FrameDt);
        if (!IsBodyFinite(Body) || !FMath::IsFinite(Res.Power.EngineRpm)) ++M.NonFiniteSteps;
        if (!Res.Ledger.Validate()) ++M.InvalidLedgers;

        const double DispMm = (Body.X - StartX).Size() * 1000.;
        M.MaxDispMm = FMath::Max(M.MaxDispMm, DispMm);
        M.MaxHoldSpeedKph = FMath::Max(M.MaxHoldSpeedKph, Body.V.Size() * 3.6);
        for (int32 I = 0; I < 4; ++I)
            M.MaxWheelRotRad = FMath::Max(M.MaxWheelRotRad, FMath::Abs(Res.Rotation[I]));
    }
    M.SocDrainDuringHold = StartSoc - Battery.Soc;
    for (int32 I = 0; I < 4; ++I)
        M.MaxWearAfterHold = FMath::Max(M.MaxWearAfterHold, VS.Tire[I].Wear);

    // Phase 2: Lights-out release at T = 10.0 s -> 2.5 s full-throttle launch straight ahead.
    for (int32 Frame = 0; Frame < LaunchFrames; ++Frame)
    {
        FControls Ctl;
        Ctl.Pedal = 1.0;
        Ctl.Brake = 0.0;
        Ctl.Steer = 0.0;
        Ctl.Grip = 1.0;
        Ctl.bStartHold = false;

        FResult Res;
        SolveClassified(Body, Ctl, Battery, FrameDt, Substeps, SurfaceHeight,
            [&](int32, double, const FBody&, const FPoint* Pts, const FResult&)
            {
                for (int32 I = 0; I < 4; ++I)
                    if (!Pts[I].Supported) ++M.LaunchLostContacts;
            },
            Res, &VS, ClassifyDry);

        Body.Advance(Res.Force, Res.Torque, FrameDt);
        if (!IsBodyFinite(Body) || !FMath::IsFinite(Res.Power.EngineRpm)) ++M.NonFiniteSteps;
        if (!Res.Ledger.Validate()) ++M.InvalidLedgers;

        if (Frame == LaunchFrames - 1)
        {
            const FVector Fwd = Body.R.GetForwardVector();
            M.LaunchSpeedKphAt2p5s = (Body.V | Fwd) * 3.6;
            M.LaunchClutchAt2p5s = Res.Power.ClutchEngagement;
        }
    }
    return M;
}
}

bool FTourStandingStartPhysicsTest::RunTest(const FString&)
{
    using namespace TourContact;
    using namespace TourUltra;

    const FVehicleProfile Gt3Prof = TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3);
    const FVehicleProfile Su7Prof = TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::SU7Ultra);
    constexpr double SilverstoneGrade = 0.0;
    constexpr double SpaGridGrade = 0.0072; // +0.72% uphill grade per Track/SpaSurvey.inl

    // 1. 10.0 s full-throttle + 25 deg full-steering-lock hold & 2.5 s launch across all 4 vehicle x circuit pairs.
    {
        struct FScenario
        {
            const TCHAR* Name;
            FVehicleProfile Prof;
            double Grade;
            double MinLaunchKph;
        };
        const FScenario Scenarios[] = {
            { TEXT("GT3_Silverstone_Flat"), Gt3Prof, SilverstoneGrade, 60.0 },
            { TEXT("GT3_Spa_Slope0p72pct"), Gt3Prof, SpaGridGrade,     60.0 },
            { TEXT("SU7_Silverstone_Flat"), Su7Prof, SilverstoneGrade, 80.0 },
            { TEXT("SU7_Spa_Slope0p72pct"), Su7Prof, SpaGridGrade,     80.0 },
        };
        for (const FScenario& S : Scenarios)
        {
            const FHoldAndLaunchMetrics M = SimulateGridHoldAndLaunch(S.Prof, S.Grade, 25.0);
            UE_LOG(LogTemp, Display,
                TEXT("TOUR STANDINGSTART %s disp_mm=%.4f max_hold_kph=%.5f hold_lost=%d launch_lost=%d peak_rpm=%.1f motor_rpm=%.1f launch_kph=%.1f soc_drain=%.6f invalid_ledger=%d nonfinite=%d"),
                S.Name, M.MaxDispMm, M.MaxHoldSpeedKph, M.HoldLostContacts, M.LaunchLostContacts,
                M.PeakHoldRpm, M.PeakHoldMotorRpm, M.LaunchSpeedKphAt2p5s, M.SocDrainDuringHold,
                M.InvalidLedgers, M.NonFiniteSteps);

            TestTrue(FString::Printf(TEXT("%s: 10s hold displacement < 1.0 mm"), S.Name), M.MaxDispMm < 1.0);
            TestTrue(FString::Printf(TEXT("%s: 10s hold speed < 0.05 km/h"), S.Name), M.MaxHoldSpeedKph < 0.05);
            TestEqual(FString::Printf(TEXT("%s: zero contact loss during 10s hold"), S.Name), M.HoldLostContacts, 0);
            TestEqual(FString::Printf(TEXT("%s: zero contact loss during launch"), S.Name), M.LaunchLostContacts, 0);
            TestTrue(FString::Printf(TEXT("%s: zero wheel spin rotation during hold"), S.Name), M.MaxWheelRotRad < 1.e-9);
            TestTrue(FString::Printf(TEXT("%s: zero tire wear during hold"), S.Name), M.MaxWearAfterHold < 1.e-9);
            TestEqual(FString::Printf(TEXT("%s: FForceLedger validates every frame"), S.Name), M.InvalidLedgers, 0);
            TestEqual(FString::Printf(TEXT("%s: zero NaN/Inf across hold and launch"), S.Name), M.NonFiniteSteps, 0);
            TestTrue(FString::Printf(TEXT("%s: clean positive launch acceleration (> %.0f km/h @ T+2.5s)"), S.Name, S.MinLaunchKph),
                M.LaunchSpeedKphAt2p5s > S.MinLaunchKph);
            if (S.Prof.bGT3())
            {
                TestTrue(FString::Printf(TEXT("%s: GT3 revs >= 8400 RPM and hits limiter"), S.Name),
                    M.PeakHoldRpm >= 8400. && M.bLimiterTriggered);
                TestTrue(FString::Printf(TEXT("%s: GT3 clutch engages cleanly after lights-out"), S.Name),
                    M.LaunchClutchAt2p5s > 0.7);
            }
            else
            {
                TestTrue(FString::Printf(TEXT("%s: SU7 display pre-charge RPM >= 6500"), S.Name),
                    M.PeakHoldRpm >= 6500. && M.PeakHoldRpm <= EvStartHoldDisplayPeakRpm + 1.0);
                TestTrue(FString::Printf(TEXT("%s: SU7 audio virtual motor RPM >= 11000"), S.Name),
                    M.PeakHoldMotorRpm >= 11000. && M.PeakHoldMotorRpm <= EvStartHoldMaxVirtualRpm + 1.0);
                TestTrue(FString::Printf(TEXT("%s: SU7 hold SOC drain < 0.001"), S.Name),
                    M.SocDrainDuringHold < 0.001);
            }
        }
    }

    // 2. GT3 stationary free-revving response: idle stability (StartHoldIdleFeedForwardBandRpm),
    //    fast rev to redline (< 1.2 s), off-throttle overrun fall, gear lock, and brake pressure response.
    {
        FVehicleState VS;
        VS.ApplyProfile(Gt3Prof);
        VS.bStartHold = true;
        FBattery Pack;
        FContact C[4];
        for (int32 I = 0; I < 4; ++I)
        {
            C[I].LoadN = 3200.;
            C[I].SpeedMps = 0.;
            C[I].Asphalt = true;
            C[I].GripScale = 1.;
            C[I].SurfaceKind = int32(TourTire::ESurface::DryAsphalt);
        }
        constexpr double Dt = 1. / 120.;

        // 2a. 0% throttle for 2.0 s -> settles accurately at IdleRpm (1450 +/- 50 RPM).
        FOutput Out;
        for (int32 K = 0; K < 240; ++K)
            Out = TourUltra::Step(C, 0., 0., 0., Pack, &VS, Dt);
        TestTrue(TEXT("GT3 0% throttle holds steady idle within 1450 +/- 50 RPM"),
            FMath::Abs(Out.EngineRpm - Gt3Prof.IdleRpm) <= 50.);
        TestEqual(TEXT("GT3 gear stays pre-selected in 1st"), Out.Gear, 1);
        TestTrue(TEXT("GT3 clutch stays completely open during hold"), Out.ClutchEngagement < 1.e-6);

        // 2b. 100% throttle + 80% brake simultaneously -> freely revs to >= 8400 RPM in < 1.2 s AND builds hydraulic brake pressure.
        double TimeTo8400S = -1.;
        bool bHitLimiter = false;
        double PeakBrakeBar = 0.;
        for (int32 K = 1; K <= 144; ++K) // 1.2 s
        {
            VS.PendingShiftRequest = (K == 30) ? 1 : 0; // paddle ignored during hold
            Out = TourUltra::Step(C, 0., 1.0, 0.8, Pack, &VS, Dt);
            if (TimeTo8400S < 0. && Out.EngineRpm >= 8400.)
                TimeTo8400S = K * Dt;
            if (Out.bLimiterActive) bHitLimiter = true;
            PeakBrakeBar = FMath::Max(PeakBrakeBar, Out.BrakePressureFront);
            TestTrue(TEXT("GT3 zero drive force during free-rev"), FMath::Abs(Out.DriveN) < 1.e-6 && Out.DriveW < 1.e-6);
            TestEqual(TEXT("GT3 ignores paddle shift during hold"), Out.Gear, 1);
        }
        TestTrue(TEXT("GT3 reaches >= 8400 RPM in < 1.2 s under full throttle"),
            TimeTo8400S > 0. && TimeTo8400S < 1.2);
        TestTrue(TEXT("GT3 triggers ignition-cut rev limiter at redline"), bHitLimiter);
        TestTrue(TEXT("GT3 brake hydraulics respond naturally during hold (> 50 bar)"), PeakBrakeBar > 50.);

        // 2c. Progressive pedal curve verification (PedalProgressLinear / PedalProgressQuadratic).
        const double MidDemand = 0.5 * (PedalProgressLinear + PedalProgressQuadratic * 0.5);
        TestTrue(TEXT("Progressive pedal curve matches 0.35 at 50% pedal"),
            FMath::IsNearlyEqual(MidDemand, 0.35, 1.e-9));

        // 2d. Off-throttle overrun: RPM decays cleanly from redline back toward idle.
        const double PeakBeforeLift = Out.EngineRpm;
        for (int32 K = 0; K < 180; ++K) // 1.5 s coast-down
            Out = TourUltra::Step(C, 0., 0., 0., Pack, &VS, Dt);
        TestTrue(TEXT("GT3 RPM falls cleanly off-throttle during hold"),
            Out.EngineRpm < PeakBeforeLift - 2500. && Out.EngineRpm >= Gt3Prof.IdleRpm - 50.);

        // Verify StartHoldIdleFeedForwardBandRpm is positive and bounded.
        TestTrue(TEXT("StartHoldIdleFeedForwardBandRpm in physically sensible range"),
            StartHoldIdleFeedForwardBandRpm > 50. && StartHoldIdleFeedForwardBandRpm <= 500.);
    }

    // 3. SU7 Ultra stationary virtual pre-charge spool dynamics & exact release handoff.
    {
        FVehicleState VS;
        VS.ApplyProfile(Su7Prof);
        VS.bStartHold = true;
        FBattery Pack;
        FContact C[4];
        for (int32 I = 0; I < 4; ++I)
        {
            C[I].LoadN = 6000.;
            C[I].SpeedMps = 0.;
            C[I].Asphalt = true;
            C[I].GripScale = 1.;
            C[I].SurfaceKind = int32(TourTire::ESurface::DryAsphalt);
        }
        constexpr double Dt = 1. / 200.;

        // 0% throttle -> idle display RPM, 0 virtual motor RPM.
        FOutput Out = TourUltra::Step(C, 0., 0., 0., Pack, &VS, Dt);
        TestTrue(TEXT("SU7 idle display RPM matches EvStartHoldDisplayIdleRpm"),
            FMath::IsNearlyEqual(Out.EngineRpm, EvStartHoldDisplayIdleRpm, 1.0));
        TestTrue(TEXT("SU7 zero virtual motor RPM at 0% throttle"), Out.Rpm[0] < 1.e-3);

        // 100% throttle for 1*EvStartHoldSpoolTauS (0.140 s = 28 steps @ 200 Hz) -> ~63.2% of EvStartHoldMaxVirtualRpm.
        const int32 TauSteps = FMath::RoundToInt(EvStartHoldSpoolTauS / Dt);
        for (int32 K = 0; K < TauSteps; ++K)
            Out = TourUltra::Step(C, 0., 1.0, 0., Pack, &VS, Dt);
        const double ExpectedOneTau = EvStartHoldMaxVirtualRpm * (1. - FMath::Exp(-1.));
        TestTrue(TEXT("SU7 virtual pre-charge follows EvStartHoldSpoolTauS first-order response"),
            FMath::Abs(Out.Rpm[0] - ExpectedOneTau) < 150.);

        // Continue to 1.0 s total -> reaches >= 11000 motor RPM and >= 6500 display RPM with zero traction power.
        for (int32 K = TauSteps; K < 200; ++K)
            Out = TourUltra::Step(C, 0., 1.0, 0., Pack, &VS, Dt);
        TestTrue(TEXT("SU7 reaches >= 11000 virtual motor RPM at 100% throttle"), Out.Rpm[0] >= 11000.);
        TestTrue(TEXT("SU7 reaches >= 6500 display RPM at 100% throttle"),
            Out.EngineRpm >= 6500. && Out.EngineRpm <= EvStartHoldDisplayPeakRpm + 1.0);
        TestTrue(TEXT("SU7 zero drive/regen force and aux-only DCWatts during hold"),
            Out.DriveN == 0. && Out.DriveW == 0. && Out.RegenW == 0. && Out.DCWatts <= FSpec::AuxW + 1.e-6);

        // Lift off throttle for 0.6 s -> decays back cleanly toward idle.
        for (int32 K = 0; K < 120; ++K)
            Out = TourUltra::Step(C, 0., 0., 0., Pack, &VS, Dt);
        TestTrue(TEXT("SU7 virtual RPM decays cleanly off-throttle"),
            Out.Rpm[0] < 500. && Out.EngineRpm < EvStartHoldDisplayIdleRpm + 300.);

        // Release hold -> StartHoldVirtualRpm clears to 0 and positive electric drive engages immediately.
        VS.bStartHold = false;
        Out = TourUltra::Step(C, 0., 1.0, 0., Pack, &VS, Dt);
        TestTrue(TEXT("SU7 clears StartHoldVirtualRpm immediately on release"), VS.StartHoldVirtualRpm == 0.);
        TestTrue(TEXT("SU7 delivers immediate positive electric launch thrust on release"), Out.DriveN > 5000.);
    }

    // 4. Direct verification of named pinning constants:
    //    StartHoldAnchorStiffnessPerKg, StartHoldDampingRatio, StartHoldYawDampingPerKg,
    //    StartHoldMaxGripShare, and StartHoldAnchorResetDistM.
    {
        // 4a. Critical damping recovery from tangential + yaw perturbation without overshoot or chatter.
        FBody Body = MakeGridBody(Gt3Prof, SilverstoneGrade);
        TourUltra::FVehicleState VS;
        VS.ApplyProfile(Gt3Prof);
        TourUltra::FBattery Battery;
        auto FlatGround = [](FVector, double& Beyond) -> double { Beyond = -5.; return 0.; };
        auto DrySurf = [](const FPoint&) -> int32 { return int32(TourTire::ESurface::DryAsphalt); };

        // Capture anchor at origin first.
        FControls Ctl;
        Ctl.bStartHold = true;
        {
            FResult InitRes;
            SolveClassified(Body, Ctl, Battery, 1. / 60., 16, FlatGround,
                [](int32, double, const FBody&, const FPoint*, const FResult&) {}, InitRes, &VS, DrySurf);
        }
        TestTrue(TEXT("Anchor captured on first supported hold step"), VS.bStartHoldAnchorValid);

        // Apply a small 2 cm planar displacement + 0.3 rad/s yaw rate perturbation (< StartHoldAnchorResetDistM).
        Body.X.X += 0.02;
        Body.W.Z = 0.30;
        double MinX = Body.X.X;
        for (int32 F = 0; F < 60; ++F) // 1.0 s
        {
            FResult Res;
            SolveClassified(Body, Ctl, Battery, 1. / 60., 16, FlatGround,
                [](int32, double, const FBody&, const FPoint*, const FResult&) {}, Res, &VS, DrySurf);
            Body.Advance(Res.Force, Res.Torque, 1. / 60.);
            MinX = FMath::Min(MinX, Body.X.X);
        }
        TestTrue(TEXT("Critically damped anchor (StartHoldAnchorStiffnessPerKg & StartHoldDampingRatio) recovers without overshoot"),
            FMath::Abs(Body.X.X) < 1.e-3 && MinX > -0.002);
        TestTrue(TEXT("StartHoldYawDampingPerKg damps yaw perturbation to near zero"),
            FMath::Abs(Body.W.Z) < 1.e-3);

        // 4b. Teleport re-anchor guard (> StartHoldAnchorResetDistM) re-captures without yanking backward.
        Body.X.X = StartHoldAnchorResetDistM + 1.5;
        Body.V = FVector::ZeroVector;
        Body.W = FVector::ZeroVector;
        const double TeleportedX = Body.X.X;
        {
            FResult TeleportRes;
            SolveClassified(Body, Ctl, Battery, 1. / 60., 16, FlatGround,
                [](int32, double, const FBody&, const FPoint*, const FResult&) {}, TeleportRes, &VS, DrySurf);
            TestTrue(TEXT("Teleport exceeding StartHoldAnchorResetDistM cleanly re-anchors"),
                FMath::IsNearlyEqual(VS.StartHoldAnchorM.X, TeleportedX, 1.e-3));
            TestTrue(TEXT("Re-anchored step applies zero yank force"),
                TeleportRes.Ledger.TireLongitudinal.Size() < 10.);
        }

        // 4c. Static-friction hold force cap (StartHoldMaxGripShare): large sub-teleport offset saturates at <= 55% total grip.
        Body.X.X = VS.StartHoldAnchorM.X + 0.40; // < StartHoldAnchorResetDistM (0.50 m) -> K * 0.40 = 62.4 kN >> 0.55 * SumGripN
        {
            FResult CapRes;
            SolveClassified(Body, Ctl, Battery, 1. / 960., 1, FlatGround,
                [](int32, double, const FBody&, const FPoint*, const FResult&) {}, CapRes, &VS, DrySurf);
            double SumGrip = 0.;
            for (int32 I = 0; I < 4; ++I) SumGrip += CapRes.Power.Wheel[I].GripN;
            const double PlanarHoldN = (CapRes.Ledger.TireLongitudinal + CapRes.Ledger.TireLateral).Size();
            TestTrue(TEXT("Hold force saturates cleanly at StartHoldMaxGripShare * SumGripN"),
                SumGrip > 1000. && PlanarHoldN <= StartHoldMaxGripShare * SumGrip * 1.001 && PlanarHoldN >= StartHoldMaxGripShare * SumGrip * 0.95);
            TestTrue(TEXT("Saturated hold step still satisfies FForceLedger::Validate"), CapRes.Ledger.Validate());
        }
    }

    return true;
}
#endif
