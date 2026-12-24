#include "TourBrakeModes.h"
#include "TourBrakeSurface.h"
#include "TourBrakePlanner.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include <limits>

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeModesTest, "UnrealTour.Drive.BrakeModes",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakeModesTest::RunTest(const FString&)
{
    using namespace TourBrakeModes;
    const auto Print = [](const FString& Text)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKEMODE %s"), *Text);
    };

    // 1. Setup profiles and mode resolution.
    {
        const FSetupProfile Road = FSetupProfile::Road();
        const FSetupProfile Race = FSetupProfile::GT3Race();
        const FSetupProfile End = FSetupProfile::GT3Endurance();
        const FSetupProfile Wet = FSetupProfile::Wet();
        Print(FString::Printf(TEXT("profiles: road mu=%.2f aero=%.2f abs=%.3f | race mu=%.2f aero=%.2f torque=%.0f | end mu=%.2f | wet mu=%.2f/wet=%.1f"),
            Road.Compound.DryMu, Road.Aero.BrakeDeltaClA, Road.Controller.Abs.TargetSlip,
            Race.Compound.DryMu, Race.Aero.BrakeDeltaClA, Race.Controller.Hardware.Front.Caliper.PistonDiameterM,
            End.Compound.DryMu, Wet.Compound.DryMu, Wet.Wetness));
        TestTrue(TEXT("GT3 race profile is the active default setup"),
            Race.Preset == ESetupPreset::GT3Sprint && Race.Compound.DryMu > 1.4 &&
            Race.Aero.BrakeDeltaClA > .9 && Race.Controller.Abs.bEnabled &&
            Race.Controller.Hardware.Front.Pad.MuOptimal > .55);
        TestTrue(TEXT("Road profile disables active braking aero and launch envelope"),
            Road.Aero.BrakeDeltaClA == 0. && !Road.Launch.bEnabled &&
            FMath::Abs(Road.Compound.DryMu - 1.22) < 1e-9);
        TestTrue(TEXT("Endurance profile uses a milder compound and larger cooling"),
            End.Compound.DryMu < Race.Compound.DryMu && End.Thermal.DiscToAirSpeedWPerKPerMps >
            Race.Thermal.DiscToAirSpeedWPerKPerMps && End.Preset == ESetupPreset::GT3Endurance);
        TestTrue(TEXT("Wet profile sets wetness, wet surface and reduced aero"),
            Wet.Wetness == 1. && Wet.Surface == int32(TourBrakeSurface::EBrakeSurface::WetAsphalt) &&
            Wet.Aero.BrakeDeltaClA < Race.Aero.BrakeDeltaClA && Wet.Compound.WetMu > Race.Compound.WetMu);
        const FSetupProfile ModeRoad = FSetupProfile::ForMode(EBrakeMode::Road);
        const FSetupProfile ModeRace = FSetupProfile::ForMode(EBrakeMode::Race, .9);
        const FSetupProfile ModeWet = FSetupProfile::ForMode(EBrakeMode::Wet);
        const FSetupProfile ModeEnd = FSetupProfile::ForMode(EBrakeMode::Endurance);
        const FSetupProfile ModeCustom = FSetupProfile::ForMode(EBrakeMode::Custom);
        TestTrue(TEXT("ForMode maps all modes"),
            ModeRoad.Preset == ESetupPreset::RoadCarbonCeramic && ModeRace.Preset == ESetupPreset::GT3Sprint &&
            ModeWet.Preset == ESetupPreset::Wet && ModeEnd.Preset == ESetupPreset::GT3Endurance &&
            ModeCustom.Preset == ESetupPreset::GT3Sprint && FMath::Abs(ModeRace.GripScale - .9) < 1e-9);
        TestTrue(TEXT("Mode names round-trip"),
            FString(FSetupProfile::ModeName(EBrakeMode::Race)) == TEXT("race") &&
            FSetupProfile::ParseMode(TEXT("WET")) == EBrakeMode::Wet &&
            FSetupProfile::ParseMode(TEXT("endurance")) == EBrakeMode::Endurance &&
            FSetupProfile::ParseMode(TEXT("anything")) == EBrakeMode::Custom);
    }

    // 2. HUD and audio cues from live controller output.
    {
        TourBrakeController::FControllerConfig Cfg = TourBrakeController::FControllerConfig::GT3Race();
        TourBrakeController::FControllerState State;
        TourBrakeController::ResetState(State, Cfg);
        TourBrakeController::FControllerInput In;
        In.Pedal = 1.;
        In.SpeedMps = 70.;
        In.Dt = 1. / 120.;
        for (int32 I = 0; I < 4; ++I)
        {
            In.WheelSpeedMps[I] = 70.;
            In.SlipRatio[I] = -.10;
            In.TireCapacityN[I] = I < 2 ? 12000. : 6500.;
            In.TireLoadN[I] = I < 2 ? 8500. : 4000.;
        }
        TourBrakeController::FControllerOutput Out;
        for (int32 K = 0; K < 240; ++K) Out = TourBrakeController::Step(State, Cfg, In);
        FHudState Hud;
        const TourBrakePlanner::FBrakeEnvelope Env = TourBrakePlanner::FBrakeEnvelope::GT3Race();
        UpdateHud(Hud, Out, Env, 70., .8, .9, 1. / 120.);
        Print(FString::Printf(TEXT("hud: p=%.0f/%.0f bar surf=%.0f pad=%.0f fluid=%.0f fade=%.3f warn=%d abs=%d duty=%.2f stop100=%.1f stop0=%.1f"),
            Hud.PressureFrontBar, Hud.PressureRearBar, Hud.DiscSurfaceFrontC, Hud.PadFrontC,
            Hud.FluidC, Hud.FadeMin, Hud.WarningLevel, int32(Hud.bAbsActive), Hud.AbsDuty,
            Hud.StopDistanceTo100M, Hud.StopDistanceToZeroM));
        TestTrue(TEXT("HUD reflects pressures, temperatures and ABS"),
            Hud.PressureFrontBar > 0. && Hud.DiscSurfaceFrontC > 40. && Hud.FadeMin > 0. &&
            Hud.FadeMin <= 1.001 && Hud.bAbsActive && Hud.AbsDuty > 0.);
        TestTrue(TEXT("HUD stop-distance guidance is positive and ordered"),
            Hud.StopDistanceTo100M > 50. && Hud.StopDistanceToZeroM > Hud.StopDistanceTo100M);
        TestTrue(TEXT("HUD warning level starts at zero for a cool stop"), Hud.WarningLevel == 0);
        // Hot warning state.
        TourBrakeController::FControllerOutput HotOut = Out;
        for (int32 I = 0; I < 4; ++I)
        {
            HotOut.Wheel[I].PadFade = .55;
            HotOut.Wheel[I].PadC = 700.;
            HotOut.Wheel[I].FluidC = 310.;
            HotOut.Wheel[I].bPadFadeWarning = true;
            HotOut.Wheel[I].bFluidWarning = true;
            HotOut.Wheel[I].bDiscGlow = true;
        }
        HotOut.ThermalFadeMin = .55;
        UpdateHud(Hud, HotOut, Env, 30., 0., 1., 1. / 120.);
        TestTrue(TEXT("HUD raises warnings on fade and fluid boil"),
            Hud.WarningLevel == 2 && Hud.bPadFadeWarning && Hud.bFluidWarning && Hud.bDiscGlow);
        FAudioCueState Cue;
        UpdateAudioCues(Cue, Hud, HotOut, 30., 1. / 120.);
        Print(FString::Printf(TEXT("audio hot: squeal=%.2f grind=%.2f abs=%.2fHz fade=%.2f fluid=%.2f"),
            Cue.SquealLevel, Cue.GrindLevel, Cue.AbsPulseHz, Cue.FadeBeep, Cue.FluidAlert));
        TestTrue(TEXT("Hot faded brakes trigger grind and fade/fluid cues"),
            Cue.GrindLevel > .1 && Cue.FadeBeep > .1 && Cue.FluidAlert > .1 && Cue.bActive);
        FAudioCueState ColdCue;
        FHudState ColdHud;
        UpdateHud(ColdHud, Out, Env, 15., 0., 1., 1. / 120.);
        UpdateAudioCues(ColdCue, ColdHud, Out, 15., 1. / 120.);
        TestTrue(TEXT("Cues are bounded in [0,1] and finite"),
            FMath::IsFinite(ColdCue.SquealLevel) && ColdCue.GrindLevel >= 0. && ColdCue.GrindLevel <= 1. &&
            ColdCue.FadeBeep >= 0. && ColdCue.FadeBeep <= 1.);
    }

    // 3. Auto-brake corner aid.
    {
        const TourBrakePlanner::FBrakeEnvelope Env = TourBrakePlanner::FBrakeEnvelope::GT3Race();
        FAutoBrakeState State;
        State.bEnabled = true;
        double Pedal = 0.;
        for (int32 K = 0; K < 120; ++K)
            Pedal = AutoBrakePedal(State, Env, 70., 25., 320., 1. / 120.);
        Print(FString::Printf(TEXT("auto-brake need=%.2f m/s2 pedal=%.3f active=%d"), State.TargetDecelMps2, Pedal, int32(State.bActive)));
        TestTrue(TEXT("Auto-brake requests deceleration when approaching a corner too fast"),
            State.bActive && State.TargetDecelMps2 > 4. && Pedal > .25 && Pedal <= 1.);
        double NearPedal = Pedal;
        for (int32 K = 0; K < 120; ++K)
            NearPedal = AutoBrakePedal(State, Env, 25.2, 25., 5., 1. / 120.);
        TestTrue(TEXT("Auto-brake releases near corner speed and distance"), !State.bActive && NearPedal < .05);
        FAutoBrakeState Off;
        Off.bEnabled = false;
        TestTrue(TEXT("Auto-brake disabled returns zero pedal"),
            AutoBrakePedal(Off, Env, 70., 25., 100., 1. / 120.) == 0. && !Off.bActive);
        TestTrue(TEXT("Auto-brake pedal stays bounded under non-finite input"),
            FMath::IsFinite(AutoBrakePedal(State, Env, std::numeric_limits<double>::quiet_NaN(),
                25., 100., 1. / 120.)));
    }

    // 4. Input helper curves.
    {
        TestTrue(TEXT("Gamepad curve has deadzone, endpoints and monotonic shape"),
            GamepadBrakeCurve(0., .05, 1.35) == 0. && GamepadBrakeCurve(.05, .05, 1.35) == 0. &&
            GamepadBrakeCurve(1., .05, 1.35) == 1. &&
            GamepadBrakeCurve(.3, .05, 1.35) < GamepadBrakeCurve(.6, .05, 1.35));
        double Cur = 0.;
        double TimeTo90 = -1.;
        for (int32 K = 0; K < 120; ++K)
        {
            Cur = KeyboardBrakeStep(Cur, 1., 1. / 120., 9., 14.);
            if (TimeTo90 < 0. && Cur >= .9) TimeTo90 = (K + 1) / 120.;
        }
        TestTrue(TEXT("Keyboard helper reaches 90 percent in ~0.10-0.12 s"),
            TimeTo90 > .095 && TimeTo90 < .125 && Cur > .999);
        TestTrue(TEXT("Keyboard helper release is faster than attack"),
            KeyboardBrakeStep(1., 0., .05, 9., 14.) < .5);
        TestTrue(TEXT("Keyboard helper handles zero dt and non-finite"), 
            KeyboardBrakeStep(.5, 1., 0., 9., 14.) == .5 &&
            FMath::IsFinite(KeyboardBrakeStep(std::numeric_limits<double>::quiet_NaN(), 1., 1. / 60., 9., 14.)));
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeSurfaceTest, "UnrealTour.Drive.BrakeSurface",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakeSurfaceTest::RunTest(const FString&)
{
    using namespace TourBrakeSurface;
    const auto Print = [](const FString& Text)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKESURF %s"), *Text);
    };

    // 1. Surface table and wetness/hydroplaning.
    {
        bool bHydro = false;
        const double Dry = SurfaceMuFor(EBrakeSurface::DryAsphalt, 0., 50., bHydro);
        const double Wet = SurfaceMuFor(EBrakeSurface::WetAsphalt, 1., 50., bHydro);
        const double StandingLow = SurfaceMuFor(EBrakeSurface::StandingWater, 1., 15., bHydro);
        const bool bLowHydro = bHydro;
        const double StandingHigh = SurfaceMuFor(EBrakeSurface::StandingWater, 1., 80., bHydro);
        const bool bHighHydro = bHydro;
        Print(FString::Printf(TEXT("surface mu dry=%.3f wet=%.3f standing15=%.3f(hydro=%d) standing80=%.3f(hydro=%d)"),
            Dry, Wet, StandingLow, int32(bLowHydro), StandingHigh, int32(bHighHydro)));
        TestTrue(TEXT("Dry asphalt full mu and no hydroplaning"), Dry == 1. && !bLowHydro);
        TestTrue(TEXT("Wet asphalt reduces mu"), Wet < .85 && Wet > .55);
        TestTrue(TEXT("Standing water at high speed hydroplanes"), bHighHydro && StandingHigh < StandingLow);
        TestTrue(TEXT("Surface table keeps the expected ordering"),
            Lookup(EBrakeSurface::DryAsphalt).MuScale > Lookup(EBrakeSurface::Kerb).MuScale &&
            Lookup(EBrakeSurface::Kerb).MuScale > Lookup(EBrakeSurface::WetAsphalt).MuScale &&
            Lookup(EBrakeSurface::WetAsphalt).MuScale > Lookup(EBrakeSurface::Gravel).MuScale &&
            Lookup(EBrakeSurface::Gravel).MuScale > Lookup(EBrakeSurface::Grass).MuScale);
        TestTrue(TEXT("Surface names exist"), FString(SurfaceName(EBrakeSurface::Kerb)) == TEXT("kerb") &&
            FString(SurfaceName(EBrakeSurface::Debris)) == TEXT("debris"));
    }

    // 2. Gradient, cross-slope and environment evaluation.
    {
        TestTrue(TEXT("Gradient accel is symmetric"), FMath::Abs(GradientAccelMps2(0.) ) < 1e-9 &&
            GradientAccelMps2(10.) > 1.5 && GradientAccelMps2(-10.) < -1.5);
        FEnvironment Env;
        Env.Wetness = .6;
        Env.GradientDeg = 5.;
        Env.CrossSlopeDeg = 3.;
        Env.Debris = .5;
        Env.Surface[0] = int32(EBrakeSurface::DryAsphalt);
        Env.Surface[1] = int32(EBrakeSurface::Kerb);
        Env.Surface[2] = int32(EBrakeSurface::Grass);
        Env.Surface[3] = int32(EBrakeSurface::WetAsphalt);
        Env.Kerb[1] = 1.;
        Env.Flatspot[0] = .5;
        const double Loads[4] = {5000., 5000., 4000., 4000.};
        const auto Out = Evaluate(Env, 40., Loads);
        Print(FString::Printf(TEXT("env: mu=%.3f/%.3f/%.3f/%.3f kerbF=%.1f grade=%.2f lat=%.2f debrisCool=%.2f flat=%.2f"),
            Out.MuScale[0], Out.MuScale[1], Out.MuScale[2], Out.MuScale[3], Out.KerbRumbleForceN[1],
            Out.GradeAccelMps2, Out.LateralGradeAccelMps2, Out.DebrisCoolingScale, Out.FlatspotGripScale[0]));
        TestTrue(TEXT("Environment applies gradient, cross-slope and debris scales"),
            FMath::IsFinite(Out.GradeAccelMps2) && FMath::IsFinite(Out.LateralGradeAccelMps2) &&
            Out.LateralGradeAccelMps2 != 0. && Out.DebrisCoolingScale < 1. && Out.DebrisGripScale < 1.);
        TestTrue(TEXT("Kerb flag and rumble force are active"),
            Out.bKerb[1] && FMath::Abs(Out.KerbRumbleForceN[1]) > 1.);
        TestTrue(TEXT("Flat spot reduces grip"), Out.FlatspotGripScale[0] < 1. && Out.bFlatspotWarning);
        TestTrue(TEXT("Cross slope shifts left/right grip"), FMath::Abs(Out.MuScale[0] - Out.MuScale[1]) > .01);
        TestTrue(TEXT("Per-wheel mu ordering respects surface and debris"),
            Out.MuScale[0] > Out.MuScale[2] && Out.MuScale[1] > Out.MuScale[2]);
    }

    // 3. Stateful debris pickup, recovery and flat spots.
    {
        FState State;
        ResetState(State);
        FStepInput In;
        In.SpeedMps = 30.;
        In.Dt = 1. / 60.;
        for (int32 I = 0; I < 4; ++I) { In.LoadN[I] = 4000.; In.Surface[I] = int32(EBrakeSurface::DryAsphalt); }
        FEnvironmentOutput Out;
        for (int32 K = 0; K < 120; ++K) Out = Step(State, In);
        const double DryMu = Out.MuScale[0];
        for (int32 I = 0; I < 4; ++I) In.Surface[I] = int32(EBrakeSurface::Gravel);
        for (int32 K = 0; K < 120; ++K) Out = Step(State, In);
        const double DebrisAfter = State.Debris;
        TestTrue(TEXT("Driving on gravel picks up debris"),
            DebrisAfter > .25 && Out.bDebrisWarning && Out.DebrisCoolingScale < 1. && Out.DebrisGripScale < 1.);
        for (int32 I = 0; I < 4; ++I)
        {
            In.Surface[I] = int32(EBrakeSurface::DryAsphalt);
            In.SlipRatio[I] = -.55; // locked wheel on asphalt
        }
        for (int32 K = 0; K < 240; ++K) Out = Step(State, In);
        Print(FString::Printf(TEXT("debris=%.3f flatspot0=%.3f flatshrink=%.2f mu0=%.3f drymu=%.3f"),
            DebrisAfter, State.Flatspot[0], Out.FlatspotGripScale[0], Out.MuScale[0], DryMu));
        TestTrue(TEXT("Locked wheel creates a flat spot and grip loss"),
            State.Flatspot[0] > .3 && Out.FlatspotGripScale[0] < .95 && Out.bFlatspotWarning);
        for (int32 I = 0; I < 4; ++I) In.SlipRatio[I] = 0.;
        for (int32 K = 0; K < 600; ++K) Out = Step(State, In);
        TestTrue(TEXT("Debris and flat spots slowly recover on clean asphalt"),
            State.Debris < DebrisAfter && State.Flatspot[0] < 1.);
        // Surface braking distances: dry < wet < gravel/grass, downhill > flat > uphill.
        const double DryDist = BrakingDistanceOnSurfaceM(100. / 3.6, 0., 1.0, 0., 0., 2435.);
        const double WetDist = BrakingDistanceOnSurfaceM(100. / 3.6, 0., 1.0, 1., 0., 2435.);
        const double GrassDist = BrakingDistanceOnSurfaceM(100. / 3.6, 0., .46, 0., 0., 2435.);
        const double Downhill = BrakingDistanceOnSurfaceM(100. / 3.6, 0., 1.0, 0., -8., 2435.);
        const double Uphill = BrakingDistanceOnSurfaceM(100. / 3.6, 0., 1.0, 0., 8., 2435.);
        Print(FString::Printf(TEXT("100->0 distances dry=%.1f wet=%.1f grass=%.1f uphill=%.1f downhill=%.1f"),
            DryDist, WetDist, GrassDist, Uphill, Downhill));
        TestTrue(TEXT("Wet and grass stop distances exceed dry"), WetDist > DryDist && GrassDist > WetDist);
        TestTrue(TEXT("Downhill stops longer and uphill shorter"), Downhill > DryDist && Uphill < DryDist);
        const double NF = std::numeric_limits<double>::quiet_NaN();
        FState BadState;
        ResetState(BadState);
        FStepInput BadIn;
        BadIn.SpeedMps = NF;
        BadIn.Dt = NF;
        BadIn.Wetness = NF;
        BadIn.GradientDeg = NF;
        for (int32 I = 0; I < 4; ++I) { BadIn.LoadN[I] = NF; BadIn.SlipRatio[I] = NF; }
        const auto Bad = Step(BadState, BadIn);
        TestTrue(TEXT("Non-finite surface inputs stay finite"),
            FMath::IsFinite(Bad.MuScale[0]) && FMath::IsFinite(Bad.GradeAccelMps2));
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakePlannerTest, "UnrealTour.Drive.BrakePlanner",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakePlannerTest::RunTest(const FString&)
{
    using namespace TourBrakePlanner;
    const auto Print = [](const FString& Text)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKEPLAN %s"), *Text);
    };
    const FBrakeEnvelope Env = FBrakeEnvelope::GT3Race();
    const FBrakeEnvelope Old = FBrakeEnvelope::RoadLegacy();

    // 1. Envelope and deceleration breakdown.
    {
        const auto At300 = DecelAtSpeed(Env, 300. / 3.6, 1.);
        const auto At300Coast = DecelAtSpeed(Env, 300. / 3.6, 0.);
        const auto At100 = DecelAtSpeed(Env, 100. / 3.6, 1.);
        const auto OldAt300 = DecelAtSpeed(Old, 300. / 3.6, 1.);
        Print(FString::Printf(TEXT("decel300 race=%.3f g (coast %.3f) 100=%.3f g old300=%.3f g down300=%.0f drag300=%.0f front/rear=%.0f/%.0f"),
            At300.DecelG, At300Coast.DecelG, At100.DecelG, OldAt300.DecelG,
            At300.DownforceN, At300.DragN, At300.FrontTireN, At300.RearTireN));
        TestTrue(TEXT("Planner decel at 300 km/h is a conservative ~1.45-1.85 g"),
            At300.DecelG > 1.4 && At300.DecelG < 1.85);
        TestTrue(TEXT("Planner decel at 100 km/h is lower than at 300"), At100.DecelG < At300.DecelG);
        TestTrue(TEXT("Braking deploy adds downforce and deceleration"),
            At300.DownforceN > At300Coast.DownforceN * 2. && At300.DecelG > At300Coast.DecelG + .05);
        TestTrue(TEXT("GT3 planner decel exceeds legacy road decel"), At300.DecelG > OldAt300.DecelG + .15);
        TestTrue(TEXT("Torque limits are not binding at 300 km/h"), At300.TorqueLimitN > At300.FrontTireN + At300.RearTireN);
        TestTrue(TEXT("Load transfers to the front axle"), At300.FrontLoadN > At300.RearLoadN);
    }

    // 2. Stop distances and corner speeds.
    {
        const double Race300100 = StopDistanceM(Env, 300. / 3.6, 100. / 3.6);
        const double Old300100 = StopDistanceM(Old, 300. / 3.6, 100. / 3.6);
        const double Race3000 = StopDistanceM(Env, 300. / 3.6, 0.);
        const double Race2000 = StopDistanceM(Env, 200. / 3.6, 0.);
        const double Race1000 = StopDistanceM(Env, 100. / 3.6, 0.);
        const double Wet300100 = StopDistanceM(Env, 300. / 3.6, 100. / 3.6, 1., .78);
        Print(FString::Printf(TEXT("planner stops: race 300-100=%.1f m old=%.1f m 300-0=%.1f 200-0=%.1f 100-0=%.1f wet300-100=%.1f"),
            Race300100, Old300100, Race3000, Race2000, Race1000, Wet300100));
        TestTrue(TEXT("Planner GT3 stop 300->100 is inside 175-215 m"), Race300100 > 175. && Race300100 < 215.);
        TestTrue(TEXT("Planner legacy stop 300->100 is ~230-260 m"), Old300100 > 225. && Old300100 < 260.);
        TestTrue(TEXT("Planner GT3 stop is significantly shorter than legacy"), Race300100 < Old300100 - 30.);
        TestTrue(TEXT("Planner stop distances order correctly"),
            Race3000 > Race2000 && Race2000 > Race1000 && Race3000 > Race300100);
        TestTrue(TEXT("Wet surface lengthens the planner stop"), Wet300100 > Race300100 + 20.);
        TestTrue(TEXT("Downhill lengthens and uphill shortens stop distance"),
            StopDistanceM(Env, 300. / 3.6, 100. / 3.6, 1., 1., -5.) > Race300100 &&
            StopDistanceM(Env, 300. / 3.6, 100. / 3.6, 1., 1., 5.) < Race300100);
        const double V100 = CornerSpeedMps(Env, 100.);
        const double V50 = CornerSpeedMps(Env, 50.);
        const double VOld = CornerSpeedMps(Old, 100.);
        Print(FString::Printf(TEXT("corner speed R100: gt3=%.1f kph legacy=%.1f kph R50=%.1f kph lat_g=%.3f"),
            V100 * 3.6, VOld * 3.6, V50 * 3.6, LateralAccelG(Env, V100)));
        TestTrue(TEXT("Corner speed grows with radius"), V100 > V50 && V50 > 5.);
        TestTrue(TEXT("GT3 corner speed exceeds legacy on the same radius"), V100 > VOld * 1.04);
        TestTrue(TEXT("Lateral use factor reduces corner speed"),
            CornerSpeedMps(Env, 100., .7) < V100 && LateralAccelG(Env, 30., .5) < LateralAccelG(Env, 30., 1.));
    }

    // 3. Brake points, reaction and inverse speed.
    {
        const double Reaction = ReactionDistanceM(Env, 70.);
        const double BrakePoint = BrakePointDistanceM(Env, 70., 30.);
        const double PureStop = StopDistanceM(Env, 70., 30.);
        Print(FString::Printf(TEXT("brake point 70->30: reaction=%.1f stop=%.1f total=%.1f m"), Reaction, PureStop, BrakePoint));
        TestTrue(TEXT("Reaction distance is speed times reaction time"),
            FMath::Abs(Reaction - 70. * Env.ReactionTimeS) < 1e-9);
        TestTrue(TEXT("Brake point equals reaction plus stop distance"), FMath::Abs(BrakePoint - Reaction - PureStop) < 1e-6);
        const double Vmax = MaxSpeedForDistanceM(Env, BrakePoint, 30.);
        TestTrue(TEXT("Inverse max speed recovers the braking-start speed"), FMath::Abs(Vmax - 70.) < .5);
        const double Delta = EstimateLapTimeDeltaS(Old, Env, 300., 10);
        Print(FString::Printf(TEXT("lap-time delta estimate per straight = %.3f s"), Delta));
        TestTrue(TEXT("New envelope predicts a faster lap delta"), Delta < 0. && Delta > -2.);
        const double NF = std::numeric_limits<double>::quiet_NaN();
        const auto Bad = DecelAtSpeed(Env, NF, NF, NF, NF);
        TestTrue(TEXT("Non-finite planner inputs stay finite"),
            FMath::IsFinite(Bad.DecelMps2) && FMath::IsFinite(Bad.DownforceN));
        TestTrue(TEXT("Non-finite stop distance stays finite"), FMath::IsFinite(StopDistanceM(Env, NF, NF)));
    }
    return true;
}
#endif
