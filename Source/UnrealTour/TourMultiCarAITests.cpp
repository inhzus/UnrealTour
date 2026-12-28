#if WITH_DEV_AUTOMATION_TESTS
#include "TourMode.h"
#include "TourDisplay.h"
#include "TourRaceSession.h"
#include "TourRacingDriver.h"
#include "TourSettings.h"
#include "AI/TourAIFrenetLattice.h"
#include "AI/TourAILongitudinalArbitrator.h"
#include "AI/TourAITacticalPlanner.h"
#include "AI/TourAITrajectorySolver.h"
#include "Menu/TourMenuModel.h"
#include "Track/MonzaSurveyMeta.h"
#include "Track/TourTrack.h"
#include "Track/TourTrackRegistry.h"
#include "Track/TourTrackWetness.h"
#include "Track/CircuitLayout.h"
#include "Vehicle/TourCarBody.h"
#include "Vehicle/TourVehicleRegistry.h"
#include "Vehicle/Physics/TourSteering.h"
#include "Vehicle/Physics/UltraDrive.h"
#include "Camera/PlayerCameraManager.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "HAL/FileManager.h"
#include "Input/Events.h"
#include <limits>
#include "Misc/AutomationTest.h"
#include "Misc/Paths.h"
#include "Slate/SceneViewport.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMultiCarAIUnitTest, "UnrealTour.Drive.MultiCarAI",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourMultiCarAIUnitTest::RunTest(const FString&)
{
    using namespace TourMenu;
    using namespace TourDrive;
    using namespace TourRace;

    // 1. Decoupled Race Mode & AI Count session model + INI persistence round-trip.
    {
        FMenuState State;
        TestTrue(TEXT("Default race mode is Race"), State.RaceMode == ERaceMode::Race);
        TestEqual(TEXT("Default Race effective AI count is 7"), EffectiveAICount(State), DefaultRaceAICount);
        TestEqual(TEXT("Default Race total grid cars is 8"), TotalGridCars(State), MaxGridCars);
        TestEqual(TEXT("Default Race lap count is 3"), State.LapCount, DefaultLapCount);
        TestEqual(TEXT("Qualifying MinAICount is 0"), MinAICount(ERaceMode::Qualifying), 0);
        TestEqual(TEXT("Qualifying MaxAICount is 1"), MaxAICount(ERaceMode::Qualifying), 1);
        TestEqual(TEXT("Race MinAICount is 1"), MinAICount(ERaceMode::Race), 1);
        TestEqual(TEXT("Race MaxAICount is MaxGridCars-1"), MaxAICount(ERaceMode::Race), MaxGridCars - 1);
        TestEqual(TEXT("Spectate MinAICount is 2"), MinAICount(ERaceMode::Spectate), 2);
        TestEqual(TEXT("Spectate MaxAICount is MaxGridCars"), MaxAICount(ERaceMode::Spectate), MaxGridCars);

        ERaceMode Parsed = ERaceMode::Race;
        TestTrue(TEXT("Parse solo alias -> Qualifying"), ParseRaceMode(TEXT("solo"), Parsed) && Parsed == ERaceMode::Qualifying);
        TestTrue(TEXT("Parse qualifying"), ParseRaceMode(TEXT("Qualifying"), Parsed) && Parsed == ERaceMode::Qualifying);
        TestTrue(TEXT("Parse race"), ParseRaceMode(TEXT("Race"), Parsed) && Parsed == ERaceMode::Race);
        TestTrue(TEXT("Parse spectate"), ParseRaceMode(TEXT("SPECTATE"), Parsed) && Parsed == ERaceMode::Spectate);
        TestFalse(TEXT("Reject unknown mode"), ParseRaceMode(TEXT("drift"), Parsed));

        SetRaceMode(State, ERaceMode::Race);
        TestTrue(TEXT("Race mode enables AI opponents"), State.RaceMode == ERaceMode::Race && EffectiveAICount(State) >= 1);
        SetAICount(State, 3);
        TestEqual(TEXT("Race + 3 AI = 4 grid cars"), TotalGridCars(State), 4);

        SetRaceMode(State, ERaceMode::Spectate);
        TestEqual(TEXT("Spectate with 3 AI has 0 human + 3 AI"), TotalGridCars(State), 3);
        SetAICount(State, 1);
        TestEqual(TEXT("Spectate clamps AI count to at least 2"), EffectiveAICount(State), 2);
        SetAICount(State, 99);
        TestEqual(TEXT("Spectate clamps AI count to MaxGridCars"), EffectiveAICount(State), MaxGridCars);

        const FString Dir = FPaths::ProjectSavedDir() / TEXT("MultiCarTest")
            / FString::Printf(TEXT("%d"), FPlatformProcess::GetCurrentProcessId());
        const FString IniPath = Dir / TEXT("MainMenu.ini");
        IFileManager::Get().DeleteDirectory(*Dir, false, true);
        SetAICount(State, 2);
        SetLapCount(State, 5);
        TestTrue(TEXT("Write menu config with RaceMode/AICount/LapCount"), WriteUserConfig(IniPath, State, TEXT("")));
        const FConfigValues Reloaded = ReadConfigFile(IniPath);
        TestEqual(TEXT("Saved ConfigVersion is 2"), Reloaded.ConfigVersion, FString(TEXT("2")));
        TestEqual(TEXT("Saved RaceMode is spectate"), Reloaded.RaceMode, FString(TEXT("spectate")));
        TestEqual(TEXT("Saved AICount is 2"), Reloaded.AICount, FString(TEXT("2")));
        TestEqual(TEXT("Saved LapCount is 5"), Reloaded.LapCount, FString(TEXT("5")));
        FMenuState Restored;
        ApplyConfig(Restored, Reloaded);
        TestTrue(TEXT("Restored Spectate mode with 2 AI and 5 Laps"),
            Restored.RaceMode == ERaceMode::Spectate && EffectiveAICount(Restored) == 2 && Restored.LapCount == 5);
        IFileManager::Get().DeleteDirectory(*Dir, false, true);
    }

    // 2. Staggered Silverstone grid geometry & FLap::ResetGridSlot behind-the-line start.
    TArray<FVector> Samples;
    ATourTrack::BuildCenterline(Samples);
    FRoute Road;
    Road.Init(Samples, ATourTrack::HalfWidth);
    {
        FMenuState Gt3Menu;
        FConfigValues Gt3Cfg;
        Gt3Cfg.Vehicle = TEXT("GT3");
        Gt3Cfg.RaceMode = TEXT("spectate");
        Gt3Cfg.AICount = TEXT("2");
        ApplyConfig(Gt3Menu, Gt3Cfg);

        const TArray<FGridSlotSpec> SpectateGrid = BuildGrid(Gt3Menu);
        TestEqual(TEXT("2-car Spectate grid builds 2 slots"), SpectateGrid.Num(), 2);
        TestTrue(TEXT("Both Spectate cars are AI"),
            SpectateGrid[0].Identity.Role == ECarRole::AI && SpectateGrid[1].Identity.Role == ECarRole::AI);
        TestTrue(TEXT("2-car showcase assigns distinct personalities"),
            SpectateGrid[0].Identity.Personality != SpectateGrid[1].Identity.Personality &&
            SpectateGrid[0].Identity.Personality == EAIPersonality::PrecisionPace &&
            SpectateGrid[1].Identity.Personality == EAIPersonality::ApexHunter);
        TestTrue(TEXT("2-car showcase assigns distinct paints"),
            SpectateGrid[0].Identity.PaintId != SpectateGrid[1].Identity.PaintId);

        // Verify 8-car staggered grid stays well inside Silverstone track bounds with zero overlap.
        SetAICount(Gt3Menu, 8);
        const TArray<FGridSlotSpec> FullGrid = BuildGrid(Gt3Menu);
        TestEqual(TEXT("8-car grid builds 8 slots"), FullGrid.Num(), 8);
        TArray<FVector> WorldPositions;
        for (const FGridSlotSpec& Slot : FullGrid)
        {
            const FTransform Tx = ComputeGridTransform(Road, Slot, 51.0);
            const FProjection Proj = Road.Project(FVector2D(Tx.GetLocation()));
            const double HalfW = TourCircuit::FLayout::Width(Proj.Edge) * 0.01;
            const double DistM = Proj.Distance * 0.01;
            TestTrue(TEXT("Grid slot well inside Silverstone track limits"), HalfW - DistM > 2.5);
            for (const FVector& Prev : WorldPositions)
                TestTrue(TEXT("Grid slots separated safely with zero overlap"), FVector::Dist2D(Prev, Tx.GetLocation()) > 600.0);
            WorldPositions.Add(Tx.GetLocation());
        }

        // Verify Player + AI Race grid puts Human on CarIndex 0 at rear slot behind AI cars.
        SetRaceMode(Gt3Menu, ERaceMode::Race);
        SetAICount(Gt3Menu, 2);
        const TArray<FGridSlotSpec> RaceGrid = BuildGrid(Gt3Menu);
        TestEqual(TEXT("Race + 2 AI = 3 slots"), RaceGrid.Num(), 3);
        TestTrue(TEXT("Car 0 is Human behind AI slots"),
            RaceGrid[0].Identity.Role == ECarRole::Human && RaceGrid[0].StationOffsetM < RaceGrid[1].StationOffsetM);
        TestTrue(TEXT("Cars 1 and 2 are distinct AI opponents"),
            RaceGrid[1].Identity.Role == ECarRole::AI && RaceGrid[2].Identity.Role == ECarRole::AI &&
            RaceGrid[1].Identity.Personality != RaceGrid[2].Identity.Personality);

        // Verify custom mixed-class CLI grid spec.
        SetRaceMode(Gt3Menu, ERaceMode::Spectate);
        const TArray<FGridSlotSpec> MixedGrid = BuildGrid(Gt3Menu, TEXT("GT3:arancio-borealis:ApexHunter,SU7:lightning-yellow:PrecisionPace"));
        TestEqual(TEXT("Mixed grid builds 2 slots"), MixedGrid.Num(), 2);
        TestEqual(TEXT("Slot 0 vehicle is GT3"), MixedGrid[0].Identity.VehicleId, FString(TEXT("huracan-gt3")));
        TestEqual(TEXT("Slot 0 paint is arancio-borealis"), MixedGrid[0].Identity.PaintId, FString(TEXT("arancio-borealis")));
        TestTrue(TEXT("Slot 0 personality is ApexHunter"), MixedGrid[0].Identity.Personality == EAIPersonality::ApexHunter);
        TestEqual(TEXT("Slot 1 vehicle is SU7"), MixedGrid[1].Identity.VehicleId, FString(TEXT("su7-ultra")));

        // Verify FLap::ResetGridSlot behind start/finish line (-8 m).
        FLap GridLap;
        GridLap.ResetGridSlot(-800.0, Road.Length);
        TestTrue(TEXT("Behind-line grid slot starts valid with negative progress"),
            GridLap.bValid && GridLap.Count == 0 && FMath::IsNearlyEqual(GridLap.Progress, -800.0, 1.0));
        // Launch across start/finish stripe: should NOT prematurely count Lap 1.
        GridLap.Advance(0.1, Road.Length - 400.0, Road.Length, true);
        GridLap.Advance(0.1, 100.0, Road.Length, true);
        TestTrue(TEXT("Crossing stripe at launch keeps Lap 0 valid"), GridLap.bValid && GridLap.Count == 0);
        // Complete a full lap around Silverstone.
        const int32 N = Samples.Num();
        for (int32 I = 2; I <= N + 1; ++I)
        {
            const auto On = Road.Project(FVector2D(Samples[I % N]));
            GridLap.Advance(0.1, On.Along, Road.Length, true);
        }
        TestTrue(TEXT("Full lap from staggered grid credits Lap 1 cleanly"), GridLap.bValid && GridLap.Count == 1);
    }

    // 3. Distinct AI Driver Personalities (ApexHunter vs PrecisionPace) on identical Huracan GT3.
    TourUltra::FVehicleState Gt3State;
    Gt3State.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
    FVehicleEnvelope Gt3Env;
    Gt3Env.UseGT3(1.0, Gt3State);
    {
        const FAIPersonalityProfile PApex = FAIPersonalityProfile::ForPersonality(EAIPersonality::ApexHunter);
        const FAIPersonalityProfile PPrec = FAIPersonalityProfile::ForPersonality(EAIPersonality::PrecisionPace);
        TestTrue(TEXT("Personality constants physically differentiate late-braker vs exit-focused with 0 default kerb riding"),
            PApex.BrakeUseScale > PPrec.BrakeUseScale &&
            PApex.ApexKerbDeltaM == 0.0 && PPrec.ApexKerbDeltaM == 0.0 &&
            PApex.ExitKerbDeltaM == 0.0 && PPrec.ExitKerbDeltaM == 0.0 &&
            PApex.ExitCurvatureWeightDelta < PPrec.ExitCurvatureWeightDelta &&
            PApex.ThrottleGripUseScale < PPrec.ThrottleGripUseScale &&
            PApex.TrailBrakeExponentDelta < PPrec.TrailBrakeExponentDelta &&
            PApex.TrailBrakeBlendDelta > PPrec.TrailBrakeBlendDelta &&
            PApex.SteerBandwidthScale > PPrec.SteerBandwidthScale &&
            PApex.LookaheadScale < PPrec.LookaheadScale &&
            PApex.InsideDiveBias > 0.5 && PPrec.InsideDiveBias < -0.3 &&
            PApex.SideBySideClearanceM < PPrec.SideBySideClearanceM);

        FRacingDriver DApex, DPrec;
        DApex.Plan(Road, Gt3Env, 0., EAIDifficulty::Medium, EAIPersonality::ApexHunter);
        DPrec.Plan(Road, Gt3Env, 0., EAIDifficulty::Medium, EAIPersonality::PrecisionPace);

        auto FindBrakingStartM = [](const FRacingDriver& D, double MinStationM, double MaxStationM) -> double
        {
            for (const auto& S : D.SharedPlan.Samples)
                if (S.CenterStationM >= MinStationM && S.CenterStationM <= MaxStationM && S.bBrakingZone)
                    return S.CenterStationM;
            return -1.0;
        };

        const double StoweBrakeApex = FindBrakingStartM(DApex, 4550., 4950.);
        const double StoweBrakePrec = FindBrakingStartM(DPrec, 4550., 4950.);
        const double BrookBrakeApex = FindBrakingStartM(DApex, 1450., 1980.);
        const double BrookBrakePrec = FindBrakingStartM(DPrec, 1450., 1980.);

        auto EstLapS = [](const FRacingDriver& D) -> double
        {
            double T = 0.;
            const int32 Count = D.Speed.Num();
            for (int32 I = 0; I < Count; ++I)
            {
                const double Ds = 0.01 * (D.Line.Stations[I + 1] - D.Line.Stations[I]);
                T += Ds / FMath::Max(1., 0.5 * (D.Speed[I] + D.Speed[(I + 1) % Count]));
            }
            return T;
        };
        const double LapApex = EstLapS(DApex);
        const double LapPrec = EstLapS(DPrec);
        UE_LOG(LogTemp, Display,
            TEXT("TOUR PERSONALITY GT3 Med: ApexHunter(lap=%.2fs brookBrk=%.1fm stoweBrk=%.1fm) vs PrecisionPace(lap=%.2fs brookBrk=%.1fm stoweBrk=%.1fm)"),
            LapApex, BrookBrakeApex, StoweBrakeApex, LapPrec, BrookBrakePrec, StoweBrakePrec);

        TestTrue(TEXT("ApexHunter brakes measurably later into Stowe than PrecisionPace"),
            StoweBrakeApex > StoweBrakePrec + 8.0);
        TestTrue(TEXT("ApexHunter brakes measurably later into Brooklands than PrecisionPace"),
            BrookBrakeApex > BrookBrakePrec + 4.0);
        TestTrue(TEXT("Both personalities stay competitive within 3.5% lap time so they battle"),
            FMath::Abs(LapApex - LapPrec) / FMath::Min(LapApex, LapPrec) < 0.035);

        // Trail-braking telemetry comparison on identical corner turn-in state.
        int32 TurnInIdx = 0;
        for (int32 I = 0; I < DApex.Speed.Num(); ++I)
        {
            const double Cs = DApex.SharedPlan.Samples[I].CenterStationM;
            if (Cs >= 230. && Cs <= 275. && DApex.SharedPlan.Samples[I].bBrakingZone && DApex.Curvature[I] > .006)
            {
                TurnInIdx = I;
                break;
            }
        }
        TestTrue(TEXT("Found Abbey turn-in knot for personality trail-brake check"), TurnInIdx > 0);
        const int32 N = DApex.Speed.Num();
        const FVector2D PosA = DApex.Line.Points[TurnInIdx];
        const FVector2D FwdA = (DApex.Line.Points[(TurnInIdx + 1) % N] - PosA).GetSafeNormal();
        const FVector2D PosP = DPrec.Line.Points[TurnInIdx];
        const FVector2D FwdP = (DPrec.Line.Points[(TurnInIdx + 1) % N] - PosP).GetSafeNormal();
        float SteerA = 0.f, ThrA = 0.f, BrkA = 0.f, SteerP = 0.f, ThrP = 0.f, BrkP = 0.f;
        double TgtA = 0., TgtP = 0.;
        for (int32 K = 0; K < 12; ++K)
        {
            DApex.Drive(1. / 60., TurnInIdx, PosA, FwdA, FwdA * (DApex.Speed[TurnInIdx] + 2.0), 0.22, 0.04, 145., 265., 14.,
                SteerA, ThrA, BrkA, TgtA);
            DPrec.Drive(1. / 60., TurnInIdx, PosP, FwdP, FwdP * (DPrec.Speed[TurnInIdx] + 2.0), 0.22, 0.04, 145., 265., 14.,
                SteerP, ThrP, BrkP, TgtP);
        }
        TestTrue(TEXT("ApexHunter sustains stronger trail-braking share into turn-in than PrecisionPace"),
            DApex.LastTelemetry.TrailBrakeShare > DPrec.LastTelemetry.TrailBrakeShare + 0.10 &&
            BrkA > BrkP + 0.03f);
    }

    // 4. Multi-Car Racecraft: passing lane bias, side-by-side leave room, anti-rear-end,
    //    off-line inside braking compensation, and wrap-safe standings.
    {
        const double TrackLenM = Road.Length * 0.01;
        const FAIPersonalityProfile PApex = FAIPersonalityProfile::ForPersonality(EAIPersonality::ApexHunter);
        const FAIPersonalityProfile PPrec = FAIPersonalityProfile::ForPersonality(EAIPersonality::PrecisionPace);

        // A. Personality passing lane selection approaching a right-hand bend (+curv -> right = inside).
        FCarTrackState Ego, Ahead;
        Ego.CarIndex = 0; Ego.StationM = 4700.0; Ego.LateralM = 0.0; Ego.SpeedMps = 62.0; Ego.HalfWidthM = 1.0; Ego.HalfLengthM = 2.3;
        Ahead.CarIndex = 1; Ahead.StationM = 4716.0; Ahead.LateralM = 0.0; Ahead.SpeedMps = 58.0; Ahead.HalfWidthM = 1.0; Ahead.HalfLengthM = 2.3;
        const TArray<FCarTrackState> PairCars = {Ego, Ahead};

        FRacecraftMemory MemA, MemP;
        const FRacecraftDecision DecApex = EvaluateRacecraft(Ego, PairCars, TrackLenM, 7.2, 0.0, +0.015, PApex, 1. / 60., MemA);
        const FRacecraftDecision DecPrec = EvaluateRacecraft(Ego, PairCars, TrackLenM, 7.2, 0.0, +0.015, PPrec, 1. / 60., MemP);
        TestTrue(TEXT("ApexHunter chooses inside (right, +) passing lane into right-hand bend"),
            DecApex.State == ERacecraftState::Overtaking && DecApex.DriverInput.LateralOffsetM > 2.0);
        TestTrue(TEXT("PrecisionPace chooses outside (left, -) passing lane into right-hand bend"),
            DecPrec.State == ERacecraftState::Overtaking && DecPrec.DriverInput.LateralOffsetM < -2.0);

        // B. Anti-rear-end longitudinal cap when close inline behind slower car.
        FCarTrackState CloseAhead = Ahead;
        CloseAhead.StationM = 4706.5; // Bumper gap = 6.5 - 4.6 = 1.9 m (< HardBumperBufferM 2.8 m)
        FRacecraftMemory MemCap;
        const FRacecraftDecision DecCap = EvaluateRacecraft(Ego, {Ego, CloseAhead}, TrackLenM, 7.2, 0.0, 0.0, PPrec, 1. / 60., MemCap);
        TestTrue(TEXT("Close inline trailing activates anti-rear-end cap strictly below lead speed"),
            DecCap.DriverInput.LongitudinalSpeedCapMps > 0.0 &&
            DecCap.DriverInput.LongitudinalSpeedCapMps < CloseAhead.SpeedMps);

        // A staggered start must not chase the racing line or lift for the other lane.
        FCarTrackState Launch = Ego;
        Launch.GridLateralOffsetM = Launch.LateralM = -1.6;
        Launch.TotalProgressM = 12.;
        Launch.RaceElapsedS = 1.8;
        Launch.SpeedMps = 10.;
        FCarTrackState LaunchLead = Launch;
        LaunchLead.CarIndex = 1;
        LaunchLead.StationM += 7.;
        LaunchLead.LateralM = 1.6;
        LaunchLead.AccelMps2 = 5.;
        FRacecraftMemory LaunchMemory;
        const auto Staggered = EvaluateRacecraft(Launch, {Launch, LaunchLead}, TrackLenM, 7.2, 1., 0., PPrec, 1. / 60., LaunchMemory);
        TestTrue(TEXT("Launch retains grid lane with no adjacent-lane speed cap"),
            FMath::IsNearlyEqual(Staggered.DriverInput.LateralOffsetM, -2.6) &&
            Staggered.DriverInput.LongitudinalSpeedCapMps == 0.);
        LaunchLead.LateralM = Launch.LateralM;
        LaunchLead.SpeedMps = 9.;
        const auto Inline = EvaluateRacecraft(Launch, {Launch, LaunchLead}, TrackLenM, 7.2, 1., 0., PPrec, 1. / 60., LaunchMemory);
        TestTrue(TEXT("Inline launch preserves positive leader acceleration under a speed cap"),
            Inline.DriverInput.bHasLongitudinalLead && Inline.DriverInput.LongitudinalSpeedCapMps > 0. &&
            Inline.DriverInput.LeadAccelMps2 == LaunchLead.AccelMps2);

        // C. Side-by-side "leave room" enforces lateral door-to-door spacing on both cars.
        FCarTrackState SideEgo = Ego; SideEgo.StationM = 4700.0; SideEgo.LateralM = -0.8;
        FCarTrackState SideOther = Ahead; SideOther.StationM = 4701.5; SideOther.LateralM = +0.8;
        FRacecraftMemory MemS0, MemS1;
        const FRacecraftDecision DecS0 = EvaluateRacecraft(SideEgo, {SideEgo, SideOther}, TrackLenM, 7.2, 0.0, 0.0, PApex, 1. / 60., MemS0);
        const FRacecraftDecision DecS1 = EvaluateRacecraft(SideOther, {SideEgo, SideOther}, TrackLenM, 7.2, 0.0, 0.0, PPrec, 1. / 60., MemS1);
        TestTrue(TEXT("Both side-by-side cars enter SideBySide state and separate cleanly"),
            DecS0.bSideBySide && DecS1.bSideBySide &&
            DecS0.DriverInput.LateralOffsetM < -1.5 && DecS1.DriverInput.LateralOffsetM > 1.5);

        // D. Off-line inside curvature & braking re-compensation in FRacingDriver.
        FRacingDriver DriverOpt, DriverInside;
        DriverOpt.Plan(Road, Gt3Env, 0., EAIDifficulty::High, EAIPersonality::ApexHunter);
        DriverInside.Plan(Road, Gt3Env, 0., EAIDifficulty::High, EAIPersonality::ApexHunter);
        // Sample approaching Stowe apex (right-hand bend, SignedCurvature > 0 -> +offset = inside passing line).
        int32 StoweAppIdx = 0;
        for (int32 I = 0; I < DriverOpt.Speed.Num(); ++I)
        {
            if (DriverOpt.SharedPlan.Samples[I].CenterStationM >= 4850. && DriverOpt.SignedCurvature[I] > 0.008)
            {
                StoweAppIdx = I;
                break;
            }
        }
        TestTrue(TEXT("Found Stowe right-hand approach knot"), StoweAppIdx > 0);
        const int32 N = DriverOpt.Speed.Num();
        const FVector2D Pos = DriverOpt.Line.Points[StoweAppIdx];
        const FVector2D Fwd = (DriverOpt.Line.Points[(StoweAppIdx + 1) % N] - Pos).GetSafeNormal();
        const double AppV = DriverOpt.Speed[StoweAppIdx];
        FRacecraftInput InsidePass;
        InsidePass.LateralOffsetM = 2.8; // Inside right passing line
        InsidePass.BlendRateMps = 10.0;
        InsidePass.State = uint8(ERacecraftState::Overtaking);
        InsidePass.bActive = true;
        DriverInside.SetRacecraftInput(InsidePass);
        float S1 = 0.f, T1 = 0.f, B1 = 0.f, S2 = 0.f, T2 = 0.f, B2 = 0.f;
        double Kph1 = 0., Kph2 = 0.;
        for (int32 K = 0; K < 30; ++K)
        {
            DriverOpt.Drive(1. / 60., StoweAppIdx, Pos, Fwd, Fwd * AppV, 0.05, 0.02, 145., 265., 14., S1, T1, B1, Kph1);
            DriverInside.Drive(1. / 60., StoweAppIdx, Pos, Fwd, Fwd * AppV, 0.05, 0.02, 145., 265., 14., S2, T2, B2, Kph2);
        }
        UE_LOG(LogTemp, Display, TEXT("TOUR OFFLINE COMP Stowe: optKph=%.1f (brk=%.2f) insideKph=%.1f (brk=%.2f) compActive=%d"),
            Kph1, B1, Kph2, B2, int32(DriverInside.LastTelemetry.bOffLineBrakeCompActive));
        TestTrue(TEXT("Inside passing line lowers target speed and increases braking compensation"),
            DriverInside.LastTelemetry.bOffLineBrakeCompActive && Kph2 < Kph1 - 2.0 && B2 > B1);

        // E. Wrap-safe standings & LapsBehind across start/finish line.
        FCarTrackState Leader, Chaser, Lapped;
        Leader.CarIndex = 1; Leader.LapCount = 2; Leader.StationM = 12.0; Leader.TotalProgressM = 2.0 * TrackLenM + 12.0; Leader.SpeedMps = 60.0;
        Chaser.CarIndex = 0; Chaser.LapCount = 1; Chaser.StationM = TrackLenM - 18.0; Chaser.TotalProgressM = 2.0 * TrackLenM - 18.0; Chaser.SpeedMps = 60.0;
        Lapped.CarIndex = 2; Lapped.LapCount = 0; Lapped.StationM = TrackLenM - 200.0; Lapped.TotalProgressM = TrackLenM - 200.0; Lapped.SpeedMps = 55.0;
        FDriverIdentity Id0, Id1, Id2; Id0.CarIndex = 0; Id1.CarIndex = 1; Id2.CarIndex = 2;
        TArray<FCarStanding> Board;
        ComputeStandings({Chaser, Leader, Lapped}, {Id0, Id1, Id2}, Board, TrackLenM);
        TestEqual(TEXT("Standings has 3 entries"), Board.Num(), 3);
        TestEqual(TEXT("Car 1 ranked P1 after crossing stripe"), Board[0].CarIndex, 1);
        TestEqual(TEXT("Leader is 0 laps behind"), Board[0].LapsBehind, 0);
        TestEqual(TEXT("Lead-lap chaser is 0 laps behind"), Board[1].LapsBehind, 0);
        TestTrue(TEXT("Gap to leader is exact 30 m across stripe"), FMath::IsNearlyEqual(Board[1].GapToLeaderM, 30.0, 0.5));
        TestTrue(TEXT("Gap to leader in seconds is ~0.50 s"), FMath::IsNearlyEqual(Board[1].GapToLeaderS, 0.50, 0.05));
        TestEqual(TEXT("Lapped car is ranked P3 and 1 lap behind"), Board[2].CarIndex, 2);
        TestEqual(TEXT("Lapped car reports LapsBehind == 1"), Board[2].LapsBehind, 1);

        // E2. Item 268: FIA Progress-Interpolated Leader Timing Ring Buffer (zero hairpin HUD spike & clean reset).
        {
            static_assert(std::is_trivially_copyable_v<FLeaderTimingBuffer>,
                "FLeaderTimingBuffer must remain a zero-heap POD ring buffer");
            FLeaderTimingBuffer Timing;
            Timing.Reset();
            TestEqual(TEXT("Leader timing buffer starts empty after Reset"), Timing.Num(), 0);

            // Simulate P1 and P8 running the exact same realistic straight -> slow hairpin -> straight speed profile,
            // with P8 trailing P1 by an EXACT constant 3.50 s temporal lag.
            // At t = 14.0 s, P1 has exited the hairpin and is accelerating at 60 m/s while P8 is crawling
            // in the hairpin apex at 14 m/s — old GapM / RefSpeedMps spiked, FIA timing MUST stay 3.50 +/- 0.01 s!
            auto SpeedProfileMps = [](double LocalT) -> double
            {
                if (LocalT < 0.0) return 0.0;
                if (LocalT < 4.0) return 15.0 * LocalT;                         // Standing-start launch 0 -> 60 m/s
                if (LocalT < 8.0) return 60.0;                                  // Straight 60 m/s
                if (LocalT < 11.0) return 60.0 - 15.0 * (LocalT - 8.0);         // Heavy braking 60 -> 15 m/s
                if (LocalT < 12.5) return 15.0;                                 // Slow hairpin apex 15 m/s (54 km/h)
                if (LocalT < 17.0) return 15.0 + 10.0 * (LocalT - 12.5);        // Corner exit 15 -> 60 m/s
                return 60.0;
            };

            constexpr double TrueLagS = 3.50;
            constexpr double StepDt = 1.0 / 60.0;
            double P1ProgM = -8.0;
            double P8ProgM = -8.0;
            double MaxGapErrS = 0.0;
            double HairpinMeasuredGapS = 0.0;
            double FirstCrossDeltaS = 0.0;
            bool bCheckedHairpin = false;
            bool bCheckedFallback = false;

            FDriverIdentity IdP1, IdP8;
            IdP1.CarIndex = 0; IdP1.GridSlot = 0;
            IdP8.CarIndex = 7; IdP8.GridSlot = 7;
            TArray<FCarStanding> FiaBoard;

            // Start P8 56 m behind P1 on the grid; verify safe fallback before P8 reaches P1's starting station (-8 m).
            double P8GridProgM = -64.0;
            for (int32 Tick = 0; Tick <= 1080; ++Tick)
            {
                const double T = Tick * StepDt;
                const double V1 = SpeedProfileMps(T);
                const double V8 = SpeedProfileMps(T - TrueLagS);
                if (Tick > 0)
                {
                    P1ProgM += 0.5 * (SpeedProfileMps(T - StepDt) + V1) * StepDt;
                    P8ProgM += 0.5 * (SpeedProfileMps(T - StepDt - TrueLagS) + V8) * StepDt;
                    P8GridProgM += 0.5 * (SpeedProfileMps(T - StepDt) + V1) * StepDt * 0.90;
                }

                FCarTrackState StateP1, StateP8;
                StateP1.CarIndex = 0; StateP1.TotalProgressM = P1ProgM; StateP1.SpeedMps = V1; StateP1.RaceElapsedS = T;
                StateP8.CarIndex = 7; StateP8.TotalProgressM = (T < TrueLagS) ? P8GridProgM : P8ProgM;
                StateP8.SpeedMps = (T < TrueLagS) ? (V1 * 0.90) : V8;
                StateP8.RaceElapsedS = T;
                ComputeStandings({ StateP8, StateP1 }, { IdP8, IdP1 }, FiaBoard, TrackLenM, &Timing);

                if (Tick == 60 && P8GridProgM < -8.0)
                {
                    bCheckedFallback = FMath::IsFinite(FiaBoard[1].GapToLeaderS) && FiaBoard[1].GapToLeaderS > 0.0;
                }
                if (T >= TrueLagS + 0.25)
                {
                    const double ErrS = FMath::Abs(FiaBoard[1].GapToLeaderS - TrueLagS);
                    MaxGapErrS = FMath::Max(MaxGapErrS, ErrS);
                }
                if (FMath::IsNearlyEqual(T, 15.25, StepDt * 0.6))
                {
                    // At t=15.25 s, P8 is at LocalT=11.75 s (15 m/s in slow hairpin) while P1 is at 42.5 m/s exiting!
                    HairpinMeasuredGapS = FiaBoard[1].GapToLeaderS;
                    bCheckedHairpin = true;
                }
                if (FMath::IsNearlyEqual(T, TrueLagS, StepDt * 0.6))
                {
                    FirstCrossDeltaS = FMath::Abs(FiaBoard[1].GapToLeaderS - TrueLagS);
                }
            }

            UE_LOG(LogTemp, Display,
                TEXT("TOUR RACE SESSION FIA TIMING: samples=%d hairpinGap=%.4fs (true=%.2fs) maxErr=%.4fs crossErr=%.4fs"),
                Timing.Num(), HairpinMeasuredGapS, TrueLagS, MaxGapErrS, FirstCrossDeltaS);

            TestTrue(TEXT("Item 268: Pre-start-station fallback produces clean finite positive gap"), bCheckedFallback);
            TestTrue(TEXT("Item 268: FIA progress-interpolated GapToLeaderS has ZERO hairpin spike (+/- 0.01 s across straight & 15 m/s apex)"),
                bCheckedHairpin &&
                Timing.Num() > 50 &&
                FMath::IsNearlyEqual(HairpinMeasuredGapS, TrueLagS, 0.01) &&
                MaxGapErrS <= 0.01);

            // Verify clean reset on race restart (both explicit Reset() and automatic rewind detection).
            FCarTrackState RestartP1, RestartP8;
            RestartP1.CarIndex = 0; RestartP1.TotalProgressM = -8.0; RestartP1.SpeedMps = 0.0; RestartP1.RaceElapsedS = 0.0;
            RestartP8.CarIndex = 7; RestartP8.TotalProgressM = -64.0; RestartP8.SpeedMps = 0.0; RestartP8.RaceElapsedS = 0.0;
            ComputeStandings({ RestartP8, RestartP1 }, { IdP8, IdP1 }, FiaBoard, TrackLenM, &Timing);
            TestEqual(TEXT("Item 268: Clock rewind on race restart auto-resets leader timing buffer cleanly"), Timing.Num(), 1);
            Timing.Reset();
            TestEqual(TEXT("Item 268: Explicit Reset() clears leader timing buffer completely"), Timing.Num(), 0);
        }

        // F. Aerodynamic slipstream wake (AeroDraft), slipstream overtake, 3rd-car lane guard & safe rejoin.
        {
            FCarTrackState Trail, Lead;
            Trail.CarIndex = 0; Trail.StationM = 4400.0; Trail.LateralM = 0.0; Trail.SpeedMps = 66.0; Trail.HalfWidthM = 1.0; Trail.HalfLengthM = 2.3;
            Lead.CarIndex = 1; Lead.StationM = 4414.6; Lead.LateralM = 0.0; Lead.SpeedMps = 64.6; Lead.HalfWidthM = 1.0; Lead.HalfLengthM = 2.3; // 10 m bumper gap
            FRacecraftMemory MemClose, MemFar, MemOffLat;
            const FRacecraftDecision DecClose = EvaluateRacecraft(Trail, {Trail, Lead}, TrackLenM, 7.2, 0.0, 0.0, PApex, 1. / 60., MemClose);
            Lead.StationM = 4434.6; // 30 m bumper gap
            const FRacecraftDecision DecFar = EvaluateRacecraft(Trail, {Trail, Lead}, TrackLenM, 7.2, 0.0, 0.0, PApex, 1. / 60., MemFar);
            Lead.StationM = 4414.6; Lead.LateralM = 4.5; // Well outside lateral wake
            const FRacecraftDecision DecOffLat = EvaluateRacecraft(Trail, {Trail, Lead}, TrackLenM, 7.2, 0.0, 0.0, PApex, 1. / 60., MemOffLat);
            TestTrue(TEXT("Inline 10 m slipstream produces strong normalized AeroDraft decaying with gap and lateral offset"),
                DecClose.AeroDraft > 0.50 && DecClose.AeroDraft <= 1.0 &&
                DecClose.DriverInput.AeroDraft == DecClose.AeroDraft &&
                DecFar.AeroDraft > 0.15 && DecFar.AeroDraft < DecClose.AeroDraft &&
                DecOffLat.AeroDraft < 0.20);
            TestTrue(TEXT("Slipstream tow with +1.4 m/s closing triggers straight-line overtake commit"),
                DecClose.State == ERacecraftState::Overtaking && FMath::Abs(DecClose.DriverInput.LateralOffsetM) > 2.0);

            // Safe rejoin: do not snap back across a passed car's nose when bumper gap < 4.0 m.
            FCarTrackState PassedBehind = Lead;
            PassedBehind.StationM = 4393.0; // 2.4 m behind Trail's rear bumper
            PassedBehind.LateralM = 0.0;
            Trail.LateralM = 2.6;
            FRacecraftMemory MemRejoin;
            MemRejoin.ChosenPassSign = +1;
            MemRejoin.TargetCarIndex = PassedBehind.CarIndex;
            MemRejoin.HoldTimerS = 1.0;
            MemRejoin.LastDesiredOffsetM = 2.6;
            const FRacecraftDecision DecRejoin = EvaluateRacecraft(Trail, {Trail, PassedBehind}, TrackLenM, 7.2, 0.0, 0.0, PApex, 1. / 60., MemRejoin);
            TestTrue(TEXT("Safe rejoin holds passing lane offset until passed car clears rear bumper"),
                DecRejoin.DriverInput.LateralOffsetM > 2.0 && DecRejoin.DriverInput.BlendRateMps <= 1.5);
        }
    }

    return true;
}

namespace
{
    struct FMultiCarHarness
    {
        UWorld* World = nullptr;
        APlayerController* PC = nullptr;
        ATourDriver* Primary = nullptr;
        ATourDisplay* Hud = nullptr;
        FSceneViewport* Viewport = nullptr;
        FGeometry Geometry;
    };

    bool FindMultiCarHarness(FMultiCarHarness& Out)
    {
        if (!GEngine) return false;
        for (const FWorldContext& Context : GEngine->GetWorldContexts())
        {
            if (Context.WorldType == EWorldType::Game && Context.World())
            {
                Out.World = Context.World();
                break;
            }
        }
        if (!Out.World) return false;
        Out.PC = Out.World->GetFirstPlayerController();
        if (!Out.PC) return false;
        Out.Primary = Cast<ATourDriver>(Out.PC->GetPawn());
        Out.Hud = Cast<ATourDisplay>(Out.PC->GetHUD());
        UGameViewportClient* Client = Out.World->GetGameViewport();
        Out.Viewport = Client ? Client->GetGameViewport() : nullptr;
        if (!Out.Primary || !Out.Hud || !Out.Viewport) return false;
        Out.Geometry = Out.Viewport->GetCachedGeometry();
        return true;
    }

    void PressViewportKey(const FMultiCarHarness& H, FKey Key)
    {
        const FKeyEvent Event(Key, FModifierKeysState(), 0, false, 0, 0);
        H.Viewport->OnKeyDown(H.Geometry, Event);
    }

    bool IsFiniteVector(const FVector& V)
    {
        return FMath::IsFinite(V.X) && FMath::IsFinite(V.Y) && FMath::IsFinite(V.Z);
    }

    int32 CountActiveBodies(UWorld* World)
    {
        int32 Count = 0;
        for (TActorIterator<ATourCarBody> It(World); It; ++It) ++Count;
        return Count;
    }

    // Live ClientContext verification for:
    //  1) 2-car AI-only Spectator mode startup & driving stability;
    //  2) Spectator focus-car switching (Tab, ], [, 1, 2) updating camera, HUD, and audio source cleanly;
    //  3) Player + AI (Race) and Player Solo clean mode initialization via Menu transitions.
    class FVerifyMultiCarLiveCommand : public IAutomationLatentCommand
    {
    public:
        explicit FVerifyMultiCarLiveCommand(FAutomationTestBase* InTest)
            : Test(InTest), StartedAt(FPlatformTime::Seconds()) {}

        virtual bool Update() override
        {
            if (FPlatformTime::Seconds() - StartedAt > 60.0)
                return Fail(TEXT("Timed out during live multi-car AI verification"));
            FMultiCarHarness H;
            if (!FindMultiCarHarness(H)) return false;

            if (WaitFrames > 0) { --WaitFrames; return false; }

            switch (Stage)
            {
            case 0:
            {
                // Let the 2-car Spectate grid launch for ~2.5 seconds so both cars accelerate cleanly.
                if (H.World->TimeSeconds < 2.5) return false;
                if (!H.Primary->IsSpectatorSession())
                    return Fail(TEXT("Expected Spectate session (launch with -TourSpectate -TourCar=GT3)"));
                if (H.Primary->GetRaceCarCount() != 2)
                    return Fail(TEXT("Expected exactly 2 AI cars in Spectate mode"));
                if (CountActiveBodies(H.World) != 2)
                    return Fail(TEXT("Expected 2 active ATourCarBody actors in Spectate mode"));
                ATourDriver* Car0 = H.Primary->GetRaceCar(0);
                ATourDriver* Car1 = H.Primary->GetRaceCar(1);
                if (!Car0 || !Car1) return Fail(TEXT("Missing race car references"));
                if (Car0->GetDriverIdentity().Personality == Car1->GetDriverIdentity().Personality)
                    return Fail(TEXT("Spectate cars do not have distinct personalities"));
                if (Car0->GetDriverIdentity().PaintId == Car1->GetDriverIdentity().PaintId)
                    return Fail(TEXT("Spectate cars do not have distinct paints"));
                if (Car0->Speed < 40. || Car1->Speed < 40.)
                    return Fail(TEXT("Spectate cars did not accelerate cleanly off the grid"));
                if (Car0->GetLostContactFrames() > 0 || Car1->GetLostContactFrames() > 0)
                    return Fail(TEXT("Spectate car lost tire contact during launch"));
                if (H.Primary->GetFocusCarIndex() != 0 || H.Primary->GetLastAudioFocusCarIndex() != 0)
                    return Fail(TEXT("Initial focus or audio target is not Car 0"));
                const FMinimalViewInfo Pov0 = H.PC->PlayerCameraManager->GetCameraCacheView();
                if (!IsFiniteVector(Pov0.Location) || FVector::Dist(Pov0.Location, Car0->GetActorLocation()) > 1600.0)
                    return Fail(TEXT("Initial camera is not tracking Car 0 cleanly"));

                // Cycle focus to Car 1 via Tab key!
                PressViewportKey(H, EKeys::Tab);
                Stage = 1;
                WaitFrames = 6;
                return false;
            }
            case 1:
            {
                ATourDriver* Car1 = H.Primary->GetRaceCar(1);
                if (H.Primary->GetFocusCarIndex() != 1 || H.Primary->GetFocusedCar() != Car1)
                    return Fail(TEXT("Tab did not switch focus to Car 1"));
                if (H.Primary->GetLastAudioFocusCarIndex() != 1 || !FMath::IsFinite(H.Primary->GetLastAudioRpm()) || H.Primary->GetLastAudioRpm() < 900.)
                    return Fail(TEXT("Audio telemetry source did not switch cleanly to Car 1"));
                const FMinimalViewInfo Pov1 = H.PC->PlayerCameraManager->GetCameraCacheView();
                if (!IsFiniteVector(Pov1.Location) || FVector::Dist(Pov1.Location, Car1->GetActorLocation()) > 1600.0)
                    return Fail(TEXT("Camera did not follow Car 1 cleanly after Tab switch"));

                // Switch back to Car 0 via '1' key, then to Car 1 via ']' and back via '['!
                PressViewportKey(H, EKeys::One);
                Stage = 2;
                WaitFrames = 4;
                return false;
            }
            case 2:
            {
                if (H.Primary->GetFocusCarIndex() != 0 || H.Primary->GetLastAudioFocusCarIndex() != 0)
                    return Fail(TEXT("Key 1 did not switch focus and audio back to Car 0"));
                PressViewportKey(H, EKeys::RightBracket);
                Stage = 3;
                WaitFrames = 4;
                return false;
            }
            case 3:
            {
                if (H.Primary->GetFocusCarIndex() != 1)
                    return Fail(TEXT("RightBracket did not cycle focus to Car 1"));
                PressViewportKey(H, EKeys::LeftBracket);
                Stage = 4;
                WaitFrames = 4;
                return false;
            }
            case 4:
            {
                if (H.Primary->GetFocusCarIndex() != 0)
                    return Fail(TEXT("LeftBracket did not cycle focus back to Car 0"));
                // Transition to Menu -> Player + 2 AI (Race mode) -> StartDriveFromMenu.
                H.Primary->EnterMenu();
                Stage = 5;
                WaitFrames = 5;
                return false;
            }
            case 5:
            {
                if (!H.Primary->IsInMenu())
                    return Fail(TEXT("EnterMenu did not close Spectate session cleanly"));
                if (H.Primary->GetRaceCarCount() != 0)
                    return Fail(TEXT("EnterMenu did not destroy Spectate participant cars"));
                H.Primary->MenuSetRaceMode(TourMenu::ERaceMode::Race);
                H.Primary->MenuSetAICount(2);
                H.Primary->StartDriveFromMenu();
                Stage = 6;
                WaitFrames = 45; // Let AI cars pull away while Human Player sits idle
                return false;
            }
            case 6:
            {
                if (H.Primary->IsInMenu() || H.Primary->GetActiveRaceMode() != TourMenu::ERaceMode::Race)
                    return Fail(TEXT("Player + AI Race mode did not start cleanly"));
                if (!H.Primary->IsManualDrive())
                    return Fail(TEXT("Car 0 in Race mode is not under Human manual control"));
                if (H.Primary->GetRaceCarCount() != 3 || CountActiveBodies(H.World) != 3)
                    return Fail(TEXT("Player + 2 AI Race mode did not spawn 3 cars"));
                ATourDriver* Ai0 = H.Primary->GetRaceCar(1);
                ATourDriver* Ai1 = H.Primary->GetRaceCar(2);
                if (!Ai0 || !Ai1 || Ai0->Speed < 15. || Ai1->Speed < 15.)
                    return Fail(TEXT("AI opponents in Race mode did not launch cleanly"));
                if (H.Primary->GetCarContactCount() > 0)
                    return Fail(TEXT("Stationary player was hit at launch in Race mode"));

                // Transition to Menu -> Solo mode -> StartDriveFromMenu.
                H.Primary->EnterMenu();
                Stage = 7;
                WaitFrames = 5;
                return false;
            }
            case 7:
            {
                H.Primary->MenuSetRaceMode(TourMenu::ERaceMode::Qualifying);
                H.Primary->MenuSetAICount(0);
                H.Primary->StartDriveFromMenu();
                Stage = 8;
                WaitFrames = 10;
                return false;
            }
            case 8:
            {
                if (H.Primary->IsInMenu() || H.Primary->GetActiveRaceMode() != TourMenu::ERaceMode::Qualifying)
                    return Fail(TEXT("Qualifying mode did not start cleanly after Race mode"));
                if (!H.Primary->IsManualDrive() || H.Primary->GetRaceCarCount() != 1 || CountActiveBodies(H.World) != 1)
                    return Fail(TEXT("Qualifying Solo mode did not restore exact 1-car state"));
                UE_LOG(LogTemp, Display, TEXT("TOUR VERIFY MultiCarAI.Live PASS"));
                FPlatformMisc::RequestExit(false);
                return true;
            }
            default:
                return true;
            }
        }

    private:
        bool Fail(const TCHAR* Msg)
        {
            UE_LOG(LogTemp, Error, TEXT("TOUR VERIFY MultiCarAI.Live FAIL: %s"), Msg);
            Test->AddError(Msg);
            FPlatformMisc::RequestExitWithStatus(false, 1);
            return true;
        }

        FAutomationTestBase* Test = nullptr;
        double StartedAt = 0.0;
        int32 Stage = 0;
        int32 WaitFrames = 0;
    };
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMultiCarAILiveTest, "UnrealTour.Drive.MultiCarAI.Live",
    EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourMultiCarAILiveTest::RunTest(const FString&)
{
    ADD_LATENT_AUTOMATION_COMMAND(FVerifyMultiCarLiveCommand(this));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSpaMultiCarAIUnitTest, "UnrealTour.Drive.SpaMultiCarAI",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourSpaMultiCarAIUnitTest::RunTest(const FString&)
{
    using namespace TourMenu;
    using namespace TourDrive;
    using namespace TourRace;

    // 1. Load 7.004 km 3D Spa-Francorchamps survey & verify per-circuit AI calibration metadata.
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> SpaSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps);
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilverstoneSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    TestEqual(TEXT("Spa survey has 3,502 uniform samples"), SpaSurvey->NumSamples(), 3502);
    TestTrue(TEXT("Spa survey carries 102.2 m vertical relief"), (SpaSurvey->MaxZCm - SpaSurvey->MinZCm) > 10000.0);
    TestTrue(TEXT("Silverstone & Spa surveys expose continuous 3D grade/camber/vertical curvature arrays (zero per-circuit brake fudge)"),
        SilverstoneSurvey->Grade.Num() == SilverstoneSurvey->NumSamples() &&
        SpaSurvey->Grade.Num() == SpaSurvey->NumSamples() &&
        SpaSurvey->CamberRad.Num() == SpaSurvey->NumSamples() &&
        SpaSurvey->VerticalCurvInvM.Num() == SpaSurvey->NumSamples());

    FRoute SpaRoad;
    SpaRoad.InitFromSurvey(SpaSurvey);
    const double TrackLenM = SpaRoad.Length * 0.01;
    TestTrue(TEXT("Spa route length is 7,004 m +/- 2 m"), FMath::IsNearlyEqual(TrackLenM, 7004.0, 2.0));
    TestTrue(TEXT("Spa route preserves 3D elevation flag"), SpaRoad.HasNonZeroElevation());

    // 2. Verify 8-car staggered standing-start grid fits strictly inside Spa F1 S/F straight with 3D elevation.
    {
        FMenuState SpaMenu;
        FConfigValues Cfg;
        Cfg.Vehicle = TEXT("GT3");
        Cfg.RaceMode = TEXT("spectate");
        Cfg.AICount = TEXT("8");
        ApplyConfig(SpaMenu, Cfg);

        const TArray<FGridSlotSpec> FullGrid = BuildGrid(SpaMenu);
        TestEqual(TEXT("8-car Spa grid builds 8 slots"), FullGrid.Num(), 8);
        TArray<FVector> Positions;
        for (const FGridSlotSpec& Slot : FullGrid)
        {
            const FTransform Tx = ComputeGridTransform(SpaRoad, Slot, 51.0);
            const FProjection Proj = SpaRoad.Project(FVector2D(Tx.GetLocation()));
            const double HalfW = SpaRoad.HalfWidthAtEdge(Proj.Edge) * 0.01;
            const double DistM = Proj.Distance * 0.01;
            TestTrue(TEXT("Spa grid slot stays strictly inside F1 straight bounds"), HalfW - DistM > 2.5);
            TestTrue(TEXT("Spa grid slot sits at authentic ~36 m F1 straight elevation"),
                Tx.GetLocation().Z > 3000.0 && Tx.GetLocation().Z < 4500.0);
            for (const FVector& Prev : Positions)
                TestTrue(TEXT("Spa grid slots separated with zero overlap"), FVector::Dist2D(Prev, Tx.GetLocation()) > 600.0);
            Positions.Add(Tx.GetLocation());
        }
    }

    // 3. Plan GT3 Low / Medium / High + SU7 Medium on 3D Spa with TUMFTM QP and verify
    //    bounds, curvature reduction, strict pace monotonicity, and iconic corner targets.
    TourUltra::FVehicleState Gt3State;
    Gt3State.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
    FVehicleEnvelope Gt3Env;
    Gt3Env.UseGT3(1.0, Gt3State);

    FVehicleEnvelope Su7Env;
    Su7Env.UseUltra(1.0, false, TEXT("race"));

    const int32 N = SpaSurvey->NumSamples();
    double CenterRmsCurv = 0.0;
    for (int32 I = 0; I < N; ++I)
    {
        const FVector2D A = SpaRoad.Points[I] - SpaRoad.Points[(I + N - 4) % N];
        const FVector2D B = SpaRoad.Points[(I + 4) % N] - SpaRoad.Points[I];
        const double Denom = A.Size() * B.Size() * (A + B).Size();
        const double K = Denom > 1.e-6 ? (200.0 * FMath::Abs(FVector2D::CrossProduct(A, B)) / Denom) : 0.0;
        CenterRmsCurv += K * K;
    }
    CenterRmsCurv = FMath::Sqrt(CenterRmsCurv / N);

    auto EstLapS = [](const FRacingDriver& D) -> double
    {
        double T = 0.0;
        const int32 Count = D.Speed.Num();
        for (int32 I = 0; I < Count; ++I)
        {
            const double DsM = 0.01 * (D.Line.Stations[I + 1] - D.Line.Stations[I]);
            T += DsM / FMath::Max(1.0, 0.5 * (D.Speed[I] + D.Speed[(I + 1) % Count]));
        }
        return T;
    };
    auto RmsCurv = [](const FRacingDriver& D) -> double
    {
        double SumSq = 0.0;
        for (double K : D.Curvature) SumSq += K * K;
        return FMath::Sqrt(SumSq / FMath::Max(1, D.Curvature.Num()));
    };
    auto MinPlanKph = [](const FRacingDriver& D, double S0, double S1) -> double
    {
        double MinV = 999.0;
        for (const auto& S : D.SharedPlan.Samples)
            if (S.CenterStationM >= S0 && S.CenterStationM <= S1)
                MinV = FMath::Min(MinV, S.TargetSpeedMps * 3.6);
        return MinV;
    };

    FRacingDriver Gt3Low, Gt3Med, Gt3High, Su7Med;
    Gt3Low.Plan(SpaRoad, Gt3Env, 0.0, EAIDifficulty::Low);
    Gt3Med.Plan(SpaRoad, Gt3Env, 0.0, EAIDifficulty::Medium);
    Gt3High.Plan(SpaRoad, Gt3Env, 0.0, EAIDifficulty::High);
    Su7Med.Plan(SpaRoad, Su7Env, 0.0, EAIDifficulty::Medium);

    for (const FRacingDriver* D : {&Gt3Low, &Gt3Med, &Gt3High, &Su7Med})
    {
        const double HalfVehM = D->Car.HalfWidth;
        for (int32 I = 0; I < N; ++I)
        {
            const double OffM = (D->Line.Points[I] - SpaRoad.Points[I]).Size() * 0.01;
            const double HalfWM = SpaRoad.HalfWidthAtEdge(I) * 0.01;
            const double MarginM = HalfWM - OffM - HalfVehM;
            if (MarginM < 0.20 || !FMath::IsFinite(D->Speed[I]) || D->Speed[I] < 5.0)
            {
                AddError(FString::Printf(TEXT("Spa AI line out of bounds at sample %d (off=%.2f margin=%.2f)"), I, OffM, MarginM));
                return false;
            }
        }
    }

    const double TLow = EstLapS(Gt3Low), TMed = EstLapS(Gt3Med), THigh = EstLapS(Gt3High), TSu7 = EstLapS(Su7Med);
    const double KHigh = RmsCurv(Gt3High), KMed = RmsCurv(Gt3Med), KLow = RmsCurv(Gt3Low);
    const double EauRougeHighKph = MinPlanKph(Gt3High, 782.0, 962.0);
    const double PouhonHighKph = MinPlanKph(Gt3High, 3605.0, 3895.0);
    const double BlanchimontHighKph = MinPlanKph(Gt3High, 5688.0, 6160.0);

    UE_LOG(LogTemp, Display,
        TEXT("TOUR SPA AI PLAN GT3 lap_est(L/M/H)=%.2f/%.2f/%.2fs SU7=%.2fs EauRouge=%.1f Pouhon=%.1f Blanchimont=%.1f kph rmsK=%.5f (ctr=%.5f)"),
        TLow, TMed, THigh, TSu7, EauRougeHighKph, PouhonHighKph, BlanchimontHighKph, KHigh, CenterRmsCurv);

    TestTrue(TEXT("Spa TUMFTM QP reduces RMS curvature monotonically vs centerline"),
        KHigh < KMed && KMed < KLow && KLow < CenterRmsCurv * 0.98);
    TestTrue(TEXT("Spa GT3 planned pace is strictly monotonic High < Medium < Low"),
        THigh < TMed - 3.0 && TMed < TLow - 6.0);
    TestTrue(TEXT("Spa GT3 High hits authentic Eau Rouge (>=225), Pouhon (>=185), Blanchimont (>=245) kph targets"),
        EauRougeHighKph >= 225.0 && PouhonHighKph >= 185.0 && BlanchimontHighKph >= 245.0);

    // 4. Personality braking differentiation on Spa (Les Combes & Bus Stop) + iso-pace balance.
    FRacingDriver SpaApex, SpaPrec;
    SpaApex.Plan(SpaRoad, Gt3Env, 0.0, EAIDifficulty::Medium, EAIPersonality::ApexHunter);
    SpaPrec.Plan(SpaRoad, Gt3Env, 0.0, EAIDifficulty::Medium, EAIPersonality::PrecisionPace);
    auto FindBrkStart = [](const FRacingDriver& D, double S0, double S1) -> double
    {
        for (const auto& S : D.SharedPlan.Samples)
            if (S.CenterStationM >= S0 && S.CenterStationM <= S1 && S.bBrakingZone)
                return S.CenterStationM;
        return -1.0;
    };
    const double CombesApex = FindBrkStart(SpaApex, 1960.0, 2240.0);
    const double CombesPrec = FindBrkStart(SpaPrec, 1960.0, 2240.0);
    const double BusStopApex = FindBrkStart(SpaApex, 6420.0, 6680.0);
    const double BusStopPrec = FindBrkStart(SpaPrec, 6420.0, 6680.0);
    const double LapSpaApex = EstLapS(SpaApex), LapSpaPrec = EstLapS(SpaPrec);
    TestTrue(TEXT("Spa ApexHunter brakes later into Les Combes and Bus Stop than PrecisionPace"),
        CombesApex > CombesPrec + 6.0 && BusStopApex > BusStopPrec + 6.0);
    TestTrue(TEXT("Spa ApexHunter and PrecisionPace stay iso-pace within 3.5%"),
        FMath::Abs(LapSpaApex - LapSpaPrec) / FMath::Min(LapSpaApex, LapSpaPrec) < 0.035);

    // 5. Kemmel Straight slipstream overtake & high-speed converging-line braking safety on 7,004 m loop.
    {
        const FAIPersonalityProfile PApex = FAIPersonalityProfile::ForPersonality(EAIPersonality::ApexHunter);
        const FAIPersonalityProfile PBal = FAIPersonalityProfile::ForPersonality(EAIPersonality::Balanced);

        // Kemmel Straight slipstream tow commit (282 km/h closing on 276 km/h at s=1700 m).
        FCarTrackState Trail, Lead;
        Trail.CarIndex = 1; Trail.StationM = 1700.0; Trail.LateralM = -3.0; Trail.SpeedMps = 78.3; Trail.HalfWidthM = 1.0; Trail.HalfLengthM = 2.3;
        Lead.CarIndex = 0; Lead.StationM = 1716.0; Lead.LateralM = -3.0; Lead.SpeedMps = 76.6; Lead.HalfWidthM = 1.0; Lead.HalfLengthM = 2.3;
        FRacecraftMemory MemKemmel;
        const FRacecraftDecision DecKemmel = EvaluateRacecraft(Trail, {Lead, Trail}, TrackLenM, 6.2, -3.0, 0.0, PApex, 1. / 60., MemKemmel);
        TestTrue(TEXT("Kemmel Straight slipstream triggers AeroDraft tow and overtaking lane change"),
            DecKemmel.AeroDraft > 0.45 && DecKemmel.State == ERacecraftState::Overtaking &&
            DecKemmel.DriverInput.LateralOffsetM > 2.0);

        // High-speed converging braking guard into Les Combes: car ahead braking at -16 m/s^2 on
        // opposite side of Kemmel Straight (+3.0 m vs -3.0 m) triggers early inline speed cap.
        FCarTrackState ConvergeTrail = Trail;
        ConvergeTrail.StationM = 2020.0; ConvergeTrail.LateralM = -3.2; ConvergeTrail.SpeedMps = 77.0;
        FCarTrackState ConvergeLead = Lead;
        ConvergeLead.StationM = 2048.0; ConvergeLead.LateralM = +3.0; ConvergeLead.SpeedMps = 71.0; ConvergeLead.AccelMps2 = -16.0;
        FRacecraftMemory MemConv;
        const FRacecraftDecision DecConv = EvaluateRacecraft(ConvergeTrail, {ConvergeLead, ConvergeTrail}, TrackLenM, 6.2, -3.2, 0.001, PBal, 1. / 60., MemConv);
        TestTrue(TEXT("High-speed converging braking guard engages early speed cap before opposite-side lanes cross"),
            DecConv.DriverInput.LongitudinalSpeedCapMps > 0.0 && DecConv.DriverInput.LongitudinalSpeedCapMps < ConvergeTrail.SpeedMps);
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourStandingStartAITest, "UnrealTour.Drive.StandingStartAI",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourStandingStartAITest::RunTest(const FString&)
{
    using namespace TourDrive;
    using namespace TourMenu;
    using namespace TourRace;
    using namespace TourStart;

    // 1. Pre-launch revving profile across full 10.0 s five-red-lights countdown,
    //    all 3 personalities, and all 8 grid slots (deterministic, staggered, bounded).
    {
        constexpr double Dt = 1.0 / 60.0;
        FTourStartSequenceState Seq;
        Seq.Reset(true);

        double PeakStaging[8] = {};
        double LightSum[3][4] = {};
        int32 LightCount[3][4] = {};
        double AllRedSum[3] = {};
        int32 AllRedCount[3] = {};
        bool bAnyStaggerDiff = false;
        bool bAllFiniteBounded = true;

        for (int32 Frame = 0; Frame < 720; ++Frame) // 12.0 s total
        {
            const bool bHold = Seq.IsHoldActive();
            float StagingAtT[8] = {};
            for (int32 CarIdx = 0; CarIdx < 8; ++CarIdx)
            {
                const EAIPersonality Pers = (CarIdx % 3 == 0) ? EAIPersonality::PrecisionPace
                    : ((CarIdx % 3 == 1) ? EAIPersonality::ApexHunter : EAIPersonality::Balanced);
                const float Pedal = ComputeGridLaunchRevPedal(Seq.Phase, Seq.ElapsedS, Seq.LitRedLights, CarIdx, Pers);
                if (!FMath::IsFinite(Pedal) || Pedal < 0.f || Pedal > 1.f)
                    bAllFiniteBounded = false;
                if (!bHold && Pedal != 0.f)
                    bAllFiniteBounded = false;
                if (Seq.Phase == ETourStartPhase::Staging)
                {
                    if (Seq.ElapsedS < 0.44 && Pedal != 0.f)
                        bAllFiniteBounded = false;
                    PeakStaging[CarIdx] = FMath::Max(PeakStaging[CarIdx], double(Pedal));
                    StagingAtT[CarIdx] = Pedal;
                }
            }
            if (Seq.Phase == ETourStartPhase::Staging && Seq.ElapsedS > 1.0 && Seq.ElapsedS < 2.5)
            {
                if (FMath::Abs(StagingAtT[0] - StagingAtT[1]) > 0.15f)
                    bAnyStaggerDiff = true;
            }
            if (Seq.Phase == ETourStartPhase::RedLights && Seq.LitRedLights >= 1 && Seq.LitRedLights <= 4)
            {
                for (int32 P = 0; P < 3; ++P)
                {
                    const EAIPersonality Pers = EAIPersonality(P);
                    const float Pedal = ComputeGridLaunchRevPedal(Seq.Phase, Seq.ElapsedS, Seq.LitRedLights, 0, Pers);
                    LightSum[P][Seq.LitRedLights - 1] += Pedal;
                    ++LightCount[P][Seq.LitRedLights - 1];
                }
            }
            else if (Seq.Phase == ETourStartPhase::AllRedHold)
            {
                for (int32 P = 0; P < 3; ++P)
                {
                    const EAIPersonality Pers = EAIPersonality(P);
                    const float Pedal = ComputeGridLaunchRevPedal(Seq.Phase, Seq.ElapsedS, Seq.LitRedLights, 0, Pers);
                    AllRedSum[P] += Pedal;
                    ++AllRedCount[P];
                }
            }
            Seq.Advance(Dt, false);
        }

        TestTrue(TEXT("All grid-rev pedals finite, in [0,1], idle during <0.45s settle, and 0 after lights-out"), bAllFiniteBounded);
        TestTrue(TEXT("Staging warm-up blips are staggered across grid slots rather than robotic unison"), bAnyStaggerDiff);
        for (int32 CarIdx = 0; CarIdx < 8; ++CarIdx)
        {
            TestTrue(FString::Printf(TEXT("Grid car %d executes warm-up rev blip during Staging"), CarIdx),
                PeakStaging[CarIdx] > 0.25 && PeakStaging[CarIdx] < 0.65);
        }

        for (int32 P = 0; P < 3; ++P)
        {
            double PrevMean = -1.0;
            for (int32 L = 0; L < 4; ++L)
            {
                const double Mean = LightCount[P][L] > 0 ? LightSum[P][L] / LightCount[P][L] : 0.0;
                TestTrue(TEXT("RedLights rev pedal builds monotonically from Light 1 to Light 4"), Mean > PrevMean + 0.02);
                PrevMean = Mean;
            }
        }
        const double MeanAllRedBal = AllRedSum[int32(EAIPersonality::Balanced)] / FMath::Max(1, AllRedCount[int32(EAIPersonality::Balanced)]);
        const double MeanAllRedApx = AllRedSum[int32(EAIPersonality::ApexHunter)] / FMath::Max(1, AllRedCount[int32(EAIPersonality::ApexHunter)]);
        const double MeanAllRedPrc = AllRedSum[int32(EAIPersonality::PrecisionPace)] / FMath::Max(1, AllRedCount[int32(EAIPersonality::PrecisionPace)]);
        TestTrue(TEXT("AllRedHold orders launch rev pedal PrecisionPace < Balanced < ApexHunter in realistic band"),
            MeanAllRedPrc >= 0.45 && MeanAllRedPrc < MeanAllRedBal - 0.06 &&
            MeanAllRedBal < MeanAllRedApx - 0.06 && MeanAllRedApx <= 0.78);

        // Edge-case resilience: NaN/negative elapsed, negative car index, out-of-range lights, post-go phases.
        const float SafeNan = ComputeGridLaunchRevPedal(ETourStartPhase::AllRedHold, std::numeric_limits<double>::quiet_NaN(), 99, -5, EAIPersonality::Balanced);
        TestTrue(TEXT("Non-finite/negative inputs stay finite and clamped"), FMath::IsFinite(SafeNan) && SafeNan >= 0.f && SafeNan <= 1.f);
        TestEqual(TEXT("GoBanner returns 0 rev pedal"), ComputeGridLaunchRevPedal(ETourStartPhase::GoBanner, 10.2, 0, 0, EAIPersonality::ApexHunter), 0.f);
        TestEqual(TEXT("Active returns 0 rev pedal"), ComputeGridLaunchRevPedal(ETourStartPhase::Active, 15.0, 0, 0, EAIPersonality::ApexHunter), 0.f);
    }

    // 2. Launch corridor & racecraft hold-suppression aligned cleanly to RaceElapsedS = 0 at lights-out.
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilverstoneSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        FRoute SilverRoad;
        SilverRoad.InitFromSurvey(SilverstoneSurvey);
        const double TrackLenM = SilverRoad.Length * 0.01;
        const FAIPersonalityProfile PPrec = FAIPersonalityProfile::ForPersonality(EAIPersonality::PrecisionPace);

        FCarTrackState GridP1, GridP2;
        GridP1.CarIndex = 0; GridP1.StationM = 0.0; GridP1.LateralM = -GridLateralStaggerM; GridP1.GridLateralOffsetM = -GridLateralStaggerM;
        GridP1.HalfWidthM = 1.0; GridP1.HalfLengthM = 2.3;
        GridP2.CarIndex = 1; GridP2.StationM = TrackLenM - GridLongitudinalSpacingM; GridP2.LateralM = +GridLateralStaggerM; GridP2.GridLateralOffsetM = +GridLateralStaggerM;
        GridP2.HalfWidthM = 1.0; GridP2.HalfLengthM = 2.3;

        // During bStartHold == true, EvaluateRacecraft returns pure FreeAir and clears stale memory.
        GridP1.bStartHold = true; GridP2.bStartHold = true;
        GridP1.RaceElapsedS = 0.0; GridP2.RaceElapsedS = 0.0;
        FRacecraftMemory Mem;
        Mem.ChosenPassSign = 1; Mem.HoldTimerS = 1.2; Mem.LastDesiredOffsetM = 2.5;
        const FRacecraftDecision HoldDec = EvaluateRacecraft(GridP2, {GridP1, GridP2}, TrackLenM, 7.2, -3.0, 0.0, PPrec, 1. / 60., Mem);
        TestTrue(TEXT("StartHold forces pure FreeAir with zero offset, zero cap, and cleared memory"),
            HoldDec.State == ERacecraftState::FreeAir && !HoldDec.DriverInput.bActive &&
            HoldDec.DriverInput.LateralOffsetM == 0.0 && HoldDec.DriverInput.LongitudinalSpeedCapMps == 0.0 &&
            Mem.ChosenPassSign == 0 && Mem.HoldTimerS == 0.0);

        // Exact lights-out tick (RaceElapsedS == 0.0, bStartHold == false): launch corridor engages immediately
        // in track-centerline mode (Item 250 Pillar 1) to eliminate cold-start slew drag and LookIdx drift!
        GridP1.bStartHold = false; GridP2.bStartHold = false;
        const FRacecraftDecision LightsOutDec = EvaluateRacecraft(GridP2, {GridP1, GridP2}, TrackLenM, 7.2, -3.0, 0.0, PPrec, 1. / 60., Mem);
        TestTrue(TEXT("Launch corridor engages at exact RaceElapsedS == 0.0 holding staggered grid lane in centerline mode"),
            LightsOutDec.DriverInput.bActive &&
            LightsOutDec.DriverInput.bUseTrackCenterlineLat &&
            FMath::IsNearlyEqual(LightsOutDec.DriverInput.TargetTrackLateralM, GridLateralStaggerM, 0.05) &&
            FMath::IsNearlyEqual(LightsOutDec.DriverInput.LateralOffsetM, GridLateralStaggerM - (-3.0), 0.05) &&
            LightsOutDec.DriverInput.LongitudinalSpeedCapMps == 0.0);

        // Contrast: passing raw world time (10.0 s) past LaunchBlendEndM expires LaunchMaxTimeS (4.6 s),
        // whereas RaceElapsedS = 3.5 s preserves launch corridor alignment.
        FCarTrackState PostLine = GridP2;
        PostLine.StationM = 135.0;
        PostLine.TotalProgressM = 143.0;
        PostLine.SpeedMps = 45.0;
        PostLine.RaceElapsedS = 3.5;
        const FRacecraftDecision ActiveCorr = EvaluateRacecraft(PostLine, {PostLine}, TrackLenM, 7.2, -3.0, 0.0, PPrec, 1. / 60., Mem);
        PostLine.RaceElapsedS = 10.5;
        const FRacecraftDecision ExpiredCorr = EvaluateRacecraft(PostLine, {PostLine}, TrackLenM, 7.2, -3.0, 0.0, PPrec, 1. / 60., Mem);
        TestTrue(TEXT("Launch corridor stays active for RaceElapsedS=3.5s and expires cleanly past 4.6s/130m"),
            ActiveCorr.DriverInput.bActive && !ExpiredCorr.DriverInput.bActive);
    }

    // 3. Synchronized 8-car GT3 standing-start simulation (10.0 s hold + 20.0 s launch & T1)
    //    on BOTH Silverstone GP (Abbey) and 3D Spa-Francorchamps (La Source):
    //    verify 0 carContacts, 0 track-limit/contactLoss faults, and zero 10 s lap-time inflation.
    TourUltra::FVehicleState Gt3State;
    Gt3State.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
    FVehicleEnvelope Gt3Env;
    Gt3Env.UseGT3(1.0, Gt3State);

    auto RunSynchronizedStandingStart = [&](TourTrackRegistry::ETourCircuitId CircuitId, const TCHAR* CircuitName) -> bool
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(CircuitId);
        FRoute Road;
        Road.InitFromSurvey(Survey);
        const double TrackLenM = Road.Length * 0.01;

        FMenuState Menu;
        FConfigValues Cfg;
        Cfg.Vehicle = TEXT("GT3");
        Cfg.RaceMode = TEXT("spectate");
        Cfg.AICount = TEXT("8");
        ApplyConfig(Menu, Cfg);
        const TArray<FGridSlotSpec> Grid = BuildGrid(Menu, TEXT(""), &Survey.Get());
        TestEqual(FString::Printf(TEXT("%s 8-car grid built"), CircuitName), Grid.Num(), 8);

        struct FSimCar
        {
            FGridSlotSpec Slot;
            FRacingDriver Driver;
            FRacecraftMemory Memory;
            FLap Lap;
            FVector2D PosCm = FVector2D::ZeroVector;
            FVector2D Fwd = FVector2D(1.0, 0.0);
            double SpeedMps = 0.0;
            double AccelMps2 = 0.0;
            double YawRateRadS = 0.0;
            double LastProgressCm = 0.0;
            double StalledS = 0.0;
            double PeakKph = 0.0;
            double MaxErrM = 0.0;
            double MaxLaunchGridDriftM = 0.0;
            double Tick0SteerAbs = 0.0;
            bool bCapturedTick0Steer = false;
            bool bRunning = false;
            bool bRecovering = false;
            ERacecraftState RcState = ERacecraftState::FreeAir;
        };

        TArray<FSimCar> Cars;
        Cars.SetNum(Grid.Num());
        for (int32 I = 0; I < Grid.Num(); ++I)
        {
            FSimCar& C = Cars[I];
            C.Slot = Grid[I];
            C.Driver.Plan(Road, Gt3Env, 0.0, EAIDifficulty::Medium, C.Slot.Identity.Personality);
            // Verify ResetForStandingStart restores pristine launch state even after dirty pre-state.
            C.Driver.SetLateralOffset(2.5, 5.0);
            C.Driver.ResetForStandingStart();
            const FTransform Tx = ComputeGridTransform(Road, C.Slot, 51.0);
            C.PosCm = FVector2D(Tx.GetLocation());
            const FVector Fwd3 = Tx.GetUnitAxis(EAxis::X);
            C.Fwd = FVector2D(Fwd3.X, Fwd3.Y).GetSafeNormal();
            C.Lap.ResetGridSlot(C.Slot.StationOffsetM * 100.0, Road.Length);
            C.LastProgressCm = C.Lap.Progress;
        }

        constexpr double Dt = 1.0 / 60.0;
        constexpr double HalfLenM = 2.25;
        constexpr double HalfWidthM = 0.98;
        constexpr double WheelbaseM = 2.65;
        constexpr double RearM = 1.45;
        const double MaxLockDeg = 26.0;
        const double PeakAlphaDeg = FMath::RadiansToDegrees(Gt3State.Params.PeakSlipAngle);
        const double EstMaxLatMps2 = 2.05 * 9.81;

        FTourStartSequenceState StartSeq;
        StartSeq.Reset(true);

        int32 CarContacts = 0;
        int32 ContactLoss = 0;
        int32 HoldFaults = 0;
        double HoldRevSum = 0.0;
        int32 HoldFrames = 0;
        bool bVerifiedLightsOutFrame = false;

        TArray<FCarTrackState> States;
        States.SetNum(Cars.Num());
        TArray<int32> Edges;
        Edges.SetNumZeroed(Cars.Num());

        for (int32 Frame = 0; Frame < 1800; ++Frame) // 10.0 s hold + 20.0 s synchronized launch & T1
        {
            const FStartSequenceEvent Ev = StartSeq.Advance(Dt, false);
            const bool bStartHold = StartSeq.IsHoldActive();
            const double RaceElapsedS = StartSeq.RaceElapsedS;
            if (bStartHold) ++HoldFrames;
            if (Ev.Kind == EStartEventKind::LightsOutGo) bVerifiedLightsOutFrame = true;

            for (int32 I = 0; I < Cars.Num(); ++I)
            {
                const FSimCar& C = Cars[I];
                const FProjection Proj = Road.Project(C.PosCm);
                Edges[I] = Proj.Edge;
                FCarTrackState& St = States[I];
                St = {};
                St.CarIndex = I;
                St.StationM = Proj.Along * 0.01;
                St.LateralM = FVector2D::CrossProduct(Proj.Tangent, C.PosCm - Proj.Point) * 0.01;
                St.SpeedMps = C.SpeedMps;
                St.AccelMps2 = C.AccelMps2;
                St.GridLateralOffsetM = C.Slot.LateralOffsetM;
                St.RaceElapsedS = RaceElapsedS;
                St.HalfLengthM = HalfLenM;
                St.HalfWidthM = HalfWidthM;
                St.LapCount = C.Lap.Count;
                St.LapProgressM = C.Lap.Progress * 0.01;
                St.TotalProgressM = C.Lap.Count * TrackLenM + St.LapProgressM;
                St.bLapValid = C.Lap.bValid;
                St.bRecovering = C.bRecovering;
                St.bStartHold = bStartHold;
                St.RacecraftState = bStartHold ? ERacecraftState::FreeAir : C.RcState;
            }

            for (int32 I = 0; I < Cars.Num(); ++I)
            {
                FSimCar& C = Cars[I];
                const int32 Edge = Edges[I];
                const double PlanLatM = C.Driver.SamplePlannedLateralOffsetM(Edge);
                const double HalfWM = C.Driver.SampleHalfWidthM(Edge);
                double UpcomingK = 0.0;
                for (double DistM : {0., 25., 55., 85.})
                {
                    const double K = C.Driver.SampleSignedCurvatureAhead(Edge, DistM);
                    if (FMath::Abs(K) > FMath::Abs(UpcomingK)) UpcomingK = K;
                }
                const FRacecraftDecision Dec = EvaluateRacecraft(
                    States[I], States, TrackLenM, HalfWM, PlanLatM, UpcomingK,
                    C.Driver.PersonalityProfile, Dt, C.Memory);
                C.RcState = Dec.State;

                if (bStartHold)
                {
                    C.Driver.ResetForStandingStart();
                    const float RevPedal = ComputeGridLaunchRevPedal(
                        StartSeq.Phase, StartSeq.ElapsedS, StartSeq.LitRedLights,
                        C.Slot.Identity.CarIndex, C.Slot.Identity.Personality);
                    HoldRevSum += RevPedal;
                    // Stationary grid hold: no movement, no lap advance, no recovery/stall faults.
                    if (Dec.State != ERacecraftState::FreeAir || C.Lap.Elapsed != 0.0 || !C.Lap.bValid || C.bRecovering || C.StalledS > 0.0)
                        ++HoldFaults;
                    continue;
                }

                C.Driver.SetRacecraftInput(Dec.DriverInput);
                const float LimitDeg = float(TourSteering::PhysicalSteerLimitDeg(
                    C.SpeedMps, WheelbaseM, MaxLockDeg, PeakAlphaDeg, EstMaxLatMps2));
                float SteerNorm = 0.f, Throttle = 0.f, Brake = 0.f;
                double TargetKph = 0.0;
                C.Driver.Drive(Dt, Edge, C.PosCm, C.Fwd, C.Fwd * C.SpeedMps, C.YawRateRadS,
                    0.02, RearM * 100.0, WheelbaseM * 100.0, LimitDeg, SteerNorm, Throttle, Brake, TargetKph);
                if (!C.bCapturedTick0Steer)
                {
                    C.Tick0SteerAbs = FMath::Abs(double(SteerNorm));
                    C.bCapturedTick0Steer = true;
                }

                const double DriveN = Throttle * Gt3Env.Drive(C.SpeedMps);
                const double BrakeN = Brake * Gt3Env.BrakeCapacityN(C.SpeedMps);
                const double ResistN = Gt3Env.Resistance(C.SpeedMps);
                const double NetAccel = (DriveN - BrakeN - ResistN) / Gt3Env.Mass;
                C.AccelMps2 = NetAccel;
                C.SpeedMps = FMath::Max(0.0, C.SpeedMps + NetAccel * Dt);

                const double SteerRad = FMath::DegreesToRadians(double(SteerNorm) * double(LimitDeg));
                // Match GT3 slick physical lateral grip envelope (EstMaxLatMps2 = 2.05 g) and
                // understeer-gradient bicycle yaw dynamics: yawRate = V * tan(delta) / (L + K_us * V^2).
                constexpr double Gt3UndersteerGradRadPerMps2 = 0.0018;
                const double EffWheelbaseM = WheelbaseM + Gt3UndersteerGradRadPerMps2 * C.SpeedMps * C.SpeedMps;
                double RawYaw = (C.SpeedMps > 0.2) ? (C.SpeedMps * FMath::Tan(SteerRad) / EffWheelbaseM) : 0.0;
                if (C.SpeedMps > 1.0)
                {
                    const double MaxYaw = EstMaxLatMps2 / C.SpeedMps;
                    RawYaw = FMath::Clamp(RawYaw, -MaxYaw, MaxYaw);
                }
                C.YawRateRadS = FMath::FInterpTo(C.YawRateRadS, RawYaw, Dt, 24.0);
                const double Dyaw = C.YawRateRadS * Dt;
                const double CosY = FMath::Cos(Dyaw), SinY = FMath::Sin(Dyaw);
                C.Fwd = FVector2D(C.Fwd.X * CosY - C.Fwd.Y * SinY, C.Fwd.X * SinY + C.Fwd.Y * CosY).GetSafeNormal();
                C.PosCm += C.Fwd * (C.SpeedMps * 100.0 * Dt);

                const FProjection PostProj = Road.Project(C.PosCm, Edge);
                const double HalfWCm = Road.HalfWidthAtEdge(PostProj.Edge);
                const double SignedAcrossCm = FVector2D::CrossProduct(PostProj.Tangent, C.PosCm - PostProj.Point);
                if (RaceElapsedS <= 2.5)
                {
                    const double GridDriftM = FMath::Abs(SignedAcrossCm * 0.01 - C.Slot.LateralOffsetM);
                    C.MaxLaunchGridDriftM = FMath::Max(C.MaxLaunchGridDriftM, GridDriftM);
                }
                const double KerbWidthCm = Road.Survey.IsValid() ? Road.Survey->KerbStyle.WidthCm : FTrackLimits::KerbWidthCm;
                const double KerbProbeCm = SignedAcrossCm >= 0. ? (HalfWCm + 0.5 * KerbWidthCm) : -(HalfWCm + 0.5 * KerbWidthCm);
                const double ActiveKerbCm = (Road.KerbAt(PostProj.Along, KerbProbeCm, HalfWCm) > 0.05) ? KerbWidthCm : 0.0;
                const double OuterTireSpanCm = Gt3State.Profile.HalfTrackM * 100.0 + FTrackLimits::TireTreadHalfCm;
                const double EdgeExcCm = FTrackLimits::ComputeEdgeExcursionCm(
                    PostProj.Distance, HalfWCm, OuterTireSpanCm, ActiveKerbCm);
                const bool bOnRoad = FTrackLimits::PassesEdgeRelativeGate(true, EdgeExcCm);
                if (!bOnRoad) ++ContactLoss;
                C.MaxErrM = FMath::Max(C.MaxErrM, EdgeExcCm * 0.01);
                C.PeakKph = FMath::Max(C.PeakKph, C.SpeedMps * 3.6);

                C.bRunning = true;
                const int32 PrevCount = C.Lap.Count;
                C.Lap.Advance(Dt, PostProj.Along, Road.Length, bOnRoad);
                if (C.Lap.Count != PrevCount || C.Lap.Progress >= C.LastProgressCm + 200.0)
                {
                    C.LastProgressCm = C.Lap.Progress;
                    C.StalledS = 0.0;
                }
                else
                {
                    C.StalledS += Dt;
                    if (C.StalledS > 5.0) C.bRecovering = true;
                }
            }

            // Pairwise 2D chassis overlap check (0 carContacts across all 28 pairs every tick).
            if (!bStartHold)
            {
                for (int32 I = 0; I < Cars.Num(); ++I)
                {
                    const FVector2D RightI(-Cars[I].Fwd.Y, Cars[I].Fwd.X);
                    for (int32 J = I + 1; J < Cars.Num(); ++J)
                    {
                        const FVector2D RelM = (Cars[J].PosCm - Cars[I].PosCm) * 0.01;
                        const double AlongM = FMath::Abs(RelM | Cars[I].Fwd);
                        const double AcrossM = FMath::Abs(RelM | RightI);
                        if (AlongM < (HalfLenM * 2.0 - 0.10) && AcrossM < (HalfWidthM * 2.0 - 0.06))
                            ++CarContacts;
                    }
                }
            }
        }

        double MinPeakKph = 999.0, WorstErrM = 0.0, MaxLapTimerSkewS = 0.0;
        double MaxGridDriftAllM = 0.0, MaxGridDriftRightColM = 0.0, MaxTick0SteerAll = 0.0;
        bool bAllValidAndClean = true;
        for (const FSimCar& C : Cars)
        {
            MinPeakKph = FMath::Min(MinPeakKph, C.PeakKph);
            WorstErrM = FMath::Max(WorstErrM, C.MaxErrM);
            MaxGridDriftAllM = FMath::Max(MaxGridDriftAllM, C.MaxLaunchGridDriftM);
            if (C.Slot.LateralOffsetM > 0.0)
            {
                MaxGridDriftRightColM = FMath::Max(MaxGridDriftRightColM, C.MaxLaunchGridDriftM);
            }
            MaxTick0SteerAll = FMath::Max(MaxTick0SteerAll, C.Tick0SteerAbs);
            MaxLapTimerSkewS = FMath::Max(MaxLapTimerSkewS, FMath::Abs(C.Lap.Elapsed - StartSeq.RaceElapsedS));
            if (!C.Lap.bValid || C.bRecovering)
            {
                bAllValidAndClean = false;
                UE_LOG(LogTemp, Warning, TEXT("TOUR STANDING START AI [%s] CAR[%d] FAULT: valid=%d rec=%d stalledS=%.2f progM=%.1f spdKph=%.1f peakKph=%.1f"),
                    CircuitName, C.Slot.Identity.CarIndex, C.Lap.bValid ? 1 : 0, C.bRecovering ? 1 : 0,
                    C.StalledS, C.Lap.Progress * 0.01, C.SpeedMps * 3.6, C.PeakKph);
            }
        }
        UE_LOG(LogTemp, Display,
            TEXT("TOUR STANDING START AI [%s]: holdFrames=%d holdFaults=%d revMean=%.3f carContacts=%d contactLoss=%d minPeakKph=%.1f worstErr=%.2fm lapSkew=%.3fs gridDrift25s=%.3fm rightDrift25s=%.3fm tick0Steer=%.4f"),
            CircuitName, HoldFrames, HoldFaults, HoldRevSum / FMath::Max(1, HoldFrames * Cars.Num()),
            CarContacts, ContactLoss, MinPeakKph, WorstErrM, MaxLapTimerSkewS,
            MaxGridDriftAllM, MaxGridDriftRightColM, MaxTick0SteerAll);

        TestTrue(FString::Printf(TEXT("%s lights-out event fired cleanly at 10.0 s"), CircuitName),
            bVerifiedLightsOutFrame && HoldFrames >= 599 && HoldFrames <= 601);
        TestEqual(FString::Printf(TEXT("%s zero hold faults during 10.0 s countdown"), CircuitName), HoldFaults, 0);
        TestTrue(FString::Printf(TEXT("%s cars actively rev during 10.0 s hold"), CircuitName),
            (HoldRevSum / FMath::Max(1, HoldFrames * Cars.Num())) > 0.20);
        TestEqual(FString::Printf(TEXT("%s synchronized 8-car launch has 0 carContacts"), CircuitName), CarContacts, 0);
        TestEqual(FString::Printf(TEXT("%s synchronized 8-car launch has 0 off-track/contactLoss"), CircuitName), ContactLoss, 0);
        TestTrue(FString::Printf(TEXT("%s Item 250 Pillar 1: all 8 cars hold grid column <= 0.25 m during t in [0, 2.5 s] with zero tick-0 steering jump"), CircuitName),
            MaxGridDriftAllM <= 0.25 && MaxGridDriftRightColM <= 0.25 && MaxTick0SteerAll < 0.05);
        TestTrue(FString::Printf(TEXT("%s all 8 cars accelerate cleanly past T1 without recovery or 10 s lap-time inflation"), CircuitName),
            bAllValidAndClean && MinPeakKph > 140.0 && WorstErrM <= FTrackLimits::MaxAllowedEdgeExcursionCm * 0.01 && MaxLapTimerSkewS < 0.10);
        return true;
    };

    if (!RunSynchronizedStandingStart(TourTrackRegistry::ETourCircuitId::SilverstoneGP, TEXT("Silverstone")))
        return false;
    if (!RunSynchronizedStandingStart(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps, TEXT("Spa")))
        return false;
    if (!RunSynchronizedStandingStart(TourTrackRegistry::ETourCircuitId::SuzukaGP, TEXT("Suzuka")))
        return false;
    if (!RunSynchronizedStandingStart(TourTrackRegistry::ETourCircuitId::MonzaGP, TEXT("Monza")))
        return false;

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSuzukaMultiCarAIUnitTest, "UnrealTour.Drive.SuzukaMultiCarAI",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourSuzukaMultiCarAIUnitTest::RunTest(const FString&)
{
    using namespace TourMenu;
    using namespace TourDrive;
    using namespace TourRace;

    // 1. Load 5.807 km 3D Figure-8 Suzuka GP survey & verify per-circuit AI calibration metadata.
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> SuzukaSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SuzukaGP);
    TestEqual(TEXT("Suzuka survey has 2,904 uniform samples"), SuzukaSurvey->NumSamples(), 2904);
    TestTrue(TEXT("Suzuka survey carries ~40.4 m vertical relief"),
        (SuzukaSurvey->MaxZCm - SuzukaSurvey->MinZCm) > 3900.0 && (SuzukaSurvey->MaxZCm - SuzukaSurvey->MinZCm) < 4200.0);
    TestTrue(TEXT("Suzuka crossover is active with >= 6.20 m soffit clearance"),
        SuzukaSurvey->Crossover.bActive && SuzukaSurvey->Crossover.BridgeSoffitClearanceCm >= 620.0);
    TestTrue(TEXT("Suzuka survey exposes full 3D grade/camber/vertical curvature arrays for Layer 1 self-calibration"),
        SuzukaSurvey->Grade.Num() == SuzukaSurvey->NumSamples() &&
        SuzukaSurvey->CamberRad.Num() == SuzukaSurvey->NumSamples() &&
        SuzukaSurvey->VerticalCurvInvM.Num() == SuzukaSurvey->NumSamples());

    FRoute SuzukaRoad;
    SuzukaRoad.InitFromSurvey(SuzukaSurvey);
    const double TrackLenM = SuzukaRoad.Length * 0.01;
    TestTrue(TEXT("Suzuka route length is 5,807 m +/- 2 m"), FMath::IsNearlyEqual(TrackLenM, 5807.0, 2.0));
    TestTrue(TEXT("Suzuka route preserves 3D elevation flag"), SuzukaRoad.HasNonZeroElevation());

    // 2. Verify 8-car staggered standing-start grid fits strictly inside Suzuka downhill S/F straight.
    {
        FMenuState SuzukaMenu;
        FConfigValues Cfg;
        Cfg.Vehicle = TEXT("GT3");
        Cfg.Track = TEXT("suzuka-gp");
        Cfg.RaceMode = TEXT("spectate");
        Cfg.AICount = TEXT("8");
        ApplyConfig(SuzukaMenu, Cfg);

        const TArray<FGridSlotSpec> FullGrid = BuildGrid(SuzukaMenu, TEXT(""), &SuzukaSurvey.Get());
        TestEqual(TEXT("8-car Suzuka grid builds 8 slots"), FullGrid.Num(), 8);
        TArray<FVector> Positions;
        for (const FGridSlotSpec& Slot : FullGrid)
        {
            const FTransform Tx = ComputeGridTransform(SuzukaRoad, Slot, 51.0);
            const FProjection Proj = SuzukaRoad.Project3D(Tx.GetLocation());
            const double HalfW = SuzukaRoad.HalfWidthAtEdge(Proj.Edge) * 0.01;
            const double DistM = Proj.Distance * 0.01;
            TestTrue(TEXT("Suzuka grid slot stays strictly inside Main Straight bounds"), HalfW - DistM > 2.5);
            for (const FVector& Prev : Positions)
                TestTrue(TEXT("Suzuka grid slots separated with zero overlap"), FVector::Dist2D(Prev, Tx.GetLocation()) > 600.0);
            Positions.Add(Tx.GetLocation());
        }
    }

    // 3. Plan GT3 Low / Medium / High + SU7 Medium on 3D Suzuka with TUMFTM QP and verify
    //    bounds, curvature reduction, strict pace monotonicity, and iconic corner speed targets.
    TourUltra::FVehicleState Gt3State;
    Gt3State.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
    FVehicleEnvelope Gt3Env;
    Gt3Env.UseGT3(1.0, Gt3State);

    FVehicleEnvelope Su7Env;
    Su7Env.UseUltra(1.0, false, TEXT("race"));

    const int32 N = SuzukaSurvey->NumSamples();
    double CenterRmsCurv = 0.0;
    for (int32 I = 0; I < N; ++I)
    {
        const FVector2D A = SuzukaRoad.Points[I] - SuzukaRoad.Points[(I + N - 4) % N];
        const FVector2D B = SuzukaRoad.Points[(I + 4) % N] - SuzukaRoad.Points[I];
        const double Denom = A.Size() * B.Size() * (A + B).Size();
        const double K = Denom > 1.e-6 ? (200.0 * FMath::Abs(FVector2D::CrossProduct(A, B)) / Denom) : 0.0;
        CenterRmsCurv += K * K;
    }
    CenterRmsCurv = FMath::Sqrt(CenterRmsCurv / N);

    auto EstLapS = [](const FRacingDriver& D) -> double
    {
        double T = 0.0;
        const int32 Count = D.Speed.Num();
        for (int32 I = 0; I < Count; ++I)
        {
            const double DsM = 0.01 * (D.Line.Stations[I + 1] - D.Line.Stations[I]);
            T += DsM / FMath::Max(1.0, 0.5 * (D.Speed[I] + D.Speed[(I + 1) % Count]));
        }
        return T;
    };
    auto RmsCurv = [](const FRacingDriver& D) -> double
    {
        double SumSq = 0.0;
        for (double K : D.Curvature) SumSq += K * K;
        return FMath::Sqrt(SumSq / FMath::Max(1, D.Curvature.Num()));
    };
    auto MinPlanKph = [](const FRacingDriver& D, double S0, double S1) -> double
    {
        double MinV = 999.0;
        for (const auto& S : D.SharedPlan.Samples)
            if (S.CenterStationM >= S0 && S.CenterStationM <= S1)
                MinV = FMath::Min(MinV, S.TargetSpeedMps * 3.6);
        return MinV;
    };

    FRacingDriver Gt3Low, Gt3Med, Gt3High, Su7Med;
    Gt3Low.Plan(SuzukaRoad, Gt3Env, 0.0, EAIDifficulty::Low);
    Gt3Med.Plan(SuzukaRoad, Gt3Env, 0.0, EAIDifficulty::Medium);
    Gt3High.Plan(SuzukaRoad, Gt3Env, 0.0, EAIDifficulty::High);
    Su7Med.Plan(SuzukaRoad, Su7Env, 0.0, EAIDifficulty::Medium);

    for (const FRacingDriver* D : {&Gt3Low, &Gt3Med, &Gt3High, &Su7Med})
    {
        const double HalfVehM = D->Car.HalfWidth;
        for (int32 I = 0; I < N; ++I)
        {
            const double OffM = (D->Line.Points[I] - SuzukaRoad.Points[I]).Size() * 0.01;
            const double HalfWM = SuzukaRoad.HalfWidthAtEdge(I) * 0.01;
            const double MarginM = HalfWM - OffM - HalfVehM;
            if (MarginM < 0.20 || !FMath::IsFinite(D->Speed[I]) || D->Speed[I] < 5.0)
            {
                AddError(FString::Printf(TEXT("Suzuka AI line out of bounds at sample %d (off=%.2f margin=%.2f)"), I, OffM, MarginM));
                return false;
            }
        }
    }

    const double TLow = EstLapS(Gt3Low), TMed = EstLapS(Gt3Med), THigh = EstLapS(Gt3High), TSu7 = EstLapS(Su7Med);
    const double KHigh = RmsCurv(Gt3High), KMed = RmsCurv(Gt3Med), KLow = RmsCurv(Gt3Low);
    const double HairpinHighKph = MinPlanKph(Gt3High, 2640.0, 2745.0);
    const double Turn130RHighKph = MinPlanKph(Gt3High, 4745.0, 4920.0);
    const double CasioHighKph = MinPlanKph(Gt3High, 5135.0, 5242.0);

    UE_LOG(LogTemp, Display,
        TEXT("TOUR SUZUKA AI PLAN GT3 lap_est(L/M/H)=%.2f/%.2f/%.2fs SU7=%.2fs Hairpin=%.1f 130R=%.1f Casio=%.1f kph rmsK=%.5f (ctr=%.5f)"),
        TLow, TMed, THigh, TSu7, HairpinHighKph, Turn130RHighKph, CasioHighKph, KHigh, CenterRmsCurv);

    TestTrue(TEXT("Suzuka TUMFTM QP reduces RMS curvature monotonically vs centerline"),
        KHigh < KMed && KMed < KLow && KLow < CenterRmsCurv * 0.98);
    TestTrue(TEXT("Suzuka GT3 planned pace is strictly monotonic High < Medium < Low"),
        THigh < TMed - 3.0 && TMed < TLow - 6.0);
    TestTrue(TEXT("Suzuka GT3 High hits authentic Hairpin (45..80), 130R (>=185), Casio (55..95) kph targets"),
        HairpinHighKph >= 45.0 && HairpinHighKph <= 80.0 &&
        Turn130RHighKph >= 185.0 &&
        CasioHighKph >= 55.0 && CasioHighKph <= 95.0);

    // 4. Personality braking differentiation on Suzuka (Hairpin & Casio Triangle) + iso-pace balance.
    FRacingDriver SuzukaApex, SuzukaPrec;
    SuzukaApex.Plan(SuzukaRoad, Gt3Env, 0.0, EAIDifficulty::Medium, EAIPersonality::ApexHunter);
    SuzukaPrec.Plan(SuzukaRoad, Gt3Env, 0.0, EAIDifficulty::Medium, EAIPersonality::PrecisionPace);
    auto FindBrkStart = [](const FRacingDriver& D, double S0, double S1) -> double
    {
        for (const auto& S : D.SharedPlan.Samples)
            if (S.CenterStationM >= S0 && S.CenterStationM <= S1 && S.bBrakingZone)
                return S.CenterStationM;
        return -1.0;
    };
    const double FirstCurveBrkApex = FindBrkStart(SuzukaApex, 240.0, 480.0);
    const double FirstCurveBrkPrec = FindBrkStart(SuzukaPrec, 240.0, 480.0);
    const double CasioBrkApex = FindBrkStart(SuzukaApex, 4950.0, 5155.0);
    const double CasioBrkPrec = FindBrkStart(SuzukaPrec, 4950.0, 5155.0);
    const double LapSuzukaApex = EstLapS(SuzukaApex), LapSuzukaPrec = EstLapS(SuzukaPrec);
    UE_LOG(LogTemp, Display,
        TEXT("TOUR SUZUKA PERSONALITY: Apex(lap=%.2fs t1Brk=%.1fm casioBrk=%.1fm) vs Prec(lap=%.2fs t1Brk=%.1fm casioBrk=%.1fm)"),
        LapSuzukaApex, FirstCurveBrkApex, CasioBrkApex, LapSuzukaPrec, FirstCurveBrkPrec, CasioBrkPrec);
    TestTrue(TEXT("Suzuka ApexHunter brakes later into First Curve and Casio Triangle than PrecisionPace"),
        FirstCurveBrkApex > FirstCurveBrkPrec + 6.0 && CasioBrkApex > CasioBrkPrec + 6.0);
    TestTrue(TEXT("Suzuka ApexHunter and PrecisionPace stay iso-pace within 3.5%"),
        FMath::Abs(LapSuzukaApex - LapSuzukaPrec) / FMath::Min(LapSuzukaApex, LapSuzukaPrec) < 0.035);

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMonzaMultiCarAIUnitTest, "UnrealTour.Drive.MonzaMultiCarAI",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourMonzaMultiCarAIUnitTest::RunTest(const FString&)
{
    using namespace TourMenu;
    using namespace TourDrive;
    using namespace TourRace;
    using namespace TourAI;

    // MZ-UT-01: Monza 5.793 km survey contract verification & 8-car standing-start grid fit.
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> MonzaSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::MonzaGP);
    TestEqual(TEXT("MZ-UT-01: Monza survey has 2,897 uniform samples"),
        MonzaSurvey->NumSamples(), TourCircuit::MonzaMeta::SampleCount);
    TestTrue(TEXT("MZ-UT-01: Monza survey relief is ~12.8 m"),
        (MonzaSurvey->MaxZCm - MonzaSurvey->MinZCm) > 1100.0 && (MonzaSurvey->MaxZCm - MonzaSurvey->MinZCm) < 1500.0);
    TestTrue(TEXT("MZ-UT-01: Monza Sopraelevata keeps Crossover.bActive == false and populates OverheadStructures"),
        !MonzaSurvey->Crossover.bActive && MonzaSurvey->OverheadStructures.Num() >= 1);
    TestTrue(TEXT("MZ-UT-01: Monza survey exposes full 3D grade/camber/vertical curvature arrays"),
        MonzaSurvey->Grade.Num() == MonzaSurvey->NumSamples() &&
        MonzaSurvey->CamberRad.Num() == MonzaSurvey->NumSamples() &&
        MonzaSurvey->VerticalCurvInvM.Num() == MonzaSurvey->NumSamples());

    FRoute MonzaRoad;
    MonzaRoad.InitFromSurvey(MonzaSurvey);
    const double TrackLenM = MonzaRoad.Length * 0.01;
    TestTrue(TEXT("MZ-UT-01: Monza route length is 5,793 m +/- 2 m"), FMath::IsNearlyEqual(TrackLenM, 5793.0, 2.0));
    TestTrue(TEXT("MZ-UT-01: Monza route preserves 3D elevation flag"), MonzaRoad.HasNonZeroElevation());

    {
        FMenuState MonzaMenu;
        FConfigValues Cfg;
        Cfg.Vehicle = TEXT("GT3");
        Cfg.Track = TEXT("monza-gp");
        Cfg.RaceMode = TEXT("spectate");
        Cfg.AICount = TEXT("8");
        ApplyConfig(MonzaMenu, Cfg);

        const TArray<FGridSlotSpec> FullGrid = BuildGrid(MonzaMenu, TEXT(""), &MonzaSurvey.Get());
        TestEqual(TEXT("MZ-UT-01: 8-car Monza grid builds 8 slots"), FullGrid.Num(), 8);
        TArray<FVector> Positions;
        for (const FGridSlotSpec& Slot : FullGrid)
        {
            const FTransform Tx = ComputeGridTransform(MonzaRoad, Slot, 51.0);
            const FProjection Proj = MonzaRoad.Project3D(Tx.GetLocation());
            const double HalfW = MonzaRoad.HalfWidthAtEdge(Proj.Edge) * 0.01;
            const double DistM = Proj.Distance * 0.01;
            TestTrue(TEXT("MZ-UT-01: Monza grid slot stays strictly inside Main Straight bounds"), HalfW - DistM > 2.2);
            for (const FVector& Prev : Positions)
                TestTrue(TEXT("MZ-UT-01: Monza grid slots separated with zero overlap"), FVector::Dist2D(Prev, Tx.GetLocation()) > 600.0);
            Positions.Add(Tx.GetLocation());
        }
    }

    // MZ-UT-02: Generic physical upgrades on Monza (420 m topology walkback, adaptive 180..380 m
    //           kinematic braking lookahead for 290+ kph GT3 & 350+ kph SU7, topology-anchored Lap 1 funnel).
    TourUltra::FVehicleState Gt3State;
    Gt3State.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
    FVehicleEnvelope Gt3Env;
    Gt3Env.UseGT3(1.0, Gt3State);

    TourUltra::FVehicleState P992State;
    P992State.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::Porsche992Gt3R));
    FVehicleEnvelope P992Env;
    P992Env.UseGT3(1.0, P992State);

    FVehicleEnvelope Su7Env;
    Su7Env.UseUltra(1.0, false, TEXT("race"));

    FRacingDriver Gt3Low, Gt3Med, Gt3High, P992High, Su7High;
    Gt3Low.Plan(MonzaRoad, Gt3Env, 0.0, EAIDifficulty::Low);
    Gt3Med.Plan(MonzaRoad, Gt3Env, 0.0, EAIDifficulty::Medium);
    Gt3High.Plan(MonzaRoad, Gt3Env, 0.0, EAIDifficulty::High);
    P992High.Plan(MonzaRoad, P992Env, 0.0, EAIDifficulty::High);
    Su7High.Plan(MonzaRoad, Su7Env, 0.0, EAIDifficulty::High);

    {
        const FTacticalCircuitGraph& Gt3Topo = Gt3High.CircuitTopology;
        const FTacticalCircuitGraph& Su7Topo = Su7High.CircuitTopology;
        TestTrue(TEXT("MZ-UT-02: Monza topology builds >= 9 corners cleanly"),
            Gt3Topo.IsValid() && Gt3Topo.Corners.Num() >= 9 && Su7Topo.IsValid() && Su7Topo.Corners.Num() >= 9);

        const FTacticalCornerNode* RettifiloGt3 = Gt3Topo.FindCornerNearStation(508.0, 120.0);
        const FTacticalCornerNode* RettifiloSu7 = Su7Topo.FindCornerNearStation(508.0, 120.0);
        const FTacticalCornerNode* AscariGt3 = Gt3Topo.FindCornerNearStation(3510.0, 140.0);
        TestTrue(TEXT("MZ-UT-02: Topology locates Rettifilo and Ascari automatically without track hardcoding"),
            RettifiloGt3 != nullptr && RettifiloSu7 != nullptr && AscariGt3 != nullptr);
        if (RettifiloGt3 && RettifiloSu7)
        {
            TestTrue(FString::Printf(TEXT("MZ-UT-02: Rettifilo GT3 braking distance in [120, 290] m (got %.1f m)"),
                RettifiloGt3->BrakingDistM),
                RettifiloGt3->BrakingDistM >= 120.0 && RettifiloGt3->BrakingDistM <= 290.0);
            TestTrue(FString::Printf(TEXT("MZ-UT-02: 420 m walkback captures full SU7 Rettifilo braking distance > 200 m (got %.1f m)"),
                RettifiloSu7->BrakingDistM),
                RettifiloSu7->BrakingDistM > 200.0 && RettifiloSu7->BrakingDistM <= 425.0);
        }

        // Topology-anchored Lap 1 first-corner funnel auto-adapts cleanly across Spa (~420 m) and Monza (~665 m).
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SpaSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps);
        FRoute SpaRoad;
        SpaRoad.InitFromSurvey(SpaSurvey);
        FRacingDriver SpaHigh;
        SpaHigh.Plan(SpaRoad, Gt3Env, 0.0, EAIDifficulty::High);

        const double SpaFunnelM = ComputeLap1FirstCornerFunnelEndM(&SpaHigh.CircuitTopology, 85.0, 560.0);
        const double MonzaFunnelM = ComputeLap1FirstCornerFunnelEndM(&Gt3Topo, 85.0, 560.0);
        UE_LOG(LogTemp, Display, TEXT("TOUR MONZA MZ-UT-02: Lap1Funnel Spa=%.1fm Monza=%.1fm RettifiloBrkDist(GT3/SU7)=%.1f/%.1fm"),
            SpaFunnelM, MonzaFunnelM,
            RettifiloGt3 ? RettifiloGt3->BrakingDistM : 0.0,
            RettifiloSu7 ? RettifiloSu7->BrakingDistM : 0.0);
        TestTrue(FString::Printf(TEXT("MZ-UT-02: Lap 1 funnel adapts Spa ~420 m (got %.1f) and Monza ~665 m (got %.1f)"),
            SpaFunnelM, MonzaFunnelM),
            SpaFunnelM >= 360.0 && SpaFunnelM <= 475.0 && MonzaFunnelM >= 620.0 && MonzaFunnelM <= 715.0);

        // Adaptive braking lookahead in SolveDisplacedArcBraking covers 295 kph GT3 & 355 kph SU7 off-line Rettifilo braking.
        TArray<double> MonzaHalfWM;
        MonzaHalfWM.SetNum(MonzaSurvey->NumSamples());
        for (int32 I = 0; I < MonzaHalfWM.Num(); ++I) MonzaHalfWM[I] = MonzaSurvey->Width(I) * 0.01;
        FTourAITrajectorySolver::FOffLineSolveInput Gt3ArcIn;
        Gt3ArcIn.Line = &Gt3High.Line;
        Gt3ArcIn.SharedPlan = &Gt3High.SharedPlan;
        Gt3ArcIn.CenterHalfWidthsM = MonzaHalfWM.GetData();
        Gt3ArcIn.NumHalfWidths = MonzaHalfWM.Num();
        Gt3ArcIn.BrakeEnv = Gt3Env.BuildBrakeEnvelope();
        Gt3ArcIn.HereAlongM = 285.0; // 223 m before Rettifilo T1 apex (beyond legacy 180 m fixed horizon!)
        Gt3ArcIn.CurrentSpeedMps = 82.0; // 295 kph slipstream tow
        Gt3ArcIn.CurrentOffsetM = 2.6;
        Gt3ArcIn.TargetOffsetM = 2.6;
        Gt3ArcIn.TargetTrackLateralM = 2.6;
        Gt3ArcIn.bUseTrackCenterlineLat = true;
        const FDisplacedArcResult Gt3ArcRes = FTourAITrajectorySolver::SolveDisplacedArcBraking(Gt3ArcIn);
        TestTrue(FString::Printf(TEXT("MZ-UT-02: Adaptive displaced-arc lookahead sees Rettifilo from 223 m out at 295 kph (minApex=%.1f kph)"),
            Gt3ArcRes.MinApexSpeedMps * 3.6),
            Gt3ArcRes.MinApexSpeedMps > 5.0 && Gt3ArcRes.MinApexSpeedMps * 3.6 < 95.0);
    }

    // MZ-UT-03: Monza GT3 Low/Med/High + Porsche 992 BoP + TUMFTM QP bounds, RMS curvature,
    //           monotonic pace, iconic corner speeds & personality iso-pace.
    {
        const int32 N = MonzaSurvey->NumSamples();
        double CenterRmsCurv = 0.0;
        for (int32 I = 0; I < N; ++I)
        {
            const FVector2D A = MonzaRoad.Points[I] - MonzaRoad.Points[(I + N - 4) % N];
            const FVector2D B = MonzaRoad.Points[(I + 4) % N] - MonzaRoad.Points[I];
            const double Denom = A.Size() * B.Size() * (A + B).Size();
            const double K = Denom > 1.e-6 ? (200.0 * FMath::Abs(FVector2D::CrossProduct(A, B)) / Denom) : 0.0;
            CenterRmsCurv += K * K;
        }
        CenterRmsCurv = FMath::Sqrt(CenterRmsCurv / N);

        auto EstLapS = [](const FRacingDriver& D) -> double
        {
            double T = 0.0;
            const int32 Count = D.Speed.Num();
            for (int32 I = 0; I < Count; ++I)
            {
                const double DsM = 0.01 * (D.Line.Stations[I + 1] - D.Line.Stations[I]);
                T += DsM / FMath::Max(1.0, 0.5 * (D.Speed[I] + D.Speed[(I + 1) % Count]));
            }
            return T;
        };
        auto RmsCurv = [](const FRacingDriver& D) -> double
        {
            double SumSq = 0.0;
            for (double K : D.Curvature) SumSq += K * K;
            return FMath::Sqrt(SumSq / FMath::Max(1, D.Curvature.Num()));
        };
        auto MinPlanKph = [](const FRacingDriver& D, double S0, double S1) -> double
        {
            double MinV = 999.0;
            for (const auto& S : D.SharedPlan.Samples)
                if (S.CenterStationM >= S0 && S.CenterStationM <= S1)
                    MinV = FMath::Min(MinV, S.TargetSpeedMps * 3.6);
            return MinV;
        };

        for (const FRacingDriver* D : {&Gt3Low, &Gt3Med, &Gt3High, &P992High, &Su7High})
        {
            const double HalfVehM = D->Car.HalfWidth;
            for (int32 I = 0; I < N; ++I)
            {
                const double OffM = (D->Line.Points[I] - MonzaRoad.Points[I]).Size() * 0.01;
                const double HalfWM = MonzaRoad.HalfWidthAtEdge(I) * 0.01;
                const double MarginM = HalfWM - OffM - HalfVehM;
                if (MarginM < 0.20 || !FMath::IsFinite(D->Speed[I]) || D->Speed[I] < 5.0)
                {
                    AddError(FString::Printf(TEXT("MZ-UT-03: Monza AI line out of bounds at sample %d (off=%.2f margin=%.2f)"), I, OffM, MarginM));
                    return false;
                }
            }
        }

        const double TLow = EstLapS(Gt3Low), TMed = EstLapS(Gt3Med), THigh = EstLapS(Gt3High);
        const double TP992 = EstLapS(P992High), TSu7 = EstLapS(Su7High);
        const double KHigh = RmsCurv(Gt3High), KMed = RmsCurv(Gt3Med), KLow = RmsCurv(Gt3Low);
        const double RettifiloKph = MinPlanKph(Gt3High, 480.0, 585.0);
        const double RoggiaKph = MinPlanKph(Gt3High, 1700.0, 1795.0);
        const double AscariKph = MinPlanKph(Gt3High, 3490.0, 3770.0);
        const double ParabolicaKph = MinPlanKph(Gt3High, 4695.0, 5085.0);

        UE_LOG(LogTemp, Display,
            TEXT("TOUR MONZA MZ-UT-03 PLAN GT3(L/M/H)=%.2f/%.2f/%.2fs P992=%.2fs SU7=%.2fs Rettifilo=%.1f Roggia=%.1f Ascari=%.1f Parabolica=%.1f kph rmsK=%.5f (ctr=%.5f)"),
            TLow, TMed, THigh, TP992, TSu7, RettifiloKph, RoggiaKph, AscariKph, ParabolicaKph, KHigh, CenterRmsCurv);

        TestTrue(TEXT("MZ-UT-03: Monza TUMFTM QP reduces RMS curvature monotonically vs centerline"),
            KHigh < KMed && KMed < KLow && KLow < CenterRmsCurv * 0.98);
        TestTrue(TEXT("MZ-UT-03: Monza GT3 planned pace is strictly monotonic High < Medium < Low"),
            THigh < TMed - 2.0 && TMed < TLow - 4.0);
        TestTrue(FString::Printf(TEXT("MZ-UT-03: Monza GT3 High vs Porsche 992 BoP within +/- 2.0 s planned (%.2f vs %.2f s)"), THigh, TP992),
            FMath::Abs(THigh - TP992) <= 2.0);
        TestTrue(TEXT("MZ-UT-03: Monza GT3 High hits authentic Rettifilo (55..95), Roggia (68..110), Ascari (135..205), Parabolica (115..175) kph"),
            RettifiloKph >= 55.0 && RettifiloKph <= 95.0 &&
            RoggiaKph >= 68.0 && RoggiaKph <= 110.0 &&
            AscariKph >= 135.0 && AscariKph <= 205.0 &&
            ParabolicaKph >= 115.0 && ParabolicaKph <= 175.0);
    }

    // MZ-UT-04: Ascari C5 defense initiation guard (<= 240 m blocks NEW defense, NEVER aborts committed
    //           braking defense mid-zone at 85 m) + low-speed Rettifilo C2 linked handover cleanup.
    {
        FTrackPreviewView MonzaView = Gt3High.BuildTrackPreviewView(TrackLenM, 6.2, 0.0, 0.0, 75.0);
        const FTacticalCornerNode* AscariNode = Gt3High.CircuitTopology.FindCornerNearStation(3510.0, 140.0);
        TestTrue(TEXT("MZ-UT-04: Ascari corner node found in Monza topology"), AscariNode != nullptr);
        if (AscariNode)
        {
            // Case A: Uncommitted leader 160 m before Ascari entry (inside 240 m initiation guard)
            //         must NOT initiate C5 DefensiveCover into a high-aero S-bend.
            const double InitStationM = AscariNode->EntryStationM - 160.0;
            double RefV = 75.0, RefK = 0.0, PlanLat = 0.0, Hw = 6.2, PlanAcc = 0.0;
            FTourAISpatialField::SampleTrackPreview(MonzaView, InitStationM, RefV, RefK, PlanLat, Hw, PlanAcc);

            FCarKinematicInput Leader;
            Leader.CarIndex = 0; Leader.StationM = InitStationM; Leader.LateralM = PlanLat;
            Leader.SpeedMps = 76.0; Leader.AccelMps2 = 0.5; Leader.FilteredAccelMps2 = 0.5; Leader.bHasFilteredAccel = true;
            Leader.HalfWidthM = 1.0; Leader.HalfLengthM = 2.3;

            FCarKinematicInput Chaser = Leader;
            Chaser.CarIndex = 1; Chaser.StationM = InitStationM - 14.0; Chaser.SpeedMps = 79.0;

            TStaticArray<FCarKinematicInput, 2> PairCars;
            PairCars[0] = Leader; PairCars[1] = Chaser;

            FSpatialField FieldInit;
            FTourAISpatialField::BuildSpatialField(Leader, PairCars.GetData(), 2, MonzaView, FieldInit);

            FTourAITacticalPlanner::FTacticalEvalInput TacIn;
            TacIn.Ego = Leader;
            TacIn.SafeHalfWidthM = Hw - 1.1;
            TacIn.PlannedLineLatM = PlanLat; TacIn.LapCount = 1; TacIn.LapGoal = 3;
            TacIn.TotalProgressM = TrackLenM + InitStationM;
            TacIn.SpatialField = &FieldInit; TacIn.TrackPreview = &MonzaView;
            const FTacticalHorizonPlan HorizonInit = FTourAITacticalPlanner::EvaluateHorizon(TacIn);

            FLatticeEvalInput LatInit;
            LatInit.Ego = Leader; LatInit.AllCars = PairCars.GetData(); LatInit.NumCars = 2;
            LatInit.TrackLengthM = TrackLenM; LatInit.SafeHalfWidthM = Hw - 1.1; LatInit.RawHalfWidthM = Hw;
            LatInit.PlannedLineLatM = PlanLat; LatInit.LapCount = 1; LatInit.TotalProgressM = TrackLenM + InitStationM;
            LatInit.bHasTrackSamples = true; LatInit.DefenseAssertiveness = 0.85;
            LatInit.SpatialField = &FieldInit; LatInit.Horizon = &HorizonInit; LatInit.TrackPreview = &MonzaView;
            LatInit.DefendMovesUsedThisStraight = 0;
            FLatticeMemory LatMemInit;
            const FLatticeEvalOutput OutInit = FTourAIFrenetLattice::EvaluateLattice(LatInit, LatMemInit);
            TestTrue(TEXT("MZ-UT-04A: High-aero S-bend initiation guard (<= 240 m) suppresses NEW C5 defense approaching Ascari"),
                !OutInit.Candidates[int32(ELatticeCandidateId::DefensiveCover)].bValid);

            // Case B: Already-committed inside defender braking at 70 m before Ascari entry (inside legacy 85 m
            //         abort zone) MUST retain C5 straight-line hold with ZERO mid-braking snap-back!
            const double BrakeStationM = AscariNode->EntryStationM - 70.0;
            FTourAISpatialField::SampleTrackPreview(MonzaView, BrakeStationM, RefV, RefK, PlanLat, Hw, PlanAcc);
            const int32 InsideSign = (AscariNode->TurnSign != 0) ? AscariNode->TurnSign : -1;
            Leader.StationM = BrakeStationM;
            Leader.LateralM = FMath::Clamp(PlanLat + InsideSign * 2.2, -(Hw - 1.4), (Hw - 1.4));
            Leader.SpeedMps = 64.0; Leader.AccelMps2 = -9.5; Leader.FilteredAccelMps2 = -9.5;
            Chaser.StationM = BrakeStationM - 12.0; Chaser.LateralM = PlanLat; Chaser.SpeedMps = 66.0;
            PairCars[0] = Leader; PairCars[1] = Chaser;

            FSpatialField FieldBrk;
            FTourAISpatialField::BuildSpatialField(Leader, PairCars.GetData(), 2, MonzaView, FieldBrk);
            TacIn.Ego = Leader; TacIn.SpatialField = &FieldBrk; TacIn.PlannedLineLatM = PlanLat;
            TacIn.TotalProgressM = TrackLenM + BrakeStationM;
            const FTacticalHorizonPlan HorizonBrk = FTourAITacticalPlanner::EvaluateHorizon(TacIn);

            FLatticeEvalInput LatBrk = LatInit;
            LatBrk.Ego = Leader; LatBrk.PlannedLineLatM = PlanLat;
            LatBrk.TotalProgressM = TrackLenM + BrakeStationM;
            LatBrk.SpatialField = &FieldBrk; LatBrk.Horizon = &HorizonBrk;
            LatBrk.DefendMovesUsedThisStraight = 1;
            LatBrk.PrevActiveManeuver = EManeuverType::ProactiveOneMoveInside;
            FLatticeMemory LatMemBrk;
            const FLatticeEvalOutput OutBrk = FTourAIFrenetLattice::EvaluateLattice(LatBrk, LatMemBrk);
            TestTrue(TEXT("MZ-UT-04B: Committed braking defense at 70 m before Ascari is NEVER aborted mid-zone (zero snap-back)"),
                OutBrk.Candidates[int32(ELatticeCandidateId::DefensiveCover)].bValid &&
                OutBrk.Candidates[int32(ELatticeCandidateId::DefensiveCover)].BlendRateMps <= 1.e-3);
        }

        // Case C: Low-speed Rettifilo T1 (62 kph tight chicane) has near-zero OutsideHandoverScore
        //         so pure 0.98 * C0Handover produces < 0.15 bonus (eliminating legacy fixed +0.48!).
        const FTacticalCornerNode* RettifiloNode = Gt3High.CircuitTopology.FindCornerNearStation(508.0, 120.0);
        TestTrue(TEXT("MZ-UT-04C: Rettifilo T1 tight chicane handover bonus (0.98 * C0Handover) stays minimal"),
            RettifiloNode != nullptr && (0.98 * RettifiloNode->OutsideHandoverScore) < 0.35);
    }

    // MZ-UT-05: CooldownCruise 350 kph finish crossing before Rettifilo engages adaptive lookahead
    //           safety braking without overshooting T1!
    {
        FCooldownCruiseInput CoolIn;
        CoolIn.Route = &MonzaRoad;
        CoolIn.SharedPlan = &Su7High.SharedPlan;
        CoolIn.RoadAlongCm = 22000.0; // 220 m past S/F (~288 m before Rettifilo apex, beyond legacy 210 m cap!)
        CoolIn.RoadEdge = MonzaRoad.SampleIndex(CoolIn.RoadAlongCm);
        CoolIn.TrackHalfWidthM = MonzaRoad.HalfWidthAtEdge(CoolIn.RoadEdge) * 0.01;
        CoolIn.CarHalfWidthM = 1.0;
        CoolIn.EgoStationM = 220.0;
        CoolIn.SpeedMps = 97.2; // 350 kph finish crossing
        CoolIn.MaxCruiseSpeedKph = 115.0;
        CoolIn.EffectiveBrakeDecelMps2 = 16.0;
        const FCooldownCruiseOutput CoolOut = FTourAILongitudinalArbitrator::EvaluateCooldownCruise(CoolIn);
        UE_LOG(LogTemp, Display, TEXT("TOUR MONZA MZ-UT-05 COOLDOWN 350kph@220m: brake=%.3f thr=%.3f emerg=%d safeCornerKph=%.1f"),
            CoolOut.Brake, CoolOut.Throttle, CoolOut.bEmergencyCornerBraking ? 1 : 0, CoolOut.SafeCornerSpeedKph);
        TestTrue(TEXT("MZ-UT-05: CooldownCruise at 350 kph engages emergency corner braking >= 0.40 before Rettifilo"),
            CoolOut.bEmergencyCornerBraking && CoolOut.Brake >= 0.40f && CoolOut.Throttle == 0.0f);
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourRaceSessionWave0Test, "UnrealTour.MultiCarAI.RaceSession",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourRaceSessionWave0Test::RunTest(const FString&)
{
    using namespace TourMenu;
    using namespace TourRace;

    // 1. Default session state & LapCount preset cycling (1 / 3 / 5 / 10 / 15).
    {
        FMenuState State;
        TestEqual(TEXT("Default RaceMode is Race"), State.RaceMode, ERaceMode::Race);
        TestEqual(TEXT("Default AICount is 7"), State.AICount, 7);
        TestEqual(TEXT("Default LapCount is 3"), State.LapCount, 3);
        TestTrue(TEXT("Race uses finite laps"), UsesFiniteLaps(ERaceMode::Race));
        TestFalse(TEXT("Qualifying uses unlimited laps"), UsesFiniteLaps(ERaceMode::Qualifying));
        TestTrue(TEXT("Spectate uses finite laps"), UsesFiniteLaps(ERaceMode::Spectate));

        StepLapCount(State, 1);  TestEqual(TEXT("Lap preset 3 -> 5"), State.LapCount, 5);
        StepLapCount(State, 1);  TestEqual(TEXT("Lap preset 5 -> 10"), State.LapCount, 10);
        StepLapCount(State, 1);  TestEqual(TEXT("Lap preset 10 -> 15"), State.LapCount, 15);
        StepLapCount(State, 1);  TestEqual(TEXT("Lap preset 15 -> 1"), State.LapCount, 1);
        StepLapCount(State, -1); TestEqual(TEXT("Lap preset 1 -> 15"), State.LapCount, 15);
    }

    // 2. Strict Qualifying gating (0..1 AI) + LastRaceAICount memory + Auto-Upgrade toast.
    {
        FMenuState State;
        State.Clock = 10.0;
        SetAICount(State, 7);
        SetRaceMode(State, ERaceMode::Qualifying);
        TestEqual(TEXT("Race (7 AI) -> Qualifying resets to 0 AI (Solo)"), State.AICount, 0);
        TestEqual(TEXT("Qualifying EffectiveLapCount is 0"), EffectiveLapCount(State), 0);

        // Returning to Race restores remembered 7 AI!
        SetRaceMode(State, ERaceMode::Race);
        TestEqual(TEXT("Qualifying -> Race restores LastRaceAICount (7)"), State.AICount, 7);

        // Race (1 AI) -> Qualifying preserves 1 AI!
        SetAICount(State, 1);
        SetRaceMode(State, ERaceMode::Qualifying);
        TestEqual(TEXT("Race (1 AI) -> Qualifying preserves 1 AI"), State.AICount, 1);

        // Incrementing AI from 1 in Qualifying auto-upgrades to Race (2 AI) with bilingual status toast!
        const ETourLanguage PrevLang = TourLoc::GetLanguage();
        TourLoc::SetLanguage(ETourLanguage::English);
        MoveAICount(State, 1);
        TestEqual(TEXT("Qualifying AI+ at 1 auto-upgrades to Race"), State.RaceMode, ERaceMode::Race);
        TestEqual(TEXT("Auto-upgraded Race has 2 AI"), State.AICount, 2);
        TestTrue(TEXT("Auto-upgrade emits active EN status toast"),
            HasStatus(State) && State.Status.Contains(TEXT("Switched to Race mode")));

        // Verify zh-CN toast as well.
        SetRaceMode(State, ERaceMode::Qualifying);
        SetAICount(State, 1);
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        SetAICount(State, 4);
        TestEqual(TEXT("Qualifying SetAICount(4) auto-upgrades to Race"), State.RaceMode, ERaceMode::Race);
        TestEqual(TEXT("Auto-upgraded Race keeps 4 AI"), State.AICount, 4);
        TestTrue(TEXT("Auto-upgrade emits active zh-CN status toast"),
            HasStatus(State) && State.Status.Contains(TEXT("\u6B63\u8D5B")));
        TourLoc::SetLanguage(PrevLang);

        // Qualifying 0 AI grid = 1 human pole; Qualifying 1 AI grid = Player P1 clean air + AI P2!
        SetRaceMode(State, ERaceMode::Qualifying);
        SetAICount(State, 0);
        const TArray<FGridSlotSpec> QualiSolo = BuildGrid(State);
        TestEqual(TEXT("Qualifying 0 AI builds 1-car grid"), QualiSolo.Num(), 1);
        TestEqual(TEXT("Qualifying 0 AI is Human P1"), QualiSolo[0].Identity.Role, ECarRole::Human);

        SetAICount(State, 1);
        const TArray<FGridSlotSpec> Quali1Ai = BuildGrid(State);
        TestEqual(TEXT("Qualifying 1 AI builds 2-car grid"), Quali1Ai.Num(), 2);
        TestTrue(TEXT("Qualifying 1 AI puts Human at P1 clean air (GridSlot 0) ahead of AI P2 (GridSlot 1)"),
            Quali1Ai[0].Identity.Role == ECarRole::Human && Quali1Ai[0].Identity.GridSlot == 0 &&
            Quali1Ai[1].Identity.Role == ECarRole::AI && Quali1Ai[1].Identity.GridSlot == 1 &&
            Quali1Ai[0].StationOffsetM > Quali1Ai[1].StationOffsetM);
    }

    // 3. ConfigVersion=2 one-time migration preserving user vehicle/paint/track while upgrading legacy Solo -> Race/7/3.
    {
        const FConfigValues Defaults = ReadConfigFile(DefaultMenuConfigPath());
        TestEqual(TEXT("DefaultMenu.ini ConfigVersion=2"), Defaults.ConfigVersion, FString(TEXT("2")));
        TestEqual(TEXT("DefaultMenu.ini RaceMode=race"), Defaults.RaceMode, FString(TEXT("race")));
        TestEqual(TEXT("DefaultMenu.ini AICount=7"), Defaults.AICount, FString(TEXT("7")));
        TestEqual(TEXT("DefaultMenu.ini LapCount=3"), Defaults.LapCount, FString(TEXT("3")));

        FConfigValues LegacyV1;
        LegacyV1.Vehicle = TEXT("huracan-gt3");
        LegacyV1.Paint = TEXT("arancio-borealis");
        LegacyV1.Track = TEXT("spa-francorchamps-gp");
        LegacyV1.MapView = TEXT("cinematic");
        LegacyV1.RaceMode = TEXT("solo");
        LegacyV1.AICount = TEXT("0");

        FMenuState Migrated;
        ResolveConfig(Migrated, Defaults, LegacyV1, FConfigValues());
        TestEqual(TEXT("v1 migration preserves Vehicle"), GetVehicle(Migrated).Id, FString(TEXT("huracan-gt3")));
        TestEqual(TEXT("v1 migration preserves Paint"), GetPaint(Migrated).Id, FString(TEXT("arancio-borealis")));
        TestEqual(TEXT("v1 migration preserves Track"), GetTrack(Migrated).Id, FString(TEXT("spa-francorchamps-gp")));
        TestEqual(TEXT("v1 migration preserves MapView"), Migrated.MapView, EMapView::Cinematic);
        TestEqual(TEXT("v1 migration upgrades legacy solo -> Race"), Migrated.RaceMode, ERaceMode::Race);
        TestEqual(TEXT("v1 migration sets AICount=7"), Migrated.AICount, 7);
        TestEqual(TEXT("v1 migration sets LapCount=3"), Migrated.LapCount, 3);

        // ConfigVersion=2 explicit Qualifying choice MUST be preserved!
        FConfigValues ExplicitV2;
        ExplicitV2.ConfigVersion = TEXT("2");
        ExplicitV2.RaceMode = TEXT("qualifying");
        ExplicitV2.AICount = TEXT("0");
        FMenuState KeptV2;
        ResolveConfig(KeptV2, Defaults, ExplicitV2, FConfigValues());
        TestEqual(TEXT("v2 explicit Qualifying is preserved"), KeptV2.RaceMode, ERaceMode::Qualifying);
        TestEqual(TEXT("v2 explicit Qualifying keeps 0 AI"), KeptV2.AICount, 0);

        // TourSettings [Session] LapCount round-trip + -TourLaps= CLI override.
        TourSettings::FTourSettings S;
        TourSettings::ResetToDefaults(S);
        TestEqual(TEXT("TourSettings default SessionLapCount is 3"), S.SessionLapCount, 3);
        S.SessionLapCount = 10;
        const FString SettingsPath = FPaths::ProjectSavedDir() / TEXT("MultiCarTest/RaceSessionSettings.ini");
        FString Err;
        TestTrue(TEXT("Save TourSettings with LapCount=10"), TourSettings::SaveToFile(S, SettingsPath, &Err));
        TourSettings::FTourSettings LoadedS;
        TourSettings::ResetToDefaults(LoadedS);
        TestTrue(TEXT("Load TourSettings with LapCount=10"), TourSettings::LoadFromFile(LoadedS, SettingsPath, &Err));
        TestEqual(TEXT("TourSettings [Session] LapCount persisted"), LoadedS.SessionLapCount, 10);
        const TourSettings::FCliOverrides CliOv = TourSettings::ParseCommandLine(TEXT("-TourLaps=15"));
        const TourSettings::FTourSettings ResolvedS = TourSettings::Resolve(TourSettings::FTourSettings(), LoadedS, CliOv);
        TestEqual(TEXT("CLI -TourLaps=15 overrides saved LapCount"), ResolvedS.SessionLapCount, 15);
        IFileManager::Get().Delete(*SettingsPath, false, true, true);
    }

    // 4. Post-Race ComputeFinalResults(): penalty re-sorting, unfinished projection, Fastest Clean Lap, registry tags.
    {
        const double TrackLenM = 5891.0;
        const int32 LapGoal = 3;
        const double RaceElapsedS = 368.0;

        TArray<FCarFinishInput> Inputs;
        // Car 1 (AI, 992): physically crosses line first at 364.0 s, BUT carries +5.0 s penalty -> Adjusted 369.0 s!
        {
            FCarFinishInput C;
            C.CarIndex = 1;
            C.Identity.CarIndex = 1;
            C.Identity.GridSlot = 0;
            C.Identity.DisplayName = TEXT("#27 H. Sato");
            C.Identity.DisplayNameZh = TEXT("#27 \u4F50\u85E4");
            C.Identity.ShortCode = TEXT("SAT");
            C.Identity.ShortCodeZh = TEXT("\u4F50\u85E4");
            C.Identity.Role = ECarRole::AI;
            C.Identity.VehicleId = TEXT("porsche-992-gt3-r");
            C.VehicleId = ETourVehicleId::Porsche992Gt3R;
            C.CompletedLaps = 3;
            C.TotalProgressM = 3.0 * TrackLenM + 80.0;
            C.BestCleanLapS = 120.50; // Fastest clean lap overall!
            C.TotalPenaltyS = 5.0;
            C.WarningCount = 4;
            C.PenaltyCount = 1;
            C.bFinished = true;
            C.RawFinishTimeS = 364.0;
            Inputs.Add(C);
        }
        // Car 0 (Player, Huracan GT3): physically crosses 2nd at 366.0 s, 0 penalty -> Adjusted 366.0 s -> PROMOTED TO P1!
        {
            FCarFinishInput C;
            C.CarIndex = 0;
            C.Identity.CarIndex = 0;
            C.Identity.GridSlot = 2;
            C.Identity.DisplayName = TEXT("Player");
            C.Identity.ShortCode = TEXT("PLY");
            C.Identity.Role = ECarRole::Human;
            C.Identity.VehicleId = TEXT("huracan-gt3");
            C.VehicleId = ETourVehicleId::HuracanGt3;
            C.CompletedLaps = 3;
            C.TotalProgressM = 3.0 * TrackLenM + 35.0;
            C.BestCleanLapS = 121.20;
            C.TotalPenaltyS = 0.0;
            C.bFinished = true;
            C.RawFinishTimeS = 366.0;
            Inputs.Add(C);
        }
        // Car 2 (AI, SU7 Ultra): still 400 m short of finish at T=368.0 s -> deterministically projected.
        {
            FCarFinishInput C;
            C.CarIndex = 2;
            C.Identity.CarIndex = 2;
            C.Identity.GridSlot = 1;
            C.Identity.DisplayName = TEXT("#83 L. Conti");
            C.Identity.DisplayNameZh = TEXT("#83 \u5B54\u8482");
            C.Identity.ShortCode = TEXT("CON");
            C.Identity.ShortCodeZh = TEXT("\u5B54\u8482");
            C.Identity.Role = ECarRole::AI;
            C.Identity.VehicleId = TEXT("su7-ultra");
            C.VehicleId = ETourVehicleId::Su7Ultra;
            C.CompletedLaps = 2;
            C.TotalProgressM = 3.0 * TrackLenM - 400.0;
            C.BestCleanLapS = 122.0;
            C.TotalPenaltyS = 0.0;
            C.bFinished = false;
            Inputs.Add(C);
        }
        // Car 3 (AI, Huracan GT3): 1200 m short -> projected strictly behind Car 2.
        {
            FCarFinishInput C;
            C.CarIndex = 3;
            C.Identity.CarIndex = 3;
            C.Identity.GridSlot = 3;
            C.Identity.DisplayName = TEXT("#44 K. Weber");
            C.Identity.DisplayNameZh = TEXT("#44 \u97E6\u4F2F");
            C.Identity.ShortCode = TEXT("WEB");
            C.Identity.ShortCodeZh = TEXT("\u97E6\u4F2F");
            C.Identity.Role = ECarRole::AI;
            C.Identity.VehicleId = TEXT("huracan-gt3");
            C.VehicleId = ETourVehicleId::HuracanGt3;
            C.CompletedLaps = 2;
            C.TotalProgressM = 3.0 * TrackLenM - 1200.0;
            C.BestCleanLapS = 122.0;
            C.TotalPenaltyS = 3.0;
            C.WarningCount = 4;
            C.PenaltyCount = 1;
            C.bFinished = false;
            Inputs.Add(C);
        }

        const TArray<FCarRaceResult> Results = ComputeFinalResults(Inputs, LapGoal, TrackLenM, RaceElapsedS);
        TestEqual(TEXT("ComputeFinalResults returns all 4 cars"), Results.Num(), 4);

        // Player promoted to P1 (366.0 s) ahead of penalized physical P1 (364 + 5 = 369.0 s)!
        TestEqual(TEXT("P1 after penalty re-sort is Player (Car 0)"), Results[0].CarIndex, 0);
        TestEqual(TEXT("P1 FinalPosition is 1"), Results[0].FinalPosition, 1);
        TestEqual(TEXT("P1 TrackFinishOrder was 2"), Results[0].TrackFinishOrder, 2);
        TestTrue(TEXT("P1 is clean race"), Results[0].bCleanRace && Results[0].bIsPlayer);
        TestEqual(TEXT("P1 GapToWinnerS is 0"), Results[0].GapToWinnerS, 0.0);
        TestEqual(TEXT("P1 HudShortTag populated from TourVehicleRegistry"), Results[0].HudShortTag, FString(TEXT("HUR")));

        TestEqual(TEXT("P2 after penalty re-sort is penalized Car 1"), Results[1].CarIndex, 1);
        TestEqual(TEXT("P2 TrackFinishOrder was 1"), Results[1].TrackFinishOrder, 1);
        TestTrue(TEXT("P2 AdjustedTotalTimeS == 369.0 s"), FMath::IsNearlyEqual(Results[1].AdjustedTotalTimeS, 369.0, 1.e-3));
        TestTrue(TEXT("P2 GapToWinnerS == +3.0 s"), FMath::IsNearlyEqual(Results[1].GapToWinnerS, 3.0, 1.e-3));
        TestTrue(TEXT("P2 holds overall Fastest Clean Lap"), Results[1].bHasFastestLap && !Results[0].bHasFastestLap);
        TestFalse(TEXT("P2 is not clean race"), Results[1].bCleanRace);
        TestEqual(TEXT("P2 HudShortTag is 992"), Results[1].HudShortTag, FString(TEXT("992")));

        TestEqual(TEXT("P3 is projected Car 2"), Results[2].CarIndex, 2);
        TestTrue(TEXT("P3 is projected with finite time > RaceElapsedS"),
            Results[2].bProjected && !Results[2].bFinishedOnTrack && FMath::IsFinite(Results[2].RawFinishTimeS) && Results[2].RawFinishTimeS > RaceElapsedS);
        TestEqual(TEXT("P3 HudShortTag is SU7"), Results[2].HudShortTag, FString(TEXT("SU7")));

        TestEqual(TEXT("P4 is projected Car 3 strictly behind P3"), Results[3].CarIndex, 3);
        TestTrue(TEXT("Projected times are strictly monotonic"), Results[3].AdjustedTotalTimeS > Results[2].AdjustedTotalTimeS);
    }

    // 5. Mixed-GT3 8-car grid spawning across all 5 FIA GT3 models + ComputeFinalResults tag mapping.
    {
        FMenuState Gt3GridMenu;
        Gt3GridMenu.RaceMode = ERaceMode::Race;
        Gt3GridMenu.AICount = 7;
        for (int32 V = 0; V < Vehicles().Num(); ++V)
        {
            if (Vehicles()[V].Id == TEXT("mercedes-amg-gt3-evo"))
            {
                Gt3GridMenu.Vehicle = V;
                break;
            }
        }
        const TArray<FGridSlotSpec> Grid5Gt3 = BuildGrid(Gt3GridMenu);
        TestEqual(TEXT("Mixed-GT3 Race grid from AMG has 8 cars"), Grid5Gt3.Num(), 8);
        TSet<FString> GridVehicleIds;
        for (const FGridSlotSpec& Slot : Grid5Gt3)
        {
            GridVehicleIds.Add(Slot.Identity.VehicleId);
        }
        TestTrue(TEXT("Mixed-GT3 8-car grid spawns all 5 FIA GT3 models"),
            GridVehicleIds.Contains(TEXT("huracan-gt3")) &&
            GridVehicleIds.Contains(TEXT("porsche-992-gt3-r")) &&
            GridVehicleIds.Contains(TEXT("mercedes-amg-gt3-evo")) &&
            GridVehicleIds.Contains(TEXT("bmw-m4-gt3")) &&
            GridVehicleIds.Contains(TEXT("mclaren-720s-gt3")) &&
            !GridVehicleIds.Contains(TEXT("su7-ultra")));

        TArray<FCarFinishInput> NewGt3Inputs;
        const ETourVehicleId ThreeNew[3] = {
            ETourVehicleId::MercedesAmgGt3Evo,
            ETourVehicleId::BmwM4Gt3,
            ETourVehicleId::McLaren720SGt3
        };
        const TCHAR* ExpectedNewTags[3] = {TEXT("AMG"), TEXT("M4"), TEXT("720")};
        for (int32 K = 0; K < 3; ++K)
        {
            FCarFinishInput In;
            In.CarIndex = K;
            In.Identity.CarIndex = K;
            In.Identity.GridSlot = K;
            In.Identity.Role = (K == 0) ? ECarRole::Human : ECarRole::AI;
            In.VehicleId = ThreeNew[K];
            In.CompletedLaps = 3;
            In.TotalProgressM = 3.0 * 5891.0;
            In.bFinished = true;
            In.RawFinishTimeS = 360.0 + double(K);
            NewGt3Inputs.Add(In);
        }
        const TArray<FCarRaceResult> NewGt3Results = ComputeFinalResults(NewGt3Inputs, 3, 5891.0, 365.0);
        TestEqual(TEXT("ComputeFinalResults handles 3 new GT3 models"), NewGt3Results.Num(), 3);
        for (int32 K = 0; K < 3; ++K)
        {
            TestEqual(FString::Printf(TEXT("New GT3 result %d HudShortTag"), K),
                NewGt3Results[K].HudShortTag, FString(ExpectedNewTags[K]));
        }
    }

    return true;
}

// =============================================================================
// Wave 2B 4-Circuit Pure-GT3 Wet & Dynamic Dry-Line Multi-Car AI Verification
// Exercises real FTourTrackWetnessSim 20 Hz PDE + 8-car GT3 EvaluateRacecraft
// across all 4 FIA circuits (Silverstone, Spa, Suzuka, Monza): finite outputs,
// zero NaNs, real tire water evacuation, wet-line/dry-line response, and AI tick < 0.25 ms!
// =============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourRainWave2BMultiCarAITest, "UnrealTour.Drive.RainWave2BMultiCarAI",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourRainWave2BMultiCarAITest::RunTest(const FString&)
{
    using namespace TourRace;
    using namespace TourDrive;

    const TourTrackRegistry::ETourCircuitId Circuits[4] = {
        TourTrackRegistry::ETourCircuitId::SilverstoneGP,
        TourTrackRegistry::ETourCircuitId::SpaFrancorchamps,
        TourTrackRegistry::ETourCircuitId::SuzukaGP,
        TourTrackRegistry::ETourCircuitId::MonzaGP
    };

    TourSettings::FTourSettings BaseSet;
    TourSettings::ResetToDefaults(BaseSet);
    TourUltra::FVehicleState WhbState;
    WhbState.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
    TourSettings::InitializePhysics(BaseSet, WhbState);
    TourSettings::ApplyTireCompound(TourAtmosphere::ETourTireCompound::Wet, WhbState, true);
    FVehicleEnvelope WhbEnv;
    WhbEnv.UseGT3(1.0, WhbState);

    double WorstPerCarTickMs = 0.0;
    bool bAllFinite = true;
    int32 TotalActiveWetDecisions = 0;

    for (const TourTrackRegistry::ETourCircuitId Cid : Circuits)
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(Cid);
        FRoute Road;
        Road.InitFromSurvey(Survey);
        const double TrackLenM = Road.Length * 0.01;

        TourWetness::FTourTrackWetnessSim WetSim;
        WetSim.Initialize(Cid, *Survey);
        TourWetness::FWeatherEnvState RainEnv;
        RainEnv.RainRateMmPerHr = 12.0f;
        RainEnv.AmbientTempC = 15.0f;
        RainEnv.DryTrackTempC = 17.0f;
        RainEnv.WaterTempC = 12.0f;
        RainEnv.RelativeHumidity = 0.94f;
        RainEnv.WindSpeedMps = 3.0f;
        RainEnv.SolarIrradiance = 0.10f;
        RainEnv.CloudCover = 0.95f;
        RainEnv.bWetActive = 1u;
        WetSim.SeedUniformWetness(0.90f, 1.2f, RainEnv);
        for (int32 Step = 0; Step < 20; ++Step)
        {
            WetSim.StepFixed20Hz(RainEnv);
        }
        const TSharedPtr<const TourWetness::FTourWetnessSnapshot> Snap = WetSim.GetSnapshot();
        TestTrue(TEXT("WetnessSim snapshot active"), Snap.IsValid() && Snap->IsWetActive());

        TourWetness::FTrackWetnessFieldView WetView;
        WetView.Snapshot = Snap.Get();
        WetView.DefaultHalfWidthM = Road.HalfWidth * 0.01;
        WetView.GlobalRainIntensity = 0.90;
        WetView.MeanTrackWetness = double(WetSim.GetMeanSurfaceWetness());
        WetView.bWetActive = true;

        FRacingDriver Driver;
        Driver.Plan(Road, WhbEnv, 0.0, EAIDifficulty::High, EAIPersonality::Balanced);
        Driver.SetWetnessField(WetView);

        TArray<FCarTrackState> Pack;
        Pack.SetNum(8);
        TArray<FRacecraftMemory> Mems;
        Mems.SetNum(8);
        const int32 N = Driver.Line.Points.Num() - 1;
        const int32 BaseEdge = N / 4;
        for (int32 I = 0; I < 8; ++I)
        {
            const double StM = TourAI::WrapStationPositiveM(Driver.Line.Stations[BaseEdge] * 0.01 - double(I) * 16.0, TrackLenM);
            Pack[I].CarIndex = I;
            Pack[I].StationM = StM;
            Pack[I].LateralM = (I % 2 == 0) ? -1.8 : +1.8;
            Pack[I].SpeedMps = 54.0 + double(I % 3) * 1.2;
            Pack[I].HalfWidthM = 1.0;
            Pack[I].HalfLengthM = 2.3;
            Pack[I].LapCount = 1;
            Pack[I].TotalProgressM = TrackLenM + StM;
            Pack[I].bHighDifficulty = true;
            Pack[I].DifficultyTier = 2;
        }

        const double EvalStartS = FPlatformTime::Seconds();
        constexpr int32 NumTicks = 20;
        for (int32 Tick = 0; Tick < NumTicks; ++Tick)
        {
            for (int32 I = 0; I < 8; ++I)
            {
                const int32 Edge = FMath::Clamp(Algo::UpperBound(Driver.Line.Stations, Pack[I].StationM * 100.0) - 1, 0, N - 1);
                const double HwM = Driver.SampleHalfWidthM(Edge);
                const double PlanLat = Driver.SamplePlannedLateralOffsetM(Edge);
                const double K = Driver.SampleSignedCurvatureAhead(Edge, 45.0);
                const TourAI::FTrackPreviewView Preview = Driver.BuildTrackPreviewView(TrackLenM, HwM, PlanLat, K, Pack[I].SpeedMps);
                const FRacecraftDecision Dec = EvaluateRacecraft(
                    Pack[I], Pack, TrackLenM, HwM, PlanLat, K, Driver.PersonalityProfile, 1.0 / 60.0, Mems[I], &Preview, &Driver.DriverDNA);
                if (!FMath::IsFinite(Dec.DriverInput.TargetTrackLateralM)
                    || !FMath::IsFinite(Dec.DriverInput.LongitudinalSpeedCapMps))
                {
                    bAllFinite = false;
                }
                if (Dec.DriverInput.bActive) ++TotalActiveWetDecisions;
                Pack[I].StationM = TourAI::WrapStationPositiveM(Pack[I].StationM + Pack[I].SpeedMps / 60.0, TrackLenM);
                Pack[I].TotalProgressM += Pack[I].SpeedMps / 60.0;
            }
        }
        const double PerCarMs = ((FPlatformTime::Seconds() - EvalStartS) * 1000.0) / double(NumTicks * 8);
        WorstPerCarTickMs = FMath::Max(WorstPerCarTickMs, PerCarMs);
    }

    TestTrue(FString::Printf(TEXT("RainWave2B 4-circuit 8-car GT3: allFinite=%d activeDecisions=%d worstPerCarTick=%.4f ms (<0.25 ms)"),
        bAllFinite ? 1 : 0, TotalActiveWetDecisions, WorstPerCarTickMs),
        bAllFinite && TotalActiveWetDecisions > 0 && WorstPerCarTickMs < 0.25);

    return !HasAnyErrors();
}
#endif
