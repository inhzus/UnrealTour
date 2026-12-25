#if WITH_DEV_AUTOMATION_TESTS
#include "TourMode.h"
#include "TourDisplay.h"
#include "TourRaceSession.h"
#include "TourRacingDriver.h"
#include "Menu/TourMenuModel.h"
#include "Track/TourTrack.h"
#include "Track/CircuitLayout.h"
#include "Vehicle/TourCarBody.h"
#include "Vehicle/TourVehicleRegistry.h"
#include "Vehicle/Physics/UltraDrive.h"
#include "Camera/PlayerCameraManager.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "HAL/FileManager.h"
#include "Input/Events.h"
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
        TestTrue(TEXT("Default race mode is Solo"), State.RaceMode == ERaceMode::Solo);
        TestEqual(TEXT("Solo effective AI count is 0"), EffectiveAICount(State), 0);
        TestEqual(TEXT("Solo total grid cars is 1"), TotalGridCars(State), 1);
        TestEqual(TEXT("Solo MinAICount is 0"), MinAICount(ERaceMode::Solo), 0);
        TestEqual(TEXT("Solo MaxAICount is 0"), MaxAICount(ERaceMode::Solo), 0);
        TestEqual(TEXT("Race MinAICount is 1"), MinAICount(ERaceMode::Race), 1);
        TestEqual(TEXT("Race MaxAICount is MaxGridCars-1"), MaxAICount(ERaceMode::Race), MaxGridCars - 1);
        TestEqual(TEXT("Spectate MinAICount is 2"), MinAICount(ERaceMode::Spectate), 2);
        TestEqual(TEXT("Spectate MaxAICount is MaxGridCars"), MaxAICount(ERaceMode::Spectate), MaxGridCars);

        ERaceMode Parsed = ERaceMode::Solo;
        TestTrue(TEXT("Parse solo"), ParseRaceMode(TEXT("solo"), Parsed) && Parsed == ERaceMode::Solo);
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
        TestTrue(TEXT("Write menu config with RaceMode/AICount"), WriteUserConfig(IniPath, State, TEXT("")));
        const FConfigValues Reloaded = ReadConfigFile(IniPath);
        TestEqual(TEXT("Saved RaceMode is spectate"), Reloaded.RaceMode, FString(TEXT("spectate")));
        TestEqual(TEXT("Saved AICount is 2"), Reloaded.AICount, FString(TEXT("2")));
        FMenuState Restored;
        ApplyConfig(Restored, Reloaded);
        TestTrue(TEXT("Restored Spectate mode with 2 AI"),
            Restored.RaceMode == ERaceMode::Spectate && EffectiveAICount(Restored) == 2);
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
        const TArray<FGridSlotSpec> MixedGrid = BuildGrid(Gt3Menu, TEXT("GT3:corsa:ApexHunter,SU7:lightning-yellow:PrecisionPace"));
        TestEqual(TEXT("Mixed grid builds 2 slots"), MixedGrid.Num(), 2);
        TestEqual(TEXT("Slot 0 vehicle is GT3"), MixedGrid[0].Identity.VehicleId, FString(TEXT("huracan-gt3")));
        TestEqual(TEXT("Slot 0 paint is corsa"), MixedGrid[0].Identity.PaintId, FString(TEXT("corsa")));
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
        TestTrue(TEXT("Personality constants physically differentiate late-braker vs exit-focused"),
            PApex.BrakeUseScale > PPrec.BrakeUseScale &&
            PApex.ApexKerbDeltaM > PPrec.ApexKerbDeltaM &&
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
                H.Primary->MenuSetRaceMode(TourMenu::ERaceMode::Solo);
                H.Primary->StartDriveFromMenu();
                Stage = 8;
                WaitFrames = 10;
                return false;
            }
            case 8:
            {
                if (H.Primary->IsInMenu() || H.Primary->GetActiveRaceMode() != TourMenu::ERaceMode::Solo)
                    return Fail(TEXT("Solo mode did not start cleanly after Race mode"));
                if (!H.Primary->IsManualDrive() || H.Primary->GetRaceCarCount() != 1 || CountActiveBodies(H.World) != 1)
                    return Fail(TEXT("Solo mode did not restore exact 1-car state"));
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
#endif
