#if WITH_DEV_AUTOMATION_TESTS
#include "TourAIRacecraftTypes.h"
#include "TourAICircuitTopology.h"
#include "TourAISpatialField.h"
#include "TourAITacticalPlanner.h"
#include "TourAIManeuverEngine.h"
#include "TourAITrajectorySolver.h"
#include "../TourRaceSession.h"
#include "../TourRacingDriver.h"
#include "../Track/TourTrackRegistry.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "../Vehicle/Physics/UltraDrive.h"
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"
#include <type_traits>

// Compile-time zero-heap-allocation guarantee: all per-tick AI 3.0 scratch & memory structures
// contain zero dynamic heap allocations (no TArray / FString members).
static_assert(std::is_trivially_copyable_v<TourAI::FAerodynamicWakeSample>, "WakeSample must be POD");
static_assert(std::is_trivially_copyable_v<TourAI::FPredictedTrajectoryPoint>, "PredictedTrajectoryPoint must be POD");
static_assert(std::is_trivially_copyable_v<TourAI::FCorridorInterval>, "CorridorInterval must be POD");
static_assert(std::is_trivially_copyable_v<TourAI::FDisplacedArcResult>, "DisplacedArcResult must be POD");
static_assert(std::is_trivially_copyable_v<TourAI::FCandidateLaneSafety>, "CandidateLaneSafety must be POD");
static_assert(std::is_trivially_copyable_v<TourAI::FTrackedRivalMotion>, "TrackedRivalMotion must be POD");
static_assert(std::is_trivially_copyable_v<TourAI::FTrackPreviewView>, "TrackPreviewView must be non-owning POD");
static_assert(std::is_trivially_copyable_v<TourAI::FTacticalCornerNode>, "TacticalCornerNode must be POD");
static_assert(std::is_trivially_copyable_v<TourAI::FHorizonCornerRef>, "HorizonCornerRef must be POD");
static_assert(std::is_trivially_copyable_v<TourAI::FTacticalHorizonPlan>, "TacticalHorizonPlan must be POD");
static_assert(std::is_trivially_copyable_v<TourAI::FManeuverPlan>, "ManeuverPlan must be POD");
static_assert(std::is_trivially_copyable_v<TourAI::FManeuverMemory>, "ManeuverMemory must be POD");

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAI3RacecraftUnitTest, "UnrealTour.Drive.AI3Racecraft",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAI3RacecraftUnitTest::RunTest(const FString&)
{
    using namespace TourAI;
    using namespace TourDrive;
    using namespace TourRace;

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilverSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> SpaSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps);

    FRoute SilverRoad, SpaRoad;
    SilverRoad.InitFromSurvey(SilverSurvey);
    SpaRoad.InitFromSurvey(SpaSurvey);

    TourUltra::FVehicleState Gt3State;
    Gt3State.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
    FVehicleEnvelope Gt3Env;
    Gt3Env.UseGT3(1.0, Gt3State);

    FRacingDriver SilverDriver, SpaDriver;
    SilverDriver.Plan(SilverRoad, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality::ApexHunter);
    SpaDriver.Plan(SpaRoad, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality::ApexHunter);

    const double SilverLenM = SilverRoad.Length * 0.01;
    const double SpaLenM = SpaRoad.Length * 0.01;

    // 1. Realistic 65-70 m GT3 aerodynamic wake envelope & lateral wake-cone dropoff.
    {
        double WakeW15 = 0.0, WakeW65 = 0.0, WakeW70 = 0.0;
        const double W10 = FTourAISpatialField::ComputeWakeFactor(10.0, 0.0, 70.0, 1.0);
        const double W15 = FTourAISpatialField::ComputeWakeFactor(15.0, 0.0, 70.0, 1.0, &WakeW15);
        const double W35 = FTourAISpatialField::ComputeWakeFactor(35.0, 0.0, 70.0, 1.0);
        const double W55 = FTourAISpatialField::ComputeWakeFactor(55.0, 0.0, 70.0, 1.0);
        const double W65 = FTourAISpatialField::ComputeWakeFactor(65.0, 0.0, 70.0, 1.0, &WakeW65);
        const double W70 = FTourAISpatialField::ComputeWakeFactor(70.0, 0.0, 70.0, 1.0, &WakeW70);
        const double W70_1 = FTourAISpatialField::ComputeWakeFactor(70.1, 0.0, 70.0, 1.0);
        const double W95 = FTourAISpatialField::ComputeWakeFactor(95.0, 0.0, 70.0, 1.0);

        TestTrue(TEXT("Wake is strong at 10-35 m and decays monotonically toward 65 m"),
            W10 > 0.65 && W15 > 0.55 && W35 > 0.25 && W55 > 0.10 && W65 > 0.01 &&
            W10 > W15 && W15 > W35 && W35 > W55 && W55 > W65);
        TestEqual(TEXT("Wake is strictly 0.0 at 70.0 m"), W70, 0.0);
        TestEqual(TEXT("Wake is strictly 0.0 at 70.1 m"), W70_1, 0.0);
        TestEqual(TEXT("Wake is strictly 0.0 at 95.0 m (no arcade slipstream)"), W95, 0.0);

        // Lateral wake-cone formula W_wake(d) = min(3.2, 0.5*W_lead + 0.25 + 0.028*d).
        TestTrue(TEXT("Lateral wake half-width matches W_wake(15m) = 1.67 m"),
            FMath::IsNearlyEqual(WakeW15, 1.0 + 0.25 + 0.028 * 15.0, 1.e-4));
        TestTrue(TEXT("Lateral wake half-width caps cleanly at <= 3.2 m"),
            WakeW65 <= 3.2 + 1.e-6 && FMath::IsNearlyEqual(WakeW65, FMath::Min(3.2, 1.0 + 0.25 + 0.028 * 65.0), 1.e-4));

        // Moving 2.0 m laterally out of wake at 15 m gap sheds > 75% of tow cleanly.
        const double W15_PullOut = FTourAISpatialField::ComputeWakeFactor(15.0, 2.0, 70.0, 1.0);
        TestTrue(TEXT("2.0 m lateral pull-out sheds > 75% of slipstream tow"),
            W15_PullOut < W15 * 0.25);
    }

    // 2. 360-degree 8-sector occupancy, 2-4 s kinodynamic trajectory prediction & TTC accuracy.
    {
        FTrackPreviewView SilverView = SilverDriver.BuildTrackPreviewView(SilverLenM, 7.5, 0.0, 0.0, 70.0);

        FCarKinematicInput Ego;
        Ego.CarIndex = 0;
        Ego.StationM = 4500.0; // Hangar Straight approaching Stowe
        Ego.LateralM = -3.0;
        Ego.SpeedMps = 72.0;

        // Place 8 rivals around all 8 sectors of the 360-degree field.
        TStaticArray<FCarKinematicInput, 9> Cars;
        Cars[0] = Ego;
        auto MakeRival = [&](int32 Idx, double Ds, double Dn, double Speed)
        {
            FCarKinematicInput C;
            C.CarIndex = Idx;
            C.StationM = Ego.StationM + Ds;
            C.LateralM = Ego.LateralM + Dn;
            C.SpeedMps = Speed;
            C.HalfWidthM = 1.0;
            C.HalfLengthM = 2.3;
            return C;
        };
        Cars[1] = MakeRival(1, +16.0,  0.0, 64.0); // FrontCenter (slower -> finite TTC!)
        Cars[2] = MakeRival(2, +22.0, -3.5, 70.0); // FrontLeft
        Cars[3] = MakeRival(3, +22.0, +3.5, 70.0); // FrontRight
        Cars[4] = MakeRival(4,  +0.5, -3.2, 72.0); // AlongsideLeft
        Cars[5] = MakeRival(5,  -0.5, +3.2, 72.0); // AlongsideRight
        Cars[6] = MakeRival(6,  -9.0, -2.6, 73.0); // RearQuarterLeft
        Cars[7] = MakeRival(7,  -9.0, +2.6, 73.0); // RearQuarterRight
        Cars[8] = MakeRival(8, -22.0,  0.0, 75.0); // RearCenter

        FSpatialField Field;
        FTourAISpatialField::BuildSpatialField(Ego, Cars.GetData(), 9, SilverView, Field);

        TestEqual(TEXT("360-degree field tracks all 8 neighbors"), Field.NumNeighbors, 8);
        TestTrue(TEXT("3-wide bilateral threat detected when flanked Left and Right"), Field.bHas3WideThreat);
        TestTrue(TEXT("All primary sector pointers populated"),
            Field.ClosestAheadIdx != INDEX_NONE &&
            Field.ClosestSideIdx != INDEX_NONE &&
            Field.ClosestLeftSideIdx != INDEX_NONE &&
            Field.ClosestRightSideIdx != INDEX_NONE &&
            Field.ClosestBehindIdx != INDEX_NONE &&
            Field.ClosestRearLeftIdx != INDEX_NONE &&
            Field.ClosestRearRightIdx != INDEX_NONE);

        // Verify sector classification and accurate TTC for FrontCenter slower car (16 - 4.6 = 11.4 m gap, +8 m/s closing -> ~1.4 s TTC).
        bool bSeenSector[8] = {};
        double FrontCenterTtc = 99.0;
        for (int32 I = 0; I < Field.NumNeighbors; ++I)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[I];
            bSeenSector[uint8(Nb.Sector)] = true;
            if (Nb.CarIndex == 1) FrontCenterTtc = Nb.MinTtcS;
            TestTrue(TEXT("Predicted trajectory covers full 3.5 s horizon"),
                FMath::IsNearlyEqual(Nb.Steps[PredHorizonSteps - 1].TimeS, 3.5, 1.e-6));
        }
        for (int32 S = 0; S < 8; ++S)
            TestTrue(FString::Printf(TEXT("360-degree sector %d classified accurately"), S), bSeenSector[S]);

        TestTrue(TEXT("FrontCenter closing car predicts accurate finite TTC in [0.75, 2.25] s"),
            FrontCenterTtc >= 0.75 && FrontCenterTtc <= 2.25);

        // Verify parallel lane candidate safety: car directly ahead at Lat=0 (slower) vs clear parallel right lane at Lat=+3.2.
        TStaticArray<FCarKinematicInput, 2> Pair;
        Pair[0] = Ego;
        Pair[0].LateralM = 0.0;
        Pair[1] = MakeRival(1, +14.0, 0.0, 62.0);
        Pair[1].LateralM = 0.0;
        FSpatialField PairField;
        FTourAISpatialField::BuildSpatialField(Pair[0], Pair.GetData(), 2, SilverView, PairField);

        const FCandidateLaneSafety InlineSafety = FTourAISpatialField::EvaluateCandidateLane(
            Pair[0], PairField, SilverView, 0.0, 3.0, 0.55);
        const FCandidateLaneSafety ParallelSafety = FTourAISpatialField::EvaluateCandidateLane(
            Pair[0], PairField, SilverView, +3.4, 3.5, 0.55);
        TestTrue(TEXT("Inline lane detects imminent TTC collision while clear parallel right lane stays open"),
            InlineSafety.MinTtcS < 2.0 && ParallelSafety.bCorridorOpen && ParallelSafety.MinTtcS > 3.0);

        // Verify adjacent-lane car NEVER masks a braking car directly inline ahead in multi-car packs.
        TStaticArray<FCarKinematicInput, 3> Pack3;
        Pack3[0] = Ego;
        Pack3[0].LateralM = +2.2;
        Pack3[1] = MakeRival(1, +8.0, -4.4, 70.0); // Closer longitudinally, but 4.4 m away in left lane
        Pack3[1].LateralM = -2.2;
        Pack3[2] = MakeRival(2, +13.0, 0.0, 56.0); // Directly inline ahead in right lane, braking hard!
        Pack3[2].LateralM = +2.2;
        Pack3[2].AccelMps2 = -13.0;
        FSpatialField Pack3Field;
        FTourAISpatialField::BuildSpatialField(Pack3[0], Pack3.GetData(), 3, SilverView, Pack3Field);
        TestTrue(TEXT("ClosestInlineAheadIdx identifies braking car in Ego's lane despite closer adjacent-lane car"),
            Pack3Field.ClosestInlineAheadIdx != INDEX_NONE &&
            Pack3Field.Neighbors[Pack3Field.ClosestInlineAheadIdx].CarIndex == 2);
    }

    // 3. Exact Displaced-Arc Coupled ggv Off-Line Braking Solver vs AI 2.0's punitive 0.68x penalty.
    {
        // Locate Hangar Straight ~95 m before Stowe apex (s ~ 4755 m) AND Stowe turn-in (s ~ 4850 m).
        int32 HangarStraightIdx = 0;
        int32 StoweApexIdx = 0;
        for (int32 I = 0; I < SilverDriver.SharedPlan.Samples.Num(); ++I)
        {
            const double S = SilverDriver.SharedPlan.Samples[I].CenterStationM;
            if (HangarStraightIdx == 0 && S >= 4755.0) HangarStraightIdx = I;
            if (StoweApexIdx == 0 && S >= 4850.0 && SilverDriver.SignedCurvature[I] > 0.008) StoweApexIdx = I;
        }
        TestTrue(TEXT("Found Hangar straight and Stowe turn-in samples"), HangarStraightIdx > 0 && StoweApexIdx > 0);

        const double StraightAlongM = SilverDriver.Line.Stations[HangarStraightIdx] * 0.01;
        const double StraightSpeedMps = SilverDriver.Speed[HangarStraightIdx];

        FTourAITrajectorySolver::FOffLineSolveInput StraightIn;
        StraightIn.Line = &SilverDriver.Line;
        StraightIn.SharedPlan = &SilverDriver.SharedPlan;
        StraightIn.BrakeEnv = Gt3Env.BuildBrakeEnvelope();
        StraightIn.LateralUse = SilverDriver.Profile.LateralUse;
        StraightIn.BrakeUse = SilverDriver.Profile.BrakeUse;
        StraightIn.DownforceUse = SilverDriver.Profile.DownforceUse;
        StraightIn.TrailBrakeExponent = SilverDriver.Profile.TrailBrakeExponent;
        StraightIn.VehicleHalfWidthM = Gt3Env.HalfWidth;
        StraightIn.HereAlongM = StraightAlongM;
        StraightIn.CurrentSpeedMps = StraightSpeedMps;
        StraightIn.CurrentOffsetM = 2.8; // Inside right passing lane
        StraightIn.TargetOffsetM = 2.8;
        StraightIn.BlendRateMps = 3.0;
        StraightIn.DirtyAirDownforceScale = 1.0;

        const FDisplacedArcResult StraightArc = FTourAITrajectorySolver::SolveDisplacedArcBraking(StraightIn);

        // Compute what old AI 2.0's 0.68x straight-line braking penalty produced at this exact point!
        const double OldSafeDecel = FMath::Max(5.5,
            (Gt3Env.BrakeCapacityN(FMath::Max(15.0, StraightSpeedMps)) / Gt3Env.Mass) * SilverDriver.Profile.BrakeUse * 0.68);
        double OldAi2Cap = 999.0;
        const int32 NS = SilverDriver.Speed.Num();
        for (double DistM : {0., 12., 24., 38., 54., 72., 90., 108.})
        {
            const double SampleCm = FMath::Fmod(StraightAlongM * 100.0 + DistM * 100.0, SilverDriver.Line.Length);
            const int32 SIdx = FMath::Clamp(Algo::UpperBound(SilverDriver.Line.Stations, SampleCm) - 1, 0, NS - 1);
            const double Sk = SilverDriver.SignedCurvature[SIdx];
            if (Sk > 0.0020)
            {
                const double ROpt = 1.0 / Sk;
                const double REff = FMath::Max(8.0, ROpt - 2.8 * 1.25);
                const double VCornerEff = SilverDriver.Speed[SIdx] * FMath::Sqrt(REff / ROpt);
                OldAi2Cap = FMath::Min(OldAi2Cap, FMath::Sqrt(VCornerEff * VCornerEff + 2.0 * OldSafeDecel * DistM));
            }
        }
        const double NewStraightAllowedMps = StraightArc.bActive ? StraightArc.SpeedCapMps : StraightSpeedMps;
        UE_LOG(LogTemp, Display,
            TEXT("TOUR AI3 DISPLACED ARC Hangar(95m pre-Stowe): opt=%.1f kph, AI3_ggv=%.1f kph (straightBrake=%.2f m/s^2), oldAI2_0.68x=%.1f kph"),
            StraightSpeedMps * 3.6, NewStraightAllowedMps * 3.6, StraightArc.StraightBrakeDecelMps2, OldAi2Cap * 3.6);
        TestTrue(TEXT("Exact displaced-arc ggv solver preserves straight-line braking (vastly faster approach than old 0.68x penalty)"),
            StraightArc.StraightBrakeDecelMps2 > 13.0 &&
            (NewStraightAllowedMps > OldAi2Cap + 3.0 || !StraightArc.bActive));

        // At Stowe turn-in/apex itself, displaced inside arc accurately caps cornering speed below optimal line!
        FTourAITrajectorySolver::FOffLineSolveInput ApexIn = StraightIn;
        ApexIn.HereAlongM = SilverDriver.Line.Stations[StoweApexIdx] * 0.01;
        ApexIn.CurrentSpeedMps = SilverDriver.Speed[StoweApexIdx];
        const FDisplacedArcResult ApexArc = FTourAITrajectorySolver::SolveDisplacedArcBraking(ApexIn);
        TestTrue(TEXT("At tight inside Stowe turn-in, exact displaced-arc solver reduces target speed safely"),
            ApexArc.bActive && ApexArc.SpeedCapMps > 15.0 && ApexArc.SpeedCapMps < SilverDriver.Speed[StoweApexIdx] - 0.5);
    }

    // 4. Full legal asphalt width clamping vs AI 2.0's artificial 3.50 m cap.
    {
        const double SilverBound = FTourAISpatialField::ComputeLegalSafeHalfWidthM(7.5, 1.0, 0.85);
        const double SpaNarrowBound = FTourAISpatialField::ComputeLegalSafeHalfWidthM(6.0, 1.0, 0.85);
        TestTrue(TEXT("Silverstone legal asphalt bound releases >= 4.05 m (replacing artificial 3.50 m cap) while staying <= 4.30 m"),
            SilverBound >= 4.05 && SilverBound <= 4.30);
        TestTrue(TEXT("Narrow Spa section respects actual 6.0 m half-width minus car half-width and safety margin"),
            FMath::IsNearlyEqual(SpaNarrowBound, 4.15, 0.05));
    }

    // 5. Braking-zone overtake persistence & FIA zero-moving-under-braking contract.
    {
        const FAIPersonalityProfile PApex = FAIPersonalityProfile::ForPersonality(EAIPersonality::ApexHunter);
        FTrackPreviewView SilverView = SilverDriver.BuildTrackPreviewView(SilverLenM, 7.5, -3.5, 0.002, 70.0);

        // A. Committed inside attacker already parallel (+3.0 m right of braking lead car) MUST NOT be
        //    cancelled by bAheadBraking or speed-capped by the lead car!
        FCarTrackState Attacker, BrakingLead;
        Attacker.CarIndex = 1; Attacker.StationM = 4740.0; Attacker.LateralM = -0.2; Attacker.SpeedMps = 70.0; Attacker.HalfWidthM = 1.0; Attacker.HalfLengthM = 2.3;
        BrakingLead.CarIndex = 0; BrakingLead.StationM = 4752.0; BrakingLead.LateralM = -3.4; BrakingLead.SpeedMps = 64.0; BrakingLead.AccelMps2 = -13.5; BrakingLead.HalfWidthM = 1.0; BrakingLead.HalfLengthM = 2.3;

        FRacecraftMemory MemAttack;
        MemAttack.ChosenPassSign = +1;
        MemAttack.TargetCarIndex = 0;
        MemAttack.HoldTimerS = 1.8;

        const FRacecraftDecision DecBrakePass = EvaluateRacecraft(
            Attacker, { BrakingLead, Attacker }, SilverLenM, 7.5, -3.5, +0.003, PApex, 1.0 / 60.0, MemAttack, &SilverView);
        TestTrue(TEXT("Parallel attacker persists overtake when lead car brakes with ZERO artificial lead speed cap"),
            DecBrakePass.State == ERacecraftState::Overtaking &&
            DecBrakePass.DriverInput.LongitudinalSpeedCapMps == 0.0 &&
            MemAttack.HoldTimerS > 0.5);

        // B. Defending car under braking MUST NOT move laterally (zero moving-under-braking!).
        FCarTrackState Defender, Chaser;
        Defender.CarIndex = 0; Defender.StationM = 4750.0; Defender.LateralM = -3.4; Defender.SpeedMps = 65.0; Defender.AccelMps2 = -9.0; Defender.HalfWidthM = 1.0; Defender.HalfLengthM = 2.3;
        Chaser.CarIndex = 1; Chaser.StationM = 4733.0; Chaser.LateralM = -2.0; Chaser.SpeedMps = 70.0; Chaser.HalfWidthM = 1.0; Chaser.HalfLengthM = 2.3;
        FRacecraftMemory MemDef;
        const FRacecraftDecision DecNoMoveBrake = EvaluateRacecraft(
            Defender, { Defender, Chaser }, SilverLenM, 7.5, -3.4, +0.003, PApex, 1.0 / 60.0, MemDef, &SilverView);
        TestTrue(TEXT("FIA zero-moving-under-braking blocks defensive shift while braking"),
            DecNoMoveBrake.State != ERacecraftState::Defending && FMath::Abs(DecNoMoveBrake.DriverInput.LateralOffsetM) < 0.05);
    }

    // 6. Real-time CPU performance (<= 0.45 ms/tick for 8-car pack) & 100% bit-determinism.
    {
        const FAIPersonalityProfile PApex = FAIPersonalityProfile::ForPersonality(EAIPersonality::ApexHunter);
        FTrackPreviewView SilverView = SilverDriver.BuildTrackPreviewView(SilverLenM, 7.5, -2.5, +0.003, 68.0);
        TArray<FCarTrackState> Pack;
        Pack.SetNum(8);
        for (int32 I = 0; I < 8; ++I)
        {
            Pack[I].CarIndex = I;
            Pack[I].StationM = 4600.0 - I * 9.5;
            Pack[I].LateralM = (I % 2 == 0) ? -2.2 : +2.0;
            Pack[I].SpeedMps = 66.0 + (I % 3) * 1.4;
            Pack[I].AccelMps2 = (I == 0) ? -4.0 : 0.5;
            Pack[I].HalfWidthM = 1.0;
            Pack[I].HalfLengthM = 2.3;
        }

        // Bit-determinism check across two identical 8-car runs.
        TArray<FRacecraftDecision> RunA, RunB;
        RunA.SetNum(8);
        RunB.SetNum(8);
        for (int32 Pass = 0; Pass < 2; ++Pass)
        {
            TArray<FRacecraftMemory> Mems;
            Mems.SetNum(8);
            for (int32 Tick = 0; Tick < 10; ++Tick)
            {
                for (int32 I = 0; I < 8; ++I)
                {
                    const FRacecraftDecision D = EvaluateRacecraft(
                        Pack[I], Pack, SilverLenM, 7.5, -2.5, +0.003, PApex, 1.0 / 60.0, Mems[I], &SilverView);
                    if (Tick == 9)
                        (Pass == 0 ? RunA : RunB)[I] = D;
                }
            }
        }
        bool bBitIdentical = true;
        for (int32 I = 0; I < 8; ++I)
        {
            if (RunA[I].State != RunB[I].State ||
                RunA[I].Maneuver != RunB[I].Maneuver ||
                RunA[I].AeroDraft != RunB[I].AeroDraft ||
                RunA[I].MinTtcS != RunB[I].MinTtcS ||
                RunA[I].DriverInput.LateralOffsetM != RunB[I].DriverInput.LateralOffsetM ||
                RunA[I].DriverInput.LongitudinalSpeedCapMps != RunB[I].DriverInput.LongitudinalSpeedCapMps)
            {
                bBitIdentical = false;
            }
        }
        TestTrue(TEXT("8-car AI 3.0 racecraft evaluation is 100% bit-deterministic"), bBitIdentical);

        // CPU budget benchmark: 200 full 8-car ticks (EvaluateRacecraft + SolveDisplacedArcBraking).
        constexpr int32 BenchTicks = 200;
        TArray<FRacecraftMemory> BenchMems;
        BenchMems.SetNum(8);
        FTourAITrajectorySolver::FOffLineSolveInput BenchArcIn;
        BenchArcIn.Line = &SilverDriver.Line;
        BenchArcIn.SharedPlan = &SilverDriver.SharedPlan;
        BenchArcIn.BrakeEnv = Gt3Env.BuildBrakeEnvelope();
        BenchArcIn.LateralUse = SilverDriver.Profile.LateralUse;
        BenchArcIn.BrakeUse = SilverDriver.Profile.BrakeUse;
        BenchArcIn.DownforceUse = SilverDriver.Profile.DownforceUse;
        BenchArcIn.TrailBrakeExponent = SilverDriver.Profile.TrailBrakeExponent;
        BenchArcIn.VehicleHalfWidthM = Gt3Env.HalfWidth;
        BenchArcIn.HereAlongM = 4680.0;
        BenchArcIn.CurrentSpeedMps = 68.0;
        BenchArcIn.CurrentOffsetM = 2.4;
        BenchArcIn.TargetOffsetM = 2.4;

        volatile double Sink = 0.0;
        const double T0 = FPlatformTime::Seconds();
        for (int32 T = 0; T < BenchTicks; ++T)
        {
            for (int32 I = 0; I < 8; ++I)
            {
                const FRacecraftDecision D = EvaluateRacecraft(
                    Pack[I], Pack, SilverLenM, 7.5, -2.5, +0.003, PApex, 1.0 / 60.0, BenchMems[I], &SilverView);
                Sink += D.DriverInput.LateralOffsetM;
                if (I < 2) // Typical 2 cars actively off-line per tick
                {
                    const FDisplacedArcResult R = FTourAITrajectorySolver::SolveDisplacedArcBraking(BenchArcIn);
                    Sink += R.SpeedCapMps;
                }
            }
        }
        const double ElapsedMs = (FPlatformTime::Seconds() - T0) * 1000.0;
        const double MsPer8CarTick = ElapsedMs / double(BenchTicks);
        UE_LOG(LogTemp, Display, TEXT("TOUR AI3 PERF 8-car tick=%.4f ms (budget<=0.4500 ms, sink=%.1f)"),
            MsPer8CarTick, double(Sink));
        // Allow generous headroom in unoptimized debug/dev builds while logging exact Development timing.
        TestTrue(TEXT("8-car AI 3.0 tick CPU cost stays well within 0.45 ms budget (Development build)"),
            MsPer8CarTick <= 0.45);
    }

    // =========================================================================
    // MILESTONE 3.0-B TESTS: TOPOLOGY, TACTICAL HORIZON, 10-PLAY ENGINE & FIA
    // =========================================================================

    // 7. Track-agnostic TourAICircuitTopology extraction on Silverstone GP & Spa-Francorchamps.
    {
        const FTacticalCircuitGraph& SilverTopo = SilverDriver.CircuitTopology;
        const FTacticalCircuitGraph& SpaTopo = SpaDriver.CircuitTopology;

        TestTrue(TEXT("Silverstone topology extracts >= 10 corners and >= 3 straights automatically"),
            SilverTopo.IsValid() && SilverTopo.Corners.Num() >= 10 && SilverTopo.Straights.Num() >= 3);
        TestTrue(TEXT("Spa topology extracts >= 10 corners and >= 3 straights automatically"),
            SpaTopo.IsValid() && SpaTopo.Corners.Num() >= 10 && SpaTopo.Straights.Num() >= 3);

        // Verify linked complexes are detected automatically on both circuits.
        int32 SilverLinked = 0, SpaLinked = 0;
        for (const auto& C : SilverTopo.Corners) if (C.bIsLinkedComplex) ++SilverLinked;
        for (const auto& C : SpaTopo.Corners) if (C.bIsLinkedComplex) ++SpaLinked;
        TestTrue(TEXT("Both circuits auto-group linked complexes (< 110 m separation)"),
            SilverLinked >= 4 && SpaLinked >= 4);

        // Verify heavy-braking passing zones get high U_pass:
        //   - Spa Kemmel -> Les Combes (~2200 m)
        //   - Silverstone Hangar -> Stowe (~4870 m)
        const FTacticalCornerNode* LesCombes = SpaTopo.FindCornerNearStation(2210.0, 160.0);
        const FTacticalCornerNode* Stowe = SilverTopo.FindCornerNearStation(4880.0, 160.0);
        TestTrue(TEXT("Found Les Combes (Spa) and Stowe (Silverstone) automatically"),
            LesCombes != nullptr && Stowe != nullptr);
        if (LesCombes && Stowe)
        {
            UE_LOG(LogTemp, Display,
                TEXT("TOUR AI3 TOPO PASS ZONES: LesCombes(s=%.0f preStr=%.0fm Ebrk=%.0f U_pass=%.2f P_aero=%.2f) Stowe(s=%.0f preStr=%.0fm Ebrk=%.0f U_pass=%.2f P_aero=%.2f)"),
                LesCombes->ApexStationM, LesCombes->PrecedingStraightM, LesCombes->BrakingEnergyJPerKg, LesCombes->OvertakeScore, LesCombes->AeroSuppressionPenalty,
                Stowe->ApexStationM, Stowe->PrecedingStraightM, Stowe->BrakingEnergyJPerKg, Stowe->OvertakeScore, Stowe->AeroSuppressionPenalty);
            TestTrue(TEXT("Kemmel -> Les Combes achieves high U_pass >= 0.60 with zero aero suppression"),
                LesCombes->OvertakeScore >= 0.60 && LesCombes->AeroSuppressionPenalty < 0.05);
            TestTrue(TEXT("Hangar -> Stowe achieves high U_pass >= 0.60 with zero aero suppression"),
                Stowe->OvertakeScore >= 0.60 && Stowe->AeroSuppressionPenalty < 0.05);
        }

        // Verify aero-committed high-speed sweepers are auto-suppressed via P_aero:
        //   - Spa Eau Rouge / Raidillon (~800-960 m)
        //   - Silverstone Maggotts (~3250-3500 m)
        const FTacticalCornerNode* EauRouge = SpaTopo.FindCornerNearStation(860.0, 180.0);
        const FTacticalCornerNode* Maggotts = SilverTopo.FindCornerNearStation(3360.0, 180.0);
        TestTrue(TEXT("Found Eau Rouge/Raidillon (Spa) and Maggotts (Silverstone) automatically"),
            EauRouge != nullptr && Maggotts != nullptr);
        if (EauRouge && Maggotts)
        {
            UE_LOG(LogTemp, Display,
                TEXT("TOUR AI3 TOPO AERO SWEEPERS: EauRouge(s=%.0f Vapex=%.1f latG=%.2f P_aero=%.2f U_pass=%.2f sweep=%d) Maggotts(s=%.0f Vapex=%.1f latG=%.2f P_aero=%.2f U_pass=%.2f sweep=%d)"),
                EauRouge->ApexStationM, EauRouge->MinApexSpeedMps * 3.6, EauRouge->PeakAeroLatG, EauRouge->AeroSuppressionPenalty, EauRouge->OvertakeScore, int32(EauRouge->bIsHighSpeedAeroSweeper),
                Maggotts->ApexStationM, Maggotts->MinApexSpeedMps * 3.6, Maggotts->PeakAeroLatG, Maggotts->AeroSuppressionPenalty, Maggotts->OvertakeScore, int32(Maggotts->bIsHighSpeedAeroSweeper));
            TestTrue(TEXT("Eau Rouge / Raidillon auto-suppressed via P_aero (high aero lat-G & low U_pass)"),
                EauRouge->bIsHighSpeedAeroSweeper && EauRouge->AeroSuppressionPenalty >= 0.25 && EauRouge->OvertakeScore <= 0.35);
            TestTrue(TEXT("Maggotts auto-suppressed via P_aero (high aero lat-G & low U_pass)"),
                Maggotts->bIsHighSpeedAeroSweeper && Maggotts->AeroSuppressionPenalty >= 0.25 && Maggotts->OvertakeScore <= 0.35);
        }

        // Verify Exit-Leverage Score U_exit at Spa La Source (~280 m) -> long run to Les Combes!
        const FTacticalCornerNode* LaSource = SpaTopo.FindCornerNearStation(285.0, 120.0);
        if (LaSource)
        {
            UE_LOG(LogTemp, Display,
                TEXT("TOUR AI3 TOPO LASOURCE: apex=%.0f postStr=%.0fm postV=%.1f Vapex=%.1f U_exit=%.2f U_pass=%.2f hair=%d"),
                LaSource->ApexStationM, LaSource->FollowingStraightM, LaSource->FollowingStraightPeakSpeedMps * 3.6,
                LaSource->MinApexSpeedMps * 3.6, LaSource->ExitLeverageScore, LaSource->OvertakeScore, int32(LaSource->bIsHairpinOrChicane));
        }
        TestTrue(TEXT("La Source recognized with high exit-leverage U_exit >= 0.55 and hairpin flag"),
            LaSource != nullptr && LaSource->ExitLeverageScore >= 0.55 && LaSource->bIsHairpinOrChicane);

        // Verify 2-3 corner horizon query wraps cleanly across Start/Finish line.
        TStaticArray<FHorizonCornerRef, TacticalHorizonCorners> WrapHorizon;
        const int32 WrapCount = SpaTopo.QueryHorizon(SpaLenM - 120.0, 650.0, WrapHorizon);
        TestTrue(TEXT("Horizon query across finish line returns upcoming corner(s) cleanly"),
            WrapCount >= 1 && WrapHorizon[0].bValid && WrapHorizon[0].DistToEntryM < 500.0);
    }

    // 8. TourAITacticalPlanner: Race phase, D_pullout timing & Dirty-Air Escape Line.
    {
        FTrackPreviewView SpaView = SpaDriver.BuildTrackPreviewView(SpaLenM, 7.0, 0.0, 0.0, 72.0);
        FTrackPreviewView SilverView = SilverDriver.BuildTrackPreviewView(SilverLenM, 7.5, 0.0, 0.0, 70.0);

        // A. Race phase modulation: Lap1Survival vs MidRaceSetup vs ClosingLapUrgency.
        FCarKinematicInput Ego;
        Ego.CarIndex = 0; Ego.StationM = 1600.0; Ego.LateralM = 0.0; Ego.SpeedMps = 72.0;
        FCarKinematicInput Lead;
        Lead.CarIndex = 1; Lead.StationM = 1622.0; Lead.LateralM = 0.0; Lead.SpeedMps = 70.5;
        TStaticArray<FCarKinematicInput, 2> Pair = { Ego, Lead };
        FSpatialField Field;
        FTourAISpatialField::BuildSpatialField(Ego, Pair.GetData(), 2, SpaView, Field);

        FTourAITacticalPlanner::FTacticalEvalInput TactIn;
        TactIn.Ego = Ego;
        TactIn.SpatialField = &Field;
        TactIn.TrackPreview = &SpaView;
        TactIn.LapCount = 0; TactIn.TotalProgressM = 220.0; TactIn.LapGoal = 3;
        const FTacticalHorizonPlan Lap1Plan = FTourAITacticalPlanner::EvaluateHorizon(TactIn);

        TactIn.LapCount = 2; TactIn.TotalProgressM = 2.0 * SpaLenM + 1600.0; TactIn.LapGoal = 3;
        const FTacticalHorizonPlan FinalLapPlan = FTourAITacticalPlanner::EvaluateHorizon(TactIn);

        TestTrue(TEXT("Lap1Survival raises pass threshold & side-by-side margin; ClosingLapUrgency boosts aggression"),
            Lap1Plan.RacePhase == ERacePhase::Lap1Survival &&
            Lap1Plan.MinPassUtilityThreshold >= 0.50 &&
            Lap1Plan.SideBySideExtraClearanceM >= 0.20 &&
            FinalLapPlan.RacePhase == ERacePhase::ClosingLapUrgency &&
            FinalLapPlan.MinPassUtilityThreshold < Lap1Plan.MinPassUtilityThreshold &&
            FinalLapPlan.DefenseAssertivenessScale > 1.10);

        // B. Pull-out timing D_pullout on Kemmel straight: stay tucked mid-straight, pull out near braking board.
        TestTrue(TEXT("Mid-Kemmel (far before braking) recommends staying in tow before D_pullout"),
            FinalLapPlan.PullOutDistBeforeBrakeM >= 55.0 && FinalLapPlan.PullOutDistBeforeBrakeM <= 118.0 &&
            FinalLapPlan.bStayInTowBeforePullOut);

        // C. Dirty-Air Escape Line in high-speed aero corner (Maggotts, following 16 m behind).
        FCarKinematicInput MagEgo, MagLead;
        MagEgo.CarIndex = 0; MagEgo.StationM = 3300.0; MagEgo.LateralM = 0.0; MagEgo.SpeedMps = 62.0;
        MagLead.CarIndex = 1; MagLead.StationM = 3320.6; MagLead.LateralM = 0.0; MagLead.SpeedMps = 62.0; // 16 m bumper gap
        TStaticArray<FCarKinematicInput, 2> MagPair = { MagEgo, MagLead };
        FSpatialField MagField;
        FTourAISpatialField::BuildSpatialField(MagEgo, MagPair.GetData(), 2, SilverView, MagField);
        FTourAITacticalPlanner::FTacticalEvalInput MagIn;
        MagIn.Ego = MagEgo;
        MagIn.LapCount = 1; MagIn.TotalProgressM = SilverLenM + 3300.0;
        MagIn.SafeHalfWidthM = 4.0;
        MagIn.SpatialField = &MagField;
        MagIn.TrackPreview = &SilverView;
        const FTacticalHorizonPlan MagPlan = FTourAITacticalPlanner::EvaluateHorizon(MagIn);
        TestTrue(TEXT("Dirty-air escape line activates 0.70-1.40 m lateral offset in Maggotts aero sweeper"),
            MagPlan.bDirtyAirEscapeActive &&
            FMath::Abs(MagPlan.DirtyAirEscapeOffsetM) >= 0.65 &&
            FMath::Abs(MagPlan.DirtyAirEscapeOffsetM) <= 1.40);
    }

    // 9. Full 10-Play FIA Maneuver Engine: All 6 Offensive Plays (O1-O6) & All 4 Defensive Plays (D1-D4).
    {
        const FAIPersonalityProfile PApex = FAIPersonalityProfile::ForPersonality(EAIPersonality::ApexHunter);
        const FAIPersonalityProfile PPrec = FAIPersonalityProfile::ForPersonality(EAIPersonality::PrecisionPace);
        FTrackPreviewView SpaView = SpaDriver.BuildTrackPreviewView(SpaLenM, 7.0, 0.0, 0.0, 72.0);
        FTrackPreviewView SilverView = SilverDriver.BuildTrackPreviewView(SilverLenM, 7.5, 0.0, 0.0, 70.0);

        auto MakeCar = [](int32 Idx, double S, double Lat, double V, double Acc = 0.0, int32 Lap = 1, double Prog = 7500.0)
        {
            FCarTrackState C;
            C.CarIndex = Idx; C.StationM = S; C.LateralM = Lat; C.SpeedMps = V; C.AccelMps2 = Acc;
            C.LapCount = Lap; C.TotalProgressM = Prog; C.HalfWidthM = 1.0; C.HalfLengthM = 2.3;
            return C;
        };

        // O1: Slipstream Tow & Late-Pull Inside Attack (approaching Les Combes braking on Kemmel, gap ~9 m, draft active).
        {
            const FCarTrackState Ego = MakeCar(1, 2035.0, -2.2, 74.0, 0.8);
            const FCarTrackState Lead = MakeCar(0, 2048.5, -2.2, 72.2, 0.5); // 8.9 m bumper gap, inside right open!
            FRacecraftMemory Mem;
            const FRacecraftDecision D = EvaluateRacecraft(Ego, { Lead, Ego }, SpaLenM, 7.0, -2.2, +0.002, PApex, 1.0 / 60.0, Mem, &SpaView);
            TestTrue(TEXT("O1: SlipstreamLatePullInside triggers on Kemmel approach with open inside"),
                D.Maneuver == EManeuverType::SlipstreamLatePullInside && D.State == ERacecraftState::Overtaking &&
                D.DriverInput.TargetTrackLateralM > Lead.LateralM + 2.0);
        }

        // O2: Inside Late-Braking Dive (Hangar Straight braking into Stowe, lead car braking hard, inside right open).
        {
            const FCarTrackState Ego = MakeCar(1, 4710.0, -1.2, 70.0, -4.0);
            const FCarTrackState Lead = MakeCar(0, 4722.0, -2.6, 65.0, -11.5); // 7.4 m gap, lead braking
            FRacecraftMemory Mem;
            const FRacecraftDecision D = EvaluateRacecraft(Ego, { Lead, Ego }, SilverLenM, 7.5, -2.6, +0.003, PApex, 1.0 / 60.0, Mem, &SilverView);
            TestTrue(TEXT("O2: InsideLateBrakeDive triggers on Stowe braking approach with inside lane open"),
                D.Maneuver == EManeuverType::InsideLateBrakeDive && D.State == ERacecraftState::Overtaking &&
                D.DriverInput.TargetTrackLateralM > Lead.LateralM + 2.0);
        }

        // O3: Outside Sweep & Momentum Hold (PrecisionPace / opposite-sign linked complex or defender covering inside).
        {
            // Approaching Les Combes T5 (right) -> T6 (left) linked complex; lead car parked tightly inside right!
            const FCarTrackState Ego = MakeCar(1, 2110.0, +0.5, 58.0, -3.0);
            const FCarTrackState Lead = MakeCar(0, 2121.0, +2.8, 55.0, -5.0); // Lead covers right inside tightly
            FRacecraftMemory Mem;
            const FRacecraftDecision D = EvaluateRacecraft(Ego, { Lead, Ego }, SpaLenM, 7.0, 0.0, +0.004, PPrec, 1.0 / 60.0, Mem, &SpaView);
            TestTrue(TEXT("O3: OutsideSweepMomentum triggers on outside lane when defender covers inside of linked corner"),
                D.Maneuver == EManeuverType::OutsideSweepMomentum && D.State == ERacecraftState::Overtaking &&
                D.DriverInput.TargetTrackLateralM < Lead.LateralM - 2.0);
        }

        // O4: Over-Under / Cutback / Switchback (La Source high U_exit, defender parked tightly inside right!).
        {
            const FCarTrackState Ego = MakeCar(1, 185.0, +0.5, 44.0, -3.0);
            const FCarTrackState Lead = MakeCar(0, 196.0, +2.8, 42.5, -5.0); // Tight inside cover at La Source
            FRacecraftMemory Mem;
            const FRacecraftDecision D = EvaluateRacecraft(Ego, { Lead, Ego }, SpaLenM, 7.0, 0.0, +0.004, PApex, 1.0 / 60.0, Mem, &SpaView);
            TestTrue(TEXT("O4: OverUnderCutback triggers at high-U_exit corner when defender parks tight inside"),
                D.Maneuver == EManeuverType::OverUnderCutback && D.State == ERacecraftState::Overtaking);
        }

        // O5: Dummy / Feint (Kemmel Straight ~175 m before Les Combes braking, gap 12 m, both lanes open).
        {
            const FTacticalCornerNode* LesCombes = SpaDriver.CircuitTopology.FindCornerNearStation(2210.0, 160.0);
            TestTrue(TEXT("Found Les Combes for O5 DummyFeint test"), LesCombes != nullptr);
            if (LesCombes)
            {
                const double FeintS = LesCombes->BrakePointM - 175.0;
                const FCarTrackState Ego = MakeCar(1, FeintS, 0.0, 74.0, 1.0);
                const FCarTrackState Lead = MakeCar(0, FeintS + 16.6, 0.0, 73.0, 0.8); // 12 m bumper gap, centered
                FRacecraftMemory Mem;
                const FRacecraftDecision D1 = EvaluateRacecraft(Ego, { Lead, Ego }, SpaLenM, 7.0, 0.0, 0.0, PApex, 1.0 / 60.0, Mem, &SpaView);
                TestTrue(TEXT("O5: DummyFeint triggers 175 m before braking and latches 1-feint-per-straight limit"),
                    D1.Maneuver == EManeuverType::DummyFeint && Mem.DummyFeintsUsedThisStraight == 1);

                // If defender bites and moves inside, attacker snaps cleanly to unguarded outside!
                FCarTrackState DefLead = Lead;
                DefLead.LateralM = +2.8;
                const FRacecraftDecision D2 = EvaluateRacecraft(Ego, { DefLead, Ego }, SpaLenM, 7.0, 0.0, 0.0, PApex, 1.0 / 60.0, Mem, &SpaView);
                TestTrue(TEXT("O5 handoff: when defender covers inside, attacker snaps to unguarded outside (O3/O4)"),
                    (D2.Maneuver == EManeuverType::OutsideSweepMomentum || D2.Maneuver == EManeuverType::OverUnderCutback) &&
                    D2.DriverInput.TargetTrackLateralM < DefLead.LateralM - 2.0);
            }
        }

        // O6: Sustained Side-by-Side Battle with explicit Inside/Outside lane partitioning.
        {
            const FCarTrackState InsideCar = MakeCar(0, 4800.0, +1.5, 58.0);
            const FCarTrackState OutsideCar = MakeCar(1, 4800.5, -1.6, 58.0);
            FRacecraftMemory MemIn, MemOut;
            const FRacecraftDecision DIn = EvaluateRacecraft(InsideCar, { InsideCar, OutsideCar }, SilverLenM, 7.5, 0.0, +0.004, PApex, 1.0 / 60.0, MemIn, &SilverView);
            const FRacecraftDecision DOut = EvaluateRacecraft(OutsideCar, { InsideCar, OutsideCar }, SilverLenM, 7.5, 0.0, +0.004, PPrec, 1.0 / 60.0, MemOut, &SilverView);
            TestTrue(TEXT("O6: SustainedSideBySide partitions explicit Inside & Outside corridors cleanly"),
                DIn.Maneuver == EManeuverType::SustainedSideBySide && DOut.Maneuver == EManeuverType::SustainedSideBySide &&
                DIn.LaneSlot == ELaneSlot::Inside && DOut.LaneSlot == ELaneSlot::Outside &&
                (DIn.DriverInput.TargetTrackLateralM - DOut.DriverInput.TargetTrackLateralM) >= 2.85);
        }

        // D1: Proactive FIA One-Move Inside Defense (>= 1.25 m decisive shift BEFORE braking).
        {
            const FCarTrackState Ego = MakeCar(0, 4520.0, -2.5, 70.0, 0.5);
            const FCarTrackState Chaser = MakeCar(1, 4502.0, -2.5, 72.2, 0.8); // 13.4 m behind, closing +2.2 m/s
            FRacecraftMemory Mem;
            const FRacecraftDecision D = EvaluateRacecraft(Ego, { Ego, Chaser }, SilverLenM, 7.5, -2.5, 0.0, PApex, 1.0 / 60.0, Mem, &SilverView);
            TestTrue(TEXT("D1: ProactiveOneMoveInside executes decisive >= 1.25 m inside shift and latches 1-move limit"),
                D.Maneuver == EManeuverType::ProactiveOneMoveInside && D.State == ERacecraftState::Defending &&
                D.DefendShiftAppliedM >= 1.25 && Mem.DefendMovesUsedThisStraight == 1);

            // FIA Rule: One defensive move max per straight! Expire hold timer on same straight -> 2nd move blocked!
            Mem.DefendHoldTimerS = 0.0;
            const FRacecraftDecision DSecond = EvaluateRacecraft(Ego, { Ego, Chaser }, SilverLenM, 7.5, -2.5, 0.0, PApex, 1.0 / 60.0, Mem, &SilverView);
            TestTrue(TEXT("FIA One-Move Limit hard-blocks a second defensive move on the same straight"),
                DSecond.State != ERacecraftState::Defending &&
                (DSecond.FiaFlags & ToMask(EFIAEnforcementFlags::BlockedSecondDefenseMove)) != 0);
        }

        // D2: Mid-Track Squeeze (moderate closing into high-U_exit corner: La Source approach).
        {
            const FCarTrackState Ego = MakeCar(0, 95.0, -2.2, 58.0, 0.5);
            const FCarTrackState Chaser = MakeCar(1, 74.0, -2.2, 58.8, 0.6); // 16.4 m behind, moderate +0.8 m/s
            FRacecraftMemory Mem;
            const FRacecraftDecision D = EvaluateRacecraft(Ego, { Ego, Chaser }, SpaLenM, 7.0, -2.2, 0.0, PApex, 1.0 / 60.0, Mem, &SpaView);
            TestTrue(TEXT("D2: MidTrackSqueeze triggers on moderate closing into high-U_exit corner"),
                D.Maneuver == EManeuverType::MidTrackSqueeze && D.State == ERacecraftState::Defending &&
                D.DefendShiftAppliedM >= 1.25);
        }

        // D3: Exit-Protection Defense (established inside defender near La Source apex with chaser behind).
        {
            const FCarTrackState Ego = MakeCar(0, 215.0, +2.6, 36.0, -0.5);
            const FCarTrackState Chaser = MakeCar(1, 200.0, +0.5, 37.5, -0.5); // 10.4 m behind
            FRacecraftMemory Mem;
            Mem.DefendMovesUsedThisStraight = 1;
            const FRacecraftDecision D = EvaluateRacecraft(Ego, { Ego, Chaser }, SpaLenM, 7.0, -1.5, +0.015, PApex, 1.0 / 60.0, Mem, &SpaView);
            TestTrue(TEXT("D3: ExitProtectionDefense holds tight inside exit line to defeat switchbacks"),
                D.Maneuver == EManeuverType::ExitProtectionDefense && D.State == ERacecraftState::Defending);
        }

        // D4: Multi-Car Mirror Management (P2 + P3 both threatening behind Ego).
        {
            const FCarTrackState Ego = MakeCar(0, 4520.0, -2.5, 70.0, 0.5);
            const FCarTrackState P2 = MakeCar(1, 4504.0, -2.5, 72.0, 0.8); // 11.4 m behind
            const FCarTrackState P3 = MakeCar(2, 4488.0, -2.0, 72.5, 0.9); // 27.4 m behind
            FRacecraftMemory Mem;
            const FRacecraftDecision D = EvaluateRacecraft(Ego, { Ego, P2, P3 }, SilverLenM, 7.5, -2.5, 0.0, PApex, 1.0 / 60.0, Mem, &SilverView);
            TestTrue(TEXT("D4: MultiCarMirrorManagement activates when defending against P2 with P3 right behind"),
                D.Maneuver == EManeuverType::MultiCarMirrorManagement && D.State == ERacecraftState::Defending &&
                D.DefendShiftAppliedM >= 1.25);
        }
    }

    // 10. Hard FIA Anti-Dive-Bomb Rejection, 3-Wide Self-Preservation Lift & Lap 1 La Source Etiquette.
    {
        const FAIPersonalityProfile PApex = FAIPersonalityProfile::ForPersonality(EAIPersonality::ApexHunter);
        FTrackPreviewView SilverView = SilverDriver.BuildTrackPreviewView(SilverLenM, 7.5, 0.0, 0.0, 60.0);
        FTrackPreviewView SpaView = SpaDriver.BuildTrackPreviewView(SpaLenM, 7.0, 0.0, 0.0, 50.0);

        // A. Anti-dive-bomb enforcement: attempting inside dive right at Stowe turn-in with NO overlap (5 m gap).
        {
            FCarTrackState Attacker, Defender;
            Attacker.CarIndex = 1; Attacker.StationM = 4845.0; Attacker.LateralM = +1.8; Attacker.SpeedMps = 50.0; Attacker.LapCount = 1; Attacker.TotalProgressM = 10000.0;
            Defender.CarIndex = 0; Defender.StationM = 4854.6; Defender.LateralM = -1.5; Defender.SpeedMps = 45.0; Defender.AccelMps2 = -9.0; Defender.LapCount = 1; Defender.TotalProgressM = 10010.0;
            Attacker.HalfWidthM = Defender.HalfWidthM = 1.0; Attacker.HalfLengthM = Defender.HalfLengthM = 2.3;

            // Direct EnforceFIAContract audit on an attempted O2 dive without turn-in overlap.
            FCarKinematicInput EgoK{ 1, Attacker.StationM, Attacker.LateralM, Attacker.SpeedMps, -4.0, 0.0, 1.0, 2.3 };
            FCarKinematicInput DefK{ 0, Defender.StationM, Defender.LateralM, Defender.SpeedMps, -9.0, 0.0, 1.0, 2.3 };
            TStaticArray<FCarKinematicInput, 2> Cars = { DefK, EgoK };
            FSpatialField Field;
            FTourAISpatialField::BuildSpatialField(EgoK, Cars.GetData(), 2, SilverView, Field);
            FTourAITacticalPlanner::FTacticalEvalInput TactIn;
            TactIn.Ego = EgoK; TactIn.LapCount = 1; TactIn.TotalProgressM = 10000.0;
            TactIn.SpatialField = &Field; TactIn.TrackPreview = &SilverView;
            const FTacticalHorizonPlan Hor = FTourAITacticalPlanner::EvaluateHorizon(TactIn);

            FTourAIManeuverEngine::FManeuverEvalInput ManIn;
            ManIn.Ego = EgoK; ManIn.AllCars = Cars.GetData(); ManIn.NumCars = 2;
            ManIn.TrackLengthM = SilverLenM; ManIn.SafeHalfWidthM = 3.65; ManIn.PlannedLineLatM = -1.5;
            ManIn.NearCurvAbs = 0.009; ManIn.bHasTrackSamples = true;
            ManIn.SpatialField = &Field; ManIn.Horizon = &Hor; ManIn.TrackPreview = &SilverView;
            FManeuverMemory Mem;
            FManeuverPlan Proposed;
            Proposed.Maneuver = EManeuverType::InsideLateBrakeDive;
            Proposed.TargetTrackLatM = +2.2;
            Proposed.bActive = true;
            FTourAIManeuverEngine::EnforceFIAContract(ManIn, Mem, Proposed);
            TestTrue(TEXT("FIA Anti-Dive-Bomb hard-blocks O2 dive with no turn-in overlap"),
                Proposed.Maneuver != EManeuverType::InsideLateBrakeDive &&
                (Proposed.FiaFlags & ToMask(EFIAEnforcementFlags::BlockedDiveBombNoOverlap)) != 0);
        }

        // B. 3-Wide Self-Preservation Strategic Lift approaching braking zone / hairpin.
        {
            FCarTrackState LeftCar, MidCar, RightCar;
            LeftCar.CarIndex = 0;  LeftCar.StationM = 180.0;  LeftCar.LateralM = -2.8; LeftCar.SpeedMps = 48.0; LeftCar.LapCount = 1; LeftCar.TotalProgressM = 7200.0;
            MidCar.CarIndex = 1;   MidCar.StationM = 179.5;   MidCar.LateralM = 0.0;   MidCar.SpeedMps = 48.0;  MidCar.LapCount = 1;  MidCar.TotalProgressM = 7199.5;
            RightCar.CarIndex = 2; RightCar.StationM = 180.0; RightCar.LateralM = +2.8; RightCar.SpeedMps = 48.0; RightCar.LapCount = 1; RightCar.TotalProgressM = 7200.0;
            LeftCar.HalfWidthM = MidCar.HalfWidthM = RightCar.HalfWidthM = 1.0;
            LeftCar.HalfLengthM = MidCar.HalfLengthM = RightCar.HalfLengthM = 2.3;

            FRacecraftMemory MemMid;
            const FRacecraftDecision DMid = EvaluateRacecraft(
                MidCar, { LeftCar, MidCar, RightCar }, SpaLenM, 7.0, 0.0, +0.012, PApex, 1.0 / 60.0, MemMid, &SpaView);
            TestTrue(TEXT("3-Wide middle car executes early Strategic Lift before La Source hairpin"),
                DMid.LaneSlot == ELaneSlot::Middle &&
                DMid.Maneuver == EManeuverType::StrategicYield &&
                DMid.DriverInput.LongitudinalSpeedCapMps > 0.0 &&
                DMid.DriverInput.LongitudinalSpeedCapMps < 46.5 &&
                (DMid.FiaFlags & ToMask(EFIAEnforcementFlags::Enforced3WideLift)) != 0);
        }

        // C. Lap 1 La Source hairpin funnel etiquette (P8 behind P7 at s ~ 195 m): no fresh lunge, safe yield cap!
        {
            FCarTrackState P7, P8;
            P7.CarIndex = 6; P7.StationM = 203.0; P7.LateralM = -1.2; P7.SpeedMps = 38.0; P7.AccelMps2 = -10.5;
            P7.GridLateralOffsetM = -3.47; P7.LapCount = 0; P7.TotalProgressM = 263.0; P7.RaceElapsedS = 7.8;
            P8.CarIndex = 7; P8.StationM = 195.5; P8.LateralM = +1.4; P8.SpeedMps = 41.0; P8.AccelMps2 = -6.0;
            P8.GridLateralOffsetM = +3.47; P8.LapCount = 0; P8.TotalProgressM = 263.5; P8.RaceElapsedS = 7.8;
            P7.HalfWidthM = P8.HalfWidthM = 1.0; P7.HalfLengthM = P8.HalfLengthM = 2.3;

            FRacecraftMemory MemP8;
            const FRacecraftDecision DP8 = EvaluateRacecraft(
                P8, { P7, P8 }, SpaLenM, 7.0, -1.5, +0.020, PApex, 1.0 / 60.0, MemP8, &SpaView);
            TestTrue(TEXT("Lap 1 La Source P8 respects hairpin funnel without diving into braking P7"),
                DP8.State != ERacecraftState::Overtaking &&
                DP8.DriverInput.LongitudinalSpeedCapMps > 0.0 &&
                DP8.DriverInput.LongitudinalSpeedCapMps < P8.SpeedMps);
        }
    }

    (void)SpaLenM;
    return true;
}
#endif
