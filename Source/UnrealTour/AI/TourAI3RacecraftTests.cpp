#if WITH_DEV_AUTOMATION_TESTS
#include "TourAIRacecraftTypes.h"
#include "TourAISpatialField.h"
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

    (void)SpaLenM;
    return true;
}
#endif
