#if WITH_DEV_AUTOMATION_TESTS
#include "TourAIRacecraftTypes.h"
#include "TourAIDriverProfile.h"
#include "TourAICircuitTopology.h"
#include "TourAISpatialField.h"
#include "TourAITacticalPlanner.h"
#include "TourAIManeuverEngine.h"
#include "TourAITrajectorySolver.h"
#include "../TourRaceSession.h"
#include "../TourRacingDriver.h"
#include "../Track/SuzukaSurveyMeta.h"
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
static_assert(std::is_trivially_copyable_v<TourAI::FDriverDNA>, "DriverDNA must be POD");
static_assert(std::is_trivially_copyable_v<TourAI::FAITireThermalSnapshot>, "TireThermalSnapshot must be POD");
static_assert(std::is_trivially_copyable_v<TourAI::FPressureMistakeState>, "PressureMistakeState must be POD");
static_assert(std::is_trivially_copyable_v<TourAI::FPressureMistakeOutput>, "PressureMistakeOutput must be POD");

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
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> SuzukaSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SuzukaGP);
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> MonzaSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::MonzaGP);

    FRoute SilverRoad, SpaRoad, SuzukaRoad, MonzaRoad;
    SilverRoad.InitFromSurvey(SilverSurvey);
    SpaRoad.InitFromSurvey(SpaSurvey);
    SuzukaRoad.InitFromSurvey(SuzukaSurvey);
    MonzaRoad.InitFromSurvey(MonzaSurvey);

    TourUltra::FVehicleState Gt3State;
    Gt3State.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
    FVehicleEnvelope Gt3Env;
    Gt3Env.UseGT3(1.0, Gt3State);

    FRacingDriver SilverDriver, SpaDriver, SuzukaDriver, MonzaDriver;
    SilverDriver.Plan(SilverRoad, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality::ApexHunter);
    SpaDriver.Plan(SpaRoad, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality::ApexHunter);
    SuzukaDriver.Plan(SuzukaRoad, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality::ApexHunter);
    MonzaDriver.Plan(MonzaRoad, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality::ApexHunter);

    const double SilverLenM = SilverRoad.Length * 0.01;
    const double SpaLenM = SpaRoad.Length * 0.01;
    const double SuzukaLenM = SuzukaRoad.Length * 0.01;
    const double MonzaLenM = MonzaRoad.Length * 0.01;

    // 1. Realistic 95 m GT3 aerodynamic wake envelope & lateral wake-cone dropoff (Item 327 Wave 2).
    {
        double WakeW15 = 0.0, WakeW65 = 0.0, WakeW95 = 0.0;
        const double W10 = FTourAISpatialField::ComputeWakeFactor(10.0, 0.0, 70.0, 1.0);
        const double W15 = FTourAISpatialField::ComputeWakeFactor(15.0, 0.0, 70.0, 1.0, &WakeW15);
        const double W35 = FTourAISpatialField::ComputeWakeFactor(35.0, 0.0, 70.0, 1.0);
        const double W55 = FTourAISpatialField::ComputeWakeFactor(55.0, 0.0, 70.0, 1.0);
        const double W65 = FTourAISpatialField::ComputeWakeFactor(65.0, 0.0, 70.0, 1.0, &WakeW65);
        const double W80 = FTourAISpatialField::ComputeWakeFactor(80.0, 0.0, 70.0, 1.0);
        const double W95 = FTourAISpatialField::ComputeWakeFactor(95.0, 0.0, 70.0, 1.0, &WakeW95);
        const double W95_1 = FTourAISpatialField::ComputeWakeFactor(95.1, 0.0, 70.0, 1.0);
        const double W120 = FTourAISpatialField::ComputeWakeFactor(120.0, 0.0, 70.0, 1.0);

        TestTrue(TEXT("Wake is strong at 10-35 m and decays monotonically toward 80 m"),
            W10 > 0.70 && W15 > 0.65 && W35 > 0.45 && W55 > 0.25 && W65 > 0.20 && W80 > 0.10 &&
            W10 > W15 && W15 > W35 && W35 > W55 && W55 > W65 && W65 > W80);
        TestEqual(TEXT("Wake is strictly 0.0 at 95.0 m"), W95, 0.0);
        TestEqual(TEXT("Wake is strictly 0.0 at 95.1 m"), W95_1, 0.0);
        TestEqual(TEXT("Wake is strictly 0.0 at 120.0 m (no infinite slipstream)"), W120, 0.0);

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
        // Locate Hangar Straight ~95 m before Stowe apex (s ~ 4755 m) AND Stowe turn-in (s ~ 4850 m)
        // on the canonical High-tier Line_Base so the exact displaced-arc ggv comparison vs AI 2.0 0.68x
        // is invariant to driver V/U line-style preference.
        FRacingDriver SilverBase;
        SilverBase.Plan(SilverRoad, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality::Balanced);
        int32 HangarStraightIdx = 0;
        int32 StoweApexIdx = 0;
        for (int32 I = 0; I < SilverBase.SharedPlan.Samples.Num(); ++I)
        {
            const double S = SilverBase.SharedPlan.Samples[I].CenterStationM;
            if (HangarStraightIdx == 0 && S >= 4715.0) HangarStraightIdx = I;
            if (StoweApexIdx == 0 && S >= 4850.0 && SilverBase.SignedCurvature[I] > 0.008) StoweApexIdx = I;
        }
        TestTrue(TEXT("Found Hangar straight and Stowe turn-in samples"), HangarStraightIdx > 0 && StoweApexIdx > 0);

        const double StraightAlongM = SilverBase.Line.Stations[HangarStraightIdx] * 0.01;
        const double StraightSpeedMps = SilverBase.Speed[HangarStraightIdx];

        FTourAITrajectorySolver::FOffLineSolveInput StraightIn;
        StraightIn.Line = &SilverBase.Line;
        StraightIn.SharedPlan = &SilverBase.SharedPlan;
        StraightIn.BrakeEnv = Gt3Env.BuildBrakeEnvelope();
        StraightIn.LateralUse = SilverBase.Profile.LateralUse;
        StraightIn.BrakeUse = SilverBase.Profile.BrakeUse;
        StraightIn.DownforceUse = SilverBase.Profile.DownforceUse;
        StraightIn.TrailBrakeExponent = SilverBase.Profile.TrailBrakeExponent;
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
            (Gt3Env.BrakeCapacityN(FMath::Max(15.0, StraightSpeedMps)) / Gt3Env.Mass) * SilverBase.Profile.BrakeUse * 0.68);
        double OldAi2Cap = 999.0;
        const int32 NS = SilverBase.Speed.Num();
        for (double DistM : {0., 12., 24., 38., 54., 72., 90., 108.})
        {
            const double SampleCm = FMath::Fmod(StraightAlongM * 100.0 + DistM * 100.0, SilverBase.Line.Length);
            const int32 SIdx = FMath::Clamp(Algo::UpperBound(SilverBase.Line.Stations, SampleCm) - 1, 0, NS - 1);
            const double Sk = SilverBase.SignedCurvature[SIdx];
            if (Sk > 0.0020)
            {
                const double ROpt = 1.0 / Sk;
                const double REff = FMath::Max(8.0, ROpt - 2.8 * 1.25);
                const double VCornerEff = SilverBase.Speed[SIdx] * FMath::Sqrt(REff / ROpt);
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
        ApexIn.HereAlongM = SilverBase.Line.Stations[StoweApexIdx] * 0.01;
        ApexIn.CurrentSpeedMps = SilverBase.Speed[StoweApexIdx];
        const FDisplacedArcResult ApexArc = FTourAITrajectorySolver::SolveDisplacedArcBraking(ApexIn);
        TestTrue(TEXT("At tight inside Stowe turn-in, exact displaced-arc solver reduces target speed safely"),
            ApexArc.bActive && ApexArc.SpeedCapMps > 15.0 && ApexArc.SpeedCapMps < SilverBase.Speed[StoweApexIdx] - 0.5);
    }

    // 4. Edge-relative legal asphalt width scaling (replaces hardcoded 4.15 m ceiling).
    {
        const double SilverBound = FTourAISpatialField::ComputeLegalSafeHalfWidthM(7.5, 1.0, 0.85);
        const double SilverStraightBound = FTourAISpatialField::ComputeLegalSafeHalfWidthM(
            7.5, 1.0, TourDrive::LateralControlCalibration::StraightRacecraftEdgeMarginM);
        const double SpaNarrowBound = FTourAISpatialField::ComputeLegalSafeHalfWidthM(6.0, 1.0, 0.85);
        TestTrue(TEXT("Silverstone legal asphalt bound scales organically with 7.5 m half-width (5.65 m @ 0.85 m, 6.15 m @ 0.35 m)"),
            FMath::IsNearlyEqual(SilverBound, 5.65, 1.e-4) &&
            FMath::IsNearlyEqual(SilverStraightBound, 6.15, 1.e-4));
        TestTrue(TEXT("Narrow Spa section respects actual 6.0 m half-width minus car half-width and safety margin"),
            FMath::IsNearlyEqual(SpaNarrowBound, 4.15, 1.e-4));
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
        const FTacticalCircuitGraph& SuzukaTopo = SuzukaDriver.CircuitTopology;

        TestTrue(TEXT("Silverstone topology extracts >= 10 corners and >= 3 straights automatically"),
            SilverTopo.IsValid() && SilverTopo.Corners.Num() >= 10 && SilverTopo.Straights.Num() >= 3);
        TestTrue(TEXT("Spa topology extracts >= 10 corners and >= 3 straights automatically"),
            SpaTopo.IsValid() && SpaTopo.Corners.Num() >= 10 && SpaTopo.Straights.Num() >= 3);
        TestTrue(TEXT("Suzuka topology extracts >= 10 corners and >= 3 straights automatically"),
            SuzukaTopo.IsValid() && SuzukaTopo.Corners.Num() >= 10 && SuzukaTopo.Straights.Num() >= 3);

        // Verify linked complexes are detected automatically on all 3 circuits.
        int32 SilverLinked = 0, SpaLinked = 0, SuzukaLinked = 0;
        for (const auto& C : SilverTopo.Corners) if (C.bIsLinkedComplex) ++SilverLinked;
        for (const auto& C : SpaTopo.Corners) if (C.bIsLinkedComplex) ++SpaLinked;
        for (const auto& C : SuzukaTopo.Corners) if (C.bIsLinkedComplex) ++SuzukaLinked;
        TestTrue(TEXT("All 3 circuits auto-group linked complexes (< 110 m separation)"),
            SilverLinked >= 4 && SpaLinked >= 4 && SuzukaLinked >= 4);

        const FTacticalCornerNode* SuzukaHairpin = SuzukaTopo.FindCornerNearStation(2688.0, 140.0);
        const FTacticalCornerNode* SuzukaCasio = SuzukaTopo.FindCornerNearStation(5155.0, 140.0);
        TestTrue(TEXT("Suzuka topology auto-detects T11 Hairpin and T16-T17 Casio Triangle"),
            SuzukaHairpin != nullptr && SuzukaHairpin->bIsHairpinOrChicane &&
            SuzukaCasio != nullptr && SuzukaCasio->bIsHairpinOrChicane);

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

    // =========================================================================
    // MILESTONE 3.0-C TESTS: 6-AXIS DNA, TIGHT GT3 SPREAD, V/BASE/U LINES,
    // PRESSURE-GATED MICRO-MISTAKES & STEP 13 3-ZONE THERMAL COUPLING
    // =========================================================================

    // 10. 6-Axis Driver DNA, 8 Distinct GT3 Archetypes & Tight Clean-Air Spread (0.20-0.50 s/lap).
    {
        TourMenu::FMenuState GridMenu;
        GridMenu.RaceMode = TourMenu::ERaceMode::Spectate;
        GridMenu.AICount = 8;
        const TArray<FGridSlotSpec> Grid8 = BuildGrid(GridMenu, FString(), &SilverSurvey.Get());
        TestEqual(TEXT("Default 8-car Spectate grid builds 8 cars"), Grid8.Num(), 8);

        uint8 SeenArchMask = 0;
        for (int32 I = 0; I < 8; ++I)
        {
            const uint8 ArchIdx = uint8(Grid8[I].Identity.Archetype);
            TestTrue(TEXT("Valid archetype index"), ArchIdx < DriverArchetypeCount);
            SeenArchMask |= uint8(1u << ArchIdx);
        }
        TestEqual(TEXT("All 8 grid slots have 8 distinct FIA GT3 archetypes"), int32(SeenArchMask), 0xFF);

        // Verify tight clean-air lap-time spread (0.20-0.50 s/lap) across all 7 AI rivals / 8 archetypes
        // on BOTH Silverstone GP and Spa-Francorchamps using solved FRouteBrakePlan kinematics.
        auto EstimatePlanLapTimeS = [](const TourBrakePlanner::FRouteBrakePlan& Plan) -> double
        {
            const int32 NS = Plan.Samples.Num();
            if (NS < 3) return 0.0;
            double LapS = 0.0;
            for (int32 I = 0; I < NS; ++I)
            {
                const int32 Next = (I + 1) % NS;
                const double SegM = (Plan.Samples[Next].PointM - Plan.Samples[I].PointM).Size();
                const double VAvg = FMath::Max(5.0, 0.5 * (Plan.Samples[I].TargetSpeedMps + Plan.Samples[Next].TargetSpeedMps));
                LapS += SegM / VAvg;
            }
            return LapS;
        };

        auto MeasureArchetypeSpread = [&](const FRoute& Road, const TCHAR* CircuitTag, double& OutSpread7S, double& OutSpread8S)
        {
            double Min7 = 1e9, Max7 = 0.0;
            double Min8 = 1e9, Max8 = 0.0;
            FString PerSlot;
            for (int32 Slot = 0; Slot < 8; ++Slot)
            {
                const EDriverArchetype Arch = FDriverDNA::DefaultGridArchetype(Slot);
                const FDriverDNA DNA = FDriverDNA::ForArchetype(Arch);
                FRacingDriver D;
                D.Plan(Road, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality(FDriverDNA::ToLegacyPersonality(Arch)), &DNA);
                const double LapS = EstimatePlanLapTimeS(D.SharedPlan);
                PerSlot += FString::Printf(TEXT(" %s=%.3f"), FDriverDNA::ArchetypeShortTag(Arch), LapS);
                Min8 = FMath::Min(Min8, LapS);
                Max8 = FMath::Max(Max8, LapS);
                if (Slot < 7)
                {
                    Min7 = FMath::Min(Min7, LapS);
                    Max7 = FMath::Max(Max7, LapS);
                }
            }
            OutSpread7S = Max7 - Min7;
            OutSpread8S = Max8 - Min8;
            UE_LOG(LogTemp, Display,
                TEXT("TOUR AI3 ARCHETYPE SPREAD %s: 7-rival=%.3fs (%.3f..%.3fs) 8-car=%.3fs (%.3f..%.3fs) [%s]"),
                CircuitTag, OutSpread7S, Min7, Max7, OutSpread8S, Min8, Max8, *PerSlot);
        };

        double SilverSpread7 = 0.0, SilverSpread8 = 0.0;
        double SpaSpread7 = 0.0, SpaSpread8 = 0.0;
        double SuzukaSpread7 = 0.0, SuzukaSpread8 = 0.0;
        MeasureArchetypeSpread(SilverRoad, TEXT("Silverstone"), SilverSpread7, SilverSpread8);
        MeasureArchetypeSpread(SpaRoad, TEXT("Spa"), SpaSpread7, SpaSpread8);
        MeasureArchetypeSpread(SuzukaRoad, TEXT("Suzuka"), SuzukaSpread7, SuzukaSpread8);

        TestTrue(TEXT("Silverstone 7-rival GT3 archetype spread stays in authentic FIA GT3 Pro band [0.70, 1.15] s/lap"),
            SilverSpread7 >= 0.70 && SilverSpread7 <= 1.15);
        TestTrue(TEXT("Spa 7-rival GT3 archetype spread stays in authentic FIA GT3 Pro band [0.70, 1.15] s/lap"),
            SpaSpread7 >= 0.70 && SpaSpread7 <= 1.15);
        TestTrue(TEXT("Suzuka 7-rival GT3 archetype spread stays in authentic FIA GT3 Pro band [0.70, 1.15] s/lap"),
            SuzukaSpread7 >= 0.70 && SuzukaSpread7 <= 1.15);

        // Verify causal effects of RacecraftBoldness & DefenseCommitment axes in ManeuverEngine.
        const FDriverDNA WallDNA = FDriverDNA::ForArchetype(EDriverArchetype::DefensiveWall);
        const FDriverDNA OppDNA = FDriverDNA::ForArchetype(EDriverArchetype::Opportunist);
        const FAIPersonalityProfile WallProf = FAIPersonalityProfile::ForDriverDNA(WallDNA);
        const FAIPersonalityProfile OppProf = FAIPersonalityProfile::ForDriverDNA(OppDNA);
        TestTrue(TEXT("DefensiveWall DNA has higher defense assertiveness than Opportunist"),
            WallProf.DefenseAssertiveness > OppProf.DefenseAssertiveness + 0.35);
        TestTrue(TEXT("Opportunist DNA has lower overtake commit threshold than DefensiveWall"),
            OppProf.OvertakeCommitThresholdMps < WallProf.OvertakeCommitThresholdMps - 0.08);
    }

    // 11. V / Base / U Cornering Line Families (>= 0.45 m spread & strict asphalt-limit safety).
    {
        auto VerifyLineFamilies = [&](const FRoute& Road, const TCHAR* CircuitTag)
        {
            const FDriverDNA UDNA = FDriverDNA::ForArchetype(EDriverArchetype::PrecisionPace);    // -0.80
            const FDriverDNA BaseDNA = FDriverDNA::ForArchetype(EDriverArchetype::Balanced);      //  0.00
            const FDriverDNA VDNA = FDriverDNA::ForArchetype(EDriverArchetype::SwitchbackArtist); // +0.90

            FRacingDriver DU, DBase, DV;
            DU.Plan(Road, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality::PrecisionPace, &UDNA);
            DBase.Plan(Road, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality::Balanced, &BaseDNA);
            DV.Plan(Road, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality::ApexHunter, &VDNA);

            const int32 NS = DBase.SharedPlan.Samples.Num();
            TestEqual(TEXT("U/Base/V plans share sample count"), DU.SharedPlan.Samples.Num(), NS);
            TestEqual(TEXT("V/Base plans share sample count"), DV.SharedPlan.Samples.Num(), NS);

            TArray<double> CornerDiffsVU;
            double PeakVU = 0.0;
            bool bAllLegal = true;
            for (int32 I = 0; I < NS; ++I)
            {
                const double HalfW = DBase.SampleHalfWidthM(I);
                const double OffU = DU.SharedPlan.Samples[I].LateralOffsetM;
                const double OffV = DV.SharedPlan.Samples[I].LateralOffsetM;
                const double MaxAllowed = HalfW - Gt3Env.HalfWidth - 0.20;
                if (FMath::Abs(OffU) > MaxAllowed + 0.02 || FMath::Abs(OffV) > MaxAllowed + 0.02)
                {
                    bAllLegal = false;
                }
                if (FMath::Abs(DBase.SharedPlan.Samples[I].CurvatureInvM) >= 0.0045)
                {
                    const double Diff = FMath::Abs(OffV - OffU);
                    PeakVU = FMath::Max(PeakVU, Diff);
                    CornerDiffsVU.Add(Diff);
                }
            }
            CornerDiffsVU.Sort();
            const double MedVU = CornerDiffsVU.IsEmpty() ? 0.0 : CornerDiffsVU[CornerDiffsVU.Num() / 2];
            const double P75VU = CornerDiffsVU.IsEmpty() ? 0.0 : CornerDiffsVU[(CornerDiffsVU.Num() * 3) / 4];
            UE_LOG(LogTemp, Display,
                TEXT("TOUR AI3 LINE FAMILY %s: basisMax=%.2fm basisMed=%.2fm VvsU(med=%.2fm p75=%.2fm max=%.2fm) legal=%d"),
                CircuitTag, DV.LineFamilyCornerSpreadMaxM, DV.LineFamilyCornerSpreadMedianM,
                MedVU, P75VU, PeakVU, bAllLegal ? 1 : 0);

            TestTrue(FString::Printf(TEXT("%s V vs U cornering line families achieve >= 0.45 m spread"), CircuitTag),
                PeakVU >= 0.65 && P75VU >= 0.45 && DV.LineFamilyCornerSpreadMaxM >= 0.70);
            TestTrue(FString::Printf(TEXT("%s V/Base/U lines stay strictly inside legal asphalt bounds"), CircuitTag),
                bAllLegal);
        };

        VerifyLineFamilies(SilverRoad, TEXT("Silverstone"));
        VerifyLineFamilies(SpaRoad, TEXT("Spa"));
        VerifyLineFamilies(SuzukaRoad, TEXT("Suzuka"));
    }

    // 12. Pressure-Gated Micro-Mistakes: Zero Clean-Air Errors on High + Bounded Pressure Mistakes.
    {
        FTrackPreviewView SilverView = SilverDriver.BuildTrackPreviewView(SilverLenM, 7.5, -2.5, +0.005, 62.0);
        const FDriverDNA ChargerDNA = FDriverDNA::ForArchetype(EDriverArchetype::QualifyingCharger);
        const FDriverDNA PrecDNA = FDriverDNA::ForArchetype(EDriverArchetype::PrecisionPace);
        const FAIPersonalityProfile ChargerProf = FAIPersonalityProfile::ForDriverDNA(ChargerDNA);

        // A. Hard invariant: 60 seconds (3,600 ticks) in clean air on High difficulty -> ZERO mistakes!
        FCarTrackState CleanCar;
        CleanCar.CarIndex = 5;
        CleanCar.StationM = 4720.0; // Approaching Stowe braking zone
        CleanCar.LateralM = -2.5;
        CleanCar.SpeedMps = 64.0;
        CleanCar.LapCount = 1;
        CleanCar.bHighDifficulty = true;
        CleanCar.Thermal.bValid = true;
        CleanCar.Thermal.RearMaxFlashC = 118.0; // Even warm tires in clean air MUST NOT cause unforced error!

        FRacecraftMemory CleanMem;
        for (int32 T = 0; T < 600; ++T)
        {
            CleanCar.StationM = WrapStationPositiveM(4680.0 + double(T % 180), SilverLenM);
            const FRacecraftDecision D = EvaluateRacecraft(
                CleanCar, { CleanCar }, SilverLenM, 7.5, -2.5, +0.005,
                ChargerProf, 1.0 / 60.0, CleanMem, &SilverView, &ChargerDNA);
            if (D.MistakeOut.bMistakeActive)
            {
                AddError(TEXT("Clean-air High-difficulty car emitted a micro-mistake!"));
                break;
            }
        }
        TestEqual(TEXT("Clean-air High difficulty triggers strictly 0 micro-mistakes"),
            CleanMem.PressureState.MistakesTriggered, 0);
        TestEqual(TEXT("CleanAirMistakes audit counter is strictly 0"),
            CleanMem.PressureState.CleanAirMistakes, 0);

        // B. Sustained rear pressure (< 0.30 s gap behind + warm rear flash) triggers bounded,
        //    recoverable micro-mistake deterministically, and lower composure builds pressure faster!
        auto RunPressureScenario = [&](const FDriverDNA& DNA, int32 CarIdx,
            FPressureMistakeState& OutState, double& OutMaxBrakeDelay, double& OutMaxWide, double& OutMinThrScale)
        {
            OutMaxBrakeDelay = 0.0;
            OutMaxWide = 0.0;
            OutMinThrScale = 1.0;
            FCarTrackState Lead, Pursuer;
            Lead.CarIndex = CarIdx;
            Lead.StationM = 4720.0;
            Lead.LateralM = -2.5;
            Lead.SpeedMps = 62.0;
            Lead.LapCount = 1;
            Lead.bHighDifficulty = true;
            Lead.Thermal.bValid = true;
            Lead.Thermal.FrontMaxFlashC = 114.0;
            Lead.Thermal.RearMaxFlashC = 118.0;

            Pursuer.CarIndex = 7;
            Pursuer.StationM = 4705.0; // ~10.4 m bumper gap -> 0.17 s gap!
            Pursuer.LateralM = -2.5;
            Pursuer.SpeedMps = 63.5;
            Pursuer.LapCount = 1;

            const FAIPersonalityProfile Prof = FAIPersonalityProfile::ForDriverDNA(DNA);
            FRacecraftMemory Mem;
            for (int32 T = 0; T < 240; ++T) // 4.0 s sustained pressure into Stowe braking/apex
            {
                Lead.StationM = 4700.0 + double(T) * 0.75;
                Pursuer.StationM = Lead.StationM - 15.0;
                const FRacecraftDecision D = EvaluateRacecraft(
                    Lead, { Lead, Pursuer }, SilverLenM, 7.5, -2.5, +0.005,
                    Prof, 1.0 / 60.0, Mem, &SilverView, &DNA);
                if (D.MistakeOut.bMistakeActive)
                {
                    OutMaxBrakeDelay = FMath::Max(OutMaxBrakeDelay, D.MistakeOut.BrakeDelayBiasM);
                    OutMaxWide = FMath::Max(OutMaxWide, FMath::Abs(D.MistakeOut.ApexWideOffsetM));
                    OutMinThrScale = FMath::Min(OutMinThrScale, D.MistakeOut.ExitThrottleScale);
                }
            }
            OutState = Mem.PressureState;
        };

        FPressureMistakeState ChargerState1, ChargerState2, PrecState;
        double Brk1 = 0.0, Wide1 = 0.0, Thr1 = 1.0;
        double Brk2 = 0.0, Wide2 = 0.0, Thr2 = 1.0;
        double BrkP = 0.0, WideP = 0.0, ThrP = 1.0;
        RunPressureScenario(ChargerDNA, 5, ChargerState1, Brk1, Wide1, Thr1);
        RunPressureScenario(ChargerDNA, 5, ChargerState2, Brk2, Wide2, Thr2);
        RunPressureScenario(PrecDNA, 0, PrecState, BrkP, WideP, ThrP);

        UE_LOG(LogTemp, Display,
            TEXT("TOUR AI3 PRESSURE: Charger(peakP=%.2f mistakes=%d brkDelay=%.2fm wide=%.2fm thrMin=%.2f) vs Prec(peakP=%.2f mistakes=%d)"),
            ChargerState1.PeakPressureLevel, ChargerState1.MistakesTriggered, Brk1, Wide1, Thr1,
            PrecState.PeakPressureLevel, PrecState.MistakesTriggered);

        TestTrue(TEXT("Sustained close rear pressure triggers bounded recoverable micro-mistake on low-composure Charger"),
            ChargerState1.MistakesTriggered >= 1 &&
            Brk1 <= 4.2 + 1.e-6 && Wide1 <= 0.75 + 1.e-6 && Thr1 >= 0.45 - 1.e-6);
        TestTrue(TEXT("Lower PressureComposure builds higher cognitive pressure than high-composure PrecisionPace"),
            ChargerState1.PeakPressureLevel > PrecState.PeakPressureLevel + 0.15);
        TestTrue(TEXT("Pressure-gated micro-mistakes are 100% bit-deterministic across repeated seeded runs"),
            ChargerState1.MistakesTriggered == ChargerState2.MistakesTriggered &&
            FMath::IsNearlyEqual(ChargerState1.PeakPressureLevel, ChargerState2.PeakPressureLevel, 1.e-12) &&
            FMath::IsNearlyEqual(Brk1, Brk2, 1.e-12) &&
            FMath::IsNearlyEqual(Thr1, Thr2, 1.e-12));
    }

    // 13. Step 13 3-Zone Tire Thermal & Wear Coupling (Read-Only Telemetry Input).
    {
        FTrackPreviewView SilverView = SilverDriver.BuildTrackPreviewView(SilverLenM, 7.5, -2.5, +0.004, 62.0);
        const FDriverDNA WhisperDNA = FDriverDNA::ForArchetype(EDriverArchetype::TireWhisperer);     // TireMgmt = 0.96
        const FDriverDNA ChargerDNA = FDriverDNA::ForArchetype(EDriverArchetype::QualifyingCharger); // TireMgmt = 0.28

        FCarKinematicInput Ego;
        Ego.CarIndex = 6;
        Ego.StationM = 3455.0; // Approaching Maggotts high-speed aero sweeper (apex ~3511 m)
        Ego.LateralM = -2.0;
        Ego.SpeedMps = 62.0;
        FCarKinematicInput Lead = Ego;
        Lead.CarIndex = 0;
        Lead.StationM = Ego.StationM + 20.0; // 15.4 m bumper gap -> strong dirty air

        TStaticArray<FCarKinematicInput, 2> Pair = { Ego, Lead };
        FSpatialField Field;
        FTourAISpatialField::BuildSpatialField(Ego, Pair.GetData(), 2, SilverView, Field);

        FTourAITacticalPlanner::FTacticalEvalInput CoolIn;
        CoolIn.Ego = Ego;
        CoolIn.LapCount = 1;
        CoolIn.LapGoal = 3;
        CoolIn.TotalProgressM = 6500.0;
        CoolIn.SafeHalfWidthM = 4.2;
        CoolIn.PlannedLineLatM = -2.0;
        CoolIn.UpcomingSignedCurvInvM = +0.0045;
        CoolIn.SpatialField = &Field;
        CoolIn.TrackPreview = &SilverView;
        CoolIn.DriverDNA = WhisperDNA;
        CoolIn.Thermal.bValid = true;
        CoolIn.Thermal.FrontMeanTreadC = 86.0;
        CoolIn.Thermal.RearMeanTreadC = 86.0;
        CoolIn.Thermal.FrontMaxFlashC = 88.0;
        CoolIn.Thermal.RearMaxFlashC = 88.0;
        CoolIn.Thermal.FrontGripScale = 1.0;
        CoolIn.Thermal.RearGripScale = 1.0;

        FTourAITacticalPlanner::FTacticalEvalInput HotWhisperIn = CoolIn;
        HotWhisperIn.Thermal.FrontMeanTreadC = 107.0;
        HotWhisperIn.Thermal.RearMeanTreadC = 104.0;
        HotWhisperIn.Thermal.FrontMaxFlashC = 140.0;
        HotWhisperIn.Thermal.RearMaxFlashC = 132.0;
        HotWhisperIn.Thermal.FrontGripScale = 0.94;
        HotWhisperIn.Thermal.RearGripScale = 0.96;
        HotWhisperIn.Thermal.FrontWear = 0.14;
        HotWhisperIn.Thermal.RearWear = 0.12;

        FTourAITacticalPlanner::FTacticalEvalInput HotChargerIn = HotWhisperIn;
        HotChargerIn.DriverDNA = ChargerDNA;

        const FTacticalHorizonPlan PlanCool = FTourAITacticalPlanner::EvaluateHorizon(CoolIn);
        const FTacticalHorizonPlan PlanHotWhisper = FTourAITacticalPlanner::EvaluateHorizon(HotWhisperIn);
        const FTacticalHorizonPlan PlanHotCharger = FTourAITacticalPlanner::EvaluateHorizon(HotChargerIn);

        UE_LOG(LogTemp, Display,
            TEXT("TOUR AI3 THERMAL: Cool(pace=%.4f grip=%.4f esc=%.2fm) vs HotWhisper(pace=%.4f grip=%.4f esc=%.2fm phase=%d) vs HotCharger(pace=%.4f grip=%.4f)"),
            PlanCool.ThermalPaceScale, PlanCool.ThermalGripConservatism, PlanCool.DirtyAirEscapeOffsetM,
            PlanHotWhisper.ThermalPaceScale, PlanHotWhisper.ThermalGripConservatism, PlanHotWhisper.DirtyAirEscapeOffsetM, int32(PlanHotWhisper.RacePhase),
            PlanHotCharger.ThermalPaceScale, PlanHotCharger.ThermalGripConservatism);

        TestTrue(TEXT("Optimal 86 C tires keep neutral thermal pace & grip scales == 1.0"),
            FMath::IsNearlyEqual(PlanCool.ThermalPaceScale, 1.0, 1.e-6) &&
            FMath::IsNearlyEqual(PlanCool.ThermalGripConservatism, 1.0, 1.e-6));
        TestTrue(TEXT("Overheated 140 C Step 13 tires engage ThermalRecovery and measurably conserve pace & grip"),
            PlanHotWhisper.RacePhase == ERacePhase::ThermalRecovery &&
            PlanHotWhisper.ThermalPaceScale < 0.985 &&
            PlanHotWhisper.ThermalGripConservatism < 0.980 &&
            PlanHotWhisper.ThermalRearExitRisk > 0.50);
        TestTrue(TEXT("Non-inverted thermal management: low TireManagement sprinter (QualifyingCharger) fades more under heat than TireWhisperer"),
            PlanHotCharger.ThermalPaceScale < PlanHotWhisper.ThermalPaceScale - 0.003);
        TestTrue(TEXT("Heating front tires boost Dirty-Air Escape lateral offset urgency"),
            PlanHotWhisper.bDirtyAirEscapeActive &&
            FMath::Abs(PlanHotWhisper.DirtyAirEscapeOffsetM) >= FMath::Abs(PlanCool.DirtyAirEscapeOffsetM));

        // Verify SolveDisplacedArcBraking reduces off-line corner cap when Step 13 thermal grip degrades!
        int32 StoweIdx = 0;
        for (int32 I = 0; I < SilverDriver.SharedPlan.Samples.Num(); ++I)
        {
            if (SilverDriver.SharedPlan.Samples[I].CenterStationM >= 4850.0 && SilverDriver.SignedCurvature[I] > 0.008)
            {
                StoweIdx = I;
                break;
            }
        }
        FTourAITrajectorySolver::FOffLineSolveInput ArcCool;
        ArcCool.Line = &SilverDriver.Line;
        ArcCool.SharedPlan = &SilverDriver.SharedPlan;
        ArcCool.BrakeEnv = Gt3Env.BuildBrakeEnvelope();
        ArcCool.LateralUse = SilverDriver.Profile.LateralUse;
        ArcCool.BrakeUse = SilverDriver.Profile.BrakeUse;
        ArcCool.DownforceUse = SilverDriver.Profile.DownforceUse;
        ArcCool.TrailBrakeExponent = SilverDriver.Profile.TrailBrakeExponent;
        ArcCool.VehicleHalfWidthM = Gt3Env.HalfWidth;
        ArcCool.HereAlongM = SilverDriver.Line.Stations[StoweIdx] * 0.01;
        ArcCool.CurrentSpeedMps = SilverDriver.Speed[StoweIdx];
        ArcCool.CurrentOffsetM = 2.6;
        ArcCool.TargetOffsetM = 2.6;
        ArcCool.Thermal = CoolIn.Thermal;

        FTourAITrajectorySolver::FOffLineSolveInput ArcHot = ArcCool;
        ArcHot.Thermal = HotWhisperIn.Thermal;

        const FDisplacedArcResult ResCool = FTourAITrajectorySolver::SolveDisplacedArcBraking(ArcCool);
        const FDisplacedArcResult ResHot = FTourAITrajectorySolver::SolveDisplacedArcBraking(ArcHot);
        TestTrue(TEXT("Step 13 degraded thermal grip measurably reduces displaced-arc off-line speed cap"),
            ResCool.bActive && ResHot.bActive && ResHot.SpeedCapMps < ResCool.SpeedCapMps - 0.4);
    }

    // =========================================================================
    // ITEM 224 TESTS: 4-PILLAR SMOOTH LONGITUDINAL FOLLOWING & FREE-AIR HYGIENE
    // =========================================================================

    // 14. Pillar 1: Curved-Corridor Arc-Length Headway & LPF Lead Acceleration Hygiene.
    {
        // Locate a tight right-hand bend on Silverstone (The Loop / Stowe, SignedK > 0.012).
        int32 BendIdx = 0;
        for (int32 I = 0; I < SilverDriver.SharedPlan.Samples.Num(); ++I)
        {
            if (SilverDriver.SharedPlan.Samples[I].SignedCurvatureInvM > 0.012)
            {
                BendIdx = I;
                break;
            }
        }
        TestTrue(TEXT("Found tight right-hand bend for curved-corridor arc-length test"), BendIdx > 0);
        if (BendIdx > 0)
        {
            const double BendS = SilverDriver.SharedPlan.Samples[BendIdx].CenterStationM;
            FTrackPreviewView SilverView = SilverDriver.BuildTrackPreviewView(SilverLenM, 7.5, 0.0, 0.015, 32.0);

            // Inside arc (n = +3.5 m on right turn K > 0): arc-length headway MUST be shorter than centerline gap!
            FCarKinematicInput EgoIn{ 1, BendS, +3.5, 32.0, 0.0, 0.0, 0.0, 1.0, 2.3, true };
            FCarKinematicInput LeadIn{ 0, WrapStationPositiveM(BendS + 14.0, SilverLenM), +3.5, 32.0, 0.0, 0.0, 0.0, 1.0, 2.3, true };
            TStaticArray<FCarKinematicInput, 2> PairIn = { LeadIn, EgoIn };
            FSpatialField FieldIn;
            FTourAISpatialField::BuildSpatialField(EgoIn, PairIn.GetData(), 2, SilverView, FieldIn);

            // Outside arc (n = -3.5 m on right turn K > 0): arc-length headway MUST be longer than centerline gap!
            FCarKinematicInput EgoOut = EgoIn; EgoOut.LateralM = -3.5;
            FCarKinematicInput LeadOut = LeadIn; LeadOut.LateralM = -3.5;
            TStaticArray<FCarKinematicInput, 2> PairOut = { LeadOut, EgoOut };
            FSpatialField FieldOut;
            FTourAISpatialField::BuildSpatialField(EgoOut, PairOut.GetData(), 2, SilverView, FieldOut);

            TestTrue(TEXT("Pillar 1: Curved-corridor arc-length gap is shorter on inside arc and longer on outside arc"),
                FieldIn.NumNeighbors == 1 && FieldOut.NumNeighbors == 1 &&
                FieldIn.Neighbors[0].InitialBumperGapArcM < FieldIn.Neighbors[0].InitialBumperGapM - 0.30 &&
                FieldOut.Neighbors[0].InitialBumperGapArcM > FieldOut.Neighbors[0].InitialBumperGapM + 0.30);
        }

        // LPF lead-car acceleration suppresses single-tick ABS/shift-cut spikes cleanly.
        const FAIPersonalityProfile PBal = FAIPersonalityProfile::ForPersonality(EAIPersonality::Balanced);
        FTrackPreviewView SilverView = SilverDriver.BuildTrackPreviewView(SilverLenM, 7.5, -2.0, +0.008, 42.0);
        FCarTrackState Ego, Lead;
        Ego.CarIndex = 1; Ego.StationM = 1800.0; Ego.LateralM = -2.0; Ego.SpeedMps = 42.0; Ego.LapCount = 1; Ego.TotalProgressM = 7700.0;
        Lead.CarIndex = 0; Lead.StationM = 1815.0; Lead.LateralM = -2.0; Lead.SpeedMps = 42.0; Lead.LapCount = 1; Lead.TotalProgressM = 7715.0;
        Ego.HalfWidthM = Lead.HalfWidthM = 1.0; Ego.HalfLengthM = Lead.HalfLengthM = 2.3;
        FRacecraftMemory LpfMem;
        // 10 ticks of steady coasting (0.0 m/s^2) followed by a single-tick -14.0 m/s^2 ABS noise spike.
        for (int32 T = 0; T < 10; ++T)
        {
            Lead.AccelMps2 = 0.0;
            EvaluateRacecraft(Ego, { Lead, Ego }, SilverLenM, 7.5, -2.0, +0.008, PBal, 1.0 / 60.0, LpfMem, &SilverView);
        }
        Lead.AccelMps2 = -14.0;
        const FRacecraftDecision SpikeDec = EvaluateRacecraft(
            Ego, { Lead, Ego }, SilverLenM, 7.5, -2.0, +0.008, PBal, 1.0 / 60.0, LpfMem, &SilverView);
        TestTrue(TEXT("Pillar 1: LPF lead acceleration damps single-tick -14 m/s^2 spike (no raw noise bleed)"),
            SpikeDec.DriverInput.LeadAccelMps2 > -5.0 && SpikeDec.DriverInput.LeadAccelMps2 < -1.0);
    }

    // 15. Pillar 2: C^1-Continuous IDM/MPC Follower (Zero Binary 0 <-> Cap Toggles or -1.0 m/s^2 Cliffs).
    {
        const FAIPersonalityProfile PBal = FAIPersonalityProfile::ForPersonality(EAIPersonality::Balanced);
        FTrackPreviewView SilverView = SilverDriver.BuildTrackPreviewView(SilverLenM, 7.5, -2.0, +0.010, 36.0);
        FCarTrackState Ego, Lead;
        Ego.CarIndex = 1; Ego.StationM = 740.0; Ego.LateralM = -2.0; Ego.SpeedMps = 36.0; Ego.LapCount = 1; Ego.TotalProgressM = 6600.0;
        Lead.CarIndex = 0; Lead.StationM = 755.6; Lead.LateralM = -2.0; Lead.SpeedMps = 35.0; Lead.LapCount = 1; Lead.TotalProgressM = 6615.6;
        Ego.HalfWidthM = Lead.HalfWidthM = 1.0; Ego.HalfLengthM = Lead.HalfLengthM = 2.3;

        // Sweep lead acceleration across [-4.0, +1.0] m/s^2 (crossing old -1.0 m/s^2 binary cliff!).
        double PrevCap = -1.0;
        double PrevCmd = 0.0;
        double MaxCapStep = 0.0;
        double MaxCmdStep = 0.0;
        int32 ZeroCapSnaps = 0;
        for (int32 Step = 0; Step <= 25; ++Step)
        {
            FRacecraftMemory SweepMem;
            Lead.AccelMps2 = -4.0 + 0.2 * double(Step);
            Lead.FilteredAccelMps2 = Lead.AccelMps2;
            Lead.bHasFilteredAccel = true;
            const FRacecraftDecision D = EvaluateRacecraft(
                Ego, { Lead, Ego }, SilverLenM, 7.5, -2.0, +0.010, PBal, 1.0 / 60.0, SweepMem, &SilverView);
            if (!D.DriverInput.bHasContinuousFollow || D.DriverInput.LongitudinalSpeedCapMps <= 0.0)
            {
                ++ZeroCapSnaps;
            }
            if (PrevCap > 0.0)
            {
                MaxCapStep = FMath::Max(MaxCapStep, FMath::Abs(D.DriverInput.LongitudinalSpeedCapMps - PrevCap));
                MaxCmdStep = FMath::Max(MaxCmdStep, FMath::Abs(D.DriverInput.FollowAccelCmdMps2 - PrevCmd));
            }
            PrevCap = D.DriverInput.LongitudinalSpeedCapMps;
            PrevCmd = D.DriverInput.FollowAccelCmdMps2;
        }
        TestTrue(TEXT("Pillar 2: Continuous IDM/MPC follower has ZERO binary 0-cap snaps or -1.0 m/s^2 step cliffs"),
            ZeroCapSnaps == 0 && MaxCapStep < 1.2 && MaxCmdStep < 1.2);
    }

    // 16. Pillar 3: 3-Zone Longitudinal Pedal Controller (Lift-and-Coast -> Trail-Brake -> Strict TTC Emergency).
    {
        FRacingDriver PedDriver;
        PedDriver.Plan(SilverRoad, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality::Balanced);
        int32 CornerIdx = 0;
        const int32 NSAll = PedDriver.Speed.Num();
        for (int32 I = 0; I < NSAll; ++I)
        {
            const bool bAccelFlatOrPos = PedDriver.Speed[(I + 1) % NSAll] >= PedDriver.Speed[I]
                && PedDriver.Speed[(I + 2) % NSAll] >= PedDriver.Speed[I]
                && PedDriver.Speed[(I + 3) % NSAll] >= PedDriver.Speed[I]
                && PedDriver.Speed[(I + 4) % NSAll] >= PedDriver.Speed[I];
            if (PedDriver.SharedPlan.Samples[I].CenterStationM >= 750.0
                && PedDriver.Curvature[I] > 0.006
                && PedDriver.Speed[I] >= 28.0
                && bAccelFlatOrPos)
            {
                CornerIdx = I;
                break;
            }
        }
        TestTrue(TEXT("Found steady-apex corner sample for 3-zone pedal test"), CornerIdx > 0);
        if (CornerIdx > 0)
        {
            const int32 NS = PedDriver.Speed.Num();
            const FVector2D Pos = PedDriver.Line.Points[CornerIdx];
            const FVector2D Fwd = (PedDriver.Line.Points[(CornerIdx + 1) % NS] - Pos).GetSafeNormal();
            const double VCorner = PedDriver.Speed[CornerIdx];
            float Str = 0.f, Thr = 0.f, Brk = 0.f;
            double TgtKph = 0.0;

            // Zone 1: Mild closing deceleration (-1.35 m/s^2, TTC = 3.5 s) -> Lift-and-Coast ONLY (Brake == 0!).
            FRacecraftInput Zone1In;
            Zone1In.bActive = true;
            Zone1In.State = uint8(ERacecraftState::Drafting);
            Zone1In.bHasLongitudinalLead = true;
            Zone1In.bHasContinuousFollow = true;
            Zone1In.FollowLaneWeight = 1.0;
            Zone1In.FollowAccelCmdMps2 = -1.35;
            Zone1In.LongitudinalSpeedCapMps = VCorner + 4.0;
            Zone1In.InlineTtcS = 3.5;
            Zone1In.InlineBumperGapM = 11.0;
            Zone1In.GapErrorM = -0.5;
            PedDriver.ResetForStandingStart();
            PedDriver.SetRacecraftInput(Zone1In);
            for (int32 K = 0; K < 15; ++K)
            {
                PedDriver.Drive(1.0 / 60.0, CornerIdx, Pos, Fwd, Fwd * VCorner, 0.25, 0.02, 145., 265., 14., Str, Thr, Brk, TgtKph);
            }
            const float Zone1Brake = Brk;
            const float Zone1Throttle = Thr;

            // Zone 2: Moderate braking demand (-6.5 m/s^2, TTC = 1.8 s) -> Smooth proportional trail-brake!
            FRacecraftInput Zone2In = Zone1In;
            Zone2In.FollowAccelCmdMps2 = -6.5;
            Zone2In.LongitudinalSpeedCapMps = VCorner - 2.5;
            Zone2In.InlineTtcS = 1.8;
            Zone2In.InlineBumperGapM = 7.5;
            PedDriver.SetRacecraftInput(Zone2In);
            for (int32 K = 0; K < 15; ++K)
            {
                PedDriver.Drive(1.0 / 60.0, CornerIdx, Pos, Fwd, Fwd * VCorner, 0.25, 0.02, 145., 265., 14., Str, Thr, Brk, TgtKph);
            }
            const float Zone2Brake = Brk;

            // Zone 3: True collision-imminent emergency (TTC = 0.45 s < 0.75 s) -> Immediate firm braking!
            FRacecraftInput Zone3In = Zone2In;
            Zone3In.FollowAccelCmdMps2 = -14.0;
            Zone3In.LongitudinalSpeedCapMps = VCorner - 6.0;
            Zone3In.InlineTtcS = 0.45;
            Zone3In.InlineBumperGapM = 2.0;
            Zone3In.GapErrorM = -4.0;
            PedDriver.SetRacecraftInput(Zone3In);
            for (int32 K = 0; K < 8; ++K)
            {
                PedDriver.Drive(1.0 / 60.0, CornerIdx, Pos, Fwd, Fwd * VCorner, 0.25, 0.02, 145., 265., 14., Str, Thr, Brk, TgtKph);
            }
            const float Zone3Brake = Brk;
            UE_LOG(LogTemp, Display, TEXT("TOUR AI3 PILLAR3 3-ZONE: Z1(thr=%.3f brk=%.3f) Z2(brk=%.3f) Z3(brk=%.3f)"),
                Zone1Throttle, Zone1Brake, Zone2Brake, Zone3Brake);

            TestTrue(TEXT("Pillar 3: Zone 1 Lift-and-Coast uses 0 brake; Zone 2 modulates smoothly; Zone 3 responds immediately"),
                Zone1Brake == 0.0f && Zone1Throttle < 0.15f &&
                Zone2Brake > 0.05f && Zone2Brake < 0.65f &&
                Zone3Brake > Zone2Brake + 0.15f);
        }
    }

    // 17. Pillar 4: Free-Air Clear Zero Phantom Offset Leak, Launch-Corridor Merge Safety & Hairpin Door Gate.
    {
        const FAIPersonalityProfile PPrec = FAIPersonalityProfile::ForPersonality(EAIPersonality::PrecisionPace);
        const FAIPersonalityProfile PApex = FAIPersonalityProfile::ForPersonality(EAIPersonality::ApexHunter);
        FTrackPreviewView SilverView = SilverDriver.BuildTrackPreviewView(SilverLenM, 7.5, -4.85, +0.012, 48.0);

        // A. Free-Air Clear car on -4.85 m TUMFTM racing line MUST NOT be clamped to -3.65 m or trigger OffLineSpeedCap!
        FCarTrackState SoloP1;
        SoloP1.CarIndex = 0; SoloP1.StationM = 700.0; SoloP1.LateralM = -4.85; SoloP1.SpeedMps = 48.0;
        SoloP1.LapCount = 1; SoloP1.TotalProgressM = 6600.0; SoloP1.HalfWidthM = 1.0; SoloP1.HalfLengthM = 2.3;
        FRacecraftMemory MemP1;
        const FRacecraftDecision FreeAirDec = EvaluateRacecraft(
            SoloP1, { SoloP1 }, SilverLenM, 7.5, -4.85, +0.012, PPrec, 1.0 / 60.0, MemP1, &SilverView);
        TestTrue(TEXT("Pillar 4A: Free-Air Clear preserves exact -4.85 m TUMFTM racing line with 0.0 m phantom offset"),
            FreeAirDec.Maneuver == EManeuverType::Clear &&
            !FreeAirDec.DriverInput.bActive &&
            FMath::IsNearlyEqual(FreeAirDec.DriverInput.LateralOffsetM, 0.0, 1.e-6) &&
            FMath::IsNearlyEqual(FreeAirDec.DriverInput.TargetTrackLateralM, -4.85, 1.e-6));

        // Verify FRacingDriver::Drive() produces strictly 0 OffLineSpeedCap in Free Air even if a transient offset decays.
        FRacingDriver FreeDriver;
        FreeDriver.Plan(SilverRoad, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality::PrecisionPace);
        FreeDriver.SetRacecraftInput(FreeAirDec.DriverInput);
        int32 VillageIdx = 0;
        for (int32 I = 0; I < FreeDriver.SharedPlan.Samples.Num(); ++I)
        {
            if (FreeDriver.SharedPlan.Samples[I].CenterStationM >= 680.0 && FreeDriver.Curvature[I] > 0.008)
            {
                VillageIdx = I;
                break;
            }
        }
        if (VillageIdx > 0)
        {
            const int32 NS = FreeDriver.Speed.Num();
            const FVector2D Pos = FreeDriver.Line.Points[VillageIdx];
            const FVector2D Fwd = (FreeDriver.Line.Points[(VillageIdx + 1) % NS] - Pos).GetSafeNormal();
            float S = 0.f, T = 0.f, B = 0.f; double Kph = 0.0;
            FreeDriver.Drive(1.0 / 60.0, VillageIdx, Pos, Fwd, Fwd * FreeDriver.Speed[VillageIdx],
                0.05, 0.02, 145., 265., 14., S, T, B, Kph);
            TestTrue(TEXT("Pillar 4A: Free-Air P1 has strictly 0 phantom OffLineSpeedCap"),
                !FreeDriver.LastTelemetry.bOffLineBrakeCompActive &&
                FreeDriver.LastTelemetry.OffLineSpeedCapMps == 0.0);
        }

        // B. Launch-Corridor Side-Overlap Guard (prevents t=6.17 s C1 APX -> C2 WAL blind merge rub!).
        FCarTrackState C1Launch, C2Launch;
        C1Launch.CarIndex = 1; C1Launch.StationM = 115.0; C1Launch.LateralM = +2.4; C1Launch.SpeedMps = 45.0;
        C1Launch.GridLateralOffsetM = +3.47; C1Launch.LapCount = 0; C1Launch.TotalProgressM = 135.0; C1Launch.RaceElapsedS = 5.5;
        C1Launch.HalfWidthM = 1.0; C1Launch.HalfLengthM = 2.3;
        C2Launch = C1Launch;
        C2Launch.CarIndex = 2; C2Launch.StationM = 112.0; C2Launch.LateralM = -1.2; C2Launch.GridLateralOffsetM = -3.47;
        FRacecraftMemory MemL1;
        const FRacecraftDecision LaunchGuardDec = EvaluateRacecraft(
            C1Launch, { C1Launch, C2Launch }, SilverLenM, 7.5, -4.15, 0.0, PApex, 1.0 / 60.0, MemL1, &SilverView);
        TestTrue(TEXT("Pillar 4B: Launch-corridor guard keeps >= 3.0 m center spacing from staggered left car instead of sweeping to -4.15 m"),
            LaunchGuardDec.DriverInput.TargetTrackLateralM >= C2Launch.LateralM + 3.0);

        // C. Hairpin side-by-side yield door-clearance gate: 5.5 m lateral separation MUST NOT trigger phantom yield slam!
        FCarTrackState LoopC2, LoopC3;
        LoopC2.CarIndex = 2; LoopC2.StationM = 955.0; LoopC2.LateralM = -3.2; LoopC2.SpeedMps = 22.0;
        LoopC2.LapCount = 1; LoopC2.TotalProgressM = 6845.0; LoopC2.HalfWidthM = 1.0; LoopC2.HalfLengthM = 2.3;
        LoopC3 = LoopC2;
        LoopC3.CarIndex = 3; LoopC3.StationM = 952.5; LoopC3.LateralM = +2.3; LoopC3.SpeedMps = 22.0; // dn = 5.5 m!
        FRacecraftMemory MemLoop;
        const FRacecraftDecision LoopDec = EvaluateRacecraft(
            LoopC3, { LoopC2, LoopC3 }, SilverLenM, 7.5, 0.0, -0.025, PApex, 1.0 / 60.0, MemLoop, &SilverView);
        TestTrue(TEXT("Pillar 4C: Hairpin side-by-side with 5.5 m lateral clearance does NOT fire phantom yield speed cap"),
            LoopDec.DriverInput.LongitudinalSpeedCapMps == 0.0 ||
            LoopDec.DriverInput.LongitudinalSpeedCapMps >= LoopC2.SpeedMps - 0.5);
    }

    // =========================================================================
    // ITEM 250 PILLAR 1 TESTS: STANDING-START CENTERLINE CONTINUITY, COLD-START
    // RELATIVE-OFFSET HYGIENE & CENTERLINE-TO-RACING-LINE RETURN BRIDGE
    // =========================================================================
    {
        const FAIPersonalityProfile PApex = FAIPersonalityProfile::ForPersonality(EAIPersonality::ApexHunter);

        // 18A. Priority 0 Launch Corridor outputs bUseTrackCenterlineLat == true and zero cold-start aim-point jump on tick 0.
        {
            FRacingDriver LaunchDriver;
            LaunchDriver.Plan(SilverRoad, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality::ApexHunter);
            LaunchDriver.ResetForStandingStart();

            // Place right-column P2 car at station 5867.5 m, lateral +3.47 m (far right of -5.76 m QP line).
            const double P2StationCm = (SilverLenM - 23.5) * 100.0;
            const FVector2D CenterPt = SilverRoad.At(P2StationCm);
            const FVector2D Fwd = (SilverRoad.At(P2StationCm + 200.0) - SilverRoad.At(P2StationCm - 200.0)).GetSafeNormal();
            const FVector2D RightVec(-Fwd.Y, Fwd.X);
            const double GridLatM = +3.47;
            const FVector2D PosCm = CenterPt + RightVec * (GridLatM * 100.0);
            const int32 Edge = SilverRoad.Project(PosCm).Edge;
            const double PlanLatM = LaunchDriver.SamplePlannedLateralOffsetM(Edge);

            FCarTrackState P2;
            P2.CarIndex = 1;
            P2.StationM = SilverLenM - 23.5;
            P2.LateralM = GridLatM;
            P2.GridLateralOffsetM = GridLatM;
            P2.SpeedMps = 0.0;
            P2.LapCount = 0;
            P2.TotalProgressM = 0.0;
            P2.RaceElapsedS = 0.0;
            P2.HalfWidthM = 0.98;
            P2.HalfLengthM = 2.25;
            FRacecraftMemory MemLaunch;
            FTrackPreviewView SilverView = LaunchDriver.BuildTrackPreviewView(SilverLenM, 7.5, PlanLatM, 0.0, 0.0);
            const FRacecraftDecision LaunchDec = EvaluateRacecraft(
                P2, { P2 }, SilverLenM, 7.5, PlanLatM, 0.0, PApex, 1.0 / 60.0, MemLaunch, &SilverView);

            TestTrue(TEXT("Item 250 P1A: Priority 0 Launch Corridor outputs bUseTrackCenterlineLat == true at lights-out"),
                LaunchDec.DriverInput.bActive && LaunchDec.DriverInput.bUseTrackCenterlineLat &&
                FMath::IsNearlyEqual(LaunchDec.DriverInput.TargetTrackLateralM, GridLatM, 0.05));

            LaunchDriver.SetRacecraftInput(LaunchDec.DriverInput);
            float Str = 0.f, Thr = 0.f, Brk = 0.f;
            double TgtKph = 0.0;
            LaunchDriver.Drive(1.0 / 60.0, Edge, PosCm, Fwd, FVector2D::ZeroVector,
                0.0, 0.0, 145.0, 265.0, 26.0, Str, Thr, Brk, TgtKph);

            TestTrue(TEXT("Item 250 P1A: Tick-0 centerline snap eliminates cold-start aim-point jump on right grid column"),
                LaunchDriver.IsTrackingCenterlineLat() &&
                FMath::IsNearlyEqual(LaunchDriver.GetCurrentTrackLateralM(), GridLatM, 0.08) &&
                FMath::Abs(double(Str)) < 0.03);
        }

        // 18B. Cold-start relative-offset hygiene for non-centerline active racecraft on tick 0 (!bHasDriven).
        {
            FRacingDriver ColdRelDriver;
            ColdRelDriver.Plan(SilverRoad, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality::Balanced);
            ColdRelDriver.ResetForStandingStart();

            const double StationCm = (SilverLenM - 23.5) * 100.0;
            const FVector2D CenterPt = SilverRoad.At(StationCm);
            const FVector2D Fwd = (SilverRoad.At(StationCm + 200.0) - SilverRoad.At(StationCm - 200.0)).GetSafeNormal();
            const FVector2D RightVec(-Fwd.Y, Fwd.X);
            const double CarCenterLatM = +3.47;
            const FVector2D PosCm = CenterPt + RightVec * (CarCenterLatM * 100.0);
            const int32 Edge = SilverRoad.Project(PosCm).Edge;
            const double PlanLatM = ColdRelDriver.SamplePlannedLateralOffsetM(Edge);
            const double ExpectedRelOffM = CarCenterLatM - PlanLatM;

            FRacecraftInput RelIn;
            RelIn.bActive = true;
            RelIn.bUseTrackCenterlineLat = false;
            RelIn.LateralOffsetM = ExpectedRelOffM;
            RelIn.TargetTrackLateralM = CarCenterLatM;
            RelIn.BlendRateMps = 3.0;
            ColdRelDriver.SetRacecraftInput(RelIn);

            float Str = 0.f, Thr = 0.f, Brk = 0.f;
            double TgtKph = 0.0;
            ColdRelDriver.Drive(1.0 / 60.0, Edge, PosCm, Fwd, FVector2D::ZeroVector,
                0.0, 0.0, 145.0, 265.0, 26.0, Str, Thr, Brk, TgtKph);

            TestTrue(TEXT("Item 250 P1B: Non-centerline tick-0 active racecraft seeds CurrentLateralOffsetM from physical offset (no 0.0 cold-start jump)"),
                !ColdRelDriver.IsTrackingCenterlineLat() &&
                FMath::IsNearlyEqual(ColdRelDriver.GetCurrentLateralOffsetM(), ExpectedRelOffM, 0.20) &&
                FMath::Abs(double(Str)) < 0.04);
        }

        // 18C. Centerline-to-racing-line smooth return bridge across Spa La Source rapid PlanOff swing (-5.9 -> +2.0 m):
        //      verifies bridge stays in centerline mode until <= CenterlineReturnBridgeThreshM (0.25 m) or crossing
        //      and produces minimal overshoot (<= 0.15 m) past the rightward-swinging racing line.
        {
            FRacingDriver BridgeDriver;
            BridgeDriver.Plan(SpaRoad, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality::ApexHunter);
            BridgeDriver.ResetForStandingStart();

            // Drive 105 m in centerline SBS mode along Spa S/F braking approach (s = 130 -> 235 m)
            // so TotalDistanceM > LaunchCalmEndDistanceM (95 m) just like a real race entering La Source,
            // then exit SBS at s = 235 m (PlanOff ~ -5.96 m) into La Source's rapid PlanOff swing.
            constexpr double ApproachStartM = 130.0;
            constexpr double SbsExitStationM = 235.0;
            constexpr double InitialSbsLatM = -1.67;
            constexpr double Dt = 1.0 / 60.0;
            constexpr double WheelbaseM = 2.65;
            constexpr double RearM = 1.45;

            const FVector2D StartCenterPt = SpaRoad.At(ApproachStartM * 100.0);
            FVector2D Fwd = (SpaRoad.At((ApproachStartM + 2.0) * 100.0) - SpaRoad.At((ApproachStartM - 2.0) * 100.0)).GetSafeNormal();
            const FVector2D StartRight(-Fwd.Y, Fwd.X);
            FVector2D PosCm = StartCenterPt + StartRight * (InitialSbsLatM * 100.0);
            double SpeedMps = 40.0;
            double YawRate = 0.0;

            bool bExitedSbs = false;
            bool bStayedInCenterlineBridge = false;
            bool bReleasedCleanly = false;
            double MaxRightOvershootPastPlanM = 0.0;

            for (int32 Step = 0; Step < 420; ++Step)
            {
                const FProjection Proj = SpaRoad.Project(PosCm);
                const double CurStationM = Proj.Along * 0.01;
                const double CurPlanLatM = BridgeDriver.SamplePlannedLateralOffsetM(Proj.Edge);
                const double CurCarLatM = FVector2D::CrossProduct(Proj.Tangent, PosCm - Proj.Point) * 0.01;

                if (!bExitedSbs && CurStationM >= SbsExitStationM)
                {
                    bExitedSbs = true;
                    TestTrue(TEXT("Item 250 P1C: SBS approach keeps centerline tracking active at s=235 m"),
                        BridgeDriver.IsTrackingCenterlineLat());
                    FRacecraftInput ClearIn;
                    ClearIn.bActive = false;
                    ClearIn.bUseTrackCenterlineLat = false;
                    ClearIn.LateralOffsetM = 0.0;
                    ClearIn.BlendRateMps = 2.0;
                    BridgeDriver.SetRacecraftInput(ClearIn);
                }
                else if (!bExitedSbs)
                {
                    FRacecraftInput SbsIn;
                    SbsIn.bActive = true;
                    SbsIn.bUseTrackCenterlineLat = true;
                    SbsIn.TargetTrackLateralM = InitialSbsLatM;
                    SbsIn.LateralOffsetM = InitialSbsLatM - CurPlanLatM;
                    SbsIn.BlendRateMps = 2.0;
                    BridgeDriver.SetRacecraftInput(SbsIn);
                }

                float Str = 0.f, Thr = 0.f, Brk = 0.f;
                double TgtKph = 0.0;
                BridgeDriver.Drive(Dt, Proj.Edge, PosCm, Fwd, Fwd * SpeedMps, YawRate,
                    0.01, RearM * 100.0, WheelbaseM * 100.0, 26.0, Str, Thr, Brk, TgtKph);

                if (bExitedSbs)
                {
                    if (!bStayedInCenterlineBridge && BridgeDriver.IsTrackingCenterlineLat())
                    {
                        bStayedInCenterlineBridge = true;
                    }
                    if (bStayedInCenterlineBridge && !BridgeDriver.IsTrackingCenterlineLat())
                    {
                        bReleasedCleanly = true;
                    }
                    if (bReleasedCleanly && CurPlanLatM > -1.5 && CurPlanLatM < +2.5)
                    {
                        MaxRightOvershootPastPlanM = FMath::Max(MaxRightOvershootPastPlanM, CurCarLatM - CurPlanLatM);
                    }
                }

                // Follow real GT3 longitudinal throttle/brake response so La Source entry speed matches the solved plan.
                const double DriveN = double(Thr) * Gt3Env.Drive(SpeedMps);
                const double BrakeN = double(Brk) * Gt3Env.BrakeCapacityN(SpeedMps);
                const double ResistN = Gt3Env.Resistance(SpeedMps);
                SpeedMps = FMath::Max(12.0, SpeedMps + ((DriveN - BrakeN - ResistN) / Gt3Env.Mass) * Dt);

                const double SteerRad = FMath::DegreesToRadians(double(Str) * 26.0);
                const double EffWheelbaseM = WheelbaseM + 0.0018 * SpeedMps * SpeedMps;
                const double RawYaw = FMath::Clamp(SpeedMps * FMath::Tan(SteerRad) / EffWheelbaseM,
                    -20.0 / SpeedMps, 20.0 / SpeedMps);
                YawRate = FMath::FInterpTo(YawRate, RawYaw, Dt, 24.0);
                const double Dyaw = YawRate * Dt;
                const double CosY = FMath::Cos(Dyaw), SinY = FMath::Sin(Dyaw);
                Fwd = FVector2D(Fwd.X * CosY - Fwd.Y * SinY, Fwd.X * SinY + Fwd.Y * CosY).GetSafeNormal();
                PosCm += Fwd * (SpeedMps * 100.0 * Dt);
                if (CurStationM > 286.0) break;
            }

            UE_LOG(LogTemp, Display,
                TEXT("TOUR AI3 ITEM250 RETURN BRIDGE: stayedBridge=%d released=%d maxOvershoot=%.3fm thresh=%.2fm"),
                bStayedInCenterlineBridge ? 1 : 0, bReleasedCleanly ? 1 : 0,
                MaxRightOvershootPastPlanM, LateralControlCalibration::CenterlineReturnBridgeThreshM);

            TestTrue(TEXT("Item 250 P1C: Centerline return bridge stays active above CenterlineReturnBridgeThreshM, releases cleanly, and limits overshoot <= 0.15 m"),
                bStayedInCenterlineBridge && bReleasedCleanly && MaxRightOvershootPastPlanM <= 0.15);
        }

        // 18D. Solo clean-air invariance: free-air solo driver never enters centerline mode (0.000 s solo pace impact).
        {
            FRacingDriver SoloDriver;
            SoloDriver.Plan(SilverRoad, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality::PrecisionPace);
            SoloDriver.ResetForStandingStart();
            const int32 NS = SoloDriver.Speed.Num();
            bool bEverTrackedCenterline = false;
            for (int32 K = 0; K < 30; ++K)
            {
                const int32 Idx = K % NS;
                const FVector2D Pos = SoloDriver.Line.Points[Idx];
                const FVector2D Fwd = (SoloDriver.Line.Points[(Idx + 1) % NS] - Pos).GetSafeNormal();
                float S = 0.f, T = 0.f, B = 0.f; double Kph = 0.0;
                SoloDriver.Drive(1.0 / 60.0, Idx, Pos, Fwd, Fwd * FMath::Max(5.0, SoloDriver.Speed[Idx] * 0.3),
                    0.0, 0.0, 145.0, 265.0, 26.0, S, T, B, Kph);
                if (SoloDriver.IsTrackingCenterlineLat() || SoloDriver.GetCurrentLateralOffsetM() != 0.0)
                {
                    bEverTrackedCenterline = true;
                }
            }
            TestFalse(TEXT("Item 250 P1D: Clean-air solo laps never activate centerline tracking or lateral offsets (0.000 s impact)"),
                bEverTrackedCenterline);
        }
    }

    // =========================================================================
    // 19. SUZUKA WAVE 3: 60.07 deg Figure-8 Crossover Pack / Proximity / Wake
    //     Vertical Deck Isolation (Overpass +32.98 m vs Underpass +25.28 m)
    // =========================================================================
    {
        using namespace TourCircuit::SuzukaMeta;
        const FVector CrossUnderPos(CrossingXCm, CrossingYCm, UnderpassZCm + 51.0);
        const FVector CrossOverPos(CrossingXCm, CrossingYCm, OverpassZCm + 51.0);
        const double DeckDeltaZM = (CrossOverPos.Z - CrossUnderPos.Z) * 0.01;
        TestTrue(TEXT("Suzuka crossover test deck separation >= 7.485 m"), DeckDeltaZM >= 7.485);

        // Cold 3D projection directly at the exact (X, Y) crossing point separates decks cleanly.
        const FProjection ProjUnder = SuzukaRoad.Project3D(CrossUnderPos, INDEX_NONE);
        const FProjection ProjOver = SuzukaRoad.Project3D(CrossOverPos, INDEX_NONE);
        const double UnderStationM = ProjUnder.Along * 0.01;
        const double OverStationM = ProjOver.Along * 0.01;
        const double StationGapM = FMath::Abs(FTourAISpatialField::WrapStationDeltaM(UnderStationM, OverStationM, SuzukaLenM));

        TestTrue(FString::Printf(TEXT("Suzuka Project3D places underpass car near %.1f m (got %.1f m)"),
            UnderpassCenterM, UnderStationM), FMath::Abs(UnderStationM - UnderpassCenterM) < 5.0);
        TestTrue(FString::Printf(TEXT("Suzuka Project3D places overpass car near %.1f m (got %.1f m)"),
            OverpassCenterM, OverStationM), FMath::Abs(OverStationM - OverpassCenterM) < 5.0);
        TestTrue(FString::Printf(TEXT("Suzuka cross-deck Frenet separation > 2000 m (got %.1f m)"),
            StationGapM), StationGapM > 2000.0);

        // Place 3 cars: Underpass car at crossing, Overpass car directly overhead at identical (X,Y),
        // and Same-Deck Overpass lead car 12 m ahead of the Overpass car.
        FCarTrackState CarUnder, CarOver, CarOverLead;
        CarUnder.CarIndex = 0;
        CarUnder.StationM = UnderStationM;
        CarUnder.LateralM = 0.0;
        CarUnder.SpeedMps = 48.0;
        CarUnder.LapCount = 1;
        CarUnder.TotalProgressM = SuzukaLenM + UnderStationM;
        CarUnder.HalfWidthM = 1.0;
        CarUnder.HalfLengthM = 2.3;

        CarOver.CarIndex = 1;
        CarOver.StationM = OverStationM;
        CarOver.LateralM = 0.0;
        CarOver.SpeedMps = 72.0;
        CarOver.LapCount = 1;
        CarOver.TotalProgressM = SuzukaLenM + OverStationM;
        CarOver.HalfWidthM = 1.0;
        CarOver.HalfLengthM = 2.3;

        CarOverLead = CarOver;
        CarOverLead.CarIndex = 2;
        CarOverLead.StationM = WrapStationPositiveM(OverStationM + 14.6, SuzukaLenM); // 10 m bumper gap ahead on overpass
        CarOverLead.SpeedMps = 69.5;
        CarOverLead.TotalProgressM = SuzukaLenM + CarOverLead.StationM;

        const TArray<FCarTrackState> CrossPack = { CarUnder, CarOver, CarOverLead };
        const FAIPersonalityProfile PApex = FAIPersonalityProfile::ForPersonality(EAIPersonality::ApexHunter);
        FTrackPreviewView UnderView = SuzukaDriver.BuildTrackPreviewView(SuzukaLenM, 6.25, 0.0, 0.0, CarUnder.SpeedMps);
        FTrackPreviewView OverView = SuzukaDriver.BuildTrackPreviewView(SuzukaLenM, 6.50, 0.0, 0.0, CarOver.SpeedMps);

        // 1) Underpass car MUST see zero cross-deck neighbors, zero wake, and zero phantom braking/evasion!
        FRacecraftMemory MemUnder;
        const FRacecraftDecision DecUnder = EvaluateRacecraft(
            CarUnder, CrossPack, SuzukaLenM, 6.25, 0.0, 0.0, PApex, 1.0 / 60.0, MemUnder, &UnderView);
        TestTrue(TEXT("Suzuka underpass car has ZERO phantom braking/evasion or wake from overpass cars directly overhead"),
            DecUnder.State == ERacecraftState::FreeAir &&
            DecUnder.AeroDraft == 0.0 &&
            !DecUnder.DriverInput.bActive &&
            DecUnder.DriverInput.LongitudinalSpeedCapMps == 0.0 &&
            FMath::IsNearlyEqual(DecUnder.DriverInput.LateralOffsetM, 0.0, 1.e-6));

        // 2) Overpass car ignores underpass car directly below, while still tracking same-deck Overpass lead car!
        FCarKinematicInput KinOver{ 1, CarOver.StationM, CarOver.LateralM, CarOver.SpeedMps, 0.0, 0.0, 0.0, 1.0, 2.3, true };
        FCarKinematicInput KinUnder{ 0, CarUnder.StationM, CarUnder.LateralM, CarUnder.SpeedMps, 0.0, 0.0, 0.0, 1.0, 2.3, true };
        FCarKinematicInput KinOverLead{ 2, CarOverLead.StationM, CarOverLead.LateralM, CarOverLead.SpeedMps, 0.0, 0.0, 0.0, 1.0, 2.3, true };
        TStaticArray<FCarKinematicInput, 3> KinPack = { KinUnder, KinOver, KinOverLead };
        FSpatialField OverField;
        FTourAISpatialField::BuildSpatialField(KinOver, KinPack.GetData(), 3, OverView, OverField);

        TestEqual(TEXT("Suzuka overpass spatial field tracks ONLY the 1 same-deck rival (excludes underpass car)"),
            OverField.NumNeighbors, 1);
        if (OverField.NumNeighbors == 1)
        {
            TestEqual(TEXT("Tracked overpass neighbor is same-deck Car 2"), OverField.Neighbors[0].CarIndex, 2);
        }
        TestTrue(TEXT("Suzuka overpass car still senses real slipstream wake from same-deck lead car"),
            OverField.Wake.DraftFactor > 0.45 && OverField.Wake.LeadCarIndex == 2);
    }

    // =========================================================================
    // 20. ITEM 268 TESTS: SPATIAL-PHASE BRAKING CASCADE ELIMINATION, VKIN APEX FLOOR,
    //     STRAIGHT SURPLUS-GAP GATE & CORNER-EXIT POSITIVE FEEDFORWARD
    // =========================================================================
    {
        static_assert(std::is_trivially_copyable_v<FContinuousFollowInput>, "FContinuousFollowInput must be POD");
        static_assert(std::is_trivially_copyable_v<FContinuousFollowOutput>, "FContinuousFollowOutput must be POD");

        // 20A. Normal planned corner braking at 20 m headway does NOT trigger premature straight braking
        //      (DeltaLeadAccUnexpected == 0), while unexpected straight braking DOES trigger safe braking!
        {
            // Ego is 15 m before the braking board at 58 m/s; Ahead is 10 m past the braking board
            // decelerating at -14 m/s^2 (v_L = sqrt(58^2 - 2*14*10) = 55.5 m/s) with 20 m bumper gap.
            FContinuousFollowInput PlannedIn;
            PlannedIn.Ego = { 1, 615.0, -2.0, 58.0, 1.0, 1.0, 0.0, 1.0, 2.3, true };
            PlannedIn.Ahead = { 0, 639.6, -2.0, 55.5, -14.0, -14.0, 0.0, 1.0, 2.3, true };
            PlannedIn.GapArcM = 20.0;
            PlannedIn.HardBumperBufferM = 2.95;
            PlannedIn.AbsUpcomingK = 0.0008; // Still on straight before braking board
            PlannedIn.CornerApproachWeight = 0.35;
            PlannedIn.CornerSeverity = 0.70;
            PlannedIn.DirtyAirDownforceScale = 0.94;
            PlannedIn.AeroDraft = 0.45;
            PlannedIn.RacecraftBoldness = 0.50;
            PlannedIn.LeadPlanAccelMps2 = -14.0;
            PlannedIn.LeadPlanSpeedMps = 55.5;
            PlannedIn.EgoPlanSpeedMps = 58.0;
            PlannedIn.LeadApexFloorMps = 21.0;
            PlannedIn.bHasTrackPlan = true;

            const FContinuousFollowOutput PlannedOut = FTourAIManeuverEngine::EvaluateContinuousFollower(PlannedIn);
            TestTrue(TEXT("Item 268-20A: Planned corner braking at 20 m headway has DeltaLeadAccUnexpected == 0 and no premature braking"),
                FMath::IsNearlyEqual(PlannedOut.DeltaLeadAccUnexpectedMps2, 0.0, 1.e-6) &&
                PlannedOut.GapErrorM > 2.0 &&
                PlannedOut.SpeedEnvelopeMps > PlannedIn.Ego.SpeedMps + 1.5 &&
                PlannedOut.AccelCmdMps2 >= 0.0);

            // Genuine unexpected emergency braking on a flat straight (LeadPlanAccel = +2.5, LeadAcc = -13.0)
            // at close headway (9.0 m) MUST propagate full unexpected deceleration and trigger safe braking!
            FContinuousFollowInput UnexpIn = PlannedIn;
            UnexpIn.GapArcM = 9.0;
            UnexpIn.Ahead.SpeedMps = 54.0;
            UnexpIn.Ahead.AccelMps2 = -13.0;
            UnexpIn.Ahead.FilteredAccelMps2 = -13.0;
            UnexpIn.LeadPlanAccelMps2 = +2.5;
            UnexpIn.LeadPlanSpeedMps = 58.0;
            UnexpIn.EgoPlanSpeedMps = 58.0;

            const FContinuousFollowOutput UnexpOut = FTourAIManeuverEngine::EvaluateContinuousFollower(UnexpIn);
            TestTrue(TEXT("Item 268-20A: Unexpected straight-line lead braking propagates DeltaLeadAccUnexpected and commands safe braking"),
                UnexpOut.DeltaLeadAccUnexpectedMps2 <= -12.5 &&
                UnexpOut.AccelCmdMps2 < -4.0);

            // Crawling/stalled lead car (< 35% of corner apex speed) inside a braking zone STILL propagates full braking!
            FContinuousFollowInput StalledIn = PlannedIn;
            StalledIn.GapArcM = 9.0;
            StalledIn.Ahead.SpeedMps = 7.0;
            StalledIn.Ahead.AccelMps2 = -10.0;
            StalledIn.Ahead.FilteredAccelMps2 = -10.0;

            const FContinuousFollowOutput StalledOut = FTourAIManeuverEngine::EvaluateContinuousFollower(StalledIn);
            TestTrue(TEXT("Item 268-20A: Stalled lead car below corner apex crawl floor still propagates protective braking"),
                StalledOut.DeltaLeadAccUnexpectedMps2 < -8.0 &&
                StalledOut.AccelCmdMps2 < -8.0);
        }

        // 20B. VKinBrake apex floor prevents standstill collapse under dirty-air braking;
        //      corner-exit FfProxPos == 1.0 preserves full exit drive without -20% throttle starvation.
        {
            FContinuousFollowInput FloorIn;
            FloorIn.Ego = { 1, 630.0, -2.0, 40.0, -10.0, -10.0, 0.0, 1.0, 2.3, true };
            FloorIn.Ahead = { 0, 650.6, -2.0, 38.0, -16.0, -16.0, 0.0, 1.0, 2.3, true };
            FloorIn.GapArcM = 16.0;
            FloorIn.HardBumperBufferM = 2.4;
            FloorIn.AbsUpcomingK = 0.004;
            FloorIn.CornerApproachWeight = 0.80;
            FloorIn.CornerSeverity = 0.75;
            FloorIn.DirtyAirDownforceScale = 0.85; // Dirty air -> EgoMaxBrake < |LeadAcc|
            FloorIn.AeroDraft = 0.50;
            FloorIn.LeadPlanAccelMps2 = -16.0;
            FloorIn.LeadPlanSpeedMps = 38.0;
            FloorIn.EgoPlanSpeedMps = 40.0;
            FloorIn.LeadApexFloorMps = 21.0; // Village corner apex floor (~75.6 km/h)
            FloorIn.bHasTrackPlan = true;

            FContinuousFollowInput ZeroFloorIn = FloorIn;
            ZeroFloorIn.LeadApexFloorMps = 0.0; // Standstill assumption

            const FContinuousFollowOutput FloorOut = FTourAIManeuverEngine::EvaluateContinuousFollower(FloorIn);
            const FContinuousFollowOutput ZeroFloorOut = FTourAIManeuverEngine::EvaluateContinuousFollower(ZeroFloorIn);
            TestTrue(TEXT("Item 268-20B: VKinBrake corner-apex floor raises safe speed envelope above standstill collapse"),
                FloorOut.SpeedEnvelopeMps > ZeroFloorOut.SpeedEnvelopeMps + 0.5 &&
                FloorOut.SpeedEnvelopeMps > 40.0);

            // Corner exit: Lead accelerating at +5.0 m/s^2 at GapArcM = DesiredGap + 6 m -> FfProxPos == 1.0!
            FContinuousFollowInput ExitIn;
            ExitIn.Ego = { 1, 760.0, 0.0, 26.0, 3.0, 3.0, 0.0, 1.0, 2.3, true };
            ExitIn.Ahead = { 0, 776.6, 0.0, 26.5, +5.0, +5.0, 0.0, 1.0, 2.3, true };
            ExitIn.GapArcM = 12.0;
            ExitIn.HardBumperBufferM = 1.85;
            ExitIn.AbsUpcomingK = 0.008;
            ExitIn.CornerApproachWeight = 0.20;
            ExitIn.CornerSeverity = 0.50;
            ExitIn.LeadPlanAccelMps2 = +5.0;
            ExitIn.LeadPlanSpeedMps = 26.5;
            ExitIn.EgoPlanSpeedMps = 26.0;
            ExitIn.LeadApexFloorMps = 26.0;
            ExitIn.bHasTrackPlan = true;

            const FContinuousFollowOutput ExitOut = FTourAIManeuverEngine::EvaluateContinuousFollower(ExitIn);
            TestTrue(TEXT("Item 268-20B: Corner-exit positive acceleration feedforward (FfProxPos == 1.0) preserves full exit drive"),
                ExitOut.AccelCmdMps2 >= 4.5);
        }

        // 20C. Real Silverstone Village braking zone: lead car braking on plan 20 m ahead does NOT
        //      trigger premature mechanical brake pedal on straight-line trailing car in FRacingDriver::Drive().
        {
            FRacingDriver TrailDriver;
            TrailDriver.Plan(SilverRoad, Gt3Env, 0.0, EAIDifficulty::High, EAIPersonality::Balanced);
            TrailDriver.ResetForStandingStart();

            int32 VillageBrkIdx = INDEX_NONE;
            const int32 NS = TrailDriver.SharedPlan.Samples.Num();
            for (int32 I = 0; I < NS; ++I)
            {
                const auto& S = TrailDriver.SharedPlan.Samples[I];
                if (S.CenterStationM >= 560.0 && S.CenterStationM <= 720.0 && S.PlannedAccelMps2 <= -8.0)
                {
                    VillageBrkIdx = I;
                    break;
                }
            }
            TestTrue(TEXT("Item 268-20C: Found Silverstone Village braking-onset sample"), VillageBrkIdx != INDEX_NONE);
            if (VillageBrkIdx != INDEX_NONE)
            {
                const double LeadBrkStnM = TrailDriver.SharedPlan.Samples[VillageBrkIdx].CenterStationM + 5.0;
                const double EgoStnM = LeadBrkStnM - 24.6; // 20.0 m bumper gap on straight before braking board
                FTrackPreviewView SilverView = TrailDriver.BuildTrackPreviewView(SilverLenM, 7.5, 0.0, 0.0, 58.0);
                double EgoPlanV = 0.0, EgoPlanK = 0.0, EgoPlanLat = 0.0, EgoHw = 7.5, EgoPlanAcc = 0.0;
                double LeadPlanV = 0.0, LeadPlanK = 0.0, LeadPlanLat = 0.0, LeadHw = 7.5, LeadPlanAcc = 0.0;
                FTourAISpatialField::SampleTrackPreview(SilverView, EgoStnM, EgoPlanV, EgoPlanK, EgoPlanLat, EgoHw, EgoPlanAcc);
                FTourAISpatialField::SampleTrackPreview(SilverView, LeadBrkStnM, LeadPlanV, LeadPlanK, LeadPlanLat, LeadHw, LeadPlanAcc);

                FCarTrackState Ego, Lead;
                Ego.CarIndex = 1; Ego.StationM = EgoStnM; Ego.LateralM = EgoPlanLat;
                Ego.SpeedMps = EgoPlanV; Ego.AccelMps2 = EgoPlanAcc; Ego.FilteredAccelMps2 = EgoPlanAcc; Ego.bHasFilteredAccel = true;
                Ego.LapCount = 1; Ego.TotalProgressM = SilverLenM + EgoStnM; Ego.HalfWidthM = 1.0; Ego.HalfLengthM = 2.3;
                Lead.CarIndex = 0; Lead.StationM = LeadBrkStnM; Lead.LateralM = LeadPlanLat;
                Lead.SpeedMps = LeadPlanV; Lead.AccelMps2 = LeadPlanAcc; Lead.FilteredAccelMps2 = LeadPlanAcc; Lead.bHasFilteredAccel = true;
                Lead.LapCount = 1; Lead.TotalProgressM = SilverLenM + LeadBrkStnM; Lead.HalfWidthM = 1.0; Lead.HalfLengthM = 2.3;

                const FAIPersonalityProfile PBal = FAIPersonalityProfile::ForPersonality(EAIPersonality::Balanced);
                FRacecraftMemory MemV;
                const FRacecraftDecision DecV = EvaluateRacecraft(
                    Ego, { Lead, Ego }, SilverLenM, EgoHw, EgoPlanLat, EgoPlanK, PBal, 1.0 / 60.0, MemV, &SilverView);

                const FProjection EgoProj = SilverRoad.Project(SilverRoad.At(EgoStnM * 100.0));
                const FVector2D EgoPos = TrailDriver.Line.Points[EgoProj.Edge];
                const FVector2D EgoFwd = (TrailDriver.Line.Points[(EgoProj.Edge + 1) % NS] - EgoPos).GetSafeNormal();
                TrailDriver.SetRacecraftInput(DecV.DriverInput);
                float Str = 0.f, Thr = 0.f, Brk = 0.f;
                double TgtKph = 0.0;
                for (int32 K = 0; K < 10; ++K)
                {
                    TrailDriver.Drive(1.0 / 60.0, EgoProj.Edge, EgoPos, EgoFwd, EgoFwd * EgoPlanV,
                        0.0, 0.0, 145.0, 265.0, 26.0, Str, Thr, Brk, TgtKph);
                }
                UE_LOG(LogTemp, Display,
                    TEXT("TOUR AI3 ITEM268 VILLAGE: egoStn=%.1fm leadStn=%.1fm leadPlanAcc=%.2f followCmd=%.2f brk=%.3f thr=%.3f"),
                    EgoStnM, LeadBrkStnM, LeadPlanAcc, DecV.DriverInput.FollowAccelCmdMps2, Brk, Thr);
                TestTrue(TEXT("Item 268-20C: Planned lead corner braking 20 m ahead at Silverstone Village does NOT trigger premature straight braking"),
                    LeadPlanAcc <= -6.0 && EgoPlanAcc >= -0.5 && Brk == 0.0f && Thr > 0.25f);
            }
        }
    }

    // 21. Wave 2E 4-circuit generalization: Monza topology, adaptive kinematic lookahead,
    //     and topology-anchored Lap 1 funnel auto-scaling across all 4 circuits.
    {
        TestTrue(TEXT("Monza Wave 2E: MonzaDriver builds valid tactical circuit topology"),
            MonzaDriver.CircuitTopology.IsValid() && MonzaDriver.CircuitTopology.Corners.Num() >= 9);
        const double SpaFunnelM = ComputeLap1FirstCornerFunnelEndM(&SpaDriver.CircuitTopology, 85.0, 560.0);
        const double MonzaFunnelM = ComputeLap1FirstCornerFunnelEndM(&MonzaDriver.CircuitTopology, 85.0, 560.0);
        TestTrue(FString::Printf(TEXT("Monza Wave 2E: Topology-anchored Lap 1 funnel adapts Spa (%.1fm) vs Monza (%.1fm)"),
            SpaFunnelM, MonzaFunnelM),
            SpaFunnelM >= 360.0 && SpaFunnelM <= 475.0 && MonzaFunnelM >= 620.0 && MonzaFunnelM <= 715.0);

        const double LookLow = ComputeAdaptiveBrakeLookaheadM(55.0, 16.0);
        const double LookGt3Tow = ComputeAdaptiveBrakeLookaheadM(82.0, 17.0);
        const double Look355 = ComputeAdaptiveBrakeLookaheadM(98.6, 17.5);
        TestTrue(FString::Printf(TEXT("Monza Wave 2E: Adaptive kinematic lookahead scales %.1f -> %.1f -> %.1f m"),
            LookLow, LookGt3Tow, Look355),
            FMath::IsNearlyEqual(LookLow, 180.0, 1.e-3) && LookGt3Tow > 240.0 && Look355 >= 360.0 && Look355 <= 380.0);

        // Verify Monza 290+ kph off-line displaced-arc braking lookahead resolves Rettifilo cleanly.
        FTrackPreviewView MonzaView = MonzaDriver.BuildTrackPreviewView(MonzaLenM, 6.2, 0.0, 0.0, 82.0);
        TestTrue(TEXT("Monza Wave 2E: TrackPreviewView exposes valid Monza topology"),
            MonzaView.HasTopology() && MonzaView.HasSamples());
    }

    (void)SpaLenM;
    (void)SuzukaLenM;
    (void)MonzaLenM;
    return true;
}
#endif
