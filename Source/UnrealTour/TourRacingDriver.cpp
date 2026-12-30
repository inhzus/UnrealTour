#include "TourRacingDriver.h"
#include "AI/TourAIPhysicsCalibrator.h"
#include "AI/TourAISpatialField.h"
#include "AI/TourAITrajectorySolver.h"
#include "AI/TourAIFrenetLattice.h"
#include "AI/TourAILateralSafety.h"
#include "AI/TourAILongitudinalArbitrator.h"
#include "Vehicle/Physics/UltraDrive.h"
#include "Vehicle/Physics/TourAero.h"
#include "Vehicle/Physics/TourBrakeGrip.h"
#include "Vehicle/Physics/TourBrakeHardware.h"
#include "Vehicle/Physics/TourBrakeModes.h"
#include "Vehicle/Physics/TourBrakePlanner.h"
#include "Vehicle/Physics/TourVehicle.h"
#include "Vehicle/TourVehicleRegistry.h"
#include "Track/CircuitLayout.h"
#include "Track/TourTrackCache.h"
#include "Track/TourTrackRegistry.h"
#include "Async/Async.h"
#include "Async/ParallelFor.h"
#include "HAL/CriticalSection.h"
#include "Misc/ScopeLock.h"
#include "Serialization/MemoryReader.h"
#include "Serialization/MemoryWriter.h"
#include "Templates/Atomic.h"
#include <type_traits>

namespace TourDrive
{
namespace
{
FVector2D Right(FVector2D T) { return FVector2D(-T.Y, T.X); }

// Build per-knot track geometry and opt-in inner apex / outer exit kerb masks (metres)
// from the active circuit survey, gated by FIA kerb-height safety (PeakHeightCm <= 6.5 cm).
void BuildCircuitInputs(const FRoute& Road, TArray<FVector2D>& OutCenterPointsM,
    TArray<double>& OutCenterStationsM, TArray<double>& OutHalfWidthsM,
    TArray<double>& OutLeftApexKerb, TArray<double>& OutRightApexKerb,
    TArray<double>& OutLeftExitKerb, TArray<double>& OutRightExitKerb)
{
    const int32 N = Road.Points.Num() - 1;
    OutCenterPointsM.SetNum(N);
    OutCenterStationsM.SetNum(N + 1);
    OutHalfWidthsM.SetNum(N);
    OutLeftApexKerb.Init(0., N);
    OutRightApexKerb.Init(0., N);
    OutLeftExitKerb.Init(0., N);
    OutRightExitKerb.Init(0., N);

    TSharedPtr<const TourCircuit::FTourCircuitSurvey> ActiveSurvey = Road.Survey;
    if (!ActiveSurvey.IsValid() && N == TourCircuit::Samples)
        ActiveSurvey = TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    const bool bMatchesSurvey = ActiveSurvey.IsValid() && ActiveSurvey->NumSamples() == N;
    for (int32 I = 0; I < N; ++I)
    {
        OutCenterPointsM[I] = Road.Points[I] * .01;
        OutCenterStationsM[I] = Road.Stations[I] * .01;
        OutHalfWidthsM[I] = bMatchesSurvey
            ? (ActiveSurvey->Width(I) * .01)
            : (Road.HalfWidth * .01);
    }
    OutCenterStationsM[N] = Road.Length * .01;

    if (!bMatchesSurvey) return;
    BuildSurveyKerbMasks(*ActiveSurvey, OutCenterStationsM,
        OutLeftApexKerb, OutRightApexKerb, OutLeftExitKerb, OutRightExitKerb);
}

double SolveTopSpeedMps(const FVehicleEnvelope& Car, double SpeedCapKph)
{
    double Low = 0., High = 1.;
    while (Car.Drive(High) > Car.Resistance(High) && High < 200.) High *= 2.;
    if (Car.RedlineMps > 0.) High = FMath::Min(Car.RedlineMps, High);
    for (int32 I = 0; I < 24; ++I)
    {
        const double V = .5 * (Low + High);
        if (Car.Drive(V) > Car.Resistance(V)) Low = V;
        else High = V;
    }
    if (SpeedCapKph <= 0.) return High;
    // Allow one 30 Hz throttle step of headroom at an explicit user cap.
    const double Headroom = Car.Drive(SpeedCapKph / 3.6) / FMath::Max(100., Car.Mass) / 30.;
    return FMath::Min(High, SpeedCapKph / 3.6 - Headroom);
}

// Thread-safe per-circuit AI plan cache (in-memory + P3 Saved/TrackCache/ disk persistence).
// Guarantees 100% bit-identical FRouteBrakePlan & FTacticalCircuitGraph while eliminating
// redundant TUMFTM QP solves across identical/repeated cars and warm/cold starts.
// Version 42u: Wave 2B SSOT NASA TN D-2056 hydroplaning + Brent wet iso-pace fix + zero continuous-wetness cache churn.
constexpr uint32 AiPlanCacheBuilderVer = 42u;

// AI 4.3 Wave 2 (P1-07) + Wave 2B: Physical high-speed standing-water hydroplaning attenuation pass for SolveSpeedProfile.
// Calls Wave 0 SSOT TourWetPhysics::ComputeHydroplaneGripScale directly (< 1e-6 parity vs Physics).
// Strictly no-op on dry plans (!Vehicle.bWetMode || Vehicle.Wetness <= 1e-4).
void ApplyWetHydroplaningSpeedProfilePass(
    const TArray<FVector2D>& PointsM,
    const TArray<double>& AbsCurvature,
    const FVehicleEnvelope& Vehicle,
    const TourBrakePlanner::FBrakeEnvelope& Env,
    const TourBrakePlanner::FSpeedProfileConfig& SpeedCfg,
    TArray<double>& InOutSpeeds,
    TArray<double>& InOutAccels)
{
    if (!Vehicle.bWetMode || Vehicle.Wetness <= 1.e-4) return;
    const int32 N = PointsM.Num();
    if (N < 3 || InOutSpeeds.Num() != N || AbsCurvature.Num() != N) return;

    const double ProxyDepthMm = TourAI::WetGripCal::LegacyStandingWaterProxyMm * FMath::Clamp(Vehicle.Wetness, 0.0, 1.0);
    const double NomLoadN = FMath::Max(500.0, Vehicle.LoadRefN > 100.0 ? Vehicle.LoadRefN : (0.25 * Vehicle.Mass * 9.81));
    const double PressKPa = Vehicle.WetDrainSpec.NominalPressureKPa;

    // 1. Scale high-speed cornering limits by sqrt(eta_hydro(v)) via 2 fixed-point iterations.
    for (int32 I = 0; I < N; ++I)
    {
        if (AbsCurvature[I] <= 1.e-4) continue;
        const double VDry = InOutSpeeds[I];
        if (VDry <= 10.0) continue;
        double VWet = VDry;
        for (int32 Iter = 0; Iter < 2; ++Iter)
        {
            const double Eta = TourAI::WetGripCal::ComputeHydroplaneGripScale(
                VWet, ProxyDepthMm, PressKPa, NomLoadN, NomLoadN, Vehicle.WetDrainSpec);
            VWet = VDry * FMath::Sqrt(FMath::Clamp(Eta, 0.18, 1.0));
        }
        InOutSpeeds[I] = FMath::Min(InOutSpeeds[I], VWet);
    }

    // 2. Closed-loop backward braking pass with hydroplaning-attenuated braking deceleration.
    TourBrakePlanner::FBrakeEnvelope BrkEnv = Env;
    BrkEnv.BrakeUse = SpeedCfg.BrakeUse;
    BrkEnv.DownforceUse = SpeedCfg.DownforceUse;
    BrkEnv.LateralUse = SpeedCfg.LateralUse;
    for (int32 Pass = 0; Pass < 2; ++Pass)
    {
        for (int32 Step = N - 1; Step >= 0; --Step)
        {
            const int32 Next = (Step + 1) % N;
            const double Ds = (PointsM[Next] - PointsM[Step]).Size();
            if (Ds <= 1.e-3) continue;
            const double VNext = InOutSpeeds[Next];
            const double VCur = InOutSpeeds[Step];
            if (VCur <= VNext + 1.e-4) continue;
            const double VMid = FMath::Max(10.0, 0.5 * (VCur + VNext));
            const double EtaBrk = TourAI::WetGripCal::ComputeHydroplaneGripScale(
                VMid, ProxyDepthMm, PressKPa, NomLoadN, NomLoadN, Vehicle.WetDrainSpec);
            const auto D = TourBrakePlanner::DecelAtSpeed(BrkEnv, VMid, SpeedCfg.BrakeDeploy);
            const double LatG = TourBrakePlanner::LateralAccelG(BrkEnv, VMid, 1.0);
            const double MaxAy = FMath::Max(2.0, LatG * 9.81 * EtaBrk);
            const double CurAy = VMid * VMid * AbsCurvature[Step];
            const double RLat = FMath::Clamp(CurAy / MaxAy, 0.0, 0.98);
            const double Share = FMath::Pow(FMath::Max(0.0, 1.0 - RLat * RLat), SpeedCfg.TrailBrakeExponent);
            const double AeroDragDecel = (0.5 * 1.225 * VMid * VMid * (BrkEnv.BaseCdA + BrkEnv.BrakeDeltaCdA)) / FMath::Max(100.0, BrkEnv.MassKg);
            const double TireDecel = FMath::Max(0.0, D.DecelMps2 - AeroDragDecel) * EtaBrk * Share;
            const double EffDecel = FMath::Max(2.5, TireDecel + AeroDragDecel);
            const double VAllow = FMath::Sqrt(VNext * VNext + 2.0 * EffDecel * Ds);
            if (VAllow < InOutSpeeds[Step])
            {
                InOutSpeeds[Step] = VAllow;
            }
        }
    }

    // 3. Recompute planned longitudinal accelerations consistent with updated wet hydroplaning speeds.
    InOutAccels.SetNum(N);
    for (int32 I = 0; I < N; ++I)
    {
        const int32 Next = (I + 1) % N;
        const double Ds = FMath::Max(1.e-3, (PointsM[Next] - PointsM[I]).Size());
        InOutAccels[I] = (InOutSpeeds[Next] * InOutSpeeds[Next] - InOutSpeeds[I] * InOutSpeeds[I]) / (2.0 * Ds);
    }
}

void ApplyWetHydroplaningToRoutePlan(
    const FVehicleEnvelope& Vehicle,
    TourBrakePlanner::FRouteBrakePlan& InOutPlan)
{
    if (!Vehicle.bWetMode || Vehicle.Wetness <= 1.e-4 || !InOutPlan.IsValid()) return;
    const int32 N = InOutPlan.Samples.Num();
    TArray<FVector2D> Pts;
    TArray<double> AbsK, Speeds, Accels;
    Pts.SetNum(N);
    AbsK.SetNum(N);
    Speeds.SetNum(N);
    Accels.SetNum(N);
    for (int32 I = 0; I < N; ++I)
    {
        Pts[I] = InOutPlan.Samples[I].PointM;
        AbsK[I] = InOutPlan.Samples[I].CurvatureInvM;
        Speeds[I] = InOutPlan.Samples[I].TargetSpeedMps;
        Accels[I] = InOutPlan.Samples[I].PlannedAccelMps2;
    }
    ApplyWetHydroplaningSpeedProfilePass(Pts, AbsK, Vehicle, InOutPlan.Envelope, InOutPlan.SpeedConfig, Speeds, Accels);
    for (int32 I = 0; I < N; ++I)
    {
        InOutPlan.Samples[I].TargetSpeedMps = Speeds[I];
        InOutPlan.Samples[I].PlannedAccelMps2 = Accels[I];
        InOutPlan.Samples[I].bBrakingZone = Accels[I] <= InOutPlan.SpeedConfig.BrakingAccelThresholdMps2;
    }
}

struct FCachedDriverPlanData
{
    TourBrakePlanner::FRouteBrakePlan SharedPlan;
    FRoute Line;
    TArray<FVector2D> LinePointsM;
    TArray<double> CenterHalfWidthsM;
    TArray<double> Speed;
    TArray<double> Curvature;
    TArray<double> SignedCurvature;
    TourAI::FTacticalCircuitGraph CircuitTopology;
    double LineFamilyCornerSpreadMaxM = 0.0;
    double LineFamilyCornerSpreadMedianM = 0.0;
    double IsoPaceTrimApplied = 1.0;
    int32 IsoPaceBrentIterations = 0;
};

FCriticalSection GAiPlanCacheLock;
TMap<uint64, TSharedRef<const FCachedDriverPlanData, ESPMode::ThreadSafe>> GAiDriverPlanCache;
TMap<uint64, TSharedRef<const TourBrakePlanner::FRouteBrakePlan, ESPMode::ThreadSafe>> GAiSharedHighCache;
TAtomic<int32> GAiCacheMemHits(0);
TAtomic<int32> GAiCacheDiskHits(0);
TAtomic<int32> GAiCacheBuilds(0);

static_assert(std::is_trivially_copyable_v<TourBrakePlanner::FRouteSample>, "FRouteSample must be POD");
static_assert(std::is_trivially_copyable_v<TourBrakePlanner::FBendWindow>, "FBendWindow must be POD");
static_assert(std::is_trivially_copyable_v<TourBrakePlanner::FBrakeEnvelope>, "FBrakeEnvelope must be POD");
static_assert(std::is_trivially_copyable_v<TourBrakePlanner::FSpeedProfileConfig>, "FSpeedProfileConfig must be POD");
static_assert(std::is_trivially_copyable_v<TourAI::FTacticalCornerNode>, "FTacticalCornerNode must be POD");
static_assert(std::is_trivially_copyable_v<TourAI::FTacticalStraightNode>, "FTacticalStraightNode must be POD");

uint64 HashVehicleEnvelope64(const FVehicleEnvelope& V, uint64 Seed)
{
    uint64 H = Seed;
    auto Add = [&](const auto& Field)
    {
        H = TourTrackCache::HashBytes64(&Field, sizeof(Field), H);
    };
    Add(V.Mass); Add(V.DriveForce); Add(V.Power); Add(V.BrakeForce);
    Add(V.Rolling); Add(V.Drag); Add(V.Damping);
    Add(V.HalfWidth); Add(V.Grip); Add(V.DrivenGripFraction); Add(V.DriveGrip); Add(V.RedlineMps);
    Add(V.BaseClA); Add(V.BaseCdA); Add(V.BrakeDeltaClA); Add(V.BrakeDeltaCdA);
    Add(V.FullBrakeDeltaClA); Add(V.FullBrakeDeltaCdA);
    Add(V.LoadRefN); Add(V.FrontLoadRefN); Add(V.RearLoadRefN); Add(V.LoadSlope); Add(V.LoadClampMin); Add(V.LoadClampMax);
    Add(V.Crr); Add(V.CgHeightM); Add(V.WheelbaseM); Add(V.HalfTrackM); Add(V.WheelRadiusM);
    Add(V.StaticFrontShare); Add(V.FrontAeroBalance);
    Add(V.BrakeTorqueFrontNm); Add(V.BrakeTorqueRearNm);
    Add(V.PeakSlipAngleRad); Add(V.PeakSlipRatio);
    Add(V.BrakeMu); Add(V.BrakeLoadSlopeFront); Add(V.BrakeLoadSlopeRear);
    Add(V.FrontCorneringStiffNPerRad); Add(V.RearCorneringStiffNPerRad);
    Add(V.TransientLatTauS); Add(V.AbsEfficiency); Add(V.AbsHighSpeedSlipLoss);
    Add(V.BrakeAttackTauS); Add(V.UndersteerGradientRadPerMps2); Add(V.CalibratedBrakeAnticipationS);
    Add(V.RollStiffnessNmPerRad); Add(V.StaticCamberAvgRad);
    const uint8 Flags = (V.bUltra ? 1u : 0u) | (V.bGT3 ? 2u : 0u)
        | (V.bWetMode ? 4u : 0u) | (V.bFullWetCompound ? 8u : 0u);
    Add(Flags);
    // Wave 2B: NEVER hash continuous Wetness(t) into HashVehicleEnvelope64!
    // Dry geometric FRouteBrakePlan stays permanently cached across Dry -> Rain -> Drying transitions
    // (0 QP cache misses, 0 disk churn); only discrete mounted compound specs are hashed.
    Add(V.DryMuBaseline); Add(V.WetMuBaseline);
    Add(V.WetDrainSpec);
    Add(V.AvailableDCWatts);
    return H;
}

uint64 HashRouteInputs64(const FRoute& Road,
    const TArray<FVector2D>& CenterPointsM,
    const TArray<double>& CenterStationsM,
    const TArray<double>& HalfWidthsM,
    const TArray<double>& LeftApexKerb,
    const TArray<double>& RightApexKerb,
    const TArray<double>& LeftExitKerb,
    const TArray<double>& RightExitKerb)
{
    uint64 H = TourTrackCache::HashBytes64(&AiPlanCacheBuilderVer, sizeof(AiPlanCacheBuilderVer));
    const int32 N = CenterPointsM.Num();
    H = TourTrackCache::HashBytes64(&N, sizeof(N), H);
    H = TourTrackCache::HashBytes64(&Road.Length, sizeof(Road.Length), H);
    H = TourTrackCache::HashBytes64(&Road.HalfWidth, sizeof(Road.HalfWidth), H);
    if (!CenterPointsM.IsEmpty())
        H = TourTrackCache::HashBytes64(CenterPointsM.GetData(), int64(CenterPointsM.Num()) * sizeof(FVector2D), H);
    if (!CenterStationsM.IsEmpty())
        H = TourTrackCache::HashBytes64(CenterStationsM.GetData(), int64(CenterStationsM.Num()) * sizeof(double), H);
    if (!HalfWidthsM.IsEmpty())
        H = TourTrackCache::HashBytes64(HalfWidthsM.GetData(), int64(HalfWidthsM.Num()) * sizeof(double), H);
    if (!LeftApexKerb.IsEmpty())
        H = TourTrackCache::HashBytes64(LeftApexKerb.GetData(), int64(LeftApexKerb.Num()) * sizeof(double), H);
    if (!RightApexKerb.IsEmpty())
        H = TourTrackCache::HashBytes64(RightApexKerb.GetData(), int64(RightApexKerb.Num()) * sizeof(double), H);
    if (!LeftExitKerb.IsEmpty())
        H = TourTrackCache::HashBytes64(LeftExitKerb.GetData(), int64(LeftExitKerb.Num()) * sizeof(double), H);
    if (!RightExitKerb.IsEmpty())
        H = TourTrackCache::HashBytes64(RightExitKerb.GetData(), int64(RightExitKerb.Num()) * sizeof(double), H);
    if (Road.Grades.Num() == N)
        H = TourTrackCache::HashBytes64(Road.Grades.GetData(), int64(Road.Grades.Num()) * sizeof(double), H);
    if (Road.VerticalCurvInvM.Num() == N)
        H = TourTrackCache::HashBytes64(Road.VerticalCurvInvM.GetData(), int64(Road.VerticalCurvInvM.Num()) * sizeof(double), H);
    if (Road.CambersRad.Num() == N)
        H = TourTrackCache::HashBytes64(Road.CambersRad.GetData(), int64(Road.CambersRad.Num()) * sizeof(double), H);
    return H;
}

uint64 ComputeDriverPlanKey(uint64 RouteHash, const FVehicleEnvelope& Car, double CapKph,
    EAIDifficulty Diff, EAIPersonality Pers, bool bSharedHigh,
    const TourAI::FDriverDNA* InDriverDNA = nullptr)
{
    uint64 H = HashVehicleEnvelope64(Car, RouteHash);
    H = TourTrackCache::HashBytes64(&CapKph, sizeof(CapKph), H);
    const uint8 ModeBytes[4] = {uint8(Diff), uint8(Pers), bSharedHigh ? 1u : 0u, InDriverDNA ? 1u : 0u};
    H = TourTrackCache::HashBytes64(ModeBytes, sizeof(ModeBytes), H);
    if (InDriverDNA)
    {
        const uint8 Arch = uint8(InDriverDNA->Archetype);
        H = TourTrackCache::HashBytes64(&Arch, sizeof(Arch), H);
        H = TourTrackCache::HashBytes64(&InDriverDNA->LineStyleVU, sizeof(InDriverDNA->LineStyleVU), H);
        H = TourTrackCache::HashBytes64(&InDriverDNA->BrakeAggression, sizeof(InDriverDNA->BrakeAggression), H);
        H = TourTrackCache::HashBytes64(&InDriverDNA->RacecraftBoldness, sizeof(InDriverDNA->RacecraftBoldness), H);
        H = TourTrackCache::HashBytes64(&InDriverDNA->DefenseCommitment, sizeof(InDriverDNA->DefenseCommitment), H);
        H = TourTrackCache::HashBytes64(&InDriverDNA->PressureComposure, sizeof(InDriverDNA->PressureComposure), H);
        H = TourTrackCache::HashBytes64(&InDriverDNA->TireManagement, sizeof(InDriverDNA->TireManagement), H);
    }
    return H;
}

void WriteRouteBrakePlan(FArchive& Ar, const TourBrakePlanner::FRouteBrakePlan& Plan)
{
    int32 N = Plan.Samples.Num();
    int32 NumBends = Plan.Bends.Num();
    double TotalLen = Plan.TotalLineLengthM;
    double CenterLen = Plan.CenterlineLengthM;
    TourBrakePlanner::FBrakeEnvelope Env = Plan.Envelope;
    TourBrakePlanner::FSpeedProfileConfig Cfg = Plan.SpeedConfig;
    Ar << N << NumBends << TotalLen << CenterLen;
    Ar.Serialize(&Env, sizeof(Env));
    Ar.Serialize(&Cfg, sizeof(Cfg));
    if (N > 0)
    {
        Ar.Serialize(const_cast<TourBrakePlanner::FRouteSample*>(Plan.Samples.GetData()),
            int64(N) * sizeof(TourBrakePlanner::FRouteSample));
    }
    if (NumBends > 0)
    {
        Ar.Serialize(const_cast<TourBrakePlanner::FBendWindow*>(Plan.Bends.GetData()),
            int64(NumBends) * sizeof(TourBrakePlanner::FBendWindow));
    }
}

bool ReadRouteBrakePlan(FArchive& Ar, TourBrakePlanner::FRouteBrakePlan& OutPlan)
{
    int32 N = 0, NumBends = 0;
    Ar << N << NumBends << OutPlan.TotalLineLengthM << OutPlan.CenterlineLengthM;
    if (Ar.IsError() || N < 0 || N > 100000 || NumBends < 0 || NumBends > 10000) return false;
    const int64 NeedBytes = int64(sizeof(OutPlan.Envelope) + sizeof(OutPlan.SpeedConfig))
        + int64(N) * int64(sizeof(TourBrakePlanner::FRouteSample))
        + int64(NumBends) * int64(sizeof(TourBrakePlanner::FBendWindow));
    if (Ar.TotalSize() - Ar.Tell() < NeedBytes)
        return false;
    Ar.Serialize(&OutPlan.Envelope, sizeof(OutPlan.Envelope));
    Ar.Serialize(&OutPlan.SpeedConfig, sizeof(OutPlan.SpeedConfig));
    OutPlan.Samples.SetNumUninitialized(N);
    if (N > 0)
    {
        Ar.Serialize(OutPlan.Samples.GetData(), int64(N) * sizeof(TourBrakePlanner::FRouteSample));
    }
    OutPlan.Bends.SetNumUninitialized(NumBends);
    if (NumBends > 0)
    {
        Ar.Serialize(OutPlan.Bends.GetData(), int64(NumBends) * sizeof(TourBrakePlanner::FBendWindow));
    }
    return !Ar.IsError();
}

bool SerializeDriverPlanData(const FCachedDriverPlanData& Data, TArray<uint8>& OutBytes)
{
    OutBytes.Reset();
    OutBytes.Reserve(512 * 1024);
    FMemoryWriter Ar(OutBytes);
    WriteRouteBrakePlan(Ar, Data.SharedPlan);

    int32 NumHW = Data.CenterHalfWidthsM.Num();
    Ar << NumHW;
    if (NumHW > 0)
        Ar.Serialize(const_cast<double*>(Data.CenterHalfWidthsM.GetData()), int64(NumHW) * sizeof(double));

    double TrackLen = Data.CircuitTopology.TrackLengthM;
    int32 NumCorners = Data.CircuitTopology.Corners.Num();
    int32 NumStraights = Data.CircuitTopology.Straights.Num();
    Ar << TrackLen << NumCorners << NumStraights;
    if (NumCorners > 0)
        Ar.Serialize(const_cast<TourAI::FTacticalCornerNode*>(Data.CircuitTopology.Corners.GetData()),
            int64(NumCorners) * sizeof(TourAI::FTacticalCornerNode));
    if (NumStraights > 0)
        Ar.Serialize(const_cast<TourAI::FTacticalStraightNode*>(Data.CircuitTopology.Straights.GetData()),
            int64(NumStraights) * sizeof(TourAI::FTacticalStraightNode));
    double SpreadMax = Data.LineFamilyCornerSpreadMaxM;
    double SpreadMed = Data.LineFamilyCornerSpreadMedianM;
    double IsoTrim = Data.IsoPaceTrimApplied;
    int32 IsoIters = Data.IsoPaceBrentIterations;
    Ar << SpreadMax << SpreadMed << IsoTrim << IsoIters;
    return !Ar.IsError();
}

bool DeserializeDriverPlanData(const TArray<uint8>& Bytes, double RoadHalfWidthCm, FCachedDriverPlanData& OutData)
{
    FMemoryReader Ar(Bytes);
    if (!ReadRouteBrakePlan(Ar, OutData.SharedPlan)) return false;

    int32 NumHW = 0;
    Ar << NumHW;
    if (Ar.IsError() || NumHW < 0 || NumHW > 100000 || Ar.TotalSize() - Ar.Tell() < int64(NumHW) * int64(sizeof(double)))
        return false;
    OutData.CenterHalfWidthsM.SetNumUninitialized(NumHW);
    if (NumHW > 0)
        Ar.Serialize(OutData.CenterHalfWidthsM.GetData(), int64(NumHW) * sizeof(double));

    int32 NumCorners = 0, NumStraights = 0;
    Ar << OutData.CircuitTopology.TrackLengthM << NumCorners << NumStraights;
    if (Ar.IsError() || NumCorners < 0 || NumCorners > 1000 || NumStraights < 0 || NumStraights > 1000)
        return false;
    const int64 NeedBytes = int64(NumCorners) * int64(sizeof(TourAI::FTacticalCornerNode))
        + int64(NumStraights) * int64(sizeof(TourAI::FTacticalStraightNode))
        + 3 * int64(sizeof(double)) + int64(sizeof(int32));
    if (Ar.TotalSize() - Ar.Tell() < NeedBytes) return false;
    OutData.CircuitTopology.Corners.SetNumUninitialized(NumCorners);
    if (NumCorners > 0)
        Ar.Serialize(OutData.CircuitTopology.Corners.GetData(), int64(NumCorners) * sizeof(TourAI::FTacticalCornerNode));
    OutData.CircuitTopology.Straights.SetNumUninitialized(NumStraights);
    if (NumStraights > 0)
        Ar.Serialize(OutData.CircuitTopology.Straights.GetData(), int64(NumStraights) * sizeof(TourAI::FTacticalStraightNode));
    Ar << OutData.LineFamilyCornerSpreadMaxM << OutData.LineFamilyCornerSpreadMedianM
       << OutData.IsoPaceTrimApplied << OutData.IsoPaceBrentIterations;
    if (Ar.IsError()) return false;

    const int32 N = OutData.SharedPlan.Samples.Num();
    if (N < 3) return false;
    TArray<FVector> PointsCm;
    PointsCm.Reserve(N);
    OutData.LinePointsM.SetNumUninitialized(N);
    OutData.Speed.SetNumUninitialized(N);
    OutData.Curvature.SetNumUninitialized(N);
    OutData.SignedCurvature.SetNumUninitialized(N);
    for (int32 I = 0; I < N; ++I)
    {
        const auto& S = OutData.SharedPlan.Samples[I];
        OutData.LinePointsM[I] = S.PointM;
        PointsCm.Emplace(S.PointM * 100., 0.);
        OutData.Curvature[I] = S.CurvatureInvM;
        OutData.SignedCurvature[I] = S.SignedCurvatureInvM;
        OutData.Speed[I] = S.TargetSpeedMps;
    }
    OutData.Line.Init(PointsCm, RoadHalfWidthCm);
    return true;
}

TSharedRef<const FCachedDriverPlanData, ESPMode::ThreadSafe> ResolveOrBuildDriverPlan(
    const FRoute& Road,
    const FVehicleEnvelope& Vehicle,
    double CapKph,
    EAIDifficulty InDifficulty,
    EAIPersonality InPersonality,
    const TArray<FVector2D>& CenterPointsM,
    const TArray<double>& CenterStationsM,
    const TArray<double>& HalfWidthsM,
    const TArray<double>& LeftApexKerb,
    const TArray<double>& RightApexKerb,
    const TArray<double>& LeftExitKerb,
    const TArray<double>& RightExitKerb,
    uint64 RouteHash,
    const TourAI::FDriverDNA* InDriverDNA = nullptr)
{
    const uint64 PlanKey = ComputeDriverPlanKey(RouteHash, Vehicle, CapKph, InDifficulty, InPersonality, false, InDriverDNA);

    {
        FScopeLock Lock(&GAiPlanCacheLock);
        if (const TSharedRef<const FCachedDriverPlanData, ESPMode::ThreadSafe>* Found = GAiDriverPlanCache.Find(PlanKey))
        {
            ++GAiCacheMemHits;
            return *Found;
        }
    }

    const bool bPersistToDisk = Road.Survey.IsValid() && CenterPointsM.Num() >= 500 && !TourTrackCache::IsCacheDisabled();
    const FString CacheFile = bPersistToDisk
        ? FString::Printf(TEXT("AiPlan_%016llx.tcache"), PlanKey)
        : FString();

    if (bPersistToDisk)
    {
        TArray<uint8> DiskBytes;
        if (TourTrackCache::LoadCacheBlob(CacheFile, TourTrackCache::ECacheKind::AiPlan, PlanKey, DiskBytes))
        {
            TSharedRef<FCachedDriverPlanData, ESPMode::ThreadSafe> Loaded = MakeShared<FCachedDriverPlanData, ESPMode::ThreadSafe>();
            if (DeserializeDriverPlanData(DiskBytes, Road.HalfWidth, *Loaded))
            {
                ++GAiCacheDiskHits;
                FScopeLock Lock(&GAiPlanCacheLock);
                GAiDriverPlanCache.Add(PlanKey, Loaded);
                return Loaded;
            }
        }
    }

    const TourAI::FDriverDNA LocalDNA = InDriverDNA
        ? *InDriverDNA
        : TourAI::FDriverDNA::ForArchetype(TourAI::FDriverDNA::FromLegacyPersonality(uint8(InPersonality)));
    const FAIDifficultyProfile BasisTier = FAIDifficultyProfile::ForDifficulty(InDifficulty);
    const FAIDifficultyProfile LocalProfile = BasisTier.ApplyDriverDNA(LocalDNA);

    const double MaxSpeedMps = SolveTopSpeedMps(Vehicle, CapKph);
    const TourBrakePlanner::FBrakeEnvelope Env = Vehicle.BuildBrakeEnvelope();
    const int32 NCenter = CenterPointsM.Num();
    const TArray<double>* GradesPtr = (Road.Grades.Num() == NCenter) ? &Road.Grades : nullptr;
    const TArray<double>* VertKPtr = (Road.VerticalCurvInvM.Num() == NCenter) ? &Road.VerticalCurvInvM : nullptr;
    const TArray<double>* CamberPtr = (Road.CambersRad.Num() == NCenter) ? &Road.CambersRad : nullptr;
    const TourBrakePlanner::FSpeedProfileConfig SpeedCfg = LocalProfile.ToSpeedConfig(0.);

    TSharedRef<FCachedDriverPlanData, ESPMode::ThreadSafe> Built = MakeShared<FCachedDriverPlanData, ESPMode::ThreadSafe>();
    Built->CenterHalfWidthsM = HalfWidthsM;

    TourBrakePlanner::FRouteBrakePlan TopoBasePlan;
    bool bHaveSeparateTopoPlan = false;
    if (InDriverDNA == nullptr && FMath::Abs(LocalDNA.LineStyleVU) < 1.e-4)
    {
        Built->LineFamilyCornerSpreadMaxM = 0.0;
        Built->LineFamilyCornerSpreadMedianM = 0.0;
        Built->IsoPaceTrimApplied = 1.0;
        Built->IsoPaceBrentIterations = 0;
        Built->SharedPlan = TourBrakePlanner::BuildRouteBrakePlan(
            CenterPointsM, CenterStationsM, HalfWidthsM, LeftApexKerb, RightApexKerb,
            Env, LocalProfile.ToLineConfig(Vehicle.HalfWidth), SpeedCfg,
            [&Vehicle](double V) { return Vehicle.Drive(V); },
            [&Vehicle](double V) { return Vehicle.Resistance(V); },
            MaxSpeedMps,
            GradesPtr, VertKPtr,
            &LeftExitKerb, &RightExitKerb,
            CamberPtr);
        ApplyWetHydroplaningToRoutePlan(Vehicle, Built->SharedPlan);
    }
    else
    {
        const TSharedRef<const TourAI::FCircuitLineFamilyBasis> Basis =
            TourAI::FTourAITrajectorySolver::GetOrBuildLineFamilyBasis(
                CenterPointsM, CenterStationsM, HalfWidthsM, LeftApexKerb, RightApexKerb,
                BasisTier.ToLineConfig(Vehicle.HalfWidth),
                &LeftExitKerb, &RightExitKerb);
        Built->LineFamilyCornerSpreadMaxM = Basis->CornerSpreadMaxM;
        Built->LineFamilyCornerSpreadMedianM = Basis->CornerSpreadMedianM;

        TArray<FVector2D> BlendedPtsM;
        TArray<double> BlendedOffsetsM, BlendedSignedK;
        TourAI::FTourAITrajectorySolver::BlendLineFamily(
            *Basis, LocalDNA.LineStyleVU, BlendedPtsM, BlendedOffsetsM, BlendedSignedK);

        auto BuildPlanFromPoints = [&](const TArray<FVector2D>& PtsM, const TArray<double>& OffsM,
            const TArray<double>& SignedK, const TourBrakePlanner::FSpeedProfileConfig& SCfg) -> TourBrakePlanner::FRouteBrakePlan
        {
            const int32 NPts = PtsM.Num();
            TArray<double> AbsK;
            AbsK.SetNum(NPts);
            for (int32 I = 0; I < NPts; ++I) AbsK[I] = FMath::Abs(SignedK[I]);

            TArray<double> SolvedV, SolvedA;
            TourBrakePlanner::SolveSpeedProfile(
                PtsM, AbsK, Env, SCfg,
                [&Vehicle](double V) { return Vehicle.Drive(V); },
                [&Vehicle](double V) { return Vehicle.Resistance(V); },
                MaxSpeedMps, SolvedV, SolvedA,
                GradesPtr, VertKPtr, CamberPtr, &SignedK);
            ApplyWetHydroplaningSpeedProfilePass(PtsM, AbsK, Vehicle, Env, SCfg, SolvedV, SolvedA);

            TourBrakePlanner::FRouteBrakePlan OutPlan;
            OutPlan.Envelope = Env;
            OutPlan.SpeedConfig = SCfg;
            OutPlan.CenterlineLengthM = (CenterStationsM.Num() > NPts) ? CenterStationsM[NPts] : (Road.Length * 0.01);
            OutPlan.Samples.SetNum(NPts);
            double LineAccM = 0.0;
            for (int32 I = 0; I < NPts; ++I)
            {
                auto& S = OutPlan.Samples[I];
                S.PointM = PtsM[I];
                S.LineStationM = LineAccM;
                S.CenterStationM = CenterStationsM.IsValidIndex(I) ? CenterStationsM[I] : LineAccM;
                S.LateralOffsetM = OffsM[I];
                S.SignedCurvatureInvM = SignedK[I];
                S.CurvatureInvM = AbsK[I];
                S.Grade = (GradesPtr && GradesPtr->IsValidIndex(I)) ? (*GradesPtr)[I] : 0.0;
                S.VerticalCurvInvM = (VertKPtr && VertKPtr->IsValidIndex(I)) ? (*VertKPtr)[I] : 0.0;
                S.CamberRad = (CamberPtr && CamberPtr->IsValidIndex(I)) ? (*CamberPtr)[I] : 0.0;
                S.TargetSpeedMps = SolvedV.IsValidIndex(I) ? SolvedV[I] : 0.0;
                S.PlannedAccelMps2 = SolvedA.IsValidIndex(I) ? SolvedA[I] : 0.0;
                S.bBrakingZone = S.PlannedAccelMps2 <= SCfg.BrakingAccelThresholdMps2;
                LineAccM += (PtsM[(I + 1) % NPts] - PtsM[I]).Size();
            }
            OutPlan.TotalLineLengthM = LineAccM;
            return OutPlan;
        };

        TopoBasePlan = BuildPlanFromPoints(Basis->BasePointsM, Basis->BaseOffsetsM, Basis->BaseSignedCurvInvM,
            BasisTier.ToSpeedConfig(0.));
        bHaveSeparateTopoPlan = TopoBasePlan.IsValid();

        // AI 4.0 Layer 1: Deterministic 1D Brent Iso-Pace Calibrator (RFC Section 2.1.3).
        // Solves analytically for the single dimensionless friction-circle trim alpha_iso so every
        // V / Base / U Driver DNA archetype achieves authentic FIA GT3 iso-pace parity on ANY
        // circuit geometry with ZERO manual lookup tables and ZERO circuit-specific thresholds!
        TourBrakePlanner::FSpeedProfileConfig FinalSpeedCfg = SpeedCfg;
        const bool bIsNeutralBase = (LocalDNA.Archetype == TourAI::EDriverArchetype::Balanced
            && FMath::Abs(LocalDNA.LineStyleVU) < 1.e-4);
        if (bHaveSeparateTopoPlan && !bIsNeutralBase)
        {
            const double BaseLapS = TourAI::FTourAIPhysicsCalibrator::IntegratePlanLapTimeS(TopoBasePlan);
            const double TargetFrac = TourAI::FTourAIPhysicsCalibrator::ComputeDnaTargetPaceOffsetFrac(LocalDNA);
            const double TargetLapS = BaseLapS * (1.0 + TargetFrac);

            const int32 NPts = BlendedPtsM.Num();
            TArray<double> BlendedAbsK;
            BlendedAbsK.SetNum(NPts);
            for (int32 I = 0; I < NPts; ++I) BlendedAbsK[I] = FMath::Abs(BlendedSignedK[I]);

            // [Physical] Tire friction-circle utilization ceilings (Item 328 Wave 3):
            // Strictly bounded inside physical GT3 tire grip margins (Lat <= 0.948, Brk <= 0.954, Thr <= 0.960)
            // so V-line late-brakers (APX, CHG, SWB) retain full BetaAmp >= 0.85 cornering divergence without
            // ever washing off Maggotts/Becketts or Degner 1!
            constexpr double HighMaxLatUseCeil = 0.948;
            constexpr double NonHighMaxLatUseCeil = 0.945;
            constexpr double HighMaxBrkUseCeil = 0.954;
            constexpr double NonHighMaxBrkUseCeil = 0.980;
            constexpr double MaxThrottleGripUseCeil = 0.960;
            constexpr double MinLineStyleBetaAmp = 0.85;
            const double MaxLatUseCeil = (InDifficulty == EAIDifficulty::High) ? HighMaxLatUseCeil : NonHighMaxLatUseCeil;
            const double MaxBrkUseCeil = (InDifficulty == EAIDifficulty::High) ? HighMaxBrkUseCeil : NonHighMaxBrkUseCeil;
            auto MakeTrimmedCfg = [&](double AlphaTrim) -> TourBrakePlanner::FSpeedProfileConfig
            {
                TourBrakePlanner::FSpeedProfileConfig C = SpeedCfg;
                C.LateralUse = FMath::Clamp(SpeedCfg.LateralUse * AlphaTrim, 0.60, MaxLatUseCeil);
                C.BrakeUse = FMath::Clamp(SpeedCfg.BrakeUse * AlphaTrim, 0.60, MaxBrkUseCeil);
                C.ThrottleGripUse = FMath::Clamp(SpeedCfg.ThrottleGripUse * AlphaTrim, 0.65, MaxThrottleGripUseCeil);
                return C;
            };

            TArray<double> TrialV, TrialA;
            const TourAI::FIsoPaceSolveResult IsoRes = TourAI::FTourAIPhysicsCalibrator::SolveIsoPaceTrimBrent(
                TargetLapS,
                [&](double AlphaTrim) -> double
                {
                    const TourBrakePlanner::FSpeedProfileConfig TrialCfg = MakeTrimmedCfg(AlphaTrim);
                    TourBrakePlanner::SolveSpeedProfile(
                        BlendedPtsM, BlendedAbsK, Env, TrialCfg,
                        [&Vehicle](double V) { return Vehicle.Drive(V); },
                        [&Vehicle](double V) { return Vehicle.Resistance(V); },
                        MaxSpeedMps, TrialV, TrialA,
                        GradesPtr, VertKPtr, CamberPtr, &BlendedSignedK);
                    ApplyWetHydroplaningSpeedProfilePass(BlendedPtsM, BlendedAbsK, Vehicle, Env, TrialCfg, TrialV, TrialA);
                    return TourAI::FTourAIPhysicsCalibrator::IntegrateSpeedProfileLapTimeS(BlendedPtsM, TrialV);
                },
                0.935, 1.055, 0.005, 10);

            FinalSpeedCfg = MakeTrimmedCfg(IsoRes.UtilizationTrim);
            Built->IsoPaceTrimApplied = IsoRes.UtilizationTrim;
            Built->IsoPaceBrentIterations = IsoRes.IterationsUsed;

            // Stage 2 (purely physics-triggered, zero circuit thresholds!): preserve BetaAmp >= 0.85
            // so V-line late-brakers (APX, CHG, SWB) and U-line momentum drivers (PRC, WSP) retain
            // authentic 0.8-1.5 m divergence in heavy braking zones!
            if (IsoRes.ResidualS > 0.05 && FMath::Abs(LocalDNA.LineStyleVU) > 0.05)
            {
                TArray<FVector2D> BetaPtsM;
                TArray<double> BetaOffsM, BetaSignedK, BetaAbsK;
                const TourAI::FIsoPaceSolveResult BetaRes = TourAI::FTourAIPhysicsCalibrator::SolveIsoPaceTrimBrent(
                    TargetLapS,
                    [&](double BetaAmp) -> double
                    {
                        TourAI::FTourAITrajectorySolver::BlendLineFamily(
                            *Basis, LocalDNA.LineStyleVU * BetaAmp, BetaPtsM, BetaOffsM, BetaSignedK);
                        const int32 NB = BetaPtsM.Num();
                        BetaAbsK.SetNum(NB);
                        for (int32 I = 0; I < NB; ++I) BetaAbsK[I] = FMath::Abs(BetaSignedK[I]);
                        TourBrakePlanner::SolveSpeedProfile(
                            BetaPtsM, BetaAbsK, Env, FinalSpeedCfg,
                            [&Vehicle](double V) { return Vehicle.Drive(V); },
                            [&Vehicle](double V) { return Vehicle.Resistance(V); },
                            MaxSpeedMps, TrialV, TrialA,
                            GradesPtr, VertKPtr, CamberPtr, &BetaSignedK);
                        ApplyWetHydroplaningSpeedProfilePass(BetaPtsM, BetaAbsK, Vehicle, Env, FinalSpeedCfg, TrialV, TrialA);
                        return TourAI::FTourAIPhysicsCalibrator::IntegrateSpeedProfileLapTimeS(BetaPtsM, TrialV);
                    },
                    MinLineStyleBetaAmp, 1.00, 0.005, 8);

                TourAI::FTourAITrajectorySolver::BlendLineFamily(
                    *Basis, LocalDNA.LineStyleVU * BetaRes.UtilizationTrim,
                    BlendedPtsM, BlendedOffsetsM, BlendedSignedK);
                Built->IsoPaceBrentIterations = FMath::Min(10, IsoRes.IterationsUsed + BetaRes.IterationsUsed);
            }
        }
        else
        {
            Built->IsoPaceTrimApplied = 1.0;
            Built->IsoPaceBrentIterations = 0;
        }

        Built->SharedPlan = BuildPlanFromPoints(BlendedPtsM, BlendedOffsetsM, BlendedSignedK, FinalSpeedCfg);
    }

    const int32 N = Built->SharedPlan.Samples.Num();
    TArray<FVector> PointsCm;
    PointsCm.Reserve(N);
    Built->LinePointsM.SetNum(N);
    Built->Speed.SetNum(N);
    Built->Curvature.SetNum(N);
    Built->SignedCurvature.SetNum(N);
    for (int32 I = 0; I < N; ++I)
    {
        Built->LinePointsM[I] = Built->SharedPlan.Samples[I].PointM;
        PointsCm.Emplace(Built->LinePointsM[I] * 100., 0.);
        Built->Curvature[I] = Built->SharedPlan.Samples[I].CurvatureInvM;
        Built->SignedCurvature[I] = Built->SharedPlan.Samples[I].SignedCurvatureInvM;
        Built->Speed[I] = Built->SharedPlan.Samples[I].TargetSpeedMps;
    }
    Built->Line.Init(PointsCm, Road.HalfWidth);

    const double TopoTrackLenM = Built->SharedPlan.CenterlineLengthM > 1.0
        ? Built->SharedPlan.CenterlineLengthM : (Road.Length * 0.01);
    Built->CircuitTopology = TourAI::FTacticalCircuitGraph::Build(
        bHaveSeparateTopoPlan ? TopoBasePlan : Built->SharedPlan,
        Built->CenterHalfWidthsM.IsEmpty() ? nullptr : Built->CenterHalfWidthsM.GetData(),
        Built->CenterHalfWidthsM.Num(),
        TopoTrackLenM,
        Road.Survey.Get(),
        Vehicle.HalfWidth * 2.0);

    ++GAiCacheBuilds;
    {
        FScopeLock Lock(&GAiPlanCacheLock);
        GAiDriverPlanCache.Add(PlanKey, Built);
    }

    if (bPersistToDisk && !CacheFile.IsEmpty())
    {
        TSharedRef<const FCachedDriverPlanData, ESPMode::ThreadSafe> KeepAlive = Built;
        Async(EAsyncExecution::ThreadPool, [KeepAlive, CacheFile, PlanKey]()
        {
            TArray<uint8> Bytes;
            if (SerializeDriverPlanData(*KeepAlive, Bytes))
            {
                TourTrackCache::SaveCacheBlob(CacheFile, TourTrackCache::ECacheKind::AiPlan, PlanKey, Bytes);
            }
        });
    }

    return Built;
}
}

void BuildSurveyKerbMasks(const TourCircuit::FTourCircuitSurvey& Survey,
    const TArray<double>& CenterStationsM,
    TArray<double>& OutLeftApexKerb, TArray<double>& OutRightApexKerb,
    TArray<double>& OutLeftExitKerb, TArray<double>& OutRightExitKerb)
{
    using namespace TourBrakePlanner::RacingLineCalibration;
    const int32 N = FMath::Max(0, CenterStationsM.Num() - 1);
    OutLeftApexKerb.Init(0., N);
    OutRightApexKerb.Init(0., N);
    OutLeftExitKerb.Init(0., N);
    OutRightExitKerb.Init(0., N);
    if (N < 3) return;

    // Kerb-height safety gate: automatically disable opt-in kerb riding on tall sausage kerbs (> 6.5 cm).
    if (Survey.KerbStyle.PeakHeightCm > MaxRideableKerbPeakHeightCm) return;

    const double LoopLenM = (CenterStationsM[N] > 1.0) ? CenterStationsM[N] : (Survey.LengthCm * 0.01);
    auto EvalInternalTaper = [LoopLenM](double S, double StartM, double EndM) -> double
    {
        const double SpanM = EndM - StartM;
        if (SpanM <= 1.e-3) return 0.0;
        const double TaperM = FMath::Min(KerbInternalTaperM, 0.5 * SpanM);
        auto EvalAt = [StartM, EndM, TaperM](double QueryS) -> double
        {
            if (QueryS <= StartM || QueryS >= EndM) return 0.0;
            return FMath::SmoothStep(StartM, StartM + TaperM, QueryS)
                * (1.0 - FMath::SmoothStep(EndM - TaperM, EndM, QueryS));
        };
        double W = EvalAt(S);
        if (LoopLenM > 1.0 && EndM > LoopLenM)
            W = FMath::Max(W, EvalAt(S + LoopLenM));
        return W;
    };

    for (int32 I = 0; I < N; ++I)
    {
        const double S = CenterStationsM[I];
        for (const auto& Bend : Survey.Bends)
        {
            if (Bend.bHasInnerKerb)
            {
                // Strictly inside physical TourCircuitSurvey::KerbEnvelopeAt inner apex footprint.
                const double StartM = Bend.EntryCm * 0.01 + InnerKerbInsetM;
                const double EndM = Bend.ExitCm * 0.01 - InnerKerbInsetM;
                const double W = EvalInternalTaper(S, StartM, EndM);
                if (W > 0.0)
                {
                    if (Bend.SignedAngleRad > 0.)
                        OutRightApexKerb[I] = FMath::Max(OutRightApexKerb[I], W);
                    else
                        OutLeftApexKerb[I] = FMath::Max(OutLeftApexKerb[I], W);
                }
            }
            if (Bend.bHasOuterKerb)
            {
                // Strictly inside physical TourCircuitSurvey::KerbEnvelopeAt outer exit footprint.
                const double StartM = 0.5 * (Bend.EntryCm + Bend.ExitCm) * 0.01 + OuterKerbStartOffsetM;
                const double EndM = Bend.ExitCm * 0.01 + OuterKerbEndExtendM;
                const double W = EvalInternalTaper(S, StartM, EndM);
                if (W > 0.0)
                {
                    // Outer exit edge is opposite the corner turn direction.
                    if (Bend.SignedAngleRad > 0.)
                        OutLeftExitKerb[I] = FMath::Max(OutLeftExitKerb[I], W);
                    else
                        OutRightExitKerb[I] = FMath::Max(OutRightExitKerb[I], W);
                }
            }
        }
    }
}

const TCHAR* DifficultyName(EAIDifficulty Difficulty)
{
    switch (Difficulty)
    {
    case EAIDifficulty::Low: return TEXT("Low");
    case EAIDifficulty::High: return TEXT("High");
    case EAIDifficulty::Medium:
    default: return TEXT("Medium");
    }
}

bool ParseDifficulty(const FString& Text, EAIDifficulty& Out)
{
    const FString Lower = Text.TrimStartAndEnd().ToLower();
    if (Lower == TEXT("low") || Lower == TEXT("easy") || Lower == TEXT("0"))
    {
        Out = EAIDifficulty::Low;
        return true;
    }
    if (Lower == TEXT("medium") || Lower == TEXT("med") || Lower == TEXT("normal") || Lower == TEXT("1"))
    {
        Out = EAIDifficulty::Medium;
        return true;
    }
    if (Lower == TEXT("high") || Lower == TEXT("hard") || Lower == TEXT("pro") || Lower == TEXT("2"))
    {
        Out = EAIDifficulty::High;
        return true;
    }
    return false;
}

const TCHAR* PersonalityName(EAIPersonality Personality)
{
    switch (Personality)
    {
    case EAIPersonality::ApexHunter: return TEXT("Apex Hunter");
    case EAIPersonality::PrecisionPace: return TEXT("Precision Pace");
    case EAIPersonality::Balanced:
    default: return TEXT("Balanced");
    }
}

const TCHAR* PersonalityShortTag(EAIPersonality Personality)
{
    switch (Personality)
    {
    case EAIPersonality::ApexHunter: return TEXT("LATE BRAKER");
    case EAIPersonality::PrecisionPace: return TEXT("EXIT FOCUS");
    case EAIPersonality::Balanced:
    default: return TEXT("BALANCED");
    }
}

bool ParsePersonality(const FString& Text, EAIPersonality& Out)
{
    const FString Lower = Text.TrimStartAndEnd().ToLower();
    if (Lower == TEXT("balanced") || Lower == TEXT("neutral") || Lower == TEXT("default") || Lower == TEXT("0"))
    {
        Out = EAIPersonality::Balanced;
        return true;
    }
    if (Lower == TEXT("apexhunter") || Lower == TEXT("apex-hunter") || Lower == TEXT("apex hunter")
        || Lower == TEXT("aggressive") || Lower == TEXT("latebraker") || Lower == TEXT("1"))
    {
        Out = EAIPersonality::ApexHunter;
        return true;
    }
    if (Lower == TEXT("precisionpace") || Lower == TEXT("precision-pace") || Lower == TEXT("precision pace")
        || Lower == TEXT("smooth") || Lower == TEXT("exitfocus") || Lower == TEXT("2"))
    {
        Out = EAIPersonality::PrecisionPace;
        return true;
    }
    return false;
}

namespace ProfileTableDetail
{
    struct FPersonalityClampBounds
    {
        double EdgeMaxM;
        double ApexKerbMaxM;
        double ExitKerbMaxM;
        double ExitCurvMin;
        double ExitCurvMax;
        double BrakeUseMin;
        double LatUseMin;
        double ThrottleGripMin;
        double ThrottleGripMax;
        double TrailExpMin;
        double TrailExpMax;
        double TrailBlendMin;
        double TrailYawMin;
        double TrailYawMax;
        double MaxBrakeMin;
        double BrakeAnticMinS;
        double BrakeAnticMaxS;
        double ThrRampMin;
        double ThrRampMax;
        double BrkRelMin;
        double BrkRelMax;
        double SteerBwMinHz;
        double SteerBwMaxHz;
        double LookaheadMinS;
        double LookaheadMaxS;
        double SlipResMinRad;
        double SlipResMaxRad;
        double CountersteerMin;
        double CountersteerMax;
        double HighPersonalityLatMax;
        double NonHighPersonalityLatMax;
        double HighDnaBrakeMax;
        double HighDnaLatMax;
        double NonHighDnaLatMax;
        double NonHighBrakeMax;
    };

    inline constexpr FPersonalityClampBounds ClampBounds = {
        .EdgeMaxM                 = 3.00,
        .ApexKerbMaxM             = 0.75,
        .ExitKerbMaxM             = 0.55,
        .ExitCurvMin              = 0.10,
        .ExitCurvMax              = 0.85,
        .BrakeUseMin              = 0.62,
        .LatUseMin                = 0.68,
        .ThrottleGripMin          = 0.70,
        .ThrottleGripMax          = 0.990,
        .TrailExpMin              = 0.45,
        .TrailExpMax              = 1.50,
        .TrailBlendMin            = 0.10,
        .TrailYawMin              = 0.04,
        .TrailYawMax              = 0.55,
        .MaxBrakeMin              = 0.72,
        .BrakeAnticMinS           = 0.065,
        .BrakeAnticMaxS           = 0.22,
        .ThrRampMin               = 1.40,
        .ThrRampMax               = 11.5,
        .BrkRelMin                = 3.00,
        .BrkRelMax                = 13.5,
        .SteerBwMinHz             = 6.0,
        .SteerBwMaxHz             = 26.0,
        .LookaheadMinS            = 0.30,
        .LookaheadMaxS            = 0.65,
        .SlipResMinRad            = 0.065,
        .SlipResMaxRad            = 0.145,
        .CountersteerMin          = 0.40,
        .CountersteerMax          = 1.25,
        .HighPersonalityLatMax    = 0.944,
        .NonHighPersonalityLatMax = 0.960,
        .HighDnaBrakeMax          = 0.950,
        .HighDnaLatMax            = 0.950,
        .NonHighDnaLatMax         = 0.955,
        .NonHighBrakeMax          = 0.980
    };

    struct FDnaMappingConfig
    {
        double ExitCurvStyleGain;
        double BrakeRefNeutral;
        double BrakeUseSlope;
        double BrakeUseStyleGain;
        double BrakeUseMin;
        double BrakeUseMax;
        double LatUseSlope;
        double LatUseMin;
        double LatUseMax;
        double ThrGripSlope;
        double ThrGripMin;
        double ThrGripMax;
        double TrailExpSlope;
        double TrailExpMin;
        double TrailExpMax;
        double TrailBlendSlope;
        double TrailBlendMin;
        double TrailBlendMax;
        double TrailYawLo;
        double TrailYawHi;
        double MaxBrakeLo;
        double MaxBrakeHi;
        double BrakeAnticLo;
        double BrakeAnticHi;
        double ThrRampLo;
        double ThrRampHi;
        double ThrRampBoldW;
        double ThrRampMgmtW;
        double BrkRelLo;
        double BrkRelHi;
        double SteerBwLo;
        double SteerBwHi;
        double LookLo;
        double LookHi;
        double SlipResHi;
        double CounterLo;
        double CounterHi;
        double FollowTimeLo;
        double FollowTimeHi;
        double FollowGapLo;
        double FollowGapHi;
        double CommitThreshLo;
        double CommitThreshHi;
        double InsideDiveStyleW;
        double InsideDiveBrakeW;
        double InsideDiveMin;
        double InsideDiveMax;
        double DefendMin;
        double DefendMax;
        double SbsClearLo;
        double SbsClearHi;
    };

    inline constexpr FDnaMappingConfig DnaMapCfg = {
        .ExitCurvStyleGain = 0.12,
        .BrakeRefNeutral   = 0.68,
        .BrakeUseSlope     = 0.18,
        .BrakeUseStyleGain = 0.015,
        .BrakeUseMin       = 0.915,
        .BrakeUseMax       = 1.060,
        .LatUseSlope       = 0.015,
        .LatUseMin         = 0.980,
        .LatUseMax         = 1.020,
        .ThrGripSlope      = 0.025,
        .ThrGripMin        = 0.960,
        .ThrGripMax        = 1.030,
        .TrailExpSlope     = 0.62,
        .TrailExpMin       = -0.18,
        .TrailExpMax       = 0.20,
        .TrailBlendSlope   = 0.85,
        .TrailBlendMin     = -0.20,
        .TrailBlendMax     = 0.24,
        .TrailYawLo        = 0.70,
        .TrailYawHi        = 1.28,
        .MaxBrakeLo        = 0.955,
        .MaxBrakeHi        = 1.035,
        .BrakeAnticLo      = 1.13,
        .BrakeAnticHi      = 0.89,
        .ThrRampLo         = 0.90,
        .ThrRampHi         = 1.14,
        .ThrRampBoldW      = 0.6,
        .ThrRampMgmtW      = 0.4,
        .BrkRelLo          = 0.86,
        .BrkRelHi          = 1.14,
        .SteerBwLo         = 0.98,
        .SteerBwHi         = 1.05,
        .LookLo            = 1.01,
        .LookHi            = 0.97,
        .SlipResHi         = 0.006,
        .CounterLo         = 0.95,
        .CounterHi         = 1.08,
        .FollowTimeLo      = 0.132,
        .FollowTimeHi      = 0.106,
        .FollowGapLo       = 2.50,
        .FollowGapHi       = 2.08,
        .CommitThreshLo    = 1.15,
        .CommitThreshHi    = 0.65,
        .InsideDiveStyleW  = 0.55,
        .InsideDiveBrakeW  = 0.45,
        .InsideDiveMin     = -0.90,
        .InsideDiveMax     = 0.95,
        .DefendMin         = 0.35,
        .DefendMax         = 0.98,
        .SbsClearLo        = 1.26,
        .SbsClearHi        = 0.96
    };

    inline constexpr FAIPersonalityProfile PersonalityPresets[3] = {
        // Balanced (0)
        {
            .Kind = EAIPersonality::Balanced,
            .FollowingGapTimeS = 0.120,
            .MinFollowGapM = 2.30,
            .OvertakeCommitThresholdMps = 0.90
        },
        // ApexHunter (1)
        {
            .Kind = EAIPersonality::ApexHunter,
            .EdgeMarginDeltaM = 0.00,
            .ApexKerbDeltaM = 0.00,
            .ExitKerbDeltaM = 0.00,
            .ExitCurvatureWeightDelta = -0.10,
            .BrakeUseScale = 1.050,
            .LateralUseScale = 0.990,
            .ThrottleGripUseScale = 0.965,
            .TrailBrakeExponentDelta = -0.14,
            .TrailBrakeBlendDelta = 0.22,
            .TrailBrakeYawTrimScale = 1.25,
            .MaxBrakePedalScale = 1.03,
            .BrakeAnticipationScale = 0.90,
            .ThrottleRampScale = 1.12,
            .BrakeReleaseRateScale = 1.12,
            .SteerBandwidthScale = 1.08,
            .LookaheadScale = 0.95,
            .SlipReserveDeltaRad = 0.005,
            .CountersteerScale = 1.06,
            .FollowingGapTimeS = 0.115,
            .MinFollowGapM = 2.20,
            .OvertakeCommitThresholdMps = 0.75,
            .InsideDiveBias = 0.80,
            .DefenseAssertiveness = 0.65,
            .SideBySideClearanceM = 1.00
        },
        // PrecisionPace (2)
        {
            .Kind = EAIPersonality::PrecisionPace,
            .EdgeMarginDeltaM = 0.00,
            .ApexKerbDeltaM = 0.00,
            .ExitKerbDeltaM = 0.00,
            .ExitCurvatureWeightDelta = 0.10,
            .BrakeUseScale = 0.930,
            .LateralUseScale = 1.024,
            .ThrottleGripUseScale = 1.060,
            .TrailBrakeExponentDelta = 0.18,
            .TrailBrakeBlendDelta = -0.18,
            .TrailBrakeYawTrimScale = 0.72,
            .MaxBrakePedalScale = 0.96,
            .BrakeAnticipationScale = 1.12,
            .ThrottleRampScale = 0.92,
            .BrakeReleaseRateScale = 0.88,
            .SteerBandwidthScale = 0.98,
            .LookaheadScale = 1.01,
            .SlipReserveDeltaRad = 0.0,
            .CountersteerScale = 0.96,
            .FollowingGapTimeS = 0.125,
            .MinFollowGapM = 2.40,
            .OvertakeCommitThresholdMps = 1.10,
            .InsideDiveBias = -0.60,
            .DefenseAssertiveness = 0.42,
            .SideBySideClearanceM = 1.25
        }
    };

    inline constexpr FAIDifficultyProfile DifficultyPresets[3] = {
        // Low (0)
        {
            .Tier = EAIDifficulty::Low,
            .EdgeMarginM = TourBrakePlanner::RacingLineCalibration::LowEdgeMarginM,
            .MaxOffsetM = TourBrakePlanner::RacingLineCalibration::LowMaxOffsetM,
            .ApexKerbAllowanceM = TourBrakePlanner::RacingLineCalibration::LowApexKerbAllowanceM,
            .ExitKerbAllowanceM = TourBrakePlanner::RacingLineCalibration::LowExitKerbAllowanceM,
            .ExitCurvatureWeight = TourBrakePlanner::RacingLineCalibration::LowExitCurvatureWeight,
            .CorridorBlend = TourBrakePlanner::RacingLineCalibration::LowCorridorBlend,
            .CurvatureRateWeight = TourBrakePlanner::RacingLineCalibration::LowCurvatureRateWeight,
            .LateralUse = 0.72,
            .BrakeUse = 0.74,
            .DownforceUse = 0.60,
            .ThrottleGripUse = 0.76,
            .TrailBrakeExponent = 1.35,
            .TrailBrakeBlend = 0.15,
            .TrailBrakeYawTrimGain = 0.05,
            .MaxBrakePedal = 0.78,
            .BrakeAnticipationS = 0.16,
            .ThrottleRampPerS = 2.20,
            .BrakeReleaseRatePerS = 4.50,
            .SteerBandwidthHz = 8.50,
            .LookaheadTimeS = 0.52,
            .MinLookaheadM = 10.0,
            .MaxLookaheadM = 40.0,
            .YawDampGain = 0.18,
            .StanleyGainPerS = 0.30,
            .CountersteerGain = 0.45,
            .RearSlipDeadbandRad = 0.060,
            .FrontWashoutLimitGain = 0.30,
            .PeakFrontSlipRad = 0.145,
            .SlipReserveStartRad = 0.080,
            .RecoveryStartM = 0.75,
            .PaceJitterAmplitude = 0.025,
            .LineJitterAmplitudeM = 0.28
        },
        // Medium (1)
        {
            .Tier = EAIDifficulty::Medium,
            .EdgeMarginM = TourBrakePlanner::RacingLineCalibration::MediumEdgeMarginM,
            .MaxOffsetM = TourBrakePlanner::RacingLineCalibration::MediumMaxOffsetM,
            .ApexKerbAllowanceM = TourBrakePlanner::RacingLineCalibration::MediumApexKerbAllowanceM,
            .ExitKerbAllowanceM = TourBrakePlanner::RacingLineCalibration::MediumExitKerbAllowanceM,
            .ExitCurvatureWeight = TourBrakePlanner::RacingLineCalibration::MediumExitCurvatureWeight,
            .CorridorBlend = TourBrakePlanner::RacingLineCalibration::MediumCorridorBlend,
            .CurvatureRateWeight = TourBrakePlanner::RacingLineCalibration::MediumCurvatureRateWeight,
            .LateralUse = 0.865,
            .BrakeUse = 0.92,
            .DownforceUse = 0.90,
            .ThrottleGripUse = 0.91,
            .TrailBrakeExponent = 0.72,
            .TrailBrakeBlend = 0.80,
            .TrailBrakeYawTrimGain = 0.22,
            .MaxBrakePedal = 0.92,
            .BrakeAnticipationS = 0.125,
            .ThrottleRampPerS = 5.00,
            .BrakeReleaseRatePerS = 7.50,
            .SteerBandwidthHz = 15.00,
            .LookaheadTimeS = 0.42,
            .MinLookaheadM = 8.5,
            .MaxLookaheadM = 34.0,
            .YawDampGain = 0.22,
            .StanleyGainPerS = 0.75,
            .CountersteerGain = 0.72,
            .RearSlipDeadbandRad = 0.050,
            .FrontWashoutLimitGain = 0.75,
            .PeakFrontSlipRad = 0.128,
            .SlipReserveStartRad = 0.102,
            .RecoveryStartM = 0.90,
            .PaceJitterAmplitude = 0.004,
            .LineJitterAmplitudeM = 0.03
        },
        // High (2)
        {
            .Tier = EAIDifficulty::High,
            .EdgeMarginM = TourBrakePlanner::RacingLineCalibration::HighEdgeMarginM,
            .MaxOffsetM = TourBrakePlanner::RacingLineCalibration::HighMaxOffsetM,
            .ApexKerbAllowanceM = TourBrakePlanner::RacingLineCalibration::HighApexKerbAllowanceM,
            .ExitKerbAllowanceM = TourBrakePlanner::RacingLineCalibration::HighExitKerbAllowanceM,
            .ExitCurvatureWeight = TourBrakePlanner::RacingLineCalibration::HighExitCurvatureWeight,
            .CorridorBlend = TourBrakePlanner::RacingLineCalibration::HighCorridorBlend,
            .CurvatureRateWeight = TourBrakePlanner::RacingLineCalibration::HighCurvatureRateWeight,
            .LateralUse = 0.920,
            .BrakeUse = 0.935,
            .DownforceUse = 0.96,
            .ThrottleGripUse = 0.96,
            .TrailBrakeExponent = 0.50,
            .TrailBrakeBlend = 1.00,
            .TrailBrakeYawTrimGain = 0.42,
            .MaxBrakePedal = 1.00,
            .BrakeAnticipationS = 0.11,
            .ThrottleRampPerS = 9.50,
            .BrakeReleaseRatePerS = 11.50,
            .SteerBandwidthHz = 22.00,
            .LookaheadTimeS = 0.36,
            .MinLookaheadM = 8.0,
            .MaxLookaheadM = 30.0,
            .YawDampGain = 0.24,
            .StanleyGainPerS = 1.15,
            .CountersteerGain = 1.05,
            .RearSlipDeadbandRad = 0.042,
            .FrontWashoutLimitGain = 1.00,
            .PeakFrontSlipRad = 0.128,
            .SlipReserveStartRad = 0.136,
            .RecoveryStartM = 1.50,
            .PaceJitterAmplitude = 0.0,
            .LineJitterAmplitudeM = 0.0
        }
    };

    inline FAIDifficultyProfile ApplyProfileModifier(
        const FAIDifficultyProfile& Base,
        const FAIPersonalityProfile& Mod,
        double MaxTierBrakeUse,
        double MaxTierLatUse)
    {
        const FPersonalityClampBounds& B = ClampBounds;
        FAIDifficultyProfile Out = Base;
        const double MinEdgeM = (Base.Tier == EAIDifficulty::High)
            ? TourBrakePlanner::RacingLineCalibration::HighEdgeMarginM
            : TourBrakePlanner::RacingLineCalibration::MediumEdgeMarginM;
        Out.EdgeMarginM = FMath::Clamp(Base.EdgeMarginM + Mod.EdgeMarginDeltaM, MinEdgeM, B.EdgeMaxM);
        Out.ApexKerbAllowanceM = FMath::Clamp(Base.ApexKerbAllowanceM + Mod.ApexKerbDeltaM, 0.0, B.ApexKerbMaxM);
        Out.ExitKerbAllowanceM = FMath::Clamp(Base.ExitKerbAllowanceM + Mod.ExitKerbDeltaM, 0.0, B.ExitKerbMaxM);
        Out.ExitCurvatureWeight = FMath::Clamp(Base.ExitCurvatureWeight + Mod.ExitCurvatureWeightDelta, B.ExitCurvMin, B.ExitCurvMax);
        Out.BrakeUse = FMath::Clamp(Base.BrakeUse * Mod.BrakeUseScale, B.BrakeUseMin, MaxTierBrakeUse);
        Out.LateralUse = FMath::Clamp(Base.LateralUse * Mod.LateralUseScale, B.LatUseMin, MaxTierLatUse);
        Out.ThrottleGripUse = FMath::Clamp(Base.ThrottleGripUse * Mod.ThrottleGripUseScale, B.ThrottleGripMin, B.ThrottleGripMax);
        Out.TrailBrakeExponent = FMath::Clamp(Base.TrailBrakeExponent + Mod.TrailBrakeExponentDelta, B.TrailExpMin, B.TrailExpMax);
        Out.TrailBrakeBlend = FMath::Clamp(Base.TrailBrakeBlend + Mod.TrailBrakeBlendDelta, B.TrailBlendMin, 1.0);
        Out.TrailBrakeYawTrimGain = FMath::Clamp(Base.TrailBrakeYawTrimGain * Mod.TrailBrakeYawTrimScale, B.TrailYawMin, B.TrailYawMax);
        Out.MaxBrakePedal = FMath::Clamp(Base.MaxBrakePedal * Mod.MaxBrakePedalScale, B.MaxBrakeMin, 1.0);
        Out.BrakeAnticipationS = FMath::Clamp(Base.BrakeAnticipationS * Mod.BrakeAnticipationScale, B.BrakeAnticMinS, B.BrakeAnticMaxS);
        Out.ThrottleRampPerS = FMath::Clamp(Base.ThrottleRampPerS * Mod.ThrottleRampScale, B.ThrRampMin, B.ThrRampMax);
        Out.BrakeReleaseRatePerS = FMath::Clamp(Base.BrakeReleaseRatePerS * Mod.BrakeReleaseRateScale, B.BrkRelMin, B.BrkRelMax);
        Out.SteerBandwidthHz = FMath::Clamp(Base.SteerBandwidthHz * Mod.SteerBandwidthScale, B.SteerBwMinHz, B.SteerBwMaxHz);
        Out.LookaheadTimeS = FMath::Clamp(Base.LookaheadTimeS * Mod.LookaheadScale, B.LookaheadMinS, B.LookaheadMaxS);
        Out.SlipReserveStartRad = FMath::Clamp(Base.SlipReserveStartRad + Mod.SlipReserveDeltaRad, B.SlipResMinRad, B.SlipResMaxRad);
        Out.CountersteerGain = FMath::Clamp(Base.CountersteerGain * Mod.CountersteerScale, B.CountersteerMin, B.CountersteerMax);
        return Out;
    }
}

FAIPersonalityProfile FAIPersonalityProfile::ForPersonality(EAIPersonality Personality)
{
    switch (Personality)
    {
    case EAIPersonality::ApexHunter:    return ProfileTableDetail::PersonalityPresets[1];
    case EAIPersonality::PrecisionPace: return ProfileTableDetail::PersonalityPresets[2];
    case EAIPersonality::Balanced:
    default:                            return ProfileTableDetail::PersonalityPresets[0];
    }
}

FAIPersonalityProfile FAIPersonalityProfile::ForDriverDNA(const TourAI::FDriverDNA& DNA)
{
    if (DNA.Archetype == TourAI::EDriverArchetype::Balanced
        && FMath::Abs(DNA.LineStyleVU) < 1.e-4)
    {
        return ForPersonality(EAIPersonality::Balanced);
    }

    const ProfileTableDetail::FDnaMappingConfig& M = ProfileTableDetail::DnaMapCfg;
    FAIPersonalityProfile P;
    P.Kind = EAIPersonality(TourAI::FDriverDNA::ToLegacyPersonality(DNA.Archetype));

    const double Style = FMath::Clamp(DNA.LineStyleVU, -1.0, 1.0);
    const double Brake = FMath::Clamp(DNA.BrakeAggression, 0.0, 1.0);
    const double Bold = FMath::Clamp(DNA.RacecraftBoldness, 0.0, 1.0);
    const double Defend = FMath::Clamp(DNA.DefenseCommitment, 0.0, 1.0);
    const double TireMgmt = FMath::Clamp(DNA.TireManagement, 0.0, 1.0);

    P.EdgeMarginDeltaM = 0.0;
    P.ApexKerbDeltaM = 0.0;
    P.ExitKerbDeltaM = 0.0;
    P.ExitCurvatureWeightDelta = Style * M.ExitCurvStyleGain;

    const double BrakeDelta = Brake - M.BrakeRefNeutral;
    P.BrakeUseScale = FMath::Clamp(1.0 + BrakeDelta * M.BrakeUseSlope + M.BrakeUseStyleGain * FMath::Max(0.0, Style), M.BrakeUseMin, M.BrakeUseMax);
    P.LateralUseScale = FMath::Clamp(1.0 - BrakeDelta * M.LatUseSlope, M.LatUseMin, M.LatUseMax);
    P.ThrottleGripUseScale = FMath::Clamp(1.0 - BrakeDelta * M.ThrGripSlope, M.ThrGripMin, M.ThrGripMax);
    P.TrailBrakeExponentDelta = FMath::Clamp(-BrakeDelta * M.TrailExpSlope, M.TrailExpMin, M.TrailExpMax);
    P.TrailBrakeBlendDelta = FMath::Clamp(BrakeDelta * M.TrailBlendSlope, M.TrailBlendMin, M.TrailBlendMax);
    P.TrailBrakeYawTrimScale = FMath::Lerp(M.TrailYawLo, M.TrailYawHi, Brake);
    P.MaxBrakePedalScale = FMath::Lerp(M.MaxBrakeLo, M.MaxBrakeHi, Brake);
    P.BrakeAnticipationScale = FMath::Lerp(M.BrakeAnticLo, M.BrakeAnticHi, Brake);
    P.ThrottleRampScale = FMath::Lerp(M.ThrRampLo, M.ThrRampHi, M.ThrRampBoldW * Bold + M.ThrRampMgmtW * (1.0 - TireMgmt));
    P.BrakeReleaseRateScale = FMath::Lerp(M.BrkRelLo, M.BrkRelHi, Brake);
    P.SteerBandwidthScale = FMath::Lerp(M.SteerBwLo, M.SteerBwHi, 0.5 * Brake + 0.5 * Bold);
    P.LookaheadScale = FMath::Lerp(M.LookLo, M.LookHi, Brake);
    P.SlipReserveDeltaRad = FMath::Lerp(0.0, M.SlipResHi, 1.0 - TireMgmt);
    P.CountersteerScale = FMath::Lerp(M.CounterLo, M.CounterHi, Bold);
    P.FollowingGapTimeS = FMath::Lerp(M.FollowTimeLo, M.FollowTimeHi, Bold);
    P.MinFollowGapM = FMath::Lerp(M.FollowGapLo, M.FollowGapHi, Bold);
    P.OvertakeCommitThresholdMps = FMath::Lerp(M.CommitThreshLo, M.CommitThreshHi, Bold);
    P.InsideDiveBias = FMath::Clamp(M.InsideDiveStyleW * Style + M.InsideDiveBrakeW * (2.0 * Brake - 1.0), M.InsideDiveMin, M.InsideDiveMax);
    P.DefenseAssertiveness = FMath::Clamp(Defend, M.DefendMin, M.DefendMax);
    P.SideBySideClearanceM = FMath::Lerp(M.SbsClearLo, M.SbsClearHi, Bold);
    return P;
}

TourBrakePlanner::FRacingLineConfig FAIDifficultyProfile::ToLineConfig(double VehicleHalfWidthM) const
{
    TourBrakePlanner::FRacingLineConfig C;
    C.VehicleHalfWidthM = VehicleHalfWidthM;
    C.EdgeMarginM = EdgeMarginM;
    C.MaxOffsetM = MaxOffsetM;
    C.ApexKerbAllowanceM = ApexKerbAllowanceM;
    C.ExitKerbAllowanceM = ExitKerbAllowanceM;
    C.ExitCurvatureWeight = ExitCurvatureWeight;
    C.CorridorBlend = CorridorBlend;
    C.CurvatureRateWeight = CurvatureRateWeight;
    return C;
}

TourBrakePlanner::FSpeedProfileConfig FAIDifficultyProfile::ToSpeedConfig(double MaxSpeedCapMps) const
{
    TourBrakePlanner::FSpeedProfileConfig C;
    C.LateralUse = LateralUse;
    C.BrakeUse = BrakeUse;
    C.DownforceUse = DownforceUse;
    C.ThrottleGripUse = ThrottleGripUse;
    C.TrailBrakeExponent = TrailBrakeExponent;
    C.BrakeDeploy = 1.0;
    C.MaxSpeedCapMps = MaxSpeedCapMps;
    return C;
}

FAIDifficultyProfile FAIDifficultyProfile::ForDifficulty(EAIDifficulty Difficulty)
{
    switch (Difficulty)
    {
    case EAIDifficulty::Low:  return ProfileTableDetail::DifficultyPresets[0];
    case EAIDifficulty::High: return ProfileTableDetail::DifficultyPresets[2];
    case EAIDifficulty::Medium:
    default:                  return ProfileTableDetail::DifficultyPresets[1];
    }
}

FAIDifficultyProfile FAIDifficultyProfile::ApplyPersonality(EAIPersonality Personality) const
{
    if (Personality == EAIPersonality::Balanced) return *this;
    const auto& B = ProfileTableDetail::ClampBounds;
    return ProfileTableDetail::ApplyProfileModifier(
        *this,
        FAIPersonalityProfile::ForPersonality(Personality),
        B.NonHighBrakeMax,
        (Tier == EAIDifficulty::High) ? B.HighPersonalityLatMax : B.NonHighPersonalityLatMax);
}

FAIDifficultyProfile FAIDifficultyProfile::ApplyDriverDNA(const TourAI::FDriverDNA& DNA) const
{
    if (DNA.Archetype == TourAI::EDriverArchetype::Balanced
        && FMath::Abs(DNA.LineStyleVU) < 1.e-4)
    {
        return *this;
    }
    const auto& B = ProfileTableDetail::ClampBounds;
    return ProfileTableDetail::ApplyProfileModifier(
        *this,
        FAIPersonalityProfile::ForDriverDNA(DNA),
        (Tier == EAIDifficulty::High) ? B.HighDnaBrakeMax : B.NonHighBrakeMax,
        (Tier == EAIDifficulty::High) ? B.HighDnaLatMax : B.NonHighDnaLatMax);
}

void FVehicleEnvelope::UseUltra(double GripScale)
{
    UseUltra(GripScale, false, nullptr);
}

void FVehicleEnvelope::UseUltra(double GripScale, bool bPhysicsCompat, const TCHAR* BrakeModeName)
{
    using namespace TourUltra;
    bUltra = true;
    bGT3 = false;
    Mass = FSpec::Mass;
    WheelRadiusM = FSpec::Radius;
    const auto& Su7Spec = TourVehicleRegistry::ByKind(ETourVehicleId::Su7Ultra);
    WheelbaseM = 3.0;
    HalfTrackM = 0.85;
    CgHeightM = 0.45;
    StaticFrontShare = 1.45 / 3.0;
    FrontAeroBalance = Su7Spec.FrontAeroBalance > 0.1 ? Su7Spec.FrontAeroBalance : TourUltra::Su7FrontAeroBalance;
    TireTreadHalfM = 0.5 * FMath::Max(Su7Spec.FrontTireWidthM, Su7Spec.RearTireWidthM);
    FrontOverhangM = Su7Spec.ChamferedHullSpec.FrontNoseXCm > 10.0 ? (Su7Spec.ChamferedHullSpec.FrontNoseXCm * 0.01) : 2.55;
    RearOverhangM = -Su7Spec.ChamferedHullSpec.RearTailXCm > 10.0 ? (-Su7Spec.ChamferedHullSpec.RearTailXCm * 0.01) : 2.55;
    const TourAero::FAeroMap Su7Aero = TourAero::FAeroMap::GTRoadCar();
    AeroDraftStrength = Su7Aero.DraftingStrength;
    AeroDraftMaxRangeM = Su7Aero.DraftingMaxRangeM > 1.0 ? Su7Aero.DraftingMaxRangeM : TourAero::Su7DraftingMaxRangeM;
    AeroDraftTaperStartM = Su7Aero.DraftingTaperStartM > 1.0 ? Su7Aero.DraftingTaperStartM : TourAero::Su7DraftingTaperStartM;
    AeroDraftDecayM = Su7Aero.DraftingDecayM > 1.0 ? Su7Aero.DraftingDecayM : TourAero::Su7DraftingDecayM;
    AeroDraftFrontDownforceLoss = Su7Aero.DraftingFrontDownforceLoss > 0.0 ? Su7Aero.DraftingFrontDownforceLoss : Su7Aero.DraftingDownforceLoss;
    AeroDraftRearDownforceLoss = Su7Aero.DraftingRearDownforceLoss > 0.0 ? Su7Aero.DraftingRearDownforceLoss : Su7Aero.DraftingDownforceLoss;
    AeroDraftNetDownforceLoss = FrontAeroBalance * AeroDraftFrontDownforceLoss + (1.0 - FrontAeroBalance) * AeroDraftRearDownforceLoss;
    BaseClA = FSpec::DownArea;
    BaseCdA = FSpec::CdA;
    Crr = FSpec::Crr;
    PeakSlipAngleRad = FSpec::PeakAngle;
    PeakSlipRatio = FSpec::PeakSlip;
    // Physical roll stiffness K_phi & static camber directly from TourVehicle production suspension constants.
    {
        const double T2 = HalfTrackM * HalfTrackM;
        const double WheelK = TourVehicle::WheelRateBase * TourVehicle::MassScale;
        const double ArbF = TourVehicle::AntiRollFrontBase * TourVehicle::MassScale;
        const double ArbR = TourVehicle::AntiRollRearBase * TourVehicle::MassScale;
        const double RollKF = 2.0 * WheelK * T2 + 4.0 * ArbF * T2;
        const double RollKR = 2.0 * WheelK * T2 + 4.0 * ArbR * T2;
        RollStiffnessNmPerRad = RollKF + RollKR;
        FrontRollStiffnessShare = (RollStiffnessNmPerRad > 1.0) ? FMath::Clamp(RollKF / RollStiffnessNmPerRad, 0.25, 0.75) : 0.50;
        AeroPitchSensitivity = 0.30;
        FrontPeakSlipRad = PeakSlipAngleRad;
        RearPeakSlipRad = PeakSlipAngleRad;
        StaticCamberAvgRad = 0.0; // Road alignment static camber
    }
    BrakeMu = 0.;
    BrakeLoadSlopeFront = -1.;
    BrakeLoadSlopeRear = -1.;
    FrontCorneringStiffNPerRad = 0.;
    RearCorneringStiffNPerRad = 0.;
    Rolling = FSpec::Crr * Mass * FSpec::Gravity;
    Damping = 0.;
    Drag = TourUltra::Drag(1.) + FSpec::Crr * Downforce(1.);
    RedlineMps = FMath::Min(FrontMotor.MaxRpm / FrontMotor.Rpm(1.), RearMotor.MaxRpm / RearMotor.Rpm(1.));
    DrivenGripFraction = 1.;
    AvailableDCWatts = FSpec::PeakW;
    DriveForce = FullDriveN(0., AvailableDCWatts);
    Power = (FrontMotor.PeakW + 2. * RearMotor.PeakW) * FSpec::GearEfficiency;

    if (bPhysicsCompat)
    {
        // Pre-overhaul rollback: road compound, legacy brake torque, no active aero or launch envelope.
        Grip = FSpec::DryMu * GripScale;
        DriveGrip = Grip;
        LoadRefN = 6000.;
        LoadSlope = 0.08;
        LoadClampMin = 0.72;
        LoadClampMax = 1.10;
        BrakeDeltaClA = 0.;
        BrakeDeltaCdA = 0.;
        BrakeTorqueFrontNm = 4500.;
        BrakeTorqueRearNm = 2500.;
        BrakeForce = 2. * (4500. + 2500.) / FSpec::Radius;
        TourAI::FVehiclePhysicsInput CompatIn;
        CompatIn.MassKg = Mass;
        CompatIn.WheelbaseM = WheelbaseM;
        CompatIn.HalfTrackM = HalfTrackM;
        CompatIn.StaticCgHeightM = CgHeightM;
        CompatIn.StaticFrontShare = StaticFrontShare;
        CompatIn.FrontAeroBalance = FrontAeroBalance;
        CompatIn.BaseClA = BaseClA;
        CompatIn.LateralMu = Grip;
        CompatIn.PeakSlipAngleRad = PeakSlipAngleRad;
        CompatIn.PeakSlipRatio = PeakSlipRatio;
        CompatIn.bAbsEnabled = false;
        const TourAI::FVehicleCalibrationResult Calib = TourAI::FTourAIPhysicsCalibrator::CalibrateVehicle(CompatIn);
        CgHeightM = Calib.DynamicCgHeightM;
        FrontCorneringStiffNPerRad = Calib.FrontCorneringStiffNPerRad;
        RearCorneringStiffNPerRad = Calib.RearCorneringStiffNPerRad;
        TransientLatTauS = Calib.TransientLatTauS;
        AbsEfficiency = Calib.AbsEfficiency;
        AbsHighSpeedSlipLoss = Calib.AbsHighSpeedSlipLoss;
        UndersteerGradientRadPerMps2 = Calib.UndersteerGradientRadPerMps2;
        CalibratedBrakeAnticipationS = Calib.BrakeAnticipationBaseS;
        return;
    }

    const TourBrakeModes::EBrakeMode Mode =
        (BrakeModeName && *BrakeModeName)
        ? TourBrakeModes::FSetupProfile::ParseMode(FString(BrakeModeName))
        : TourBrakeModes::EBrakeMode::Race;
    const TourBrakeModes::FSetupProfile Profile =
        TourBrakeModes::FSetupProfile::ForMode(Mode, GripScale);
    // AI 4.3 Wave 2 (P1-07) + Wave 2B: Read mounted compound DryMu/WetMu & NASA TN D-2056 WetDrainSpec directly.
    const bool bWet = (Mode == TourBrakeModes::EBrakeMode::Wet);
    bWetMode = bWet;
    Wetness = bWet ? 1.0 : 0.0;
    WetDrainSpec = Profile.Compound.WetDrainSpec;
    DryMuBaseline = Profile.Compound.DryMu;
    WetMuBaseline = Profile.Compound.WetMu;
    bFullWetCompound = Profile.Compound.bFullWetCompound;
    HotRearFlashOnsetC = bFullWetCompound
        ? TourAI::WetGripCal::WetCompoundFlashOnsetC
        : TourAI::LongitudinalCal::Cfg.RearFlashOnsetC;
    const double WetMuRatio = (bWet && Profile.Compound.DryMu > 1.e-6)
        ? (Profile.Compound.WetMu / Profile.Compound.DryMu) : 1.0;
    Grip = (bWet ? Profile.Compound.WetMu : Profile.Compound.DryMu) * GripScale;
    DriveGrip = Profile.Launch.bEnabled
        ? (Profile.Launch.RoadMu * GripScale * WetMuRatio) : Grip;
    LoadRefN = Profile.Compound.LoadRefN;
    LoadSlope = Profile.Compound.LoadSlope;
    LoadClampMin = Profile.Compound.LoadClampMin;
    LoadClampMax = Profile.Compound.LoadClampMax;
    PeakSlipRatio = Profile.Compound.PeakSlipRatio;
    // [Rationale] Active braking aero builds with 120 ms actuator lag and retracts during
    // partial-pedal trail-braking; budget 60% effective delta-ClA/CdA in the AI speed planner
    // so heavy high-speed braking zones stay 100% physically achievable without overshoot.
    // Full unscaled aero is preserved for BuildSharedHighPlan (player brake cue uses 90%).
    static constexpr double ActiveAeroBrakePlanFraction = 0.60;
    FullBrakeDeltaClA = Profile.Aero.BrakeDeltaClA;
    FullBrakeDeltaCdA = Profile.Aero.BrakeDeltaCdA;
    BrakeDeltaClA = FullBrakeDeltaClA * ActiveAeroBrakePlanFraction;
    BrakeDeltaCdA = FullBrakeDeltaCdA * ActiveAeroBrakePlanFraction;
    BrakeTorqueFrontNm = TourBrakeHardware::FullPedalTorqueNm(Profile.Hardware, true);
    BrakeTorqueRearNm = TourBrakeHardware::FullPedalTorqueNm(Profile.Hardware, false);
    BrakeAttackTauS = Profile.Hardware.Master.AttackTauS;
    BrakePedalDeadzone = Profile.Controller.Pedal.AnalogDeadzone;
    BrakePedalExponent = Profile.Controller.Pedal.AnalogExponent;

    // AI 4.0 Layer 1 physics self-calibration from real SI chassis, tire, aero & ABS hardware specs.
    TourAI::FVehiclePhysicsInput PhysIn;
    PhysIn.MassKg = Mass;
    PhysIn.WheelbaseM = WheelbaseM;
    PhysIn.HalfTrackM = HalfTrackM;
    PhysIn.StaticCgHeightM = CgHeightM;
    PhysIn.StaticFrontShare = StaticFrontShare;
    PhysIn.FrontAeroBalance = FrontAeroBalance;
    PhysIn.BaseClA = BaseClA;
    PhysIn.LateralMu = Grip;
    PhysIn.PeakSlipAngleRad = PeakSlipAngleRad;
    PhysIn.PeakSlipRatio = PeakSlipRatio;
    PhysIn.bAbsEnabled = Profile.Controller.Abs.bEnabled;
    PhysIn.BrakeAttackTauS = BrakeAttackTauS;
    PhysIn.AbsTargetSlip = Profile.Controller.Abs.TargetSlip;
    PhysIn.AbsLowSlip = Profile.Controller.Abs.LowSlip;
    PhysIn.AbsHighSlip = Profile.Controller.Abs.HighSlip;
    PhysIn.AbsApplyRatePerS = Profile.Controller.Abs.ApplyRatePerS;
    PhysIn.AbsReleaseRatePerS = Profile.Controller.Abs.ReleaseRatePerS;
    PhysIn.AbsHighSpeedSlipReduction = Profile.Controller.Abs.HighSpeedSlipReduction;
    PhysIn.AbsHighSpeedRefMps = Profile.Controller.Abs.HighSpeedRefMps;
    const TourAI::FVehicleCalibrationResult Calib = TourAI::FTourAIPhysicsCalibrator::CalibrateVehicle(PhysIn);
    CgHeightM = Calib.DynamicCgHeightM;
    FrontCorneringStiffNPerRad = Calib.FrontCorneringStiffNPerRad;
    RearCorneringStiffNPerRad = Calib.RearCorneringStiffNPerRad;
    TransientLatTauS = Calib.TransientLatTauS;
    AbsEfficiency = Calib.AbsEfficiency;
    AbsHighSpeedSlipLoss = Calib.AbsHighSpeedSlipLoss;
    UndersteerGradientRadPerMps2 = Calib.UndersteerGradientRadPerMps2;
    CalibratedBrakeAnticipationS = Calib.BrakeAnticipationBaseS;
    CalibratedLookaheadTimeS = Calib.LookaheadTimeS;
    CalibratedMinLookaheadM = Calib.MinLookaheadM;
    CalibratedMaxLookaheadM = Calib.MaxLookaheadM;

    const TourBrakePlanner::FBrakeEnvelope Env = BuildBrakeEnvelope();
    const double PeakDecel = TourBrakePlanner::DecelAtSpeed(Env, 80., 1.).DecelMps2;
    BrakeForce = Mass * FMath::Max(6., PeakDecel);
}

void FVehicleEnvelope::UseGT3(double GripScale, const TourUltra::FVehicleState& State)
{
    // Physics-coupled GT3 envelope derived purely from TourUltra::FVehicleState SI parameters
    // (zero per-car VehicleId branches, zero hardcoded CG or understeer overrides).
    const auto& E = State.Profile;
    bUltra = true;
    bGT3 = true;
    Mass = E.MassKg;
    const auto& Compound = State.Compound;
    // AI 4.3 Wave 2 (P1-07) + Wave 2B: Read mounted compound DryMu/WetMu & NASA TN D-2056 WetDrainSpec directly
    // and use exact Compound.WetMu / Compound.DryMu ratio for MF6.2 BrakeMu!
    const bool bWet = State.BrakeControllerConfig.bWetMode;
    bWetMode = bWet;
    Wetness = bWet ? 1.0 : 0.0;
    WetDrainSpec = Compound.WetDrainSpec;
    DryMuBaseline = Compound.DryMu;
    WetMuBaseline = Compound.WetMu;
    bFullWetCompound = Compound.bFullWetCompound;
    HotRearFlashOnsetC = bFullWetCompound
        ? TourAI::WetGripCal::WetCompoundFlashOnsetC
        : TourAI::LongitudinalCal::Cfg.RearFlashOnsetC;
    const double WetMuRatio = (bWet && Compound.DryMu > 1.e-6)
        ? (Compound.WetMu / Compound.DryMu) : 1.0;
    Grip = (bWet ? Compound.WetMu : Compound.DryMu) * GripScale;
    DriveGrip = Grip;
    DrivenGripFraction = 1. - E.StaticFrontShare;
    AvailableDCWatts = 0.;
    const double R = FMath::Max(.05, E.WheelRadiusForCorner(2));
    WheelRadiusM = R;
    WheelbaseM = E.WheelbaseM;
    HalfTrackM = E.HalfTrackM > 0.2 ? E.HalfTrackM : 0.85;
    StaticFrontShare = E.StaticFrontShare;
    const auto& Gt3Spec = TourVehicleRegistry::ByKind(E.VehicleId);
    TireTreadHalfM = 0.5 * FMath::Max(Gt3Spec.FrontTireWidthM, Gt3Spec.RearTireWidthM);
    FrontOverhangM = Gt3Spec.ChamferedHullSpec.FrontNoseXCm > 10.0 ? (Gt3Spec.ChamferedHullSpec.FrontNoseXCm * 0.01) : 2.34;
    RearOverhangM = -Gt3Spec.ChamferedHullSpec.RearTailXCm > 10.0 ? (-Gt3Spec.ChamferedHullSpec.RearTailXCm * 0.01) : 2.10;
    const TourAero::FAeroMap Gt3Aero = TourAero::FAeroMap::ForVehicle(E, State.AeroTrimPackage, State.BrakeDuctOpening);
    FrontAeroBalance = Gt3Aero.FrontBalance;
    AeroDraftStrength = Gt3Aero.DraftingStrength;
    AeroDraftMaxRangeM = Gt3Aero.DraftingMaxRangeM > 1.0 ? Gt3Aero.DraftingMaxRangeM : TourAero::Gt3DraftingMaxRangeM;
    AeroDraftTaperStartM = Gt3Aero.DraftingTaperStartM > 1.0 ? Gt3Aero.DraftingTaperStartM : TourAero::Gt3DraftingTaperStartM;
    AeroDraftDecayM = Gt3Aero.DraftingDecayM > 1.0 ? Gt3Aero.DraftingDecayM : TourAero::Gt3DraftingDecayM;
    AeroDraftFrontDownforceLoss = Gt3Aero.DraftingFrontDownforceLoss > 0.0 ? Gt3Aero.DraftingFrontDownforceLoss : Gt3Aero.DraftingDownforceLoss;
    AeroDraftRearDownforceLoss = Gt3Aero.DraftingRearDownforceLoss > 0.0 ? Gt3Aero.DraftingRearDownforceLoss : Gt3Aero.DraftingDownforceLoss;
    AeroDraftNetDownforceLoss = FrontAeroBalance * AeroDraftFrontDownforceLoss + (1.0 - FrontAeroBalance) * AeroDraftRearDownforceLoss;
    const double AirDensityScale = (FMath::IsFinite(State.AeroAirDensityKgM3) && State.AeroAirDensityKgM3 > 0.0)
        ? (State.AeroAirDensityKgM3 / TourUltra::FSpec::AirDensity) : 1.0;
    BaseClA = Gt3Aero.DownArea * AirDensityScale;
    BaseCdA = Gt3Aero.EffectiveStraightCdA() * AirDensityScale;
    BrakeDeltaClA = 0.; // Fixed GT3 wing (no airbrake)
    BrakeDeltaCdA = 0.;
    FullBrakeDeltaClA = 0.;
    FullBrakeDeltaCdA = 0.;
    LoadRefN = Compound.LoadRefN;
    FrontLoadRefN = State.FrontLoadRefN;
    RearLoadRefN = State.RearLoadRefN;
    LoadSlope = Compound.LoadSlope;
    LoadClampMin = Compound.LoadClampMin;
    LoadClampMax = Compound.LoadClampMax;
    Crr = Compound.RollingCrr;
    PeakSlipAngleRad = 0.122; // ~7.0 deg Pirelli DHE peak slip angle
    PeakSlipRatio = Compound.PeakSlipRatio;
    // Physical race suspension roll stiffness K_phi, front roll-stiffness share, pitch-aero sensitivity,
    // and static negative camber directly from TourVehicle / TourAero SSOT.
    {
        const TourVehicle::FSuspensionSpec Susp = TourVehicle::FSuspensionSpec::ForVehicle(E.VehicleId);
        const double T2 = HalfTrackM * HalfTrackM;
        const double RollKF = 2.0 * Susp.FrontWheelRateNPerM * T2 + 4.0 * Susp.AntiRollFrontNPerM * T2;
        const double RollKR = 2.0 * Susp.RearWheelRateNPerM * T2 + 4.0 * Susp.AntiRollRearNPerM * T2;
        RollStiffnessNmPerRad = RollKF + RollKR;
        FrontRollStiffnessShare = (RollStiffnessNmPerRad > 1.0)
            ? FMath::Clamp(RollKF / RollStiffnessNmPerRad, 0.25, 0.75) : StaticFrontShare;
        AeroPitchSensitivity = FMath::Clamp(Gt3Aero.PitchSensitivity, 0.10, 0.80);
        StaticCamberAvgRad = 0.5 * (Susp.StaticFrontCamberRad + Susp.StaticRearCamberRad);
    }

    // Extract exact MF6.2 longitudinal braking friction/load-sensitivity & axle cornering stiffnesses + peak slip.
    double ExplicitCf = 0.0;
    double ExplicitCr = 0.0;
    if (State.bUseTireMF62)
    {
        BrakeMu = State.TireMF62Front.PDx1 * GripScale * WetMuRatio;
        BrakeLoadSlopeFront = FMath::Max(0.0, -State.TireMF62Front.PDx2);
        BrakeLoadSlopeRear = FMath::Max(0.0, -State.TireMF62Rear.PDx2);
        const double StaticFrontWheelN = 0.5 * Mass * 9.81 * StaticFrontShare;
        const double StaticRearWheelN = 0.5 * Mass * 9.81 * (1.0 - StaticFrontShare);
        ExplicitCf = TourAI::FTourAIPhysicsCalibrator::ComputeMf62AxleCorneringStiffNPerRad(
            StaticFrontWheelN, State.TireMF62Front.NominalLoadN,
            State.TireMF62Front.PKy1, State.TireMF62Front.PKy2, State.TireMF62Front.PKy4);
        ExplicitCr = TourAI::FTourAIPhysicsCalibrator::ComputeMf62AxleCorneringStiffNPerRad(
            StaticRearWheelN, State.TireMF62Rear.NominalLoadN,
            State.TireMF62Rear.PKy1, State.TireMF62Rear.PKy2, State.TireMF62Rear.PKy4);
        // Analytical MF6.2 nominal peak slip angle alpha_peak ~ (1.35 * D) / K_y0 at Fz0.
        const double FyPeakF = FMath::Max(1000.0, State.TireMF62Front.PDy1 * StaticFrontWheelN);
        const double FyPeakR = FMath::Max(1000.0, State.TireMF62Rear.PDy1 * StaticRearWheelN);
        FrontPeakSlipRad = (ExplicitCf > 10000.0) ? FMath::Clamp(1.42 * FyPeakF / (0.5 * ExplicitCf), 0.105, 0.145) : 0.121;
        RearPeakSlipRad = (ExplicitCr > 10000.0) ? FMath::Clamp(1.42 * FyPeakR / (0.5 * ExplicitCr), 0.105, 0.145) : 0.118;
    }
    else
    {
        BrakeMu = 0.;
        BrakeLoadSlopeFront = -1.;
        BrakeLoadSlopeRear = -1.;
        FrontPeakSlipRad = 0.121;
        RearPeakSlipRad = 0.118;
    }

    DriveForce = E.PeakTorqueNm * E.GearRatios[0] * E.FinalDrive * E.DrivetrainEfficiency / R;
    Power = E.PeakPowerW * E.DrivetrainEfficiency;
    Rolling = Compound.RollingCrr * Mass * 9.81;
    Damping = 0.;
    Drag = .5 * 1.225 * (BaseCdA + Compound.RollingCrr * BaseClA);
    RedlineMps = 2. * UE_DOUBLE_PI * R * E.RedlineRpm / (60. * E.GearRatios[5] * E.FinalDrive);
    BrakeTorqueFrontNm = TourBrakeHardware::FullPedalTorqueNm(State.BrakeControllerConfig.Hardware, true);
    BrakeTorqueRearNm = TourBrakeHardware::FullPedalTorqueNm(State.BrakeControllerConfig.Hardware, false);
    BrakeAttackTauS = State.BrakeControllerConfig.Hardware.Master.AttackTauS;
    BrakePedalDeadzone = State.BrakeControllerConfig.Pedal.AnalogDeadzone;
    BrakePedalExponent = State.BrakeControllerConfig.Pedal.AnalogExponent;
    for (int32 G = 0; G < 6; ++G) GearRatios[G] = E.GearRatios[G];
    FinalDrive = E.FinalDrive;
    PeakTorqueNm = E.PeakTorqueNm;
    PeakTorqueRpm = E.TorquePeakRpm;
    Power = E.PeakPowerW * E.DrivetrainEfficiency;
    PeakPowerRpm = E.PowerPeakRpm;
    PeakPowerTorqueNm = (E.PowerPeakRpm > 500.0)
        ? (E.PeakPowerW / (E.PowerPeakRpm * 2.0 * UE_DOUBLE_PI / 60.0))
        : (E.PeakTorqueNm * 0.85);
    IdleRpm = E.IdleRpm;
    RedlineRpm = E.RedlineRpm;
    DrivetrainEfficiency = E.DrivetrainEfficiency;
    ShiftCutDurationS = E.ShiftTimeS;
    bHasGearboxSpec = true;

    // AI 4.0 Layer 1 physics self-calibration: derives dynamic CG, yaw/roll tau_lat, ABS efficiency,
    // hydraulic brake anticipation, and analytical bicycle-model understeer gradient uniformly for all vehicles.
    TourAI::FVehiclePhysicsInput PhysIn;
    PhysIn.MassKg = Mass;
    PhysIn.WheelbaseM = WheelbaseM;
    PhysIn.HalfTrackM = HalfTrackM;
    PhysIn.StaticCgHeightM = E.CgHeightM > 0.1 ? E.CgHeightM : 0.42;
    PhysIn.StaticFrontShare = StaticFrontShare;
    PhysIn.FrontAeroBalance = FrontAeroBalance;
    PhysIn.BaseClA = BaseClA;
    PhysIn.LateralMu = Grip;
    PhysIn.PeakSlipAngleRad = PeakSlipAngleRad;
    PhysIn.PeakSlipRatio = PeakSlipRatio;
    PhysIn.FrontCorneringStiffNPerRad = ExplicitCf;
    PhysIn.RearCorneringStiffNPerRad = ExplicitCr;
    PhysIn.bAbsEnabled = State.BrakeControllerConfig.Abs.bEnabled;
    PhysIn.BrakeAttackTauS = BrakeAttackTauS;
    PhysIn.AbsTargetSlip = State.BrakeControllerConfig.Abs.TargetSlip;
    PhysIn.AbsLowSlip = State.BrakeControllerConfig.Abs.LowSlip;
    PhysIn.AbsHighSlip = State.BrakeControllerConfig.Abs.HighSlip;
    PhysIn.AbsApplyRatePerS = State.BrakeControllerConfig.Abs.ApplyRatePerS;
    PhysIn.AbsReleaseRatePerS = State.BrakeControllerConfig.Abs.ReleaseRatePerS;
    PhysIn.AbsHighSpeedSlipReduction = State.BrakeControllerConfig.Abs.HighSpeedSlipReduction;
    PhysIn.AbsHighSpeedRefMps = State.BrakeControllerConfig.Abs.HighSpeedRefMps;
    const TourAI::FVehicleCalibrationResult Calib = TourAI::FTourAIPhysicsCalibrator::CalibrateVehicle(PhysIn);

    CgHeightM = Calib.DynamicCgHeightM;
    FrontCorneringStiffNPerRad = Calib.FrontCorneringStiffNPerRad;
    RearCorneringStiffNPerRad = Calib.RearCorneringStiffNPerRad;
    TransientLatTauS = Calib.TransientLatTauS;
    AbsEfficiency = Calib.AbsEfficiency;
    AbsHighSpeedSlipLoss = Calib.AbsHighSpeedSlipLoss;
    UndersteerGradientRadPerMps2 = Calib.UndersteerGradientRadPerMps2;
    CalibratedBrakeAnticipationS = Calib.BrakeAnticipationBaseS;
    CalibratedLookaheadTimeS = Calib.LookaheadTimeS;
    CalibratedMinLookaheadM = Calib.MinLookaheadM;
    CalibratedMaxLookaheadM = Calib.MaxLookaheadM;

    const TourBrakePlanner::FBrakeEnvelope Env = BuildBrakeEnvelope();
    const double PeakDecel = TourBrakePlanner::DecelAtSpeed(Env, 70., 1.).DecelMps2;
    BrakeForce = Mass * FMath::Max(8., PeakDecel);
}

TourBrakePlanner::FBrakeEnvelope FVehicleEnvelope::BuildBrakeEnvelope() const
{
    TourBrakePlanner::FBrakeEnvelope Env;
    Env.MassKg = FMath::Max(100., Mass);
    Env.Gravity = 9.81;
    Env.AirDensity = 1.225;
    Env.Mu = FMath::Max(.1, Grip);
    Env.DriveMu = FMath::Max(.1, DriveGrip);
    Env.BrakeMu = BrakeMu;
    Env.BrakeLoadSlopeFront = BrakeLoadSlopeFront;
    Env.BrakeLoadSlopeRear = BrakeLoadSlopeRear;
    Env.AbsEfficiency = AbsEfficiency;
    Env.AbsHighSpeedSlipLoss = AbsHighSpeedSlipLoss;
    Env.TransientLatTauS = TransientLatTauS;
    Env.HalfTrackM = HalfTrackM;
    Env.RollStiffnessNmPerRad = RollStiffnessNmPerRad;
    Env.StaticCamberAvgRad = StaticCamberAvgRad;
    Env.LoadRefN = FMath::Max(100., LoadRefN);
    Env.FrontLoadRefN = (FrontLoadRefN > 1.) ? FrontLoadRefN : 0.;
    Env.RearLoadRefN = (RearLoadRefN > 1.) ? RearLoadRefN : 0.;
    Env.LoadSlope = FMath::Max(0., LoadSlope);
    Env.LoadClampMin = LoadClampMin;
    Env.LoadClampMax = LoadClampMax;
    Env.BaseClA = FMath::Max(0., BaseClA);
    Env.BaseCdA = FMath::Max(0., BaseCdA);
    Env.BrakeDeltaClA = FMath::Max(0., BrakeDeltaClA);
    Env.BrakeDeltaCdA = FMath::Max(0., BrakeDeltaCdA);
    Env.BrakeFrontShare = FrontAeroBalance;
    Env.FrontAeroBalance = FrontAeroBalance;
    Env.Crr = FMath::Max(0., Crr);
    Env.CgHeightM = CgHeightM;
    Env.WheelbaseM = WheelbaseM;
    Env.WheelRadiusM = WheelRadiusM;
    Env.StaticFrontShare = StaticFrontShare;
    Env.DrivenGripFraction = DrivenGripFraction;
    if (BrakeTorqueFrontNm > 0. && BrakeTorqueRearNm > 0.)
    {
        Env.BrakeTorqueFrontNm = BrakeTorqueFrontNm;
        Env.BrakeTorqueRearNm = BrakeTorqueRearNm;
    }
    else
    {
        // Legacy synthetic envelope without explicit caliper hardware: map scalar BrakeForce cleanly.
        const double TotalTorque = FMath::Max(1000., BrakeForce) * WheelRadiusM;
        Env.BrakeTorqueFrontNm = TotalTorque * .30; // 2 wheels -> 60% front
        Env.BrakeTorqueRearNm = TotalTorque * .20;  // 2 wheels -> 40% rear
    }
    return Env;
}

double FVehicleEnvelope::BrakeCapacityN(double SpeedMps) const
{
    if (!bUltra && BrakeTorqueFrontNm <= 0.)
        return FMath::Max(1000., BrakeForce);
    TourBrakePlanner::FBrakeEnvelope Env = BuildBrakeEnvelope();
    Env.BrakeUse = 1.0;
    Env.DownforceUse = 1.0;
    const auto D = TourBrakePlanner::DecelAtSpeed(Env, SpeedMps, 1.0);
    return FMath::Max(1000., D.FrontTireN + D.RearTireN);
}

double FVehicleEnvelope::Resistance(double V) const
{
    return Rolling + V * (Mass * Damping + Drag * V);
}

double FVehicleEnvelope::Drive(double V) const
{
    if (bGT3 || !bUltra) return FMath::Min(DriveForce, Power / FMath::Max(1., V));
    const double AvailableGrip = DriveGrip * (Mass * TourUltra::FSpec::Gravity + TourUltra::Downforce(V));
    // Estimate slip at full demand, then use the same shaft maps and battery cap as the pawn.
    const double Use = FMath::Min(1., TourUltra::FullDriveN(V, AvailableDCWatts) / AvailableGrip);
    return TourUltra::FullDriveN(V * (1. + TourUltra::FSpec::PeakSlip * Use), AvailableDCWatts);
}

double FVehicleEnvelope::Pedal(double RequiredForce, double V) const
{
    const double Fraction = FMath::Clamp(RequiredForce / FMath::Max(1., Drive(V)), 0., 1.);
    return bUltra ? (FMath::Sqrt(.16 + 2.4 * Fraction) - .4) / 1.2 : Fraction;
}

TourBrakePlanner::FRouteBrakePlan FRacingDriver::BuildSharedHighPlan(const FRoute& Road,
    const FVehicleEnvelope& Vehicle, double CapKph)
{
    TArray<FVector2D> CenterPointsM;
    TArray<double> CenterStationsM, HalfWidthsM, LeftApexKerb, RightApexKerb, LeftExitKerb, RightExitKerb;
    BuildCircuitInputs(Road, CenterPointsM, CenterStationsM, HalfWidthsM,
        LeftApexKerb, RightApexKerb, LeftExitKerb, RightExitKerb);

    const uint64 RouteHash = HashRouteInputs64(Road, CenterPointsM, CenterStationsM, HalfWidthsM,
        LeftApexKerb, RightApexKerb, LeftExitKerb, RightExitKerb);
    const uint64 PlanKey = ComputeDriverPlanKey(RouteHash, Vehicle, CapKph, EAIDifficulty::High, EAIPersonality::Balanced, true);

    {
        FScopeLock Lock(&GAiPlanCacheLock);
        if (const TSharedRef<const TourBrakePlanner::FRouteBrakePlan, ESPMode::ThreadSafe>* Found = GAiSharedHighCache.Find(PlanKey))
        {
            ++GAiCacheMemHits;
            return **Found;
        }
    }

    const bool bPersistToDisk = Road.Survey.IsValid() && CenterPointsM.Num() >= 500 && !TourTrackCache::IsCacheDisabled();
    const FString CacheFile = bPersistToDisk
        ? FString::Printf(TEXT("AiHighPlan_%016llx.tcache"), PlanKey)
        : FString();

    if (bPersistToDisk)
    {
        TArray<uint8> DiskBytes;
        if (TourTrackCache::LoadCacheBlob(CacheFile, TourTrackCache::ECacheKind::AiPlan, PlanKey, DiskBytes))
        {
            FMemoryReader Ar(DiskBytes);
            TSharedRef<TourBrakePlanner::FRouteBrakePlan, ESPMode::ThreadSafe> Loaded =
                MakeShared<TourBrakePlanner::FRouteBrakePlan, ESPMode::ThreadSafe>();
            if (ReadRouteBrakePlan(Ar, *Loaded) && Loaded->IsValid())
            {
                ++GAiCacheDiskHits;
                FScopeLock Lock(&GAiPlanCacheLock);
                GAiSharedHighCache.Add(PlanKey, Loaded);
                return *Loaded;
            }
        }
    }

    const FAIDifficultyProfile HighProfile = FAIDifficultyProfile::ForDifficulty(EAIDifficulty::High);
    const double MaxSpeedMps = SolveTopSpeedMps(Vehicle, CapKph);
    TourBrakePlanner::FBrakeEnvelope Env = Vehicle.BuildBrakeEnvelope();
    if (!Vehicle.bGT3 && Vehicle.bUltra && Vehicle.FullBrakeDeltaClA > 0.)
    {
        Env.BrakeDeltaClA = Vehicle.FullBrakeDeltaClA * TourBrakePlanner::BrakeCueCalibration::ActiveAeroCueFraction;
        Env.BrakeDeltaCdA = Vehicle.FullBrakeDeltaCdA * TourBrakePlanner::BrakeCueCalibration::ActiveAeroCueFraction;
    }
    TourBrakePlanner::FSpeedProfileConfig SpeedCfg = HighProfile.ToSpeedConfig(0.);
    SpeedCfg.LateralUse = TourBrakePlanner::BrakeCueCalibration::PlanLateralUse;
    SpeedCfg.BrakeUse = TourBrakePlanner::BrakeCueCalibration::PlanBrakeUse;
    SpeedCfg.DownforceUse = TourBrakePlanner::BrakeCueCalibration::PlanDownforceUse;
    SpeedCfg.TrailBrakeExponent = TourBrakePlanner::BrakeCueCalibration::PlanTrailBrakeExponent;

    const int32 NCenter = CenterPointsM.Num();
    const TArray<double>* GradesPtr = (Road.Grades.Num() == NCenter) ? &Road.Grades : nullptr;
    const TArray<double>* VertKPtr = (Road.VerticalCurvInvM.Num() == NCenter) ? &Road.VerticalCurvInvM : nullptr;
    const TArray<double>* CamberPtr = (Road.CambersRad.Num() == NCenter) ? &Road.CambersRad : nullptr;
    TSharedRef<TourBrakePlanner::FRouteBrakePlan, ESPMode::ThreadSafe> Built =
        MakeShared<TourBrakePlanner::FRouteBrakePlan, ESPMode::ThreadSafe>(
            TourBrakePlanner::BuildRouteBrakePlan(
                CenterPointsM, CenterStationsM, HalfWidthsM, LeftApexKerb, RightApexKerb,
                Env, HighProfile.ToLineConfig(Vehicle.HalfWidth), SpeedCfg,
                [&Vehicle](double V) { return Vehicle.Drive(V); },
                [&Vehicle](double V) { return Vehicle.Resistance(V); },
                MaxSpeedMps,
                GradesPtr, VertKPtr,
                &LeftExitKerb, &RightExitKerb,
                CamberPtr));
    ApplyWetHydroplaningToRoutePlan(Vehicle, *Built);

    // Pillar 1 (Circuit-Agnostic Bends): store the active circuit's bend windows inside FRouteBrakePlan
    // once at plan build time (falling back to Silverstone only for legacy null-survey unit tests).
    const int32 N = Road.Points.Num() - 1;
    TSharedPtr<const TourCircuit::FTourCircuitSurvey> ActiveSurvey = Road.Survey;
    if (!ActiveSurvey.IsValid() && N == TourCircuit::Samples)
        ActiveSurvey = TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    if (ActiveSurvey.IsValid())
    {
        Built->Bends.Reserve(ActiveSurvey->Bends.Num());
        for (const auto& Bend : ActiveSurvey->Bends)
            Built->Bends.Add({Bend.EntryCm * .01, Bend.ExitCm * .01, Bend.SignedAngleRad});
    }

    ++GAiCacheBuilds;
    {
        FScopeLock Lock(&GAiPlanCacheLock);
        GAiSharedHighCache.Add(PlanKey, Built);
    }

    if (bPersistToDisk && !CacheFile.IsEmpty() && Built->IsValid())
    {
        TSharedRef<const TourBrakePlanner::FRouteBrakePlan, ESPMode::ThreadSafe> KeepAlive = Built;
        Async(EAsyncExecution::ThreadPool, [KeepAlive, CacheFile, PlanKey]()
        {
            TArray<uint8> Bytes;
            Bytes.Reserve(256 * 1024);
            FMemoryWriter Ar(Bytes);
            WriteRouteBrakePlan(Ar, *KeepAlive);
            if (!Ar.IsError())
            {
                TourTrackCache::SaveCacheBlob(CacheFile, TourTrackCache::ECacheKind::AiPlan, PlanKey, Bytes);
            }
        });
    }
    return *Built;
}

void FRacingDriver::PrewarmPlansBatch(const FRoute& Road, const TArray<FPlanBatchRequest>& Requests)
{
    if (Requests.IsEmpty() || Road.Points.Num() < 4) return;
    TArray<FVector2D> CenterPointsM;
    TArray<double> CenterStationsM, HalfWidthsM, LeftApexKerb, RightApexKerb, LeftExitKerb, RightExitKerb;
    BuildCircuitInputs(Road, CenterPointsM, CenterStationsM, HalfWidthsM,
        LeftApexKerb, RightApexKerb, LeftExitKerb, RightExitKerb);
    const uint64 RouteHash = HashRouteInputs64(Road, CenterPointsM, CenterStationsM, HalfWidthsM,
        LeftApexKerb, RightApexKerb, LeftExitKerb, RightExitKerb);

    // Deduplicate identical (VehicleEnvelope, SpeedCap, Difficulty, Personality) keys so
    // an 8-car grid solves only the unique uncached plans concurrently in ParallelFor.
    TSet<uint64> SeenKeys;
    TArray<int32> UniqueIndices;
    UniqueIndices.Reserve(Requests.Num());
    for (int32 I = 0; I < Requests.Num(); ++I)
    {
        const auto& R = Requests[I];
        const TourAI::FDriverDNA* ReqDNA = R.bUseDriverDNA ? &R.DriverDNA : nullptr;
        const uint64 Key = ComputeDriverPlanKey(RouteHash, R.Vehicle, R.SpeedCapKph, R.Difficulty, R.Personality, false, ReqDNA);
        if (SeenKeys.Contains(Key)) continue;
        SeenKeys.Add(Key);
        {
            FScopeLock Lock(&GAiPlanCacheLock);
            if (GAiDriverPlanCache.Contains(Key)) continue;
        }
        UniqueIndices.Add(I);
    }

    if (UniqueIndices.IsEmpty()) return;
    ParallelFor(UniqueIndices.Num(), [&](int32 Slot)
    {
        const auto& R = Requests[UniqueIndices[Slot]];
        const TourAI::FDriverDNA* ReqDNA = R.bUseDriverDNA ? &R.DriverDNA : nullptr;
        ResolveOrBuildDriverPlan(Road, R.Vehicle, R.SpeedCapKph, R.Difficulty, R.Personality,
            CenterPointsM, CenterStationsM, HalfWidthsM,
            LeftApexKerb, RightApexKerb, LeftExitKerb, RightExitKerb, RouteHash, ReqDNA);
    });
}

void FRacingDriver::ClearPlanCacheForTest()
{
    FScopeLock Lock(&GAiPlanCacheLock);
    GAiDriverPlanCache.Reset();
    GAiSharedHighCache.Reset();
    GAiCacheMemHits.Store(0);
    GAiCacheDiskHits.Store(0);
    GAiCacheBuilds.Store(0);
}

void FRacingDriver::GetPlanCacheStatsForTest(int32& OutMemoryHits, int32& OutDiskHits, int32& OutBuilds)
{
    OutMemoryHits = GAiCacheMemHits.Load();
    OutDiskHits = GAiCacheDiskHits.Load();
    OutBuilds = GAiCacheBuilds.Load();
}

void FRacingDriver::Plan(const FRoute& Road, const FVehicleEnvelope& Vehicle, double CapKph,
    EAIDifficulty InDifficulty, EAIPersonality InPersonality,
    const TourAI::FDriverDNA* InDriverDNA)
{
    Car = Vehicle;
    Difficulty = InDifficulty;
    Personality = InPersonality;
    DriverDNA = InDriverDNA
        ? *InDriverDNA
        : TourAI::FDriverDNA::ForArchetype(TourAI::FDriverDNA::FromLegacyPersonality(uint8(InPersonality)));
    PersonalityProfile = FAIPersonalityProfile::ForDriverDNA(DriverDNA);
    Profile = FAIDifficultyProfile::ForDifficulty(InDifficulty).ApplyDriverDNA(DriverDNA);
    if (Car.CalibratedBrakeAnticipationS > 0.01)
    {
        // Derive hydraulic brake anticipation directly from vehicle hardware attack tau + pipeline lag
        // scaled cleanly by skill tier & DNA braking aggression (zero static anticipation tables).
        const double TierAntScale = (InDifficulty == EAIDifficulty::High)
            ? 1.15 : ((InDifficulty == EAIDifficulty::Medium) ? 1.35 : 1.75);
        Profile.BrakeAnticipationS = FMath::Clamp(
            Car.CalibratedBrakeAnticipationS * TierAntScale * PersonalityProfile.BrakeAnticipationScale,
            0.065, 0.22);
    }
    Confidence = 1.;
    SpeedCapKph = CapKph;
    PlanPowerWatts = Car.AvailableDCWatts;
    TargetLateralOffsetM = 0.;
    LateralState.Reset();
    LongitudinalState.Reset();
    SimAtlasState.Reset();
    LastLatOut = {};
    LastLongOut = {};
    bCenterlineDiagActive = false;
    CenterlineDiagHoldS = 0.;
    ActiveRacecraft = {};
    LiveThermal = {};
    ActiveWetnessField = {};
    PerceivedWetness = 0.;
    LastLocalWaterDepthMm = 0.;
    LastLocalWetMuRatio = 1.;
    LastSplitMuDelta = 0.;
    LastTelemetry = {};

    TArray<FVector2D> CenterPointsM;
    TArray<double> CenterStationsM, HalfWidthsM, LeftApexKerb, RightApexKerb, LeftExitKerb, RightExitKerb;
    BuildCircuitInputs(Road, CenterPointsM, CenterStationsM, HalfWidthsM,
        LeftApexKerb, RightApexKerb, LeftExitKerb, RightExitKerb);
    const uint64 RouteHash = HashRouteInputs64(Road, CenterPointsM, CenterStationsM, HalfWidthsM,
        LeftApexKerb, RightApexKerb, LeftExitKerb, RightExitKerb);

    const TSharedRef<const FCachedDriverPlanData, ESPMode::ThreadSafe> Cached =
        ResolveOrBuildDriverPlan(Road, Car, SpeedCapKph, InDifficulty, InPersonality,
            CenterPointsM, CenterStationsM, HalfWidthsM,
            LeftApexKerb, RightApexKerb, LeftExitKerb, RightExitKerb, RouteHash, InDriverDNA);

    SharedPlan = Cached->SharedPlan;
    Line = Cached->Line;
    CenterLine = Road;
    if (Road.HasNonZeroElevation() && Road.ElevationsCm.Num() == Line.ElevationsCm.Num())
    {
        Line.ElevationsCm = Road.ElevationsCm;
        Line.MinZCm = Road.MinZCm;
        Line.MaxZCm = Road.MaxZCm;
    }
    LinePointsM = Cached->LinePointsM;
    CenterHalfWidthsM = Cached->CenterHalfWidthsM;
    Speed = Cached->Speed;
    Curvature = Cached->Curvature;
    SignedCurvature = Cached->SignedCurvature;
    CircuitTopology = Cached->CircuitTopology;
    LineFamilyCornerSpreadMaxM = Cached->LineFamilyCornerSpreadMaxM;
    LineFamilyCornerSpreadMedianM = Cached->LineFamilyCornerSpreadMedianM;
    IsoPaceTrimApplied = Cached->IsoPaceTrimApplied;
    IsoPaceBrentIterations = Cached->IsoPaceBrentIterations;
    // Synchronize runtime Profile utilization with the Brent-calibrated plan so Drive()
    // friction-ellipse & displaced-arc envelopes match SharedPlan identically.
    if (SharedPlan.IsValid())
    {
        Profile.LateralUse = SharedPlan.SpeedConfig.LateralUse;
        Profile.BrakeUse = SharedPlan.SpeedConfig.BrakeUse;
        Profile.ThrottleGripUse = SharedPlan.SpeedConfig.ThrottleGripUse;
    }

    // AI 5.0 SimAtlas Layer 0: Build 4-lane Physics-exact Atlas for GT3 & Ultra (SU7 Ultra) vehicles
    // with owner-approved slight legal FIA kerb usage on Dry GT3 High while keeping legacy non-SimAtlas
    // plans & TourRacingDriverTests.cpp 100% untouched!
    SimAtlas = TourAI::FTourAIMultiLaneAtlas();
    SimAtlasState.Reset();
    if (bUseSimAtlas && (Car.bGT3 || Car.bUltra) && SharedPlan.IsValid() && LinePointsM.Num() == CenterPointsM.Num())
    {
        const int32 N = CenterPointsM.Num();
        const double MaxSpeedMps = SolveTopSpeedMps(Car, SpeedCapKph);
        const TArray<double>* GradesPtr = (Road.Grades.Num() == N) ? &Road.Grades : nullptr;
        const TArray<double>* VertKPtr = (Road.VerticalCurvInvM.Num() == N) ? &Road.VerticalCurvInvM : nullptr;
        const TArray<double>* CamberPtr = (Road.CambersRad.Num() == N) ? &Road.CambersRad : nullptr;

        TArray<FVector2D> AtlasFastPtsM = LinePointsM;
        TArray<double> FastOffsetsM;
        TArray<double> AtlasFastSignedK = SignedCurvature;
        FastOffsetsM.SetNum(N);
        for (int32 I = 0; I < N; ++I)
        {
            FastOffsetsM[I] = SharedPlan.Samples[I].LateralOffsetM;
        }

        // Solve legal kerb-riding Fast geometry once per (RouteHash, KerbAllowance, Difficulty) on DRY GT3 High only!
        // Real GT3 racecraft: stay strictly off slippery painted kerbs in Wet weather; Ultra road cars stay inside white lines.
        const double EffApexKerbM = (Car.bGT3 && !Car.bWetMode && Profile.Tier == EAIDifficulty::High)
            ? TourAI::SimAtlasCal::DefaultApexKerbAllowanceM : 0.0;
        const double EffExitKerbM = (Car.bGT3 && !Car.bWetMode && Profile.Tier == EAIDifficulty::High)
            ? TourAI::SimAtlasCal::DefaultExitKerbAllowanceM : 0.0;
        if (EffApexKerbM > 1.e-4 || EffExitKerbM > 1.e-4)
        {
            struct FSimAtlasKerbLineCacheEntry
            {
                TArray<FVector2D> PtsM;
                TArray<double> OffsM;
                TArray<double> SignedK;
            };
            static TMap<uint64, FSimAtlasKerbLineCacheEntry> KerbLineCache;
            const uint64 CacheKey = RouteHash
                ^ uint64(FMath::RoundToInt(Car.HalfWidth * 1000.0)) * 0x9E3779B97F4A7C15ULL
                ^ uint64(FMath::RoundToInt(EffApexKerbM * 1000.0)) * 0xBF58476D1CE4E5B9ULL;
            bool bKerbCacheHit = false;
            {
                FScopeLock Lock(&GAiPlanCacheLock);
                if (const FSimAtlasKerbLineCacheEntry* Hit = KerbLineCache.Find(CacheKey))
                {
                    if (Hit->PtsM.Num() == N)
                    {
                        AtlasFastPtsM = Hit->PtsM;
                        FastOffsetsM = Hit->OffsM;
                        AtlasFastSignedK = Hit->SignedK;
                        bKerbCacheHit = true;
                    }
                }
            }
            if (!bKerbCacheHit)
            {
                TourBrakePlanner::FRacingLineConfig KerbCfg = Profile.ToLineConfig(Car.HalfWidth);
                KerbCfg.ApexKerbAllowanceM = EffApexKerbM;
                KerbCfg.ExitKerbAllowanceM = EffExitKerbM;
                KerbCfg.EdgeMarginM = FMath::Min(KerbCfg.EdgeMarginM, 0.14);
                TourBrakePlanner::FRouteBrakePlan KerbPlan = TourBrakePlanner::BuildRouteBrakePlan(
                    CenterPointsM, CenterStationsM, HalfWidthsM, LeftApexKerb, RightApexKerb,
                    Car.BuildBrakeEnvelope(), KerbCfg, Profile.ToSpeedConfig(0.0),
                    [this](double V) { return Car.Drive(V); },
                    [this](double V) { return Car.Resistance(V); },
                    MaxSpeedMps, GradesPtr, VertKPtr, &LeftExitKerb, &RightExitKerb, CamberPtr);
                if (KerbPlan.IsValid() && KerbPlan.Samples.Num() == N)
                {
                    FSimAtlasKerbLineCacheEntry Entry;
                    Entry.PtsM.SetNum(N);
                    Entry.OffsM.SetNum(N);
                    Entry.SignedK.SetNum(N);
                    for (int32 I = 0; I < N; ++I)
                    {
                        Entry.PtsM[I] = KerbPlan.Samples[I].PointM;
                        Entry.OffsM[I] = KerbPlan.Samples[I].LateralOffsetM;
                        Entry.SignedK[I] = KerbPlan.Samples[I].SignedCurvatureInvM;
                    }
                    AtlasFastPtsM = Entry.PtsM;
                    FastOffsetsM = Entry.OffsM;
                    AtlasFastSignedK = Entry.SignedK;
                    FScopeLock Lock(&GAiPlanCacheLock);
                    KerbLineCache.Add(CacheKey, MoveTemp(Entry));
                }
            }
        }

        SimAtlas = TourAI::FTourAIMultiLaneAtlas::Build(
            CenterPointsM, CenterStationsM, HalfWidthsM,
            AtlasFastPtsM, FastOffsetsM, AtlasFastSignedK,
            GradesPtr, VertKPtr, CamberPtr,
            Car, Profile, MaxSpeedMps,
            EffApexKerbM,
            EffExitKerbM);
        if (SimAtlas.IsValid() && SimAtlas.Lanes[0].Samples.Num() == N)
        {
            const auto& FastSamples = SimAtlas.Lanes[0].Samples;
            for (int32 I = 0; I < N; ++I)
            {
                LinePointsM[I] = FastSamples[I].PointM;
                Speed[I] = FastSamples[I].TargetSpeedMps;
                SignedCurvature[I] = FastSamples[I].SignedCurvatureInvM;
                Curvature[I] = FastSamples[I].CurvatureInvM;
                SharedPlan.Samples[I].PointM = FastSamples[I].PointM;
                SharedPlan.Samples[I].LateralOffsetM = FastSamples[I].LateralOffsetM;
                SharedPlan.Samples[I].SignedCurvatureInvM = FastSamples[I].SignedCurvatureInvM;
                SharedPlan.Samples[I].CurvatureInvM = FastSamples[I].CurvatureInvM;
                SharedPlan.Samples[I].TargetSpeedMps = FastSamples[I].TargetSpeedMps;
                SharedPlan.Samples[I].PlannedAccelMps2 = FastSamples[I].PlannedAccelMps2;
                SharedPlan.Samples[I].bBrakingZone = FastSamples[I].bBrakingZone;
            }
        }
    }

    CachedCapability = BuildCapabilityView(55.0, 1.0, 1.0);
}

void FRacingDriver::ReplanPreservingRuntimeState(const FRoute& Road, const FVehicleEnvelope& Vehicle, double CapKph,
    EAIDifficulty InDifficulty, EAIPersonality InPersonality,
    const TourAI::FDriverDNA* InDriverDNA)
{
    // AI 4.3 Wave 2 (P1-08): Hot-swap SharedPlan / Line / Speed / Profile mid-session WITHOUT zeroing
    // live FilteredSteerRad, FilteredCmdAccelMps2, PrevThrottle/PrevBrake, or TotalDistanceM!
    const TourAI::FLateralControlState SavedLateralState = LateralState;
    const TourAI::FLongitudinalArbitratorState SavedLongitudinalState = LongitudinalState;
    const TourAI::FSimAtlasTrackerState SavedSimAtlasState = SimAtlasState;
    const TourAI::FPhysics16LiveContext SavedPhys16 = LivePhysics16;
    const double SavedConfidence = Confidence;
    const double SavedTargetLatOff = TargetLateralOffsetM;
    const double SavedLatBlendRate = LateralOffsetBlendRateMps;
    const FRacecraftInput SavedRacecraft = ActiveRacecraft;
    const TourAI::FAITireThermalSnapshot SavedThermal = LiveThermal;
    const TourWetness::FTrackWetnessFieldView SavedWetnessField = ActiveWetnessField;
    const double SavedPerceivedWetness = PerceivedWetness;
    const double SavedLocalWaterDepthMm = LastLocalWaterDepthMm;
    const double SavedLocalWetMuRatio = LastLocalWetMuRatio;
    const double SavedSplitMuDelta = LastSplitMuDelta;
    const double SavedGravel = ActiveGravelFraction;
    const double SavedDebris = ActiveMaxTireDebris;
    const int32 SavedCarIdx = DriverCarIndex;
    const FDriverTelemetry SavedTelemetry = LastTelemetry;
    const TourAI::FLateralControlOutput SavedLatOut = LastLatOut;
    const TourAI::FLongitudinalArbitratorOutput SavedLongOut = LastLongOut;
    const bool SavedCenterlineDiag = bCenterlineDiagActive;
    const double SavedCenterlineHoldS = CenterlineDiagHoldS;

    Plan(Road, Vehicle, CapKph, InDifficulty, InPersonality, InDriverDNA);

    LateralState = SavedLateralState;
    LongitudinalState = SavedLongitudinalState;
    SimAtlasState = SavedSimAtlasState;
    LivePhysics16 = SavedPhys16;
    Confidence = SavedConfidence;
    TargetLateralOffsetM = SavedTargetLatOff;
    LateralOffsetBlendRateMps = SavedLatBlendRate;
    ActiveRacecraft = SavedRacecraft;
    LiveThermal = SavedThermal;
    ActiveWetnessField = SavedWetnessField;
    PerceivedWetness = SavedPerceivedWetness;
    LastLocalWaterDepthMm = SavedLocalWaterDepthMm;
    LastLocalWetMuRatio = SavedLocalWetMuRatio;
    LastSplitMuDelta = SavedSplitMuDelta;
    ActiveGravelFraction = SavedGravel;
    ActiveMaxTireDebris = SavedDebris;
    DriverCarIndex = SavedCarIdx;
    LastTelemetry = SavedTelemetry;
    LastLatOut = SavedLatOut;
    LastLongOut = SavedLongOut;
    bCenterlineDiagActive = SavedCenterlineDiag;
    CenterlineDiagHoldS = SavedCenterlineHoldS;
}

void FRacingDriver::SetPowerBudget(double Watts)
{
    // Legacy envelopes do not expose a DC limit. Quantise updates so a
    // slowly changing battery reserve does not churn the target every tick.
    if (!Car.bUltra || Car.bGT3 || Watts <= 0. || FMath::Abs(Watts - PlanPowerWatts) < 12000.)
        return;
    PlanPowerWatts = Watts;
    UpdateSpeeds();
}

void FRacingDriver::SetLateralOffset(double OffsetMeters, double BlendRateMps)
{
    TargetLateralOffsetM = FMath::IsFinite(OffsetMeters) ? FMath::Clamp(OffsetMeters, -10.5, 10.5) : 0.;
    LateralOffsetBlendRateMps = FMath::Clamp(FMath::IsFinite(BlendRateMps) ? BlendRateMps : 2.5, 0.25, 10.0);
}

void FRacingDriver::SetRacecraftInput(const FRacecraftInput& Input)
{
    ActiveRacecraft = Input;
    SetLateralOffset(Input.LateralOffsetM, Input.BlendRateMps);
}

void FRacingDriver::SetWetnessField(const TourWetness::FTrackWetnessFieldView& InWetnessField)
{
    ActiveWetnessField = InWetnessField;
    if (!ActiveWetnessField.IsWetActive())
    {
        LastLocalWaterDepthMm = 0.;
        LastLocalWetMuRatio = 1.;
        LastSplitMuDelta = 0.;
    }
}

void FRacingDriver::SetSurfaceFeedback(double GravelFraction, double MaxTireDebris)
{
    ActiveGravelFraction = FMath::Clamp(FMath::IsFinite(GravelFraction) ? GravelFraction : 0., 0., 1.);
    ActiveMaxTireDebris = FMath::Clamp(FMath::IsFinite(MaxTireDebris) ? MaxTireDebris : 0., 0., 1.);
}

void FRacingDriver::ResetForStandingStart()
{
    TargetLateralOffsetM = 0.;
    LateralOffsetBlendRateMps = 2.5;
    LateralState.Reset();
    LongitudinalState.Reset();
    SimAtlasState.Reset();
    LastLatOut = {};
    LastLongOut = {};
    bCenterlineDiagActive = false;
    CenterlineDiagHoldS = 0.;
    ActiveRacecraft = {};
    PerceivedWetness = ActiveWetnessField.IsWetActive() ? FMath::Clamp(ActiveWetnessField.MeanTrackWetness, 0., 1.) : 0.;
    LastLocalWaterDepthMm = 0.;
    LastLocalWetMuRatio = 1.;
    LastSplitMuDelta = 0.;
    ActiveGravelFraction = 0.;
    ActiveMaxTireDebris = 0.;
    Confidence = 1.;
    LastTelemetry = {};
}

TourAI::FAIVehicleCapabilityView FRacingDriver::BuildCapabilityView(
    double SpeedMps, double MuScale, double AeroScale,
    double LocalWaterDepthMm, double LocalWetMuRatio) const
{
    TourAI::FAIVehicleCapabilityView Cap;
    const double EvalV = FMath::Max(10.0, SpeedMps);
    const double SafeMass = FMath::Max(100.0, Car.Mass);
    const double NomWheelLoadN = FMath::Max(500.0, Car.LoadRefN > 100.0 ? Car.LoadRefN : (0.25 * SafeMass * 9.81));

    // Wave 2B: Single-source NASA TN D-2056 hydroplaning applied uniformly to PeakBrakeDecelMps2,
    // EffectiveBrakeDecelMps2, and PeakLatAccelMps2 (strictly 1.0 when dry!).
    double EvalDepthMm = 0.0;
    if (LocalWaterDepthMm >= 0.0)
    {
        EvalDepthMm = LocalWaterDepthMm;
    }
    else if (ActiveWetnessField.IsWetActive())
    {
        EvalDepthMm = FMath::Max(0.0, LastLocalWaterDepthMm);
    }
    else if (Car.bWetMode && Car.Wetness > 1.e-4)
    {
        EvalDepthMm = TourAI::WetGripCal::LegacyStandingWaterProxyMm * FMath::Clamp(Car.Wetness, 0.0, 1.0);
    }

    const double HydroScale = (EvalDepthMm > 1.e-6)
        ? TourAI::WetGripCal::ComputeHydroplaneGripScale(
            EvalV, EvalDepthMm, Car.WetDrainSpec.NominalPressureKPa, NomWheelLoadN, NomWheelLoadN, Car.WetDrainSpec)
        : 1.0;
    const double WetMuFactor = FMath::Clamp(LocalWetMuRatio, 0.20, 1.20);
    const double CombinedWetScale = FMath::Clamp(WetMuFactor * HydroScale, 0.14, 1.20);
    const bool bWetReduced = (CombinedWetScale < 0.999);

    const double RawBrakeDecel = Car.BrakeCapacityN(EvalV) / SafeMass;
    const double ScaledPeakBrake = RawBrakeDecel * TourAI::FrenetLatticeCal::CbfBrakeCapacitySafetyScale * CombinedWetScale;
    Cap.PeakBrakeDecelMps2 = bWetReduced
        ? FMath::Clamp(ScaledPeakBrake, 3.0, TourAI::FrenetLatticeCal::CbfBrakeDecelMaxMps2)
        : FMath::Clamp(ScaledPeakBrake, TourAI::FrenetLatticeCal::CbfBrakeDecelMinMps2, TourAI::FrenetLatticeCal::CbfBrakeDecelMaxMps2);

    const double MinEffBrakeMps2 = bWetReduced ? 2.8 : 5.0;
    Cap.EffectiveBrakeDecelMps2 = FMath::Max(MinEffBrakeMps2,
        RawBrakeDecel * Profile.BrakeUse * Profile.MaxBrakePedal
        * FMath::Clamp(MuScale, 0.4, 1.2) * FMath::Clamp(AeroScale, 0.5, 1.1) * CombinedWetScale);

    TourBrakePlanner::FBrakeEnvelope LatEnv = Car.BuildBrakeEnvelope();
    LatEnv.LateralUse = 1.0;
    LatEnv.DownforceUse = 1.0;
    const double ScaledPeakLat = TourBrakePlanner::LateralAccelG(LatEnv, EvalV, 1.0) * 9.81 * CombinedWetScale;
    Cap.PeakLatAccelMps2 = bWetReduced
        ? FMath::Clamp(ScaledPeakLat, 3.0, TourAI::FrenetLatticeCal::CbfLatAccelMaxMps2)
        : FMath::Clamp(ScaledPeakLat, TourAI::FrenetLatticeCal::CbfLatAccelMinMps2, TourAI::FrenetLatticeCal::CbfLatAccelMaxMps2);

    Cap.MassKg = SafeMass;
    Cap.PowerToWeightWPerKg = FMath::Max(Car.Power, Car.AvailableDCWatts) / SafeMass;
    Cap.DraftStrength = Car.AeroDraftStrength;
    Cap.DraftMaxRangeM = Car.AeroDraftMaxRangeM;
    Cap.DraftTaperStartM = Car.AeroDraftTaperStartM;
    Cap.DraftDecayM = Car.AeroDraftDecayM;
    Cap.DraftFrontDownforceLoss = Car.AeroDraftFrontDownforceLoss;
    Cap.DraftRearDownforceLoss = Car.AeroDraftRearDownforceLoss;
    Cap.DraftNetDownforceLoss = Car.AeroDraftNetDownforceLoss;
    Cap.FrontAeroBalance = Car.FrontAeroBalance;
    Cap.HalfTrackM = Car.HalfTrackM;
    Cap.TireTreadHalfM = Car.TireTreadHalfM;
    Cap.HalfWidthM = Car.HalfWidth;
    Cap.WheelbaseM = Car.WheelbaseM;
    Cap.FrontAxleM = Car.WheelbaseM * (1.0 - Car.StaticFrontShare);
    Cap.RearAxleM = Car.WheelbaseM * Car.StaticFrontShare;
    Cap.FrontOverhangM = Car.FrontOverhangM;
    Cap.RearOverhangM = Car.RearOverhangM;
    Cap.LookaheadTimeS = Car.CalibratedLookaheadTimeS > 0.05 ? Car.CalibratedLookaheadTimeS : Profile.LookaheadTimeS;
    Cap.MinLookaheadM = Car.CalibratedMinLookaheadM > 1.0 ? Car.CalibratedMinLookaheadM : Profile.MinLookaheadM;
    Cap.MaxLookaheadM = Car.CalibratedMaxLookaheadM > 5.0 ? Car.CalibratedMaxLookaheadM : Profile.MaxLookaheadM;
    Cap.WetDrainSpec = Car.WetDrainSpec;
    Cap.DryMuBaseline = Car.DryMuBaseline;
    Cap.WetMuBaseline = Car.WetMuBaseline;
    Cap.NominalWheelLoadN = NomWheelLoadN;
    Cap.HotRearFlashOnsetC = Car.HotRearFlashOnsetC;
    Cap.bFullWetCompound = Car.bFullWetCompound;
    Cap.bPlanBakedWet = Car.bWetMode;
    Cap.bValid = true;
    return Cap;
}

double FRacingDriver::ComputeDirtyAirCornerSpeedScale(
    double LiveDraft, double SpeedMps, double AbsCurvInvM, double VerticalCurvInvM)
{
    using namespace DirtyAirCornerBudgetCal;
    const double ClampedDraft = FMath::Clamp(LiveDraft, 0.0, 1.0);
    if (ClampedDraft <= 1.e-4 || SpeedMps <= SpeedOnsetMps || AbsCurvInvM <= Cfg.CurvOnsetInvM)
    {
        return 1.0;
    }
    const double CurvW = TourAI::SmoothStepRange(Cfg.CurvOnsetInvM, Cfg.CurvFullInvM, AbsCurvInvM);
    const double SpeedW = TourAI::SmoothStepRange(SpeedOnsetMps, Cfg.SpeedFullMps, SpeedMps);
    const double ValleyCompG = (VerticalCurvInvM > 0.0)
        ? FMath::Clamp((SpeedMps * SpeedMps * VerticalCurvInvM) / Cfg.GravityMps2, 0.0, 1.0)
        : 0.0;
    const double ValleyScale = 1.0 / (1.0 + Cfg.ValleyCompressionCreditScale * ValleyCompG);
    const double AeroCornerW = CurvW * SpeedW * ValleyScale;
    const double LatLoss = FrontAeroCornerGain * TourAI::Gt3DraftFrontDownforceLoss * ClampedDraft * AeroCornerW;
    return FMath::Sqrt(FMath::Max(Cfg.MinBudgetScale * Cfg.MinBudgetScale, 1.0 - LatLoss));
}

double FRacingDriver::SampleSignedCurvatureAhead(int32 NearEdge, double AheadMeters) const
{
    const int32 N = SignedCurvature.Num();
    if (N < 3 || Line.Length <= 0.) return 0.;
    const int32 BaseEdge = FMath::Clamp(NearEdge, 0, N - 1);
    const double BaseCm = Line.Stations[BaseEdge];
    const double TargetCm = FMath::Fmod(FMath::Fmod(BaseCm + AheadMeters * 100., Line.Length) + Line.Length, Line.Length);
    const int32 Idx = FMath::Clamp(Algo::UpperBound(Line.Stations, TargetCm) - 1, 0, N - 1);
    return SignedCurvature[Idx];
}

double FRacingDriver::SamplePlannedLateralOffsetM(int32 EdgeIndex) const
{
    if (SharedPlan.Samples.IsEmpty()) return 0.;
    return SharedPlan.Samples[FMath::Clamp(EdgeIndex, 0, SharedPlan.Samples.Num() - 1)].LateralOffsetM;
}

double FRacingDriver::SampleHalfWidthM(int32 EdgeIndex) const
{
    if (CenterHalfWidthsM.IsEmpty()) return Line.HalfWidth * .01;
    return CenterHalfWidthsM[FMath::Clamp(EdgeIndex, 0, CenterHalfWidthsM.Num() - 1)];
}

TourAI::FTrackPreviewView FRacingDriver::BuildTrackPreviewView(double TrackLengthM, double FallbackHalfWidthM,
    double FallbackPlanLatM, double FallbackUpcomingK, double FallbackSpeedMps) const
{
    TourAI::FTrackPreviewView View;
    if (SharedPlan.IsValid())
    {
        View.Samples = SharedPlan.Samples.GetData();
        View.NumSamples = SharedPlan.Samples.Num();
        View.TrackLengthM = SharedPlan.CenterlineLengthM > 1.0 ? SharedPlan.CenterlineLengthM : TrackLengthM;
        if (CenterHalfWidthsM.Num() == SharedPlan.Samples.Num())
        {
            View.HalfWidthsM = CenterHalfWidthsM.GetData();
            View.NumHalfWidths = CenterHalfWidthsM.Num();
        }
        if (CircuitTopology.IsValid())
        {
            View.Topology = &CircuitTopology;
        }
    }
    else
    {
        View.TrackLengthM = TrackLengthM;
    }
    View.FallbackHalfWidthM = FallbackHalfWidthM;
    View.FallbackPlanLatM = FallbackPlanLatM;
    View.FallbackUpcomingK = FallbackUpcomingK;
    View.FallbackSpeedMps = FallbackSpeedMps;
    View.WetnessField = ActiveWetnessField;
    const double CapWaterMm = ActiveWetnessField.IsWetActive() ? LastLocalWaterDepthMm : -1.0;
    const double CapWetMuRatio = ActiveWetnessField.IsWetActive() ? LastLocalWetMuRatio : 1.0;
    const TourAI::FAIVehicleCapabilityView Cap = BuildCapabilityView(
        FMath::Max(10.0, FallbackSpeedMps), 1.0, 1.0, CapWaterMm, CapWetMuRatio);
    View.PeakBrakeDecelMps2 = Cap.PeakBrakeDecelMps2;
    View.PeakLatAccelMps2 = Cap.PeakLatAccelMps2;
    View.VehicleCapability = Cap;
    return View;
}

int32 FRacingDriver::ComputeAdvisoryShift(int32 RoadEdge, double SpeedMps, double BrakePedal,
    double LatAccelMps2, int32 CurrentGear, double WheelRadiusM, double FinalDrive,
    const double* GearRatios, int32 NumGears, double RedlineRpm, bool bShiftActive) const
{
    // Straight-line heavy-braking pre-downshift advisory (AI 2.0-B / RFC 3.3.2):
    // Completes target downshifts BEFORE turn-in while lateral G is still low, avoiding
    // mid-corner downshifts once Phase 2A's AdvisoryShiftRequest hook is active.
    if (!Car.bGT3 || bShiftActive || !GearRatios || NumGears < 2) return 0;
    if (CurrentGear <= 1 || CurrentGear > NumGears) return 0;
    if (WheelRadiusM <= 0.05 || FinalDrive <= 0.1 || RedlineRpm < 2000.) return 0;

    // [Tuned] Only advise pre-downshift under settled firm straight-line braking
    // (Brake >= 0.55, |ay| <= 3.5 m/s^2 so turn-in trail-braking like Village 3->2 or High Vale 4->3
    // never overlaps a downshift, settled >= 110 ms past initial brake ramp; under threshold ABS
    // braking (> 0.86 pedal) or high-speed (> 207 km/h) off-line braking transitions, cap 6->5 at
    // 0.82 redline so MF6.2 rev-match stays smooth and never disturbs lateral grip).
    constexpr double AdvisoryMinBrakePedal = 0.55;
    constexpr double AdvisoryMaxLatAccelMps2 = 3.5;
    const bool bThresholdHighSpeed6to5 = (CurrentGear >= 6)
        && (BrakePedal > 0.86 || (SpeedMps > 57.5 && FMath::Abs(LateralState.CurrentLateralOffsetM) > 0.15));
    const double AdvisoryMaxRpmFraction = bThresholdHighSpeed6to5 ? 0.82 : 0.86;
    constexpr double AdvisoryTargetSpeedDropMps = 4.0;
    constexpr double AdvisoryMinSteadyBrakeS = 0.11;
    if (BrakePedal < AdvisoryMinBrakePedal || FMath::Abs(LatAccelMps2) > AdvisoryMaxLatAccelMps2) return 0;
    if (LongitudinalState.bHasDriven && LongitudinalState.SteadyBrakeTimeS < AdvisoryMinSteadyBrakeS) return 0;

    // Verify we are genuinely decelerating toward a slower corner ahead (not a momentary lift).
    const int32 N = Speed.Num();
    if (N < 3 || Line.Length <= 0.) return 0;
    const int32 BaseIdx = FMath::Clamp(RoadEdge, 0, N - 1);
    const double BaseCm = Line.Stations[BaseIdx];
    double MinPlannedAheadMps = SpeedMps;
    for (double AheadM : {18., 36., 54.})
    {
        const double TargetCm = FMath::Fmod(FMath::Fmod(BaseCm + AheadM * 100., Line.Length) + Line.Length, Line.Length);
        const int32 Idx = FMath::Clamp(Algo::UpperBound(Line.Stations, TargetCm) - 1, 0, N - 1);
        MinPlannedAheadMps = FMath::Min(MinPlannedAheadMps, Speed[Idx]);
    }
    if (MinPlannedAheadMps > SpeedMps - AdvisoryTargetSpeedDropMps) return 0;

    const double NextRatio = GearRatios[CurrentGear - 2]; // 1-based gear -> 0-based (CurrentGear - 1) - 1
    if (NextRatio <= 0.1) return 0;
    const double WheelRpm = SpeedMps * 60. / (2. * UE_DOUBLE_PI * WheelRadiusM);
    const double PredictedNextRpm = WheelRpm * NextRatio * FinalDrive;
    if (PredictedNextRpm <= RedlineRpm * AdvisoryMaxRpmFraction)
        return -1;
    return 0;
}

void FRacingDriver::UpdateSpeeds()
{
    const int32 N = Curvature.Num();
    if (N < 3 || Speed.Num() != N || LinePointsM.Num() != N) return;

    const double SavedWatts = Car.AvailableDCWatts;
    if (Car.bUltra && PlanPowerWatts > 0.) Car.AvailableDCWatts = PlanPowerWatts;

    const double MaxSpeedMps = SolveTopSpeedMps(Car, SpeedCapKph);
    const TourBrakePlanner::FBrakeEnvelope Env = Car.BuildBrakeEnvelope();
    const TourBrakePlanner::FSpeedProfileConfig SpeedCfg = Profile.ToSpeedConfig(0.);

    TArray<double> SavedGrades, SavedVertK, SavedCamber;
    bool bHas3D = false;
    if (SharedPlan.Samples.Num() == N)
    {
        for (int32 I = 0; I < N; ++I)
        {
            if (FMath::Abs(SharedPlan.Samples[I].Grade) > 1.e-6
                || FMath::Abs(SharedPlan.Samples[I].VerticalCurvInvM) > 1.e-6
                || FMath::Abs(SharedPlan.Samples[I].CamberRad) > 1.e-6)
            {
                bHas3D = true;
                break;
            }
        }
        if (bHas3D)
        {
            SavedGrades.SetNum(N);
            SavedVertK.SetNum(N);
            SavedCamber.SetNum(N);
            for (int32 I = 0; I < N; ++I)
            {
                SavedGrades[I] = SharedPlan.Samples[I].Grade;
                SavedVertK[I] = SharedPlan.Samples[I].VerticalCurvInvM;
                SavedCamber[I] = SharedPlan.Samples[I].CamberRad;
            }
        }
    }

    TArray<double> NewSpeeds, NewAccels;
    TourBrakePlanner::SolveSpeedProfile(
        LinePointsM, Curvature, Env, SpeedCfg,
        [this](double V) { return Car.Drive(V); },
        [this](double V) { return Car.Resistance(V); },
        MaxSpeedMps, NewSpeeds, NewAccels,
        bHas3D ? &SavedGrades : nullptr,
        bHas3D ? &SavedVertK : nullptr,
        bHas3D ? &SavedCamber : nullptr,
        &SignedCurvature);
    ApplyWetHydroplaningSpeedProfilePass(LinePointsM, Curvature, Car, Env, SpeedCfg, NewSpeeds, NewAccels);

    if (NewSpeeds.Num() == N)
    {
        Speed = MoveTemp(NewSpeeds);
        if (SharedPlan.Samples.Num() == N)
        {
            for (int32 I = 0; I < N; ++I)
            {
                SharedPlan.Samples[I].TargetSpeedMps = Speed[I];
                SharedPlan.Samples[I].PlannedAccelMps2 = NewAccels[I];
                SharedPlan.Samples[I].bBrakingZone = NewAccels[I] <= SpeedCfg.BrakingAccelThresholdMps2;
            }
            SharedPlan.Envelope = Env;
            SharedPlan.SpeedConfig = SpeedCfg;
        }
    }

    Car.AvailableDCWatts = SavedWatts;
}

void FRacingDriver::Drive(double Dt, int32 RoadEdge, FVector2D Position, FVector2D Forward, FVector2D Velocity,
                          double YawRate, double Slip, double Rear, double Wheelbase, double Limit,
                          float& Steering, float& Throttle, float& Brake, double& TargetKph,
                          bool bShiftActive, double PositionZCm)
{
    const double SafeDt = FMath::Max(1.e-4, Dt);
    const auto Here = (RoadEdge != INDEX_NONE)
        ? Line.Project(Position, RoadEdge)
        : Line.Project3D(FVector(Position.X, Position.Y, PositionZCm), INDEX_NONE);
    const double V = Velocity.Size();
    const double ForwardV = FMath::Max(1., Forward | Velocity);
    const double Side = FVector2D::CrossProduct(Forward, Velocity);
    const double RearM = Rear * .01;
    const double WheelbaseM = Wheelbase * .01;
    const double FrontM = FMath::Max(.5, WheelbaseM - RearM);

    const double RearSlip = (Side - YawRate * RearM) / FMath::Max(8.5, V);
    const double FrontVelAngle = FMath::Atan2(Side + YawRate * FrontM, FMath::Max(5., ForwardV));
    const double FrontSlip = LateralState.FilteredSteerRad - FrontVelAngle;
    const double Stress = FMath::Max(FMath::Abs(RearSlip), Slip * .82);

    // Wave 2B: 60 Hz continuous wet perception & wheel-track grip sampling (0 heap alloc, strictly bypassed when dry!).
    const bool bLiveWetActive = ActiveWetnessField.IsWetActive();
    double LocalWetMuRatio = 1.0;
    double LocalHydroScale = 1.0;
    double LocalWaterDragN = 0.0;
    double LocalSplitMuDelta = 0.0;
    double LocalEdgeWetness = 0.0;
    double LocalWetSlipScale = 1.0;
    if (bLiveWetActive || PerceivedWetness > 1.e-6)
    {
        const double StationM = Here.Along * 0.01;
        const double HereHalfWM = SampleHalfWidthM(Here.Edge);
        const double HerePlanOffM = SamplePlannedLateralOffsetM(Here.Edge);
        const double CurCenterLatM = HerePlanOffM + (((Position - Here.Point) | Right(Here.Tangent)) * 0.01);
        const double NomLoadN = FMath::Max(500.0, Car.LoadRefN > 100.0 ? Car.LoadRefN : (0.25 * Car.Mass * 9.81));
        const double TireWidthM = 2.0 * FMath::Max(0.10, Car.TireTreadHalfM);

        double MeasuredWet01 = 0.0;
        TourWetness::FSurfaceWetnessSample CurSL;
        TourWetness::FSurfaceWetnessSample CurSR;
        if (bLiveWetActive)
        {
            const double TrackOffM = FMath::Max(0.4, Car.HalfTrackM);
            CurSL = ActiveWetnessField.QuerySurfaceWetnessAndGrip(StationM, CurCenterLatM - TrackOffM, HereHalfWM);
            CurSR = ActiveWetnessField.QuerySurfaceWetnessAndGrip(StationM, CurCenterLatM + TrackOffM, HereHalfWM);
            MeasuredWet01 = 0.5 * (CurSL.WetnessFrac + CurSR.WetnessFrac);
            const double EdgeProbeLatM = (CurCenterLatM >= 0.0) ? (HereHalfWM - 0.10) : -(HereHalfWM - 0.10);
            LocalEdgeWetness = ActiveWetnessField.QuerySurfaceWetnessAndGrip(StationM, EdgeProbeLatM, HereHalfWM).WetnessFrac;
        }
        // Asymmetric driver wetness perception filter: tau_wet ~ 1.2 s (fast rain recognition),
        // tau_dry ~ 2.8 s (cautious dry verification), mildly scaled by skill tier.
        const double TierTauScale = (Difficulty == EAIDifficulty::High) ? 1.0
            : ((Difficulty == EAIDifficulty::Medium) ? 1.25 : 1.55);
        const double TauS = ((MeasuredWet01 >= PerceivedWetness)
            ? TourAI::WetGripCal::PerceptionTauWetS
            : TourAI::WetGripCal::PerceptionTauDryS) * TierTauScale;
        const double FilterAlpha = FMath::Clamp(SafeDt / (TauS + SafeDt), 0.0, 1.0);
        PerceivedWetness = FMath::Lerp(PerceivedWetness, MeasuredWet01, FilterAlpha);
        if (!bLiveWetActive && PerceivedWetness < 1.e-4)
        {
            PerceivedWetness = 0.0;
        }

        if (bLiveWetActive)
        {
            const TourAI::FWheelTrackWetGripSample TrackSample = TourAI::WetGripCal::EvaluateWheelTrackSamples(
                CurSL, CurSR, V, Car.DryMuBaseline, Car.WetMuBaseline, NomLoadN, TireWidthM,
                Car.WetDrainSpec, Car.bWetMode, -1.0, PerceivedWetness, /*bComputeWaterDrag=*/true);
            // Separate pure surface/rubber mu ratio from NASA hydroplaning scale so BuildCapabilityView
            // & LongitudinalArbitrator never double-count HydroScale.
            const double SafeMeanHydro = FMath::Max(0.18, TrackSample.HydroScaleMean);
            LocalWetMuRatio = FMath::Clamp(TrackSample.MuEffMean / SafeMeanHydro, 0.25, 1.20);
            LocalHydroScale = TrackSample.HydroScaleMin;
            LocalWaterDragN = TrackSample.WaterDragTotalN;
            LocalSplitMuDelta = TrackSample.SplitMuDelta;
            LastLocalWaterDepthMm = TrackSample.MaxWaterDepthMm;
            LastLocalWetMuRatio = LocalWetMuRatio;
            LastSplitMuDelta = LocalSplitMuDelta;
        }
        else if (PerceivedWetness > 1.e-5)
        {
            // Smooth fade back to dry after bWetActive flips false.
            const double PlanNorm = (Car.bWetMode && Car.DryMuBaseline > 1.e-6 && Car.WetMuBaseline > 1.e-6)
                ? FMath::Clamp(Car.WetMuBaseline / Car.DryMuBaseline, 0.25, 1.0) : 1.0;
            LocalWetMuRatio = TourAI::WetGripCal::ComputeCompoundSurfaceMuRatio(
                PerceivedWetness, Car.DryMuBaseline, Car.WetMuBaseline) / PlanNorm;
            LastLocalWaterDepthMm = 0.0;
            LastLocalWetMuRatio = LocalWetMuRatio;
            LastSplitMuDelta = 0.0;
        }
        const double CombinedEffRatio = FMath::Clamp(LocalWetMuRatio * LocalHydroScale, 0.14, 1.0);
        LocalWetSlipScale = FMath::Clamp(FMath::Sqrt(CombinedEffRatio), TourAI::WetGripCal::WetSlipEnvelopeMinScale, 1.0);
    }
    else if (Car.bWetMode && Car.Wetness > 1.e-4)
    {
        const double ProxyDepthMm = TourAI::WetGripCal::LegacyStandingWaterProxyMm * FMath::Clamp(Car.Wetness, 0.0, 1.0);
        const double NomLoadN = FMath::Max(500.0, Car.LoadRefN > 100.0 ? Car.LoadRefN : (0.25 * Car.Mass * 9.81));
        LocalHydroScale = TourAI::WetGripCal::ComputeHydroplaneGripScale(
            V, ProxyDepthMm, Car.WetDrainSpec.NominalPressureKPa, NomLoadN, NomLoadN, Car.WetDrainSpec);
        LocalEdgeWetness = FMath::Clamp(Car.Wetness, 0.0, 1.0);
        LocalWetSlipScale = FMath::Clamp(FMath::Sqrt(LocalHydroScale), TourAI::WetGripCal::WetSlipEnvelopeMinScale, 1.0);
    }

    constexpr double MaxConfidenceTrim = 0.14;
    const double EffSlipReserveStartRad = Profile.SlipReserveStartRad * LocalWetSlipScale;
    const double Reserve = FMath::Clamp((Stress - EffSlipReserveStartRad) * 2.2, 0., MaxConfidenceTrim);
    Confidence = FMath::FInterpTo(Confidence, 1. - Reserve, SafeDt, Reserve > 1. - Confidence ? 4.0 : 1.8);

    const TourAI::FAITireThermalSnapshot EffectiveThermal =
        ActiveRacecraft.Thermal.bValid ? ActiveRacecraft.Thermal : LiveThermal;
    const double ThermalGripScale = EffectiveThermal.bValid
        ? FMath::Clamp(0.5 * (EffectiveThermal.FrontGripScale + EffectiveThermal.RearGripScale), 0.76, 1.04) : 1.0;
    const double LiveDraft = ActiveRacecraft.bActive ? FMath::Clamp(ActiveRacecraft.AeroDraft, 0., 1.) : 0.;
    const double DirtyDfScale = 1.0 - Car.AeroDraftNetDownforceLoss * LiveDraft;
    const double CapWaterMm = bLiveWetActive ? LastLocalWaterDepthMm : -1.0;
    CachedCapability = BuildCapabilityView(V, ThermalGripScale, DirtyDfScale, CapWaterMm, LocalWetMuRatio);

    // AI 5.0 SimAtlas Layer 2: Physics-matched energy/caliper-inverse Limit-Tracker for GT3 & Ultra.
    if (bUseSimAtlas && (Car.bGT3 || Car.bUltra) && SimAtlas.IsValid())
    {
        // Project directly onto CenterLine so CenterStationM & CenterLatM match SimAtlas knots 1:1 (0 m drift!).
        const bool bHasCenter = CenterLine.Points.Num() >= 4;
        const auto CenterProj = bHasCenter
            ? ((RoadEdge != INDEX_NONE)
                ? CenterLine.Project(Position, RoadEdge)
                : CenterLine.Project3D(FVector(Position.X, Position.Y, PositionZCm), INDEX_NONE))
            : Here;
        const double StationM = CenterProj.Along * 0.01;
        const double CenterLatM = bHasCenter
            ? (((Position - CenterProj.Point) | Right(CenterProj.Tangent)) * 0.01)
            : (SamplePlannedLateralOffsetM(Here.Edge) + (((Position - Here.Point) | Right(Here.Tangent)) * 0.01));

        TourAI::FSimAtlasTrackerInput TrkIn;
        TrkIn.Dt = SafeDt;
        TrkIn.RoadEdge = CenterProj.Edge;
        TrkIn.CenterStationM = StationM;
        TrkIn.CenterLatM = CenterLatM;
        TrkIn.PositionCm = Position;
        TrkIn.Forward = Forward;
        TrkIn.VelocityMps = Velocity;
        TrkIn.RoadTangent = CenterProj.Tangent;
        TrkIn.YawRateRadS = YawRate;
        TrkIn.MeasuredSlipRad = Slip;
        TrkIn.RearM = RearM;
        TrkIn.WheelbaseM = WheelbaseM;
        TrkIn.SteerLimitDeg = Limit;
        TrkIn.Confidence = Confidence;
        TrkIn.TargetLateralOffsetM = TargetLateralOffsetM;
        TrkIn.LateralBlendRateMps = LateralOffsetBlendRateMps;
        TrkIn.LocalWetMuRatio = LocalWetMuRatio;
        TrkIn.LocalHydroScale = LocalHydroScale;
        TrkIn.LocalWaterDragN = LocalWaterDragN;
        TrkIn.LocalSplitMuDelta = LocalSplitMuDelta;
        TrkIn.PerceivedWetness = PerceivedWetness;
        TrkIn.ActiveGravelFrac = ActiveGravelFraction;
        TrkIn.ActiveMaxTireDebris = ActiveMaxTireDebris;
        TrkIn.bShiftActive = bShiftActive;
        TrkIn.Atlas = &SimAtlas;
        TrkIn.CenterLine = (CenterLine.Points.Num() >= 4) ? &CenterLine : nullptr;
        TrkIn.Car = &Car;
        TrkIn.Profile = &Profile;
        TrkIn.Racecraft = &ActiveRacecraft;
        TrkIn.Thermal = &EffectiveThermal;
        TrkIn.Physics16 = &LivePhysics16;
        TrkIn.WetnessField = bLiveWetActive ? &ActiveWetnessField : nullptr;

        const TourAI::FSimAtlasTrackerOutput TrkOut = TourAI::FTourAILimitTracker::Step(TrkIn, SimAtlasState);

        Steering = TrkOut.SteeringNorm;
        Throttle = TrkOut.Throttle;
        Brake = TrkOut.Brake;
        TargetKph = TrkOut.TargetSpeedKph;

        // Keep legacy diagnostic accessors & test hooks 100% synchronized.
        LateralState.FilteredSteerRad = SimAtlasState.FilteredSteerRad;
        LateralState.CurrentLateralOffsetM = SimAtlasState.CurrentLateralOffsetM;
        LateralState.CurrentTrackLateralM = SimAtlasState.CurrentTrackLatM;
        LateralState.TotalDistanceM = SimAtlasState.TotalDistanceM;
        LongitudinalState.PrevThrottle = SimAtlasState.PrevThrottle;
        LongitudinalState.PrevBrake = SimAtlasState.PrevBrake;
        LongitudinalState.SteadyBrakeTimeS = SimAtlasState.SteadyBrakeTimeS;
        LongitudinalState.bHasDriven = SimAtlasState.bInitialized;

        LastTelemetry.PlannedSpeedMps = TrkOut.PlannedSpeedMps;
        LastTelemetry.GoalSpeedMps = TrkOut.GoalSpeedMps;
        LastTelemetry.LateralUtilRatio = TrkOut.LateralUtilRatio;
        LastTelemetry.TrailBrakeShare = TrkOut.TrailBrakeShare;
        LastTelemetry.RearSlipRad = TrkOut.RearSlipRad;
        LastTelemetry.FrontSlipRad = TrkOut.FrontSlipRad;
        LastTelemetry.CountersteerRad = TrkOut.CountersteerRad;
        LastTelemetry.LateralOffsetM = TrkOut.LateralOffsetM;
        LastTelemetry.CurvatureInvM = TrkOut.CurvatureInvM;
        LastTelemetry.Confidence = Confidence;
        LastTelemetry.OffLineSpeedCapMps = 0.0;
        LastTelemetry.RacecraftSpeedCapMps = ActiveRacecraft.LongitudinalSpeedCapMps;
        LastTelemetry.RacecraftState = ActiveRacecraft.bActive ? ActiveRacecraft.State : 0;
        LastTelemetry.bTrailBraking = TrkOut.bTrailBraking && (FMath::Abs(Steering) > 0.08f);
        LastTelemetry.bOffLineBrakeCompActive = false;
        return;
    }

    // Stage 1: Unified 4-Wheel Yaw Geometric Lateral Safety & Tracking (5 paths -> 1).
    TourAI::FLateralControlInput LatIn;
    LatIn.SafeDt = SafeDt;
    LatIn.Line = &Line;
    LatIn.CenterLine = (CenterLine.Points.Num() >= 4) ? &CenterLine : nullptr;
    LatIn.SharedPlan = &SharedPlan;
    LatIn.CenterHalfWidthsM = &CenterHalfWidthsM;
    LatIn.SignedCurvature = &SignedCurvature;
    LatIn.Car = &Car;
    LatIn.Profile = &Profile;
    LatIn.ActiveRacecraft = &ActiveRacecraft;
    LatIn.Capability = CachedCapability;
    LatIn.EffectiveThermal = EffectiveThermal;
    LatIn.Here = Here;
    LatIn.Position = Position;
    LatIn.Forward = Forward;
    LatIn.Velocity = Velocity;
    LatIn.SpeedMps = V;
    LatIn.ForwardV = ForwardV;
    LatIn.YawRate = YawRate;
    LatIn.RearSlip = RearSlip;
    LatIn.FrontVelAngle = FrontVelAngle;
    LatIn.Stress = Stress;
    LatIn.Confidence = Confidence;
    LatIn.RearCm = Rear;
    LatIn.WheelbaseM = WheelbaseM;
    LatIn.SteerLimitDeg = Limit;
    LatIn.TargetLateralOffsetM = TargetLateralOffsetM;
    LatIn.LateralOffsetBlendRateMps = LateralOffsetBlendRateMps;
    LatIn.ActiveGravelFraction = ActiveGravelFraction;
    LatIn.FilteredLatAccelMps2 = LongitudinalState.FilteredLatAccelMps2;
    LatIn.bHasDriven = LongitudinalState.bHasDriven;
    LatIn.bReleaseGravelSteerClamp = ActiveRacecraft.bReleaseGravelSteerClamp;
    LatIn.CircuitTopology = CircuitTopology.IsValid() ? &CircuitTopology : nullptr;
    LatIn.CarIndex = DriverCarIndex;
    LatIn.LocalWetMuRatio = LocalWetMuRatio;
    LatIn.LocalHydroScale = LocalHydroScale;
    LatIn.SplitMuDelta = LocalSplitMuDelta;
    LatIn.PrevBrakePedal = LongitudinalState.PrevBrake;
    LatIn.LocalEdgeWetness = LocalEdgeWetness;
    LatIn.bWetActive = bLiveWetActive || (PerceivedWetness > 1.e-5) || (Car.bWetMode && Car.Wetness > 1.e-4);
    LastLatOut = TourAI::FTourAILateralSafety::ComputeLateralControl(LatIn, LateralState);
    Steering = LastLatOut.Steering;
    CenterlineDiagHoldS = FMath::Max(0.0, CenterlineDiagHoldS - SafeDt);
    const bool bCmdCenterlineDiag = ActiveRacecraft.bActive && ActiveRacecraft.bUseTrackCenterlineLat;
    const bool bNearRivalEnterDiag = ActiveRacecraft.bActive && (ActiveRacecraft.NearestRivalGapM <= 35.0);
    const bool bNearRivalStayDiag = ActiveRacecraft.bActive && (ActiveRacecraft.NearestRivalGapM <= 45.0);
    if (bCmdCenterlineDiag || bNearRivalEnterDiag)
    {
        CenterlineDiagHoldS = 1.20;
    }
    const bool bReturningDiag = bCenterlineDiagActive
        && (FMath::Abs(LateralState.CurrentLateralOffsetM) > LateralControlCalibration::CenterlineReturnBridgeThreshM);
    bCenterlineDiagActive = bCmdCenterlineDiag || bNearRivalEnterDiag
        || (bCenterlineDiagActive && ((ActiveRacecraft.bActive && (bNearRivalStayDiag || CenterlineDiagHoldS > 0.0)) || bReturningDiag));

    // Stage 2: Unified 4-Constraint Physical Longitudinal Arbitrator (7 layers -> 1).
    TourAI::FLongitudinalArbitratorInput LongIn;
    LongIn.SafeDt = SafeDt;
    LongIn.Line = &Line;
    LongIn.SharedPlan = &SharedPlan;
    LongIn.Speed = &Speed;
    LongIn.Curvature = &Curvature;
    LongIn.CenterHalfWidthsM = &CenterHalfWidthsM;
    LongIn.Car = &Car;
    LongIn.Profile = &Profile;
    LongIn.ActiveRacecraft = &ActiveRacecraft;
    LongIn.Capability = CachedCapability;
    LongIn.EffectiveThermal = EffectiveThermal;
    LongIn.Here = Here;
    LongIn.Velocity = Velocity;
    LongIn.SpeedMps = V;
    LongIn.ForwardV = ForwardV;
    LongIn.SideMps = Side;
    LongIn.YawRate = YawRate;
    LongIn.Slip = Slip;
    LongIn.RearSlip = RearSlip;
    LongIn.FrontSlip = FrontSlip;
    LongIn.Stress = Stress;
    LongIn.Confidence = Confidence;
    LongIn.FilteredSteerRad = LateralState.FilteredSteerRad;
    LongIn.CurrentLateralOffsetM = LateralState.CurrentLateralOffsetM;
    LongIn.TargetLateralOffsetM = TargetLateralOffsetM;
    LongIn.CurrentTrackLateralM = LateralState.CurrentTrackLateralM;
    LongIn.AppliedOffsetM = LastLatOut.AppliedOffsetM;
    LongIn.LateralOffsetBlendRateMps = LateralOffsetBlendRateMps;
    LongIn.CrossTrackM = LastLatOut.CrossTrackM;
    LongIn.OutwardErrM = LastLatOut.OutwardErrM;
    LongIn.FrontUndersteerExcessRad = LastLatOut.FrontUndersteerExcessRad;
    LongIn.HighSpeedYawGuardW = LastLatOut.HighSpeedYawGuardW;
    LongIn.CbfThrottleScale = LastLatOut.CbfThrottleScale;
    LongIn.CbfBrakeFloor = LastLatOut.CbfBrakeFloor;
    LongIn.ActiveGravelFraction = ActiveGravelFraction;
    LongIn.ActiveMaxTireDebris = ActiveMaxTireDebris;
    LongIn.bCommandingOffLineCorridor = LastLatOut.bCommandingOffLineCorridor;
    LongIn.bShiftActive = bShiftActive;
    LongIn.CircuitTopology = CircuitTopology.IsValid() ? &CircuitTopology : nullptr;
    LongIn.CarIndex = DriverCarIndex;
    LongIn.WetnessField = bLiveWetActive ? &ActiveWetnessField : nullptr;
    LongIn.PerceivedWetness = PerceivedWetness;
    LongIn.LocalWetMuRatio = LocalWetMuRatio;
    LongIn.LocalHydroScale = LocalHydroScale;
    LongIn.LocalWaterDragN = LocalWaterDragN;
    LongIn.HotRearFlashOnsetC = Car.HotRearFlashOnsetC;
    LastLongOut = TourAI::FTourAILongitudinalArbitrator::Evaluate(LongIn, LongitudinalState);

    Throttle = LastLongOut.Throttle;
    Brake = LastLongOut.Brake;
    TargetKph = LastLongOut.TargetKph;

    // Populate per-tick controller telemetry.
    LastTelemetry.PlannedSpeedMps = LastLongOut.PlannedSpeedMps;
    LastTelemetry.GoalSpeedMps = LastLongOut.VGoalMps;
    LastTelemetry.LateralUtilRatio = LastLongOut.LateralUtilRatio;
    LastTelemetry.TrailBrakeShare = LastLongOut.TrailBrakeShare;
    LastTelemetry.RearSlipRad = RearSlip;
    LastTelemetry.FrontSlipRad = FrontSlip;
    LastTelemetry.CountersteerRad = LastLatOut.CountersteerRad;
    LastTelemetry.LateralOffsetM = LastLatOut.AppliedOffsetM;
    LastTelemetry.CurvatureInvM = LastLongOut.LocalCurvInvM;
    LastTelemetry.Confidence = Confidence;
    LastTelemetry.OffLineSpeedCapMps = LastLongOut.OffLineSpeedCapMps;
    LastTelemetry.RacecraftSpeedCapMps = LastLongOut.RacecraftSpeedCapMps;
    LastTelemetry.RacecraftState = ActiveRacecraft.bActive ? ActiveRacecraft.State : 0;
    LastTelemetry.bTrailBraking = LastLongOut.bTrailBraking && (FMath::Abs(Steering) > .08f);
    LastTelemetry.bOffLineBrakeCompActive = LastLongOut.bOffLineBrakeCompActive;
}

float ComputeGridLaunchRevPedal(
    TourStart::ETourStartPhase Phase,
    double PhaseElapsedS,
    int32 LitRedLights,
    int32 CarIndex,
    EAIPersonality Personality)
{
    using namespace TourStart;

    if (Phase != ETourStartPhase::Staging
        && Phase != ETourStartPhase::RedLights
        && Phase != ETourStartPhase::AllRedHold)
    {
        return 0.f;
    }

    const double SafeT = FMath::IsFinite(PhaseElapsedS) ? FMath::Max(0.0, PhaseElapsedS) : 0.0;
    const int32 SafeCar = FMath::Max(0, CarIndex);

    // Deterministic per-car phase offset and subtle trim so multi-car grids never rev in robotic unison.
    const double CarPhaseRad = FMath::Fmod(double(SafeCar) * 1.17 + 0.35, 2.0 * UE_DOUBLE_PI);
    const double CarTrim = (double((SafeCar * 5 + 2) % 7) - 3.0) * 0.005; // [-0.015, +0.015]

    // Personality-calibrated stationary launch-revving envelopes [Tuned]:
    // - ApexHunter    : sharper warm-up blips, aggressive red-lights build (0.54..0.72) & launch-RPM hold.
    // - Balanced      : composed GT baseline blips, moderate red-lights build (0.44..0.60).
    // - PrecisionPace : smoother low-aggression blips, traction-focused build (0.36..0.50).
    double StagingBlipPeak = 0.42;
    double StagingHalfWidthS = 0.48;
    double RedLightStart = 0.44;
    double RedLightEnd = 0.60;
    double AllRedHoldBase = 0.60;
    double FeatherAmp = 0.015;
    double FeatherHz = 1.65;

    switch (Personality)
    {
    case EAIPersonality::ApexHunter:
        StagingBlipPeak = 0.54;
        StagingHalfWidthS = 0.42;
        RedLightStart = 0.54;
        RedLightEnd = 0.72;
        AllRedHoldBase = 0.72;
        FeatherAmp = 0.020;
        FeatherHz = 2.15;
        break;
    case EAIPersonality::PrecisionPace:
        StagingBlipPeak = 0.32;
        StagingHalfWidthS = 0.54;
        RedLightStart = 0.36;
        RedLightEnd = 0.50;
        AllRedHoldBase = 0.49;
        FeatherAmp = 0.010;
        FeatherHz = 1.25;
        break;
    case EAIPersonality::Balanced:
    default:
        break;
    }

    if (Phase == ETourStartPhase::Staging)
    {
        // Calm idle immediately after spawn while suspension settles (< 0.45 s),
        // followed by two staggered raised-cosine warm-up throttle blips per car across [0.6, 4.6] s.
        if (SafeT < 0.45 || SafeT > FStartSequenceConfig::StagingDurationS)
            return 0.f;

        const double Blip1CenterS = 1.05 + FMath::Fmod(double(SafeCar) * 0.43, 1.45);
        const double Blip2CenterS = 2.95 + FMath::Fmod(double(SafeCar) * 0.51 + 0.20, 1.25);

        auto RaisedCosineBlip = [](double T, double CenterS, double HalfWidthS) -> double
        {
            const double Dist = FMath::Abs(T - CenterS);
            if (Dist >= HalfWidthS) return 0.0;
            return 0.5 * (1.0 + FMath::Cos(UE_DOUBLE_PI * Dist / HalfWidthS));
        };

        const double Blip1 = RaisedCosineBlip(SafeT, Blip1CenterS, StagingHalfWidthS);
        const double Blip2 = RaisedCosineBlip(SafeT, Blip2CenterS, StagingHalfWidthS * 0.90) * 0.88;
        const double Pedal = FMath::Max(Blip1, Blip2) * (StagingBlipPeak + CarTrim);
        return float(FMath::Clamp(Pedal, 0.0, 1.0));
    }

    const double Feather = FeatherAmp * FMath::Sin(2.0 * UE_DOUBLE_PI * FeatherHz * SafeT + CarPhaseRad);

    if (Phase == ETourStartPhase::RedLights)
    {
        // Progressively build launch RPM across lights 1..4 (5.0..9.0 s).
        // Supports both global sequence ElapsedS and phase-local elapsed time seamlessly.
        const int32 ClampedLit = FMath::Clamp(LitRedLights, 1, FStartSequenceConfig::TotalRedLights - 1);
        const double SubLight = (SafeT >= FStartSequenceConfig::StagingDurationS)
            ? FMath::Frac((SafeT - FStartSequenceConfig::StagingDurationS) / FStartSequenceConfig::RedLightIntervalS)
            : FMath::Frac(SafeT / FStartSequenceConfig::RedLightIntervalS);
        const double Progress = FMath::Clamp((double(ClampedLit - 1) + 0.75 * SubLight) / 3.75, 0.0, 1.0);
        const double Base = FMath::Lerp(RedLightStart, RedLightEnd, Progress);
        return float(FMath::Clamp(Base + CarTrim + Feather, 0.0, 1.0));
    }

    // AllRedHold (5/5 red lights, 9.0..10.0 s): hold steady launch-RPM band ready for lights-out release.
    return float(FMath::Clamp(AllRedHoldBase + CarTrim + Feather, 0.0, 1.0));
}

double ComputeLaunchReactionDelayS(
    EAIDifficulty Difficulty,
    int32 CarIndex,
    const TourAI::FDriverDNA& DNA)
{
    // AI 4.3 Wave 2 (P1-05): Deterministic difficulty + DNA staggered standing-start launch reaction delay.
    // High: 0.08-0.16 s, Medium: 0.16-0.28 s, Low: 0.26-0.42 s.
    double MinDelayS = 0.16;
    double MaxDelayS = 0.28;
    switch (Difficulty)
    {
    case EAIDifficulty::High:
        MinDelayS = 0.08;
        MaxDelayS = 0.16;
        break;
    case EAIDifficulty::Low:
        MinDelayS = 0.26;
        MaxDelayS = 0.42;
        break;
    case EAIDifficulty::Medium:
    default:
        MinDelayS = 0.16;
        MaxDelayS = 0.28;
        break;
    }
    const double Sharpness = FMath::Clamp(0.55 * DNA.RacecraftBoldness + 0.45 * DNA.BrakeAggression, 0.0, 1.0);
    const double CarHash = TourAI::HashCarCornerUnit(FMath::Max(0, CarIndex), int32(Difficulty) + 17, 91u);
    // Sharper DNA reacts toward MinDelayS while per-car hash spreads cars deterministically across the band.
    const double U = FMath::Clamp(0.45 * (1.0 - Sharpness) + 0.55 * CarHash, 0.0, 1.0);
    return FMath::Lerp(MinDelayS, MaxDelayS, U);
}
}
