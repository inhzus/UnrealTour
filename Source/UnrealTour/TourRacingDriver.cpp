#include "TourRacingDriver.h"
#include "AI/TourAIPhysicsCalibrator.h"
#include "AI/TourAISpatialField.h"
#include "AI/TourAITrajectorySolver.h"
#include "AI/TourAIFrenetLattice.h"
#include "Vehicle/Physics/UltraDrive.h"
#include "Vehicle/Physics/TourBrakeGrip.h"
#include "Vehicle/Physics/TourBrakeHardware.h"
#include "Vehicle/Physics/TourBrakeModes.h"
#include "Vehicle/Physics/TourBrakePlanner.h"
#include "Vehicle/Physics/TourVehicle.h"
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

// Named SI calibration constants for Wave 1 Closed-Loop GT3 Rear-Flash Thermal & Slip Stability Clamp (Item 326).
// Strictly inactive below 132.0 C (above normal solo peaks 108-120 C -> 0.000 s/lap solo impact).
namespace RearFlashStabilityCal
{
    // [Physical] deg C: rear slick flash temperature onset strictly above clean solo peaks (108-120 C).
    inline constexpr double FlashOnsetC = 132.0;
    // [Physical] deg C: flash temperature where steering-rate damping reaches full authority.
    inline constexpr double SteerDampFullC = 155.0;
    // [Physical] 1/deg C: throttle demand reduction slope above 132 C (reaches 0.35 floor near 161.5 C; Item 352 polish).
    inline constexpr double ThrottleSlopePerC = 0.022;
    // [Dimensionless] lower floor on rear-flash throttle scale (prevents abrupt lift-off oversteer).
    inline constexpr double ThrottleMinScale = 0.35;
    // [Physical] rad (~4.3 deg): rear slip angle threshold engaging closed-loop flash thermal clamp.
    inline constexpr double RearSlipOnsetRad = 0.075;
    // [Physical] rad (~5.4 deg): rear slip angle where throttle reduction smoothly reaches full formula authority.
    inline constexpr double RearSlipFullRad = 0.095;
    // [Physical] 1/rad: steering-rate damping gain per rad of excess rear slip above 0.075 rad when hot.
    inline constexpr double SteerRateDampPerRad = 4.5;
    // [Dimensionless] lower floor on steering-rate damping scale so countersteer catches smoothly without sawing.
    inline constexpr double SteerRateMinScale = 0.40;
    // [Physical] 1/deg C: mild cornering goal-speed trim strictly above 132 C preventing hot-rear outer-edge washouts.
    inline constexpr double HotRearCornerGoalSlopePerC = 0.0018;
    // [Physical] deg C: severe rear-flash threshold (142 C) adding progressive linked-corner thermal margin (Wave 4C + Item 352 polish).
    inline constexpr double SevereFlashOnsetC = 142.0;
    inline constexpr double SevereFlashCornerSlopePerC = 0.0042;
    // [Dimensionless] lower floor on hot-rear cornering goal-speed scale (matches ~-20% MF6.2 rear grip loss at 180+ C).
    inline constexpr double HotRearCornerGoalMinScale = 0.80;
}

// Named SI calibration constants for universal post-peak high-speed rear-slip yaw-damping margin
// (Item 327 Wave 2 + Item 350 AI 4.2 Wave 1).
// Pure vehicle-dynamics stability guard across ALL vehicles (GT3, SU7 Ultra, future cars; zero per-car/
// per-track hacks; strictly 0.000 s/lap impact on clean solo laps and normal high-speed cornering where
// steady |RearSlip| <= 0.095 rad). Engages ONLY on genuine post-peak breakaway (|alpha_R| > 0.115 rad
// AND YawRate overshooting DesiredYaw in the spin direction) to catch snaps (e.g. SU7 Chapel 137 kph &
// GT3 200R 217 kph) cleanly before beta diverges.
namespace HighSpeedYawGuardCal
{
    // [Physical] m/s: universal speed onset (115.2 km/h) and full-authority speed (165.6 km/h).
    inline constexpr double SpeedOnsetMps = 32.0;
    inline constexpr double SpeedFullMps  = 46.0;
    // [Physical] rad: post-peak rear slip onset (~6.6 deg, strictly above 2.0 g slick cornering) and full authority (~10.0 deg).
    inline constexpr double RearSlipOnsetRad = 0.115;
    inline constexpr double RearSlipFullRad  = 0.175;
    // [Physical] rad/s: minimum yaw-rate overshoot in the oversteer spin direction (YawError * RearSlip > 0)
    // so steady high-speed cornering and normal turn-in are NEVER opposed.
    inline constexpr double MinYawOvershootRadS = 0.12;
    inline constexpr double FullYawOvershootRadS = 0.30;
    // [Physical] s: additional yaw-rate damping gain opposing divergent yaw rate during high-speed rear breakaway.
    inline constexpr double ExtraYawDampGainS = 0.26;
    // [Dimensionless] elevated actuator slew multiplier specifically when steering INTO high-speed oversteer.
    inline constexpr double CountersteerRateBoostMax = 1.95;
    // [Dimensionless] gentle power-oversteer throttle trim floor (62% stabilizing maintenance throttle — never 0%
    // abrupt lift-off which would transfer weight forward and aggravate rear-engine lift-off oversteer).
    inline constexpr double ThrottleFloorScale = 0.62;
    // [Physical] W/kg: road-tire reference power-to-weight (~320 PS/tonne) used to scale ThrottleFloorScale
    // inversely for high-power non-GT3 AWD road cars (e.g. 1,548 PS / 482 W/kg SU7 Ultra) during active
    // HighSpeedYawGuardW > 0.25 so Chapel pack exits catch smoothly without 960 PS rear wheelspin (Item 351 Wave 2).
    inline constexpr double RefRoadPowerToWeightWPerKg = 240.0; // W/kg
    inline constexpr double PowerNormEngageGuardW      = 0.18;  // dimensionless: earlier onset catching SU7 L2 Chapel +1 mm (Item 352 polish)
    inline constexpr double PowerNormFullGuardW        = 0.45;  // dimensionless: full power-normalized floor
    inline constexpr double PowerNormMinRatio          = 0.35;  // dimensionless: lower clamp on Ref/Car ratio
    inline constexpr double PowerNormMinThrottleFloor  = 0.28;  // dimensionless: stabilizing AWD maintenance floor
}

// Named SI calibration constants for unified physical overspeed & high-aero dirty-air braking lookahead
// (Item 327 Wave 2 + Item 351 AI 4.2 Wave 2: merges legacy Block 1 & Block 3 into ONE single physical lookahead,
// removes Car.bGT3 gate for SU7 parity, eliminates double 0.78*0.78 decel penalty, and exempts committed
// attackers who have already pulled out of the core wake!).
namespace SlipstreamBrakeCal
{
    // [Physical] m^-1: maximum road curvature for straight-line approach gate (R > 286 m; strictly off mid-corner).
    inline constexpr double MaxStraightApproachCurvInvM = 0.0035;
    // [Physical] m^-1 & m/s: curved high-aero approach ceiling (R >= 133 m at >= 166 kph in >= 0.15 wake)
    // so trailing cars in dirty air anticipate braking into Becketts (from Maggotts), Spoon (from 200R),
    // and Casio (from 130R) while remaining strictly inactive in clean air and low-speed corners (Item 351 Wave 2).
    inline constexpr double MaxHighSpeedApproachCurvInvM    = 0.0075; // 1/m (R >= 133 m)
    inline constexpr double HighSpeedCurvedApproachSpeedMps = 46.0;   // m/s (~166 kph)
    inline constexpr double HighSpeedCurvedApproachMinDraft = 0.15;   // dimensionless
    inline constexpr double HighSpeedCurvedBrkDropMinMps    = 2.0;    // m/s: min upcoming speed drop qualifying curved braking lookahead
    // [Dimensionless] minimum live aerodynamic draft engaging straight-line overspeed braking lookahead.
    inline constexpr double DraftOnset = 0.05;
    // [Dimensionless] minimum net dirty-air downforce loss engaging straight-line overspeed lookahead.
    inline constexpr double DirtyAirLossOnset = 0.02;
    // [Physical] m/s: minimum genuine speed excess above free-air VPlan engaging overspeed lookahead.
    inline constexpr double OverspeedOnsetMps = 0.8;
    // [Dimensionless] single physical usable fraction of physical braking envelope (eliminates double 0.78*0.78).
    inline constexpr double BrakeMarginScale = 0.88;
    // [Dimensionless] minimum live aerodynamic draft engaging high-aero corner braking-envelope lookahead.
    inline constexpr double DirtyAirLookaheadMinDraft = 0.10;
    // [Dimensionless] live-draft ceiling below which a committed attacker (bAttackPushActive) who has pulled
    // out of the wake core is exempt from extra dirty-air braking conservatism.
    inline constexpr double CommittedAttackWakeExemptDraft = 0.35;
    // [Physical] m/s: approach pace proximity margin so dirty-air corner lookahead engages only when
    // actually at/above corner-approach speed (never prematurely braking standing-start launch packs).
    inline constexpr double DirtyAirLookaheadPaceMarginMps = 0.50;
    // [Physical] 1/m & m/s: high-aero corner qualification thresholds for non-overspeed lookahead.
    inline constexpr double HighAeroCornerLookCurvInvM = 0.0040; // 1/m (R <= 250 m)
    inline constexpr double HighAeroCornerLookSpeedMps = 42.0;   // m/s (~151 kph)
    // [Physical] m: forward preview distances along Line capturing 16-172 m slipstream high-aero braking zones
    // (covers 272+ kph trailing approaches into Suzuka T1, Spa Les Combes, and Bus Stop; zero clean-air effect).
    inline constexpr double LookaheadDistancesM[] = { 16.0, 28.0, 44.0, 62.0, 82.0, 108.0, 138.0, 172.0 };
}

// Named SI calibration constants for off-line displaced-arc speed cap slew rates (Item 351 AI 4.2 Wave 2).
namespace OffLineCapSlewCal
{
    inline constexpr double MaxDropMps2            = 38.0; // m/s^2: rapid braking-entry engagement
    inline constexpr double NominalRiseMps2        = 18.0; // m/s^2: standard off-line recovery slew rate
    inline constexpr double TwoWideExitReleaseMps2 = 32.0; // m/s^2: faster 2-wide exit acceleration release
}

// Thread-safe per-circuit AI plan cache (in-memory + P3 Saved/TrackCache/ disk persistence).
// Guarantees 100% bit-identical FRouteBrakePlan & FTacticalCircuitGraph while eliminating
// redundant TUMFTM QP solves across identical/repeated cars and warm/cold starts.
// Version 38u: AI 4.2 Wave 3 wider V/U line family (+-0.88 m, 7.2/6.0 m shift, 38 m C^2 smooth) & [-0.22%, +0.58%] Pro pace spread.
constexpr uint32 AiPlanCacheBuilderVer = 38u;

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
    const uint8 Flags = (V.bUltra ? 1u : 0u) | (V.bGT3 ? 2u : 0u);
    Add(Flags);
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

FAIPersonalityProfile FAIPersonalityProfile::ForPersonality(EAIPersonality Personality)
{
    FAIPersonalityProfile P;
    P.Kind = Personality;
    switch (Personality)
    {
    case EAIPersonality::ApexHunter:
        // Aggressive / Late-Braker (Iso-Pace calibrated): attacks braking zones
        // later and trails brake deeper into turn-in, hugging the painted white line
        // on dry asphalt (0.00 m default kerb riding; opt-in kerb deltas reserved for
        // future aggressive AI archetypes).
        P.EdgeMarginDeltaM = 0.00;
        P.ApexKerbDeltaM = 0.00;
        P.ExitKerbDeltaM = 0.00;
        P.ExitCurvatureWeightDelta = -0.10;
        P.BrakeUseScale = 1.050;
        P.LateralUseScale = 0.990;
        P.ThrottleGripUseScale = 0.965;
        P.TrailBrakeExponentDelta = -0.14;
        P.TrailBrakeBlendDelta = 0.22;
        P.TrailBrakeYawTrimScale = 1.25;
        P.MaxBrakePedalScale = 1.03;
        P.BrakeAnticipationScale = 0.90;
        P.ThrottleRampScale = 1.12;
        P.BrakeReleaseRateScale = 1.12;
        P.SteerBandwidthScale = 1.08;
        P.LookaheadScale = 0.95;
        P.SlipReserveDeltaRad = 0.005;
        P.CountersteerScale = 1.06;
        P.FollowingGapTimeS = 0.115;
        P.MinFollowGapM = 2.20;
        P.OvertakeCommitThresholdMps = 0.75;
        P.InsideDiveBias = 0.80;
        P.DefenseAssertiveness = 0.65;
        P.SideBySideClearanceM = 1.00;
        break;

    case EAIPersonality::PrecisionPace:
        // Smooth / Exit-Focused (Iso-Pace calibrated): brakes measurably earlier
        // in a straight line to settle the chassis, carries slightly higher rolling
        // mid-corner momentum with a clean late apex and superior exit traction,
        // keeping clean-air lap time within <=0.35 s/lap of ApexHunter.
        P.EdgeMarginDeltaM = 0.00;
        P.ApexKerbDeltaM = 0.00;
        P.ExitKerbDeltaM = 0.00;
        P.ExitCurvatureWeightDelta = 0.10;
        P.BrakeUseScale = 0.930;
        P.LateralUseScale = 1.024;
        P.ThrottleGripUseScale = 1.060;
        P.TrailBrakeExponentDelta = 0.18;
        P.TrailBrakeBlendDelta = -0.18;
        P.TrailBrakeYawTrimScale = 0.72;
        P.MaxBrakePedalScale = 0.96;
        P.BrakeAnticipationScale = 1.12;
        P.ThrottleRampScale = 0.92;
        P.BrakeReleaseRateScale = 0.88;
        P.SteerBandwidthScale = 0.98;
        P.LookaheadScale = 1.01;
        P.SlipReserveDeltaRad = 0.0;
        P.CountersteerScale = 0.96;
        P.FollowingGapTimeS = 0.125;
        P.MinFollowGapM = 2.40;
        P.OvertakeCommitThresholdMps = 1.10;
        P.InsideDiveBias = -0.60;
        P.DefenseAssertiveness = 0.42;
        P.SideBySideClearanceM = 1.25;
        break;

    case EAIPersonality::Balanced:
    default:
        P.FollowingGapTimeS = 0.120;
        P.MinFollowGapM = 2.30;
        P.OvertakeCommitThresholdMps = 0.90;
        break;
    }
    return P;
}

FAIPersonalityProfile FAIPersonalityProfile::ForDriverDNA(const TourAI::FDriverDNA& DNA)
{
    // Preserve exact Balanced / ApexHunter / PrecisionPace legacy contracts while smoothly
    // mapping all 6 orthogonal DNA axes across all 8 FIA GT3 archetypes.
    if (DNA.Archetype == TourAI::EDriverArchetype::Balanced
        && FMath::Abs(DNA.LineStyleVU) < 1.e-4)
    {
        return ForPersonality(EAIPersonality::Balanced);
    }

    FAIPersonalityProfile P;
    P.Kind = EAIPersonality(TourAI::FDriverDNA::ToLegacyPersonality(DNA.Archetype));

    const double Style = FMath::Clamp(DNA.LineStyleVU, -1.0, 1.0);
    const double Brake = FMath::Clamp(DNA.BrakeAggression, 0.0, 1.0);
    const double Bold = FMath::Clamp(DNA.RacecraftBoldness, 0.0, 1.0);
    const double Defend = FMath::Clamp(DNA.DefenseCommitment, 0.0, 1.0);
    const double TireMgmt = FMath::Clamp(DNA.TireManagement, 0.0, 1.0);

    // Geometry modifiers (coupled with V/Base/U basis line solver).
    P.EdgeMarginDeltaM = 0.00;
    P.ApexKerbDeltaM = 0.00;
    P.ExitKerbDeltaM = 0.00;
    P.ExitCurvatureWeightDelta = Style * 0.12;

    // Pure driving-style friction-circle trade-offs (zero manual iso-pace fudge tables!):
    // Late-brakers (high BrakeAggression) brake deeper & trail harder; smooth momentum drivers
    // brake slightly earlier and carry smooth rolling corner speed & exit traction.
    // Clean-air lap-time parity across ANY circuit is solved analytically by Layer 1's 1D Brent solver.
    const double BrakeDelta = Brake - 0.68; // [-0.68 .. +0.32]
    P.BrakeUseScale = FMath::Clamp(1.0 + BrakeDelta * 0.18 + 0.015 * FMath::Max(0.0, Style), 0.915, 1.060);
    P.LateralUseScale = FMath::Clamp(1.0 - BrakeDelta * 0.015, 0.980, 1.020);
    P.ThrottleGripUseScale = FMath::Clamp(1.0 - BrakeDelta * 0.025, 0.960, 1.030);
    P.TrailBrakeExponentDelta = FMath::Clamp(-BrakeDelta * 0.62, -0.18, 0.20);

    // Closed-loop pedal & steering shaping.
    P.TrailBrakeBlendDelta = FMath::Clamp(BrakeDelta * 0.85, -0.20, 0.24);
    P.TrailBrakeYawTrimScale = FMath::Lerp(0.70, 1.28, Brake);
    P.MaxBrakePedalScale = FMath::Lerp(0.955, 1.035, Brake);
    P.BrakeAnticipationScale = FMath::Lerp(1.13, 0.89, Brake);
    P.ThrottleRampScale = FMath::Lerp(0.90, 1.14, 0.6 * Bold + 0.4 * (1.0 - TireMgmt));
    P.BrakeReleaseRateScale = FMath::Lerp(0.86, 1.14, Brake);
    P.SteerBandwidthScale = FMath::Lerp(0.98, 1.05, 0.5 * Brake + 0.5 * Bold);
    P.LookaheadScale = FMath::Lerp(1.01, 0.97, Brake);
    P.SlipReserveDeltaRad = FMath::Lerp(0.0, 0.006, 1.0 - TireMgmt);
    P.CountersteerScale = FMath::Lerp(0.95, 1.08, Bold);

    // Multi-car racecraft tendencies directly driven by DNA axes.
    P.FollowingGapTimeS = FMath::Lerp(0.132, 0.106, Bold);
    P.MinFollowGapM = FMath::Lerp(2.50, 2.08, Bold);
    P.OvertakeCommitThresholdMps = FMath::Lerp(1.15, 0.65, Bold);
    P.InsideDiveBias = FMath::Clamp(0.55 * Style + 0.45 * (2.0 * Brake - 1.0), -0.90, 0.95);
    P.DefenseAssertiveness = FMath::Clamp(Defend, 0.35, 0.98);
    P.SideBySideClearanceM = FMath::Lerp(1.26, 0.96, Bold);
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
    using namespace TourBrakePlanner::RacingLineCalibration;
    FAIDifficultyProfile P;
    P.Tier = Difficulty;
    switch (Difficulty)
    {
    case EAIDifficulty::Low:
        // Conservative amateur/novice driver: stays closer to centerline, leaves ~26%
        // friction-circle margin, minimal trail-braking, gentler pedals, slight human wander.
        P.EdgeMarginM = LowEdgeMarginM;
        P.MaxOffsetM = LowMaxOffsetM;
        P.ApexKerbAllowanceM = LowApexKerbAllowanceM;
        P.ExitKerbAllowanceM = LowExitKerbAllowanceM;
        P.ExitCurvatureWeight = LowExitCurvatureWeight;
        P.CorridorBlend = LowCorridorBlend;
        P.CurvatureRateWeight = LowCurvatureRateWeight;
        P.LateralUse = 0.72;
        P.BrakeUse = 0.74;
        P.DownforceUse = 0.60;
        P.ThrottleGripUse = 0.76;
        P.TrailBrakeExponent = 1.35;
        P.TrailBrakeBlend = 0.15;
        P.TrailBrakeYawTrimGain = 0.05;
        P.MaxBrakePedal = 0.78;
        P.BrakeAnticipationS = 0.16;
        P.ThrottleRampPerS = 2.20;
        P.BrakeReleaseRatePerS = 4.50;
        P.SteerBandwidthHz = 8.50;
        P.LookaheadTimeS = 0.52;
        P.MinLookaheadM = 10.0;
        P.MaxLookaheadM = 40.0;
        P.YawDampGain = 0.18;
        P.StanleyGainPerS = 0.30;
        P.CountersteerGain = 0.45;
        P.RearSlipDeadbandRad = 0.060;
        P.FrontWashoutLimitGain = 0.30;
        P.PeakFrontSlipRad = 0.145;
        P.SlipReserveStartRad = 0.080;
        P.RecoveryStartM = 0.75;
        P.PaceJitterAmplitude = 0.025;
        P.LineJitterAmplitudeM = 0.28;
        break;

    case EAIDifficulty::High:
        // Pro GT3/track driver: track-adaptive TUMFTM minimum-curvature QP racing line
        // hugging the painted white line cleanly on dry asphalt (EdgeMarginM=0.22 m,
        // outer tire ~0.28 m inside white line, ZERO default kerb riding), coupled
        // two-axle ggv grip utilization, full friction-ellipse trail-braking, and crisp control.
        P.EdgeMarginM = HighEdgeMarginM;
        P.MaxOffsetM = HighMaxOffsetM;
        P.ApexKerbAllowanceM = HighApexKerbAllowanceM;
        P.ExitKerbAllowanceM = HighExitKerbAllowanceM;
        P.ExitCurvatureWeight = HighExitCurvatureWeight;
        P.CorridorBlend = HighCorridorBlend;
        P.CurvatureRateWeight = HighCurvatureRateWeight;
        P.LateralUse = 0.920;
        P.BrakeUse = 0.935;
        P.DownforceUse = 0.96;
        P.ThrottleGripUse = 0.96;
        P.TrailBrakeExponent = 0.50;
        P.TrailBrakeBlend = 1.00;
        P.TrailBrakeYawTrimGain = 0.42;
        P.MaxBrakePedal = 1.00;
        P.BrakeAnticipationS = 0.11;
        P.ThrottleRampPerS = 9.50;
        P.BrakeReleaseRatePerS = 11.50;
        P.SteerBandwidthHz = 22.00;
        P.LookaheadTimeS = 0.36;
        P.MinLookaheadM = 8.0;
        P.MaxLookaheadM = 30.0;
        P.YawDampGain = 0.24;
        P.StanleyGainPerS = 1.15;
        P.CountersteerGain = 1.05;
        P.RearSlipDeadbandRad = 0.042;
        P.FrontWashoutLimitGain = 1.00;
        P.PeakFrontSlipRad = 0.128;
        P.SlipReserveStartRad = 0.136;
        P.RecoveryStartM = 1.50;
        P.PaceJitterAmplitude = 0.0;
        P.LineJitterAmplitudeM = 0.0;
        break;

    case EAIDifficulty::Medium:
    default:
        // Experienced club/sim racer: track-adaptive TUMFTM out-in-out line hugging dry asphalt
        // (EdgeMarginM=0.70 m, ZERO default kerb riding), crisp 86.5% lateral / 90% brake utilization.
        P.EdgeMarginM = MediumEdgeMarginM;
        P.MaxOffsetM = MediumMaxOffsetM;
        P.ApexKerbAllowanceM = MediumApexKerbAllowanceM;
        P.ExitKerbAllowanceM = MediumExitKerbAllowanceM;
        P.ExitCurvatureWeight = MediumExitCurvatureWeight;
        P.CorridorBlend = MediumCorridorBlend;
        P.CurvatureRateWeight = MediumCurvatureRateWeight;
        P.LateralUse = 0.865;
        P.BrakeUse = 0.92;
        P.DownforceUse = 0.90;
        P.ThrottleGripUse = 0.91;
        P.TrailBrakeExponent = 0.72;
        P.TrailBrakeBlend = 0.80;
        P.TrailBrakeYawTrimGain = 0.22;
        P.MaxBrakePedal = 0.92;
        P.BrakeAnticipationS = 0.125;
        P.ThrottleRampPerS = 5.00;
        P.BrakeReleaseRatePerS = 7.50;
        P.SteerBandwidthHz = 15.00;
        P.LookaheadTimeS = 0.42;
        P.MinLookaheadM = 8.5;
        P.MaxLookaheadM = 34.0;
        P.YawDampGain = 0.22;
        P.StanleyGainPerS = 0.75;
        P.CountersteerGain = 0.72;
        P.RearSlipDeadbandRad = 0.050;
        P.FrontWashoutLimitGain = 0.75;
        P.PeakFrontSlipRad = 0.128;
        P.SlipReserveStartRad = 0.102;
        P.RecoveryStartM = 0.90;
        P.PaceJitterAmplitude = 0.004;
        P.LineJitterAmplitudeM = 0.03;
        break;
    }
    return P;
}

FAIDifficultyProfile FAIDifficultyProfile::ApplyPersonality(EAIPersonality Personality) const
{
    if (Personality == EAIPersonality::Balanced) return *this;
    const FAIPersonalityProfile Mod = FAIPersonalityProfile::ForPersonality(Personality);
    FAIDifficultyProfile Out = *this;
    const double MinEdgeM = (Tier == EAIDifficulty::High)
        ? TourBrakePlanner::RacingLineCalibration::HighEdgeMarginM
        : TourBrakePlanner::RacingLineCalibration::MediumEdgeMarginM;
    Out.EdgeMarginM = FMath::Clamp(EdgeMarginM + Mod.EdgeMarginDeltaM, MinEdgeM, 3.00);
    Out.ApexKerbAllowanceM = FMath::Clamp(ApexKerbAllowanceM + Mod.ApexKerbDeltaM, 0.0, 0.75);
    Out.ExitKerbAllowanceM = FMath::Clamp(ExitKerbAllowanceM + Mod.ExitKerbDeltaM, 0.0, 0.55);
    Out.ExitCurvatureWeight = FMath::Clamp(ExitCurvatureWeight + Mod.ExitCurvatureWeightDelta, 0.10, 0.85);
    constexpr double MaxTierBrakeUse = 0.980;
    Out.BrakeUse = FMath::Clamp(BrakeUse * Mod.BrakeUseScale, 0.62, MaxTierBrakeUse);
    const double MaxTierLatUse = (Tier == EAIDifficulty::High) ? 0.944 : 0.960;
    Out.LateralUse = FMath::Clamp(LateralUse * Mod.LateralUseScale, 0.68, MaxTierLatUse);
    Out.ThrottleGripUse = FMath::Clamp(ThrottleGripUse * Mod.ThrottleGripUseScale, 0.70, 0.990);
    Out.TrailBrakeExponent = FMath::Clamp(TrailBrakeExponent + Mod.TrailBrakeExponentDelta, 0.45, 1.50);
    Out.TrailBrakeBlend = FMath::Clamp(TrailBrakeBlend + Mod.TrailBrakeBlendDelta, 0.10, 1.00);
    Out.TrailBrakeYawTrimGain = FMath::Clamp(TrailBrakeYawTrimGain * Mod.TrailBrakeYawTrimScale, 0.04, 0.55);
    Out.MaxBrakePedal = FMath::Clamp(MaxBrakePedal * Mod.MaxBrakePedalScale, 0.72, 1.00);
    Out.BrakeAnticipationS = FMath::Clamp(BrakeAnticipationS * Mod.BrakeAnticipationScale, 0.065, 0.22);
    Out.ThrottleRampPerS = FMath::Clamp(ThrottleRampPerS * Mod.ThrottleRampScale, 1.40, 11.5);
    Out.BrakeReleaseRatePerS = FMath::Clamp(BrakeReleaseRatePerS * Mod.BrakeReleaseRateScale, 3.00, 13.5);
    Out.SteerBandwidthHz = FMath::Clamp(SteerBandwidthHz * Mod.SteerBandwidthScale, 6.0, 26.0);
    Out.LookaheadTimeS = FMath::Clamp(LookaheadTimeS * Mod.LookaheadScale, 0.30, 0.65);
    Out.SlipReserveStartRad = FMath::Clamp(SlipReserveStartRad + Mod.SlipReserveDeltaRad, 0.065, 0.145);
    Out.CountersteerGain = FMath::Clamp(CountersteerGain * Mod.CountersteerScale, 0.40, 1.25);
    return Out;
}

FAIDifficultyProfile FAIDifficultyProfile::ApplyDriverDNA(const TourAI::FDriverDNA& DNA) const
{
    // Pure neutral Balanced DNA preserves solo High/Medium/Low bit-for-bit!
    if (DNA.Archetype == TourAI::EDriverArchetype::Balanced
        && FMath::Abs(DNA.LineStyleVU) < 1.e-4)
    {
        return *this;
    }

    const FAIPersonalityProfile Mod = FAIPersonalityProfile::ForDriverDNA(DNA);
    FAIDifficultyProfile Out = *this;
    const double MinEdgeM = (Tier == EAIDifficulty::High)
        ? TourBrakePlanner::RacingLineCalibration::HighEdgeMarginM
        : TourBrakePlanner::RacingLineCalibration::MediumEdgeMarginM;
    Out.EdgeMarginM = FMath::Clamp(EdgeMarginM + Mod.EdgeMarginDeltaM, MinEdgeM, 3.00);
    Out.ApexKerbAllowanceM = FMath::Clamp(ApexKerbAllowanceM + Mod.ApexKerbDeltaM, 0.0, 0.75);
    Out.ExitKerbAllowanceM = FMath::Clamp(ExitKerbAllowanceM + Mod.ExitKerbDeltaM, 0.0, 0.55);
    Out.ExitCurvatureWeight = FMath::Clamp(ExitCurvatureWeight + Mod.ExitCurvatureWeightDelta, 0.10, 0.85);
    const double MaxTierBrakeUse = (Tier == EAIDifficulty::High) ? 0.950 : 0.980;
    Out.BrakeUse = FMath::Clamp(BrakeUse * Mod.BrakeUseScale, 0.62, MaxTierBrakeUse);
    const double MaxTierLatUse = (Tier == EAIDifficulty::High) ? 0.950 : 0.955;
    Out.LateralUse = FMath::Clamp(LateralUse * Mod.LateralUseScale, 0.68, MaxTierLatUse);
    Out.ThrottleGripUse = FMath::Clamp(ThrottleGripUse * Mod.ThrottleGripUseScale, 0.70, 0.990);
    Out.TrailBrakeExponent = FMath::Clamp(TrailBrakeExponent + Mod.TrailBrakeExponentDelta, 0.45, 1.50);
    Out.TrailBrakeBlend = FMath::Clamp(TrailBrakeBlend + Mod.TrailBrakeBlendDelta, 0.10, 1.00);
    Out.TrailBrakeYawTrimGain = FMath::Clamp(TrailBrakeYawTrimGain * Mod.TrailBrakeYawTrimScale, 0.04, 0.55);
    Out.MaxBrakePedal = FMath::Clamp(MaxBrakePedal * Mod.MaxBrakePedalScale, 0.72, 1.00);
    Out.BrakeAnticipationS = FMath::Clamp(BrakeAnticipationS * Mod.BrakeAnticipationScale, 0.065, 0.22);
    Out.ThrottleRampPerS = FMath::Clamp(ThrottleRampPerS * Mod.ThrottleRampScale, 1.40, 11.5);
    Out.BrakeReleaseRatePerS = FMath::Clamp(BrakeReleaseRatePerS * Mod.BrakeReleaseRateScale, 3.00, 13.5);
    Out.SteerBandwidthHz = FMath::Clamp(SteerBandwidthHz * Mod.SteerBandwidthScale, 6.0, 26.0);
    Out.LookaheadTimeS = FMath::Clamp(LookaheadTimeS * Mod.LookaheadScale, 0.30, 0.65);
    Out.SlipReserveStartRad = FMath::Clamp(SlipReserveStartRad + Mod.SlipReserveDeltaRad, 0.065, 0.145);
    Out.CountersteerGain = FMath::Clamp(CountersteerGain * Mod.CountersteerScale, 0.40, 1.25);
    return Out;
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
    WheelbaseM = 3.0;
    HalfTrackM = 0.85;
    CgHeightM = 0.45;
    StaticFrontShare = 1.45 / 3.0;
    FrontAeroBalance = 0.44;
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
        RollStiffnessNmPerRad = 2.0 * (WheelK + WheelK) * T2 + 4.0 * (ArbF + ArbR) * T2;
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
    const double WetFactor = (Mode == TourBrakeModes::EBrakeMode::Wet) ? .78 : 1.;
    Grip = Profile.Compound.DryMu * GripScale * WetFactor;
    DriveGrip = Profile.Launch.bEnabled ? Profile.Launch.RoadMu * GripScale * WetFactor : Grip;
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
    const double WetFactor = State.BrakeControllerConfig.bWetMode ? .78 : 1.;
    Grip = Compound.DryMu * GripScale * WetFactor;
    DriveGrip = Grip;
    DrivenGripFraction = 1. - E.StaticFrontShare;
    AvailableDCWatts = 0.;
    const double R = FMath::Max(.05, E.WheelRadiusForCorner(2));
    WheelRadiusM = R;
    WheelbaseM = E.WheelbaseM;
    HalfTrackM = E.HalfTrackM > 0.2 ? E.HalfTrackM : 0.85;
    StaticFrontShare = E.StaticFrontShare;
    FrontAeroBalance = E.FrontAeroBalance;
    BaseClA = E.BaseClA;
    BaseCdA = E.BaseCdA;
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
    // Physical race suspension roll stiffness K_phi & static negative camber from TourVehicle::FSuspensionSpec.
    {
        const TourVehicle::FSuspensionSpec Susp = TourVehicle::FSuspensionSpec::ForVehicle(E.VehicleId);
        const double T2 = HalfTrackM * HalfTrackM;
        RollStiffnessNmPerRad = 2.0 * (Susp.FrontWheelRateNPerM + Susp.RearWheelRateNPerM) * T2
            + 4.0 * (Susp.AntiRollFrontNPerM + Susp.AntiRollRearNPerM) * T2;
        StaticCamberAvgRad = 0.5 * (Susp.StaticFrontCamberRad + Susp.StaticRearCamberRad);
    }

    // Extract exact MF6.2 longitudinal braking friction/load-sensitivity & axle cornering stiffnesses.
    double ExplicitCf = 0.0;
    double ExplicitCr = 0.0;
    if (State.bUseTireMF62)
    {
        BrakeMu = State.TireMF62Front.PDx1 * GripScale * WetFactor;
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
    }
    else
    {
        BrakeMu = 0.;
        BrakeLoadSlopeFront = -1.;
        BrakeLoadSlopeRear = -1.;
    }

    DriveForce = E.PeakTorqueNm * E.GearRatios[0] * E.FinalDrive * E.DrivetrainEfficiency / R;
    Power = E.PeakPowerW * E.DrivetrainEfficiency;
    Rolling = Compound.RollingCrr * Mass * 9.81;
    Damping = 0.;
    Drag = .5 * 1.225 * (E.BaseCdA + Compound.RollingCrr * E.BaseClA);
    RedlineMps = 2. * UE_DOUBLE_PI * R * E.RedlineRpm / (60. * E.GearRatios[5] * E.FinalDrive);
    BrakeTorqueFrontNm = TourBrakeHardware::FullPedalTorqueNm(State.BrakeControllerConfig.Hardware, true);
    BrakeTorqueRearNm = TourBrakeHardware::FullPedalTorqueNm(State.BrakeControllerConfig.Hardware, false);
    BrakeAttackTauS = State.BrakeControllerConfig.Hardware.Master.AttackTauS;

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
    CurrentLateralOffsetM = 0.;
    CurrentTrackLateralM = 0.;
    bTrackingCenterlineLat = false;
    ReturnDevM = 0.;
    ReturnDevRateMps = 0.;
    bReturnDevInitialized = false;
    ActiveRacecraft = {};
    LiveThermal = {};
    FilteredSteerRad = 0.;
    FilteredCmdAccelMps2 = 0.;
    FilteredLatAccelMps2 = 0.;
    FilteredFrontSlipAbs = 0.;
    PrevSideMps = 0.;
    SteadyBrakeTimeS = 0.;
    SmoothedUndersteerTrim = 0.;
    SmoothedOffLineCapMps = 0.;
    SmoothedFollowCapMps = 0.;
    TimeSinceThrottleS = 1.;
    TimeSinceBrakeS = 1.;
    PrevThrottle = 0.;
    PrevBrake = 0.;
    TotalDistanceM = 0.;
    bHasDriven = false;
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

void FRacingDriver::SetSurfaceFeedback(double GravelFraction, double MaxTireDebris)
{
    ActiveGravelFraction = FMath::Clamp(FMath::IsFinite(GravelFraction) ? GravelFraction : 0., 0., 1.);
    ActiveMaxTireDebris = FMath::Clamp(FMath::IsFinite(MaxTireDebris) ? MaxTireDebris : 0., 0., 1.);
}

void FRacingDriver::ResetForStandingStart()
{
    TargetLateralOffsetM = 0.;
    CurrentLateralOffsetM = 0.;
    CurrentTrackLateralM = 0.;
    bTrackingCenterlineLat = false;
    UnifiedCenterlineHoldTimerS = 0.;
    PrevHerePlanOffM = 0.;
    bHasPrevHerePlanOff = false;
    LastActiveQuinticSlope = 0.;
    LastActiveQuinticCurvInvM = 0.;
    ActiveExecQuinticPoly = {};
    ActiveExecQuinticProgressM = 0.;
    ActiveExecQuinticTargetLatM = 0.;
    bHasActiveExecQuintic = false;
    bActiveExecQuinticIsReturn = false;
    ReturnDevM = 0.;
    ReturnDevRateMps = 0.;
    bReturnDevInitialized = false;
    LastAppliedFfWeight = LateralControlCalibration::CleanCornerFeedforwardWeight;
    LastQuinticCurvFfInvM = 0.;
    LastHighSpeedYawGuardW = 0.;
    LateralOffsetBlendRateMps = 2.5;
    ActiveRacecraft = {};
    ActiveGravelFraction = 0.;
    ActiveMaxTireDebris = 0.;
    FilteredSteerRad = 0.;
    FilteredCmdAccelMps2 = 0.;
    FilteredLatAccelMps2 = 0.;
    FilteredFrontSlipAbs = 0.;
    PrevSideMps = 0.;
    SteadyBrakeTimeS = 0.;
    SmoothedUndersteerTrim = 0.;
    SmoothedOffLineCapMps = 0.;
    SmoothedFollowCapMps = 0.;
    TimeSinceThrottleS = 1.;
    TimeSinceBrakeS = 1.;
    PrevThrottle = 0.;
    PrevBrake = 0.;
    TotalDistanceM = 0.;
    Confidence = 1.;
    LastTelemetry = {};
    bHasDriven = false;
}

double FRacingDriver::ComputeDirtyAirCornerSpeedScale(
    double LiveDraft, double SpeedMps, double AbsCurvInvM, double VerticalCurvInvM)
{
    using namespace DirtyAirCornerBudgetCal;
    const double ClampedDraft = FMath::Clamp(LiveDraft, 0.0, 1.0);
    if (ClampedDraft <= 1.e-4 || SpeedMps <= SpeedOnsetMps || AbsCurvInvM <= CurvOnsetInvM)
    {
        return 1.0;
    }
    const double CurvW = TourAI::SmoothStepRange(CurvOnsetInvM, CurvFullInvM, AbsCurvInvM);
    const double SpeedW = TourAI::SmoothStepRange(SpeedOnsetMps, SpeedFullMps, SpeedMps);
    const double ValleyCompG = (VerticalCurvInvM > 0.0)
        ? FMath::Clamp((SpeedMps * SpeedMps * VerticalCurvInvM) / GravityMps2, 0.0, 1.0)
        : 0.0;
    const double ValleyScale = 1.0 / (1.0 + ValleyCompressionCreditScale * ValleyCompG);
    const double AeroCornerW = CurvW * SpeedW * ValleyScale;
    const double LatLoss = FrontAeroCornerGain * TourAI::Gt3DraftFrontDownforceLoss * ClampedDraft * AeroCornerW;
    return FMath::Sqrt(FMath::Max(MinBudgetScale * MinBudgetScale, 1.0 - LatLoss));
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
    // Export vehicle-specific physical braking & lateral acceleration ceilings at current speed
    // for Wave 2 physical CBF & longitudinal follower (retiring hardcoded 15.0 m/s^2).
    const double EvalV = FMath::Max(10.0, FallbackSpeedMps);
    const double RawBrakeDecelMps2 = (Car.BrakeCapacityN(EvalV) / FMath::Max(100.0, Car.Mass))
        * TourAI::FrenetLatticeCal::CbfBrakeCapacitySafetyScale;
    View.PeakBrakeDecelMps2 = FMath::Clamp(
        RawBrakeDecelMps2,
        TourAI::FrenetLatticeCal::CbfBrakeDecelMinMps2,
        TourAI::FrenetLatticeCal::CbfBrakeDecelMaxMps2);
    TourBrakePlanner::FBrakeEnvelope LatEnv = Car.BuildBrakeEnvelope();
    LatEnv.LateralUse = 1.0;
    LatEnv.DownforceUse = 1.0;
    View.PeakLatAccelMps2 = FMath::Clamp(
        TourBrakePlanner::LateralAccelG(LatEnv, EvalV, 1.0) * 9.81,
        TourAI::FrenetLatticeCal::CbfLatAccelMinMps2,
        TourAI::FrenetLatticeCal::CbfLatAccelMaxMps2);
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
        && (BrakePedal > 0.86 || (SpeedMps > 57.5 && FMath::Abs(CurrentLateralOffsetM) > 0.15));
    const double AdvisoryMaxRpmFraction = bThresholdHighSpeed6to5 ? 0.82 : 0.86;
    constexpr double AdvisoryTargetSpeedDropMps = 4.0;
    constexpr double AdvisoryMinSteadyBrakeS = 0.11;
    if (BrakePedal < AdvisoryMinBrakePedal || FMath::Abs(LatAccelMps2) > AdvisoryMaxLatAccelMps2) return 0;
    if (bHasDriven && SteadyBrakeTimeS < AdvisoryMinSteadyBrakeS) return 0;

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
    // The line and survey have one-to-one knots, but arc lengths differ.
    // On INDEX_NONE (e.g. cold reset near Suzuka's 60 deg Figure-8 crossover),
    // fall back to 3D Z-aware Project3D so we never snap to the wrong deck.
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
    const double FrontSlip = FilteredSteerRad - FrontVelAngle;
    const double Stress = FMath::Max(FMath::Abs(RearSlip), Slip * .82);

    // Gentle pace confidence trim when slip exceeds working window (no cliff collapse).
    // [Tuned] Max 14% trim and 1.8 s^-1 recovery avoids the old 30% understeer-brake spiral.
    constexpr double MaxConfidenceTrim = 0.14;
    const double Reserve = FMath::Clamp((Stress - Profile.SlipReserveStartRad) * 2.2, 0., MaxConfidenceTrim);
    Confidence = FMath::FInterpTo(Confidence, 1. - Reserve, SafeDt, Reserve > 1. - Confidence ? 4.0 : 1.8);

    // Unified 35 m Track-Centerline Lateral State & Direct C^2 Quintic Execution (Item 329 Wave 4):
    // Maintain a single continuous track-centerline lateral state CurrentTrackLateralM whenever
    // any rival is within 35 m (or an active maneuver / post-maneuver settle timer is running),
    // releasing back to pure zero-offset solo Line tracking ONLY when clear of traffic (> 45 m)
    // and settled within 0.08 m of HerePlanOffM. Clean-air solo laps never enter centerline mode
    // (0.000 s/lap solo impact), while pack transitions between C0 <-> C1/C2/C5/C7 NEVER re-seed
    // lateral error or drop steering curvature feedforward abruptly!
    const double MaxOffsetStep = LateralOffsetBlendRateMps * SafeDt;
    const bool bHasPlanSamples = (SharedPlan.Samples.Num() == Speed.Num());
    const bool bCommandingOffLineCorridor = ActiveRacecraft.bActive && ActiveRacecraft.bUseTrackCenterlineLat
        && bHasPlanSamples;
    const bool bWithinUnifiedEnterRange = ActiveRacecraft.bActive
        && (ActiveRacecraft.NearestRivalGapM <= LateralControlCalibration::UnifiedCenterlineEnterRangeM)
        && bHasPlanSamples;
    const bool bWithinUnifiedExitRange = ActiveRacecraft.bActive
        && (ActiveRacecraft.NearestRivalGapM <= LateralControlCalibration::UnifiedCenterlineExitRangeM)
        && bHasPlanSamples;
    UnifiedCenterlineHoldTimerS = FMath::Max(0.0, UnifiedCenterlineHoldTimerS - SafeDt);
    if (bCommandingOffLineCorridor || bWithinUnifiedEnterRange)
    {
        UnifiedCenterlineHoldTimerS = LateralControlCalibration::UnifiedCenterlineSettleHoldS;
    }
    const bool bKeepUnifiedFrameAlive = bCommandingOffLineCorridor
        || bWithinUnifiedExitRange
        || (ActiveRacecraft.bActive && UnifiedCenterlineHoldTimerS > 0.0);

    bool bCenterlineActive = false;
    bool bUnifiedAlignedOnC0 = false;
    bool bUnifiedReturningToC0 = false;
    bool bUseQuinticExec = false;
    double ActiveQuinticEvalDsM = 0.0;
    double ReturnTrackCurvFfInvM = 0.0;
    double ReturnTrackSlopeFf = 0.0;
    double DesiredCenterLatM = 0.;
    auto SamplePlanOffInterpM = [&](double AlongCm) -> double
    {
        const int32 NS = SharedPlan.Samples.Num();
        if (NS < 2 || Line.Length <= 0.) return 0.;
        const double WrappedCm = FMath::Fmod(FMath::Fmod(AlongCm, Line.Length) + Line.Length, Line.Length);
        const int32 Idx = FMath::Clamp(Algo::UpperBound(Line.Stations, WrappedCm) - 1, 0, NS - 1);
        const int32 Next = (Idx + 1) % NS;
        const double SegCm = Line.Stations[Idx + 1] - Line.Stations[Idx];
        const double Frac = (Next == 0 && WrappedCm == 0.) ? 1.
            : FMath::Clamp((WrappedCm - Line.Stations[Idx]) / FMath::Max(1., SegCm), 0., 1.);
        return FMath::Lerp(SharedPlan.Samples[Idx].LateralOffsetM, SharedPlan.Samples[Next].LateralOffsetM, Frac);
    };
    const bool bEnterUnifiedNow = !bTrackingCenterlineLat && (bCommandingOffLineCorridor || bWithinUnifiedEnterRange);
    const double HerePlanOffInterpM = (bHasPlanSamples && (bEnterUnifiedNow || bTrackingCenterlineLat))
        ? SamplePlanOffInterpM(Here.Along)
        : (bHasPlanSamples ? SharedPlan.Samples[Here.Edge].LateralOffsetM : 0.);
    auto ComputeHereSafeCenterBoundM = [&]() -> double
    {
        const double HereHalfWM = CenterHalfWidthsM.IsValidIndex(Here.Edge)
            ? CenterHalfWidthsM[Here.Edge] : (Line.HalfWidth * .01);
        const double HereAheadK = FMath::Max(
            FMath::Abs(SampleSignedCurvatureAhead(Here.Edge, 0.0)),
            FMath::Abs(SampleSignedCurvatureAhead(Here.Edge, 30.0)));
        const double HereCornerBlend = TourAI::SmoothStepRange(0.0035, 0.0095, HereAheadK);
        const double HereHairpinBlend = TourAI::SmoothStepRange(
            LateralControlCalibration::HairpinCurvatureThresholdInvM,
            LateralControlCalibration::HairpinCurvatureThresholdInvM + 0.010, HereAheadK);
        const double HereBaseMarginM = FMath::Lerp(
            LateralControlCalibration::StraightRacecraftEdgeMarginM,
            LateralControlCalibration::CornerRacecraftEdgeMarginM, HereCornerBlend);
        const double HereRacecraftMarginM = FMath::Lerp(
            HereBaseMarginM, LateralControlCalibration::HairpinRacecraftEdgeMarginM, HereHairpinBlend);
        return TourAI::FTourAISpatialField::ComputeLegalSafeHalfWidthM(
            HereHalfWM, Car.HalfWidth, HereRacecraftMarginM);
    };

    const double StepDsExecM = FMath::Max(0.10, FMath::Max(5.0, V) * SafeDt);
    const double PlanRateDiffStepM = LateralControlCalibration::CenterlinePlanFiniteDiffStepM;
    const double HerePlanSlopeMPerM = (bHasPlanSamples && (bEnterUnifiedNow || bTrackingCenterlineLat))
        ? ((SamplePlanOffInterpM(Here.Along + PlanRateDiffStepM * 100.0)
            - SamplePlanOffInterpM(Here.Along - PlanRateDiffStepM * 100.0)) / (2.0 * PlanRateDiffStepM))
        : 0.0;
    const double HerePlanOffRateMps = HerePlanSlopeMPerM * V;
    if (bEnterUnifiedNow)
    {
        const double HereSafeCenterBound = ComputeHereSafeCenterBoundM();
        const double ActualCenterLatNow = HerePlanOffInterpM + (((Position - Here.Point) | Right(Here.Tangent)) * .01);
        if (bCommandingOffLineCorridor)
        {
            CurrentTrackLateralM = FMath::Clamp(ActualCenterLatNow, -HereSafeCenterBound, HereSafeCenterBound);
            ReturnDevM = 0.0;
            ReturnDevRateMps = 0.0;
            bReturnDevInitialized = false;
        }
        else
        {
            // Entering unified 35 m frame on C0: if already aligned on the planned racing line
            // (|ActualOff| <= UnifiedCenterlineReleaseErrM), lock ReturnDevM = 0 for strictly 0.000 m
            // phase lag across rapid S-bends; if offset (e.g. standing-start grid), seed ReturnDevM
            // smoothly from actual position so we never snap sideways into adjacent grid columns!
            const double ActualOffNowM = ((Position - Here.Point) | Right(Here.Tangent)) * .01;
            const double SeedBound = FMath::Max(HereSafeCenterBound, FMath::Abs(HerePlanOffInterpM));
            if (FMath::Abs(ActualOffNowM) <= LateralControlCalibration::UnifiedCenterlineReleaseErrM)
            {
                CurrentTrackLateralM = HerePlanOffInterpM;
                ReturnDevM = 0.0;
            }
            else
            {
                CurrentTrackLateralM = FMath::Clamp(HerePlanOffInterpM + ActualOffNowM, -SeedBound, SeedBound);
                ReturnDevM = CurrentTrackLateralM - HerePlanOffInterpM;
            }
            ReturnDevRateMps = 0.0;
            bReturnDevInitialized = true;
        }
        bTrackingCenterlineLat = true;
        PrevHerePlanOffM = HerePlanOffInterpM;
        bHasPrevHerePlanOff = true;
        LastActiveQuinticSlope = 0.0;
        LastActiveQuinticCurvInvM = 0.0;
        bHasActiveExecQuintic = false;
        bActiveExecQuinticIsReturn = false;
    }

    if (bCommandingOffLineCorridor)
    {
        const double HerePlanOffM = HerePlanOffInterpM;
        const double HereSafeCenterBound = ComputeHereSafeCenterBoundM();
        bCenterlineActive = true;
        bReturnDevInitialized = false;
        DesiredCenterLatM = FMath::Clamp(ActiveRacecraft.TargetTrackLateralM, -HereSafeCenterBound, HereSafeCenterBound);
        if (ActiveRacecraft.bHasQuinticPoly && ActiveRacecraft.QuinticPoly.LengthM >= 5.0)
        {
            bUseQuinticExec = true;
            // Persistent C^2 quintic reference trajectory (Item 329 Wave 4 Pass 2):
            // Solve ONCE per target transition and advance arc-distance cursor ActiveExecQuinticProgressM
            // monotonically along the SAME polynomial (eliminates fixed-L receding-horizon L^2 oscillation!).
            const bool bUrgentSideBySide = (LateralOffsetBlendRateMps >= 3.8);
            const double DeltaLatExec = FMath::Abs(DesiredCenterLatM - CurrentTrackLateralM);
            const bool bNeedSolve = !bHasActiveExecQuintic || bActiveExecQuinticIsReturn
                || (FMath::Abs(DesiredCenterLatM - ActiveExecQuinticTargetLatM) > LateralControlCalibration::QuinticResolveTargetTolM)
                || (ActiveExecQuinticProgressM >= ActiveExecQuinticPoly.LengthM && DeltaLatExec > 0.06);
            if (bNeedSolve)
            {
                const double SafeSpdExec = FMath::Max(5.0, V);
                const double RateMatchedLenM = LateralControlCalibration::QuinticPeakSlopeFactor
                    * DeltaLatExec * SafeSpdExec / FMath::Max(0.5, LateralOffsetBlendRateMps);
                const double MinExecPolyLenM = bUrgentSideBySide ? 8.0 : 18.0;
                const double ExecPolyLenM = FMath::Clamp(
                    FMath::Max(RateMatchedLenM, FMath::Min(ActiveRacecraft.QuinticPoly.LengthM, MinExecPolyLenM)),
                    8.0, 70.0);
                const double InitSlope = FMath::Clamp(
                    LastActiveQuinticSlope,
                    -LateralControlCalibration::QuinticMaxInitSlope,
                    LateralControlCalibration::QuinticMaxInitSlope);
                const double InitCurv = FMath::Clamp(
                    LastActiveQuinticCurvInvM * LateralControlCalibration::QuinticResolveCurvDamp,
                    -LateralControlCalibration::QuinticMaxInitCurvInvM,
                    LateralControlCalibration::QuinticMaxInitCurvInvM);
                ActiveExecQuinticPoly = TourAI::FQuinticLateralPoly::Solve(
                    CurrentTrackLateralM, InitSlope, InitCurv, DesiredCenterLatM, 0.0, ExecPolyLenM);
                ActiveExecQuinticProgressM = 0.0;
                ActiveExecQuinticTargetLatM = DesiredCenterLatM;
                bHasActiveExecQuintic = true;
                bActiveExecQuinticIsReturn = false;
            }
            ActiveExecQuinticProgressM = FMath::Min(
                ActiveExecQuinticPoly.LengthM, ActiveExecQuinticProgressM + StepDsExecM);
            ActiveQuinticEvalDsM = ActiveExecQuinticProgressM;
            const double QNextLatM = ActiveExecQuinticPoly.EvalPos(ActiveQuinticEvalDsM);
            const double QStepM = FMath::Clamp(QNextLatM - CurrentTrackLateralM, -MaxOffsetStep, MaxOffsetStep);
            const double MinConvergeFrac = bUrgentSideBySide ? 0.98 : 0.45;
            const double MinConvergeStepM = (DeltaLatExec > 0.05 && ActiveExecQuinticProgressM < ActiveExecQuinticPoly.LengthM * 0.25)
                ? FMath::Sign(DesiredCenterLatM - CurrentTrackLateralM) * FMath::Min(DeltaLatExec, MaxOffsetStep * MinConvergeFrac)
                : 0.0;
            const double ChosenStepM = (FMath::Abs(QStepM) >= FMath::Abs(MinConvergeStepM)) ? QStepM : MinConvergeStepM;
            CurrentTrackLateralM = FMath::Clamp(CurrentTrackLateralM + ChosenStepM, -HereSafeCenterBound, HereSafeCenterBound);
            LastActiveQuinticSlope = FMath::Clamp(
                ActiveExecQuinticPoly.EvalSlope(ActiveQuinticEvalDsM),
                -LateralControlCalibration::QuinticMaxSlopeFeedforward,
                LateralControlCalibration::QuinticMaxSlopeFeedforward);
            LastActiveQuinticCurvInvM = FMath::Clamp(
                ActiveExecQuinticPoly.EvalCurv(ActiveQuinticEvalDsM),
                -LateralControlCalibration::QuinticMaxCurvFeedforwardInvM,
                LateralControlCalibration::QuinticMaxCurvFeedforwardInvM);
        }
        else
        {
            CurrentTrackLateralM += FMath::Clamp(DesiredCenterLatM - CurrentTrackLateralM, -MaxOffsetStep, MaxOffsetStep);
            LastActiveQuinticSlope = 0.0;
            LastActiveQuinticCurvInvM = 0.0;
            bHasActiveExecQuintic = false;
        }
        CurrentLateralOffsetM = CurrentTrackLateralM - HerePlanOffM;
        PrevHerePlanOffM = HerePlanOffM;
        bHasPrevHerePlanOff = true;
    }
    else if (bTrackingCenterlineLat && bHasPlanSamples)
    {
        const double HerePlanOffM = HerePlanOffInterpM;
        const double HereHalfWM = CenterHalfWidthsM.IsValidIndex(Here.Edge)
            ? CenterHalfWidthsM[Here.Edge] : (Line.HalfWidth * .01);
        const double SafeReturnBound = FMath::Max(1.0,
            HereHalfWM - Car.HalfWidth - LateralControlCalibration::FreeAirSteerGuardInwardMarginM);
        const double HereSafeCenterBound = ComputeHereSafeCenterBoundM();
        const double ActualOffFromLineM = ((Position - Here.Point) | Right(Here.Tangent)) * .01;

        if (FMath::Abs(TargetLateralOffsetM) < 0.05)
        {
            // Deviation-Frame Critically-Damped Return Tracker (Item 329 Wave 4B):
            // Track e(t) = n(t) - n_plan(s(t)) with e_ddot = -w^2*e - 2*w*e_dot and
            // n_cmd = clamp(n_plan(s(t)) + e(t), -W_safe, +W_safe).
            // - On pure C0 (e == 0, e_dot == 0): CurrentTrackLateralM = HerePlanOffInterpM directly
            //   every tick -> strictly 0.000 m phase lag through Eau Rouge / Maggotts / Becketts / Spoon!
            // - On maneuver exit (!bReturnDevInitialized): seamlessly initialized from
            //   (CurrentTrackLateralM - HerePlanOffInterpM, ExitingCenterVelMps - HerePlanOffRateMps)
            //   so position and velocity remain C^1/C^2 continuous with zero stale shove-off!
            bHasActiveExecQuintic = false;
            bActiveExecQuinticIsReturn = false;
            const double SafeVRet = FMath::Max(6.0, V);
            if (!bReturnDevInitialized)
            {
                ReturnDevM = CurrentTrackLateralM - HerePlanOffM;
                const double ExitingCenterVelMps = FMath::Clamp(
                    LastActiveQuinticSlope * SafeVRet,
                    -LateralOffsetBlendRateMps, LateralOffsetBlendRateMps);
                ReturnDevRateMps = FMath::Clamp(
                    ExitingCenterVelMps - HerePlanOffRateMps,
                    -LateralOffsetBlendRateMps, LateralOffsetBlendRateMps);
                bReturnDevInitialized = true;
            }

            const double ReleaseThreshM = bKeepUnifiedFrameAlive
                ? LateralControlCalibration::UnifiedCenterlineReleaseErrM
                : LateralControlCalibration::CenterlineReturnBridgeThreshM;
            const bool bCrossedOntoPlan = (FMath::Abs(ReturnDevM) > 1.e-6)
                && (ReturnDevM * ActualOffFromLineM <= 0.0)
                && (FMath::Abs(ActualOffFromLineM) <= 0.65);

            if (FMath::Abs(ReturnDevM) <= ReleaseThreshM || bCrossedOntoPlan)
            {
                ReturnDevM = 0.0;
                ReturnDevRateMps = 0.0;
                CurrentTrackLateralM = HerePlanOffM;
                CurrentLateralOffsetM = 0.0;
                LastActiveQuinticSlope = 0.0;
                LastActiveQuinticCurvInvM = 0.0;
                if (bKeepUnifiedFrameAlive)
                {
                    bCenterlineActive = true;
                    bUnifiedAlignedOnC0 = true;
                }
                else
                {
                    bTrackingCenterlineLat = false;
                    bReturnDevInitialized = false;
                }
            }
            else
            {
                // When the planned racing line sweeps TOWARD our current centerline position
                // (ReturnDevM * DeltaPlanOffM > 0, e.g. Spa La Source Item 250 P1C or Suzuka T1 launch),
                // absorb that approach into ReturnDevM rather than dragging the car sideways away from
                // its own lane (zero shove into adjacent cars and zero return-bridge overshoot!).
                if (bHasPrevHerePlanOff)
                {
                    const double DeltaPlanOffM = HerePlanOffM - PrevHerePlanOffM;
                    if (ReturnDevM * DeltaPlanOffM > 0.0)
                    {
                        const double AbsorbedDevM = ReturnDevM - DeltaPlanOffM;
                        ReturnDevM = (AbsorbedDevM * ReturnDevM <= 0.0) ? 0.0 : AbsorbedDevM;
                    }
                }
                // If the vehicle is physically already closer to the racing line on the same side,
                // contract ReturnDevM inward so we never hold stale artificial offset.
                if (FMath::Abs(ActualOffFromLineM) < FMath::Abs(ReturnDevM)
                    && (ActualOffFromLineM * ReturnDevM > 0.0))
                {
                    ReturnDevM = ActualOffFromLineM;
                }

                // Critically-damped (zeta = 1.0) deviation dynamics: e_ddot = -w^2 * e - 2 * w * e_dot.
                const double Omega = LateralControlCalibration::CenterlineReturnOmegaPerS;
                const double AccDev = FMath::Clamp(
                    -(Omega * Omega) * ReturnDevM - 2.0 * Omega * ReturnDevRateMps,
                    -LateralControlCalibration::CenterlineReturnMaxAccelMps2,
                    LateralControlCalibration::CenterlineReturnMaxAccelMps2);
                ReturnDevRateMps = FMath::Clamp(
                    ReturnDevRateMps + AccDev * SafeDt,
                    -LateralOffsetBlendRateMps, LateralOffsetBlendRateMps);

                const double PrevDevM = ReturnDevM;
                const double DampedStepM = FMath::Clamp(ReturnDevRateMps * SafeDt, -MaxOffsetStep, MaxOffsetStep);
                const double MinContractStepM = -FMath::Sign(PrevDevM)
                    * FMath::Min(FMath::Abs(PrevDevM), MaxOffsetStep * 0.65);
                const double ChosenDevStepM = (DampedStepM * PrevDevM < 0.0 && FMath::Abs(DampedStepM) >= FMath::Abs(MinContractStepM))
                    ? DampedStepM : MinContractStepM;
                double NextDevM = PrevDevM + ChosenDevStepM;

                // Enforce track-edge clamp on n_cmd = clamp(n_plan(s) + e(t), -W_safe, +W_safe)
                // and back-clamp e(t) so corner swings can never shove a returning car off-track!
                const double CmdBoundM = FMath::Max(HereSafeCenterBound, FMath::Abs(HerePlanOffM));
                const double CmdCenterLatM = FMath::Clamp(HerePlanOffM + NextDevM, -CmdBoundM, CmdBoundM);
                NextDevM = CmdCenterLatM - HerePlanOffM;
                DesiredCenterLatM = HerePlanOffM;

                if ((PrevDevM * NextDevM <= 0.0) || (FMath::Abs(NextDevM) <= ReleaseThreshM))
                {
                    ReturnDevM = 0.0;
                    ReturnDevRateMps = 0.0;
                    CurrentTrackLateralM = HerePlanOffM;
                    CurrentLateralOffsetM = 0.0;
                    LastActiveQuinticSlope = 0.0;
                    LastActiveQuinticCurvInvM = 0.0;
                    if (bKeepUnifiedFrameAlive)
                    {
                        bCenterlineActive = true;
                        bUnifiedAlignedOnC0 = true;
                    }
                    else
                    {
                        bTrackingCenterlineLat = false;
                        bReturnDevInitialized = false;
                    }
                }
                else
                {
                    ReturnDevM = NextDevM;
                    CurrentTrackLateralM = CmdCenterLatM;
                    CurrentLateralOffsetM = ReturnDevM;
                    ReturnTrackSlopeFf = FMath::Clamp(ReturnDevRateMps / SafeVRet,
                        -LateralControlCalibration::QuinticMaxSlopeFeedforward,
                        LateralControlCalibration::QuinticMaxSlopeFeedforward);
                    ReturnTrackCurvFfInvM = FMath::Clamp(AccDev / (SafeVRet * SafeVRet),
                        -LateralControlCalibration::QuinticMaxCurvFeedforwardInvM,
                        LateralControlCalibration::QuinticMaxCurvFeedforwardInvM);
                    LastActiveQuinticSlope = FMath::Clamp(
                        (HerePlanOffRateMps + ReturnDevRateMps) / SafeVRet,
                        -LateralControlCalibration::QuinticMaxSlopeFeedforward,
                        LateralControlCalibration::QuinticMaxSlopeFeedforward);
                    LastActiveQuinticCurvInvM = ReturnTrackCurvFfInvM;
                    bCenterlineActive = true;
                    bUnifiedReturningToC0 = true;
                }
            }
            PrevHerePlanOffM = HerePlanOffM;
            bHasPrevHerePlanOff = true;
        }
        else
        {
            const double ClampedNow = FMath::Clamp(CurrentTrackLateralM, -SafeReturnBound, SafeReturnBound);
            CurrentLateralOffsetM = ClampedNow - HerePlanOffM;
            CurrentLateralOffsetM += FMath::Clamp(TargetLateralOffsetM - CurrentLateralOffsetM, -MaxOffsetStep, MaxOffsetStep);
            CurrentTrackLateralM = FMath::Clamp(HerePlanOffM + CurrentLateralOffsetM, -SafeReturnBound, SafeReturnBound);
            LastActiveQuinticSlope = 0.0;
            LastActiveQuinticCurvInvM = 0.0;
            bHasActiveExecQuintic = false;
            bActiveExecQuinticIsReturn = false;
            ReturnDevM = 0.0;
            ReturnDevRateMps = 0.0;
            bReturnDevInitialized = false;
            PrevHerePlanOffM = HerePlanOffM;
            bHasPrevHerePlanOff = true;
            if (!bKeepUnifiedFrameAlive)
            {
                bTrackingCenterlineLat = false;
            }
        }
    }
    else
    {
        // Pure clean-air solo / distant relative-offset path (0.000 s/lap solo impact).
        bHasActiveExecQuintic = false;
        bActiveExecQuinticIsReturn = false;
        ReturnDevM = 0.0;
        ReturnDevRateMps = 0.0;
        bReturnDevInitialized = false;
        if (!bHasDriven && ActiveRacecraft.bActive)
        {
            const double ActualOffFromLineM = ((Position - Here.Point) | Right(Here.Tangent)) * .01;
            CurrentLateralOffsetM = FMath::Clamp(ActualOffFromLineM, -10.5, 10.5);
        }
        if (FMath::Abs(TargetLateralOffsetM) < 0.05 && FMath::Abs(CurrentLateralOffsetM) > 0.25)
        {
            const double ActualOffFromLineM = ((Position - Here.Point) | Right(Here.Tangent)) * .01;
            if (CurrentLateralOffsetM * ActualOffFromLineM <= 0.0)
            {
                CurrentLateralOffsetM = 0.0;
            }
            else if (FMath::Abs(ActualOffFromLineM) < FMath::Abs(CurrentLateralOffsetM))
            {
                CurrentLateralOffsetM = ActualOffFromLineM;
            }
        }
        CurrentLateralOffsetM += FMath::Clamp(TargetLateralOffsetM - CurrentLateralOffsetM, -MaxOffsetStep, MaxOffsetStep);
        LastActiveQuinticSlope = 0.0;
        LastActiveQuinticCurvInvM = 0.0;
    }
    const double StationM = Here.Along * .01;
    TotalDistanceM += V * SafeDt;
    const double WanderM = Profile.LineJitterAmplitudeM > 0.
        ? (Profile.LineJitterAmplitudeM * FMath::Sin(2. * UE_DOUBLE_PI * StationM / 470.))
        : 0.;

    // Standing-start launch stabilization (solo & grid): smoothly ramp steering aggressiveness
    // over the first 95 m from rest so 1st-gear full-throttle launches ease smoothly onto a
    // white-line-hugging far-edge racing line without overshooting onto the left grass.
    const double LaunchCalm = (TotalDistanceM < LateralControlCalibration::LaunchCalmEndDistanceM && V < 48.0)
        ? FMath::SmoothStep(LateralControlCalibration::LaunchCalmStartDistanceM,
            LateralControlCalibration::LaunchCalmEndDistanceM, TotalDistanceM)
        : 1.0;

    // Rear-axle pursuit with difficulty-tuned preview horizon.
    const double LookM = FMath::Clamp(
        V * Profile.LookaheadTimeS * (.90 + .30 * (1. - Confidence)),
        FMath::Lerp(LateralControlCalibration::LaunchMinLookaheadM, Profile.MinLookaheadM, LaunchCalm),
        Profile.MaxLookaheadM);
    const double LookAlongCm = Here.Along + LookM * 100.;
    const FVector2D LookPoint = Line.At(LookAlongCm);
    const FVector2D LookTangent = (Line.At(LookAlongCm + 200.) - Line.At(LookAlongCm - 200.)).GetSafeNormal();

    // Clamp active racecraft lateral offset (never clamp free-air optimal line via tiny WanderM!).
    // Pressure-gated recoverable apex-wide drift ONLY applies when NOT side-by-side (bCenterlineActive == false)
    // and passes through the exact same legal asphalt clamp & edge guardrail (0 wall / contact risk!).
    const double MistakeWideM = (!bCommandingOffLineCorridor && FMath::Abs(ActiveRacecraft.MistakeApexWideOffsetM) > 1.e-4)
        ? FMath::Clamp(ActiveRacecraft.MistakeApexWideOffsetM,
            -LateralControlCalibration::PressureMistakeMaxWideOffsetM,
            LateralControlCalibration::PressureMistakeMaxWideOffsetM)
        : 0.0;
    double AppliedOffsetM = CurrentLateralOffsetM + WanderM + MistakeWideM;
    if (!bUnifiedAlignedOnC0 && (bCenterlineActive || FMath::Abs(CurrentLateralOffsetM + MistakeWideM) > 0.05) && bHasPlanSamples)
    {
        const int32 N = Speed.Num();
        const int32 LookIdx = FMath::Clamp(Line.SampleIndex(LookAlongCm), 0, N - 1);
        const double PlanOff = bCenterlineActive
            ? SamplePlanOffInterpM(LookAlongCm)
            : SharedPlan.Samples[LookIdx].LateralOffsetM;
        const double HalfW = CenterHalfWidthsM.IsValidIndex(LookIdx) ? CenterHalfWidthsM[LookIdx] : (Line.HalfWidth * .01);
        if (bCenterlineActive)
        {
            const double LookK = FMath::Abs(SampleSignedCurvatureAhead(LookIdx, 10.0));
            const double CornerBlend = TourAI::SmoothStepRange(0.0035, 0.0095, LookK);
            const double HairpinBlend = TourAI::SmoothStepRange(
                LateralControlCalibration::HairpinCurvatureThresholdInvM,
                LateralControlCalibration::HairpinCurvatureThresholdInvM + 0.010, LookK);
            const double SweeperBlend = TourAI::SmoothStepRange(52.0, 62.0, V)
                * TourAI::SmoothStepRange(0.0025, 0.0055, LookK);
            const double CornerBaseMarginM = FMath::Lerp(
                LateralControlCalibration::StraightRacecraftEdgeMarginM,
                LateralControlCalibration::CornerRacecraftEdgeMarginM, CornerBlend);
            const double HairpinMarginM = FMath::Lerp(
                CornerBaseMarginM, LateralControlCalibration::HairpinRacecraftEdgeMarginM, HairpinBlend);
            const double LookRacecraftMarginM = FMath::Max(HairpinMarginM,
                FMath::Lerp(CornerBaseMarginM, LateralControlCalibration::HighSpeedSweeperRelativeEdgeMarginM, SweeperBlend));
            const double LookSafeBound = TourAI::FTourAISpatialField::ComputeLegalSafeHalfWidthM(
                HalfW, Car.HalfWidth, LookRacecraftMarginM);
            if (bUnifiedReturningToC0)
            {
                // Closed-form critically-damped deviation lookahead e(t_look) = (e0 + (e_dot0 + w*e0)*t)*exp(-w*t).
                // When releasing back to solo racing line (!bKeepUnifiedFrameAlive) while PlanOff sweeps toward
                // our centerline lane (e.g. Spa La Source Item 250 P1C bridge), hold CurrentTrackLateralM so
                // overshoot stays <= 0.15 m; inside close packs (bKeepUnifiedFrameAlive), all cars share the
                // exact PlanOff + ELookM lookahead frame with zero column divergence or corner lag!
                const double Omega = LateralControlCalibration::CenterlineReturnOmegaPerS;
                const double TLookS = FMath::Clamp(LookM / FMath::Max(6.0, V), 0.05, LateralControlCalibration::CenterlineReturnLookMaxS);
                const double ExpW = FMath::Exp(-Omega * TLookS);
                double ELookM = (ReturnDevM + (ReturnDevRateMps + Omega * ReturnDevM) * TLookS) * ExpW;
                if (ELookM * ReturnDevM <= 0.0) ELookM = 0.0;
                else if (FMath::Abs(ELookM) > FMath::Abs(ReturnDevM)) ELookM = ReturnDevM;
                const double PlanSwingToLookM = PlanOff - HerePlanOffInterpM;
                double TargetLookCenterLatM = PlanOff + ELookM;
                if (!bKeepUnifiedFrameAlive && (ReturnDevM * PlanSwingToLookM > 0.0))
                {
                    TargetLookCenterLatM = CurrentTrackLateralM;
                }
                else if (ReturnDevM * PlanSwingToLookM > 0.0)
                {
                    const double RemainingGapAtLookM = ReturnDevM - PlanSwingToLookM;
                    if (RemainingGapAtLookM * ReturnDevM <= 0.0)
                    {
                        TargetLookCenterLatM = PlanOff;
                    }
                    else
                    {
                        const double ClampedELook = FMath::Sign(ReturnDevM)
                            * FMath::Min(FMath::Abs(ELookM), FMath::Abs(RemainingGapAtLookM));
                        TargetLookCenterLatM = PlanOff + ClampedELook;
                    }
                }
                const double LookClampBound = FMath::Max(LookSafeBound, FMath::Abs(PlanOff));
                const double ClampedLookCenterLat = FMath::Clamp(TargetLookCenterLatM + WanderM, -LookClampBound, LookClampBound);
                AppliedOffsetM = ClampedLookCenterLat - PlanOff;
            }
            else if (bCommandingOffLineCorridor && bUseQuinticExec)
            {
                // Gentle short-horizon C^2 quintic aim preview beyond ActiveQuinticEvalDsM:
                // smoothly leads turn-in without jumping 32 m ahead past the transition on standing starts!
                const double PreviewDsM = FMath::Min(
                    LookM * LateralControlCalibration::QuinticAimPreviewFrac,
                    LateralControlCalibration::QuinticAimPreviewCapM);
                const double AimCenterLatM = ActiveExecQuinticPoly.EvalPos(ActiveQuinticEvalDsM + PreviewDsM);
                const double ClampedLookCenterLat = FMath::Clamp(AimCenterLatM + WanderM, -LookSafeBound, LookSafeBound);
                AppliedOffsetM = ClampedLookCenterLat - PlanOff;
            }
            else
            {
                const double ClampedLookCenterLat = FMath::Clamp(CurrentTrackLateralM + WanderM, -LookSafeBound, LookSafeBound);
                AppliedOffsetM = ClampedLookCenterLat - PlanOff;
            }
        }
        else
        {
            const double LookK = FMath::Abs(SampleSignedCurvatureAhead(LookIdx, 10.0));
            const double HairpinBlend = TourAI::SmoothStepRange(
                LateralControlCalibration::HairpinCurvatureThresholdInvM,
                LateralControlCalibration::HairpinCurvatureThresholdInvM + 0.010, LookK);
            const double BaseRelMarginM = (V > 55.0 && LookK > 0.0025)
                ? LateralControlCalibration::HighSpeedSweeperRelativeEdgeMarginM
                : LateralControlCalibration::RelativeRacecraftEdgeMarginM;
            const double RelEdgeMarginM = FMath::Max(BaseRelMarginM,
                FMath::Lerp(BaseRelMarginM, LateralControlCalibration::HairpinRacecraftEdgeMarginM, HairpinBlend));
            AppliedOffsetM = TourAI::FTourAITrajectorySolver::ClampRacecraftOffsetToLegalAsphalt(
                PlanOff, AppliedOffsetM, HalfW, Car.HalfWidth, RelEdgeMarginM);
            const double HerePlanOff = SharedPlan.Samples[Here.Edge].LateralOffsetM;
            const double HereHalfW = CenterHalfWidthsM.IsValidIndex(Here.Edge) ? CenterHalfWidthsM[Here.Edge] : (Line.HalfWidth * .01);
            const double BaseEdgeCap = FMath::Max(1.0, HereHalfW - Car.HalfWidth - RelEdgeMarginM);
            const double HereEdgeCap = FMath::Max(BaseEdgeCap, FMath::Abs(HerePlanOff));
            const double HereClamped = FMath::Clamp(HerePlanOff + AppliedOffsetM, -HereEdgeCap, HereEdgeCap);
            AppliedOffsetM = HereClamped - HerePlanOff;
        }
    }
    // AI 4.0 Wave 2 — Non-Bypassable Hard Track-Boundary & Inner-Kerb-Lip CBF Filter:
    // Replaces reactive-only steering/throttle edge guardrails with exact stopping-distance
    // Control Barrier Function h_track(n, n_dot) = (W_half - W_car/2 - m) - |n| - max(0, sgn(n)*n_dot)^2 / (2*a_y_avail).
    // - Strictly zero intervention on clean solo racing lines (h_track > 0 -> 0.000 s/lap impact).
    // - Arrests outward drift/spin BEFORE crossing white line (eliminates Suzuka T6 +1.351 m washout).
    // - Gently arrests tight-apex inner kerb-lip overshoot (eliminates Silverstone Vale single-frame loss=1).
    double GuardFfFade = 0.0;
    double CbfThrottleScale = 1.0;
    double CbfBrakeFloor = 0.0;
    if (SharedPlan.Samples.Num() == Speed.Num())
    {
        const int32 N = Speed.Num();
        const int32 LookIdx = FMath::Clamp(Line.SampleIndex(LookAlongCm), 0, N - 1);
        const double HerePlanOffM = SharedPlan.Samples[Here.Edge].LateralOffsetM;
        const double LookPlanOffM = SharedPlan.Samples[LookIdx].LateralOffsetM;
        const double HereCenterHalfW = CenterHalfWidthsM.IsValidIndex(Here.Edge)
            ? CenterHalfWidthsM[Here.Edge] : (Line.HalfWidth * .01);
        const double LookCenterHalfW = CenterHalfWidthsM.IsValidIndex(LookIdx)
            ? CenterHalfWidthsM[LookIdx] : (Line.HalfWidth * .01);
        const double CurCenterLatM = HerePlanOffM + (((Position - Here.Point) | Right(Here.Tangent)) * .01);
        const double CenterLatVelMps = Velocity | Right(Here.Tangent);
        // Only apply the extra RacecraftSteerGuardInwardMarginM when actively pushing FURTHER outward than
        // the legal TUMFTM racing line itself, and never tighten the CBF margin past the racing line's own
        // white-line clearance (prevents false +2 m outward yanks on Maggotts/Becketts/Degner inside apexes!).
        const bool bOnPlanSide = (CurCenterLatM * HerePlanOffM > 0.0);
        const double PlanEdgeClearanceM = FMath::Max(
            LateralControlCalibration::FreeAirSteerGuardInwardMarginM,
            (HereCenterHalfW - Car.HalfWidth) - FMath::Abs(HerePlanOffM));
        const bool bRacecraftGuard = bCommandingOffLineCorridor
            && (!bOnPlanSide || (FMath::Abs(CurCenterLatM) > FMath::Abs(HerePlanOffM) + 0.15));
        const double RawGuardMarginM = bRacecraftGuard
            ? LateralControlCalibration::RacecraftSteerGuardInwardMarginM
            : LateralControlCalibration::FreeAirSteerGuardInwardMarginM;
        const double GuardInwardMarginM = bOnPlanSide
            ? FMath::Min(RawGuardMarginM, PlanEdgeClearanceM)
            : RawGuardMarginM;
        const double LookGuardLimitM = FMath::Max(1.0, LookCenterHalfW - Car.HalfWidth - GuardInwardMarginM);

        TourAI::FCbfDriveFilterInput CbfDriveIn;
        CbfDriveIn.CurCenterLatM = CurCenterLatM;
        CbfDriveIn.LatVelMps = CenterLatVelMps;
        CbfDriveIn.SpeedMps = V;
        CbfDriveIn.TrackHalfWidthM = HereCenterHalfW;
        CbfDriveIn.CarHalfWidthM = Car.HalfWidth;
        CbfDriveIn.LocalSignedCurvInvM = SampleSignedCurvatureAhead(Here.Edge, 0.0);
        CbfDriveIn.PeakLatAccelMps2 = FMath::Max(8.0, Car.Grip * 9.81);
        CbfDriveIn.PeakBrakeAccelMps2 = FMath::Max(8.0, Car.BrakeCapacityN(FMath::Max(10.0, V)) / FMath::Max(100.0, Car.Mass));
        CbfDriveIn.CurrentLatAccelMps2 = FilteredLatAccelMps2;
        CbfDriveIn.InwardEdgeMarginM = GuardInwardMarginM;
        CbfDriveIn.bRacecraftOffLine = bRacecraftGuard;
        CbfDriveIn.bMistakeWideActive = (FMath::Abs(MistakeWideM) > 1.e-4);

        const TourAI::FCbfDriveFilterOutput CbfDriveOut = TourAI::FTourAISafetyCBF::FilterDriveExecution(CbfDriveIn);
        if (CbfDriveOut.bEdgeCbfTriggered || CbfDriveOut.bKerbLipCbfTriggered)
        {
            const double PulledLookCenterLat = LookPlanOffM + AppliedOffsetM + CbfDriveOut.InwardAimPullM;
            const double ClampLim = CbfDriveOut.bEdgeCbfTriggered
                ? LookGuardLimitM : FMath::Max(1.0, LookCenterHalfW - Car.HalfWidth - TourAI::FrenetLatticeCal::KerbLipCbfMarginM);
            AppliedOffsetM = FMath::Clamp(PulledLookCenterLat, -ClampLim, ClampLim) - LookPlanOffM;
            GuardFfFade = CbfDriveOut.SteerFeedforwardFade;
        }
        CbfThrottleScale = CbfDriveOut.ThrottleScale;
        CbfBrakeFloor = CbfDriveOut.CbfBrakeFloor;
    }

    const FVector2D TargetPoint = LookPoint + Right(LookTangent) * (AppliedOffsetM * 100.);
    const FVector2D Delta = TargetPoint - Position + Forward * Rear;
    const double KPursuit = 200. * FVector2D::CrossProduct(Forward, Delta) / FMath::Max(1., Delta.SizeSquared());

    // Explicit preview curvature feedforward + physical understeer gradient compensation (AI 2.0-B):
    // Compensates real front/rear slip-angle delta (GT3 ~3.0 deg at 1.5 g -> 0.0026 rad/(m/s^2))
    // so the car hits solved TUMFTM apexes cleanly without washing 2.5 m wide into understeer trim.
    const double FfPreviewM = FMath::Clamp(V * 0.14, 3.0, 10.0);
    const double KNow = SampleSignedCurvatureAhead(Here.Edge, 0.0);
    const double KMid = SampleSignedCurvatureAhead(Here.Edge, FfPreviewM * 0.5);
    const double KFar = SampleSignedCurvatureAhead(Here.Edge, FfPreviewM);
    double KPreview = 0.25 * KNow + 0.50 * KMid + 0.25 * KFar;
    double CenterlinePlanSlopeAtHere = 0.0;
    if (bCommandingOffLineCorridor && bHasPlanSamples)
    {
        // On near-straight sections (|KPreview| <= 0.0020, faded smoothly to 0 by 0.0045), recover
        // true track-centerline curvature and tangent slope so sweeping racing-line offsets on
        // straights (e.g. Spa S/F -0.77 -> -5.98 m, Silverstone Wellington/Hangar) never inject
        // phantom curvature feedforward or heading error, without distorting real corners/hairpins.
        const double StraightCompWeight = 1.0 - TourAI::SmoothStepRange(
            LateralControlCalibration::CenterlineStraightCompFadeStartInvM,
            LateralControlCalibration::CenterlineStraightCompFadeEndInvM,
            FMath::Abs(KPreview));
        if (StraightCompWeight > 1.e-4)
        {
            const double DiffStepM = LateralControlCalibration::CenterlinePlanFiniteDiffStepM;
            const double PlanOffPlusM = SamplePlanOffInterpM(Here.Along + DiffStepM * 100.0);
            const double PlanOffMinusM = SamplePlanOffInterpM(Here.Along - DiffStepM * 100.0);
            CenterlinePlanSlopeAtHere = StraightCompWeight * ((PlanOffPlusM - PlanOffMinusM) / (2.0 * DiffStepM));
            const double PlanCurvAtHere = FMath::Clamp(
                (PlanOffPlusM - 2.0 * HerePlanOffInterpM + PlanOffMinusM) / (DiffStepM * DiffStepM),
                -LateralControlCalibration::CenterlinePlanCurvClampInvM,
                LateralControlCalibration::CenterlinePlanCurvClampInvM);
            KPreview -= StraightCompWeight * PlanCurvAtHere;
        }
    }
    // Direct C^2 quintic curvature & heading tangent feedforward (Item 329 Wave 4):
    // Evaluates ActiveExecPoly d^2n/ds^2 across [0, FfPreviewM] and injects K_quintic / (1 - K_road * n)
    // directly into KPreview so steering feedforward stays C^2-continuous without abrupt FfWeight drops!
    double QuinticSlopeFf = 0.0;
    double QuinticCurvFf = 0.0;
    if (bUseQuinticExec)
    {
        const double QCurv0 = ActiveExecQuinticPoly.EvalCurv(ActiveQuinticEvalDsM);
        const double QCurvMid = ActiveExecQuinticPoly.EvalCurv(ActiveQuinticEvalDsM + FfPreviewM * 0.5);
        const double QCurvFar = ActiveExecQuinticPoly.EvalCurv(ActiveQuinticEvalDsM + FfPreviewM);
        const double RawQuinticCurv = 0.25 * QCurv0 + 0.50 * QCurvMid + 0.25 * QCurvFar;
        const double MetricDenom = FMath::Max(0.50, 1.0 - KPreview * CurrentTrackLateralM);
        QuinticCurvFf = FMath::Clamp(
            RawQuinticCurv / MetricDenom,
            -LateralControlCalibration::QuinticMaxCurvFeedforwardInvM,
            LateralControlCalibration::QuinticMaxCurvFeedforwardInvM);
        KPreview += QuinticCurvFf;
        QuinticSlopeFf = FMath::Clamp(
            ActiveExecQuinticPoly.EvalSlope(ActiveQuinticEvalDsM + FfPreviewM * 0.25),
            -LateralControlCalibration::QuinticMaxSlopeFeedforward,
            LateralControlCalibration::QuinticMaxSlopeFeedforward);
    }
    else if (bUnifiedReturningToC0)
    {
        const double MetricDenom = FMath::Max(0.50, 1.0 - KPreview * CurrentTrackLateralM);
        QuinticCurvFf = FMath::Clamp(
            ReturnTrackCurvFfInvM / MetricDenom,
            -LateralControlCalibration::QuinticMaxCurvFeedforwardInvM,
            LateralControlCalibration::QuinticMaxCurvFeedforwardInvM);
        KPreview += QuinticCurvFf;
        QuinticSlopeFf = ReturnTrackSlopeFf;
    }
    LastQuinticCurvFfInvM = QuinticCurvFf;
    // Live read-only Step 13 3-zone tire thermal & wear coupling (neutral 1.0 when !bValid).
    const TourAI::FAITireThermalSnapshot EffectiveThermal =
        ActiveRacecraft.Thermal.bValid ? ActiveRacecraft.Thermal : LiveThermal;
    const double ThermalGripScale = EffectiveThermal.bValid
        ? FMath::Clamp(0.5 * (EffectiveThermal.FrontGripScale + EffectiveThermal.RearGripScale), 0.76, 1.04) : 1.0;
    const double ThermalPaceScale = FMath::Clamp(ActiveRacecraft.ThermalPaceScale, 0.94, 1.005);
    const double ThermalConservatism = FMath::Clamp(ActiveRacecraft.ThermalGripConservatism, 0.91, 1.0);
    const double FrontRearBalanceShift = EffectiveThermal.bValid
        ? FMath::Clamp(EffectiveThermal.RearGripScale - EffectiveThermal.FrontGripScale, -0.10, 0.10) : 0.0;

    // [Derived] Analytical bicycle-model understeer feedforward gradient K_us [rad/(m/s^2)]
    // from real vehicle mass, axle load split, aero balance & MF6.2/tire cornering stiffnesses.
    // Slightly increases understeer compensation when Step 13 front flash skin degrades relative to rear.
    const double UndersteerFfRadPerMps2 = Car.UndersteerGradientRadPerMps2 * (1.0 + 1.5 * FMath::Max(0.0, FrontRearBalanceShift));
    const double FfCurvAngleRad = FMath::Atan(WheelbaseM * KPreview)
        + FMath::Clamp(UndersteerFfRadPerMps2 * V * V * KPreview, -0.062, 0.062);

    // Blend pursuit + preview curvature:
    // With C^2 quintic execution active (Item 329 Wave 4), KPreview ALREADY contains exact quintic
    // transition curvature so FfWeight stays smooth (0.52..0.58, fading only on GuardFfFade) instead
    // of abruptly dropping 0.58 -> 0.15 on lane-change initiation or corner-entry mode switches!
    double FfWeight = LateralControlCalibration::CleanCornerFeedforwardWeight;
    if (bUseQuinticExec || bUnifiedReturningToC0)
    {
        const double QuinticErrM = bUnifiedReturningToC0
            ? FMath::Abs(CurrentLateralOffsetM)
            : FMath::Abs(DesiredCenterLatM - CurrentTrackLateralM);
        const double QuinticTransBlend = TourAI::SmoothStepRange(0.10, 1.00, QuinticErrM);
        // Urgent 2-wide parallel avoidance (BlendRateMps >= 3.8 m/s) retains crisp pursuit authority
        // while C1/C2/C5/C7 quintic transitions and C^2 returns preserve smooth 0.52..0.58 curvature FF!
        const double TargetTransFf = (!bUnifiedReturningToC0 && LateralOffsetBlendRateMps >= 3.8)
            ? LateralControlCalibration::SideBySideUrgentFeedforwardWeight
            : LateralControlCalibration::QuinticLaneChangeFeedforwardWeight;
        const double BaseQuinticFf = FMath::Lerp(
            LateralControlCalibration::CleanCornerFeedforwardWeight,
            TargetTransFf, QuinticTransBlend);
        FfWeight = FMath::Lerp(BaseQuinticFf, LateralControlCalibration::LaneChangeFeedforwardWeight, GuardFfFade);
    }
    else if (bUnifiedAlignedOnC0)
    {
        FfWeight = FMath::Lerp(
            LateralControlCalibration::CleanCornerFeedforwardWeight,
            LateralControlCalibration::LaneChangeFeedforwardWeight, GuardFfFade);
    }
    else
    {
        const double LatShiftErrM = bCenterlineActive
            ? FMath::Abs(DesiredCenterLatM - CurrentTrackLateralM)
            : FMath::Abs(TargetLateralOffsetM - CurrentLateralOffsetM);
        // Gentle wake/relative offsets (<= 1.25 m) preserve smooth curvature feedforward (>= 0.52)
        // instead of dropping 0.58 -> 0.15 abruptly at high-speed corner turn-in (Item 329 Wave 4B).
        const bool bGentleRelOffset = !bCenterlineActive && (FMath::Abs(TargetLateralOffsetM) <= 1.25);
        const double TargetRelFf = bGentleRelOffset
            ? LateralControlCalibration::QuinticLaneChangeFeedforwardWeight
            : LateralControlCalibration::LaneChangeFeedforwardWeight;
        const double OffsetShiftBlend = FMath::Clamp(LatShiftErrM / 1.0, 0., 1.);
        const double BaseRelFf = FMath::Lerp(
            LateralControlCalibration::CleanCornerFeedforwardWeight, TargetRelFf, OffsetShiftBlend);
        FfWeight = FMath::Lerp(BaseRelFf, LateralControlCalibration::LaneChangeFeedforwardWeight, GuardFfFade);
    }
    LastAppliedFfWeight = FfWeight;
    const double PursuitAngleRad = FMath::Atan(WheelbaseM * KPursuit);
    const double BaseSteerRad = FMath::Lerp(PursuitAngleRad, FfCurvAngleRad, FfWeight);

    const double DesiredYaw = V * FMath::Lerp(KPursuit, KPreview, FfWeight);
    const double YawError = DesiredYaw - YawRate;

    // Preview Stanley cross-track + heading error correction relative to the active offset path.
    const FVector2D LineRight = Right(Here.Tangent);
    const double HereOffsetForCrossTrackM = bUnifiedAlignedOnC0
        ? AppliedOffsetM
        : (bCenterlineActive ? (CurrentTrackLateralM - HerePlanOffInterpM) : AppliedOffsetM);
    const double CrossTrackM = ((Position - Here.Point) | LineRight) * .01 - HereOffsetForCrossTrackM;
    const double RawHeadingErrRad = FMath::Atan2(FVector2D::CrossProduct(Forward, Here.Tangent),
        FMath::Max(1.e-4, Forward | Here.Tangent));
    const double BaseHeadingErrRad = bCommandingOffLineCorridor
        ? (RawHeadingErrRad - FMath::Atan(CenterlinePlanSlopeAtHere))
        : RawHeadingErrRad;
    const double HeadingErrRad = (bUseQuinticExec || bUnifiedReturningToC0)
        ? (BaseHeadingErrRad + FMath::Atan(QuinticSlopeFf))
        : BaseHeadingErrRad;
    const double StanleyGripFade = FMath::Clamp((0.155 - Stress) / 0.060, 0.35, 1.0) * FMath::Lerp(0.10, 1.0, LaunchCalm);
    const double StanleySteerRad = (FMath::Clamp(
        -FMath::Atan2(Profile.StanleyGainPerS * CrossTrackM, FMath::Max(10., V)),
        -LateralControlCalibration::StanleyCrossTrackClampRad,
        LateralControlCalibration::StanleyCrossTrackClampRad)
        + FMath::Clamp(HeadingErrRad * 0.40, -0.055, 0.055)) * StanleyGripFade;

    // Active oversteer countersteer beyond normal rear-slip deadband, plus universal post-peak
    // high-speed yaw-rate breakaway guard across all vehicles (strictly gated on YawError * RearSlip > 0
    // so normal high-speed cornering in Copse/Maggotts/Chapel/Pouhon/130R is NEVER opposed — Item 350 Wave 1).
    const double AbsRearSlipRad = FMath::Abs(RearSlip);
    const double YawOvershootInSpinDir = (YawError * RearSlip > 0.0) ? FMath::Abs(YawError) : 0.0;
    const double HighSpeedYawGuardW =
        TourAI::SmoothStepRange(HighSpeedYawGuardCal::SpeedOnsetMps, HighSpeedYawGuardCal::SpeedFullMps, V)
        * TourAI::SmoothStepRange(HighSpeedYawGuardCal::RearSlipOnsetRad, HighSpeedYawGuardCal::RearSlipFullRad, AbsRearSlipRad)
        * TourAI::SmoothStepRange(HighSpeedYawGuardCal::MinYawOvershootRadS, HighSpeedYawGuardCal::FullYawOvershootRadS, YawOvershootInSpinDir);
    LastHighSpeedYawGuardW = HighSpeedYawGuardW;
    const double EffYawDampGain = Profile.YawDampGain + HighSpeedYawGuardCal::ExtraYawDampGainS * HighSpeedYawGuardW;
    const double ExcessRearSlip = RearSlip - FMath::Clamp(RearSlip, -Profile.RearSlipDeadbandRad, Profile.RearSlipDeadbandRad);
    const double CountersteerRad = Profile.CountersteerGain * ExcessRearSlip;
    double CommandAngleRad = BaseSteerRad + StanleySteerRad + EffYawDampGain * YawError + CountersteerRad;

    // Front-tire washout prevention: strictly cap steering near peak slick slip angle unless countersteering,
    // and track excess demand so we can gently bleed speed if front axle saturates in a slow hairpin (e.g. Luffield).
    double FrontUndersteerExcessRad = 0.;
    if (V > 12. && Profile.FrontWashoutLimitGain > 0. && FMath::Abs(ExcessRearSlip) < .03 && HighSpeedYawGuardW < 0.05)
    {
        const double ClampedFront = FMath::Clamp(CommandAngleRad,
            FrontVelAngle - Profile.PeakFrontSlipRad,
            FrontVelAngle + Profile.PeakFrontSlipRad);
        FrontUndersteerExcessRad = FMath::Abs(CommandAngleRad - ClampedFront);
        CommandAngleRad = FMath::Lerp(CommandAngleRad, ClampedFront, Profile.FrontWashoutLimitGain);
    }
    // Option B: Minimal gravel-escape straight-wheel modulation (strictly 0 ops on asphalt/kerbs).
    // Keeps front tires from cranking full lock and plowing/spinning sideways in deep pea gravel.
    if (ActiveGravelFraction > AiSurfaceActiveThreshold)
    {
        const double GravelClampedSteer = FMath::Clamp(CommandAngleRad, -AiGravelSteerCapRad, AiGravelSteerCapRad);
        CommandAngleRad = FMath::Lerp(CommandAngleRad, GravelClampedSteer, ActiveGravelFraction);
    }

    // Wave 1 Item 326: Closed-loop GT3 rear-flash thermal & slip stability state.
    // Strictly inactive below 132.0 C (guarantees 0.000 s/lap impact on clean solo laps).
    const bool bRearFlashHot = Car.bGT3 && EffectiveThermal.bValid
        && (EffectiveThermal.RearMaxFlashC > RearFlashStabilityCal::FlashOnsetC);
    const double ExcessThermalRearSlipRad = FMath::Max(0.0, AbsRearSlipRad - RearFlashStabilityCal::RearSlipOnsetRad);
    double RearFlashSteerRateScale = 1.0;
    double RearFlashHotBlend = 0.0;
    if (bRearFlashHot && ExcessThermalRearSlipRad > 0.0)
    {
        RearFlashHotBlend = TourAI::SmoothStepRange(
            RearFlashStabilityCal::FlashOnsetC,
            RearFlashStabilityCal::SteerDampFullC,
            EffectiveThermal.RearMaxFlashC);
        const double RawSteerDamp = FMath::Clamp(
            1.0 - RearFlashStabilityCal::SteerRateDampPerRad * ExcessThermalRearSlipRad,
            RearFlashStabilityCal::SteerRateMinScale, 1.0);
        RearFlashSteerRateScale = FMath::Lerp(1.0, RawSteerDamp, RearFlashHotBlend);
    }

    if (!bHasDriven)
        FilteredSteerRad = CommandAngleRad;
    else
    {
        // Single-stage physical steering actuator bandwidth + tier-scaled road-wheel slew limit:
        // When rear slicks are thermally overheated (> 132 C) with excess rear slip (> 0.075 rad),
        // preserve crisp countersteer authority to catch oversteer slides while damping steering
        // rate into/sawing the wheel so rear flash temp does not scrub up to 195-218 C.
        const double BaseSteerRateRadPerS = FMath::Clamp(0.055 * Profile.SteerBandwidthHz, 0.45, 1.35);
        const double BandwidthNext = FMath::FInterpTo(FilteredSteerRad, CommandAngleRad, SafeDt, Profile.SteerBandwidthHz);
        const double DesiredSteerDelta = BandwidthNext - FilteredSteerRad;
        const bool bCatchingOversteer = (FMath::Abs(CountersteerRad) > 0.02)
            && ((DesiredSteerDelta * CountersteerRad) > 0.0);
        const double BaseCatchBoost = FMath::Lerp(1.6, HighSpeedYawGuardCal::CountersteerRateBoostMax, HighSpeedYawGuardW);
        // Preserve full high-speed yaw-guard countersteer authority during active post-peak breakaway:
        // damping countersteer slew on hot rear slicks (>155 C) prevented catching high-speed rear snaps.
        const double FlashCatchBlend = RearFlashHotBlend * (1.0 - HighSpeedYawGuardW);
        const double CountersteerBoost = bCatchingOversteer ? FMath::Lerp(BaseCatchBoost, 1.25, FlashCatchBlend) : 1.0;
        const double EffectiveSteerDamp = bCatchingOversteer
            ? FMath::Lerp(1.0, RearFlashSteerRateScale, 0.50 * (1.0 - HighSpeedYawGuardW)) : RearFlashSteerRateScale;
        const double MaxSteerRateRadPerS = BaseSteerRateRadPerS * CountersteerBoost * EffectiveSteerDamp;
        const double MaxStep = MaxSteerRateRadPerS * SafeDt;
        FilteredSteerRad += FMath::Clamp(DesiredSteerDelta, -MaxStep, MaxStep);
    }

    Steering = float(FMath::Clamp(FMath::RadiansToDegrees(FilteredSteerRad) / FMath::Max(.1, Limit), -1., 1.));

    // Interpolate target speed and planned acceleration along the solved out-in-out profile.
    const int32 N = Speed.Num();
    const int32 I = Here.Edge;
    const int32 J = (I + 1) % N;
    const double DsCm = Line.Stations[I + 1] - Line.Stations[I];
    const double Fraction = (J == 0 && Here.Along == 0.) ? 1. : (Here.Along - Line.Stations[I]) / DsCm;
    double VPlan = FMath::Lerp(Speed[I], Speed[J], Fraction);
    const double AccelLocal = 50. * (FMath::Square(Speed[J]) - FMath::Square(Speed[I])) / FMath::Max(1., DsCm);

    // Braking anticipation: sample speed slightly ahead to offset hydraulic brake build lag.
    // Pressure-gated late-brake micro-mistake (strictly 0 in clean air) trims anticipation slightly
    // (2-4 m later brake onset) to create organic, recoverable switchback windows under sustained pressure.
    // Committed overtaking attack (cool tires, no active mistake, clear corridor) executes authentic
    // GT3 late-braking (delaying brake onset by ~6.5 m along straight/entry braking zones using real
    // 97% ABS tire headroom, smoothly fading to 0.0 m by turn-in/apex so apex speed & CBF stay 100% safe!).
    // Slipstream & slingshot straight-line physical headroom:
    // VPlan was solved offline for free-air aero drag; when actually carrying real TourAero slipstream
    // tow (LiveDraft > 0.05) or slingshot momentum during a committed pass on a flat-out straight
    // (before any braking zone), do not artificially lift throttle or brake at free-air VPlan!
    // Still 100% bounded by Car.RedlineMps and the upcoming braking lookahead curve.
    const double LiveDraftPre = ActiveRacecraft.bActive ? FMath::Clamp(ActiveRacecraft.AeroDraft, 0., 1.) : 0.;
    const bool bHasActiveMistake = (FMath::Abs(ActiveRacecraft.MistakeApexWideOffsetM) > 1.e-4)
        || (ActiveRacecraft.MistakeBrakeDelayM > 1.e-4)
        || (ActiveRacecraft.MistakeExitThrottleScale < 0.99);
    const bool bAttackPushActive = ActiveRacecraft.bActive && ActiveRacecraft.bCommittedAttack
        && !bHasActiveMistake
        && (CbfThrottleScale >= 0.99)
        && (!EffectiveThermal.bValid || FMath::Max(EffectiveThermal.FrontMaxFlashC, EffectiveThermal.RearMaxFlashC) < 130.0);
    const double LocalCurvNow = FMath::Lerp(Curvature[I], Curvature[J], Fraction);
    if (bAttackPushActive && AccelLocal < -1.2 && LocalCurvNow < 0.0045)
    {
        const double LateBrakeW = (1.0 - TourAI::SmoothStepRange(0.0020, 0.0045, LocalCurvNow))
            * TourAI::SmoothStepRange(1.2, 4.5, -AccelLocal);
        const double LateShiftM = 5.5 * LateBrakeW;
        if (LateShiftM > 0.25)
        {
            const double BackAlongCm = FMath::Fmod(FMath::Fmod(Here.Along - LateShiftM * 100., Line.Length) + Line.Length, Line.Length);
            const int32 BackEdge = FMath::Clamp(Algo::UpperBound(Line.Stations, BackAlongCm) - 1, 0, N - 1);
            const int32 BackNext = (BackEdge + 1) % N;
            const double BackFrac = (BackAlongCm - Line.Stations[BackEdge]) / FMath::Max(1., Line.Stations[BackEdge + 1] - Line.Stations[BackEdge]);
            const double VBack = FMath::Lerp(Speed[BackEdge], Speed[BackNext], BackFrac);
            if (VBack > VPlan)
            {
                VPlan = FMath::Min(VBack, VPlan * 1.048);
            }
        }
    }
    const double AttackAnticipationScale = bAttackPushActive ? 0.90 : 1.0;
    const double MistakeBrakeTrimM = FMath::Clamp(ActiveRacecraft.MistakeBrakeDelayM, 0.0, 4.2)
        * LateralControlCalibration::PressureMistakeBrakeDelayScale;
    const double AnticipationM = FMath::Clamp(V * Profile.BrakeAnticipationS * AttackAnticipationScale - MistakeBrakeTrimM, 1.2, 10.0);
    const double AheadAlongCm = FMath::Fmod(Here.Along + AnticipationM * 100., Line.Length);
    const int32 AheadEdge = FMath::Clamp(Algo::UpperBound(Line.Stations, AheadAlongCm) - 1, 0, N - 1);
    const int32 AheadNext = (AheadEdge + 1) % N;
    const double AheadFrac = (AheadAlongCm - Line.Stations[AheadEdge]) / FMath::Max(1., Line.Stations[AheadEdge + 1] - Line.Stations[AheadEdge]);
    const double VAhead = FMath::Lerp(Speed[AheadEdge], Speed[AheadNext], AheadFrac);
    const double AccelAhead = (VAhead * VAhead - VPlan * VPlan) / (2. * AnticipationM);
    double AccelPlan = (VAhead < VPlan) ? FMath::Min(AccelLocal, AccelAhead) : AccelLocal;

    const double VPlanRaw = VPlan;
    if ((LiveDraftPre > 0.05 || bAttackPushActive) && AccelPlan >= -0.25 && LocalCurvNow < 0.0025 && VAhead >= VPlan - 0.35)
    {
        // Check 55 m AND 115 m ahead so straight-line tow headroom ALWAYS ends cleanly before braking boards!
        const double Check55Cm = FMath::Fmod(Here.Along + 5500.0, Line.Length);
        const double Check115Cm = FMath::Fmod(Here.Along + 11500.0, Line.Length);
        const int32 Check55Edge = FMath::Clamp(Algo::UpperBound(Line.Stations, Check55Cm) - 1, 0, N - 1);
        const int32 Check115Edge = FMath::Clamp(Algo::UpperBound(Line.Stations, Check115Cm) - 1, 0, N - 1);
        if (Speed[Check55Edge] >= VPlan - 0.75 && Speed[Check115Edge] >= VPlan - 1.25)
        {
            const double TowBoostMps = FMath::Max(LiveDraftPre * 3.6, bAttackPushActive ? 2.4 : 0.0);
            const double MaxPhysV = (Car.RedlineMps > 10.0) ? (Car.RedlineMps - 0.5) : (VPlan + TowBoostMps);
            VPlan = FMath::Min(VPlan + TowBoostMps, MaxPhysV);
        }
    }

    // Deterministic slight pace imperfection (zero at station 0 and zero on High tier).
    const double PaceJitter = Profile.PaceJitterAmplitude > 0.
        ? (1. - Profile.PaceJitterAmplitude * .5 * (1. - FMath::Cos(2. * UE_DOUBLE_PI * StationM / 730.)))
        : 1.;

    // Realistic FIA GT3 dirty-air aerodynamic downforce washout when trailing in wake
    // (-14% front / -6% rear -> ~-9.12% net downforce loss; strictly 0.0 beyond 95 m).
    const double LiveDraft = ActiveRacecraft.bActive ? FMath::Clamp(ActiveRacecraft.AeroDraft, 0., 1.) : 0.;
    const double DirtyAirDownforceScale = 1.0 - TourAI::Gt3DraftNetDownforceLoss * LiveDraft;

    // Unified physical overspeed & high-aero dirty-air braking lookahead (Item 351 AI 4.2 Wave 2):
    // Consolidates legacy Block 1 & Block 3 into ONE single physical lookahead across ALL vehicles (GT3 & SU7),
    // triggering ONLY on genuine overspeed (V > VPlan + 0.8 m/s) or high-aero corners (KFut >= 0.0040 && VFut >= 42 m/s),
    // using single physical BrakeMarginScale = 0.88 (no double 0.78*0.78 penalty!), and exempting committed
    // attackers who have already pulled out of the wake core (bAttackPushActive && LiveDraft < 0.35)!
    const double DirtyAirLoss = 1.0 - DirtyAirDownforceScale;
    const bool bCommittedOutOfWake = bAttackPushActive && (LiveDraft < SlipstreamBrakeCal::CommittedAttackWakeExemptDraft);
    const bool bSlipstreamOverspeedNow = (LiveDraft > SlipstreamBrakeCal::DraftOnset || DirtyAirLoss > SlipstreamBrakeCal::DirtyAirLossOnset)
        && (V > VPlanRaw + SlipstreamBrakeCal::OverspeedOnsetMps);
    const bool bDirtyAirCornerLookaheadNow = (LiveDraft > SlipstreamBrakeCal::DirtyAirLookaheadMinDraft)
        && (V > DirtyAirCornerBudgetCal::SpeedOnsetMps)
        && (V >= VPlanRaw - SlipstreamBrakeCal::DirtyAirLookaheadPaceMarginMps);
    const bool bCurvedHighAeroApproach = (V >= SlipstreamBrakeCal::HighSpeedCurvedApproachSpeedMps)
        && (LiveDraft >= SlipstreamBrakeCal::HighSpeedCurvedApproachMinDraft)
        && (LocalCurvNow < SlipstreamBrakeCal::MaxHighSpeedApproachCurvInvM);
    const bool bApproachCurvOk = (LocalCurvNow < SlipstreamBrakeCal::MaxStraightApproachCurvInvM)
        || bCurvedHighAeroApproach;
    if (ActiveRacecraft.bActive && !bCommittedOutOfWake
        && bApproachCurvOk
        && (bSlipstreamOverspeedNow || bDirtyAirCornerLookaheadNow))
    {
        double OverspeedSafeCapMps = VPlan;
        for (double LookD : SlipstreamBrakeCal::LookaheadDistancesM)
        {
            const double FutAlongCm = FMath::Fmod(Here.Along + LookD * 100.0, Line.Length);
            const int32 FutEdge = FMath::Clamp(Algo::UpperBound(Line.Stations, FutAlongCm) - 1, 0, N - 1);
            const int32 FutNext = (FutEdge + 1) % N;
            const double FutFrac = (FutAlongCm - Line.Stations[FutEdge]) / FMath::Max(1., Line.Stations[FutEdge + 1] - Line.Stations[FutEdge]);
            const double VFut = FMath::Lerp(Speed[FutEdge], Speed[FutNext], FutFrac);
            const double KFut = FMath::Lerp(Curvature[FutEdge], Curvature[FutNext], FutFrac);
            const double VertKFut = bHasPlanSamples
                ? FMath::Lerp(SharedPlan.Samples[FutEdge].VerticalCurvInvM, SharedPlan.Samples[FutNext].VerticalCurvInvM, FutFrac)
                : 0.0;
            const bool bHighAeroCornerFut = (KFut >= SlipstreamBrakeCal::HighAeroCornerLookCurvInvM)
                && (VFut >= SlipstreamBrakeCal::HighAeroCornerLookSpeedMps);
            const bool bCurvedBrakeZoneFut = bCurvedHighAeroApproach
                && (VFut < V - SlipstreamBrakeCal::HighSpeedCurvedBrkDropMinMps);
            if (!bSlipstreamOverspeedNow && !bHighAeroCornerFut && !bCurvedBrakeZoneFut)
            {
                continue;
            }
            const double DirtyFutScale = (LiveDraft > SlipstreamBrakeCal::DirtyAirLookaheadMinDraft)
                ? ComputeDirtyAirCornerSpeedScale(LiveDraft, VFut, KFut, VertKFut)
                : 1.0;
            if (!bSlipstreamOverspeedNow && !bCurvedBrakeZoneFut && DirtyFutScale >= 0.998)
            {
                continue;
            }
            const double VTgtFut = VFut * DirtyFutScale;
            if (VTgtFut >= VPlan && VTgtFut >= V)
            {
                continue;
            }
            // Exact spatial-average dynamic-pressure midpoint speed V_mid = sqrt(0.5 * (V^2 + V_tgt^2))
            // across the braking zone using the driver's physical BrakeUse envelope & single 0.88 margin.
            const double VMidMps = FMath::Max(15.0, FMath::Sqrt(0.5 * (V * V + VTgtFut * VTgtFut)));
            const double SafeBrkDecelMps2 = FMath::Max(6.0,
                (Car.BrakeCapacityN(VMidMps) / FMath::Max(100.0, Car.Mass))
                * Profile.BrakeUse * SlipstreamBrakeCal::BrakeMarginScale * DirtyAirDownforceScale);
            const double VSafeHere = FMath::Sqrt(VTgtFut * VTgtFut + 2.0 * SafeBrkDecelMps2 * LookD);
            if (VSafeHere < OverspeedSafeCapMps)
            {
                OverspeedSafeCapMps = VSafeHere;
                if (VSafeHere < V)
                {
                    const double ReqAcc = (VTgtFut * VTgtFut - V * V) / (2.0 * LookD);
                    if (ReqAcc < AccelPlan) AccelPlan = ReqAcc;
                }
            }
        }
        VPlan = FMath::Min(VPlan, OverspeedSafeCapMps);
    }

    // Exact Displaced-Arc Curvature + Coupled Friction-Ellipse ggv Off-Line Braking Solver (AI 3.0-A):
    // Replaces AI 2.0's punitive 0.68x straight-line braking penalty (which braked 60-95 m too early!)
    // with exact 2D displaced path curvature and coupled friction-ellipse backward integration.
    // On straight approach (|K_eff| ~ 0) the passing car gets 100% straight-line braking capacity;
    // once turning into a tighter inside apex, longitudinal decel tapers smoothly via (1 - r_lat^2)^p.
    // Skipped completely during clean-air solo laps (0.000 s/lap solo pace regression, 0 allocs/tick).
    const double LocalCurv = FMath::Lerp(Curvature[I], Curvature[J], Fraction);
    double RawOffLineSpeedCap = 0.;
    double OffLineSpeedCap = 0.;
    bool bOffLineBrakeComp = false;
    const double OffLineOffsetM = CurrentLateralOffsetM;
    const double ActiveOffsetM = AppliedOffsetM;
    // Pillar 4: With EnforceFIAContract preserving PlannedLineLatM untouched in Free Air,
    // Car 0 in Free Air has CurrentLateralOffsetM == 0.0 (0 phantom OffLineSpeedCap frames!),
    // while cars legitimately slewing off-line (LaunchCorridor / Overtaking / SideBySide / return)
    // retain full displaced-arc corner braking protection until CurrentLateralOffsetM returns < 0.25 m!
    const bool bAllowOffLineComp = bCommandingOffLineCorridor || (FMath::Abs(OffLineOffsetM) > 0.25);
    if (bAllowOffLineComp && SharedPlan.Samples.Num() == N)
    {
        TourAI::FTourAITrajectorySolver::FOffLineSolveInput SolveIn;
        SolveIn.Line = &Line;
        SolveIn.SharedPlan = &SharedPlan;
        SolveIn.CenterHalfWidthsM = CenterHalfWidthsM.IsEmpty() ? nullptr : CenterHalfWidthsM.GetData();
        SolveIn.NumHalfWidths = CenterHalfWidthsM.Num();
        SolveIn.BrakeEnv = Car.BuildBrakeEnvelope();
        const double AttackLatCap = (Profile.Tier == EAIDifficulty::High) ? 0.935 : 0.900;
        const double AttackBrkCap = (Profile.Tier == EAIDifficulty::High) ? 0.968 : 0.955;
        SolveIn.LateralUse = bAttackPushActive ? FMath::Min(AttackLatCap, Profile.LateralUse * 1.008) : Profile.LateralUse;
        SolveIn.BrakeUse = bAttackPushActive ? FMath::Min(AttackBrkCap, Profile.BrakeUse * 1.032) : Profile.BrakeUse;
        SolveIn.DownforceUse = Profile.DownforceUse;
        SolveIn.TrailBrakeExponent = Profile.TrailBrakeExponent;
        SolveIn.VehicleHalfWidthM = Car.HalfWidth;
        SolveIn.HereAlongM = Here.Along * 0.01;
        SolveIn.CurrentSpeedMps = V;
        SolveIn.CurrentLatVelMps = Velocity | LineRight;
        SolveIn.CurrentOffsetM = OffLineOffsetM;
        SolveIn.TargetOffsetM = TargetLateralOffsetM;
        SolveIn.TargetTrackLateralM = bCommandingOffLineCorridor ? CurrentTrackLateralM : 0.0;
        SolveIn.bUseTrackCenterlineLat = bCommandingOffLineCorridor;
        SolveIn.bSideBySide = ActiveRacecraft.bSideBySide;
        SolveIn.bActiveInsideDefense = ActiveRacecraft.bActive && ActiveRacecraft.bActiveInsideDefense;
        SolveIn.BlendRateMps = LateralOffsetBlendRateMps;
        SolveIn.DirtyAirDownforceScale = DirtyAirDownforceScale;
        SolveIn.Thermal = EffectiveThermal;

        const TourAI::FDisplacedArcResult ArcRes =
            TourAI::FTourAITrajectorySolver::SolveDisplacedArcBraking(SolveIn);
        if (ArcRes.bActive && ArcRes.SpeedCapMps > 0.0)
        {
            RawOffLineSpeedCap = ArcRes.SpeedCapMps;
        }
    }
    // Pillar 4 + Item 351 Wave 2: Smooth slew-rate filter on OffLineSpeedCap engagement/release.
    // Drops rapidly at 38 m/s^2 for off-line braking entry, recovers at 18 m/s^2 normally, and
    // accelerates release to 32 m/s^2 when 2-wide without imminent door contact within 25 m of exit!
    const double OffLineRiseRateMps2 = (ActiveRacecraft.bActive && ActiveRacecraft.bSideBySide && ActiveRacecraft.bTwoWideExitRelease)
        ? OffLineCapSlewCal::TwoWideExitReleaseMps2
        : OffLineCapSlewCal::NominalRiseMps2;
    if (RawOffLineSpeedCap > 0.0 && RawOffLineSpeedCap < VPlan)
    {
        if (SmoothedOffLineCapMps <= 0.0)
        {
            SmoothedOffLineCapMps = FMath::Max(V, VPlan);
        }
        const double MaxDrop = OffLineCapSlewCal::MaxDropMps2 * SafeDt;
        const double MaxRise = OffLineRiseRateMps2 * SafeDt;
        SmoothedOffLineCapMps += FMath::Clamp(RawOffLineSpeedCap - SmoothedOffLineCapMps, -MaxDrop, MaxRise);
        OffLineSpeedCap = SmoothedOffLineCapMps;
    }
    else if (SmoothedOffLineCapMps > 0.0)
    {
        SmoothedOffLineCapMps += OffLineRiseRateMps2 * SafeDt;
        if (SmoothedOffLineCapMps >= VPlan - 0.05)
        {
            SmoothedOffLineCapMps = 0.0;
        }
        else
        {
            OffLineSpeedCap = SmoothedOffLineCapMps;
        }
    }

    // Measure off-path recovery relative to the car's ACTUAL commanded path (Line + AppliedOffsetM),
    // never penalizing intentional overtaking offsets, and cap gently at 12% for normal drift;
    // if a car genuinely washes out > 3.5 m off the optimal line with no active racecraft offset
    // (e.g. dirty-air MF6.2 Brooklands washout), allow deeper recovery & brake authority so it
    // recovers cleanly inside the 6.00 m track boundary.
    constexpr double MaxRecoveryTrim = 0.12;
    const double RecoveryErrM = (FMath::Abs(ActiveOffsetM) > 0.25) ? 0.0 : FMath::Abs(CrossTrackM);
    const double CornerDir = (FMath::Abs(KNow) > 0.004) ? (KNow > 0. ? 1. : -1.) : 0.;
    const double OutwardErrM = (CornerDir != 0.) ? FMath::Max(0., -CrossTrackM * CornerDir) : 0.;
    const double SevereWashoutM = (Profile.Tier != EAIDifficulty::High && FMath::Abs(CurrentLateralOffsetM) < 0.25)
        ? FMath::Max(FMath::Max(0.0, FMath::Abs(CrossTrackM) - 2.40), FMath::Max(0.0, OutwardErrM - 1.15))
        : ((FMath::Abs(CurrentLateralOffsetM) < 0.25) ? FMath::Max(0.0, FMath::Abs(CrossTrackM) - 3.50) : 0.0);
    const double Recovery = FMath::Clamp((RecoveryErrM - Profile.RecoveryStartM) * 0.075, 0., MaxRecoveryTrim)
        + FMath::Clamp(SevereWashoutM * 0.16, 0., 0.30);
    const double WashoutBrakeFloor = FMath::Clamp(SevereWashoutM * 0.48, 0., 0.78);
    // Smooth physical front-axle understeer speed bleed: only triggers on genuine large outward
    // drift (> 1.45 m wide of planned line with front washout), preventing false apex braking at Stowe/Brooklands.
    const double RawUndersteerTrim = (FrontUndersteerExcessRad > 0.022 && OutwardErrM > 1.45)
        ? FMath::Clamp((FrontUndersteerExcessRad - 0.022) * 0.9 + (OutwardErrM - 1.45) * 0.045, 0., 0.06)
        : 0.;
    SmoothedUndersteerTrim = FMath::FInterpTo(SmoothedUndersteerTrim, RawUndersteerTrim, SafeDt,
        RawUndersteerTrim > SmoothedUndersteerTrim ? 4.0 : 3.5);
    // Physical mid-corner dirty-air speed budget (Item 329 Wave 4):
    // Smooth downforce-loss cornering speed budget V_corner * sqrt(1 - k_aero * Gt3DraftFrontDownforceLoss * LiveDraft * AeroCornerW),
    // ~2.8-4.0% in 150-235 kph high-aero corners (Maggotts/Becketts, Degner 1), strictly 1.0 in clean air & on straights.
    const double DirtyAirLocalVertK = bHasPlanSamples
        ? FMath::Lerp(SharedPlan.Samples[I].VerticalCurvInvM, SharedPlan.Samples[J].VerticalCurvInvM, Fraction)
        : 0.0;
    const double DirtyAirCornerTrim = ComputeDirtyAirCornerSpeedScale(LiveDraft, V, LocalCurv, DirtyAirLocalVertK);

    // Cap combined confidence/recovery/understeer trim to avoid multiplicative speed-target cliffs
    // while retaining enough bleed to keep front-limited slow hairpins (Luffield) inside track limits.
    // Physics-faithful thermal pace scaling: hot tires reduce cornering/braking grip, NEVER
    // straight-line engine horsepower! Gate ThermalPaceScale smoothly by corner curvature so
    // straights keep 100% V10 pull & authentic slipstream tow while corners smoothly conserve rubber.
    const double CornerThermalBlend = TourAI::SmoothStepRange(0.0020, 0.0060, LocalCurv);
    const double EffectiveThermalPaceScale = FMath::Lerp(1.0, ThermalPaceScale, CornerThermalBlend);
    // Strictly inactive below 132 C (0.000 s/lap solo impact): trims corner target speed physically
    // via MF6.2 sqrt(RearGripScale) and progressive flash margin above 142 C so overheated rear slicks
    // cool smoothly instead of snapping into 189 C spin-outs in linked S-bends (Dunlop, Becketts, Rivage).
    const double SevereFlashExcessC = bRearFlashHot
        ? FMath::Max(0.0, EffectiveThermal.RearMaxFlashC - RearFlashStabilityCal::SevereFlashOnsetC) : 0.0;
    const double ThermalPhysRearSpeedScale = bRearFlashHot
        ? FMath::Sqrt(FMath::Clamp(EffectiveThermal.RearGripScale, 0.70, 1.0)) : 1.0;
    const double HotRearCornerGoalScale = (bRearFlashHot && CornerThermalBlend > 1.e-4)
        ? FMath::Lerp(1.0,
            FMath::Clamp(
                FMath::Min(ThermalPhysRearSpeedScale,
                    1.0
                    - RearFlashStabilityCal::HotRearCornerGoalSlopePerC
                        * (EffectiveThermal.RearMaxFlashC - RearFlashStabilityCal::FlashOnsetC)
                    - RearFlashStabilityCal::SevereFlashCornerSlopePerC * SevereFlashExcessC),
                RearFlashStabilityCal::HotRearCornerGoalMinScale, 1.0),
            CornerThermalBlend)
        : 1.0;
    const double MaxCombinedTrim = (SevereWashoutM > 0.0) ? 0.35 : 0.20;
    const double CombinedTrim = FMath::Min(MaxCombinedTrim, (1. - Confidence) + Recovery + SmoothedUndersteerTrim);
    const double BaseGoal = VPlan * (1. - CombinedTrim) * PaceJitter * DirtyAirCornerTrim * EffectiveThermalPaceScale * HotRearCornerGoalScale;
    // Avoid double-penalizing inside passes when OffLineSpeedCap already handles the tighter radius.
    double Goal = BaseGoal;
    if (OffLineSpeedCap > 0. && OffLineSpeedCap < VPlan)
    {
        // When an attacker is executing a committed straight-line late-braking dive (LocalCurv < 0.0040),
        // let the higher physical ABS braking curve carry slightly deeper before displaced-arc apex capping
        // takes over at turn-in (LocalCurv >= 0.0040), so OffLineSpeedCap never erases straight late-braking!
        const double EffectiveOffCap = (bAttackPushActive && LocalCurv < 0.0045)
            ? FMath::Lerp(FMath::Min(VPlan, OffLineSpeedCap * 1.045), OffLineSpeedCap, TourAI::SmoothStepRange(0.0020, 0.0045, LocalCurv))
            : OffLineSpeedCap;
        if (EffectiveOffCap < Goal)
        {
            bOffLineBrakeComp = true;
            Goal = EffectiveOffCap;
        }
    }
    else if (FMath::Abs(CurrentLateralOffsetM) > 0.25)
    {
        const double GentleOffsetTrim = 1. - FMath::Clamp(0.024 * FMath::Abs(CurrentLateralOffsetM) * FMath::Clamp(LocalCurv * 38., 0., 1.), 0., 0.075);
        Goal *= GentleOffsetTrim;
    }
    // Option B: Dirty-tire corner-speed margin matching physical -22% grip loss (fades to 0% as tires scrub clean).
    if (ActiveMaxTireDebris > AiSurfaceActiveThreshold && LocalCurv > 0.0020)
    {
        Goal *= (1.0 - AiDirtyTireCornerSpeedMargin * ActiveMaxTireDebris);
    }

    // Track-agnostic edge-relative speed/throttle guardrail unified with Wave 2 Hard Track-Boundary CBF:
    // Uses CbfThrottleScale (which reacts to outward drift velocity BEFORE crossing the white line while
    // never chopping throttle on parallel straight overtakes safely inside asphalt!) plus post-asphalt guard.
    double TrackEdgeThrottleScale = CbfThrottleScale;
    double EdgeBrakeFloor = CbfBrakeFloor;
    if (SharedPlan.Samples.Num() == N)
    {
        const double HerePlanOffM = SharedPlan.Samples[Here.Edge].LateralOffsetM;
        const double HereCenterHalfW = CenterHalfWidthsM.IsValidIndex(Here.Edge)
            ? CenterHalfWidthsM[Here.Edge] : (Line.HalfWidth * .01);
        const double ActualCenterLatM = HerePlanOffM + (((Position - Here.Point) | LineRight) * .01);
        const double OutwardLatVelNow = FMath::Max(0.0, FMath::Sign(ActualCenterLatM) * (Velocity | LineRight));
        const bool bRacecraftNearEdge = bCommandingOffLineCorridor || FMath::Abs(CurrentLateralOffsetM) > 0.15;
        // For racecraft near the edge, only trim throttle if ACTUALLY drifting outward or past asphalt edge,
        // so parallel passing cars riding straight 25 cm inside the white line keep 100% exit/straight drive!
        const double MaxSafeCenterM = (bRacecraftNearEdge && (OutwardLatVelNow > 0.35 || LocalCurv > 0.0045))
            ? FMath::Max(1.0, HereCenterHalfW - Car.HalfWidth - LateralControlCalibration::RacecraftThrottleGuardInwardMarginM)
            : FMath::Max(1.0, HereCenterHalfW - Car.HalfWidth + LateralControlCalibration::FreeAirThrottleGuardOvershootM);
        const double EdgeOvershootM = FMath::Abs(ActualCenterLatM) - MaxSafeCenterM;
        if (EdgeOvershootM > 0.0)
        {
            Goal *= FMath::Clamp(1.0 - 0.40 * EdgeOvershootM, 0.60, 1.0);
            TrackEdgeThrottleScale = FMath::Min(TrackEdgeThrottleScale, FMath::Clamp(1.0 - 1.25 * EdgeOvershootM, 0.05, 1.0));
        }
        if (CbfThrottleScale < 0.99)
        {
            Goal *= FMath::Lerp(0.76, 1.0, CbfThrottleScale);
        }
        // Progressive edge-washout brake authority on non-High tiers, plus strictly past-white-line outer
        // washout arrest on High tier (> 0.35 m past outer white line while drifting outward > 0.55 m/s;
        // strictly 0.0 on clean solo laps, inside apex kerbs, and clean parallel 2-wide on asphalt!).
        if (Profile.Tier != EAIDifficulty::High)
        {
            const double EdgeBrakeStartM = FMath::Max(1.0, HereCenterHalfW - Car.HalfWidth - 0.35);
            const double EdgeBrakeExcessM = FMath::Abs(ActualCenterLatM) - EdgeBrakeStartM;
            const bool bDriftingOrPastWhite = (OutwardLatVelNow > 0.55)
                || (FMath::Abs(ActualCenterLatM) > HereCenterHalfW - Car.HalfWidth);
            if (EdgeBrakeExcessM > 0.0 && bDriftingOrPastWhite)
            {
                EdgeBrakeFloor = FMath::Clamp(EdgeBrakeExcessM * 1.25, 0.0, 0.78);
                Goal *= FMath::Clamp(1.0 - 0.25 * EdgeBrakeExcessM, 0.68, 1.0);
            }
        }
        else
        {
            const bool bOnInsideApexKerb = (FMath::Abs(KNow) > TourAI::FrenetLatticeCal::InsideCornerCbfMinCurvInvM)
                && ((ActualCenterLatM * KNow) > 0.0);
            const double PastOuterWhiteM = FMath::Abs(ActualCenterLatM)
                - FMath::Max(1.0, HereCenterHalfW - Car.HalfWidth)
                - LateralControlCalibration::HighTierOuterWashoutStartM;
            if (!bOnInsideApexKerb && PastOuterWhiteM > 0.0
                && OutwardLatVelNow > LateralControlCalibration::HighTierOuterWashoutMinVelMps)
            {
                EdgeBrakeFloor = FMath::Max(EdgeBrakeFloor,
                    FMath::Clamp(PastOuterWhiteM * LateralControlCalibration::HighTierOuterWashoutBrakeSlope,
                        0.0, LateralControlCalibration::HighTierOuterWashoutMaxBrake));
                Goal *= FMath::Clamp(1.0 - LateralControlCalibration::HighTierOuterWashoutGoalSlope * PastOuterWhiteM,
                    LateralControlCalibration::HighTierOuterWashoutMinGoalScale, 1.0);
            }
        }
    }

    const bool bContinuousFollowActive = ActiveRacecraft.bActive
        && ActiveRacecraft.bHasContinuousFollow
        && (ActiveRacecraft.FollowLaneWeight > 0.01);

    // Pillar 3 — Zone 3 Strict Emergency Collision Gate:
    // Reserved SOLELY for true imminent rear-end collision risk (TTC < 0.75 s OR bumper gap inside
    // hard bumper buffer + 0.40 m), replacing the old hair-trigger (V > Goal + 0.8 || GapError < -1.2)
    // that fired on 62-76% of all following frames!
    const double RawRacecraftCap = (ActiveRacecraft.bActive && ActiveRacecraft.LongitudinalSpeedCapMps > 0.)
        ? ActiveRacecraft.LongitudinalSpeedCapMps : 0.;
    const double HardBufNow = FMath::Clamp(0.052 * V, 1.85, (V > 76.0) ? 3.85 : 2.95);
    const bool bEmergencyFollowCap = ActiveRacecraft.bActive
        && ActiveRacecraft.bHasLongitudinalLead
        && ((ActiveRacecraft.InlineTtcS < 0.75)
            || (ActiveRacecraft.InlineBumperGapM < HardBufNow + 0.40 && ActiveRacecraft.GapErrorM < -1.0)
            || (!ActiveRacecraft.bHasContinuousFollow && RawRacecraftCap > 0. && RawRacecraftCap < Goal
                && (ActiveRacecraft.GapErrorM < -2.0 || V > RawRacecraftCap + 2.5)));

    // Pillar 2: Smooth slew-rate envelope on LongitudinalSpeedCapMps (eliminating instant -17..-33 m/s
    // Goal cliffs when entering O6_SideBySide yield or crossing lateral inline boundaries!).
    // Save the uncapped route/off-line plan goal so continuous following never double-adds flying-lap
    // EffectiveAccelPlan (-18 m/s^2) on top of a lower racecraft speed cap (e.g. Lap 1 standing start).
    const double PlanGoalMps = Goal;
    double AppliedRacecraftCap = 0.;
    if (RawRacecraftCap > 0. && RawRacecraftCap < Goal)
    {
        if (bEmergencyFollowCap)
        {
            SmoothedFollowCapMps = RawRacecraftCap;
        }
        else
        {
            if (SmoothedFollowCapMps <= 0.)
            {
                SmoothedFollowCapMps = FMath::Max(V, Goal);
            }
            const double LeadBrakeSlewW = FMath::Max(
                TourAI::SmoothStepRange(3.5, 10.0, -ActiveRacecraft.LeadAccelMps2),
                TourAI::SmoothStepRange(2.0, 6.0, V - RawRacecraftCap));
            const double MaxDrop = FMath::Lerp(14.0, 42.0, LeadBrakeSlewW) * SafeDt;
            const double MaxRise = 18.0 * SafeDt;
            SmoothedFollowCapMps += FMath::Clamp(RawRacecraftCap - SmoothedFollowCapMps, -MaxDrop, MaxRise);
        }
        if (SmoothedFollowCapMps < Goal)
        {
            Goal = SmoothedFollowCapMps;
            AppliedRacecraftCap = SmoothedFollowCapMps;
        }
    }
    else if (SmoothedFollowCapMps > 0.)
    {
        SmoothedFollowCapMps += 18.0 * SafeDt;
        if (SmoothedFollowCapMps >= Goal - 0.05)
        {
            SmoothedFollowCapMps = 0.;
        }
        else
        {
            Goal = SmoothedFollowCapMps;
            AppliedRacecraftCap = SmoothedFollowCapMps;
        }
    }
    TargetKph = Goal * 3.6;

    // Pillar 2: C^1-continuous longitudinal acceleration blending between planned trajectory and
    // IDM/MPC racing follower (zero discontinuous step jumps when entering/exiting following!).
    double EffectiveAccelPlan = AccelPlan;
    if (bOffLineBrakeComp && V >= OffLineSpeedCap - 1.5)
    {
        EffectiveAccelPlan = FMath::Min(EffectiveAccelPlan, 0.);
    }

    // [Tuned] Smooth velocity feedback gain (2.2 s^-1) eliminates 60 Hz brake chatter.
    constexpr double SpeedFeedbackGainPerS = 2.2;
    const double RawPlanCmdAccelMps2 = EffectiveAccelPlan + SpeedFeedbackGainPerS * ((bContinuousFollowActive ? PlanGoalMps : Goal) - V);
    double RawCmdAccelMps2 = RawPlanCmdAccelMps2;
    if (bContinuousFollowActive)
    {
        const double LaneW = FMath::Clamp(ActiveRacecraft.FollowLaneWeight, 0.0, 1.0);
        double FollowCmd = FMath::Clamp(ActiveRacecraft.FollowAccelCmdMps2, -18.5, 12.0);
        if (bEmergencyFollowCap && AppliedRacecraftCap > 0.)
        {
            FollowCmd = FMath::Min(FollowCmd, SpeedFeedbackGainPerS * (Goal - V));
        }
        // [Control-Theory] Straight-line surplus-gap gate: never let FollowAccelCmdMps2 override a
        // non-braking straight-line plan into premature mechanical braking when GapErrorM > +2.0 m
        // and Ego has > 1.5 m/s kinematic speed headroom below VKin.
        constexpr double StraightCurvGateInvM = 0.0025; // m^-1 (R > 400 m straight)
        constexpr double SurplusGapNoBrakeM = 2.0;      // m
        constexpr double KinHeadroomNoBrakeMps = 1.5;   // m/s
        const bool bSafeStraightSurplus = (LocalCurv < StraightCurvGateInvM)
            && (RawPlanCmdAccelMps2 >= 0.0)
            && (ActiveRacecraft.GapErrorM > SurplusGapNoBrakeM)
            && (RawRacecraftCap <= 0.0 || V < RawRacecraftCap - KinHeadroomNoBrakeMps)
            && !bEmergencyFollowCap;
        if (bSafeStraightSurplus && FollowCmd < 0.0)
        {
            FollowCmd = 0.0;
        }
        const double BlendedFollowAccel = FMath::Lerp(
            RawPlanCmdAccelMps2, FMath::Min(RawPlanCmdAccelMps2, FollowCmd), LaneW);
        RawCmdAccelMps2 = FMath::Min(RawPlanCmdAccelMps2, BlendedFollowAccel);
    }
    else if (AppliedRacecraftCap > 0.)
    {
        const double RawFollowAccel = ActiveRacecraft.LeadAccelMps2
            + 0.45 * FMath::Clamp(ActiveRacecraft.GapErrorM, -4.0, 4.0);
        const double FollowAccelCeiling = ActiveRacecraft.bHasLongitudinalLead
            ? ((ActiveRacecraft.LeadAccelMps2 < -0.5)
                ? FMath::Clamp(RawFollowAccel, -18.0, 0.0)
                : FMath::Max(0.0, RawFollowAccel))
            : 0.0;
        RawCmdAccelMps2 = FMath::Min(EffectiveAccelPlan, FollowAccelCeiling) + SpeedFeedbackGainPerS * (Goal - V);
    }

    const bool bInCornerTurn = LocalCurv > .0015 || FMath::Abs(YawRate) > .08;
    if (!bHasDriven)
    {
        FilteredCmdAccelMps2 = RawCmdAccelMps2;
    }
    else
    {
        // Pillar 3: True longitudinal jerk limiter (38 m/s^3 routine corner following, ramping smoothly
        // up to 95 m/s^3 when lead car brakes hard or strong braking is commanded; 18 g/s reserved
        // strictly for Zone 3 TTC < 0.75 s collision emergency).
        double MaxJerkMps3 = 11.5 * 9.81;
        double ResponsePerS = bShiftActive ? 8.0 : 18.0;
        if (bEmergencyFollowCap)
        {
            MaxJerkMps3 = 18.0 * 9.81;
            ResponsePerS = 30.0;
        }
        else if (bContinuousFollowActive && ActiveRacecraft.FollowLaneWeight > 0.15)
        {
            const double BrakeUrgencyW = FMath::Max(
                TourAI::SmoothStepRange(3.5, 9.5, -ActiveRacecraft.LeadAccelMps2),
                TourAI::SmoothStepRange(4.0, 9.5, -RawCmdAccelMps2));
            if (bInCornerTurn)
            {
                const double BaseCornerJerk = (RawCmdAccelMps2 < FilteredCmdAccelMps2) ? 38.0 : 48.0;
                MaxJerkMps3 = FMath::Lerp(BaseCornerJerk, 105.0, BrakeUrgencyW);
                ResponsePerS = bShiftActive ? 8.0 : FMath::Lerp(12.0, 26.0, BrakeUrgencyW);
            }
            else
            {
                // Crisp straight-line heavy-braking response when lead slams brakes on a straight,
                // while keeping gentle 65 m/s^3 jerk limiting for routine following adjustments.
                MaxJerkMps3 = FMath::Lerp(65.0, 15.0 * 9.81, BrakeUrgencyW);
                ResponsePerS = bShiftActive ? 8.0 : FMath::Lerp(16.0, 40.0, BrakeUrgencyW);
            }
        }
        else
        {
            // Free air / clean passing: preserve full solo braking sharpness (12 g/s, 45/s on hard braking).
            MaxJerkMps3 = 12.0 * 9.81;
            ResponsePerS = (RawCmdAccelMps2 < -4.0) ? 45.0 : (bShiftActive ? 8.0 : 18.0);
        }
        const double NextAccel = FMath::FInterpTo(FilteredCmdAccelMps2, RawCmdAccelMps2, SafeDt, ResponsePerS);
        FilteredCmdAccelMps2 += FMath::Clamp(NextAccel - FilteredCmdAccelMps2, -MaxJerkMps3 * SafeDt, MaxJerkMps3 * SafeDt);
    }
    // Continuous 3D longitudinal road-grade gravity feedforward (m*g*sin(theta)) across all circuits;
    // evaluates to exact 0.0 on flat sections with zero binary elevation relief threshold.
    const double LocalGrade = (SharedPlan.Samples.Num() == N)
        ? FMath::Lerp(SharedPlan.Samples[I].Grade, SharedPlan.Samples[J].Grade, Fraction) : 0.;
    const double GravityResistN = (FMath::Abs(LocalGrade) > 1.e-5)
        ? (Car.Mass * 9.81 * FMath::Sin(FMath::Atan(LocalGrade))) : 0.;

    // Compute live friction-ellipse lateral utilization ratio r_lat in [0, 1].
    // Low-pass filter measured lateral acceleration and front slip (12 Hz) so Step 12 unsprung-mass
    // and ISO-8608 road roughness ripples never induce 60 Hz mid-corner brake reversals.
    // Include exact 3D road banking & vertical compression from SharedPlan so banked/undulating corners
    // (Suzuka T1-T2, Esses, Spoon; Spa Pouhon/Eau Rouge) never falsely saturate RLat = 1.0 and collapse trail-braking!
    TourBrakePlanner::FBrakeEnvelope PeakLatEnv = Car.BuildBrakeEnvelope();
    PeakLatEnv.LateralUse = FMath::Clamp(FMath::Max(Profile.LateralUse * 1.04, 0.95) * ThermalGripScale * ThermalConservatism, 0.72, 1.00);
    PeakLatEnv.DownforceUse = Profile.DownforceUse * DirtyAirDownforceScale;
    double PeakLatMps2 = FMath::Max(1., TourBrakePlanner::LateralAccelG(PeakLatEnv, V, 1.0) * 9.81);
    if (SharedPlan.Samples.Num() == N)
    {
        const double LocalCamberRad = FMath::Lerp(SharedPlan.Samples[I].CamberRad, SharedPlan.Samples[J].CamberRad, Fraction);
        const double LocalVertK = FMath::Lerp(SharedPlan.Samples[I].VerticalCurvInvM, SharedPlan.Samples[J].VerticalCurvInvM, Fraction);
        const double LocalSignedK = FMath::Lerp(SharedPlan.Samples[I].SignedCurvatureInvM, SharedPlan.Samples[J].SignedCurvatureInvM, Fraction);
        if (FMath::Abs(LocalCamberRad) > 1.e-5 || FMath::Abs(LocalVertK) > 1.e-6 || FMath::Abs(LocalGrade) > 1.e-5)
        {
            const double SlopeRad = FMath::Atan(LocalGrade);
            const double CosSlope = FMath::Cos(SlopeRad);
            const double PhiInward = (FMath::Abs(LocalSignedK) > 1.e-5)
                ? ((LocalSignedK > 0.) ? LocalCamberRad : -LocalCamberRad) : 0.;
            const double SinPhiIn = FMath::Sin(PhiInward);
            const double CosPhiIn = FMath::Max(0.5, FMath::Cos(PhiInward));
            const double GNorm = FMath::Clamp(CosSlope * FMath::Cos(LocalCamberRad) + (V * V * (LocalVertK + LocalCurv * SinPhiIn)) / 9.81, 0.45, 1.85);
            const double BankLatMps2 = 9.81 * CosSlope * SinPhiIn;
            PeakLatMps2 = FMath::Max(1.0, (PeakLatMps2 * GNorm + BankLatMps2) / CosPhiIn);
        }
    }
    // [Physical] Exact 2D rigid-body lateral acceleration in body frame: a_y = v_x * r + d(v_y)/dt
    // during stable turn-in & chicane reversals (eliminating false +1 g yaw-rate spikes), smoothly
    // fading back toward |v_x * r| when |RearSlip| exceeds the rear-slip deadband so an oversteering
    // RWD chassis never continues heavy trail-braking into a tail-slide.
    const double RearStabilityW = 1.0 - TourAI::SmoothStepRange(
        Profile.RearSlipDeadbandRad, Profile.RearSlipDeadbandRad + 0.045, FMath::Abs(RearSlip));
    const double dSideDtMps2 = (bHasDriven && SafeDt <= 0.15)
        ? FMath::Clamp((Side - PrevSideMps) / SafeDt, -35.0, 35.0) * RearStabilityW
        : 0.0;
    PrevSideMps = Side;
    const double RawLatMps2 = FMath::Abs(ForwardV * YawRate + dSideDtMps2);
    const double RawFrontSlipAbs = FMath::Abs(FrontSlip);
    if (!bHasDriven)
    {
        FilteredLatAccelMps2 = RawLatMps2;
        FilteredFrontSlipAbs = RawFrontSlipAbs;
    }
    else
    {
        FilteredLatAccelMps2 = FMath::FInterpTo(FilteredLatAccelMps2, RawLatMps2, SafeDt, 12.0);
        FilteredFrontSlipAbs = FMath::FInterpTo(FilteredFrontSlipAbs, RawFrontSlipAbs, SafeDt, 12.0);
    }

    // Physical induced tire cornering scrub drag + GT3 zero-throttle engine-braking compensation:
    // Turned front tires project lateral force backward by F_yf*sin(|delta|) plus rear/chassis slip scrub.
    // On GT3 ICE powertrains, lifting to 0% throttle also adds ~550 N of engine braking; during flowing
    // mid-corner maintenance (RLat > 0.35, mild accel/decel in [-2.6, +1.0] m/s^2, not closing behind a lead),
    // feeding forward that physical engine drag prevents dead 0/0 coasting in sweeping corners (Suzuka Spoon/Esses)
    // and delivers crisp 8-25% stabilizing maintenance throttle right through apex!
    const double CornerScrubSin = FMath::Sin(FMath::Min(0.14,
        0.50 * FMath::Abs(FilteredSteerRad)
        + 0.45 * FMath::Max(FMath::Abs(RearSlip), FilteredFrontSlipAbs * 0.45)));
    const double HardBrakeScrubScale = FMath::Lerp(1.0, 0.65, TourAI::SmoothStepRange(2.5, 6.0, -FilteredCmdAccelMps2));
    const double CornerScrubDragN = Car.Mass * FilteredLatAccelMps2 * CornerScrubSin * HardBrakeScrubScale;

    const double RLatPre = FMath::Clamp(FilteredLatAccelMps2 / PeakLatMps2, 0., 1.);
    // Gate GT3 engine-braking maintenance compensation strictly to medium/high-speed flowing corners
    // (V > 26 m/s = 94 km/h, LocalCurv < 0.022, e.g. Spoon & Esses) — NEVER low-speed 1st/2nd-gear hairpins!
    const bool bAllowGt3MaintComp = Car.bGT3 && bInCornerTurn
        && (V > 26.0) && (LocalCurv < 0.022)
        && (!bContinuousFollowActive || ActiveRacecraft.GapErrorM > 0.25)
        && (V <= Goal + 0.20);
    const double Gt3MaintCornerW = bAllowGt3MaintComp
        ? (TourAI::SmoothStepRange(26.0, 32.0, V)
            * TourAI::SmoothStepRange(0.35, 0.72, RLatPre)
            * (1.0 - TourAI::SmoothStepRange(1.4, 2.8, -FilteredCmdAccelMps2)))
        : 0.0;
    const double Gt3CornerEngineDragN = Gt3MaintCornerW * FMath::Lerp(540.0, 420.0, FMath::Clamp((V - 26.0) / 34.0, 0.0, 1.0));
    const double Force = Car.Mass * FilteredCmdAccelMps2 + Car.Resistance(V) + GravityResistN + CornerScrubDragN + Gt3CornerEngineDragN;

    // Reserve grip for actual lateral force. Planned curvature can exceed
    // available grip before turn-in, when braking is still possible and necessary.
    const double RLat = RLatPre;
    const double EllipseShare = FMath::Pow(FMath::Max(0., 1. - RLat * RLat), Profile.TrailBrakeExponent);

    // --- Pillar 3: 3-Zone Smooth Longitudinal Pedal Controller ---
    // Zone 1 (Lift-and-Coast / Engine-Braking Feathering): physical GT3 lift-off engine braking + aero drag
    // absorbs mild straight-line closing deceleration cleanly on throttle modulation alone (0 brake tap!),
    // while tapering tightly inside corners so flowing bends (Suzuka Esses/Spoon/T2) keep crisp
    // trail-brake -> maintenance-throttle transition without a wide 0/0 coasting deadband.
    // Zone 2 (Proportional Jerk-Limited Trail-Brake): smoothly engages mechanical brakes from 0 once
    // demand exceeds threshold, preserving 100% full braking in heavy straight braking zones.
    // Zone 3 (Strict Emergency Gate): TTC < 0.75 s only.
    constexpr double ForceDeadbandN = 35.0;
    const double EngineCoastN = Car.bGT3
        ? FMath::Lerp(1050.0, 600.0, FMath::Clamp((V - 20.0) / 55.0, 0.0, 1.0))
        : (Car.bUltra ? 260.0 : ForceDeadbandN);
    const bool bAlreadyBraking = bHasDriven && (PrevBrake > 0.015);
    const double BrakeOnsetHysN = bAlreadyBraking
        ? 80.0 : (bInCornerTurn ? 320.0 : 220.0);
    // Apply physical lift-and-coast Zone 1 when following a lead car on non-braking sections (preventing
    // micro brake-tap chatter for mild -1.35 m/s^2 closing adjustments), while smoothly fading Zone 1 out
    // whenever the route plan itself demands corner trail-braking (-AccelPlan > 0.8 m/s^2) or strong decel!
    const double PlanBrakeW = TourAI::SmoothStepRange(0.8, 2.4, -AccelPlan);
    const double CmdBrakeW = TourAI::SmoothStepRange(2.2, 4.4, -FilteredCmdAccelMps2);
    const double StrongBrakeW = FMath::Max(PlanBrakeW, CmdBrakeW);
    const double FollowZone1W = bContinuousFollowActive
        ? FMath::Clamp(ActiveRacecraft.FollowLaneWeight, 0.0, 1.0)
        : 0.0;
    const double FullCoastThresholdN = FMath::Lerp(EngineCoastN + BrakeOnsetHysN, ForceDeadbandN, StrongBrakeW);
    const double Zone1BrakeThresholdN = bEmergencyFollowCap
        ? ForceDeadbandN
        : FMath::Lerp(ForceDeadbandN, FullCoastThresholdN, FollowZone1W);

    double BrakeCapN = Car.BrakeCapacityN(V) * ThermalGripScale * ThermalConservatism;
    if (LiveDraft > 0.01 && (Car.bUltra || Car.BrakeTorqueFrontNm > 0.))
    {
        TourBrakePlanner::FBrakeEnvelope DraftBrakeEnv = Car.BuildBrakeEnvelope();
        DraftBrakeEnv.BrakeUse = 1.0;
        DraftBrakeEnv.DownforceUse = DirtyAirDownforceScale;
        const auto DraftDecel = TourBrakePlanner::DecelAtSpeed(DraftBrakeEnv, V, 1.0);
        BrakeCapN = FMath::Max(1000., (DraftDecel.FrontTireN + DraftDecel.RearTireN) * ThermalGripScale * ThermalConservatism);
    }
    const double RawBrake = (Force < -Zone1BrakeThresholdN)
        ? FMath::Clamp((-Force - Zone1BrakeThresholdN) / BrakeCapN, 0., Profile.MaxBrakePedal) : 0.;
    const double EarlyShedShare = FMath::Clamp(1. - 1.12 * RLat, 0., 1.);
    // Physical overspeed trail-braking safeguard: scale overspeed rescue ceiling by the driver's
    // skill/personality TrailBrakeBlend so Medium/High drivers seamlessly shed overspeed through
    // tightening bends (Suzuka T2/Spoon, Spa La Source) instead of coasting, while Low and
    // PrecisionPace preserve authentic tier/personality differentiation at moderate (+2 m/s) overspeed.
    const double FollowBrakeRescue = bContinuousFollowActive
        ? TourAI::SmoothStepRange(3.5, 7.5, -ActiveRacecraft.FollowAccelCmdMps2) : 0.0;
    const double SkillRescueCap = FMath::Clamp(Profile.TrailBrakeBlend * 1.18, 0.22, 1.0);
    const double OverspeedRescueBlend = FMath::Max(
        FMath::Clamp((V - Goal - 0.65) / 1.60, 0., 1.) * SkillRescueCap,
        FollowBrakeRescue);
    const double SevereOverspeedW = FMath::Max(
        FMath::Clamp((V - Goal - 2.40) / 1.80, 0., 1.),
        FollowBrakeRescue);
    const double EffectiveTrailExp = FMath::Lerp(Profile.TrailBrakeExponent, 0.50, SevereOverspeedW);
    const double RescueEllipseShare = FMath::Pow(FMath::Max(0., 1. - RLat * RLat), EffectiveTrailExp);
    const double EffectiveTrailBlend = FMath::Lerp(
        Profile.TrailBrakeBlend, FMath::Max(SkillRescueCap, SevereOverspeedW), OverspeedRescueBlend);
    const double ActiveTrailShare = FMath::Lerp(EarlyShedShare, RescueEllipseShare, EffectiveTrailBlend);
    // Overspeed increases force demand only, never the lateral grip budget (except true Zone 3
    // TTC < 0.75 s anti-rear-end emergency or severe > 3.5 m off-line washout recovery).
    const double EmergencyTrailFloor = bEmergencyFollowCap
        ? FMath::Lerp(1.0, 0.70, FMath::Clamp((RLat - 0.45) / 0.45, 0., 1.)) : 0.;
    const double BrakeCeiling = Profile.MaxBrakePedal * FMath::Max3(ActiveTrailShare, EmergencyTrailFloor, FMath::Max(WashoutBrakeFloor, EdgeBrakeFloor));

    const double RearBrakeScale = FMath::Clamp((Profile.SlipReserveStartRad + .055 - FMath::Abs(RearSlip)) / .06, .35, 1.);
    const double FrontBrakeRelief = (bInCornerTurn && V > 12. && RLat > 0.72
        && FilteredFrontSlipAbs > Profile.PeakFrontSlipRad)
        ? FMath::Clamp((Profile.PeakFrontSlipRad * 1.45 - FilteredFrontSlipAbs) / (Profile.PeakFrontSlipRad * 0.45), 0.55, 1.0) : 1.0;
    double TargetBrake = FMath::Min(RawBrake, BrakeCeiling) * RearBrakeScale * FrontBrakeRelief;
    if (bShiftActive && PrevBrake > 0.05)
    {
        // Damp high-frequency brake modulation right across a gearbox downshift engagement window.
        TargetBrake = FMath::Lerp(TargetBrake, PrevBrake, 0.65);
    }

    // --- Progressive friction-circle exit throttle modulation ---
    // Only limit exit throttle when available drive force can actually exceed remaining driven-axle
    // friction-circle grip (low-speed corners) or when actual rear slip approaches oversteer reserve.
    // Preserves full 100% flat-out throttle through high-speed aero sweepers (Farm, Woodcote, Chapel).
    const double HighLatBlend = FMath::Clamp((RLat - .68) / .32, 0., 1.);
    const double ExitShare = FMath::Sqrt(FMath::Max(0., 1. - FMath::Square(RLat * .92)));
    const double RearDownN = 0.5 * 1.225 * V * V * Car.BaseClA * Profile.DownforceUse * (1. - Car.FrontAeroBalance);
    const double DrivenLoadN = Car.Mass * 9.81 * Car.DrivenGripFraction + RearDownN;
    const double AttackExitGripUse = (bAttackPushActive && (!EffectiveThermal.bValid || EffectiveThermal.RearMaxFlashC < 122.0))
        ? FMath::Min(0.985, Profile.ThrottleGripUse * 1.03) : Profile.ThrottleGripUse;
    const double DrivenGripN = FMath::Max(1000., DrivenLoadN * Car.DriveGrip * AttackExitGripUse);
    const double DriveExcessRatio = Car.Drive(V) / DrivenGripN;
    // Scale traction modulation by whether the engine actually has surplus torque over remaining rear grip.
    const double SurplusBlend = FMath::Clamp((DriveExcessRatio - FMath::Max(0.25, ExitShare)) / 0.45, 0., 1.);
    const double TractionMod = FMath::Lerp(1., FMath::Max(0.40, ExitShare), HighLatBlend * SurplusBlend);
    // React to rear-axle oversteer slip (and overall slip on AWD), with thermal flash stabilization
    // when rear flash skin exceeds 128 C so high-rear-weight cars arrest wheelspin before sliding wide.
    const double ThrottleSlip = Car.bGT3 ? FMath::Max(FMath::Abs(RearSlip), Slip * 0.55) : Stress;
    const double RearFlashHeatW = EffectiveThermal.bValid
        ? TourAI::SmoothStepRange(122.0, 152.0, EffectiveThermal.RearMaxFlashC) : 0.0;
    // Direct thermal flash-spin torque cap: when rear flash skin exceeds 130 C while cornering,
    // smoothly cap exit torque before runaway 170-215 C wheelspin washes rear-heavy cars onto outer kerb lips.
    // Strictly 1.00 on cool/normal tires (< 130 C) and on straights!
    const double RearFlashLatFloor = (EffectiveThermal.bValid && EffectiveThermal.RearMaxFlashC > 135.0) ? 0.22 : 0.48;
    const double RearFlashTorqueCap = (Car.bGT3 && EffectiveThermal.bValid && EffectiveThermal.RearMaxFlashC > 130.0 && RLat > RearFlashLatFloor)
        ? FMath::Lerp(1.0, 0.38,
            TourAI::SmoothStepRange(130.0, 156.0, EffectiveThermal.RearMaxFlashC)
            * TourAI::SmoothStepRange(RearFlashLatFloor, 0.72, RLat))
        : 1.0;
    const double SlipGain = FMath::Lerp(6.5, 10.5, RearFlashHeatW);
    const double SlipStartRad = Profile.SlipReserveStartRad - 0.008 - 0.018 * RearFlashHeatW;
    // Wave 1 Item 326: Closed-loop GT3 rear-flash thermal & slip throttle clamp.
    // Strictly 1.00 below 132.0 C (0.000 s/lap solo impact). Above 132.0 C with |alpha_R| > 0.075 rad,
    // smoothly scales throttle by clamp(1.0 - 0.014 * (T_flashR - 132.0), 0.35, 1.0).
    double RearFlashStabilityThrottleScale = 1.0;
    if (bRearFlashHot && ExcessThermalRearSlipRad > 0.0)
    {
        const double FormulaScale = FMath::Clamp(
            1.0 - RearFlashStabilityCal::ThrottleSlopePerC
                * (EffectiveThermal.RearMaxFlashC - RearFlashStabilityCal::FlashOnsetC),
            RearFlashStabilityCal::ThrottleMinScale, 1.0);
        const double SlipEngageW = TourAI::SmoothStepRange(
            RearFlashStabilityCal::RearSlipOnsetRad,
            RearFlashStabilityCal::RearSlipFullRad,
            AbsRearSlipRad);
        RearFlashStabilityThrottleScale = FMath::Lerp(1.0, FormulaScale, SlipEngageW);
    }
    double EffectiveYawThrottleFloor = HighSpeedYawGuardCal::ThrottleFloorScale;
    if (!Car.bGT3 && HighSpeedYawGuardW > HighSpeedYawGuardCal::PowerNormEngageGuardW)
    {
        const double CarPowerW = FMath::Max(Car.Power, Car.AvailableDCWatts);
        const double PowerToWeightWPerKg = CarPowerW / FMath::Max(100.0, Car.Mass);
        const double PowerNormRatio = FMath::Clamp(
            HighSpeedYawGuardCal::RefRoadPowerToWeightWPerKg / FMath::Max(1.0, PowerToWeightWPerKg),
            HighSpeedYawGuardCal::PowerNormMinRatio, 1.0);
        const double PowerNormFloor = FMath::Max(
            HighSpeedYawGuardCal::PowerNormMinThrottleFloor,
            HighSpeedYawGuardCal::ThrottleFloorScale * PowerNormRatio);
        const double PowerNormBlend = TourAI::SmoothStepRange(
            HighSpeedYawGuardCal::PowerNormEngageGuardW,
            HighSpeedYawGuardCal::PowerNormFullGuardW,
            HighSpeedYawGuardW);
        EffectiveYawThrottleFloor = FMath::Lerp(
            HighSpeedYawGuardCal::ThrottleFloorScale, PowerNormFloor, PowerNormBlend);
    }
    const double HighSpeedOversteerThrottleScale = FMath::Lerp(1.0, EffectiveYawThrottleFloor, HighSpeedYawGuardW);
    const double SlipThrottleScale = FMath::Clamp(1. - FMath::Max(0., ThrottleSlip - SlipStartRad) * SlipGain, 0., 1.)
        * RearFlashTorqueCap * RearFlashStabilityThrottleScale * HighSpeedOversteerThrottleScale;
    const double FrontPushLift = (OutwardErrM > 0.95 && (FrontUndersteerExcessRad > 0.012 || FMath::Abs(FrontSlip) > Profile.PeakFrontSlipRad))
        ? FMath::Clamp(1. - (OutwardErrM - 0.95) * 0.50, 0.25, 1.0) : 1.0;
    // Strict mutual-exclusion interlock: never overlap slewed brake & throttle across binary brake-priority deadzones.
    const bool bBrakeInterlock = (TargetBrake > 0.005) || (bHasDriven && PrevBrake > 0.002);
    double RawPedal = (bBrakeInterlock || Force <= ForceDeadbandN) ? 0. : Car.Pedal(Force - ForceDeadbandN, V);
    // Compensate powertrain BoP / shift-cut deficit cleanly when accelerating below planned target speed.
    if (!bBrakeInterlock && AccelPlan >= -0.05 && V < Goal - 0.6 && RawPedal > 0.35)
        RawPedal = FMath::Clamp(RawPedal + FMath::Clamp((Goal - V - 0.6) * 0.18, 0., 0.35), 0., 1.);
    const double MistakeThrottleScale = FMath::Clamp(ActiveRacecraft.MistakeExitThrottleScale, 0.58, 1.0);
    double TargetThrottle = RawPedal * TractionMod * SlipThrottleScale * FrontPushLift * TrackEdgeThrottleScale * MistakeThrottleScale;
    // Option B: Smooth gravel-escape throttle modulation (strictly 0 ops on asphalt/kerbs).
    // Caps excessive throttle to prevent RWD wheelspin digging while preserving steady straight escape.
    if (ActiveGravelFraction > AiSurfaceActiveThreshold)
    {
        const double GravelCap = FMath::Lerp(1.0, AiGravelThrottleCap, ActiveGravelFraction);
        TargetThrottle = FMath::Min(TargetThrottle, GravelCap);
        if (!bBrakeInterlock && TargetBrake <= 0.01 && V < AiGravelEscapeSpeedMps)
        {
            const double SmoothEscapeFloor = FMath::Min(GravelCap, 0.35 * ActiveGravelFraction);
            TargetThrottle = FMath::Max(TargetThrottle, SmoothEscapeFloor);
        }
    }

    // Pillar 3: Smooth asymmetric pedal shaping with coast dwell & proportional trail-brake attack
    // (eliminating instant PrevThrottle=0 cliffs, 36/s brake slams, and Throttle<->Brake staccato chatter!).
    if (!bHasDriven)
    {
        PrevThrottle = TargetThrottle;
        PrevBrake = TargetBrake;
        TimeSinceThrottleS = (PrevThrottle > 0.08) ? 0.0 : 1.0;
        TimeSinceBrakeS = (PrevBrake > 0.05) ? 0.0 : 1.0;
        bHasDriven = true;
    }
    else
    {
        if (PrevThrottle > 0.08) TimeSinceThrottleS = 0.0;
        else TimeSinceThrottleS += SafeDt;
        if (PrevBrake > 0.05) TimeSinceBrakeS = 0.0;
        else TimeSinceBrakeS += SafeDt;

        const bool bHeavyBrakingOnset = (TargetBrake > 0.30) && (RawCmdAccelMps2 < -6.0);
        const bool bWasOnThrottle = PrevThrottle > (bContinuousFollowActive ? 0.03 : 0.05);
        if (TargetBrake > 0.01)
        {
            if (bEmergencyFollowCap || !bContinuousFollowActive || bHeavyBrakingOnset)
            {
                PrevThrottle = 0.;
            }
            else
            {
                // Smoothly lift throttle off before mechanical brake builds during following (zero overlap!).
                PrevThrottle = FMath::Max(0., PrevThrottle - 28.0 * SafeDt);
                if (PrevThrottle < 0.02) PrevThrottle = 0.;
            }
        }
        else
        {
            const double ThrottleRate = TargetThrottle > PrevThrottle ? Profile.ThrottleRampPerS : 22.0;
            const double MaxThrottleStep = ThrottleRate * SafeDt;
            PrevThrottle = FMath::Clamp(PrevThrottle + FMath::Clamp(TargetThrottle - PrevThrottle, -MaxThrottleStep, MaxThrottleStep), 0., 1.);
        }

        // Short corner-following coast dwell (60 ms) suppresses tiny mid-corner Throttle->Brake->Throttle noise
        // (< 0.08 pedal) during pack following without muting genuine light trail-braking into dead coast!
        const bool bCornerCoastDwell = bContinuousFollowActive && bInCornerTurn && !bEmergencyFollowCap
            && (AccelPlan > -3.5) && (ActiveRacecraft.LeadAccelMps2 > -3.5)
            && (TimeSinceThrottleS < 0.06) && (TargetBrake < 0.08);
        const double EffectiveTargetBrake = ((bWasOnThrottle || bCornerCoastDwell) && !bEmergencyFollowCap)
            ? 0. : TargetBrake;
        // During active mid-corner trail-braking, damp small upward brake-pedal ripples so road
        // roughness / camber bumps never cause monotonic trail-off reversals, while preserving crisp
        // brake attack on straight entry or genuine corner re-braking.
        const bool bSmallMidCornerRipple = bInCornerTurn && !bEmergencyFollowCap
            && PrevBrake > 0.03 && EffectiveTargetBrake > PrevBrake
            && (EffectiveTargetBrake - PrevBrake) < 0.12;
        const double CornerBrakeAttack = bContinuousFollowActive
            ? FMath::Lerp(3.2, 7.2, FMath::Clamp(EffectiveTargetBrake / 0.55, 0.0, 1.0))
            : 10.0;
        const double HeavyBrakeBoost = TourAI::SmoothStepRange(6.0, 11.0, -RawCmdAccelMps2);
        const double NonEmergCornerAttack = FMath::Lerp(CornerBrakeAttack, 15.0, HeavyBrakeBoost);
        const double BrakeAttackRate = bEmergencyFollowCap ? 26.0
            : (bSmallMidCornerRipple ? 1.8 : (bInCornerTurn ? NonEmergCornerAttack : 20.0));
        const double BrakeRate = EffectiveTargetBrake > PrevBrake ? BrakeAttackRate : Profile.BrakeReleaseRatePerS;
        const double MaxBrakeStep = BrakeRate * SafeDt;
        PrevBrake = FMath::Clamp(PrevBrake + FMath::Clamp(EffectiveTargetBrake - PrevBrake, -MaxBrakeStep, MaxBrakeStep), 0., 1.);
        if (PrevBrake < 0.002 && EffectiveTargetBrake <= 0.002) PrevBrake = 0.;
        if (PrevBrake > 0.) PrevThrottle = 0.;
        if (PrevBrake >= 0.50) SteadyBrakeTimeS += SafeDt;
        else if (PrevBrake < 0.35) SteadyBrakeTimeS = 0.;
    }

    Throttle = float(PrevThrottle);
    Brake = float(PrevBrake);

    // Populate per-tick controller telemetry.
    LastTelemetry.PlannedSpeedMps = VPlan;
    LastTelemetry.GoalSpeedMps = Goal;
    LastTelemetry.LateralUtilRatio = RLat;
    LastTelemetry.TrailBrakeShare = ActiveTrailShare;
    LastTelemetry.RearSlipRad = RearSlip;
    LastTelemetry.FrontSlipRad = FrontSlip;
    LastTelemetry.CountersteerRad = CountersteerRad;
    LastTelemetry.LateralOffsetM = AppliedOffsetM;
    LastTelemetry.CurvatureInvM = LocalCurv;
    LastTelemetry.Confidence = Confidence;
    LastTelemetry.OffLineSpeedCapMps = OffLineSpeedCap;
    LastTelemetry.RacecraftSpeedCapMps = AppliedRacecraftCap;
    LastTelemetry.RacecraftState = ActiveRacecraft.bActive ? ActiveRacecraft.State : 0;
    LastTelemetry.bTrailBraking = (Brake > .05f) && (FMath::Abs(Steering) > .08f) && (RLat > .12);
    LastTelemetry.bOffLineBrakeCompActive = bOffLineBrakeComp;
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
}
