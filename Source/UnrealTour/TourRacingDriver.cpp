#include "TourRacingDriver.h"
#include "Vehicle/Physics/UltraDrive.h"
#include "Vehicle/Physics/TourBrakeGrip.h"
#include "Vehicle/Physics/TourBrakeHardware.h"
#include "Vehicle/Physics/TourBrakeModes.h"
#include "Vehicle/Physics/TourBrakePlanner.h"
#include "Track/CircuitLayout.h"
#include "Track/TourTrackRegistry.h"

namespace TourDrive
{
namespace
{
FVector2D Right(FVector2D T) { return FVector2D(-T.Y, T.X); }

// Build per-knot track geometry and inside apex-kerb masks (metres) from the active circuit survey.
void BuildCircuitInputs(const FRoute& Road, TArray<FVector2D>& OutCenterPointsM,
    TArray<double>& OutCenterStationsM, TArray<double>& OutHalfWidthsM,
    TArray<double>& OutLeftKerbBonus, TArray<double>& OutRightKerbBonus)
{
    const int32 N = Road.Points.Num() - 1;
    OutCenterPointsM.SetNum(N);
    OutCenterStationsM.SetNum(N + 1);
    OutHalfWidthsM.SetNum(N);
    OutLeftKerbBonus.Init(0., N);
    OutRightKerbBonus.Init(0., N);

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

    // Match the exact inside apex-kerb intervals in CircuitRoad.cpp / TourCircuitSurvey::KerbRumbleAt
    // (Entry + 6.0 m to Exit - 6.0 m, blended smoothly over 6.5 m).
    constexpr double KerbInsetM = 6.0;
    constexpr double KerbBlendM = 6.5;
    for (int32 I = 0; I < N; ++I)
    {
        const double S = OutCenterStationsM[I];
        for (const auto& Bend : ActiveSurvey->Bends)
        {
            if (!Bend.bHasInnerKerb) continue;
            const double StartM = Bend.EntryCm * .01 + KerbInsetM;
            const double EndM = Bend.ExitCm * .01 - KerbInsetM;
            if (EndM <= StartM) continue;
            if (S > StartM - KerbBlendM && S < EndM + KerbBlendM)
            {
                const double W = FMath::SmoothStep(StartM - KerbBlendM, StartM, S)
                    * (1. - FMath::SmoothStep(EndM, EndM + KerbBlendM, S));
                if (Bend.SignedAngleRad > 0.)
                    OutRightKerbBonus[I] = FMath::Max(OutRightKerbBonus[I], W);
                else
                    OutLeftKerbBonus[I] = FMath::Max(OutLeftKerbBonus[I], W);
            }
        }
    }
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
        // Aggressive / Late-Braker: attacks braking zones deeper, trails brake
        // further into turn-in, hugs inside apex kerbs, sharper turn-in response,
        // and commits assertively to inside dive passes with tighter gaps.
        P.EdgeMarginDeltaM = -0.25;
        P.ApexKerbDeltaM = 0.28;
        P.ExitCurvatureWeightDelta = -0.35;
        P.BrakeUseScale = 1.05;
        P.LateralUseScale = 1.015;
        P.ThrottleGripUseScale = 0.96;
        P.TrailBrakeExponentDelta = -0.14;
        P.TrailBrakeBlendDelta = 0.25;
        P.TrailBrakeYawTrimScale = 1.25;
        P.MaxBrakePedalScale = 1.05;
        P.BrakeAnticipationScale = 0.85;
        P.ThrottleRampScale = 1.20;
        P.BrakeReleaseRateScale = 1.20;
        P.SteerBandwidthScale = 1.18;
        P.LookaheadScale = 0.92;
        P.SlipReserveDeltaRad = 0.010;
        P.CountersteerScale = 1.10;
        P.FollowingGapTimeS = 0.45;
        P.MinFollowGapM = 6.5;
        P.OvertakeCommitThresholdMps = 0.60;
        P.InsideDiveBias = 0.80;
        P.DefenseAssertiveness = 0.72;
        P.SideBySideClearanceM = 0.90;
        break;

    case EAIPersonality::PrecisionPace:
        // Smooth / Exit-Focused: brakes slightly earlier in a straight line to
        // settle the chassis, squares off corners with stronger late-apex weighting
        // for superior corner-exit traction, silky steering/throttle ramps, and
        // disciplined outside/switchback overtaking with generous side-by-side room.
        P.EdgeMarginDeltaM = 0.22;
        P.ApexKerbDeltaM = -0.15;
        P.ExitCurvatureWeightDelta = 0.50;
        P.BrakeUseScale = 0.92;
        P.LateralUseScale = 1.00;
        P.ThrottleGripUseScale = 1.08;
        P.TrailBrakeExponentDelta = 0.18;
        P.TrailBrakeBlendDelta = -0.18;
        P.TrailBrakeYawTrimScale = 0.72;
        P.MaxBrakePedalScale = 0.93;
        P.BrakeAnticipationScale = 1.20;
        P.ThrottleRampScale = 0.76;
        P.BrakeReleaseRateScale = 0.80;
        P.SteerBandwidthScale = 0.80;
        P.LookaheadScale = 1.10;
        P.SlipReserveDeltaRad = -0.008;
        P.CountersteerScale = 0.92;
        P.FollowingGapTimeS = 0.68;
        P.MinFollowGapM = 8.5;
        P.OvertakeCommitThresholdMps = 1.30;
        P.InsideDiveBias = -0.60;
        P.DefenseAssertiveness = 0.45;
        P.SideBySideClearanceM = 1.20;
        break;

    case EAIPersonality::Balanced:
    default:
        break;
    }
    return P;
}

TourBrakePlanner::FRacingLineConfig FAIDifficultyProfile::ToLineConfig(double VehicleHalfWidthM) const
{
    TourBrakePlanner::FRacingLineConfig C;
    C.VehicleHalfWidthM = VehicleHalfWidthM;
    C.EdgeMarginM = EdgeMarginM;
    C.MaxOffsetM = MaxOffsetM;
    C.ApexKerbAllowanceM = ApexKerbAllowanceM;
    C.ExitCurvatureWeight = ExitCurvatureWeight;
    C.CorridorBlend = CorridorBlend;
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
    FAIDifficultyProfile P;
    P.Tier = Difficulty;
    switch (Difficulty)
    {
    case EAIDifficulty::Low:
        // Conservative amateur/novice driver: stays closer to centerline, leaves ~24%
        // friction-circle margin, minimal trail-braking, gentler pedals, slight human wander.
        P.EdgeMarginM = 2.60;
        P.MaxOffsetM = 3.10;
        P.ApexKerbAllowanceM = 0.0;
        P.ExitCurvatureWeight = 0.30;
        P.CorridorBlend = 0.72;
        P.LateralUse = 0.72;
        P.BrakeUse = 0.70;
        P.DownforceUse = 0.55;
        P.ThrottleGripUse = 0.74;
        P.TrailBrakeExponent = 1.35;
        P.TrailBrakeBlend = 0.15;
        P.TrailBrakeYawTrimGain = 0.05;
        P.MaxBrakePedal = 0.78;
        P.BrakeAnticipationS = 0.16;
        P.ThrottleRampPerS = 1.80;
        P.BrakeReleaseRatePerS = 4.00;
        P.SteerBandwidthHz = 8.50;
        P.LookaheadTimeS = 0.58;
        P.MinLookaheadM = 10.5;
        P.MaxLookaheadM = 44.0;
        P.YawDampGain = 0.18;
        P.StanleyGainPerS = 0.05;
        P.CountersteerGain = 0.45;
        P.RearSlipDeadbandRad = 0.060;
        P.FrontWashoutLimitGain = 0.30;
        P.PeakFrontSlipRad = 0.195;
        P.SlipReserveStartRad = 0.075;
        P.RecoveryStartM = 0.90;
        P.PaceJitterAmplitude = 0.025;
        P.LineJitterAmplitudeM = 0.28;
        break;

    case EAIDifficulty::High:
        // Pro GT3/track driver: aggressive out-in-out geometry using full track width and
        // strategic apex kerb proximity, full friction-ellipse trail-braking, near-limit
        // cornering & early progressive throttle with active slip/countersteer stabilization.
        P.EdgeMarginM = 0.90;
        P.MaxOffsetM = 4.85;
        P.ApexKerbAllowanceM = 0.45;
        P.ExitCurvatureWeight = 0.95;
        P.CorridorBlend = 1.00;
        P.LateralUse = 0.935;
        P.BrakeUse = 0.93;
        P.DownforceUse = 0.91;
        P.ThrottleGripUse = 0.96;
        P.TrailBrakeExponent = 0.50;
        P.TrailBrakeBlend = 1.00;
        P.TrailBrakeYawTrimGain = 0.42;
        P.MaxBrakePedal = 1.00;
        P.BrakeAnticipationS = 0.11;
        P.ThrottleRampPerS = 8.50;
        P.BrakeReleaseRatePerS = 10.00;
        P.SteerBandwidthHz = 24.00;
        P.LookaheadTimeS = 0.45;
        P.MinLookaheadM = 8.5;
        P.MaxLookaheadM = 37.0;
        P.YawDampGain = 0.22;
        P.StanleyGainPerS = 0.15;
        P.CountersteerGain = 1.05;
        P.RearSlipDeadbandRad = 0.042;
        P.FrontWashoutLimitGain = 1.00;
        P.PeakFrontSlipRad = 0.155;
        P.SlipReserveStartRad = 0.118;
        P.RecoveryStartM = 0.95;
        P.PaceJitterAmplitude = 0.0;
        P.LineJitterAmplitudeM = 0.0;
        break;

    case EAIDifficulty::Medium:
    default:
        // Experienced club/sim racer: clean out-in-out line (>=1.80 m edge clearance),
        // ~88% friction-circle utilization, moderate trail-braking, consistent lap pace.
        P.EdgeMarginM = 1.80;
        P.MaxOffsetM = 4.75;
        P.ApexKerbAllowanceM = 0.0;
        P.ExitCurvatureWeight = 0.65;
        P.CorridorBlend = 1.00;
        P.LateralUse = 0.82;
        P.BrakeUse = 0.82;
        P.DownforceUse = 0.74;
        P.ThrottleGripUse = 0.85;
        P.TrailBrakeExponent = 0.78;
        P.TrailBrakeBlend = 0.55;
        P.TrailBrakeYawTrimGain = 0.22;
        P.MaxBrakePedal = 0.90;
        P.BrakeAnticipationS = 0.12;
        P.ThrottleRampPerS = 3.50;
        P.BrakeReleaseRatePerS = 6.00;
        P.SteerBandwidthHz = 16.00;
        P.LookaheadTimeS = 0.50;
        P.MinLookaheadM = 9.0;
        P.MaxLookaheadM = 40.0;
        P.YawDampGain = 0.20;
        P.StanleyGainPerS = 0.10;
        P.CountersteerGain = 0.72;
        P.RearSlipDeadbandRad = 0.050;
        P.FrontWashoutLimitGain = 0.65;
        P.PeakFrontSlipRad = 0.175;
        P.SlipReserveStartRad = 0.095;
        P.RecoveryStartM = 0.92;
        P.PaceJitterAmplitude = 0.005;
        P.LineJitterAmplitudeM = 0.04;
        break;
    }
    return P;
}

FAIDifficultyProfile FAIDifficultyProfile::ApplyPersonality(EAIPersonality Personality) const
{
    if (Personality == EAIPersonality::Balanced) return *this;
    const FAIPersonalityProfile Mod = FAIPersonalityProfile::ForPersonality(Personality);
    FAIDifficultyProfile Out = *this;
    Out.EdgeMarginM = FMath::Clamp(EdgeMarginM + Mod.EdgeMarginDeltaM, 0.70, 3.00);
    if (Tier == EAIDifficulty::High && Personality == EAIPersonality::PrecisionPace)
        Out.MaxOffsetM = FMath::Min(MaxOffsetM, 4.65);
    Out.ApexKerbAllowanceM = FMath::Clamp(ApexKerbAllowanceM + Mod.ApexKerbDeltaM, 0.0, 0.65);
    Out.ExitCurvatureWeight = FMath::Clamp(ExitCurvatureWeight + Mod.ExitCurvatureWeightDelta, 0.25, 1.45);
    Out.BrakeUse = FMath::Clamp(BrakeUse * Mod.BrakeUseScale, 0.62, 0.965);
    Out.LateralUse = FMath::Clamp(LateralUse * Mod.LateralUseScale, 0.68, 0.945);
    Out.ThrottleGripUse = FMath::Clamp(ThrottleGripUse * Mod.ThrottleGripUseScale, 0.70, 0.985);
    Out.TrailBrakeExponent = FMath::Clamp(TrailBrakeExponent + Mod.TrailBrakeExponentDelta, 0.45, 1.50);
    Out.TrailBrakeBlend = FMath::Clamp(TrailBrakeBlend + Mod.TrailBrakeBlendDelta, 0.10, 1.00);
    Out.TrailBrakeYawTrimGain = FMath::Clamp(TrailBrakeYawTrimGain * Mod.TrailBrakeYawTrimScale, 0.04, 0.55);
    Out.MaxBrakePedal = FMath::Clamp(MaxBrakePedal * Mod.MaxBrakePedalScale, 0.72, 1.00);
    Out.BrakeAnticipationS = FMath::Clamp(BrakeAnticipationS * Mod.BrakeAnticipationScale, 0.075, 0.22);
    Out.ThrottleRampPerS = FMath::Clamp(ThrottleRampPerS * Mod.ThrottleRampScale, 1.40, 11.0);
    Out.BrakeReleaseRatePerS = FMath::Clamp(BrakeReleaseRatePerS * Mod.BrakeReleaseRateScale, 3.00, 13.0);
    Out.SteerBandwidthHz = FMath::Clamp(SteerBandwidthHz * Mod.SteerBandwidthScale, 6.0, 30.0);
    Out.LookaheadTimeS = FMath::Clamp(LookaheadTimeS * Mod.LookaheadScale, 0.36, 0.68);
    Out.SlipReserveStartRad = FMath::Clamp(SlipReserveStartRad + Mod.SlipReserveDeltaRad, 0.065, 0.130);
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
    CgHeightM = 0.45;
    StaticFrontShare = 1.45 / 3.0;
    FrontAeroBalance = 0.44;
    BaseClA = FSpec::DownArea;
    BaseCdA = FSpec::CdA;
    Crr = FSpec::Crr;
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
    // [Rationale] Active braking aero builds with 120 ms actuator lag and retracts during
    // partial-pedal trail-braking; budget 60% effective delta-ClA/CdA in the speed planner
    // so heavy high-speed braking zones stay 100% physically achievable without overshoot.
    static constexpr double ActiveAeroBrakePlanFraction = 0.60;
    BrakeDeltaClA = Profile.Aero.BrakeDeltaClA * ActiveAeroBrakePlanFraction;
    BrakeDeltaCdA = Profile.Aero.BrakeDeltaCdA * ActiveAeroBrakePlanFraction;
    BrakeTorqueFrontNm = TourBrakeHardware::FullPedalTorqueNm(Profile.Hardware, true);
    BrakeTorqueRearNm = TourBrakeHardware::FullPedalTorqueNm(Profile.Hardware, false);
    const TourBrakePlanner::FBrakeEnvelope Env = BuildBrakeEnvelope();
    const double PeakDecel = TourBrakePlanner::DecelAtSpeed(Env, 80., 1.).DecelMps2;
    BrakeForce = Mass * FMath::Max(6., PeakDecel);
}

void FVehicleEnvelope::UseGT3(double GripScale, const TourUltra::FVehicleState& State)
{
    // Physics-coupled Huracan GT3 envelope: 470 kW / 570 Nm V10, 42/58 rear-drive,
    // Pirelli DHE slicks, fixed-wing high downforce (ClA 2.40, CdA 0.95), and
    // FIA cast-iron Brembo 6-piston / 4-piston brake hardware.
    const auto& E = State.Profile;
    bUltra = true;
    bGT3 = true;
    Mass = E.MassKg;
    const auto& Compound = State.Compound;
    const double WetFactor = State.BrakeControllerConfig.bWetMode ? .78 : 1.;
    Grip = Compound.DryMu * GripScale * WetFactor;
    DriveGrip = Grip;
    // Physical rear axle static share (58%) paired with rear aero downforce & dynamic squat in solver.
    DrivenGripFraction = 1. - E.StaticFrontShare;
    AvailableDCWatts = 0.;
    const double R = FMath::Max(.05, E.WheelRadiusM);
    WheelRadiusM = R;
    WheelbaseM = E.WheelbaseM;
    // [Source] Huracan GT3 EVO2 low mid-engine race CG height (~0.38 m).
    CgHeightM = 0.38;
    StaticFrontShare = E.StaticFrontShare;
    FrontAeroBalance = E.FrontAeroBalance;
    BaseClA = E.BaseClA;
    BaseCdA = E.BaseCdA;
    BrakeDeltaClA = 0.; // Fixed GT3 wing (no airbrake)
    BrakeDeltaCdA = 0.;
    LoadRefN = Compound.LoadRefN;
    RearLoadRefN = State.RearLoadRefN;
    LoadSlope = Compound.LoadSlope;
    LoadClampMin = Compound.LoadClampMin;
    LoadClampMax = Compound.LoadClampMax;
    Crr = Compound.RollingCrr;
    DriveForce = E.PeakTorqueNm * E.GearRatios[0] * E.FinalDrive * E.DrivetrainEfficiency / R;
    Power = E.PeakPowerW * E.DrivetrainEfficiency;
    Rolling = Compound.RollingCrr * Mass * 9.81;
    Damping = 0.;
    Drag = .5 * 1.225 * (E.BaseCdA + Compound.RollingCrr * E.BaseClA);
    RedlineMps = 2. * UE_DOUBLE_PI * R * E.RedlineRpm / (60. * E.GearRatios[5] * E.FinalDrive);
    BrakeTorqueFrontNm = TourBrakeHardware::FullPedalTorqueNm(State.BrakeControllerConfig.Hardware, true);
    BrakeTorqueRearNm = TourBrakeHardware::FullPedalTorqueNm(State.BrakeControllerConfig.Hardware, false);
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
    Env.LoadRefN = FMath::Max(100., LoadRefN);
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
    TArray<double> CenterStationsM, HalfWidthsM, LeftKerb, RightKerb;
    BuildCircuitInputs(Road, CenterPointsM, CenterStationsM, HalfWidthsM, LeftKerb, RightKerb);

    const FAIDifficultyProfile HighProfile = FAIDifficultyProfile::ForDifficulty(EAIDifficulty::High);
    const double MaxSpeedMps = SolveTopSpeedMps(Vehicle, CapKph);
    const TourBrakePlanner::FBrakeEnvelope Env = Vehicle.BuildBrakeEnvelope();
    const bool bUse3D = Road.HasNonZeroElevation();
    return TourBrakePlanner::BuildRouteBrakePlan(
        CenterPointsM, CenterStationsM, HalfWidthsM, LeftKerb, RightKerb,
        Env, HighProfile.ToLineConfig(Vehicle.HalfWidth), HighProfile.ToSpeedConfig(0.),
        [&Vehicle](double V) { return Vehicle.Drive(V); },
        [&Vehicle](double V) { return Vehicle.Resistance(V); },
        MaxSpeedMps,
        bUse3D ? &Road.Grades : nullptr,
        bUse3D ? &Road.VerticalCurvInvM : nullptr);
}

void FRacingDriver::Plan(const FRoute& Road, const FVehicleEnvelope& Vehicle, double CapKph,
    EAIDifficulty InDifficulty, EAIPersonality InPersonality)
{
    Car = Vehicle;
    Difficulty = InDifficulty;
    Personality = InPersonality;
    PersonalityProfile = FAIPersonalityProfile::ForPersonality(InPersonality);
    Profile = FAIDifficultyProfile::ForDifficulty(InDifficulty).ApplyPersonality(InPersonality);
    Confidence = 1.;
    SpeedCapKph = CapKph;
    PlanPowerWatts = Car.AvailableDCWatts;
    TargetLateralOffsetM = 0.;
    CurrentLateralOffsetM = 0.;
    ActiveRacecraft = {};
    FilteredSteerRad = 0.;
    PrevThrottle = 0.;
    PrevBrake = 0.;
    TotalDistanceM = 0.;
    bHasDriven = false;
    LastTelemetry = {};

    TArray<FVector2D> CenterPointsM;
    TArray<double> CenterStationsM, LeftKerb, RightKerb;
    BuildCircuitInputs(Road, CenterPointsM, CenterStationsM, CenterHalfWidthsM, LeftKerb, RightKerb);

    const double MaxSpeedMps = SolveTopSpeedMps(Car, SpeedCapKph);
    const TourBrakePlanner::FBrakeEnvelope Env = Car.BuildBrakeEnvelope();
    const bool bUse3D = Road.HasNonZeroElevation();
    SharedPlan = TourBrakePlanner::BuildRouteBrakePlan(
        CenterPointsM, CenterStationsM, CenterHalfWidthsM, LeftKerb, RightKerb,
        Env, Profile.ToLineConfig(Car.HalfWidth), Profile.ToSpeedConfig(0.),
        [this](double V) { return Car.Drive(V); },
        [this](double V) { return Car.Resistance(V); },
        MaxSpeedMps,
        bUse3D ? &Road.Grades : nullptr,
        bUse3D ? &Road.VerticalCurvInvM : nullptr);

    const int32 N = SharedPlan.Samples.Num();
    TArray<FVector> PointsCm;
    PointsCm.Reserve(N);
    LinePointsM.SetNum(N);
    Speed.SetNum(N);
    Curvature.SetNum(N);
    SignedCurvature.SetNum(N);
    for (int32 I = 0; I < N; ++I)
    {
        LinePointsM[I] = SharedPlan.Samples[I].PointM;
        PointsCm.Emplace(LinePointsM[I] * 100., 0.);
        Curvature[I] = SharedPlan.Samples[I].CurvatureInvM;
        SignedCurvature[I] = SharedPlan.Samples[I].SignedCurvatureInvM;
        Speed[I] = SharedPlan.Samples[I].TargetSpeedMps;
    }
    Line.Init(PointsCm, Road.HalfWidth);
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
    TargetLateralOffsetM = FMath::IsFinite(OffsetMeters) ? FMath::Clamp(OffsetMeters, -6.0, 6.0) : 0.;
    LateralOffsetBlendRateMps = FMath::Clamp(FMath::IsFinite(BlendRateMps) ? BlendRateMps : 2.5, 0.25, 10.0);
}

void FRacingDriver::SetRacecraftInput(const FRacecraftInput& Input)
{
    ActiveRacecraft = Input;
    SetLateralOffset(Input.LateralOffsetM, Input.BlendRateMps);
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

void FRacingDriver::UpdateSpeeds()
{
    const int32 N = Curvature.Num();
    if (N < 3 || Speed.Num() != N || LinePointsM.Num() != N) return;

    const double SavedWatts = Car.AvailableDCWatts;
    if (Car.bUltra && PlanPowerWatts > 0.) Car.AvailableDCWatts = PlanPowerWatts;

    const double MaxSpeedMps = SolveTopSpeedMps(Car, SpeedCapKph);
    const TourBrakePlanner::FBrakeEnvelope Env = Car.BuildBrakeEnvelope();
    const TourBrakePlanner::FSpeedProfileConfig SpeedCfg = Profile.ToSpeedConfig(0.);

    TArray<double> SavedGrades, SavedVertK;
    bool bHas3D = false;
    if (SharedPlan.Samples.Num() == N)
    {
        for (int32 I = 0; I < N; ++I)
        {
            if (FMath::Abs(SharedPlan.Samples[I].Grade) > 1.e-6 || FMath::Abs(SharedPlan.Samples[I].VerticalCurvInvM) > 1.e-6)
            {
                bHas3D = true;
                break;
            }
        }
        if (bHas3D)
        {
            SavedGrades.SetNum(N);
            SavedVertK.SetNum(N);
            for (int32 I = 0; I < N; ++I)
            {
                SavedGrades[I] = SharedPlan.Samples[I].Grade;
                SavedVertK[I] = SharedPlan.Samples[I].VerticalCurvInvM;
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
        bHas3D ? &SavedVertK : nullptr);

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
                          float& Steering, float& Throttle, float& Brake, double& TargetKph)
{
    const double SafeDt = FMath::Max(1.e-4, Dt);
    // The line and survey have one-to-one knots, but arc lengths differ.
    const auto Here = Line.Project(Position, RoadEdge);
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

    // Only intervene when tire slip exceeds the tier's normal working window.
    const double Reserve = FMath::Clamp((Stress - Profile.SlipReserveStartRad) * 4.0, 0., .30);
    Confidence = FMath::FInterpTo(Confidence, 1. - Reserve, SafeDt, Reserve > 1. - Confidence ? 6. : .65);

    // Smoothly slew racecraft lateral offset and blend optional low-tier line wander.
    const double MaxOffsetStep = LateralOffsetBlendRateMps * SafeDt;
    CurrentLateralOffsetM += FMath::Clamp(TargetLateralOffsetM - CurrentLateralOffsetM, -MaxOffsetStep, MaxOffsetStep);
    const double StationM = Here.Along * .01;
    TotalDistanceM += V * SafeDt;
    const double WanderM = Profile.LineJitterAmplitudeM > 0.
        ? (Profile.LineJitterAmplitudeM * FMath::Sin(2. * UE_DOUBLE_PI * StationM / 470.))
        : 0.;

    // Rear-axle pursuit with difficulty-tuned preview horizon.
    const double LookM = FMath::Clamp(
        V * Profile.LookaheadTimeS * (.85 + .45 * (1. - Confidence)),
        Profile.MinLookaheadM, Profile.MaxLookaheadM);
    const double LookAlongCm = Here.Along + LookM * 100.;
    const FVector2D LookPoint = Line.At(LookAlongCm);
    const FVector2D LookTangent = (Line.At(LookAlongCm + 200.) - Line.At(LookAlongCm - 200.)).GetSafeNormal();

    // Clamp applied lateral offset against safe track edge clearance at the lookahead station.
    double AppliedOffsetM = CurrentLateralOffsetM + WanderM;
    if (FMath::Abs(AppliedOffsetM) > 1.e-4 && SharedPlan.Samples.Num() == Speed.Num())
    {
        const int32 N = Speed.Num();
        const int32 LookIdx = FMath::Clamp(Line.Project(LookPoint, Here.Edge).Edge, 0, N - 1);
        const double PlanOff = SharedPlan.Samples[LookIdx].LateralOffsetM;
        const double HalfW = CenterHalfWidthsM.IsValidIndex(LookIdx) ? CenterHalfWidthsM[LookIdx] : (Line.HalfWidth * .01);
        // [Rationale] Keep >= 0.85 m between chassis edge and asphalt edge and <= 4.90 m centerline
        // target during lateral avoidance/passing so high-speed slip stays strictly inside track limits.
        constexpr double RacecraftSafeMarginM = 0.85;
        const double SafeBound = FMath::Max(0., FMath::Min(HalfW - Car.HalfWidth - RacecraftSafeMarginM, 4.90));
        const double ClampedTotal = FMath::Clamp(PlanOff + AppliedOffsetM, -SafeBound, SafeBound);
        AppliedOffsetM = ClampedTotal - PlanOff;
    }

    const FVector2D TargetPoint = LookPoint + Right(LookTangent) * (AppliedOffsetM * 100.);
    const FVector2D Delta = TargetPoint - Position + Forward * Rear;
    const double K = 200. * FVector2D::CrossProduct(Forward, Delta) / FMath::Max(1., Delta.SizeSquared());
    const double DesiredYaw = V * K;
    const double YawError = DesiredYaw - YawRate;

    // Active Stanley cross-track error correction + pure-pursuit curvature + yaw damping + countersteer.
    // The Stanley term eliminates steady-state corner widening under trail-braking and aero load.
    const FVector2D LineRight = Right(Here.Tangent);
    const double CrossTrackM = ((Position - Here.Point) | LineRight) * .01 - AppliedOffsetM;
    // Fade Stanley cross-track steering out near peak tire slip so high-G corners never over-steer past peak grip.
    const double StanleyGripFade = FMath::Clamp((.11 - Stress) / .05, 0., 1.);
    const double StanleySteerRad = FMath::Clamp(
        -FMath::Atan2(Profile.StanleyGainPerS * CrossTrackM, FMath::Max(12., V)), -.025, .025) * StanleyGripFade;

    // Active oversteer countersteer beyond normal rear-slip deadband.
    const double ExcessRearSlip = RearSlip - FMath::Clamp(RearSlip, -Profile.RearSlipDeadbandRad, Profile.RearSlipDeadbandRad);
    const double CountersteerRad = Profile.CountersteerGain * ExcessRearSlip;
    double CommandAngleRad = FMath::Atan(WheelbaseM * K) + StanleySteerRad + Profile.YawDampGain * YawError + CountersteerRad;

    // Front-tire washout prevention: clamp steering past peak slick slip angle unless countersteering.
    if (V > 12. && Profile.FrontWashoutLimitGain > 0. && FMath::Abs(ExcessRearSlip) < .03)
    {
        const double ClampedFront = FMath::Clamp(CommandAngleRad,
            FrontVelAngle - Profile.PeakFrontSlipRad,
            FrontVelAngle + Profile.PeakFrontSlipRad);
        CommandAngleRad = FMath::Lerp(CommandAngleRad, ClampedFront, Profile.FrontWashoutLimitGain);
    }

    if (!bHasDriven)
        FilteredSteerRad = CommandAngleRad;
    else
        FilteredSteerRad = FMath::FInterpTo(FilteredSteerRad, CommandAngleRad, SafeDt, Profile.SteerBandwidthHz);

    Steering = float(FMath::Clamp(FMath::RadiansToDegrees(FilteredSteerRad) / FMath::Max(.1, Limit), -1., 1.));

    // Interpolate target speed and planned acceleration along the solved out-in-out profile.
    const int32 N = Speed.Num();
    const int32 I = Here.Edge;
    const int32 J = (I + 1) % N;
    const double DsCm = Line.Stations[I + 1] - Line.Stations[I];
    const double Fraction = (J == 0 && Here.Along == 0.) ? 1. : (Here.Along - Line.Stations[I]) / DsCm;
    const double VPlan = FMath::Lerp(Speed[I], Speed[J], Fraction);
    const double AccelLocal = 50. * (FMath::Square(Speed[J]) - FMath::Square(Speed[I])) / FMath::Max(1., DsCm);

    // Braking anticipation: sample speed slightly ahead to offset hydraulic brake build lag.
    const double AnticipationM = FMath::Clamp(V * Profile.BrakeAnticipationS, 2.0, 12.0);
    const double AheadAlongCm = FMath::Fmod(Here.Along + AnticipationM * 100., Line.Length);
    const int32 AheadEdge = FMath::Clamp(Algo::UpperBound(Line.Stations, AheadAlongCm) - 1, 0, N - 1);
    const int32 AheadNext = (AheadEdge + 1) % N;
    const double AheadFrac = (AheadAlongCm - Line.Stations[AheadEdge]) / FMath::Max(1., Line.Stations[AheadEdge + 1] - Line.Stations[AheadEdge]);
    const double VAhead = FMath::Lerp(Speed[AheadEdge], Speed[AheadNext], AheadFrac);
    const double AccelAhead = (VAhead * VAhead - VPlan * VPlan) / (2. * AnticipationM);
    const double AccelPlan = (VAhead < VPlan) ? FMath::Min(AccelLocal, AccelAhead) : AccelLocal;

    // Deterministic slight pace imperfection (zero at station 0 and zero on High tier).
    const double PaceJitter = Profile.PaceJitterAmplitude > 0.
        ? (1. - Profile.PaceJitterAmplitude * .5 * (1. - FMath::Cos(2. * UE_DOUBLE_PI * StationM / 730.)))
        : 1.;

    // Off-line curvature & braking re-compensation:
    // Taking an inside passing line shrinks corner radius (R_eff = R_opt - d_in),
    // lowering apex speed and requiring an earlier braking point so the passing
    // car stays tight on the inside instead of understeering into the outside car.
    const double LocalCurv = FMath::Lerp(Curvature[I], Curvature[J], Fraction);
    double OffLineSpeedCap = 0.;
    bool bOffLineBrakeComp = false;
    const double ActiveOffsetM = AppliedOffsetM;
    if (FMath::Abs(ActiveOffsetM) > 0.25 && SignedCurvature.Num() == N)
    {
        // Conservative deceleration for backward braking envelope on an inside pass.
        // Entering a corner off-line on the inside sacrifices out-in-out radius widening,
        // shrinking effective radius by ~2.2 * InsideM so the car brakes slightly earlier
        // and stays tight on the inside without understeering into the outside car.
        const double SafeBrakeDecelMps2 = FMath::Max(5.5,
            (Car.BrakeCapacityN(FMath::Max(15., V)) / FMath::Max(100., Car.Mass)) * Profile.BrakeUse * 0.78);
        static constexpr double PreviewDistsM[] = {0., 12., 24., 38., 54., 72., 90., 108.};
        for (double DistM : PreviewDistsM)
        {
            const double SampleCm = FMath::Fmod(Here.Along + DistM * 100., Line.Length);
            const int32 SIdx = FMath::Clamp(Algo::UpperBound(Line.Stations, SampleCm) - 1, 0, N - 1);
            const double Sk = SignedCurvature[SIdx];
            const double AbsK = FMath::Abs(Sk);
            // Positive Sk*Offset means offset is toward the INSIDE of that bend.
            const double InsideM = (Sk * ActiveOffsetM > 0.) ? FMath::Abs(ActiveOffsetM) : 0.;
            if (InsideM > 0.25 && AbsK > 0.0020)
            {
                const double ROpt = 1. / AbsK;
                const double REff = FMath::Max(8.0, ROpt - InsideM * 2.2);
                const double VCornerEff = Speed[SIdx] * FMath::Sqrt(REff / ROpt);
                const double VApproach = FMath::Sqrt(VCornerEff * VCornerEff + 2. * SafeBrakeDecelMps2 * DistM);
                if (OffLineSpeedCap <= 0. || VApproach < OffLineSpeedCap)
                    OffLineSpeedCap = VApproach;
            }
        }
    }

    const double OffsetTrim = 1. - FMath::Clamp(.045 * FMath::Abs(CurrentLateralOffsetM) * FMath::Clamp(LocalCurv * 35., 0., 1.), 0., .15);
    const double Recovery = FMath::Clamp((Here.Distance * .01 - Profile.RecoveryStartM) * .10, 0., .24);
    const double BaseGoal = VPlan * Confidence * (1. - Recovery) * PaceJitter;
    double Goal = BaseGoal * OffsetTrim;
    if (OffLineSpeedCap > 0. && OffLineSpeedCap < BaseGoal)
    {
        bOffLineBrakeComp = true;
        Goal = FMath::Min(Goal, OffLineSpeedCap);
    }
    double AppliedRacecraftCap = 0.;
    if (ActiveRacecraft.bActive && ActiveRacecraft.LongitudinalSpeedCapMps > 0.
        && ActiveRacecraft.LongitudinalSpeedCapMps < Goal)
    {
        Goal = ActiveRacecraft.LongitudinalSpeedCapMps;
        AppliedRacecraftCap = ActiveRacecraft.LongitudinalSpeedCapMps;
    }
    TargetKph = Goal * 3.6;

    // Closed-loop longitudinal force demand.
    // When off-line braking compensation or longitudinal traffic cap is active,
    // prevent a positive nominal AccelPlan from fighting the braking request.
    const double EffectiveAccelPlan = (bOffLineBrakeComp || AppliedRacecraftCap > 0.)
        ? FMath::Min(AccelPlan, 0.) : AccelPlan;
    constexpr double SpeedFeedbackGainPerS = 3.2;
    const double Force = Car.Mass * (EffectiveAccelPlan + SpeedFeedbackGainPerS * (Goal - V)) + Car.Resistance(V);

    // Compute live friction-ellipse lateral utilization ratio r_lat in [0, 1].
    // Use actual measured lateral acceleration + planned racing-line curvature (never transient
    // pursuit-error spikes) so straight-line braking stays full-authority while corner turn-in
    // smoothly tapers brake along the friction ellipse.
    TourBrakePlanner::FBrakeEnvelope PeakLatEnv = Car.BuildBrakeEnvelope();
    PeakLatEnv.LateralUse = 1.0;
    PeakLatEnv.DownforceUse = Profile.DownforceUse;
    const double PeakLatMps2 = FMath::Max(1., TourBrakePlanner::LateralAccelG(PeakLatEnv, V, 1.0) * 9.81);
    const double MeasuredLatMps2 = FMath::Abs(YawRate) * V;
    const double PlannedLatMps2 = V * V * LocalCurv;
    const double LatDemandMps2 = FMath::Max(MeasuredLatMps2, PlannedLatMps2);
    const double RLat = FMath::Clamp(LatDemandMps2 / PeakLatMps2, 0., 1.);
    const double EllipseShare = FMath::Pow(FMath::Max(0., 1. - RLat * RLat), Profile.TrailBrakeExponent);

    // --- Friction-ellipse trail-braking controller ---
    const double BrakeCapN = Car.BrakeCapacityN(V);
    const double RawBrake = FMath::Clamp(-Force / BrakeCapN, 0., Profile.MaxBrakePedal);
    // Low tier sheds brake early as lateral load rises; High tier follows the full friction ellipse.
    const double EarlyShedShare = FMath::Clamp(1. - 1.35 * RLat, 0., 1.);
    const double ActiveTrailShare = FMath::Lerp(EarlyShedShare, EllipseShare, Profile.TrailBrakeBlend);
    // On straights preserve full braking authority; in corners modulate smoothly along the
    // friction ellipse, relaxing cleanly toward MaxBrakePedal only if overspeed recovery is needed.
    const bool bInCornerTurn = LocalCurv > .0015 || FMath::Abs(YawRate) > .08;
    const double OverspeedBlend = FMath::Clamp((V - Goal - .8) / 2.2, 0., 1.);
    const double CornerBrakeLimit = Profile.MaxBrakePedal
        * FMath::Clamp(FMath::Lerp(FMath::Max(.08, ActiveTrailShare), 1., OverspeedBlend), .08, 1.);
    const double BrakeCeiling = bInCornerTurn ? CornerBrakeLimit : Profile.MaxBrakePedal;

    // Gentle front-loading trail-brake trim during turn-in if the nose pushes wide while still decelerating.
    double TrailTrim = 0.;
    const bool bCornerEntry = (AccelPlan < -.30 || V > Goal + .35) && FMath::Abs(Steering) > .06f && RLat > .12 && RLat < .96;
    if (bCornerEntry && Profile.TrailBrakeBlend > .20)
    {
        const double TurnDir = DesiredYaw >= 0. ? 1. : -1.;
        const double UndersteerRate = FMath::Max(0., TurnDir * YawError);
        if (UndersteerRate > .025 && V > Goal - .4)
        {
            TrailTrim = FMath::Min(.32, Profile.TrailBrakeBlend * Profile.TrailBrakeYawTrimGain * UndersteerRate);
        }
    }

    // Only ease brake pressure for rear-axle instability/oversteer (never disarm brakes during
    // front-axle understeer push; ABS already regulates front wheel slip).
    const double RearBrakeScale = FMath::Clamp((Profile.SlipReserveStartRad + .055 - FMath::Abs(RearSlip)) / .06, .35, 1.);
    const double TargetBrake = FMath::Min(RawBrake + TrailTrim, BrakeCeiling) * RearBrakeScale;

    // --- Progressive friction-circle exit throttle modulation ---
    // Only modulate exit throttle when near lateral limit (RLat > 0.62) or tire slip approaches
    // the tier reserve, preserving full 100% throttle on straight exits.
    const double HighLatBlend = FMath::Clamp((RLat - .62) / .38, 0., 1.);
    const double ExitShare = FMath::Sqrt(FMath::Max(0., 1. - FMath::Square(RLat * .94)));
    const double SlipThrottleScale = FMath::Clamp(1. - FMath::Max(0., Stress - (Profile.SlipReserveStartRad - .008)) * 8.5, 0., 1.);
    const double RawPedal = (TargetBrake > .04) ? 0. : Car.Pedal(Force, V);
    const double TractionMod = FMath::Lerp(1., FMath::Max(.30, ExitShare), HighLatBlend * (Car.bGT3 ? .75 : .35));
    const double TargetThrottle = RawPedal * TractionMod * SlipThrottleScale;

    // Asymmetric smooth pedal shaping (instant lift/attack, progressive ramp/release).
    if (!bHasDriven)
    {
        PrevThrottle = TargetThrottle;
        PrevBrake = TargetBrake;
        bHasDriven = true;
    }
    else
    {
        const double ThrottleRate = TargetThrottle > PrevThrottle ? Profile.ThrottleRampPerS : 18.0;
        const double MaxThrottleStep = ThrottleRate * SafeDt;
        PrevThrottle = FMath::Clamp(PrevThrottle + FMath::Clamp(TargetThrottle - PrevThrottle, -MaxThrottleStep, MaxThrottleStep), 0., 1.);

        const double BrakeRate = TargetBrake > PrevBrake ? 18.0 : Profile.BrakeReleaseRatePerS;
        const double MaxBrakeStep = BrakeRate * SafeDt;
        PrevBrake = FMath::Clamp(PrevBrake + FMath::Clamp(TargetBrake - PrevBrake, -MaxBrakeStep, MaxBrakeStep), 0., 1.);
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
}
