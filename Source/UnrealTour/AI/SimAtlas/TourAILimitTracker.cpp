#include "TourAILimitTracker.h"
#include "../../TourRacingDriver.h"
#include "../../TourRoute.h"
#include "../../Track/TourTrackWetness.h"
#include "../../Vehicle/Physics/TourAero.h"
#include "../../Vehicle/Physics/TourBrakePlanner.h"

namespace TourAI
{
namespace SimAtlasTrackerDetail
{
    double ExpAlpha(double Dt, double TauS)
    {
        if (TauS <= 1.e-5) return 1.0;
        return 1.0 - FMath::Exp(-FMath::Max(0.0, Dt) / TauS);
    }

    FVector2D RightVec(const FVector2D& Fwd)
    {
        return FVector2D(-Fwd.Y, Fwd.X);
    }

    double WrapAngleRad(double AngleRad)
    {
        while (AngleRad > UE_DOUBLE_PI) AngleRad -= 2.0 * UE_DOUBLE_PI;
        while (AngleRad < -UE_DOUBLE_PI) AngleRad += 2.0 * UE_DOUBLE_PI;
        return AngleRad;
    }

    // 24 dense lookahead stations spanning 3 m to 440 m (max 20 m step through 100-200 m braking zones
    // and 25 m step through 200-300 m wet zones so fast chicanes like Monza T1/Roggia are NEVER stepped over!).
    inline constexpr int32 NumLookaheadStations = 24;
    inline constexpr double LookaheadDistancesM[NumLookaheadStations] = {
        3.0, 6.0, 10.0, 15.0, 22.0, 30.0, 40.0, 52.0, 66.0, 82.0, 100.0, 120.0,
        140.0, 160.0, 180.0, 200.0, 225.0, 250.0, 275.0, 300.0, 330.0, 360.0, 400.0, 440.0
    };
}

double FTourAILimitTracker::InvertBrakePedalMap(double DesiredEffectivePedal, double Deadzone, double Exponent)
{
    const double Eff = FMath::Clamp(DesiredEffectivePedal, 0.0, 1.0);
    if (Eff <= 1.e-4) return 0.0;
    if (Eff >= 0.9999) return 1.0;
    const double Dead = FMath::Clamp(Deadzone, 0.0, 0.25);
    const double Exp = FMath::Clamp(Exponent, 0.35, 3.0);
    const double X = FMath::Pow(Eff, 1.0 / Exp);
    return FMath::Clamp(Dead + (1.0 - Dead) * X, 0.0, 1.0);
}

double FTourAILimitTracker::ComputeDynamicPeakSlipRad(
    double WheelLoadN, double NominalLoadN, bool bFront, double BasePeakSlipRad)
{
    // Pacejka MF6.2 load-dependent alpha_peak(Fz) anchored to real FVehicleEnvelope SSOT peak slip.
    const double Fz0 = FMath::Max(1000.0, NominalLoadN);
    const double LoadRatio = FMath::Clamp(WheelLoadN / Fz0, 0.40, 2.60);
    const double BaseRad = (BasePeakSlipRad > 0.05) ? BasePeakSlipRad : (bFront ? 0.121 : 0.118);
    const double LoadShiftRad = (bFront ? 0.022 : 0.018) * FMath::Max(0.0, LoadRatio - 1.0);
    return FMath::Clamp(BaseRad + LoadShiftRad, 0.105, 0.165);
}

ESimAtlasTrackLimitTier FTourAILimitTracker::EvaluateTrackLimitTier(
    double AbsCenterLatM, double TrackHalfWidthM, double CarHalfWidthM, double LegalKerbAllowanceM)
{
    const double HW = FMath::Max(3.0, TrackHalfWidthM);
    const double CarHW = FMath::Max(0.75, CarHalfWidthM);
    const double WhiteLineLatM = FMath::Max(0.5, HW - CarHW);
    const double LegalKerbLatM = WhiteLineLatM + FMath::Clamp(LegalKerbAllowanceM, 0.0, 0.55);
    // FIA 4-wheels-off boundary: inner tires cross white line (|n| >= HW + CarHW - 0.12)
    // or outer tires exceed verge runoff (> HW + 0.65).
    const double FourWheelsOffLatM = FMath::Min(HW + CarHW - 0.12, HW + 0.65);

    if (AbsCenterLatM >= FourWheelsOffLatM)
    {
        return ESimAtlasTrackLimitTier::AllFourOffTrack;
    }
    if (AbsCenterLatM > LegalKerbLatM + 0.04)
    {
        return ESimAtlasTrackLimitTier::PartialOffTrack;
    }
    if (AbsCenterLatM > WhiteLineLatM + 0.02)
    {
        return ESimAtlasTrackLimitTier::KerbRiding;
    }
    return ESimAtlasTrackLimitTier::OnAsphalt;
}

double FTourAILimitTracker::EvaluateTrackLimitCost(
    double AbsCenterLatM, double TrackHalfWidthM, double CarHalfWidthM, double LegalKerbAllowanceM)
{
    const double HW = FMath::Max(3.0, TrackHalfWidthM);
    const double CarHW = FMath::Max(0.75, CarHalfWidthM);
    const double WhiteLineLatM = FMath::Max(0.5, HW - CarHW);
    const double LegalKerbLatM = WhiteLineLatM + FMath::Clamp(LegalKerbAllowanceM, 0.0, 0.55);
    const double FourWheelsOffLatM = FMath::Min(HW + CarHW - 0.12, HW + 0.65);

    const ESimAtlasTrackLimitTier Tier = EvaluateTrackLimitTier(AbsCenterLatM, HW, CarHW, LegalKerbAllowanceM);
    switch (Tier)
    {
    case ESimAtlasTrackLimitTier::OnAsphalt:
        return 0.0;
    case ESimAtlasTrackLimitTier::KerbRiding:
    {
        // Weak feedback: smooth gentle cost [0.4 .. 2.0] across legal kerb width.
        const double KerbSpan = FMath::Max(0.15, LegalKerbLatM - WhiteLineLatM);
        const double Frac = FMath::Clamp((AbsCenterLatM - WhiteLineLatM) / KerbSpan, 0.0, 1.0);
        return 0.4 + 1.6 * Frac;
    }
    case ESimAtlasTrackLimitTier::PartialOffTrack:
    {
        // Clear negative feedback: sharp jump to 25..120 beyond legal kerb.
        const double OverM = FMath::Max(0.0, AbsCenterLatM - LegalKerbLatM);
        return 25.0 + 95.0 * FMath::Clamp(OverM / FMath::Max(0.35, FourWheelsOffLatM - LegalKerbLatM), 0.0, 1.5);
    }
    case ESimAtlasTrackLimitTier::AllFourOffTrack:
    default:
    {
        // Very strong hard deterrence: 1000+ barrier penalty for all 4 wheels off-track!
        const double DeepM = FMath::Max(0.0, AbsCenterLatM - FourWheelsOffLatM);
        return 1000.0 + 500.0 * DeepM;
    }
    }
}

FTourAILimitTracker::FPhysics16Factors FTourAILimitTracker::EvaluatePhysics16Factors(
    const TourDrive::FVehicleEnvelope& Car,
    const FPhysics16LiveContext& Phys16,
    const FVector2D& Forward,
    const FVector2D& VelocityMps)
{
    FPhysics16Factors Out;
    Out.EffectiveMassKg = (Phys16.bValid && Phys16.LiveMassKg > 100.0) ? Phys16.LiveMassKg : FMath::Max(100.0, Car.Mass);
    if (!Phys16.bValid)
    {
        return Out;
    }

    const double V = VelocityMps.Size();
    const double RhoLive = (FMath::IsFinite(Phys16.AirDensityKgM3) && Phys16.AirDensityKgM3 > 0.2)
        ? Phys16.AirDensityKgM3 : 1.225;
    const double RhoRatio = FMath::Clamp(RhoLive / 1.225, 0.65, 1.25);

    // 1. 3D Ambient Wind + Altitude Air Density (only affects aerodynamic pressure & crosswind yaw).
    const FVector2D Right = SimAtlasTrackerDetail::RightVec(Forward);
    const FVector2D RelAirVel = VelocityMps - Phys16.WindWorldMps;
    const double VAirFwd = RelAirVel | Forward;
    const double WindLatMps = -(Phys16.WindWorldMps | Right); // Apparent airflow from right -> pushes car left

    double WindDfRatio = RhoRatio;
    if (V > 12.0 && Phys16.WindWorldMps.SizeSquared() > 1.e-4)
    {
        const double HighSpeedBlend = SmoothStepRange(12.0, 28.0, V);
        const double VAirRatioSq = FMath::Clamp((VAirFwd * FMath::Abs(VAirFwd)) / FMath::Max(100.0, V * V), 0.55, 1.55);
        WindDfRatio = FMath::Lerp(RhoRatio, VAirRatioSq * RhoRatio, HighSpeedBlend);

        // Extra aerodynamic drag delta from headwind (+) or tailwind (-).
        const double DragNom = 0.5 * 1.225 * Car.BaseCdA * V * V;
        const double DragLive = 0.5 * RhoLive * Car.BaseCdA * VAirFwd * FMath::Abs(VAirFwd);
        Out.AeroDragExtraN += (DragLive - DragNom);

        // Analytical crosswind steering feedforward: cancels lateral aero push & weathervane yaw moment.
        const double VAirEff = FMath::Max(V, RelAirVel.Size());
        const double SideForceN = 0.5 * RhoLive * Phys16.SideAreaM2 * Phys16.SideForceCoeff * VAirEff * WindLatMps;
        const double YawMomentNm = -SideForceN * Phys16.CpBehindCgM;
        const double L = FMath::Max(1.5, Car.WheelbaseM);
        const double Lr = L * FMath::Clamp(Car.StaticFrontShare, 0.25, 0.75);
        const double ReqFrontLatN = (SideForceN * (Lr / L) + YawMomentNm / L);
        const double Cf = FMath::Max(55000.0, Car.FrontCorneringStiffNPerRad);
        // Positive WindLatMps pushes car toward +Right -> steer slightly left (-).
        Out.CrosswindSteerFfRad = FMath::Clamp(-ReqFrontLatN / Cf, -0.055, 0.055);
    }

    // 2. Collision Damage (TourDamage::FState) — direct SSOT multipliers.
    double DamageFrontDf = 1.0;
    double DamageRearDf = 1.0;
    if (Phys16.DamageState.IsActive())
    {
        DamageFrontDf = Phys16.DamageState.FrontDownforceScale();
        DamageRearDf = Phys16.DamageState.RearDownforceScale();
        const double DragScale = Phys16.DamageState.AeroDragScale();
        Out.AeroDragExtraN += 0.5 * RhoLive * Car.BaseCdA * V * V * FMath::Max(0.0, DragScale - 1.0);

        double MeanRollScale = 0.0;
        for (int32 C = 0; C < 4; ++C) MeanRollScale += Phys16.DamageState.CornerRollingScale(C);
        MeanRollScale *= 0.25;
        Out.RollingExtraN += Car.Rolling * FMath::Max(0.0, MeanRollScale - 1.0);

        // Exact cancellation of L/R front suspension steering pull (+SteerBiasRad pulls right -> steer left).
        Out.DamageSteerFfRad = -Phys16.DamageState.SteerBiasRad();
    }

    // Combine net downforce change into live cornering speed multiplier:
    //   Fz_live / Fz_nom = (M*g + Df_live) / (M*g + Df_nom)
    const double BaseWeightN = Out.EffectiveMassKg * 9.81;
    const double NomDfN = 0.5 * 1.225 * V * V * FMath::Max(0.0, Car.BaseClA);
    const double FrontBal = FMath::Clamp(Car.FrontAeroBalance, 0.25, 0.75);
    const double NetDamageDf = FrontBal * DamageFrontDf + (1.0 - FrontBal) * DamageRearDf;
    // Extra conservatism if front aero is disproportionately damaged (front-limited understeer).
    const double FrontUndersteerPenalty = FMath::Min(1.0, DamageFrontDf / FMath::Max(0.5, DamageRearDf));
    const double LiveDfN = NomDfN * WindDfRatio * NetDamageDf;

    const double LoadRatio = (BaseWeightN + LiveDfN) / FMath::Max(100.0, BaseWeightN + NomDfN);
    // Damper degradation slightly reduces dynamic cornering margin over bumps/kerbs.
    double WorstDamperScale = 1.0;
    if (Phys16.DamageState.IsActive())
    {
        for (int32 C = 0; C < 4; ++C)
        {
            WorstDamperScale = FMath::Min(WorstDamperScale, Phys16.DamageState.CornerDamperScale(C));
        }
    }
    const double DamperSpeedScale = FMath::Lerp(0.95, 1.0, FMath::Clamp((WorstDamperScale - 0.65) / 0.35, 0.0, 1.0));
    Out.CornerSpeedScale = FMath::Clamp(
        FMath::Sqrt(FMath::Clamp(LoadRatio, 0.65, 1.20))
        * FMath::Sqrt(FMath::Clamp(FrontUndersteerPenalty, 0.72, 1.0))
        * DamperSpeedScale,
        0.74, 1.08);

    // 3. Brake Thermal Fade (scales caliper & effective stopping deceleration).
    const double Fade = FMath::Clamp(Phys16.BrakeFadeScale, 0.45, 1.0);
    Out.BrakeCapScale = FMath::Clamp(Fade * FMath::Clamp(LoadRatio, 0.80, 1.15), 0.45, 1.12);
    return Out;
}

FSimAtlasTrackerOutput FTourAILimitTracker::Step(
    const FSimAtlasTrackerInput& In,
    FSimAtlasTrackerState& State)
{
    FSimAtlasTrackerOutput Out;
    if (!In.Atlas || !In.Atlas->IsValid() || !In.Car || !In.Profile)
    {
        return Out;
    }

    const TourDrive::FVehicleEnvelope& Car = *In.Car;
    const TourDrive::FAIDifficultyProfile& Profile = *In.Profile;
    const double SafeDt = FMath::Max(1.e-4, In.Dt);
    const double V = In.VelocityMps.Size();
    const double ForwardV = FMath::Max(1.0, In.Forward | In.VelocityMps);
    const double SideV = FVector2D::CrossProduct(In.Forward, In.VelocityMps);
    const double WheelbaseM = FMath::Max(1.0, In.WheelbaseM);
    const double RearM = FMath::Clamp(In.RearM, 0.3, WheelbaseM - 0.3);
    const double FrontM = WheelbaseM - RearM;
    const double LimitRad = FMath::DegreesToRadians(FMath::Max(4.0, In.SteerLimitDeg));

    if (!State.bInitialized)
    {
        State.PrevSpeedMps = V;
        State.CurrentTrackLatM = In.CenterLatM;
        State.CurrentLateralOffsetM = 0.0;
        State.FilteredYawRateRadS = In.YawRateRadS;
        State.bInitialized = true;
    }
    State.TotalDistanceM += V * SafeDt;
    State.FilteredYawRateRadS += SimAtlasTrackerDetail::ExpAlpha(SafeDt, 0.022) * (In.YawRateRadS - State.FilteredYawRateRadS);

    // ------------------------------------------------------------------------
    // 1. O(1) Live Physics 1.6 Perturbation Factors (Wind, Damage, Fade, Fuel)
    // ------------------------------------------------------------------------
    FPhysics16LiveContext EmptyPhys16;
    const FPhysics16LiveContext& Phys16 = In.Physics16 ? *In.Physics16 : EmptyPhys16;
    const FPhysics16Factors P16 = EvaluatePhysics16Factors(Car, Phys16, In.Forward, In.VelocityMps);
    Out.CrosswindSteerFfRad = P16.CrosswindSteerFfRad;
    Out.DamageSteerFfRad = P16.DamageSteerFfRad;
    Out.LiveCornerSpeedScale = P16.CornerSpeedScale;

    // Limiting-Axle Thermal Grip + Direct Spatial Wetness Field Lookahead:
    // Dry races use balanced 50/50 (min/mean) thermal grip bounded to [0.88, 1.02] so brief single-tire
    // flash spikes do not penalize clean-air race pace vs Solo; wet conditions weight the limiting axle
    // 75/25 down to 0.76 to protect cold wet front carcasses.
    const bool bHasThermal = In.Thermal && In.Thermal->bValid;
    const bool bHasWetField = (In.WetnessField != nullptr && In.WetnessField->IsWetActive());
    const bool bWetActiveNow = Car.bWetMode || bHasWetField;
    const double ThermalMinAxle = bHasThermal
        ? FMath::Min(In.Thermal->FrontGripScale, In.Thermal->RearGripScale) : 1.0;
    const double ThermalMeanAxle = bHasThermal
        ? 0.5 * (In.Thermal->FrontGripScale + In.Thermal->RearGripScale) : 1.0;
    const double ThermalGripScale = bHasThermal
        ? (bWetActiveNow
            ? FMath::Clamp(0.75 * ThermalMinAxle + 0.25 * ThermalMeanAxle, 0.76, 1.02)
            : FMath::Clamp(0.50 * ThermalMinAxle + 0.50 * ThermalMeanAxle, 0.88, 1.02))
        : 1.0;
    const double RearTempC = bHasThermal
        ? FMath::Max(In.Thermal->RearMeanTreadC, In.Thermal->RearMaxFlashC) : 85.0;
    const double CombinedWetGrip = FMath::Clamp(In.LocalWetMuRatio * In.LocalHydroScale, 0.16, 1.00);
    const double WetSpeedScale = FMath::Sqrt(CombinedWetGrip);
    const double DirtyTireScale = (In.ActiveMaxTireDebris > TourDrive::AiSurfaceActiveThreshold)
        ? (1.0 - TourDrive::AiDirtyTireCornerSpeedMargin * FMath::Clamp(In.ActiveMaxTireDebris, 0.0, 1.0)) : 1.0;

    // Inline dirty-air downforce loss applies ONLY when actually inside wake (Racecraft->AeroDraft > 0).
    const bool bHasRacecraft = (In.Racecraft != nullptr);
    const double LiveDraft = (bHasRacecraft && In.Racecraft->bActive)
        ? FMath::Clamp(In.Racecraft->AeroDraft, 0.0, 1.0) : 0.0;
    const double InlineDirtyDfScale = 1.0 - Car.AeroDraftNetDownforceLoss * LiveDraft;

    // ------------------------------------------------------------------------
    // 2. Target Lateral Coordinate Resolution (Fast vs Multi-Lane Blend)
    // ------------------------------------------------------------------------
    const FSimAtlasQuery QFastHere = In.Atlas->SampleLane(ESimAtlasLaneId::Fast, In.CenterStationM, In.RoadEdge);
    const double RawHalfWM = FMath::Max(3.0, QFastHere.HalfWidthM);
    double LookHalfWM = RawHalfWM;
    if (bHasRacecraft && In.Racecraft->bActive && V > 12.0)
    {
        const double HW18 = In.Atlas->SampleLane(ESimAtlasLaneId::Fast, In.CenterStationM + 18.0, In.RoadEdge).HalfWidthM;
        const double HW38 = In.Atlas->SampleLane(ESimAtlasLaneId::Fast, In.CenterStationM + 38.0, In.RoadEdge).HalfWidthM;
        LookHalfWM = FMath::Min(RawHalfWM, FMath::Min(FMath::Max(3.0, HW18), FMath::Max(3.0, HW38)));
    }
    const double HalfWM = RawHalfWM;
    const bool bCenterlineMode = bHasRacecraft && In.Racecraft->bActive && In.Racecraft->bUseTrackCenterlineLat;
    const bool bPreferDefend = bHasRacecraft && In.Racecraft->bActive && In.Racecraft->bActiveInsideDefense;
    const double KerbAllowHere = (!bCenterlineMode && In.Atlas->ApexKerbAllowanceM > 0.0)
        ? FMath::Max(In.Atlas->ApexKerbAllowanceM, In.Atlas->ExitKerbAllowanceM) : 0.0;
    const double MaxSafeCenterLatM = FMath::Max(1.0,
        (bCenterlineMode ? LookHalfWM : HalfWM) - Car.HalfWidth + KerbAllowHere - (bCenterlineMode ? 0.24 : 0.12));

    double TargetCenterLatM = QFastHere.LateralOffsetM;
    double DestCenterLatM = QFastHere.LateralOffsetM;
    if (bCenterlineMode)
    {
        const double RequestedCenterLat = FMath::Clamp(In.Racecraft->TargetTrackLateralM, -MaxSafeCenterLatM, MaxSafeCenterLatM);
        DestCenterLatM = RequestedCenterLat;
        const double SpeedScaledSlew = FMath::Lerp(6.5, 2.8, SmoothStepRange(22.0, 54.0, V));
        const double CorrSlewRate = FMath::Clamp(FMath::Min(FMath::Max(In.LateralBlendRateMps, SpeedScaledSlew), 7.0), 2.5, 7.0);
        const double MaxStep = CorrSlewRate * SafeDt;
        const double Delta = RequestedCenterLat - State.CurrentTrackLatM;
        State.CurrentTrackLatM += FMath::Clamp(Delta, -MaxStep, MaxStep);
        State.CurrentTrackLatM = FMath::Clamp(State.CurrentTrackLatM, -MaxSafeCenterLatM, MaxSafeCenterLatM);
        TargetCenterLatM = State.CurrentTrackLatM;
        State.CurrentLateralOffsetM = TargetCenterLatM - QFastHere.LateralOffsetM;
    }
    else
    {
        const double MinRelOff = -MaxSafeCenterLatM - QFastHere.LateralOffsetM;
        const double MaxRelOff = MaxSafeCenterLatM - QFastHere.LateralOffsetM;
        const double ClampedReqOff = FMath::Clamp(In.TargetLateralOffsetM, MinRelOff, MaxRelOff);
        DestCenterLatM = FMath::Clamp(QFastHere.LateralOffsetM + ClampedReqOff, -MaxSafeCenterLatM, MaxSafeCenterLatM);
        const double SpeedReturnRate = FMath::Lerp(4.2, 2.0, SmoothStepRange(24.0, 52.0, V));
        const double BrakeCalmCap = (State.PrevBrake > 0.25) ? 1.8 : SpeedReturnRate;
        const double ReturnRate = FMath::Clamp(FMath::Min(SpeedReturnRate, BrakeCalmCap), 1.6, 5.0);
        const double MaxStep = ReturnRate * SafeDt;
        const double Delta = ClampedReqOff - State.CurrentLateralOffsetM;
        State.CurrentLateralOffsetM += FMath::Clamp(Delta, -MaxStep, MaxStep);
        State.CurrentLateralOffsetM = FMath::Clamp(State.CurrentLateralOffsetM, MinRelOff, MaxRelOff);
        TargetCenterLatM = FMath::Clamp(QFastHere.LateralOffsetM + State.CurrentLateralOffsetM, -MaxSafeCenterLatM, MaxSafeCenterLatM);
        State.CurrentTrackLatM = TargetCenterLatM;
    }

    // Only engage multi-lane centerline sampling when Racecraft is genuinely active in centerline mode
    // or when an intentional lateral offset is active — NEVER flip to off-line sampling in Solo mode
    // due to transient tracking error (fixes sudden Eau Rouge & Copse speed-cliff dips!).
    const bool bEffectiveCenterlineMode = bCenterlineMode
        || (FMath::Abs(State.CurrentLateralOffsetM) > 0.35);

    // Compute active corridor interpolation weight ONCE at current station using destination lateral coordinate
    // (never recompute WRight against shifted ahead-apex coordinates!). During active cross-corridor transitions
    // (|Dest - CenterLat| > 0.75 m), cap speed by the intersection min(QL, QR) until settled on the target lane.
    double WRightHere = 0.5;
    double TransitionCapW = 0.0;
    if (bEffectiveCenterlineMode)
    {
        const FSimAtlasQuery QLHere = In.Atlas->SampleLane(ESimAtlasLaneId::Left, In.CenterStationM, In.RoadEdge);
        const FSimAtlasQuery QRHere = In.Atlas->SampleLane(ESimAtlasLaneId::Right, In.CenterStationM, In.RoadEdge);
        const double SpanHere = FMath::Max(0.5, QRHere.LateralOffsetM - QLHere.LateralOffsetM);
        WRightHere = FMath::Clamp((DestCenterLatM - QLHere.LateralOffsetM) / SpanHere, 0.0, 1.0);
        TransitionCapW = SmoothStepRange(0.75, 1.80, FMath::Abs(DestCenterLatM - In.CenterLatM));
    }

    // Upgrade 2 (SimAtlas v3): Track exact active half-track corridor physics speed directly!
    // Uses WRightHere (fixed at current station) so ahead apex geometry never distorts lane identity.
    auto SampleActivePathAt = [&](double ProbeS) -> FSimAtlasQuery
    {
        if (bEffectiveCenterlineMode)
        {
            if (bPreferDefend && bCenterlineMode)
            {
                return In.Atlas->SampleLane(ESimAtlasLaneId::Defend, ProbeS, In.RoadEdge);
            }
            const FSimAtlasQuery QL = In.Atlas->SampleLane(ESimAtlasLaneId::Left, ProbeS, In.RoadEdge);
            const FSimAtlasQuery QR = In.Atlas->SampleLane(ESimAtlasLaneId::Right, ProbeS, In.RoadEdge);
            FSimAtlasQuery OutQ;
            OutQ.PointM = FMath::Lerp(QL.PointM, QR.PointM, WRightHere);
            OutQ.CenterStationM = QL.CenterStationM;
            OutQ.LateralOffsetM = FMath::Lerp(QL.LateralOffsetM, QR.LateralOffsetM, WRightHere);
            OutQ.SignedCurvatureInvM = FMath::Lerp(QL.SignedCurvatureInvM, QR.SignedCurvatureInvM, WRightHere);
            OutQ.CurvatureInvM = FMath::Abs(OutQ.SignedCurvatureInvM);
            OutQ.Grade = QL.Grade;
            OutQ.VerticalCurvInvM = QL.VerticalCurvInvM;
            OutQ.CamberRad = QL.CamberRad;
            const double LaneV = FMath::Lerp(QL.TargetSpeedMps, QR.TargetSpeedMps, WRightHere);
            const double MinLRV = FMath::Min(QL.TargetSpeedMps, QR.TargetSpeedMps);
            OutQ.TargetSpeedMps = FMath::Lerp(LaneV, MinLRV, TransitionCapW);
            OutQ.PlannedAccelMps2 = FMath::Lerp(QL.PlannedAccelMps2, QR.PlannedAccelMps2, WRightHere);
            OutQ.HalfWidthM = QL.HalfWidthM;
            OutQ.bBrakingZone = QL.bBrakingZone || QR.bBrakingZone;
            OutQ.bValid = QL.bValid && QR.bValid;
            return OutQ;
        }
        return In.Atlas->SampleLane(ESimAtlasLaneId::Fast, ProbeS, In.RoadEdge);
    };

    const FSimAtlasQuery QHere = SampleActivePathAt(In.CenterStationM);

    // Separate lateral/thermal cornering grip scaling from straight-line terminal velocity:
    // lateral tire grip (thermal/online/damage downforce) limits cornering speed sqrt(ay/|kappa|),
    // NOT straight-line top speed (|kappa| == 0). Wet hydroplaning applies everywhere.
    const double CornerGripMult = FMath::Clamp(
        P16.CornerSpeedScale * FMath::Sqrt(ThermalGripScale) * DirtyTireScale * In.Confidence * State.OnlineGripTrim,
        0.55, 1.08);
    auto ScaleTargetSpeedForCurvature = [&](double BaseSpeedMps, double CurvAbsInvM, double LocalWetVScale) -> double
    {
        const double CornerW = SmoothStepRange(0.0008, 0.0035, CurvAbsInvM);
        const double EffCornerScale = FMath::Lerp(1.0, CornerGripMult, CornerW);
        return BaseSpeedMps * FMath::Clamp(EffCornerScale * LocalWetVScale, 0.35, 1.08);
    };

    const double DirtyCornerScaleHere = TourDrive::FRacingDriver::ComputeDirtyAirCornerSpeedScale(
        LiveDraft, V, QHere.CurvatureInvM, QHere.VerticalCurvInvM);
    const double PlanSpeedHere = ScaleTargetSpeedForCurvature(QHere.TargetSpeedMps, QHere.CurvatureInvM, WetSpeedScale) * DirtyCornerScaleHere;
    Out.PlannedSpeedMps = QHere.TargetSpeedMps;
    Out.LateralOffsetM = State.CurrentLateralOffsetM;
    Out.CurvatureInvM = QHere.CurvatureInvM;

    // ------------------------------------------------------------------------
    // 3. Exact Kinetic-Energy Ceiling + Direct 2048x64 Spatial Wetness Lookahead
    // ------------------------------------------------------------------------
    const double EffMassKg = P16.EffectiveMassKg;
    const double LiveBrkCapFactor = P16.BrakeCapScale * CombinedWetGrip * ThermalGripScale;
    const double BaseBrakeDecel = FMath::Max(
        5.5,
        (Car.BrakeCapacityN(FMath::Max(18.0, V)) / EffMassKg)
            * Profile.BrakeUse * LiveBrkCapFactor
            + (P16.AeroDragExtraN / EffMassKg));
    // Single unified kinematic stopping-distance horizon (45..440 m) — ZERO wet-only branch!
    const double DynamicLookM = FMath::Clamp(1.32 * (V * V) / (2.0 * BaseBrakeDecel) + 14.0, 45.0, 440.0);
    const double HydLeadM = FMath::Clamp(V * FMath::Clamp(Car.BrakeAttackTauS * 0.95, 0.020, 0.050), 0.4, 3.6);

    const double AeroDfHereN = 0.5 * 1.225 * V * V * FMath::Max(0.0, Car.BaseClA) * InlineDirtyDfScale;
    const double PeakLatHereMps2 = FMath::Max(4.0, (Car.Grip * ThermalGripScale * CombinedWetGrip * (EffMassKg * 9.81 + AeroDfHereN)) / EffMassKg);
    const double LocalRLatEst = FMath::Clamp((V * V * QHere.CurvatureInvM) / PeakLatHereMps2, 0.0, 0.92);
    const double LocalTrailShare = FMath::Pow(FMath::Max(0.25, 1.0 - 0.55 * LocalRLatEst * LocalRLatEst), Profile.TrailBrakeExponent);

    const double NomWheelLoadN = FMath::Max(500.0, Car.LoadRefN > 100.0 ? Car.LoadRefN : (0.25 * EffMassKg * 9.81));
    const double TireWidthM = 2.0 * FMath::Max(0.10, Car.TireTreadHalfM);
    const double TrackOffM = FMath::Max(0.45, Car.HalfTrackM);

    double VBrakeCapMinMps = PlanSpeedHere;
    double LimitingAheadSpeedMps = PlanSpeedHere;
    double VMinNext120M = PlanSpeedHere;
    double WorstEnergyAccelMps2 = FMath::Min(0.0, QHere.PlannedAccelMps2);

    for (int32 K = 0; K < SimAtlasTrackerDetail::NumLookaheadStations; ++K)
    {
        const double Ds = SimAtlasTrackerDetail::LookaheadDistancesM[K];
        if (Ds > DynamicLookM && K >= 4) break;

        const double ProbeS = In.CenterStationM + Ds;
        const FSimAtlasQuery QAhead = SampleActivePathAt(ProbeS);
        const double DirtyAhead = TourDrive::FRacingDriver::ComputeDirtyAirCornerSpeedScale(
            LiveDraft, FMath::Max(V, QAhead.TargetSpeedMps), QAhead.CurvatureInvM, QAhead.VerticalCurvInvM);

        // Upgrade 3: Query exact 2048x64 WetnessField at (ProbeS, QAhead.LateralOffsetM) so every car sees
        // standing-water puddles 200-440 m ahead in braking zones & off-line corridors (0 empirical wet scalars!).
        // Pass PerceivedWetnessOverride = -1.0 so EvaluateWheelTrackSamples uses the TRUE spatial wetness ahead
        // from t = 0 s instead of overwriting ahead puddles with lagging ego PerceivedWetness!
        double AheadWetGrip = CombinedWetGrip;
        double AheadWetSpeedScale = WetSpeedScale;
        if (bHasWetField)
        {
            const double ProbeLat = QAhead.LateralOffsetM;
            const double ProbeHW = FMath::Max(3.0, QAhead.HalfWidthM);
            const TourWetness::FSurfaceWetnessSample SL = In.WetnessField->QuerySurfaceWetnessAndGrip(ProbeS, ProbeLat - TrackOffM, ProbeHW);
            const TourWetness::FSurfaceWetnessSample SR = In.WetnessField->QuerySurfaceWetnessAndGrip(ProbeS, ProbeLat + TrackOffM, ProbeHW);
            const double EvalV = FMath::Max(14.0, 0.65 * V + 0.35 * QAhead.TargetSpeedMps);
            const TourAI::FWheelTrackWetGripSample AheadWet = TourAI::WetGripCal::EvaluateWheelTrackSamples(
                SL, SR, EvalV, Car.DryMuBaseline, Car.WetMuBaseline, NomWheelLoadN, TireWidthM,
                Car.WetDrainSpec, Car.bWetMode, -1.0, /*PerceivedWetnessOverride=*/-1.0, /*bComputeWaterDrag=*/false);
            const double SafeHydro = FMath::Max(0.18, AheadWet.HydroScaleMean);
            const double AheadMuRatio = FMath::Clamp(AheadWet.MuEffMean / SafeHydro, 0.25, 1.00);
            AheadWetGrip = FMath::Clamp(AheadMuRatio * AheadWet.HydroScaleMin, 0.16, 1.00);
            AheadWetSpeedScale = FMath::Sqrt(AheadWetGrip);
        }

        const double VAhead = ScaleTargetSpeedForCurvature(QAhead.TargetSpeedMps, QAhead.CurvatureInvM, AheadWetSpeedScale) * DirtyAhead;
        if (Ds <= 120.5)
        {
            VMinNext120M = FMath::Min(VMinNext120M, VAhead);
        }

        const double DsEff = FMath::Max(1.5, Ds - HydLeadM);
        const double VMid = FMath::Max(12.0, 0.5 * (V + VAhead));
        const double SegGradeDecel = 9.81 * FMath::Sin(FMath::Atan(FMath::Clamp(0.5 * (QHere.Grade + QAhead.Grade), -0.45, 0.45)));
        // Exact slipstream aero drag & downforce reduction during braking (fixes 293 kph tow late-braking into Monza T1/Roggia!).
        const double DraftDragScale = FMath::Clamp(1.0 - Car.AeroDraftStrength * LiveDraft, 0.55, 1.0);
        const double DraftBrakeDfScale = FMath::Lerp(1.0, InlineDirtyDfScale, 0.55);
        const double WetCompoundBrakeScale = Car.bWetMode ? 0.91 : 1.0;
        const double SegAeroDragDecel = (0.5 * 1.225 * VMid * VMid * Car.BaseCdA * DraftDragScale + P16.AeroDragExtraN) / EffMassKg;
        const double SegWetBrkGrip = FMath::Min(CombinedWetGrip, AheadWetGrip);
        const double SegTireDecel = (Car.BrakeCapacityN(VMid) / EffMassKg)
            * Profile.BrakeUse * WetCompoundBrakeScale * DraftBrakeDfScale
            * P16.BrakeCapScale * SegWetBrkGrip * ThermalGripScale * LocalTrailShare;
        const double SegDecel = FMath::Max(3.5, SegTireDecel + SegAeroDragDecel + SegGradeDecel);

        const double VCapK = FMath::Sqrt(VAhead * VAhead + 2.0 * SegDecel * DsEff);
        if (VCapK < VBrakeCapMinMps)
        {
            VBrakeCapMinMps = VCapK;
            LimitingAheadSpeedMps = VAhead;
            WorstEnergyAccelMps2 = FMath::Min(WorstEnergyAccelMps2, (VAhead * VAhead - V * V) / (2.0 * DsEff));
        }
    }

    const double TrackGoalMps = FMath::Min(PlanSpeedHere, VBrakeCapMinMps);
    const double SpeedErrMps = TrackGoalMps - V;
    // Engage braking feedforward ONLY as V approaches TrackGoalMps; when accelerating below TrackGoalMps,
    // include positive Atlas acceleration feedforward + crisp proportional gain so straights & exits hit 1.00 WOT!
    const double BrakeZoneBlend = SmoothStepRange(0.55, -0.10, SpeedErrMps);
    const double AccelFfMps2 = FMath::Max(0.0, QHere.PlannedAccelMps2);
    const double ReqTrackAccelMps2 = (SpeedErrMps > 0.55)
        ? FMath::Min(18.0, AccelFfMps2 + 5.5 * SpeedErrMps)
        : (BrakeZoneBlend * FMath::Min(0.0, WorstEnergyAccelMps2)
            + (1.0 - BrakeZoneBlend) * AccelFfMps2
            + 3.8 * SpeedErrMps);

    double CmdAccelMps2 = ReqTrackAccelMps2;
    double GoalSpeedMps = TrackGoalMps;

    // Optional racecraft longitudinal caps (continuous follower, speed cap, yellow flag, blue flag).
    if (bHasRacecraft)
    {
        if (In.Racecraft->LongitudinalSpeedCapMps > 0.5 && In.Racecraft->LongitudinalSpeedCapMps < GoalSpeedMps)
        {
            GoalSpeedMps = In.Racecraft->LongitudinalSpeedCapMps;
            const double CapAccel = 2.4 * (GoalSpeedMps - V);
            CmdAccelMps2 = FMath::Min(CmdAccelMps2, CapAccel);
        }
        if (In.Racecraft->bHasContinuousFollow && In.Racecraft->FollowLaneWeight > 0.02)
        {
            const double W = FMath::Clamp(In.Racecraft->FollowLaneWeight, 0.0, 1.0);
            const double BlendedFollow = FMath::Lerp(CmdAccelMps2, In.Racecraft->FollowAccelCmdMps2, W);
            CmdAccelMps2 = FMath::Min(CmdAccelMps2, BlendedFollow);
        }
        if (In.Racecraft->bYellowFlagBlocked && In.Racecraft->YellowFlagStopGapM < 240.0)
        {
            const double StopGap = FMath::Max(1.0, In.Racecraft->YellowFlagStopGapM - 6.0);
            const double ObsV = FMath::Max(0.0, In.Racecraft->YellowFlagObstacleSpeedMps);
            const double YellowAccel = (ObsV * ObsV - V * V) / (2.0 * StopGap);
            CmdAccelMps2 = FMath::Min(CmdAccelMps2, YellowAccel);
        }
        if (In.Racecraft->BlueFlagSpeedScale < 0.995)
        {
            GoalSpeedMps *= FMath::Clamp(In.Racecraft->BlueFlagSpeedScale, 0.65, 1.0);
            CmdAccelMps2 = FMath::Min(CmdAccelMps2, 2.0 * (GoalSpeedMps - V));
        }
    }

    // Gravel escape speed & throttle safety (inactive on asphalt).
    const bool bOnGravel = (In.ActiveGravelFrac > TourDrive::AiSurfaceActiveThreshold);
    if (bOnGravel)
    {
        GoalSpeedMps = FMath::Min(GoalSpeedMps, TourDrive::AiGravelEscapeSpeedMps);
        CmdAccelMps2 = FMath::Min(CmdAccelMps2, 1.8 * (GoalSpeedMps - V));
    }

    Out.RequiredTrackAccelMps2 = ReqTrackAccelMps2;
    Out.GoalSpeedMps = GoalSpeedMps;
    Out.TargetSpeedKph = GoalSpeedMps * 3.6;

    // ------------------------------------------------------------------------
    // 4. Lateral Limit-Tracker (30/60 fps Exponential Integrator + 2-Substep)
    // ------------------------------------------------------------------------
    const double RearSlipRad = (SideV - In.YawRateRadS * RearM) / FMath::Max(8.5, V);
    const double FrontVelAngle = FMath::Atan2(SideV + In.YawRateRadS * FrontM, FMath::Max(5.0, ForwardV));
    const double FrontSlipRad = State.FilteredSteerRad - FrontVelAngle;
    Out.RearSlipRad = RearSlipRad;
    Out.FrontSlipRad = FrontSlipRad;

    // Compute live wheel normal loads for exact MF6.2 load-dependent alpha_peak(Fz).
    const double AeroDfLiveN = 0.5 * 1.225 * V * V * FMath::Max(0.0, Car.BaseClA) * InlineDirtyDfScale;
    const double FzFrontWheelN = 0.5 * (EffMassKg * 9.81 * Car.StaticFrontShare + AeroDfLiveN * Car.FrontAeroBalance);
    const double FzRearWheelN = 0.5 * (EffMassKg * 9.81 * (1.0 - Car.StaticFrontShare) + AeroDfLiveN * (1.0 - Car.FrontAeroBalance));
    const double WetSlipScale = FMath::Clamp(WetSpeedScale, WetGripCal::WetSlipEnvelopeMinScale, 1.0);
    const double AlphaPeakFrontRad = ComputeDynamicPeakSlipRad(
        FzFrontWheelN, Car.FrontLoadRefN > 100.0 ? Car.FrontLoadRefN : Car.LoadRefN, true, Car.FrontPeakSlipRad) * WetSlipScale;
    const double AlphaPeakRearRad = ComputeDynamicPeakSlipRad(
        FzRearWheelN, Car.RearLoadRefN > 100.0 ? Car.RearLoadRefN : Car.LoadRefN, false, Car.RearPeakSlipRad) * WetSlipScale;

    // Upgrade 3: Bounded online limiting-axle grip trim (learns real 960 Hz vs model understeer/washout
    // during sustained cornering > 16 m/s without drifting in clean air).
    if (V > 16.0 && QHere.CurvatureInvM > 0.004)
    {
        const double FrontSlipRatio = FMath::Abs(FrontSlipRad) / FMath::Max(0.06, AlphaPeakFrontRad);
        if (FrontSlipRatio > 1.15)
        {
            State.OnlineGripTrim = FMath::Clamp(State.OnlineGripTrim - 0.14 * SafeDt, 0.93, 1.02);
        }
        else if (FrontSlipRatio < 0.92)
        {
            State.OnlineGripTrim = FMath::Clamp(State.OnlineGripTrim + 0.06 * SafeDt, 0.93, 1.00);
        }
    }
    else
    {
        State.OnlineGripTrim += SimAtlasTrackerDetail::ExpAlpha(SafeDt, 2.5) * (1.0 - State.OnlineGripTrim);
    }

    // Preview curvature matched to actual tire relaxation + steering lag (~0.13 s, max 11 m)
    // using smooth 8 m-stenciled Atlas curvature (never raw discrete edge curvature -> silky low steerRms!).
    const double PreviewTimeS = FMath::Clamp(Car.TransientLatTauS + 0.08, 0.10, 0.16);
    const double PreviewDistM = FMath::Clamp(V * PreviewTimeS, 3.5, 11.0);
    const FSimAtlasQuery QPrev = SampleActivePathAt(In.CenterStationM + PreviewDistM);
    const double CurvFfInvM = 0.50 * QHere.SignedCurvatureInvM + 0.50 * QPrev.SignedCurvatureInvM;

    // Exact local lane heading:
    //   - Compute centered 9 m tangent stencil (+/-4.5 m) directly from the smooth active Atlas lane
    //     so turn-in stays crisp while eliminating discrete polyline chord chatter in steerRms.
    FVector2D DesiredTangent = In.RoadTangent.IsNearlyZero() ? In.Forward : In.RoadTangent;
    {
        FVector2D LineTan = FVector2D::ZeroVector;
        constexpr double TanHalfSpanM = 4.5;
        if (bCenterlineMode)
        {
            const FSimAtlasQuery QLB = In.Atlas->SampleLane(ESimAtlasLaneId::Left, In.CenterStationM - TanHalfSpanM, In.RoadEdge);
            const FSimAtlasQuery QLF = In.Atlas->SampleLane(ESimAtlasLaneId::Left, In.CenterStationM + TanHalfSpanM, In.RoadEdge);
            const FSimAtlasQuery QRB = In.Atlas->SampleLane(ESimAtlasLaneId::Right, In.CenterStationM - TanHalfSpanM, In.RoadEdge);
            const FSimAtlasQuery QRF = In.Atlas->SampleLane(ESimAtlasLaneId::Right, In.CenterStationM + TanHalfSpanM, In.RoadEdge);
            const double SpanLR = FMath::Max(0.5, QRB.LateralOffsetM - QLB.LateralOffsetM);
            const double WRight = FMath::Clamp((TargetCenterLatM - QLB.LateralOffsetM) / SpanLR, 0.0, 1.0);
            const FVector2D PtBack = FMath::Lerp(QLB.PointM, QRB.PointM, WRight);
            const FVector2D PtFwd = FMath::Lerp(QLF.PointM, QRF.PointM, WRight);
            LineTan = (PtFwd - PtBack).GetSafeNormal();
        }
        else
        {
            const FSimAtlasQuery QTanBack = SampleActivePathAt(In.CenterStationM - TanHalfSpanM);
            const FSimAtlasQuery QTanFwd = SampleActivePathAt(In.CenterStationM + TanHalfSpanM);
            LineTan = (QTanFwd.PointM - QTanBack.PointM).GetSafeNormal();
        }
        if (!LineTan.IsNearlyZero())
        {
            DesiredTangent = LineTan;
        }
    }

    const double DesiredYaw = FMath::Atan2(DesiredTangent.Y, DesiredTangent.X);
    const double EgoYaw = FMath::Atan2(In.Forward.Y, In.Forward.X);
    const double HeadingErrRad = SimAtlasTrackerDetail::WrapAngleRad(DesiredYaw - EgoYaw);

    // Cross-track error in centerline frame (+ = target is to our right -> steer right +).
    const double CrossTrackErrM = TargetCenterLatM - In.CenterLatM;
    const double CenterLatVelMps = (In.VelocityMps | SimAtlasTrackerDetail::RightVec(In.RoadTangent));

    // Exact 2-DOF bicycle feedforward + Stanley cross-track + yaw damping + Wind/Damage FF.
    const double Kus = FMath::Clamp(Car.UndersteerGradientRadPerMps2, -0.001, 0.006);
    const double AyDesired = V * V * CurvFfInvM;
    const double SteerFfRad = WheelbaseM * CurvFfInvM
        + FMath::Clamp(Kus * AyDesired, -0.075, 0.075)
        + P16.CrosswindSteerFfRad
        + P16.DamageSteerFfRad;

    // Split-mu wet braking countersteer feedforward.
    double SplitMuSteerRad = 0.0;
    if (FMath::Abs(In.LocalSplitMuDelta) > WetGripCal::SplitMuOnsetDelta && State.PrevBrake > 0.15)
    {
        SplitMuSteerRad = FMath::Clamp(
            In.LocalSplitMuDelta * WetGripCal::SplitMuCountersteerGainRad * State.PrevBrake,
            -0.06, 0.06);
    }

    // Oversteer countersteer (engages smoothly when rear slip exceeds tier deadband).
    double CountersteerRad = 0.0;
    const double AbsRearSlip = FMath::Abs(RearSlipRad);
    if (AbsRearSlip > Profile.RearSlipDeadbandRad)
    {
        const double Excess = AbsRearSlip - Profile.RearSlipDeadbandRad;
        // RearSlip < 0 means tail swinging left during right turn -> countersteer LEFT (-).
        CountersteerRad = FMath::Clamp(
            FMath::Sign(RearSlipRad) * Excess * Profile.CountersteerGain,
            -LimitRad * 0.85, LimitRad * 0.85);
    }
    Out.CountersteerRad = CountersteerRad;

    // 30 fps / 60 fps invariant 2-DOF Butterworth-damped Frenet preview control (zeta = 0.77)
    // with smooth steering actuator bandwidth (<= 11.5 Hz, tau >= 13.8 ms) and 2-substep @ 30 Hz.
    const int32 LatSubsteps = (SafeDt > 0.020) ? 2 : 1;
    const double SubDt = SafeDt / double(LatSubsteps);
    const double EffSteerBwHz = FMath::Clamp(Profile.SteerBandwidthHz, 3.0, 11.5);
    const double SteerTauS = 1.0 / (EffSteerBwHz * 2.0 * UE_DOUBLE_PI);
    const double SteerAlpha = SimAtlasTrackerDetail::ExpAlpha(SubDt, SteerTauS);

    const double EffSteerPerCurvM = WheelbaseM + FMath::Clamp(Kus * V * V, -0.5, 2.5);
    const double CalLookTimeS = (Car.CalibratedLookaheadTimeS > 0.05)
        ? FMath::Min(Car.CalibratedLookaheadTimeS, 0.29) : FMath::Min(Profile.LookaheadTimeS, 0.29);
    const double BaseLookM = FMath::Clamp(V * CalLookTimeS, FMath::Max(6.5, Profile.MinLookaheadM * 0.85), 19.5);
    const double LaunchCalmW = 1.0 - SmoothStepRange(8.0, 55.0, State.TotalDistanceM);
    const double LookM = FMath::Lerp(BaseLookM, FMath::Max(BaseLookM, 28.0), LaunchCalmW);
    const double InvLd = 1.0 / FMath::Max(5.5, LookM);
    constexpr double ButterworthInvZetaSq = 1.68; // 1 / zeta^2 for crisp critically-damped zeta = 0.77
    const double KyRadPerM = EffSteerPerCurvM * ButterworthInvZetaSq * (InvLd * InvLd);
    const double KpsiRadPerRad = EffSteerPerCurvM * (2.0 * InvLd);

    // 3-Tier Track-Limit Feedback Hierarchy + Front-Slip-Capped Smooth-CBF Discipline:
    //   Tier 0 (OnAsphalt):       zero feedback
    //   Tier 1 (KerbRiding):      weak corrective feedback (gentle inward steer poise, zero hard braking)
    //   Tier 2 (PartialOffTrack): clear negative feedback (front-slip-capped inward steer + lift; high-speed
    //                             dry sweepers modulate via steer + throttle lift only unless physically past edge)
    //   Tier 3 (AllFourOffTrack): very strong hard deterrence (0.00 throttle, emergency MF6.2 braking, NEVER bypassed)
    const double EffectiveHalfWForEdge = bEffectiveCenterlineMode ? LookHalfWM : HalfWM;
    const double WhiteLineEdgeM = FMath::Max(1.0, EffectiveHalfWForEdge - Car.HalfWidth);
    const double WetTrafficEdgePadM = (bWetActiveNow && bEffectiveCenterlineMode) ? 0.12 : 0.0;
    const double HardEdgeM = FMath::Max(1.0, WhiteLineEdgeM + KerbAllowHere - 0.16 - WetTrafficEdgePadM);
    const double BendCurvCheck = (FMath::Abs(CurvFfInvM) > FMath::Abs(QHere.SignedCurvatureInvM))
        ? CurvFfInvM : QHere.SignedCurvatureInvM;
    const bool bRightIsInsideApex = !bEffectiveCenterlineMode && (BendCurvCheck > 0.0012);
    const bool bLeftIsInsideApex = !bEffectiveCenterlineMode && (BendCurvCheck < -0.0012);

    const ESimAtlasTrackLimitTier LiveTrackLimitTier = EvaluateTrackLimitTier(
        FMath::Abs(In.CenterLatM), EffectiveHalfWForEdge, Car.HalfWidth, KerbAllowHere);
    ESimAtlasTrackLimitTier ActiveTrackLimitTier = LiveTrackLimitTier;

    const double AvailLatGuardMps2 = FMath::Max(8.0, PeakLatHereMps2 * 0.82);
    const double LiveRLatCbf = FMath::Clamp(State.FilteredLatAccelMps2 / FMath::Max(6.0, PeakLatHereMps2), 0.0, 0.98);
    const double EllipLongBudget = FMath::Sqrt(FMath::Max(0.0, 1.0 - LiveRLatCbf * LiveRLatCbf));
    const double RearSafeW = 1.0 - SmoothStepRange(0.080, 0.140, AbsRearSlip);

    // Pure high-speed dry sweeper gate (physics-general, 0 per-track rules):
    // Above 52 m/s (187 kph) with minimum Atlas speed >= 53 m/s over the next 120 m (no heavy braking zone
    // ahead), aerodynamic drag (~4.4 m/s^2) + throttle lift modulates speed without slamming hydraulic brakes
    // on unloaded crests or >85% lateral-G tires (e.g. Eau Rouge, 130R, Blanchimont).
    const bool bEmergencyRacecraftBrake = bHasRacecraft
        && (In.Racecraft->InlineTtcS < 0.85 || In.Racecraft->bYellowFlagBlocked
            || (In.Racecraft->bHasContinuousFollow && In.Racecraft->FollowLaneWeight > 0.25 && In.Racecraft->FollowAccelCmdMps2 < -2.5));
    const bool bHighSpeedDrySweeper = !bWetActiveNow && !bEmergencyRacecraftBrake
        && (V >= 52.0)
        && (GoalSpeedMps >= 52.0)
        && (VMinNext120M >= 53.0)
        && ((V - GoalSpeedMps) < 15.0);

    double OutwardEdgeBreachM = 0.0;
    double PastHardEdgeOutM = 0.0;
    double CbfSteerBiasRad = 0.0;
    double CbfThrottleScale = 1.0;
    double CbfAccelCapMps2 = 100.0; // Unconstrained unless Tier 2/3 track-limit barrier triggers

    if (V > 8.0)
    {
        const double TauB = bEffectiveCenterlineMode ? 0.34 : 0.22;
        const double NDotPos = FMath::Max(0.0, CenterLatVelMps);
        const double NDotNeg = FMath::Max(0.0, -CenterLatVelMps);
        const double HR = (!bRightIsInsideApex)
            ? ((HardEdgeM - In.CenterLatM) - TauB * CenterLatVelMps - (NDotPos * NDotPos) / (2.0 * AvailLatGuardMps2))
            : 99.0;
        const double HL = (!bLeftIsInsideApex)
            ? ((HardEdgeM + In.CenterLatM) + TauB * CenterLatVelMps - (NDotNeg * NDotNeg) / (2.0 * AvailLatGuardMps2))
            : 99.0;

        // Exact 2-DOF dynamic bicycle steer sensitivity: d(delta)/d(ay) = L/V^2 + m_front / C_alpha_F
        const double FrontCornerStiff = FMath::Max(45000.0, Car.FrontCorneringStiffNPerRad);
        const double FrontComplianceRadPerMps2 = (EffMassKg * Car.StaticFrontShare) / FrontCornerStiff;
        const double DynSteerPerAy = (WheelbaseM / FMath::Max(100.0, V * V)) + FrontComplianceRadPerMps2;

        auto ApplyThreeTierBarrier = [&](double ViolM, double PastEdgeM, double InwardSign)
        {
            OutwardEdgeBreachM = FMath::Max(OutwardEdgeBreachM, ViolM);
            PastHardEdgeOutM = FMath::Max(PastHardEdgeOutM, PastEdgeM);

            if (LiveTrackLimitTier == ESimAtlasTrackLimitTier::AllFourOffTrack)
            {
                ActiveTrackLimitTier = ESimAtlasTrackLimitTier::AllFourOffTrack;
                // Tier 3 (All 4 Wheels Off-Track): VERY STRONG hard deterrence (NEVER bypassed!).
                const double ReqAyMps2 = FMath::Clamp(ViolM * 22.0 + 6.0, 0.0, PeakLatHereMps2 * 0.78);
                const double PhysSteerRad = ReqAyMps2 * DynSteerPerAy;
                CbfSteerBiasRad += InwardSign * FMath::Clamp(PhysSteerRad, 0.04, 0.16);
                CbfThrottleScale = 0.0;
                const double HardDecel = BaseBrakeDecel * FMath::Max(0.75, EllipLongBudget) * RearSafeW;
                CbfAccelCapMps2 = FMath::Min(CbfAccelCapMps2, -HardDecel);
                State.OnlineGripTrim = FMath::Clamp(State.OnlineGripTrim - 0.75 * SafeDt, 0.85, 1.02);
            }
            else
            {
                const bool bPhysPartialOff = (LiveTrackLimitTier == ESimAtlasTrackLimitTier::PartialOffTrack);
                // Smooth C^1 Tier 1 -> Tier 2 blend eliminates step-function steering & brake chatter!
                const double Tier2W = bPhysPartialOff ? 1.0 : SmoothStepRange(0.10, 0.28, ViolM);
                if (bPhysPartialOff || Tier2W > 0.35)
                {
                    if (static_cast<uint8>(ActiveTrackLimitTier) < static_cast<uint8>(ESimAtlasTrackLimitTier::PartialOffTrack))
                    {
                        ActiveTrackLimitTier = ESimAtlasTrackLimitTier::PartialOffTrack;
                    }
                }
                else if (ActiveTrackLimitTier == ESimAtlasTrackLimitTier::OnAsphalt)
                {
                    ActiveTrackLimitTier = ESimAtlasTrackLimitTier::KerbRiding;
                }

                // Smooth inward steering proportional to barrier penetration (later strictly capped by MF6.2 alpha_peak!).
                const double WetSteerCalm = bWetActiveNow ? 0.72 : 1.0;
                const double Tier1Ay = FMath::Clamp(ViolM * 2.5, 0.0, PeakLatHereMps2 * 0.14);
                const double Tier2Ay = FMath::Clamp((ViolM * 14.0 + 1.2) * WetSteerCalm, 0.0, PeakLatHereMps2 * 0.62);
                const double ReqAyMps2 = FMath::Lerp(Tier1Ay, Tier2Ay, Tier2W);
                const double PhysSteerRad = ReqAyMps2 * DynSteerPerAy;
                CbfSteerBiasRad += InwardSign * FMath::Clamp(PhysSteerRad, 0.0, bWetActiveNow ? 0.10 : 0.13);

                // Smooth throttle lift (restores front pitch load + aero drag before touching hydraulic brakes).
                const double Tier1ThrScale = 1.0 - 0.08 * SmoothStepRange(0.02, 0.14, ViolM);
                const double Tier2ThrScale = 1.0 - SmoothStepRange(0.02, 0.32, ViolM);
                CbfThrottleScale = FMath::Min(CbfThrottleScale, FMath::Lerp(Tier1ThrScale, Tier2ThrScale, Tier2W));

                // High-speed dry sweeper / high-lat-G zero-brake discipline:
                // Never fire predictive CBF hydraulic braking while still inside legal kerb during a fast
                // dry sweeper or high-lat-G sweep (> 48 m/s & RLat > 0.72); only apply hydraulic brake if
                // genuinely past the legal kerb edge (PastEdgeM > 0.10) or below sweeper speeds / in wet!
                const bool bSuppressSweeperCbfBrake = !bWetActiveNow
                    && (bHighSpeedDrySweeper || (V >= 48.0 && LiveRLatCbf > 0.72))
                    && (!bPhysPartialOff || PastEdgeM <= 0.10);
                if (V > 12.0 && Tier2W > 0.05 && !bSuppressSweeperCbfBrake)
                {
                    const double MaxFeasDecel = BaseBrakeDecel * FMath::Max(bWetActiveNow ? 0.42 : 0.55, EllipLongBudget) * RearSafeW;
                    const double ReqDecel = FMath::Clamp(
                        ((ViolM - 0.10) * (bWetActiveNow ? 12.5 : 16.0) + (bWetActiveNow ? 1.8 : 2.8)) * Tier2W,
                        0.0, MaxFeasDecel);
                    if (ReqDecel > 0.15)
                    {
                        CbfAccelCapMps2 = FMath::Min(CbfAccelCapMps2, -ReqDecel);
                    }
                }
                if (PastEdgeM > 0.04)
                {
                    State.OnlineGripTrim = FMath::Clamp(State.OnlineGripTrim - 0.25 * SafeDt, 0.90, 1.02);
                }
            }
        };

        if (HR < 0.0)
        {
            ApplyThreeTierBarrier(-HR, FMath::Max(0.0, In.CenterLatM - HardEdgeM), -1.0);
        }
        if (HL < 0.0)
        {
            ApplyThreeTierBarrier(-HL, FMath::Max(0.0, (-In.CenterLatM) - HardEdgeM), +1.0);
        }
        // Always enforce Tier 3 even if on inside apex (4 wheels cutting inside grass is strictly illegal too!).
        if (LiveTrackLimitTier == ESimAtlasTrackLimitTier::AllFourOffTrack && OutwardEdgeBreachM <= 1.e-4)
        {
            const double InwardSign = (In.CenterLatM >= 0.0) ? -1.0 : +1.0;
            ApplyThreeTierBarrier(FMath::Abs(In.CenterLatM) - HardEdgeM, FMath::Abs(In.CenterLatM) - HardEdgeM, InwardSign);
        }
        // Weak Tier 1 inward poise when legally riding kerb on outer edge without yet tripping CBF.
        else if (LiveTrackLimitTier == ESimAtlasTrackLimitTier::KerbRiding && OutwardEdgeBreachM <= 1.e-4)
        {
            const double KerbPenM = FMath::Max(0.0, FMath::Abs(In.CenterLatM) - WhiteLineEdgeM);
            const double InwardSign = (In.CenterLatM >= 0.0) ? -1.0 : +1.0;
            const double OutwardVel = (In.CenterLatM >= 0.0) ? CenterLatVelMps : -CenterLatVelMps;
            if (OutwardVel > 0.15)
            {
                const double PhysSteerRad = (FMath::Clamp(KerbPenM * 3.0, 0.0, 2.0) * WheelbaseM) / FMath::Max(120.0, V * V);
                CbfSteerBiasRad += InwardSign * FMath::Clamp(PhysSteerRad, 0.0, 0.022);
            }
        }
    }

    Out.TrackLimitTier = static_cast<uint8>(ActiveTrackLimitTier);
    Out.TrackLimitFeedback = EvaluateTrackLimitCost(
        FMath::Abs(In.CenterLatM), EffectiveHalfWForEdge, Car.HalfWidth, KerbAllowHere);

    // Apply friction-circle-feasible CBF longitudinal acceleration cap cleanly BEFORE pedal inverse!
    if (CbfAccelCapMps2 < CmdAccelMps2)
    {
        CmdAccelMps2 = CbfAccelCapMps2;
    }

    double SimLatErrM = CrossTrackErrM;
    double SimHeadErrRad = HeadingErrRad;
    double UnfulfilledFrontSteerRad = 0.0;
    for (int32 Sub = 0; Sub < LatSubsteps; ++Sub)
    {
        const double SteerEyRad = FMath::Clamp(KyRadPerM * SimLatErrM, -0.18, 0.18);
        const double SteerPsiRad = FMath::Clamp(KpsiRadPerRad * SimHeadErrRad, -0.16, 0.16);
        const double YawTargetRadS = V * CurvFfInvM;
        // Filtered yaw rate eliminates 60 Hz Chaos kerb/suspension jitter in steerRms.
        const double YawDampTerm = Profile.YawDampGain * (YawTargetRadS - State.FilteredYawRateRadS) * FMath::Clamp(V / 32.0, 0.15, 1.0);
        double RawSteerRad = SteerFfRad + SteerEyRad + SteerPsiRad + YawDampTerm + CountersteerRad + SplitMuSteerRad + CbfSteerBiasRad;
        // Gentle C^1 inside-edge grass protection: only if car actually crosses past HardEdgeM on an inside apex,
        // nudge smoothly back inside the white line without violent countersteer or braking!
        const double PastAnyEdgeM = FMath::Abs(In.CenterLatM) - HardEdgeM;
        if (PastAnyEdgeM > 0.02 && OutwardEdgeBreachM <= 1.e-4 && V > 10.0)
        {
            const double InwardNudgeSign = (In.CenterLatM >= 0.0) ? -1.0 : 1.0;
            RawSteerRad += InwardNudgeSign * FMath::Clamp(PastAnyEdgeM * 0.12, 0.0, 0.06);
        }

        // Front-slip-capped Smooth-CBF allocation (surgical borrow from Contender C):
        // Smoothly relaxes from 1.28*alpha_peak in slow chicanes (12..18 m/s) to 1.12*alpha_peak at
        // high speed (>32 m/s) while preserving SteerFfRad turn-in authority. Any unfulfilled inward
        // curvature near the outer edge converts directly into throttle lift (pitching load onto front tires!).
        if (V > 12.0 && Profile.FrontWashoutLimitGain > 0.05)
        {
            const double HighSpeedW = SmoothStepRange(18.0, 32.0, V);
            const double SlipMult = FMath::Lerp(1.28, (OutwardEdgeBreachM > 0.05) ? 1.14 : 1.12, HighSpeedW);
            const double MaxFrontSlipAllowed = AlphaPeakFrontRad * SlipMult;
            const double ClampLo = FMath::Min(SteerFfRad, FrontVelAngle - MaxFrontSlipAllowed);
            const double ClampHi = FMath::Max(SteerFfRad, FrontVelAngle + MaxFrontSlipAllowed);
            const double ClampedFrontSteer = FMath::Clamp(RawSteerRad, ClampLo, ClampHi);
            const double SteerClipMag = FMath::Abs(RawSteerRad - ClampedFrontSteer);
            UnfulfilledFrontSteerRad = FMath::Max(UnfulfilledFrontSteerRad, SteerClipMag);
            RawSteerRad = FMath::Lerp(RawSteerRad, ClampedFrontSteer, FMath::Clamp(Profile.FrontWashoutLimitGain, 0.0, 1.0));
        }

        if (bOnGravel && !(bHasRacecraft && In.Racecraft->bReleaseGravelSteerClamp))
        {
            RawSteerRad = FMath::Clamp(RawSteerRad, -TourDrive::AiGravelSteerCapRad, TourDrive::AiGravelSteerCapRad);
        }

        RawSteerRad = FMath::Clamp(RawSteerRad, -LimitRad, LimitRad);
        State.FilteredSteerRad += SteerAlpha * (RawSteerRad - State.FilteredSteerRad);

        // Kinematic error prediction for 2nd substep at 30 fps.
        SimLatErrM += (V * FMath::Sin(SimHeadErrRad)) * SubDt;
        SimHeadErrRad += (YawTargetRadS - State.FilteredYawRateRadS) * SubDt;
    }

    // Coupled front-slip-capped Smooth-CBF speed-trim law: if front tires hit their MF6.2 peak slip ceiling
    // while near the outer edge, release throttle proportionally (dv/v = -0.5 * dkappa / kappa) to transfer
    // front pitch load and tighten turn radius without slamming hydraulic brakes!
    if (UnfulfilledFrontSteerRad > 1.e-3 && OutwardEdgeBreachM > 0.04 && V > 16.0)
    {
        const double UnfulfilledCurv = UnfulfilledFrontSteerRad / WheelbaseM;
        const double SpeedTrimFrac = FMath::Clamp(0.5 * UnfulfilledCurv / FMath::Max(FMath::Abs(CurvFfInvM), 0.004), 0.0, 0.85);
        CbfThrottleScale = FMath::Min(CbfThrottleScale, 1.0 - SpeedTrimFrac);
    }

    Out.SteeringNorm = float(FMath::Clamp(State.FilteredSteerRad / LimitRad, -1.0, 1.0));

    // ------------------------------------------------------------------------
    // 5. Caliper-Torque Inverse Braking + Single-Envelope Friction-Ellipse Throttle
    // ------------------------------------------------------------------------
    const double RawLatAccelMps2 = FMath::Abs(In.YawRateRadS * V);
    State.FilteredLatAccelMps2 += SimAtlasTrackerDetail::ExpAlpha(SafeDt, 0.045) * (RawLatAccelMps2 - State.FilteredLatAccelMps2);

    const double PeakLatMps2 = FMath::Max(
        4.0,
        (Car.Grip * ThermalGripScale * CombinedWetGrip * (EffMassKg * 9.81 + AeroDfLiveN)) / EffMassKg);
    const double RLat = FMath::Clamp(State.FilteredLatAccelMps2 / PeakLatMps2, 0.0, 0.99);
    Out.LateralUtilRatio = RLat;

    // Friction-ellipse trail-braking envelope (honors High deep trail-braking vs Low early shed!).
    const double EarlyShedShare = FMath::Clamp(1.0 - 1.15 * RLat, 0.0, 1.0);
    const double EllipseShare = FMath::Pow(FMath::Max(0.0, 1.0 - RLat * RLat), Profile.TrailBrakeExponent);
    const double TrailBrakeShare = FMath::Lerp(EarlyShedShare, EllipseShare, Profile.TrailBrakeBlend);
    Out.TrailBrakeShare = TrailBrakeShare;

    // Total longitudinal force required at the wheels (accounting for real grade, aero drag, wind drag, water drag, damage roll).
    const double GradeForceN = EffMassKg * 9.81 * FMath::Sin(FMath::Atan(FMath::Clamp(QHere.Grade, -0.45, 0.45)));
    const double CornerScrubN = EffMassKg * State.FilteredLatAccelMps2 * FMath::Sin(FMath::Min(0.16, 0.45 * FMath::Abs(State.FilteredSteerRad)));
    const double TotalResistN = Car.Resistance(V) + P16.AeroDragExtraN + P16.RollingExtraN + GradeForceN + CornerScrubN + In.LocalWaterDragN;
    const double RequiredForceN = EffMassKg * CmdAccelMps2 + TotalResistN;

    // Measured longitudinal acceleration for closed-loop slip-aware brake trimming.
    const double MeasAccelMps2 = (V - State.PrevSpeedMps) / SafeDt;
    State.PrevSpeedMps = V;
    State.FilteredAccelMps2 += SimAtlasTrackerDetail::ExpAlpha(SafeDt, 0.05) * (MeasAccelMps2 - State.FilteredAccelMps2);

    double TargetBrake = 0.0;
    double TargetThrottle = 0.0;

    // High-speed dry sweeper lift-before-brake gate: inside pure >187 kph sweepers (VMinNext120M >= 53 m/s)
    // without emergency / Tier 3 all-4-off / deep physical off-track, shed mild overspeed via aero drag +
    // throttle lift ONLY (TargetBrake = 0.0) instead of slamming hydraulic brakes on unloaded crests!
    const bool bSweeperLiftOnly = bHighSpeedDrySweeper
        && (ActiveTrackLimitTier != ESimAtlasTrackLimitTier::AllFourOffTrack)
        && !(LiveTrackLimitTier == ESimAtlasTrackLimitTier::PartialOffTrack && PastHardEdgeOutM > 0.10);

    if (RequiredForceN < -45.0 && !bSweeperLiftOnly)
    {
        const double BrakeForceReqN = -RequiredForceN;
        // Exact caliper-torque maximum force for GT3 (2 front + 2 rear wheels), accounting for front/rear balance
        // and realistic warm sintered pad bite (~0.86 of peak hot optimum); for EV / SU7 Ultra (regen + hydraulic),
        // use BrakeCapacityN directly. Bosch M5 slip-trim closes the loop on both!
        const double WheelR = FMath::Max(0.15, Car.WheelRadiusM);
        const double CaliperMaxN = (Car.bGT3 && Car.BrakeTorqueFrontNm > 100.0 && Car.BrakeTorqueRearNm > 50.0)
            ? (2.0 * (Car.BrakeTorqueFrontNm + Car.BrakeTorqueRearNm) / WheelR) * 0.86 * FMath::Clamp(Phys16.BrakeFadeScale, 0.45, 1.0)
            : FMath::Max(5000.0, Car.BrakeCapacityN(V) * FMath::Clamp(Phys16.BrakeFadeScale, 0.45, 1.0));

        double DesiredEffPedal = FMath::Clamp(BrakeForceReqN / FMath::Max(4000.0, CaliperMaxN), 0.0, 1.0);

        // Fast Bosch M5 slip-aware closed-loop trim: drives deceleration smoothly to 92-95% peak tire braking
        // without over-locking, and immediately releases if speed drops below target parabola.
        if (Phys16.bHasWheelSlip && State.PrevBrake > 0.12 && !In.bShiftActive)
        {
            const double PeakBrkSlip = FMath::Max(
                FMath::Max(-Phys16.WheelSlipRatio[0], -Phys16.WheelSlipRatio[1]),
                FMath::Max(-Phys16.WheelSlipRatio[2], -Phys16.WheelSlipRatio[3]));
            const double AccelDeficit = State.FilteredAccelMps2 - CmdAccelMps2; // > 0 means not decelerating hard enough
            if (AccelDeficit > 0.45 && PeakBrkSlip < 0.078)
            {
                State.BrakeSlipTrim = FMath::Clamp(State.BrakeSlipTrim + 1.80 * SafeDt, -0.20, 0.38);
            }
            else if (PeakBrkSlip > 0.105 || (AccelDeficit < -0.9 && V < LimitingAheadSpeedMps + 0.6))
            {
                State.BrakeSlipTrim = FMath::Clamp(State.BrakeSlipTrim - 1.60 * SafeDt, -0.20, 0.38);
            }
            else
            {
                State.BrakeSlipTrim *= FMath::Exp(-SafeDt / 0.35);
            }
            DesiredEffPedal = FMath::Clamp(DesiredEffPedal + State.BrakeSlipTrim, 0.0, 1.0);
        }
        else
        {
            State.BrakeSlipTrim *= FMath::Exp(-SafeDt / 0.20);
        }

        // Apply physical friction-ellipse braking cap in LINEAR force space BEFORE InvertBrakePedalMap!
        // Never apply TrailBrakeShare after pedal gamma inversion (0.50^1.65 = 0.31 would starve 70% of brakes!).
        const bool bEmergencyBrake = (bHasRacecraft && (In.Racecraft->InlineTtcS < 0.85 || In.Racecraft->bYellowFlagBlocked))
            || (ActiveTrackLimitTier == ESimAtlasTrackLimitTier::AllFourOffTrack)
            || (!bWetActiveNow && LiveTrackLimitTier == ESimAtlasTrackLimitTier::PartialOffTrack && PastHardEdgeOutM > 0.10);
        const double PhysEllipseShare = FMath::Sqrt(FMath::Max(0.20, 1.0 - RLat * RLat));
        const double HeavyBrkW = SmoothStepRange(-2.5, -6.5, CmdAccelMps2);
        const double EffTrailCap = bEmergencyBrake
            ? 1.0
            : FMath::Lerp(FMath::Max(TrailBrakeShare, PhysEllipseShare * 0.72), PhysEllipseShare, HeavyBrkW);
        DesiredEffPedal = FMath::Clamp(DesiredEffPedal, 0.0, EffTrailCap);

        // Invert TourBrakeController::MapPedal(Deadzone, Exponent) for exact hydraulic parity!
        const double RawPedal = InvertBrakePedalMap(DesiredEffPedal, Car.BrakePedalDeadzone, Car.BrakePedalExponent);
        TargetBrake = FMath::Clamp(RawPedal, 0.0, Profile.MaxBrakePedal);
        Out.bTrailBraking = (TargetBrake > 0.04 && RLat > 0.18);
    }
    else
    {
        State.BrakeSlipTrim = 0.0;
        if (RequiredForceN > 15.0)
        {
            // Single-envelope friction-ellipse driven-axle traction limit (RWD for GT3, AWD for SU7 Ultra):
            const double EngineMaxN = FMath::Max(500.0, FTourAIMultiLaneAtlas::EvalRealDriveForceN(Car, V));
            const double RearLatEllip = FMath::Sqrt(FMath::Max(0.10, 1.0 - RLat * RLat));
            const double DrivenFzAxle = (Car.DrivenGripFraction > 0.85)
                ? (2.0 * (FzFrontWheelN + FzRearWheelN))
                : (2.0 * FzRearWheelN);
            const double DrivenTractionMaxN = FMath::Max(
                1000.0,
                DrivenFzAxle * Car.DriveGrip * ThermalGripScale * CombinedWetGrip * Profile.ThrottleGripUse * RearLatEllip);
            const double CornerTractionW = SmoothStepRange(0.45, 0.85, RLat);
            const double EffectiveCapN = FMath::Lerp(EngineMaxN, FMath::Min(EngineMaxN, DrivenTractionMaxN), CornerTractionW);
            const double DesiredForce = FMath::Min(RequiredForceN, EffectiveCapN);

            // On straights & corner exits (RLat < 0.50), whenever SpeedErrMps > 0.15 m/s and not capped
            // by a braking zone or racecraft follower, command crisp 1.00 WOT (eliminates 0.75-0.87 straight lift!).
            const bool bFreeStraightWot = (SpeedErrMps > 0.12) && (RLat < 0.50) && (CmdAccelMps2 >= ReqTrackAccelMps2 - 0.05);
            if (bFreeStraightWot)
            {
                TargetThrottle = 1.0;
            }
            else
            {
                const double RawFrac = FMath::Clamp(DesiredForce / EngineMaxN, 0.0, 1.0);
                TargetThrottle = Car.bUltra
                    ? FMath::Clamp((FMath::Sqrt(0.16 + 2.4 * RawFrac) - 0.4) / 1.2, 0.0, 1.0)
                    : RawFrac;
            }

            // Direct rear slip-angle guard (engages past 85% of MF6.2 alpha_peak_R, ~5.8-6.8 deg,
            // with decisive oversteer catch past 8.5 deg).
            const double EffectiveSlip = FMath::Max(AbsRearSlip, In.MeasuredSlipRad * 0.90);
            const double SlipGuardOnset = FMath::Min(Profile.SlipReserveStartRad, AlphaPeakRearRad * 0.85);
            if (EffectiveSlip > SlipGuardOnset)
            {
                const double SlipScale = FMath::Clamp(
                    1.0 - 9.5 * (EffectiveSlip - SlipGuardOnset),
                    0.12, 1.0);
                TargetThrottle *= SlipScale;
            }

            // Compound-exact rear thermal flash management directly from FVehicleEnvelope::HotRearFlashOnsetC
            // (126 C for Dry Pirelli DHE -> 100% bit-identical dry baseline; 105 C for Wet WHB -> prevents 234 C wet rear melt!).
            const double FlashOnsetC = (Car.HotRearFlashOnsetC > 60.0) ? Car.HotRearFlashOnsetC : 126.0;
            if (RearTempC > FlashOnsetC)
            {
                const double ThermalTrim = FMath::Clamp(1.0 - 0.022 * (RearTempC - FlashOnsetC), Car.bWetMode ? 0.45 : 0.65, 1.0);
                TargetThrottle *= ThermalTrim;
            }

            if (bOnGravel)
            {
                TargetThrottle = FMath::Min(TargetThrottle, TourDrive::AiGravelThrottleCap);
            }
        }
    }

    // Severe front-washout & friction-circle CBF throttle modulation (CBF braking already applied via CmdAccelMps2!).
    const double AbsFrontSlip = FMath::Abs(FrontSlipRad);
    const double FrontWashoutW = (V > 14.0)
        ? SmoothStepRange(AlphaPeakFrontRad * 1.25, AlphaPeakFrontRad * 1.55, AbsFrontSlip)
        : 0.0;
    const double WashoutThrottleScale = FMath::Lerp(1.0, 0.25, FrontWashoutW);
    TargetThrottle *= FMath::Min(CbfThrottleScale, WashoutThrottleScale);

    // Smooth, crisp pedal actuation (no hard PrevBrake > 0.002 stall lock!).
    const double BrakeAttackRate = 24.0;
    const double BrakeReleaseRate = FMath::Max(8.0, Profile.BrakeReleaseRatePerS * 1.45);
    const double MaxBrkStep = ((TargetBrake >= State.PrevBrake) ? BrakeAttackRate : BrakeReleaseRate) * SafeDt;
    State.PrevBrake = FMath::Clamp(
        State.PrevBrake + FMath::Clamp(TargetBrake - State.PrevBrake, -MaxBrkStep, MaxBrkStep),
        0.0, 1.0);

    // Prevent simultaneous heavy brake + throttle overlap, while releasing throttle cleanly once brake < 0.04.
    if (State.PrevBrake > 0.04)
    {
        TargetThrottle = 0.0;
        State.SteadyBrakeTimeS += SafeDt;
    }
    else
    {
        State.SteadyBrakeTimeS = 0.0;
    }

    const double ThrAttackRate = FMath::Max(10.0, Profile.ThrottleRampPerS * 2.20);
    const double ThrReleaseRate = 24.0;
    const double MaxThrStep = ((TargetThrottle >= State.PrevThrottle) ? ThrAttackRate : ThrReleaseRate) * SafeDt;
    State.PrevThrottle = FMath::Clamp(
        State.PrevThrottle + FMath::Clamp(TargetThrottle - State.PrevThrottle, -MaxThrStep, MaxThrStep),
        0.0, 1.0);

    Out.Brake = float(State.PrevBrake);
    Out.Throttle = float(State.PrevThrottle);
    return Out;
}
}
