#include "TourAero.h"

namespace TourAero
{
namespace
{
    double DynamicPressureForce(double Rho, double Area, double Speed)
    {
        return .5 * Rho * Area * Speed * Speed;
    }

    double Safe(double Value, double Fallback)
    {
        return FMath::IsFinite(Value) ? Value : Fallback;
    }

    double TableFactor(const TArray<FAeroMapPoint>& Curve, double HeightM)
    {
        if (Curve.Num() == 0) return 1.;
        if (Curve.Num() == 1) return FMath::Max(.05, Curve[0].Factor);
        // The map is a setup-time table; sort a local copy only if needed so
        // evaluation is always deterministic and robust to unsorted input.
        const TArray<FAeroMapPoint>* Source = &Curve;
        TArray<FAeroMapPoint> Sorted;
        bool bSorted = true;
        for (int32 I = 1; I < Curve.Num(); ++I)
            if (Curve[I].HeightM < Curve[I - 1].HeightM) { bSorted = false; break; }
        if (!bSorted)
        {
            Sorted = Curve;
            Sorted.Sort([](const FAeroMapPoint& A, const FAeroMapPoint& B) { return A.HeightM < B.HeightM; });
            Source = &Sorted;
        }
        const TArray<FAeroMapPoint>& P = *Source;
        if (HeightM <= P[0].HeightM) return FMath::Clamp(P[0].Factor, .05, 5.);
        if (HeightM >= P.Last().HeightM) return FMath::Clamp(P.Last().Factor, .05, 5.);
        for (int32 I = 1; I < P.Num(); ++I)
        {
            if (HeightM <= P[I].HeightM)
            {
                const double Span = P[I].HeightM - P[I - 1].HeightM;
                const double T = Span > 1.e-12 ? (HeightM - P[I - 1].HeightM) / Span : 0.;
                return FMath::Clamp(FMath::Lerp(P[I - 1].Factor, P[I].Factor, T), .05, 5.);
            }
        }
        return 1.;
    }
}

FAeroMap FAeroMap::Production()
{
    // Defaults already equal the calibrated scalar model. Sensitivities stay 0.
    return FAeroMap();
}

FAeroMap FAeroMap::GTRoadCar()
{
    FAeroMap Map;
    Map.RideHeightSensitivity = .90;
    Map.PitchSensitivity = .55;       // 1 deg nose-up shifts ~1 % of downforce rearward
    Map.PitchTotalSensitivity = -.06; // slight total loss with pitch
    Map.RollSensitivity = .28;
    Map.RollTotalLoss = .03;
    Map.YawDrag = .85;
    Map.YawDownforceLoss = .18;
    Map.SideArea = 2.15;
    Map.SideForceCoeff = 1.60;
    Map.SideForceMaxCoeff = 1.10;
    Map.AeroCpBehindCgM = .25;
    Map.CoolingDragCdA = .045;
    Map.CoolingOpenTempC = 70.;
    Map.CoolingFullTempC = 120.;
    Map.DraftingStrength = .36;
    Map.DraftingDownforceLoss = .14;
    Map.DraftingDecayM = 25.;
    return Map;
}

FAeroMap FAeroMap::GT3Race()
{
    FAeroMap Map;
    Map.CdA = 0.95;
    Map.DownArea = 2.40;
    // [Source/Rationale] Huracan GT3 EVO2 static CG is 42/58 (CgFromFrontAxleM = 1.537 m on
    // 2.65 m wheelbase). Real mid-engine FIA GT3 aero setups run ~39% front downforce share
    // (3% rearward of static weight) so Center of Pressure sits behind CG (CopFromFrontM =
    // 1.617 m -> CpBehindCgM = +0.080 m), keeping gripF < 0.420 for weathervane yaw stability
    // at 180-260 km/h while preserving crisp turn-in and trail-brake rotation.
    Map.FrontBalance = 0.39;
    Map.WheelbaseM = 2.65;
    Map.CgFromFrontAxleM = 1.537;
    Map.TrackM = 1.60;
    Map.RideHeightRefFrontM = .10;
    Map.RideHeightRefRearM = .10;
    Map.RideHeightSensitivity = .55;
    // [Rationale] GT3 race splitter stalls only near ground bottoming (18 mm)
    // rather than road-car 30 mm so hard 260 km/h braking dive stays smooth.
    Map.StallRideHeightM = .018;
    Map.PitchSensitivity = .35;
    Map.PitchTotalSensitivity = -.05;
    Map.RollSensitivity = .20;
    Map.RollTotalLoss = .02;
    Map.YawDrag = .85;
    Map.YawDownforceLoss = .18;
    Map.SideArea = 2.05;
    Map.SideForceCoeff = 1.55;
    Map.SideForceMaxCoeff = 1.10;
    Map.AeroCpBehindCgM = .10;
    Map.YawRateDampingCoeff = Gt3YawRateDampingCoeff;
    Map.CoolingDragCdA = 0.;
    // [Source/Rationale] FIA GT3 realistic 65-70 m slipstream wake envelope & asymmetric
    // front-biased dirty-air downforce washout (RFC-AI-3.0-Racecraft Sec 1.3 & 6.3).
    Map.DraftingStrength = Gt3DraftingStrength;
    Map.DraftingDownforceLoss = .14;
    Map.DraftingFrontDownforceLoss = Gt3DraftingFrontDownforceLoss;
    Map.DraftingRearDownforceLoss = Gt3DraftingRearDownforceLoss;
    Map.DraftingDecayM = Gt3DraftingDecayM;
    Map.DraftingTaperStartM = Gt3DraftingTaperStartM;
    Map.DraftingMaxRangeM = Gt3DraftingMaxRangeM;
    return Map;
}

FAeroMap FAeroMap::ForVehicle(const TourUltra::FVehicleProfile& Profile)
{
    if (!Profile.IsGt3Class())
    {
        return GTRoadCar();
    }
    FAeroMap Map = GT3Race();
    switch (Profile.VehicleId)
    {
    case ETourVehicleId::Porsche992Gt3R:
        Map.RideHeightRefFrontM = Porsche992Aero::RideHeightRefFrontM;
        Map.RideHeightRefRearM = Porsche992Aero::RideHeightRefRearM;
        Map.RideHeightSensitivity = Porsche992Aero::RideHeightSensitivity;
        Map.PitchSensitivity = Porsche992Aero::PitchSensitivity;
        Map.StallRideHeightM = Porsche992Aero::StallRideHeightM;
        Map.SideArea = Porsche992Aero::SideArea;
        Map.AeroCpBehindCgM = Porsche992Aero::AeroCpBehindCgM;
        if (Profile.TrackM > 0.5) Map.TrackM = Profile.TrackM;
        break;
    case ETourVehicleId::MercedesAmgGt3Evo:
        Map.RideHeightRefFrontM = MercedesAmgAero::RideHeightRefFrontM;
        Map.RideHeightRefRearM = MercedesAmgAero::RideHeightRefRearM;
        Map.RideHeightSensitivity = MercedesAmgAero::RideHeightSensitivity;
        Map.PitchSensitivity = MercedesAmgAero::PitchSensitivity;
        Map.StallRideHeightM = MercedesAmgAero::StallRideHeightM;
        Map.SideArea = MercedesAmgAero::SideArea;
        Map.AeroCpBehindCgM = MercedesAmgAero::AeroCpBehindCgM;
        if (Profile.TrackM > 0.5) Map.TrackM = Profile.TrackM;
        break;
    case ETourVehicleId::BmwM4Gt3:
        Map.RideHeightRefFrontM = BmwM4Aero::RideHeightRefFrontM;
        Map.RideHeightRefRearM = BmwM4Aero::RideHeightRefRearM;
        Map.RideHeightSensitivity = BmwM4Aero::RideHeightSensitivity;
        Map.PitchSensitivity = BmwM4Aero::PitchSensitivity;
        Map.StallRideHeightM = BmwM4Aero::StallRideHeightM;
        Map.SideArea = BmwM4Aero::SideArea;
        Map.AeroCpBehindCgM = BmwM4Aero::AeroCpBehindCgM;
        if (Profile.TrackM > 0.5) Map.TrackM = Profile.TrackM;
        break;
    case ETourVehicleId::McLaren720SGt3:
        Map.RideHeightRefFrontM = McLaren720SAero::RideHeightRefFrontM;
        Map.RideHeightRefRearM = McLaren720SAero::RideHeightRefRearM;
        Map.RideHeightSensitivity = McLaren720SAero::RideHeightSensitivity;
        Map.PitchSensitivity = McLaren720SAero::PitchSensitivity;
        Map.StallRideHeightM = McLaren720SAero::StallRideHeightM;
        Map.SideArea = McLaren720SAero::SideArea;
        Map.AeroCpBehindCgM = McLaren720SAero::AeroCpBehindCgM;
        if (Profile.TrackM > 0.5) Map.TrackM = Profile.TrackM;
        break;
    case ETourVehicleId::HuracanGt3:
    default:
        break;
    }
    Map.CdA = Profile.BaseCdA;
    Map.DownArea = Profile.BaseClA;
    Map.FrontBalance = Profile.FrontAeroBalance;
    Map.WheelbaseM = Profile.WheelbaseM;
    Map.CgFromFrontAxleM = Profile.CgFromFrontAxleM;
    return Map;
}

double RideHeightFactor(double HeightM, double RefM, const FAeroMap& Map, bool bFront, bool* bStalled)
{
    if (bStalled) *bStalled = false;
    if (!FMath::IsFinite(HeightM) || !FMath::IsFinite(RefM) || !(RefM > 1.e-4)) return 1.;
    if (Map.bUseRideHeightTable)
    {
        const TArray<FAeroMapPoint>& Table = bFront ? Map.FrontRideHeightCurve : Map.RearRideHeightCurve;
        if (Table.Num() >= 2)
        {
            if (bStalled && Map.RideHeightSensitivity > 0.)
                *bStalled = HeightM < Map.StallRideHeightM;
            return TableFactor(Table, HeightM);
        }
    }
    if (Map.RideHeightSensitivity == 0.) return 1.;
    const double MinH = FMath::Min(Map.MinRideHeightM, Map.StallRideHeightM);
    const double StallH = Map.StallRideHeightM;
    double Factor;
    if (HeightM < StallH)
    {
        if (bStalled) *bStalled = true;
        const double Span = FMath::Max(1.e-9, StallH - MinH);
        const double T = FMath::SmoothStep(0., 1., (HeightM - MinH) / Span);
        const double AtStall = 1. + Map.RideHeightSensitivity * (RefM - StallH) / RefM;
        Factor = FMath::Lerp(Map.StallDownforceFactor, AtStall, T);
    }
    else
    {
        Factor = 1. + Map.RideHeightSensitivity * (RefM - HeightM) / RefM;
    }
    return FMath::Clamp(Factor, Map.MinGroundEffectFactor, Map.MaxGroundEffectFactor);
}

double DraftStrengthAtGap(double GapM, double SpeedMps, const FAeroMap& Map)
{
    if (!(Map.DraftingStrength > 0.)) return 0.;
    if (!FMath::IsFinite(GapM) || !FMath::IsFinite(SpeedMps)) return 0.;
    if (GapM <= 0.) return 1.;
    if (Map.DraftingMaxRangeM > 0. && GapM >= Map.DraftingMaxRangeM) return 0.;
    const double Decay = FMath::Max(DraftDecayMinM, Map.DraftingDecayM)
        * FMath::Clamp(DraftDecaySpeedOffset + SpeedMps / DraftDecaySpeedRefMps,
            DraftDecaySpeedScaleMin, DraftDecaySpeedScaleMax);
    double Strength = FMath::Exp(-GapM / Decay);
    if (Map.DraftingMaxRangeM > 0.)
    {
        const double TaperStart = FMath::Clamp(Map.DraftingTaperStartM, 0., Map.DraftingMaxRangeM);
        if (GapM > TaperStart)
        {
            const double TaperSpan = Map.DraftingMaxRangeM - TaperStart;
            if (TaperSpan > 1.e-9)
            {
                const double U = FMath::Clamp((GapM - TaperStart) / TaperSpan, 0., 1.);
                // C^1 raised-cosine taper: value=1, slope=0 at U=0; value=0, slope=0 at U=1.
                const double Taper = 0.5 * (1.0 + FMath::Cos(PI * U));
                Strength *= Taper;
            }
            else
            {
                return 0.;
            }
        }
    }
    return FMath::Clamp(Strength, 0., 1.);
}

double WakeHalfWidthM(double GapM, double LeadWidthM)
{
    if (!FMath::IsFinite(GapM) || !FMath::IsFinite(LeadWidthM)) return 0.;
    const double SafeGapM = FMath::Max(0., GapM);
    const double SafeLeadWidthM = FMath::Max(0., LeadWidthM);
    return FMath::Min(Gt3WakeMaxHalfWidthM,
        0.5 * SafeLeadWidthM + Gt3WakeBaseMarginM + Gt3WakeSpreadRate * SafeGapM);
}

FAeroOutput Evaluate(const FAeroState& State, const FAeroMap& Map)
{
    FAeroOutput Out;
    const bool bFinite = FMath::IsFinite(State.SpeedMps) && FMath::IsFinite(State.RideHeightFrontM)
        && FMath::IsFinite(State.RideHeightRearM) && FMath::IsFinite(State.PitchRad)
        && FMath::IsFinite(State.RollRad) && FMath::IsFinite(State.YawRad)
        && FMath::IsFinite(State.DraftFactor) && FMath::IsFinite(State.CoolantTempC)
        && FMath::IsFinite(Map.AirDensity) && FMath::IsFinite(Map.CdA) && FMath::IsFinite(Map.DownArea);
    if (!bFinite) return Out;

    const double V = FMath::Abs(State.SpeedMps);
    const double Q = .5 * Map.AirDensity * V * V;
    Out.BaseDragN = .5 * Map.AirDensity * Map.CdA * V * V;
    const double DownBase = .5 * Map.AirDensity * Map.DownArea * V * V;

    // Ground effect per axle.
    bool bStallFront = false, bStallRear = false;
    Out.RideHeightFactorFront = RideHeightFactor(State.RideHeightFrontM, Map.RideHeightRefFrontM, Map, true, &bStallFront);
    Out.RideHeightFactorRear = RideHeightFactor(State.RideHeightRearM, Map.RideHeightRefRearM, Map, false, &bStallRear);
    Out.bStalledFront = bStallFront;
    Out.bStalledRear = bStallRear;

    // Attitude clamped to a physical range so blow-ups cannot produce forces.
    const double Pitch = FMath::Clamp(State.PitchRad, -.35, .35);
    const double Roll = FMath::Clamp(State.RollRad, -.35, .35);
    const double Yaw = FMath::Clamp(State.YawRad, -1.2, 1.2);

    const double FrontPitch = FMath::Clamp(1. - Map.PitchSensitivity * Pitch, .05, 2.5);
    const double RearPitch = FMath::Clamp(1. + Map.PitchSensitivity * Pitch, .05, 2.5);
    Out.PitchFactorFront = FrontPitch;
    Out.PitchFactorRear = RearPitch;
    const double TotalPitch = FMath::Clamp(1. + Map.PitchTotalSensitivity * Pitch, .2, 2.);

    const double SinYaw = FMath::Sin(Yaw);
    const double SinYaw2 = SinYaw * SinYaw;
    Out.YawDownforceFactor = FMath::Clamp(1. - Map.YawDownforceLoss * SinYaw2, .2, 1.);

    const double Draft = FMath::Clamp(State.DraftFactor, 0., 1.);
    Out.DraftDragFactor = FMath::Clamp(1. - FMath::Max(0., Map.DraftingStrength) * Draft, Map.DraftingMinFactor, 1.);
    const bool bUseAsymmetricDraft = (Map.DraftingFrontDownforceLoss > 0. || Map.DraftingRearDownforceLoss > 0.) && Draft > 0.;
    const double DraftDownforce = bUseAsymmetricDraft
        ? 1.
        : FMath::Clamp(1. - FMath::Max(0., Map.DraftingDownforceLoss) * Draft, DraftDownforceMinFactor, 1.);
    if (bUseAsymmetricDraft)
    {
        const double FrontLoss = Map.DraftingFrontDownforceLoss > 0.
            ? Map.DraftingFrontDownforceLoss
            : FMath::Max(0., Map.DraftingDownforceLoss);
        const double RearLoss = Map.DraftingRearDownforceLoss > 0.
            ? Map.DraftingRearDownforceLoss
            : FMath::Max(0., Map.DraftingDownforceLoss);
        Out.DraftFrontDownforceFactor = FMath::Clamp(1. - FrontLoss * Draft, DraftDownforceMinFactor, 1.);
        Out.DraftRearDownforceFactor = FMath::Clamp(1. - RearLoss * Draft, DraftDownforceMinFactor, 1.);
    }
    else
    {
        Out.DraftFrontDownforceFactor = DraftDownforce;
        Out.DraftRearDownforceFactor = DraftDownforce;
    }

    const double RollShift = FMath::Clamp(Map.RollSensitivity * Roll, -.45, .45);
    const double RollLoss = FMath::Clamp(1. - FMath::Max(0., Map.RollTotalLoss) * FMath::Abs(Roll), .2, 1.);

    // Cooling drag.
    const double CoolSpan = FMath::Max(1.e-6, Map.CoolingFullTempC - Map.CoolingOpenTempC);
    Out.CoolingOpen = FMath::Clamp((State.CoolantTempC - Map.CoolingOpenTempC) / CoolSpan, 0., 1.);
    Out.CoolingDragN = .5 * Map.AirDensity * FMath::Max(0., Map.CoolingDragCdA) * V * V * Out.CoolingOpen;

    // Drag: base + yaw increment, scaled by the wake, plus cooling opening.
    Out.YawDragN = Out.BaseDragN * FMath::Max(0., Map.YawDrag) * SinYaw2;
    Out.DragN = (Out.BaseDragN + Out.YawDragN) * Out.DraftDragFactor + Out.CoolingDragN;

    // Downforce: axle weights scaled by ground effect and pitch (and per-axle
    // dirty-air washout when enabled with Draft > 0), then total factors, then
    // roll transfer left/right. At Draft == 0 or on isotropic maps (both
    // per-axle loss fields <= 0), the exact scalar path executes so outputs are
    // 100% bit-identical to free air and legacy road-car maps.
    const double FrontWeight = bUseAsymmetricDraft
        ? Map.FrontBalance * Out.RideHeightFactorFront * FrontPitch * Out.DraftFrontDownforceFactor
        : Map.FrontBalance * Out.RideHeightFactorFront * FrontPitch;
    const double RearWeight = bUseAsymmetricDraft
        ? (1. - Map.FrontBalance) * Out.RideHeightFactorRear * RearPitch * Out.DraftRearDownforceFactor
        : (1. - Map.FrontBalance) * Out.RideHeightFactorRear * RearPitch;
    const double WeightSum = FrontWeight + RearWeight;
    const double TotalMult = bUseAsymmetricDraft
        ? TotalPitch * Out.YawDownforceFactor * RollLoss
        : TotalPitch * Out.YawDownforceFactor * DraftDownforce * RollLoss;
    Out.DownforceN = DownBase * WeightSum * TotalMult;
    Out.FrontBalanceEff = WeightSum > 1.e-9 ? FrontWeight / WeightSum : Map.FrontBalance;
    Out.FrontDownN = Out.DownforceN * Out.FrontBalanceEff;
    Out.RearDownN = Out.DownforceN - Out.FrontDownN;

    const double RightShare = FMath::Clamp(.5 + RollShift, .05, .95);
    const double LeftShare = 1. - RightShare;
    Out.RightDownN = Out.DownforceN * RightShare;
    Out.LeftDownN = Out.DownforceN * LeftShare;
    Out.FrontLeftDownN = Out.FrontDownN * LeftShare;
    Out.FrontRightDownN = Out.FrontDownN * RightShare;
    Out.RearLeftDownN = Out.RearDownN * LeftShare;
    Out.RearRightDownN = Out.RearDownN * RightShare;

    // Center of pressure measured behind the front axle: a 40 % front axle
    // load share corresponds to 60 % of the wheelbase behind the front axle.
    Out.CopFromFrontM = Map.WheelbaseM * (1. - Out.FrontBalanceEff);
    Out.CpBehindCgM = Out.CopFromFrontM - Map.CgFromFrontAxleM;
    // Positive = nose-up moment (downforce at CP behind CG pushes the rear down).
    Out.PitchMomentNm = Out.DownforceN * Out.CpBehindCgM;
    // Positive = right-side-down roll moment.
    Out.RollMomentNm = .5 * Map.TrackM * (Out.RightDownN - Out.LeftDownN);

    // Sideslip: side force resists lateral velocity; CP behind CG makes the
    // yaw moment restoring (weathervane stable). Aerodynamic yaw-rate damping
    // from rear wing endplates / body sides opposes rotation and vanishes at V=0.
    const double Cy = FMath::Clamp(-Map.SideForceCoeff * Yaw, -Map.SideForceMaxCoeff, Map.SideForceMaxCoeff);
    Out.SideForceN = Q * Map.SideArea * Cy;
    const double YawRate = FMath::Clamp(FMath::IsFinite(State.YawRateRadS) ? State.YawRateRadS : 0.,
        -MaxAeroYawRateRadS, MaxAeroYawRateRadS);
    const double YawDampNm = -Q * Map.SideArea * FMath::Max(0., Map.YawRateDampingCoeff)
        * Map.WheelbaseM * Map.WheelbaseM * (YawRate / FMath::Max(1., Gt3YawDampRefSpeedMps));
    Out.YawMomentNm = -Out.CpBehindCgM * Out.SideForceN + YawDampNm;

    Out.CdAEffective = Q > 1.e-9 ? Out.DragN / Q : Map.CdA;
    return Out;
}

double DragAtSpeed(double SpeedMps, const FAeroMap& Map)
{
    FAeroState S;
    S.SpeedMps = SpeedMps;
    S.RideHeightFrontM = Map.RideHeightRefFrontM;
    S.RideHeightRearM = Map.RideHeightRefRearM;
    S.CoolantTempC = FMath::Min(25., Map.CoolingOpenTempC);
    return Evaluate(S, Map).DragN;
}

double DownforceAtSpeed(double SpeedMps, const FAeroMap& Map)
{
    FAeroState S;
    S.SpeedMps = SpeedMps;
    S.RideHeightFrontM = Map.RideHeightRefFrontM;
    S.RideHeightRearM = Map.RideHeightRefRearM;
    S.CoolantTempC = FMath::Min(25., Map.CoolingOpenTempC);
    return Evaluate(S, Map).DownforceN;
}

FAeroState LevelState(double SpeedMps, const FAeroMap& Map)
{
    FAeroState S;
    S.SpeedMps = SpeedMps;
    S.RideHeightFrontM = Map.RideHeightRefFrontM;
    S.RideHeightRearM = Map.RideHeightRefRearM;
    S.CoolantTempC = FMath::Min(25., Map.CoolingOpenTempC);
    return S;
}
}
