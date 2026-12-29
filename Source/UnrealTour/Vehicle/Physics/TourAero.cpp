#include "TourAero.h"

namespace TourAero
{
namespace
{
    // Named SI clamping and map calibration constants (zero inline magic numbers).
    inline constexpr double TableFactorMin = 0.05;         // dimensionless, [Tuned] lower clamp for ride-height LUT
    inline constexpr double TableFactorMax = 5.0;          // dimensionless, [Tuned] upper clamp for ride-height LUT
    inline constexpr double MinRefHeightM = 1.e-4;         // m, [Tuned] valid positive reference ride-height floor
    inline constexpr double AttitudePitchMaxRad = 0.35;    // rad (~20 deg), [Tuned] aero pitch input clamp
    inline constexpr double AttitudeRollMaxRad = 0.35;     // rad (~20 deg), [Tuned] aero roll input clamp
    inline constexpr double AttitudeYawMaxRad = 1.20;      // rad (~69 deg), [Tuned] aero yaw input clamp
    inline constexpr double PitchFactorMin = 0.05;         // dimensionless, [Tuned] lower clamp on per-axle pitch factor
    inline constexpr double PitchFactorMax = 2.50;         // dimensionless, [Tuned] upper clamp on per-axle pitch factor
    inline constexpr double TotalPitchFactorMin = 0.20;    // dimensionless, [Tuned] lower clamp on total pitch downforce scale
    inline constexpr double TotalPitchFactorMax = 2.00;    // dimensionless, [Tuned] upper clamp on total pitch downforce scale
    inline constexpr double YawDownforceMin = 0.20;        // dimensionless, [Tuned] lower clamp on yaw downforce retention
    inline constexpr double RollShiftMax = 0.45;           // dimensionless, [Tuned] max lateral aero balance transfer fraction
    inline constexpr double RollLossMin = 0.20;            // dimensionless, [Tuned] minimum downforce retention under extreme roll
    inline constexpr double MinSideShare = 0.05;           // dimensionless, [Tuned] lower clamp on L/R downforce split
    inline constexpr double MaxSideShare = 0.95;           // dimensionless, [Tuned] upper clamp on L/R downforce split
    inline constexpr double MinValidTrackM = 0.50;         // m, [Tuned] minimum valid profile track override
    inline constexpr double MinWheelbaseM = 0.50;          // m, [Tuned] denominator safety floor for rake angle calculation
    inline constexpr double LevelCoolantTempC = 25.0;      // degC, [Real] ambient closed-duct reference coolant temperature
    inline constexpr double LegacySu7RideHeightRefM = 0.10;// m, [Real] SU7 road-car static aero reference ride height
    inline constexpr double TableSpanEpsM = 1.e-12;        // m, [Tuned] minimum ride-height LUT knot spacing
    inline constexpr double StallSpanEpsM = 1.e-9;         // m, [Tuned] denominator guard for legacy stall smoothstep
    inline constexpr double TaperSpanEpsM = 1.e-9;         // m, [Tuned] denominator guard for wake cosine taper
    inline constexpr double CoolTempSpanEpsC = 1.e-6;      // C, [Tuned] denominator guard for coolant thermostat ramp
    inline constexpr double WeightSumEps = 1.e-9;          // dimensionless, [Tuned] denominator guard for aero balance weight sum
    inline constexpr double DynamicPressureEpsPa = 1.e-9;  // Pa, [Tuned] denominator guard for effective CdA computation

    // Named SI SU7 GTRoadCar() aero parameters (100% bit-identical to pre-Physics 1.0 baseline).
    namespace Su7RoadAero
    {
        inline constexpr double RideHeightSensitivity = 0.90;  // dimensionless, [Estimated]
        inline constexpr double PitchSensitivity = 0.55;       // dimensionless, [Estimated]
        inline constexpr double PitchTotalSensitivity = -0.06; // dimensionless, [Estimated]
        inline constexpr double RollSensitivity = 0.28;        // dimensionless, [Estimated]
        inline constexpr double RollTotalLoss = 0.03;          // dimensionless, [Estimated]
        inline constexpr double YawDrag = 0.85;                // dimensionless, [Estimated]
        inline constexpr double YawDownforceLoss = 0.18;       // dimensionless, [Estimated]
        inline constexpr double SideArea = 2.15;               // m^2, [Real/Estimated]
        inline constexpr double SideForceCoeff = 1.60;         // dimensionless, [Estimated]
        inline constexpr double SideForceMaxCoeff = 1.10;      // dimensionless, [Estimated]
        inline constexpr double CoolingDragCdA = 0.045;        // m^2, [Estimated]
        inline constexpr double CoolingOpenTempC = 70.0;       // degC, [Real]
        inline constexpr double CoolingFullTempC = 120.0;      // degC, [Real]
        inline constexpr double DraftingDownforceLoss = 0.14;  // dimensionless, [Estimated]
    }

    // Named SI shared FIA GT3 race aero parameters.
    namespace Gt3CommonAero
    {
        inline constexpr double HuracanWheelbaseM = 2.65;      // m, [Real] Huracan GT3 EVO2 wheelbase
        inline constexpr double HuracanCgFromFrontM = 1.537;   // m, [Real] Huracan 42/58 CG from front axle
        inline constexpr double HuracanTrackM = 1.60;          // m, [Real] Huracan track width
        inline constexpr double PitchTotalSensitivity = -0.05; // dimensionless, [Estimated]
        inline constexpr double RollSensitivity = 0.20;        // dimensionless, [Estimated]
        inline constexpr double RollTotalLoss = 0.02;          // dimensionless, [Estimated]
        inline constexpr double SideForceMaxCoeff = 1.10;      // dimensionless, [Estimated]
        inline constexpr double DraftingDownforceLoss = 0.14;  // dimensionless, [Real/Estimated]
    }

    // Table-driven constexpr POD registry for all 5 FIA GT3 aero maps.
    struct FGt3AeroRow
    {
        double RideHeightRefFrontM;
        double RideHeightRefRearM;
        double RideHeightSensitivity;
        double PitchSensitivity;
        double StallRideHeightM;
        double SideArea;
        double YawDrag;
        double YawDownforceLoss;
        double SideForceCoeff;
        double YawFrontBalanceShiftPerRad;
    };

    inline constexpr FGt3AeroRow Gt3AeroTable[5] = {
        { // [0] ETourVehicleId::HuracanGt3
            HuracanAero::RideHeightRefFrontM, HuracanAero::RideHeightRefRearM,
            HuracanAero::RideHeightSensitivity, HuracanAero::PitchSensitivity,
            HuracanAero::StallRideHeightM, HuracanAero::SideArea,
            HuracanAero::YawDrag, HuracanAero::YawDownforceLoss,
            HuracanAero::SideForceCoeff, HuracanAero::YawFrontBalanceShiftPerRad
        },
        { // [1] ETourVehicleId::Porsche992Gt3R
            Porsche992Aero::RideHeightRefFrontM, Porsche992Aero::RideHeightRefRearM,
            Porsche992Aero::RideHeightSensitivity, Porsche992Aero::PitchSensitivity,
            Porsche992Aero::StallRideHeightM, Porsche992Aero::SideArea,
            Porsche992Aero::YawDrag, Porsche992Aero::YawDownforceLoss,
            Porsche992Aero::SideForceCoeff, Porsche992Aero::YawFrontBalanceShiftPerRad
        },
        { // [2] ETourVehicleId::MercedesAmgGt3Evo
            MercedesAmgAero::RideHeightRefFrontM, MercedesAmgAero::RideHeightRefRearM,
            MercedesAmgAero::RideHeightSensitivity, MercedesAmgAero::PitchSensitivity,
            MercedesAmgAero::StallRideHeightM, MercedesAmgAero::SideArea,
            MercedesAmgAero::YawDrag, MercedesAmgAero::YawDownforceLoss,
            MercedesAmgAero::SideForceCoeff, MercedesAmgAero::YawFrontBalanceShiftPerRad
        },
        { // [3] ETourVehicleId::BmwM4Gt3
            BmwM4Aero::RideHeightRefFrontM, BmwM4Aero::RideHeightRefRearM,
            BmwM4Aero::RideHeightSensitivity, BmwM4Aero::PitchSensitivity,
            BmwM4Aero::StallRideHeightM, BmwM4Aero::SideArea,
            BmwM4Aero::YawDrag, BmwM4Aero::YawDownforceLoss,
            BmwM4Aero::SideForceCoeff, BmwM4Aero::YawFrontBalanceShiftPerRad
        },
        { // [4] ETourVehicleId::McLaren720SGt3
            McLaren720SAero::RideHeightRefFrontM, McLaren720SAero::RideHeightRefRearM,
            McLaren720SAero::RideHeightSensitivity, McLaren720SAero::PitchSensitivity,
            McLaren720SAero::StallRideHeightM, McLaren720SAero::SideArea,
            McLaren720SAero::YawDrag, McLaren720SAero::YawDownforceLoss,
            McLaren720SAero::SideForceCoeff, McLaren720SAero::YawFrontBalanceShiftPerRad
        },
    };

    double TableFactor(const TArray<FAeroMapPoint>& Curve, double HeightM)
    {
        if (Curve.Num() == 0) return 1.;
        if (Curve.Num() == 1) return FMath::Max(TableFactorMin, Curve[0].Factor);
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
        if (HeightM <= P[0].HeightM) return FMath::Clamp(P[0].Factor, TableFactorMin, TableFactorMax);
        if (HeightM >= P.Last().HeightM) return FMath::Clamp(P.Last().Factor, TableFactorMin, TableFactorMax);
        for (int32 I = 1; I < P.Num(); ++I)
        {
            if (HeightM <= P[I].HeightM)
            {
                const double Span = P[I].HeightM - P[I - 1].HeightM;
                const double T = Span > TableSpanEpsM ? (HeightM - P[I - 1].HeightM) / Span : 0.;
                return FMath::Clamp(FMath::Lerp(P[I - 1].Factor, P[I].Factor, T), TableFactorMin, TableFactorMax);
            }
        }
        return 1.;
    }
}

void GetStaticRideHeightsM(ETourVehicleId Id, double& OutFrontM, double& OutRearM)
{
    if (Id == ETourVehicleId::Su7Ultra)
    {
        OutFrontM = LegacySu7RideHeightRefM;
        OutRearM = LegacySu7RideHeightRefM;
        return;
    }
    const int32 RawIdx = static_cast<int32>(Id) - 1;
    const int32 RowIdx = (RawIdx >= 0 && RawIdx < UE_ARRAY_COUNT(Gt3AeroTable)) ? RawIdx : 0;
    OutFrontM = Gt3AeroTable[RowIdx].RideHeightRefFrontM;
    OutRearM = Gt3AeroTable[RowIdx].RideHeightRefRearM;
}

FAeroMap FAeroMap::Production()
{
    // Defaults already equal the calibrated scalar model. Sensitivities stay 0.
    return FAeroMap();
}

FAeroMap FAeroMap::GTRoadCar()
{
    FAeroMap Map;
    Map.RideHeightSensitivity = Su7RoadAero::RideHeightSensitivity;
    Map.PitchSensitivity = Su7RoadAero::PitchSensitivity;
    Map.PitchTotalSensitivity = Su7RoadAero::PitchTotalSensitivity;
    Map.RollSensitivity = Su7RoadAero::RollSensitivity;
    Map.RollTotalLoss = Su7RoadAero::RollTotalLoss;
    Map.YawDrag = Su7RoadAero::YawDrag;
    Map.YawDownforceLoss = Su7RoadAero::YawDownforceLoss;
    Map.SideArea = Su7RoadAero::SideArea;
    Map.SideForceCoeff = Su7RoadAero::SideForceCoeff;
    Map.SideForceMaxCoeff = Su7RoadAero::SideForceMaxCoeff;
    Map.CoolingDragCdA = Su7RoadAero::CoolingDragCdA;
    Map.CoolingOpenTempC = Su7RoadAero::CoolingOpenTempC;
    Map.CoolingFullTempC = Su7RoadAero::CoolingFullTempC;
    Map.DraftingStrength = Su7DraftingStrength;
    Map.DraftingDownforceLoss = Su7RoadAero::DraftingDownforceLoss;
    Map.DraftingDecayM = Su7DraftingDecayM;
    Map.DraftingTaperStartM = Su7DraftingTaperStartM;
    Map.DraftingMaxRangeM = Su7DraftingMaxRangeM;
    return Map;
}

FAeroMap FAeroMap::GT3Race()
{
    FAeroMap Map;
    Map.CdA = HuracanAero::CdA;
    Map.DownArea = HuracanAero::DownArea;
    Map.FrontBalance = HuracanAero::FrontBalance;
    Map.WheelbaseM = Gt3CommonAero::HuracanWheelbaseM;
    Map.CgFromFrontAxleM = Gt3CommonAero::HuracanCgFromFrontM;
    Map.TrackM = Gt3CommonAero::HuracanTrackM;
    Map.RideHeightRefFrontM = HuracanAero::RideHeightRefFrontM;
    Map.RideHeightRefRearM = HuracanAero::RideHeightRefRearM;
    Map.RideHeightSensitivity = HuracanAero::RideHeightSensitivity;
    Map.GroundEffectRefSpanM = FiaGroundEffectRefSpanM;
    Map.StallRideHeightM = HuracanAero::StallRideHeightM;
    Map.StallTransitionLowM = FiaStallTransitionLowM;
    Map.StallTransitionHighM = FiaStallTransitionHighM;
    Map.MinRideHeightM = FiaMinAeroRideHeightM;
    Map.MaxRideHeightM = FiaMaxAeroRideHeightM;
    Map.StallDownforceFactor = FiaStallDownforceFactor;
    Map.RakeDragCoeffPerRad = FiaRakeDragCoeffPerRad;
    Map.HeaveDragCoeffPerM = FiaHeaveDragCoeffPerM;
    Map.PitchSensitivity = HuracanAero::PitchSensitivity;
    Map.PitchTotalSensitivity = Gt3CommonAero::PitchTotalSensitivity;
    Map.RollSensitivity = Gt3CommonAero::RollSensitivity;
    Map.RollTotalLoss = Gt3CommonAero::RollTotalLoss;
    Map.YawDrag = HuracanAero::YawDrag;
    Map.YawDownforceLoss = HuracanAero::YawDownforceLoss;
    Map.YawFrontBalanceShiftPerRad = HuracanAero::YawFrontBalanceShiftPerRad;
    Map.SideArea = HuracanAero::SideArea;
    Map.SideForceCoeff = HuracanAero::SideForceCoeff;
    Map.SideForceMaxCoeff = Gt3CommonAero::SideForceMaxCoeff;
    Map.YawRateDampingCoeff = Gt3YawRateDampingCoeff;
    Map.CoolingDragCdA = 0.;
    Map.DraftingStrength = Gt3DraftingStrength;
    Map.DraftingDownforceLoss = Gt3CommonAero::DraftingDownforceLoss;
    Map.DraftingFrontDownforceLoss = Gt3DraftingFrontDownforceLoss;
    Map.DraftingRearDownforceLoss = Gt3DraftingRearDownforceLoss;
    Map.DraftingDecayM = Gt3DraftingDecayM;
    Map.DraftingTaperStartM = Gt3DraftingTaperStartM;
    Map.DraftingMaxRangeM = Gt3DraftingMaxRangeM;
    return Map;
}

FAeroMap FAeroMap::ForVehicle(const TourUltra::FVehicleProfile& Profile,
                              ETourAeroTrimPackage Trim,
                              double BrakeDuctOpening)
{
    if (!Profile.IsGt3Class())
    {
        return GTRoadCar();
    }
    FAeroMap Map = GT3Race();
    const int32 RawIdx = static_cast<int32>(Profile.VehicleId) - 1;
    const int32 RowIdx = (RawIdx >= 0 && RawIdx < UE_ARRAY_COUNT(Gt3AeroTable)) ? RawIdx : 0;
    const FGt3AeroRow& Row = Gt3AeroTable[RowIdx];
    Map.RideHeightRefFrontM = Row.RideHeightRefFrontM;
    Map.RideHeightRefRearM = Row.RideHeightRefRearM;
    Map.RideHeightSensitivity = Row.RideHeightSensitivity;
    Map.PitchSensitivity = Row.PitchSensitivity;
    Map.StallRideHeightM = Row.StallRideHeightM;
    Map.SideArea = Row.SideArea;
    Map.YawDrag = Row.YawDrag;
    Map.YawDownforceLoss = Row.YawDownforceLoss;
    Map.SideForceCoeff = Row.SideForceCoeff;
    Map.YawFrontBalanceShiftPerRad = Row.YawFrontBalanceShiftPerRad;
    if (RowIdx != 0 && Profile.TrackM > MinValidTrackM)
    {
        Map.TrackM = Profile.TrackM;
    }

    // Physics 1.3 Pillar 1: Apply circuit-specific FIA GT3 aero trim & coupled brake cooling duct drag.
    // SilverstoneBaseline with default/reference duct (0.70) preserves exact 0-ULP pre-upgrade parity.
    const FGt3AeroTrimRow& TrimRow = GetGt3AeroTrim(Trim);
    const double ResolvedDuct = (FMath::IsFinite(BrakeDuctOpening) && BrakeDuctOpening >= 0.0)
        ? FMath::Clamp(BrakeDuctOpening, 0.0, 1.0)
        : TrimRow.DefaultBrakeDuctOpening;
    Map.AeroTrimPackage = TrimRow.Package;
    Map.BrakeDuctOpening = ResolvedDuct;

    const bool bIdentityTrim = (TrimRow.Package == ETourAeroTrimPackage::SilverstoneBaseline);
    const double BaseTrimCdA = bIdentityTrim
        ? Profile.BaseCdA
        : FMath::Max(MinTrimmedCdA, Profile.BaseCdA * TrimRow.CdAScale);
    Map.DownArea = bIdentityTrim
        ? Profile.BaseClA
        : FMath::Max(0.0, Profile.BaseClA * TrimRow.ClAScale);
    Map.FrontBalance = bIdentityTrim
        ? Profile.FrontAeroBalance
        : FMath::Clamp(Profile.FrontAeroBalance + TrimRow.DeltaFrontBalance,
                       MinGt3FrontAeroBalance, MaxGt3FrontAeroBalance);

    const double DeltaDuctCdA = BrakeDuctCoolingDragSlopeCdA * (ResolvedDuct - BrakeDuctReferenceOpening);
    if (DeltaDuctCdA > 0.0)
    {
        Map.CdA = BaseTrimCdA;
        Map.CoolingDragCdA = DeltaDuctCdA;
        Map.bFixedCoolingDuct = true;
    }
    else if (DeltaDuctCdA < 0.0)
    {
        Map.CdA = FMath::Max(MinTrimmedCdA, BaseTrimCdA + DeltaDuctCdA);
        Map.CoolingDragCdA = 0.0;
        Map.bFixedCoolingDuct = false;
    }
    else
    {
        Map.CdA = BaseTrimCdA;
        Map.CoolingDragCdA = 0.0;
        Map.bFixedCoolingDuct = false;
    }

    Map.WheelbaseM = Profile.WheelbaseM;
    Map.CgFromFrontAxleM = Profile.CgFromFrontAxleM;
    return Map;
}

double RideHeightFactor(double HeightM, double RefM, const FAeroMap& Map, bool bFront, bool* bStalled)
{
    if (bStalled) *bStalled = false;
    if (!FMath::IsFinite(HeightM) || !FMath::IsFinite(RefM) || !(RefM > MinRefHeightM)) return 1.;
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
    const double NormSpanM = (Map.GroundEffectRefSpanM > MinRefHeightM) ? Map.GroundEffectRefSpanM : RefM;
    double Factor;
    if (Map.StallTransitionHighM > Map.StallTransitionLowM)
    {
        // Physics 1.0 Pillar B: FIA GT3 gentle C^1 stall transition (14-22 mm)
        // preventing Eau Rouge 3.1 G compression cliff stalls.
        if (HeightM < Map.StallTransitionHighM)
        {
            if (bStalled) *bStalled = true;
            const double T = FMath::SmoothStep(Map.StallTransitionLowM, Map.StallTransitionHighM, HeightM);
            const double AtHigh = 1. + Map.RideHeightSensitivity * (RefM - Map.StallTransitionHighM) / NormSpanM;
            Factor = FMath::Lerp(Map.StallDownforceFactor, AtHigh, T);
        }
        else
        {
            Factor = 1. + Map.RideHeightSensitivity * (RefM - HeightM) / NormSpanM;
        }
    }
    else
    {
        // Legacy SU7 / road-car stall transition (100% bit-identical).
        const double MinH = FMath::Min(Map.MinRideHeightM, Map.StallRideHeightM);
        const double StallH = Map.StallRideHeightM;
        if (HeightM < StallH)
        {
            if (bStalled) *bStalled = true;
            const double Span = FMath::Max(StallSpanEpsM, StallH - MinH);
            const double T = FMath::SmoothStep(0., 1., (HeightM - MinH) / Span);
            const double AtStall = 1. + Map.RideHeightSensitivity * (RefM - StallH) / RefM;
            Factor = FMath::Lerp(Map.StallDownforceFactor, AtStall, T);
        }
        else
        {
            Factor = 1. + Map.RideHeightSensitivity * (RefM - HeightM) / RefM;
        }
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
            if (TaperSpan > TaperSpanEpsM)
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

double ComputeIsaAirDensityKgM3(double AltitudeM, double AmbientTempC)
{
    using namespace AtmosphereConstants;
    const double H = FMath::IsFinite(AltitudeM) ? FMath::Clamp(AltitudeM, MinAltitudeM, MaxAltitudeM) : 0.;
    const double TC = FMath::IsFinite(AmbientTempC) ? FMath::Clamp(AmbientTempC, MinAmbientTempC, MaxAmbientTempC) : SeaLevelTempC;
    if (H == 0. && TC == SeaLevelTempC)
    {
        return FSpec::AirDensity;
    }
    const double TempRatio = 1. - (TroposphereLapseKPerM * H) / SeaLevelTempK;
    const double PressurePa = SeaLevelPressurePa * FMath::Pow(FMath::Max(MinRefHeightM, TempRatio), BarometricExponent);
    const double TempK = TC + KelvinOffsetC;
    const double Rho = PressurePa / (DryAirGasConstantJPerKgK * TempK);
    return FMath::Clamp(Rho, MinAirDensityKgM3, MaxAirDensityKgM3);
}

FAeroEnvironment FAeroEnvironment::FromAltitudeAndTemp(double InAltitudeM, double InAmbientTempC,
    const FVector& InWindWorldMps)
{
    using namespace AtmosphereConstants;
    FAeroEnvironment Env;
    Env.AltitudeM = FMath::IsFinite(InAltitudeM) ? FMath::Clamp(InAltitudeM, MinAltitudeM, MaxAltitudeM) : 0.;
    Env.AmbientTempC = FMath::IsFinite(InAmbientTempC) ? FMath::Clamp(InAmbientTempC, MinAmbientTempC, MaxAmbientTempC) : SeaLevelTempC;
    Env.AirDensityKgM3 = ComputeIsaAirDensityKgM3(Env.AltitudeM, Env.AmbientTempC);
    if (FMath::IsFinite(InWindWorldMps.X) && FMath::IsFinite(InWindWorldMps.Y) && FMath::IsFinite(InWindWorldMps.Z))
    {
        const double WindMag = InWindWorldMps.Size();
        Env.WindWorldMps = (WindMag > MaxWindSpeedMps && WindMag > TableSpanEpsM)
            ? (InWindWorldMps * (MaxWindSpeedMps / WindMag))
            : InWindWorldMps;
    }
    else
    {
        Env.WindWorldMps = FVector::ZeroVector;
    }
    return Env;
}

FRelativeAirflow ComputeRelativeAirflow(const FVector& BodyVelWorldMps,
    const FVector& ForwardAxis, const FVector& RightAxis,
    const FVector& WindWorldMps)
{
    FRelativeAirflow Out;
    const FVector SafeBodyVel = (FMath::IsFinite(BodyVelWorldMps.X) && FMath::IsFinite(BodyVelWorldMps.Y) && FMath::IsFinite(BodyVelWorldMps.Z))
        ? BodyVelWorldMps : FVector::ZeroVector;
    const FVector SafeWind = (FMath::IsFinite(WindWorldMps.X) && FMath::IsFinite(WindWorldMps.Y) && FMath::IsFinite(WindWorldMps.Z))
        ? WindWorldMps : FVector::ZeroVector;
    const FVector SafeFwd = ForwardAxis.GetSafeNormal();
    const FVector SafeRight = RightAxis.GetSafeNormal();
    const FVector RelVel = SafeBodyVel - SafeWind;
    Out.AirSpeedMps = RelVel.Size();
    Out.LongitudinalAirSpeedMps = RelVel | SafeFwd;
    Out.LateralAirSpeedMps = RelVel | SafeRight;
    Out.YawRad = FMath::Atan2(Out.LateralAirSpeedMps,
        FMath::Max(AtmosphereConstants::RelativeAirflowMinLongMps, FMath::Abs(Out.LongitudinalAirSpeedMps)));
    return Out;
}

FAeroOutput Evaluate(const FAeroState& State, const FAeroMap& Map)
{
    FAeroOutput Out;
    const bool bFinite = FMath::IsFinite(State.SpeedMps) && FMath::IsFinite(State.RideHeightFrontM)
        && FMath::IsFinite(State.RideHeightRearM) && FMath::IsFinite(State.PitchRad)
        && FMath::IsFinite(State.RollRad) && FMath::IsFinite(State.YawRad)
        && FMath::IsFinite(State.DraftFactor) && FMath::IsFinite(State.CoolantTempC)
        && FMath::IsFinite(State.AirDensityOverrideKgM3)
        && FMath::IsFinite(Map.AirDensity) && FMath::IsFinite(Map.CdA) && FMath::IsFinite(Map.DownArea);
    if (!bFinite) return Out;

    const double Rho = (State.AirDensityOverrideKgM3 > 0.)
        ? FMath::Clamp(State.AirDensityOverrideKgM3, AtmosphereConstants::MinAirDensityKgM3, AtmosphereConstants::MaxAirDensityKgM3)
        : Map.AirDensity;
    const double V = FMath::Abs(State.SpeedMps);
    const double Q = .5 * Rho * V * V;
    const double DmgDragScale = (FMath::IsFinite(State.DamageDragScale) && State.DamageDragScale != 1.)
        ? FMath::Clamp(State.DamageDragScale, 1.0, 2.0) : 1.;
    Out.BaseDragN = (DmgDragScale != 1.) ? (.5 * Rho * Map.CdA * V * V * DmgDragScale) : (.5 * Rho * Map.CdA * V * V);
    const double DownBase = .5 * Rho * Map.DownArea * V * V;

    // Ground effect per axle.
    bool bStallFront = false, bStallRear = false;
    Out.RideHeightFactorFront = RideHeightFactor(State.RideHeightFrontM, Map.RideHeightRefFrontM, Map, true, &bStallFront);
    Out.RideHeightFactorRear = RideHeightFactor(State.RideHeightRearM, Map.RideHeightRefRearM, Map, false, &bStallRear);
    Out.bStalledFront = bStallFront;
    Out.bStalledRear = bStallRear;

    // Attitude clamped to a physical range so blow-ups cannot produce forces.
    const double Pitch = FMath::Clamp(State.PitchRad, -AttitudePitchMaxRad, AttitudePitchMaxRad);
    const double Roll = FMath::Clamp(State.RollRad, -AttitudeRollMaxRad, AttitudeRollMaxRad);
    const double Yaw = FMath::Clamp(State.YawRad, -AttitudeYawMaxRad, AttitudeYawMaxRad);

    const double FrontPitch = FMath::Clamp(1. - Map.PitchSensitivity * Pitch, PitchFactorMin, PitchFactorMax);
    const double RearPitch = FMath::Clamp(1. + Map.PitchSensitivity * Pitch, PitchFactorMin, PitchFactorMax);
    Out.PitchFactorFront = FrontPitch;
    Out.PitchFactorRear = RearPitch;
    const double TotalPitch = FMath::Clamp(1. + Map.PitchTotalSensitivity * Pitch, TotalPitchFactorMin, TotalPitchFactorMax);

    const double SinYaw = FMath::Sin(Yaw);
    const double SinYaw2 = SinYaw * SinYaw;
    Out.YawDownforceFactor = FMath::Clamp(1. - Map.YawDownforceLoss * SinYaw2, YawDownforceMin, 1.);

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

    const double RollShift = FMath::Clamp(Map.RollSensitivity * Roll, -RollShiftMax, RollShiftMax);
    const double RollLoss = FMath::Clamp(1. - FMath::Max(0., Map.RollTotalLoss) * FMath::Abs(Roll), RollLossMin, 1.);

    // Cooling drag: fixed mechanical brake cooling duct aperture (FIA GT3 when bFixedCoolingDuct)
    // vs thermostatic coolant duct (SU7 road car, 0-ULP legacy parity).
    // Physics 1.4 Pillar 1B: in dirty-air wake (Draft > 0), fixed FIA GT3 brake cooling ducts
    // experience reduced dynamic pressure, scaling CoolingDragN by Out.DraftDragFactor.
    if (Map.bFixedCoolingDuct)
    {
        Out.CoolingOpen = FMath::Clamp(Map.BrakeDuctOpening, 0., 1.);
        const double RawCoolingDragN = .5 * Rho * FMath::Max(0., Map.CoolingDragCdA) * V * V;
        Out.CoolingDragN = (Draft > 0.) ? (RawCoolingDragN * Out.DraftDragFactor) : RawCoolingDragN;
    }
    else
    {
        const double CoolSpan = FMath::Max(CoolTempSpanEpsC, Map.CoolingFullTempC - Map.CoolingOpenTempC);
        Out.CoolingOpen = FMath::Clamp((State.CoolantTempC - Map.CoolingOpenTempC) / CoolSpan, 0., 1.);
        Out.CoolingDragN = .5 * Rho * FMath::Max(0., Map.CoolingDragCdA) * V * V * Out.CoolingOpen;
    }

    // Rake & heave induced drag Cd(hF, hR) for FIA GT3 maps (strictly 0 on legacy SU7/Production).
    if (Map.RakeDragCoeffPerRad > 0. || Map.HeaveDragCoeffPerM > 0.)
    {
        const double StaticRakeM = Map.RideHeightRefRearM - Map.RideHeightRefFrontM;
        const double LiveRakeM = State.RideHeightRearM - State.RideHeightFrontM;
        const double DeltaRakeRad = FMath::Clamp(
            (LiveRakeM - StaticRakeM) / FMath::Max(MinWheelbaseM, Map.WheelbaseM),
            -MaxRakeDragAngleRad, MaxRakeDragAngleRad);
        const double StaticMeanH = 0.5 * (Map.RideHeightRefFrontM + Map.RideHeightRefRearM);
        const double LiveMeanH = 0.5 * (State.RideHeightFrontM + State.RideHeightRearM);
        // Only compression below static FIA reference adds underbody ground-effect induced drag
        // (lifting above static reference never subtracts drag below base FIA BoP CdA).
        const double MeanHeaveM = FMath::Clamp(StaticMeanH - LiveMeanH, 0.0, MaxHeaveDragM);
        const double RakeDragFrac = FMath::Clamp(
            Map.RakeDragCoeffPerRad * DeltaRakeRad + Map.HeaveDragCoeffPerM * MeanHeaveM,
            MinRakeDragFrac, MaxRakeDragFrac);
        Out.RakeDragN = Out.BaseDragN * RakeDragFrac;
    }

    // Drag: base + rake + yaw increment, scaled by the wake, plus cooling opening.
    Out.YawDragN = Out.BaseDragN * FMath::Max(0., Map.YawDrag) * SinYaw2;
    Out.DragN = (Out.RakeDragN != 0.)
        ? ((Out.BaseDragN + Out.RakeDragN + Out.YawDragN) * Out.DraftDragFactor + Out.CoolingDragN)
        : ((Out.BaseDragN + Out.YawDragN) * Out.DraftDragFactor + Out.CoolingDragN);

    // Downforce: axle weights scaled by ground effect and pitch (and per-axle
    // dirty-air washout when enabled with Draft > 0), then total factors, then
    // roll transfer left/right.
    // Physics 1.4 Pillar 1B: Per-car yaw-induced CoP migration (strictly bypassed when
    // Yaw == 0 or YawFrontBalanceShiftPerRad == 0 for 0-ULP straight/SU7 parity).
    const double YawBalShift = (Map.YawFrontBalanceShiftPerRad != 0. && Yaw != 0.)
        ? FMath::Clamp(Map.YawFrontBalanceShiftPerRad * FMath::Abs(Yaw),
            -AtmosphereConstants::YawBalanceShiftMax, AtmosphereConstants::YawBalanceShiftMax)
        : 0.;
    const double BaseFrontBalance = (YawBalShift != 0.)
        ? FMath::Clamp(Map.FrontBalance + YawBalShift, MinGt3FrontAeroBalance, MaxGt3FrontAeroBalance)
        : Map.FrontBalance;
    const double DmgFrontDfScale = (FMath::IsFinite(State.DamageFrontDownforceScale) && State.DamageFrontDownforceScale != 1.)
        ? FMath::Clamp(State.DamageFrontDownforceScale, 0.2, 1.0) : 1.;
    const double DmgRearDfScale = (FMath::IsFinite(State.DamageRearDownforceScale) && State.DamageRearDownforceScale != 1.)
        ? FMath::Clamp(State.DamageRearDownforceScale, 0.2, 1.0) : 1.;
    double FrontWeight = bUseAsymmetricDraft
        ? BaseFrontBalance * Out.RideHeightFactorFront * FrontPitch * Out.DraftFrontDownforceFactor
        : BaseFrontBalance * Out.RideHeightFactorFront * FrontPitch;
    double RearWeight = bUseAsymmetricDraft
        ? (1. - BaseFrontBalance) * Out.RideHeightFactorRear * RearPitch * Out.DraftRearDownforceFactor
        : (1. - BaseFrontBalance) * Out.RideHeightFactorRear * RearPitch;
    if (DmgFrontDfScale != 1.) FrontWeight *= DmgFrontDfScale;
    if (DmgRearDfScale != 1.) RearWeight *= DmgRearDfScale;
    const double WeightSum = FrontWeight + RearWeight;
    const double TotalMult = bUseAsymmetricDraft
        ? TotalPitch * Out.YawDownforceFactor * RollLoss
        : TotalPitch * Out.YawDownforceFactor * DraftDownforce * RollLoss;
    Out.DownforceN = DownBase * WeightSum * TotalMult;
    Out.FrontBalanceEff = WeightSum > WeightSumEps ? FrontWeight / WeightSum : BaseFrontBalance;
    Out.FrontDownN = Out.DownforceN * Out.FrontBalanceEff;
    Out.RearDownN = Out.DownforceN - Out.FrontDownN;

    const double RightShare = FMath::Clamp(.5 + RollShift, MinSideShare, MaxSideShare);
    const double LeftShare = 1. - RightShare;
    Out.RightDownN = Out.DownforceN * RightShare;
    Out.LeftDownN = Out.DownforceN * LeftShare;
    Out.FrontLeftDownN = Out.FrontDownN * LeftShare;
    Out.FrontRightDownN = Out.FrontDownN * RightShare;
    Out.RearLeftDownN = Out.RearDownN * LeftShare;
    Out.RearRightDownN = Out.RearDownN * RightShare;

    // Center of pressure measured behind the front axle.
    Out.CopFromFrontM = Map.WheelbaseM * (1. - Out.FrontBalanceEff);
    Out.CpBehindCgM = Out.CopFromFrontM - Map.CgFromFrontAxleM;
    Out.PitchMomentNm = Out.DownforceN * Out.CpBehindCgM;
    Out.RollMomentNm = .5 * Map.TrackM * (Out.RightDownN - Out.LeftDownN);

    // Sideslip restoring yaw moment + aerodynamic yaw-rate damping.
    const double Cy = FMath::Clamp(-Map.SideForceCoeff * Yaw, -Map.SideForceMaxCoeff, Map.SideForceMaxCoeff);
    Out.SideForceN = Q * Map.SideArea * Cy;
    const double YawRate = FMath::Clamp(FMath::IsFinite(State.YawRateRadS) ? State.YawRateRadS : 0.,
        -MaxAeroYawRateRadS, MaxAeroYawRateRadS);
    const double YawDampNm = -Q * Map.SideArea * FMath::Max(0., Map.YawRateDampingCoeff)
        * Map.WheelbaseM * Map.WheelbaseM * (YawRate / FMath::Max(Gt3YawDampMinSpeedMps, V));
    Out.YawMomentNm = -Out.CpBehindCgM * Out.SideForceN + YawDampNm;

    Out.CdAEffective = Q > DynamicPressureEpsPa ? Out.DragN / Q : Map.CdA;
    return Out;
}

FAeroOutput EvaluateWithEnvironment(const FAeroState& State, const FAeroMap& Map,
    const FAeroEnvironment& Env,
    const FVector& BodyVelWorldMps,
    const FVector& ForwardAxis,
    const FVector& RightAxis,
    bool bApplyWindFromBodyVel)
{
    if (Env.IsStandardStillAir() && !bApplyWindFromBodyVel)
    {
        return Evaluate(State, Map);
    }
    FAeroState Adjusted = State;
    if (FMath::IsFinite(Env.AirDensityKgM3) && Env.AirDensityKgM3 > 0. && Env.AirDensityKgM3 != Map.AirDensity)
    {
        Adjusted.AirDensityOverrideKgM3 = Env.AirDensityKgM3;
    }
    if (bApplyWindFromBodyVel)
    {
        const FRelativeAirflow Flow = ComputeRelativeAirflow(BodyVelWorldMps, ForwardAxis, RightAxis, Env.WindWorldMps);
        Adjusted.SpeedMps = Flow.AirSpeedMps;
        Adjusted.YawRad = Flow.YawRad;
    }
    return Evaluate(Adjusted, Map);
}

double DragAtSpeed(double SpeedMps, const FAeroMap& Map)
{
    FAeroState S;
    S.SpeedMps = SpeedMps;
    S.RideHeightFrontM = Map.RideHeightRefFrontM;
    S.RideHeightRearM = Map.RideHeightRefRearM;
    S.CoolantTempC = FMath::Min(LevelCoolantTempC, Map.CoolingOpenTempC);
    return Evaluate(S, Map).DragN;
}

double DownforceAtSpeed(double SpeedMps, const FAeroMap& Map)
{
    FAeroState S;
    S.SpeedMps = SpeedMps;
    S.RideHeightFrontM = Map.RideHeightRefFrontM;
    S.RideHeightRearM = Map.RideHeightRefRearM;
    S.CoolantTempC = FMath::Min(LevelCoolantTempC, Map.CoolingOpenTempC);
    return Evaluate(S, Map).DownforceN;
}

FAeroState LevelState(double SpeedMps, const FAeroMap& Map)
{
    FAeroState S;
    S.SpeedMps = SpeedMps;
    S.RideHeightFrontM = Map.RideHeightRefFrontM;
    S.RideHeightRearM = Map.RideHeightRefRearM;
    S.CoolantTempC = FMath::Min(LevelCoolantTempC, Map.CoolingOpenTempC);
    return S;
}
}
