#include "TourTrackWetness.h"
#include "TourTrackCache.h"
#include "Algo/Sort.h"
#include "Async/Async.h"
#include "Async/ParallelFor.h"
#include "Engine/Texture2D.h"
#include "Misc/App.h"
#include "RenderingThread.h"
#include "RHI.h"
#include "TextureResource.h"
#include <cmath>

namespace TourWetness
{
namespace
{
    namespace WetnessSimConstants
    {
        // Unit conversion & structural geometry guards:
        inline constexpr double CmToMeters = 0.01;                      // m/cm
        inline constexpr double MetersToCm = 100.0;                     // cm/m
        inline constexpr double MinTrackLengthM = 1.0;                  // m, guard against degenerate zero-length survey
        inline constexpr double MinHalfWidthM = 1.0;                    // m, minimum carriageway half-width denominator
        inline constexpr float SecondsPerHour = 3600.0f;                // s/h, converts WMO mm/h rainfall to mm/s
        inline constexpr float InvUint8Max = 1.0f / 255.0f;             // 1/LSB, unpacks 8-bit normalized channel
        inline constexpr float InvMaxDepthMm = 1.0f / MaxWaterDepthMm;  // 1/mm, normalizes depth [0..12] to [0..1]
        inline constexpr int64 GridByteCount = int64(GridTexelCount) * int64(sizeof(FColor)); // bytes, 524,288 B (512 KB)
        inline constexpr size_t UploadCacheLineAlignBytes = 64;         // bytes, x86-64 L1d cache line alignment for 16x16 tile

        // Zero-cost dry fast-path & fixed-timestep accumulator bounds:
        inline constexpr float MoistureActiveThreshold = 1.e-4f;        // mm or [0..1], below which surface is bone-dry
        inline constexpr float DryFastPathRainThresholdMmPerHr = 1.e-4f;// mm/h, rainfall floor triggering PDE execution
        inline constexpr float MaxTickDeltaSeconds = 0.5f;              // s, clamps long hitch frames
        inline constexpr float FixedStepEpsilonS = 1.e-5f;              // s, floating-point accumulator epsilon at 20 Hz
        inline constexpr int32 MaxSubStepsPerTick = 10;                 // steps, cap per Tick (0.5 s / 0.05 s)
        inline constexpr int32 InitialPassesReserveCount = 64;          // passes, preallocated capacity (16 cars x 4 wheels)

        // Pre-unpacked static terrain table fallbacks & flow visualization gain:
        inline constexpr float MinCanopyEvapScale = 0.15f;              // dimensionless, dense tree canopy shade floor
        inline constexpr float FallbackStaticDrainRate = 0.5f;          // dimensionless, fallback drainage rate
        inline constexpr float FallbackStaticBasinMm = 0.5f;            // mm, fallback basin retention depth
        inline constexpr float FallbackStaticRainExp = 1.0f;            // dimensionless, open-sky exposure fallback
        inline constexpr float FallbackStaticCanopyEvap = 1.0f;         // dimensionless, unshaded evaporation fallback
        inline constexpr double FlowBiasSlopeGain = 12.0;               // dimensionless, scales 3D slope magnitude into [0..1]

        // Swept-segment tire water evacuation & dynamic dry-line carving:
        inline constexpr double MinActiveWheelSpeedMps = 0.5;           // m/s, ignore stationary wheels
        inline constexpr double MinActiveWheelLoadN = 100.0;            // N, ignore airborne/unloaded wheels
        inline constexpr float TireTotalEvacFraction = 0.44f;           // dimensionless, Item 446 enhanced contact-patch water evacuation
        inline constexpr float TireSprayLossFraction = 0.16f;           // dimensionless, permanent airborne spray loss
        inline constexpr float TireLateralPushFraction = 0.28f;         // dimensionless, lateral splash push to flanking bins
        inline constexpr float SprayLossRatio = TireSprayLossFraction / TireTotalEvacFraction;
        inline constexpr float LateralPushRatio = TireLateralPushFraction / TireTotalEvacFraction;
        inline constexpr double TeleportStationJumpM = 45.0;            // m, jump threshold disabling swept interpolation
        inline constexpr double TeleportFallbackSegLenM = 1.0;          // m, representative footprint length on teleport
        inline constexpr double MinSweptSegLenM = 0.25;                 // m, minimum longitudinal swept segment length
        inline constexpr double SweptSubstepBinFraction = 0.5;          // bins, Nyquist half-bin substep target spacing
        inline constexpr int32 MaxSweptSubsteps = 24;                   // substeps, upper cap per wheel pass
        inline constexpr float MinLonWeight = 0.05f;                    // dimensionless, lower longitudinal coverage weight
        inline constexpr float MaxLonWeight = 1.0f;                     // dimensionless, upper longitudinal coverage weight
        inline constexpr double MinFootprintHalfWidthM = 0.28;          // m, minimum evacuation half-width
        inline constexpr double FootprintSprayMarginM = 0.16;           // m, turbulent tire-shoulder spray margin
        inline constexpr double MinLatBinWidthM = 0.1;                  // m, lateral bin width denominator guard
        inline constexpr int32 MinLatRadiusBins = 1;                    // bins, minimum lateral kernel radius
        inline constexpr int32 MaxLatRadiusBins = 3;                    // bins, maximum lateral kernel radius
        inline constexpr double RefTireSpeedMps = 50.0;                 // m/s (180 km/h), reference evacuation speed
        inline constexpr float MinSpeedFactor = 0.05f;                  // dimensionless
        inline constexpr float MaxSpeedFactor = 1.50f;                  // dimensionless
        inline constexpr double RefTireLoadN = 3500.0;                  // N, nominal GT3 corner vertical load
        inline constexpr float MinLoadFactor = 0.40f;                   // dimensionless
        inline constexpr float MaxLoadFactor = 1.40f;                   // dimensionless
        inline constexpr float TreadVoidBoostGain = 0.45f;              // dimensionless, wet-tire pumping bonus gain
        inline constexpr float MaxTreadVoidFraction = 0.6f;             // dimensionless
        inline constexpr float RefWetTreadDepthMm = 6.5f;               // mm, new FIA wet tire tread depth
        inline constexpr float MaxTreadDepthFactor = 1.25f;             // dimensionless
        inline constexpr double RefThermalDeltaC = 55.0;                // degC, reference tread-to-water temperature delta
        inline constexpr float MinThermalFactor = 0.25f;                // dimensionless
        inline constexpr float MaxThermalFactor = 1.85f;                // dimensionless
        inline constexpr double MinKernelSigmaM = 0.18;                 // m, Gaussian lateral kernel floor
        inline constexpr double FootprintSigmaRatio = 0.65;             // dimensionless, sigma / footprint half-width
        inline constexpr float MinKernelWeightCutoff = 0.08f;           // dimensionless, tail cutoff for Gaussian kernel
        inline constexpr float MaxEvacFracPerSubstep = 0.62f;           // dimensionless, single-substep depletion cap
        inline constexpr float HalfSplitFactor = 0.5f;                  // dimensionless, symmetric left/right splash split
        inline constexpr float ThinFilmGateDepthMm = 2.6f;              // mm, allows visible transient tire water-wake on wet straights & shallow puddles
        inline constexpr float ThinFilmGateMaxSuppress = 0.72f;         // dimensionless, max drying suppression under deep standing water
        inline constexpr float TireCapillaryDryRate = 0.15f;            // 1/pass, warm-tire capillary film drying rate
        inline constexpr float TireDryLineCarveRate = 0.26f;            // 1/pass, racing-groove & transient water-wake carving rate

        // Penman-Dalton evaporation model (open unshaded asphalt):
        inline constexpr float MinVpd = 0.08f;                          // dimensionless, vapor-pressure deficit floor
        inline constexpr float MaxVpd = 1.0f;                           // dimensionless, vapor-pressure deficit ceiling
        inline constexpr float EvapBaseTempC = 5.0f;                    // degC, thermal evaporation baseline offset
        inline constexpr float EvapTempSpanC = 30.0f;                   // degC, thermal evaporation normalization span
        inline constexpr float MinEvapTempFactor = 0.15f;               // dimensionless
        inline constexpr float MaxEvapTempFactor = 2.0f;                // dimensionless
        inline constexpr float EvapWindBase = 0.55f;                    // dimensionless, still-air evaporation base
        inline constexpr float EvapWindSlopePerMps = 0.22f;             // s/m, wind convection multiplier slope
        inline constexpr float MaxEvapWindSpeedMps = 20.0f;             // m/s, wind speed clamp
        inline constexpr float EvapSolarBase = 0.35f;                   // dimensionless, overcast baseline solar factor
        inline constexpr float EvapSolarGain = 1.15f;                   // dimensionless, direct sun solar multiplier
        inline constexpr float ActiveRainEvapThresholdMmPerHr = 0.5f;   // mm/h, rain rate suppressing surface evaporation
        inline constexpr float ActiveRainEvapSuppression = 0.40f;       // dimensionless, evaporation multiplier during rain
        inline constexpr float BaseEvapCoeffMmPerS = 0.0022f;           // mm/s, reference open-asphalt evaporation rate

        // Manning sheet-flow drainage & hydraulic catchment convergence:
        inline constexpr float CatchmentBasinGainPerMm = 1.48f;         // 1/mm, concentrates runoff into FIA low basins
        inline constexpr float SubBasinMicroDrainRatePerS = 0.0042f;    // 1/s, sub-basin porous asphalt micro-drainage
        inline constexpr float ManningSheetDrainCoeff = 0.042f;         // mm^(-2/3)/s, Manning h^(5/3) sheet runoff coeff
        inline constexpr float ManningExcessExponent = 2.0f / 3.0f;     // dimensionless, exact Manning Rh^(2/3) exponent

        // Capillary micro-wetness & dry-line clearance coupling:
        inline constexpr float MinInflowForWetCouplingMm = 1.e-6f;      // mm, rain inflow floor for capillary coupling
        inline constexpr float InflowMicroWetGainPerMm = 8.0f;          // 1/mm, rain inflow to micro-wetness gain
        inline constexpr float MaxInflowMicroWetStep = 0.25f;           // dimensionless, per-step micro-wetness cap
        inline constexpr float InflowDryLineErodePerMm = 1.8f;          // 1/mm, rain inflow erodes carved dry line
        inline constexpr float StandingFilmWetThresholdMm = 0.04f;      // mm, film depth driving capillary wetness upward
        inline constexpr float FilmTargetWetBase = 0.20f;               // dimensionless, minimum target wetness under film
        inline constexpr float FilmTargetWetScaleMm = 0.45f;            // mm, film depth reaching saturated wetness
        inline constexpr float FilmWetRelaxRatePerS = 1.8f;             // 1/s, capillary wetting relaxation rate
        inline constexpr float MicroEvapBaseMult = 2.2f;                // dimensionless, baseline capillary drying multiplier
        inline constexpr float MicroEvapDryLineBoost = 1.4f;            // dimensionless, warm dry-groove drying boost
        inline constexpr float DeepWaterDryLineResetMm = 0.5f;          // mm, depth above which standing water erases groove
        inline constexpr float DeepWaterDryLineDecayPerMmS = 0.15f;     // 1/(mm*s), groove decay rate under deep water

        // Conservative lateral gravity & hydrostatic leveling diffusion (Step 2b):
        inline constexpr float LateralSurfaceTensionDepthMm = 0.6f;     // mm, mobility H/(H+0.6) prevents thin-film creep
        inline constexpr float LateralLevelingDiffCoeff = 0.0014f;      // dimensionless, hydrostatic leveling diffusivity
        inline constexpr float LateralGravityAdvectCoeff = 0.018f;      // dimensionless, camber downslope gravity advection
        inline constexpr float MaxLateralFluxFraction = 0.22f;          // dimensionless, CFL stability cap (< 0.5)

        // RGBA8 snapshot A-channel packing blend:
        inline constexpr float FlowChannelBasinWeight = 0.5f;           // dimensionless, basin depth share in A-channel
        inline constexpr float FlowChannelSlopeWeight = 0.5f;           // dimensionless, terrain slope share in A-channel
    }

    struct alignas(WetnessSimConstants::UploadCacheLineAlignBytes) FPdeChunkAccum
    {
        double SumWet = 0.0;
        double SumDepth = 0.0;
        float PeakDepth = 0.0f;
        float PeakWet = 0.0f;
    };

    inline double EnvelopeWrapCm(double StationCm, double LengthCm, double StartCm, double EndCm, double BlendCm)
    {
        double Best = 0.0;
        for (const double Shift : { -LengthCm, 0.0, LengthCm })
        {
            const double S = StationCm + Shift;
            const double E = FMath::SmoothStep(StartCm - BlendCm, StartCm, S)
                * (1.0 - FMath::SmoothStep(EndCm, EndCm + BlendCm, S));
            Best = FMath::Max(Best, E);
        }
        return Best;
    }

    inline float SmoothZoneWeightM(double StationM, double LengthM, double StartM, double EndM, double FeatherM)
    {
        if (EndM <= StartM || LengthM <= 1.0)
        {
            return 0.0f;
        }
        double Best = 0.0;
        for (const double Shift : { -LengthM, 0.0, LengthM })
        {
            const double S = StationM + Shift;
            const double E = FMath::SmoothStep(StartM - FeatherM, StartM, S)
                * (1.0 - FMath::SmoothStep(EndM, EndM + FeatherM, S));
            Best = FMath::Max(Best, E);
        }
        return static_cast<float>(Best);
    }

    inline float SmoothIntervalWeight(float Val, float MinV, float MaxV, float Feather)
    {
        if (MaxV <= MinV)
        {
            return 0.0f;
        }
        if (MinV <= 0.001f && MaxV >= 0.999f)
        {
            return 1.0f;
        }
        const float Left = (MinV <= 0.001f) ? 1.0f : FMath::SmoothStep(MinV - Feather, MinV + Feather, Val);
        const float Right = (MaxV >= 0.999f) ? 1.0f : (1.0f - FMath::SmoothStep(MaxV - Feather, MaxV + Feather, Val));
        return FMath::Clamp(Left * Right, 0.0f, 1.0f);
    }

    // Deterministic smooth organic modulation in [0.88, 1.12] so FIA puddles avoid hard box edges.
    inline float OrganicPuddleMod(double StationM, double LatNorm)
    {
        const double A = FMath::Sin(StationM * 0.073 + LatNorm * 6.2831853);
        const double B = FMath::Cos(StationM * 0.161 - LatNorm * 9.4247780 + 1.17);
        return 1.0f + 0.08f * static_cast<float>(A) + 0.04f * static_cast<float>(B);
    }

    // Compute transverse road slope dZ/dy (dimensionless; + means right is higher, - means right is lower)
    // combining FIA corner banking (-tan(CamberRad)) and straight parabolic crown derivative.
    inline double ComputeTransverseSlopeDzDy(double SignedLatM, double HalfWM, double CamberRad)
    {
        const double EffHalfW = FMath::Max(1.0, HalfWM);
        const double BankSlope = -FMath::Tan(CamberRad);
        const double AcrossNorm = SignedLatM / EffHalfW;
        double CrownSlope = 0.0;
        if (FMath::Abs(AcrossNorm) < 1.0)
        {
            const double StraightBlend = 1.0 - FMath::Clamp(FMath::Abs(CamberRad) / 0.0030, 0.0, 1.0);
            // RoadCrownM(y) = 0.012 * StraightBlend * (1 - (y/W)^2) -> d/dy = -0.024 * StraightBlend * y / W^2
            CrownSlope = -0.024 * StraightBlend * SignedLatM / (EffHalfW * EffHalfW);
        }
        return BankSlope + CrownSlope;
    }

    inline void ComputeRoadFrameLocal(const FVector& Fwd3D, double CamberRad, FVector& OutRight, FVector& OutUp)
    {
        const FVector Fwd = Fwd3D.GetSafeNormal();
        const FVector FlatRight = (FVector::UpVector ^ Fwd).GetSafeNormal();
        const FVector FlatUp = (Fwd ^ FlatRight).GetSafeNormal();
        if (FMath::Abs(CamberRad) < 1.e-7)
        {
            OutRight = FlatRight;
            OutUp = FlatUp;
            return;
        }
        const double C = FMath::Cos(CamberRad);
        const double S = FMath::Sin(CamberRad);
        OutRight = (FlatRight * C - FlatUp * S).GetSafeNormal();
        OutUp = (FlatUp * C + FlatRight * S).GetSafeNormal();
    }

    inline double ComputeStaticRubberCenterCm(
        const TourCircuit::FTourCircuitSurvey& Survey,
        double StationCm,
        double HalfWCm,
        double& OutLoad)
    {
        const double LengthCm = Survey.LengthCm;
        double Rubber = 0.0;
        double Load = 0.0;
        for (const TourCircuit::FBendSpec& B : Survey.Bends)
        {
            const int32 Inner = B.SignedAngleRad > 0.0 ? 1 : 0;
            const double Apex = 0.5 * (B.EntryCm + B.ExitCm);
            const double Radius = (B.ExitCm - B.EntryCm) / FMath::Max(1.e-4, FMath::Abs(B.SignedAngleRad));
            const double Severity = 1.0 - FMath::SmoothStep(4300.0, 11000.0, Radius);
            const double Lockup = EnvelopeWrapCm(StationCm, LengthCm, B.EntryCm - 4500.0, B.EntryCm + 350.0, 3550.0);
            Load = FMath::Max(Load,
                EnvelopeWrapCm(StationCm, LengthCm, B.EntryCm - 4800.0, B.ExitCm, 3500.0) + Severity * Lockup);
            Rubber += double(Inner * 2 - 1) * (
                460.0 * EnvelopeWrapCm(StationCm, LengthCm, Apex - 950.0, Apex + 950.0, 3800.0)
                - 200.0 * EnvelopeWrapCm(StationCm, LengthCm, B.EntryCm - 3400.0, B.EntryCm - 800.0, 3100.0)
                - 160.0 * EnvelopeWrapCm(StationCm, LengthCm, B.ExitCm + 200.0, B.ExitCm + 1500.0, 2700.0));
        }
        OutLoad = Load;
        return FMath::Clamp(Rubber, -HalfWCm + 185.0, HalfWCm - 185.0);
    }
}

void BakeStaticDrainageField(
    const TourCircuit::FTourCircuitSurvey& Survey,
    FTrackDrainageStaticField& OutField)
{
    OutField = {};
    const double TrackLengthM = Survey.LengthCm * 0.01;
    if (TrackLengthM <= 1.0 || Survey.NumSamples() < 3)
    {
        return;
    }

    OutField.TrackLengthM = TrackLengthM;
    OutField.PackedRGBA8.SetNumZeroed(GridTexelCount);

    // Step 1: Sample longitudinal geometric profiles at all 2048 station bins.
    TArray<double> StationMTab;
    TArray<double> HalfWMTab;
    TArray<double> CamberTab;
    TArray<double> GradeTab;
    TArray<double> VCurvTab;
    TArray<double> RubberCenterCmTab;
    TArray<double> LoadTab;
    TArray<FVector> CenterCmTab;
    TArray<FVector> Right3DTab;
    TArray<FVector> Up3DTab;

    StationMTab.SetNumUninitialized(NumStations);
    HalfWMTab.SetNumUninitialized(NumStations);
    CamberTab.SetNumUninitialized(NumStations);
    GradeTab.SetNumUninitialized(NumStations);
    VCurvTab.SetNumUninitialized(NumStations);
    RubberCenterCmTab.SetNumUninitialized(NumStations);
    LoadTab.SetNumUninitialized(NumStations);
    CenterCmTab.SetNumUninitialized(NumStations);
    Right3DTab.SetNumUninitialized(NumStations);
    Up3DTab.SetNumUninitialized(NumStations);

    const double BinLenM = TrackLengthM / double(NumStations);
    const bool bHasOverhead = Survey.Crossover.bActive || !Survey.OverheadStructures.IsEmpty();

    for (int32 S = 0; S < NumStations; ++S)
    {
        const double StM = (double(S) + 0.5) * BinLenM;
        const double StCm = StM * 100.0;
        StationMTab[S] = StM;

        const double HalfWCm = Survey.HalfWidthAtStationCm(StCm);
        const double Camber = Survey.CamberAtStationCm(StCm);
        const double Grade = Survey.GradeAtStationCm(StCm);
        const int32 Row = Survey.SampleIndex(StCm);

        HalfWMTab[S] = HalfWCm * 0.01;
        CamberTab[S] = Camber;
        GradeTab[S] = Grade;
        VCurvTab[S] = Survey.VerticalCurvAt(Row);
        RubberCenterCmTab[S] = ComputeStaticRubberCenterCm(Survey, StCm, HalfWCm, LoadTab[S]);

        if (bHasOverhead)
        {
            const FTransform Tr = Survey.TransformAtStationCm(StCm, 0.0, 0.0);
            CenterCmTab[S] = Tr.GetLocation();
            const FVector Fwd3D = Tr.GetUnitAxis(EAxis::X);
            ComputeRoadFrameLocal(Fwd3D, Camber, Right3DTab[S], Up3DTab[S]);
        }
        else
        {
            CenterCmTab[S] = FVector::ZeroVector;
            Right3DTab[S] = FVector::RightVector;
            Up3DTab[S] = FVector::UpVector;
        }
    }

    // Step 2: Uphill longitudinal sheet-flow integration & camber-inversion detection.
    TArray<float> SheetFlowAcc;
    TArray<float> SheetFlowNext;
    SheetFlowAcc.Init(1.0f, NumStations);
    SheetFlowNext.SetNumUninitialized(NumStations);

    constexpr int32 FlowRelaxPasses = 16;
    for (int32 Pass = 0; Pass < FlowRelaxPasses; ++Pass)
    {
        for (int32 S = 0; S < NumStations; ++S)
        {
            const int32 Prev = (S - 1) & StationMask;
            const int32 Next = (S + 1) & StationMask;
            // Water flows forward when Grade[Prev] < 0 (downhill forward into S),
            // and backward when Grade[Next] > 0 (downhill backward into S).
            const float InFromPrev = (GradeTab[Prev] < -0.004)
                ? SheetFlowAcc[Prev] * FMath::Clamp(float(-GradeTab[Prev] * 12.0), 0.0f, 0.65f) : 0.0f;
            const float InFromNext = (GradeTab[Next] > 0.004)
                ? SheetFlowAcc[Next] * FMath::Clamp(float(GradeTab[Next] * 12.0), 0.0f, 0.65f) : 0.0f;
            const float OutRate = FMath::Clamp(float(FMath::Abs(GradeTab[S]) * 10.0), 0.0f, 0.55f);
            SheetFlowNext[S] = FMath::Clamp(1.0f + (1.0f - OutRate) * (InFromPrev + InFromNext) * 0.55f, 0.5f, 4.0f);
        }
        Swap(SheetFlowAcc, SheetFlowNext);
    }

    const int32 InversionSpanBins = FMath::Clamp(FMath::RoundToInt(24.0 / FMath::Max(0.5, BinLenM)), 2, 16);
    TArray<float> CamberInvBoost;
    CamberInvBoost.SetNumZeroed(NumStations);
    for (int32 S = 0; S < NumStations; ++S)
    {
        const double CPrev = CamberTab[(S - InversionSpanBins) & StationMask];
        const double CNext = CamberTab[(S + InversionSpanBins) & StationMask];
        const double CCur = CamberTab[S];
        if ((CPrev * CNext) < 0.0 && FMath::Abs(CNext - CPrev) > 0.004)
        {
            const float NearZero = 1.0f - FMath::Clamp(float(FMath::Abs(CCur) / 0.008), 0.0f, 1.0f);
            CamberInvBoost[S] = NearZero * FMath::Clamp(float(FMath::Abs(CNext - CPrev) * 35.0), 0.0f, 1.0f);
        }
    }

    // Step 3: Populate 2048x64 static cells.
    for (int32 S = 0; S < NumStations; ++S)
    {
        const double StM = StationMTab[S];
        const double HalfWM = HalfWMTab[S];
        const double CorridorHalfM = FMath::Max(1.0, HalfWM) + LateralMarginM;
        const double Camber = CamberTab[S];
        const double AbsGrade = FMath::Abs(GradeTab[S]);
        const double VCurv = VCurvTab[S];
        const float ValleyMm = FMath::Clamp(static_cast<float>(VCurv * 1600.0), 0.0f, 2.6f);
        const float SheetPoolFactor = FMath::Clamp((SheetFlowAcc[S] - 1.0f) * 0.45f, 0.0f, 1.2f)
            * (1.0f - FMath::Clamp(static_cast<float>(AbsGrade / 0.045), 0.0f, 0.80f));
        const float InvMm = CamberInvBoost[S] * 1.4f;
        const double RubberCenterCm = RubberCenterCmTab[S];
        const double Load = LoadTab[S];

        const int32 RowOffset = S * NumLateral;
        for (int32 L = 0; L < NumLateral; ++L)
        {
            const float LatNorm = static_cast<float>(L) / static_cast<float>(NumLateral - 1);
            const double SignedLatM = (2.0 * double(LatNorm) - 1.0) * CorridorHalfM;
            const double SignedLatCm = SignedLatM * 100.0;
            const double AcrossNorm = SignedLatM / FMath::Max(1.0, HalfWM);

            // Physical transverse slope |dZ/dy| + longitudinal grade drainage baseline.
            const double SlopeY = ComputeTransverseSlopeDzDy(SignedLatM, HalfWM, Camber);
            const float AbsSlopeY = static_cast<float>(FMath::Abs(SlopeY));
            float DrainageRate = FMath::Clamp(
                0.28f + 9.0f * AbsSlopeY + 2.8f * static_cast<float>(AbsGrade),
                0.22f, 0.92f);

            // Baseline standing-water retention depth (mm): crowned straight center sheds water;
            // banked inner gutter & valley/camber-inversion points retain deeper sheet water.
            const float CrownShed = (FMath::Abs(Camber) < 0.003 && FMath::Abs(AcrossNorm) < 0.5) ? 0.30f : 0.55f;
            float BasinMm = CrownShed + ValleyMm + SheetPoolFactor + InvMm;

            // On banked turns (|Camber| > 0.006 rad), water collects on the low inner side
            // (+Camber drops +Right, -Camber drops -Left) and drains off the high outer side.
            if (FMath::Abs(Camber) > 0.006)
            {
                const double LowSideSign = (Camber > 0.0) ? 1.0 : -1.0;
                const double SignedLowNorm = AcrossNorm * LowSideSign;
                if (SignedLowNorm > 0.25 && SignedLowNorm < 1.15)
                {
                    const float GutterEnv = static_cast<float>(
                        FMath::Sin(UE_DOUBLE_PI * FMath::Clamp((SignedLowNorm - 0.25) / 0.90, 0.0, 1.0)));
                    BasinMm += GutterEnv * FMath::Clamp(static_cast<float>(FMath::Abs(Camber) * 38.0), 0.0f, 1.8f);
                }
                else if (SignedLowNorm < -0.15)
                {
                    DrainageRate = FMath::Clamp(DrainageRate * 1.15f, 0.22f, 0.96f);
                }
            }

            // Apply data-driven FIA DrainageZones (zero circuit-ID hardcoding).
            float CanopyEvap = 1.0f;
            for (const FDrainageZoneSpec& Z : Survey.DrainageZones)
            {
                const float Wz = SmoothZoneWeightM(StM, TrackLengthM, Z.StartM, Z.EndM, 12.0);
                if (Wz <= 1.e-4f)
                {
                    continue;
                }
                const float Wl = SmoothIntervalWeight(LatNorm, Z.LatNormMin, Z.LatNormMax, 0.06f);
                const float W = Wz * Wl;
                if (W <= 1.e-4f)
                {
                    continue;
                }

                DrainageRate *= FMath::Lerp(1.0f, FMath::Clamp(Z.DrainageScale, 0.15f, 2.5f), W);
                if (Z.DrainageScale > 1.05f)
                {
                    // Fast steep runoff zone (e.g. Raidillon): actively lowers standing retention.
                    BasinMm = FMath::Lerp(BasinMm, FMath::Min(BasinMm, Z.BasinCapacityMm), W);
                }
                else if (Z.BasinCapacityMm > 0.0f)
                {
                    const float OrganicTarget = Z.BasinCapacityMm * OrganicPuddleMod(StM, LatNorm);
                    BasinMm = FMath::Max(BasinMm, W * OrganicTarget);
                }
                CanopyEvap *= FMath::Lerp(1.0f, FMath::Clamp(Z.CanopyEvapScale, 0.15f, 1.5f), W);
            }

            DrainageRate = FMath::Clamp(DrainageRate, 0.10f, 1.0f);
            BasinMm = FMath::Clamp(BasinMm, 0.0f, MaxWaterDepthMm);
            CanopyEvap = FMath::Clamp(CanopyEvap, 0.15f, 1.0f);

            // Derive 3D overhead RainExposure strictly from Survey.QueryOverheadRainOcclusion
            // (Suzuka Crossover bridge deck only & Monza Sopraelevata viaduct; zero hardcoding).
            float RainExposure = 1.0f;
            if (bHasOverhead)
            {
                const FVector WorldPos = CenterCmTab[S] + Right3DTab[S] * SignedLatCm + Up3DTab[S] * 50.0;
                const float Occl = Survey.QueryOverheadRainOcclusion(WorldPos, StM);
                RainExposure = FMath::Clamp(1.0f - Occl, 0.0f, 1.0f);
            }

            // Static racing-line rubber density (matching CircuitRoad.cpp rubber profile, tapered at white line).
            float Rubber01 = 0.0f;
            const double AbsLatCm = FMath::Abs(SignedLatCm);
            const double HalfWCm = HalfWM * 100.0;
            if (AbsLatCm < HalfWCm)
            {
                const double DistM = FMath::Abs(SignedLatCm - RubberCenterCm) * 0.01;
                const double LineGauss = FMath::Exp(-0.5 * FMath::Square(DistM / 1.25));
                const double EdgeFade = 1.0 - FMath::SmoothStep(HalfWCm - 45.0, HalfWCm, AbsLatCm);
                const double Strength = 0.35 + 0.50 * FMath::Clamp(Load, 0.0, 1.3);
                Rubber01 = static_cast<float>(FMath::Clamp(Strength * LineGauss * EdgeFade, 0.0, 1.0));
            }

            OutField.PackedRGBA8[RowOffset + L] = FColor(
                QuantizeUnitToU8(DrainageRate),
                QuantizeDepthMmToU8(BasinMm),
                QuantizeUnitToU8(RainExposure),
                PackCanopyAndRubber(CanopyEvap, Rubber01));
        }
    }
}

TSharedRef<const FTrackDrainageStaticField> GetOrBakeStaticDrainageField(
    TourTrackRegistry::ETourCircuitId CircuitId,
    const TourCircuit::FTourCircuitSurvey& Survey,
    bool* bOutCacheHit)
{
    if (bOutCacheHit)
    {
        *bOutCacheHit = false;
    }

    const uint64 BuilderHash = TourTrackCache::ComputeDrainageFieldBuilderHash(CircuitId, Survey);
    if (!TourTrackCache::IsCacheDisabled())
    {
        if (TSharedPtr<const FTrackDrainageStaticField> MemHit =
            TourTrackCache::FindInMemoryDrainageField(CircuitId, BuilderHash))
        {
            if (bOutCacheHit)
            {
                *bOutCacheHit = true;
            }
            return MemHit.ToSharedRef();
        }

        TSharedRef<FTrackDrainageStaticField> DiskField = MakeShared<FTrackDrainageStaticField>();
        if (TourTrackCache::LoadDrainageField(CircuitId, BuilderHash, *DiskField))
        {
            TourTrackCache::StoreInMemoryDrainageField(CircuitId, BuilderHash, DiskField);
            if (bOutCacheHit)
            {
                *bOutCacheHit = true;
            }
            return DiskField;
        }
    }

    TSharedRef<FTrackDrainageStaticField> Baked = MakeShared<FTrackDrainageStaticField>();
    BakeStaticDrainageField(Survey, *Baked);

    if (!TourTrackCache::IsCacheDisabled() && Baked->IsValid())
    {
        TourTrackCache::StoreInMemoryDrainageField(CircuitId, BuilderHash, Baked);
        Async(EAsyncExecution::ThreadPool, [CircuitId, BuilderHash, Baked]()
        {
            TourTrackCache::SaveDrainageField(CircuitId, BuilderHash, *Baked);
        });
    }
    return Baked;
}

void PopulateBatchFrenetUV2(
    const TourCircuit::FTourCircuitSurvey& Survey,
    TourCircuit::FBatch& Batch)
{
    const int32 NumVerts = Batch.Points.Num();
    if (NumVerts == 0 || Survey.NumSamples() < 3 || Survey.LengthCm <= 1.0)
    {
        Batch.UV2.Reset();
        return;
    }

    Batch.UV2.SetNumUninitialized(NumVerts);
    const double TrackLengthM = Survey.LengthCm * 0.01;
    const int32 N = Survey.NumSamples();
    const double WzSq = Survey.HasElevationVariation()
        ? FMath::Square(TourCircuit::FTourCircuitSurvey::ProjectGlobalZWeight) : 0.0;

    // Project each vertex with 3D Z-weighting (immune to Suzuka Figure-8 deck cross-talk).
    for (int32 VIdx = 0; VIdx < NumVerts; ++VIdx)
    {
        const FVector& P = Batch.Points[VIdx];
        const FVector2D P2D(P.X, P.Y);

        int32 Closest = 0;
        double BestScore = FVector2D::DistSquared(P2D, FVector2D(Survey.Line[0].X, Survey.Line[0].Y))
            + WzSq * FMath::Square(P.Z - Survey.Line[0].Z);
        for (int32 I = 1; I < N; ++I)
        {
            const double Score = FVector2D::DistSquared(P2D, FVector2D(Survey.Line[I].X, Survey.Line[I].Y))
                + WzSq * FMath::Square(P.Z - Survey.Line[I].Z);
            if (Score < BestScore)
            {
                Closest = I;
                BestScore = Score;
            }
        }

        double BestXY = TNumericLimits<double>::Max();
        double BestStationCm = Survey.StationsCm[Closest];
        double BestLatCm = 0.0;
        double BestHalfWCm = Survey.Width(Closest);

        for (int32 Off = -2; Off <= 1; ++Off)
        {
            const int32 I = Survey.WrapIndex(Closest + Off);
            const int32 J = (I + 1) % N;
            const FVector& A3 = Survey.Line[I];
            const FVector& B3 = Survey.Line[J];
            const FVector2D A(A3.X, A3.Y);
            const FVector2D Seg(B3.X - A3.X, B3.Y - A3.Y);
            const double SegSq = Seg.SizeSquared();
            if (SegSq <= 1.e-6)
            {
                continue;
            }
            const FVector2D Delta = P2D - A;
            const double T = FMath::Clamp((Delta | Seg) / SegSq, 0.0, 1.0);
            const FVector2D ClosestPt = A + Seg * T;
            const double Dxy = FVector2D::DistSquared(P2D, ClosestPt);
            if (Dxy < BestXY)
            {
                BestXY = Dxy;
                const double StI = Survey.StationsCm[I];
                const double StJ = (I + 1 < N) ? Survey.StationsCm[I + 1] : Survey.LengthCm;
                BestStationCm = FMath::Lerp(StI, StJ, T);
                BestHalfWCm = FMath::Lerp(Survey.Width(I), Survey.Width(J), T);

                const double SegLen = FMath::Sqrt(SegSq);
                const FVector2D Fwd2D = Seg / SegLen;
                const FVector2D Right2D(-Fwd2D.Y, Fwd2D.X);
                BestLatCm = (P2D - ClosestPt) | Right2D;
            }
        }

        double U = 0.0, V = 0.5;
        ComputeFrenetUV(BestStationCm * 0.01, TrackLengthM, BestLatCm * 0.01, BestHalfWCm * 0.01, U, V);
        Batch.UV2[VIdx] = FVector2D(U, V);
    }

    // Unwrap any seam-straddling triangle across U=0/1 so S/F markings never smear backwards.
    const int32 NumTris = Batch.Indices.Num() / 3;
    for (int32 T = 0; T < NumTris; ++T)
    {
        const int32 I0 = Batch.Indices[T * 3 + 0];
        const int32 I1 = Batch.Indices[T * 3 + 1];
        const int32 I2 = Batch.Indices[T * 3 + 2];
        if (!Batch.UV2.IsValidIndex(I0) || !Batch.UV2.IsValidIndex(I1) || !Batch.UV2.IsValidIndex(I2))
        {
            continue;
        }
        const double U0 = Batch.UV2[I0].X;
        const double U1 = Batch.UV2[I1].X;
        const double U2 = Batch.UV2[I2].X;
        const double MinU = FMath::Min3(U0, U1, U2);
        const double MaxU = FMath::Max3(U0, U1, U2);
        if (MaxU - MinU > 0.5)
        {
            if (Batch.UV2[I0].X < 0.25) Batch.UV2[I0].X = FMath::Min(1.0, Batch.UV2[I0].X + 1.0);
            if (Batch.UV2[I1].X < 0.25) Batch.UV2[I1].X = FMath::Min(1.0, Batch.UV2[I1].X + 1.0);
            if (Batch.UV2[I2].X < 0.25) Batch.UV2[I2].X = FMath::Min(1.0, Batch.UV2[I2].X + 1.0);
        }
    }
}

FTourTrackWetnessSim::~FTourTrackWetnessSim()
{
    FlushAsyncStep();
}

void FTourTrackWetnessSim::Initialize(
    TourTrackRegistry::ETourCircuitId InCircuitId,
    const TourCircuit::FTourCircuitSurvey& Survey,
    UObject* TextureOuter)
{
    using namespace WetnessSimConstants;
    FlushAsyncStep();
    CircuitId = InCircuitId;
    TrackLengthM = Survey.LengthCm * CmToMeters;
    NominalHalfWidthM = FMath::Max(MinHalfWidthM, Survey.NominalHalfWidthCm * CmToMeters);
    StepAccumulatorS = 0.0f;
    Generation = 0;
    LastUploadedGeneration = 0;
    GpuUploadCount = 0;
    GpuUploadBytes = 0;
    UploadRingOverflowAllocCount = 0;
    AsyncStepCount = 0;
    MeanSurfaceWetness = 0.0f;
    MeanWaterDepthMm = 0.0f;
    PeakWaterDepthMm = 0.0f;
    CurrentEnv = FWeatherEnvState{};
    bHasAnyMoisture = false;

    StaticField = GetOrBakeStaticDrainageField(CircuitId, Survey);
    PrecomputePerCellStaticTables(Survey);

    WaterDepthMm.SetNumZeroed(GridTexelCount);
    MicroWetness.SetNumZeroed(GridTexelCount);
    DryLineClear.SetNumZeroed(GridTexelCount);
    SortedPassesScratch.Reserve(InitialPassesReserveCount);
    AsyncPassesCopy.Reserve(InitialPassesReserveCount);

    for (int32 Slot = 0; Slot < SnapshotPoolSize; ++Slot)
    {
        SnapshotPool[Slot] = MakeShared<FTourWetnessSnapshot>();
        SnapshotPool[Slot]->TrackLengthM = TrackLengthM;
        SnapshotPool[Slot]->PackedRGBA8.SetNumZeroed(GridTexelCount);
        SnapshotPool[Slot]->StaticField = StaticField;
    }
    NextPoolSlot = 0;

    LastUploadedRingSlot.Reset();
    NextUploadRingSlot = 0;
    for (int32 Slot = 0; Slot < UploadRingSlotCount; ++Slot)
    {
        UploadRingPool[Slot].Reset();
    }

    if (TextureOuter)
    {
        CreateTransientWetnessTexture(TextureOuter);
        InitializeUploadRingPool();
    }

    bInitialized = true;
    PublishSnapshot(CurrentEnv, /*bUploadTexture=*/false);
}

void FTourTrackWetnessSim::InitializeUploadRingPool()
{
    for (int32 Slot = 0; Slot < UploadRingSlotCount; ++Slot)
    {
        if (!UploadRingPool[Slot].IsValid())
        {
            UploadRingPool[Slot] = MakeShared<FUploadRingSlot, ESPMode::ThreadSafe>();
            UploadRingPool[Slot]->TransposedPixels.SetNumZeroed(GridTexelCount);
            UploadRingPool[Slot]->Region = FUpdateTextureRegion2D(0, 0, 0, 0, NumStations, NumLateral);
            UploadRingPool[Slot]->bInFlightOnRenderThread.store(false, std::memory_order_relaxed);
        }
    }
    NextUploadRingSlot = 0;
}

void FTourTrackWetnessSim::PrecomputePerCellStaticTables(const TourCircuit::FTourCircuitSurvey& Survey)
{
    using namespace WetnessSimConstants;
    StaticDrainRate.SetNumUninitialized(GridTexelCount);
    StaticBasinMm.SetNumUninitialized(GridTexelCount);
    StaticRainExp.SetNumUninitialized(GridTexelCount);
    StaticCanopyEvap.SetNumUninitialized(GridTexelCount);
    StaticDownslopeR.SetNumUninitialized(GridTexelCount);
    StaticFlowBias.SetNumUninitialized(GridTexelCount);

    const double BinLenM = TrackLengthM / double(NumStations);
    const FColor* StatData = (StaticField.IsValid() && StaticField->IsValid())
        ? StaticField->PackedRGBA8.GetData() : nullptr;

    for (int32 S = 0; S < NumStations; ++S)
    {
        const double StCm = (double(S) + 0.5) * BinLenM * MetersToCm;
        const double HalfWM = Survey.HalfWidthAtStationCm(StCm) * CmToMeters;
        const double CorridorHalfM = FMath::Max(MinHalfWidthM, HalfWM) + LateralMarginM;
        const double Camber = Survey.CamberAtStationCm(StCm);
        const double Grade = Survey.GradeAtStationCm(StCm);
        const int32 RowOffset = S * NumLateral;

        for (int32 L = 0; L < NumLateral; ++L)
        {
            const int32 Idx = RowOffset + L;
            const float LatNorm = static_cast<float>(L) / static_cast<float>(NumLateral - 1);
            const double SignedLatM = (2.0 * double(LatNorm) - 1.0) * CorridorHalfM;
            const double SlopeDzDy = ComputeTransverseSlopeDzDy(SignedLatM, HalfWM, Camber);

            if (StatData)
            {
                const FColor C = StatData[Idx];
                StaticDrainRate[Idx] = static_cast<float>(C.R) * InvUint8Max;
                StaticBasinMm[Idx] = static_cast<float>(C.G) * (InvUint8Max * MaxWaterDepthMm);
                StaticRainExp[Idx] = static_cast<float>(C.B) * InvUint8Max;
                StaticCanopyEvap[Idx] = FMath::Max(MinCanopyEvapScale, UnpackCanopyEvap(C.A));
            }
            else
            {
                StaticDrainRate[Idx] = FallbackStaticDrainRate;
                StaticBasinMm[Idx] = FallbackStaticBasinMm;
                StaticRainExp[Idx] = FallbackStaticRainExp;
                StaticCanopyEvap[Idx] = FallbackStaticCanopyEvap;
            }

            // DownslopeRight = -dZ/dy: positive means right edge is lower so water flows toward +L.
            StaticDownslopeR[Idx] = static_cast<float>(-SlopeDzDy);
            const float SlopeMag = FMath::Clamp(
                static_cast<float>(FMath::Sqrt(SlopeDzDy * SlopeDzDy + Grade * Grade) * FlowBiasSlopeGain), 0.0f, 1.0f);
            StaticFlowBias[Idx] = SlopeMag;
        }
    }
}

void FTourTrackWetnessSim::CreateTransientWetnessTexture(UObject* TextureOuter)
{
    using namespace WetnessSimConstants;
    if (!IsInGameThread() || !TextureOuter)
    {
        return;
    }

    UTexture2D* Tex = UTexture2D::CreateTransient(NumStations, NumLateral, PF_B8G8R8A8, NAME_None);
    if (!Tex)
    {
        return;
    }
    if (Tex->GetOuter() != TextureOuter)
    {
        Tex->Rename(nullptr, TextureOuter, REN_DontCreateRedirectors | REN_NonTransactional);
    }
    Tex->SRGB = false;
    Tex->CompressionSettings = TC_VectorDisplacementmap;
    Tex->Filter = TF_Bilinear;
    Tex->AddressX = TA_Wrap;
    Tex->AddressY = TA_Clamp;
    Tex->MipGenSettings = TMGS_NoMipmaps;
    Tex->NeverStream = true;
    Tex->LODGroup = TEXTUREGROUP_Pixels2D;

    if (FTexturePlatformData* PlatformData = Tex->GetPlatformData())
    {
        if (!PlatformData->Mips.IsEmpty())
        {
            FTexture2DMipMap& Mip = PlatformData->Mips[0];
            if (void* Dst = Mip.BulkData.Lock(LOCK_READ_WRITE))
            {
                FMemory::Memzero(Dst, GridByteCount);
                Mip.BulkData.Unlock();
            }
        }
    }
    Tex->UpdateResource();
    WetnessTexture = Tex;
}

void FTourTrackWetnessSim::ResetToDry()
{
    FlushAsyncStep();
    if (!bInitialized)
    {
        return;
    }
    FMemory::Memzero(WaterDepthMm.GetData(), int64(WaterDepthMm.Num()) * int64(sizeof(float)));
    FMemory::Memzero(MicroWetness.GetData(), int64(MicroWetness.Num()) * int64(sizeof(float)));
    FMemory::Memzero(DryLineClear.GetData(), int64(DryLineClear.Num()) * int64(sizeof(float)));
    StepAccumulatorS = 0.0f;
    MeanSurfaceWetness = 0.0f;
    MeanWaterDepthMm = 0.0f;
    PeakWaterDepthMm = 0.0f;
    CurrentEnv = FWeatherEnvState{};
    CurrentEnv.bWetActive = 0;
    const bool bWasWet = bHasAnyMoisture;
    bHasAnyMoisture = false;
    PublishSnapshot(CurrentEnv, /*bUploadTexture=*/bWasWet);
}

void FTourTrackWetnessSim::SeedUniformWetness(
    float SurfaceWetness01,
    float BaseWaterDepthMm,
    const FWeatherEnvState& Env)
{
    using namespace WetnessSimConstants;
    FlushAsyncStep();
    if (!bInitialized)
    {
        return;
    }
    const float ClampedWet = FMath::Clamp(SurfaceWetness01, 0.0f, 1.0f);
    const float ClampedDepth = FMath::Clamp(BaseWaterDepthMm, 0.0f, MaxWaterDepthMm);

    double SumWet = 0.0;
    double SumDepth = 0.0;
    float PeakDepth = 0.0f;

    for (int32 Idx = 0; Idx < GridTexelCount; ++Idx)
    {
        const float Exp = StaticRainExp[Idx];
        const float LocalWet = ClampedWet * Exp;
        const float LocalDepth = FMath::Clamp(ClampedDepth * Exp, 0.0f, MaxWaterDepthMm);
        MicroWetness[Idx] = LocalWet;
        WaterDepthMm[Idx] = LocalDepth;
        DryLineClear[Idx] = 0.0f;
        SumWet += double(LocalWet);
        SumDepth += double(LocalDepth);
        PeakDepth = FMath::Max(PeakDepth, LocalDepth);
    }

    MeanSurfaceWetness = static_cast<float>(SumWet / double(GridTexelCount));
    MeanWaterDepthMm = static_cast<float>(SumDepth / double(GridTexelCount));
    PeakWaterDepthMm = PeakDepth;
    bHasAnyMoisture = (PeakDepth > MoistureActiveThreshold || MeanSurfaceWetness > MoistureActiveThreshold);
    CurrentEnv = Env;
    if (bHasAnyMoisture)
    {
        CurrentEnv.bWetActive = 1;
    }
    PublishSnapshot(CurrentEnv, /*bUploadTexture=*/CurrentEnv.bWetActive != 0);
}

void FTourTrackWetnessSim::SeedRealisticRainWetness(
    float SurfaceWetness01,
    float BaseWaterDepthMm,
    float BasinFillFrac,
    float OrganicPatchAmpMm,
    const FWeatherEnvState& Env)
{
    using namespace WetnessSimConstants;
    FlushAsyncStep();
    if (!bInitialized)
    {
        return;
    }
    const float ClampedWet = FMath::Clamp(SurfaceWetness01, 0.0f, 1.0f);
    const float ClampedBase = FMath::Clamp(BaseWaterDepthMm, 0.0f, MaxWaterDepthMm);
    const float ClampedBasin = FMath::Clamp(BasinFillFrac, 0.0f, 1.2f);
    const float ClampedPatch = FMath::Clamp(OrganicPatchAmpMm, 0.0f, 2.5f);

    const double BinLenM = TrackLengthM / double(NumStations);
    double SumWet = 0.0;
    double SumDepth = 0.0;
    float PeakDepth = 0.0f;

    for (int32 S = 0; S < NumStations; ++S)
    {
        const double StM = (double(S) + 0.5) * BinLenM;
        const int32 RowOffset = S * NumLateral;
        for (int32 L = 0; L < NumLateral; ++L)
        {
            const int32 Idx = RowOffset + L;
            const float Exp = StaticRainExp[Idx];
            if (Exp <= 1.e-4f)
            {
                MicroWetness[Idx] = 0.0f;
                WaterDepthMm[Idx] = 0.0f;
                DryLineClear[Idx] = 0.0f;
                continue;
            }

            const float LatNorm = static_cast<float>(L) / static_cast<float>(NumLateral - 1);
            const float EdgeBias = FMath::Abs(LatNorm * 2.0f - 1.0f); // 0 center crown -> 1 kerb/gutter edges
            // Multi-frequency organic micro-depression field so straights & kerbs have natural scattered
            // puddle lenses rather than uniform flat grey asphalt + sudden lakes.
            const float Wave1 = static_cast<float>(FMath::Sin(StM * 0.041 + double(LatNorm) * 7.85)
                * FMath::Cos(StM * 0.097 - double(LatNorm) * 5.20 + 0.8));
            const float Wave2 = static_cast<float>(FMath::Sin(StM * 0.183 - double(LatNorm) * 11.3 + 2.1)
                * FMath::Cos(StM * 0.129 + double(LatNorm) * 8.7));
            const float Organic01 = FMath::Clamp(0.45f + 0.40f * Wave1 + 0.25f * Wave2 + 0.22f * EdgeBias * EdgeBias, 0.0f, 1.35f);
            // Smooth basin contribution + organic shallow/medium puddle lenses across the entire circuit.
            const float BasinContrib = StaticBasinMm[Idx] * ClampedBasin;
            const float PatchContrib = ClampedPatch * FMath::Pow(FMath::Clamp(Organic01, 0.0f, 1.0f), 1.45f);
            const float LocalDepth = FMath::Clamp((ClampedBase + BasinContrib + PatchContrib) * Exp, 0.0f, MaxWaterDepthMm);
            const float LocalWet = FMath::Clamp(ClampedWet * (0.90f + 0.10f * FMath::Min(1.0f, Organic01)) * Exp, 0.0f, 1.0f);

            MicroWetness[Idx] = LocalWet;
            WaterDepthMm[Idx] = LocalDepth;
            DryLineClear[Idx] = 0.0f;
            SumWet += double(LocalWet);
            SumDepth += double(LocalDepth);
            PeakDepth = FMath::Max(PeakDepth, LocalDepth);
        }
    }

    MeanSurfaceWetness = static_cast<float>(SumWet / double(GridTexelCount));
    MeanWaterDepthMm = static_cast<float>(SumDepth / double(GridTexelCount));
    PeakWaterDepthMm = PeakDepth;
    bHasAnyMoisture = (PeakDepth > MoistureActiveThreshold || MeanSurfaceWetness > MoistureActiveThreshold);
    CurrentEnv = Env;
    if (bHasAnyMoisture)
    {
        CurrentEnv.bWetActive = 1;
    }
    PublishSnapshot(CurrentEnv, /*bUploadTexture=*/CurrentEnv.bWetActive != 0);
}

bool FTourTrackWetnessSim::WillStepOnDelta(float DeltaSeconds) const
{
    using namespace WetnessSimConstants;
    if (!bInitialized)
    {
        return false;
    }
    const float ClampedDt = FMath::Clamp(DeltaSeconds, 0.0f, MaxTickDeltaSeconds);
    return (StepAccumulatorS + ClampedDt + FixedStepEpsilonS) >= FixedStepS;
}

bool FTourTrackWetnessSim::WillStepOnDelta(float DeltaSeconds, const FWeatherEnvState& Env) const
{
    using namespace WetnessSimConstants;
    if (!bInitialized)
    {
        return false;
    }
    if (Env.bWetActive == 0 && Env.RainRateMmPerHr <= DryFastPathRainThresholdMmPerHr && !bHasAnyMoisture)
    {
        return false;
    }
    return WillStepOnDelta(DeltaSeconds);
}

void FTourTrackWetnessSim::Tick(
    float DeltaSeconds,
    const FWeatherEnvState& Env,
    TArrayView<const FWheelTrackPass> WheelPasses)
{
    using namespace WetnessSimConstants;
    FlushAsyncStep();
    if (!bInitialized)
    {
        return;
    }

    // Strict zero-cost dry fast-path: 0 PDE work, 0 GPU bytes uploaded while completely dry.
    if (Env.bWetActive == 0 && Env.RainRateMmPerHr <= DryFastPathRainThresholdMmPerHr && !bHasAnyMoisture)
    {
        CurrentEnv = Env;
        CurrentEnv.bWetActive = 0;
        StepAccumulatorS = 0.0f;
        return;
    }

    const float ClampedDt = FMath::Clamp(DeltaSeconds, 0.0f, MaxTickDeltaSeconds);
    StepAccumulatorS += ClampedDt;

    int32 SubSteps = 0;
    while (StepAccumulatorS + FixedStepEpsilonS >= FixedStepS && SubSteps < MaxSubStepsPerTick)
    {
        StepAccumulatorS = FMath::Max(0.0f, StepAccumulatorS - FixedStepS);
        StepFixed20Hz(Env, (SubSteps == 0) ? WheelPasses : TArrayView<const FWheelTrackPass>());
        ++SubSteps;
    }
}

void FTourTrackWetnessSim::TickAsync(
    float DeltaSeconds,
    const FWeatherEnvState& Env,
    TArrayView<const FWheelTrackPass> WheelPasses)
{
    using namespace WetnessSimConstants;
    if (!bInitialized)
    {
        return;
    }

    HarvestAsyncStep(/*bBlockUntilComplete=*/false);

    if (!bAsyncStepInFlight && Env.bWetActive == 0 && Env.RainRateMmPerHr <= DryFastPathRainThresholdMmPerHr && !bHasAnyMoisture)
    {
        CurrentEnv = Env;
        CurrentEnv.bWetActive = 0;
        StepAccumulatorS = 0.0f;
        return;
    }

    const float ClampedDt = FMath::Clamp(DeltaSeconds, 0.0f, MaxTickDeltaSeconds);
    const float MaxBacklogS = FixedStepS * static_cast<float>(MaxAsyncPendingSubsteps);
    StepAccumulatorS = FMath::Min(StepAccumulatorS + ClampedDt, MaxBacklogS);

    if (!bAsyncStepInFlight && (StepAccumulatorS + FixedStepEpsilonS >= FixedStepS))
    {
        StepAccumulatorS = FMath::Max(0.0f, StepAccumulatorS - FixedStepS);
        TryBeginAsyncStepFixed20Hz(Env, WheelPasses);
    }
}

bool FTourTrackWetnessSim::TryBeginAsyncStepFixed20Hz(
    const FWeatherEnvState& Env,
    TArrayView<const FWheelTrackPass> WheelPasses)
{
    using namespace WetnessSimConstants;
    if (!bInitialized)
    {
        return false;
    }

    HarvestAsyncStep(/*bBlockUntilComplete=*/false);
    if (bAsyncStepInFlight)
    {
        return false;
    }

    // Strict zero-cost dry fast-path: 0 background tasks & 0 GPU uploads when completely dry.
    if (Env.bWetActive == 0 && Env.RainRateMmPerHr <= DryFastPathRainThresholdMmPerHr && !bHasAnyMoisture)
    {
        CurrentEnv = Env;
        CurrentEnv.bWetActive = 0;
        return false;
    }

    TSharedPtr<FTourWetnessSnapshot> Target = AcquireSnapshotSlot();
    TSharedPtr<FUploadRingSlot, ESPMode::ThreadSafe> UploadSlot = AcquireUploadRingSlot();

    AsyncPassesCopy.Reset();
    if (!WheelPasses.IsEmpty())
    {
        AsyncPassesCopy.Append(WheelPasses.GetData(), WheelPasses.Num());
    }

    PendingAsyncCompletion = FAsyncStepCompletion{};
    bAsyncStepInFlight = true;
    bAsyncStepReady.store(false, std::memory_order_release);

    AsyncStepFuture = Async(EAsyncExecution::ThreadPool, [this, Env, Target, UploadSlot]()
    {
        const FPdeStepResult StepRes = ExecutePdeStepIntoSnapshot</*bUseFastCbrt=*/true>(
            Env,
            MakeArrayView(AsyncPassesCopy),
            Target->PackedRGBA8.GetData(),
            /*bParallel=*/true);

        bool bTransposed = false;
        if (StepRes.ResolvedEnv.bWetActive != 0 && UploadSlot.IsValid())
        {
            TransposeSnapshotTiled(
                Target->PackedRGBA8.GetData(),
                UploadSlot->TransposedPixels.GetData(),
                /*bParallel=*/true);
            bTransposed = true;
        }

        PendingAsyncCompletion.TargetSnapshot = Target;
        PendingAsyncCompletion.TransposedSlot = UploadSlot;
        PendingAsyncCompletion.StepResult = StepRes;
        PendingAsyncCompletion.bTransposedValid = bTransposed;
        bAsyncStepReady.store(true, std::memory_order_release);
    });
    return true;
}

bool FTourTrackWetnessSim::HarvestAsyncStep(bool bBlockUntilComplete)
{
    if (!bAsyncStepInFlight)
    {
        return false;
    }
    if (!bBlockUntilComplete && !bAsyncStepReady.load(std::memory_order_acquire))
    {
        return false;
    }

    if (AsyncStepFuture.IsValid())
    {
        AsyncStepFuture.Wait();
        AsyncStepFuture = TFuture<void>();
    }

    const FPdeStepResult& Res = PendingAsyncCompletion.StepResult;
    MeanSurfaceWetness = Res.MeanWet;
    MeanWaterDepthMm = Res.MeanDepth;
    PeakWaterDepthMm = Res.PeakDepth;
    bHasAnyMoisture = Res.bHasMoisture;
    CurrentEnv = Res.ResolvedEnv;

    ++Generation;
    ++AsyncStepCount;
    TSharedPtr<FTourWetnessSnapshot> Target = MoveTemp(PendingAsyncCompletion.TargetSnapshot);
    TSharedPtr<FUploadRingSlot, ESPMode::ThreadSafe> UploadSlot = MoveTemp(PendingAsyncCompletion.TransposedSlot);
    const bool bTransposedValid = PendingAsyncCompletion.bTransposedValid;

    PendingAsyncCompletion = FAsyncStepCompletion{};
    bAsyncStepInFlight = false;
    bAsyncStepReady.store(false, std::memory_order_release);

    if (Target.IsValid())
    {
        Target->Generation = Generation;
        Target->TrackLengthM = TrackLengthM;
        Target->Env = CurrentEnv;
        Target->StaticField = StaticField;
        ActiveSnapshot = Target;

        if (CurrentEnv.bWetActive != 0 && Generation != LastUploadedGeneration)
        {
            if (bTransposedValid && UploadSlot.IsValid())
            {
                SubmitTransposedSlotToGpuTexture(UploadSlot, CurrentEnv);
            }
            else
            {
                UploadSnapshotToGpuTexture(*Target, /*bParallelTranspose=*/true);
            }
            LastUploadedGeneration = Generation;
        }
    }
    return true;
}

void FTourTrackWetnessSim::FlushAsyncStep()
{
    HarvestAsyncStep(/*bBlockUntilComplete=*/true);
}

void FTourTrackWetnessSim::ApplySweptTirePasses(
    const FWeatherEnvState& Env,
    TArrayView<const FWheelTrackPass> WheelPasses)
{
    using namespace WetnessSimConstants;
    if (WheelPasses.IsEmpty() || TrackLengthM <= MinTrackLengthM)
    {
        return;
    }

    SortedPassesScratch.Reset();
    for (const FWheelTrackPass& P : WheelPasses)
    {
        if (P.bSupported != 0 && P.SpeedMps > MinActiveWheelSpeedMps && P.LoadN > MinActiveWheelLoadN)
        {
            SortedPassesScratch.Add(P);
        }
    }
    if (SortedPassesScratch.IsEmpty())
    {
        return;
    }

    // Deterministic ascending CarId order (tie-break by station/lateral) so results are bit-identical.
    Algo::Sort(SortedPassesScratch, [](const FWheelTrackPass& A, const FWheelTrackPass& B)
    {
        if (A.CarId != B.CarId) return A.CarId < B.CarId;
        if (A.CurStationM != B.CurStationM) return A.CurStationM < B.CurStationM;
        return A.CurLateralM < B.CurLateralM;
    });

    const double BinLenM = TrackLengthM / double(NumStations);

    for (const FWheelTrackPass& Pass : SortedPassesScratch)
    {
        // Shortest wrapped longitudinal delta on the closed circuit ring.
        double DeltaS = Pass.CurStationM - Pass.PrevStationM;
        DeltaS -= TrackLengthM * FMath::RoundToDouble(DeltaS / TrackLengthM);

        const bool bTeleport = FMath::Abs(DeltaS) > TeleportStationJumpM;
        const double SegLenM = bTeleport ? TeleportFallbackSegLenM : FMath::Max(MinSweptSegLenM, FMath::Abs(DeltaS));
        const int32 NumSub = bTeleport ? 1 : FMath::Clamp(
            FMath::CeilToInt(SegLenM / (SweptSubstepBinFraction * BinLenM)), 1, MaxSweptSubsteps);
        const float LonWeight = FMath::Clamp(
            static_cast<float>((SegLenM / double(NumSub)) / BinLenM), MinLonWeight, MaxLonWeight);

        const double CorridorHalfM = FMath::Max(MinHalfWidthM, Pass.HalfWidthM) + LateralMarginM;
        const double LatBinWidthM = (2.0 * CorridorHalfM) / double(NumLateral - 1);
        const double FootprintHalfM = FMath::Max(MinFootprintHalfWidthM, 0.5 * Pass.TireWidthM + FootprintSprayMarginM);
        const int32 LatRadiusBins = FMath::Clamp(
            FMath::CeilToInt(FootprintHalfM / FMath::Max(MinLatBinWidthM, LatBinWidthM)),
            MinLatRadiusBins, MaxLatRadiusBins);

        const float SpeedFactor = FMath::Clamp(
            static_cast<float>(Pass.SpeedMps / RefTireSpeedMps), MinSpeedFactor, MaxSpeedFactor);
        const float LoadFactor = FMath::Clamp(
            static_cast<float>(Pass.LoadN / RefTireLoadN), MinLoadFactor, MaxLoadFactor);
        const float TreadBoost = 1.0f + TreadVoidBoostGain * FMath::Clamp(Pass.VoidFraction, 0.0f, MaxTreadVoidFraction)
            * FMath::Clamp(Pass.TreadDepthMm / RefWetTreadDepthMm, 0.0f, MaxTreadDepthFactor);
        const float ThermalFactor = FMath::Clamp(
            static_cast<float>((Pass.TreadTempC - double(Env.WaterTempC)) / RefThermalDeltaC),
            MinThermalFactor, MaxThermalFactor);

        for (int32 Step = 0; Step < NumSub; ++Step)
        {
            const double T = (NumSub == 1) ? 1.0 : ((double(Step) + 0.5) / double(NumSub));
            const double StM = bTeleport ? Pass.CurStationM : (Pass.PrevStationM + DeltaS * T);
            const double LatM = bTeleport ? Pass.CurLateralM : FMath::Lerp(Pass.PrevLateralM, Pass.CurLateralM, T);

            double U = 0.0, V = 0.5;
            ComputeFrenetUV(StM, TrackLengthM, LatM, Pass.HalfWidthM, U, V);
            const int32 SBin = static_cast<int32>(FMath::FloorToDouble(U * double(NumStations))) & StationMask;
            const double LatF = V * double(NumLateral - 1);
            const int32 LCenter = FMath::Clamp(FMath::RoundToInt(LatF), 0, NumLateral - 1);
            const int32 RowOffset = SBin * NumLateral;

            for (int32 DL = -LatRadiusBins; DL <= LatRadiusBins; ++DL)
            {
                const int32 L = LCenter + DL;
                if (L < 0 || L >= NumLateral)
                {
                    continue;
                }
                const double BinLatM = (2.0 * (double(L) / double(NumLateral - 1)) - 1.0) * CorridorHalfM;
                const double DistLatM = FMath::Abs(BinLatM - LatM);
                if (DistLatM > FootprintHalfM + 0.5 * LatBinWidthM)
                {
                    continue;
                }
                const float KernelW = static_cast<float>(
                    FMath::Exp(-0.5 * FMath::Square(DistLatM / FMath::Max(MinKernelSigmaM, FootprintSigmaRatio * FootprintHalfM))));
                if (KernelW < MinKernelWeightCutoff)
                {
                    continue;
                }

                const int32 Idx = RowOffset + L;
                const float CurDepth = WaterDepthMm[Idx];

                // 1. Mass-conserving water evacuation: ~12% permanent spray loss + ~20% lateral splash push.
                if (CurDepth > MoistureActiveThreshold)
                {
                    const float EvacFrac = FMath::Clamp(
                        TireTotalEvacFraction * SpeedFactor * FMath::Sqrt(LoadFactor) * TreadBoost * KernelW * LonWeight,
                        0.0f, MaxEvacFracPerSubstep);
                    const float EvacMm = CurDepth * EvacFrac;
                    WaterDepthMm[Idx] = FMath::Max(0.0f, CurDepth - EvacMm);

                    const float PushEach = HalfSplitFactor * LateralPushRatio * EvacMm;
                    const int32 PushOffset = LatRadiusBins + 1;
                    const int32 LeftBin = FMath::Max(0, L - PushOffset);
                    const int32 RightBin = FMath::Min(NumLateral - 1, L + PushOffset);
                    if (LeftBin != L)
                    {
                        WaterDepthMm[RowOffset + LeftBin] =
                            FMath::Min(MaxWaterDepthMm, WaterDepthMm[RowOffset + LeftBin] + PushEach);
                    }
                    if (RightBin != L)
                    {
                        WaterDepthMm[RowOffset + RightBin] =
                            FMath::Min(MaxWaterDepthMm, WaterDepthMm[RowOffset + RightBin] + PushEach);
                    }
                    (void)SprayLossRatio;
                }

                // 2. Warm tire capillary film drying & racing-groove dry-line carving.
                const float ThinFilmGate = 1.0f - FMath::Clamp(
                    WaterDepthMm[Idx] / ThinFilmGateDepthMm, 0.0f, ThinFilmGateMaxSuppress);
                const float WetDryDelta = TireCapillaryDryRate * SpeedFactor * ThermalFactor * ThinFilmGate * KernelW * LonWeight;
                MicroWetness[Idx] = FMath::Max(0.0f, MicroWetness[Idx] - WetDryDelta);

                const float DryCarveDelta = TireDryLineCarveRate * SpeedFactor * ThinFilmGate * KernelW * LonWeight;
                DryLineClear[Idx] = FMath::Clamp(DryLineClear[Idx] + DryCarveDelta, 0.0f, 1.0f);
            }
        }
    }
}

void FTourTrackWetnessSim::StepFixed20Hz(
    const FWeatherEnvState& Env,
    TArrayView<const FWheelTrackPass> WheelPasses)
{
    StepFixed20HzImpl</*bUseFastCbrt=*/true>(Env, WheelPasses, /*bParallel=*/true);
}

void FTourTrackWetnessSim::StepFixed20HzSerialReference(
    const FWeatherEnvState& Env,
    TArrayView<const FWheelTrackPass> WheelPasses)
{
    StepFixed20HzImpl</*bUseFastCbrt=*/false>(Env, WheelPasses, /*bParallel=*/false);
}

template <bool bUseFastCbrt>
FTourTrackWetnessSim::FPdeStepResult FTourTrackWetnessSim::ExecutePdeStepIntoSnapshot(
    const FWeatherEnvState& Env,
    TArrayView<const FWheelTrackPass> WheelPasses,
    FColor* RESTRICT DstPacked,
    bool bParallel)
{
    using namespace WetnessSimConstants;
    constexpr float Dt = FixedStepS;
    const float RainMmPerS = FMath::Max(0.0f, Env.RainRateMmPerHr) / SecondsPerHour;

    // Penman-Dalton evaporation model (mm/s on open unshaded asphalt).
    const float Vpd = FMath::Clamp(1.0f - Env.RelativeHumidity, MinVpd, MaxVpd);
    const float TempFactor = FMath::Clamp((Env.DryTrackTempC - EvapBaseTempC) / EvapTempSpanC, MinEvapTempFactor, MaxEvapTempFactor);
    const float WindFactor = EvapWindBase + EvapWindSlopePerMps * FMath::Clamp(Env.WindSpeedMps, 0.0f, MaxEvapWindSpeedMps);
    const float SolarFactor = EvapSolarBase + EvapSolarGain * FMath::Clamp(Env.SolarIrradiance, 0.0f, 1.0f);
    const float RainEvapSuppression = (Env.RainRateMmPerHr > ActiveRainEvapThresholdMmPerHr) ? ActiveRainEvapSuppression : 1.0f;
    const float BaseEvapMmPerS = BaseEvapCoeffMmPerS * Vpd * TempFactor * WindFactor * SolarFactor * RainEvapSuppression;

    // 1. Apply deterministic swept-segment tire water evacuation & dry-line carving first.
    if (!WheelPasses.IsEmpty())
    {
        ApplySweptTirePasses(Env, WheelPasses);
    }

    float* RESTRICT DepthPtr = WaterDepthMm.GetData();
    float* RESTRICT WetPtr = MicroWetness.GetData();
    float* RESTRICT DryPtr = DryLineClear.GetData();
    const float* RESTRICT DrainPtr = StaticDrainRate.GetData();
    const float* RESTRICT BasinPtr = StaticBasinMm.GetData();
    const float* RESTRICT RainExpPtr = StaticRainExp.GetData();
    const float* RESTRICT CanopyPtr = StaticCanopyEvap.GetData();
    const float* RESTRICT DownslopePtr = StaticDownslopeR.GetData();
    const float* RESTRICT FlowPtr = StaticFlowBias.GetData();

    // 2. Partition all 2048 independent station rows into WetnessPdeChunkCount (8) chunks of 256 rows,
    //    solving Step 2a (source/sink) + Step 2b (conservative lateral diffusion) + RGBA8 packing
    //    in parallel with zero cross-row dependencies and stack-local accumulators.
    FPdeChunkAccum ChunkAccs[WetnessPdeChunkCount];
    auto SolveChunk = [&](int32 ChunkIdx)
    {
        const int32 StartS = ChunkIdx * WetnessPdeRowsPerChunk;
        const int32 EndS = StartS + WetnessPdeRowsPerChunk;
        float RowFlux[NumLateral - 1];
        double LocalSumWet = 0.0;
        double LocalSumDepth = 0.0;
        float LocalPeakDepth = 0.0f;
        float LocalPeakWet = 0.0f;

        for (int32 S = StartS; S < EndS; ++S)
        {
            const int32 RowOffset = S * NumLateral;

            // 2a. Per-cell source/sink terms (rain inflow, Manning drainage above BasinMm, evaporation).
            for (int32 L = 0; L < NumLateral; ++L)
            {
                const int32 Idx = RowOffset + L;
                const float DrainRate = DrainPtr[Idx];
                const float BasinMm = BasinPtr[Idx];
                const float RainExp = RainExpPtr[Idx];
                const float CanopyEvap = CanopyPtr[Idx];

                float H = DepthPtr[Idx];
                float W = WetPtr[Idx];
                float C = DryPtr[Idx];

                // Hydraulic catchment convergence concentrates runoff into FIA low-lying basins.
                const float CatchmentScale = 1.0f + CatchmentBasinGainPerMm * BasinMm;
                const float InflowMm = RainExp * RainMmPerS * CatchmentScale * Dt;

                // Manning sheet-flow drainage above BasinMm + gentle sub-basin micro-drainage.
                float DrainMm = SubBasinMicroDrainRatePerS * DrainRate * H * Dt;
                const float ExcessMm = H - BasinMm;
                if (ExcessMm > 0.0f)
                {
                    float Excess53 = 0.0f;
                    if constexpr (bUseFastCbrt)
                    {
                        Excess53 = std::cbrtf(ExcessMm * ExcessMm) * ExcessMm;
                    }
                    else
                    {
                        Excess53 = ExcessMm * FMath::Pow(ExcessMm, ManningExcessExponent);
                    }
                    DrainMm += ManningSheetDrainCoeff * DrainRate * Excess53 * Dt;
                }
                DrainMm = FMath::Min(H, DrainMm);

                // Penman-Dalton surface evaporation modulated by tree canopy shade.
                const float LocalEvapMm = BaseEvapMmPerS * CanopyEvap * Dt;

                H = FMath::Clamp(H + InflowMm - DrainMm - LocalEvapMm, 0.0f, MaxWaterDepthMm);

                // Couple capillary micro-wetness with rain, standing water, and evaporation.
                if (InflowMm > MinInflowForWetCouplingMm)
                {
                    W += (1.0f - W) * FMath::Clamp(InflowMm * InflowMicroWetGainPerMm, 0.0f, MaxInflowMicroWetStep);
                    C = FMath::Max(0.0f, C - InflowMm * InflowDryLineErodePerMm);
                }
                if (H > StandingFilmWetThresholdMm)
                {
                    const float TargetW = FMath::Clamp(FilmTargetWetBase + H / FilmTargetWetScaleMm, 0.0f, 1.0f);
                    if (W < TargetW)
                    {
                        W = FMath::Lerp(W, TargetW, FMath::Clamp(Dt * FilmWetRelaxRatePerS, 0.0f, 1.0f));
                    }
                }
                else
                {
                    // Car-warmed dry groove (C > 0) evaporates residual capillary moisture faster.
                    const float MicroEvap = BaseEvapMmPerS * CanopyEvap * (MicroEvapBaseMult + MicroEvapDryLineBoost * C) * Dt;
                    W = FMath::Max(0.0f, W - MicroEvap);
                }

                if (H > DeepWaterDryLineResetMm)
                {
                    C *= FMath::Clamp(1.0f - (H - DeepWaterDryLineResetMm) * DeepWaterDryLineDecayPerMmS * Dt, 0.0f, 1.0f);
                }

                DepthPtr[Idx] = H;
                WetPtr[Idx] = FMath::Clamp(W, 0.0f, 1.0f);
                DryPtr[Idx] = FMath::Clamp(C, 0.0f, 1.0f);
            }

            // 2b. Conservative lateral gravity & leveling diffusion (zero-flux reflective ends).
            // Surface-tension mobility H/(H+0.6) prevents thin capillary films from creeping back
            // over a carved dry line while allowing deeper puddles to flow along corner camber.
            for (int32 L = 0; L < NumLateral - 1; ++L)
            {
                const int32 I0 = RowOffset + L;
                const int32 I1 = I0 + 1;
                const float H0 = DepthPtr[I0];
                const float H1 = DepthPtr[I1];
                const float HAvg = HalfSplitFactor * (H0 + H1);
                const float Mobility = (HAvg > MoistureActiveThreshold)
                    ? (HAvg / (HAvg + LateralSurfaceTensionDepthMm)) : 0.0f;
                const float DownR = HalfSplitFactor * (DownslopePtr[I0] + DownslopePtr[I1]);

                float Flux = Mobility * (LateralLevelingDiffCoeff * (H0 - H1) + LateralGravityAdvectCoeff * DownR * HAvg);
                if (Flux > 0.0f)
                {
                    Flux = FMath::Min(Flux, MaxLateralFluxFraction * H0);
                }
                else
                {
                    Flux = FMath::Max(Flux, -MaxLateralFluxFraction * H1);
                }
                RowFlux[L] = Flux;
            }
            for (int32 L = 0; L < NumLateral - 1; ++L)
            {
                const int32 I0 = RowOffset + L;
                const int32 I1 = I0 + 1;
                const float Flux = RowFlux[L];
                DepthPtr[I0] = FMath::Clamp(DepthPtr[I0] - Flux, 0.0f, MaxWaterDepthMm);
                DepthPtr[I1] = FMath::Clamp(DepthPtr[I1] + Flux, 0.0f, MaxWaterDepthMm);
            }

            // 2c. Fused row statistics & RGBA8 snapshot quantization while row is hot in L1d.
            for (int32 L = 0; L < NumLateral; ++L)
            {
                const int32 Idx = RowOffset + L;
                const float H = DepthPtr[Idx];
                const float W = WetPtr[Idx];
                const float C = DryPtr[Idx];
                LocalSumDepth += double(H);
                LocalSumWet += double(W);
                LocalPeakDepth = FMath::Max(LocalPeakDepth, H);
                LocalPeakWet = FMath::Max(LocalPeakWet, W);

                const float FlowChannel = FlowChannelBasinWeight * (BasinPtr[Idx] * InvMaxDepthMm)
                    + FlowChannelSlopeWeight * FlowPtr[Idx];
                DstPacked[Idx] = FColor(
                    QuantizeUnitToU8(W),
                    QuantizeDepthMmToU8(H),
                    QuantizeUnitToU8(C),
                    QuantizeUnitToU8(FlowChannel));
            }
        }

        ChunkAccs[ChunkIdx].SumWet = LocalSumWet;
        ChunkAccs[ChunkIdx].SumDepth = LocalSumDepth;
        ChunkAccs[ChunkIdx].PeakDepth = LocalPeakDepth;
        ChunkAccs[ChunkIdx].PeakWet = LocalPeakWet;
    };

    if (bParallel)
    {
        ParallelFor(WetnessPdeChunkCount, SolveChunk);
    }
    else
    {
        for (int32 ChunkIdx = 0; ChunkIdx < WetnessPdeChunkCount; ++ChunkIdx)
        {
            SolveChunk(ChunkIdx);
        }
    }

    // 3. Deterministic fixed-order reduction across chunks 0..7 (100% deterministic across runs).
    double SumWet = 0.0;
    double SumDepth = 0.0;
    float PeakDepth = 0.0f;
    float PeakWet = 0.0f;
    for (int32 ChunkIdx = 0; ChunkIdx < WetnessPdeChunkCount; ++ChunkIdx)
    {
        SumWet += ChunkAccs[ChunkIdx].SumWet;
        SumDepth += ChunkAccs[ChunkIdx].SumDepth;
        PeakDepth = FMath::Max(PeakDepth, ChunkAccs[ChunkIdx].PeakDepth);
        PeakWet = FMath::Max(PeakWet, ChunkAccs[ChunkIdx].PeakWet);
    }

    FPdeStepResult Res;
    Res.MeanWet = static_cast<float>(SumWet / double(GridTexelCount));
    Res.MeanDepth = static_cast<float>(SumDepth / double(GridTexelCount));
    Res.PeakDepth = PeakDepth;
    Res.bHasMoisture = (PeakDepth > MoistureActiveThreshold || PeakWet > MoistureActiveThreshold);
    Res.ResolvedEnv = Env;
    Res.ResolvedEnv.bWetActive = (Res.bHasMoisture || Env.RainRateMmPerHr > DryFastPathRainThresholdMmPerHr || Env.bWetActive != 0) ? 1u : 0u;
    if (Res.ResolvedEnv.bWetActive == 0 && !Res.bHasMoisture)
    {
        FMemory::Memzero(DstPacked, GridByteCount);
    }
    return Res;
}

template <bool bUseFastCbrt>
void FTourTrackWetnessSim::StepFixed20HzImpl(
    const FWeatherEnvState& Env,
    TArrayView<const FWheelTrackPass> WheelPasses,
    bool bParallel)
{
    using namespace WetnessSimConstants;
    FlushAsyncStep();
    if (!bInitialized)
    {
        return;
    }

    // Strict zero-cost dry guard.
    if (Env.bWetActive == 0 && Env.RainRateMmPerHr <= DryFastPathRainThresholdMmPerHr && !bHasAnyMoisture)
    {
        CurrentEnv = Env;
        CurrentEnv.bWetActive = 0;
        return;
    }

    // Acquire target snapshot buffer up-front so RGBA8 packing fuses into the 8-chunk PDE sweep
    // while each 64-texel row stays hot in L1d cache.
    TSharedPtr<FTourWetnessSnapshot> Target = AcquireSnapshotSlot();
    const FPdeStepResult Res = ExecutePdeStepIntoSnapshot<bUseFastCbrt>(
        Env,
        WheelPasses,
        Target->PackedRGBA8.GetData(),
        bParallel);

    MeanSurfaceWetness = Res.MeanWet;
    MeanWaterDepthMm = Res.MeanDepth;
    PeakWaterDepthMm = Res.PeakDepth;
    bHasAnyMoisture = Res.bHasMoisture;
    CurrentEnv = Res.ResolvedEnv;
    CommitSnapshot(Target, CurrentEnv, /*bUploadTexture=*/CurrentEnv.bWetActive != 0, bParallel);
}

TSharedPtr<FTourWetnessSnapshot> FTourTrackWetnessSim::AcquireSnapshotSlot()
{
    // Pick an unshared pool buffer for zero steady-state allocations; allocate fresh if all pinned.
    for (int32 Try = 0; Try < SnapshotPoolSize; ++Try)
    {
        const int32 Slot = (NextPoolSlot + Try) % SnapshotPoolSize;
        if (SnapshotPool[Slot].IsValid() && SnapshotPool[Slot].IsUnique())
        {
            NextPoolSlot = (Slot + 1) % SnapshotPoolSize;
            return SnapshotPool[Slot];
        }
    }

    TSharedPtr<FTourWetnessSnapshot> Fresh = MakeShared<FTourWetnessSnapshot>();
    Fresh->PackedRGBA8.SetNumUninitialized(GridTexelCount);
    return Fresh;
}

void FTourTrackWetnessSim::CommitSnapshot(
    const TSharedPtr<FTourWetnessSnapshot>& Target,
    const FWeatherEnvState& Env,
    bool bUploadTexture,
    bool bParallelTranspose)
{
    ++Generation;
    Target->Generation = Generation;
    Target->TrackLengthM = TrackLengthM;
    Target->Env = Env;
    Target->StaticField = StaticField;

    ActiveSnapshot = Target;

    if (bUploadTexture && Env.bWetActive != 0 && Generation != LastUploadedGeneration)
    {
        UploadSnapshotToGpuTexture(*Target, bParallelTranspose);
        LastUploadedGeneration = Generation;
    }
}

void FTourTrackWetnessSim::PublishSnapshot(const FWeatherEnvState& Env, bool bUploadTexture)
{
    using namespace WetnessSimConstants;
    TSharedPtr<FTourWetnessSnapshot> Target = AcquireSnapshotSlot();
    FColor* RESTRICT Dst = Target->PackedRGBA8.GetData();

    if (Env.bWetActive == 0 && !bHasAnyMoisture)
    {
        FMemory::Memzero(Dst, GridByteCount);
    }
    else
    {
        const float* RESTRICT WetPtr = MicroWetness.GetData();
        const float* RESTRICT DepthPtr = WaterDepthMm.GetData();
        const float* RESTRICT DryPtr = DryLineClear.GetData();
        const float* RESTRICT BasinPtr = StaticBasinMm.GetData();
        const float* RESTRICT FlowPtr = StaticFlowBias.GetData();

        for (int32 Idx = 0; Idx < GridTexelCount; ++Idx)
        {
            const float FlowChannel = FlowChannelBasinWeight * (BasinPtr[Idx] * InvMaxDepthMm)
                + FlowChannelSlopeWeight * FlowPtr[Idx];
            Dst[Idx] = FColor(
                QuantizeUnitToU8(WetPtr[Idx]),
                QuantizeDepthMmToU8(DepthPtr[Idx]),
                QuantizeUnitToU8(DryPtr[Idx]),
                QuantizeUnitToU8(FlowChannel));
        }
    }

    CommitSnapshot(Target, Env, bUploadTexture, /*bParallelTranspose=*/true);
}

void FTourTrackWetnessSim::TransposeSnapshotTiled(
    const FColor* RESTRICT SrcRowMajor,
    FColor* RESTRICT DstColMajor,
    bool bParallel)
{
    using namespace WetnessSimConstants;
    check(SrcRowMajor != nullptr && DstColMajor != nullptr);

    auto TransposeChunk = [SrcRowMajor, DstColMajor](int32 ChunkIdx)
    {
        // 16x16 FColor stack tile = 1024 B (16 x 64 B cache lines): eliminates 8 KB power-of-two
        // L1d stride conflict misses when transposing 2048x64 row-major into 64x2048 column-major.
        alignas(UploadCacheLineAlignBytes) FColor Tile[UploadTransposeTileDim][UploadTransposeTileDim];

        const int32 StartS = ChunkIdx * WetnessPdeRowsPerChunk;
        const int32 EndS = StartS + WetnessPdeRowsPerChunk;

        for (int32 TileS = StartS; TileS < EndS; TileS += UploadTransposeTileDim)
        {
            for (int32 TileL = 0; TileL < NumLateral; TileL += UploadTransposeTileDim)
            {
                for (int32 LocalS = 0; LocalS < UploadTransposeTileDim; ++LocalS)
                {
                    const FColor* RESTRICT SrcRow = SrcRowMajor + (TileS + LocalS) * NumLateral + TileL;
                    for (int32 LocalL = 0; LocalL < UploadTransposeTileDim; ++LocalL)
                    {
                        Tile[LocalL][LocalS] = SrcRow[LocalL];
                    }
                }

                for (int32 LocalL = 0; LocalL < UploadTransposeTileDim; ++LocalL)
                {
                    FColor* RESTRICT DstRow = DstColMajor + (TileL + LocalL) * NumStations + TileS;
                    FMemory::Memcpy(DstRow, Tile[LocalL], sizeof(FColor) * UploadTransposeTileDim);
                }
            }
        }
    };

    if (bParallel)
    {
        ParallelFor(WetnessPdeChunkCount, TransposeChunk);
    }
    else
    {
        for (int32 ChunkIdx = 0; ChunkIdx < WetnessPdeChunkCount; ++ChunkIdx)
        {
            TransposeChunk(ChunkIdx);
        }
    }
}

TSharedPtr<FTourTrackWetnessSim::FUploadRingSlot, ESPMode::ThreadSafe> FTourTrackWetnessSim::AcquireUploadRingSlot()
{
    if (!UploadRingPool[0].IsValid())
    {
        InitializeUploadRingPool();
    }

    // Acquire a free preallocated 512 KB ring slot (0 steady-state heap allocations at 20 Hz).
    for (int32 Try = 0; Try < UploadRingSlotCount; ++Try)
    {
        const int32 SlotIdx = (NextUploadRingSlot + Try) % UploadRingSlotCount;
        const TSharedPtr<FUploadRingSlot, ESPMode::ThreadSafe>& Candidate = UploadRingPool[SlotIdx];
        if (Candidate.IsValid() && !Candidate->bInFlightOnRenderThread.load(std::memory_order_acquire))
        {
            NextUploadRingSlot = (SlotIdx + 1) % UploadRingSlotCount;
            return Candidate;
        }
    }

    // Defensive fallback only if all 3 RT slots are still in flight simultaneously.
    TSharedPtr<FUploadRingSlot, ESPMode::ThreadSafe> Fallback = MakeShared<FUploadRingSlot, ESPMode::ThreadSafe>();
    Fallback->TransposedPixels.SetNumUninitialized(GridTexelCount);
    Fallback->Region = FUpdateTextureRegion2D(0, 0, 0, 0, NumStations, NumLateral);
    ++UploadRingOverflowAllocCount;
    return Fallback;
}

void FTourTrackWetnessSim::SubmitTransposedSlotToGpuTexture(
    const TSharedPtr<FUploadRingSlot, ESPMode::ThreadSafe>& SelectedSlot,
    const FWeatherEnvState& Env)
{
    using namespace WetnessSimConstants;
    if (!IsInGameThread() || Env.bWetActive == 0 || !SelectedSlot.IsValid())
    {
        return;
    }

    UTexture2D* Tex = WetnessTexture.Get();
    if (!Tex)
    {
        return;
    }

    ++GpuUploadCount;
    GpuUploadBytes += uint64(GridByteCount);
    LastUploadedRingSlot = SelectedSlot;

    if (!FApp::CanEverRender() || Tex->GetResource() == nullptr)
    {
        return;
    }

    SelectedSlot->bInFlightOnRenderThread.store(true, std::memory_order_release);
    TSharedPtr<FUploadRingSlot, ESPMode::ThreadSafe> SlotKeepAlive = SelectedSlot;
    Tex->UpdateTextureRegions(
        0,
        1,
        &SelectedSlot->Region,
        static_cast<uint32>(NumStations * sizeof(FColor)),
        static_cast<uint32>(sizeof(FColor)),
        reinterpret_cast<uint8*>(SelectedSlot->TransposedPixels.GetData()),
        [SlotKeepAlive](uint8* /*SrcData*/, const FUpdateTextureRegion2D* /*Regions*/)
        {
            SlotKeepAlive->bInFlightOnRenderThread.store(false, std::memory_order_release);
        });
}

void FTourTrackWetnessSim::UploadSnapshotToGpuTexture(const FTourWetnessSnapshot& Snap, bool bParallelTranspose)
{
    using namespace WetnessSimConstants;
    if (!IsInGameThread() || Snap.Env.bWetActive == 0)
    {
        return;
    }

    UTexture2D* Tex = WetnessTexture.Get();
    if (!Tex)
    {
        return;
    }

    TSharedPtr<FUploadRingSlot, ESPMode::ThreadSafe> SelectedSlot = AcquireUploadRingSlot();

    // 16x16 L1 cache-tiled transpose from CPU [S * NumLateral + L] into GPU [L * NumStations + S].
    TransposeSnapshotTiled(Snap.PackedRGBA8.GetData(), SelectedSlot->TransposedPixels.GetData(), bParallelTranspose);
    SubmitTransposedSlotToGpuTexture(SelectedSlot, Snap.Env);
}

TArrayView<const FColor> FTourTrackWetnessSim::GetLastUploadedGpuBufferView() const
{
    if (LastUploadedRingSlot.IsValid())
    {
        return LastUploadedRingSlot->TransposedPixels;
    }
    return {};
}

double FTourTrackWetnessSim::GetTotalWaterVolumeMmCells() const
{
    double Sum = 0.0;
    for (float H : WaterDepthMm)
    {
        Sum += double(H);
    }
    return Sum;
}

FTrackWetnessFieldView FTourTrackWetnessSim::MakeAiView(double GlobalRainIntensity) const
{
    FTrackWetnessFieldView View;
    View.Snapshot = ActiveSnapshot.Get();
    View.DefaultHalfWidthM = NominalHalfWidthM;
    View.GlobalRainIntensity = GlobalRainIntensity;
    View.MeanTrackWetness = static_cast<double>(MeanSurfaceWetness);
    View.bWetActive = (ActiveSnapshot.IsValid() && ActiveSnapshot->IsWetActive());
    return View;
}
}
