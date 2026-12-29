#pragma once

#include "CoreMinimal.h"
#include "Containers/StaticArray.h"
#include "../Track/TourTrackWetnessTypes.h"
#include "../Vehicle/Physics/TourBrakePlanner.h"
#include "../Vehicle/Physics/TourWetPhysics.h"

// Pure-C++, zero-heap-allocation-per-tick POD types shared across the AI 3.0
// modular racecraft stack (Source/UnrealTour/AI/).
// Zero UObject / UWorld / AActor dependencies for deterministic headless testing.
namespace TourAI
{
    struct FTacticalCircuitGraph;

    // Shared physical & sentinel constants consolidated once across the AI stack (Item 355 RFC cleanup).
    struct FSharedPhysConst
    {
        double DefaultTrackHalfWidthM;
        double LargeDistM;
        double LargeTimeS;
        double LargeClearanceM;
        double LargeSpeedMps;
        double LargeScalar;
        double HugeCost;
        double MinSafeSpeedMps;
        double MinCornerSpeedMps;
        double MaxRoadSpeedMps;
        double DefaultRefSpeedMps;
        double DefaultCarHalfWidthM;
        double DefaultCarHalfLenM;
        double DefaultRearOverhangM;
        double SafeLatBoundFloorM;
        double DefaultSafeHalfWidthM;
        double DefaultBlendRateMps;
        double CurvStraightInvM;
        double CurvGentleInvM;
        double CurvCornerInvM;
        double CurvMidCornerInvM;
        double CurvTightInvM;
        double CurvHairpinInvM;
        double HardBrakeAccelMps2;
        double PeakBrakeClampMps2;
        double MaxAccelClampMps2;
        double Quarter;
        double ThreeQuarter;
        double AmbientTreadTempC;
        double DefaultLatAccelMps2;
        double DegToRad;
        double SmallEpsilon;
        double MildRatio;
        double ModerateRatio;
        double CurvMildInvM;
        double QuinticMaxCurvInvM;
    };

    inline constexpr FSharedPhysConst PhysConst = {
        .DefaultTrackHalfWidthM = 7.2,
        .LargeDistM             = 999.0,
        .LargeTimeS             = 99.0,
        .LargeClearanceM        = 99.0,
        .LargeSpeedMps          = 999.0,
        .LargeScalar            = 99.0,
        .HugeCost               = 1.e9,
        .MinSafeSpeedMps        = 5.0,
        .MinCornerSpeedMps      = 8.0,
        .MaxRoadSpeedMps        = 120.0,
        .DefaultRefSpeedMps     = 50.0,
        .DefaultCarHalfWidthM   = 1.0,
        .DefaultCarHalfLenM     = 2.3,
        .DefaultRearOverhangM   = 2.1,
        .SafeLatBoundFloorM     = 1.5,
        .DefaultSafeHalfWidthM  = 4.5,
        .DefaultBlendRateMps    = 1.8,
        .CurvStraightInvM       = 0.0022,
        .CurvGentleInvM         = 0.0035,
        .CurvCornerInvM         = 0.0045,
        .CurvMidCornerInvM      = 0.0055,
        .CurvTightInvM          = 0.0120,
        .CurvHairpinInvM        = 0.0150,
        .HardBrakeAccelMps2     = -1.2,
        .PeakBrakeClampMps2     = -16.0,
        .MaxAccelClampMps2      = 10.0,
        .Quarter                = 0.25,
        .ThreeQuarter           = 0.75,
        .AmbientTreadTempC      = 85.0,
        .DefaultLatAccelMps2    = 16.0,
        .DegToRad               = UE_DOUBLE_PI / 180.0,
        .SmallEpsilon           = 0.05,
        .MildRatio              = 0.35,
        .ModerateRatio          = 0.40,
        .CurvMildInvM           = 0.0028,
        .QuinticMaxCurvInvM     = 0.020
    };

    // Fixed capacities guaranteeing 0 heap allocations per tick for 8-16 car grids.
    inline constexpr int32 MaxTrackedNeighbors = 12;
    inline constexpr int32 PredHorizonSteps = 14;         // 14 * 0.25 s = 3.50 s horizon
    inline constexpr double PredStepDtS = 0.25;
    inline constexpr int32 NumCorridorSlices = 8;         // {0.0, 0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0} s
    inline constexpr int32 MaxCorridorIntervals = 4;
    inline constexpr int32 MaxDisplacedArcSamples = 31;   // 31-sample fixed stack array (0 heap alloc, adaptive lookahead stride)
    inline constexpr double AdaptiveBrakeLookaheadScale = 1.35;
    inline constexpr double AdaptiveBrakeLookaheadMinM = 180.0;
    inline constexpr double AdaptiveBrakeLookaheadMaxM = 380.0;
    inline constexpr int32 TacticalHorizonCorners = 3;    // 2-3 consecutive corners (350-650 m horizon)
    inline constexpr int32 MaxYellowFlagObstacles = 4;    // Up to 4 closest stationary/slow obstacles in 240 m scan window
    inline constexpr double YellowFlagScanWindowM = 240.0;// m: P0-05 long-range stationary/slow obstacle scan window

    // Generic kinematic braking lookahead horizon D_look(v) = clamp(1.35 * v^2 / (2 * a_brk_eff), 180, 380) m.
    // Auto-scales across 290+ kph GT3 tow braking and 350+ kph hypercars without any track special cases.
    inline double ComputeAdaptiveBrakeLookaheadM(double SpeedMps, double EffectiveBrakeDecelMps2)
    {
        const double V = FMath::Max(0.0, SpeedMps);
        const double SafeDecel = FMath::Max(5.0, EffectiveBrakeDecelMps2);
        return FMath::Clamp(
            AdaptiveBrakeLookaheadScale * (V * V) / (2.0 * SafeDecel),
            AdaptiveBrakeLookaheadMinM,
            AdaptiveBrakeLookaheadMaxM);
    }

    // Topology-anchored Lap 1 first-corner funnel exit distance (Corners[0].ExitStationM + ExitMarginM,
    // advancing through an immediate opposite-sign tight T1->T2 chicane complex when present).
    // Implemented in TourAICircuitTopology.cpp; returns FallbackM when topology is unavailable.
    double ComputeLap1FirstCornerFunnelEndM(
        const FTacticalCircuitGraph* Topo,
        double ExitMarginM = 85.0,
        double FallbackM = 560.0);

    // Realistic FIA GT3 aerodynamic wake envelope (Item 327 / AI 4.1 Wave 2 calibration).
    // Strictly 0.0 draft beyond 95.0 m; C^1 cosine taper across [78.0, 95.0] m;
    // asymmetric front-splitter-biased dirty-air downforce washout (-14% F / -6% R).
    inline constexpr double Gt3DraftMaxRangeM = 95.0;
    inline constexpr double Gt3DraftTaperStartM = 78.0;
    inline constexpr double Gt3DraftDecayM = 38.0;
    inline constexpr double Gt3DraftMinSpeedMps = 15.0;
    inline constexpr double Gt3WakeLateralCapM = 3.2;
    inline constexpr double Gt3DraftFrontDownforceLoss = 0.14;
    inline constexpr double Gt3DraftRearDownforceLoss = 0.06;
    // FrontBalance=0.39 -> 0.39*0.14 + 0.61*0.06 = 0.0912 (~9.12% net downforce washout).
    inline constexpr double Gt3DraftNetDownforceLoss = 0.0912;

    // Shared pure inline math helpers (Unity-build hygienic: no duplicate anonymous-namespace symbols).
    inline double WrapStationPositiveM(double StationM, double TrackLengthM)
    {
        if (TrackLengthM <= 1.e-6) return StationM;
        const double Mod = FMath::Fmod(StationM, TrackLengthM);
        return Mod < 0.0 ? (Mod + TrackLengthM) : Mod;
    }

    inline double WrapStationForwardM(double FromM, double ToM, double TrackLengthM)
    {
        if (TrackLengthM <= 1.e-6) return FMath::Max(0.0, ToM - FromM);
        const double A = WrapStationPositiveM(FromM, TrackLengthM);
        const double B = WrapStationPositiveM(ToM, TrackLengthM);
        double Delta = B - A;
        if (Delta < 0.0) Delta += TrackLengthM;
        return Delta;
    }

    inline double SmoothStepRange(double Edge0, double Edge1, double X)
    {
        if (FMath::IsNearlyEqual(Edge0, Edge1, 1.e-9))
            return (X >= Edge1) ? 1.0 : 0.0;
        const double T = FMath::Clamp((X - Edge0) / (Edge1 - Edge0), 0.0, 1.0);
        return T * T * (3.0 - 2.0 * T);
    }

    // Top-level mutually exclusive AI driver mode (AI 4.3 Wave 2 RFC §2 / §3.3).
    enum class EAIDriverMode : uint8
    {
        Racing = 0,
        BlueFlagYield = 1,
        CooldownCruise = 2,
        TrackRecovery = 3
    };

    // Named SI physical constants for P1-02 Blue Flag Lapping & P1-03 Qualifying Etiquette.
    struct FBlueFlagConfig
    {
        double LappedProgressRatio;
        double ApproachTriggerDistM;
        double QualiApproachTriggerM;
        double ClearAheadDistM;
        double YieldOffLineMinM;
        double YieldOffLineNominalM;
        double YieldSpeedScale;
        double YieldBlendRateMps;
        double NonApexCurvLimitInvM;
    };

    namespace BlueFlagCal
    {
        inline constexpr FBlueFlagConfig Cfg = {
            .LappedProgressRatio   = 0.85,
            .ApproachTriggerDistM  = 45.0,
            .QualiApproachTriggerM = 60.0,
            .ClearAheadDistM       = 8.0,
            .YieldOffLineMinM      = 2.5,
            .YieldOffLineNominalM  = 3.0,
            .YieldSpeedScale       = 0.92,
            .YieldBlendRateMps     = 2.20,
            .NonApexCurvLimitInvM  = 0.012
        };
        inline constexpr double QualiStaggerReleaseS    = 4.0;  // s: P1-03 Qualifying 1-AI staggered release delay
        inline constexpr double QualiStaggerGapM        = 120.0;// m: P1-03 Qualifying 1-AI release clearance threshold
    }

    // Wave 2B Single-Source-of-Truth Wet Grip & NASA TN D-2056 Hydroplaning Helpers.
    // Replaces the legacy duplicate HydroplaningCal curve with direct calls to Wave 0
    // TourWetPhysics::ComputeHydroplaneGripScale (< 1e-6 parity vs 960 Hz Chaos Physics).
    struct FWheelTrackWetGripSample
    {
        double MuEffL          = 1.0; // Left wheel track mu ratio relative to plan baseline (incl. rubber + hydro)
        double MuEffR          = 1.0; // Right wheel track mu ratio relative to plan baseline (incl. rubber + hydro)
        double MuEffMean       = 1.0; // Mean L/R mu ratio relative to plan baseline
        double MuEffMin        = 1.0; // Limiting wheel track mu ratio (min(L, R))
        double HydroScaleL     = 1.0; // Left wheel NASA TN D-2056 hydroplane grip scale [0.18..1.0]
        double HydroScaleR     = 1.0; // Right wheel NASA TN D-2056 hydroplane grip scale [0.18..1.0]
        double HydroScaleMean  = 1.0; // Mean L/R hydroplane grip scale
        double HydroScaleMin   = 1.0; // Limiting hydroplane grip scale
        double WaterDepthMmL   = 0.0; // mm, left wheel standing/film water depth
        double WaterDepthMmR   = 0.0; // mm, right wheel standing/film water depth
        double MaxWaterDepthMm = 0.0; // mm, max(L, R) water depth
        double WetnessL        = 0.0; // [0..1] left wheel surface wetness
        double WetnessR        = 0.0; // [0..1] right wheel surface wetness
        double MeanWetness     = 0.0; // [0..1] mean surface wetness
        double DryLineMean     = 0.0; // [0..1] mean dynamic dry-line clearance
        double SplitMuDelta    = 0.0; // Signed MuEffL - MuEffR (+ = left grips more than right)
        double AbsSplitMu      = 0.0; // |MuEffL - MuEffR|
        double WaterDragTotalN = 0.0; // N, 4-wheel hydrodynamic bow-wave drag estimate
        bool   bAnyPuddle      = false;
    };

    namespace WetGripCal
    {
        // [Calibrated] Legacy scalar-only standing-water proxy depth (mm) used ONLY when
        // -TourBrakeMode=wet runs without a 2048x64 FTourWetnessSnapshot (matches TourBrakeSurface).
        inline constexpr double LegacyStandingWaterProxyMm = 3.2;
        // [Physical] Asymmetric driver wetness perception filter time constants (s):
        // fast recognition when track gets wetter (1.2 s), cautious verification when drying (2.8 s).
        inline constexpr double PerceptionTauWetS          = 1.2;
        inline constexpr double PerceptionTauDryS          = 2.8;
        // [Physical] Wet tire (Pirelli WHB) thermal flash onset (C) vs Dry Slick (132 C).
        inline constexpr double WetCompoundFlashOnsetC     = 92.0;
        // [Physical] Slip-angle envelope wet sqrt(mu_eff / mu_dry) lower clamp (0.68 = ~4.7 deg on slicks).
        inline constexpr double WetSlipEnvelopeMinScale    = 0.68;
        // [Tuned] Split-mu braking countersteer feedforward onset & gain.
        inline constexpr double SplitMuOnsetDelta          = 0.08;
        inline constexpr double SplitMuCountersteerGainRad = 0.14;
        inline constexpr double SplitMuMaxSteerRad         = 0.06;
        // [Tuned] Lattice split-mu penalty weight & wet painted-line edge margin widening (m).
        inline constexpr double LatticeSplitMuPenaltyWeight = 0.35;
        inline constexpr double WetEdgeMarginDryM           = 0.22;
        inline constexpr double WetEdgeMarginFullWetM       = 0.68;
        // [Physical] Heavy-spray wake racecraft headway & peek-out-of-spray constants.
        inline constexpr double SprayWetOnset              = 0.15;
        inline constexpr double SprayWetFull               = 0.85;
        inline constexpr double SpraySpeedOnsetMps         = 20.0;
        inline constexpr double SpraySpeedFullMps          = 65.0;
        inline constexpr double SprayHeadwayAddMinS        = 0.10;
        inline constexpr double SprayHeadwayAddMaxS        = 0.14;
        inline constexpr double SprayTowStayAtten          = 0.85;
        inline constexpr double SprayPeekCostBonus         = 0.22;

        // Direct SSOT Wave 0 NASA TN D-2056 hydroplaning grip scale (< 1e-6 parity vs Physics).
        inline double ComputeHydroplaneGripScale(
            double SpeedMps,
            double WaterDepthMm,
            double PressureKPa,
            double LoadN,
            double NominalLoadN,
            const TourWetPhysics::FTireWetDrainSpec& DrainSpec)
        {
            return TourWetPhysics::ComputeHydroplaneGripScale(
                SpeedMps, WaterDepthMm, PressureKPa, LoadN, NominalLoadN,
                DrainSpec.VoidFraction, DrainSpec.TreadDepthMm, DrainSpec.DrainThresholdMm);
        }

        // Exact compound surface mu ratio relative to mounted compound's dry baseline
        // (mirrors TourTire::SurfaceMu(DryAsphalt, Wetness) / DryMu in UltraDrive.cpp:439).
        inline double ComputeCompoundSurfaceMuRatio(double SurfaceWetness01, double DryMu, double WetMu)
        {
            if (SurfaceWetness01 <= 1.e-6 || DryMu <= 1.e-6)
            {
                return 1.0;
            }
            const double W = FMath::Clamp(SurfaceWetness01, 0.0, 1.0);
            return FMath::Clamp(FMath::Lerp(DryMu, WetMu, W) / DryMu, 0.25, 1.15);
        }

        // Evaluate wheel-track wet grip & NASA TN D-2056 hydroplaning from pre-sampled L/R surface cells
        // (avoids redundant SampleFast calls during fixed-point speed iteration & backward braking integration).
        inline FWheelTrackWetGripSample EvaluateWheelTrackSamples(
            const TourWetness::FSurfaceWetnessSample& SL,
            const TourWetness::FSurfaceWetnessSample& SR,
            double SpeedMps,
            double DryMu,
            double WetMu,
            double NominalWheelLoadN,
            double TireWidthM,
            const TourWetPhysics::FTireWetDrainSpec& DrainSpec,
            bool bPlanBakedWet = false,
            double PressureKPa = -1.0,
            double PerceivedWetnessOverride = -1.0,
            bool bComputeWaterDrag = true)
        {
            FWheelTrackWetGripSample Out;
            Out.WetnessL = SL.WetnessFrac;
            Out.WetnessR = SR.WetnessFrac;
            Out.MeanWetness = 0.5 * (SL.WetnessFrac + SR.WetnessFrac);
            Out.WaterDepthMmL = SL.WaterFilmMm;
            Out.WaterDepthMmR = SR.WaterFilmMm;
            Out.MaxWaterDepthMm = FMath::Max(SL.WaterFilmMm, SR.WaterFilmMm);
            Out.DryLineMean = 0.5 * (SL.DryLineFactor + SR.DryLineFactor);
            Out.bAnyPuddle = SL.bIsPuddle || SR.bIsPuddle;

            const double EffPressKPa = (PressureKPa > 50.0) ? PressureKPa : DrainSpec.NominalPressureKPa;
            const double NomLoad = FMath::Max(500.0, NominalWheelLoadN);
            Out.HydroScaleL = ComputeHydroplaneGripScale(SpeedMps, SL.WaterFilmMm, EffPressKPa, NomLoad, NomLoad, DrainSpec);
            Out.HydroScaleR = ComputeHydroplaneGripScale(SpeedMps, SR.WaterFilmMm, EffPressKPa, NomLoad, NomLoad, DrainSpec);
            Out.HydroScaleMean = 0.5 * (Out.HydroScaleL + Out.HydroScaleR);
            Out.HydroScaleMin = FMath::Min(Out.HydroScaleL, Out.HydroScaleR);

            // When PerceivedWetnessOverride >= 0 is supplied (60 Hz continuous weather transition filter),
            // blend surface-wetness perception smoothly while keeping spatial L/R differences & puddles crisp.
            const double EffWetL = (PerceivedWetnessOverride >= 0.0)
                ? FMath::Clamp(PerceivedWetnessOverride + (SL.WetnessFrac - Out.MeanWetness), 0.0, 1.0)
                : SL.WetnessFrac;
            const double EffWetR = (PerceivedWetnessOverride >= 0.0)
                ? FMath::Clamp(PerceivedWetnessOverride + (SR.WetnessFrac - Out.MeanWetness), 0.0, 1.0)
                : SR.WetnessFrac;

            const double PlanNorm = (bPlanBakedWet && DryMu > 1.e-6 && WetMu > 1.e-6)
                ? FMath::Clamp(WetMu / DryMu, 0.25, 1.0)
                : 1.0;
            const double CompRatioL = ComputeCompoundSurfaceMuRatio(EffWetL, DryMu, WetMu) / PlanNorm;
            const double CompRatioR = ComputeCompoundSurfaceMuRatio(EffWetR, DryMu, WetMu) / PlanNorm;

            Out.MuEffL = FMath::Clamp(CompRatioL * SL.LocalMuScale * Out.HydroScaleL, 0.14, 1.25);
            Out.MuEffR = FMath::Clamp(CompRatioR * SR.LocalMuScale * Out.HydroScaleR, 0.14, 1.25);
            Out.MuEffMean = 0.5 * (Out.MuEffL + Out.MuEffR);
            Out.MuEffMin = FMath::Min(Out.MuEffL, Out.MuEffR);
            Out.SplitMuDelta = Out.MuEffL - Out.MuEffR;
            Out.AbsSplitMu = FMath::Abs(Out.SplitMuDelta);

            if (bComputeWaterDrag)
            {
                const double DragL = TourWetPhysics::EvaluateWaterDragN(SpeedMps, SL.WaterFilmMm, TireWidthM);
                const double DragR = TourWetPhysics::EvaluateWaterDragN(SpeedMps, SR.WaterFilmMm, TireWidthM);
                Out.WaterDragTotalN = 2.0 * (DragL + DragR); // 2 left wheels + 2 right wheels
            }
            return Out;
        }

        // Sample left and right wheel tracks (CenterLatM +/- HalfTrackM) from the 2048x64 lock-free
        // FTrackWetnessFieldView and evaluate single-source TourWetPhysics hydroplaning + rubber inversion.
        inline FWheelTrackWetGripSample SampleWheelTracks(
            const TourWetness::FTrackWetnessFieldView& WetnessField,
            double StationM,
            double CenterLatM,
            double HalfTrackM,
            double HalfWidthM,
            double SpeedMps,
            double DryMu,
            double WetMu,
            double NominalWheelLoadN,
            double TireWidthM,
            const TourWetPhysics::FTireWetDrainSpec& DrainSpec,
            bool bPlanBakedWet = false,
            double PressureKPa = -1.0,
            double PerceivedWetnessOverride = -1.0,
            bool bComputeWaterDrag = true)
        {
            if (!WetnessField.IsWetActive())
            {
                return FWheelTrackWetGripSample{};
            }
            const double TrackOffM = FMath::Max(0.4, HalfTrackM);
            const TourWetness::FSurfaceWetnessSample SL =
                WetnessField.QuerySurfaceWetnessAndGrip(StationM, CenterLatM - TrackOffM, HalfWidthM);
            const TourWetness::FSurfaceWetnessSample SR =
                WetnessField.QuerySurfaceWetnessAndGrip(StationM, CenterLatM + TrackOffM, HalfWidthM);
            return EvaluateWheelTrackSamples(
                SL, SR, SpeedMps, DryMu, WetMu, NominalWheelLoadN, TireWidthM,
                DrainSpec, bPlanBakedWet, PressureKPa, PerceivedWetnessOverride, bComputeWaterDrag);
        }
    }

    // P1-05: Deterministic per-car + per-corner-ID human skill variance (replaces 470m/730m sine-wave!).
    // Strictly ZERO on High difficulty and strictly ZERO on straights (straight lateral variance < 0.02 m).
    struct FHumanCornerSkillVariance
    {
        double EarlyBrakeShiftM = 0.0;     // m: +4..12 m earlier braking point on Low/Med corners
        double ApexOffsetM = 0.0;          // m: bounded 0.25..0.60 m apex lateral offset (clamped inside white lines)
        double ExitThrottleScale = 1.0;    // dimensionless: slightly later exit throttle on Low/Med corners
        int32 ActiveCornerId = INDEX_NONE;
        bool bInCornerWindow = false;
    };

    inline double HashCarCornerUnit(int32 CarIndex, int32 CornerId, uint32 Salt)
    {
        uint32 H = uint32(CarIndex * 73856093) ^ uint32(CornerId * 19349663) ^ (Salt * 83492791u);
        H ^= H >> 16;
        H *= 0x7feb352du;
        H ^= H >> 15;
        H *= 0x846ca68bu;
        H ^= H >> 16;
        return double(H & 0x00FFFFFFu) / double(0x01000000u);
    }

    // 360-degree Frenet spatial sector classification around Ego.
    enum class ESpatialSector : uint8
    {
        FrontCenter = 0,
        FrontLeft = 1,
        FrontRight = 2,
        AlongsideLeft = 3,
        AlongsideRight = 4,
        RearQuarterLeft = 5,
        RearQuarterRight = 6,
        RearCenter = 7
    };

    // Explicit dynamic lane allocation for 2-wide and 3-wide pack geometry.
    enum class ELaneSlot : uint8
    {
        None = 0,
        Inside = 1,
        Middle = 2,
        Outside = 3
    };

    // Strategic race-phase context (RFC Section 1.4).
    enum class ERacePhase : uint8
    {
        Lap1Survival = 0,
        MidRaceSetup = 1,
        ClosingLapUrgency = 2,
        ThermalRecovery = 3
    };

    // Granular AI 3.0 full 10-Play FIA tactical maneuver identifier (6 Offensive O1-O6, 4 Defensive D1-D4).
    enum class EManeuverType : uint8
    {
        Clear = 0,
        Drafting = 1,
        SlipstreamLatePullInside = 2,   // O1: Slipstream Tow & Late-Pull Inside Attack
        InsideLateBrakeDive = 3,        // O2: Inside Late-Braking Dive / Trail-Brake Out-Braking
        OutsideSweepMomentum = 4,       // O3: Outside Sweep & Momentum Hold
        OverUnderCutback = 5,           // O4: Over-Under / Cutback / Switchback
        DummyFeint = 6,                 // O5: Dummy / Feint
        SustainedSideBySide = 7,        // O6: Multi-Corner Sustained Side-by-Side Battle
        ProactiveOneMoveInside = 8,     // D1: Proactive FIA One-Move Inside Defense
        MidTrackSqueeze = 9,            // D2: Mid-Track Squeeze / Track-Position Hold
        ExitProtectionDefense = 10,     // D3: Exit-Protection Defense (defeating switchbacks)
        MultiCarMirrorManagement = 11,  // D4: Multi-Car Mirror Management (P2 + P3 behind)
        SafeRejoin = 12,
        StrategicYield = 13,
        DirtyAirEscape = 14,
        Count = 15
    };

    inline constexpr int32 ManeuverTypeCount = int32(EManeuverType::Count);

    inline const TCHAR* ManeuverTypeName(EManeuverType Type)
    {
        switch (Type)
        {
        case EManeuverType::Drafting:                 return TEXT("Drafting");
        case EManeuverType::SlipstreamLatePullInside: return TEXT("O1_SlipstreamInside");
        case EManeuverType::InsideLateBrakeDive:      return TEXT("O2_LateBrakeDive");
        case EManeuverType::OutsideSweepMomentum:     return TEXT("O3_OutsideSweep");
        case EManeuverType::OverUnderCutback:         return TEXT("O4_OverUnderCutback");
        case EManeuverType::DummyFeint:               return TEXT("O5_DummyFeint");
        case EManeuverType::SustainedSideBySide:      return TEXT("O6_SideBySide");
        case EManeuverType::ProactiveOneMoveInside:   return TEXT("D1_OneMoveInside");
        case EManeuverType::MidTrackSqueeze:          return TEXT("D2_MidTrackSqueeze");
        case EManeuverType::ExitProtectionDefense:    return TEXT("D3_ExitProtection");
        case EManeuverType::MultiCarMirrorManagement: return TEXT("D4_MirrorMgmt");
        case EManeuverType::SafeRejoin:               return TEXT("SafeRejoin");
        case EManeuverType::StrategicYield:           return TEXT("StrategicYield");
        case EManeuverType::DirtyAirEscape:           return TEXT("DirtyAirEscape");
        case EManeuverType::Clear:
        default:                                      return TEXT("Clear");
        }
    }

    inline bool IsOffensivePlay(EManeuverType Type)
    {
        return Type == EManeuverType::SlipstreamLatePullInside
            || Type == EManeuverType::InsideLateBrakeDive
            || Type == EManeuverType::OutsideSweepMomentum
            || Type == EManeuverType::OverUnderCutback
            || Type == EManeuverType::DummyFeint
            || Type == EManeuverType::SustainedSideBySide;
    }

    inline bool IsDefensivePlay(EManeuverType Type)
    {
        return Type == EManeuverType::ProactiveOneMoveInside
            || Type == EManeuverType::MidTrackSqueeze
            || Type == EManeuverType::ExitProtectionDefense
            || Type == EManeuverType::MultiCarMirrorManagement;
    }

    // FIA Rules of Engagement enforcement / audit bitflags.
    enum class EFIAEnforcementFlags : uint8
    {
        None = 0,
        BlockedMoveUnderBraking = 1 << 0,
        BlockedSecondDefenseMove = 1 << 1,
        BlockedDiveBombNoOverlap = 1 << 2,
        EnforcedOneCarWidth = 1 << 3,
        Enforced3WideLift = 1 << 4
    };

    inline uint8 ToMask(EFIAEnforcementFlags Flag) { return uint8(Flag); }

    // Read-only Step 13 + Physics 1.3 TourTireMF62 3-zone thermal, wear & blister snapshot (zero physics mutations).
    struct FAITireThermalSnapshot
    {
        double FrontMeanTreadC = PhysConst.AmbientTreadTempC;
        double RearMeanTreadC = PhysConst.AmbientTreadTempC;
        double FrontMaxFlashC = PhysConst.AmbientTreadTempC;
        double RearMaxFlashC = PhysConst.AmbientTreadTempC;
        double FrontGripScale = 1.0;
        double RearGripScale = 1.0;
        double FrontPressureKPa = 186.0;
        double RearPressureKPa = 186.0;
        double FrontWear = 0.0;
        double RearWear = 0.0;
        // Physics 1.3 Pillar 2A read-only irreversible thermal blistering & worst 3-zone tread wear [0..1].
        double FrontBlister = 0.0;
        double RearBlister = 0.0;
        double FrontZoneWearMax = 0.0;
        double RearZoneWearMax = 0.0;
        bool bValid = false;
    };

    // Deterministic, zero-heap cognitive pressure & bounded micro-mistake state owned per car.
    // Hard invariant: ZERO unforced clean-air mistakes (especially on High difficulty);
    // micro-mistakes ONLY trigger under genuine sustained racing pressure (< 0.60 s gap, active defense/feints,
    // or dirty-air braking with elevated tire flash temperatures) and are strictly bounded & recoverable.
    struct FPressureMistakeState
    {
        double PressureLevel = 0.0;          // [0..1] cognitive pressure integrator
        double SustainedPressureS = 0.0;     // Continuous seconds under genuine racing pressure
        double MistakeTimerS = 0.0;          // Active bounded micro-mistake duration remaining (s)
        double MistakeCooldownS = 0.0;       // Cooldown preventing back-to-back mistakes (s)
        int32 ActiveMistakeCornerId = INDEX_NONE;
        uint8 ActiveMistakeFlavor = 0;       // 0=None, 1=LateBrakeApexWide, 2=ExitThrottleHesitation
        double BrakeDelayBiasM = 0.0;        // Bounded [0..4.2 m] late-brake anticipation bias
        double ApexWideOffsetM = 0.0;        // Bounded [-0.75..+0.75 m] recoverable outward apex drift
        double ExitThrottleScale = 1.0;      // Bounded [0.84..1.0] brief corner-exit throttle hesitation
        int32 MistakesTriggered = 0;         // Total pressure-gated micro-mistakes emitted
        int32 CleanAirMistakes = 0;          // Audited invariant: must remain strictly 0!
        double PeakPressureLevel = 0.0;      // Peak pressure reached during session
    };

    // Per-tick bounded micro-mistake command fed cleanly into FRacingDriver::Drive().
    struct FPressureMistakeOutput
    {
        double PressureLevel = 0.0;
        double BrakeDelayBiasM = 0.0;
        double ApexWideOffsetM = 0.0;
        double ExitThrottleScale = 1.0;
        bool bMistakeActive = false;
        bool bUnderGenuinePressure = false;
    };

    // Evaluated FIA GT3 slipstream & dirty-air wake sample for Ego.
    struct FAerodynamicWakeSample
    {
        double DraftFactor = 0.0;
        double FrontDownforceScale = 1.0;
        double RearDownforceScale = 1.0;
        double TotalDownforceScale = 1.0;
        int32 LeadCarIndex = INDEX_NONE;
        double LeadGapM = PhysConst.LargeDistM;
        double WakeHalfWidthM = 0.0;
    };

    // AI 4.3 Wave 1 (L0): Unified Read-Only Real-Vehicle Physics Capability View (zero per-car branches).
    // Populated once per planning/tick in FRacingDriver and shared cleanly across SpatialField,
    // LateralSafety, LongitudinalArbitrator, TrajectorySolver, and RecoveryController.
    struct FAIVehicleCapabilityView
    {
        // Real effective braking deceleration: (F_brake_cap / m) * BrakeUse * MaxBrakePedal * mu * aero (m/s^2).
        double EffectiveBrakeDecelMps2 = 15.0;
        double PeakBrakeDecelMps2 = 16.0;
        double PeakLatAccelMps2 = 16.0;
        // Unified power-to-weight (W/kg) eliminating !Car.bGT3 stability branches.
        double PowerToWeightWPerKg = 320.0;
        double MassKg = 1300.0;
        // Real vehicle aerodynamic wake parameters from TourAero::FAeroMap (eliminating GT3Race() hardcoding).
        double DraftStrength = 0.40;
        double DraftMaxRangeM = Gt3DraftMaxRangeM;
        double DraftTaperStartM = Gt3DraftTaperStartM;
        double DraftDecayM = Gt3DraftDecayM;
        double DraftFrontDownforceLoss = Gt3DraftFrontDownforceLoss;
        double DraftRearDownforceLoss = Gt3DraftRearDownforceLoss;
        double DraftNetDownforceLoss = Gt3DraftNetDownforceLoss;
        double FrontAeroBalance = 0.40;
        // Exact 4-wheel & hull geometry for yaw-projected lateral safety CBF (m).
        double HalfTrackM = 0.85;
        double TireTreadHalfM = 0.16;
        double HalfWidthM = 1.00;
        double FrontAxleM = 1.54;
        double RearAxleM = 1.11;
        double FrontOverhangM = 2.30;
        double RearOverhangM = 2.10;
        double WheelbaseM = 2.65;
        // Wheelbase-adaptive preview lookahead from TourAIPhysicsCalibrator (s, m).
        double LookaheadTimeS = 0.38;
        double MinLookaheadM = 7.5;
        double MaxLookaheadM = 30.0;
        // Wave 2B: Mounted tire compound wet/hydroplaning SSOT parameters (zero UObject, pure POD).
        TourWetPhysics::FTireWetDrainSpec WetDrainSpec = TourWetPhysics::FTireWetDrainSpec::Gt3DrySlick();
        double DryMuBaseline = 1.58;
        double WetMuBaseline = 0.78;
        double NominalWheelLoadN = 3200.0;
        double HotRearFlashOnsetC = 132.0;
        bool bFullWetCompound = false;
        bool bPlanBakedWet = false;
        bool bValid = false;
    };

    // P0-05: Detected stationary/slow/recovering obstacle ahead inside 240 m yellow-flag scan channel.
    struct FYellowFlagObstacle
    {
        int32 CarIndex = INDEX_NONE;
        double DsM = 0.0;
        double BumperGapM = PhysConst.LargeDistM;
        double LateralM = 0.0;
        double HalfWidthM = 1.0;
        double SpeedMps = 0.0;
        double RefSpeedMps = PhysConst.DefaultRefSpeedMps;
        bool bRecovering = false;
    };

    // Non-owning read-only view of a circuit's solved racing line, speed profile, road half-widths,
    // and precomputed track-agnostic tactical topology graph. Zero copies and zero heap allocations.
    struct FTrackPreviewView
    {
        const TourBrakePlanner::FRouteSample* Samples = nullptr;
        int32 NumSamples = 0;
        const double* HalfWidthsM = nullptr;
        int32 NumHalfWidths = 0;
        const FTacticalCircuitGraph* Topology = nullptr;
        double TrackLengthM = 0.0;

        // Scalar fallback values used when Samples == nullptr (e.g., synthetic unit-test calls).
        double FallbackHalfWidthM = 7.2;
        double FallbackPlanLatM = 0.0;
        double FallbackUpcomingK = 0.0;
        double FallbackSpeedMps = 60.0;

        // Vehicle-specific physical braking & lateral acceleration ceilings at current speed
        // (derived from Car.BrakeCapacityN(V)/Car.Mass * 0.94 & LateralAccelG; <= 0 falls back).
        double PeakBrakeDecelMps2 = 0.0;
        double PeakLatAccelMps2 = 0.0;

        // Unified real-vehicle capability bundle (aero map, effective decel, 4-wheel geometry, lookahead).
        FAIVehicleCapabilityView VehicleCapability;

        // Wave 2B: Read-only non-owning view over 2048x64 track wetness / dynamic dry-line field (0 heap alloc).
        TourWetness::FTrackWetnessFieldView WetnessField;

        bool HasSamples() const { return Samples != nullptr && NumSamples >= 3 && TrackLengthM > 1.0; }
        bool HasTopology() const { return Topology != nullptr; }

        // Unified SSOT wet surface grip ratio mu_wet / mu_dry (returns 1.0 when dry).
        double QueryWetMuRatio(double StationM, double LatM, bool bUseMeanFloor = true) const
        {
            if (!WetnessField.IsWetActive()) return 1.0;
            const double LocalWet = WetnessField.QuerySurfaceWetnessAndGrip(StationM, LatM).WetnessFrac;
            const double EffWet = bUseMeanFloor ? FMath::Max(LocalWet, WetnessField.MeanTrackWetness) : LocalWet;
            const double DryMu = (VehicleCapability.bValid && VehicleCapability.DryMuBaseline > 0.2) ? VehicleCapability.DryMuBaseline : 1.58;
            const double WetMu = (VehicleCapability.bValid && VehicleCapability.WetMuBaseline > 0.2) ? VehicleCapability.WetMuBaseline : 0.78;
            return FMath::Clamp(WetGripCal::ComputeCompoundSurfaceMuRatio(FMath::Clamp(EffWet, 0.0, 1.0), DryMu, WetMu), 0.25, 1.0);
        }
    };

    // Exact directional bumper-to-bumper CG separation sum (m) for asymmetric front/rear overhangs:
    // SignedDsM = Other.StationM - Ego.StationM (wrapped).
    // When Other is ahead (SignedDsM >= 0): Ego front nose + Other rear tail.
    // When Other is behind (SignedDsM < 0): Ego rear tail + Other front nose.
    inline double CombinedLongitudinalExtentM(
        double EgoFrontOverhangM, double EgoRearOverhangM,
        double OtherFrontOverhangM, double OtherRearOverhangM,
        double SignedDsM)
    {
        return (SignedDsM >= 0.0)
            ? (EgoFrontOverhangM + OtherRearOverhangM)
            : (EgoRearOverhangM + OtherFrontOverhangM);
    }

    // Lightweight Frenet snapshot of a single car (mirrors TourRace::FCarTrackState without circular headers).
    struct FCarKinematicInput
    {
        int32 CarIndex = 0;
        double StationM = 0.0;
        double LateralM = 0.0;
        double SpeedMps = 0.0;
        double AccelMps2 = 0.0;
        double FilteredAccelMps2 = 0.0;
        double LateralVelMps = 0.0;
        double HalfWidthM = 1.0;
        double HalfLengthM = 2.3;
        // [Real] m, explicit asymmetric CG-to-nose (+X) and CG-to-tail (-X magnitude) extents (0 -> fallback HalfLengthM).
        double FrontOverhangM = 0.0;
        double RearOverhangM = 0.0;
        bool bHasFilteredAccel = false;
        bool bIsHuman = false;
        bool bRecovering = false;
        // AI 4.3 Wave 2 (P1-02 / P1-03 / P1-04): Lapping progress, qualifying flying-lap & finish state.
        double TotalProgressM = 0.0;
        int32 LapsBehind = 0;
        bool bOnTimedFlyingLap = true;
        bool bFinishedRace = false;

        double EffectiveFrontOverhangM() const { return FrontOverhangM > 0.0 ? FrontOverhangM : HalfLengthM; }
        double EffectiveRearOverhangM() const  { return RearOverhangM > 0.0 ? RearOverhangM : HalfLengthM; }
    };

    // Single predicted point along a 2-4 s kinodynamic trajectory rollout.
    struct FPredictedTrajectoryPoint
    {
        double TimeS = 0.0;
        double StationM = 0.0;
        double LateralM = 0.0;
        double SpeedMps = 0.0;
        double LateralSigmaM = 0.08;
    };

    // 360-degree tracked neighbor with full 3.5 s predicted trajectory and continuous safety metrics.
    struct FNeighborPrediction
    {
        int32 CarIndex = INDEX_NONE;
        ESpatialSector Sector = ESpatialSector::FrontCenter;
        double InitialDsM = 0.0;
        double InitialBumperGapM = PhysConst.LargeDistM;
        double InitialDsArcM = 0.0;
        double InitialBumperGapArcM = PhysConst.LargeDistM;
        double InitialDnM = 0.0;
        double SpeedMps = 0.0;
        double AccelMps2 = 0.0;
        double FilteredAccelMps2 = 0.0;
        double LateralVelMps = 0.0;
        double HalfWidthM = 1.0;
        double HalfLengthM = PhysConst.DefaultCarHalfLenM;
        double FrontOverhangM = 0.0;
        double RearOverhangM = 0.0;
        double MinTtcS = PhysConst.LargeTimeS;
        double MinLatClearanceM = PhysConst.LargeClearanceM;
        double MaxOverlapProb = 0.0;
        bool bLongitudinalOverlapNow = false;
        bool bPredictedOverlap = false;
        bool bSameLaneNow = false;
        bool bIsHuman = false;
        TStaticArray<FPredictedTrajectoryPoint, PredHorizonSteps> Steps;

        double EffectiveFrontOverhangM() const { return FrontOverhangM > 0.0 ? FrontOverhangM : HalfLengthM; }
        double EffectiveRearOverhangM() const  { return RearOverhangM > 0.0 ? RearOverhangM : HalfLengthM; }
    };

    // Single contiguous collision-free lateral interval [LeftM, RightM] for Ego's center.
    struct FCorridorInterval
    {
        double LeftM = 0.0;
        double RightM = 0.0;

        double WidthM() const { return FMath::Max(0.0, RightM - LeftM); }
        bool Contains(double LatM) const { return LatM >= LeftM && LatM <= RightM; }
    };

    // Open lateral corridors at one future time horizon slice t_k.
    struct FCorridorSlice
    {
        double TimeS = 0.0;
        double StationM = 0.0;
        double TrackLeftBoundM = -PhysConst.DefaultSafeHalfWidthM;
        double TrackRightBoundM = PhysConst.DefaultSafeHalfWidthM;
        int32 NumIntervals = 0;
        TStaticArray<FCorridorInterval, MaxCorridorIntervals> Intervals;
    };

    // AI 4.5 Pillar 3: Deterministic symmetric ORCA-style 2-car lateral half-plane partition (POD).
    // Both cars in a pair (i, j) compute bit-identical SplitPlaneLatM without communication,
    // eliminating coupled 2-wide lateral spring resonance.
    struct FReciprocalCorridor
    {
        double SplitPlaneLatM = 0.0;        // Shared symmetric divider n_split (m)
        double EgoMinLatM = -4.5;           // Lower bound of Ego's legal half-plane (m)
        double EgoMaxLatM = +4.5;           // Upper bound of Ego's legal half-plane (m)
        double SeparationWidthM = 2.65;     // Total W_sep = W_i/2 + W_j/2 + W_door (m)
        bool bEgoOnLeft = false;            // Deterministic side ordering (anti-symmetric between i and j)
        bool bCorridorPinched = false;      // True when 2 * SafeHalfW < W_sep (road cannot fit 2-wide)
    };

    // Complete zero-allocation 360-degree dynamic occupancy, trajectory prediction & corridor graph.
    struct FSpatialField
    {
        int32 NumNeighbors = 0;
        TStaticArray<FNeighborPrediction, MaxTrackedNeighbors> Neighbors;
        TStaticArray<FCorridorSlice, NumCorridorSlices> CorridorSlices;
        FAerodynamicWakeSample Wake;

        // Indices into Neighbors[] (INDEX_NONE when sector is empty).
        int32 ClosestAheadIdx = INDEX_NONE;
        int32 ClosestInlineAheadIdx = INDEX_NONE;
        int32 ClosestSideIdx = INDEX_NONE;
        int32 ClosestLeftSideIdx = INDEX_NONE;
        int32 ClosestRightSideIdx = INDEX_NONE;
        int32 ClosestBehindIdx = INDEX_NONE;
        int32 ClosestRearLeftIdx = INDEX_NONE;
        int32 ClosestRearRightIdx = INDEX_NONE;

        double NearestGapM = PhysConst.LargeDistM;
        double MinOverallTtcS = PhysConst.LargeTimeS;
        double EgoSafeLeftBoundM = -PhysConst.DefaultSafeHalfWidthM;
        double EgoSafeRightBoundM = PhysConst.DefaultSafeHalfWidthM;
        bool bHas3WideThreat = false;

        // AI 4.5 Pillar 3: 2.0 s forward narrow/wet single-file lookahead gate.
        bool bNarrowAheadSingleFile = false;
        double NarrowAheadTimeS = PhysConst.LargeTimeS;
        double NarrowAheadMinAvailWidthM = PhysConst.LargeClearanceM;
        double NarrowAheadReqWidthM = 0.0;

        int32 NumYellowFlagObstacles = 0;
        TStaticArray<FYellowFlagObstacle, MaxYellowFlagObstacles> YellowFlagObstacles;
        bool bYellowFlagAhead = false;

        void Reset()
        {
            NumNeighbors = 0;
            Wake = {};
            ClosestAheadIdx = INDEX_NONE;
            ClosestInlineAheadIdx = INDEX_NONE;
            ClosestSideIdx = INDEX_NONE;
            ClosestLeftSideIdx = INDEX_NONE;
            ClosestRightSideIdx = INDEX_NONE;
            ClosestBehindIdx = INDEX_NONE;
            ClosestRearLeftIdx = INDEX_NONE;
            ClosestRearRightIdx = INDEX_NONE;
            NearestGapM = PhysConst.LargeDistM;
            MinOverallTtcS = PhysConst.LargeTimeS;
            EgoSafeLeftBoundM = -PhysConst.DefaultSafeHalfWidthM;
            EgoSafeRightBoundM = PhysConst.DefaultSafeHalfWidthM;
            bHas3WideThreat = false;
            bNarrowAheadSingleFile = false;
            NarrowAheadTimeS = PhysConst.LargeTimeS;
            NarrowAheadMinAvailWidthM = PhysConst.LargeClearanceM;
            NarrowAheadReqWidthM = 0.0;
            NumYellowFlagObstacles = 0;
            bYellowFlagAhead = false;
            for (int32 K = 0; K < NumCorridorSlices; ++K)
            {
                CorridorSlices[K] = {};
            }
        }
    };

    // Candidate lane safety evaluation output over the 3.5 s predictive horizon.
    struct FCandidateLaneSafety
    {
        double MinTtcS = PhysConst.LargeTimeS;
        double MinLatClearanceM = PhysConst.LargeClearanceM;
        double MaxOverlapProb = 0.0;
        double WorstCorridorMarginM = PhysConst.LargeClearanceM;
        int32 BlockingCarIndex = INDEX_NONE;
        bool bCorridorOpen = true;
        bool bBrakingZoneOverlapSafe = true;
    };

    // Exact Displaced-Arc Coupled ggv off-line braking/cornering solver result.
    struct FDisplacedArcResult
    {
        double SpeedCapMps = 0.0;           // 0 = uncapped
        double PeakEffectiveCurvInvM = 0.0; // Peak |kappa_eff| along displaced path
        double MinApexSpeedMps = 0.0;       // Lowest displaced-arc corner limit ahead
        double StraightBrakeDecelMps2 = 0.0;// Straight-line coupled brake capacity used
        bool bActive = false;
    };

    // Per-rival lateral velocity & LPF kinematics tracker entry stored inside FRacecraftMemory (zero heap).
    struct FTrackedRivalMotion
    {
        int32 CarIndex = INDEX_NONE;
        double PrevLateralM = 0.0;
        double LateralVelMps = 0.0;
        double FilteredAccelMps2 = 0.0;
        double FilteredGapM = 999.0;
        uint32 LastTickStamp = 0;
        bool bHasFilteredAccel = false;
        bool bHasFilteredGap = false;
    };

    // Track-agnostic corner node extracted automatically from FTourCircuitSurvey + FRouteBrakePlan.
    struct FTacticalCornerNode
    {
        int32 CornerId = 0;
        int32 ComplexId = 0;
        double EntryStationM = 0.0;
        double BrakePointM = 0.0;
        double ApexStationM = 0.0;
        double ExitStationM = 0.0;
        int32 TurnSign = 1;                 // +1 right, -1 left
        double PrecedingStraightM = 0.0;
        double FollowingStraightM = 0.0;
        double EntrySpeedMps = 0.0;
        double MinApexSpeedMps = 0.0;
        double FollowingStraightPeakSpeedMps = 0.0;
        double BrakingEnergyJPerKg = 0.0;   // 0.5 * (V_entry^2 - V_apex^2)
        double BrakingDistM = 0.0;
        double MinRoadWidthM = 14.0;        // Full paved asphalt width (2 * min HalfWidthM)
        double MinUsableWidthM = 10.0;      // MinRoadWidthM - 2 * CarWidth (4.0 m)
        double PeakAeroLatG = 0.0;          // Peak V^2 * |K| / g through corner
        double MaxAbsCurvInvM = 0.0;
        double MeanBrakeGrade = 0.0;        // Mean dz/ds across braking zone (+ uphill)
        double AeroSuppressionPenalty = 0.0;// P_aero in [0, 0.75]
        double LinkPenalty = 0.0;           // P_link(c0, c1)
        double OutsideHandoverScore = 0.0;  // Value of outside sweep at c0 -> inside track pos at c1
        double OvertakeScore = 0.0;         // U_pass(c0) in [0, 1]
        double ExitLeverageScore = 0.0;     // U_exit(c0) in [0, 1]
        int32 NextCornerSign = 0;           // TurnSign of next corner (c1)
        double GapToNextCornerM = 999.0;    // Arc gap from c0.ExitStationM to c1.EntryStationM
        bool bIsLinkedComplex = false;      // True when GapToNextCornerM < 110 m or prev gap < 110 m
        bool bIsHighSpeedAeroSweeper = false;
        bool bIsHairpinOrChicane = false;
    };

    // Track-agnostic straight segment connecting consecutive corners.
    struct FTacticalStraightNode
    {
        int32 StraightId = 0;
        double StartStationM = 0.0;
        double EndStationM = 0.0;
        double LengthM = 0.0;
        double PeakSpeedMps = 0.0;
        int32 NextCornerId = INDEX_NONE;
    };

    // Single upcoming corner summary inside the 2-3 corner tactical horizon (POD).
    struct FHorizonCornerRef
    {
        int32 CornerId = INDEX_NONE;
        double DistToBrakeM = PhysConst.LargeDistM;
        double DistToEntryM = PhysConst.LargeDistM;
        double DistToApexM = PhysConst.LargeDistM;
        double DistToExitM = PhysConst.LargeDistM;
        int32 TurnSign = 0;
        double OvertakeScore = 0.0;
        double ExitLeverageScore = 0.0;
        double OutsideHandoverScore = 0.0;
        double BrakingEnergyJPerKg = 0.0;
        double PeakAeroLatG = 0.0;
        double MinApexSpeedMps = PhysConst.DefaultRefSpeedMps;
        double MinRoadWidthM = 14.0;
        double MinUsableWidthM = 10.0;
        double PrecedingStraightM = 0.0;
        double FollowingStraightM = 0.0;
        int32 NextCornerSign = 0;
        double GapToNextCornerM = PhysConst.LargeDistM;
        bool bIsLinkedComplex = false;
        bool bIsHighSpeedAeroSweeper = false;
        bool bIsHairpinOrChicane = false;
        bool bValid = false;
    };

    // Output of TourAITacticalPlanner (2-3 corner strategic assessment, stack-allocated POD).
    struct FTacticalHorizonPlan
    {
        ERacePhase RacePhase = ERacePhase::MidRaceSetup;
        int32 NumCorners = 0;
        TStaticArray<FHorizonCornerRef, TacticalHorizonCorners> Corners;
        int32 ActiveCornerId = INDEX_NONE;  // Corner currently approaching/negotiating (for defense latch reset)

        // Dynamic tactical thresholds & pull-out timing.
        double PullOutDistBeforeBrakeM = 80.0;
        double MinPassUtilityThreshold = 0.35;
        double SideBySideExtraClearanceM = 0.0;
        double DefenseAssertivenessScale = 1.0;
        double DirtyAirEscapeOffsetM = 0.0; // Non-zero [0.7..1.4 m] lateral clean-air offset in fast aero corners
        // AI 4.3 Wave 3: High-exit-leverage proactive V-line setup (one corner ahead of long straights,
        // derived strictly from FTacticalCircuitGraph ExitLeverageScore — zero track hardcoding!).
        double ProactiveVLineOffsetM = 0.0;       // Signed [0.50..0.90 m] wide-entry offset escaping wake before late apex
        double ProactiveVLineExitStraightM = 0.0; // Following straight length (m) motivating exit setup

        // Tactical reads on lead car & upcoming geometry.
        int32 InsideSign = 0;               // +1 right, -1 left for primary upcoming corner c0
        bool bStayInTowBeforePullOut = false;
        bool bInPullOutWindow = false;
        bool bLeadDefendingInside = false;
        bool bLeadInsideOpen = false;
        bool bPreferExitSetupOverDive = false;
        bool bProactiveVLineSetupActive = false;
        bool bOppositeSignLinkedHandover = false; // c0 -> c1 opposite sign (< 120 m) favoring OutsideSweep
        bool bHighSpeedSweeperAhead = false;
        bool bTightHairpinAhead = false;
        bool bDirtyAirEscapeActive = false;

        // Step 13 3-zone tire thermal & wear coupling outputs (1.0 when optimal or !Thermal.bValid).
        double ThermalPaceScale = 1.0;
        double ThermalGripConservatism = 1.0;
        double ThermalRearExitRisk = 0.0;
    };

    // Exact closed-form C^2 quintic Frenet lateral polynomial (moved to shared POD header for
    // direct FManeuverPlan -> FRacecraftInput -> FRacingDriver C^2 execution wiring, Item 329 Wave 4):
    //   n(xi) = c0 + c1*xi + c2*xi^2 + c3*xi^3 + c4*xi^4 + c5*xi^5,  xi = clamp(ds / L_tr, 0, 1)
    // Satisfies n(0)=n0, n'(0)=n'0, n''(0)=n''0 and n(1)=nf, n'(1)=n'f, n''(1)=0 in ~25 FLOPs, 0 heap allocs.
    struct FQuinticLateralPoly
    {
        double C0 = 0.0;
        double C1 = 0.0;
        double C2 = 0.0;
        double C3 = 0.0;
        double C4 = 0.0;
        double C5 = 0.0;
        double LengthM = 40.0;
        double TargetLatM = 0.0;
        double TargetSlope = 0.0;

        static FQuinticLateralPoly Solve(
            double N0, double NPrime0, double NDoublePrime0,
            double NF, double NPrimeF, double TransitionLenM);

        double EvalPos(double DsM) const;
        double EvalSlope(double DsM) const;
        double EvalCurv(double DsM) const;
        double EvalThirdDeriv(double DsM) const;
    };

    // Output of TourAIManeuverEngine (POD, zero heap).
    struct FManeuverPlan
    {
        EManeuverType Maneuver = EManeuverType::Clear;
        ELaneSlot LaneSlot = ELaneSlot::None;
        double TargetTrackLatM = 0.0;
        double BlendRateMps = 2.0;
        double SpeedCapMps = 0.0;
        double LeadAccelMps2 = 0.0;
        double GapErrorM = 0.0;
        double FollowAccelCmdMps2 = 0.0;
        double FollowLaneWeight = 0.0;
        double InlineTtcS = PhysConst.LargeTimeS;
        double InlineBumperGapM = PhysConst.LargeDistM;
        int32 PrimaryOpponentIndex = INDEX_NONE;
        double UtilityScore = 0.0;
        double DefendShiftAppliedM = 0.0;
        uint8 FiaFlags = 0;
        bool bUseTrackCenterlineLat = false;
        bool bSideBySide = false;
        bool bHasLongitudinalLead = false;
        bool bHasContinuousFollow = false;
        bool bActive = false;
        bool bThreatenedDefenseApproach = false;
        bool bFiaMovingUnderBrakingViolation = false;
        bool bFiaDoubleMoveViolation = false;
        bool bCommittedAttack = false;
        // True when side-by-side without imminent door-contact risk exiting a corner (DistToExitM <= 25 m),
        // authorizing faster 32 m/s^2 SmoothedOffLineCapMps acceleration release (Item 351 AI 4.2 Wave 2).
        bool bTwoWideExitRelease = false;
        // Direct C^2 quintic Frenet trajectory wired into FRacingDriver execution (Item 329 Wave 4).
        FQuinticLateralPoly QuinticPoly;
        double QuinticNextLatM = 0.0;
        double QuinticSlope = 0.0;
        double QuinticCurvInvM = 0.0;
        bool bHasQuinticPoly = false;
        // Observational diagnostics (zero behavior / determinism impact).
        uint8 LatticeWinnerId = 0;
        uint16 LatticeValidMask = 0;
        double NominalLineLatM = 0.0;
        // AI 4.3 Wave 1 (P0-05): 240 m yellow-flag stationary/slow obstacle bypass & kinematic stop state.
        double YellowFlagStopGapM = PhysConst.LargeDistM;
        double YellowFlagObstacleSpeedMps = 0.0;
        bool bYellowFlagBlocked = false;
        bool bYellowFlagBypassing = false;
        // AI 4.3 Wave 2 (P1-02 / P1-03 / P1-04): Top-level driver mode & Blue Flag courtesy speed scale.
        EAIDriverMode DriverMode = EAIDriverMode::Racing;
        double BlueFlagSpeedScale = 1.0;
    };
}
