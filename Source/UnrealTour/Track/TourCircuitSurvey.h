#pragma once

#include "CoreMinimal.h"
#include "TourTrackWetnessTypes.h"

namespace TourCircuit
{
    // 7-column 3D surveyed cross-section row (cm / rad).
    // Backward-compatible with flat Silverstone (Z = 0, CamberRad = 0) while natively
    // supporting 3D undulating circuits like Spa-Francorchamps (102.2 m elevation span).
    struct FSurveyRow3D
    {
        double X = 0.0;           // World X (cm)
        double Y = 0.0;           // World Y (cm)
        double Z = 0.0;           // World elevation Z (cm)
        double HalfWidth = 750.0; // Half road width (cm)
        double LeftWall = 1500.0; // Left barrier offset from centerline (cm)
        double RightWall = 1500.0;// Right barrier offset from centerline (cm)
        double CamberRad = 0.0;   // Transverse road camber (rad; + = right edge lower / banked right)
    };

    struct FBendSpec
    {
        FName Name = NAME_None;
        double EntryCm = 0.0;
        double ExitCm = 0.0;
        double SignedAngleRad = 0.0; // + = right turn, - = left turn
        double MinRadiusM = 0.0;
        bool bHasInnerKerb = true;
        bool bHasOuterKerb = true;
    };

    // Parabolic FIA drainage crown height (cm) across the paved carriageway.
    // +1.2 cm at centerline on straights (AcrossNorm = 0), smoothly fading out inside
    // banked corners so corners use authentic single-plane FIA superelevation rather
    // than double-stacking crown on top of banking; strictly 0.0 cm at/beyond white lines.
    inline double RoadCrownCm(double AcrossNorm, double CamberRad = 0.0)
    {
        const double A = FMath::Abs(AcrossNorm);
        if (A >= 1.0) return 0.0;
        const double StraightBlend = 1.0 - FMath::Clamp(FMath::Abs(CamberRad) / 0.0030, 0.0, 1.0);
        return 1.2 * StraightBlend * (1.0 - A * A);
    }

    // Single-source-of-truth FIA standing-start painted grid box specification per circuit.
    // Shared identically by painted track surface markings (CircuitRoad / SpaCircuitBuilder)
    // and runtime vehicle spawn / R-Y reset placement (TourRaceSession / ATourDriver).
    struct FStartingGridConfig
    {
        int32 MaxBoxes = 20;                // Total painted FIA grid boxes on the starting straight
        double FirstBoxStationCm = -1200.0; // P1 front white stop-bar center station (cm; < 0 = behind S/F stripe)
        double LongitudinalStepCm = 800.0;  // Staggered slot-to-slot longitudinal spacing (cm; 8.0 m FIA standard)
        double LateralOffsetCm = 347.0;     // Lateral offset from centerline to box center (cm)
        int32 PoleSide = -1;                // -1 = P1 left, +1 = P1 right; alternates each slot
        double BoxWidthCm = 268.0;          // Outer width of painted white front stop line (cm)
        double LineThicknessCm = 12.0;      // Painted white stripe stroke thickness (cm)
        double SideArmLengthCm = 180.0;     // Rearward length of painted white side guide arms (cm)
        double FrontClearanceCm = 14.0;     // Gap from front stop-bar center to vehicle front nose tip (cm; bar back edge is -6 cm)
    };

    struct FStartingGridBox
    {
        int32 SlotIndex = 0;                // 0-based grid slot (0 = P1 .. 7 = P8)
        double FrontLineStationCm = -1200.0;// Signed station behind S/F stripe (cm)
        double LateralOffsetCm = -347.0;    // Signed lateral center from centerline (cm; - left, + right)
        double WidthCm = 268.0;             // Outer width of front white stop bar (cm)
        double LineThicknessCm = 12.0;      // Stroke width of painted white lines (cm)
        double SideArmLengthCm = 180.0;     // Rearward length of side guide arms (cm)
        double FrontClearanceCm = 14.0;     // Clearance from front bar center to vehicle nose tip (cm)
    };

    struct FKerbStyle
    {
        double WidthCm = 103.0;
        double PeakHeightCm = 4.95;
        double RibPitchCm = 66.7;
        double InnerLipCm = 14.0;
        FLinearColor PrimaryColor = FLinearColor(0.58f, 0.028f, 0.020f);
        FLinearColor SecondaryColor = FLinearColor(0.76f, 0.750f, 0.700f);
        FLinearColor TertiaryColor = FLinearColor(0.58f, 0.028f, 0.020f);
        int32 StripeColorCount = 2;
        FLinearColor AntiCutColor = FLinearColor(0.026f, 0.138f, 0.076f);
        bool bUseAntiCutAstro = true;
    };

    // Immutable, lock-free 2D coarse terrain elevation fallback table for 3D undulating circuits.
    // Built once on the game thread and read safely from the 960 Hz Chaos physics callback.
    struct UNREALTOUR_API FElevationFallbackGrid
    {
        FBox2D BoundsCm = FBox2D(ForceInit);
        double CellCm = 800.0;
        int32 NX = 0;
        int32 NY = 0;
        TArray<float> HeightsCm;

        bool IsValid() const { return NX >= 2 && NY >= 2 && HeightsCm.Num() == NX * NY; }
        void Reset() { BoundsCm = FBox2D(ForceInit); NX = NY = 0; HeightsCm.Reset(); }
        bool SampleHeightM(double WorldXCm, double WorldYCm, double& OutHeightM) const;
    };

    // 3D figure-8 overpass/underpass crossover metadata (inactive on planar/non-crossing tracks).
    struct FCrossoverZone
    {
        bool bActive = false;
        double UnderpassStartM = 0.0;           // [Real] m, underpass corridor start station
        double UnderpassEndM = 0.0;             // [Real] m, underpass corridor end station
        double OverpassStartM = 0.0;            // [Real] m, overpass bridge deck start station
        double OverpassEndM = 0.0;              // [Real] m, overpass bridge deck end station
        double BridgeSoffitClearanceCm = 620.0; // [Real] cm, net vertical clearance above underpass road
        double OverpassSoffitZCm = 0.0;         // [Real] cm, world Z of overpass bridge soffit underside
        FBox2D AabbCm = FBox2D(ForceInit);      // [Real] cm, world XY footprint of crossover bridge deck
    };

    // Non-drivable overhead structure zone (e.g. Monza historic banking viaduct underpass,
    // gantries, pedestrian bridges), decoupled from drivable Figure-8 FCrossoverZone.
    struct FOverheadStructureZone
    {
        double StartM = 0.0;
        double EndM = 0.0;
        double SoffitZCm = 0.0;
        double DeckThicknessCm = 0.0;
        double PierClearanceCm = 0.0;
        FBox AabbCm = FBox(EForceInit::ForceInit);
    };

    // Trackside acoustic corridor classification (consumed by TourSound / TourModeAudio).
    enum class EAcousticZoneKind : uint8
    {
        Open,
        UnderpassBridge,
        ConcretePitWall,
        TightBarrierCanyon,
        Grandstand,
        ForestCorridor
    };

    // Per-station acoustic reflection/reverb corridor metadata.
    struct FAcousticZone
    {
        double StartM = 0.0;
        double EndM = 0.0;
        EAcousticZoneKind Kind = EAcousticZoneKind::Open;
        int8 WallSide = 0;
        float ReverbBoost = 0.0f;
        float MaxSlapDistM = 0.0f;
        float ForcedWallDistM = 0.0f;
        float AttackSec = 0.05f;
        float ReleaseSec = 0.10f;
    };

    // Immutable 3D circuit geometry snapshot shared across GT, AI, UI, and 960 Hz Chaos PT.
    struct UNREALTOUR_API FTourCircuitSurvey
    {
        // [Tuned] Global 3D projection Z-weight (matches TourDrive::FRoute::ProjectGlobalZWeight):
        // 7.2 m deck separation incurs 43.2 m XY equivalent penalty, eliminating wrong-deck snaps.
        static constexpr double ProjectGlobalZWeight = 6.0;

        TArray<FVector> Line;             // 3D centerline points (cm), open loop (no duplicate endpoint)
        TArray<double> StationsCm;        // Cumulative 2D arc length (cm), Num = Samples + 1
        TArray<double> HalfWidthsCm;      // Per-sample half road width (cm)
        TArray<double> LeftWallsCm;       // Per-sample left barrier distance (cm)
        TArray<double> RightWallsCm;      // Per-sample right barrier distance (cm)
        TArray<double> CamberRad;         // Per-sample transverse camber (rad)
        TArray<double> Grade;             // Per-sample longitudinal slope dz/ds (dimensionless, + uphill)
        TArray<double> VerticalCurvInvM;  // Per-sample vertical curvature d(theta)/ds (1/m; + valley, - crest)
        TArray<FBendSpec> Bends;

        double LengthCm = 0.0;
        double SpacingCm = 200.0;
        double NominalHalfWidthCm = 750.0;
        FBox BoundsCm = FBox(ForceInit);
        double MinZCm = 0.0;
        double MaxZCm = 0.0;
        double FieldHeightCm = -5.0;          // Flat fallback plane height (cm), used only if bHasFlatFallbackGround
        bool bHasFlatFallbackGround = true;   // True on flat Silverstone; false on 3D circuits like Spa
        FBox2D GroundFallbackBoundsCm = FBox2D(ForceInit);
        FElevationFallbackGrid ElevationFallback;
        double OutOfWorldDropMarginCm = 300.0; // Margin below MinZCm for fall-out kill switch

        FTransform StartLineTransform = FTransform::Identity;
        FStartingGridConfig StartingGrid;
        FKerbStyle KerbStyle;
        FCrossoverZone Crossover;
        TArray<FOverheadStructureZone> OverheadStructures;
        TArray<FAcousticZone> AcousticZones;
        TArray<FAcousticZone> AmbientAcousticZones;
        TArray<TourWetness::FDrainageZoneSpec> DrainageZones;

        // Populate all derived 3D arrays, bounds, slopes, vertical curvature, and start transform.
        void BuildFromRows(const TArray<FSurveyRow3D>& Rows, const TArray<FBendSpec>& InBends);

        int32 NumSamples() const { return Line.Num(); }
        int32 WrapIndex(int32 I) const
        {
            const int32 N = Line.Num();
            return N > 0 ? ((I % N) + N) % N : 0;
        }
        FVector At(int32 I) const { return Line.IsEmpty() ? FVector::ZeroVector : Line[WrapIndex(I)]; }
        double Width(int32 I) const { return HalfWidthsCm.IsEmpty() ? NominalHalfWidthCm : HalfWidthsCm[WrapIndex(I)]; }
        double Wall(int32 I, int32 Side) const
        {
            if (LeftWallsCm.IsEmpty() || RightWallsCm.IsEmpty()) return NominalHalfWidthCm + 750.0;
            const int32 W = WrapIndex(I);
            return Side ? RightWallsCm[W] : LeftWallsCm[W];
        }
        double GradeAt(int32 I) const { return Grade.IsEmpty() ? 0.0 : Grade[WrapIndex(I)]; }
        double CamberAt(int32 I) const { return CamberRad.IsEmpty() ? 0.0 : CamberRad[WrapIndex(I)]; }
        double VerticalCurvAt(int32 I) const { return VerticalCurvInvM.IsEmpty() ? 0.0 : VerticalCurvInvM[WrapIndex(I)]; }
        bool HasElevationVariation() const { return (MaxZCm - MinZCm) > 1.0; }

        FVector Along(int32 I) const;
        FVector Along2D(int32 I) const;
        FVector Right(int32 I) const;
        FVector RoadUp(int32 I) const;
        FVector Offset(int32 I, double LateralCm, double NormalUpCm = 0.0) const;

        int32 SampleIndex(double DistanceCm) const;
        double WrapStationCm(double DistanceCm) const;
        double ElevationAtStationCm(double DistanceCm) const;
        double GradeAtStationCm(double DistanceCm) const;
        double CamberAtStationCm(double DistanceCm) const;
        double HalfWidthAtStationCm(double DistanceCm) const;
        double RoadCrownAtStationCm(double DistanceCm, double LateralCm) const;
        FTransform TransformAtStationCm(double DistanceCm, double LateralCm, double NormalUpCm = 51.0) const;

        // Single-source-of-truth starting grid box geometry & vehicle spawn transform.
        FStartingGridBox GetStartingGridBox(int32 SlotIndex) const;
        double ComputeGridSlotOriginStationCm(int32 SlotIndex, double VehicleFrontNoseCm) const;
        FTransform ComputeGridBoxFrontFrame(int32 SlotIndex, double ExtraUpCm = 0.45) const;
        FTransform ComputeGridSlotTransform(int32 SlotIndex, double VehicleFrontNoseCm, double NormalUpCm = 51.0) const;

        // Track-relative fall-out kill floor (cm). On flat Silverstone (MinZ=0, Margin=300) equals -300 cm.
        double FallOutFloorZCm() const { return MinZCm - OutOfWorldDropMarginCm; }
        double LocalFallOutFloorZCm(double DistanceCm) const { return ElevationAtStationCm(DistanceCm) - OutOfWorldDropMarginCm; }

        // 960 Hz physics-thread-safe fallback height (m) when no triangle is hit.
        double FallbackHeightM(double WorldXCm, double WorldYCm, bool& bOutCovered) const;

        // Unified longitudinal kerb envelope [0..1] and sinusoidal rumble strength [0..1].
        double KerbEnvelopeAt(double StationCm, double SignedLateralCm, double HalfWidthCm) const;
        double KerbRumbleAt(double StationCm, double SignedLateralCm, double HalfWidthCm) const;

        // Global closest-point projection returning phase in [0, 2*pi) and whether inside road edge.
        bool ProjectOnCircuit(const FVector& PositionCm, double& OutPhaseRad, double* OutStationCm = nullptr) const;

        // 3D overhead rain occlusion [0..1] (0=exposed sky, 1=sheltered directly beneath an overhead
        // bridge deck such as Suzuka Crossover or Monza Sopraelevata). Strictly checks 3D WorldPosCm.Z < SoffitZCm
        // and physical bridge deck footprint (excluding open 95 m approach ramps & open ConcretePitWall).
        float QueryOverheadRainOcclusion(const FVector& WorldPosCm, double StationM = -1.0) const;
    };
}
