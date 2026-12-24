#pragma once

#include "CoreMinimal.h"
#include "ProceduralMeshComponent.h"
#include "TourMenuModel.h"

// Pure geometry builder for the main-menu 3D track relief model.
// Real surveyed circuit data (centreline, surveyed widths, bends) is converted
// to a tabletop diorama at 1:100 scale (1 real metre = 1 display centimetre).
// The relief height is a cosmetic function because the Silverstone survey is
// flat; it is documented in Docs/MainMenu.md and independent of physics.
namespace TourMenu
{
    constexpr double MapDisplayScale = 0.01;
    constexpr double MapWidthExaggeration = 2.2;

    struct FTrackBendVisual
    {
        FString Label;
        double Entry = 0., Exit = 0., SignedAngle = 0.;
        int32 StartIndex = 0, ApexIndex = 0, EndIndex = 0;
        bool bRight = false;
    };

    struct FTrackVisualData
    {
        FString TrackId;
        TArray<FVector2D> Points;      // display cm, centred on the map origin
        TArray<double> HalfWidths;     // display cm visual half width
        TArray<double> RealHalfWidthM;
        double Length = 0.;            // display cm
        TArray<FTrackBendVisual> Bends;
        // Sector boundaries as route fractions; matches FTourTelemetry::SplitOne/Two over Bins.
        double SectorFractions[2] = {178. / 600., 419. / 600.};
        FVector2D BoundsMin = FVector2D::ZeroVector;
        FVector2D BoundsMax = FVector2D::ZeroVector;
        double RealLengthM = 0.;
    };

    // Layout provider registry. Currently only the Silverstone 2024 GP survey
    // is available; a new track adds a branch here (or supplies its own data).
    bool BuildTrackVisualData(const FTrackEntry& Entry, FTrackVisualData& Out);

    struct FMeshSection
    {
        TArray<FVector> Positions;
        TArray<FVector> Normals;
        TArray<FVector2D> UVs;
        TArray<FLinearColor> Colors;
        TArray<FProcMeshTangent> Tangents;
        TArray<int32> Indices;

        int32 AddVertex(const FVector& Position, const FVector& Normal, const FLinearColor& Color,
                        const FVector& Tangent = FVector(1, 0, 0));
        void Tri(int32 A, int32 B, int32 C);
        void Quad(int32 A, int32 B, int32 C, int32 D);
        // Emits the winding whose front face agrees with Outward (needed
        // because M_Car is two-sided and flips normals on back faces).
        void TriFacing(int32 A, int32 B, int32 C, const FVector& Outward);
        void QuadFacing(int32 A, int32 B, int32 C, int32 D, const FVector& Outward);
    };

    struct FMapMesh
    {
        FMeshSection Ground;   // matte terrain, skirt and trees
        FMeshSection Road;     // glossy table, asphalt, road sides
        FMeshSection Kerbs;    // red/white raised kerbs inside bends
        FMeshSection Lines;    // emissive sector edges, dashes, gates, checker, markers, rim
        FMeshSection Accents;  // metallic start/finish gantry
        FVector2D Center = FVector2D::ZeroVector;
        float FitWidth = 0.f, FitHeight = 0.f;
        float MinZ = 0.f, MaxZ = 0.f, TableZ = 0.f;
        TArray<FVector> PulsePath;
        TArray<float> PulseWidths;
        TArray<float> PulseArc;
        float PulseLength = 0.f;

        int32 TriangleCount() const
        {
            return (Ground.Indices.Num() + Road.Indices.Num() + Kerbs.Indices.Num()
                + Lines.Indices.Num() + Accents.Indices.Num()) / 3;
        }
    };

    FMapMesh BuildTrackMapMesh(const FTrackVisualData& Track);
    // Cosmetic terrain relief height (display cm) relative to the map origin.
    float MapHeightAt(double X, double Y);
}
