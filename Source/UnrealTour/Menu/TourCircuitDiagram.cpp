#include "TourCircuitDiagram.h"
#include "TourMenuModel.h"
#include "TourMenuStage.h"
#include "../TourDisplay.h"

namespace TourMenu
{
    namespace
    {
        struct FDiagramEntry
        {
            TArray<FVector2D> NormPts;
            TArray<FDiagramLandmark> Landmarks;
            bool bHasOverpass = false;
            int32 OverpassFirstIdx = 0;
            int32 OverpassLastIdx = 0;
            FVector2D RotCenter = FVector2D::ZeroVector;
            double WorldUniformSpan = 1.0;
            double RotCos = 1.0;
            double RotSin = 0.0;
        };

        // Rotates world XY (X=East, Y=South -> Y-down Slate canvas) by AngleDeg in standard
        // math convention (+CCW / -CW): -90 deg maps North (-Y) -> Right (+X) and South (+Y) -> Left (-X),
        // preserving clockwise circuit direction and matching 3D Helicopter Overview L->R polarity.
        FVector2D RotateDiagramXY(const FVector2D& P, double CosA, double SinA)
        {
            return FVector2D(P.X * CosA + P.Y * SinA, -P.X * SinA + P.Y * CosA);
        }

        FDiagramEntry BuildDiagramEntry(TourTrackRegistry::ETourCircuitId Id)
        {
            FDiagramEntry Out;
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(Id);
            const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(Id);
            const int32 N = Survey->Line.Num();
            if (N < 16) return Out;

            const bool bRotate = !FMath::IsNearlyZero(Desc.DiagramRotationDeg, 1.e-6);
            const double RotRad = bRotate ? FMath::DegreesToRadians(Desc.DiagramRotationDeg) : 0.0;
            const double CosA = bRotate ? FMath::Cos(RotRad) : 1.0;
            const double SinA = bRotate ? FMath::Sin(RotRad) : 0.0;

            // High-density sampling (~1,473 vertices -> 4 m spacing on Silverstone) so tight
            // hairpins and chicanes render silky-smooth without polygonal faceting at native 4K.
            const int32 Step = FMath::Max(1, N / 1473);
            TArray<FVector2D> Raw;
            Raw.Reserve(N / Step + 2);
            FVector2D Min(TNumericLimits<double>::Max(), TNumericLimits<double>::Max());
            FVector2D Max(-TNumericLimits<double>::Max(), -TNumericLimits<double>::Max());
            for (int32 I = 0; I < N; I += Step)
            {
                const FVector2D P = RotateDiagramXY(FVector2D(Survey->Line[I].X, Survey->Line[I].Y), CosA, SinA);
                Raw.Add(P);
                Min = FVector2D::Min(Min, P);
                Max = FVector2D::Max(Max, P);
            }
            const FVector2D Size = Max - Min;
            const double SpanX = FMath::Max(1., Size.X);
            const double SpanY = FMath::Max(1., Size.Y);
            const FVector2D Center = (Min + Max) * 0.5;
            const double AspectBias = FMath::Max(1.32, Desc.MinimapAspectBias);
            const double UniformSpan = FMath::Max(SpanX, SpanY * AspectBias);
            Out.RotCenter = Center;
            Out.WorldUniformSpan = UniformSpan;
            Out.RotCos = CosA;
            Out.RotSin = SinA;

            Out.NormPts.SetNumUninitialized(Raw.Num());
            for (int32 I = 0; I < Raw.Num(); ++I)
            {
                const FVector2D Rel = Raw[I] - Center;
                Out.NormPts[I] = FVector2D(Rel.X / UniformSpan, Rel.Y / UniformSpan);
            }

            auto ToNorm = [&](int32 SampleIdx) -> FVector2D
            {
                const int32 Safe = ((SampleIdx % N) + N) % N;
                const FVector2D P = RotateDiagramXY(FVector2D(Survey->Line[Safe].X, Survey->Line[Safe].Y), CosA, SinA);
                return (P - Center) / UniformSpan;
            };

            if (!Desc.DiagramLandmarks.IsEmpty())
            {
                Out.Landmarks.Reserve(Desc.DiagramLandmarks.Num());
                for (const TourTrackRegistry::FDiagramLandmarkSpec& Spec : Desc.DiagramLandmarks)
                {
                    const int32 SampleIdx = (Spec.StationM > 1.e-3) ? Survey->SampleIndex(Spec.StationM * 100.0) : 0;
                    Out.Landmarks.Add({Spec.Label, ToNorm(SampleIdx), Spec.Offset, Spec.bHighlight});
                }
            }
            else
            {
                Out.Landmarks = {
                    {TEXT("S/F"), ToNorm(0), FVector2D(0., -18.), true},
                };
            }

            if (Survey->Crossover.bActive && Survey->LengthCm > 100.0 && Out.NormPts.Num() >= 8)
            {
                const double LengthM = Survey->LengthCm * 0.01;
                const double StartM = FMath::Clamp(Survey->Crossover.OverpassStartM - MinimapOverpassMarginM, 0.0, LengthM);
                const double EndM = FMath::Clamp(Survey->Crossover.OverpassEndM + MinimapOverpassMarginM, 0.0, LengthM);
                const int32 PtCount = Out.NormPts.Num();
                const int32 First = FMath::Clamp(FMath::FloorToInt((StartM / LengthM) * double(PtCount)), 0, PtCount - 2);
                const int32 Last = FMath::Clamp(FMath::CeilToInt((EndM / LengthM) * double(PtCount)), First + 1, PtCount - 1);
                if (Last > First)
                {
                    Out.bHasOverpass = true;
                    Out.OverpassFirstIdx = First;
                    Out.OverpassLastIdx = Last;
                }
            }
            return Out;
        }

        const FDiagramEntry& GetDiagramEntry(TourTrackRegistry::ETourCircuitId Id)
        {
            static TMap<TourTrackRegistry::ETourCircuitId, FDiagramEntry> Cache;
            static FCriticalSection Mutex;
            FScopeLock Lock(&Mutex);
            if (const FDiagramEntry* Existing = Cache.Find(Id))
                return *Existing;
            return Cache.Add(Id, BuildDiagramEntry(Id));
        }
    }

    const TArray<FVector2D>& DiagramPoints(TourTrackRegistry::ETourCircuitId Id)
    {
        return GetDiagramEntry(Id).NormPts;
    }

    const TArray<FVector2D>& DiagramPoints()
    {
        return DiagramPoints(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    }

    const TArray<FDiagramLandmark>& DiagramLandmarks(TourTrackRegistry::ETourCircuitId Id)
    {
        return GetDiagramEntry(Id).Landmarks;
    }

    const TArray<FDiagramLandmark>& DiagramLandmarks()
    {
        return DiagramLandmarks(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    }

    bool DiagramOverpassRange(TourTrackRegistry::ETourCircuitId Id, int32& OutFirstIdx, int32& OutLastIdx)
    {
        const FDiagramEntry& E = GetDiagramEntry(Id);
        if (!E.bHasOverpass) return false;
        OutFirstIdx = E.OverpassFirstIdx;
        OutLastIdx = E.OverpassLastIdx;
        return true;
    }

    bool DiagramWorldToNorm(TourTrackRegistry::ETourCircuitId Id, const FVector2D& WorldXY, FVector2D& OutNorm)
    {
        const FDiagramEntry& E = GetDiagramEntry(Id);
        if (E.NormPts.IsEmpty() || E.WorldUniformSpan <= 1.e-3)
        {
            OutNorm = FVector2D::ZeroVector;
            return false;
        }
        const FVector2D RotXY = RotateDiagramXY(WorldXY, E.RotCos, E.RotSin);
        OutNorm = (RotXY - E.RotCenter) / E.WorldUniformSpan;
        return true;
    }

    FVector2D RotateWorldVectorToDiagram(TourTrackRegistry::ETourCircuitId Id, const FVector2D& WorldVec)
    {
        const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(Id);
        if (FMath::IsNearlyZero(Desc.DiagramRotationDeg, 1.e-6))
        {
            return WorldVec;
        }
        const double RotRad = FMath::DegreesToRadians(Desc.DiagramRotationDeg);
        return RotateDiagramXY(WorldVec, FMath::Cos(RotRad), FMath::Sin(RotRad));
    }
}
