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
        };

        FDiagramEntry BuildDiagramEntry(TourTrackRegistry::ETourCircuitId Id)
        {
            FDiagramEntry Out;
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(Id);
            const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(Id);
            const int32 N = Survey->Line.Num();
            if (N < 16) return Out;

            // High-density sampling (~1,473 vertices -> 4 m spacing on Silverstone) so tight
            // hairpins and chicanes render silky-smooth without polygonal faceting at native 4K.
            const int32 Step = FMath::Max(1, N / 1473);
            TArray<FVector2D> Raw;
            Raw.Reserve(N / Step + 2);
            FVector2D Min(TNumericLimits<double>::Max(), TNumericLimits<double>::Max());
            FVector2D Max(-TNumericLimits<double>::Max(), -TNumericLimits<double>::Max());
            for (int32 I = 0; I < N; I += Step)
            {
                const FVector2D P(Survey->Line[I].X, Survey->Line[I].Y);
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

            Out.NormPts.SetNumUninitialized(Raw.Num());
            for (int32 I = 0; I < Raw.Num(); ++I)
            {
                const FVector2D Rel = Raw[I] - Center;
                Out.NormPts[I] = FVector2D(Rel.X / UniformSpan, Rel.Y / UniformSpan);
            }

            auto ToNorm = [&](int32 SampleIdx) -> FVector2D
            {
                const int32 Safe = ((SampleIdx % N) + N) % N;
                const FVector2D P(Survey->Line[Safe].X, Survey->Line[Safe].Y);
                return (P - Center) / UniformSpan;
            };

            if (Id == TourTrackRegistry::ETourCircuitId::SilverstoneGP)
            {
                Out.Landmarks = {
                    {TEXT("S/F"),        ToNorm(0),    FVector2D(  0., -18.), true},
                    {TEXT("ABBEY"),      ToNorm(145),  FVector2D( 14., -15.), false},
                    {TEXT("BROOKLANDS"), ToNorm(930),  FVector2D(-62., -12.), false},
                    {TEXT("COPSE"),      ToNorm(1480), FVector2D( 27.,  -3.), false},
                    {TEXT("MAGGOTTS"),   ToNorm(1780), FVector2D( 35.,  12.), false},
                    {TEXT("STOWE"),      ToNorm(2460), FVector2D(  4.,  15.), false},
                    {TEXT("CLUB"),       ToNorm(2780), FVector2D(-28.,  -4.), false},
                };
            }
            else if (Id == TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
            {
                Out.Landmarks = {
                    {TEXT("S/F"),         ToNorm(0),                         FVector2D(-26.,  -2.), true},
                    {TEXT("LA SOURCE"),   ToNorm(Survey->SampleIndex(29000.)), FVector2D(-14., -14.), false},
                    {TEXT("EAU ROUGE"),   ToNorm(Survey->SampleIndex(84000.)), FVector2D( 22., -16.), false},
                    {TEXT("LES COMBES"),  ToNorm(Survey->SampleIndex(225000.)),FVector2D( 24., -14.), false},
                    {TEXT("BRUXELLES"),   ToNorm(Survey->SampleIndex(288000.)),FVector2D( 28.,  12.), false},
                    {TEXT("POUHON"),      ToNorm(Survey->SampleIndex(374000.)),FVector2D(  6., -15.), false},
                    {TEXT("STAVELOT"),    ToNorm(Survey->SampleIndex(498000.)),FVector2D(-38.,   6.), false},
                    {TEXT("BLANCHIMONT"), ToNorm(Survey->SampleIndex(598000.)),FVector2D(-52.,   6.), false},
                    {TEXT("BUS STOP"),    ToNorm(Survey->SampleIndex(669000.)),FVector2D(-42.,  14.), false},
                };
            }
            else
            {
                Out.Landmarks = {
                    {TEXT("S/F"), ToNorm(0), FVector2D(0., -18.), true},
                };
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
}
