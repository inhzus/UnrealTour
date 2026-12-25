#include "TourCircuitDiagram.h"
#include "TourMenuModel.h"
#include "TourMenuStage.h"
#include "../TourDisplay.h"

namespace TourMenu
{
    namespace
    {
        TArray<FVector2D> BuildDiagramPoints(TourTrackRegistry::ETourCircuitId Id)
        {
            TArray<FVector2D> NormPts;
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(Id);
            const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(Id);
            const int32 N = Survey->Line.Num();
            if (N < 16) return NormPts;

            const int32 Step = FMath::Max(1, N / 368);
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
            const double AspectBias = FMath::Max(0.5, Desc.MinimapAspectBias);
            const double UniformSpan = FMath::Max(SpanX, SpanY * AspectBias);

            NormPts.SetNumUninitialized(Raw.Num());
            for (int32 I = 0; I < Raw.Num(); ++I)
            {
                const FVector2D Rel = Raw[I] - Center;
                NormPts[I] = FVector2D(Rel.X / UniformSpan, Rel.Y / UniformSpan);
            }
            return NormPts;
        }
    }

    const TArray<FVector2D>& DiagramPoints(TourTrackRegistry::ETourCircuitId Id)
    {
        static TMap<TourTrackRegistry::ETourCircuitId, TArray<FVector2D>> Cache;
        static FCriticalSection Mutex;
        FScopeLock Lock(&Mutex);
        if (const TArray<FVector2D>* Existing = Cache.Find(Id))
            return *Existing;
        return Cache.Add(Id, BuildDiagramPoints(Id));
    }

    const TArray<FVector2D>& DiagramPoints()
    {
        return DiagramPoints(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    }
}
