#include "TourCircuitDiagram.h"
#include "TourMenuModel.h"
#include "TourMenuStage.h"

#include "../TourDisplay.h"
#include "../Track/CircuitLayout.h"

namespace TourMenu
{
    namespace
    {
        struct FDiagramCache
        {
            TArray<FVector2D> NormPts; // normalized [0..1] in diagram box space
            bool bBuilt = false;

            void EnsureBuilt()
            {
                if (bBuilt) return;
                bBuilt = true;
                const TourCircuit::FLayout Course;
                const int32 N = Course.Line.Num();
                if (N < 16) return;

                constexpr int32 Step = 8;
                TArray<FVector2D> Raw;
                Raw.Reserve(N / Step + 2);
                FVector2D Min(TNumericLimits<double>::Max(), TNumericLimits<double>::Max());
                FVector2D Max(-TNumericLimits<double>::Max(), -TNumericLimits<double>::Max());
                for (int32 I = 0; I < N; I += Step)
                {
                    const FVector2D P(Course.Line[I].X, Course.Line[I].Y);
                    Raw.Add(P);
                    Min = FVector2D::Min(Min, P);
                    Max = FVector2D::Max(Max, P);
                }
                const FVector2D Size = Max - Min;
                const double SpanX = FMath::Max(1., Size.X);
                const double SpanY = FMath::Max(1., Size.Y);
                const FVector2D Center = (Min + Max) * 0.5;
                // Uniform scale to preserve exact geometric proportions of Silverstone GP.
                const double UniformSpan = FMath::Max(SpanX, SpanY * 1.48);

                NormPts.SetNumUninitialized(Raw.Num());
                for (int32 I = 0; I < Raw.Num(); ++I)
                {
                    const FVector2D Rel = Raw[I] - Center;
                    NormPts[I] = FVector2D(Rel.X / UniformSpan, Rel.Y / UniformSpan);
                }

            }
        };

        const FDiagramCache& GetDiagramCache()
        {
            static FDiagramCache Cache;
            Cache.EnsureBuilt();
            return Cache;
        }
    }

    const TArray<FVector2D>& DiagramPoints()
    {
        return GetDiagramCache().NormPts;
    }
}
