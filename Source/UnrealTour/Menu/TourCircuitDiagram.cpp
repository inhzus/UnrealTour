#include "TourCircuitDiagram.h"
#include "TourMenuModel.h"
#include "TourMenuStage.h"
#include "../TourDisplayMenu.h"
#include "../TourDisplay.h"
#include "../Track/CircuitLayout.h"

namespace TourMenu
{
    namespace
    {
        struct FDiagramCache
        {
            TArray<FVector2D> NormPts; // normalized [0..1] in diagram box space
            FVector2D StartDir = FVector2D(1., 0.);
            FVector2D StartPerp = FVector2D(0., 1.);
            int32 Split1Idx = 0;
            int32 Split2Idx = 0;
            struct FCornerPin { const TCHAR* Label; int32 SampleIdx; FVector2D OffsetPx; };
            TArray<FCornerPin> Pins;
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

                const int32 M = NormPts.Num();
                Split1Idx = FMath::Clamp(FMath::RoundToInt(double(FTourTelemetry::SplitOne) / FTourTelemetry::Bins * M), 1, M - 2);
                Split2Idx = FMath::Clamp(FMath::RoundToInt(double(FTourTelemetry::SplitTwo) / FTourTelemetry::Bins * M), 1, M - 2);

                StartDir = (NormPts[1] - NormPts[M - 1]).GetSafeNormal();
                StartPerp = FVector2D(-StartDir.Y, StartDir.X);

                auto ToIdx = [M](double StationM) -> int32
                {
                    return FMath::Clamp(int32(FMath::RoundToInt((StationM / 5891.) * M)), 0, M - 1);
                };
                // Key iconic Silverstone corners with clean non-overlapping label offsets.
                Pins = {
                    {TEXT("ABBEY"),      ToIdx(280.),  FVector2D( 12., -17.)},
                    {TEXT("BROOKLANDS"), ToIdx(1850.), FVector2D(-60., -20.)},
                    {TEXT("COPSE"),      ToIdx(2960.), FVector2D( 25.,  -8.)},
                    {TEXT("MAGGOTTS"),   ToIdx(3650.), FVector2D( 34.,  13.)},
                    {TEXT("STOWE"),      ToIdx(4930.), FVector2D(  0.,  17.)},
                    {TEXT("CLUB"),       ToIdx(5580.), FVector2D(-28.,  -6.)},
                };
            }
        };

        const FDiagramCache& GetDiagramCache()
        {
            static FDiagramCache Cache;
            Cache.EnsureBuilt();
            return Cache;
        }
    }

    void DrawCircuitDiagram(const FSurface& U, const FMenuState& State, const ATourMenuStage* Stage)
    {
        const FDiagramCache& Cache = GetDiagramCache();
        if (Cache.NormPts.Num() < 8) return;

        // 1) Top-left live camera caption pill over the open 3D Silverstone hero stage.
        if (Stage)
        {
            const FString Caption = Stage->GetCircuitCameraCaption();
            const float PillX = 514.f, PillY = 172.f, PillW = 468.f, PillH = 36.f;
            U.Round(PillX, PillY, PillW, PillH, 10.f, Color(0.006f, 0.008f, 0.014f, 0.82f));
            U.Round(PillX, PillY, PillW, 1.f, 1.f, Edge);
            U.Pill(PillX + 14.f, PillY + 13.f, 10.f, 10.f, Accent);
            U.Text(Caption, PillX + 34.f, PillY + 18.f, 12.5f, Paper, BoldFace);
        }

        // 2) GT7-style floating dark-glass vector circuit layout card (bottom-right of hero stage).
        const float CardX = 1148.f, CardY = 304.f, CardW = 392.f, CardH = 324.f;
        U.Round(CardX, CardY + 5.f, CardW, CardH, 16.f, Color(0.002f, 0.002f, 0.004f, 0.35f));
        U.Round(CardX, CardY, CardW, CardH, 16.f, Color(0.75f, 0.84f, 1.0f, 0.22f));
        U.Round(CardX + 1.f, CardY + 1.f, CardW - 2.f, CardH - 2.f, 15.f, Color(0.008f, 0.010f, 0.016f, 0.86f));
        U.Box(CardX + 18.f, CardY, CardW - 36.f, 1.f, Color(0.90f, 0.94f, 1.0f, 0.28f));

        // Micro-header
        const FTrackEntry& Track = GetTrack(State);
        U.Text(TEXT("CIRCUIT LAYOUT"), CardX + 20.f, CardY + 24.f, 12.f, Accent, BoldFace);
        U.Text(FString::Printf(TEXT("%.3f KM  •  %d TURNS"), Track.LengthM / 1000., Track.CornerCount),
               CardX + CardW - 188.f, CardY + 24.f, 11.5f, Soft, BoldFace);
        U.Box(CardX + 18.f, CardY + 42.f, CardW - 36.f, 1.f, Rule);

        // Subtle technical blueprint grid inside diagram area
        const float MapL = CardX + 18.f, MapT = CardY + 48.f, MapW = CardW - 36.f, MapH = 228.f;
        const Color GridCol(0.55f, 0.65f, 0.82f, 0.06f);
        for (int32 Gx = 1; Gx < 6; ++Gx)
            U.Box(MapL + MapW * Gx / 6.f, MapT + 4.f, 1.f, MapH - 8.f, GridCol);
        for (int32 Gy = 1; Gy < 4; ++Gy)
            U.Box(MapL + 4.f, MapT + MapH * Gy / 4.f, MapW - 8.f, 1.f, GridCol);

        const float Scale = MapW * 0.74f;
        const FVector2D Origin(MapL + MapW * 0.48f, MapT + MapH * 0.52f);
        auto ToScreen = [&](const FVector2D& Norm)
        {
            return Origin + FVector2D(float(Norm.X) * Scale, float(Norm.Y) * Scale);
        };

        const int32 M = Cache.NormPts.Num();
        const Color SectorCol[3] = {
            Color(0.94f, 0.96f, 1.00f, 1.0f), // S1 Pearl White
            Color(1.00f, 0.48f, 0.08f, 1.0f), // S2 Motorsport Amber
            Color(0.32f, 0.76f, 1.00f, 1.0f), // S3 Electric Ice-Blue
        };

        // Pass 1: Crisp dark casing silhouette for legibility over the blueprint grid
        const Color Casing(0.003f, 0.004f, 0.008f, 0.92f);
        for (int32 I = 0; I < M; ++I)
        {
            const FVector2D A = ToScreen(Cache.NormPts[I]);
            const FVector2D B = ToScreen(Cache.NormPts[(I + 1) % M]);
            U.Line(A.X, A.Y, B.X, B.Y, Casing, 8.2f);
        }

        // Pass 2: Sector-colored crisp vector circuit ribbon
        for (int32 I = 0; I < M; ++I)
        {
            const int32 Sector = (I >= Cache.Split2Idx) ? 2 : (I >= Cache.Split1Idx ? 1 : 0);
            const FVector2D A = ToScreen(Cache.NormPts[I]);
            const FVector2D B = ToScreen(Cache.NormPts[(I + 1) % M]);
            U.Line(A.X, A.Y, B.X, B.Y, SectorCol[Sector], 3.8f);
        }

        // Sector split ticks
        auto DrawSplitTick = [&](int32 Idx, const Color& C)
        {
            const FVector2D P = ToScreen(Cache.NormPts[Idx]);
            const FVector2D Dir = (ToScreen(Cache.NormPts[(Idx + 1) % M]) - ToScreen(Cache.NormPts[(Idx + M - 1) % M])).GetSafeNormal();
            const FVector2D Perp(-Dir.Y, Dir.X);
            U.Line(P.X - Perp.X * 7.f, P.Y - Perp.Y * 7.f, P.X + Perp.X * 7.f, P.Y + Perp.Y * 7.f, C, 2.4f);
        };
        DrawSplitTick(Cache.Split1Idx, SectorCol[1]);
        DrawSplitTick(Cache.Split2Idx, SectorCol[2]);

        // Start/Finish bar + clockwise direction chevron
        {
            const FVector2D SF = ToScreen(Cache.NormPts[0]);
            const FVector2D Perp(float(Cache.StartPerp.X), float(Cache.StartPerp.Y));
            const FVector2D Fwd(float(Cache.StartDir.X), float(Cache.StartDir.Y));
            U.Line(SF.X - Perp.X * 9.f, SF.Y - Perp.Y * 9.f, SF.X + Perp.X * 9.f, SF.Y + Perp.Y * 9.f, Accent, 3.6f);
            U.Line(SF.X - Perp.X * 5.f, SF.Y - Perp.Y * 5.f, SF.X + Perp.X * 5.f, SF.Y + Perp.Y * 5.f, Paper, 2.0f);
            const FVector2D Tip = SF + Fwd * 16.f;
            U.Line(Tip.X, Tip.Y, Tip.X - Fwd.X * 6.f + Perp.X * 4.5f, Tip.Y - Fwd.Y * 6.f + Perp.Y * 4.5f, Accent, 2.4f);
            U.Line(Tip.X, Tip.Y, Tip.X - Fwd.X * 6.f - Perp.X * 4.5f, Tip.Y - Fwd.Y * 6.f - Perp.Y * 4.5f, Accent, 2.4f);
            U.Text(TEXT("S/F"), SF.X - Perp.X * 16.f - 10.f, SF.Y - Perp.Y * 16.f - 2.f, 10.5f, Accent, BoldFace);
        }

        // Animated glowing lap progress comet gliding around the vector layout
        {
            const double Clock = Stage ? Stage->GetStageClock() : State.Clock;
            const double Frac = FMath::Frac(Clock / 14.0);
            const double ExactIdx = Frac * M;
            // Comet trail (10 trailing segments)
            for (int32 T = 10; T >= 1; --T)
            {
                const int32 I0 = ((int32(ExactIdx) - T) % M + M) % M;
                const int32 I1 = (I0 + 1) % M;
                const float Alpha = (1.f - float(T) / 11.f) * 0.75f;
                const FVector2D A = ToScreen(Cache.NormPts[I0]);
                const FVector2D B = ToScreen(Cache.NormPts[I1]);
                U.Line(A.X, A.Y, B.X, B.Y, Color(1.0f, 0.86f, 0.45f, Alpha), 5.0f * (1.f - float(T) / 14.f));
            }
            const int32 Head0 = int32(ExactIdx) % M;
            const int32 Head1 = (Head0 + 1) % M;
            const float Alpha = float(ExactIdx - FMath::FloorToDouble(ExactIdx));
            const FVector2D Head = FMath::Lerp(ToScreen(Cache.NormPts[Head0]), ToScreen(Cache.NormPts[Head1]), Alpha);
            U.Pill(Head.X - 5.5f, Head.Y - 5.5f, 11.f, 11.f, Color(1.0f, 0.56f, 0.10f, 0.55f));
            U.Pill(Head.X - 3.0f, Head.Y - 3.0f, 6.f, 6.f, Paper);
        }

        // Key iconic Silverstone corner callouts
        for (const FDiagramCache::FCornerPin& Pin : Cache.Pins)
        {
            const FVector2D P = ToScreen(Cache.NormPts[Pin.SampleIdx]);
            const FVector2D L = P + Pin.OffsetPx;
            U.Pill(P.X - 2.5f, P.Y - 2.5f, 5.f, 5.f, Paper);
            U.Text(Pin.Label, L.X, L.Y, 10.f, Color(0.84f, 0.88f, 0.95f, 0.92f), BoldFace, true);
        }

        // Bottom sector legend footer inside diagram card
        const float LegY = CardY + CardH - 26.f;
        U.Box(CardX + 18.f, LegY - 16.f, CardW - 36.f, 1.f, Rule);
        const TCHAR* SectorNames[3] = {TEXT("SECTOR 1"), TEXT("SECTOR 2"), TEXT("SECTOR 3")};
        for (int32 S = 0; S < 3; ++S)
        {
            const float LX = CardX + 22.f + S * 118.f;
            U.Round(LX, LegY - 3.f, 14.f, 5.f, 2.f, SectorCol[S]);
            U.Text(SectorNames[S], LX + 21.f, LegY, 11.f, Soft, BoldFace);
        }
    }
}
