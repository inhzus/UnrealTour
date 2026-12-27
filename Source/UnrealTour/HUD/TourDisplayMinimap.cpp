#include "TourDisplayInternal.h"
#include "../Menu/TourCircuitDiagram.h"

namespace TourMinimapCacheInternal
{
    double PointToSegmentDistSq(const FVector2D& P, const FVector2D& A, const FVector2D& B)
    {
        const FVector2D AB = B - A;
        const double LenSq = AB.SizeSquared();
        if (LenSq <= 1.e-18) return FVector2D::DistSquared(P, A);
        const double T = FMath::Clamp(FVector2D::DotProduct(P - A, AB) / LenSq, 0.0, 1.0);
        return FVector2D::DistSquared(P, A + AB * T);
    }

    // Iterative Ramer-Douglas-Peucker curvature-adaptive polyline decimation.
    // Preserves endpoints [FirstIdx .. LastIdx] bit-exactly (LastIdx may equal Count to wrap to 0).
    void DecimateRange(const TArray<FVector2D>& Dense, int32 FirstIdx, int32 LastIdx,
                       double Tolerance, TArray<FVector2D>& Out)
    {
        const int32 Count = Dense.Num();
        const int32 RangeLen = LastIdx - FirstIdx + 1;
        if (Count < 2 || RangeLen <= 1) return;

        auto Sample = [&](int32 Idx) -> const FVector2D&
        {
            return Dense[Idx % Count];
        };

        TArray<uint8> Keep;
        Keep.Init(0, RangeLen);
        Keep[0] = 1;
        Keep[RangeLen - 1] = 1;

        const double TolSq = Tolerance * Tolerance;
        TArray<TPair<int32, int32>> Stack;
        Stack.Reserve(64);
        Stack.Emplace(0, RangeLen - 1);

        while (Stack.Num() > 0)
        {
            const TPair<int32, int32> Seg = Stack.Pop(EAllowShrinking::No);
            const int32 A = Seg.Key;
            const int32 B = Seg.Value;
            if (B <= A + 1) continue;

            const FVector2D& PA = Sample(FirstIdx + A);
            const FVector2D& PB = Sample(FirstIdx + B);
            double BestDistSq = -1.0;
            int32 BestIdx = -1;
            for (int32 K = A + 1; K < B; ++K)
            {
                const double D2 = PointToSegmentDistSq(Sample(FirstIdx + K), PA, PB);
                if (D2 > BestDistSq)
                {
                    BestDistSq = D2;
                    BestIdx = K;
                }
            }
            if (BestIdx >= 0 && BestDistSq > TolSq)
            {
                Keep[BestIdx] = 1;
                Stack.Emplace(A, BestIdx);
                Stack.Emplace(BestIdx, B);
            }
        }

        Out.Reset();
        for (int32 K = 0; K < RangeLen; ++K)
        {
            if (Keep[K]) Out.Add(Sample(FirstIdx + K));
        }
    }

    struct FMapCacheKey
    {
        TourTrackRegistry::ETourCircuitId TrackId = TourTrackRegistry::ETourCircuitId::SilverstoneGP;
        int32 QX = 0;
        int32 QY = 0;
        int32 QW = 0;
        int32 QSec1 = 0;
        bool bCircuitCard = false;

        bool operator==(const FMapCacheKey& O) const
        {
            return TrackId == O.TrackId && QX == O.QX && QY == O.QY && QW == O.QW &&
                QSec1 == O.QSec1 && bCircuitCard == O.bCircuitCard;
        }
        friend uint32 GetTypeHash(const FMapCacheKey& K)
        {
            uint32 H = GetTypeHash(uint8(K.TrackId));
            H = HashCombine(H, GetTypeHash(K.QX));
            H = HashCombine(H, GetTypeHash(K.QY));
            H = HashCombine(H, GetTypeHash(K.QW));
            H = HashCombine(H, GetTypeHash(K.QSec1));
            return HashCombine(H, GetTypeHash(K.bCircuitCard));
        }
    };

    struct FCachedMapPolylines
    {
        TArray<FVector2D> ClosedLoop;
        TArray<FVector2D> Sector1;
        TArray<FVector2D> Sector2;
        TArray<FVector2D> Sector3;
        TArray<FVector2D> OverpassBridgeSegment;
        int32 OverpassSectorIndex = 2; // 0=S1, 1=S2, 2=S3
        FVector2D TickStartA, TickStartB;
        FVector2D Tick1A, Tick1B;
        FVector2D Tick2A, Tick2B;
        TArray<FVector2D> StartChevron;
    };

    const FCachedMapPolylines& GetCachedMapPolylines(
        TourTrackRegistry::ETourCircuitId TrackId, float X, float Y, float W,
        double Sector1Frac, bool bCircuitCard)
    {
        static TMap<FMapCacheKey, FCachedMapPolylines> Cache;
        static FCriticalSection Mutex;
        FScopeLock Lock(&Mutex);

        FMapCacheKey Key;
        Key.TrackId = TrackId;
        Key.QX = FMath::RoundToInt(X * 4.f);
        Key.QY = FMath::RoundToInt(Y * 4.f);
        Key.QW = FMath::RoundToInt(W * 4.f);
        Key.QSec1 = FMath::RoundToInt(Sector1Frac * 10000.0);
        Key.bCircuitCard = bCircuitCard;

        if (const FCachedMapPolylines* Found = Cache.Find(Key))
        {
            return *Found;
        }
        if (Cache.Num() >= 32) Cache.Reset();

        FCachedMapPolylines Entry;
        const TArray<FVector2D>& Dense = TourMenu::DiagramPoints(TrackId);
        const int32 Count = Dense.Num();
        if (Count >= 4)
        {
            const auto& Desc = TourTrackRegistry::ById(TrackId);
            const float MapW = bCircuitCard ? W * 0.86f : W;
            const FVector2D Origin(bCircuitCard ? X - 2.f : X, bCircuitCard ? Y + 5.f : Y);

            const int32 Split1 = FMath::Clamp(int32(FMath::RoundToInt(Sector1Frac * Count)), 2, Count - 3);
            const double Sector2Frac = Desc.SectorFractions[1] > Sector1Frac
                ? Desc.SectorFractions[1]
                : double(FTourTelemetry::SplitTwo) / FTourTelemetry::Bins;
            const int32 Split2 = FMath::Clamp(int32(FMath::RoundToInt(Sector2Frac * Count)), Split1 + 2, Count - 1);

            // Guarantee < 0.12 px chord error at native 4K (2.4x Slate scale).
            const double NormTol = 0.12 / FMath::Max(120.0, double(MapW) * 2.4);

            TArray<FVector2D> NormS1, NormS2, NormS3;
            DecimateRange(Dense, 0, Split1, NormTol, NormS1);
            DecimateRange(Dense, Split1, Split2, NormTol, NormS2);
            DecimateRange(Dense, Split2, Count, NormTol, NormS3);

            auto ToScreen = [&](const TArray<FVector2D>& In, TArray<FVector2D>& Out)
            {
                Out.SetNumUninitialized(In.Num());
                for (int32 I = 0; I < In.Num(); ++I) Out[I] = Origin + In[I] * MapW;
            };
            ToScreen(NormS1, Entry.Sector1);
            ToScreen(NormS2, Entry.Sector2);
            ToScreen(NormS3, Entry.Sector3);

            Entry.ClosedLoop.Reserve(Entry.Sector1.Num() + Entry.Sector2.Num() + Entry.Sector3.Num());
            Entry.ClosedLoop.Append(Entry.Sector1);
            for (int32 I = 1; I < Entry.Sector2.Num(); ++I) Entry.ClosedLoop.Add(Entry.Sector2[I]);
            for (int32 I = 1; I < Entry.Sector3.Num(); ++I) Entry.ClosedLoop.Add(Entry.Sector3[I]);

            int32 BrgFirst = 0, BrgLast = 0;
            if (TourMenu::DiagramOverpassRange(TrackId, BrgFirst, BrgLast))
            {
                TArray<FVector2D> NormBrg;
                DecimateRange(Dense, BrgFirst, BrgLast, NormTol, NormBrg);
                ToScreen(NormBrg, Entry.OverpassBridgeSegment);
                const int32 MidIdx = (BrgFirst + BrgLast) / 2;
                Entry.OverpassSectorIndex = (MidIdx < Split1) ? 0 : ((MidIdx < Split2) ? 1 : 2);
            }

            if (bCircuitCard)
            {
                auto DenseScreen = [&](int32 Idx) -> FVector2D
                {
                    return Origin + Dense[((Idx % Count) + Count) % Count] * MapW;
                };
                auto BuildTick = [&](int32 Idx, float HalfLen, FVector2D& OutA, FVector2D& OutB)
                {
                    const FVector2D Prev = DenseScreen(Idx - 2);
                    const FVector2D Next = DenseScreen(Idx + 2);
                    const FVector2D Dir = (Next - Prev).GetSafeNormal();
                    const FVector2D Perp(-Dir.Y, Dir.X);
                    const FVector2D Mid = DenseScreen(Idx);
                    OutA = Mid - Perp * HalfLen;
                    OutB = Mid + Perp * HalfLen;
                };
                BuildTick(Split1, 6.5f, Entry.Tick1A, Entry.Tick1B);
                BuildTick(Split2, 6.5f, Entry.Tick2A, Entry.Tick2B);
                BuildTick(0, 8.5f, Entry.TickStartA, Entry.TickStartB);

                const int32 ArrowIdx = FMath::Min(Count / 28, Count - 4);
                const FVector2D Tip = DenseScreen(ArrowIdx);
                const FVector2D Dir = (DenseScreen(ArrowIdx + 2) - DenseScreen(ArrowIdx - 2)).GetSafeNormal();
                const FVector2D Perp(-Dir.Y, Dir.X);
                Entry.StartChevron = {Tip - Dir * 6.f + Perp * 4.5f, Tip, Tip - Dir * 6.f - Perp * 4.5f};
            }
        }
        return Cache.Add(Key, MoveTemp(Entry));
    }

    struct FCachedInRaceMinimap
    {
        FVector2D MidPt = FVector2D::ZeroVector;
        double ScaleFit = 1.0;
        TArray<FVector2D> SlateLoop;
        TArray<FVector2D> OverpassBridgeSegment;
    };

    const FCachedInRaceMinimap& GetCachedInRaceMinimap(TourTrackRegistry::ETourCircuitId TrackId)
    {
        static TMap<TourTrackRegistry::ETourCircuitId, FCachedInRaceMinimap> Cache;
        static FCriticalSection Mutex;
        FScopeLock Lock(&Mutex);

        if (const FCachedInRaceMinimap* Found = Cache.Find(TrackId))
        {
            return *Found;
        }

        FCachedInRaceMinimap Entry;
        const TArray<FVector2D>& Pts = TourMenu::DiagramPoints(TrackId);
        const int32 Count = Pts.Num();
        if (Count >= 4)
        {
            constexpr float K = TourHudLayout::DesignToSlate;
            constexpr float BoxX = TourHudLayout::MinimapDesignX; // 1596
            constexpr float BoxY = TourHudLayout::MinimapDesignY; // 162
            constexpr float BoxW = TourHudLayout::MinimapDesignW; // 288
            constexpr float BoxH = TourHudLayout::MinimapDesignH; // 198
            constexpr float FitW = 258.f;
            constexpr float FitH = 174.f;

            FVector2D MinPt(TNumericLimits<double>::Max(), TNumericLimits<double>::Max());
            FVector2D MaxPt(-TNumericLimits<double>::Max(), -TNumericLimits<double>::Max());
            for (const FVector2D& Q : Pts)
            {
                MinPt = FVector2D::Min(MinPt, Q);
                MaxPt = FVector2D::Max(MaxPt, Q);
            }
            const double SpanX = FMath::Max(1.e-4, MaxPt.X - MinPt.X);
            const double SpanY = FMath::Max(1.e-4, MaxPt.Y - MinPt.Y);
            Entry.ScaleFit = FMath::Min(double(FitW) / SpanX, double(FitH) / SpanY);
            Entry.MidPt = (MinPt + MaxPt) * 0.5;
            const FVector2D CenterDesign(double(BoxX) + double(BoxW) * 0.5, double(BoxY) + double(BoxH) * 0.5);

            // Split closed loop in two halves so RDP never sees coincident start/end endpoints.
            // Guarantee < 0.12 px chord error at native 4K (2.0x over 1920x1080 design coords).
            const double NormTol = 0.12 / FMath::Max(100.0, Entry.ScaleFit * 2.0);
            const int32 Half = Count / 2;
            TArray<FVector2D> HalfA, HalfB;
            DecimateRange(Pts, 0, Half, NormTol, HalfA);
            DecimateRange(Pts, Half, Count, NormTol, HalfB);

            auto ToSlate = [&](const FVector2D& Q) -> FVector2D
            {
                const FVector2D D = CenterDesign + (Q - Entry.MidPt) * Entry.ScaleFit;
                return FVector2D(float(D.X) * K, float(D.Y) * K);
            };
            Entry.SlateLoop.Reserve(HalfA.Num() + HalfB.Num());
            for (const FVector2D& Q : HalfA) Entry.SlateLoop.Add(ToSlate(Q));
            for (int32 I = 1; I < HalfB.Num(); ++I) Entry.SlateLoop.Add(ToSlate(HalfB[I]));

            int32 BrgFirst = 0, BrgLast = 0;
            if (TourMenu::DiagramOverpassRange(TrackId, BrgFirst, BrgLast))
            {
                TArray<FVector2D> NormBrg;
                DecimateRange(Pts, BrgFirst, BrgLast, NormTol, NormBrg);
                Entry.OverpassBridgeSegment.Reserve(NormBrg.Num());
                for (const FVector2D& Q : NormBrg) Entry.OverpassBridgeSegment.Add(ToSlate(Q));
            }
        }
        return Cache.Add(TrackId, MoveTemp(Entry));
    }
}

namespace TourUI
{
void FPanel::Map(float X,float Y,float W,double Progress,const TArray<double>* Others,
                 TourTrackRegistry::ETourCircuitId TrackId,double Sector1Frac) const
{
    const auto& P=TourMenu::DiagramPoints(TrackId);
    const int32 Count=P.Num();
    if (Count<4) return;

    const auto& Desc=TourTrackRegistry::ById(TrackId);
    const bool bCircuitCard=(W>200.f && Others==nullptr && Progress<=0.);
    const float MapW=bCircuitCard ? W*0.86f : W;
    const V Origin(bCircuitCard ? X-2.f : X, bCircuitCard ? Y+5.f : Y);

    const TourMinimapCacheInternal::FCachedMapPolylines& Cached =
        TourMinimapCacheInternal::GetCachedMapPolylines(TrackId, X, Y, W, Sector1Frac, bCircuitCard);
    if (Cached.ClosedLoop.Num() < 4) return;

    const float Stroke=bCircuitCard ? 4.2f : (W>150.f ? 3.4f : 2.3f);
    const float Casing=bCircuitCard ? Stroke+4.8f : (W>150.f ? Stroke+3.6f : Stroke+2.6f);
    const C CasingColor=RGB(0x050b14,.95f);
    const C ShoulderColor=RGB(0x2b3a4f,.92f);
    const C Cyan=RGB(0x38bdf8);

    // Subtle technical header inside the dedicated 4K Circuit Layout card.
    if (bCircuitCard)
    {
        Text(X-148.f,Y-108.f,TourLoc::Pick(TEXT("CIRCUIT LAYOUT"),TEXT("\u8D5B\u9053\u5E03\u5C40")),10,Lime,150);
        TourMenu::FTrackEntry DirEntry;
        DirEntry.CircuitId = TrackId;
        DirEntry.Direction = (Desc.Direction && *Desc.Direction) ? FString(Desc.Direction) : FString(TEXT("Clockwise"));
        const FString DirTag = TourLoc::IsChinese()
            ? TourMenu::LocalizedTrackDirection(DirEntry)
            : DirEntry.Direction.ToUpper();
        Text(X+148.f-68.f,Y-108.f,DirTag,9,Mist,72);
    }

    // Pass 1: High-contrast dark backing casing so the circuit ribbon pops off frosted glass.
    Path(TArray<V>(Cached.ClosedLoop),CasingColor,Casing,0);
    if (W>150.f)
    {
        Path(TArray<V>(Cached.ClosedLoop),ShoulderColor,Stroke+1.8f,0);
    }

    const bool bHasBridge = !Cached.OverpassBridgeSegment.IsEmpty();
    const int32 BridgeDepthBias = bHasBridge ? 2 : 0;

    // Pass 2: Bold DPI-scaled track ribbon (3-sector color coding on Circuit card; crisp high-contrast on mini/HUD).
    if (bCircuitCard)
    {
        Path(TArray<V>(Cached.Sector1),Lime,Stroke,1);
        Path(TArray<V>(Cached.Sector2),Amber,Stroke,1);
        Path(TArray<V>(Cached.Sector3),Cyan,Stroke,1);

        if (bHasBridge)
        {
            const C OverpassCol = (Cached.OverpassSectorIndex == 0) ? Lime : ((Cached.OverpassSectorIndex == 1) ? Amber : Cyan);
            Path(TArray<V>(Cached.OverpassBridgeSegment),CasingColor,Casing+2.5f,2);
            Path(TArray<V>(Cached.OverpassBridgeSegment),OverpassCol,Stroke,3);
        }

        // Crisp sector split gate ticks perpendicular to the surveyed centerline.
        auto EmitTick=[&](const V& A,const V& B,float Thick,C Color)
        {
            Path({A,B},CasingColor,Thick+2.4f,1+BridgeDepthBias);
            Path({A,B},Color,Thick,2+BridgeDepthBias);
        };
        EmitTick(Cached.Tick1A,Cached.Tick1B,2.2f,Paper);
        EmitTick(Cached.Tick2A,Cached.Tick2B,2.2f,Paper);
        EmitTick(Cached.TickStartA,Cached.TickStartB,2.8f,Paper);

        // Subtle direction chevron just past the Start/Finish line.
        if (Cached.StartChevron.Num()==3)
        {
            Path(TArray<V>(Cached.StartChevron),Lime,2.0f,2+BridgeDepthBias);
        }

        // Surveyed corner callouts (cleanly offset outside the circuit ribbon).
        for (const TourMenu::FDiagramLandmark& Lm : TourMenu::DiagramLandmarks(TrackId))
        {
            const V Pos=Origin+Lm.NormPos*MapW+Lm.Offset;
            Text(Pos.X,Pos.Y,Lm.Label,Lm.bHighlight?9:8,Lm.bHighlight?Lime:Mist,76,true);
        }

        // Compact 3-sector legend nestled cleanly above the footer divider.
        const float LegY=Y+109.f;
        struct FLegItem { float LX; const TCHAR* Name; C Col; };
        const FLegItem Leg[]={{X+14.f,TEXT("S1"),Lime},{X+62.f,TEXT("S2"),Amber},{X+110.f,TEXT("S3"),Cyan}};
        for (const FLegItem& Item : Leg)
        {
            Box(Item.LX-13.f,LegY-2.f,10.f,4.f,Item.Col,2,2+BridgeDepthBias);
            Text(Item.LX+1.f,LegY,Item.Name,8,Mist,24);
        }
    }
    else
    {
        Path(TArray<V>(Cached.ClosedLoop),Paper,Stroke,1);
        Path(TArray<V>(Cached.Sector1),Lime,Stroke+0.35f,1);
        if (bHasBridge)
        {
            Path(TArray<V>(Cached.OverpassBridgeSegment),CasingColor,Casing+2.5f,2);
            Path(TArray<V>(Cached.OverpassBridgeSegment),Paper,Stroke,3);
        }
    }

    // Start/Finish or live player/AI position markers (O(1) lookup on dense surveyed points).
    const V Dot=Origin+P[FMath::Clamp(int32(Progress*Count),0,Count-1)]*MapW;
    if (Others)
    {
        for (double Op : *Others)
        {
            const V OpDot=Origin+P[FMath::Clamp(int32(Op*Count),0,Count-1)]*MapW;
            Box(OpDot.X-4.5f,OpDot.Y-4.5f,9.f,9.f,Ink,4,2+BridgeDepthBias);
            Box(OpDot.X-2.8f,OpDot.Y-2.8f,5.6f,5.6f,Mist,3,3+BridgeDepthBias);
        }
    }
    const float DotR=bCircuitCard ? 5.5f : (W>150.f ? 5.5f : 5.f);
    Box(Dot.X-DotR-1.8f,Dot.Y-DotR-1.8f,(DotR+1.8f)*2.f,(DotR+1.8f)*2.f,Ink,int(DotR+2.f),2+BridgeDepthBias);
    Box(Dot.X-DotR,Dot.Y-DotR,DotR*2.f,DotR*2.f,Lime,int(DotR),3+BridgeDepthBias);
}

void FPanel::DrawMinimap(const ATourDriver& Car,const ATourDriver* View) const
{
    if (Car.bStraight || Car.Route.Length <= 0.) return;
    const TourTrackRegistry::ETourCircuitId TrackId = Car.ActiveTrackId();
    const auto& Pts = TourMenu::DiagramPoints(TrackId);
    const int32 Count = Pts.Num();
    if (Count < 4) return;

    constexpr float K = TourHudLayout::DesignToSlate;
    constexpr float BoxX = TourHudLayout::MinimapDesignX; // 1596
    constexpr float BoxY = TourHudLayout::MinimapDesignY; // 162
    constexpr float BoxW = TourHudLayout::MinimapDesignW; // 288
    constexpr float BoxH = TourHudLayout::MinimapDesignH; // 198

    FScopedClip Clip(*this, BoxX, BoxY, BoxW, BoxH);

    const TourMinimapCacheInternal::FCachedInRaceMinimap& Cached =
        TourMinimapCacheInternal::GetCachedInRaceMinimap(TrackId);
    if (Cached.SlateLoop.Num() < 4) return;

    const FVector2D CenterDesign(double(BoxX) + double(BoxW) * 0.5, double(BoxY) + double(BoxH) * 0.5);
    auto ToSlate = [&](const FVector2D& Q) -> V
    {
        const FVector2D D = CenterDesign + (Q - Cached.MidPt) * Cached.ScaleFit;
        return V(float(D.X) * K, float(D.Y) * K);
    };

    // Closed 3 px paper line over 8 px ink casing; zero plate, legend, headings or sector rainbow.
    Path(TArray<V>(Cached.SlateLoop), HudInk, 8.f * K, 0);
    Path(TArray<V>(Cached.SlateLoop), HudPaper, 3.f * K, 1);

    const bool bHasBridge = !Cached.OverpassBridgeSegment.IsEmpty();
    if (bHasBridge)
    {
        Path(TArray<V>(Cached.OverpassBridgeSegment), HudInk, (8.f + 2.5f) * K, 2);
        Path(TArray<V>(Cached.OverpassBridgeSegment), HudPaper, 3.f * K, 3);
    }

    auto SampleCarSlatePos = [&](const ATourDriver* Driver) -> V
    {
        double Frac = FMath::Fmod(Driver->Lap.Previous / Car.Route.Length, 1.0);
        if (Frac < 0.0) Frac += 1.0;
        const int32 Idx = FMath::Clamp(int32(Frac * double(Count)), 0, Count - 1);
        return ToSlate(Pts[Idx]);
    };

    // Draw cars Z-sorted (lower Z first, higher Z on top) when a 3D Figure-8 crossover is active
    // so overpass cars cleanly draw over underpass cars; on non-crossing tracks keep exact legacy
    // depth order (other cars first, focus car last on top).
    if (bHasBridge)
    {
        struct FMinimapCarDot
        {
            const ATourDriver* Driver = nullptr;
            double ZCm = 0.0;
            bool bIsFocus = false;
        };
        TArray<FMinimapCarDot, TInlineAllocator<16>> Dots;
        if (Car.IsMultiCarSession())
        {
            for (int32 I = 0; I < Car.GetRaceCarCount(); ++I)
            {
                const ATourDriver* D = Car.GetRaceCar(I);
                if (!D) continue;
                Dots.Add({D, D->GetActorLocation().Z, D == View});
            }
        }
        else if (View)
        {
            Dots.Add({View, View->GetActorLocation().Z, true});
        }
        Dots.Sort([](const FMinimapCarDot& A, const FMinimapCarDot& B)
        {
            if (FMath::Abs(A.ZCm - B.ZCm) > 50.0) return A.ZCm < B.ZCm;
            return !A.bIsFocus && B.bIsFocus;
        });
        int32 Depth = 4;
        for (const FMinimapCarDot& Dot : Dots)
        {
            const V Pos = SampleCarSlatePos(Dot.Driver);
            const float OutR = Dot.bIsFocus ? (9.f * K) : (6.5f * K);
            const float InR  = Dot.bIsFocus ? (7.f * K) : (4.5f * K);
            const C FillCol  = Dot.bIsFocus ? HudFocus : HudIce;
            CircleFill(Pos.X, Pos.Y, OutR, HudInk, Depth);
            CircleFill(Pos.X, Pos.Y, InR, FillCol, Depth + 1);
            Depth += 2;
        }
        return;
    }

    // Draw other cars first (radius 4.5 ice, 2 px ink outline), then focus car last (radius 7 lime, 2 px ink outline).
    // Use distinct Slate depths for ink outline vs fill so Slate batching can never sort an outline over its dot.
    if (Car.IsMultiCarSession())
    {
        const auto& Rows = Car.GetStandings();
        if (Rows.Num() > 0)
        {
            for (int32 I = Rows.Num() - 1; I >= 0; --I)
            {
                const ATourDriver* Other = Car.GetRaceCar(Rows[I].CarIndex);
                if (!Other || Other == View) continue;
                const V Pos = SampleCarSlatePos(Other);
                CircleFill(Pos.X, Pos.Y, 6.5f * K, HudInk, 2);
                CircleFill(Pos.X, Pos.Y, 4.5f * K, HudIce, 3);
            }
        }
        else
        {
            for (int32 I = 0; I < Car.GetRaceCarCount(); ++I)
            {
                const ATourDriver* Other = Car.GetRaceCar(I);
                if (!Other || Other == View) continue;
                const V Pos = SampleCarSlatePos(Other);
                CircleFill(Pos.X, Pos.Y, 6.5f * K, HudInk, 2);
                CircleFill(Pos.X, Pos.Y, 4.5f * K, HudIce, 3);
            }
        }
    }

    const V FocusPos = SampleCarSlatePos(View);
    CircleFill(FocusPos.X, FocusPos.Y, 9.f * K, HudInk, 4);
    CircleFill(FocusPos.X, FocusPos.Y, 7.f * K, HudFocus, 5);
}
}
