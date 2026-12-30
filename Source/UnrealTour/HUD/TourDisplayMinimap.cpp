#include "TourDisplayInternal.h"
#include "../Menu/TourCircuitDiagram.h"
#include "../Menu/TourMenuSafeFrame.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#endif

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
            const FVector2D Origin(X, Y);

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
        TArray<FVector2D> SectorLoops[TourCircuitSignals::SectorCount];
        TArray<FVector2D> OverpassBridgeSegment;
        int32 OverpassSectorIndex = 2; // 0=S1, 1=S2, 2=S3
        TArray<FVector2D> StartTick;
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
            constexpr float FitW = TourUI::MinimapWindHud::TrackFitDesignW; // 312 (full centered width)
            constexpr float FitH = TourUI::MinimapWindHud::TrackFitDesignH; // 168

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
            const FVector2D CenterDesign{
                static_cast<double>(TourUI::MinimapWindHud::TrackCenterDesignX),
                static_cast<double>(TourUI::MinimapWindHud::TrackCenterDesignY)};

            const auto& Desc = TourTrackRegistry::ById(TrackId);
            const double Sector1Frac = (Desc.SectorFractions[0] > 0.05 && Desc.SectorFractions[0] < 0.90)
                ? Desc.SectorFractions[0]
                : (double(FTourTelemetry::SplitOne) / double(FTourTelemetry::Bins));
            const double Sector2Frac = (Desc.SectorFractions[1] > Sector1Frac + 0.05 && Desc.SectorFractions[1] < 0.98)
                ? Desc.SectorFractions[1]
                : (double(FTourTelemetry::SplitTwo) / double(FTourTelemetry::Bins));
            const int32 Split1 = FMath::Clamp(int32(FMath::RoundToInt(Sector1Frac * Count)), 2, Count - 3);
            const int32 Split2 = FMath::Clamp(int32(FMath::RoundToInt(Sector2Frac * Count)), Split1 + 2, Count - 1);

            // Split closed loop along true FIA sector boundaries so RDP never sees coincident start/end
            // endpoints AND sector yellow-flag highlights share bit-exact vertices with SlateLoop.
            // Guarantee < 0.12 px chord error at native 4K (2.0x over 1920x1080 design coords).
            const double NormTol = 0.12 / FMath::Max(100.0, Entry.ScaleFit * 2.0);
            TArray<FVector2D> NormS1, NormS2, NormS3;
            DecimateRange(Pts, 0, Split1, NormTol, NormS1);
            DecimateRange(Pts, Split1, Split2, NormTol, NormS2);
            DecimateRange(Pts, Split2, Count, NormTol, NormS3);

            auto ToSlate = [&](const FVector2D& Q) -> FVector2D
            {
                const FVector2D D = CenterDesign + (Q - Entry.MidPt) * Entry.ScaleFit;
                return FVector2D(float(D.X) * K, float(D.Y) * K);
            };
            auto ConvertSector = [&](const TArray<FVector2D>& In, TArray<FVector2D>& Out)
            {
                Out.Reserve(In.Num());
                for (const FVector2D& Q : In) Out.Add(ToSlate(Q));
            };
            ConvertSector(NormS1, Entry.SectorLoops[0]);
            ConvertSector(NormS2, Entry.SectorLoops[1]);
            ConvertSector(NormS3, Entry.SectorLoops[2]);

            Entry.SlateLoop.Reserve(Entry.SectorLoops[0].Num() + Entry.SectorLoops[1].Num() + Entry.SectorLoops[2].Num());
            Entry.SlateLoop.Append(Entry.SectorLoops[0]);
            for (int32 I = 1; I < Entry.SectorLoops[1].Num(); ++I) Entry.SlateLoop.Add(Entry.SectorLoops[1][I]);
            for (int32 I = 1; I < Entry.SectorLoops[2].Num(); ++I) Entry.SlateLoop.Add(Entry.SectorLoops[2][I]);

            // Cached perpendicular Start/Finish gate tick at station index 0.
            const FVector2D StartMid = ToSlate(Pts[0]);
            const FVector2D PrevPt = ToSlate(Pts[(Count - 2) % Count]);
            const FVector2D NextPt = ToSlate(Pts[2 % Count]);
            const FVector2D Dir = (NextPt - PrevPt).GetSafeNormal();
            const FVector2D Perp = Dir.IsNearlyZero() ? FVector2D(0.0, 1.0) : FVector2D(-Dir.Y, Dir.X);
            const double TickHalfLen = 6.5 * double(K);
            Entry.StartTick = { StartMid - Perp * TickHalfLen, StartMid + Perp * TickHalfLen };

            int32 BrgFirst = 0, BrgLast = 0;
            if (TourMenu::DiagramOverpassRange(TrackId, BrgFirst, BrgLast))
            {
                TArray<FVector2D> NormBrg;
                DecimateRange(Pts, BrgFirst, BrgLast, NormTol, NormBrg);
                Entry.OverpassBridgeSegment.Reserve(NormBrg.Num());
                for (const FVector2D& Q : NormBrg) Entry.OverpassBridgeSegment.Add(ToSlate(Q));
                const int32 MidIdx = (BrgFirst + BrgLast) / 2;
                Entry.OverpassSectorIndex = (MidIdx < Split1) ? 0 : ((MidIdx < Split2) ? 1 : 2);
            }
        }
        return Cache.Add(TrackId, MoveTemp(Entry));
    }
}

namespace TourUI
{
void FPanel::Map(float X,float Y,float W,double Progress,const TArray<double>* Others,
                 TourTrackRegistry::ETourCircuitId TrackId,double Sector1Frac,
                 const FMenuMapCameraFrustum* CameraFrustum) const
{
    const auto& P=TourMenu::DiagramPoints(TrackId);
    const int32 Count=P.Num();
    if (Count<4) return;

    const bool bCircuitCard=(W>195.f && Others==nullptr && Progress<=0.);
    const float MapW=bCircuitCard ? W*0.86f : W;
    const V Origin(bCircuitCard ? X : X, bCircuitCard ? Y : Y);

    const TourMinimapCacheInternal::FCachedMapPolylines& Cached =
        TourMinimapCacheInternal::GetCachedMapPolylines(TrackId, X, Y, W, Sector1Frac, bCircuitCard);
    if (Cached.ClosedLoop.Num() < 4) return;

    const float Stroke=bCircuitCard ? 3.2f : (W>150.f ? 2.8f : 2.3f);
    const float Casing=Stroke+3.2f;
    const C CasingColor=RGB(0x070a10,.92f);

    // Pass 1: High-contrast dark backing casing (zero-copy cached polyline).
    Path(Cached.ClosedLoop,CasingColor,Casing,0);

    const bool bHasBridge = !Cached.OverpassBridgeSegment.IsEmpty();
    const int32 BridgeDepthBias = bHasBridge ? 2 : 0;

    // Pass 2: Scheme A2 3-sector color coding (S1 #E05A3A, S2 #ECEAE4, S3 #5AA9E6).
    Path(Cached.Sector1,MenuA2::Sector1,Stroke,1);
    Path(Cached.Sector2,MenuA2::Sector2,Stroke,1);
    Path(Cached.Sector3,MenuA2::Sector3,Stroke,1);

    if (bHasBridge)
    {
        const C OverpassCol = (Cached.OverpassSectorIndex == 0) ? MenuA2::Sector1
            : ((Cached.OverpassSectorIndex == 1) ? MenuA2::Sector2 : MenuA2::Sector3);
        Path(Cached.OverpassBridgeSegment,CasingColor,Casing+2.0f,2);
        Path(Cached.OverpassBridgeSegment,OverpassCol,Stroke,3);
    }

    if (bCircuitCard)
    {
        // Crisp sector split gate ticks perpendicular to the surveyed centerline.
        auto EmitTick=[&](const V& A,const V& B,float Thick,C Color)
        {
            Path({A,B},CasingColor,Thick+2.0f,1+BridgeDepthBias);
            Path({A,B},Color,Thick,2+BridgeDepthBias);
        };
        EmitTick(Cached.Tick1A,Cached.Tick1B,1.8f,MenuA2::InkPrimary);
        EmitTick(Cached.Tick2A,Cached.Tick2B,1.8f,MenuA2::InkPrimary);
        EmitTick(Cached.TickStartA,Cached.TickStartB,2.4f,MenuA2::InkPrimary);

        if (Cached.StartChevron.Num()==3)
        {
            Path(Cached.StartChevron,MenuA2::Brass,1.8f,2+BridgeDepthBias);
        }
    }

    // Start/Finish marker dot (subtle brass/ceramic on menu maps).
    const V Dot=Origin+P[FMath::Clamp(int32(Progress*Count),0,Count-1)]*MapW;
    if (Others)
    {
        for (double Op : *Others)
        {
            const V OpDot=Origin+P[FMath::Clamp(int32(Op*Count),0,Count-1)]*MapW;
            Box(OpDot.X-4.f,OpDot.Y-4.f,8.f,8.f,MenuA2::Obsidian,4,2+BridgeDepthBias);
            Box(OpDot.X-2.5f,OpDot.Y-2.5f,5.f,5.f,MenuA2::InkSub,3,3+BridgeDepthBias);
        }
    }
    const float DotR=bCircuitCard ? 3.5f : 3.0f;
    CircleFill(Dot.X, Dot.Y, DotR + 1.4f, MenuA2::Obsidian, 2 + BridgeDepthBias);
    CircleFill(Dot.X, Dot.Y, DotR, MenuA2::Brass, 3 + BridgeDepthBias);

    // Optional live camera frustum wedge overlay (Scheme A2 Orbit & Trackside Circuit views).
    if (CameraFrustum && CameraFrustum->bValid)
    {
        FVector2D EyeNorm, TargetNorm;
        if (TourMenu::DiagramWorldToNorm(TrackId, CameraFrustum->EyeWorldXY, EyeNorm) &&
            TourMenu::DiagramWorldToNorm(TrackId, CameraFrustum->TargetWorldXY, TargetNorm))
        {
            const V EyeS = Origin + EyeNorm * MapW;
            const V TgtS = Origin + TargetNorm * MapW;
            // Ray-preserving clip along Target -> Eye against the card inner box (HalfBoxY = W * 0.38)
            // so out-of-frame cameras stay strictly inside the card without bending their viewing ray.
            const double HalfBoxX = double(W) * 0.46;
            const double HalfBoxY = double(W) * 0.38;
            const double BoxMinX = double(X) - HalfBoxX;
            const double BoxMaxX = double(X) + HalfBoxX;
            const double BoxMinY = double(Y) - HalfBoxY;
            const double BoxMaxY = double(Y) + HalfBoxY;

            V Dir = (TgtS - EyeS);
            if (Dir.SizeSquared() < 4.0) Dir = V(1.0, 0.0);
            else Dir.Normalize();

            const V ClampedEye = TourMenuSafeFrame::ClipSegmentToBox2D(TgtS, EyeS, BoxMinX, BoxMaxX, BoxMinY, BoxMaxY);

            // Clamp every frustum cone ray inside the diagram card box (horizontally up to card inner edge,
            // vertically strictly inside HalfBoxY = W * 0.38) so rays never breach the header or legend.
            const double ConeMinX = double(X) - double(W) * 0.60;
            const double ConeMaxX = double(X) + double(W) * 0.60;
            const float BaseConeLen = FMath::Clamp(float(FVector2D::Distance(ClampedEye, TgtS)) * 0.96f, 38.f, W * 0.42f);
            const float HalfAng = FMath::DegreesToRadians(FMath::Clamp(CameraFrustum->FovDeg * 0.50f, 18.f, 36.f));
            auto RotateVec = [](const V& In, float Rad) -> V
            {
                const float Ca = FMath::Cos(Rad), Sa = FMath::Sin(Rad);
                return V(In.X * Ca - In.Y * Sa, In.X * Sa + In.Y * Ca);
            };
            auto ClippedRayEnd = [&](float Ang) -> V
            {
                const V FarPt = ClampedEye + RotateVec(Dir, Ang) * BaseConeLen;
                return TourMenuSafeFrame::ClipSegmentToBox2D(ClampedEye, FarPt, ConeMinX, ConeMaxX, BoxMinY, BoxMaxY);
            };
            const V LeftRay = ClippedRayEnd(-HalfAng);
            const V RightRay = ClippedRayEnd(+HalfAng);

            // Translucent Crimson frustum triangle fan via Slate MakeCustomVerts.
            if (FSlateApplication::IsInitialized() && FSlateApplication::Get().GetRenderer())
            {
                const FSlateBrush* WhiteBrush = FCoreStyle::Get().GetBrush("WhiteBrush");
                const FSlateResourceHandle ResHandle = WhiteBrush
                    ? FSlateApplication::Get().GetRenderer()->GetResourceHandle(*WhiteBrush)
                    : FSlateResourceHandle();
                const FSlateRenderTransform& RenderTx = Geo.GetAccumulatedRenderTransform();
                const FColor TipCol = ScaleAlpha(MenuA2::CrimsonHi, 0.56f).ToFColor(true);
                const FColor FarCol = ScaleAlpha(MenuA2::CrimsonHi, 0.12f).ToFColor(true);
                TArray<FSlateVertex> Verts;
                Verts.Reserve(5);
                Verts.Add(FSlateVertex::Make<ESlateVertexRounding::Disabled>(RenderTx, FVector2f(float(ClampedEye.X), float(ClampedEye.Y)), FVector2f(0.5f, 0.5f), TipCol));
                constexpr int32 ArcSegs = 3;
                for (int32 SIdx = 0; SIdx <= ArcSegs; ++SIdx)
                {
                    const float Ang = FMath::Lerp(-HalfAng, +HalfAng, float(SIdx) / float(ArcSegs));
                    const V Pt = ClippedRayEnd(Ang);
                    Verts.Add(FSlateVertex::Make<ESlateVertexRounding::Disabled>(RenderTx, FVector2f(float(Pt.X), float(Pt.Y)), FVector2f(0.5f, 0.5f), FarCol));
                }
                TArray<SlateIndex> Indices;
                for (int32 SIdx = 0; SIdx < ArcSegs; ++SIdx)
                {
                    Indices.Add(0);
                    Indices.Add(SlateIndex(1 + SIdx));
                    Indices.Add(SlateIndex(2 + SIdx));
                }
                FSlateDrawElement::MakeCustomVerts(List, Z + 4 + BridgeDepthBias, ResHandle, Verts, Indices, nullptr, 0, 0);
            }

            // Crisp frustum boundary rays + camera position beacon.
            Path({LeftRay, ClampedEye, RightRay}, ScaleAlpha(MenuA2::CrimsonHi, 0.92f), 1.6f, 5 + BridgeDepthBias);
            CircleFill(float(ClampedEye.X), float(ClampedEye.Y), 5.2f, MenuA2::Obsidian, 5 + BridgeDepthBias);
            CircleFill(float(ClampedEye.X), float(ClampedEye.Y), 3.6f, MenuA2::CrimsonHi, 6 + BridgeDepthBias);
            CircleFill(float(ClampedEye.X), float(ClampedEye.Y), 1.5f, MenuA2::InkPrimary, 7 + BridgeDepthBias);
        }
    }
}

void FPanel::DrawMinimap(const ATourDriver& Car, const ATourDriver* View) const
{
    DrawMinimapStaticTrackAndWind(Car, View);
    DrawMinimapCarMarkers(Car, View);
}

void FPanel::DrawMinimapStaticTrackAndWind(const ATourDriver& Car, const ATourDriver* View) const
{
    if (Car.bStraight || Car.Route.Length <= 0.) return;
    const TourTrackRegistry::ETourCircuitId TrackId = Car.ActiveTrackId();
    const auto& Pts = TourMenu::DiagramPoints(TrackId);
    const int32 Count = Pts.Num();
    if (Count < 4) return;

    constexpr float K = TourHudLayout::DesignToSlate;
    constexpr float BoxX = TourHudLayout::MinimapDesignX; // 1528
    constexpr float BoxY = TourHudLayout::MinimapDesignY; // 168
    constexpr float BoxW = TourHudLayout::MinimapDesignW; // 360
    constexpr float BoxH = TourHudLayout::MinimapDesignH; // 200

    // P1.2-C: Track ribbon & car dots are pre-fitted strictly inside padded BoxW x BoxH; redundant FScopedClip pruned.
    // Combined right timing + minimap opaque charcoal backing (#151517, flush beneath timing at y=168).
    HudBox(BoxX, BoxY, BoxW, BoxH, RaceHud::Surface, 0);

    const TourMinimapCacheInternal::FCachedInRaceMinimap& Cached =
        TourMinimapCacheInternal::GetCachedInRaceMinimap(TrackId);
    if (Cached.SlateLoop.Num() < 4) return;

    // =========================================================================
    // Item 549 (Option A): Seamless 28 px Integrated Weather/Wind Footer Strip
    // Flush beneath the 360x200 minimap at [1528..1888, 368..396] so the track
    // outline expands to 100% centered full width [1552..1864, 184..352] with
    // zero inset wind box; symmetric with the left-rail compact FPS footer.
    // =========================================================================
    {
        FTourWeatherRuntimeTelemetry WindWx = (View && View->GetWeatherTelemetry().bValid)
            ? View->GetWeatherTelemetry()
            : Car.GetWeatherTelemetry();

#if WITH_DEV_AUTOMATION_TESTS
        FString PreviewMode;
        if (FParse::Value(FCommandLine::Get(), TEXT("TourHudPreview="), PreviewMode, false) && !PreviewMode.IsEmpty())
        {
            if (PreviewMode.Equals(TEXT("wind"), ESearchCase::IgnoreCase))
            {
                // Steady ENE breeze (~14 km/h): clearly verifies 0 deg (Silverstone/Spa) vs -90 deg (Monza) rotation.
                WindWx.bValid = true;
                WindWx.WindWorldMps = FVector2f(3.35f, -1.93f); // 3.87 m/s (~14 km/h) blowing toward ENE
                WindWx.WindSpeedMps = 3.87f;
                WindWx.WindGustAlpha = 0.15f;
            }
            else if (PreviewMode.Equals(TEXT("gust"), ESearchCase::IgnoreCase)
                || PreviewMode.Equals(TEXT("wind_damage"), ESearchCase::IgnoreCase))
            {
                // Strong gust (~26 km/h): triggers FocusAmber (#FFBD43) + GUST highlight.
                WindWx.bValid = true;
                WindWx.WindWorldMps = FVector2f(6.25f, -3.61f); // 7.22 m/s (~26 km/h)
                WindWx.WindSpeedMps = 7.22f;
                WindWx.WindGustAlpha = 0.78f;
            }
            else if (PreviewMode.Equals(TEXT("calm"), ESearchCase::IgnoreCase))
            {
                WindWx.bValid = true;
                WindWx.WindWorldMps = FVector2f::ZeroVector;
                WindWx.WindSpeedMps = 0.0f;
                WindWx.WindGustAlpha = 0.0f;
            }
        }
#endif

        const FMinimapWindView WindV = EvaluateMinimapWindView(TrackId, WindWx);
        if (WindV.bVisible)
        {
            constexpr float FX = MinimapWindHud::FooterDesignX;     // 1528.f
            constexpr float FY = MinimapWindHud::FooterDesignY;     // 368.f
            constexpr float FW = MinimapWindHud::FooterDesignW;     // 360.f
            constexpr float FH = MinimapWindHud::FooterDesignH;     // 28.f
            constexpr float Cx = MinimapWindHud::DialCenterDesignX; // 1550.f
            constexpr float Cy = MinimapWindHud::DialCenterDesignY; // 382.f
            constexpr float RingR = MinimapWindHud::DialRadiusDesign; // 8.5f
            const float TextBaselineY = FY + 18.5f;

            // Opaque #232326 footer band matching the left-rail compact FPS bar + crisp 1 px #414144 perimeter rules.
            HudBox(FX, FY, FW, FH, RaceHud::Header, 0);
            if (WindV.bGust)
            {
                HudBox(FX, FY, FW, 2.f, RaceHud::FocusAmber, 2);
            }
            else
            {
                HudRuleH(FX, FY, FW, RaceHud::Rule, 1);
            }
            HudRuleH(FX, FY + FH - 1.f, FW, RaceHud::Rule, 4);
            HudRuleV(FX, FY, FH, RaceHud::Rule, 4);
            HudRuleV(FX + FW - 1.f, FY, FH, RaceHud::Rule, 4);
            if (WindV.bIsRainState)
            {
                HudBox(FX, FY, 3.f, FH, RaceHud::RainBlue, 2);
            }

            // Left Segment: Track-aligned rotating wind dial (with North tick) + WIND/GUST + Cardinal & KM/H.
            const C RingColor = WindV.bGust
                ? ScaleAlpha(RaceHud::FocusAmber, 0.72f)
                : ScaleAlpha(RaceHud::Secondary, 0.45f);
            CircleStroke(Cx * K, Cy * K, RingR * K, RingColor, 1.25f * K, 28, 2);

            const FVector2D NDir = WindV.DiagramNorthDir;
            const V NorthIn((Cx + float(NDir.X) * (RingR - 1.8f)) * K,
                            (Cy + float(NDir.Y) * (RingR - 1.8f)) * K);
            const V NorthOut((Cx + float(NDir.X) * (RingR + 2.0f)) * K,
                             (Cy + float(NDir.Y) * (RingR + 2.0f)) * K);
            Line(NorthIn, NorthOut, RaceHud::Primary, 1.6f * K, 3);

            if (WindV.bShowArrow)
            {
                const FVector2D WDir = WindV.DiagramWindDir;
                const FVector2D WPerp(-WDir.Y, WDir.X);
                const V Tail((Cx - float(WDir.X) * MinimapWindHud::ArrowTailRadiusDesign) * K,
                             (Cy - float(WDir.Y) * MinimapWindHud::ArrowTailRadiusDesign) * K);
                const V Tip((Cx + float(WDir.X) * MinimapWindHud::ArrowTipRadiusDesign) * K,
                            (Cy + float(WDir.Y) * MinimapWindHud::ArrowTipRadiusDesign) * K);
                const V WingL = Tip + V((-float(WDir.X) * 4.0f + float(WPerp.X) * 2.9f) * K,
                                        (-float(WDir.Y) * 4.0f + float(WPerp.Y) * 2.9f) * K);
                const V WingR = Tip + V((-float(WDir.X) * 4.0f - float(WPerp.X) * 2.9f) * K,
                                        (-float(WDir.Y) * 4.0f - float(WPerp.Y) * 2.9f) * K);
                CircleFill(float(Tail.X), float(Tail.Y), 1.25f * K, WindV.ArrowColor, 4);
                Line(Tail, Tip, WindV.ArrowColor, 1.75f * K, 4);
                Poly3(WingL, Tip, WingR, WindV.ArrowColor, 1.7f * K, 4);
            }
            else
            {
                CircleFill(Cx * K, Cy * K, 2.1f * K, RaceHud::Secondary, 4);
            }

            HudText(1565.f, TextBaselineY, WindV.TitleText, 11.5f, WindV.TitleColor, -1, "Bold", false, 3, 36.f, 9.5f);
            HudText(1605.f, TextBaselineY, WindV.WindReadoutText, 12.5f, WindV.SpeedColor, -1, "Bold", true, 3, 118.f, 9.5f);

            // Vertical divider hairline separating Wind and Ambient Weather/Surface segments.
            HudRuleV(MinimapWindHud::DividerDesignX, FY + 6.f, FH - 12.f, RaceHud::Rule, 1);

            // Right Segment: 8x8 vector weather icon + motorsport-English ambient weather & surface/forecast tag.
            const float IconX = 1736.f;
            const float IconY = FY + 10.f;
            switch (WindV.WeatherState)
            {
                case ETourResolvedWeatherState::Clear:
                    HudBox(IconX + 2.f, IconY + 2.f, 4.f, 4.f, RaceHud::FocusAmber, 2);
                    HudBox(IconX + 3.5f, IconY, 1.f, 1.5f, RaceHud::FocusAmber, 2);
                    HudBox(IconX + 3.5f, IconY + 6.5f, 1.f, 1.5f, RaceHud::FocusAmber, 2);
                    HudBox(IconX, IconY + 3.5f, 1.5f, 1.f, RaceHud::FocusAmber, 2);
                    HudBox(IconX + 6.5f, IconY + 3.5f, 1.5f, 1.f, RaceHud::FocusAmber, 2);
                    break;
                case ETourResolvedWeatherState::Cloudy:
                case ETourResolvedWeatherState::Overcast:
                {
                    const C CloudCol = (WindV.WeatherState == ETourResolvedWeatherState::Overcast)
                        ? ScaleAlpha(RaceHud::Secondary, 0.85f)
                        : RaceHud::Secondary;
                    HudBox(IconX + 2.f, IconY + 1.5f, 4.5f, 3.f, CloudCol, 2);
                    HudBox(IconX + 0.5f, IconY + 3.5f, 7.5f, 3.f, CloudCol, 2);
                    break;
                }
                case ETourResolvedWeatherState::LightRain:
                case ETourResolvedWeatherState::HeavyRain:
                default:
                {
                    const C CloudCol = (WindV.WeatherState == ETourResolvedWeatherState::HeavyRain)
                        ? RaceHud::Primary
                        : RaceHud::Secondary;
                    HudBox(IconX + 2.f, IconY + 0.5f, 4.5f, 2.5f, CloudCol, 2);
                    HudBox(IconX + 0.5f, IconY + 2.2f, 7.5f, 2.5f, CloudCol, 2);
                    const int32 Drops = (WindV.WeatherState == ETourResolvedWeatherState::HeavyRain) ? 3 : 2;
                    for (int32 D = 0; D < Drops; ++D)
                    {
                        const float Dx = IconX + ((Drops == 3) ? (1.2f + float(D) * 2.6f) : (2.2f + float(D) * 3.4f));
                        Line(
                            TourUI::V((Dx + 0.8f) * K, (IconY + 5.6f) * K),
                            TourUI::V(Dx * K,          (IconY + 8.6f) * K),
                            RaceHud::RainBlue, 1.25f * K, 3);
                    }
                    break;
                }
            }

            HudText(1749.f, TextBaselineY, WindV.WeatherText, 11.5f, WindV.WeatherColor, -1, "Bold", false, 3, 60.f, 9.5f);
            HudText(1878.f, TextBaselineY, WindV.SurfaceText, 11.5f, WindV.SurfaceColor, 1, "Bold", true, 3, 64.f, 9.0f);

            if (WindV.WetnessProgress01 > 0.005f)
            {
                const float BarX = 1814.f;
                const float BarW = 64.f;
                const float BarY = FY + FH - 3.f;
                HudBox(BarX, BarY, BarW, 2.f, RaceHud::Rule, 2);
                HudBox(BarX, BarY, BarW * WindV.WetnessProgress01, 2.f, WindV.SurfaceColor, 3);
            }
        }
    }

    // Aspect-correct 4 px #DEDDD7 circuit ribbon on opaque #151517 charcoal backing (zero-copy).
    // HUD 2.3A: Crisp 1 px #414144 left/right perimeter rules unify dusk/wet edge definition with Timing & Footer;
    // 2 Hz pulsing FIA Yellow/Double-Yellow sector overlays moved to DrawMinimapCarMarkers (DrawFastDynamicHud)
    // so DrawSlowRailHud stays cleanly cacheable at 2-5 Hz under Perf 2.3B dual STourInvalidationPanel.
    HudRuleV(BoxX, BoxY, BoxH, RaceHud::Rule, 5);
    HudRuleV(BoxX + BoxW - 1.f, BoxY, BoxH, RaceHud::Rule, 5);
    Path(Cached.SlateLoop, RaceHud::MapRibbon, 4.f * K, 1);

    const bool bHasBridge = !Cached.OverpassBridgeSegment.IsEmpty();
    if (bHasBridge)
    {
        // Suzuka Figure-8 overpass depth: charcoal bridge separation casing + crisp #DEDDD7 overpass ribbon.
        Path(Cached.OverpassBridgeSegment, RaceHud::Surface, 10.f * K, 3);
        Path(Cached.OverpassBridgeSegment, RaceHud::MapRibbon, 4.f * K, 4);
    }

    // HUD 2.1 (B2.3): Crisp perpendicular Start/Finish gate tick at station 0.
    if (Cached.StartTick.Num() == 2)
    {
        Path(Cached.StartTick, RaceHud::Surface, 4.2f * K, 4);
        Path(Cached.StartTick, RaceHud::Primary, 2.0f * K, 5);
    }
}

void FPanel::DrawMinimapCarMarkers(const ATourDriver& Car, const ATourDriver* View) const
{
    if (Car.bStraight || Car.Route.Length <= 0.) return;
    const TourTrackRegistry::ETourCircuitId TrackId = Car.ActiveTrackId();
    const auto& Pts = TourMenu::DiagramPoints(TrackId);
    const int32 Count = Pts.Num();
    if (Count < 4) return;

    const TourMinimapCacheInternal::FCachedInRaceMinimap& Cached =
        TourMinimapCacheInternal::GetCachedInRaceMinimap(TrackId);
    if (Cached.SlateLoop.Num() < 4) return;

    constexpr float K = TourHudLayout::DesignToSlate;
    const bool bHasBridge = !Cached.OverpassBridgeSegment.IsEmpty();

    // HUD 2.3A: Render 2 Hz pulsing FIA Yellow / Double-Yellow sector highlights on the 60 Hz fast path
    // so slow-rail caching never aliases the blink, and re-composite Suzuka overpass bridge + S/F gate tick
    // strictly above the yellow overlay and below car markers so 3D overpass depth stays intact across dual panels.
    const TourCircuitSignals::FLiveCircuitSignalSnapshot* ActiveSignalsPtr = &Car.GetLiveCircuitSignals();
#if WITH_DEV_AUTOMATION_TESTS
    TourCircuitSignals::FLiveCircuitSignalSnapshot PreviewSignals;
    {
        FString PreviewMode;
        if (FParse::Value(FCommandLine::Get(), TEXT("TourHudPreview="), PreviewMode, false)
            && (PreviewMode.Equals(TEXT("yellow_flag"), ESearchCase::IgnoreCase)
                || PreviewMode.Equals(TEXT("fia_yellow"), ESearchCase::IgnoreCase)
                || PreviewMode.Equals(TEXT("double_yellow"), ESearchCase::IgnoreCase)
                || PreviewMode.Equals(TEXT("fia_double_yellow"), ESearchCase::IgnoreCase)
                || PreviewMode.Equals(TEXT("hud22_wet_aqua"), ESearchCase::IgnoreCase)
                || PreviewMode.Equals(TEXT("hud23a_suzuka_yellow"), ESearchCase::IgnoreCase)))
        {
            PreviewSignals.bValid = true;
            const bool bSuzukaTest = PreviewMode.Equals(TEXT("hud23a_suzuka_yellow"), ESearchCase::IgnoreCase);
            if (bSuzukaTest)
            {
                // Highlight underpass sector (S2) with DoubleYellow to prove overpass bridge (S3) stays cleanly on top.
                PreviewSignals.SectorFlags[1] = TourCircuitSignals::EFiaFlagState::DoubleYellow;
                PreviewSignals.SectorFlags[0] = TourCircuitSignals::EFiaFlagState::Yellow;
            }
            else
            {
                PreviewSignals.SectorFlags[1] = (PreviewMode.Contains(TEXT("double")) || PreviewMode.Contains(TEXT("hud22_wet_aqua")))
                    ? TourCircuitSignals::EFiaFlagState::DoubleYellow
                    : TourCircuitSignals::EFiaFlagState::Yellow;
            }
            PreviewSignals.BlinkPhase01 = 1.0f;
            ActiveSignalsPtr = &PreviewSignals;
        }
    }
#endif
    const FMinimapSectorVisuals MinimapSectors = EvaluateMinimapSectorVisuals(ActiveSignalsPtr);
    bool bAnySectorYellow = false;
    for (int32 S = 0; S < TourCircuitSignals::SectorCount; ++S)
    {
        if (MinimapSectors.bSectorYellow[S] && Cached.SectorLoops[S].Num() >= 2)
        {
            bAnySectorYellow = true;
            const C YellowCol = ScaleAlpha(RaceHud::FiaYellow, MinimapSectors.YellowPulseAlpha);
            if (MinimapSectors.bSectorDoubleYellow[S])
            {
                Path(Cached.SectorLoops[S], YellowCol, 8.5f * K, 2);
                Path(Cached.SectorLoops[S], RaceHud::Surface, 3.0f * K, 2);
            }
            else
            {
                Path(Cached.SectorLoops[S], YellowCol, 5.f * K, 2);
            }
        }
    }
    if (bAnySectorYellow)
    {
        if (bHasBridge)
        {
            const int32 BrgSec = FMath::Clamp(Cached.OverpassSectorIndex, 0, TourCircuitSignals::SectorCount - 1);
            Path(Cached.OverpassBridgeSegment, RaceHud::Surface, 10.f * K, 3);
            if (MinimapSectors.bSectorYellow[BrgSec])
            {
                const C BrgYellow = ScaleAlpha(RaceHud::FiaYellow, MinimapSectors.YellowPulseAlpha);
                if (MinimapSectors.bSectorDoubleYellow[BrgSec])
                {
                    Path(Cached.OverpassBridgeSegment, BrgYellow, 8.5f * K, 4);
                    Path(Cached.OverpassBridgeSegment, RaceHud::Surface, 3.0f * K, 4);
                }
                else
                {
                    Path(Cached.OverpassBridgeSegment, BrgYellow, 5.f * K, 4);
                }
            }
            else
            {
                Path(Cached.OverpassBridgeSegment, RaceHud::MapRibbon, 4.f * K, 4);
            }
        }
        if (Cached.StartTick.Num() == 2)
        {
            Path(Cached.StartTick, RaceHud::Surface, 4.2f * K, 4);
            Path(Cached.StartTick, RaceHud::Primary, 2.0f * K, 5);
        }
    }
    const FVector2D CenterDesign{
        static_cast<double>(MinimapWindHud::TrackCenterDesignX),
        static_cast<double>(MinimapWindHud::TrackCenterDesignY)};
    auto ToSlate = [&](const FVector2D& Q) -> V
    {
        const FVector2D D = CenterDesign + (Q - Cached.MidPt) * Cached.ScaleFit;
        return V(float(D.X) * K, float(D.Y) * K);
    };

    auto SampleCarSlatePos = [&](const ATourDriver* Driver) -> V
    {
        double Frac = FMath::Fmod(Driver->Lap.Previous / Car.Route.Length, 1.0);
        if (Frac < 0.0) Frac += 1.0;
        const int32 Idx = FMath::Clamp(int32(Frac * double(Count)), 0, Count - 1);
        return ToSlate(Pts[Idx]);
    };

    // Identify P1 leader car for subtle amber ring when Focus is not P1.
    const ATourDriver* LeaderCar = nullptr;
    if (Car.IsMultiCarSession())
    {
        const auto& StandingsRows = Car.GetStandings();
        if (StandingsRows.Num() > 0 && StandingsRows[0].Rank == 1)
        {
            LeaderCar = Car.GetRaceCar(StandingsRows[0].CarIndex);
        }
    }

    // Rivals: white (#FAF9F5) with charcoal (#151517) outline; P1 Leader (when != Focus): subtle amber ring;
    // Focus: solid amber (#FFBD43) with charcoal outline drawn LAST.
    constexpr float RivalOutR = 7.5f;
    constexpr float RivalInR  = 5.5f;
    constexpr float LeaderRingR = 6.2f;
    constexpr float LeaderCoreR = 4.2f;
    constexpr float FocusOutR = 11.0f;
    constexpr float FocusInR  = 9.0f;

    auto DrawRivalMarker = [&](const ATourDriver* Other, int32 BaseDepth)
    {
        const V Pos = SampleCarSlatePos(Other);
        CircleFill(Pos.X, Pos.Y, RivalOutR * K, RaceHud::Surface, BaseDepth);
        if (Other == LeaderCar)
        {
            CircleFill(Pos.X, Pos.Y, LeaderRingR * K, RaceHud::FocusAmber, BaseDepth + 1);
            CircleFill(Pos.X, Pos.Y, LeaderCoreR * K, RaceHud::Primary, BaseDepth + 2);
        }
        else
        {
            CircleFill(Pos.X, Pos.Y, RivalInR * K, RaceHud::Primary, BaseDepth + 1);
        }
    };

    int32 NextDepth = 6;
    if (bHasBridge)
    {
        struct FMinimapRivalDot
        {
            const ATourDriver* Driver = nullptr;
            double ZCm = 0.0;
        };
        TArray<FMinimapRivalDot, TInlineAllocator<16>> Rivals;
        if (Car.IsMultiCarSession())
        {
            for (int32 I = 0; I < Car.GetRaceCarCount(); ++I)
            {
                const ATourDriver* D = Car.GetRaceCar(I);
                if (!D || D == View) continue;
                Rivals.Add({D, D->GetActorLocation().Z});
            }
        }
        Rivals.Sort([](const FMinimapRivalDot& A, const FMinimapRivalDot& B)
        {
            return A.ZCm < B.ZCm;
        });
        for (const FMinimapRivalDot& Rival : Rivals)
        {
            DrawRivalMarker(Rival.Driver, NextDepth);
            NextDepth += 3;
        }
    }
    else if (Car.IsMultiCarSession())
    {
        const auto& Rows = Car.GetStandings();
        if (Rows.Num() > 0)
        {
            for (int32 I = Rows.Num() - 1; I >= 0; --I)
            {
                const ATourDriver* Other = Car.GetRaceCar(Rows[I].CarIndex);
                if (!Other || Other == View) continue;
                DrawRivalMarker(Other, NextDepth);
            }
        }
        else
        {
            for (int32 I = 0; I < Car.GetRaceCarCount(); ++I)
            {
                const ATourDriver* Other = Car.GetRaceCar(I);
                if (!Other || Other == View) continue;
                DrawRivalMarker(Other, NextDepth);
            }
        }
        NextDepth += 3;
    }

    if (View)
    {
        const V FocusPos = SampleCarSlatePos(View);
        CircleFill(FocusPos.X, FocusPos.Y, FocusOutR * K, RaceHud::Surface, NextDepth);
        CircleFill(FocusPos.X, FocusPos.Y, FocusInR * K, RaceHud::FocusAmber, NextDepth + 1);
    }
}
}
