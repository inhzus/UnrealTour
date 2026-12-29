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
            constexpr float FitW = TourUI::MinimapWindHud::TrackFitDesignW; // 252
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

    // Pass 1: High-contrast dark backing casing.
    Path(TArray<V>(Cached.ClosedLoop),CasingColor,Casing,0);

    const bool bHasBridge = !Cached.OverpassBridgeSegment.IsEmpty();
    const int32 BridgeDepthBias = bHasBridge ? 2 : 0;

    // Pass 2: Scheme A2 3-sector color coding (S1 #E05A3A, S2 #ECEAE4, S3 #5AA9E6).
    Path(TArray<V>(Cached.Sector1),MenuA2::Sector1,Stroke,1);
    Path(TArray<V>(Cached.Sector2),MenuA2::Sector2,Stroke,1);
    Path(TArray<V>(Cached.Sector3),MenuA2::Sector3,Stroke,1);

    if (bHasBridge)
    {
        const C OverpassCol = (Cached.OverpassSectorIndex == 0) ? MenuA2::Sector1
            : ((Cached.OverpassSectorIndex == 1) ? MenuA2::Sector2 : MenuA2::Sector3);
        Path(TArray<V>(Cached.OverpassBridgeSegment),CasingColor,Casing+2.0f,2);
        Path(TArray<V>(Cached.OverpassBridgeSegment),OverpassCol,Stroke,3);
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
            Path(TArray<V>(Cached.StartChevron),MenuA2::Brass,1.8f,2+BridgeDepthBias);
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

void FPanel::DrawMinimap(const ATourDriver& Car,const ATourDriver* View) const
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

    const FVector2D CenterDesign{
        static_cast<double>(MinimapWindHud::TrackCenterDesignX),
        static_cast<double>(MinimapWindHud::TrackCenterDesignY)};
    auto ToSlate = [&](const FVector2D& Q) -> V
    {
        const FVector2D D = CenterDesign + (Q - Cached.MidPt) * Cached.ScaleFit;
        return V(float(D.X) * K, float(D.Y) * K);
    };

    // =========================================================================
    // Item 503 (Wave 1B): Always-Visible Top-Left English Wind Compass
    // Strictly inside [1536..1608, 176..256] (72x80), 14 px clear of track ribbon
    // fit box [1622..1874, 184..352] across all 4 circuits; 0 CJK under any locale.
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
                // Steady ENE breeze (~14 km/h): clearly verifies 0 deg (Spa) vs -90 deg (Monza) rotation.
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
            constexpr float WX = MinimapWindHud::CompassDesignX; // 1536.f
            constexpr float WY = MinimapWindHud::CompassDesignY; // 176.f
            constexpr float WW = MinimapWindHud::CompassDesignW; // 72.f
            constexpr float WH = MinimapWindHud::CompassDesignH; // 80.f
            constexpr float Cx = MinimapWindHud::DialCenterDesignX; // 1572.f
            constexpr float Cy = MinimapWindHud::DialCenterDesignY; // 205.f
            constexpr float RingR = MinimapWindHud::DialRadiusDesign; // 13.5f

            // Compact machined compass cell (opaque #1C1C20 + 1 px #414144 border; 2 px FocusAmber top bar on gust).
            HudBox(WX, WY, WW, WH, RGB(0x1c1c20, 1.f), 1);
            HudRuleH(WX, WY, WW, RaceHud::Rule, 2);
            HudRuleH(WX, WY + WH - 1.f, WW, RaceHud::Rule, 2);
            HudRuleV(WX, WY, WH, RaceHud::Rule, 2);
            HudRuleV(WX + WW - 1.f, WY, WH, RaceHud::Rule, 2);
            if (WindV.bGust)
            {
                HudBox(WX, WY, WW, 2.f, RaceHud::FocusAmber, 3);
            }

            // Compass dial ring & 4 cardinal ticks rotated into the map's North frame.
            CircleStroke(Cx * K, Cy * K, RingR * K, RaceHud::Rule, 1.25f * K, 32, 2);
            const FVector2D NDir = WindV.DiagramNorthDir;
            const FVector2D EDir(-NDir.Y, NDir.X);
            const FVector2D CardinalDirs[4] = {NDir, EDir, -NDir, -EDir};
            for (int32 CIdx = 0; CIdx < 4; ++CIdx)
            {
                const float InnerR = (CIdx == 0) ? (RingR - 3.2f) : (RingR - 2.2f);
                const V TickA((Cx + float(CardinalDirs[CIdx].X) * InnerR) * K,
                              (Cy + float(CardinalDirs[CIdx].Y) * InnerR) * K);
                const V TickB((Cx + float(CardinalDirs[CIdx].X) * RingR) * K,
                              (Cy + float(CardinalDirs[CIdx].Y) * RingR) * K);
                Path({TickA, TickB}, (CIdx == 0) ? RaceHud::Primary : RaceHud::Pending,
                    (CIdx == 0 ? 1.5f : 1.0f) * K, 3);
            }

            // Rotated North ('N') reference glyph strictly outside the compass ring (12 o'clock on Spa, 3 o'clock on Monza).
            const float NX = Cx + float(NDir.X) * MinimapWindHud::NorthLabelRadiusDesign;
            const float NY = Cy + float(NDir.Y) * MinimapWindHud::NorthLabelRadiusDesign;
            HudText(NX, NY + 3.8f, WindV.NorthLabel, 10.5f, RaceHud::Primary, 0, "Bold", false, 4, 16.f, 8.5f);

            // Downwind blowing vector arrow (+WindWorldMps rotated via RotateWorldVectorToDiagram), or steady calm pip.
            if (WindV.bShowArrow)
            {
                const FVector2D WDir = WindV.DiagramWindDir;
                const FVector2D WPerp(-WDir.Y, WDir.X);
                const V Tail((Cx - float(WDir.X) * MinimapWindHud::ArrowTailRadiusDesign) * K,
                             (Cy - float(WDir.Y) * MinimapWindHud::ArrowTailRadiusDesign) * K);
                const V Tip((Cx + float(WDir.X) * MinimapWindHud::ArrowTipRadiusDesign) * K,
                            (Cy + float(WDir.Y) * MinimapWindHud::ArrowTipRadiusDesign) * K);
                const V WingL = Tip + V((-float(WDir.X) * 5.0f + float(WPerp.X) * 3.6f) * K,
                                        (-float(WDir.Y) * 5.0f + float(WPerp.Y) * 3.6f) * K);
                const V WingR = Tip + V((-float(WDir.X) * 5.0f - float(WPerp.X) * 3.6f) * K,
                                        (-float(WDir.Y) * 5.0f - float(WPerp.Y) * 3.6f) * K);
                CircleFill(float(Tail.X), float(Tail.Y), 1.6f * K, WindV.ArrowColor, 4);
                Path({Tail, Tip}, WindV.ArrowColor, 1.8f * K, 4);
                Path({WingL, Tip, WingR}, WindV.ArrowColor, 1.8f * K, 4);
            }
            else
            {
                CircleFill(Cx * K, Cy * K, 2.2f * K, RaceHud::Secondary, 4);
            }

            // Divider & strictly English-only WIND / GUST + KM/H (or CALM) readout.
            HudRuleH(WX + 6.f, WY + 51.f, WW - 12.f, RaceHud::Rule, 2);
            HudText(Cx, WY + 63.f, WindV.TitleText, 10.5f, WindV.TitleColor, 0, "Bold", false, 4, WW - 8.f, 8.5f);
            HudText(Cx, WY + 76.f, WindV.SpeedText, 12.0f, WindV.SpeedColor, 0, "Bold", true, 4, WW - 8.f, 8.5f);
        }
    }

    // Aspect-correct 4 px #DEDDD7 circuit ribbon on opaque #151517 charcoal backing.
    Path(TArray<V>(Cached.SlateLoop), RaceHud::MapRibbon, 4.f * K, 1);

    const bool bHasBridge = !Cached.OverpassBridgeSegment.IsEmpty();
    if (bHasBridge)
    {
        // Suzuka Figure-8 overpass depth: charcoal bridge separation casing + crisp #DEDDD7 overpass ribbon.
        Path(TArray<V>(Cached.OverpassBridgeSegment), RaceHud::Surface, 10.f * K, 2);
        Path(TArray<V>(Cached.OverpassBridgeSegment), RaceHud::MapRibbon, 4.f * K, 3);
    }

    auto SampleCarSlatePos = [&](const ATourDriver* Driver) -> V
    {
        double Frac = FMath::Fmod(Driver->Lap.Previous / Car.Route.Length, 1.0);
        if (Frac < 0.0) Frac += 1.0;
        const int32 Idx = FMath::Clamp(int32(Frac * double(Count)), 0, Count - 1);
        return ToSlate(Pts[Idx]);
    };

    // Rivals: white (#FAF9F5) with charcoal (#151517) outline; Focus: amber (#FFBD43) with charcoal outline drawn LAST.
    constexpr float RivalOutR = 7.5f;
    constexpr float RivalInR  = 5.5f;
    constexpr float FocusOutR = 11.0f;
    constexpr float FocusInR  = 9.0f;

    int32 NextDepth = 4;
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
            const V Pos = SampleCarSlatePos(Rival.Driver);
            CircleFill(Pos.X, Pos.Y, RivalOutR * K, RaceHud::Surface, NextDepth);
            CircleFill(Pos.X, Pos.Y, RivalInR * K, RaceHud::Primary, NextDepth + 1);
            NextDepth += 2;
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
                const V Pos = SampleCarSlatePos(Other);
                CircleFill(Pos.X, Pos.Y, RivalOutR * K, RaceHud::Surface, NextDepth);
                CircleFill(Pos.X, Pos.Y, RivalInR * K, RaceHud::Primary, NextDepth + 1);
            }
        }
        else
        {
            for (int32 I = 0; I < Car.GetRaceCarCount(); ++I)
            {
                const ATourDriver* Other = Car.GetRaceCar(I);
                if (!Other || Other == View) continue;
                const V Pos = SampleCarSlatePos(Other);
                CircleFill(Pos.X, Pos.Y, RivalOutR * K, RaceHud::Surface, NextDepth);
                CircleFill(Pos.X, Pos.Y, RivalInR * K, RaceHud::Primary, NextDepth + 1);
            }
        }
        NextDepth += 2;
    }

    if (View)
    {
        const V FocusPos = SampleCarSlatePos(View);
        CircleFill(FocusPos.X, FocusPos.Y, FocusOutR * K, RaceHud::Surface, NextDepth);
        CircleFill(FocusPos.X, FocusPos.Y, FocusInR * K, RaceHud::FocusAmber, NextDepth + 1);
    }
}
}
