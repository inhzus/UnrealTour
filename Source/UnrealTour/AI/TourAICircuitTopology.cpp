#include "TourAICircuitTopology.h"

namespace TourAI
{
namespace TopologyDetail
{
    struct FTopologyConfig
    {
        double MinHalfWidthM;
        double MinTrackLengthM;
        double MinRefCarWidthM;
        double SmoothW2;
        double SmoothW1;
        double SmoothW0;
        double CornerEnterK;
        double CornerExitK;
        double SameSignMergeGapM;
        double MinValidArcLenM;
        double MinValidAngleRad;
        double MinValidPeakK;
        double BrakeWalkMaxM;
        double BrakeAccelThreshMps2;
        double BrakeWalkLeadM;
        double BrakePreEntryWindowM;
        double WidthBackPadM;
        double WidthForwardPadM;
        double DefaultRoadWidthM;
        double LinkedComplexGapM;
        double MinStraightLenM;
        double FlatOutMinApexMps;
        double FlatOutMaxBrakeEnergyJ;
        double StraightTrackCapFrac;
        double PassBrakeLoJ;
        double PassBrakeHiJ;
        double PassStrLoM;
        double PassStrHiM;
        double PassWidLoM;
        double PassWidHiM;
        double PassGradeGain;
        double AeroPenWeight;
        double AeroPenLatGLo;
        double AeroPenLatGHi;
        double AeroPenApexLoMps;
        double AeroPenApexHiMps;
        double HandoverMaxGapM;
        double HandoverMinGapM;
        double HandoverApexLoMps;
        double HandoverApexHiMps;
        double LinkPenFast;
        double LinkPenSlow;
        double PassWBrk;
        double PassWStr;
        double PassWWid;
        double PassWGrade;
        double ExitStrLoM;
        double ExitStrHiM;
        double ExitDeltaLoMps;
        double ExitDeltaHiMps;
        double SweeperPAeroThresh;
        double SweeperLatGThresh;
        double HairpinMaxApexMps;
        double HairpinMinCurvInvM;
        double HorizonMinM;
        double HorizonInsidePadM;
        double DefaultQueryHorizonM;
        double FunnelStartMinM;
        double FunnelChicaneGapM;
        double FunnelMaxM;
        double FunnelMinM;
    };

    inline constexpr FTopologyConfig TopoCfg = {
        .MinHalfWidthM          = 2.5,
        .MinTrackLengthM        = 10.0,
        .MinRefCarWidthM        = 1.5,
        .SmoothW2               = 0.10,
        .SmoothW1               = 0.22,
        .SmoothW0               = 0.36,
        .CornerEnterK           = 0.0022,
        .CornerExitK            = 0.0017,
        .SameSignMergeGapM      = 38.0,
        .MinValidArcLenM        = 18.0,
        .MinValidAngleRad       = 0.14,
        .MinValidPeakK          = 0.0040,
        .BrakeWalkMaxM          = 420.0,
        .BrakeAccelThreshMps2   = -1.8,
        .BrakeWalkLeadM         = 25.0,
        .BrakePreEntryWindowM   = 40.0,
        .WidthBackPadM          = 40.0,
        .WidthForwardPadM       = 30.0,
        .DefaultRoadWidthM      = 14.0,
        .LinkedComplexGapM      = 110.0,
        .MinStraightLenM        = 45.0,
        .FlatOutMinApexMps      = 52.0,
        .FlatOutMaxBrakeEnergyJ = 650.0,
        .StraightTrackCapFrac   = 0.45,
        .PassBrakeLoJ           = 600.0,
        .PassBrakeHiJ           = 2600.0,
        .PassStrLoM             = 180.0,
        .PassStrHiM             = 750.0,
        .PassWidLoM             = 9.5,
        .PassWidHiM             = 14.5,
        .PassGradeGain          = 3.50,
        .AeroPenWeight          = 0.75,
        .AeroPenLatGLo          = 1.20,
        .AeroPenLatGHi          = 1.65,
        .AeroPenApexLoMps       = 45.0,
        .AeroPenApexHiMps       = 58.0,
        .HandoverMaxGapM        = 120.0,
        .HandoverMinGapM        = 20.0,
        .HandoverApexLoMps      = 16.0,
        .HandoverApexHiMps      = 42.0,
        .LinkPenFast            = 0.25,
        .LinkPenSlow            = 0.06,
        .PassWBrk               = 0.35,
        .PassWStr               = 0.30,
        .PassWWid               = 0.20,
        .PassWGrade             = 0.15,
        .ExitStrLoM             = 220.0,
        .ExitStrHiM             = 900.0,
        .ExitDeltaLoMps         = 25.0,
        .ExitDeltaHiMps         = 55.0,
        .SweeperPAeroThresh     = 0.28,
        .SweeperLatGThresh      = 1.35,
        .HairpinMaxApexMps      = 30.5,
        .HairpinMinCurvInvM     = 0.014,
        .HorizonMinM            = 150.0,
        .HorizonInsidePadM      = 20.0,
        .DefaultQueryHorizonM   = 650.0,
        .FunnelStartMinM        = 20.0,
        .FunnelChicaneGapM      = 50.0,
        .FunnelMaxM             = 950.0,
        .FunnelMinM             = 260.0
    };

    inline int32 WrapIdx(int32 Idx, int32 N)
    {
        const int32 M = Idx % N;
        return M < 0 ? (M + N) : M;
    }

    inline double SampleHalfWidthM(const double* HalfWidthsM, int32 NumHalfWidths, int32 Idx,
        const TourCircuit::FTourCircuitSurvey* Survey, double StationM)
    {
        if (HalfWidthsM && NumHalfWidths > 0)
        {
            return FMath::Max(TopoCfg.MinHalfWidthM, HalfWidthsM[WrapIdx(Idx, NumHalfWidths)]);
        }
        if (Survey && Survey->NumSamples() > 0)
        {
            return FMath::Max(TopoCfg.MinHalfWidthM, Survey->HalfWidthAtStationCm(StationM * 100.0) * 0.01);
        }
        return PhysConst.DefaultTrackHalfWidthM;
    }

    struct FRawCornerSpan
    {
        int32 StartIdx = 0; // Unwrapped index in [BaseIdx .. BaseIdx + N)
        int32 EndIdx = 0;   // Inclusive unwrapped index
        int32 TurnSign = 1; // +1 right, -1 left
        double IntegratedAngleRad = 0.0;
        double ArcLenM = 0.0;
        double PeakAbsK = 0.0;
    };

    inline bool IsStationInsideWrappedSpan(double StationM, double StartM, double EndM, double TrackLenM)
    {
        const double SpanLen = WrapStationForwardM(StartM, EndM, TrackLenM);
        const double Offset = WrapStationForwardM(StartM, StationM, TrackLenM);
        return Offset <= SpanLen + 1.e-3;
    }
}

FTacticalCircuitGraph FTacticalCircuitGraph::Build(
    const TourBrakePlanner::FRouteBrakePlan& Plan,
    const double* HalfWidthsM,
    int32 NumHalfWidths,
    double InTrackLengthM,
    const TourCircuit::FTourCircuitSurvey* Survey,
    double RefCarWidthM)
{
    const auto& TC = TopologyDetail::TopoCfg;
    FTacticalCircuitGraph Graph;
    const int32 N = Plan.Samples.Num();
    if (N < 6 || InTrackLengthM <= TC.MinTrackLengthM)
        return Graph;

    Graph.TrackLengthM = InTrackLengthM;
    const double SafeCarW = FMath::Clamp(RefCarWidthM, TC.MinRefCarWidthM, TC.MinHalfWidthM);

    TArray<double> SmoothK;
    TArray<double> SegDsM;
    SmoothK.SetNum(N);
    SegDsM.SetNum(N);

    for (int32 I = 0; I < N; ++I)
    {
        const double K_m2 = Plan.Samples[TopologyDetail::WrapIdx(I - 2, N)].SignedCurvatureInvM;
        const double K_m1 = Plan.Samples[TopologyDetail::WrapIdx(I - 1, N)].SignedCurvatureInvM;
        const double K_0  = Plan.Samples[I].SignedCurvatureInvM;
        const double K_p1 = Plan.Samples[TopologyDetail::WrapIdx(I + 1, N)].SignedCurvatureInvM;
        const double K_p2 = Plan.Samples[TopologyDetail::WrapIdx(I + 2, N)].SignedCurvatureInvM;
        SmoothK[I] = TC.SmoothW2 * K_m2 + TC.SmoothW1 * K_m1 + TC.SmoothW0 * K_0 + TC.SmoothW1 * K_p1 + TC.SmoothW2 * K_p2;

        const double S0 = Plan.Samples[I].CenterStationM;
        const double S1 = Plan.Samples[(I + 1) % N].CenterStationM;
        SegDsM[I] = FMath::Max(PhysConst.Quarter, WrapStationForwardM(S0, S1, InTrackLengthM));
    }

    // Start scanning from the straightest point on the circuit so no corner is ever split at station 0.
    int32 BaseIdx = 0;
    double MinAbsK = FMath::Abs(SmoothK[0]);
    for (int32 I = 1; I < N; ++I)
    {
        const double A = FMath::Abs(SmoothK[I]);
        if (A < MinAbsK)
        {
            MinAbsK = A;
            BaseIdx = I;
        }
    }

    // 2. Extract raw single-sign corner spans (|K| >= 0.0022 m^-1, splitting cleanly on sign flips
    //    so linked S-bends such as Brooklands->Luffield, Maggotts->Becketts->Chapel,
    //    Eau Rouge->Raidillon, Les Combes T5->T6->Malmedy, and Bus Stop T18->T19 resolve individually!).
    const double CornerEnterK = TC.CornerEnterK;
    const double CornerExitK = TC.CornerExitK;

    TArray<TopologyDetail::FRawCornerSpan> RawSpans;
    bool bInCorner = false;
    TopologyDetail::FRawCornerSpan Cur;

    for (int32 Step = 0; Step < N; ++Step)
    {
        const int32 U = BaseIdx + Step;
        const int32 W = TopologyDetail::WrapIdx(U, N);
        const double K = SmoothK[W];
        const double AbsK = FMath::Abs(K);
        const int32 Sign = (K >= 0.0) ? +1 : -1;

        if (!bInCorner)
        {
            if (AbsK >= CornerEnterK)
            {
                bInCorner = true;
                Cur = {};
                Cur.StartIdx = U;
                Cur.EndIdx = U;
                Cur.TurnSign = Sign;
                Cur.IntegratedAngleRad = K * SegDsM[W];
                Cur.ArcLenM = SegDsM[W];
                Cur.PeakAbsK = AbsK;
            }
        }
        else
        {
            const bool bSignFlipped = (Sign != Cur.TurnSign) && (AbsK >= CornerExitK);
            if (AbsK < CornerExitK || bSignFlipped)
            {
                RawSpans.Add(Cur);
                bInCorner = false;
                if (bSignFlipped && AbsK >= CornerEnterK)
                {
                    bInCorner = true;
                    Cur = {};
                    Cur.StartIdx = U;
                    Cur.EndIdx = U;
                    Cur.TurnSign = Sign;
                    Cur.IntegratedAngleRad = K * SegDsM[W];
                    Cur.ArcLenM = SegDsM[W];
                    Cur.PeakAbsK = AbsK;
                }
            }
            else
            {
                Cur.EndIdx = U;
                Cur.IntegratedAngleRad += K * SegDsM[W];
                Cur.ArcLenM += SegDsM[W];
                Cur.PeakAbsK = FMath::Max(Cur.PeakAbsK, AbsK);
            }
        }
    }
    if (bInCorner)
    {
        RawSpans.Add(Cur);
    }

    // 3. Merge tiny gaps (< 38 m) between consecutive SAME-SIGN spans (e.g. double-apex Luffield/Pouhon
    //    if curvature briefly dips) and filter insignificant sub-18 m noise ripples.
    TArray<TopologyDetail::FRawCornerSpan> MergedSpans;
    for (const auto& Span : RawSpans)
    {
        if (!MergedSpans.IsEmpty())
        {
            auto& Prev = MergedSpans.Last();
            if (Prev.TurnSign == Span.TurnSign)
            {
                const double PrevEndM = Plan.Samples[TopologyDetail::WrapIdx(Prev.EndIdx, N)].CenterStationM;
                const double NextStartM = Plan.Samples[TopologyDetail::WrapIdx(Span.StartIdx, N)].CenterStationM;
                const double GapM = WrapStationForwardM(PrevEndM, NextStartM, InTrackLengthM);
                if (GapM < TC.SameSignMergeGapM)
                {
                    Prev.EndIdx = Span.EndIdx;
                    Prev.IntegratedAngleRad += Span.IntegratedAngleRad;
                    Prev.ArcLenM += GapM + Span.ArcLenM;
                    Prev.PeakAbsK = FMath::Max(Prev.PeakAbsK, Span.PeakAbsK);
                    continue;
                }
            }
        }
        MergedSpans.Add(Span);
    }

    TArray<TopologyDetail::FRawCornerSpan> ValidSpans;
    for (const auto& Span : MergedSpans)
    {
        const double AbsAngle = FMath::Abs(Span.IntegratedAngleRad);
        if (Span.ArcLenM >= TC.MinValidArcLenM && (AbsAngle >= TC.MinValidAngleRad || Span.PeakAbsK >= TC.MinValidPeakK))
        {
            ValidSpans.Add(Span);
        }
    }

    if (ValidSpans.IsEmpty())
        return Graph;

    // Sort valid spans in ascending EntryStationM around [0, TrackLengthM) for clean deterministic ordering.
    ValidSpans.Sort([&](const TopologyDetail::FRawCornerSpan& A, const TopologyDetail::FRawCornerSpan& B)
    {
        const double SA = Plan.Samples[TopologyDetail::WrapIdx(A.StartIdx, N)].CenterStationM;
        const double SB = Plan.Samples[TopologyDetail::WrapIdx(B.StartIdx, N)].CenterStationM;
        return SA < SB;
    });

    const int32 NumCorners = ValidSpans.Num();
    Graph.Corners.SetNum(NumCorners);

    // 4. Populate per-corner geometry & physics metadata strictly from FRouteBrakePlan + half-widths.
    for (int32 C = 0; C < NumCorners; ++C)
    {
        const auto& Span = ValidSpans[C];
        FTacticalCornerNode& Node = Graph.Corners[C];
        Node.CornerId = C;
        Node.TurnSign = Span.TurnSign;

        const int32 StartW = TopologyDetail::WrapIdx(Span.StartIdx, N);
        const int32 EndW = TopologyDetail::WrapIdx(Span.EndIdx, N);
        Node.EntryStationM = Plan.Samples[StartW].CenterStationM;
        Node.ExitStationM = Plan.Samples[EndW].CenterStationM;

        // Scan samples inside corner span to locate apex (min TargetSpeedMps or peak |K|),
        // peak aero lateral G, and max curvature.
        double MinV = PhysConst.HugeCost;
        int32 ApexU = Span.StartIdx;
        double PeakLatG = 0.0;
        double MaxAbsK = 0.0;
        double PeakKForApex = -1.0;
        int32 PeakKU = Span.StartIdx;

        for (int32 U = Span.StartIdx; U <= Span.EndIdx; ++U)
        {
            const int32 W = TopologyDetail::WrapIdx(U, N);
            const auto& Samp = Plan.Samples[W];
            const double AbsK = FMath::Abs(Samp.SignedCurvatureInvM);
            const double LocalLatG = (Samp.TargetSpeedMps * Samp.TargetSpeedMps * AbsK) / 9.81;
            PeakLatG = FMath::Max(PeakLatG, LocalLatG);
            MaxAbsK = FMath::Max(MaxAbsK, AbsK);

            if (Samp.TargetSpeedMps < MinV - 0.05)
            {
                MinV = Samp.TargetSpeedMps;
                ApexU = U;
            }
            if (AbsK > PeakKForApex)
            {
                PeakKForApex = AbsK;
                PeakKU = U;
            }
        }
        const double EntryVAtStart = Plan.Samples[StartW].TargetSpeedMps;
        if (EntryVAtStart - MinV < 2.0)
        {
            ApexU = PeakKU;
        }

        const int32 ApexW = TopologyDetail::WrapIdx(ApexU, N);
        Node.ApexStationM = Plan.Samples[ApexW].CenterStationM;
        Node.MinApexSpeedMps = FMath::Clamp(MinV, PhysConst.MinSafeSpeedMps, PhysConst.MaxRoadSpeedMps);
        Node.PeakAeroLatG = PeakLatG;
        Node.MaxAbsCurvInvM = MaxAbsK;

        int32 BrakeU = Span.StartIdx;
        double WalkDistM = 0.0;
        double MaxEntryV = EntryVAtStart;
        double GradeSum = 0.0;
        int32 GradeCount = 0;
        bool bFoundBrake = false;
        int32 LastBrakeU = Span.StartIdx;

        for (int32 Back = 0; Back < N && WalkDistM <= TC.BrakeWalkMaxM; ++Back)
        {
            const int32 U = ApexU - Back;
            const int32 W = TopologyDetail::WrapIdx(U, N);
            const auto& Samp = Plan.Samples[W];
            if (Back > 0)
            {
                const int32 PrevW = TopologyDetail::WrapIdx(U, N);
                WalkDistM += SegDsM[PrevW];
            }
            const bool bBrakingHere = Samp.bBrakingZone || (Samp.PlannedAccelMps2 < TC.BrakeAccelThreshMps2);
            if (bBrakingHere)
            {
                bFoundBrake = true;
                LastBrakeU = U;
                GradeSum += Samp.Grade;
                ++GradeCount;
                MaxEntryV = FMath::Max(MaxEntryV, Samp.TargetSpeedMps);
            }
            else if (bFoundBrake && WalkDistM > TC.BrakeWalkLeadM)
            {
                MaxEntryV = FMath::Max(MaxEntryV, Samp.TargetSpeedMps);
                break;
            }
            else if (!bFoundBrake && WalkDistM <= TC.BrakePreEntryWindowM)
            {
                MaxEntryV = FMath::Max(MaxEntryV, Samp.TargetSpeedMps);
            }
        }
        BrakeU = bFoundBrake ? LastBrakeU : Span.StartIdx;
        Node.BrakePointM = Plan.Samples[TopologyDetail::WrapIdx(BrakeU, N)].CenterStationM;
        Node.EntrySpeedMps = FMath::Max(Node.MinApexSpeedMps, MaxEntryV);
        Node.BrakingEnergyJPerKg = 0.5 * FMath::Max(0.0,
            Node.EntrySpeedMps * Node.EntrySpeedMps - Node.MinApexSpeedMps * Node.MinApexSpeedMps);
        Node.BrakingDistM = bFoundBrake
            ? WrapStationForwardM(Node.BrakePointM, Node.ApexStationM, InTrackLengthM) : 0.0;
        Node.MeanBrakeGrade = (GradeCount > 0) ? (GradeSum / double(GradeCount)) : Plan.Samples[StartW].Grade;

        double MinRoadW = PhysConst.HugeCost;
        const double WidthWinStartM = WrapStationPositiveM(Node.BrakePointM - TC.WidthBackPadM, InTrackLengthM);
        const double WidthWinEndM = WrapStationPositiveM(Node.ExitStationM + TC.WidthForwardPadM, InTrackLengthM);
        for (int32 I = 0; I < N; ++I)
        {
            const double SM = Plan.Samples[I].CenterStationM;
            if (TopologyDetail::IsStationInsideWrappedSpan(SM, WidthWinStartM, WidthWinEndM, InTrackLengthM))
            {
                const double Hw = TopologyDetail::SampleHalfWidthM(HalfWidthsM, NumHalfWidths, I, Survey, SM);
                MinRoadW = FMath::Min(MinRoadW, 2.0 * Hw);
            }
        }
        Node.MinRoadWidthM = (MinRoadW < 100.0) ? MinRoadW : TC.DefaultRoadWidthM;
        Node.MinUsableWidthM = FMath::Max(0.0, Node.MinRoadWidthM - 2.0 * SafeCarW);
    }

    int32 NextComplexId = 0;
    for (int32 C = 0; C < NumCorners; ++C)
    {
        const int32 PrevC = (C - 1 + NumCorners) % NumCorners;
        const int32 NextC = (C + 1) % NumCorners;
        FTacticalCornerNode& Node = Graph.Corners[C];
        const FTacticalCornerNode& PrevNode = Graph.Corners[PrevC];
        const FTacticalCornerNode& NextNode = Graph.Corners[NextC];

        const double GapFromPrevM = WrapStationForwardM(PrevNode.ExitStationM, Node.EntryStationM, InTrackLengthM);
        const double GapToNextM = WrapStationForwardM(Node.ExitStationM, NextNode.EntryStationM, InTrackLengthM);
        Node.GapToNextCornerM = GapToNextM;
        Node.NextCornerSign = NextNode.TurnSign;

        const bool bLinkedPrev = (GapFromPrevM < TC.LinkedComplexGapM);
        const bool bLinkedNext = (GapToNextM < TC.LinkedComplexGapM);
        Node.bIsLinkedComplex = bLinkedPrev || bLinkedNext;
        if (C == 0 || !bLinkedPrev)
        {
            Node.ComplexId = NextComplexId++;
        }
        else
        {
            Node.ComplexId = Graph.Corners[C - 1].ComplexId;
        }

        if (GapToNextM >= TC.MinStraightLenM)
        {
            FTacticalStraightNode Str;
            Str.StraightId = Graph.Straights.Num();
            Str.StartStationM = Node.ExitStationM;
            Str.EndStationM = NextNode.EntryStationM;
            Str.LengthM = GapToNextM;
            Str.NextCornerId = NextC;
            double PeakStrV = 0.0;
            for (int32 I = 0; I < N; ++I)
            {
                const double SM = Plan.Samples[I].CenterStationM;
                if (TopologyDetail::IsStationInsideWrappedSpan(SM, Str.StartStationM, Str.EndStationM, InTrackLengthM))
                {
                    PeakStrV = FMath::Max(PeakStrV, Plan.Samples[I].TargetSpeedMps);
                }
            }
            Str.PeakSpeedMps = PeakStrV;
            Graph.Straights.Add(Str);
        }
    }

    if (NumCorners >= 2 && Graph.Corners[NumCorners - 1].GapToNextCornerM < TC.LinkedComplexGapM)
    {
        const int32 LastComplex = Graph.Corners[NumCorners - 1].ComplexId;
        const int32 FirstComplex = Graph.Corners[0].ComplexId;
        for (auto& Node : Graph.Corners)
        {
            if (Node.ComplexId == LastComplex) Node.ComplexId = FirstComplex;
        }
    }

    for (int32 C = 0; C < NumCorners; ++C)
    {
        FTacticalCornerNode& Node = Graph.Corners[C];

        double PreLenM = 0.0;
        int32 WalkC = C;
        for (int32 Step = 0; Step < NumCorners; ++Step)
        {
            const int32 PrevC = (WalkC - 1 + NumCorners) % NumCorners;
            const double SegGap = WrapStationForwardM(
                Graph.Corners[PrevC].ExitStationM, Graph.Corners[WalkC].EntryStationM, InTrackLengthM);
            PreLenM += SegGap;
            const auto& PrevNode = Graph.Corners[PrevC];
            const bool bPrevFlatOut = (PrevNode.MinApexSpeedMps > TC.FlatOutMinApexMps && PrevNode.BrakingEnergyJPerKg < TC.FlatOutMaxBrakeEnergyJ);
            if (!bPrevFlatOut)
                break;
            PreLenM += WrapStationForwardM(PrevNode.EntryStationM, PrevNode.ExitStationM, InTrackLengthM);
            WalkC = PrevC;
        }
        Node.PrecedingStraightM = FMath::Min(PreLenM, InTrackLengthM * TC.StraightTrackCapFrac);

        double PostLenM = 0.0;
        double PeakPostV = Node.MinApexSpeedMps;
        WalkC = C;
        for (int32 Step = 0; Step < NumCorners; ++Step)
        {
            const int32 NextC = (WalkC + 1) % NumCorners;
            const double SegGap = WrapStationForwardM(
                Graph.Corners[WalkC].ExitStationM, Graph.Corners[NextC].EntryStationM, InTrackLengthM);
            PostLenM += SegGap;
            PeakPostV = FMath::Max(PeakPostV, Graph.Corners[NextC].EntrySpeedMps);
            const auto& NextNode = Graph.Corners[NextC];
            const bool bNextFlatOut = (NextNode.MinApexSpeedMps > TC.FlatOutMinApexMps && NextNode.BrakingEnergyJPerKg < TC.FlatOutMaxBrakeEnergyJ);
            if (!bNextFlatOut)
                break;
            PostLenM += WrapStationForwardM(NextNode.EntryStationM, NextNode.ExitStationM, InTrackLengthM);
            WalkC = NextC;
        }
        Node.FollowingStraightM = FMath::Min(PostLenM, InTrackLengthM * TC.StraightTrackCapFrac);
        Node.FollowingStraightPeakSpeedMps = PeakPostV;

        const double PhiBrk = SmoothStepRange(TC.PassBrakeLoJ, TC.PassBrakeHiJ, Node.BrakingEnergyJPerKg);
        const double PhiStr = SmoothStepRange(TC.PassStrLoM, TC.PassStrHiM, Node.PrecedingStraightM);
        const double PhiWid = SmoothStepRange(TC.PassWidLoM, TC.PassWidHiM, Node.MinRoadWidthM);
        const double PhiGrade = FMath::Clamp(0.50 + TC.PassGradeGain * Node.MeanBrakeGrade, 0.0, 1.0);

        const double PAero = TC.AeroPenWeight
            * SmoothStepRange(TC.AeroPenLatGLo, TC.AeroPenLatGHi, Node.PeakAeroLatG)
            * SmoothStepRange(TC.AeroPenApexLoMps, TC.AeroPenApexHiMps, Node.MinApexSpeedMps);

        const bool bOppositeLinked = (Node.GapToNextCornerM < TC.HandoverMaxGapM) && (Node.NextCornerSign == -Node.TurnSign);
        const double HandoverScore = bOppositeLinked
            ? (SmoothStepRange(TC.HandoverMaxGapM, TC.HandoverMinGapM, Node.GapToNextCornerM)
                * SmoothStepRange(TC.HandoverApexLoMps, TC.HandoverApexHiMps, Node.MinApexSpeedMps))
            : 0.0;
        const double PLink = bOppositeLinked
            ? ((Node.MinApexSpeedMps > TC.AeroPenApexLoMps + 1.0) ? TC.LinkPenFast : TC.LinkPenSlow)
            : 0.0;

        Node.AeroSuppressionPenalty = PAero;
        Node.LinkPenalty = PLink;
        Node.OutsideHandoverScore = HandoverScore;

        const double RawPass = TC.PassWBrk * PhiBrk + TC.PassWStr * PhiStr + TC.PassWWid * PhiWid + TC.PassWGrade * PhiGrade - PAero - PLink;
        Node.OvertakeScore = FMath::Clamp(RawPass, 0.0, 1.0);

        const double ExitSpeedDeltaMps = FMath::Max(0.0, Node.FollowingStraightPeakSpeedMps - Node.MinApexSpeedMps);
        Node.ExitLeverageScore = SmoothStepRange(TC.ExitStrLoM, TC.ExitStrHiM, Node.FollowingStraightM)
            * SmoothStepRange(TC.ExitDeltaLoMps, TC.ExitDeltaHiMps, ExitSpeedDeltaMps);

        Node.bIsHighSpeedAeroSweeper = (PAero >= TC.SweeperPAeroThresh)
            || (Node.PeakAeroLatG >= TC.SweeperLatGThresh && Node.MinApexSpeedMps >= PhysConst.DefaultRefSpeedMps);
        Node.bIsHairpinOrChicane = (Node.MinApexSpeedMps < TC.HairpinMaxApexMps && Node.MaxAbsCurvInvM > TC.HairpinMinCurvInvM);
    }

    return Graph;
}

int32 FTacticalCircuitGraph::QueryHorizon(
    double StationM,
    double MaxHorizonM,
    TStaticArray<FHorizonCornerRef, TacticalHorizonCorners>& OutHorizon) const
{
    const auto& TC = TopologyDetail::TopoCfg;
    for (int32 K = 0; K < TacticalHorizonCorners; ++K)
    {
        OutHorizon[K] = {};
    }
    if (!IsValid())
        return 0;

    const int32 NumC = Corners.Num();
    const double S = WrapStationPositiveM(StationM, TrackLengthM);
    const double HorizonM = FMath::Max(TC.HorizonMinM, MaxHorizonM);

    int32 FirstIdx = 0;
    double BestDist = PhysConst.HugeCost;
    for (int32 I = 0; I < NumC; ++I)
    {
        const FTacticalCornerNode& C = Corners[I];
        const double DistExit = WrapStationForwardM(S, C.ExitStationM, TrackLengthM);
        const double CornerSpan = WrapStationForwardM(C.BrakePointM, C.ExitStationM, TrackLengthM);
        if (DistExit <= CornerSpan + TC.HorizonInsidePadM)
        {
            FirstIdx = I;
            BestDist = 0.0;
            break;
        }
        const double DistEntry = WrapStationForwardM(S, C.EntryStationM, TrackLengthM);
        if (DistEntry < BestDist)
        {
            BestDist = DistEntry;
            FirstIdx = I;
        }
    }

    int32 OutCount = 0;
    for (int32 Step = 0; Step < TacticalHorizonCorners && Step < NumC; ++Step)
    {
        const int32 Idx = (FirstIdx + Step) % NumC;
        const FTacticalCornerNode& C = Corners[Idx];

        const double DistExit = WrapStationForwardM(S, C.ExitStationM, TrackLengthM);
        const double CornerSpan = WrapStationForwardM(C.BrakePointM, C.ExitStationM, TrackLengthM);
        const bool bInsideCorner = (DistExit <= CornerSpan + TC.HorizonInsidePadM);

        double DistBrake = WrapStationForwardM(S, C.BrakePointM, TrackLengthM);
        double DistEntry = WrapStationForwardM(S, C.EntryStationM, TrackLengthM);
        double DistApex = WrapStationForwardM(S, C.ApexStationM, TrackLengthM);
        if (bInsideCorner)
        {
            // Preserve signed negative distance once past brake/entry/apex so planner knows exact phase!
            if (DistBrake > TrackLengthM * 0.5) DistBrake -= TrackLengthM;
            if (DistEntry > TrackLengthM * 0.5) DistEntry -= TrackLengthM;
            if (DistApex > TrackLengthM * 0.5) DistApex -= TrackLengthM;
        }

        if (Step > 0 && DistEntry > HorizonM)
            break;

        FHorizonCornerRef& Ref = OutHorizon[OutCount++];
        Ref.CornerId = C.CornerId;
        Ref.DistToBrakeM = DistBrake;
        Ref.DistToEntryM = DistEntry;
        Ref.DistToApexM = DistApex;
        Ref.DistToExitM = DistExit;
        Ref.TurnSign = C.TurnSign;
        Ref.OvertakeScore = C.OvertakeScore;
        Ref.ExitLeverageScore = C.ExitLeverageScore;
        Ref.OutsideHandoverScore = C.OutsideHandoverScore;
        Ref.BrakingEnergyJPerKg = C.BrakingEnergyJPerKg;
        Ref.PeakAeroLatG = C.PeakAeroLatG;
        Ref.MinApexSpeedMps = C.MinApexSpeedMps;
        Ref.MinRoadWidthM = C.MinRoadWidthM;
        Ref.MinUsableWidthM = C.MinUsableWidthM;
        Ref.PrecedingStraightM = C.PrecedingStraightM;
        Ref.FollowingStraightM = C.FollowingStraightM;
        Ref.NextCornerSign = C.NextCornerSign;
        Ref.GapToNextCornerM = C.GapToNextCornerM;
        Ref.bIsLinkedComplex = C.bIsLinkedComplex;
        Ref.bIsHighSpeedAeroSweeper = C.bIsHighSpeedAeroSweeper;
        Ref.bIsHairpinOrChicane = C.bIsHairpinOrChicane;
        Ref.bValid = true;
    }

    return OutCount;
}

int32 FTacticalCircuitGraph::FindActiveOrNextCornerIndex(double StationM) const
{
    if (!IsValid())
        return INDEX_NONE;
    TStaticArray<FHorizonCornerRef, TacticalHorizonCorners> Horizon;
    const int32 Count = QueryHorizon(StationM, TopologyDetail::TopoCfg.DefaultQueryHorizonM, Horizon);
    return (Count > 0 && Horizon[0].bValid) ? Horizon[0].CornerId : INDEX_NONE;
}

const FTacticalCornerNode* FTacticalCircuitGraph::FindCornerNearStation(double QueryStationM, double MaxDistM) const
{
    if (!IsValid())
        return nullptr;
    const double S = WrapStationPositiveM(QueryStationM, TrackLengthM);
    const FTacticalCornerNode* Best = nullptr;
    double BestErr = MaxDistM;

    for (const FTacticalCornerNode& C : Corners)
    {
        const double Span = WrapStationForwardM(C.EntryStationM, C.ExitStationM, TrackLengthM);
        const double FromEntry = WrapStationForwardM(C.EntryStationM, S, TrackLengthM);
        if (FromEntry <= Span)
        {
            return &C;
        }
        const double DApex = FMath::Min(
            WrapStationForwardM(S, C.ApexStationM, TrackLengthM),
            WrapStationForwardM(C.ApexStationM, S, TrackLengthM));
        const double DEntry = FMath::Min(
            WrapStationForwardM(S, C.EntryStationM, TrackLengthM),
            WrapStationForwardM(C.EntryStationM, S, TrackLengthM));
        const double Err = FMath::Min(DApex, DEntry);
        if (Err < BestErr)
        {
            BestErr = Err;
            Best = &C;
        }
    }
    return Best;
}

double ComputeLap1FirstCornerFunnelEndM(
    const FTacticalCircuitGraph* Topo,
    double ExitMarginM,
    double FallbackM)
{
    if (!Topo || !Topo->IsValid() || Topo->Corners.IsEmpty())
    {
        return FallbackM;
    }

    const auto& TC = TopologyDetail::TopoCfg;
    int32 FirstIdx = 0;
    for (int32 I = 0; I < Topo->Corners.Num(); ++I)
    {
        if (Topo->Corners[I].EntryStationM > TC.FunnelStartMinM)
        {
            FirstIdx = I;
            break;
        }
    }

    const FTacticalCornerNode& FirstCorner = Topo->Corners[FirstIdx];
    double ExitM = FirstCorner.ExitStationM;
    if (FirstCorner.bIsHairpinOrChicane && FirstCorner.GapToNextCornerM < TC.FunnelChicaneGapM
        && (FirstIdx + 1) < Topo->Corners.Num())
    {
        const FTacticalCornerNode& SecondHalf = Topo->Corners[FirstIdx + 1];
        if (SecondHalf.TurnSign == -FirstCorner.TurnSign && SecondHalf.bIsHairpinOrChicane)
        {
            ExitM = SecondHalf.ExitStationM;
        }
    }

    const double MaxAllowedM = FMath::Min(TC.FunnelMaxM, Topo->TrackLengthM * TC.StraightTrackCapFrac);
    return FMath::Clamp(ExitM + ExitMarginM, TC.FunnelMinM, MaxAllowedM);
}
}
