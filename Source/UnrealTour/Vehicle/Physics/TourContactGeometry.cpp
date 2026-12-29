#include "TourContactGeometry.h"

namespace TourContactGeometry
{
namespace
{
struct FLocalVertex
{
    double U=0.,V=0.,Z=0.; // local cm
};

void ClipPoly(const FLocalVertex* In,int32 InCount,FLocalVertex* Out,int32& OutCount,
    int32 Axis,double Bound,bool bKeepGreater)
{
    OutCount=0;
    if (InCount<=0) return;
    auto Coord=[](const FLocalVertex& P,int32 A){ return A==0 ? P.U : P.V; };
    for (int32 I=0; I<InCount; ++I)
    {
        const FLocalVertex& A=In[(I+InCount-1)%InCount];
        const FLocalVertex& B=In[I];
        const double Ca=Coord(A,Axis),Cb=Coord(B,Axis);
        const bool bAIn=bKeepGreater ? Ca>=Bound : Ca<=Bound;
        const bool bBIn=bKeepGreater ? Cb>=Bound : Cb<=Bound;
        if (bAIn!=bBIn)
        {
            const double Denom=Cb-Ca;
            const double T=FMath::Abs(Denom)>Constants::ClipDenomEps ? (Bound-Ca)/Denom : 0.;
            FLocalVertex P;
            P.U=A.U+(B.U-A.U)*T;
            P.V=A.V+(B.V-A.V)*T;
            P.Z=A.Z+(B.Z-A.Z)*T;
            if (OutCount<12) Out[OutCount++]=P;
        }
        if (bBIn && OutCount<12) Out[OutCount++]=B;
    }
}
}

void FTriangleField::AddTriangleCm(const FVector& A,const FVector& B,const FVector& C)
{
    const FVector AB=B-A,AC=C-A;
    const double D=(AB^AC).Z;
    if (FMath::Abs(D)<Constants::TriDegenerateCrossEps) return;
    FTriangle T;
    T.A=A; T.AB=AB; T.AC=AC; T.Inv=1./D;
    FVector N=(AB^AC).GetSafeNormal();
    if (N.Z<0.) N=-N;
    T.Normal=N;
    T.bSteep=N.Z<.5; // > 60 deg from horizontal ground plane: not drivable suspension contact
    T.MinZCm=FMath::Min3(A.Z,B.Z,C.Z);
    T.MinXY=FVector2D(FMath::Min3(A.X,B.X,C.X),FMath::Min3(A.Y,B.Y,C.Y));
    T.MaxXY=FVector2D(FMath::Max3(A.X,B.X,C.X),FMath::Max3(A.Y,B.Y,C.Y));
    Faces.Add(T);
}

void FTriangleField::BuildCells()
{
    Cells.Reset();
    for (int32 Index=0; Index<Faces.Num(); ++Index)
    {
        const FTriangle& T=Faces[Index];
        const auto Lo=Key(FVector(T.MinXY.X,T.MinXY.Y,0.));
        const auto Hi=Key(FVector(T.MaxXY.X,T.MaxXY.Y,0.));
        for (int32 X=Lo.X; X<=Hi.X; ++X)
            for (int32 Y=Lo.Y; Y<=Hi.Y; ++Y)
                Cells.FindOrAdd({X,Y}).Add(Index);
    }
}

int64 FTriangleField::AllocatedBytes() const
{
    int64 Bytes=Cells.GetAllocatedSize()+Faces.GetAllocatedSize();
    for (const auto& Pair : Cells) Bytes+=Pair.Value.GetAllocatedSize();
    return Bytes;
}

double FTriangleField::SamplePointM(const FVector& PointM,double DefaultHeightM,bool& bHit,bool bSkipSteep,double MaxSurfaceZCm) const
{
    bHit=false;
    const FVector P(PointM.X*Constants::MToCm,PointM.Y*Constants::MToCm,0.);
    const bool bClampZ = (MaxSurfaceZCm < Constants::SurfaceZClampThresholdCm);
    double Best=DefaultHeightM*Constants::MToCm; // cm, same max semantics as the old tile sampler
    if (const auto* Candidates=Cells.Find(Key(P)))
    {
        for (int32 Index : *Candidates)
        {
            const FTriangle& F=Faces[Index];
            if (bSkipSteep&&F.bSteep) continue;
            if (bClampZ&&F.MinZCm>MaxSurfaceZCm) continue;
            if (P.X<F.MinXY.X-Constants::PointAabbPadCm||P.X>F.MaxXY.X+Constants::PointAabbPadCm||
                P.Y<F.MinXY.Y-Constants::PointAabbPadCm||P.Y>F.MaxXY.Y+Constants::PointAabbPadCm) continue;
            const FVector D=P-F.A;
            const double U=(D^F.AC).Z*F.Inv;
            if (U<Constants::BarycentricMinEps || U>Constants::BarycentricMaxEps) continue;
            const double V=(F.AB^D).Z*F.Inv;
            if (V>=Constants::BarycentricMinEps && U+V<=Constants::BarycentricMaxEps)
            {
                const double TriZCm=F.A.Z+U*F.AB.Z+V*F.AC.Z;
                if (bClampZ&&TriZCm>MaxSurfaceZCm) continue;
                Best=FMath::Max(Best,TriZCm);
                bHit=true;
            }
        }
    }
    return Best*Constants::CmToM;
}

void FTriangleField::QueryRectangle(const FVector& CenterM,const FVector& LongAxis,const FVector& LatAxis,
    double HalfLengthM,double HalfWidthM,double DefaultHeightM,bool bFieldValid,FRectResult& Out,
    double MaxSurfaceZCm) const
{
    Out=FRectResult();
    if (!(HalfLengthM>0.)||!(HalfWidthM>0.)) return;
    const bool bClampZ = (MaxSurfaceZCm < Constants::SurfaceZClampThresholdCm);
    const FVector L3=FVector(LongAxis.X,LongAxis.Y,0.).GetSafeNormal2D();
    const FVector2D L(L3.X,L3.Y);
    FVector2D R(LatAxis.X,LatAxis.Y);
    R-=L*(R|L);
    R=R.GetSafeNormal();
    if (R.IsNearlyZero()) R=FVector2D(-L.Y,L.X);
    const double HL=HalfLengthM*Constants::MToCm,HW=HalfWidthM*Constants::MToCm;
    const FVector Ccm(CenterM.X*Constants::MToCm,CenterM.Y*Constants::MToCm,0.);
    const double ExtX=FMath::Abs(L.X)*HL+FMath::Abs(R.X)*HW;
    const double ExtY=FMath::Abs(L.Y)*HL+FMath::Abs(R.Y)*HW;
    const double MinFootprintXCm=Ccm.X-ExtX;
    const double MaxFootprintXCm=Ccm.X+ExtX;
    const double MinFootprintYCm=Ccm.Y-ExtY;
    const double MaxFootprintYCm=Ccm.Y+ExtY;
    const auto Lo=Key(FVector(MinFootprintXCm,MinFootprintYCm,0.));
    const auto Hi=Key(FVector(MaxFootprintXCm,MaxFootprintYCm,0.));
    // Local fixed-size open-addressed hash set for candidate triangles across overlapped
    // 5 m spatial cells (zero heap allocations on the 960 Hz physics thread, deterministic order).
    // Pre-filtering steep, Z-excluded, and XY-disjoint faces BEFORE insertion prevents dense
    // crossovers/kerbs from ever saturating the table, and SeenTableSize = 2x MaxFootprintCandidates
    // guarantees load factor <= 0.5 (O(1) probing, never scanning all Faces.Num() on PT).
    constexpr int32 MaxFootprintCandidates=512;         // [Tuned] count, candidate buffer capacity per tire footprint
    constexpr int32 SeenTableSize=1024;                 // [Tuned] count, >= 2x MaxFootprintCandidates power-of-two table
    constexpr uint32 SeenTableMask=uint32(SeenTableSize-1);
    constexpr uint32 CandidateHashMult=2654435761u;     // [Source] Knuth multiplicative hash constant (2^32 / phi)
    constexpr uint32 CandidateHashShift=22u;            // [Source] 32 - log2(SeenTableSize) = 22
    int32 Candidates[MaxFootprintCandidates];
    int32 NumCandidates=0;
    int32 OverflowDroppedCount=0;
    uint32 Seen[SeenTableSize]={};
    for (int32 CX=Lo.X; CX<=Hi.X; ++CX)
        for (int32 CY=Lo.Y; CY<=Hi.Y; ++CY)
        {
            const auto* List=Cells.Find({CX,CY});
            if (!List) continue;
            for (int32 Index : *List)
            {
                ++Out.TrianglesTested;
                const FTriangle& F=Faces[Index];
                if (F.bSteep) continue;
                if (bClampZ&&F.MinZCm>MaxSurfaceZCm) continue;
                if (F.MaxXY.X<MinFootprintXCm||F.MinXY.X>MaxFootprintXCm||
                    F.MaxXY.Y<MinFootprintYCm||F.MinXY.Y>MaxFootprintYCm)
                {
                    continue;
                }
                const uint32 KeyVal=uint32(Index)+1u;
                const uint32 Slot=(KeyVal*CandidateHashMult)>>CandidateHashShift;
                for (int32 Probe=0; Probe<SeenTableSize; ++Probe)
                {
                    const uint32 SlotIdx=(Slot+uint32(Probe))&SeenTableMask;
                    if (Seen[SlotIdx]==0u)
                    {
                        if (NumCandidates<MaxFootprintCandidates)
                        {
                            Seen[SlotIdx]=KeyVal;
                            Candidates[NumCandidates++]=Index;
                        }
                        else
                        {
                            ++OverflowDroppedCount;
                        }
                        break;
                    }
                    if (Seen[SlotIdx]==KeyVal) break;
                }
            }
        }
    (void)OverflowDroppedCount;
    const double RectArea=Constants::RectAreaMultiplier*HL*HW;
    double Covered=0.,MinH=0.,MaxH=0.;
    bool bAny=false;
    for (int32 K=0; K<NumCandidates; ++K)
    {
        const FTriangle& F=Faces[Candidates[K]];
        FLocalVertex Poly[12],Temp[12];
        int32 Count=3;
        auto AddVert=[&](const FVector& V,int32 Slot)
        {
            const double DX=V.X-Ccm.X,DY=V.Y-Ccm.Y;
            Poly[Slot]={DX*L.X+DY*L.Y,DX*R.X+DY*R.Y,V.Z};
        };
        AddVert(F.A,0);
        AddVert(F.A+F.AB,1);
        AddVert(F.A+F.AC,2);
        int32 NextCount=0;
        ClipPoly(Poly,Count,Temp,NextCount,0,-HL,true);
        Count=NextCount;
        if (Count<3) continue;
        ClipPoly(Temp,Count,Poly,NextCount,0,HL,false);
        Count=NextCount;
        if (Count<3) continue;
        ClipPoly(Poly,Count,Temp,NextCount,1,-HW,true);
        Count=NextCount;
        if (Count<3) continue;
        ClipPoly(Temp,Count,Poly,NextCount,1,HW,false);
        Count=NextCount;
        if (Count<3) continue;
        double Area2=0.;
        for (int32 I=0; I<Count; ++I)
        {
            const auto& A=Poly[I];
            const auto& B=Poly[(I+1)%Count];
            Area2+=A.U*B.V-B.U*A.V;
        }
        const double Area=FMath::Abs(Area2)*.5;
        if (Area<Constants::MinClipAreaCm2) continue;
        const double Frac=FMath::Clamp(Area/RectArea,0.,1.);
        if (Frac<=0.) continue;
        // Area centroid (standard shoelace centroid) including Z.
        double Cx=0.,Cy=0.;
        const double Denom=Constants::ShoelaceCentroidDivisor*Area2;
        if (FMath::Abs(Denom)>Constants::ShoelaceDenomEps)
        {
            for (int32 I=0; I<Count; ++I)
            {
                const auto& A=Poly[I];
                const auto& B=Poly[(I+1)%Count];
                const double Cross=A.U*B.V-B.U*A.V;
                Cx+=(A.U+B.U)*Cross;
                Cy+=(A.V+B.V)*Cross;
            }
            Cx/=Denom; Cy/=Denom;
        }
        else
        {
            for (int32 I=0; I<Count; ++I) { Cx+=Poly[I].U; Cy+=Poly[I].V; }
            Cx/=Count; Cy/=Count;
        }
        // Z is an affine function of the triangle's XY, not an independent
        // polygon coordinate: evaluate the triangle plane at the polygon XY
        // centroid (the shoelace Z formula would give 2/3 of a constant Z).
        const FVector WorldXY(Ccm.X+L.X*Cx+R.X*Cy,Ccm.Y+L.Y*Cx+R.Y*Cy,0.);
        const FVector DC=WorldXY-F.A;
        const double BaryU=(DC^F.AC).Z*F.Inv;
        const double BaryV=(F.AB^DC).Z*F.Inv;
        const double Cz=F.A.Z+BaryU*F.AB.Z+BaryV*F.AC.Z;
        if (bClampZ&&Cz>MaxSurfaceZCm) continue;
        FFootprintSample S;
        S.AlongM=Cx*Constants::CmToM;
        S.LateralM=Cy*Constants::CmToM;
        S.HeightM=Cz*Constants::CmToM;
        S.Ground=FVector(CenterM.X+L.X*S.AlongM+R.X*S.LateralM,
            CenterM.Y+L.Y*S.AlongM+R.Y*S.LateralM,S.HeightM);
        // Upper-envelope resolution: overlapping mesh layers (e.g. imported
        // ground/turf sections above the road) must not be averaged as separate
        // contacts. Keep only samples that are on the highest non-steep surface
        // <= MaxSurfaceZCm at their own XY position (matches the point sampler).
        if (S.HeightM<Constants::InvalidSampleHeightM) continue;
        bool bEnvHit=false;
        const double Env=SamplePointM(S.Ground,Constants::DefaultEnvSentinelM,bEnvHit,true,MaxSurfaceZCm);
        if (bEnvHit && S.HeightM<Env-Constants::UpperEnvelopeTolM) continue;
        S.Weight=Frac;
        S.Normal=F.Normal;
        if (Out.Count<TourContactGeometry::MaxFootprintSamples) Out.Samples[Out.Count++]=S;
        else
        {
            // Deterministic overflow merge: keep bounded sample count while
            // still contributing every overlapped triangle to support/travel.
            int32 MinIdx=0;
            for (int32 I=1; I<Out.Count; ++I)
                if (Out.Samples[I].Weight<Out.Samples[MinIdx].Weight) MinIdx=I;
            const double W=Out.Samples[MinIdx].Weight+S.Weight;
            if (W>0.)
            {
                const double A=Out.Samples[MinIdx].Weight/W,B=S.Weight/W;
                auto& M=Out.Samples[MinIdx];
                M.AlongM=M.AlongM*A+S.AlongM*B;
                M.LateralM=M.LateralM*A+S.LateralM*B;
                M.HeightM=M.HeightM*A+S.HeightM*B;
                M.Normal=(M.Normal*A+S.Normal*B).GetSafeNormal();
                M.Ground=M.Ground*A+S.Ground*B;
                M.Weight=W;
            }
        }
        Out.bSweptHit=true;
        Covered+=Frac;
        double HMin=Constants::HeightBoundsInitM,HMax=-Constants::HeightBoundsInitM;
        for (int32 I=0; I<Count; ++I)
        {
            const double H=Poly[I].Z*Constants::CmToM;
            HMin=FMath::Min(HMin,H); HMax=FMath::Max(HMax,H);
        }
        if (!bAny) { MinH=HMin; MaxH=HMax; bAny=true; }
        else { MinH=FMath::Min(MinH,HMin); MaxH=FMath::Max(MaxH,HMax); }
    }
    Out.CoveredArea=FMath::Clamp(Covered,0.,1.);
    Out.bAny=bAny&&Out.Count>0;
    Out.MinHeightM=MinH;
    Out.MaxHeightM=MaxH;
    if (bFieldValid)
    {
        const double Residual=1.-Out.CoveredArea;
        if (Residual>Constants::ResidualCoverageEps)
        {
            // Add a background field sample for the uncovered part of the
            // footprint. Its representative point is the negative weighted
            // centroid of the covered samples (clamped inside the rectangle).
            double SumU=0.,SumV=0.,SumW=0.;
            for (int32 I=0; I<Out.Count; ++I)
            {
                SumU+=Out.Samples[I].AlongM*Out.Samples[I].Weight;
                SumV+=Out.Samples[I].LateralM*Out.Samples[I].Weight;
                SumW+=Out.Samples[I].Weight;
            }
            double U=0.,V=0.;
            if (SumW>Constants::ResidualWeightSumEps)
            {
                U=-SumU/Residual;
                V=-SumV/Residual;
                U=FMath::Clamp(U,-HalfLengthM,HalfLengthM);
                V=FMath::Clamp(V,-HalfWidthM,HalfWidthM);
            }
            FFootprintSample S;
            S.AlongM=U; S.LateralM=V; S.HeightM=DefaultHeightM; S.Weight=Residual;
            S.Normal=FVector::UpVector;
            S.Ground=FVector(CenterM.X+L.X*U+R.X*V,CenterM.Y+L.Y*U+R.Y*V,DefaultHeightM);
            bool bEnvHit=false;
            const double Env=SamplePointM(S.Ground,Constants::DefaultEnvSentinelM,bEnvHit,true,MaxSurfaceZCm);
            if (!(bEnvHit && S.HeightM<Env-Constants::UpperEnvelopeTolM))
            {
            if (Out.Count<MaxFootprintSamples) Out.Samples[Out.Count++]=S;
            if (!bAny) { MinH=DefaultHeightM; MaxH=DefaultHeightM; }
            else { MinH=FMath::Min(MinH,DefaultHeightM); MaxH=FMath::Max(MaxH,DefaultHeightM); }
            Out.CoveredArea=1.;
            }
        }
    }
    Out.MinHeightM=MinH;
    Out.MaxHeightM=MaxH;
    Out.bAny=Out.Count>0;
}
}
