#include "TourDisplayInternal.h"
#include "../Menu/TourCircuitDiagram.h"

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

    TArray<V> Loop;
    Loop.Reserve(Count+1);
    for (V Q : P) Loop.Add(Origin+Q*MapW);
    Loop.Add(V(Loop[0]));

    const int32 Split1=FMath::Clamp(int32(FMath::RoundToInt(Sector1Frac*Count)),2,Count-3);
    const double Sector2Frac=Desc.SectorFractions[1]>Sector1Frac ? Desc.SectorFractions[1] : double(FTourTelemetry::SplitTwo)/FTourTelemetry::Bins;
    const int32 Split2=FMath::Clamp(int32(FMath::RoundToInt(Sector2Frac*Count)),Split1+2,Count-1);

    const float Stroke=bCircuitCard ? 4.2f : (W>150.f ? 3.4f : 2.3f);
    const float Casing=bCircuitCard ? Stroke+4.8f : (W>150.f ? Stroke+3.6f : Stroke+2.6f);
    const C CasingColor=RGB(0x050b14,.95f);
    const C ShoulderColor=RGB(0x2b3a4f,.92f);
    const C Cyan=RGB(0x38bdf8);

    // Subtle technical header inside the dedicated 4K Circuit Layout card.
    if (bCircuitCard)
    {
        Text(X-148.f,Y-108.f,TEXT("CIRCUIT LAYOUT"),10,Lime,150);
        const FString DirTag=(Desc.Direction && *Desc.Direction) ? FString(Desc.Direction).ToUpper() : FString(TEXT("CLOCKWISE"));
        Text(X+148.f-68.f,Y-108.f,DirTag,9,Mist,72);
    }

    // Pass 1: High-contrast dark backing casing so the circuit ribbon pops off frosted glass.
    {
        TArray<V> Back=Loop;
        Path(MoveTemp(Back),CasingColor,Casing,0);
    }
    if (W>150.f)
    {
        TArray<V> EdgeRim=Loop;
        Path(MoveTemp(EdgeRim),ShoulderColor,Stroke+1.8f,0);
    }

    // Pass 2: Bold DPI-scaled track ribbon (3-sector color coding on Circuit card; crisp high-contrast on mini/HUD).
    if (bCircuitCard)
    {
        auto EmitSlice=[&](int32 From,int32 To,C Color)
        {
            TArray<V> Seg;
            Seg.Reserve(To-From+2);
            for (int32 I=From;I<=To;++I) Seg.Add(Loop[I]);
            Path(MoveTemp(Seg),Color,Stroke,1);
        };
        EmitSlice(0,Split1,Lime);
        EmitSlice(Split1,Split2,Amber);
        EmitSlice(Split2,Count,Cyan);

        // Crisp sector split gate ticks perpendicular to the surveyed centerline.
        auto EmitTick=[&](int32 Idx,float HalfLen,float Thick,C Color)
        {
            const V Prev=Loop[(Idx+Count-2)%Count];
            const V Next=Loop[(Idx+2)%Count];
            const V Dir=(Next-Prev).GetSafeNormal();
            const V Perp(-Dir.Y,Dir.X);
            const V Mid=Loop[Idx];
            Path({Mid-Perp*HalfLen,Mid+Perp*HalfLen},CasingColor,Thick+2.4f,1);
            Path({Mid-Perp*HalfLen,Mid+Perp*HalfLen},Color,Thick,2);
        };
        EmitTick(Split1,6.5f,2.2f,Paper);
        EmitTick(Split2,6.5f,2.2f,Paper);
        EmitTick(0,8.5f,2.8f,Paper);

        // Subtle direction chevron just past the Start/Finish line.
        {
            const int32 ArrowIdx=FMath::Min(Count/28,Count-4);
            const V Tip=Loop[ArrowIdx];
            const V Dir=(Loop[ArrowIdx+2]-Loop[ArrowIdx-2]).GetSafeNormal();
            const V Perp(-Dir.Y,Dir.X);
            Path({Tip-Dir*6.f+Perp*4.5f,Tip,Tip-Dir*6.f-Perp*4.5f},Lime,2.0f,2);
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
            Box(Item.LX-13.f,LegY-2.f,10.f,4.f,Item.Col,2,2);
            Text(Item.LX+1.f,LegY,Item.Name,8,Mist,24);
        }
    }
    else
    {
        TArray<V> Sec1;
        Sec1.Reserve(Split1+1);
        for (int32 I=0;I<=Split1;++I) Sec1.Add(Loop[I]);
        Path(TArray<V>(Loop),Paper,Stroke,1);
        Path(MoveTemp(Sec1),Lime,Stroke+0.35f,1);
    }

    // Start/Finish or live player/AI position markers.
    const V Dot=Loop[FMath::Clamp(int32(Progress*Count),0,Count-1)];
    if (Others)
    {
        for (double Op : *Others)
        {
            const V OpDot=Origin+P[FMath::Clamp(int32(Op*Count),0,Count-1)]*MapW;
            Box(OpDot.X-4.5f,OpDot.Y-4.5f,9.f,9.f,Ink,4,2);
            Box(OpDot.X-2.8f,OpDot.Y-2.8f,5.6f,5.6f,Mist,3,3);
        }
    }
    const float DotR=bCircuitCard ? 5.5f : (W>150.f ? 5.5f : 5.f);
    Box(Dot.X-DotR-1.8f,Dot.Y-DotR-1.8f,(DotR+1.8f)*2.f,(DotR+1.8f)*2.f,Ink,int(DotR+2.f),2);
    Box(Dot.X-DotR,Dot.Y-DotR,DotR*2.f,DotR*2.f,Lime,int(DotR),3);
}

void FPanel::DrawMinimap(const ATourDriver& Car,const ATourDriver* View) const
{
    const auto& Lap=View->Lap;
    const bool Spectate=Car.IsSpectatorSession();
    const bool Multi=Car.IsMultiCarSession();
    if (!Spectate && !Car.bStraight)
    {
        GlassBox(48,596,226,169,Glass,16);
        TArray<double> Others;
        if (Multi && Car.Route.Length>0.)
        {
            for (int32 I=0;I<Car.GetRaceCarCount();++I)
            {
                const ATourDriver* Other=Car.GetRaceCar(I);
                if (Other && Other!=View) Others.Add(Other->Lap.Previous/Car.Route.Length);
            }
        }
        Map(161,680,180,Lap.Previous/Car.Route.Length,Others.Num()?&Others:nullptr,
            Car.ActiveTrackId(),View->Instruments.GetSectorFraction(0));
    }
}
}
