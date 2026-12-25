#include "TourDisplayInternal.h"
#include "../Menu/TourCircuitDiagram.h"

namespace TourUI
{
void FPanel::Map(float X,float Y,float W,double Progress,const TArray<double>* Others,
                 TourTrackRegistry::ETourCircuitId TrackId,double Sector1Frac) const
{
    TArray<V> Line;
    const auto& P=TourMenu::DiagramPoints(TrackId);
    if (P.IsEmpty()) return;
    for (V Q:P) Line.Add(V(X,Y)+Q*W);
    Line.Add(V(Line[0]));
    const int32 Split1=FMath::Clamp(int32(FMath::RoundToInt(Sector1Frac*P.Num())),2,P.Num()-1);
    const V Dot=Line[FMath::Clamp(int32(Progress*P.Num()),0,P.Num()-1)];
    const float Stroke=W>150?3.f:1.8f;
    TArray<V> Sec1;
    Sec1.Reserve(Split1+1);
    for (int32 I=0;I<=Split1;++I) Sec1.Add(Line[I]);
    Path(MoveTemp(Line),Paper,Stroke);
    Path(MoveTemp(Sec1),Lime,Stroke+0.4f);
    if (Others)
    {
        for (double Op:*Others)
        {
            const V OpDot=V(X,Y)+P[FMath::Clamp(int32(Op*P.Num()),0,P.Num()-1)]*W;
            Box(OpDot.X-4,OpDot.Y-4,8,8,Ink,4,1);
            Box(OpDot.X-2.5f,OpDot.Y-2.5f,5,5,Mist,2,2);
        }
    }
    Box(Dot.X-6,Dot.Y-6,12,12,Ink,6,2);
    Box(Dot.X-4,Dot.Y-4,8,8,Lime,4,3);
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
