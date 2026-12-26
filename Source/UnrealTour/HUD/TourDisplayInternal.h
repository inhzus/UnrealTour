#pragma once

#include "../TourMode.h"
#include "../TourDisplay.h"
#include "Framework/Application/SlateApplication.h"
#include "Fonts/FontMeasure.h"
#include "Brushes/SlateRoundedBoxBrush.h"
#include "Styling/CoreStyle.h"

namespace TourUI
{
using C=FLinearColor;
using V=FVector2D;
inline C RGB(uint32 Hex,float A=1.f)
{
    C Out=C::FromSRGBColor(FColor(Hex>>16,Hex>>8,Hex));
    Out.A=A;
    return Out;
}
inline C ScaleAlpha(C Color,float Alpha)
{
    Color.A*=FMath::Clamp(Alpha,0.f,1.f);
    return Color;
}
inline const C Paper=RGB(0xffffff), Lime=RGB(0xdcff39), Ink=RGB(0x10161d), Mist=RGB(0xd1d9e2);
inline const C Glass=RGB(0x0b121c,.84f), Rule=RGB(0xffffff,.22f), Edge=RGB(0xffffff,.16f), Amber=RGB(0xff9846);
inline const C Ice=RGB(0x63d2ff), Crimson=RGB(0xff4d4f), Muted=RGB(0x64748b);
inline const C Green=RGB(0x50e5ae), RuleV3=RGB(0xffffff,.275f), TrackBg=RGB(0xffffff,.16f);
inline const C GlassTop=RGB(0x192531,.78f), GlassMid=RGB(0x0b131f,.925f), GlassBot=RGB(0x070d16,.85f);
inline const C BrakeFill=RGB(0xd51f34,1.f), BrakeTopEdge=RGB(0xff8391,1.f);

inline FString CleanValue(FString Text)
{
    return Text.Replace(TEXT(" (Default)"),TEXT(""));
}

inline const TCHAR* PersonalityTag(TourDrive::EAIPersonality P)
{
    return P==TourDrive::EAIPersonality::ApexHunter?TEXT("APEX")
        :P==TourDrive::EAIPersonality::PrecisionPace?TEXT("PRECISION"):TEXT("BALANCED");
}

struct FArea
{
    float X,Y,W,H;
    bool Contains(V P) const { return P.X>=X && P.X<X+W && P.Y>=Y && P.Y<Y+H; }
};
inline constexpr FArea Dock{60,729,1136,94}, Header{60,25,1480,66}, Drawer{60,130,1480,680};
inline constexpr FArea ResetBtn{952,166,184,40}, ApplyBtn{1150,166,206,40}, SettingsBackBtn{1370,840,170,42};
inline constexpr TourSettings::ESettingId UpscaleIds[4]={
    TourSettings::ESettingId::Upscaler,
    TourSettings::ESettingId::Reflex,
    TourSettings::ESettingId::RayReconstruction,
    TourSettings::ESettingId::FrameGeneration
};
inline constexpr float Tabs[]={540,690,840,990};
inline constexpr float Categories[]={216,450,683,917,1150,1384};
inline constexpr int CategoryCount=6;
inline int FirstRow(const TourSettings::FTourSettingsMenu& M)
{
    return FMath::Clamp(M.Selection-4,0,FMath::Max(0,M.RowCount()-8));
}

// Hit regions and paint use the same 1600 x 900 safe frame. The viewport
// retains ownership of pointer capture, keyboard repeat and controller input.

struct FPanel
{
    const FGeometry& Geo;
    FSlateWindowElementList& List;
    int32 Z;
    const TSharedRef<FSlateFontMeasure> Measure=FSlateApplication::Get().GetRenderer()->GetFontMeasureService();
    FPaintGeometry At(float X,float Y,float W,float H) const
    {
        return Geo.ToPaintGeometry(FVector2f(W,H),FSlateLayoutTransform(FVector2f(X,Y)));
    }
    void Box(float X,float Y,float W,float H,C Color,int Radius=0,int Depth=0) const
    {
        static TMap<int,TUniquePtr<FSlateRoundedBoxBrush>> Brushes;
        auto& Brush=Brushes.FindOrAdd(Radius);
        if (!Brush) Brush=MakeUnique<FSlateRoundedBoxBrush>(C::White,float(Radius));
        FSlateDrawElement::MakeBox(List,Z+Depth,At(X,Y,W,H),Brush.Get(),ESlateDrawEffect::None,Color);
    }
    void BoxF(float X,float Y,float W,float H,C Color,float Radius=0.f,int Depth=0) const
    {
        const int32 Key=FMath::Max(0,FMath::RoundToInt(Radius*4.f));
        static TMap<int32,TUniquePtr<FSlateRoundedBoxBrush>> Brushes;
        auto& Brush=Brushes.FindOrAdd(Key);
        if (!Brush) Brush=MakeUnique<FSlateRoundedBoxBrush>(C::White,float(Key)*0.25f);
        FSlateDrawElement::MakeBox(List,Z+Depth,At(X,Y,W,H),Brush.Get(),ESlateDrawEffect::None,Color);
    }
    void StrokeBoxF(float X,float Y,float W,float H,C Fill,float Radius,C Border,float BorderWidth=1.f,int Depth=0) const
    {
        const uint64 RKey=uint64(FMath::Max(0,FMath::RoundToInt(Radius*4.f)));
        const uint64 WKey=uint64(FMath::Max(1,FMath::RoundToInt(BorderWidth*4.f)));
        const uint64 CKey=uint64(Border.ToFColor(true).DWColor());
        const uint64 Key=(RKey<<44)^(WKey<<32)^CKey;
        static TMap<uint64,TUniquePtr<FSlateRoundedBoxBrush>> Brushes;
        auto& Brush=Brushes.FindOrAdd(Key);
        if (!Brush) Brush=MakeUnique<FSlateRoundedBoxBrush>(C::White,float(RKey)*0.25f,Border,float(WKey)*0.25f);
        FSlateDrawElement::MakeBox(List,Z+Depth,At(X,Y,W,H),Brush.Get(),ESlateDrawEffect::None,Fill);
    }
    void GradientBox(float X,float Y,float W,float H,TArray<FSlateGradientStop> Stops,EOrientation Orientation,float Radius=0.f,int Depth=0) const
    {
        FSlateDrawElement::MakeGradient(List,Z+Depth,At(X,Y,W,H),MoveTemp(Stops),Orientation,ESlateDrawEffect::None,FVector4f(Radius,Radius,Radius,Radius));
    }
    // Baseline-anchored typography for V3 motorsport instruments.
    // EmPx1080 is the 1920x1080 design em height; converted to 1600x900 Slate points (5/6 * 72/96 = 0.625).
    // Align: -1 = left (start), 0 = center (middle), +1 = right (end).
    void TextBaseline(float X,float BaselineY,const FString& Value,float EmPx1080,C Color,int Align=0,
        FName Face="Bold",float TrackPx1080=0.f,bool bTabular=false,int Depth=2) const
    {
        if (Value.IsEmpty()) return;
        const float PtSize=FMath::Max(5.5f,EmPx1080*0.625f);
        FSlateFontInfo Font=FCoreStyle::GetDefaultFontStyle(Face,PtSize);
        if (FMath::Abs(TrackPx1080)>0.01f)
            Font.LetterSpacing=FMath::RoundToInt((TrackPx1080/FMath::Max(1.f,EmPx1080))*1000.f);
        if (bTabular)
        {
            Font.bForceMonospaced=true;
            Font.MonospacedWidth=0.58f;
        }
        const FVector2D Extent=Measure->Measure(Value,Font);
        const float MaxCharH=float(Measure->GetMaxCharacterHeight(Font,1.f));
        const float BaselineOff=MaxCharH+float(Measure->GetBaseline(Font,1.f));
        const float DrawX=(Align<0)?X:(Align>0)?(X-Extent.X):(X-Extent.X*0.5f);
        const float DrawY=BaselineY-BaselineOff;
        FSlateDrawElement::MakeText(List,Z+Depth,At(DrawX,DrawY,Extent.X,Extent.Y),Value,Font,ESlateDrawEffect::None,Color);
    }
    void CircleStroke(float Cx,float Cy,float R,C Color,float Width,int Segments=36,int Depth=1) const
    {
        TArray<V> Pts;
        Pts.Reserve(Segments+1);
        for (int I=0;I<=Segments;++I)
        {
            const float A=(float(I)/float(Segments))*2.f*UE_PI;
            Pts.Add(V(Cx+R*FMath::Cos(A),Cy+R*FMath::Sin(A)));
        }
        Path(MoveTemp(Pts),Color,Width,Depth);
    }
    void CircleFill(float Cx,float Cy,float R,C Color,int Depth=1) const
    {
        BoxF(Cx-R,Cy-R,R*2.f,R*2.f,Color,R,Depth);
    }
    void GlassBox(float X,float Y,float W,float H,C Fill,int Radius,C Border=Edge,int Depth=0) const
    {
        const uint64 Key=(uint64(Radius)<<32)^uint64(Border.ToFColor(true).DWColor());
        static TMap<uint64,TUniquePtr<FSlateRoundedBoxBrush>> Brushes;
        auto& Brush=Brushes.FindOrAdd(Key);
        if (!Brush) Brush=MakeUnique<FSlateRoundedBoxBrush>(C::White,float(Radius),Border,1.f);
        FSlateDrawElement::MakeBox(List,Z+Depth,At(X,Y,W,H),Brush.Get(),ESlateDrawEffect::None,Fill);
    }
    void Text(float X,float Y,const FString& Value,int Size,C Color,float MaxW,bool Center=false,FName Face="Bold",bool bMonospaced=false) const
    {
        if (Value.IsEmpty()) return;
        FSlateFontInfo Font=FCoreStyle::GetDefaultFontStyle(Face,Size);
        if (bMonospaced) Font.bForceMonospaced=true;
        FString Shown=Value;
        auto Extent=Measure->Measure(Shown,Font);
        if (Extent.X>MaxW)
        {
            Font.Size=FMath::Max(7.f,FMath::FloorToFloat(Size*MaxW/Extent.X));
            Extent=Measure->Measure(Shown,Font);
            while (Extent.X>MaxW && Font.Size>7.f)
            {
                Font.Size=FMath::Max(7.f,Font.Size-1.f);
                Extent=Measure->Measure(Shown,Font);
            }
            if (Extent.X>MaxW)
            {
                while (Shown.Len()>4 && Measure->Measure(Shown+TEXT("…"),Font).X>MaxW)
                    Shown.LeftChopInline(1,EAllowShrinking::No);
                Shown+=TEXT("…");
                Extent=Measure->Measure(Shown,Font);
            }
        }
        FSlateDrawElement::MakeText(List,Z+1,At(X-(Center?Extent.X*.5f:0.f),Y-Extent.Y*.5f,Extent.X,Extent.Y),
            Shown,Font,ESlateDrawEffect::None,Color);
    }
    void Path(TArray<V> Points,C Color,float Width,int Depth=0) const
    {
        // FSlateDrawElement::MakeLines interprets Thickness in physical screen pixels
        // rather than SScaleBox layout units; scale by accumulated layout transform so
        // map strokes and vector icons stay crisp and proportional on 4K displays.
        const float Scale=FMath::Max(1.f,Geo.GetAccumulatedLayoutTransform().GetScale());
        FSlateDrawElement::MakeLines(List,Z+Depth,Geo.ToPaintGeometry(),MoveTemp(Points),ESlateDrawEffect::None,Color,true,Width*Scale);
    }
    void Arrow(float X,float Y,int Dir,C Color=Paper) const
    {
        Path({{X-4*Dir,Y-7},{X+3*Dir,Y},{X-4*Dir,Y+7}},Color,2);
    }
    void Map(float X,float Y,float W,double Progress=0.,const TArray<double>* Others=nullptr,
             TourTrackRegistry::ETourCircuitId TrackId=TourTrackRegistry::ETourCircuitId::SilverstoneGP,
             double Sector1Frac=double(FTourTelemetry::SplitOne)/FTourTelemetry::Bins) const;
    void HeaderBar(int Selected,bool bInMenu=true) const;
    void Menu(const ATourDriver& Car) const;
    void Settings(const ATourDriver& Car) const;
    void Broadcast(const ATourDriver& Car) const;
private:
    int32 DrawRaceOrder(const ATourDriver& Car,const ATourDriver* View) const;
    void DrawLapTimerAndAlerts(const ATourDriver* View) const;
    void DrawMinimap(const ATourDriver& Car,const ATourDriver* View) const;
    void DrawControlBar(const ATourDriver& Car,const ATourDriver* View,int32 FocusRank) const;
    void DrawInstrumentCluster(const ATourDriver& Car,const ATourDriver* View) const;
    void DrawPerfOverlay(const ATourDriver& Car) const;
    void DrawStartLights(const ATourDriver& Car) const;
};
}
